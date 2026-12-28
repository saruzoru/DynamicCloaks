// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "pch.h"
#include "vb_bridge.h"
#include "preview_game.h"
#include "armour_draw.h"
#include "cut_binding.h"
#include "cape_cut.h"
#include "cape_draw.h"
#include "fur_shell.h"
#include "cape_export.h"
#include "cape_repair.h"
#include "mesh_subdivide.h"
#include "mv_game.h"
#include "render_hook.h"

#include <cctype>
#include <condition_variable>
#include <deque>
#include <thread>
#include <type_traits>

namespace dcp::bridge {
namespace {
constexpr std::uint32_t kPinnedRefCount = 0x3FFFFFFFu;
constexpr std::uint32_t kNoOff = 0xFFFFFFFFu;

void ReleaseD3DBuf(void* p) {
    if (p) static_cast<ID3D11Buffer*>(p)->Release();
}

float HalfToF32(std::uint16_t h) {
    const std::uint32_t sign = std::uint32_t(h & 0x8000u) << 16;
    const std::uint32_t exp = (h >> 10) & 0x1Fu;
    const std::uint32_t mant = h & 0x3FFu;
    std::uint32_t bits;
    if (exp == 0) {
        if (mant == 0) bits = sign;
        else {
            std::uint32_t m = mant, e = 113;
            while (!(m & 0x400u)) { m <<= 1; --e; }
            bits = sign | (e << 23) | ((m & 0x3FFu) << 13);
        }
    } else if (exp == 31) {
        bits = sign | 0x7F800000u | (mant << 13);
    } else {
        bits = sign | ((exp + 112u) << 23) | (mant << 13);
    }
    float f;
    std::memcpy(&f, &bits, 4);
    return f;
}

std::uint16_t F32ToHalf(float f) {
    std::uint32_t x;
    std::memcpy(&x, &f, 4);
    const std::uint32_t sign = (x >> 16) & 0x8000u;
    x &= 0x7FFFFFFFu;
    if (x >= 0x47800000u) return std::uint16_t(sign | (x > 0x7F800000u ? 0x7E00u : 0x7C00u));
    if (x < 0x38800000u) {
        if (x < 0x33000000u) return std::uint16_t(sign);
        const std::uint32_t shift = 126u - (x >> 23);
        const std::uint32_t m = (x & 0x7FFFFFu) | 0x800000u;
        std::uint32_t h = shift >= 24 ? 0u : m >> shift;
        const std::uint32_t rem = m & ((1u << shift) - 1u), half = 1u << (shift - 1u);
        if (rem > half || (rem == half && (h & 1u))) ++h;
        return std::uint16_t(sign | h);
    }
    std::uint32_t h = (x - 0x38000000u) >> 13;
    const std::uint32_t rem = x & 0x1FFFu;
    if (rem > 0x1000u || (rem == 0x1000u && (h & 1u))) ++h;
    return std::uint16_t(sign | h);
}

inline std::uint8_t PackSNorm8(float v) {
    return dc::PackUnit(v);
}

inline float UnpackSNorm8(std::uint8_t b) {
    return float(b) / 127.5f - 1.0f;
}

dc::M34 ToM34(const RE::NiTransform& t) {
    dc::M34 m;
    const float s = std::isfinite(t.scale) ? t.scale : 1.0f;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) m.m[r][c] = t.rotate.entry[r][c] * s;
    m.m[0][3] = t.translate.x;
    m.m[1][3] = t.translate.y;
    m.m[2][3] = t.translate.z;
    return m;
}

bool SafeCopy(void* to, const void* from, std::size_t bytes) noexcept {
    __try {
        std::memcpy(to, from, bytes);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

std::string Lower(const char* s) {
    std::string out(s ? s : "");
    for (char& ch : out) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    return out;
}

bool IsAnchorBoneName(const char* nm) {
    if (!nm || !*nm) return false;
    const std::string low = Lower(nm);
    for (const char* k : {"head", "neck", "clavicle", "pauldron", "upperarm", "upperarmtwist"}) {
        if (low.find(k) != std::string::npos) return true;
    }
    return false;
}

std::uint32_t NonPosVertexBytes(const RE::BSGraphics::VertexDesc& vd) {
    using V = RE::BSGraphics::Vertex;
    std::uint32_t n = 0;
    if (vd.HasFlag(V::VF_UV)) n += 4u;
    if (vd.HasFlag(V::VF_UV_2)) n += 4u;
    if (vd.HasFlag(V::VF_NORMAL)) {
        n += 4u;
        if (vd.HasFlag(V::VF_TANGENT)) n += 4u;
    } else if (vd.HasFlag(V::VF_TANGENT)) {
        n += 4u;
    }
    if (vd.HasFlag(V::VF_COLORS)) n += 4u;
    if (vd.HasFlag(V::VF_SKINNED)) n += 12u;
    if (vd.HasFlag(V::VF_EYEDATA)) n += 4u;
    return n;
}

struct VbLayout {
    std::uint32_t count = 0;
    std::uint32_t stride = 0;
    std::uint32_t normOff = kNoOff;
    std::uint32_t tanOff = kNoOff;
    std::uint32_t skinOff = kNoOff;
    bool posFloat = true;
    bool posHasW = false;
};

bool InspectLayout(RE::BSGraphics::VertexDesc vd, const RE::BSGraphics::TriShape* rd,
                   std::uint32_t partVerts, std::uint32_t wholeVerts, VbLayout& out) {
    using V = RE::BSGraphics::Vertex;
    if (!rd || partVerts == 0 || !vd.HasFlag(V::VF_VERTEX)) return false;
    std::uint32_t byteSize = 0;
    if (rd->vertexBuffer) {
        D3D11_BUFFER_DESC bd{};
        reinterpret_cast<ID3D11Buffer*>(rd->vertexBuffer)->GetDesc(&bd);
        byteSize = bd.ByteWidth;
    }
    std::uint64_t rawDesc = 0;
    std::memcpy(&rawDesc, &vd, sizeof(rawDesc));
    const std::uint32_t descStride = std::uint32_t(rawDesc & 0xFu) * 4u;
    const std::uint32_t nonPos = NonPosVertexBytes(vd);
    const bool wide = vd.HasFlag(V::VF_FULLPREC) || vd.HasFlag(V::VF_SKINNED);
    std::uint32_t count = partVerts, stride = 0;
    if (byteSize > 0) {
        if (wholeVerts && descStride>=nonPos+8u && wholeVerts<=byteSize/descStride) {
            count=wholeVerts;
            stride=descStride;
        } else if (wholeVerts > 0 && byteSize % wholeVerts == 0 && byteSize / wholeVerts >= nonPos + 8u) {
            count = wholeVerts;
            stride = byteSize / wholeVerts;
        } else if (byteSize % partVerts == 0 && byteSize / partVerts >= nonPos + 8u) {
            stride = byteSize / partVerts;
        }
    }
    if (stride == 0) {
        stride = descStride >= nonPos + 8u ? descStride : nonPos + (wide ? 16u : 8u);
        if (byteSize > 0) count = std::min(count, byteSize / stride);
    }
    if (count == 0 || stride > 160u) return false;
    const bool posFloat = stride >= 12u && (stride >= nonPos + 12u || wide);
    if (stride < (posFloat ? 12u : 8u)) return false;
    out.count = count;
    out.stride = stride;
    out.posFloat = posFloat;
    out.posHasW = posFloat && (stride >= nonPos + 16u);
    out.normOff = kNoOff;
    out.tanOff = kNoOff;
    out.skinOff = kNoOff;
    const std::uint32_t own = descStride ? descStride : vd.GetSize();
    if (own == stride) {
        if (vd.HasFlag(V::VF_NORMAL)) {
            const std::uint32_t o = vd.GetAttributeOffset(V::VA_NORMAL);
            if (o >= 8u && o + 4u <= stride) out.normOff = o;
        }
        if (vd.HasFlag(V::VF_TANGENT)) {
            const std::uint32_t o = vd.GetAttributeOffset(V::VA_BINORMAL);
            if (o >= 8u && o + 4u <= stride) out.tanOff = o;
        }
        if (vd.HasFlag(V::VF_SKINNED)) {
            const std::uint32_t o = vd.GetAttributeOffset(V::VA_SKINNING);
            if (o >= 8u && o + 12u <= stride) out.skinOff = o;
        }
    }
    return true;
}

inline dc::V3 ReadPos(const std::uint8_t* p, bool posFloat) {
    if (posFloat) {
        float xyz[3];
        std::memcpy(xyz, p, 12);
        return {xyz[0], xyz[1], xyz[2]};
    }
    std::uint16_t h[3];
    std::memcpy(h, p, 6);
    return {HalfToF32(h[0]), HalfToF32(h[1]), HalfToF32(h[2])};
}

inline void WritePos(std::uint8_t* p, const dc::V3& v, bool posFloat) {
    if (posFloat) {
        const float xyz[3] = {v.x, v.y, v.z};
        std::memcpy(p, xyz, 12);
    } else {
        const std::uint16_t h[3] = {F32ToHalf(v.x), F32ToHalf(v.y), F32ToHalf(v.z)};
        std::memcpy(p, h, 6);
    }
}

struct GraveItem {
    std::uint64_t frame = 0;
    RE::NiPointer<RE::NiNode> node;
};

auto& g_graveyard = *new std::vector<GraveItem>();
std::uint64_t g_lastFrame = 0;

std::unordered_map<ID3D11Buffer*, std::shared_ptr<dc::vbq::Readback>>& ReadbackCache() {
    static auto* m = new std::unordered_map<ID3D11Buffer*, std::shared_ptr<dc::vbq::Readback>>();
    return *m;
}

std::mutex& DiagMx() {
    static auto* m = new std::mutex();
    return *m;
}

std::unordered_map<std::uint64_t, std::string>& LastSkipMap() {
    static auto* m = new std::unordered_map<std::uint64_t, std::string>();
    return *m;
}

void LogSkipOnce(std::uint64_t key, const std::string& label, const std::string& reason) {
    std::lock_guard lk(DiagMx());
    auto& map = LastSkipMap();
    auto it = map.find(key);
    if (it != map.end() && it->second == reason) return;
    map[key] = reason;
    spdlog::info("attach skip '{}': {}", label, reason);
}

void ClearSkip(std::uint64_t key) {
    std::lock_guard lk(DiagMx());
    LastSkipMap().erase(key);
}

bool IsSkeletonBoneName(const char* nm) {
    if (!nm || !*nm) return false;
    return std::strncmp(nm, "NPC ", 4) == 0 || std::strncmp(nm, "CME ", 4) == 0;
}

bool BoneNameHas(const RE::NiAVObject* bone, const char* word) {
    return bone && Lower(bone->name.c_str()).find(word) != std::string::npos;
}

RE::NiNode* SkeletonParent(RE::NiAVObject* bone, RE::NiTransform& local, const ShapeScan* scan) {
    if (!bone) return nullptr;
    local = bone->local;
    auto* up = bone->parent;
    for (int hop = 0; up && hop < 6; ++hop, up = up->parent) {
        if (scan && (!scan->live.contains(up) || !up->AsNode())) return nullptr;
        if (IsSkeletonBoneName(up->name.c_str())) return up;
        local = up->local * local;
    }
    return nullptr;
}

struct TorsoBone {
    std::uint32_t bone = 0;
    RE::NiTransform skinToSpine2;
    bool own = false;
};
bool FindTorsoBone(RE::NiSkinInstance* skin, RE::NiSkinData* sdata, TorsoBone& out, const ShapeScan* scan = nullptr) {
    if (!skin || !sdata || !skin->bones) return false;
    const std::uint32_t nb = sdata->GetBoneCount();
    for (std::uint32_t b = 0; b < nb; ++b) {
        if (skin->bones[b] && skin->bones[b]->name == "NPC Spine2 [Spn2]") {
            out = {b, sdata->GetBoneDataSkinToBone(b), false};
            return true;
        }
    }
    for (std::uint32_t b = 0; b < nb; ++b) {
        auto* bn = skin->bones[b];
        if (!bn || IsSkeletonBoneName(bn->name.c_str()) || !BoneNameHas(bn, "anchor")) continue;
        RE::NiTransform local;
        auto* up = SkeletonParent(bn, local, scan);
        if (!up || up->name != "NPC Spine2 [Spn2]") continue;
        const dc::M34 at = ToM34(local);
        dc::M34 inv{};
        if (!dc::finiteM(at) || !dc::invertAffine(at, inv) || dc::len2(at.trans()) > 1600.0f) continue;
        out = {b, local * sdata->GetBoneDataSkinToBone(b), true};
        return true;
    }
    return false;
}

ID3D11Device* GetD3DDevice() {
    auto* r = RE::BSGraphics::Renderer::GetSingleton();
    return r ? reinterpret_cast<ID3D11Device*>(r->GetRuntimeData().forwarder) : nullptr;
}

struct FakePartition;

std::unordered_map<const RE::NiSkinPartition*, FakePartition*>& FakeRegistry() {
    static auto* m = new std::unordered_map<const RE::NiSkinPartition*, FakePartition*>();
    return *m;
}

auto& PrivateDraws() {
    static auto* s = new std::unordered_set<const RE::BSGraphics::TriShape*>();
    return *s;
}

bool HasPrivateDraw(const RE::BSGeometry::GEOMETRY_RUNTIME_DATA& geo, const RE::NiSkinPartition& part) {
    const auto& draws = PrivateDraws();
    if (draws.empty()) return false;
    if (geo.rendererData && draws.contains(geo.rendererData)) return true;
    for (std::uint32_t p = 0; p < part.numPartitions; ++p) {
        if (draws.contains(part.partitions[p].buffData)) return true;
    }
    return false;
}

struct FakePartition {
    alignas(16) std::uint8_t header[sizeof(RE::NiSkinPartition)]{};

    struct PartArray {
        using P = RE::NiSkinPartition::Partition;
        static_assert(std::is_trivially_copyable_v<P>);
        static_assert(alignof(P) <= 16);
        static constexpr std::size_t kHead = 16;
        std::vector<std::uint64_t> raw;
        std::size_t n = 0;
        void assign(const P* first, const P* last) {
            n = std::size_t(last - first);
            raw.assign((kHead + n * sizeof(P) + 7) / 8, 0);
            raw[1] = n;
            if (n) std::memcpy(data(), first, n * sizeof(P));
        }
        P* data() { return raw.empty() ? nullptr : reinterpret_cast<P*>(reinterpret_cast<std::uint8_t*>(raw.data()) + kHead); }
        std::size_t size() const { return n; }
        P& operator[](std::size_t i) { return data()[i]; }
    } parts;
    struct OwnedBuf {
        std::vector<std::uint16_t> indices;
        std::vector<std::uint16_t> padded;
        std::vector<std::uint16_t> repairedList;
        fits::LiveIndices live;
        std::shared_ptr<dc::vbq::Queue> capeQueue;
        bool shifted=false;
        RE::BSGraphics::TriShape ts{};
        ID3D11Buffer* vb = nullptr;
        std::shared_ptr<dc::vbq::Queue> queue;
        std::vector<std::uint8_t> cpuBytes;
        VbLayout layout{};
        std::vector<std::uint8_t> vertDrivePal;
        RE::BSGraphics::TriShape* origRD = nullptr;
        bool follows = false;
    };
    std::vector<std::unique_ptr<OwnedBuf>> bufs;

    bool OneBlock() const {
        return !bufs.empty() && std::all_of(bufs.begin() + 1, bufs.end(), [](const auto& b) { return b->follows; });
    }

    const RE::NiSkinPartition::Partition* FirstDrawn() {
        for (std::size_t i = 0; i < parts.size(); ++i) if (parts[i].triangles) return &parts[i];
        return nullptr;
    }

    RE::NiPointer<RE::NiSkinPartition> orig;
    ShapeBridge* owner = nullptr;

    std::vector<RE::NiPointer<RE::NiNode>> retiredNodes;
    std::uint64_t nextCheck = 0;

    void Register(ShapeBridge* bridge) {
        owner = bridge;
        FakeRegistry()[AsPartition()] = this;
        for (auto& b : bufs) if (b) PrivateDraws().insert(&b->ts);
    }

    bool Referenced() const {
        if (!finished) return false;
        std::uint32_t refs = 0;
        std::memcpy(&refs, header + 0x08, sizeof(refs));
        if (refs != kPinnedRefCount) return true;
        for (const auto& b : bufs) {
            if (b && b->ts.refCount != kPinnedRefCount) return true;
        }
        return false;
    }

    RE::NiSkinPartition* AsPartition() { return reinterpret_cast<RE::NiSkinPartition*>(header); }

    bool finished = false;

    void Finish(RE::NiSkinPartition* orig, std::uint32_t overrideVertCount = 0) {
        finished = true;
        static_assert(offsetof(RE::NiSkinPartition, numPartitions) == 0x10);
        static_assert(offsetof(RE::NiSkinPartition, partitions) == 0x18);
        static_assert(offsetof(RE::NiSkinPartition, vertexCount) == 0x20);
        std::memcpy(header, static_cast<const void*>(orig), sizeof(header));
        const std::uint32_t refs = kPinnedRefCount;
        std::memcpy(header + 0x08, &refs, sizeof(refs));
        const auto cnt = static_cast<std::uint32_t>(parts.size());
        std::memcpy(header + 0x10, &cnt, sizeof(cnt));
        const auto* first = parts.data();
        std::memcpy(header + 0x18, &first, sizeof(first));
        if (overrideVertCount) {
            std::memcpy(header + 0x20, &overrideVertCount, sizeof(overrideVertCount));
        }
    }

    ~FakePartition() {
        FakeRegistry().erase(AsPartition());
        for (auto& b : bufs) {
            if (!b) continue;
            PrivateDraws().erase(&b->ts);
            if (b->capeQueue) dc::vbq::Close(*b->capeQueue);
            if (b->queue) {
                dc::vbq::Close(*b->queue);
                b->queue.reset();

                b->vb = nullptr;
            } else if (b->vb) {
                b->vb->Release();
                b->vb = nullptr;
            }
        }
    }
};

std::vector<std::unique_ptr<FakePartition>>& Orphans() {
    static auto* v = new std::vector<std::unique_ptr<FakePartition>>();
    return *v;
}

void RetireFake(std::unique_ptr<FakePartition>& fake, const RE::NiPointer<RE::NiSkinPartition>& orig) {
    if (!fake) return;
    if (!fake->owner) { fake.reset(); return; }
    fake->owner = nullptr;
    if (!fake->orig) fake->orig = orig;

    fake->nextCheck = g_lastFrame + 4;
    if (fake->Referenced()) spdlog::info("cloak detach: keeping a shared skin partition and its bones");
    Orphans().push_back(std::move(fake));
}

}

RE::NiSkinPartition* CollisionPartition(RE::NiSkinPartition* part) {
    const auto it=FakeRegistry().find(part);
    return it!=FakeRegistry().end() && it->second->orig ? it->second->orig.get() : part;
}

struct FilmClear {
    RE::NiPointer<RE::BSShaderProperty> prop;
    RE::BSTSmartPointer<RE::BSEffectShaderData> film;
};

auto& g_filmClears = *new std::vector<FilmClear>();
bool g_midRender = false;

void ReleaseFilm(RE::BSShaderProperty* prop, RE::BSTSmartPointer<RE::BSEffectShaderData>& film) {
    if (!film) return;
    film->fillColor.alpha = 0.0f;
    if (prop && prop->effectData.get() == film.get()) {
        if (g_midRender) g_filmClears.push_back({RE::NiPointer<RE::BSShaderProperty>(prop), film});
        else prop->SetEffectShaderData(RE::BSTSmartPointer<RE::BSEffectShaderData>());
    }
    film.reset();
}

void PumpFilmClears() {
    if (g_midRender || g_filmClears.empty()) return;
    for (auto& c : g_filmClears) {
        if (c.prop && c.film && c.prop->effectData.get() == c.film.get()) {
            c.prop->SetEffectShaderData(RE::BSTSmartPointer<RE::BSEffectShaderData>());
        }
    }
    g_filmClears.clear();
}

struct ShapeBridge {
    RE::NiPointer<RE::BSTriShape> shape;
    RE::NiPointer<RE::NiSkinInstance> sourceSkin;
    RE::NiPointer<RE::NiSkinData> sourceData;
    RE::NiAVObject* sourceRoot = nullptr;
    RE::NiAVObject** sourceBones = nullptr;
    const RE::NiTransform** sourceWorlds = nullptr;
    RE::NiPointer<RE::NiSkinPartition> origPartition;
    RE::BSGraphics::TriShape* origRendererData = nullptr;
    RE::BSGraphics::TriShape* privateDraw = nullptr;
    std::unique_ptr<FakePartition> fakePart;
    bool swapped = false;

    std::uint32_t spine2BoneIdx = 0;
    RE::NiPointer<RE::NiAVObject> driveBoneNode;
    dc::M34 s2bSpine2{};
    RE::NiTransform driveS2B;
    bool ownAnchor = false;

    struct LimbBone { std::uint32_t bone; RE::NiPointer<RE::NiNode> parent; RE::NiTransform local; };
    std::vector<LimbBone> limbBones;
    const LimbBone* limbBone(std::uint32_t b) const {
        for (const auto& l : limbBones) if (l.bone == b) return &l;
        return nullptr;
    }
    dc::M34 invS2bSpine2{};
    std::vector<dc::M34> allS2B;

    std::vector<std::uint32_t> mvIndices;
    std::vector<std::uint32_t> patches;
    std::vector<dc::BoneSkin4> mvSkin;
    bool wrapsChest=false;
    std::vector<dc::FurLink> furLinks;
    std::unique_ptr<dc::PausedFur> pausedFur;
    std::vector<std::uint8_t> mirrored;
    float basisSign(size_t i) const { return i<mirrored.size() && mirrored[i] ? -1.f : 1.f; }
    std::vector<fits::U> furBridges;
    bool pairedIndices=false;
    std::shared_ptr<const dc::cut::CapeDraw> capeLayout;
    std::vector<float> partHeights;
    std::vector<dc::TuckPoint> tuckPoints;
    std::unique_ptr<dc::cut::CapeDraw> localDraw;
    std::vector<fits::U> partNeck;
    bool partBridges=false,linkedDraw=false;
    std::vector<dc::V3> layerBase;
    void* mvKey = nullptr;
    bool mvNever = false;

    struct VertSlot {
        std::uint16_t bufIdx = 0;
        std::uint32_t vertIdx = 0;
    };
    std::vector<VertSlot> slots;

    bool rigidActive = false;
    std::vector<RE::NiPointer<RE::NiAVObject>> origBones;
    std::vector<RE::NiAVObject*> activeBones;
    std::vector<RE::NiPointer<RE::NiNode>> rigidNodes;
    std::vector<RE::NiPointer<RE::NiNode>> rigidParents;

    std::vector<int> rigSimIdx;
    std::vector<RE::NiTransform> rigRestLocal;

    using RigMap = std::unordered_map<RE::NiSkinInstance*, ShapeBridge*>;
    static inline RigMap* rigs = nullptr;

    static ShapeBridge* RigOwner(RE::NiSkinInstance* skin) {
        if (!rigs) return nullptr;
        const auto it = rigs->find(skin);
        return it != rigs->end() ? it->second : nullptr;
    }

    void RegisterRig() {
        if (!rigs) rigs = new RigMap();
        origPartition = sourceSkin->skinPartition;
        origRendererData = shape->GetGeometryRuntimeData().rendererData;
        rigs->emplace(sourceSkin.get(), this);
    }

    bool CaptureBones(const ShapeScan& scan) {
        sourceRoot = scan.root;
        sourceSkin = shape->GetGeometryRuntimeData().skinInstance;
        if (!sourceSkin || !sourceSkin->skinData || !sourceSkin->bones) return false;
        sourceData = sourceSkin->skinData;
        sourceBones = sourceSkin->bones;
        sourceWorlds = sourceSkin->boneWorldTransforms;
        const auto count = sourceData->GetBoneCount();
        if (!count || count > 1024) return false;
        origBones.reserve(count);
        activeBones.reserve(count);
        for (std::uint32_t b = 0; b < count; ++b) {
            auto* bone = sourceBones[b];
            if (bone && !scan.live.contains(bone)) return false;
            origBones.emplace_back(bone);
            activeBones.push_back(bone);
        }
        return true;
    }

    bool SameTables() const {
        return shape && sourceSkin && shape->GetGeometryRuntimeData().skinInstance == sourceSkin &&
               sourceData && sourceSkin->skinData == sourceData &&
               sourceSkin->bones == sourceBones && sourceSkin->boneWorldTransforms == sourceWorlds &&
               sourceData->GetBoneCount() == origBones.size();
    }

    bool SameBones() const {
        if (!SameTables()) return false;
        for (std::size_t b = 0; b < origBones.size(); ++b) {
            auto* mine = activeBones[b];
            auto* original = origBones[b].get();
            if (sourceBones[b] != mine && sourceBones[b] != original) return false;
            if (mine && original && mine != original && sourceWorlds && sourceWorlds[b] &&
                sourceWorlds[b] != &mine->world && sourceWorlds[b] != &original->world) return false;
        }
        return true;
    }

    template<class T>
    static void RestoreSlots(T* table, std::size_t count, T mine, T original) {
        if (!table || count > 1024) return;
        for (std::size_t i = 0; i < count; ++i) {
            T value{};
            if (!SafeCopy(&value, table + i, sizeof(value))) return;
            if (value == mine) SafeCopy(table + i, &original, sizeof(original));
        }
    }

    bool OwnsDraw() const {
        if (!shape || !sourceSkin) return false;
        const auto& geo = shape->GetGeometryRuntimeData();
        if (geo.skinInstance != sourceSkin) return false;
        if (!fakePart) return rigidActive && RigOwner(sourceSkin.get()) == this &&
                              sourceSkin->skinPartition == origPartition && geo.rendererData == origRendererData;
        return swapped && sourceSkin->skinPartition.get() == fakePart->AsPartition() &&
               geo.rendererData == (privateDraw ? privateDraw : origRendererData);
    }

    void InstallDraw() {
        auto& geo = shape->GetGeometryRuntimeData();
        sourceSkin = geo.skinInstance;
        origRendererData = geo.rendererData;
        fakePart->orig = origPartition;
        fakePart->Register(this);
        sourceSkin->skinPartition.reset(fakePart->AsPartition());
        swapped = true;
        if (origRendererData) for (auto& b : fakePart->bufs) {
            if (b && b->origRD == origRendererData) {
                privateDraw = &b->ts;
                geo.rendererData = privateDraw;
                break;
            }
        }
    }

    bool matCloned = false;
    RE::BSLightingShaderMaterialBase* mat = nullptr;
    float specScale0 = 1.0f;
    float specPower0 = 30.0f;
    RE::NiColor specColor0{1.0f, 1.0f, 1.0f};

    RE::BSTSmartPointer<RE::BSEffectShaderData> film;
    bool filmLogged = false;

    void UpdateFilm(RE::BSLightingShaderProperty* lp, float dark, int depthMode) {
        if (!lp) return;
        RE::BSEffectShaderData* cur = lp->effectData.get();
        if (dark < 0.01f) {
            if (film) ReleaseFilm(lp, film);
            return;
        }

        if (cur && cur != film.get()) return;
        using F = RE::BSShaderProperty::EShaderPropertyFlag;
        if (lp->flags.any(F::kDecal, F::kDynamicDecal, F::kRefraction, F::kTempRefraction)) return;
        if (!film) {
            auto* gs = RE::BSGraphics::State::GetSingleton();
            RE::NiSourceTexture* black = gs ? gs->GetRuntimeData().defaultTextureBlack.get() : nullptr;
            if (!black) {
                if (!filmLogged) {
                    filmLogged = true;
                    spdlog::info("wet look: no default black texture, '{}' is not darkened", shape ? shape->name.c_str() : "?");
                }
                return;
            }
            film.reset(new RE::BSEffectShaderData());
            film->baseTexture.reset(black);
            film->ignoreTextureAlpha = true;
            film->fillColor = RE::NiColorA{0.0f, 0.0f, 0.0f, 0.0f};
            film->baseFillAlpha = 1.0f;
            film->rimColor = RE::NiColorA{0.0f, 0.0f, 0.0f, 0.0f};
            film->baseRimAlpha = 0.0f;
            film->srcBlend = RE::NiAlphaProperty::AlphaFunction::kSrcAlpha;
            film->destBlend = RE::NiAlphaProperty::AlphaFunction::kInvSrcAlpha;
            film->lighting = false;
            if (!filmLogged) {
                filmLogged = true;
                spdlog::info("wet look: darkening film set on '{}'", shape ? shape->name.c_str() : "?");
            }
        }
        film->zTestFunc = depthMode == 4 ? RE::BSGraphics::DepthStencilDepthMode::kTestEqual
                                         : RE::BSGraphics::DepthStencilDepthMode::kTest;
        film->fillColor.alpha = std::clamp(dark, 0.0f, 0.7f);
        if (cur != film.get()) lp->SetEffectShaderData(film);
    }

    void Restore() {
        if (mvKey) {
            dcp::mvg::Unregister(mvKey);
            mvKey = nullptr;
        }

        if (swapped && sourceSkin && origPartition && fakePart && sourceSkin->skinPartition.get() == fakePart->AsPartition())
            sourceSkin->skinPartition = origPartition;
        if (!fakePart && rigidActive && RigOwner(sourceSkin.get()) == this) rigs->erase(sourceSkin.get());
        swapped = false;
        if (rigidActive && sourceSkin && sourceData) {
            const bool unchanged = SameBones();
            const auto* data = sourceSkin->skinData.get();
            const auto count = [&](bool captured) -> std::size_t {
                if (!data) return captured ? origBones.size() : 0;
                const std::size_t n = data->GetBoneCount();
                return captured ? std::min(n, origBones.size()) : n;
            };
            const auto nb = count(sourceSkin->bones == sourceBones);
            const auto nw = count(sourceSkin->boneWorldTransforms == sourceWorlds);
            for (std::size_t b = 0; b < origBones.size(); ++b) {
                auto* original = origBones[b].get();
                auto* mine = activeBones[b];
                if (!original || !mine || original == mine) continue;
                if (unchanged) {
                    if (sourceBones[b] == mine) sourceBones[b] = original;
                    if (sourceWorlds && sourceWorlds[b] == &mine->world) sourceWorlds[b] = &original->world;
                } else {
                    RestoreSlots(sourceSkin->bones, nb, mine, original);
                    RestoreSlots<const RE::NiTransform*>(sourceSkin->boneWorldTransforms, nw, &mine->world, &original->world);
                }
            }
        }
        rigidActive = false;
        if (shape) {
            auto& geo = shape->GetGeometryRuntimeData();
            if (privateDraw && geo.rendererData == privateDraw) geo.rendererData = origRendererData;
            privateDraw = nullptr;
            if (film) ReleaseFilm(shape->GetGeometryRuntimeData().shaderProperty.get(), film);
            if (matCloned && mat) {
                auto* lp = netimmerse_cast<RE::BSLightingShaderProperty*>(shape->GetGeometryRuntimeData().shaderProperty.get());
                if (lp && lp->material == mat) {
                    mat->specularPower = specPower0;
                    mat->specularColorScale = specScale0;
                    mat->specularColor = specColor0;
                }
            }
            matCloned = false;
            mat = nullptr;
        }
        film.reset();
        for (std::size_t i = 0; i < rigidNodes.size(); ++i) {
            auto& rn = rigidNodes[i];
            auto* parent = rigidParents[i].get();
            if (rn && parent && rn->parent == parent) parent->DetachChild(rn.get());
            if (rn && !fakePart) g_graveyard.push_back({g_lastFrame, std::move(rn)});
        }
        if (fakePart) fakePart->retiredNodes = std::move(rigidNodes);
        rigidNodes.clear();
        rigidParents.clear();
        rigSimIdx.clear();
        rigRestLocal.clear();
        activeBones.clear();
        origBones.clear();
        sourceSkin.reset();
        sourceData.reset();
        RetireFake(fakePart, origPartition);
        origPartition.reset();
    }

    ~ShapeBridge() { Restore(); }
};

namespace {
void GatherLive(ShapeScan& scan, RE::NiAVObject* obj, unsigned depth) {
    if (!obj || depth > 96 || scan.live.size() >= 32768 || !scan.live.insert(obj).second) return;
    if (auto* node = obj->AsNode()) {
        for (const auto& child : node->GetChildren()) GatherLive(scan, child.get(), depth + 1);
    }
}
}

bool CanScanShape(RE::BSTriShape* tri, RE::NiAVObject* actorRoot, ShapeScan* scan) {
    if (!tri || !actorRoot) return false;
    const auto& geo = tri->GetGeometryRuntimeData();
    auto* skin = geo.skinInstance.get();
    auto* part = skin ? skin->skinPartition.get() : nullptr;
    auto* data = skin ? skin->skinData.get() : nullptr;
    if (!part || !part->numPartitions || part->numPartitions > 256 || !part->partitions.data() ||
        !data || !data->GetBoneCount() || data->GetBoneCount() > 1024 || !data->GetBoneDataAddress(0) || !skin->bones)
        return false;
    const auto it = FakeRegistry().find(part);
    if (it != FakeRegistry().end()) {
        auto* owner = it->second->owner;
        if (!owner || owner->shape.get() != tri || !owner->OwnsDraw()) return false;

        if (owner->sourceData) return owner->sourceRoot == actorRoot && owner->SameBones();
    } else if (auto* owner = ShapeBridge::RigOwner(skin)) {
        return owner->shape.get() == tri && owner->sourceRoot == actorRoot && owner->OwnsDraw() && owner->SameBones();
    } else if (HasPrivateDraw(geo, *part)) {
        return false;
    }
    ShapeScan local;
    if (!scan) scan = &local;
    if (scan->root != actorRoot) {
        scan->root = actorRoot;
        scan->live.clear();
        scan->live.reserve(512);
        GatherLive(*scan, actorRoot, 0);
    }
    if (!scan->live.contains(tri)) return false;
    bool bound = false;
    for (std::uint32_t b = 0; b < data->GetBoneCount(); ++b) {
        auto* bone = skin->bones[b];
        if (!bone) continue;

        if (!scan->live.contains(bone) || !bone->AsNode()) return false;
        const char* name = bone->name.c_str();
        if (name && (!std::strncmp(name, "DC rigid ", 9) || !std::strncmp(name, "DC rig ", 7))) return false;
        bound = true;
    }
    return bound;
}

CloakInstance::~CloakInstance() { Detach(); }

static void UpdateIndices(CloakInstance& inst) {
    static const std::vector<fits::U> visible;
    for (auto& sb:inst.maskedShapes) {
        const auto it=inst.contact.crossings.find(reinterpret_cast<std::uintptr_t>(sb->shape.get()));
        const auto& hits=it!=inst.contact.crossings.end() ? it->second : visible;
        for (auto& b:sb->fakePart->bufs) {
            if (!b->queue || !b->live.update(b->indices,hits)) continue;
            const auto& draw=b->live.draw;
            b->queue->publish(reinterpret_cast<const std::uint8_t*>(draw.data()),draw.size()*sizeof(draw[0]));
            if (render::OnRenderThread()) dc::vbq::Drain(*b->queue,render::UploadFullBuffer);
        }
    }
}

namespace { void UpdateNeckIndices(CloakInstance& inst,bool enabled); }

static bool HidesNeck(const CloakInstance& inst) {
    return inst.setup.sim.hideCapeAtNeck && !inst.noFit && !inst.fit.drawsNeck();
}
static void HoldCut(CloakInstance& inst);
void CloakInstance::ClearCrossings() {
    contact.crossings.clear();
    UpdateNeckIndices(*this,false);
    if (liveMasks && !maskedShapes.empty()) UpdateIndices(*this);
    HoldCut(*this);
}

void CloakInstance::Detach() {
    ClearCrossings();
    DropCut();
    cutBody.reset();
    maskedShapes.clear();
    maskBody.reset();
    dcp::cape::Forget(this);
    for (auto& sb : shapes) {
        if (sb) sb->Restore();
    }
    shapes.clear();
    attachRoot.reset();
    ready = false;
}

namespace {
bool IsVisiblePartition(RE::BSDismemberSkinInstance* dskin, std::uint32_t pIdx) {
    if (!dskin) return true;
    const auto& rd = dskin->GetRuntimeData();
    if (!rd.partitions || pIdx >= std::uint32_t(rd.numPartitions)) return true;
    return rd.partitions[pIdx].visible;
}

void EmitPartitionTriangles(const RE::NiSkinPartition::Partition& part, std::uint32_t maxVerts,
                            std::vector<std::uint32_t>& outTris) {
    const auto* vmap = part.vertexMap;
    if (vmap && !part.strips && !fits::partitionLocal(vmap,part.vertices,part.triList,3u*part.triangles)) vmap=nullptr;
    auto mapV = [&](std::uint16_t v) -> std::uint32_t {
        return vmap && v<part.vertices ? std::uint32_t(vmap[v]) : std::uint32_t(v);
    };
    if (part.strips > 0 && part.stripLengths && part.triList) {
        std::size_t off = 0;
        for (std::uint16_t s = 0; s < part.strips; ++s) {
            const std::uint16_t sl = part.stripLengths[s];
            for (std::uint16_t i = 0; i + 2 < sl; ++i) {
                std::uint32_t a = mapV(part.triList[off + i]);
                std::uint32_t b = mapV(part.triList[off + i + 1]);
                std::uint32_t c = mapV(part.triList[off + i + 2]);
                if (i & 1) std::swap(b, c);
                if (a < maxVerts && b < maxVerts && c < maxVerts && a != b && b != c && c != a) {
                    outTris.push_back(a);
                    outTris.push_back(b);
                    outTris.push_back(c);
                }
            }
            off += sl;
        }
    } else if (part.triangles > 0 && part.triList) {
        for (std::uint32_t t = 0; t < part.triangles; ++t) {
            const std::uint32_t a = mapV(part.triList[t * 3]);
            const std::uint32_t b = mapV(part.triList[t * 3 + 1]);
            const std::uint32_t c = mapV(part.triList[t * 3 + 2]);
            if (a < maxVerts && b < maxVerts && c < maxVerts && a != b && b != c && c != a) {
                outTris.push_back(a);
                outTris.push_back(b);
                outTris.push_back(c);
            }
        }
    }
}

static void PrepareCapeIndices(ShapeBridge& sb, ID3D11Device* device, const dc::ShapeMeshInput* repair) {
    if (!device || !sb.fakePart) return;
    auto& part=*sb.fakePart;
    for (auto& item:part.bufs) {
        auto& b=*item;
        auto* rd=b.origRD;
        if (!rd || !rd->indexBuffer || b.capeQueue) continue;
        RE::NiSkinPartition::Partition* pr=nullptr;
        for (unsigned i=0;i<part.parts.size();++i) {
            if (part.parts[i].buffData!=&b.ts) continue;
            if (pr) { pr=nullptr; break; }
            pr=&part.parts[i];
        }
        if (!pr || !pr->triangles || pr->strips || !pr->triList) continue;
        D3D11_BUFFER_DESC desc{};
        reinterpret_cast<ID3D11Buffer*>(rd->indexBuffer)->GetDesc(&desc);
        const size_t n=size_t(pr->triangles)*3;
        if (desc.ByteWidth!=n*sizeof(std::uint16_t)) continue;
        auto& ids=b.indices;
        ids.resize(n);
        std::vector<std::uint32_t> mapped;
        EmitPartitionTriangles(*pr,b.layout.count,mapped);
        if (mapped.size()!=n) continue;
        if (rd->rawIndexData && SafeCopy(ids.data(),rd->rawIndexData,desc.ByteWidth)) {
            if (fits::topology(ids)!=fits::topology(mapped)) continue;
        } else {
            for (size_t j=0;j<n;++j) ids[j]=std::uint16_t(mapped[j]);
        }
        if (*std::max_element(ids.begin(),ids.end())>=b.layout.count) continue;

        dc::repair::List added;
        if (repair && pr==part.FirstDrawn() && n<=repair->indices.size() &&
            std::equal(mapped.begin(),mapped.end(),repair->indices.begin())) {
            added=dc::repair::patches(*repair);
            if (!dc::repair::extend(added,pr->triList,mapped,ids,b.repairedList)) added.clear();
        }
        D3D11_BUFFER_DESC bd{};
        bd.ByteWidth=UINT(ids.size()*sizeof(std::uint16_t));
        bd.Usage=D3D11_USAGE_DEFAULT;
        bd.BindFlags=D3D11_BIND_INDEX_BUFFER;
        D3D11_SUBRESOURCE_DATA init{ids.data(),0,0};
        ID3D11Buffer* ib=nullptr;
        if (FAILED(device->CreateBuffer(&bd,&init,&ib)) || !ib) {
            if (added.empty()) continue;
            added.clear();
            ids.resize(n);
            bd.ByteWidth=desc.ByteWidth;
            init.pSysMem=ids.data();
            if (FAILED(device->CreateBuffer(&bd,&init,&ib)) || !ib) continue;
        }
        b.capeQueue=dc::vbq::Open(ib,ReleaseD3DBuf);
        b.live.init(ids);
        b.ts.indexBuffer=reinterpret_cast<REX::W32::ID3D11Buffer*>(ib);
        if (!added.empty()) {
            b.ts.rawIndexData=ids.data();
            pr->triList=b.repairedList.data();
            pr->triangles=std::uint16_t(ids.size()/3);
            sb.patches=std::move(added);
        }
    }
}

void UpdateNeckIndices(CloakInstance& inst,bool enabled) {
    if (inst.shapes.empty() || !inst.shapes[0] || !inst.shapes[0]->fakePart) return;
    if (inst.shapes[0]->capeLayout && inst.shapes[0]->capeLayout->split()) return;
    static const std::vector<fits::U> visible;
    const auto& keys=enabled ? inst.contact.neckHits : visible;
    for (auto& b:inst.shapes[0]->fakePart->bufs) {
        if (!b->capeQueue || !b->live.update(b->indices,keys)) continue;
        const auto& draw=b->live.draw;
        b->capeQueue->publish(reinterpret_cast<const std::uint8_t*>(draw.data()),draw.size()*sizeof(draw[0]));
        if (render::OnRenderThread()) dc::vbq::Drain(*b->capeQueue,render::UploadFullBuffer);
    }
}

bool DrawnTriangles(const RE::NiSkinPartition::Partition& pr,unsigned nv,std::vector<std::uint16_t>& ids) {
    const auto* rd=pr.buffData;
    if(!rd || !rd->indexBuffer || pr.strips || !pr.triList || !pr.triangles) return false;
    D3D11_BUFFER_DESC desc{};
    reinterpret_cast<ID3D11Buffer*>(rd->indexBuffer)->GetDesc(&desc);
    const size_t n=size_t(pr.triangles)*3;
    if(desc.ByteWidth!=n*sizeof(std::uint16_t)) return false;
    ids.resize(n);
    const bool raw=rd->rawIndexData && SafeCopy(ids.data(),rd->rawIndexData,desc.ByteWidth);

    const bool local=fits::partitionLocal(pr.vertexMap,pr.vertices,pr.triList,n);
    std::vector<std::uint16_t> mapped(n);
    for(size_t j=0;j<n;++j) mapped[j]=local ? pr.vertexMap[pr.triList[j]] : pr.triList[j];
    if(raw && fits::topology(mapped)!=fits::topology(ids) && !std::equal(ids.begin(),ids.end(),pr.triList)) return false;
    if(!raw) ids.swap(mapped);
    return *std::max_element(ids.begin(),ids.end())<nv;
}

void MaskBody(CloakInstance& inst, RE::NiAVObject* obj, unsigned depth) {
    if(!obj || depth>16) return;
    if(auto* node=obj->AsNode()) {
        for(auto& child:node->GetChildren()) MaskBody(inst,child.get(),depth+1);
        return;
    }
    auto* shape=obj->AsTriShape();
    if(!shape || !shape->name.c_str()) return;
    auto& geo=shape->GetGeometryRuntimeData();
    auto* skin=geo.skinInstance.get();
    auto* part=skin ? skin->skinPartition.get() : nullptr;
    if(!part || !part->numPartitions || part->numPartitions>256 || !part->partitions.data() ||
       FakeRegistry().contains(part) || HasPrivateDraw(geo,*part)) return;
    const unsigned nv=part->vertexCount ? part->vertexCount : shape->GetTrishapeRuntimeData().vertexCount;
    auto* dev=GetD3DDevice();
    if(!dev || !nv || nv>65535) return;
    const bool live=inst.liveMasks;
    const auto key=reinterpret_cast<std::uintptr_t>(shape);
    if(live) {
        if(!inst.contact.crossings.contains(key) || inst.rejectedMasks.contains(key) || (inst.cut && !inst.cutLeft.contains(key))) return;

        inst.rejectedMasks.insert(key);
    }
    for(size_t m=0;m<(live ? 1u : inst.faceMasks.size());++m) {
        const auto* mask=live ? nullptr : &inst.faceMasks[m];
        if(mask && (!fits::shapeName(mask->name,shape->name.c_str()) || nv!=mask->nv)) continue;
        auto sb=std::make_unique<ShapeBridge>();
        sb->shape.reset(shape);
        sb->origPartition=skin->skinPartition;
        sb->fakePart=std::make_unique<FakePartition>();
        auto& fp=*sb->fakePart;
        fp.parts.assign(part->partitions.data(),part->partitions.data()+part->numPartitions);
        fits::U top=0;
        for(unsigned i=0;i<part->numPartitions;++i) {
            auto& pr=fp.parts[i];
            auto* rd=pr.buffData;
            if(!pr.triangles) continue;
            if(!rd || !rd->indexBuffer || pr.strips) return;
            D3D11_BUFFER_DESC desc{};
            reinterpret_cast<ID3D11Buffer*>(rd->indexBuffer)->GetDesc(&desc);
            const size_t n=size_t(pr.triangles)*3;
            if(desc.ByteWidth!=n*sizeof(std::uint16_t)) return;
            auto ob=std::make_unique<FakePartition::OwnedBuf>();
            auto& ids=ob->indices;
            if(live) {
                if(!DrawnTriangles(pr,nv,ids)) return;
            } else {
                ids.resize(n);
                if(!(rd->rawIndexData && SafeCopy(ids.data(),rd->rawIndexData,desc.ByteWidth))) {
                    std::vector<std::uint32_t> mapped;
                    EmitPartitionTriangles(pr,nv,mapped);
                    if(mapped.size()!=n) return;
                    for(size_t j=0;j<n;++j) ids[j]=std::uint16_t(mapped[j]);
                }
                if(*std::max_element(ids.begin(),ids.end())>=nv) return;
            }
            if(live) ob->live.init(ids);
            else {
                top+=fits::topology(ids);
                if(!mask->apply(ids)) continue;
            }
            D3D11_BUFFER_DESC bd{};
            bd.ByteWidth=desc.ByteWidth;
            bd.Usage=live ? D3D11_USAGE_DEFAULT : D3D11_USAGE_IMMUTABLE;
            bd.BindFlags=D3D11_BIND_INDEX_BUFFER;
            D3D11_SUBRESOURCE_DATA init{ids.data(),0,0};
            if(FAILED(dev->CreateBuffer(&bd,&init,&ob->vb)) || !ob->vb) return;
            if (live) ob->queue=dc::vbq::Open(ob->vb,ReleaseD3DBuf);
            ob->ts=*rd;

            if (!live) ob->ts.rawIndexData=ids.data();
            ob->ts.indexBuffer=reinterpret_cast<REX::W32::ID3D11Buffer*>(ob->vb);
            ob->ts.refCount=kPinnedRefCount;
            ob->origRD=rd;
            pr.buffData=&ob->ts;
            fp.bufs.push_back(std::move(ob));
        }
        if((mask && top!=mask->top) || fp.bufs.empty()) continue;
        fp.Finish(part);
        sb->InstallDraw();
        if(live) {
            inst.rejectedMasks.erase(key);
            spdlog::info("Animated armour mask on '{}' for {:08X}",shape->name.c_str(),inst.actorId);
        }
        inst.maskedShapes.push_back(std::move(sb));
        return;
    }
}

void SyncMasks(CloakInstance& inst,const Config& cfg) {
    (void)cfg;
    if (!inst.maskBody || inst.fit.hidesPart()) return;
    const bool live=inst.hide==HideMode::All && inst.setup.bodyShell && !inst.painted;
    if (live!=inst.liveMasks) {
        if (!live) inst.ClearCrossings();
        inst.maskedShapes.clear();
        inst.rejectedMasks.clear();
        inst.liveMasks=live;
        if (!live && inst.painted && !inst.faceMasks.empty()) MaskBody(inst,inst.maskBody.get(),0);
    }
    if (!live) return;
    std::erase_if(inst.maskedShapes, [](const auto& s) { return !s->OwnsDraw(); });
    for (const auto& hit:inst.contact.crossings) {
        if (!inst.rejectedMasks.contains(hit.first) && (!inst.cut || inst.cutLeft.contains(hit.first)) && std::none_of(inst.maskedShapes.begin(),inst.maskedShapes.end(),[&](const auto& s){
            return reinterpret_cast<std::uintptr_t>(s->shape.get())==hit.first;
        })) {
            MaskBody(inst,inst.maskBody.get(),0);
            break;
        }
    }
    UpdateIndices(inst);
}

}

struct ArmourCut {
    enum State { kBuilding, kBuilt, kFailed, kDrawn };
    dc::cut::ArmourDraw draw;
    std::atomic<int> state{kBuilding};
    std::atomic<bool> busy{true};
    CutFrame frame;
    std::vector<std::uint32_t> capeTris;
    dc::cut::Hide hide = dc::cut::Hide::All;

    struct Target {
        RE::NiPointer<RE::BSTriShape> shape;
        RE::NiPointer<RE::NiSkinPartition> part;
        RE::NiPointer<RE::NiSkinInstance> skin;
        dc::cut::CutBinding binding;
    };
    std::vector<Target> targets;
    std::vector<std::pair<std::size_t, std::uint32_t>> place;
    std::vector<RE::BSTriShape*> worn;

    std::mutex m;
    std::vector<std::shared_ptr<dc::vbq::Queue>> tails, lists;
    bool whole = true, held = false;
    std::vector<std::vector<std::uint16_t>> source;

    struct Cloth {
        std::size_t shapeSlot=0;
        std::shared_ptr<const dc::cut::CapeDraw> layout;
        dc::cut::CapeDraw draw;
        std::shared_ptr<dc::vbq::Queue> vb;
        std::vector<std::shared_ptr<dc::vbq::Queue>> ib;
        std::vector<std::uint8_t> bytes;
        std::vector<fits::U> bridges;
    };
    std::vector<Cloth> cloth;
    std::vector<fits::U> neck;
    dc::cut::CapeCut cape;
    std::vector<float> collarZ;
    float collarStart=dc::Fitting::kCollarStart;
    std::vector<std::uint32_t> visible;
    std::vector<dc::V3> visiblePos;
    bool dynamicCut=false;
    bool under=false, fromHem=false, layered=false, trimArmour=true;
    void Publish(bool cut) {
        std::lock_guard lk(m);
        if (held || (cloth.empty() && (lists.empty() || (!cut && whole)))) return;
        std::vector<dc::vbq::Packet> out;
        const auto list = [&](std::size_t p, const std::vector<std::uint16_t>& ids) {
            out.push_back({lists[p].get(), reinterpret_cast<const std::uint8_t*>(ids.data()), ids.size() * sizeof(ids[0])});
        };
        for (auto& layer : cloth) {
            out.push_back({layer.vb.get(),layer.bytes.data(),layer.bytes.size()});
            for (size_t i=0;i<layer.ib.size();++i) {
                const auto& ids=layer.draw.draw[i];
                out.push_back({layer.ib[i].get(),reinterpret_cast<const std::uint8_t*>(ids.data()),ids.size()*sizeof(ids[0])});
            }
        }
        if (cut) for (std::size_t b = 0; b < draw.buffers.size(); ++b) {
            const auto& u = draw.buffers[b];
            if (u.used) out.push_back({tails[b].get(), u.bytes.data() + std::size_t(u.tailAt) * u.layout.stride, std::size_t(u.used) * u.layout.stride});
        }
        for (std::size_t p = 0; p < lists.size(); ++p) list(p, cut ? draw.pieces[p].draw : draw.pieces[p].whole);
        dc::vbq::PublishTogether(out);
        whole = !cut;
    }

    void Hold() {
        std::lock_guard lk(m);
        if (held) return;
        held = true;
        std::vector<dc::vbq::Packet> out;
        for (auto& layer:cloth) if (layer.layout && !layer.layout->split()) for (size_t i=0;i<layer.ib.size();++i) {
            const auto& ids=layer.layout->draw[i];
            out.push_back({layer.ib[i].get(),reinterpret_cast<const std::uint8_t*>(ids.data()),ids.size()*sizeof(ids[0])});
        }
        for (std::size_t p = 0; p < lists.size(); ++p)
            out.push_back({lists[p].get(), reinterpret_cast<const std::uint8_t*>(source[p].data()), source[p].size() * sizeof(std::uint16_t)});
        dc::vbq::PublishTogether(out);
        whole = false;
    }
    void Release() {
        std::lock_guard lk(m);
        held = false;
    }
    void Drain() {
        for (auto& layer:cloth) {
            dc::vbq::Drain(*layer.vb,render::UploadFullBuffer);
            for (auto& q:layer.ib) dc::vbq::Drain(*q,render::UploadFullBuffer);
        }
        for (auto* v : {&tails, &lists}) for (auto& q : *v) dc::vbq::Drain(*q, render::UploadFullBuffer);
    }
};

namespace {
struct Cost {
    std::mutex m;
    float sum = 0, worst = 0;
    unsigned n = 0;
    void add(float ms) {
        std::lock_guard lk(m);
        sum += ms;
        worst = std::max(worst, ms);
        ++n;
    }
};
Cost& CutCost() {
    static auto* c = new Cost();
    return *c;
}
}

bool TakeCutCost(float& average, float& worst) {
    auto& c = CutCost();
    std::lock_guard lk(c.m);
    if (!c.n) return false;
    average = c.sum / float(c.n);
    worst = c.worst;
    c.sum = c.worst = 0;
    c.n = 0;
    return true;
}

namespace {
void RunCut(ArmourCut& c) {
    if (c.state.load(std::memory_order_acquire) == ArmourCut::kBuilding) {
        const bool ok = c.draw.build();
        if (ok && !c.cloth.empty()) {
            if (c.dynamicCut) c.cape.build(c.frame.cape,c.capeTris,std::move(c.collarZ),c.collarStart);
            for (auto& layer:c.cloth) if (layer.layout) layer.draw=*layer.layout;
        }
        if (ok) for (const auto& p : c.draw.pieces) {
            c.source.push_back(p.source);
            c.source.back().resize(p.whole.size(), 0);
        }
        c.state.store(ok ? ArmourCut::kBuilt : ArmourCut::kFailed, std::memory_order_release);
    } else {
        const auto t0 = std::chrono::steady_clock::now();
        const auto& arm=c.draw.pose(c.frame.mats,c.frame.toTorso);
        const bool active=!c.cloth.empty();
        bool clipped=active && c.dynamicCut && c.cape.solve(c.frame.cape,arm,c.draw.mesh.tris,c.under,c.draw.surface ? c.draw.surface->padSides() : 0u,c.fromHem);
        static const std::vector<fits::U> empty;
        const auto pack=[&](bool use) {
            for (auto& layer:c.cloth) {
                if (!layer.layout) continue;
                auto& d=layer.draw;
                if (!d.frame(use ? &c.cape : nullptr,c.neck,c.layered ? layer.bridges : empty) || !d.pack(layer.bytes)) return false;
                layer.bytes.resize(std::size_t(d.vertexCapacity)*d.layout.stride);
            }
            return true;
        };
        if (active && !pack(clipped)) {
            clipped=false;
            if (!c.under) c.cape.protect.clear();
            if (!pack(false)) { c.busy.store(false,std::memory_order_release); return; }
        }
        const auto& tris=clipped ? c.cape.tris : c.capeTris;
        const bool split=active && c.cloth.front().draw.split();
        if (!split && !c.neck.empty() && c.trimArmour) {
            c.visible.clear();
            for (size_t i=0;i+2<tris.size();i+=3) {
                const auto* v=c.capeTris.data()+(clipped ? 3*c.cape.from[i/3] : i);
                if (!std::binary_search(c.neck.begin(),c.neck.end(),fits::triangle(v[0],v[1],v[2])))
                    c.visible.insert(c.visible.end(),tris.data()+i,tris.data()+i+3);
            }
        }
        c.Publish(c.trimArmour && (!split || c.cloth.front().draw.visible(c.frame.cape,c.visiblePos,c.visible)) &&
                  c.draw.trim(split ? c.visiblePos : clipped ? c.cape.pos : c.frame.cape,
                  !split && c.neck.empty() ? tris : c.visible,c.hide,active && c.dynamicCut ? &c.cape.protect : nullptr));
        CutCost().add(std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    c.busy.store(false, std::memory_order_release);
}

struct CutThread {
    std::mutex m;
    std::condition_variable cv;
    std::deque<std::shared_ptr<ArmourCut>> queue;
};

void SubmitCut(std::shared_ptr<ArmourCut> c, bool first) {
    static CutThread* t = [] {
        auto* n = new CutThread();
        std::thread([n] {
            for (;;) {
                std::shared_ptr<ArmourCut> job;
                {
                    std::unique_lock lk(n->m);
                    n->cv.wait(lk, [n] { return !n->queue.empty(); });
                    job = std::move(n->queue.front());
                    n->queue.pop_front();
                }
                RunCut(*job);
            }
        }).detach();
        return n;
    }();
    {
        std::lock_guard lk(t->m);
        if (first) t->queue.push_front(std::move(c)); else t->queue.push_back(std::move(c));
    }
    t->cv.notify_one();
}

const char* ReadForCut(RE::BSTriShape* shape, dc::cut::ArmourDraw& draw, std::size_t target, std::vector<std::pair<std::size_t, std::uint32_t>>& places) {
    auto* skin = shape->GetGeometryRuntimeData().skinInstance.get();
    auto* part = skin ? skin->skinPartition.get() : nullptr;
    if (!part || !part->numPartitions || part->numPartitions > 256 || !part->partitions.data()) return "no parts";
    if (FakeRegistry().contains(part) || HasPrivateDraw(shape->GetGeometryRuntimeData(), *part)) return "in use already";
    const unsigned nv = part->vertexCount ? part->vertexCount : shape->GetTrishapeRuntimeData().vertexCount;
    if (!nv || nv > 60000) return "too many vertices";
    const RE::BSGraphics::TriShape* first = nullptr;
    VbLayout lay{};
    std::vector<dc::cut::Piece> pieces;
    std::vector<std::pair<std::size_t, std::uint32_t>> place;
    for (std::uint32_t i = 0; i < part->numPartitions; ++i) {
        const auto& pr = part->partitions[i];
        if (!pr.triangles) continue;
        const auto* rd = pr.buffData;
        if (!rd || !rd->rawVertexData || !rd->vertexBuffer) return "no vertices in memory";
        if (!first) {
            first = rd;
            if (!InspectLayout(rd->vertexDesc, rd, pr.vertices, nv, lay)) return "unknown vertex layout";
        } else if (rd->vertexBuffer != first->vertexBuffer) return "its parts have vertices of their own";
        dc::cut::Piece p;
        p.shape = reinterpret_cast<std::uintptr_t>(shape);
        p.buffer = std::uint32_t(draw.buffers.size());
        if (!DrawnTriangles(pr, nv, p.source)) return "its triangles were changed";
        fits::dropFiller(p.source);
        pieces.push_back(std::move(p));
        place.emplace_back(target, i);
    }
    using V = RE::BSGraphics::Vertex;
    if (!first) return "nothing to draw";
    if (lay.count != nv || !lay.posFloat || lay.skinOff == kNoOff || lay.stride > 60) return "unusual vertices";
    const auto& vd = first->vertexDesc;
    if (vd.HasFlag(V::VF_LANDDATA) || vd.HasFlag(V::VF_INSTANCEDATA)) return "unusual vertices";
    dc::cut::Buffer b;
    b.layout.stride = lay.stride;
    b.layout.w = lay.posHasW;
    b.source = nv;
    const auto at = [&](V::Flags f, V::Attribute a, std::uint32_t size, std::uint32_t& out) {
        if (!vd.HasFlag(f)) return true;
        out = vd.GetAttributeOffset(a);
        return out >= 12 && out + size <= lay.stride;
    };
    if (!at(V::VF_UV, V::VA_TEXCOORD0, 4, b.layout.uv) || !at(V::VF_UV_2, V::VA_TEXCOORD1, 4, b.layout.uv2) ||
        !at(V::VF_NORMAL, V::VA_NORMAL, 4, b.layout.normal) || !at(V::VF_TANGENT, V::VA_BINORMAL, 4, b.layout.tangent) ||
        !at(V::VF_COLORS, V::VA_COLOR, 4, b.layout.color) || !at(V::VF_SKINNED, V::VA_SKINNING, 12, b.layout.skin) ||
        !at(V::VF_EYEDATA, V::VA_EYEDATA, 4, b.layout.eye)) return "unusual vertices";
    b.bytes.resize(std::size_t(nv) * lay.stride);
    if (!SafeCopy(b.bytes.data(), first->rawVertexData, b.bytes.size())) return "no vertices in memory";
    draw.buffers.push_back(std::move(b));
    for (auto& p : pieces) draw.pieces.push_back(std::move(p));
    places.insert(places.end(), place.begin(), place.end());
    return nullptr;
}
const char* ReadForCut(RE::BSTriShape* shape, ArmourCut& cut) {
    if (const char* why = ReadForCut(shape, cut.draw, cut.targets.size(), cut.place)) return why;
    const auto& skin = shape->GetGeometryRuntimeData().skinInstance;
    const auto& part = skin->skinPartition;
    cut.targets.push_back({RE::NiPointer<RE::BSTriShape>(shape), part, skin, {part->partitions.data(), part->numPartitions}});
    return nullptr;
}

void WornShapes(const CloakInstance& inst, RE::NiAVObject* obj, const std::unordered_set<std::uintptr_t>& known, std::vector<RE::BSTriShape*>& out, unsigned depth = 0) {
    if (!obj || depth > 16) return;
    if (auto* node = obj->AsNode()) {
        for (auto& child : node->GetChildren()) WornShapes(inst, child.get(), known, out, depth + 1);
        return;
    }
    auto* shape = obj->AsTriShape();
    if (!shape || !known.contains(reinterpret_cast<std::uintptr_t>(shape))) return;
    if (std::any_of(inst.shapes.begin(), inst.shapes.end(), [&](const auto& s) { return s && s->shape.get() == shape; })) return;
    out.push_back(shape);
}
std::vector<RE::BSTriShape*> WornShapes(const CloakInstance& inst, const dc::ArmourSurface& surface) {
    std::unordered_set<std::uintptr_t> known;
    std::uintptr_t last = 0;
    for (const auto& p : surface.points) if (p.shape != last) known.insert(last = p.shape);
    known.erase(0);
    std::vector<RE::BSTriShape*> out;
    WornShapes(inst, inst.cutBody.get(), known, out);
    return out;
}

bool ClothOnGpu() {
    static const bool on = GetModuleHandleW(L"GPUSMPPhysicsNG.dll") != nullptr;
    return on;
}

ID3D11Buffer* MakeBuffer(ID3D11Device* dev, const void* data, std::size_t size, UINT bind) {
    D3D11_BUFFER_DESC bd{};
    bd.ByteWidth = UINT(size);
    bd.Usage = D3D11_USAGE_DEFAULT;
    bd.BindFlags = bind;
    D3D11_SUBRESOURCE_DATA init{data, 0, 0};
    ID3D11Buffer* out = nullptr;
    return FAILED(dev->CreateBuffer(&bd, &init, &out)) ? nullptr : out;
}

std::vector<std::uint16_t> Lengthen(const std::uint16_t* ids, std::size_t n, std::size_t full, std::size_t tiny) {
    std::vector<std::uint16_t> out(ids, ids + n);
    out.reserve(full);
    while (out.size() < full) for (std::size_t k = 0; k < 3; ++k) out.push_back(ids[3 * tiny + k]);
    return out;
}

bool PrepareCapeSpace(ShapeBridge& sb,const ShapeBridge& primary,ID3D11Device* dev,const dc::Fitting& fit) {
    auto& fp=*sb.fakePart;
    if (!dev || !fp.OneBlock()) return false;
    auto& lead=*fp.bufs.front();
    const auto& lay=lead.layout;
    if (!lay.posFloat || !lay.stride || lay.skinOff==kNoOff || !lead.queue) return false;
    using V=RE::BSGraphics::Vertex;
    const auto& vd=lead.ts.vertexDesc;
    if (vd.HasFlag(V::VF_LANDDATA) || vd.HasFlag(V::VF_INSTANCEDATA)) return false;
    dc::cut::Layout l;
    l.stride=lay.stride; l.w=lay.posHasW; l.skin=lay.skinOff; l.normal=lay.normOff; l.tangent=lay.tanOff;
    if (vd.HasFlag(V::VF_UV)) l.uv=vd.GetAttributeOffset(V::VA_TEXCOORD0);
    if (vd.HasFlag(V::VF_UV_2)) l.uv2=vd.GetAttributeOffset(V::VA_TEXCOORD1);
    if (vd.HasFlag(V::VF_COLORS)) l.color=vd.GetAttributeOffset(V::VA_COLOR);
    if (vd.HasFlag(V::VF_EYEDATA)) l.eye=vd.GetAttributeOffset(V::VA_EYEDATA);
    dc::cut::CapeDraw::Lists src;
    std::vector<RE::NiSkinPartition::Partition*> parts;
    for (auto& b:fp.bufs) {
        if (!b->capeQueue || b->indices.empty()) return false;
        RE::NiSkinPartition::Partition* pr=nullptr;
        for (size_t k=0;k<fp.parts.size();++k) if (fp.parts[k].buffData==&b->ts) {
            if (pr) return false;
            pr=&fp.parts[k];
        }
        if (!pr || !pr->triList || 3u*pr->triangles!=b->indices.size()) return false;
        parts.push_back(pr);
        src.push_back(b->indices);
        fits::dropFiller(src.back());
    }
    std::vector<std::uint32_t> links;
    if (&sb!=&primary) for (const auto& x:sb.furLinks) links.push_back(x.primary);
    auto layout=std::make_shared<dc::cut::CapeDraw>();
    if (!layout->build(l,lay.count,src,primary.fakePart->bufs[0]->layout.count,primary.mvIndices,links)) return false;
    auto bytes=lead.cpuBytes;
    if (fit.hidesPart() && (!layout->setParts(primary.partHeights,fit.collarStart(),fit.showCape(),fit.showCollar()) ||
                            !layout->pack(bytes))) return false;
    bytes.resize(std::size_t(l.stride)*layout->vertexCapacity);
    auto* vb=MakeBuffer(dev,bytes.data(),bytes.size(),D3D11_BIND_VERTEX_BUFFER);
    if (!vb) return false;
    std::vector<ID3D11Buffer*> lists;
    for (const auto& ids:layout->draw) {
        auto* ib=MakeBuffer(dev,ids.data(),ids.size()*sizeof(ids[0]),D3D11_BIND_INDEX_BUFFER);
        if (!ib) { for (auto* old:lists) old->Release(); vb->Release(); return false; }
        lists.push_back(ib);
    }
    for (size_t p=0;p<fp.bufs.size();++p) {
        auto& b=*fp.bufs[p];
        auto& pr=*parts[p];
        const auto full=layout->draw[p].size();
        const auto n=src[p].size();
        if (n!=b.indices.size()) { b.indices.resize(n); b.live.init(b.indices); }
        b.padded=Lengthen(b.indices.data(),n,full,n/3-1);
        b.repairedList=Lengthen(pr.triList,n,full,n/3-1);
        b.live.draw.resize(full,0);
        b.ts.rawIndexData=b.padded.data();
        pr.triList=b.repairedList.data();
        pr.triangles=std::uint16_t(full/3);
        dc::vbq::Close(*b.capeQueue);
        b.capeQueue=dc::vbq::Open(lists[p],ReleaseD3DBuf);
        b.ts.indexBuffer=reinterpret_cast<REX::W32::ID3D11Buffer*>(lists[p]);
        if (p==0) {
            dc::vbq::Close(*b.queue);
            b.queue=dc::vbq::Open(vb,ReleaseD3DBuf);
        } else {
            b.vb->Release();
            vb->AddRef();
        }
        if (reinterpret_cast<const void*>(b.ts.rawVertexData)==lead.cpuBytes.data()) b.ts.rawVertexData=bytes.data();
        b.vb=vb;
        b.ts.vertexBuffer=reinterpret_cast<REX::W32::ID3D11Buffer*>(vb);
    }
    lead.cpuBytes.swap(bytes);
    sb.capeLayout=std::move(layout);
    return true;
}

void FallbackParts(ShapeBridge& sb,const dc::Fitting& fit) {
    if (!sb.fakePart) return;
    for (auto& buf:sb.fakePart->bufs) {
        auto& b=*buf;
        if (!b.capeQueue || b.indices.empty()) continue;
        if (b.ts.rawIndexData==b.indices.data()) {
            b.padded=b.indices;
            b.ts.rawIndexData=b.padded.data();
        }
        const auto keep=[&](std::uint16_t v) {
            return v<sb.partHeights.size() && (sb.partHeights[v]>fit.collarStart() ? fit.showCollar() : fit.showCape());
        };
        for (size_t j=0;j+2<b.indices.size();j+=3)
            if (!keep(b.indices[j]) || !keep(b.indices[j+1]) || !keep(b.indices[j+2]))
                b.indices[j+1]=b.indices[j+2]=b.indices[j];
        b.live.init(b.indices);
        b.capeQueue->publish(reinterpret_cast<const std::uint8_t*>(b.indices.data()),b.indices.size()*sizeof(b.indices[0]));
        if (render::OnRenderThread()) dc::vbq::Drain(*b.capeQueue,render::UploadFullBuffer);
    }
}

bool ShowParts(ShapeBridge& sb,const std::vector<fits::U>& neck,bool layered,bool force,
               std::vector<dc::vbq::Packet>* batch = nullptr) {
    if (!sb.capeLayout || !sb.capeLayout->split()) return false;
    auto& fp=*sb.fakePart;
    auto& ob=*fp.bufs.front();
    const bool bridges=layered && !sb.furBridges.empty();
    const bool changed=bridges!=sb.partBridges || neck!=sb.partNeck;
    if (changed) {
        if (!bridges && neck.empty()) sb.localDraw.reset();
        else {
            static const std::vector<fits::U> empty;
            if (!sb.localDraw) sb.localDraw=std::make_unique<dc::cut::CapeDraw>(*sb.capeLayout);
            if (!sb.localDraw->frame(nullptr,neck,bridges ? sb.furBridges : empty)) return false;
        }
        sb.partBridges=bridges;
        sb.partNeck=neck;
    }
    const auto& d=sb.localDraw ? *sb.localDraw : *sb.capeLayout;
    if (!d.pack(ob.cpuBytes)) return false;
    ob.cpuBytes.resize(std::size_t(d.vertexCapacity)*d.layout.stride);
    if (!force && !changed) return false;
    std::vector<dc::vbq::Packet> own;
    auto& packets = batch ? *batch : own;
    packets.push_back({ob.queue.get(),ob.cpuBytes.data(),ob.cpuBytes.size()});
    for (size_t i=0;i<fp.bufs.size();++i) {
        const auto& ids=d.draw[i];
        packets.push_back({fp.bufs[i]->capeQueue.get(),reinterpret_cast<const std::uint8_t*>(ids.data()),ids.size()*sizeof(ids[0])});
    }
    if (batch) return true;
    dc::vbq::PublishTogether(packets);
    if (render::OnRenderThread()) {
        dc::vbq::Drain(*ob.queue,render::UploadFullBuffer);
        for (const auto& b:fp.bufs) dc::vbq::Drain(*b->capeQueue,render::UploadFullBuffer);
    }
    return true;
}

bool AttachCut(CloakInstance& inst, ArmourCut& cut) {
    auto* dev = GetD3DDevice();
    if (!dev) return false;
    const auto& d = cut.draw;
    if (d.buffers.size() != cut.targets.size() || d.pieces.size() != cut.place.size()) return false;
    std::vector<std::uint8_t> local(d.pieces.size());
    std::vector<std::unique_ptr<ShapeBridge>> made;
    std::vector<std::shared_ptr<dc::vbq::Queue>> tails(d.buffers.size()), lists(d.pieces.size());
    for (std::size_t t = 0; t < cut.targets.size(); ++t) {
        auto* shape = cut.targets[t].shape.get();
        auto* part = cut.targets[t].part.get();
        auto* skin = shape->GetGeometryRuntimeData().skinInstance.get();
        const auto& binding = cut.targets[t].binding;
        if (!skin || skin != cut.targets[t].skin.get() || !part || skin->skinPartition.get() != part ||
            FakeRegistry().contains(part) || !binding.matches(part->partitions.data(), part->numPartitions) ||
            HasPrivateDraw(shape->GetGeometryRuntimeData(), *part)) return false;
        for (std::size_t i = 0; i < t; ++i) if (skin == cut.targets[i].skin.get()) return false;
        const auto& u = d.buffers[t];
        if ((part->vertexCount ? part->vertexCount : shape->GetTrishapeRuntimeData().vertexCount) != u.source) return false;
        for (std::size_t p = 0; p < d.pieces.size(); ++p) {
            if (cut.place[p].first != t) continue;
            if (d.pieces[p].buffer != t || !binding.checkPiece(part->partitions.data(), cut.place[p].second,
                    d.pieces[p].source.size(), u.source, fits::partitionLocal, local[p])) return false;
        }
        auto sb = std::make_unique<ShapeBridge>();
        sb->shape.reset(shape);
        sb->origPartition = skin->skinPartition;
        sb->fakePart = std::make_unique<FakePartition>();
        auto& fp = *sb->fakePart;
        fp.parts.assign(part->partitions.data(), part->partitions.data() + part->numPartitions);
        auto* vb = MakeBuffer(dev, u.bytes.data(), u.bytes.size(), D3D11_BIND_VERTEX_BUFFER);
        if (!vb) return false;
        for (std::size_t p = 0; p < d.pieces.size(); ++p) {
            if (cut.place[p].first != t) continue;
            const auto& q = d.pieces[p];
            auto& pr = fp.parts[cut.place[p].second];
            auto ob = std::make_unique<FakePartition::OwnedBuf>();
            ob->vb = vb;
            if (tails[t]) vb->AddRef();
            else tails[t] = ob->queue = dc::vbq::Open(vb, ReleaseD3DBuf, u.tailAt * u.layout.stride);
            ob->ts = *pr.buffData;
            ob->ts.refCount = kPinnedRefCount;
            ob->origRD = pr.buffData;
            fp.bufs.push_back(std::move(ob));
            auto& b = *fp.bufs.back();
            auto* ib = MakeBuffer(dev, q.whole.data(), q.whole.size() * sizeof(std::uint16_t), D3D11_BIND_INDEX_BUFFER);
            if (!ib) return false;
            lists[p] = b.capeQueue = dc::vbq::Open(ib, ReleaseD3DBuf);
            const auto tiny = [&](auto&& vertex) {
                std::size_t best = 0;
                float least = 1e30f;
                for (std::size_t k = 0; k + 2 < q.source.size(); k += 3) {
                    dc::V3 v[3];
                    for (int e = 0; e < 3; ++e) std::memcpy(&v[e], u.bytes.data() + std::size_t(vertex(k + e)) * u.layout.stride, sizeof(dc::V3));
                    const float a = dc::len2(dc::cross(v[1] - v[0], v[2] - v[0]));
                    if (a > 1e-8f && a < least) { least = a; best = k / 3; }
                }
                return best;
            };
            const std::size_t n = q.source.size();
            b.indices = Lengthen(q.source.data(), n, q.whole.size(), tiny([&](std::size_t k) { return q.source[k]; }));
            b.repairedList = Lengthen(pr.triList, n, q.whole.size(),
                                      tiny([&](std::size_t k) { return local[p] ? pr.vertexMap[pr.triList[k]] : pr.triList[k]; }));
            b.ts.vertexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(vb);
            b.ts.indexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(ib);
            b.ts.rawIndexData = b.indices.data();
            pr.triList = b.repairedList.data();
            pr.triangles = std::uint16_t(q.whole.size() / 3);
            pr.buffData = &b.ts;
        }
        made.push_back(std::move(sb));
    }

    for (std::size_t t = 0; t < made.size(); ++t) {
        auto& sb = *made[t];
        auto& fp = *sb.fakePart;
        fp.Finish(cut.targets[t].part.get());
        sb.InstallDraw();
        inst.cutShapes.push_back(std::move(made[t]));
    }
    std::size_t tris = 0, room = 0;
    for (const auto& p : d.pieces) { tris += p.source.size() / 3; room += p.whole.size() / 3; }
    spdlog::info("armour cut: {} shape(s) of {:08X}, {} triangles, {} drawn with the split (every {:.0f} units) and room for the cut",
                 cut.targets.size(), inst.actorId, tris, room, d.step);
    std::lock_guard lk(cut.m);
    cut.tails = std::move(tails);
    cut.lists = std::move(lists);
    return true;
}

constexpr std::uint32_t kCutTries = 6;

bool OnCutStep(const ShapeBridge& sb) {
    return sb.capeLayout ? sb.linkedDraw : sb.furBridges.empty();
}

void SyncCut(CloakInstance& inst, const Config& cfg) {
    (void)cfg;

    if (inst.cutLost > kCutTries && ++inst.cutKept > 600) { inst.cutLost = kCutTries; inst.cutKept = 0; }
    const bool dynamicCut=inst.hideCape || inst.setup.hideCollar || inst.tuckUnder;
    const bool cape=(dynamicCut || (inst.fit.hidesPart() && inst.hide!=HideMode::Nothing)) &&
                    !inst.shapes.empty() && inst.shapes[0]->capeLayout;
    if (inst.cut && inst.cut->trimArmour!=(inst.hide!=HideMode::Nothing)) inst.DropCut();
    if ((!cape && (inst.hide==HideMode::Nothing || inst.fit.hidesPart())) || !inst.setup.bodyShell || inst.painted || !inst.cutBody || inst.cutLost > kCutTries) {
        inst.DropCut();
        return;
    }
    auto& f = inst.cutFrame;
    if (!f.surface) {
        if (inst.cut && (!inst.cut->cloth.empty() || ++inst.cutIdle > 20)) HoldCut(inst);
        return;
    }
    inst.cutIdle = 0;
    if (inst.cut) {
        const bool lost = std::any_of(inst.cutShapes.begin(), inst.cutShapes.end(), [](const auto& s) {
            return !s->OwnsDraw();
        });
        inst.cutLost += lost;
        inst.cutKept = lost ? 0 : inst.cutKept + 1;
        if (inst.cutKept > 600) inst.cutLost = 0;
        if (lost) inst.DropCut();
        else if (inst.cut->draw.surface != f.surface) {
            if (inst.cut->busy.load(std::memory_order_acquire)) return;
            if (inst.cut->state.load(std::memory_order_acquire) != ArmourCut::kDrawn || WornShapes(inst, *f.surface) != inst.cut->worn ||
                !inst.cut->draw.rebase(f.surface)) inst.DropCut();
        }
    }
    if (inst.cutRefused == f.surface) return;
    if (!inst.cut) {
        if (inst.liveMasks) { inst.ClearCrossings(); inst.maskedShapes.clear(); }
        auto cut = std::make_shared<ArmourCut>();
        cut->draw.surface = f.surface;
        cut->draw.mats = f.mats;
        cut->draw.wholeCloth = ClothOnGpu();
        cut->worn = WornShapes(inst, *f.surface);
        inst.cutLeft.clear();
        for (auto* shape : cut->worn) if (const char* why = ReadForCut(shape, *cut)) {
            spdlog::info("armour cut: '{}' is left whole ({})", shape->name.c_str() ? shape->name.c_str() : "?", why);
            inst.cutLeft.insert(reinterpret_cast<std::uintptr_t>(shape));
        }
        if (cut->targets.empty()) { inst.cutRefused = f.surface; return; }
        cut->capeTris = inst.shapes[0]->mvIndices;
        cut->trimArmour=inst.hide!=HideMode::Nothing;
        cut->under=inst.tuckUnder && !inst.noFit;
        cut->fromHem=inst.hideCape;
        cut->dynamicCut=dynamicCut;
        if (cape) {
            if (inst.setup.hideCollar) {
                cut->collarZ=inst.collarZ;
                cut->collarStart=inst.fit.collarStart();
            }
            cut->frame.cape=inst.cutSkin.size()==f.cape.size() ? inst.cutSkin : f.cape;
            for (std::size_t i=0;i<inst.shapes.size();++i) {
                auto& sb=*inst.shapes[i];
                if (!OnCutStep(sb)) continue;
                auto& layer=cut->cloth.emplace_back();
                layer.shapeSlot=i;
                layer.layout=sb.capeLayout;
                layer.vb=sb.fakePart->bufs[0]->queue;
                if (!layer.layout) continue;
                layer.bridges=sb.furBridges;
                for (auto& b:sb.fakePart->bufs) layer.ib.push_back(b->capeQueue);
            }
        }
        inst.cut = cut;
        inst.cutKept = 0;
        SubmitCut(std::move(cut), inst.actorId == 0x14);
        return;
    }
    auto& cut = *inst.cut;
    if (cut.busy.load(std::memory_order_acquire)) return;
    if (const int s = cut.state.load(std::memory_order_acquire); s != ArmourCut::kDrawn) {
        if (s != ArmourCut::kBuilt || (cut.trimArmour && !AttachCut(inst, cut))) {
            spdlog::info("armour cut: not possible for {:08X}, whole faces are hidden instead", inst.actorId);
            inst.DropCut();
            inst.cutRefused = f.surface;
            return;
        }
        cut.state.store(ArmourCut::kDrawn, std::memory_order_release);
    }
    cut.hide = inst.hide==HideMode::Spikes ? dc::cut::Hide::Spikes : dc::cut::Hide::All;
    if (!cut.cloth.empty()) {
        cut.layered=inst.layered;
        cut.neck.clear();
        if (HidesNeck(inst)) cut.neck=inst.contact.neckHits;
        for (auto& layer:cut.cloth) {
            const auto& ob=*inst.shapes[layer.shapeSlot]->fakePart->bufs[0];
            const auto n=layer.layout ? std::size_t(ob.layout.count)*ob.layout.stride : ob.cpuBytes.size();
            layer.bytes.assign(ob.cpuBytes.begin(),ob.cpuBytes.begin()+std::ptrdiff_t(n));
        }
    }
    std::swap(cut.frame, f);
    f.surface.reset();
    cut.Release();
    cut.busy.store(true, std::memory_order_release);
    if (!render::FlushInstalled() || (cut.cloth.empty() && render::OnRenderThread())) {
        RunCut(cut);
        cut.Drain();
    } else SubmitCut(inst.cut, inst.actorId == 0x14);
}

void KeepForCut(CloakInstance& inst, const dc::FrameInput& in, const dc::SimParams& p) {
    auto& f = inst.cutFrame;
    auto& contact = inst.contact;
    const auto& primary = *inst.shapes[0];
    f.surface.reset();
    dc::M34 inv{};
    if (!dc::invertAffine(in.spine2World, inv)) return;
    if (contact.drawn.size() == inst.mesh->shapes[0].verts.size()) f.cape.swap(contact.drawn);
    else {
        thread_local std::vector<dc::V3> pos, nrm;
        if (!contact.active) {
            if (inst.sheetMode) inst.sheet.writeLocal(pos, nrm);
            else inst.sim.writeLocal(in.spine2World, in.cameraDist, p, pos, nrm);
        }

        const bool fitted = inst.sheetMode && !primary.wrapsChest && (inst.manualSkin.empty() || inst.refitSculpt) &&
            primary.driveBoneNode.get() == inst.spine2Node.get();
        dc::DrawnCape(*inst.mesh, contact.active ? contact.pos : pos, contact.active ? contact.normal : nrm,
                      primary.invS2bSpine2.mul(inst.invRefAlign), in, primary.mvSkin,
                      !fitted && inst.cutSkin.size() == primary.mvSkin.size() ? &inst.cutSkin : nullptr, f.cape);
        if (f.cape.empty()) return;
    }
    if (!primary.tuckPoints.empty() && primary.tuckPoints.size()==f.cape.size())
        for (size_t i=0;i<f.cape.size();++i) primary.tuckPoints[i].apply(f.cape[i]);
    f.mats = in.armourMats;
    f.toTorso = inv;
    f.surface = in.armour;
}

}

static void HoldCut(CloakInstance& inst) {
    if (!inst.cut || inst.cut->held) return;
    inst.cut->Hold();
    for (auto& layer:inst.cut->cloth) {
        if (!layer.layout) continue;
        auto& sb=*inst.shapes[layer.shapeSlot];
        sb.pairedIndices=false;
        if (sb.capeLayout && sb.capeLayout->split()) {
            ShowParts(sb,{},inst.layered,true);
            continue;
        }
        for (auto& b:sb.fakePart->bufs) b->live.update(b->indices,{});
    }
    if (render::OnRenderThread()) inst.cut->Drain();
}

void CloakInstance::DropCut() {
    if (!cut) return;
    HoldCut(*this);
    cut->targets.clear();
    cutShapes.clear();
    cutLeft.clear();
    cut.reset();
}

namespace {
void MatchArmor(RE::NiAVObject* obj,unsigned depth,float weight,std::vector<fits::Check>& pending,
                fits::ArmorBlend& blend,std::vector<std::string>& refusal) {
    if(!obj || depth>16 || pending.empty()) return;
    if(auto* node=obj->AsNode()) {
        for(auto& child:node->GetChildren()) MatchArmor(child.get(),depth+1,weight,pending,blend,refusal);
        return;
    }
    auto* shape=obj->AsTriShape();
    if(!shape || !shape->name.c_str()) return;
    auto* skin=shape->GetGeometryRuntimeData().skinInstance.get();
    auto* part=skin ? CollisionPartition(skin->skinPartition.get()) : nullptr;
    const unsigned n=part && part->vertexCount ? part->vertexCount : shape->GetTrishapeRuntimeData().vertexCount;
    const auto* name=shape->name.c_str();
    for(auto it=pending.begin();it!=pending.end();++it) {
        const auto index=it-pending.begin();
        auto* why=refusal.empty() ? nullptr : &refusal[index];
        if(!fits::shapeName(it->id.name,name)) {
            if(why && why->empty() && it->id.nv==n) *why=std::format("name differs, same count on '{}'",name);
            continue;
        }
        if(!part || !part->numPartitions || part->numPartitions>256 || !part->partitions.data()) {
            if(why) *why=std::format("'{}' missing skin partitions",name);
            continue;
        }
        if(it->id.nv!=n) {
            if(why) *why=std::format("'{}' has {} vertices",name,n);
            continue;
        }
        std::vector<std::uint32_t> ids;
        std::vector<std::uint16_t> global;
        bool full=true;
        for(unsigned i=0;i<part->numPartitions;++i) {
            auto& pr=part->partitions[i];
            EmitPartitionTriangles(pr,n,ids);

            if (pr.strips || (pr.triangles && !pr.triList)) full=false;
            else if (pr.triangles) global.insert(global.end(),pr.triList,pr.triList+3u*pr.triangles);
        }
        const bool validGlobal=full && !global.empty() && *std::max_element(global.begin(),global.end())<n;
        const auto rawTop=validGlobal ? fits::topology(global) : 0;
        if(!validGlobal || rawTop!=it->id.top) {
            const auto mappedTop=fits::topology(ids);
            if(ids.empty() || mappedTop!=it->id.top) {
                if(why) *why=std::format("'{}' topology {:016x} / {:016x}",name,rawTop,mappedTop);
                continue;
            }
        }

        std::vector<dc::V3> pos;
        std::vector<std::uint8_t> buf;
        const void* last=nullptr;
        for(unsigned i=0;i<part->numPartitions;++i) {
            auto& pr=part->partitions[i];
            auto* rd=pr.buffData;
            VbLayout lay;
            if(!rd || !rd->rawVertexData || rd->rawVertexData==last ||
               !InspectLayout(rd->vertexDesc,rd,pr.vertices,n,lay) || lay.count!=n) continue;
            buf.resize(size_t(n)*lay.stride);
            if(!SafeCopy(buf.data(),rd->rawVertexData,buf.size())) continue;
            last=rd->rawVertexData;
            pos.resize(n);
            for(unsigned j=0;j<n;++j) pos[j]=ReadPos(buf.data()+size_t(j)*lay.stride,lay.posFloat);
            float effective=weight;
            if(!blend.matchPart(*it,pos,weight,&effective)) continue;
            blend.observe(*it,effective);
            if(!refusal.empty()) refusal.erase(refusal.begin()+index);
            pending.erase(it);
            return;
        }
        if(why) *why=std::format("'{}' {}",name,pos.empty() ? "no complete CPU vertex buffer" : "position signature differs");
    }
}

void ApplySculpt(CloakInstance& inst,std::vector<dc::ShapeMeshInput>& inputs,const std::vector<dc::V3>& offsets) {
    using namespace dc;

    const auto& rest=inputs.front().pos;
    const auto map=inst.refAlign.mul(inst.shapes.front()->s2bSpine2);
    std::unordered_map<std::uint64_t,std::vector<unsigned>> grid;
    auto bucket=[](V3 v) {
        auto cell=[](float x){return fits::U(int(std::floor(x/5.f)))&0xfffffull;};
        return (cell(v.x)<<40)|(cell(v.y)<<20)|cell(v.z);
    };
    if(inputs.size()>1) for(unsigned j=0;j<rest.size();++j) grid[bucket(rest[j])].push_back(j);
    inst.manualSkin.resize(inputs.size());
    for(size_t si=inputs.size();si-- >0;) {
        auto& mesh=inputs[si];
        const auto& sb=*inst.shapes[si];
        if(sb.driveBoneNode.get()!=inst.spine2Node.get()) continue;
        for(size_t v=0;v<mesh.pos.size();++v) {
            V3 move{};
            if(si==0) move=map.vec(offsets[v]);
            else if (v<mesh.hideVertex.size() && mesh.hideVertex[v]<offsets.size())
                move=map.vec(offsets[mesh.hideVertex[v]]);
            else {
                float sum=0;
                for(int x=-1;x<=1;++x) for(int y=-1;y<=1;++y) for(int z=-1;z<=1;++z) {
                    auto it=grid.find(bucket(mesh.pos[v]+V3{5.f*x,5.f*y,5.f*z}));
                    if(it==grid.end()) continue;
                    for(auto j:it->second) {
                        auto d=mesh.pos[v]-rest[j];
                        float r=dot(d,d);
                        if(r>=25.f) continue;
                        float w=(25.f-r)/(r+.02f);
                        move+=map.vec(offsets[j])*w;
                        sum+=w;
                    }
                }
                if(sum>0) move=move/sum;
            }
            mesh.pos[v]+=move;
            mesh.skinPos[v]+=si==0 ? offsets[v] : sb.invS2bSpine2.vec(inst.invRefAlign.vec(move));
        }
        inst.manualSkin[si]=mesh.skinPos;
        mesh.normal.clear();
    }
}

bool SubdivideAttachedShape(ShapeBridge& sb, dc::ShapeMeshInput& smi, const dc::M34& skinToRef,
                            ID3D11Device* dev, int level, bool isFur, std::vector<dc::V3>* manualSkinSlot) {
    if (level <= 0) return false;
    auto skip = [&](const char* why) {
        spdlog::info("'{}': mesh detail {}x skipped ({})", smi.name, level, why);
        return false;
    };
    if (!dev || !sb.fakePart) return skip("no buffer");
    if (!sb.fakePart->OneBlock() || sb.fakePart->bufs.empty()) return skip("split vertex blocks");
    if (!sb.furLinks.empty()) return skip("linked fur shell");
    auto& fp = *sb.fakePart;
    auto& lead = *fp.bufs[0];
    const auto& lay = lead.layout;
    if (lay.count == 0 || lay.count != smi.skinPos.size() || lay.stride < 12 || lay.stride > 256 || !lead.queue) {
        return skip("unsupported layout");
    }

    using V = RE::BSGraphics::Vertex;
    const auto& vd = lead.ts.vertexDesc;
    if (vd.HasFlag(V::VF_LANDDATA) || vd.HasFlag(V::VF_INSTANCEDATA)) return skip("unsupported vertex flags");

    dc::subdivide::BufferLayout bl{};
    bl.stride = lay.stride;
    bl.posFloat = lay.posFloat;
    bl.posHasW = lay.posHasW;
    bl.normal = lay.normOff;
    bl.tangent = lay.tanOff;
    bl.skin = lay.skinOff;
    const std::uint32_t posBytes = lay.posFloat ? 12u : 8u;
    const auto queryAttr = [&](V::Flags f, V::Attribute a, std::uint32_t size, std::uint32_t& out) {
        if (!vd.HasFlag(f)) return;
        const std::uint32_t at = vd.GetAttributeOffset(a);
        if (at >= posBytes && at + size <= lay.stride) out = at;
    };
    queryAttr(V::VF_UV, V::VA_TEXCOORD0, 4u, bl.uv);
    queryAttr(V::VF_UV_2, V::VA_TEXCOORD1, 4u, bl.uv2);
    queryAttr(V::VF_COLORS, V::VA_COLOR, 4u, bl.color);
    queryAttr(V::VF_EYEDATA, V::VA_EYEDATA, 4u, bl.eye);

    std::vector<RE::NiSkinPartition::Partition*> targetParts;
    std::vector<std::vector<std::uint16_t>> partIds;
    std::size_t totalIds = 0;
    targetParts.reserve(fp.bufs.size());
    partIds.reserve(fp.bufs.size());
    for (std::size_t bi = 0; bi < fp.bufs.size(); ++bi) {
        auto& b = *fp.bufs[bi];
        RE::NiSkinPartition::Partition* pr = nullptr;
        for (std::size_t pi = 0; pi < fp.parts.size(); ++pi) {
            if (fp.parts[pi].buffData != &b.ts) continue;
            if (pr) { pr = nullptr; break; }
            pr = &fp.parts[pi];
        }
        if (!pr || pr->strips != 0 || pr->triangles == 0) return skip("unsupported partition");
        std::vector<std::uint16_t> ids;
        if (b.capeQueue && !b.indices.empty()) {
            ids = b.indices;
        } else if (!DrawnTriangles(*pr, lay.count, ids)) {
            return skip("unreadable indices");
        }
        if (bi == 0 && !sb.patches.empty() && ids.size() >= sb.patches.size()) {
            const std::size_t mainEnd = ids.size() - sb.patches.size();
            std::vector<std::uint16_t> cleaned;
            cleaned.reserve(ids.size());
            for (std::size_t t = 0; t + 2 < mainEnd; t += 3) {
                const std::uint16_t i0 = ids[t], i1 = ids[t + 1], i2 = ids[t + 2];
                if (i0 == i1 || i1 == i2 || i2 == i0 || i0 >= lay.count || i1 >= lay.count || i2 >= lay.count) continue;
                cleaned.push_back(i0);
                cleaned.push_back(i1);
                cleaned.push_back(i2);
            }
            fits::dropFiller(cleaned);
            cleaned.insert(cleaned.end(), ids.begin() + std::ptrdiff_t(mainEnd), ids.end());
            ids.swap(cleaned);
        } else {
            std::vector<std::uint16_t> cleaned;
            cleaned.reserve(ids.size());
            for (std::size_t t = 0; t + 2 < ids.size(); t += 3) {
                const std::uint16_t i0 = ids[t], i1 = ids[t + 1], i2 = ids[t + 2];
                if (i0 == i1 || i1 == i2 || i2 == i0 || i0 >= lay.count || i1 >= lay.count || i2 >= lay.count) continue;
                cleaned.push_back(i0);
                cleaned.push_back(i1);
                cleaned.push_back(i2);
            }
            fits::dropFiller(cleaned);
            ids.swap(cleaned);
        }
        totalIds += ids.size();
        targetParts.push_back(pr);
        partIds.push_back(std::move(ids));
    }
    if (totalIds < 3 || partIds[0].size() < sb.patches.size()) return skip("no valid triangles");

    std::vector<std::uint8_t> bytes = lead.cpuBytes;
    if (manualSkinSlot && manualSkinSlot->size() == lay.count) {
        for (std::uint32_t v = 0; v < lay.count; ++v) {
            WritePos(bytes.data() + std::size_t(v) * lay.stride, (*manualSkinSlot)[v], lay.posFloat);
        }
    }
    std::vector<std::uint8_t> drivePal = lead.vertDrivePal;
    dc::ShapeMeshInput smiCopy = smi;
    std::vector<std::uint8_t> mirCopy = sb.mirrored;
    dc::subdivide::RuntimeResult res{};
    if (!dc::subdivide::SubdivideRuntimeShape(level, isFur ? 1 : 3, bl, bytes, drivePal, partIds,
                                               sb.patches.size() / 3, smiCopy, mirCopy, skinToRef, res) ||
        res.passes <= 0) {
        return skip("already dense or over limit");
    }

    ID3D11Buffer* newVb = MakeBuffer(dev, bytes.data(), bytes.size(), D3D11_BIND_VERTEX_BUFFER);
    if (!newVb) return false;
    std::vector<ID3D11Buffer*> newIbs;
    newIbs.reserve(partIds.size());
    for (const auto& ids : partIds) {
        ID3D11Buffer* ib = MakeBuffer(dev, ids.data(), ids.size() * sizeof(std::uint16_t), D3D11_BIND_INDEX_BUFFER);
        if (!ib) {
            for (auto* oldIb : newIbs) oldIb->Release();
            newVb->Release();
            return false;
        }
        newIbs.push_back(ib);
    }

    lead.cpuBytes.swap(bytes);
    lead.vertDrivePal.swap(drivePal);
    lead.layout.count = res.newVerts;
    dc::vbq::Close(*lead.queue);
    lead.queue = dc::vbq::Open(newVb, ReleaseD3DBuf);
    lead.vb = newVb;
    lead.ts.vertexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(newVb);
    lead.ts.rawVertexData = lead.cpuBytes.data();

    for (std::size_t k = 1; k < fp.bufs.size(); ++k) {
        auto& b = *fp.bufs[k];
        if (b.vb) b.vb->Release();
        newVb->AddRef();
        b.vb = newVb;
        b.layout.count = res.newVerts;
        b.ts.vertexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(newVb);
        b.ts.rawVertexData = lead.cpuBytes.data();
    }

    for (std::size_t k = 0; k < fp.bufs.size(); ++k) {
        auto& b = *fp.bufs[k];
        auto* pr = targetParts[k];
        b.indices = std::move(partIds[k]);
        b.repairedList = b.indices;
        b.live.init(b.indices);
        if (b.capeQueue) dc::vbq::Close(*b.capeQueue);
        b.capeQueue = dc::vbq::Open(newIbs[k], ReleaseD3DBuf);
        b.ts.indexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(newIbs[k]);
        b.ts.rawIndexData = b.indices.data();
        pr->triList = b.repairedList.data();
        pr->triangles = std::uint16_t(b.indices.size() / 3);
        pr->vertices = std::uint16_t(res.newVerts);
        pr->vertexMap = nullptr;
        pr->weights = nullptr;
        pr->bonePalette = nullptr;
    }

    smi = std::move(smiCopy);
    sb.mirrored = std::move(mirCopy);
    sb.patches = std::move(res.patches);
    sb.slots.resize(res.newVerts);
    for (std::uint32_t v = 0; v < res.newVerts; ++v) sb.slots[v] = {0, v};
    sb.mvIndices = smi.indices;
    sb.mvIndices.insert(sb.mvIndices.end(), sb.patches.begin(), sb.patches.end());
    sb.mvSkin = smi.skin;
    if (manualSkinSlot && !manualSkinSlot->empty()) *manualSkinSlot = smi.skinPos;
    sb.fakePart->Finish(sb.origPartition.get(), res.newVerts);
    spdlog::info("'{}': mesh detail {}x ({} -> {} verts, {} -> {} tris)",
                 smi.name, res.passes, res.origVerts, res.newVerts, res.origTris, res.newTris);
    return true;
}

void ApplyFitting(CloakInstance& inst,std::vector<dc::ShapeMeshInput>& inputs,const std::vector<dc::M34>& refOf,const dc::ArmourSurface* under) {
    if (inst.fit.hidesPart()) for (std::size_t i=0;i<inputs.size() && i<inst.shapes.size();++i) {
        auto& heights=inst.shapes[i]->partHeights;
        heights.reserve(inputs[i].pos.size());
        for (const auto& p:inputs[i].pos) heights.push_back(p.z);
    }
    if (inst.setup.hideCollar && !inputs.empty()) {
        inst.collarZ.reserve(inputs.front().pos.size());
        for (const auto& p:inputs.front().pos) inst.collarZ.push_back(p.z);
    }
    const bool seat = inst.tuckUnder && !inst.fit.showCollar();
    if (inputs.empty() || refOf.size()!=inputs.size()) return;
    dc::PointWarp warp;
    if (inst.fit.points.enabled) {
        const auto faces = under ? under->facesFor(inst.refAlign, inst.tuckUnder) : dc::ArmourFaces{};
        warp.build(inst.fit.points, inputs.front().pos, inputs.front().indices, inst.fit.collarStart(),
                   inst.fit.showCollar(), inst.fit.showCape(), &faces);
        if (warp.active()) {
            warp.fasten(inputs.front());
            inst.loose = !under || !under->faces;
            inst.laidOn = inst.loose ? 0 : under->shapeAtRest;
        } else {
            inst.fit.points.enabled = false;
            spdlog::info("'{}': has no part its points belong to, the sliders apply",inst.label);
        }
    }
    if (!inst.fit.transforms() && !seat) return;
    const float hem = dc::Fitting::hemZ(inputs.front().pos);
    for (std::size_t si=0;si<inputs.size();++si) {
        auto& mesh=inputs[si];
        dc::M34 back{};
        if (dc::invertAffine(refOf[si],back)) {
            auto* points=seat && !warp.edge() && si<inst.shapes.size() && inst.shapes[si] ? &inst.shapes[si]->tuckPoints : nullptr;
            if (points) { points->clear(); points->reserve(mesh.pos.size()); }
            for (std::size_t v=0;v<mesh.pos.size();++v) {
                const auto to=inst.fit.points.enabled ? warp.at(mesh.pos[v]) : inst.fit.at(mesh.pos[v],hem);
                if (points) points->push_back(dc::TuckPoint::from(inst.fit,mesh.pos[v],to));
                mesh.skinPos[v]+=back.vec(to-mesh.pos[v]);
                mesh.pos[v]=to;
            }
            mesh.normal.clear();
        }
        if (si<inst.manualSkin.size() && !inst.manualSkin[si].empty()) inst.manualSkin[si]=mesh.skinPos;
        inst.fittedSkin.push_back(mesh.skinPos);
    }
    if (inst.fit.points.enabled) {
        inst.manualSkin = std::move(inst.fittedSkin);
        inst.refitSculpt = false;
    }
    spdlog::info("'{}': {} fitting applied to {} shape(s)",inst.label,inst.fit.points.enabled ? "point" : "own",inputs.size());
}

struct Wearer {
    RE::NiAVObject* body=nullptr;
    const char* models[2]{};
    bool female=false;
    float weight=1.f;
};
void LoadSculpt(const Wearer& who,CloakInstance& inst,std::vector<dc::ShapeMeshInput>& inputs,bool singleWeight) {
    auto& primary=inputs.front();
    const bool female=who.female;
    if(!who.body || inst.shapes.front()->driveBoneNode.get()!=inst.spine2Node.get()) return;
    const auto top=fits::topology(primary.indices);
    const float weight=who.weight;
    const std::filesystem::path data=L"Data\\SKSE\\Plugins";
    std::filesystem::path local;
    wchar_t module[1024];
    if (auto h=GetModuleHandleW(L"DynamicCloaks.dll")) {
        auto n=GetModuleFileNameW(h,module,1024);
        if(n && n<1024) local=std::filesystem::path(module).parent_path();
    }

    std::vector<dc::V3> furOffsets;
    fits::U furKey=0;
    bool ambiguousFur=false;
    fits::U previous=0;
    for(auto* model:who.models) {
        if(!model || !*model) continue;
        const auto key=fits::armorKey(female,model);
        if(key==previous) continue;
        previous=key;
        unsigned files=0,unmatched=0;
        for(const auto& root:{data,local}) {
            if(root.empty() || files) break;
            std::error_code ec;
            const auto folder=root/L"DynamicCloaks"/L"Fits"/std::format("{:016x}",key);
            std::filesystem::directory_iterator it(folder,ec),end;
            for(; !ec && it!=end; it.increment(ec)) {
                if(it->path().extension()!=".dcf" || !it->is_regular_file(ec)) continue;
                ++files;
                fits::Fit<dc::V3> fit;
                if(!fit.load(it->path(),key,top,primary.skinPos,weight)) continue;
                if (!singleWeight && (fit.flags&24)!=24) continue;
                fits::ArmorBlend blend;
                std::vector<std::string> refusal(inst.actorId==0x14 ? fit.armorChecks.size() : 0);
                MatchArmor(who.body,0,weight,fit.armorChecks,blend,refusal);
                if(!fit.armorChecks.empty()) {
                    unmatched=unsigned(fit.armorChecks.size());
                    for(size_t j=0;j<refusal.size() && j<8;++j) {
                        const auto& id=fit.armorChecks[j].id;
                        spdlog::info("Fit {:016x} unmatched shape {:016x}, {} vertices, topology {:016x}: {}",
                                     key,id.name,id.nv,id.top,refusal[j].empty() ? "shape absent" : refusal[j]);
                    }
                    if(fit.canRefitWaistFur(blend)) {
                        fit.armorChecks.clear();
                        if(std::abs(fit.meshWeight-blend.weight)<.0001f ||
                           fit.retarget(root/L"DynamicCloaks"/L"Weights",primary.skinPos,blend)) {
                            if(!furOffsets.empty()) ambiguousFur=true;
                            else {
                                furOffsets=std::move(fit.delta);
                                furKey=key;
                            }
                        }
                    }
                    continue;
                }
                fit.retarget(root/L"DynamicCloaks"/L"Weights",primary.skinPos,blend);
                ApplySculpt(inst,inputs,fit.delta);
                inst.tuckSides=fit.flags&6;
                inst.faceMasks=std::move(fit.masks);
                inst.painted=fit.painted;
                const auto ends=fit.flags&24;
                inst.refitSculpt=!inst.tuckSides && !inst.painted &&
                    ((ends==16 && fit.targetWeight<.995f) || (ends==8 && fit.targetWeight>.005f));
                spdlog::info("Sculpt fit {:016x} for {} on {:08X}, flags {}, weight {:.3f}, live collar {}, {} mask groups, target {:.3f}",
                             key,inst.label,inst.actorId,fit.flags,fit.meshWeight,inst.refitSculpt,inst.faceMasks.size(),fit.targetWeight);
                return;
            }
        }
        if(inst.actorId==0x14)
            spdlog::info("Fit lookup {:016x}: {} files, {} unmatched armour shapes, cloak {} vertices / {:016x}, actor weight {:.3f}",
                         key,files,unmatched,primary.skinPos.size(),top,weight);
    }
    if(!ambiguousFur && !furOffsets.empty()) {
        ApplySculpt(inst,inputs,furOffsets);
        inst.refitSculpt=true;
        spdlog::info("Sculpt fit {:016x} for {} on {:08X}, waist Fur differs, live collar, no masks",
                     furKey,inst.label,inst.actorId);
    }
}

void LoadSculpt(RE::Actor* actor,CloakInstance& inst,std::vector<dc::ShapeMeshInput>& inputs,bool singleWeight) {
    const auto& biped=actor->GetBiped(false);
    auto* base=actor->GetActorBase();
    if(!biped || !base) return;
    const auto& body=biped->objects[int(RE::BIPED_OBJECT::kBody)];
    inst.maskBody=body.partClone;
    const bool female=base->GetSex()==RE::SEX::kFemale;
    LoadSculpt(Wearer{body.partClone.get(),{body.addon ? body.addon->bipedModels[female?1:0].GetModel() : nullptr,
                                            body.part ? body.part->GetModel() : nullptr},female,std::clamp(base->weight*.01f,0.f,1.f)},
               inst,inputs,singleWeight);
}

void NeuterFSMPBones(ShapeBridge& sb, RE::NiNode* driveParentNode) {
    if (!sb.OwnsDraw() || !sb.SameBones() || !sb.sourceWorlds || !driveParentNode) return;
    auto* skin = sb.sourceSkin.get();
    const std::uint32_t nb = skin->skinData->GetBoneCount();
    if (nb == 0 || sb.spine2BoneIdx >= nb) return;

    const RE::NiTransform& driveS2B = sb.driveS2B;
    RE::NiUpdateData ud{};
    for (std::uint32_t b = 0; b < nb; ++b) {
        auto* bn = sb.origBones[b].get();
        const char* nm = bn ? bn->name.c_str() : nullptr;
        if (!bn || (b == sb.spine2BoneIdx && !sb.ownAnchor)) continue;
        if (IsSkeletonBoneName(nm)) continue;

        auto* n = RE::NiNode::Create(0);
        if (!n) continue;
        n->name = RE::BSFixedString((std::string("DC rigid ") + (nm ? nm : "")).c_str());
        auto* parent = driveParentNode;
        if (const auto* limb = sb.limbBone(b)) {
            n->local = limb->local;
            parent = limb->parent.get();
        } else {
            n->local = driveS2B * skin->skinData->GetBoneDataSkinToBone(b).Invert();
        }
        sb.rigidParents.emplace_back(parent);
        sb.rigidNodes.emplace_back(n);
        parent->AttachChild(n, true);
        n->Update(ud);
        skin->bones[b] = n;
        skin->boneWorldTransforms[b] = &n->world;
        sb.activeBones[b] = n;
    }
    sb.rigidActive = !sb.rigidNodes.empty();
}

RE::NiTransform ToNiRigid(const dc::M34& m) {
    RE::NiTransform t;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) t.rotate.entry[r][c] = m.m[r][c];
    t.translate = {m.m[0][3], m.m[1][3], m.m[2][3]};
    t.scale = 1.0f;
    return t;
}

bool TryAttachRig(CloakInstance& inst, const detect::CloakGroup& group, RE::NiNode* spine2Node, const ShapeScan& scan) {
    static const auto& kSpine2 = *new RE::BSFixedString("NPC Spine2 [Spn2]");
    struct Found {
        std::string name;
        RE::NiAVObject* node;
        dc::V3 rest;
    };
    std::vector<Found> bones;
    std::unordered_map<std::string, int> byName;

    auto spineIdx = [&](RE::NiSkinInstance* skin, std::uint32_t nb) {
        for (std::uint32_t b = 0; b < nb; ++b) {
            if (skin->bones[b] && skin->bones[b]->name == kSpine2) return b;
        }
        return nb;
    };

    RE::NiTransform sharedS2B;
    bool haveShared = false;
    for (const auto& sp : group.shapes) {
        auto* skin = sp ? sp->GetGeometryRuntimeData().skinInstance.get() : nullptr;
        auto* sdata = skin ? skin->skinData.get() : nullptr;
        if (!skin || !sdata || !skin->bones) continue;
        const std::uint32_t nb = sdata->GetBoneCount();
        const std::uint32_t si = spineIdx(skin, nb);
        if (si < nb) {
            sharedS2B = sdata->GetBoneDataSkinToBone(si);
            haveShared = true;
            break;
        }
    }
    if (!haveShared) return false;

    for (const auto& sp : group.shapes) {
        auto* skin = sp ? sp->GetGeometryRuntimeData().skinInstance.get() : nullptr;
        auto* sdata = skin ? skin->skinData.get() : nullptr;
        if (!skin || !sdata || !skin->bones || !skin->boneWorldTransforms) continue;
        const std::uint32_t nb = sdata->GetBoneCount();
        const std::uint32_t si = spineIdx(skin, nb);
        const dc::M34 s2bSp = ToM34(si < nb ? sdata->GetBoneDataSkinToBone(si) : sharedS2B);
        for (std::uint32_t b = 0; b < nb; ++b) {
            auto* bn = skin->bones[b];
            const char* nm = bn ? bn->name.c_str() : nullptr;
            if (!bn || !nm || !*nm || IsSkeletonBoneName(nm)) continue;
            if (byName.count(nm)) continue;
            dc::M34 inv{};
            if (!dc::invertAffine(ToM34(sdata->GetBoneDataSkinToBone(b)), inv)) continue;
            const dc::V3 rest = inst.refAlign.point(s2bSp.point(inv.trans()));
            if (!dc::finite(rest)) continue;
            byName.emplace(nm, int(bones.size()));
            bones.push_back({nm, bn, rest});
        }
    }
    if (bones.size() < 2) return false;

    std::vector<dc::V3> rest(bones.size());
    std::vector<int> par(bones.size(), -1);
    for (std::size_t i = 0; i < bones.size(); ++i) {
        rest[i] = bones[i].rest;
        RE::NiNode* up = bones[i].node->parent;
        for (int hop = 0; up && hop < 3 && par[i] < 0 && scan.live.contains(up); ++hop, up = up->parent) {
            for (std::size_t j = 0; j < bones.size(); ++j) {
                if (j != i && bones[j].node == up) {
                    par[i] = int(j);
                    break;
                }
            }
        }
    }
    if (!inst.rig.init(rest, par)) return false;

    RE::NiUpdateData ud{};
    for (const auto& sp : group.shapes) {
        RE::BSTriShape* shape = sp.get();
        auto* skin = shape ? shape->GetGeometryRuntimeData().skinInstance.get() : nullptr;
        auto* sdata = skin ? skin->skinData.get() : nullptr;
        if (!skin || !sdata || !skin->bones || !skin->boneWorldTransforms) continue;
        if (ShapeBridge::RigOwner(skin)) continue;
        const std::uint32_t nb = sdata->GetBoneCount();
        const std::uint32_t si = spineIdx(skin, nb);
        const RE::NiTransform s2bSp = si < nb ? sdata->GetBoneDataSkinToBone(si) : sharedS2B;

        auto sb = std::make_unique<ShapeBridge>();
        sb->shape.reset(shape);
        sb->spine2BoneIdx = si;
        if (!sb->CaptureBones(scan)) continue;
        for (std::uint32_t b = 0; b < nb; ++b) {
            auto* bn = skin->bones[b];
            const char* nm = bn ? bn->name.c_str() : nullptr;
            if (!bn || !nm || !*nm || IsSkeletonBoneName(nm)) continue;
            const auto it = byName.find(nm);
            if (it == byName.end()) continue;
            auto* n = RE::NiNode::Create(0);
            if (!n) continue;
            n->name = RE::BSFixedString((std::string("DC rig ") + nm).c_str());
            n->local = s2bSp * sdata->GetBoneDataSkinToBone(b).Invert();
            sb->rigidParents.emplace_back(spine2Node);
            sb->rigidNodes.emplace_back(n);
            spine2Node->AttachChild(n, true);
            n->Update(ud);
            sb->rigSimIdx.push_back(it->second);
            sb->rigRestLocal.push_back(n->local);
            skin->bones[b] = n;
            skin->boneWorldTransforms[b] = &n->world;
            sb->activeBones[b] = n;
        }
        sb->rigidActive = !sb->rigidNodes.empty();
        if (sb->rigidActive) {
            sb->RegisterRig();
            inst.shapes.push_back(std::move(sb));
        }
    }
    if (inst.shapes.empty()) return false;
    inst.rigMode = true;
    return true;
}

void ApplyRigPose(CloakInstance& inst) {
    auto* spine = inst.spine2Node.get();
    if (!spine) return;
    thread_local std::vector<dc::M34> pose;
    thread_local std::vector<RE::NiTransform> local;
    inst.rig.pose(pose);
    local.resize(pose.size());
    for (std::size_t i = 0; i < pose.size(); ++i) {
        local[i] = ToNiRigid(inst.invRefAlign.mul(pose[i]).mul(inst.refAlign));
    }
    for (auto& sb : inst.shapes) {
        if (!sb) continue;
        const std::size_t cnt = std::min(sb->rigidNodes.size(), sb->rigSimIdx.size());
        for (std::size_t k = 0; k < cnt; ++k) {
            auto* n = sb->rigidNodes[k].get();
            const int i = sb->rigSimIdx[k];
            if (!n || i < 0 || std::size_t(i) >= local.size()) continue;
            n->local = local[i] * sb->rigRestLocal[k];
            n->world = spine->world * n->local;
        }
    }
}

}

struct AttachBuild {
    std::vector<dc::ShapeMeshInput> inputs;
    std::atomic<bool> done{false};
    bool ok = false;
    std::string err;
    std::shared_ptr<dc::ClothMesh> mesh;
    dc::ClothMeshInfo info{};
    bool sheetOk = false;
    float thickness = 0.0f;
    dc::SheetSim sheetProto;
    dc::ClothSim simProto;
    float buildMs = 0.0f;
};

namespace {
std::uint64_t Mix64(std::uint64_t x) {
    x ^= x >> 33;
    x *= 0xff51afd7ed558ccdull;
    x ^= x >> 33;
    x *= 0xc4ceb9fe1a85ec53ull;
    x ^= x >> 33;
    return x;
}

std::uint64_t HashBytes(std::uint64_t h, const void* data, std::size_t n) {
    const auto* b = static_cast<const std::uint8_t*>(data);
    h = Mix64(h ^ (std::uint64_t(n) * 0x9e3779b97f4a7c15ull));
    for (; n >= 8; n -= 8, b += 8) {
        std::uint64_t w;
        std::memcpy(&w, b, 8);
        h = Mix64(h ^ w) * 0x9e3779b97f4a7c15ull;
    }
    if (n) {
        std::uint64_t w = 0;
        std::memcpy(&w, b, n);
        h = Mix64(h ^ w ^ (std::uint64_t(n) << 56));
    }
    return h;
}

template <class T>
std::uint64_t HashVec(std::uint64_t h, const std::vector<T>& v) {
    static_assert(std::is_trivially_copyable_v<T>);
    return HashBytes(h, v.data(), v.size() * sizeof(T));
}

static_assert(sizeof(dc::V3) == 12 && sizeof(dc::BoneSkin4) == 24 && sizeof(dc::Rivet) == 20 && sizeof(dc::RivetShare) == 48,
              "no padding may enter the mesh hash");

std::uint64_t HashInputs(const std::vector<dc::ShapeMeshInput>& in) {
    std::uint64_t h = 0x243f6a8885a308d3ull ^ in.size();
    for (const auto& s : in) {
        h = HashBytes(h, s.name.data(), s.name.size());
        h = HashVec(h, s.pos);
        h = HashVec(h, s.skinPos);
        h = HashVec(h, s.skin);
        h = HashVec(h, s.normal);
        h = HashVec(h, s.tangent);
        h = HashVec(h, s.u);
        h = HashVec(h, s.v);
        h = HashVec(h, s.anchorWeight);
        if (!s.hood.empty() || !s.cowl.empty()) {
            h = HashVec(h, s.hood);
            h = HashVec(h, s.cowl);
        }
        h = HashVec(h, s.indices);
        if (!s.hideVertex.empty()) h = HashVec(h, s.hideVertex);
        if (!s.staple.empty()) {
            h = HashVec(h, s.staple);
            h = HashVec(h, s.rivets);
            h = HashVec(h, s.shares);
            h = HashVec(h, s.above);
            h = HashBytes(h, &s.fastBack, 1);
        }
        const std::uint8_t twoSided = s.twoSided;
        h = HashBytes(h, &twoSided, 1);
    }
    return h;
}

void RunBuild(AttachBuild& b) {
    const auto t0 = std::chrono::steady_clock::now();
    auto mesh = std::make_shared<dc::ClothMesh>();
    if (!mesh->build(b.inputs, b.info)) {
        b.err = "ClothMesh::build: " + b.info.err;
    } else {
        b.sheetOk = b.sheetProto.init(mesh.get());
        b.thickness = b.sheetProto.thickness();
        if (b.sheetOk || b.simProto.init(mesh.get())) {
            b.ok = true;
            b.mesh = std::move(mesh);
        } else {
            b.err = "ClothSim::init failed";
        }
    }
    b.inputs.clear();
    b.inputs.shrink_to_fit();
    b.buildMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    b.done.store(true, std::memory_order_release);
}

struct Builder {
    std::mutex m;
    std::condition_variable cv;
    std::deque<std::shared_ptr<AttachBuild>> queue;
};

Builder& TheBuilder() {
    static Builder* b = [] {
        auto* nb = new Builder();
        std::thread([nb] {
            ::SetThreadPriority(::GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
            for (;;) {
                std::shared_ptr<AttachBuild> job;
                {
                    std::unique_lock lk(nb->m);
                    nb->cv.wait(lk, [nb] { return !nb->queue.empty(); });
                    job = std::move(nb->queue.front());
                    nb->queue.pop_front();
                }
                if (job) RunBuild(*job);
            }
        }).detach();
        return nb;
    }();
    return *b;
}

void SubmitBuild(std::shared_ptr<AttachBuild> b) {
    auto& q = TheBuilder();
    {
        std::lock_guard lk(q.m);
        q.queue.push_back(std::move(b));
    }
    q.cv.notify_one();
}

struct MeshCacheEntry {
    std::shared_ptr<AttachBuild> build;
    std::uint64_t lastUse = 0;
};

std::unordered_map<std::uint64_t, MeshCacheEntry>& MeshCache() {
    static auto* m = new std::unordered_map<std::uint64_t, MeshCacheEntry>();
    return *m;
}

void TrimMeshCache() {
    constexpr std::size_t kMax = 16;
    auto& c = MeshCache();
    while (c.size() >= kMax) {
        auto oldest = c.end();
        for (auto it = c.begin(); it != c.end(); ++it) {
            if (!it->second.build || !it->second.build->done.load(std::memory_order_acquire)) continue;
            if (oldest == c.end() || it->second.lastUse < oldest->second.lastUse) oldest = it;
        }
        if (oldest == c.end()) break;
        c.erase(oldest);
    }
}

dc::M34 TurnOf(const dc::M34& at) {
    const dc::V3 c0 = dc::unitOr({at.m[0][0], at.m[1][0], at.m[2][0]}, {1, 0, 0});
    dc::V3 c1 = {at.m[0][1], at.m[1][1], at.m[2][1]};
    c1 -= c0 * dc::dot(c1, c0);
    c1 = dc::unitOr(c1, {0, 1, 0});
    const dc::V3 c2 = dc::unitOr(dc::cross(c0, c1), {0, 0, 1});
    dc::M34 out{};
    out.m[0][0] = c0.x; out.m[1][0] = c0.y; out.m[2][0] = c0.z;
    out.m[0][1] = c1.x; out.m[1][1] = c1.y; out.m[2][1] = c1.z;
    out.m[0][2] = c2.x; out.m[1][2] = c2.y; out.m[2][2] = c2.z;
    return out;
}

struct ShapeRead {
    dc::ShapeMeshInput in;
    std::vector<std::uint8_t> mirrored;
    bool complete = true;
};
void ReadShape(RE::BSTriShape* shape, const VbLayout& lay, const std::uint8_t* bytes, std::uint32_t spIdx, bool ownAnchor,
               const dc::M34& skinToRef, bool isPrimary, const std::string& label, ShapeRead& out) {
    auto* skin = shape->GetGeometryRuntimeData().skinInstance.get();
    auto* part = skin->skinPartition.get();
    auto* sdata = skin->skinData.get();
    auto* dskin = netimmerse_cast<RE::BSDismemberSkinInstance*>(skin);
    const std::uint32_t nb = sdata->GetBoneCount();
    const std::uint32_t nv = lay.count;
    auto& smi = out.in;
    smi.name = shape->name.c_str() ? shape->name.c_str() : "";
    if (const auto* sp = shape->GetGeometryRuntimeData().shaderProperty.get())
        smi.twoSided = sp->flags.all(RE::BSShaderProperty::EShaderPropertyFlag::kTwoSided);
    smi.pos.resize(nv);
    smi.skinPos.resize(nv);
    smi.skin.resize(nv);
    smi.anchorWeight.assign(nv, 0.0f);

    const bool hasNorm = lay.normOff != kNoOff;
    const bool hasTan = lay.tanOff != kNoOff;
    if (hasNorm) smi.normal.resize(nv);
    if (hasTan) smi.tangent.resize(nv);

    auto addWeight4 = [](dc::BoneSkin4& sk, std::uint16_t bIdx, float w) {
        if (!(w > 1e-4f)) return;
        int minSlot = 0;
        for (int k = 0; k < 4; ++k) {
            if (sk.w[k] == 0.0f) { sk.bone[k] = bIdx; sk.w[k] = w; return; }
            if (sk.w[k] < sk.w[minSlot]) minSlot = k;
        }
        if (w > sk.w[minSlot]) {
            sk.bone[minSlot] = bIdx;
            sk.w[minSlot] = w;
        }
    };

    std::vector<bool> boneIsAnchor(nb, false);
    for (std::uint32_t b = 0; b < nb; ++b) {
        boneIsAnchor[b] = skin->bones[b] && (IsAnchorBoneName(skin->bones[b]->name.c_str()) ||
                                             (ownAnchor && BoneNameHas(skin->bones[b], "anchor")));
    }

    std::vector<std::uint8_t> hoodBone(nb, 0);
    std::vector<float> headWeight;
    if (isPrimary) {
        for (std::uint32_t b = 0; b < nb; ++b) {
            const auto* bn = skin->bones[b];
            hoodBone[b] = BoneNameHas(bn, "npc head") ? 1 : BoneNameHas(bn, "npc neck") ? 2 :
                          bn && !IsSkeletonBoneName(bn->name.c_str()) && BoneNameHas(bn, "cowl") ? 3 : 0;
        }
        headWeight.assign(nv, 0.0f);
        smi.hood.assign(nv, 0.0f);
        smi.cowl.assign(nv, 0.0f);
    }
    auto addHood = [&](std::uint32_t v, std::uint32_t b, float w) {
        const auto kind = hoodBone[b];
        if (!kind) return;
        if (kind == 1) headWeight[v] += w;
        (kind == 3 ? smi.cowl : smi.hood)[v] += w;
    };
    bool gotSkinDataVerts = false;

    static_assert(sizeof(RE::NiSkinData::BoneData) == 0x58 && offsetof(RE::NiSkinData::BoneData, boneVertData) == 0x48 &&
                  offsetof(RE::NiSkinData::BoneData, verts) == 0x50);
    if (sdata->GetBoneDataAddress(0)) {
        for (std::uint32_t b = 0; b < nb; ++b) {
            const auto* bvd = sdata->GetBoneDataBoneVertData(b);
            const std::uint16_t nverts = sdata->GetBoneDataVerts(b);
            if (!bvd || nverts == 0) continue;
            gotSkinDataVerts = true;
            const bool isAnc = boneIsAnchor[b];
            for (std::uint16_t k = 0; k < nverts; ++k) {
                const std::uint16_t vi = bvd[k].vert;
                const float w = bvd[k].weight;
                if (vi < nv) {
                    if (isAnc) smi.anchorWeight[vi] += w;
                    addHood(vi, b, w);
                    addWeight4(smi.skin[vi], std::uint16_t(b), w);
                }
            }
        }
    }

    for (std::uint32_t v = 0; v < nv; ++v) {
        const std::uint8_t* vp = bytes + std::size_t(v) * lay.stride;
        const dc::V3 pSkin = ReadPos(vp, lay.posFloat);
        smi.skinPos[v] = pSkin;
        smi.pos[v] = skinToRef.point(pSkin);
        if (hasNorm) {
            const std::uint8_t* np = vp + lay.normOff;
            const dc::V3 nSkin{UnpackSNorm8(np[0]), UnpackSNorm8(np[1]), UnpackSNorm8(np[2])};
            smi.normal[v] = dc::unitOr(skinToRef.vec(nSkin), {0, -1, 0});
        }
        if (hasTan) {
            const std::uint8_t* tp = vp + lay.tanOff;
            const dc::V3 tSkin{UnpackSNorm8(tp[0]), UnpackSNorm8(tp[1]), UnpackSNorm8(tp[2])};
            smi.tangent[v] = dc::unitOr(skinToRef.vec(tSkin), {1, 0, 0});
            if (hasNorm && lay.posHasW) {
                const auto* np=vp+lay.normOff;
                dc::V3 b{0,UnpackSNorm8(np[3]),UnpackSNorm8(tp[3])};
                std::memcpy(&b.x,vp+12,4);
                if (dc::MirroredBasis({UnpackSNorm8(np[0]),UnpackSNorm8(np[1]),UnpackSNorm8(np[2])},tSkin,b)) {
                    if (out.mirrored.empty()) out.mirrored.resize(nv);
                    out.mirrored[v]=1;
                }
            }
        }

        if (lay.skinOff != kNoOff && !gotSkinDataVerts) {
            const std::uint8_t* sp = vp + lay.skinOff;
            std::uint16_t hw[4];
            std::memcpy(hw, sp, 8);
            const std::uint8_t* bi = sp + 8;
            float aw = 0.0f;
            for (int k = 0; k < 4; ++k) {
                const float w = HalfToF32(hw[k]);
                if (w <= 0.0f) continue;
                const std::uint16_t gb = bi[k];
                if (gb < nb) {
                    if (boneIsAnchor[gb]) aw += w;
                    addHood(v, gb, w);
                    addWeight4(smi.skin[v], gb, w);
                }
            }
            smi.anchorWeight[v] = aw;
        }

        float wSum = smi.skin[v].w[0] + smi.skin[v].w[1] + smi.skin[v].w[2] + smi.skin[v].w[3];
        if (wSum > 1e-4f) {
            const float invW = 1.0f / wSum;
            for (int k = 0; k < 4; ++k) smi.skin[v].w[k] *= invW;
        } else {
            smi.skin[v].bone[0] = std::uint16_t(spIdx);
            smi.skin[v].w[0] = 1.0f;
        }
    }

    if (isPrimary) {
        if (std::count_if(headWeight.begin(), headWeight.end(), [](float w) { return w > 0.5f; }) < 12) smi.hood.clear();
        if (std::count_if(smi.cowl.begin(), smi.cowl.end(), [](float w) { return w > 0.3f; }) < 12) smi.cowl.clear();
        if (!smi.hood.empty() || !smi.cowl.empty())
            spdlog::info("'{}': has a hood ({}), left as authored", label, smi.hood.empty() ? "down" : "up");
    }

    for (std::uint32_t pi = 0; pi < part->numPartitions; ++pi) {
        if (!IsVisiblePartition(dskin, pi)) {out.complete=false; continue;}
        const auto& draw=part->partitions[pi];
        const auto first=smi.indices.size();
        EmitPartitionTriangles(draw, nv, smi.indices);
        while (smi.indices.size()>=first+6 &&
               std::equal(smi.indices.end()-3,smi.indices.end(),smi.indices.end()-6)) smi.indices.resize(smi.indices.size()-3);
        if (draw.strips || smi.indices.size()-first!=3u*draw.triangles) out.complete=false;
    }
}

}

std::unique_ptr<CloakInstance> Attach(RE::Actor* actor, const detect::CloakGroup& group, const Config& cfg,
                                      AttachStatus& status, const dc::ArmourSurface* under) {
    status = AttachStatus{};
    bool& waitingReadback = status.waitingReadback;
    const auto tRead = std::chrono::steady_clock::now();
    if (!actor || group.shapes.empty()) return nullptr;
    auto* root = actor->Get3D(false);
    if (!root) {
        LogSkipOnce(group.key, group.label, "actor has no 3D");
        return nullptr;
    }
    auto fail = [&](const std::string& why) -> std::unique_ptr<CloakInstance> {
        LogSkipOnce(group.key, group.label, why);
        status.failed = true;
        status.reason = why;
        return nullptr;
    };

    ShapeScan scan;
    for (const auto& sp : group.shapes) {
        auto* skin = sp ? sp->GetGeometryRuntimeData().skinInstance.get() : nullptr;
        if (!CanScanShape(sp.get(), root, &scan) || ShapeBridge::RigOwner(skin) ||
            FakeRegistry().contains(skin->skinPartition.get())) {
            LogSkipOnce(group.key, group.label, "skin missing, copied or already in use");
            return nullptr;
        }
    }

    auto* spine2Obj = root->GetObjectByName(RE::BSFixedString("NPC Spine2 [Spn2]"));
    auto* spine2Node = scan.live.contains(spine2Obj) ? spine2Obj->AsNode() : nullptr;
    if (!spine2Node) return fail("missing NPC Spine2 [Spn2] bone");

    ID3D11Device* dev = GetD3DDevice();
    if (!dev) {
        LogSkipOnce(group.key, group.label, "no D3D11 device");
        return nullptr;
    }

    auto inst = std::make_unique<CloakInstance>();
    inst->label = group.label;
    inst->actorId = actor->GetFormID();
    inst->groupKey = group.key;
    inst->sourceKey = group.sourceKey;
    inst->bipedSlot = group.bipedSlot;
    inst->builtIn = group.builtIn;
    inst->frozen = group.layered;
    inst->setup = group.set;
    inst->jobParams = EffectiveSim(cfg, group.set);
    inst->noFit = group.set.mode == CapeMode::NoFit;
    inst->hide = group.set.hide;
    inst->hideCape = group.set.hideCape;
    inst->tuckUnder = !inst->noFit && group.set.tuckUnder;
    if (!inst->noFit) {
        inst->fit = group.set.fit;
        inst->fit.resolvePoints();
    }
    inst->fur = detect::IsFurCloak(group, cfg);
    if (inst->fur) {
        spdlog::info("'{}': fur cloak, hangs heavier than a cape (fFurWeight {:.2f})", group.label, inst->setup.sim.furWeight);
    }
    if (inst->frozen) {
        spdlog::info("'{}': worn under another cloak, kept at its drape as part of the armour (the cloak lies over it)",
                     group.label);
    }
    inst->origHadSMP = group.hasSMP;
    inst->spine2Node.reset(spine2Node);
    inst->attachRoot.reset(root);

    {
        bool gotBindAlign = false;
        if (auto* prim = group.shapes[0].get()) {
            auto* skin0 = prim->GetGeometryRuntimeData().skinInstance.get();
            auto* sdata0 = skin0 ? skin0->skinData.get() : nullptr;
            TorsoBone torso;
            dc::M34 invS2B{};
            if (FindTorsoBone(skin0, sdata0, torso, &scan) && dc::invertAffine(ToM34(torso.skinToSpine2), invS2B)) {
                inst->refAlign = TurnOf(invS2B);
                gotBindAlign = true;
            }
        }
        if (!gotBindAlign) {
            dc::M34 rootM = ToM34(root->world);
            dc::M34 spM = ToM34(spine2Node->world);
            dc::M34 invRoot{};
            if (dc::invertAffine(rootM, invRoot)) {
                dc::M34 rel = invRoot.mul(spM);
                inst->refAlign = TurnOf(rel);
            }
        }
        if (!dc::invertAffine(inst->refAlign, inst->invRefAlign)) {
            inst->refAlign = dc::M34{};
            inst->invRefAlign = dc::M34{};
        }
    }

    constexpr bool kUseBoneRig = false;
    if (kUseBoneRig && TryAttachRig(*inst, group, spine2Node, scan)) {
        inst->attachRoot.reset();
        inst->ready = true;
        ClearSkip(group.key);
        spdlog::info("attached to '{}' (slot {}) on {:08X} by its cloth bones ({} shape(s)): {} bones, {} moving, {} hang from the body",
                     inst->label, inst->bipedSlot, actor->GetFormID(), inst->shapes.size(), inst->rig.boneCount(),
                     inst->rig.freeCount(), inst->rig.chainCount());
        return inst;
    }

    std::vector<dc::ShapeMeshInput> meshInputs;
    meshInputs.reserve(group.shapes.size());
    std::vector<dc::M34> refOf;
    std::string lastShapeErr;

    for (const auto& shapePtr : group.shapes) {
        RE::BSTriShape* shape = shapePtr.get();
        if (!shape) continue;
        auto* skin = shape->GetGeometryRuntimeData().skinInstance.get();
        auto* part = skin ? skin->skinPartition.get() : nullptr;
        auto* sdata = skin ? skin->skinData.get() : nullptr;
        if (!skin || !part || !sdata || !skin->bones || part->numPartitions == 0) {
            lastShapeErr = "missing skinInstance/skinPartition/skinData";
            continue;
        }

        if (std::any_of(inst->shapes.begin(), inst->shapes.end(), [&](const auto& prior) {
                return prior->sourceSkin.get() == skin || prior->sourceBones == skin->bones ||
                       (skin->boneWorldTransforms && prior->sourceWorlds == skin->boneWorldTransforms);
            })) continue;

        const std::uint32_t nb = sdata->GetBoneCount();

        std::uint32_t spIdx = nb;
        TorsoBone torso;
        const bool onTorso = FindTorsoBone(skin, sdata, torso, &scan);
        if (onTorso) spIdx = torso.bone;
        const char* fallbacks[] = {"NPC Spine2 [Spn2]", "NPC Spine1 [Spn1]", "NPC Spine [Spn0]", "NPC Pelvis [Pelv]"};
        for (const char* targetName : fallbacks) {
            if (onTorso) break;
            for (std::uint32_t b = 0; b < nb; ++b) {
                if (skin->bones[b] && skin->bones[b]->name == targetName) {
                    spIdx = b;
                    break;
                }
            }
            if (spIdx < nb) break;
        }
        if (spIdx >= nb) spIdx = 0;

        auto sb = std::make_unique<ShapeBridge>();
        sb->shape.reset(shape);
        if (!sb->CaptureBones(scan)) return nullptr;
        sb->origPartition = skin->skinPartition;
        sb->origRendererData = shape->GetGeometryRuntimeData().rendererData;
        sb->spine2BoneIdx = spIdx;
        sb->ownAnchor = onTorso && torso.own;
        sb->driveBoneNode.reset(sb->ownAnchor ? spine2Obj : skin->bones[spIdx]);
        sb->driveS2B = onTorso ? torso.skinToSpine2 : sdata->GetBoneDataSkinToBone(spIdx);
        sb->s2bSpine2 = ToM34(sb->driveS2B);
        if (sb->ownAnchor) {
            for (std::uint32_t b = 0; b < nb; ++b) {
                auto* bn = skin->bones[b];
                if (!bn || b == spIdx || IsSkeletonBoneName(bn->name.c_str()) || !BoneNameHas(bn, "anchor")) continue;
                RE::NiTransform local;
                auto* up = SkeletonParent(bn, local, &scan);
                if (!up || !IsAnchorBoneName(up->name.c_str()) || !dc::finiteM(ToM34(local))) continue;
                auto* own = root->GetObjectByName(up->name);
                if (auto* node = scan.live.contains(own) ? own->AsNode() : nullptr)
                    sb->limbBones.push_back({b, RE::NiPointer<RE::NiNode>(node), local});
            }
            if (inst->shapes.empty())
                spdlog::info("'{}': hangs from its own bone '{}' under Spine2, {} shoulder bone(s) follow the arms", group.label,
                             skin->bones[spIdx]->name.c_str(), sb->limbBones.size());
        }
        sb->allS2B.resize(nb);
        for (std::uint32_t b = 0; b < nb; ++b) {
            sb->allS2B[b] = ToM34(sdata->GetBoneDataSkinToBone(b));
        }
        if (!dc::invertAffine(sb->s2bSpine2, sb->invS2bSpine2)) {
            lastShapeErr = "non-invertible skin-to-bone transform";
            continue;
        }

        auto* dskin = netimmerse_cast<RE::BSDismemberSkinInstance*>(skin);
        const std::uint32_t wholeVerts = part->vertexCount ? part->vertexCount
                                                           : shape->GetTrishapeRuntimeData().vertexCount;

        sb->fakePart = std::make_unique<FakePartition>();
        sb->fakePart->parts.assign(part->partitions.data(), part->partitions.data() + part->numPartitions);

        std::unordered_map<const RE::BSGraphics::TriShape*, std::uint16_t> rdMap;
        bool bufFailed = false;
        bool shapeWaiting = false;

        for (std::uint32_t pi = 0; pi < part->numPartitions; ++pi) {
            auto& pRec = sb->fakePart->parts[pi];
            const auto* origRD = pRec.buffData;
            if (!origRD || !origRD->vertexBuffer || !pRec.vertices) continue;

            std::uint16_t bIdx = 0;
            auto it = rdMap.find(origRD);
            auto& owned = sb->fakePart->bufs;
            const auto lead = std::find_if(owned.begin(), owned.end(), [&](const auto& b) {
                return !b->follows && b->origRD->vertexBuffer == origRD->vertexBuffer;
            });
            const auto block = lead == owned.end() ? owned.size() : std::size_t(lead - owned.begin());
            if (it != rdMap.end()) {
                bIdx = it->second;
            } else if (lead != owned.end()) {
                const auto& from = **lead;
                auto ob = std::make_unique<FakePartition::OwnedBuf>();
                ob->follows = true;
                ob->layout = from.layout;
                ob->vb = from.vb;
                ob->vb->AddRef();
                ob->ts = *origRD;
                ob->origRD = const_cast<RE::BSGraphics::TriShape*>(origRD);
                ob->ts.vertexBuffer = from.ts.vertexBuffer;
                if (!ob->ts.rawVertexData) ob->ts.rawVertexData = from.ts.rawVertexData;
                ob->ts.refCount = kPinnedRefCount;
                bIdx = std::uint16_t(owned.size());
                rdMap[origRD] = bIdx;
                owned.push_back(std::move(ob));
            } else {
                VbLayout lay{};
                if (!InspectLayout(origRD->vertexDesc, origRD, pRec.vertices, wholeVerts, lay)) {
                    lastShapeErr = std::format("InspectLayout failed (partVerts={}, wholeVerts={})", pRec.vertices, wholeVerts);
                    bufFailed = true;
                    break;
                }
                const std::size_t totalBytes = std::size_t(lay.count) * lay.stride;
                auto ob = std::make_unique<FakePartition::OwnedBuf>();
                ob->layout = lay;
                ob->cpuBytes.resize(totalBytes);
                ob->vertDrivePal.assign(lay.count, 0xFFu);

                bool gotBytes = false;
                if (origRD->rawVertexData) {
                    gotBytes = SafeCopy(ob->cpuBytes.data(), origRD->rawVertexData, totalBytes);
                }
                if (!gotBytes && !render::FlushInstalled()) {
                    std::string why;
                    std::vector<std::uint8_t> tmp;
                    if (render::ReadBackBuffer(origRD->vertexBuffer, tmp, why) && tmp.size() >= totalBytes) {
                        std::memcpy(ob->cpuBytes.data(), tmp.data(), totalBytes);
                        gotBytes = true;
                    } else if (!why.empty()) {
                        lastShapeErr = "direct readback: " + why;
                    }
                } else if (!gotBytes) {
                    auto* srcVb = reinterpret_cast<ID3D11Buffer*>(origRD->vertexBuffer);
                    auto& cache = ReadbackCache();
                    auto cit = cache.find(srcVb);
                    if (cit == cache.end()) {
                        if (cache.size() > 128) {
                            for (auto ei = cache.begin(); ei != cache.end();) {
                                if (ei->second && ei->second->state.load(std::memory_order_acquire) != 0) {
                                    ei = cache.erase(ei);
                                } else {
                                    ++ei;
                                }
                            }
                        }
                        srcVb->AddRef();
                        auto rb = dc::vbq::RequestReadback(srcVb, ReleaseD3DBuf);
                        cache.emplace(srcVb, rb);
                        waitingReadback = true;
                        shapeWaiting = true;
                        continue;
                    }
                    const auto& rb = cit->second;
                    const int st = rb ? rb->state.load(std::memory_order_acquire) : 2;
                    if (st == 0) {
                        waitingReadback = true;
                        shapeWaiting = true;
                        continue;
                    }
                    if (st == 1 && rb->bytes.size() >= totalBytes) {
                        std::memcpy(ob->cpuBytes.data(), rb->bytes.data(), totalBytes);
                        gotBytes = true;
                    } else {
                        lastShapeErr = st == 1
                                           ? std::format("readback size {} < expected {}", rb->bytes.size(), totalBytes)
                                           : std::format("async readback failed: {}", rb ? rb->why : "null");
                        bufFailed = true;
                        break;
                    }
                }
                if (!gotBytes) {
                    if (lastShapeErr.empty()) lastShapeErr = "could not read vertex buffer";
                    bufFailed = true;
                    break;
                }

                D3D11_BUFFER_DESC bd{};
                reinterpret_cast<ID3D11Buffer*>(origRD->vertexBuffer)->GetDesc(&bd);
                bd.ByteWidth = UINT(totalBytes);
                bd.Usage = D3D11_USAGE_DEFAULT;
                bd.CPUAccessFlags = 0;
                bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                bd.MiscFlags = 0;
                D3D11_SUBRESOURCE_DATA initData{ob->cpuBytes.data(), 0, 0};
                if (FAILED(dev->CreateBuffer(&bd, &initData, &ob->vb)) || !ob->vb) {
                    lastShapeErr = "D3D11 CreateBuffer failed";
                    bufFailed = true;
                    break;
                }

                ob->ts = *origRD;
                ob->origRD = const_cast<RE::BSGraphics::TriShape*>(origRD);
                ob->ts.vertexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(ob->vb);

                if (!ob->ts.rawVertexData) ob->ts.rawVertexData = ob->cpuBytes.data();
                ob->ts.refCount = kPinnedRefCount;

                ob->queue = dc::vbq::Open(ob->vb, ReleaseD3DBuf);

                bIdx = std::uint16_t(sb->fakePart->bufs.size());
                rdMap[origRD] = bIdx;
                sb->fakePart->bufs.push_back(std::move(ob));
            }
            pRec.buffData = &sb->fakePart->bufs[bIdx]->ts;

            auto& obRef = *sb->fakePart->bufs[block];
            std::uint8_t partDrivePal = 0xFFu;
            if (pRec.bones) {
                for (std::uint16_t pb = 0; pb < pRec.numBones; ++pb) {
                    if (pRec.bones[pb] == spIdx && spIdx < 0xFF) {
                        partDrivePal = std::uint8_t(spIdx);
                        break;
                    }
                }
                if (partDrivePal == 0xFFu) {
                    for (std::uint16_t pb = 0; pb < pRec.numBones; ++pb) {
                        const std::uint16_t gb = pRec.bones[pb];
                        if (gb < nb && gb < 0xFF && skin->bones[gb] && !IsSkeletonBoneName(skin->bones[gb]->name.c_str()) && !sb->limbBone(gb)) {
                            partDrivePal = std::uint8_t(gb);
                            break;
                        }
                    }
                }
            }
            if (partDrivePal != 0xFFu) {
                if (part->numPartitions == 1) {
                    std::fill(obRef.vertDrivePal.begin(), obRef.vertDrivePal.end(), partDrivePal);
                } else if (pRec.vertexMap) {
                    for (std::uint16_t k = 0; k < pRec.vertices; ++k) {
                        const std::uint32_t vi = pRec.vertexMap[k];
                        if (vi < obRef.vertDrivePal.size()) obRef.vertDrivePal[vi] = partDrivePal;
                    }
                } else if (pRec.triList) {
                    const std::uint32_t idxCount = pRec.strips > 0
                                                       ? 0u
                                                       : std::uint32_t(pRec.triangles) * 3u;
                    for (std::uint32_t k = 0; k < idxCount; ++k) {
                        const std::uint32_t vi = pRec.triList[k];
                        if (vi < obRef.vertDrivePal.size()) obRef.vertDrivePal[vi] = partDrivePal;
                    }
                    if (pRec.strips > 0 && pRec.stripLengths) {
                        std::size_t off = 0;
                        for (std::uint16_t s = 0; s < pRec.strips; ++s) {
                            for (std::uint16_t k = 0; k < pRec.stripLengths[s]; ++k) {
                                const std::uint32_t vi = pRec.triList[off + k];
                                if (vi < obRef.vertDrivePal.size()) obRef.vertDrivePal[vi] = partDrivePal;
                            }
                            off += pRec.stripLengths[s];
                        }
                    }
                }
            }
        }

        if (shapeWaiting) continue;
        if (bufFailed || sb->fakePart->bufs.empty()) continue;

        const auto& b0 = *sb->fakePart->bufs[0];
        const std::uint32_t nv = b0.layout.count;

        dc::M34 driveToSpine2{};
        if (sb->driveBoneNode && sb->driveBoneNode.get() != spine2Node) {
            dc::M34 invSpW{};
            if (dc::invertAffine(ToM34(spine2Node->world), invSpW)) {
                driveToSpine2 = invSpW.mul(ToM34(sb->driveBoneNode->world));
            }
        }
        const dc::M34 skinToRef = inst->refAlign.mul(driveToSpine2.mul(sb->s2bSpine2));
        ShapeRead read;
        ReadShape(shape, b0.layout, b0.cpuBytes.data(), spIdx, sb->ownAnchor, skinToRef, meshInputs.empty(), group.label, read);
        dc::ShapeMeshInput& smi = read.in;
        const bool complete = read.complete;
        sb->mirrored = std::move(read.mirrored);
        sb->slots.resize(nv);
        for (std::uint32_t v = 0; v < nv; ++v) sb->slots[v] = {0, v};
        if (smi.indices.empty()) {
            lastShapeErr = "no visible triangles in skinPartition";
            continue;
        }

        if (meshInputs.empty() && (HidesNeck(*inst) || inst->setup.closeCapeHoles)) {
            PrepareCapeIndices(*sb,dev,inst->setup.closeCapeHoles && !group.builtIn && complete ? &smi : nullptr);
            if (inst->setup.closeCapeHoles && cfg.logVerbose)
                spdlog::info("'{}': added {} cape triangles",smi.name,sb->patches.size()/3);
        }
        sb->mvIndices = smi.indices;
        sb->mvIndices.insert(sb->mvIndices.end(),sb->patches.begin(),sb->patches.end());
        sb->mvSkin = smi.skin;
        sb->fakePart->Finish(part);
        refOf.push_back(skinToRef);
        meshInputs.push_back(std::move(smi));
        inst->shapes.push_back(std::move(sb));
    }

    if (waitingReadback) return nullptr;

    if (meshInputs.empty()) return fail(lastShapeErr.empty() ? "no usable shapes" : lastShapeErr);
    inst->readMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - tRead).count();

    if (!group.builtIn) {
        dc::FurMatchContext furContext;
        bool peltHide = false;
        for (std::size_t si=1;si<meshInputs.size();++si) {
            auto& sb=*inst->shapes[si];
            if (sb.driveBoneNode.get()!=inst->spine2Node.get()) continue;
            const auto& buffers=sb.fakePart->bufs;
            std::vector<std::uint32_t> bridges;
            if (inst->fur && inst->bipedSlot==57-30 &&
                inst->shapes.front()->driveBoneNode.get()==inst->spine2Node.get() &&
                sb.fakePart->OneBlock() && buffers[0]->layout.skinOff!=kNoOff &&
                buffers[0]->vertDrivePal.size()==meshInputs[si].pos.size() &&
                std::none_of(buffers[0]->vertDrivePal.begin(),buffers[0]->vertDrivePal.end(),
                             [](auto b){ return b==0xffu; }) &&
                dc::MatchFurShell(meshInputs.front(),meshInputs[si],sb.furLinks,&bridges,&furContext)) {
                if (!bridges.empty()) {
                    PrepareCapeIndices(sb,dev,nullptr);
                    for (auto j:bridges) sb.furBridges.push_back(fits::triangle(
                        sb.mvIndices[j],sb.mvIndices[j+1],sb.mvIndices[j+2]));
                    std::sort(sb.furBridges.begin(),sb.furBridges.end());
                }
                auto& hideVertex=meshInputs[si].hideVertex;
                hideVertex.reserve(sb.furLinks.size());
                for (const auto& link:sb.furLinks) hideVertex.push_back(link.primary);
                if (!sb.furLinks.empty() && sb.furLinks.front().winding) peltHide = true;
                inst->linkedFur=true;
            }
        }
        if (inst->noFit) spdlog::info("'{}': fitting is off for it, cloth motion only",inst->label);
        else LoadSculpt(actor,*inst,meshInputs,inst->setup.useSingleWeightFits);
        if (inst->setup.meshSubdivide > 0) {
            for (std::size_t si = 0; si < inst->shapes.size() && si < meshInputs.size(); ++si) {
                if (si == 0 && peltHide) continue;
                SubdivideAttachedShape(*inst->shapes[si], meshInputs[si], refOf[si], dev,
                                       inst->setup.meshSubdivide, inst->fur,
                                       si < inst->manualSkin.size() ? &inst->manualSkin[si] : nullptr);
            }
        }
        ApplyFitting(*inst,meshInputs,refOf,under);
        inst->readMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - tRead).count();
        inst->authoredSkin=meshInputs.front().skinPos;
        if (inst->maskBody && inst->manualSkin.empty()) {
            inst->originalSkin=meshInputs.front().skinPos;
            const auto& front=meshInputs.front();
            std::vector<dc::V3> cape;
            if (!front.hood.empty() || !front.cowl.empty())
                for (std::size_t v=0;v<front.pos.size();++v)
                    if ((front.hood.empty() || front.hood[v]<=.02f) && (front.cowl.empty() || front.cowl[v]<=.02f)) cape.push_back(front.pos[v]);
            inst->shapes.front()->wrapsChest=dc::wrapsChest(cape.empty() ? front.pos : cape);
        }
        for (std::size_t si=1;si<meshInputs.size();++si) {
            auto& sb=*inst->shapes[si];
            if (sb.driveBoneNode.get()==inst->spine2Node.get() && sb.furLinks.empty())
                sb.layerBase=meshInputs[si].skinPos;
        }
        if (inst->fur && meshInputs.size()>1) {
            const auto linked=std::count_if(inst->shapes.begin(),inst->shapes.end(),
                                      [](const auto& sb){ return !sb->furLinks.empty(); });
            std::size_t peltVertices=0, peltLayers=0;
            for (const auto& s:inst->shapes) {
                if (s->furLinks.empty() || !s->furLinks.front().winding) continue;
                peltVertices+=s->furLinks.size();
                ++peltLayers;
            }
            if (peltLayers>1) {
                dc::FurBasisMap map(peltVertices,peltLayers);
                for (auto& s:inst->shapes) {
                    if (!s->furLinks.empty() && s->furLinks.front().winding)
                        map.add(s->furLinks,s->mirrored);
                }
                inst->furBasisCount=map.count();
            }
            spdlog::info("'{}': {} of {} fur layers follow the hide directly",inst->label,linked,meshInputs.size()-1);
        }
    }
    if (group.builtIn) {
        if (inst->setup.meshSubdivide > 0) {
            for (std::size_t si = 0; si < inst->shapes.size() && si < meshInputs.size(); ++si) {
                SubdivideAttachedShape(*inst->shapes[si], meshInputs[si], refOf[si], dev,
                                       inst->setup.meshSubdivide, inst->fur, nullptr);
            }
        }
        ApplyFitting(*inst,meshInputs,refOf,under);
        if (inst->fit.points.enabled) inst->authoredSkin=meshInputs.front().skinPos;
    }
    if (inst->fit.hidesPart() || ((inst->hideCape || inst->setup.hideCollar || inst->tuckUnder) && !inst->painted)) {
        bool ok=true;
        for (auto& s:inst->shapes) {
            s->linkedDraw=s==inst->shapes.front() || !s->furLinks.empty();
            if (!s->linkedDraw && !inst->fit.hidesPart()) continue;
            PrepareCapeIndices(*s,dev,nullptr);
            if (PrepareCapeSpace(*s,s->linkedDraw ? *inst->shapes.front() : *s,dev,inst->fit)) continue;
            if (!inst->fit.hidesPart()) { ok=false; break; }
            if (!s->furLinks.empty()) {
                s->linkedDraw=false;
                if (PrepareCapeSpace(*s,*s,dev,inst->fit)) continue;
            }
            FallbackParts(*s,inst->fit);
            spdlog::info("'{}': using whole faces at the collar split",inst->label);
        }
        if (!ok) {
            for (auto& s:inst->shapes) s->capeLayout.reset();
            spdlog::info("'{}': cape remains whole (unsupported skin partitions or no room)",inst->label);
        }
    }
    inst->cutSkin = inst->authoredSkin.empty() ? meshInputs.front().skinPos : inst->authoredSkin;
    const std::uint64_t key = HashInputs(meshInputs);
    auto& cache = MeshCache();
    if (auto it = cache.find(key); it != cache.end()) {
        inst->build = it->second.build;
        it->second.lastUse = g_lastFrame;
        inst->meshShared = true;
    } else {
        auto b = std::make_shared<AttachBuild>();
        b->inputs = std::move(meshInputs);
        TrimMeshCache();
        cache.emplace(key, MeshCacheEntry{b, g_lastFrame});
        inst->build = b;
        if (cfg.asyncAttach) SubmitBuild(std::move(b));
        else RunBuild(*b);
    }

    std::string why;
    switch (PollAttach(*inst, cfg, why)) {
    case AttachState::Ready:
    case AttachState::Pending:
        return inst;
    case AttachState::Failed:
        status.failed = true;
        status.buildFailed = true;
        status.reason = why;
        return nullptr;
    case AttachState::Retry:
        return nullptr;
    }
    return nullptr;
}

namespace {
bool BindPlace(RE::NiSkinInstance* skin, const PreviewBody& body, dc::M34& out) {
    auto* sdata = skin ? skin->skinData.get() : nullptr;
    if (!sdata || !skin->bones) return false;
    const std::uint32_t nb = sdata->GetBoneCount();
    const auto use = [&](std::uint32_t b) {
        dc::M34 bind{};
        if (!skin->bones[b] || !body.bind(skin->bones[b]->name.c_str(), bind)) return false;
        out = bind.mul(ToM34(sdata->GetBoneDataSkinToBone(b)));
        return dc::finiteM(out);
    };
    for (const char* name : {"NPC Spine2 [Spn2]", "NPC Spine1 [Spn1]", "NPC Spine [Spn0]", "NPC Pelvis [Pelv]"})
        for (std::uint32_t b = 0; b < nb; ++b)
            if (skin->bones[b] && skin->bones[b]->name == name && use(b)) return true;
    for (std::uint32_t b = 0; b < nb; ++b) if (use(b)) return true;
    return false;
}

const RE::TESModelTextureSwap::AlternateTexture* SwapFor(const RE::TESModelTextureSwap* swap, const char* name) {
    if (!swap || !swap->alternateTextures || !name) return nullptr;
    for (std::uint32_t i = 0; i < swap->numAlternateTextures; ++i)
        if (const auto& a = swap->alternateTextures[i]; a.textureSet && a.name3D == name) return &a;
    return nullptr;
}

dc::preview::Look LookOf(RE::BSTriShape* shape, const RE::TESModelTextureSwap* swap, RE::BGSTextureSet* skin = nullptr, const float* tint = nullptr) {
    dc::preview::Look look;
    const auto& geo = shape->GetGeometryRuntimeData();
    if (auto* alpha = geo.alphaProperty.get())
        look.cutout = alpha->GetAlphaTesting() || alpha->GetAlphaBlending();
    auto* lit = netimmerse_cast<RE::BSLightingShaderProperty*>(geo.shaderProperty.get());
    if (!lit) return look;
    look.twoSided = lit->flags.all(RE::BSShaderProperty::EShaderPropertyFlag::kTwoSided);
    RE::NiPointer<RE::NiSourceTexture> texture;
    const bool lighting = lit->material && lit->material->GetType() == RE::BSShaderMaterial::Type::kLighting;
    const bool bare = lighting && lit->material->GetFeature() == RE::BSShaderMaterial::Feature::kFaceGenRGBTint;
    look.skin = bare && tint;
    if (look.skin) std::copy_n(tint, 3, look.tint);
    const auto* other = SwapFor(swap, shape->name.c_str());
    if (auto* set = other ? other->textureSet : bare ? skin : nullptr) {
        const char* path = set->GetTexturePath(RE::BSTextureSet::Texture::kDiffuse);
        if (path && *path) static_cast<RE::BSTextureSet*>(set)->SetTexture(RE::BSTextureSet::Texture::kDiffuse, texture);
        if (path && *path && !texture) spdlog::info("preview: no picture for '{}' ({})", shape->name.c_str() ? shape->name.c_str() : "?", path);
    }
    if (!texture && lighting)
        texture = static_cast<RE::BSLightingShaderMaterialBase*>(lit->material)->diffuseTexture;
    if (!texture) return look;

    look.texture = std::shared_ptr<void>(new RE::NiPointer<RE::NiSourceTexture>(std::move(texture)), [](void* held) {
        if (auto* tasks = SKSE::GetTaskInterface())
            tasks->AddTask([held] { delete static_cast<RE::NiPointer<RE::NiSourceTexture>*>(held); });
    });
    return look;
}

float HalfAt(const std::uint8_t* p) {
    std::uint16_t h;
    std::memcpy(&h, p, 2);
    return HalfToF32(h);
}
}

ID3D11ShaderResourceView* PictureOf(const dc::preview::Look& look) {
    if (!look.texture) return nullptr;
    const auto* held = static_cast<const RE::NiPointer<RE::NiSourceTexture>*>(look.texture.get());
    const auto* tex = *held ? (*held)->rendererTexture : nullptr;
    return tex ? reinterpret_cast<ID3D11ShaderResourceView*>(tex->resourceView) : nullptr;
}

bool PlaceInBind(RE::BSTriShape* shape, const PreviewBody& body, dc::M34& out) {
    return shape && BindPlace(shape->GetGeometryRuntimeData().skinInstance.get(), body, out);
}

bool ReadPreviewPiece(RE::BSTriShape* shape, const PreviewBody& body, const RE::TESModelTextureSwap* swap, RE::BGSTextureSet* skin, dc::preview::Armour& out) {
    dc::M34 place{};
    if (!PlaceInBind(shape, body, place)) return false;
    const auto before = out.draw.pieces.size();
    std::vector<std::pair<std::size_t, std::uint32_t>> parts;
    if (ReadForCut(shape, out.draw, 0, parts) || out.draw.pieces.size() == before) return false;
    out.place.push_back(place);
    out.look.resize(out.draw.pieces.size(), std::uint32_t(out.looks.size()));
    out.looks.push_back(LookOf(shape, swap, skin, body.tinted ? body.tint : nullptr));
    return true;
}

bool ReadPreviewCape(const detect::CloakGroup& group, const std::vector<const RE::TESModelTextureSwap*>& swaps, const PreviewBody& body,
                     bool fitted, const Config& cfg, dc::preview::Cape& out, std::string& why) {
    dc::M34 spine{}, invSpine{};
    if (!body.bind("NPC Spine2 [Spn2]", spine) || !dc::invertAffine(spine, invSpine)) { why = "missing NPC Spine2 [Spn2] bone"; return false; }
    out.refAlign = TurnOf(spine);
    if (auto* skin = group.shapes.front()->GetGeometryRuntimeData().skinInstance.get()) {
        TorsoBone torso;
        dc::M34 inv{};
        if (FindTorsoBone(skin, skin->skinData.get(), torso) && dc::invertAffine(ToM34(torso.skinToSpine2), inv)) out.refAlign = TurnOf(inv);
    }
    out.fur = detect::IsFurCloak(group, cfg);
    CloakInstance inst;
    inst.label = group.label;
    inst.refAlign = out.refAlign;
    dc::invertAffine(inst.refAlign, inst.invRefAlign);
    for (std::size_t n = 0; n < group.shapes.size(); ++n) {
        auto* shape = group.shapes[n].get();
        auto* skin = shape->GetGeometryRuntimeData().skinInstance.get();
        auto* part = skin ? skin->skinPartition.get() : nullptr;
        auto* sdata = skin ? skin->skinData.get() : nullptr;
        if (!part || !sdata || !skin->bones) { why = "missing skinInstance/skinPartition/skinData"; continue; }
        const RE::NiSkinPartition::Partition* first = nullptr;
        for (std::uint32_t i = 0; i < part->numPartitions && !first; ++i)
            if (part->partitions[i].buffData && part->partitions[i].vertices) first = &part->partitions[i];
        const std::uint32_t whole = part->vertexCount ? part->vertexCount : shape->GetTrishapeRuntimeData().vertexCount;
        VbLayout lay{};
        if (!first || !first->buffData->rawVertexData ||
            !InspectLayout(first->buffData->vertexDesc, first->buffData, first->vertices, whole, lay)) { why = "could not read vertex buffer"; continue; }
        std::vector<std::uint8_t> bytes(std::size_t(lay.count) * lay.stride);
        if (!SafeCopy(bytes.data(), first->buffData->rawVertexData, bytes.size())) { why = "could not read vertex buffer"; continue; }
        TorsoBone torso;
        const bool onTorso = FindTorsoBone(skin, sdata, torso);
        dc::preview::CapeShape cape;
        cape.onTorso = onTorso;
        dc::M34 place{};
        if (onTorso) cape.skinToRef = out.refAlign.mul(ToM34(torso.skinToSpine2));
        else if (BindPlace(skin, body, place)) cape.skinToRef = out.refAlign.mul(invSpine.mul(place));
        else { why = "missing NPC Spine2 [Spn2] bone"; continue; }
        ShapeRead read;
        ReadShape(shape, lay, bytes.data(), onTorso ? torso.bone : 0, onTorso && torso.own, cape.skinToRef, out.shapes.empty(), group.label, read);
        if (read.in.indices.empty()) { why = "no visible triangles in skinPartition"; continue; }
        cape.in = std::move(read.in);
        const auto& vd = first->buffData->vertexDesc;
        using V = RE::BSGraphics::Vertex;
        if (vd.HasFlag(V::VF_UV)) if (const auto at = vd.GetAttributeOffset(V::VA_TEXCOORD0); at + 4u <= lay.stride) {
            cape.uv.resize(std::size_t(lay.count) * 2);
            for (std::uint32_t v = 0; v < lay.count; ++v)
                for (int k = 0; k < 2; ++k) cape.uv[2 * v + k] = HalfAt(bytes.data() + std::size_t(v) * lay.stride + at + 2 * k);
        }
        cape.look = std::uint32_t(out.looks.size());
        out.looks.push_back(LookOf(shape, n < swaps.size() ? swaps[n] : nullptr));
        auto sb = std::make_unique<ShapeBridge>();
        if (onTorso) sb->s2bSpine2 = ToM34(torso.skinToSpine2);
        dc::invertAffine(sb->s2bSpine2, sb->invS2bSpine2);
        inst.shapes.push_back(std::move(sb));
        out.shapes.push_back(std::move(cape));
    }
    if (out.shapes.empty()) { if (why.empty()) why = "no usable shapes"; return false; }
    why.clear();
    if (fitted && !group.builtIn && body.armour && out.shapes.front().onTorso) {
        std::vector<dc::ShapeMeshInput> inputs;
        for (auto& s : out.shapes) inputs.push_back(s.in);
        LoadSculpt(Wearer{body.armour, {body.model, nullptr}, body.female, body.weight}, inst, inputs, cfg.useSingleWeightFits);
        if (!inst.manualSkin.empty()) {
            for (std::size_t i = 0; i < inputs.size(); ++i) out.shapes[i].in = std::move(inputs[i]);
            out.sculpted = true;
            out.refit = inst.refitSculpt;
            out.tuckSides = inst.tuckSides;
        }
    }
    return true;
}

bool RegisterMotionVectors(CloakInstance& inst) {
    if (!inst.mesh) return true;
    bool retry = false;
    for (std::size_t si = 0; si < inst.shapes.size() && si < inst.mesh->shapes.size(); ++si) {
        auto& sb = *inst.shapes[si];
        if (sb.mvKey || sb.mvNever || !sb.shape || !sb.fakePart || sb.fakePart->bufs.empty()) continue;
        sb.mvNever = true;
        if (!sb.fakePart->OneBlock()) continue;
        auto& ob = *sb.fakePart->bufs[0];
        if (!ob.vb || ob.layout.skinOff == kNoOff || !sb.OwnsDraw() || !sb.SameBones()) continue;
        const std::uint32_t nb = sb.sourceData->GetBoneCount();
        const std::uint32_t nv = ob.layout.count;
        const auto& bindings = inst.mesh->shapes[si].verts;
        if (!nv || sb.mvSkin.size() < nv || bindings.size() < nv || sb.spine2BoneIdx >= nb || sb.mvIndices.empty() ||
            ob.cpuBytes.size() < std::size_t(nv) * ob.layout.stride) continue;

        auto& parts = sb.fakePart->parts;
        std::vector<std::int32_t> vpart(nv, -1);
        if (parts.size() == 1) {
            std::fill(vpart.begin(), vpart.end(), 0);
        } else {
            std::vector<std::uint32_t> tri;
            for (std::uint32_t pi = 0; pi < parts.size(); ++pi) {
                const auto& pt = parts[pi];
                if (pt.vertexMap) {
                    for (std::uint16_t k = 0; k < pt.vertices; ++k)
                        if (pt.vertexMap[k] < nv) vpart[pt.vertexMap[k]] = std::int32_t(pi);
                } else {
                    tri.clear();
                    EmitPartitionTriangles(pt, nv, tri);
                    for (std::uint32_t v : tri) vpart[v] = std::int32_t(pi);
                }
            }
        }
        dcp::mvg::ShapeDesc d;
        d.vb = ob.vb;
        d.label = inst.label + " / " + (sb.shape->name.c_str() ? sb.shape->name.c_str() : "");
        d.player = inst.actorId == 0x14;
        d.vertexCount = nv;
        d.stride = ob.layout.stride;
        d.posFloat = ob.layout.posFloat;
        d.bytes = ob.cpuBytes.data();
        d.indices = sb.mvIndices;
        d.boneIdx.assign(std::size_t(nv) * 4, 0u);
        d.weights.assign(std::size_t(nv) * 4, 0.0f);
        std::vector<int> slotOf(nb, -1);
        bool bad = false;
        auto slot = [&](std::uint32_t g) -> std::uint32_t {
            if (g >= nb || !sb.activeBones[g]) {
                bad = true;
                return 0;
            }
            if (slotOf[g] < 0) {
                slotOf[g] = int(d.bones.size());
                d.bones.emplace_back(sb.activeBones[g]);
                d.skinToBone.push_back(sb.sourceData->GetBoneDataSkinToBone(g));
            }
            return std::uint32_t(slotOf[g]);
        };
        for (std::uint32_t v = 0; v < nv && !bad; ++v) {
            const bool driven = (!sb.furLinks.empty() || bindings[v].freeWeight > 0.0f) && v < ob.vertDrivePal.size() && ob.vertDrivePal[v] != 0xFFu;
            if (driven) {
                d.boneIdx[std::size_t(v) * 4] = slot(sb.spine2BoneIdx);
                d.weights[std::size_t(v) * 4] = 1.0f;
                continue;
            }
            if (vpart[v] >= 0) {
                const std::uint8_t* sp = ob.cpuBytes.data() + std::size_t(v) * ob.layout.stride + ob.layout.skinOff;
                std::uint16_t hw[4];
                std::memcpy(hw, sp, 8);
                const std::uint8_t* bi = sp + 8;
                for (int k = 0; k < 4; ++k) {
                    const float w = HalfToF32(hw[k]);
                    if (!(w > 0.0f)) continue;
                    d.boneIdx[std::size_t(v) * 4 + k] = slot(bi[k]);
                    d.weights[std::size_t(v) * 4 + k] = w;
                }
                continue;
            }
            for (int k = 0; k < 4; ++k) {
                const float w = sb.mvSkin[v].w[k];
                if (!(w > 0.0f)) continue;
                d.boneIdx[std::size_t(v) * 4 + k] = slot(sb.mvSkin[v].bone[k]);
                d.weights[std::size_t(v) * 4 + k] = w;
            }
        }
        if (bad || d.bones.empty()) continue;
        const void* key = ob.vb;
        switch (dcp::mvg::Register(std::move(d))) {
        case dcp::mvg::RegResult::kOk:
            sb.mvKey = const_cast<void*>(key);
            sb.mvNever = false;
            break;
        case dcp::mvg::RegResult::kFull:
            sb.mvNever = false;
            retry = true;
            break;
        case dcp::mvg::RegResult::kNever:
            break;
        }
    }
    return !retry;
}

void RetryMotionVectors(CloakInstance& inst) {
    if (++inst.mvRetryTick < 120) return;
    inst.mvRetryTick = 0;
    bool want = false;
    for (auto& sbp : inst.shapes) {
        if (!sbp || sbp->mvNever) continue;
        if (sbp->mvKey && !dcp::mvg::Registered(sbp->mvKey)) sbp->mvKey = nullptr;
        want |= !sbp->mvKey;
    }
    if (want) RegisterMotionVectors(inst);
}

AttachState PollAttach(CloakInstance& inst, const Config& cfg, std::string& reason) {
    if (inst.ready) return AttachState::Ready;
    if (!inst.build) {
        reason = "no mesh build";
        return AttachState::Failed;
    }
    const AttachBuild& b = *inst.build;
    if (!b.done.load(std::memory_order_acquire)) return AttachState::Pending;
    if (!b.ok) {
        reason = b.err;
        LogSkipOnce(inst.groupKey, inst.label, reason);
        return AttachState::Failed;
    }

    ShapeScan scan;
    for (const auto& sbp : inst.shapes) {
        auto* shape = sbp ? sbp->shape.get() : nullptr;
        auto* skin = shape ? shape->GetGeometryRuntimeData().skinInstance.get() : nullptr;
        if (!skin || skin != sbp->sourceSkin.get() || skin->skinPartition.get() != sbp->origPartition.get() ||
            FakeRegistry().contains(skin->skinPartition.get()) || !sbp->SameBones() ||
            !CanScanShape(shape, inst.attachRoot.get(), &scan) || !scan.live.contains(inst.spine2Node.get()) ||
            shape->GetGeometryRuntimeData().rendererData != sbp->origRendererData) {
            reason = "the shape changed while its mesh was prepared";
            return AttachState::Retry;
        }
    }
    const auto tAct = std::chrono::steady_clock::now();
    inst.mesh = b.mesh;
    inst.meshInfo = b.info;
    inst.sheetMode = b.sheetOk;
    if (inst.sheetMode) inst.sheet = b.sheetProto;
    else inst.sim = b.simProto;

    const std::uint16_t kHalfOne = F32ToHalf(1.0f);
    const auto& moved = inst.fittedSkin.empty() ? inst.manualSkin : inst.fittedSkin;
    const bool direct = render::OnRenderThread();
    std::vector<dc::vbq::Packet> initial;
    for (std::size_t si = 0; si < inst.shapes.size(); ++si) {
        auto& sb = *inst.shapes[si];
        const auto& bindings = inst.mesh->shapes[si].verts;
        for (auto& ob : sb.fakePart->bufs) {
            if (ob->follows || ob->layout.skinOff == kNoOff) continue;
            const std::uint32_t cnt = std::min<std::uint32_t>(ob->layout.count, std::uint32_t(bindings.size()));
            for (std::uint32_t v = 0; v < cnt; ++v) {
                if (si<moved.size() && v<moved[si].size()) {
                    auto* vp=ob->cpuBytes.data()+size_t(v)*ob->layout.stride;
                    WritePos(vp,moved[si][v],ob->layout.posFloat);
                    auto& lay=ob->layout;
                    if(lay.normOff!=kNoOff && bindings[v].freeWeight<=0.f) {
                        const auto rt=sb.invS2bSpine2.mul(inst.invRefAlign);
                        auto n=dc::unitOr(rt.vec(bindings[v].restNormal),{0,-1,0});
                        auto* np=vp+lay.normOff;
                        np[0]=PackSNorm8(n.x); np[1]=PackSNorm8(n.y); np[2]=PackSNorm8(n.z);
                        if(lay.tanOff!=kNoOff) {
                            auto t=dc::unitOr(rt.vec(bindings[v].restTangent),{1,0,0});
                            auto b=dc::unitOr(dc::cross(n,t),{0,0,1})*sb.basisSign(v);
                            auto* tp=vp+lay.tanOff;
                            tp[0]=PackSNorm8(t.x); tp[1]=PackSNorm8(t.y); tp[2]=PackSNorm8(t.z);
                            np[3]=PackSNorm8(b.y); tp[3]=PackSNorm8(b.z);
                            if(lay.posHasW) std::memcpy(vp+12,&b.x,4);
                        }
                    }
                }
                if (sb.furLinks.empty() && bindings[v].freeWeight <= 0.0f) continue;
                const std::uint8_t pal = v < ob->vertDrivePal.size() ? ob->vertDrivePal[v] : 0xFFu;
                if (pal == 0xFFu) continue;
                std::uint8_t* sp = ob->cpuBytes.data() + std::size_t(v) * ob->layout.stride + ob->layout.skinOff;
                const std::uint16_t w[4] = {kHalfOne, 0, 0, 0};
                const std::uint8_t idx[4] = {pal, 0, 0, 0};
                std::memcpy(sp, w, 8);
                std::memcpy(sp + 8, idx, 4);
            }
            if (sb.capeLayout && sb.capeLayout->split()) {
                sb.capeLayout->pack(ob->cpuBytes);
                ob->cpuBytes.resize(std::size_t(sb.capeLayout->vertexCapacity)*sb.capeLayout->layout.stride);
            }
            if (direct) {
                render::UploadFullBuffer(ob->vb, ob->cpuBytes.data(), std::uint32_t(ob->cpuBytes.size()));
            } else if (ob->queue) {
                initial.push_back({ob->queue.get(), ob->cpuBytes.data(), ob->cpuBytes.size()});
            }
        }
    }
    if (!initial.empty()) dc::vbq::PublishTogether(initial);
    for (auto& shape : inst.shapes) {
        auto& sb = *shape;
        sb.InstallDraw();
        auto* driveParent = sb.driveBoneNode ? sb.driveBoneNode->AsNode() : nullptr;
        NeuterFSMPBones(sb, driveParent ? driveParent : inst.spine2Node->AsNode());
    }
    RegisterMotionVectors(inst);

    if (!inst.sheetMode) {
        dc::M34 refWorld{};
        if (LiveRefFrame(inst, refWorld)) inst.sim.reset(refWorld);
    }
    const float actMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - tAct).count();
    if (inst.sheetMode) {
        spdlog::info("'{}': guide sheet {} x {} points over {} vertices", inst.label, inst.sheet.cols(), inst.sheet.rows(),
                     inst.meshInfo.proxyVerts);
    } else {
        spdlog::info("'{}': not one sheet (thickness {:.1f}), per-vertex cloth is used", inst.label, b.thickness);
    }
    spdlog::info("attached to '{}' (slot {}) on {:08X} ({}, {} shape(s)): {} proxy verts ({} pinned, {} free), {} edges, {} bend, dblSided={}",
                 inst.label, inst.bipedSlot, inst.actorId, inst.origHadSMP ? "SMP taken over" : "static -> dynamic",
                 inst.shapes.size(), inst.meshInfo.proxyVerts, inst.meshInfo.pinnedProxy, inst.meshInfo.freeProxy,
                 inst.meshInfo.structEdges, inst.meshInfo.bendEdges, int(inst.meshInfo.doubleSidedCollapsed));
    spdlog::info("attach '{}': read {:.2f} ms, mesh {}, take-over {:.2f} ms (main thread: read + take-over)", inst.label,
                 inst.readMs, inst.meshShared ? std::string("shared with another actor")
                                               : std::format("built in {:.1f} ms{}", b.buildMs, cfg.asyncAttach ? " in the background" : ""),
                 actMs);
    inst.build.reset();
    inst.attachRoot.reset();
    if (inst.painted && inst.hide!=HideMode::Nothing && !inst.fit.hidesPart())
        spdlog::info("Keeping saved armour mask for '{}' with painted protection",inst.label);
    inst.liveMasks=inst.maskBody && inst.hide==HideMode::All && inst.setup.bodyShell && !inst.painted && !inst.fit.hidesPart();
    if (!inst.liveMasks && inst.painted && inst.maskBody && !inst.faceMasks.empty() && !inst.fit.hidesPart()) {
        MaskBody(inst,inst.maskBody.get(),0);
        spdlog::info("Sculpt mask applied to {} of {} groups",inst.maskedShapes.size(),inst.faceMasks.size());
    }
    inst.ready = true;
    ClearSkip(inst.groupKey);
    return AttachState::Ready;
}

void ResyncCloak(CloakInstance& inst) {
    inst.contact.clear();
    if (!inst.ready) return;
    if (inst.linkedFur && !inst.shapes.empty() && inst.shapes.front()->pausedFur)
        inst.shapes.front()->pausedFur->valid=false;
    if (inst.rigMode) inst.rig.resync();
    else if (inst.sheetMode) inst.sheet.resync();
    else inst.sim.resync();
}

void ClearMeshCache() {
    MeshCache().clear();
}

std::uint32_t ShapeObjects(const CloakInstance& inst, const void** out, std::uint32_t max) {
    std::uint32_t n = 0;
    for (const auto& sb : inst.shapes) {
        if (!sb || !sb->shape) continue;
        if (n < max) out[n] = static_cast<const RE::BSGeometry*>(sb->shape.get());
        ++n;
    }
    return n;
}

bool LiveRefFrame(const CloakInstance& inst, dc::M34& outRefWorld) {
    if (!inst.spine2Node) return false;
    const dc::M34 spW = ToM34(inst.spine2Node->world);
    if (!dc::finiteM(spW)) return false;
    outRefWorld = spW.mul(inst.invRefAlign);
    return dc::finiteM(outRefWorld);
}

void FillBoneMats(const CloakInstance& inst, std::vector<dc::M34>& outMats) {
    outMats.clear();
    if (inst.rigMode || inst.replaced) return;
    if (inst.shapes.empty() || !inst.shapes[0] || !inst.shapes[0]->shape) return;
    const auto& sb = *inst.shapes[0];
    const std::size_t nb = sb.allS2B.size();
    if (nb != sb.activeBones.size()) return;
    outMats.resize(nb);
    for (std::size_t b = 0; b < nb; ++b) {
        if (auto* bn = sb.activeBones[b]) {
            const dc::M34 m = ToM34(bn->world).mul(sb.allS2B[b]);
            outMats[b] = dc::finiteM(m) ? m : dc::M34{};
        } else {
            outMats[b] = dc::M34{};
        }
    }
}

void CheckRigidBones(CloakInstance& inst) {
    for (auto& sb : inst.shapes) {
        if (!sb || !sb->OwnsDraw() || !sb->SameBones()) {
            inst.replaced = true;
            return;
        }
        if (!sb->rigidActive || !sb->sourceWorlds) continue;
        for (std::size_t b = 0; b < sb->activeBones.size(); ++b) {
            auto* want = sb->activeBones[b];
            if (!want || want == sb->origBones[b].get()) continue;
            if (sb->sourceBones[b] != want || sb->sourceWorlds[b] != &want->world) {
                sb->sourceBones[b] = want;
                sb->sourceWorlds[b] = &want->world;
            }
        }
    }
}

void StepCloak(CloakInstance& inst, float dt, const dc::FrameInput& inWorn, const dc::SimParams& pAll,
               dc::CapeLayer* capture, const dc::CapeLayer* inner) {
    if (inst.frozen) return;

    thread_local dc::SimParams ownParams;
    ownParams = pAll;
    ownParams.hideClippingArmor = inst.hide!=HideMode::Nothing;
    if (inst.fit.transforms()) ownParams.shoulderClampHeight = dc::clampHeight(pAll.shoulderClampHeight + inst.fit.lineShift());
    const dc::SimParams& pWorn = ownParams;

    thread_local dc::FrameInput plainIn;
    thread_local dc::SimParams plainParams;
    const bool plain = inst.noFit || inWorn.cutOnly;
    if (plain) {
        plainIn = inWorn;
        plainIn.armour.reset();
    }
    if (inst.noFit) {
        plainIn.manualFit = true;
        plainIn.tuckSides = 0;
        plainParams = pWorn;
        plainParams.avoidShoulderSpikes = plainParams.hideClippingArmor = plainParams.hideCapeAtNeck = false;
        capture = nullptr;
        inner = nullptr;
    }
    const dc::FrameInput& in = plain ? plainIn : inWorn;
    const dc::SimParams& pIn = inst.noFit ? plainParams : pWorn;
    dc::SimParams heavy;
    const dc::SimParams* pp = &pIn;
    if (inst.fur && pIn.furWeight > 0.0f) {
        heavy = dc::HeavierParams(pIn);
        pp = &heavy;
    }
    const dc::SimParams& p = *pp;
    auto& contact = inst.contact;
    contact.tuckUnder=inst.tuckUnder && !inst.noFit;
    const bool onTorso=!inst.shapes.empty() && inst.shapes[0] && inst.shapes[0]->driveBoneNode.get()==inst.spine2Node.get();

    const auto* carry=onTorso && !inner && inst.mesh && !inst.rigMode ? contact.carry(*inst.mesh,in,p) : nullptr;
    if (inst.rigMode) inst.rig.step(dt, in, p, inst.lastStats);
    else if (inst.sheetMode) inst.sheet.step(dt, in, p, inst.lastStats, carry);
    else inst.sim.step(dt, in, p, inst.lastStats, carry);
    const bool cutting=!inWorn.reattaching && (pWorn.hideClippingArmor || inst.hideCape || inst.setup.hideCollar || inst.tuckUnder) && inst.cutBody && !inst.painted && inWorn.armour && inWorn.hasShell && inst.mesh &&
        !inst.rigMode && !inst.shapes.empty() && inst.shapes[0] && inst.cutRefused!=inWorn.armour &&
        inst.cutLost<=kCutTries;
    contact.keepDrawn=cutting;
    const bool masking=!inWorn.reattaching && (!cutting || !inst.cutLeft.empty()) && p.hideClippingArmor && inst.hide==HideMode::All && inst.maskBody && !inst.painted && !inst.fit.hidesPart() && in.armour && in.hasShell;
    const bool neck=p.hideCapeAtNeck && in.hasShell && !inst.fit.drawsNeck();
    const bool layers=p.faceContacts && (capture || inner);
    inst.layered=layers && inner;
    if (inst.rigMode || !inst.mesh || (!p.faceContacts && !masking && !neck) || (!in.armour && !in.hipGearCount && !neck && !layers)) {
        contact.clear();
        if (cutting) KeepForCut(inst,inWorn,p); else inst.cutFrame.surface.reset();
        return;
    }
    const auto start = std::chrono::steady_clock::now();
    if (inst.sheetMode) inst.sheet.writeLocal(contact.pos, contact.normal);
    else inst.sim.writeLocal(in.spine2World, in.cameraDist, p, contact.pos, contact.normal);
    const bool wrapped=inst.fit.points.enabled && !inst.manualSkin.empty() ? !inst.sheetMode :
        !inst.originalSkin.empty() && !inst.shapes.empty() && inst.shapes.front() &&
        (!inst.sheetMode || inst.shapes.front()->wrapsChest);
    contact.fitCollar=false;
    contact.rise=inst.sheetMode ? inst.sheet.grid().rise() : 0.0f;
    if (inst.sheetMode) contact.gears=inst.sheet.grid().gearLocal(); else contact.gears.clear();
    contact.tucked=inst.sheetMode ? inst.sheet.tucked() : 0.0f;
    contact.farOut=inst.sheetMode ? inst.sheet.grid().farOut() : 0.0f;
    if (!inst.shapes.empty() && inst.shapes[0]) {
        const auto& primary=*inst.shapes[0];
        if (primary.driveBoneNode.get()==inst.spine2Node.get()) {
            contact.refToSkin=primary.invS2bSpine2.mul(inst.invRefAlign);
            contact.fitCollar=inst.sheetMode && !wrapped && (!in.manualFit || inst.refitSculpt);
        }
    }
    const bool guard=p.faceContacts && ((in.armour && in.hasShell) || layers) && (inst.sheetMode || wrapped) && onTorso;
    if ((masking || guard || neck) && !inst.shapes.empty() && inst.shapes[0]) {
        const dc::MaskPose draw{inst.shapes[0]->mvSkin,!inst.manualSkin.empty() && !contact.fitCollar ? &inst.manualSkin[0] :
            wrapped ? &inst.originalSkin : !inst.sheetMode && inst.cutSkin.size()==inst.shapes[0]->mvSkin.size() ? &inst.cutSkin : nullptr,guard,neck,masking,
            inst.shapes[0]->patches.empty() ? nullptr : &inst.shapes[0]->patches,wrapped,
            guard ? capture : nullptr,guard ? inner : nullptr,
            inst.authoredSkin.size()==inst.shapes[0]->mvSkin.size() ? &inst.authoredSkin : nullptr};
        contact.solve(*inst.mesh,in,p,dt,inst.lastStats,&draw);
    } else contact.solve(*inst.mesh,in,p,dt,inst.lastStats);
    contact.restGear(in,p,inst.lastStats);
    if (cutting) KeepForCut(inst,inWorn,p); else inst.cutFrame.surface.reset();
    inst.lastStats.stepMs += std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now()-start).count();
}

bool PosePausedFur(CloakInstance& inst) {
    if (!inst.ready || inst.replaced || !inst.linkedFur || !inst.mesh || inst.shapes.empty() ||
        inst.mesh->shapes.empty() || (inst.cut && !inst.cut->held)) return false;
    auto& base=*inst.shapes.front();
    if (!base.fakePart || base.fakePart->bufs.empty()) return false;
    const auto& hide=inst.mesh->shapes.front().verts;
    const auto& src=*base.fakePart->bufs.front();
    if (src.layout.count<hide.size() || base.mvSkin.size()<hide.size() ||
        src.cpuBytes.size()<hide.size()*src.layout.stride) return false;
    if (!base.pausedFur) {
        auto pins=std::make_unique<dc::PausedFur>(hide,inst.shapes.size());
        for (std::size_t si=1;si<inst.shapes.size();++si) {
            const auto& sb=*inst.shapes[si];
            if (sb.furLinks.empty()) continue;
            if (!sb.fakePart || sb.fakePart->bufs.empty()) return false;
            const auto& ob=*sb.fakePart->bufs.front();
            if (ob.layout.count<sb.furLinks.size() || ob.cpuBytes.size()<sb.furLinks.size()*ob.layout.stride)
                return false;
            pins->link(si,hide,sb.furLinks);
        }
        base.pausedFur=std::move(pins);
    }
    auto& pins=*base.pausedFur;
    dc::M34 frame{}, inverse{};
    if (pins.pins.empty() || !LiveRefFrame(inst,frame) || !dc::invertAffine(frame,inverse)) return false;
    thread_local std::vector<dc::M34> bones;
    FillBoneMats(inst,bones);
    if (bones.empty()) return false;
    const auto skinToRef=inst.refAlign.mul(base.s2bSpine2);
    if (!pins.changed([&](std::size_t k) {
        const auto bind=ReadPos(src.cpuBytes.data()+k*src.layout.stride,src.layout.posFloat);
        return dc::PoseHidePoint(bind,base.mvSkin[k],bones,inverse,skinToRef.point(bind));
    })) return false;

    const bool direct=render::OnRenderThread();
    const float thickness=inst.layered ? dc::kLayeredFur : 1.f;
    std::vector<dc::vbq::Packet> packets;
    if (!direct) packets.reserve(inst.shapes.size()-1);
    for (std::size_t si=1;si<inst.shapes.size();++si) {
        if (pins.copies[si].empty()) continue;
        auto& sb=*inst.shapes[si];
        auto& ob=*sb.fakePart->bufs.front();
        pins.apply(si,sb.furLinks,thickness,sb.invS2bSpine2.mul(inst.invRefAlign),[&](std::size_t v,dc::V3 p) {
            WritePos(ob.cpuBytes.data()+v*ob.layout.stride,p,ob.layout.posFloat);
        });
        if (sb.capeLayout && sb.capeLayout->split() &&
            ShowParts(sb,{},inst.layered,false,direct ? nullptr : &packets)) continue;
        if (direct) {
            if (ob.queue) dc::vbq::Drain(*ob.queue,render::UploadFullBuffer);
            render::UploadFullBuffer(ob.vb,ob.cpuBytes.data(),std::uint32_t(ob.cpuBytes.size()));
        } else if (ob.queue) {
            packets.push_back({ob.queue.get(),ob.cpuBytes.data(),ob.cpuBytes.size()});
        }
    }
    if (!packets.empty()) dc::vbq::PublishTogether(packets);
    return true;
}

void UploadFrame(CloakInstance& inst, const dc::M34& refWorld, float cameraDist, const Config& cfg) {
    if (!inst.ready || inst.replaced || (!inst.rigMode && !inst.mesh)) return;
    if (inst.rigMode) {
        ApplyRigPose(inst);
        return;
    }
    for (const auto& s : inst.shapes) {
        if (!s || !s->OwnsDraw() || !s->SameTables()) {
            inst.replaced = true;
            return;
        }
    }

    const auto paired=[&] { return inst.cut && !inst.cut->cloth.empty() && !inst.cut->held &&
        inst.cut->state.load(std::memory_order_acquire)==ArmourCut::kDrawn; };
    if (paired() && (!inst.cutFrame.surface || !inst.setup.bodyShell || !inst.cutBody)) HoldCut(inst);
    RetryMotionVectors(inst);
    thread_local std::vector<dc::V3> pLocal, nLocal, sPos, sNorm, sTan;
    bool writePinned = false;
    if (inst.sheetMode) {
        if (!inst.contact.active) inst.sheet.writeLocal(pLocal, nLocal);
        const bool refit = inst.sheet.takeCollarDirty();
        writePinned = refit || inst.contact.collarActive || inst.wroteLiveCollar;
        inst.wroteLiveCollar = inst.contact.collarActive;
        if (refit) {
            spdlog::info("'{}': shoulder part fitted to the armour, {} vertices moved, {:.0f}% of the collar deep inside it{}", inst.label, inst.sheet.collarMoved(),
                         inst.sheet.buried() * 100.0f, inst.sheet.tucked() > 0.0f ? std::format(": the collar is tucked in {:.0f}%", inst.sheet.tucked() * 100.0f) : std::string());
        }
    } else {
        if (!inst.contact.active) inst.sim.writeLocal(refWorld, cameraDist, EffectiveSim(cfg, inst.setup), pLocal, nLocal);
    }

    const bool direct = render::OnRenderThread();

    std::vector<dc::vbq::Packet> packets;
    const bool batch = !direct && inst.shapes.size() > 1;
    if (batch) packets.reserve(inst.shapes.size());
    thread_local dc::LayerOffsets layers;
    thread_local std::vector<dc::V3> hide,hideN,hideT;
    thread_local std::vector<std::array<dc::FurBasis,4>> basis;
    thread_local dc::FurBasisCache peltCache;
    if (inst.furBasisCount) peltCache.begin(inst.furBasisCount);
    dc::M34 basisFrame{};
    basis.clear();
    hide.clear();
    const bool carry=inst.shapes.size()>1 && !inst.contact.drawShift.empty() &&
        std::any_of(inst.shapes.begin()+1,inst.shapes.end(),[](const auto& s){return !s->layerBase.empty();}) &&
        layers.build(*inst.mesh,inst.refAlign.mul(inst.shapes.front()->s2bSpine2),inst.contact.drawShift);
    if (carry && inst.sheetMode && !inst.shapes.front()->wrapsChest && (inst.manualSkin.empty() || inst.refitSculpt))
        layers.addFit(*inst.mesh,inst.contact.active ? inst.contact.pos : pLocal);
    for (std::size_t si = 0; si < inst.shapes.size(); ++si) {
        auto& sb = *inst.shapes[si];
        if (!sb.fakePart || sb.fakePart->bufs.empty()) continue;
        const bool linked=!sb.furLinks.empty() && !hide.empty() &&
                          hide.size()==inst.mesh->shapes[0].verts.size() &&
                          hideN.size()==hide.size() && hideT.size()==hide.size();

        auto& made=inst.contact;
        if (!linked && si==0 && made.active && made.drawFresh && made.drawPos.size()==inst.mesh->shapes[0].verts.size() &&
            made.drawNrm.size()==made.drawPos.size() && made.drawTan.size()==made.drawPos.size()) {
            sPos.swap(made.drawPos);
            sNorm.swap(made.drawNrm);
            sTan.swap(made.drawTan);
            made.drawFresh=false;
        } else if (!linked) inst.mesh->reconstructShape(si, inst.contact.active ? inst.contact.pos : pLocal,
                                    inst.contact.active ? inst.contact.normal : nLocal, sPos, sNorm, sTan);

        const bool dynamic=inst.manualSkin.empty() || inst.refitSculpt;
        const bool pinnedHere=dynamic && (writePinned || (si==0 && inst.sheetMode)) &&
            (!sb.driveBoneNode || sb.driveBoneNode.get()==inst.spine2Node.get());

        dc::M34 refToSkin;
        if (!sb.driveBoneNode || sb.driveBoneNode.get() == inst.spine2Node.get()) {
            refToSkin = sb.invS2bSpine2.mul(inst.invRefAlign);
        } else {
            dc::M34 invDriveW{};
            if (dc::invertAffine(ToM34(sb.driveBoneNode->world), invDriveW)) {
                refToSkin = sb.invS2bSpine2.mul(invDriveW.mul(refWorld));
            } else {
                refToSkin = sb.invS2bSpine2.mul(inst.invRefAlign);
            }
        }
        const auto& bindings = inst.mesh->shapes[si].verts;
        auto& ob = *sb.fakePart->bufs[0];
        const auto& lay = ob.layout;
        const std::uint32_t cnt = std::min<std::uint32_t>(lay.count, std::uint32_t(linked ? sb.furLinks.size() : sPos.size()));
        const auto& shift=inst.contact.drawShift;
        const bool secondary=si!=0 && carry && cnt && sb.layerBase.size()>=cnt;
        const bool shifted=secondary || (si==0 && cnt && shift.size()>=cnt);
        const bool restore=ob.shifted && !shifted;
        ob.shifted=shifted;
        const bool writeNT = cfg.liveNormals && lay.normOff != kNoOff;

        const auto& turn=inst.contact.drawTurn;
        if (si==0 && shifted && !linked && turn.size()>=cnt && sNorm.size()>=cnt && sTan.size()>=cnt) {
            for (std::uint32_t v=0;v<cnt;++v) {
                sNorm[v]=turn[v].apply(sNorm[v]);
                sTan[v]=turn[v].apply(sTan[v]);
            }
        }

        if (!(sb.capeLayout && (sb.capeLayout->split() || paired())) && !sb.furBridges.empty() && sb.pairedIndices!=inst.layered) {
            static const std::vector<fits::U> original;
            for (auto& each:sb.fakePart->bufs) {
                if (!each->capeQueue || !each->live.update(each->indices,inst.layered ? sb.furBridges : original)) continue;
                const auto& indices=each->live.draw;
                const auto* data = reinterpret_cast<const std::uint8_t*>(indices.data());
                const auto size = indices.size()*sizeof(indices[0]);
                if (batch) packets.push_back({each->capeQueue.get(),data,size});
                else each->capeQueue->publish(data,size);
                if (direct) dc::vbq::Drain(*each->capeQueue,render::UploadFullBuffer);
            }
            sb.pairedIndices=inst.layered;
        }

        const bool peltCached=linked && writeNT && inst.furBasisCount &&
            sb.furLinks.front().winding && peltCache.accept(refToSkin);
        bool cached=linked && writeNT && !sb.furLinks.front().winding;
        if (cached && basis.empty()) {
            basisFrame=refToSkin;
            basis.resize(hide.size());
            for (size_t j=0;j<hide.size();++j) {
                const auto n=refToSkin.vec(hideN[j]),t=refToSkin.vec(hideT[j]);

                basis[j][0]=dc::PackFurBasis(n,t);
                basis[j][1]=dc::PackFurBasis(n*(-1.f),t);
                basis[j][2]=dc::PackFurBasis(n,t,-1.f);
                basis[j][3]=dc::PackFurBasis(n*(-1.f),t,-1.f);
            }
        } else if (cached) {
            for (int r=0;r<3;++r)
                if (std::memcmp(basisFrame.m[r],refToSkin.m[r],3*sizeof(float))!=0) cached=false;
        }
        const float thickness=inst.layered ? dc::kLayeredFur : 1.f;
        dc::M34 skinToTuck{};
        const bool tuckEdge=!linked && cnt && sb.tuckPoints.size()>=cnt && dc::invertAffine(refToSkin,skinToTuck);
        const auto seatPoint=[&](std::uint32_t v,dc::V3& bind) {
            if (sb.tuckPoints[v].seat<=0.f) return;
            auto local=skinToTuck.point(bind);
            const float startY=local.y;
            sb.tuckPoints[v].apply(local);
            if (local.y!=startY && dc::finite(local)) bind=refToSkin.point(local);
        };
        for (std::uint32_t v = 0; v < cnt; ++v) {
            if (!linked && bindings[v].freeWeight <= 0.0f) {
                if (shifted || restore || pinnedHere || tuckEdge) {
                    const bool sculpt=!dynamic && si<inst.manualSkin.size() && v<inst.manualSkin[si].size();

                    auto bind=sculpt ? inst.manualSkin[si][v] :
                        si && v<sb.layerBase.size() && (secondary || restore) ? sb.layerBase[v] :
                        !si && (!inst.sheetMode || sb.wrapsChest) && v<inst.originalSkin.size() ? inst.originalSkin[v] :
                        refToSkin.point(sPos[v]);
                    if (secondary) bind+=refToSkin.vec(layers.pinned(*inst.mesh,bindings[v]));
                    else if (shifted) bind+=shift[v];
                    if (tuckEdge) seatPoint(v,bind);
                    WritePos(ob.cpuBytes.data() + std::size_t(v) * lay.stride,bind,lay.posFloat);
                }
                continue;
            }
            std::uint8_t* vp = ob.cpuBytes.data() + std::size_t(v) * lay.stride;
            const auto k=linked ? sb.furLinks[v].primary : v;
            const auto local=linked ? hide[k]+sb.furLinks[v].offset*thickness : sPos[v];
            auto pSkin = refToSkin.point(local);
            if (secondary) pSkin+=refToSkin.vec(layers.at(*inst.mesh,bindings[v]));
            else if (shifted) pSkin+=shift[v];
            if (tuckEdge) seatPoint(v,pSkin);
            WritePos(vp, pSkin, lay.posFloat);
            if (writeNT) {
                const bool reverse=linked && (sb.furLinks[v].winding ? sb.furLinks[v].winding<0 :
                    dc::dot(bindings[v].restNormal,inst.mesh->shapes[0].verts[k].restNormal)<0);
                const dc::FurBasis* packed=cached ? &basis[k][(reverse ? 1 : 0)+(sb.basisSign(v)<0 ? 2 : 0)] :
                    peltCached ? peltCache.get(sb.furLinks[v],hideN[k],hideT[k],sb.basisSign(v)) : nullptr;
                if (packed) {
                    const auto& frame=*packed;
                    std::memcpy(vp+lay.normOff,frame.normal,lay.tanOff==kNoOff ? 3 : 4);
                    if (lay.tanOff!=kNoOff) {
                        std::memcpy(vp+lay.tanOff,frame.tangent,4);
                        if (lay.posHasW) std::memcpy(vp+12,&frame.bx,4);
                    }
                    continue;
                }
                const auto n=linked ? hideN[k]*(reverse ? -1.f : 1.f) : sNorm[v];
                const dc::V3 nSkin = dc::unitOr(refToSkin.vec(n), {0, -1, 0});
                std::uint8_t* np = vp + lay.normOff;
                np[0] = PackSNorm8(nSkin.x);
                np[1] = PackSNorm8(nSkin.y);
                np[2] = PackSNorm8(nSkin.z);
                if (lay.tanOff != kNoOff) {
                    const auto tangent = linked ? sb.furLinks[v].tangent(hideN[k],hideT[k]) : sTan[v];
                    const dc::V3 tSkin = dc::unitOr(refToSkin.vec(tangent), {1, 0, 0});
                    const dc::V3 bSkin = dc::unitOr(dc::cross(nSkin, tSkin), {0, 0, 1})*sb.basisSign(v);
                    np[3] = PackSNorm8(bSkin.y);
                    std::uint8_t* tp = vp + lay.tanOff;
                    tp[0] = PackSNorm8(tSkin.x);
                    tp[1] = PackSNorm8(tSkin.y);
                    tp[2] = PackSNorm8(tSkin.z);
                    tp[3] = PackSNorm8(bSkin.z);
                    if (lay.posHasW) {
                        const float bx = bSkin.x;
                        std::memcpy(vp + 12, &bx, 4);
                    }
                }
            }
        }

        if (!si && inst.linkedFur && cnt==bindings.size()) {
            thread_local std::vector<dc::M34> bones;
            dc::M34 frame{},inverse{};
            const bool live=LiveRefFrame(inst,frame) && dc::invertAffine(frame,inverse);
            if (live) FillBoneMats(inst,bones);
            const auto skinToRef=inst.refAlign.mul(sb.s2bSpine2);
            hide.resize(cnt);
            hideN=sNorm;
            hideT=sTan;
            for (std::uint32_t j=0;j<cnt;++j) {
                const auto bind=ReadPos(ob.cpuBytes.data()+std::size_t(j)*lay.stride,lay.posFloat);
                hide[j]=skinToRef.point(bind);
                if (live && bindings[j].freeWeight<=0 && j<sb.mvSkin.size())
                    hide[j]=dc::PoseHidePoint(bind,sb.mvSkin[j],bones,inverse,hide[j]);
            }
        }
        if (paired() && OnCutStep(sb)) continue;
        if (sb.capeLayout && sb.capeLayout->split()) {
            static const std::vector<fits::U> none;
            const bool neck=sb.linkedDraw && HidesNeck(inst) && inst.setup.bodyShell;
            if (ShowParts(sb,neck ? inst.contact.neckHits : none,inst.layered,false,batch ? &packets : nullptr)) continue;
        }
        if (direct) {
            if (ob.queue) {
                dc::vbq::Drain(*ob.queue, [](void* tgt, const std::uint8_t* b, std::uint32_t sz, std::uint32_t at) {
                    return render::UploadFullBuffer(tgt, b, sz, at);
                });
            }
            render::UploadFullBuffer(ob.vb, ob.cpuBytes.data(), std::uint32_t(ob.cpuBytes.size()));
        } else if (batch && ob.queue) {
            packets.push_back({ob.queue.get(),ob.cpuBytes.data(),ob.cpuBytes.size()});
        } else if (ob.queue) {
            ob.queue->publish(ob.cpuBytes.data(), ob.cpuBytes.size());
        }
    }
    if (!packets.empty()) dc::vbq::PublishTogether(packets);
    SyncCut(inst,cfg);
    SyncMasks(inst,cfg);
    if (!paired()) UpdateNeckIndices(inst,HidesNeck(inst) && inst.setup.bodyShell);
}

void UpdateWetLook(CloakInstance& inst, float wetness, const Config& cfg) {
    const float w = (cfg.wetness && inst.setup.wetLook) ? std::clamp(wetness, 0.0f, 1.0f) : 0.0f;

    if (w > 0.0f || inst.filmOn) {
        const float dark = std::clamp(inst.setup.wetDarken, 0.0f, 0.7f) * w;
        inst.filmOn = dark >= 0.01f;
        for (auto& sb : inst.shapes) {
            if (!sb || !sb->shape) continue;
            sb->UpdateFilm(netimmerse_cast<RE::BSLightingShaderProperty*>(sb->shape->GetGeometryRuntimeData().shaderProperty.get()), dark,
                           cfg.wetDarkenDepthTest);
        }
    }
    if (std::fabs(w - inst.wetLookApplied) < 0.02f && !(w <= 0.02f && inst.wetLookApplied > 0.02f)) return;
    inst.wetLookApplied = w;

    for (auto& sb : inst.shapes) {
        if (!sb || !sb->shape) continue;
        auto* lp = netimmerse_cast<RE::BSLightingShaderProperty*>(sb->shape->GetGeometryRuntimeData().shaderProperty.get());
        if (!lp || !lp->material) continue;
        if (sb->matCloned && lp->material != sb->mat) {
            sb->matCloned = false;
            sb->mat = nullptr;
        }
        if (!sb->matCloned && w > 0.02f) {
            auto* src = static_cast<RE::BSLightingShaderMaterialBase*>(lp->material);
            if (auto* nm = static_cast<RE::BSLightingShaderMaterialBase*>(src->Create())) {
                nm->CopyMembers(src);
                lp->SetMaterial(nm, true);
                nm->~BSLightingShaderMaterialBase();
                RE::free(nm);
                sb->mat = static_cast<RE::BSLightingShaderMaterialBase*>(lp->material);
                if (sb->mat) {
                    sb->specPower0 = sb->mat->specularPower;
                    sb->specScale0 = sb->mat->specularColorScale;
                    sb->specColor0 = sb->mat->specularColor;
                    sb->matCloned = true;
                }
            }
        }
        if (sb->matCloned && sb->mat) {
            using F = RE::BSShaderProperty::EShaderPropertyFlag;
            if (w <= 0.02f) {
                sb->mat->specularPower = sb->specPower0;
                sb->mat->specularColorScale = sb->specScale0;
                sb->mat->specularColor = sb->specColor0;
                continue;
            }
            if (lp->flags.all(F::kVertexLighting)) {
                sb->mat->specularPower = sb->specPower0;
                sb->mat->specularColor = sb->specColor0;
                sb->mat->specularColorScale = sb->specScale0 / (1.0f + 0.5f * (inst.setup.wetGlossBoost - 1.0f) * w);
                continue;
            }

            const float boost = 1.0f + (inst.setup.wetGlossBoost - 1.0f) * w;
            sb->mat->specularPower = std::clamp(sb->specPower0 * (1.0f + 0.8f * w), 1.0f, 160.0f);
            sb->mat->specularColorScale = sb->specScale0 * boost;
            const float damp = 1.0f - inst.setup.wetDarken * 0.4f * w;
            sb->mat->specularColor = RE::NiColor{
                std::clamp(sb->specColor0.red * damp + 0.15f * w, 0.0f, 1.0f),
                std::clamp(sb->specColor0.green * damp + 0.15f * w, 0.0f, 1.0f),
                std::clamp(sb->specColor0.blue * damp + 0.15f * w, 0.0f, 1.0f)};
        }
    }
}

void SetMidRender(bool on) { g_midRender = on; }

void PumpGraveyard(std::uint64_t frame) {
    g_lastFrame = frame;
    PumpFilmClears();
    if (!Orphans().empty()) {
        auto& o = Orphans();
        std::erase_if(o, [frame](const auto& f) {
            if (frame < f->nextCheck + (g_midRender ? 4u : 0u)) return false;
            if (!f->Referenced()) return true;
            f->nextCheck = frame + 120;
            return false;
        });
    }
    if (!g_midRender && !render::FlushInstalled()) dc::vbq::ReleaseClosedDirect();
    if (g_graveyard.empty()) return;
    g_graveyard.erase(
        std::remove_if(g_graveyard.begin(), g_graveyard.end(),
                       [frame](const GraveItem& g) { return frame >= g.frame + 4; }),
        g_graveyard.end());
}

}
