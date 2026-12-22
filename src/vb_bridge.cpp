// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "pch.h"
#include "vb_bridge.h"
#include "fur_shell.h"
#include "cape_export.h"
#include "cape_repair.h"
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
        if (wholeVerts > 0 && byteSize % wholeVerts == 0 && byteSize / wholeVerts >= nonPos + 8u) {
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
std::vector<GraveItem> g_graveyard;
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

ID3D11Device* GetD3DDevice() {
    auto* r = RE::BSGraphics::Renderer::GetSingleton();
    return r ? reinterpret_cast<ID3D11Device*>(r->GetRuntimeData().forwarder) : nullptr;
}

struct FakePartition;

std::unordered_map<const RE::NiSkinPartition*, FakePartition*>& FakeRegistry() {
    static auto* m = new std::unordered_map<const RE::NiSkinPartition*, FakePartition*>();
    return *m;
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
    };
    std::vector<std::unique_ptr<OwnedBuf>> bufs;

    RE::NiPointer<RE::NiSkinPartition> orig;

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

    void Finish(RE::NiSkinPartition* orig) {
        finished = true;
        static_assert(offsetof(RE::NiSkinPartition, numPartitions) == 0x10);
        static_assert(offsetof(RE::NiSkinPartition, partitions) == 0x18);
        std::memcpy(header, static_cast<const void*>(orig), sizeof(header));
        const std::uint32_t refs = kPinnedRefCount;
        std::memcpy(header + 0x08, &refs, sizeof(refs));
        const auto cnt = static_cast<std::uint32_t>(parts.size());
        std::memcpy(header + 0x10, &cnt, sizeof(cnt));
        const auto* first = parts.data();
        std::memcpy(header + 0x18, &first, sizeof(first));
    }

    ~FakePartition() {
        FakeRegistry().erase(AsPartition());
        for (auto& b : bufs) {
            if (!b) continue;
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
    if (!fake->orig) fake->orig = orig;
    if (fake->Referenced()) {
        Orphans().push_back(std::move(fake));
        spdlog::info("cloak detach: its replaced skin partition is still in use elsewhere, kept alive ({} kept)",
                     Orphans().size());
    }
    fake.reset();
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
std::vector<FilmClear> g_filmClears;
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
    RE::NiPointer<RE::NiSkinPartition> origPartition;
    RE::BSGraphics::TriShape* origRendererData = nullptr;
    bool swappedRendererData = false;
    std::unique_ptr<FakePartition> fakePart;
    bool swapped = false;

    std::uint32_t spine2BoneIdx = 0;
    RE::NiPointer<RE::NiAVObject> driveBoneNode;
    dc::M34 s2bSpine2{};
    dc::M34 invS2bSpine2{};
    std::vector<dc::M34> allS2B;

    std::vector<std::uint32_t> mvIndices;
    std::vector<std::uint32_t> patches;
    std::vector<dc::BoneSkin4> mvSkin;
    bool wrapsChest=false;
    std::vector<dc::FurLink> furLinks;
    std::vector<std::uint8_t> mirrored;
    float basisSign(size_t i) const { return i<mirrored.size() && mirrored[i] ? -1.f : 1.f; }
    std::vector<fits::U> furBridges;
    bool pairedIndices=false;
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
    std::vector<RE::NiPointer<RE::NiAVObject>> activeBones;
    std::vector<RE::NiPointer<RE::NiNode>> rigidNodes;

    std::vector<int> rigSimIdx;
    std::vector<RE::NiTransform> rigRestLocal;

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
        if (shape) {
            if (swappedRendererData) {
                if (fakePart) for (auto& b : fakePart->bufs)
                    if (shape->GetGeometryRuntimeData().rendererData == &b->ts)
                        shape->GetGeometryRuntimeData().rendererData = origRendererData;
                swappedRendererData = false;
            }
            if (auto* skin = shape->GetGeometryRuntimeData().skinInstance.get()) {
                if (swapped && origPartition && fakePart && skin->skinPartition.get()==fakePart->AsPartition()) {
                    skin->skinPartition = origPartition;
                    swapped = false;
                }
                if (rigidActive && skin->bones && skin->boneWorldTransforms && skin->skinData) {
                    const std::uint32_t nb = skin->skinData->GetBoneCount();
                    if (origBones.size() == nb) {
                        for (std::uint32_t b = 0; b < nb; ++b) {
                            if (auto* o = origBones[b].get()) {
                                skin->bones[b] = o;
                                skin->boneWorldTransforms[b] = &o->world;
                            }
                        }
                    }
                    rigidActive = false;
                }
            }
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
        for (auto& rn : rigidNodes) {
            if (rn && rn->parent) rn->parent->DetachChild(rn.get());
            if (rn) g_graveyard.push_back({g_lastFrame, std::move(rn)});
        }
        rigidNodes.clear();
        rigSimIdx.clear();
        rigRestLocal.clear();
        origBones.clear();
        activeBones.clear();
        RetireFake(fakePart, origPartition);
        origPartition.reset();
    }

    ~ShapeBridge() { Restore(); }
};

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
void CloakInstance::ClearCrossings() {
    contact.crossings.clear();
    UpdateNeckIndices(*this,false);
    if (liveMasks && !maskedShapes.empty()) UpdateIndices(*this);
}

void CloakInstance::Detach() {
    ClearCrossings();
    maskedShapes.clear();
    maskBody.reset();
    dcp::cape::Forget(this);
    for (auto& sb : shapes) {
        if (sb) sb->Restore();
    }
    shapes.clear();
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
        if (repair && pr==&part.parts[0] && n<=repair->indices.size() &&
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
    static const std::vector<fits::U> visible;
    const auto& keys=enabled ? inst.contact.neckHits : visible;
    for (auto& b:inst.shapes[0]->fakePart->bufs) {
        if (!b->capeQueue || !b->live.update(b->indices,keys)) continue;
        const auto& draw=b->live.draw;
        b->capeQueue->publish(reinterpret_cast<const std::uint8_t*>(draw.data()),draw.size()*sizeof(draw[0]));
        if (render::OnRenderThread()) dc::vbq::Drain(*b->capeQueue,render::UploadFullBuffer);
    }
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
       FakeRegistry().contains(part)) return;
    const unsigned nv=part->vertexCount ? part->vertexCount : shape->GetTrishapeRuntimeData().vertexCount;
    auto* dev=GetD3DDevice();
    if(!dev || !nv || nv>65535) return;
    const bool live=inst.liveMasks;
    const auto key=reinterpret_cast<std::uintptr_t>(shape);
    if(live) {
        if(!inst.contact.crossings.contains(key) || inst.rejectedMasks.contains(key)) return;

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
            ids.resize(n);
            const bool raw=rd->rawIndexData && SafeCopy(ids.data(),rd->rawIndexData,desc.ByteWidth);
            if(live) {
                if(!pr.triList) return;

                const bool local=fits::partitionLocal(pr.vertexMap,pr.vertices,pr.triList,n);
                std::vector<std::uint16_t> mapped(n);
                for(size_t j=0;j<n;++j)
                    mapped[j]=local ? pr.vertexMap[pr.triList[j]] : pr.triList[j];
                if(raw && fits::topology(mapped)!=fits::topology(ids)) {
                    if(!std::equal(ids.begin(),ids.end(),pr.triList)) return;
                }
                if(!raw) ids.swap(mapped);
            } else if(!raw) {
                std::vector<std::uint32_t> mapped;
                EmitPartitionTriangles(pr,nv,mapped);
                if(mapped.size()!=n) return;
                for(size_t j=0;j<n;++j) ids[j]=std::uint16_t(mapped[j]);
            }
            if(*std::max_element(ids.begin(),ids.end())>=nv) return;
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
        fp.orig=sb->origPartition;
        fp.Finish(part);
        FakeRegistry()[fp.AsPartition()]=&fp;
        skin->skinPartition=RE::NiPointer<RE::NiSkinPartition>(fp.AsPartition());
        sb->swapped=true;
        for(auto& buf:fp.bufs) if(geo.rendererData==buf->origRD) {
            sb->origRendererData=buf->origRD;
            geo.rendererData=&buf->ts;
            sb->swappedRendererData=true;
            break;
        }
        if(live) {
            inst.rejectedMasks.erase(key);
            spdlog::info("Animated armour mask on '{}' for {:08X}",shape->name.c_str(),inst.actorId);
        }
        inst.maskedShapes.push_back(std::move(sb));
        return;
    }
}

void SyncMasks(CloakInstance& inst,const Config& cfg) {
    if (!inst.maskBody) return;
    const bool live=cfg.sim.hideClippingArmor && cfg.bodyShell && !inst.painted;
    if (live!=inst.liveMasks) {
        if (!live) inst.ClearCrossings();
        inst.maskedShapes.clear();
        inst.rejectedMasks.clear();
        inst.liveMasks=live;
        if (!live && inst.painted && !inst.faceMasks.empty()) MaskBody(inst,inst.maskBody.get(),0);
    }
    if (!live) return;
    for (const auto& hit:inst.contact.crossings) {
        if (!inst.rejectedMasks.contains(hit.first) && std::none_of(inst.maskedShapes.begin(),inst.maskedShapes.end(),[&](const auto& s){
            return reinterpret_cast<std::uintptr_t>(s->shape.get())==hit.first;
        })) {
            MaskBody(inst,inst.maskBody.get(),0);
            break;
        }
    }
    UpdateIndices(inst);
}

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

void LoadSculpt(RE::Actor* actor,CloakInstance& inst,std::vector<dc::ShapeMeshInput>& inputs,bool singleWeight) {
    auto& primary=inputs.front();
    const auto& biped=actor->GetBiped(false);
    auto* base=actor->GetActorBase();
    if(!biped || !base) return;
    const auto& body=biped->objects[int(RE::BIPED_OBJECT::kBody)];
    inst.maskBody=body.partClone;
    const bool female=base->GetSex()==RE::SEX::kFemale;
    if(!body.partClone || inst.shapes.front()->driveBoneNode.get()!=inst.spine2Node.get()) return;
    const char* models[]={body.addon ? body.addon->bipedModels[female?1:0].GetModel() : nullptr,
                          body.part ? body.part->GetModel() : nullptr};
    const auto top=fits::topology(primary.indices);
    const float weight=std::clamp(base->weight*.01f,0.f,1.f);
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
    for(auto* model:models) {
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
                MatchArmor(body.partClone.get(),0,weight,fit.armorChecks,blend,refusal);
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
                             key,inst.label,actor->GetFormID(),fit.flags,fit.meshWeight,inst.refitSculpt,inst.faceMasks.size(),fit.targetWeight);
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
                     furKey,inst.label,actor->GetFormID());
    }
}

void NeuterFSMPBones(ShapeBridge& sb, RE::NiNode* driveParentNode) {
    if (!sb.shape || !driveParentNode) return;
    auto* skin = sb.shape->GetGeometryRuntimeData().skinInstance.get();
    if (!skin || !skin->skinData || !skin->bones || !skin->boneWorldTransforms) return;
    const std::uint32_t nb = skin->skinData->GetBoneCount();
    if (nb == 0 || sb.spine2BoneIdx >= nb) return;

    sb.origBones.resize(nb);
    sb.activeBones.resize(nb);
    for (std::uint32_t b = 0; b < nb; ++b) {
        sb.origBones[b].reset(skin->bones[b]);
        sb.activeBones[b].reset(skin->bones[b]);
    }

    const RE::NiTransform driveS2B = skin->skinData->GetBoneDataSkinToBone(sb.spine2BoneIdx);
    RE::NiUpdateData ud{};
    for (std::uint32_t b = 0; b < nb; ++b) {
        auto* bn = skin->bones[b];
        const char* nm = bn ? bn->name.c_str() : nullptr;
        if (!bn || b == sb.spine2BoneIdx) continue;
        if (IsSkeletonBoneName(nm)) continue;

        auto* n = RE::NiNode::Create(0);
        if (!n) continue;
        n->name = RE::BSFixedString((std::string("DC rigid ") + (nm ? nm : "")).c_str());
        n->local = driveS2B * skin->skinData->GetBoneDataSkinToBone(b).Invert();
        driveParentNode->AttachChild(n, true);
        n->Update(ud);
        sb.rigidNodes.emplace_back(n);
        skin->bones[b] = n;
        skin->boneWorldTransforms[b] = &n->world;
        sb.activeBones[b].reset(n);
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

bool TryAttachRig(CloakInstance& inst, const detect::CloakGroup& group, RE::NiNode* spine2Node) {
    static const RE::BSFixedString kSpine2("NPC Spine2 [Spn2]");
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
        for (int hop = 0; up && hop < 3 && par[i] < 0; ++hop, up = up->parent) {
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
        const std::uint32_t nb = sdata->GetBoneCount();
        const std::uint32_t si = spineIdx(skin, nb);
        const RE::NiTransform s2bSp = si < nb ? sdata->GetBoneDataSkinToBone(si) : sharedS2B;

        auto sb = std::make_unique<ShapeBridge>();
        sb->shape.reset(shape);
        sb->spine2BoneIdx = si;
        sb->origBones.resize(nb);
        sb->activeBones.resize(nb);
        for (std::uint32_t b = 0; b < nb; ++b) {
            sb->origBones[b].reset(skin->bones[b]);
            sb->activeBones[b].reset(skin->bones[b]);
        }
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
            spine2Node->AttachChild(n, true);
            n->Update(ud);
            sb->rigSimIdx.push_back(it->second);
            sb->rigRestLocal.push_back(n->local);
            sb->rigidNodes.emplace_back(n);
            skin->bones[b] = n;
            skin->boneWorldTransforms[b] = &n->world;
            sb->activeBones[b].reset(n);
        }
        sb->rigidActive = !sb->rigidNodes.empty();
        if (sb->rigidActive) inst.shapes.push_back(std::move(sb));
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

static_assert(sizeof(dc::V3) == 12 && sizeof(dc::BoneSkin4) == 24, "no padding may enter the mesh hash");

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
        h = HashVec(h, s.indices);
        if (!s.hideVertex.empty()) h = HashVec(h, s.hideVertex);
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

}

std::unique_ptr<CloakInstance> Attach(RE::Actor* actor, const detect::CloakGroup& group, const Config& cfg,
                                      AttachStatus& status) {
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

    auto* spine2Obj = root->GetObjectByName(RE::BSFixedString("NPC Spine2 [Spn2]"));
    auto* spine2Node = spine2Obj ? spine2Obj->AsNode() : nullptr;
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
    inst->bipedSlot = group.bipedSlot;
    inst->builtIn = group.builtIn;
    inst->frozen = group.layered;
    inst->fur = detect::IsFurCloak(group, cfg);
    if (inst->fur) {
        spdlog::info("'{}': fur cloak, hangs heavier than a cape (fFurWeight {:.2f})", group.label, cfg.sim.furWeight);
    }
    if (inst->frozen) {
        spdlog::info("'{}': worn under another cloak, kept at its drape as part of the armour (the cloak lies over it)",
                     group.label);
    }
    inst->origHadSMP = group.hasSMP;
    inst->spine2Node.reset(spine2Node);

    {
        bool gotBindAlign = false;
        if (auto* prim = group.shapes[0].get()) {
            auto* skin0 = prim->GetGeometryRuntimeData().skinInstance.get();
            auto* sdata0 = skin0 ? skin0->skinData.get() : nullptr;
            if (skin0 && sdata0 && skin0->bones) {
                const std::uint32_t nb0 = sdata0->GetBoneCount();
                for (std::uint32_t b = 0; b < nb0; ++b) {
                    if (skin0->bones[b] && skin0->bones[b]->name == "NPC Spine2 [Spn2]") {
                        dc::M34 invS2B{};
                        if (dc::invertAffine(ToM34(sdata0->GetBoneDataSkinToBone(b)), invS2B)) {
                            dc::V3 c0 = dc::unitOr({invS2B.m[0][0], invS2B.m[1][0], invS2B.m[2][0]}, {1, 0, 0});
                            dc::V3 c1 = {invS2B.m[0][1], invS2B.m[1][1], invS2B.m[2][1]};
                            c1 -= c0 * dc::dot(c1, c0);
                            c1 = dc::unitOr(c1, {0, 1, 0});
                            dc::V3 c2 = dc::unitOr(dc::cross(c0, c1), {0, 0, 1});
                            inst->refAlign = dc::M34{};
                            inst->refAlign.m[0][0] = c0.x; inst->refAlign.m[1][0] = c0.y; inst->refAlign.m[2][0] = c0.z;
                            inst->refAlign.m[0][1] = c1.x; inst->refAlign.m[1][1] = c1.y; inst->refAlign.m[2][1] = c1.z;
                            inst->refAlign.m[0][2] = c2.x; inst->refAlign.m[1][2] = c2.y; inst->refAlign.m[2][2] = c2.z;
                            gotBindAlign = true;
                        }
                        break;
                    }
                }
            }
        }
        if (!gotBindAlign) {
            dc::M34 rootM = ToM34(root->world);
            dc::M34 spM = ToM34(spine2Node->world);
            dc::M34 invRoot{};
            if (dc::invertAffine(rootM, invRoot)) {
                dc::M34 rel = invRoot.mul(spM);
                dc::V3 c0 = dc::unitOr({rel.m[0][0], rel.m[1][0], rel.m[2][0]}, {1, 0, 0});
                dc::V3 c1 = {rel.m[0][1], rel.m[1][1], rel.m[2][1]};
                c1 -= c0 * dc::dot(c1, c0);
                c1 = dc::unitOr(c1, {0, 1, 0});
                dc::V3 c2 = dc::unitOr(dc::cross(c0, c1), {0, 0, 1});
                inst->refAlign = dc::M34{};
                inst->refAlign.m[0][0] = c0.x; inst->refAlign.m[1][0] = c0.y; inst->refAlign.m[2][0] = c0.z;
                inst->refAlign.m[0][1] = c1.x; inst->refAlign.m[1][1] = c1.y; inst->refAlign.m[2][1] = c1.z;
                inst->refAlign.m[0][2] = c2.x; inst->refAlign.m[1][2] = c2.y; inst->refAlign.m[2][2] = c2.z;
            }
        }
        if (!dc::invertAffine(inst->refAlign, inst->invRefAlign)) {
            inst->refAlign = dc::M34{};
            inst->invRefAlign = dc::M34{};
        }
    }

    constexpr bool kUseBoneRig = false;
    if (kUseBoneRig && TryAttachRig(*inst, group, spine2Node)) {
        inst->ready = true;
        ClearSkip(group.key);
        spdlog::info("attached to '{}' (slot {}) on {:08X} by its cloth bones ({} shape(s)): {} bones, {} moving, {} hang from the body",
                     inst->label, inst->bipedSlot, actor->GetFormID(), inst->shapes.size(), inst->rig.boneCount(),
                     inst->rig.freeCount(), inst->rig.chainCount());
        return inst;
    }

    std::vector<dc::ShapeMeshInput> meshInputs;
    meshInputs.reserve(group.shapes.size());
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

        if (auto fit = FakeRegistry().find(part); fit != FakeRegistry().end() && fit->second && fit->second->orig) {
            FakePartition* old = fit->second;
            auto& rdRef = shape->GetGeometryRuntimeData().rendererData;
            for (auto& ob : old->bufs) {
                if (ob && rdRef == &ob->ts && ob->origRD) rdRef = ob->origRD;
            }
            skin->skinPartition = old->orig;
            part = skin->skinPartition.get();
            spdlog::info("attach: '{}' carried a replaced skin partition from an earlier take-over; original restored",
                         shape->name.c_str() ? shape->name.c_str() : "");
            if (!part || part->numPartitions == 0) {
                lastShapeErr = "missing skinPartition after restore";
                continue;
            }
        }

        const std::uint32_t nb = sdata->GetBoneCount();

        std::uint32_t spIdx = nb;
        const char* fallbacks[] = {"NPC Spine2 [Spn2]", "NPC Spine1 [Spn1]", "NPC Spine [Spn0]", "NPC Pelvis [Pelv]"};
        for (const char* targetName : fallbacks) {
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
        sb->origPartition = skin->skinPartition;
        sb->origRendererData = shape->GetGeometryRuntimeData().rendererData;
        sb->spine2BoneIdx = spIdx;
        sb->driveBoneNode.reset(skin->bones[spIdx]);
        sb->s2bSpine2 = ToM34(sdata->GetBoneDataSkinToBone(spIdx));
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
            if (!origRD || !origRD->vertexBuffer) continue;

            std::uint16_t bIdx = 0;
            auto it = rdMap.find(origRD);
            if (it != rdMap.end()) {
                bIdx = it->second;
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
                ob->ts.rawVertexData = ob->cpuBytes.data();
                ob->ts.refCount = kPinnedRefCount;

                ob->queue = dc::vbq::Open(ob->vb, ReleaseD3DBuf);

                bIdx = std::uint16_t(sb->fakePart->bufs.size());
                rdMap[origRD] = bIdx;
                sb->fakePart->bufs.push_back(std::move(ob));
            }
            pRec.buffData = &sb->fakePart->bufs[bIdx]->ts;

            auto& obRef = *sb->fakePart->bufs[bIdx];
            std::uint8_t partDrivePal = 0xFFu;
            if (pRec.bones) {
                for (std::uint16_t pb = 0; pb < pRec.numBones; ++pb) {
                    if (pRec.bones[pb] == spIdx) {
                        partDrivePal = std::uint8_t(pb);
                        break;
                    }
                }
                if (partDrivePal == 0xFFu) {
                    for (std::uint16_t pb = 0; pb < pRec.numBones; ++pb) {
                        const std::uint16_t gb = pRec.bones[pb];
                        if (gb < nb && skin->bones[gb] && !IsSkeletonBoneName(skin->bones[gb]->name.c_str())) {
                            partDrivePal = std::uint8_t(pb);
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
        dc::ShapeMeshInput smi;
        smi.name = shape->name.c_str() ? shape->name.c_str() : "";
        if (const auto* sp = shape->GetGeometryRuntimeData().shaderProperty.get())
            smi.twoSided = sp->flags.all(RE::BSShaderProperty::EShaderPropertyFlag::kTwoSided);
        smi.pos.resize(nv);
        smi.skinPos.resize(nv);
        smi.skin.resize(nv);
        smi.anchorWeight.assign(nv, 0.0f);
        sb->slots.resize(nv);

        const bool hasNorm = b0.layout.normOff != kNoOff;
        const bool hasTan = b0.layout.tanOff != kNoOff;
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
            boneIsAnchor[b] = skin->bones[b] && IsAnchorBoneName(skin->bones[b]->name.c_str());
        }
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
                        addWeight4(smi.skin[vi], std::uint16_t(b), w);
                    }
                }
            }
        }

        std::vector<std::uint32_t> palette;
        if (!gotSkinDataVerts && b0.layout.skinOff!=kNoOff && part->numPartitions>1) {
            palette.assign(nv,0);
            for (std::uint32_t pi=0;pi<part->numPartitions;++pi) {
                if (!IsVisiblePartition(dskin,pi)) continue;
                const auto& pt=part->partitions[pi];
                if (pt.vertexMap) {
                    for (std::uint32_t k=0;k<pt.vertices;++k)
                        if (pt.vertexMap[k]<nv) palette[pt.vertexMap[k]]=pi;
                } else {
                    std::vector<std::uint32_t> tri;
                    EmitPartitionTriangles(pt,nv,tri);
                    for (auto v:tri) palette[v]=pi;
                }
            }
        }

        dc::M34 driveToSpine2{};
        if (sb->driveBoneNode && sb->driveBoneNode.get() != spine2Node) {
            dc::M34 invSpW{};
            if (dc::invertAffine(ToM34(spine2Node->world), invSpW)) {
                driveToSpine2 = invSpW.mul(ToM34(sb->driveBoneNode->world));
            }
        }
        const dc::M34 skinToRef = inst->refAlign.mul(driveToSpine2.mul(sb->s2bSpine2));
        for (std::uint32_t v = 0; v < nv; ++v) {
            const std::uint8_t* vp = b0.cpuBytes.data() + std::size_t(v) * b0.layout.stride;
            const dc::V3 pSkin = ReadPos(vp, b0.layout.posFloat);
            smi.skinPos[v] = pSkin;
            smi.pos[v] = skinToRef.point(pSkin);
            if (hasNorm) {
                const std::uint8_t* np = vp + b0.layout.normOff;
                const dc::V3 nSkin{UnpackSNorm8(np[0]), UnpackSNorm8(np[1]), UnpackSNorm8(np[2])};
                smi.normal[v] = dc::unitOr(skinToRef.vec(nSkin), {0, -1, 0});
            }
            if (hasTan) {
                const std::uint8_t* tp = vp + b0.layout.tanOff;
                const dc::V3 tSkin{UnpackSNorm8(tp[0]), UnpackSNorm8(tp[1]), UnpackSNorm8(tp[2])};
                smi.tangent[v] = dc::unitOr(skinToRef.vec(tSkin), {1, 0, 0});
                if (hasNorm && b0.layout.posHasW) {
                    const auto* np=vp+b0.layout.normOff;
                    dc::V3 b{0,UnpackSNorm8(np[3]),UnpackSNorm8(tp[3])};
                    std::memcpy(&b.x,vp+12,4);
                    if (dc::MirroredBasis({UnpackSNorm8(np[0]),UnpackSNorm8(np[1]),UnpackSNorm8(np[2])},tSkin,b)) {
                        if (sb->mirrored.empty()) sb->mirrored.resize(nv);
                        sb->mirrored[v]=1;
                    }
                }
            }

            if (b0.layout.skinOff != kNoOff && !gotSkinDataVerts) {
                const std::uint8_t* sp = vp + b0.layout.skinOff;
                std::uint16_t hw[4];
                std::memcpy(hw, sp, 8);
                const std::uint8_t* bi = sp + 8;
                const auto& p0 = part->partitions[palette.empty() ? 0 : palette[v]];
                float aw = 0.0f;
                for (int k = 0; k < 4; ++k) {
                    const float w = HalfToF32(hw[k]);
                    if (w <= 0.0f || !p0.bones || bi[k] >= p0.numBones) continue;
                    const std::uint16_t gb = p0.bones[bi[k]];
                    if (gb < nb) {
                        if (boneIsAnchor[gb]) aw += w;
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
            sb->slots[v] = {0, v};
        }

        bool complete=true;
        for (std::uint32_t pi = 0; pi < part->numPartitions; ++pi) {
            if (!IsVisiblePartition(dskin, pi)) {complete=false; continue;}
            const auto& draw=part->partitions[pi];
            const auto first=smi.indices.size();
            EmitPartitionTriangles(draw, nv, smi.indices);
            if (draw.strips || smi.indices.size()-first!=3u*draw.triangles) complete=false;
        }
        if (smi.indices.empty()) {
            lastShapeErr = "no visible triangles in skinPartition";
            continue;
        }

        if (meshInputs.empty() && (cfg.sim.hideCapeAtNeck || cfg.closeCapeHoles)) {
            PrepareCapeIndices(*sb,dev,cfg.closeCapeHoles && !group.builtIn && complete ? &smi : nullptr);
            if (cfg.closeCapeHoles && cfg.logVerbose)
                spdlog::info("'{}': added {} cape triangles",smi.name,sb->patches.size()/3);
        }
        sb->mvIndices = smi.indices;
        sb->mvIndices.insert(sb->mvIndices.end(),sb->patches.begin(),sb->patches.end());
        sb->mvSkin = smi.skin;
        sb->fakePart->Finish(part);
        meshInputs.push_back(std::move(smi));
        inst->shapes.push_back(std::move(sb));
    }

    if (waitingReadback) return nullptr;

    if (meshInputs.empty()) return fail(lastShapeErr.empty() ? "no usable shapes" : lastShapeErr);
    inst->readMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - tRead).count();

    if (!group.builtIn) {
        for (std::size_t si=1;si<meshInputs.size();++si) {
            auto& sb=*inst->shapes[si];
            if (sb.driveBoneNode.get()!=inst->spine2Node.get()) continue;
            const auto& buffers=sb.fakePart->bufs;
            std::vector<std::uint32_t> bridges;
            if (inst->fur && inst->bipedSlot==57-30 &&
                inst->shapes.front()->driveBoneNode.get()==inst->spine2Node.get() &&
                buffers.size()==1 && buffers[0]->layout.skinOff!=kNoOff &&
                buffers[0]->vertDrivePal.size()==meshInputs[si].pos.size() &&
                std::none_of(buffers[0]->vertDrivePal.begin(),buffers[0]->vertDrivePal.end(),
                             [](auto b){ return b==0xffu; }) &&
                dc::MatchFurShell(meshInputs.front(),meshInputs[si],sb.furLinks,&bridges)) {
                if (!bridges.empty()) {
                    PrepareCapeIndices(sb,dev,nullptr);
                    for (auto j:bridges) sb.furBridges.push_back(fits::triangle(
                        sb.mvIndices[j],sb.mvIndices[j+1],sb.mvIndices[j+2]));
                    std::sort(sb.furBridges.begin(),sb.furBridges.end());
                }
                auto& hideVertex=meshInputs[si].hideVertex;
                hideVertex.reserve(sb.furLinks.size());
                for (const auto& link:sb.furLinks) hideVertex.push_back(link.primary);
                inst->linkedFur=true;
            }
        }
        LoadSculpt(actor,*inst,meshInputs,cfg.useSingleWeightFits);
        inst->authoredSkin=meshInputs.front().skinPos;
        if (inst->maskBody && inst->manualSkin.empty()) {
            inst->originalSkin=meshInputs.front().skinPos;
            inst->shapes.front()->wrapsChest=dc::wrapsChest(meshInputs.front().pos);
        }
        for (std::size_t si=1;si<meshInputs.size();++si) {
            auto& sb=*inst->shapes[si];
            if (sb.driveBoneNode.get()==inst->spine2Node.get() && sb.furLinks.empty())
                sb.layerBase=meshInputs[si].skinPos;
        }
        if (inst->fur && meshInputs.size()>1) {
            const auto linked=std::count_if(inst->shapes.begin(),inst->shapes.end(),
                                      [](const auto& sb){ return !sb->furLinks.empty(); });
            spdlog::info("'{}': {} of {} fur layers follow the hide directly",inst->label,linked,meshInputs.size()-1);
        }
    }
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

bool RegisterMotionVectors(CloakInstance& inst) {
    if (!inst.mesh) return true;
    bool retry = false;
    for (std::size_t si = 0; si < inst.shapes.size() && si < inst.mesh->shapes.size(); ++si) {
        auto& sb = *inst.shapes[si];
        if (sb.mvKey || sb.mvNever || !sb.shape || !sb.fakePart || sb.fakePart->bufs.empty()) continue;
        sb.mvNever = true;
        if (sb.fakePart->bufs.size() != 1) continue;
        auto& ob = *sb.fakePart->bufs[0];
        auto* skin = sb.shape->GetGeometryRuntimeData().skinInstance.get();
        if (!ob.vb || ob.layout.skinOff == kNoOff || !skin || !skin->skinData || !skin->bones) continue;
        const std::uint32_t nb = skin->skinData->GetBoneCount();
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
            if (g >= nb || !skin->bones[g]) {
                bad = true;
                return 0;
            }
            if (slotOf[g] < 0) {
                slotOf[g] = int(d.bones.size());
                d.bones.emplace_back(skin->bones[g]);
                d.skinToBone.push_back(skin->skinData->GetBoneDataSkinToBone(g));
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
            const std::int32_t pi = vpart[v];
            if (pi >= 0 && parts[pi].bones) {
                const auto& pt = parts[pi];
                const std::uint8_t* sp = ob.cpuBytes.data() + std::size_t(v) * ob.layout.stride + ob.layout.skinOff;
                std::uint16_t hw[4];
                std::memcpy(hw, sp, 8);
                const std::uint8_t* bi = sp + 8;
                for (int k = 0; k < 4; ++k) {
                    const float w = HalfToF32(hw[k]);
                    if (!(w > 0.0f)) continue;
                    if (bi[k] >= pt.numBones) {
                        bad = true;
                        break;
                    }
                    d.boneIdx[std::size_t(v) * 4 + k] = slot(pt.bones[bi[k]]);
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

    for (const auto& sbp : inst.shapes) {
        auto* shape = sbp ? sbp->shape.get() : nullptr;
        auto* skin = shape ? shape->GetGeometryRuntimeData().skinInstance.get() : nullptr;
        if (!skin || skin->skinPartition.get() != sbp->origPartition.get() ||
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
    for (std::size_t si = 0; si < inst.shapes.size(); ++si) {
        auto& sb = *inst.shapes[si];
        const auto& bindings = inst.mesh->shapes[si].verts;
        for (auto& ob : sb.fakePart->bufs) {
            if (ob->layout.skinOff == kNoOff) continue;
            const std::uint32_t cnt = std::min<std::uint32_t>(ob->layout.count, std::uint32_t(bindings.size()));
            for (std::uint32_t v = 0; v < cnt; ++v) {
                if (si<inst.manualSkin.size() && v<inst.manualSkin[si].size()) {
                    auto* vp=ob->cpuBytes.data()+size_t(v)*ob->layout.stride;
                    WritePos(vp,inst.manualSkin[si][v],ob->layout.posFloat);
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
            if (render::OnRenderThread()) {
                render::UploadFullBuffer(ob->vb, ob->cpuBytes.data(), std::uint32_t(ob->cpuBytes.size()));
            } else if (ob->queue) {
                ob->queue->publish(ob->cpuBytes.data(), ob->cpuBytes.size());
            }
        }
        auto* skin = sb.shape->GetGeometryRuntimeData().skinInstance.get();
        sb.fakePart->orig = sb.origPartition;
        FakeRegistry()[sb.fakePart->AsPartition()] = sb.fakePart.get();
        skin->skinPartition = RE::NiPointer<RE::NiSkinPartition>(sb.fakePart->AsPartition());
        sb.swapped = true;
        if (sb.origRendererData && !sb.fakePart->bufs.empty()) {
            for (std::uint32_t pi = 0; pi < sb.origPartition->numPartitions; ++pi) {
                if (sb.origPartition->partitions[pi].buffData == sb.origRendererData) {
                    sb.shape->GetGeometryRuntimeData().rendererData = sb.fakePart->parts[pi].buffData;
                    sb.swappedRendererData = true;
                    break;
                }
            }
        }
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
    if (inst.painted && cfg.sim.hideClippingArmor)
        spdlog::info("Keeping saved armour mask for '{}' with painted protection",inst.label);
    inst.liveMasks=inst.maskBody && cfg.sim.hideClippingArmor && cfg.bodyShell && !inst.painted;
    if (!inst.liveMasks && inst.painted && inst.maskBody && !inst.faceMasks.empty()) {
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
    if (inst.rigMode) return;
    if (inst.shapes.empty() || !inst.shapes[0] || !inst.shapes[0]->shape) return;
    const auto& sb = *inst.shapes[0];
    auto* skin = sb.shape->GetGeometryRuntimeData().skinInstance.get();
    if (!skin || !skin->bones || !skin->skinData) return;
    const std::size_t nb = sb.allS2B.size();
    if (nb != skin->skinData->GetBoneCount()) return;
    outMats.resize(nb);
    for (std::size_t b = 0; b < nb; ++b) {
        if (auto* bn = skin->bones[b]) {
            const dc::M34 m = ToM34(bn->world).mul(sb.allS2B[b]);
            outMats[b] = dc::finiteM(m) ? m : dc::M34{};
        } else {
            outMats[b] = dc::M34{};
        }
    }
}

void CheckRigidBones(CloakInstance& inst) {
    for (auto& sb : inst.shapes) {
        if (!sb || !sb->rigidActive || !sb->shape) continue;
        auto* skin = sb->shape->GetGeometryRuntimeData().skinInstance.get();
        if (!skin || !skin->bones || !skin->boneWorldTransforms || !skin->skinData) continue;
        const std::uint32_t nb = skin->skinData->GetBoneCount();
        if (nb != sb->activeBones.size()) continue;
        for (std::uint32_t b = 0; b < nb; ++b) {
            auto* want = sb->activeBones[b].get();
            if (want && (skin->bones[b] != want || skin->boneWorldTransforms[b] != &want->world)) {
                skin->bones[b] = want;
                skin->boneWorldTransforms[b] = &want->world;
            }
        }
    }
}

void StepCloak(CloakInstance& inst, float dt, const dc::FrameInput& in, const dc::SimParams& pIn,
               dc::CapeLayer* capture, const dc::CapeLayer* inner) {
    if (inst.frozen) return;
    dc::SimParams heavy;
    const dc::SimParams* pp = &pIn;
    if (inst.fur && pIn.furWeight > 0.0f) {
        heavy = dc::HeavierParams(pIn);
        pp = &heavy;
    }
    const dc::SimParams& p = *pp;
    if (inst.rigMode) inst.rig.step(dt, in, p, inst.lastStats);
    else if (inst.sheetMode) inst.sheet.step(dt, in, p, inst.lastStats);
    else inst.sim.step(dt, in, p, inst.lastStats);
    auto& contact = inst.contact;
    const bool masking=p.hideClippingArmor && inst.maskBody && !inst.painted && in.armour && in.hasShell;
    const bool neck=p.hideCapeAtNeck && in.hasShell;
    const bool layers=p.faceContacts && (capture || inner);
    inst.layered=layers && inner;
    if (inst.rigMode || !inst.mesh || (!p.faceContacts && !masking && !neck) || (!in.armour && !in.hipGearCount && !neck && !layers)) {
        contact.clear();
        return;
    }
    const auto start = std::chrono::steady_clock::now();
    if (inst.sheetMode) inst.sheet.writeLocal(contact.pos, contact.normal);
    else inst.sim.writeLocal(in.spine2World, in.cameraDist, p, contact.pos, contact.normal);
    const bool wrapped=!inst.originalSkin.empty() && !inst.shapes.empty() && inst.shapes.front() &&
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
    const bool guard=p.faceContacts && ((in.armour && in.hasShell) || layers) && (inst.sheetMode || wrapped) &&
        !inst.shapes.empty() && inst.shapes[0] && inst.shapes[0]->driveBoneNode.get()==inst.spine2Node.get();
    if ((masking || guard || neck) && !inst.shapes.empty() && inst.shapes[0]) {
        const dc::MaskPose draw{inst.shapes[0]->mvSkin,!inst.manualSkin.empty() && !contact.fitCollar ? &inst.manualSkin[0] :
            wrapped ? &inst.originalSkin : nullptr,guard,neck,masking,
            inst.shapes[0]->patches.empty() ? nullptr : &inst.shapes[0]->patches,wrapped,
            guard ? capture : nullptr,guard ? inner : nullptr,
            inst.authoredSkin.size()==inst.shapes[0]->mvSkin.size() ? &inst.authoredSkin : nullptr};
        contact.solve(*inst.mesh,in,p,dt,inst.lastStats,&draw);
    } else contact.solve(*inst.mesh,in,p,dt,inst.lastStats);
    if (inst.sheetMode) contact.restGear(in,p,inst.lastStats);
    inst.lastStats.stepMs += std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now()-start).count();
}

void UploadFrame(CloakInstance& inst, const dc::M34& refWorld, float cameraDist, const Config& cfg) {
    if (!inst.ready || (!inst.rigMode && !inst.mesh)) return;
    if (inst.rigMode) {
        ApplyRigPose(inst);
        return;
    }
    SyncMasks(inst,cfg);
    UpdateNeckIndices(inst,cfg.sim.hideCapeAtNeck && cfg.bodyShell);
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
        if (!inst.contact.active) inst.sim.writeLocal(refWorld, cameraDist, cfg.sim, pLocal, nLocal);
    }

    const bool direct = render::OnRenderThread();
    thread_local dc::LayerOffsets layers;
    thread_local std::vector<dc::V3> hide,hideN,hideT;
    thread_local std::vector<std::array<dc::FurBasis,4>> basis;
    dc::M34 basisFrame{};
    basis.clear();
    hide.clear();
    const bool carry=inst.shapes.size()>1 && !inst.contact.drawShift.empty() &&
        std::any_of(inst.shapes.begin()+1,inst.shapes.end(),[](const auto& s){return !s->layerBase.empty();}) &&
        layers.build(*inst.mesh,inst.refAlign.mul(inst.shapes.front()->s2bSpine2),inst.contact.drawShift);
    for (std::size_t si = 0; si < inst.shapes.size(); ++si) {
        auto& sb = *inst.shapes[si];
        if (!sb.fakePart || sb.fakePart->bufs.empty()) continue;
        const bool linked=!sb.furLinks.empty() && !hide.empty() &&
                          hide.size()==inst.mesh->shapes[0].verts.size();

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

        if (!sb.furBridges.empty() && sb.pairedIndices!=inst.layered && ob.capeQueue) {
            static const std::vector<fits::U> original;
            if (ob.live.update(ob.indices,inst.layered ? sb.furBridges : original)) {
                const auto& indices=ob.live.draw;
                ob.capeQueue->publish(reinterpret_cast<const std::uint8_t*>(indices.data()),
                                      indices.size()*sizeof(indices[0]));
                if (direct) dc::vbq::Drain(*ob.capeQueue,render::UploadFullBuffer);
            }
            sb.pairedIndices=inst.layered;
        }

        bool cached=linked && writeNT;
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
        for (std::uint32_t v = 0; v < cnt; ++v) {
            if (!linked && bindings[v].freeWeight <= 0.0f) {
                if (shifted || restore || pinnedHere) {
                    const bool sculpt=!dynamic && si<inst.manualSkin.size() && v<inst.manualSkin[si].size();

                    auto bind=sculpt ? inst.manualSkin[si][v] :
                        si && v<sb.layerBase.size() && (secondary || restore) ? sb.layerBase[v] :
                        !si && (!inst.sheetMode || sb.wrapsChest) && v<inst.originalSkin.size() ? inst.originalSkin[v] :
                        refToSkin.point(sPos[v]);
                    if (secondary) bind+=refToSkin.vec(layers.at(*inst.mesh,bindings[v]));
                    else if (shifted) bind+=shift[v];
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
            WritePos(vp, pSkin, lay.posFloat);
            if (writeNT) {
                const bool reverse=linked && dc::dot(bindings[v].restNormal,inst.mesh->shapes[0].verts[k].restNormal)<0;
                if (cached) {
                    const auto& frame=basis[k][(reverse ? 1 : 0)+(sb.basisSign(v)<0 ? 2 : 0)];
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
                    const dc::V3 tSkin = dc::unitOr(refToSkin.vec(linked ? hideT[k] : sTan[v]), {1, 0, 0});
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
        if (direct) {
            if (ob.queue) {
                dc::vbq::Drain(*ob.queue, [](void* tgt, const std::uint8_t* b, std::uint32_t sz) {
                    return render::UploadFullBuffer(tgt, b, sz);
                });
            }
            render::UploadFullBuffer(ob.vb, ob.cpuBytes.data(), std::uint32_t(ob.cpuBytes.size()));
        } else if (ob.queue) {
            ob.queue->publish(ob.cpuBytes.data(), ob.cpuBytes.size());
        }
    }
}

void UpdateWetLook(CloakInstance& inst, float wetness, const Config& cfg) {
    const float w = (cfg.wetness && cfg.wetLook) ? std::clamp(wetness, 0.0f, 1.0f) : 0.0f;

    if (w > 0.0f || inst.filmOn) {
        const float dark = std::clamp(cfg.wetDarken, 0.0f, 0.7f) * w;
        inst.filmOn = dark >= 0.01f;
        for (auto& sb : inst.shapes) {
            if (!sb || !sb->shape) continue;
            sb->UpdateFilm(netimmerse_cast<RE::BSLightingShaderProperty*>(sb->shape->GetGeometryRuntimeData().shaderProperty.get()), dark,
                           cfg.wetDarkenDepthTest);
        }
    }
    if (std::fabs(w - inst.wetLookApplied) < 0.02f) return;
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
                sb->mat->specularColorScale = sb->specScale0 / (1.0f + 0.5f * (cfg.wetGlossBoost - 1.0f) * w);
                continue;
            }

            const float boost = 1.0f + (cfg.wetGlossBoost - 1.0f) * w;
            sb->mat->specularPower = std::clamp(sb->specPower0 * (1.0f + 0.8f * w), 1.0f, 160.0f);
            sb->mat->specularColorScale = sb->specScale0 * boost;
            const float damp = 1.0f - cfg.wetDarken * 0.4f * w;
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
    if ((frame % 120) == 0 && !Orphans().empty()) {
        auto& o = Orphans();
        const std::size_t before = o.size();
        o.erase(std::remove_if(o.begin(), o.end(), [](const auto& f) { return !f || !f->Referenced(); }), o.end());
        if (o.size() != before) spdlog::info("cloak detach: {} kept skin partition(s) released, {} left", before - o.size(), o.size());
    }
    if (g_graveyard.empty()) return;
    g_graveyard.erase(
        std::remove_if(g_graveyard.begin(), g_graveyard.end(),
                       [frame](const GraveItem& g) { return frame >= g.frame + 4; }),
        g_graveyard.end());
}

}
