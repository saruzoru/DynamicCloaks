// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "gear_fit.h"
#include "shell_game.h"
#include "preview_game.h"
#include "face_contact.h"
#include "vb_bridge.h"
#include "cloak_detect.h"
#include "render_hook.h"
#include "vb_handoff.h"

#include <d3d11.h>

#include <cctype>
#include <condition_variable>
#include <deque>
#include <thread>

namespace dcp::shell {
namespace {
using Clock = std::chrono::steady_clock;

constexpr int kBones = dc::TorsoShellInput::kBones;
constexpr const char* kAxis[kBones] = {"NPC Pelvis [Pelv]", "NPC Spine [Spn0]", "NPC Spine1 [Spn1]",
                                       "NPC Spine2 [Spn2]", "NPC Neck [Neck]",  "NPC Head [Head]"};
constexpr int kAlign[kBones] = {3, 2, 1, 0, 4, 5};
constexpr const char* kArmWords[] = {"upperarm", "forearm", "hand", "finger", "thumb"};

constexpr int kLimbParts = 8;
constexpr const char* kLimbBones[12] = {"NPC L Thigh [LThg]",    "NPC R Thigh [RThg]",    "NPC L Calf [LClf]",
                                        "NPC R Calf [RClf]",     "NPC L UpperArm [LUar]", "NPC R UpperArm [RUar]",
                                        "NPC L Forearm [LLar]",  "NPC R Forearm [RLar]",  "NPC L Foot [Lft ]",
                                        "NPC R Foot [Rft ]",     "NPC L Hand [LHnd]",     "NPC R Hand [RHnd]"};
constexpr std::pair<const char*, int> kLimbTwist[] = {
    {"NPC L UpperarmTwist1 [LUt1]", 4}, {"NPC L UpperarmTwist2 [LUt2]", 4}, {"NPC R UpperarmTwist1 [RUt1]", 5},
    {"NPC R UpperarmTwist2 [RUt2]", 5}, {"NPC L ForearmTwist1 [LLt1]", 6},  {"NPC L ForearmTwist2 [LLt2]", 6},
    {"NPC R ForearmTwist1 [RLt1]", 7},  {"NPC R ForearmTwist2 [RLt2]", 7}};

constexpr int kLimbEnd[kLimbParts] = {2, 3, 8, 9, 6, 7, 10, 11};
constexpr int kSpine2 = 3;

constexpr std::size_t kFrameBudget = 256 * 1024;
constexpr std::size_t kHurryBudget = 1024 * 1024;
constexpr std::size_t kMaxGatherBytes = 48u << 20;
constexpr std::size_t kMaxShapes = 64;
constexpr std::uint32_t kNoSkin = 0xFFFFFFFFu;
constexpr auto kWatchEvery = std::chrono::milliseconds(600);
constexpr auto kWatchSoon = std::chrono::milliseconds(150);
constexpr auto kDebounce = std::chrono::milliseconds(300);
constexpr auto kHurryDebounce = std::chrono::milliseconds(80);
constexpr auto kScanEvery = std::chrono::seconds(2);
constexpr float kGearReach = 48.0f;
constexpr std::size_t kMaxExtraGear = 16;

constexpr RE::BIPED_OBJECT kWeaponGearSlots[] = {
    RE::BIPED_OBJECT::kShield,        RE::BIPED_OBJECT::kTwoHandMelee,  RE::BIPED_OBJECT::kBow,
    RE::BIPED_OBJECT::kStaff,         RE::BIPED_OBJECT::kCrossbow,      RE::BIPED_OBJECT::kQuiver,
    RE::BIPED_OBJECT::kOneHandSword,  RE::BIPED_OBJECT::kOneHandDagger, RE::BIPED_OBJECT::kOneHandAxe,
    RE::BIPED_OBJECT::kOneHandMace};
constexpr std::size_t kWeaponGearCount = sizeof(kWeaponGearSlots) / sizeof(kWeaponGearSlots[0]);

bool IsWeaponSlot(int slot) {
    return slot == int(RE::BIPED_OBJECT::kShield) || slot >= int(RE::BIPED_OBJECT::kEditorTotal);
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
    } else if (exp == 31) bits = sign | 0x7F800000u | (mant << 13);
    else bits = sign | ((exp + 112u) << 23) | (mant << 13);
    float f;
    std::memcpy(&f, &bits, 4);
    return f;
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

std::uint64_t Mix(std::uint64_t h, std::uint64_t v) {
    h ^= v;
    h *= 1099511628211ull;
    return h;
}

std::uint32_t NonPosBytes(const RE::BSGraphics::VertexDesc& vd) {
    using V = RE::BSGraphics::Vertex;
    std::uint32_t n = 0;
    if (vd.HasFlag(V::VF_UV)) n += 4u;
    if (vd.HasFlag(V::VF_UV_2)) n += 4u;
    if (vd.HasFlag(V::VF_NORMAL)) {
        n += 4u;
        if (vd.HasFlag(V::VF_TANGENT)) n += 4u;
    } else if (vd.HasFlag(V::VF_TANGENT)) n += 4u;
    if (vd.HasFlag(V::VF_COLORS)) n += 4u;
    if (vd.HasFlag(V::VF_SKINNED)) n += 12u;
    if (vd.HasFlag(V::VF_EYEDATA)) n += 4u;
    return n;
}

struct Layout {
    std::uint32_t count = 0, stride = 0, skinOff = kNoSkin;
    bool posFloat = true;
};

bool LayoutOf(RE::BSGraphics::VertexDesc vd, const RE::BSGraphics::TriShape* rd,
              std::uint32_t partVerts, std::uint32_t wholeVerts, Layout& out) {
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
    const std::uint32_t nonPos = NonPosBytes(vd);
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
    out.skinOff = kNoSkin;
    if (vd.HasFlag(V::VF_SKINNED)) {
        const std::uint32_t off = vd.GetAttributeOffset(V::VA_SKINNING);
        const std::uint32_t own = descStride ? descStride : vd.GetSize();
        if (own == stride && off >= 8u && off + 12u <= stride) out.skinOff = off;
    }
    return true;
}

inline dc::V3 DecodePos(const std::uint8_t* p, bool posFloat) {
    if (posFloat) {
        float xyz[3];
        std::memcpy(xyz, p, 12);
        return {xyz[0], xyz[1], xyz[2]};
    }
    std::uint16_t h[3];
    std::memcpy(h, p, 6);
    return {HalfToF32(h[0]), HalfToF32(h[1]), HalfToF32(h[2])};
}

RE::NiPointer<RE::NiNode> Demand(const char* model) {
    RE::BSModelDB::DBTraits::ArgsType args{};
    RE::NiPointer<RE::NiNode> root;
    auto r = RE::BSModelDB::Demand(model, root, args);
    if (r != RE::BSResource::ErrorCode::kNone || !root) {
        const std::string withPrefix = std::string("meshes\\") + model;
        r = RE::BSModelDB::Demand(withPrefix.c_str(), root, args);
    }
    return r == RE::BSResource::ErrorCode::kNone ? root : RE::NiPointer<RE::NiNode>();
}

struct Rest {
    bool ok = false;
    dc::M34 bind[kBones];
};

const Rest* SkeletonRest(RE::Actor* actor) {
    static auto* cache = new std::unordered_map<std::string, Rest>();
    auto* race = actor ? actor->GetRace() : nullptr;
    auto* base = actor ? actor->GetActorBase() : nullptr;
    if (!race || !base) return nullptr;
    const int sex = base->GetSex() == RE::SEX::kFemale ? 1 : 0;
    const char* model = race->skeletonModels[sex].GetModel();
    if (!model || !*model) return nullptr;
    const std::string key = Lower(model);
    if (auto it = cache->find(key); it != cache->end()) return &it->second;
    if (cache->size() >= 16) cache->clear();
    Rest& r = (*cache)[key];
    if (auto root = Demand(model)) {
        bool all = true;
        for (int i = 0; i < kBones && all; ++i) {
            auto* node = root->GetObjectByName(RE::BSFixedString(kAxis[i]));
            if (!node) { all = false; break; }
            RE::NiTransform t = node->local;
            int depth = 0;
            for (auto* p = node->parent; p; p = p->parent) {
                if (++depth > 128) { all = false; break; }
                t = p->local * t;
            }
            r.bind[i] = ToM34(t);
            if (!dc::finiteM(r.bind[i])) all = false;
        }
        r.ok = all;
    }
    return &r;
}

struct ShapeCopy {
    std::uintptr_t maskShape=0;
    bool skirt=false,shoulder=false,moving=false;
    std::uint32_t boneBase = 0;
    struct Block {
        Layout lay;
        std::vector<std::uint8_t> bytes;
    };
    struct Part {
        std::uint32_t block = 0;
        std::vector<std::uint16_t> bones;
        std::vector<std::uint16_t> vmap;
        std::vector<std::uint16_t> tris;
        std::vector<std::uint16_t> strips;
    };
    struct BoneRec {
        int torso = -1;
        int leg = -1;
        bool legMain = false;

        bool sim = false, pelt = false, skirt = false;
        std::string name, parentName;
        std::uintptr_t node = 0;
        bool arm = false;
        dc::M34 s2b{};
        std::vector<std::pair<std::uint16_t, float>> weights;
    };
    std::vector<Block> blocks;
    std::vector<Part> parts;
    std::vector<BoneRec> bones;
};

struct FlapLink {
    std::string a, b;
    float r = 0.0f;
    bool tip = false;
    dc::V3 off{};
    float t1 = 1.0f;
};

struct BakeJob {
    unsigned globalPalettes=0;
    std::uint64_t fingerprint = 0, body = 0;
    std::shared_ptr<dc::ArmourSurface> surface = std::make_shared<dc::ArmourSurface>();
    bool hasBind = false;
    bool rest = false;
    dc::M34 bind[kBones]{};
    std::vector<ShapeCopy> shapes;
    std::shared_ptr<const dc::TorsoShell> shell;
    dc::TorsoShellInfo info{};

    float legR[kLimbParts]{};
    dc::V3 armA[4]{}, armB[4]{};
    std::vector<FlapLink> flaps;
    std::string err;
    std::atomic<bool> done{false};
};

bool UsesGlobalSkinIndices(const std::vector<std::uint8_t>& bytes, std::size_t stride,
                           std::size_t skinOff, const std::vector<std::uint16_t>& palette,
                           std::size_t boneCount, const std::vector<std::uint8_t>& owned) {
    if (palette.empty() || palette.size()>=256 || palette.size()>=boneCount ||
        stride<12 || skinOff>stride-12 || owned.size()>bytes.size()/stride) return false;
    bool member[256]{};
    for (auto id:palette) {
        if (id>=boneCount) return false;
        if (id<256) member[id]=true;
    }
    bool globalOnly=false;
    for (std::size_t i=0;i<owned.size();++i) {
        if (!owned[i]) continue;
        const auto* skin=bytes.data()+i*stride+skinOff;
        std::uint16_t packed[4];
        std::memcpy(packed,skin,sizeof packed);
        float sum=0.f;
        for (int k=0;k<4;++k) {
            const float w=HalfToF32(packed[k]);
            if (w==0.f) continue;
            const auto id=skin[8+k];
            if (!(w>0.f && w<=1.01f) || !member[id]) return false;
            globalOnly|=id>=palette.size();
            sum+=w;
        }
        if (sum<.95f || sum>1.05f) return false;
    }
    return globalOnly;
}

void RunBake(BakeJob& job) {
    dc::TorsoShellInput in{};
    bool haveBind = job.hasBind;
    if (haveBind) {
        for (int b = 0; b < kBones; ++b) in.bind[b] = job.bind[b];
    } else {
        bool got[kBones]{};
        for (const auto& sc : job.shapes) {
            for (const auto& br : sc.bones) {
                if (br.torso >= 0 && !got[br.torso]) {
                    if (dc::invertAffine(br.s2b, in.bind[br.torso])) got[br.torso] = true;
                }
            }
        }
        haveBind = true;
        for (int b = 0; b < kBones; ++b) haveBind &= got[b];
    }
    if (!haveBind) {
        job.err = "missing spine bind transforms";
        job.done.store(true, std::memory_order_release);
        return;
    }

    const auto alignOf = [&](const ShapeCopy& sc, dc::M34& align) {
        for (int a : kAlign) {
            bool good = false;
            for (const auto& br : sc.bones) {
                if (br.torso == a) {
                    align = in.bind[a].mul(br.s2b);
                    good = dc::finiteM(align);
                    break;
                }
            }
            if (good) return true;
        }
        return false;
    };

    std::unordered_map<std::uintptr_t, dc::M34> restBone;
    std::vector<dc::V3> restPos;
    if (job.rest) for (const auto& sc : job.shapes) {
        dc::M34 align{}, inv{};
        if (!alignOf(sc, align)) continue;
        for (const auto& br : sc.bones)
            if (br.node && dc::invertAffine(br.s2b, inv)) restBone.try_emplace(br.node, align.mul(inv));
    }

    std::vector<dc::V3> shoulderBind;
    for (const auto& sc : job.shapes) {
        dc::M34 align{};
        const bool hasAlign = alignOf(sc, align);
        dc::M34 atRest = align;
        bool hasRest = hasAlign;
        if (job.rest && !hasAlign) for (const auto& br : sc.bones) {
            const auto known = restBone.find(br.node);
            if (known == restBone.end()) continue;
            atRest = known->second.mul(br.s2b);
            if ((hasRest = dc::finiteM(atRest))) break;
        }

        if (!hasAlign && !sc.skirt && !sc.shoulder && !sc.moving &&
            std::none_of(sc.bones.begin(),sc.bones.end(),[](const auto& br) {
                return (br.leg>=0 && br.leg<=3) || br.leg==8 || br.leg==9;
            })) continue;

        dc::V3 legAt[12]{};
        bool legKnown[12]{};
        for (const auto& br : sc.bones) {
            dc::M34 inv{};
            if (br.leg >= 0 && br.legMain && !legKnown[br.leg] && dc::invertAffine(br.s2b, inv)) {
                legAt[br.leg] = align.point(inv.trans());
                legKnown[br.leg] = dc::finite(legAt[br.leg]);
            }
        }
        std::vector<dc::V3> legPts[kLimbParts];

        std::vector<dc::V3> simAt(sc.bones.size());
        std::vector<std::uint8_t> simKnown(sc.bones.size(), 0);
        std::vector<std::vector<dc::V3>> simPts(sc.bones.size());
        for (std::size_t bI = 0; bI < sc.bones.size(); ++bI) {
            dc::M34 inv{};
            if (sc.bones[bI].sim && dc::invertAffine(sc.bones[bI].s2b, inv)) {
                simAt[bI] = align.point(inv.trans());
                simKnown[bI] = dc::finite(simAt[bI]);
            }
        }

        for (const auto& pt : sc.parts) {
            if (pt.block >= sc.blocks.size()) continue;
            const auto& blk = sc.blocks[pt.block];
            const std::uint32_t nv = blk.lay.count;
            if (nv == 0 || blk.bytes.size() < std::size_t(nv) * blk.lay.stride) continue;

            std::vector<dc::V3> pos(nv);
            std::vector<dc::BoneSkin4> surfaceSkin(nv);
            std::vector<float> clothWeight(nv);
            std::vector<unsigned char> moving(nv);
            std::vector<std::uint32_t> remap(nv,UINT32_MAX);
            std::vector<float> armW(nv, 0.0f);

            std::vector<std::uint8_t> ownVert(nv,0);
            const bool local=dcp::fits::partitionLocal(pt.vmap.data(),pt.vmap.size(),pt.tris.data(),pt.tris.size());
            auto mapV=[&](std::uint16_t idx) -> std::uint32_t {
                return local ? std::uint32_t(pt.vmap[idx]) : std::uint32_t(idx);
            };
            for (auto index:pt.tris) {
                const auto v=mapV(index);
                if (v<nv) ownVert[v]=1;
            }
            const bool globalIds=UsesGlobalSkinIndices(blk.bytes,blk.lay.stride,blk.lay.skinOff,
                                                        pt.bones,sc.bones.size(),ownVert);
            if (globalIds) ++job.globalPalettes;
            for (std::uint32_t v = 0; v < nv; ++v) {
                const std::uint8_t* vp = blk.bytes.data() + std::size_t(v) * blk.lay.stride;
                pos[v] = align.point(DecodePos(vp, blk.lay.posFloat));
                if (blk.lay.skinOff != kNoSkin && !pt.bones.empty()) {
                    const std::uint8_t* sp = vp + blk.lay.skinOff;
                    std::uint16_t hw[4];
                    std::memcpy(hw, sp, 8);
                    const std::uint8_t* bi = sp + 8;
                    float aw = 0.0f;
                    float lw[kLimbParts]{};
                    float domW = 0.0f;
                    std::uint16_t domB = 0xFFFF;
                    for (int k = 0; k < 4; ++k) {
                        const float w = HalfToF32(hw[k]);
                        if (!(w>0.f && w<=1.01f) || (!globalIds && bi[k]>=pt.bones.size())) continue;
                        const std::uint16_t gb = globalIds ? bi[k] : pt.bones[bi[k]];
                        if (gb>=sc.bones.size()) continue;
                        if (gb < sc.bones.size() && sc.boneBase+gb<65535 && std::isfinite(w) && w<=1.01f) {
                            surfaceSkin[v].bone[k]=std::uint16_t(sc.boneBase+gb);
                            surfaceSkin[v].w[k]=w;
                            if (sc.bones[gb].sim) clothWeight[v]+=w;
                            if (sc.bones[gb].pelt) moving[v]|=1;
                            if (sc.bones[gb].skirt) moving[v]|=2;
                        }
                        if (gb < sc.bones.size() && sc.bones[gb].arm) aw += w;
                        if (gb < sc.bones.size() && sc.bones[gb].leg >= 0 && sc.bones[gb].leg < kLimbParts) lw[sc.bones[gb].leg] += w;
                        if (w > domW) { domW = w; domB = gb; }
                    }
                    if (ownVert[v] && domB < sc.bones.size() && sc.bones[domB].sim && simKnown[domB] && domW > 0.4f)
                        simPts[domB].push_back(pos[v]);
                    armW[v] = aw;
                    for (int k = 0; k < kLimbParts; ++k) {
                        if (ownVert[v] && lw[k] > 0.5f && legKnown[k]) legPts[k].push_back(pos[v]);
                    }
                }
            }

            for (const auto& br : sc.bones) {
                if (!br.arm) continue;
                for (const auto& [vi, w] : br.weights) {
                    if (vi < nv) armW[vi] = std::max(armW[vi], w);
                }
            }

            auto emitTri = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
                if (a >= nv || b >= nv || c >= nv || a == b || b == c || c == a) return;

                auto& surface=*job.surface;
                const auto mid=(pos[a]+pos[b]+pos[c])*(1.f/3.f);
                const auto upper=in.bind[3].trans();

                const unsigned motion=moving[a]|moving[b]|moving[c];
                const bool pelt=(motion&1)!=0;
                const bool skirt=(motion&2)!=0 || sc.skirt || (hasAlign && mid.z<upper.z-12.f &&
                    clothWeight[a]+clothWeight[b]+clothWeight[c]>.15f);
                auto& list=pelt ? surface.peltIndices : skirt ? surface.skirtIndices : surface.indices;

                const bool inRange=pelt || skirt || !hasAlign || (std::abs(mid.x-upper.x)<40.f &&
                    mid.z>=in.bind[0].trans().z-86.f && mid.z<in.bind[4].trans().z+22.f);
                if (inRange && list.size()<3*(pelt || skirt ? 65000u : 45000u)) {
                    auto usable=[&](unsigned v) {
                        const auto& w=surfaceSkin[v].w;
                        return ownVert[v] && dc::finite(pos[v]) && w[0]+w[1]+w[2]+w[3]>.95f;
                    };
                    if (usable(a) && usable(b) && usable(c)) {
                        for(auto v:{a,b,c}) {
                            if (remap[v]==UINT32_MAX) {
                                remap[v]=std::uint32_t(surface.points.size());
                                shoulderBind.push_back(hasAlign ? pos[v]-upper : dc::V3{});
                                if (job.rest) restPos.push_back(hasAlign ? pos[v]-upper : !hasRest ? dc::V3{} :
                                    atRest.point(DecodePos(blk.bytes.data()+std::size_t(v)*blk.lay.stride,blk.lay.posFloat))-upper);
                                surface.points.push_back({DecodePos(blk.bytes.data()+std::size_t(v)*blk.lay.stride,
                                                                    blk.lay.posFloat),surfaceSkin[v],sc.maskShape,v});
                            }
                            list.push_back(remap[v]);
                        }
                    }
                }
                if (!hasAlign) return;
                if (armW[a] > 0.5f && armW[b] > 0.5f && armW[c] > 0.5f) return;
                in.body.push_back({pos[a], pos[b], pos[c]});
            };
            if (!pt.strips.empty()) {
                std::size_t off = 0;
                for (std::uint16_t sl : pt.strips) {
                    for (std::uint16_t i = 0; i + 2 < sl && off + i + 2 < pt.tris.size(); ++i) {
                        std::uint32_t a = mapV(pt.tris[off + i]);
                        std::uint32_t b = mapV(pt.tris[off + i + 1]);
                        std::uint32_t c = mapV(pt.tris[off + i + 2]);
                        if (i & 1) std::swap(b, c);
                        emitTri(a, b, c);
                    }
                    off += sl;
                }
            } else {
                for (std::size_t i = 0; i + 2 < pt.tris.size(); i += 3) {
                    emitTri(mapV(pt.tris[i]), mapV(pt.tris[i + 1]), mapV(pt.tris[i + 2]));
                }
            }
        }
        if (!hasAlign) continue;

        for (int k = 0; k < kLimbParts; ++k) {
            if (legPts[k].empty()) continue;
            const dc::V3 a = legAt[k];
            const int end = kLimbEnd[k];
            const bool isLeg = k < 4;
            if (!legKnown[end] && !isLeg) continue;
            const dc::V3 b = legKnown[end] ? legAt[end] : a + dc::V3{0.0f, 0.0f, k < 2 ? -30.0f : -27.0f};
            const float r = dc::LegArmourRadius(a, b, legPts[k], isLeg);
            if (r > job.legR[k]) {
                job.legR[k] = r;
                if (!isLeg) {
                    job.armA[k - 4] = a;
                    job.armB[k - 4] = b;
                }
            }
        }

        auto simIndex = [&](const std::string& nm) -> int {
            for (std::size_t bI = 0; bI < sc.bones.size(); ++bI)
                if (sc.bones[bI].sim && simKnown[bI] && sc.bones[bI].name == nm) return int(bI);
            return -1;
        };
        dc::M34 alignInv{};
        const bool canOffset = dc::invertAffine(align, alignInv);

        auto addFlap = [&](std::size_t aIdx, const std::string& bn, const dc::V3& a, const dc::V3& b,
                           const std::vector<dc::V3>& pts, const std::vector<dc::V3>* endPts, bool tip) {
            const dc::V3 mid = (a + b) * 0.5f;

            std::vector<dc::V3> all(pts);
            if (endPts && endPts != &pts) all.insert(all.end(), endPts->begin(), endPts->end());
            if (all.size() < 4 || mid.y > 4.0f || !canOffset) return;

            const float hl = std::sqrt(mid.x * mid.x + mid.y * mid.y);
            const dc::V3 out = hl > 1.0f ? dc::V3{mid.x / hl, mid.y / hl, 0.0f} : dc::V3{0.0f, -1.0f, 0.0f};
            const dc::V3 ab = b - a;
            const float ab2 = std::max(dc::dot(ab, ab), 1e-4f);
            std::vector<float> wid, thick;
            wid.reserve(all.size());
            thick.reserve(all.size());
            for (const auto& q : all) {
                const float t = std::clamp(dc::dot(q - a, ab) / ab2, 0.0f, 1.0f);
                const dc::V3 d = q - (a + ab * t);
                wid.push_back(dc::len(d));
                thick.push_back(std::max(0.0f, dc::dot(d, out)));
            }
            auto pct90 = [](std::vector<float>& v) {
                const std::size_t k = (v.size() * 9) / 10;
                std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(k), v.end());
                return v[k];
            };
            const float r = std::clamp(pct90(wid), 1.5f, 8.0f);
            const float th = std::clamp(pct90(thick), 0.5f, r);
            const dc::M34 boneFromBody = sc.bones[aIdx].s2b.mul(alignInv);
            const dc::V3 off = boneFromBody.vec(out * -(r - th));
            if (!dc::finite(off) || !std::isfinite(r)) return;
            float t1 = 1.0f;
            if (endPts) {
                const float abl = std::sqrt(ab2);
                std::vector<float> along;
                along.reserve(all.size());
                for (const auto& q : all) along.push_back(dc::dot(q - a, ab) / abl);
                const float e = std::sqrt(std::max(2.0f * r * th - th * th, 0.0f));
                t1 = std::clamp((pct90(along) - 0.3f * e) / abl, 0.0f, 1.0f);
                if (tip && t1 < 0.1f) return;
            }
            const std::string& an = sc.bones[aIdx].name;
            for (auto& f : job.flaps) {
                if (f.a == an && f.b == bn && f.tip == tip) {
                    if (r > f.r) { f.r = r; f.off = off; }
                    f.t1 = std::max(f.t1, t1);
                    return;
                }
            }
            if (job.flaps.size() < 24) job.flaps.push_back({an, bn, r, tip, off, t1});
        };
        for (std::size_t bI = 0; bI < sc.bones.size(); ++bI) {
            if (!sc.bones[bI].sim || !simKnown[bI]) continue;
            const int par = simIndex(sc.bones[bI].parentName);
            if (par < 0) continue;
            const auto& pb = sc.bones[std::size_t(par)];
            bool hasChild = false;
            for (const auto& o : sc.bones) hasChild |= o.sim && o.parentName == sc.bones[bI].name;
            addFlap(std::size_t(par), sc.bones[bI].name, simAt[std::size_t(par)], simAt[bI], simPts[std::size_t(par)],
                    hasChild ? nullptr : &simPts[bI], false);
            if (!hasChild) {
                const dc::V3 a = simAt[bI], b = a + (a - simAt[std::size_t(par)]);
                addFlap(bI, pb.name, a, b, simPts[bI], &simPts[bI], true);
            }
        }
    }

    job.surface->findShoulderFeatures(shoulderBind);
    if (job.rest) {
        auto faces = std::make_shared<dc::ArmourFaces>();
        const auto& plates = job.surface->shoulder;
        faces->add(restPos, job.surface->indices, 0, plates);
        faces->add(restPos, job.surface->peltIndices, std::uint32_t(job.surface->indices.size() / 3), plates);
        faces->finish();
        job.surface->faces = std::move(faces);
        job.surface->restTurn = in.bind[kSpine2];
        for (auto& row : job.surface->restTurn.m) row[3] = 0.f;

        std::uint64_t sum = 1;
        for (const auto& p : restPos) {
            if (!dc::finite(p) || std::abs(p.x) > (p.z > 6.f ? 26.f : 16.f) || p.z < -30.f || p.z > 40.f || std::abs(p.y) > 60.f) continue;
            const auto step = [](float v) { return std::uint64_t(std::int64_t(std::lround(v * 32.f)) + 4096); };
            sum += Mix(Mix(14695981039346656037ull, step(p.x) << 32 | step(p.y)), step(p.z));
        }
        job.surface->shapeAtRest = sum;
    }

    for (int k = 0; k < 4; ++k) {
        if (job.legR[4 + k] > 0.0f) in.bindLimbs.push_back({job.armA[k], job.armB[k], std::min(12.f,job.legR[4 + k]), dc::kColArm});
    }
    auto shell = std::make_shared<dc::TorsoShell>();
    dc::TorsoShellOptions opt{};
    if (shell->build(in, opt, job.info)) {
        job.shell = std::move(shell);
    } else {
        job.err = job.info.err;
    }
    job.done.store(true, std::memory_order_release);
}

struct BakeThread {
    std::mutex m;
    std::condition_variable cv;
    std::deque<std::shared_ptr<BakeJob>> q;
    bool started = false;
};
BakeThread& Baker() {
    static auto* b = new BakeThread();
    return *b;
}

void SubmitBake(const std::shared_ptr<BakeJob>& job) {
    auto& b = Baker();
    std::lock_guard lk(b.m);
    if (!b.started) {
        b.started = true;
        std::thread([] {
            auto& bk = Baker();
            for (;;) {
                std::shared_ptr<BakeJob> j;
                {
                    std::unique_lock ul(bk.m);
                    bk.cv.wait(ul, [&] { return !bk.q.empty(); });
                    j = std::move(bk.q.front());
                    bk.q.pop_front();
                }
                if (j) RunBake(*j);
            }
        }).detach();
    }
    b.q.push_back(job);
    b.cv.notify_one();
}

struct LocalSlice {
    dc::V3 center{};
    dc::V3 half{};
};

struct GearItem {
    RE::NiPointer<RE::NiAVObject> node;
    std::string name;
    std::uint32_t tag = 0;
    bool isBackpack = false;
    bool isScabbard = false;
    bool tried = false;
    bool waitingReadback = false;
    bool hasBox = false;

    RE::NiPointer<RE::NiAVObject> bone;
    bool onBack = false;
    bool decided = false;
    std::uint8_t flipFrames = 0;
    std::vector<LocalSlice> slices;

    const RE::NiAVObject* mountParent = nullptr;
    const RE::NiAVObject* backMount = nullptr;
    bool hasSavedBase = false;
    RE::NiPoint3 baseLocalTrans{}, writtenLocalTrans{};
    float curOffset = 0.0f;
    bool quiver=false, isBolt=false, longWeapon=false, newMount=true;
    float startOffset=0.f;
    dc::V3 desiredSide{},localSide{};
};

void ReleaseGearD3DBuf(void* p) {
    if (p) static_cast<ID3D11Buffer*>(p)->Release();
}

std::unordered_map<ID3D11Buffer*, std::shared_ptr<dc::vbq::Readback>>& GearReadbackCache() {
    static auto* m = new std::unordered_map<ID3D11Buffer*, std::shared_ptr<dc::vbq::Readback>>();
    return *m;
}

bool HasVisibleGeometry(RE::NiAVObject* obj, int depth = 0) {
    if (!obj || depth > 12 || obj->GetAppCulled() || obj->GetFlags().any(RE::NiAVObject::Flag::kHidden)) return false;
    if (auto* tri = obj->AsTriShape()) {
        const auto& grd = tri->GetGeometryRuntimeData();
        if (!grd.shaderProperty) return false;
        if (tri->GetTrishapeRuntimeData().triangleCount > 0) return true;
        if (grd.skinInstance && grd.skinInstance->skinPartition && grd.skinInstance->skinPartition->numPartitions > 0) {
            return true;
        }
        return false;
    }
    if (auto* n = obj->AsNode()) {
        for (auto& c : n->GetChildren())
            if (HasVisibleGeometry(c.get(), depth + 1)) return true;
    }
    return false;
}

bool IsHeldInHand(RE::NiAVObject* obj) {
    int depth = 0;
    for (auto* p = obj ? obj->parent : nullptr; p; p = p->parent) {
        if (++depth > 128) return true;
        const char* nm = p->name.c_str();
        if (!nm || !*nm) continue;
        if (_stricmp(nm, "WEAPON") == 0 || _stricmp(nm, "SHIELD") == 0 ||
            _strnicmp(nm, "NPC R Hand", 10) == 0 || _strnicmp(nm, "NPC L Hand", 10) == 0 ||
            _strnicmp(nm, "AnimObject", 10) == 0) {
            return true;
        }
    }
    return false;
}

int CarryingBone(RE::NiSkinInstance* skin) {
    if (!skin || !skin->skinData || !skin->bones) return -1;
    const std::uint32_t nb = skin->skinData->GetBoneCount();
    static constexpr const char* kTorso[] = {"NPC Spine2 [Spn2]", "NPC Spine1 [Spn1]", "NPC Spine [Spn0]"};
    for (const char* want : kTorso)
        for (std::uint32_t b = 0; b < nb; ++b)
            if (skin->bones[b] && skin->bones[b]->name.c_str() && _stricmp(skin->bones[b]->name.c_str(), want) == 0) return int(b);
    return -1;
}

void GatherLocalSamples(RE::NiAVObject* obj, const dc::M34& toItem, int depth, std::vector<dc::V3>& pts,
                        bool& anyWaiting, RE::NiPointer<RE::NiAVObject>& bone,
                        RE::NiAVObject* root, bridge::ShapeScan& scan) {
    if (!obj || depth > 12 || pts.size() >= 1024 || obj->GetAppCulled() ||
        obj->GetFlags().any(RE::NiAVObject::Flag::kHidden)) {
        return;
    }
    dc::M34 cur = toItem.mul(ToM34(obj->local));
    if (auto* tri = obj->AsTriShape()) {
        const auto& grd = tri->GetGeometryRuntimeData();
        if (grd.skinInstance && !bridge::CanScanShape(tri, root, &scan)) return;
        if (const int carry = CarryingBone(grd.skinInstance.get()); carry >= 0) {
            auto* b = grd.skinInstance->bones[carry];
            if (!bone) {
                bone.reset(b);
                pts.clear();
            }
            if (bone.get() != b) return;
            cur = ToM34(grd.skinInstance->skinData->GetBoneDataSkinToBone(std::uint32_t(carry)));
        } else if (bone) {
            return;
        }
        if (grd.shaderProperty && !tri->AsDynamicTriShape()) {
            const auto& rd = tri->GetTrishapeRuntimeData();
            const RE::BSGraphics::TriShape* gdata = nullptr;
            std::uint32_t nv = rd.vertexCount;
            if (grd.skinInstance && grd.skinInstance->skinPartition && grd.skinInstance->skinPartition->numPartitions > 0) {
                const auto* part = grd.skinInstance->skinPartition.get();
                gdata = part->partitions[0].buffData;
                if (part->vertexCount > nv) nv = part->vertexCount;
                if (part->partitions[0].vertices > nv) nv = part->partitions[0].vertices;
            } else {
                gdata = grd.rendererData;
            }
            if (gdata && (gdata->rawVertexData || gdata->vertexBuffer)) {
                Layout lay{};
                if (LayoutOf(gdata->vertexDesc, gdata, nv, nv, lay)) {
                    const std::size_t totalBytes = std::size_t(lay.count) * lay.stride;
                    const std::uint8_t* srcBytes = nullptr;
                    std::vector<std::uint8_t> tmpBytes;
                    if (gdata->rawVertexData) {
                        tmpBytes.resize(totalBytes);
                        if (SafeCopy(tmpBytes.data(), gdata->rawVertexData, totalBytes)) {
                            srcBytes = tmpBytes.data();
                        }
                    }
                    if (!srcBytes && gdata->vertexBuffer) {
                        if (!render::FlushInstalled()) {
                            std::string why;
                            if (render::ReadBackBuffer(gdata->vertexBuffer, tmpBytes, why) && tmpBytes.size() >= totalBytes) {
                                srcBytes = tmpBytes.data();
                            }
                        } else {
                            auto* vb = reinterpret_cast<ID3D11Buffer*>(gdata->vertexBuffer);
                            auto& cache = GearReadbackCache();
                            auto it = cache.find(vb);
                            if (it == cache.end()) {
                                if (cache.size() > 128) {
                                    for (auto ei = cache.begin(); ei != cache.end();) {
                                        if (ei->second && ei->second->state.load(std::memory_order_acquire) != 0)
                                            ei = cache.erase(ei);
                                        else
                                            ++ei;
                                    }
                                }
                                vb->AddRef();
                                cache.emplace(vb, dc::vbq::RequestReadback(vb, ReleaseGearD3DBuf));
                                anyWaiting = true;
                            } else {
                                const int st = it->second ? it->second->state.load(std::memory_order_acquire) : 2;
                                if (st == 0) {
                                    anyWaiting = true;
                                } else if (st == 1 && it->second->bytes.size() >= totalBytes) {
                                    srcBytes = it->second->bytes.data();
                                }
                            }
                        }
                    }
                    if (srcBytes) {
                        const std::uint32_t step = std::max<std::uint32_t>(1, lay.count / 192u);
                        for (std::uint32_t v = 0; v < lay.count && pts.size() < 1024; v += step) {
                            const dc::V3 p = cur.point(DecodePos(srcBytes + std::size_t(v) * lay.stride, lay.posFloat));
                            if (dc::finite(p)) pts.push_back(p);
                        }
                    }
                }
            }
        }
        return;
    }
    if (auto* n = obj->AsNode()) {
        for (auto& c : n->GetChildren()) GatherLocalSamples(c.get(), cur, depth + 1, pts, anyWaiting, bone, root, scan);
    }
}

void ComputeGearBox(GearItem& it, RE::NiAVObject* root, bridge::ShapeScan& scan) {
    it.tried = true;
    it.waitingReadback = false;
    auto* node = it.node.get();
    if (!node) return;
    if (it.name.empty() && node->name.c_str() && *node->name.c_str()) {
        it.name = node->name.c_str();
    } else if (it.name.empty() && node->parent && node->parent->name.c_str()) {
        it.name = node->parent->name.c_str();
    }

    std::vector<dc::V3> pts;
    pts.reserve(256);
    bool anyWaiting = false;
    it.bone.reset();
    if (auto* n = node->AsNode()) {
        for (auto& c : n->GetChildren()) GatherLocalSamples(c.get(), dc::M34{}, 0, pts, anyWaiting, it.bone, root, scan);
    } else {
        dc::M34 invLocal{};
        if (dc::invertAffine(ToM34(node->local),invLocal))
            GatherLocalSamples(node, invLocal, 0, pts, anyWaiting, it.bone, root, scan);
    }
    if (anyWaiting) {
        it.waitingReadback = true;
        return;
    }
    it.slices.clear();
    it.hasBox = false;
    if (pts.size() < 4) return;

    dc::V3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f};
    for (const auto& p : pts) {
        lo = dc::vmin(lo, p);
        hi = dc::vmax(hi, p);
    }
    const dc::V3 span = hi - lo;
    if (!dc::finite(span) || span.x > 130.0f || span.y > 130.0f || span.z > 160.0f) return;

    int major = 0;
    float maxSpan = span.x;
    if (span.y > maxSpan) { major = 1; maxSpan = span.y; }
    if (span.z > maxSpan) { major = 2; maxSpan = span.z; }

    int nSlices = 1;
    if (!it.isBackpack) {
        if (maxSpan > 30.0f) nSlices = 3;
        else if (maxSpan > 16.0f) nSlices = 2;
    }

    auto axisVal = [major](const dc::V3& p) { return major == 0 ? p.x : (major == 1 ? p.y : p.z); };
    const float loM = axisVal(lo);
    auto setMajor = [major](dc::V3& p,float v) {
        if (major==0) p.x=v;
        else if (major==1) p.y=v;
        else p.z=v;
    };

    if (nSlices == 1) {
        const dc::V3 h = span * 0.5f;
        it.slices.push_back({(lo + hi) * 0.5f, {std::max(h.x, 0.5f), std::max(h.y, 0.5f), std::max(h.z, 0.5f)}});
    } else {
        const float step = maxSpan / float(nSlices);
        for (int s = 0; s < nSlices; ++s) {
            const float a = loM + step * float(s) - 0.5f;
            const float b = loM + step * float(s + 1) + 0.5f;
            dc::V3 slo{1e30f, 1e30f, 1e30f}, shi{-1e30f, -1e30f, -1e30f};
            int cnt = 0;
            for (const auto& p : pts) {
                const float v = axisVal(p);
                if (v >= a && v <= b) {
                    slo = dc::vmin(slo, p);
                    shi = dc::vmax(shi, p);
                    ++cnt;
                }
            }

            if (cnt<2) { slo=lo; shi=hi; }
            setMajor(slo,std::max(loM,a));
            setMajor(shi,std::min(axisVal(hi),b));
            {
                const dc::V3 sh = (shi - slo) * 0.5f;
                it.slices.push_back({(slo + shi) * 0.5f, {std::max(sh.x, 0.5f), std::max(sh.y, 0.5f), std::max(sh.z, 0.5f)}});
            }
        }
    }
    it.hasBox = !it.slices.empty();
}

bool IsScabbardName(const char* nm) {
    if (!nm || !*nm) return false;
    const std::string low = Lower(nm);
    return low == "scb" || low.find(":scb") != std::string::npos || low.find("_scb") != std::string::npos ||
           low.find(" scb") != std::string::npos || low.find("scabbard") != std::string::npos ||
           low.find("sheath") != std::string::npos;
}

const RE::NiAVObject* BackMount(const RE::NiAVObject* node) {
    const auto* p = node;
    for (int i=0; p && i<4; ++i,p=p->parent) {
        const char* s=p->name.c_str();
        if (!s || !*s) continue;
        if (_strnicmp(s,"WeaponBack",10)==0 || _strnicmp(s,"WeaponBow",9)==0 ||
            _stricmp(s,"QUIVER")==0 || _strnicmp(s,"ShieldBack",10)==0) return p;
        if (p==node) continue;
        const auto low=Lower(s);
        if (low.find("back")!=std::string::npos &&
            (low.find("weapon")!=std::string::npos || low.find("shield")!=std::string::npos)) return p;
    }
    return nullptr;
}

bool DetachedBackScabbard(const GearItem& it) {
    return it.isScabbard && it.backMount && it.node && IsScabbardName(it.node->name.c_str());
}

bool IsBackAttachNodeName(const char* nm) {
    if (!nm || !*nm) return false;
    const std::string low = Lower(nm);
    for (const char* k : {"weaponback", "weaponbow", "quiver", "shieldback", "backpack",
                          "weaponsword", "weapondagger", "weaponaxe", "weaponmace", "weaponhip",
                          "scb", "scabbard", "sheath"}) {
        if (low.find(k) != std::string::npos) return true;
    }
    return false;
}

}

struct ActorShell {
    RE::FormID id = 0;
    std::string label;
    RE::NiPointer<RE::NiAVObject> root;
    RE::NiPointer<RE::NiAVObject> bone[kBones];
    bool bonesFound = false;

    std::uint64_t fpWant = 0, shellFp = 0, failFp = 0;
    const RE::NiAVObject* watchedBody=nullptr;
    std::uint64_t measuredBody=0, wantedShape=0;
    std::uint64_t bodyWant = 0, bodyFp = 0;
    bool rest = false;
    Clock::time_point fpAt{}, nextWatch{}, nextScan{};
    std::shared_ptr<const dc::TorsoShell> shell;
    std::shared_ptr<BakeJob> job;
    float legR[kLimbParts]{};

    std::vector<FlapLink> flaps;
    struct FlapNodes { RE::NiPointer<RE::NiAVObject> a, b; float r = 0.0f; bool tip = false; dc::V3 off{}; float t1 = 1.0f; };
    std::vector<FlapNodes> flapNodes;
    const void* flapRoot = nullptr;
    std::uint32_t flapRetry = 0;

    struct Joint {
        RE::NiPointer<RE::NiAVObject> bone;
        dc::M34 s2b;
        RE::NiPointer<RE::NiSkinInstance> liveSkin;
        unsigned boneSlot=0;
    };
    std::vector<Joint> joints, pending;
    std::shared_ptr<const dc::ArmourSurface> surface;

    struct Gather {
        std::vector<Joint> joints;
        std::uint64_t fp = 0;
        std::shared_ptr<BakeJob> job;
        std::vector<RE::NiPointer<RE::BSTriShape>> list;
        std::vector<RE::BSTriShape*> maskShapes;
        std::size_t idx = 0;
        std::size_t bytes = 0;
    };
    std::unique_ptr<Gather> gather;

    std::vector<GearItem> slotGear;
    std::vector<GearItem> extraGear;
    std::uint32_t nextTag = 1;
    bool riding=false, changingSeat=false;
    Clock::time_point holdGearUntil{};
    std::uint64_t lastGearLogHash = 0;
    std::uint64_t lastHeldMask = 0;
};

void ActorShellDeleter::operator()(ActorShell* a) const {
    if (a) {
        RestoreClearances(*a);
        delete a;
    }
}

namespace {
bool OwnsGearOffset(const GearItem& it) {
    if (!it.hasSavedBase || !it.node) return false;
    const auto& now=it.node->local.translate;
    const auto& last=it.writtenLocalTrans;
    return now.x==last.x && now.y==last.y && now.z==last.z;
}

void RestoreGearItem(GearItem& it) {
    if (OwnsGearOffset(it)) {
        it.node->local.translate = it.baseLocalTrans;
    }
    it.hasSavedBase = false;
    it.curOffset = 0.0f;
    it.desiredSide=it.localSide={};
    it.startOffset=0.f;
}

void ReleaseMount(GearItem& it) {
    RestoreGearItem(it);
    if (it.mountParent) it.tag=0;
    it.newMount=true;
    it.mountParent=it.backMount=nullptr;
    it.onBack=it.decided=false;
    it.flipFrames=0;
}

void NewRoot(ActorShell& a, RE::NiAVObject* root) {
    RestoreClearances(a);
    a.root.reset(root);
    a.bonesFound = root != nullptr;
    for (int i = 0; i < kBones; ++i) {
        a.bone[i].reset(root ? root->GetObjectByName(RE::BSFixedString(kAxis[i])) : nullptr);
        if (!a.bone[i]) a.bonesFound = false;
    }
    a.gather.reset();
    a.job.reset();
    a.shell.reset();
    a.surface.reset();
    a.joints.clear();
    a.pending.clear();
    a.fpWant=a.shellFp=a.failFp=0;
    a.watchedBody=nullptr;
    a.wantedShape=a.measuredBody=0;
    a.flaps.clear();
    std::fill(std::begin(a.legR),std::end(a.legR),0.f);
    a.slotGear.clear();
    a.extraGear.clear();
    a.flapNodes.clear();
    a.flapRoot = nullptr;
    a.nextWatch = {};
    a.nextScan = {};
}

void CollectBodyShapes(RE::NiAVObject*, int, bool, const Config&,
                       std::vector<RE::NiPointer<RE::BSTriShape>>&);
std::uint64_t Fingerprint(RE::Actor* actor, const Config& cfg, std::uint64_t& body, std::uint64_t& geometry) {
    std::uint64_t h = 14695981039346656037ull;
    body = h;
    geometry=0;
    std::uint64_t samples=0;
    const auto& biped = actor->GetBiped(false);
    if (!biped) return h;
    bool outerCloak = false;
    for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
        const auto& bo = biped->objects[s];
        if (detect::IsCloakItem(bo.item, s, cfg)) {
            outerCloak |= bo.partClone && s != int(RE::BIPED_OBJECT::kBody);
            continue;
        }
        if (detect::IsBackpackItem(bo.item, s, cfg)) continue;
        if (IsWeaponSlot(s)) continue;
        auto& sum = s == int(RE::BIPED_OBJECT::kBody) ? body : h;
        sum = Mix(sum, reinterpret_cast<std::uintptr_t>(bo.partClone.get()));
        sum = Mix(sum, reinterpret_cast<std::uintptr_t>(bo.item));
        if (!bo.partClone || s!=int(RE::BIPED_OBJECT::kBody)) continue;
        geometry=Mix(14695981039346656037ull,reinterpret_cast<std::uintptr_t>(bo.item));
        std::vector<RE::NiPointer<RE::BSTriShape>> shapes;
        CollectBodyShapes(bo.partClone.get(),0,true,cfg,shapes);
        for (const auto& shape:shapes) {
            const auto& skin=shape->GetGeometryRuntimeData().skinInstance;
            if (!skin || !skin->skinPartition) continue;
            auto* part=bridge::CollisionPartition(skin->skinPartition.get());
            body=Mix(body,reinterpret_cast<std::uintptr_t>(part));
            if (!part->numPartitions || !part->partitions.data()) continue;
            const auto& first=part->partitions[0];
            const auto* rd=first.buffData;
            if (!rd || !rd->rawVertexData) continue;
            Layout lay{};
            if (!LayoutOf(rd->vertexDesc,rd,first.vertices,part->vertexCount,lay)) continue;
            const auto* bytes=reinterpret_cast<const std::uint8_t*>(rd->rawVertexData);
            body=Mix(body,lay.count);
            geometry=Mix(geometry,lay.count);
            for (unsigned i=0; i<24 && i<lay.count; ++i) {
                std::uint32_t xyz[3]{};
                const auto off=(std::size_t(i)*lay.count/std::min(lay.count,24u))*lay.stride;
                if (SafeCopy(xyz,bytes+off,lay.posFloat ? 12 : 8)) {
                    body=Mix(Mix(body,(std::uint64_t(xyz[0])<<32)|xyz[1]),xyz[2]);
                    geometry=Mix(Mix(geometry,(std::uint64_t(xyz[0])<<32)|xyz[1]),xyz[2]);
                    ++samples;
                }
            }
        }
    }
    geometry=samples>=24 ? Mix(geometry,outerCloak ? 1u : 0u) : 0;
    body = Mix(body, outerCloak ? 1u : 0u);
    return Mix(h, body);
}

void CollectBodyShapes(RE::NiAVObject* obj, int depth, bool skipCapes, const Config& cfg,
                       std::vector<RE::NiPointer<RE::BSTriShape>>& out) {
    if (!obj || depth > 14 || out.size() >= kMaxShapes) return;
    if (obj->GetAppCulled() || obj->GetFlags().any(RE::NiAVObject::Flag::kHidden)) return;
    if (auto* tri = obj->AsTriShape()) {
        if (tri->AsDynamicTriShape()) return;
        const auto& grd = tri->GetGeometryRuntimeData();
        if (!grd.shaderProperty || !grd.skinInstance || !grd.skinInstance->skinPartition || !grd.skinInstance->skinData) return;
        const char* nm = tri->name.c_str();
        const std::string low = Lower(nm);
        if (low.rfind("virtual",0)==0 || low.ends_with("proxy") || low=="clcol" || low=="topcol" || low=="stabilizer" ||
            low.find("collision")!=std::string::npos || low.ends_with(" col")) return;
        if (skipCapes && detect::IsCapeShapeName(nm, cfg)) return;
        if (std::none_of(out.begin(),out.end(),[&](const auto& entry){return entry.get()==tri;}))
            out.emplace_back(tri);
        return;
    }
    if (auto* n = obj->AsNode()) {
        for (auto& c : n->GetChildren()) CollectBodyShapes(c.get(), depth + 1, skipCapes, cfg, out);
    }
}

bool ArmourNotSkin(RE::BSTriShape* t) {
    auto* lp=netimmerse_cast<RE::BSLightingShaderProperty*>(t->GetGeometryRuntimeData().shaderProperty.get());
    if (!lp || !lp->material) return false;
    const auto feature=lp->material->GetFeature();
    using F=RE::BSShaderMaterial::Feature;
    if (feature==F::kFaceGen || feature==F::kFaceGenRGBTint) return false;
    const auto name=Lower(t->name.c_str());
    return !(name=="body" || name.starts_with("femalebody") || name.starts_with("malebody") ||
        name.starts_with("femalehands") || name.starts_with("3ba") || name.starts_with("cbbe") ||
        name.starts_with("himbo") || name.find("underwear")!=std::string::npos);
}

void BeginGather(ActorShell& a, RE::Actor* actor, const Config& cfg) {
    auto g = std::make_unique<ActorShell::Gather>();
    g->fp = a.fpWant;
    g->job = std::make_shared<BakeJob>();
    g->job->fingerprint=g->fp;
    g->job->body=a.bodyWant;
    g->job->rest=a.rest;
    if (const Rest* r = SkeletonRest(actor); r && r->ok) {
        g->job->hasBind = true;
        for (int b = 0; b < kBones; ++b) g->job->bind[b] = r->bind[b];
    }
    const auto& biped = actor->GetBiped(false);
    if (biped) {
        bool outerCloak = false;
        for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
            const auto& bo = biped->objects[s];
            if (s != int(RE::BIPED_OBJECT::kBody) && bo.partClone && detect::IsCloakItem(bo.item, s, cfg)) outerCloak = true;
        }
        for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
            using Slot=RE::BIPED_OBJECT;

            if (IsWeaponSlot(s) || s==int(Slot::kHair) || s==int(Slot::kLongHair) ||
                s==int(Slot::kHead) || s==int(Slot::kCirclet) || s==int(Slot::kEars) ||
                s==int(Slot::kModFaceJewelry) || s==int(Slot::kAmulet)) continue;
            const auto& bo = biped->objects[s];
            if (!bo.partClone) continue;
            if (detect::IsCloakItem(bo.item, s, cfg)) continue;
            if (detect::IsBackpackItem(bo.item, s, cfg)) continue;
            const bool isBodySlot = (s == int(RE::BIPED_OBJECT::kBody));
            CollectBodyShapes(bo.partClone.get(), 0, isBodySlot && !outerCloak, cfg, g->list);
            if (isBodySlot) {
                std::vector<RE::NiPointer<RE::BSTriShape>> body;
                CollectBodyShapes(bo.partClone.get(),0,!outerCloak,cfg,body);
                for (const auto& t:body) if (ArmourNotSkin(t.get())) g->maskShapes.push_back(t.get());
            }
        }
    }
    a.gather = std::move(g);
}

bool GatherSlice(ActorShell& a, std::size_t budget = kFrameBudget) {
    auto& g = *a.gather;
    bridge::ShapeScan scan;
    std::size_t frameBytes = 0;
    while (g.idx < g.list.size() && frameBytes < budget && g.bytes < kMaxGatherBytes) {
        auto* tri = g.list[g.idx++].get();
        if (!tri || (a.root && !bridge::CanScanShape(tri, a.root.get(), &scan))) continue;
        auto* skin = tri->GetGeometryRuntimeData().skinInstance.get();
        auto* part = skin ? bridge::CollisionPartition(skin->skinPartition.get()) : nullptr;
        auto* sdata = skin ? skin->skinData.get() : nullptr;
        if (!skin || !part || !sdata || !skin->bones || !part->partitions.data() || !part->numPartitions) continue;

        ShapeCopy sc;
        if (std::find(g.maskShapes.begin(),g.maskShapes.end(),tri)!=g.maskShapes.end())
            sc.maskShape=reinterpret_cast<std::uintptr_t>(tri);
        const auto name=Lower(tri->name.c_str());
        sc.skirt=name.find("skirt")!=std::string::npos || name.find("tabard")!=std::string::npos ||
                 name.find("kilt")!=std::string::npos || name.find("loincloth")!=std::string::npos;
        const bool mantle=name.find("mantle")!=std::string::npos || name.find("scarf")!=std::string::npos;
        const std::uint32_t nb = sdata->GetBoneCount();
        if (!nb || nb>2048 || !sdata->GetBoneDataAddress(0)) continue;
        sc.bones.resize(nb);
        sc.boneBase=std::uint32_t(g.joints.size());
        for (std::uint32_t b = 0; b < nb; ++b) {
            auto* bn = skin->bones[b];
            const char* nm = bn ? bn->name.c_str() : "";
            const std::string low = Lower(nm);
            for (int k = 0; k < kBones; ++k) {
                if (bn && bn->name == kAxis[k]) { sc.bones[b].torso = k; break; }
            }
            for (int k = 0; k < 12; ++k) {
                if (bn && bn->name == kLimbBones[k]) { sc.bones[b].leg = k; sc.bones[b].legMain = true; break; }
            }
            for (const auto& [tn, part] : kLimbTwist) {
                if (bn && sc.bones[b].leg < 0 && bn->name == tn) { sc.bones[b].leg = part; break; }
            }
            const bool custom=bn && *nm && std::strncmp(nm,"NPC ",4)!=0;
            const bool pelt=(mantle && custom) || low.find("cloak")!=std::string::npos || low.find("mantle")!=std::string::npos ||
                low.find("pelt")!=std::string::npos || low.find("cape")!=std::string::npos ||
                low.find("scarf")!=std::string::npos || low.find("cowl")!=std::string::npos || low=="fur" || low.starts_with("fur ") ||
                low.starts_with("fur_") || low.starts_with("furl ") || low.starts_with("furr ");
            const bool skirt=low.find("skirt")!=std::string::npos || low.find("kilt")!=std::string::npos ||
                low.find("loincloth")!=std::string::npos || low.find("tabard")!=std::string::npos ||
                low.find("tasset")!=std::string::npos || low.find("flap")!=std::string::npos ||
                low.starts_with("skif ") || low.starts_with("skib ");
            if (bn && *nm && (pelt || skirt || custom)) {
                sc.bones[b].sim = true;
                sc.bones[b].pelt=pelt;
                sc.bones[b].skirt=skirt;
                sc.moving|=pelt || skirt;
                sc.bones[b].name = nm;
                sc.bones[b].parentName = bn->parent ? bn->parent->name.c_str() : "";
            }

            if (low.find("clavicle")!=std::string::npos || low.find("upperarm")!=std::string::npos ||
                low.find("pauldron")!=std::string::npos) sc.shoulder=true;
            for (const char* aw : kArmWords) {
                if (low.find(aw) != std::string::npos) { sc.bones[b].arm = true; break; }
            }
            sc.bones[b].s2b = ToM34(sdata->GetBoneDataSkinToBone(b));
            sc.bones[b].node = *nm ? reinterpret_cast<std::uintptr_t>(nm) : 0;

            const auto* bvd = sc.bones[b].arm && sdata->GetBoneDataAddress(0) ? sdata->GetBoneDataBoneVertData(b) : nullptr;
            if (bvd) {
                const std::uint16_t nverts = sdata->GetBoneDataVerts(b);
                sc.bones[b].weights.reserve(nverts);
                for (std::uint16_t k = 0; k < nverts; ++k) {
                    sc.bones[b].weights.emplace_back(bvd[k].vert, bvd[k].weight);
                }
            }
        }

        const std::uint32_t wholeVerts = part->vertexCount ? part->vertexCount
                                                           : tri->GetTrishapeRuntimeData().vertexCount;
        auto* dismember=netimmerse_cast<RE::BSDismemberSkinInstance*>(skin);
        std::unordered_map<const void*, std::uint32_t> blkMap;
        for (std::uint32_t pi = 0; pi < part->numPartitions; ++pi) {
            if (dismember) {
                const auto& rd=dismember->GetRuntimeData();
                if (rd.partitions && pi<std::uint32_t(rd.numPartitions) && !rd.partitions[pi].visible) continue;
            }
            const auto& pr = part->partitions[pi];
            const auto* rd = pr.buffData;
            if (!rd || !rd->rawVertexData) continue;
            Layout lay{};
            if (!LayoutOf(rd->vertexDesc, rd, pr.vertices, wholeVerts, lay)) continue;

            std::uint32_t blkIdx = 0;

            const void* source = rd->vertexBuffer ? static_cast<const void*>(rd->vertexBuffer) : rd->rawVertexData;
            auto it = blkMap.find(source);
            if (it != blkMap.end()) {
                blkIdx = it->second;
            } else {
                const std::size_t nBytes = std::size_t(lay.count) * lay.stride;
                ShapeCopy::Block blk;
                blk.lay = lay;
                blk.bytes.resize(nBytes);
                if (!SafeCopy(blk.bytes.data(), rd->rawVertexData, nBytes)) continue;
                frameBytes += nBytes;
                g.bytes += nBytes;
                blkIdx = std::uint32_t(sc.blocks.size());
                blkMap[source] = blkIdx;
                sc.blocks.push_back(std::move(blk));
            }
            ShapeCopy::Part cp;
            cp.block = blkIdx;
            if (pr.bones && pr.numBones) cp.bones.assign(pr.bones, pr.bones + pr.numBones);
            if (pr.vertexMap && pr.vertices) cp.vmap.assign(pr.vertexMap, pr.vertexMap + pr.vertices);
            if (pr.strips > 0 && pr.stripLengths && pr.triList) {
                cp.strips.assign(pr.stripLengths, pr.stripLengths + pr.strips);
                std::size_t sum = 0;
                for (auto sl : cp.strips) sum += sl;
                cp.tris.assign(pr.triList, pr.triList + sum);
            } else if (pr.triangles > 0 && pr.triList) {
                cp.tris.assign(pr.triList, pr.triList + std::size_t(pr.triangles) * 3);
                dcp::fits::dropFiller(cp.tris);
            }
            if (!cp.tris.empty()) sc.parts.push_back(std::move(cp));
        }
        if (!sc.parts.empty()) {
            if (g.joints.size()+nb<=2048) {
                for (unsigned b=0; b<nb; ++b) {
                    g.joints.push_back({RE::NiPointer<RE::NiAVObject>(skin->bones[b]),sc.bones[b].s2b,
                        RE::NiPointer<RE::NiSkinInstance>(sc.bones[b].sim ? skin : nullptr),b});

                    const char* own=skin->bones[b] ? skin->bones[b]->name.c_str() : nullptr;
                    const bool skirtBone=own && std::strlen(own)==12 && _strnicmp(own,"Skirt",5)==0 &&
                        _strnicmp(own+6,"Bone0",5)==0 && own[11]>'1';
                    g.job->surface->physics.push_back(skirtBone || (own && _strnicmp(own,"hdtSSEPhysics_",14)==0));
                }
            } else sc.boneBase=65536;
            g.job->shapes.push_back(std::move(sc));
        }
    }
    return g.idx >= g.list.size() || g.bytes >= kMaxGatherBytes;
}

void ScanExtraGear(const ActorShell& a, RE::NiAVObject* o, int depth, std::uint32_t& visited,
                   std::vector<std::pair<RE::NiAVObject*, bool>>& found) {
    if (!o || depth > 24 || visited > 4000 || found.size() >= kMaxExtraGear) return;
    ++visited;
    auto* node = o->AsNode();
    if (!node) return;
    auto ownsSheathed = [&](RE::NiAVObject* cand) {
        for (const auto& sg : a.slotGear) {
            if (sg.node.get() == cand && !IsHeldInHand(sg.node.get())) return true;
        }
        return false;
    };
    if (ownsSheathed(node)) return;

    const char* nm = node->name.c_str() ? node->name.c_str() : "";
    if (_strnicmp(nm, "IED ", 4) == 0 && HasVisibleGeometry(node)) {
        found.push_back({node, false});
        return;
    }
    const bool attach = IsBackAttachNodeName(nm);
    for (auto& ch : node->GetChildren()) {
        if (!ch) continue;
        RE::NiAVObject* obj = ch.get();
        if (ownsSheathed(obj)) continue;
        const char* cnm = obj->name.c_str() ? obj->name.c_str() : "";
        const bool scb = IsScabbardName(cnm);
        const bool wantLeaf = (attach && !IsBackAttachNodeName(cnm)) || scb;
        if (wantLeaf && !IsHeldInHand(obj) && HasVisibleGeometry(obj)) {
            bool dup = false;
            for (const auto& f : found)
                if (f.first == obj) { dup = true; break; }
            if (!dup && found.size() < kMaxExtraGear) found.push_back({obj, scb || attach});
            continue;
        }
        if (auto* cn = obj->AsNode()) {
            ScanExtraGear(a, cn, depth + 1, visited, found);
        }
    }
}

void MaintainGear(ActorShell& a, RE::Actor* actor, const Config& cfg, Clock::time_point now) {
    bridge::ShapeScan scan;
    const auto& biped = actor->GetBiped(false);
    if (!biped) return;
    const auto& quiver = biped->objects[RE::BIPED_OBJECT::kQuiver];
    const RE::NiAVObject* boltQuiver = nullptr;
    if (quiver.partClone) {
        auto* ammo = quiver.item ? quiver.item->As<RE::TESAmmo>() : nullptr;
        if (!ammo) ammo = actor->GetCurrentAmmo();
        if (ammo && ammo->IsBolt()) boltQuiver = quiver.partClone.get();
    }

    constexpr std::size_t kMaxActive = std::size_t(RE::BIPED_OBJECT::kEditorTotal) + kWeaponGearCount;
    std::pair<RE::NiAVObject*, bool> activeSlots[kMaxActive];
    std::size_t nActive = 0;
    for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
        const auto& bo = biped->objects[s];
        if (!bo.partClone) continue;
        if (detect::IsCloakItem(bo.item, s, cfg)) continue;
        if (detect::IsBackpackItem(bo.item, s, cfg)) {
            activeSlots[nActive++] = {bo.partClone.get(), true};
        }
    }
    for (std::size_t k = 0; k < kWeaponGearCount; ++k) {
        const auto& bo = biped->objects[kWeaponGearSlots[k]];
        if (!bo.partClone) continue;
        bool duplicate=false;
        for (std::size_t i=0; i<nActive; ++i) duplicate |= activeSlots[i].first==bo.partClone.get();
        if (!duplicate) activeSlots[nActive++] = {bo.partClone.get(), false};
    }

    bool same = nActive == a.slotGear.size();
    for (std::size_t i = 0; same && i < nActive; ++i) {
        const auto [ptr, isBp] = activeSlots[i];
        same = a.slotGear[i].node.get() == ptr && a.slotGear[i].isBackpack == isBp &&
               a.slotGear[i].isBolt == (!isBp && ptr == boltQuiver);
    }
    if (same) {
        for (auto& g : a.slotGear) {
            if (g.waitingReadback) ComputeGearBox(g, a.root.get(), scan);
        }
    } else {
        std::vector<GearItem> nextSlots;
        nextSlots.reserve(nActive);
        for (std::size_t i = 0; i < nActive; ++i) {
            const auto [ptr, isBp] = activeSlots[i];
            const bool isBolt = !isBp && ptr == boltQuiver;
            auto old = std::find_if(a.slotGear.begin(), a.slotGear.end(),
                                    [&](const GearItem& g) { return g.node.get() == ptr && g.isBolt == isBolt; });
            if (old != a.slotGear.end()) {
                if (old->waitingReadback) ComputeGearBox(*old, a.root.get(), scan);
                nextSlots.push_back(std::move(*old));
            } else {
                GearItem gi;
                gi.node.reset(ptr);
                gi.isBackpack = isBp;
                gi.isBolt = isBolt;
                const auto at=[&](RE::BIPED_OBJECT slot){return biped->objects[slot].partClone.get()==ptr;};
                gi.quiver=!isBp && !isBolt && at(RE::BIPED_OBJECT::kQuiver);
                gi.longWeapon=!isBp && (at(RE::BIPED_OBJECT::kTwoHandMelee) || at(RE::BIPED_OBJECT::kBow) ||
                                         at(RE::BIPED_OBJECT::kCrossbow));
                gi.tag = a.nextTag++;
                ComputeGearBox(gi, a.root.get(), scan);
                nextSlots.push_back(std::move(gi));
            }
        }
        for (auto& old : a.slotGear) {
            if (old.node) RestoreGearItem(old);
        }
        a.slotGear = std::move(nextSlots);
    }

    for (auto& eg : a.extraGear) {
        if (eg.waitingReadback) ComputeGearBox(eg, a.root.get(), scan);
    }

    std::uint64_t heldMask = 0;
    for (std::size_t i = 0; i < a.slotGear.size() && i < 64; ++i) {
        const auto& g=a.slotGear[i];
        if (!g.node) continue;
        if (g.mountParent && g.mountParent!=g.node->parent) a.nextScan=Clock::time_point{};
        if (IsHeldInHand(g.node.get())) heldMask |= (std::uint64_t(1) << i);
    }
    if (!same || heldMask != a.lastHeldMask) {
        a.lastHeldMask = heldMask;
        a.nextScan = Clock::time_point{};
    }

    if (now >= a.nextScan) {
        a.nextScan = now + kScanEvery;
        std::vector<std::pair<RE::NiAVObject*, bool>> found;
        std::uint32_t visited = 0;
        ScanExtraGear(a, a.root.get(), 0, visited, found);
        std::vector<GearItem> nextExtra;
        nextExtra.reserve(found.size());
        for (auto [n, isScb] : found) {
            auto old = std::find_if(a.extraGear.begin(), a.extraGear.end(),
                                    [&](const GearItem& g) { return g.node.get() == n; });
            if (old != a.extraGear.end()) {
                old->isScabbard = old->isScabbard || isScb;
                nextExtra.push_back(std::move(*old));
            } else {
                GearItem gi;
                gi.node.reset(n);
                gi.isScabbard = isScb;
                gi.tag = a.nextTag++;
                ComputeGearBox(gi, a.root.get(), scan);
                nextExtra.push_back(std::move(gi));
            }
        }
        for (auto& old : a.extraGear) {
            if (old.node) RestoreGearItem(old);
        }
        a.extraGear = std::move(nextExtra);
    }
}

}

namespace {
bool Measure(ActorShellPtr& ap, RE::Actor* actor, const Config& cfg, const std::string& label, bool rest, bool hurry,
             Clock::time_point now) {
    if (!ap) {
        ap.reset(new ActorShell());
        ap->id = actor->GetFormID();
        ap->label = label;
        ap->fpAt = now;
    }
    ActorShell& a = *ap;
    if (rest && !a.rest) {
        a.rest = true;
        a.nextWatch = {};
    }
    auto* root = actor->Get3D(false);
    if (root != a.root.get()) NewRoot(a, root);
    if (!root || !a.bonesFound) return false;

    const bool completed=a.job && a.job->done.load(std::memory_order_acquire);
    const auto& biped=actor->GetBiped(false);
    const auto* body=biped ? biped->objects[RE::BIPED_OBJECT::kBody].partClone.get() : nullptr;
    if (cfg.bodyShell && (completed || now>=a.nextWatch || a.watchedBody!=body)) {
        a.watchedBody=body;
        const auto fp=Mix(Fingerprint(actor,cfg,a.bodyWant,a.wantedShape),a.rest ? 1u : 0u);
        if (fp!=a.fpWant) {
            a.fpWant=fp;
            a.fpAt=now;
            a.gather.reset();
        }
        a.nextWatch=now+(hurry ? kHurryDebounce : a.fpWant!=a.shellFp && !a.job ? kWatchSoon : kWatchEvery);
    }
    if (completed) {
        auto j = std::move(a.job);
        if (!cfg.bodyShell || j->fingerprint!=a.fpWant) {
            a.pending.clear();
        } else if (j->shell) {
            a.surface=std::move(j->surface);
            a.joints=std::move(a.pending);
            a.shell = std::move(j->shell);
            a.shellFp = j->fingerprint;
            a.bodyFp = j->body;
            a.measuredBody=a.wantedShape;
            a.failFp = 0;
            if (a.id==0x14 && a.surface)
                spdlog::info("player fit: {} armour / {} skirt / {} pelt faces, shoulder tips {} / {}, hood {}, global bone palettes {}",
                    a.surface->indices.size()/3,a.surface->skirtIndices.size()/3,a.surface->peltIndices.size()/3,
                    a.surface->tips[0].size(),a.surface->tips[1].size(),a.surface->hood,j->globalPalettes);
            if (a.id == 0x14 && !std::equal(std::begin(j->legR), std::end(j->legR), std::begin(a.legR))) {
                spdlog::info("player armour round the limbs: thighs {:.1f} / {:.1f}, calves {:.1f} / {:.1f}, upper arms "
                             "{:.1f} / {:.1f}, forearms {:.1f} / {:.1f} units (0 = nothing worn moves with that limb)",
                             j->legR[0], j->legR[1], j->legR[2], j->legR[3], j->legR[4], j->legR[5], j->legR[6], j->legR[7]);
            }
            std::copy(std::begin(j->legR), std::end(j->legR), std::begin(a.legR));
            if (a.id == 0x14 && j->flaps.size() != a.flaps.size()) {
                spdlog::info("player armour: {} swinging part(s) behind or beside the body (its own bones), the cloak keeps "
                             "out of them", j->flaps.size());
            }
            a.flaps = std::move(j->flaps);
            a.flapRoot = nullptr;
            if (cfg.logVerbose) {
                spdlog::info("body shell '{}' ({:08X}): baked {} tris -> {}x{} table ({:.1f} ms)",
                             a.label, a.id, j->info.bodyTris, j->info.rows, j->info.az, j->info.ms);
            }
        } else {
            a.failFp = j->fingerprint;
            a.shell.reset();
            a.shellFp=0;
            a.joints.clear();
            a.surface.reset();
            a.pending.clear();
        }
    }

    if (cfg.bodyShell) {
        const bool changed = a.fpWant != a.shellFp && a.fpWant != a.failFp;
        if (a.gather) {
            if (GatherSlice(a, hurry ? kHurryBudget : kFrameBudget)) {
                auto g = std::move(a.gather);
                if (!g->job->shapes.empty()) {
                    a.pending=std::move(g->joints);
                    a.job = g->job;
                    SubmitBake(a.job);
                } else {
                    a.failFp = g->fp;
                    a.shell.reset();
                    a.shellFp=0;
                    a.joints.clear();
                    a.surface.reset();
                }
            }
        } else if (changed && !a.job && ((a.wantedShape && a.wantedShape==a.measuredBody) ||
                                         now - a.fpAt >= (hurry ? kHurryDebounce : kDebounce))) {
            BeginGather(a, actor, cfg);
        }
    } else {
        a.shell.reset();
        a.surface.reset();
        a.job.reset();
        a.pending.clear();
        a.joints.clear();
        a.shellFp=a.failFp=a.fpWant=0;
        a.nextWatch={};
        a.gather.reset();
        std::fill(std::begin(a.legR), std::end(a.legR), 0.0f);
        a.flaps.clear();
        a.flapNodes.clear();
        a.flapRoot = nullptr;
    }
    return true;
}
}

void Maintain(ActorShellPtr& ap, RE::Actor* actor, bool on, const Config& cfg, const std::string& label, bool rest) {
    if (!on || !actor) {
        if (ap) ap.reset();
        return;
    }
    const auto now = Clock::now();
    if (!Measure(ap, actor, cfg, label, rest, false, now)) return;
    ActorShell& a = *ap;
    if (cfg.sim.outerGearSandwich) {
        const bool riding=actor->IsOnMount();
        const bool changing=actor->GetActorRuntimeData().boolFlags.any(RE::Actor::BOOL_FLAGS::kGettingOnOffMount);
        if (changing || a.riding!=riding) a.holdGearUntil=now+std::chrono::milliseconds(350);
        a.changingSeat=now<a.holdGearUntil;
        a.riding=riding;
        MaintainGear(a, actor, cfg, now);
    } else {
        RestoreClearances(a);
        a.slotGear.clear();
        a.extraGear.clear();
    }
}

void MeasureNow(ActorShellPtr& a, RE::Actor* actor, const Config& cfg, const std::string& label, bool first) {
    if (!actor) return;
    auto measure = cfg;
    measure.bodyShell = true;
    if (first && a) a->nextWatch = {};
    Measure(a, actor, measure, label, true, true, Clock::now());
}

std::shared_ptr<const dc::TorsoShell> Current(const ActorShell& a) { return a.shell; }

std::shared_ptr<const dc::ArmourSurface> RestArmour(const ActorShell* a, bool& soon) {
    soon = false;
    if (!a || !a->root || !a->bonesFound) return nullptr;

    const bool worn = a->fpWant && (a->shellFp == a->fpWant || a->bodyFp == a->bodyWant ||
                                    (a->wantedShape && a->wantedShape == a->measuredBody));
    if (worn && a->surface && a->surface->faces) return a->surface;
    soon = !a->fpWant || a->fpWant != a->failFp;
    return nullptr;
}

void FlapColliders(ActorShell& a, std::vector<dc::Capsule>& out) {
    if (!a.shell || a.flaps.empty() || !a.root) return;

    const bool newRoot = a.flapRoot != a.root.get();
    if (newRoot) a.flapRetry = 0;
    if (newRoot || (a.flapNodes.size() < a.flaps.size() && ++a.flapRetry % 120 == 0 && a.flapRetry <= 1200)) {
        a.flapRoot = a.root.get();
        a.flapNodes.clear();
        for (const auto& f : a.flaps) {
            auto* na = a.root->GetObjectByName(RE::BSFixedString(f.a.c_str()));
            auto* nb = a.root->GetObjectByName(RE::BSFixedString(f.b.c_str()));
            if (na && nb) {
                a.flapNodes.push_back({RE::NiPointer<RE::NiAVObject>(na), RE::NiPointer<RE::NiAVObject>(nb), f.r, f.tip, f.off, f.t1});
            }
        }
    }
    for (const auto& n : a.flapNodes) {
        if (!n.a->parent || !n.b->parent) continue;
        const auto& wa = n.a->world;
        const auto& wb = n.b->world;
        const float s = std::isfinite(wa.scale) && wa.scale > 0.05f ? wa.scale : 1.0f;
        const auto& R = wa.rotate.entry;
        const dc::V3 off{(R[0][0] * n.off.x + R[0][1] * n.off.y + R[0][2] * n.off.z) * s,
                         (R[1][0] * n.off.x + R[1][1] * n.off.y + R[1][2] * n.off.z) * s,
                         (R[2][0] * n.off.x + R[2][1] * n.off.y + R[2][2] * n.off.z) * s};
        const dc::V3 pa{wa.translate.x, wa.translate.y, wa.translate.z};
        const dc::V3 pbn{wb.translate.x, wb.translate.y, wb.translate.z};
        const dc::V3 pb = pa + ((n.tip ? pa - pbn : pbn - pa) * n.t1);
        if (dc::finite(pa) && dc::finite(pb) && dc::finite(off)) out.push_back({pa + off, pb + off, n.r * s, dc::kColLeg});
    }
}

void SnapshotArmour(const ActorShell& a, dc::FrameInput& in) {
    if (!a.surface || (a.surface->indices.empty() && a.surface->skirtIndices.empty() && a.surface->peltIndices.empty()) || a.joints.empty()) return;

    if (a.shellFp!=a.fpWant && a.bodyFp!=a.bodyWant) {
        if (!a.wantedShape || a.wantedShape!=a.measuredBody) return;
        in.reattaching=true;
    }
    in.armour=a.surface;
    in.armourMats.resize(a.joints.size());
    for (std::size_t i=0; i<a.joints.size(); ++i) {
        const auto& joint=a.joints[i];
        auto& m=in.armourMats[i];

        if (const auto* skin=joint.liveSkin.get(); !in.reattaching && skin && skin->skinData &&
            joint.boneSlot<skin->skinData->GetBoneCount() && skin->boneWorldTransforms) {
            const RE::NiTransform* live=nullptr;
            RE::NiTransform t{};
            if (SafeCopy(&live,skin->boneWorldTransforms+joint.boneSlot,sizeof(live)) &&
                live && SafeCopy(&t,live,sizeof(t))) {
                m=ToM34(t).mul(joint.s2b);
                if (dc::finiteM(m)) continue;
            }
        }
        if (joint.bone) m=ToM34(joint.bone->world).mul(joint.s2b);
        if (!joint.bone || !dc::finiteM(m)) m.m[2][3]=1e8f;
    }
}

void LimbArmour(const ActorShell& a, float out[8]) {
    for (int k = 0; k < kLimbParts; ++k) out[k] = a.shell ? a.legR[k] : 0.0f;
}

bool FillPose(ActorShell& a, dc::M34* bones, dc::OuterGearBox* gear, std::uint32_t& gearCount,
              dc::OuterGearBox* hip, std::uint32_t* hipCount) {
    gearCount = 0;
    std::uint32_t nHip = 0;
    if (hipCount) *hipCount = 0;
    if (!a.root || !a.bonesFound) return false;
    for (int i = 0; i < kBones; ++i) {
        auto* b = a.bone[i].get();
        if (!b) return false;
        bones[i] = ToM34(b->world);
        if (!dc::finiteM(bones[i])) return false;
    }

    const dc::V3 spinePos = bones[kSpine2].trans();

    const dc::M34 rootM = ToM34(a.root->world);
    const dc::V3 actorRight = dc::unitOr(rootM.vec({1, 0, 0}), {1, 0, 0});
    const dc::V3 actorFwd = dc::unitOr(rootM.vec({0, 1, 0}), {0, 1, 0});
    const dc::V3 actorUp = dc::unitOr(rootM.vec({0, 0, 1}), {0, 0, 1});

    struct Cand {
        dc::OuterGearBox box;
        float score = 0.0f;
    };
    std::vector<Cand> cands;
    cands.reserve(a.slotGear.size() + a.extraGear.size());

    auto isHipMount = [](const RE::NiAVObject* node) {
        const auto* p = node;
        for (int i = 0; p && i < 4; ++i, p = p->parent) {
            const char* s = p->name.c_str();
            if (!s || !*s) continue;
            const std::string low = Lower(s);
            if (low.find("weaponsword") != std::string::npos || low.find("weapondagger") != std::string::npos ||
                low.find("weaponaxe") != std::string::npos || low.find("weaponmace") != std::string::npos ||
                low.find("weaponhip") != std::string::npos || IsScabbardName(s)) {
                return true;
            }
        }
        return false;
    };
    auto onBackNow = [&](const dc::V3& c, const GearItem& it) {
        const bool wasOn=it.onBack, isBackpack=it.isBackpack;
        const dc::V3 d = c - spinePos;

        if (it.backMount && !it.quiver && !isBackpack) return dc::len2(d)<75.f*75.f;
        if (!it.backMount && (it.isScabbard || isHipMount(it.node.get()))) return false;
        const float reach = wasOn ? kGearReach + 8.0f : kGearReach;
        if (dc::len2(d) > reach * reach) return false;
        if (isBackpack) return true;
        const float fwd = dc::dot(d, actorFwd);
        const float lat = std::fabs(dc::dot(d, actorRight));
        const float up = dc::dot(d, actorUp);

        if (up < -17.0f && lat > 6.5f) return false;
        if (it.backMount && up>-17.f && lat<20.f && fwd<1.5f && fwd>=-9.f) return true;
        if (wasOn) return fwd < -1.0f && up > -40.0f && !(lat > 15.0f && fwd > -6.0f);
        return fwd < -4.0f && up > -34.0f && !(lat > 11.0f && fwd > -9.0f);
    };

    auto settle = [](GearItem& it, bool want) {
        if (!it.decided) {
            it.decided = true;
            it.onBack = want;
            it.flipFrames = 0;
        } else if (want == it.onBack) {
            it.flipFrames = 0;
        } else if (++it.flipFrames >= 20) {
            it.onBack = want;
            it.flipFrames = 0;
        }
        return it.onBack;
    };

    auto atBelt = [&](const dc::V3& c, const GearItem& it) {
        if (it.backMount && !it.quiver && !it.isBolt) return false;
        const dc::V3 d = c - spinePos;
        if (it.isBolt || it.isScabbard || (it.node && isHipMount(it.node.get()))) return dc::len2(d) < 75.0f * 75.0f;
        const float up = dc::dot(d, actorUp);
        return dc::len2(d) < 70.0f * 70.0f && up < 4.0f && up > -68.0f;
    };
    auto addHip = [&](const dc::OuterGearBox& b) {
        if (hip && nHip < dc::kMaxHipGear) hip[nHip++] = b;
    };

    auto addItem = [&](GearItem& it) {
        auto* node = it.node.get();
        if (!node || !node->parent || node->GetAppCulled() || node->GetFlags().any(RE::NiAVObject::Flag::kHidden) ||
            (!it.isBackpack && IsHeldInHand(node))) {
            ReleaseMount(it);
            return;
        }
        const auto* mount=BackMount(node);
        if (it.mountParent!=node->parent || it.backMount!=mount) {
            ReleaseMount(it);
            if (!it.tag) it.tag=a.nextTag++;
            it.mountParent=node->parent;
            it.backMount=mount;
        } else if (it.hasSavedBase && !OwnsGearOffset(it)) {
            RestoreGearItem(it);
        }

        if (it.hasBox && !it.slices.empty()) {
            const auto& w = it.bone ? it.bone->world : node->world;
            const float s = std::isfinite(w.scale) && w.scale > 1e-3f ? w.scale : 1.0f;
            dc::V3 ax[3]{};
            for (int k = 0; k < 3; ++k) {
                const dc::V3 a3{w.rotate.entry[0][k], w.rotate.entry[1][k], w.rotate.entry[2][k]};
                const float l = dc::len(a3);
                if (!(l > 1e-6f)) { it.onBack = false; return; }
                ax[k] = a3 * (1.0f / l);
            }
            const dc::M34 wm = ToM34(w);
            dc::V3 mid{};
            for (const auto& sl : it.slices) mid += wm.point(sl.center);
            mid *= 1.0f / float(it.slices.size());
            if (it.hasSavedBase) mid-=ToM34(node->parent->world).vec(it.localSide);
            const bool back = !it.isBolt && settle(it, dc::finite(mid) && onBackNow(mid, it));
            if (!back && (it.isBackpack || !dc::finite(mid) || !atBelt(mid, it))) return;
            for (const auto& sl : it.slices) {
                dc::OuterGearBox b{};
                b.isBackpack = it.isBackpack;
                b.isBolt = it.isBolt;
                b.tag = it.tag;
                b.c = wm.point(sl.center);
                b.ax[0] = ax[0];
                b.ax[1] = ax[1];
                b.ax[2] = ax[2];
                b.half = sl.half * s;
                if (!dc::finite(b.c) || !dc::finite(b.half)) continue;
                if (!back) {
                    addHip(b);
                    continue;
                }
                const float vol = b.half.x * b.half.y * b.half.z;
                cands.push_back({b, it.isBackpack ? (vol + 10000.0f) : vol});
            }
        } else {
            const auto& wb = node->worldBound;
            if (!(wb.radius > 1.0f) || !std::isfinite(wb.radius)) { it.onBack = false; return; }
            dc::OuterGearBox b{};
            b.isBackpack = it.isBackpack;
            b.isBolt = it.isBolt;
            b.tag = it.tag;
            b.c = {wb.center.x, wb.center.y, wb.center.z};
            b.ax[0] = actorRight;
            b.ax[1] = actorFwd;
            b.ax[2] = actorUp;
            b.half = {std::min(wb.radius * 0.35f, 6.0f),
                      std::min(wb.radius * 0.15f, 3.0f),
                      std::min(wb.radius * 0.50f, 12.0f)};
            if (it.isBolt) b.half = {std::min(wb.radius, 16.0f), std::min(wb.radius * 0.28f, 4.0f),
                                     std::min(wb.radius * 0.40f, 5.0f)};
            if (!dc::finite(b.c) || !dc::finite(b.half)) return;
            if (it.isBolt || !settle(it, onBackNow(b.c, it))) {
                if (!it.isBackpack && atBelt(b.c, it)) addHip(b);
                return;
            }
            const float vol = b.half.x * b.half.y * b.half.z;
            cands.push_back({b, it.isBackpack ? (vol + 10000.0f) : vol});
        }
    };

    for (auto& g : a.slotGear) if (g.isBolt) addItem(g);
    for (auto& g : a.slotGear) if (!g.isBolt) addItem(g);
    auto isDescendantOf = [](const RE::NiAVObject* child, const RE::NiAVObject* ancestor) {
        const auto* p = child;
        for (int i = 0; p && i < 4; ++i, p = p->parent)
            if (p == ancestor) return true;
        return false;
    };
    for (auto& g : a.extraGear) {
        const bool ownedBySheathed = std::any_of(a.slotGear.begin(), a.slotGear.end(), [&](const GearItem& s) {
            if (!s.node || IsHeldInHand(s.node.get())) return false;
            if (s.node.get() == g.node.get()) return true;
            if (!g.isScabbard || !g.node) return false;
            if (g.node->parent && s.node->parent == g.node->parent) return true;
            return isDescendantOf(g.node.get(), s.node.get());
        });
        if (ownedBySheathed) ReleaseMount(g);
        else addItem(g);
    }

    std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.score > y.score; });
    const std::uint32_t take = std::min<std::uint32_t>(std::uint32_t(cands.size()), dc::kMaxOuterGear);
    for (std::uint32_t i = 0; i < take; ++i) gear[i] = cands[i].box;
    gearCount = take;
    if (hipCount) *hipCount = nHip;

    if (a.id == 0x14) {
        std::uint64_t h = Mix(Mix(14695981039346656037ull, gearCount), nHip);
        for (const auto* list : {&a.slotGear, &a.extraGear}) {
            h = Mix(h, list->size());
            for (const auto& g : *list) {
                h = Mix(h, reinterpret_cast<std::uintptr_t>(g.node.get()));
                h = Mix(h, (std::uint64_t(g.hasBox) << 0) | (std::uint64_t(g.isBackpack) << 1) | (std::uint64_t(g.onBack) << 2) |
                               (std::uint64_t(g.slices.size()) << 8));
            }
        }
        if (h != a.lastGearLogHash) {
            a.lastGearLogHash = h;
            std::string sig = std::format("{} box(es), {} belt box(es):", gearCount, nHip);
            for (const auto& g : a.slotGear)
                sig += std::format(" ['{}' box={} sl={} bp={} back={}]", g.name, int(g.hasBox), g.slices.size(), int(g.isBackpack), int(g.onBack));
            for (const auto& g : a.extraGear)
                sig += std::format(" [{}:'{}' box={} sl={} back={}]", g.isScabbard ? "scb" : "ex", g.name, int(g.hasBox), g.slices.size(), int(g.onBack));
            spdlog::info("player outer gear: {}", sig);
        }
    }
    return true;
}

void PlaceBackPair(ActorShell& a,dc::FrameInput& in,float maxOffset) {
    in.riding=a.riding || a.changingSeat;
    dc::M34 inv;
    if (!(maxOffset>0.f) || !dc::invertAffine(in.spine2World,inv)) return;

    for (auto& it:a.slotGear) {
        it.desiredSide={};
        it.startOffset=0.f;
        if (it.isBolt || !it.onBack || !it.node || !it.node->parent || it.bone) continue;
        if (it.newMount && it.hasBox && !it.isBackpack && (it.backMount || it.longWeapon || it.quiver))
            it.startOffset=dc::seatNewGear(in,it.tag,inv,std::max(0.f,maxOffset-it.curOffset));
        if (dc::len2(it.desiredSide)==0.f && dc::len2(it.localSide)==0.f) continue;
        const auto change=it.desiredSide-ToM34(it.node->parent->world).vec(it.localSide);
        if (!dc::finite(change)) continue;
        for (unsigned k=0;k<in.outerGearCount;++k)
            if (in.outerGear[k].tag==it.tag) in.outerGear[k].c+=change;
    }
    for (auto& it:a.extraGear) {
        it.startOffset=0.f;
        if (it.newMount && it.onBack && it.hasBox && !it.bone && DetachedBackScabbard(it))
            it.startOffset=dc::seatNewGear(in,it.tag,inv,std::max(0.f,maxOffset-it.curOffset));
    }
}

void ApplyClearances(ActorShell& a, const dc::GearClearance* clr, std::uint32_t count, float dt, bool enable,
                     float maxOffset) {
    if (!enable) {
        RestoreClearances(a);
        return;
    }
    auto updateList = [&](std::vector<GearItem>& list) {
        for (auto& it : list) {
            auto* node=it.node.get();
            if (it.isBolt || !it.onBack || it.bone || (it.isScabbard && !DetachedBackScabbard(it))) {
                RestoreGearItem(it);
                continue;
            }
            if (!node || !node->parent || it.mountParent!=node->parent || node->GetAppCulled() ||
                node->GetFlags().any(RE::NiAVObject::Flag::kHidden) || (!it.isBackpack && IsHeldInHand(node)) ||
                BackMount(node)!=it.backMount || (it.hasSavedBase && !OwnsGearOffset(it))) {
                ReleaseMount(it);
                continue;
            }

            if (a.changingSeat && it.hasSavedBase && !it.newMount) continue;

            float residual = -1e9f;
            dc::V3 outDir{};
            for (std::uint32_t k = 0; k < count; ++k) {
                if (clr[k].tag == it.tag && clr[k].neededOutward > residual) {
                    residual = clr[k].neededOutward;
                    outDir = clr[k].outwardDir;
                }
            }
            if (residual<=-1e8f) {
                RestoreGearItem(it);
                continue;
            }
            it.curOffset+=it.startOffset;
            if (it.hasBox) it.newMount=false;
            it.startOffset=0.f;
            const float want = std::clamp(it.curOffset + residual, 0.0f, maxOffset);
            const auto side=it.desiredSide;
            if (!it.hasSavedBase && want <= 0.02f && dc::len2(side)==0.f) { it.curOffset=0.f; continue; }
            if (!it.hasSavedBase) {
                it.baseLocalTrans = it.node->local.translate;
                it.hasSavedBase = true;
            }
            it.curOffset = dc::capeGearOffset(it.curOffset, want, dt);
            if (it.curOffset < 0.01f && want <= 0.01f && dc::len2(side)==0.f) {
                RestoreGearItem(it);
                continue;
            }

            dc::M34 parentW = ToM34(it.node->parent->world);
            dc::M3 invP{};
            if (dc::invertLinear(parentW, invP)) {
                const dc::V3 locDir = invP.mul(outDir);
                it.localSide=invP.mul(side);
                it.node->local.translate = RE::NiPoint3{
                    it.baseLocalTrans.x + locDir.x * it.curOffset + it.localSide.x,
                    it.baseLocalTrans.y + locDir.y * it.curOffset + it.localSide.y,
                    it.baseLocalTrans.z + locDir.z * it.curOffset + it.localSide.z};
                it.writtenLocalTrans=it.node->local.translate;
            } else {
                RestoreGearItem(it);
            }
        }
    };
    updateList(a.slotGear);
    updateList(a.extraGear);
}

void RestoreClearances(ActorShell& a) {
    for (auto& g : a.slotGear) RestoreGearItem(g);
    for (auto& g : a.extraGear) RestoreGearItem(g);
}

const char* StateName(const ActorShell& a) {
    if (a.gather) return a.shell ? "baked (updating)" : "gathering";
    if (a.job) return a.shell ? "baked (rebaking)" : "baking";
    return a.shell ? "baked" : (a.failFp ? "fallback capsules" : "pending");
}

void PreviewShapes(RE::NiAVObject* model, bool leaveCapes, const Config& cfg, std::vector<RE::NiPointer<RE::BSTriShape>>& out) {
    CollectBodyShapes(model, 0, leaveCapes, cfg, out);
}

std::function<void(dc::preview::Armour&)> ReadPreviewShell(const std::vector<RE::NiPointer<RE::BSTriShape>>& shapes,
                                                           const std::vector<RE::NiPointer<RE::BSTriShape>>& worn,
                                                           const bridge::PreviewBody& body, const dc::M34* bind, dc::preview::Armour& out) {
    ActorShell a;
    a.gather = std::make_unique<ActorShell::Gather>();
    auto& g = *a.gather;
    auto job = g.job = std::make_shared<BakeJob>();
    job->hasBind = job->rest = true;
    for (int b = 0; b < kBones; ++b) job->bind[b] = bind[b];
    g.list = shapes;
    for (const auto& s : worn) if (ArmourNotSkin(s.get())) g.maskShapes.push_back(s.get());
    while (!GatherSlice(a)) {}

    out.mats.resize(g.joints.size());
    for (const auto& sc : job->shapes) {
        if (sc.boneBase >= g.joints.size()) continue;
        dc::M34 whole{};
        bool known = false;
        for (std::size_t b = 0; b < sc.bones.size(); ++b) {
            const auto& j = g.joints[sc.boneBase + b];
            dc::M34 at{};
            auto& mat = out.mats[sc.boneBase + b];
            if (j.bone && body.bind(j.bone->name.c_str(), at)) {
                mat = at.mul(j.s2b);
                if (!known || sc.bones[b].torso >= 0) { whole = mat; known = true; }
            } else mat.m[0][0] = std::numeric_limits<float>::quiet_NaN();
        }
        for (std::size_t b = 0; b < sc.bones.size(); ++b)
            if (auto& mat = out.mats[sc.boneBase + b]; !std::isfinite(mat.m[0][0])) mat = whole;
    }
    return [job](dc::preview::Armour& to) {
        RunBake(*job);
        to.shell = job->shell;
        to.surface = job->surface;
    };
}

}
