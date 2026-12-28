// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "pch.h"
#include "cloak_detect.h"
#include "cloak_layers.h"
#include "vb_bridge.h"

#include <array>
#include <string_view>

namespace dcp::detect {
namespace {
constexpr int kSlotCloakIdx = 16;

constexpr std::string_view kCloakWords[] = {"cloak", "cloack", "cape", "mantle"};

constexpr std::array<char, 256> MakeFoldTable() {
    std::array<char, 256> t{};
    for (int i = 0; i < 256; ++i) t[std::size_t(i)] = static_cast<char>((i >= 'A' && i <= 'Z') ? i + ('a' - 'A') : i);
    return t;
}
constexpr std::array<char, 256> kFold = MakeFoldTable();

inline char Fold(char c) { return kFold[static_cast<unsigned char>(c)]; }

bool Has(const char* hay, std::string_view needle) {
    if (needle.empty()) return true;
    if (!hay) return false;
    for (; *hay; ++hay) {
        std::size_t j = 0;
        while (j < needle.size() && hay[j] && Fold(hay[j]) == needle[j]) ++j;
        if (j == needle.size()) return true;
    }
    return false;
}

bool StartsWith(const char* s, std::string_view prefix) {
    if (!s) return prefix.empty();
    for (std::size_t j = 0; j < prefix.size(); ++j) {
        if (!s[j] || Fold(s[j]) != prefix[j]) return false;
    }
    return true;
}

bool HasAny(const char* hay, const std::vector<std::string>& needles) {
    for (const auto& n : needles) {
        if (!n.empty() && Has(hay, n)) return true;
    }
    return false;
}

class ItemText {
public:
    ItemText(RE::TESForm* item, bool withKeywords) :
        _name(item->GetName()),
        _editorID(item->GetFormEditorID()),
        _armo(withKeywords ? item->As<RE::TESObjectARMO>() : nullptr) {}

    bool Contains(std::string_view needle) const {
        if (needle.empty()) return true;
        const std::uint32_t parts = Parts();
        for (std::uint32_t i = 0; i < parts; ++i) {
            const char* s = Part(i);
            if (!s) continue;
            for (;; ++s) {
                if (MatchAt(i, s, needle)) return true;
                if (!*s) break;
            }
        }
        return false;
    }

    bool ContainsAny(const std::vector<std::string>& needles) const {
        for (const auto& n : needles) {
            if (!n.empty() && Contains(n)) return true;
        }
        return false;
    }

private:
    std::uint32_t Parts() const { return 2 + (_armo ? _armo->numKeywords : 0u); }

    const char* Part(std::uint32_t i) const {
        if (i == 0) return (_name && *_name) ? _name : nullptr;
        if (i == 1) return (_editorID && *_editorID) ? _editorID : nullptr;
        const RE::BGSKeyword* kw = _armo->keywords[i - 2];
        return kw ? kw->formEditorID.c_str() : nullptr;
    }

    bool MatchAt(std::uint32_t i, const char* p, std::string_view needle) const {
        const std::uint32_t parts = Parts();
        for (std::size_t j = 0; j < needle.size(); ++j) {
            char c = ' ';
            if (*p) {
                c = Fold(*p);
                ++p;
            } else {
                p = nullptr;
                while (!p && ++i < parts) p = Part(i);
                if (!p) return c == needle[j] && j + 1 == needle.size();
            }
            if (c != needle[j]) return false;
        }
        return true;
    }

    const char* _name;
    const char* _editorID;
    const RE::TESObjectARMO* _armo;
};

struct CacheKey {
    const RE::TESForm* item;
    RE::FormID formID;
    int slot;
    bool operator==(const CacheKey&) const = default;
};

struct CacheKeyHash {
    std::size_t operator()(const CacheKey& k) const noexcept {
        std::uint64_t h = std::uint64_t(reinterpret_cast<std::uintptr_t>(k.item));
        h ^= (std::uint64_t(k.formID) << 21) ^ (std::uint64_t(std::uint32_t(k.slot)) << 55);
        h ^= h >> 33;
        h *= 0xFF51AFD7ED558CCDull;
        h ^= h >> 33;
        return std::size_t(h);
    }
};

struct ItemAnswers {
    std::int8_t cloak = -1;
    std::int8_t backpack = -1;
};

constexpr std::size_t kMaxCachedItems = 4096;

std::mutex g_itemMx;
std::unordered_map<CacheKey, ItemAnswers, CacheKeyHash> g_items;

bool Cacheable(const RE::TESForm* item, int slot) { return item && slot >= 0; }

int CachedAnswer(const CacheKey& key, std::int8_t ItemAnswers::*field) {
    std::lock_guard lk(g_itemMx);
    const auto it = g_items.find(key);
    return it != g_items.end() ? int(it->second.*field) : -1;
}

void StoreAnswer(const CacheKey& key, std::int8_t ItemAnswers::*field, bool answer) {
    std::lock_guard lk(g_itemMx);
    if (g_items.size() >= kMaxCachedItems && !g_items.contains(key)) g_items.clear();
    g_items[key].*field = answer ? std::int8_t(1) : std::int8_t(0);
}

bool IsBackShieldName(RE::TESForm* item) {
    if (!item) return false;
    const char* n = item->GetName();
    if (!Has(n, "shield")) return false;
    for (const auto k : kCloakWords) {
        if (Has(n, k)) return false;
    }
    return true;
}

bool IsCloakItemUncached(RE::TESForm* item, int slot, const Config& cfg) {
    if (item && (!cfg.includeItems.empty() || !cfg.excludeItems.empty())) {
        const char* n = item->GetName();
        if (n && *n) {
            if (HasAny(n, cfg.excludeItems)) return false;
            if (slot != int(RE::BIPED_OBJECT::kBody) && HasAny(n, cfg.includeItems)) return true;
        }
    }
    if (IsBackShieldName(item)) return false;
    if (slot == kSlotCloakIdx) return true;
    if (slot == int(RE::BIPED_OBJECT::kBody)) return false;
    if (IsBackpackItem(item, slot, cfg)) return false;
    if (!item) return false;
    if (auto* armo = item->As<RE::TESObjectARMO>()) {
        if (armo->HasPartOf(RE::BGSBipedObjectForm::BipedObjectSlot::kModChestPrimary)) return true;
    }

    const ItemText text(item, false);
    if (text.Contains("tail")) return false;

    if (slot == 27 && (text.Contains("pelt") || text.Contains("fur"))) return true;
    for (const auto k : kCloakWords) {
        if (text.Contains(k)) return true;
    }
    return false;
}

bool IsBackpackItemUncached(RE::TESForm* item, int slot, const Config& cfg) {
    const int skyrimSlot = slot + 30;
    for (int bpSlot : cfg.extraBackpackSlots) {
        if (skyrimSlot == bpSlot) return true;
    }
    if (!item) return false;

    return ItemText(item, true).ContainsAny(cfg.backpackKeywords);
}

bool HasHdtExtraData(RE::NiAVObject* obj) {
    if (!obj) return false;
    for (std::uint16_t i = 0; i < obj->GetExtraDataSize(); ++i) {
        auto* ex = obj->GetExtraDataAt(i);
        const char* nm = ex ? ex->name.c_str() : nullptr;
        if (nm && _stricmp(nm, "HDT Skinned Mesh Physics Object") == 0) return true;
    }
    return false;
}

bool HasClothBones(RE::BSTriShape* shape) {
    auto* skin = shape ? shape->GetGeometryRuntimeData().skinInstance.get() : nullptr;
    if (!skin || !skin->skinData || !skin->bones) return false;
    const std::uint32_t nb = skin->skinData->GetBoneCount();
    for (std::uint32_t b = 0; b < nb; ++b) {
        auto* bn = skin->bones[b];
        const char* nm = bn ? bn->name.c_str() : nullptr;
        if (!nm || !*nm) continue;
        if (std::strncmp(nm, "NPC ", 4) == 0 || std::strncmp(nm, "CME ", 4) == 0) continue;

        return true;
    }
    return false;
}

bool MoreThanACape(const RE::NiSkinInstance* skin, std::uint32_t verts) {
    auto* data = skin->skinData.get();
    if (!data || !skin->bones || !data->GetBoneDataAddress(0) || !verts) return false;
    double limbs = 0;
    for (std::uint32_t b = 0; b < data->GetBoneCount(); ++b) {
        const char* bone = skin->bones[b] ? skin->bones[b]->name.c_str() : nullptr;
        if (!bone || !(Has(bone, " forearm") || Has(bone, " hand ") || Has(bone, " calf ") || Has(bone, " foot "))) continue;
        const auto* held = data->GetBoneDataBoneVertData(b);
        if (held) for (std::uint16_t k = 0, n = data->GetBoneDataVerts(b); k < n; ++k)
            if (held[k].weight > 0.0f && held[k].weight <= 1.0f) limbs += held[k].weight;
    }
    return limbs > 0.1 * verts;
}

bool IsDecal(const RE::BSShaderProperty* shader) {
    using Flag = RE::BSShaderProperty::EShaderPropertyFlag;
    return shader && shader->flags.any(Flag::kDecal, Flag::kDynamicDecal);
}

dc::layers::SkinBinding Binding(RE::BSTriShape* tri) {
    const auto* skin = tri->GetGeometryRuntimeData().skinInstance.get();
    return {tri, skin, skin ? skin->bones : nullptr, skin ? skin->boneWorldTransforms : nullptr};
}

bool ValidCloakShape(RE::BSTriShape* tri, const Config& cfg, bool requireCapeName,
                     RE::NiAVObject* root, bridge::ShapeScan* scan) {
    if (!tri || tri->AsDynamicTriShape()) return false;
    if (tri->GetAppCulled() || tri->GetFlags().any(RE::NiAVObject::Flag::kHidden)) return false;
    const auto& grd = tri->GetGeometryRuntimeData();
    auto* skin = grd.skinInstance.get();
    auto* part = skin ? skin->skinPartition.get() : nullptr;
    if (!skin || !part || !skin->skinData || !part->partitions.data() || !part->numPartitions ||
        part->numPartitions > 256 || skin->skinData->GetBoneCount() > 1024) return false;
    if (!grd.shaderProperty || IsDecal(grd.shaderProperty.get())) return false;
    const char* nm = tri->name.c_str();
    if (dc::layers::referenceBody(nm) || dc::layers::collisionHelper(nm) || IsExcludedShapeName(nm, cfg)) return false;
    if (auto* lit = netimmerse_cast<RE::BSLightingShaderProperty*>(grd.shaderProperty.get()); lit && lit->material &&
        lit->material->GetType() == RE::BSShaderMaterial::Type::kLighting) {
        if (static_cast<const RE::BSLightingShaderMaterialBase*>(lit->material)->materialAlpha <= 0.0f) return false;

        const auto feature = lit->material->GetFeature();
        if (feature == RE::BSShaderMaterial::Feature::kFaceGen || feature == RE::BSShaderMaterial::Feature::kFaceGenRGBTint) return false;
    }
    if (requireCapeName && !IsCapeShapeName(nm, cfg)) return false;
    if (root && !bridge::CanScanShape(tri, root, scan)) return false;

    std::uint32_t totalVerts = part->vertexCount;
    std::uint32_t totalTris = 0;
    for (std::uint32_t pi = 0; pi < part->numPartitions; ++pi) {
        const auto& pr = part->partitions[pi];
        if (pr.vertices > totalVerts) totalVerts = pr.vertices;
        if (pr.strips > 0 && pr.stripLengths) {
            for (std::uint16_t s = 0; s < pr.strips; ++s) {
                if (pr.stripLengths[s] > 2) totalTris += pr.stripLengths[s] - 2;
            }
        } else {
            totalTris += pr.triangles;
        }
    }
    const auto& rd = tri->GetTrishapeRuntimeData();
    if (rd.vertexCount > totalVerts) totalVerts = rd.vertexCount;
    if (rd.triangleCount > totalTris) totalTris = rd.triangleCount;
    if (totalVerts < 12 || totalTris < 6) return false;
    return !requireCapeName || !MoreThanACape(skin, totalVerts);
}

void CollectShapes(RE::NiAVObject* obj, int depth, const Config& cfg, bool requireCapeName,
                   bool& sawHdt, std::vector<RE::BSTriShape*>& out, RE::NiAVObject* root = nullptr,
                   bridge::ShapeScan* scan = nullptr) {
    if (!obj || depth > 16 || out.size() > dc::layers::kMaxShapes) return;
    if (HasHdtExtraData(obj)) sawHdt = true;
    if (auto* tri = obj->AsTriShape()) {
        if (ValidCloakShape(tri, cfg, requireCapeName, root, scan)) {
            const auto binding = Binding(tri);
            for (auto* seen : out) if (binding.sharesDraw(Binding(seen))) return;
            if (HasClothBones(tri)) sawHdt = true;
            out.push_back(tri);
        }
        return;
    }
    if (auto* node = obj->AsNode()) {
        for (auto& ch : node->GetChildren()) {
            CollectShapes(ch.get(), depth + 1, cfg, requireCapeName, sawHdt, out, root, scan);
        }
    }
}

void OrderPrimaryFirst(std::vector<RE::BSTriShape*>& shapes) {
    if (shapes.size() <= 1) return;
    auto triCountOf = [](RE::BSTriShape* s) -> std::int64_t {
        std::int64_t t = s->GetTrishapeRuntimeData().triangleCount;
        if (auto* skin = s->GetGeometryRuntimeData().skinInstance.get()) {
            if (auto* part = skin->skinPartition.get()) {
                std::int64_t pt = 0;
                for (std::uint32_t pi = 0; pi < part->numPartitions; ++pi) pt += part->partitions[pi].triangles;
                if (pt > t) t = pt;
            }
        }
        return t;
    };

    const bool hasHide=std::any_of(shapes.begin(),shapes.end(),[&](auto* shape) {
        return StartsWith(shape->name.c_str(),"thehide") && triCountOf(shape)<=4500;
    });
    std::vector<dc::layers::ShapeSize> sizes;
    sizes.reserve(shapes.size());
    for (auto* s : shapes) {
        const char* nm = s->name.c_str();
        const bool trim=hasHide && (Has(nm,"furcollar") || StartsWith(nm,"glow") ||
            (StartsWith(nm,"fur") && nm[3]>='0' && nm[3]<='9'));
        sizes.push_back({triCountOf(s), trim || Has(nm, "shell") || Has(nm, "fur_") || Has(nm, "furcard"),
                         dc::layers::hideLayer(nm)});
    }
    const std::size_t best = dc::layers::primaryShape(sizes);
    if (best != 0) std::swap(shapes[0], shapes[best]);
}

std::uint64_t HashGroup(const CloakGroup& group) {
    std::array<std::uintptr_t, dc::layers::kMaxShapes> ids;
    std::size_t n = 0;
    for (const auto& shape : group.shapes) ids[n++] = reinterpret_cast<std::uintptr_t>(shape.get());
    return dc::layers::groupKey(group.sourceKey, {ids.data(), n});
}

void RemoveShared(std::vector<RE::BSTriShape*>& shapes, const std::vector<CloakGroup>& groups) {
    if (groups.empty()) return;
    std::erase_if(shapes, [&](auto* tri) {
        const auto binding = Binding(tri);
        for (const auto& group : groups)
            for (const auto& shape : group.shapes)
                if (binding.sharesDraw(Binding(shape.get()))) return true;
        return false;
    });
}

}

void ResetCaches() {
    std::lock_guard lk(g_itemMx);
    g_items.clear();
}

bool IsCloakSlot(int slot) { return slot == kSlotCloakIdx; }

std::string ItemKey(const RE::TESForm* item) {
    for (int hop = 0; item && hop < 4; ++hop) {
        const auto* armor = item->As<RE::TESObjectARMO>();
        if (!armor || !armor->templateArmor || armor->templateArmor == armor) break;
        item = armor->templateArmor;
    }
    const auto* file = item ? item->GetFile(0) : nullptr;
    return file ? CloakKey(item->GetFormID(), file->GetFilename(),
                           file->IsLight() && (item->GetFormID() >> 24) == 0xFE) : std::string{};
}

bool IsCloakItem(RE::TESForm* item, int slot, const Config& cfg) {
    if (!Cacheable(item, slot)) return IsCloakItemUncached(item, slot, cfg);
    const CacheKey key{item, item->GetFormID(), slot};
    if (const int known = CachedAnswer(key, &ItemAnswers::cloak); known >= 0) return known != 0;
    const bool answer = IsCloakItemUncached(item, slot, cfg);
    StoreAnswer(key, &ItemAnswers::cloak, answer);
    return answer;
}

bool IsBackpackItem(RE::TESForm* item, int slot, const Config& cfg) {
    if (!Cacheable(item, slot)) return IsBackpackItemUncached(item, slot, cfg);
    const CacheKey key{item, item->GetFormID(), slot};
    if (const int known = CachedAnswer(key, &ItemAnswers::backpack); known >= 0) return known != 0;
    const bool answer = IsBackpackItemUncached(item, slot, cfg);
    StoreAnswer(key, &ItemAnswers::backpack, answer);
    return answer;
}

bool IsCapeShapeName(const char* name, const Config& cfg) {
    if (Has(name, "kilt") || Has(name, "outfit")) return false;
    if (cfg.notCapeWords.empty() || !name) return HasAny(name, cfg.extraCapeShapes);

    std::string rest(name);
    for (char& c : rest) c = Fold(c);
    for (const auto& w : cfg.notCapeWords) {
        for (auto at = rest.find(w); at != std::string::npos; at = rest.find(w, at)) rest.replace(at, w.size(), " ");
    }
    return HasAny(rest.c_str(), cfg.extraCapeShapes);
}

bool IsFurCloak(const CloakGroup& group, const Config& cfg) {
    if (cfg.furWords.empty()) return false;
    if (group.item) {
        const ItemText text(const_cast<RE::TESForm*>(group.item), false);
        if (text.ContainsAny(cfg.furWords)) return true;
    }
    for (const auto& s : group.shapes) {
        if (s && HasAny(s->name.c_str(), cfg.furWords)) return true;
    }
    return false;
}

bool IsExcludedShapeName(const char* name, const Config& cfg) {
    if (StartsWith(name, "virtual")) return true;
    return HasAny(name, cfg.excludeShapes);
}

namespace {
void MeshPrint(RE::NiAVObject* obj, int depth, std::uint64_t& h) {
    if (!obj || depth > 16) return;
    const auto mix = [&h](std::uint64_t v) { h = (h ^ v) * 1099511628211ull; };
    if (auto* tri = obj->AsTriShape()) {
        if (IsDecal(tri->GetGeometryRuntimeData().shaderProperty.get())) return;

        if (depth > 0) for (const char* c = tri->name.c_str(); c && *c; ++c) mix(static_cast<unsigned char>(*c));
        const auto* skin = tri->GetGeometryRuntimeData().skinInstance.get();
        const auto* part = skin ? skin->skinPartition.get() : nullptr;
        mix(part ? part->vertexCount : tri->GetTrishapeRuntimeData().vertexCount);
        return;
    }
    if (auto* node = obj->AsNode()) {
        for (auto& ch : node->GetChildren()) MeshPrint(ch.get(), depth + 1, h);
    }
}

}

int HideSecondCopies(RE::Actor* actor, const Config& cfg) {
    const auto* biped = actor ? actor->GetBiped(false).get() : nullptr;
    if (!biped) return 0;
    std::array<dc::layers::WornPart, std::size_t(RE::BIPED_OBJECT::kEditorTotal)> worn{};
    std::size_t n = 0;
    for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
        if (s == int(RE::BIPED_OBJECT::kBody)) continue;
        const auto& bo = biped->objects[s];
        auto* part = bo.partClone.get();
        if (!part || !bo.item || !IsCloakItem(bo.item, s, cfg)) continue;
        worn[n++] = {bo.item, part, 0, part->GetAppCulled()};
    }
    if (n < 2) return 0;
    for (std::size_t i = 0; i < n; ++i) {
        std::uint64_t h = 14695981039346656037ull;
        MeshPrint(static_cast<RE::NiAVObject*>(const_cast<void*>(worn[i].part)), 0, h);
        worn[i].print = h;
    }
    const auto hide = dc::layers::secondCopies({worn.data(), n});
    int hidden = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (!(hide >> i & 1)) continue;
        static_cast<RE::NiAVObject*>(const_cast<void*>(worn[i].part))->SetAppCulled(true);
        ++hidden;
    }
    return hidden;
}

void FindCloaks(RE::Actor* actor, const Config& cfg, std::vector<CloakGroup>& out) {
    out.clear();
    auto* root = actor ? actor->Get3D(false) : nullptr;
    if (!root) return;
    bridge::ShapeScan scan;
    const auto& biped = actor->GetBiped(false);
    if (!biped) return;

    std::array<const RE::NiAVObject*, std::size_t(RE::BIPED_OBJECT::kEditorTotal) + 1> seenParts{};
    std::size_t seenCount = 0;
    auto firstSighting = [&](const RE::NiAVObject* part) {
        for (std::size_t i = 0; i < seenCount; ++i) {
            if (seenParts[i] == part) return false;
        }
        seenParts[seenCount++] = part;
        return true;
    };

    std::vector<RE::BSTriShape*> shapes;

    const auto armourKey = ItemKey(biped->objects[int(RE::BIPED_OBJECT::kBody)].item);
    const auto setupOf = [&](const RE::TESForm* item) -> const Setup& {
        return SetupFor(cfg, ItemKey(item), armourKey);
    };

    const auto fitKey = [](const Setup& set) {
        std::uint64_t h = 0;
        if (set.mode == CapeMode::NoFit) h ^= 0x5E1D8C6A27F3904Bull;
        if (set.mode == CapeMode::Full && set.tuckUnder) h ^= 0x8994D93AEDC9E419ull;
        if (set.hideCollar) h ^= 0x77B2815C1E4F306Dull;
        if (set.hideCape) h ^= 0xC15A09C3EB71F825ull;
        if (!set.bodyShell) h ^= 0x2F41A8B3C6D91E5Bull;
        if (!set.useSingleWeightFits) h ^= 0x04AC9D21BC565D4Dull;
        if (set.closeCapeHoles) h ^= 0x970030E13A85ACD1ull;
        if (set.meshSubdivide > 0) h ^= (0x6B43A9E21F05D78Bull * std::uint64_t(std::clamp(set.meshSubdivide, 0, 3)));
        if (set.sim.hideCapeAtNeck) h ^= 0xDD17A54D0254DFCCull;
        if (set.mode == CapeMode::Full && set.fit.any()) {
            const auto mix = [&](std::uint32_t v) { h = (h ^ v) * 1099511628211ull + 1; };
            for (const float v : set.fit.v) mix(std::bit_cast<std::uint32_t>(v));
            if (set.fit.points.enabled) {
                for (const auto& group : set.fit.points.groups) {
                    mix(std::uint32_t(group.size()));
                    for (const auto& p : group) {
                        mix(std::bit_cast<std::uint32_t>(p.x));
                        mix(std::bit_cast<std::uint32_t>(p.y));
                        mix(std::bit_cast<std::uint32_t>(p.z));
                    }
                }
            }
        }
        return h;
    };

    bool blockedOuter = false;

    for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
        if (s == int(RE::BIPED_OBJECT::kBody)) continue;
        const auto& bo = biped->objects[s];
        auto* part = bo.partClone.get();
        if (!part) continue;
        if (!IsCloakItem(bo.item, s, cfg)) continue;
        if (part->GetAppCulled()) continue;
        const auto& set = setupOf(bo.item);
        if (set.mode == CapeMode::Off) { blockedOuter = true; continue; }
        if (!firstSighting(part)) continue;

        bool sawHdt = false;
        shapes.clear();
        CollectShapes(part, 0, cfg, false, sawHdt, shapes, root, &scan);
        RemoveShared(shapes, out);
        if (shapes.empty()) continue;
        const bool allowed = sawHdt ? cfg.takeOverSMP : cfg.takeOverStatic;
        if (!allowed) continue;

        CloakGroup* same = nullptr;
        for (auto& g : out) {
            if (bo.item && g.item == bo.item) { same = &g; break; }
        }
        if (same) {
            for (auto* sh : shapes) {
                if (same->shapes.size() > dc::layers::kMaxShapes) break;
                same->shapes.emplace_back(sh);
            }
            same->hasSMP |= sawHdt;
            continue;
        }

        OrderPrimaryFirst(shapes);
        CloakGroup g;
        g.bipedSlot = s;
        g.builtIn = false;
        g.hasSMP = sawHdt;
        g.label = (bo.item && bo.item->GetName() && *bo.item->GetName())
                      ? std::string(bo.item->GetName())
                      : std::string(shapes[0]->name.c_str());
        g.item = bo.item;
        g.set = set;
        for (auto* sh : shapes) g.shapes.emplace_back(sh);
        out.push_back(std::move(g));
    }

    std::erase_if(out, [](const auto& g) { return g.shapes.size() > dc::layers::kMaxShapes; });
    for (auto& g : out) {
        g.sourceKey = std::uint64_t(g.bipedSlot + 1) ^ fitKey(g.set);
        g.sourceKey ^= reinterpret_cast<std::uintptr_t>(g.item) * 0x94d049bb133111ebull;

        const auto& body=biped->objects[int(RE::BIPED_OBJECT::kBody)];
        g.sourceKey ^= reinterpret_cast<std::uintptr_t>(body.partClone.get())*1099511628211ull;
        g.sourceKey ^= reinterpret_cast<std::uintptr_t>(body.addon)*0x9e3779b97f4a7c15ull;
        if (auto* base=actor->GetActorBase(); base && base->GetSex()==RE::SEX::kFemale) g.sourceKey ^= 1;
        g.key = HashGroup(g);
    }

    if (cfg.builtInCapes) {
        constexpr int kBodyIdx = static_cast<int>(RE::BIPED_OBJECT::kBody);
        const auto& bo = biped->objects[kBodyIdx];
        const auto& set = setupOf(bo.item);
        if (set.mode == CapeMode::Off) return;
        if (auto* part = bo.partClone.get(); part && firstSighting(part)) {
            bool sawHdt = false;
            shapes.clear();
            CollectShapes(part, 0, cfg, true, sawHdt, shapes, root, &scan);
            RemoveShared(shapes, out);
            if (!shapes.empty() && shapes.size() <= dc::layers::kMaxShapes) {
                const bool allowed = sawHdt ? cfg.takeOverSMP : cfg.takeOverStatic;
                if (allowed) {
                    OrderPrimaryFirst(shapes);
                    CloakGroup g;
                    g.bipedSlot = kBodyIdx;
                    g.builtIn = true;
                    g.set = set;
                    g.hasSMP = sawHdt;
                    g.label = std::string(shapes[0]->name.c_str()) + " (built-in)";
                    g.layered = blockedOuter || std::any_of(out.begin(), out.end(), [](const CloakGroup& o) { return !o.builtIn; });

                    if (g.layered && g.hasSMP && set.bodyShell && (set.sim.faceContacts || AnyHide(cfg))) return;
                    g.sourceKey = std::uint64_t(kBodyIdx + 1) ^ reinterpret_cast<std::uintptr_t>(bo.item) ^ (g.layered ? 0x9E3779B97F4A7C15ull : 0ull);
                    g.sourceKey ^= fitKey(g.set);
                    for (auto* sh : shapes) g.shapes.emplace_back(sh);
                    g.key = HashGroup(g);
                    out.push_back(std::move(g));
                }
            }
        }
    }
}

bool ModelCape(RE::NiAVObject* model, bool builtIn, const Config& cfg, CloakGroup& out) {
    std::vector<RE::BSTriShape*> shapes;
    bool sawHdt = false;
    CollectShapes(model, 0, cfg, builtIn, sawHdt, shapes);
    if (shapes.empty() || shapes.size() > dc::layers::kMaxShapes) return false;
    OrderPrimaryFirst(shapes);
    out.hasSMP |= sawHdt;
    out.builtIn = builtIn;
    for (auto* s : shapes) out.shapes.emplace_back(s);
    return true;
}

}
