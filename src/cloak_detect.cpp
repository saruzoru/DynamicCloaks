// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "pch.h"
#include "cloak_detect.h"
#include "cloak_layers.h"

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

struct ItemKey {
    const RE::TESForm* item;
    RE::FormID formID;
    int slot;
    bool operator==(const ItemKey&) const = default;
};

struct ItemKeyHash {
    std::size_t operator()(const ItemKey& k) const noexcept {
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
std::unordered_map<ItemKey, ItemAnswers, ItemKeyHash> g_items;

bool Cacheable(const RE::TESForm* item, int slot) { return item && slot >= 0; }

int CachedAnswer(const ItemKey& key, std::int8_t ItemAnswers::*field) {
    std::lock_guard lk(g_itemMx);
    const auto it = g_items.find(key);
    return it != g_items.end() ? int(it->second.*field) : -1;
}

void StoreAnswer(const ItemKey& key, std::int8_t ItemAnswers::*field, bool answer) {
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

bool ValidCloakShape(RE::BSTriShape* tri, const Config& cfg, bool requireCapeName) {
    if (!tri || tri->AsDynamicTriShape()) return false;
    if (tri->GetAppCulled() || tri->GetFlags().any(RE::NiAVObject::Flag::kHidden)) return false;
    const auto& grd = tri->GetGeometryRuntimeData();
    auto* skin = grd.skinInstance.get();
    auto* part = skin ? skin->skinPartition.get() : nullptr;
    if (!skin || !part || !skin->skinData || part->numPartitions == 0) return false;
    if (!grd.shaderProperty) return false;
    const char* nm = tri->name.c_str();
    if (dc::layers::referenceBody(nm) || IsExcludedShapeName(nm, cfg)) return false;
    if (requireCapeName && !IsCapeShapeName(nm, cfg)) return false;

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
    return true;
}

void CollectShapes(RE::NiAVObject* obj, int depth, const Config& cfg, bool requireCapeName,
                   bool& sawHdt, std::vector<RE::BSTriShape*>& out) {
    if (!obj || depth > 16 || out.size() >= 32) return;
    if (HasHdtExtraData(obj)) sawHdt = true;
    if (auto* tri = obj->AsTriShape()) {
        if (ValidCloakShape(tri, cfg, requireCapeName)) {
            if (HasClothBones(tri)) sawHdt = true;
            out.push_back(tri);
        }
        return;
    }
    if (auto* node = obj->AsNode()) {
        for (auto& ch : node->GetChildren()) {
            CollectShapes(ch.get(), depth + 1, cfg, requireCapeName, sawHdt, out);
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
    auto score = [&](RE::BSTriShape* s) -> std::int64_t {
        const char* nm = s->name.c_str();
        const bool trim=hasHide && (Has(nm,"furcollar") ||
            (StartsWith(nm,"fur") && nm[3]>='0' && nm[3]<='9'));
        const bool isShell = trim || Has(nm, "shell") || Has(nm, "fur_") || Has(nm, "furcard");
        const std::int64_t tc = triCountOf(s);

        if (tc > 4500) return -tc;
        return (isShell ? 0ll : 1000000ll) + tc;
    };
    std::size_t best = 0;
    std::int64_t bestS = score(shapes[0]);
    for (std::size_t i = 1; i < shapes.size(); ++i) {
        const std::int64_t sc = score(shapes[i]);
        if (sc > bestS) { bestS = sc; best = i; }
    }
    if (best != 0) std::swap(shapes[0], shapes[best]);
}

std::uint64_t HashGroup(int slot, const std::vector<RE::BSTriShape*>& shapes) {
    std::uint64_t h = 14695981039346656037ull ^ std::uint64_t(slot + 1);
    for (auto* s : shapes) {
        h ^= reinterpret_cast<std::uintptr_t>(s);
        h *= 1099511628211ull;
    }
    return h;
}

}

void ResetCaches() {
    std::lock_guard lk(g_itemMx);
    g_items.clear();
}

bool IsCloakSlot(int slot) { return slot == kSlotCloakIdx; }

std::string ItemKeyForBlacklist(const RE::TESForm* item) {
    const auto* file = item ? item->GetFile(0) : nullptr;
    return file ? CloakKey(item->GetFormID(), file->GetFilename(),
                           file->IsLight() && (item->GetFormID() >> 24) == 0xFE) : std::string{};
}

bool IsCloakItem(RE::TESForm* item, int slot, const Config& cfg) {
    if (!Cacheable(item, slot)) return IsCloakItemUncached(item, slot, cfg);
    const ItemKey key{item, item->GetFormID(), slot};
    if (const int known = CachedAnswer(key, &ItemAnswers::cloak); known >= 0) return known != 0;
    const bool answer = IsCloakItemUncached(item, slot, cfg);
    StoreAnswer(key, &ItemAnswers::cloak, answer);
    return answer;
}

bool IsBackpackItem(RE::TESForm* item, int slot, const Config& cfg) {
    if (!Cacheable(item, slot)) return IsBackpackItemUncached(item, slot, cfg);
    const ItemKey key{item, item->GetFormID(), slot};
    if (const int known = CachedAnswer(key, &ItemAnswers::backpack); known >= 0) return known != 0;
    const bool answer = IsBackpackItemUncached(item, slot, cfg);
    StoreAnswer(key, &ItemAnswers::backpack, answer);
    return answer;
}

bool IsCapeShapeName(const char* name, const Config& cfg) {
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

void FindCloaks(RE::Actor* actor, const Config& cfg, std::vector<CloakGroup>& out) {
    out.clear();
    if (!actor) return;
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

    const auto blocked = [&](const RE::TESForm* item) {
        if (cfg.blacklist.empty()) return false;
        const auto key = ItemKeyForBlacklist(item);
        return !key.empty() && std::find(cfg.blacklist.begin(), cfg.blacklist.end(), key) != cfg.blacklist.end();
    };

    bool blockedOuter = false;

    for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
        if (s == int(RE::BIPED_OBJECT::kBody)) continue;
        const auto& bo = biped->objects[s];
        auto* part = bo.partClone.get();
        if (!part) continue;
        if (!IsCloakItem(bo.item, s, cfg)) continue;
        if (blocked(bo.item)) { blockedOuter = true; continue; }
        if (!firstSighting(part)) continue;

        bool sawHdt = false;
        shapes.clear();
        CollectShapes(part, 0, cfg, false, sawHdt, shapes);
        if (shapes.empty()) continue;
        const bool allowed = sawHdt ? cfg.takeOverSMP : cfg.takeOverStatic;
        if (!allowed) continue;

        CloakGroup* same = nullptr;
        for (auto& g : out) {
            if (bo.item && g.item == bo.item) { same = &g; break; }
        }
        if (same) {
            for (auto* sh : shapes) {
                const bool known = std::any_of(same->shapes.begin(), same->shapes.end(),
                                               [sh](const auto& p) { return p.get() == sh; });
                if (!known) same->shapes.emplace_back(sh);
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
        for (auto* sh : shapes) g.shapes.emplace_back(sh);
        out.push_back(std::move(g));
    }

    for (auto& g : out) {
        shapes.clear();
        for (const auto& p : g.shapes) shapes.push_back(p.get());
        g.key = HashGroup(g.bipedSlot, shapes);

        if (!cfg.useSingleWeightFits) g.key ^= 0x04AC9D21BC565D4Dull;
        if (cfg.closeCapeHoles) g.key ^= 0x970030E13A85ACD1ull;
        if (cfg.sim.hideCapeAtNeck) g.key ^= 0xDD17A54D0254DFCCull;

        const auto& body=biped->objects[int(RE::BIPED_OBJECT::kBody)];
        g.key ^= reinterpret_cast<std::uintptr_t>(body.partClone.get())*1099511628211ull;
        g.key ^= reinterpret_cast<std::uintptr_t>(body.addon)*0x9e3779b97f4a7c15ull;
        if (auto* base=actor->GetActorBase(); base && base->GetSex()==RE::SEX::kFemale) g.key ^= 1;
    }

    if (cfg.builtInCapes) {
        constexpr int kBodyIdx = static_cast<int>(RE::BIPED_OBJECT::kBody);
        const auto& bo = biped->objects[kBodyIdx];
        if (blocked(bo.item)) return;
        if (auto* part = bo.partClone.get(); part && firstSighting(part)) {
            bool sawHdt = false;
            shapes.clear();
            CollectShapes(part, 0, cfg, true, sawHdt, shapes);
            if (!shapes.empty()) {
                const bool allowed = sawHdt ? cfg.takeOverSMP : cfg.takeOverStatic;
                if (allowed) {
                    OrderPrimaryFirst(shapes);
                    CloakGroup g;
                    g.bipedSlot = kBodyIdx;
                    g.builtIn = true;
                    g.hasSMP = sawHdt;
                    g.label = std::string(shapes[0]->name.c_str()) + " (built-in)";
                    g.layered = blockedOuter || std::any_of(out.begin(), out.end(), [](const CloakGroup& o) { return !o.builtIn; });

                    if (g.layered && g.hasSMP && cfg.bodyShell && (cfg.sim.faceContacts || cfg.sim.hideClippingArmor)) return;
                    g.key = HashGroup(kBodyIdx, shapes) ^ (g.layered ? 0x9E3779B97F4A7C15ull : 0ull);
                    if (cfg.sim.hideCapeAtNeck) g.key ^= 0xDD17A54D0254DFCCull;
                    for (auto* sh : shapes) g.shapes.emplace_back(sh);
                    out.push_back(std::move(g));
                }
            }
        }
    }
}

}
