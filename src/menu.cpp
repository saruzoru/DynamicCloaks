// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "menu.h"
#include "load_guard_game.h"
#include "menu_ui.h"

#include "cloak_detect.h"
#include "cloak_layers.h"
#include "mv_game.h"
#include "preview_game.h"

#include <charconv>
#include <string_view>

namespace dcp::menu {
namespace {
std::string Lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) if (c >= 'A' && c <= 'Z') c = char(c + ('a' - 'A'));
    return out;
}

bool HasCapeWord(const char* text, bool shoulder) {
    if (!text || !*text) return false;
    const auto s = Lower(text);
    return s.contains("cloak") || s.contains("cloack") || s.contains("cape") || s.contains("mantle") ||
           (shoulder && (s.contains("pelt") || s.contains("fur")));
}

bool EligibleCape(RE::TESObjectARMO* armor, const Config& cfg) {
    using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
    using Flags = RE::TESObjectARMO::RecordFlags;
    if (!armor || !armor->GetFormID() || armor->IsDynamicForm() || armor->IsDeleted() || armor->IsIgnored() ||
        (armor->GetFormFlags() & (Flags::kNonPlayable | Flags::kShield)) ||
        armor->HasPartOf(Slot::kBody) || armor->HasPartOf(Slot::kShield)) return false;
    const bool shoulder = armor->HasPartOf(Slot::kModShoulder);
    if (!shoulder && !armor->GetSlotMask().any(Slot::kModChestPrimary, Slot::kTail, Slot::kModNeck,
                                               Slot::kModChestSecondary, Slot::kModBack, Slot::kModMisc1, Slot::kModMisc2)) return false;
    const char* name = armor->GetName();
    if (!name || !*name || !detect::IsCloakItem(armor, shoulder ? int(RE::BIPED_OBJECT::kModShoulder) : -1, cfg)) return false;
    const auto matches = [shoulder](const char* text) { return HasCapeWord(text, shoulder); };
    if (matches(name) || matches(armor->GetFormEditorID())) return true;
    for (auto* addon : armor->armorAddons) {
        if (!addon || addon->IsDeleted()) continue;
        for (const auto& model : addon->bipedModels) if (matches(model.GetModel())) return true;
    }
    return false;
}

bool EligibleArmour(const RE::TESObjectARMO* armor) {
    using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
    using Flags = RE::TESObjectARMO::RecordFlags;
    if (!armor || !armor->GetFormID() || armor->IsDynamicForm() || armor->IsDeleted() || armor->IsIgnored() ||
        (armor->GetFormFlags() & (Flags::kNonPlayable | Flags::kShield)) || !armor->HasPartOf(Slot::kBody)) return false;
    const char* name = armor->GetName();
    return name && *name;
}

class PlayerCloaks final : public RE::BSTEventSink<RE::TESEquipEvent> {
    std::atomic<bool> enabled{false};
    std::mutex mutex;
    std::vector<RE::FormID> pending;
    std::uint64_t generation=0;

    void resolve(std::uint64_t token) {
        std::vector<RE::FormID> events;
        {
            std::lock_guard lock(mutex);
            if (token!=generation || !enabled.load()) return;
            events.swap(pending);
        }
        const auto& cfg=Cfg();
        if (!cfg.enabled || !cfg.player || !cfg.oneCloakAtATime) return;
        auto* player=RE::PlayerCharacter::GetSingleton();
        auto* manager=RE::ActorEquipManager::GetSingleton();
        auto* ui=RE::UI::GetSingleton();
        if (!player || !manager || !ui || player->IsDead() ||
            ui->IsMenuOpen(RE::LoadingMenu::MENU_NAME) || ui->IsMenuOpen(RE::MainMenu::MENU_NAME)) return;
        using Slot=RE::BGSBipedObjectForm::BipedObjectSlot;
        auto* cape=player->GetWornArmor(Slot::kModChestPrimary);
        if (!EligibleCape(cape,cfg)) return;
        auto* pelt=player->GetWornArmor(Slot::kModShoulder);
        if (!EligibleCape(pelt,cfg)) return;
        const auto old=dc::layers::previousCloak(events,cape->GetFormID(),pelt->GetFormID());
        if (!old) return;
        auto* remove=old==cape->GetFormID() ? cape : pelt;
        manager->UnequipObject(player,remove,nullptr,1,nullptr,false,false,false);
        spdlog::info("Single cloak: requested unequip of '{}' [{:08X}]",remove->GetName(),old);
    }
public:
    void configure(bool on) {
        std::lock_guard lock(mutex);
        ++generation;
        pending.clear();
        enabled.store(on);
    }
    RE::BSEventNotifyControl ProcessEvent(const RE::TESEquipEvent* e,
                                          RE::BSTEventSource<RE::TESEquipEvent>*) override {
        constexpr auto next=RE::BSEventNotifyControl::kContinue;
        if (!enabled.load() || !e || !e->equipped || !e->baseObject || !e->actor ||
            e->actor.get()!=RE::PlayerCharacter::GetSingleton()) return next;
        auto* tasks=SKSE::GetTaskInterface();
        if (!tasks) return next;
        auto* item=RE::TESForm::LookupByID<RE::TESObjectARMO>(e->baseObject);
        using Slot=RE::BGSBipedObjectForm::BipedObjectSlot;
        if (!item || !item->GetSlotMask().any(Slot::kModChestPrimary,Slot::kModShoulder)) return next;
        std::uint64_t token;
        {
            std::lock_guard lock(mutex);
            if (!enabled.load()) return next;
            pending.push_back(e->baseObject);
            if (pending.size()>1) return next;
            token=generation;
        }
        tasks->AddTask([this,token]() {resolve(token);});
        return next;
    }
} g_playerCloaks;

std::string KindOf(const RE::TESObjectARMO* armor, const std::string& name) {
    using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
    if (armor->HasPartOf(Slot::kBody)) {
        return armor->IsHeavyArmor() ? "Heavy armour" : armor->IsLightArmor() ? "Light armour" : "Clothes";
    }
    const auto low = Lower(name);
    const auto has = [&](const char* w) { return low.contains(w); };
    if (has("hood")) return "Hooded cloak";
    if (has("fur") || has("pelt") || has("hide")) return "Fur cloak";
    if (has("mantle")) return "Mantle";
    if (has("collar")) return "Collar";
    return has("cape") ? "Cape" : "Cloak";
}

bool NamedAfterBase(const RE::TESObjectARMO* armor) {
    const auto* base = armor ? armor->templateArmor : nullptr;
    return base && base->GetName() && *base->GetName() && armor->GetName() && Lower(armor->GetName()).contains(Lower(base->GetName()));
}

ui::Item MakeItem(const RE::TESForm* form) {
    ui::Item item;
    item.id = form->GetFormID();
    const char* name = form->GetName();
    item.name = name && *name ? name : "Unnamed item";
    if (const auto* file = form->GetFile(0)) item.plugin = file->GetFilename();
    item.key = detect::ItemKey(form);
    const auto* armor = form->As<RE::TESObjectARMO>();
    item.variant = armor && armor->templateArmor;
    item.unlisted = NamedAfterBase(armor);
    if (armor) item.type = KindOf(armor, item.name);
    item.mod = item.plugin.substr(0, item.plugin.rfind('.'));
    item.search = Lower(std::format("{} {} {} {:08X}", item.name, item.type, item.plugin, item.id));
    return item;
}

bool InGame(RE::PlayerCharacter* player) {
    auto* ui = RE::UI::GetSingleton();
    return player && ui && !ui->IsMenuOpen(RE::MainMenu::MENU_NAME) && !ui->IsMenuOpen(RE::LoadingMenu::MENU_NAME) &&
           player->Get3D(false);
}

ui::Worn ReadWorn() {
    ui::Worn worn;
    auto* player = RE::PlayerCharacter::GetSingleton();
    if (!InGame(player)) return worn;
    const auto& biped = player->GetBiped(false);
    if (!biped) return worn;
    worn.inGame = true;

    const Config cfg = ui::Edited();
    Config all = cfg;
    all.all.mode = CapeMode::Full;
    all.combos.clear();
    all.takeOverSMP = all.takeOverStatic = all.builtInCapes = true;
    std::vector<detect::CloakGroup> groups;
    detect::FindCloaks(player, all, groups);

    using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
    constexpr int kBody = int(RE::BIPED_OBJECT::kBody);
    std::unordered_set<const RE::TESForm*> seen;
    for (int slot = 0; slot < int(RE::BIPED_OBJECT::kEditorTotal); ++slot) {
        auto* form = biped->objects[slot].item;
        if (slot == kBody || !form || seen.contains(form)) continue;
        ui::WornCape cape;
        const auto name = Lower(form->GetName() ? form->GetName() : "");
        for (const auto& word : cfg.excludeItems)
            if (cape.excludedBy.empty() && !word.empty() && name.contains(word)) cape.excludedBy = word;
        if (cape.excludedBy.empty()) {
            if (!detect::IsCloakItem(form, slot, cfg)) continue;
        } else {
            const auto* armor = form->As<RE::TESObjectARMO>();
            if (!armor || !(armor->HasPartOf(Slot::kModChestPrimary) ||
                            HasCapeWord(name.c_str(), armor->HasPartOf(Slot::kModShoulder)))) continue;
        }
        seen.insert(form);
        cape.item = MakeItem(form);
        for (const auto& group : groups) {
            if (group.builtIn || group.item != form) continue;
            cape.usable = true;
            cape.ownPhysics = group.hasSMP;
        }
        worn.capes.push_back(std::move(cape));
    }

    auto* body = biped->objects[kBody].item;
    if (body && body->Is(RE::FormType::Armor) && player->GetWornArmor(Slot::kBody)) {
        worn.hasArmour = true;
        worn.armour = MakeItem(body);
    }
    for (const auto& group : groups) {
        if (!group.builtIn || !body) continue;
        ui::WornCape cape;
        cape.item = MakeItem(body);
        cape.builtIn = true;
        cape.layered = group.layered;
        cape.ownPhysics = group.hasSMP;
        cape.usable = true;
        worn.capes.push_back(std::move(cape));
    }
    return worn;
}

void ReadLists() {
    const Config cfg = ui::Edited();
    detect::ResetCaches();
    ui::Lists lists;
    std::string problem;
    if (auto* data = RE::TESDataHandler::GetSingleton()) {
        std::unordered_set<std::string> set;
        for (const auto& combo : cfg.combos) { set.insert(combo.cape); set.insert(combo.armour); }
        for (auto* armor : data->GetFormArray<RE::TESObjectARMO>()) {
            if (!armor) continue;
            auto* list = EligibleArmour(armor) ? &lists.armours : EligibleCape(armor, cfg) ? &lists.capes : nullptr;
            if (list && NamedAfterBase(armor)) continue;
            if (list) {
                if (auto item = MakeItem(armor); !item.key.empty()) list->push_back(std::move(item));
            } else if (!set.empty()) {
                const auto key = detect::ItemKey(armor);
                const char* name = armor->GetName();
                if (name && *name && !key.empty() && set.contains(key)) lists.names[key] = name;
            }
        }
        for (auto* list : {&lists.capes, &lists.armours})
            std::sort(list->begin(), list->end(), [](const auto& a, const auto& b) { return a.search < b.search; });
        if (lists.capes.empty() && lists.armours.empty()) problem = "No capes or armour found.";
    } else {
        problem = "The game has not loaded its items yet.";
    }
    spdlog::info("menu: {} capes and {} body armours listed", lists.capes.size(), lists.armours.size());
    ui::SetLists(std::move(lists), std::move(problem));
}

std::string PutOn(RE::PlayerCharacter* player, RE::ActorEquipManager* equip, RE::TESObjectARMO* armor) {
    const auto inventory = player->GetInventory([armor](RE::TESBoundObject& item) { return &item == armor; });
    const auto it = inventory.find(armor);
    const bool owned = it != inventory.end() && it->second.first > 0;
    if (owned && it->second.second && it->second.second->IsWorn()) return {};
    if (!owned) player->AddObjectToContainer(armor, nullptr, 1, nullptr);
    equip->EquipObject(player, armor);
    spdlog::info("menu: requested equip of '{}' [{:08X}], added {}", armor->GetName(), armor->GetFormID(), !owned);
    return std::format("{}{}", armor->GetName(), owned ? "" : " (added to your inventory)");
}

std::string Wear(RE::FormID capeId, RE::FormID armourId) {
    auto* player = RE::PlayerCharacter::GetSingleton();
    auto* equip = RE::ActorEquipManager::GetSingleton();
    if (!equip || !InGame(player) || player->IsDead()) return "Load a game first.";
    auto* cape = capeId ? RE::TESForm::LookupByID<RE::TESObjectARMO>(capeId) : nullptr;
    auto* armour = armourId ? RE::TESForm::LookupByID<RE::TESObjectARMO>(armourId) : nullptr;
    if (capeId && !EligibleCape(cape, ui::Edited())) return "This cape cannot be put on.";
    if (armourId && !EligibleArmour(armour)) return "This armour cannot be put on.";
    std::string done;
    if (armour) done = PutOn(player, equip, armour);
    else if (auto* worn = player->GetWornArmor(RE::BGSBipedObjectForm::BipedObjectSlot::kBody)) equip->UnequipObject(player, worn);
    if (cape) if (const auto more = PutOn(player, equip, cape); !more.empty()) done += (done.empty() ? "" : " and ") + more;
    return done.empty() ? "You wear it already." : "Put on " + done + ".";
}

template <class F>
bool OnGameThread(F f) {
    auto* tasks = SKSE::GetTaskInterface();
    if (!tasks) return false;
    tasks->AddTask(std::move(f));
    return true;
}

void OnWindow(int what) {
    if (what == 2) ui::Closed();
}

}

void ConfigureEquipment(bool loading) {
    const auto& cfg=Cfg();
    g_playerCloaks.configure(!loading && cfg.enabled && cfg.player && cfg.oneCloakAtATime);
}

void MoveRulesToBaseItems() {
    auto* data = RE::TESDataHandler::GetSingleton();
    if (!data) return;
    auto& cfg = Cfg();
    bool changed = false;
    std::vector<Combo> moved;
    for (auto combo : cfg.combos) {
        for (auto* key : {&combo.cape, &combo.armour}) {
            const auto bar = key->find('|');
            std::uint32_t local = 0;
            if (bar == std::string::npos || std::from_chars(key->data(), key->data() + bar, local, 16).ec != std::errc{}) continue;
            const auto base = detect::ItemKey(data->LookupForm(local, std::string_view(*key).substr(bar + 1)));
            if (base.empty() || base == *key) continue;
            *key = base;
            changed = true;
        }
        if (std::none_of(moved.begin(), moved.end(), [&](const Combo& m) { return m.cape == combo.cape && m.armour == combo.armour; }))
            moved.push_back(std::move(combo));
    }
    cfg.combos = std::move(moved);
    if (!changed) return;
    ui::UseRules(cfg);
    spdlog::info("menu: settings for enchanted versions now go by their base item");
}

void RegisterEquipment() {
    MoveRulesToBaseItems();
    if (auto* source=RE::ScriptEventSourceHolder::GetSingleton())
        source->AddEventSink<RE::TESEquipEvent>(&g_playerCloaks);
    ConfigureEquipment(false);
}

void Register() {
    static HMODULE framework = ::GetModuleHandleA("SKSEMenuFramework.dll");
    if (!framework) {
        spdlog::info("menu: SKSEMenuFramework.dll not loaded (no settings menu)");
        return;
    }
    const auto find = [](const char* name) { return reinterpret_cast<void*>(::GetProcAddress(framework, name)); };
    const auto addPage = reinterpret_cast<void (*)(const char*, void (*)())>(find("AddSectionItem"));
    if (!ui::LoadApi(find) || !addPage) {
        spdlog::warn("menu: this SKSEMenuFramework.dll lacks needed functions (no settings menu)");
        return;
    }
    ui::Init(Cfg(), {
        .readWorn = [] { return OnGameThread([] { ui::SetWorn(ReadWorn()); }); },
        .readLists = [] { return OnGameThread([] { ReadLists(); }); },
        .wear = [](std::uint32_t cape, std::uint32_t armour) {
            return OnGameThread([cape, armour] { ui::SetWearResult(Wear(cape, armour)); });
        },
        .motionVectors = [] { return mvg::StatusText(); },
        .loadGuard = [] { return loadguard::StatusText(); },
        .loadPreview = [](std::uint64_t ticket, std::uint32_t cape, bool builtIn, std::uint32_t armour, bool fitted) {
            return OnGameThread([=] { preview::Load(ticket, cape, builtIn, armour, fitted, ui::Edited()); });
        },
        .paint = &preview::Paint,
    });
    if (const auto onEvent = reinterpret_cast<std::int64_t (*)(void (*)(int))>(find("RegisterEvent"))) onEvent(&OnWindow);
    for (const auto& page : ui::kPages) addPage(page.path, page.render);
    spdlog::info("menu: {} pages added (Mod Control Panel > Dynamic Cloaks)", std::size(ui::kPages));
}

void PushStats(const LiveStats& s) { ui::SetStats(s); }

bool PollConfig(Config& out) { return ui::Poll(out); }

}
