// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "pch.h"
#include "menu.h"

#include "cloak_detect.h"
#include "cloak_layers.h"
#include <atomic>
#include "mv_game.h"

#include <string_view>

namespace dcp::menu {
namespace {
struct ImVec2 { float x = 0, y = 0; };
using FnAddSectionItem = void (*)(const char*, void (*)());
using FnSliderFloat = bool (*)(const char*, float*, float, float, const char*, int);
using FnSliderInt = bool (*)(const char*, int*, int, int, const char*, int);
using FnCheckbox = bool (*)(const char*, bool*);
using FnButton = bool (*)(const char*, ImVec2);
using FnCombo = bool (*)(const char*, int*, const char* const*, int, int);
struct ImGuiInputTextCallbackData;
using FnInputText = bool (*)(const char*, char*, std::size_t, int, int (*)(ImGuiInputTextCallbackData*), void*);
using FnText = void (*)(const char*, const char*);
using FnSeparatorText = void (*)(const char*);
using FnSameLine = void (*)(float, float);
using FnIsItemHovered = bool (*)(int);
using FnSetTooltip = void (*)(const char*, ...);

struct Api {
    FnSliderFloat sliderF = nullptr;
    FnSliderInt sliderI = nullptr;
    FnCheckbox checkbox = nullptr;
    FnButton button = nullptr;
    FnCombo combo = nullptr;
    FnInputText inputText = nullptr;
    FnText text = nullptr;
    FnSeparatorText sep = nullptr;
    FnSameLine sameLine = nullptr;
    FnIsItemHovered hovered = nullptr;
    FnSetTooltip tooltip = nullptr;
} g;

std::mutex g_mx;
Config g_edit;
bool g_changed = false;
bool g_reload = false;
std::string g_status;
LiveStats g_stats;

std::string Lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) if (c >= 'A' && c <= 'Z') c = char(c + ('a' - 'A'));
    return out;
}

struct CapeOption {
    RE::FormID id;
    std::string label, search, key;
};

struct CapePicker {
    std::vector<CapeOption> all;
    std::vector<const char*> labels;
    std::vector<RE::FormID> ids;
    char query[96]{};
    int selectedRow = 0;
    bool started = false;
    bool busy = false;
    std::string status;

    RE::FormID Selected() const { return std::size_t(selectedRow) < ids.size() ? ids[selectedRow] : 0; }

    void Filter() {
        const auto keep = Selected();
        const auto needle = Lower(query);
        labels.clear();
        ids.clear();
        selectedRow = 0;
        for (const auto& item : all) {
            if (item.search.find(needle) == std::string::npos) continue;
            if (item.id == keep) selectedRow = int(ids.size());
            labels.push_back(item.label.c_str());
            ids.push_back(item.id);
        }
    }
} g_capes;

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
    const auto matches = [shoulder](const char* text) {
        if (!text || !*text) return false;
        const auto s = Lower(text);
        return s.contains("cloak") || s.contains("cloack") || s.contains("cape") || s.contains("mantle") ||
               (shoulder && (s.contains("pelt") || s.contains("fur")));
    };
    if (matches(name) || matches(armor->GetFormEditorID())) return true;
    for (auto* addon : armor->armorAddons) {
        if (!addon || addon->IsDeleted()) continue;
        for (const auto& model : addon->bipedModels) if (matches(model.GetModel())) return true;
    }
    return false;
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

void CollectCapes() {
    Config cfg;
    {
        std::lock_guard lk(g_mx);
        cfg = g_edit;
    }
    std::vector<CapeOption> found;
    auto* data = RE::TESDataHandler::GetSingleton();
    if (data) {
        std::unordered_set<RE::FormID> seen;
        for (auto* armor : data->GetFormArray<RE::TESObjectARMO>()) {
            if (!EligibleCape(armor, cfg) || !seen.insert(armor->GetFormID()).second) continue;
            const auto* file = armor->GetFile(0);
            auto label = std::format("{} [{:08X}] {}", armor->GetName(), armor->GetFormID(),
                                     file ? file->GetFilename() : std::string_view{});
            found.push_back({armor->GetFormID(), label, Lower(label), detect::ItemKeyForBlacklist(armor)});
        }
        std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.search < b.search; });
    }
    std::lock_guard lk(g_mx);
    g_capes.all = std::move(found);
    g_capes.Filter();
    g_capes.status = !data ? "Load a game and refresh the list." :
                     g_capes.all.empty() ? "No playable cloaks found." : "";
    g_capes.busy = false;
}

std::string GiveCape(RE::FormID id) {
    auto* player = RE::PlayerCharacter::GetSingleton();
    auto* equip = RE::ActorEquipManager::GetSingleton();
    auto* ui = RE::UI::GetSingleton();
    if (!player || !equip || !ui || ui->IsMenuOpen(RE::MainMenu::MENU_NAME) ||
        ui->IsMenuOpen(RE::LoadingMenu::MENU_NAME) || !player->Get3D(false) || player->IsDead()) return "Load a game first.";
    auto* armor = RE::TESForm::LookupByID<RE::TESObjectARMO>(id);
    Config cfg;
    {
        std::lock_guard lk(g_mx);
        cfg = g_edit;
    }
    if (!EligibleCape(armor, cfg)) return "Cape unavailable. Refresh the list.";
    const auto inventory = player->GetInventory([armor](RE::TESBoundObject& item) { return &item == armor; });
    const auto it = inventory.find(armor);
    const bool owned = it != inventory.end() && it->second.first > 0;
    if (owned && it->second.second && it->second.second->IsWorn()) return std::format("Already wearing {}.", armor->GetName());
    if (!owned) player->AddObjectToContainer(armor, nullptr, 1, nullptr);
    equip->EquipObject(player, armor);
    spdlog::info("menu: requested equip of '{}' [{:08X}], added {}", armor->GetName(), id, !owned);
    return std::format("Equip requested for {}.", armor->GetName());
}

void Text(const std::string& s) { g.text(s.c_str(), nullptr); }
void Tip(const char* s) {
    if (g.hovered && g.tooltip && g.hovered(0)) g.tooltip("%s", s);
}
bool SliderF(const char* label, float* v, float lo, float hi, const char* fmt, const char* tip) {
    const bool c = g.sliderF(label, v, lo, hi, fmt, 0);
    Tip(tip);
    return c;
}
bool SliderI(const char* label, int* v, int lo, int hi, const char* tip) {
    if (!g.sliderI) return false;
    const bool c = g.sliderI(label, v, lo, hi, "%d", 0);
    Tip(tip);
    return c;
}

void RenderCapePicker() {
    auto& picker = g_capes;
    if (!picker.started || (!picker.busy && g.button("Refresh cape list", ImVec2{}))) {
        picker.started = true;
        if (auto* tasks = SKSE::GetTaskInterface()) {
            picker.busy = true;
            picker.status = "Reading installed capes...";
            tasks->AddTask([] { CollectCapes(); });
        } else {
            picker.status = "Game tasks unavailable.";
        }
    }
    if (!picker.busy && !picker.all.empty()) {
        if (g.inputText) {
            if (g.inputText("Find cape", picker.query, sizeof(picker.query), 0, nullptr, nullptr)) picker.Filter();
            Tip("Search by cape name, plugin or form ID.");
        }
        const int count = int(picker.ids.size());
        if (count == 0) {
            Text("No matches. Clear the search to see all capes.");
        } else {
            if (g.combo) {
                g.combo("Cape", &picker.selectedRow, picker.labels.data(), count, 12);
            } else {
                Text(picker.labels[picker.selectedRow]);
                if (g.button("Previous cape", ImVec2{})) picker.selectedRow = (picker.selectedRow + count - 1) % count;
                g.sameLine(0, -1);
                if (g.button("Next cape", ImVec2{})) picker.selectedRow = (picker.selectedRow + 1) % count;
            }
            if (g.button("Give and equip selected cape", ImVec2{})) {
                if (auto* tasks = SKSE::GetTaskInterface()) {
                    picker.busy = true;
                    picker.status = "Equipping cape...";
                    tasks->AddTask([id = picker.Selected()] {
                        auto message = GiveCape(id);
                        std::lock_guard lk(g_mx);
                        g_capes.status = std::move(message);
                        g_capes.busy = false;
                    });
                } else {
                    picker.status = "Game tasks unavailable.";
                }
            }
            Tip("Equip the selected cape. Add one only if you do not own it.");
            g.sameLine(0, -1);
            Text(std::format("{} of {}", picker.selectedRow + 1, count));
        }
    }
    if (!picker.status.empty()) Text(picker.status);
}

std::string g_blacklistStatus;

void SaveBlacklist() {
    g_changed = true;

    Config disk;
    LoadConfig(disk);
    disk.blacklist = g_edit.blacklist;
    disk.excludeItemsRaw = g_edit.excludeItemsRaw;
    RebuildFilters(disk);
    g_blacklistStatus = SaveConfig(disk) ? "Blacklist saved." : "Applied for this session. INI save failed.";
}

bool AddToBlacklist(const std::string& key) {
    auto& list = g_edit.blacklist;
    if (key.empty()) {
        g_blacklistStatus = "No unique worn item. Choose a cape from the list.";
    } else if (std::find(list.begin(), list.end(), key) != list.end()) {
        g_blacklistStatus = "Already blacklisted.";
    } else {
        list.push_back(key);
        SaveBlacklist();
        return true;
    }
    return false;
}

std::string WornCapeKey(const std::string& label) {
    auto* player = RE::PlayerCharacter::GetSingleton();
    if (!player || !player->Get3D(false)) return {};
    const auto& biped = player->GetBiped(false);
    if (!biped) return {};
    std::vector<detect::CloakGroup> groups;
    detect::FindCloaks(player, Cfg(), groups);
    const detect::CloakGroup* match = nullptr;
    for (const auto& group : groups) {
        if (group.label != label) continue;
        if (match) return {};
        match = &group;
    }
    return match ? detect::ItemKeyForBlacklist(biped->objects[match->bipedSlot].item) : std::string{};
}

void RenderBlacklist() {
    auto& list = g_edit.blacklist;
    auto& picker = g_capes;
    g.sep("Cloak blacklist");
    Text("Skip Dynamic Cloaks physics for these items on the player and NPCs.");
    if (!picker.busy && picker.Selected()) {
        const auto selected = std::find_if(picker.all.begin(), picker.all.end(),
            [&](const auto& row) { return row.id == picker.Selected(); });
        if (selected != picker.all.end() && !selected->key.empty()) {
            const auto found = std::find(list.begin(), list.end(), selected->key);
            if (found == list.end()) {
                if (g.button("Blacklist selected cape", ImVec2{})) AddToBlacklist(selected->key);
            } else if (g.button("Unblock selected cape", ImVec2{})) {
                list.erase(found);
                SaveBlacklist();
            }
            Tip("Use the cape picker above. This saves the settings without changing equipment.");
        }
    }
    if (!picker.busy && !g_stats.playerCloak.empty()) {
        if (g.button("Blacklist worn cape", ImVec2{})) {
            if (auto* tasks = SKSE::GetTaskInterface()) {
                picker.busy = true;
                tasks->AddTask([label = g_stats.playerCloak] {
                    const auto key = WornCapeKey(label);
                    std::lock_guard lk(g_mx);

                    if (AddToBlacklist(key) && g_stats.playerCloak == label) g_stats.playerCloak.clear();
                    g_capes.busy = false;
                });
            } else g_blacklistStatus = "Game tasks unavailable.";
        }
        g.sameLine(0, -1);
        Text(g_stats.playerCloak);
    }
    if (list.empty() && g_edit.excludeItems.empty()) Text("No blacklisted items.");
    for (std::size_t i = 0; i < list.size(); ++i) {
        if (g.button(std::format("Remove##blocked{}", i).c_str(), ImVec2{})) {
            list.erase(list.begin() + i);
            SaveBlacklist();
            break;
        }
        g.sameLine(0, -1);
        const auto item = std::find_if(picker.all.begin(), picker.all.end(),
            [&](const auto& row) { return row.key == list[i]; });
        Text(item == picker.all.end() ? list[i] : item->label);
    }
    if (!g_edit.excludeItems.empty()) Text("Partial names from sExcludeItems");
    for (std::size_t i = 0; i < g_edit.excludeItems.size(); ++i) {
        if (g.button(std::format("Remove##pattern{}", i).c_str(), ImVec2{})) {
            RemoveExcludedName(g_edit, g_edit.excludeItems[i]);
            SaveBlacklist();
            if (!picker.busy) picker.started = false;
            break;
        }
        g.sameLine(0, -1);
        Text(g_edit.excludeItems[i]);
    }
    if (!g_blacklistStatus.empty()) Text(g_blacklistStatus);
}

void Render() {
    std::lock_guard lk(g_mx);
    Config& c = g_edit;
    dc::SimParams& p = c.sim;
    bool ch = false;

    Text(std::format("Active actors: {}  cloaks: {}  solver: {:.2f} ms/frame  main thread: {:.2f} ms/frame  paused out of view: {}",
                     g_stats.actors, g_stats.cloaks, g_stats.stepMs, g_stats.mainMs, g_stats.paused));
    if (!g_stats.playerCloak.empty()) {
        Text(std::format("Player: {}  shell: {}  outer gear: {}  sandwiched verts: {}",
                         g_stats.playerCloak, g_stats.shellState, g_stats.playerOuterGear, g_stats.playerSandwiched));
    } else {
        Text("Player: no cloak/cape equipped (or filtered out).");
    }
    Text(std::format("Wind: {:.0f} u/s  wet: {:.0f}%  sky: {:.0f}%  fire heat: {:.0f}%  render hook: {}",
                     g_stats.windSpeed, g_stats.playerWetness * 100.0f, g_stats.skyExposure * 100.0f,
                     g_stats.fireHeat * 100.0f, g_stats.renderStatus));

    RenderCapePicker();
    if (g.checkbox("One cloak at a time", &c.oneCloakAtATime)) ch = true;
    Tip("Player only. Equipping a cape in slot 46 or a pelt cloak in slot 57 takes off the other. Both stay in your inventory.");

    RenderBlacklist();
    g.sep("General");
    if (g.checkbox("Enabled", &c.enabled)) ch = true;
    Tip("Off restores all cloaks to their original buffers, FSMP bones, and gear positions.");
    g.sameLine(0, -1);
    if (g.checkbox("Worker thread", &c.async)) ch = true;
    Tip("Run cloth simulation on a background thread.");

    if (g.checkbox("Take over SMP cloaks", &c.takeOverSMP)) ch = true;
    Tip("Replace FSMP physics on cloaks with Dynamic Cloaks.");
    g.sameLine(0, -1);
    if (g.checkbox("Take over static cloaks", &c.takeOverStatic)) ch = true;
    Tip("Simulate non-SMP static cloaks and capes.");

    if (g.checkbox("Built-in armour capes", &c.builtInCapes)) ch = true;
    Tip("Detect cape shapes embedded inside body armour meshes (e.g. Imperial Officer cuirass).");
    g.sameLine(0, -1);
    if (g.checkbox("Live smooth normals", &c.liveNormals)) ch = true;
    Tip("Recompute normals and tangents as the cape folds.");

    g.sep("Fabric Presets");
    if (g.button("Default", ImVec2{})) { ApplyPreset(Preset::Default, p); ch = true; }
    Tip("The settings the mod ships with.");
    g.sameLine(0, -1);
    if (g.button("Heavy Wool", ImVec2{})) { ApplyPreset(Preset::HeavyWool, p); ch = true; }
    Tip("Firmer bend, heavier hang, calmer wind.");
    g.sameLine(0, -1);
    if (g.button("Imperial Linen", ImVec2{})) { ApplyPreset(Preset::ImperialLinen, p); ch = true; }
    Tip("Balanced drape and wind response.");
    g.sameLine(0, -1);
    if (g.button("Flowing Silk", ImVec2{})) { ApplyPreset(Preset::FlowingSilk, p); ch = true; }
    Tip("Soft bend, lively billowing and flutter.");

    g.sep("Motion");
    ch |= SliderF("Gravity", &p.gravity, 0.2f, 2.5f, "%.2f", "Cloth weight multiplier.");
    ch |= SliderF("Bend stiffness", &p.bendStiffness, 0.0f, 0.9f, "%.2f", "0 = silk, 0.35 = linen, 0.7 = wool. Fur pelts and layered cloaks keep at least 0.25.");
    ch |= SliderF("Damping", &p.damping, 0.4f, 10.0f, "%.1f", "Velocity damping in air. Fur pelts and layered cloaks keep at least 1.6.");
    ch |= SliderF("Inertia lag", &p.inertia, 0.0f, 1.0f, "%.2f", "How much the cloak swings on starts, stops, jumps and turns.");
    ch |= SliderF("Rest drape follow", &p.restFollow, 0.0f, 0.3f, "%.2f", "Light spring back toward rest drape.");
    ch |= SliderI("Max steps per frame", &p.substeps, 6, 16, "Solver steps are 1/300 s each. Below 300 / this value FPS the cloak runs slow.");
    ch |= SliderI("Iterations", &p.iterations, 1, 4, "Constraint and collision passes per step.");
    ch |= SliderF("Fur cloaks: extra weight", &p.furWeight, 0.0f, 1.0f, "%.2f",
                  "Fur and pelt cloaks hang heavier than capes: more weight, less lift and flutter. 0 = like a cape.");

    g.sep("Wind & Gusts");
    ch |= SliderF("Weather wind response", &p.windResponse, 0.0f, 4.0f, "%.2f", "Scale applied to Skyrim weather wind.");
    ch |= SliderF("Movement air", &p.moveWind, 0.0f, 2.0f, "%.2f", "Oncoming wind when running or riding.");
    ch |= SliderF("Flutter & gusts", &p.gustStrength, 0.0f, 2.5f, "%.2f", "Travelling ripple waves down the cape.");
    ch |= SliderF("Flutter frequency (Hz)", &p.gustFreq, 0.5f, 6.0f, "%.1f", "Wave speed in wind.");

    g.sep("Armour & Backpack/Weapon Sandwich");
    if (g.checkbox("Armour TorsoShell", &c.bodyShell)) ch = true;
    Tip("Bake per-actor collision shell from equipped armour meshes.");
    if (g.checkbox("Close cape holes", &c.closeCapeHoles)) ch = true;
    Tip("Join matching seams and fill small holes on the main cape panel. Leaves mesh files unchanged. Turn off to keep intentional cutouts.");
    if (g.checkbox("Use single-weight fits", &c.useSingleWeightFits)) ch = true;
    Tip("Switch off for automatic fitting on outfits saved at only one body weight. Fits saved at both weights still apply.");
    if (g.checkbox("Armour and belt edge checks", &p.faceContacts)) ch = true;
    Tip("Check for armour and belt gear between cloak vertices.");
    if (g.checkbox("Hide cloak inside neck and head", &p.hideCapeAtNeck)) ch = true;
    Tip("Off by default. Hide cloak triangles inside the moving neck or head. Requires Armour TorsoShell.");
    if (g.checkbox("Hide clipping armour faces", &p.hideClippingArmor)) ch = true;
    Tip("Off by default. Hide armour triangles as they cross the moving cloak. Requires Armour TorsoShell. Hand-painted Blender masks stay active even when this is off.");
    if (g.checkbox("Steady shoulders", &p.steadyShoulders)) ch = true;
    Tip("Keep wind below the shoulders and smooth the collar as you move. The hanging cloth still swings.");
    ch |= SliderF("Shoulder clamp height (units)", &p.shoulderClampHeight, dc::kClampMin, dc::kClampMax, "%.1f",
                  "With Steady shoulders on, raise the line to free more cloth. Lower it to hold more still. Zero restores the old height.");
    if (g.checkbox("Avoid shoulder spikes", &p.avoidShoulderSpikes)) ch = true;
    Tip("Draw the cloak towards the neck on the spiked side. Requires armour and belt edge checks.");
    ch |= SliderF("Armour clearance (units)", &p.bodyMargin, 0.0f, 4.0f, "%.2f", "Gap kept outside armour/body.");
    ch |= SliderF("Limb clearance (units)", &p.limbMargin, 0.0f, 4.0f, "%.2f", "Gap kept outside thighs, calves, and arms.");
    if (g.checkbox("Backpack / back-weapon sandwich", &p.outerGearSandwich)) ch = true;
    Tip("Push cape inward under backpacks, quivers, shields, and back weapons so it does not clip through them.");
    ch |= SliderF("Gear inner margin (units)", &p.gearMargin, 0.0f, 3.0f, "%.2f", "Clearance under backpacks and weapons.");
    ch |= SliderF("Strap friction", &p.gearFriction, 0.0f, 1.0f, "%.2f", "Hold cape steady where pinned under gear.");
    if (g.checkbox("Auto clearance nudge on tight gear", &c.gearClearanceOffset)) ch = true;
    Tip("Gently offset tight backpacks/weapons outward when zero gap exists between armour and gear.");
    ch |= SliderF("Max gear nudge (units)", &p.gearMaxOffset, 0.0f, 16.0f, "%.2f", "Maximum outward offset for tight gear. Vanilla quivers sit inside bulky armour and need about 8, greatswords over Dragonplate about 14.");

    g.sep("Wet Cloaks");
    if (g.checkbox("Wet cloaks", &c.wetness)) ch = true;
    Tip("Rain and water soak a cloak. Soaked, it is heavier and stiffer, clings to the body and looks darker. It dries over time, faster near a fire. Off: cloaks stay dry.");
    ch |= SliderF("Stiffer when wet", &p.wetStiffen, 0.0f, 1.0f, "%.2f", "Added bending stiffness when soaked.");
    ch |= SliderF("Clings when wet", &p.wetStick, 0.0f, 1.0f, "%.2f", "How closely a soaked cloak hangs on the back and legs, and how much it sticks to them.");
    ch |= SliderF("Heavier when wet", &p.wetWeight, 0.0f, 1.5f, "%.2f", "Extra weight when soaked.");
    ch |= SliderF("Calmer in wind when wet", &p.wetWindDrag, 0.0f, 5.0f, "%.2f", "How much less a soaked cloak catches the wind.");
    if (g.checkbox("Wet look", &c.wetLook)) ch = true;
    Tip("A soaked cloak is drawn darker and glossier.");
    ch |= SliderF("Darker when wet", &c.wetDarken, 0.0f, 0.7f, "%.2f", "Share of its brightness a soaked cloak loses.");
    ch |= SliderF("Seconds to dry", &c.dryTime, 10.0f, 600.0f, "%.0f", "Time for a soaked cloak to dry out of the rain.");
    ch |= SliderF("Seconds to soak in rain", &c.rainSoakTime, 5.0f, 300.0f, "%.0f", "Time for heavy rain to soak a cloak.");
    ch |= SliderF("Underwater buoyancy", &p.buoyancy, 0.0f, 1.5f, "%.2f", "Upward float when submerged.");

    g.sep("NPCs");
    if (g.checkbox("Simulate NPC cloaks", &c.npcs)) ch = true;
    ch |= SliderI("Max active NPCs", &c.maxNPCs, 0, 32, "Maximum nearby NPCs simulated simultaneously.");
    ch |= SliderF("NPC range (units)", &c.npcDistance, 300.0f, 3500.0f, "%.0f", "Maximum distance from player.");
    ch |= SliderI("Full-rate NPCs", &c.npcFullRate, 0, 16, "Nearest NPCs stepped every frame; others half-rate.");

    g.sep("Performance");
    if (g.checkbox("Pause NPC cloaks out of view", &c.pauseOffscreenNPCs)) ch = true;
    Tip("An NPC's cloak keeps its shape while the NPC is out of view and moves again when it comes into view.");
    if (g.checkbox("Solve NPC capes on a second thread", &c.npcSolverThread)) ch = true;
    Tip("Off: NPC capes are solved on the game's main thread, as in 1.0.");
    if (g.checkbox("Solve the player's cape on a second thread", &c.playerSolverThread)) ch = true;
    Tip("Takes the cape's cost off the game's main thread (about 5 ms for a long Sons of Skyrim cloak). The cape is shown one frame later. Off: solved on the main thread and shown the same frame.");
    if (g.checkbox("Prepare cloaks in the background", &c.asyncAttach)) ch = true;
    Tip("A cloak that is put on is prepared on a background thread and moves a few frames later. Off: it is prepared at once, which can stutter.");

    g.sep("Rendering");
    if (g.checkbox("Motion vectors for TAA / DLSS / frame generation", &c.motionVectors)) ch = true;
    Tip("Writes the cloak's own motion into the game's motion vectors. Off: upscalers and frame generation move the cloak with the body only, and it looks a frame behind.");
    Text("State: " + dcp::mvg::StatusText());

    g.sep("Items");
    Text("Always moved: " + (c.includeItemsRaw.empty() ? std::string("(none)") : c.includeItemsRaw));
    Tip("Parts of item names. Edit sIncludeItems and sExcludeItems in DynamicCloaks.ini, then Reload INI.");

    g.sep("INI");
    if (g.button("Save to INI", ImVec2{})) {
        g_status = SaveConfig(c) ? "Saved DynamicCloaks.ini" : "Save failed";
    }
    g.sameLine(0, -1);
    if (g.button("Reload INI", ImVec2{})) {
        g_reload = true;
        g_status = "Reloading DynamicCloaks.ini...";
    }
    if (!g_status.empty()) Text(g_status);

    if (ch) g_changed = true;
}

}

void ConfigureEquipment(bool loading) {
    const auto& cfg=Cfg();
    g_playerCloaks.configure(!loading && cfg.enabled && cfg.player && cfg.oneCloakAtATime);
}

void RegisterEquipment() {
    if (auto* source=RE::ScriptEventSourceHolder::GetSingleton())
        source->AddEventSink<RE::TESEquipEvent>(&g_playerCloaks);
    ConfigureEquipment(false);
}

void Register() {
    HMODULE mod = ::GetModuleHandleA("SKSEMenuFramework.dll");
    if (!mod) {
        spdlog::info("menu: SKSEMenuFramework.dll not loaded (panel disabled)");
        return;
    }
    auto addItem = reinterpret_cast<FnAddSectionItem>(::GetProcAddress(mod, "AddSectionItem"));
    g.sliderF = reinterpret_cast<FnSliderFloat>(::GetProcAddress(mod, "igSliderFloat"));
    g.sliderI = reinterpret_cast<FnSliderInt>(::GetProcAddress(mod, "igSliderInt"));
    g.checkbox = reinterpret_cast<FnCheckbox>(::GetProcAddress(mod, "igCheckbox"));
    g.button = reinterpret_cast<FnButton>(::GetProcAddress(mod, "igButton"));
    g.combo = reinterpret_cast<FnCombo>(::GetProcAddress(mod, "igCombo_Str_arr"));
    g.inputText = reinterpret_cast<FnInputText>(::GetProcAddress(mod, "igInputText"));
    g.text = reinterpret_cast<FnText>(::GetProcAddress(mod, "igTextUnformatted"));
    g.sep = reinterpret_cast<FnSeparatorText>(::GetProcAddress(mod, "igSeparatorText"));
    g.sameLine = reinterpret_cast<FnSameLine>(::GetProcAddress(mod, "igSameLine"));
    g.hovered = reinterpret_cast<FnIsItemHovered>(::GetProcAddress(mod, "igIsItemHovered"));
    g.tooltip = reinterpret_cast<FnSetTooltip>(::GetProcAddress(mod, "igSetTooltip"));
    if (!addItem || !g.sliderF || !g.checkbox || !g.button || !g.text || !g.sep || !g.sameLine) {
        spdlog::warn("menu: SKSEMenuFramework exports missing (panel disabled)");
        return;
    }
    {
        std::lock_guard lk(g_mx);
        g_edit = Cfg();
    }
    addItem("Dynamic Cloaks/Settings", &Render);
    spdlog::info("menu: SKSEMenuFramework panel registered (Mod Control Panel > Dynamic Cloaks > Settings)");
}

void PushStats(const LiveStats& s) {
    std::lock_guard lk(g_mx);
    g_stats = s;
}

bool PollConfig(Config& out, bool& reloadRequested) {
    std::lock_guard lk(g_mx);
    reloadRequested = g_reload;
    if (g_reload) {
        g_reload = false;
        LoadConfig(out);
        g_edit = out;
        g_changed = false;
        g_blacklistStatus.clear();
        g_status = "Reloaded DynamicCloaks.ini";
        return true;
    }
    if (!g_changed) return false;
    out = g_edit;
    g_changed = false;
    return true;
}

}
