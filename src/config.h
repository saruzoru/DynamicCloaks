// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "cloth_sim.h"
#include "fitting.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace dcp {
enum class Preset : int {
    HeavyWool = 0,
    ImperialLinen = 1,
    FlowingSilk = 2,
    Default = 3,
};

enum class CapeMode : int { Full = 0, NoFit = 1, Off = 2 };

enum class HideMode : int { Nothing = 0, Spikes = 1, All = 2 };

struct Setup {
    CapeMode mode = CapeMode::NoFit;
    HideMode hide = HideMode::Nothing;
    dc::Fitting fit;
    bool hideCape = false;
    bool hideCollar = false;
    bool tuckUnder = false;
    dc::SimParams sim{};
    bool bodyShell = true;
    bool useSingleWeightFits = true;
    bool closeCapeHoles = false;
    int meshSubdivide = 0;
    bool gearClearanceOffset = true;
    bool wetLook = true;
    float wetDarken = 0.28f;
    float wetGlossBoost = 1.6f;
    bool operator==(const Setup&) const = default;
};

struct Combo {
    std::string cape, armour;
    Setup set;
    bool enabled = true;
    bool fromPreset = false;
    bool operator==(const Combo&) const = default;
};

struct NamedFitting {
    std::string name;
    dc::Fitting fit;
    bool fromPreset = false;
    bool operator==(const NamedFitting&) const = default;
};

struct Config {
    bool enabled = true;
    bool oneCloakAtATime = true;
    bool async = true;
    bool player = true;
    bool npcs = true;
    bool pausePlayerFirstPerson = true;
    bool pauseNPCFirstPerson = false;
    bool takeOverSMP = true;
    bool takeOverStatic = true;
    bool builtInCapes = true;
    bool liveNormals = true;
    bool logVerbose = false;

    dc::SimParams sim{};

    bool bodyShell = true;
    bool useSingleWeightFits = true;
    bool closeCapeHoles = false;
    int meshSubdivide = 0;
    float armourFallbackPad = 2.5f;
    bool gearClearanceOffset = true;
    bool worldPlanes = true;

    bool wetness = true;
    float rainSoakTime = 45.0f;
    float rainMaxWet = 0.90f;
    float dryTime = 120.0f;
    float fireDryBoost = 6.0f;
    bool wetLook = true;
    float wetDarken = 0.28f;
    int wetDarkenDepthTest = 1;
    float wetGlossBoost = 1.6f;

    int maxNPCs = 12;
    float npcDistance = 1600.0f;
    int npcFullRate = 4;

    bool pauseOffscreenNPCs = true;
    bool npcSolverThread = true;
    bool playerSolverThread = false;
    bool asyncAttach = true;

    bool motionVectors = true;
    bool hideSecondCopy = true;
    bool loadGuard = true;
    bool motionVectorDebug = false;

    std::string extraCapeShapesRaw = "cape,cloak,cloack,mantle,furcloak";

    std::string notCapeWordsRaw = "stormcloak";
    std::vector<std::string> notCapeWords;

    std::string furWordsRaw = "fur,pelt";
    std::vector<std::string> furWords;
    std::string excludeShapesRaw = "virtual,collision,body,torso,cuirass,pauldron,belt,satchel,buckle,clasp,brooch";
    std::string extraBackpackSlotsRaw = "47";
    std::string backpackKeywordsRaw = "backpack,knapsack,pack,rucksack,bedroll,satchel,bandolier";

    std::vector<std::string> extraCapeShapes;
    std::vector<std::string> excludeShapes;

    std::string includeItemsRaw;
    std::string excludeItemsRaw;
    std::vector<std::string> includeItems;
    std::vector<std::string> excludeItems;

    bool forceGlobal = false;
    Setup all;
    std::vector<Combo> combos;
    std::vector<NamedFitting> fittings;
    bool preview = true;
    std::vector<int> extraBackpackSlots;
    std::vector<std::string> backpackKeywords;
};

Config& Cfg();
std::string CloakKey(std::uint32_t runtimeID, std::string_view plugin, bool light);
const char* ModeWord(CapeMode mode);
const char* HideWord(HideMode hide);

const Combo* FindCombo(const Config& c, std::string_view cape, std::string_view armour);
void SetCombo(Config& c, const std::string& cape, const std::string& armour, const Setup& set);
void SetComboEnabled(Config& c, const std::string& cape, const std::string& armour, bool enabled);
void ClearCombo(Config& c, std::string_view cape, std::string_view armour);

enum class Level : int { Combo = 0, Cape = 1, Armour = 2, All = 3 };
const Setup& SetupFor(const Config& c, std::string_view cape, std::string_view armour, Level* from = nullptr);
const Setup& RawSetupFor(const Config& c, std::string_view cape, std::string_view armour, Level* from = nullptr);
void SyncGlobal(Config& c);
dc::SimParams EffectiveSim(const Config& c, const Setup& s);
bool AnyHide(const Config& c);
std::string FittingName(std::string_view typed);
void RemoveExcludedName(Config& c, std::string name);
std::filesystem::path IniPath();
std::filesystem::path PresetsDir();
std::string PresetFileName(std::string_view typed);
void RebuildFilters(Config& c);
void ApplyPreset(Preset preset, dc::SimParams& p);
bool LoadConfig(Config& c);
int LoadPresets(Config& c);
bool ExportPreset(const std::filesystem::path& path, const std::vector<Combo>& combos,
                  const std::vector<NamedFitting>& fittings);
std::string ConfigText(const Config& c);
bool SaveConfig(const Config& c);

}
