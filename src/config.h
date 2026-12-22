// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "cloth_sim.h"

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

struct Config {
    bool enabled = true;
    bool oneCloakAtATime = true;
    bool async = true;
    bool player = true;
    bool npcs = true;
    bool takeOverSMP = true;
    bool takeOverStatic = true;
    bool builtInCapes = true;
    bool liveNormals = true;
    bool logVerbose = false;

    dc::SimParams sim{};

    bool bodyShell = true;
    bool useSingleWeightFits = true;
    bool closeCapeHoles = false;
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

    std::vector<std::string> blacklist;
    std::vector<int> extraBackpackSlots;
    std::vector<std::string> backpackKeywords;
};

Config& Cfg();
std::string CloakKey(std::uint32_t runtimeID, std::string_view plugin, bool light);
void RemoveExcludedName(Config& c, std::string name);
std::filesystem::path IniPath();
void RebuildFilters(Config& c);
void ApplyPreset(Preset preset, dc::SimParams& p);
bool LoadConfig(Config& c);
bool SaveConfig(const Config& c);

}
