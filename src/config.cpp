// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "pch.h"
#include "config.h"

#include <cctype>
#include <cstdlib>
#include <format>
#include <sstream>

namespace dcp {
namespace {
Config g_cfg;

std::string Trim(std::string s) {
    auto isSp = [](unsigned char c) { return std::isspace(c) != 0; };
    while (!s.empty() && isSp(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
    while (!s.empty() && isSp(static_cast<unsigned char>(s.back()))) s.pop_back();
    return s;
}

std::string Lower(std::string s) {
    for (char& ch : s) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

std::vector<std::string> SplitWords(const std::string& raw) {
    std::vector<std::string> out;
    std::stringstream ss(raw);
    std::string item;
    while (std::getline(ss, item, ',')) {
        item = Lower(Trim(item));
        if (!item.empty()) out.push_back(std::move(item));
    }
    return out;
}

std::vector<int> SplitInts(const std::string& raw) {
    std::vector<int> out;
    for (const auto& w : SplitWords(raw)) {
        const int v = std::atoi(w.c_str());
        if (v >= 30 && v <= 61) out.push_back(v);
    }
    return out;
}

}

Config& Cfg() { return g_cfg; }

std::string CloakKey(std::uint32_t runtimeID, std::string_view plugin, bool light) {
    if (!runtimeID || runtimeID >= 0xFF000000u || plugin.empty()) return {};

    const auto local = runtimeID & (light ? 0xFFFu : 0xFFFFFFu);
    return Lower(std::format("{:06x}|{}", local, plugin));
}

std::filesystem::path IniPath() {
    return std::filesystem::path("Data") / "SKSE" / "Plugins" / "DynamicCloaks.ini";
}

void RebuildFilters(Config& c) {
    c.extraCapeShapes = SplitWords(c.extraCapeShapesRaw);
    c.notCapeWords = SplitWords(c.notCapeWordsRaw);
    c.furWords = SplitWords(c.furWordsRaw);
    c.excludeShapes = SplitWords(c.excludeShapesRaw);
    c.includeItems = SplitWords(c.includeItemsRaw);
    c.excludeItems = SplitWords(c.excludeItemsRaw);
    c.extraBackpackSlots = SplitInts(c.extraBackpackSlotsRaw);
    c.backpackKeywords = SplitWords(c.backpackKeywordsRaw);
}

void RemoveExcludedName(Config& c, std::string name) {
    std::stringstream names(c.excludeItemsRaw);
    std::string item;
    c.excludeItemsRaw.clear();
    while (std::getline(names, item, ',')) {
        item = Trim(item);
        if (item.empty() || Lower(item) == name) continue;
        if (!c.excludeItemsRaw.empty()) c.excludeItemsRaw += ',';
        c.excludeItemsRaw += item;
    }
    RebuildFilters(c);
}

void ApplyPreset(Preset preset, dc::SimParams& p) {
    switch (preset) {
    case Preset::Default: {
        const dc::SimParams d{};
        p.gravity = d.gravity;
        p.bendStiffness = d.bendStiffness;
        p.stretchStiffness = d.stretchStiffness;
        p.damping = d.damping;
        p.inertia = d.inertia;
        p.restFollow = d.restFollow;
        p.windResponse = d.windResponse;
        p.moveWind = d.moveWind;
        p.gustStrength = d.gustStrength;
        p.gustFreq = d.gustFreq;
        break;
    }
    case Preset::HeavyWool:
        p.gravity = 1.15f;
        p.bendStiffness = 0.55f;
        p.stretchStiffness = 0.98f;
        p.damping = 2.4f;
        p.inertia = 0.84f;
        p.restFollow = 0.0f;
        p.windResponse = 0.95f;
        p.moveWind = 0.45f;
        p.gustStrength = 0.35f;
        p.gustFreq = 1.6f;
        break;
    case Preset::ImperialLinen:
        p.gravity = 1.0f;
        p.bendStiffness = 0.25f;
        p.stretchStiffness = 0.96f;
        p.damping = 1.6f;
        p.inertia = 0.88f;
        p.restFollow = 0.0f;
        p.windResponse = 1.35f;
        p.moveWind = 0.60f;
        p.gustStrength = 0.55f;
        p.gustFreq = 2.0f;
        break;
    case Preset::FlowingSilk:
        p.gravity = 0.85f;
        p.bendStiffness = 0.10f;
        p.stretchStiffness = 0.95f;
        p.damping = 1.15f;
        p.inertia = 0.93f;
        p.restFollow = 0.0f;
        p.windResponse = 1.9f;
        p.moveWind = 0.80f;
        p.gustStrength = 0.90f;
        p.gustFreq = 2.6f;
        break;
    }
}

bool LoadConfig(Config& c) {
    c = Config{};
    RebuildFilters(c);
    std::ifstream f(IniPath());
    if (!f) return false;
    std::string line, sec;
    while (std::getline(f, line)) {
        if (auto p = line.find_first_of(";#"); p != std::string::npos &&
            (sec != "blacklist" || line.find('=') > p)) line.erase(p);
        line = Trim(line);
        if (line.empty()) continue;
        if (line.front() == '[' && line.back() == ']') {
            sec = Lower(Trim(line.substr(1, line.size() - 2)));
            continue;
        }
        const auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = Lower(Trim(line.substr(0, eq)));
        const std::string val = Trim(line.substr(eq + 1));
        auto asBool = [&]() { return val == "1" || Lower(val) == "true"; };
        auto asFloat = [&]() { return std::strtof(val.c_str(), nullptr); };
        auto asInt = [&]() { return std::atoi(val.c_str()); };

        if (sec == "general") {
            if (key == "benabled") c.enabled = asBool();
            else if (key == "bonecloakatatime") c.oneCloakAtATime = asBool();
            else if (key == "basync") c.async = asBool();
            else if (key == "bplayer") c.player = asBool();
            else if (key == "bnpcs") c.npcs = asBool();
            else if (key == "btakeoversmp") c.takeOverSMP = asBool();
            else if (key == "btakeoverstatic") c.takeOverStatic = asBool();
            else if (key == "bbuiltincapes") c.builtInCapes = asBool();
            else if (key == "blivenormals") c.liveNormals = asBool();
            else if (key == "blogverbose") c.logVerbose = asBool();
        } else if (sec == "motion") {
            if (key == "fgravity") c.sim.gravity = std::clamp(asFloat(), 0.1f, 3.0f);
            else if (key == "fbendstiffness") c.sim.bendStiffness = std::clamp(asFloat(), 0.0f, 0.9f);
            else if (key == "fstretchstiffness") c.sim.stretchStiffness = std::clamp(asFloat(), 0.2f, 1.0f);
            else if (key == "fdamping") c.sim.damping = std::clamp(asFloat(), 0.2f, 15.0f);
            else if (key == "finertia") c.sim.inertia = std::clamp(asFloat(), 0.0f, 1.0f);
            else if (key == "frestfollow") c.sim.restFollow = std::clamp(asFloat(), 0.0f, 0.5f);
            else if (key == "isubsteps") c.sim.substeps = std::clamp(asInt(), 6, 16);
            else if (key == "iiterations") c.sim.iterations = std::clamp(asInt(), 1, 4);
            else if (key == "ffurweight") c.sim.furWeight = std::clamp(asFloat(), 0.0f, 1.0f);
            else if (key == "ffadestart") c.sim.fadeStart = std::clamp(asFloat(), 100.0f, 5000.0f);
            else if (key == "ffadeend") c.sim.fadeEnd = std::clamp(asFloat(), 200.0f, 8000.0f);
        } else if (sec == "wind") {
            if (key == "fwindresponse") c.sim.windResponse = std::clamp(asFloat(), 0.0f, 5.0f);
            else if (key == "fmovewind") c.sim.moveWind = std::clamp(asFloat(), 0.0f, 3.0f);
            else if (key == "fguststrength") c.sim.gustStrength = std::clamp(asFloat(), 0.0f, 3.0f);
            else if (key == "fgustfreq") c.sim.gustFreq = std::clamp(asFloat(), 0.2f, 8.0f);
            else if (key == "fmaxairspeed") c.sim.maxAirSpeed = std::clamp(asFloat(), 50.0f, 1200.0f);
        } else if (sec == "collisions") {
            if (key == "bbodyshell") c.bodyShell = asBool();
            else if (key == "bclosecapeholes") c.closeCapeHoles = asBool();
            else if (key == "busesingleweightfits") c.useSingleWeightFits = asBool();
            else if (key == "bhidecapeatneck") c.sim.hideCapeAtNeck = asBool();
            else if (key == "bhideclippingarmor") c.sim.hideClippingArmor = asBool();
            else if (key == "bfacecontacts") c.sim.faceContacts = asBool();
            else if (key == "bsteadyshoulders") c.sim.steadyShoulders = asBool();
            else if (key == "fshoulderclampheight") c.sim.shoulderClampHeight = dc::clampHeight(asFloat());
            else if (key == "bavoidshoulderspikes") c.sim.avoidShoulderSpikes = asBool();
            else if (key == "fbodymargin") c.sim.bodyMargin = std::clamp(asFloat(), 0.0f, 5.0f);
            else if (key == "flimbmargin") c.sim.limbMargin = std::clamp(asFloat(), 0.0f, 5.0f);
            else if (key == "farmourfallbackpad") c.armourFallbackPad = std::clamp(asFloat(), 0.0f, 8.0f);
            else if (key == "boutergearsandwich") c.sim.outerGearSandwich = asBool();
            else if (key == "fgearmargin") c.sim.gearMargin = std::clamp(asFloat(), 0.0f, 4.0f);
            else if (key == "fgearfriction") c.sim.gearFriction = std::clamp(asFloat(), 0.0f, 1.0f);
            else if (key == "bgearclearanceoffset") c.gearClearanceOffset = asBool();
            else if (key == "fgearmaxoffset") c.sim.gearMaxOffset = std::clamp(asFloat(), 0.0f, 16.0f);
            else if (key == "bworldplanes") c.worldPlanes = asBool();
            else if (key == "fgroundmargin") c.sim.groundMargin = std::clamp(asFloat(), 0.0f, 6.0f);
        } else if (sec == "water") {
            if (key == "fbuoyancy") c.sim.buoyancy = std::clamp(asFloat(), 0.0f, 2.0f);
            else if (key == "fwaterdrag") c.sim.waterDrag = std::clamp(asFloat(), 0.5f, 20.0f);
        } else if (sec == "wetness") {
            if (key == "bwetness") c.wetness = asBool();
            else if (key == "frainsoaktime") c.rainSoakTime = std::clamp(asFloat(), 5.0f, 300.0f);
            else if (key == "frainmaxwet") c.rainMaxWet = std::clamp(asFloat(), 0.0f, 1.0f);
            else if (key == "fdrytime") c.dryTime = std::clamp(asFloat(), 10.0f, 600.0f);
            else if (key == "ffiredryboost") c.fireDryBoost = std::clamp(asFloat(), 1.0f, 20.0f);
            else if (key == "fwetweight") c.sim.wetWeight = std::clamp(asFloat(), 0.0f, 2.0f);
            else if (key == "fwetdamping") c.sim.wetDamping = std::clamp(asFloat(), 0.0f, 10.0f);
            else if (key == "fwetwinddrag") c.sim.wetWindDrag = std::clamp(asFloat(), 0.0f, 8.0f);
            else if (key == "fwetstick") c.sim.wetStick = std::clamp(asFloat(), 0.0f, 1.0f);
            else if (key == "fwetstiffen") c.sim.wetStiffen = std::clamp(asFloat(), 0.0f, 1.0f);
            else if (key == "fwetstickrange") c.sim.wetStickRange = std::clamp(asFloat(), 0.0f, 8.0f);
            else if (key == "bwetlook") c.wetLook = asBool();
            else if (key == "fwetdarken") c.wetDarken = std::clamp(asFloat(), 0.0f, 0.7f);
            else if (key == "iwetdarkendepthtest") c.wetDarkenDepthTest = asInt() == 4 ? 4 : 1;
            else if (key == "fwetglossboost") c.wetGlossBoost = std::clamp(asFloat(), 1.0f, 4.0f);
        } else if (sec == "hits") {
            if (key == "fhitresponse") c.sim.hitResponse = std::clamp(asFloat(), 0.0f, 3.0f);
        } else if (sec == "npcs") {
            if (key == "imaxnpcs") c.maxNPCs = std::clamp(asInt(), 0, 40);
            else if (key == "fnpcdistance") c.npcDistance = std::clamp(asFloat(), 200.0f, 4000.0f);
            else if (key == "inpcfullrate") c.npcFullRate = std::clamp(asInt(), 0, 20);
        } else if (sec == "performance") {
            if (key == "bpauseoffscreennpcs") c.pauseOffscreenNPCs = asBool();
            else if (key == "bnpcsolverthread") c.npcSolverThread = asBool();
            else if (key == "bplayersolverthread") c.playerSolverThread = asBool();
            else if (key == "basyncattach") c.asyncAttach = asBool();
        } else if (sec == "rendering") {
            if (key == "bmotionvectors") c.motionVectors = asBool();
            else if (key == "bmotionvectordebug") c.motionVectorDebug = asBool();
        } else if (sec == "blacklist" && key.starts_with("scloak")) {
            auto entry = Lower(val);

            for (const char* mark : {" ;", " #", "\t;", "\t#"})
                if (const auto at = entry.find(mark); at != std::string::npos) entry = Trim(entry.substr(0, at));
            if (entry.size() > 7 && entry.find('|') == 6 &&
                entry.find_first_not_of("0123456789abcdef") == 6 &&
                std::find(c.blacklist.begin(), c.blacklist.end(), entry) == c.blacklist.end())
                c.blacklist.push_back(std::move(entry));
        } else if (sec == "filter") {
            if (key == "sextracapeshapes") c.extraCapeShapesRaw = val;
            else if (key == "snotcapewords") c.notCapeWordsRaw = val;
            else if (key == "sfurwords") c.furWordsRaw = val;
            else if (key == "sexcludeshapes") c.excludeShapesRaw = val;
            else if (key == "sincludeitems") c.includeItemsRaw = val;
            else if (key == "sexcludeitems") c.excludeItemsRaw = val;
            else if (key == "sextrabackpackslots") c.extraBackpackSlotsRaw = val;
            else if (key == "sbackpackkeywords") c.backpackKeywordsRaw = val;
        }
    }
    RebuildFilters(c);
    return true;
}

bool SaveConfig(const Config& c) {
    std::error_code ec;
    std::filesystem::create_directories(IniPath().parent_path(), ec);
    std::ofstream f(IniPath(), std::ios::trunc);
    if (!f) return false;
    auto b = [](bool v) { return v ? 1 : 0; };
    f << "; Dynamic Cloaks settings\n\n"
      << "[General]\n"
      << "bEnabled = " << b(c.enabled) << "\n"
      << "bOneCloakAtATime = " << b(c.oneCloakAtATime) << "\n"
      << "bAsync = " << b(c.async) << "\n"
      << "bPlayer = " << b(c.player) << "\n"
      << "bNPCs = " << b(c.npcs) << "\n"
      << "bTakeOverSMP = " << b(c.takeOverSMP) << "\n"
      << "bTakeOverStatic = " << b(c.takeOverStatic) << "\n"
      << "bBuiltInCapes = " << b(c.builtInCapes) << "\n"
      << "bLiveNormals = " << b(c.liveNormals) << "\n"
      << "bLogVerbose = " << b(c.logVerbose) << "\n\n"
      << "[Motion]\n"
      << "fGravity = " << c.sim.gravity << "\n"
      << "fBendStiffness = " << c.sim.bendStiffness << "\n"
      << "fStretchStiffness = " << c.sim.stretchStiffness << "\n"
      << "fDamping = " << c.sim.damping << "\n"
      << "fInertia = " << c.sim.inertia << "\n"
      << "fRestFollow = " << c.sim.restFollow << "\n"
      << "iSubsteps = " << c.sim.substeps << "\n"
      << "iIterations = " << c.sim.iterations << "\n"
      << "fFurWeight = " << c.sim.furWeight << "\n"
      << "fFadeStart = " << c.sim.fadeStart << "\n"
      << "fFadeEnd = " << c.sim.fadeEnd << "\n\n"
      << "[Wind]\n"
      << "fWindResponse = " << c.sim.windResponse << "\n"
      << "fMoveWind = " << c.sim.moveWind << "\n"
      << "fGustStrength = " << c.sim.gustStrength << "\n"
      << "fGustFreq = " << c.sim.gustFreq << "\n"
      << "fMaxAirSpeed = " << c.sim.maxAirSpeed << "\n\n"
      << "[Collisions]\n"
      << "bBodyShell = " << b(c.bodyShell) << "\n"
      << "bHideCapeAtNeck = " << b(c.sim.hideCapeAtNeck) << "\n"
      << "bCloseCapeHoles = " << b(c.closeCapeHoles) << "\n"
      << "bUseSingleWeightFits = " << b(c.useSingleWeightFits) << "\n"
      << "bHideClippingArmor = " << b(c.sim.hideClippingArmor) << "\n"
      << "bFaceContacts = " << b(c.sim.faceContacts) << "\n"
      << "bSteadyShoulders = " << b(c.sim.steadyShoulders) << "\n"
      << "fShoulderClampHeight = " << dc::clampHeight(c.sim.shoulderClampHeight) << "\n"
      << "bAvoidShoulderSpikes = " << b(c.sim.avoidShoulderSpikes) << "\n"
      << "fBodyMargin = " << c.sim.bodyMargin << "\n"
      << "fLimbMargin = " << c.sim.limbMargin << "\n"
      << "fArmourFallbackPad = " << c.armourFallbackPad << "\n"
      << "bOuterGearSandwich = " << b(c.sim.outerGearSandwich) << "\n"
      << "fGearMargin = " << c.sim.gearMargin << "\n"
      << "fGearFriction = " << c.sim.gearFriction << "\n"
      << "bGearClearanceOffset = " << b(c.gearClearanceOffset) << "\n"
      << "fGearMaxOffset = " << c.sim.gearMaxOffset << "\n"
      << "bWorldPlanes = " << b(c.worldPlanes) << "\n"
      << "fGroundMargin = " << c.sim.groundMargin << "\n\n"
      << "[Water]\n"
      << "fBuoyancy = " << c.sim.buoyancy << "\n"
      << "fWaterDrag = " << c.sim.waterDrag << "\n\n"
      << "[Wetness]\n"
      << "bWetness = " << b(c.wetness) << "\n"
      << "fRainSoakTime = " << c.rainSoakTime << "\n"
      << "fRainMaxWet = " << c.rainMaxWet << "\n"
      << "fDryTime = " << c.dryTime << "\n"
      << "fFireDryBoost = " << c.fireDryBoost << "\n"
      << "fWetWeight = " << c.sim.wetWeight << "\n"
      << "fWetDamping = " << c.sim.wetDamping << "\n"
      << "fWetWindDrag = " << c.sim.wetWindDrag << "\n"
      << "fWetStick = " << c.sim.wetStick << "\n"
      << "fWetStiffen = " << c.sim.wetStiffen << "\n"
      << "fWetStickRange = " << c.sim.wetStickRange << "\n"
      << "bWetLook = " << b(c.wetLook) << "\n"
      << "fWetDarken = " << c.wetDarken << "\n"
      << "iWetDarkenDepthTest = " << c.wetDarkenDepthTest << "\n"
      << "fWetGlossBoost = " << c.wetGlossBoost << "\n\n"
      << "[Hits]\n"
      << "fHitResponse = " << c.sim.hitResponse << "\n\n"
      << "[NPCs]\n"
      << "iMaxNPCs = " << c.maxNPCs << "\n"
      << "fNPCDistance = " << c.npcDistance << "\n"
      << "iNPCFullRate = " << c.npcFullRate << "\n\n"
      << "[Performance]\n"
      << "; NPC cloaks out of view keep their shape and are not simulated\n"
      << "bPauseOffscreenNPCs = " << b(c.pauseOffscreenNPCs) << "\n"
      << "; NPC capes are solved on the NPC solver thread (0 = on the game's main thread, as in 1.0)\n"
      << "bNPCSolverThread = " << b(c.npcSolverThread) << "\n"
      << "; The player's cape is solved on its own thread and shown one frame later (0 = on the game's main thread)\n"
      << "bPlayerSolverThread = " << b(c.playerSolverThread) << "\n"
      << "; Cloak meshes are prepared on a background thread (0 = when the cloak is put on)\n"
      << "bAsyncAttach = " << b(c.asyncAttach) << "\n\n"
      << "[Rendering]\n"
      << "; The cloak's own motion is written into the motion-vector target, so TAA, DLSS and frame generation move it\n"
      << "; with the cloth (0 = they move it with the body only: the cloak looks a frame behind with frame generation)\n"
      << "bMotionVectors = " << b(c.motionVectors) << "\n"
      << "; Test only: a constant vector instead, the covered pixels smear\n"
      << "bMotionVectorDebug = " << b(c.motionVectorDebug) << "\n\n"
      << "[Filter]\n"
      << "sExtraCapeShapes = " << c.extraCapeShapesRaw << "\n"
      << "; Taken out of a shape name before the words above are looked for (the guard and Stormcloak cuirass is named StormCloak)\n"
      << "sNotCapeWords = " << c.notCapeWordsRaw << "\n"
      << "sFurWords = " << c.furWordsRaw << "\n"
      << "sExcludeShapes = " << c.excludeShapesRaw << "\n"
      << "; Worn items by name (parts of names, comma-separated, any case). sIncludeItems: always moved as a cloak.\n"
      << "; sExcludeItems: never moved. An item on both lists is not moved.\n"
      << "sIncludeItems = " << c.includeItemsRaw << "\n"
      << "sExcludeItems = " << c.excludeItemsRaw << "\n"
      << "sExtraBackpackSlots = " << c.extraBackpackSlotsRaw << "\n"
      << "sBackpackKeywords = " << c.backpackKeywordsRaw << "\n";
    if (!c.blacklist.empty()) {
        f << "\n[Blacklist]\n";
        for (std::size_t i = 0; i < c.blacklist.size(); ++i)
            f << "sCloak" << i + 1 << " = " << c.blacklist[i] << "\n";
    }
    return f.good();
}

}
