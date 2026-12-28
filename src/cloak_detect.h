// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "config.h"

#include <cstdint>
#include <string>
#include <vector>

namespace dcp::detect {
struct CloakGroup {
    std::string label;
    int bipedSlot = -1;
    bool builtIn = false;
    bool hasSMP = false;
    std::uint64_t sourceKey = 0;
    std::uint64_t key = 0;
    const RE::TESForm* item = nullptr;

    bool layered = false;

    Setup set;

    std::vector<RE::NiPointer<RE::BSTriShape>> shapes;
};

bool IsCloakSlot(int slot);
std::string ItemKey(const RE::TESForm* item);

bool IsCloakItem(RE::TESForm* item, int slot, const Config& cfg);
bool IsBackpackItem(RE::TESForm* item, int slot, const Config& cfg);
void ResetCaches();

bool IsCapeShapeName(const char* name, const Config& cfg);

bool IsFurCloak(const CloakGroup& group, const Config& cfg);
bool IsExcludedShapeName(const char* name, const Config& cfg);

void FindCloaks(RE::Actor* actor, const Config& cfg, std::vector<CloakGroup>& out);

bool ModelCape(RE::NiAVObject* model, bool builtIn, const Config& cfg, CloakGroup& out);

int HideSecondCopies(RE::Actor* actor, const Config& cfg);

}
