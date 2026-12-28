// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "config.h"

#include <cstdint>
#include <string>
#include <vector>

namespace dcp::menu {
enum class CapeState { Starting, Moving, Still, Failed, Paused };

struct LiveCape {
    std::uint32_t item = 0;
    bool builtIn = false;
    CapeMode mode = CapeMode::NoFit;
    CapeState state = CapeState::Starting;
    std::string reason;
};

struct LiveStats {
    std::uint32_t actors = 0;
    std::uint32_t cloaks = 0;
    std::uint32_t moving = 0;
    std::vector<LiveCape> playerCapes;
    bool playerPausedInView = false;
    bool canDraw = true;
    std::string shellState = "none";
    std::uint32_t playerOuterGear = 0;
    std::uint32_t playerSandwiched = 0;
    float stepMs = 0.0f;
    float mainMs = 0.0f;
    std::uint32_t paused = 0;
    float windSpeed = 0.0f;
    float playerWetness = 0.0f;
    float skyExposure = 1.0f;
    float fireHeat = 0.0f;
    std::string renderStatus;
};

void Register();
void RegisterEquipment();
void ConfigureEquipment(bool loading);
void PushStats(const LiveStats& s);

bool PollConfig(Config& out);

}
