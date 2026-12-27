// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "config.h"
#include "math_types.h"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dcp::world {
void RegisterEvents();

void ResetCaches();

struct GlobalEnv {
    dc::V3 windWorld{};
    float windSpeed = 0.0f;
    bool raining = false;
    float rainIntensity = 0.0f;
    float skyExposure = 1.0f;
    float playerHeat = 0.0f;
    float timeSkipSeconds = 0.0f;
};

inline constexpr std::size_t kBodyBoneCount = 18;

struct ActorEnvCache {
    const void* root = nullptr;
    std::array<RE::NiPointer<RE::NiAVObject>, kBodyBoneCount> bones{};
    float wetness = 0.0f;
    float pendingWetSkip = 0.0f;
    float planeTimer = 99.0f;
    bool mountedPlanes = false;
    std::uint32_t planeRejects = 0;

    const RE::TESForm* armourItem = nullptr;
    float armourFactor = 0.0f;
    bool armourKnown = false;
    std::chrono::steady_clock::time_point armourAt{};
    dc::V3 lastPlanePos{};
    std::vector<dc::Plane> cachedPlanes;

    const void* mountRoot = nullptr;
    std::array<RE::NiPointer<RE::NiAVObject>, 6> mountBones{};
};

void UpdateGlobal(RE::PlayerCharacter* player, float dt, const Config& cfg, GlobalEnv& out);

float UpdateActorWetness(RE::Actor* actor, bool isPlayer, ActorEnvCache& cache, float dt,
                         float underwaterShare, const GlobalEnv& env, const Config& cfg);

void GatherBody(RE::Actor* actor, ActorEnvCache& cache, const Config& cfg, std::vector<dc::Capsule>& out,
                const float* legArmour = nullptr);

void GatherWorldPlanes(RE::Actor* actor, ActorEnvCache& cache, float dt, const Config& cfg, float torsoZ, std::vector<dc::Plane>& out);

float WaterZ(RE::Actor* actor);

dc::V3 TakeHitKick(RE::FormID actorID);

}
