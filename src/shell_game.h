// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "config.h"
#include "cloth_sim.h"
#include "torso_shell.h"

#include <cstdint>
#include <memory>
#include <string>

namespace dcp::shell {
struct ActorShell;
struct ActorShellDeleter { void operator()(ActorShell* a) const; };
using ActorShellPtr = std::unique_ptr<ActorShell, ActorShellDeleter>;

void Maintain(ActorShellPtr& a, RE::Actor* actor, bool on, const Config& cfg, const std::string& label, bool rest = false);

void MeasureNow(ActorShellPtr& a, RE::Actor* actor, const Config& cfg, const std::string& label, bool first);

std::shared_ptr<const dc::ArmourSurface> RestArmour(const ActorShell* a, bool& soon);

std::shared_ptr<const dc::TorsoShell> Current(const ActorShell& a);

void LimbArmour(const ActorShell& a, float out[8]);

void FlapColliders(ActorShell& a, std::vector<dc::Capsule>& out);

void SnapshotArmour(const ActorShell& a, dc::FrameInput& in);

bool FillPose(ActorShell& a, dc::M34* bones, dc::OuterGearBox* gear, std::uint32_t& gearCount,
              dc::OuterGearBox* hip = nullptr, std::uint32_t* hipCount = nullptr);

void PlaceBackPair(ActorShell& a,dc::FrameInput& in,float maxOffset);

void ApplyClearances(ActorShell& a, const dc::GearClearance* clr, std::uint32_t count, float dt, bool enable,
                     float maxOffset);

void RestoreClearances(ActorShell& a);

const char* StateName(const ActorShell& a);

}
