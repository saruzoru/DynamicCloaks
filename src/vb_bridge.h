// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "cloak_detect.h"
#include "manual_fit.h"
#include "cloth_mesh.h"
#include "cloth_sim.h"
#include "rig_sim.h"
#include "sheet_sim.h"
#include "face_contact.h"
#include "vb_handoff.h"

#include <d3d11.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dcp::bridge {
RE::NiSkinPartition* CollisionPartition(RE::NiSkinPartition* part);
struct ShapeBridge;
struct AttachBuild;
struct ArmourCut;

struct CutFrame {
    std::shared_ptr<const dc::ArmourSurface> surface;
    std::vector<dc::V3> cape;
    std::vector<dc::M34> mats;
    dc::M34 toTorso{};
};

struct CloakInstance {
    std::vector<std::vector<dc::V3>> manualSkin;
    std::vector<std::vector<dc::V3>> fittedSkin;
    Setup setup;
    dc::SimParams jobParams{};
    dc::Fitting fit;
    HideMode hide = HideMode::Nothing;
    bool hideCape=false, tuckUnder=false;
    unsigned tuckSides=0;
    std::vector<fits::Mask> faceMasks;
    bool painted=false, liveMasks=false, refitSculpt=false;
    std::unordered_set<std::uintptr_t> rejectedMasks;
    std::vector<dc::V3> originalSkin;
    std::vector<dc::V3> authoredSkin;
    RE::NiPointer<RE::NiAVObject> maskBody;
    std::vector<std::unique_ptr<ShapeBridge>> maskedShapes;

    RE::NiPointer<RE::NiAVObject> cutBody;
    std::shared_ptr<ArmourCut> cut;
    std::vector<std::unique_ptr<ShapeBridge>> cutShapes;
    CutFrame cutFrame;
    std::vector<dc::V3> cutSkin;
    std::vector<float> collarZ;
    std::shared_ptr<const dc::ArmourSurface> cutRefused;
    std::unordered_set<std::uintptr_t> cutLeft;
    std::uint32_t cutIdle = 0, cutLost = 0, cutKept = 0;
    std::string label;
    std::uint64_t groupKey = 0;
    int bipedSlot = -1;
    bool builtIn = false;
    bool noFit = false;
    bool frozen = false;
    bool fur = false;
    bool linkedFur = false;
    bool layered = false;
    bool origHadSMP = false;
    bool ready = false;
    bool replaced = false;
    bool loose = false;
    std::uint64_t laidOn = 0;
    bool failed = false;
    std::string failReason;

    RE::NiPointer<RE::NiAVObject> spine2Node;
    dc::M34 refAlign{};
    dc::M34 invRefAlign{};

    std::shared_ptr<const dc::ClothMesh> mesh;
    dc::ClothMeshInfo meshInfo{};
    dc::ClothSim sim;

    bool rigMode = false;
    dc::RigSim rig;

    bool sheetMode = false;
    dc::SheetSim sheet;
    dc::FaceContact contact;
    bool wroteLiveCollar = false;

    std::vector<std::unique_ptr<ShapeBridge>> shapes;

    float wetLookApplied = -1.0f;
    bool filmOn = false;

    dc::StepStats lastStats{};

    std::shared_ptr<AttachBuild> build;
    bool meshShared = false;
    std::uint32_t actorId = 0;
    float readMs = 0.0f;

    std::vector<dc::M34> boneMats;

    std::uint32_t mvRetryTick = 0;

    ~CloakInstance();
    void ClearCrossings();
    void DropCut();
    void Detach();
};

struct AttachStatus {
    bool waitingReadback = false;
    bool failed = false;
    bool buildFailed = false;
    std::string reason;
};

enum class AttachState {
    Ready,
    Pending,
    Failed,
    Retry,
};

std::unique_ptr<CloakInstance> Attach(RE::Actor* actor, const detect::CloakGroup& group, const Config& cfg,
                                      AttachStatus& status, const dc::ArmourSurface* under = nullptr);

AttachState PollAttach(CloakInstance& inst, const Config& cfg, std::string& reason);

void ResyncCloak(CloakInstance& inst);

void ClearMeshCache();

void StepCloak(CloakInstance& inst, float dt, const dc::FrameInput& in, const dc::SimParams& p,
               dc::CapeLayer* capture=nullptr, const dc::CapeLayer* inner=nullptr);

bool LiveRefFrame(const CloakInstance& inst, dc::M34& outRefWorld);

std::uint32_t ShapeObjects(const CloakInstance& inst, const void** out, std::uint32_t max);

void FillBoneMats(const CloakInstance& inst, std::vector<dc::M34>& outMats);

void CheckRigidBones(CloakInstance& inst);

void UploadFrame(CloakInstance& inst, const dc::M34& refWorld, float cameraDist, const Config& cfg);

void UpdateWetLook(CloakInstance& inst, float wetness, const Config& cfg);

void PumpGraveyard(std::uint64_t frame);

void SetMidRender(bool on);

bool TakeCutCost(float& average, float& worst);

}
