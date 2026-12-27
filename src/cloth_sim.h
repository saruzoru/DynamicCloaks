// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "cloth_mesh.h"
#include "torso_shell.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

namespace dc {
inline float shoulderReferenceZ(const ClothMesh& mesh) {
    if (mesh.hasLiveSkin || mesh.zMax <= 40.0f) return 0.0f;
    return mesh.zMax >= 80.0f ? 92.0f : mesh.zMax - 22.0f;
}

inline constexpr float kClampDefault = 22.5f, kClampMin = 0.0f, kClampMax = 24.0f;

inline constexpr float kClampLow = -40.0f, kClampHigh = 34.0f;
inline float clampHeight(float height) {
    return std::isfinite(height) ? std::clamp(height, kClampLow, kClampHigh) : kClampDefault;
}

inline float shoulderMotion(float restZ) {
    const float t = std::clamp(-restZ * (1.0f / 16.0f), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

struct SimParams {
    float gravity = 0.9f;
    float bendStiffness = 0.0f;
    float stretchStiffness = 0.96f;
    float damping = 0.4f;
    float inertia = 1.0f;
    float restFollow = 0.0f;
    int substeps = 11;
    int iterations = 2;

    float windResponse = 1.35f;
    float moveWind = 0.60f;
    float gustStrength = 0.55f;
    float gustFreq = 2.0f;
    float maxAirSpeed = 420.0f;

    bool faceContacts = true;
    bool steadyShoulders = true;
    float shoulderClampHeight = kClampDefault;
    bool hideClippingArmor = false;
    bool hideCapeAtNeck = false;
    bool avoidShoulderSpikes = true;
    float bodyMargin = 0.9f;
    float limbMargin = 0.85f;
    bool outerGearSandwich = true;
    float gearMargin = 0.55f;
    float gearFriction = 0.75f;
    float gearMaxOffset = 14.0f;
    float groundMargin = 1.5f;

    float buoyancy = 0.45f;
    float waterDrag = 7.5f;

    float wetWeight = 0.65f;
    float wetDamping = 2.5f;
    float wetWindDrag = 2.2f;
    float wetStick = 0.55f;
    float wetStiffen = 0.5f;
    float wetStickRange = 2.5f;

    float hitResponse = 0.75f;
    float fadeStart = 1200.0f;
    float fadeEnd = 2200.0f;

    float furWeight = 0.5f;

    bool operator==(const SimParams&) const = default;
};

inline SimParams HeavierParams(const SimParams& p) {
    SimParams q = p;
    const float h = std::clamp(p.furWeight, 0.0f, 1.0f);
    q.gravity *= 1.0f + 0.4f * h;
    q.damping += 1.2f * h;
    q.windResponse *= 1.0f - 0.45f * h;
    q.moveWind *= 1.0f - 0.45f * h;
    q.gustStrength *= 1.0f - 0.55f * h;
    return q;
}

struct ArmourSurface;
struct FrameInput {
    bool manualFit = false;
    bool riding = false;
    bool reattaching = false;
    bool cutOnly = false;
    unsigned tuckSides = 0;
    std::shared_ptr<const ArmourSurface> armour;
    std::vector<M34> armourMats;
    M34 bindAlign{};
    bool hasBindAlign = false;
    M34 spine2World{};
    const M34* boneMats = nullptr;
    std::uint32_t boneMatCount = 0;
    bool hasShell = false;
    M34 shellBones[TorsoShell::kBones]{};
    std::shared_ptr<const TorsoShell> shell;
    std::vector<Capsule> capsules;
    std::vector<Plane> planes;
    OuterGearBox outerGear[kMaxOuterGear]{};
    std::uint32_t outerGearCount = 0;

    OuterGearBox hipGear[kMaxHipGear]{};
    std::uint32_t hipGearCount = 0;

    M34 rootWorld{};
    bool hasRoot = false;

    V3 windWorld{};
    V3 hitKick{};
    float waterZ = -1e30f;
    float wetness = 0.0f;
    float cameraDist = 0.0f;
    float simTime = 0.0f;
    bool inAir = false;
};

struct GearClearance {
    std::uint32_t tag = 0;
    float neededOutward = 0.0f;
    V3 outwardDir{};
};

constexpr float kCapeRoom = 1.5f;

template <class Gear>
inline float gearRoomNeeded(const TorsoShell& shell, const TorsoShell::Frame& f, const Gear& g, float gap, bool riding=false) {
    const int a = (g.inAxis + 1) % 3, b = (g.inAxis + 2) % 3;
    const V3 face = g.c + g.nIn * g.h[g.inAxis];
    float worst = -1e30f;
    for (int i = -1; i <= 1; ++i) {
        for (int j = -1; j <= 1; ++j) {
            const V3 pt = face + g.ax[a] * (0.8f * float(i) * g.h[a]) + g.ax[b] * (0.8f * float(j) * g.h[b]);
            if (riding && pt.z < -22.f) continue;
            TorsoShell::Q q{};
            std::uint8_t hint = 0;
            if (shell.query(f, pt, q, hint) && q.R > 0.0f) worst = std::max(worst, q.R + gap - q.r);
        }
    }
    return worst;
}

struct StepStats {
    std::uint32_t surfaceFaces = 0, collarHits = 0, settled = 0, skirtHits = 0, armourHits = 0, beltHits = 0, faceCapped = 0;
    std::uint32_t bandHeld = 0;
    float bandFar = 0.0f;
    bool faceBudgetHit = false;
    float maxStretch = 1.0f;
    float maxStretchCollar = 1.0f;
    float maxShellPush = 0.0f;
    float maxGearPush = 0.0f;
    float underwaterShare = 0.0f;
    std::uint32_t sandwichedVerts = 0;
    std::uint32_t shellVerts = 0;
    std::uint32_t limbVerts = 0;
    std::uint32_t groundVerts = 0;
    std::uint32_t hipVerts = 0;

    float heldShake = 0.0f;
    float heldShakeGear = 0.0f;
    float heldShakeArmour = 0.0f;
    float heldShakeLimb = 0.0f;
    float stepMs = 0.0f;

    float bodySpeed = 0.0f;
    float airSpeed = 0.0f;
    float hemOut = 0.0f;
    std::uint32_t clearanceCount = 0;
    GearClearance clearances[kMaxOuterGear]{};
};

class ClothSim {
public:
    bool init(const ClothMesh* mesh);
    void reset(const M34& spine2World);

    void hang(const M34& spine2World, const std::vector<V3>& off);

    void step(float dt, const FrameInput& in, const SimParams& p, StepStats& stats, const std::vector<float>* carried = nullptr);

    void resync() { resync_ = true; }

    void writeLocal(const M34& spine2World, float cameraDist, const SimParams& p,
                    std::vector<V3>& outProxyLocalPos, std::vector<V3>& outProxyLocalNorm) const;

    const std::vector<V3>& worldPos() const { return worldPos_; }
    const std::vector<V3>& bodyPos() const { return pos_; }
    const std::vector<V3>& bodyVel() const { return vel_; }
    bool initialized() const { return init_; }

private:
    static constexpr int kHist = 8;

    const ClothMesh* mesh_ = nullptr;
    bool init_ = false;
    bool hasPrev_ = false;
    bool resync_ = false;
    bool pinValid_ = false;
    bool hasVel_ = false;
    M34 prevRef_{};
    V3 histPos_[kHist]{};
    V3 histRot_[kHist]{};
    float histDt_[kHist]{};
    int histCount_ = 0;
    V3 velSmooth_{};
    V3 angSmooth_{};
    V3 prevAngVel_{};
    bool lagged_ = true;
    V3 bobPrev_{};
    V3 bobVel_{};
    bool hasBob_ = false;
    TorsoShell::Pose prevShellPose_{};
    std::uint32_t prevShellId_ = 0;
    float shellEase_ = 0.0f;
    float accum_ = 0.0f;

    std::vector<V3> pos_;
    std::vector<V3> prevStepPos_;
    std::vector<V3> oldPos_;
    std::vector<V3> vel_;
    std::vector<V3> worldPos_;
    std::vector<V3> aeroAcc_;
    std::vector<V3> norm_;
    float clampHeight_ = kClampLow - 1.0f;
    std::vector<float> shoulderMotion_, steadyMass_;
    std::vector<V3> pinPrev_;
    std::vector<V3> pinCur_;
    std::vector<Capsule> curCaps_;
    std::vector<Capsule> prevCaps_;
    std::vector<std::uint8_t> capUse_;
    std::vector<float> structLambda_;
    std::vector<float> bendLambda_;
    std::vector<std::uint8_t> shellHint_;
    std::vector<std::uint8_t> pinnedByGear_;
    std::vector<std::uint8_t> contactMask_;
    std::vector<V3> contactNorm_;
    std::vector<V3> contactVel_;
};

}
