// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "cloth_sim.h"
#include "math_types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace dc {
struct GearLocal {
    V3 c;
    V3 ax[3];
    float h[3];
    int inAxis = 1, latA = 0, latB = 2;
    V3 nIn{};
    std::uint32_t tag = 0;
};

inline bool gearInnerY(const GearLocal& g, const V3& p, float pad, float feath, float& yInner, float& yOuter, float& w) {
    float tMin = -1e30f, tMax = 1e30f;
    const V3 rel{p.x - g.c.x, -g.c.y, p.z - g.c.z};
    for (int k = 0; k < 3; ++k) {
        const float ext = g.h[k] + pad + (k == g.inAxis ? 0.0f : feath);
        const float e0 = dot(rel, g.ax[k]), f = g.ax[k].y;
        if (std::fabs(f) < 1e-5f) {
            if (std::fabs(e0) > ext) return false;
            continue;
        }
        float t1 = (-ext - e0) / f, t2 = (ext - e0) / f;
        if (t1 > t2) std::swap(t1, t2);
        tMin = std::max(tMin, t1);
        tMax = std::min(tMax, t2);
    }
    if (!(tMin <= tMax) || tMax > 1e29f) return false;
    yInner = tMax;
    yOuter = tMin;
    const V3 q{p.x - g.c.x, yInner - g.c.y, p.z - g.c.z};
    w = 1.0f;
    for (int k = 0; k < 3; ++k) {
        if (k == g.inAxis) continue;
        const float u = std::fabs(dot(q, g.ax[k]));
        const float t = (g.h[k] + pad + feath - u) / std::max(feath, 1e-3f);
        w *= t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    }
    w = w * w * (3.0f - 2.0f * w);
    return w > 0.0f;
}

struct CapLocal {
    V3 a, b;
    float r = 0.0f;
    bool arm = false;
    bool leg = false;
    bool mount = false;
};

class RigSim {
public:

    bool init(const std::vector<V3>& restPos, const std::vector<int>& hierParent);

    void setDense(bool d, float spineZ = 0.0f) { dense_ = d; spineZ_ = spineZ; }
    float spineZ() const { return spineZ_; }
    void reset();

    void resync() { resync_ = true; }

    void step(float dt, const FrameInput& in, const SimParams& p, StepStats& stats);

    void pose(std::vector<M34>& out) const;

    const std::vector<GearLocal>& gearLocal() const { return gearLocal_; }

    const std::vector<CapLocal>& capsLocal() const { return capsLocal_; }

    std::size_t boneCount() const { return rest_.size(); }
    std::size_t freeCount() const { return freeCount_; }
    std::size_t chainCount() const { return rootCount_; }
    const std::vector<V3>& positions() const { return pos_; }
    const std::vector<V3>& velocities() const { return vel_; }
    const std::vector<V3>& restPositions() const { return rest_; }
    bool isFree(std::size_t i) const { return invMass_[i] > 0.0f; }

    void setGap(std::vector<float> gap);
    float farOut() const { return farOut_; }
    float rise() const { return std::max(rise_, free_); }

    void allowLift(bool on) { liftOk_ = on; }

private:
    struct Link { std::uint32_t a, b; float rest; };

    static constexpr int kHist = 8;

    bool init_ = false;
    bool dense_ = false;
    bool steadyShoulders_ = false;
    float spineZ_ = 0.0f;
    float clampZ_ = 0.0f;
    std::vector<V3> rest_;
    std::vector<int> parent_;
    std::vector<V3> anchor_;
    std::vector<float> parentLen_;
    std::vector<V3> standOff_;
    std::vector<V3> linkDir_;
    std::vector<float> bendMin_;
    std::vector<float> invMass_;
    std::vector<float> drop_;
    std::vector<float> sideHold_;
    std::vector<std::uint32_t> order_;
    std::vector<Link> side_;
    std::vector<Link> bend_;
    std::vector<Link> shear_;

    std::vector<int> child_, nbrL_, nbrR_;
    std::vector<V3> nrm_;
    std::size_t freeCount_ = 0, rootCount_ = 0;

    std::vector<V3> pos_, old_, vel_;

    std::vector<V3> shownVel_, stepStart_;
    std::vector<std::uint8_t> contact_;
    std::vector<V3> contactN_;
    std::vector<std::uint8_t> shellHint_;
    std::vector<GearLocal> gearLocal_;
    std::vector<CapLocal> capsLocal_;
    std::vector<float> holdW_, holdY_;
    float accum_ = 0.0f;
    float lieHold_ = 0.0f;
    std::vector<float> gap_;
    float farOut_ = 0.0f;
    float hipSlope_ = 0.0f;
    float rise_ = 0.0f;
    float free_ = 0.0f;
    float airTime_ = 0.0f;
    bool liftOk_ = true;

    bool hasPrev_ = false, hasVel_ = false, hasBob_ = false, lagged_ = true;
    bool resync_ = false;
    M34 prevRef_{};
    V3 histPos_[kHist]{}, histRot_[kHist]{};
    float histDt_[kHist]{};
    int histCount_ = 0;
    V3 velSmooth_{}, angSmooth_{}, bobPrev_{}, bobVel_{};
};

}
