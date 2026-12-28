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

inline void mergeGearHold(float home, float y, float w, float& hold, float& target) {
    if (!(w > 0.0f)) return;
    if (hold > 0.0f) {
        const float lift = std::max((target - home) * hold, (y - home) * w);
        hold = std::max(hold, w);
        target = home + lift / hold;
    } else {
        hold = w;
        target = std::max(home, y);
    }
}

struct CapLocal {
    V3 a, b;
    float r = 0.0f;
    bool arm = false;
    bool leg = false;
    bool mount = false;
};

struct HipBox {
    V3 c{};
    V3 ax[3]{};
    float lim[3]{};
};

inline bool pushOutHipBox(V3& x, const HipBox& hb, float maxStep, V3& outNorm) {
    const V3 rel = x - hb.c;
    float u[3];
    for (int k = 0; k < 3; ++k) {
        u[k] = dot(rel, hb.ax[k]);
        if (std::fabs(u[k]) >= hb.lim[k] * 1.2f) return false;
    }
    int L = 0;
    if (hb.lim[1] > hb.lim[L]) L = 1;
    if (hb.lim[2] > hb.lim[L]) L = 2;
    const int a = (L + 1) % 3, b = (L + 2) % 3;
    const float rx = std::max(hb.lim[a], 0.1f) * 1.15f;
    const float ry = std::max(hb.lim[b], 0.1f) * 1.15f;
    const float rCap = std::min(rx, ry);
    const float halfLen = std::max(0.0f, hb.lim[L] - rCap);
    const float da = u[a], db = u[b];
    const float dz = u[L] - std::clamp(u[L], -halfLen, halfLen);
    const float q2 = (da * da) / (rx * rx) + (db * db) / (ry * ry) + (dz * dz) / (rCap * rCap);
    if (q2 >= 1.0f) return false;

    const V3 outRad = unitOr({hb.c.x, std::min(hb.c.y, -2.0f), 0.0f}, {0.0f, -1.0f, 0.0f});
    const V3 g = hb.ax[a] * (da / (rx * rx)) + hb.ax[b] * (db / (ry * ry)) + hb.ax[L] * (dz / (rCap * rCap));
    const float gl = len(g);
    V3 dir = outRad;
    if (gl > 1e-5f) {
        const float gd = dot(g, outRad);
        const float bias = std::max(0.0f, 0.35f * gl - gd) + 0.15f * gl;
        dir = unitOr(g + outRad * bias, outRad);
    }
    const float dA = dot(dir, hb.ax[a]);
    const float dB = dot(dir, hb.ax[b]);
    const float dL = dot(dir, hb.ax[L]);
    const float capW = std::clamp(std::fabs(dz) / std::max(rCap * 0.25f, 1e-4f), 0.0f, 1.0f);
    const float A = (dA * dA) / (rx * rx) + (dB * dB) / (ry * ry) + capW * (dL * dL) / (rCap * rCap);
    if (A < 1e-8f) return false;
    const float B = (da * dA) / (rx * rx) + (db * dB) / (ry * ry) + capW * (dz * dL) / (rCap * rCap);
    const float disc = std::max(0.0f, B * B - A * (q2 - 1.0f));
    const float pen = (-B + std::sqrt(disc)) / A;
    if (!(pen > 0.0f)) return false;
    const float mv = std::min(pen, maxStep);
    x += dir * mv;
    outNorm = dir;
    return mv > 0.0f;
}

struct HipCapsule {
    V3 a{};
    V3 b{};
    float rXZ = 0.0f;
    float rY = 0.0f;
    float rApron = 0.0f;
};

inline std::uint32_t buildHipCapsules(const OuterGearBox* hipGear, std::uint32_t count,
                                      const M34& invRef, float invS, float pad, float apronWidth,
                                      HipCapsule* out, std::uint32_t maxOut) {
    std::uint32_t n = 0;
    const std::uint32_t lim = std::min(count, maxOut);
    for (std::uint32_t g = 0; g < lim; ++g) {
        const OuterGearBox& hb = hipGear[g];
        const V3 c = invRef.point(hb.c);
        if (!finite(c)) continue;
        V3 ax[3];
        float h[3];
        ax[0] = unitOr(invRef.vec(hb.ax[0]), {1.0f, 0.0f, 0.0f});
        ax[1] = unitOr(invRef.vec(hb.ax[1]), {0.0f, 1.0f, 0.0f});
        ax[2] = unitOr(invRef.vec(hb.ax[2]), {0.0f, 0.0f, 1.0f});
        h[0] = std::max(hb.half.x * invS, 0.25f * invS);
        h[1] = std::max(hb.half.y * invS, 0.25f * invS);
        h[2] = std::max(hb.half.z * invS, 0.25f * invS);

        int L = 0;
        if (h[1] > h[L]) L = 1;
        if (h[2] > h[L]) L = 2;
        const int t0 = (L + 1) % 3;
        const int t1 = (L + 2) % 3;

        const float segHalf = h[L] + 0.5f * invS;
        const V3 a = c - ax[L] * segHalf;
        const V3 b = c + ax[L] * segHalf;

        const float extXZ = std::hypot(ax[t0].x, ax[t0].z) * h[t0] + std::hypot(ax[t1].x, ax[t1].z) * h[t1];
        const float rXZ = std::clamp(extXZ, 0.8f * invS, 7.0f * invS) + pad;

        const float extY = std::fabs(ax[t0].y) * h[t0] + std::fabs(ax[t1].y) * h[t1];
        const float abXZ = std::hypot(b.x - a.x, b.z - a.z);
        const float tiltExtra = std::fabs(b.y - a.y) * std::min(0.25f, rXZ / std::max(abXZ, 1e-3f)) * 0.5f;
        const float rY = std::max(extY, std::min(h[t0], h[t1])) + pad + tiltExtra;

        out[n++] = {a, b, rXZ, rY, rXZ + apronWidth};
    }
    return n;
}

inline bool drapeOverHipCapsule(const V3& x, const V3& rest, const HipCapsule& hc, float invS,
                                float& outLiftY, float& outCoreY, float& outPushX) {
    outLiftY = 0.0f;
    outCoreY = 0.0f;
    outPushX = 0.0f;
    if (rest.y >= 1.5f * invS) return false;

    const float abx = hc.b.x - hc.a.x;
    const float abz = hc.b.z - hc.a.z;
    const float ab2 = abx * abx + abz * abz;
    V3 Q{};
    if (ab2 > 1e-4f) {
        const float s = std::clamp(((x.x - hc.a.x) * abx + (x.z - hc.a.z) * abz) / ab2, 0.0f, 1.0f);
        Q = hc.a + (hc.b - hc.a) * s;
    } else {
        Q = hc.b.y < hc.a.y ? hc.b : hc.a;
    }

    const float dx = x.x - Q.x;
    const float dz = x.z - Q.z;
    const float dXZ = std::hypot(dx, dz);
    if (dXZ >= hc.rApron + 6.0f * invS) return false;
    if (Q.y < x.y - 26.0f * invS) return false;

    const float yCrown = Q.y - hc.rY;
    if (x.y <= yCrown) return false;

    const float maxDrape = 18.0f * invS;
    const float edgeLift = std::min(std::max(0.0f, x.y - (Q.y - hc.rY * 0.82f)), maxDrape);
    const float effApron = hc.rApron + 0.45f * std::min(edgeLift, 12.0f * invS);
    if (dXZ >= effApron) return false;

    if (dXZ <= hc.rXZ) {
        const float u = dXZ / std::max(hc.rXZ, 1e-3f);
        const float crown = 1.0f - 0.18f * u * u;
        const float lift = std::min(std::max(0.0f, x.y - (Q.y - hc.rY * crown)), maxDrape);
        if (!(lift > 0.0f)) return false;
        outLiftY = lift;
        const float coreR = hc.rXZ * 0.75f;
        float coreW = 1.0f;
        if (dXZ > coreR) {
            const float cs = std::clamp((dXZ - coreR) / std::max(hc.rXZ - coreR, 1e-3f), 0.0f, 1.0f);
            coreW = (1.0f - cs) * (1.0f - cs) * (1.0f + 2.0f * cs);
        }
        outCoreY = lift * coreW;
    } else {
        const float t = (dXZ - hc.rXZ) / std::max(effApron - hc.rXZ, 1e-3f);
        const float w = (1.0f - t) * (1.0f - t) * (1.0f + 2.0f * t);
        const float lift = edgeLift * w;
        if (!(lift > 1e-4f)) return false;
        outLiftY = lift;
        outCoreY = 0.0f;
    }

    if (dXZ > 0.1f * invS) {
        const float sideW = std::sin(std::clamp(dXZ / std::max(effApron, 1e-3f), 0.0f, 1.0f) * 3.14159265f);
        outPushX = (dx / dXZ) * (0.24f * std::min(outLiftY, 4.0f * invS) * sideW);
    }
    return true;
}

class RigSim {
public:

    bool init(const std::vector<V3>& restPos, const std::vector<int>& hierParent);

    void setDense(bool d, float spineZ = 0.0f) { dense_ = d; spineZ_ = spineZ; }
    float spineZ() const { return spineZ_; }
    void reset();

    void hang(const std::vector<V3>& off);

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

    std::vector<V3> shownVel_, stepStart_, prevStepPos_;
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
    float airGrace_ = 0.0f;
    bool liftOk_ = true;
    float land_ = 0.0f;
    float fastZ_ = 0.0f;
    float usedZ_ = 0.0f;

    bool hasPrev_ = false, hasBob_ = false;
    bool resync_ = false;
    M34 prevRef_{};
    FrameMotion motion_{};
    V3 bobPrev_{}, bobVel_{};
};

}
