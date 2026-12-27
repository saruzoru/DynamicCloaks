// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "cloth_sim.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace dc {
namespace {
constexpr float kGravityAccel = 686.0f;
constexpr float kTeleportDist = 80.0f;
constexpr float kTeleportSpeed = 8000.0f;
constexpr float kMaxSpeed = 600.0f;
constexpr float kMaxFrameAccel = 1600.0f;
constexpr float kMaxTurnRate = 5.0f;
constexpr float kLinInertia = 0.60f;
constexpr float kBobInertia = 0.9f;
constexpr float kBobSmooth = 0.04f;
constexpr float kMaxBobSpeed = 260.0f;
constexpr float kMaxBobAccel = 2500.0f;
constexpr float kRotInertia = 0.7f;
constexpr float kVelWindow = 0.09f;
constexpr float kVelSmooth = 0.08f;
constexpr float kAngSmooth = 0.05f;
constexpr float kStep = 1.0f / 300.0f;
constexpr float kTetherSlack = 1.03f;

inline float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }
inline float smoothstep(float a, float b, float x) {
    const float t = clamp01((x - a) / std::max(b - a, 1e-6f));
    return t * t * (3.0f - 2.0f * t);
}
inline V3 lerp(const V3& a, const V3& b, float t) { return a + (b - a) * t; }

struct PreparedGear {
    V3 c;
    V3 ax[3];
    float h[3];
    int inAxis = 1;
    V3 nIn{};
    int latA = 0, latB = 2;
    std::uint32_t tag = 0;
    bool isBackpack = false;
};

void prepareGear(const OuterGearBox& g, const M34& invRef, float invS, PreparedGear& out) {
    out.c = invRef.point(g.c);
    out.ax[0] = unitOr(invRef.vec(g.ax[0]), {1, 0, 0});
    out.ax[1] = unitOr(invRef.vec(g.ax[1]), {0, 1, 0});
    out.ax[2] = unitOr(invRef.vec(g.ax[2]), {0, 0, 1});
    out.h[0] = std::max(g.half.x * invS, 0.25f);
    out.h[1] = std::max(g.half.y * invS, 0.25f);
    out.h[2] = std::max(g.half.z * invS, 0.25f);
    out.tag = g.tag;
    out.isBackpack = g.isBackpack;

    int bestA = 0;
    float bestAbs = -1.0f, bestDot = 1.0f;
    for (int k = 0; k < 3; ++k) {
        const float d = out.ax[k].y;
        if (std::fabs(d) > bestAbs) {
            bestAbs = std::fabs(d);
            bestDot = d;
            bestA = k;
        }
    }
    out.inAxis = bestA;
    out.nIn = out.ax[bestA] * (bestDot >= 0.0f ? 1.0f : -1.0f);
    if (!g.isBackpack) out.h[bestA] = std::min(out.h[bestA], 4.0f);
    out.latA = (bestA + 1) % 3;
    out.latB = (bestA + 2) % 3;
}

inline bool pushOutCapsule(V3& p, const V3& a, const V3& b, float R, V3& outN, float& outT) {
    const V3 ab = b - a;
    const float l2 = dot(ab, ab);
    const float t = l2 > 1e-10f ? clamp01(dot(p - a, ab) / l2) : 0.0f;
    const V3 closest = a + ab * t;
    const V3 d = p - closest;
    const float d2 = dot(d, d);
    if (d2 >= R * R) return false;
    const float dl = std::sqrt(d2);
    outN = dl > 1e-5f ? d * (1.0f / dl) : V3{0.0f, -1.0f, 0.0f};
    outT = t;
    p = closest + outN * R;
    return true;
}

M34 axisAngle(const V3& axis, float angle) {
    const float c = std::cos(angle), s = std::sin(angle), k = 1.0f - c;
    M34 r{};
    r.m[0][0] = c + axis.x * axis.x * k;
    r.m[0][1] = axis.x * axis.y * k - axis.z * s;
    r.m[0][2] = axis.x * axis.z * k + axis.y * s;
    r.m[1][0] = axis.y * axis.x * k + axis.z * s;
    r.m[1][1] = c + axis.y * axis.y * k;
    r.m[1][2] = axis.y * axis.z * k - axis.x * s;
    r.m[2][0] = axis.z * axis.x * k - axis.y * s;
    r.m[2][1] = axis.z * axis.y * k + axis.x * s;
    r.m[2][2] = c + axis.z * axis.z * k;
    return r;
}

struct Basis {
    V3 c[3];
};

Basis basisOf(const M34& m) {
    Basis b;
    b.c[0] = unitOr({m.m[0][0], m.m[1][0], m.m[2][0]}, {1, 0, 0});
    V3 c1{m.m[0][1], m.m[1][1], m.m[2][1]};
    c1 -= b.c[0] * dot(c1, b.c[0]);
    b.c[1] = unitOr(c1, {0, 1, 0});
    b.c[2] = unitOr(cross(b.c[0], b.c[1]), {0, 0, 1});
    return b;
}

inline V3 toBody(const Basis& b, const V3& w) { return {dot(w, b.c[0]), dot(w, b.c[1]), dot(w, b.c[2])}; }
inline V3 toWorld(const Basis& b, const V3& l) { return b.c[0] * l.x + b.c[1] * l.y + b.c[2] * l.z; }

}

bool ClothSim::init(const ClothMesh* mesh) {
    mesh_ = mesh;
    init_ = false;
    hasPrev_ = false;
    prevShellId_ = 0;
    shellEase_ = 0.0f;
    histCount_ = 0;
    velSmooth_ = {};
    angSmooth_ = {};
    prevAngVel_ = {};
    hasVel_ = false;
    hasBob_ = false;
    bobVel_ = {};
    accum_ = 0.0f;
    prevCaps_.clear();
    if (!mesh_ || !mesh_->ok) return false;
    const std::size_t n = mesh_->restPos.size();
    pos_.assign(n, V3{});
    prevStepPos_.assign(n, V3{});
    oldPos_.assign(n, V3{});
    vel_.assign(n, V3{});
    worldPos_.assign(n, V3{});
    aeroAcc_.assign(n, V3{});
    norm_.assign(n, V3{0, -1, 0});
    clampHeight_ = kClampLow - 1.0f;
    shoulderMotion_.resize(n);
    steadyMass_.resize(n);
    pinPrev_.assign(n, V3{});
    pinCur_.assign(n, V3{});
    structLambda_.assign(mesh_->structEdges.size(), 0.0f);
    bendLambda_.assign(mesh_->dihedralBends.size(), 0.0f);
    shellHint_.assign(n, 0);
    pinnedByGear_.assign(n, 0);
    contactMask_.assign(n, 0);
    contactNorm_.assign(n, V3{});
    contactVel_.assign(n, V3{});
    init_ = true;
    return true;
}

void ClothSim::reset(const M34& spine2World) {
    if (!init_ || !mesh_) return;
    const std::size_t n = mesh_->restPos.size();
    for (std::size_t i = 0; i < n; ++i) {
        pos_[i] = mesh_->restPos[i];
        prevStepPos_[i] = pos_[i];
        oldPos_[i] = pos_[i];
        pinPrev_[i] = pos_[i];
        pinCur_[i] = pos_[i];
        vel_[i] = {};
        worldPos_[i] = spine2World.point(pos_[i]);
    }
    mesh_->computeProxyNormals(pos_, norm_);
    prevRef_ = spine2World;
    hasPrev_ = true;
    pinValid_ = false;
    histCount_ = 0;
    velSmooth_ = {};
    angSmooth_ = {};
    prevAngVel_ = {};
    hasVel_ = false;
    hasBob_ = false;
    bobVel_ = {};
    accum_ = 0.0f;
    prevCaps_.clear();
    prevShellPose_.ok = false;
    prevShellId_ = 0;
    std::fill(pinnedByGear_.begin(), pinnedByGear_.end(), std::uint8_t(0));
    std::fill(contactMask_.begin(), contactMask_.end(), std::uint8_t(0));
}

void ClothSim::hang(const M34& spine2World, const std::vector<V3>& off) {
    if (!init_ || !mesh_ || off.size() != pos_.size()) return;
    for (std::size_t i = 0; i < off.size(); ++i) {
        if (mesh_->freeWeight[i] <= 0.0f || !finite(off[i])) continue;
        pos_[i] = mesh_->restPos[i] + off[i];
        prevStepPos_[i] = oldPos_[i] = pos_[i];
        worldPos_[i] = spine2World.point(pos_[i]);
    }
    mesh_->computeProxyNormals(pos_, norm_);
}

void ClothSim::step(float dt, const FrameInput& in, const SimParams& pIn, StepStats& stats, const std::vector<float>* carried) {
    SimParams p = pIn;
    p.bendStiffness = std::max(p.bendStiffness, 0.25f);
    p.damping = std::max(p.damping, 1.6f);
    p.inertia = std::min(p.inertia, 0.88f);
    using clk = std::chrono::steady_clock;
    const auto t0 = clk::now();
    stats = StepStats{};
    if (!init_ || !mesh_ || !finiteM(in.spine2World)) return;
    M34 invRef{};
    if (!invertAffine(in.spine2World, invRef)) return;

    dt = std::clamp(dt, 1e-4f, 0.05f);
    const std::size_t n = mesh_->restPos.size();
    const M34& ref = in.spine2World;
    const float sc = std::max(uniformScale(ref), 1e-3f);
    const float invS = 1.0f / sc;
    const Basis basis = basisOf(ref);

    if (!hasPrev_) reset(ref);

    const V3 org = ref.trans();
    const bool resync = resync_;
    resync_ = false;
    if (resync) {
        prevRef_ = ref;
        velSmooth_ = {};
    }
    const bool teleported = resync || len(org - prevRef_.trans()) > std::max(kTeleportDist, kTeleportSpeed * dt);
    if (teleported) {
        histCount_ = 0;
        hasVel_ = false;
        hasBob_ = false;
        bobVel_ = {};
        angSmooth_ = {};
        prevAngVel_ = {};
        prevCaps_.clear();
        prevShellPose_.ok = false;
        pinValid_ = false;
    }

    V3 rotVec{};
    if (!teleported) {
        const Basis pb = basisOf(prevRef_);
        float r[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r[i][j] = dot(basis.c[i], pb.c[j]);
        const float ang = std::acos(std::clamp((r[0][0] + r[1][1] + r[2][2] - 1.0f) * 0.5f, -1.0f, 1.0f));
        if (ang > 1e-6f && ang < 3.1f) {
            rotVec = unitOr({r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]}, {0, 0, 1}) * ang;
        }
    }

    for (int k = kHist - 1; k > 0; --k) {
        histPos_[k] = histPos_[k - 1];
        histRot_[k] = histRot_[k - 1];
        histDt_[k] = histDt_[k - 1];
    }
    M34 invRoot{};
    const bool useRoot = in.hasRoot && finiteM(in.rootWorld) && invertAffine(in.rootWorld, invRoot);
    histPos_[0] = useRoot ? in.rootWorld.trans() : org;
    histRot_[0] = rotVec;
    histDt_[0] = dt;
    histCount_ = std::min(histCount_ + 1, kHist);

    V3 dVel{};
    if (histCount_ >= 2) {
        const int nd = histCount_ - 1;
        if (nd >= 3) {
            float var[2] = {0.0f, 0.0f};
            for (int al = 0; al < 2; ++al) {
                V3 mv{}, mw{};
                for (int j = 0; j < nd; ++j) {
                    const float inv = 1.0f / std::max(histDt_[j + al], 1e-4f);
                    mv += (histPos_[j] - histPos_[j + 1]) * inv;
                    mw += histRot_[j] * (60.0f * inv);
                }
                mv *= 1.0f / float(nd);
                mw *= 1.0f / float(nd);
                for (int j = 0; j < nd; ++j) {
                    const float inv = 1.0f / std::max(histDt_[j + al], 1e-4f);
                    var[al] += len2((histPos_[j] - histPos_[j + 1]) * inv - mv) + len2(histRot_[j] * (60.0f * inv) - mw);
                }
            }

            if (var[1] < var[0] * 0.8f) lagged_ = true;
            else if (var[0] < var[1] * 0.8f) lagged_ = false;
        }
        const int al = lagged_ ? 1 : 0;
        int m = 0;
        float T = 0.0f;
        V3 rotSum{};
        while (m < nd && T < kVelWindow) {
            T += histDt_[m + al];
            rotSum += histRot_[m];
            ++m;
        }
        const float invT = 1.0f / std::max(T, 1e-4f);
        const V3 vWin = (histPos_[0] - histPos_[m]) * invT;
        const V3 wWin = rotSum * invT;
        if (!hasVel_) {
            velSmooth_ = vWin;
            angSmooth_ = wWin;
            prevAngVel_ = wWin;
            hasVel_ = true;
        } else {
            const V3 prev = velSmooth_;
            velSmooth_ = velSmooth_ + (vWin - velSmooth_) * (1.0f - std::exp(-dt / kVelSmooth));
            angSmooth_ = angSmooth_ + (wWin - angSmooth_) * (1.0f - std::exp(-dt / kAngSmooth));
            dVel = velSmooth_ - prev;
            const float dl = len(dVel), lim = kMaxFrameAccel * dt;
            if (dl > lim) dVel *= lim / dl;
        }
    } else {
        angSmooth_ = {};
        prevAngVel_ = {};
    }
    const V3 frameVelL = toBody(basis, velSmooth_) * invS;

    V3 dBobW{};
    if (useRoot) {
        const V3 bob = invRoot.point(org);
        if (hasBob_ && !teleported) {
            const float dtPair = std::max((lagged_ && histCount_ >= 2) ? histDt_[1] : dt, 1e-4f);
            const V3 vRaw = (bob - bobPrev_) * (1.0f / dtPair);
            if (len(in.rootWorld.vec(vRaw)) > kMaxBobSpeed) {
                bobVel_ = {};
            } else {
                const V3 prev = bobVel_;
                bobVel_ = bobVel_ + (vRaw - bobVel_) * (1.0f - std::exp(-dt / kBobSmooth));
                dBobW = in.rootWorld.vec(bobVel_ - prev);
                const float dl = len(dBobW), lim = kMaxBobAccel * dt;
                if (dl > lim) dBobW *= lim / dl;
            }
        } else {
            bobVel_ = {};
        }
        bobPrev_ = bob;
        hasBob_ = true;
    } else {
        hasBob_ = false;
    }

    V3 omegaApp = angSmooth_;
    {
        const float omLen = len(omegaApp);
        if (omLen > kMaxTurnRate) omegaApp *= kMaxTurnRate / omLen;
    }
    prevAngVel_ = omegaApp;
    V3 turnAxis{0, 0, 1};
    float turnRate = len(omegaApp);
    if (turnRate > 1e-5f) {
        turnAxis = omegaApp * (1.0f / turnRate);
    } else {
        turnRate = 0.0f;
    }
    const float inertia = clamp01(p.inertia);

    const float height = clampHeight(p.shoulderClampHeight);
    if (p.steadyShoulders && height != clampHeight_) {
        clampHeight_ = height;
        const float line = shoulderReferenceZ(*mesh_) + height;
        for (std::size_t i = 0; i < n; ++i) {
            const float motion = shoulderMotion(mesh_->restPos[i].z - line);
            shoulderMotion_[i] = motion * (2.0f - motion);

            steadyMass_[i] = motion > 0.0f ? mesh_->invMass[i] : 0.0f;
        }
    }
    const auto& invMass = p.steadyShoulders ? steadyMass_ : mesh_->invMass;
    const bool useLiveBones = mesh_->hasLiveSkin && in.boneMats && in.boneMatCount > 0;
    if (carried && carried->size() != n) carried = nullptr;
    for (std::size_t i = 0; i < n; ++i) {
        if (invMass[i] > 0.0f) continue;
        pinPrev_[i] = pinCur_[i];
        V3 target = mesh_->restPos[i];
        if (useLiveBones) {
            const BoneSkin4& sk = mesh_->proxySkin[i];
            V3 acc{};
            float wSum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                if (sk.w[k] <= 0.0f || sk.bone[k] >= in.boneMatCount) continue;
                acc += in.boneMats[sk.bone[k]].point(mesh_->restSkinPos[i]) * sk.w[k];
                wSum += sk.w[k];
            }
            if (wSum > 0.01f) {
                const V3 l = invRef.point(acc * (1.0f / wSum));
                if (finite(l)) target = carried ? l + (target - l) * (*carried)[i] : l;
            }
        }
        pinCur_[i] = target;
        if (!pinValid_ || mesh_->freeWeight[i] > 0.0f) pinPrev_[i] = target;
    }
    pinValid_ = true;

    TorsoShell::Pose curShellPose{};
    const bool shellActive = in.hasShell && in.shell && in.shell->ok();
    if (shellActive) {
        M34 localBones[TorsoShell::kBones];
        for (int b = 0; b < TorsoShell::kBones; ++b) localBones[b] = invRef.mul(in.shellBones[b]);
        in.shell->pose(localBones, curShellPose);
        if (in.shell->id() != prevShellId_) {
            prevShellPose_ = curShellPose;
            prevShellId_ = in.shell->id();
            shellEase_ = 1.0f;
        } else if (!prevShellPose_.ok) {
            prevShellPose_ = curShellPose;
        }
    } else {
        prevShellId_ = 0;
        prevShellPose_.ok = false;
    }

    curCaps_.clear();
    {
        V3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f};
        for (std::size_t i = 0; i < n; ++i) {
            lo = vmin(lo, pos_[i]);
            hi = vmax(hi, pos_[i]);
        }
        const V3 pad{14.0f, 14.0f, 14.0f};
        lo -= pad;
        hi += pad;
        capUse_.clear();
        for (const auto& c : in.capsules) {
            Capsule l;
            l.a = invRef.point(c.a);
            l.b = invRef.point(c.b);
            l.r = c.r * invS;
            l.flags = c.flags;
            curCaps_.push_back(l);
            const V3 clo = vmin(l.a, l.b) - V3{l.r, l.r, l.r};
            const V3 chi = vmax(l.a, l.b) + V3{l.r, l.r, l.r};
            const bool hit = clo.x <= hi.x && chi.x >= lo.x && clo.y <= hi.y && chi.y >= lo.y &&
                             clo.z <= hi.z && chi.z >= lo.z;
            const bool skipTorso = shellActive && curShellPose.ok && (c.flags & kColTorso);
            capUse_.push_back(hit && !skipTorso ? 1 : 0);
        }
    }
    const bool capsHavePrev = prevCaps_.size() == curCaps_.size();

    struct LocalPlane { V3 p, n; float rad; V3 vel; };
    LocalPlane planes[8];
    std::uint32_t nPlanes = 0;
    for (const auto& pl : in.planes) {
        if (nPlanes >= 8) break;

        planes[nPlanes++] = {invRef.point(pl.p), unitOr(invRef.vec(pl.n), {0, 0, 1}), pl.rad * invS, frameVelL * -1.0f};
    }

    PreparedGear gears[kMaxOuterGear];
    std::uint32_t nGear = 0;
    if (p.outerGearSandwich && in.outerGearCount > 0) {
        nGear = std::min(in.outerGearCount, kMaxOuterGear);
        for (std::uint32_t g = 0; g < nGear; ++g) prepareGear(in.outerGear[g], invRef, invS, gears[g]);
    }

    struct LocalHipBox { V3 c; V3 ax[3]; float lim[3]; };
    LocalHipBox hips[kMaxHipGear];
    std::uint32_t nHip = 0;
    for (std::uint32_t g = 0; g < std::min(in.hipGearCount, kMaxHipGear); ++g) {
        const OuterGearBox& hb = in.hipGear[g];
        LocalHipBox h;
        h.c = invRef.point(hb.c);
        if (!finite(h.c)) continue;
        h.ax[0] = unitOr(invRef.vec(hb.ax[0]), {1, 0, 0});
        h.ax[1] = unitOr(invRef.vec(hb.ax[1]), {0, 1, 0});
        h.ax[2] = unitOr(invRef.vec(hb.ax[2]), {0, 0, 1});
        const float pad = (p.gearMargin + 0.25f) * invS;
        h.lim[0] = std::max(hb.half.x * invS, 0.25f) + pad;
        h.lim[1] = std::max(hb.half.y * invS, 0.25f) + pad;
        h.lim[2] = std::max(hb.half.z * invS, 0.25f) + pad;
        hips[nHip++] = h;
    }

    const float bodyMargin = p.bodyMargin * invS;
    const float limbMargin = p.limbMargin * invS;
    const float gearMargin = p.gearMargin * invS;
    const float groundMargin = p.groundMargin * invS;
    const float chanMargin = std::max(0.30f, p.bodyMargin * 0.45f) * invS;

    if (shellActive && curShellPose.ok && nGear > 0) {
        TorsoShell::Frame fNow{};
        in.shell->frame(curShellPose, fNow);
        if (fNow.ok) {
            stats.clearanceCount = nGear;
            const float channelGap = (std::max(0.40f, p.bodyMargin * 0.55f) + p.gearMargin + 0.55f + kCapeRoom) * invS;
            const V3 outW = toWorld(basis, {0.0f, -1.0f, 0.0f});
            for (std::uint32_t g = 0; g < nGear; ++g) {
                const auto& pg = gears[g];
                const float needed = std::clamp(gearRoomNeeded(*in.shell, fNow, pg, channelGap, in.riding) * sc, -p.gearMaxOffset, p.gearMaxOffset);
                stats.clearances[g] = {pg.tag, needed, outW};
            }
        }
    }

    const int maxSub = std::clamp(p.substeps, 6, 16);
    const float simStart = -accum_;
    const float dtSub = kStep;
    int substeps = int((accum_ + dt) / kStep + 1e-3f);
    if (substeps > maxSub) {
        substeps = maxSub;
        accum_ = 0.0f;
    } else {
        accum_ = std::max(0.0f, accum_ + dt - float(substeps) * kStep);
    }
    const int iters = std::clamp(p.iterations, 1, 4);
    const float invDtSub = 1.0f / dtSub;
    const float dt2 = dtSub * dtSub;

    const float wet = clamp01(in.wetness);
    const float gravEff = kGravityAccel * p.gravity * (1.0f + p.wetWeight * wet) * invS;
    const float dampAir = std::exp(-(p.damping + 0.55f * p.wetDamping * wet) * dtSub);
    const float dampWater = std::exp(-(p.waterDrag * 0.35f) * dtSub);
    const float gustAmp = p.gustStrength * (1.0f - 0.72f * wet);

    const V3 upL = toBody(basis, {0.0f, 0.0f, 1.0f});
    const V3 upPrevL = toBody(basisOf(prevRef_), {0.0f, 0.0f, 1.0f});

    V3 airL = toBody(basis, in.windWorld * p.windResponse - velSmooth_ * p.moveWind) * invS;
    {
        const float al = len(airL), lim = p.maxAirSpeed * invS;
        if (al > lim && al > 1e-4f) airL *= lim / al;
        airL *= 1.0f / (1.0f + p.wetWindDrag * wet);
    }
    const float airMag = len(airL) * sc;
    const float windGate = smoothstep(14.0f, 110.0f, airMag);
    const float gustBase = (35.0f + airMag * 0.65f) * gustAmp * windGate * invS;
    const float omega = 6.2831853f * p.gustFreq;

    const float st01 = clamp01(p.stretchStiffness);
    const float stretchAlpha = ((1.0f - st01) * (1.0f - st01) * 4e-4f) / dt2;
    const float bEff = clamp01(p.bendStiffness + 0.25f * std::max(p.wetStiffen, 0.0f) * wet);
    const float bendCompliance = bEff > 1e-4f ? (1.2e-6f / (bEff * bEff + 0.02f)) : 1e9f;
    const float bendAlpha = bendCompliance / dt2;

    const float subShare = substeps > 0 ? 1.0f / float(substeps) : 0.0f;
    const V3 accelImpulse = toBody(basis, dVel * kLinInertia + dBobW * kBobInertia) * (-inertia * invS * subShare);

    const float turnSub = turnRate * dtSub * inertia * kRotInertia;
    const M34 turnM = axisAngle(turnAxis, turnSub);
    const bool doTurn = turnSub > 1e-6f;
    const float turnSubWater = std::min(turnSub, 0.045f) * 0.45f;
    const M34 turnMWater = axisAngle(turnAxis, turnSubWater);
    const bool doTurnWater = turnSubWater > 1e-6f;
    V3 accelImpulseWater = accelImpulse * 0.45f;
    if (accelImpulseWater.y > 0.0f) accelImpulseWater.y *= 0.15f;

    if (len2(in.hitKick) > 1e-4f && p.hitResponse > 0.0f) {
        const V3 dv = toBody(basis, in.hitKick) * (p.hitResponse * invS);
        for (std::size_t i = 0; i < n; ++i) {
            if (invMass[i] > 0.0f) vel_[i] += dv * (mesh_->freeWeight[i] * (p.steadyShoulders ? shoulderMotion_[i] : 1.0f));
        }
    }

    const float wzx = ref.m[2][0], wzy = ref.m[2][1], wzz = ref.m[2][2], wzt = ref.m[2][3];
    const bool hasWater = in.waterZ > -1e29f;

    const std::size_t nTris = mesh_->tris.size() / 3;
    const std::size_t nStruct = mesh_->structEdges.size();
    const std::size_t nBend = mesh_->dihedralBends.size();
    const bool hasTether = mesh_->tetherLen.size() == n;

    constexpr float kAeroLin = 0.45f;
    constexpr float kAeroQuad = 0.0022f;
    constexpr float kAeroTan = 0.12f;
    const float aeroQuad = kAeroQuad * sc;

    float maxShellPush = 0.0f, maxGearPush = 0.0f;

    for (int sub = 0; sub < substeps; ++sub) {
        prevStepPos_ = pos_;
        const float frac = clamp01((simStart + dtSub * float(sub + 1)) / dt);
        const V3 gDir = unitOr(lerp(upPrevL, upL, frac), {0, 0, 1}) * -1.0f;

        TorsoShell::Frame shellFrame{};
        if (shellActive && curShellPose.ok) {
            TorsoShell::Pose bp{};
            TorsoShell::blend(prevShellPose_, curShellPose, frac, bp);
            in.shell->frame(bp, shellFrame);
        }

        if ((sub & 1) == 0) std::fill(aeroAcc_.begin(), aeroAcc_.end(), V3{});
        for (std::size_t t = 0; (sub & 1) == 0 && t < nTris; ++t) {
            const std::uint32_t i0 = mesh_->tris[t * 3];
            const std::uint32_t i1 = mesh_->tris[t * 3 + 1];
            const std::uint32_t i2 = mesh_->tris[t * 3 + 2];
            const V3& a = pos_[i0];
            const V3 cr = cross(pos_[i1] - a, pos_[i2] - a);
            const float area2 = len(cr);
            if (area2 < 1e-4f) continue;
            const V3 nrm = cr * (1.0f / area2);
            const V3 vRel = airL - (vel_[i0] + vel_[i1] + vel_[i2]) * (1.0f / 3.0f);
            const float vn = dot(vRel, nrm);
            const V3 f = (nrm * (vn * (kAeroLin + aeroQuad * std::fabs(vn))) + (vRel - nrm * vn) * kAeroTan) *
                         (area2 * (0.5f / 3.0f));
            aeroAcc_[i0] += f;
            aeroAcc_[i1] += f;
            aeroAcc_[i2] += f;
        }

        const float simT = in.simTime + dtSub * float(sub);
        for (std::size_t i = 0; i < n; ++i) {
            const float motion = p.steadyShoulders ? shoulderMotion_[i] : 1.0f;
            if (invMass[i] == 0.0f) {
                const V3 pin = lerp(pinPrev_[i], pinCur_[i], frac);
                oldPos_[i] = pin;
                pos_[i] = pin;
                vel_[i] = {};
                continue;
            }
            V3 cur = pos_[i];
            V3 v = vel_[i];
            const bool underWater = hasWater && (wzx * cur.x + wzy * cur.y + wzz * cur.z + wzt) < in.waterZ;
            if (underWater ? doTurnWater : doTurn) {
                const M34& tm = underWater ? turnMWater : turnM;
                cur = motion == 1.0f ? tm.vec(cur) : cur + (tm.vec(cur) - cur) * motion;
                v = motion == 1.0f ? tm.vec(v) : v + (tm.vec(v) - v) * motion;
            }
            oldPos_[i] = cur;

            if (underWater) {
                v = (v + frameVelL) * dampWater - frameVelL;
            } else {
                v *= dampAir;
            }
            if (pinnedByGear_[i]) v *= std::exp(-p.gearFriction * 18.0f * dtSub);

            V3 acc{};
            if (underWater) {
                const float buoy = std::clamp(p.buoyancy, 0.0f, 1.5f);
                V3 gWater = gDir;
                if (gWater.y > 0.0f) gWater.y = 0.0f;
                const float netSink = (1.0f - buoy * 0.75f) * 0.14f;
                const float drop = mesh_->dropFrac[i];
                const float xL = mesh_->restPos[i].x;
                acc = gWater * (kGravityAccel * p.gravity * netSink * invS);
                acc.y -= (65.0f + 95.0f * buoy) * invS * (0.15f + 0.85f * drop);
                const float uWaveN = 0.52f * std::sin(1.25f * simT - drop * 3.6f + xL * 0.045f) +
                                     0.33f * std::sin(2.05f * simT - drop * 5.8f - xL * 0.060f + 1.4f) +
                                     0.15f * std::sin(0.75f * simT - drop * 2.2f + xL * 0.030f + 2.7f);
                const float uWaveX = 0.60f * std::sin(0.95f * simT - drop * 3.1f + 0.8f) +
                                     0.40f * std::sin(1.65f * simT - drop * 4.9f + xL * 0.035f + 2.1f);
                const float amp = 135.0f * invS * (0.20f + 0.80f * drop);
                acc += norm_[i] * (amp * uWaveN);
                acc.x += amp * 0.42f * uWaveX;
            } else {
                acc = gDir * gravEff;
                acc += aeroAcc_[i] * (motion / mesh_->vertArea[i]);
                if (gustBase > 0.1f * invS) {
                    const float drop = mesh_->dropFrac[i];
                    const float xL = mesh_->restPos[i].x;
                    const float ph1 = omega * simT - drop * 6.0f + xL * 0.15f;
                    const float ph2 = omega * 1.57f * simT - drop * 9.5f - xL * 0.22f;
                    const float wave = (0.65f * std::sin(ph1) + 0.35f * std::sin(ph2)) * drop * drop;
                    acc += norm_[i] * (gustBase * motion * wave);
                }
                if (p.restFollow > 0.001f) acc += (mesh_->restPos[i] - cur) * (p.restFollow * 25.0f);
            }

            v += acc * dtSub + (underWater ? accelImpulseWater : accelImpulse) * motion;
            const float spd = len(v);
            if (spd > kMaxSpeed) v *= kMaxSpeed / spd;
            vel_[i] = v;
            pos_[i] = cur + v * dtSub;
        }

        std::fill(structLambda_.begin(), structLambda_.end(), 0.0f);
        std::fill(bendLambda_.begin(), bendLambda_.end(), 0.0f);
        std::fill(pinnedByGear_.begin(), pinnedByGear_.end(), std::uint8_t(0));
        std::fill(contactMask_.begin(), contactMask_.end(), std::uint8_t(0));
        std::fill(contactNorm_.begin(), contactNorm_.end(), V3{});
        std::fill(contactVel_.begin(), contactVel_.end(), V3{});

        const float slack = shellEase_ > 0.0f ? shellEase_ * 4.0f * invS : 0.0f;

        for (int it = 0; it < iters; ++it) {
            if (bEff > 1e-4f && it == 0) {
                for (std::size_t bi = 0; bi < nBend; ++bi) {
                    const auto& b = mesh_->dihedralBends[bi];
                    const float w0 = invMass[b.e0];
                    const float w1 = invMass[b.e1];
                    const float w2 = invMass[b.c0];
                    const float w3 = invMass[b.c1];
                    if (w0 + w1 + w2 + w3 <= 0.0f) continue;
                    const V3& p0 = pos_[b.e0];
                    const V3& p1 = pos_[b.e1];
                    const V3& p2 = pos_[b.c0];
                    const V3& p3 = pos_[b.c1];
                    const V3 ed = p1 - p0;
                    const float el = len(ed);
                    if (el < 0.15f) continue;
                    const V3 n1u = cross(ed, p2 - p0);
                    const V3 n2u = cross(p3 - p0, ed);
                    const float l1 = len(n1u), l2 = len(n2u);
                    if (l1 < 0.30f * el || l2 < 0.30f * el) continue;
                    const V3 n1 = n1u * (1.0f / l1);
                    const V3 n2 = n2u * (1.0f / l2);
                    const float invEl = 1.0f / el;
                    const V3 u = ed * invEl;
                    const float cosP = std::clamp(dot(n1, n2), -1.0f, 1.0f);
                    if (cosP < -0.5f) continue;
                    const float sinP = dot(cross(n1, n2), u);
                    const float phi = std::atan2(sinP, cosP);
                    const float C = std::clamp(phi - b.restAngle, -1.2f, 1.2f);
                    if (std::fabs(C) < 1e-4f) continue;
                    const V3 g2 = n1 * (-el / l1);
                    const V3 g3 = n2 * (-el / l2);
                    const float a1 = dot(p2 - p0, u) * invEl;
                    const float a2 = dot(p3 - p0, u) * invEl;
                    const V3 g1 = g2 * (-a1) + g3 * (-a2);
                    const V3 g0 = g2 * (a1 - 1.0f) + g3 * (a2 - 1.0f);
                    const float denom = w0 * len2(g0) + w1 * len2(g1) + w2 * len2(g2) + w3 * len2(g3) + bendAlpha;
                    if (denom < 1e-8f) continue;
                    float dLam = (-C - bendAlpha * bendLambda_[bi]) / denom;

                    auto far = [&](const V3& g, float w) { return !(len2(g) * w * w * dLam * dLam < 0.0624f); };
                    if (far(g0, w0) || far(g1, w1) || far(g2, w2) || far(g3, w3) || !(std::fabs(dLam) < 2e5f)) {
                        const float maxG = std::max({len(g0) * w0, len(g1) * w1, len(g2) * w2, len(g3) * w3, 1e-6f});
                        const float maxLam = 0.25f / maxG;
                        dLam = std::clamp(dLam, -maxLam, maxLam);
                    }
                    bendLambda_[bi] += dLam;
                    pos_[b.e0] += g0 * (w0 * dLam);
                    pos_[b.e1] += g1 * (w1 * dLam);
                    pos_[b.c0] += g2 * (w2 * dLam);
                    pos_[b.c1] += g3 * (w3 * dLam);
                }
            }

            for (std::size_t ei = 0; ei < nStruct; ++ei) {
                const auto& e = mesh_->structEdges[ei];
                const float wa = invMass[e.a];
                const float wb = invMass[e.b];
                const float wSum = wa + wb;
                if (wSum <= 0.0f) continue;
                const V3 d = pos_[e.b] - pos_[e.a];
                const float L = len(d);
                if (L < 1e-6f) continue;
                const float C = L - e.restLen;
                const float dLam = (-C - stretchAlpha * structLambda_[ei]) / (wSum + stretchAlpha);
                structLambda_[ei] += dLam;
                const V3 dp = d * (dLam / L);
                pos_[e.a] -= dp * wa;
                pos_[e.b] += dp * wb;
            }

            if (hasTether) {
                for (std::size_t i = 0; i < n; ++i) {
                    const float maxL = mesh_->tetherLen[i] * kTetherSlack;
                    if (!(maxL > 0.0f) || invMass[i] == 0.0f) continue;
                    const V3 d = pos_[i] - pos_[mesh_->tetherSrc[i]];
                    const float l2 = len2(d);
                    if (l2 > maxL * maxL) pos_[i] -= d * (1.0f - maxL / std::sqrt(l2));
                }
            }

            if (nGear > 0) {
                for (std::size_t i = 0; i < n; ++i) {
                    const float fw = mesh_->freeWeight[i];
                    if (fw == 0.0f) continue;
                    V3& x = pos_[i];
                    for (std::uint32_t g = 0; g < nGear; ++g) {
                        const auto& pg = gears[g];
                        const V3 rel = x - pg.c;
                        const float feath = (p.steadyShoulders ? 3.5f : 1.8f) * invS;
                        const float uA = dot(rel, pg.ax[pg.latA]);
                        const float limA = pg.h[pg.latA] + gearMargin + feath;
                        if (std::fabs(uA) >= limA) continue;
                        const float uB = dot(rel, pg.ax[pg.latB]);
                        const float limB = pg.h[pg.latB] + gearMargin + feath;
                        if (std::fabs(uB) >= limB) continue;
                        const float dIn = dot(rel, pg.nIn);
                        const float innerFace = pg.h[pg.inAxis] + gearMargin;
                        if (!(dIn < innerFace && dIn > -(pg.h[pg.inAxis] + 14.0f * invS))) continue;
                        const float feather = clamp01((limA - std::fabs(uA)) / feath) * clamp01((limB - std::fabs(uB)) / feath);
                        float push = std::min((innerFace - dIn) * feather * 0.85f, (0.40f + 3.0f * fw) * fw * invS);
                        if (!(push > 0.0f)) continue;
                        if (shellFrame.ok) {
                            TorsoShell::Q q{};
                            if (in.shell->query(shellFrame, x, q, shellHint_[i]) && q.R > 0.0f) {
                                const float clearance = q.r - (q.R + chanMargin * fw);
                                if (clearance <= 0.0f) {
                                    push = 0.0f;
                                } else {
                                    const float towardAxis = -dot(pg.nIn, q.dir);
                                    if (towardAxis > 0.05f) push = std::min(push, clearance / towardAxis);
                                }
                            }
                        } else if (pg.nIn.y > 0.05f) {
                            const float maxIn = (-4.0f * invS - x.y) / pg.nIn.y;
                            push = maxIn > 0.0f ? std::min(push, maxIn) : 0.0f;
                        }
                        if (push > 0.0f) {
                            x += pg.nIn * push;
                            maxGearPush = std::max(maxGearPush, push);
                        }
                        if (feather > 0.30f) {
                            pinnedByGear_[i] = 1;
                            contactMask_[i] |= 2u;
                        }
                    }
                }
            }

            if (shellFrame.ok) {
                for (std::size_t i = 0; i < n; ++i) {
                    const float fw = mesh_->freeWeight[i];
                    if (fw == 0.0f) continue;
                    V3& x = pos_[i];
                    V3 colN{};
                    bool close = false;
                    const float effMargin = (pinnedByGear_[i] ? chanMargin : bodyMargin) * fw;
                    const float mv = in.shell->push(shellFrame, x, effMargin, slack, colN, shellHint_[i], close);
                    if (mv > 0.0f) {
                        const float maxStep = (0.35f + 3.0f * fw) * fw * invS;
                        if (mv > maxStep) x -= colN * (mv - maxStep);
                        contactMask_[i] |= 1u | 16u;
                        contactNorm_[i] += colN;
                        maxShellPush = std::max(maxShellPush, std::min(mv, maxStep));
                    } else if (wet > 0.05f && p.wetStick > 0.0f && close) {
                        TorsoShell::Q q{};
                        if (in.shell->query(shellFrame, x, q, shellHint_[i]) && q.R > 0.0f) {
                            const float gap = q.r - (q.R + effMargin);
                            const float range = p.wetStickRange * invS;
                            if (gap > 0.05f * invS && gap < range) {
                                x -= q.dir * (gap * (1.0f - gap / range) * p.wetStick * wet * 0.18f);
                            }
                        }
                    }
                }
            }

            for (std::size_t i = 0; i < n; ++i) {
                if (mesh_->freeWeight[i] <= 0.0f || mesh_->restPos[i].y >= -2.5f) continue;
                V3& x = pos_[i];
                if (x.y > 0.0f) {
                    x.y = 0.0f;
                    contactMask_[i] |= 1u;
                    contactNorm_[i] += V3{0.0f, -1.0f, 0.0f};
                }
            }

            for (std::uint32_t hI = 0; hI < nHip; ++hI) {
                const LocalHipBox& hb = hips[hI];
                const V3 outRad = unitOr({hb.c.x, std::min(hb.c.y, -2.0f), 0.0f}, {0.0f, -1.0f, 0.0f});
                for (std::size_t i = 0; i < n; ++i) {
                    const float fw = mesh_->freeWeight[i];
                    if (fw == 0.0f) continue;
                    V3& x = pos_[i];
                    const V3 rel = x - hb.c;
                    float u[3];
                    u[0] = dot(rel, hb.ax[0]);
                    if (std::fabs(u[0]) >= hb.lim[0]) continue;
                    u[1] = dot(rel, hb.ax[1]);
                    if (std::fabs(u[1]) >= hb.lim[1]) continue;
                    u[2] = dot(rel, hb.ax[2]);
                    if (std::fabs(u[2]) >= hb.lim[2]) continue;
                    float bestPen = 1e30f;
                    V3 bestN = outRad;
                    bool found = false;
                    for (int k = 0; k < 3; ++k) {
                        for (int s = -1; s <= 1; s += 2) {
                            const V3 fn = hb.ax[k] * float(s);
                            if (dot(fn, outRad) < -0.10f) continue;
                            const float pen = hb.lim[k] - float(s) * u[k];
                            if (pen > 0.0f && pen < bestPen) {
                                bestPen = pen;
                                bestN = fn;
                                found = true;
                            }
                        }
                    }
                    if (!found) continue;
                    x += bestN * std::min(bestPen, 1.8f * fw * invS);
                    contactMask_[i] |= 1u | 32u;
                    contactNorm_[i] += bestN;
                }
            }

            for (std::size_t ci = 0; ci < curCaps_.size(); ++ci) {
                if (!capUse_[ci]) continue;
                const Capsule& cc = curCaps_[ci];
                V3 a = cc.a, b = cc.b, va{}, vb{};
                if (capsHavePrev) {
                    const Capsule& pc = prevCaps_[ci];
                    a = lerp(pc.a, cc.a, frac);
                    b = lerp(pc.b, cc.b, frac);
                    va = (cc.a - pc.a) * (1.0f / dt);
                    vb = (cc.b - pc.b) * (1.0f / dt);
                }
                const float baseMargin = (cc.flags & kColTorso) ? bodyMargin : limbMargin;
                const V3 lo = vmin(a, b), hi = vmax(a, b);
                const float reach = cc.r + baseMargin;
                for (std::size_t i = 0; i < n; ++i) {
                    const float fw = mesh_->freeWeight[i];
                    if (fw == 0.0f) continue;
                    const V3& x = pos_[i];
                    if (x.x < lo.x - reach || x.x > hi.x + reach || x.y < lo.y - reach || x.y > hi.y + reach ||
                        x.z < lo.z - reach || x.z > hi.z + reach) {
                        continue;
                    }
                    V3 cn{};
                    float t = 0.0f;
                    if (pushOutCapsule(pos_[i], a, b, cc.r + baseMargin * fw, cn, t)) {
                        contactMask_[i] |= 1u | 4u;
                        contactNorm_[i] += cn;
                        contactVel_[i] = lerp(va, vb, t);
                    }
                }
            }

            for (std::uint32_t k = 0; k < nPlanes; ++k) {
                const LocalPlane& pl = planes[k];
                for (std::size_t i = 0; i < n; ++i) {
                    if (mesh_->freeWeight[i] == 0.0f) continue;
                    const V3 rel = pos_[i] - pl.p;
                    const float d = dot(rel, pl.n);
                    if (d >= groundMargin) continue;
                    if (pl.rad < 1e5f && len2(rel - pl.n * d) > pl.rad * pl.rad) continue;
                    pos_[i] += pl.n * (groundMargin - d);
                    contactMask_[i] |= 1u | 8u;
                    contactNorm_[i] += pl.n;
                    contactVel_[i] = pl.vel;
                }
            }
        }

        if (p.steadyShoulders && nGear && sub + 1 == substeps) {
            for (const auto& e : mesh_->structEdges) {
                const V3 d = pos_[e.b] - pos_[e.a];
                const float limit = 1.20f * e.restLen;
                if (len2(d) <= limit * limit || limit <= 1e-6f) continue;
                const float wa = invMass[e.a], wb = invMass[e.b];
                if (wa + wb <= 0.0f) continue;
                const V3 dp = d * ((1.0f - limit / len(d)) / (wa + wb));
                auto slide = [&](std::uint32_t i, V3 dx) {
                    if (contactMask_[i] & 1u) {
                        const V3 n = unitOr(contactNorm_[i], {});
                        dx -= n * std::min(dot(n, dx), 0.0f);
                    }
                    pos_[i] += dx;
                    oldPos_[i] += dx;
                };
                if (wa > 0.0f) slide(e.a, dp * wa);
                if (wb > 0.0f) slide(e.b, dp * -wb);
            }
        }

        const float bodyFricMul = std::exp(-(3.0f + 14.0f * wet) * dtSub);
        const float gearFricMul = std::exp(-(8.0f + 16.0f * p.gearFriction) * dtSub);
        for (std::size_t i = 0; i < n; ++i) {
            if (invMass[i] == 0.0f) {
                vel_[i] = {};
                continue;
            }
            V3 v = (pos_[i] - oldPos_[i]) * invDtSub;
            const std::uint8_t cm = contactMask_[i];
            if (cm) {
                const V3 u = contactVel_[i];
                V3 vr = v - u;
                const float n2 = len2(contactNorm_[i]);
                if ((cm & 1u) && n2 > 1e-6f) {
                    const V3 cn = contactNorm_[i] * (1.0f / std::sqrt(n2));
                    const float vn = dot(vr, cn);

                    const float keep = std::clamp(vn, 0.0f, 30.0f * invS);
                    vr += cn * (keep - vn);
                }
                vr *= (cm & 2u) ? gearFricMul : bodyFricMul;

                if ((cm & (2u | 8u)) && len2(vr) < 4.0f * invS * invS) vr *= 0.5f;
                v = vr + u;
            }
            const float spd = len(v);
            if (spd > kMaxSpeed) v *= kMaxSpeed / spd;
            vel_[i] = v;
        }

        if (shellEase_ > 0.0f) shellEase_ = std::max(0.0f, shellEase_ - dtSub * 6.5f);
        if (gustBase > 0.1f * invS && sub + 1 < substeps) mesh_->computeProxyNormals(pos_, norm_);
    }

    if (substeps == 0) {
        for (std::size_t i = 0; i < n; ++i) {
            if (invMass[i] == 0.0f) pos_[i] = pinCur_[i];
        }
    }
    mesh_->computeProxyNormals(pos_, norm_);

    std::uint32_t uwCount = 0, swCount = 0;
    for (std::size_t i = 0; i < n; ++i) {
        worldPos_[i] = ref.point(pos_[i]);
        if (hasWater && worldPos_[i].z < in.waterZ) ++uwCount;
        if (pinnedByGear_[i]) ++swCount;
        const std::uint8_t cm = contactMask_[i];
        if (cm & 16u) ++stats.shellVerts;
        if (cm & 4u) ++stats.limbVerts;
        if (cm & 8u) ++stats.groundVerts;
        if (cm & 32u) ++stats.hipVerts;
    }
    stats.underwaterShare = n ? float(uwCount) / float(n) : 0.0f;
    stats.sandwichedVerts = swCount;
    stats.maxShellPush = maxShellPush * sc;
    stats.maxGearPush = maxGearPush * sc;

    float maxSt = 1.0f, maxStAll = 1.0f;
    for (const auto& e : mesh_->structEdges) {
        if (e.restLen <= 0.15f) continue;
        const float r = len(pos_[e.b] - pos_[e.a]) / e.restLen;
        maxStAll = std::max(maxStAll, r);
        if (mesh_->freeWeight[e.a] >= 0.99f && mesh_->freeWeight[e.b] >= 0.99f) maxSt = std::max(maxSt, r);
    }
    stats.maxStretch = maxSt;
    stats.maxStretchCollar = maxStAll;

    prevRef_ = ref;
    prevCaps_ = curCaps_;
    if (shellActive && curShellPose.ok) prevShellPose_ = curShellPose;
    stats.stepMs = std::chrono::duration<float, std::milli>(clk::now() - t0).count();
}

void ClothSim::writeLocal(const M34&, float cameraDist, const SimParams& p,
                          std::vector<V3>& outProxyLocalPos, std::vector<V3>& outProxyLocalNorm) const {
    if (!init_ || !mesh_) return;
    const std::size_t n = mesh_->restPos.size();
    outProxyLocalPos.resize(n);
    outProxyLocalNorm.resize(n);

    float fade = 0.0f;
    if (p.fadeEnd > p.fadeStart && cameraDist > p.fadeStart) {
        fade = clamp01((cameraDist - p.fadeStart) / (p.fadeEnd - p.fadeStart));
    }
    const float alpha = std::clamp(accum_ / kStep, 0.0f, 1.0f);
    const bool havePrev = prevStepPos_.size() == n;
    for (std::size_t i = 0; i < n; ++i) {
        if (fade >= 0.999f) {
            outProxyLocalPos[i] = mesh_->restPos[i];
            outProxyLocalNorm[i] = mesh_->restNormal[i];
            continue;
        }
        V3 lp = (mesh_->freeWeight[i] > 0.0f && havePrev) ? (prevStepPos_[i] + (pos_[i] - prevStepPos_[i]) * alpha) : pos_[i];
        V3 ln = unitOr(norm_[i], mesh_->restNormal[i]);
        if (fade > 0.0f) {
            lp = lp + (mesh_->restPos[i] - lp) * fade;
            ln = unitOr(ln + (mesh_->restNormal[i] - ln) * fade, mesh_->restNormal[i]);
        }
        outProxyLocalPos[i] = lp;
        outProxyLocalNorm[i] = ln;
    }
}

}
