// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "rig_sim.h"

#include <cstdlib>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace dc {
namespace {
constexpr float kGravityAccel = 686.0f;
constexpr float kStep = 1.0f / 120.0f;
constexpr int kMaxSteps = 6;
constexpr int kIters = 6;
constexpr float kTeleportDist = 80.0f;
constexpr float kMaxSpeed = 500.0f;
constexpr float kMaxFrameAccel = 1600.0f;
constexpr float kMaxTurnRate = 5.0f;
constexpr float kLinInertia = 1.0f;
constexpr float kRotInertia = 1.0f;
constexpr float kBobInertia = 1.0f;
constexpr float kBobSmooth = 0.04f;
constexpr float kMaxBobSpeed = 260.0f;
constexpr float kMaxBobAccel = 2500.0f;
constexpr float kVelWindow = 0.09f;
constexpr float kVelSmooth = 0.08f;
constexpr float kAngSmooth = 0.05f;
constexpr float kPointRadius = 1.5f;
constexpr float kMeshRoom = 3.0f;
constexpr float kMaxGroundPush = 1.0f;
constexpr float kMaxPush = 0.6f;

constexpr float kDragN = 0.016f;
constexpr float kDragN0 = 0.35f;
constexpr float kDragT = 1.5f;
constexpr float kAmbient = 60.0f;
constexpr float kClingDrop = 0.75f;
constexpr float kClingPull = 0.45f;
constexpr float kClingFric = 12.0f;
constexpr float kClingPeel = 40.0f;
constexpr float kGust = 2.0f;
constexpr float kCohere = 0.5f;
constexpr float kRipple = 0.25f;
constexpr float kCushDist = 5.0f;
constexpr float kCush = 26.0f;

constexpr float kFwdRoom0 = 2.0f, kFwdRoom1 = 9.0f;
constexpr float kFarLoose = 0.85f;
constexpr float kFarKeep = 5.0f;
constexpr float kWingFrom = 13.0f, kWingFull = 24.0f;
constexpr float kFarFrom = 11.3f, kFarFull = 12.3f;
constexpr float kBentEase = 0.10f;
constexpr float kBentFrom = 0.36f, kBentFull = 0.60f;
constexpr float kShearGive = 1.07f;
constexpr float kShearFold = 0.72f;
constexpr float kBendFirst = 0.17f;
constexpr float kSideHold = 30.0f;
constexpr float kLieFrom = 0.50f;
constexpr float kLieFull = 0.80f;
constexpr float kLieRest = 25.0f;
constexpr float kLieDamp = 12.0f;
constexpr float kLieCalm = 0.8f;
constexpr float kLieRelease = 0.35f;
constexpr float kLieDriftSpeed = 180.0f;

constexpr float kRiseFrom = 200.0f;
constexpr float kRiseFull = 350.0f;

constexpr float kAirFrom = 0.0f;
constexpr float kAirFull = 0.10f;
constexpr float kAirRiseFrom = 60.0f;
constexpr float kAirRiseFull = 200.0f;
constexpr float kRiseRelease = 0.5f;
constexpr float kRiseTop = 0.3f;
constexpr float kRiseHem = 1.0f;
constexpr float kBendNext = 0.57f;

inline float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }
inline float smoothstep(float a, float b, float x) {
    const float t = clamp01((x - a) / std::max(b - a, 1e-6f));
    return t * t * (3.0f - 2.0f * t);
}

struct Basis { V3 c[3]; };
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

M34 shortestArc(const V3& a, const V3& b) {
    const V3 ax = cross(a, b);
    const float s = len(ax), c = dot(a, b);
    if (s < 1e-6f) return M34{};
    return axisAngle(ax * (1.0f / s), std::atan2(s, c));
}

using GearBox = GearLocal;

void prepareGear(const OuterGearBox& g, const M34& invRef, float invS, GearBox& out) {
    out.c = invRef.point(g.c);
    out.ax[0] = unitOr(invRef.vec(g.ax[0]), {1, 0, 0});
    out.ax[1] = unitOr(invRef.vec(g.ax[1]), {0, 1, 0});
    out.ax[2] = unitOr(invRef.vec(g.ax[2]), {0, 0, 1});
    out.h[0] = std::max(g.half.x * invS, 0.25f);
    out.h[1] = std::max(g.half.y * invS, 0.25f);
    out.h[2] = std::max(g.half.z * invS, 0.25f);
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
    out.tag = g.tag;
}

inline V3 closestOnSegment(const V3& p, const V3& a, const V3& b) {
    const V3 ab = b - a;
    const float l2 = dot(ab, ab);
    const float t = l2 > 1e-10f ? clamp01(dot(p - a, ab) / l2) : 0.0f;
    return a + ab * t;
}

}

bool RigSim::init(const std::vector<V3>& restPos, const std::vector<int>& hierParent) {
    init_ = false;
    rest_ = restPos;
    const std::size_t n = rest_.size();
    if (n < 2) return false;
    for (const auto& p : rest_) {
        if (!finite(p)) return false;
    }

    float zTop = -1e30f, zBot = 1e30f;
    for (const auto& p : rest_) {
        zTop = std::max(zTop, p.z);
        zBot = std::min(zBot, p.z);
    }
    const float H = zTop - zBot;

    std::vector<float> nn(n, 1e30f);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            if (i != j) nn[i] = std::min(nn[i], len(rest_[i] - rest_[j]));
        }
    }
    std::vector<float> sorted = nn;
    std::sort(sorted.begin(), sorted.end());
    const float sp = std::max(sorted[n / 2], 0.5f);

    parent_.assign(n, -1);
    std::size_t hierCount = 0;
    if (hierParent.size() == n) {
        for (int hp : hierParent) {
            if (hp >= 0 && std::size_t(hp) < n) ++hierCount;
        }
    }
    const bool useHier = hierCount * 2 >= n;
    for (std::size_t i = 0; i < n; ++i) {
        if (useHier) {
            const int hp = hierParent[i];
            if (hp >= 0 && std::size_t(hp) < n && std::size_t(hp) != i) parent_[i] = hp;
            continue;
        }

        float best = 1e30f;
        for (std::size_t j = 0; j < n; ++j) {
            if (j == i || rest_[j].z < rest_[i].z + 0.3f * sp) continue;
            const V3 d = rest_[j] - rest_[i];
            const float dist = len(d);
            if (dist > 3.0f * sp) continue;
            const float cost = dist + 2.0f * std::sqrt(d.x * d.x + d.y * d.y);
            if (cost < best) {
                best = cost;
                parent_[i] = int(j);
            }
        }
    }

    for (std::size_t i = 0; i < n; ++i) {
        int cur = int(i), hops = 0;
        while (cur >= 0 && parent_[cur] >= 0 && ++hops <= int(n)) cur = parent_[cur];
        if (hops > int(n)) parent_[i] = -1;
    }

    anchor_.assign(n, V3{});
    invMass_.assign(n, 0.0f);
    parentLen_.assign(n, 0.0f);
    drop_.assign(n, 0.0f);
    sideHold_.assign(n, 0.0f);
    rootCount_ = 0;
    for (std::size_t i = 0; i < n; ++i) {
        drop_[i] = H > 1e-3f ? clamp01((zTop - rest_[i].z) / H) : 0.0f;
        const float up = 1.0f - drop_[i];
        sideHold_[i] = 1.0f - std::exp(-kSideHold * up * up * kStep);
        if (parent_[i] >= 0) {
            invMass_[i] = 1.0f;
            parentLen_[i] = len(rest_[i] - rest_[parent_[i]]);
        } else {
            ++rootCount_;

            if (H > 10.0f && rest_[i].z < zTop - 0.3f * H) {
                parent_[i] = -2;
                anchor_[i] = {rest_[i].x, rest_[i].y, zTop};
                invMass_[i] = 1.0f;
                parentLen_[i] = zTop - rest_[i].z;
            }
        }
    }

    std::vector<int> depth(n, 0);
    for (std::size_t i = 0; i < n; ++i) {
        int cur = int(i), d = 0;
        while (cur >= 0 && parent_[cur] >= 0 && d <= int(n)) {
            cur = parent_[cur];
            ++d;
        }
        depth[i] = d;
    }
    order_.clear();
    for (std::uint32_t i = 0; i < n; ++i) {
        if (invMass_[i] > 0.0f) order_.push_back(i);
    }
    std::sort(order_.begin(), order_.end(), [&](std::uint32_t a, std::uint32_t b) {
        return depth[a] != depth[b] ? depth[a] < depth[b] : a < b;
    });
    freeCount_ = order_.size();
    if (freeCount_ == 0) return false;

    side_.clear();
    auto addSide = [&](std::uint32_t a, std::uint32_t b) {
        if (a > b) std::swap(a, b);
        if (invMass_[a] == 0.0f && invMass_[b] == 0.0f) return;
        if (parent_[a] == int(b) || parent_[b] == int(a)) return;
        for (const auto& l : side_) {
            if (l.a == a && l.b == b) return;
        }
        side_.push_back({a, b, len(rest_[a] - rest_[b])});
    };
    for (std::uint32_t i = 0; i < n; ++i) {
        int first = -1;
        float firstD = 1e30f;
        for (std::uint32_t j = 0; j < n; ++j) {
            if (j == i) continue;
            const V3 d = rest_[j] - rest_[i];
            const float dist = len(d);
            if (dist > 2.6f * sp || std::fabs(d.z) > 0.6f * dist) continue;
            if (dist < firstD) {
                firstD = dist;
                first = int(j);
            }
        }
        if (first < 0) continue;
        addSide(i, std::uint32_t(first));
        const V3 d1 = unitOr(rest_[first] - rest_[i], {1, 0, 0});
        int second = -1;
        float secondD = 1e30f;
        for (std::uint32_t j = 0; j < n; ++j) {
            if (j == i || int(j) == first) continue;
            const V3 d = rest_[j] - rest_[i];
            const float dist = len(d);
            if (dist > 2.6f * sp || std::fabs(d.z) > 0.6f * dist) continue;
            if (dot(unitOr(d, d1), d1) > 0.3f) continue;
            if (dist < secondD) {
                secondD = dist;
                second = int(j);
            }
        }
        if (second >= 0) addSide(i, std::uint32_t(second));
    }

    child_.assign(n, -1);
    nbrL_.assign(n, -1);
    nbrR_.assign(n, -1);
    nrm_.assign(n, V3{});
    for (std::size_t i = 0; i < n; ++i) {
        const int par = parent_[i];
        if (par < 0) continue;
        if (child_[par] < 0 || len2(rest_[i] - rest_[par]) < len2(rest_[child_[par]] - rest_[par])) child_[par] = int(i);
    }
    for (const auto& l : side_) {
        const std::uint32_t lo = rest_[l.a].x <= rest_[l.b].x ? l.a : l.b, hi = lo == l.a ? l.b : l.a;
        if (nbrR_[lo] < 0 || len2(rest_[hi] - rest_[lo]) < len2(rest_[nbrR_[lo]] - rest_[lo])) nbrR_[lo] = int(hi);
        if (nbrL_[hi] < 0 || len2(rest_[lo] - rest_[hi]) < len2(rest_[nbrL_[hi]] - rest_[hi])) nbrL_[hi] = int(lo);
    }

    shear_.clear();
    for (std::uint32_t i = 0; i < n; ++i) {
        const int par = parent_[i];
        if (par < 0 || invMass_[i] == 0.0f) continue;
        for (const int s : {nbrL_[par], nbrR_[par]}) {
            if (s < 0 || s == int(i)) continue;
            shear_.push_back({i, std::uint32_t(s), len(rest_[i] - rest_[s])});
        }
    }

    bend_.clear();
    for (std::uint32_t i = 0; i < n; ++i) {
        const int par = parent_[i];
        if (par < 0 || invMass_[i] == 0.0f) continue;
        const int gp = parent_[par];
        if (gp < 0) continue;
        bend_.push_back({i, std::uint32_t(gp), len(rest_[i] - rest_[gp])});
    }

    standOff_.assign(n, V3{});
    {
        std::vector<float> below(n, 0.0f);
        std::vector<V3> lean(n, V3{});
        std::vector<V3> childLean(n, V3{});
        for (auto it = order_.rbegin(); it != order_.rend(); ++it) {
            const std::uint32_t i = *it;
            below[i] += 1.0f;
            const int par = parent_[i];
            const V3 d = rest_[i] - (par >= 0 ? rest_[par] : anchor_[i]);
            V3 t{d.x, d.y, 0.0f};
            t *= 1.0f / std::max(-d.z, 0.35f * len(d) + 1e-4f);
            lean[i] = t * below[i];
            V3 b = lean[i] - childLean[i];
            const float bl = len(b);
            if (bl > 2.5f) b *= 2.5f / bl;
            standOff_[i] = b;
            if (par >= 0) {
                below[par] += below[i];
                childLean[par] += lean[i];
            }
        }
    }

    bendMin_.assign(n, -1.0f);
    linkDir_.assign(n, V3{0, 0, -1});
    for (std::size_t i = 0; i < n; ++i) {
        if (invMass_[i] == 0.0f) continue;
        const int par = parent_[i];
        const V3 link = unitOr(rest_[i] - (par >= 0 ? rest_[par] : anchor_[i]), {0, 0, -1});
        linkDir_[i] = link;
        float restAngle = 0.0f, extra;
        if (par >= 0 && invMass_[par] > 0.0f) {
            const int gp = parent_[par];
            const V3 ref = unitOr(rest_[par] - (gp >= 0 ? rest_[gp] : anchor_[par]), {0, 0, -1});
            restAngle = std::acos(std::clamp(dot(link, ref), -1.0f, 1.0f));
            extra = 0.96f;
        } else {
            extra = 1.40f;
        }
        bendMin_[i] = std::cos(std::min(restAngle + extra, 3.0f));
    }

    pos_ = rest_;
    old_ = rest_;
    vel_.assign(n, V3{});
    shownVel_.assign(n, V3{});
    stepStart_.assign(n, V3{});
    contact_.assign(n, 0);
    contactN_.assign(n, V3{});
    init_ = true;
    reset();
    return true;
}

void RigSim::setGap(std::vector<float> gap) {
    gap_ = std::move(gap);
    farOut_ = 0.0f;
    if (gap_.size() != rest_.size()) { gap_.clear(); return; }

    std::vector<float> back;
    for (std::uint32_t i : order_) {
        if (gap_[i] < 0.0f) gap_[i] = parent_[i] >= 0 ? std::max(gap_[parent_[i]], 0.0f) : 0.0f;
        if (invMass_[i] > 0.0f && drop_[i] > 0.15f && drop_[i] < 0.6f) back.push_back(gap_[i]);
    }
    if (back.size() < 6) { gap_.clear(); return; }
    std::nth_element(back.begin(), back.begin() + back.size() / 2, back.end());
    farOut_ = smoothstep(kFarFrom, kFarFull, back[back.size() / 2]);
}

void RigSim::reset() {
    if (!init_) return;
    pos_ = rest_;
    old_ = rest_;
    std::fill(vel_.begin(), vel_.end(), V3{});
    std::fill(shownVel_.begin(), shownVel_.end(), V3{});
    accum_ = 0.0f;
    lieHold_ = 0.0f;
    rise_ = 0.0f;
    hipSlope_ = 0.0f;
    free_ = 0.0f;
    airTime_ = 0.0f;
    hasPrev_ = false;
    resync_ = false;
    hasVel_ = false;
    hasBob_ = false;
    histCount_ = 0;
    velSmooth_ = {};
    angSmooth_ = {};
    bobVel_ = {};
}

void RigSim::step(float dt, const FrameInput& in, const SimParams& p, StepStats& stats) {
    using clk = std::chrono::steady_clock;
    const auto t0 = clk::now();
    stats = StepStats{};
    if (!init_ || !finiteM(in.spine2World)) return;
    M34 invRef{};
    if (!invertAffine(in.spine2World, invRef)) return;
    steadyShoulders_ = p.steadyShoulders;
    clampZ_ = spineZ_ + clampHeight(p.shoulderClampHeight);

    dt = std::clamp(dt, 1e-4f, 0.05f);
    const std::size_t n = rest_.size();
    const M34& ref = in.spine2World;
    const float sc = std::max(uniformScale(ref), 1e-3f);
    const float invS = 1.0f / sc;
    const Basis basis = basisOf(ref);

    const bool resync = resync_;
    resync_ = false;
    if (!hasPrev_ || resync) {
        prevRef_ = ref;
        hasPrev_ = true;
    }
    if (resync) velSmooth_ = {};

    const V3 org = ref.trans();
    const bool teleported = len(org - prevRef_.trans()) > kTeleportDist;
    if (teleported || resync) {
        histCount_ = 0;
        hasVel_ = false;
        hasBob_ = false;
        bobVel_ = {};
        angSmooth_ = {};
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

    V3 turnAxis{0, 0, 1};
    float turnRate = len(angSmooth_);
    if (turnRate > 1e-5f) {
        turnAxis = angSmooth_ * (1.0f / turnRate);
        turnRate = std::min(turnRate, kMaxTurnRate);
    } else {
        turnRate = 0.0f;
    }
    const float inertia = clamp01(p.inertia);

    if (teleported) {
        pos_ = rest_;
        old_ = rest_;
        std::fill(vel_.begin(), vel_.end(), V3{});
        std::fill(shownVel_.begin(), shownVel_.end(), V3{});
    }

    struct Cap { V3 a, b; float r; bool arm; bool mount; };
    Cap caps[48];
    std::uint32_t nCaps = 0;
    capsLocal_.clear();
    for (const auto& c : in.capsules) {
        capsLocal_.push_back({invRef.point(c.a), invRef.point(c.b), c.r * invS, (c.flags & kColArm) != 0, (c.flags & kColLeg) != 0,
                              (c.flags & kColMount) != 0});
        if (nCaps >= 48) break;
        caps[nCaps++] = {invRef.point(c.a), invRef.point(c.b),
                         c.r * invS + ((c.flags & kColTorso) ? p.bodyMargin : p.limbMargin) * invS + kPointRadius * invS +
                             ((c.flags & kColLeg) ? (dense_ ? 1.5f : kMeshRoom) * invS : 0.0f),
                         (c.flags & kColArm) != 0, (c.flags & kColMount) != 0};
    }

    struct LocalPlane { V3 p, n; float rad; };
    LocalPlane planes[8];
    std::uint32_t nPlanes = 0;
    for (const auto& pl : in.planes) {
        if (nPlanes >= 8) break;
        planes[nPlanes++] = {invRef.point(pl.p), unitOr(invRef.vec(pl.n), {0, 0, 1}), pl.rad * invS};
    }

    TorsoShell::Frame shellFrame{};
    if (in.hasShell && in.shell && in.shell->ok()) {
        M34 localBones[TorsoShell::kBones];
        for (int b = 0; b < TorsoShell::kBones; ++b) localBones[b] = invRef.mul(in.shellBones[b]);
        TorsoShell::Pose sp{};
        in.shell->pose(localBones, sp);
        if (sp.ok) in.shell->frame(sp, shellFrame);
    }
    if (shellHint_.size() != n) shellHint_.assign(n, 0);

    const V3 downL = unitOr(toBody(basis, {0.0f, 0.0f, 1.0f}), {0, 0, 1}) * -1.0f;
    const float bent = dense_ ? smoothstep(kBentFrom, kBentFull, downL.y) * smoothstep(0.30f, 0.50f, -downL.z) : 0.0f;
    float hipZ = 0.0f, slope = 0.0f;
    if (in.hasShell && (bent > 0.0f || hipSlope_ > 0.0f)) {
        hipZ = invRef.point(in.shellBones[0].trans()).z;
        slope = bent * downL.y / std::max(-downL.z, 0.3f);
        if (!std::isfinite(hipZ) || !std::isfinite(slope)) hipZ = slope = 0.0f;
    }
    hipSlope_ += (slope - hipSlope_) * (1.0f - std::exp(-dt / kBentEase));
    if (teleported || hipSlope_ < 1e-3f) hipSlope_ = slope;
    const float hipSlope = hipSlope_;
    auto wing = [&](std::uint32_t i) { return smoothstep(kWingFrom, kWingFull, std::fabs(rest_[i].x) / invS); };
    auto forwardLimit = [&](std::uint32_t i, float z) {
        const float in = farOut_ > 0.0f ? farOut_ * wing(i) * std::max(gap_[i] - kFarKeep, 0.0f) : 0.0f;
        return rest_[i].y + in + (kFwdRoom0 + kFwdRoom1 * drop_[i]) * invS + std::max(hipZ - z, 0.0f) * hipSlope;
    };
    const float shellMargin = (p.bodyMargin + (dense_ ? 0.4f : kMeshRoom)) * invS;

    GearBox gears[kMaxOuterGear];
    std::uint32_t nGear = 0;
    if (p.outerGearSandwich) {
        nGear = std::min(in.outerGearCount, kMaxOuterGear);
        for (std::uint32_t g = 0; g < nGear; ++g) prepareGear(in.outerGear[g], invRef, invS, gears[g]);
    }
    gearLocal_.assign(gears, gears + nGear);

    holdW_.assign(rest_.size(), 0.0f);
    holdY_.assign(rest_.size(), 0.0f);
    {
        const float gm = p.gearMargin * invS, ft = 10.0f * invS;
        for (std::size_t i = 0; i < rest_.size(); ++i) {
            for (std::uint32_t g = 0; g < nGear; ++g) {
                float yIn, yOut, w;
                if (!gearInnerY(gears[g], rest_[i], gm, ft, yIn, yOut, w)) continue;
                if (!dense_) w *= 1.0f - smoothstep(0.35f, 0.7f, drop_[i]);
                if (w <= 0.0f) continue;
                const float y = std::max(rest_[i].y, yIn + kPointRadius * invS);
                holdY_[i] = holdW_[i] > 0.0f ? std::max(holdY_[i], y) : y;
                holdW_[i] = std::max(holdW_[i], w);
            }
        }
    }

    struct HipBox { V3 c; V3 ax[3]; float lim[3]; V3 out; };
    HipBox hips[kMaxHipGear];
    std::uint32_t nHip = 0;
    for (std::uint32_t g = 0; g < std::min(in.hipGearCount, kMaxHipGear); ++g) {
        const OuterGearBox& hb = in.hipGear[g];
        HipBox h;
        h.c = invRef.point(hb.c);
        if (!finite(h.c)) continue;
        h.ax[0] = unitOr(invRef.vec(hb.ax[0]), {1, 0, 0});
        h.ax[1] = unitOr(invRef.vec(hb.ax[1]), {0, 1, 0});
        h.ax[2] = unitOr(invRef.vec(hb.ax[2]), {0, 0, 1});
        const float pad = (p.gearMargin + kPointRadius) * invS;
        h.lim[0] = std::max(hb.half.x * invS, 0.25f) + pad;
        h.lim[1] = std::max(hb.half.y * invS, 0.25f) + pad;
        h.lim[2] = std::max(hb.half.z * invS, 0.25f) + pad;
        h.out = {0,-1,0};
        hips[nHip++] = h;
    }

    int steps = int((accum_ + dt) / kStep + 1e-3f);
    if (steps > kMaxSteps) {
        steps = kMaxSteps;
        accum_ = 0.0f;
    } else {
        accum_ = std::max(0.0f, accum_ + dt - float(steps) * kStep);
    }
    const float h = kStep;
    const float invH = 1.0f / h;

    const float wet = clamp01(in.wetness);
    const float gravEff = kGravityAccel * p.gravity * (1.0f + p.wetWeight * wet) * invS;
    const V3 gDir = unitOr(toBody(basis, {0.0f, 0.0f, 1.0f}), {0, 0, 1}) * -1.0f;

    auto liftUp = [&gDir](const V3& a, const V3& b) {
        const V3 ax = unitOr(b - a, V3{0.0f, 1.0f, 0.0f});
        const V3 upW = gDir * -1.0f;
        return unitOr(upW - ax * dot(upW, ax), upW);
    };

    lieHold_ = std::max(smoothstep(kLieFrom, kLieFull, -gDir.y), lieHold_ * std::exp(-dt / kLieRelease));
    if (teleported) lieHold_ = 0.0f;
    const float lying = lieHold_;

    const float settle = dense_ && steadyShoulders_ ?
        0.22f * clamp01((clampZ_ - spineZ_) * .125f) * clamp01(1.f - len(velSmooth_) / 60.f) : 0.f;
    const float dampAir = std::exp(-(0.2f * p.damping + p.wetDamping * wet + kLieDamp * lying + settle) * h);
    const float dampWater = std::exp(-p.waterDrag * h);

    const float lull = 1.0f + 0.45f * std::sin(in.simTime * 0.61f + 0.3f) * std::sin(in.simTime * 0.23f + 1.9f) +
                       0.2f * std::sin(in.simTime * 1.37f);
    V3 airL = toBody(basis, in.windWorld * (p.windResponse * lull) - velSmooth_ * p.moveWind) * invS;

    if (in.inAir && liftOk_ && p.moveWind < 1.0f && velSmooth_.z < 0.0f)
        airL += toBody(basis, V3{0.0f, 0.0f, -velSmooth_.z * (1.0f - p.moveWind)}) * invS;
    airL *= 1.0f - kLieCalm * lying;
    {
        const float al = len(airL), lim = p.maxAirSpeed * invS;
        if (al > lim && al > 1e-4f) airL *= lim / al;
        airL *= 1.0f / (1.0f + p.wetWindDrag * wet);
    }
    const float airMag = len(airL) * sc;

    airTime_ = in.inAir ? airTime_ + dt : 0.0f;
    const float fade = std::exp(-dt / kRiseRelease);
    const float airUp = dot(airL, gDir * -1.0f) * sc;
    const float lift = in.inAir ? smoothstep(kAirRiseFrom, kAirRiseFull, airUp) : smoothstep(kRiseFrom, kRiseFull, airUp);
    rise_ = liftOk_ ? std::max(lift, rise_ * fade) : 0.0f;
    free_ = liftOk_ ? std::max(in.inAir ? smoothstep(kAirFrom, kAirFull, airTime_) : 0.0f, free_ * fade) : 0.0f;
    if (teleported) rise_ = free_ = airTime_ = 0.0f;
    const float ease = std::max(rise_, free_);

    const float windGate = smoothstep(8.0f, 50.0f, airMag);
    const float gustAmp = airMag * p.gustStrength * kGust * (1.0f - 0.72f * wet) * windGate * invS;
    const float gustHz = p.gustFreq * (0.8f + 0.35f * std::min(airMag / 250.0f, 1.6f));
    const float om1 = 6.2831853f * gustHz * 0.5f, om2 = 6.2831853f * gustHz * 0.83f, om3 = 6.2831853f * gustHz * 0.29f,
                om4 = 6.2831853f * gustHz * 1.45f;

    const float ambAcc = kAmbient * p.gustStrength * (1.0f - 0.72f * wet) * invS;

    const float stiffW = std::max(p.wetStiffen, 0.0f) * wet;
    const float cling = clamp01(p.wetStick) * wet;

    const float bendPull = 0.03f + 0.25f * clamp01(p.bendStiffness + stiffW);
    const float foldTighten = clamp01(0.6f * stiffW);

    const float standShare = 1.0f - kClingDrop * cling;
    const float clingAcc = kClingPull * cling * gravEff;
    const float dragN = kDragN / (1.0f + p.wetWeight * wet);
    const float dragN0 = kDragN0, dragT = kDragT;

    const float restRate = 0.1f + 1.0f * clamp01(p.bendStiffness) + 30.0f * std::max(p.restFollow, 0.0f) + kLieRest * lying;
    const float restPull = 1.0f - std::exp(-restRate * h);

    const float stepShare = steps > 0 ? 1.0f / float(steps) : 0.0f;
    const float inertiaNow = inertia * (1.0f - kLieCalm * lying);
    const V3 accelImpulse = toBody(basis, dVel * kLinInertia + dBobW * kBobInertia) * (-inertiaNow * invS * stepShare);
    const float turnStep = turnRate * h * inertiaNow * kRotInertia;
    const M34 turnM = axisAngle(turnAxis, turnStep);
    const bool doTurn = turnStep > 1e-6f;

    V3 hitDv{};
    if (len2(in.hitKick) > 1e-4f && p.hitResponse > 0.0f) hitDv = toBody(basis, in.hitKick) * (p.hitResponse * invS);

    const float wzx = ref.m[2][0], wzy = ref.m[2][1], wzz = ref.m[2][2], wzt = ref.m[2][3];
    const bool hasWater = in.waterZ > -1e29f;
    const float groundMargin = p.groundMargin * invS;
    const float gearMargin = p.gearMargin * invS;
    const float feath = (dense_ ? 4.0f : 2.0f) * invS;

    for (int s = 0; s < steps; ++s) {
        stepStart_ = pos_;
        const float simT = in.simTime + h * float(s);

        for (std::uint32_t i : order_) {
            const int par = parent_[i], ch = child_[i], l = nbrL_[i], r = nbrR_[i];
            V3 nrm{};
            if (l >= 0 || r >= 0) {
                const V3 down = (ch >= 0 ? pos_[ch] : pos_[i]) - (par >= 0 ? pos_[par] : anchor_[i]);
                const V3 across = (r >= 0 ? pos_[r] : pos_[i]) - (l >= 0 ? pos_[l] : pos_[i]);
                nrm = unitOr(cross(down, across), V3{});
            }
            nrm_[i] = nrm;
        }

        const float swell = 0.72f + 0.28f * std::sin(simT * 0.83f) * std::sin(simT * 0.31f + 1.1f);

        for (std::uint32_t i : order_) {
            V3 cur = pos_[i];
            const float motion = steadyShoulders_ ? shoulderMotion(rest_[i].z - clampZ_) : 1.0f;
            if (motion == 0.0f) {
                old_[i] = pos_[i] = rest_[i];
                vel_[i] = contactN_[i] = {};
                contact_[i] = 0;
                continue;
            }
            V3 v = vel_[i] + (s == 0 ? hitDv * motion : V3{});
            if (doTurn) {
                cur = motion == 1.0f ? turnM.vec(cur) : cur + (turnM.vec(cur) - cur) * motion;
                v = motion == 1.0f ? turnM.vec(v) : v + (turnM.vec(v) - v) * motion;
            }
            const bool underWater = hasWater && (wzx * cur.x + wzy * cur.y + wzz * cur.z + wzt) < in.waterZ;
            V3 acc{};
            if (underWater) {
                v = (v + frameVelL) * dampWater - frameVelL;
                acc = gDir * (-kGravityAccel * p.buoyancy * 0.35f * invS);
            } else {
                v *= dampAir;
                const V3 rel = airL * motion - v;
                const V3 nrm = nrm_[i];
                if (len2(nrm) > 0.5f) {
                    float rn = dot(rel, nrm);
                    const V3 relT = rel - nrm * rn;
                    if (gustAmp > 0.0f) {
                        const float drop = drop_[i], xL = rest_[i].x * sc;
                        const float wave = 0.55f * std::sin(om1 * simT - drop * 6.0f + xL * 0.03f) +
                                           0.40f * std::sin(om2 * simT - drop * 9.5f - xL * 0.05f + 1.7f) +
                                           0.30f * std::sin(om3 * simT - drop * 3.5f + xL * 0.07f + 0.6f) +
                                           kRipple * std::sin(om4 * simT - drop * 11.0f + xL * 0.08f + 2.9f);
                        rn += gustAmp * motion * swell * wave * (0.3f + 0.7f * drop);
                    }

                    const float kN = dragN * std::fabs(rn) * sc + dragN0;
                    v += nrm * (rn * (1.0f - 1.0f / (1.0f + kN * h)));
                    v += relT * (1.0f - std::exp(-dragT * h));
                    if (ambAcc > 0.0f) {
                        const float drop = drop_[i], xL = rest_[i].x * sc;
                        v += nrm * (ambAcc * motion * (0.25f + 0.75f * drop) * h *
                                    (0.55f * std::sin(1.19f * simT - drop * 3.0f + xL * 0.03f) +
                                     0.45f * std::sin(2.07f * simT - drop * 5.5f - xL * 0.05f + 2.1f)));
                    }
                } else {
                    const float kAir = 0.8f + 0.0035f * len(rel) * sc;
                    v += rel * (1.0f - std::exp(-kAir * h));
                }
                acc = gDir * gravEff + V3{standOff_[i].x, standOff_[i].y * (farOut_ > 0.0f ? 1.0f - kFarLoose * farOut_ * wing(i) : 1.0f), 0.0f} * (gravEff * standShare);
                acc.y += clingAcc * (0.35f + 0.65f * drop_[i]);

                const float gap = forwardLimit(i, cur.z) - cur.y;
                if (v.y > 0.0f && gap < kCushDist * invS) {
                    const float c = 1.0f - std::max(gap, 0.0f) / (kCushDist * invS);
                    v.y /= 1.0f + kCush * c * c * h;
                }
            }
            v += acc * h + accelImpulse * motion;
            const float spd = len(v);
            if (spd > kMaxSpeed) v *= kMaxSpeed / spd;

            V3 drift = (rest_[i] - cur) * restPull;

            drift.x += (rest_[i].x - cur.x) * sideHold_[i];
            if (lying > 0.0f) {
                const float dl = len(drift), lim = kLieDriftSpeed * invS * h;
                if (dl > lim) drift *= lim / dl;
            }
            old_[i] = cur + drift;
            pos_[i] = cur + drift + v * h;
            contact_[i] = 0;
            contactN_[i] = {};
        }

        for (int it = 0; it < kIters; ++it) {
            for (std::uint32_t i : order_) {
                const int par = parent_[i];

                const bool parFree = par >= 0 && invMass_[par] > 0.0f &&
                                     (!steadyShoulders_ || rest_[par].z < clampZ_);
                const V3 pp = par >= 0 ? pos_[par] : anchor_[i];
                const V3 d = pos_[i] - pp;
                const float L = len(d);
                if (L < 1e-6f) continue;
                const V3 corr = d * ((L - parentLen_[i]) / L);
                if (parFree) {
                    pos_[i] -= corr * 0.5f;
                    pos_[par] += corr * 0.5f;
                } else {
                    pos_[i] -= corr;
                }
            }

            for (const auto& l : side_) {
                const V3 d = pos_[l.b] - pos_[l.a];
                const float L = len(d);
                if (L < 1e-6f) continue;
                float target = L;
                if (L > l.rest) target = l.rest;
                else if (L < 0.85f * l.rest) target = 0.85f * l.rest;
                else continue;
                const float wa = invMass_[l.a], wb = invMass_[l.b];
                const V3 corr = d * (0.5f * (L - target) / (L * (wa + wb)));
                pos_[l.a] += corr * wa;
                pos_[l.b] -= corr * wb;
            }

            for (const auto& l : shear_) {
                const V3 d = pos_[l.b] - pos_[l.a];
                const float L = len(d), lim = kShearGive * l.rest, low = kShearFold * l.rest;
                if (L < 1e-6f) continue;
                float c;
                if (L > lim) c = L - lim;
                else if (L < low) c = 0.5f * (L - low);
                else continue;
                const float wa = invMass_[l.a], wb = invMass_[l.b];
                const V3 corr = d * (c / (L * (wa + wb)));
                pos_[l.a] += corr * wa;
                pos_[l.b] -= corr * wb;
            }

            for (const auto& l : side_) {
                const float da = pos_[l.a].y - rest_[l.a].y, db = pos_[l.b].y - rest_[l.b].y;
                const float lim = kCohere * l.rest;
                const float over = std::fabs(da - db) - lim;
                if (over <= 0.0f) continue;
                const float wa = invMass_[l.a], wb = invMass_[l.b];
                const float c = 0.3f * (da > db ? over : -over) / (wa + wb);
                pos_[l.a].y -= c * wa;
                pos_[l.b].y += c * wb;
            }

            for (const auto& l : bend_) {
                const V3 d = pos_[l.b] - pos_[l.a];
                const float L = len(d);
                if (L >= l.rest || L < 1e-6f) continue;
                const float wa = invMass_[l.a], wb = invMass_[l.b];
                const V3 corr = d * (bendPull * (L - l.rest) / (L * (wa + wb)));
                pos_[l.a] += corr * wa;
                pos_[l.b] -= corr * wb;
            }

            for (std::uint32_t i : order_) {
                const int par = parent_[i];
                const V3 pp = par >= 0 ? pos_[par] : anchor_[i];
                V3 ref;
                const float cMin = bendMin_[i] + (1.0f - bendMin_[i]) * foldTighten;
                if (par >= 0 && invMass_[par] > 0.0f) {
                    const int gp = parent_[par];
                    ref = unitOr(pp - (gp >= 0 ? pos_[gp] : anchor_[par]), {0, 0, -1});
                } else {
                    ref = unitOr(rest_[i] - (par >= 0 ? rest_[par] : anchor_[i]), {0, 0, -1});
                }
                const V3 d = pos_[i] - pp;
                const float L = len(d);
                if (L < 1e-5f) continue;
                const float c = dot(d, ref) / L;
                if (c >= cMin) continue;
                const V3 side = unitOr(d - ref * dot(d, ref), {0, -1, 0});
                pos_[i] = pp + (ref * cMin + side * std::sqrt(1.0f - cMin * cMin)) * L;
            }

            if (dense_ && gDir.z<-.12f) {
                const float upright=smoothstep(.55f,.9f,-gDir.z)*(1.f-lying);

                const float bank=smoothstep(.12f,.45f,-gDir.z)*(1.f-lying)*(1.f-ease);
                for (auto i:order_) {
                    const int par=parent_[i];
                    const V3 pp=par>=0 ? pos_[par] : anchor_[i];
                    const float drop=(par>=0 ? rest_[par].z : anchor_[i].z)-rest_[i].z;
                    if (drop<.5f || (hasWater && ref.point(pos_[i]).z<in.waterZ)) continue;
                    auto d=pos_[i]-pp;

                    const float down=drop*((.45f-.12f*drop_[i])*(1.f-ease)-rise_*(kRiseTop+(kRiseHem-kRiseTop)*drop_[i]));
                    auto descend=[&](V3 axis,float target,float blend) {
                        const float old=dot(d,axis);
                        if (old>=target || blend<=0) return;
                        const float next=old+(target-old)*blend;
                        auto side=d-axis*old;
                        const float r2=len2(side);
                        if (r2>.001f) side*=std::sqrt(std::clamp(1.f+(old*old-next*next)/r2,.25f,1.21f));
                        d=side+axis*next;
                    };
                    descend({0,0,-1},down,upright);

                    const V3 mid=d;
                    descend(gDir,.26f*drop,bank);
                    old_[i]+=d-mid;
                    pos_[i]=pp+d;
                }
            }

            for (std::uint32_t i : order_) {
                V3& x = pos_[i];

                if (steadyShoulders_) {
                    const float motion = shoulderMotion(rest_[i].z - clampZ_);
                    if (motion == 0.0f) x = rest_[i];
                    else if (motion < 1.0f) x += (rest_[i] - x) * (0.005f * (1.0f - motion));
                }

                const float gearW = holdW_[i] * ((contact_[i] & 4u) ? 0.25f : 1.0f);
                if (gearW > 0.0f) {
                    const V3 home{rest_[i].x, holdY_[i], rest_[i].z};
                    V3 d = (home - x) * gearW;
                    const float l = len(d), lim = 2.0f * kMaxPush * invS;
                    if (l > lim) d *= lim / l;
                    x += d;
                    old_[i] += d;
                    if (gearW > 0.3f) contact_[i] |= 2u;
                }

                if (shellFrame.ok) {
                    V3 q = x, cn{};
                    bool close = false;
                    const float mv = in.shell->push(shellFrame, q, shellMargin, 0.0f, cn, shellHint_[i], close);
                    if (mv > 0.0f && finite(q) && dense_) {
                        V3 d = q - x;

                        if (gearW > 0.0f) d = d + (V3{0.0f, -len(d), 0.0f} - d) * gearW;
                        const float l = len(d), lim = kMaxPush * invS;
                        if (l > lim) d *= lim / l;
                        x += d;
                        contact_[i] |= 1u | 16u;
                        contactN_[i] += cn;
                    } else if (mv > 0.0f && finite(q) && x.y > q.y) {
                        x.y -= std::min(x.y - q.y, kMaxPush * invS);
                        contact_[i] |= 1u | 16u;
                        contactN_[i] += V3{0.0f, -1.0f, 0.0f};
                    }
                }

                const float fwdLim = forwardLimit(i, x.z);
                if (x.y > fwdLim) {
                    x.y = fwdLim;
                    contact_[i] |= 1u;
                    contactN_[i] += V3{0.0f, -1.0f, 0.0f};
                }

                for (std::uint32_t hI = 0; hI < nHip; ++hI) {
                    const HipBox& hb = hips[hI];
                    const V3 rel = x - hb.c;
                    float u[3];
                    u[0] = dot(rel, hb.ax[0]);
                    if (std::fabs(u[0]) >= hb.lim[0]) continue;
                    u[1] = dot(rel, hb.ax[1]);
                    if (std::fabs(u[1]) >= hb.lim[1]) continue;
                    u[2] = dot(rel, hb.ax[2]);
                    if (std::fabs(u[2]) >= hb.lim[2]) continue;
                    float t = 1e30f;
                    for (int k = 0; k < 3; ++k) {
                        const float o = dot(hb.out, hb.ax[k]);
                        if (std::fabs(o) < 1e-4f) continue;
                        t = std::min(t, ((o > 0.0f ? hb.lim[k] : -hb.lim[k]) - u[k]) / o);
                    }
                    if (!(t > 0.0f) || t > 1e29f) continue;
                    x.y -= std::min(t, kMaxPush * invS);
                    contact_[i] |= 1u | 32u;
                    contactN_[i] += V3{0.0f, -1.0f, 0.0f};
                }

                for (std::uint32_t c = 0; c < nCaps; ++c) {
                    const Cap& cc = caps[c];
                    const V3 cl = closestOnSegment(x, cc.a, cc.b);
                    const V3 d = x - cl;
                    const float d2 = dot(d, d);
                    if (d2 >= cc.r * cc.r) continue;
                    const float dl = std::sqrt(d2);
                    const float ny = dl > 1e-5f ? d.y / dl : -1.0f;
                    if (cc.mount) {
                        const V3 up = liftUp(cc.a, cc.b);
                        const float hc = dot(d, up);
                        const V3 lat = d - up * hc;
                        const float l2 = dot(lat, lat);
                        if (l2 >= cc.r * cc.r) continue;
                        const float t = std::sqrt(cc.r * cc.r - l2) - hc;
                        if (t <= 0.0f) continue;
                        x += up * std::min(t, kMaxPush * invS);
                        contact_[i] |= 1u | 4u;
                        contactN_[i] += up;
                        continue;
                    }
                    if (cc.arm || dense_) {
                        const V3 nrm = dl > 1e-5f ? d * (1.0f / dl) : V3{0.0f, -1.0f, 0.0f};
                        x += nrm * std::min(cc.r - dl, kMaxPush * invS);
                        contact_[i] |= 1u | 4u;
                        contactN_[i] += nrm;
                        continue;
                    }
                    if (ny > 0.5f) continue;
                    x.y -= std::min((cc.r - dl) / std::max(-ny, 0.4f), kMaxPush * invS);
                    contact_[i] |= 1u | 4u;
                    contactN_[i] += V3{0.0f, -1.0f, 0.0f};
                }

                for (std::uint32_t k = 0; k < nPlanes; ++k) {
                    const LocalPlane& pl = planes[k];
                    const V3 rel = x - pl.p;
                    const float d = dot(rel, pl.n);
                    if (d >= groundMargin) continue;
                    if (pl.rad < 1e5f && len2(rel - pl.n * d) > pl.rad * pl.rad) continue;

                    x += pl.n * std::min(groundMargin - d, kMaxGroundPush * invS);
                    contact_[i] |= 1u | 8u;
                    contactN_[i] += pl.n;
                }
            }
        }

        const float fric = std::exp(-(1.5f + kClingFric * cling) * h);
        const float peel = 1.0f - std::exp(-kClingPeel * cling * h);
        const float gearFric = std::exp(-(2.0f + 3.0f * p.gearFriction) * h);
        for (std::uint32_t i : order_) {
            V3 v = (pos_[i] - old_[i]) * invH;
            const std::uint8_t cm = contact_[i];
            if (cm) {
                const float n2 = len2(contactN_[i]);
                if ((cm & 1u) && n2 > 1e-6f) {
                    const V3 cn = contactN_[i] * (1.0f / std::sqrt(n2));
                    const float vn = dot(v, cn);
                    if (vn < 0.0f) v -= cn * vn;
                    else {
                        float out = vn;
                        if (out > 30.0f * invS) out = 30.0f * invS;
                        out -= out * peel;
                        v -= cn * (vn - out);
                    }
                }
                v *= (cm & 2u) ? gearFric : fric;
            }
            const float spd = len(v);
            if (spd > kMaxSpeed) v *= kMaxSpeed / spd;
            vel_[i] = finite(v) ? v : V3{};
            if (!finite(pos_[i])) {
                pos_[i] = rest_[i];
                vel_[i] = {};
            }
        }
    }
    if (steps > 0) {
        for (std::size_t i = 0; i < n; ++i) {
            V3 v = (pos_[i] - stepStart_[i]) * invH;
            const float spd = len(v);
            if (spd > kMaxSpeed) v *= kMaxSpeed / spd;
            shownVel_[i] = finite(v) ? v : V3{};
        }
    }

    std::uint32_t uw = 0;
    float maxSt = 1.0f;
    for (std::uint32_t i : order_) {
        const std::uint8_t cm = contact_[i];
        if (cm & 2u) ++stats.sandwichedVerts;
        if (cm & 4u) ++stats.limbVerts;
        if (cm & 16u) ++stats.shellVerts;
        if (cm & 8u) ++stats.groundVerts;
        if (cm & 32u) ++stats.hipVerts;
        if (hasWater && ref.point(pos_[i]).z < in.waterZ) ++uw;
        const V3 pp = parent_[i] >= 0 ? pos_[parent_[i]] : anchor_[i];
        if (parentLen_[i] > 0.15f) maxSt = std::max(maxSt, len(pos_[i] - pp) / parentLen_[i]);
    }
    stats.underwaterShare = freeCount_ ? float(uw) / float(freeCount_) : 0.0f;
    {
        float hem = 0.0f;
        int nh = 0;
        for (std::uint32_t i : order_) {
            if (drop_[i] < 0.9f) continue;
            hem += (rest_[i].y - pos_[i].y) * sc;
            ++nh;
        }
        stats.hemOut = nh ? hem / float(nh) : 0.0f;
        stats.bodySpeed = len(velSmooth_);
        stats.airSpeed = airMag;
    }
    stats.maxStretch = maxSt;
    stats.maxStretchCollar = maxSt;
    prevRef_ = ref;
    (void)n;
    stats.stepMs = std::chrono::duration<float, std::milli>(clk::now() - t0).count();
}

void RigSim::pose(std::vector<M34>& out) const {
    const std::size_t n = rest_.size();
    out.assign(n, M34{});
    if (!init_) return;
    auto shown = [&](std::size_t i) { return invMass_[i] > 0.0f ? pos_[i] + shownVel_[i] * accum_ : rest_[i]; };
    const bool sheet = child_.size() == n && nbrL_.size() == n && nbrR_.size() == n;
    for (std::size_t i = 0; i < n; ++i) {
        if (invMass_[i] == 0.0f) continue;

        if (steadyShoulders_ && shoulderMotion(rest_[i].z - clampZ_) == 0.0f) {
            const V3 d = pos_[i] - rest_[i];
            out[i].m[0][3] = d.x;
            out[i].m[1][3] = d.y;
            out[i].m[2][3] = d.z;
            continue;
        }
        const V3 x = shown(i);
        const int par = parent_[i];
        const V3 restPP = par >= 0 ? rest_[par] : anchor_[i];
        const V3 curPP = par >= 0 ? shown(std::size_t(par)) : anchor_[i];
        M34 r{};
        bool framed = false;
        if (sheet && (nbrL_[i] >= 0 || nbrR_[i] >= 0)) {
            const int ch = child_[i], l = nbrL_[i], rt = nbrR_[i];
            const V3 d0 = (ch >= 0 ? rest_[ch] : rest_[i]) - restPP;
            const V3 a0 = (rt >= 0 ? rest_[rt] : rest_[i]) - (l >= 0 ? rest_[l] : rest_[i]);
            const V3 d1 = (ch >= 0 ? shown(std::size_t(ch)) : x) - curPP;
            const V3 a1 = (rt >= 0 ? shown(std::size_t(rt)) : x) - (l >= 0 ? shown(std::size_t(l)) : x);
            const V3 n0 = cross(d0, a0), n1 = cross(d1, a1);
            if (len2(n0) > 1e-8f && len2(n1) > 1e-8f && len2(d0) > 1e-8f && len2(d1) > 1e-8f) {
                const V3 e0 = unitOr(d0, {0, 0, -1}), f0 = unitOr(n0, {0, -1, 0}), g0 = cross(e0, f0);
                const V3 e1 = unitOr(d1, {0, 0, -1}), f1 = unitOr(n1, {0, -1, 0}), g1 = cross(e1, f1);

                const float E1[3] = {e1.x, e1.y, e1.z}, F1[3] = {f1.x, f1.y, f1.z}, G1[3] = {g1.x, g1.y, g1.z};
                const float E0[3] = {e0.x, e0.y, e0.z}, F0[3] = {f0.x, f0.y, f0.z}, G0[3] = {g0.x, g0.y, g0.z};
                for (int a = 0; a < 3; ++a) {
                    for (int c = 0; c < 3; ++c) r.m[a][c] = E1[a] * E0[c] + F1[a] * F0[c] + G1[a] * G0[c];
                }
                framed = true;
            }
        }
        if (!framed) {
            const V3 a = unitOr(rest_[i] - restPP, {0, 0, -1});
            const V3 b = unitOr(x - curPP, a);
            r = shortestArc(a, b);
        }

        const V3 rr = r.vec(rest_[i]);
        r.m[0][3] = x.x - rr.x;
        r.m[1][3] = x.y - rr.y;
        r.m[2][3] = x.z - rr.z;
        if (finiteM(r)) out[i] = r;
    }
}

}
