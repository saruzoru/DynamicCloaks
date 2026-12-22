// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "sheet_sim.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace dc {
namespace {
constexpr float kColSpacing = 7.0f;
constexpr float kRowSpacing = 7.0f;
constexpr float kMaxVertPush = 14.0f;
constexpr float kTuckDeep = 5.0f;

constexpr float kTuckNone = 0.03f, kTuckShare = 0.085f;
constexpr float kTuckFrom = 2.5f, kTuckFull = 6.0f;
constexpr float kMaxCollarFit = 9.0f;
constexpr float kPushSmooth = 0.045f;

inline float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

inline void bspline(float f, float w[4]) {
    const float f2 = f * f, f3 = f2 * f;
    w[0] = (1.0f - 3.0f * f + 3.0f * f2 - f3) / 6.0f;
    w[1] = (3.0f * f3 - 6.0f * f2 + 4.0f) / 6.0f;
    w[2] = (-3.0f * f3 + 3.0f * f2 + 3.0f * f + 1.0f) / 6.0f;
    w[3] = f3 / 6.0f;
}

}

bool SheetSim::init(const ClothMesh* mesh) {
    init_ = false;
    mesh_ = mesh;
    if (!mesh || !mesh->ok) return false;
    const std::size_t n = mesh->restPos.size();
    if (n < 8 || mesh->freeWeight.size() != n) return false;

    float x0 = 1e30f, x1 = -1e30f, zTop = -1e30f, zBot = 1e30f;
    std::size_t freeN = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (mesh->freeWeight[i] <= 0.0f) continue;
        const V3& p = mesh->restPos[i];
        x0 = std::min(x0, p.x);
        x1 = std::max(x1, p.x);
        zTop = std::max(zTop, p.z);
        zBot = std::min(zBot, p.z);
        ++freeN;
    }
    if (freeN < 6) return false;
    const float W = std::max(x1 - x0, 1.0f), H = zTop - zBot;
    if (!(H > 6.0f)) return false;

    cols_ = std::size_t(std::clamp(int(std::lround(W / kColSpacing)) + 1, 3, 9));
    rows_ = std::size_t(std::clamp(int(std::lround(H / kRowSpacing)) + 1, 4, 14));
    const float dx = W / float(cols_ - 1), dz = H / float(rows_ - 1);

    std::vector<V3> rest(cols_ * rows_);
    std::vector<int> par(cols_ * rows_, -1);
    const float inv2s2 = 1.0f / (2.0f * 0.55f * 0.55f * std::max(dx, dz) * std::max(dx, dz));
    for (std::size_t r = 0; r < rows_; ++r) {
        for (std::size_t k = 0; k < cols_; ++k) {
            const float gx = x0 + dx * float(k), gz = zTop - dz * float(r);
            float wSum = 0.0f, ySum = 0.0f, bestD = 1e30f, bestY = 0.0f;
            for (std::size_t i = 0; i < n; ++i) {
                const V3& p = mesh->restPos[i];
                const float d2 = (p.x - gx) * (p.x - gx) + (p.z - gz) * (p.z - gz);
                if (d2 < bestD) {
                    bestD = d2;
                    bestY = p.y;
                }

                if (mesh->freeWeight[i] <= 0.0f) continue;
                const float w = std::exp(-d2 * inv2s2);
                wSum += w;
                ySum += w * p.y;
            }
            const std::size_t idx = r * cols_ + k;
            rest[idx] = {gx, wSum > 1e-3f ? ySum / wSum : bestY, gz};
            par[idx] = r == 0 ? -1 : int(idx - cols_);
        }
    }
    grid_.setDense(true, shoulderReferenceZ(*mesh));
    if (!grid_.init(rest, par)) return false;

    {
        double s2 = 0.0;
        std::size_t cnt = 0;
        for (std::size_t i = 0; i < n; ++i) {
            if (mesh->freeWeight[i] < 1.0f) continue;
            const V3& p = mesh->restPos[i];
            const float u = std::clamp((p.x - x0) / dx, 0.0f, float(cols_ - 1));
            const float v = std::clamp((zTop - p.z) / dz, 0.0f, float(rows_ - 1));
            const std::size_t k0 = std::min(std::size_t(u), cols_ - 2), r0 = std::min(std::size_t(v), rows_ - 2);
            const float fu = u - float(k0), fv = v - float(r0);
            const float y = (rest[r0 * cols_ + k0].y * (1 - fu) + rest[r0 * cols_ + k0 + 1].y * fu) * (1 - fv) +
                            (rest[(r0 + 1) * cols_ + k0].y * (1 - fu) + rest[(r0 + 1) * cols_ + k0 + 1].y * fu) * fv;
            s2 += double(p.y - y) * double(p.y - y);
            ++cnt;
        }
        thickness_ = cnt ? float(std::sqrt(s2 / double(cnt))) : 0.0f;
    }

    if (thickness_ > 5.0f) return false;

    lowPinned_ = 0;
    for (std::size_t i = 0; i < n; ++i)
        if (mesh->freeWeight[i] <= 0.0f && mesh->restPos[i].z < zTop - 0.35f * H) ++lowPinned_;
    grid_.allowLift(lowPinned_ == 0);

    bind_.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const V3& p = mesh->restPos[i];
        const float u = std::clamp((p.x - x0) / dx, 0.0f, float(cols_ - 1));
        const float v = std::clamp((zTop - p.z) / dz, 0.0f, float(rows_ - 1));
        const int k0 = std::min(int(u), int(cols_) - 2), r0 = std::min(int(v), int(rows_) - 2);
        float wu[4], wv[4];
        bspline(u - float(k0), wu);
        bspline(v - float(r0), wv);
        Bind& b = bind_[i];
        for (int a = 0; a < 4; ++a) {
            for (int c = 0; c < 4; ++c) {
                const int rr = std::clamp(r0 - 1 + a, 0, int(rows_) - 1), kk = std::clamp(k0 - 1 + c, 0, int(cols_) - 1);
                b.n[a * 4 + c] = std::uint32_t(rr * int(cols_) + kk);
                b.w[a * 4 + c] = wv[a] * wu[c];
            }
        }
    }

    detail_.resize(n);
    {
        const auto& gr = grid_.restPositions();
        for (std::size_t i = 0; i < n; ++i) {
            V3 s{};
            for (int k = 0; k < 16; ++k) s += gr[bind_[i].n[k]] * bind_[i].w[k];
            detail_[i] = mesh->restPos[i] - s;
        }
    }

    out_ = mesh->restPos;
    norm_ = mesh->restNormal;
    if (norm_.size() != n) norm_.assign(n, V3{0, -1, 0});
    push_.assign(n, V3{});
    for (int k = 0; k < 2; ++k) {
        hFin_[k].assign(n, V3{});
        hGear_[k].assign(n, V3{});
        hArm_[k].assign(n, V3{});
        hLimb_[k].assign(n, V3{});
    }
    hHeld_.assign(n, 0);
    collarOff_.assign(n, V3{});
    hint_.assign(n, 0);
    shellId_ = 0;
    fitMargin_ = -1.f;
    collarMoved_ = 0;
    collarDirty_ = false;
    first_ = true;
    init_ = true;
    return true;
}

void SheetSim::reset() {
    if (!init_) return;
    grid_.reset();
    out_ = mesh_->restPos;
    std::fill(push_.begin(), push_.end(), V3{});
    std::fill(hHeld_.begin(), hHeld_.end(), std::uint8_t(0));
    first_ = true;
}

void SheetSim::step(float dt, const FrameInput& in, const SimParams& p, StepStats& stats) {
    using clk = std::chrono::steady_clock;
    const auto t0 = clk::now();
    stats = StepStats{};
    if (!init_ || !finiteM(in.spine2World)) return;
    M34 invRef{};
    if (!invertAffine(in.spine2World, invRef)) return;
    const std::size_t n = mesh_->restPos.size();
    const float invS = 1.0f / std::max(uniformScale(in.spine2World), 1e-3f);

    grid_.step(dt, in, p, stats);
    grid_.pose(pose_);
    {
        const auto& gr = grid_.restPositions();
        node_.resize(gr.size());
        for (std::size_t k = 0; k < gr.size(); ++k) node_[k] = pose_[k].point(gr[k]);
    }

    TorsoShell::Frame shellFrame{};
    const bool haveShell = in.hasShell && in.shell && in.shell->ok();
    if (haveShell) {
        M34 localBones[TorsoShell::kBones];
        for (int b = 0; b < TorsoShell::kBones; ++b) localBones[b] = invRef.mul(in.shellBones[b]);
        TorsoShell::Pose sp{};
        in.shell->pose(localBones, sp);
        if (sp.ok) in.shell->frame(sp, shellFrame);
    }
    const float margin = (p.bodyMargin + 0.4f) * invS;

    if (!in.manualFit && shellFrame.ok && (in.shell->id() != shellId_ || std::abs(fitMargin_-margin)>.01f)) {
        M34 toRef{}, invBind{};
        TorsoShell::Frame fitFrame = shellFrame;
        if (in.hasBindAlign && invertAffine(in.shell->bind()[3], invBind)) {
            toRef = in.bindAlign.mul(invBind);
            M34 bones[TorsoShell::kBones];
            for (int b=0; b<TorsoShell::kBones; ++b) bones[b]=toRef.mul(in.shell->bind()[b]);
            TorsoShell::Pose bindPose{};
            in.shell->pose(bones,bindPose);
            if (bindPose.ok) in.shell->frame(bindPose,fitFrame);
        }
        if (fitFrame.ok) {
            fitMargin_=margin;
            const float armScale=uniformScale(toRef);
            shellId_ = in.shell->id();
            collarMoved_ = 0;
            std::size_t deep = 0, pins = 0;
            for (std::size_t i = 0; i < n; ++i) {
                V3 off{};
                if (mesh_->freeWeight[i] < 1.0f) {
                    V3 q = mesh_->restPos[i], cn{};
                    bool close = false;
                    std::uint8_t h = 0;
                    const float mv = in.shell->push(fitFrame, q, margin, 0.0f, cn, h, close);
                    bool moved = mv > 0.0f && finite(q);
                    if (!moved) q = mesh_->restPos[i];

                    for (const Capsule& raw : in.shell->bindLimbs()) {
                        const Capsule c{toRef.point(raw.a),toRef.point(raw.b),raw.r*armScale,raw.flags};
                        const V3 ab = c.b - c.a;
                        const float l2 = dot(ab, ab);
                        const float tt = l2 > 1e-8f ? clamp01(dot(q - c.a, ab) / l2) : 0.0f;
                        const V3 d = q - (c.a + ab * tt);
                        const float R = c.r + margin, d2 = dot(d, d);
                        if (d2 >= R * R || d2 < 1e-8f) continue;
                        const float dl = std::sqrt(d2);
                        q += d * ((R - dl) / dl);
                        moved = true;
                    }
                    if (moved) {
                        off = q - mesh_->restPos[i];
                        const float l = len(off), lim = kMaxCollarFit * invS;
                        if (mesh_->freeWeight[i] <= 0.0f && l > kTuckDeep * invS) ++deep;
                        if (l > lim) off *= lim / l;
                        if (mesh_->freeWeight[i] <= 0.0f && l > 1e-4f) ++collarMoved_;
                    }
                }
                if (mesh_->freeWeight[i] <= 0.0f) ++pins;
                collarOff_[i] = off;
            }

            buried_ = float(deep) / float(std::max<std::size_t>(pins, 1));
            { const float u = clamp01((buried_ - kTuckNone) / (kTuckShare - kTuckNone)); tucked_ = u * u * (3.0f - 2.0f * u); }
            if (tucked_ > 0.0f) for (std::size_t i = 0; i < n; ++i) {
                const float l = len(collarOff_[i]), u = clamp01((l / invS - kTuckFrom) / (kTuckFull - kTuckFrom)), w = 1.0f - u * u * (3.0f - 2.0f * u);
                collarOff_[i] *= 1.0f + (w - 1.0f) * tucked_;
            }
            collarDirty_ = true;
            std::vector<float> gap(grid_.boneCount(), -1.0f);
            const auto& gr = grid_.restPositions();
            for (std::size_t k = 0; k < gr.size(); ++k) {
                TorsoShell::Q sq{};
                std::uint8_t h = 0;
                if (in.shell->query(fitFrame, gr[k], sq, h) && sq.R > 0.0f) gap[k] = std::max(sq.r - sq.R, 0.0f);
            }
            grid_.setGap(std::move(gap));
        }
    } else if (!haveShell && shellId_) {
        shellId_=0;
        collarMoved_=0;
        std::fill(collarOff_.begin(),collarOff_.end(),V3{});
        collarDirty_=true;
    }

    const auto& gears = grid_.gearLocal();
    const float sc = 1.0f / invS;
    const float gearMargin = p.gearMargin * invS;
    if (shellFrame.ok && !gears.empty()) {
        stats.clearanceCount = std::uint32_t(std::min<std::size_t>(gears.size(), kMaxOuterGear));
        const float channelGap = (std::max(0.40f, p.bodyMargin * 0.55f) + p.gearMargin + 0.55f + kCapeRoom) * invS;
        const V3 outW = unitOr(in.spine2World.vec({0.0f, -1.0f, 0.0f}), {0, -1, 0});
        for (std::uint32_t g = 0; g < stats.clearanceCount; ++g) {
            const GearLocal& pg = gears[g];
            const float needed = std::clamp(gearRoomNeeded(*in.shell, shellFrame, pg, channelGap) * sc, -p.gearMaxOffset, p.gearMaxOffset);
            stats.clearances[g] = {pg.tag, needed, outW};
        }
    }
    const float feath = 10.0f * invS;
    std::uint32_t underGear = 0;
    const auto& caps = grid_.capsLocal();
    const float armRoom = (p.limbMargin + 2.5f) * invS;
    const float legRoom = p.limbMargin * invS;

    struct HipBox { V3 c, ax[3]; float lim[3]; V3 out; };
    HipBox hips[kMaxHipGear];
    std::uint32_t nHip = 0;
    for (std::uint32_t g = 0; g < std::min(in.hipGearCount, kMaxHipGear); ++g) {
        const OuterGearBox& hb = in.hipGear[g];
        HipBox hp;
        hp.c = invRef.point(hb.c);
        if (!finite(hp.c)) continue;
        for (int k = 0; k < 3; ++k) hp.ax[k] = unitOr(invRef.vec(hb.ax[k]), V3{k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, k == 2 ? 1.0f : 0.0f});
        const float pad = (p.gearMargin + 0.6f) * invS;
        hp.lim[0] = std::max(hb.half.x * invS, 0.25f) + pad;
        hp.lim[1] = std::max(hb.half.y * invS, 0.25f) + pad;
        hp.lim[2] = std::max(hb.half.z * invS, 0.25f) + pad;
        hp.out = {0,-1,0};
        hips[nHip++] = hp;
    }

    const V3 upB = unitOr(invRef.vec(V3{0.0f, 0.0f, 1.0f}), V3{0.0f, 0.0f, 1.0f});
    const bool live = mesh_->hasLiveSkin && in.boneMats && in.boneMatCount > 0;
    const float ease = first_ ? 1.0f : 1.0f - std::exp(-std::clamp(dt, 1e-4f, 0.05f) / kPushSmooth);
    const float maxPush = kMaxVertPush * invS;
    const float clampZ = grid_.spineZ() + clampHeight(p.shoulderClampHeight);
    std::uint32_t touching = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const float fw = mesh_->freeWeight[i];
        const V3& rest = mesh_->restPos[i];
        if (fw <= 0.0f) {
            out_[i] = rest + collarOff_[i];
            continue;
        }
        const Bind& b = bind_[i];

        V3 sheet{};
        const V3& det = detail_[i];
        for (int k = 0; k < 16; ++k) {
            if (b.w[k] > 1e-5f) sheet += (node_[b.n[k]] + pose_[b.n[k]].vec(det)) * b.w[k];
        }
        V3 base = sheet;
        V3 home = rest;
        if (fw < 1.0f) {
            V3 pin = rest;
            if (live) {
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
                    if (finite(l)) pin = l;
                }
            }
            pin += collarOff_[i];
            base = pin + (sheet - pin) * fw;
            home = pin + (rest - pin) * fw;
        }

        if (p.steadyShoulders) {
            const float motion = shoulderMotion(rest.z - clampZ);
            if (motion < 1.0f) base = home + (base - home) * motion;
        }

        V3 x = base;
        bool held = false;

        float gearW = 0.0f, homeY = home.y;
        for (const GearLocal& pg : gears) {
            float yIn, yOut, w;
            if (!gearInnerY(pg, home, gearMargin, feath, yIn, yOut, w)) continue;
            homeY = std::max(homeY, yIn);
            gearW = std::max(gearW, w);
        }
        if (gearW > 0.0f) {
            x += (V3{home.x, homeY, home.z} - x) * gearW;
            if (gearW > 0.5f) held = true;
        }
        if (held) ++underGear;

        if (shellFrame.ok) {
            V3 q = x, cn{};
            bool close = false;
            const float mv = in.shell->push(shellFrame, q, margin, 0.0f, cn, hint_[i], close);
            if (mv > 0.0f && finite(q)) {
                V3 d = q - x;
                if (gearW > 0.0f) d = d + (V3{0.0f, -len(d), 0.0f} - d) * gearW;
                x += d;
                ++touching;
            }
        }
        V3 want = x - base;
        {
            const float l = len(want);
            if (l > maxPush) want *= maxPush / l;
        }
        push_[i] += (want - push_[i]) * ease;
        V3 fin = base + push_[i];

        const V3 beforeLimbs = fin;
        for (const CapLocal& c : caps) {
            if (c.mount) {
                const V3 ax = unitOr(c.b - c.a, V3{0.0f, 1.0f, 0.0f});
                const V3 up = unitOr(upB - ax * dot(upB, ax), upB);
                const V3 ab = c.b - c.a;
                const float l2a = dot(ab, ab);
                const float ta = l2a > 1e-10f ? clamp01(dot(fin - c.a, ab) / l2a) : 0.0f;
                const V3 d = fin - (c.a + ab * ta);
                const float R = c.r + legRoom, hc = dot(d, up);
                const V3 lat = d - up * hc;
                const float lr2 = dot(lat, lat);
                if (lr2 >= R * R) continue;
                const float t = std::sqrt(R * R - lr2) - hc;
                if (t <= 0.0f) continue;
                fin += up * std::min(t, maxPush);
                ++touching;
                continue;
            }
            if (!c.arm && !c.leg) continue;
            const V3 ab = c.b - c.a;
            const float l2 = dot(ab, ab);
            const float tt = l2 > 1e-10f ? clamp01(dot(fin - c.a, ab) / l2) : 0.0f;
            const V3 cl = c.a + ab * tt;
            const V3 d = fin - cl;
            const float R = c.r + (c.arm ? armRoom : legRoom), d2 = dot(d, d);
            if (d2 >= R * R) continue;
            const float dl = std::sqrt(d2);
            fin += (dl > 1e-5f ? d * (1.0f / dl) : V3{0.0f, -1.0f, 0.0f}) * std::min(R - dl, maxPush);
            ++touching;
        }

        for (std::uint32_t hI = 0; hI < nHip; ++hI) {
            const HipBox& hb = hips[hI];
            const V3 rel = fin - hb.c;
            float u[3];
            bool inside = true;
            for (int k = 0; k < 3 && inside; ++k) {
                u[k] = dot(rel, hb.ax[k]);
                inside = std::fabs(u[k]) < hb.lim[k];
            }
            if (!inside) continue;
            float t = 1e30f;
            for (int k = 0; k < 3; ++k) {
                const float o = dot(hb.out, hb.ax[k]);
                if (std::fabs(o) < 1e-4f) continue;
                t = std::min(t, ((o > 0.0f ? hb.lim[k] : -hb.lim[k]) - u[k]) / o);
            }
            if (!(t > 0.0f) || t > 1e29f) continue;
            fin.y -= std::min(t, maxPush);
            ++touching;
        }

        if (in.manualFit && (in.tuckSides & (rest.x<0 ? 2u : 4u))) fin=base+(fin-base)*clamp01((-rest.z+1.f)*.125f);
        out_[i] = finite(fin) ? fin : rest;
        if (held) {
            const V3 tgt{home.x, homeY, home.z}, lp = fin - beforeLimbs;
            if (hHeld_[i] >= 2) {
                auto d2nd = [](const V3& now, const V3& p1, const V3& p2) { return len(now - p1 * 2.0f + p2); };
                stats.heldShake = std::max(stats.heldShake, d2nd(out_[i], hFin_[0][i], hFin_[1][i]) * sc);
                stats.heldShakeGear = std::max(stats.heldShakeGear, d2nd(tgt, hGear_[0][i], hGear_[1][i]) * sc);
                stats.heldShakeArmour = std::max(stats.heldShakeArmour, d2nd(push_[i], hArm_[0][i], hArm_[1][i]) * sc);
                stats.heldShakeLimb = std::max(stats.heldShakeLimb, d2nd(lp, hLimb_[0][i], hLimb_[1][i]) * sc);
            }
            hFin_[1][i] = hFin_[0][i]; hFin_[0][i] = out_[i];
            hGear_[1][i] = hGear_[0][i]; hGear_[0][i] = tgt;
            hArm_[1][i] = hArm_[0][i]; hArm_[0][i] = push_[i];
            hLimb_[1][i] = hLimb_[0][i]; hLimb_[0][i] = lp;
            if (hHeld_[i] < 2) ++hHeld_[i];
        } else {
            hHeld_[i] = 0;
        }
    }

    if (p.steadyShoulders && clampZ>grid_.spineZ()) {
        for (int pass=0; pass<2; ++pass) {
            bool changed=false;
            for (const auto& edge:mesh_->structEdges) {
                if (mesh_->freeWeight[edge.a]<1.f || mesh_->freeWeight[edge.b]<1.f) continue;
                if (hHeld_[edge.a] || hHeld_[edge.b]) continue;
                auto& a=out_[edge.a];
                auto& b=out_[edge.b];
                const auto d=b-a;
                const float minimum=edge.restLen*.45f;
                const float d2=len2(d);
                if (d2>=minimum*minimum || d2<1e-8f) continue;
                const float distance=std::sqrt(d2);
                const auto delta=d*(std::min(.35f,.5f*(minimum-distance))/distance);
                a-=delta;
                b+=delta;
                changed=true;
            }
            if (!changed) break;
        }
    }
    first_ = false;
    mesh_->computeProxyNormals(out_, norm_);
    stats.shellVerts = touching;
    stats.sandwichedVerts = underGear;
    stats.stepMs = std::chrono::duration<float, std::milli>(clk::now() - t0).count();
}

void SheetSim::writeLocal(std::vector<V3>& outPos, std::vector<V3>& outNorm) const {
    if (!init_) return;
    outPos = out_;
    outNorm = norm_;
    for (std::size_t i = 0; i < outNorm.size(); ++i) {
        outNorm[i] = unitOr(outNorm[i], i < mesh_->restNormal.size() ? mesh_->restNormal[i] : V3{0, -1, 0});
    }
}

}
