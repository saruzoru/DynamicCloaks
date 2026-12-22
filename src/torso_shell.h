// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace dc {
struct TorsoTri { V3 a, b, c; };

class TorsoBvh {
public:
    void build(std::vector<TorsoTri> tris);
    bool farthest(const V3& o, const V3& d, float tMin, float tMax, float& t) const { return cast(o, d, tMin, tMax, true, t); }
    bool nearest(const V3& o, const V3& d, float tMin, float tMax, float& t) const { return cast(o, d, tMin, tMax, false, t); }
    std::size_t size() const { return tris_.size(); }
    const std::vector<TorsoTri>& tris() const { return tris_; }

private:
    struct Node { V3 lo, hi; std::uint32_t left = 0, right = 0, first = 0, count = 0; };
    std::uint32_t buildNode(std::vector<V3>& cent, std::uint32_t first, std::uint32_t count, int depth);
    bool cast(const V3& o, const V3& d, float tMin, float tMax, bool wantFar, float& t) const;
    std::vector<TorsoTri> tris_;
    std::vector<Node> nodes_;
};

struct TorsoShellInput {
    static constexpr int kBones = 6;
    M34 bind[kBones];
    std::vector<TorsoTri> body;
    std::vector<Capsule> bindLimbs;
};

struct TorsoShellOptions {
    int az = 256;
    float dh = 0.25f;
    int sub = 2;
    float below = 16.0f;
    float maxRadius = 42.0f;
    float minRadius = 0.75f;
    float fillGap = 1.6f;
};

struct TorsoShellInfo {
    std::uint32_t bodyTris = 0;
    std::uint32_t rows = 0, az = 0, rays = 0;
    std::uint32_t covered = 0, filled = 0, ledge = 0;
    float msBody = 0.0f, ms = 0.0f;
    float maxR = 0.0f;
    std::size_t bytes = 0;
    std::string err;
};

class TorsoShell {
public:
    static constexpr int kBones = TorsoShellInput::kBones;
    static constexpr int kMaxNodes = 8;
    static constexpr float kUnit = 1.0f / 1024.0f;
    static constexpr int kWin = 6;
    static constexpr float kLedge = 1.0f;
    static constexpr float kNear = 1.5f;
    static constexpr float kSide = 0.5f;
    static constexpr int kWinAz = 12;

    struct Pose {
        V3 o[kMaxNodes], n[kMaxNodes], x[kMaxNodes], y[kMaxNodes];
        float s = 1.0f;
        bool ok = false;
    };
    struct Seg {
        V3 o, e, up;
        V3 m0, m1;
        V3 x0, dx, y0, dy;
        float h0 = 0.0f, dh = 0.0f;
    };
    struct Frame {
        Seg seg[kMaxNodes - 1];
        V3 lo, hi;
        float s = 1.0f;
        bool ok = false;
    };
    struct Q {
        float h = 0.0f, th = 0.0f;
        float r = 0.0f;
        float R = 0.0f;
        V3 c;
        V3 dir;
        int seg = 0;
    };

    bool build(const TorsoShellInput& in, const TorsoShellOptions& opt, TorsoShellInfo& info);
    bool ok() const { return ok_; }
    std::uint32_t id() const { return id_; }
    void pose(const M34* bones, Pose& out) const;
    static void blend(const Pose& a, const Pose& b, float t, Pose& out);
    void frame(const Pose& p, Frame& out) const;

    inline bool query(const Frame& f, const V3& p, Q& q, std::uint8_t& hint) const;
    inline float push(const Frame& f, V3& p, float need, float slack, V3& n, std::uint8_t& hint, bool& close) const;

    V3 axisOrigin(const Frame& f) const { return f.ok ? f.seg[0].o : V3{}; }
    V3 axisDir(const Frame& f) const {
        if (!f.ok || nNodes_ < 2) return {0.0f, 0.0f, 1.0f};
        const V3 top = f.seg[nNodes_ - 2].o + f.seg[nNodes_ - 2].e;
        return unitOr(top - f.seg[0].o, {0.0f, 0.0f, 1.0f});
    }

    V3 toWorld(const Frame& f, float h, float th, float r) const;
    float table(float h, float th) const;

    const std::vector<Capsule>& bindLimbs() const { return bindLimbs_; }
    float hBottom() const { return hBase_; }
    float hTop() const { return hBase_ + float(rows_ - 1) * dh_; }
    int rows() const { return rows_; }
    int az() const { return nAz_; }
    float maxRadius() const { return maxR_; }
    const M34* bind() const { return bind_; }
    std::size_t bytes() const { return tab_.size() * sizeof(Cell) + rowMax_.size() * 4; }

private:
    struct Node { int bone = 0; float h = 0.0f; V3 off, nL, xL, yL; V3 o; };
    struct Cell { std::uint16_t body = 0, hi = 0; };
    inline bool locate(const Frame& f, const V3& p, std::uint8_t& hint, float& t, V3& rel) const;
    bool side(int i, int j, float fu, float fv, float rb, float& d, float& ox, float& oy) const;
    V3 axisAt(float h) const;

    bool ok_ = false;
    std::uint32_t id_ = 0;
    int nNodes_ = 0, nAz_ = 0, rows_ = 0;
    float hBase_ = 0.0f, dh_ = 0.25f, invDh_ = 4.0f, azScale_ = 0.0f, maxR_ = 0.0f;
    std::vector<Capsule> bindLimbs_;
    Node node_[kMaxNodes];
    M34 bind_[kBones];
    std::vector<Cell> tab_;
    std::vector<float> rowMax_;
    TorsoShellOptions opt_;
};

namespace torso_detail {
inline float fastAtan2(float y, float x) {
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (!(mx > 1e-30f)) return 0.0f;
    const float a = mn / mx, s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    return y < 0.0f ? -r : r;
}
}

inline bool TorsoShell::locate(const Frame& f, const V3& p, std::uint8_t& hint, float& t, V3& rel) const {
    const int nSeg = nNodes_ - 1;
    int s = hint < nSeg ? int(hint) : nSeg / 2;
    float D0 = 0.0f, D1 = 0.0f;
    V3 q;
    for (int guard = 0;; ++guard) {
        const Seg& g = f.seg[s];
        q = p - g.o;
        D0 = dot(q, g.m0);
        D1 = dot(q, g.m1) - 1.0f;
        if (D0 < 0.0f) {
            if (s == 0 || guard > nSeg) return false;
            --s;
        } else if (D1 >= 0.0f) {
            if (s + 1 == nSeg || guard > nSeg) return false;
            ++s;
        } else {
            break;
        }
    }
    hint = std::uint8_t(s);
    t = D0 / (D0 - D1);
    rel = q - f.seg[s].e * t;
    return true;
}

inline float TorsoShell::push(const Frame& f, V3& p, float need, float slack, V3& n, std::uint8_t& hint, bool& close) const {
    close = false;
    if (!((p.x >= f.lo.x) & (p.x <= f.hi.x) & (p.y >= f.lo.y) & (p.y <= f.hi.y) & (p.z >= f.lo.z) & (p.z <= f.hi.z))) return 0.0f;
    float t;
    V3 rel;
    if (!locate(f, p, hint, t, rel)) return 0.0f;
    const Seg& g = f.seg[hint];
    const float r2 = dot(rel, rel);
    float v = (g.h0 + g.dh * t - hBase_) * invDh_;
    v = v < 0.0f ? 0.0f : v;
    int j = int(v);
    if (j > rows_ - 2) j = rows_ - 2;
    const float want = (need > 0.0f ? need : 0.0f) + kNear;
    {
        const float reach = rowMax_[std::size_t(j)] * f.s + want;
        if (r2 >= reach * reach) return 0.0f;
    }
    const V3 X = g.x0 + g.dx * t, Y = g.y0 + g.dy * t;
    const float u = (torso_detail::fastAtan2(dot(rel, Y), dot(rel, X)) + 3.14159274f) * azScale_;
    int i = int(u);
    const float fu = u - float(i);
    if (i >= nAz_) i -= nAz_;
    if (i < 0 || i >= nAz_) i = 0;
    const int i1 = i + 1 == nAz_ ? 0 : i + 1;
    const Cell* a = &tab_[std::size_t(i) * std::size_t(rows_) + std::size_t(j)];
    const Cell* b = &tab_[std::size_t(i1) * std::size_t(rows_) + std::size_t(j)];
    const std::uint32_t hq = std::max(std::max(a[0].hi, a[1].hi), std::max(b[0].hi, b[1].hi));
    const float r = std::sqrt(r2);
    const float top = float(hq >> 1) * (2.0f * kUnit) * f.s;
    if (r >= top + want) return 0.0f;
    close = true;
    if (r >= top + need) return 0.0f;
    float fv = v - float(j);
    fv = fv > 1.0f ? 1.0f : fv;
    const float R0 = (float(a[0].body) * (1.0f - fu) + float(b[0].body) * fu) * kUnit;
    const float R1 = (float(a[1].body) * (1.0f - fu) + float(b[1].body) * fu) * kUnit;
    const float R = R0 + (R1 - R0) * fv;
    V3 dir;
    if (r > 1e-4f) {
        dir = rel * (1.0f / r);
    } else {
        const float xl = len(X);
        dir = xl > 1e-6f ? X * (1.0f / xl) : V3{1.0f, 0.0f, 0.0f};
    }
    if (!((a[0].hi | a[1].hi | b[0].hi | b[1].hi) & 1u)) {
        const float floorR = R > 0.0f ? R * f.s + need : 0.0f;
        if (!(r < floorR)) return 0.0f;
        const float sv = (R1 - R0) * invDh_;
        const float nl = std::sqrt(1.0f + sv * sv);
        const float dn = (floorR - r) / nl;
        if (!(dn > slack)) return 0.0f;
        const float under = (R * f.s - r) / nl;
        if (under > kSide * f.s && r > 1e-4f) {
            float ds = under / f.s, ox, oy;
            if (side(i, j, fu, fv, r / f.s, ds, ox, oy)) {
                const float ms = ds * f.s + (need > 0.0f ? need : 0.0f);
                if (!(ms > slack)) return 0.0f;
                const V3 tv = Y * dot(rel, X) - X * dot(rel, Y);
                const float tl = len(tv);
                const V3 nv = dir * ox + (tl > 1e-6f ? tv * (oy / tl) : V3{});
                p += nv * (ms - slack);
                n = nv;
                return ms - slack;
            }
        }
        const V3 nv = (dir - g.up * sv) * (1.0f / nl);
        p += nv * (dn - slack);
        n = nv;
        return dn - slack;
    }
    const float inv = 1.0f / f.s;
    const float rb = r * inv, nb = need * inv;
    const bool inside = rb < R;
    const float span = inside ? (R - rb) + (nb > 0.0f ? nb : 0.0f) : nb;
    int nr = int(span * invDh_) + 2;
    nr = nr > kWin ? kWin : nr;
    int k0 = 1 - nr, k1 = nr;
    if (j + k0 < 0) k0 = -j;
    if (j + k1 > rows_ - 1) k1 = rows_ - 1 - j;
    float best = 1e30f, bx = 0.0f, bz = 0.0f, bex = 0.0f;
    const float nb2 = inside || nb <= 0.0f ? 0.0f : nb * nb;
    float up2 = nb2, upx = 0.0f, upz = 0.0f, dn2 = nb2, dnx = 0.0f, dnz = 0.0f;
    float Ra = (float(a[k0].body) * (1.0f - fu) + float(b[k0].body) * fu) * kUnit;
    float za = (float(k0) - fv) * dh_;
    const float dh2 = dh_ * dh_;
    for (int k = k0; k < k1; ++k) {
        const float Rb = (float(a[k + 1].body) * (1.0f - fu) + float(b[k + 1].body) * fu) * kUnit;
        const float ex = Rb - Ra;
        float tt = ((rb - Ra) * ex - za * dh_) / (ex * ex + dh2);
        tt = tt < 0.0f ? 0.0f : (tt > 1.0f ? 1.0f : tt);
        const float cx = Ra + ex * tt, cz = za + dh_ * tt;
        const float d2 = (rb - cx) * (rb - cx) + cz * cz;
        if (d2 < best) { best = d2; bx = cx; bz = cz; bex = ex; }
        if (cz > 0.0f) { if (d2 < up2) { up2 = d2; upx = cx; upz = cz; } }
        else if (d2 < dn2) { dn2 = d2; dnx = cx; dnz = cz; }
        Ra = Rb;
        za += dh_;
    }
    const float d = std::sqrt(best);
    if (inside && d > kSide && r > 1e-4f) {
        float ds = d, ox, oy;
        if (side(i, j, fu, fv, rb, ds, ox, oy)) {
            const float ms = (ds + (nb > 0.0f ? nb : 0.0f)) * f.s;
            if (!(ms > slack)) return 0.0f;
            const V3 tv = Y * dot(rel, X) - X * dot(rel, Y);
            const float tl = len(tv);
            const V3 nv = dir * ox + (tl > 1e-6f ? tv * (oy / tl) : V3{});
            p += nv * (ms - slack);
            n = nv;
            return ms - slack;
        }
    }
    const float mv = (nb - (inside ? -d : d)) * f.s;
    if (!(mv > slack)) return 0.0f;
    if (up2 < nb2 && dn2 < nb2 && up2 > 1e-8f && dn2 > 1e-8f) {
        const float du = std::sqrt(up2), dd = std::sqrt(dn2);
        const float ur = (rb - upx) / du, uz = -upz / du, lr = (rb - dnx) / dd, lz = -dnz / dd;
        float wgt = -2.0f * (ur * lr + uz * lz);
        if (wgt > 0.0f) {
            wgt = wgt > 1.0f ? 1.0f : wgt;
            const float mu = (nb - du) * (du <= dd ? 1.0f : wgt), ml = (nb - dd) * (du <= dd ? wgt : 1.0f);
            const float vr = ur * mu + lr * ml, vz = uz * mu + lz * ml;
            const float vl = std::sqrt(vr * vr + vz * vz);
            if (!(vl * f.s > slack) || !(vl > 1e-6f)) return 0.0f;
            const V3 nv2 = dir * (vr / vl) + g.up * (vz / vl);
            p += nv2 * (vl * f.s - slack);
            n = nv2;
            return vl * f.s - slack;
        }
    }
    float dr, dz;
    if (d > 1e-4f) {
        const float k = (inside ? -1.0f : 1.0f) / d;
        dr = (rb - bx) * k;
        dz = -bz * k;
    } else {
        const float k = 1.0f / std::sqrt(bex * bex + dh2);
        dr = dh_ * k;
        dz = -bex * k;
    }
    const V3 nv = dir * dr + g.up * dz;
    p += nv * (mv - slack);
    n = nv;
    return mv - slack;
}

inline bool TorsoShell::query(const Frame& f, const V3& p, Q& q, std::uint8_t& hint) const {
    float t;
    V3 rel;
    if (!f.ok || !locate(f, p, hint, t, rel)) return false;
    const Seg& g = f.seg[hint];
    q.seg = int(hint);
    q.c = g.o + g.e * t;
    q.r = len(rel);
    q.h = g.h0 + g.dh * t;
    const V3 X = g.x0 + g.dx * t, Y = g.y0 + g.dy * t;
    q.th = torso_detail::fastAtan2(dot(rel, Y), dot(rel, X));
    const float xl = len(X);
    q.dir = q.r > 1e-4f ? rel * (1.0f / q.r) : (xl > 1e-6f ? X * (1.0f / xl) : V3{1.0f, 0.0f, 0.0f});
    q.R = table(q.h, q.th) * f.s;
    return true;
}

float LegArmourRadius(const V3& a, const V3& b, const std::vector<V3>& pts, bool behindOnly = true);

}
