// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "torso_shell.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <numeric>

namespace dc {
namespace {
constexpr float kPi = 3.14159274f;
inline float axisOf(const V3& v, int a) { return a == 0 ? v.x : (a == 1 ? v.y : v.z); }
std::atomic<std::uint32_t> g_nextId{1};

inline bool hitTri(const V3& o, const V3& d, const TorsoTri& tr, float& t) {
    const V3 e1 = tr.b - tr.a, e2 = tr.c - tr.a;
    const V3 p = cross(d, e2);
    const float det = dot(e1, p);
    if (std::fabs(det) < 1e-12f) return false;
    const float inv = 1.0f / det;
    const V3 s = o - tr.a;
    const float u = dot(s, p) * inv;
    if (u < -1e-4f || u > 1.0001f) return false;
    const V3 q = cross(s, e1);
    const float v = dot(d, q) * inv;
    if (v < -1e-4f || u + v > 1.0001f) return false;
    t = dot(e2, q) * inv;
    return std::isfinite(t);
}

}

void TorsoBvh::build(std::vector<TorsoTri> tris) {
    tris_ = std::move(tris);
    nodes_.clear();
    if (tris_.empty()) return;
    std::vector<V3> cent(tris_.size());
    for (std::size_t i = 0; i < tris_.size(); ++i) cent[i] = (tris_[i].a + tris_[i].b + tris_[i].c) * (1.0f / 3.0f);
    nodes_.reserve(tris_.size() / 2 + 16);
    buildNode(cent, 0, std::uint32_t(tris_.size()), 0);
}

std::uint32_t TorsoBvh::buildNode(std::vector<V3>& cent, std::uint32_t first, std::uint32_t count, int depth) {
    const std::uint32_t idx = std::uint32_t(nodes_.size());
    nodes_.emplace_back();
    V3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f}, clo = lo, chi = hi;
    for (std::uint32_t i = first; i < first + count; ++i) {
        const TorsoTri& t = tris_[i];
        lo = vmin(lo, vmin(t.a, vmin(t.b, t.c)));
        hi = vmax(hi, vmax(t.a, vmax(t.b, t.c)));
        clo = vmin(clo, cent[i]);
        chi = vmax(chi, cent[i]);
    }
    Node n;
    n.lo = lo - V3{1e-3f, 1e-3f, 1e-3f};
    n.hi = hi + V3{1e-3f, 1e-3f, 1e-3f};
    const V3 ext = chi - clo;
    const int axis = ext.x >= ext.y ? (ext.x >= ext.z ? 0 : 2) : (ext.y >= ext.z ? 1 : 2);
    if (count <= 4 || depth > 48 || !(axisOf(ext, axis) > 1e-6f)) {
        n.first = first;
        n.count = count;
        nodes_[idx] = n;
        return idx;
    }
    std::vector<std::uint32_t> ord(count);
    std::iota(ord.begin(), ord.end(), first);
    const std::uint32_t half = count / 2;
    std::nth_element(ord.begin(), ord.begin() + half, ord.end(),
                     [&](std::uint32_t a, std::uint32_t b) { return axisOf(cent[a], axis) < axisOf(cent[b], axis); });
    std::vector<TorsoTri> tt(count);
    std::vector<V3> cc(count);
    for (std::uint32_t i = 0; i < count; ++i) { tt[i] = tris_[ord[i]]; cc[i] = cent[ord[i]]; }
    std::copy(tt.begin(), tt.end(), tris_.begin() + first);
    std::copy(cc.begin(), cc.end(), cent.begin() + first);
    const std::uint32_t l = buildNode(cent, first, half, depth + 1);
    const std::uint32_t r = buildNode(cent, first + half, count - half, depth + 1);
    n.left = l;
    n.right = r;
    nodes_[idx] = n;
    return idx;
}

bool TorsoBvh::cast(const V3& o, const V3& d, float tMin, float tMax, bool wantFar, float& t) const {
    if (nodes_.empty()) return false;
    float best = wantFar ? tMin : tMax;
    bool hit = false;
    std::uint32_t stack[128];
    int sp = 0;
    stack[sp++] = 0;
    const float od[3] = {o.x, o.y, o.z}, dd[3] = {d.x, d.y, d.z};
    float inv[3];
    bool flat[3];
    for (int a = 0; a < 3; ++a) {
        flat[a] = std::fabs(dd[a]) < 1e-9f;
        inv[a] = flat[a] ? 0.0f : 1.0f / dd[a];
    }
    while (sp > 0) {
        const Node& n = nodes_[stack[--sp]];
        const float lo[3] = {n.lo.x, n.lo.y, n.lo.z}, hi[3] = {n.hi.x, n.hi.y, n.hi.z};
        float t0 = wantFar ? best : tMin, t1 = wantFar ? tMax : best;
        bool miss = false;
        for (int a = 0; a < 3 && !miss; ++a) {
            if (flat[a]) {
                miss = od[a] < lo[a] || od[a] > hi[a];
            } else {
                float ta = (lo[a] - od[a]) * inv[a], tb = (hi[a] - od[a]) * inv[a];
                if (ta > tb) std::swap(ta, tb);
                t0 = std::max(t0, ta);
                t1 = std::min(t1, tb);
                miss = t0 > t1;
            }
        }
        if (miss) continue;
        if (n.count) {
            for (std::uint32_t i = n.first; i < n.first + n.count; ++i) {
                float tt;
                if (!hitTri(o, d, tris_[i], tt) || !(tt > tMin) || !(tt <= tMax)) continue;
                if (wantFar ? tt > best : tt < best) { best = tt; hit = true; }
                else if (!hit && tt == best) hit = true;
            }
        } else if (sp + 2 <= 128) {
            stack[sp++] = n.left;
            stack[sp++] = n.right;
        }
    }
    t = best;
    return hit;
}

V3 TorsoShell::axisAt(float h) const {
    int s = 0;
    while (s + 2 < nNodes_ && h > node_[s + 1].h) ++s;
    const float dh = node_[s + 1].h - node_[s].h;
    const float t = dh > 1e-6f ? (h - node_[s].h) / dh : 0.0f;
    return node_[s].o + (node_[s + 1].o - node_[s].o) * t;
}

float TorsoShell::table(float h, float th) const {
    if (!ok_) return 0.0f;
    const float v = (h - hBase_) * invDh_;
    if (v < 0.0f || v > float(rows_ - 1)) return 0.0f;
    float u = (th + kPi) * azScale_;
    u -= std::floor(u / float(nAz_)) * float(nAz_);
    int j = int(v);
    if (j > rows_ - 2) j = rows_ - 2;
    const float fv = std::min(v - float(j), 1.0f);
    int i = int(u);
    const float fu = u - float(i);
    if (i < 0 || i >= nAz_) i = 0;
    const int i1 = i + 1 == nAz_ ? 0 : i + 1;
    const Cell* a = &tab_[std::size_t(i) * std::size_t(rows_) + std::size_t(j)];
    const Cell* b = &tab_[std::size_t(i1) * std::size_t(rows_) + std::size_t(j)];
    const float R0 = float(a[0].body) * (1.0f - fu) + float(b[0].body) * fu;
    const float R1 = float(a[1].body) * (1.0f - fu) + float(b[1].body) * fu;
    return (R0 + (R1 - R0) * fv) * kUnit;
}

bool TorsoShell::side(int i, int j, float fu, float fv, float rb, float& d, float& ox, float& oy) const {
    const float dth = 1.0f / azScale_;
    const int nc = std::min(std::min(int(0.5f * d / (std::max(rb, 0.5f) * dth)) + 2, kWinAz), std::max(1, int(0.33f * azScale_)));
    float best = 0.25f * d * d, bx = 0.0f, by = 0.0f, px = 0.0f, py = 0.0f;
    bool got = false;
    for (int k = 1 - nc; k <= nc; ++k) {
        int c = i + k;
        c += c < 0 ? nAz_ : (c >= nAz_ ? -nAz_ : 0);
        const Cell* col = &tab_[std::size_t(c) * std::size_t(rows_) + std::size_t(j)];
        const float R = (float(col[0].body) * (1.0f - fv) + float(col[1].body) * fv) * kUnit;
        const float a = (float(k) - fu) * dth, a2 = a * a;
        const float x = R * (1.0f - a2 * (0.5f - a2 * (1.0f / 24.0f))), y = R * a * (1.0f - a2 * (1.0f / 6.0f));
        if (k > 1 - nc) {
            const float ex = x - px, ey = y - py, l2 = ex * ex + ey * ey;
            float t = l2 > 1e-12f ? ((rb - px) * ex - py * ey) / l2 : 0.0f;
            t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
            const float qx = px + ex * t - rb, qy = py + ey * t;
            const float d2 = qx * qx + qy * qy;
            if (d2 < best) { best = d2; bx = qx; by = qy; got = true; }
        }
        px = x;
        py = y;
    }
    if (!got || !(best > 1e-10f)) return false;
    d = std::sqrt(best);
    ox = bx / d;
    oy = by / d;
    return true;
}

bool TorsoShell::build(const TorsoShellInput& in, const TorsoShellOptions& optIn, TorsoShellInfo& info) {
    using clk = std::chrono::steady_clock;
    const auto tStart = clk::now();
    info = TorsoShellInfo{};
    ok_ = false;
    bindLimbs_ = in.bindLimbs;
    TorsoShellOptions opt = optIn;
    opt.az = std::clamp(opt.az, 32, 512);
    opt.dh = std::clamp(opt.dh, 0.25f, 2.0f);
    opt.sub = std::clamp(opt.sub, 1, 4);
    opt.below = std::clamp(opt.below, 0.5f, 30.0f);
    opt.maxRadius = std::clamp(opt.maxRadius, 8.0f, 60.0f);
    opt.minRadius = std::clamp(opt.minRadius, 0.0f, 4.0f);
    opt.fillGap = std::clamp(opt.fillGap, 0.0f, 3.0f);
    opt_ = opt;
    float zb[kBones];
    M34 invBind[kBones];
    for (int b = 0; b < kBones; ++b) {
        if (!finiteM(in.bind[b])) { info.err = "bone bind transform not finite"; return false; }
        bind_[b] = in.bind[b];
        zb[b] = in.bind[b].m[2][3];
        if (!invertAffine(in.bind[b], invBind[b])) { info.err = "bone bind transform singular"; return false; }
    }
    for (int b = 1; b < kBones; ++b)
        if (!(zb[b] > zb[b - 1] + 0.5f)) { info.err = "spine bones do not rise along z"; return false; }

    {
        struct Def { int bone; float z; };
        Def defs[kMaxNodes];
        int nd = 0;
        defs[nd++] = {0, zb[0] - opt.below};
        defs[nd++] = {0, zb[0]};
        defs[nd++] = {1, zb[1]};
        defs[nd++] = {2, zb[2]};
        defs[nd++] = {3, zb[3]};
        if (zb[4] - 6.0f > zb[3] + 4.0f) defs[nd++] = {3, zb[4] - 6.0f};
        defs[nd++] = {4, zb[4]};
        defs[nd++] = {5, zb[5]};
        nNodes_ = nd;
        for (int i = 0; i < nd; ++i) {
            const int b = defs[i].bone;
            const float z = defs[i].z;
            const float bx = in.bind[b].m[0][3], by = in.bind[b].m[1][3];
            float lx = 1e30f, hx = -1e30f, ly = 1e30f, hy = -1e30f;
            std::uint32_t n = 0;
            auto take = [&](const V3& v) {
                if (std::fabs(v.z - z) > 1.5f || std::fabs(v.x - bx) > 14.0f || std::fabs(v.y - by) > 14.0f) return;
                lx = std::min(lx, v.x); hx = std::max(hx, v.x);
                ly = std::min(ly, v.y); hy = std::max(hy, v.y);
                ++n;
            };
            for (const TorsoTri& t : in.body) { take(t.a); take(t.b); take(t.c); }
            Node& nd2 = node_[i];
            nd2.bone = b;
            nd2.h = z;
            if (n >= 12) nd2.o = V3{0.5f * (lx + hx), 0.5f * (ly + hy), z};
            else nd2.o = V3{bx, by + ((b >= 1 && b <= 3) ? 2.0f : 0.0f), z};
        }
        for (int i = 1; i < nd; ++i) {
            const float dz = node_[i].h - node_[i - 1].h;
            V3 dxy = node_[i].o - node_[i - 1].o;
            dxy.z = 0.0f;
            const float l = len(dxy);
            if (l > 0.6f * dz && l > 1e-6f) {
                const V3 lim = dxy * (0.6f * dz / l);
                node_[i].o.x = node_[i - 1].o.x + lim.x;
                node_[i].o.y = node_[i - 1].o.y + lim.y;
            }
        }
        for (int i = 0; i < nd; ++i) {
            Node& n2 = node_[i];
            n2.off = invBind[n2.bone].point(n2.o);
            n2.nL = invBind[n2.bone].vec(V3{0.0f, 0.0f, 1.0f});
            n2.xL = invBind[n2.bone].vec(V3{1.0f, 0.0f, 0.0f});
            n2.yL = invBind[n2.bone].vec(V3{0.0f, 1.0f, 0.0f});
        }
    }
    hBase_ = node_[0].h;
    dh_ = opt.dh;
    invDh_ = 1.0f / dh_;
    const float top = node_[nNodes_ - 1].h;
    rows_ = int(std::ceil((top - hBase_) / dh_)) + 1;
    nAz_ = opt.az;
    azScale_ = float(nAz_) / (2.0f * kPi);
    if (rows_ < 4 || rows_ > 2000) { info.err = "table height out of range"; return false; }
    const std::size_t nCells = std::size_t(rows_ - 1) * std::size_t(nAz_);

    const int sub = opt.sub;
    std::vector<float> cs(std::size_t(nAz_) * sub), sn(std::size_t(nAz_) * sub);
    for (int i = 0; i < nAz_; ++i)
        for (int b = 0; b < sub; ++b) {
            const float th = -kPi + (float(i) + (float(b) + 0.5f) / float(sub)) * (2.0f * kPi / float(nAz_));
            cs[std::size_t(i) * sub + b] = std::cos(th);
            sn[std::size_t(i) * sub + b] = std::sin(th);
        }
    std::vector<float> cell(nCells, 0.0f);
    {
        const auto tb = clk::now();
        std::vector<TorsoTri> keep;
        keep.reserve(in.body.size());
        const float zLo = hBase_ - 0.5f, zHi = hBase_ + float(rows_ - 1) * dh_ + 0.5f;
        float kLo = 1e30f, kHi = -1e30f;
        for (const TorsoTri& t : in.body) {
            if (!finite(t.a) || !finite(t.b) || !finite(t.c)) continue;
            const float z0 = std::min(t.a.z, std::min(t.b.z, t.c.z)), z1 = std::max(t.a.z, std::max(t.b.z, t.c.z));
            if (z1 < zLo || z0 > zHi) continue;
            kLo = std::min(kLo, z0);
            kHi = std::max(kHi, z1);
            keep.push_back(t);
        }
        info.bodyTris = std::uint32_t(keep.size());
        if (!keep.empty()) {
            TorsoBvh bvh;
            bvh.build(std::move(keep));
            const int jLo = std::max(0, int((kLo - hBase_) * invDh_) - 1);
            const int jHi = std::min(rows_ - 1, int((kHi - hBase_) * invDh_) + 2);
            for (int j = jLo; j < jHi; ++j)
                for (int a = 0; a < sub; ++a) {
                    const float h = hBase_ + (float(j) + (float(a) + 0.5f) / float(sub)) * dh_;
                    const V3 o = axisAt(h);
                    float* row = &cell[std::size_t(j) * std::size_t(nAz_)];
                    for (int i = 0; i < nAz_; ++i)
                        for (int b = 0; b < sub; ++b) {
                            float t;
                            const V3 d{cs[std::size_t(i) * sub + b], sn[std::size_t(i) * sub + b], 0.0f};
                            if (bvh.farthest(o, d, opt.minRadius, opt.maxRadius, t)) row[i] = std::max(row[i], t);
                            ++info.rays;
                        }
                }
        }
        if (opt.fillGap > 0.0f) {
            const int maxRun = int(opt.fillGap * azScale_);
            for (int j = 0; j + 1 < rows_; ++j) {
                float* row = &cell[std::size_t(j) * std::size_t(nAz_)];
                int start = -1;
                for (int i = 0; i < nAz_; ++i) if (row[i] > 0.0f) { start = i; break; }
                if (start < 0) continue;
                for (int k = 1; k <= nAz_;) {
                    const int i = (start + k) % nAz_;
                    if (row[i] > 0.0f) { ++k; continue; }
                    int run = 0;
                    while (run < nAz_ && !(row[(start + k + run) % nAz_] > 0.0f)) ++run;
                    if (run <= maxRun) {
                        const float ra = row[(start + k - 1) % nAz_], rb = row[(start + k + run) % nAz_];
                        for (int q = 0; q < run; ++q) {
                            row[(start + k + q) % nAz_] = ra + (rb - ra) * (float(q + 1) / float(run + 1));
                            ++info.filled;
                        }
                    }
                    k += run;
                }
            }
        }
        info.msBody = std::chrono::duration<float, std::milli>(clk::now() - tb).count();
    }
    for (std::size_t k = 0; k < nCells; ++k) info.covered += cell[k] > 0.0f ? 1u : 0u;

    tab_.assign(std::size_t(nAz_) * std::size_t(rows_), Cell{});
    for (int i = 0; i < nAz_; ++i)
        for (int j = 0; j < rows_; ++j) {
            float body = 0.0f;
            for (int dj = -1; dj <= 0; ++dj)
                for (int di = -1; di <= 0; ++di) {
                    const int jj = j + dj;
                    if (jj < 0 || jj > rows_ - 2) continue;
                    body = std::max(body, cell[std::size_t(jj) * std::size_t(nAz_) + std::size_t((i + di + nAz_) % nAz_)]);
                }
            const float q = std::min(std::max(body, 0.0f), opt.maxRadius) / kUnit;
            tab_[std::size_t(i) * std::size_t(rows_) + std::size_t(j)].body = std::uint16_t(std::min(65535.0f, std::ceil(q)));
        }
    const int step = int(kLedge * dh_ / kUnit);
    std::vector<float> rowTop(std::size_t(rows_), 0.0f);
    maxR_ = 0.0f;
    for (int i = 0; i < nAz_; ++i) {
        Cell* col = &tab_[std::size_t(i) * std::size_t(rows_)];
        for (int j = 0; j < rows_; ++j) {
            const int k0 = std::max(0, j - kWin), k1 = std::min(rows_ - 1, j + kWin);
            std::uint16_t mx = 0;
            bool led = false;
            for (int k = k0; k <= k1; ++k) {
                mx = std::max(mx, col[k].body);
                if (k < k1 && std::abs(int(col[k + 1].body) - int(col[k].body)) > step) led = true;
            }
            col[j].hi = std::uint16_t((((std::uint32_t(mx) + 1u) >> 1) << 1) | (led ? 1u : 0u));
            info.ledge += led ? 1u : 0u;
            rowTop[std::size_t(j)] = std::max(rowTop[std::size_t(j)], float(col[j].hi >> 1) * (2.0f * kUnit));
            maxR_ = std::max(maxR_, float(col[j].body) * kUnit);
        }
    }
    rowMax_.assign(std::size_t(rows_), 0.0f);
    for (int j = 0; j < rows_; ++j) rowMax_[std::size_t(j)] = std::max(rowTop[std::size_t(j)], rowTop[std::size_t(std::min(j + 1, rows_ - 1))]);
    info.rows = std::uint32_t(rows_);
    info.az = std::uint32_t(nAz_);
    info.maxR = maxR_;
    info.bytes = bytes();
    info.ms = std::chrono::duration<float, std::milli>(clk::now() - tStart).count();
    if (info.covered == 0) { info.err = "no surface inside table"; return false; }
    id_ = g_nextId.fetch_add(1);
    ok_ = true;
    return true;
}

void TorsoShell::pose(const M34* bones, Pose& out) const {
    out.ok = false;
    if (!ok_ || !bones) return;
    float ssum = 0.0f;
    for (int i = 0; i < nNodes_; ++i) {
        const Node& nd = node_[i];
        const M34& M = bones[nd.bone];
        out.o[i] = M.point(nd.off);
        const V3 n = M.vec(nd.nL), x = M.vec(nd.xL), y = M.vec(nd.yL);
        const float nl = len(n), xl = len(x), yl = len(y);
        if (!finite(out.o[i]) || !(nl > 1e-6f) || !(xl > 1e-6f) || !(yl > 1e-6f) || !(nl < 1e6f)) return;
        out.n[i] = n * (1.0f / nl);
        out.x[i] = x * (1.0f / xl);
        out.y[i] = y * (1.0f / yl);
        ssum += nl;
    }
    out.s = ssum / float(nNodes_);
    out.ok = std::isfinite(out.s) && out.s > 1e-3f;
    if (!out.ok) return;
    V3 n[kMaxNodes], x[kMaxNodes], y[kMaxNodes];
    for (int i = 0; i < nNodes_; ++i) {
        const int a = i > 0 ? i - 1 : i, b = i + 1 < nNodes_ ? i + 1 : i;
        n[i] = out.n[a] + out.n[i] * 2.0f + out.n[b];
        x[i] = out.x[a] + out.x[i] * 2.0f + out.x[b];
        y[i] = out.y[a] + out.y[i] * 2.0f + out.y[b];
    }
    for (int i = 0; i < nNodes_; ++i) {
        const float nl = len(n[i]), xl = len(x[i]), yl = len(y[i]);
        if (!(nl > 1e-3f) || !(xl > 1e-3f) || !(yl > 1e-3f)) { out.ok = false; return; }
        out.n[i] = n[i] * (1.0f / nl);
        out.x[i] = x[i] * (1.0f / xl);
        out.y[i] = y[i] * (1.0f / yl);
    }
}

void TorsoShell::blend(const Pose& a, const Pose& b, float t, Pose& out) {
    for (int i = 0; i < kMaxNodes; ++i) {
        out.o[i] = a.o[i] + (b.o[i] - a.o[i]) * t;
        out.n[i] = a.n[i] + (b.n[i] - a.n[i]) * t;
        out.x[i] = a.x[i] + (b.x[i] - a.x[i]) * t;
        out.y[i] = a.y[i] + (b.y[i] - a.y[i]) * t;
    }
    out.s = a.s + (b.s - a.s) * t;
    out.ok = a.ok && b.ok;
}

void TorsoShell::frame(const Pose& p, Frame& f) const {
    f.ok = false;
    f.lo = V3{1e30f, 1e30f, 1e30f};
    f.hi = V3{-1e30f, -1e30f, -1e30f};
    if (!ok_ || !p.ok) return;
    V3 lo = p.o[0], hi = p.o[0];
    for (int s = 0; s + 1 < nNodes_; ++s) {
        Seg& g = f.seg[s];
        g.o = p.o[s];
        g.e = p.o[s + 1] - p.o[s];
        g.up = g.e * (1.0f / std::max(len(g.e), 1e-6f));
        const float a = dot(g.e, p.n[s]), b = dot(g.e, p.n[s + 1]);
        if (!(a > 1e-3f) || !(b > 1e-3f)) return;
        g.m0 = p.n[s] * (1.0f / a);
        g.m1 = p.n[s + 1] * (1.0f / b);
        g.x0 = p.x[s];
        g.dx = p.x[s + 1] - p.x[s];
        g.y0 = p.y[s];
        g.dy = p.y[s + 1] - p.y[s];
        g.h0 = node_[s].h;
        g.dh = node_[s + 1].h - node_[s].h;
        lo = vmin(lo, p.o[s + 1]);
        hi = vmax(hi, p.o[s + 1]);
    }
    const float pad = maxR_ * p.s + 3.0f;
    lo -= V3{pad, pad, pad};
    hi += V3{pad, pad, pad};
    if (!finite(lo) || !finite(hi)) return;
    f.lo = lo;
    f.hi = hi;
    f.s = p.s;
    f.ok = true;
}

V3 TorsoShell::toWorld(const Frame& f, float h, float th, float r) const {
    int s = 0;
    while (s + 2 < nNodes_ && h > node_[s + 1].h) ++s;
    const Seg& g = f.seg[s];
    const float t = g.dh > 1e-6f ? (h - g.h0) / g.dh : 0.0f;
    const V3 c = g.o + g.e * t;
    const V3 X = g.x0 + g.dx * t, Y = g.y0 + g.dy * t;
    const V3 N = g.m0 * (1.0f - t) + g.m1 * t;
    V3 d = X * std::cos(th) + Y * std::sin(th);
    const float nn = dot(N, N);
    if (nn > 1e-12f) d -= N * (dot(d, N) / nn);
    const float dl = len(d);
    return dl > 1e-6f ? c + d * (r / dl) : c;
}

float LegArmourRadius(const V3& a, const V3& b, const std::vector<V3>& pts, bool behindOnly) {
    const V3 ab = b - a;
    const float l2 = dot(ab, ab);
    std::vector<float> d;
    d.reserve(pts.size());
    for (const V3& p : pts) {
        float t = l2 > 1e-8f ? dot(p - a, ab) / l2 : 0.0f;
        t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
        const V3 c = a + ab * t;
        if (behindOnly ? p.y > c.y - 1.0f : p.y > c.y + 1.0f) continue;

        const float dist=len(p-c);
        if (dist<=(behindOnly ? 17.f : 14.f)) d.push_back(dist);
    }
    if (d.size() < 8) return 0.0f;
    const std::size_t k = std::min(d.size() - 1, std::size_t(float(d.size()) * 0.9f));
    std::nth_element(d.begin(), d.begin() + std::ptrdiff_t(k), d.end());
    return d[k];
}

}
