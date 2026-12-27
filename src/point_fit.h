// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "armour_faces.h"
#include "cloth_mesh.h"
#include "math_types.h"
#include "point_data.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

namespace dc {
class PointWarp {
public:
    static constexpr int around = 72, across = 9;
    static constexpr int along = 37, down = 9;
    static constexpr float gap = .5f;

private:
    static constexpr int spans = 16;
    static constexpr int rows = 9;
    static constexpr int drop = 8;
    static constexpr float rowStep = 2.f;
    static constexpr float tau = 6.28318530718f;
    static constexpr float reach = 8.f;
    static constexpr float corner = .4f;
    static constexpr float steep = 1.f;
    static constexpr float steepSide = 2.5f;
    static constexpr float bend = 2.5f;
    static constexpr float release = 9.f;
    static constexpr float follow = 22.f;
    static constexpr int rimStep = 3, edgeStep = 2;
    static constexpr float kNone = -1e6f;
    static constexpr V3 up{0.f, 0.f, 1.f};

    static float det(V3 a, V3 b) { return a.x * b.y - a.y * b.x; }
    static float sat(float t) { return std::clamp(t, 0.f, 1.f); }
    static float smooth(float t) { t = sat(t); return t * t * (3.f - 2.f * t); }
    static V3 mix(V3 a, V3 b, float w) { return a + (b - a) * w; }
    static V3 flat(V3 a) { return {a.x, a.y, 0.f}; }
    static V3 direction(float turn) { return {std::cos(turn), std::sin(turn), 0.f}; }
    static float turnOf(V3 v) { const float a = std::atan2(v.y, v.x); return a < 0.f ? a + tau : a; }

    static float backTurn(float turn) { return turn < .25f * tau ? turn + tau : turn; }

    struct Curve {
        static constexpr int most = PointFit::kLimit + 2;
        int n = 0;
        bool ring = false;
        std::array<float, most> at{};
        std::array<V3, most> v{}, slope{};

        void add(float t, V3 value) { if (n < most) { at[n] = t; v[n++] = value; } }

        void finish(bool closed, float same) {
            ring = closed;
            std::array<int, most> order{};
            for (int i = 0; i < n; ++i) order[i] = i;
            std::sort(order.begin(), order.begin() + n, [&](int a, int b) { return at[a] < at[b]; });
            const auto t0 = at;
            const auto v0 = v;
            int k = 0, shared = 1;
            for (int i = 0; i < n; ++i) {
                const int q = order[i];
                if (k && t0[q] - at[k - 1] < same) {
                    ++shared;
                    at[k - 1] += (t0[q] - at[k - 1]) / float(shared);
                    v[k - 1] = mix(v[k - 1], v0[q], 1.f / float(shared));
                    continue;
                }
                shared = 1;
                at[k] = t0[q];
                v[k++] = v0[q];
            }
            n = k;
            if (ring && n > 1 && at[0] + tau - at[n - 1] < same) v[0] = mix(v[0], v[--n], .5f);
            const auto step = [&](int i) { return i + 1 < n ? at[i + 1] - at[i] : at[0] + tau - at[i]; };
            for (int i = 0; i < n; ++i) {
                slope[i] = {};
                if (n < 2 || (!ring && (!i || i + 1 == n))) continue;
                const int b = (i + n - 1) % n, e = (i + 1) % n;
                const float h0 = step(b), h1 = step(i);
                for (int c = 0; c < 3; ++c) {
                    const float d0 = ((&v[i].x)[c] - (&v[b].x)[c]) / h0, d1 = ((&v[e].x)[c] - (&v[i].x)[c]) / h1;
                    if (d0 * d1 <= 0.f) continue;
                    const float a = 2.f * h1 + h0, g = h1 + 2.f * h0;
                    (&slope[i].x)[c] = (a + g) / (a / d0 + g / d1);
                }
            }
            if (ring || n < 2) return;
            for (const int q : {0, n - 1}) {
                const int i = q ? n - 2 : 0;
                const V3 chord = (v[i + 1] - v[i]) / step(i), next = q ? slope[n - 2] : slope[1];
                for (int c = 0; c < 3; ++c) {
                    const float d = (&chord.x)[c], s = n > 2 ? 1.5f * d - .5f * (&next.x)[c] : d;
                    (&slope[q].x)[c] = s * d <= 0.f ? 0.f : std::copysign(std::min(std::fabs(s), 3.f * std::fabs(d)), d);
                }
            }
        }
        V3 operator()(float t) const {
            if (!n) return {};
            if (n == 1) return v[0];
            int i = 0;
            float h, u;
            if (ring) {
                t -= tau * std::floor(t / tau);
                i = n - 1;
                for (int k = 0; k + 1 < n; ++k) if (t >= at[k] && t < at[k + 1]) i = k;
                h = i + 1 < n ? at[i + 1] - at[i] : at[0] + tau - at[i];
                float d = t - at[i];
                if (d < 0.f) d += tau;
                u = sat(d / h);
            } else {
                if (t <= at[0]) return v[0];
                if (t >= at[n - 1]) return v[n - 1];
                while (i + 2 < n && t >= at[i + 1]) ++i;
                h = at[i + 1] - at[i];
                u = sat((t - at[i]) / h);
            }
            const int e = (i + 1) % n;
            const float u2 = u * u, u3 = u2 * u;
            return v[i] * (2.f * u3 - 3.f * u2 + 1.f) + slope[i] * (h * (u3 - 2.f * u2 + u)) +
                   v[e] * (3.f * u2 - 2.f * u3) + slope[e] * (h * (u3 - u2));
        }
    };

    struct Band {
        float ri = 0, zi = 0, ro = 0, zo = 0;
        Band blend(const Band& b, float t) const {
            return {ri + t * (b.ri - ri), zi + t * (b.zi - zi),
                    ro + t * (b.ro - ro), zo + t * (b.zo - zo)};
        }
    };

    struct Lines {
        std::array<V3, around + 1> in{}, out{};
        std::array<V3, along> edge{};
    };
    struct Spot {
        float a = 0;
        float w = 0;
        float u = 0;
        float q = 0;
    };
    struct Frame { V3 at, side, out; };

    std::array<Band, around> band_{};
    V3 center_{}, hoodShift_{};
    std::array<std::array<float, rows>, spans + 1> back_{};
    std::array<float, spans + 1> distance_{};
    std::array<float, along> edgeTurn_{};
    float start_ = 0, left_ = 0, right_ = 0, fade_ = 0;
    bool shown_ = false;
    bool collar_ = false, cape_ = false;
    bool rims_ = false, edge_ = false;
    bool active_ = false;
    Lines made_{}, laid_{};

    std::array<std::array<float, across>, around> lift_{}, low_{};
    std::array<std::array<float, down>, along> backLift_{}, backLow_{};
    std::array<std::array<float, drop>, along> hang_{};

    Band bandAt(float a) const {
        const int i = int(a) % around;
        return band_[i].blend(band_[(i + 1) % around], a - std::floor(a));
    }
    template <std::size_t N>
    static V3 on(const std::array<V3, N>& line, float t) {
        const int i = std::clamp(int(t), 0, int(N) - 2);
        return mix(line[i], line[i + 1], sat(t - float(i)));
    }

    static V3 slopeOf(const std::array<V3, around + 1>& ring, float a) {
        const float n = float(around);
        return on(ring, a + bend > n ? a + bend - n : a + bend) - on(ring, a < bend ? a - bend + n : a - bend);
    }
    static V3 slopeOf(const std::array<V3, along>& edge, float u) {
        return on(edge, std::min(u + bend, float(along - 1))) - on(edge, std::max(u - bend, 0.f));
    }

    static V3 edgeOut(const Lines& s, float u) {
        const V3 run = slopeOf(s.edge, u);
        return unitOr({run.y, -std::max(std::fabs(run.x), .2f * std::fabs(run.y)), 0.f}, {0, -1, 0});
    }
    static float climb(float q) { return .7f * q + .3f * smooth(q); }

    Frame sheet(const Lines& s, const Spot& p) const {
        Frame f;
        if (p.q > 0.f) {
            const V3 i = on(s.in, p.a), o = on(s.out, p.a), d = direction(p.a * (tau / float(around)));
            f.at = mix(i, o, p.w);
            f.side = unitOr(mix(slopeOf(s.in, p.a), slopeOf(s.out, p.a), p.w), cross(up, d));
            f.out = unitOr(cross(o - i + d * .5f, f.side), up);
            if (p.q < 1.f) {
                const V3 e = on(s.edge, p.u), run = unitOr(slopeOf(s.edge, p.u), {1, 0, 0});
                const V3 behind = unitOr(cross(run, unitOr({0.f, o.y - e.y, std::max(o.z - e.z, 1.f)}, up)), {0, -1, 0});
                f.at = mix(e, f.at, climb(p.q));
                f.out = unitOr(mix(mix(edgeOut(s, p.u), behind, smooth(4.f * p.q)), f.out, smooth(2.f * p.q - 1.f)), behind);
                f.side = unitOr(mix(run, f.side, smooth(p.q)), run);
            }
        } else {
            f.at = on(s.edge, p.u);
            f.side = unitOr(slopeOf(s.edge, p.u), {1, 0, 0});
            f.out = edgeOut(s, p.u);
        }
        f.side = unitOr(f.side - f.out * dot(f.side, f.out), {1, 0, 0});
        return f;
    }
    template <std::size_t A, std::size_t B>
    static float look(const std::array<std::array<float, B>, A>& g, float a, float b, bool ring) {
        const int i = std::clamp(int(a), 0, int(A) - 1), j = std::clamp(int(b), 0, int(B) - 2);
        const int k = i + 1 < int(A) ? i + 1 : ring ? 0 : i;
        const float x = sat(a - float(i)), y = sat(b - float(j));
        const auto row = [&](int n) { return g[n][j] + (g[n][j + 1] - g[n][j]) * y; };
        return row(i) + (row(k) - row(i)) * x;
    }

    float look(const std::array<std::array<float, across>, around>& ring, const std::array<std::array<float, down>, along>& back, const Spot& s) const {
        const float r = s.q > 0.f && collar_ ? look(ring, s.a, s.w * float(across - 1), true) : 0.f;
        if (s.q >= 1.f) return r;
        const float k = smooth(2.f * s.q - 1.f);
        return look(back, s.u, s.q * float(down - 1), false) * (1.f - k) + r * k;
    }

    struct Ray { V3 way; float own, length; };
    static V3 shiftOf(const std::vector<Ray>& rays) {
        if (rays.size() < 3) return {};
        float n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0, r = 0, rx = 0, ry = 0;
        for (const auto& [d, own, v] : rays) {
            n += own * own; x += d.x * own; y += d.y * own; xx += d.x * d.x; xy += d.x * d.y; yy += d.y * d.y;
            r += v * own; rx += v * d.x; ry += v * d.y;
        }
        if (!(n > 1e-3f)) return {};
        const float a = xx - x * x / n, b = xy - x * y / n, c = yy - y * y / n, p = rx - r * x / n, q = ry - r * y / n;
        const float whole = a * c - b * b;
        if (!(whole > 1e-3f)) return {};
        return {(p * c - q * b) / whole, (q * a - p * b) / whole, 0.f};
    }

    bool measureCollar(const std::vector<V3>& rest, const std::vector<std::uint32_t>& ids) {
        struct Cut { V3 a, b; };
        constexpr float high = 32.f, turn = tau / float(around);
        const float low = std::max(13.f, start_ + 3.f);
        std::vector<Cut> cuts[around];
        std::array<bool, around> found{};
        center_ = {0, 3, 0};
        for (int pass = 0; pass < 2; ++pass) {
            for (auto& c : cuts) c.clear();
            for (std::size_t t = 0; t + 2 < ids.size(); t += 3) {
                if (ids[t] >= rest.size() || ids[t + 1] >= rest.size() || ids[t + 2] >= rest.size()) continue;
                const V3 p[3] = {rest[ids[t]] - center_, rest[ids[t + 1]] - center_, rest[ids[t + 2]] - center_};
                if (!finite(p[0]) || !finite(p[1]) || !finite(p[2])) continue;
                const float top = max3(p[0].z, p[1].z, p[2].z), foot = std::min({p[0].z, p[1].z, p[2].z});
                if (top < low || foot > high || std::min({len2(flat(p[0])), len2(flat(p[1])), len2(flat(p[2]))}) > 40.f * 40.f) continue;
                const float a = turnOf(p[0]);
                const float b = std::remainder(turnOf(p[1]) - a, tau), c = std::remainder(turnOf(p[2]) - a, tau);
                const float from = std::min({0.f, b, c}), to = std::max({0.f, b, c});
                if (to - from > .5f * tau) continue;
                for (int i = int(std::ceil((a + from) / turn)); float(i) * turn <= a + to; ++i) {
                    const V3 d = direction(float(i) * turn), side{-d.y, d.x, 0.f};
                    V3 hit[3];
                    int n = 0;
                    for (int k = 0; k < 3 && n < 2; ++k) {
                        const V3 &q = p[k], &r = p[(k + 1) % 3];
                        const float s = dot(q, side), e = dot(r, side);
                        if ((s < 0.f) == (e < 0.f)) continue;
                        const V3 at = mix(q, r, s / (s - e));
                        hit[n++] = {dot(at, d), 0.f, at.z};
                    }
                    if (n < 2 || hit[0].x < 1.f || hit[1].x < 1.f) continue;
                    if (hit[0].z > hit[1].z) std::swap(hit[0], hit[1]);
                    if (hit[1].z < low || hit[0].z > high) continue;
                    const float rise = std::max(1e-5f, hit[1].z - hit[0].z);
                    const V3 x = hit[0], y = hit[1];
                    if (x.z < low) hit[0] = mix(x, y, (low - x.z) / rise);
                    if (y.z > high) hit[1] = mix(x, y, (high - x.z) / rise);
                    cuts[((i % around) + around) % around].push_back({hit[0], hit[1]});
                }
            }
            int covered = 0;
            for (int i = 0; i < around; ++i) {
                Band& b = band_[i];
                b = {1e6f, 0.f, -1e6f, 0.f};
                for (const Cut& c : cuts[i]) for (const V3& p : {c.a, c.b}) {
                    if (p.x < b.ri) { b.ri = p.x; b.zi = p.z; }
                    if (p.x > b.ro) { b.ro = p.x; b.zo = p.z; }
                }
                found[i] = !cuts[i].empty();
                covered += found[i];
            }
            if (covered < around / 4) return false;
            if (pass || covered < around * 2 / 3) continue;
            std::vector<Ray> rays;
            for (int i = 0; i < around; ++i) if (found[i]) rays.push_back({direction(float(i) * turn), 1.f, band_[i].ri});
            center_ += shiftOf(rays) * .8f;
        }

        const auto wide = band_;
        for (int i = 0; i < around; ++i) if (found[i]) {
            for (int k = 1; k < around / 2; ++k) for (const int j : {(i + k) % around, (i + around - k) % around})
                if (found[j]) band_[i].ro = std::min(band_[i].ro, wide[j].ro + 7.f * turn * float(k));
            if (band_[i].ro > wide[i].ro - .01f) continue;
            float z = low;
            for (const Cut& c : cuts[i]) {
                const float a = c.a.x - band_[i].ro, b = c.b.x - band_[i].ro;
                if ((a < 0.f) != (b < 0.f)) z = std::max(z, mix(c.a, c.b, a / (a - b)).z);
            }
            band_[i].zo = z;
        }
        for (int i = 0; i < around; ++i) if (!found[i]) {
            int l = 1, r = 1;
            while (!found[(i + around - l) % around]) ++l;
            while (!found[(i + r) % around]) ++r;
            band_[i] = band_[(i + around - l) % around].blend(band_[(i + r) % around], float(l) / float(l + r));
        }
        for (int k = 0; k < 3; ++k) {
            const auto old = band_;
            for (int i = 0; i < around; ++i)
                band_[i] = old[i].blend(old[(i + around - 1) % around].blend(old[(i + 1) % around], .5f), .5f);
        }

        for (int k = 0; k < 80; ++k) {
            const auto old = band_;
            const auto ease = [](float& r, float& z, float toR, float toZ) {
                const float off = std::hypot(toR - r, toZ - z), t = off > corner ? .5f * (1.f - corner / off) : 0.f;
                r += (toR - r) * t;
                z += (toZ - z) * t;
            };
            for (int i = 0; i < around; ++i) {
                const Band m = old[(i + around - 1) % around].blend(old[(i + 1) % around], .5f);
                ease(band_[i].ri, band_[i].zi, m.ri, m.zi);
                ease(band_[i].ro, band_[i].zo, m.ro, m.zo);
            }
        }
        for (int i = 0; i <= around; ++i) {
            const V3 d = direction(turn * float(i % around));
            Band& b = band_[i % around];
            b.ro = std::max(b.ro, b.ri + 1.f);
            made_.in[i] = center_ + d * b.ri + up * b.zi;
            made_.out[i] = center_ + d * b.ro + up * b.zo;
        }
        return true;
    }

    bool measureEdge(const std::vector<V3>& rest) {
        float hem = start_;
        std::vector<V3> cloth;
        for (V3 p : rest) if (finite(p)) {
            hem = std::min(hem, p.z);
            if (p.y > 0.f || p.z > start_ + 9.f || p.z < start_ - 9.f - rowStep * float(rows - 1)) continue;
            cloth.push_back(p);
            if (std::fabs(p.z - start_) > 9.f) continue;
            const float cost = .25f * std::fabs(p.z - start_);
            left_ = std::min(left_, p.x + cost);
            right_ = std::max(right_, p.x - cost);
        }
        if (right_ - left_ < 2.f || start_ - hem < 1.f) return false;
        if (cloth.size() > 3000) {
            const std::size_t skip = cloth.size() / 1500;
            std::size_t n = 0;
            for (std::size_t i = 0; i < cloth.size(); i += skip) cloth[n++] = cloth[i];
            cloth.resize(n);
        }

        const float dx = (right_ - left_) / float(spans);
        for (int i = 0; i <= spans; ++i) for (int k = 0; k < rows; ++k) {
            const float x = left_ + float(i) * dx, z = start_ - rowStep * float(k);
            bool found = false;
            for (float r = 4.5f; r < 40.f && !found; r *= 1.6f) {
                float sum = 0.f, weight = 0.f, most = kNone;
                for (int pass = 0; pass < 2; ++pass) for (V3 p : cloth) {
                    const float a = (p.x - x) / r, b = (p.z - z) / (.8f * r), c = 1.f - a * a - b * b;
                    if (c <= 0.f) continue;
                    if (!pass) { if (c > .15f) most = std::max(most, p.y); continue; }
                    const float e = c * c * std::exp(std::clamp(p.y - most, -20.f, 1.f));
                    sum += p.y * e;
                    weight += e;
                }
                found = weight > 1e-5f && most > kNone;
                if (found) back_[i][k] = sum / weight;
            }
            if (!found) return false;
        }
        for (int k = 0; k < rows; ++k) {
            const auto old = back_;
            for (int i = 1; i < spans; ++i) back_[i][k] = .5f * old[i][k] + .25f * (old[i - 1][k] + old[i + 1][k]);
        }
        for (int i = 1; i <= spans; ++i) {
            const float dy = back_[i][0] - back_[i - 1][0];
            distance_[i] = distance_[i - 1] + std::sqrt(dx * dx + dy * dy);
        }
        for (int i = 0; i < along; ++i) made_.edge[i] = edgeAt(float(i) / float(along - 1));
        fade_ = .92f * (start_ - hem);
        return true;
    }
    float spanOf(float x) const { return sat((x - left_) / (right_ - left_)) * float(spans); }
    float backAt(float x, float depth) const {
        const float s = spanOf(x), k = std::clamp(depth / rowStep, 0.f, float(rows - 1));
        const int i = std::min(int(s), spans - 1), j = std::min(int(k), rows - 2);
        const float a = s - float(i), b = k - float(j);
        const auto row = [&](int n) { return back_[n][j] + (back_[n][j + 1] - back_[n][j]) * b; };
        return row(i) + (row(i + 1) - row(i)) * a;
    }
    float shareAt(float x) const {
        const float s = spanOf(x);
        const int i = std::min(int(s), spans - 1);
        return (distance_[i] + (distance_[i + 1] - distance_[i]) * (s - float(i))) / distance_[spans];
    }
    V3 edgeAt(float share) const {
        const float want = share * distance_[spans];
        int i = 0;
        while (i + 1 < spans && distance_[i + 1] < want) ++i;
        const float t = sat((want - distance_[i]) / std::max(1e-4f, distance_[i + 1] - distance_[i]));
        const float x = left_ + (float(i) + t) * (right_ - left_) / float(spans);
        return {x, backAt(x, 0.f), start_};
    }

    float edgeTurned(float turn) const {
        turn = backTurn(turn);
        if (turn <= edgeTurn_[0]) return 0.f;
        for (int i = 0; i + 1 < along; ++i) if (turn < edgeTurn_[i + 1])
            return float(i) + sat((turn - edgeTurn_[i]) / std::max(1e-5f, edgeTurn_[i + 1] - edgeTurn_[i]));
        return float(along - 1);
    }

    float ringAt(int i) const {
        const float a = edgeTurn_[i] * (float(around) / tau);
        return a < float(around) ? a : a - float(around);
    }

    V3 middleOf(const PointFit& f) const {
        V3 seen = flat(center_);
        for (int g : {1, 0}) {
            const auto& p = f.groups[g];
            if (p.size() < 3) continue;
            V3 mean{};
            for (const V3& v : p) mean += flat(v) / float(p.size());
            std::vector<V3> v;
            for (const V3& q : p) v.push_back(flat(q) - mean);
            std::sort(v.begin(), v.end(), [](const V3& a, const V3& b) { return turnOf(a) < turnOf(b); });
            float area = 0.f, border = 0.f, made = 0.f;
            for (std::size_t i = 0; i < v.size(); ++i) {
                const V3 x = v[i], y = v[(i + 1) % v.size()];
                area += .5f * det(x, y);
                border += len(y - x);
            }
            const auto& rim = g ? made_.out : made_.in;
            for (int i = 0; i < around; ++i) made += .5f * det(rim[i] - center_, rim[i + 1] - center_);
            if (area < 1.f || border <= 0.f) continue;

            const float round = smooth((2.f * tau * area / (border * border) - .4f) / .25f) * smooth((area / std::max(1.f, made) - .2f) / .3f);
            V3 shift{};
            for (int pass = 0; pass < 5; ++pass) {
                std::vector<Ray> rays;
                for (const V3& q : p) if (const V3 way = flat(q - center_) - shift; len2(way) > .04f)
                    rays.push_back({unitOr(way, {}), len(flat(on(rim, turnOf(way) * (float(around) / tau)) - center_)), len(way)});
                shift += shiftOf(rays) * .8f;
                if (const float way = len(shift); way > 7.f) shift = shift * (7.f / way);
            }

            seen = mix(seen, flat(center_) + shift, g ? .5f * round : round);
        }
        return seen;
    }

    static float stands(const ArmourFaces& armour, V3 at, V3 out, float deep) {
        ArmourFaces::Hit hit;
        return armour.first(at + out * reach, out * -1.f, reach + deep, hit) ? reach - hit.t : kNone;
    }

    static V3 snap(const ArmourFaces& armour, V3 mark, V3 out) {
        ArmourFaces::Hit hit;
        for (const V3 d : {out, up, V3{0, -1, 0}, V3{1, 0, 0}})
            if (armour.first(mark + d * .3f, d * -1.f, .6f, hit)) return mark;
        const float off = stands(armour, mark, out, 5.f);
        return off > kNone && off < 5.f ? mark + out * off : mark;
    }

    template <std::size_t N>
    static void even(std::array<V3, N>& way, bool ring) {
        const int n = int(N);
        const auto next = [&](int i, int d) { i += d; return ring ? (i + n) % n : std::clamp(i, 0, n - 1); };
        for (int k = 0; k < 5; ++k) {
            const auto old = way;
            for (int i = 0; i < n; ++i) way[i] = unitOr(old[i] * 2.f + old[next(i, -1)] + old[next(i, 1)], old[i]);
        }
    }

    template <std::size_t N, class Line>
    static std::array<float, N> settle(const Line& line, const std::array<float, N>& need, const std::array<float, N>& from, bool ring) {
        std::array<float, N> off{}, step{}, room{};
        const int n = int(N);
        const auto next = [&](int i, int d) { i += d; return ring ? (i + n) % n : std::clamp(i, 0, n - 1); };
        const auto both = [&](auto&& f) {
            for (int k = 0; k < (ring ? 2 * n : n); ++k) f(k % n, next(k % n, -1), step[next(k % n, -1)]);
            for (int k = (ring ? 2 * n : n) - 1; k >= 0; --k) f(k % n, next(k % n, 1), step[k % n]);
        };
        for (int i = 0; i < n; ++i) {
            step[i] = steep * len(line[next(i, 1)] - line[i]);
            off[i] = need[i] > kNone ? need[i] : 0.f;
        }

        for (int i = 0; i < n; ++i)
            room[i] = from[i] < 1.f ? std::max(0.f, 2.f * from[i] - 1.f) * std::max(step[i], step[next(i, -1)]) : 1e6f;
        for (int k = 0; k < 24; ++k) for (int i = 0; i < n; ++i)
            if (!(need[i] > kNone)) off[i] = .5f * (off[next(i, -1)] + off[next(i, 1)]);
        both([&](int i, int k, float d) { room[i] = std::min(room[i], room[k] + d); });

        std::array<float, N> low{};
        for (int i = 0; i < n; ++i)
            low[i] = std::min({off[i], off[next(i, -1)] + .25f * step[next(i, -1)], off[next(i, 1)] + .25f * step[i]});
        for (int i = 0; i < n; ++i) {
            if (off[i] > 0.f) off[i] = std::max(0.f, max3(low[i], low[next(i, -1)], low[next(i, 1)]));
            off[i] = std::clamp(off[i], -room[i], room[i]);
        }
        const auto least = off;
        both([&](int i, int k, float d) { off[i] = std::max(off[i], off[k] - d); });
        for (int k = 0; k < 4; ++k) {
            const auto old = off;
            for (int i = 0; i < n; ++i)
                off[i] = std::clamp(std::max(least[i] > 0.f ? least[i] : -1e6f, .5f * old[i] + .25f * (old[next(i, -1)] + old[next(i, 1)])), -room[i], room[i]);
        }
        return off;
    }

    void markRims(const PointFit& f, const ArmourFaces* armour) {
        const V3 middle = middleOf(f);
        std::array<Curve, 2> move;
        for (int g = 0; g < 2; ++g) {
            for (V3 p : f.groups[g]) {
                const V3 v = flat(p - middle);
                if (!finite(p) || len2(v) < .04f) continue;
                const float t = turnOf(v), a = t * (float(around) / tau);
                if (armour) p = snap(*armour, p, unitOr(up + unitOr(v, {}) * .6f, up));
                move[g].add(t, p - on(g ? made_.out : made_.in, a));
            }
            move[g].finish(true, .05f);
        }
        const Curve& in = move[0].n ? move[0] : move[1];
        const Curve& out = move[1].n ? move[1] : move[0];
        for (int i = 0; i <= around; ++i) {
            const float t = tau * float(i % around) / float(around);
            const V3 d = direction(t);
            V3 a = made_.in[i] + in(t), b = made_.out[i] + out(t);
            const float wide = dot(b - a, d);
            if (wide < 1.f) (move[1].n && !move[0].n ? a : b) += d * (move[1].n && !move[0].n ? wide - 1.f : 1.f - wide);
            laid_.in[i] = a;
            laid_.out[i] = b;
        }
        if (!armour) return;
        for (int g = 0; g < 2; ++g) {
            auto& ring = g ? laid_.out : laid_.in;
            std::array<V3, around> way{};
            std::array<float, around> need{}, from{};
            for (int i = 0; i < around; ++i) way[i] = sheet(laid_, {float(i), float(g), 0.f, 1.f}).out;
            even(way, true);
            for (int i = 0; i < around; ++i) {
                from[i] = float(around);
                for (int k = 0; k < move[g].n; ++k)
                    from[i] = std::min(from[i], std::fabs(std::remainder(float(i) - move[g].at[k] * (float(around) / tau), float(around))));
                need[i] = stands(*armour, ring[i], way[i], 2.f);
            }
            const auto off = settle(ring, need, from, true);
            for (int i = 0; i < around; ++i) ring[i] += way[i] * off[i];
            ring[around] = ring[0];
        }
    }

    void markEdge(const PointFit& f, const ArmourFaces* armour) {
        std::vector<V3> p;
        for (V3 v : f.groups[2]) if (finite(v)) p.push_back(armour ? snap(*armour, v, {0, -1, 0}) : v);
        std::sort(p.begin(), p.end(), [](const V3& a, const V3& b) { return a.x < b.x; });
        if (p.empty()) return;
        const float half = .5f * (right_ - left_), middle = .5f * (left_ + right_);
        const float endL = smooth(((middle - p.front().x) / half - .4f) / .3f), endR = smooth(((p.back().x - middle) / half - .4f) / .3f);
        const float l = (1.f - endL) * shareAt(p.front().x), r = 1.f - (1.f - endR) * (1.f - shareAt(p.back().x));
        float whole = 0.f, at = 0.f;
        for (std::size_t i = 1; i < p.size(); ++i) whole += len(p[i] - p[i - 1]);
        Curve move;
        for (std::size_t i = 0; i < p.size(); ++i) {
            if (i) at += len(p[i] - p[i - 1]);
            const float share = p.size() == 1 ? (endR > endL ? r : l) : l + (r - l) * (whole > 0.f ? at / whole : .5f);
            move.add(share, p[i] - edgeAt(share));
        }
        const V3 first = move.v[0], last = move.v[move.n - 1];
        const float start = move.at[0], end = move.at[move.n - 1];
        if (start > .02f) move.add(0.f, {first.x * endL, first.y, first.z});
        if (end < .98f) move.add(1.f, {last.x * endR, last.y, last.z});
        move.finish(false, .01f);
        for (int i = 0; i < along; ++i) laid_.edge[i] = made_.edge[i] + move(float(i) / float(along - 1));
        if (!armour) return;
        std::array<V3, along> way{};
        std::array<float, along> need{}, from{};
        for (int i = 0; i < along; ++i) way[i] = edgeOut(laid_, float(i));
        even(way, false);
        for (int i = 0; i < along; ++i) {
            from[i] = float(along);
            for (int k = 0; k < move.n; ++k) if (move.at[k] > start - 1e-3f && move.at[k] < end + 1e-3f)
                from[i] = std::min(from[i], std::fabs(float(i) - move.at[k] * float(along - 1)));
            need[i] = stands(*armour, laid_.edge[i], way[i], 4.f);
        }
        const auto off = settle(laid_.edge, need, from, false);
        for (int i = 0; i < along; ++i) laid_.edge[i] += way[i] * off[i];
    }

    template <std::size_t A, std::size_t B>
    static void drain(std::array<std::array<float, B>, A>& lift, bool ring) {
        const int n = int(A), m = int(B);
        for (const bool least : {true, false}) {
            const auto old = lift;
            for (int i = 0; i < n; ++i) for (int j = 1; j + 1 < m; ++j) for (int a = i - 1; a <= i + 1; ++a) for (int b = std::max(1, j - 1); b <= std::min(m - 2, j + 1); ++b) {
                const float v = old[ring ? (a + n) % n : std::clamp(a, 0, n - 1)][b];
                lift[i][j] = least ? std::min(lift[i][j], v) : std::max(lift[i][j], v);
            }
        }
    }

    template <std::size_t A, std::size_t B>
    static void tighten(std::array<std::array<float, B>, A>& lift, bool ring) {
        const auto need = lift;
        const int n = int(A), m = int(B);
        for (int k = 0; k < 80; ++k) for (int i = 0; i < n; ++i) for (int j = 1; j + 1 < m; ++j) {
            const float a = lift[ring ? (i + n - 1) % n : std::max(i - 1, 0)][j], b = lift[ring ? (i + 1) % n : std::min(i + 1, n - 1)][j];
            lift[i][j] = std::max(need[i][j], .25f * (a + b + lift[i][j - 1] + lift[i][j + 1]));
        }
    }

    template <std::size_t B>
    static void flatten(std::array<float, B>& lift, float wide) {
        for (int j = 1; j + 1 < int(B); ++j) lift[j] = std::min(lift[j], .3f + 2.f * steep * wide * float(std::min(j, int(B) - 1 - j)) / float(B - 1));
    }
    void lay(const ArmourFaces& armour) {
        if (collar_) {
            for (int i = 0; i < around; ++i) for (int j = 1; j + 1 < across; ++j) {
                const auto f = sheet(laid_, {float(i), float(j) / float(across - 1), 0.f, 1.f});
                lift_[i][j] = std::max(0.f, stands(armour, f.at, f.out, 0.f));
            }
            drain(lift_, true);
            for (int i = 0; i < around; ++i) flatten(lift_[i], len(laid_.out[i] - laid_.in[i]));
            tighten(lift_, true);
        }
        if (edge_ && collar_) {
            for (int i = 0; i < along; ++i) for (int j = 1; j + 1 < down; ++j) {
                const auto f = sheet(laid_, {ringAt(i), 1.f, float(i), float(j) / float(down - 1)});
                backLift_[i][j] = std::max(0.f, stands(armour, f.at, f.out, 0.f));
            }
            drain(backLift_, false);
            for (int i = 0; i < along; ++i) flatten(backLift_[i], len(on(laid_.out, ringAt(i)) - laid_.edge[i]));
            tighten(backLift_, false);
        }
    }

    void measureLow(const std::vector<V3>& rest) {
        constexpr float open = 1e6f, slope = .55f;
        for (auto& r : low_) r.fill(open);
        for (auto& r : backLow_) r.fill(open);
        for (const V3& p : rest) {
            if (!finite(p) || p.z <= start_ || p.z > 34.f) continue;
            const Spot s = spotOf(p);
            const Frame f = sheet(made_, s);
            const V3 off = p - f.at;
            const float high = dot(off, f.out);
            if (high < -4.f || high > 9.f || len2(off - f.out * high) > 16.f) continue;
            if (s.q >= 1.f) {
                const float wide = std::max(1.f, len(on(made_.out, s.a) - on(made_.in, s.a))) / float(across - 1);
                const float step = (tau / float(around)) * std::max(6.f, len(flat(p - center_)));
                const int n = std::min(around / 2, int(9.f / step) + 1), at = int(s.a);
                for (int k = -n; k <= n; ++k) {
                    auto& row = low_[(at + k + around) % around];
                    const float a = (float(at + k) - s.a) * step;
                    for (int j = 0; j < across; ++j) {
                        const float b = (float(j) - s.w * float(across - 1)) * wide;
                        row[j] = std::min(row[j], high + slope * std::sqrt(a * a + b * b));
                    }
                }
            }
            if (s.q < 1.f || (s.w >= 1.f && p.y < 0.f)) {
                const float tall = std::max(4.f, len(on(made_.out, s.a) - on(made_.edge, s.u))) / float(down - 1);
                const float step = distance_[spans] / float(along - 1);
                const int n = int(9.f / std::max(.2f, step)) + 1;
                for (int i = std::max(0, int(s.u) - n); i <= std::min(along - 1, int(s.u) + n); ++i) for (int j = 0; j < down; ++j) {
                    const float a = (float(i) - s.u) * step, b = (float(j) - s.q * float(down - 1)) * tall;
                    backLow_[i][j] = std::min(backLow_[i][j], high + slope * std::sqrt(a * a + b * b));
                }
            }
        }
        for (auto& r : low_) for (auto& v : r) v = v > 6.f ? 0.f : std::clamp(v, -3.f, 5.f);
        for (auto& r : backLow_) for (auto& v : r) v = v > 6.f ? 0.f : std::clamp(v, -3.f, 5.f);
    }

    float fadeAt(float depth) const {
        if (depth <= 0.f) return 1.f;
        return cape_ ? 1.f - (.5f * sat(depth / fade_) + .5f * smooth(depth / fade_)) : 1.f - smooth(depth / 8.f);
    }

    void layBelow(const ArmourFaces* armour) {
        std::array<std::array<V3, drop>, along> way{};
        std::array<V3, along> side{};
        for (int i = 0; i < along; ++i) {
            const V3 move = laid_.edge[i] - made_.edge[i], x = made_.edge[i];
            side[i] = edgeOut(laid_, float(i));
            for (int k = 0; k < drop; ++k) {
                const float d = rowStep * float(k);
                way[i][k] = V3{x.x, backAt(x.x, d), start_ - d} + (move + side[i] * gap) * fadeAt(d);
            }
            const V3 a = way[i][0], b = way[i][drop - 1];
            for (int k = 0; k < drop; ++k)
                hang_[i][k] = std::clamp(dot(mix(a, b, float(k) / float(drop - 1)) - way[i][k], side[i]), -6.f, 6.f);
        }
        if (!armour) return;
        std::array<std::array<float, drop>, along> over{};
        for (int i = 0; i < along; ++i) for (int k = 1; k < drop; ++k)
            over[i][k] = std::max(0.f, stands(*armour, way[i][k] + side[i] * hang_[i][k], side[i], gap) + gap);
        for (int i = 0; i < along; ++i) over[i][drop - 1] = std::min(over[i][drop - 1], 4.f);
        tighten(over, false);
        for (int i = 0; i < along; ++i) for (int k = 0; k < drop; ++k) hang_[i][k] += over[i][k];
    }
    float hangAt(float u, float depth) const {
        constexpr float deep = rowStep * float(drop - 1);
        return look(hang_, u, std::min(depth, deep) / rowStep, false) * (1.f - smooth((depth - deep) / 20.f));
    }

    static float behind(V3 p) { return smooth((2.f - p.y) / 6.f); }

    float backShare(V3 p) const {
        return collar_ ? 1.f : 1.f - smooth((p.y - backAt(p.x, std::max(0.f, start_ - p.z)) - 2.f) / 10.f);
    }

    Spot spotOf(V3 p) const {
        Spot s;
        const float byX = cape_ ? shareAt(p.x) * float(along - 1) : 0.f;
        s.u = byX;
        if (!collar_) return s;
        const V3 v = flat(p - center_);
        const float turn = turnOf(unitOr(v, {1, 0, 0}));
        s.a = std::min(turn * (float(around) / tau), float(around) - 1e-3f);
        const Band b = bandAt(s.a);
        s.w = sat((len(v) - b.ri) / (b.ro - b.ri));
        s.q = 1.f;
        if (!cape_) return s;
        const float z = b.zi + (b.zo - b.zi) * s.w, h = std::max(0.f, p.z - start_);
        const float rest = std::max(0.f, z - p.z) + std::max(0.f, len(v) - b.ro);
        s.q = 1.f - behind(p) * (1.f - h / std::max(4.f, h + rest));
        s.u += (edgeTurned(turn) - byX) * smooth(3.f * s.q);
        return s;
    }

    static float startOf(const std::vector<V3>& rest, float collarStart) {
        float top = kNone;
        for (const V3& p : rest) if (finite(p) && p.y <= 0.f) top = std::max(top, p.z);
        return top > kNone ? std::min(top, collarStart) : collarStart;
    }

public:
    static bool valid(const PointFit& fit, bool showCollar, bool showCape) { return fit.ready(showCollar, showCape); }

    void build(const PointFit& fit, const std::vector<V3>& primaryRest, const std::vector<std::uint32_t>& triangles,
               float collarStart, bool showCollar, bool showCape, const ArmourFaces* armour = nullptr) {
        *this = PointWarp{};
        if (!fit.enabled || !std::isfinite(collarStart) || !valid(fit, showCollar, showCape)) return;
        if (armour && armour->empty()) armour = nullptr;
        start_ = startOf(primaryRest, collarStart);
        shown_ = showCollar;
        collar_ = showCollar && measureCollar(primaryRest, triangles);
        cape_ = showCape && measureEdge(primaryRest);
        rims_ = collar_ && !(fit.groups[0].empty() && fit.groups[1].empty());
        edge_ = cape_ && !fit.groups[2].empty();
        active_ = rims_ || edge_;
        if (!active_) return;
        if (collar_ && cape_) for (int i = 0; i < along; ++i) {
            edgeTurn_[i] = backTurn(turnOf(flat(made_.edge[i] - center_)));
            if (i) edgeTurn_[i] = std::max(edgeTurn_[i], edgeTurn_[i - 1]);
        }
        laid_ = made_;
        if (collar_) markRims(fit, armour);
        if (edge_) markEdge(fit, armour);
        else if (cape_) for (int i = 0; i < along; ++i) {
            const float a = ringAt(i);
            laid_.edge[i] = made_.edge[i] + on(laid_.out, a) - on(made_.out, a);
        }
        if (collar_) {
            for (int i = 0; i < around; ++i) hoodShift_ += (laid_.in[i] - made_.in[i]) / float(around);
            hoodShift_ += up * gap;
            measureLow(primaryRest);
        }
        if (armour) lay(*armour);
        if (edge_) layBelow(armour);
    }

    bool active() const { return active_; }
    bool rims() const { return rims_; }
    bool edge() const { return edge_; }

    V3 at(V3 rest) const {
        if (!active_ || !finite(rest)) return rest;
        const float h = rest.z - start_;
        const Spot s = spotOf(rest);
        const Frame from = sheet(made_, s), to = sheet(laid_, s);
        const V3 off = rest - from.at;

        const float cloth = 1.f - smooth((len(off) - 4.f) / 6.f);
        V3 own = off;
        if (collar_) {
            const float ease = cloth * smooth(4.f * s.q);
            own -= from.out * (std::min(look(low_, backLow_, s), dot(off, from.out)) * ease);

            const float made = len(on(made_.out, s.a) - on(made_.in, s.a)), now = len(on(laid_.out, s.a) - on(laid_.in, s.a));
            const float thin = (1.f - std::clamp(now / std::max(1.f, made), .4f, 1.f)) * smooth(s.q);
            own -= from.out * (dot(own, from.out) * thin * ease);
            const V3 turned = to.side * dot(own, from.side) + to.out * dot(own, from.out) +
                              cross(to.out, to.side) * dot(own, cross(from.out, from.side));
            own = mix(own, turned, ease);
        }
        V3 move = to.at + to.out * (look(lift_, backLift_, s) + gap) + own - rest;
        float closed = 0.f;
        if (collar_) {
            const Band b = bandAt(s.a);
            const float neck = sat(len(flat(rest - center_)) / std::max(1.f, b.ri));
            move = mix(hoodShift_, move, neck * (1.f - smooth((rest.z - 29.f) / 9.f)));
        } else if (!shown_) {
            const float thick = backAt(rest.x, std::max(0.f, -h)) - rest.y;
            const float close = thick >= 0.f ? thick : thick * (1.f - smooth(-thick / 3.f));
            closed = .9f * close * (1.f - smooth((std::fabs(h) - 4.f) / 9.f));
        }
        move *= fadeAt(-h);
        move.y *= backShare(rest);
        if (edge_ && h < 0.f) move += edgeOut(laid_, s.u) * (hangAt(s.u, -h) * behind(rest));
        move.y += closed;
        return rest + move;
    }

    float hold(V3 rest) const {
        if (!active_ || !finite(rest)) return -1.f;
        const float h = rest.z - start_;
        if (!shown_ && h >= 0.f) return 1.f;
        if (edge_ && behind(rest) > .5f) return h >= 0.f ? 1.f : 1.f - smooth(-h / release);
        if (!collar_ || h < 0.f) return -1.f;
        const V3 v = flat(rest - center_);
        const Band b = bandAt(std::min(turnOf(unitOr(v, {1, 0, 0})) * (float(around) / tau), float(around) - 1e-3f));
        return len(v) < b.ro + 1.f && rest.z > std::min(b.zi, b.zo) - 3.f ? 1.f : -1.f;
    }

    std::vector<float> holds(const std::vector<V3>& rest, const std::vector<std::uint32_t>& indices) const {
        std::vector<float> out;
        if (!active_) return out;
        out.reserve(rest.size());
        for (const V3& p : rest) out.push_back(hold(p));
        if (shown_ || !edge_) return out;
        for (std::size_t t = 0; t + 2 < indices.size(); t += 3) {
            const auto* v = indices.data() + t;
            if (v[0] >= rest.size() || v[1] >= rest.size() || v[2] >= rest.size()) continue;
            if (std::max({rest[v[0]].z, rest[v[1]].z, rest[v[2]].z}) <= start_) continue;
            for (int k = 0; k < 3; ++k) if (const V3& p = rest[v[k]]; p.z > start_ - 9.f && behind(p) > .5f) out[v[k]] = 1.f;
        }
        return out;
    }

    std::vector<Rivet> rivets() const {
        std::vector<Rivet> out;
        if (!active_) return out;
        const auto add = [&](const V3* line, int count, int step, bool ring) {
            const int first = int(out.size());
            for (int i = 0; i < count; ++i) {
                const auto at = [&](int k) { return std::uint32_t(first + (ring ? (k + count) % count : std::clamp(k, 0, count - 1))); };
                out.push_back({line[i * step], at(i - 1), at(i + 1)});
            }
        };
        if (collar_) {
            std::array<V3, around + 1> halfway{};
            for (int i = 0; i < around; ++i) {
                const auto f = sheet(laid_, {float(i), .5f, 0.f, 1.f});
                halfway[i] = f.at + f.out * lift_[i][across / 2];
            }
            for (const V3* ring : {laid_.in.data(), std::as_const(halfway).data(), laid_.out.data()}) add(ring, around / rimStep, rimStep, true);
        }
        if (edge_) add(laid_.edge.data(), (along - 1) / edgeStep + 1, edgeStep, false);
        return out;
    }

    RivetShare share(V3 rest) const {
        RivetShare r;
        if (!active_ || !finite(rest) || (!collar_ && !edge_)) return r;
        constexpr int ring = around / rimStep, last = (along - 1) / edgeStep;
        const Spot s = spotOf(rest);
        const float below = std::max(0.f, start_ - rest.z), k = !collar_ ? 0.f : edge_ ? climb(s.q) : 1.f;
        float depth = below;
        if (collar_) {
            const Band b = bandAt(s.a);
            const float hangs = std::max(0.f, b.zi + (b.zo - b.zi) * s.w - rest.z - 3.f);
            depth = hangs + (below - hangs) * (cape_ ? behind(rest) : 0.f);
        }
        const float whole = (1.f - smooth(depth / follow)) * backShare(rest);
        int n = 0;
        const auto put = [&](int of, float part) { if (part * whole > 0.f) { r.of[n] = std::uint32_t(of); r.part[n++] = part * whole; } };
        if (k > 0.f) {
            const float t = s.a / float(rimStep), f = t - std::floor(t);
            const int i = int(t) % ring, e = (i + 1) % ring, first = s.w < .5f ? 0 : ring;
            const float w = 2.f * s.w - (first ? 1.f : 0.f);
            put(first + i, k * (1.f - w) * (1.f - f));
            put(first + e, k * (1.f - w) * f);
            put(first + ring + i, k * w * (1.f - f));
            put(first + ring + e, k * w * f);
        }
        if (edge_ && k < 1.f) {
            const float t = std::clamp(s.u / float(edgeStep), 0.f, float(last));
            const int i = std::min(int(t), last - 1), first = collar_ ? 3 * ring : 0;
            put(first + i, (1.f - k) * (1.f - t + float(i)));
            put(first + i + 1, (1.f - k) * (t - float(i)));
        }
        return r;
    }

    void fasten(ShapeMeshInput& shape) const {
        shape.staple = holds(shape.pos, shape.indices);
        shape.rivets = rivets();
        shape.fastBack = edge_;
        shape.above.clear();
        if (active_ && !shown_) for (const V3& p : shape.pos) shape.above.push_back(finite(p) ? p.z - start_ : 0.f);
        shape.shares.clear();
        if (shape.rivets.empty()) return;
        shape.shares.reserve(shape.pos.size());
        for (const V3& p : shape.pos) shape.shares.push_back(share(p));
    }

    static std::vector<V3> staples(const std::vector<V3>& primaryRest, float collarStart, const ArmourFaces& armour) {
        constexpr float away = 60.f, deep = 14.f;
        std::vector<V3> out;
        PointWarp cape;
        if (armour.empty() || !std::isfinite(collarStart)) return out;
        cape.start_ = startOf(primaryRest, collarStart);
        if (!cape.measureEdge(primaryRest)) return out;
        const auto back = [&](V3 p) {
            ArmourFaces::Hit hit;
            return armour.first({p.x, -away, p.z}, {0, 1, 0}, away + p.y + deep, hit) ? hit.t - away : 1e6f;
        };
        for (const float share : {0.f, .25f, .5f, .75f, 1.f}) for (int i = 0; i < 9; ++i) {
            const float in = share < .4f ? 1.f : share > .6f ? -1.f : 0.f;
            const V3 p = cape.edgeAt(share + .025f * in * float(i));
            const float y = back(p);
            if (y > 1e5f || (in != 0.f && back({p.x + in, p.y, p.z}) < y - steepSide)) continue;
            out.push_back({p.x, y, p.z});
            break;
        }
        if (out.size() < 2) out.clear();
        return out;
    }

    std::vector<V3> line(int group) const {
        std::vector<V3> out;
        if (!active_ || (group < 2 ? !collar_ : !cape_)) return out;
        if (group == 2) out.assign(laid_.edge.begin(), laid_.edge.end());
        else { const auto& r = group ? laid_.out : laid_.in; out.assign(r.begin(), r.end()); }
        return out;
    }
};

}
