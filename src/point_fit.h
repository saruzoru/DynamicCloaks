// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"
#include "point_data.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace dc {
class PointWarp {
    static constexpr int spokes = 32, spans = 16;
    static constexpr float tau = 6.28318530718f, gap = .6f;
    static constexpr V3 up{0.f, 0.f, 1.f};
    static float det(V3 a, V3 b) { return a.x * b.y - a.y * b.x; }
    static float sat(float t) { return std::clamp(t, 0.f, 1.f); }
    static float smooth(float t) { t = sat(t); return t * t * (3.f - 2.f * t); }
    static V3 mix(V3 a, V3 b, float w) { return a + (b - a) * w; }
    static V3 flat(V3 a) { return {a.x, a.y, 0.f}; }
    static V3 direction(int i) {
        const float a = tau * float(i) / float(spokes);
        return {std::cos(a), std::sin(a), 0.f};
    }

    struct Path {
        std::array<V3, PointFit::kLimit> p{};
        int n = 0;
        bool load(const std::vector<V3>& src, bool closed) {
            if (src.size() < (closed ? 4u : 3u) || src.size() > p.size()) return false;
            n = int(src.size());
            std::copy(src.begin(), src.end(), p.begin());
            if (closed && n > 4 && len2(p[n - 1] - p[0]) < .01f) --n;
            float area = 0.f;
            for (int i = 0; i < n; ++i) {
                const V3 a = p[i], b = p[(i + 1) % n];
                if (closed && len2(flat(a - b)) < .01f) return false;
                area += det(a, b);
            }
            const float order = closed ? area : p[n - 1].x - p[0].x;
            if (std::fabs(order) < 1.f) return false;
            if (order < 0.f) std::reverse(p.begin(), p.begin() + n);

            if (!closed) for (int i = 1; i < n; ++i)
                if (p[i].x - p[i - 1].x < .01f) return false;
            return true;
        }

        V3 hit(V3 origin, V3 dir) const {
            for (int i = 0; i < n; ++i) {
                const V3 a = p[i], ab = p[(i + 1) % n] - a;
                const float div = det(dir, ab);
                if (div <= 1e-6f) continue;
                const float t = det(a - origin, dir) / div;
                if (t >= -1e-5f && t <= 1.00001f) return a + ab * sat(t);
            }
            return origin;
        }
    };
    Path inner_, outer_, edge_;
    V3 center_{}, target_{}, hoodShift_{};

    struct Band {
        float ri = 0, zi = 0, ro = 0, zo = 0;
        Band blend(const Band& b, float t) const {
            return {ri + t * (b.ri - ri), zi + t * (b.zi - zi),
                    ro + t * (b.ro - ro), zo + t * (b.zo - zo)};
        }
    };
    std::array<Band, spokes> band_{};
    std::array<float, spans + 1> back_{}, distance_{};
    std::array<float, PointFit::kLimit> marks_{};
    float start_ = 0, left_ = 0, right_ = 0, fade_ = 0;
    bool collar_ = false, cape_ = false;

    bool load(const PointFit& f, bool collar, bool cape) {
        if (!f.ready(collar, cape)) return false;
        if (cape && !edge_.load(f.groups[2], false)) return false;
        if (!collar) return cape;
        if (!inner_.load(f.groups[0], true) || !outer_.load(f.groups[1], true)) return false;

        float area = 0.f;
        for (int i = 0; i < inner_.n; ++i) {
            const V3 a = inner_.p[i], b = inner_.p[(i + 1) % inner_.n];
            target_ += flat(a + b) * det(a, b);
            area += det(a, b);
        }
        target_ = target_ / (3.f * area);
        for (int pass = 0; pass < 20; ++pass) {
            bool moved = false;
            for (const Path* loop : {&inner_, &outer_}) for (int i = 0; i < loop->n; ++i) {
                const V3 a = loop->p[i], e = loop->p[(i + 1) % loop->n] - a;
                const V3 normal = unitOr({-e.y, e.x, 0}, up);
                const float d = dot(target_ - a, normal);
                if (d < .02f) {
                    target_ += normal * (.03f - d);
                    moved = true;
                }
            }
            if (!moved) break;
            if (pass == 19) return false;
        }

        for (const Path* loop : {&inner_, &outer_}) {
            float turn = 0.f;
            for (int i = 0; i < loop->n; ++i) {
                const V3 a = flat(loop->p[i] - target_), b = flat(loop->p[(i + 1) % loop->n] - target_);
                const V3 d = unitOr(a, {});
                turn += std::atan2(det(a, b), dot(a, b));
                if (dot(outer_.hit(target_, d) - inner_.hit(target_, d), d) < .1f) return false;
            }
            if (std::fabs(turn - tau) > .01f) return false;
        }
        return true;
    }

    bool measureCollar(const std::vector<V3>& rest) {
        std::vector<V3> rim;
        for (V3 p : rest) if (finite(p) && p.z >= 13.f && p.z <= 32.f && len2(flat(p)) < 36.f * 36.f)
            rim.push_back(p);
        if (rim.size() < 8) return false;
        center_ = {0, 3, 0};
        for (int pass = 0; pass < 2; ++pass) {
            int covered = 0;
            V3 offset{};
            for (int i = 0; i < spokes; ++i) {
                const V3 d = direction(i);
                float nearR = 1e6f, farR = -1e6f, closest = -1.f;
                Band b{};
                for (V3 p : rim) {
                    const V3 v = flat(p - center_);
                    const float r = len(v);
                    if (r < 1.f) continue;
                    const float c = dot(v, d) / r;
                    closest = std::max(closest, c);
                    const float penalty = 85.f * (1.f - c);
                    if (r + penalty < nearR) { nearR = r + penalty; b.ri = r; b.zi = p.z; }
                    if (r - penalty > farR) { farR = r - penalty; b.ro = r; b.zo = p.z; }
                }
                if (closest > .9f) ++covered;
                offset += d * b.ri;
                b.ro = std::max(b.ro, b.ri + 1.f);
                band_[i] = b;
            }
            if (covered < spokes * 2 / 3) return false;
            if (!pass) center_ += offset * (1.6f / float(spokes));
        }
        for (int k = 0; k < 2; ++k) {
            const auto old = band_;
            for (int i = 0; i < spokes; ++i)
                band_[i] = old[i].blend(old[(i + spokes - 1) % spokes].blend(old[(i + 1) % spokes], .5f), .5f);
        }
        for (int i = 0; i < spokes; ++i) {
            const V3 d = direction(i);
            hoodShift_ += inner_.hit(target_, d) - (center_ + d * band_[i].ri + up * band_[i].zi);
        }
        hoodShift_ = hoodShift_ / float(spokes) + up * gap;
        return true;
    }

    bool measureEdge(const std::vector<V3>& rest) {
        float hem = start_;
        for (V3 p : rest) if (finite(p)) {
            hem = std::min(hem, p.z);
            if (p.y > 0.f || std::fabs(p.z - start_) > 9.f) continue;
            const float cost = .25f * std::fabs(p.z - start_);
            left_ = std::min(left_, p.x + cost);
            right_ = std::max(right_, p.x - cost);
        }
        if (right_ - left_ < 2.f || start_ - hem < 1.f) return false;

        const float dx = (right_ - left_) / float(spans);
        for (int i = 0; i <= spans; ++i) {
            const float x = left_ + float(i) * dx;
            float sum = 0.f, weight = 0.f;
            for (V3 p : rest) {
                if (!finite(p) || p.y > 0.f || std::fabs(p.z - start_) > 9.f) continue;
                const float a = (p.x - x) / 3.5f, b = (p.z - start_) / 4.f;
                const float k = 1.f / (1.f + a * a + b * b);
                sum += p.y * k * k * k;
                weight += k * k * k;
            }
            if (!(weight > 0.f)) return false;
            back_[i] = sum / weight;
            if (i) {
                const float dy = back_[i] - back_[i - 1];
                distance_[i] = distance_[i - 1] + std::sqrt(dx * dx + dy * dy);
            }
        }
        const auto p = edge_.p;
        float depth = 24.f;
        for (int i = 0; i < edge_.n; ++i) {
            if (i) marks_[i] = marks_[i - 1] + len(p[i] - p[i - 1]);
            const V3 t = p[std::min(i + 1, edge_.n - 1)] - p[std::max(i - 1, 0)];
            edge_.p[i] += unitOr({t.y, -std::fabs(t.x), 0.f}, {0, -1, 0}) * gap;
            depth = std::max(depth, 1.8f * std::fabs(p[i].z - start_));
        }
        fade_ = std::min(start_ - hem, depth);
        return true;
    }

    V3 edgeDelta(float x) const {
        const float u = sat((x - left_) / (right_ - left_)) * float(spans);
        const int i = std::min(int(u), spans - 1);
        const float w = u - float(i);
        const float s = (distance_[i] + (distance_[i + 1] - distance_[i]) * w) / distance_[spans];
        const float mark = s * marks_[edge_.n - 1];
        int j = 1;
        while (j + 1 < edge_.n && marks_[j] < mark) ++j;
        const V3 target = mix(edge_.p[j - 1], edge_.p[j], sat((mark - marks_[j - 1]) / (marks_[j] - marks_[j - 1])));
        return target - V3{left_ + u * (right_ - left_) / float(spans), back_[i] + (back_[i + 1] - back_[i]) * w, start_};
    }

    V3 collarDelta(V3 p, float& rise) const {
        const V3 v = flat(p - center_);
        const float r = len(v);
        const V3 d = unitOr(v, {1, 0, 0});
        float u = std::atan2(d.y, d.x) * (float(spokes) / tau);
        if (u < 0.f) u += float(spokes);
        const int i = int(u) % spokes;
        const Band b = band_[i].blend(band_[(i + 1) % spokes], u - std::floor(u));
        const V3 inner = inner_.hit(target_, d), outer = outer_.hit(target_, d);
        const float w = sat((r - b.ri) / (b.ro - b.ri));
        const float z = b.zi + (b.zo - b.zi) * w;
        const V3 source = center_ + d * (b.ri + (b.ro - b.ri) * w) + up * z;
        const V3 normal = unitOr(up * dot(outer - inner, d) + d * (inner.z - outer.z), up);
        V3 delta = mix(inner, outer, w) + normal * gap - source;

        const float extra = std::max(0.f, p.z - z - .75f);
        delta.z -= extra * (extra / (extra + 1.8f));
        rise = std::max(4.f, z - start_);

        return mix(hoodShift_, delta, sat(r / b.ri) * (1.f - smooth((p.z - 29.f) / 9.f)));
    }

public:
    static bool valid(const PointFit& fit, bool showCollar, bool showCape) {
        return PointWarp{}.load(fit, showCollar, showCape);
    }

    void build(const PointFit& fit, const std::vector<V3>& primaryRest, float collarStart, bool showCollar, bool showCape) {
        *this = PointWarp{};
        if (!fit.enabled || !std::isfinite(collarStart) || !load(fit, showCollar, showCape)) return;
        start_ = collarStart;
        collar_ = showCollar && measureCollar(primaryRest);
        cape_ = showCape && measureEdge(primaryRest);
    }

    V3 at(V3 rest) const {
        if ((!collar_ && !cape_) || !finite(rest)) return rest;
        const float h = rest.z - start_;
        if (cape_ && h <= -fade_) return rest;
        if (cape_ && h <= 0.f) {
            const float ease = 1.f - smooth(-h / fade_);
            V3 p = rest + edgeDelta(rest.x) * ease;

            const float lift = std::max(0.f, p.z - rest.z);
            p.y -= std::min(2.3f, lift * .22f) * smooth(-h / 4.f) * (1.f - smooth(-h / 12.f));
            return p;
        }
        if (!collar_) return rest + edgeDelta(rest.x) * (1.f - smooth(h / 10.f));
        float rise = 0.f;
        const V3 delta = collarDelta(rest, rise);
        if (!cape_) return rest + delta * smooth((h + 8.f) / 8.f);

        if (h >= rise) return rest + delta;
        const float w = h / rise;
        const V3 seam = edgeDelta(rest.x);
        V3 blend = mix(seam, delta, .7f * w + .3f * smooth(w));

        blend.z = seam.z + w * (delta.z - seam.z);
        return rest + blend;
    }
};

}
