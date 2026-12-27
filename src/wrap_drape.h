// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "fitting.h"

namespace dc {
struct DrapePoint {
    V3 rest{}, draped{};
    float cosine = 1.f, sine = 0.f, hold = 0.f;
    bool enabled = false;
    float seat = 0.f, backLimit = 0.f;
    static DrapePoint tucked(const Fitting& fit, V3 original, V3 fitted) {
        DrapePoint pt;
        const float below=fit.collarStart()-original.z;
        if (below>=34.f || original.y>=0.f || !finite(fitted)) return pt;

        pt.seat=Fitting::ease(34.f,9.f,below)*Fitting::ease(0.f,-6.f,original.y);
        const float span=Fitting::ease(-1.f,22.f,below);
        pt.backLimit=-8.f-14.f*span + (fitted.y-original.y);
        return pt;
    }

    void rotate(V3& direction) const {
        if (!enabled) return;
        const float x = direction.x;
        direction.x = cosine * x - sine * direction.y;
        direction.y = sine * x + cosine * direction.y;
    }

    void apply(V3& livePos) const {
        if (seat>0.f && livePos.y<backLimit) livePos.y=std::lerp(livePos.y,backLimit,seat);
        if (!enabled) return;
        V3 delta = livePos - rest;
        rotate(delta);
        const float gain = 1.f - .96f * hold;
        const float travel = gain / std::sqrt(1.f + hold * gain * gain * (delta.x * delta.x + delta.y * delta.y) / 25.f);
        livePos.x = draped.x + delta.x * travel;
        livePos.y = draped.y + delta.y * travel;
        livePos.z += draped.z - rest.z;
    }
};

struct DrapeProfile {
    struct Row {
        float width = 0.f, back = 0.f, samples = 0.f;
    };
    static constexpr int kLast = 24;
    std::array<Row, kLast + 1> rows{};
    float hem = Fitting::kDefaultHem, start = Fitting::kCollarStart;
    bool ready = false;

    float station(float z) const {
        return float(kLast) * std::clamp((start - z) / (start - hem), 0.f, 1.f);
    }
    bool build(const Fitting& fit, const std::vector<V3>& original) {
        ready = false;
        if (!fit.wrapAround() || original.empty()) return false;
        start = fit.collarStart();
        hem = Fitting::hemZ(original);
        if (!(start - hem > 1.f)) return false;
        rows = {};
        float widest = 0.f;
        for (const auto& p : original) {
            if (!finite(p) || p.z > start) continue;
            auto& row = rows[int(station(p.z) + .5f)];
            row.width = std::max(row.width, std::fabs(p.x));
            widest = std::max(widest, row.width);
            const float q = p.x * p.x / 64.f;
            const float w = 1.f / (1.f + q * q);
            row.back += p.y * w;
            row.samples += w;
        }
        if (widest < 3.f) return false;
        int prev = -1;
        for (int i = 0; i <= kLast; ++i) {
            auto& r = rows[i];
            if (r.samples == 0.f) continue;
            r.back = std::clamp(r.back / r.samples, -55.f, -8.f);
            r.width = std::max(r.width, .5f * widest);
            if (prev < 0) std::fill(rows.begin(), rows.begin() + i, r);
            else for (int j = prev + 1; j < i; ++j) {
                const float t = float(j - prev) / float(i - prev);
                rows[j].width = std::lerp(rows[prev].width, r.width, t);
                rows[j].back = std::lerp(rows[prev].back, r.back, t);
            }
            prev = i;
        }
        if (prev < 0) return false;
        std::fill(rows.begin() + prev + 1, rows.end(), rows[prev]);

        const auto raw = rows;
        const int reach = std::clamp(int(std::ceil(9.f * kLast / (start-hem))), 2, 6);
        for (int i = 0; i <= kLast; ++i) {
            float sum = 0.f, weight = 0.f;
            for (int j = std::max(0, i-reach); j <= std::min(kLast, i+reach); ++j) {
                const int d = std::abs(j-i);
                rows[i].width = std::max(rows[i].width, raw[j].width - .1f * d);
                const float w = float(reach+1-d) * std::min(4.f, raw[j].samples);
                sum += raw[j].back * w;
                weight += w;
            }
            if (weight > 0.f) rows[i].back = sum/weight;
        }
        ready = true;
        return true;
    }

    DrapePoint point(const Fitting& fit, const V3& original, const V3& fitted) const {
        DrapePoint out;
        if (!ready || !fit.wrapAround() || !finite(original) || !finite(fitted) || original.z >= start) return out;
        const float h = station(original.z);
        const int i = std::min(kLast - 1, int(h));
        const float width = std::lerp(rows[i].width, rows[i+1].width, h-i);
        const float back = std::lerp(rows[i].back, rows[i+1].back, h-i);
        const float reachFront = std::clamp(start - 5.f, 5.f, 10.f);
        const float blend = Fitting::ease(0.f, std::min(reachFront, .35f * (start - hem)), start - original.z);
        const float u = std::min(1.f, std::fabs(original.x) / width);
        if (u == 0.f || blend == 0.f) return out;
        const float side = std::copysign(1.f, original.x);
        const float mx = fit.v[Fitting::CapeMoveX], my = fit.v[Fitting::CapeMoveY];
        const float reach = std::max(std::min(8.f, .15f * (start-hem)), 1.6f * std::sqrt(mx*mx + my*my));
        const float centre = fit.v[Fitting::Side] + mx * Fitting::ease(0.f, reach, start-original.z);
        const float scale = std::clamp((fitted.x - centre) / original.x, .5f, 1.8f);

        const float arm = Fitting::ease(10.f, -10.f, original.z);
        const float hand = Fitting::ease(-6.f, -36.f, original.z);
        const float flare = Fitting::ease(.58f, 1.f, h/kLast);
        const float radius = (26.f + 12.f * arm + 3.f * hand + 3.f * flare) *
                             (1.f + (scale - 1.f) * (1.f - .55f * arm));
        const float curve = fit.curveAmount(original.z, hem);

        const float round = .32f;
        const float gap = 8.f + 2.5f * arm - 4.f * curve;
        const float arc = 3.14159265f - std::asin(std::min(.85f, gap / (radius * (1.f + round))));
        const float front = 21.f + 3.f * arm + 3.f * curve;
        const float endSin = std::sin(arc);
        const float depth = (front - back) / (1.f - std::cos(arc) * (1.f + round * endSin * endSin));
        const float speed = std::clamp(width * 1.4f / (radius * arc), .38f, .65f);
        const float angle = side * arc * u * (speed + (1.f-speed)*u);
        const float sx = std::sin(angle), cy = std::cos(angle);
        const V3 tangent = unitOr({radius * cy * (1.f + round - 3.f*round*sx*sx),
                                  depth * sx * (1.f + round - 3.f*round*cy*cy), 0.f}, {1.f,0.f,0.f});
        const float wing = Fitting::ease(.16f, .76f, u);
        const float dy = original.y - back;
        const float relief = std::lerp(dy, std::clamp(dy, -1.4f, 1.4f), wing);
        const float x = centre + radius * sx * (1.f + round * cy * cy) - relief * tangent.y;
        const float y = back + depth * (1.f - cy * (1.f + round * sx * sx)) + relief * tangent.x + (fitted.y - original.y);

        const float clearance = side * 1.65f * radius * blend * (1.f - blend) * wing;

        const float slope = Fitting::ease(.51f, .99f, u) * Fitting::ease(-31.f, 2.f, original.z);
        float lift = 0.f;
        if (slope > 0.f) {
            const float join = fit.at({original.x, original.y, start}, hem).z;
            lift = slope * std::clamp(.84f * (join - fitted.z), 0.f, 13.5f);
        }
        out.rest = fitted;
        out.draped = {std::lerp(fitted.x, x, blend) + clearance, std::lerp(fitted.y, y, blend), fitted.z + lift};
        if (blend < 1.f) {
            const float turn = std::atan2(tangent.y, tangent.x) * blend;
            out.cosine = std::cos(turn);
            out.sine = std::sin(turn);
        } else {
            out.cosine = tangent.x;
            out.sine = tangent.y;
        }
        out.hold = wing * blend;
        out.enabled = true;
        return out;
    }
};

}
