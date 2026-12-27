// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"
#include "point_fit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>
#include <vector>

namespace dc {
struct FitValue {
    const char* key;
    float min, max, def;
};

struct Fitting {
    enum Slot { Up, Back, Side, ShoulderWidth, ShoulderHeight, Drop, Length, HemWidth, CollarHeight,
                NeckInnerX, NeckInnerY, NeckOuterX, NeckOuterY, NeckBothX, NeckBothY,
                CollarStart, NeckMoveX, NeckMoveY, NeckMoveZ,
                WholeHeight, WholeMoveY, CollarScaleZ, CollarWidth, CapeHeight,
                CapeMoveX, CapeMoveY, CapeMoveZ, CapeUpperWidth, CapeLowerWidth, CapeDivide,
                ShowCollar, ShowCape, CapeUpperCurve, CapeLowerCurve, Count };
    static constexpr float kCollarStart = 6.f;
    static constexpr float kCollarTop = 34.f;
    static constexpr float kDefaultHem = -86.f;

    static constexpr std::array<FitValue, Count> kValues{{
        {"up", -10.f, 10.f, 0.f}, {"back", -5.f, 12.f, 0.f}, {"side", -8.f, 8.f, 0.f}, {"shoulders", .6f, 1.5f, 1.f},
        {"raise", -8.f, 8.f, 0.f}, {"drop", -24.f, 8.f, 0.f}, {"length", .5f, 1.4f, 1.f}, {"hem", .4f, 1.8f, 1.f},
        {"collar", -4.f, 4.f, 0.f},
        {"neckinnerx", -6.f, 10.f, 0.f}, {"neckinnery", -6.f, 10.f, 0.f},
        {"neckouterx", -6.f, 10.f, 0.f}, {"neckoutery", -6.f, 10.f, 0.f},
        {"neckbothx", -6.f, 10.f, 0.f}, {"neckbothy", -6.f, 10.f, 0.f},
        {"collarstart", -18.f, 20.f, kCollarStart},
        {"neckmovex", -8.f, 8.f, 0.f}, {"neckmovey", -8.f, 8.f, 0.f}, {"neckmovez", -8.f, 8.f, 0.f},
        {"wholeheight", .65f, 1.4f, 1.f}, {"wholemovey", -12.f, 12.f, 0.f},
        {"collarscalez", .5f, 1.5f, 1.f}, {"collarwidth", .5f, 1.5f, 1.f},
        {"capeheight", .5f, 1.5f, 1.f},
        {"capemovex", -10.f, 10.f, 0.f}, {"capemovey", -10.f, 10.f, 0.f}, {"capemovez", -10.f, 10.f, 0.f},
        {"capeupperwidth", .5f, 1.8f, 1.f}, {"capelowerwidth", .5f, 1.8f, 1.f},
        {"capedivide", .1f, .9f, .5f}, {"showcollar", 0.f, 1.f, 1.f}, {"showcape", 0.f, 1.f, 1.f},
        {"capeuppercurve", -1.f, 1.f, 0.f}, {"capelowercurve", -1.f, 1.f, 0.f}}};
    std::array<float, Count> v = [] {
        std::array<float, Count> d{};
        for (int i = 0; i < Count; ++i) d[i] = kValues[i].def;
        return d;
    }();

    PointFit points;
    void resolvePoints() {
        if (points.enabled && !PointWarp::valid(points, showCollar(), showCape())) points.enabled = false;
    }
    bool operator==(const Fitting&) const = default;
    bool any() const { return *this != Fitting{}; }
    bool transforms() const {
        if (points.enabled) return true;
        for (int i = 0; i < Count; ++i)
            if (i != CollarStart && i != CapeDivide && i != ShowCollar && i != ShowCape &&
                v[i] != kValues[i].def) return true;
        return false;
    }
    float collarStart() const { return v[CollarStart]; }
    bool showCollar() const { return v[ShowCollar] >= .5f; }
    bool showCape() const { return v[ShowCape] >= .5f; }
    bool hidesPart() const { return !showCollar() || !showCape(); }

    bool drawsNeck() const { return points.enabled && showCollar() && !points.groups[0].empty(); }
    void clean() {
        for (int i = 0; i < Count; ++i) {
            const auto& k = kValues[i];
            v[i] = std::isfinite(v[i]) ? std::clamp(v[i], k.min, k.max) : k.def;
            if (std::fabs(v[i] - k.def) < 1e-3f) v[i] = k.def;
        }
        v[ShowCollar] = showCollar() ? 1.f : 0.f;
        v[ShowCape] = showCape() ? 1.f : 0.f;
    }

    static float hemZ(const std::vector<V3>& points) {
        float hem = kDefaultHem;
        bool found = false;
        for (const auto& p : points) if (std::isfinite(p.z) && (!found || p.z < hem)) {
            hem = p.z;
            found = true;
        }
        return hem;
    }

    static constexpr float kFree = 2.f;
    float freeZ() const { return 10.f - std::max(10.f - kFree, 1.1f * std::fabs(v[Back])) + v[Drop]; }

    float lineShift() const {
        if (!points.enabled) return freeZ() - kFree;
        const auto& edge = points.groups[2];
        if (!showCape() || edge.empty()) return 0.f;
        float z = 0.f;
        for (const V3& p : edge) z += p.z;
        return z / float(edge.size()) - collarStart();
    }

    static float ease(float a, float b, float x) {
        const float t = std::clamp((x - a) / (b - a), 0.f, 1.f);
        return t * t * (3.f - 2.f * t);
    }
    float lowerWeight(float depth) const {
        const float split = v[CapeDivide], band = std::min({.1f, .5f * split, .5f * (1.f - split)});
        return ease(split - band, split + band, depth);
    }
    float curveAmount(float z, float hem = kDefaultHem) const {
        const float down = collarStart() - z;
        if (down <= 0.f || (v[CapeUpperCurve] == 0.f && v[CapeLowerCurve] == 0.f)) return 0.f;
        const float span = std::max(.001f, collarStart() - hem);
        const float curve = v[CapeUpperCurve] + (v[CapeLowerCurve] - v[CapeUpperCurve]) * lowerWeight(down / span);
        return curve * ease(0.f, std::min(8.f, span * .1f), down);
    }

    V3 at(const V3& p, float hem = kDefaultHem) const {
        const float top = ease(-28.f, 6.f, p.z), low = 1.f - ease(-85.f, 2.f, p.z), free = freeZ();
        V3 o = p;
        const float shoulder = v[ShoulderHeight] * ease(4.f, 15.f, std::fabs(p.x));
        const auto baseZ = [&](float z) {
            z += shoulder * ease(-12.f, 8.f, z);
            return z < 6.f ? 6.f + (z - 6.f) * v[Length] : z;
        };
        o.z = baseZ(p.z);
        o.y -= v[Back] * ease(6.f, -3.f, p.y) * (1.f - ease(free, std::max(free + 6.f, 14.f), p.z));
        o.x *= (1.f + (v[ShoulderWidth] - 1.f) * top) * (1.f + (v[HemWidth] - 1.f) * low);
        const float start = collarStart();
        if (v[CollarHeight] != 0.f && p.z > start && p.z < 33.f) {
            const float y = p.y - 2.f;
            const float radius = std::sqrt(p.x * p.x + y * y);
            const float full = std::min(start + 11.f, 26.5f);
            const float zMask = ease(start, full, p.z) * ease(33.f, std::max(24.f, full), p.z);
            o.z += v[CollarHeight] * ease(14.f, 7.f, radius) * zMask;
        }
        const bool anyNeck = v[NeckInnerX] != 0.f || v[NeckInnerY] != 0.f ||
                             v[NeckOuterX] != 0.f || v[NeckOuterY] != 0.f ||
                             v[NeckBothX] != 0.f || v[NeckBothY] != 0.f;
        if (anyNeck && p.z > start && p.z < kCollarTop) {
            const float dx = p.x, dy = p.y - 2.f;
            const float r = std::sqrt(dx * dx + dy * dy);
            const float full = std::min(start + 8.f, 26.f);
            if (r > 0.25f) {
                const float zMask = ease(start - 2.f, full, p.z) * ease(start, start + 2.f, p.z) * ease(kCollarTop, 26.f, p.z);
                const float wInner = ease(16.f, 7.5f, r);
                const float wOuter = ease(8.5f, 17.5f, r);
                const float wBoth = ease(26.f, 18.f, r);
                const float drx = (v[NeckInnerX] * wInner + v[NeckOuterX] * wOuter + v[NeckBothX] * wBoth) * zMask;
                const float dry = (v[NeckInnerY] * wInner + v[NeckOuterY] * wOuter + v[NeckBothY] * wBoth) * zMask;
                const float minR = std::min(r, 2.0f);
                const float sx = std::max(minR, r + drx) / r;
                const float sy = std::max(minR, r + dry) / r;
                o.x += dx * (sx - 1.f);
                o.y += dy * (sy - 1.f);
            }
        }

        const bool collar = p.z > start;
        const float span = std::max(.001f, start - hem);
        const float blend = collar ? 8.f : std::min(8.f, span * .15f);
        const float moveX = v[collar ? NeckMoveX : CapeMoveX], moveY = v[collar ? NeckMoveY : CapeMoveY];
        const float travel = std::sqrt(moveX * moveX + moveY * moveY);
        const float weight = ease(0.f, std::max(blend, 1.6f * travel), std::fabs(p.z - start));
        if (collar) {
            o.x *= 1.f + (v[CollarWidth] - 1.f) * ease(0.f, blend, p.z - start);
        } else {
            const float lower = lowerWeight((start - p.z) / span);
            const float width = v[CapeUpperWidth] + (v[CapeLowerWidth] - v[CapeUpperWidth]) * lower;
            o.x *= 1.f + (width - 1.f) * ease(0.f, std::min(8.f, span * .05f), start - p.z);
            const float curve = curveAmount(p.z, hem);
            if (std::fabs(curve) > 1e-6f) {
                const float curvature = curve * .04f;
                const float x = std::fabs(o.x), arc = std::min(30.f, x);
                const float angle = curvature * arc;
                const float halfSin = std::sin(.5f * angle), sine = std::sin(angle);
                o.x = std::copysign(sine / curvature + (x - arc) * std::cos(angle), o.x);
                o.y += 2.f * halfSin * halfSin / curvature + (x - arc) * sine;
            }
        }
        o.x += moveX * weight;
        o.y += moveY * weight;

        const float pivot = baseZ(start);

        if (collar) o.z += (v[CollarScaleZ] - 1.f) * std::min(o.z - pivot, baseZ(kCollarTop) - pivot);
        else o.z += (v[CapeHeight] - 1.f) * (o.z - pivot);
        const float away = collar ? v[NeckMoveZ] : -v[CapeMoveZ];
        float offset = 0.f;
        if (away != 0.f) {
            const float distance = std::fabs(o.z - pivot) * v[WholeHeight];
            offset = away * ease(0.f, blend, distance);
            if (away < 0.f) {
                const auto integral = [blend](float d) {
                    if (d <= 0.f) return 0.f;
                    if (d >= blend) return d - .5f * blend;
                    const float t = d / blend;
                    return blend * t * t * t * (1.f - .5f * t);
                };
                if (distance >= blend - 1.1f * away) offset = away;
                else offset = (integral(distance + 1.1f * away) - integral(distance)) / 1.1f;
            }
        }
        o.z += (v[WholeHeight] - 1.f) * (o.z - kCollarStart);
        o.z += collar ? offset : -offset;
        o.x += v[Side];
        o.y += v[WholeMoveY];
        o.z += v[Up];
        return o;
    }
};

struct TuckPoint {
    float seat = 0.f, backLimit = 0.f;
    static TuckPoint from(const Fitting& fit, V3 original, V3 fitted) {
        TuckPoint pt;
        const float below=fit.collarStart()-original.z;
        if (below>=34.f || original.y>=0.f || !finite(fitted)) return pt;

        pt.seat=Fitting::ease(34.f,9.f,below)*Fitting::ease(0.f,-6.f,original.y);
        const float span=Fitting::ease(-1.f,22.f,below);
        pt.backLimit=-8.f-14.f*span + (fitted.y-original.y);
        return pt;
    }

    void apply(V3& livePos) const {
        if (seat>0.f && livePos.y<backLimit) livePos.y=std::lerp(livePos.y,backLimit,seat);
    }
};

}
