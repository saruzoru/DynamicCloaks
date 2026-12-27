// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>

namespace dc {
struct FitValue {
    const char* key;
    float min, max, def;
};

struct Fitting {
    enum Slot { Up, Back, Side, ShoulderWidth, ShoulderHeight, Drop, Length, HemWidth, CollarHeight,
                NeckInnerX, NeckInnerY, NeckOuterX, NeckOuterY, NeckBothX, NeckBothY,
                CollarStart, NeckMoveX, NeckMoveY, NeckMoveZ, Count };
    static constexpr float kCollarStart = 6.f;
    static constexpr float kCollarTop = 34.f;

    static constexpr std::array<FitValue, Count> kValues{{
        {"up", -10.f, 10.f, 0.f}, {"back", -5.f, 12.f, 0.f}, {"side", -8.f, 8.f, 0.f}, {"shoulders", .6f, 1.5f, 1.f},
        {"raise", -8.f, 8.f, 0.f}, {"drop", -24.f, 8.f, 0.f}, {"length", .5f, 1.4f, 1.f}, {"hem", .4f, 1.8f, 1.f},
        {"collar", -4.f, 4.f, 0.f},
        {"neckinnerx", -6.f, 10.f, 0.f}, {"neckinnery", -6.f, 10.f, 0.f},
        {"neckouterx", -6.f, 10.f, 0.f}, {"neckoutery", -6.f, 10.f, 0.f},
        {"neckbothx", -6.f, 10.f, 0.f}, {"neckbothy", -6.f, 10.f, 0.f},
        {"collarstart", -18.f, 20.f, kCollarStart},
        {"neckmovex", -8.f, 8.f, 0.f}, {"neckmovey", -8.f, 8.f, 0.f}, {"neckmovez", -8.f, 8.f, 0.f}}};
    std::array<float, Count> v = [] {
        std::array<float, Count> d{};
        for (int i = 0; i < Count; ++i) d[i] = kValues[i].def;
        return d;
    }();

    bool operator==(const Fitting&) const = default;
    bool any() const { return *this != Fitting{}; }
    bool transforms() const {
        for (int i = 0; i < Count; ++i)
            if (i != CollarStart && v[i] != kValues[i].def) return true;
        return false;
    }
    float collarStart() const { return v[CollarStart]; }
    void clean() {
        for (int i = 0; i < Count; ++i) {
            const auto& k = kValues[i];
            v[i] = std::isfinite(v[i]) ? std::clamp(v[i], k.min, k.max) : k.def;
            if (std::fabs(v[i] - k.def) < 1e-3f) v[i] = k.def;
        }
    }

    static constexpr float kFree = 2.f;
    float freeZ() const { return 10.f - std::max(10.f - kFree, 1.1f * std::fabs(v[Back])) + v[Drop]; }

    float lineShift() const { return freeZ() - kFree; }

    V3 at(const V3& p) const {
        const auto ease = [](float a, float b, float x) {
            const float t = std::clamp((x - a) / (b - a), 0.f, 1.f);
            return t * t * (3.f - 2.f * t);
        };
        const float top = ease(-28.f, 6.f, p.z), low = 1.f - ease(-85.f, 2.f, p.z), free = freeZ();
        V3 o = p;
        o.z += v[ShoulderHeight] * ease(4.f, 15.f, std::fabs(p.x)) * ease(-12.f, 8.f, p.z);
        o.y -= v[Back] * ease(6.f, -3.f, p.y) * (1.f - ease(free, std::max(free + 6.f, 14.f), p.z));
        o.x *= (1.f + (v[ShoulderWidth] - 1.f) * top) * (1.f + (v[HemWidth] - 1.f) * low);
        if (o.z < 6.f) o.z = 6.f + (o.z - 6.f) * v[Length];
        const float start = collarStart();
        float collarLift = 0.f;
        if (v[CollarHeight] != 0.f && p.z > start && p.z < 33.f) {
            const float y = p.y - 2.f;
            const float radius = std::sqrt(p.x * p.x + y * y);
            const float full = std::min(start + 11.f, 26.5f);
            const float zMask = ease(start, full, p.z) * ease(33.f, std::max(24.f, full), p.z);
            collarLift = v[CollarHeight] * ease(14.f, 7.f, radius) * zMask;
            o.z += collarLift;
        }
        const bool anyNeck = v[NeckInnerX] != 0.f || v[NeckInnerY] != 0.f ||
                             v[NeckOuterX] != 0.f || v[NeckOuterY] != 0.f ||
                             v[NeckBothX] != 0.f || v[NeckBothY] != 0.f;
        const bool moveNeck = v[NeckMoveX] != 0.f || v[NeckMoveY] != 0.f || v[NeckMoveZ] != 0.f;

        const float sizeStart = start - 2.f;
        if ((anyNeck || moveNeck) && p.z > sizeStart && p.z < kCollarTop) {
            const float dx = p.x, dy = p.y - 2.f;
            const float r = std::sqrt(dx * dx + dy * dy);
            const float full = std::min(start + 8.f, 26.f);
            if (anyNeck && r > 0.25f) {
                const float zMask = ease(sizeStart, full, p.z) * ease(kCollarTop, 26.f, p.z);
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
            if (moveNeck) {
                const V3 move{v[NeckMoveX], v[NeckMoveY], v[NeckMoveZ]};

                const float z = p.z + collarLift;
                const float xy = std::sqrt(move.x * move.x + move.y * move.y);
                const float radial = ease(26.f, std::min(18.f, 26.f - 1.6f * xy), r);
                const float bottom = ease(start, std::max(full, start - 1.6f * move.z), z);
                const float topFade = ease(kCollarTop, std::min(26.f, kCollarTop - 1.6f * move.z), z);
                o += move * std::min({radial, bottom, topFade});
            }
        }
        o.x += v[Side];
        o.z += v[Up];
        return o;
    }
};

}
