// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "fitting.h"

#include <cstdio>
#include <limits>

namespace {
using F = dc::Fitting;
using dc::V3;
int failures = 0;
void check(bool ok, const char* test) {
    if (!ok) {
        if (failures < 12) std::fprintf(stderr, "FAIL %s\n", test);
        ++failures;
    }
}
bool near(const V3& a, const V3& b) {
    return dc::finite(a) && dc::len2(a-b) < 1e-8f;
}
}

int main() {
    static_assert(F::NeckBothY == 14 && F::CollarStart == 15);
    F f;
    check(!f.any() && !f.transforms() && f.collarStart() == 6.f, "defaults");
    f.v[F::CollarStart] = -100.f;
    f.clean();
    check(f.any() && !f.transforms() && f.collarStart() == -18.f, "threshold alone");
    check(near(f.at({8, 2, 10}), {8, 2, 10}) && f.lineShift() == 0.f, "threshold leaves shape alone");
    f.v[F::CollarStart] = std::numeric_limits<float>::quiet_NaN();
    f.clean();
    check(!f.any(), "invalid threshold resets");
    for (auto slot : {F::NeckMoveX, F::NeckMoveY, F::NeckMoveZ}) {
        f.v[slot] = 100.f;
        f.clean();
        check(f.transforms() && f.v[slot] == 8.f, "translation counts and is bounded");
        f = {};
    }

    f.v[F::CollarHeight] = 2.f;
    f.v[F::NeckBothX] = 2.f;
    const float t = 4.f / 11.f;
    check(near(f.at({6, 2, 10}), {7.296f, 2, 10.f + 2.f*t*t*(3.f-2.f*t)}), "original height and size fades");
    check(near(f.at({6, 2, 5}), {6.056f, 2, 5}), "original opening lower edge");
    check(near(f.at({6, 2, 30}), {7, 2, 30.f+14.f/27.f}), "original hood fade");
    f.v[F::CollarStart] = -6.f;
    check(near(f.at({6, 2, 5}), {8, 2, 7}), "lower line extends both controls");
    f.v[F::CollarStart] = 20.f;
    check(near(f.at({6, 2, 17}), {6, 2, 17}), "higher line excludes low rows");

    f = {};
    f.v[F::NeckMoveX] = 3.f;
    f.v[F::NeckMoveY] = -2.f;
    f.v[F::NeckMoveZ] = 4.f;
    for (float x : {-14.f, -6.f, 0.f, 6.f, 14.f})
        check(near(f.at({x, 2, 18}), {x+3.f, 0, 22}), "moves both sides and centre together");
    check(near(f.at({22, 2, 18}), {23.5f, 1, 20}), "radial transition");
    check(near(f.at({9, 2, 10}), {10.5f, 1, 12}), "lower transition");
    check(near(f.at({9, 2, 30}), {10.5f, 1, 32}), "upper transition");
    for (V3 p : {V3{30, 2, 18}, V3{2, 2, 34}, V3{6, 2, 6}, V3{2, -5, -80}})
        check(near(f.at(p), p), "shoulder, hood, threshold and hem unmoved");
    f.v[F::NeckBothX] = 2.f;
    check(near(f.at({6, 2, 18}), {11, 0, 22}) && near(f.at({-6, 2, 18}), {-5, 0, 22}), "size then translation");

    for (float start : {-18.f, 6.f, 14.f, 17.f, 20.f}) {
        for (float sign : {-1.f, 1.f}) {
            for (auto slot : {F::CollarHeight, F::NeckMoveZ}) {
                f = {};
                f.v[F::CollarStart] = start;
                f.v[slot] = sign * F::kValues[slot].max;
                float previous = -999.f;
                for (float z = -20.f; z <= 36.f; z += .125f) {
                    const auto q = f.at({6, 2, z});
                    check(dc::finite(q) && q.z > previous, "vertical rows remain ordered at slider limits");
                    if (z <= start || z >= 34.f) check(q.z == z, "vertical limits");
                    previous = q.z;
                }
            }
            f = {};
            f.v[F::CollarStart] = start;
            f.v[F::NeckMoveZ] = sign * 8.f;
            for (float lift : {-4.f, 4.f}) {
                f.v[F::CollarHeight] = lift;
                float last = -999.f;
                for (float z = -20.f; z <= 36.f; z += .125f) {
                    const auto q = f.at({6, 2, z});
                    check(dc::finite(q) && q.z > last, "collar height and vertical translation compose");
                    last = q.z;
                }
            }
            f.v[F::CollarHeight] = 0.f;
            f.v[F::NeckMoveX] = 8.f;
            for (float y : {0.f, 8.f}) {
                f.v[F::NeckMoveY] = y;
                const V3 direction{8.f, y, 8.f * sign};
                const V3 edge = {26.f, 2.f, sign > 0.f ? F::kCollarTop : start};
                float last = -9999.f;
                for (float t = -2.f; t <= .5f; t += 1.f/128.f) {
                    const auto q = f.at(edge + direction * t);
                    const float along = dc::dot(q, direction);
                    check(dc::finite(q) && along > last, "translation across the radial and vertical fades");
                    last = along;
                }
            }
            f = {};
            f.v[F::CollarStart] = start;
            f.v[F::NeckMoveX] = 8.f * sign;
            f.v[F::NeckMoveY] = 8.f * sign;
            float previous = -999.f;
            for (float x = -28.f; x <= 28.f; x += .125f) {
                const auto q = f.at({x, x+2.f, 26});
                check(dc::finite(q) && q.x > previous, "diagonal rows remain ordered at slider limits");
                previous = q.x;
            }
        }
    }
    if (!failures) std::puts("Fitting checks passed.");
    return failures ? 1 : 0;
}
