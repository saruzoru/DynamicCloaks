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
    check(f.showCollar() && f.showCape() && !f.hidesPart(), "visibility defaults");
    f.v[F::ShowCollar] = .49f;
    f.v[F::ShowCape] = .5f;
    f.v[F::CapeDivide] = .8f;
    f.clean();
    check(f.any() && !f.transforms() && !f.showCollar() && f.showCape() && f.hidesPart(),
          "visibility and divide alone leave automatic fitting active");
    check(f.v[F::ShowCollar] == 0.f && f.v[F::ShowCape] == 1.f, "binary switches");
    f.v[F::ShowCape] = 0.f;
    check(f.hidesPart() && !f.showCollar() && !f.showCape(), "both hidden");
    f = {};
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
    check(near(f.at({6, 2, 5}), {6, 2, 5}), "opening stops at shared border");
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
    check(near(f.at({22, 2, 18}), {25, 0, 22}), "moves outer shoulders too");
    check(near(f.at({9, 2, 10}), {10.5f, 1, 12}), "lower transition");
    check(near(f.at({9, 2, 30}), {12, 0, 34}), "whole upper section");
    for (V3 p : {V3{6, 2, 6}, V3{2, -5, -80}})
        check(near(f.at(p), p), "threshold and hem unmoved");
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
                    if (z <= start || (slot == F::CollarHeight && z >= 34.f)) check(q.z == z, "vertical limits");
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
    f = {};
    f.v[F::WholeHeight] = 1.25f;
    f.v[F::Side] = -3.f;
    f.v[F::WholeMoveY] = 4.f;
    f.v[F::Up] = 5.f;
    f.v[F::CollarStart] = 11.f;
    check(near(f.at({10, 1, 18}), {7, 5, 26}) && near(f.at({10, 1, -34}), {7, 5, -39}),
          "whole scale and position independent of border");
    f = {};
    f.v[F::CollarScaleZ] = 1.5f;
    f.v[F::CollarWidth] = 1.25f;
    check(near(f.at({20, 2, 16}), {25, 2, 21}) && near(f.at({10, 2, -14}), {10, 2, -14}), "collar size isolated");
    check(near(f.at({0, 2, 40}), {0, 2, 54}), "raised hood carried without stretching");
    f = {};
    f.v[F::CapeHeight] = 1.25f;
    f.v[F::CapeMoveX] = -4.f;
    f.v[F::CapeMoveY] = 3.f;
    f.v[F::CapeMoveZ] = 5.f;
    check(near(f.at({8, 0, -34}), {4, 3, -39}) && near(f.at({8, 0, 17}), {8, 0, 17}), "cape size and movement isolated");
    f = {};
    f.v[F::CapeUpperWidth] = 1.5f;
    f.v[F::CapeLowerWidth] = .5f;
    for (float hem : {-6.f, -86.f, -150.f}) {
        const float span = f.collarStart() - hem;
        check(F::hemZ({{0,0,15}, {1,0,hem}, {0,0,0}}) == hem, "real hem measured");
        const auto xAt = [&](float depth) { return f.at({10, 2, f.collarStart() - span * depth}, hem).x; };
        for (float split : {.1f, .5f, .9f}) {
            f.v[F::CapeDivide] = split;
            check(std::fabs(xAt(.05f) - 15.f) < 1e-4f && std::fabs(xAt(split) - 10.f) < 1e-4f &&
                  std::fabs(xAt(.95f) - 5.f) < 1e-4f, "width split follows actual cape length");
        }
    }
    check(F::hemZ({}) == F::kDefaultHem && F::hemZ({{0,0,3},{0,0,1}}) == 1.f, "empty and short cape heights");
    for (float start : {-18.f, 6.f, 20.f}) for (float whole : {.65f, 1.4f})
        for (float size : {.5f, 1.5f}) for (float sign : {-1.f, 1.f}) {
            f.v[F::CollarStart] = start;
            f.v[F::WholeHeight] = whole;
            f.v[F::CollarScaleZ] = f.v[F::CapeHeight] = size;
            f.v[F::NeckMoveZ] = -8.f * sign;
            f.v[F::CapeMoveZ] = 10.f * sign;
            f.v[F::NeckMoveX] = 8.f;
            f.v[F::CapeMoveX] = -10.f;
            f.v[F::CollarWidth] = .5f;
            float last = -999.f;
            for (float z = -125.f; z <= 50.f; z += .25f) {
                const auto q = f.at({20, 2, z});
                check(dc::finite(q) && q.z > last && f.at({21, 2, z}).x > q.x, "panel rows stay ordered at combined limits");
                last = q.z;
            }
            const auto seam = f.at({20, 2, start});
            check(near(f.at({20, 2, start + .00001f}), seam) && near(f.at({20, 2, start - .00001f}), seam), "continuous border");
        }
    f = {};
    f.v[F::CapeUpperCurve] = 1.f;
    f.v[F::CapeLowerCurve] = -1.f;
    check(f.transforms() && f.curveAmount(7.f, -94.f) == 0.f && f.curveAmount(6.f, -94.f) == 0.f,
          "curve restricted to hanging cape");
    check(std::fabs(f.curveAmount(-14.f,-94.f) - 1.f) < 1e-5f && std::fabs(f.curveAmount(-44.f,-94.f)) < 1e-5f &&
          std::fabs(f.curveAmount(-74.f,-94.f) + 1.f) < 1e-5f, "signed curves use the same width divide");
    check(near(f.at({0,-19,-14}), {0,-19,-14}) && near(f.at({22,-19,6}), {22,-19,6}), "centre and border held");
    for (float z : {-14.f, -74.f}) {
        float previous = -999.f;
        for (int x = -96; x <= 96; ++x) {
            const auto q = f.at({float(x), -19, z}, -94.f);
            check(dc::finite(q) && q.x > previous && q.z == z, "curve keeps X order on wide meshes");
            previous = q.x;
        }
        const auto l = f.at({-25,-19,z}, -94.f), r = f.at({25,-19,z}, -94.f);
        check(l.x == -r.x && l.y == r.y && (z > -44.f ? r.y > -19.f : r.y < -19.f), "curve symmetry and direction");
    }
    f.v[F::CapeDivide] = .25f;
    check(f.curveAmount(-44.f,-94.f) == -1.f, "curve divide follows user setting");
    {
        f = {};
        f.v[F::CollarStart] = 16.6f;
        f.v[F::ShowCollar] = 0.f;
        f.v[F::WholeMoveY] = 2.f;
        const V3 v{8,-34,16};
        V3 at=v;
        dc::TuckPoint::from(f,v,v).apply(at);
        check(at.y > -10.f && at.x==v.x && at.z==v.z, "tucked hidden edge stays in contact");
        at={8,-34,-28};
        dc::TuckPoint::from(f,at,at).apply(at);
        check(at.y==-34.f, "tuck leaves the free hem alone");
    }
    if (!failures) std::puts("Fitting checks passed.");
    return failures ? 1 : 0;
}
