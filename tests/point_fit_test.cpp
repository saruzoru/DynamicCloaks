// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "../src/point_fit.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace {
using namespace dc;

bool near(V3 a, V3 b, float tolerance = .002f) {
    return len2(a - b) <= tolerance * tolerance;
}

#define REQUIRE(test) do { if (!(test)) { std::fprintf(stderr, "Failure at line %d: %s\n", __LINE__, #test); return 1; } } while (false)

int check() {
    std::vector<V3> cloth;
    for (int i = -18; i <= 18; i += 3) {
        cloth.push_back({float(i), -11, 6});
        cloth.push_back({float(i), -15, -80});
    }
    auto rest = cloth;
    for (int i = 0; i < 32; ++i) {
        const float angle = float(i) * (6.28318530718f / 32.f);
        const V3 d{std::cos(angle), std::sin(angle), 0};
        rest.push_back(V3{0, 3, 22} + d * 7.f);
        rest.push_back(V3{0, 3, 17} + d * 14.f);
    }
    PointFit fit;
    fit.enabled = true;
    fit.groups[0] = {{9,3,23}, {0,12,23}, {-9,3,23}, {0,-6,23}};
    fit.groups[1] = {{17,3,21}, {0,20,21}, {-17,3,21}, {0,-14,21}};
    fit.groups[2] = {{-14,-14,9}, {1,-14,9}, {16,-14,9}};
    REQUIRE(PointWarp::valid(fit, true, true));
    PointWarp warp;
    warp.build(fit, rest, 6, true, true);
    const V3 clearance = unitOr({2,0,8}, {}) * .6f;
    REQUIRE(near(warp.at({7,3,22}), fit.groups[0][0] + clearance));
    REQUIRE(near(warp.at({14,3,17}), fit.groups[1][0] + clearance));
    REQUIRE(near(warp.at({7,3,22.5f}) - warp.at({7,3,22}), {0,0,.5f}));
    REQUIRE(warp.at({14,3,27}).z < fit.groups[1][0].z + 3.2f);
    REQUIRE(warp.at({14,3,27}).z > warp.at({14,3,26}).z);
    REQUIRE(warp.at({0,-11,2}).y < warp.at({0,-11,6}).y);
    REQUIRE(near(warp.at({-18,-11,6}), {-14,-14.6f,9}));
    REQUIRE(near(warp.at({0,-11,6}), {1,-14.6f,9}));
    REQUIRE(near(warp.at({18,-11,6}), {16,-14.6f,9}));
    REQUIRE(near(warp.at({0,-11.4f,6}) - warp.at({0,-11,6}), {0,-.4f,0}));
    REQUIRE(near(warp.at({0,-11,6.0001f}), warp.at({0,-11,5.9999f})));
    REQUIRE(near(warp.at({0,-15,-80}), {0,-15,-80}));
    REQUIRE(near(warp.at({0,-11,-6}), {.5f,-12.8f,-4.5f}));

    auto reversed = fit;
    for (int k = 0; k < 3; ++k) {
        auto& g = reversed.groups[k];
        if (k != 2) std::rotate(g.begin(), g.begin() + k + 1, g.end());
        if (k != 1) std::reverse(g.begin(), g.end());
    }
    PointWarp other;
    other.build(reversed, rest, 6, true, true);
    for (V3 p : rest) REQUIRE(near(warp.at(p), other.at(p)));
    reversed.groups[0].push_back(reversed.groups[0].front());
    REQUIRE(PointWarp::valid(reversed, true, true));

    auto partial = fit;
    partial.groups[2].clear();
    REQUIRE(!PointWarp::valid(partial, true, true));
    REQUIRE(PointWarp::valid(partial, true, false));
    other.build(partial, rest, 6, true, false);
    REQUIRE(near(other.at({7,3,22}), fit.groups[0][0] + clearance));
    partial = fit;
    partial.groups[0].clear();
    partial.groups[1].clear();
    REQUIRE(PointWarp::valid(partial, false, true));
    REQUIRE(!PointWarp::valid(partial, false, false));
    other.build(partial, cloth, 6, false, true);
    REQUIRE(near(other.at({0,-11,6}), {1,-14.6f,9}));
    other.build(fit, cloth, 6, true, true);
    REQUIRE(near(other.at({0,-11,6}), {1,-14.6f,9}));
    partial.enabled = false;
    other.build(partial, cloth, 6, false, true);
    REQUIRE(near(other.at({0,-11,6}), {0,-11,6}));

    auto bad = fit;
    std::swap(bad.groups[0][1], bad.groups[0][2]);
    REQUIRE(!PointWarp::valid(bad, true, true));
    bad = fit;
    bad.groups[1][2].x = -4.f;
    REQUIRE(!PointWarp::valid(bad, true, true));
    bad = fit;
    bad.groups[2][1].x = 19.f;
    REQUIRE(!PointWarp::valid(bad, true, true));
    bad.groups[2][1].x = std::numeric_limits<float>::quiet_NaN();
    REQUIRE(!PointWarp::valid(bad, true, true));
    bad.groups[2][1].x = -170.f;
    REQUIRE(!PointWarp::valid(bad, true, true));
    other.build(bad, rest, 6, true, true);
    for (V3 p : rest) REQUIRE(near(other.at(p), p));
    return 0;
}
}

int main() { return check(); }
