// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "../src/fitting.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace {
using namespace dc;

constexpr float kTau = 6.28318530718f, kStart = 6.f;

struct Model {
    std::vector<V3> pos;
    std::vector<std::uint32_t> ids;
    std::uint32_t add(V3 p) { pos.push_back(p); return std::uint32_t(pos.size() - 1); }
    void quad(std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) { ids.insert(ids.end(), {a, b, c, b, d, c}); }
};

V3 collarAt(float a, float w) {
    const float r = 7.f + 7.f * w;
    return {r * std::cos(a), 3.f + r * std::sin(a), 22.f - 5.f * w};
}
Model makeCape(float open = 0.f) {
    Model m;
    constexpr int round = 48, wide = 6, columns = 25;
    const int count = open > 0.f ? round + 1 : round;
    const auto collar = [&](int i, int j) { return std::uint32_t((i % count) * wide + j); };
    for (int i = 0; i < count; ++i) for (int j = 0; j < wide; ++j)
        m.add(collarAt(.25f * kTau + .5f * open + float(i) * (kTau - open) / float(round), float(j) / float(wide - 1)));
    for (int i = 0; i < round; ++i) for (int j = 0; j + 1 < wide; ++j) m.quad(collar(i, j), collar(i + 1, j), collar(i, j + 1), collar(i + 1, j + 1));
    const float rows[] = {14, 10, 6, 2, -2, -6, -12, -20, -30, -40, -50, -60, -70, -80};
    const auto first = std::uint32_t(m.pos.size());
    for (const float z : rows) for (int k = 0; k < columns; ++k) m.add({-18.f + 1.5f * float(k), -11.f - std::max(0.f, 6.f - z) * .05f, z});
    for (std::uint32_t r = 0; r + 1 < std::size(rows); ++r) for (std::uint32_t k = 0; k + 1 < columns; ++k)
        m.quad(first + r * columns + k, first + r * columns + k + 1, first + (r + 1) * columns + k, first + (r + 1) * columns + k + 1);
    return m;
}

V3 torsoAt(float a, float z, float broad = 15.f) {
    const float neck = std::clamp((z - 14.f) / 8.f, 0.f, 1.f), s = neck * neck * (3.f - 2.f * neck);
    const float x = broad + (5.f - broad) * s, y = 8.f + (5.f - 8.f) * s;
    const float behind = std::max(0.f, -std::sin(a)), bulge = 2.5f * behind * behind * std::exp(-.03f * (z - 12.f) * (z - 12.f));
    return {(x + bulge * .3f) * std::cos(a), 1.f + (y + bulge) * std::sin(a), z};
}
ArmourFaces makeTorso(float broad = 15.f) {
    Model m;
    constexpr int round = 96;
    int rows = 0;
    for (float z = -40.f; z <= 26.f; z += 1.f, ++rows) for (int i = 0; i < round; ++i) m.add(torsoAt(float(i) * kTau / float(round), z, broad));
    const auto id = [&](int r, int i) { return std::uint32_t(r * round + i % round); };
    for (int r = 0; r + 1 < rows; ++r) for (int i = 0; i < round; ++i) m.quad(id(r, i), id(r, i + 1), id(r + 1, i), id(r + 1, i + 1));
    ArmourFaces f;
    f.add(m.pos, m.ids);
    f.finish();
    return f;
}
V3 onTorso(float turn, float z) { return torsoAt(turn * kTau, z); }

float toLine(V3 p, const std::vector<V3>& line) {
    float best = 1e9f;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const V3 d = line[i + 1] - line[i];
        const float t = std::clamp(dot(p - line[i], d) / std::max(1e-9f, len2(d)), 0.f, 1.f);
        best = std::min(best, len(p - line[i] - d * t));
    }
    return best;
}
float toCloth(V3 p, const std::vector<V3>& pos, const std::vector<std::uint32_t>& ids) {
    float best = 1e9f;
    for (std::size_t t = 0; t + 2 < ids.size(); t += 3) best = std::min(best, toLine(p, {pos[ids[t]], pos[ids[t + 1]], pos[ids[t + 2]], pos[ids[t]]}));
    return best;
}
bool same(V3 a, V3 b, float tolerance) { return len2(a - b) <= tolerance * tolerance; }

#define REQUIRE(test) do { if (!(test)) { std::fprintf(stderr, "Failure at line %d: %s\n", __LINE__, #test); return 1; } } while (false)

float inside(const ArmourFaces& torso, V3 p) {
    float deep = 1e9f;
    const V3 side = unitOr({p.x, p.y - 1.f, 0}, {0, -1, 0});
    for (const V3 out : {side, V3{0, 0, 1}, unitOr(side + V3{0, 0, 1}, side), unitOr(side + V3{0, 0, .4f}, side)}) {
        ArmourFaces::Hit hit;
        deep = std::min(deep, torso.first(p + out * 20.f, out * -1.f, 20.f, hit) ? 20.f - hit.t : 0.f);
    }
    return deep;
}

int check() {
    const auto cape = makeCape();
    const auto torso = makeTorso();
    REQUIRE(!torso.empty());
    PointFit fit;
    fit.enabled = true;
    for (const float t : {.02f, .2f, .37f, .55f, .73f, .88f}) fit.groups[0].push_back(onTorso(t, 21.f));
    for (const float t : {.0f, .13f, .25f, .39f, .52f, .68f, .75f, .81f}) fit.groups[1].push_back(onTorso(t, 15.f));
    for (const float t : {.60f, .67f, .75f, .83f, .90f}) fit.groups[2].push_back(onTorso(t, 9.f));

    REQUIRE(PointWarp::valid(fit, true, true));
    REQUIRE(!PointWarp::valid(fit, false, false));
    REQUIRE(!PointWarp::valid(PointFit{}, true, true));
    PointFit few;
    few.enabled = true;
    few.groups[2] = {onTorso(.75f, 9.f)};
    REQUIRE(PointWarp::valid(few, true, true) && PointWarp::valid(few, false, true) && !PointWarp::valid(few, true, false));
    for (const float x : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), -170.f}) {
        auto bad = fit;
        bad.groups[1][2].x = x;
        REQUIRE(!PointWarp::valid(bad, true, true));
        PointWarp none;
        none.build(bad, cape.pos, cape.ids, kStart, true, true, &torso);
        REQUIRE(!none.active());
        for (const V3& p : cape.pos) REQUIRE(same(none.at(p), p, 0.f));
        REQUIRE(none.hold(cape.pos[0]) < 0.f && none.rivets().empty() && none.line(0).empty());
    }
    auto many = fit;
    while (many.groups[0].size() <= PointFit::kLimit) many.groups[0].push_back(onTorso(.1f, 21.f));
    REQUIRE(!PointWarp::valid(many, true, true));

    for (const ArmourFaces* armour : {static_cast<const ArmourFaces*>(nullptr), &torso}) {
        PointWarp warp;
        warp.build(fit, cape.pos, cape.ids, kStart, true, true, armour);
        REQUIRE(warp.active() && warp.rims() && warp.edge());
        std::vector<V3> laid;
        for (const V3& p : cape.pos) laid.push_back(warp.at(p));
        for (const V3& p : laid) REQUIRE(finite(p));

        for (int g = 0; g < 3; ++g) for (const V3& p : fit.groups[g]) {
            REQUIRE(toLine(p, warp.line(g)) < .15f);
            REQUIRE(toCloth(p, laid, cape.ids) < 1.6f);
        }

        for (std::size_t i = 0; i < cape.pos.size(); ++i) if (cape.pos[i].z < -79.f) REQUIRE(same(laid[i], cape.pos[i], .4f));
        for (float x = -17.f; x <= 17.f; x += 1.f) REQUIRE(same(warp.at({x, -11, kStart + .001f}), warp.at({x, -11, kStart - .001f}), .02f));

        for (std::size_t t = 0; t + 2 < cape.ids.size(); t += 3) for (int k = 0; k < 3; ++k) {
            const auto a = cape.ids[t + k], b = cape.ids[t + (k + 1) % 3];
            REQUIRE(len(laid[a] - laid[b]) < 2.6f * len(cape.pos[a] - cape.pos[b]) + 1.5f);
        }
        if (armour) {
            for (std::size_t i = 0; i < laid.size(); ++i) if (cape.pos[i].z > kStart - 1.f) REQUIRE(inside(torso, laid[i]) < .35f);
            for (int g = 0; g < 3; ++g) for (const V3& p : warp.line(g)) REQUIRE(inside(torso, p) < .35f);
        }

        auto mixed = fit;
        for (int g = 0; g < 3; ++g) {
            auto& v = mixed.groups[g];
            std::rotate(v.begin(), v.begin() + g + 1, v.end());
            if (g != 1) std::reverse(v.begin(), v.end());
            std::swap(v[0], v[2]);
        }
        mixed.groups[0].push_back(mixed.groups[0].front());
        PointWarp other;
        other.build(mixed, cape.pos, cape.ids, kStart, true, true, armour);
        for (std::size_t i = 0; i < laid.size(); ++i) REQUIRE(same(other.at(cape.pos[i]), laid[i], .05f));

        auto before = laid;
        for (int step = 1; step <= 12; ++step) {
            auto moved = fit;
            moved.groups[2][2] = onTorso(.75f, 9.f - .25f * float(step));
            moved.groups[0][3] = onTorso(.55f + .004f * float(step), 21.f);
            other.build(moved, cape.pos, cape.ids, kStart, true, true, armour);
            for (std::size_t i = 0; i < laid.size(); ++i) {
                const V3 p = other.at(cape.pos[i]);
                REQUIRE(len(p - before[i]) < 1.3f);
                before[i] = p;
            }
        }

        PointFit growing;
        growing.enabled = true;
        for (std::size_t n = 0; n < 8; ++n) for (int g = 0; g < 3; ++g) {
            if (n >= fit.groups[g].size()) continue;
            growing.groups[g].push_back(fit.groups[g][n]);
            other.build(growing, cape.pos, cape.ids, kStart, true, true, armour);
            REQUIRE(other.active());
            for (const V3& p : cape.pos) { const V3 q = other.at(p); REQUIRE(finite(q) && len(q - p) < 30.f); }
            for (int k = 0; k < 3; ++k) for (const V3& p : growing.groups[k]) REQUIRE(toLine(p, other.line(k)) < .3f);
        }

        for (const auto* marks : {&fit, &few}) {
            other.build(*marks, cape.pos, cape.ids, kStart, false, true, armour);
            REQUIRE(other.active() && !other.rims() && other.edge() && other.line(0).empty() && other.line(1).empty());
            for (const V3& p : marks->groups[2]) REQUIRE(toLine(p, other.line(2)) < .15f);
            const auto holds = other.holds(cape.pos, cape.ids);
            REQUIRE(holds.size() == cape.pos.size());
            for (std::size_t i = 0; i < cape.pos.size(); ++i) {
                const V3 p = cape.pos[i];
                if (p.y > -8.f) continue;
                if (p.z >= kStart) REQUIRE(holds[i] == 1.f);
                if (p.z < -12.f) REQUIRE(holds[i] <= 0.f);
                if (std::fabs(p.z - kStart) < .1f && armour && std::fabs(p.x) < 12.f) {
                    ArmourFaces::Hit hit;
                    REQUIRE(armour->nearest(other.at(p), 1.5f, hit));
                }
            }
        }

        ShapeMeshInput shape;
        shape.pos = cape.pos;
        shape.indices = cape.ids;
        warp.fasten(shape);
        REQUIRE(!shape.rivets.empty() && shape.shares.size() == cape.pos.size() && shape.staple.size() == cape.pos.size());
        for (const auto& r : shape.rivets) REQUIRE(finite(r.at) && r.before < shape.rivets.size() && r.after < shape.rivets.size());
        for (std::size_t i = 0; i < shape.shares.size(); ++i) {
            float whole = 0.f;
            for (std::size_t k = 0; k < shape.shares[i].of.size(); ++k) {
                const float part = shape.shares[i].part[k];
                REQUIRE(part >= 0.f && (part == 0.f || shape.shares[i].of[k] < shape.rivets.size()));
                whole += part;
            }
            REQUIRE(whole <= 1.001f);
            if (cape.pos[i].z > 12.f) REQUIRE(whole > .99f && shape.staple[i] == 1.f);
            if (cape.pos[i].z < -40.f) REQUIRE(whole < .001f);
        }
    }

    PointFit off = fit;
    for (auto& g : off.groups) for (auto& p : g) p += unitOr(V3{p.x, p.y - 1.f, 0}, {0, -1, 0}) * 1.2f;
    PointWarp tight;
    tight.build(off, cape.pos, cape.ids, kStart, true, true, &torso);
    for (int g = 0; g < 3; ++g) for (const V3& p : tight.line(g)) {
        ArmourFaces::Hit hit;
        REQUIRE(torso.nearest(p, 1.f, hit));
    }

    const auto staples = PointWarp::staples(cape.pos, kStart, torso);
    REQUIRE(staples.size() == 5);
    for (std::size_t i = 0; i < staples.size(); ++i) {
        ArmourFaces::Hit hit;
        REQUIRE(PointFit::inBounds(staples[i]) && staples[i].y < 1.f && torso.nearest(staples[i], .05f, hit));
        if (i) REQUIRE(staples[i].x > staples[i - 1].x + 2.f);
    }
    REQUIRE(staples.front().x < -10.f && staples.back().x > 10.f);

    const auto wideTorso = makeTorso(24.f);
    PointFit whole;
    whole.enabled = true;
    whole.groups[2] = PointWarp::staples(cape.pos, kStart, wideTorso);
    REQUIRE(whole.groups[2].size() == 5);
    PointWarp full;
    full.build(whole, cape.pos, cape.ids, kStart, false, true, &wideTorso);
    REQUIRE(full.at({18, -11, kStart}).x - full.at({-18, -11, kStart}).x > 34.5f);
    REQUIRE(PointWarp::staples(cape.pos, kStart, ArmourFaces{}).empty());
    REQUIRE(PointWarp::staples({}, kStart, torso).empty());
    PointFit stapled;
    stapled.enabled = true;
    stapled.groups[2] = staples;
    for (const bool collar : {false, true}) {
        PointWarp back;
        back.build(stapled, cape.pos, cape.ids, kStart, collar, true, &torso);
        for (float x = -13.f; x <= 13.f; x += 1.f) {
            ArmourFaces::Hit hit;
            REQUIRE(torso.nearest(back.at({x, -11, kStart}), 1.2f, hit));
            REQUIRE(back.hold({x, -11, kStart}) == 1.f);
        }
    }
    return 0;
}

int checkOpen() {
    for (const float open : {0.f, .25f * kTau, kTau / 3.f}) {
        const auto cape = makeCape(open);
        PointFit fit;
        fit.enabled = true;
        for (int i = 0; i < 7; ++i) {
            const float a = .25f * kTau + .5f * open + (kTau - open) * (float(i) + .5f) / 7.f;
            fit.groups[0].push_back(collarAt(a, 0.f));
            if (std::sin(a) > -.3f) fit.groups[1].push_back(collarAt(a, 1.f));
        }
        for (const float x : {-17.f, -8.f, 0.f, 8.f, 17.f}) fit.groups[2].push_back({x, -11, kStart});
        PointWarp warp;
        for (int lines = 1; lines < 8; ++lines) {
            auto some = fit;
            for (int g = 0; g < 3; ++g) if (!(lines >> g & 1)) some.groups[g].clear();
            warp.build(some, cape.pos, cape.ids, kStart, true, true);
            REQUIRE(warp.active());
            std::size_t far = 0;
            for (const V3& p : cape.pos) {
                const float move = len(warp.at(p) - p);
                REQUIRE(move < 2.6f);
                far += move > 1.2f;
            }
            REQUIRE(far < cape.pos.size() / 20);
        }
    }
    return 0;
}

int checkFront() {
    Model m;
    constexpr int columns = 41;
    const float rows[] = {12, 9, 6, 3, 0, -4, -8, -14, -22, -32, -44, -58, -72};
    for (const float z : rows) for (int k = 0; k < columns; ++k) {
        const float a = kTau * (.75f + .84f * (float(k) / float(columns - 1) - .5f));
        m.add({17.f * std::cos(a), 1.f + 12.f * std::sin(a), z});
    }
    for (std::uint32_t r = 0; r + 1 < std::size(rows); ++r) for (std::uint32_t k = 0; k + 1 < columns; ++k)
        m.quad(r * columns + k, r * columns + k + 1, (r + 1) * columns + k, (r + 1) * columns + k + 1);
    const auto torso = makeTorso();
    for (const V3 lift : {V3{}, V3{0, 0, 4}, V3{3, 0, 0}}) {
        PointFit fit;
        fit.enabled = true;
        for (const float t : {.62f, .68f, .75f, .82f, .88f}) fit.groups[2].push_back(onTorso(t, kStart) + lift);
        PointWarp warp;
        warp.build(fit, m.pos, m.ids, kStart, false, true, &torso);
        REQUIRE(warp.active() && warp.edge());
        std::vector<V3> laid;
        for (const V3& p : m.pos) laid.push_back(warp.at(p));
        for (std::size_t i = 0; i < m.pos.size(); ++i) {
            REQUIRE(finite(laid[i]));
            if (m.pos[i].y > 9.f) REQUIRE(std::fabs(laid[i].y - m.pos[i].y) < .6f);
        }
        for (std::size_t t = 0; t + 2 < m.ids.size(); t += 3) for (int k = 0; k < 3; ++k) {
            const auto a = m.ids[t + k], b = m.ids[t + (k + 1) % 3];
            REQUIRE(len(laid[a] - laid[b]) < 2.2f * len(m.pos[a] - m.pos[b]) + 1.5f);
        }
    }
    return 0;
}

int checkLow() {
    auto cape = makeCape();
    Model low;
    constexpr int columns = 25;
    const float rows[] = {1, -2, -6, -12, -20, -30, -40, -50, -60, -70, -80};
    for (const float z : rows) for (int k = 0; k < columns; ++k) low.add({-18.f + 1.5f * float(k), -11.f, z});
    for (std::uint32_t r = 0; r + 1 < std::size(rows); ++r) for (std::uint32_t k = 0; k + 1 < columns; ++k)
        low.quad(r * columns + k, r * columns + k + 1, (r + 1) * columns + k, (r + 1) * columns + k + 1);
    const auto torso = makeTorso();
    PointFit fit;
    fit.enabled = true;
    for (const float t : {.60f, .67f, .75f, .83f, .90f}) fit.groups[2].push_back(onTorso(t, 4.f));
    for (const bool collar : {false, true}) {
        PointWarp warp;
        warp.build(fit, low.pos, low.ids, kStart, collar, true, &torso);
        REQUIRE(warp.active() && warp.edge() && !warp.rims());
        std::vector<V3> laid;
        for (const V3& p : low.pos) laid.push_back(warp.at(p));
        for (const V3& p : fit.groups[2]) REQUIRE(toCloth(p, laid, low.ids) < 1.2f);
        const auto holds = warp.holds(low.pos, low.ids);
        for (int k = 0; k < columns; ++k) REQUIRE(holds[k] == 1.f);
        REQUIRE(PointWarp::staples(low.pos, kStart, torso).size() == 5);

        PointFit rim;
        rim.enabled = true;
        rim.groups[0] = rim.groups[1] = {onTorso(.1f, 20.f), onTorso(.6f, 20.f), onTorso(.8f, 20.f)};
        warp.build(rim, low.pos, low.ids, kStart, collar, true, &torso);
        REQUIRE(!warp.active() && warp.line(0).empty() && warp.line(2).empty());
    }

    ShapeMeshInput shape;
    shape.pos = cape.pos;
    shape.indices = cape.ids;
    PointWarp warp;
    warp.build(fit, cape.pos, cape.ids, kStart, false, true, &torso);
    warp.fasten(shape);
    REQUIRE(shape.fastBack && shape.above.size() == shape.pos.size());
    for (std::size_t i = 0; i < shape.pos.size(); ++i) REQUIRE(shape.above[i] > 0.f == shape.pos[i].z > kStart);
    warp.build(fit, cape.pos, cape.ids, kStart, true, true, &torso);
    warp.fasten(shape);
    REQUIRE(shape.fastBack && shape.above.empty());
    return 0;
}

int checkNeck() {
    Fitting fit;
    fit.points.groups[0] = {{0, 12, 18}};
    REQUIRE(!fit.drawsNeck());
    fit.points.enabled = true;
    REQUIRE(fit.drawsNeck());
    fit.v[Fitting::ShowCollar] = 0.f;
    REQUIRE(!fit.drawsNeck());
    fit.v[Fitting::ShowCollar] = 1.f;
    fit.points.groups[0].clear();
    fit.points.groups[1] = {{0, 14, 16}};
    fit.points.groups[2] = {{0, -11, 16}};
    REQUIRE(!fit.drawsNeck());
    return 0;
}

int checkFaces() {
    ArmourFaces faces;
    const std::vector<V3> pos{{-9, -8, -9}, {9, -8, -9}, {0, -8, 12}, {-9, -11, -9}, {9, -11, -9}, {0, -11, 12}};
    faces.add(pos, {0, 1, 2, 3, 4, 5}, 0, {0, 0, 0, 1, 1, 1});
    faces.finish();
    const float a = .3f;
    M34 turn{};
    turn.m[0][0] = turn.m[1][1] = std::cos(a);
    turn.m[0][1] = -std::sin(a);
    turn.m[1][0] = std::sin(a);
    turn.m[0][3] = 50.f;
    for (const bool turned : {false, true}) for (const bool under : {false, true}) {
        const auto seen = faces.seen(turned ? turn : M34{}, under);
        const auto to = [&](V3 p) { return turned ? turn.vec(p) : p; };
        ArmourFaces::Hit hit;
        REQUIRE(seen.first(to({1, -30, 0}), to({0, 1, 0}), 60.f, hit));
        REQUIRE(same(hit.at, to({1, under ? -8.f : -11.f, 0}), .001f) && hit.face == (under ? 0u : 1u));
        REQUIRE(seen.nearest(to({1, -13, 0}), 9.f, hit));
        REQUIRE(same(hit.at, to({1, under ? -8.f : -11.f, 0}), .001f) && std::fabs(hit.t - (under ? 5.f : 2.f)) < .001f);
    }
    REQUIRE(ArmourFaces{}.seen(turn, true).empty());
    return 0;
}
}

int main() {
    int failed = 0;
    for (auto* part : {&check, &checkOpen, &checkFront, &checkLow, &checkNeck, &checkFaces}) failed |= part();
    if (!failed) std::puts("Point fit passed");
    return failed;
}
