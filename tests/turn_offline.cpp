// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "sheet_sim.h"
#include "face_contact.h"
#include "fur_shell.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <vector>

namespace {
using namespace dc;

M34 yaw(float a) {
    M34 m;
    m.m[0][0] = m.m[1][1] = std::cos(a);
    m.m[1][0] = std::sin(a);
    m.m[0][1] = -m.m[1][0];
    return m;
}

bool guide(RigSim& rig) {
    std::vector<V3> rest;
    std::vector<int> parents;
    for (int row = 0; row < 9; ++row) {
        for (int col = 0; col < 5; ++col) {
            parents.push_back(row ? int(rest.size()) - 5 : -1);
            rest.push_back({float(6 * (col - 2)), -12.f - row, 10.f - 7.f * row});
        }
    }
    rig.setDense(true);
    return rig.init(rest, parents);
}

bool timing(bool lateRoot) {
    constexpr float steps[] = {.045f, .021f, .035f, .050f, .017f, .043f, .025f};
    RigSim sim;
    if (!guide(sim)) return false;
    SimParams p;
    p.gustStrength = p.moveWind = 0;
    FrameInput in;
    in.hasRoot = true;
    StepStats stats;
    float heading = 0, travel = 0, previous = steps[0], worst = 0, swing = 0;
    for (int f = 0; f < 160; ++f) {
        const float dt = steps[f % 7];
        travel += 180.f * (lateRoot ? previous : dt);
        heading += 6.f * (lateRoot ? dt : previous);
        in.rootWorld = yaw(heading);
        in.rootWorld.m[1][3] = travel;
        in.spine2World = in.rootWorld;
        in.simTime += dt;
        sim.step(dt, in, p, stats);
        previous = dt;
        if (f < 40) continue;
        if (!std::isfinite(stats.bodySpeed) || !finite(sim.positions()[42])) return false;
        worst = std::max(worst, std::fabs(stats.bodySpeed - 180.f));
        swing = std::max(swing, std::fabs(sim.positions()[42].x));
    }
    const bool ok = worst < .1f && swing > .5f;
    std::printf("  %s one frame late: max speed error %.4f, hem swing %.2f: %s\n",
                lateRoot ? "Travel" : "Heading", worst, swing, ok ? "PASS" : "FAIL");
    return ok;
}

bool alternating(int fps) {
    RigSim sim;
    if (!guide(sim)) return false;
    SimParams p;
    p.gustStrength = p.moveWind = 0;
    FrameInput in;
    in.hasRoot = true;
    StepStats stats;
    std::vector<M34> pose;
    float worst = 0;
    V3 prev{}, older{};
    const float dt = 1.f / float(fps);
    for (int f = 0; f < fps * 7; ++f) {
        in.rootWorld = in.spine2World = yaw((f % 2 ? .075f : -.075f) + 3.14f);
        in.simTime += dt;
        sim.step(dt, in, p, stats);
        sim.pose(pose);
        const V3 at = pose[42].point(sim.restPositions()[42]);
        if (!finite(at)) return false;
        if (f >= fps * 5) worst = std::max(worst, len(at - prev * 2.f + older));
        older = prev;
        prev = at;
    }
    const bool ok = worst < .12f;
    std::printf("  %d fps alternating correction: worst hem jolt %.4f: %s\n", fps, worst, ok ? "PASS" : "FAIL");
    return ok;
}

bool naturalTurn(int fps, float inertia) {
    RigSim left, right;
    if (!guide(left) || !guide(right)) return false;
    SimParams p;
    p.inertia = inertia;
    p.gustStrength = p.moveWind = 0;
    FrameInput in;
    in.hasRoot = true;
    StepStats stats;
    std::vector<M34> pose;
    const float dt = 1.f / float(fps);
    float peak = 0, end = 0;
    for (int f = 0; f < fps * 4; ++f) {
        in.simTime = f * dt;
        const float x = std::clamp((in.simTime - 1.f) / .35f, 0.f, 1.f);
        const float heading = 3.14159f * x * x * (3.f - 2.f * x);
        auto hem = [&](RigSim& sim, float angle) {
            in.rootWorld = in.spine2World = yaw(angle);
            sim.step(dt, in, p, stats);
            sim.pose(pose);
            float offset = 0;
            for (int i = 40; i < 45; ++i) offset += pose[i].point(sim.restPositions()[i]).x;
            return offset / 5.f;
        };
        const float a = hem(left, heading);
        const float b = hem(right, -heading);
        const float swing = .5f * (b - a);
        if (!std::isfinite(swing)) return false;
        if (in.simTime <= 1.5f) peak = std::max(peak, swing);
        if (in.simTime >= 3.5f) end = std::max(end, std::fabs(swing));
    }
    const bool ok = inertia > 0 ? peak > 2.f && end < .5f * peak : peak < .1f && end < .1f;
    std::printf("  %d fps half turn, inertia %.1f: signed swing %.2f, settled %.2f: %s\n",
                fps, inertia, peak, end, ok ? "PASS" : "FAIL");
    return ok;
}

bool fittedHem() {
    ClothMesh mesh;
    mesh.shapes.resize(1);
    mesh.restPos = {{-4, -8, -48}, {4, -8, -48}, {0, -8, -40}};
    mesh.tris = mesh.contactIndices = {0, 1, 2};
    mesh.restNormal.assign(3, {0, -1, 0});
    mesh.freeWeight.assign(3, 1.f);
    auto armour = std::make_shared<ArmourSurface>();
    BoneSkin4 weights{};
    weights.w[0] = 1;
    for (unsigned i = 0; i < 3; ++i) {
        RenderBinding b;
        b.p0 = i;
        b.freeWeight = 1;
        mesh.shapes[0].verts.push_back(b);
        armour->points.push_back({mesh.restPos[i] + V3{0, -17, 0}, weights, 1, i});
    }
    armour->indices = mesh.tris;
    FrameInput in;
    in.hasShell = in.manualFit = true;
    in.armour = armour;
    in.armourMats.resize(1);
    const std::vector<BoneSkin4> skin(3, weights);
    const MaskPose draw{skin, &mesh.restPos, true, false};
    FaceContact pass;
    auto shift = [&](float x) {
        in.armourMats[0].m[0][3] = x;
        pass.pos = mesh.restPos;
        pass.normal = mesh.restNormal;
        StepStats stats;
        pass.solve(mesh, in, SimParams{}, 1.f / 60, stats, &draw);
        return pass.drawShift.empty() ? 0.f : -pass.drawShift[0].y;
    };
    const float clear = shift(40), enter = shift(0);
    shift(0);
    const float seated = shift(0), exit = shift(40);
    pass.clear();
    const float resumed = shift(40);
    const bool ok = clear == 0 && enter > 0 && enter <= 7.51f && seated >= 17 &&
                    seated - exit <= 7.51f && resumed == 0;
    std::printf("  Fitted hem projection: enter %.2f, seated %.2f, exit %.2f, resume %.2f: %s\n",
                enter, seated, exit, resumed, ok ? "PASS" : "FAIL");
    return ok;
}

bool peltTopology() {
    ShapeMeshInput hide;
    hide.name = "TheHide";
    constexpr unsigned n = 12;
    for (unsigned i = 0; i < n; ++i) {
        hide.pos.push_back({float(i % 2), -9, -float(i / 2)});
        hide.normal.push_back({0, 1, 0});
        hide.tangent.push_back({1, 0, 0});
    }
    for (unsigned i = 0; i < n - 2; i += 2)
        hide.indices.insert(hide.indices.end(), {i, i + 1, i + 2, i + 1, i + 3, i + 2});
    auto close = [](ShapeMeshInput& layer, unsigned count) {
        const auto ids = layer.indices;
        for (std::size_t i = 0; i < ids.size(); i += 3)
            layer.indices.insert(layer.indices.end(), {count + ids[i], count + ids[i + 2], count + ids[i + 1]});
        for (unsigned i = 0; i < count; ++i) layer.pos.push_back(layer.pos[i] + V3{0, -.25f, 0});
    };
    auto shortHide = hide;
    shortHide.name = "TheHide.001";
    close(shortHide, n);
    auto& ids = shortHide.indices;
    const auto rim = ids.size();
    ids.insert(ids.end(), {0u, n, 1u, 1u, n, n + 1});
    for (unsigned i = 0; i < n - 2; i += 2) {
        ids.insert(ids.end(), {i, i + 2, n + i + 2, i, n + i + 2, n + i});
        ids.insert(ids.end(), {i + 1, n + i + 1, i + 3, i + 3, n + i + 1, n + i + 3});
    }
    ids.insert(ids.end(), {n - 2, n - 1, 2*n - 1, n - 2, 2*n - 1, 2*n - 2});
    shortHide.normal.resize(2*n, {0, -1, 0});
    shortHide.tangent.resize(2*n, {1, 0, 0});
    auto fur = shortHide;
    fur.name = "Fur4";
    close(fur, 2*n);
    fur.tangent.assign(4*n, {0, 0, -1});
    std::vector<FurLink> links;
    std::vector<std::uint32_t> bridges{1};
    FurMatchContext context;
    auto match = [&](const ShapeMeshInput& a, const ShapeMeshInput& b) {
        return MatchFurShell(a, b, links, &bridges, &context);
    };
    if (!match(hide, fur) || links.size() != 4*n || !bridges.empty()) return false;
    for (unsigned i = 0; i < links.size(); ++i) {
        const auto& l = links[i];
        if (l.primary != i % n || l.winding != (i >= n && i < 3*n ? -1 : 1) ||
            len2(fur.pos[i] - hide.pos[l.primary] - l.offset) > 1e-6f ||
            len2(l.tangent({1, 0, 0}, {0, 1, 0}) - V3{0, 0, 1}) > .0001f) return false;
    }
    auto reject = [&](const ShapeMeshInput& a, const ShapeMeshInput& b) {
        return !match(a, b) && links.empty() && bridges.empty();
    };
    auto bad = fur;
    bad.indices.back() = 4*n;
    if (!reject(hide, bad)) return false;
    bad = fur;
    bad.pos[2*n].x = std::numeric_limits<float>::quiet_NaN();
    if (!reject(hide, bad)) return false;
    bad = hide;
    std::swap(bad.indices[0], bad.indices[1]);
    if (!reject(bad, fur)) return false;
    auto glow = shortHide;
    glow.name = "Glow1";
    if (!match(shortHide, glow) || links.size() != 2*n || links.back().winding != 1 ||
        links.back().primary != 2*n - 1) return false;
    glow.name = "TheHide.002";
    if (!match(shortHide, glow)) return false;
    glow.name = "buckle";
    if (!reject(shortHide, glow)) return false;
    glow.name = "Glow2";
    glow.pos[1].x += 5;
    if (!reject(shortHide, glow)) return false;
    glow.pos = shortHide.pos;
    std::copy_n(ids.begin() + rim, 6, ids.begin() + rim + 6);
    glow.indices = ids;
    return reject(shortHide, glow);
}

bool wrappedPanels() {
    ShapeMeshInput base;
    base.name = "TheHide";
    constexpr unsigned rows = 4, width = 3, side = rows*width, n = 2*side;
    const V3 strip[] = {{-9, 11, 0}, {-16, -6, 0}, {0, -11, 0}, {16, -6, 0}, {9, 11, 0}};
    for (unsigned panel=0;panel<2;++panel) {
        for (unsigned j=0;j<rows;++j) for (unsigned i=0;i<width;++i) {
            base.pos.push_back(strip[panel*(width-1)+i]+V3{0,0,12.f-10.f*j});
            if (i+1==width || j+1==rows) continue;
            const auto a=panel*side+j*width+i;
            base.indices.insert(base.indices.end(), {a,a+1,a+width,a+1,a+width+1,a+width});
        }
    }
    auto reverse=[](ShapeMeshInput& s, unsigned count) {
        const auto ids=s.indices;
        for (std::size_t i=0;i<ids.size();i+=3)
            s.indices.insert(s.indices.end(), {count+ids[i],count+ids[i+2],count+ids[i+1]});
        for (unsigned i=0;i<count;++i) s.pos.push_back(s.pos[i]+V3{0,-.1f,0});
    };
    auto closed=base;
    closed.name="TheHide.001";
    reverse(closed,n);
    std::map<std::pair<unsigned,unsigned>,int> edges;
    for (std::size_t j=0;j<base.indices.size();j+=3) for (int i=0;i<3;++i) {
        const auto a=base.indices[j+i], b=base.indices[j+(i+1)%3];
        edges[std::minmax(a,b)]+=a<b ? 1 : -1;
    }
    auto& ids=closed.indices;
    for (const auto& [edge,dir]:edges) {
        const auto [a,b]=edge;
        if (dir<0) ids.insert(ids.end(), {a,b,n+b,a,n+b,n+a});
        if (dir>0) ids.insert(ids.end(), {a,n+a,b,b,n+a,n+b});
    }
    auto stack=closed;
    stack.name="Fur4";
    reverse(stack,2*n);
    for (unsigned j=0;j<rows;++j) closed.pos[side+j*width].x+=j==2 ? 1.f : .04f;
    auto glow=closed;
    glow.name="Glow1";
    ClothMesh mesh;
    ClothMeshInfo info;
    auto check=[&](const ShapeMeshInput& hide, ShapeMeshInput& layer, bool paired) {
        std::vector<FurLink> links;
        if (!MatchFurShell(hide,layer,links)) return false;
        layer.hideVertex.clear();
        for (const auto& link:links) layer.hideVertex.push_back(link.primary);
        if (!mesh.build({hide,layer},info) || !mesh.wrappedPelt || info.doubleSidedCollapsed ||
            mesh.restPos.size()!=n-rows || mesh.tris.size()!=base.indices.size() ||
            mesh.peltOffset.size()!=(paired ? 2*n : 0)) return false;
        const auto& bind=mesh.shapes[0].verts;
        for (unsigned j=0;j<rows;++j)
            if (bind[j*width+width-1].p0!=bind[side+j*width].p0) return false;
        auto pose=mesh.restPos;
        for (auto& p:pose) p.x+=.1f*p.z;
        std::vector<V3> pos,norm,tan;
        mesh.reconstructShape(0,pose,mesh.restNormal,pos,norm,tan);
        for (std::size_t i=0;i<hide.pos.size();++i) {
            const auto& v=bind[i];
            if (v.tri!=RenderBinding::kDirect || v.p0!=bind[i%n].p0 ||
                (hide.pos[i].z<10.f && (!(v.freeWeight>0) || !(mesh.tetherLen[v.p0]>0)))) return false;
            const auto expected=hide.pos[i]+(pose[v.p0]-mesh.restPos[v.p0]);
            if (len2(pos[i]-expected)>1.e-7f) return false;
        }
        for (int fps : {24, 60}) {
            ClothSim sim;
            if (!sim.init(&mesh)) return false;
            FrameInput in;
            in.hasRoot=true;
            sim.reset(in.spine2World);
            std::vector<V3> kick(mesh.restPos.size());
            for (std::size_t i=0;i<kick.size();++i) {
                const auto& r=mesh.restPos[i];
                if (r.y>5 && r.z<5) kick[i]={-2*r.x,-r.y,3.f};
            }
            sim.hang(in.spine2World,kick);
            SimParams p;
            StepStats stats;
            float sway=0;
            for (int k=0;k<fps*2;++k) {
                in.simTime=float(k)/fps;
                in.spine2World=in.rootWorld=yaw(1.25f*std::sin(7.f*in.simTime));
                sim.step(1.f/fps,in,p,stats);
                for (std::size_t i=0;i<kick.size();++i) {
                    const auto& r=mesh.restPos[i];
                    const auto& q=sim.bodyPos()[i];
                    if (!finite(q)) return false;
                    if (mesh.freeWeight[i]<=0 || r.y<=5 || r.z>=5) continue;
                    if (q.y<r.y-3.01f || q.x*r.x<=0) return false;
                    sway=std::max(sway,std::abs(q.x-r.x));
                }
            }
            if (!(sway>.1f)) return false;
        }
        return true;
    };
    if (!check(base,stack,false) || !check(closed,glow,true)) return false;
    glow.hideVertex.clear();
    if (!mesh.build({closed,glow},info) || mesh.wrappedPelt || !mesh.peltOffset.empty()) return false;
    for (auto& p:base.pos) p.y-=30;
    for (auto& p:stack.pos) p.y-=30;
    return mesh.build({base,stack},info) && !mesh.wrappedPelt && mesh.peltOffset.empty();
}

bool pausedFur() {
    std::vector<RenderBinding> hide(4);
    hide[1].freeWeight=.1f;
    hide[3].freeWeight=1.f;
    std::vector<FurLink> links={{0,{0,.25f,0}},{0,{0,-.1f,0}},{1,{}},{2,{.1f,0,0}},{3,{}},{99,{}}};
    PausedFur pins(hide,3);
    pins.link(1,hide,links);
    if (pins.pins.size()!=2 || pins.copies[1].size()!=3 || !pins.copies[2].empty()) return false;
    std::vector<M34> bones(2);
    bones[0].m[0][3]=100;
    bones[1].m[0][3]=110;
    M34 inv{}, skin{};
    inv.m[0][3]=-100;
    skin.m[2][3]=8;
    BoneSkin4 weight{};
    weight.w[0]=.25f;
    weight.w[1]=.75f;
    weight.bone[1]=1;
    int evaluated=0;
    auto read=[&](std::size_t k) {
        ++evaluated;
        return PoseHidePoint({float(k),1,0},weight,bones,inv,{});
    };
    if (!pins.changed(read) || evaluated!=2 || pins.changed(read)) return false;
    std::vector<V3> drawn(links.size(),V3{-1,-1,-1});
    const auto write=[&](std::size_t i,V3 p){drawn[i]=p;};
    pins.apply(1,links,1.f,skin,write);
    if (len2(drawn[0]-V3{7.5f,1.25f,8})>1.e-8f || len2(drawn[1]-V3{7.5f,.9f,8})>1.e-8f ||
        len2(drawn[3]-V3{9.6f,1,8})>1.e-8f) return false;
    for (auto v:{2,4,5}) if (drawn[v].x!=-1.f) return false;
    bones[1].m[1][3]=2;
    if (!pins.changed(read) || pins.changed(read)) return false;
    pins.apply(1,links,kLayeredFur,skin,write);
    if (std::abs(drawn[0].y-(2.5f+.25f*kLayeredFur))>1.e-5f) return false;
    pins.valid=false;
    return pins.changed(read);
}

bool peltBasis() {
    static_assert(sizeof(FurLink) == 20 && sizeof(FurBasis) == 12);
    std::vector<FurLink> a(5);
    for (auto& l : a) { l.winding = 1; l.along = 80; l.across = -99; }
    a[1].winding = -1;
    a[2].along = -80;
    a[3].across = 99;
    a[4].primary = 1;
    auto b = a, c = a, d = a;
    c[0].offset.y = 2.f;
    const std::vector<std::uint8_t> flip(a.size(), 1);
    FurBasisMap map(4*a.size(), 4);
    map.add(a, {});
    map.add(b, flip);
    if (map.count()) return false;
    map.add(c, flip);
    map.add(d, {});
    if (map.count() != 2*a.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (a[i].basis == b[i].basis || b[i].basis != c[i].basis || a[i].basis != d[i].basis) return false;

    FurBasisCache cache;
    for (float phase : {.3f, -.9f}) {
        const auto frame = yaw(.5f);
        cache.begin(map.count());
        if (cache.get(a[0], {}, {}, 1.f) || !cache.accept(frame)) return false;

        for (const auto* layer : {&c, &d, &a, &b}) {
            const float sign = layer == &c || layer == &b ? -1.f : 1.f;
            for (const auto& l : *layer) {
                const auto pose = yaw(phase + float(l.primary));
                const V3 n = pose.vec({0, 1, 0}), t = pose.vec({1, 0, 0});
                const auto exact = PackFurBasis(frame.vec(n*(l.winding < 0 ? -1.f : 1.f)),
                                                frame.vec(l.tangent(n, t)), sign);
                const auto* got = cache.get(l, n, t, sign);
                if (!got || std::memcmp(got, &exact, sizeof(exact))) return false;
            }
            auto other = frame;
            other.m[0][3] = 120.f;
            if (!cache.accept(other)) return false;
            other.m[1][1] += .01f;
            if (cache.accept(other) || cache.get(a[0], {}, {}, 1.f) || !cache.accept(frame)) return false;
        }
    }
    FurBasisMap small(2*a.size(), 2);
    small.add(a, {});
    small.add(b, {});
    cache.begin(small.count());
    if (cache.accept({}) || cache.get(a[0], {}, {}, 1.f)) return false;

    std::vector<FurLink> all(FurLink::noBasis);
    for (std::size_t i = 0; i < all.size(); ++i) {
        all[i].primary = std::uint16_t(i);
        all[i].winding = 1;
    }
    FurBasisMap full(all.size()+2, 3);
    full.add(all, {});
    std::vector<FurLink> extra{all.front(), all.back()};
    extra[0].winding = -1;
    full.add(extra, {});
    if (full.count() != all.size() || extra[0].basis != FurLink::noBasis ||
        extra[1].basis != all.back().basis) return false;
    cache.begin(full.count());
    return cache.accept({}) && !cache.get(extra[0], {}, {}, 1.f) &&
           cache.get(extra[1], {0, 1, 0}, {1, 0, 0}, 1.f);
}

bool contacts(bool manual, bool thigh, bool overlap, bool gearOnly) {
    ClothMesh mesh;
    for (float z : {20.f, 2.f, -16.f})
        for (float x : {-22.f, 0.f, 22.f}) mesh.restPos.push_back({x, -16.f, z});
    mesh.freeWeight.assign(9, 1.f);
    mesh.ok = true;
    SheetSim sim;
    if (!sim.init(&mesh)) return false;
    FrameInput in;
    in.manualFit = manual;
    in.outerGearCount = gearOnly ? 2u : 1u;
    auto& pack = in.outerGear[0];
    pack.c = {0, -17, 2};
    pack.half = {5, 1, 5};
    pack.ax[0] = {1, 0, 0};
    pack.ax[1] = {0, 1, 0};
    pack.ax[2] = {0, 0, 1};
    in.outerGear[1] = pack;
    SimParams p;
    p.gearMargin = p.limbMargin = 0;
    StepStats stats;
    float worst = 0, front = -100;

    for (float sign : {1.f, -1.f, 1.f}) {
        if (gearOnly) {
            in.outerGear[1].c = {15.f + sign * .01f, -5, 2};
        } else {
            const float y = -16.f + sign * (thigh ? .45f : .03f);
            in.capsules = {{{0, y, -6}, {0, y, 10}, thigh ? 14.2f : 5.f, thigh ? kColLeg : kColArm}};
            if (overlap) in.capsules.push_back({{0, -22, -6}, {0, -22, 10}, 3.f, kColLeg});
        }
        sim.step(.001f, in, p, stats);
        const V3 at = sim.positions()[4];
        if (!stats.sandwichedVerts || !finite(at)) return false;
        front = std::max(front, at.y);
        worst = std::max({worst, stats.heldShake, stats.heldShakeGear, stats.heldShakeLimb});
    }
    const bool ok = worst < (thigh ? .6f : .25f) && front < (gearOnly ? -15.9f : thigh ? -29.5f : -23.f);
    std::printf("  %s %s: worst jolt %.4f, front %.2f: %s\n", manual ? "Move only" : "Fit",
                gearOnly ? "two gear edges" : thigh ? "padded thigh" : overlap ? "two limbs" : "arm",
                worst, front, ok ? "PASS" : "FAIL");
    return ok;
}
}

int main() {
    bool ok = true;
    for (bool lateRoot : {false, true}) ok &= timing(lateRoot);
    for (int fps : {24, 30, 60, 144}) ok &= alternating(fps);
    for (int fps : {24, 60, 144}) ok &= naturalTurn(fps, 1.f);
    ok &= naturalTurn(60, 0.f);
    ok &= fittedHem();
    const bool pelts = peltTopology();
    std::printf("  Pelt copies, rim, winding and UV tangent: %s\n", pelts ? "PASS" : "FAIL");
    ok &= pelts;
    const bool wrap=wrappedPanels();
    std::printf("  Joined front panels and original pelt surfaces: %s\n", wrap ? "PASS" : "FAIL");
    ok &= wrap;
    const bool basis = peltBasis();
    std::printf("  Exact pelt basis reuse, frame reset and overflow: %s\n", basis ? "PASS" : "FAIL");
    ok &= basis;
    const bool collar=pausedFur();
    std::printf("  Paused NPC fur follows its collar without moving the hem: %s\n",collar ? "PASS" : "FAIL");
    ok &= collar;
    for (bool manual : {false, true}) {
        ok &= contacts(manual, false, false, false);
        ok &= contacts(manual, true, false, false);
        ok &= contacts(manual, false, true, false);
        ok &= contacts(manual, false, false, true);
    }
    std::printf("Turning and held cloth: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
