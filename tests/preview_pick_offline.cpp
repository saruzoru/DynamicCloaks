// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "../src/preview_pick.h"
#include <cstdio>
#include <limits>

using namespace dc;
using namespace dc::preview;

static void triangle(Still& s, V3 a, V3 b, V3 c, Look look = {}) {
    const auto id = std::uint32_t(s.verts.size()/8);
    s.armourBatches.push_back({std::uint32_t(s.looks.size()), std::uint32_t(s.armourIndices.size()), 3, false});
    s.looks.push_back(look);
    for (const auto p : {a,b,c})
        s.verts.insert(s.verts.end(), {p.x,p.y,p.z,0,0,1,0,0});
    s.armourIndices.insert(s.armourIndices.end(), {id,id+1,id+2});
}

static void plane(Still& s, float y, Look look = {}) {
    triangle(s, {-80,y,-108}, {0,y,52}, {80,y,-108}, look);
}

#define CHECK(condition) do { if (!(condition)) { std::printf("FAIL line %d: %s\n", __LINE__, #condition); return 1; } } while (0)

int main() {
    Frame frame;
    View v;
    v.armourOnly = true;
    v.yaw = v.pitch = 0;
    V3 hit{};
    float x{}, y{};
    CHECK(!PickArmour(frame,v,584,584,292,292,hit) && !ProjectArmour(frame,v,584,584,{},x,y));
    auto flat = std::make_shared<Still>();
    Look skin;
    skin.skin = true;
    plane(*flat,0,skin);
    frame.still = flat;

    const V3 target{18.25f,0,-9.75f};
    CHECK(ProjectArmour(frame,v,584,584,target,x,y));
    CHECK(std::abs(x-219.f)<.005f && std::abs(y-219.f)<.005f);
    CHECK(PickArmour(frame,v,584,584,x,y,hit) && len(hit-target)<.001f);
    v.panX=.25f; v.panY=-.125f;
    CHECK(ProjectArmour(frame,v,584,584,target,x,y));
    CHECK(std::abs(x-365.f)<.005f && std::abs(y-146.f)<.005f);
    CHECK(PickArmour(frame,v,584,584,x,y,hit) && len(hit-target)<.001f);
    CHECK(!PickArmour(frame,v,584,584,-1,y,hit));
    CHECK(!PickArmour(frame,v,0,584,0,y,hit));
    CHECK(!PickArmour(frame,v,584,584,std::numeric_limits<float>::quiet_NaN(),y,hit));
    CHECK(!ProjectArmour(frame,v,584,584,{0,400,0},x,y));
    CHECK(!ProjectArmour(frame,v,584,584,{0,-300,0},x,y));
    v.panX=1.1f;
    CHECK(!ProjectArmour(frame,v,584,584,target,x,y));
    v.panX=v.panY=0;

    auto layered = std::make_shared<Still>();
    for (int n=-14; n<=14; ++n) plane(*layered,float(n));
    Look dummy;
    dummy.mannequin=true;
    plane(*layered,25,dummy);
    plane(*layered,258);
    layered->armourBatches.push_back({0,9999999,3,false});
    layered->armourBatches.push_back({0,std::uint32_t(layered->armourIndices.size()),3,false});
    layered->armourIndices.insert(layered->armourIndices.end(),{0,1,99999999});
    frame.still = layered;

    frame.live = {-80,40,-108,0,0,1,0,0, 0,40,52,0,0,1,0,0, 80,40,-108,0,0,1,0,0};
    const auto first=std::uint32_t(layered->verts.size()/8);
    frame.indices={first,first+1,first+2};
    frame.batches={{0,0,3,false}};
    CHECK(PickArmour(frame,v,640,480,320,240,hit) && std::abs(hit.y-14.f)<.001f);
    CHECK(ProjectArmour(frame,v,640,480,hit,x,y));
    CHECK(!ProjectArmour(frame,v,640,480,{0,-14,-28},x,y));

    CHECK(ProjectArmour(frame,v,640,480,{0,14.5f,-28},x,y));
    CHECK(!ProjectArmour(frame,v,640,480,{0,13.8f,-28},x,y));
    CHECK(ProjectArmour(frame,v,640,480,{0,13.8f,-28},x,y,.3f));
    CHECK(!ProjectArmour(frame,v,640,480,{0,13.5f,-28},x,y,.3f));
    v.yaw=3.14159265f;
    CHECK(PickArmour(frame,v,640,480,320,240,hit) && std::abs(hit.y+14.f)<.001f);
    CHECK(!ProjectArmour(frame,v,640,480,{0,14,-28},x,y));
    auto single = std::make_shared<Still>();
    Look one;
    one.twoSided=false;
    plane(*single,0,one);
    frame.still=single;
    CHECK(!PickArmour(frame,v,640,480,320,240,hit));
    v.yaw=0;
    CHECK(PickArmour(frame,v,640,480,320,240,hit));
    auto top = std::make_shared<Still>();
    triangle(*top,{-45,-45,16},{45,-45,16},{0,45,16});
    frame.still=top;
    v.distance=.43f; v.panY=.04f; v.panX=-.13f;
    const V3 mark{4,-3,16};
    for (float pitch : {1.49f,1.57079633f}) for (float yaw : {0.f,1.2f,3.14f,5.f}) {
        v.pitch=pitch; v.yaw=yaw;
        CHECK(ProjectArmour(frame,v,380,855,mark,x,y));
        CHECK(PickArmour(frame,v,380,855,x,y,hit) && len(hit-mark)<.002f);
    }
    std::puts("Preview armour picking passed");
    return 0;
}
