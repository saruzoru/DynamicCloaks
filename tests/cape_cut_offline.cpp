// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "cape_cut.h"
#include "cape_draw.h"
#include <cstdio>
using namespace dc;
using namespace dc::cut;
int main() {
    int bad=0;
    const auto check=[&](bool ok,const char* what) { if (!ok) { std::printf("FAIL: %s\n",what); ++bad; } };
    std::vector<V3> pad={{8,-11,3},{20,-11,3},{20,-11,15},{8,-11,15}};
    std::vector<U32> cover={0,1,2,0,2,3};
    std::vector<V3> cloth;
    std::vector<U32> tris;
    for (U32 j=0;j<9;++j) for (U32 i=0;i<9;++i) {
        const U32 n=U32(cloth.size());
        cloth.push_back({10.f+i,-10,5.f+j});
        if (i && j) for (auto x:{n-10,n-9,n,n-10,n,n-1}) tris.push_back(x);
    }
    CapeCut c;
    check(c.build(cloth,tris),"prepare cape");
    check(!c.solve(cloth,pad,cover),"hidden cloth stays whole");
    auto outside=cloth;
    for (auto& p:outside) p.y=-12;
    check(!c.solve(outside,pad,cover),"drape over pad stays whole");
    check(!c.solve(cloth,pad,cover,true) && std::count(c.protect.begin(),c.protect.end(),1)==4,"tuck keeps the pad intact");
    check(!c.solve(cloth,pad,cover,true,1u) && std::count(c.protect.begin(),c.protect.end(),1)==0,"bare side stays open");
    check(!c.solve(cloth,pad,cover,true,2u) && std::count(c.protect.begin(),c.protect.end(),1)==4,"one shoulder plate");
    cloth[40].y=-12;
    check(c.solve(cloth,pad,cover),"small patch found");
    check(c.tail.size()==6 && c.tris.size()==tris.size()+18,"six cut faces retain their outer portions");
    for (U32 i=U32(cloth.size());i<c.pos.size();++i) check(c.pos[i].y>=-11.001f && c.pos[i].y<-10.90f,"border under pad");
    check(std::count(c.protect.begin(),c.protect.end(),1)==4,"backing triangles retained");
    Mesh shield;
    check(shield.build(pad,cover,100.f,100),"prepare armour");
    Maps maps;
    maps.build(c.pos,c.tris);
    Cutter a;
    check(!a.solve(shield,maps,pad,Hide::All,&c.protect),"no cut through backing");
    const auto still=c.tris;
    for (int f=0;f<20;++f) {
        cloth[40].y=-12+float(f%2)*.012f;
        check(c.solve(cloth,pad,cover) && c.tris==still,"steady topology");
    }
    auto moved=pad;
    for (auto& v:moved) v.y-=2;
    check(!c.solve(cloth,moved,cover),"uncut when covered again");
    check(!c.solve(cloth,{},{}),"missing armour");
    auto edge=cloth;
    for (int j=0;j<5;++j) edge[40+j].y=-12;
    for (auto& p:edge) p.z-=30;
    check(!c.solve(edge,pad,cover,true),"lower drape never cut");
    edge=cloth;
    edge[40].z=1.e6f;
    check(!c.solve(edge,pad,cover),"missing bone");
    auto shortPad=pad;
    shortPad[1].x=shortPad[2].x=14.3f;
    check(!c.solve(cloth,shortPad,cover),"unbacked edge stays whole");

    const std::vector<V3> low={{10,-11,5},{18,-11,5},{18,-11,13},{10,-11,13},{14,-9,9}};
    const std::vector<U32> dip={0,1,4,1,2,4,2,3,4,3,0,4};
    const std::vector<V3> coarse={{11,-10,6},{17,-10,6},{17,-10,12},{11,-10,12}};
    check(c.build(coarse,cover) && c.solve(coarse,low,dip) && c.changed[0] && c.changed[1],"sub-face island");
    CapeDraw gpu;
    check(gpu.build(Layout{12},4,{{0,1,2,0,2,3}},4,cover) && gpu.frame(&c) && !gpu.tail.empty(),"packed subdivision");
    check(!c.build(coarse,{0,1,7}),"reject invalid topology");

    const std::vector<V3> plate={{-3,-11,-8},{3,-11,-8},{3,-11,16},{-3,-11,16}};
    const std::vector<V3> neck={{-1,-10,5},{1,-10,5},{1,-10,10},{-1,-10,10}};
    const std::vector<float> heights={5,5,10,10};
    check(c.build(neck,cover) && !c.solve(neck,plate,cover),"collar cut off by default");
    check(c.build(neck,cover,heights,7.25f) && c.solve(neck,plate,cover),"collar cut across the centerline");
    const auto visibleAt=[&](float z) {
        return std::any_of(c.tris.begin(),c.tris.end(),[&](U32 v){ return std::abs(c.pos[v].z-z)<.001f; });
    };
    check(visibleAt(5) && visibleAt(7.25f) && !visibleAt(10),"cut meets custom bind height");
    check(std::all_of(c.tris.begin(),c.tris.end(),[&](U32 v){ return c.pos[v].z<=7.251f; }),"no collar behind plate");
    check(gpu.frame(&c) && !gpu.tail.empty(),"collar subdivision fits draw");
    check(std::count(c.protect.begin(),c.protect.end(),1)>=3,"collar backing retained");
    check(c.solve(neck,plate,cover,true) && visibleAt(7.25f),"tuck and collar together");
    auto over=neck;
    for (auto& p:over) p.y=-12;
    check(!c.solve(over,plate,cover),"visible collar intact");
    check(!c.solve(neck,{},{}),"no collar cut without armour");
    auto raised=neck;
    for (auto& p:raised) p.z+=3;
    check(c.solve(raised,plate,cover) && visibleAt(10.25f),"bind height follows moved cloth");
    check(c.build(neck,cover,heights,12.f) && !c.solve(raised,plate,cover),"raised drape stays below bind cutoff");
    check(c.build(neck,cover,{34,34,39,39}) && !c.solve(neck,plate,cover),"hood above collar intact");
    check(!c.build(neck,cover,{5,5,10}),"reject mismatched collar heights");
    auto through=neck;
    through[2].y=through[3].y=-12;
    check(c.build(neck,cover,heights) && c.solve(through,plate,cover) &&
          visibleAt(5) && visibleAt(6) && visibleAt(7.5f) && visibleAt(10),"exposed collar edge survives partial crossing");

    const std::vector<V3> split={{-1,-12,-4},{1,-12,-4},{1,-10,-2},{-1,-10,-2},
                                 {-1,-10,8},{1,-10,8},{1,-10,9},{-1,-10,9}};
    const std::vector<U32> panels={0,1,2,0,2,3,4,5,6,4,6,7};
    check(c.build(split,panels) && c.solve(split,plate,cover,false,3u,true) &&
          visibleAt(-3) && visibleAt(9),"hem cut alone leaves disconnected collar intact");
    check(c.build(split,panels,{-4,-4,-2,-2,8,8,9,9}) && c.solve(split,plate,cover) &&
          visibleAt(-2) && !visibleAt(9),"collar cut alone leaves lower crossing intact");
    check(c.solve(split,plate,cover,false,3u,true) && visibleAt(-3) && !visibleAt(-2) && !visibleAt(9),
          "hem and collar contribute independently");
    check(c.solve(split,plate,cover,false,3u,true) && visibleAt(-3) && !visibleAt(9),"repeat combined cut");

    std::vector<V3> patch;
    std::vector<float> patchZ;
    std::vector<U32> patchTris;
    for (U32 j=0;j<3;++j) for (U32 i=0;i<3;++i) {
        const U32 n=U32(patch.size());
        patch.push_back({float(i)-1,-10,7.f+j});
        patchZ.push_back(7.f+j);
        if (i && j) for (auto v:{n-4,n-3,n,n-4,n,n-1}) patchTris.push_back(v);
    }
    patch[4].y=-12;
    check(c.build(patch,patchTris,patchZ) && c.solve(patch,plate,cover) && c.tris.empty(),
          "isolated pokethrough surrounded by armour disappears");
    patch[4].y=-10;
    patch[7].y=-12;
    check(c.solve(patch,plate,cover) && std::find(c.tris.begin(),c.tris.end(),7u)!=c.tris.end(),
          "exposed collar edge is not an isolated pokethrough");
    auto other=plate;
    for (auto& p:other) p.x+=20;
    check(!c.solve(patch,other,cover) && std::none_of(c.changed.begin(),c.changed.end(),[](auto x){return x!=0;}) &&
          std::none_of(c.protect.begin(),c.protect.end(),[](auto x){return x!=0;}),"changing armour clears previous collar cut");

    const std::vector<V3> parts={{-.5f,-10,7},{.5f,-10,7},{0,-10,8},{19.5f,-10,7},{20.5f,-10,7},{20,-10,8}};
    const std::vector<U32> partsIds={0,1,2,3,4,5};
    CapeDraw layers;
    const auto kept=[&](U32 source) {
        return layers.from[0]==std::vector<U32>{source} &&
               std::equal(partsIds.begin()+3*source,partsIds.begin()+3*source+3,layers.draw[0].begin());
    };
    check(layers.build(Layout{12},6,{{0,1,2,3,4,5}},6,partsIds) && c.build(parts,partsIds,{7,7,8,7,7,8}) &&
          c.solve(parts,plate,cover) && layers.frame(&c) && kept(1),"uncovered sleeve indices unchanged");
    check(c.solve(parts,other,cover) && layers.frame(&c) && kept(0),"uncovered neck indices restored after armour swap");
    check(!c.solve(parts,{},cover) && layers.frame(nullptr) && layers.from[0].size()==2 &&
          std::equal(partsIds.begin(),partsIds.end(),layers.draw[0].begin()),"original draw restored without armour");

    auto mantle=cloth;
    mantle[40].y=-12;
    const auto middle=U32(mantle.size());
    mantle.insert(mantle.end(),{{-1,-8,16},{1,-8,16},{0,-8,17}});
    auto mantleTris=tris;
    mantleTris.insert(mantleTris.end(),{middle,middle+1,middle+2});
    std::vector<float> mantleZ;
    for (auto p:mantle) mantleZ.push_back(p.z);
    CapeDraw draw;
    const auto count=U32(mantle.size());
    const auto collarFace=U32(tris.size()/3);
    const auto centerVisible=[&] {
        return !draw.from.empty() && std::find(draw.from[0].begin(),draw.from[0].end(),collarFace)!=draw.from[0].end();
    };
    check(c.build(mantle,mantleTris) && c.solve(mantle,pad,cover,true) && !c.tail.empty(),
          "tuck clips shoulder patch with collar present");
    check(draw.build(Layout{12},count,{std::vector<U16>(mantleTris.begin(),mantleTris.end())},count,mantleTris) &&
          draw.frame(&c) && centerVisible(),"tuck leaves collar visible between plates");
    check(draw.setParts(mantleZ,14,true,false) && draw.frame(&c) && !centerVisible() && !draw.tail.empty(),
          "tuck and hidden collar retain shoulder cut");
    check(draw.setParts(mantleZ,14,false,true) && draw.frame(&c) && centerVisible() && draw.from[0].size()==1,
          "only collar left with hanging cloth hidden");
    check(draw.setParts(mantleZ,14,false,false) && draw.frame(&c) && draw.from[0].empty(),"both parts hidden with tuck");
    std::printf("Cape cut: %s\n",bad ? "FAILED" : "PASS");
    return bad ? 1 : 0;
}
