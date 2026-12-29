// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "simulation_policy.h"
#include "cloak_layers.h"
#include "cape_filter.h"
#include "cut_binding.h"
#include "vb_handoff.h"
#include "config.h"

#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

namespace {
void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "Failed: %s\n", what);
        std::exit(EXIT_FAILURE);
    }
}

void viewAndScheduling() {
    for (bool p : {false, true}) for (bool n : {false, true}) {
        check(dc::pausedInView(true, p, n) == dc::Wearers{p,n}, "independent switches");
        check(!dc::pausedInView(false, p, n).any(), "resuming in third person");
    }
    dc::ScanSchedule scans;
    check(!scans.take({true,true}).any(), "never scan a running solver");
    check(scans.take({true,false}) == dc::Wearers{false,true}, "NPC scan while player is busy");
    check(!scans.take({true,false}).any(), "no duplicate scan");
    check(scans.take({false,true}) == dc::Wearers{true,false}, "deferred player scan");
    scans.pending = {true,true};
    check(scans.take({false,true}) == dc::Wearers{true,false}, "player scan independent of busy NPC");
    check(scans.take({}) == dc::Wearers{false,true}, "deferred NPC scan");
    check(!scans.pending.any(), "both scans finished");
}

void cloakDetection() {
    using namespace dcp::filter;
    const std::string ignored[] = {"stormcloak"};
    check(!wornCape("Fur Boots","ArmorStormcloakBoots",7,false,ignored),"Stormcloak boots by editor ID");
    check(!wornCape("Fur Gauntlets","ArmorStormcloakGauntlets",3,false,ignored),"Stormcloak gauntlets by editor ID");
    check(!wornCape("Stormcloak Officer Boots","0_Officer_Boots",7,false,ignored),"officer boots");
    check(!wornCape("Stormcloak Officer Gauntlets","0_Officer_Gauntlets",3,false,ignored),"officer gauntlets");
    for (int slot : {0,1,2,3,4,7,8,9,11,12,13})
        check(!wornCape("Cloak faction gear","CapeBoots",slot,false,{}),"no guessing on armour slots");
    for (int slot : {-1,10,15,17,18,27,30}) {
        check(!wornCape("Stormcloak Officer","ArmorSTORMCLOAK",slot,false,ignored),"mask both item strings");
        check(wornCape("Stormcloak Officer Cloak",nullptr,slot,false,ignored),"second cloak word");
        check(wornCape(nullptr,"CloakStormcloakLinen",slot,false,ignored),"leading cloak word");
        check(wornCape("Frost","StormcloakCape",slot,false,ignored),"trailing cape word");
    }
    check(wornCape("Stormcloak",nullptr,16,true,ignored),"cloak slot with no remaining word");
    check(wornCape("Windhelm Cloak","0_Windhelm_Cloak",10,true,ignored),"cloak in tail slot");
    check(wornCape("Hunter's Folly",nullptr,10,true,ignored),"named cape in a secondary slot");
    check(!wornCape("Brown Fur Collar (for Pauldrons)",nullptr,16,true,ignored),"fur collar");
    check(!wornCape(nullptr,"0_Fur_Collar_Brown",16,true,ignored),"translated fur collar");
    check(wornCape("Cloak with Fur Collar",nullptr,16,true,ignored),"collar on cloak");
    check(!wornCape("Stormcloak Shield",nullptr,16,true,ignored),"back shield");
    check(!wornCape("Cape Tail",nullptr,10,false,ignored),"tail");
    check(wornCape("Wolf Pelt",nullptr,27,false,ignored),"shoulder pelt");
    const std::string extra[] = {"stormcloak","redcape",""};
    check(!wornCape("RedCapeRedCape","Stormcloak",17,false,extra),"custom exclusions");
    check(searchable("StormCloakCape",ignored).ends_with("cape"),"built-in cape suffix");
    check(!capeWord(searchable("StormCloak",ignored)),"built-in cuirass");
}

void layers() {
    using namespace dc::layers;
    ShapeSize hides[] = {{2864,false,hideLayer("TheHide.019")}, {2864,false,hideLayer("THEHIDE.002")},
                         {2864,false,hideLayer("TheHide.001")}, {2864,true,hideLayer("Glow.001")}};
    check(primaryShape(hides)==2,"innermost pelt after scene reorder");
    std::swap(hides[0],hides[2]);
    check(primaryShape(hides)==0,"stable original hide");
    check(hideLayer(nullptr)==~0u && hideLayer("")==~0u && hideLayer("The") == ~0u &&
          hideLayer("TheHide")==0 && hideLayer("TheHide.01Copy")==~0u, "pelt layer names");
    ShapeSize peers[] = {{350,false}, {350,false}, {42,false,0}};
    check(primaryShape(peers)==0,"preserve other ties and size preference");
    for (const char* name : {"HIMBO - Body HP","HIMBO - Body","3ba_0","CBBE","FemaleUnderwearBody:0",
                             "MaleUnderwearBody:0","MaleUnderwearFullBody:1_2","Dummy"})
        check(referenceBody(name), name);
    for (const char* name : {"3BA Cape","HIMBO Cloak","TheHide.030","FurCollar2M_0","Glow30","cape3base"})
        check(!referenceBody(name) && !collisionHelper(name), name);
    for (const char* name : {"CC_ColBackPlate","BodyCollision_2","VirtualGround","Proxy","Stabilizer"})
        check(collisionHelper(name), name);
    int p[12]{};
    const SkinBinding first{p,p+1,p+2,p+3}, layer{p+4,p+5,p+6,p+7};
    check(!first.sharesDraw(layer), "separate fur layers");
    check(first.sharesDraw({p+4,p+1,p+6,p+7}), "shared skin");
    check(first.sharesDraw({p+4,p+5,p+2,p+7}), "borrowed bone array");
    check(first.sharesDraw({p+4,p+5,p+6,p+3}), "borrowed world transforms");
    check(!SkinBinding{p,p+1,p+2,nullptr}.sharesDraw({p+4,p+5,p+6,nullptr}), "optional world transforms");
    std::array<std::uintptr_t,60> surfaces{};
    for (std::size_t n=0; n<surfaces.size(); ++n) surfaces[n]=n+1;
    const auto key = groupKey(31,surfaces);
    std::reverse(surfaces.begin(),surfaces.end());
    check(key && groupKey(31,surfaces)==key, "60-layer order-independent pelt");
    check(groupKey(32,surfaces)!=key, "same mesh on different armour");
    surfaces.back()=908;
    check(groupKey(31,surfaces)!=key, "last layer replaced");
    dc::AddedSurfaces growth;
    check(growth.pending(1,2,true,0), "five to six surfaces");
    check(growth.pending(1,3,true,450), "six to seven surfaces");
    check(growth.pending(1,4,true,900), "seven to eight surfaces");
    check(growth.pending(1,4,true,920), "readback retries during one scan");
    check(!growth.pending(1,4,true,1350), "confirmed addition");
    check(!growth.pending(1,7,false,1400), "immediate source replacement");
    check(!growth.pending(1,1,false,1450), "original surfaces restored");
}

void cutReplacement() {
    struct Draw {
        const void *vertexBuffer, *indexBuffer, *rawVertexData, *rawIndexData;
        std::uint64_t vertexDesc;
    };
    struct Part {
        Draw* buffData;
        std::uint16_t *triList, *vertexMap;
        std::uint16_t vertices, triangles, strips;
    };
    int buffers[4]{};
    std::uint16_t list[]{0,1,2,0,1,2}, map[]{4,0,1};
    Draw draw{buffers,buffers+1,buffers+2,buffers+3,32}, replacement=draw;
    Part parts[2]{{},{&draw,list,map,3,2,0}};
    const dc::cut::CutBinding binding(parts,2);
    std::uint8_t local=0;
    const auto ready=[&](std::size_t slot,std::size_t n,bool mapped=true) {
        return binding.matches(parts,2) &&
               binding.checkPiece(parts,slot,n,5,[&](auto...){ return mapped; },local);
    };
    check(ready(1,6) && local,"cut with an empty first partition");
    check(ready(1,3) && local,"cut with a shortened filler suffix");
    check(ready(1,6,false) && !local,"global indices in a mapped partition");
    check(!ready(0,3) && !ready(2,3) && !ready(1,9) && !ready(1,4),"out-of-range cut piece");
    Part copy[2]{parts[0],parts[1]};
    check(!binding.matches(parts,1) && !binding.matches(copy,2) &&
          !binding.matches(static_cast<Part*>(nullptr),2),"partition array rebuilt under one skin");
    parts[1].triangles=1;
    check(!ready(1,6),"partition shortened during the cut");
    parts[1]=copy[1];
    parts[1].buffData=nullptr;
    check(!ready(1,6),"draw missing during the cut");
    parts[1].buffData=&replacement;
    check(!ready(1,6),"draw replaced during the cut");
    parts[1]=copy[1];
    draw.indexBuffer=buffers;
    check(!ready(1,6),"index buffer replaced during the cut");
    draw=replacement;
    parts[1].triList=nullptr;
    check(!ready(1,6),"triangle list removed during the cut");
    parts[1]=copy[1];
    map[0]=5;
    check(!ready(1,6) && ready(1,6,false),"mapped vertex beyond source buffer");
    map[0]=4;
    list[0]=5;
    check(!ready(1,6) && !ready(1,6,false),"changed local and global indices out of range");
    list[0]=0;
    check(ready(1,6),"original cut still attaches");
}

void readbacks() {
    using namespace dc::vbq;
    unsigned ends = 0, polls = 0, finals = 0, releases = 0;
    auto release = [](void* src) { ++*static_cast<unsigned*>(src); };
    auto request = RequestReadback(&releases, release);
    ReadOps ops;
    ops.begin = [](void* s, std::string&) { return s; };
    ops.end = [&](void*) { ++ends; };
    ops.poll = [&](void*,bool finalTry,std::vector<std::uint8_t>&,std::string&) {
        ++polls;
        if (finalTry) ++finals;
        return ReadPoll::kPending;
    };
    check(Flush({},ops).readStarts==1, "copy started");
    for (unsigned i=0; i<ops.maxPolls; ++i)
        check(Flush({},ops).readPending==1 && request->state.load()==0,"deferred copy");
    check(Flush({},ops).readbacks==1 && request->state.load()==2 && !request->why.empty(), "bounded GPU timeout");
    check(ends==1 && polls==ops.maxPolls+1 && finals==1, "one final poll");
    request.reset();
    check(releases==1, "released source");
    request=RequestReadback(&releases,release);
    check(Flush({},ops).readStarts==1, "next copy after timeout");
    request.reset();
    check(Flush({},ops).readCancels==1 && ends==2 && releases==2, "cancel during detach");
    ops.poll = [](void*,bool,std::vector<std::uint8_t>& out,std::string&) {
        out={23}; return ReadPoll::kDone;
    };
    request=RequestReadback(&releases,release);
    Flush({},ops);
    Flush({},ops);
    check(request->state.load()==1 && request->bytes==std::vector<std::uint8_t>{23}, "next GPU copy works");
    request.reset();
    check(ends==3 && releases==3, "one release per request");
}

#ifdef DC_TEST_CONFIG
void ini(const std::filesystem::path& build,const std::filesystem::path& defaults) {
    namespace fs = std::filesystem;
    const auto saved = fs::current_path();
    const auto sample = fs::absolute(defaults);
    const auto folder = fs::absolute(build) / ("view-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    check(fs::create_directory(folder), "create isolated settings folder");
    fs::current_path(folder);
    const auto path = dcp::IniPath();
    fs::create_directories(path.parent_path());
    fs::copy_file(sample,path);
    dcp::Config c;
    check(dcp::LoadConfig(c) && c.pausePlayerFirstPerson && !c.pauseNPCFirstPerson, "shipped defaults");
    for (bool player : {false,true}) for (bool npc : {false,true}) {
        c.pausePlayerFirstPerson=player;
        c.pauseNPCFirstPerson=npc;
        check(dcp::SaveConfig(c), "save settings");
        dcp::Config loaded;
        check(dcp::LoadConfig(loaded) && loaded.pausePlayerFirstPerson==player && loaded.pauseNPCFirstPerson==npc,
              "settings round trip");
    }
    std::ofstream(path,std::ios::trunc) << "[General]\nbPlayer = 0\nbNPCs = 1\n";
    check(dcp::LoadConfig(c) && !c.player && c.npcs && c.pausePlayerFirstPerson && !c.pauseNPCFirstPerson,
          "legacy INI retains existing settings and gains view defaults");
    fs::remove(path);
    fs::remove(path.parent_path());
    fs::remove(path.parent_path().parent_path());
    fs::remove(path.parent_path().parent_path().parent_path());
    fs::current_path(saved);
    fs::remove(folder);
}
#endif
}

int main(int argc, char** argv) {
    viewAndScheduling();
    cloakDetection();
    layers();
    cutReplacement();
    readbacks();
#ifdef DC_TEST_CONFIG
    check(argc==3,"build folder and default INI required");
    ini(argv[1],argv[2]);
#endif
    std::puts("PASS: cloak detection, first-person pause, scan scheduling, pelt layers, binding changes, cut replacement and GPU readback");
}
