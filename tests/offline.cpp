// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "cloth_mesh.h"
#include "mesh_subdivide.h"
#include "fitting.h"
#include "gear_fit.h"
#include "cape_repair.h"
#include "face_contact.h"
#include "cloak_layers.h"
#include "fur_shell.h"
#include "cloak_face_contact.h"
#include "manual_fit.h"
#include "cloth_sim.h"
#include "rig_sim.h"
#include "sheet_sim.h"
#include "torso_shell.h"
#include "wet_time.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {
bool LoadDcMesh(const fs::path& path, std::vector<dc::ShapeMeshInput>& out) {
    out.clear();
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    char magic[4]{};
    f.read(magic, 4);
    if (!f || std::memcmp(magic, "DCM1", 4) != 0) return false;
    std::uint32_t nShapes = 0;
    f.read(reinterpret_cast<char*>(&nShapes), 4);
    if (!f || nShapes == 0 || nShapes > 64) return false;
    out.resize(nShapes);
    for (std::uint32_t s = 0; s < nShapes; ++s) {
        std::uint32_t hdr[3]{};
        f.read(reinterpret_cast<char*>(hdr), 12);
        const std::uint32_t nameLen = hdr[0], nv = hdr[1], ni = hdr[2];
        out[s].name.resize(nameLen);
        if (nameLen) f.read(out[s].name.data(), nameLen);
        out[s].pos.resize(nv);
        if (nv) f.read(reinterpret_cast<char*>(out[s].pos.data()), std::streamsize(nv * sizeof(dc::V3)));
        out[s].anchorWeight.resize(nv);
        if (nv) f.read(reinterpret_cast<char*>(out[s].anchorWeight.data()), std::streamsize(nv * sizeof(float)));
        out[s].indices.resize(ni);
        if (ni) f.read(reinterpret_cast<char*>(out[s].indices.data()), std::streamsize(ni * sizeof(std::uint32_t)));
        if (!f) return false;
    }
    return true;
}

std::shared_ptr<dc::TorsoShell> MakeSyntheticArmourShell(dc::M34 bonesOut[dc::TorsoShell::kBones], const dc::Capsule* testArm = nullptr) {
    dc::TorsoShellInput in{};
    const float zVals[6] = {68.0f, 76.0f, 84.0f, 92.0f, 112.0f, 120.0f};
    for (int b = 0; b < 6; ++b) {
        in.bind[b] = dc::M34{};
        in.bind[b].m[2][3] = zVals[b];
        bonesOut[b] = in.bind[b];
    }
    constexpr int segs = 32, rings = 20;
    auto radiiAt = [](float z, float& rx, float& ry) {
        if (z > 106.0f) { rx = 5.5f; ry = 5.5f; }
        else if (z > 88.0f) { rx = 12.5f; ry = 9.5f; }
        else if (z > 74.0f) { rx = 10.5f; ry = 8.5f; }
        else { rx = 11.5f; ry = 10.0f; }
    };
    for (int r = 0; r < rings; ++r) {
        const float z0 = 52.0f + float(r) * 3.4f;
        const float z1 = z0 + 3.4f;
        float rx0, ry0, rx1, ry1;
        radiiAt(z0, rx0, ry0);
        radiiAt(z1, rx1, ry1);
        for (int s = 0; s < segs; ++s) {
            const float a0 = float(s) / float(segs) * 6.2831853f;
            const float a1 = float(s + 1) / float(segs) * 6.2831853f;
            const dc::V3 p00{std::cos(a0) * rx0, std::sin(a0) * ry0, z0};
            const dc::V3 p10{std::cos(a1) * rx0, std::sin(a1) * ry0, z0};
            const dc::V3 p01{std::cos(a0) * rx1, std::sin(a0) * ry1, z1};
            const dc::V3 p11{std::cos(a1) * rx1, std::sin(a1) * ry1, z1};
            in.body.push_back({p00, p10, p11});
            in.body.push_back({p00, p11, p01});
        }
    }
    if (testArm) in.bindLimbs.push_back(*testArm);
    auto shell = std::make_shared<dc::TorsoShell>();
    dc::TorsoShellOptions opt{};
    dc::TorsoShellInfo info{};
    if (!shell->build(in, opt, info)) {
        std::cerr << "FAIL: synthetic TorsoShell build: " << info.err << "\n";
        return nullptr;
    }
    return shell;
}

bool CheckFinite(const std::vector<dc::V3>& pts, const char* label) {
    for (const auto& v : pts) {
        if (!dc::finite(v)) {
            std::cerr << "FAIL: non-finite vertex in " << label << "\n";
            return false;
        }
    }
    return true;
}

dc::SimParams ReferenceParams() {
    dc::SimParams p{};
    p.gravity = 1.0f;
    p.bendStiffness = 0.25f;
    p.damping = 1.6f;
    p.inertia = 0.88f;
    p.substeps = 12;
    return p;
}

dc::SimParams BaseParams() {
    dc::SimParams p{};
    if (const char* e = std::getenv("DC_GRAV")) p.gravity = float(std::atof(e));
    if (const char* e = std::getenv("DC_BEND")) p.bendStiffness = float(std::atof(e));
    if (const char* e = std::getenv("DC_DAMP")) p.damping = float(std::atof(e));
    if (const char* e = std::getenv("DC_INERTIA")) p.inertia = float(std::atof(e));
    if (const char* e = std::getenv("DC_MOVEWIND")) p.moveWind = float(std::atof(e));
    if (const char* e = std::getenv("DC_SUBSTEPS")) p.substeps = std::atoi(e);
    return p;
}

bool IsFurLabel(const std::string& label) {
    std::string lower = label;
    for (auto& ch : lower) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    return lower.find("fur") != std::string::npos || lower.find("pelt") != std::string::npos;
}

void ApplyFurByName(const std::string& label, dc::SimParams& p) {
    if (const char* e = std::getenv("DC_FURW")) p.furWeight = float(std::atof(e));
    if (IsFurLabel(label) && p.furWeight > 0.0f) {
        p = dc::HeavierParams(p);
        std::printf("  [%s] fur cloak: heavier (fFurWeight %.2f)\n", label.c_str(), p.furWeight);
    }
}

bool RunSuiteOnMesh(const std::string& label, const std::vector<dc::ShapeMeshInput>& shapes,
                    const std::shared_ptr<dc::TorsoShell>& shell, const dc::M34 shellBones[6]) {
    dc::ClothMesh mesh;
    dc::ClothMeshInfo minfo{};
    if (!mesh.build(shapes, minfo)) {
        std::cerr << "FAIL [" << label << "]: ClothMesh::build: " << minfo.err << "\n";
        return false;
    }
    std::printf("  [%s] proxy=%u verts, %u tris (pinned=%u, free=%u), struct=%u, bend=%u, dblSided=%d, shapes=%zu, H=%.1f\n",
                label.c_str(), minfo.proxyVerts, minfo.proxyTris, minfo.pinnedProxy, minfo.freeProxy,
                minfo.structEdges, minfo.bendEdges, int(minfo.doubleSidedCollapsed), shapes.size(), minfo.height);

    dc::ClothSim sim;
    if (!sim.init(&mesh)) {
        std::cerr << "FAIL [" << label << "]: ClothSim::init\n";
        return false;
    }

    dc::SimParams p = BaseParams();
    ApplyFurByName(label, p);
    dc::FrameInput in{};
    in.spine2World = dc::M34{};

    if (mesh.zMax < 80.0f) in.spine2World.m[2][3] = 114.0f - mesh.zMax;
    in.hasShell = true;
    in.shell = shell;
    for (int b = 0; b < 6; ++b) in.shellBones[b] = shellBones[b];

    sim.reset(in.spine2World);
    dc::StepStats st{};
    float sumMs = 0.0f;
    for (int f = 0; f < 180; ++f) {
        in.simTime = float(f) / 60.0f;
        sim.step(1.0f / 60.0f, in, p, st);
        if (f >= 30 && f < 90) sumMs += st.stepMs;
    }
    if (!CheckFinite(sim.worldPos(), label.c_str())) return false;
    if (st.maxStretch > 1.25f) {
        std::cerr << "FAIL [" << label << "]: excessive stretch at rest: " << st.maxStretch << "\n";
        return false;
    }
    float maxRestSpd = 0.0f;
    std::size_t maxV = 0;
    for (std::size_t i = 0; i < mesh.freeWeight.size(); ++i) {
        if (mesh.freeWeight[i] > 0.0f) {
            const float sp = dc::len(sim.bodyVel()[i]);
            if (sp > maxRestSpd) { maxRestSpd = sp; maxV = i; }
        }
    }
    if (maxRestSpd > 6.0f) {
        const auto& vp = sim.worldPos()[maxV];
        const auto& vv = sim.bodyVel()[maxV];
        std::cerr << "FAIL [" << label << "]: indoor rest did not settle quietly (maxSpd=" << maxRestSpd
                  << " u/s at v=" << maxV << " fw=" << mesh.freeWeight[maxV]
                  << " drop=" << mesh.dropFrac[maxV]
                  << " pos=(" << vp.x << "," << vp.y << "," << vp.z << ")"
                  << " vel=(" << vv.x << "," << vv.y << "," << vv.z << "))\n";
        return false;
    }

    float restY = 0.0f;
    int freeN = 0;
    for (std::size_t i = 0; i < mesh.freeWeight.size(); ++i) {
        if (mesh.freeWeight[i] > 0.5f) { restY += sim.worldPos()[i].y; ++freeN; }
    }
    restY /= float(std::max(freeN, 1));

    float walkY = 0.0f;
    float maxWalkSpd = 0.0f;
    for (int f = 0; f < 40; ++f) {
        const float dtVar = (f & 1) ? 0.025f : 0.008f;
        walkY += 140.0f * dtVar;
        in.spine2World.m[1][3] = walkY;
        for (int b = 0; b < 6; ++b) in.shellBones[b].m[1][3] = walkY;
        in.simTime += dtVar;
        sim.step(dtVar, in, p, st);
        for (std::size_t i = 0; i < mesh.freeWeight.size(); ++i) {
            if (mesh.freeWeight[i] > 0.0f) maxWalkSpd = std::max(maxWalkSpd, dc::len(sim.bodyVel()[i]));
        }
        if (!CheckFinite(sim.worldPos(), label.c_str()) || st.maxStretch > 1.25f) {
            std::cerr << "FAIL [" << label << "]: variable-dt walk unstable (stretch=" << st.maxStretch << ")\n";
            return false;
        }
    }
    if (maxWalkSpd > 380.0f) {
        std::cerr << "FAIL [" << label << "]: variable-dt walk velocity spike (maxSpd=" << maxWalkSpd << ")\n";
        return false;
    }
    in.spine2World.m[1][3] = 0.0f;
    for (int b = 0; b < 6; ++b) in.shellBones[b].m[1][3] = 0.0f;
    sim.reset(in.spine2World);
    for (int f = 0; f < 30; ++f) { in.simTime += 1.0f / 60.0f; sim.step(1.0f / 60.0f, in, p, st); }

    in.windWorld = {0.0f, -240.0f, 0.0f};
    for (int f = 0; f < 60; ++f) {
        in.simTime = 1.0f + float(f) / 60.0f;
        sim.step(1.0f / 60.0f, in, p, st);
    }
    if (!CheckFinite(sim.worldPos(), label.c_str())) return false;
    float dryWindY = 0.0f;
    for (std::size_t i = 0; i < mesh.freeWeight.size(); ++i) {
        if (mesh.freeWeight[i] > 0.5f) dryWindY += sim.worldPos()[i].y;
    }
    dryWindY /= float(std::max(freeN, 1));

    const float minBillow = (mesh.height > 70.0f ? 2.5f : 1.0f) * (p.furWeight > 0.0f && IsFurLabel(label) ? 0.5f : 1.0f);
    if (!(dryWindY < restY - minBillow)) {
        std::cerr << "FAIL [" << label << "]: dry wind did not billow cape (restY=" << restY << " dryWindY=" << dryWindY << ")\n";
        return false;
    }

    in.wetness = 1.0f;
    for (int f = 0; f < 90; ++f) {
        in.simTime = 2.0f + float(f) / 60.0f;
        sim.step(1.0f / 60.0f, in, p, st);
    }
    if (!CheckFinite(sim.worldPos(), label.c_str())) return false;
    float wetWindY = 0.0f;
    for (std::size_t i = 0; i < mesh.freeWeight.size(); ++i) {
        if (mesh.freeWeight[i] > 0.5f) wetWindY += sim.worldPos()[i].y;
    }
    wetWindY /= float(std::max(freeN, 1));

    const bool tinyBillow = p.furWeight > 0.0f && IsFurLabel(label) && (restY - dryWindY) < 1.0f;
    if (!tinyBillow && !((restY - wetWindY) < 0.85f * (restY - dryWindY))) {
        std::cerr << "FAIL [" << label << "]: wet cape did not resist wind vs dry (dryWindY=" << dryWindY << " wetWindY=" << wetWindY << ")\n";
        return false;
    }

    in.wetness = 0.0f;
    in.windWorld = {0.0f, -260.0f, 0.0f};
    in.outerGearCount = 1;
    in.outerGear[0].c = {0.0f, -19.5f, 88.0f};
    in.outerGear[0].ax[0] = {1, 0, 0};
    in.outerGear[0].ax[1] = {0, 1, 0};
    in.outerGear[0].ax[2] = {0, 0, 1};
    in.outerGear[0].half = {8.0f, 4.0f, 12.0f};
    in.outerGear[0].isBackpack = true;
    in.outerGear[0].tag = 47;
    for (int f = 0; f < 60; ++f) {
        in.simTime = 3.5f + float(f) / 60.0f;
        sim.step(1.0f / 60.0f, in, p, st);
    }
    const std::uint32_t sandwichedCount = st.sandwichedVerts;
    int pokedOut = 0;
    for (std::size_t i = 0; i < mesh.freeWeight.size(); ++i) {
        if (mesh.freeWeight[i] == 0.0f) continue;
        const dc::V3& v = sim.worldPos()[i];

        if (std::fabs(v.x) < 6.0f && std::fabs(v.z - 88.0f) < 10.0f) {
            if (v.y < -17.5f) ++pokedOut;
        }
    }
    if (pokedOut > 0) {
        std::cerr << "FAIL [" << label << "]: " << pokedOut << " vertices poked through backpack!\n";
        return false;
    }

    in.outerGear[0].c = {0.0f, -13.0f, 88.0f};
    sim.step(1.0f / 60.0f, in, p, st);
    const float tightClear = st.clearanceCount ? st.clearances[0].neededOutward : 0.0f;
    if (st.clearanceCount != 1 || !(tightClear > 0.3f)) {
        std::cerr << "FAIL [" << label << "]: tight backpack clearance not detected (needed=" << tightClear << ")\n";
        return false;
    }

    in.outerGearCount = 3;
    const dc::V3 bowPts[3] = {{6.0f, -12.0f, 96.0f}, {0.0f, -10.0f, 80.0f}, {-6.0f, -12.0f, 64.0f}};
    for (int s = 0; s < 3; ++s) {
        in.outerGear[s].isBackpack = false;
        in.outerGear[s].c = bowPts[s];
        in.outerGear[s].ax[0] = {1, 0, 0};
        in.outerGear[s].ax[1] = {0, 1, 0};
        in.outerGear[s].ax[2] = {0, 0, 1};
        in.outerGear[s].half = {4.5f, 3.5f, 9.0f};
        in.outerGear[s].tag = 99;
    }
    for (int f = 0; f < 60; ++f) {
        in.simTime += 1.0f / 60.0f;
        sim.step(1.0f / 60.0f, in, p, st);
    }
    int frontTrapped = 0;
    for (std::size_t i = 0; i < mesh.freeWeight.size(); ++i) {
        if (mesh.freeWeight[i] > 0.0f && mesh.restPos[i].y < -2.5f && sim.worldPos()[i].y > 0.5f) {
            ++frontTrapped;
        }
    }

    if (frontTrapped > 0 || st.maxStretch > 1.35f) {
        std::cerr << "FAIL [" << label << "]: 3-slice bow pushed " << frontTrapped
                  << " verts to front chest (maxStretch=" << st.maxStretch << ")\n";
        return false;
    }

    in.outerGearCount = 0;
    in.windWorld = {};
    for (int f = 0; f < 120; ++f) { in.simTime += 1.0f / 60.0f; sim.step(1.0f / 60.0f, in, p, st); }
    in.spine2World.m[0][3] = 5000.0f;
    for (int b = 0; b < 6; ++b) in.shellBones[b].m[0][3] = 5000.0f;

    const std::vector<dc::V3> beforeTp = sim.bodyPos();
    sim.step(1.0f / 60.0f, in, p, st);
    float tpMove = 0.0f;
    for (std::size_t i = 0; i < beforeTp.size(); ++i) tpMove = std::max(tpMove, dc::len(sim.bodyPos()[i] - beforeTp[i]));
    for (int f = 0; f < 30; ++f) sim.step(1.0f / 60.0f, in, p, st);
    if (tpMove > 0.5f) {
        std::cerr << "FAIL [" << label << "]: teleport moved the cloth " << tpMove << " units in body space\n";
        return false;
    }
    if (!CheckFinite(sim.worldPos(), label.c_str()) || st.maxStretch > 1.2f) {
        std::cerr << "FAIL [" << label << "]: teleport caused instability (stretch=" << st.maxStretch << ")\n";
        return false;
    }

    std::vector<dc::V3> lpos, lnorm, spos, snorm, stan;
    sim.writeLocal(in.spine2World, 100.0f, p, lpos, lnorm);
    for (std::size_t si = 0; si < shapes.size(); ++si) {
        mesh.reconstructShape(si, lpos, lnorm, spos, snorm, stan);
        if (spos.size() != shapes[si].pos.size() || !CheckFinite(spos, shapes[si].name.c_str()) ||
            !CheckFinite(snorm, shapes[si].name.c_str())) {
            return false;
        }
    }

    std::printf("  [%s] PASS | avg=%.3f ms/step | restSpd=%.2f walkMaxSpd=%.0f | restY=%.1f dryWindY=%.1f wetWindY=%.1f | sandwiched=%u | tightClearance=%.2f\n",
                label.c_str(), sumMs / 60.0f, maxRestSpd, maxWalkSpd, restY, dryWindY, wetWindY, sandwichedCount, tightClear);
    return true;
}

struct MotionResult {
    float rms = 0.0f;
    float peak = 0.0f;
    float maxStretch = 1.0f;
    float avgMs = 0.0f;
    float sweepY = 0.0f;
    bool finite = true;
};

dc::M34 BodyTransform(const dc::V3& pos, float yaw, float roll) {
    const float cy = std::cos(yaw), sy = std::sin(yaw), cr = std::cos(roll), sr = std::sin(roll);
    dc::M34 yawM{}, rollM{};
    yawM.m[0][0] = cy; yawM.m[0][1] = -sy; yawM.m[1][0] = sy; yawM.m[1][1] = cy;
    rollM.m[0][0] = cr; rollM.m[0][2] = sr; rollM.m[2][0] = -sr; rollM.m[2][2] = cr;
    dc::M34 r = yawM.mul(rollM);
    r.m[0][3] = pos.x; r.m[1][3] = pos.y; r.m[2][3] = pos.z;
    return r;
}

enum class Motion { Idle, Run, RunSway, Sprint, TurnStop, StartStop, Jump };

MotionResult RunMotion(const dc::ClothMesh& mesh, const std::shared_ptr<dc::TorsoShell>& shell,
                       const dc::M34 shellBones[6], Motion kind, bool evenFrames) {
    MotionResult res{};
    dc::ClothSim sim;
    sim.init(&mesh);
    dc::SimParams p = BaseParams();
    dc::FrameInput in{};
    dc::M34 base{};
    if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;
    in.hasShell = true;
    in.shell = shell;

    std::uint32_t rng = 0x1234567u;
    auto rnd = [&]() {
        rng = rng * 1664525u + 1013904223u;
        return float((rng >> 8) & 0xFFFFu) / 65535.0f;
    };
    auto pose = [&](float t, dc::V3& pos, float& yaw, float& roll) {
        pos = {};
        yaw = 0.0f;
        roll = 0.0f;
        const float speed = kind == Motion::Sprint ? 520.0f : 370.0f;
        switch (kind) {
        case Motion::Idle:
            pos.z = 0.25f * std::sin(t * 1.6f);
            break;
        case Motion::Run:
        case Motion::Sprint:
            pos.y = speed * t;
            break;
        case Motion::RunSway:
            pos.y = speed * t;
            pos.z = 1.4f * std::sin(t * 2.0f * 6.2831853f * 1.4f);
            yaw = 0.07f * std::sin(t * 6.2831853f * 1.4f);
            roll = 0.035f * std::sin(t * 6.2831853f * 1.4f + 1.0f);
            break;
        case Motion::TurnStop: {
            const float tt = std::clamp((t - 1.0f) / 0.35f, 0.0f, 1.0f);
            yaw = 3.14159f * tt * tt * (3.0f - 2.0f * tt);
            break;
        }
        case Motion::StartStop: {
            auto ramp = [](float x) { x = std::clamp(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); };
            const float a = 0.15f;
            auto dist = [&](float tt) {
                float d = 0.0f;
                const int n = 200;
                for (int i = 0; i < n; ++i) {
                    const float s = tt * (float(i) + 0.5f) / float(n);
                    d += speed * ramp((s - 1.0f) / a) * (1.0f - ramp((s - 2.5f) / a)) * (tt / float(n));
                }
                return d;
            };
            pos.y = dist(t);
            break;
        }
        case Motion::Jump: {
            pos.y = speed * t;
            const float tj = t - 1.5f;
            if (tj > 0.0f && tj < 0.72f) pos.z = 250.0f * tj - 0.5f * 686.0f * tj * tj;
            break;
        }
        }
    };

    auto setPose = [&](float t) {
        dc::V3 pos;
        float yaw, roll;
        pose(t, pos, yaw, roll);
        const dc::M34 body = BodyTransform(pos, yaw, roll);
        in.spine2World = body.mul(base);
        for (int b = 0; b < 6; ++b) in.shellBones[b] = body.mul(shellBones[b]);

        in.rootWorld = kind == Motion::RunSway ? BodyTransform({0.0f, pos.y, 0.0f}, 0.0f, 0.0f) : body;
        in.hasRoot = true;
    };

    setPose(0.0f);
    sim.reset(in.spine2World);

    std::vector<dc::V3> l0, l1, l2, nrm;
    dc::StepStats st{};
    float poseT = 0.0f;
    double sum2 = 0.0;
    std::size_t cnt = 0;
    float msSum = 0.0f;
    const int frames = 300;
    const int measureFrom = kind == Motion::TurnStop || kind == Motion::StartStop || kind == Motion::Jump ? 30 : 120;
    for (int f = 0; f < frames; ++f) {
        float dt = 1.0f / 60.0f;
        if (!evenFrames) {
            dt *= 0.65f + 0.7f * rnd();
            if ((f % 37) == 36) dt = 0.045f;
        }
        setPose(poseT);
        in.simTime = poseT;
        sim.step(dt, in, p, st);
        poseT += dt;
        msSum += st.stepMs;
        res.maxStretch = std::max(res.maxStretch, st.maxStretch);
        l0.swap(l1);
        l1.swap(l2);
        sim.writeLocal(in.spine2World, 0.0f, p, l2, nrm);
        if (f >= measureFrom && l0.size() == l2.size() && l1.size() == l2.size()) {
            for (std::size_t i = 0; i < l2.size(); ++i) {
                if (mesh.freeWeight[i] < 0.5f) continue;
                if (!dc::finite(l2[i])) { res.finite = false; continue; }
                const dc::V3 dd = l2[i] - l1[i] * 2.0f + l0[i];
                const float d2 = dc::len2(dd);
                sum2 += d2;
                ++cnt;
                res.peak = std::max(res.peak, std::sqrt(d2));
            }
        }
    }
    if (std::getenv("DC_DEBUG")) {
        float worst = 0.0f; const dc::EdgeConstraint* we = nullptr;
        for (const auto& e : mesh.structEdges) {
            const float r = dc::len(sim.bodyPos()[e.b] - sim.bodyPos()[e.a]) / e.restLen;
            if (r > worst) { worst = r; we = &e; }
        }
        if (we) std::printf("    worst edge %.3f restLen=%.2f fw=(%.2f,%.2f) drop=(%.2f,%.2f) collar=%.3f free=%.3f\n", worst, we->restLen,
                            mesh.freeWeight[we->a], mesh.freeWeight[we->b], mesh.dropFrac[we->a], mesh.dropFrac[we->b],
                            st.maxStretchCollar, st.maxStretch);
    }
    res.rms = cnt ? float(std::sqrt(sum2 / double(cnt))) : 0.0f;
    res.avgMs = msSum / float(frames);
    float sy = 0.0f;
    int n = 0;
    for (std::size_t i = 0; i < l2.size(); ++i) {
        if (mesh.freeWeight[i] > 0.5f) { sy += l2[i].y; ++n; }
    }
    res.sweepY = n ? sy / float(n) : 0.0f;
    return res;
}

bool RunMotionBench(const std::string& label, const std::vector<dc::ShapeMeshInput>& shapes,
                    const std::shared_ptr<dc::TorsoShell>& shell, const dc::M34 shellBones[6]) {
    dc::ClothMesh mesh;
    dc::ClothMeshInfo minfo{};
    if (!mesh.build(shapes, minfo)) return false;

    struct Case { Motion m; const char* name; bool steady; float rmsLimit; float peakLimit; };
    const Case cases[] = {
        {Motion::Idle, "idle", true, 0.02f, 0.25f},
        {Motion::Run, "run 370", true, 0.03f, 0.40f},
        {Motion::Sprint, "sprint 520", true, 0.04f, 0.50f},
        {Motion::RunSway, "run + spine sway", true, 0.12f, 1.00f},
        {Motion::TurnStop, "180 turn", false, 0.15f, 2.00f},
        {Motion::StartStop, "start/stop", false, 0.20f, 4.00f},
        {Motion::Jump, "run + jump", false, 0.08f, 1.00f},
    };
    bool ok = true;
    for (const auto& c : cases) {
        const MotionResult even = RunMotion(mesh, shell, shellBones, c.m, true);
        const MotionResult uneven = RunMotion(mesh, shell, shellBones, c.m, false);
        const MotionResult& judged = c.steady ? uneven : even;

        const bool sway = c.m == Motion::RunSway;
        const bool quiet = sway ? (uneven.rms <= even.rms * 1.6f + 0.05f && uneven.peak <= even.peak * 2.0f + 0.6f && even.rms <= 0.6f)
                                : (judged.rms <= c.rmsLimit && judged.peak <= c.peakLimit);
        const bool pass = uneven.finite && even.finite && quiet &&
                          uneven.maxStretch < 1.30f && even.maxStretch < 1.30f;
        std::printf("  [%s] motion %-17s even rms=%.3f peak=%.2f | uneven rms=%.3f peak=%.2f stretch=%.3f trailY=%.1f %.2f ms  %s\n",
                    label.c_str(), c.name, even.rms, even.peak, uneven.rms, uneven.peak, uneven.maxStretch,
                    uneven.sweepY, uneven.avgMs, pass ? "ok" : "FAIL");
        ok &= pass;
    }
    return ok;
}

bool RunLegArmourCheck() {
    const dc::V3 a{6.6f, 0.0f, 68.9f}, b{6.6f, 0.0f, 38.9f};
    std::vector<dc::V3> pts;
    for (int k = 0; k < 40; ++k) {
        const float z = 40.0f + 0.7f * float(k);
        for (int j = 0; j < 12; ++j) {
            const float ang = 6.2831853f * float(j) / 12.0f;
            const bool behind = std::sin(ang) < -0.2f;
            const float r = behind ? 10.5f : 6.5f;
            pts.push_back({a.x + r * std::cos(ang), r * std::sin(ang), z});
        }
    }
    const float r = dc::LegArmourRadius(a, b, pts);
    const float none = dc::LegArmourRadius(a, b, {});
    const bool pass = std::fabs(r - 10.5f) < 0.6f && none == 0.0f;
    std::printf("  [legs] armour behind a thigh: measured %.2f (skirt 10.5), nothing worn %.2f  %s\n", r, none, pass ? "ok" : "FAIL");
    return pass;
}

bool RunRigBench() {
    std::vector<dc::V3> rest;
    std::vector<int> par;
    for (int c = 0; c < 3; ++c) {
        for (int k = 0; k < 9; ++k) {
            rest.push_back({(float(c) - 1.0f) * (11.0f + 1.2f * float(k)), -8.0f - 0.9f * float(k), 14.0f - 10.5f * float(k)});
            par.push_back(k == 0 ? -1 : int(rest.size()) - 2);
        }
    }
    dc::M34 base{};
    base.m[2][3] = 108.0f;
    dc::SimParams p = BaseParams();
    bool ok = true;

    struct Case { const char* name; Motion kind; float speed; };
    const Case cases[] = {{"stand", Motion::Idle, 0.0f},        {"run", Motion::Run, 370.0f},
                          {"run + spine sway", Motion::RunSway, 370.0f}, {"sprint", Motion::Sprint, 600.0f},
                          {"turn 180 + stop", Motion::TurnStop, 0.0f},   {"start / stop", Motion::StartStop, 370.0f},
                          {"jump", Motion::Jump, 370.0f}};
    for (int hier = 0; hier < 2; ++hier) {
        for (const Case& c : cases) {
            float res[2][5] = {};
            for (int uneven = 0; uneven < 2; ++uneven) {
                dc::RigSim sim;
                if (!sim.init(rest, hier ? par : std::vector<int>{})) {
                    std::printf("  [rig] init FAILED\n");
                    return false;
                }
                dc::FrameInput in;
                dc::Plane ground;
                ground.n = {0, 0, 1};
                in.planes.push_back(ground);
                std::uint32_t rng = 99u;
                auto rnd = [&]() {
                    rng = rng * 1664525u + 1013904223u;
                    return float((rng >> 8) & 0xFFFFu) / 65535.0f;
                };
                auto ramp = [](float x) { x = std::clamp(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); };
                float travel = 0.0f, t = 0.0f;
                std::vector<dc::V3> prevShown, prevVel;
                std::vector<dc::M34> pose;
                dc::StepStats st{};
                float maxStretch = 1.0f, trail = 0.0f, jerk = 0.0f, endOff = 0.0f, ms = 0.0f, swing = 0.0f;
                const int frames = 420;
                for (int f = 0; f < frames; ++f) {
                    float dt = 1.0f / 60.0f;
                    if (uneven) {
                        dt *= 0.65f + 0.7f * rnd();
                        if ((f % 37) == 36) dt = 0.045f;
                    }
                    const float moving = c.kind == Motion::StartStop ? ramp((t - 1.0f) / 0.15f) * (1.0f - ramp((t - 2.5f) / 0.15f))
                                                                     : ramp(t / 0.3f) * (1.0f - ramp((t - 4.7f) / 0.3f));
                    travel += c.speed * moving * dt;
                    dc::V3 pos{0.0f, travel, 0.0f};
                    float yaw = 0.0f, roll = 0.0f;
                    if (c.kind == Motion::RunSway) {
                        pos.z = 1.4f * moving * std::sin(t * 2.0f * 6.2831853f * 1.4f);
                        yaw = 0.07f * moving * std::sin(t * 6.2831853f * 1.4f);
                        roll = 0.035f * moving * std::sin(t * 6.2831853f * 1.4f + 1.0f);
                    } else if (c.kind == Motion::TurnStop) {
                        yaw = 3.14159f * ramp((t - 1.0f) / 0.35f);
                    } else if (c.kind == Motion::Jump) {
                        const float tj = t - 1.5f;
                        if (tj > 0.0f && tj < 0.72f) pos.z = 250.0f * tj - 0.5f * 686.0f * tj * tj;
                    }
                    const dc::M34 body = BodyTransform(pos, yaw, roll);
                    in.spine2World = body.mul(base);
                    in.rootWorld = c.kind == Motion::RunSway ? BodyTransform({0.0f, pos.y, 0.0f}, 0.0f, 0.0f) : body;
                    in.hasRoot = true;
                    in.simTime = t;
                    in.planes[0].p = {pos.x, pos.y, 0.0f};
                    sim.step(dt, in, p, st);
                    t += dt;
                    ms += st.stepMs;
                    maxStretch = std::max(maxStretch, st.maxStretch);
                    sim.pose(pose);
                    std::vector<dc::V3> shown(rest.size()), vel(rest.size());
                    for (std::size_t i = 0; i < rest.size(); ++i) {
                        shown[i] = pose[i].point(rest[i]);
                        if (!dc::finite(shown[i])) ok = false;
                        if (!prevShown.empty()) vel[i] = (shown[i] - prevShown[i]) * (1.0f / dt);

                        if (!prevVel.empty() && f > 3) jerk = std::max(jerk, dc::len(vel[i] - prevVel[i]));
                        swing = std::max(swing, dc::len(shown[i] - rest[i]));
                        if (t > 2.0f && t < 4.5f) trail = std::max(trail, rest[i].y - shown[i].y);
                    }
                    prevShown = shown;
                    prevVel = vel;
                }

                dc::RigSim calm;
                calm.init(rest, hier ? par : std::vector<int>{});
                dc::FrameInput ci;
                ci.spine2World = base;
                ci.rootWorld = dc::M34{};
                ci.hasRoot = true;
                for (int f = 0; f < 420; ++f) calm.step(1.0f / 60.0f, ci, p, st);
                for (std::size_t i = 0; i < rest.size(); ++i) {
                    endOff = std::max(endOff, dc::len(sim.positions()[i] - calm.positions()[i]));
                }
                res[uneven][0] = maxStretch;
                res[uneven][1] = jerk;
                res[uneven][2] = endOff;
                res[uneven][3] = trail;
                res[uneven][4] = ms / float(frames);
                (void)swing;
            }
            const bool moves = c.kind == Motion::Idle || c.kind == Motion::TurnStop || res[1][3] > 4.0f;
            const bool pass = res[0][0] < 1.05f && res[1][0] < 1.05f && res[0][2] < 20.0f && res[1][2] < 20.0f &&
                              res[1][1] < std::max(2.0f * res[0][1], 60.0f) && res[1][4] < 0.2f && moves;
            std::printf("  [rig %s] %-17s stretch %.3f/%.3f  jolt %.1f/%.1f u/s  rest error %.2f/%.2f  trail %.1f  %.4f ms  %s\n",
                        hier ? "chains" : "found ", c.name, res[0][0], res[1][0], res[0][1], res[1][1], res[0][2], res[1][2],
                        res[1][3], res[1][4], pass ? "ok" : "FAIL");
            ok &= pass;
        }
    }
    return ok;
}

bool RunLandingCheck() {
    std::vector<dc::V3> rest;
    std::vector<int> par;
    for (int c = 0; c < 3; ++c) {
        for (int k = 0; k < 9; ++k) {
            rest.push_back({(float(c) - 1.0f) * (11.0f + 1.2f * float(k)), -8.0f - 0.9f * float(k), 14.0f - 10.5f * float(k)});
            par.push_back(k == 0 ? -1 : int(rest.size()) - 2);
        }
    }
    dc::M34 base{};
    base.m[2][3] = 108.0f;
    const dc::SimParams p = BaseParams();
    bool ok = true;
    for (int fps : {60, 120, 40}) {
        dc::RigSim sim;
        if (!sim.init(rest, par)) return false;
        dc::FrameInput in;
        dc::Plane ground;
        ground.n = {0, 0, 1};
        in.planes.push_back(ground);
        in.hasRoot = true;
        dc::StepStats st{};
        std::vector<dc::M34> pose;
        std::vector<dc::V3> last(rest.size()), vel(rest.size());
        const float dt = 1.0f / float(fps), rise = 376.0f, fall = 930.0f, up = 1.0f, down = up + 2.0f * rise / fall;
        float jolt = 0.0f, high = 0.0f, end = 0.0f, stretch = 1.0f;
        for (int f = 0; float(f) * dt < down + 1.5f; ++f) {
            const float t = float(f) * dt, tj = t - up, tl = t - down;
            in.inAir = tj > 0.0f && tl < 0.0f;
            dc::V3 pos{0.0f, 0.0f, in.inAir ? tj * (rise - 0.5f * fall * tj) : 0.0f};
            in.rootWorld = BodyTransform(pos, 0.0f, 0.0f);
            if (tl > 0.0f) pos.z -= 24.0f * std::sin(std::min(tl / 0.6f, 1.0f) * 3.14159f);
            in.spine2World = BodyTransform(pos, 0.0f, 0.0f).mul(base);
            in.simTime = t;
            sim.step(dt, in, p, st);
            stretch = std::max(stretch, st.maxStretch);
            sim.pose(pose);
            for (std::size_t i = 0; i < rest.size(); ++i) {
                const dc::V3 at = pose[i].point(rest[i]);
                if (!dc::finite(at)) return false;
                const dc::V3 v = (at - last[i]) * (f ? 1.0f / dt : 0.0f);
                if (tl > 2.0f * dt && f > 2) jolt = std::max(jolt, dc::len(v - vel[i]) / dt);
                last[i] = at;
                vel[i] = v;
            }
            const float hem = last[8].z - last[0].z;
            if (tl > -dt && tl <= 0.0f) high = hem;
            end = hem;
        }
        const bool pass = jolt < 9500.0f && stretch < 1.05f && high > -75.0f && end < -80.0f;
        std::printf("  [landing] %3d fps  hem %.0f at touchdown, %.0f at the end  hardest pull %.0f u/s2  stretch %.3f  %s\n",
                    fps, high, end, jolt, stretch, pass ? "ok" : "FAIL");
        ok &= pass;
    }
    return ok;
}

bool RunSheetBench(const std::string& labelIn, const std::vector<dc::ShapeMeshInput>& shapes,
                   const std::shared_ptr<dc::TorsoShell>& shell, const dc::M34 shellBones[6], bool reference) {
    const std::string label = labelIn + (reference ? " @1.3 settings" : "");
    dc::ClothMesh mesh;
    dc::ClothMeshInfo minfo;
    if (!mesh.build(shapes, minfo)) return false;
    dc::SheetSim sim;
    if (!sim.init(&mesh)) {
        std::printf("  [%s] sheet: not laid (thickness %.2f)\n", label.c_str(), sim.thickness());
        return sim.thickness() > 5.0f;
    }
    dc::M34 base{};
    if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;
    dc::SimParams p = reference ? ReferenceParams() : BaseParams();
    dc::FrameInput in;
    in.shell = shell;
    in.hasShell = shell != nullptr && std::getenv("DC_NOSHELL") == nullptr;
    dc::Plane ground;
    ground.n = {0, 0, 1};
    in.planes.push_back(ground);
    auto ramp = [](float x) { x = std::clamp(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); };
    std::uint32_t rng = 7u;
    auto rnd = [&]() {
        rng = rng * 1664525u + 1013904223u;
        return float((rng >> 8) & 0xFFFFu) / 65535.0f;
    };
    float t = 0.0f, travel = 0.0f, maxStretch = 1.0f, minStretch = 1.0f, trail = 0.0f, ms = 0.0f, jolt = 0.0f, endMove = 0.0f;
    bool finiteAll = true;
    std::vector<dc::V3> prev, prevVel, atStop;
    dc::StepStats st{};
    const int frames = 480;
    for (int f = 0; f < frames; ++f) {
        float dt = (1.0f / 60.0f) * (0.65f + 0.7f * rnd());
        if ((f % 37) == 36) dt = 0.045f;
        const float moving = ramp(t / 0.3f) * (1.0f - ramp((t - 4.0f) / 0.3f));
        travel += 370.0f * moving * dt;
        const float yaw = 0.5f * ramp((t - 2.0f) / 0.4f) * moving;
        const dc::M34 body = BodyTransform({0.0f, travel, 0.0f}, yaw, 0.0f);
        in.spine2World = body.mul(base);
        for (int b = 0; b < 6; ++b) in.shellBones[b] = body.mul(shellBones[b]);
        in.rootWorld = body;
        in.hasRoot = true;
        in.simTime = t;
        in.planes[0].p = {0.0f, travel, 0.0f};
        sim.step(dt, in, p, st);
        t += dt;
        ms += st.stepMs;
        {
            static std::vector<dc::V3> gPrev, gPrevVel;
            static float gJolt = 0.0f, gSt = 1.0f;
            const auto& g = sim.grid().positions();
            if (f == 0) { gPrev.clear(); gPrevVel.clear(); gJolt = 0.0f; gSt = 1.0f; }
            std::vector<dc::V3> gv(g.size());
            for (std::size_t i = 0; i < g.size(); ++i) {
                if (gPrev.size() == g.size()) gv[i] = (g[i] - gPrev[i]) * (1.0f / dt);
                if (gPrevVel.size() == g.size() && f > 3) gJolt = std::max(gJolt, dc::len(gv[i] - gPrevVel[i]));
            }
            gSt = std::max(gSt, st.maxStretch);
            gPrev = g; gPrevVel = gv;
            if (f == frames - 1 && std::getenv("DC_DEBUG")) std::printf("    grid: jolt %.0f u/s, link stretch %.3f, gear %u limb %u ground %u\n", gJolt, gSt, st.sandwichedVerts, st.limbVerts, st.groundVerts);
        }
        if (std::getenv("DC_TRACE") && (f % 30) == 0) {
            const auto& g = sim.grid().positions();
            const auto& gr = sim.grid().restPositions();
            const std::size_t c = sim.cols() / 2;
            std::printf("    t=%.2f mid column (y,z off rest):", t);
            for (std::size_t r = 1; r < sim.rows(); r += 3) std::printf(" r%zu(%.1f %.1f %.1f)", r, g[r*sim.cols()+c].x - gr[r*sim.cols()+c].x, g[r*sim.cols()+c].y - gr[r*sim.cols()+c].y, g[r*sim.cols()+c].z - gr[r*sim.cols()+c].z);
            std::printf("\n");
        }
        const auto& x = sim.positions();
        std::vector<dc::V3> vel(x.size());
        for (std::size_t i = 0; i < x.size(); ++i) {
            if (!dc::finite(x[i])) finiteAll = false;
            if (mesh.freeWeight[i] <= 0.0f) continue;
            if (!prev.empty()) vel[i] = (x[i] - prev[i]) * (1.0f / dt);
            if (!prevVel.empty() && f > 3) jolt = std::max(jolt, dc::len(vel[i] - prevVel[i]));
            if (t > 1.5f && t < 3.8f) trail = std::max(trail, mesh.restPos[i].y - x[i].y);
        }
        for (const auto& e : mesh.structEdges) {
            if (mesh.freeWeight[e.a] < 1.0f || mesh.freeWeight[e.b] < 1.0f || e.restLen < 0.5f) continue;
            const float r = dc::len(x[e.a] - x[e.b]) / e.restLen;
            if ((r < minStretch - 1e-4f || r > maxStretch + 0.2f) && std::getenv("DC_DEBUG2")) {
                const auto& g = sim.grid().positions();
                const auto& gr = sim.grid().restPositions();
                std::printf("    t=%.2f edge %u-%u r=%.2f rest a(%.1f %.1f %.1f) b(%.1f %.1f %.1f) now a(%.1f %.1f %.1f) b(%.1f %.1f %.1f)\n", t, e.a, e.b, r,
                            mesh.restPos[e.a].x, mesh.restPos[e.a].y, mesh.restPos[e.a].z, mesh.restPos[e.b].x, mesh.restPos[e.b].y, mesh.restPos[e.b].z,
                            x[e.a].x, x[e.a].y, x[e.a].z, x[e.b].x, x[e.b].y, x[e.b].z);
                const std::size_t last = g.size() - sim.cols();
                for (std::size_t k = 0; k < sim.cols(); ++k) std::printf("      hem node %zu rest(%.1f %.1f %.1f) now(%.1f %.1f %.1f)\n", k, gr[last+k].x, gr[last+k].y, gr[last+k].z, g[last+k].x, g[last+k].y, g[last+k].z);
                for (std::size_t k = 0; k < sim.cols(); ++k) std::printf("      row above %zu rest(%.1f %.1f %.1f) now(%.1f %.1f %.1f)\n", k, gr[last-sim.cols()+k].x, gr[last-sim.cols()+k].y, gr[last-sim.cols()+k].z, g[last-sim.cols()+k].x, g[last-sim.cols()+k].y, g[last-sim.cols()+k].z);
            }
            maxStretch = std::max(maxStretch, r);
            minStretch = std::min(minStretch, r);
        }
        if (f == frames - 60) atStop = x;
        prev = x;
        prevVel = vel;
    }
    for (std::size_t i = 0; i < atStop.size(); ++i) endMove = std::max(endMove, dc::len(sim.positions()[i] - atStop[i]));

    float worstOut = 0.0f, worstSide = 0.0f, gearMaxE = 1.0f, gearMinE = 1.0f;
    std::uint32_t under = 0;
    {
        const dc::M34 body = BodyTransform({0.0f, travel, 0.0f}, 0.0f, 0.0f);
        const dc::M34 ref = body.mul(base);
        dc::V3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f};
        for (std::size_t i = 0; i < mesh.restPos.size(); ++i) {
            if (mesh.freeWeight[i] < 1.0f) continue;
            lo = dc::vmin(lo, sim.positions()[i]);
            hi = dc::vmax(hi, sim.positions()[i]);
        }
        const dc::V3 cL{lo.x + 0.35f * (hi.x - lo.x), lo.y + 1.0f, hi.z - 0.35f * (hi.z - lo.z)};
        in.outerGearCount = 1;
        in.outerGear[0].c = ref.point(cL);

        in.outerGear[0].ax[0] = ref.vec({0.866f, 0.0f, 0.5f});
        in.outerGear[0].ax[1] = ref.vec({0.0f, 1.0f, 0.0f});
        in.outerGear[0].ax[2] = ref.vec({-0.5f, 0.0f, 0.866f});
        in.outerGear[0].half = {5.0f, 2.0f, 14.0f};
        in.outerGear[0].tag = 1;
        for (int f = 0; f < 180; ++f) {
            in.simTime = t;
            sim.step(1.0f / 60.0f, in, p, st);
            t += 1.0f / 60.0f;
        }
        const auto& x = sim.positions();
        const float inner = 2.0f + p.gearMargin;
        for (std::size_t i = 0; i < x.size(); ++i) {
            if (mesh.freeWeight[i] < 1.0f) continue;
            const dc::V3 rel = x[i] - cL;
            if (std::fabs(rel.x) > 2.5f || std::fabs(rel.z) > 7.0f) continue;
            ++under;
            worstOut = std::max(worstOut, inner - rel.y);
            const dc::V3 off = x[i] - mesh.restPos[i];
            worstSide = std::max(worstSide, std::sqrt(off.x * off.x + off.z * off.z));
        }
        for (const auto& e : mesh.structEdges) {
            if (mesh.freeWeight[e.a] < 1.0f || mesh.freeWeight[e.b] < 1.0f || e.restLen < 0.5f) continue;
            const float r = dc::len(x[e.a] - x[e.b]) / e.restLen;
            gearMaxE = std::max(gearMaxE, r);
            gearMinE = std::min(gearMinE, r);
        }
        in.outerGearCount = 0;
    }
    const bool gearOk = under > 0 && worstSide < 1.5f && worstOut < 0.6f && gearMaxE < 1.6f && gearMinE > 0.5f;
    std::printf("    under a back box: %u vertices, worst %.2f units behind its inner face, edge length %.2f..%.2f, %u held, %.2f off sideways  %s\n",
                under, worstOut, gearMinE, gearMaxE, st.sandwichedVerts, worstSide, gearOk ? "ok" : "FAIL");
    const float minFold = reference ? 0.4f : 0.3f, maxEndMove = reference ? 3.0f : 3.5f;
    const bool pass = gearOk && finiteAll && maxStretch < 1.6f && minStretch > minFold && trail > 6.0f && endMove < maxEndMove &&
                      ms / float(frames) < 1.0f;
    std::printf("    thickness %.2f  free %u of %u\n", sim.thickness(), minfo.freeProxy, minfo.proxyVerts);
    std::printf("  [%s] sheet %zu x %zu: edge length %.2f..%.2f of rest  hem trails %.1f  jolt %.0f u/s  still moving at the end %.2f  %.3f ms  %s\n",
                label.c_str(), sim.cols(), sim.rows(), minStretch, maxStretch, trail, jolt, endMove, ms / float(frames),
                pass ? "ok" : "FAIL");
    return pass;
}

template <class Sim>
struct PauseRun {
    static const std::vector<dc::V3>& Pos(const Sim& s);
};
template <> const std::vector<dc::V3>& PauseRun<dc::SheetSim>::Pos(const dc::SheetSim& s) { return s.positions(); }
template <> const std::vector<dc::V3>& PauseRun<dc::ClothSim>::Pos(const dc::ClothSim& s) { return s.bodyPos(); }

template <class Sim>
bool PauseBench(const std::string& label, const char* path, const dc::ClothMesh& mesh, const Sim& proto,
                const std::shared_ptr<dc::TorsoShell>& shell, const dc::M34 shellBones[6]) {
    Sim ref = proto, resync = proto, plain = proto;
    dc::M34 base{};
    if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;
    dc::SimParams p = BaseParams();
    dc::FrameInput in;
    in.shell = shell;
    in.hasShell = shell != nullptr;
    dc::Plane ground;
    ground.n = {0, 0, 1};
    in.planes.push_back(ground);
    auto ramp = [](float x) { x = std::clamp(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); };
    const float dt = 1.0f / 60.0f, pauseFrom = 1.2f, pauseTo = 1.7f, end = 3.2f;
    float t = 0.0f, travel = 0.0f;
    float normalMove = 0.0f, resyncMove = 0.0f, plainMove = 0.0f, lagAfter = 0.0f;
    std::vector<dc::V3> prevR, prevA, prevB;
    bool wasPaused = false, resumed = false;
    float resumedAt = 0.0f;
    dc::StepStats st{};
    auto frameMove = [&](const std::vector<dc::V3>& x, std::vector<dc::V3>& prev) {
        float m = 0.0f;
        if (prev.size() == x.size()) {
            for (std::size_t i = 0; i < x.size(); ++i)
                if (mesh.freeWeight[i] > 0.0f) m = std::max(m, dc::len(x[i] - prev[i]));
        }
        prev = x;
        return m;
    };
    for (int f = 0; t < end; ++f) {
        const float moving = ramp(t / 0.3f);
        travel += 370.0f * moving * dt;
        const float yaw = 1.1f * ramp((t - 0.8f) / 1.2f);
        const dc::M34 body = BodyTransform({0.0f, travel, 0.0f}, yaw, 0.0f);
        in.spine2World = body.mul(base);
        for (int b = 0; b < 6; ++b) in.shellBones[b] = body.mul(shellBones[b]);
        in.rootWorld = body;
        in.hasRoot = true;
        in.simTime = t;
        in.planes[0].p = {0.0f, travel, 0.0f};
        const bool paused = t >= pauseFrom && t < pauseTo;
        const bool back = wasPaused && !paused;
        wasPaused = paused;
        if (back) {
            resumed = true;
            resumedAt = t;
        }
        ref.step(dt, in, p, st);
        if (!paused) {
            if (back) resync.resync();
            resync.step(dt, in, p, st);
            plain.step(dt, in, p, st);
        }
        const float mr = frameMove(PauseRun<Sim>::Pos(ref), prevR);
        if (t > 0.5f) normalMove = std::max(normalMove, mr);
        if (!paused) {
            const float ma = frameMove(PauseRun<Sim>::Pos(resync), prevA);
            const float mb = frameMove(PauseRun<Sim>::Pos(plain), prevB);
            if (resumed && t < resumedAt + 0.2f) {
                resyncMove = std::max(resyncMove, ma);
                plainMove = std::max(plainMove, mb);
            }
        }
        if (resumed && t >= resumedAt + 1.0f) {
            const auto& a = PauseRun<Sim>::Pos(resync);
            const auto& r = PauseRun<Sim>::Pos(ref);
            for (std::size_t i = 0; i < a.size(); ++i)
                if (mesh.freeWeight[i] > 0.0f) lagAfter = std::max(lagAfter, dc::len(a[i] - r[i]));
        }
        t += dt;
    }
    const bool pass = resumed && std::isfinite(resyncMove) && resyncMove <= normalMove * 1.5f + 1.0f && lagAfter < 25.0f;
    std::printf("  [%s] pause %s: largest move in a frame after the return %.2f (normal running %.2f; without resync %.2f), "
                "a second later off the never-paused copy by %.1f at most  %s\n",
                label.c_str(), path, resyncMove, normalMove, plainMove, lagAfter, pass ? "ok" : "FAIL");
    return pass;
}

bool RunPauseBench(const std::string& label, const std::vector<dc::ShapeMeshInput>& shapes,
                   const std::shared_ptr<dc::TorsoShell>& shell, const dc::M34 shellBones[6]) {
    dc::ClothMesh mesh;
    dc::ClothMeshInfo minfo;
    const auto t0 = std::chrono::steady_clock::now();
    if (!mesh.build(shapes, minfo)) return false;
    const float buildMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("  [%s] mesh built in %.1f ms (%u proxy vertices)\n", label.c_str(), buildMs, minfo.proxyVerts);
    dc::SheetSim sheet;
    if (sheet.init(&mesh)) return PauseBench(label, "sheet", mesh, sheet, shell, shellBones);
    dc::ClothSim cloth;
    if (!cloth.init(&mesh)) return false;
    return PauseBench(label, "per-vertex", mesh, cloth, shell, shellBones);
}

bool RunLivePinnedCheck(const std::string& label, std::vector<dc::ShapeMeshInput> shapes) {
    const dc::M34 skinToBody = BodyTransform({3.0f, -2.0f, 5.0f}, 0.3f, 0.1f);
    dc::M34 bodyToSkin{};
    if (!dc::invertAffine(skinToBody, bodyToSkin)) return false;
    for (auto& s : shapes) {
        s.skinPos.resize(s.pos.size());
        s.skin.assign(s.pos.size(), dc::BoneSkin4{});
        for (std::size_t i = 0; i < s.pos.size(); ++i) {
            s.skinPos[i] = bodyToSkin.point(s.pos[i]);
            s.skin[i].w[0] = 1.0f;
        }
    }
    dc::ClothMesh mesh;
    dc::ClothMeshInfo minfo;
    if (!mesh.build(shapes, minfo) || !mesh.hasLiveSkin) {
        std::printf("  [%s] live shoulders: no skinned mesh built  FAIL\n", label.c_str());
        return false;
    }
    dc::SheetSim sheet;
    if (!sheet.init(&mesh)) return true;
    const dc::M34 world = BodyTransform({100.0f, 200.0f, 0.0f}, 1.0f, 0.05f);
    dc::M34 invRef{};
    if (!dc::invertAffine(world, invRef)) return false;

    const dc::M34 turn0 = BodyTransform({0.0f, 0.0f, 0.0f}, 0.2618f, 0.0f);
    const dc::V3 pivot{12.0f, 0.0f, mesh.zMax - 4.0f};
    dc::M34 turn = turn0;
    const dc::V3 t = pivot - turn0.vec(pivot);
    turn.m[0][3] = t.x;
    turn.m[1][3] = t.y;
    turn.m[2][3] = t.z;
    const dc::M34 bindBone = world.mul(skinToBody), turnedBone = world.mul(turn.mul(skinToBody));
    float worstBind = 0.0f, worstTurn = 0.0f;
    std::uint32_t pinned = 0, missing = 0;
    for (std::size_t i = 0; i < mesh.restPos.size(); ++i) {
        if (mesh.freeWeight[i] > 0.0f) continue;
        ++pinned;
        dc::V3 a, b;
        if (!sheet.livePinned(i, invRef, &bindBone, 1, a) || !sheet.livePinned(i, invRef, &turnedBone, 1, b)) {
            ++missing;
            continue;
        }
        worstBind = std::max(worstBind, dc::len(a - mesh.restPos[i]));
        worstTurn = std::max(worstTurn, dc::len(b - turn.point(mesh.restPos[i])));
    }
    const bool pass = pinned > 0 && missing == 0 && worstBind < 1e-3f && worstTurn < 1e-3f;
    std::printf("  [%s] live shoulders: %u pinned vertices, off the bind place in the bind pose %.5f, off the turned place "
                "with the bone turned 15 deg %.5f  %s\n",
                label.c_str(), pinned, worstBind, worstTurn, pass ? "ok" : "FAIL");
    return pass;
}

dc::M34 RotX(float a) {
    dc::M34 r{};
    const float c = std::cos(a), s = std::sin(a);
    r.m[1][1] = c; r.m[1][2] = -s; r.m[2][1] = s; r.m[2][2] = c;
    return r;
}
dc::M34 RotY(float a) {
    dc::M34 r{};
    const float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][2] = s; r.m[2][0] = -s; r.m[2][2] = c;
    return r;
}
dc::M34 RotZ(float a) {
    dc::M34 r{};
    const float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][1] = -s; r.m[1][0] = s; r.m[1][1] = c;
    return r;
}
dc::M34 Trans(const dc::V3& v) {
    dc::M34 r{};
    r.m[0][3] = v.x; r.m[1][3] = v.y; r.m[2][3] = v.z;
    return r;
}

bool RunDump(const std::string& label, const std::vector<dc::ShapeMeshInput>& shapes,
             const std::shared_ptr<dc::TorsoShell>& shell, const dc::M34 shellBones[6], const fs::path& outPath) {
    dc::ClothMesh mesh;
    dc::ClothMeshInfo minfo;
    if (!mesh.build(shapes, minfo)) return false;
    dc::SheetSim sim;
    if (!sim.init(&mesh)) {
        std::printf("  [%s] dump: not one sheet (thickness %.2f), skipped\n", label.c_str(), sim.thickness());
        return true;
    }
    dc::M34 base{};
    if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;
    dc::SimParams p = BaseParams();
    ApplyFurByName(label, p);
    dc::FrameInput in;
    in.shell = shell;
    in.hasShell = shell != nullptr && std::getenv("DC_NOSHELL") == nullptr;
    dc::Plane ground;
    ground.n = {0, 0, 1};
    in.planes.push_back(ground);

    struct Phase { const char* name; float dur; float speed; float dx, dy; float turn; bool jump; float wind; bool slide = false; bool ride = false; };
    const Phase phases[] = {
        {"idle", 2.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},
        {"walk", 3.0f, 80.0f, 0, 1, 0.0f, false, 0.0f},
        {"run", 4.0f, 370.0f, 0, 1, 0.0f, false, 0.0f},
        {"stop", 3.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},
        {"turn left", 2.0f, 0.0f, 0, 1, 1.5708f, false, 0.0f},
        {"turn right", 2.0f, 0.0f, 0, 1, -1.5708f, false, 0.0f},
        {"run + jump", 3.0f, 370.0f, 0, 1, 0.0f, true, 0.0f},
        {"stop", 3.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},
        {"strafe", 3.0f, 300.0f, 1, 0, 0.0f, false, 0.0f},
        {"stop", 2.5f, 0.0f, 0, 1, 0.0f, false, 0.0f},
        {"sprint", 3.0f, 500.0f, 0, 1, 0.0f, false, 0.0f},
        {"stop", 3.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},
        {"run turning", 4.0f, 370.0f, 0, 1, 3.1416f, false, 0.0f},
        {"stop", 3.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},
        {"idle long", 5.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},
        {"breeze", 4.0f, 0.0f, 0, 1, 0.0f, false, 45.0f},
        {"wind", 4.0f, 0.0f, 0, 1, 0.0f, false, 110.0f},
        {"walk long", 5.0f, 80.0f, 0, 1, 0.0f, false, 0.0f},
        {"run in wind", 4.0f, 370.0f, 0, 1, 0.0f, false, 110.0f},
        {"stop", 3.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},

        {"sprint 2", 2.0f, 500.0f, 0, 1, 0.0f, false, 0.0f},
        {"slide", 1.05f, 524.0f, 0, 1, 0.0f, false, 0.0f, true},
        {"run after", 2.0f, 370.0f, 0, 1, 0.0f, false, 0.0f},
        {"stop", 3.0f, 0.0f, 0, 1, 0.0f, false, 0.0f},

        {"horse walk", 3.0f, 120.0f, 0, 1, 0.0f, false, 0.0f, false, true},
        {"horse canter", 4.0f, 520.0f, 0, 1, 0.0f, false, 0.0f, false, true},
        {"canter turn", 3.0f, 520.0f, 0, 1, 1.5708f, false, 0.0f, false, true},
        {"horse halt", 3.0f, 0.0f, 0, 1, 0.0f, false, 0.0f, false, true},
    };
    constexpr std::uint32_t kDumpCaps = 14;

    const bool withGear = std::getenv("DC_GEAR") != nullptr;
    const float fpsDump = std::getenv("DC_FPS") ? float(std::atof(std::getenv("DC_FPS"))) : 60.0f;
    struct GearDef { dc::V3 c, ax[3], half; };
    GearDef gearDefs[2];
    {
        float zT = -1e30f, zB = 1e30f, xL = 1e30f, xR = -1e30f;
        for (std::size_t i = 0; i < mesh.restPos.size(); ++i) {
            if (mesh.freeWeight[i] < 1.0f) continue;
            zT = std::max(zT, mesh.restPos[i].z); zB = std::min(zB, mesh.restPos[i].z);
            xL = std::min(xL, mesh.restPos[i].x); xR = std::max(xR, mesh.restPos[i].x);
        }
        auto capeY = [&](float x, float z) {
            float ws = 0.0f, ys = 0.0f;
            for (std::size_t i = 0; i < mesh.restPos.size(); ++i) {
                if (mesh.freeWeight[i] <= 0.0f) continue;
                const dc::V3& q = mesh.restPos[i];
                const float w = std::exp(-((q.x - x) * (q.x - x) + (q.z - z) * (q.z - z)) / 50.0f);
                ws += w; ys += w * q.y;
            }
            return ws > 1e-6f ? ys / ws : 0.0f;
        };
        const float xc = 0.5f * (xL + xR), H = zT - zB;
        auto make = [&](GearDef& g, float cx, float cz, float slant, const dc::V3& half) {
            const float lean = (capeY(cx, cz + 8.0f) - capeY(cx, cz - 8.0f)) / 16.0f;
            g.ax[2] = dc::unitOr(dc::V3{slant, lean, 1.0f}, {0, 0, 1});
            g.ax[0] = dc::unitOr(dc::cross(dc::V3{0, 1, 0}, g.ax[2]), {1, 0, 0});
            g.ax[1] = dc::unitOr(dc::cross(g.ax[2], g.ax[0]), {0, 1, 0});
            g.half = half;

            const float sink = std::getenv("DC_GEARIN") ? float(std::atof(std::getenv("DC_GEARIN"))) : 0.0f;
            g.c = {cx, capeY(cx, cz) - half.y + 0.5f + sink, cz};
        };

        if (std::getenv("DC_BIGBOW")) {
            make(gearDefs[0], xc - 2.0f, zT - 0.22f * H, -0.5f, {4.5f, 2.5f, 36.0f});
            make(gearDefs[1], xc + 6.0f, zT - 0.05f * H, 0.40f, {5.5f, 3.0f, 17.0f});
        } else {
        make(gearDefs[0], xc, zT + 0.10f * H, -0.6f, {3.0f, 2.0f, 28.0f});
        make(gearDefs[1], xc + 5.0f, zT + 0.12f * H, 0.45f, {4.5f, 3.0f, 13.0f});
        }
    }
    const int nPhases = int(sizeof(phases) / sizeof(phases[0]));
    struct PhaseDiag { std::uint32_t held = 0; float stretch = 1.0f, shake = 0.0f, gear = 0.0f, armour = 0.0f, limb = 0.0f;
                       float skirtDepth = 0.0f; std::uint32_t skirtFrames = 0, frames = 0; float hipDepth = 0.0f;
                       float horseDepth = 0.0f; std::uint32_t horseFrames = 0; };
    float riding = 0.0f;
    dc::Capsule horseCaps[4];
    int nHorseCaps = 0;

    const float skirtR = std::getenv("DC_SKIRT") ? float(std::atof(std::getenv("DC_SKIRT"))) : 0.0f;
    const float thighR = std::getenv("DC_LEGR") ? float(std::atof(std::getenv("DC_LEGR"))) : 6.6f;
    dc::V3 thighSeg[2][2]{};
    std::vector<PhaseDiag> phDiag(static_cast<std::size_t>(nPhases));
    float total = 0.0f;
    for (const auto& ph : phases) total += ph.dur;
    const bool uneven = std::getenv("DC_UNEVEN") != nullptr;
    auto ramp = [](float x) { x = std::clamp(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); };

    std::ofstream f(outPath, std::ios::binary);
    if (!f) return false;
    const std::uint32_t nV = std::uint32_t(mesh.restPos.size()), nT = std::uint32_t(mesh.tris.size() / 3);
    const std::uint32_t cols = std::uint32_t(sim.cols()), rows = std::uint32_t(sim.rows());
    const std::uint32_t nPh = std::uint32_t(nPhases);
    f.write("DCV2", 4);
    f.write(reinterpret_cast<const char*>(&nV), 4);
    f.write(reinterpret_cast<const char*>(&nT), 4);
    f.write(reinterpret_cast<const char*>(&cols), 4);
    f.write(reinterpret_cast<const char*>(&rows), 4);
    f.write(reinterpret_cast<const char*>(&nPh), 4);
    f.write(reinterpret_cast<const char*>(&kDumpCaps), 4);
    for (const auto& ph : phases) {
        char name[16]{};
        std::strncpy(name, ph.name, 15);
        f.write(name, 16);
        f.write(reinterpret_cast<const char*>(&ph.dur), 4);
    }
    f.write(reinterpret_cast<const char*>(mesh.tris.data()), std::streamsize(nT * 3 * 4));
    f.write(reinterpret_cast<const char*>(mesh.freeWeight.data()), std::streamsize(nV * 4));
    f.write(reinterpret_cast<const char*>(mesh.restPos.data()), std::streamsize(nV * 12));

    std::uint32_t rng = 99u;
    auto rnd = [&]() {
        rng = rng * 1664525u + 1013904223u;
        return float((rng >> 8) & 0xFFFFu) / 65535.0f;
    };
    float t = 0.0f, facing = 0.0f, gaitPh = 0.0f, speedNow = 0.0f;
    dc::V3 pos{}, velActor{};
    int curPhase = 0;
    float phaseStart = 0.0f, facingAtStart = 0.0f;
    dc::V3 velAtStart{};
    float windNow = 0.0f;
    dc::StepStats st{};
    std::uint32_t frames = 0;
    float msSum = 0.0f;
    while (t < total) {
        float dt = 1.0f / fpsDump;
        if (uneven) {
            dt *= 0.65f + 0.7f * rnd();
            if ((frames % 41) == 40) dt = 0.04f;
        }
        while (curPhase + 1 < nPhases && t >= phaseStart + phases[curPhase].dur) {
            phaseStart += phases[curPhase].dur;
            ++curPhase;
            facingAtStart = facing;
            velAtStart = velActor;
        }
        const Phase& ph = phases[curPhase];
        const float tp = t - phaseStart;
        const float k = ramp(tp / 0.3f);
        const dc::V3 want{ph.dx * ph.speed, ph.dy * ph.speed, 0.0f};
        velActor = velAtStart + (want - velAtStart) * k;
        const float turnDur = ph.speed > 0.0f ? ph.dur - 0.5f : 0.35f;
        facing = facingAtStart + ph.turn * ramp(tp / turnDur);
        speedNow = dc::len(velActor);

        auto lerp3 = [&](float idle, float walk, float run, float sprint) {
            if (speedNow <= 80.0f) return idle + (walk - idle) * (speedNow / 80.0f);
            if (speedNow <= 370.0f) return walk + (run - walk) * ((speedNow - 80.0f) / 290.0f);
            return run + (sprint - run) * std::min((speedNow - 370.0f) / 130.0f, 1.0f);
        };
        riding += ((ph.ride ? 1.0f : 0.0f) - riding) * (1.0f - std::exp(-dt / 0.25f));

        const float stepHz = lerp3(0.0f, 1.9f, 2.9f, 3.3f) * (1.0f - riding) + (1.0f + 0.0016f * speedNow) * riding;
        gaitPh += 6.2831853f * stepHz * dt;
        const float bob = (lerp3(0.0f, 0.7f, 1.6f, 2.0f) * (1.0f - riding) + (0.8f + 0.005f * speedNow) * riding) * std::sin(gaitPh);
        const float swayYaw = lerp3(0.0f, 0.06f, 0.10f, 0.12f) * std::sin(gaitPh * 0.5f);
        const float swayRoll = lerp3(0.0f, 0.03f, 0.045f, 0.05f) * std::sin(gaitPh * 0.5f + 1.0f);
        const float swayX = lerp3(0.0f, 1.0f, 1.5f, 1.5f) * std::sin(gaitPh * 0.5f + 0.4f);
        const float moveFwd = speedNow > 1.0f ? velActor.y / speedNow : 0.0f;
        const float lean = -lerp3(0.0f, 0.03f, 0.14f, 0.25f) * moveFwd;

        const float still = 1.0f - std::min(speedNow / 60.0f, 1.0f);
        const float breath = 0.022f * std::sin(t * 6.2831853f * 0.27f) * still;
        const float shift = 0.016f * std::sin(t * 6.2831853f * 0.13f + 0.7f) * still;
        const float shiftX = 1.2f * std::sin(t * 6.2831853f * 0.13f + 0.2f) * still;

        float slideK = 0.0f;
        if (ph.slide) slideK = ramp(tp / 0.15f) * (1.0f - ramp((tp - (ph.dur - 0.2f)) / 0.2f));
        float jumpZ = 0.0f;
        if (ph.jump) {
            const float tj = tp - 1.2f;
            if (tj > 0.0f && tj < 0.729f) jumpZ = 250.0f * tj - 0.5f * 686.0f * tj * tj;
        }
        const float cf = std::cos(facing), sf = std::sin(facing);
        pos.x += (velActor.x * cf - velActor.y * sf) * dt;
        pos.y += (velActor.x * sf + velActor.y * cf) * dt;
        pos.z = jumpZ;

        const dc::M34 root = Trans(pos).mul(RotZ(facing));
        const dc::V3 pelvis{0.0f, 0.0f, 70.0f};
        const dc::M34 hipM = root.mul(Trans({swayX + shiftX, 0.0f, bob - 44.0f * slideK + 64.0f * riding}));

        const dc::M34 anim = Trans({swayX + shiftX, 0.0f, bob - 44.0f * slideK + 64.0f * riding}).mul(Trans(pelvis)).mul(RotZ(swayYaw)).mul(RotX(lean * (1.0f - slideK) + 1.1f * slideK + breath)).mul(RotY(swayRoll + shift + 0.25f * slideK)).mul(Trans(pelvis * -1.0f));
        const dc::M34 body = root.mul(anim);
        in.spine2World = body.mul(base);
        for (int b = 0; b < 6; ++b) in.shellBones[b] = body.mul(shellBones[b]);
        in.rootWorld = root;
        in.hasRoot = true;
        in.simTime = t;
        in.planes[0].p = {pos.x, pos.y, 0.0f};

        windNow += (ph.wind - windNow) * (1.0f - std::exp(-dt / 0.4f));
        in.windWorld = dc::V3{0.45f, 0.89f, 0.0f} * windNow;

        if (const char* w = std::getenv("DC_WET")) {
            if (w[0] == 'c') in.wetness = std::clamp((t - 20.0f) / 3.0f, 0.0f, 1.0f) * (1.0f - std::clamp((t - 40.0f) / 20.0f, 0.0f, 1.0f));
            else in.wetness = std::clamp(float(std::atof(w)), 0.0f, 1.0f);
        }

        in.capsules.clear();
        {
            const float legPh = gaitPh * 0.5f;
            const float legA = lerp3(0.0f, 0.34f, 0.62f, 0.78f) * (1.0f - riding), kneeB = lerp3(0.0f, 0.55f, 1.25f, 1.55f) * (1.0f - riding);
            const float armA = lerp3(0.03f, 0.22f, 0.55f, 0.75f) * (1.0f - riding), elbowB = lerp3(0.12f, 0.25f, 1.15f, 1.35f) * (1.0f - riding) + 1.0f * riding;
            auto cap = [&](const dc::M34& m, const dc::V3& a, const dc::V3& b, float r, std::uint8_t flags) {
                dc::Capsule c;
                c.a = m.point(a);
                c.b = m.point(b);
                c.r = r;
                c.flags = flags;
                in.capsules.push_back(c);
            };
            cap(hipM, {0.0f, 0.0f, 68.0f}, {0.0f, 1.0f, 76.0f}, 8.2f, dc::kColTorso);
            cap(body, {0.0f, 1.0f, 78.0f}, {0.0f, 1.0f, 98.0f}, 7.5f, dc::kColTorso);
            for (int sd = 0; sd < 2; ++sd) {
                const float sg = sd == 0 ? -1.0f : 1.0f;
                const float lp = legPh + (sd == 0 ? 0.0f : 3.14159265f);

                const float th = (legA * std::sin(lp) * (1.0f - slideK) + 1.35f * slideK) + 0.9f * riding;
                const float kn = (kneeB * std::pow(0.5f + 0.5f * std::cos(lp + 0.6f), 1.5f) + 0.08f) * (1.0f - slideK) + 0.15f * slideK + 1.5f * riding;
                const dc::V3 hip{6.5f * sg, 0.0f, 64.0f};
                const dc::V3 knee = hip + dc::V3{0.0f, std::sin(th), -std::cos(th)} * 30.0f;
                const dc::V3 foot = knee + dc::V3{0.0f, std::sin(th - kn), -std::cos(th - kn)} * 27.0f;
                cap(hipM, {5.0f * sg, -4.5f, 66.0f}, {5.0f * sg, -4.5f, 66.0f}, 6.4f, dc::kColLeg);
                cap(hipM, hip, knee, thighR, dc::kColLeg | dc::kColLimb);
                thighSeg[sd][0] = hipM.point(hip);
                thighSeg[sd][1] = hipM.point(knee);
                cap(hipM, knee, foot, 4.3f, dc::kColLeg | dc::kColLimb);

                static const float armBack = std::getenv("DC_ARMBACK") ? float(std::atof(std::getenv("DC_ARMBACK"))) : 0.0f;
                const float al = -armA * std::sin(lp) - armBack + 0.5f * riding;
                const dc::V3 sh{15.5f * sg, -1.0f, 108.0f};
                const dc::V3 el = sh + dc::V3{0.12f * sg, std::sin(al), -std::cos(al)} * 24.0f;
                const dc::V3 hd = el + dc::V3{-0.05f * sg, std::sin(al + elbowB), -std::cos(al + elbowB)} * 21.0f;
                cap(body, sh, el, 3.4f, dc::kColArm | dc::kColLimb);
                cap(body, el, hd, 2.7f, dc::kColArm | dc::kColLimb);
            }
            if (std::getenv("DC_NOLIMBS")) in.capsules.clear();

            in.riding = riding > 0.5f;
            nHorseCaps = 0;
            if (riding > 0.5f) {
                const dc::M34 hm = root.mul(Trans({0.0f, 0.0f, 1.2f * bob}));
                nHorseCaps = dc::MountColliders(hm.point({0.0f, -72.6f, 114.2f}), hm.point({0.0f, -33.1f, 112.9f}),
                                                hm.point({0.0f, 10.9f, 106.5f}), hm.point({-12.9f, -55.5f, 103.5f}),
                                                hm.point({12.9f, -55.5f, 103.5f}), hm.point({1.7f, -1.0f, 134.9f}), horseCaps);
                for (int k = 0; k < nHorseCaps; ++k) in.capsules.push_back(horseCaps[k]);
            }
        }

        in.hipGearCount = 0;
        if (std::getenv("DC_HIP")) {
            in.hipGearCount = 1;
            in.hipGear[0].c = hipM.point({-10.0f, -8.5f, 60.0f});
            in.hipGear[0].ax[0] = hipM.vec({1, 0, 0});
            in.hipGear[0].ax[1] = hipM.vec({0, 1, 0});
            in.hipGear[0].ax[2] = hipM.vec({0, 0, 1});
            in.hipGear[0].half = {1.6f, 2.2f, 10.0f};
            in.hipGear[0].tag = 7;
        }
        in.outerGearCount = 0;
        if (withGear) {
            in.outerGearCount = 2;
            for (int g = 0; g < 2; ++g) {
                in.outerGear[g].c = in.spine2World.point(gearDefs[g].c);
                for (int k = 0; k < 3; ++k) in.outerGear[g].ax[k] = in.spine2World.vec(gearDefs[g].ax[k]);
                in.outerGear[g].half = gearDefs[g].half;
                in.outerGear[g].isBackpack = false;
                in.outerGear[g].tag = std::uint32_t(g + 1);
            }
        }
        sim.step(dt, in, p, st);
        msSum += st.stepMs;
        t += dt;
        ++frames;
        if (curPhase >= 0 && curPhase < nPhases) {
            PhaseDiag& pd = phDiag[static_cast<std::size_t>(curPhase)];
            pd.held = std::max(pd.held, st.sandwichedVerts);
            pd.stretch = std::max(pd.stretch, st.maxStretch);
            pd.shake = std::max(pd.shake, st.heldShake);
            pd.gear = std::max(pd.gear, st.heldShakeGear);
            pd.armour = std::max(pd.armour, st.heldShakeArmour);
            pd.limb = std::max(pd.limb, st.heldShakeLimb);
            ++pd.frames;
            if (skirtR > 0.0f) {
                const dc::V3 back = root.vec({0.0f, -1.0f, 0.0f});
                float deep = 0.0f;
                const auto& xs = sim.positions();
                for (std::size_t i = 0; i < xs.size(); ++i) {
                    if (mesh.freeWeight[i] <= 0.0f) continue;
                    const dc::V3 w = in.spine2World.point(xs[i]);
                    for (int sd = 0; sd < 2; ++sd) {
                        const dc::V3 a = thighSeg[sd][0], ab = thighSeg[sd][1] - a;
                        const float l2 = dc::dot(ab, ab);
                        const float tt = l2 > 1e-8f ? std::clamp(dc::dot(w - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
                        const dc::V3 rel = w - (a + ab * tt);
                        if (dc::dot(rel, back) <= 0.0f) continue;
                        deep = std::max(deep, skirtR - dc::len(rel));
                    }
                }
                pd.skirtDepth = std::max(pd.skirtDepth, deep);
                if (deep > 1.0f) ++pd.skirtFrames;
            }
            if (nHorseCaps > 0) {
                const auto& xs = sim.positions();
                float deep = 0.0f;
                for (std::size_t i = 0; i < xs.size(); ++i) {
                    if (mesh.freeWeight[i] <= 0.0f) continue;
                    const dc::V3 w = in.spine2World.point(xs[i]);
                    for (int k = 0; k < nHorseCaps; ++k) {
                        const dc::V3 a = horseCaps[k].a, ab = horseCaps[k].b - a;
                        const float l2 = dc::dot(ab, ab);
                        const float tt = l2 > 1e-8f ? std::clamp(dc::dot(w - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
                        deep = std::max(deep, horseCaps[k].r - dc::len(w - (a + ab * tt)));
                    }
                }
                pd.horseDepth = std::max(pd.horseDepth, deep);
                if (deep > 1.0f) ++pd.horseFrames;
            }

            for (std::uint32_t g = 0; g < in.hipGearCount; ++g) {
                const auto& hb = in.hipGear[g];
                const auto& xs = sim.positions();
                for (std::size_t i = 0; i < xs.size(); ++i) {
                    if (mesh.freeWeight[i] <= 0.0f) continue;
                    const dc::V3 rel = in.spine2World.point(xs[i]) - hb.c;
                    const float h3[3] = {hb.half.x, hb.half.y, hb.half.z};
                    float inside = 1e30f;
                    for (int k = 0; k < 3; ++k) inside = std::min(inside, h3[k] - std::fabs(dc::dot(rel, hb.ax[k])));
                    pd.hipDepth = std::max(pd.hipDepth, inside);
                }
            }
        }

        dc::M34 invRoot{};
        dc::invertAffine(root, invRoot);
        const dc::M34 toRoot = invRoot.mul(in.spine2World);
        const auto& x = sim.positions();
        std::vector<dc::V3> outP(nV);
        for (std::uint32_t i = 0; i < nV; ++i) outP[i] = toRoot.point(x[i]);
        const std::int32_t phI = curPhase;
        f.write(reinterpret_cast<const char*>(&t), 4);
        f.write(reinterpret_cast<const char*>(&phI), 4);
        f.write(reinterpret_cast<const char*>(&speedNow), 4);
        f.write(reinterpret_cast<const char*>(toRoot.m), 48);
        f.write(reinterpret_cast<const char*>(outP.data()), std::streamsize(nV * 12));
        f.write(reinterpret_cast<const char*>(sim.grid().positions().data()), std::streamsize(cols * rows * 12));
        const std::uint32_t touch = st.shellVerts;
        f.write(reinterpret_cast<const char*>(&touch), 4);
        for (std::uint32_t c = 0; c < kDumpCaps; ++c) {
            float rec[7]{};
            if (c >= 12) {
                if (withGear) {
                    const GearDef& g = gearDefs[c - 12];
                    const dc::V3 a = toRoot.point(g.c - g.ax[2] * g.half.z), b = toRoot.point(g.c + g.ax[2] * g.half.z);
                    rec[0] = a.x; rec[1] = a.y; rec[2] = a.z; rec[3] = b.x; rec[4] = b.y; rec[5] = b.z;
                    rec[6] = -g.half.x;
                }
            } else if (c < in.capsules.size()) {
                const dc::V3 a = invRoot.point(in.capsules[c].a), b = invRoot.point(in.capsules[c].b);
                rec[0] = a.x; rec[1] = a.y; rec[2] = a.z; rec[3] = b.x; rec[4] = b.y; rec[5] = b.z;
                rec[6] = in.capsules[c].r;
            }
            f.write(reinterpret_cast<const char*>(rec), 28);
        }
    }
    std::printf("  [%s] dump: %u frames, sheet %u x %u, free %u of %u, %.3f ms/step -> %s\n", label.c_str(), frames, cols, rows,
                minfo.freeProxy, minfo.proxyVerts, msSum / float(std::max(frames, 1u)), outPath.string().c_str());
    for (int k = 0; k < nPhases; ++k) {
        const PhaseDiag& pd = phDiag[static_cast<std::size_t>(k)];
        std::printf("    %-12s held %3u  stretch %.2f  held part: largest jolt %.2f (hold moved %.2f / armour %.2f / limbs %.2f)",
                    phases[k].name, pd.held, pd.stretch, pd.shake, pd.gear, pd.armour, pd.limb);
        if (skirtR > 0.0f) std::printf("  skirt: deepest %.1f, frames over 1 unit %u of %u", pd.skirtDepth, pd.skirtFrames, pd.frames);
        if (std::getenv("DC_HIP")) std::printf("  belt dagger: deepest vertex %.2f into it", pd.hipDepth);
        if (phases[k].ride) std::printf("  horse: deepest vertex %.1f into it, frames over 1 unit %u of %u", pd.horseDepth, pd.horseFrames, pd.frames);
        std::printf("\n");
    }
    return true;
}

bool CheckGearFit() {
    using namespace dc;
    OuterGearBox box{};
    box.ax[0]={1,0,0};box.ax[1]={0,1,0};box.ax[2]={0,0,1};
    box.c={0,-12,0};box.half={.4f,1,3};
    CapeGearSlice blade;
    if (!blade.load(box,M34{},1)) return false;
    const auto room=[&](float y) { return blade.room({-6,y,-5},{6,y,-5},{0,y,7},2.25f,-2.25f); };
    if (std::abs(room(-12)-1.f)>.001f || std::abs(room(-10)+1.f)>.001f || room(-21)!=-2.25f) return false;
    if (blade.room({2,-12,-3},{6,-12,-2},{5,-12,2},2.25f,-2.25f)!=-2.25f) return false;
    if (blade.room({-5,-12,10},{6,-12,0},{5,-12,10},2.25f,-2.25f)!=-2.25f) return false;
    box.ax[0]={.8f,.6f,0};box.ax[1]={-.6f,.8f,0};
    if (!blade.load(box,M34{},1) || std::abs(room(-12)-1.04f)>.001f) return false;
    StepStats combined{},layer{};
    layer.clearanceCount=3;
    layer.clearances[0]={4,1,{0,-1,0}};
    layer.clearances[1]={4,3,{0,-1,0}};
    layer.clearances[2]={9,-2,{0,-1,0}};
    collectGearContacts(combined,layer);
    layer.clearances[1].neededOutward=2;
    layer.clearances[2].neededOutward=1;
    collectGearContacts(combined,layer);
    if (combined.clearanceCount!=2 || combined.clearances[0].neededOutward!=3 || combined.clearances[1].neededOutward!=1) return false;

    StepStats settle{},slices{};
    const float missed=std::clamp(gearRoomNeeded(TorsoShell{},TorsoShell::Frame{},GearLocal{},1.f,true),-14.f,14.f);
    slices.clearanceCount=2;
    slices.clearances[0]={1,-4.f,{0,-1,0}};
    slices.clearances[1]={1,missed,{0,-1,0}};
    collectGearContacts(settle,slices);
    if (settle.clearanceCount!=1 || settle.clearances[0].neededOutward!=-4.f) return false;
    slices.clearances[1].neededOutward=1.5f;
    collectGearContacts(settle,slices);
    if (settle.clearances[0].neededOutward!=1.5f) return false;
    CapeMount bow,quiver,hip;
    for(float s:{-1.f,1.f}) for (float z:{-1.f,1.f}) {
        bow.add({s*2,-12+s,z*30});
        quiver.add({s*3,-12+s,z*20});
        hip.add({s*2+12,-12+s,z*20});
    }
    const float slide=quiverSlide(bow,quiver,14);
    if (std::abs(slide)<2.5f || std::abs(slide)>4.f || quiverSlide(bow,hip,14)!=0.f ||
        quiverSlide(bow,quiver,0)!=0.f) return false;
    FrameInput fresh{};
    fresh.outerGearCount=2;
    box.tag=6;fresh.outerGear[0]=box;
    box.tag=9;fresh.outerGear[1]=box;
    const float start=seatNewGear(fresh,6,M34{},2.f);
    if (start!=2.f || fresh.outerGear[0].c.y!=-14.f || fresh.outerGear[1].c.y!=-12.f) return false;
    float a=capeGearOffset(0,8,1.f/60.f);
    if (a<4 || a>8 || capeGearOffset(a,0,1.f/60.f)<a*.7f) return false;
    for (int i=0;i<60;++i) a=capeGearOffset(a,0,1.f/60.f);
    return a>=0 && a<.01f;
}

}

bool CheckPadSides() {
    dc::ArmourSurface suit;
    std::vector<dc::V3> p;
    for (float sign:{-1.f,1.f}) {
        const auto o=unsigned(p.size());
        for (unsigned i=0;i<4;++i) for (unsigned j=0;j<3;++j) {
            const dc::V3 q={sign*(8.f+4.f*i),8.f*j-8.f,25.f-2.f*i};
            p.push_back(q);
            suit.points.push_back({q,{},1,unsigned(p.size()-1)});
            if (i && j) {
                const unsigned a=o+3*i+j;
                suit.indices.insert(suit.indices.end(),{a-4,a-3,a-1,a-3,a,a-1});
            }
        }
    }
    suit.findShoulderFeatures(p);
    if (suit.padSides()!=3 || suit.pad[0].inner!=8.f || suit.pad[1].outer!=20.f ||
        suit.shoulder.front()!=1 || suit.shoulder.back()!=2) return false;
    p.front().z=-4.f;
    suit.findShoulderFeatures(p);
    if (suit.padSides()!=2 || suit.shoulder[1] || suit.shoulder.back()!=2) return false;
    suit.indices.insert(suit.indices.end(),{11,12,13});
    suit.findShoulderFeatures(p);
    if (suit.padSides() || suit.shoulder.back()) return false;

    for(unsigned i=0;i<10;++i) {
        const auto a=unsigned(p.size());
        const dc::V3 q={-20.f-float(i/2),i%2 ? 5.f : -5.f,22.f+.25f*i};
        p.push_back(q);
        suit.points.push_back({q,{},1,a});
        suit.indices.insert(suit.indices.end(),{a,9+i%2,10+i%2});
    }
    suit.findShoulderFeatures(p);
    return suit.padSides()==1 && suit.shoulder.back()==1 && !suit.shoulder[23];
}

bool CheckDrape() {
    using namespace dc;
    FrameInput in{};
    in.shell=MakeSyntheticArmourShell(in.shellBones);
    if (!in.shell) return false;
    in.hasShell=true;
    in.spine2World=in.shellBones[3];
    in.boneMats=&in.spine2World; in.boneMatCount=1;
    in.armourMats={in.spine2World,in.spine2World};
    auto shell=std::make_shared<ArmourSurface>();
    in.armour=shell;
    ClothMesh m;
    m.hasLiveSkin=true;
    BoneSkin4 root{}; root.w[0]=1;
    m.proxySkin.assign(6,root);
    m.shapes.resize(1);
    m.freeWeight={0,0,0,1,1,1};
    m.restPos={{-2,0,24},{2,0,24},{0,1,24},{-3,-9,-54},{3,-9,-54},{0,-9,-48}};
    m.restNormal.assign(6,{0,-1,0});
    m.tris={0,1,2,3,4,5};
    m.collarIndices={0,1,2};
    m.contactIndices={3,4,5};
    m.collarEdges={{0,1,4},{0,2,2},{1,2,2}};
    for (unsigned i=0;i<6;++i) {
        RenderBinding b{}; b.p0=i; b.freeWeight=m.freeWeight[i]; m.shapes[0].verts.push_back(b);
    }

    std::vector<V3> geom={{-10,-8,20},{10,-8,20},{0,10,20},
        {-18,0,27},{-17,-1,21},{-19,-1,21},{-18,1,21},
        {-4,-10,-50},{4,-10,-50},{0,-10,-56}};
    for (unsigned i=0;i<geom.size();++i) {
        auto sk=root;
        if (i>=7) sk.bone[0]=1;
        shell->points.push_back({geom[i],sk});
    }
    shell->indices={0,1,2,3,4,5,3,5,6,3,6,4};
    shell->skirtIndices={7,8,9};
    shell->findShoulderFeatures(geom);
    if (shell->tips[0].empty() || !shell->tips[1].empty() || shell->hood) return false;
    SimParams p;
    FaceContact pass;
    pass.fitCollar=true;
    auto run=[&]() {
        StepStats st{};
        pass.pos=m.restPos; pass.normal=m.restNormal;
        pass.solve(m,in,p,1.f/60,st);
        return st;
    };
    auto initial=run();
    if (!initial.settled || pass.pos[0].z>=23.f || pass.pos[0].z<20.3f ||
        pass.tuck[0]<2 || pass.tuck[1]!=0) return false;
    p.avoidShoulderSpikes=false;
    for (int i=0;i<60;++i) {
        const float swing=4.f+4.f*std::sin(.16f*i);
        in.armourMats[1].m[1][3]=-swing;
        const auto st=run();
        if (pass.tuck[0]!=0 || st.faceBudgetHit || !st.skirtHits || pass.pos[3].y>-10.5f-swing) return false;
    }
    shell->skirtIndices.clear();
    for (int i=0;i<30;++i) run();
    if (std::abs(pass.pos[3].y+9.f)>.001f) return false;

    geom={{-8,-12,12},{8,-12,12},{8,-12,35},{-8,-12,35},{0,-12,34},{4,-12,32},{-4,-12,32},{4,-12,35},{-4,-12,35}};
    shell->points.clear();
    for (const auto q:geom) shell->points.push_back({q,root});
    shell->indices={0,1,4,1,2,5,2,4,5,4,1,5,0,4,6,4,3,6,3,0,6,2,7,4,3,4,8};
    shell->findShoulderFeatures(geom);
    if (!shell->hood || !shell->tips[0].empty() || !shell->tips[1].empty()) return false;
    pass.clear();
    m.restPos[0]={-1,-6,23}; m.restPos[1]={1,-6,23}; m.restPos[2]={0,-6,20};
    run();
    return pass.livePin[0].y< -12.2f && pass.livePin[0].z<23.f;
}

bool CheckCollarContacts() {
    using namespace dc;
    ClothMesh m;
    m.hasLiveSkin=true;
    m.tris=m.collarIndices={0,1,2};
    m.shapes.resize(1);
    m.freeWeight={0,0,0};
    m.restNormal.assign(3,{0,1,0});
    BoneSkin4 blend{};
    blend.w[0]=blend.w[1]=.5f;
    blend.bone[1]=1;
    m.proxySkin.assign(3,blend);
    auto armour=std::make_shared<ArmourSurface>();
    armour->indices=m.tris;
    for (unsigned i=0;i<3;++i) {
        RenderBinding b{}; b.p0=i;
        m.shapes[0].verts.push_back(b);
        BoneSkin4 w{}; w.w[0]=1;
        armour->points.push_back({{},w});
    }
    FrameInput in{};
    in.spine2World.m[2][3]=92;
    in.hasShell=true; in.armour=armour;
    in.armourMats={in.spine2World};
    M34 bones[2]={in.spine2World,in.spine2World};
    in.boneMats=bones; in.boneMatCount=2;
    FaceContact pass;
    pass.fitCollar=true;
    SimParams params;
    auto run=[&]() {
        StepStats st{};
        pass.pos=m.restPos; pass.normal=m.restNormal;
        pass.solve(m,in,params,1.f/60,st);
        return st.collarHits==1 && !st.faceBudgetHit && pass.collarActive;
    };
    for (float sign:{1.f,-1.f}) {
        pass.clear();
        m.restPos={{-2,sign*10,9},{2,sign*10,9},{0,sign*10,13}};
        for (int i=0;i<3;++i) armour->points[i].skin=m.restPos[i]+V3{0,sign*.45f,0};
        if (!run() || sign*pass.pos[0].y<10.98f) return false;
        pass.clear();
        m.freeWeight[2]=1;
        if (!run() || sign*pass.pos[2].y<10.98f) return false;
        m.freeWeight[2]=0;
    }
    pass.clear();
    m.freeWeight[2]=1;
    m.restPos={{-2,1,20},{2,1,20},{0,5.5f,20}};
    for (int i=0;i<3;++i) armour->points[i].skin=m.restPos[i]+V3{0,0,.45f};
    if (!run() || pass.pos[2].z<20.8f || pass.pos[0].z<20.8f) return false;
    pass.clear();

    m.freeWeight[2]=0;
    bones[1].m[0][0]=bones[1].m[1][1]=0;
    bones[1].m[0][1]=-1; bones[1].m[1][0]=1;
    m.restPos={{8,12,9},{12,8,9},{10,10,13}};
    armour->points[0].skin={-2,10.5f,9};
    armour->points[1].skin={2,10.5f,9};
    armour->points[2].skin={0,10.5f,13};
    if (!run()) return false;
    const auto v=pass.pos[0];
    const auto live=(bones[0].point(v)+bones[1].point(v))*.5f-in.spine2World.trans();
    if (len(live-pass.livePin[0])>.001f || live.y<11.f) return false;
    in.armourMats[0].m[0][3]=50;
    for (int i=0;i<30;++i) run();
    if (pass.collarActive || len(pass.pos[0]-m.restPos[0])>.001f) return false;
    in.armourMats[0]=in.spine2World;
    if (!run()) return false;
    params.faceContacts=false;
    run();
    return !pass.active && !pass.collarActive && pass.livePin.empty();
}

bool CheckAnimatedLining() {
    using namespace dc;
    ShapeMeshInput sh;
    constexpr unsigned rows=9, cols=7, count=rows*cols, extra=2*count;
    for (unsigned layer=0;layer<2;++layer)
        for (unsigned r=0;r<rows;++r)
            for (unsigned c=0;c<cols;++c)
                sh.pos.push_back({4.f*c-12.f,-10.f+.6f*layer,20.f-6.f*r});
    sh.pos.push_back({6.f,-10.f,5.f});
    sh.pos.push_back(sh.pos.back());
    sh.twoSided=true;
    for (unsigned r=0;r+1<rows;++r) for (unsigned c=0;c+1<cols;++c) {
        const unsigned a=r*cols+c,b=a+cols,d=a+1,e=b+1;
        if (r==2 && c==4) {
            sh.indices.insert(sh.indices.end(),{a,b,extra,b,e,extra,e,d,extra+1,d,a,extra+1});
        } else sh.indices.insert(sh.indices.end(),{a,b,d,d,b,e});
        sh.indices.insert(sh.indices.end(),{a+count,d+count,b+count,d+count,e+count,b+count});
    }
    ClothMesh mesh;
    ClothMeshInfo info;
    if (!mesh.build({sh},info) || !info.doubleSidedCollapsed || mesh.layerPairs.empty()) return false;

    auto outer=[&](std::uint32_t v) { return v<count || v>=extra; };
    if (mesh.liningBinds.size()!=count) return false;
    for (const auto& l:mesh.liningBinds)
        if (l.vertex<count || l.vertex>=2*count || !outer(l.a) || !outer(l.b) || !outer(l.c) || std::abs(l.h+.6f)>1e-3f) return false;
    const auto& binding=mesh.shapes[0].verts[extra];
    if (binding.tri!=RenderBinding::kDirect || binding.freeWeight<=0) return false;
    std::vector<V3> out,norm,tan;
    int crossings=0;
    for (int i=0;i<96;++i) {
        const float phase=i*.19634954f, angle=.65f*std::sin(phase);
        auto pose=mesh.restPos;
        const float drift=1.35f*std::sin(phase);
        pose[binding.p0].y+=drift;
        auto turn=[&](V3 p) {
            return V3{p.x,p.y*std::cos(angle)-p.z*std::sin(angle),p.y*std::sin(angle)+p.z*std::cos(angle)};
        };
        for (auto& v:pose) v=turn(v);
        auto normals=mesh.restNormal;
        for (auto& v:normals) v=turn(v);
        mesh.reconstructShape(0,pose,normals,out,norm,tan);
        const V3 inward=turn({0,1,0});
        const auto a=count+2*cols+4;
        if (drift>.6f) ++crossings;
        if (!finite(out[extra]) || dot(out[a]-out[extra],inward)<.10f ||
            len2(out[extra]-out[extra+1])>1e-8f || len2(out[0]-pose[mesh.shapes[0].verts[0].p0])>1e-8f ||
            (drift<.2f && len2(out[extra]-pose[binding.p0])>1e-8f)) return false;
    }

    sh.indices.clear();
    sh.pos.resize(count);
    for (unsigned r=0;r+1<rows;++r) for (unsigned c=0;c+1<cols;++c) {
        const unsigned a=r*cols+c,b=a+cols;
        sh.indices.insert(sh.indices.end(),{a,b,a+1,a+1,b,b+1});
    }
    return crossings>0 && mesh.build({sh},info) && mesh.layerPairs.empty() && mesh.layerSeams.empty() &&
           mesh.liningBinds.empty();
}

bool CheckCapeRepairs() {
    using namespace dc;
    ShapeMeshInput panel;
    panel.pos={{-5,-5,0},{5,-5,0},{5,5,0},{-5,5,0},
               {-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0}};
    for (unsigned i=0;i<4;++i) {
        const unsigned j=(i+1)%4;
        panel.indices.insert(panel.indices.end(),{i,j,j+4,i,j+4,i+4});
    }
    const auto before=panel.indices;
    auto patch=repair::patches(panel);
    if (patch.size()!=6 || panel.indices!=before) return false;
    for (auto v:patch) if (v<4 || v>7) return false;

    panel.pos.push_back(panel.pos[0]);
    panel.indices[0]=8;
    if (repair::patches(panel).size()!=6) return false;
    panel.indices.insert(panel.indices.end(),patch.begin(),patch.end());
    if (!repair::patches(panel).empty()) return false;
    panel.indices=before;
    for (int i=4;i<8;++i) panel.pos[i]*=4;
    if (!repair::patches(panel).empty()) return false;
    panel.indices[0]=9999;
    if (!repair::patches(panel).empty()) return false;

    ShapeMeshInput collar;
    for (float z:{-10.f,0.f,.25f,10.f})
        for (int i=0;i<12;++i) {
            const float a=6.2831853f*i/12;
            collar.pos.push_back({5*std::cos(a),5*std::sin(a),z});
        }
    for (unsigned start:{0u,24u}) for (unsigned i=0;i<12;++i) {
        const auto a=start+i,b=start+(i+1)%12;
        collar.indices.insert(collar.indices.end(),{a,b,b+12,a,b+12,a+12});
    }
    patch=repair::patches(collar);
    if (patch.size()!=72) return false;
    for (auto v:patch) if (v<12 || v>=36) return false;
    auto intact=collar;
    intact.indices.insert(intact.indices.end(),patch.begin(),patch.end());
    if (!repair::patches(intact).empty()) return false;
    for (unsigned i=24;i<36;++i) collar.pos[i].z=3;
    if (!repair::patches(collar).empty()) return false;

    std::vector<std::uint16_t> gpu{3,7,6,4,3,6},cpu;
    const std::uint16_t local[]={0,1,2,1,3,2};
    const repair::List mapped{4,3,6,3,7,6};
    if (repair::extend({3,4,9},local,mapped,gpu,cpu) || gpu.size()!=6 || !cpu.empty()) return false;
    if (!repair::extend({3,4,7},local,mapped,gpu,cpu) ||
        cpu!=std::vector<std::uint16_t>{0,1,2,1,3,2,1,0,3}) return false;
    dcp::fits::LiveIndices live;
    live.init(gpu);
    return live.update(gpu,{dcp::fits::triangle(3,4,7)}) &&
           live.draw[6]==live.draw[7] && live.draw[7]==live.draw[8] &&
           live.update(gpu,{}) && live.draw==gpu;
}

bool CheckHoodedCape() {
    using namespace dc;
    constexpr unsigned rows=12,cols=9,ring=8,rings=4;
    for (const bool raised:{true,false}) {
        ShapeMeshInput sh;
        for (unsigned r=0;r<rows;++r) for (unsigned c=0;c<cols;++c) sh.pos.push_back({4.f*c-16.f,-9.f,14.f-7.f*r});
        for (unsigned r=0;r+1<rows;++r) for (unsigned c=0;c+1<cols;++c) {
            const unsigned a=r*cols+c,b=a+cols;
            sh.indices.insert(sh.indices.end(),{a,b,a+1,a+1,b,b+1});
        }
        const auto cape=unsigned(sh.pos.size());

        for (unsigned r=0;r<rings;++r) for (unsigned c=0;c<ring;++c) {
            const float t=6.2831853f*float(c)/ring;
            sh.pos.push_back(raised ? V3{8.f*std::sin(t),-1.f-8.f*std::cos(t),14.f+5.f*r} : V3{6.f*std::sin(t),-12.f-2.f*std::cos(t),9.f-3.f*r});
        }
        for (unsigned r=0;r+1<rings;++r) for (unsigned c=0;c<ring;++c) {
            const unsigned a=cape+r*ring+c,b=cape+r*ring+(c+1)%ring;
            sh.indices.insert(sh.indices.end(),{a,a+ring,b,b,a+ring,b+ring});
        }
        const auto count=unsigned(sh.pos.size());
        BoneSkin4 w{}; w.w[0]=1;
        sh.skin.assign(count,w);
        sh.skinPos=sh.pos;
        auto& weight=raised ? sh.hood : sh.cowl;
        weight.assign(count,0.f);
        for (unsigned i=cape+(raised ? ring : 0);i<count;++i) weight[i]=.9f;
        ShapeMeshInput trim;
        for (const float x:{-9.f,-7.f}) for (const float z:{-65.f,-73.f}) trim.pos.push_back({x,-9.f,z});
        trim.indices={0,1,2,2,1,3};
        ClothMesh m;
        ClothMeshInfo info;
        const auto kind=raised ? ClothMesh::kHoodUp : ClothMesh::kHoodDown;
        if (!m.build({sh,trim},info) || std::abs(m.zMax-14.f)>.01f || m.drawPart.size()!=count) return false;
        for (unsigned i=0;i<count;++i)
            if ((i>=cape ? m.drawPart[i]!=kind || m.shapes[0].verts[i].freeWeight!=0 : m.drawPart[i]!=0 && i!=4)) return false;
        for (const auto* ids:{&m.collarIndices,&m.contactIndices}) for (auto i:*ids) if (i>=cape) return false;

        auto swung=m.restPos;
        for (std::size_t i=0;i<swung.size();++i) swung[i].y-=.3f*std::max(0.f,-swung[i].z)*m.freeWeight[i];
        std::vector<V3> nrm,out,on,ot;
        m.computeProxyNormals(swung,nrm);
        m.reconstructShape(1,swung,nrm,out,on,ot);
        for (int k=0;k<3;++k) if (std::abs(len(out[k+1]-out[k])-len(trim.pos[k+1]-trim.pos[k]))>.02f) return false;
        if (out[1].y>out[0].y-1.f) return false;

        auto body=std::make_shared<ArmourSurface>();
        for (unsigned r=0;r<5;++r) for (unsigned c=0;c<11;++c)
            body->points.push_back({V3{6.f*c-30.f,-13.f,16.f-6.f*r},w,1,unsigned(body->points.size())});
        for (unsigned r=0;r<4;++r) for (unsigned c=0;c<10;++c) {
            const unsigned a=r*11+c,b=a+11;
            body->indices.insert(body->indices.end(),{a,b,a+1,a+1,b,b+1});
        }
        FrameInput in{};
        in.hasShell=in.manualFit=true;
        in.armour=body;
        in.armourMats.resize(1);
        M34 bone{};
        in.boneMats=&bone;
        in.boneMatCount=1;
        const MaskPose draw{sh.skin,&sh.skinPos,true,false,false,nullptr,false,nullptr,nullptr,&sh.skinPos};
        SimParams p;
        FaceContact pass;
        for (int i=0;i<30;++i) {
            StepStats st{};
            pass.pos=m.restPos;
            pass.normal=m.restNormal;
            pass.solve(m,in,p,.016f,st,&draw);
        }
        if (pass.drawShift.size()!=count) return false;
        float moved=0,most=0,least=1e9f;
        for (unsigned i=0;i<cape;++i) moved=std::max(moved,len(pass.drawShift[i]));
        for (unsigned i=cape;i<count;++i) {
            const float l=len(pass.drawShift[i]);
            if (!finite(pass.drawShift[i])) return false;
            most=std::max(most,l);
            least=std::min(least,l);
        }
        if (moved<1.f || (raised ? most>0.f : least<.5f || most>moved+.01f)) return false;
    }
    return true;
}

bool CheckEnclosedArmour() {
    using namespace dc;
    ClothMesh m;
    m.tris=m.contactIndices={0,1,2};
    m.freeWeight={1,1,1};
    m.restPos={{-6,-8,-4},{6,-8,-4},{0,-8,6}};
    m.restNormal.assign(3,V3{0,-1,0});
    m.shapes.resize(1);
    for (unsigned j=0;j<3;++j) {
        RenderBinding b; b.p0=j; b.freeWeight=1;
        m.shapes[0].verts.push_back(b);
    }
    BoneSkin4 w{};
    w.w[0]=1;
    const std::vector<BoneSkin4> weights(3,w);
    auto body=std::make_shared<ArmourSurface>();
    const std::vector<V3> rest{{-1,-9,-1},{1,-9,-1},{0,-9,1},{0,-7,-2},{2,-7,0},{-2,-7,0}};
    for (unsigned i=0;i<rest.size();++i) body->points.push_back({rest[i],w,22,i});
    body->indices={0,1,2, 1,0,3, 2,1,4, 0,2,5};
    body->findShoulderFeatures(rest);
    FrameInput in;
    in.hasShell=true;
    in.armour=body;
    in.armourMats={M34{}};
    FaceContact pass;
    SimParams p;
    p.faceContacts=false;
    p.hideClippingArmor=true;
    MaskPose draw{weights,nullptr};
    auto step=[&](size_t count) {
        StepStats st{};
        pass.pos=m.restPos;
        pass.normal=m.restNormal;
        pass.solve(m,in,p,.016f,st,&draw);
        auto& hits=pass.crossings[22];
        return hits.size()==count && std::binary_search(hits.begin(),hits.end(),
            dcp::fits::triangle(0,1,2))==(count==4);
    };
    if (!step(4)) return false;
    m.contactIndices.clear();
    if (!step(0)) return false;
    draw.patches=&m.tris;
    if (!step(4)) return false;
    for (auto& v:body->points) v.skin.y=-16-v.skin.y;
    if (!step(3)) return false;
    in.armourMats[0].m[0][3]=20;
    if (!step(0)) return false;
    in.armourMats[0].m[0][3]=0;
    p.hideClippingArmor=false;
    return step(0);
}

bool CheckPoseClearance() {
    using namespace dc;
    using namespace dc::face_contact;
    using namespace dcp::fits;
    if (armorKey(false,R"(\Data\Meshes\Armor\Blades\BladesArmor_0.nif)")!=
        armorKey(false,"armor/blades/bladesarmor_1.nif")) return false;
    const std::uint16_t map[]={0,3,4,6},global[]={0,3,6},local[]={0,1,2};
    if (partitionLocal(map,4,global,3) || !partitionLocal(map,4,local,3) ||
        partitionLocal(nullptr,4,local,3)) return false;
    unsigned seed=13;
    auto rnd=[&]() { seed=1664525u*seed+1013904223u; return (float(seed>>8)/8388608.f-1.f)*5.f; };
    for (int i=0;i<10000;++i) {
        Triangle c,a;
        for(auto& v:c.p) v={rnd(),rnd(),rnd()};
        for(auto& v:a.p) v={rnd(),rnd(),rnd()};
        V3 d=unitOr({rnd(),rnd(),rnd()},{0,-1,0});
        const float fast=LiftQuery(c,d).lift(a,.38f);
        const auto ref=requiredLift(c,a,d,.38f,1000.f);
        if (!std::isfinite(fast) || std::abs(fast-ref.lift)>.001f) return false;
    }
    const Triangle edge{{{-4,3,0},{4,3,0},{0,6,0}}};
    if (std::abs(faceDistance2(edge,{})-9.f)>1e-5f ||
        std::abs(faceDistance2(edge,{8,3,0})-16.f)>1e-5f) return false;
    const Neck n({0,0,20},{0,0,28});
    const Triangle f{{{-9,5.3f,15},{9,5.3f,15},{0,5.3f,25}}};
    if (n.inside(f,false) || !n.inside(f,true) || Neck({},{}).inside(f,true)) return false;
    ClothMesh m;
    m.shapes.resize(1);
    m.tris=m.collarIndices={0,1,2};
    m.freeWeight.assign(3,0);
    m.restPos={{-3,-8,6},{3,-8,6},{0,-8,12}};
    m.restNormal.assign(3,V3{0,-1,0});
    for(unsigned i=0;i<3;++i) {
        RenderBinding b;
        b.p0=i; b.freeWeight=0;
        m.shapes[0].verts.push_back(b);
    }
    auto body=std::make_shared<ArmourSurface>();
    BoneSkin4 w{}; w.w[0]=1;
    for(auto q:m.restPos) body->points.push_back({q+V3{0,-8,0},w,1,unsigned(body->points.size())});
    body->indices={0,1,2};
    FrameInput in{};
    in.hasShell=in.manualFit=true;
    in.armour=body;
    in.armourMats.resize(1);
    M34 bone{};
    in.boneMats=&bone;
    in.boneMatCount=1;
    const std::vector<BoneSkin4> weights(3,w);
    MaskPose draw{weights,&m.restPos,true,true};
    SimParams p;
    FaceContact pass;
    auto step=[&]() {
        StepStats st{};
        pass.pos=m.restPos;
        pass.normal=m.restNormal;
        pass.solve(m,in,p,.016f,st,&draw);
        return !st.faceBudgetHit;
    };
    if (!step() || pass.drawShift.size()!=3 || !pass.crossings.empty()) return false;

    if (!pass.drawTurn.empty()) return false;
    for(auto delta:pass.drawShift) if(std::abs(delta.y+8.38f)>.001f) return false;
    in.armourMats[0].m[1][3]=13;
    for(int i=0;i<40;++i) if(!step()) return false;
    if(!pass.drawShift.empty()) return false;
    in.armour.reset();
    in.shellBones[4].m[2][3]=20;
    in.shellBones[5].m[2][3]=28;
    bone.m[1][3]=8;
    for (float h:{10.f,22.f}) {
        bone.m[2][3]=h;
        if(!step() || pass.neckHits.size()!=1) return false;
    }
    bone.m[1][3]=0;
    if(!step() || !pass.neckHits.empty()) return false;
    draw.neck=false;
    bone.m[1][3]=8;
    return step() && pass.neckHits.empty();
}

bool CheckPeltAndStrain() {
    using namespace dc;
    ClothMesh m;
    m.shapes.resize(1);
    m.restPos={{-3,-8,0},{3,-8,0},{0,-8,6},{0,-8,4}};
    m.tris=m.collarIndices={0,1,3,0,3,2,1,2,3};
    m.restNormal.assign(4,{0,-1,0});
    m.freeWeight={0,0,0,1};
    for (unsigned i=0;i<4;++i) {
        RenderBinding b;
        b.p0=i; b.freeWeight=m.freeWeight[i];
        m.shapes[0].verts.push_back(b);
    }
    auto surface=std::make_shared<ArmourSurface>();
    BoneSkin4 w{}; w.w[0]=1;
    for (auto q:{V3{-.4f,-6,2},V3{.4f,-6,2},V3{0,-6,3}})
        surface->points.push_back({q,w,42,unsigned(surface->points.size())});
    surface->peltIndices={0,1,2};
    FrameInput in{};
    in.hasShell=true;
    in.armour=surface;
    in.armourMats.resize(1);
    M34 bone{};
    in.boneMats=&bone;
    in.boneMatCount=1;
    const std::vector<BoneSkin4> weights(4,w);
    MaskPose draw{weights,&m.restPos,true,false};
    SimParams p{};
    if (p.hideClippingArmor || p.hideCapeAtNeck) return false;
    p.hideClippingArmor=true;
    p.faceContacts=false;
    FaceContact pass;
    auto step=[&](float y,float x=0.f,float spike=0.f) {
        in.armourMats[0].m[1][3]=y;
        in.armourMats[0].m[0][3]=x;
        StepStats st{};
        pass.pos=m.restPos;
        pass.pos[3].y-=spike;
        pass.normal=m.restNormal;
        pass.solve(m,in,p,.033f,st,&draw);
        return !st.faceBudgetHit;
    };
    if (!step(0) || !step(0) || !pass.crossings.empty()) return false;
    if (!step(-5) || !step(-5) || pass.crossings[42].size()!=1) return false;
    if (!step(-5,15) || !pass.crossings.empty()) return false;
    if (!step(-5,0) || !step(0) || !step(0) || !pass.crossings.empty()) return false;
    p.hideClippingArmor=false;
    if (!step(-5) || !pass.crossings.empty()) return false;
    p.faceContacts=true;
    if (!step(-5) || pass.drawShift.empty() || pass.drawShift[3].y>=0) return false;
    pass.clear();
    if (!step(0,15,13) || pass.drawShift.size()!=4) return false;
    const auto tip=pass.pos[3]+pass.drawShift[3];
    if (len(tip-pass.pos[2]-pass.drawShift[2])>2.7f) return false;

    if (pass.drawTurn.size()!=4 || !(pass.drawTurn[3].w<.9999f)) return false;
    for (const auto& t:pass.drawTurn)
        if (std::abs(len2(t.axis)+t.w*t.w-1.f)>1e-4f || t.w<.7f) return false;
    if (!step(0,15) || !pass.drawShift.empty()) return false;
    return true;
}

bool CheckPosedSurface() {
    using namespace dc;
    SimParams params;
    if (params.hideClippingArmor || params.hideCapeAtNeck || !params.faceContacts || !params.steadyShoulders) return false;
    if (params.shoulderClampHeight!=22.5f || kClampMin!=0.f || kClampMax!=24.f ||

        !(kClampLow<=kClampMin) || !(kClampHigh>=kClampMax) || clampHeight(-100.f)!=kClampLow || clampHeight(100.f)!=kClampHigh ||
        clampHeight(std::nanf(""))!=kClampDefault || clampHeight(0)!=0) return false;

    if (shoulderMotion(-params.shoulderClampHeight)<=0 || shoulderMotion(-kClampMin)!=0 ||
        shoulderMotion(-8.f-kClampMax)!=1) return false;
    if (shoulderMotion(18)!=0 || shoulderMotion(0)!=0 ||
        shoulderMotion(-8)!=.5f || shoulderMotion(-16)!=1 || shoulderMotion(-50)!=1) return false;
    {
        auto near=[](V3 a,V3 b) { return len(a-b)<1e-4f; };
        if (TurnBetween({0,0,1},{0,0,3}).w!=1.f || TurnBetween({},{0,0,1}).w!=1.f ||
            !near(TurnBetween({0,0,2},{0,5,0}).apply({0,0,1}),{0,1,0}) ||
            !near(TurnBetween({0,0,2},{0,5,0}).apply({1,0,0}),{1,0,0}) ||
            !near(TurnBetween({0,0,1},{0,.5f,-.8660254f}).apply({0,0,1}),{0,1,0}) ||
            std::abs(len(TurnBetween({0,0,1},{1,1,1}).apply({3,-4,0}))-5.f)>1e-4f) return false;
        const auto small=TurnBetween({0,0,1},{0,std::sin(.3f),std::cos(.3f)});
        if (!near(small.apply({0,0,1}),{0,std::sin(.3f),std::cos(.3f)})) return false;
    }
    {
        if (!MirroredBasis({0,-1,0},{0,0,1},{1,0,0}) ||
             MirroredBasis({0,-1,0},{0,0,1},{-1,0,0}) ||
             MirroredBasis({0,0,0},{0,0,1},{0,0,0})) return false;
        const auto outer=PackFurBasis({0,-1,0},{0,0,1});
        const auto inner=PackFurBasis({0,1,0},{0,0,1});
        if(outer.normal[1]!=0 || inner.normal[1]!=255 || outer.tangent[2]!=255 ||
           outer.bx!=-1 || inner.bx!=1 || PackUnit(0.f)!=128) return false;
        ShapeMeshInput hide,shell;
        for(unsigned i=0;i<12;++i) hide.pos.push_back({float(i),float(i%2),0});
        hide.indices={0,1,2,2,1,3,4,5,6,6,5,7,8,9,10,10,9,11};
        shell.indices=hide.indices;
        for(size_t i=0;i<hide.indices.size();i+=3) shell.indices.insert(shell.indices.end(),
            {12+hide.indices[i],12+hide.indices[i+2],12+hide.indices[i+1]});
        for(int j=0;j<2;++j) for(auto q:hide.pos) shell.pos.push_back(q+V3{0,-1,0});
        std::vector<FurLink> links;
        if(!MatchFurShell(hide,shell,links) || links.size()!=24 ||
           links[17].primary!=5 || links[17].offset.y!=-1 || kLayeredFur>=1.f) return false;
        shell.indices.back()=0;
        if(MatchFurShell(hide,shell,links) || !links.empty()) return false;
        shell.indices.back()=21;
        shell.indices.insert(shell.indices.begin()+hide.indices.size(),{0,1,11});
        shell.indices.insert(shell.indices.end(),{12,23,13});
        for(auto& q:shell.pos) q.y+=1;
        for(unsigned i=0;i<4;++i) shell.pos.push_back(hide.pos[i]);
        std::vector<std::uint32_t> bridges;
        if(!MatchFurShell(hide,shell,links,&bridges) ||
           bridges!=std::vector<std::uint32_t>{18,39}) return false;
        shell.pos[0].z=1;
        if(!MatchFurShell(hide,shell,links,&bridges) || !bridges.empty()) return false;
        std::vector<M34> bones(2);
        bones[0].m[0][3]=12;
        bones[1].m[0][3]=16;
        M34 inverse;
        inverse.m[0][3]=-10;
        BoneSkin4 weights{{0,1},{.25f,.75f}};
        if(PoseHidePoint({1,0,0},weights,bones,inverse,{}).x!=6) return false;
        bones.clear();
        if(PoseHidePoint({1,0,0},weights,bones,inverse,{3,0,0}).x!=3) return false;
    }
    {
        const std::uint32_t burst[]={46,57,9}, reverse[]={57,46}, unrelated[]={9};
        if (layers::previousCloak(burst,46,57)!=46 || layers::previousCloak(reverse,46,57)!=57 ||
            layers::previousCloak(unrelated,46,57) || layers::previousCloak({},46,57) ||
            layers::previousCloak(burst,46,46) || layers::previousCloak(reverse,0,57)) return false;
    }
    {
        {
        const int item=0,other=0,p[4]{};
        using W=layers::WornPart;
        const W twice[]={{&item,&p[0],7,false},{&item,&p[1],7,false}};
        const W thrice[]={{&item,&p[0],7,false},{&item,&p[1],7,false},{&other,&p[2],7,false},{&item,&p[3],7,false}};
        const W parts[]={{&item,&p[0],7,false},{&item,&p[1],8,false}};
        const W shared[]={{&item,&p[0],7,false},{&item,&p[0],7,false}};
        const W firstHidden[]={{&item,&p[0],7,true},{&item,&p[1],7,false}};
        const W again[]={{&item,&p[0],7,false},{&item,&p[1],7,true}};
        if (layers::secondCopies(twice)!=2 || layers::secondCopies(thrice)!=10 || layers::secondCopies(parts) ||
            layers::secondCopies(shared) || layers::secondCopies(firstHidden) || layers::secondCopies(again) ||
            layers::secondCopies({})) return false;
        }
        if (!layers::referenceBody("3BA") || !layers::referenceBody("CBBE_0") ||
            layers::referenceBody("3BA cloak") || layers::referenceBody(nullptr)) return false;
        struct Layer {
            int bipedSlot;
            bool ready=true, builtIn=false, frozen=false, rigMode=false;
        } inner{16},outer{27},other{12};
        for (auto list:{std::array<Layer*,3>{&outer,&other,&inner},std::array<Layer*,3>{&inner,&outer,&other}}) {
            std::vector<int> order;
            auto step=[&](const Layer& c,bool capture,bool cover) {
                order.push_back(capture ? c.bipedSlot : cover ? -c.bipedSlot : 0);
            };
            layers::step(list,true,step);
            if (order.size()!=3 || order.back()!=-27 || std::count(order.begin(),order.end(),16)!=1) return false;
            order.clear();
            layers::step(list,false,step);
            if (order!=std::vector<int>{0,0,0}) return false;
            outer.frozen=true;
            order.clear();
            layers::step(list,true,step);
            if (order!=std::vector<int>{0,0,0}) return false;
            outer.frozen=false;
        }
    }
    BoneSkin4 w{}; w.w[0]=1;
    std::vector<BoneSkin4> weights(3,w);
    {
        std::vector<V3> rim(12,V3{0,2,24});
        rim.push_back({0,-15,-65});
        if (wrapsChest(rim)) return false;
        rim.back().z=-32;
        if (!wrapsChest(rim)) return false;
        if (!wrapsChest(std::vector<V3>(15,V3{6,11,-2}))) return false;
    }

    {
        ClothMesh shape;
        shape.shapes.resize(1);
        shape.restPos.resize(3);
        shape.tris={0,1,2};
        for (unsigned i=0;i<3;++i) {
            RenderBinding b;
            b.p0=i;
            shape.shapes[0].verts.push_back(b);
        }
        M34 toRef{};
        toRef.m[0][3]=12.f;
        LayerOffsets layers;
        if (!layers.build(shape,toRef,{{2,0,0},{0,-4,0},{0,0,2}})) return false;
        RenderBinding trim;
        trim.tri=0; trim.w0=.25f; trim.w1=.5f; trim.w2=.25f;
        if (len2(layers.at(shape,trim)-V3{.5f,-2,.5f})>1e-6f) return false;
        trim.tri=1;
        if (len2(layers.at(shape,trim))>0 || layers.build(shape,toRef,{})) return false;
    }
    for (bool upper:{true,false}) {
        ClothMesh m;
        m.shapes.resize(1);
        m.freeWeight.assign(3,0);
        m.restNormal.assign(3,V3{0,-1,0});
        m.restPos=upper ? std::vector<V3>{{9,-6,18},{19,-6,18},{14,-6,24}}
                        : std::vector<V3>{{-5,-10,-46},{5,-10,-46},{0,-10,-40}};
        m.tris={0,1,2};
        (upper ? m.collarIndices : m.contactIndices)=m.tris;
        for(unsigned i=0;i<3;++i) {
            RenderBinding b;
            b.p0=i; b.freeWeight=0;
            m.shapes[0].verts.push_back(b);
        }
        const V3 mid=(m.restPos[0]+m.restPos[1]+m.restPos[2])/3.f;
        auto a=std::make_shared<ArmourSurface>();
        for (V3 v: {V3{-.25f,-1,0},V3{.25f,-1,0},V3{0,1,.4f}})
            a->points.push_back({mid+v,w,1,unsigned(a->points.size())});
        (upper ? a->indices : a->skirtIndices)={0,1,2};
        FrameInput in{};
        in.armour=a; in.hasShell=true;
        in.armourMats.resize(1);
        M34 bone{};
        in.boneMats=&bone; in.boneMatCount=1;
        MaskPose pose{weights,&m.restPos,true,false,false};
        FaceContact pass;

        if (upper) {
            for (int i=1;i<2050;++i) a->indices.insert(a->indices.end(),{0,1,2});
        }
        for (float shift:{3.f,3.f,3.f,0.f,-2.f}) {
            in.armourMats[0].m[1][3]=shift;
            StepStats st{};
            pass.pos=m.restPos; pass.normal=m.restNormal;
            pass.solve(m,in,params,.016f,st,&pose);
            if (st.faceBudgetHit || !pass.crossings.empty() || !pass.neckHits.empty()) return false;
            if (shift>0.f) continue;
            if (pass.drawShift.size()!=3) return false;
            for (const auto v:pass.drawShift)
                if (!finite(v) || (v.y>shift-1.f && (!upper || v.z<2.4f))) return false;
        }
    }
    return true;
}

bool CheckAnimatedMasks() {
    using namespace dc;
    using namespace dc::face_contact;
    const Triangle c{{{-4,-8,-2},{4,-8,-2},{0,-8,4}}};
    const Triangle a{{{-1,-9,0},{1,-9,0},{0,-7,0}}};
    Triangle touch=a,miss=a,flat=a,degenerate=a;
    touch.p[2].y=-8;
    for (auto& v:miss.p) v.x+=8;
    for (auto& v:flat.p) v.y=-8;
    degenerate.p[1]=a.p[0];
    if (!crosses(c,a) || !crosses(a,c) || crosses(c,touch) || crosses(c,c) ||
        crosses(c,miss) || crosses(c,flat) || crosses(c,degenerate)) return false;

    Triangle tip=touch;
    tip.p[2].y+=.00017f;
    if (!crosses(c,tip)) return false;
    ClothMesh m;
    m.tris=m.contactIndices={0,1,2};
    m.freeWeight={1,1,1};
    m.restPos={c.p[0],c.p[1],c.p[2]};
    m.restNormal.assign(3,V3{0,-1,0});
    m.shapes.resize(1);
    for(unsigned i=0;i<3;++i) {
        RenderBinding b; b.p0=i; b.freeWeight=1;
        m.shapes[0].verts.push_back(b);
    }
    BoneSkin4 w{}; w.w[0]=1;
    auto body=std::make_shared<ArmourSurface>();
    for (unsigned i=0;i<3;++i) body->points.push_back({a.p[i],w,123,7+i});
    body->indices={0,1,2};
    FrameInput in;
    in.spine2World.m[2][3]=92;
    in.hasShell=true;
    in.armour=body;
    in.armourMats={in.spine2World};
    auto bone=in.spine2World;
    in.boneMats=&bone;
    in.boneMatCount=1;
    SimParams p;
    p.faceContacts=false;
    FaceContact pass;
    const std::vector<BoneSkin4> weights(3,w);
    p.hideClippingArmor=false;
    MaskPose pose{weights,&m.restPos};
    auto check=[&](bool hidden) {
        StepStats stats{};
        pass.pos=m.restPos;
        pass.normal=m.restNormal;
        pass.solve(m,in,p,1.f/60,stats,&pose);
        if (!hidden) return pass.crossings.empty();
        auto it=pass.crossings.find(123);
        return pass.crossings.size()==1 && it!=pass.crossings.end() &&
            it->second==std::vector<std::uint64_t>{dcp::fits::triangle(9,7,8)};
    };
    if (!check(false)) return false;
    p.hideClippingArmor=true;
    for(int i=0;i<180;++i) {
        in.armourMats[0].m[1][3]=i%3==0 ? 0.f : (i%3==1 ? 2.f : -2.f);
        if (!check(i%3==0)) return false;
    }
    in.armourMats[0]=in.spine2World;
    if (!check(true)) return false;
    p.faceContacts=true;
    if (!check(true) || pass.active) return false;
    body->points[2].skin.z=1.f;
    if (!check(false) || !pass.active) return false;
    body->points[2].skin.z=0.f;
    p.faceContacts=false;
    body->indices.swap(body->skirtIndices);
    if (!check(true)) return false;
    body->indices.swap(body->skirtIndices);
    m.contactIndices.swap(m.collarIndices);
    for (auto& b:m.shapes[0].verts) b.freeWeight=0;
    m.freeWeight={0,0,0};
    in.manualFit=true;
    if (!check(true)) return false;
    bone.m[1][3]=3;
    if (!check(false)) return false;
    bone=in.spine2World;
    in.tuckSides=4;
    if (!check(false)) return false;
    in.tuckSides=0;
    if (!check(true)) return false;
    in.hasShell=false;
    if (!check(false)) return false;
    in.hasShell=true;
    for(auto& pt:body->points) pt.shape=0;
    if (!check(false)) return false;
    for(auto& pt:body->points) pt.shape=123;
    if (!check(true)) return false;
    p.hideClippingArmor=false;
    return check(false);
}

bool CheckFaceContacts() {
    using namespace dc;
    using namespace dc::face_contact;
    Triangle c{{{-4,-8,-2},{4,-8,-2},{0,-8,4}}};
    Triangle a{{{-4,-8.5f,2},{4,-8.5f,2},{0,-8.5f,-4}}};
    const V3 back{0,-1,0};
    if (requiredLift(c,a,back,.3f,1.6f,false).lift!=0 ||
        std::abs(requiredLift(c,a,back,.3f,1.6f).lift-.8f)>.0001f ||
        !requiredLift(c,a,back,.3f,.5f).capped ||
        requiredLift(c,{},back,.3f,1.f).lift!=0) return false;
    ClothMesh m;
    m.tris=m.contactIndices={0,1,2};
    m.freeWeight={1,1,1,0};
    m.restPos={c.p[0],c.p[1],c.p[2],{0,-8,10}};
    m.restNormal.assign(4,back);
    m.shapes.resize(1);
    for (unsigned i=0;i<4;++i) {
        RenderBinding b{}; b.p0=i; b.freeWeight=m.freeWeight[i]; m.shapes[0].verts.push_back(b);
    }
    FaceContact pass;
    FrameInput in;
    in.spine2World.m[2][3]=92.f;
    SimParams p;
    auto run=[&](){
        StepStats stats{};
        pass.pos=m.restPos;
        pass.normal=m.restNormal;
        pass.solve(m,in,p,1.f/60,stats);
        return stats;
    };
    auto surface=std::make_shared<ArmourSurface>();
    BoneSkin4 w{}; w.w[0]=1;
    for (auto v:a.p) surface->points.push_back({v,w});
    surface->indices={0,1,2};
    in.armour=surface; in.hasShell=true;
    in.armourMats={in.spine2World};
    if (!run().armourHits || !pass.active || std::abs(pass.pos[0].y+8.8f)>.0001f) return false;
    in.armourMats[0].m[0][3]=30;
    if (run().armourHits || !(pass.pos[0].y>-8.8f && pass.pos[0].y<-8)) return false;
    in.armour.reset(); in.hasShell=false;
    run();
    if (pass.active) return false;
    auto& b=in.hipGear[0];
    b.c={0,-8,92}; b.half={.25f,.45f,10};
    b.ax[0]={.8f,0,-.6f}; b.ax[1]={0,1,0}; b.ax[2]={.6f,0,.8f};
    in.hipGearCount=1;
    for (int f=0;f<120;++f) {
        b.c.x=std::sin(.12f*float(f));
        auto st=run();
        if (!st.beltHits || st.faceBudgetHit || st.faceCapped || !pass.active) return false;
        for (int k=0;k<3;++k)
            if (pass.pos[k].y>-8.45f || pass.pos[k].y<-9.2f || pass.pos[k].x!=c.p[k].x) return false;
        if (pass.pos[3].y!=-8) return false;
    }

    b.c={0,-15,92};
    if (!run().beltHits || pass.pos[0].y>-15.45f) return false;
    p.faceContacts=false;
    run();
    return !pass.active;
}

bool CheckBindFit(const fs::path& path) {
    using namespace dc;
    std::vector<ShapeMeshInput> shapes;
    if (!LoadDcMesh(path,shapes)) return false;
    for (auto& v:shapes[0].pos) v.z-=92.f;
    ClothMesh m;
    ClothMeshInfo info;
    if (!m.build(shapes,info)) return false;
    FrameInput in{};
    in.spine2World.m[2][3]=92.f;
    in.hasShell=true; in.hasBindAlign=true;
    auto fit=[&](const Capsule* arm) {
        SheetSim sim;
        std::vector<V3> collar;
        in.shell=MakeSyntheticArmourShell(in.shellBones,arm);
        if (!in.shell || !sim.init(&m)) return collar;
        StepStats st{};
        sim.step(1.f/60,in,SimParams{},st);
        sim.collarRest(collar);
        return collar;
    };
    auto base=fit(nullptr);
    const Capsule arm{{13,-5,106},{22,-5,86},9,kColArm};
    auto raised=fit(&arm);
    if (base.empty() || base.size()!=raised.size()) return false;
    for (std::size_t i=0; i<base.size(); ++i)
        if (m.freeWeight[i]==0 && len(raised[i]-base[i])>.5f) return true;
    return false;
}

bool CheckAntiJitterAndSwing(const std::vector<dc::ShapeMeshInput>& shapes, const std::shared_ptr<dc::TorsoShell>& shell,
                             const dc::M34 shellBones[6]) {
    dc::ClothMesh mesh;
    dc::ClothMeshInfo info;
    auto copy = shapes;
    if (!mesh.build(copy, info)) return false;
    dc::SheetSim sheet;
    if (!sheet.init(&mesh)) return true;

    dc::M34 base{};
    if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;

    const float dts[5] = {1.0f / 40.0f, 1.0f / 53.9f, 1.0f / 60.0f, 1.0f / 106.0f, 1.0f / 144.0f};
    dc::SimParams p{};
    dc::SimParams pSteady = p;
    pSteady.gustStrength = 0.0f;
    dc::FrameInput in{};
    in.hasShell = shell != nullptr;
    in.shell = shell;
    in.hasRoot = true;
    dc::StepStats st{};
    std::vector<dc::V3> prevPos, curPos, nrm;
    float t = 0.0f, travel = 0.0f;
    float maxJump = 0.0f;
    for (int i = 0; i < 140; ++i) {
        const float dt = dts[i % 5];
        t += dt;
        travel += 280.0f * dt;
        dc::M34 body{};
        body.m[1][3] = travel;
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.simTime = t;
        sheet.step(dt, in, pSteady, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "anti-jitter")) return false;
        if (i >= 70 && prevPos.size() == curPos.size()) {
            for (std::size_t v = 0; v < curPos.size(); ++v) {
                if (mesh.freeWeight[v] <= 0.0f) continue;
                maxJump = std::max(maxJump, dc::len(curPos[v] - prevPos[v]));
            }
        }
        prevPos = curPos;
    }

    sheet.reset();
    float maxLat = 0.0f;
    float endLat = 0.0f;
    t = 0.0f;
    for (int i = 0; i < 120; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        const float yaw = (t < 0.25f) ? (3.14159265f * (t / 0.25f)) : 3.14159265f;
        const float c = std::cos(yaw), s = std::sin(yaw);
        dc::M34 body{};
        body.m[0][0] = c; body.m[0][1] = -s;
        body.m[1][0] = s; body.m[1][1] = c;
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "sword-swing")) return false;
        float avgX = 0.0f;
        int nHem = 0;
        for (std::size_t v = 0; v < curPos.size(); ++v) {
            if (mesh.dropFrac[v] < 0.8f) continue;
            avgX += curPos[v].x - mesh.restPos[v].x;
            ++nHem;
        }
        if (nHem > 0) {
            avgX = std::fabs(avgX / float(nHem));
            maxLat = std::max(maxLat, avgX);
            if (i == 119) endLat = avgX;
        }
    }

    sheet.reset();
    float z = 500.0f, vz = 0.0f;
    t = 0.0f;
    float maxFallJump = 0.0f;
    prevPos.clear();
    for (int i = 0; i < 150; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        if (t < 1.3f) {
            vz = std::max(vz - 550.0f * dt, -520.0f);
            z += vz * dt;
            in.inAir = true;
        } else {
            vz = (t < 1.42f) ? -120.0f * (1.0f - (t - 1.3f) / 0.12f) : 0.0f;
            z += vz * dt;
            in.inAir = false;
        }
        dc::M34 body{};
        body.m[2][3] = z;
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "freefall")) return false;
        if (t >= 1.28f && t <= 1.55f && prevPos.size() == curPos.size()) {
            for (std::size_t v = 0; v < curPos.size(); ++v) {
                if (mesh.freeWeight[v] <= 0.0f) continue;
                maxFallJump = std::max(maxFallJump, dc::len(curPos[v] - prevPos[v]));
            }
        }
        prevPos = curPos;
    }

    const bool ok = (maxJump < 1.0f) && (maxLat > 1.2f) && (endLat < maxLat * 0.85f) && (maxFallJump < 18.0f);
    std::printf("  1.25 physics check (jitter=%.2f, whip=%.2f->%.2f, landJump=%.2f): %s\n",
                maxJump, maxLat, endLat, maxFallJump, ok ? "PASS" : "FAIL");
    return ok;
}

bool CheckHipScabbardAndCollarFit() {
    dc::HipBox hb{};
    hb.c = {12.0f, -3.0f, -30.0f};
    hb.ax[0] = {1, 0, 0};
    hb.ax[1] = {0, 1, 0};
    hb.ax[2] = {0, 0, 1};
    hb.lim[0] = 3.5f;
    hb.lim[1] = 2.0f;
    hb.lim[2] = 14.0f;
    dc::V3 p{11.5f, -3.2f, -30.0f}, n{};
    const bool pushed = dc::pushOutHipBox(p, hb, 5.0f, n);
    if (!pushed || (p.x <= 11.5f && p.y >= -3.2f)) {
        std::cerr << "FAIL: side-hip scabbard push did not clear radially outward\n";
        return false;
    }

    std::vector<dc::V3> ring, flat;
    for (int i = 0; i < 12; ++i) {
        const float a = float(i) * (6.2831853f / 12.0f);
        ring.push_back({std::cos(a) * 8.0f, 2.0f + std::sin(a) * 8.0f, 20.0f});
        ring.push_back({std::cos(a) * 14.0f, 2.0f + std::sin(a) * 14.0f, 18.0f});
    }
    ring.push_back({0.0f, -10.0f, -25.0f});
    for (int ix = -2; ix <= 2; ++ix) {
        for (int iz = 0; iz < 5; ++iz) flat.push_back({float(ix) * 4.0f, -6.0f, 20.0f - float(iz) * 10.0f});
    }
    if (!dc::detectNeckHole(ring, {}, {})) {
        std::cerr << "FAIL: detectNeckHole missed collar ring\n";
        return false;
    }
    if (dc::detectNeckHole(flat, {}, {})) {
        std::cerr << "FAIL: detectNeckHole false positive on flat panel\n";
        return false;
    }

    const dc::V3 innerSide{8.0f, 2.0f, 20.0f};
    const dc::V3 innerFront{0.0f, 10.0f, 20.0f};
    const dc::V3 outerSide{18.0f, 2.0f, 20.0f};
    const dc::V3 outerFront{0.0f, 20.0f, 20.0f};
    const dc::V3 smallPt{1.0f, 2.0f, 20.0f};

    dc::Fitting fInX, fInY, fOutX, fOutY, fBothX, fBothY, fShrink;
    fInX.v[dc::Fitting::NeckInnerX] = 3.0f;
    fInY.v[dc::Fitting::NeckInnerY] = 3.0f;
    fOutX.v[dc::Fitting::NeckOuterX] = 3.0f;
    fOutY.v[dc::Fitting::NeckOuterY] = 3.0f;
    fBothX.v[dc::Fitting::NeckBothX] = 3.0f;
    fBothY.v[dc::Fitting::NeckBothY] = 3.0f;
    fShrink.v[dc::Fitting::NeckBothX] = -6.0f;

    const auto rInXS = fInX.at(innerSide), rInXF = fInX.at(innerFront);
    const auto rInYF = fInY.at(innerFront), rInYS = fInY.at(innerSide);
    const auto rOutXS = fOutX.at(outerSide), rOutYF = fOutY.at(outerFront);
    const auto rBothXS = fBothX.at(innerSide), rBothYF = fBothY.at(innerFront);
    const auto rShrinkS = fShrink.at(innerSide), rZeroSmall = fInY.at(smallPt);

    if (!(rInXS.x > innerSide.x + 1.0f && std::fabs(rInXS.y - innerSide.y) < 1e-3f &&
          std::fabs(rInXF.x - innerFront.x) < 1e-3f && std::fabs(rInXF.y - innerFront.y) < 1e-3f)) {
        std::cerr << "FAIL: NeckInnerX did not isolate X expansion\n";
        return false;
    }
    if (!(rInYF.y > innerFront.y + 1.0f && std::fabs(rInYF.x - innerFront.x) < 1e-3f &&
          std::fabs(rInYS.x - innerSide.x) < 1e-3f && std::fabs(rInYS.y - innerSide.y) < 1e-3f)) {
        std::cerr << "FAIL: NeckInnerY did not isolate Y expansion\n";
        return false;
    }
    if (!(rOutXS.x > outerSide.x + 1.0f && rOutYF.y > outerFront.y + 1.0f &&
          rBothXS.x > innerSide.x + 1.0f && rBothYF.y > innerFront.y + 1.0f)) {
        std::cerr << "FAIL: NeckOuter/NeckBoth X/Y did not expand opening\n";
        return false;
    }
    if (!(rShrinkS.x >= 2.0f && rShrinkS.x < innerSide.x)) {
        std::cerr << "FAIL: NeckBothX shrink inverted sign or failed to shrink\n";
        return false;
    }
    if (!(std::fabs(rZeroSmall.x - smallPt.x) < 1e-3f && std::fabs(rZeroSmall.y - smallPt.y) < 1e-3f)) {
        std::cerr << "FAIL: zero delta on small-radius neck vertex moved point\n";
        return false;
    }

    {
        dc::V3 prevN{};
        bool havePrev = false;
        float maxFlipDeg = 0.0f;
        for (int s = 0; s <= 40; ++s) {
            const float x = 7.0f + float(s) * 0.2f;
            dc::V3 pt{x, -4.5f, -30.0f};
            dc::V3 hn{};
            if (dc::pushOutHipBox(pt, hb, 5.0f, hn)) {
                if (havePrev) {
                    const float cs = std::clamp(dc::dot(prevN, hn), -1.0f, 1.0f);
                    maxFlipDeg = std::max(maxFlipDeg, std::acos(cs) * 57.29578f);
                }
                prevN = hn;
                havePrev = true;
            }
        }
        if (!havePrev || maxFlipDeg > 35.0f) {
            std::cerr << "FAIL: pushOutHipBox corner normal flipped by " << maxFlipDeg << " deg\n";
            return false;
        }
    }
    std::printf("  1.25 scabbard radial push & X/Y collar opening fit: PASS\n");
    return true;
}

bool CheckShoulderClearance() {
    constexpr float plateY = -16.0f;
    dc::BoneSkin4 weight{};
    weight.w[0] = 1.0f;
    auto plate = std::make_shared<dc::ArmourSurface>();
    plate->points = {
        {{-14, plateY,  3}, weight, 1, 0}, {{14, plateY,  3}, weight, 1, 1},
        {{ 14, plateY, 17}, weight, 1, 2}, {{-14, plateY, 17}, weight, 1, 3}
    };
    plate->indices = {0, 1, 2, 0, 2, 3};

    dc::ClothMesh mesh;
    mesh.restPos = {{-10, -17, 7}, {10, -17, 7}, {10, -17, 13}, {-10, -17, 13}};
    mesh.restNormal.assign(4, dc::V3{0, -1, 0});
    mesh.freeWeight.assign(4, 0.0f);
    mesh.dropFrac.assign(4, 0.0f);
    mesh.collarIndices = plate->indices;
    auto& pins = mesh.shapes.emplace_back();
    pins.verts.resize(4);
    for (unsigned i = 0; i < 4; ++i) pins.verts[i].p0 = i;
    const std::vector<dc::BoneSkin4> weights(4, weight);
    const dc::MaskPose draw{weights, &mesh.restPos, true, false, false,
                            nullptr, false, nullptr, nullptr, &mesh.restPos};
    dc::M34 shoulder{};
    dc::FrameInput in{};
    in.hasShell = true;
    in.armour = plate;
    in.armourMats = {dc::M34{}};
    in.boneMats = &shoulder;
    in.boneMatCount = 1;
    auto& box = in.outerGear[0];
    box.c = {0, -16.5f, 10};
    box.ax[0] = {1, 0, 0};
    box.ax[1] = {0, 1, 0};
    box.ax[2] = {0, 0, 1};
    box.half = {12, 1.5f, 5};
    box.tag = 42;
    dc::SimParams p{};
    p.faceContacts = p.outerGearSandwich = true;
    dc::FaceContact fc;
    auto frame = [&](float motion, bool gear) {
        shoulder.m[1][3] = motion;
        in.outerGearCount = gear ? 1u : 0u;
        dc::StepStats stats{};
        stats.clearanceCount = in.outerGearCount;
        stats.clearances[0].tag = box.tag;
        fc.pos = mesh.restPos;
        fc.normal = mesh.restNormal;
        fc.solve(mesh, in, p, 1.0f / 30.0f, stats, &draw);
        fc.restGear(in, p, stats);
        const float room = stats.clearances[0].neededOutward;
        for (unsigned i = 0; i < 4; ++i) {
            const auto shift = i < fc.drawShift.size() ? fc.drawShift[i] : dc::V3{};
            const float y = shoulder.point(mesh.restPos[i] + shift).y;
            if (!(y < plateY && (!gear || box.c.y + box.half.y - room <= y))) {
                std::cerr << "FAIL: shoulder pin " << i << " motion=" << motion
                          << " gear=" << gear << " y=" << y << " plate=" << plateY << " room=" << room << '\n';
                return false;
            }
        }
        return true;
    };

    if (!frame(0, false) || !frame(3, false) || !frame(3, true)) return false;
    std::printf("  Moving shoulder pins and upper-back gear clearance: PASS\n");

    in.hipGearCount=1;
    auto& pouch=in.hipGear[0];
    pouch=box;
    pouch.tag=43;
    pouch.c={0,-19.f,10.f};
    pouch.half={6.f,1.f,2.f};
    pouch.isBolt=true;
    for (bool armed:{false,true}) {
        if (!frame(0.f,armed)) return false;
        for (size_t i=0;i<4;++i) {
            if (i>=fc.drawShift.size() || !(mesh.restPos[i].y+fc.drawShift[i].y < -20.f)) {
                std::cerr<<"FAIL: bolt case through cloth, vertex "<<i<<"\n";
                return false;
            }
        }
    }
    std::printf("  Bolt case below cloth and outer gear: PASS\n");
    return true;
}

bool CheckHeldLimbCrossing() {
    dc::ClothMesh mesh;
    for (float z : {12.f, 2.f, -8.f})
        for (float x : {-10.f, 0.f, 10.f}) mesh.restPos.push_back({x, -16.f, z});
    mesh.freeWeight.assign(9, 1.f);
    mesh.ok = true;
    dc::SheetSim sheet;
    if (!sheet.init(&mesh)) return false;
    dc::SimParams p{};
    p.gearMargin = p.limbMargin = 0.f;
    dc::FrameInput in{};
    in.outerGearCount = 1;
    auto& gear = in.outerGear[0];
    gear.c = {0, -17, 2};
    gear.half = {5, 1, 5};
    gear.ax[0] = {1, 0, 0};
    gear.ax[1] = {0, 1, 0};
    gear.ax[2] = {0, 0, 1};
    dc::StepStats stats{};

    for (float y : {-15.97f, -16.03f, -15.97f}) {
        in.capsules = {{{0, y, -6}, {0, y, 10}, 5.f, dc::kColArm}};
        sheet.step(.001f, in, p, stats);
        const auto q = sheet.positions()[4];
        if (!stats.sandwichedVerts || !(q.y <= y - 7.49f && stats.heldShakeLimb < .25f)) {
            std::cerr << "FAIL: held cloth switched sides at arm axis y=" << y << " cloth=" << q.y << '\n';
            return false;
        }
    }
    in.capsules.assign(2, dc::Capsule{{-8, -16, 11}, {8, -16, 11}, 8.f, dc::kColLeg | dc::kColMount});
    sheet.step(.001f, in, p, stats);
    const float lift = sheet.positions()[4].z - mesh.restPos[4].z;
    if (!(lift > 0.f && lift <= 14.01f)) {
        std::cerr << "FAIL: stacked saddle lift " << lift << '\n';
        return false;
    }
    const dc::V3 up{0,0,1};
    const auto center=dc::mountPush({0,0,10},up,20,16);
    const auto edge=dc::mountPush({18,0,5},up,20,16);
    const auto below=dc::mountPush({19,0,-19},up,20,16);
    if (std::abs(center.z-10.f)>.01f || edge.x<=0.f || edge.z>=center.z ||
        dc::len2(below)>0.f || dc::mountGrip(12.f)!=1.f || dc::mountGrip(30.f)!=0.f) return false;
    dc::Capsule horse[4];
    if (dc::MountColliders({0,-72,115},{0,-33,114},{0,11,107},{-13,-55,95},
                            {13,-55,95},{1,-1,135},horse)!=4) return false;
    if (!(horse[0].a.z+horse[0].r>horse[1].a.z+horse[1].r &&
          horse[0].a.z+horse[0].r>128.f && horse[3].a.z+horse[3].r>134.f)) return false;
    std::printf("  Gear-held limb crossing, rump, flank and saddle lift: PASS\n");
    return true;
}

bool CheckWetTimeSkip() {
    dc::GameTimeTracker clk;
    const float dt60 = 1.0f / 60.0f;
    const float day1Step = dt60 * 20.0f / 86400.0f;
    const float hour1Step = dt60 * 20.0f / 3600.0f;

    float d = 1.0f, h = 23.95f;
    if (clk.step(d, h, 20.0f, dt60) != 0.0f) { std::cerr << "FAIL: init returned non-zero skip\n"; return false; }
    for (int i = 0; i < 1200; ++i) {
        d += day1Step;
        h += hour1Step;
        if (h >= 24.0f) h -= 24.0f;
        if (clk.step(d, h, 20.0f, dt60) != 0.0f) {
            std::cerr << "FAIL: false skip on Day 1 normal play at i=" << i << "\n";
            return false;
        }
    }
    clk.reset();
    float dBig = 10000.0f, hBig = 23.95f;
    clk.step(dBig, hBig, 20.0f, dt60);
    for (int i = 0; i < 1200; ++i) {
        dBig += day1Step;
        hBig += hour1Step;
        if (hBig >= 24.0f) hBig -= 24.0f;
        if (clk.step(dBig, hBig, 20.0f, dt60) != 0.0f) {
            std::cerr << "FAIL: false skip on Day 10000 normal play at i=" << i << "\n";
            return false;
        }
    }

    dc::WetParams dryOut;
    for (float ts : {20.0f, 6.0f, 0.0f}) {
        for (float hours : {1.0f, 24.0f}) {
            clk.reset();
            clk.step(10.0f, 12.0f, ts, dt60);
            const float skip = clk.step(10.0f + hours / 24.0f, std::fmod(12.0f + hours, 24.0f), ts, dt60);
            const float wAfter = dc::stepWetness(1.0f, dt60, skip, 0.0f, dryOut);
            if (!(skip > 120.0f && wAfter == 0.0f)) {
                std::cerr << "FAIL: wait " << hours << "h at ts=" << ts << " gave skip=" << skip << " wet=" << wAfter << "\n";
                return false;
            }
        }
    }

    clk.reset();
    float df = 5.0f, hf = 8.0f;
    float wUnpaused = 1.0f;
    clk.step(df, hf, 20.0f, 1.0f / 120.0f);
    for (int i = 0; i < 120; ++i) {
        df += (1.0f / 24.0f) / 120.0f;
        hf += 1.0f / 120.0f;
        const float skip = clk.step(df, hf, 20.0f, 1.0f / 120.0f);
        wUnpaused = dc::stepWetness(wUnpaused, 1.0f / 120.0f, skip, 0.0f, dryOut);
    }
    if (wUnpaused != 0.0f) {
        std::cerr << "FAIL: unpaused fast wait left wetness=" << wUnpaused << "\n";
        return false;
    }

    clk.reset();
    clk.step(3.0f, 10.0f, 20.0f, dt60);
    const float skipFwd = clk.step(3.0f, 14.0f, 20.0f, dt60);
    if (dc::stepWetness(1.0f, dt60, skipFwd, 0.0f, dryOut) != 0.0f) {
        std::cerr << "FAIL: forward gamehour jump did not dry cape\n";
        return false;
    }
    if (clk.step(3.0f, 6.0f, 20.0f, dt60) != 0.0f) {
        std::cerr << "FAIL: backward 8h jump produced skip\n";
        return false;
    }
    clk.step(3.0f, 20.0f, 20.0f, dt60);
    if (clk.step(3.0f, 5.0f, 20.0f, dt60) != 0.0f) {
        std::cerr << "FAIL: backward 15h jump (20->5) produced skip\n";
        return false;
    }

    dc::WetParams rainOpen = dryOut;
    rainOpen.raining = true;
    rainOpen.rainIntensity = 1.0f;
    rainOpen.skyExposure = 1.0f;
    dc::WetParams rainIndoors = rainOpen;
    rainIndoors.inInterior = true;
    dc::WetParams rainRoof = rainOpen;
    rainRoof.skyExposure = 0.0f;
    if (dc::stepWetness(1.0f, dt60, 180.0f, 0.0f, rainIndoors) != 0.0f ||
        dc::stepWetness(1.0f, dt60, 180.0f, 0.0f, rainRoof) != 0.0f) {
        std::cerr << "FAIL: sheltered wait in rain did not dry\n";
        return false;
    }
    if (std::fabs(dc::stepWetness(0.0f, dt60, 180.0f, 0.0f, rainOpen) - rainOpen.rainMaxWet) > 1e-4f) {
        std::cerr << "FAIL: open rain wait did not soak to rainMaxWet\n";
        return false;
    }
    if (dc::stepWetness(1.0f, dt60, 180.0f, 0.8f, dryOut) < 0.99f) {
        std::cerr << "FAIL: waiting in water dried cape\n";
        return false;
    }

    clk.reset();
    if (clk.step(1.0f, 1.0f, 20.0f, dt60) != 0.0f) {
        std::cerr << "FAIL: post-reset first step returned non-zero\n";
        return false;
    }
    std::printf("  Wetness game-time skip drying: PASS\n");
    return true;
}

bool CheckUnderwaterAndWetSmoothness(const std::vector<dc::ShapeMeshInput>& shapes,
                                     const std::shared_ptr<dc::TorsoShell>& shell,
                                     const dc::M34 shellBones[6]) {
    dc::ClothMesh mesh;
    dc::ClothMeshInfo info;
    auto copy = shapes;
    if (!mesh.build(copy, info)) return false;
    dc::SheetSim sheet;
    if (!sheet.init(&mesh)) return true;

    dc::M34 base{};
    if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;

    auto maxLinkBendDeg = [&]() {
        const auto& g = sheet.grid();
        const auto& gp = g.positions();
        const std::size_t C = sheet.cols(), R = sheet.rows();
        float maxDeg = 0.0f;
        for (std::size_t c = 0; c < C; ++c) {
            for (std::size_t r = 1; r + 1 < R; ++r) {
                const std::size_t i0 = r * C + c - C, i1 = r * C + c, i2 = r * C + c + C;
                if (i2 >= gp.size() || !g.isFree(i0) || !g.isFree(i1) || !g.isFree(i2)) continue;
                const dc::V3 a = gp[i1] - gp[i0], b = gp[i2] - gp[i1];
                const float la = dc::len(a), lb = dc::len(b);
                if (la < 0.1f || lb < 0.1f) continue;
                const float cs = std::clamp(dc::dot(a, b) / (la * lb), -1.0f, 1.0f);
                maxDeg = std::max(maxDeg, std::acos(cs) * 57.29578f);
            }
        }
        return maxDeg;
    };

    dc::SimParams p{};
    dc::FrameInput in{};
    in.hasShell = shell != nullptr;
    in.shell = shell;
    in.hasRoot = true;
    in.waterZ = 250.0f;
    in.wetness = 1.0f;
    dc::StepStats st{};
    std::vector<dc::V3> curPos, nrm;

    const float pitch = 80.0f * (3.14159265f / 180.0f);
    const float cp = std::cos(pitch), sp = std::sin(pitch);
    dc::M34 swimRot{};
    swimRot.m[1][1] = cp;  swimRot.m[1][2] = sp;
    swimRot.m[2][1] = -sp; swimRot.m[2][2] = cp;

    float t = 0.0f, travel = 0.0f, worstClip = 0.0f, swimMaxBend = 0.0f;
    for (int i = 0; i < 90; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        travel += 180.0f * dt;
        dc::M34 body = swimRot;
        body.m[1][3] = travel;
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.hipGearCount = 1;
        in.hipGear[0].ax[0] = body.vec({1, 0, 0});
        in.hipGear[0].ax[1] = body.vec({0, 1, 0});
        in.hipGear[0].ax[2] = body.vec({0, 0, 1});
        in.hipGear[0].half = {1.8f, 2.2f, 14.0f};
        in.hipGear[0].tag = 9;
        in.hipGear[0].c = in.spine2World.point({-10.0f, -8.5f, -24.0f});
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "underwater-swim")) return false;
        if (i >= 15) {
            const auto& gp = sheet.grid().positions();
            const auto& gr = sheet.grid().restPositions();
            for (std::size_t k = 0; k < gp.size(); ++k) {
                if (!sheet.grid().isFree(k)) continue;
                worstClip = std::max(worstClip, gp[k].y - gr[k].y);
            }
            swimMaxBend = std::max(swimMaxBend, maxLinkBendDeg());
        }
    }

    for (int i = 0; i < 90; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        const float yaw = 1.5707963f * std::sin(3.0f * float(i) * dt);
        const float cy = std::cos(yaw), sy = std::sin(yaw);
        dc::M34 yawRot{};
        yawRot.m[0][0] = cy; yawRot.m[0][1] = -sy;
        yawRot.m[1][0] = sy; yawRot.m[1][1] = cy;
        dc::M34 body = yawRot.mul(swimRot);
        body.m[1][3] = travel;
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.hipGear[0].ax[0] = body.vec({1, 0, 0});
        in.hipGear[0].ax[1] = body.vec({0, 1, 0});
        in.hipGear[0].ax[2] = body.vec({0, 0, 1});
        in.hipGear[0].c = in.spine2World.point({-10.0f, -8.5f, -24.0f});
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "underwater-rotate")) return false;
        const auto& gp = sheet.grid().positions();
        const auto& gr = sheet.grid().restPositions();
        for (std::size_t k = 0; k < gp.size(); ++k) {
            if (!sheet.grid().isFree(k)) continue;
            worstClip = std::max(worstClip, gp[k].y - gr[k].y);
        }
        swimMaxBend = std::max(swimMaxBend, maxLinkBendDeg());
    }

    sheet.reset();
    in.waterZ = 250.0f;
    in.wetness = 1.0f;
    in.hipGearCount = 0;
    float minHemY = 1e30f, maxHemY = -1e30f, minHemX = 1e30f, maxHemX = -1e30f;
    std::size_t hemNode = 0;
    {
        const auto& gr = sheet.grid().restPositions();
        float bestScore = -1e30f;
        for (std::size_t k = 0; k < gr.size(); ++k) {
            if (!sheet.grid().isFree(k)) continue;
            const float score = -gr[k].z - std::fabs(gr[k].x) * 2.0f;
            if (score > bestScore) { bestScore = score; hemNode = k; }
        }
    }
    const float restHemY = sheet.grid().restPositions()[hemNode].y;
    t = 0.0f;
    for (int i = 0; i < 120; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        dc::M34 body{};
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "underwater-hover")) return false;
        if (i >= 30) {
            const auto& gp = sheet.grid().positions();
            const auto& gr = sheet.grid().restPositions();
            for (std::size_t k = 0; k < gp.size(); ++k) {
                if (!sheet.grid().isFree(k)) continue;
                worstClip = std::max(worstClip, gp[k].y - gr[k].y);
            }
            swimMaxBend = std::max(swimMaxBend, maxLinkBendDeg());
            minHemY = std::min(minHemY, gp[hemNode].y);
            maxHemY = std::max(maxHemY, gp[hemNode].y);
            minHemX = std::min(minHemX, gp[hemNode].x);
            maxHemX = std::max(maxHemX, gp[hemNode].x);
        }
    }
    const float floatLift = restHemY - maxHemY;
    const float floatRange = std::hypot(maxHemY - minHemY, maxHemX - minHemX);

    sheet.reset();
    in.waterZ = -1e30f;
    in.hipGearCount = 0;
    in.wetness = 1.0f;
    t = 0.0f;
    travel = 0.0f;
    float wetMaxBend = 0.0f;
    for (int i = 0; i < 120; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        if (i < 60) travel += 320.0f * dt;
        dc::M34 body{};
        body.m[1][3] = travel;
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "wet-smooth")) return false;
        if (i >= 15) wetMaxBend = std::max(wetMaxBend, maxLinkBendDeg());
    }

    sheet.reset();
    in.wetness = 0.0f;
    in.hipGearCount = 1;
    in.hipGear[0].ax[0] = {1, 0, 0};
    in.hipGear[0].ax[1] = {0, 1, 0};
    in.hipGear[0].ax[2] = {0, 0, 1};
    in.hipGear[0].half = {1.8f, 2.2f, 14.0f};
    in.hipGear[0].tag = 9;
    std::vector<dc::V3> prevHip;
    float scbJitter = 0.0f;
    t = 0.0f;
    for (int i = 0; i < 60; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        dc::M34 body{};
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.hipGear[0].c = in.spine2World.point({-10.0f + std::sin(float(i) * 0.9f), -8.5f, -24.0f});
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(curPos, nrm);
        if (!CheckFinite(curPos, "scabbard-jitter")) return false;
        if (i >= 15 && prevHip.size() == curPos.size()) {
            for (std::size_t v = 0; v < curPos.size(); ++v) {
                if (mesh.freeWeight[v] <= 0.0f || mesh.restPos[v].x > -4.0f || mesh.restPos[v].z > -8.0f) continue;
                scbJitter = std::max(scbJitter, dc::len(curPos[v] - prevHip[v]));
            }
        }
        prevHip = curPos;
    }

    sheet.reset();
    dc::FaceContact fc;
    in.waterZ = -1e30f;
    in.wetness = 1.0f;
    in.hipGearCount = 1;
    in.hipGear[0].ax[0] = {1, 0, 0};
    in.hipGear[0].ax[1] = {0, 1, 0};
    in.hipGear[0].ax[2] = {0, 0, 1};
    in.hipGear[0].half = {1.8f, 2.2f, 14.0f};
    in.hipGear[0].tag = 9;
    std::vector<dc::V3> prevWetScb, prevSheetScb;
    float wetScbJit = 0.0f, wetSheetJit = 0.0f;
    std::uint32_t wetScbCapped = 0, wetBeltHits = 0;
    int worstWetFrame = -1;
    t = 0.0f;
    for (int i = 0; i < 120; ++i) {
        const float dt = 1.0f / 60.0f;
        t += dt;
        dc::M34 body{};
        in.rootWorld = body;
        in.spine2World = body.mul(base);
        for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
        in.hipGear[0].c = in.spine2World.point({-10.0f, -8.5f, -24.0f});
        in.simTime = t;
        sheet.step(dt, in, p, st);
        sheet.writeLocal(fc.pos, fc.normal);
        const auto sheetPos = fc.pos;
        dc::StepStats fcSt{};
        fc.solve(mesh, in, p, dt, fcSt);
        wetScbCapped += fcSt.faceCapped;
        if (i >= 60) wetBeltHits += fcSt.beltHits;
        if (!CheckFinite(fc.pos, "wet-scabbard-fc")) return false;
        if (i >= 60 && prevWetScb.size() == fc.pos.size()) {
            for (std::size_t v = 0; v < fc.pos.size(); ++v) {
                if (mesh.freeWeight[v] <= 0.0f || mesh.restPos[v].x > -4.0f || mesh.restPos[v].z > -8.0f) continue;
                const float df = dc::len(fc.pos[v] - prevWetScb[v]);
                const float ds = dc::len(sheetPos[v] - prevSheetScb[v]);
                if (df > wetScbJit) { wetScbJit = df; worstWetFrame = i; }
                wetSheetJit = std::max(wetSheetJit, ds);
            }
        }
        prevWetScb = fc.pos;
        prevSheetScb = sheetPos;
    }

    std::printf("  Underwater & wet smoothness (clip=%.2f, swimBend=%.1f deg, wetBend=%.1f deg, floatLift=%.2f, floatRange=%.2f, scbJit=%.2f, wetScb=%.3f [sheet=%.3f f=%d belt=%u cap=%u]): ",
                worstClip, swimMaxBend, wetMaxBend, floatLift, floatRange, scbJitter, wetScbJit, wetSheetJit, worstWetFrame, wetBeltHits, wetScbCapped);
    if (worstClip > 0.5f || swimMaxBend > 55.0f || wetMaxBend > 68.0f || floatLift < 5.0f || floatRange < 3.0f ||
        scbJitter >= 1.2f || wetScbJit >= 0.16f || wetScbCapped > 0) {
        std::printf("FAIL\n");
        std::cerr << "FAIL: underwater/wet/scabbard check exceeded limit (clip<=0.5, swimBend<=55, wetBend<=68, floatLift>=5, floatRange>=3, scbJit<1.2, wetScb<0.16, cap=0)\n";
        return false;
    }
    std::printf("PASS\n");
    return true;
}

bool CheckMeshSubdivide(const std::vector<dc::ShapeMeshInput>& shapes,
                        const std::shared_ptr<dc::TorsoShell>& shell,
                        const dc::M34 shellBones[6]) {
    dc::subdivide::BufferLayout lay{};
    lay.stride = 44;
    lay.posFloat = true;
    lay.posHasW = true;
    lay.uv = 16;
    lay.normal = 20;
    lay.tangent = 24;
    lay.color = 28;
    lay.skin = 32;

    const dc::V3 coords[8] = {
        {-10.0f, -6.0f, 0.0f}, {0.0f, -8.0f, 0.0f}, {-10.0f, -6.0f, -20.0f}, {0.0f, -8.0f, -20.0f},
        {0.0f, -8.0f, 0.0f}, {10.0f, -6.0f, 0.0f}, {0.0f, -8.0f, -20.0f}, {10.0f, -6.0f, -20.0f},
    };
    const float uvs[8][2] = {
        {0.0f, 0.0f}, {0.5f, 0.0f}, {0.0f, 1.0f}, {0.5f, 1.0f},
        {0.55f, 0.0f}, {1.0f, 0.0f}, {0.55f, 1.0f}, {1.0f, 1.0f},
    };
    dc::ShapeMeshInput smi{};
    smi.name = "seam_test";
    smi.skinPos.assign(coords, coords + 8);
    smi.pos = smi.skinPos;
    smi.normal.assign(8, dc::V3{0.0f, -1.0f, 0.0f});
    smi.tangent.assign(8, dc::V3{1.0f, 0.0f, 0.0f});
    smi.anchorWeight = {1, 1, 0, 0, 1, 1, 0, 0};
    smi.skin.resize(8);
    for (int i = 0; i < 8; ++i) {
        smi.skin[i].bone[0] = std::uint16_t(i % 2);
        smi.skin[i].w[0] = 0.7f;
        smi.skin[i].bone[1] = std::uint16_t((i + 1) % 3 + 1);
        smi.skin[i].w[1] = 0.3f;
    }
    std::vector<std::uint8_t> bytes(8 * lay.stride, 0);
    std::vector<std::uint8_t> drivePal(8, 3u);
    std::vector<std::uint8_t> mirrored(8, 0u);
    for (int i = 0; i < 8; ++i) {
        std::uint8_t* vp = bytes.data() + std::size_t(i) * lay.stride;
        dc::subdivide::WriteBufPos(vp, coords[i], true);
        const float bx = 0.0f;
        std::memcpy(vp + 12, &bx, 4);
        const std::uint16_t huv[2] = {dc::cut::toHalf(uvs[i][0]), dc::cut::toHalf(uvs[i][1])};
        std::memcpy(vp + lay.uv, huv, 4);
        vp[lay.normal + 0] = dc::subdivide::PackSNorm8(0.0f);
        vp[lay.normal + 1] = dc::subdivide::PackSNorm8(-1.0f);
        vp[lay.normal + 2] = dc::subdivide::PackSNorm8(0.0f);
        vp[lay.normal + 3] = dc::subdivide::PackSNorm8(0.0f);
        vp[lay.tangent + 0] = dc::subdivide::PackSNorm8(1.0f);
        vp[lay.tangent + 1] = dc::subdivide::PackSNorm8(0.0f);
        vp[lay.tangent + 2] = dc::subdivide::PackSNorm8(0.0f);
        vp[lay.tangent + 3] = dc::subdivide::PackSNorm8(1.0f);
        vp[lay.color + 0] = std::uint8_t(100 + i * 10);
        vp[lay.color + 1] = 128;
        vp[lay.color + 2] = 200;
        vp[lay.color + 3] = 255;
        const std::uint16_t hw[4] = {dc::cut::toHalf(0.7f), dc::cut::toHalf(0.3f), 0, 0};
        const std::uint8_t bi[4] = {std::uint8_t(i % 2), std::uint8_t((i + 1) % 3 + 1), 0, 0};
        std::memcpy(vp + lay.skin, hw, 8);
        std::memcpy(vp + lay.skin + 8, bi, 4);
    }
    std::vector<std::vector<std::uint16_t>> partIds = {{
        0, 2, 1, 1, 2, 3,
        4, 6, 5, 5, 6, 7
    }};
    dc::M34 id{};
    dc::subdivide::RuntimeResult res0{};
    if (dc::subdivide::SubdivideRuntimeShape(0, 3, lay, bytes, drivePal, partIds, 0, smi, mirrored, id, res0)) {
        std::cerr << "FAIL: subdivide level 0 returned true\n";
        return false;
    }

    auto bytes1 = bytes;
    auto pal1 = drivePal;
    auto smi1 = smi;
    auto mir1 = mirrored;
    auto parts1 = partIds;
    dc::subdivide::RuntimeResult res1{};
    if (!dc::subdivide::SubdivideRuntimeShape(1, 3, lay, bytes1, pal1, parts1, 0, smi1, mir1, id, res1) ||
        res1.passes != 1 || res1.newTris != 16 || parts1[0].size() != 48) {
        std::cerr << "FAIL: subdivide level 1 counts wrong\n";
        return false;
    }
    for (std::uint16_t idx : parts1[0]) {
        if (idx >= res1.newVerts) { std::cerr << "FAIL: subdivide index out of range\n"; return false; }
    }

    auto findMid = [&](std::uint32_t a, std::uint32_t b) -> int {
        for (std::size_t t = 0; t + 2 < parts1[0].size(); t += 3) {
            if (parts1[0][t] == a) return int(parts1[0][t + 1]);
        }
        return -1;
    };
    (void)findMid;
    int seamL = -1, seamR = -1;
    for (std::uint32_t v = 8; v < res1.newVerts; ++v) {
        const std::uint8_t* vp = bytes1.data() + std::size_t(v) * lay.stride;
        std::uint16_t huv[2];
        std::memcpy(huv, vp + lay.uv, 4);
        const float u = dc::cut::fromHalf(huv[0]), vv = dc::cut::fromHalf(huv[1]);
        if (std::fabs(vv - 0.5f) < 0.02f && std::fabs(u - 0.5f) < 0.02f) seamL = int(v);
        if (std::fabs(vv - 0.5f) < 0.02f && std::fabs(u - 0.55f) < 0.02f) seamR = int(v);

        const dc::V3 nn{dc::subdivide::UnpackSNorm8(vp[lay.normal]),
                        dc::subdivide::UnpackSNorm8(vp[lay.normal + 1]),
                        dc::subdivide::UnpackSNorm8(vp[lay.normal + 2])};
        const dc::V3 tt{dc::subdivide::UnpackSNorm8(vp[lay.tangent]),
                        dc::subdivide::UnpackSNorm8(vp[lay.tangent + 1]),
                        dc::subdivide::UnpackSNorm8(vp[lay.tangent + 2])};
        if (std::fabs(dc::len(nn) - 1.0f) > 0.05f || std::fabs(dc::len(tt) - 1.0f) > 0.05f) {
            std::cerr << "FAIL: subdivide normal/tangent not unit length\n";
            return false;
        }
        std::uint16_t hw[4];
        std::memcpy(hw, vp + lay.skin, 8);
        float wsum = 0.0f;
        for (int k = 0; k < 4; ++k) wsum += dc::cut::fromHalf(hw[k]);
        if (std::fabs(wsum - 1.0f) > 0.02f) {
            std::cerr << "FAIL: subdivide skin weight sum " << wsum << "\n";
            return false;
        }
    }
    if (seamL < 0 || seamR < 0 || dc::len(smi1.skinPos[seamL] - smi1.skinPos[seamR]) > 1e-4f) {
        std::cerr << "FAIL: subdivide UV seam cracked or UVs lost\n";
        return false;
    }

    auto bytes2 = bytes;
    auto pal2 = drivePal;
    auto smi2 = smi;
    auto mir2 = mirrored;
    auto parts2 = partIds;
    dc::subdivide::RuntimeResult res2{};
    if (!dc::subdivide::SubdivideRuntimeShape(2, 3, lay, bytes2, pal2, parts2, 0, smi2, mir2, id, res2) ||
        res2.passes != 2 || res2.newTris != 64) {
        std::cerr << "FAIL: subdivide level 2 counts wrong\n";
        return false;
    }

    {
        dc::ShapeMeshInput big{};
        const int gw = 51, gh = 21;
        big.skinPos.resize(std::size_t(gw * gh));
        for (int r = 0; r < gh; ++r) {
            for (int c = 0; c < gw; ++c) {
                big.skinPos[std::size_t(r * gw + c)] = {float(c) * 4.0f, -8.0f, -float(r) * 4.0f};
            }
        }
        big.pos = big.skinPos;
        big.anchorWeight.assign(big.pos.size(), 0.0f);
        big.skin.assign(big.pos.size(), dc::BoneSkin4{{0}, {1.0f}});
        std::vector<std::uint8_t> bigBytes(big.pos.size() * lay.stride, 0);
        std::vector<std::uint8_t> bigPal(big.pos.size(), 0u);
        std::vector<std::uint8_t> bigMir;
        std::vector<std::vector<std::uint16_t>> bigParts(1);
        for (int r = 0; r + 1 < gh; ++r) {
            for (int c = 0; c + 1 < gw; ++c) {
                const auto a = std::uint16_t(r * gw + c);
                const auto b = std::uint16_t(a + 1);
                const auto d = std::uint16_t(a + gw);
                const auto e = std::uint16_t(d + 1);
                bigParts[0].insert(bigParts[0].end(), {a, d, b, b, d, e});
            }
        }
        dc::subdivide::RuntimeResult bigRes{};
        if (!dc::subdivide::SubdivideRuntimeShape(3, 3, lay, bigBytes, bigPal, bigParts, 0, big, bigMir, id, bigRes) ||
            bigRes.newVerts > dc::subdivide::kMaxVerts || bigRes.newTris > dc::subdivide::kMaxTris || bigRes.passes >= 3) {
            std::cerr << "FAIL: subdivide oversized cap failed (passes=" << bigRes.passes
                      << " verts=" << bigRes.newVerts << " tris=" << bigRes.newTris << ")\n";
            return false;
        }
    }

    int testedPasses[2]{};
    for (int lvl = 1; lvl <= 2; ++lvl) {
        auto sCopy = shapes;
        auto& s0 = sCopy[0];
        if (s0.skinPos.empty()) s0.skinPos = s0.pos;
        if (s0.skin.empty()) s0.skin.assign(s0.pos.size(), dc::BoneSkin4{{0}, {1.0f}});
        std::vector<float> uv(s0.pos.size() * 2, 0.5f);
        const int applied = dc::subdivide::SubdividePreviewShape(s0, uv, lvl, 3, id);
        testedPasses[lvl - 1] = applied;
        if (applied <= 0) {
            std::cerr << "FAIL: preview subdivide level " << lvl << " applied 0 passes on real mesh\n";
            return false;
        }
        dc::Fitting fit{};
        fit.v[dc::Fitting::CollarHeight] = 1.0f;
        fit.v[dc::Fitting::NeckBothX] = 0.5f;
        fit.clean();
        for (std::size_t v = 0; v < s0.pos.size(); ++v) {
            s0.pos[v] = fit.at(s0.pos[v]);
        }
        dc::ClothMesh mesh;
        dc::ClothMeshInfo info;
        if (!mesh.build(sCopy, info)) {
            std::cerr << "FAIL: subdivided ClothMesh::build failed at level " << lvl << ": " << info.err << "\n";
            return false;
        }
        dc::SheetSim sheet;
        if (!sheet.init(&mesh)) continue;
        dc::M34 base{};
        if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;
        dc::SimParams p{};
        dc::FrameInput in{};
        in.hasShell = shell != nullptr;
        in.shell = shell;
        in.hasRoot = true;
        in.hipGearCount = 1;
        in.hipGear[0].ax[0] = {1, 0, 0};
        in.hipGear[0].ax[1] = {0, 1, 0};
        in.hipGear[0].ax[2] = {0, 0, 1};
        in.hipGear[0].half = {1.8f, 2.2f, 14.0f};
        in.hipGear[0].tag = 9;
        dc::FaceContact fc;
        std::uint32_t capped = 0;
        bool budgetHit = false;
        for (int i = 0; i < 60; ++i) {
            const float dt = 1.0f / 60.0f;
            dc::M34 body{};
            in.rootWorld = body;
            in.spine2World = body.mul(base);
            for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
            in.hipGear[0].c = in.spine2World.point({-10.0f, -8.5f, -24.0f});
            in.simTime = float(i) * dt;
            dc::StepStats st{};
            sheet.step(dt, in, p, st);
            sheet.writeLocal(fc.pos, fc.normal);
            dc::StepStats fcSt{};
            fc.solve(mesh, in, p, dt, fcSt);
            if (!CheckFinite(fc.pos, "subdiv-fc")) return false;
            capped += fcSt.faceCapped;
            budgetHit |= fcSt.faceBudgetHit;
        }
        if (budgetHit || capped > 0) {
            std::cerr << "FAIL: subdivided level " << lvl << " FaceContact budgetHit=" << budgetHit
                      << " capped=" << capped << "\n";
            return false;
        }
    }
    std::printf("  Mesh subdivide (seam/skin/cap + real 1x=%d/2x=%d): PASS\n", testedPasses[0], testedPasses[1]);
    return true;
}

bool CheckTiltedScabbardDrape(const std::vector<dc::ShapeMeshInput>& shapes,
                              const std::shared_ptr<dc::TorsoShell>& shell,
                              const dc::M34 shellBones[6]) {
    const dc::V3 p0{-12.0f, -2.0f, 18.0f};
    const dc::V3 pEnd{-10.5f, -24.0f, -14.0f};
    const dc::V3 major = dc::unitOr(pEnd - p0, {0.04f, -0.57f, -0.82f});
    const dc::V3 side = dc::unitOr(dc::cross({0.0f, 1.0f, 0.0f}, major), {1.0f, 0.0f, 0.0f});
    const dc::V3 thick = dc::unitOr(dc::cross(major, side), {0.0f, 1.0f, 0.0f});
    const dc::V3 centers[3] = {
        p0 + (pEnd - p0) * (1.0f / 6.0f),
        p0 + (pEnd - p0) * (3.0f / 6.0f),
        p0 + (pEnd - p0) * (5.0f / 6.0f),
    };
    const dc::V3 halves[3] = {
        {2.2f, 1.8f, 6.8f},
        {1.8f, 1.4f, 6.8f},
        {1.6f, 1.2f, 6.8f},
    };
    auto inScbRegion = [](const dc::V3& r) {
        return r.x <= -4.0f && r.z >= -22.0f && r.z <= 22.0f;
    };
    auto probeClearance = [&](const dc::ClothMesh& mesh, const std::vector<dc::V3>& pos,
                              const dc::V3& shift, int& probeHits, float& worstClear) {
        const dc::V3 a = p0 + shift;
        const dc::V3 b = pEnd + shift;
        const float abx = b.x - a.x, abz = b.z - a.z, ab2 = abx * abx + abz * abz;
        if (ab2 <= 1e-4f) return;
        for (std::size_t v = 0; v < pos.size(); ++v) {
            if (mesh.freeWeight[v] <= 0.0f || mesh.restPos[v].y >= -1.0f) continue;
            const float s = std::clamp(((pos[v].x - a.x) * abx + (pos[v].z - a.z) * abz) / ab2, 0.0f, 1.0f);
            if (s < 0.45f) continue;
            const dc::V3 Q = a + (b - a) * s;
            const float dXZ = std::hypot(pos[v].x - Q.x, pos[v].z - Q.z);
            if (dXZ <= 2.2f) {
                ++probeHits;
                worstClear = std::min(worstClear, Q.y - pos[v].y);
            }
        }
    };

    dc::M34 id{};
    bool ok = true;
    for (int lvl = 0; lvl <= 1; ++lvl) {
        auto sCopy = shapes;
        if (lvl > 0) {
            auto& s0 = sCopy[0];
            if (s0.skinPos.empty()) s0.skinPos = s0.pos;
            if (s0.skin.empty()) s0.skin.assign(s0.pos.size(), dc::BoneSkin4{{0}, {1.0f}});
            std::vector<float> uv(s0.pos.size() * 2, 0.5f);
            if (dc::subdivide::SubdividePreviewShape(s0, uv, lvl, 3, id) <= 0) return false;
        }
        dc::ClothMesh mesh;
        dc::ClothMeshInfo info;
        if (!mesh.build(sCopy, info)) return false;
        dc::SheetSim sheet;
        if (!sheet.init(&mesh)) return true;

        dc::M34 base{};
        if (mesh.zMax < 80.0f) base.m[2][3] = 114.0f - mesh.zMax;
        dc::SimParams p{};
        dc::FrameInput in{};
        in.hasShell = shell != nullptr;
        in.shell = shell;
        in.hasRoot = true;
        in.hipGearCount = 3;
        for (int g = 0; g < 3; ++g) {
            in.hipGear[g].ax[0] = side;
            in.hipGear[g].ax[1] = thick;
            in.hipGear[g].ax[2] = major;
            in.hipGear[g].half = halves[g];
            in.hipGear[g].tag = 9;
        }

        float baseWindJit = 0.0f;
        {
            in.hipGearCount = 0;
            in.wetness = 0.0f;
            in.windWorld = {0.0f, 45.0f, 0.0f};
            std::vector<dc::V3> basePos, baseNrm, basePrev;
            for (int i = 0; i < 120; ++i) {
                const float dt = 1.0f / 60.0f;
                dc::M34 body{};
                in.rootWorld = body;
                in.spine2World = body.mul(base);
                for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
                in.simTime = float(i) * dt;
                dc::StepStats st{};
                sheet.step(dt, in, p, st);
                sheet.writeLocal(basePos, baseNrm);
                if (i >= 60 && basePrev.size() == basePos.size()) {
                    for (std::size_t v = 0; v < basePos.size(); ++v) {
                        if (mesh.freeWeight[v] <= 0.0f || !inScbRegion(mesh.restPos[v])) continue;
                        baseWindJit = std::max(baseWindJit, dc::len(basePos[v] - basePrev[v]));
                    }
                }
                basePrev = basePos;
            }
            sheet.reset();
            in.hipGearCount = 3;
        }

        dc::FaceContact fc;
        std::vector<dc::V3> prevPos;
        std::uint32_t capped = 0;
        std::uint64_t beltSum = 0;
        int probeHitsA = 0, worstFrame = -1;
        std::size_t worstV = 0;
        float maxJitPress = 0.0f, worstClear = 1e9f, maxSlope = 0.0f;
        in.wetness = 0.0f;
        for (int i = 0; i < 120; ++i) {
            const float dt = 1.0f / 60.0f;
            const float sway = 0.4f * std::sin(float(i) * 0.14f);
            const dc::V3 shift{sway, sway * 0.5f, 0.0f};
            dc::M34 body{};
            in.rootWorld = body;
            in.spine2World = body.mul(base);
            for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
            for (int g = 0; g < 3; ++g) {
                in.hipGear[g].c = in.spine2World.point(centers[g] + shift);
            }
            in.windWorld = {0.0f, 45.0f, 0.0f};
            in.simTime = float(i) * dt;
            dc::StepStats st{};
            sheet.step(dt, in, p, st);
            sheet.writeLocal(fc.pos, fc.normal);
            dc::StepStats fcSt{};
            fc.solve(mesh, in, p, dt, fcSt);
            if (!CheckFinite(fc.pos, "tilted-scabbard")) return false;
            if (i >= 60) {
                capped += fcSt.faceCapped;
                beltSum += fcSt.beltHits;
                if (prevPos.size() == fc.pos.size()) {
                    for (std::size_t v = 0; v < fc.pos.size(); ++v) {
                        if (mesh.freeWeight[v] <= 0.0f || !inScbRegion(mesh.restPos[v])) continue;
                        const float mv = dc::len(fc.pos[v] - prevPos[v]);
                        if (mv > maxJitPress) {
                            maxJitPress = mv;
                            worstFrame = i;
                            worstV = v;
                        }
                    }
                }
                probeClearance(mesh, fc.pos, shift, probeHitsA, worstClear);
                for (const auto& e : mesh.structEdges) {
                    if (mesh.freeWeight[e.a] <= 0.0f || mesh.freeWeight[e.b] <= 0.0f) continue;
                    if (!inScbRegion(mesh.restPos[e.a]) && !inScbRegion(mesh.restPos[e.b])) continue;
                    if (std::fabs(mesh.restPos[e.a].z - mesh.restPos[e.b].z) >= 0.65f * e.restLen) continue;
                    const float slope = std::fabs(fc.pos[e.a].y - fc.pos[e.b].y) / std::max(e.restLen, 1.0f);
                    maxSlope = std::max(maxSlope, slope);
                }
            }
            prevPos = fc.pos;
        }
        const float avgBelt = float(beltSum) / 60.0f;

        sheet.reset();
        fc.clear();
        prevPos.clear();
        std::uint32_t capStill = 0;
        std::uint64_t beltSumStill = 0;
        int probeHitsB = 0;
        float maxJitStill = 0.0f, clearStill = 1e9f, maxSlopeStill = 0.0f;
        in.wetness = 1.0f;
        for (int i = 0; i < 120; ++i) {
            const float dt = 1.0f / 60.0f;
            dc::M34 body{};
            in.rootWorld = body;
            in.spine2World = body.mul(base);
            for (int k = 0; k < 6; ++k) in.shellBones[k] = body.mul(shellBones[k]);
            for (int g = 0; g < 3; ++g) in.hipGear[g].c = in.spine2World.point(centers[g]);
            in.windWorld = {};
            in.simTime = float(i) * dt;
            dc::StepStats st{};
            sheet.step(dt, in, p, st);
            sheet.writeLocal(fc.pos, fc.normal);
            dc::StepStats fcSt{};
            fc.solve(mesh, in, p, dt, fcSt);
            if (!CheckFinite(fc.pos, "tilted-scabbard-still")) return false;
            if (i >= 60) {
                capStill += fcSt.faceCapped;
                beltSumStill += fcSt.beltHits;
                if (prevPos.size() == fc.pos.size()) {
                    for (std::size_t v = 0; v < fc.pos.size(); ++v) {
                        if (mesh.freeWeight[v] <= 0.0f || !inScbRegion(mesh.restPos[v])) continue;
                        maxJitStill = std::max(maxJitStill, dc::len(fc.pos[v] - prevPos[v]));
                    }
                }
                probeClearance(mesh, fc.pos, dc::V3{}, probeHitsB, clearStill);
                for (const auto& e : mesh.structEdges) {
                    if (mesh.freeWeight[e.a] <= 0.0f || mesh.freeWeight[e.b] <= 0.0f) continue;
                    if (!inScbRegion(mesh.restPos[e.a]) && !inScbRegion(mesh.restPos[e.b])) continue;
                    if (std::fabs(mesh.restPos[e.a].z - mesh.restPos[e.b].z) >= 0.65f * e.restLen) continue;
                    const float slope = std::fabs(fc.pos[e.a].y - fc.pos[e.b].y) / std::max(e.restLen, 1.0f);
                    maxSlopeStill = std::max(maxSlopeStill, slope);
                }
            }
            prevPos = fc.pos;
        }
        const float avgBeltStill = float(beltSumStill) / 60.0f;

        sheet.reset();
        fc.clear();
        std::size_t drawnCount = 0;
        std::uint32_t capC = 0;
        float maxHemJit = 0.0f, maxHemAccel = 0.0f;
        {
            auto backArmour = std::make_shared<dc::ArmourSurface>();
            dc::BoneSkin4 bw{};
            bw.bone[0] = 0;
            bw.w[0] = 1.0f;
            backArmour->points = {
                {{-10.0f, -8.0f, -10.0f}, bw, 1, 0},
                {{ 10.0f, -8.0f, -10.0f}, bw, 1, 1},
                {{ 10.0f, -8.0f,  45.0f}, bw, 1, 2},
                {{-10.0f, -8.0f,  45.0f}, bw, 1, 3},
            };
            backArmour->indices = {0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2};

            dc::SimParams pC = p;
            pC.gravity = 0.9f;
            pC.bendStiffness = 0.0f;
            pC.damping = 0.4f;
            pC.inertia = 1.0f;
            pC.restFollow = 0.0f;
            pC.windResponse = 1.35f;
            pC.gustStrength = 0.55f;
            pC.gustFreq = 2.0f;
            pC.shoulderClampHeight = 22.5f;
            pC.bodyMargin = 0.9f;
            pC.limbMargin = 0.85f;
            pC.gearMargin = 0.55f;
            pC.steadyShoulders = true;
            pC.faceContacts = true;

            const dc::V3 c0{-14.5f, -4.0f, 10.0f};
            const dc::V3 cEnd{-17.0f, -24.0f, -28.0f};
            const dc::V3 cMajor = dc::unitOr(cEnd - c0, {0.0f, -0.5f, -0.86f});
            const dc::V3 cSide = dc::unitOr(dc::cross({0.0f, 1.0f, 0.0f}, cMajor), {1.0f, 0.0f, 0.0f});
            const dc::V3 cThick = dc::unitOr(dc::cross(cMajor, cSide), {0.0f, 1.0f, 0.0f});
            const dc::V3 cCenters[3] = {
                c0 + (cEnd - c0) * (1.0f / 6.0f),
                c0 + (cEnd - c0) * (3.0f / 6.0f),
                c0 + (cEnd - c0) * (5.0f / 6.0f),
            };
            const dc::V3 cHalves[3] = {
                {2.2f, 1.8f, 7.2f},
                {1.8f, 1.4f, 7.2f},
                {1.6f, 1.2f, 7.2f},
            };

            const auto& drawVerts = mesh.shapes[0].verts;
            if (sCopy[0].pos.size() != drawVerts.size()) {
                std::cerr << "FAIL: Case C drawRestSkin size mismatch (" << sCopy[0].pos.size()
                          << " vs " << drawVerts.size() << ")\n";
                return false;
            }
            std::vector<dc::BoneSkin4> drawWeights(drawVerts.size(), bw);
            std::vector<dc::V3> drawRestSkin = sCopy[0].pos;
            fc.keepDrawn = true;
            fc.refToSkin = dc::M34{};
            const dc::MaskPose draw{drawWeights, &drawRestSkin, true, false, false,
                                    nullptr, false, nullptr, nullptr, &drawRestSkin};

            dc::FrameInput inC{};
            inC.hasShell = shell != nullptr;
            inC.shell = shell;
            inC.armour = backArmour;
            inC.hasRoot = true;
            inC.wetness = 0.90f;
            inC.windWorld = {22.0f, 68.0f, 0.0f};
            inC.hipGearCount = 3;
            for (int g = 0; g < 3; ++g) {
                inC.hipGear[g].ax[0] = cSide;
                inC.hipGear[g].ax[1] = cThick;
                inC.hipGear[g].ax[2] = cMajor;
                inC.hipGear[g].half = cHalves[g];
                inC.hipGear[g].tag = 9;
            }

            std::vector<dc::V3> prev1, prev2;
            for (int i = 0; i < 180; ++i) {
                const float dt = 1.0f / 60.0f;
                const float sway = 0.45f * std::sin(float(i) * 0.14f);
                const dc::V3 shift{sway, sway * 0.5f, 0.0f};
                dc::M34 body{};
                inC.rootWorld = body;
                inC.spine2World = body.mul(base);
                inC.boneMats = &inC.spine2World;
                inC.boneMatCount = 1;
                inC.armourMats = {inC.spine2World};
                for (int k = 0; k < 6; ++k) inC.shellBones[k] = body.mul(shellBones[k]);
                for (int g = 0; g < 3; ++g) inC.hipGear[g].c = inC.spine2World.point(cCenters[g] + shift);
                inC.simTime = float(i) * dt;
                dc::StepStats st{};
                sheet.step(dt, inC, pC, st);
                sheet.writeLocal(fc.pos, fc.normal);
                dc::StepStats fcSt{};
                fc.solve(mesh, inC, pC, dt, fcSt, &draw);
                if (!CheckFinite(fc.pos, "tilted-scabbard-guardback") || !CheckFinite(fc.drawn, "tilted-scabbard-drawn")) return false;
                drawnCount = fc.drawn.size();
                if (i >= 60) {
                    capC += fcSt.faceCapped;
                    if (prev1.size() == fc.drawn.size()) {
                        for (std::size_t v = 0; v < fc.drawn.size(); ++v) {
                            if (drawVerts[v].freeWeight <= 0.0f || drawRestSkin[v].x > -4.0f || drawRestSkin[v].z > 15.0f) continue;
                            maxHemJit = std::max(maxHemJit, dc::len(fc.drawn[v] - prev1[v]));
                            if (prev2.size() == fc.drawn.size()) {
                                maxHemAccel = std::max(maxHemAccel, dc::len(fc.drawn[v] - prev1[v] * 2.0f + prev2[v]));
                            }
                        }
                    }
                }
                prev2.swap(prev1);
                prev1 = fc.drawn;
            }
            fc.keepDrawn = false;
        }

        const float jitPressLim = std::min(0.60f, std::max(0.45f, baseWindJit + 0.15f));
        std::printf("  Tilted scabbard drape (subdiv=%d: cap=%u/%u, avgBelt=%.2f/%.2f, probe=%d/%d, clear=%.2f/%.2f, jit=%.3f(base=%.3f f=%d v=%zu)/%.3f, slope=%.2f/%.2f, guardBack(drawn=%zu cap=%u hemJit=%.3f hemAcc=%.3f)): ",
                    lvl, capped, capStill, avgBelt, avgBeltStill, probeHitsA, probeHitsB,
                    worstClear, clearStill, maxJitPress, baseWindJit, worstFrame, worstV, maxJitStill, maxSlope, maxSlopeStill,
                    drawnCount, capC, maxHemJit, maxHemAccel);
        if (capped > 0 || capStill > 0 || avgBelt > 5.0f || avgBeltStill > 5.0f ||
            probeHitsA <= 0 || probeHitsB <= 0 ||
            worstClear < 1.5f || clearStill < 1.5f ||
            maxJitPress >= jitPressLim || maxJitStill >= 0.16f ||
            maxSlope > 1.25f || maxSlopeStill > 1.25f ||
            drawnCount != mesh.shapes[0].verts.size() || capC > 0 ||
            maxHemJit >= 0.50f || maxHemAccel >= 0.35f) {
            std::printf("FAIL\n");
            std::cerr << "FAIL: tilted scabbard check failed (cap=0/0, avgBelt<=5/5, probe>0/0, clear>=1.5/1.5, jit<"
                      << jitPressLim << "/0.16, slope<=1.25/1.25, guardBack cap=0 hemJit<0.50 hemAcc<0.35)";
            if (worstV < mesh.restPos.size() && worstV < fc.pos.size()) {
                const dc::V3& rp = mesh.restPos[worstV];
                const dc::V3& fp = fc.pos[worstV];
                std::cerr << " worstV=" << worstV << " rest=(" << rp.x << "," << rp.y << "," << rp.z
                          << ") pos=(" << fp.x << "," << fp.y << "," << fp.z << ")";
            }
            std::cerr << "\n";
            ok = false;
            continue;
        }
        std::printf("PASS\n");
    }
    return ok;
}

int main(int argc, char** argv) {
    const fs::path dataDir = argc > 1 ? fs::path(argv[1]) : fs::path("tests/data");
    dc::M34 shellBones[6]{};
    auto shell = MakeSyntheticArmourShell(shellBones);
    if (!shell) return 1;

    if (argc > 3 && std::string(argv[2]) == "dump") {
        for (const auto& ent : fs::directory_iterator(dataDir)) {
            if (ent.path().extension() != ".dcmesh") continue;
            std::vector<dc::ShapeMeshInput> shapes;
            if (!LoadDcMesh(ent.path(), shapes)) return 1;
            if (!RunDump(ent.path().stem().string(), shapes, shell, shellBones, fs::path(argv[3]) / (ent.path().stem().string() + ".dcv"))) return 1;
        }
        return 0;
    }

    int tested = 0;
    const bool physics = argc > 2 && std::string(argv[2]) == "physics";
    const bool motion = argc > 2 && std::string(argv[2]) == "motion";
    bool allOk = true;
    if (!physics) {
        const bool drapeOk=CheckPadSides() && CheckDrape();
        std::printf("Shoulder fit, spikes, hood and swinging skirt: %s\n",drapeOk ? "PASS" : "FAIL");
        const bool liningOk=CheckAnimatedLining();
        std::printf("  Animated double-sided lining, seams and release: %s\n",liningOk?"PASS":"FAIL");
        const bool masksOk=CheckAnimatedMasks();
        std::printf("  Animated armour masks, clearance, pinned collar, tuck and release: %s\n",masksOk?"PASS":"FAIL");
        const bool poseOk=CheckPoseClearance();
        std::printf("  Partition indices, SIMD, back, neck and head: %s\n",poseOk?"PASS":"FAIL");
        const bool surfaceOk=CheckPosedSurface();
        std::printf("  Unmasked pinned shoulder and animated skirt: %s\n",surfaceOk?"PASS":"FAIL");
        const bool peltOk=CheckPeltAndStrain();
        std::printf("  Moving pelt, visibility and draw strain: %s\n",peltOk?"PASS":"FAIL");
        const bool repairOk=CheckCapeRepairs();
        std::printf("  Cape holes, matching rims, palette and restoration: %s\n",repairOk?"PASS":"FAIL");
        const bool islandOk=CheckEnclosedArmour();
        std::printf("  Enclosed armour on original and repaired cloth: %s\n",islandOk?"PASS":"FAIL");
        const bool hoodOk=CheckHoodedCape();
        std::printf("  Hood up, hood down, pendant: %s\n",hoodOk?"PASS":"FAIL");
        const bool gearOk=CheckGearFit();
        std::printf("  Back gear, layers and release: %s\n",gearOk?"PASS":"FAILED");
        allOk = gearOk && hoodOk && surfaceOk && islandOk && repairOk && peltOk && poseOk && masksOk && liningOk && CheckFaceContacts() && CheckCollarContacts() && drapeOk;
        std::printf("  Armour edge, moving belt and release: %s\n",allOk?"PASS":"FAILED");
        auto dragon=dataDir.parent_path()/"motion_data"/"imperialdragon.dcmesh";
        if (fs::exists(dragon)) {
            const bool ok=CheckBindFit(dragon);
            std::printf("  Spine2 shoulder fit: %s\n",ok?"PASS":"FAILED");
            allOk &= ok;
        }
    }
    if (fs::exists(dataDir)) {
        for (const auto& ent : fs::directory_iterator(dataDir)) {
            if (ent.path().extension() != ".dcmesh") continue;
            std::vector<dc::ShapeMeshInput> shapes;
            if (!LoadDcMesh(ent.path(), shapes)) {
                std::cerr << "FAIL: could not load " << ent.path().string() << "\n";
                return 1;
            }
            if (!physics && !motion) {
                allOk &= RunSuiteOnMesh(ent.path().stem().string(), shapes, shell, shellBones);
            }
            allOk &= RunMotionBench(ent.path().stem().string(), shapes, shell, shellBones);
            allOk &= RunSheetBench(ent.path().stem().string(), shapes, shell, shellBones, true);
            allOk &= RunSheetBench(ent.path().stem().string(), shapes, shell, shellBones, false);
            allOk &= RunPauseBench(ent.path().stem().string(), shapes, shell, shellBones);
            if (!physics) allOk &= RunLivePinnedCheck(ent.path().stem().string(), shapes);
            if (!physics && tested == 0) {
                allOk &= CheckAntiJitterAndSwing(shapes, shell, shellBones);
                allOk &= CheckUnderwaterAndWetSmoothness(shapes, shell, shellBones);
                allOk &= CheckMeshSubdivide(shapes, shell, shellBones);
                allOk &= CheckTiltedScabbardDrape(shapes, shell, shellBones);
            }
            ++tested;
        }
    }
    if (!motion) allOk &= RunRigBench();
    if (!physics) allOk &= RunLegArmourCheck();
    allOk &= RunLandingCheck();
    allOk &= CheckHipScabbardAndCollarFit();
    allOk &= CheckShoulderClearance();
    allOk &= CheckHeldLimbCrossing();
    allOk &= CheckWetTimeSkip();
    if (tested == 0) {
        std::cerr << "FAIL: no .dcmesh files found in " << dataDir.string() << "\n";
        return 1;
    }
    std::printf("OFFLINE SUITE: %s (%d cloak mesh sets tested)\n", allOk ? "ALL PASS" : "FAILED", tested);
    return allOk ? 0 : 1;
}
