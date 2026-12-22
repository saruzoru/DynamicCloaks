// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "cloth_mesh.h"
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
    if (params.shoulderClampHeight!=22.5f || clampHeight(-100.f)!=0.f || clampHeight(100.f)!=24.f ||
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
    const bool drapeOk=CheckDrape();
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
    bool allOk = surfaceOk && islandOk && repairOk && peltOk && poseOk && masksOk && liningOk && CheckFaceContacts() && CheckCollarContacts() && drapeOk;
    std::printf("  Armour edge, moving belt and release: %s\n",allOk?"PASS":"FAILED");
    auto dragon=dataDir.parent_path()/"motion_data"/"imperialdragon.dcmesh";
    if (fs::exists(dragon)) {
        const bool ok=CheckBindFit(dragon);
        std::printf("  Spine2 shoulder fit: %s\n",ok?"PASS":"FAILED");
        allOk &= ok;
    }
    if (fs::exists(dataDir)) {
        for (const auto& ent : fs::directory_iterator(dataDir)) {
            if (ent.path().extension() != ".dcmesh") continue;
            std::vector<dc::ShapeMeshInput> shapes;
            if (!LoadDcMesh(ent.path(), shapes)) {
                std::cerr << "FAIL: could not load " << ent.path().string() << "\n";
                return 1;
            }
            if (!(argc > 2 && std::string(argv[2]) == "motion")) {
                allOk &= RunSuiteOnMesh(ent.path().stem().string(), shapes, shell, shellBones);
            }
            allOk &= RunMotionBench(ent.path().stem().string(), shapes, shell, shellBones);
            allOk &= RunSheetBench(ent.path().stem().string(), shapes, shell, shellBones, true);
            allOk &= RunSheetBench(ent.path().stem().string(), shapes, shell, shellBones, false);
            allOk &= RunPauseBench(ent.path().stem().string(), shapes, shell, shellBones);
            allOk &= RunLivePinnedCheck(ent.path().stem().string(), shapes);
            ++tested;
        }
    }
    if (!(argc > 2 && std::string(argv[2]) == "motion")) allOk &= RunRigBench();
    allOk &= RunLegArmourCheck();
    if (tested == 0) {
        std::cerr << "FAIL: no .dcmesh files found in " << dataDir.string() << "\n";
        return 1;
    }
    std::printf("OFFLINE SUITE: %s (%d cloak mesh sets tested)\n", allOk ? "ALL PASS" : "FAILED", tested);
    return allOk ? 0 : 1;
}
