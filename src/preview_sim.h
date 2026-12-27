// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "armour_draw.h"
#include "cape_cut.h"
#include "cape_draw.h"
#include "cloth_mesh.h"
#include "cloth_sim.h"
#include "face_contact.h"
#include "fitting.h"
#include "sheet_sim.h"
#include "torso_shell.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dc::preview {
struct Look {
    std::shared_ptr<void> texture;
    bool cutout = false;
    bool twoSided = true;
    bool skin = false;
    float tint[3]{};
    bool pickable = true;
    bool mannequin = false;
};

struct Figure {
    M34 bind[TorsoShell::kBones]{};
    std::vector<Capsule> limbs;
};

struct CapeShape {
    ShapeMeshInput in;
    M34 skinToRef{};
    bool onTorso = true;
    std::vector<float> uv;
    std::uint32_t look = 0;
};
struct Cape {
    std::vector<CapeShape> shapes;
    std::vector<Look> looks;
    M34 refAlign{};
    bool fur = false;

    bool sculpted = false, refit = false;
    bool hasNeckHole = false;
    unsigned tuckSides = 0;
};

struct Armour {
    std::shared_ptr<const ArmourSurface> surface;
    std::shared_ptr<const TorsoShell> shell;
    std::vector<M34> mats;
    cut::ArmourDraw draw;
    std::vector<M34> place;
    std::vector<std::uint32_t> look;
    std::vector<Look> looks;
};

struct Options {
    SimParams params{};
    int mode = 1;
    int hide = 0;
    bool hideCape = false, hideCollar = false, tuckUnder = false;
    bool shell = true;
    Fitting fit;
    int meshSubdivide = 0;
    bool running = false;
    bool placing = false;
    bool mark = false;
};

struct Batch {
    std::uint32_t look = 0, first = 0, count = 0;
    bool red = false;
};

struct Still {
    std::vector<std::uint32_t> armourIndices;
    std::vector<Batch> armourBatches;
    std::vector<float> verts;
    std::vector<Look> looks;
};
struct Frame {
    bool placementOnly = false;
    std::shared_ptr<const Still> still;
    std::vector<float> live;
    std::vector<std::uint32_t> indices;
    std::vector<Batch> batches;
    std::uint32_t cutTriangles = 0;
    std::uint32_t throughTriangles = 0;
    bool hasNeckHole = false;
};

class Stage {
public:

    bool load(const Figure& figure, std::shared_ptr<const Cape> cape, std::shared_ptr<Armour> armour, const Options& o, std::string& why);

    bool set(const Options& o, std::string& why);
    void step(float dt);
    void write(Frame& out);
    float buildMs = 0, settleMs = 0;

private:
    void options(const Options& o);
    bool prepareCut();
    bool rebuild(std::string& why);
    void still();
    void solve(float dt);

    Figure figure_;
    std::shared_ptr<const Cape> cape_;
    std::shared_ptr<Armour> armour_;
    Options opt_;
    bool cutTried_ = false, cutReady_ = false;
    cut::CapeCut capeCut_;
    std::vector<cut::CapeDraw> capeDraw_;
    bool dynamicCut_ = false;
    std::vector<bool> linkedDraw_;
    std::vector<V3> visiblePos_;
    std::vector<std::uint32_t> visible_;

    std::vector<std::vector<TuckPoint>> tuck_;
    std::vector<ShapeMeshInput> shape_;
    std::vector<std::vector<float>> uv_;
    std::vector<BoneSkin4> weights_;
    std::shared_ptr<ClothMesh> mesh_;
    bool sheetMode_ = false, wrapped_ = false;
    SheetSim sheet_;
    ClothSim sim_;
    FaceContact contact_;
    FrameInput in_;
    M34 ref_{};
    std::vector<M34> boneMats_;
    float time_ = 0, travel_ = 0, pace_ = 0;

    std::shared_ptr<Still> still_;
    std::vector<std::uint32_t> base_;
    std::vector<V3> pos_, nrm_, tan_, points_, normals_, drawn_;
    LayerOffsets layers_;
};

}
