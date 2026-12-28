// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace dc {
struct Rivet { V3 at; std::uint32_t before = 0, after = 0; };
struct RivetShare { std::array<std::uint32_t, 6> of{}; std::array<float, 6> part{}; };

struct ShapeMeshInput {
    std::string name;
    std::vector<V3> pos;
    std::vector<V3> skinPos;
    std::vector<BoneSkin4> skin;
    std::vector<V3> normal;
    std::vector<V3> tangent;
    std::vector<float> u;
    std::vector<float> v;
    std::vector<float> anchorWeight;
    std::vector<std::uint32_t> indices;
    std::vector<std::uint32_t> hideVertex;

    std::vector<float> hood, cowl;

    std::vector<float> staple;
    std::vector<Rivet> rivets;
    std::vector<RivetShare> shares;
    std::vector<float> above;
    bool fastBack = false;
    bool twoSided = false;
};

struct EdgeConstraint {
    std::uint32_t a = 0, b = 0;
    float restLen = 0.0f;
};

struct DihedralBend {
    std::uint32_t e0 = 0, e1 = 0, c0 = 0, c1 = 0;
    float restAngle = 0.0f;
};

struct RenderBinding {
    static constexpr std::uint32_t kDirect = 0xFFFFFFFFu;
    std::uint32_t tri = kDirect;
    std::uint32_t p0 = 0;
    float w0 = 1.0f, w1 = 0.0f, w2 = 0.0f;
    float normalOff = 0.0f;
    float freeWeight = 0.0f;
    V3 restNormal{0, -1, 0};
    V3 restTangent{1, 0, 0};
    float bitangentSign = 1.0f;
    std::int32_t rigid = -1;

    float tanFlip = 1.0f;
};

struct ShapeBindings {
    std::vector<RenderBinding> verts;
    std::uint32_t freeCount = 0;
    std::uint32_t pinnedCount = 0;
};

struct ClothMeshInfo {
    std::uint32_t proxyVerts = 0;
    std::uint32_t proxyTris = 0;
    std::uint32_t pinnedProxy = 0;
    std::uint32_t freeProxy = 0;
    std::uint32_t structEdges = 0;
    std::uint32_t bendEdges = 0;
    bool doubleSidedCollapsed = false;
    float height = 0.0f;
    std::string err;
};

struct ClothMesh {
    std::vector<V3> restPos;
    std::vector<V3> restNormal;
    std::vector<V3> restSkinPos;
    std::vector<BoneSkin4> proxySkin;
    bool hasLiveSkin = false;
    bool wrappedPelt = false;
    std::vector<V3> peltOffset;
    std::vector<float> freeWeight;
    std::vector<float> staple;
    std::vector<float> invMass;
    std::vector<float> vertArea;
    std::vector<float> dropFrac;
    std::vector<std::uint32_t> tris;
    std::vector<EdgeConstraint> structEdges;
    std::vector<DihedralBend> dihedralBends;

    std::vector<std::uint32_t> tetherSrc;
    std::vector<float> tetherLen;

    std::vector<ShapeBindings> shapes;
    std::vector<std::uint32_t> contactIndices;
    std::vector<std::uint32_t> collarIndices;
    std::vector<EdgeConstraint> collarEdges;

    struct LayerPair {
        std::uint32_t point, a, b, c;
        float gap;
    };

    struct FieldSample {
        V3 rest;
        unsigned node[8];
        float weight[8],deposit[8];
    };
    std::vector<FieldSample> field;
    unsigned fieldNodes=0;

    struct LiningBind {
        std::uint32_t vertex, a, b, c;
        float h;
    };
    std::vector<LiningBind> liningBinds;

    std::vector<LiningBind> panelBinds;
    std::vector<LayerPair> layerPairs;

    struct RigidTrim { V3 offset, normal, tangent; };
    std::vector<RigidTrim> rigids;

    enum : std::uint8_t { kCloth=0, kHoodUp=1, kHoodDown=2 };
    std::vector<std::uint8_t> part;
    std::vector<float> hold;
    std::vector<std::uint8_t> drawPart;
    std::vector<float> drawHold;
    std::vector<float> drawStaple;
    std::vector<float> drawAbove;
    std::vector<Rivet> rivets;
    std::vector<RivetShare> shares;
    bool fastBack = false;
    std::vector<float> drawNear;

    struct Ride { std::uint32_t vertex, first, count; };
    std::vector<Ride> rides;
    std::vector<std::pair<std::uint32_t,float>> rideOn;
    std::vector<std::uint32_t> rideFrom;
    bool isCloth(std::size_t i) const { return part.empty() || part[i]==kCloth; }
    std::vector<std::pair<std::uint32_t,std::uint32_t>> layerSeams;

    float zMin = 0.0f, zMax = 0.0f;
    float height = 0.0f;
    bool hasNeckHole = false;
    bool ok = false;

    bool build(const std::vector<ShapeMeshInput>& inputs, ClothMeshInfo& info);

    void computeProxyNormals(const std::vector<V3>& pos, std::vector<V3>& outNormals) const;

    void reconstructShape(std::size_t shapeIdx,
                          const std::vector<V3>& proxyPos,
                          const std::vector<V3>& proxyNormals,
                          std::vector<V3>& outPos,
                          std::vector<V3>& outNorm,
                          std::vector<V3>& outTan) const;
};

bool detectNeckHole(const std::vector<V3>& pos, const std::vector<float>& hood, const std::vector<float>& cowl);

}
