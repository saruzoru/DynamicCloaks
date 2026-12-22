// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "rig_sim.h"
#include "cloth_sim.h"
#include <array>
#include <unordered_map>

namespace dc {
struct ArmourSurface {
    struct Point {
        V3 skin;
        BoneSkin4 weights;
        std::uintptr_t shape=0;
        std::uint32_t vertex=0;
    };
    std::vector<Point> points;
    std::vector<std::uint32_t> indices, skirtIndices, peltIndices;
    std::vector<std::uint32_t> tips[2];
    bool hood=false;
    std::vector<std::array<unsigned,3>> neighbours;
    void findShoulderFeatures(const std::vector<V3>& bind);
};

inline bool wrapsChest(const std::vector<V3>& pts) {
    unsigned chest=0, rim=0;
    float hem=0.f;
    for (auto v:pts) {
        chest+=v.y>4.f && v.z<6.f;
        rim+=std::abs(v.x)<3.f && v.z>21.f && std::abs(v.y-2.f)<3.f;
        hem=std::min(hem,v.z);
    }
    return chest>=12 || (hem> -42.f && rim>=12);
}

struct CapeLayer {
    std::vector<V3>& points;
    const ClothMesh* mesh=nullptr;
    const std::vector<std::uint32_t>* patches=nullptr;
};

struct MaskPose {
    const std::vector<BoneSkin4>& weights;
    const std::vector<V3>* skin;
    bool guardBack=false, neck=false, maskArmor=true;
    const std::vector<std::uint32_t>* patches=nullptr;
    bool wrapped=false;
    CapeLayer* capture=nullptr;
    const CapeLayer* inner=nullptr;

    const std::vector<V3>* rest=nullptr;
};
using Crossings = std::unordered_map<std::uintptr_t,std::vector<std::uint64_t>>;

struct LayerOffsets {
    std::vector<V3> proxy;
    bool build(const ClothMesh& mesh,const M34& toRef,const std::vector<V3>& shift) {
        if (shift.empty() || mesh.shapes.empty() || mesh.shapes[0].verts.size()!=shift.size()) return false;
        proxy.assign(mesh.restPos.size(),V3{});
        for (std::size_t i=0;i<shift.size();++i) {
            const auto& b=mesh.shapes[0].verts[i];
            if (b.tri==RenderBinding::kDirect && b.p0<proxy.size())
                proxy[b.p0]=toRef.vec(shift[i]);
        }
        return true;
    }
    V3 at(const ClothMesh& mesh,const RenderBinding& b) const {
        if (b.tri==RenderBinding::kDirect || b.tri>=mesh.tris.size()/3) return {};
        const auto* t=mesh.tris.data()+3*b.tri;
        return proxy[t[0]]*b.w0+proxy[t[1]]*b.w1+proxy[t[2]]*b.w2;
    }
};

struct Turn {
    V3 axis{};
    float w=1.f;
    V3 apply(const V3& v) const {
        const V3 t=cross(axis,v)*2.f;
        return v+t*w+cross(axis,t);
    }
};

inline Turn TurnBetween(const V3& a,const V3& b) {
    const float a2=len2(a),b2=len2(b);
    if (!(a2>1e-12f && b2>1e-12f && a2<1e12f && b2<1e12f)) return {};
    const V3 u=a*(1.f/std::sqrt(a2)),v=b*(1.f/std::sqrt(b2));
    V3 axis=cross(u,v);
    float w=1.f+dot(u,v);

    if (w<1.f) {
        const float s=len(axis);
        if (!(s>1e-6f)) return {};
        axis=axis*(1.f/s);
        w=1.f;
    }
    const float q=std::sqrt(len2(axis)+w*w);
    if (!(q>1e-6f) || len2(axis)<1e-12f) return {};
    return {axis*(1.f/q),w/q};
}

struct FaceContact {
    Crossings crossings;

    std::vector<V3> drawShift;

    std::vector<Turn> drawTurn;

    std::vector<unsigned> turnRoot;
    std::vector<float> turnSide;
    std::vector<V3> previousFit,poseSamples,warmStart,shoulderRest;
    bool warmIsPosition=false;

    std::vector<EdgeConstraint> drawEdges;
    std::vector<unsigned> drawWeld;

    std::vector<V3> drawPos,drawNrm,drawTan;
    bool drawFresh=false;

    struct RigidMap {
        std::weak_ptr<const ArmourSurface> surface;
        std::vector<V3> bind;
        std::vector<unsigned> vertices,dynamic;
        std::vector<float> front,top,rear;
        unsigned mode=0;
        bool classified=false;
    } rigid;
    std::vector<V3> lastPelt;
    std::vector<std::uint64_t> neckHits;
    std::vector<unsigned char> neckState;
    void resetDraw() { rigid.surface.reset(); drawEdges.clear(); drawWeld.clear(); drawFresh=false; lastPelt.clear(); drawShift.clear(); drawTurn.clear(); turnRoot.clear(); turnSide.clear(); previousFit.clear(); poseSamples.clear(); warmStart.clear(); shoulderRest.clear(); neckState.clear(); neckHits.clear(); collarLag.clear(); gearRests.clear(); }
    std::vector<float> lift, need;
    std::vector<V3> pos, normal;
    std::uint32_t shellId = 0;

    M34 refToSkin{};
    bool fitCollar = false;
    std::vector<GearLocal> gears;

    std::vector<V3> collarLag;
    float farOut = 0.f;
    float tucked = 0.f;
    float rise = 0.f;
    std::vector<V3> collarOffset, livePin;
    std::vector<float> drape;
    float tuck[2]{};

    std::vector<V3> lastArmour, lastPins, lastFit, lastDirections;
    std::vector<float> lastRequest;
    float reuseTime=1.f;
    bool lastAvoid=false;
    bool active = false, collarActive = false;
    void clear() { resetDraw(); crossings.clear(); reuseTime=1.f; tuck[0]=tuck[1]=0; lift.clear(); collarOffset.clear(); drape.clear(); livePin.clear(); active = collarActive = false; }
    void solve(const ClothMesh& mesh, const FrameInput& in, const SimParams& p, float dt, StepStats& stats, const MaskPose* draw=nullptr);

    void restGear(const FrameInput& in, const SimParams& p, StepStats& stats) const;
    std::vector<V3> gearRests;
};
}
