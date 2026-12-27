// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "cloth_sim.h"

namespace dc {
struct CapeGearSlice {
    V3 c{},axis[3]{},lo{},hi{};
    float h[3]{};
    bool load(const OuterGearBox& box,const M34& inv,float scale) {
        c=inv.point(box.c);
        if (!finite(c) || !finite(box.half)) return false;
        V3 extent{};
        for (int k=0;k<3;++k) {
            const auto v=inv.vec(box.ax[k]);
            const float l=len2(v);
            if (!(l>1e-8f && l<1e8f)) return false;
            const auto a=axis[k]=v*(1.f/std::sqrt(l));
            h[k]=(&box.half.x)[k]*scale;
            if (!(h[k]>0.f && h[k]<200.f*scale)) return false;
            extent+=V3{std::abs(a.x),std::abs(a.y),std::abs(a.z)}*h[k];
        }
        lo=c-extent;hi=c+extent;
        return true;
    }
    float room(V3 a,V3 b,V3 d,float reach,float best) const {
        if ((a.x<lo.x && b.x<lo.x && d.x<lo.x) || (a.x>hi.x && b.x>hi.x && d.x>hi.x) ||
            (a.z<lo.z && b.z<lo.z && d.z<lo.z) || (a.z>hi.z && b.z>hi.z && d.z>hi.z) ||
            (a.y>hi.y-best && b.y>hi.y-best && d.y>hi.y-best) ||
            (a.y<lo.y-reach && b.y<lo.y-reach && d.y<lo.y-reach)) return best;
        a-=c;b-=c;d-=c;
        float enter=-reach;
        float exit=hi.y-c.y-std::min(a.y,std::min(b.y,d.y));
        const auto test=[&](V3 n,float r) {
            const float x=dot(a,n),y=dot(b,n),z=dot(d,n);
            const float left=std::min(x,std::min(y,z))-r,right=std::max(x,std::max(y,z))+r;

            if (left>std::abs(n.y)*reach || right< -std::abs(n.y)*reach) return false;
            if (n.y>1.e-7f) { exit=std::min(exit,-left/n.y); enter=std::max(enter,-right/n.y); }
            else if (n.y< -1.e-7f) { exit=std::min(exit,-right/n.y); enter=std::max(enter,-left/n.y); }
            return exit>best && enter<=exit && enter<=reach;
        };
        const auto testAxis=[&](const V3& n) {
            return test(n,h[0]*std::abs(dot(axis[0],n))+h[1]*std::abs(dot(axis[1],n))+h[2]*std::abs(dot(axis[2],n)));
        };
        for (int j=0;j<3;++j) if (!test(axis[j],h[j])) return best;
        if (!testAxis(cross(b-a,d-a))) return best;
        for (const auto edge:{b-a,d-b,a-d})
            for(const auto& v:axis) if (!testAxis(cross(edge,v))) return best;
        return exit;
    }
};

inline float capeGearOffset(float offset,float desired,float dt) {
    const float rate=desired>offset ? 68.f : 9.f;
    return offset+(desired-offset)*(1.f-std::exp(-std::clamp(dt,.001f,.05f)*rate));
}
inline void collectGearContacts(StepStats& out,const StepStats& layer) {
    for (unsigned i=0;i<std::min(layer.clearanceCount,kMaxOuterGear);++i) {
        const auto& c=layer.clearances[i];
        if (!std::isfinite(c.neededOutward) || !finite(c.outwardDir)) continue;
        unsigned j=0;
        while (j<out.clearanceCount && out.clearances[j].tag!=c.tag) ++j;
        if (j==out.clearanceCount) {
            if (j==kMaxOuterGear) continue;
            out.clearances[out.clearanceCount++]=c;
        } else if (out.clearances[j].neededOutward<c.neededOutward) out.clearances[j]=c;
    }
}

struct CapeMount {
    static constexpr float slopes[]={-.65f,-.5f,-.45f,-.4f,-.35f,-.3f,-.25f,-.15f,0,.15f,.25f,.3f,.35f,.4f,.45f,.5f,.65f};
    struct Range {
        float lo=1e6f,hi=-1e6f;
        void add(float v){lo=std::min(lo,v);hi=std::max(hi,v);}
        bool misses(const Range& b) const {return hi<=b.lo || b.hi<=lo;}
    };
    Range y,z,span[std::size(slopes)];
    void add(const V3& p) {
        if (!(len2(p)<40000.f)) return;
        y.add(p.y);z.add(p.z);
        for(size_t i=0;i<std::size(slopes);++i) span[i].add(p.x-p.z*slopes[i]);
    }
};
inline float quiverSlide(const CapeMount& weapon,const CapeMount& arrows,float limit) {
    if (weapon.y.misses(arrows.y) || weapon.z.misses(arrows.z) || !(limit>0)) return 0.f;
    float low=1e6f,high=1e6f;
    for(size_t i=0;i<std::size(CapeMount::slopes);++i) {
        const auto& a=weapon.span[i];
        const auto& b=arrows.span[i];
        if (a.misses(b)) return 0.f;
        low=std::min(low,(b.hi-a.lo)*.5f+.8f);
        high=std::min(high,(a.hi-b.lo)*.5f+.8f);
    }
    const auto& w=weapon.span[8];
    const auto& q=arrows.span[8];
    const auto cost=[&](float d) {
        if (std::abs(d)>limit) return 1e5f;
        const float width=std::max({w.hi-d,-w.lo+d,q.hi+d,-q.lo-d});
        return std::abs(d)+.35f*width;
    };
    if (std::min(low,high)>limit) return 0.f;
    return cost(high)<cost(-low) ? high : -low;
}

inline float seatNewGear(FrameInput& in,unsigned tag,const M34& inv,float limit) {
    const float scale=uniformScale(inv);
    if (!(scale>.0001f && std::isfinite(scale) && limit>0.f)) return 0.f;
    float offset=0.f;
    const auto n=std::min(in.outerGearCount,kMaxOuterGear);
    for (unsigned i=0;i<n;++i) {
        if (in.outerGear[i].tag!=tag) continue;
        CapeGearSlice s;
        if (!s.load(in.outerGear[i],inv,scale) || s.hi.z< -22.f || s.lo.z>23.f ||
            s.hi.x< -18.f || s.lo.x>18.f || s.lo.y>0.f) continue;
        offset=std::max(offset,(s.hi.y+14.f)/scale);
    }
    offset=std::min(limit,offset);
    const V3 d=unitOr(in.spine2World.vec({0,-1,0}),{0,-1,0})*offset;
    for(unsigned i=0;i<n;++i) if(in.outerGear[i].tag==tag) in.outerGear[i].c+=d;
    return offset;
}

}
