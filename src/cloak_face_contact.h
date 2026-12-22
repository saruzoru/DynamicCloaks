// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"
#include <emmintrin.h>

namespace dc::face_contact {
struct Triangle {
    V3 p[3];
};

inline bool crosses(const Triangle& a,const Triangle& b) {
    constexpr float tolerance=.000001f;
    const V3 na=cross(a.p[1]-a.p[0],a.p[2]-a.p[0]);
    const V3 nb=cross(b.p[1]-b.p[0],b.p[2]-b.p[0]);
    const V3 axis=cross(na,nb);
    if (!(len2(na)>1e-12f && len2(nb)>1e-12f && len2(axis)>1e-12f*len2(na)*len2(nb))) return false;
    auto section=[&](const Triangle& t,V3 origin,V3 n,float& lo,float& hi) {
        float d[3];
        for(int i=0;i<3;++i) d[i]=dot(t.p[i]-origin,n);
        const float eps=tolerance*std::sqrt(len2(n));
        if (!(std::min({d[0],d[1],d[2]}) < -eps && std::max({d[0],d[1],d[2]}) > eps)) return false;
        lo=1e30f; hi=-lo;
        for(int i=0;i<3;++i) {
            const int j=(i+1)%3;
            if ((d[i]<0)==(d[j]<0)) continue;
            const auto p=t.p[i]+(t.p[j]-t.p[i])*(d[i]/(d[i]-d[j]));
            const float u=dot(p-a.p[0],axis);
            lo=std::min(lo,u);
            hi=std::max(hi,u);
        }
        return true;
    };
    float l0,h0,l1,h1;
    return section(a,b.p[0],nb,l0,h0) && section(b,a.p[0],na,l1,h1) &&
           std::min(h0,h1)-std::max(l0,l1)>tolerance*std::sqrt(len2(axis));
}

inline float faceDistance2(const Triangle& f,V3 center) {
    const auto a=f.p[0]-center,b=f.p[1]-center,c=f.p[2]-center;
    const auto n=cross(b-a,c-a);
    const auto nn=len2(n);
    if (nn>1e-10f && dot(cross(a,b),n)>=0 && dot(cross(b,c),n)>=0 && dot(cross(c,a),n)>=0) {
        const auto d=dot(a,n);
        return d*d/nn;
    }
    auto segment=[](V3 a,V3 b) {
        const auto e=b-a;
        return len2(a+e*std::clamp(-dot(a,e)/std::max(1e-12f,len2(e)),0.f,1.f));
    };
    return std::min({segment(a,b),segment(b,c),segment(c,a)});
}
struct Neck {
    V3 base,mid,head;
    bool valid=false;
    Neck(V3 a,V3 b) {
        const auto d=b-a;
        valid=finite(a) && finite(b) && a.z>=10 && a.z<34 && std::abs(a.x)<12 &&
              std::abs(a.y)<15 && len2(d)>1 && len2(d)<324;
        if (!valid) return;
        const auto axis=unitOr(d,{0,0,1});
        base=a-axis*1.5f;
        mid=a+d*.43f;
        head=b+axis*3.f;
    }
    bool inside(const Triangle& t,bool hidden) const {
        if (!valid) return false;
        const auto test=[&](V3 p,float radius) {
            const float r=radius+(hidden ? .38f : 0.f);
            return faceDistance2(t,p)<r*r;
        };
        return test(base,5.15f) || test(mid,5.1f) || test(head,6.6f);
    }
};

struct Result {
    float lift = 0.0f;
    bool capped = false;
};

inline Result requiredLift(const Triangle& cloth, const Triangle& armor,
                           V3 outward, float clearance, float maxLift,
                           bool includeEdgeCrossings = true) {
    if (!finite(outward) || std::abs(len2(outward) - 1.0f) > 1e-3f ||
        !(clearance >= 0.0f) || !(maxLift > 0.0f)) return {};
    const auto area = [outward](V3 a, V3 b) { return dot(cross(a, b), outward); };
    const auto projectedArea = [&](const Triangle& t) {
        return area(t.p[1] - t.p[0], t.p[2] - t.p[0]);
    };
    constexpr float eps = 1e-6f;
    if (std::abs(projectedArea(cloth)) < eps || std::abs(projectedArea(armor)) < eps)
        return {};

    float need = 0.0f;
    const auto corners = [&](const Triangle& src, const Triangle& dst, float sign) {
        const V3 u = dst.p[1] - dst.p[0], v = dst.p[2] - dst.p[0];
        const float det = area(u, v);
        for (V3 p : src.p) {
            const V3 rel = p - dst.p[0];
            const float s = area(rel, v) / det, t = area(u, rel) / det;
            if (s < -eps || t < -eps || s + t > 1.0f + eps) continue;
            const float depth = sign * dot(rel - u * s - v * t, outward);
            need = std::max(need, clearance + depth);
        }
    };
    corners(armor, cloth, 1.0f);
    corners(cloth, armor, -1.0f);
    if (includeEdgeCrossings) {
        for (int i = 0; i < 3; ++i) {
            const V3 p = cloth.p[i], u = cloth.p[(i + 1) % 3] - p;
            for (int j = 0; j < 3; ++j) {
                const V3 q = armor.p[j], v = armor.p[(j + 1) % 3] - q;
                const float det = area(u, v);
                if (std::abs(det) < eps) continue;
                const float s = area(q - p, v) / det;
                const float t = area(q - p, u) / det;
                if (s < -eps || t < -eps || s > 1.0f + eps || t > 1.0f + eps) continue;
                const float depth = dot((q - p) + v * t - u * s, outward);
                need = std::max(need, clearance + depth);
            }
        }
    }
    return {std::min(need, maxLift), need > maxLift};
}

struct Batch {
    __m128 x,y,z;
    static Batch splat(V3 p) {
        return {_mm_set1_ps(p.x),_mm_set1_ps(p.y),_mm_set1_ps(p.z)};
    }
    static Batch pack(V3 a,V3 b,V3 c) {
        return {_mm_set_ps(c.x,c.x,b.x,a.x),_mm_set_ps(c.y,c.y,b.y,a.y),_mm_set_ps(c.z,c.z,b.z,a.z)};
    }
    Batch operator-(Batch b) const {return {_mm_sub_ps(x,b.x),_mm_sub_ps(y,b.y),_mm_sub_ps(z,b.z)};}
    Batch operator+(Batch b) const {return {_mm_add_ps(x,b.x),_mm_add_ps(y,b.y),_mm_add_ps(z,b.z)};}
    Batch operator*(__m128 s) const {return {_mm_mul_ps(x,s),_mm_mul_ps(y,s),_mm_mul_ps(z,s)};}
    __m128 dot3(Batch b) const {
        const auto xy=_mm_add_ps(_mm_mul_ps(x,b.x),_mm_mul_ps(y,b.y));
        return _mm_add_ps(xy,_mm_mul_ps(z,b.z));
    }
    Batch cross3(Batch b) const {
        return {_mm_sub_ps(_mm_mul_ps(y,b.z),_mm_mul_ps(z,b.y)),
                _mm_sub_ps(_mm_mul_ps(z,b.x),_mm_mul_ps(x,b.z)),
                _mm_sub_ps(_mm_mul_ps(x,b.y),_mm_mul_ps(y,b.x))};
    }
};
struct LiftQuery {
    const Triangle& cloth;
    V3 direction;
    Batch dir,points,edges;
    float area;
    LiftQuery(const Triangle& t,V3 d):cloth(t),direction(d),dir(Batch::splat(d)),
        points(Batch::pack(t.p[0],t.p[1],t.p[2])),
        edges(Batch::pack(t.p[1],t.p[2],t.p[0])-points),
        area(dot(cross(t.p[1]-t.p[0],t.p[2]-t.p[0]),d)) {}

    float lift(const Triangle& armour,float gap) const {
        constexpr float eps=1e-6f;
        const auto* a=armour.p;
        const float areaB=dot(cross(a[1]-a[0],a[2]-a[0]),direction);
        if (std::abs(area)<eps || std::abs(areaB)<eps) return 0.f;
        const auto lo=_mm_set1_ps(-eps), hi=_mm_set1_ps(1.f+eps);
        const auto clearance=_mm_set1_ps(gap);
        auto most=_mm_setzero_ps();
        auto corners=[&](Batch src,const V3* dst,float det,float sign) {
            const auto u=Batch::splat(dst[1]-dst[0]),v=Batch::splat(dst[2]-dst[0]);
            const auto rel=src-Batch::splat(dst[0]);
            const auto denom=_mm_set1_ps(det);
            const auto s=_mm_div_ps(rel.cross3(v).dot3(dir),denom);
            const auto t=_mm_div_ps(u.cross3(rel).dot3(dir),denom);
            auto valid=_mm_and_ps(_mm_cmpge_ps(s,lo),_mm_cmpge_ps(t,lo));
            valid=_mm_and_ps(valid,_mm_cmple_ps(_mm_add_ps(s,t),hi));
            const auto depth=_mm_mul_ps(_mm_set1_ps(sign),(rel-u*s-v*t).dot3(dir));
            most=_mm_max_ps(most,_mm_and_ps(valid,_mm_add_ps(clearance,depth)));
        };
        corners(Batch::pack(a[0],a[1],a[2]),cloth.p,area,1.f);
        corners(points,a,areaB,-1.f);
        for (int j=0;j<3;++j) {
            const auto rel=Batch::splat(a[j])-points;
            const auto v=Batch::splat(a[(j+1)%3]-a[j]);
            const auto det=edges.cross3(v).dot3(dir);
            auto valid=_mm_cmpge_ps(_mm_andnot_ps(_mm_set1_ps(-0.f),det),_mm_set1_ps(eps));
            const auto denom=_mm_or_ps(_mm_and_ps(valid,det),_mm_andnot_ps(valid,_mm_set1_ps(1.f)));
            const auto s=_mm_div_ps(rel.cross3(v).dot3(dir),denom);
            const auto t=_mm_div_ps(rel.cross3(edges).dot3(dir),denom);
            valid=_mm_and_ps(valid,_mm_and_ps(_mm_cmpge_ps(s,lo),_mm_cmple_ps(s,hi)));
            valid=_mm_and_ps(valid,_mm_and_ps(_mm_cmpge_ps(t,lo),_mm_cmple_ps(t,hi)));
            const auto depth=(rel+v*t-edges*s).dot3(dir);
            most=_mm_max_ps(most,_mm_and_ps(valid,_mm_add_ps(clearance,depth)));
        }
        float hits[4];
        _mm_storeu_ps(hits,most);
        return std::max(hits[0],std::max(hits[1],hits[2]));
    }
};

}
