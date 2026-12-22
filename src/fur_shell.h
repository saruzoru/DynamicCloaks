// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "cloth_mesh.h"
#include <cmath>

namespace dc {
struct FurLink {
    std::uint32_t primary;
    V3 offset;
};
inline constexpr float kLayeredFur=.09f;

inline std::uint8_t PackUnit(float v) {
    if (!(v> -1.f)) return 0;
    if (v>=1.f) return 255;
    return static_cast<std::uint8_t>((v+1.f)*127.5f+.5f);
}

struct FurBasis {
    float bx;
    std::uint8_t normal[4],tangent[4];
};

inline bool MirroredBasis(V3 n,V3 t,V3 b) {
    const V3 c=cross(n,t);
    return len2(c)>.01f && dot(c,b)< -.5f*std::sqrt(len2(c)*len2(b));
}

inline FurBasis PackFurBasis(V3 n,V3 t,float sign=1.f) {
    n=unitOr(n,{0,-1,0});
    t=unitOr(t,{1,0,0});
    const auto b=unitOr(cross(n,t),{0,0,1})*sign;
    return {b.x,{PackUnit(n.x),PackUnit(n.y),PackUnit(n.z),PackUnit(b.y)},
            {PackUnit(t.x),PackUnit(t.y),PackUnit(t.z),PackUnit(b.z)}};
}

inline bool MatchFurShell(const ShapeMeshInput& base,const ShapeMeshInput& shell,
                         std::vector<FurLink>& links, std::vector<std::uint32_t>* bridges=nullptr) {
    if (bridges) bridges->clear();
    links.clear();
    const auto n=base.pos.size(),m=base.indices.size(),nv=shell.pos.size();
    const auto& ids=shell.indices;
    if (n<12 || n>65535 || m<18 || m%3 || ids.size()%3 || ids.size()<2*m ||
        (nv!=2*n && nv!=2*n+4)) return false;
    for (auto i:ids) if (i>=nv) return false;
    for (std::size_t j=0;j<m;++j)
        if (base.indices[j]>=n || ids[j]!=base.indices[j]) return false;

    std::size_t rev=m;
    while (rev<=ids.size()-m && ids[rev]<n) rev+=3;
    if (rev>ids.size()-m) return false;
    for (std::size_t j=0;j<m;j+=3) {
        if (ids[rev+j]!=n+base.indices[j] || ids[rev+j+1]!=n+base.indices[j+2] ||
            ids[rev+j+2]!=n+base.indices[j+1]) return false;
    }
    unsigned distant=0;
    for (std::size_t i=0;i<2*n;++i) {
        const auto d=len2(shell.pos[i]-base.pos[i<n ? i : i-n]);
        if (!(d<196.f)) return false;
        distant+=d>25.f;
    }
    if (distant>nv/16) return false;

    std::uint32_t extra[4]{};
    for(std::size_t i=2*n;i<nv;++i) {
        float best=.01f*.01f;
        bool found=false;
        for(std::size_t k=0;k<n;++k) {
            const float d=len2(shell.pos[i]-base.pos[k]);
            if (d<best) { extra[i-2*n]=std::uint32_t(k); best=d; found=true; }
        }
        if (!found) return false;
    }
    links.resize(nv);
    for(std::size_t i=0;i<nv;++i) {
        const auto k=i<2*n ? std::uint32_t(i<n ? i : i-n) : extra[i-2*n];
        links[i]={k,shell.pos[i]-base.pos[k]};
    }

    if (bridges && rev>m && nv==2*n+4 && ids.size()>=2*rev) {
        for (const auto& link:links) if (len2(link.offset)>.0001f) return true;
        auto opposite=[&](size_t v) { return v<n ? v+n : v+2; };
        bool longEdge=false;
        for (size_t j=m;j<rev;j+=3) {
            const auto a=ids[j],b=ids[j+1],c=ids[j+2];
            if (ids[rev+j]!=opposite(a) || ids[rev+j+1]!=opposite(c) ||
                ids[rev+j+2]!=opposite(b)) return true;
            const auto& p=shell.pos;
            if (len2(p[a]-p[b])>100 || len2(p[a]-p[c])>100 || len2(p[b]-p[c])>100) longEdge=true;
        }
        if (longEdge) for (size_t j=m;j<rev;j+=3) {
            bridges->push_back(std::uint32_t(j));
            bridges->push_back(std::uint32_t(rev+j));
        }
    }
    return true;
}

inline V3 PoseHidePoint(const V3& bind,const BoneSkin4& weights,
                        const std::vector<M34>& bones,const M34& inverse,const V3& fallback) {
    V3 q{};
    float sum=0;
    for (int k=0;k<4;++k) {
        const auto b=weights.bone[k];
        const float w=weights.w[k];
        if (w>0 && b<bones.size()) {
            q+=inverse.point(bones[b].point(bind))*w;
            sum+=w;
        }
    }
    return sum>.95f && finite(q) ? q/sum : fallback;
}
}
