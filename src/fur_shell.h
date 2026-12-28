// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "cloth_mesh.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string_view>

namespace dc {
struct FurLink {
    static constexpr std::uint16_t noBasis=0xffffu;
    std::uint16_t primary=0, basis=noBasis;
    V3 offset{};
    std::int8_t winding=0;
    std::int8_t along=127,across=0;

    FurLink()=default;
    FurLink(std::uint32_t p,V3 d) : primary(std::uint16_t(p)),offset(d) {}

    V3 tangent(V3 normal,V3 t) const {
        if (!winding) return t;
        return (t*float(along)+cross(normal,t)*float(across))*(1.f/127.f);
    }
};

struct FurMatchContext {
    std::size_t primaryCount=0,layerCount=0;
    std::vector<std::uint32_t> primary,layer;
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

class FurBasisMap {
    std::vector<std::uint64_t> table_;
    unsigned shift_=64;
    std::uint32_t limit_=0, slots_=0;
    bool repeated_=false;
public:
    FurBasisMap(std::size_t vertices,std::size_t layers) {
        if (layers<3 || !vertices) return;
        limit_=std::uint32_t(std::min<std::size_t>(vertices,FurLink::noBasis));
        std::size_t size=1;
        while (size<2*limit_) { size*=2; --shift_; }
        table_.resize(size);
    }
    void add(std::vector<FurLink>& links,const std::vector<std::uint8_t>& mirrored) {
        if (table_.empty()) return;
        for (std::size_t v=0;v<links.size();++v) {
            auto& l=links[v];
            l.basis=FurLink::noBasis;
            if (!l.winding) continue;
            const auto key=(std::uint64_t(l.primary)<<18) | (std::uint32_t(std::uint8_t(l.along))<<10) |
                           (std::uint32_t(std::uint8_t(l.across))<<2) | (l.winding<0 ? 2u : 0u) |
                           (v<mirrored.size() && mirrored[v] ? 1u : 0u);
            std::size_t i=(key*0x9e3779b97f4a7c15ULL)>>shift_;
            while (table_[i] && (table_[i]>>16)!=key) i=(i+1)&(table_.size()-1);
            if (table_[i]) {
                l.basis=std::uint16_t((table_[i]&0xffffu)-1);
                repeated_=true;
            } else if (slots_<limit_) {
                l.basis=std::uint16_t(slots_++);
                table_[i]=(key<<16)|slots_;
            }
        }
    }
    std::uint32_t count() const { return repeated_ ? slots_ : 0; }
};

class FurBasisCache {
    std::vector<FurBasis> packed_;
    std::vector<std::uint8_t> ready_;
    M34 frame_{};
    std::uint32_t slots_=0,active_=0;
public:
    void begin(std::uint32_t slots) {
        slots_=std::min<std::uint32_t>(slots,FurLink::noBasis);
        active_=0;
        ready_.clear();
    }
    bool accept(const M34& toSkin) {
        if (!slots_) return false;
        if (ready_.empty()) {
            frame_=toSkin;
            if (packed_.size()<slots_) packed_.resize(slots_);
            ready_.resize(slots_,0);
        } else {
            for (int r=0;r<3;++r) {
                if (std::memcmp(frame_.m[r],toSkin.m[r],3*sizeof(float))) {
                    active_=0;
                    return false;
                }
            }
        }
        active_=slots_;
        return true;
    }
    const FurBasis* get(const FurLink& link,const V3& n,const V3& t,float sign) {
        const auto i=link.basis;
        if (i>=active_) return nullptr;
        if (!ready_[i]) {
            packed_[i]=PackFurBasis(frame_.vec(n*float(link.winding)),frame_.vec(link.tangent(n,t)),sign);
            ready_[i]=1;
        }
        return &packed_[i];
    }
};

namespace fur_detail {
inline bool numbered(std::string_view name,std::string_view prefix) {
    if (!name.starts_with(prefix) || name.size()==prefix.size()) return false;
    for (const char c:name.substr(prefix.size())) if (c<'0' || c>'9') return false;
    return true;
}

inline bool closedPelt(const std::vector<std::uint32_t>& ids,std::uint32_t n,
                       std::size_t front,std::size_t end) {
    if (front<18 || front%3 || front>=end/2 || (end-2*front)%6 || end>ids.size()) return false;
    std::vector<std::uint32_t> edges;
    edges.reserve(front+(end-2*front)/6);
    std::vector<std::uint8_t> touched(n);
    auto add=[&](std::uint32_t a,std::uint32_t b) {
        edges.push_back((std::min(a,b)<<16)|(std::max(a,b)<<1)|std::uint32_t(a>b));
    };
    for (std::size_t j=0;j<front;j+=3) {
        const auto a=ids[j],b=ids[j+1],c=ids[j+2];
        if (a>=n || b>=n || c>=n || a==b || b==c || a==c ||
            ids[front+j]!=n+a || ids[front+j+1]!=n+c || ids[front+j+2]!=n+b) return false;
        touched[a]=touched[b]=touched[c]=1;
        add(a,b); add(b,c); add(c,a);
    }
    if (std::find(touched.begin(),touched.end(),0)!=touched.end()) return false;
    for (std::size_t j=2*front;j<end;j+=6) {
        const auto* t=ids.data()+j;
        const auto a=t[0],b=std::min(t[1],t[2]);
        if (a>=b || b>=n) return false;
        if (t[1]==b) {
            if (t[2]!=n+b || t[3]!=a || t[4]!=n+b || t[5]!=n+a) return false;
            add(a,b);
        } else {
            if (t[1]!=n+a || t[3]!=b || t[4]!=n+a || t[5]!=n+b) return false;
            add(b,a);
        }
    }
    if (edges.size()%2) return false;
    std::sort(edges.begin(),edges.end());
    for (std::size_t j=0;j<edges.size();j+=2)
        if ((edges[j]^edges[j+1])!=1u || (j && edges[j]==edges[j-2])) return false;
    return true;
}

inline bool matchPelt(const ShapeMeshInput& base,const ShapeMeshInput& shell,std::vector<FurLink>& links,
                      FurMatchContext* context) {
    const auto n=base.pos.size(),nv=shell.pos.size(),m=base.indices.size();
    const auto& ids=shell.indices;
    if (nv>65535) return false;
    const bool same=nv==n;
    if (same ? n%2 || !numbered(base.name,"TheHide.") ||
                   !(numbered(shell.name,"TheHide.") || numbered(shell.name,"Glow")) :
               nv!=4*n || base.name!="TheHide" || !numbered(shell.name,"Fur")) return false;
    const bool known=context && context->primaryCount==n && context->layerCount==nv &&
                     context->primary==base.indices && context->layer==ids;
    if (!known && same) {
        if (ids!=base.indices) return false;
        std::size_t front=0;
        while (front<m && ids[front]<n/2) ++front;
        if (!closedPelt(ids,std::uint32_t(n/2),front,m)) return false;
    } else if (!known) {
        const auto half=ids.size()/2;
        if (ids.size()%6 || half<m || !std::equal(base.indices.begin(),base.indices.end(),ids.begin()) ||
            !closedPelt(ids,std::uint32_t(n),m,half)) return false;
        for (std::size_t j=0;j<half;j+=3)
            if (ids[half+j]!=2*n+ids[j] || ids[half+j+1]!=2*n+ids[j+2] ||
                ids[half+j+2]!=2*n+ids[j+1]) return false;
    }
    if (context && !known) {
        context->primaryCount=n;
        context->layerCount=nv;
        context->primary=base.indices;
        context->layer=ids;
    }
    const bool basis=base.normal.size()==n && base.tangent.size()==n && shell.tangent.size()==nv;
    links.resize(nv);
    for (std::size_t i=0;i<n;++i) {
        const V3 normal=basis ? unitOr(base.normal[i],{}) : V3{};
        const V3 t=basis ? unitOr(base.tangent[i]-normal*dot(normal,base.tangent[i]),{}) : V3{};
        const V3 side=cross(normal,t);
        for (std::size_t v=i,copy=0;v<nv;v+=n,++copy) {
            const auto offset=shell.pos[v]-base.pos[i];
            if (!(len2(offset)<16.f)) { links.clear(); return false; }
            auto& link=links[v];
            link={std::uint32_t(i),offset};
            link.winding=copy==1 || copy==2 ? -1 : 1;
            if (basis) {
                const V3 uv=unitOr({dot(t,shell.tangent[v]),dot(side,shell.tangent[v]),0},{1,0,0});
                const auto pack=[](float x) { return std::int8_t(x*127.f+(x<0 ? -.5f : .5f)); };
                link.along=pack(uv.x);
                link.across=pack(uv.y);
            }
        }
    }
    return true;
}
}

inline bool MatchFurShell(const ShapeMeshInput& base,const ShapeMeshInput& shell,
                         std::vector<FurLink>& links, std::vector<std::uint32_t>* bridges=nullptr,
                         FurMatchContext* context=nullptr) {
    if (bridges) bridges->clear();
    links.clear();
    const auto n=base.pos.size(),m=base.indices.size(),nv=shell.pos.size();
    const auto& ids=shell.indices;
    if (n<12 || n>65535 || m<18 || m%3 || ids.size()%3) return false;
    if (nv==n || nv==4*n) return fur_detail::matchPelt(base,shell,links,context);
    if (ids.size()<2*m || (nv!=2*n && nv!=2*n+4)) return false;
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

struct PausedFur {
    std::vector<std::uint32_t> pins;
    std::vector<std::vector<std::uint32_t>> copies;
    std::vector<V3> positions;
    bool valid=false;

    PausedFur(const std::vector<RenderBinding>& hide, std::size_t count) : copies(count), positions(hide.size()) {
        for (std::uint32_t v=0;v<hide.size();++v)
            if (hide[v].freeWeight<=0) pins.push_back(v);
    }
    void link(std::size_t si,const std::vector<RenderBinding>& hide,const std::vector<FurLink>& links) {
        auto& out=copies[si];
        for (std::uint32_t v=0;v<links.size();++v) {
            const auto k=links[v].primary;
            if (k<hide.size() && hide[k].freeWeight<=0) out.push_back(v);
        }
    }
    template<class Pose>
    bool changed(Pose pose) {
        bool dirty=false;
        for (auto k:pins) {
            const auto p=pose(k);
            if (valid && len2(p-positions[k])<1.e-5f) continue;
            positions[k]=p;
            dirty=true;
        }
        valid=true;
        return dirty;
    }
    template<class Write>
    void apply(std::size_t si,const std::vector<FurLink>& links,float thickness,const M34& refToSkin,Write write) const {
        for (auto v:copies[si]) {
            const auto& l=links[v];
            write(v,refToSkin.point(positions[l.primary]+l.offset*thickness));
        }
    }
};
}
