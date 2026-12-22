// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "cloth_mesh.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace dc::repair {
using Id = std::uint32_t;
using List = std::vector<Id>;
using Points = std::vector<V3>;
constexpr Id none = ~Id{};
constexpr size_t maxAdded = 256 * 3;

struct Edge {
    Id a=0, b=0, start=0, end=0;
    V3 normal{};
    unsigned count=0;
};
inline std::uint64_t key(Id a,Id b) {
    return (std::uint64_t(std::min(a,b))<<32) | std::max(a,b);
}
using Edges = std::unordered_map<std::uint64_t,Edge>;
struct Rim {
    List ids;
    V3 center{}, area{};
    float length=0, maxEdge=0, radius=0;
    bool joined=false;
};

inline List weld(const Points& p) {
    std::unordered_map<std::uint64_t,List> cells;
    List rep;
    rep.reserve(p.size());
    auto cell=[](int x,int y,int z) {
        return (std::uint64_t(x+1048576)<<42)|(std::uint64_t(y+1048576)<<21)|std::uint64_t(z+1048576);
    };
    for (Id i=0;i<p.size();++i) {
        if (!finite(p[i]) || len2(p[i])>4000000.f) return {};
        const int x=int(std::floor(p[i].x*500)),y=int(std::floor(p[i].y*500)),z=int(std::floor(p[i].z*500));
        Id hit=i;
        for (int dx=-1;dx<=1 && hit==i;++dx)
            for (int dy=-1;dy<=1 && hit==i;++dy)
                for (int dz=-1;dz<=1 && hit==i;++dz) {
                    auto it=cells.find(cell(x+dx,y+dy,z+dz));
                    if (it==cells.end()) continue;
                    for (auto j:it->second) if (len2(p[j]-p[i])<=4e-6f) {hit=j; break;}
                }
        if (hit==i) cells[cell(x,y,z)].push_back(i);
        rep.push_back(hit);
    }
    return rep;
}

inline bool followsRim(const Points& p,const List& a,const List& b) {
    float total=0;
    for (auto i:a) {
        float best=4.f;
        V3 prev=p[b.back()];
        for (auto j:b) {
            const auto e=p[j]-prev, v=p[i]-prev;
            const float t=std::clamp(dot(e,v)/std::max(len2(e),1e-10f),0.f,1.f);
            best=std::min(best,len2(v-e*t));
            prev=p[j];
        }
        if (best>3.61f) return false;
        total+=std::sqrt(best);
    }
    return total<=.55f*float(a.size());
}

inline bool stitch(const Points& p,const List& rep,const Edges& edges,const Rim& a,const Rim& b,List& out) {
    const auto n=a.ids.size(),m=b.ids.size();
    if (n<8 || m<8 || std::max(n,m)>2*std::min(n,m) || out.size()+3*(n+m)>maxAdded ||
        std::abs(a.length-b.length)>.08f*std::max(a.length,b.length) ||
        len2(a.center-b.center)>9.f || dot(unitOr(a.area,{}),unitOr(b.area,{}))>-.94f ||
        !followsRim(p,a.ids,b.ids) || !followsRim(p,b.ids,a.ids)) return false;
    size_t start=0,other=0;
    float best=1e10f;
    for (size_t i=0;i<n;++i) for (size_t j=0;j<m;++j) {
        const float d=len2(p[a.ids[i]]-p[b.ids[j]]);
        if (d<best) {best=d;start=i;other=j;}
    }
    auto left=[&](size_t i){return a.ids[(start+i)%n];};
    auto right=[&](size_t j){return b.ids[(other+m-j)%m];};

    const float edge=std::max(a.maxEdge,b.maxEdge);
    const float limit=std::clamp(std::sqrt(edge*edge+3.61f),2.f,6.f);
    const size_t stride=m+1;
    struct Node { float cost=1e10f; int step=0; };
    std::vector<Node> path((n+1)*stride);
    for (size_t i=0;i<=n;++i) for (size_t j=0;j<=m;++j) {
        const Id l=left(i),r=right(j);
        const float d=len2(p[l]-p[r]);
        if (d>limit*limit || edges.contains(key(rep[l],rep[r]))) continue;
        auto& q=path[i*stride+j];
        if (!i && !j) { q.cost=0; continue; }
        auto relax=[&](const Node& from,int step,Id prev) {
            if (from.cost+d>=q.cost || len2(cross(p[r]-p[l],p[prev]-p[l]))<1e-10f) return;
            q={from.cost+d,step};
        };
        if (i) relax(path[(i-1)*stride+j],1,left(i-1));
        if (j) relax(path[i*stride+j-1],2,right(j-1));
    }
    List added;
    for (size_t i=n,j=m;i||j;) {
        const auto step=path[i*stride+j].step;
        if (!step || (i==n && !j) || (!i && j==m)) return false;
        const Id l=left(i),r=right(j);
        if (step==1) added.insert(added.end(),{l,left(--i),r});
        else added.insert(added.end(),{r,l,right(--j)});
    }
    out.insert(out.end(),added.begin(),added.end());
    return true;
}

inline void fill(const Points& p,const List& rep,const Edges& edges,const Rim& rim,List& out) {
    const auto& ids=rim.ids;
    if (ids.size()>8 || rim.radius>4.5f || rim.length>20.f || out.size()+3*(ids.size()-2)>maxAdded) return;
    const auto normal=unitOr(rim.area,{});
    if (len2(normal)<.9f) return;
    float agree=0;
    for (size_t i=0;i<ids.size();++i) {
        const auto a=ids[i], b=ids[(i+1)%ids.size()];
        const auto& edge=edges.at(key(rep[a],rep[b]));
        const auto u=p[a]-rim.center,v=p[b]-rim.center;
        if (std::abs(dot(u,normal))>.15f*rim.radius || dot(edge.normal,normal)>.05f) return;
        agree+=dot(unitOr(cross(u,v),{}),edge.normal);
    }
    if (agree>-.7f*float(ids.size())) return;
    List ring=ids,added;
    auto side=[&](Id a,Id b,Id c){return dot(cross(p[b]-p[a],p[c]-p[a]),normal);};
    while (ring.size()>=3) {
        const auto n=ring.size();
        bool found=false;
        for (size_t j=0;j<n;++j) {
            Id a=ring[(j+n-1)%n],b=ring[j],c=ring[(j+1)%n];
            if (side(a,b,c)<1e-5f || (n>3 && edges.contains(key(rep[a],rep[c])))) continue;
            bool occupied=false;
            for (auto v:ring) if (v!=a && v!=b && v!=c && side(a,b,v)>=-1e-5f &&
                    side(b,c,v)>=-1e-5f && side(c,a,v)>=-1e-5f) occupied=true;
            if (occupied) continue;
            added.insert(added.end(),{c,b,a});
            ring.erase(ring.begin()+j);
            found=true;
            break;
        }
        if (!found) return;
    }
    out.insert(out.end(),added.begin(),added.end());
}

inline List patches(const ShapeMeshInput& src) {
    const auto& p=src.pos;
    const auto& ids=src.indices;
    if (p.empty() || p.size()>65535 || ids.empty() || ids.size()%3 || ids.size()>=65535*3) return {};
    const auto rep=weld(p);
    if (rep.empty()) return {};
    Edges edges;
    edges.reserve(ids.size()/2);
    std::vector<unsigned char> bad(p.size()),seen(p.size());
    for (size_t i=0;i<ids.size();i+=3) {
        const auto* t=ids.data()+i;
        if (t[0]>=p.size() || t[1]>=p.size() || t[2]>=p.size()) return {};
        const auto normal=unitOr(cross(p[t[1]]-p[t[0]],p[t[2]]-p[t[0]]),{});
        for (int k=0;k<3;++k) {
            const auto u=t[k],v=t[(k+1)%3],a=rep[u],b=rep[v];
            auto& e=edges[key(a,b)];
            if (!e.count) e={a,b,u,v,normal,1};
            else if (++e.count>2 || e.a!=b) bad[a]=bad[b]=1;
            if (a==b || len2(normal)<.9f) bad[a]=bad[b]=1;
        }
    }
    std::vector<const Edge*> next(p.size());
    List prev(p.size(),none);
    for (const auto& pair:edges) {
        const auto& e=pair.second;
        if (e.count!=1) continue;
        if (next[e.a]) bad[e.a]=1;
        if (prev[e.b]!=none) bad[e.b]=1;
        next[e.a]=&e;
        prev[e.b]=e.a;
    }
    std::vector<Rim> rims;
    for (Id i=0;i<p.size();++i) {
        if (seen[i] || !next[i]) continue;
        Rim r;
        Id j=i;
        while (!seen[j] && !bad[j] && next[j] && prev[j]!=none) {
            seen[j]=1;
            const auto& edge=*next[j];
            r.ids.push_back(edge.start);
            r.center+=p[edge.start];
            const float d=len(p[edge.start]-p[edge.end]);
            r.maxEdge=std::max(r.maxEdge,d);
            r.length+=d;
            j=edge.b;
        }
        if (j!=i || r.ids.size()<3 || r.ids.size()>64) continue;
        r.center=r.center/float(r.ids.size());
        V3 prior=p[r.ids.back()]-r.center;
        for (auto v:r.ids) {
            const auto q=p[v]-r.center;
            r.area+=cross(prior,q);
            r.radius=std::max(r.radius,len(q));
            prior=q;
        }
        if (rims.size()>=128) return {};
        rims.push_back(std::move(r));
    }
    List out;
    for (size_t i=0;i<rims.size();++i) {
        auto& a=rims[i];
        if (a.joined) continue;
        for (size_t j=i+1;j<rims.size();++j) {
            auto& b=rims[j];
            if (!b.joined && stitch(p,rep,edges,a,b,out)) {
                a.joined=b.joined=true;
                break;
            }
        }
        if (!a.joined) fill(p,rep,edges,a,out);
    }
    if (ids.size()+out.size()>65535*3) return {};
    return out;
}

inline bool extend(const List& added,const std::uint16_t* original,const List& mapped,
                   std::vector<std::uint16_t>& gpu,std::vector<std::uint16_t>& cpu) {
    if (!original || added.empty() || added.size()>maxAdded || added.size()%3 ||
        gpu.empty() || mapped.size()!=gpu.size() || gpu.size()%3 || gpu.size()+added.size()>65535*3) return false;
    const size_t n=gpu.size();
    List local(size_t(*std::max_element(gpu.begin(),gpu.end()))+1,none);
    for (size_t i=0;i<n;++i) {
        if (mapped[i]>=local.size()) return false;
        auto& v=local[mapped[i]];
        if (v!=none && v!=original[i]) return false;
        v=original[i];
    }
    for (auto v:added) if (v>=local.size() || local[v]==none) return false;
    cpu.assign(original,original+n);
    for (auto v:added) {
        cpu.push_back(std::uint16_t(local[v]));
        gpu.push_back(std::uint16_t(v));
    }
    return true;
}
}
