// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "armour_draw.h"
#include "manual_fit.h"
#include <array>
#include <cstddef>

namespace dc::cut {
struct CapeDraw {
    using Keys=std::vector<std::uint64_t>;
    using Lists=std::vector<std::vector<U16>>;
    Layout layout;
    U32 count=0,vertexCapacity=0;
    Lists draw;
    std::vector<std::vector<U32>> from;
    std::vector<Cutter::Tail> tail;

    bool build(Layout l,U32 n,const Lists& ids,U32 primaryCount,const std::vector<U32>& primaryTris,
               const std::vector<U32>& links={}) {
        *this=CapeDraw{};
        const bool shell=n!=primaryCount;
        if (!valid(l) || !n || n>65535 || !primaryCount || primaryCount>65535 || ids.empty() ||
            primaryTris.empty() || primaryTris.size()%3 || primaryTris.size()/3>65535 ||
            (shell && n!=2*primaryCount && n!=2*primaryCount+4)) return false;
        if (!links.empty()) {
            if (links.size()!=n) return false;
            for (U32 i=0;i<n;++i)
                if (links[i]>=primaryCount || (i<2*primaryCount && links[i]!=i%primaryCount)) return false;
        }
        layout=l; count=n; base=primaryCount;
        if (!links.empty() && n>2*base) extra.assign(links.begin()+2*base,links.end());
        const auto faces=U32(primaryTris.size()/3);
        std::unordered_map<std::uint64_t,U32> owner;
        owner.reserve(faces);
        for (U32 j=0;j<faces;++j) {
            const U32* v=primaryTris.data()+3*j;
            if (std::max({v[0],v[1],v[2]})>=base) return false;
            owner.try_emplace(dcp::fits::triangle(v[0],v[1],v[2]),j);
        }
        std::size_t total=0;
        for (const auto& part:ids) {
            if (part.size()%3 || part.size()/3>65534-total) return false;
            total+=part.size()/3;
        }
        if (!total) return false;
        source=ids;
        bind.resize(ids.size());
        bool found=false;
        for (std::size_t p=0;p<ids.size();++p) {
            auto& row=bind[p];
            row.resize(ids[p].size()/3);
            for (std::size_t j=0;j<row.size();++j) {
                const U16* q=ids[p].data()+3*j;
                if (std::max({q[0],q[1],q[2]})>=n) return false;
                const U32 a=primary(q[0]),b=primary(q[1]),c=primary(q[2]);
                if (a==kNone || b==kNone || c==kNone || a==b || b==c || c==a) continue;
                const auto it=owner.find(dcp::fits::triangle(a,b,c));
                if (it==owner.end()) continue;
                const U32* v=primaryTris.data()+3*it->second;
                const bool flip=b!=(a==v[0] ? v[1] : a==v[1] ? v[2] : v[0]);
                const U32 side=q[0]/base;
                row[j]={it->second,side<2 && q[1]/base==side && q[2]/base==side ? side : 2u,flip};
                found=true;
            }
        }
        if (!found || !reserveDraws(shell)) return false;
        first.resize(faces);
        return frame(nullptr);
    }

    template<class Cut>
    bool frame(const Cut* cut,const Keys& neck={},const Keys& bridges={}) {
        if (!cut) return frame(nullptr,neck,bridges);
        if (!vertexCapacity) return false;
        if (cut->changed.size()==first.size() && cut->tris.size()==3*cut->from.size()) {
            std::fill(first.begin(),first.end(),kNone);
            next.resize(cut->from.size());
            bool ok=true;
            for (std::size_t i=cut->from.size();i-->0;) {
                const auto f=cut->from[i];
                if (f>=first.size()) { ok=false; break; }
                if (!cut->changed[f]) continue;
                next[i]=first[f]; first[f]=U32(i);
            }
            if (ok) {
                remap.assign(cut->tail.size(),{kNone,kNone});
                if (write(cut->changed,cut->tris,cut->tail,neck,bridges)) return true;
            }
        }

        frame(nullptr,neck,bridges);
        return false;
    }
    bool frame(std::nullptr_t,const Keys& neck={},const Keys& bridges={}) {
        return vertexCapacity && write({},{},{},neck,bridges);
    }

    bool pack(std::vector<U8>& bytes) const {
        const auto stride=std::size_t(layout.stride);
        if (!vertexCapacity || bytes.size()<stride*count || count+tail.size()>vertexCapacity) return false;
        bytes.resize(stride*(count+tail.size()));
        for (std::size_t i=0;i<tail.size();++i) {
            const auto& x=tail[i];
            if (x.a>=count+i || x.b>=count+i) return false;
            blend(bytes.data()+(count+i)*stride,bytes.data()+x.a*stride,bytes.data()+x.b*stride,x.t,layout);
        }
        return true;
    }

private:
    static constexpr U32 kNone=~0u;
    struct Face { U32 id=kNone,side=0; bool flip=false; };
    U32 base=0;
    Lists source;
    std::vector<std::vector<Face>> bind;
    std::vector<U32> extra,first,next;
    std::vector<std::array<U32,2>> remap;

    static bool valid(const Layout& l) {
        const U32 pos=l.w ? 16u : 12u;
        const auto fits=[&](U32 at,U32 size=4) {
            return at==Layout::kNo || (at>=pos && at<=l.stride-size);
        };
        return l.stride>=pos && l.stride<=256 && fits(l.uv) && fits(l.uv2) && fits(l.normal) &&
               fits(l.tangent) && fits(l.color) && fits(l.skin,12) && fits(l.eye);
    }
    U32 primary(U32 v) const {
        if (v<base) return v;
        if (v<2*base) return v-base;
        return v-2*base<extra.size() ? extra[v-2*base] : kNone;
    }

    bool reserveDraws(bool shell) {
        const auto parts=source.size();
        const U32 limit=shell ? 4096u : 2048u;
        U32 spare=std::min({65535u-count,limit,std::max(shell ? 512u : 256u,count/2)});
        std::vector<std::size_t> size(parts),room(parts);
        std::size_t total=0,want=0;
        for (;;) {
            total=want=0;
            const auto minimum=std::size_t((count+spare+2)/3);
            for (std::size_t p=0;p<parts;++p) if (!source[p].empty()) {
                const auto n=source[p].size()/3;
                size[p]=std::max(n,minimum);
                room[p]=std::max(size[p],n+std::min<std::size_t>(limit,n/2+128))-size[p];
                total+=size[p]; want+=room[p];
            }
            if (total<=65534) break;
            if (!spare) return false;
            spare/=2;
        }
        vertexCapacity=count+spare;
        draw.resize(parts); from.resize(parts);
        for (std::size_t p=0;p<parts;++p) {
            const auto capacity=size[p]+(want<=65534-total ? room[p] : room[p]*(65534-total)/want);
            draw[p].resize(3*capacity);
            from[p].reserve(capacity);
        }
        return true;
    }

    U32 vertex(U32 v,U32 side,const U16* q,const std::vector<Cutter::Tail>& points,U32 depth=0) {
        if (v<base) {
            if (side<2) return v+side*base;
            for (int k=0;k<3;++k) if (primary(q[k])==v) return q[k];
            return kNone;
        }
        const U32 i=v-base;
        if (i>=points.size() || depth>=32) return kNone;
        if (side<2 && remap[i][side]!=kNone) return remap[i][side];
        const auto& x=points[i];
        if (x.a>=v || x.b>=v || !(x.t>=0 && x.t<=1)) return kNone;
        const U32 a=vertex(x.a,side,q,points,depth+1);
        if (a==kNone) return kNone;
        const U32 b=vertex(x.b,side,q,points,depth+1);
        if (b==kNone || count+tail.size()>=vertexCapacity) return kNone;
        const U32 id=count+U32(tail.size());
        tail.push_back({a,b,x.t});
        if (side<2) remap[i][side]=id;
        return id;
    }
    bool write(const std::vector<U8>& changed,const std::vector<U32>& tris,const std::vector<Cutter::Tail>& points,
               const Keys& neck,const Keys& bridges) {
        tail.clear();
        for (std::size_t p=0;p<source.size();++p) {
            auto& out=draw[p];
            auto& owners=from[p];
            owners.clear();
            std::size_t used=0;
            for (U32 j=0;j<bind[p].size();++j) {
                const U16* q=source[p].data()+3*j;
                const auto& f=bind[p][j];
                if (!bridges.empty() && std::binary_search(bridges.begin(),bridges.end(),dcp::fits::triangle(q[0],q[1],q[2]))) continue;
                if (!neck.empty() && std::binary_search(neck.begin(),neck.end(),
                    dcp::fits::triangle(primary(q[0]),primary(q[1]),primary(q[2])))) continue;
                if (changed.empty() || f.id==kNone || !changed[f.id]) {
                    if (used+3>out.size()) return false;
                    for (int k=0;k<3;++k) out[used++]=q[k];
                    owners.push_back(j);
                    continue;
                }
                for (U32 t=first[f.id];t!=kNone;t=next[t]) {
                    if (used+3>out.size()) return false;
                    for (U32 k=0;k<3;++k) {
                        const auto v=vertex(tris[t*3+(f.flip && k ? 3-k : k)],f.side,q,points);
                        if (v>=vertexCapacity) return false;
                        out[used++]=U16(v);
                    }
                    owners.push_back(j);
                }
            }
            std::fill(out.begin()+std::ptrdiff_t(used),out.end(),U16(0));
        }
        return true;
    }
};
}
