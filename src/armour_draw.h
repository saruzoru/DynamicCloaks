// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#pragma once
#include "armour_cut.h"
#include "face_contact.h"
#include <cstring>
#include <memory>

namespace dc::cut {
using U8 = std::uint8_t;
using U16 = std::uint16_t;

inline float fromHalf(U16 h) {
    const U32 sign=U32(h&0x8000u)<<16,e=(h>>10)&31u,m=h&1023u;
    if (!e) { const float f=float(m)*5.9604644775390625e-8f; return sign ? -f : f; }
    const U32 bits=sign|(e==31 ? 0x7F800000u : (e+112u)<<23)|(m<<13);
    float f; std::memcpy(&f,&bits,4); return f;
}
inline U16 toHalf(float f) {
    U32 b; std::memcpy(&b,&f,4);
    const U16 sign=U16((b>>16)&0x8000u);
    const float a=std::abs(f);
    if (!(a<65504.f)) return a>=65504.f ? U16(sign|0x7BFFu) : sign;
    if (a<6.103515625e-5f) return U16(sign|U16(std::lround(a*16777216.f)));
    std::memcpy(&b,&a,4);
    return U16(sign|((b+0x1000u-0x38000000u)>>13));
}

struct Layout {
    static constexpr U32 kNo=~0u;
    U32 stride=0,uv=kNo,uv2=kNo,normal=kNo,tangent=kNo,color=kNo,skin=kNo,eye=kNo;
    bool w=false;
    bool operator==(const Layout&) const = default;
};

inline void blend(U8* out,const U8* a,const U8* b,float t,const Layout& l) {
    std::memcpy(out,t<.5f ? a : b,l.stride);
    const auto real=[&](U32 at) {
        float x,y; std::memcpy(&x,a+at,4); std::memcpy(&y,b+at,4);
        x+=(y-x)*t; std::memcpy(out+at,&x,4);
    };
    const auto half=[&](U32 at) {
        U16 x,y; std::memcpy(&x,a+at,2); std::memcpy(&y,b+at,2);
        const float p=fromHalf(x),q=fromHalf(y);
        x=toHalf(p+(q-p)*t); std::memcpy(out+at,&x,2);
    };
    const auto bytes=[&](U32 at) { for (U32 k=at;k<at+4;++k) out[k]=U8(float(a[k])+(float(b[k])-float(a[k]))*t+.5f); };
    for (U32 k=0;k<(l.w ? 4u : 3u);++k) real(4*k);
    if (l.uv!=Layout::kNo) { half(l.uv); half(l.uv+2); }
    if (l.uv2!=Layout::kNo) { half(l.uv2); half(l.uv2+2); }
    if (l.normal!=Layout::kNo) bytes(l.normal);
    if (l.tangent!=Layout::kNo) bytes(l.tangent);
    if (l.color!=Layout::kNo) bytes(l.color);
    if (l.eye!=Layout::kNo) real(l.eye);
    if (l.skin==Layout::kNo) return;
    U8 bone[8]; float w[8]; int n=0; float sum=0;
    for (int side=0;side<2;++side) for (int k=0;k<4;++k) {
        const U8* p=(side ? b : a)+l.skin;
        U16 h; std::memcpy(&h,p+2*k,2);
        const float x=fromHalf(h)*(side ? t : 1-t);
        if (!(x>0)) continue;
        int j=0;
        while (j<n && bone[j]!=p[8+k]) ++j;
        if (j==n) { bone[n]=p[8+k]; w[n++]=0; }
        w[j]+=x; sum+=x;
    }
    float kept=0;
    for (int i=0;i<4 && i<n;++i) {
        int best=i;
        for (int j=i+1;j<n;++j) if (w[j]>w[best]) best=j;
        std::swap(w[i],w[best]); std::swap(bone[i],bone[best]);
        kept+=w[i];
    }
    for (int k=0;k<4;++k) {
        const U16 h=k<n && kept>0 ? toHalf(w[k]*sum/kept) : U16(0);
        std::memcpy(out+l.skin+2*k,&h,2);
        out[l.skin+8+k]=k<n ? bone[k] : U8(0);
    }
}

struct Buffer {
    Layout layout;
    U32 source=0,tailAt=0,tailMax=0,used=0;
    std::vector<U8> bytes;
};

struct Piece {
    std::uintptr_t shape=0;
    U32 buffer=0;
    std::vector<U16> source;
    std::vector<U16> fixed;
    std::vector<U16> whole;
    std::vector<U16> draw;
};

struct ArmourDraw {
    std::shared_ptr<const ArmourSurface> surface;
    std::vector<M34> mats;
    bool wholeCloth=false;
    std::vector<Buffer> buffers;
    std::vector<Piece> pieces;
    Mesh mesh;
    Maps maps;
    Cutter cutter;
    float step=0;
    bool cutNow=false;

    bool build() {
        if (!surface || pieces.empty()) return false;
        const auto& pts=surface->points;
        struct Entry { std::uint64_t key; U32 shape,piece,tri; bool used; };
        std::vector<Entry> have;
        std::unordered_map<std::uintptr_t,U32> shapes;
        const auto key=[](U32 a,U32 b,U32 c) {
            while (a>b || a>c) { const U32 x=a; a=b; b=c; c=x; }
            return std::uint64_t(a)<<32|std::uint64_t(b)<<16|c;
        };
        for (U32 p=0;p<pieces.size();++p) {
            auto& q=pieces[p];
            if (q.buffer>=buffers.size() || q.source.size()%3) return false;
            const U32 s=shapes.try_emplace(q.shape,U32(shapes.size())).first->second;
            for (U32 t=0;t+2<q.source.size();t+=3) {
                for (U32 k=0;k<3;++k) if (q.source[t+k]>=buffers[q.buffer].source) return false;
                have.push_back({key(q.source[t],q.source[t+1],q.source[t+2]),s,p,t,false});
            }
        }
        const auto less=[](const Entry& a,const Entry& b) { return a.shape!=b.shape ? a.shape<b.shape : a.key<b.key; };
        std::stable_sort(have.begin(),have.end(),less);
        std::vector<U32> idx,local(pts.size(),~0u);
        std::vector<V3> bind;
        std::vector<U32> group,vertex;
        point.clear(); pieceOf.clear();

        std::vector<U8> wanted(pts.size(),0);
        std::vector<std::pair<std::array<U32,3>,U32>> found;
        const auto swings=[&](const ArmourSurface::Point& q) {
            for (int k=0;k<4;++k) if (q.weights.w[k]>.05f && q.weights.bone[k]<surface->physics.size() && surface->physics[q.weights.bone[k]]) return true;
            return false;
        };
        const auto take=[&](const std::vector<U32>& ids) {
            for (std::size_t t=0;t+2<ids.size();t+=3) {
                const auto &a=pts[ids[t]],&b=pts[ids[t+1]],&c=pts[ids[t+2]];
                if (!a.shape || a.shape!=b.shape || a.shape!=c.shape) continue;
                if (wholeCloth && (swings(a) || swings(b) || swings(c))) continue;
                const auto s=shapes.find(a.shape);
                if (s==shapes.end()) continue;
                const Entry want{key(a.vertex,b.vertex,c.vertex),s->second,0,0,false};
                for (auto it=std::lower_bound(have.begin(),have.end(),want,less);it!=have.end() && it->shape==want.shape && it->key==want.key;++it) {
                    if (it->used) continue;
                    it->used=true;
                    found.push_back({{ids[t],ids[t+1],ids[t+2]},it->piece});
                    for (int k=0;k<3;++k) wanted[ids[t+k]]=1;
                    break;
                }
            }
        };
        take(surface->indices); take(surface->skirtIndices); take(surface->peltIndices);
        if (found.empty()) return false;
        for (U32 i=0;i<pts.size();++i) if (wanted[i]) {
            local[i]=U32(bind.size());
            point.push_back(i); bind.push_back(pts[i].skin); vertex.push_back(pts[i].vertex); group.push_back(shapes[pts[i].shape]);
        }
        for (const auto& [t,p]:found) { for (U32 i:t) idx.push_back(local[i]); pieceOf.push_back(U16(p)); }
        for (const auto& e:have) if (!e.used) {
            auto& q=pieces[e.piece];
            for (U32 k=0;k<3;++k) q.fixed.push_back(q.source[e.tri+k]);
        }

        bool apart=false;
        if (!mats.empty()) {
            std::unordered_map<std::uint64_t,U32> at;
            for (U32 i=0;i<bind.size() && !apart;++i) {
                const auto [it,fresh]=at.try_emplace(Mesh::place(bind[i]),i);
                if (fresh || group[it->second]==group[i]) continue;
                const V3 a=posed(pts[point[i]],mats),b=posed(pts[point[it->second]],mats);
                apart=Maps::known(a) && Maps::known(b) && len2(a-b)>.25f;
            }
        }
        std::vector<std::size_t> n(pieces.size()),room(pieces.size());

        const auto lengths=[&] {
            std::fill(n.begin(),n.end(),std::size_t{0});
            for (U32 f:mesh.from) ++n[pieceOf[f]];
            std::vector<std::size_t> sum(buffers.size(),0),want(buffers.size(),0);
            for (std::size_t p=0;p<pieces.size();++p) {
                room[p]=std::min<std::size_t>(n[p]/2+64,4000);
                n[p]+=pieces[p].fixed.size()/3;
                sum[pieces[p].buffer]+=n[p]; want[pieces[p].buffer]+=room[p];
            }
            for (std::size_t p=0;p<pieces.size();++p) {
                const auto b=pieces[p].buffer;
                if (sum[b]>65535) return false;
                const std::size_t left=65535-sum[b];
                if (left*4<want[b] && step<1e6f) return false;
                if (left<want[b]) room[p]=room[p]*left/want[b];
            }
            return true;
        };

        for (step=5.f;;step=step<13.f ? step*1.4f : 1e6f) {
            if (mesh.build(bind,idx,step,std::max<std::size_t>(24000,bind.size()*5/4),apart ? &group : nullptr) && place(vertex) && lengths()) break;
            if (step>=1e6f) return false;
        }
        for (std::size_t p=0;p<pieces.size();++p) pieces[p].draw.assign((n[p]+room[p])*3,0);
        cutter.tris=mesh.tris; cutter.from=mesh.from; cutter.tail.clear();
        emit();
        for (auto& p:pieces) p.whole=p.draw;
        cutNow=false;
        return true;
    }

    bool rebase(const std::shared_ptr<const ArmourSurface>& next) {
        std::unordered_map<std::uintptr_t,std::vector<U32>> at;
        std::vector<U32>* row=nullptr;
        std::uintptr_t of=0;
        for (U32 i=0;i<next->points.size();++i) {
            const auto& q=next->points[i];
            if (!q.shape || q.vertex>0xFFFF) continue;
            if (!row || of!=q.shape) { of=q.shape; row=&at[of]; }
            if (row->size()<=q.vertex) row->resize(std::size_t(q.vertex)+1,~0u);
            (*row)[q.vertex]=i;
        }
        std::vector<U32> to(point.size());
        for (std::size_t i=0;i<point.size();++i) {
            const auto& q=surface->points[point[i]];
            const auto it=at.find(q.shape);
            if (it==at.end() || q.vertex>=it->second.size()) return false;
            to[i]=it->second[q.vertex];
            if (to[i]==~0u || len2(next->points[to[i]].skin-q.skin)>1e-4f) return false;
        }
        point=std::move(to);
        surface=next;
        return true;
    }

    const std::vector<V3>& pose(const std::vector<M34>& now,const M34& toTorso) {
        skin.resize(now.size());
        for (std::size_t i=0;i<now.size();++i) skin[i]=toTorso.mul(now[i]);
        pos.resize(point.size());
        for (std::size_t i=0;i<point.size();++i) pos[i]=posed(surface->points[point[i]],skin);
        mesh.pose(pos);
        return pos;
    }
    bool trim(const std::vector<V3>& cape,const std::vector<U32>& capeTris,Hide hide,
              const std::vector<unsigned char>* protect=nullptr) {
        maps.build(cape,capeTris);
        cutNow=cutter.solve(mesh,maps,pos,hide,protect);
        if (cutNow) emit();
        return cutNow;
    }
    bool frame(const std::vector<V3>& cape,const std::vector<U32>& capeTris,const std::vector<M34>& now,const M34& toTorso,Hide hide) {
        pose(now,toTorso);
        return trim(cape,capeTris,hide);
    }

private:
    std::vector<U32> point;
    std::vector<U16> pieceOf;
    std::vector<U16> id,bufferOf;
    std::vector<V3> pos;
    std::vector<M34> skin;
    std::vector<U16> tailId;

    static V3 posed(const ArmourSurface::Point& q,const std::vector<M34>& bones) {
        V3 at{};
        float sum=0;
        for (int k=0;k<4;++k) if (q.weights.w[k]>0 && q.weights.bone[k]<bones.size()) {
            at+=bones[q.weights.bone[k]].point(q.skin)*q.weights.w[k];
            sum+=q.weights.w[k];
        }
        return sum>.95f && finite(at) ? at*(1/sum) : V3{0,0,1e6f};
    }

    bool place(const std::vector<U32>& vertex) {
        const std::size_t n=mesh.size();
        id.assign(n,0); bufferOf.assign(n,0xFFFF);
        for (std::size_t t=0;t<mesh.tris.size();++t) bufferOf[mesh.tris[t]]=U16(pieces[pieceOf[mesh.from[t/3]]].buffer);

        for (std::size_t i=mesh.mid.size();i-->0;) if (const U16 b=bufferOf[mesh.source+i];b!=0xFFFF)
            for (U32 e:{mesh.mid[i].a,mesh.mid[i].b}) if (bufferOf[e]==0xFFFF) bufferOf[e]=b;
        std::vector<std::size_t> next(buffers.size());
        for (std::size_t b=0;b<buffers.size();++b) next[b]=buffers[b].source;
        for (std::size_t i=0;i<n;++i) if (bufferOf[i]!=0xFFFF) {
            if (i<mesh.source) id[i]=U16(vertex[i]);
            else { auto& k=next[bufferOf[i]]; if (k>65000) return false; id[i]=U16(k++); }
        }
        for (std::size_t b=0;b<buffers.size();++b) {
            auto& u=buffers[b];
            const std::size_t left=65535-next[b];
            u.tailAt=U32(next[b]);
            u.tailMax=U32(std::min<std::size_t>(left,4096));
            if (u.tailMax<256 || u.bytes.size()<std::size_t(u.source)*u.layout.stride) return false;
        }
        for (auto& u:buffers) u.bytes.resize(std::size_t(u.tailAt+u.tailMax)*u.layout.stride);
        for (std::size_t i=0;i<mesh.mid.size();++i) if (const U16 b=bufferOf[mesh.source+i];b!=0xFFFF) {
            auto& u=buffers[b];
            const std::size_t s=u.layout.stride;
            blend(u.bytes.data()+id[mesh.source+i]*s,u.bytes.data()+id[mesh.mid[i].a]*s,u.bytes.data()+id[mesh.mid[i].b]*s,.5f,u.layout);
        }
        return true;
    }
    void emit() {
        for (auto& u:buffers) u.used=0;
        fill.assign(pieces.size(),0);
        for (std::size_t p=0;p<pieces.size();++p) {
            std::copy(pieces[p].fixed.begin(),pieces[p].fixed.end(),pieces[p].draw.begin());
            fill[p]=pieces[p].fixed.size();
        }
        tailId.resize(cutter.tail.size());
        for (std::size_t i=0;i<cutter.tail.size();++i) {
            const auto& x=cutter.tail[i];
            auto& u=buffers[bufferOf[x.a]];
            if (u.used>=u.tailMax) { tailId[i]=id[x.a]; continue; }
            const std::size_t s=u.layout.stride;
            tailId[i]=U16(u.tailAt+u.used++);
            blend(u.bytes.data()+tailId[i]*s,u.bytes.data()+id[x.a]*s,u.bytes.data()+id[x.b]*s,x.t,u.layout);
        }
        const U32 n=U32(mesh.size());
        for (std::size_t t=0;t<cutter.from.size();++t) {
            const U16 p=pieceOf[cutter.from[t]];
            auto& d=pieces[p].draw;
            if (fill[p]+3>d.size()) continue;
            for (int k=0;k<3;++k) { const U32 v=cutter.tris[3*t+k]; d[fill[p]++]=v<n ? id[v] : tailId[v-n]; }
        }
        for (std::size_t p=0;p<pieces.size();++p) std::fill(pieces[p].draw.begin()+std::ptrdiff_t(fill[p]),pieces[p].draw.end(),U16(0));
    }
    std::vector<std::size_t> fill;
};
}
