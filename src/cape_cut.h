// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "armour_cut.h"
#include "fitting.h"

namespace dc::cut {
struct ShoulderSurface {
    static constexpr int X=40,Y=32,Z=28;
    static constexpr U32 none=~0u;
    struct Face { V3 p,u,v; float area; U32 at; mutable U32 mark=0; };
    struct Hit { float depth=0; U32 at=none; };
    struct Link { U32 face,next; };
    std::vector<Face> faces;
    std::vector<Link> links;
    std::vector<U32> heads;
    mutable unsigned budget=0,serial=0;
    V3 origin,scale;
    bool mapped=false;

    V3 grid(V3 p) const {
        const V3 d=p-origin;
        return {d.x*scale.x-40,d.y*scale.y-32,d.z*scale.z-12};
    }

    static int cell(float x,int n) { return int(std::clamp(x*.5f,0.f,float(n-1))); }
    template<class F> static void cells(V3 a,V3 b,F fn) {
        const V3 l=vmin(a,b),h=vmax(a,b);
        const int x0=cell(l.x+40,X),x1=cell(h.x+40,X),y0=cell(l.y+32,Y),y1=cell(h.y+32,Y),
                  z0=cell(l.z+12,Z),z1=cell(h.z+12,Z);
        for (int z=z0;z<=z1;++z) for (int y=y0;y<=y1;++y) for (int x=x0;x<=x1;++x) fn((z*Y+y)*X+x);
    }

    template<class F> static void trace(V3 a,V3 b,F fn) {
        a=(a+V3{40,32,12})*.5f;
        b=(b+V3{40,32,12})*.5f;
        struct Axis {
            int step,end;
            float next,delta;
            Axis(float p,float q,int n,int stride) {
                const int i=int(std::clamp(p,0.f,float(n-1)));
                end=int(std::clamp(q,0.f,float(n-1)))-i;
                step=end<0 ? -stride : stride;
                if (end<0) end=-end;
                delta=end ? 1.f/std::abs(q-p) : 0.f;
                next=end ? std::abs((q>p ? i+1 : i)-p)*delta : 2.f;
            }
            void advance(int& slot) {
                slot+=step;
                next=--end ? next+delta : 2.f;
            }
        };
        Axis x(a.x,b.x,X,1),y(a.y,b.y,Y,X),z(a.z,b.z,Z,X*Y);
        int slot=(int(std::clamp(a.z,0.f,float(Z-1)))*Y+int(std::clamp(a.y,0.f,float(Y-1))))*X+
                  int(std::clamp(a.x,0.f,float(X-1)));
        fn(slot);
        while (x.end || y.end || z.end) {
            Axis& xy=x.next<y.next ? x : y;
            (xy.next<z.next ? xy : z).advance(slot);
            fn(slot);
        }
    }
    bool build(const std::vector<V3>& pos,const std::vector<U32>& ids,const std::vector<V3>* cloth=nullptr,bool collar=false) {
        heads.assign(X*Y*Z,none); links.clear(); faces.clear();
        serial=0; budget=1500000;
        mapped=cloth!=nullptr;
        V3 top;
        if (cloth) {
            if (cloth->empty()) return false;
            origin=top=cloth->front();
            for (const auto& p:*cloth) { origin=vmin(origin,p); top=vmax(top,p); }
            if (collar) {
                const V3 reach{7.5f,7.5f,7.5f};
                origin=origin-reach;
                top=top+reach;
            }
            const V3 span=top-origin;
            scale={2.f*(X-1)/std::max(40.f,span.x),2.f*(Y-1)/std::max(32.f,span.y),
                   2.f*(Z-1)/std::max(28.f,span.z)};
        }
        for (U32 i=0;i+2<ids.size();i+=3) {
            if (ids[i]>=pos.size() || ids[i+1]>=pos.size() || ids[i+2]>=pos.size()) return false;
            const V3 a=pos[ids[i]],b=pos[ids[i+1]],c=pos[ids[i+2]];
            if (!cloth && max3(a.z,b.z,c.z)<-10.f) continue;
            V3 l=vmin(a,vmin(b,c)),h=vmax(a,vmax(b,c));
            if (cloth) {
                if (h.z<origin.z || l.z>top.z || h.y<origin.y || l.y>top.y || h.x<origin.x || l.x>top.x ||
                    !Maps::known(a) || !Maps::known(b) || !Maps::known(c) || !(len2(h-l)<1e6f)) continue;
                l=grid(l); h=grid(h);
            } else if (l.z>41 || h.x<-37 || l.x>37 || h.y<-29 || l.y>29 || (l.x>-4 && h.x<4) ||
                       !(len2(h-l)<1600.f) || !finite(a) || !finite(b) || !finite(c)) continue;
            const float area=len(cross(b-a,c-a));
            if (area<1e-6f) continue;
            const U32 f=U32(faces.size());
            faces.push_back({a,b-a,c-a,area,i});
            cells(l,h,[&](int p){ links.push_back({f,heads[p]}); heads[p]=U32(links.size()-1); });
            if (links.size()>600000) return false;
        }
        return !faces.empty();
    }

    Hit crossing(V3 a,V3 b) const {
        Hit best{1.f,none};
        const V3 d=b-a;
        const float eps=1e-6f*len(d);
        if (!(eps>0.f)) return best;
        const U32 tag=++serial;
        trace(grid(a),grid(b),[&](int c){
            for (U32 j=heads[c];j!=none;j=links[j].next) {
                if (!budget) return;
                --budget;
                const auto& f=faces[links[j].face];
                if (f.mark==tag) continue;
                f.mark=tag;
                const V3 h=cross(d,f.v);
                const float det=dot(f.u,h);
                if (std::abs(det)<=eps*f.area) continue;
                const V3 w=a-f.p;
                const float inv=1.f/det,u=dot(w,h)*inv;
                if (u<-.00001f || u>1.00001f) continue;
                const V3 q=cross(w,f.u);
                const float v=dot(d,q)*inv;
                if (v<-.00001f || v+u>1.00001f) continue;
                const float t=dot(f.v,q)*inv;
                if (t>=0.f && t<=best.depth) best={t,f.at};
            }
        });
        return best;
    }
    static bool nearPad(const V3& p) {
        return std::abs(p.x)>6.f && std::abs(p.x)<33 && p.z>-5 && p.z<34 && std::abs(p.y)<25;
    }
    Hit probe(V3 p,bool collar=false) const {
        Hit best;
        if (!collar && !nearPad(p)) return best;
        const V3 dir=collar ? unitOr(p-Maps::axis(p),{0,-1,0}) :
                              unitOr({p.x-std::clamp(p.x,-12.f,12.f),p.y-2.5f,std::max(0.f,p.z-14.f)},{0,-1,0});
        const U32 tag=++serial;
        float high=-4.5f;
        const V3 start=p-dir*4.5f,end=p+dir*7.f;
        trace(mapped ? grid(start) : start,mapped ? grid(end) : end,[&](int c){
            for (U32 j=heads[c];j!=none;j=links[j].next) {
                if (!budget) return;
                --budget;
                const auto& f=faces[links[j].face];
                if (f.mark==tag) continue;
                f.mark=tag;
                const V3 h=cross(dir,f.v);
                const float det=dot(f.u,h);
                if (std::abs(det)<.18f*f.area) continue;
                const V3 w=p-f.p;
                const float inv=1.f/det,u=dot(w,h)*inv;
                if (u<-.0001f || u>1.0001f) continue;
                const V3 q=cross(w,f.u);
                const float v=dot(dir,q)*inv;
                if (v<-.0001f || v+u>1.0001f) continue;
                const float t=dot(f.v,q)*inv;
                if (t>high && t<=7.f) { high=t; best={-t,f.at}; }
            }
        });
        return best;
    }
};

struct CapeCut {
    std::vector<U32> tris,from;
    std::vector<Cutter::Tail> tail;
    std::vector<V3> pos;
    std::vector<unsigned char> changed,protect;

    bool build(const std::vector<V3>& rest,const std::vector<U32>& ids,
               std::vector<float> heights={},float start=Fitting::kCollarStart) {
        ready=false;
        if (rest.empty() || rest.size()>65535 || ids.empty() || ids.size()%3 || ids.size()>65535*3) return false;
        for (const auto& p:rest) if (!finite(p) || len2(p)>1e7f) return false;
        if (!heights.empty() && (heights.size()!=rest.size() || !std::isfinite(start) ||
            std::any_of(heights.begin(),heights.end(),[](float z){ return !std::isfinite(z); }))) return false;
        const auto limit=std::max<std::size_t>(rest.size()+1024,20000);
        if (!mesh.build(rest,ids,2.1f,limit) && !mesh.build(rest,ids,3.5f,limit) &&
            !mesh.build(rest,ids,1e6f,limit)) return false;
        original=ids;
        bind=rest;
        collarStart=start;
        collarZ=std::move(heights);
        if (!collarZ.empty()) {
            collarZ.reserve(mesh.size());
            for (auto m:mesh.mid) collarZ.push_back((collarZ[m.a]+collarZ[m.b])*.5f);
            std::vector<U32> incident(mesh.welds,0);
            for (U32 v:mesh.tris) ++incident[mesh.weld[v]];
            collarEdge.resize(mesh.welds);
            for (U32 i=0;i<mesh.welds;++i) collarEdge[i]=incident[i]<mesh.start[i+1]-mesh.start[i];
        }
        strips.clear();
        last.assign(mesh.welds,0);
        ready=true;
        return true;
    }

    bool solve(const std::vector<V3>& cape,const std::vector<V3>& armour,const std::vector<U32>& ids,
               bool tucked=false,unsigned padSides=3u,bool fromHem=false) {
        tris.clear(); from.clear(); tail.clear(); pos.clear();
        changed.assign(original.size()/3,0);
        protect.assign(armour.size(),0);
        if (tucked) for (U32 i=0;i<armour.size();++i) {
            const V3 p=armour[i];
            protect[i]=(padSides & (p.x>0.f ? 2u : 1u)) && ShoulderSurface::nearPad(p) && p.z>-.5f && std::abs(p.x)>7.f;
        }
        if (!ready || cape.size()!=mesh.source) { reset(); return false; }
        for (const auto& p:cape) if (!Maps::known(p) || len2(p)>1e7f) { reset(); return false; }
        const bool collar=!collarZ.empty();
        if (!surface.build(armour,ids,fromHem || collar ? &cape : nullptr,collar)) { reset(); return false; }
        pos=cape;
        mesh.pose(pos);
        now.assign(mesh.welds,0);
        bool any=false;
        if (fromHem) any=markHem();
        else if (tucked || !collar) any=markPatches(tucked,false);
        else hits.assign(mesh.welds,ShoulderSurface::Hit{});
        if (collar && surface.budget) any=markPatches(false,true) || any;
        if (!any || !surface.budget) { reset(); return false; }
        if (!emit(ids,fromHem,true)) { reset(); return false; }
        if (fromHem || collar) {
            if (!fitsDraw() && !emit(ids,fromHem,false)) { reset(); return false; }
        }
        if (fromHem) reset();
        else last.swap(now);
        return true;
    }
    void reset() { std::fill(last.begin(),last.end(),0); }
private:
    struct Strip { U32 low,high; };
    std::vector<Strip> strips;
    std::vector<V3> bind;
    std::vector<float> collarZ;
    std::vector<unsigned char> collarEdge;
    float collarStart=Fitting::kCollarStart;

    void prepareStrips() {
        const U32 n=mesh.welds;
        std::vector<V3> restPose;
        restPose.swap(bind);
        mesh.pose(restPose);
        const auto rest=[&](U32 i) { return restPose[mesh.first[i]]; };
        std::vector<U32> lower(n,ShoulderSurface::none);
        seen.assign(n,0);
        for (U32 i=0;i<n;++i) {
            U32 upper=ShoulderSurface::none;
            float up=.025f,down=.025f;
            for (U32 j=mesh.start[i];j<mesh.start[i+1];++j) {
                const U32 v=mesh.around[j];
                const V3 d=rest(v)-rest(i);
                const float score=d.z*d.z/std::max(1e-9f,len2(d)+d.x*d.x);
                if (d.z>0 && score>up) { up=score; upper=v; }
                if (d.z<0 && score>down) { down=score; lower[i]=v; }
            }
            if (upper!=ShoulderSurface::none) { strips.push_back({i,upper}); seen[upper]=1; }
        }
        for (U32 i=0;i<n;++i) if (!seen[i] && lower[i]!=ShoulderSurface::none) strips.push_back({lower[i],i});
        std::sort(strips.begin(),strips.end(),[&](Strip a,Strip b) { return rest(a.low).z<rest(b.low).z; });
    }
    bool markHem() {
        if (!bind.empty()) prepareStrips();
        hits.assign(mesh.welds,ShoulderSurface::Hit{});
        bool any=false;
        for (auto [low,high]:strips) {
            if (now[high]) continue;
            if (!now[low]) {
                auto& hit=hits[high];
                hit=surface.crossing(pos[mesh.first[low]],pos[mesh.first[high]]);
                if (!surface.budget) return false;
                if (hit.at==ShoulderSurface::none) continue;
            }
            now[high]=1;
            any=true;
        }
        return any;
    }
    bool markPatches(bool tucked,bool collar) {
        const U32 n=mesh.welds;
        auto& probes=collar ? collarHits : hits;
        probes.resize(n);
        seen.assign(n,0);
        const auto point=[&](U32 i) { return pos[mesh.first[i]]; };
        const auto covered=[&](U32 i){ return probes[i].at!=ShoulderSurface::none; };
        const auto exposed=[&](U32 i){ return covered(i) && probes[i].depth>-.075f; };
        bool any=false;
        for (U32 i=0;i<n;++i) {
            if (collar) {
                const float z=collarZ[mesh.first[i]];
                if (z<=collarStart || z>=Fitting::kCollarTop) { probes[i]={}; continue; }
            }
            probes[i]=surface.probe(point(i),collar);
            if (collar && !now[i] && covered(i) && !exposed(i)) { now[i]=2; any=true; }
        }
        for (U32 i=0;i<n;++i) if (!seen[i] && exposed(i)) {
            pending.assign(1,i);
            seen[i]=1;
            V3 lo=point(i),hi=lo;
            float peak=0,deep=0;
            U32 under=0,was=0;
            bool open=false;
            for (size_t j=0;j<pending.size();++j) {
                const U32 w=pending[j];
                was+=last[w]==(collar ? 2 : 1);
                if (collar && collarEdge[w]) open=true;
                lo=vmin(lo,point(w)); hi=vmax(hi,point(w));
                peak=std::max(peak,probes[w].depth);
                for (U32 k=mesh.start[w];k<mesh.start[w+1];++k) {
                    const U32 v=mesh.around[k];
                    if (!covered(v)) { open=true; continue; }
                    if (!exposed(v)) { ++under; deep=std::max(deep,-probes[v].depth); }
                    else if (!seen[v]) { seen[v]=1; pending.push_back(v); }
                }
            }
            const bool held=was*3>=pending.size();
            const float span=(tucked ? 10.f : 7.f)+(held ? 1.5f : 0.f);
            if (open || under<2 || deep<(held ? .08f : .16f) || peak<(held ? .001f : .045f) ||
                peak>(held ? 3.9f : 3.4f) || len2(hi-lo)>span*span) continue;
            for (U32 w:pending) if (!now[w]) now[w]=collar ? 2 : 1;
            any=true;
        }
        return any;
    }
    bool fitsDraw() {
        const auto spare=std::min({65535u-mesh.source,2048u,std::max(256u,mesh.source/2)});
        if (tail.size()<=spare) return true;
        seen.assign(pos.size(),0);
        for (U32 i:tris) seen[i]=1;
        U32 used=0;
        for (std::size_t i=tail.size();i-->0;) if (seen[mesh.source+i]) {
            if (++used>spare) return false;
            seen[tail[i].a]=seen[tail[i].b]=1;
        }
        return true;
    }
    bool emit(const std::vector<U32>& ids,bool fromHem,bool fine) {
        const auto& faces=fine ? mesh.tris : original;
        if (!fine) {
            tris.clear(); from.clear(); tail.clear(); pos.resize(mesh.source);
            std::fill(changed.begin(),changed.end(),0);
        }

        for (U32 j=0;j<faces.size();++j)
            if (now[mesh.weld[faces[j]]]) changed[fine ? mesh.from[j/3] : j/3]=1;
        if (fine) for (auto m:mesh.mid) tail.push_back({m.a,m.b,.5f});
        edges.clear();
        const auto shield=[&](ShoulderSurface::Hit hit) {
            if (hit.at!=ShoulderSurface::none) for (int j=0;j<3;++j) protect[ids[hit.at+j]]=1;
        };
        bool valid=true;
        const auto rim=[&](U32 keep,U32 drop) {
            const auto key=std::uint64_t(keep)<<32|drop;
            const auto [it,inserted]=edges.try_emplace(key,U32(pos.size()));
            if (inserted) {
                float lo=0,hi=1;
                const V3 a=pos[keep],d=pos[drop]-a;
                const bool collar=now[mesh.weld[drop]]==2;
                if (fromHem || collar) {
                    const auto hit=surface.crossing(a,pos[drop]);
                    shield(hit);
                    if (collar) {
                        const float z0=collarZ[mesh.first[mesh.weld[keep]]],z1=collarZ[mesh.first[mesh.weld[drop]]];
                        if (z0<=collarStart) lo=(collarStart-z0)/(z1-z0);
                        else if (z0>=Fitting::kCollarTop) lo=(Fitting::kCollarTop-z0)/(z1-z0);
                        if (hit.at!=ShoulderSurface::none) lo=std::max(lo,hit.depth);
                        else for (int k=0;k<6;++k) {
                            const float t=(lo+hi)*.5f;
                            const auto probe=surface.probe(a+d*t,true);
                            if (probe.at!=ShoulderSurface::none && probe.depth<=-.075f) hi=t;
                            else lo=t;
                        }
                    } else lo=hit.at==ShoulderSurface::none ? .5f : hit.depth;
                    if (lo<=1e-5f || lo>=.99999f) {
                        it->second=lo<.5f ? keep : drop;
                        return it->second;
                    }
                } else for (int j=0;j<8;++j) {
                    const float t=(lo+hi)*.5f;
                    const auto hit=surface.probe(a+d*t);
                    if (hit.at==ShoulderSurface::none) { valid=false; break; }
                    shield(hit);
                    (hit.depth>-.075f ? hi : lo)=t;
                }
                tail.push_back({keep,drop,lo});
                pos.push_back(a+d*lo);
            }
            return it->second;
        };
        const auto put=[&](U32 a,U32 b,U32 c,U32 f) {
            if ((fromHem || !collarZ.empty()) && changed[f] && (a==b || b==c || c==a)) return;
            tris.push_back(a); tris.push_back(b); tris.push_back(c); from.push_back(f);
        };
        for (U32 t=0;t<original.size();t+=3) if (!changed[t/3]) put(original[t],original[t+1],original[t+2],t/3);
        for (U32 t=0;t<faces.size();t+=3) {
            const U32 f=fine ? mesh.from[t/3] : t/3;
            if (!changed[f]) continue;
            const U32* v=faces.data()+t;
            const bool x[3]={now[mesh.weld[v[0]]]!=0,now[mesh.weld[v[1]]]!=0,now[mesh.weld[v[2]]]!=0};
            const int sum=x[0]+x[1]+x[2];
            if (!sum) { put(v[0],v[1],v[2],f); continue; }
            bool collar=false;
            for (int j=0;j<3;++j) {
                const auto w=mesh.weld[v[j]];
                if (now[w]==2) { shield(collarHits[w]); collar=true; }
                else shield(hits[w]);
            }
            if (sum==3) {
                if (fromHem || collar) continue;
                const auto mid=surface.probe((pos[v[0]]+pos[v[1]]+pos[v[2]])/3.f);
                if (mid.at==ShoulderSurface::none) valid=false;
                shield(mid);
                continue;
            }
            int j=0;
            while (x[j]!=(sum==1)) ++j;
            const U32 a=v[j],b=v[(j+1)%3],c=v[(j+2)%3];
            if (sum==1) { const U32 e=rim(b,a),d=rim(c,a); put(e,b,c,f); put(e,c,d,f); }
            else { const U32 e=rim(a,b),d=rim(a,c); put(a,e,d,f); }
        }
        return valid && surface.budget;
    }
    bool ready=false;
    Mesh mesh;
    ShoulderSurface surface;
    std::vector<U32> original,pending;
    std::vector<unsigned char> last,now,seen;
    std::vector<ShoulderSurface::Hit> hits,collarHits;
    std::unordered_map<std::uint64_t,U32> edges;
};
}
