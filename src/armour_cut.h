// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#pragma once
#include "math_types.h"
#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace dc::cut {
using U32 = std::uint32_t;

struct Mesh {
    struct Mid { U32 a,b; };
    U32 source=0;
    std::vector<Mid> mid;
    std::vector<U32> tris,from,weld,first;
    std::vector<U32> start,around;
    U32 welds=0;
    std::size_t size() const { return source+mid.size(); }
    static std::uint64_t place(const V3& v) {
        const auto q=[](float x) { return std::uint64_t(std::int64_t(std::lround(x*50.f))+(1<<20))&0x1fffff; };
        return q(v.x)|q(v.y)<<21|q(v.z)<<42;
    }

    bool build(const std::vector<V3>& bind,const std::vector<U32>& idx,float step,std::size_t limit,const std::vector<U32>* group=nullptr) {
        source=U32(bind.size());
        mid.clear(); weld.clear(); welds=0;
        tris=idx;
        if (bind.empty() || idx.size()<3) return false;
        for (auto i:idx) if (i>=source) return false;
        std::unordered_map<std::uint64_t,U32> at;
        for (U32 i=0;i<source;++i) {
            if (group && i && (*group)[i]!=(*group)[i-1]) at.clear();
            const auto [it,fresh]=at.try_emplace(place(bind[i]),welds);
            welds+=fresh;
            weld.push_back(it->second);
        }
        std::vector<V3> pos=bind;
        std::unordered_map<std::uint64_t,U32> weldMid,made;
        std::vector<U32> next,nextFrom;
        from.resize(tris.size()/3);
        for (U32 t=0;t<from.size();++t) from[t]=t;
        const float far2=step*step;
        for (int round=0;round<7;++round) {
            made.clear(); next.clear(); nextFrom.clear();
            bool any=false;
            const auto split=[&](U32 a,U32 b) -> U32 {
                if (len2(pos[a]-pos[b])<=far2) return ~0u;
                const auto key=[](U32 x,U32 y) { return std::uint64_t(std::min(x,y))<<32|std::max(x,y); };
                const auto [it,fresh]=made.try_emplace(key(a,b),U32(pos.size()));
                if (fresh) {
                    mid.push_back({a,b});
                    pos.push_back((pos[a]+pos[b])*.5f);
                    const auto [w,first]=weldMid.try_emplace(key(weld[a],weld[b]),welds);
                    welds+=first;
                    weld.push_back(w->second);
                }
                return it->second;
            };
            for (std::size_t t=0;t+2<tris.size();t+=3) {
                U32 v[3]{tris[t],tris[t+1],tris[t+2]},m[3];
                int n=0;
                for (int k=0;k<3;++k) n+=(m[k]=split(v[k],v[(k+1)%3]))!=~0u;
                const auto put=[&](U32 a,U32 b,U32 c) { next.push_back(a); next.push_back(b); next.push_back(c); nextFrom.push_back(from[t/3]); };
                if (!n) { put(v[0],v[1],v[2]); continue; }
                any=true;
                if (n==3) { put(v[0],m[0],m[2]); put(m[0],v[1],m[1]); put(m[2],m[1],v[2]); put(m[0],m[1],m[2]); continue; }
                int k=0;
                if (n==1) { while (m[k]==~0u) ++k; }
                else { while (m[k]!=~0u) ++k; k=(k+1)%3; }
                const U32 a=v[k],b=v[(k+1)%3],c=v[(k+2)%3],ab=m[k],bc=m[(k+1)%3];
                put(ab,b,n==1 ? c : bc);
                if (n==1) put(a,ab,c); else { put(a,ab,bc); put(a,bc,c); }
            }
            tris.swap(next);
            from.swap(nextFrom);
            if (pos.size()>limit) return false;
            if (!any) break;
        }
        first.assign(welds,~0u);
        for (U32 i=0;i<weld.size();++i) if (first[weld[i]]==~0u) first[weld[i]]=i;
        std::vector<std::uint64_t> e;
        e.reserve(tris.size()*2);
        for (std::size_t t=0;t<tris.size();t+=3) for (int k=0;k<3;++k) {
            const std::uint64_t a=weld[tris[t+k]],b=weld[tris[t+(k+1)%3]];
            if (a!=b) { e.push_back(a<<32|b); e.push_back(b<<32|a); }
        }
        std::sort(e.begin(),e.end());
        e.erase(std::unique(e.begin(),e.end()),e.end());
        start.assign(welds+1,0); around.clear();
        for (auto x:e) { ++start[(x>>32)+1]; around.push_back(U32(x)); }
        for (U32 w=0;w<welds;++w) start[w+1]+=start[w];
        return true;
    }

    void pose(std::vector<V3>& pos) const {
        pos.resize(size());
        for (std::size_t i=0;i<mid.size();++i) pos[source+i]=(pos[mid[i].a]+pos[mid[i].b])*.5f;
    }
};

struct Maps {
    static constexpr float kGap=.25f;
    static constexpr float kReach=30.f;
    static constexpr float kNear=1.5f;
    static constexpr float kNone=1e9f;
    struct Map {
        V3 d,r,u;
        float cell=.4f,x0=0,y0=0,reach=0,facing=0;
        int w=0,h=0;
        bool front=false;
        std::vector<float> z;
    } map[5];
    V3 lo,hi;
    bool empty=true;

    Maps() {
        const V3 dir[]={{0,-.985f,.174f},{0,.985f,.174f},{0,-.2f,.98f},{-.98f,0,.2f},{.98f,0,.2f}};
        for (int k=0;k<5;++k) {
            auto& m=map[k];
            m.d=unitOr(dir[k],{0,0,1});
            m.r=unitOr(cross(m.d,k==2 ? V3{0,1,0} : V3{0,0,1}),{1,0,0});
            m.u=cross(m.r,m.d);
            m.reach=k<2 ? kReach : kNear;
            m.front=k==1;
            m.facing=k<2 ? .15f : .5f;
            m.cell=k<2 ? .45f : .7f;
        }
    }
    static bool known(const V3& p) { return finite(p) && p.z<1e5f; }
    static V3 axis(const V3& p) { return {std::clamp(p.x,-14.f,14.f)*.6f,2.f,std::min(p.z,8.f)}; }

    void build(const std::vector<V3>& v,const std::vector<U32>& tri) {
        lo={kNone,kNone,kNone}; hi={-kNone,-kNone,-kNone};
        for (const auto& p:v) if (known(p)) { lo=vmin(lo,p); hi=vmax(hi,p); }
        empty=!(hi.x>lo.x) || hi.x-lo.x>600.f || hi.y-lo.y>600.f || hi.z-lo.z>600.f;
        if (empty) return;
        for (auto& m:map) {
            float a0=kNone,a1=-kNone,b0=kNone,b1=-kNone;
            for (int c=0;c<8;++c) {
                const V3 q{(c&1)?hi.x:lo.x,(c&2)?hi.y:lo.y,(c&4)?hi.z:lo.z};
                const float a=dot(q,m.r),b=dot(q,m.u);
                a0=std::min(a0,a); a1=std::max(a1,a); b0=std::min(b0,b); b1=std::max(b1,b);
            }
            m.x0=a0-m.cell; m.y0=b0-m.cell;
            m.w=int((a1-a0)/m.cell)+4; m.h=int((b1-b0)/m.cell)+4;
            m.z.assign(std::size_t(m.w)*m.h,kNone);
        }

        const std::size_t nt=tri.size()/3;
        face.resize(nt); side.resize(nt);
        for (std::size_t t=0;t<nt;++t) {
            const V3 &a=v[tri[3*t]],&b=v[tri[3*t+1]],&c=v[tri[3*t+2]];
            face[t]={};
            if (!known(a) || !known(b) || !known(c)) continue;
            const V3 n=cross(b-a,c-a),g=(a+b+c)*(1.f/3);
            const float l=len(n);
            if (l>1e-7f) face[t]=n*((dot(n,g-axis(g))<0 ? -1.f : 1.f)/l);
            side[t]=g.y-axis(g).y;
        }
        flat.resize(v.size());
        for (auto& m:map) {
            const float s=1/m.cell;
            const float ox=m.x0*s+.5f,oy=m.y0*s+.5f;
            const V3 X=m.r*s,Y=m.u*s;
            for (std::size_t i=0;i<v.size();++i) flat[i]={dot(v[i],X)-ox,dot(v[i],Y)-oy,dot(v[i],m.d)};
            for (std::size_t t=0;t<nt;++t) if (dot(face[t],m.d)>m.facing && !(m.front && side[t]<0)) draw(m,&flat[tri[3*t]],&flat[tri[3*t+1]],&flat[tri[3*t+2]]);
        }
    }

    float outside(const V3& p) const {
        for (const auto& m:map) {
            const int x=int((dot(p,m.r)-m.x0)/m.cell),y=int((dot(p,m.u)-m.y0)/m.cell);
            if (x<0 || y<0 || x>=m.w || y>=m.h) continue;
            const float over=dot(p,m.d)-m.z[std::size_t(y)*m.w+x];
            if (over>-kGap && over<m.reach) return over+kGap+1e-4f;
        }
        return 0;
    }
    bool close(const V3& p) const {
        return p.x>lo.x-1 && p.x<hi.x+1 && p.y>lo.y-kReach && p.y<hi.y+kReach && p.z>lo.z-6 && p.z<hi.z+6;
    }

private:
    std::vector<V3> face,flat;
    std::vector<float> side;
    static int up(float x) { const int i=int(x); return i+(float(i)<x); }

    static void draw(Map& m,const V3* a,const V3* b,const V3* c) {
        if (b->y<a->y) std::swap(a,b);
        if (c->y<a->y) std::swap(a,c);
        if (c->y<b->y) std::swap(b,c);
        const int y0=up(a->y),y1=std::min(m.h-1,int(c->y));
        const float bx=b->x-a->x,by=b->y-a->y,cx=c->x-a->x,cy=c->y-a->y,area=bx*cy-by*cx;
        if (y0>y1 || std::abs(area)<1e-5f) return;
        const float inv=1/area,bz=b->z-a->z,cz=c->z-a->z,zx=(bz*cy-cz*by)*inv,zy=(cz*bx-bz*cx)*inv;
        const float ac=cx/std::max(cy,1e-6f),ab=bx/std::max(by,1e-6f),bc=(c->x-b->x)/std::max(c->y-b->y,1e-6f);
        for (int y=y0;y<=y1;++y) {
            const float dy=float(y)-a->y;
            float l=a->x+ac*dy,r=float(y)<b->y ? a->x+ab*dy : b->x+bc*(float(y)-b->y);
            if (l>r) std::swap(l,r);
            const int x0=up(std::max(0.f,l-1e-3f)),x1=std::min(m.w-1,int(r+1e-3f));
            float z=a->z+zx*(float(x0)-a->x)+zy*dy;
            float* row=m.z.data()+std::size_t(y)*m.w;
            for (int x=x0;x<=x1;++x,z+=zx) if (z<row[x]) row[x]=z;
        }
    }
};

enum class Hide { Spikes, All };

struct Cutter {
    struct Tail { U32 a,b; float t; };
    static constexpr float kSpike=7.f;
    static constexpr float kLow=-12.f;
    static constexpr float kThrough=6.f;
    static constexpr unsigned kSmall=12,kLoose=150;
    std::vector<U32> tris,from;
    std::vector<Tail> tail;
    std::size_t loose=0,kept=0;

    bool solve(const Mesh& mesh,const Maps& maps,const std::vector<V3>& pos,Hide hide,
               const std::vector<unsigned char>* protect=nullptr) {
        tris.clear(); from.clear(); tail.clear();
        loose=kept=0;
        const U32 n=mesh.welds;
        if (last.size()!=n) last.assign(n,0);
        if (maps.empty || pos.size()<mesh.size()) { std::fill(last.begin(),last.end(),std::uint8_t(0)); return false; }
        out.resize(n);
        safe.clear();
        if (protect && protect->size()==mesh.size()) {
            safe.assign(n,0);
            for (U32 i=0;i<mesh.size();++i) if ((*protect)[i]) safe[mesh.weld[i]]=1;
        }
        cuts.clear();
        for (U32 w=0;w<n;++w) {
            const V3& p=pos[mesh.first[w]];
            if ((out[w]=(safe.empty() || !safe[w]) && maps.close(p) ? maps.outside(p) : 0.f)>0) cuts.push_back(w);
        }
        now.assign(n,0);
        through(mesh,pos);
        if (hide==Hide::Spikes) spikes(mesh,pos);
        bool any=false;
        for (U32 w:cuts) any|=out[w]>0;
        if (any) air(mesh,pos);
        for (U32 w=0;w<safe.size();++w) if (safe[w]) out[w]=0;
        last.swap(now);
        if (!any) return false;
        if (slot.empty()) slot.resize(1u<<14);
        for (auto& x:slot) x.key=~0ull;
        const U32 base=U32(mesh.size());
        const auto cross=[&](U32 in,U32 to) {
            const auto key=std::uint64_t(std::min(in,to))<<32|std::max(in,to);
            if (tail.size()*2>slot.size()) grow();
            auto& x=slot[seek(key)];
            if (x.key!=key) {
                float lo=0,hi=1;
                if (!safe.empty() && safe[mesh.weld[in]]) lo=1.f;
                for (int k=0;k<6 && lo<1.f;++k) {
                    const float m=(lo+hi)*.5f;
                    (maps.outside(pos[in]+(pos[to]-pos[in])*m)>0 ? hi : lo)=m;
                }
                x={key,base+U32(tail.size())};
                tail.push_back({in,to,lo});
            }
            return x.id;
        };
        U32 owner=0;
        const auto put=[&](U32 a,U32 b,U32 c) { tris.push_back(a); tris.push_back(b); tris.push_back(c); from.push_back(owner); };
        for (std::size_t t=0;t<mesh.tris.size();t+=3) {
            owner=mesh.from[t/3];
            U32 v[3]{mesh.tris[t],mesh.tris[t+1],mesh.tris[t+2]};
            const bool s[3]{out[mesh.weld[v[0]]]>0,out[mesh.weld[v[1]]]>0,out[mesh.weld[v[2]]]>0};
            const int sum=s[0]+s[1]+s[2];
            if (!sum) { put(v[0],v[1],v[2]); continue; }
            if (sum==3) continue;
            int k=0;
            while (s[k]!=(sum==1)) ++k;
            const U32 a=v[k],b=v[(k+1)%3],c=v[(k+2)%3];
            if (sum==1) { const U32 e=cross(b,a),d=cross(c,a); put(e,b,c); put(e,c,d); }
            else { const U32 e=cross(a,b),d=cross(a,c); put(a,e,d); }
        }
        return true;
    }

private:
    struct Slot { std::uint64_t key=~0ull; U32 id=0; };
    std::vector<Slot> slot;
    std::vector<float> out;
    std::vector<unsigned char> safe;
    std::vector<unsigned char> last,now,seen;
    std::vector<U32> cuts,queue;

    std::size_t seek(std::uint64_t key) const {
        std::size_t i=(key*0x9E3779B97F4A7C15ull)>>40&(slot.size()-1);
        while (slot[i].key!=key && slot[i].key!=~0ull) i=(i+1)&(slot.size()-1);
        return i;
    }
    void grow() {
        std::vector<Slot> old(slot.size()*2);
        old.swap(slot);
        for (const auto& x:old) if (x.key!=~0ull) slot[seek(x.key)]=x;
    }

    template<class F> bool flood(const Mesh& mesh,U32 w,std::size_t most,F&& go) {
        queue.assign(1,w); seen[w]=1;
        for (std::size_t i=0;i<queue.size();++i) {
            if (queue.size()>most) return false;
            for (U32 k=mesh.start[queue[i]];k<mesh.start[queue[i]+1];++k)
                if (const U32 x=mesh.around[k];!seen[x] && go(x)) { seen[x]=1; queue.push_back(x); }
        }
        return true;
    }
    void through(const Mesh& mesh,const std::vector<V3>& pos) {
        const auto low=[&](U32 w) { return pos[mesh.first[w]].z<kLow; };
        seen.assign(mesh.welds,0);
        for (U32 w:cuts) if (!seen[w] && low(w) && out[w]>(last[w]==2 ? kThrough-1.5f : kThrough)) {
            flood(mesh,w,~std::size_t{0},[&](U32 x) { return out[x]>0 && low(x); });
            for (U32 x:queue) { out[x]=0; now[x]=2; ++kept; }
        }
    }

    float width(const Mesh& mesh,const std::vector<V3>& pos) const {
        V3 g{};
        for (U32 w:queue) g+=pos[mesh.first[w]];
        const double n=double(queue.size());
        g=g*float(1/n);
        double a=0,b=0,c=0,d=0,e=0,f=0;
        for (U32 w:queue) { const V3 q=pos[mesh.first[w]]-g; a+=q.x*q.x; b+=q.y*q.y; c+=q.z*q.z; d+=q.x*q.y; e+=q.x*q.z; f+=q.y*q.z; }
        a/=n; b/=n; c/=n; d/=n; e/=n; f/=n;
        const double q=(a+b+c)/3,r=std::sqrt(std::max(1e-18,((a-q)*(a-q)+(b-q)*(b-q)+(c-q)*(c-q)+2*(d*d+e*e+f*f))/6));
        const double A=(a-q)/r,B=(b-q)/r,C=(c-q)/r,D=d/r,E=e/r,G=f/r;
        const double det=A*(B*C-G*G)-D*(D*C-G*E)+E*(D*G-B*E),w=std::acos(std::clamp(det/2,-1.,1.))/3;
        const double e2=3*q-(q+2*r*std::cos(w))-(q+2*r*std::cos(w+2.0943951023932));
        return float(std::sqrt(std::max(0.,e2)*12));
    }

    void spikes(const Mesh& mesh,const std::vector<V3>& pos) {
        seen.assign(mesh.welds,0);
        for (U32 w:cuts) if (!seen[w] && out[w]>0) {
            flood(mesh,w,~std::size_t{0},[&](U32 x) { return out[x]>0; });
            std::size_t was=0;
            for (U32 x:queue) was+=last[x]==1;
            const bool take=width(mesh,pos)<kSpike*(was*2>queue.size() ? 1.25f : .9f);
            for (U32 x:queue) if (take) now[x]=1; else out[x]=0;
        }
    }

    void air(const Mesh& mesh,const std::vector<V3>& pos) {
        constexpr int N=128;
        const auto cell=[&](U32 w) -> int {
            const V3& p=pos[mesh.first[w]];
            const float x=p.x*.66f+N/2,y=p.y*.66f+N/2,z=p.z*.66f+N*.75f;
            return x>=0 && y>=0 && z>=0 && x<N && y<N && z<N ? (int(z)*N+int(y))*N+int(x) : -1;
        };
        seen.assign(mesh.welds,0);
        bool filled=false;
        const std::size_t n=cuts.size();
        for (std::size_t i=0;i<n;++i) if (const U32 w=cuts[i];out[w]>0)
            for (U32 k=mesh.start[w];k<mesh.start[w+1];++k) {
                const U32 x=mesh.around[k];
                if (seen[x] || out[x]>0) continue;

                if (!flood(mesh,x,kLoose,[&](U32 y) { return out[y]<=0; }) || touchesLarge(mesh)) { for (U32 y:queue) seen[y]=2; continue; }
                bool drop=queue.size()<=kSmall;
                if (!drop) {
                    if (!filled) {
                        filled=true;
                        count.assign(std::size_t(N)*N*N,0);
                        for (U32 y=0;y<mesh.welds;++y) if (out[y]<=0) if (const int c=cell(y);c>=0) ++count[c];
                    }
                    for (U32 y:queue) if (const int c=cell(y);c>=0) --count[c];
                    unsigned by=0;
                    for (U32 y:queue) if (const int c=cell(y);c>=0) by+=count[c]>0;
                    for (U32 y:queue) if (const int c=cell(y);c>=0) ++count[c];
                    drop=by<6;
                }
                if (drop) for (U32 y:queue) { out[y]=1; ++loose; }
            }
    }
    bool touchesLarge(const Mesh& mesh) const {
        for (U32 w:queue) for (U32 k=mesh.start[w];k<mesh.start[w+1];++k) if (seen[mesh.around[k]]==2) return true;
        return false;
    }
    std::vector<unsigned short> count;
};
}
