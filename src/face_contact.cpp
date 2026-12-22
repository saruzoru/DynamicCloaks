// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "face_contact.h"
#include "manual_fit.h"
#include "cloak_face_contact.h"
#include <array>
#include <bit>
#include <cstring>
#include <emmintrin.h>
#include <unordered_map>

namespace dc {
void ArmourSurface::findShoulderFeatures(const std::vector<V3>& bind) {
    tips[0].clear(); tips[1].clear(); hood=false;

    neighbours.assign(indices.size()/3,{~0u,~0u,~0u});
    std::unordered_map<std::uint64_t,unsigned> side;
    side.reserve(indices.size()/2);
    for (unsigned i=0;i+2<indices.size();i+=3) {
        for (unsigned k=0;k<3;++k) {
            const auto a=indices[i+k],b=indices[i+(k+1)%3];
            if (a==b || a>=points.size() || b>=points.size()) continue;
            const auto id=(std::uint64_t(std::min(a,b))<<32)|std::max(a,b);
            auto [it,first]=side.try_emplace(id,i+k);
            if (first) continue;
            const auto prev=it->second;
            if (prev==~0u) {neighbours[i/3][k]=~1u; continue;}
            auto& other=neighbours[prev/3][prev%3];
            if (other!=~0u || indices[prev]==a) {
                if (other<neighbours.size())
                    for (auto& e:neighbours[other]) if (e==prev/3) e=~1u;
                neighbours[i/3][k]=other=~1u;
                it->second=~0u;
            } else {
                neighbours[i/3][k]=prev/3;
                other=i/3;
            }
        }
    }
    if (bind.size()!=points.size()) return;
    struct Fan { V3 axis{}; float longest=0; unsigned count=0, index=0; };
    std::unordered_map<std::uint64_t,Fan> fans;
    unsigned high[2]{};
    auto key=[](V3 q) {
        auto enc=[](float v){return std::uint64_t(std::lround(v*50.f)+4096);};
        return enc(q.x)|(enc(q.y)<<14)|(enc(q.z)<<28);
    };
    for (std::size_t i=0;i+2<indices.size();i+=3) {
        const auto* t=indices.data()+i;
        if (t[0]>=bind.size() || t[1]>=bind.size() || t[2]>=bind.size()) continue;
        for(int k=0;k<3;++k) {
            const auto a=t[k];
            const V3 q=bind[a];
            if (!finite(q) || q.z<17 || q.z>45 || std::abs(q.y)>20 || std::abs(q.x)>36) continue;
            if (q.y<-4 && q.z>29 && std::abs(q.x)<11 && std::abs(q.x)>1) ++high[q.x>0];
            if (std::abs(q.x)<12 || std::abs(q.x)>28 || q.z<20) continue;
            auto& fan=fans[key(q)];
            fan.index=a;
            for(int edge=1;edge<=2;++edge) {
                const auto d=q-bind[t[(k+edge)%3]];
                const float l=len(d);
                if (!(l>.01f && l<18.f)) continue;
                fan.axis+=d/l; fan.longest=std::max(l,fan.longest); ++fan.count;
            }
        }
    }
    hood=high[0]>=6 && high[1]>=6;
    for (const auto& item:fans) {
        const auto& fan=item.second;
        if (fan.count<6 || fan.longest<3.6f) continue;
        const V3 q=bind[fan.index],n=fan.axis/float(fan.count);
        if (len2(n)<.70f*.70f || (n.z<.32f && n.x*(q.x>0?1.f:-1.f)<.60f)) continue;
        tips[q.x>0].push_back(fan.index);
    }
}
namespace {
using face_contact::Triangle;
constexpr V3 back{0,-1,0};

constexpr float kBandReach = 13.f;
constexpr float kGearGap = .9f;
constexpr float kBandDrop = .25f;
constexpr float kCollarEase = .15f, kCollarOut = .05f;
constexpr float kTuckReach = 2.f;
float clamp01(float t) { return std::clamp(t,0.f,1.f); }
struct Bounds {
    V3 lo, hi;
    explicit Bounds(const Triangle& t) :
        lo(vmin(t.p[0], vmin(t.p[1], t.p[2]))), hi(vmax(t.p[0], vmax(t.p[1], t.p[2]))) {}
};

struct Prism {
    V3 origin;
    __m128 x,y,z,minima;
    Prism(const Triangle& t,V3 dir,float gap) : origin(t.p[0]) {
        V3 axis[4];
        float minDot[4];
        const V3 n=cross(t.p[1]-origin,t.p[2]-origin);
        const float sign=dot(n,dir)<0 ? -1.f : 1.f;
        axis[0]=n*sign;
        minDot[0]=-gap*dot(axis[0],dir)-1e-4f;
        for (int i=0;i<3;++i) {
            axis[i+1]=cross(dir,t.p[(i+1)%3]-t.p[i])*sign;
            minDot[i+1]=dot(axis[i+1],t.p[i]-origin)-1e-4f;
        }
        x=_mm_set_ps(axis[3].x,axis[2].x,axis[1].x,axis[0].x);
        y=_mm_set_ps(axis[3].y,axis[2].y,axis[1].y,axis[0].y);
        z=_mm_set_ps(axis[3].z,axis[2].z,axis[1].z,axis[0].z);
        minima=_mm_loadu_ps(minDot);
    }
    __m128 project(V3 a) const {
        const V3 d=a-origin;
        const auto xy=_mm_add_ps(_mm_mul_ps(x,_mm_set1_ps(d.x)),_mm_mul_ps(y,_mm_set1_ps(d.y)));
        return _mm_add_ps(xy,_mm_mul_ps(z,_mm_set1_ps(d.z)));
    }
    bool possible(const Triangle& a) const {
        const auto m=_mm_max_ps(project(a.p[0]),_mm_max_ps(project(a.p[1]),project(a.p[2])));
        return !_mm_movemask_ps(_mm_cmplt_ps(m,minima));
    }
};

inline __m128 xyz(V3 p) { return _mm_set_ps(0,p.z,p.y,p.x); }
struct Box {
    __m128 low,high;
    Box(V3 a,V3 b):low(xyz(a)),high(xyz(b)) {}
    explicit Box(const Triangle& t) {
        const auto a=xyz(t.p[0]),b=xyz(t.p[1]),c=xyz(t.p[2]);
        low=_mm_min_ps(a,_mm_min_ps(b,c));
        high=_mm_max_ps(a,_mm_max_ps(b,c));
    }
    bool overlaps(const Box& other) const {
        return !_mm_movemask_ps(_mm_or_ps(_mm_cmplt_ps(high,other.low),_mm_cmpgt_ps(low,other.high)));
    }
};
struct Face {
    Box box;
    Triangle tri;
    bool skirt, masked;
    unsigned source=0;
};

struct Slabs {
    using Word=std::uint64_t;
    static constexpr unsigned nx=44,ny=50,nz=68,n=nx+ny+nz;
    unsigned first=0,words=0;
    std::vector<Word> bins,occupied;
    unsigned groups=0;
    static void endpoints(__m128 p,int* dst) {
        const auto scaled=_mm_add_ps(_mm_mul_ps(p,_mm_set1_ps(.5f)),_mm_set_ps(0,48,34,22));
        const auto cell=_mm_min_ps(_mm_max_ps(scaled,_mm_setzero_ps()),_mm_set_ps(0,nz-1,ny-1,nx-1));
        _mm_storeu_si128(reinterpret_cast<__m128i*>(dst),_mm_cvttps_epi32(cell));
    }
    void build(const std::vector<Face>& faces,unsigned begin,unsigned end) {
        first=begin;
        words=(end-begin+63)/64;
        if (!words) return;
        bins.assign(2*n*words,Word{});
        for (unsigned i=begin;i<end;++i) {
            int lo[4],hi[4];
            endpoints(faces[i].box.low,lo);
            endpoints(faces[i].box.high,hi);
            auto* bucket=bins.data()+(i-begin)/64;
            const Word mark=Word{1}<<((i-begin)%64);
            bucket[lo[0]*words]|=mark;
            bucket[(nx+lo[1])*words]|=mark;
            bucket[(nx+ny+lo[2])*words]|=mark;
            bucket[(n+hi[0])*words]|=mark;
            bucket[(n+nx+hi[1])*words]|=mark;
            bucket[(n+nx+ny+hi[2])*words]|=mark;
        }
        auto accumulate=[&](unsigned start,unsigned count) {
            auto* low=bins.data()+start*words;
            auto* high=bins.data()+(n+start+count-1)*words;
            for (unsigned i=0;i<count-1;++i) {
                auto* previous=high-words;
                for (unsigned j=0;j<words;++j) {
                    low[words+j]|=low[j];
                    previous[j]|=high[j];
                }
                low+=words;
                high-=words;
            }
        };
        accumulate(0,nx);
        accumulate(nx,ny);
        accumulate(nx+ny,nz);

        groups=words>=96 ? (words+63)/64 : 0;
        if (groups) {
            occupied.assign(2*n*groups,Word{});
            for (unsigned i=0;i<2*n;++i) {
                const auto* src=bins.data()+i*words;
                auto* dst=occupied.data()+i*groups;
                for (unsigned j=0;j<words;++j)
                    dst[j/64]|=Word(src[j]!=0)<<(j%64);
            }
        }
    }

    template<class Fn> void visit(V3 lo,V3 hi,Fn fn) const {
        if (!words) return;
        int a[4],b[4];
        endpoints(xyz(lo),a);
        endpoints(xyz(hi),b);
        const auto* t=bins.data();
        const Word* x=t+b[0]*words;
        const Word* y=t+(nx+b[1])*words;
        const Word* z=t+(nx+ny+b[2])*words;
        const Word* u=t+(n+a[0])*words;
        const Word* v=t+(n+nx+a[1])*words;
        const Word* w=t+(n+nx+ny+a[2])*words;
        auto visitBlock=[&](unsigned j) {
            Word bits=x[j]&y[j]&z[j]&u[j]&v[j]&w[j];
            while (bits) {
                const unsigned i=std::countr_zero(bits);
                if (!fn(first+64*j+i)) return false;
                bits&=bits-1;
            }
            return true;
        };
        if (!groups) {
            for (unsigned j=0;j<words;++j) if (!visitBlock(j)) return;
            return;
        }
        const auto* base=occupied.data();
        for (unsigned j=0;j<groups;++j) {
            const auto* o=base+j;
            Word candidates=o[b[0]*groups]&o[(nx+b[1])*groups]&o[(nx+ny+b[2])*groups]&
                o[(n+a[0])*groups]&o[(n+nx+a[1])*groups]&o[(n+nx+ny+a[2])*groups];
            while (candidates) {
                if (!visitBlock(64*j+std::countr_zero(candidates))) return;
                candidates&=candidates-1;
            }
        }
    }
};

struct SkinTransform {
    __m128 x,y,z,t;
    void load(const M34& m) {
        x=_mm_loadu_ps(m.m[0]); y=_mm_loadu_ps(m.m[1]); z=_mm_loadu_ps(m.m[2]);
        t=_mm_setzero_ps();
        _MM_TRANSPOSE4_PS(x,y,z,t);
    }
    __m128 point(V3 p) const {
        const auto xy=_mm_add_ps(_mm_mul_ps(x,_mm_set1_ps(p.x)),_mm_mul_ps(y,_mm_set1_ps(p.y)));
        return _mm_add_ps(_mm_add_ps(xy,_mm_mul_ps(z,_mm_set1_ps(p.z))),t);
    }
};

struct PeltGrid {
    static constexpr int width=40, height=72;
    static int x(float v) { return int(std::clamp(v*.5f+20.f,0.f,float(width-1))); }
    static int z(float v) { return int(std::clamp(v*.5f+48.f,0.f,float(height-1))); }
    struct Cell { int first=-1; float depth=-1e6f, front=1e6f; };
    struct Entry { unsigned face; int next; float low,high; };
    struct Panel {
        Triangle t;
        Bounds b;
        V3 u,v,n;
    };
    std::vector<Cell> cells;
    std::vector<Panel> panels;
    std::vector<Entry> links;

    static constexpr int halfX=44, below=116, above=40, columns=2*halfX;
    std::vector<float> rearMap;
    bool highSwing=false;

    template<bool armour,bool dual=false,class Pixel>
#ifdef _MSC_VER
    __forceinline
#endif
    static float cover(V3 a,V3 b,V3 c,V3 lo,V3 hi,V3 from,V3 to,Pixel* map,float scale,float gap=.8f,const float* layer=nullptr) {
        const float x0=lo.x+from.x+halfX,z0=lo.z+from.z+below;
        const float x1=hi.x+to.x+halfX,z1=hi.z+to.z+below;
        if (x1<0 || x0>=columns || z1<0 || z0>=below+above) return 0;
        const int firstX=int(std::max(0.f,x0)), lastX=std::min(columns-1,int(x1));
        const int firstZ=int(std::max(0.f,z0)), lastZ=std::min(below+above-1,int(z1));
        const float peak=armour ? -lo.y-from.y : hi.y;

        if (firstX==lastX && firstZ==lastZ) {
            auto& pixel=map[firstZ*columns+firstX];
            if constexpr (armour) pixel=std::max(pixel,peak);
            else if constexpr (dual) return std::max(shift(pixel+peak+gap*scale,scale),
                shift(layer[firstZ*columns+firstX]+peak+.8f*scale,scale,60.f));
            else return shift(pixel+peak+gap*scale,scale);
            return 0;
        }

        if (lastX-firstX<4) {
            auto tile=_mm_loadu_ps(map+firstZ*columns+firstX);
            for (int row=firstZ+1;row<=lastZ;++row) {
                const auto v=_mm_loadu_ps(map+row*columns+firstX);
                if constexpr (armour) tile=_mm_min_ps(tile,v);
                else tile=_mm_max_ps(tile,v);
            }
            const int active=(2<<(lastX-firstX))-1;
            const auto bound=_mm_set1_ps(peak);
            if constexpr (armour) {
                if (!(_mm_movemask_ps(_mm_cmplt_ps(tile,bound))&active)) return 0;
            } else {
                const auto most=_mm_add_ps(_mm_add_ps(tile,bound),_mm_set1_ps((dual ? .8f : gap)*scale));
                if (!(_mm_movemask_ps(_mm_cmpgt_ps(most,_mm_setzero_ps()))&active)) return 0;
            }
        }

        const auto u=b-a,v=c-a,n=cross(u,v);
        const float ex=(1+to.x-from.x)*.5f,ez=(1+to.z-from.z)*.5f;
        const float dx=.5f-halfX-a.x-(from.x+to.x)*.5f;
        const float dz=.5f-below-a.z-(from.z+to.z)*.5f;
        const float inv=std::abs(n.y)>1e-5f ? (armour ? 1.f : -1.f)/n.y : 0.f;
        const float gx=n.x*inv,gz=n.z*inv;
        const float base=inv!=0.f ? (armour ? -a.y-from.y : a.y)+
            std::abs(gx)*ex+std::abs(gz)*ez+.001f : peak;
        const float sign=std::copysign(1.f,n.y);
        auto extent=[&](V3 e) { return std::abs(e.x)*ez+std::abs(e.z)*ex+.0001f; };
        const auto w=v-u;
        const float e0=extent(u),e1=extent(w)+std::abs(n.y),e2=extent(v);

        const auto start=_mm_add_ps(_mm_set1_ps(dx+firstX),_mm_set_ps(3,2,1,0));
        const auto last=_mm_set1_ps(dx+lastX+.25f);
        const auto a0=_mm_set1_ps(u.z*sign),a1=_mm_set1_ps(w.z*sign),a2=_mm_set1_ps(-v.z*sign);

        const auto slope=_mm_set_ps(gz,-v.x*sign,w.x*sign,u.x*sign);
        const auto bias0=_mm_set_ps(base,-e2,-e1,-e0);
        auto best=_mm_setzero_ps();
        for (int row=firstZ;row<=lastZ;++row) {
            const auto intercept=_mm_add_ps(_mm_mul_ps(slope,_mm_set1_ps(row+dz)),bias0);
            const auto b0=_mm_shuffle_ps(intercept,intercept,0x00);
            const auto b1=_mm_shuffle_ps(intercept,intercept,0x55);
            const auto b2=_mm_shuffle_ps(intercept,intercept,0xaa);
            const auto bias=_mm_shuffle_ps(intercept,intercept,0xff);
            auto rx=start;
            for (int col=firstX;col<=lastX;col+=4,rx=_mm_add_ps(rx,_mm_set1_ps(4.f))) {
                auto* p=map+row*columns+col;
                const auto old=_mm_loadu_ps(p);
                auto ok=_mm_and_ps(_mm_cmple_ps(rx,last),_mm_cmpge_ps(_mm_mul_ps(rx,a0),b0));
                ok=_mm_and_ps(ok,_mm_and_ps(_mm_cmpge_ps(_mm_mul_ps(rx,a1),b1),_mm_cmpge_ps(_mm_mul_ps(rx,a2),b2)));
                const auto y=_mm_min_ps(_mm_set1_ps(peak),_mm_add_ps(bias,_mm_mul_ps(rx,_mm_set1_ps(gx))));
                if constexpr (armour) {
                    _mm_storeu_ps(p,_mm_max_ps(old,_mm_or_ps(_mm_and_ps(ok,y),_mm_andnot_ps(ok,old))));
                } else {
                    const auto delta=_mm_add_ps(_mm_add_ps(old,y),_mm_set1_ps(gap*scale));
                    if constexpr (dual) {
                        const auto other=_mm_loadu_ps(layer+row*columns+col);
                        const auto d=_mm_add_ps(_mm_add_ps(other,y),_mm_set1_ps(.8f*scale));
                        best=_mm_max_ps(best,_mm_and_ps(_mm_and_ps(ok,_mm_cmple_ps(d,_mm_set1_ps(60.f*scale))),d));
                    }
                    ok=_mm_and_ps(ok,_mm_cmple_ps(delta,_mm_set1_ps(24.f*scale)));
                    best=_mm_max_ps(best,_mm_and_ps(ok,delta));
                }
            }
        }
        float h[4];
        _mm_storeu_ps(h,best);
        return std::min(18.f*scale,std::max(std::max(h[0],h[1]),std::max(h[2],h[3])));
    }
    void gather(const ArmourSurface& src,const std::vector<V3>& verts,const FaceContact& pass) {
        highSwing=false;
        rearMap.assign(columns*(below+above)+3,-1e6f);
        const bool predict=pass.lastPelt.size()==verts.size();
        auto layer=[&](const auto& ids,bool pelt) {
            const auto factor=pelt ? _mm_set_ps(0,1.55f,3.0f,1.6f) : _mm_set_ps(0,1.75f,3.2f,1.7f);
            const auto cap=pelt ? _mm_set_ps(0,8.f,21.f,6.f) : _mm_set_ps(0,7.f,19.f,5.f);
            const auto extra=_mm_set_ps(0,0,-5.8f,0);
            const auto backLimit=_mm_sub_ps(_mm_setzero_ps(),cap);
            const auto frontLimit=_mm_and_ps(cap,_mm_castsi128_ps(_mm_set_epi32(0,-1,0,-1)));
            for (size_t j=0;j+2<ids.size();j+=3) {
                const auto* t=ids.data()+j;
                if (t[0]>=verts.size() || t[1]>=verts.size() || t[2]>=verts.size()) continue;
                const auto a=verts[t[0]],b=verts[t[1]],c=verts[t[2]];

                const auto A=xyz(a),B=xyz(b),C=xyz(c);
                const auto m=_mm_min_ps(A,_mm_min_ps(B,C)),M=_mm_max_ps(A,_mm_max_ps(B,C));
                const auto mag=[](__m128 v) { return _mm_andnot_ps(_mm_set1_ps(-0.f),v); };

                const auto finiteSum=_mm_cmple_ps(mag(_mm_add_ps(A,_mm_add_ps(B,C))),_mm_set1_ps(540.f));
                const auto valid=_mm_and_ps(finiteSum,_mm_cmple_ps(_mm_sub_ps(M,m),_mm_set1_ps(50.f)));
                if (_mm_movemask_ps(valid)!=15 || _mm_movemask_ps(_mm_cmpge_ps(m,_mm_set_ps(1,44,-.3f,48.5f)))) continue;
                V3 lo,hi;
                std::memcpy(&lo,&m,sizeof(V3));
                std::memcpy(&hi,&M,sizeof(V3));
                if (lo.y< -98 || hi.z< -below-4 || hi.x< -halfX-4.5f || len2(hi-lo)>2500.f) continue;

                V3 from{},to{};
                if (predict) {
                    const auto d0=_mm_sub_ps(A,xyz(pass.lastPelt[t[0]]));
                    const auto d1=_mm_sub_ps(B,xyz(pass.lastPelt[t[1]]));
                    const auto d2=_mm_sub_ps(C,xyz(pass.lastPelt[t[2]]));
                    const auto dmin=_mm_min_ps(d0,_mm_min_ps(d1,d2)),dmax=_mm_max_ps(d0,_mm_max_ps(d1,d2));
                    const auto live=_mm_cmple_ps(_mm_max_ps(mag(dmin),mag(dmax)),_mm_set1_ps(30.f));
                    const auto delta=_mm_mul_ps(_mm_min_ps(dmin,_mm_setzero_ps()),factor);
                    const auto slack=_mm_max_ps(_mm_mul_ps(delta,_mm_set1_ps(5.5f)),extra);
                    const auto nearStep=_mm_max_ps(_mm_add_ps(delta,slack),backLimit);
                    const auto farStep=_mm_min_ps(_mm_mul_ps(_mm_max_ps(dmax,_mm_setzero_ps()),factor),frontLimit);
                    const auto low=_mm_and_ps(live,nearStep),high=_mm_and_ps(live,farStep);
                    std::memcpy(&from,&low,sizeof(V3));
                    std::memcpy(&to,&high,sizeof(V3));
                } else if (pelt) {
                    from={-1.f,-3.5f,-1.f};
                    to={1.f,0,1.f};
                } else from.y=-2.f;
                if (pelt) {
                    from.y-=1.3f;
                    if (hi.z+to.z>7.f && lo.y+from.y< -22.f) highSwing=true;
                }
                cover<true>(a,b,c,lo,hi,from,to,rearMap.data(),1.f);
            }
        };
        layer(src.peltIndices,true);
        layer(src.skirtIndices,false);
    }
    static float shift(float delta,float scale,float limit=24.f) {
        if (!(delta>0) || delta>limit*scale) return 0;
        return std::min(delta,18.f*scale);
    }
    float reach(V3 q,float scale) const {
        if (q.y>-.5f || q.x< -halfX || q.x>=halfX || q.z< -below || q.z>=above || !finite(q)) return 0;
        const int i=std::min(int(q.z+below),below+above-1)*columns+std::min(int(q.x+halfX),columns-1);
        return shift(rearMap[i]+q.y+1.1f*scale,scale)*clamp01((-q.y-.5f)*.5f);
    }
    float project(V3 a,V3 b,V3 c,float scale) const {
        const auto lo=vmin(a,vmin(b,c)),hi=vmax(a,vmax(b,c));
        if (hi.y>-.5f || hi.y< -98 || a.y+b.y+c.y> -4.5f ||
            !finite(a) || !finite(b) || !finite(c) || len2(hi-lo)>900.f) return 0;
        return cover<false>(a,b,c,lo,hi,{},{},rearMap.data(),scale);
    }

    void mask(const ClothMesh& mesh,const std::vector<V3>& cloth,const ArmourSurface& src,
              const std::vector<V3>& posed,const std::vector<V3>& last,Crossings& hits,StepStats& stats,
              const std::vector<std::uint32_t>* patches) {
        cells.assign(width*height,Cell{});
        panels.clear(); links.clear();
        auto index=[&](const auto& ids) {
            for (size_t j=0;j+2<ids.size();j+=3) {
                const auto* t=ids.data()+j;
                Triangle tri{{cloth[t[0]],cloth[t[1]],cloth[t[2]]}};
                Bounds b(tri);
                if (!finite(b.lo) || !finite(b.hi) || b.lo.z>44 || b.hi.z< -95 ||
                    b.hi.y< -65 || len2(b.hi-b.lo)>2500.f) continue;
                if (links.size()>250000) { stats.faceBudgetHit=true; break; }
                const int x0=x(b.lo.x), z0=z(b.lo.z);
                const unsigned id=unsigned(panels.size());
                const auto u=tri.p[1]-tri.p[0],v=tri.p[2]-tri.p[0],n=cross(u,v);
                panels.push_back({tri,b,u,v,n});
                const float support=std::abs(n.x)+std::abs(n.z)+1e-4f;
                for (int row=z0;row<=z(b.hi.z);++row)
                    for (int col=x0;col<=x(b.hi.x);++col) {
                        auto& cell=cells[row*width+col];

                        float low=b.lo.y, high=b.hi.y;
                        if (row>0 && row<height-1 && col>0 && col<width-1 && std::abs(n.y)>1e-5f) {
                            const V3 w=V3{2.f*col-39,0,2.f*row-95}-tri.p[0];
                            auto inside=[&](V3 e,V3 r) {
                                const float extent=std::abs(e.z)+std::abs(e.x)+1e-4f;
                                return (e.z*r.x-e.x*r.z)*n.y>=-extent*std::abs(n.y);
                            };
                            if (!inside(u,w) || !inside(v-u,w-u) || !inside(v*(-1.f),w-v)) continue;
                            const float y=-dot(w,n)/n.y, dy=support/std::abs(n.y)+.01f;
                            low=std::max(low,y-dy);
                            high=std::min(high,y+dy);
                        }
                        links.push_back({id,cell.first,low,high});
                        cell.first=int(links.size()-1);
                        if (b.lo.y<-.5f) cell.depth=std::max(cell.depth,high);
                        else cell.front=std::min(cell.front,low);
                    }
            }
        };
        index(mesh.collarIndices); index(mesh.contactIndices);
        if (patches) index(*patches);
        int visits=1600000;
        for (size_t j=0;j+2<src.peltIndices.size();j+=3) {
            const auto* t=src.peltIndices.data()+j;
            if (t[0]>=posed.size() || t[1]>=posed.size() || t[2]>=posed.size()) continue;
            const auto& a=src.points[t[0]];
            if (!a.shape) continue;
            const Triangle tri{{posed[t[0]],posed[t[1]],posed[t[2]]}};
            Bounds b(tri);
            if (!finite(b.lo) || !finite(b.hi) || b.hi.z< -95 || b.lo.z>44 ||
                b.hi.y< -65 || len2(b.hi-b.lo)>2500.f) continue;

            const auto q=(tri.p[0]+tri.p[1]+tri.p[2])/3.f;
            const bool cold=last.size()!=posed.size();
            Triangle next=tri;
            const auto pad=cold ? V3{1.55f,2.55f,.5f} : V3{.63f,1.f,.22f};
            bool sweeping=cold;
            if (!cold && b.lo.y<-.5f) for (int k=0;k<3;++k) {
                const auto d=tri.p[k]-last[t[k]];
                if (len2(d)>.0004f) sweeping=true;
                next.p[k]+=vmin(vmax(d,{-2,-3,-1}),{2,3,1});
            }
            sweeping&=b.lo.y<-.5f;
            if (sweeping) {
                const Bounds projected(next);
                b.lo=vmin(b.lo,projected.lo-pad);
                b.hi=vmax(b.hi,projected.hi+pad);
            }
            const auto mid=(b.lo+b.hi)*.5f,half=(b.hi-b.lo)*.5f;
            const int x0=x(b.lo.x),z0=z(b.lo.z),x1=x(b.hi.x),z1=z(b.hi.z);
            bool hide=false;
            for (int row=z0;row<=z1 && !hide;++row)
                for (int col=x0;col<=x1 && !hide;++col) {
                    auto& cell=cells[row*width+col];
                    if (b.lo.y>cell.depth && b.hi.y<cell.front) continue;
                    for (int r=cell.first;r>=0;r=links[r].next) {
                        if (--visits<0) { stats.faceBudgetHit=true; return; }
                        if (b.lo.y>links[r].high) continue;
                        const auto& p=panels[links[r].face];
                        if (b.lo.x>p.b.hi.x || b.hi.x<p.b.lo.x || b.lo.z>p.b.hi.z ||
                            b.hi.z<p.b.lo.z || (p.b.lo.y>=-.5f && b.hi.y<links[r].low)) continue;
                        const auto& n=p.n;
                        if (b.hi.y>=p.b.lo.y) {
                            const float k0=dot(n,tri.p[0]-p.t.p[0]),k1=dot(n,tri.p[1]-p.t.p[0]),k2=dot(n,tri.p[2]-p.t.p[0]);
                            if (std::min({k0,k1,k2})<0 && std::max({k0,k1,k2})>0 &&
                                face_contact::crosses(p.t,tri)) { hide=true; break; }
                        }

                        if (sweeping && p.b.lo.y<-.5f) {
                            const auto u=p.u, v=p.v, w=mid-p.t.p[0];
                            const auto outward=n.y<0 ? n : n*(-1.f);
                            const float reach=std::abs(n.x)*pad.x+std::abs(n.y)*pad.y+std::abs(n.z)*pad.z;
                            const float contact=dot(outward,p.t.p[0])-reach;
                            if (std::abs(n.y)>1e-5f && (dot(outward,next.p[0])>=contact ||
                                dot(outward,next.p[1])>=contact || dot(outward,next.p[2])>=contact)) {
                                auto inside=[&](V3 e,V3 r) {
                                    const float extent=std::abs(e.z)*half.x+std::abs(e.x)*half.z;
                                    return (e.z*r.x-e.x*r.z)*n.y>=-extent*std::abs(n.y);
                                };
                                if (inside(u,w) && inside(v-u,w-u) && inside(v*(-1.f),w-v)) { hide=true; break; }
                            }
                        }
                        if (q.y>=-.5f || p.b.lo.y>=-.5f || q.y>=p.b.hi.y) continue;
                        const V3 u=p.u, v=p.v, d=q-p.t.p[0];
                        const float det=u.x*v.z-v.x*u.z;
                        if (std::abs(det)<1e-6f) continue;
                        const float s=(d.x*v.z-d.z*v.x)/det, t2=(u.x*d.z-u.z*d.x)/det;
                        if (s<0 || t2<0 || s+t2>1) continue;
                        const float depth=p.t.p[0].y+s*u.y+t2*v.y;
                        if (depth<-.5f && depth>q.y+.01f) { hide=true; break; }
                    }
                }
            if (!hide) continue;
            const auto& b1=src.points[t[1]];
            const auto& c=src.points[t[2]];
            if (a.shape==b1.shape && a.shape==c.shape)
                hits[a.shape].push_back(dcp::fits::triangle(a.vertex,b1.vertex,c.vertex));
        }
    }
};

struct Grid {
    Slabs belts,skirts,armour;
    unsigned beltCount=0;
    PeltGrid pelts;
    std::vector<M3> unskin;
    std::vector<float> request, target, sum, count, front, rear, top, layerRear, frontFloor;
    std::vector<V3> direction;
    std::vector<Face> faces;
    std::vector<unsigned> cuts;
    std::vector<unsigned char> mark;
    std::vector<unsigned> neckCode;
    std::vector<V3> verts;
    std::vector<M34> mats;
    std::vector<SkinTransform> skin;
    std::vector<V3> fieldNodes;
    std::vector<V3> cloth,adjusted,drawNormals,drawTangents,baseFit;
    std::vector<V3> before,own,turnFrom,turnTo;
    std::vector<unsigned char> usable;

    static constexpr unsigned limit=55000+6*kMaxHipGear;
    void add(Triangle t, bool skirt=false, unsigned source=0) {
        if (faces.size()>=limit || !finite(t.p[0]) || !finite(t.p[1]) || !finite(t.p[2])) return;
        const Box b(t);
        if (!b.overlaps(Box({-40,-65,-95},{40,27,44}))) return;
        V3 extent;
        const auto span=_mm_sub_ps(b.high,b.low);
        std::memcpy(&extent,&span,sizeof(V3));
        if (len2(extent)>10000.f) return;
        if (len2(cross(t.p[1]-t.p[0], t.p[2]-t.p[0])) < 1e-12f) return;
        faces.push_back({b,t,skirt,false,source});
    }
    void fill(const FrameInput& in, const M34& inv, float padding,bool mapsOnly) {
        faces.clear();
        armour.words=skirts.words=0;

        for (unsigned i=0; i<std::min(in.hipGearCount,kMaxHipGear); ++i) {
            const auto& box=in.hipGear[i];
            const V3 c=inv.point(box.c);
            V3 a[3]={inv.vec(box.ax[0])*box.half.x, inv.vec(box.ax[1])*box.half.y, inv.vec(box.ax[2])*box.half.z};
            for (int j=0; j<3; ++j) a[j]+=unitOr(a[j],{})*padding;
            for (int j=0; j<3; ++j) {
                V3 mid=c+(a[j].y<0 ? a[j] : a[j]*-1.f);
                V3 u=a[(j+1)%3], v=a[(j+2)%3];
                add({{mid-u-v,mid+u-v,mid+u+v}});
                add({{mid-u-v,mid+u+v,mid-u+v}});
            }
        }
        const auto startSkirts=unsigned(faces.size());
        belts.build(faces,0,startSkirts);
        beltCount=startSkirts;
        if (!in.armour || !in.hasShell) { verts.clear(); return; }
        skin.resize(in.armourMats.size());
        for (std::size_t i=0; i<skin.size(); ++i) skin[i].load(inv.mul(in.armourMats[i]));
        const auto& src=*in.armour;
        verts.resize(src.points.size());
        for (std::size_t i=0; i<verts.size(); ++i) {
            const auto& v=src.points[i];
            auto q=_mm_setzero_ps();
            float sum=0;
            for(int k=0;k<4;++k) {
                const auto w=v.weights.w[k];
                auto b=v.weights.bone[k];
                if (w>0 && b<skin.size()) {
                    q=_mm_add_ps(q,_mm_mul_ps(skin[b].point(v.skin),_mm_set1_ps(w)));
                    sum+=w;
                }
            }
            if (sum>.95f) {
                if (sum!=1.f) q=_mm_div_ps(q,_mm_set1_ps(sum));
                std::memcpy(&verts[i],&q,sizeof(V3));
            } else verts[i]={0,0,1e6f};
        }
        if (mapsOnly) return;
        auto insert=[&](const auto& ids,bool skirt) {
            for (std::size_t i=0; i+2<ids.size(); i+=3) {
                const auto* t=ids.data()+i;
                if (t[0]>=verts.size() || t[1]>=verts.size() || t[2]>=verts.size()) continue;
                Triangle a{{verts[t[0]],verts[t[1]],verts[t[2]]}};
                if (in.manualFit && !skirt && (in.tuckSides & ((a.p[0].x+a.p[1].x+a.p[2].x)<0 ? 2u : 4u)) && std::max({a.p[0].z,a.p[1].z,a.p[2].z})>-1.f) continue;
                if (skirt && (a.p[0].y+a.p[1].y+a.p[2].y>3.f || a.p[0].z+a.p[1].z+a.p[2].z>0)) continue;
                add(a,skirt,unsigned(i));
            }
        };
        insert(src.skirtIndices,true);
        const auto startArmour=unsigned(faces.size());
        insert(src.indices,false);
        skirts.build(faces,startSkirts,startArmour);
        armour.build(faces,startArmour,unsigned(faces.size()));
    }
};

V3 outward(V3 q) {
    return unitOr({q.x-std::clamp(q.x,-12.f,12.f),q.y-2.5f,std::max(0.f,q.z-14.f)},back);
}

bool posePins(Grid& grid, FaceContact& pass, const ClothMesh& mesh, const FrameInput& in, const M34& inv) {
    if (!pass.fitCollar || !in.armour || in.armour->indices.empty() || !in.hasShell || mesh.collarIndices.empty() ||
        !mesh.hasLiveSkin || !in.boneMats || !in.boneMatCount || mesh.proxySkin.size()!=pass.pos.size()) return false;
    grid.mats.resize(in.boneMatCount);
    for (unsigned k=0;k<in.boneMatCount;++k)
        grid.mats[k]=inv.mul(in.boneMats[k]).mul(pass.refToSkin);
    pass.livePin=pass.pos;
    grid.unskin.resize(pass.pos.size());
    for (std::size_t i=0;i<pass.pos.size();++i) {
        const float fw=mesh.freeWeight[i];
        if (fw>0 && (!in.shell || fw>=.6f || mesh.restPos[i].z<=5.f)) continue;
        const auto& sk=mesh.proxySkin[i];
        M34 pose{};
        float sum=0;
        for (int k=0;k<4;++k) {
            if (!(sk.w[k]>0) || sk.bone[k]>=grid.mats.size()) continue;
            const auto& m=grid.mats[sk.bone[k]];
            sum+=sk.w[k];
            const float t=sk.w[k]/sum;
            for(int r=0;r<3;++r)
                for(int c=0;c<4;++c) pose.m[r][c]+=(m.m[r][c]-pose.m[r][c])*t;
        }

        const V3 orig=mesh.restPos[i];
        const float mix=in.shell ? clamp01((orig.z-6.f)/8.f) : 0.f;
        const V3 base=pass.pos[i]+(orig-pass.pos[i])*mix;
        const V3 q=pose.point(base);
        if (fw>0) {
            if (sum>=.95f && finite(q)) {
                const float t=clamp01((orig.z-5.f)/5.f)*clamp01((.6f-fw)/.35f);
                pass.pos[i]+=(pose.point(orig)-pass.pos[i])*t;
                pass.livePin[i]=pass.pos[i];
                if (t>0) pass.active=true;
            }
            continue;
        }
        if (sum<.95f || !finite(q) || !invertLinear(pose,grid.unskin[i])) {
            pass.livePin[i]={0,0,1e6f};
        } else {
            pass.livePin[i]=q;
            if (len2(base-pass.pos[i])>1e-8f) pass.active=pass.collarActive=true;
            pass.pos[i]=base;
        }
    }
    return true;
}

float support(Grid& g,V3 p,V3 dir,float inward,float outwardLimit,int& visits) {
    const V3 a=p-dir*inward,b=p+dir*outwardLimit;
    const V3 lo=vmin(a,b),hi=vmax(a,b);
    float best=-1e6f;
    const Box ray(lo,hi);
    g.armour.visit(lo,hi,[&](unsigned id) {
        if (visits<=0) return false;
        --visits;
        const auto& f=g.faces[id];
        if (!f.box.overlaps(ray)) return true;
        const auto* t=f.tri.p;
        const V3 u=t[1]-t[0],v=t[2]-t[0],h=cross(dir,v),w=p-t[0];
        const float det=dot(u,h);
        if (std::abs(det)<1e-6f) return true;
        const float s=dot(w,h)/det;
        if (s<0 || s>1) return true;
        const V3 q=cross(w,u);
        const float r=dot(dir,q)/det;
        if (r<0 || r+s>1) return true;
        const float depth=dot(v,q)/det;
        if (depth>=-inward && depth<=outwardLimit) best=std::max(best,depth);
        return true;
    });
    return best;
}

bool settle(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
            const M34& inv,float scale,float dt,bool avoidTips,bool projected,StepStats& stats) {
    const auto n=pass.pos.size();
    const bool fresh=pass.drape.size()!=n;
    pass.drape.resize(n);
    g.target.assign(n,0.f);
    g.direction.resize(n);
    V3 arm[2]={{-12,2.5f,14},{12,2.5f,14}};
    bool found[2]{};
    for (auto& cap:in.capsules) {
        if (!(cap.flags & kColArm)) continue;
        const V3 a=inv.point(cap.a);
        const int side=a.x>0;
        if (found[side] || !(std::abs(a.x)>8 && std::abs(a.x)<19 && std::abs(a.y)<9 && a.z>7 && a.z<23)) continue;
        arm[side]=a; found[side]=true;
    }
    V3 neck=inv.point(in.shellBones[4].trans());
    if (!finite(neck) || neck.z<12 || neck.z>30 || std::abs(neck.x)>7 || std::abs(neck.y)>9) neck={0,2.5f,20};

    for (int side=0;side<2;++side) {
        float want=0;
        if (avoidTips) for (auto idx:in.armour->tips[side]) {
            if (idx>=g.verts.size()) continue;
            const V3 tip=g.verts[idx];
            const float x=std::abs(tip.x-neck.x);
            if (x<10 || x>28 || std::abs(tip.y-neck.y)>15 || tip.z>42) continue;
            const float height=clamp01((tip.z-arm[side].z-5.f)/4.f);
            want=std::max(want,height*std::clamp(7.4f-.32f*std::max(0.f,x-21.f),0.f,7.4f));
        }
        auto& value=pass.tuck[side];
        const float gain=fresh || !avoidTips ? 1.f : 1.f-std::exp(-std::clamp(dt,.001f,.08f)/(want>value?.025f:.14f));
        value+=(want-value)*gain;
    }
    int visits=1200000;
    for (std::size_t i=0;i<n;++i) {
        auto q=pass.livePin[i];
        g.direction[i]=outward(q);
        if (mesh.freeWeight[i]>=.6f || q.z>40 || q.z<5 || mesh.restPos[i].z<6) continue;
        const float x=q.x-neck.x;
        const float taper=clamp01((mesh.restPos[i].z-5.f)/6.f)*clamp01((.6f-mesh.freeWeight[i])/.35f);
        const float tucked=pass.tuck[x>0];
        const float tuck=tucked*clamp01((std::abs(x)-5.f)/12.f)*taper;

        const float wrap=in.armour->hood ? clamp01((q.z-11.f)/7.f)*taper : 0.f;
        const V3 shift{(x>0 ? -tuck : tuck),0,-2.6f*wrap*clamp01((q.z-13.f)/10.f)*clamp01((neck.y-q.y+1.f)/5.f)};
        if (len2(shift)>.000001f) {
            const V3 delta=mesh.freeWeight[i]>0 ? shift : g.unskin[i].mul(shift);
            if (finite(delta) && len2(delta)<=4*len2(shift)) {
                pass.pos[i]+=delta; pass.livePin[i]+=shift; q+=shift;
                pass.active=pass.collarActive=true;
            }
        }

        if (projected) continue;
        const auto end=arm[q.x>0];
        const V3 center={neck.x,neck.y,neck.z-6};
        const V3 c=center+(end-center)*clamp01((q.x-center.x)/(end.x-center.x));

        const V3 radial{(q.x-c.x)*(1.f-clamp01(tucked/4.f)),q.y-c.y,std::max(0.f,q.z-c.z)};
        const auto around=unitOr({x,q.y-neck.y,0},back);
        const float rear=clamp01(tucked/4.f)*clamp01((neck.y-q.y-1.f)/5.f);
        const auto d=unitOr((unitOr(radial,outward(q))*(1.f-wrap)+around*wrap)*(1.f-rear)+back*rear,back);
        g.direction[i]=d;
        const float hit=support(g,q,d,7.f*scale,(9.f+9.f*std::max(wrap,rear))*scale,visits);
        if (hit< -100.f) continue;
        const float depth=hit+.65f*scale;
        g.target[i]=depth<0 ? std::max(depth*.88f,-5.f*scale)*taper : std::min(depth,(8.f+9.f*std::max(wrap,rear))*scale)*taper;
    }
    if (projected) return false;
    g.count.assign(n,0.f);
    for (int iter=0;iter<3;++iter) {
        g.sum.assign(n,0.f);
        for (auto& e:mesh.collarEdges) {
            if (mesh.freeWeight[e.a]>=.6f || mesh.freeWeight[e.b]>=.6f || e.restLen>6) continue;
            const float w=1.f/(.6f+e.restLen);
            g.sum[e.a]+=w*g.target[e.b];
            g.sum[e.b]+=w*g.target[e.a];
            if (!iter) {g.count[e.a]+=w;g.count[e.b]+=w;}
        }
        for (std::size_t i=0;i<n;++i) if (g.count[i]>0) {
            const float avg=g.sum[i]/g.count[i];
            g.target[i]+=(avg-g.target[i])*(avg>g.target[i] ? .65f : .28f);
        }
    }
    const float ease=fresh ? 1.f : 1.f-std::exp(-std::clamp(dt,.001f,.08f)/.052f);
    for (std::size_t i=0;i<n;++i) {
        if (mesh.freeWeight[i]>=.6f || pass.livePin[i].z>40) continue;
        auto& depth=pass.drape[i];
        depth+= (g.target[i]-depth)*(g.target[i]>depth ? 1.f : ease);

        const V3 q=pass.livePin[i],dir=g.direction[i];
        float move=depth;
        if (move<0) {
            const V3 h{q.x-neck.x,q.y-neck.y,0};
            const float approach=dot(unitOr(h,{}),dir);
            if (approach>0 && q.z>neck.z-4.f)
                move=std::max(move,-std::max(0.f,len(h)-5.6f)/approach);
            if (std::abs(q.x)<8) move=std::max(move,-2.8f*scale);
        }
        if (std::abs(move)<.001f) continue;
        const auto delta=dir*move,offset=mesh.freeWeight[i]>0 ? delta : g.unskin[i].mul(delta);
        if (!finite(offset) || len2(offset)>4*move*move) continue;
        pass.pos[i]+=offset;
        pass.livePin[i]+=delta;
        pass.active=pass.collarActive=true;
        if (move<-.1f) ++stats.settled;
    }
    return visits<=0;
}

void joinField(Grid& g,const ClothMesh& mesh) {
    auto& nodes=g.fieldNodes;
    nodes.assign(mesh.fieldNodes,V3{});
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto& v=mesh.field[i];
        const auto d=g.adjusted[i]-v.rest;
        if (!finite(d)) continue;
        for(int k=0;k<8;++k) nodes[v.node[k]]+=d*v.deposit[k];
    }
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto& v=mesh.field[i];
        auto q=v.rest;
        for(int k=0;k<8;++k) q+=nodes[v.node[k]]*v.weight[k];
        g.adjusted[i]=q;
    }
}

void shareContact(Grid& g,const ClothMesh& mesh,const std::vector<unsigned>& weld) {
    auto& nodes=g.fieldNodes;
    nodes.assign(mesh.fieldNodes,V3{});
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto j=weld[i];
        const V3 d{g.target[j],g.sum[j],g.count[j]};
        if (d.x+d.y+d.z<=.0001f) continue;
        const auto& v=mesh.field[i];
        for(int k=0;k<8;++k) {
            auto& r=nodes[v.node[k]];
            auto t=d*std::min(1.f,12.f*v.weight[k]);
            r.x=std::max(r.x,t.x);
            r.y=std::max(r.y,t.y);
            r.z=std::max(r.z,t.z);
        }
    }
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto& v=mesh.field[i];
        V3 d{};
        for(int k=0;k<8;++k) d+=nodes[v.node[k]]*v.weight[k];
        g.target[i]=d.x; g.sum[i]=d.y; g.count[i]=d.z;
    }
}

void limitDraw(Grid& g,FaceContact& pass,const ClothMesh& mesh) {
    const auto& bind=mesh.shapes[0].verts;
    auto& weld=pass.drawWeld;
    auto& edges=pass.drawEdges;
    if (weld.size()!=bind.size()) {
        edges.clear();
        weld.resize(bind.size());
        std::vector<unsigned> rep(mesh.restPos.size(),~0u);
        for (unsigned i=0;i<bind.size();++i) {
            const auto& b=bind[i];
            weld[i]=i;
            if (b.tri==RenderBinding::kDirect) {
                auto& j=rep[b.p0];
                if (j==~0u) j=i;
                weld[i]=j;
            }
        }
        for (auto [i,j]:mesh.layerSeams) weld[i]=weld[j];
        std::vector<V3> rest;
        mesh.reconstructShape(0,mesh.restPos,mesh.restNormal,rest,g.drawNormals,g.drawTangents);
        auto record=[&](const auto& ids) {
            for (size_t k=0;k+2<ids.size();k+=3) for (int j=0;j<3;++j) {
                unsigned a=weld[ids[k+j]], b=weld[ids[k+(j+1)%3]];
                if (a==b) continue;
                if (a>b) std::swap(a,b);
                const float d=len(rest[a]-rest[b]);
                if (d<.01f || d>35.f) continue;
                edges.push_back({a,b,1.14f*d+.13f});
            }
        };
        record(mesh.collarIndices); record(mesh.contactIndices);
        std::sort(edges.begin(),edges.end(),[](const auto& a,const auto& b) {
            return a.a==b.a ? a.b<b.b : a.a<b.a;
        });
        edges.erase(std::unique(edges.begin(),edges.end(),[](const auto& a,const auto& b) {
            return a.a==b.a && a.b==b.b;
        }),edges.end());
    }
    auto& p=g.adjusted;
    for (int iter=0;iter<5;++iter) {
        float peak=0;
        for (const auto& e:edges) {
            auto& a=p[e.a];
            auto& b=p[e.b];
            const auto d=b-a;
            const float d2=len2(d);
            if (!(d2>e.restLen*e.restLen && d2<3600.f)) continue;
            const float l=std::sqrt(d2);
            const float excess=l-e.restLen;
            peak=std::max(peak,excess);
            const auto diff=d*(excess/l);
            const float w=bind[e.a].freeWeight>0, v=bind[e.b].freeWeight>0;
            const float share=.5f+.38f*(w-v);
            a+=diff*share;
            b-=diff*(1.f-share);
        }
        if (peak<.04f) break;
    }
    for (size_t i=0;i<weld.size();++i)
        if (weld[i]!=i && len2(g.cloth[i]-g.cloth[weld[i]])<.01f)
            p[i]=g.cloth[i]+(p[weld[i]]-g.cloth[weld[i]]);
}

void fitSurface(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
                const M34& inv,const MaskPose& draw,float scale,bool moving) {
    auto& p=g.adjusted;
    const auto& weld=pass.drawWeld;
    const auto n=p.size();
    const auto neck=face_contact::Neck(inv.point(in.shellBones[4].trans()),inv.point(in.shellBones[5].trans()));
    const V3 pivot=neck.valid ? neck.base : V3{0,2.f,18.5f};
    auto eachPanel=[&](auto fn) {
        auto batch=[&](const auto& ids) {
            for (size_t k=0;k+2<ids.size();k+=3)
                fn(ids[k],ids[k+1],ids[k+2]);
        };
        batch(mesh.collarIndices);
        batch(mesh.contactIndices);
        if (draw.patches) batch(*draw.patches);
    };

    auto spread=[&](float slope) {
        for (int j=0;j<4;++j) {
            bool changed=false;
            for (const auto& e:pass.drawEdges) {
                auto& a=g.target[e.a]; auto& b=g.target[e.b];
                const float maxStep=e.restLen*slope;
                if (a>b+maxStep) {b=a-maxStep;changed=true;}
                else if (b>a+maxStep) {a=b-maxStep;changed=true;}
            }
            if (!changed) break;
        }
    };

    constexpr auto cells=PeltGrid::columns*(PeltGrid::below+PeltGrid::above)+3;
    const bool wrapped=draw.wrapped;

    const bool sparse=!wrapped && !draw.inner && !in.manualFit && n<=512;
    auto& front=g.front; auto& rear=g.rear; auto& top=g.top;
    front.assign(cells,-1e6f);
    top.assign(cells,-1e6f);
    rear.assign(cells,-1e6f);
    auto above=[](V3 q) {return V3{q.x,-q.z,q.y};};
    auto ahead=[](V3 q) {return V3{q.x,-q.y,q.z};};

    auto wide=[](V3 q) {return V3{q.x*.5f,q.y,q.z};};
    if (draw.inner) g.layerRear.assign(cells,-1e6f);
    auto add=[&](V3 a,V3 b,V3 c,bool swept,bool cape=false) {
        const auto A=xyz(a),B=xyz(b),C=xyz(c);
        const auto x=_mm_min_ps(A,_mm_min_ps(B,C)),y=_mm_max_ps(A,_mm_max_ps(B,C));
        const auto valid=_mm_cmple_ps(_mm_andnot_ps(_mm_set1_ps(-0.f),_mm_add_ps(A,_mm_add_ps(B,C))),_mm_set1_ps(1e30f));
        if (_mm_movemask_ps(valid)!=15) return;
        V3 lo,hi;
        std::memcpy(&lo,&x,sizeof(V3));
        std::memcpy(&hi,&y,sizeof(V3));
        if (hi.z< -95 || lo.z>42 || lo.y>(wrapped ? 55.f : 25.f) || hi.y<(cape ? -110.f : -56.f) || len2(hi-lo)>1200.f) return;
        if (cape && lo.y<5)
            PeltGrid::cover<true>(wide(a),wide(b),wide(c),wide(lo),wide(hi),{},{},g.layerRear.data(),1.f);
        else if (!swept && lo.y<5)
            PeltGrid::cover<true>(a,b,c,lo,hi,{},{},rear.data(),1.f);
        if (!wrapped && hi.z<8) return;
        if (hi.y> -2) {
            const auto u=ahead(a),v=ahead(b),w=ahead(c);
            PeltGrid::cover<true>(u,v,w,V3{lo.x,-hi.y,lo.z},V3{hi.x,-lo.y,hi.z},{},{},front.data(),1.f);
        }
        if (hi.z<(wrapped ? -6.f : 8.f)) return;
        const auto u=above(a),v=above(b),w=above(c);
        PeltGrid::cover<true>(u,v,w,V3{lo.x,-hi.z,lo.y},V3{hi.x,-lo.z,hi.y},{},{},top.data(),1.f);
    };

    if (in.armour && in.hasShell) {
        const auto& ids=in.armour->indices;
        auto triangle=[&](unsigned k) {
            const auto* t=ids.data()+k;
            if (t[0]>=g.verts.size() || t[1]>=g.verts.size() || t[2]>=g.verts.size()) return;
            const auto a=g.verts[t[0]],b=g.verts[t[1]],c=g.verts[t[2]];
            if (in.manualFit && (in.tuckSides & ((a.x+b.x+c.x)<0 ? 2u : 4u)) &&
                std::max({a.z,b.z,c.z})>-1.f) return;
            add(a,b,c,false);
        };
        auto& cache=pass.rigid;
        const unsigned mode=(wrapped ? 8u : 0u) | (in.manualFit ? in.tuckSides : 0u);
        const bool use=ids.size()>=6000 && !in.tuckSides;
        if (!use || cache.surface.lock()!=in.armour || cache.mode!=mode || cache.bind.size()!=g.verts.size()) {
            if (use) {
                cache.surface=in.armour;
                cache.mode=mode;
                cache.bind=g.verts;
                cache.classified=false;
            }
            for (unsigned k=0;k+2<ids.size();k+=3) triangle(k);
        } else {
            auto steady=[&](unsigned i) {
                return i<g.verts.size() && len2(g.verts[i]-cache.bind[i])<.0004f;
            };
            bool reuse=cache.classified;
            if (reuse) for (auto i:cache.vertices) if (!steady(i)) { reuse=false; break; }
            if (!reuse) {
                cache.vertices.clear();
                cache.dynamic.clear();
                g.mark.assign(g.verts.size(),0);
                for (unsigned k=0;k+2<ids.size();k+=3) {
                    const auto* t=ids.data()+k;
                    if (steady(t[0]) && steady(t[1]) && steady(t[2])) {
                        for (unsigned j=0;j<3;++j)
                            if (!g.mark[t[j]]) { g.mark[t[j]]=1; cache.vertices.push_back(t[j]); }
                        triangle(k);
                    } else cache.dynamic.push_back(k);
                }
                cache.bind=g.verts;
                cache.front=front;
                cache.rear=rear;
                cache.top=top;
                cache.classified=true;
            } else {
                front=cache.front;
                rear=cache.rear;
                top=cache.top;
            }
            for (auto k:cache.dynamic) triangle(k);
        }
    }
    if (moving) for(size_t i=0;i<cells;++i) rear[i]=std::max(rear[i],g.pelts.rearMap[i]);

    for (unsigned i=0;i<g.beltCount;++i) {
        const auto* v=g.faces[i].tri.p;
        PeltGrid::cover<true>(v[0],v[1],v[2],vmin(v[0],vmin(v[1],v[2])),
            vmax(v[0],vmax(v[1],v[2])),{},{},rear.data(),1.f);
    }

    if (draw.inner && draw.inner->mesh) {
        const auto& points=draw.inner->points;
        auto panels=[&](const auto& ids) {
            for (size_t k=0;k+2<ids.size();k+=3) {
                const auto* t=ids.data()+k;
                if (t[0]>=points.size() || t[1]>=points.size() || t[2]>=points.size()) continue;
                add(points[t[0]],points[t[1]],points[t[2]],false,true);
            }
        };
        panels(draw.inner->mesh->collarIndices);
        panels(draw.inner->mesh->contactIndices);
        if (draw.inner->patches) panels(*draw.inner->patches);
    }
    if (moving) {
        auto upper=[&](const auto& ids) {
            for (size_t i=0;i+2<ids.size();i+=3) {
                const auto* t=&ids[i];
                if (t[0]>=g.verts.size() || t[1]>=g.verts.size() || t[2]>=g.verts.size()) continue;
                const auto a=g.verts[t[0]],b=g.verts[t[1]],c=g.verts[t[2]];
                if (wrapped || a.z>=8 || b.z>=8 || c.z>=8) add(a,b,c,true);
            }
        };
        upper(in.armour->peltIndices);
        upper(in.armour->skirtIndices);
    }

    const float crest=draw.inner ? std::max(22.f,*std::max_element(top.begin(),top.end())+.95f*scale) : 0.f;
    if (draw.inner && wrapped) {
        float lean=0.f;
        for(const auto& v:draw.inner->points) if (v.z< -5.f && v.z> -36.f && std::abs(v.x)<25.f)
            lean=std::max(lean,clamp01((-v.y-24.f)*.018f));
        for(auto& q:p) if(q.y<0 && q.z<10.f) {
            const float pull=clamp01((-q.y-3.f)*.15f);
            q.z+=lean*pull*std::min(28.f,(10.f-q.z)*.7f);
        }
    }
    auto clear=[&](const std::vector<float>& map,V3 a,V3 b,V3 c,V3 lo,V3 hi) {
        if (draw.inner) return PeltGrid::cover<false>(a,b,c,lo,hi,{},{},map.data(),4.f*scale,.22f);
        return PeltGrid::cover<false>(a,b,c,lo,hi,{},{},map.data(),wrapped ? 2.f*scale : scale,wrapped ? .19f : .38f);
    };

    auto& codes=g.neckCode;
    V3 centres[3]{};
    float radii[3]{};
    __m128 low[3]{},high[3]{};
    if (neck.valid) {
        codes.resize(n);
        centres[0]=neck.base;
        centres[1]=neck.mid;
        centres[2]=neck.head;
        for (int j=0;j<3;++j) {
            radii[j]=centres[j].z==neck.head.z ? 7.14f : 5.68f;
            const auto r=_mm_set1_ps(radii[j]);
            low[j]=_mm_sub_ps(xyz(centres[j]),r);
            high[j]=_mm_add_ps(xyz(centres[j]),r);
        }
    }
    auto classify=[&](V3 q) {
        const auto v=xyz(q);
        auto outside=[&](unsigned j) {
            return unsigned(_mm_movemask_ps(_mm_cmplt_ps(v,low[j]))) |
                  (unsigned(_mm_movemask_ps(_mm_cmpgt_ps(v,high[j])))<<3);
        };
        return outside(0) | (outside(1)<<6) | (outside(2)<<12) |
               (unsigned(q.z<11)<<18) | (unsigned(q.z>41)<<19);
    };
    const bool lined=!draw.inner && !wrapped && mesh.field.size()==n;
    g.mark.assign(n,1);
    for (int iter=0;iter<(draw.inner ? 12 : wrapped ? 10 : 8);++iter) {
        g.target.assign(n,0.f);
        g.sum.assign(n,0.f);
        g.count.assign(n,0.f);
        bool touched=false, moveUp=false, moveFront=false, moveBack=false;
        eachPanel([&](unsigned i,unsigned j,unsigned k) {
            if (!(g.mark[weld[i]]|g.mark[weld[j]]|g.mark[weld[k]])) return;
            const auto a=p[i],b=p[j],c=p[k];
            const auto A=xyz(a),B=xyz(b),C=xyz(c);
            const auto mn=_mm_min_ps(A,_mm_min_ps(B,C)),mx=_mm_max_ps(A,_mm_max_ps(B,C));
            const auto valid=_mm_cmple_ps(_mm_andnot_ps(_mm_set1_ps(-0.f),_mm_add_ps(A,_mm_add_ps(B,C))),_mm_set1_ps(1e30f));
            if (_mm_movemask_ps(valid)!=15) return;
            V3 lo,hi;
            std::memcpy(&lo,&mn,sizeof(V3));
            std::memcpy(&hi,&mx,sizeof(V3));

            if (lo.z>40 || hi.z< -95 || hi.y<(draw.inner ? -115.f : -65.f) || len2(hi-lo)>(draw.inner ? 3600.f : 1600.f)) return;
            const auto mid=(a+b+c)/3.f;
            const bool forward=mid.y>pivot.y;

            const bool swing=moving && g.pelts.highSwing && !wrapped && hi.y< -7.f && mid.z<18.f;
            const bool upper=(mid.z>10.5f && lo.z>7.f && !swing) ||
                (wrapped && mid.z>1.f && lo.z> -6 && std::abs(mid.x)>8 && std::abs(mid.y-pivot.y)<7.f);
            if (!upper && !wrapped && (forward || mid.y>0)) return;
            const bool both=!wrapped && !upper && moving && !forward &&
                hi.y<=-.5f && hi.y>= -98 && a.y+b.y+c.y<=-4.5f;
            float out=both ? PeltGrid::cover<false,true>(a,b,c,lo,hi,{},{},rear.data(),scale,.38f,g.pelts.rearMap.data()) :
                forward ? clear(front,ahead(a),ahead(b),ahead(c),{lo.x,-hi.y,lo.z},{hi.x,-lo.y,hi.z}) :
                clear(rear,a,b,c,lo,hi);
            if (draw.inner && !forward)
                out=std::max(out,clear(g.layerRear,wide(a),wide(b),wide(c),wide(lo),wide(hi)));
            if (wrapped && !upper && !forward && moving) out=std::max(out,g.pelts.project(a,b,c,scale));
            if (out<.01f) return;
            const float up=upper ? clear(top,above(a),above(b),above(c),{lo.x,-hi.z,lo.y},{hi.x,-lo.z,hi.y}) : 100.f;
            if (up<.01f) return;
            const float cost=1.f+3.f*clamp01((9.f-std::abs(mid.x-pivot.x))*.35f);
            const bool nape=upper && std::abs(mid.x-pivot.x)<4.f && mid.y<pivot.y-3.f;
            const float ridge=sparse && std::abs(mid.x-pivot.x)>8.f ? 7.f : 3.f;
            const bool lift=upper && !nape && (up*cost<out || (!wrapped && out>6.f*scale) || std::abs(mid.y-pivot.y)<ridge);
            const bool deep=both && out>5.f*scale;
            const float h=std::min(lift ? up : out,(draw.inner ? (upper ? 5.f : iter?12.f:20.f) :
                wrapped ? (iter?3.f:7.f) : upper ? (iter?2.f:5.f) : (iter && !deep ? 3.f : 12.f))*scale);
            (lift ? moveUp : forward ? moveFront : moveBack)=true;
            auto& dst=lift ? g.target : forward ? g.sum : g.count;
            for (auto v:{i,j,k}) dst[weld[v]]=std::max(dst[weld[v]],h);
            touched=true;
        });
        if (!touched && iter>=(lined ? 3 : 2)) break;

        if (lined && iter>=3 && iter<7) shareContact(g,mesh,weld);
        else {
            if (moveUp) spread(draw.inner ? .66f : .36f);
            if (moveFront) { g.target.swap(g.sum); spread(draw.inner ? .61f : .45f); g.target.swap(g.sum); }
            if (moveBack) { g.target.swap(g.count); spread(draw.inner ? .61f : .45f); g.target.swap(g.count); }
        }
        for (size_t i=0;i<n;++i) {
            const auto v=weld[i];
            const float height=g.target[v];
            const float dy=g.sum[v]-g.count[v];
            g.mark[i]=height>.001f || std::abs(dy)>.001f;
            p[i].y+=dy;
            if (!g.frontFloor.empty()) p[i].y=std::max(p[i].y,g.frontFloor[i]);

            const auto q=p[i]-pivot;
            const float nape=neck.valid ? clamp01((7.f-std::abs(q.x))*.34f)*clamp01((-q.y-2.f)*.35f) : 0.f;
            p[i].z+=height*(1.f-nape);
            if (draw.inner && p[i].z>crest) {
                p[i].z=crest;
                g.mark[v]=1;
            }
        }
        if (lined && (iter==1 || iter==2)) {
            joinField(g,mesh);
            touched=true;
            std::fill(g.mark.begin(),g.mark.end(),1);
        } else if (iter<2 && touched) {
            limitDraw(g,pass,mesh);
            std::fill(g.mark.begin(),g.mark.end(),1);
        }
        if (neck.valid) for (size_t i=0;i<n;++i) {
            auto& q=p[i];
            if (q.z<12 || q.z>40) continue;
            for (auto centre:{neck.base,neck.mid,neck.head}) {
                const auto d=q-centre;
                const float r=centre.z==neck.head.z ? 7.6f : 5.98f;
                const float rem=r*r-d.z*d.z;
                if (rem<=d.x*d.x+d.y*d.y) continue;
                const V3 h{d.x,d.y,0};
                q+=unitOr(h,back)*std::sqrt(rem)-h;
                g.mark[weld[i]]=1;
                touched=true;
            }
        }
        if (neck.valid && iter>=1) {
            for (size_t i=0;i<n;++i) codes[i]=classify(p[i]);
            eachPanel([&](unsigned a,unsigned b,unsigned c) {
                unsigned outside=codes[a]&codes[b]&codes[c];
                if (outside & (3u<<18)) return;
                for (unsigned j=0;j<3;++j) {
                    if (outside & (63u<<(6*j))) continue;
                    const auto point=centres[j];
                    const float radius=radii[j];
                    const Triangle tri{{p[a],p[b],p[c]}};
                    const float d2=face_contact::faceDistance2(tri,point);
                    if (!(d2<radius*radius)) continue;
                    auto axis=(p[a]+p[b]+p[c])/3.f-point;
                    axis.z=std::min(axis.z,0.f);
                    const auto offset=unitOr(axis,back)*std::min(1.5f,radius+.13f-std::sqrt(d2));
                    for(auto v:{a,b,c}) {
                        p[v]+=offset;
                        codes[v]=classify(p[v]);
                        g.mark[weld[v]]=1;
                    }
                    outside=codes[a]&codes[b]&codes[c];
                    touched=true;
                }
            });
        }

        if (!touched && (iter>=1 || !lined)) break;
    }

    if (draw.inner && wrapped) {
        const float reach=16.f*scale;
        const float frontStop=neck.valid ? std::max({10.f,neck.head.y+7.6f,neck.mid.y+6.f,neck.base.y+6.f}) : 10.f;
        const float rearStop=neck.valid ? std::max({10.f,7.6f-neck.head.y,6.f-neck.mid.y,6.f-neck.base.y}) : 10.f;
        g.target.assign(n,reach);
        eachPanel([&](unsigned i,unsigned j,unsigned k) {
            if (p[i].z<=-6 && p[j].z<=-6 && p[k].z<=-6) return;
            auto a=p[i],b=p[j],c=p[k];
            const bool frontSide=a.y>0;
            float slack=0;
            if (frontSide==(b.y>0) && frontSide==(c.y>0) && finite(a) && finite(b) && finite(c) &&
                std::max({len2(a),len2(b),len2(c)})<160.f*160.f) {
                if (frontSide) { a=ahead(a); b=ahead(b); c=ahead(c); }
                a.y+=reach; b.y+=reach; c.y+=reach;
                const auto lo=vmin(a,vmin(b,c)),hi=vmax(a,vmax(b,c));
                float blocked=clear(frontSide?front:rear,a,b,c,lo,hi);
                if (!frontSide)
                    blocked=std::max(blocked,clear(g.layerRear,wide(a),wide(b),wide(c),wide(lo),wide(hi)));
                slack=std::max(0.f,reach-blocked);
            }
            for (auto v:{i,j,k}) g.target[weld[v]]=std::min(g.target[weld[v]],slack);
        });
        for (size_t i=0;i<n;++i) {
            auto& q=p[i];
            const float w=clamp01((q.z+6.f)*.1f);
            const float margin=std::max(0.f,std::abs(q.y)-(q.y>0 ? frontStop : rearStop));
            q.y-=std::copysign(w*std::min(g.target[weld[i]],margin),q.y);
        }
    }
}

void clearBack(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
               const M34& inv,const MaskPose& draw,float dt,StepStats& stats,bool steady) {
    const auto& binds=mesh.shapes[0].verts;
    const auto count=binds.size();
    const float scale=uniformScale(inv);
    const bool pelts=in.armour && in.hasShell && (!in.armour->peltIndices.empty() || !in.armour->skirtIndices.empty());
    if (pelts) g.pelts.gather(*in.armour,g.verts,pass);
    else pass.lastPelt.clear();
    g.adjusted=g.cloth;

    M34 skinToRef;
    const bool validRest=draw.wrapped && draw.skin && invertAffine(pass.refToSkin,skinToRef);
    g.frontFloor.clear();
    if (validRest && draw.inner) g.frontFloor.assign(count,-1e6f);
    if (validRest) {
        const bool lowRim=mesh.zMax<22.f;
        for (size_t i=0;i<count;++i) {
            auto& q=g.adjusted[i];
            const auto r=skinToRef.point((*draw.skin)[i]);
            if (binds[i].freeWeight>0) {
                const float gain=clamp01((5.f-r.z)*.04f);
                q.x=r.x+std::clamp(q.x-r.x,-9.f,9.f)*gain;
                q.z=r.z+std::clamp(q.z-r.z,-8.f,8.f)*gain;
                q.y=r.y+std::clamp(q.y-r.y,r.y<0 ? -28.f : -3.f,r.y<0 ? 3.f : 12.f)*gain;
            }

            if (r.y<0 && r.z<10 && std::abs(r.x)>7) {
                q.y=std::min(q.y,-9.f);
                q.z=std::clamp(q.z,r.z-6.f,r.z+6.f);
            }
            if (draw.inner && r.y>5.f && r.z<11.f) {
                g.frontFloor[i]=4.f;
                q.y=std::max(4.f,q.y);
            }

            if (lowRim) {
                const float w=clamp01((12.f-std::abs(r.x))*.25f);
                if (r.y<6.8f) q.y+=w*std::min(0.f,-6.2f-q.y);
                else q.y+=w*std::max(0.f,10.f-q.y);
            } else {
                if (q.z<8 || q.z>40 || std::abs(q.x)>11) continue;
                const float w=clamp01((q.z-8.f)*.16f)*clamp01((10.f-std::abs(q.x))*.24f)*clamp01((11.f-q.y)*.27f);
                q.y+=w*std::min(0.f,-6.2f-q.y);
            }
        }
    }

    const auto nape=inv.point(in.shellBones[4].trans());
    if (finite(nape) && nape.z>12 && nape.z<30 && std::abs(nape.x)<8 && std::abs(nape.y)<10) {
        for (auto& q:g.adjusted) {
            if (q.z<=nape.z+1 || q.z>42) continue;
            const float blend=clamp01((12.f-std::abs(q.x-nape.x))*.2f)*clamp01((nape.y+4.f-q.y)*.25f);
            q.z-=blend*.76f*(q.z-nape.z-1);
        }
    }

    const face_contact::Neck neck(nape,inv.point(in.shellBones[5].trans()));
    if (neck.valid) {
        for (auto& q:g.adjusted) {
            if (q.z<=11.f || q.z>40) continue;
            for (auto center:{neck.base,neck.mid,neck.head}) {
                const auto d=q-center;
                const float r=center.z==neck.head.z ? 6.95f : 5.68f;
                const float rem=r*r-d.z*d.z;
                if (rem<=d.x*d.x+d.y*d.y) continue;
                V3 h{d.x,d.y,0};
                h.y+=std::min(0.f,d.y-.3f)*clamp01((5.f-std::abs(d.x))*.4f);
                auto reach=unitOr(h,back)*std::sqrt(rem);
                q.x=center.x+reach.x;
                q.y=center.y+reach.y;
            }
        }
    }

    auto& rest=pass.shoulderRest;
    if (steady && neck.valid && dt>0 && dt<.08f) {
        if (rest.size()==count) {
            const float decay=std::exp(-dt/.038f);
            for (size_t i=0;i<count;++i) {
                auto& q=g.adjusted[i];
                const auto d=rest[i]-q;
                const float d2=len2(d);
                if (q.z<=0 || !(d2>1e-8f && d2<144.f)) continue;
                q+=d*(decay*clamp01(q.z*.1f)*std::min(1.f,2.8f/std::sqrt(d2)));
            }
        }
        rest=g.adjusted;
    } else rest.clear();
    limitDraw(g,pass,mesh);
    if (neck.valid) for(auto& q:g.adjusted) {
        if (q.z<13 || q.z>35) continue;
        const auto d=q-neck.base;
        const float z=q.z-std::clamp(q.z,neck.base.z,neck.mid.z+1);
        const float r=std::sqrt(std::max(0.f,5.85f*5.85f-z*z));
        const auto h=V3{d.x,d.y,0};
        if (len2(h)<r*r) q+=unitOr(h,back)*r-h;
    }

    const auto& weld=pass.drawWeld;

    for (int iteration=0;neck.valid && iteration<(steady ? 3 : 2);++iteration) {
        g.sum.assign(count,0);
        g.count.assign(count,0);
        for (const auto& e:pass.drawEdges) {
            const auto a=e.a,b=e.b;
            if (g.adjusted[a].z<11.f && g.adjusted[b].z<11.f) continue;
            g.sum[a]+=g.adjusted[b].z;
            g.sum[b]+=g.adjusted[a].z;
            g.count[a]+=1;
            g.count[b]+=1;
        }
        g.target.assign(count,0);
        for(size_t i=0;i<count;++i) if (g.count[i]>=2) {
            const float z=g.adjusted[i].z;
            const float dz=g.sum[i]/g.count[i]-z;
            g.target[i]=steady ? std::clamp(dz*.72f,-2.2f,.55f)*clamp01((z-10.f)*.15f) :
                std::clamp(dz*.55f,-1.65f,.62f)*clamp01((z-13.f)*.16f);
        }
        for(size_t i=0;i<count;++i) g.adjusted[i].z+=g.target[weld[i]];
    }

    float motion=0;
    auto& track=pass.poseSamples;
    const size_t stride=1+g.verts.size()/384;
    const size_t ns=(g.verts.size()+stride-1)/stride;
    if (track.size()!=ns+2) { track.resize(ns+2); motion=100.f; }
    auto trackPoint=[&](size_t i,V3 q) {
        if (q.z>0 || track[i].z>0) motion=std::max(motion,len2(q-track[i]));
        track[i]=q;
    };
    trackPoint(ns,nape);
    trackPoint(ns+1,inv.point(in.shellBones[5].trans()));
    for (size_t i=0;i<ns;++i) trackPoint(i,g.verts[i*stride]);

    auto& warm=pass.warmStart;
    auto& prev=pass.previousFit;
    const bool anchor=steady && neck.valid && pass.fitCollar && !draw.inner && !draw.wrapped && dt>0 && dt<.08f;
    if (pass.warmIsPosition!=anchor) {
        warm.clear();

        if (!neck.valid || dt<=0 || dt>=.08f) prev.clear();
        pass.warmIsPosition=anchor;
    }
    if (!anchor) g.baseFit=g.adjusted;

    auto shoulderBand=[](float z) { return clamp01((z+6.f)*.125f); };
    if (anchor && warm.size()==count) {
        const float hold=std::exp(-dt/.30f);
        for(size_t i=0;i<count;++i) {
            auto& q=g.adjusted[i];
            const auto d=warm[i]-q;
            if (q.z<=-6.f || !(len2(d)<625.f)) continue;
            q+=d*(hold*shoulderBand(q.z));
        }
    } else if (!anchor && warm.size()==count) {
        const float hold=std::min(.4f,std::exp(-std::clamp(dt,.001f,.08f)/.036f));
        for(size_t i=0;i<count;++i) {
            const float w=clamp01((g.baseFit[i].z-2.f)*.125f)*hold;
            if (w>0 && len2(warm[i])<900.f) g.adjusted[i]+=warm[i]*std::min(w,2.5f/std::max(1.f,len(warm[i])));
        }
    }
    fitSurface(g,pass,mesh,in,inv,draw,scale,pelts);
    if (anchor) warm=g.adjusted;
    else {
        warm.resize(count);
        for(size_t i=0;i<count;++i) warm[i]=g.adjusted[i]-g.baseFit[i];
    }
    if (neck.valid && prev.size()==count && dt>0 && dt<.08f) {
        const float hold=std::exp(-dt/(anchor ? .23f : .090f));
        const float slow=clamp01(1.3f-std::sqrt(motion)/(.13f+dt*24.f));
        for (size_t i=0;i<count;++i) {
            auto& q=g.adjusted[i];

            if (pelts && g.pelts.highSwing && !draw.inner && !draw.wrapped &&
                q.y< -20.f && q.z<14.f && finite(prev[i])) {
                const float returning=q.y-prev[i].y-std::max(2.f,150.f*dt);
                q.y-=std::clamp(returning,0.f,2.25f)*clamp01((-q.y-20.f)*.125f);
            }

            if (draw.inner && q.z< -8 && q.y<0 && prev[i].z< -8 && finite(prev[i]))
                q.y=std::min(q.y,prev[i].y+std::max(3.f,450.f*dt));
            if (q.z<(anchor ? -6.f : 0.f) || !finite(prev[i])) continue;

            if (draw.inner && draw.wrapped && prev[i].z>0.f &&
                std::abs(q.x-prev[i].x)<6.f && std::abs(q.z-prev[i].z)<8.f) {
                const float release=std::max(1.f,138.f*dt);
                if (q.y>0) q.y=std::max(q.y,prev[i].y-release);
                if (q.y<0) q.y=std::min(q.y,prev[i].y+release);
            }
            const auto d=prev[i]-q;
            const float h=len2(d);
            if (h>=169.f) continue;

            const float safe=std::min((anchor ? .36f*scale : .12f)/std::sqrt(h+1e-6f),1.f);

            const float band=anchor ? shoulderBand(q.z) : clamp01(q.z*.09f);
            q+=d*(hold*((draw.inner || draw.wrapped) ? safe : std::max(safe,slow))*band);

            const auto head=q-neck.head;
            const float r2=len2(head);
            if (r2<7.f*7.f && r2>1e-6f) q+=head*(7.f/std::sqrt(r2)-1.f);
        }
    }

    if (pass.rise>0.f && g.before.size()==count) {
        for (size_t i=0;i<count;++i) {
            const auto& b=binds[i];
            if (b.freeWeight<=0) continue;
            float restZ;
            if (b.tri==RenderBinding::kDirect) restZ=mesh.restPos[b.p0].z;
            else {
                const auto* t=mesh.tris.data()+3*b.tri;
                restZ=mesh.restPos[t[0]].z*b.w0+mesh.restPos[t[1]].z*b.w1+mesh.restPos[t[2]].z*b.w2;
            }
            const float w=pass.rise*clamp01((g.before[i].z-restZ-4.f)*.125f);
            if (w>0.f) g.adjusted[i]+=(g.before[i]-g.adjusted[i])*w;
        }
    }

    if (draw.rest && draw.rest->size()==count && draw.weights.size()==count && in.boneMats && in.boneMatCount) {
        const bool fresh=pass.collarLag.size()!=count || !(dt>0) || dt>=.08f;
        if (fresh) pass.collarLag.assign(count,V3{0,0,1e6f});
        const float follow=1.f-std::exp(-std::max(dt,.001f)/kCollarEase),out=1.f-std::exp(-std::max(dt,.001f)/kCollarOut);
        for (size_t i=0;i<count;++i) {
            const auto& bd=binds[i];
            if (bd.freeWeight>=.6f) continue;

            const float drop=bd.tri==RenderBinding::kDirect ? mesh.dropFrac[bd.p0] :
                mesh.dropFrac[mesh.tris[3*bd.tri]]*bd.w0+mesh.dropFrac[mesh.tris[3*bd.tri+1]]*bd.w1+mesh.dropFrac[mesh.tris[3*bd.tri+2]]*bd.w2;
            if (drop>kBandDrop) continue;
            const auto& sk=draw.weights[i];
            V3 a{};
            float sum=0;
            for (int k=0;k<4;++k) {
                const auto b=sk.bone[k];
                if (sk.w[k]>0 && b<in.boneMatCount) { a+=inv.point(in.boneMats[b].point((*draw.rest)[i]))*sk.w[k]; sum+=sk.w[k]; }
            }
            if (sum<.95f) continue;
            a=a/sum;
            auto& q=g.adjusted[i];

            const float loose=clamp01(bd.freeWeight/.6f);
            const float reach=scale*(kBandReach*(1.f+3.f*loose)-pass.tucked*(kBandReach*(1.f+3.f*loose)-kTuckReach-(kBandReach-kTuckReach)*std::max(clamp01((drop-.08f)/.14f),loose)));
            if (!finite(a) || !finite(q)) continue;
            V3 d=q-a;
            const float l=len(d);
            if (l>reach) {
                d*=reach/l;
                ++stats.bandHeld;
                stats.bandFar=std::max(stats.bandFar,l);
            }
            auto& lag=pass.collarLag[i];
            if (lag.z>1e5f) lag=d;
            lag+=(d-lag)*(len2(d)>len2(lag) ? out+(follow-out)*pass.tucked : follow);

            q=a+d+(lag-d)*((1.f-clamp01(bd.freeWeight/.6f))*clamp01((kBandDrop-drop)*12.5f));
        }
    }

    auto behind=[&](const ClothMesh::LiningBind& l,float share) {
        if (l.vertex>=count || l.a>=count || l.b>=count || l.c>=count) return;
        auto& q=g.adjusted[l.vertex];
        const V3 a=g.adjusted[l.a],fn=cross(g.adjusted[l.b]-a,g.adjusted[l.c]-a);
        const float f2=len2(fn);
        if (!(f2>1e-10f && f2<1e8f)) return;
        const V3 nf=fn*(1.f/std::sqrt(f2));
        const float over=(dot(q-a,nf)-l.h)*(l.h>0 ? -1.f : 1.f);
        if (over>0 && over<4.f) q-=nf*(over*share*(l.h>0 ? -1.f : 1.f));
    };
    if (pass.farOut>0.f) for (const auto& l:mesh.panelBinds) behind(l,pass.farOut);
    for (const auto& l:mesh.liningBinds) behind(l,1.f);
    prev=g.adjusted;
    pass.gearRests.clear();
    if (!pass.gears.empty() && !draw.wrapped) {
        thread_local std::vector<int> drawn;
        drawn.assign(mesh.restPos.size(),-1);
        for (size_t i=0;i<count;++i) if (binds[i].tri==RenderBinding::kDirect && binds[i].p0<drawn.size()) drawn[binds[i].p0]=int(i);
        auto rests=[&](int i) { return mesh.freeWeight[binds[i].p0]<.6f || g.adjusted[i].y-g.cloth[i].y<-.5f; };
        auto add=[&](const V3& q) {
            if (q.y>0.f || q.z>34.f || !finite(q)) return;
            float in0,out0,gw;
            for (const auto& gear:pass.gears) if (gearInnerY(gear,q,0.f,4.f*scale,in0,out0,gw)) { pass.gearRests.push_back(q); return; }
        };
        for (size_t t=0;t+2<mesh.tris.size() && pass.gearRests.size()<600;t+=3) {
            const int a=drawn[mesh.tris[t]],b=drawn[mesh.tris[t+1]],c=drawn[mesh.tris[t+2]];
            if (a<0 || b<0 || c<0 || !rests(a) || !rests(b) || !rests(c)) continue;
            const V3 pa=g.adjusted[a],pb=g.adjusted[b],pc=g.adjusted[c];
            add((pa+pb+pc)/3.f);
            if (std::max({len2(pb-pa),len2(pc-pb),len2(pa-pc)})<9.f) continue;
            for (const auto& e:{std::array<V3,2>{pa,pb},{pb,pc},{pc,pa}}) { add(e[0]); add((e[0]+e[1])*.5f); }
        }
    }
    for(size_t i=0;i<count;++i) {
        const auto& b=binds[i];
        const auto delta=g.adjusted[i]-g.cloth[i];
        const float h2=len2(delta);
        if (!(h2>.000001f) || (g.cloth[i].z>44 && !draw.wrapped)) continue;
        auto offset=pass.refToSkin.vec(delta);
        if (b.freeWeight<=0) {
            M34 pose{};
            float sum=0;
            const auto& sk=draw.weights[i];
            for(int k=0;k<4;++k) {
                if (!(sk.w[k]>0) || sk.bone[k]>=in.boneMatCount || !in.boneMats) continue;
                sum+=sk.w[k];
                const auto& m=in.boneMats[sk.bone[k]];
                for(int r=0;r<3;++r) for(int c=0;c<3;++c)
                    pose.m[r][c]+=(m.m[r][c]-pose.m[r][c])*(sk.w[k]/sum);
            }
            M3 inverse;
            if (sum<.95f || !invertLinear(pose,inverse)) continue;
            offset=inverse.mul(in.spine2World.vec(delta));
        }
        if (!finite(offset)) continue;

        if (const float o2=len2(offset); o2>64*h2) offset*=std::sqrt(64*h2/o2);
        if (pass.drawShift.empty()) pass.drawShift.resize(count);
        pass.drawShift[i]=offset;
        g.cloth[i]+=delta;
    }
}

void maskIslands(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
                 const MaskPose& draw) {
    const auto& src=*in.armour;
    const auto& adj=src.neighbours;
    if (g.cuts.size()<2 || adj.empty() || adj.size()!=src.indices.size()/3) return;
    auto& mark=g.mark;
    mark.assign(adj.size(),0);
    for (auto i:g.cuts) mark[i]=1;
    unsigned budget=100000;
    auto exposed=[&](unsigned i) {
        const auto* t=src.indices.data()+3*i;
        const auto& points=src.points;
        if (t[0]>=points.size() || t[1]>=points.size() || t[2]>=points.size()) return false;
        const auto shape=points[t[0]].shape;
        if (!shape || shape!=points[t[1]].shape || shape!=points[t[2]].shape) return false;
        const auto q=(g.verts[t[0]]+g.verts[t[1]]+g.verts[t[2]])/3.f;
        if (!finite(q) || q.z< -12 || q.z>26 || q.y> -2 || q.y< -38 || std::abs(q.x)>22 ||
            (in.manualFit && (in.tuckSides & (q.x<0 ? 2u : 4u)))) return false;
        float depth=0;
        auto check=[&](const auto& ids) {
            for (size_t j=0;j+2<ids.size();j+=3) {
                if (!budget) return;
                --budget;
                const auto* f=ids.data()+j;
                const auto a=g.cloth[f[0]],b=g.cloth[f[1]],c=g.cloth[f[2]];
                if (q.x<std::min({a.x,b.x,c.x}) || q.x>std::max({a.x,b.x,c.x}) ||
                    q.z<std::min({a.z,b.z,c.z}) || q.z>std::max({a.z,b.z,c.z}) ||
                    std::max({a.z,b.z,c.z})>60) continue;
                const auto u=b-a,v=c-a,w=q-a;
                const float det=u.x*v.z-u.z*v.x;
                if (std::abs(det)<1e-6f) continue;
                const float s=(w.x*v.z-w.z*v.x)/det,r=(u.x*w.z-u.z*w.x)/det;
                if (s<0 || r<0 || s+r>1) continue;
                const auto& hidden=pass.neckHits;
                if (!hidden.empty() && std::binary_search(hidden.begin(),hidden.end(),
                        dcp::fits::triangle(f[0],f[1],f[2]))) continue;
                depth=std::min(depth,a.y+s*u.y+r*v.y);
            }
        };
        check(mesh.collarIndices);
        check(mesh.contactIndices);
        if (draw.patches) check(*draw.patches);
        return budget && depth<-.5f && depth-q.y>.08f && depth-q.y<6.f;
    };
    for (auto cut:g.cuts) for (auto start:adj[cut]) {
        if (start>=adj.size() || mark[start]) continue;
        std::array<unsigned,12> group{start};
        mark[start]=2;
        unsigned n=1,rim=0,open=0;
        bool closed=true;
        for (unsigned h=0;h<n && closed;++h) {
            for (auto j:adj[group[h]]) {
                if (j==~0u) {++open;continue;}
                if (j>=adj.size()) {closed=false;break;}
                if (mark[j]==1) {++rim;continue;}
                if (mark[j]==2) continue;
                if (mark[j] || n==group.size()) {closed=false;break;}
                mark[j]=2;
                group[n++]=j;
            }
        }
        for (unsigned k=0;k<n;++k) mark[group[k]]=3;
        if (!closed || rim<2 || open>(n==1 ? 1u : 0u)) continue;
        for (unsigned k=0;k<n && closed;++k) closed=exposed(group[k]);
        if (!budget) return;
        if (!closed) continue;
        for (unsigned k=0;k<n;++k) {
            const auto* t=src.indices.data()+3*group[k];
            const auto& a=src.points[t[0]];
            pass.crossings[a.shape].push_back(dcp::fits::triangle(
                a.vertex,src.points[t[1]].vertex,src.points[t[2]].vertex));
        }
    }
}

void turnNormals(Grid& g,FaceContact& pass,const ClothMesh& mesh,const std::vector<std::uint32_t>* patches) {
    auto& turn=pass.drawTurn;
    turn.clear();
    const size_t count=g.cloth.size();
    const auto& weld=pass.drawWeld;
    if (pass.drawShift.size()!=count || g.before.size()!=count || weld.size()!=count) return;
    auto usable=[](const V3& q) { return finite(q) && std::abs(q.x)<1e5f && std::abs(q.y)<1e5f && std::abs(q.z)<1e5f; };

    auto& state=g.usable;
    state.resize(count);
    bool anyMoved=false;
    for (size_t i=0;i<count;++i) {
        const auto &a=g.before[i],&b=g.cloth[i];
        const bool ok=usable(a) && usable(b);
        const bool moved=ok && (a.x!=b.x || a.y!=b.y || a.z!=b.z);
        state[i]=moved ? 2 : ok ? 1 : 0;
        anyMoved|=moved;
    }
    if (!anyMoved) return;
    auto lists=[&](auto&& run) {
        run(mesh.collarIndices);
        run(mesh.contactIndices);
        if (patches) run(*patches);
    };
    auto face=[](const std::vector<V3>& p,const std::uint32_t* t) {
        return cross(p[t[1]]-p[t[0]],p[t[2]]-p[t[0]]);
    };

    auto& root=pass.turnRoot;
    auto& side=pass.turnSide;
    if (root.size()!=count || side.size()!=count) {
        root.resize(count);
        for (size_t i=0;i<count;++i) {
            unsigned r=unsigned(i);
            for (int hop=0;hop<8 && weld[r]!=r && weld[r]<count;++hop) r=weld[r];
            root[i]=r;
        }
        auto& rest=g.turnFrom;
        mesh.reconstructShape(0,mesh.restPos,mesh.restNormal,rest,g.drawNormals,g.drawTangents);
        auto& own=g.own;
        own.assign(count,V3{});
        if (rest.size()==count) lists([&](const std::vector<std::uint32_t>& ids) {
            for (size_t k=0;k+2<ids.size();k+=3) {
                const auto* t=ids.data()+k;
                if (t[0]>=count || t[1]>=count || t[2]>=count) continue;
                const V3 n=face(rest,t);
                for (int j=0;j<3;++j) own[t[j]]+=n;
            }
        });
        side.resize(count);
        for (size_t i=0;i<count;++i) side[i]=dot(own[i],own[root[i]])<0 ? -1.f : 1.f;
    }
    auto& from=g.turnFrom;
    auto& to=g.turnTo;
    from.assign(count,V3{});
    to.assign(count,V3{});
    lists([&](const std::vector<std::uint32_t>& ids) {
        for (size_t k=0;k+2<ids.size();k+=3) {
            const auto* t=ids.data()+k;
            if (t[0]>=count || t[1]>=count || t[2]>=count) continue;
            const auto s0=state[t[0]],s1=state[t[1]],s2=state[t[2]];
            if (!s0 || !s1 || !s2) continue;
            const V3 a=face(g.before,t),b=(s0|s1|s2)&2 ? face(g.cloth,t) : a;
            for (int j=0;j<3;++j) {
                const auto i=t[j],r=root[i];
                from[r]+=a*side[i];
                to[r]+=b*side[i];
            }
        }
    });
    bool any=false;
    turn.resize(count);
    for (size_t i=0;i<count;++i) {
        if (root[i]!=i) continue;
        turn[i]=TurnBetween(from[i],to[i]);
        any|=turn[i].w<.99999f;
    }
    if (!any) { turn.clear(); return; }
    for (size_t i=0;i<count;++i) if (root[i]!=i) turn[i]=turn[root[i]];
}

void finishDraw(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
                   const M34& inv,const MaskPose& draw,StepStats& stats,float dt,const SimParams& p) {
    if (mesh.shapes.empty()) return;
    const auto& bindings=mesh.shapes[0].verts;
    if (bindings.size()!=draw.weights.size() || (draw.skin && draw.skin->size()!=bindings.size())) return;

    if (mesh.layerPairs.empty() && std::all_of(bindings.begin(),bindings.end(),
            [](const auto& b) {return b.tri==RenderBinding::kDirect;})) {
        g.cloth.resize(bindings.size());
        for (size_t i=0;i<bindings.size();++i) g.cloth[i]=pass.pos[bindings[i].p0];
    } else {
        mesh.reconstructShape(0,pass.pos,pass.normal,g.cloth,g.drawNormals,g.drawTangents);

        pass.drawPos=g.cloth;
        pass.drawNrm.swap(g.drawNormals);
        pass.drawTan.swap(g.drawTangents);
        pass.drawFresh=true;
    }

    for (size_t i=0;i<bindings.size();++i) {
        if (bindings[i].freeWeight>0) continue;
        const V3 bind=draw.skin ? (*draw.skin)[i] : pass.refToSkin.point(g.cloth[i]);
        const auto& weights=draw.weights[i];
        V3 q{};
        float sum=0;
        for(int k=0;k<4;++k) {
            const auto b=weights.bone[k];
            const auto w=weights.w[k];
            if (w>0 && in.boneMats && b<in.boneMatCount) {
                q+=inv.point(in.boneMats[b].point(bind))*w;
                sum+=w;
            }
        }
        g.cloth[i]=sum>.95f ? q/sum : V3{0,0,1e6f};
    }
    if (draw.guardBack && p.faceContacts && (in.armour || draw.inner)) {
        g.before=g.cloth;
        clearBack(g,pass,mesh,in,inv,draw,dt,stats,p.steadyShoulders);
        turnNormals(g,pass,mesh,draw.patches);
    } else {
        pass.previousFit.clear();
        pass.poseSamples.clear();
        pass.warmStart.clear();
        pass.shoulderRest.clear();

    }
    if (draw.capture) {
        draw.capture->points=g.cloth;
        draw.capture->mesh=&mesh;
        draw.capture->patches=draw.patches;
    }
    if (draw.neck) {
        const face_contact::Neck neck(inv.point(in.shellBones[4].trans()),inv.point(in.shellBones[5].trans()));
        pass.neckState.resize(mesh.collarIndices.size()/3+mesh.contactIndices.size()/3+
                              (draw.patches ? draw.patches->size()/3 : 0));
        size_t j=0;
        auto check=[&](const auto& ids) {
            for(size_t i=0;i+2<ids.size();i+=3,++j) {
                const auto* t=&ids[i];
                const Triangle tri{{g.cloth[t[0]],g.cloth[t[1]],g.cloth[t[2]]}};
                const Bounds b(tri);
                auto& hidden=pass.neckState[j];
                hidden=b.hi.z>6 && b.lo.z<49 && b.hi.z<60 && b.lo.x<19 && b.hi.x> -19 &&
                       b.hi.y> -15 && b.lo.y<23 && len2(b.hi-b.lo)<900.f && neck.inside(tri,hidden!=0);
                if (hidden) pass.neckHits.push_back(dcp::fits::triangle(t[0],t[1],t[2]));
            }
        };
        check(mesh.collarIndices);
        check(mesh.contactIndices);
        if (draw.patches) check(*draw.patches);
        auto& keys=pass.neckHits;
        std::sort(keys.begin(),keys.end());
        keys.erase(std::unique(keys.begin(),keys.end()),keys.end());
    } else pass.neckState.clear();
    const bool mask=p.hideClippingArmor && draw.maskArmor && in.armour;
    if (in.armour && (!in.armour->peltIndices.empty() || !in.armour->skirtIndices.empty())) {
        if (mask && !in.armour->peltIndices.empty()) g.pelts.mask(mesh,g.cloth,*in.armour,g.verts,pass.lastPelt,pass.crossings,stats,draw.patches);
        pass.lastPelt=g.verts;
    } else pass.lastPelt.clear();
    if (!mask) return;
    g.cuts.clear();
    const bool dense=g.faces.size()>20000;
    int visits=dense ? 2400000 : 1200000,pairs=dense ? 150000 : 80000;
    auto scan=[&](const auto& indices) {
        for (size_t i=0;i+2<indices.size() && visits>0 && pairs>0;i+=3) {
            const auto* t=indices.data()+i;
            Triangle cloth{{g.cloth[t[0]],g.cloth[t[1]],g.cloth[t[2]]}};
            if (!finite(cloth.p[0]) || !finite(cloth.p[1]) || !finite(cloth.p[2])) continue;
            const Bounds b(cloth);
            if (b.lo.z>44 || b.hi.z< -95 || b.hi.y< -65 || len2(b.hi-b.lo)>2500.f) continue;
            const Box query(b.lo,b.hi);
            auto test=[&](unsigned index) {
                if (visits<=0 || pairs<=0) return false;
                --visits;
                auto& f=g.faces[index];
                if (f.masked) return true;
                if (!f.box.overlaps(query)) return true;
                const auto& surface=*in.armour;
                const auto& ids=f.skirt ? surface.skirtIndices : surface.indices;
                const auto* key=ids.data()+f.source;
                const auto& x=surface.points[key[0]];
                if (!x.shape) { f.masked=true; return true; }
                --pairs;
                if (!face_contact::crosses(cloth,f.tri)) return true;
                const auto& y=surface.points[key[1]];
                const auto& z=surface.points[key[2]];
                if (x.shape==y.shape && y.shape==z.shape) {
                    pass.crossings[x.shape].push_back(dcp::fits::triangle(x.vertex,y.vertex,z.vertex));
                    if (!f.skirt) g.cuts.push_back(f.source/3);
                }
                f.masked=true;
                return true;
            };
            g.skirts.visit(b.lo,b.hi,test);
            g.armour.visit(b.lo,b.hi,test);
        }
    };
    scan(mesh.collarIndices);
    scan(mesh.contactIndices);
    if (draw.patches) scan(*draw.patches);
    maskIslands(g,pass,mesh,in,draw);
    for (auto& entry:pass.crossings) {
        auto& list=entry.second;
        std::sort(list.begin(),list.end());
        list.erase(std::unique(list.begin(),list.end()),list.end());
    }
    stats.faceBudgetHit|=visits<=0 || pairs<=0 || g.faces.size()>=Grid::limit;
}
}

void FaceContact::restGear(const FrameInput& in, const SimParams& p, StepStats& stats) const {
    M34 inv;
    if (gearRests.empty() || !invertAffine(in.spine2World,inv)) return;
    const float scale=uniformScale(inv);
    const auto n=std::min<std::size_t>(stats.clearanceCount,gears.size());
    for (std::size_t k=0;k<n;++k) {
        float room=-1e9f,in0,out0,gw;
        for (const auto& q:gearRests)
            if (gearInnerY(gears[k],q,0.f,3.f*scale,in0,out0,gw) && gw>=.3f) room=std::max(room,in0-q.y+kGearGap*scale);
        auto& need=stats.clearances[k].neededOutward;
        if (room>-1e8f) need=std::max(need,std::min(room/scale,p.gearMaxOffset));
    }
}

void FaceContact::solve(const ClothMesh& mesh, const FrameInput& in, const SimParams& p, float dt, StepStats& stats, const MaskPose* draw) {
    drawFresh=false;
    crossings.clear();
    drawShift.clear();
    drawTurn.clear();
    neckHits.clear();
    if ((!in.hasShell && !(draw && (draw->capture || draw->inner))) ||
        (draw && !draw->neck && !draw->guardBack && !p.hideClippingArmor)) draw=nullptr;
    if (!draw) resetDraw();
    active=collarActive=false;
    M34 inv;
    if ((!p.faceContacts && !draw) || (!in.armour && !in.hipGearCount && !draw) || !invertAffine(in.spine2World,inv)) {
        clear();
        return;
    }
    const float scale=uniformScale(inv);
    const auto id=in.shell ? in.shell->id() : 0u;
    if (id!=shellId || lift.size()!=pos.size()) {
        resetDraw();
        collarOffset.clear();
        drape.clear(); reuseTime=1.f; tuck[0]=tuck[1]=0;
        shellId=id;
        lift.assign(pos.size(),0.f);
    }
    need.assign(pos.size(),0.f);
    thread_local Grid grid;
    const bool projected=draw && draw->guardBack && p.faceContacts && in.armour;
    const bool mapsOnly=projected && !(p.hideClippingArmor && draw->maskArmor);
    grid.fill(in,inv,std::min(p.gearMargin,.65f)*scale,mapsOnly);
    stats.surfaceFaces=std::uint32_t(grid.faces.size()+(mapsOnly ? (in.armour->indices.size()+in.armour->skirtIndices.size())/3 : 0)+(in.armour && in.hasShell ? in.armour->peltIndices.size()/3 : 0));
    if (!p.faceContacts) {
        std::fill(lift.begin(),lift.end(),0.f); collarOffset.clear(); reuseTime=1.f;
        finishDraw(grid,*this,mesh,in,inv,*draw,stats,dt,p);
        return;
    }

    const bool collar=posePins(grid,*this,mesh,in,inv);
    if (!collar) { collarOffset.clear(); drape.clear(); }
    else {
        collarOffset.resize(pos.size());
        grid.request.assign(pos.size(),0.f);
    }
    const bool draping=collar && in.shell && !mesh.collarEdges.empty();

    const float slack=.1f*scale;
    auto still=[&]() {
        if (!draping || reuseTime+dt>.05f || lastAvoid!=p.avoidShoulderSpikes ||
            lastArmour.size()!=grid.verts.size() || lastPins.size()!=livePin.size() ||
            lastFit.size()!=livePin.size() || lastDirections.size()!=livePin.size() ||
            lastRequest.size()!=livePin.size()) return false;
        for (std::size_t i=0;i<grid.verts.size();++i)
            if ((grid.verts[i].z>0 || lastArmour[i].z>0) && len2(grid.verts[i]-lastArmour[i])>slack*slack) return false;
        for (std::size_t i=0;i<livePin.size();++i)
            if ((mesh.freeWeight[i]==0 || mesh.restPos[i].z>0) && len2(livePin[i]-lastPins[i])>slack*slack) return false;
        return true;
    };
    const bool reuse=still();
    bool exhausted=false;
    if (!draping) reuseTime=1.f;
    else if (reuse) {
        reuseTime+=std::max(.001f,dt);
        grid.direction=lastDirections;
        grid.request=lastRequest;
        for (std::size_t i=0;i<pos.size();++i) {
            const V3 delta=lastFit[i]-lastPins[i];
            if (len2(delta)<1e-10f) continue;
            const V3 off=mesh.freeWeight[i]>0 ? delta : grid.unskin[i].mul(delta);
            if (!finite(off) || len2(off)>4.f*len2(delta)) continue;
            pos[i]+=off; livePin[i]+=delta;
            collarActive=active=true;
        }
    } else {
        lastArmour=grid.verts; lastPins=livePin;
        lastAvoid=p.avoidShoulderSpikes;
        exhausted=settle(grid,*this,mesh,in,inv,scale,dt,p.avoidShoulderSpikes,projected,stats);
        lastFit=livePin;
        lastDirections=grid.direction;
    }
    const auto& posed=collar ? livePin : pos;
    const auto& binds=mesh.shapes[0].verts;

    if (!projected || in.hipGearCount) grid.cloth.resize(binds.size());
    if (!projected || in.hipGearCount) for (std::size_t i=0; i<binds.size(); ++i) {
        const auto& b=binds[i];
        if (b.tri==RenderBinding::kDirect) grid.cloth[i]=posed[b.p0];
        else {
            const auto* t=mesh.tris.data()+3*b.tri;
            const auto n=unitOr(normal[t[0]]*b.w0+normal[t[1]]*b.w1+normal[t[2]]*b.w2,back);
            grid.cloth[i]=posed[t[0]]*b.w0+posed[t[1]]*b.w1+posed[t[2]]*b.w2+n*b.normalOff;
        }
    }

    int armourBudget=40000, beltBudget=12000, collarBudget=45000, skirtBudget=26000;
    auto scan=[&](const auto& indices,bool pinned,bool belt,int& budget,bool skirt=false) {
        const auto& index=belt ? grid.belts : skirt ? grid.skirts : grid.armour;
        if (!index.words) return;
        int visits=800000;
        const float gap=(pinned ? (draping ? .48f : .55f) : skirt ? .65f : belt ? .12f : std::min(.30f,p.bodyMargin))*scale;
        const float baseLimit=(pinned ? 5.5f : skirt ? 12.f : belt ? 13.f : 1.6f)*scale;
        for (std::size_t i=0; i+2<indices.size() && budget>0 && visits>0; i+=3) {
            const auto* t=indices.data()+i;
            Triangle cloth{{grid.cloth[t[0]],grid.cloth[t[1]],grid.cloth[t[2]]}};
            if (!finite(cloth.p[0]) || !finite(cloth.p[1]) || !finite(cloth.p[2])) continue;
            const Bounds box(cloth);
            if (box.hi.y< -70 || len2(box.hi-box.lo)>2500.f) continue;
            if (skirt && (box.lo.z>0 || box.lo.y>1.f)) continue;
            if (pinned ? (box.hi.z< -8 || box.lo.z>35) : box.lo.y>(belt ? 3.f : 0.f)) continue;
            V3 dir=pinned ? outward((cloth.p[0]+cloth.p[1]+cloth.p[2])/3.f) : back;
            if (pinned && draping) {
                V3 avg{};
                for (int k=0;k<3;++k) {
                    const auto& b=binds[t[k]];
                    avg+=b.tri==RenderBinding::kDirect ? grid.direction[b.p0] : dir;
                }
                dir=unitOr(avg,dir);
            }
            const bool gathered=pinned && draping && dir.y<-.7f && tuck[box.lo.x+box.hi.x>0]>1.f;
            const float limit=gathered ? 10.f*scale : baseLimit;
            const V3 lo=box.lo+vmin(dir*limit,dir*(-gap));
            const V3 hi=box.hi+vmax(dir*limit,dir*(-gap));
            const Prism prism(cloth,dir,gap);
            const face_contact::LiftQuery queryLift(cloth,dir);
            float amount=0;
            V3 upper=hi;
            if (!pinned) upper.y=std::min(upper.y,5.f);
            const Box query(lo,upper);
            index.visit(lo,hi,[&](unsigned ix) {
                if (budget<=0 || visits<=0 || amount>=limit) return false;
                --visits;
                const auto& f=grid.faces[ix];
                if (!f.box.overlaps(query)) return true;
                if (!prism.possible(f.tri)) return true;
                --budget;
                const float distance=queryLift.lift(f.tri,gap);
                if (distance>limit) ++stats.faceCapped;
                amount=std::max(amount,std::min(distance,limit));
                return true;
            });
            if (amount<=0) continue;
            if (pinned) ++stats.collarHits;
            else if (skirt) ++stats.skirtHits;
            else if (belt) ++stats.beltHits;
            else ++stats.armourHits;
            auto raise=[&](unsigned k) {
                if (pinned) grid.request[k]=std::max(grid.request[k],amount);
                else if (mesh.freeWeight[k]>0) need[k]=std::max(need[k],amount);
            };
            for (int j=0;j<3;++j) {
                const auto& b=binds[t[j]];
                if (b.tri==RenderBinding::kDirect) raise(b.p0);
                else {
                    const auto* tri=mesh.tris.data()+3*b.tri;
                    if (b.w0>.001f) raise(tri[0]);
                    if (b.w1>.001f) raise(tri[1]);
                    if (b.w2>.001f) raise(tri[2]);
                }
            }
        }
        exhausted|=visits<=0 || budget<=0;
    };
    if (in.hipGearCount) scan(mesh.contactIndices,false,true,beltBudget);
    if (!projected && in.armour && in.hasShell && !in.armour->skirtIndices.empty())
        scan(mesh.contactIndices,false,false,skirtBudget,true);
    if (!projected && in.armour && in.hasShell) scan(mesh.contactIndices,false,false,armourBudget);
    if (!projected && collar && !reuse) scan(mesh.collarIndices,true,false,collarBudget);
    if (draping && !reuse) {
        lastRequest=grid.request;
        reuseTime=exhausted ? 1.f : 0.f;
    }
    stats.faceBudgetHit=exhausted || grid.faces.size()>=Grid::limit;

    if (stats.beltHits || stats.skirtHits) {
        for (int pass=0;pass<3;++pass) {
            bool changed=false;
            for (const auto& e:mesh.structEdges) {
                if (mesh.freeWeight[e.a]<=0 || mesh.freeWeight[e.b]<=0) continue;
                const float step=.65f*e.restLen;
                if (need[e.a]>need[e.b]+step && need[e.a]>1.6f*scale) {
                    need[e.b]=need[e.a]-step;
                    changed=true;
                } else if (need[e.b]>need[e.a]+step && need[e.b]>1.6f*scale) {
                    need[e.a]=need[e.b]-step;
                    changed=true;
                }
            }
            if (!changed) break;
        }
    }
    const float decay=std::exp(-std::clamp(dt,.001f,.08f)/.040f);
    for(std::size_t i=0;i<pos.size();++i) {
        lift[i]=std::max(need[i],lift[i]*decay);
        if (lift[i]<.001f) {lift[i]=0; continue;}
        active=true;
        pos[i].y-=lift[i];
    }
    if (collar) {
        auto& req=grid.request;
        if (stats.collarHits || reuse) for (int pass=0;pass<2;++pass) {
            for (const auto& e:mesh.collarEdges) {
                const float step=.55f*e.restLen;
                req[e.a]=std::max(req[e.a],req[e.b]-step);
                req[e.b]=std::max(req[e.b],req[e.a]-step);
            }
        }
        for (std::size_t i=0;i<pos.size();++i) {
            auto& d=collarOffset[i];
            if (livePin[i].z>1e5f) { livePin[i]=pos[i]; d={}; continue; }
            const float amount=std::max(req[i],len(d)*decay);
            if (amount<.001f) { d={}; continue; }
            d=(draping ? grid.direction[i] : outward(livePin[i]))*amount;

            V3 offset=d;
            if (mesh.freeWeight[i]>0) {
                if (offset.y<0) offset.y=std::min(0.f,offset.y+lift[i]);
            } else offset=grid.unskin[i].mul(d);
            if (!finite(offset) || len2(offset)>4.f*amount*amount) { d={}; continue; }
            pos[i]+=offset;
            livePin[i]+=d;
            collarActive=active=true;
        }
    }
    if (active) mesh.computeProxyNormals(pos,normal);
    if (draw) finishDraw(grid,*this,mesh,in,inv,*draw,stats,dt,p);
}
}
