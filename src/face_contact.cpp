// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "face_contact.h"
#include "gear_fit.h"
#include "manual_fit.h"
#include "cloak_face_contact.h"
#include <array>
#include <bit>
#include <cstring>
#include <emmintrin.h>
#include <unordered_map>

namespace dc {
void ArmourRuns::cut(const ArmourSurface& src) {
    const auto& points=src.points;
    const auto faces=src.indices.size()/3;
    face.assign(faces,0);
    order.clear(); begin.clear(); corners.clear(); spots.clear(); all.clear();
    std::vector<V3> mid(faces);
    std::vector<unsigned> bone(faces);
    for (unsigned f=0;f<faces;++f) {
        const auto* t=src.indices.data()+3*f;
        if (t[0]>=points.size() || t[1]>=points.size() || t[2]>=points.size()) continue;
        const V3 a=points[t[0]].skin,b=points[t[1]].skin,c=points[t[2]].skin;
        if (const V3 q=(a+b+c)/3.f; finite(q)) mid[f]=q;
        const auto& s=points[t[0]].weights;
        bone[f]=s.bone[std::max_element(s.w,s.w+4)-s.w];
        const float x[3]={std::abs(a.x),std::abs(b.x),std::abs(c.x)};
        if (x[0]>19.f && x[1]>19.f && x[2]>19.f) face[f]|=kBeside;
        if (x[0]>14.f || x[1]>14.f || x[2]>14.f) face[f]|=kLimb;
        order.push_back(f);
    }
    std::stable_sort(order.begin(),order.end(),[&](unsigned a,unsigned b) { return bone[a]<bone[b]; });
    auto halve=[&](auto& self,unsigned from,unsigned to)->void {
        if (to-from<=size) { begin.push_back(from); return; }
        V3 lo=mid[order[from]],hi=lo;
        for (unsigned k=from;k<to;++k) { lo=vmin(lo,mid[order[k]]); hi=vmax(hi,mid[order[k]]); }
        const V3 side=hi-lo;
        const auto axis=side.x>=side.y && side.x>=side.z ? &V3::x : side.y>=side.z ? &V3::y : &V3::z;
        const unsigned half=from+((to-from)/2+size-1)/size*size;
        std::nth_element(order.begin()+from,order.begin()+half,order.begin()+to,[&](unsigned a,unsigned b) { return mid[a].*axis<mid[b].*axis; });
        self(self,from,half);
        self(self,half,to);
    };
    for (unsigned from=0,to=0;from<order.size();from=to) {
        while (to<order.size() && bone[order[to]]==bone[order[from]]) ++to;
        halve(halve,from,to);
    }
    begin.push_back(unsigned(order.size()));
    first.assign(1,0u);
    for (size_t r=0;r+1<begin.size();++r) {
        unsigned char shared=255;
        for (unsigned k=begin[r];k<begin[r+1];++k) {
            shared&=face[order[k]];
            corners.insert(corners.end(),src.indices.begin()+3*order[k],src.indices.begin()+3*order[k]+3);
        }
        std::sort(corners.begin()+first.back(),corners.end());
        corners.erase(std::unique(corners.begin()+first.back(),corners.end()),corners.end());
        for (unsigned k=begin[r];k<begin[r+1];++k) {
            Spot s{{},face[order[k]]};
            for (int j=0;j<3;++j) s.at[j]=static_cast<unsigned char>(std::lower_bound(corners.begin()+first.back(),corners.end(),src.indices[3*order[k]+j])-corners.begin()-first.back());
            spots.push_back(s);
        }
        first.push_back(unsigned(corners.size()));
        all.push_back(shared);
    }
    auto bones=[&](unsigned v) {
        std::array<std::uint16_t,4> b;
        for (int k=0;k<4;++k) b[k]=points[v].weights.w[k]>0 ? points[v].weights.bone[k] : kNone;
        return b;
    };
    vertices.resize(points.size());
    for (unsigned v=0;v<vertices.size();++v) vertices[v]=v;
    std::sort(vertices.begin(),vertices.end(),[&](unsigned a,unsigned b) { const auto x=bones(a),y=bones(b); return x==y ? a<b : x<y; });
    hung.clear();
    for (unsigned k=0;k<vertices.size();++k) if (const auto b=bones(vertices[k]); hung.empty() || hung.back().bone!=b) hung.push_back({b,k});
    hung.push_back({{kNone,kNone,kNone,kNone},unsigned(vertices.size())});
    place.clear(); share.clear();
    if (points.size()>=kLarge) for (size_t j=0;j+1<hung.size();++j) {
        const auto from=share.size();
        bool whole=true;
        for (unsigned k=hung[j].begin;k<hung[j+1].begin;++k) {
            const auto& p=points[vertices[k]];
            float w[4]{},sum=0;
            int n=0;
            for (int b=0;b<4;++b) if (p.weights.w[b]>0) { sum+=p.weights.w[b]; w[n++]=p.weights.w[b]; }
            whole=whole && n==1 && sum==1.f;
            place.push_back(_mm_set_ps(sum,p.skin.z,p.skin.y,p.skin.x));
            share.push_back(_mm_loadu_ps(w));
        }
        if (whole) share.resize(from);
        else hung[j].share=unsigned(from);
    }
}

void ArmourSurface::findShoulderFeatures(const std::vector<V3>& bind) {
    tips[0].clear(); tips[1].clear(); hood=false;
    runs.cut(*this);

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
    shoulder.clear();
    for (auto& p:pad) p={};
    if (bind.size()!=points.size()) return;
    struct Fan { V3 axis{}; float longest=0; unsigned count=0, index=0; };
    std::unordered_map<std::uint64_t,Fan> fans;
    unsigned high[2]{};
    auto key=[](V3 q) {
        auto enc=[](float v){return std::uint64_t(std::lround(v*50.f)+4096);};
        return enc(q.x)|(enc(q.y)<<14)|(enc(q.z)<<28);
    };

    shoulder.assign(bind.size(),0);
    if (!bind.empty() && bind.size()<300000 && !indices.empty()) {
        std::vector<unsigned> group(bind.size());
        for (unsigned i=0;i<bind.size();++i) group[i]=i;
        auto root=[&](unsigned i) {
            while (group[i]!=i) { group[i]=group[group[i]]; i=group[i]; }
            return i;
        };
        const auto join=[&](unsigned i,unsigned j) {
            i=root(i); j=root(j);
            if (i!=j) group[std::max(i,j)]=std::min(i,j);
        };
        struct Seam {
            std::uint64_t position;
            std::uintptr_t shape;
            bool operator==(const Seam&) const = default;
        };
        struct Hash {
            size_t operator()(const Seam& s) const { return std::hash<std::uint64_t>{}(s.position ^ (s.shape*0x9e3779b97f4a7c15ull)); }
        };
        std::unordered_map<Seam,unsigned,Hash> seams;
        for (unsigned i=0;i<bind.size();++i) {
            const auto q=bind[i];
            if (!finite(q) || q.z<2 || q.z>44 || std::abs(q.x)>45 || std::abs(q.y)>30) continue;
            const auto [it,fresh]=seams.try_emplace(Seam{key(q),points[i].shape},i);
            if (!fresh) join(i,it->second);
        }
        for (std::size_t j=0;j+2<indices.size();j+=3) {
            const auto a=indices[j],b=indices[j+1],c=indices[j+2];
            if (a>=bind.size() || b>=bind.size() || c>=bind.size()) continue;
            join(a,b); join(b,c);
        }
        struct Piece { V3 low{1e5f,1e5f,1e5f},high{-1e5f,-1e5f,-1e5f}; unsigned n=0; };
        std::unordered_map<unsigned,Piece> parts;
        for (unsigned i=0;i<bind.size();++i) {
            const auto q=bind[i];
            if (!finite(q)) continue;
            auto& c=parts[root(i)];
            c.low=vmin(q,c.low); c.high=vmax(q,c.high); ++c.n;
        }
        for (auto& [v,c]:parts) {
            const float outer=std::max(-c.low.x,c.high.x),inner=std::max(c.low.x,-c.high.x);
            if (c.n<12 || inner<1.2f || inner>20.f || outer<12.f || outer-inner<5.f ||
                c.high.z<19.f || c.high.z-c.low.z<4.f || c.high.y-c.low.y<10.f ||
                c.low.y>1.f || c.high.y<1.f || c.low.z<2.f || c.high.z>44.f || outer>45.f) continue;
            const unsigned side=c.high.x>0;
            auto& p=pad[side];
            p.outer=std::max(p.outer,outer);
            p.inner=std::min(p.inner,inner);
            shoulder[v]=static_cast<unsigned char>(1+side);
        }
        for (unsigned i=0;i<bind.size();++i) shoulder[i]=shoulder[root(i)];

        struct Crest {
            float high=0.f,wide=0.f,front=0.f,rear=0.f;
            unsigned count=0;
        };
        Crest crest[2]{};
        for (const auto& q:bind) {
            const unsigned side=q.x>0;
            if (pad[side].outer || !finite(q)) continue;
            const float x=std::abs(q.x);
            if (x<17.5f || x>33.f || q.z<13.f || q.z>40.f || std::abs(q.y)>17.f) continue;
            auto& c=crest[side];
            c.high=std::max(c.high,q.z);
            if (q.z>=16.f) c.wide=std::max(c.wide,x);
            c.front=std::max(c.front,q.y);
            c.rear=std::max(c.rear,-q.y);
            ++c.count;
        }
        for (unsigned side=0;side<2;++side) {
            const auto& c=crest[side];
            if (c.count<8 || c.front<1.f || c.rear<1.f || c.front+c.rear<6.5f ||
                (c.high<21.25f && c.wide<21.25f) || c.wide<18.f) continue;
            pad[side]={std::clamp(c.wide*.54f,10.5f,14.f),c.wide};
            for (unsigned i=0;i<bind.size();++i) {
                const auto q=bind[i];
                if ((q.x>0)==side && std::abs(q.x)>9.5f && std::abs(q.x)<36.f &&
                    q.z>6.f && q.z<41.f && std::abs(q.y)<20.f)
                    shoulder[i]=static_cast<unsigned char>(1+side);
            }
        }
    }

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
constexpr float kLandSpeed = 60.f;
constexpr float kHoodReach = 4.5f;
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

inline __m128 fetch(const V3& p) { return _mm_movelh_ps(_mm_loadl_pi(_mm_setzero_ps(),reinterpret_cast<const __m64*>(&p.x)),_mm_load_ss(&p.z)); }
inline void put(V3& p,__m128 q) { _mm_storel_pi(reinterpret_cast<__m64*>(&p.x),q); _mm_store_ss(&p.z,_mm_movehl_ps(q,q)); }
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
    __m128 point(__m128 p) const {
        const auto xy=_mm_add_ps(_mm_mul_ps(x,_mm_shuffle_ps(p,p,_MM_SHUFFLE(0,0,0,0))),_mm_mul_ps(y,_mm_shuffle_ps(p,p,_MM_SHUFFLE(1,1,1,1))));
        return _mm_add_ps(_mm_add_ps(xy,_mm_mul_ps(z,_mm_shuffle_ps(p,p,_MM_SHUFFLE(2,2,2,2)))),t);
    }
};

struct PinPose {
    std::vector<SkinTransform> bones;
    SkinTransform home;
    void load(const FrameInput& in,const M34& inv) {
        bones.resize(in.boneMats ? in.boneMatCount : 0);
        for (size_t k=0;k<bones.size();++k) bones[k].load(in.boneMats[k]);
        home.load(inv);
    }

    V3 at(const BoneSkin4& s,V3 bind,float& sum) const {
        auto q=_mm_setzero_ps();
        sum=0;
        for (int k=0;k<4;++k) if (s.w[k]>0 && s.bone[k]<bones.size()) {
            q=_mm_add_ps(q,_mm_mul_ps(home.point(bones[s.bone[k]].point(bind)),_mm_set1_ps(s.w[k])));
            sum+=s.w[k];
        }
        q=_mm_div_ps(q,_mm_set1_ps(sum));
        V3 r;
        std::memcpy(&r,&q,sizeof(V3));
        return r;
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

    static void stamp(__m128 a,__m128 b,__m128 c,__m128 lo,__m128 hi,float* map) {
        const auto span=_mm_add_ps(_mm_shuffle_ps(lo,hi,_MM_SHUFFLE(2,0,2,0)),_mm_set_ps(below,halfX,below,halfX));
        if (_mm_movemask_ps(_mm_or_ps(_mm_cmplt_ps(span,_mm_set_ps(0,0,-1e30f,-1e30f)),_mm_cmpge_ps(span,_mm_set_ps(1e30f,1e30f,below+above,columns))))) return;
        alignas(16) int at[4];
        _mm_store_si128(reinterpret_cast<__m128i*>(at),_mm_cvttps_epi32(_mm_min_ps(_mm_max_ps(span,_mm_setzero_ps()),_mm_set_ps(below+above-1,columns-1,1e6f,1e6f))));
        const int firstX=at[0],firstZ=at[1],lastX=at[2],lastZ=at[3];
        const auto sign=_mm_set1_ps(-0.f);
        const auto peak=_mm_xor_ps(_mm_shuffle_ps(lo,lo,_MM_SHUFFLE(1,1,1,1)),sign);
        float* const top=map+firstZ*columns+firstX;
        if (firstX==lastX && firstZ==lastZ) {
            _mm_store_ss(top,_mm_max_ss(peak,_mm_load_ss(top)));
            return;
        }

        if (lastX-firstX<4) {
            auto tile=_mm_loadu_ps(top);
            for (int row=1;row<=lastZ-firstZ;++row) tile=_mm_min_ps(tile,_mm_loadu_ps(top+row*columns));
            if (!(_mm_movemask_ps(_mm_cmplt_ps(tile,peak))&((2<<(lastX-firstX))-1))) return;
        }
        const auto u=_mm_sub_ps(b,a),v=_mm_sub_ps(c,a),w=_mm_sub_ps(v,u);
        const auto n=_mm_sub_ps(_mm_mul_ps(_mm_shuffle_ps(u,u,_MM_SHUFFLE(3,0,2,1)),_mm_shuffle_ps(v,v,_MM_SHUFFLE(3,1,0,2))),
                                _mm_mul_ps(_mm_shuffle_ps(u,u,_MM_SHUFFLE(3,1,0,2)),_mm_shuffle_ps(v,v,_MM_SHUFFLE(3,0,2,1))));
        const auto ny=_mm_shuffle_ps(n,n,_MM_SHUFFLE(1,1,1,1));
        const float depth=_mm_cvtss_f32(ny);
        const bool flat=!(std::abs(depth)>1e-5f);
        const auto g=_mm_mul_ps(n,_mm_set1_ps(flat ? 0.f : 1.f/depth));

        const auto uw=_mm_unpacklo_ps(u,w),vg=_mm_unpacklo_ps(v,g);
        const auto across=_mm_movelh_ps(uw,vg),along=_mm_movelh_ps(_mm_unpackhi_ps(u,w),_mm_unpackhi_ps(v,g));
        const auto lane3=_mm_castsi128_ps(_mm_set_epi32(-1,0,0,0));
        const auto half=_mm_set1_ps(.5f);
        auto bias=_mm_and_ps(lane3,_mm_xor_ps(_mm_shuffle_ps(a,a,_MM_SHUFFLE(1,1,1,1)),sign));
        bias=_mm_add_ps(bias,_mm_mul_ps(_mm_andnot_ps(sign,across),half));
        bias=_mm_add_ps(_mm_add_ps(bias,_mm_mul_ps(_mm_andnot_ps(sign,along),half)),_mm_set_ps(.001f,.0001f,.0001f,.0001f));
        bias=_mm_add_ps(bias,_mm_and_ps(_mm_castsi128_ps(_mm_set_epi32(0,0,-1,0)),_mm_andnot_ps(sign,ny)));
        if (flat) bias=_mm_or_ps(_mm_andnot_ps(lane3,bias),_mm_and_ps(lane3,peak));
        bias=_mm_xor_ps(bias,_mm_andnot_ps(lane3,sign));

        const auto turn=_mm_andnot_ps(lane3,_mm_xor_ps(_mm_and_ps(ny,sign),_mm_set_ps(0,-0.f,0,0)));
        const auto lean=_mm_xor_ps(across,turn),rise=_mm_xor_ps(along,turn);
        const auto slope=_mm_or_ps(_mm_andnot_ps(lane3,lean),_mm_and_ps(lane3,along));
        const auto a0=_mm_shuffle_ps(rise,rise,_MM_SHUFFLE(0,0,0,0)),a1=_mm_shuffle_ps(rise,rise,_MM_SHUFFLE(1,1,1,1)),a2=_mm_shuffle_ps(rise,rise,_MM_SHUFFLE(2,2,2,2));
        const auto gx=_mm_shuffle_ps(across,across,_MM_SHUFFLE(3,3,3,3));
        const auto origin=_mm_sub_ps(_mm_set_ps(0,.5f-below,0,.5f-halfX),a);
        const float dx=_mm_cvtss_f32(origin),dz=_mm_cvtss_f32(_mm_movehl_ps(origin,origin));
        const auto start=_mm_add_ps(_mm_set1_ps(dx+firstX),_mm_set_ps(3,2,1,0)),last=_mm_set1_ps(dx+lastX+.25f);
        for (int row=firstZ;row<=lastZ;++row) {
            const auto intercept=_mm_add_ps(_mm_mul_ps(slope,_mm_set1_ps(row+dz)),bias);
            const auto b0=_mm_shuffle_ps(intercept,intercept,0x00),b1=_mm_shuffle_ps(intercept,intercept,0x55);
            const auto b2=_mm_shuffle_ps(intercept,intercept,0xaa),level=_mm_shuffle_ps(intercept,intercept,0xff);
            auto rx=start;
            for (int col=firstX;col<=lastX;col+=4,rx=_mm_add_ps(rx,_mm_set1_ps(4.f))) {
                auto* p=map+row*columns+col;
                const auto old=_mm_loadu_ps(p);
                auto ok=_mm_and_ps(_mm_cmple_ps(rx,last),_mm_cmpge_ps(_mm_mul_ps(rx,a0),b0));
                ok=_mm_and_ps(ok,_mm_and_ps(_mm_cmpge_ps(_mm_mul_ps(rx,a1),b1),_mm_cmpge_ps(_mm_mul_ps(rx,a2),b2)));
                const auto y=_mm_min_ps(peak,_mm_add_ps(level,_mm_mul_ps(rx,gx)));
                _mm_storeu_ps(p,_mm_max_ps(old,_mm_or_ps(_mm_and_ps(ok,y),_mm_andnot_ps(ok,old))));
            }
        }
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

    static constexpr int tile=4, tilesX=columns/tile, tilesZ=(below+above)/tile;
    template<class F> static bool eachTile(float x0,float x1,float z0,float z1,F visit) {
        x0+=halfX; x1+=halfX; z0+=below; z1+=below;
        if (!(x1>=0 && x0<columns && z1>=0 && z0<below+above)) return true;
        const int firstX=int(std::max(0.f,x0))/tile, lastX=std::min(columns-1,int(std::min(x1,1e6f)))/tile;
        const int firstZ=int(std::max(0.f,z0))/tile, lastZ=std::min(below+above-1,int(std::min(z1,1e6f)))/tile;
        for (int z=firstZ;z<=lastZ;++z) for (int x=firstX;x<=lastX;++x) if (!visit(size_t(z*tilesX+x))) return false;
        return true;
    }

    static bool hidden(const float* map,float x0,float x1,float z0,float z1,float peak) {
        x0+=halfX; x1+=halfX; z0+=below; z1+=below;
        if (!(x1-x0<1e4f && z1-z0<1e4f)) return false;
        if (x1<0 || x0>=columns || z1<0 || z0>=below+above) return true;
        const int firstX=int(std::max(0.f,x0)), lastX=std::min(columns-1,int(x1));
        const int firstZ=int(std::max(0.f,z0)), lastZ=std::min(below+above-1,int(z1));
        const auto bound=_mm_set1_ps(peak);
        const int tail=(2<<((lastX-firstX)&3))-1;
        for (int row=firstZ;row<=lastZ;++row) {
            const float* p=map+row*columns;
            int col=firstX;
            for (;col+4<=lastX;col+=4)
                if (_mm_movemask_ps(_mm_cmplt_ps(_mm_loadu_ps(p+col),bound))) return false;
            if (_mm_movemask_ps(_mm_cmplt_ps(_mm_loadu_ps(p+col),bound))&tail) return false;
        }
        return true;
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
    std::vector<float> boltRear;
    PeltGrid pelts;
    std::vector<M3> unskin;
    std::vector<float> request, target, sum, count, front, rear, top, layerRear, frontFloor;
    std::vector<float> flank, fitFrom;
    struct Ask { float push=0; unsigned char way=0,pass=0; bool upper=false,deep=false; };
    std::vector<Ask> asks;
    std::vector<V3> passFrom;
    std::vector<unsigned char> passMoved,passMark;
    std::vector<V3> direction;
    std::vector<Face> faces;
    std::vector<unsigned> cuts;
    std::vector<unsigned char> mark;
    std::vector<unsigned char> neckCode;
    std::vector<V3> verts;
    std::vector<M34> mats;
    std::vector<SkinTransform> skin;
    PinPose pins;
    std::vector<__m128> runLow,runHigh;
    std::vector<unsigned char> runLoose;
    struct Rib { unsigned i,j,k; bool open; };
    std::vector<Rib> ribs;
    std::vector<float> floors;
    std::vector<unsigned char> steady;

    void boxRuns(const ArmourRuns& runs) {
        runLow.resize(runs.count()); runHigh.resize(runs.count()); runLoose.resize(runs.count());
        for (size_t r=0;r<runs.count();++r) {
            auto lo=_mm_set1_ps(1e30f),hi=_mm_set1_ps(-1e30f),odd=_mm_setzero_ps();
            for (unsigned k=runs.first[r];k<runs.first[r+1];++k) {
                const auto q=fetch(verts[runs.corners[k]]);
                odd=_mm_or_ps(odd,_mm_cmpunord_ps(q,q));
                lo=_mm_min_ps(q,lo);
                hi=_mm_max_ps(q,hi);
            }
            runLow[r]=lo; runHigh[r]=hi;
            V3 d;
            const auto side=_mm_sub_ps(hi,lo);
            std::memcpy(&d,&side,sizeof(V3));
            runLoose[r]=_mm_movemask_ps(odd) || !(len2(d)<=1200.f);
        }
    }
    std::vector<__m128> fieldNodes;
    std::vector<V3> cloth,adjusted,drawNormals,drawTangents,baseFit;
    std::vector<V3> before,own,turnFrom,turnTo;
    std::vector<V3> hood,rideMove;
    std::vector<unsigned char> usable;
    std::vector<V3> drapeFrom,sheetNormal,sheetMove;
    std::vector<float> drapeRoom;

    struct CrestRun { __m128 low,high; std::array<unsigned char,6> cells; bool out=false,ready=false; unsigned asked=0; };
    struct alignas(16) CrestFour { float side[6][4]; };
    struct CrestFace { V3 at,u,v; };
    std::vector<CrestRun> crestRuns;
    std::vector<CrestFour> crestBoxes;
    std::vector<CrestFace> crestFaces;
    std::vector<unsigned> crestStart,crestList;
    std::vector<unsigned char> drapeTwin;
    std::vector<std::uint64_t> liveEdges;
    std::vector<unsigned> drapeNear;
    std::vector<std::pair<unsigned,unsigned>> drapePairs;
    std::vector<V3> drape,drapeDir;
    std::vector<float> drapeNeed,drapeH,drapePin;
    std::vector<V3> ride,rideNew;
    std::vector<float> rideGrip;
    std::vector<float> firm;

    void wake(const FaceContact& pass,unsigned v) {
        for (unsigned k=pass.edgeStart[v];k<pass.edgeStart[v+1];++k) liveEdges[pass.edgeAt[k]>>6]|=1ull<<(pass.edgeAt[k]&63);
    }
    template<class F> bool sweep(const FaceContact& pass,F visit) {
        bool changed=false;
        for (size_t w=0;w<liveEdges.size();++w) {
            auto left=liveEdges[w];
            liveEdges[w]=0;
            while (left) {
                const auto bit=std::countr_zero(left);
                left&=left-1;
                const size_t k=64*w+bit;
                if (!visit(k)) continue;
                changed=true;
                wake(pass,pass.drawEdges[k].a);
                wake(pass,pass.drawEdges[k].b);
                const auto later=liveEdges[w]&(~1ull<<bit);
                left|=later;
                liveEdges[w]^=later;
            }
        }
        return changed;
    }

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

    template<int bones> void pose(const ArmourRuns& runs,const SkinTransform* const* bone,unsigned begin,unsigned end,const __m128* share) {
        const auto enough=_mm_set1_ps(.95f),lost=_mm_set_ps(0,1e6f,0,0);
        for (unsigned k=begin;k<end;++k) {
            const auto at=runs.place[k],w=share[k-begin],sum=_mm_shuffle_ps(at,at,0xff);
            auto q=_mm_add_ps(_mm_setzero_ps(),_mm_mul_ps(bone[0]->point(at),_mm_shuffle_ps(w,w,0x00)));
            if constexpr (bones>1) q=_mm_add_ps(q,_mm_mul_ps(bone[1]->point(at),_mm_shuffle_ps(w,w,0x55)));
            if constexpr (bones>2) q=_mm_add_ps(q,_mm_mul_ps(bone[2]->point(at),_mm_shuffle_ps(w,w,0xaa)));
            if constexpr (bones>3) q=_mm_add_ps(q,_mm_mul_ps(bone[3]->point(at),_mm_shuffle_ps(w,w,0xff)));
            const auto there=_mm_cmpgt_ps(sum,enough);
            put(verts[runs.vertices[k]],_mm_or_ps(_mm_and_ps(there,_mm_div_ps(q,sum)),_mm_andnot_ps(there,lost)));
        }
    }
    void fill(const FrameInput& in, const M34& inv, const FaceContact& pass, float padding,bool mapsOnly) {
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
                add({{mid-u-v,mid+u-v,mid+u+v}},false,i);
                add({{mid-u-v,mid+u+v,mid-u+v}},false,i);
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
        const auto& runs=pass.runsOf(src);
        for (std::size_t j=0; j+1<runs.hung.size(); ++j) {
            const SkinTransform* bone[4];
            int place[4],bones=0,missing=0;
            for (int k=0;k<4;++k) if (const auto b=runs.hung[j].bone[k]; b!=ArmourRuns::kNone) {
                if (b<skin.size()) { bone[bones]=&skin[b]; place[bones++]=k; }
                else ++missing;
            }
            if (!runs.place.empty() && bones && !missing) {
                const auto begin=runs.hung[j].begin,end=runs.hung[j+1].begin,share=runs.hung[j].share;
                if (share==~0u) for (unsigned k=begin;k<end;++k) put(verts[runs.vertices[k]],_mm_add_ps(_mm_setzero_ps(),bone[0]->point(runs.place[k])));
                else if (bones==1) pose<1>(runs,bone,begin,end,runs.share.data()+share);
                else if (bones==2) pose<2>(runs,bone,begin,end,runs.share.data()+share);
                else if (bones==3) pose<3>(runs,bone,begin,end,runs.share.data()+share);
                else pose<4>(runs,bone,begin,end,runs.share.data()+share);
                continue;
            }
            for (unsigned k=runs.hung[j].begin; k<runs.hung[j+1].begin; ++k) {
                const auto i=runs.vertices[k];
                const auto& v=src.points[i];
                auto q=_mm_setzero_ps();
                float sum=0;
                for (int b=0;b<bones;++b) {
                    const auto w=v.weights.w[place[b]];
                    q=_mm_add_ps(q,_mm_mul_ps(bone[b]->point(v.skin),_mm_set1_ps(w)));
                    sum+=w;
                }
                if (sum>.95f) {
                    if (sum!=1.f) q=_mm_div_ps(q,_mm_set1_ps(sum));
                    std::memcpy(&verts[i],&q,sizeof(V3));
                } else verts[i]={0,0,1e6f};
            }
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

void standing(const std::vector<V3>& now,const std::vector<V3>& then,std::vector<unsigned char>& still) {
    const size_t n=std::min(now.size(),then.size());
    still.assign(now.size(),0);
    size_t i=0;
    for (;i+4<=n;i+=4) {
        auto square=[&](size_t k) { const auto d=_mm_sub_ps(_mm_loadu_ps(&now[i].x+k),_mm_loadu_ps(&then[i].x+k)); return _mm_mul_ps(d,d); };
        const auto p=square(0),q=square(4),r=square(8);
        const auto x=_mm_shuffle_ps(p,_mm_shuffle_ps(q,r,_MM_SHUFFLE(1,1,2,2)),_MM_SHUFFLE(2,0,3,0));
        const auto y=_mm_shuffle_ps(_mm_shuffle_ps(p,q,_MM_SHUFFLE(0,0,1,1)),_mm_shuffle_ps(q,r,_MM_SHUFFLE(2,2,3,3)),_MM_SHUFFLE(2,0,2,0));
        const auto z=_mm_shuffle_ps(_mm_shuffle_ps(p,q,_MM_SHUFFLE(1,1,2,2)),_mm_shuffle_ps(r,r,_MM_SHUFFLE(3,3,0,0)),_MM_SHUFFLE(2,0,2,0));
        const auto near=_mm_and_si128(_mm_castps_si128(_mm_cmplt_ps(_mm_add_ps(_mm_add_ps(x,y),z),_mm_set1_ps(.0004f))),_mm_set1_epi32(1));
        const auto four=_mm_cvtsi128_si32(_mm_packus_epi16(_mm_packs_epi32(near,near),near));
        std::memcpy(&still[i],&four,4);
    }
    for (;i<n;++i) still[i]=len2(now[i]-then[i])<.0004f;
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
        if (!mesh.isCloth(i)) { pass.livePin[i]={0,0,1e6f}; continue; }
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
    nodes.assign(mesh.fieldNodes,_mm_setzero_ps());
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto& v=mesh.field[i];
        const auto d=g.adjusted[i]-v.rest;
        if (!finite(d) || (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
        for(int k=0;k<8;++k) nodes[v.node[k]]=_mm_add_ps(nodes[v.node[k]],_mm_mul_ps(xyz(d),_mm_set1_ps(v.deposit[k])));
    }
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto& v=mesh.field[i];
        if (!mesh.drawPart.empty() && mesh.drawPart[i]) continue;
        auto q=xyz(v.rest);
        for(int k=0;k<8;++k) q=_mm_add_ps(q,_mm_mul_ps(nodes[v.node[k]],_mm_set1_ps(v.weight[k])));
        std::memcpy(&g.adjusted[i],&q,sizeof(V3));
    }
}

void shareContact(Grid& g,const ClothMesh& mesh,const std::vector<unsigned>& weld) {
    auto& nodes=g.fieldNodes;
    nodes.assign(mesh.fieldNodes,_mm_setzero_ps());
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto j=weld[i];
        const V3 d{g.target[j],g.sum[j],g.count[j]};
        if (d.x+d.y+d.z<=.0001f) continue;
        const auto& v=mesh.field[i];
        for(int k=0;k<8;++k) {
            auto& r=nodes[v.node[k]];
            r=_mm_max_ps(_mm_mul_ps(xyz(d),_mm_set1_ps(std::min(1.f,12.f*v.weight[k]))),r);
        }
    }
    for (size_t i=0;i<mesh.field.size();++i) {
        const auto& v=mesh.field[i];
        auto sum=_mm_setzero_ps();
        for(int k=0;k<8;++k) sum=_mm_add_ps(sum,_mm_mul_ps(nodes[v.node[k]],_mm_set1_ps(v.weight[k])));
        V3 d;
        std::memcpy(&d,&sum,sizeof(V3));
        g.target[i]=d.x; g.sum[i]=d.y; g.count[i]=d.z;
    }
}

constexpr float kSheet = .7f;
void pairLayers(FaceContact& pass,const ClothMesh& mesh,const std::vector<unsigned>& weld,const std::vector<V3>& rest) {
    const auto n=rest.size();
    if (pass.pairOf==&mesh && pass.pairPoints==n) return;
    pass.pairOf=&mesh;
    pass.pairPoints=n;
    pass.drawPairs.clear();
    pass.drawSheet.clear();
    std::vector<V3> nrm(n,V3{});
    std::vector<unsigned> root(n);
    for (unsigned i=0;i<n;++i) root[i]=i;
    auto find=[&](unsigned i) { while (root[i]!=i) i=root[i]=root[root[i]]; return i; };
    auto faces=[&](const auto& ids) {
        for (size_t k=0;k+2<ids.size();k+=3) {
            const unsigned a=weld[ids[k]],b=weld[ids[k+1]],c=weld[ids[k+2]];
            const V3 f=cross(rest[b]-rest[a],rest[c]-rest[a]);
            nrm[a]+=f; nrm[b]+=f; nrm[c]+=f;
            root[find(a)]=find(b); root[find(b)]=find(c);
        }
    };
    faces(mesh.collarIndices); faces(mesh.contactIndices);
    constexpr float cell=5.f;
    std::unordered_map<std::uint64_t,std::vector<unsigned>> grid;
    auto key=[](int x,int y,int z) { return std::uint64_t(x+512)|(std::uint64_t(y+512)<<20)|(std::uint64_t(z+512)<<40); };
    auto at=[&](float v) { return int(std::floor(v/cell)); };
    for (unsigned i=0;i<n;++i)
        if (weld[i]==i && len2(nrm[i])>0 && finite(rest[i]) && rest[i].z>-95.f && len2(rest[i])<10000.f && (mesh.drawPart.empty() || !mesh.drawPart[i]))
            grid[key(at(rest[i].x),at(rest[i].y),at(rest[i].z))].push_back(i);
    for (const auto& c:grid) for (const unsigned i:c.second) {
        const V3 q=rest[i],ni=unitOr(nrm[i],back);
        float near2=cell*cell;
        unsigned other=~0u;
        for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) for (int z=-1;z<=1;++z) {
            const auto f=grid.find(key(at(q.x)+x,at(q.y)+y,at(q.z)+z));
            if (f==grid.end()) continue;
            for (const unsigned j:f->second) {
                const float d=len2(rest[j]-q);
                if (j==i || d>=near2 || (find(i)==find(j) && dot(ni,unitOr(nrm[j],back))>-.3f)) continue;
                near2=d; other=j;
            }
        }
        if (other==~0u) continue;
        pass.drawPairs.push_back({i,other});
        const V3 no=unitOr(nrm[other],back),d=rest[other]-q;
        const float gap=dot(d,no);
        if (gap>0 && len2(d)<kSheet*kSheet && dot(ni,no)<-.5f && len2(d-no*gap)<kSheet*kSheet*.25f) pass.drawSheet.push_back({i,other,gap});
    }
}

void prepareDraw(Grid& g,FaceContact& pass,const ClothMesh& mesh) {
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
        pass.drawRest=rest;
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
        pass.edgeStart.assign(bind.size()+1,0u);
        for (const auto& e:edges) for (const auto v:{e.a,e.b}) ++pass.edgeStart[v+1];
        for (size_t v=0;v<bind.size();++v) pass.edgeStart[v+1]+=pass.edgeStart[v];
        pass.edgeAt.resize(edges.size()*2);
        auto next=pass.edgeStart;
        for (unsigned k=0;k<edges.size();++k) for (const auto v:{edges[k].a,edges[k].b}) pass.edgeAt[next[v]++]=k;
        pass.drawLinks.resize(pass.edgeAt.size());
        pass.linkSum.assign(bind.size(),0.f);
        for (unsigned v=0;v<bind.size();++v) for (unsigned j=pass.edgeStart[v];j<pass.edgeStart[v+1];++j) {
            const auto& e=edges[pass.edgeAt[j]];
            pass.drawLinks[j]={e.a==v ? e.b : e.a,1.f/(.5f+e.restLen)};
            pass.linkSum[v]+=pass.drawLinks[j].weight;
        }
        pairLayers(pass,mesh,weld,rest);
    }
}

constexpr float kFitForward=7.f, kFitBack=10.f;
constexpr float kDrapeReach = 11.f;
constexpr float kDrapeLow = 12.f;
constexpr std::size_t kDrapeBudget = 1'500'000;
constexpr float kDrapeThin = 4.5f;
constexpr float kDrapeTip = 3.5f;
constexpr float kDrapeGap = .7f;
constexpr float kDrapeEvery = .024f;
constexpr float kDrapeSlide = 5.f, kDrapeStick = .7f;
constexpr float kDrapeUp = .04f, kDrapeDown = .16f;
constexpr float kStapleLift = 4.f;
constexpr float kStapleHold = .3f;
constexpr float kStapleGap = .25f;
constexpr float kSeatReach = 5.f;
constexpr float kRideFull = 5.f, kRideStick = .45f, kRideMost = 10.f;
constexpr float kRideLoose = 10.f;

bool rideArmour(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in) {
    if (!pass.seat(mesh,in) || g.verts.size()!=in.armour->points.size()) return false;
    const auto n=mesh.rivets.size();
    const auto& seats=pass.seats;
    auto& ride=g.ride; auto& grip=g.rideGrip;
    ride.assign(n,V3{});
    grip.assign(n,-1.f);
    size_t known=0;
    for (size_t i=0;i<n;++i) {
        const auto& s=seats[i];
        if (!s.on) continue;
        const V3 a=g.verts[s.at[0]],b=g.verts[s.at[1]],c=g.verts[s.at[2]];
        const V3 now=a+(b-a)*s.b+(c-a)*s.c;
        if (!finite(now) || max3(a.z,b.z,c.z)>1e5f) continue;
        ride[i]=now-s.rest;
        grip[i]=1.f;
        ++known;
    }
    if (!known) return false;

    auto& next=g.rideNew;
    for (int k=0;known<n && k<24;++k) {
        bool more=false;
        for (size_t i=0;i<n;++i) {
            if (grip[i]>=0.f) continue;
            V3 sum{};
            int found=0;
            for (const auto j:{mesh.rivets[i].before,mesh.rivets[i].after}) if (j<n && grip[j]>0.f) { sum+=ride[j]; ++found; }
            if (!found) continue;
            ride[i]=sum/float(found);
            grip[i]=0.f;
            more=true;
        }
        if (!more) break;
        for (auto& v:grip) if (v==0.f) { v=1.f; ++known; }
    }

    for (int k=0;k<2;++k) {
        next=ride;
        for (size_t i=0;i<n;++i) if (grip[i]>0.f) {
            const auto b=mesh.rivets[i].before,a=mesh.rivets[i].after;
            const V3 p=b<n && grip[b]>0.f ? next[b] : next[i],q=a<n && grip[a]>0.f ? next[a] : next[i];
            ride[i]=next[i]*.5f+(p+q)*.25f;
        }
    }
    for (size_t i=0;i<n;++i) if (grip[i]>0.f) {
        const float way=len(ride[i]);
        if (way<=kRideFull) continue;
        ride[i]*=std::min(kRideMost,kRideFull+(way-kRideFull)*kRideStick)/way;
        grip[i]=1.f-clamp01((way-kRideFull)/kRideLoose);
    }
    return true;
}

bool drapeCollar(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,const M34& inv,
                 const MaskPose& draw,float scale,float dt) {
    const auto& binds=mesh.shapes[0].verts;
    const auto n=binds.size();
    g.drapeRoom.clear();
    if (!in.armour || !in.hasShell || g.verts.empty() || !draw.rest || draw.rest->size()!=n || draw.weights.size()!=n ||
        !in.boneMats || !in.boneMatCount || (in.manualFit && mesh.drawStaple.empty()) || draw.inner) { pass.drapeLift.clear(); return false; }
    prepareDraw(g,pass,mesh);
    const auto& weld=pass.drawWeld;
    g.drape=g.cloth;
    g.drapePin.assign(n,0.f);
    g.drapeDir.assign(n,back);
    const bool riding=rideArmour(g,pass,mesh,in);
    auto& firm=g.firm;
    for (size_t i=0;i<n;++i) {
        auto& q=g.drape[i];
        if (!mesh.drawPart.empty() && mesh.drawPart[i]) continue;

        V3 move{};
        float whole=0.f;
        if (riding) {
            const auto& s=mesh.shares[i];
            float slid=0.f;
            for (size_t k=0;k<s.part.size();++k) if (const float part=s.part[k]; part>0.f && g.rideGrip[s.of[k]]>=0.f) {
                move+=g.ride[s.of[k]]*part;
                whole+=part;
                slid+=part*(1.f-g.rideGrip[s.of[k]]);
            }
            firm[i]*=1.f-slid;
        }

        const float seam=binds[i].freeWeight<=0 ? 1.f : draw.wrapped ? clamp01(1.f-binds[i].freeWeight*2.5f) : 0.f;
        if (seam>0) {
            const V3 loose=q+move;
            float sum;
            const V3 a=g.pins.at(draw.weights[i],(*draw.rest)[i],sum);
            if (sum<.95f || !finite(a)) continue;
            q=a;

            if (i<pass.drawRest.size() && finite(pass.drawRest[i])) {
                const V3 off=q-pass.drawRest[i];
                const float far=len(off),full=kDrapeSlide*scale;
                if (far>full) q=pass.drawRest[i]+off*((full+(far-full)*kDrapeStick)/far);
                if (whole>0.f) q+=(pass.drawRest[i]-q)*whole+move;
            }
            if (seam<1.f && finite(loose)) q=loose+(q-loose)*seam;
            g.drapePin[i]=clamp01((q.z-1.f)*.25f)*seam;
        }

        else if (finite(q) && q.z<1e5f) {
            q+=move;
            if (binds[i].freeWeight<.4f) g.drapePin[i]=clamp01((q.z-1.f)*.25f)*(1.f-binds[i].freeWeight*2.5f);
        }

        if (!firm.empty() && mesh.drawStaple[i]>=.99f && finite(q) && q.z<1e5f) g.drapePin[i]=std::max(g.drapePin[i],firm[i]);
        if (finite(q) && q.z<1e5f) g.drapeDir[i]=outward(q);
    }
    for (const auto& [a,b]:pass.drawPairs) if (g.drape[a].z<1e5f && g.drape[b].z<1e5f) g.drapeDir[a]=g.drapeDir[b]=unitOr(g.drapeDir[a]+g.drapeDir[b],back);
    auto& lift=pass.drapeLift;
    const bool fresh=lift.size()!=n || !(dt>0) || dt>=.08f;
    if (fresh) lift.assign(n,0.f);

    auto& h=pass.drapeWant;
    pass.drapeAge+=dt;
    const auto pin=[&](size_t i) {
        return weld[i]==i && binds[i].freeWeight<.4f && (mesh.drawPart.empty() || !mesh.drawPart[i]);
    };
    const size_t stride=1+g.verts.size()/512;
    bool due=fresh || h.size()!=n || pass.crestOf.lock()!=in.armour;
    bool measured=false;
    if (!due && pass.drapeAge>=kDrapeEvery) {
        size_t k=0;
        const auto moved=[&](const V3& q) {
            if (k>=pass.drapePose.size()) return true;
            const auto& p=pass.drapePose[k++];
            return std::max(q.z,p.z)>-kDrapeLow-2.f && len2(q-p)>.0025f;
        };
        for (size_t i=0;i<g.verts.size() && !due;i+=stride) due=moved(g.verts[i]);
        for (size_t i=0;i<n && !due;++i) if (pin(i)) due=moved(g.drape[i]);
        due=due || k!=pass.drapePose.size();
    }
    if (due) {
    pass.drapeAge=0.f;
    pass.drapePose.clear();
    for (size_t i=0;i<g.verts.size();i+=stride) pass.drapePose.push_back(g.verts[i]);
    for (size_t i=0;i<n;++i) if (pin(i)) pass.drapePose.push_back(g.drape[i]);

    constexpr unsigned kRun=ArmourRuns::size;
    const auto& runs=pass.runsOf(*in.armour);
    if (pass.crestOf.lock()!=in.armour || pass.crestPoints!=g.verts.size() || pass.crestCount!=runs.count()) {
        pass.crestOf=in.armour;
        pass.crestPoints=g.verts.size();
        pass.crestCount=runs.count();
        pass.crestTris.clear();
        pass.crestRuns.clear();
        auto take=[&](const unsigned* t) {
            if (pass.tuckUnder && t[0]<in.armour->shoulder.size() && in.armour->shoulder[t[0]]) return;
            if (max3(g.verts[t[0]].z,g.verts[t[1]].z,g.verts[t[2]].z)>-kDrapeLow-12.f) pass.crestTris.push_back({t[0],t[1],t[2]});
        };
        auto close=[&](unsigned run) {
            if (pass.crestTris.size()==pass.crestRuns.size()*kRun) return;
            pass.crestRuns.push_back(run);
            pass.crestTris.resize(pass.crestRuns.size()*kRun,{~0u,~0u,~0u});
        };
        for (unsigned r=0;r<runs.count();++r) {
            for (unsigned k=runs.begin[r];k<runs.begin[r+1];++k) take(in.armour->indices.data()+3*runs.order[k]);
            close(r);
        }
        const auto& ids=in.armour->peltIndices;
        for (size_t i=0;i+2<ids.size();i+=3) {
            if (ids[i]<g.verts.size() && ids[i+1]<g.verts.size() && ids[i+2]<g.verts.size()) take(ids.data()+i);
            if (pass.crestTris.size()%kRun==0) close(~0u);
        }
        close(~0u);
    }

    constexpr int cx=23,cy=20,cz=19;
    constexpr float cell=3.f;
    auto cellOf=[&](V3 q,int* c) {
        c[0]=std::clamp(int((q.x+34.f)/cell),0,cx-1); c[1]=std::clamp(int((q.y+30.f)/cell),0,cy-1); c[2]=std::clamp(int((q.z+kDrapeLow)/cell),0,cz-1);
    };
    auto outside=[](V3 lo,V3 hi) { return hi.x<-34.f || lo.x>34.f || hi.y<-30.f || lo.y>27.f || hi.z<-kDrapeLow || lo.z>44.f; };
    auto each=[&](const Grid::CrestRun& r,auto fn) {
        const auto& c=r.cells;
        if (!r.out) for (int z=c[2];z<=c[5];++z) for (int y=c[1];y<=c[4];++y) for (int x=c[0];x<=c[3];++x) fn((z*cy+y)*cx+x);
    };
    auto& list=g.crestRuns;
    list.assign(pass.crestRuns.size(),{});
    g.crestBoxes.resize(list.size()*kRun/4);
    g.crestFaces.resize(list.size()*kRun);
    g.crestStart.assign(cx*cy*cz+1,0u);
    for (size_t k=0;k<list.size();++k) {
        auto& r=list[k];
        if (const unsigned run=pass.crestRuns[k]; run!=~0u) { r.low=g.runLow[run]; r.high=g.runHigh[run]; }
        else {
            r.low=_mm_set1_ps(1e30f); r.high=_mm_set1_ps(-1e30f);
            for (unsigned j=0;j<kRun;++j) for (const auto v:pass.crestTris[k*kRun+j]) if (v!=~0u) { r.low=_mm_min_ps(xyz(g.verts[v]),r.low); r.high=_mm_max_ps(xyz(g.verts[v]),r.high); }
        }
        V3 lo,hi;
        std::memcpy(&lo,&r.low,sizeof(V3));
        std::memcpy(&hi,&r.high,sizeof(V3));
        r.out=outside(lo,hi);
        int a[3],b[3];
        if (r.out) continue;
        cellOf(lo,a); cellOf(hi,b);
        for (int j=0;j<3;++j) { r.cells[j]=static_cast<unsigned char>(a[j]); r.cells[j+3]=static_cast<unsigned char>(b[j]); }
        each(r,[&](int c) { ++g.crestStart[c+1]; });
    }
    for (int c=0;c<cx*cy*cz;++c) g.crestStart[c+1]+=g.crestStart[c];
    g.crestList.resize(g.crestStart.back());
    for (unsigned k=0;k<list.size();++k) each(list[k],[&](int c) { g.crestList[g.crestStart[c]++]=k; });
    for (int c=cx*cy*cz;c>0;--c) g.crestStart[c]=g.crestStart[c-1];
    g.crestStart[0]=0;
    auto makeReady=[&](size_t k) {
        for (unsigned j=0;j<kRun;++j) {
            V3 lo{1e30f,1e30f,1e30f},hi=lo*(-1.f);
            if (const auto& t=pass.crestTris[k*kRun+j]; t[0]!=~0u) {
                const V3 a=g.verts[t[0]],b=g.verts[t[1]],c=g.verts[t[2]];
                const V3 from=vmin(a,vmin(b,c)),to=vmax(a,vmax(b,c));

                if (finite(a) && finite(b) && finite(c) && len2(to-from)<1200.f && !outside(from,to)) { lo=from; hi=to; }
                g.crestFaces[k*kRun+j]={a,b-a,c-a};
            }
            auto& side=g.crestBoxes[(k*kRun+j)/4].side;
            const float w[6]={lo.x,lo.y,lo.z,hi.x,hi.y,hi.z};
            for (int s=0;s<6;++s) side[s][j%4]=w[s];
        }
    };

    std::size_t visits=0;
    unsigned number=0;
    const float whole=(kDrapeReach+kDrapeGap)*scale;
    auto probe=[&](V3 q,V3 dir,float best) {
        if (visits>kDrapeBudget) return best;
        if (!(q.z>-kDrapeLow && q.z<40.f && std::abs(q.x)<34.f && std::abs(q.y)<30.f)) return best;
        ++number;
        const V3 a=q-dir*(kDrapeGap*scale),b=q+dir*(kDrapeReach*scale);
        const V3 way=a-b;

        constexpr float wider=.05f;
        const float at0[3]={a.x,a.y,a.z},along[3]={dir.x,dir.y,dir.z};
        alignas(16) float in0[4]={0,0,0,0},out0[4]={0,0,0,-whole},per0[4]={0,0,0,1.f};
        alignas(16) std::uint32_t up0[4]={0,0,0,0};
        int nearSide[3],farSide[3];
        for (int k=0;k<3;++k) {
            const float d=std::abs(along[k])>1e-6f ? along[k] : 1e-6f,w=d>0 ? wider : -wider;
            per0[k]=1.f/d; in0[k]=at0[k]+w; out0[k]=at0[k]-w;
            up0[k]=d>0 ? ~0u : 0u;
            nearSide[k]=d>0 ? k : k+3; farSide[k]=d>0 ? k+3 : k;
        }
        const __m128 in1=_mm_load_ps(in0),out1=_mm_load_ps(out0),per1=_mm_load_ps(per0),up=_mm_load_ps(reinterpret_cast<const float*>(up0));
        __m128 in4[3],out4[3],per4[3];
        for (int k=0;k<3;++k) { in4[k]=_mm_set1_ps(in0[k]); out4[k]=_mm_set1_ps(out0[k]); per4[k]=_mm_set1_ps(per0[k]); }
        const __m128 most=_mm_set1_ps(whole);
        auto test=[&](const Grid::CrestFace& f) {
            const V3 h=cross(dir,f.v),w=a-f.at;
            const float det=dot(f.u,h);
            if (std::abs(det)<1e-6f) return;
            const float s=dot(w,h)/det;
            if (s<0 || s>1) return;
            const V3 c=cross(w,f.u);
            const float r=dot(dir,c)/det;
            if (r<0 || r+s>1) return;
            const float d=dot(f.v,c)/det;
            if (d>=0.f && d<=whole) best=std::max(best,d);
        };
        auto look=[&](unsigned k) {
            auto& r=list[k];
            if (r.asked==number) return;
            r.asked=number;
            auto enter=_mm_mul_ps(_mm_sub_ps(_mm_or_ps(_mm_and_ps(up,r.low),_mm_andnot_ps(up,r.high)),in1),per1);
            auto leave=_mm_mul_ps(_mm_sub_ps(_mm_or_ps(_mm_and_ps(up,r.high),_mm_andnot_ps(up,r.low)),out1),per1);
            enter=_mm_max_ps(enter,_mm_movehl_ps(enter,enter));
            enter=_mm_max_ss(enter,_mm_shuffle_ps(enter,enter,1));
            leave=_mm_min_ps(leave,_mm_movehl_ps(leave,leave));
            leave=_mm_min_ss(leave,_mm_shuffle_ps(leave,leave,1));
            const float gone=_mm_cvtss_f32(leave);
            if (_mm_cvtss_f32(enter)>gone || gone<=best) return;
            if (!r.ready) { r.ready=true; makeReady(k); }
            visits+=kRun;
            for (unsigned j=0;j<kRun;j+=4) {
                const auto& side=g.crestBoxes[(k*kRun+j)/4].side;
                __m128 t0[3],t1[3];
                for (int s=0;s<3;++s) {
                    t0[s]=_mm_mul_ps(_mm_sub_ps(_mm_load_ps(side[nearSide[s]]),in4[s]),per4[s]);
                    t1[s]=_mm_mul_ps(_mm_sub_ps(_mm_load_ps(side[farSide[s]]),out4[s]),per4[s]);
                }
                const auto first=_mm_max_ps(_mm_max_ps(t0[0],t0[1]),_mm_max_ps(t0[2],_mm_setzero_ps()));
                const auto last=_mm_min_ps(_mm_min_ps(t1[0],t1[1]),_mm_min_ps(t1[2],most));
                for (unsigned hits=unsigned(_mm_movemask_ps(_mm_and_ps(_mm_cmple_ps(first,last),_mm_cmpgt_ps(last,_mm_set1_ps(best)))));hits;hits&=hits-1)
                    test(g.crestFaces[k*kRun+j+std::countr_zero(hits)]);
            }
        };
        int at[3],end[3],step[3];
        float next[3],size[3];
        cellOf(b,at); cellOf(a,end);
        const float from[3]={b.x+34.f,b.y+30.f,b.z+kDrapeLow},go[3]={way.x,way.y,way.z};
        for (int k=0;k<3;++k) {
            step[k]=go[k]>0 ? 1 : -1;
            size[k]=std::abs(go[k])>1e-5f ? cell/std::abs(go[k]) : 1e9f;
            next[k]=std::abs(go[k])>1e-5f ? ((at[k]+(go[k]>0 ? 1 : 0))*cell-from[k])/go[k] : 1e9f;
        }
        for (int guard=0;guard<32;++guard) {
            const int c=(at[2]*cy+at[1])*cx+at[0];
            for (unsigned k=g.crestStart[c];k<g.crestStart[c+1];++k) look(g.crestList[k]);
            const int k=next[0]<next[1] ? (next[0]<next[2] ? 0 : 2) : (next[1]<next[2] ? 1 : 2);

            if (next[k]>1.f || at[k]==end[k] || best>=whole*(1.f-next[k])) break;
            at[k]+=step[k];
            next[k]+=size[k];
        }
        return best;
    };
    auto& need=g.drapeNeed;
    need.assign(n,0.f);

    g.drapeTwin.assign(n,0);
    for (const auto& [a,b]:pass.drawPairs) if (!g.drapeTwin[a]) g.drapeTwin[b]=1;

    const auto& above=mesh.drawAbove;
    const bool whole2=above.size()!=n;
    const auto shows=[&](size_t i) { return whole2 || above[i]<=0.f; };
    for (size_t i=0;i<n;++i) if (weld[i]==i && !g.drapeTwin[i] && g.drape[i].z<1e5f && shows(i)) need[i]=probe(g.drape[i],g.drapeDir[i],0.f);

    for (const auto& e:pass.drawEdges) {
        const V3 a=g.drape[e.a],b=g.drape[e.b];
        const float l2=len2(a-b);
        const bool rim=shows(e.a)!=shows(e.b);
        if (a.z>1e5f || b.z>1e5f || (!rim && (l2<4.f || !shows(e.a))) || (g.drapeTwin[e.a] && g.drapeTwin[e.b])) continue;

        const int cuts=l2<4.f ? 0 : l2<16.f ? 1 : l2<56.f ? 2 : 3;
        float h=std::min(need[e.a],need[e.b]);
        const auto between=[&](float w) { h=probe(a*(1.f-w)+b*w,unitOr(g.drapeDir[e.a]*(1.f-w)+g.drapeDir[e.b]*w,back),h); };
        for (int j=1;j<=cuts;++j) {
            const float w=float(j)/float(cuts+1);
            if (!rim || above[e.a]*(1.f-w)+above[e.b]*w<=0.f) between(w);
        }
        if (rim) between(above[e.a]/(above[e.a]-above[e.b]));
        need[e.a]=std::max(need[e.a],h);
        need[e.b]=std::max(need[e.b],h);
    }

    auto middles=[&](const auto& ids) {
        for (size_t k=0;k+2<ids.size();k+=3) {
            const unsigned t[3]={weld[ids[k]],weld[ids[k+1]],weld[ids[k+2]]};
            if (g.drapeTwin[t[0]] && g.drapeTwin[t[1]] && g.drapeTwin[t[2]]) continue;
            if (!shows(t[0]) && !shows(t[1]) && !shows(t[2])) continue;
            const V3 a=g.drape[t[0]],b=g.drape[t[1]],c=g.drape[t[2]];
            if (const float high=max3(a.z,b.z,c.z); high>1e5f || high<2.f-kDrapeLow) continue;
            const float size=len2(cross(b-a,c-a));
            if (size<30.f) continue;
            const int inner=size<200.f ? 1 : 4;
            float h=std::min({need[t[0]],need[t[1]],need[t[2]]});
            for (int j=0;j<inner;++j) {
                const float w0=j==0 ? 1/3.f : j==1 ? .6f : .2f,w1=j==0 ? 1/3.f : j==2 ? .6f : .2f,w2=1.f-w0-w1;
                if (!whole2 && above[t[0]]*w0+above[t[1]]*w1+above[t[2]]*w2>0.f) continue;
                h=probe(a*w0+b*w1+c*w2,unitOr(g.drapeDir[t[0]]*w0+g.drapeDir[t[1]]*w1+g.drapeDir[t[2]]*w2,back),h);
            }
            for (const auto v:t) need[v]=std::max(need[v],h);
        }
    };
    middles(mesh.collarIndices);
    middles(mesh.contactIndices);
    auto share=[&](std::vector<float>& v) { for (const auto& [a,b]:pass.drawPairs) v[a]=v[b]=std::max(v[a],v[b]); };
    share(need);

    auto& low=g.sum;
    auto& open=g.count;
    auto& near=g.drapeNear;
    near.clear();
    for (unsigned i=0;i<n;++i) if (need[i]>0) near.push_back(i);
    low=need;
    open.assign(n,0.f);
    float span=0,links=0;
    for (const auto& e:pass.drawEdges) if (g.drape[e.a].z>0 && g.drape[e.a].z<1e5f) { span+=e.restLen; links+=1; }
    const int rings=std::clamp(int(kDrapeTip*links/std::max(span,.1f)+.5f),1,3);
    auto around=[&](auto pick) {
        for (const auto v:near) {
            float t=low[v];
            for (unsigned k=pass.edgeStart[v];k<pass.edgeStart[v+1];++k) t=pick(t,low[pass.drawLinks[k].to]);
            open[v]=t;
        }
        low.swap(open);
    };
    for (int k=0;k<rings;++k) around([](float a,float b) { return std::min(a,b); });
    for (int k=0;k<rings;++k) around([](float a,float b) { return std::max(a,b); });
    for (const auto v:near) need[v]=std::min(need[v],low[v]+kDrapeThin*scale);
    if (!firm.empty()) for (const auto v:near)
        need[v]=std::clamp(need[v]-(kDrapeGap-kStapleGap)*firm[v]*scale,0.f,(kStapleLift+(kDrapeReach-kStapleLift)*(1.f-firm[v]))*scale);

    if (const bool spent=visits>kDrapeBudget && h.size()==n; !spent) {
        measured=true;
        h=need;
        constexpr int rounds=14;
        size_t reach[rounds];
        auto& seen=g.mark;
        seen.assign(n,0);
        for (const auto v:near) seen[v]=1;
        size_t from=0;
        for (int k=0;k<rounds;++k) {
            for (const size_t to=near.size();from<to;++from) for (unsigned j=pass.edgeStart[near[from]];j<pass.edgeStart[near[from]+1];++j)
                if (const auto v=pass.drawLinks[j].to; !seen[v]) { seen[v]=1; near.push_back(v); }
            for (const auto& [a,b]:pass.drawPairs) if (seen[a]!=seen[b]) { near.push_back(seen[a] ? b : a); seen[a]=seen[b]=1; }
            reach[k]=near.size();
        }
        g.drapePairs.clear();
        for (const auto& p:pass.drawPairs) if (seen[p.first]) g.drapePairs.push_back(p);
        for (int k=0;k<rounds;++k) {
            for (size_t j=0;j<reach[k];++j) {
                const auto v=near[j];
                float sum=0.f;
                for (unsigned l=pass.edgeStart[v];l<pass.edgeStart[v+1];++l) sum+=h[pass.drawLinks[l].to]*pass.drawLinks[l].weight;
                g.sum[v]=sum;
            }
            for (size_t j=0;j<reach[k];++j)
                if (const auto v=near[j]; pass.linkSum[v]>0)
                    h[v]=std::max(need[v],h[v]+(g.sum[v]/pass.linkSum[v]*(firm.empty() ? 1.f : 1.f-kStapleHold*firm[v])-h[v])*.8f);
            for (const auto& [a,b]:g.drapePairs) h[a]=h[b]=std::max(h[a],h[b]);
        }
    } else pass.drapePose.clear();
    }
    g.drapeFrom=g.drape;
    const float up=fresh ? 1.f : 1.f-std::exp(-dt/kDrapeUp),down=fresh ? 1.f : 1.f-std::exp(-dt/kDrapeDown);
    for (size_t i=0;i<n;++i) {
        const auto j=weld[i];
        const float t=h[j];
        if (measured && g.drapePin[j]>0.f && g.drapeNeed[j]-lift[i]>kDrapeGap*scale)
            lift[i]=g.drapeNeed[j]-.5f*kDrapeGap*scale;
        lift[i]+=(t-lift[i])*(t>lift[i] ? up : down);
        if (g.drape[i].z>1e5f) continue;
        const float fade=binds[i].freeWeight<=0 ? 1.f : clamp01((g.drape[i].z+kDrapeLow)*.1f);
        if (!firm.empty()) lift[i]=std::min(lift[i],(kStapleLift+(kDrapeReach-kStapleLift)*(1.f-firm[i]))*scale);
        g.drape[i]+=g.drapeDir[j]*(lift[i]*fade);
    }

    g.drapeRoom.assign(pass.drawEdges.size(),0.f);
    for (size_t k=0;k<pass.drawEdges.size();++k) {
        const auto& e=pass.drawEdges[k];
        const V3 a=g.drape[e.a],b=g.drape[e.b];
        if (a.z>1e5f || b.z>1e5f || lift[e.a]+lift[e.b]<.05f) continue;
        const float l=len(a-b),grown=l-len(g.drapeFrom[e.a]-g.drapeFrom[e.b]);

        g.drapeRoom[k]=std::clamp(std::max(grown,(l-e.restLen)*clamp01((lift[e.a]+lift[e.b])*.25f)),0.f,6.f*scale);
    }
    return true;
}

void limitDraw(Grid& g,FaceContact& pass,const ClothMesh& mesh) {
    prepareDraw(g,pass,mesh);
    const auto& bind=mesh.shapes[0].verts;
    const auto& weld=pass.drawWeld;
    const auto& edges=pass.drawEdges;
    auto& p=g.adjusted;
    const bool roomy=g.drapeRoom.size()==edges.size();
    g.liveEdges.assign((edges.size()+63)/64,~0ull);
    if (edges.size()%64) g.liveEdges.back()=(1ull<<(edges.size()%64))-1;
    for (int iter=0;iter<5;++iter) {
        float peak=0;
        g.sweep(pass,[&](size_t k) {
            const auto& e=edges[k];
            auto& a=p[e.a];
            auto& b=p[e.b];
            const auto d=b-a;
            const float d2=len2(d);
            const float rest=e.restLen+(roomy ? g.drapeRoom[k] : 0.f);
            if (!(d2>rest*rest && d2<3600.f)) return false;
            const float l=std::sqrt(d2);
            const float excess=l-rest;
            peak=std::max(peak,excess);
            const auto diff=d*(excess/l);
            const float w=bind[e.a].freeWeight>0, v=bind[e.b].freeWeight>0;
            const float share=.5f+.38f*(w-v);
            a+=diff*share;
            b-=diff*(1.f-share);
            return true;
        });
        if (peak<.04f) break;
    }
    for (size_t i=0;i<weld.size();++i)
        if (weld[i]!=i && len2(g.cloth[i]-g.cloth[weld[i]])<.01f)
            p[i]=g.cloth[i]+(p[weld[i]]-g.cloth[weld[i]]);
}

void fitSurface(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
                const M34& inv,const MaskPose& draw,float scale,bool moving,bool draped) {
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
        g.liveEdges.assign((pass.drawEdges.size()+63)/64,0);
        for (unsigned v=0;v<n;++v) if (g.target[v]>0) g.wake(pass,v);
        for (int j=0;j<4;++j)
            if (!g.sweep(pass,[&](size_t k) {
                const auto& e=pass.drawEdges[k];
                auto& a=g.target[e.a]; auto& b=g.target[e.b];
                const float maxStep=e.restLen*slope;
                if (a>b+maxStep) b=a-maxStep;
                else if (b>a+maxStep) a=b-maxStep;
                else return false;
                return true;
            })) break;
    };

    constexpr auto cells=PeltGrid::columns*(PeltGrid::below+PeltGrid::above)+3;
    const bool wrapped=draw.wrapped;

    const bool sparse=!wrapped && !draw.inner && !in.manualFit && n<=512;
    auto& front=g.front; auto& rear=g.rear; auto& top=g.top;
    rear.assign(cells,-1e6f);
    if (wrapped || !draped) front.assign(cells,-1e6f);
    if (!draped) top.assign(cells,-1e6f);
    auto above=[](V3 q) {return V3{q.x,-q.z,q.y};};
    auto ahead=[](V3 q) {return V3{q.x,-q.y,q.z};};

    auto wide=[](V3 q) {return V3{q.x*.5f,q.y,q.z};};
    if (draw.inner) g.layerRear.assign(cells,-1e6f);
    enum : unsigned { kRear=1, kFront=2, kTop=4, kLeft=8, kRight=16 };
    const unsigned views=kRear | (wrapped || !draped ? kFront : 0u) | (draped ? 0u : kTop);
    auto add=[&](V3 a,V3 b,V3 c,bool swept,bool cape=false,bool arm=false) {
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
        if (!wrapped && (draped || hi.z<8)) return;
        if (hi.y> -2 && !arm) {
            const auto u=ahead(a),v=ahead(b),w=ahead(c);
            PeltGrid::cover<true>(u,v,w,V3{lo.x,-hi.y,lo.z},V3{hi.x,-lo.y,hi.z},{},{},front.data(),1.f);
        }
        if (draped || hi.z<(wrapped ? -6.f : 8.f)) return;
        const auto u=above(a),v=above(b),w=above(c);
        PeltGrid::cover<true>(u,v,w,V3{lo.x,-hi.z,lo.y},V3{hi.x,-lo.z,hi.y},{},{},top.data(),1.f);
    };
    const auto& runs=in.armour ? pass.runsOf(*in.armour) : pass.ownRuns;
    auto armour=[&](const std::vector<V3>& verts,size_t k) {
        const auto* t=in.armour->indices.data()+3*k;
        const auto a=verts[t[0]],b=verts[t[1]],c=verts[t[2]];
        if (in.manualFit && (in.tuckSides & ((a.x+b.x+c.x)<0 ? 2u : 4u)) &&
            max3(a.z,b.z,c.z)>-1.f) return;
        add(a,b,c,false,false,draped && (runs.face[k]&ArmourRuns::kBeside));
    };

    const auto corner=[](__m128 v) { V3 q; std::memcpy(&q,&v,sizeof(V3)); return q; };
    auto shows=[&](size_t r,unsigned view) {
        const V3 lo=corner(g.runLow[r]),hi=corner(g.runHigh[r]);
        switch (view) {
        case kRear: return !(lo.y>=5.f) && !PeltGrid::hidden(rear.data(),lo.x,hi.x,lo.z,hi.z,-lo.y);
        case kFront: return !(hi.y<=-2.f) && !(draped && (runs.all[r]&ArmourRuns::kBeside)) && !PeltGrid::hidden(front.data(),lo.x,hi.x,lo.z,hi.z,hi.y);
        case kTop: return !PeltGrid::hidden(top.data(),lo.x,hi.x,lo.y,hi.y,hi.z);
        case kLeft: return !(hi.x<pivot.x) && !(runs.all[r]&ArmourRuns::kLimb) && !PeltGrid::hidden(g.flank.data(),lo.y,hi.y,lo.z,hi.z,hi.x);
        default: return !(lo.x>pivot.x) && !(runs.all[r]&ArmourRuns::kLimb) && !PeltGrid::hidden(g.flank.data(),lo.y,hi.y,lo.z,hi.z,-lo.x);
        }
    };
    const auto turnY=_mm_set_ps(0,0,-0.f,0);
    auto paint=[&](size_t r,unsigned want,unsigned faces) {
        __m128 at[3*ArmourRuns::size];
        for (unsigned k=runs.first[r];k<runs.first[r+1];++k) at[k-runs.first[r]]=fetch(g.verts[runs.corners[k]]);
        const bool sides=(want&(kLeft|kRight))!=0,left=(want&kLeft)!=0;

        const auto least=sides ? _mm_set_ps(-1e30f,-30.f,-1e30f,left ? pivot.x : -1e30f) : _mm_set_ps(-1e30f,-95.f,-56.f,-1e30f);
        const auto most=sides ? _mm_set_ps(1e30f,16.f,1e30f,left ? 1e30f : pivot.x) : _mm_set_ps(1e30f,42.f,wrapped ? 55.f : 25.f,1e30f);
        for (unsigned k=runs.begin[r];k<runs.begin[r+1];++k,faces>>=1) {
            if (!(faces&1)) continue;
            const auto s=runs.spots[k];
            const auto a=at[s.at[0]],b=at[s.at[1]],c=at[s.at[2]];
            const auto lo=_mm_min_ps(a,_mm_min_ps(b,c)),hi=_mm_max_ps(a,_mm_max_ps(b,c));
            if (_mm_movemask_ps(_mm_or_ps(_mm_cmplt_ps(hi,least),_mm_cmpgt_ps(lo,most)))) continue;
            if (g.runLoose[r]) {
                const auto valid=_mm_cmple_ps(_mm_andnot_ps(_mm_set1_ps(-0.f),_mm_add_ps(a,_mm_add_ps(b,c))),_mm_set1_ps(1e30f));
                if (_mm_movemask_ps(valid)!=15 || len2(corner(_mm_sub_ps(hi,lo)))>1200.f) continue;
            }
            if (sides) {
                if (s.mark&ArmourRuns::kLimb) continue;
                const auto way=left ? turnY : _mm_setzero_ps();
                auto turned=[&](__m128 q) { return _mm_xor_ps(_mm_shuffle_ps(q,q,_MM_SHUFFLE(3,2,0,1)),way); };
                const auto u=turned(a),v=turned(b),w=turned(c);
                PeltGrid::stamp(u,v,w,_mm_min_ps(u,_mm_min_ps(v,w)),_mm_max_ps(u,_mm_max_ps(v,w)),g.flank.data());
                continue;
            }
            const float low=_mm_cvtss_f32(_mm_shuffle_ps(lo,lo,1)),high=_mm_cvtss_f32(_mm_shuffle_ps(hi,hi,1)),crown=_mm_cvtss_f32(_mm_movehl_ps(hi,hi));
            if (in.manualFit && in.tuckSides) {
                const V3 mid=corner(_mm_add_ps(_mm_add_ps(a,b),c));
                if ((in.tuckSides & (mid.x<0 ? 2u : 4u)) && crown>-1.f) continue;
            }
            if ((want&kRear) && low<5.f) PeltGrid::stamp(a,b,c,lo,hi,rear.data());
            if (!wrapped && (draped || crown<8.f)) continue;

            if ((want&kFront) && high>-2.f && !(draped && (s.mark&ArmourRuns::kBeside))) {
                const auto u=_mm_xor_ps(a,turnY),v=_mm_xor_ps(b,turnY),w=_mm_xor_ps(c,turnY);
                PeltGrid::stamp(u,v,w,_mm_min_ps(u,_mm_min_ps(v,w)),_mm_max_ps(u,_mm_max_ps(v,w)),front.data());
            }
            if ((want&kTop) && !draped && !(crown<(wrapped ? -6.f : 8.f))) {
                auto turned=[&](__m128 q) { return _mm_xor_ps(_mm_shuffle_ps(q,q,_MM_SHUFFLE(3,1,2,0)),turnY); };
                const auto u=turned(a),v=turned(b),w=turned(c);
                PeltGrid::stamp(u,v,w,_mm_min_ps(u,_mm_min_ps(v,w)),_mm_max_ps(u,_mm_max_ps(v,w)),top.data());
            }
        }
    };

    auto drawRuns=[&](unsigned maps,const std::uint16_t* only) {
        for (const bool later:{false,true}) for (size_t r=0;r<runs.count();++r) {
            const unsigned faces=only ? only[r] : 0xffffu;
            if (!faces) continue;
            unsigned want=0;
            for (unsigned rest=later ? maps&~pass.runSeen[r] : maps&pass.runSeen[r];rest;rest&=rest-1) if (const unsigned v=rest&(0u-rest); shows(r,v)) want|=v;
            if (!want) continue;
            if (later) pass.runSeen[r]|=static_cast<unsigned char>(want);
            paint(r,want,faces);
        }

        if (pass.runAge%4==0) for (size_t r=0;r<runs.count();++r)
            for (unsigned rest=pass.runSeen[r]&maps;rest;rest&=rest-1) if (const unsigned v=rest&(0u-rest); !shows(r,v)) pass.runSeen[r]&=static_cast<unsigned char>(~v);
    };

    constexpr float kNear=2.f;
    constexpr size_t squares=size_t(PeltGrid::tilesX)*PeltGrid::tilesZ;
    const float room=.38f*scale+.01f;
    bool partly=false;
    auto clip=[&] {
        g.floors.assign(2*squares,1e30f);
        eachPanel([&](unsigned i,unsigned j,unsigned k) {
            const auto A=xyz(p[i]),B=xyz(p[j]),C=xyz(p[k]);
            const V3 lo=corner(_mm_min_ps(A,_mm_min_ps(B,C))),hi=corner(_mm_max_ps(A,_mm_max_ps(B,C)));
            if (!(len2(hi-lo)<1e4f)) return;
            const float mid=corner(_mm_add_ps(A,_mm_add_ps(B,C))).y/3.f-pivot.y;
            const float behind=mid<3.f ? -hi.y-kNear-room : 1e30f,before=mid>-3.f ? lo.y-kNear-room : 1e30f;
            PeltGrid::eachTile(lo.x-1.f,hi.x+1.f,lo.z-1.f,hi.z+1.f,[&](size_t t) {
                g.floors[t]=std::min(g.floors[t],behind);
                g.floors[t+squares]=std::min(g.floors[t+squares],before);
                return true;
            });
        });
        auto open=[&](std::vector<float>& map,const float* floor) {
            for (int z=0;z<PeltGrid::tilesZ*PeltGrid::tile;++z) for (int x=0;x<PeltGrid::tilesX;++x) {
                auto* at=map.data()+z*PeltGrid::columns+x*PeltGrid::tile;
                _mm_storeu_ps(at,_mm_max_ps(_mm_loadu_ps(at),_mm_set1_ps(floor[size_t(z/PeltGrid::tile)*PeltGrid::tilesX+x])));
            }
        };
        open(rear,g.floors.data());
        if (views&kFront) open(front,g.floors.data()+squares);
        partly=true;
    };
    auto known=[&](bool forward,V3 lo,V3 hi) {
        const float* floor=g.floors.data()+(forward ? squares : 0);
        const float deepest=(forward ? lo.y : -hi.y)-room;
        return PeltGrid::eachTile(lo.x,hi.x,lo.z,hi.z,[&](size_t t) { return floor[t]<=deepest; });
    };
    const std::uint16_t* afresh=nullptr;
    auto drawAll=[&] { drawRuns(views,afresh); };
    auto saved=[&] {
        rear=pass.rigid.rear;
        if (views&kFront) front=pass.rigid.front;
        if (views&kTop) top=pass.rigid.top;
    };

    if (in.armour && in.hasShell) {
        const auto& ids=in.armour->indices;
        auto& cache=pass.rigid;
        const unsigned mode=(wrapped ? 8u : 0u) | (draped ? 16u : 0u) | (in.manualFit ? in.tuckSides : 0u);
        const bool use=ids.size()>=6000 && !in.tuckSides;
        if (!use || cache.surface.lock()!=in.armour || cache.mode!=mode || cache.bind.size()!=g.verts.size()) {
            if (use) {
                cache.surface=in.armour;
                cache.mode=mode;
                cache.bind=g.verts;
                cache.classified=false;
            }
            if (draped && !draw.inner) clip();
            drawAll();
        } else {
            const auto stood=[&](size_t i) { return len2(g.verts[i]-cache.bind[i])<.0004f; };
            auto stands=[&](const auto& still,size_t k) { const auto* t=ids.data()+3*k; return still[t[0]] && still[t[1]] && still[t[2]]; };
            bool reuse=cache.classified;
            if (reuse && cache.drawn) for (auto i:cache.vertices) if (!stood(i)) { reuse=false; break; }
            if (!reuse || !cache.drawn) {
                standing(g.verts,cache.bind,g.steady);
                bool begun=false;
                if (reuse) for (size_t i=0;i<g.steady.size();++i) begun|=cache.steady[i]>g.steady[i];
                if (begun) for (const unsigned k:runs.order) if (stands(cache.steady,k) && !stands(g.steady,k)) { reuse=false; break; }
            }
            if (!reuse) {
                cache.steady.swap(g.steady);
                cache.bind=g.verts;
                cache.classified=true;
                cache.drawn=false;
                if (draped && !draw.inner) clip();
                drawAll();
            } else {
                if (!cache.drawn) {
                    cache.vertices.clear();
                    cache.moving.assign(runs.count(),0);
                    g.mark.assign(g.verts.size(),0);
                    for (size_t r=0;r<runs.count();++r) {
                        bool any=false;
                        for (unsigned i=runs.first[r];i<runs.first[r+1];++i) any|=cache.steady[runs.corners[i]]!=0;
                        if (!any) { cache.moving[r]=0xffff; continue; }
                        for (unsigned i=runs.begin[r];i<runs.begin[r+1];++i) {
                            const unsigned k=runs.order[i];
                            if (!stands(cache.steady,k)) { cache.moving[r]|=static_cast<std::uint16_t>(1u<<(i-runs.begin[r])); continue; }
                            const auto* t=ids.data()+3*k;
                            for (unsigned j=0;j<3;++j) g.mark[t[j]]=1;
                            armour(cache.bind,k);
                        }
                    }
                    for (unsigned i=0;i<g.mark.size();++i) if (g.mark[i]) cache.vertices.push_back(i);
                    cache.rear=rear;
                    if (views&kFront) cache.front=front;
                    if (views&kTop) cache.top=top;
                    cache.drawn=true;
                } else saved();
                afresh=cache.moving.data();
                if (draped && !draw.inner) clip();
                drawAll();
            }
        }
    }
    auto moved=[&] {
        if (moving) for (size_t i=0;i+4<=cells;i+=4) _mm_storeu_ps(rear.data()+i,_mm_max_ps(_mm_loadu_ps(g.pelts.rearMap.data()+i),_mm_loadu_ps(rear.data()+i)));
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
    };
    moved();
    auto whole=[&] {
        partly=false;
        if (afresh) saved();
        else for (auto* map:{&rear,&front}) std::fill(map->begin(),map->end(),-1e6f);
        drawAll();
        moved();
    };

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
    __m128 low[3]{},high[3]{},neckLow{},neckHigh{};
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
        neckLow=_mm_max_ps(_mm_min_ps(low[0],_mm_min_ps(low[1],low[2])),_mm_set_ps(-1e30f,11.f,-1e30f,-1e30f));
        neckHigh=_mm_min_ps(_mm_max_ps(high[0],_mm_max_ps(high[1],high[2])),_mm_set_ps(1e30f,41.f,1e30f,1e30f));
    }
    auto classify=[&](V3 q) {
        const auto v=xyz(q);
        return static_cast<unsigned char>(_mm_movemask_ps(_mm_cmplt_ps(v,neckLow))|(_mm_movemask_ps(_mm_cmpgt_ps(v,neckHigh))<<4));
    };
    const bool lined=!draw.inner && !wrapped && mesh.field.size()==n;
    g.mark.assign(n,1);
    auto& from=g.fitFrom;
    if (draped) { from.resize(n); for (size_t i=0;i<n;++i) from[i]=p[i].y; }

    auto ask=[&](unsigned i,unsigned j,unsigned k) -> Grid::Ask {
        const auto a=p[i],b=p[j],c=p[k];
        const auto A=xyz(a),B=xyz(b),C=xyz(c);
        const auto mn=_mm_min_ps(A,_mm_min_ps(B,C)),mx=_mm_max_ps(A,_mm_max_ps(B,C));
        const auto valid=_mm_cmple_ps(_mm_andnot_ps(_mm_set1_ps(-0.f),_mm_add_ps(A,_mm_add_ps(B,C))),_mm_set1_ps(1e30f));
        if (_mm_movemask_ps(valid)!=15) return {};
        V3 lo,hi;
        std::memcpy(&lo,&mn,sizeof(V3));
        std::memcpy(&hi,&mx,sizeof(V3));

        if (lo.z>40 || hi.z< -95 || hi.y<(draw.inner ? -115.f : -65.f) || len2(hi-lo)>(draw.inner ? 3600.f : 1600.f)) return {};
        const auto mid=(a+b+c)/3.f;
        const bool forward=mid.y>pivot.y;

        const bool swing=moving && g.pelts.highSwing && !wrapped && hi.y< -7.f && mid.z<18.f;
        const bool upper=(mid.z>10.5f && lo.z>7.f && !swing) ||
            (wrapped && mid.z>1.f && lo.z> -6 && std::abs(mid.x)>8 && std::abs(mid.y-pivot.y)<7.f);
        if (draped && upper) return {};
        if (!upper && !wrapped && (forward || mid.y>0)) return {};
        const bool both=!wrapped && !upper && moving && !forward &&
            hi.y<=-.5f && hi.y>= -98 && a.y+b.y+c.y<=-4.5f;
        if (partly && !known(forward,lo,hi)) whole();
        float out=both ? PeltGrid::cover<false,true>(a,b,c,lo,hi,{},{},rear.data(),scale,.38f,g.pelts.rearMap.data()) :
            forward ? clear(front,ahead(a),ahead(b),ahead(c),{lo.x,-hi.y,lo.z},{hi.x,-lo.y,hi.z}) :
            clear(rear,a,b,c,lo,hi);
        if (draw.inner && !forward)
            out=std::max(out,clear(g.layerRear,wide(a),wide(b),wide(c),wide(lo),wide(hi)));
        if (wrapped && !upper && !forward && moving) out=std::max(out,g.pelts.project(a,b,c,scale));
        if (out<.01f) return {};

        if (draped && wrapped) {
            const float face=cross(b-a,c-a).y;
            if (forward ? face<0 : face>0) return {};
        }

        if (draped && forward && out>7.f*scale) return {};

        if (draped && !forward && mid.z>-18.f && std::abs(mid.x-pivot.x)>8.f) {
            out=std::min(out,(1.f-clamp01((std::abs(mid.x-pivot.x)-8.f)*.25f)*clamp01((mid.z+18.f)*.125f))*12.f*scale);
            if (out<.01f) return {};
        }
        const float up=upper ? clear(top,above(a),above(b),above(c),{lo.x,-hi.z,lo.y},{hi.x,-lo.z,hi.y}) : 100.f;
        if (up<.01f) return {};
        const float cost=1.f+3.f*clamp01((9.f-std::abs(mid.x-pivot.x))*.35f);
        const bool nape=upper && std::abs(mid.x-pivot.x)<4.f && mid.y<pivot.y-3.f;
        const float ridge=sparse && std::abs(mid.x-pivot.x)>8.f ? 7.f : 3.f;
        const bool lift=upper && !nape && (up*cost<out || (!wrapped && out>6.f*scale) || std::abs(mid.y-pivot.y)<ridge);
        Grid::Ask r;
        r.push=lift ? up : out;
        r.way=lift ? 1 : forward ? 2 : 3;
        r.upper=upper;
        r.deep=both && out>5.f*scale;
        return r;
    };

    auto& asks=g.asks;
    asks.resize((mesh.collarIndices.size()+mesh.contactIndices.size()+(draw.patches ? draw.patches->size() : 0))/3);
    g.passFrom=p;
    g.passMoved.assign(n,0);
    for (int iter=0;iter<(draw.inner ? 12 : wrapped ? 10 : 8);++iter) {
        if (iter) {
            bool still=true;
            for (size_t i=0;i<n;++i) if (std::memcmp(&g.passFrom[i],&p[i],sizeof(V3))) {
                g.passFrom[i]=p[i];
                g.passMoved[i]=static_cast<unsigned char>(iter);
                still=false;
            }

            if (still && iter>=3 && !lined && g.mark==g.passMark) break;
        }
        g.passMark=g.mark;
        g.target.assign(n,0.f);
        g.sum.assign(n,0.f);
        g.count.assign(n,0.f);
        bool touched=false, moveUp=false, moveFront=false, moveBack=false;
        size_t panel=0;
        eachPanel([&](unsigned i,unsigned j,unsigned k) {
            auto& a=asks[panel++];
            if (!(g.mark[weld[i]]|g.mark[weld[j]]|g.mark[weld[k]])) return;
            if (!iter || g.passMoved[i]>a.pass || g.passMoved[j]>a.pass || g.passMoved[k]>a.pass) {
                a=ask(i,j,k);
                a.pass=static_cast<unsigned char>(iter);
            }
            if (!a.way) return;
            float h=std::min(a.push,(draw.inner ? (a.upper ? 5.f : iter?12.f:20.f) :
                wrapped ? (iter?3.f:7.f) : a.upper ? (iter?2.f:5.f) : (iter && !a.deep ? 3.f : 12.f))*scale);
            if (!g.firm.empty()) {
                h*=1.f-std::min({g.firm[i],g.firm[j],g.firm[k]});
                if (h<.01f) return;
            }
            (a.way==1 ? moveUp : a.way==2 ? moveFront : moveBack)=true;
            auto& dst=a.way==1 ? g.target : a.way==2 ? g.sum : g.count;
            for (auto v:{i,j,k}) dst[weld[v]]=std::max(dst[weld[v]],h);
            touched=true;
        });
        if (!touched && iter>=(lined ? 3 : 2)) break;

        if (draped) for (const auto& [a,b]:pass.drawPairs) {
            g.sum[a]=g.sum[b]=std::max(g.sum[a],g.sum[b]);
            g.count[a]=g.count[b]=std::max(g.count[a],g.count[b]);
        }

        if (lined && iter>=3 && iter<7) shareContact(g,mesh,weld);
        else {
            if (moveUp) spread(draw.inner ? .66f : .36f);
            if (moveFront) { g.target.swap(g.sum); spread(draw.inner ? .61f : .45f); g.target.swap(g.sum); }
            if (moveBack) { g.target.swap(g.count); spread(draw.inner ? .61f : .45f); g.target.swap(g.count); }
        }
        if (draped) for (const auto& [a,b]:pass.drawPairs) {
            g.sum[a]=g.sum[b]=std::max(g.sum[a],g.sum[b]);
            g.count[a]=g.count[b]=std::max(g.count[a],g.count[b]);
        }
        for (size_t i=0;i<n;++i) {
            const auto v=weld[i];
            const float height=g.target[v];
            const float dy=g.sum[v]-g.count[v];
            g.mark[i]=height>.001f || std::abs(dy)>.001f;

            p[i].y+=draped && dy>0 ? std::clamp(from[i]+kFitForward*scale-p[i].y,0.f,dy) :
                draped && wrapped ? std::clamp(from[i]-kFitBack*scale*(1.f-.65f*clamp01((std::abs(p[i].x-pivot.x)-5.f)*.33f))-p[i].y,dy,0.f) : dy;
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
                if (codes[a]&codes[b]&codes[c]) return;
                for (unsigned j=0;j<3;++j) {
                    const auto A=xyz(p[a]),B=xyz(p[b]),C=xyz(p[c]);
                    const auto under=_mm_and_ps(_mm_cmplt_ps(A,low[j]),_mm_and_ps(_mm_cmplt_ps(B,low[j]),_mm_cmplt_ps(C,low[j])));
                    const auto over=_mm_and_ps(_mm_cmpgt_ps(A,high[j]),_mm_and_ps(_mm_cmpgt_ps(B,high[j]),_mm_cmpgt_ps(C,high[j])));
                    if (_mm_movemask_ps(_mm_or_ps(under,over))) continue;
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
                    touched=true;
                }
            });
        }

        if (!touched && (iter>=1 || !lined)) break;
    }

    if (draped && wrapped && !draw.inner && in.armour && in.hasShell && g.verts.size()==in.armour->points.size()) {
        auto side=[](V3 q,float to) {return V3{q.y,-q.x*to,q.z};};
        auto& flank=g.flank;

        auto& ribs=g.ribs;
        ribs.clear();
        eachPanel([&](unsigned i,unsigned j,unsigned k) {
            const auto a=p[i],b=p[j],c=p[k];
            const auto at=(a+b+c)/3.f;
            if (at.z<=14.f && at.z>=-26.f && std::abs(at.y-pivot.y)<=12.f && finite(a) && finite(b) && finite(c)) ribs.push_back({i,j,k,false});
        });
        for (const float to:{1.f,-1.f}) {
            bool any=false;
            auto beside=[&](unsigned i,unsigned j,unsigned k,V3& mid) {
                const auto a=p[i],b=p[j],c=p[k];
                if (!finite(a) || !finite(b) || !finite(c)) return false;
                mid=(a+b+c)/3.f;
                if ((mid.x-pivot.x)*to<3.f || mid.z>14.f || mid.z<-26.f || std::abs(mid.y-pivot.y)>12.f) return false;
                const V3 f=cross(b-a,c-a);
                return f.x*f.x>.16f*len2(f) && len2(vmax(a,vmax(b,c))-vmin(a,vmin(b,c)))<900.f;
            };
            V3 mid{};
            for (const auto& r:ribs) if (beside(r.i,r.j,r.k,mid)) { any=true; break; }
            if (!any) continue;

            flank.assign(cells,1e30f);
            for (auto& [i,j,k,open]:ribs) {
                const V3 lo=vmin(p[i],vmin(p[j],p[k])),hi=vmax(p[i],vmax(p[j],p[k]));
                open=((p[i].x+p[j].x+p[k].x)/3.f-pivot.x)*to>1.f;
                if (!open || !(len2(hi-lo)<1e4f)) continue;
                const float inside=(to>0 ? lo.x : -hi.x)-room;
                const float y0=lo.y+PeltGrid::halfX,y1=hi.y+PeltGrid::halfX,z0=lo.z+PeltGrid::below,z1=hi.z+PeltGrid::below;
                if (y1<0 || y0>=PeltGrid::columns || z1<0 || z0>=PeltGrid::below+PeltGrid::above) continue;
                const int firstY=int(std::max(0.f,y0)),lastY=std::min(PeltGrid::columns-1,int(y1)),lastZ=std::min(PeltGrid::below+PeltGrid::above-1,int(z1));
                for (int row=int(std::max(0.f,z0));row<=lastZ;++row)
                    for (float* q=flank.data()+row*PeltGrid::columns+firstY;q<=flank.data()+row*PeltGrid::columns+lastY;++q) *q=std::min(*q,inside);
            }
            drawRuns(to>0 ? kLeft : kRight,nullptr);
            for (int iter=0;iter<3;++iter) {
                g.target.assign(n,0.f);
                bool moved=false;
                for (const auto& [i,j,k,open]:ribs) {
                    if (!beside(i,j,k,mid)) continue;
                    if (!open) {
                        flank.assign(cells,-1e6f);
                        drawRuns(to>0 ? kLeft : kRight,nullptr);
                        for (auto& r:ribs) r.open=true;
                    }
                    const auto a=side(p[i],to),b=side(p[j],to),c=side(p[k],to);
                    const float out=clear(flank,a,b,c,vmin(a,vmin(b,c)),vmax(a,vmax(b,c)));
                    if (out<.05f || out>9.f*scale) continue;
                    for (auto v:{i,j,k}) g.target[weld[v]]=std::max(g.target[weld[v]],std::min(out,5.f*scale));
                    moved=true;
                }
                if (!moved) break;
                for (const auto& [a,b]:pass.drawPairs) g.target[weld[a]]=g.target[weld[b]]=std::max(g.target[weld[a]],g.target[weld[b]]);
                spread(.45f);
                for (size_t i=0;i<n;++i) p[i].x+=to*g.target[weld[i]]*(1.f-g.drapePin[i]);
            }
        }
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

    if (partly && !in.manualFit && !pass.tuckUnder && !draw.inner) {
        for (int z=PeltGrid::below-20;z<PeltGrid::below+PeltGrid::above;++z) {
            for (int x=0;x<PeltGrid::tilesX;++x) {
                auto* at=rear.data()+z*PeltGrid::columns+x*PeltGrid::tile;
                const auto depth=_mm_loadu_ps(at);
                const auto floor=_mm_set1_ps(g.floors[size_t(z/PeltGrid::tile)*PeltGrid::tilesX+x]);
                const auto ignore=_mm_cmpeq_ps(depth,floor);
                _mm_storeu_ps(at,_mm_or_ps(_mm_and_ps(ignore,_mm_set1_ps(-1e6f)),_mm_andnot_ps(ignore,depth)));
            }
        }
    }
}

void rideHood(Grid& g,const ClothMesh& mesh,const MaskPose& draw,const FrameInput& in) {
    if (mesh.rides.empty() || g.hood.size()!=g.adjusted.size()) return;
    const auto count=g.adjusted.size();
    g.rideMove.resize(count);
    const bool skin=draw.rest && draw.rest->size()==count && draw.weights.size()==count && in.boneMats;
    for (const auto i:mesh.rideFrom) {
        V3 move{};
        if (skin) {
            float sum;
            const V3 a=g.pins.at(draw.weights[i],(*draw.rest)[i],sum);
            if (sum>.95f && finite(g.adjusted[i])) move=g.adjusted[i]-a;
        }
        g.rideMove[i]=finite(move) && len2(move)<900.f ? move : V3{};
    }
    for (const auto& r:mesh.rides) {
        V3 move{};
        for (unsigned k=r.first;k<r.first+r.count;++k) move+=g.rideMove[mesh.rideOn[k].first]*mesh.rideOn[k].second;
        const auto q=g.hood[r.vertex];
        if (!finite(q) || q.z>1e5f) continue;
        g.cloth[r.vertex]=q;
        g.adjusted[r.vertex]=q+move;
    }
}

void clearBack(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
               const M34& inv,const MaskPose& draw,float dt,StepStats& stats,bool steady,float gearMargin) {
    const auto& binds=mesh.shapes[0].verts;
    const auto count=binds.size();
    const float scale=uniformScale(inv);
    const bool pelts=in.armour && in.hasShell && (!in.armour->peltIndices.empty() || !in.armour->skirtIndices.empty());
    if (pelts) g.pelts.gather(*in.armour,g.verts,pass);
    else pass.lastPelt.clear();
    g.adjusted=g.cloth;
    if (in.armour && in.hasShell) {
        g.boxRuns(pass.runsOf(*in.armour));
        ++pass.runAge;
    }

    if (draw.inner) g.firm.clear(); else g.firm=mesh.drawStaple;
    const bool draped=drapeCollar(g,pass,mesh,in,inv,draw,scale,dt);
    auto keepDrape=[&] {
        if (draped) for (size_t i=0;i<count;++i) if (g.drapePin[i]>0) g.adjusted[i]+=(g.drape[i]-g.adjusted[i])*g.drapePin[i];
    };
    if (draped) for (size_t i=0;i<count;++i) if (binds[i].freeWeight>0 && g.drape[i].z<1e5f) g.adjusted[i]=g.drape[i];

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
                const V3 lift=draped && g.drape[i].z<1e5f ? g.drape[i]-g.drapeFrom[i] : V3{};
                q-=lift;
                q.x=r.x+std::clamp(q.x-r.x,-9.f,9.f)*gain;
                q.z=r.z+std::clamp(q.z-r.z,-8.f,8.f)*gain;
                q.y=r.y+std::clamp(q.y-r.y,r.y<0 ? -28.f : -3.f,r.y<0 ? 3.f : 12.f)*gain;
                q+=lift;
            }

            if (!draped && r.y<0 && r.z<10 && std::abs(r.x)>7) {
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
    if (!draped && finite(nape) && nape.z>12 && nape.z<30 && std::abs(nape.x)<8 && std::abs(nape.y)<10) {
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
    keepDrape();
    limitDraw(g,pass,mesh);
    keepDrape();
    if (neck.valid) for(auto& q:g.adjusted) {
        if (q.z<13 || q.z>35) continue;
        const auto d=q-neck.base;
        const float z=q.z-std::clamp(q.z,neck.base.z,neck.mid.z+1);
        const float r=std::sqrt(std::max(0.f,5.85f*5.85f-z*z));
        const auto h=V3{d.x,d.y,0};
        if (len2(h)<r*r) q+=unitOr(h,back)*r-h;
    }

    const auto& weld=pass.drawWeld;

    for (int iteration=0;!draped && neck.valid && iteration<(steady ? 3 : 2);++iteration) {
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

    if (draped && !draw.wrapped) {
    } else if (anchor && warm.size()==count) {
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
    keepDrape();
    if (draped) g.drapeFrom=g.adjusted;
    fitSurface(g,pass,mesh,in,inv,draw,scale,pelts,draped);
    keepDrape();

    if (draped) {
        g.sum.assign(count,0.f);
        for (const auto& [a,b]:pass.drawPairs) { g.sum[a]=std::max(g.sum[a],g.drapePin[b]); g.sum[b]=std::max(g.sum[b],g.drapePin[a]); }
        for (size_t i=0;i<count;++i) if (const float k=g.sum[pass.drawWeld[i]]*(1.f-g.drapePin[i]); k>0 && finite(g.adjusted[i])) g.adjusted[i]+=(g.drapeFrom[i]-g.adjusted[i])*k;
    }
    if (in.hipGearCount > 0 && !draw.wrapped && !draw.inner && g.before.size() == count) {
        HipCapsule hipCaps[kMaxHipGear];
        const std::uint32_t nHip = buildHipCapsules(in.hipGear, in.hipGearCount, inv, scale,
                                                    (std::min(gearMargin, 0.75f) + 0.95f) * scale, 7.0f * scale,
                                                    hipCaps, kMaxHipGear);
        if (nHip > 0) {
            for (std::size_t i = 0; i < count; ++i) {
                if (binds[i].freeWeight <= 0.0f || (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
                if (!finite(g.adjusted[i]) || !finite(g.before[i]) || g.adjusted[i].y <= g.before[i].y) continue;
                const V3 rest = (pass.drawRest.size() == count && finite(pass.drawRest[i])) ? pass.drawRest[i] : g.before[i];
                float bestLy = 0.0f;
                for (std::uint32_t hI = 0; hI < nHip; ++hI) {
                    float ly = 0.0f, cy = 0.0f, px = 0.0f;
                    if (drapeOverHipCapsule(g.adjusted[i], rest, hipCaps[hI], scale, ly, cy, px) && ly > bestLy) bestLy = ly;
                }
                if (bestLy > 0.0f) g.adjusted[i].y -= std::min(g.adjusted[i].y - g.before[i].y, bestLy);
            }
        }
    }
    if (anchor) warm=g.adjusted;
    else {
        if (in.manualFit && !draw.wrapped && !draw.inner && !in.inAir && !in.riding && pass.rise<=.01f &&
            dt>0 && dt<.08f && warm.size()==count && pass.drawRest.size()==count &&
            (g.firm.empty() || g.firm.size()==count) && (mesh.drawPart.empty() || mesh.drawPart.size()==count)) {
            const float step=std::max(3.f,450.f*dt)*scale;
            for (size_t i=0;i<count;++i) {
                if (binds[i].freeWeight<.95f || pass.drawRest[i].z>=-24.f || !finite(warm[i]) ||
                    (!g.firm.empty() && g.firm[i]>0.f) || (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
                const float last=g.baseFit[i].y+warm[i].y;
                auto& y=g.adjusted[i].y;
                if (std::isfinite(last)) y=std::clamp(y,last-step,last+step);
            }
        }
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
            if (bd.freeWeight>=.6f || (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;

            const float drop=bd.tri==RenderBinding::kDirect ? mesh.dropFrac[bd.p0] :
                mesh.dropFrac[mesh.tris[3*bd.tri]]*bd.w0+mesh.dropFrac[mesh.tris[3*bd.tri+1]]*bd.w1+mesh.dropFrac[mesh.tris[3*bd.tri+2]]*bd.w2;
            if (drop>kBandDrop) continue;
            float sum;
            const V3 a=g.pins.at(draw.weights[i],(*draw.rest)[i],sum);
            if (sum<.95f) continue;
            auto& q=g.adjusted[i];

            const float loose=clamp01(bd.freeWeight/.6f);
            const float reach=scale*(kBandReach*(1.f+3.f*loose)-pass.tucked*(kBandReach*(1.f+3.f*loose)-kTuckReach-(kBandReach-kTuckReach)*std::max(clamp01((drop-.08f)/.14f),loose)));
            const float room=mesh.drawNear.empty() ? reach : std::min(reach,scale*(kBandReach+(kHoodReach-kBandReach)*mesh.drawNear[i]));
            if (!finite(a) || !finite(q)) continue;
            V3 d=q-a;
            const float l=len(d);
            if (l>room) {
                d*=room/l;
                ++stats.bandHeld;
                stats.bandFar=std::max(stats.bandFar,l);
            }
            auto& lag=pass.collarLag[i];
            if (lag.z>1e5f) lag=d;
            lag+=(d-lag)*(len2(d)>len2(lag) ? out+(follow-out)*pass.tucked : follow);

            q=a+d+(lag-d)*((1.f-clamp01(bd.freeWeight/.6f))*clamp01((kBandDrop-drop)*12.5f));
        }
    }
    keepDrape();

    if (!in.manualFit && !pass.drawSheet.empty()) {
        auto& nrm=g.sheetNormal;
        nrm.assign(count,V3{});
        auto faces=[&](const auto& ids) {
            for (size_t k=0;k+2<ids.size();k+=3) {
                const unsigned a=weld[ids[k]],b=weld[ids[k+1]],c=weld[ids[k+2]];
                const V3 f=cross(g.adjusted[b]-g.adjusted[a],g.adjusted[c]-g.adjusted[a]);
                nrm[a]+=f; nrm[b]+=f; nrm[c]+=f;
            }
        };
        faces(mesh.collarIndices); faces(mesh.contactIndices);
        g.sum.assign(count,0.f);
        for (const auto& l:pass.drawSheet) {
            nrm[l.outer]=unitOr(nrm[l.outer],back);
            const float over=dot(g.adjusted[l.inner]-g.adjusted[l.outer],nrm[l.outer])+l.gap;
            if (over<4.f*scale) g.sum[l.outer]=std::max(g.sum[l.outer],over);
        }
        g.sheetMove.assign(count,V3{});
        for (const auto& l:pass.drawSheet) g.sheetMove[l.outer]=nrm[l.outer]*g.sum[l.outer];
        for (const auto& l:pass.drawSheet) {
            const V3 d=g.adjusted[l.outer]+g.sheetMove[l.outer]-nrm[l.outer]*l.gap-g.adjusted[l.inner];
            if (finite(d) && len2(d)<64.f*scale*scale) g.sheetMove[l.inner]=d;
        }
        for (size_t i=0;i<count;++i) if (finite(g.sheetMove[weld[i]])) g.adjusted[i]+=g.sheetMove[weld[i]];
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

    auto& landed=pass.landShift;
    const bool falling=pass.rise>.01f;
    if ((falling || in.inAir) && g.before.size()==count) {
        if (falling && !in.inAir && landed.size()==count) {
            const float step=kLandSpeed*scale*std::max(dt,.001f)/std::max(pass.rise,.05f);
            for (size_t i=0;i<count;++i) {
                const float w=clamp01((binds[i].freeWeight-.5f)*2.5f);
                if (w<=0.f || !finite(landed[i])) continue;
                const V3 d=g.adjusted[i]-g.before[i]-landed[i];
                const float l=len(d);
                if (l>step) g.adjusted[i]-=d*((1.f-step/l)*w);
            }
        }
        landed.resize(count);
        for (size_t i=0;i<count;++i) landed[i]=g.adjusted[i]-g.before[i];
    } else landed.clear();

    if (!mesh.drawHold.empty()) for (size_t i=0;i<count;++i)
        if (const float h=mesh.drawHold[i]; h>0 && !mesh.drawPart[i]) g.adjusted[i]+=(g.cloth[i]-g.adjusted[i])*h;
    prev=g.adjusted;

    if (pass.tuckUnder && !draw.inner && pass.drawRest.size()==count && in.armour && in.armour->padSides()) {
        const auto& suit=*in.armour;
        const auto ease=[](float t) { t=clamp01(t); return t*t*(3.f-2.f*t); };
        float width[2]{};
        for (size_t i=0;i<count;++i) {
            const auto& r=pass.drawRest[i];
            if (!finite(r) || r.z<4.f || r.z>27.f || r.y>5.f || std::abs(r.x)>37.f ||
                (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
            width[r.x>0]=std::max(width[r.x>0],std::abs(r.x));
        }
        float gather[2]{};
        for (int j=0;j<2;++j) {
            const auto& edge=suit.pad[j];

            const float overlap=edge.inner>=9.f ? std::clamp(edge.inner-.85f,9.6f,14.f) : 11.3f;
            if (edge.outer>0 && width[j]>overlap) gather[j]=std::clamp(overlap/width[j],.42f,1.f);
        }
        for (size_t i=0;i<count;++i) {
            const V3 r=pass.drawRest[i];
            const float fraction=gather[r.x>0];
            auto& p=g.adjusted[i];
            if (!fraction || !finite(r) || !(len2(p)<1e6f && len2(g.cloth[i])<1e6f) || r.z< -34.f || r.z>39.f || std::abs(r.x)>40.f ||
                (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
            const float x=std::abs(r.x);
            const float hood=mesh.drawHold.empty() ? 1.f : 1.f-clamp01(mesh.drawHold[i]);
            const float w=hood*ease((r.z+34.f)/43.f)*ease((39.f-r.z)/11.f)*(g.firm.empty() ? 1.f : 1.f-g.firm[i]);
            const float side=ease((x-3.f)/10.f);
            const float seat=ease((r.z-1.f)/13.f)*side;
            const float neck=ease(x/3.f);
            const float newX=r.x*fraction+.09f*(p.x-r.x);
            p.x+=(newX-p.x)*w*neck;
            p.y+=(r.y-p.y)*seat*w;
            p.y-=w*ease((-r.y-4.f)/4.f)*ease((16.f-r.z)/12.f)*side*1.25f;
            p.z+=(r.z-p.z-1.3f*scale)*seat*w;
        }
    }

    if (pass.rise>.01f && !draw.inner && !mesh.fastBack && pass.drawRest.size()==count) {
        struct Band { V3 point{}; float weight=0.f; };
        struct Section { Band collar,free,next; V3 end{}; float amount=0.f; };
        Section section[5]{};
        const auto ease=[](float x) { x=clamp01(x); return x*x*(3.f-2.f*x); };
        for (size_t i=0;i<count;++i) {
            const auto r=pass.drawRest[i],p=g.adjusted[i];
            if (!finite(r) || !(len2(p)<1e6f && len2(g.cloth[i])<1e6f) || r.z< -32.f || r.z>23.f || r.y>-4.f || std::abs(r.x)>29.f ||
                (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
            const float f=r.x*.1f+2.f;
            for (int j=std::max(0,int(f));j<=std::min(4,int(f)+1);++j) {
                const float side=std::max(0.f,1.f-std::abs(f-j));
                auto add=[&](Band& row,float z,float range) {
                    const float w=side*std::max(0.f,1.f-std::abs(r.z-z)/range);
                    row.point+=p*w; row.weight+=w;
                };
                add(section[j].collar,18.f,5.f);
                add(section[j].free,-13.f,7.f);
                add(section[j].next,-25.f,7.f);
            }
        }
        for (auto& s:section) {
            if (s.collar.weight<.05f || s.free.weight<.05f || s.next.weight<.05f) continue;
            const V3 a=s.collar.point*(1.f/s.collar.weight),b=s.free.point*(1.f/s.free.weight);
            const V3 tangent=s.next.point*(1.f/s.next.weight)-b;
            s.collar.point=a;
            s.free.point=b;
            s.end=unitOr(tangent,back)*std::min(31.f,len(b-a)*1.4f);
            s.amount=ease((a.y-b.y-5.f)/9.f)*ease((b.z-a.z+23.f)/15.f)*ease(pass.rise);
        }
        for (size_t i=0;i<count;++i) {
            const auto r=pass.drawRest[i];
            auto& p=g.adjusted[i];
            if (!finite(r) || !(len2(p)<1e6f && len2(g.cloth[i])<1e6f) || r.z< -13.f || r.z>19.f || r.y>-2.f || std::abs(r.x)>29.f ||
                (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
            const float hood=mesh.drawHold.empty() ? 1.f : 1.f-clamp01(mesh.drawHold[i]);
            const float w=hood*ease((-2.f-r.y)/4.f)*ease((19.f-r.z)/9.f)*ease((r.z+13.f)/12.f);
            if (w<=0.f) continue;
            const float t=clamp01((18.f-r.z)/31.f),v=1.f-t,f=r.x*.1f+2.f;
            V3 move{};
            for (int j=std::max(0,int(f));j<=std::min(4,int(f)+1);++j) {
                const auto& s=section[j];
                if (s.amount<=0.f) continue;
                const V3 a=s.collar.point,b=s.free.point;
                const V3 start{0.f,-19.f,-17.f};
                const V3 curve=a+(b-a)*(t*t*(3.f-2.f*t))+(start*v-s.end*t)*(t*v);
                move+=(curve-p)*(s.amount*std::max(0.f,1.f-std::abs(f-j)));
            }
            p.y+=w*.94f*move.y;
            p.z+=w*.91f*move.z;
        }
    }

    const bool shoulders=!pass.tuckUnder && !in.manualFit && !draw.inner && in.armour && in.hasShell;
    auto& bolts=g.boltRear;
    bolts.clear();
    for (unsigned i=0;i<g.beltCount;++i) {
        const auto& f=g.faces[i];
        if (!in.hipGear[f.source].isBolt) continue;
        if (bolts.empty()) bolts.assign(PeltGrid::columns*(PeltGrid::below+PeltGrid::above)+3,-1e6f);
        const Bounds b(f.tri);
        const auto* v=f.tri.p;
        PeltGrid::cover<true>(v[0],v[1],v[2],b.lo,b.hi,{},{},bolts.data(),1.f);
    }
    if ((shoulders || !bolts.empty()) && weld.size()==count) {
        auto& out=g.target;
        out.assign(count,0.f);
        bool any=false;
        const auto check=[&](const auto& ids) {
            for (size_t k=0;k+2<ids.size();k+=3) {
                const auto i=ids[k],j=ids[k+1],l=ids[k+2];
                if (i>=count || j>=count || l>=count) continue;
                const V3 a=g.adjusted[i],b=g.adjusted[j],c=g.adjusted[l];
                const auto lo=vmin(a,vmin(b,c)),hi=vmax(a,vmax(b,c));
                if (!(hi.y< -2.f && lo.y> -60.f && hi.z<38.f && lo.z> -95.f && len2(hi-lo)<1600.f)) continue;
                float push=0.f;
                if (shoulders && lo.z> -20.f && hi.z<29.f && hi.y< -4.f) {
                    const V3 mid=(a+b+c)*(1.f/3.f);
                    const float w=clamp01((mid.z+16.f)*.125f)*clamp01((25.f-mid.z)*.2f)*
                        clamp01((23.f-std::abs(mid.x))*.2f)*clamp01((-mid.y-4.f)*.25f);
                    if (w>0.f) push=w*std::min(7.f*scale,PeltGrid::cover<false>(a,b,c,lo,hi,{},{},g.rear.data(),scale,.38f));
                }
                if (!bolts.empty()) push=std::max(push,PeltGrid::cover<false>(a,b,c,lo,hi,{},{},bolts.data(),scale,.4f));
                if (push<.01f) continue;
                any=true;
                for (auto v:{weld[i],weld[j],weld[l]}) out[v]=std::max(out[v],push);
            }
        };
        check(mesh.collarIndices);
        check(mesh.contactIndices);
        if (draw.patches) check(*draw.patches);
        if (any) {
            for (int r=0;r<3;++r) {
                for (const auto& [a,b]:pass.drawPairs) out[a]=out[b]=std::max(out[a],out[b]);
                for (const auto& e:pass.drawEdges) {
                    const float step=e.restLen*.42f;
                    out[e.a]=std::max(out[e.a],out[e.b]-step);
                    out[e.b]=std::max(out[e.b],out[e.a]-step);
                }
            }
            for (size_t i=0;i<count;++i) {
                auto& q=g.adjusted[i];
                if (q.y<0.f && (mesh.drawPart.empty() || !mesh.drawPart[i]))
                    q.y-=out[weld[i]]*clamp01(-q.y*.5f);
            }
        }
    }

    const auto sections=std::min({stats.clearanceCount,in.outerGearCount,kMaxOuterGear});
    if (sections && weld.size()==count) {
        pass.gearRooms.assign(sections,-1e9f);

        for (int iteration=0;iteration<5;++iteration) {
            auto& seat=g.request;
            seat.assign(count,0.f);
            bool contact=false;
            for (unsigned k=0;k<sections;++k) {
                CapeGearSlice slice;
                auto box=in.outerGear[k];
                box.half+=V3{.18f,.18f,.18f};
                if (box.tag!=stats.clearances[k].tag || !slice.load(box,inv,scale)) continue;
                const float reach=5.f*scale;
                float best=-reach;
                const auto visit=[&](const auto& ids) {
                    for(size_t i=0;i+2<ids.size();i+=3) {
                        const auto a=ids[i],b=ids[i+1],c=ids[i+2];
                        if (a>=count || b>=count || c>=count) continue;
                        const V3 x=g.adjusted[a],y=g.adjusted[b],z=g.adjusted[c];
                        if (x.y>=0 && y.y>=0 && z.y>=0) continue;
                        if (!(len2(x)<1e6f && len2(y)<1e6f && len2(z)<1e6f)) continue;

                        const bool anchor=!in.riding || pass.drawRest.size()!=count ||
                            (slice.hi.z>=-22.f && max3(pass.drawRest[a].z,pass.drawRest[b].z,pass.drawRest[c].z)>=-22.f);
                        const float needed=slice.room(x,y,z,reach,anchor ? std::min(best,-.25f*scale) : -.25f*scale);
                        if (anchor) best=std::max(best,needed);
                        if (needed<=-.25f*scale) continue;
                        contact=true;
                        const float push=std::min(needed+.25f*scale,10.f*scale);
                        for (const auto v:{weld[a],weld[b],weld[c]}) seat[v]=std::max(seat[v],push);
                    }
                };
                visit(mesh.collarIndices);
                visit(mesh.contactIndices);
                if(draw.patches) visit(*draw.patches);
                if(iteration==0 && best> -reach)pass.gearRooms[k]=best/scale+kGearGap;
            }

            if (!contact) break;
            bool moved=false;
            {
                for (int repeat=0;repeat<3;++repeat) {
                    for (const auto& [a,b]:pass.drawPairs) seat[a]=seat[b]=std::max(seat[a],seat[b]);
                    for (const auto& e:pass.drawEdges) {
                        const float falloff=e.restLen*.38f;
                        seat[e.a]=std::max(seat[e.a],seat[e.b]-falloff);
                        seat[e.b]=std::max(seat[e.b],seat[e.a]-falloff);
                    }
                }
                const bool map=g.rear.size()>=PeltGrid::columns*(PeltGrid::below+PeltGrid::above);
                for (size_t i=0;i<count;++i) {
                    const float push=seat[weld[i]];
                    auto& q=g.adjusted[i];
                    if (!(push>0.f && q.y< -3.f && q.z<39.f && len2(q)<1e6f) ||
                        (!mesh.drawPart.empty() && mesh.drawPart[i])) continue;
                    const int x=int(q.x+PeltGrid::halfX),z=int(q.z+PeltGrid::below);
                    float limit=-3.f;
                    if (map && x>=0 && x<PeltGrid::columns && z>=0 && z<PeltGrid::below+PeltGrid::above) {
                        const float depth=g.rear[z*PeltGrid::columns+x];
                        const float hem=clamp01((-q.z-24.f)*.0625f);
                        const float relax=shoulders ? clamp01((-q.z-10.f)*.1f) : 1.f;
                        const float give=relax*std::clamp(depth-12.f+6.f*hem,0.f,(4.f+8.f*hem)*scale);
                        limit=std::min(limit,-depth+give-.25f*scale);
                        if (!bolts.empty()) limit=std::min(limit,-bolts[z*PeltGrid::columns+x]-.4f*scale);
                    }

                    if (!bolts.empty() && g.target[weld[i]]>0.f) continue;
                    if (shoulders && q.z> -16.f && q.y< -4.f)
                        limit=std::min(limit,q.y+clamp01((-q.z-6.f)*.1f)*push);
                    const float step=std::clamp(limit-q.y,0.f,push);
                    moved|=step>1e-4f;
                    q.y+=step;
                }
            }
            if (!moved) break;
        }
    }

    if (!g.firm.empty()) {
        const auto& at=draped ? g.drape : g.cloth;
        for (size_t i=0;i<count;++i)
            if (const float h=g.firm[i]*(mesh.drawHold.empty() ? 1.f : 1.f-mesh.drawHold[i]); h>0 && finite(at[i]) && at[i].z<1e5f)
                g.adjusted[i]+=(at[i]-g.adjusted[i])*h;
    }
    rideHood(g,mesh,draw,in);
    for(size_t i=0;i<count;++i) {
        const auto& b=binds[i];
        const auto delta=g.adjusted[i]-g.cloth[i];
        const float h2=len2(delta);
        if (!(h2>.000001f) || (g.cloth[i].z>44 && !draw.wrapped) || (!mesh.drawPart.empty() && mesh.drawPart[i]==ClothMesh::kHoodUp)) continue;
        auto offset=pass.refToSkin.vec(delta);
        if (b.freeWeight<=0) {
            M34 pose{};
            __m128 rows[3]={_mm_loadu_ps(pose.m[0]),_mm_loadu_ps(pose.m[1]),_mm_loadu_ps(pose.m[2])};
            float sum=0;
            const auto& sk=draw.weights[i];
            for(int k=0;k<4;++k) {
                if (!(sk.w[k]>0) || sk.bone[k]>=in.boneMatCount || !in.boneMats) continue;
                sum+=sk.w[k];
                const auto& m=in.boneMats[sk.bone[k]];
                for(int r=0;r<3;++r) rows[r]=_mm_add_ps(rows[r],_mm_mul_ps(_mm_sub_ps(_mm_loadu_ps(m.m[r]),rows[r]),_mm_set1_ps(sk.w[k]/sum)));
            }
            for(int r=0;r<3;++r) _mm_storeu_ps(pose.m[r],rows[r]);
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

void PosePinned(const ClothMesh& mesh,const PinPose& pins,const M34& refToSkin,
                const std::vector<BoneSkin4>& weightsOf,const std::vector<V3>* skin,std::vector<V3>& cloth) {
    const auto& bindings=mesh.shapes[0].verts;
    for (size_t i=0;i<bindings.size();++i) {
        if (bindings[i].freeWeight>0) continue;
        const V3 bind=skin ? (*skin)[i] : refToSkin.point(cloth[i]);
        float sum;
        const V3 q=pins.at(weightsOf[i],bind,sum);
        cloth[i]=sum>.95f ? q : V3{0,0,1e6f};
    }
}

void finishDraw(Grid& g,FaceContact& pass,const ClothMesh& mesh,const FrameInput& in,
                   const M34& inv,const MaskPose& draw,StepStats& stats,float dt,const SimParams& p) {
    if (mesh.shapes.empty()) return;
    const auto& bindings=mesh.shapes[0].verts;
    if (bindings.size()!=draw.weights.size() || (draw.skin && draw.skin->size()!=bindings.size())) return;

    if (mesh.layerPairs.empty() && mesh.peltOffset.empty() && std::all_of(bindings.begin(),bindings.end(),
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

    g.pins.load(in,inv);
    PosePinned(mesh,g.pins,pass.refToSkin,draw.weights,draw.skin,g.cloth);

    if (!mesh.drawPart.empty()) {
        g.hood.resize(bindings.size());
        for (size_t i=0;i<bindings.size();++i)
            if (mesh.drawPart[i]) { g.hood[i]=g.cloth[i]; g.cloth[i]={0,0,1e6f}; }
    }
    if (draw.guardBack && p.faceContacts && (in.armour || draw.inner)) {
        g.before=g.cloth;
        clearBack(g,pass,mesh,in,inv,draw,dt,stats,p.steadyShoulders,p.gearMargin);
        turnNormals(g,pass,mesh,draw.patches);
    } else {
        pass.previousFit.clear();
        pass.poseSamples.clear();
        pass.warmStart.clear();
        pass.shoulderRest.clear();

    }
    if (pass.keepDrawn) {
        pass.drawn=g.cloth;
        if (!mesh.drawPart.empty())
            for (size_t i=0;i<bindings.size();++i) if (mesh.drawPart[i] && g.cloth[i].z>1e5f) pass.drawn[i]=g.hood[i];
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
    if (!p.outerGearSandwich) return;
    const auto n=std::min({stats.clearanceCount,in.outerGearCount,kMaxOuterGear});
    if (gearRooms.size()!=n) return;
    for (unsigned i=0;i<n;++i) {
        auto& c=stats.clearances[i];
        if (c.tag==in.outerGear[i].tag && gearRooms[i]>c.neededOutward)
            c.neededOutward=std::min(gearRooms[i],p.gearMaxOffset);
    }
}

void DrawnCape(const ClothMesh& mesh,const std::vector<V3>& pos,const std::vector<V3>& normal,const M34& refToSkin,
               const FrameInput& in,const std::vector<BoneSkin4>& weights,const std::vector<V3>* skin,std::vector<V3>& out) {
    out.clear();
    M34 inv;
    if (mesh.shapes.empty() || !invertAffine(in.spine2World,inv)) return;
    const auto n=mesh.shapes[0].verts.size();
    if (weights.size()!=n || (skin && skin->size()!=n) || pos.size()!=mesh.restPos.size() || normal.size()!=pos.size()) return;
    thread_local std::vector<V3> nrm,tan;
    mesh.reconstructShape(0,pos,normal,out,nrm,tan);
    PinPose pins;
    pins.load(in,inv);
    PosePinned(mesh,pins,refToSkin,weights,skin,out);
}

bool FaceContact::seat(const ClothMesh& mesh,const FrameInput& in) {
    const auto n=mesh.rivets.size();
    if (!n || mesh.shares.size()!=mesh.shapes[0].verts.size() || !in.armour || !in.armour->faces) {
        if (!seats.empty()) dropSeats();
        return false;
    }
    if (seats.size()==n && carried.size()==mesh.restPos.size() && seatOf.lock()==in.armour)
        return std::find(gripped.begin(),gripped.end(),1)!=gripped.end();
    seatOf=in.armour;
    seats.assign(n,{});
    gripped.assign(n,0);
    const auto& fixed=in.armour->indices; const auto& furs=in.armour->peltIndices;
    const auto faces=in.armour->facesFor(in.hasBindAlign ? in.bindAlign : in.armour->restTurn,tuckUnder);
    for (size_t i=0;i<n;++i) {
        ArmourFaces::Hit hit;
        if (!faces.nearest(mesh.rivets[i].at,kSeatReach,hit)) continue;
        const bool fur=3*size_t(hit.face)>=fixed.size();
        const auto& ids=fur ? furs : fixed;
        const size_t at=3*size_t(hit.face)-(fur ? fixed.size() : 0);
        if (at+2>=ids.size()) continue;
        const auto* t=ids.data()+at;
        seats[i]={{t[0],t[1],t[2]},hit.u,hit.v,hit.at,true};
        gripped[i]=1;
    }
    for (bool more=true;more;) {
        more=false;
        for (size_t i=0;i<n;++i) if (!gripped[i])
            for (const auto j:{mesh.rivets[i].before,mesh.rivets[i].after}) if (j<n && gripped[j]) { gripped[i]=1; more=true; break; }
    }
    carried.assign(mesh.restPos.size(),0.f);
    const auto& binds=mesh.shapes[0].verts;
    bool any=false;
    for (size_t i=0;i<binds.size();++i) {
        const auto& b=binds[i];
        if (b.tri!=RenderBinding::kDirect || b.p0>=carried.size()) continue;
        const auto& s=mesh.shares[i];
        float whole=0.f;
        for (size_t k=0;k<s.part.size();++k) if (s.part[k]>0.f && gripped[s.of[k]]) whole+=s.part[k];
        if (!mesh.hold.empty()) whole*=1.f-mesh.hold[b.p0];
        carried[b.p0]=std::max(carried[b.p0],clamp01(whole));
        any|=whole>0.f;
    }
    return any || std::find(gripped.begin(),gripped.end(),1)!=gripped.end();
}

void FaceContact::reshape(const std::vector<V3>& move) {
    dropSeats();
    drawEdges.clear(); drawWeld.clear();
    turnRoot.clear(); turnSide.clear();
    landShift.clear();
    pairOf=nullptr;
    drawFresh=false;
    reuseTime=1.f;
    const auto along=[&](std::vector<V3>& v) {
        if (v.size()!=move.size()) { v.clear(); return; }
        for (std::size_t i=0;i<v.size();++i) v[i]+=move[i];
    };
    along(previousFit);
    along(shoulderRest);
    if (warmIsPosition) along(warmStart);
}

void FaceContact::solve(const ClothMesh& mesh, const FrameInput& in, const SimParams& p, float dt, StepStats& stats, const MaskPose* draw) {
    gearRooms.clear();
    drawFresh=false;
    drawn.clear();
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
        beltLift.assign(pos.size(),0.f);
    }
    if (beltLift.size()!=pos.size()) beltLift.assign(pos.size(),0.f);
    need.assign(pos.size(),0.f);
    beltNeed.assign(pos.size(),0.f);
    thread_local Grid grid;
    const bool projected=draw && draw->guardBack && p.faceContacts && in.armour;
    const bool mapsOnly=projected && !(p.hideClippingArmor && draw->maskArmor);
    if (in.armour && in.hasShell) {
        const bool fresh=runSurface.lock()!=in.armour;
        runSurface=in.armour;
        if (!in.armour->runs.fits(*in.armour) && (fresh || !ownRuns.fits(*in.armour))) ownRuns.cut(*in.armour);
        if (const auto count=runsOf(*in.armour).count(); fresh || runSeen.size()!=count) runSeen.assign(count,255);
    }
    grid.fill(in,inv,*this,std::min(p.gearMargin,.65f)*scale,mapsOnly);
    stats.surfaceFaces=std::uint32_t(grid.faces.size()+(mapsOnly ? (in.armour->indices.size()+in.armour->skirtIndices.size())/3 : 0)+(in.armour && in.hasShell ? in.armour->peltIndices.size()/3 : 0));
    if (!p.faceContacts) {
        std::fill(lift.begin(),lift.end(),0.f); std::fill(beltLift.begin(),beltLift.end(),0.f); collarOffset.clear(); reuseTime=1.f;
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
        if (b.tri==RenderBinding::kDirect) {
            grid.cloth[i]=posed[b.p0];
            if (mesh.peltOffset.size()==binds.size()) grid.cloth[i]+=mesh.peltOffset[i];
        }
        else {
            const auto* t=mesh.tris.data()+3*b.tri;
            const auto n=unitOr(normal[t[0]]*b.w0+normal[t[1]]*b.w1+normal[t[2]]*b.w2,back);
            grid.cloth[i]=posed[t[0]]*b.w0+posed[t[1]]*b.w1+posed[t[2]]*b.w2+n*b.normalOff;
        }
    }
    const bool smoothBelt = mesh.restPos.size() >= 32;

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
            if (pinned ? (box.hi.z< -8 || box.lo.z>35) : box.lo.y>0.f) continue;
            const V3 mid=(cloth.p[0]+cloth.p[1]+cloth.p[2])/3.f;
            V3 dir=pinned ? outward(mid) : back;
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
                else if (mesh.freeWeight[k]>0) {
                    if (belt && smoothBelt) beltNeed[k]=std::max(beltNeed[k],amount);
                    else need[k]=std::max(need[k],amount);
                }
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
    if (stats.beltHits && smoothBelt) {
        const std::size_t np = mesh.restPos.size();
        thread_local std::vector<float> rawBelt, tmpBelt;
        thread_local std::vector<std::uint16_t> bDeg;
        rawBelt = beltNeed;
        const int spreadPasses = (np > 2000) ? 6 : 4;
        for (int pass=0; pass<spreadPasses; ++pass) {
            bool changed=false;
            for (const auto& e:mesh.structEdges) {
                if (mesh.freeWeight[e.a]<=0 || mesh.freeWeight[e.b]<=0) continue;
                const float step=.55f*e.restLen;
                if (beltNeed[e.a]>beltNeed[e.b]+step && beltNeed[e.a]>1.6f*scale) {
                    beltNeed[e.b]=beltNeed[e.a]-step;
                    changed=true;
                } else if (beltNeed[e.b]>beltNeed[e.a]+step && beltNeed[e.b]>1.6f*scale) {
                    beltNeed[e.a]=beltNeed[e.b]-step;
                    changed=true;
                }
            }
            if (!changed) break;
        }
        bDeg.assign(np, 0);
        for (const auto& e:mesh.structEdges) {
            if (mesh.freeWeight[e.a]>0 && mesh.freeWeight[e.b]>0) {
                ++bDeg[e.a];
                ++bDeg[e.b];
            }
        }
        for (int pass=0; pass<4; ++pass) {
            tmpBelt.assign(np, 0.f);
            for (const auto& e:mesh.structEdges) {
                if (mesh.freeWeight[e.a]<=0 || mesh.freeWeight[e.b]<=0) continue;
                tmpBelt[e.a]+=beltNeed[e.b];
                tmpBelt[e.b]+=beltNeed[e.a];
            }
            for (std::size_t i=0; i<np; ++i) {
                if (mesh.freeWeight[i]<=0 || bDeg[i]==0) continue;
                const float avg=tmpBelt[i]/float(bDeg[i]);
                const float next=beltNeed[i]+(avg-beltNeed[i])*.50f;
                beltNeed[i]=std::max(next, rawBelt[i]);
            }
        }
    }

    if ((!smoothBelt && stats.beltHits) || stats.skirtHits) {
        const int spreadPasses = (stats.beltHits && mesh.restPos.size() > 2000) ? 6 : 3;
        for (int pass=0;pass<spreadPasses;++pass) {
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
    const float cDt=std::clamp(dt,.001f,.08f);
    const float decay=std::exp(-cDt/.050f);
    const float bIn=1.f-std::exp(-cDt/.055f);
    const float bOut=1.f-std::exp(-cDt/.140f);
    const float bDead=.04f*scale;
    const float bInLim=24.f*scale*cDt;
    const float bOutLim=14.f*scale*cDt;
    for(std::size_t i=0;i<pos.size();++i) {
        lift[i]=std::max(need[i],lift[i]*decay);
        if (lift[i]<.001f) lift[i]=0.f;
        if (smoothBelt) {
            float diff=beltNeed[i]-beltLift[i];
            if (std::fabs(diff)<bDead) diff=0.f;
            const bool rising=diff>0.f;
            const float lim=rising ? bInLim : bOutLim;
            const float step=std::clamp(diff*(rising ? bIn : bOut), -lim, lim);
            beltLift[i]+=step;
            if (beltLift[i]<.001f) beltLift[i]=0.f;
        }
        const float total=std::max(lift[i], smoothBelt ? beltLift[i] : 0.f);
        if (total<.001f) continue;
        active=true;
        pos[i].y-=total;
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
