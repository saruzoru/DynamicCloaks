// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <format>
#include <string>
#include <unordered_set>
#include <vector>
#include <cmath>
#include <cstring>
#include <type_traits>

namespace dcp::fits {
using U = std::uint64_t;
inline U checksum(const void* data,size_t bytes) {
    U h=14695981039346656037ull;
    const auto* p=static_cast<const unsigned char*>(data);
    for(size_t i=0;i<bytes;++i) h=(h^p[i])*1099511628211ull;
    return h;
}
inline U hash(std::string s) {
    U h=14695981039346656037ull;
    for (unsigned char c:s) {
        if (c>='A' && c<='Z') c+=32;
        h=(h^c)*1099511628211ull;
    }
    return h;
}
inline bool shapeName(U expected,const char* value) {
    std::string name(value);
    if(hash(name)==expected) return true;
    if(!name.ends_with("_0")) return false;
    name.back()='1';
    return hash(name)==expected;
}
inline U armorKey(bool female,std::string s) {
    for (auto& c:s) {
        if (c=='/') c='\\';
        if (c>='A' && c<='Z') c+=32;
    }
    while (!s.empty() && s.front()=='\\') s.erase(0,1);
    if (s.starts_with("data\\meshes\\")) s.erase(0,5);
    if (s.starts_with("meshes\\")) s.erase(0,7);
    if (s.ends_with("_0.nif")) s[s.size()-5]='1';
    return hash((female?"F-":"M-")+s);
}
inline U triangle(unsigned a,unsigned b,unsigned c) {
    if(a>b) std::swap(a,b);
    if(b>c) std::swap(b,c);
    if(a>b) std::swap(a,b);
    return (U(a)<<32)|(U(b)<<16)|c;
}
template<class T> U topology(const std::vector<T>& ids) {
    U h=0;
    for (size_t i=2;i<ids.size();i+=3) {
        U x=triangle(ids[i-2],ids[i-1],ids[i]);
        x=(x^(x>>30))*0xbf58476d1ce4e5b9ull;
        x=(x^(x>>27))*0x94d049bb133111ebull;
        h+=x^(x>>31);
    }
    return h;
}

inline bool partitionLocal(const std::uint16_t* map,size_t vertices,
                           const std::uint16_t* ids,size_t n) {
    if (!map || !vertices || !ids || !n || *std::max_element(ids,ids+n)>=vertices) return false;
    std::vector<unsigned char> owned(vertices);
    for (size_t i=0;i<vertices;++i) if (map[i]<vertices) owned[map[i]]=1;
    return std::any_of(ids,ids+n,[&](auto v){return !owned[v];});
}

template<class V> void dropFiller(V& ids) {
    while (ids.size()>=6 && std::equal(ids.end()-3,ids.end(),ids.end()-6)) ids.resize(ids.size()-3);
}
struct Mask {
    U name=0,top=0;
    unsigned nv=0;
    std::unordered_set<U> faces;
    bool apply(std::vector<std::uint16_t>& ids) const {
        bool changed=false;
        for(size_t i=2;i<ids.size();i+=3)
            if(faces.contains(triangle(ids[i-2],ids[i-1],ids[i]))) {
                ids[i]=ids[i-1]=ids[i-2];
                changed=true;
            }
        return changed;
    }
};

struct LiveIndices {
    std::vector<std::pair<U,unsigned>> lookup;
    std::vector<std::uint16_t> draw;
    std::vector<unsigned> hidden,next;
    void init(const std::vector<std::uint16_t>& ids) {
        draw=ids;
        hidden.clear();
        lookup.clear();
        lookup.reserve(ids.size()/3);
        for (unsigned i=0;i+2<ids.size();i+=3)
            lookup.emplace_back(triangle(ids[i],ids[i+1],ids[i+2]),i);
        std::sort(lookup.begin(),lookup.end());
    }

    bool update(const std::vector<std::uint16_t>& ids,const std::vector<U>& hits) {
        next.clear();
        for(auto key:hits) {
            auto it=std::lower_bound(lookup.begin(),lookup.end(),std::pair<U,unsigned>{key,0});
            for (;it!=lookup.end() && it->first==key;++it) next.push_back(it->second);
        }
        if (next==hidden) return false;
        for (auto i:hidden) { draw[i+1]=ids[i+1]; draw[i+2]=ids[i+2]; }
        for (auto i:next) draw[i+1]=draw[i+2]=ids[i];
        next.swap(hidden);
        return true;
    }
};
struct Header { unsigned magic,n,m,flags; U armor,top; };
struct MaskHeader { U name; unsigned nv,count; U top; };
static_assert(sizeof(Header)==32 && sizeof(MaskHeader)==24);

struct Check {
    MaskHeader id{};
    float samples[2][32][3]{};
    bool changesWithWeight() const {
        const double threshold=4*(.012+.00002*std::sqrt(double(id.nv)));
        for(int i=0;i<32;++i) for(int k=0;k<3;++k)
            if(std::abs(double(samples[1][i][k])-samples[0][i][k])>threshold) return true;
        return false;
    }
    template<class V> bool matches(const std::vector<V>& pos,float weight,float* effective=nullptr,bool infer=true) const {
        double sums[32][3]{};
        for(unsigned i=0;i<pos.size();++i) {
            unsigned j=i+1;
            j=(j^(j>>16))*0x7feb352du;
            j=(j^(j>>15))*0x846ca68bu;
            j^=j>>16;
            double sign=(j&32)?-1.:1.;
            auto& row=sums[j&31];
            row[0]+=sign*pos[i].x;
            row[1]+=sign*pos[i].y;
            row[2]+=sign*pos[i].z;
        }
        const double tolerance=.012+.00002*std::sqrt(double(pos.size()));

        auto valid=[&](float w) {
            for (int i=0;i<32;++i) for(int k=0;k<3;++k) {
                const double lo=samples[0][i][k],hi=samples[1][i][k];
                if (!(std::abs(sums[i][k]-(lo+(hi-lo)*w))<=tolerance)) return false;
            }
            if (effective) *effective=w;
            return true;
        };
        if (valid(weight)) return true;
        if (!infer) return false;
        double xy=0,xx=0;
        for (int i=0;i<32;++i) for(int k=0;k<3;++k) {
            const double lo=samples[0][i][k],d=double(samples[1][i][k])-lo;
            xy+=(sums[i][k]-lo)*d;
            xx+=d*d;
        }
        return xx>1e-8 && valid(float(std::clamp(xy/xx,0.,1.)));
    }
};

struct ArmorBlend {
    float weight=-1.f;
    bool conflict=false;
    unsigned matchedParts=0,matchedVerts=0;
    MaskHeader waistFur{};

    template<class V> bool matchPart(const Check& check,const std::vector<V>& pos,
                                     float w,float* effective) {
        if (pos.size()!=check.id.nv) return false;
        if (check.matches(pos,w,effective)) return true;
        if (check.id.name==hash("Fur") && !pos.empty() &&
            std::all_of(pos.begin(),pos.end(),[](const V& p) {
                return std::abs(p.x)<36.f && std::abs(p.y)<36.f && p.z>42.f && p.z<90.f;
            })) waistFur=check.id;
        return false;
    }
    void observe(const Check& check,float w) {
        ++matchedParts;
        matchedVerts+=check.id.nv;
        if(!check.changesWithWeight()) return;
        if(weight<0.f) weight=w;
        else if(std::abs(weight-w)>.002f) conflict=true;
    }
};

template<class V> struct Fit {
    std::vector<V> delta;
    std::vector<V> deltaSlope;
    Check capeCheck;
    std::vector<Mask> masks;
    std::vector<Check> armorChecks;

    bool painted=false;
    unsigned flags=0;
    float meshWeight=0;
    float targetWeight=0;

    bool canRefitWaistFur(const ArmorBlend& armor) const {
        if (armorChecks.size()!=1 || (flags&7u) || painted || !masks.empty() ||
            armor.conflict || !(armor.weight>=0.f && armor.weight<=1.f) ||
            armor.matchedParts<2) return false;
        const auto& id=armorChecks.front().id;
        return id.name==hash("Fur") && id.nv && armor.matchedVerts>id.nv &&
               armor.waistFur.name==id.name && armor.waistFur.nv==id.nv &&
               armor.waistFur.top==id.top;
    }

    bool retarget(const std::filesystem::path& folder,const std::vector<V>& pos,const ArmorBlend& armor) {
        static_assert(sizeof(V)==12 && std::is_trivially_copyable_v<V>);
        const float step=armor.weight-meshWeight;
        if(armor.conflict || !(armor.weight>=0 && armor.weight<=1) || std::abs(step)<.0001f ||
           targetWeight!=meshWeight || !armorChecks.empty() || pos.empty() || pos.size()!=delta.size() ||
           pos.size()!=capeCheck.id.nv || (!deltaSlope.empty() && deltaSlope.size()!=pos.size())) return false;
        const U top=capeCheck.id.top;
        const auto file=folder/std::format("{:016x}-{:016x}.dcw",top,checksum(capeCheck.samples,sizeof capeCheck.samples));
        struct WeightHeader { std::uint32_t magic,n; U topology; };
        static_assert(sizeof(WeightHeader)==16);
        const size_t bytes=sizeof(WeightHeader)+sizeof(V)*pos.size();
        std::ifstream in(file,std::ios::binary|std::ios::ate);
        if(!in || in.tellg()!=std::streamoff(bytes+sizeof(U))) return false;
        in.seekg(0);
        std::vector<char> raw(bytes);
        U expected=0;
        if(!in.read(raw.data(),bytes) || !in.read(reinterpret_cast<char*>(&expected),sizeof(expected)) ||
           checksum(raw.data(),bytes)!=expected) return false;
        WeightHeader h{};
        std::memcpy(&h,raw.data(),sizeof h);
        if(h.magic!=0x31574344 || h.n!=pos.size() || h.topology!=top) return false;
        std::vector<V> low(pos.size()),high(pos.size()),adjusted(pos.size());
        const auto bounded=[](const V& v){ return v.x*v.x+v.y*v.y+v.z*v.z<=1600.f; };
        for(size_t i=0;i<pos.size();++i) {
            V shift;
            std::memcpy(&shift,raw.data()+sizeof h+sizeof(V)*i,sizeof(V));
            if(!bounded(shift)) return false;
            low[i]=pos[i]-shift*meshWeight;
            high[i]=pos[i]+shift*(1.f-meshWeight);

            if(!deltaSlope.empty()) shift+=deltaSlope[i];
            adjusted[i]=delta[i]+shift*step;
            if(!bounded(adjusted[i])) return false;
        }
        if(!capeCheck.matches(low,0.f,nullptr,false) || !capeCheck.matches(high,1.f,nullptr,false)) return false;
        delta.swap(adjusted);
        targetWeight=armor.weight;
        return true;
    }

    bool load(const std::filesystem::path& file,U armor,U top,const std::vector<V>& pos,float w) {
        static_assert(sizeof(V)==12 && std::is_trivially_copyable_v<V>);
        std::ifstream in(file,std::ios::binary|std::ios::ate);
        if(!in || in.tellg()>8388608 || in.tellg()<48 || !(w>=0 && w<=1)) return false;
        std::vector<char> raw(static_cast<size_t>(in.tellg()));
        in.seekg(0);
        if(!in.read(raw.data(),raw.size())) return false;
        size_t bytes=raw.size()-8,at=0;
        U expected=0;
        std::memcpy(&expected,raw.data()+bytes,8);
        if(checksum(raw.data(),bytes)!=expected) return false;
        auto read=[&](void* p,size_t n) {
            if(n>bytes-at) return false;
            std::memcpy(p,raw.data()+at,n);
            at+=n;
            return true;
        };
        Header h{};
        unsigned groups=0;
        Check cape;
        if(!read(&h,sizeof h) || h.magic!=0x33464344 || !h.n || h.n!=pos.size() || h.n>65535 ||
            h.armor!=armor || h.top!=top || h.m>128 || h.flags>31 || !(h.flags&24) ||
            (h.m && !(h.flags&1)) || !read(&groups,4) || !groups || groups>128 ||
            !read(cape.samples,sizeof cape.samples) || !cape.matches(pos,w,&w)) return false;
        Fit pending;
        pending.flags=h.flags;
        pending.meshWeight=pending.targetWeight=w;
        pending.capeCheck=cape;
        pending.capeCheck.id.nv=h.n;
        pending.capeCheck.id.top=top;
        pending.armorChecks.resize(groups);
        for(auto& check:pending.armorChecks) {
            auto& b=check.id;
            if(!read(&b,sizeof b) || !b.nv || b.nv>65535 || b.count!=32 ||
               !read(check.samples,sizeof check.samples)) return false;
        }
        for(unsigned bit : {8u,16u}) if(h.flags&bit) {
            std::vector<V> offsets(h.n);
            if(!read(offsets.data(),sizeof(V)*h.n)) return false;
            for(auto& v:offsets) if(!(v.x*v.x+v.y*v.y+v.z*v.z<=1600.f)) return false;
            if(pending.delta.empty()) pending.delta=std::move(offsets);
            else {
                for(size_t i=0;i<h.n;++i) {
                    offsets[i]=offsets[i]-pending.delta[i];
                    pending.delta[i]+=offsets[i]*w;
                }
                pending.deltaSlope=std::move(offsets);
            }
        }
        unsigned total=0;
        for(unsigned j=0;j<h.m;++j) {
            MaskHeader b{};
            if(!read(&b,sizeof b) || !b.count || b.count>500000-total ||
               std::none_of(pending.armorChecks.begin(),pending.armorChecks.end(),[&](const auto& c){
                  return c.id.nv==b.nv && c.id.name==b.name && c.id.top==b.top;
               })) return false;
            total+=b.count;
            Mask mask{b.name,b.top,b.nv,{}};
            for(unsigned k=0;k<b.count;++k) {
                std::uint16_t t[3];
                if(!read(t,sizeof t) || std::max({t[0],t[1],t[2]})>=b.nv) return false;
                mask.faces.insert(triangle(t[0],t[1],t[2]));
            }
            pending.masks.push_back(std::move(mask));
        }
        unsigned keep=0;
        if(!read(&keep,4) || keep>500000 || bytes-at!=size_t(keep)*4) return false;
        pending.painted=keep!=0;
        *this=std::move(pending);
        return true;
    }
};
}
