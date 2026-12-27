// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "cape_draw.h"
#include <cstdio>

using namespace dc;
using namespace dc::cut;
using dcp::fits::triangle;

namespace {
int failures=0;
#define CHECK_DRAW(expr) do { if (!(expr)) { std::printf("FAILED line %d: %s\n",__LINE__,#expr); ++failures; } } while (false)

struct Cut {
    std::vector<U32> tris{0,5,6,0,2,3,0,6,2},from{0,1,0};
    std::vector<Cutter::Tail> tail{{0,1,.5f},{4,1,.5f},{1,2,.25f},{0,2,.5f}};
    std::vector<U8> changed{1,0};
};
const std::vector<U32> primary{0,1,2,0,2,3};
const CapeDraw::Lists parts{{2,3,0},{2,1,0}};
const Layout format{44,16,Layout::kNo,20,24,28,32,Layout::kNo,true};

std::vector<U8> block(U32 count) {
    std::vector<U8> bytes(count*format.stride);
    for (U32 i=0;i<count;++i) {
        U8* v=bytes.data()+i*format.stride;
        const float u=i%4==1 || i%4==2 ? 1.f : 0.f;
        const float t=i%4>1 ? 1.f : 0.f;
        const float p[4]{4*u,4*t,float(i/4),u};
        std::memcpy(v,p,16);
        const U16 h[2]{toHalf(u),toHalf(t)};
        std::memcpy(v+16,h,4);
        v[20]=U8(200*u); v[25]=U8(200*(1-u)); v[30]=U8(200*u);
        const U16 w=toHalf(1);
        std::memcpy(v+32,&w,2); v[40]=U8(10+i);
    }
    return bytes;
}
V3 point(const std::vector<U8>& bytes,U32 id) {
    V3 v;
    std::memcpy(&v,bytes.data()+id*format.stride,sizeof(v));
    return v;
}
float area(const std::vector<U8>& bytes,const std::vector<U16>& ids,std::size_t i,std::size_t n) {
    float a=0;
    for (std::size_t j=i;j<i+n;++j) {
        const auto p=point(bytes,ids[j*3]);
        a+=.5f*cross(point(bytes,ids[j*3+1])-p,point(bytes,ids[j*3+2])-p).z;
    }
    return a;
}
void verify(const CapeDraw& d) {
    std::size_t total=0;
    for (std::size_t p=0;p<d.draw.size();++p) {
        const auto& ids=d.draw[p];
        total+=ids.size()/3;
        CHECK_DRAW(ids.size()%3==0 && 3*d.from[p].size()<=ids.size());
        for (std::size_t i=0;i<ids.size();++i) {
            CHECK_DRAW(ids[i]<ids.size() && ids[i]<d.count+d.tail.size());
            if (i>=3*d.from[p].size()) CHECK_DRAW(ids[i]==0);
        }
    }
    CHECK_DRAW(total<65535 && d.count+d.tail.size()<=d.vertexCapacity);
}
}

int main() {
    CapeDraw d;
    if (!d.build(format,4,parts,4,primary)) return 1;
    const auto whole=d.draw;
    verify(d);
    Cut cut;
    CHECK_DRAW(d.frame(&cut));
    verify(d);
    CHECK_DRAW(d.from[0].size()==1 && d.from[1].size()==2 && d.from[1][0]==0 && d.from[1][1]==0);
    CHECK_DRAW(d.draw[0]==whole[0] && d.tail.size()==3);
    auto bytes=block(4);
    const auto original=bytes;
    CHECK_DRAW(d.pack(bytes));
    CHECK_DRAW(bytes.size()==7*format.stride && std::equal(original.begin(),original.end(),bytes.begin()));
    CHECK_DRAW(area(bytes,d.draw[0],0,1)==8 && area(bytes,d.draw[1],0,2)==-7.5f);
    const U32 k=d.draw[1][2];
    CHECK_DRAW(len2(point(bytes,k)-V3{3,0,0})==0);
    const auto* v=bytes.data()+k*format.stride;
    U16 uv,w; float bx;
    std::memcpy(&bx,v+12,4); std::memcpy(&uv,v+16,2); std::memcpy(&w,v+32,2);
    CHECK_DRAW(bx==.75f && fromHalf(uv)==.75f && v[20]==150 && v[25]==50 && v[30]==150);
    CHECK_DRAW(v[40]==11 && v[41]==10 && fromHalf(w)==.75f);

    for (int t=0;t<60;++t) {
        const float x=float(t+1);
        std::memcpy(bytes.data()+format.stride,&x,4);
        CHECK_DRAW(d.frame(&cut) && d.pack(bytes));
        CHECK_DRAW(point(bytes,d.draw[1][2]).x==.75f*x);
    }
    CHECK_DRAW(d.frame(&cut,{triangle(0,2,1)}) && d.tail.empty() && d.from[1].empty());
    CHECK_DRAW(d.pack(bytes) && bytes.size()==4*format.stride);
    CHECK_DRAW(d.frame(nullptr) && d.draw==whole && d.tail.empty());

    Cut hidden;
    hidden.tris.clear(); hidden.from.clear();
    CHECK_DRAW(d.frame(&hidden,{triangle(2,0,3)}) && d.from[0].empty() && d.from[1].empty());
    verify(d);

    Cut bad=cut;
    bad.tail[0].a=4;
    CHECK_DRAW(!d.frame(&bad,{triangle(2,0,3)}) && d.from[0].empty() && d.draw[1]==whole[1] && d.tail.empty());
    bad=cut; bad.from[0]=99;
    CHECK_DRAW(!d.frame(&bad) && d.draw==whole);
    bad=cut; bad.tris[2]=9999;
    CHECK_DRAW(!d.frame(&bad) && d.draw==whole);
    bad=cut; bad.tail[1].t=1.1f;
    CHECK_DRAW(!d.frame(&bad) && d.draw==whole);
    bad=cut;
    for (std::size_t i=0;i<d.draw[1].size();++i) {
        bad.from.push_back(0);
        bad.tris.insert(bad.tris.end(),{0,1,2});
    }
    CHECK_DRAW(!d.frame(&bad) && d.draw==whole && d.tail.empty());

    const CapeDraw::Lists shell{{0,1,2,4,6,5,8,1,2,0,2,3,0,4,7}};
    const std::vector<U32> links{0,1,2,3,0,1,2,3,0,1,2,3};
    if (!d.build(format,12,shell,4,primary,links)) return 1;
    const auto complete=d.draw;
    CHECK_DRAW(d.frame(&cut,{}, {triangle(0,4,7)}));
    verify(d);
    bytes=block(12);
    CHECK_DRAW(d.pack(bytes) && d.from[0].size()==7);
    CHECK_DRAW(area(bytes,d.draw[0],0,2)==7.5f && area(bytes,d.draw[0],2,2)==-7.5f);
    CHECK_DRAW(point(bytes,d.draw[0][7]).z==1);
    CHECK_DRAW(d.draw[0][12]==8 && point(bytes,d.draw[0][13]).z==.5f);
    CHECK_DRAW(d.frame(&cut,{triangle(1,2,0)},{triangle(7,0,4)}) && d.tail.empty() && d.from[0].size()==1);
    CHECK_DRAW(d.from[0][0]==3 && d.frame(nullptr) && d.draw==complete);
    verify(d);
    const std::vector<float> levels={0,0,40,40};
    CHECK_DRAW(d.setParts(levels,10,true,false));
    CHECK_DRAW(d.frame(&cut,{}, {triangle(0,4,7)}));
    verify(d);
    bytes=block(12);
    CHECK_DRAW(d.pack(bytes) && !d.from[0].empty());
    for (std::size_t i=0;i<3*d.from[0].size();++i) CHECK_DRAW(point(bytes,d.draw[0][i]).y<=1.001f);
    CHECK_DRAW(d.setParts(levels,10,false,true) && d.frame(nullptr));
    CHECK_DRAW(d.pack(bytes) && !d.from[0].empty());
    for (std::size_t i=0;i<3*d.from[0].size();++i) CHECK_DRAW(point(bytes,d.draw[0][i]).y>=.999f);
    CHECK_DRAW(d.setParts(levels,10,false,false) && d.from[0].empty());
    CHECK_DRAW(d.setParts(levels,10,true,true) && d.draw==complete);
    CHECK_DRAW(d.build(format,4,{{0,1,2,0,2,3}},4,primary));
    CHECK_DRAW(d.setParts(levels,10,true,false) && d.tail.size()==3);
    bytes=block(4);
    CHECK_DRAW(d.pack(bytes) && area(bytes,d.draw[0],0,d.from[0].size())==4.f);
    CHECK_DRAW(d.setParts(levels,10,false,true) && d.pack(bytes) && area(bytes,d.draw[0],0,d.from[0].size())==12.f);
    std::vector<V3> posed={{0,0,50},{1,0,50},{1,1,90},{0,1,90}},visible;
    std::vector<U32> ids;
    CHECK_DRAW(d.visible(posed,visible,ids) && ids.size()==9);
    for (U32 i:ids) CHECK_DRAW(visible[i].z>=60.f);
    CHECK_DRAW(d.frame(&cut,{triangle(0,2,3)}) && d.visible(posed,visible,ids));
    for (U32 i:ids) CHECK_DRAW(visible[i].z>=59.999f);
    CHECK_DRAW(d.frame(&bad)==false && d.pack(bytes) && area(bytes,d.draw[0],0,d.from[0].size())==12.f);
    CHECK_DRAW(d.setParts(levels,10,false,false) && !d.visible(posed,visible,ids) && ids.empty());
    CHECK_DRAW(d.setParts(levels,10,true,true) && !d.split() && d.tail.empty() && d.from[0].size()==2);
    CHECK_DRAW(d.setParts({10,10,10,10},10,false,true) && d.from[0].empty());
    CHECK_DRAW(d.setParts({10,10,10,10},10,true,false) && d.from[0].size()==2);
    verify(d);

    CHECK_DRAW(d.build(Layout{12},65535,{{65534,1,2}},65535,{65534,1,2}));
    verify(d);
    Cut full;
    full.tris={65534,1,65535}; full.from={0}; full.changed={1}; full.tail={{1,2,.5f}};
    CHECK_DRAW(!d.frame(&full) && d.tail.empty() && d.draw[0][0]==65534);
    CHECK_DRAW(!d.build(format,4,{{0,1,2,4,1,2}},4,primary));
    CHECK_DRAW(!d.build(format,4,{{0,1}},4,primary));
    CHECK_DRAW(!d.build(format,4,{std::vector<U16>(65535*3)},4,primary));
    auto invalid=format; invalid.skin=36;
    CHECK_DRAW(!d.build(invalid,4,parts,4,primary));
    std::printf("Cape cut as drawn: %s\n",failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
