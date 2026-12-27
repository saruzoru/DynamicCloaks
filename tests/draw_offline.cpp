// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "armour_draw.h"
#include "manual_fit.h"
#include <chrono>
#include <cstdio>
using namespace dc;
using namespace dc::cut;

static int bad=0;
#define NEED(x) do { if (!(x)) { ++bad; std::printf("  FAILED line %d: %s\n",__LINE__,#x); } } while (0)
constexpr U32 kStride=40;
constexpr std::uintptr_t kA=0x1000,kB=0x2000;

static void put(std::vector<U8>& v,V3 p,float u,float t,U8 n,int b0,float w0,int b1) {
    const auto at=v.size(); v.resize(at+kStride,0); U8* q=v.data()+at;
    const float w=.25f; std::memcpy(q,&p,12); std::memcpy(q+12,&w,4);
    const U16 h[]={toHalf(u),toHalf(t)}; std::memcpy(q+16,h,4);
    for (int k=0;k<4;++k) { q[20+k]=n; q[24+k]=U8(255-n); }
    const U16 g[]={toHalf(w0),toHalf(1-w0),0,0}; std::memcpy(q+28,g,8); q[36]=U8(b0); q[37]=U8(b1);
}
static V3 at(const std::vector<U8>& v,U32 i) { V3 p; std::memcpy(&p,v.data()+std::size_t(i)*kStride,12); return p; }

int main() {
    for (U32 h=0;h<0x7C00;++h) NEED(toHalf(fromHalf(U16(h)))==h);
    NEED(toHalf(1.f)==0x3C00 && toHalf(-2.f)==0xC000 && fromHalf(0x3800)==.5f && toHalf(1e9f)==0x7BFF && toHalf(1e-9f)==0);
    Layout l; l.stride=kStride; l.uv=16; l.normal=20; l.tangent=24; l.skin=28; l.w=true;
    {
        std::vector<U8> v; put(v,{0,0,0},0,0,0,1,.5f,2); put(v,{2,4,6},1,.5f,200,3,.75f,1); v.resize(3*kStride);
        blend(v.data()+80,v.data(),v.data()+40,.5f,l);
        U16 h[4]; std::memcpy(h,v.data()+108,8);
        NEED(len(at(v,2)-V3{1,2,3})<1e-6f && v[100]==100 && std::abs(fromHalf(h[0])+fromHalf(h[1])+fromHalf(h[2])+fromHalf(h[3])-1)<.002f);
        float one=0; for (int k=0;k<4;++k) if (v[116+k]==1) one+=fromHalf(h[k]);
        NEED(std::abs(one-.375f)<.001f);
        blend(v.data()+80,v.data(),v.data()+40,0,l); NEED(!std::memcmp(v.data()+80,v.data(),28));
        blend(v.data()+80,v.data(),v.data()+40,1,l); NEED(!std::memcmp(v.data()+80,v.data()+40,28));
    }

    auto s=std::make_shared<ArmourSurface>();
    ArmourDraw d;
    d.buffers.resize(2); d.pieces.resize(3);
    for (auto& b:d.buffers) b.layout=l;
    const U16 bones[3][2]={{0,1},{2,3},{4,4}};
    d.pieces[0].shape=d.pieces[1].shape=kA; d.pieces[2].shape=kB; d.pieces[2].buffer=1;
    const auto add=[&](int piece,V3 p,float w0) {
        auto& b=d.buffers[d.pieces[piece].buffer];
        put(b.bytes,p,p.x*.1f,p.z*.1f,U8(100+piece),0,w0,1);
        ArmourSurface::Point q; q.skin=p; q.shape=d.pieces[piece].shape; q.vertex=b.source++;
        q.weights.bone[0]=bones[piece][0]; q.weights.bone[1]=bones[piece][1]; q.weights.w[0]=w0; q.weights.w[1]=1-w0;
        s->points.push_back(q); return U32(s->points.size()-1);
    };
    const auto tri=[&](int piece,U32 a,U32 b,U32 c,bool known=true) {
        for (U32 i:{a,b,c}) d.pieces[piece].source.push_back(U16(s->points[i].vertex));
        if (known) for (U32 i:{b,c,a}) (piece==2 ? s->skirtIndices : s->indices).push_back(i);
    };
    for (int side=0;side<2;++side) {
        const float x=side ? 0.f : -16.f; U32 v[4][3];
        for (int i=0;i<4;++i) for (int j=0;j<3;++j) v[i][j]=add(side,{x+j*8.f,-6.f,14.f-i*10.f},.25f*float(j)+.25f);
        for (int i=0;i<3;++i) for (int j=0;j<2;++j) { tri(side,v[i][j],v[i+1][j],v[i+1][j+1]); tri(side,v[i][j],v[i+1][j+1],v[i][j+1]); }
        const U32 a=add(side,{x+3,-6,0},.5f),b=add(side,{x+9,-6,0},.5f),c=add(side,{x+6,-6,5},.5f),t=add(side,{x+6,-20,2},.5f);
        tri(side,a,b,t); tri(side,b,c,t); tri(side,c,a,t);
    }
    { const V3 o{100,50,-30}; U32 a=add(2,o+V3{-10,-7,-20},1),b=add(2,o+V3{10,-7,-20},1),c=add(2,o+V3{0,-7,-45},1); tri(2,a,b,c); tri(2,c,b,a); }
    { const U32 a=add(1,{0,30,0},1),b=add(1,{5,30,0},1),c=add(1,{0,30,5},1); tri(1,a,b,c,false); }
    d.surface=s;
    const auto source=d.pieces; const auto bytes=d.buffers;
    if (!d.build()) { std::printf("Armour cut as drawn: FAILED (build)\n"); return 1; }
    std::vector<M34> mats(5);

    const auto posed=[&](int piece,U32 i) {
        const U8* q=d.buffers[d.pieces[piece].buffer].bytes.data()+std::size_t(i)*kStride; V3 p; std::memcpy(&p,q,12); V3 r{}; float w=0;
        for (int k=0;k<4;++k) { U16 h; std::memcpy(&h,q+28+2*k,2); const float x=fromHalf(h); if (x>0) { NEED(q[36+k]<2); r+=mats[bones[piece][q[36+k]&1]].point(p)*x; w+=x; } }
        NEED(std::abs(w-1)<.003f); return r*(1/w);
    };
    const auto area=[&](int piece,const std::vector<U16>& ids) { double a=0; for (std::size_t t=0;t<ids.size();t+=3) { const V3 p=posed(piece,ids[t]); a+=len(cross(posed(piece,ids[t+1])-p,posed(piece,ids[t+2])-p))*.5; } return a; };
    const auto set=[&](float lean) { for (int i=0;i<4;++i) { mats[i]=M34{}; mats[i].m[1][2]=i&1 ? lean : 0.f; } mats[4]=M34{}; mats[4].m[0][3]=-100; mats[4].m[1][3]=-50; mats[4].m[2][3]=30; };
    set(0);
    for (int p=0;p<3;++p) {
        const auto& q=d.pieces[p]; const auto& b=d.buffers[q.buffer];
        NEED(q.source==source[p].source && q.whole.size()==q.draw.size() && q.whole.size()%3==0 && q.whole.size()/3<=65535 && q.whole.size()>=q.source.size());
        for (U16 i:q.whole) NEED(i<b.tailAt);
        NEED(std::abs(area(p,q.whole)-area(p,q.source))<.02*area(p,q.source)+.01);
        NEED(!std::memcmp(b.bytes.data(),bytes[q.buffer].bytes.data(),bytes[q.buffer].bytes.size()));
    }
    NEED(d.pieces[1].fixed.size()==3 && d.pieces[0].fixed.empty() && d.pieces[2].fixed.empty());
    std::vector<V3> cape; std::vector<U32> ct; double ms=0; int cuts=0;
    for (int i=0;i<25;++i) for (int j=0;j<17;++j) if (i<24 && j<16) { const U32 a=U32(i*17+j); for (U32 k:{a,a+17,a+18,a,a+18,a+1}) ct.push_back(k); }
    for (int f=0;f<120;++f) {
        const float t=f*.1f,gap=9+4*std::sin(t); set(.06f*std::sin(t*.7f));
        cape.clear(); for (int i=0;i<25;++i) for (int j=0;j<17;++j) cape.push_back({-20+j*2.5f,-gap-1.5f*std::sin(j*.7f+t)-.08f*i,20-i*2.5f});
        const auto t0=std::chrono::steady_clock::now();
        const bool did=d.frame(cape,ct,mats,M34{},Hide::All);
        ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
        cuts+=did;
        if (!did) continue;
        for (int p=0;p<3;++p) {
            const auto& q=d.pieces[p]; const auto& b=d.buffers[q.buffer];
            NEED(q.draw.size()==q.whole.size() && b.used<b.tailMax);
            double a=0;
            for (std::size_t k=0;k<q.draw.size();k+=3) {
                V3 v[3]; for (int e=0;e<3;++e) { NEED(q.draw[k+e]<b.tailAt+b.used); v[e]=posed(p,q.draw[k+e]); }
                const V3 n=cross(v[1]-v[0],v[2]-v[0]); if (len(n)<1e-3f) continue;
                a+=len(n)*.5;

                for (int e=0;e<3;++e) if (d.maps.close(v[e])) NEED(d.maps.outside(v[e])<.9f);
            }
            NEED(a<=area(p,q.whole)*1.02+.01);
        }
        const auto& z=d.pieces[1].draw; NEED(z[0]==source[1].source[source[1].source.size()-3]);
    }
    NEED(cuts>60);
    {
        for (int i=0;i<25;++i) for (int j=0;j<17;++j) cape[i*17+j]={-20+j*2.5f,-12.f,20-i*2.5f};
        const V3 keep=cape[0]; set(0); NEED(d.frame(cape,ct,mats,M34{},Hide::All)); const auto before=d.cutter.tris.size(); NEED(before>100);
        cape[0]={0,0,1e6f}; NEED(d.frame(cape,ct,mats,M34{},Hide::All)); NEED(std::abs(double(d.cutter.tris.size())-double(before))<.1*before); cape[0]=keep;
    }
    {
        const auto strip=[](float y) { std::vector<V3> v; for (int i=0;i<9;++i) for (int j=0;j<5;++j) v.push_back({16+j*.5f,y-j*2.f,10-i*5.f}); return v; };
        std::vector<U32> st; for (U32 i=0;i<8;++i) for (U32 j=0;j<4;++j) { const U32 a=i*5+j; for (U32 k:{a,a+5,a+6,a,a+6,a+1}) st.push_back(k); }
        Maps m; m.build(strip(-6),st); NEED(m.outside({17,8,-10})==0);
        m.build(strip(14),st); NEED(m.outside({17,20,-10})>0 && m.outside({17,0,-10})==0);
    }
    const auto sheet=[&](float y) { cape.clear(); for (int i=0;i<25;++i) for (int j=0;j<17;++j) cape.push_back({-20+j*2.5f,y,20-i*2.5f}); };
    {
        sheet(-9); set(.03f); NEED(d.frame(cape,ct,mats,M34{},Hide::All));
        const auto draw0=d.pieces[0].draw,draw1=d.pieces[1].draw,draw2=d.pieces[2].draw;
        auto n=std::make_shared<ArmourSurface>();
        for (int i=0;i<40;++i) { ArmourSurface::Point q; q.skin={float(i),3,50}; q.shape=0x3000; q.vertex=U32(i); q.weights.bone[0]=0; q.weights.w[0]=1; n->points.push_back(q); }
        for (std::size_t i=s->points.size();i-->0;) { auto q=s->points[i]; for (auto& b:q.weights.bone) b=std::uint16_t(b+3); n->points.push_back(q); }
        auto other=std::make_shared<ArmourSurface>(*n); other->points.back().skin.x+=1;
        auto less=std::make_shared<ArmourSurface>(*n); less->points.pop_back();
        NEED(!d.rebase(other) && !d.rebase(less) && d.surface==s);
        NEED(d.rebase(n) && d.surface==n);
        std::vector<M34> shifted(3); shifted.insert(shifted.end(),mats.begin(),mats.end());
        NEED(d.frame(cape,ct,shifted,M34{},Hide::All));
        NEED(d.pieces[0].draw==draw0 && d.pieces[1].draw==draw1 && d.pieces[2].draw==draw2);
        NEED(d.rebase(s) && d.frame(cape,ct,mats,M34{},Hide::All) && d.pieces[1].draw==draw1);
    }
    {
        const auto& own=d.pieces[1].source; auto ids=own; const std::size_t n=ids.size();
        for (int i=0;i<500;++i) for (int k=0;k<3;++k) ids.push_back(own[6+k]);
        dcp::fits::dropFiller(ids);
        NEED(ids.size()==n+3 && std::equal(own.begin(),own.end(),ids.begin()));
        auto same=own; dcp::fits::dropFiller(same); NEED(same==own);
    }
    {
        ArmourDraw c; c.buffers=bytes; c.pieces=source; c.wholeCloth=true;
        auto n=std::make_shared<ArmourSurface>(*s); n->physics={0,0,0,0,1}; c.surface=n;
        NEED(c.build() && c.pieces[2].fixed.size()==source[2].source.size() && c.pieces[0].fixed.empty());
    }
    for (int known=0;known<2;++known) {
        auto n=std::make_shared<ArmourSurface>(); ArmourDraw c; c.buffers.resize(2); c.pieces.resize(2);
        for (int side=0;side<2;++side) {
            auto& b=c.buffers[side]; b.layout=l; b.source=0; c.pieces[side].shape=kA+side; c.pieces[side].buffer=U32(side);
            for (int i=0;i<9;++i) for (int j=0;j<9;++j) {
                const V3 v{-8.f+j*2,-12,8.f-i*2}; put(b.bytes,v,0,0,1,0,1,0);
                ArmourSurface::Point q; q.skin=v; q.shape=c.pieces[side].shape; q.vertex=b.source++; q.weights.bone[0]=std::uint16_t(side); q.weights.w[0]=1; n->points.push_back(q);
            }
            for (U32 i=0;i<8;++i) for (U32 j=0;j<8;++j) { const U32 a=i*9+j; for (U32 k:{a,a+9,a+10,a,a+10,a+1}) { c.pieces[side].source.push_back(U16(k)); n->indices.push_back(U32(side*81)+k); } }
        }
        std::vector<M34> two(2); two[1].m[0][3]=60;
        c.surface=n; if (known) c.mats=two;
        NEED(c.build()); sheet(-9); NEED(c.frame(cape,ct,two,M34{},Hide::All));
        const auto drawn=[&](int side) { int k=0; const auto& q=c.pieces[side].draw; for (std::size_t i=0;i<q.size();i+=3) k+=q[i]!=q[i+1]; return k; };
        NEED(drawn(0)==0 && drawn(1)==(known ? 128 : 0));
    }
    {
        auto n=std::make_shared<ArmourSurface>(); ArmourDraw c; c.buffers.resize(1); c.pieces.resize(2); auto& b=c.buffers[0]; b.layout=l;
        constexpr U32 kN=176;
        for (U32 i=0;i<kN;++i) for (U32 j=0;j<kN;++j) {
            const V3 v{-17.5f+j*.2f,-8,17.5f-i*.2f}; put(b.bytes,v,0,0,1,0,1,0);
            ArmourSurface::Point q; q.skin=v; q.shape=kA; q.vertex=b.source++; q.weights.bone[0]=0; q.weights.w[0]=1; n->points.push_back(q);
        }
        for (auto& p:c.pieces) p.shape=kA;
        for (U32 i=0;i+1<kN;++i) for (U32 j=0;j+1<kN;++j) { const U32 a=i*kN+j; for (U32 k:{a,a+kN,a+kN+1,a,a+kN+1,a+1}) { c.pieces[i*2>kN].source.push_back(U16(k)); n->indices.push_back(k); } }
        c.surface=n; NEED(c.build());
        const std::size_t all=c.pieces[0].source.size()+c.pieces[1].source.size(),sum=(c.pieces[0].whole.size()+c.pieces[1].whole.size())/3;
        NEED(all/3==(kN-1)*(kN-1)*2 && sum>=all/3+1000 && sum<=65535);
    }
    sheet(-40);
    set(0); NEED(!d.frame(cape,ct,mats,M34{},Hide::All));
    mats[0].m[0][3]=NAN; d.frame(cape,ct,mats,M34{},Hide::All);
    for (auto& v:cape) v.y=NAN; NEED(!d.frame(cape,ct,mats,M34{},Hide::All));
    std::printf("Armour cut as drawn, %d frames cut, %.3f ms a frame: %s\n",cuts,ms/120,bad ? "FAILED" : "PASS");
    return bad ? 1 : 0;
}
