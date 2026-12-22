// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "cloak_mv.h"
#include "manual_fit.h"

#include <d3d11.h>
#include <d3dcompiler.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {
template <class T> void Rel(T*& p) {
    if (p) { p->Release(); p = nullptr; }
}

int g_fail = 0;
#define CHECK(cond, ...)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            std::printf("FAIL: " __VA_ARGS__);            \
            std::printf("\n");                            \
            ++g_fail;                                     \
        }                                                 \
    } while (0)

struct V3 { double x, y, z; };
V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 Norm(V3 a) { const double l = std::sqrt(Dot(a, a)); return a * (1.0 / l); }

struct M4 { double m[4][4]{}; };
M4 Mul(const M4& a, const M4& b) {
    M4 r;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}
struct C4 { double x, y, z, w; };
C4 Project(const M4& M, V3 p) {
    const double v[4] = {p.x, p.y, p.z, 1.0};
    double o[4] = {0, 0, 0, 0};
    for (int k = 0; k < 4; ++k)
        for (int i = 0; i < 4; ++i) o[k] += v[i] * M.m[i][k];
    return {o[0], o[1], o[2], o[3]};
}
void ToFloat(const M4& M, float out[16]) {
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) out[r * 4 + c] = float(M.m[r][c]);
}

M4 View(V3 c, double yaw) {
    const V3 f{std::sin(yaw), std::cos(yaw), 0}, r{std::cos(yaw), -std::sin(yaw), 0}, u{0, 0, 1};
    M4 v;
    v.m[0][0] = r.x; v.m[0][1] = u.x; v.m[0][2] = f.x;
    v.m[1][0] = r.y; v.m[1][1] = u.y; v.m[1][2] = f.y;
    v.m[2][0] = r.z; v.m[2][1] = u.z; v.m[2][2] = f.z;
    v.m[3][0] = -Dot(c, r); v.m[3][1] = -Dot(c, u); v.m[3][2] = -Dot(c, f); v.m[3][3] = 1;
    return v;
}
constexpr double kNear = 15.0, kFar = 50000.0;
M4 Proj(double aspect, bool reverse, double jx, double jy) {
    const double ys = 1.0 / std::tan(30.0 * 3.14159265358979 / 180.0), xs = ys / aspect;
    M4 p;
    p.m[0][0] = xs;
    p.m[1][1] = ys;
    p.m[2][2] = reverse ? -kNear / (kFar - kNear) : kFar / (kFar - kNear);
    p.m[3][2] = reverse ? kNear * kFar / (kFar - kNear) : -kNear * kFar / (kFar - kNear);
    p.m[2][3] = 1;
    p.m[2][0] = jx;
    p.m[2][1] = jy;
    return p;
}

struct Bone { double r[3][3]; V3 t; };
Bone MakeBone(int axis, double ang, V3 t) {
    Bone b{};
    const double c = std::cos(ang), s = std::sin(ang);
    if (axis == 2) {
        const double R[3][3] = {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
        std::memcpy(b.r, R, sizeof(R));
    } else {
        const double R[3][3] = {{1, 0, 0}, {0, c, -s}, {0, s, c}};
        std::memcpy(b.r, R, sizeof(R));
    }
    b.t = t;
    return b;
}
V3 Apply(const Bone& b, V3 p) {
    return {b.r[0][0] * p.x + b.r[0][1] * p.y + b.r[0][2] * p.z + b.t.x, b.r[1][0] * p.x + b.r[1][1] * p.y + b.r[1][2] * p.z + b.t.y,
            b.r[2][0] * p.x + b.r[2][1] * p.y + b.r[2][2] * p.z + b.t.z};
}
void BoneRows(const Bone& b, V3 origin, float* out) {
    for (int r = 0; r < 3; ++r) {
        out[r * 4 + 0] = float(b.r[r][0]);
        out[r * 4 + 1] = float(b.r[r][1]);
        out[r * 4 + 2] = float(b.r[r][2]);
    }
    out[3] = float(b.t.x - origin.x);
    out[7] = float(b.t.y - origin.y);
    out[11] = float(b.t.z - origin.z);
}

float HalfToFloat(std::uint16_t h) {
    const std::uint32_t sign = std::uint32_t(h & 0x8000u) << 16, exp = (h >> 10) & 0x1Fu, mant = h & 0x3FFu;
    std::uint32_t bits;
    if (exp == 0) {
        if (mant == 0) bits = sign;
        else {
            std::uint32_t m = mant, e = 113;
            while (!(m & 0x400u)) { m <<= 1; --e; }
            bits = sign | (e << 23) | ((m & 0x3FFu) << 13);
        }
    } else if (exp == 31) bits = sign | 0x7F800000u | (mant << 13);
    else bits = sign | ((exp + 112u) << 23) | (mant << 13);
    float f;
    std::memcpy(&f, &bits, 4);
    return f;
}

constexpr UINT kTW = 320, kTH = 180;
constexpr float kVW = 256, kVH = 144;
constexpr std::uint32_t kS = 4, kP = 6, kNV = kS * kP * 2;
constexpr float kSentinel[2] = {5.0f, -5.0f};
constexpr float kPull = 0.05f, kTol = 0.15f, kDebug = 0.03f;

struct Scene {
    bool reverse = false;
    V3 pa{}, ppa{};
    V3 cam{}, camPrev{};
    M4 vpJ, vpCur, vpPrev;
    double A = 0, B = 0;
    Bone bone[2], bonePrev[2];
    std::vector<float> verts, vertsPrev;
    std::vector<std::uint32_t> idx4;
    std::vector<float> w4;
    std::vector<std::uint32_t> tris;
};

Scene MakeScene(bool reverse) {
    Scene s;
    s.reverse = reverse;
    s.cam = {1000.0, 2000.0, 300.0};
    s.pa = s.cam + V3{0.3, -0.2, 0.1};
    s.camPrev = s.cam + V3{-1.8, -1.1, -0.5};
    s.ppa = s.camPrev + V3{-0.25, 0.15, 0.05};
    const double aspect = double(kVW) / double(kVH);
    const double jx = 0.37 * 2.0 / kVW, jy = -0.21 * 2.0 / kVH;
    s.vpJ = Mul(View(s.cam - s.pa, 0.0), Proj(aspect, reverse, jx, jy));
    s.vpCur = Mul(View(s.cam - s.pa, 0.0), Proj(aspect, reverse, 0, 0));
    s.vpPrev = Mul(View(s.camPrev - s.ppa, 0.026), Proj(aspect, reverse, 0, 0));

    {
        const V3 p1 = V3{1000, 2060, 300} - s.pa, p2 = (s.cam + (V3{1000, 2060, 300} - s.cam) * 4.0) - s.pa;
        const C4 c1 = Project(s.vpJ, p1), c2 = Project(s.vpJ, p2);
        s.A = (c1.z - c2.z) / (c1.w - c2.w);
        s.B = c1.z - s.A * c1.w;
    }
    const V3 T0{1000.0, 2060.0, 310.0};
    s.bone[0] = MakeBone(2, 0.087, T0);
    s.bone[1] = MakeBone(0, 0.14, T0 + V3{0, 0, -3});
    s.bonePrev[0] = MakeBone(2, 0.070, T0 + V3{-1.2, 0.4, 0.6});
    s.bonePrev[1] = MakeBone(0, 0.105, T0 + V3{-1.2, 0.4, 0.3});
    s.verts.resize(kNV * 4);
    s.vertsPrev.resize(kNV * 4);
    s.idx4.resize(kNV * 4);
    s.w4.resize(kNV * 4);
    for (std::uint32_t st = 0; st < kS; ++st)
        for (std::uint32_t j = 0; j < kP; ++j) {
            const double x = (double(st) - 1.5) * 9.0, z = -5.0 * j, t = double(j) / (kP - 1);
            for (std::uint32_t e = 0; e < 2; ++e) {
                const std::uint32_t v = (st * kP + j) * 2 + e;
                const double ex = x + (e ? 2.5 : -2.5);

                const V3 cur{ex + 0.6 * t * std::sin(st + 0.3 * j), 0.4 * t * std::cos(1.7 * st + j), z + 0.3 * t};
                const V3 prv{ex - 0.5 * t * std::cos(st + 0.5 * j), -0.3 * t * std::sin(0.9 * st + j), z - 0.2 * t};
                s.verts[v * 4 + 0] = float(cur.x); s.verts[v * 4 + 1] = float(cur.y); s.verts[v * 4 + 2] = float(cur.z); s.verts[v * 4 + 3] = 1;
                s.vertsPrev[v * 4 + 0] = float(prv.x); s.vertsPrev[v * 4 + 1] = float(prv.y); s.vertsPrev[v * 4 + 2] = float(prv.z); s.vertsPrev[v * 4 + 3] = 1;

                const float w0 = float(e ? 0.15 + 0.2 * t : 1.0 - 0.7 * t);

                s.idx4[v * 4 + 0] = e ? 1 : 0; s.idx4[v * 4 + 1] = e ? 0 : 1; s.idx4[v * 4 + 2] = 0; s.idx4[v * 4 + 3] = 0;
                s.w4[v * 4 + 0] = e ? 1.0f - w0 : w0; s.w4[v * 4 + 1] = e ? w0 : 1.0f - w0; s.w4[v * 4 + 2] = 0; s.w4[v * 4 + 3] = 0;
            }
        }
    for (std::uint32_t st = 0; st < kS; ++st)
        for (std::uint32_t j = 0; j + 1 < kP; ++j) {
            const std::uint32_t b = st * kP * 2 + j * 2;
            s.tris.insert(s.tris.end(), {b, b + 1, b + 2, b + 1, b + 3, b + 2});
        }
    return s;
}

V3 SkinWorld(const Scene& s, const std::vector<float>& verts, const Bone* bones, std::uint32_t v) {
    const V3 p{verts[v * 4], verts[v * 4 + 1], verts[v * 4 + 2]};
    V3 r{0, 0, 0};
    for (int k = 0; k < 4; ++k) {
        const float w = s.w4[v * 4 + k];
        if (w > 0) r = r + Apply(bones[s.idx4[v * 4 + k]], p) * w;
    }
    return r;
}

struct Dev {
    ID3D11Device* dev = nullptr;
    ID3D11DeviceContext* ctx = nullptr;
};

ID3DBlob* Compile(const char* src, const char* entry, const char* target) {
    ID3DBlob *b = nullptr, *e = nullptr;
    if (FAILED(D3DCompile(src, std::strlen(src), "test", nullptr, nullptr, entry, target, 0, 0, &b, &e))) {
        std::printf("compile %s: %s\n", entry, e ? static_cast<const char*>(e->GetBufferPointer()) : "?");
        Rel(e);
        return nullptr;
    }
    Rel(e);
    return b;
}

struct Snapshot {
    std::vector<void*> ptrs;
    std::vector<double> vals;
    void P(void* p) { ptrs.push_back(p); }
    void V(double v) { vals.push_back(v); }
};

Snapshot Snap(ID3D11DeviceContext* c) {
    Snapshot s;
    auto take = [&](auto* p) { s.P(p); if (p) p->Release(); };
    ID3D11RenderTargetView* rtv[8]{};
    ID3D11DepthStencilView* dsv = nullptr;
    c->OMGetRenderTargets(8, rtv, &dsv);
    for (auto* r : rtv) take(r);
    take(dsv);
    ID3D11UnorderedAccessView* omu[8]{};
    c->OMGetRenderTargetsAndUnorderedAccessViews(0, nullptr, nullptr, 0, 8, omu);
    for (auto* u : omu) take(u);
    ID3D11UnorderedAccessView* csu[8]{};
    c->CSGetUnorderedAccessViews(0, 8, csu);
    for (auto* u : csu) take(u);
    {
        ID3D11BlendState* bs = nullptr;
        float bf[4]{};
        UINT mask = 0;
        c->OMGetBlendState(&bs, bf, &mask);
        take(bs);
        for (float f : bf) s.V(f);
        s.V(mask);
        ID3D11DepthStencilState* dss = nullptr;
        UINT ref = 0;
        c->OMGetDepthStencilState(&dss, &ref);
        take(dss);
        s.V(ref);
        ID3D11RasterizerState* rs = nullptr;
        c->RSGetState(&rs);
        take(rs);
    }
    {
        D3D11_VIEWPORT vp[16]{};
        UINT n = 16;
        c->RSGetViewports(&n, vp);
        s.V(n);
        for (UINT i = 0; i < n; ++i) { s.V(vp[i].TopLeftX); s.V(vp[i].TopLeftY); s.V(vp[i].Width); s.V(vp[i].Height); s.V(vp[i].MinDepth); s.V(vp[i].MaxDepth); }
        D3D11_RECT sc[16]{};
        n = 16;
        c->RSGetScissorRects(&n, sc);
        s.V(n);
        for (UINT i = 0; i < n; ++i) { s.V(sc[i].left); s.V(sc[i].top); s.V(sc[i].right); s.V(sc[i].bottom); }
    }
    {
        ID3D11InputLayout* il = nullptr;
        c->IAGetInputLayout(&il);
        take(il);
        D3D11_PRIMITIVE_TOPOLOGY t{};
        c->IAGetPrimitiveTopology(&t);
        s.V(t);
        ID3D11Buffer* ib = nullptr;
        DXGI_FORMAT f{};
        UINT o = 0;
        c->IAGetIndexBuffer(&ib, &f, &o);
        take(ib);
        s.V(f);
        s.V(o);
        ID3D11Buffer* vb[16]{};
        UINT st[16]{}, of[16]{};
        c->IAGetVertexBuffers(0, 16, vb, st, of);
        for (int i = 0; i < 16; ++i) { take(vb[i]); s.V(st[i]); s.V(of[i]); }
    }

    ID3D11ClassInstance* ci[256]{};
    UINT n = 256;
    auto stage = [&](auto getShader, auto getCB, auto getSRV, auto getSamp) {
        n = 256;
        getShader(n);
        ID3D11Buffer* cb[14]{};
        getCB(cb);
        for (auto* b : cb) take(b);
        ID3D11ShaderResourceView* srv[128]{};
        getSRV(srv);
        for (auto* v : srv) take(v);
        ID3D11SamplerState* sm[16]{};
        getSamp(sm);
        for (auto* x : sm) take(x);
    };
#define STAGE(X, T)                                                                         \
    stage([&](UINT& cnt) { T* sh = nullptr; c->X##GetShader(&sh, ci, &cnt); take(sh); s.V(cnt); \
                           for (UINT i = 0; i < cnt && i < 256; ++i) take(ci[i]); },         \
          [&](ID3D11Buffer** cb) { c->X##GetConstantBuffers(0, 14, cb); },                   \
          [&](ID3D11ShaderResourceView** v) { c->X##GetShaderResources(0, 128, v); },        \
          [&](ID3D11SamplerState** sm) { c->X##GetSamplers(0, 16, sm); })
    STAGE(VS, ID3D11VertexShader);
    STAGE(HS, ID3D11HullShader);
    STAGE(DS, ID3D11DomainShader);
    STAGE(GS, ID3D11GeometryShader);
    STAGE(PS, ID3D11PixelShader);
    STAGE(CS, ID3D11ComputeShader);
#undef STAGE
    {
        ID3D11Predicate* pr = nullptr;
        BOOL v = FALSE;
        c->GetPredication(&pr, &v);
        take(pr);
        s.V(v);
        ID3D11Buffer* so[4]{};
        c->SOGetTargets(4, so);
        for (auto* b : so) take(b);
    }
    return s;
}

bool Same(const Snapshot& a, const Snapshot& b, std::string& diff) {
    if (a.ptrs.size() != b.ptrs.size() || a.vals.size() != b.vals.size()) { diff = "snapshot sizes differ"; return false; }
    for (std::size_t i = 0; i < a.ptrs.size(); ++i)
        if (a.ptrs[i] != b.ptrs[i]) { diff = "binding #" + std::to_string(i) + " changed"; return false; }
    for (std::size_t i = 0; i < a.vals.size(); ++i)
        if (a.vals[i] != b.vals[i]) { diff = "value #" + std::to_string(i) + " changed"; return false; }
    return true;
}

struct Res {
    ID3D11Texture2D* mvTex = nullptr;
    ID3D11RenderTargetView* mvRTV = nullptr;
    ID3D11ShaderResourceView* mvSRV = nullptr;
    ID3D11UnorderedAccessView* mvUAV = nullptr;
    ID3D11Texture2D* depthTex = nullptr;
    ID3D11DepthStencilView* dsv = nullptr;
    ID3D11DepthStencilView* dsvRO = nullptr;
    ID3D11ShaderResourceView* depthSRV = nullptr;
    ID3D11Texture2D* sceneTex = nullptr;
    ID3D11RenderTargetView* sceneRTV = nullptr;
    ID3D11Texture2D* otherTex = nullptr;
    ID3D11ShaderResourceView* otherSRV = nullptr;
    ID3D11Buffer* uavBuf = nullptr;
    ID3D11UnorderedAccessView* uavA = nullptr;
    ID3D11UnorderedAccessView* uavB = nullptr;
    ID3D11Buffer* dummyBuf = nullptr;
    ID3D11Buffer* dummyCB = nullptr;
    ID3D11VertexShader* vsA = nullptr;
    ID3D11PixelShader* psA = nullptr;
    ID3D11GeometryShader* gsA = nullptr;
    ID3D11InputLayout* ilA = nullptr;
    ID3D11BlendState* bsA = nullptr;
    ID3D11DepthStencilState* dssA = nullptr;
    ID3D11RasterizerState* rsA = nullptr;
    ID3D11SamplerState* sampA = nullptr;

    ID3D11VertexShader* vsDepth = nullptr;
    ID3D11InputLayout* ilDepth = nullptr;
    ID3D11DepthStencilState* dssLess = nullptr;
    ID3D11DepthStencilState* dssGreater = nullptr;
    ID3D11RasterizerState* rsNoCull = nullptr;
    void Release() {
        Rel(mvTex); Rel(mvRTV); Rel(mvSRV); Rel(mvUAV); Rel(depthTex); Rel(dsv); Rel(dsvRO); Rel(depthSRV); Rel(sceneTex); Rel(sceneRTV);
        Rel(otherTex); Rel(otherSRV); Rel(uavBuf); Rel(uavA); Rel(uavB); Rel(dummyBuf); Rel(dummyCB); Rel(vsA); Rel(psA); Rel(gsA);
        Rel(ilA); Rel(bsA); Rel(dssA); Rel(rsA); Rel(sampA); Rel(vsDepth); Rel(ilDepth); Rel(dssLess); Rel(dssGreater); Rel(rsNoCull);
    }
};

bool MakeRes(Dev& d, Res& r) {
    auto* dev = d.dev;
    bool ok = true;
    D3D11_TEXTURE2D_DESC td{};
    td.Width = kTW; td.Height = kTH; td.MipLevels = 1; td.ArraySize = 1; td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT;
    td.Format = DXGI_FORMAT_R16G16_FLOAT;
    td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_UNORDERED_ACCESS;
    ok = ok && SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &r.mvTex)) && SUCCEEDED(dev->CreateRenderTargetView(r.mvTex, nullptr, &r.mvRTV)) &&
         SUCCEEDED(dev->CreateShaderResourceView(r.mvTex, nullptr, &r.mvSRV)) && SUCCEEDED(dev->CreateUnorderedAccessView(r.mvTex, nullptr, &r.mvUAV));

    td.Format = DXGI_FORMAT_R24G8_TYPELESS;
    td.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
    ok = ok && SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &r.depthTex));
    D3D11_DEPTH_STENCIL_VIEW_DESC dd{};
    dd.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    dd.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
    ok = ok && SUCCEEDED(dev->CreateDepthStencilView(r.depthTex, &dd, &r.dsv));
    dd.Flags = D3D11_DSV_READ_ONLY_DEPTH | D3D11_DSV_READ_ONLY_STENCIL;
    ok = ok && SUCCEEDED(dev->CreateDepthStencilView(r.depthTex, &dd, &r.dsvRO));
    D3D11_SHADER_RESOURCE_VIEW_DESC sd{};
    sd.Format = DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
    sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    sd.Texture2D.MipLevels = 1;
    ok = ok && SUCCEEDED(dev->CreateShaderResourceView(r.depthTex, &sd, &r.depthSRV));
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.BindFlags = D3D11_BIND_RENDER_TARGET;
    ok = ok && SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &r.sceneTex)) && SUCCEEDED(dev->CreateRenderTargetView(r.sceneTex, nullptr, &r.sceneRTV));
    {
        std::vector<std::uint32_t> px(16 * 16, 0xFF806040u);
        D3D11_TEXTURE2D_DESC hd{};
        hd.Width = hd.Height = 16; hd.MipLevels = 1; hd.ArraySize = 1; hd.SampleDesc.Count = 1; hd.Usage = D3D11_USAGE_IMMUTABLE;
        hd.Format = DXGI_FORMAT_R8G8B8A8_UNORM; hd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA init{px.data(), 16 * 4, 0};
        ok = ok && SUCCEEDED(dev->CreateTexture2D(&hd, &init, &r.otherTex)) && SUCCEEDED(dev->CreateShaderResourceView(r.otherTex, nullptr, &r.otherSRV));
    }
    {
        D3D11_BUFFER_DESC bd{};
        bd.ByteWidth = 256; bd.Usage = D3D11_USAGE_DEFAULT; bd.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
        ok = ok && SUCCEEDED(dev->CreateBuffer(&bd, nullptr, &r.uavBuf));
        D3D11_UNORDERED_ACCESS_VIEW_DESC ud{};
        ud.Format = DXGI_FORMAT_R32_UINT; ud.ViewDimension = D3D11_UAV_DIMENSION_BUFFER; ud.Buffer.NumElements = 32;
        ok = ok && SUCCEEDED(dev->CreateUnorderedAccessView(r.uavBuf, &ud, &r.uavA));
        ud.Buffer.FirstElement = 32; ud.Buffer.NumElements = 32;
        ok = ok && SUCCEEDED(dev->CreateUnorderedAccessView(r.uavBuf, &ud, &r.uavB));
        bd.BindFlags = D3D11_BIND_VERTEX_BUFFER | D3D11_BIND_INDEX_BUFFER;
        ok = ok && SUCCEEDED(dev->CreateBuffer(&bd, nullptr, &r.dummyBuf));
        bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        ok = ok && SUCCEEDED(dev->CreateBuffer(&bd, nullptr, &r.dummyCB));
    }
    {
        const char* src =
            "cbuffer C : register(b0) { float4 k; };\n"
            "struct V { float4 p : SV_Position; };\n"
            "V VSA(float3 p : POSITION) { V o; o.p = float4(p, 1) + k; return o; }\n"
            "[maxvertexcount(3)] void GSA(triangle V i[3], inout TriangleStream<V> s) { s.Append(i[0]); s.Append(i[1]); s.Append(i[2]); }\n"
            "float4 PSA(V i) : SV_Target { return k; }\n"
            "float4 VSDepth(float4 p : POSITION) : SV_Position { return p; }\n";
        ID3DBlob* vb = Compile(src, "VSA", "vs_5_0");
        ID3DBlob* gb = Compile(src, "GSA", "gs_5_0");
        ID3DBlob* pb = Compile(src, "PSA", "ps_5_0");
        ID3DBlob* db = Compile(src, "VSDepth", "vs_5_0");
        ok = ok && vb && gb && pb && db;
        if (ok) {
            ok = SUCCEEDED(dev->CreateVertexShader(vb->GetBufferPointer(), vb->GetBufferSize(), nullptr, &r.vsA)) &&
                 SUCCEEDED(dev->CreateGeometryShader(gb->GetBufferPointer(), gb->GetBufferSize(), nullptr, &r.gsA)) &&
                 SUCCEEDED(dev->CreatePixelShader(pb->GetBufferPointer(), pb->GetBufferSize(), nullptr, &r.psA)) &&
                 SUCCEEDED(dev->CreateVertexShader(db->GetBufferPointer(), db->GetBufferSize(), nullptr, &r.vsDepth));
            const D3D11_INPUT_ELEMENT_DESC ie{"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0};
            ok = ok && SUCCEEDED(dev->CreateInputLayout(&ie, 1, vb->GetBufferPointer(), vb->GetBufferSize(), &r.ilA));
            const D3D11_INPUT_ELEMENT_DESC ie4{"POSITION", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0};
            ok = ok && SUCCEEDED(dev->CreateInputLayout(&ie4, 1, db->GetBufferPointer(), db->GetBufferSize(), &r.ilDepth));
        }
        Rel(vb); Rel(gb); Rel(pb); Rel(db);
    }
    {
        D3D11_BLEND_DESC bd{};
        bd.RenderTarget[0].BlendEnable = TRUE;
        bd.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA; bd.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA; bd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        bd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE; bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO; bd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        ok = ok && SUCCEEDED(dev->CreateBlendState(&bd, &r.bsA));
        D3D11_DEPTH_STENCIL_DESC ds{};
        ds.DepthEnable = TRUE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; ds.DepthFunc = D3D11_COMPARISON_GREATER;
        ds.StencilEnable = TRUE; ds.StencilReadMask = 0xF0; ds.StencilWriteMask = 0x0F;
        ds.FrontFace = {D3D11_STENCIL_OP_KEEP, D3D11_STENCIL_OP_KEEP, D3D11_STENCIL_OP_REPLACE, D3D11_COMPARISON_ALWAYS};
        ds.BackFace = ds.FrontFace;
        ok = ok && SUCCEEDED(dev->CreateDepthStencilState(&ds, &r.dssA));
        D3D11_DEPTH_STENCIL_DESC dl{};
        dl.DepthEnable = TRUE; dl.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; dl.DepthFunc = D3D11_COMPARISON_LESS;
        ok = ok && SUCCEEDED(dev->CreateDepthStencilState(&dl, &r.dssLess));
        dl.DepthFunc = D3D11_COMPARISON_GREATER;
        ok = ok && SUCCEEDED(dev->CreateDepthStencilState(&dl, &r.dssGreater));
        D3D11_RASTERIZER_DESC rd{};
        rd.FillMode = D3D11_FILL_WIREFRAME; rd.CullMode = D3D11_CULL_FRONT; rd.ScissorEnable = TRUE; rd.DepthClipEnable = TRUE;
        ok = ok && SUCCEEDED(dev->CreateRasterizerState(&rd, &r.rsA));
        rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE; rd.ScissorEnable = FALSE;
        ok = ok && SUCCEEDED(dev->CreateRasterizerState(&rd, &r.rsNoCull));
        D3D11_SAMPLER_DESC sm{};
        sm.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT; sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        sm.MaxLOD = D3D11_FLOAT32_MAX; sm.ComparisonFunc = D3D11_COMPARISON_NEVER;
        ok = ok && SUCCEEDED(dev->CreateSamplerState(&sm, &r.sampA));
    }
    return ok;
}

void DrawSceneDepth(Dev& d, Res& r, const Scene& s) {
    auto* c = d.ctx;
    c->ClearState();
    c->ClearDepthStencilView(r.dsv, D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, s.reverse ? 0.0f : 1.0f, 0);
    std::vector<float> clip;
    auto put = [&](V3 rel) {
        const C4 q = Project(s.vpJ, rel);
        clip.insert(clip.end(), {float(q.x), float(q.y), float(q.z), float(q.w)});
    };
    const V3 camRel = s.cam - s.pa;
    for (std::size_t t = 0; t < s.tris.size(); t += 3) {
        const std::uint32_t panel = s.tris[t] / (kP * 2);
        const double push = panel == 1 ? 0.05 : panel == 2 ? 0.6 : 0.0;
        for (int k = 0; k < 3; ++k) {
            const V3 rel = SkinWorld(s, s.verts, s.bone, s.tris[t + k]) - s.pa;
            put(rel + Norm(rel - camRel) * push);
        }
    }
    {
        const double cx = 1.5 * 9.0;
        const V3 o0 = V3{1000 + cx - 5.0, 2055.0, 316.0} - s.pa, o1 = V3{1000 + cx + 5.0, 2055.0, 316.0} - s.pa;
        const V3 o2 = V3{1000 + cx - 5.0, 2055.0, 270.0} - s.pa, o3 = V3{1000 + cx + 5.0, 2055.0, 270.0} - s.pa;
        put(o0); put(o1); put(o2); put(o1); put(o3); put(o2);
    }
    D3D11_BUFFER_DESC bd{};
    bd.ByteWidth = UINT(clip.size() * 4); bd.Usage = D3D11_USAGE_IMMUTABLE; bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    D3D11_SUBRESOURCE_DATA init{clip.data(), 0, 0};
    ID3D11Buffer* vb = nullptr;
    d.dev->CreateBuffer(&bd, &init, &vb);
    const UINT stride = 16, off = 0;
    c->IASetVertexBuffers(0, 1, &vb, &stride, &off);
    c->IASetInputLayout(r.ilDepth);
    c->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    c->VSSetShader(r.vsDepth, nullptr, 0);
    c->PSSetShader(nullptr, nullptr, 0);
    c->RSSetState(r.rsNoCull);
    const D3D11_VIEWPORT vp{0, 0, kVW, kVH, 0, 1};
    c->RSSetViewports(1, &vp);
    c->OMSetRenderTargets(0, nullptr, r.dsv);
    c->OMSetDepthStencilState(s.reverse ? r.dssGreater : r.dssLess, 0);
    c->Draw(UINT(clip.size() / 4), 0);
    c->ClearState();
    Rel(vb);
}

void SetPreState(Dev& d, Res& r, int which) {
    auto* c = d.ctx;
    c->ClearState();
    const D3D11_VIEWPORT vps[2] = {{0, 0, kVW, kVH, 0, 1}, {10, 20, 100, 50, 0.2f, 0.8f}};
    if (which == 1) {
        c->RSSetViewports(1, vps);
        return;
    }
    if (which == 2) {
        c->RSSetViewports(1, vps);
        const UINT cnt = UINT(-1);
        c->CSSetUnorderedAccessViews(0, 1, &r.mvUAV, &cnt);
        c->PSSetShaderResources(3, 1, &r.otherSRV);
        return;
    }
    const UINT cnt[1] = {UINT(-1)};
    c->OMSetRenderTargetsAndUnorderedAccessViews(1, &r.sceneRTV, r.dsv, 1, 1, &r.uavA, cnt);
    c->CSSetUnorderedAccessViews(2, 1, &r.uavB, cnt);
    const float bf[4] = {0.1f, 0.2f, 0.3f, 0.4f};
    c->OMSetBlendState(r.bsA, bf, 0x0000FFFFu);
    c->OMSetDepthStencilState(r.dssA, 3);
    c->RSSetState(r.rsA);
    c->RSSetViewports(2, vps);
    const D3D11_RECT sc[2] = {{1, 2, 200, 100}, {5, 6, 50, 60}};
    c->RSSetScissorRects(2, sc);
    c->IASetInputLayout(r.ilA);
    c->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_POINTLIST);
    const UINT stride = 12, off = 4;
    c->IASetVertexBuffers(0, 1, &r.dummyBuf, &stride, &off);
    c->IASetVertexBuffers(3, 1, &r.dummyBuf, &stride, &off);
    c->IASetIndexBuffer(r.dummyBuf, DXGI_FORMAT_R16_UINT, 8);
    c->VSSetShader(r.vsA, nullptr, 0);
    c->GSSetShader(r.gsA, nullptr, 0);
    c->PSSetShader(r.psA, nullptr, 0);
    for (UINT slot : {0u, 1u, 5u}) {
        c->VSSetConstantBuffers(slot, 1, &r.dummyCB);
        c->PSSetConstantBuffers(slot, 1, &r.dummyCB);
        c->GSSetConstantBuffers(slot, 1, &r.dummyCB);
    }

    c->PSSetShaderResources(5, 1, &r.mvSRV);
    c->VSSetShaderResources(0, 1, &r.mvSRV);
    c->CSSetShaderResources(3, 1, &r.mvSRV);
    c->PSSetShaderResources(0, 1, &r.otherSRV);
    c->PSSetShaderResources(6, 1, &r.otherSRV);
    c->PSSetShaderResources(120, 1, &r.otherSRV);
    c->VSSetShaderResources(7, 1, &r.otherSRV);
    c->GSSetShaderResources(2, 1, &r.otherSRV);
    c->DSSetShaderResources(4, 1, &r.otherSRV);
    c->HSSetShaderResources(1, 1, &r.otherSRV);
    c->PSSetSamplers(0, 1, &r.sampA);
    c->PSSetSamplers(3, 1, &r.sampA);
    c->VSSetSamplers(0, 1, &r.sampA);
}

struct Expect {
    int cls = 0;
    double mv[2]{};
    bool haveRef = false;
};

std::vector<Expect> Reference(const Scene& s) {
    std::vector<C4> ras(kNV), cur(kNV), prev(kNV);
    std::vector<double> sx(kNV), sy(kNV);
    const V3 camRel = s.cam - s.pa;

    const double growth = 4.0 * (1.0 / 16777215.0) / std::fabs(s.B);
    for (std::uint32_t v = 0; v < kNV; ++v) {
        const V3 wc = SkinWorld(s, s.verts, s.bone, v) - s.pa;
        const V3 wp = SkinWorld(s, s.vertsPrev, s.bonePrev, v) - s.ppa;
        const C4 c0 = Project(s.vpJ, wc);
        const double pull = kPull + 0.5 * growth * c0.w * c0.w;
        ras[v] = Project(s.vpJ, wc + Norm(camRel - wc) * pull);
        cur[v] = Project(s.vpCur, wc);
        prev[v] = Project(s.vpPrev, wp);
        sx[v] = (ras[v].x / ras[v].w * 0.5 + 0.5) * kVW;
        sy[v] = (0.5 - ras[v].y / ras[v].w * 0.5) * kVH;
    }
    std::vector<Expect> ex(std::size_t(kTW) * kTH);
    for (UINT y = 0; y < UINT(kVH); ++y)
        for (UINT x = 0; x < UINT(kVW); ++x) {
            const double px = x + 0.5, py = y + 0.5;
            double best = -1e9;
            std::size_t bt = 0;
            double bb[3]{};
            for (std::size_t t = 0; t < s.tris.size(); t += 3) {
                const std::uint32_t i0 = s.tris[t], i1 = s.tris[t + 1], i2 = s.tris[t + 2];
                const double area = (sx[i1] - sx[i0]) * (sy[i2] - sy[i0]) - (sy[i1] - sy[i0]) * (sx[i2] - sx[i0]);
                if (std::fabs(area) < 1e-12) continue;
                const std::uint32_t vi[3] = {i0, i1, i2};
                double b[3], margin = 1e9;
                for (int k = 0; k < 3; ++k) {
                    const std::uint32_t a0 = vi[(k + 1) % 3], a1 = vi[(k + 2) % 3];
                    const double e = (sx[a1] - sx[a0]) * (py - sy[a0]) - (sy[a1] - sy[a0]) * (px - sx[a0]);
                    b[k] = e / area;
                    const double len = std::hypot(sx[a1] - sx[a0], sy[a1] - sy[a0]);
                    margin = std::min(margin, (area > 0 ? e : -e) / std::max(len, 1e-9));
                }
                if (margin > best) { best = margin; bt = t; std::memcpy(bb, b, sizeof(b)); }
            }
            Expect& e = ex[std::size_t(y) * kTW + x];
            if (best < -0.75) { e.cls = 0; continue; }
            const std::uint32_t panel = s.tris[bt] / (kP * 2);
            if (best >= 0) {
                const std::uint32_t vi[3] = {s.tris[bt], s.tris[bt + 1], s.tris[bt + 2]};
                double q[3], sum = 0;
                for (int k = 0; k < 3; ++k) { q[k] = bb[k] / ras[vi[k]].w; sum += q[k]; }
                double cx = 0, cy = 0, cw = 0, qx = 0, qy = 0, qw = 0;
                for (int k = 0; k < 3; ++k) {
                    const double wk = q[k] / sum;
                    cx += wk * cur[vi[k]].x; cy += wk * cur[vi[k]].y; cw += wk * cur[vi[k]].w;
                    qx += wk * prev[vi[k]].x; qy += wk * prev[vi[k]].y; qw += wk * prev[vi[k]].w;
                }
                e.mv[0] = -0.5 * (cx / cw - qx / qw);
                e.mv[1] = 0.5 * (cy / cw - qy / qw);
                e.haveRef = true;
                if (panel >= 2) e.cls = best >= 0.75 ? 0 : 2;
                else if (best < 0.75) e.cls = 2;
                else e.cls = 1;
            } else {
                e.cls = 2;
            }
            if (panel >= 2 && best >= 0) e.cls = 0;
        }
    return ex;
}

bool ReadMV(Dev& d, Res& r, std::vector<float>& out) {
    D3D11_TEXTURE2D_DESC td{};
    r.mvTex->GetDesc(&td);
    td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ID3D11Texture2D* st = nullptr;
    if (FAILED(d.dev->CreateTexture2D(&td, nullptr, &st))) return false;
    d.ctx->CopyResource(st, r.mvTex);
    D3D11_MAPPED_SUBRESOURCE ms{};
    if (FAILED(d.ctx->Map(st, 0, D3D11_MAP_READ, 0, &ms))) { Rel(st); return false; }
    out.assign(std::size_t(kTW) * kTH * 2, 0.0f);
    for (UINT y = 0; y < kTH; ++y) {
        const auto* row = reinterpret_cast<const std::uint16_t*>(static_cast<const std::uint8_t*>(ms.pData) + std::size_t(y) * ms.RowPitch);
        for (UINT x = 0; x < kTW; ++x) {
            out[(std::size_t(y) * kTW + x) * 2] = HalfToFloat(row[x * 2]);
            out[(std::size_t(y) * kTW + x) * 2 + 1] = HalfToFloat(row[x * 2 + 1]);
        }
    }
    d.ctx->Unmap(st, 0);
    Rel(st);
    return true;
}

void Run(Dev& d, Res& r, dc::mv::Pass& pass, bool reverse, int preState, bool debug) {
    const char* name = preState == 0 ? "busy state" : preState == 1 ? "empty state" : "MV texture as compute UAV";
    std::printf("--- %s Z, %s%s\n", reverse ? "reverse" : "normal", name, debug ? ", debug vector" : "");
    const int failBefore = g_fail;
    const Scene s = MakeScene(reverse);

    {
        const double A0 = reverse ? -kNear / (kFar - kNear) : kFar / (kFar - kNear);
        const double B0 = reverse ? kNear * kFar / (kFar - kNear) : -kNear * kFar / (kFar - kNear);
        CHECK(std::fabs(s.A - A0) < 1e-6 && std::fabs(s.B - B0) < 1e-4, "depth fit A %.8f B %.5f vs %.8f %.5f", s.A, s.B, A0, B0);
        CHECK((s.B > 0) == reverse, "reverse-Z decision from the fit");
    }
    DrawSceneDepth(d, r, s);
    const float clr[4] = {kSentinel[0], kSentinel[1], 0, 0};
    d.ctx->ClearRenderTargetView(r.mvRTV, clr);

    dc::mv::Mesh mesh;
    mesh.vertexCount = kNV;
    mesh.indices = s.tris;
    mesh.boneIdx = s.idx4;
    mesh.weights = s.w4;
    dc::mv::Shape shape;
    std::string err;
    CHECK(shape.Build(d.dev, mesh, err), "Shape::Build: %s", err.c_str());
    CHECK(shape.PushVerts(d.ctx, s.vertsPrev.data(), s.vertsPrev.size()), "PushVerts (last frame)");
    CHECK(shape.PushVerts(d.ctx, s.verts.data(), s.verts.size()), "PushVerts (this frame)");
    float bc[24], bp[24];
    BoneRows(s.bone[0], s.pa, bc); BoneRows(s.bone[1], s.pa, bc + 12);
    BoneRows(s.bonePrev[0], s.ppa, bp); BoneRows(s.bonePrev[1], s.ppa, bp + 12);
    CHECK(shape.SetBones(d.dev, d.ctx, bc, bp, 2), "SetBones");

    dc::mv::Frame fr;
    fr.rtv = r.mvRTV;
    fr.depthRO = r.dsvRO;
    fr.depthSRV = r.depthSRV;
    fr.reverseZ = reverse;
    ToFloat(s.vpJ, fr.cb.vp);
    ToFloat(s.vpCur, fr.cb.vpCur);
    ToFloat(s.vpPrev, fr.cb.vpPrev);
    const V3 camRel = s.cam - s.pa;
    fr.cb.cam[0] = float(camRel.x); fr.cb.cam[1] = float(camRel.y); fr.cb.cam[2] = float(camRel.z);
    fr.cb.prm[2] = kPull; fr.cb.prm[3] = kTol;
    fr.cb.depth[0] = float(s.A); fr.cb.depth[1] = float(s.B); fr.cb.depth[2] = float(4.0 * (1.0 / 16777215.0) / std::fabs(s.B));
    fr.cb.depth[3] = debug ? 1.0f : 0.0f;
    fr.cb.dbg[0] = kDebug; fr.cb.dbg[1] = kDebug;

    SetPreState(d, r, preState);
    const Snapshot before = Snap(d.ctx);
    const std::vector<dc::mv::Shape*> items{&shape};
    const int drawn = pass.Draw(d.ctx, fr, items);
    const Snapshot after = Snap(d.ctx);
    CHECK(drawn == 1, "Pass::Draw drew %d shapes", drawn);
    std::string diff;
    CHECK(Same(before, after, diff), "pipeline state not restored: %s", diff.c_str());
    if (diff.empty()) std::printf("state: %zu bindings and %zu values identical before and after\n", before.ptrs.size(), before.vals.size());
    d.ctx->ClearState();

    std::vector<float> got;
    CHECK(ReadMV(d, r, got), "readback");
    const std::vector<Expect> ex = Reference(s);
    int must = 0, wrote = 0, missed = 0, keptBad = 0, mismatch = 0, edgeChecked = 0, outside = 0;
    double maxErr = 0, maxMag = 0;
    for (UINT y = 0; y < kTH; ++y)
        for (UINT x = 0; x < kTW; ++x) {
            const std::size_t i = std::size_t(y) * kTW + x;
            const float gx = got[i * 2], gy = got[i * 2 + 1];
            const bool written = !(gx == kSentinel[0] && gy == kSentinel[1]);
            if (x >= UINT(kVW) || y >= UINT(kVH)) { outside += written; continue; }
            const Expect& e = ex[i];
            if (e.cls == 0) { keptBad += written; continue; }
            if (e.cls == 1) { ++must; if (!written) ++missed; }
            if (!written) continue;
            ++wrote;
            if (e.cls == 2) ++edgeChecked;
            const double rx = debug ? kDebug : e.mv[0], ry = debug ? kDebug : e.mv[1];
            if (!debug && !e.haveRef) continue;
            const double err = std::max(std::fabs(gx - rx), std::fabs(gy - ry));
            maxErr = std::max(maxErr, err);
            maxMag = std::max(maxMag, std::max(std::fabs(rx), std::fabs(ry)));
            if (err > 1e-3) {
                if (mismatch < 5) std::printf("  pixel %u,%u: got %.5f %.5f, expected %.5f %.5f\n", x, y, gx, gy, rx, ry);
                ++mismatch;
            }
        }
    std::printf("pixels: %d must be written, %d written (%d at edges), %d missed; max error %.2e (vectors up to %.4f)\n", must, wrote,
                edgeChecked, missed, maxErr, maxMag);
    CHECK(must >= 300, "too few interior cloak pixels (%d): scene set-up", must);
    CHECK(missed <= must / 100, "%d of %d interior cloak pixels not written", missed, must);
    CHECK(mismatch == 0, "%d written vectors differ from the reference by more than 1e-3", mismatch);
    CHECK(keptBad == 0, "%d pixels written that must keep their value (rejected depth, occluded, background)", keptBad);
    CHECK(outside == 0, "%d pixels written outside the viewport", outside);
    if (!debug) CHECK(maxMag > 0.005, "the reference vectors are too small to mean anything (%.4f)", maxMag);
    std::printf("%s\n", g_fail == failBefore ? "PASS" : "FAILED");
}

}

bool CheckMaskBuffer(Dev& d) {
    using namespace dcp::fits;
    const std::vector<std::uint16_t> ids{3,4,2, 0,1,2, 2,4,3};
    LiveIndices mask;
    mask.init(ids);
    D3D11_BUFFER_DESC bd{};
    bd.ByteWidth=UINT(ids.size()*sizeof(ids[0]));
    bd.BindFlags=D3D11_BIND_INDEX_BUFFER;
    bd.Usage=D3D11_USAGE_DEFAULT;
    D3D11_SUBRESOURCE_DATA init{ids.data(),0,0};
    ID3D11Buffer *gpu=nullptr,*read=nullptr;
    if (FAILED(d.dev->CreateBuffer(&bd,&init,&gpu))) return false;
    bd.BindFlags=0; bd.Usage=D3D11_USAGE_STAGING; bd.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
    if (FAILED(d.dev->CreateBuffer(&bd,nullptr,&read))) { Rel(gpu); return false; }
    auto check=[&](const std::vector<U>& hits,const std::vector<std::uint16_t>& want) {
        if (!mask.update(ids,hits) || mask.update(ids,hits)) return false;
        d.ctx->UpdateSubresource(gpu,0,nullptr,mask.draw.data(),0,0);
        d.ctx->CopyResource(read,gpu);
        D3D11_MAPPED_SUBRESOURCE mapped{};
        if (FAILED(d.ctx->Map(read,0,D3D11_MAP_READ,0,&mapped))) return false;
        const bool ok=!std::memcmp(mapped.pData,want.data(),bd.ByteWidth);
        d.ctx->Unmap(read,0);
        return ok;
    };
    bool ok=!mask.update(ids,{triangle(12,15,18)}) &&
        check({triangle(2,3,4)},{3,3,3,0,1,2,2,2,2}) &&
        check({triangle(0,1,2)},{3,4,2,0,0,0,2,4,3}) && check({},ids);
    Rel(gpu); Rel(read);
    return ok;
}

int main() {
    Dev d;
    const D3D_FEATURE_LEVEL fl[1] = {D3D_FEATURE_LEVEL_11_0};
    if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, fl, 1, D3D11_SDK_VERSION, &d.dev, nullptr, &d.ctx))) {
        std::printf("FAIL: no WARP device\n");
        return 1;
    }
    if (!CheckMaskBuffer(d)) { std::printf("FAIL: live armour indices\n"); return 1; }
    std::printf("Live armour indices on WARP, hide, switch and restore: PASS\n");
    Res r;
    if (!MakeRes(d, r)) { std::printf("FAIL: test resources\n"); return 1; }
    dc::mv::Pass pass;
    std::string err;
    if (!pass.Init(d.dev, &D3DCompile, err)) { std::printf("FAIL: Pass::Init: %s\n", err.c_str()); return 1; }

    Run(d, r, pass, false, 0, false);
    Run(d, r, pass, true, 1, false);
    Run(d, r, pass, false, 2, false);
    Run(d, r, pass, true, 0, true);

    pass.Release();
    r.Release();
    Rel(d.ctx);
    Rel(d.dev);
    std::printf(g_fail ? "mv_offline: %d check(s) FAILED\n" : "mv_offline: all checks passed\n", g_fail);
    return g_fail ? 1 : 0;
}
