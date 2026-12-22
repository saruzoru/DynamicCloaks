// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "cloak_mv.h"

#include <d3dcompiler.h>

#include <algorithm>
#include <cstring>
#include <iterator>
#include <memory>

namespace dc::mv {
const char* const kShader = R"(
cbuffer MVCB : register(b0) {
    row_major float4x4 VP;
    row_major float4x4 VPCur;
    row_major float4x4 VPPrev;
    float4 camPos;
    float4 prm;
    float4 depthLin;
    float4 dbg;
};
Buffer<float4> VertsCur : register(t0);
Buffer<float4> VertsPrev : register(t1);
Buffer<uint4> SkinIdx : register(t2);
Buffer<float4> SkinW : register(t3);
Buffer<float4> Bones : register(t4);
Texture2D<float> SceneDepth : register(t5);
float3 SkinP(float3 p, uint v, uint rowBase) {
    const uint4 bi = SkinIdx[v];
    const float4 w = SkinW[v];
    const float4 q = float4(p, 1);
    float3 r = 0;
    [unroll] for (int k = 0; k < 4; ++k) {
        const uint b = rowBase + bi[k] * 3;
        r += w[k] * float3(dot(Bones[b], q), dot(Bones[b + 1], q), dot(Bones[b + 2], q));
    }
    return r;
}
struct VSOut {
    float4 pos : SV_Position;
    float4 cur : TEXCOORD0;
    float4 prev : TEXCOORD1;
    float vw : TEXCOORD2;
};
VSOut VS_MV(uint vid : SV_VertexID) {
    const float3 wc = SkinP(VertsCur[vid].xyz, vid, 0);
    const float3 wp = SkinP(VertsPrev[vid].xyz, vid, (uint)dbg.z * 3);


    const float4 c0 = mul(float4(wc, 1), VP);
    const float pull = prm.z + 0.5 * depthLin.z * c0.w * c0.w;
    VSOut o;
    o.pos = mul(float4(wc + normalize(camPos.xyz - wc) * pull, 1), VP);
    o.cur = mul(float4(wc, 1), VPCur);
    o.prev = mul(float4(wp, 1), VPPrev);
    o.vw = o.pos.w;
    return o;
}
float2 PS_MV(VSOut i) : SV_Target {


    const float d = SceneDepth.Load(int3(int2(i.pos.xy), 0));
    const float sceneW = depthLin.y / (d - depthLin.x);
    const float pull = prm.z + 0.5 * depthLin.z * i.vw * i.vw;
    if (!(abs(sceneW - (i.vw + pull)) <= prm.w + depthLin.z * i.vw * i.vw)) discard;
    if (depthLin.w > 0.5) return dbg.xy;
    return float2(-0.5, 0.5) * (i.cur.xy / i.cur.w - i.prev.xy / i.prev.w);
}
)";

namespace {
template <class T> void Rel(T*& p) {
    if (p) { p->Release(); p = nullptr; }
}

bool MakeBuffer(ID3D11Device* dev, UINT bytes, DXGI_FORMAT fmt, UINT count, const void* init, bool dynamic,
                ID3D11Buffer*& buf, ID3D11ShaderResourceView*& srv) {
    Rel(srv);
    Rel(buf);
    D3D11_BUFFER_DESC bd{};
    bd.ByteWidth = bytes;
    bd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    bd.Usage = dynamic ? D3D11_USAGE_DYNAMIC : D3D11_USAGE_IMMUTABLE;
    bd.CPUAccessFlags = dynamic ? D3D11_CPU_ACCESS_WRITE : 0;
    D3D11_SUBRESOURCE_DATA sd{init, 0, 0};
    if (FAILED(dev->CreateBuffer(&bd, init ? &sd : nullptr, &buf)) || !buf) return false;
    D3D11_SHADER_RESOURCE_VIEW_DESC vd{};
    vd.Format = fmt;
    vd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
    vd.Buffer.FirstElement = 0;
    vd.Buffer.NumElements = count;
    if (FAILED(dev->CreateShaderResourceView(buf, &vd, &srv)) || !srv) { Rel(buf); return false; }
    return true;
}

bool Upload(ID3D11DeviceContext* ctx, ID3D11Buffer* buf, const void* src, std::size_t bytes) {
    D3D11_MAPPED_SUBRESOURCE ms{};
    if (FAILED(ctx->Map(buf, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms)) || !ms.pData) return false;
    std::memcpy(ms.pData, src, bytes);
    ctx->Unmap(buf, 0);
    return true;
}

constexpr UINT kSrv = D3D11_COMMONSHADER_INPUT_RESOURCE_SLOT_COUNT;
constexpr UINT kUav = D3D11_PS_CS_UAV_REGISTER_COUNT;
constexpr UINT kCi = 256;
constexpr UINT kVp = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;

struct Saved {
    ID3D11RenderTargetView* rtv[D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT]{};
    ID3D11DepthStencilView* dsv = nullptr;
    ID3D11UnorderedAccessView* omUav[kUav]{};
    ID3D11UnorderedAccessView* csUav[kUav]{};
    ID3D11BlendState* bs = nullptr;
    float bf[4]{};
    UINT mask = 0;
    ID3D11DepthStencilState* dss = nullptr;
    UINT ref = 0;
    ID3D11RasterizerState* rs = nullptr;
    D3D11_VIEWPORT vp[kVp]{};
    UINT nvp = 0;
    D3D11_RECT sc[kVp]{};
    UINT nsc = 0;
    ID3D11InputLayout* il = nullptr;
    D3D11_PRIMITIVE_TOPOLOGY topo = D3D11_PRIMITIVE_TOPOLOGY_UNDEFINED;
    ID3D11Buffer* ib = nullptr;
    DXGI_FORMAT ibf = DXGI_FORMAT_UNKNOWN;
    UINT ibo = 0;
    ID3D11VertexShader* vs = nullptr;
    ID3D11PixelShader* ps = nullptr;
    ID3D11GeometryShader* gs = nullptr;
    ID3D11HullShader* hs = nullptr;
    ID3D11DomainShader* ds = nullptr;
    ID3D11ClassInstance* ci[5][kCi]{};
    UINT nci[5]{};
    ID3D11Buffer* vsCb = nullptr;
    ID3D11Buffer* psCb = nullptr;
    ID3D11ShaderResourceView* srv[6][kSrv]{};
};

void Capture(ID3D11DeviceContext* c, Saved& s) {
    c->OMGetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, s.rtv, &s.dsv);
    c->OMGetRenderTargetsAndUnorderedAccessViews(0, nullptr, nullptr, 0, kUav, s.omUav);
    c->CSGetUnorderedAccessViews(0, kUav, s.csUav);
    c->OMGetBlendState(&s.bs, s.bf, &s.mask);
    c->OMGetDepthStencilState(&s.dss, &s.ref);
    c->RSGetState(&s.rs);
    s.nvp = kVp;
    c->RSGetViewports(&s.nvp, s.vp);
    s.nsc = kVp;
    c->RSGetScissorRects(&s.nsc, s.sc);
    c->IAGetInputLayout(&s.il);
    c->IAGetPrimitiveTopology(&s.topo);
    c->IAGetIndexBuffer(&s.ib, &s.ibf, &s.ibo);
    for (UINT& n : s.nci) n = kCi;
    c->VSGetShader(&s.vs, s.ci[0], &s.nci[0]);
    c->PSGetShader(&s.ps, s.ci[1], &s.nci[1]);
    c->GSGetShader(&s.gs, s.ci[2], &s.nci[2]);
    c->HSGetShader(&s.hs, s.ci[3], &s.nci[3]);
    c->DSGetShader(&s.ds, s.ci[4], &s.nci[4]);
    c->VSGetConstantBuffers(0, 1, &s.vsCb);
    c->PSGetConstantBuffers(0, 1, &s.psCb);
    c->VSGetShaderResources(0, kSrv, s.srv[0]);
    c->HSGetShaderResources(0, kSrv, s.srv[1]);
    c->DSGetShaderResources(0, kSrv, s.srv[2]);
    c->GSGetShaderResources(0, kSrv, s.srv[3]);
    c->PSGetShaderResources(0, kSrv, s.srv[4]);
    c->CSGetShaderResources(0, kSrv, s.srv[5]);
}

void Restore(ID3D11DeviceContext* c, Saved& s) {
    bool anyOmUav = false;
    for (auto* u : s.omUav) anyOmUav |= u != nullptr;
    if (anyOmUav) {
        UINT nRtv = 0, start = kUav;
        for (UINT i = 0; i < D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT; ++i)
            if (s.rtv[i]) nRtv = i + 1;
        for (UINT u = 0; u < kUav; ++u)
            if (s.omUav[u]) { start = u; break; }
        start = std::max(start, nRtv);
        UINT counts[kUav];
        std::fill(std::begin(counts), std::end(counts), UINT(-1));
        c->OMSetRenderTargetsAndUnorderedAccessViews(nRtv, s.rtv, s.dsv, start, kUav - start, s.omUav + start, counts);
    } else {
        c->OMSetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, s.rtv, s.dsv);
    }
    {
        UINT counts[kUav];
        std::fill(std::begin(counts), std::end(counts), UINT(-1));
        c->CSSetUnorderedAccessViews(0, kUav, s.csUav, counts);
    }
    c->OMSetBlendState(s.bs, s.bf, s.mask);
    c->OMSetDepthStencilState(s.dss, s.ref);
    c->RSSetState(s.rs);
    c->RSSetViewports(s.nvp, s.vp);
    c->RSSetScissorRects(s.nsc, s.sc);
    c->IASetInputLayout(s.il);
    c->IASetPrimitiveTopology(s.topo);
    c->IASetIndexBuffer(s.ib, s.ibf, s.ibo);
    c->VSSetShader(s.vs, s.ci[0], s.nci[0]);
    c->PSSetShader(s.ps, s.ci[1], s.nci[1]);
    c->GSSetShader(s.gs, s.ci[2], s.nci[2]);
    c->HSSetShader(s.hs, s.ci[3], s.nci[3]);
    c->DSSetShader(s.ds, s.ci[4], s.nci[4]);
    c->VSSetConstantBuffers(0, 1, &s.vsCb);
    c->PSSetConstantBuffers(0, 1, &s.psCb);
    c->VSSetShaderResources(0, kSrv, s.srv[0]);
    c->HSSetShaderResources(0, kSrv, s.srv[1]);
    c->DSSetShaderResources(0, kSrv, s.srv[2]);
    c->GSSetShaderResources(0, kSrv, s.srv[3]);
    c->PSSetShaderResources(0, kSrv, s.srv[4]);
    c->CSSetShaderResources(0, kSrv, s.srv[5]);

    for (auto*& r : s.rtv) Rel(r);
    Rel(s.dsv);
    for (auto*& u : s.omUav) Rel(u);
    for (auto*& u : s.csUav) Rel(u);
    Rel(s.bs); Rel(s.dss); Rel(s.rs); Rel(s.il); Rel(s.ib);
    Rel(s.vs); Rel(s.ps); Rel(s.gs); Rel(s.hs); Rel(s.ds);
    for (int k = 0; k < 5; ++k)
        for (UINT i = 0; i < std::min(s.nci[k], kCi); ++i) Rel(s.ci[k][i]);
    Rel(s.vsCb); Rel(s.psCb);
    for (auto& stage : s.srv)
        for (auto*& v : stage) Rel(v);
}

}

bool Shape::Build(ID3D11Device* dev, const Mesh& m, std::string& err) {
    Release();
    const UINT nv = m.vertexCount;
    if (!nv || m.indices.empty() || m.indices.size() % 3 || m.boneIdx.size() != std::size_t(nv) * 4 ||
        m.weights.size() != std::size_t(nv) * 4) {
        err = "mesh incomplete (" + std::to_string(m.indices.size()) + " indices, bones " + std::to_string(m.boneIdx.size()) + ", weights " +
              std::to_string(m.weights.size()) + " for " + std::to_string(nv) + " vertices)";
        return false;
    }
    for (std::uint32_t i : m.indices) {
        if (i >= nv) { err = "index " + std::to_string(i) + " past the " + std::to_string(nv) + " vertices"; return false; }
    }
    bool ok = MakeBuffer(dev, nv * 16, DXGI_FORMAT_R32G32B32A32_UINT, nv, m.boneIdx.data(), false, bIdx_, sIdx_) &&
              MakeBuffer(dev, nv * 16, DXGI_FORMAT_R32G32B32A32_FLOAT, nv, m.weights.data(), false, bW_, sW_) &&
              MakeBuffer(dev, nv * 16, DXGI_FORMAT_R32G32B32A32_FLOAT, nv, nullptr, true, bVerts_[0], sVerts_[0]) &&
              MakeBuffer(dev, nv * 16, DXGI_FORMAT_R32G32B32A32_FLOAT, nv, nullptr, true, bVerts_[1], sVerts_[1]);
    D3D11_BUFFER_DESC ib{};
    ib.ByteWidth = UINT(m.indices.size() * 4);
    ib.Usage = D3D11_USAGE_IMMUTABLE;
    ib.BindFlags = D3D11_BIND_INDEX_BUFFER;
    D3D11_SUBRESOURCE_DATA isd{m.indices.data(), 0, 0};
    ok = ok && SUCCEEDED(dev->CreateBuffer(&ib, &isd, &bIndex_)) && bIndex_;
    if (!ok) { err = "buffers could not be created"; Release(); return false; }
    nv_ = nv;
    indexCount_ = UINT(m.indices.size());
    latest_ = -1;
    ok_ = true;
    return true;
}

void Shape::Release() {
    Rel(sIdx_); Rel(sW_); Rel(sBones_);
    Rel(bIdx_); Rel(bW_); Rel(bBones_); Rel(bIndex_);
    for (int k = 0; k < 2; ++k) { Rel(sVerts_[k]); Rel(bVerts_[k]); }
    ok_ = false;
    latest_ = -1;
    nv_ = bones_ = boneCap_ = indexCount_ = 0;
}

bool Shape::PushVerts(ID3D11DeviceContext* ctx, const float* verts, std::size_t floats) {
    if (!ok_ || !verts || floats != std::size_t(nv_) * 4) return false;
    const int slot = latest_ < 0 ? 0 : (latest_ ^ 1);
    if (!Upload(ctx, bVerts_[slot], verts, floats * 4)) return false;
    latest_ = slot;
    return true;
}

bool Shape::SetBones(ID3D11Device* dev, ID3D11DeviceContext* ctx, const float* cur, const float* prev, std::uint32_t boneCount) {
    if (!ok_ || !boneCount || !cur || !prev) return false;
    const UINT rows = boneCount * 6;
    if (rows > boneCap_) {
        const UINT cap = std::max<UINT>(rows, 16 * 6);
        if (!MakeBuffer(dev, cap * 16, DXGI_FORMAT_R32G32B32A32_FLOAT, cap, nullptr, true, bBones_, sBones_)) { boneCap_ = 0; return false; }
        boneCap_ = cap;
    }
    D3D11_MAPPED_SUBRESOURCE ms{};
    if (FAILED(ctx->Map(bBones_, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms)) || !ms.pData) return false;
    auto* dst = static_cast<float*>(ms.pData);
    std::memcpy(dst, cur, std::size_t(boneCount) * 12 * 4);
    std::memcpy(dst + std::size_t(boneCount) * 12, prev, std::size_t(boneCount) * 12 * 4);
    ctx->Unmap(bBones_, 0);
    bones_ = boneCount;
    return true;
}

bool Pass::Compile(CompileFn compile, ID3DBlob** vsOut, ID3DBlob** psOut, std::string& err) {
    *vsOut = *psOut = nullptr;
    if (!compile) { err = "no shader compiler"; return false; }
    ID3DBlob *vsb = nullptr, *psb = nullptr, *eb = nullptr;
    const std::size_t len = std::strlen(kShader);
    auto fail = [&](const std::string& what) {
        err = what;
        if (eb && eb->GetBufferPointer()) err += ": " + std::string(static_cast<const char*>(eb->GetBufferPointer()));
        Rel(eb); Rel(vsb); Rel(psb);
        return false;
    };
    if (FAILED(compile(kShader, len, "dc_mv", nullptr, nullptr, "VS_MV", "vs_5_0", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &vsb, &eb)) || !vsb)
        return fail("vertex shader did not compile");
    Rel(eb);
    if (FAILED(compile(kShader, len, "dc_mv", nullptr, nullptr, "PS_MV", "ps_5_0", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &psb, &eb)) || !psb)
        return fail("pixel shader did not compile");
    Rel(eb);
    *vsOut = vsb;
    *psOut = psb;
    return true;
}

bool Pass::Init(ID3D11Device* dev, CompileFn compile, std::string& err) {
    ID3DBlob *vsb = nullptr, *psb = nullptr;
    if (!Compile(compile, &vsb, &psb, err)) { Release(); return false; }
    const bool ok = Create(dev, vsb, psb, err);
    Rel(vsb);
    Rel(psb);
    return ok;
}

bool Pass::Create(ID3D11Device* dev, ID3DBlob* vsb, ID3DBlob* psb, std::string& err) {
    Release();
    if (!dev || !vsb || !psb) { err = "no device or no compiled shaders"; return false; }
    auto fail = [&](const std::string& what) {
        err = what;
        Release();
        return false;
    };
    if (FAILED(dev->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &vs_)) ||
        FAILED(dev->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &ps_)))
        return fail("shaders could not be created");
    D3D11_BUFFER_DESC cb{};
    cb.ByteWidth = sizeof(CB);
    cb.Usage = D3D11_USAGE_DYNAMIC;
    cb.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cb.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    D3D11_BLEND_DESC bd{};
    bd.RenderTarget[0].BlendEnable = FALSE;
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_RED | D3D11_COLOR_WRITE_ENABLE_GREEN;
    D3D11_DEPTH_STENCIL_DESC dd{};
    dd.DepthEnable = TRUE;
    dd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    dd.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    dd.StencilEnable = FALSE;
    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    bool ok = SUCCEEDED(dev->CreateBuffer(&cb, nullptr, &cb_)) && SUCCEEDED(dev->CreateBlendState(&bd, &blend_)) &&
              SUCCEEDED(dev->CreateDepthStencilState(&dd, &dsLE_));
    dd.DepthFunc = D3D11_COMPARISON_GREATER_EQUAL;
    ok = ok && SUCCEEDED(dev->CreateDepthStencilState(&dd, &dsGE_)) && SUCCEEDED(dev->CreateRasterizerState(&rd, &rs_));
    if (!ok) return fail("states could not be created");
    ok_ = true;
    return true;
}

void Pass::Release() {
    Rel(vs_); Rel(ps_); Rel(cb_); Rel(blend_); Rel(dsLE_); Rel(dsGE_); Rel(rs_);
    ok_ = false;
}

int Pass::Draw(ID3D11DeviceContext* ctx, const Frame& f, const std::vector<Shape*>& shapes) {
    if (!ok_ || !ctx || !f.rtv || !f.depthRO || !f.depthSRV || shapes.empty()) return 0;
    auto saved = std::make_unique<Saved>();
    Capture(ctx, *saved);

    const float bf[4]{};
    ctx->OMSetRenderTargets(1, &f.rtv, f.depthRO);
    ctx->OMSetBlendState(blend_, bf, 0xFFFFFFFFu);
    ctx->OMSetDepthStencilState(f.reverseZ ? dsGE_ : dsLE_, 0);
    ctx->RSSetState(rs_);
    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(vs_, nullptr, 0);
    ctx->PSSetShader(ps_, nullptr, 0);
    ctx->GSSetShader(nullptr, nullptr, 0);
    ctx->HSSetShader(nullptr, nullptr, 0);
    ctx->DSSetShader(nullptr, nullptr, 0);
    ctx->VSSetConstantBuffers(0, 1, &cb_);
    ctx->PSSetConstantBuffers(0, 1, &cb_);

    int drawn = 0;
    for (Shape* s : shapes) {
        if (!s || !s->ok_ || s->latest_ < 0 || !s->bones_ || !s->sBones_) continue;
        CB cb = f.cb;
        cb.dbg[2] = float(s->bones_);
        if (!Upload(ctx, cb_, &cb, sizeof(cb))) continue;
        ID3D11ShaderResourceView* vsr[5] = {s->sVerts_[s->latest_], s->sVerts_[s->latest_ ^ 1], s->sIdx_, s->sW_, s->sBones_};
        ctx->VSSetShaderResources(0, 5, vsr);
        ctx->PSSetShaderResources(5, 1, &f.depthSRV);
        ctx->IASetIndexBuffer(s->bIndex_, DXGI_FORMAT_R32_UINT, 0);
        ctx->DrawIndexed(s->indexCount_, 0, 0);
        ++drawn;
    }

    Restore(ctx, *saved);
    return drawn;
}

}
