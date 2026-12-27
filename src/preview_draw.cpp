// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "preview_draw.h"
#include "d3d_state.h"

#include <cmath>
#include <cstring>

namespace dc::preview {
namespace {
using d3d::Rel;

const char* const kShader = R"(
cbuffer C : register(b0) {
    row_major float4x4 VP;
    float4 Eye;
    float4 Look;
    float4 Tint;
};
Buffer<float4> Still : register(t0);
Buffer<float4> Live : register(t1);
Texture2D Diffuse : register(t0);
SamplerState Smp : register(s0);
struct V { float4 pos : SV_Position; float3 at : TEXCOORD0; float3 n : TEXCOORD1; float2 uv : TEXCOORD2; };
V VSMain(uint id : SV_VertexID) {
    const uint first = (uint)Look.w;
    float4 a, b;
    if (id < first) { a = Still[id * 2]; b = Still[id * 2 + 1]; }
    else { a = Live[(id - first) * 2]; b = Live[(id - first) * 2 + 1]; }
    V o;
    o.pos = mul(VP, float4(a.xyz, 1));
    o.at = a.xyz;
    o.n = b.xyz;
    o.uv = float2(a.w, b.w);
    return o;
}
float4 PSMain(V i, bool front : SV_IsFrontFace) : SV_Target {
    float4 c = float4(0.42, 0.42, 0.42, 1);
    if (Look.z > 0.5) c = Diffuse.Sample(Smp, i.uv);
    if (Look.x > 0.5) clip(c.a - 0.35);
    if (Look.y > 0.5) return float4(0.86, 0.16, 0.12, 1);
    if (Tint.w > 0.5) c.rgb = c.rgb * c.rgb + 2 * Tint.rgb * c.rgb * (1 - c.rgb);
    float3 view = normalize(Eye.xyz - i.at);
    float3 n = normalize(i.n);
    if (dot(n, view) < 0) n = -n;
    float3 side = normalize(cross(view, float3(0, 0, 1)));
    float3 key = normalize(view + side * 0.7 + float3(0, 0, 0.9));
    float3 rim = normalize(-side + float3(0, 0, 0.35) - view * 0.3);
    float light = 0.42 + 0.95 * saturate(dot(n, key)) + 0.30 * saturate(dot(n, rim));
    float shine = 0.12 * pow(saturate(dot(n, normalize(key + view))), 24);
    return float4(saturate(c.rgb * light * 1.25 + shine), 1);
}
)";

struct Constants {
    float vp[4][4];
    float eye[4];
    float look[4];
    float tint[4];
};
constexpr UINT kSamples = 4;
}

void Painter::release() {
    for (int i = 0; i < 2; ++i) { Rel(vsrv_[i]); Rel(vb_[i]); room_[i] = 0; }
    Rel(ib_); iroom_ = 0;
    Rel(picture_); Rel(rtv_); Rel(dsv_); Rel(color_); Rel(flat_); Rel(z_);
    Rel(vs_); Rel(ps_); Rel(cb_); Rel(sampler_); Rel(blend_); Rel(depth_); Rel(twoSided_); Rel(oneSided_); Rel(behind_);
    shown_.reset();
    dev_ = nullptr;
    w_ = h_ = 0;
}

bool Painter::setup(ID3D11Device* dev, CompileFn compile, std::string& why) {
    if (dev_ == dev) return true;
    release();
    if (!compile) { why = "d3dcompiler_47.dll not found"; return false; }
    const auto build = [&](const char* entry, const char* model) -> ID3DBlob* {
        ID3DBlob *code = nullptr, *err = nullptr;
        const HRESULT hr = compile(kShader, std::strlen(kShader), "preview", nullptr, nullptr, entry, model, D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &code, &err);
        if (FAILED(hr)) { why = err ? std::string(static_cast<const char*>(err->GetBufferPointer()), err->GetBufferSize()) : "the shader does not compile"; Rel(code); }
        Rel(err);
        return code;
    };
    ID3DBlob *v = build("VSMain", "vs_5_0"), *p = v ? build("PSMain", "ps_5_0") : nullptr;
    bool ok = v && p && SUCCEEDED(dev->CreateVertexShader(v->GetBufferPointer(), v->GetBufferSize(), nullptr, &vs_)) &&
              SUCCEEDED(dev->CreatePixelShader(p->GetBufferPointer(), p->GetBufferSize(), nullptr, &ps_));
    Rel(v); Rel(p);
    D3D11_BUFFER_DESC cd{sizeof(Constants), D3D11_USAGE_DYNAMIC, D3D11_BIND_CONSTANT_BUFFER, D3D11_CPU_ACCESS_WRITE, 0, 0};
    ok = ok && SUCCEEDED(dev->CreateBuffer(&cd, nullptr, &cb_));
    D3D11_SAMPLER_DESC sd{};
    sd.Filter = D3D11_FILTER_ANISOTROPIC;
    sd.MaxAnisotropy = 8;
    sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_WRAP;
    sd.ComparisonFunc = D3D11_COMPARISON_NEVER;
    sd.MaxLOD = D3D11_FLOAT32_MAX;
    ok = ok && SUCCEEDED(dev->CreateSamplerState(&sd, &sampler_));
    D3D11_BLEND_DESC bd{};
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    ok = ok && SUCCEEDED(dev->CreateBlendState(&bd, &blend_));
    D3D11_DEPTH_STENCIL_DESC dd{};
    dd.DepthEnable = TRUE;
    dd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dd.DepthFunc = D3D11_COMPARISON_LESS;
    ok = ok && SUCCEEDED(dev->CreateDepthStencilState(&dd, &depth_));
    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    rd.MultisampleEnable = TRUE;
    ok = ok && SUCCEEDED(dev->CreateRasterizerState(&rd, &twoSided_));
    rd.CullMode = D3D11_CULL_BACK;
    rd.FrontCounterClockwise = TRUE;
    ok = ok && SUCCEEDED(dev->CreateRasterizerState(&rd, &oneSided_));

    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthBias = 24;
    rd.SlopeScaledDepthBias = 1.5f;
    ok = ok && SUCCEEDED(dev->CreateRasterizerState(&rd, &behind_));
    if (!ok) { if (why.empty()) why = "the graphics card refused a resource"; release(); return false; }
    dev_ = dev;
    return true;
}

bool Painter::resize(ID3D11Device* dev, unsigned width, unsigned height) {
    if (w_ == width && h_ == height && picture_) return true;
    Rel(picture_); Rel(rtv_); Rel(dsv_); Rel(color_); Rel(flat_); Rel(z_);
    w_ = h_ = 0;
    D3D11_TEXTURE2D_DESC td{};
    td.Width = width;
    td.Height = height;
    td.MipLevels = td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = kSamples;
    td.BindFlags = D3D11_BIND_RENDER_TARGET;
    bool ok = SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &color_)) && SUCCEEDED(dev->CreateRenderTargetView(color_, nullptr, &rtv_));
    td.Format = DXGI_FORMAT_D32_FLOAT;
    td.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    ok = ok && SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &z_)) && SUCCEEDED(dev->CreateDepthStencilView(z_, nullptr, &dsv_));
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    ok = ok && SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &flat_)) && SUCCEEDED(dev->CreateShaderResourceView(flat_, nullptr, &picture_));
    if (ok) { w_ = width; h_ = height; }
    return ok;
}

bool Painter::fill(ID3D11Device* dev, ID3D11DeviceContext* ctx, int slot, const void* data, std::size_t floats4) {
    if (!vb_[slot] || room_[slot] < floats4) {
        Rel(vsrv_[slot]); Rel(vb_[slot]);
        room_[slot] = std::max<std::size_t>(floats4 + floats4 / 4, 256);
        D3D11_BUFFER_DESC bd{UINT(room_[slot] * 16), D3D11_USAGE_DYNAMIC, D3D11_BIND_SHADER_RESOURCE, D3D11_CPU_ACCESS_WRITE, 0, 0};
        D3D11_SHADER_RESOURCE_VIEW_DESC vd{};
        vd.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
        vd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
        vd.Buffer.NumElements = UINT(room_[slot]);
        if (FAILED(dev->CreateBuffer(&bd, nullptr, &vb_[slot])) || FAILED(dev->CreateShaderResourceView(vb_[slot], &vd, &vsrv_[slot]))) { room_[slot] = 0; return false; }
    }
    if (!floats4) return true;
    D3D11_MAPPED_SUBRESOURCE ms{};
    if (FAILED(ctx->Map(vb_[slot], 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) return false;
    std::memcpy(ms.pData, data, floats4 * 16);
    ctx->Unmap(vb_[slot], 0);
    return true;
}

bool Painter::paint(ID3D11Device* dev, ID3D11DeviceContext* ctx, CompileFn compile, const Frame& frame, const View& view,
                    const TextureFn& texture, unsigned width, unsigned height, std::string& why) {
    if (!dev || !ctx || !frame.still || width < 8 || height < 8 || width > 4096 || height > 4096) { why = "nothing to draw"; return false; }
    if (!setup(dev, compile, why)) return false;
    if (!resize(dev, width, height)) { why = "no memory for the picture"; return false; }
    if (shown_ != frame.still) {
        if (!fill(dev, ctx, 0, frame.still->verts.data(), frame.still->verts.size() / 4)) { why = "no memory for the armour"; return false; }
        shown_ = frame.still;
    }
    if (!fill(dev, ctx, 1, frame.live.data(), frame.live.size() / 4)) { why = "no memory for the cape"; return false; }
    if (!ib_ || iroom_ < frame.indices.size()) {
        Rel(ib_);
        iroom_ = frame.indices.size() + frame.indices.size() / 4 + 64;
        D3D11_BUFFER_DESC bd{UINT(iroom_ * 4), D3D11_USAGE_DYNAMIC, D3D11_BIND_INDEX_BUFFER, D3D11_CPU_ACCESS_WRITE, 0, 0};
        if (FAILED(dev->CreateBuffer(&bd, nullptr, &ib_))) { iroom_ = 0; why = "no memory for the triangles"; return false; }
    }
    D3D11_MAPPED_SUBRESOURCE ms{};
    if (FAILED(ctx->Map(ib_, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) { why = "the graphics card refused the triangles"; return false; }
    std::memcpy(ms.pData, frame.indices.data(), frame.indices.size() * 4);
    ctx->Unmap(ib_, 0);

    const float fov = 0.55f, aspect = float(width) / float(height);
    const float half = 73.0f * std::max(1.0f, 0.66f / aspect);
    const float away = half / std::tan(fov * 0.5f) * std::clamp(view.distance, 0.2f, 2.0f);
    const float zoom = std::clamp(view.distance, 0.2f, 1.0f);
    const V3 mid{0, 0, -28.0f * zoom - 2.0f * (1 - zoom)};
    const float cp = std::cos(view.pitch), sp = std::sin(view.pitch);
    const V3 out{std::sin(view.yaw) * cp, std::cos(view.yaw) * cp, sp};
    const V3 eye = mid + out * away;
    const V3 fwd = out * -1.0f;
    const V3 right = unitOr(cross(fwd, {0, 0, 1}), {1, 0, 0});
    const V3 up = cross(right, fwd);
    const float nearZ = std::max(2.0f, away - 260.0f), farZ = away + 260.0f, f = 1.0f / std::tan(fov * 0.5f);
    Constants c{};
    const V3 rows[3] = {right * (f / aspect), up * f, fwd};
    for (int r = 0; r < 2; ++r) {
        c.vp[r][0] = rows[r].x; c.vp[r][1] = rows[r].y; c.vp[r][2] = rows[r].z; c.vp[r][3] = -dot(rows[r], eye);
    }
    const float q = farZ / (farZ - nearZ);
    c.vp[2][0] = fwd.x * q; c.vp[2][1] = fwd.y * q; c.vp[2][2] = fwd.z * q; c.vp[2][3] = -dot(fwd, eye) * q - nearZ * q;
    c.vp[3][0] = fwd.x; c.vp[3][1] = fwd.y; c.vp[3][2] = fwd.z; c.vp[3][3] = -dot(fwd, eye);
    c.eye[0] = eye.x; c.eye[1] = eye.y; c.eye[2] = eye.z;
    c.look[3] = float(frame.still->verts.size() / 8);

    auto saved = std::make_unique<d3d::Saved>();
    d3d::Capture(ctx, *saved);
    ID3D11SamplerState* oldSampler = nullptr;
    ctx->PSGetSamplers(0, 1, &oldSampler);

    ID3D11ShaderResourceView* none[2]{};
    ctx->PSSetShaderResources(0, 1, none);
    ctx->OMSetRenderTargets(1, &rtv_, dsv_);
    const float clear[4] = {0.21f, 0.245f, 0.26f, 1.0f};
    ctx->ClearRenderTargetView(rtv_, clear);
    ctx->ClearDepthStencilView(dsv_, D3D11_CLEAR_DEPTH, 1.0f, 0);
    const float bf[4]{};
    ctx->OMSetBlendState(blend_, bf, 0xFFFFFFFF);
    ctx->OMSetDepthStencilState(depth_, 0);
    const D3D11_VIEWPORT vp{0, 0, float(width), float(height), 0, 1};
    ctx->RSSetViewports(1, &vp);
    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->IASetIndexBuffer(ib_, DXGI_FORMAT_R32_UINT, 0);
    ctx->VSSetShader(vs_, nullptr, 0);
    ctx->PSSetShader(ps_, nullptr, 0);
    ctx->GSSetShader(nullptr, nullptr, 0);
    ctx->HSSetShader(nullptr, nullptr, 0);
    ctx->DSSetShader(nullptr, nullptr, 0);
    ctx->VSSetShaderResources(0, 2, vsrv_);
    ctx->VSSetConstantBuffers(0, 1, &cb_);
    ctx->PSSetConstantBuffers(0, 1, &cb_);
    ctx->PSSetSamplers(0, 1, &sampler_);
    bool ok = true;
    for (const auto& b : frame.batches) {
        if (!b.count || b.look >= frame.still->looks.size()) continue;
        const auto& look = frame.still->looks[b.look];
        auto* srv = (!b.red || look.cutout) && texture ? texture(look) : nullptr;
        c.look[0] = look.cutout && srv ? 1.0f : 0.0f;
        c.look[1] = b.red ? 1.0f : 0.0f;
        c.look[2] = srv ? 1.0f : 0.0f;
        for (int k = 0; k < 3; ++k) c.tint[k] = look.tint[k];
        c.tint[3] = look.skin && srv ? 1.0f : 0.0f;
        if (FAILED(ctx->Map(cb_, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) { ok = false; why = "the graphics card refused the view"; break; }
        std::memcpy(ms.pData, &c, sizeof(c));
        ctx->Unmap(cb_, 0);
        ctx->PSSetShaderResources(0, 1, &srv);
        ctx->RSSetState(b.red ? behind_ : look.twoSided ? twoSided_ : oneSided_);
        ctx->DrawIndexed(b.count, b.first, 0);
    }
    ctx->OMSetRenderTargets(0, nullptr, nullptr);
    ctx->ResolveSubresource(flat_, 0, color_, 0, DXGI_FORMAT_R8G8B8A8_UNORM);
    ctx->VSSetShaderResources(0, 2, none);

    ctx->PSSetSamplers(0, 1, &oldSampler);
    Rel(oldSampler);
    d3d::Restore(ctx, *saved);
    return ok;
}

}
