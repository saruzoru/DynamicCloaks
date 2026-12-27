// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <d3d11.h>

#include <algorithm>
#include <iterator>

namespace dc::d3d {
template <class T> void Rel(T*& p) {
    if (p) { p->Release(); p = nullptr; }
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

inline void Capture(ID3D11DeviceContext* c, Saved& s) {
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

inline void Restore(ID3D11DeviceContext* c, Saved& s) {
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
