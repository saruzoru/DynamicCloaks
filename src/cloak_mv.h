// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <d3d11.h>

#include <cstdint>
#include <string>
#include <vector>

namespace dc::mv {
extern const char* const kShader;

struct CB {
    float vp[16];
    float vpCur[16];
    float vpPrev[16];
    float cam[4];
    float prm[4];
    float depth[4];

    float dbg[4];
};
static_assert(sizeof(CB) == 256);

struct Mesh {
    std::uint32_t vertexCount = 0;
    std::vector<std::uint32_t> indices;
    std::vector<std::uint32_t> boneIdx;
    std::vector<float> weights;
};

class Shape {
public:
    Shape() = default;
    Shape(const Shape&) = delete;
    Shape& operator=(const Shape&) = delete;
    ~Shape() { Release(); }
    bool Build(ID3D11Device* dev, const Mesh& m, std::string& err);
    void Release();
    bool Ready() const { return ok_; }

    bool PushVerts(ID3D11DeviceContext* ctx, const float* verts, std::size_t floats);

    bool SetBones(ID3D11Device* dev, ID3D11DeviceContext* ctx, const float* cur, const float* prev, std::uint32_t boneCount);
    int Latest() const { return latest_; }
    std::uint32_t BoneCount() const { return bones_; }
    std::uint32_t IndexCount() const { return indexCount_; }

private:
    friend class Pass;
    bool ok_ = false;
    std::uint32_t nv_ = 0, bones_ = 0, boneCap_ = 0, indexCount_ = 0;
    int latest_ = -1;
    ID3D11Buffer *bIdx_ = nullptr, *bW_ = nullptr, *bIndex_ = nullptr, *bBones_ = nullptr;
    ID3D11ShaderResourceView *sIdx_ = nullptr, *sW_ = nullptr, *sBones_ = nullptr;
    ID3D11Buffer* bVerts_[2]{};
    ID3D11ShaderResourceView* sVerts_[2]{};
};

struct Frame {
    ID3D11RenderTargetView* rtv = nullptr;
    ID3D11DepthStencilView* depthRO = nullptr;
    ID3D11ShaderResourceView* depthSRV = nullptr;
    bool reverseZ = false;
    CB cb{};
};

class Pass {
public:
    Pass() = default;
    Pass(const Pass&) = delete;
    Pass& operator=(const Pass&) = delete;
    ~Pass() { Release(); }

    using CompileFn = HRESULT(WINAPI*)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO*, ID3DInclude*, LPCSTR, LPCSTR, UINT, UINT,
                                       ID3DBlob**, ID3DBlob**);
    bool Init(ID3D11Device* dev, CompileFn compile, std::string& err);

    static bool Compile(CompileFn compile, ID3DBlob** vs, ID3DBlob** ps, std::string& err);
    bool Create(ID3D11Device* dev, ID3DBlob* vs, ID3DBlob* ps, std::string& err);
    void Release();
    bool Ready() const { return ok_; }

    int Draw(ID3D11DeviceContext* ctx, const Frame& frame, const std::vector<Shape*>& shapes);

private:
    bool ok_ = false;
    ID3D11VertexShader* vs_ = nullptr;
    ID3D11PixelShader* ps_ = nullptr;
    ID3D11Buffer* cb_ = nullptr;
    ID3D11BlendState* blend_ = nullptr;
    ID3D11DepthStencilState* dsLE_ = nullptr;
    ID3D11DepthStencilState* dsGE_ = nullptr;
    ID3D11RasterizerState* rs_ = nullptr;
};

}
