// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "preview_sim.h"

#include <d3d11.h>
#include <d3dcompiler.h>

#include <functional>
#include <memory>
#include <string>

namespace dc::preview {
struct View {
    float yaw = 3.4906585f;
    float pitch = 0.08f;
    float distance = 1.0f;
};

class Painter {
public:
    using CompileFn = decltype(&::D3DCompile);

    using TextureFn = std::function<ID3D11ShaderResourceView*(const Look&)>;

    Painter() = default;
    Painter(const Painter&) = delete;
    Painter& operator=(const Painter&) = delete;
    ~Painter() { release(); }

    bool paint(ID3D11Device* dev, ID3D11DeviceContext* ctx, CompileFn compile, const Frame& frame, const View& view,
               const TextureFn& texture, unsigned width, unsigned height, std::string& why);
    ID3D11ShaderResourceView* picture() const { return picture_; }
    ID3D11Texture2D* target() const { return flat_; }
    void release();

private:
    bool setup(ID3D11Device* dev, CompileFn compile, std::string& why);
    bool resize(ID3D11Device* dev, unsigned width, unsigned height);
    bool fill(ID3D11Device* dev, ID3D11DeviceContext* ctx, int slot, const void* data, std::size_t floats4);

    ID3D11Device* dev_ = nullptr;
    ID3D11VertexShader* vs_ = nullptr;
    ID3D11PixelShader* ps_ = nullptr;
    ID3D11Buffer* cb_ = nullptr;
    ID3D11SamplerState* sampler_ = nullptr;
    ID3D11BlendState* blend_ = nullptr;
    ID3D11DepthStencilState* depth_ = nullptr;
    ID3D11RasterizerState *twoSided_ = nullptr, *oneSided_ = nullptr, *behind_ = nullptr;
    ID3D11Texture2D *color_ = nullptr, *flat_ = nullptr, *z_ = nullptr;
    ID3D11RenderTargetView* rtv_ = nullptr;
    ID3D11DepthStencilView* dsv_ = nullptr;
    ID3D11ShaderResourceView* picture_ = nullptr;
    ID3D11Buffer *vb_[2]{}, *ib_ = nullptr;
    ID3D11ShaderResourceView* vsrv_[2]{};
    std::size_t room_[2]{}, iroom_ = 0;
    std::shared_ptr<const Still> shown_;
    unsigned w_ = 0, h_ = 0;
};

}
