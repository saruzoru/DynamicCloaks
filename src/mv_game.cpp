// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "mv_game.h"

#include "cloak_mv.h"
#include "cloak_layers.h"
#include "render_hook.h"

#include <d3d11.h>
#include <d3dcompiler.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace dcp::mvg {
namespace {
constexpr std::size_t kNormalBudget = 24;
constexpr std::size_t kMaxShapes = dc::layers::kMaxShapes;
constexpr float kJump = 256.0f;
constexpr float kPull = 0.05f;
constexpr float kTolerance = 0.15f;
constexpr float kDebugVec = 0.03f;

template <class T> void SafeRelease(T*& p) {
    if (p) {
        p->Release();
        p = nullptr;
    }
}

float Half(std::uint16_t h) {
    const std::uint32_t sign = std::uint32_t(h & 0x8000u) << 16, exp = (h >> 10) & 0x1Fu, mant = h & 0x3FFu;
    std::uint32_t bits;
    if (exp == 0) {
        if (mant == 0) {
            bits = sign;
        } else {
            std::uint32_t m = mant, e = 113;
            while (!(m & 0x400u)) {
                m <<= 1;
                --e;
            }
            bits = sign | (e << 23) | ((m & 0x3FFu) << 13);
        }
    } else if (exp == 31) {
        bits = sign | 0x7F800000u | (mant << 13);
    } else {
        bits = sign | ((exp + 112u) << 23) | (mant << 13);
    }
    float f;
    std::memcpy(&f, &bits, 4);
    return f;
}

struct Entry {
    void* vb = nullptr;
    std::string label;
    bool player = false;
    std::uint32_t nv = 0, stride = 0;
    bool posFloat = true;
    dc::mv::Mesh mesh;
    std::vector<RE::NiPointer<RE::NiAVObject>> bones;
    std::vector<RE::NiTransform> s2b;
    std::vector<float> gpuPos;
    bool gpuValid = true;
    std::uint64_t gpuSerial = 1;
    std::vector<float> frameVerts;
    std::uint64_t frameSerial = 0;
    bool frameTaken = false;
    std::vector<float> lastPushed, prevPushed;
    std::uint64_t pushedSerial = 0;
    std::vector<float> curBones, prevBones;
    std::vector<float> relCur, relPrev;
    std::uint64_t lastPass = 0;
    std::uint32_t lastCounter = 0;
    dc::mv::Shape gpu;
    bool built = false;
};

struct State {
    std::mutex m;
    std::atomic<bool> on{true};
    std::atomic<bool> debug{false};
    std::atomic<unsigned long> gameTid{0};

    std::atomic<int> compileState{0};
    ID3DBlob* vsBlob = nullptr;
    ID3DBlob* psBlob = nullptr;
    std::string compileErr;
    std::unordered_map<void*, std::unique_ptr<Entry>> shapes;

    ID3D11DepthStencilView* entryRO = nullptr;
    ID3D11Resource* entryDepthTex = nullptr;
    bool entryValid = false;
    bool entryLogged = false;

    bool candidate = false;

    std::uint64_t passNo = 0;
    std::uint32_t lastCounter = 0, curCounter = 0;
    int counterSame = 0;
    bool counterBad = false, counterOk = false;
    bool firstPerson = false;
    std::chrono::steady_clock::time_point lastPassAt{};
    bool gap = false;

    int convention = -1;
    float camErr = -1;
    std::uint64_t camChecks = 0;

    ID3D11ShaderResourceView* depthSRV = nullptr;
    ID3D11Resource* depthTex = nullptr;
    DXGI_FORMAT depthFmt = DXGI_FORMAT_UNKNOWN;
    dc::mv::Pass pass;
    bool passTried = false;
    std::vector<std::string> offLogged;
    std::string lastNote;

    std::uint64_t passes = 0, shapeDraws = 0, totalDraws = 0, skipNoPrev = 0, skipUnchanged = 0, skipJump = 0, skipFirst = 0,
                  skipOther = 0, skipSameFrame = 0, notMain = 0, otherThread = 0, earlyUploads = 0;
    double ms = 0;

    std::uint64_t uploadSerial = 0;
    std::uint32_t diagFrame = 0;
    bool diagFrameSet = false;
    std::uint64_t serialAtFrameStart = 0, serialAtEntry = 0;
};

State& S() {
    static State* s = new State();
    return *s;
}

void Off(State& s, const std::string& why) {
    s.lastNote = why;
    if (std::find(s.offLogged.begin(), s.offLogged.end(), why) != s.offLogged.end()) return;
    if (s.offLogged.size() < 32) s.offLogged.push_back(why);
    spdlog::warn("motion vectors: not drawn: {}", why);
}

void Decode(const Entry& e, const std::uint8_t* bytes, std::vector<float>& out) {
    out.resize(std::size_t(e.nv) * 4);
    for (std::uint32_t v = 0; v < e.nv; ++v) {
        const std::uint8_t* p = bytes + std::size_t(v) * e.stride;
        float* o = out.data() + std::size_t(v) * 4;
        if (e.posFloat) {
            std::memcpy(o, p, 12);
        } else {
            std::uint16_t h[3];
            std::memcpy(h, p, 6);
            o[0] = Half(h[0]);
            o[1] = Half(h[1]);
            o[2] = Half(h[2]);
        }
        o[3] = 1.0f;
    }
}

bool ReadBones(const Entry& e, std::vector<float>& out) {
    out.resize(e.bones.size() * 12);
    for (std::size_t b = 0; b < e.bones.size(); ++b) {
        const RE::NiAVObject* node = e.bones[b].get();
        if (!node) return false;
        const RE::NiTransform t = node->world * e.s2b[b];
        const float sc = std::isfinite(t.scale) ? t.scale : 1.0f;
        float* o = out.data() + b * 12;
        for (int r = 0; r < 3; ++r) {
            o[r * 4 + 0] = t.rotate.entry[r][0] * sc;
            o[r * 4 + 1] = t.rotate.entry[r][1] * sc;
            o[r * 4 + 2] = t.rotate.entry[r][2] * sc;
        }
        o[3] = t.translate.x;
        o[7] = t.translate.y;
        o[11] = t.translate.z;
    }
    for (float f : out)
        if (!std::isfinite(f)) return false;
    return true;
}

bool SkinProbe(const Entry& e, const std::vector<float>& verts, const std::vector<float>& bones, RE::NiPoint3& out) {
    if (e.mesh.indices.empty()) return false;
    const std::uint32_t v = e.mesh.indices[0];
    if (verts.size() < std::size_t(v + 1) * 4) return false;
    const double px = verts[v * 4], py = verts[v * 4 + 1], pz = verts[v * 4 + 2];
    const std::size_t nb = bones.size() / 12;
    double w[3] = {0, 0, 0};
    for (int q = 0; q < 4; ++q) {
        const std::uint32_t b = e.mesh.boneIdx[v * 4 + q];
        const float wt = e.mesh.weights[v * 4 + q];
        if (!(wt > 0)) continue;
        if (b >= nb) return false;
        for (int r = 0; r < 3; ++r) {
            const float* row = &bones[std::size_t(b) * 12 + r * 4];
            w[r] += wt * (row[0] * px + row[1] * py + row[2] * pz + row[3]);
        }
    }
    out = {float(w[0]), float(w[1]), float(w[2])};
    return std::isfinite(out.x) && std::isfinite(out.y) && std::isfinite(out.z);
}

float BoneJump(const Entry& e) {
    float mx = 0;
    const std::size_t nb = std::min(e.curBones.size(), e.prevBones.size()) / 12;
    for (std::size_t b = 0; b < nb; ++b) {
        const float dx = e.curBones[b * 12 + 3] - e.prevBones[b * 12 + 3], dy = e.curBones[b * 12 + 7] - e.prevBones[b * 12 + 7],
                    dz = e.curBones[b * 12 + 11] - e.prevBones[b * 12 + 11];
        mx = std::max(mx, std::sqrt(dx * dx + dy * dy + dz * dz));
    }
    return mx;
}

std::string TexDesc(ID3D11Resource* r) {
    if (!r) return "none";
    ID3D11Texture2D* t = nullptr;
    if (FAILED(r->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t))) || !t) return "not a 2D texture";
    D3D11_TEXTURE2D_DESC d{};
    t->GetDesc(&d);
    t->Release();
    return std::format("{}x{} format {} samples {}", d.Width, d.Height, int(d.Format), d.SampleDesc.Count);
}

int FindTarget(RE::BSGraphics::RendererData& rd, ID3D11Resource* res) {
    if (!res) return -1;
    for (int i = 0; i < int(RE::RENDER_TARGETS::kTOTAL); ++i)
        if (reinterpret_cast<ID3D11Resource*>(rd.renderTargets[i].texture) == res) return i;
    return -1;
}

void CaptureEntryDepth(State& s, RE::BSGraphics::Renderer* renderer, ID3D11Device* dev, ID3D11DeviceContext* ctx) {
    s.entryValid = false;
    ID3D11DepthStencilView* dsv = nullptr;
    ID3D11RenderTargetView* rtv = nullptr;
    ctx->OMGetRenderTargets(1, &rtv, &dsv);
    SafeRelease(rtv);
    if (!dsv) return;
    ID3D11Resource* tex = nullptr;
    dsv->GetResource(&tex);

    auto* mainDepth =
        reinterpret_cast<ID3D11Resource*>(renderer->GetDepthStencilData().depthStencils[RE::RENDER_TARGETS_DEPTHSTENCIL::kMAIN].texture);
    if (!tex || tex != mainDepth) {
        SafeRelease(tex);
        SafeRelease(dsv);
        return;
    }
    if (tex == s.entryDepthTex && s.entryRO) s.entryValid = true;
    if (tex != s.entryDepthTex) {
        D3D11_DEPTH_STENCIL_VIEW_DESC dd{};
        dsv->GetDesc(&dd);
        dd.Flags = D3D11_DSV_READ_ONLY_DEPTH;
        if (dd.Format == DXGI_FORMAT_D24_UNORM_S8_UINT || dd.Format == DXGI_FORMAT_D32_FLOAT_S8X24_UINT) dd.Flags |= D3D11_DSV_READ_ONLY_STENCIL;
        ID3D11DepthStencilView* ro = nullptr;
        if (SUCCEEDED(dev->CreateDepthStencilView(tex, &dd, &ro)) && ro) {
            SafeRelease(s.entryRO);
            s.entryRO = ro;
            s.entryDepthTex = tex;
            s.entryValid = true;
            if (!s.entryLogged) {
                s.entryLogged = true;
                int idx = -1;
                const auto& dsd = renderer->GetDepthStencilData();
                for (int i = 0; i < int(RE::RENDER_TARGETS_DEPTHSTENCIL::kTOTAL); ++i)
                    if (reinterpret_cast<ID3D11Resource*>(dsd.depthStencils[i].texture) == tex) idx = i;
                spdlog::info("motion vectors: scene depth on entry: depth target {} ({}), format {}", idx, TexDesc(tex), int(dd.Format));
            }
        }
    }
    SafeRelease(tex);
    SafeRelease(dsv);
}

bool BeginPass(State& s, RE::BSGraphics::Renderer* renderer, ID3D11DeviceContext* ctx) {
    auto& rd = renderer->GetRuntimeData();
    auto* mainDepth =
        reinterpret_cast<ID3D11Resource*>(renderer->GetDepthStencilData().depthStencils[RE::RENDER_TARGETS_DEPTHSTENCIL::kMAIN].texture);
    auto* mvTex = reinterpret_cast<ID3D11Resource*>(rd.renderTargets[RE::RENDER_TARGETS::kMOTION_VECTOR].texture);
    if (!s.entryValid || !s.entryRO || !mainDepth || s.entryDepthTex != mainDepth || !mvTex) return false;
    D3D11_TEXTURE2D_DESC md{};
    {
        ID3D11Texture2D* t = nullptr;
        if (FAILED(mvTex->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t))) || !t) return false;
        t->GetDesc(&md);
        t->Release();
    }
    D3D11_VIEWPORT vp{};
    UINT nvp = 1;
    ctx->RSGetViewports(&nvp, &vp);
    if (!nvp || vp.Width < 0.3f * float(md.Width) || vp.Height < 0.3f * float(md.Height)) return false;
    {
        ID3D11RenderTargetView* rtv = nullptr;
        ctx->OMGetRenderTargets(1, &rtv, nullptr);
        int idx = -2;
        if (rtv) {
            ID3D11Resource* r = nullptr;
            rtv->GetResource(&r);
            idx = FindTarget(rd, r);
            SafeRelease(r);
            SafeRelease(rtv);
        }
        if (idx != -2 && idx != int(RE::RENDER_TARGETS::kMAIN)) return false;
    }
    std::uint32_t counter = 0;
    bool haveCounter = false;
    if (!s.counterBad) {
        if (auto* st = RE::BSGraphics::State::GetSingleton()) {
            counter = st->GetFrameCount();
            haveCounter = true;
        }
    }
    if (haveCounter && s.passNo && counter == s.lastCounter) {
        if (++s.counterSame <= 120) {
            ++s.skipSameFrame;
            return false;
        }
        s.counterBad = true;
        spdlog::warn("motion vectors: the renderer's frame counter stays at {}: main passes are counted instead", counter);
    } else {
        s.counterSame = 0;
    }
    s.lastCounter = counter;
    s.curCounter = counter;
    s.counterOk = haveCounter && !s.counterBad;
    const auto now = std::chrono::steady_clock::now();
    s.gap = s.lastPassAt.time_since_epoch().count() == 0 || now - s.lastPassAt > std::chrono::milliseconds(250);
    s.lastPassAt = now;
    ++s.passNo;
    auto* pc = RE::PlayerCamera::GetSingleton();
    s.firstPerson = pc && pc->IsInFirstPerson();
    return true;
}

struct ClipD {
    double x, y, z, w;
};
ClipD ProjectD(const DirectX::SimpleMath::Matrix& M, int conv, double x, double y, double z) {
    const double v[4] = {x, y, z, 1.0};
    double o[4];
    for (int k = 0; k < 4; ++k) {
        o[k] = 0;
        for (int i = 0; i < 4; ++i) o[k] += conv == 0 ? v[i] * double(M.m[i][k]) : double(M.m[k][i]) * v[i];
    }
    return {o[0], o[1], o[2], o[3]};
}

void RowVec(const DirectX::SimpleMath::Matrix& M, int conv, float out[16]) {
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) out[r * 4 + k] = conv == 0 ? M.m[r][k] : M.m[k][r];
}

bool CheckCamera(State& s, const DirectX::SimpleMath::Matrix& M, const RE::NiPoint3& pa, const RE::NiPoint3& p) {
    auto* cam = RE::Main::WorldRootCamera();
    if (!cam) return false;
    float sx = 0, sy = 0, sz = 0;
    if (!cam->WorldPtToScreenPt3(p, sx, sy, sz, 1e-5f)) return false;
    double best = 1e9;
    int bestConv = -1;
    for (int conv = 0; conv < 2; ++conv) {
        const ClipD c = ProjectD(M, conv, p.x - pa.x, p.y - pa.y, p.z - pa.z);
        if (!(c.w > 1e-3)) continue;
        const double u = 0.5 + 0.5 * c.x / c.w, v = 0.5 - 0.5 * c.y / c.w;
        const double e = std::max(std::fabs(u - sx), std::min(std::fabs(v - (1.0 - sy)), std::fabs(v - sy)));
        if (e < best) {
            best = e;
            bestConv = conv;
        }
    }
    ++s.camChecks;
    s.camErr = float(best);
    if (bestConv < 0 || best > 0.03) {
        if (s.camChecks <= 5 || s.camChecks % 600 == 0)
            spdlog::warn("motion vectors: camera check failed (best screen error {:.4f}, NiCamera {:.3f},{:.3f}); not drawing", best, sx, sy);
        s.lastNote = "camera check failed";
        return false;
    }
    if (s.convention != bestConv)
        spdlog::info("motion vectors: camera check ok: matrix applied as {}, screen error {:.4f}",
                     bestConv == 0 ? "row vector (v*M)" : "column vector (M*v)", best);
    s.convention = bestConv;
    return true;
}

bool EnsureDepthSRV(State& s, ID3D11Device* dev, ID3D11Resource* tex) {
    if (s.depthSRV && s.depthTex == tex) return true;
    SafeRelease(s.depthSRV);
    s.depthTex = tex;
    ID3D11Texture2D* t = nullptr;
    if (!tex || FAILED(tex->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t))) || !t) {
        Off(s, "the scene depth is not a 2D texture");
        return false;
    }
    D3D11_TEXTURE2D_DESC d{};
    t->GetDesc(&d);
    t->Release();
    DXGI_FORMAT f = DXGI_FORMAT_UNKNOWN;
    switch (d.Format) {
    case DXGI_FORMAT_R24G8_TYPELESS: f = DXGI_FORMAT_R24_UNORM_X8_TYPELESS; break;
    case DXGI_FORMAT_R32_TYPELESS: f = DXGI_FORMAT_R32_FLOAT; break;
    case DXGI_FORMAT_R32G8X24_TYPELESS: f = DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS; break;
    case DXGI_FORMAT_R16_TYPELESS: f = DXGI_FORMAT_R16_UNORM; break;
    default: break;
    }
    if (f == DXGI_FORMAT_UNKNOWN || !(d.BindFlags & D3D11_BIND_SHADER_RESOURCE) || d.SampleDesc.Count != 1 || d.ArraySize != 1) {
        Off(s, std::format("the scene depth is not readable (format {}, bind flags {:X}, samples {})", int(d.Format), d.BindFlags,
                           d.SampleDesc.Count));
        return false;
    }
    D3D11_SHADER_RESOURCE_VIEW_DESC vd{};
    vd.Format = f;
    vd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    vd.Texture2D.MostDetailedMip = 0;
    vd.Texture2D.MipLevels = 1;
    if (FAILED(dev->CreateShaderResourceView(tex, &vd, &s.depthSRV)) || !s.depthSRV) {
        s.depthSRV = nullptr;
        Off(s, "could not create a view of the scene depth");
        return false;
    }
    s.depthFmt = d.Format;
    return true;
}

void ReleaseBlobs(State& s) {
    SafeRelease(s.vsBlob);
    SafeRelease(s.psBlob);
}

bool EnsurePass(State& s, ID3D11Device* dev) {
    if (s.passTried) return s.pass.Ready();
    const int st = s.compileState.load(std::memory_order_acquire);
    if (st == 0) {
        Prepare();
        return false;
    }
    if (st == 1) {
        s.lastNote = "shaders still compiling";
        return false;
    }
    s.passTried = true;
    std::string err;
    if (st == 3) {
        Off(s, "the shaders did not compile: " + s.compileErr);
        ReleaseBlobs(s);
        return false;
    }
    const bool ok = s.pass.Create(dev, s.vsBlob, s.psBlob, err);
    ReleaseBlobs(s);
    if (!ok) {
        Off(s, "pass could not be created: " + err);
        return false;
    }
    spdlog::info("motion vectors: pass ready");
    return true;
}

bool EnsureGpu(State& s, Entry& e, ID3D11Device* dev) {
    if (!e.built) {
        e.built = true;
        std::string err;
        if (!e.gpu.Build(dev, e.mesh, err)) Off(s, std::format("'{}': {}", e.label, err));
    }
    return e.gpu.Ready();
}

void RunPass(State& s, RE::BSGraphics::Renderer* renderer, ID3D11Device* dev, ID3D11DeviceContext* ctx) {
    ++s.passes;
    auto* rss = RE::BSGraphics::RendererShadowState::GetSingleton();
    if (!rss) return;
    auto& rd = renderer->GetRuntimeData();
    auto& sd = rss->GetRuntimeData();
    const RE::NiPoint3 pa = sd.posAdjust.getEye(0), ppa = sd.previousPosAdjust.getEye(0);
    const float camMove = (pa - ppa).Length();

    std::vector<Entry*> draw;
    for (auto& [key, ep] : s.shapes) {
        Entry& e = *ep;
        if (!e.frameTaken) continue;
        e.frameTaken = false;
        if (e.player && s.firstPerson) {
            ++s.skipFirst;
            e.lastPass = 0;
            continue;
        }
        if (!ReadBones(e, e.curBones)) {
            ++s.skipOther;
            e.lastPass = 0;
            continue;
        }

        const bool seqOk = s.counterOk ? e.lastCounter + 1u == s.curCounter : e.lastPass + 1 == s.passNo;
        const bool prevOk = e.lastPass != 0 && seqOk && !s.gap && e.prevBones.size() == e.curBones.size();
        e.lastPass = s.passNo;
        e.lastCounter = s.curCounter;
        const bool changed = e.frameSerial != e.pushedSerial;
        bool ok = EnsureGpu(s, e, dev);
        if (!ok) ++s.skipOther;
        if (ok && changed) {
            if (e.gpu.PushVerts(ctx, e.frameVerts.data(), e.frameVerts.size())) {
                std::swap(e.prevPushed, e.lastPushed);
                e.lastPushed = e.frameVerts;
                e.pushedSerial = e.frameSerial;
            } else {
                ++s.skipOther;
                e.lastPass = 0;
                ok = false;
            }
        }
        if (!ok) {
        } else if (!prevOk) {
            ++s.skipNoPrev;
            ok = false;
        } else if (!changed) {
            ++s.skipUnchanged;
            ok = false;
        } else if (camMove > kJump || BoneJump(e) > kJump) {
            ++s.skipJump;
            ok = false;
        }
        if (ok) {
            e.relCur = e.curBones;
            e.relPrev = e.prevBones;
            for (std::size_t b = 0; b < e.relCur.size() / 12; ++b) {
                e.relCur[b * 12 + 3] -= pa.x;
                e.relCur[b * 12 + 7] -= pa.y;
                e.relCur[b * 12 + 11] -= pa.z;
                e.relPrev[b * 12 + 3] -= ppa.x;
                e.relPrev[b * 12 + 7] -= ppa.y;
                e.relPrev[b * 12 + 11] -= ppa.z;
            }
            draw.push_back(&e);
        }
        e.prevBones = e.curBones;
    }
    if (draw.empty()) return;

    auto& mvRT = rd.renderTargets[RE::RENDER_TARGETS::kMOTION_VECTOR];
    auto* mvRTV = reinterpret_cast<ID3D11RenderTargetView*>(mvRT.RTV);
    D3D11_TEXTURE2D_DESC md{};
    if (auto* mvTex = reinterpret_cast<ID3D11Texture2D*>(mvRT.texture)) mvTex->GetDesc(&md);
    if (!mvRTV || md.Format != DXGI_FORMAT_R16G16_FLOAT) {
        Off(s, std::format("the motion-vector target is {} (format {}), expected R16G16_FLOAT", mvRTV ? "there" : "missing", int(md.Format)));
        ++s.skipOther;
        return;
    }
    if (!s.entryRO || !EnsureDepthSRV(s, dev, s.entryDepthTex) || !EnsurePass(s, dev)) {
        ++s.skipOther;
        return;
    }

    const auto view = sd.cameraData.getEye(0);
    RE::NiPoint3 probe{}, probePrev{};
    Entry* pe = nullptr;
    for (auto* e : draw) {
        RE::NiPoint3 p{};
        if (!SkinProbe(*e, e->lastPushed, e->curBones, p)) continue;
        if (s.convention >= 0 && !(ProjectD(view.viewProjMat, s.convention, p.x - pa.x, p.y - pa.y, p.z - pa.z).w > 1e-3)) continue;
        probe = p;
        pe = e;
        break;
    }
    if (!pe) {
        ++s.skipOther;
        return;
    }
    if (s.convention < 0 || s.passes % 600 == 1) {
        if (!CheckCamera(s, view.viewProjMat, pa, probe)) {
            ++s.skipOther;
            return;
        }
    }
    const int conv = s.convention;
    RE::NiPoint3 cam = pa;
    if (auto* c = RE::Main::WorldRootCamera()) cam = c->world.translate;
    const ClipD c1 = ProjectD(view.viewProjMat, conv, probe.x - pa.x, probe.y - pa.y, probe.z - pa.z);
    const ClipD c2 = ProjectD(view.viewProjMat, conv, cam.x + (probe.x - cam.x) * 4.0 - pa.x, cam.y + (probe.y - cam.y) * 4.0 - pa.y,
                              cam.z + (probe.z - cam.z) * 4.0 - pa.z);
    if (!(c1.w > 1e-3) || !(c2.w > c1.w + 1e-3)) {
        ++s.skipOther;
        return;
    }
    const double A = (c1.z - c2.z) / (c1.w - c2.w), B = c1.z - A * c1.w;
    if (!std::isfinite(A) || !std::isfinite(B) || std::fabs(B) < 1e-6) {
        Off(s, std::format("projection depth fit failed (A {}, B {})", A, B));
        ++s.skipOther;
        return;
    }
    const bool reverseZ = B > 0;
    {
        const ClipD u = ProjectD(view.viewProjMatrixUnjittered, conv, probe.x - pa.x, probe.y - pa.y, probe.z - pa.z);
        if (!(u.w > 1e-3) || std::fabs(u.x / u.w - c1.x / c1.w) > 0.02 || std::fabs(u.y / u.w - c1.y / c1.w) > 0.02) {
            Off(s, std::format("the unjittered view-projection does not match the jittered one (ndc {:.3f},{:.3f} vs {:.3f},{:.3f})",
                               u.x / u.w, u.y / u.w, c1.x / c1.w, c1.y / c1.w));
            ++s.skipOther;
            return;
        }

        if (SkinProbe(*pe, pe->prevPushed, pe->relPrev, probePrev)) {
            const ClipD p = ProjectD(view.previousViewProjMatrixUnjittered, conv, probePrev.x, probePrev.y, probePrev.z);
            if (!(p.w > 1e-3)) {
                ++s.skipOther;
                Off(s, "no previous-frame view-projection");
                return;
            }
            if (std::fabs(p.x / p.w - u.x / u.w) > 1.0 || std::fabs(p.y / p.w - u.y / u.w) > 1.0) {
                ++s.skipJump;
                return;
            }
        }
    }
    D3D11_VIEWPORT vp{};
    UINT nvp = 1;
    ctx->RSGetViewports(&nvp, &vp);
    const double lsb = s.depthFmt == DXGI_FORMAT_R16_TYPELESS ? 1.0 / 65535.0 : 1.0 / 16777215.0;

    dc::mv::Frame fr;
    fr.rtv = mvRTV;
    fr.depthRO = s.entryRO;
    fr.depthSRV = s.depthSRV;
    fr.reverseZ = reverseZ;
    RowVec(view.viewProjMat, conv, fr.cb.vp);
    RowVec(view.viewProjMatrixUnjittered, conv, fr.cb.vpCur);
    RowVec(view.previousViewProjMatrixUnjittered, conv, fr.cb.vpPrev);
    fr.cb.cam[0] = cam.x - pa.x;
    fr.cb.cam[1] = cam.y - pa.y;
    fr.cb.cam[2] = cam.z - pa.z;
    fr.cb.prm[2] = kPull;
    fr.cb.prm[3] = kTolerance;
    fr.cb.depth[0] = float(A);
    fr.cb.depth[1] = float(B);
    fr.cb.depth[2] = float(4.0 * lsb / std::fabs(B));
    const bool dbg = s.debug.load(std::memory_order_relaxed);
    fr.cb.depth[3] = dbg ? 1.0f : 0.0f;
    fr.cb.dbg[0] = kDebugVec;
    fr.cb.dbg[1] = kDebugVec;

    std::vector<dc::mv::Shape*> items;
    for (auto* e : draw) {
        const std::uint32_t nb = std::uint32_t(e->relCur.size() / 12);
        if (!e->gpu.SetBones(dev, ctx, e->relCur.data(), e->relPrev.data(), nb)) {
            ++s.skipOther;
            continue;
        }
        items.push_back(&e->gpu);
    }
    const int drawn = s.pass.Draw(ctx, fr, items);
    s.shapeDraws += std::uint64_t(drawn);
    if (drawn > 0) s.lastNote.clear();
    if (drawn > 0 && s.totalDraws == 0)
        spdlog::info("motion vectors: first draw ({} shape(s){}) into the {}x{} motion-vector target, viewport {:.0f}x{:.0f}, "
                     "depth format {} ({}), NDC depth = {:.6f} + {:.4f} / w",
                     drawn, dbg ? ", DEBUG constant vector" : "", md.Width, md.Height, vp.Width, vp.Height, int(s.depthFmt),
                     reverseZ ? "reverse Z" : "normal Z", A, B);
    s.totalDraws += std::uint64_t(drawn);
}

}

void Apply(const Settings& c) {
    State& s = S();
    s.on.store(c.on, std::memory_order_relaxed);
    s.debug.store(c.debug, std::memory_order_relaxed);
}

void Prepare() {
    if (REL::Module::IsVR()) return;
    State& s = S();
    int expected = 0;
    if (!s.compileState.compare_exchange_strong(expected, 1)) return;
    std::thread([] {
        State& st = S();
        HMODULE lib = ::LoadLibraryW(L"d3dcompiler_47.dll");
        auto compile = lib ? reinterpret_cast<dc::mv::Pass::CompileFn>(::GetProcAddress(lib, "D3DCompile")) : nullptr;
        ID3DBlob *vs = nullptr, *ps = nullptr;
        std::string err;
        const bool ok = dc::mv::Pass::Compile(compile, &vs, &ps, err);
        st.vsBlob = vs;
        st.psBlob = ps;
        st.compileErr = ok ? std::string() : (lib ? err : std::string("d3dcompiler_47.dll not found"));
        st.compileState.store(ok ? 2 : 3, std::memory_order_release);
    }).detach();
}

void NoteGameThread() {
    S().gameTid.store(::GetCurrentThreadId(), std::memory_order_relaxed);
}

RegResult Register(ShapeDesc&& d) {
    if (REL::Module::IsVR() || !dcp::render::CallSiteHooked()) return RegResult::kNever;
    const std::uint32_t posBytes = d.posFloat ? 12u : 6u;
    if (!d.vb || !d.vertexCount || d.stride < posBytes || !d.bytes || d.indices.empty() || d.indices.size() % 3 ||
        d.boneIdx.size() != std::size_t(d.vertexCount) * 4 || d.weights.size() != d.boneIdx.size() || d.bones.empty() ||
        d.bones.size() != d.skinToBone.size()) {
        spdlog::info("motion vectors: '{}' not registered (incomplete data)", d.label);
        return RegResult::kNever;
    }
    for (std::uint32_t b : d.boneIdx)
        if (b >= d.bones.size()) {
            spdlog::info("motion vectors: '{}' not registered (bone index {} of {})", d.label, b, d.bones.size());
            return RegResult::kNever;
        }
    for (std::uint32_t i : d.indices)
        if (i >= d.vertexCount) {
            spdlog::info("motion vectors: '{}' not registered (index {} of {} vertices)", d.label, i, d.vertexCount);
            return RegResult::kNever;
        }
    State& s = S();

    if (!d.player) {
        std::lock_guard lk(s.m);
        if (s.shapes.size() >= kNormalBudget && !s.shapes.contains(d.vb)) return RegResult::kFull;
    }
    auto e = std::make_unique<Entry>();
    e->vb = d.vb;
    e->label = std::move(d.label);
    e->player = d.player;
    e->nv = d.vertexCount;
    e->stride = d.stride;
    e->posFloat = d.posFloat;
    e->mesh.vertexCount = d.vertexCount;
    e->mesh.indices = std::move(d.indices);
    e->mesh.boneIdx = std::move(d.boneIdx);
    e->mesh.weights = std::move(d.weights);
    e->bones = std::move(d.bones);
    e->s2b = std::move(d.skinToBone);
    Decode(*e, d.bytes, e->gpuPos);
    std::unique_ptr<Entry> evicted;
    std::lock_guard lk(s.m);
    const auto limit = e->player ? kMaxShapes : kNormalBudget;
    if (s.shapes.size() >= limit && !s.shapes.count(e->vb)) {
        if (!e->player) {
            if (s.lastNote.empty()) s.lastNote = std::format("more than {} cloak shapes", limit);
            return RegResult::kFull;
        }
        for (auto it = s.shapes.begin(); it != s.shapes.end(); ++it) {
            if (!it->second->player) {
                evicted = std::move(it->second);
                s.shapes.erase(it);
                break;
            }
        }
        if (!evicted) return RegResult::kFull;
    }
    s.shapes[e->vb] = std::move(e);
    return RegResult::kOk;
}

void Unregister(void* vb) {
    if (!vb) return;
    std::unique_ptr<Entry> gone;
    {
        State& s = S();
        std::lock_guard lk(s.m);
        auto it = s.shapes.find(vb);
        if (it == s.shapes.end()) return;
        gone = std::move(it->second);
        s.shapes.erase(it);
    }

}

bool Registered(void* vb) {
    State& s = S();
    std::lock_guard lk(s.m);
    return vb && s.shapes.count(vb) != 0;
}

void NoteUpload(void* vb, const std::uint8_t* bytes, std::uint32_t size) {
    if (!vb || !bytes) return;
    State& s = S();
    std::lock_guard lk(s.m);
    if (s.shapes.empty()) return;
    auto it = s.shapes.find(vb);
    if (it == s.shapes.end()) return;
    Entry& e = *it->second;
    if (!s.on.load(std::memory_order_relaxed)) {
        e.gpuValid = false;
        return;
    }
    if (std::size_t(size) < std::size_t(e.nv) * e.stride) {
        e.gpuValid = false;
        return;
    }
    thread_local std::vector<float> tmp;
    Decode(e, bytes, tmp);
    if (!e.gpuValid || tmp != e.gpuPos) {
        e.gpuPos.swap(tmp);
        ++e.gpuSerial;
        ++s.uploadSerial;
    }
    e.gpuValid = true;
}

void HookEntry() {
    if (REL::Module::IsVR()) return;
    State& s = S();
    std::lock_guard lk(s.m);
    s.candidate = false;
    if (!s.on.load(std::memory_order_relaxed) || s.shapes.empty()) return;
    const unsigned long game = s.gameTid.load(std::memory_order_relaxed);
    if (game == 0 || ::GetCurrentThreadId() != game) {
        ++s.otherThread;
        return;
    }
    auto* renderer = RE::BSGraphics::Renderer::GetSingleton();
    if (!renderer) return;
    auto& rd = renderer->GetRuntimeData();
    auto* dev = reinterpret_cast<ID3D11Device*>(rd.forwarder);
    auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(rd.context);
    if (!dev || !ctx) return;
    if (auto* st = RE::BSGraphics::State::GetSingleton()) {
        const std::uint32_t fc = st->GetFrameCount();
        if (!s.diagFrameSet || fc != s.diagFrame) {
            s.diagFrameSet = true;
            s.diagFrame = fc;
            s.serialAtFrameStart = s.uploadSerial;
        }
    }
    CaptureEntryDepth(s, renderer, dev, ctx);
    if (!s.entryValid) return;
    s.candidate = true;
    s.serialAtEntry = s.uploadSerial;
    for (auto& [key, e] : s.shapes) {
        e->frameTaken = e->gpuValid;
        if (!e->gpuValid) continue;
        e->frameVerts = e->gpuPos;
        e->frameSerial = e->gpuSerial;
    }
}

void HookExit() {
    State& s = S();
    std::lock_guard lk(s.m);
    if (!s.candidate) return;
    s.candidate = false;
    auto* renderer = RE::BSGraphics::Renderer::GetSingleton();
    if (!renderer) return;
    auto& rd = renderer->GetRuntimeData();
    auto* dev = reinterpret_cast<ID3D11Device*>(rd.forwarder);
    auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(rd.context);
    if (!dev || !ctx) return;
    if (!BeginPass(s, renderer, ctx)) {
        ++s.notMain;
        for (auto& [key, e] : s.shapes) e->frameTaken = false;
        return;
    }
    if (s.serialAtEntry != s.serialAtFrameStart) ++s.earlyUploads;
    const auto t0 = std::chrono::steady_clock::now();
    RunPass(s, renderer, dev, ctx);
    s.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

std::string Summary() {
    State& s = S();
    std::lock_guard lk(s.m);
    if (!s.on.load(std::memory_order_relaxed)) return {};
    if (s.shapes.empty() && s.passes == 0) return {};
    std::string out = std::format(
        "motion vectors: {} cloak shape(s), {} drawn over {} main passes ({:.3f} ms/pass) | not drawn: unchanged {}, first frame {}, "
        "jumps {}, first person {}, other {} | other calls with the main depth {}, calls on another thread {}, passes after an "
        "upload at an earlier call of the frame {}",
        s.shapes.size(), s.shapeDraws, s.passes, s.passes ? s.ms / double(s.passes) : 0.0, s.skipUnchanged, s.skipNoPrev, s.skipJump,
        s.skipFirst, s.skipOther, s.notMain, s.otherThread, s.earlyUploads);
    if (s.passes == 0 && s.notMain > 0) out += " (no main scene pass found)";
    if (!s.lastNote.empty()) out += " (" + s.lastNote + ")";
    s.passes = s.shapeDraws = s.skipNoPrev = s.skipUnchanged = s.skipJump = s.skipFirst = s.skipOther = s.skipSameFrame = 0;
    s.notMain = s.otherThread = s.earlyUploads = 0;
    s.ms = 0;
    return out;
}

std::string StatusText() {
    State& s = S();
    std::lock_guard lk(s.m);
    if (REL::Module::IsVR()) return "not available in VR";
    if (!dcp::render::CallSiteHooked()) return "not available (no world render hook)";
    if (!s.on.load(std::memory_order_relaxed)) return "off";
    if (s.totalDraws == 0) return s.lastNote.empty() ? "on, nothing drawn yet" : "on, not drawn: " + s.lastNote;
    return s.lastNote.empty() ? std::format("on, {} cloak shape(s)", s.shapes.size()) : "on, last frame not drawn: " + s.lastNote;
}

}
