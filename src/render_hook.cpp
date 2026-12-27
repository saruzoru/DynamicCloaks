// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "render_hook.h"
#include "mv_game.h"
#include "vb_handoff.h"

#include <d3d11.h>

namespace dcp::render {
namespace {
using AccumFn = void (*)(RE::BSShaderAccumulator*, std::uint32_t);
using PresentFn = HRESULT(STDMETHODCALLTYPE*)(IDXGISwapChain*, UINT, UINT);

enum FlushPoint : int { kNone = 0, kCallSite = 1, kPresent = 2 };

constexpr std::uintptr_t kPresentSlot = 8;

std::atomic<AccumFn> g_origAccum{nullptr};
std::atomic<PresentFn> g_origPresent{nullptr};
std::atomic<IDXGISwapChain*> g_presentChain{nullptr};
std::atomic<FallbackFn> g_fallback{nullptr};
std::atomic<int> g_flushPoint{kNone};
std::atomic<unsigned long> g_renderTid{0};

std::mutex& StatusMx() {
    static auto* m = new std::mutex();
    return *m;
}
std::string& StatusStr() {
    static auto* s = new std::string("not installed");
    return *s;
}
void SetStatus(std::string text) {
    std::lock_guard lk(StatusMx());
    StatusStr() = std::move(text);
}

ID3D11DeviceContext* GetD3D(ID3D11Device** devOut = nullptr) {
    auto* r = RE::BSGraphics::Renderer::GetSingleton();
    if (!r) return nullptr;
    if (devOut) *devOut = reinterpret_cast<ID3D11Device*>(r->GetRuntimeData().forwarder);
    return reinterpret_cast<ID3D11DeviceContext*>(r->GetRuntimeData().context);
}

bool SafeRead(std::uintptr_t addr, void* out, std::size_t len) noexcept {
    __try {
        std::memcpy(out, reinterpret_cast<const void*>(addr), len);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

bool IsExecutable(const void* p) {
    if (!p) return false;
    MEMORY_BASIC_INFORMATION mbi{};
    if (::VirtualQuery(p, &mbi, sizeof(mbi)) != sizeof(mbi)) return false;
    if (mbi.State != MEM_COMMIT) return false;
    constexpr DWORD kExec = PAGE_EXECUTE | PAGE_EXECUTE_READ | PAGE_EXECUTE_READWRITE | PAGE_EXECUTE_WRITECOPY;
    return (mbi.Protect & kExec) != 0 && (mbi.Protect & PAGE_GUARD) == 0;
}

ID3D11Buffer* CopyToStaging(void* src, std::string& why) {
    ID3D11Device* dev = nullptr;
    auto* ctx = GetD3D(&dev);
    if (!src) {
        why = "no source buffer";
        return nullptr;
    }
    if (!ctx || !dev) {
        why = "no D3D11 context";
        return nullptr;
    }
    auto* vb = static_cast<ID3D11Buffer*>(src);
    D3D11_BUFFER_DESC sd{};
    vb->GetDesc(&sd);
    if (sd.ByteWidth == 0) {
        why = "empty buffer";
        return nullptr;
    }
    sd.Usage = D3D11_USAGE_STAGING;
    sd.BindFlags = 0;
    sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    sd.MiscFlags = 0;
    ID3D11Buffer* staging = nullptr;
    if (FAILED(dev->CreateBuffer(&sd, nullptr, &staging)) || !staging) {
        why = "CreateBuffer staging failed";
        return nullptr;
    }
    ctx->CopyResource(staging, vb);
    return staging;
}

HRESULT ReadStaging(ID3D11DeviceContext* ctx, ID3D11Buffer* staging, UINT mapFlags, std::vector<std::uint8_t>& out) {
    D3D11_MAPPED_SUBRESOURCE ms{};
    const HRESULT hr = ctx->Map(staging, 0, D3D11_MAP_READ, mapFlags, &ms);
    if (FAILED(hr)) return hr;
    D3D11_BUFFER_DESC sd{};
    staging->GetDesc(&sd);
    const auto* p = static_cast<const std::uint8_t*>(ms.pData);
    if (p) out.assign(p, p + sd.ByteWidth);
    ctx->Unmap(staging, 0);
    return p ? S_OK : E_POINTER;
}

void* BeginStagingRead(void* src, std::string& why) { return CopyToStaging(src, why); }

dc::vbq::ReadPoll PollStagingRead(void* token, bool wait, std::vector<std::uint8_t>& out, std::string& why) {
    auto* ctx = GetD3D();
    if (!ctx) {
        why = "no D3D11 context";
        return dc::vbq::ReadPoll::kFailed;
    }
    if (wait) {
        static std::atomic<bool> logged{false};
        if (!logged.exchange(true, std::memory_order_relaxed)) {
            spdlog::warn("render hook: a GPU readback was still not ready after the poll limit; waiting for it once (logged once)");
        }
    }
    const UINT flags = wait ? 0u : UINT(D3D11_MAP_FLAG_DO_NOT_WAIT);
    const HRESULT hr = ReadStaging(ctx, static_cast<ID3D11Buffer*>(token), flags, out);
    if (SUCCEEDED(hr)) return dc::vbq::ReadPoll::kDone;
    if (hr == DXGI_ERROR_WAS_STILL_DRAWING && !wait) return dc::vbq::ReadPoll::kPending;
    why = std::format("Map staging failed (0x{:08X})", static_cast<std::uint32_t>(hr));
    return dc::vbq::ReadPoll::kFailed;
}

void EndStagingRead(void* token) {
    if (token) static_cast<ID3D11Buffer*>(token)->Release();
}

const dc::vbq::UploadFn& UploadOp() {
    static const dc::vbq::UploadFn fn = [](void* target, const std::uint8_t* bytes, std::uint32_t size, std::uint32_t offset) {
        return UploadFullBuffer(target, bytes, size, offset);
    };
    return fn;
}

const dc::vbq::ReadOps& StagingReadOps() {
    static const dc::vbq::ReadOps ops = [] {
        dc::vbq::ReadOps o;
        o.begin = &BeginStagingRead;
        o.poll = &PollStagingRead;
        o.end = &EndStagingRead;
        return o;
    }();
    return ops;
}

std::atomic<std::int64_t> g_lastFlushMs{0};
std::atomic<std::int64_t> g_installedMs{0};

std::int64_t SteadyMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void RunFlushPoint() {
    g_lastFlushMs.store(SteadyMs(), std::memory_order_relaxed);
    dc::vbq::Flush(UploadOp(), StagingReadOps());
    if (const FallbackFn fb = g_fallback.load(std::memory_order_acquire)) fb();
}

void HookedBlendedDecals(RE::BSShaderAccumulator* accum, std::uint32_t flags) {
    g_renderTid.store(::GetCurrentThreadId(), std::memory_order_relaxed);
    dcp::mvg::HookEntry();
    RunFlushPoint();
    if (const AccumFn orig = g_origAccum.load(std::memory_order_acquire)) orig(accum, flags);
    dcp::mvg::HookExit();
}

HRESULT STDMETHODCALLTYPE HookedPresent(IDXGISwapChain* self, UINT syncInterval, UINT flags) {
    const unsigned long tid = ::GetCurrentThreadId();
    unsigned long rtid = g_renderTid.load(std::memory_order_relaxed);
    if (rtid == 0 && self && self == g_presentChain.load(std::memory_order_acquire)) {
        if (g_renderTid.compare_exchange_strong(rtid, tid, std::memory_order_relaxed)) rtid = tid;
    }
    if (rtid == tid && g_flushPoint.load(std::memory_order_acquire) == kPresent) {
        RunFlushPoint();
    } else if (rtid != 0) {
        static std::atomic<bool> logged{false};
        if (!logged.exchange(true, std::memory_order_relaxed)) {
            spdlog::warn("render hook: Present on thread {} (render thread {}): passed through, no flush (logged once)", tid, rtid);
        }
    }
    const PresentFn orig = g_origPresent.load(std::memory_order_acquire);
    return orig ? orig(self, syncInterval, flags) : S_OK;
}

std::uintptr_t FindCapePass(std::uintptr_t fn,std::uintptr_t& target) {
    std::uint8_t b[0x420]{};
    if (!fn || !SafeRead(fn,b,sizeof(b))) return 0;
    std::uintptr_t found=0;
    for (std::size_t i=0;i+20<=sizeof(b);++i) {
        if (b[i]!=0xC7 || b[i+1]!=0x05 || b[i+6]!=11 || b[i+7] || b[i+8] || b[i+9]) continue;
        auto j=i+10;
        if (b[j]==0x41) ++j;
        if (b[j]!=0x8B || (b[j+1]&0xF8)!=0xD0) continue;
        j+=2;
        if ((b[j]&0xFE)!=0x48 || b[j+1]!=0x8B || (b[j+2]&0xF8)!=0xC8) continue;
        j+=3;
        if (j+5>sizeof(b) || b[j]!=0xE8) continue;
        std::int32_t rel=0;
        std::memcpy(&rel,b+j+1,sizeof(rel));
        const auto p=fn+j+5+std::intptr_t(rel);
        if (!IsExecutable(reinterpret_cast<void*>(p)) || found) return 0;
        target=p;
        found=fn+j;
    }
    return found;
}

bool InstallCallSiteHook(std::string& why) {
    const std::uintptr_t fnAddr = RELOCATION_ID(99938, 106583).address();
    std::uintptr_t target=0;
    const auto callSite=FindCapePass(fnAddr,target);
    if (!callSite) {
        why="the blended decal call was missing or ambiguous";
        return false;
    }

    g_origAccum.store(reinterpret_cast<AccumFn>(target), std::memory_order_release);
    auto& tramp = SKSE::GetTrampoline();
    const std::uintptr_t prev = tramp.write_call<5>(callSite, reinterpret_cast<std::uintptr_t>(&HookedBlendedDecals));
    if (prev) g_origAccum.store(reinterpret_cast<AccumFn>(prev), std::memory_order_release);
    return true;
}

IDXGISwapChain* GameSwapChain() {
    auto* r = RE::BSGraphics::Renderer::GetSingleton();
    if (!r) return nullptr;
    return reinterpret_cast<IDXGISwapChain*>(r->GetRuntimeData().renderWindows[0].swapChain);
}

bool InstallPresentHook(std::string& why) {
    IDXGISwapChain* chain = GameSwapChain();
    if (!chain) {
        why = "swap chain not available yet";
        return false;
    }
    std::uintptr_t vtbl = 0;
    void* qi = nullptr;
    void* cur = nullptr;
    if (!SafeRead(reinterpret_cast<std::uintptr_t>(chain), &vtbl, sizeof(vtbl)) || !vtbl ||
        !SafeRead(vtbl, &qi, sizeof(qi)) ||
        !SafeRead(vtbl + kPresentSlot * sizeof(void*), &cur, sizeof(cur)) || !IsExecutable(qi) ||
        !IsExecutable(cur)) {
        why = "swap chain pointer does not look like a COM object";
        return false;
    }
    IDXGISwapChain* probe = nullptr;
    if (FAILED(chain->QueryInterface(__uuidof(IDXGISwapChain), reinterpret_cast<void**>(&probe))) || !probe) {
        why = "object is not an IDXGISwapChain";
        return false;
    }
    probe->Release();

    void* const hook = reinterpret_cast<void*>(&HookedPresent);
    g_presentChain.store(chain, std::memory_order_release);
    if (cur == hook) return true;

    auto* const slot = reinterpret_cast<void**>(vtbl + kPresentSlot * sizeof(void*));
    DWORD oldProt = 0;
    if (!::VirtualProtect(slot, sizeof(void*), PAGE_EXECUTE_READWRITE, &oldProt)) {
        g_presentChain.store(nullptr, std::memory_order_release);
        why = std::format("VirtualProtect failed ({})", ::GetLastError());
        return false;
    }

    bool ok = false;
    for (int tries = 0; tries < 4 && !ok; ++tries) {
        g_origPresent.store(reinterpret_cast<PresentFn>(cur), std::memory_order_release);
        void* const prev = InterlockedCompareExchangePointer(reinterpret_cast<void* volatile*>(slot), hook, cur);
        if (prev == cur) {
            ok = true;
        } else {
            cur = prev;
        }
    }
    DWORD unused = 0;
    ::VirtualProtect(slot, sizeof(void*), oldProt, &unused);
    if (!ok) {
        g_presentChain.store(nullptr, std::memory_order_release);
        why = "Present slot kept changing";
        return false;
    }
    return true;
}

}

bool CallSiteHooked() { return g_flushPoint.load(std::memory_order_acquire) == kCallSite; }

bool Install(FallbackFn fallback) {
    g_fallback.store(fallback, std::memory_order_release);
    if (FlushInstalled()) return true;

    std::string siteWhy = "VR: call-site offset unknown";
    if (!REL::Module::IsVR() && InstallCallSiteHook(siteWhy)) {
        g_flushPoint.store(kCallSite, std::memory_order_release);
        SetStatus("installed: world render call site (verified E8 chain)");
        spdlog::info("render hook: {}", StatusText());
        return true;
    }
    spdlog::warn("render hook: call site not used: {}", siteWhy);

    std::string presentWhy;
    if (InstallPresentHook(presentWhy)) {
        g_installedMs.store(SteadyMs(), std::memory_order_relaxed);
        g_flushPoint.store(kPresent, std::memory_order_release);
        SetStatus(std::format("installed: swap chain Present fallback, UNVERIFIED (call site: {})", siteWhy));
        spdlog::warn("render hook: {}", StatusText());
        return true;
    }
    SetStatus(std::format("not installed (call site: {}; Present: {}); {}", siteWhy, presentWhy,
                          REL::Module::IsVR() ? "VR: cloaks are left to the game" : "direct upload mode"));
    spdlog::warn("render hook: {}", StatusText());
    return false;
}

bool FlushInstalled() { return g_flushPoint.load(std::memory_order_acquire) != kNone; }

void CheckFlushPoint() {
    if (g_flushPoint.load(std::memory_order_acquire) != kPresent) return;
    const std::int64_t last = std::max(g_lastFlushMs.load(std::memory_order_relaxed), g_installedMs.load(std::memory_order_relaxed));
    if (SteadyMs() - last < 3000) return;
    int expected = kPresent;
    if (g_flushPoint.compare_exchange_strong(expected, kNone, std::memory_order_acq_rel)) {
        SetStatus(REL::Module::IsVR() ? "not installed (the Present fallback never ran); VR: cloaks are left to the game"
                                      : "not installed (the Present fallback never ran); direct upload mode");
        spdlog::warn("render hook: no Present flush for 3 s while the game runs: {}", StatusText());
    }
}
bool Installed() { return FlushInstalled(); }

bool TakeOverAllowed() { return FlushInstalled() || !REL::Module::IsVR(); }

std::string StatusText() {
    std::lock_guard lk(StatusMx());
    return StatusStr();
}

unsigned long RenderThreadId() { return g_renderTid.load(std::memory_order_relaxed); }

bool OnRenderThread() {
    if (!FlushInstalled()) return true;
    const unsigned long rtid = g_renderTid.load(std::memory_order_relaxed);
    return rtid != 0 && rtid == ::GetCurrentThreadId();
}

bool UploadFullBuffer(void* target, const std::uint8_t* bytes, std::uint32_t size, std::uint32_t offset) {
    auto* ctx = GetD3D();
    if (!ctx || !target || !bytes || !size) return false;
    if (offset) {
        const D3D11_BOX part{offset, 0, 0, offset + size, 1, 1};
        ctx->UpdateSubresource(static_cast<ID3D11Buffer*>(target), 0, &part, bytes, 0, 0);
        return true;
    }
    ctx->UpdateSubresource(static_cast<ID3D11Buffer*>(target), 0, nullptr, bytes, 0, 0);
    dcp::mvg::NoteUpload(target, bytes, size);
    return true;
}

bool ReadBackBuffer(void* src, std::vector<std::uint8_t>& out, std::string& why) {
    ID3D11Buffer* staging = CopyToStaging(src, why);
    if (!staging) return false;
    auto* ctx = GetD3D();
    const HRESULT hr = ctx ? ReadStaging(ctx, staging, 0, out) : E_FAIL;
    staging->Release();
    if (FAILED(hr)) {
        why = "Map staging failed";
        return false;
    }
    return true;
}

}
