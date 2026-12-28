// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "cape_export.h"
#include "cloak_layers.h"

#include "dynamic_cloaks_cape_api.h"
#include "vb_bridge.h"

namespace dcp::cape {
namespace {
using Clock = std::chrono::steady_clock;

constexpr std::int64_t kWantMs = 10000;
constexpr auto kMaxShapes = dc::layers::kMaxShapes;

struct Record {
    const bridge::CloakInstance* inst = nullptr;
    std::uint32_t formId = 0;
    std::string label;
    std::vector<float> pos;
    std::vector<std::uint32_t> idx;
    const void* shapes[kMaxShapes]{};
    std::uint32_t shapeCount = 0;
    std::uint32_t meshSerial = 0, frameSerial = 0, flags = 0;
    Clock::time_point solvedAt{};
    float stepSeconds = 0.0f, wetness = 0.0f;
    float refToSpine2[12]{}, refToWorld[12]{};
    bool bad = false;
};

std::mutex g_lock;
std::vector<Record> g_records;
std::atomic<std::int64_t> g_wantUntil{0};
std::atomic<std::uint32_t> g_meshSerial{0};
bool g_servedLogged = false;

std::int64_t NowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
}

void Want() {
    g_wantUntil.store(NowMs() + kWantMs, std::memory_order_relaxed);
}

void Rows(const dc::M34& m, float* out) {
    std::memcpy(out, m.m, 12 * sizeof(float));
}

Record* Nth(std::uint32_t formId, std::uint32_t index, std::uint32_t& count) {
    Record* hit = nullptr;
    count = 0;
    for (Record& r : g_records) {
        if (r.formId != formId || r.bad || r.pos.empty()) continue;
        if (count == index) hit = &r;
        ++count;
    }
    return hit;
}

}

void Publish(std::uint32_t formId, const bridge::CloakInstance& inst, const dc::M34& refWorld, float wetness, float dt) {
    const std::int64_t until = g_wantUntil.load(std::memory_order_relaxed);
    if (until == 0) return;
    if (NowMs() > until) return;
    if (!inst.ready || inst.rigMode || !inst.mesh) return;
    const std::vector<dc::V3>& p = inst.contact.active ? inst.contact.pos : (inst.sheetMode ? inst.sheet.positions() : inst.sim.bodyPos());
    const std::vector<std::uint32_t>& tris = inst.mesh->tris;
    if (p.empty() || tris.size() < 3) return;

    std::lock_guard lk(g_lock);
    Record* r = nullptr;
    for (Record& x : g_records)
        if (x.inst == &inst) r = &x;
    if (!r) {
        g_records.emplace_back();
        r = &g_records.back();
        r->inst = &inst;
    }
    if (r->formId != formId || r->pos.size() != p.size() * 3 || r->idx.size() != tris.size()) {
        r->formId = formId;
        r->label = inst.label;
        r->idx = tris;
        r->bad = false;
        for (std::uint32_t i : tris)
            if (i >= p.size()) r->bad = true;
        r->pos.assign(p.size() * 3, 0.0f);
        r->meshSerial = g_meshSerial.fetch_add(1, std::memory_order_relaxed) + 1;
        r->frameSerial = 0;
        if (r->bad) spdlog::warn("cape export: '{}' is not given to other plugins (its triangles do not fit its points)", r->label);
    }
    if (r->bad) return;
    static_assert(sizeof(dc::V3) == 3 * sizeof(float));
    std::memcpy(r->pos.data(), p.data(), p.size() * sizeof(dc::V3));

    bool liveShoulders = !inst.sheetMode;
    if (inst.sheetMode && !inst.boneMats.empty()) {
        dc::M34 invRef{};
        if (dc::invertAffine(refWorld, invRef)) {
            const std::vector<float>& fw = inst.mesh->freeWeight;
            const std::uint32_t nb = std::uint32_t(inst.boneMats.size());
            std::uint32_t live = 0, pinned = 0;
            for (std::size_t i = 0; i < p.size() && i < fw.size(); ++i) {
                if (fw[i] > 0.0f) continue;
                ++pinned;
                dc::V3 q;
                if (inst.contact.collarActive && i<inst.contact.livePin.size()) q=inst.contact.livePin[i];
                else if (!inst.sheet.livePinned(i, invRef, inst.boneMats.data(), nb, q)) continue;
                r->pos[3 * i] = q.x;
                r->pos[3 * i + 1] = q.y;
                r->pos[3 * i + 2] = q.z;
                ++live;
            }
            liveShoulders = live == pinned;
        }
    }
    const void* shapes[kMaxShapes]{};
    r->shapeCount = std::min(bridge::ShapeObjects(inst, shapes, kMaxShapes), kMaxShapes);
    std::memcpy(r->shapes, shapes, sizeof(shapes));
    ++r->frameSerial;
    r->flags = (inst.sheetMode ? DC_CAPE_SHEET : DC_CAPE_CLOTH) | (liveShoulders ? DC_CAPE_LIVE_SHOULDERS : 0u);
    r->solvedAt = Clock::now();
    r->stepSeconds = dt;
    r->wetness = wetness;
    Rows(inst.invRefAlign, r->refToSpine2);
    Rows(refWorld, r->refToWorld);
}

void Forget(const bridge::CloakInstance* inst) {
    if (g_wantUntil.load(std::memory_order_relaxed) == 0) return;
    std::lock_guard lk(g_lock);
    std::erase_if(g_records, [inst](const Record& r) { return r.inst == inst; });
}

}

extern "C" {
__declspec(dllexport) uint32_t __cdecl DynamicCloaks_CapeApiVersion(void) {
    return DC_CAPE_API_VERSION;
}

__declspec(dllexport) int32_t __cdecl DynamicCloaks_GetCape(uint32_t formId, uint32_t index, DCCapeInfo* info, float* positions,
                                                              uint32_t maxVertices, uint32_t* indices, uint32_t maxIndices) {
    using namespace dcp::cape;
    if (!info || info->size < 2 * sizeof(uint32_t) || info->size > 4096u) return -1;
    try {
        Want();
        std::lock_guard lk(g_lock);
        std::uint32_t count = 0;
        const Record* r = Nth(formId, index, count);
        DCCapeInfo out{};
        const std::uint32_t give = std::min<std::uint32_t>(info->size, sizeof(DCCapeInfo));
        out.size = give;
        out.apiVersion = DC_CAPE_API_VERSION;
        out.capeCount = count;
        if (!r) {
            std::memcpy(info, &out, give);
            return 0;
        }
        out.vertexCount = std::uint32_t(r->pos.size() / 3);
        out.indexCount = std::uint32_t(r->idx.size());
        out.meshSerial = r->meshSerial;
        out.frameSerial = r->frameSerial;
        out.flags = r->flags;
        out.ageSeconds = std::chrono::duration<float>(Clock::now() - r->solvedAt).count();
        out.stepSeconds = r->stepSeconds;
        out.wetness = r->wetness;
        std::memcpy(out.refToSpine2, r->refToSpine2, sizeof(out.refToSpine2));
        std::memcpy(out.refToWorld, r->refToWorld, sizeof(out.refToWorld));
        std::memcpy(info, &out, give);
        if ((positions && maxVertices < out.vertexCount) || (indices && maxIndices < out.indexCount)) return -2;
        if (positions) std::memcpy(positions, r->pos.data(), r->pos.size() * sizeof(float));
        if (indices) std::memcpy(indices, r->idx.data(), r->idx.size() * sizeof(std::uint32_t));
        if (positions && !g_servedLogged) {
            g_servedLogged = true;
            spdlog::info("cape export: first request served: actor {:08X}, '{}', {} points, {} triangles (cape functions version {})",
                         formId, r->label, out.vertexCount, out.indexCount / 3, DC_CAPE_API_VERSION);
        }
        return 1;
    } catch (...) {
        return -1;
    }
}

__declspec(dllexport) int32_t __cdecl DynamicCloaks_IsCapeShape(uint32_t formId, const void* geometry) {
    using namespace dcp::cape;
    if (!geometry) return 0;
    try {
        Want();
        std::lock_guard lk(g_lock);
        for (const Record& r : g_records) {
            if (r.formId != formId || r.bad) continue;
            for (std::uint32_t k = 0; k < r.shapeCount; ++k)
                if (r.shapes[k] == geometry) return 1;
        }
        return 0;
    } catch (...) {
        return 0;
    }
}

}
