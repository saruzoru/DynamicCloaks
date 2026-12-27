// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "load_guard_game.h"
#include "load_guard.h"

namespace dcp::loadguard {
namespace {
constexpr std::size_t kReadSize = 0x8B0;
constexpr std::uint32_t kLogged = 10;

enum class State { Off, Installed, Failed };
State g_state = State::Off;
const char* g_why = "";
std::atomic<std::uint32_t> g_skipped{0};

void OnSkip(void* root, std::uint32_t index) noexcept {
    const auto n = g_skipped.fetch_add(1, std::memory_order_relaxed) + 1;
    if (n > kLogged) return;
    try {
        auto* const node = static_cast<RE::NiNode*>(root);
        spdlog::warn("load guard: empty part {} of {} in a worn mesh skipped, the game would have crashed here ({}). "
                     "The mesh has bones the actor's skeleton lacks.{}",
                     index, node ? node->GetChildren().size() : 0, n,
                     n == kLogged ? " Further ones are only counted." : "");
    } catch (...) {
    }
}

const char* Patch() {
    if (REL::Module::IsVR()) return "not checked on Skyrim VR";
    const std::uintptr_t fn = RELOCATION_ID(15535, 15712).address();
    const auto text = REL::Module::get().segment(REL::Segment::textx);
    if (fn < text.address() || fn + kReadSize > text.address() + text.size()) return "address lookup failed";
    Site site;
    if (const char* why = Find({reinterpret_cast<const std::uint8_t*>(fn), kReadSize}, site)) return why;
    std::uint8_t stub[kStubSize], patch[kPatchSize];
    WriteStub(stub, fn, site, &OnSkip);
    auto* const at = static_cast<std::uint8_t*>(SKSE::GetTrampoline().allocate(kStubSize));
    std::memcpy(at, stub, kStubSize);
    if (!WritePatch(patch, fn, site, reinterpret_cast<std::uintptr_t>(at))) return "no memory near the game's code";
    REL::safe_write(fn + site.patch, patch, kPatchSize);
    ::FlushInstructionCache(::GetCurrentProcess(), reinterpret_cast<void*>(fn + site.patch), kPatchSize);
    spdlog::info("load guard: installed at +0x{:X}, exit +0x{:X}", site.patch, site.skip);
    return nullptr;
}

}

void Install(bool wanted) {
    if (!wanted) {
        spdlog::info("load guard: switched off");
        return;
    }
    if (const char* why = Patch()) {
        g_state = State::Failed;
        g_why = why;
        spdlog::warn("load guard: NOT installed, {}", why);
    } else {
        g_state = State::Installed;
    }
}

std::string StatusText() {
    if (g_state == State::Off) return "off";
    if (g_state == State::Failed) return std::format("not used, {}", g_why);
    const auto n = g_skipped.load(std::memory_order_relaxed);
    return n ? std::format("on, stopped {} so far", n) : std::string("on, not needed so far");
}

}
