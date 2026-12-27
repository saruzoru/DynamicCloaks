// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "load_guard.h"

#include <cstring>
#include <limits>

namespace dcp::loadguard {
namespace {
constexpr int X = -1;

template <std::size_t N>
bool Match(std::span<const std::uint8_t> code, std::size_t at, const int (&want)[N]) {
    if (at > code.size() || code.size() - at < N) return false;
    for (std::size_t i = 0; i < N; ++i)
        if (want[i] != X && code[at + i] != want[i]) return false;
    return true;
}

constexpr int kUse[] = {0x49, 0xC7, 0xC7, 0xFF, 0xFF, 0xFF, 0xFF, 0x49, 0x8B, 0xBC, 0x24, 0x30, 0x01,
                        0x00, 0x00, 0x48, 0x85, 0xFF, 0x0F, 0x84, X,    X,    X,    X};
constexpr std::size_t kUseMov = 7, kUseTest = 15, kUseRel = 20;

constexpr int kNull[] = {0x4D, 0x85, 0xE4, 0x74, X};

constexpr int kSkip[] = {0x48, 0x8B, 0x75, X,    0x48, 0x8D, 0x1D, X,    X, X,    X,    0x33, 0xFF, 0x8B, 0x4C, 0x24, X,
                         0xFF, 0xC1, 0x89, 0x4C, 0x24, X,    0x41, 0x0F, 0xB7, 0x85, 0x22, 0x01, 0x00, 0x00, 0x3B, 0xC8};
constexpr std::size_t kSkipIndexLoad = 16, kSkipIndexStore = 22;

void Put64(std::uint8_t* p, std::uint64_t v) { std::memcpy(p, &v, sizeof(v)); }

}

const char* Find(std::span<const std::uint8_t> code, Site& out) {
    std::size_t use = 0;
    int found = 0;
    for (std::size_t i = 0; i < code.size(); ++i)
        if (Match(code, i, kUse)) {
            use = i;
            ++found;
        }
    if (found != 1) return found ? "the code is there more than once" : "the code is not there";

    Site s;
    s.patch = use + kUseMov;
    s.resume = use + kUseTest;
    std::int32_t rel = 0;
    std::memcpy(&rel, code.data() + use + kUseRel, sizeof(rel));
    if (rel <= 0) return "the game's exit is not where it was";
    s.skip = use + std::size(kUse) + std::size_t(rel);
    if (!Match(code, s.skip, kSkip)) return "the game's exit looks different";
    s.indexDisp = code[s.skip + kSkipIndexLoad];
    if (s.indexDisp != code[s.skip + kSkipIndexStore] || s.indexDisp > 0x7F) return "the game's counter looks different";

    int tests = 0;
    for (std::size_t i = s.patch > 0x90 ? s.patch - 0x90 : 0; i < use; ++i)
        if (Match(code, i, kNull) && code[i + 4] < 0x80 && i + std::size(kNull) + code[i + 4] == s.patch) ++tests;
    if (tests != 1) return "the test for an empty slot is not there";
    out = s;
    return nullptr;
}

void WriteStub(std::uint8_t (&out)[kStubSize], std::uintptr_t function, const Site& site, SkipFn onSkip) {
    const std::uint8_t code[kStubSize] = {
        0x4D, 0x85, 0xE4, 0x74, 0x16,
        0x49, 0x8B, 0xBC, 0x24, 0x30, 0x01, 0x00, 0x00,
        0xFF, 0x25, 0,    0,    0,    0,    0, 0, 0, 0, 0, 0, 0, 0,
        0x8B, 0x54, 0x24, site.indexDisp,
        0x49, 0x8B, 0xCD,
        0x48, 0xB8, 0,    0,    0,    0,    0, 0, 0, 0,
        0xFF, 0xD0,
        0xFF, 0x25, 0,    0,    0,    0,    0, 0, 0, 0, 0, 0, 0, 0};
    std::memcpy(out, code, sizeof(code));
    Put64(out + 19, function + site.resume);
    Put64(out + 36, reinterpret_cast<std::uintptr_t>(onSkip));
    Put64(out + 52, function + site.skip);
}

bool WritePatch(std::uint8_t (&out)[kPatchSize], std::uintptr_t function, const Site& site, std::uintptr_t stub) {
    const auto d = std::int64_t(stub) - std::int64_t(function + site.patch + 5);
    if (d < std::numeric_limits<std::int32_t>::min() || d > std::numeric_limits<std::int32_t>::max()) return false;
    const auto rel = std::int32_t(d);
    out[0] = 0xE9;
    std::memcpy(out + 1, &rel, sizeof(rel));
    out[5] = 0x0F, out[6] = 0x1F, out[7] = 0x00;
    return true;
}

}
