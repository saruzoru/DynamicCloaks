// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#pragma once
#include <cstddef>
#include <cstdint>
#include <span>

namespace dcp::loadguard {
struct Site {
    std::size_t patch = 0;
    std::size_t resume = 0;
    std::size_t skip = 0;
    std::uint8_t indexDisp = 0;
};
inline constexpr std::size_t kPatchSize = 8;
inline constexpr std::size_t kStubSize = 60;

const char* Find(std::span<const std::uint8_t> code, Site& out);

using SkipFn = void (*)(void* root, std::uint32_t index);

void WriteStub(std::uint8_t (&out)[kStubSize], std::uintptr_t function, const Site& site, SkipFn onSkip);

bool WritePatch(std::uint8_t (&out)[kPatchSize], std::uintptr_t function, const Site& site, std::uintptr_t stub);

}
