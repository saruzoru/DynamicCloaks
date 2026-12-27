// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dcp::render {
using FallbackFn = void (*)();

bool Install(FallbackFn fallback);

bool FlushInstalled();

void CheckFlushPoint();

bool TakeOverAllowed();
bool Installed();

bool CallSiteHooked();
std::string StatusText();
unsigned long RenderThreadId();

bool OnRenderThread();

bool UploadFullBuffer(void* target, const std::uint8_t* bytes, std::uint32_t size, std::uint32_t offset = 0);

bool ReadBackBuffer(void* src, std::vector<std::uint8_t>& out, std::string& why);

}
