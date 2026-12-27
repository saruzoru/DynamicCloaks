// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "preview_draw.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace dcp::preview {
struct Models {
    dc::preview::Figure figure;
    std::shared_ptr<dc::preview::Cape> cape;
    std::shared_ptr<dc::preview::Armour> armour;
    std::function<void()> finish;
};

enum class State { Nothing, Loading, Ready, Failed };

std::uint64_t Ticket();
void Give(std::uint64_t ticket, Models models);
void Fail(std::uint64_t ticket, std::string why);
void Set(const dc::preview::Options& options);
std::shared_ptr<const dc::preview::Frame> Now(State& state, std::string& why);
void Close();

}
