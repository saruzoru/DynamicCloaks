// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include <cstdint>

namespace dc {
struct Wearers {
    bool player = false;
    bool npcs = false;

    constexpr bool includes(bool isPlayer) const { return isPlayer ? player : npcs; }
    constexpr bool any() const { return player || npcs; }
    constexpr bool operator==(const Wearers&) const = default;
};

constexpr Wearers pausedInView(bool firstPerson, bool player, bool npcs) {
    return {firstPerson && player, firstPerson && npcs};
}

struct ScanSchedule {
    Wearers pending{true, true};

    constexpr Wearers take(Wearers busy) {
        const Wearers now{pending.player && !busy.player, pending.npcs && !busy.npcs};
        if (now.player) pending.player = false;
        if (now.npcs) pending.npcs = false;
        return now;
    }
};

struct AddedSurfaces {
    std::uint64_t original = 0, incoming = 0;
    std::int64_t since = 0;

    bool pending(std::uint64_t oldKey, std::uint64_t newKey, bool onlyAdded, std::int64_t now) {
        if (!onlyAdded || oldKey == newKey) {
            *this = {};
            return false;
        }
        if (original != oldKey || incoming != newKey) {
            *this = {oldKey, newKey, now};
            return true;
        }
        return now - since < 300;
    }
};

}
