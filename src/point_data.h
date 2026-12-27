// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"

#include <array>
#include <cmath>
#include <vector>

namespace dc {
struct PointFit {
    bool enabled = false;
    std::array<std::vector<V3>,3> groups;
    static constexpr int kLimit = 16;
    static constexpr int minimum(int group) { return group == 2 ? 3 : 4; }
    static bool inBounds(const V3& p) {
        return std::abs(p.x) <= 120.f && std::abs(p.y) <= 120.f && p.z >= -180.f && p.z <= 100.f;
    }
    bool ready(bool showCollar, bool showCape) const {
        if (!showCollar && !showCape) return false;
        for (int i=0;i<3;++i) {
            const auto& g = groups[i];
            if (g.size() > kLimit || ((i == 2 ? showCape : showCollar) && int(g.size()) < minimum(i))) return false;
            for (const auto& p : g) if (!inBounds(p)) return false;
        }
        return true;
    }
    bool empty() const { return groups[0].empty() && groups[1].empty() && groups[2].empty(); }
    bool operator==(const PointFit& other) const {
        if (enabled != other.enabled) return false;
        for (int i=0;i<3;++i) {
            const auto& a = groups[i];
            const auto& b = other.groups[i];
            if (a.size()!=b.size()) return false;
            for (std::size_t j=0;j<a.size();++j)
                if (a[j].x!=b[j].x || a[j].y!=b[j].y || a[j].z!=b[j].z) return false;
        }
        return true;
    }
};
}
