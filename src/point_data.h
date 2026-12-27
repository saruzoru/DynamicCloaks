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
    static bool inBounds(const V3& p) {
        return std::abs(p.x) <= 120.f && std::abs(p.y) <= 120.f && p.z >= -180.f && p.z <= 100.f;
    }

    bool ready(bool showCollar, bool showCape) const {
        bool any = false;
        for (int i=0;i<3;++i) {
            const auto& g = groups[i];
            if (g.size() > kLimit) return false;
            for (const auto& p : g) if (!inBounds(p)) return false;
            any |= !g.empty() && (i == 2 ? showCape : showCollar);
        }
        return any;
    }
    bool empty() const { return groups[0].empty() && groups[1].empty() && groups[2].empty(); }

    bool full(bool showCollar, bool showCape) const {
        return (!showCollar || (groups[0].size() >= 4 && groups[1].size() >= 4)) && (!showCape || groups[2].size() >= 3);
    }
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
