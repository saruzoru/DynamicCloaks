// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "point_data.h"
#include <charconv>
#include <string>
#include <string_view>

namespace dc {
inline constexpr std::array<std::string_view,3> pointKeys{"innerloop","outerloop","capeedge"};

struct PointReader {
    PointFit fit;
    unsigned seen = 0;
    bool valid = true;
    bool few = false;
    bool consume(std::string_view key, std::string_view data) {
        int i = 0;
        while (i < 3 && key != pointKeys[i]) ++i;
        if (i == 3 && key != "pointmode") return false;
        if (seen & (1u << i)) valid = false;
        seen |= 1u << i;
        if (i == 3) {
            if (data != "2" && data != "1" && data != "0") valid = false;
            few = data == "2";
            fit.enabled = few || data == "1";
            return true;
        }
        auto& g = fit.groups[i];
        const auto* p = data.data();
        const auto* end = p + data.size();
        while (valid) {
            if (p == end || g.size() == PointFit::kLimit) { valid = false; break; }
            V3 v{};
            for (float* x : {&v.x, &v.y, &v.z}) {
                const auto item = std::from_chars(p, end, *x);
                if (item.ec != std::errc{}) { valid = false; break; }
                p = item.ptr;
                if (x != &v.z && (p == end || *p++ != ',')) { valid = false; break; }
            }
            if (!valid || !PointFit::inBounds(v)) { valid = false; break; }
            g.push_back(v);
            if (p == end) break;
            if (*p++ != ',') valid = false;
        }
        return true;
    }
};

inline PointFit takePoints(PointReader& read, bool showCollar, bool showCape) {
    if (!read.valid) return {};
    if (!read.few && !read.fit.full(showCollar, showCape)) read.fit.enabled = false;
    return std::move(read.fit);
}

inline void appendPoints(std::string& out, const PointFit& f, bool showCollar, bool showCape) {
    const auto key = [&](std::string_view name) {
        if (!out.empty()) out += ' ';
        out += name;
        out += '=';
    };
    if (f.enabled) { key("pointmode"); out += f.full(showCollar, showCape) ? '1' : '2'; }
    for (int i = 0; i < 3; ++i) {
        if (f.groups[i].empty()) continue;
        key(pointKeys[i]);
        for (const V3& v : f.groups[i]) {
            for (float x : {v.x, v.y, v.z}) {
                if (out.back() != '=') out += ',';
                char buf[32];
                const auto item = std::to_chars(buf, buf + sizeof(buf), x, std::chars_format::general);
                out.append(buf, item.ptr);
            }
        }
    }
}
}
