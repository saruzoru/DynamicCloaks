// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dc::cut {
struct CutBinding {
    struct Draw {
        const void *record, *triList, *vertexMap, *vb, *ib, *rawVertices, *rawIndices;
        std::uint64_t layout;
        std::uint16_t vertices, triangles;
        bool operator==(const Draw&) const = default;
    };
    const void* table;
    std::vector<Draw> draws;

    template<class Part> static Draw describe(const Part& p) {
        if (!p.triangles || !p.buffData) return {};
        const auto& b = *p.buffData;
        return {p.buffData, p.triList, p.vertexMap, b.vertexBuffer, b.indexBuffer, b.rawVertexData, b.rawIndexData,
                std::bit_cast<std::uint64_t>(b.vertexDesc), p.vertices, p.triangles};
    }
    template<class Part> CutBinding(const Part* first, std::size_t count) : table(first) {
        draws.reserve(count);
        for (std::size_t i = 0; i < count; ++i) draws.push_back(describe(first[i]));
    }
    template<class Part> bool matches(const Part* first, std::size_t count) const {
        if (!first || first != table || !count || count != draws.size()) return false;
        for (std::size_t i = 0; i < count; ++i) {
            const auto& p = first[i];
            if (p.triangles != draws[i].triangles) return false;
            if (!p.triangles) continue;
            if (p.strips || !p.triList || p.buffData != draws[i].record || describe(p) != draws[i]) return false;
        }
        return true;
    }

    template<class Part, class IsLocal>
    bool checkPiece(const Part* first, std::size_t i, std::size_t indices, unsigned vertexCount,
                    IsLocal isLocal, std::uint8_t& local) const {
        if (first != table || i >= draws.size() || !indices || indices % 3 || indices > 3u * draws[i].triangles) return false;
        const auto& p = first[i];
        local = isLocal(p.vertexMap, p.vertices, p.triList, indices);
        for (std::size_t k = 0; k < indices; ++k) {
            const auto v = p.triList[k];
            if (local && (!p.vertexMap || v >= p.vertices)) return false;
            if ((local ? p.vertexMap[v] : v) >= vertexCount) return false;
        }
        return true;
    }
};
}
