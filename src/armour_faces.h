// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <vector>

namespace dc {
class ArmourFaces {
    struct Node { V3 lo, hi; std::uint32_t first = 0, count = 0, next = 0; };
    struct Face { V3 a, ab, ac; std::uint32_t id = 0; bool pad = false; };
    struct Tree {
        std::vector<Face> faces;
        std::vector<Node> nodes;

        void split(std::uint32_t begin, std::uint32_t end) {
            V3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
            for (auto i = begin; i < end; ++i) {
                const auto& f = faces[i];
                const V3 b = f.a + f.ab, c = f.a + f.ac;
                lo = vmin(lo, vmin(f.a, vmin(b, c)));
                hi = vmax(hi, vmax(f.a, vmax(b, c)));
            }
            const auto index = std::uint32_t(nodes.size());
            nodes.push_back({lo, hi, begin, end - begin, index + 1});
            if (end - begin <= 8) return;
            const V3 span = hi - lo;
            const int axis = span.x > span.y ? (span.x > span.z ? 0 : 2) : (span.y > span.z ? 1 : 2);
            const auto key = [axis](const Face& f) { const V3 p = f.a * 3.f + f.ab + f.ac; return (&p.x)[axis]; };
            const auto mid = begin + (end - begin) / 2;
            std::nth_element(faces.begin() + begin, faces.begin() + mid, faces.begin() + end,
                             [&](const Face& a, const Face& b) { return key(a) < key(b); });
            split(begin, mid);
            split(mid, end);
            nodes[index].count = 0;
            nodes[index].next = std::uint32_t(nodes.size());
        }
    };
    std::shared_ptr<Tree> tree_ = std::make_shared<Tree>();
    M34 turn_{}, back_{};
    bool turned_ = false, under_ = false;

    static bool crosses(const Node& n, const V3& from, const V3& inv, float most) {
        float lo = 0.f, hi = most;
        for (int k = 0; k < 3; ++k) {
            const float p = (&from.x)[k], v = (&inv.x)[k];
            const float a = ((&n.lo.x)[k] - p) * v, b = ((&n.hi.x)[k] - p) * v;
            lo = std::max(lo, std::min(a, b));
            hi = std::min(hi, std::max(a, b));
        }
        return lo <= hi + 1e-3f;
    }

public:
    struct Hit {
        float t = 0.f;
        std::uint32_t face = 0;
        float u = 0.f, v = 0.f;
        V3 at{};
    };

    bool empty() const { return tree_->faces.empty(); }
    std::size_t size() const { return tree_->faces.size(); }

    ArmourFaces seen(const M34& turn, bool underPlates) const {
        auto c = *this;
        c.under_ = underPlates;
        float off = 0.f;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) off = std::max(off, std::fabs(turn.m[i][j] - (i == j ? 1.f : 0.f)));
        c.turn_ = turn;
        for (auto& row : c.turn_.m) row[3] = 0.f;
        c.turned_ = off > 1e-4f && finiteM(c.turn_) && invertAffine(c.turn_, c.back_);
        return c;
    }

    void add(const std::vector<V3>& pos, const std::vector<std::uint32_t>& ids, std::uint32_t firstId = 0, const std::vector<unsigned char>& plate = {}) {
        for (std::size_t t = 0; t + 2 < ids.size(); t += 3) {
            if (ids[t] >= pos.size() || ids[t + 1] >= pos.size() || ids[t + 2] >= pos.size()) continue;
            const V3 &a = pos[ids[t]], &b = pos[ids[t + 1]], &c = pos[ids[t + 2]];
            if (!finite(a) || !finite(b) || !finite(c)) continue;
            const V3 lo = vmin(a, vmin(b, c)), hi = vmax(a, vmax(b, c));
            if (hi.z < -45.f || lo.z > 50.f || lo.x > 45.f || hi.x < -45.f || lo.y > 45.f || hi.y < -45.f) continue;
            if (len2(cross(b - a, c - a)) < 1e-10f) continue;
            tree_->faces.push_back({a, b - a, c - a, firstId + std::uint32_t(t / 3), ids[t] < plate.size() && plate[ids[t]]});
        }
    }
    void finish() {
        tree_->nodes.clear();
        if (!empty()) tree_->split(0, std::uint32_t(size()));
    }

    bool first(const V3& start, const V3& way, float most, Hit& hit) const {
        const V3 from = turned_ ? back_.vec(start) : start, dir = turned_ ? back_.vec(way) : way;
        const auto over = [](float v) { return std::fabs(v) > 1e-8f ? 1.f / v : std::copysign(1e8f, v); };
        const V3 inv{over(dir.x), over(dir.y), over(dir.z)};
        const auto& nodes = tree_->nodes;
        bool found = false;
        for (std::size_t i = 0; i < nodes.size();) {
            const auto& n = nodes[i];
            if (!crosses(n, from, inv, most)) { i = n.next; continue; }
            ++i;
            for (auto j = n.first; j < n.first + n.count; ++j) {
                const auto& f = tree_->faces[j];
                if (under_ && f.pad) continue;
                const V3 p = cross(dir, f.ac);
                const float det = dot(f.ab, p);
                if (std::fabs(det) < 1e-9f) continue;
                const float over = 1.f / det;
                const V3 s = from - f.a;
                const float u = dot(s, p) * over;
                if (u < -1e-4f || u > 1.0001f) continue;
                const V3 q = cross(s, f.ab);
                const float v = dot(dir, q) * over;
                if (v < -1e-4f || u + v > 1.0001f) continue;
                const float t = dot(f.ac, q) * over;
                if (t < 0.f || t > most) continue;
                most = t;
                hit = {t, f.id, u, v, start + way * t};
                found = true;
            }
        }
        return found;
    }

    bool nearest(const V3& to, float most, Hit& hit) const {
        const V3 p = turned_ ? back_.vec(to) : to;
        const auto& nodes = tree_->nodes;
        bool found = false;
        float best = most * most;
        for (std::size_t i = 0; i < nodes.size();) {
            const auto& n = nodes[i];
            if (len2(vmax(vmax(n.lo - p, p - n.hi), V3{})) > best) { i = n.next; continue; }
            ++i;
            for (auto j = n.first; j < n.first + n.count; ++j) {
                const auto& f = tree_->faces[j];
                if (under_ && f.pad) continue;
                const V3 a = p - f.a, b = a - f.ab, c = a - f.ac;
                const float d1 = dot(f.ab, a), d2 = dot(f.ac, a), d3 = dot(f.ab, b), d4 = dot(f.ac, b), d5 = dot(f.ab, c), d6 = dot(f.ac, c);
                const float va = d3 * d6 - d5 * d4, vb = d5 * d2 - d1 * d6, vc = d1 * d4 - d3 * d2;
                float u = 0.f, v = 0.f;
                if (d1 <= 0.f && d2 <= 0.f) {}
                else if (d3 >= 0.f && d4 <= d3) u = 1.f;
                else if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f) u = d1 / (d1 - d3);
                else if (d6 >= 0.f && d5 <= d6) v = 1.f;
                else if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f) v = d2 / (d2 - d6);
                else if (va <= 0.f && d4 >= d3 && d5 >= d6) { v = (d4 - d3) / ((d4 - d3) + (d5 - d6)); u = 1.f - v; }
                else { const float over = 1.f / (va + vb + vc); u = vb * over; v = vc * over; }
                const V3 at = f.a + f.ab * u + f.ac * v;
                const float d = len2(p - at);
                if (!(d <= best)) continue;
                best = d;
                hit = {std::sqrt(d), f.id, u, v, turned_ ? turn_.vec(at) : at};
                found = true;
            }
        }
        return found;
    }
};

}
