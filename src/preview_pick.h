// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include "preview_sim.h"
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace dc::preview {
struct View {
    float yaw = 3.4906585f;
    float pitch = 0.08f;
    float distance = 1.0f;
    float panX = 0.f, panY = 0.f;
    bool armourOnly = false;
    bool through = false;
};

namespace picking {
struct Camera {
    V3 eye, fwd, right, up;
    float sx{}, sy{}, dx{}, dy{}, nearZ{}, farZ{};

    bool set(const View& v, unsigned w, unsigned h) {
        if (w < 8 || h < 8 || w > 4096 || h > 4096 || !std::isfinite(v.yaw) || !std::isfinite(v.pitch) ||
            !std::isfinite(v.distance) || !std::isfinite(v.panX) || !std::isfinite(v.panY)) return false;
        const float aspect = float(w) / float(h), tangent = std::tan(.55f * .5f);
        const float half = 73.f * std::max(1.f, .66f / aspect);
        const float away = half / tangent * std::clamp(v.distance, .2f, 2.f);
        const float zoom = std::clamp(v.distance, .2f, 1.f);
        const V3 mid{0, 0, -28.f * zoom - 2.f * (1.f - zoom)};
        const float cp = std::cos(v.pitch), sp = std::sin(v.pitch);
        const float sn = std::sin(v.yaw), cs = std::cos(v.yaw);
        fwd = {-sn * cp, -cs * cp, -sp};
        eye = mid - fwd * away;
        right = unitOr(cross(fwd, {0, 0, 1}), {-cs, sn, 0});
        up = cross(right, fwd);
        nearZ = std::max(2.f, away - 260.f);
        farZ = away + 260.f;
        sy = 1.f / tangent;
        sx = sy / aspect;
        dx = 2.f * v.panX;
        dy = -2.f * v.panY;
        return std::isfinite(dx) && std::isfinite(dy);
    }
};

inline bool drawable(const Still& s, const Batch& b) {
    return !b.red && b.look < s.looks.size() && s.looks[b.look].pickable && !s.looks[b.look].mannequin &&
           b.first <= s.armourIndices.size() && b.count <= s.armourIndices.size() - b.first;
}

class Surface {
    struct Face { V3 a, b, c; bool two; };
    struct Node { V3 lo, hi; std::size_t first, count, next; };
    std::vector<Face> faces;
    std::vector<Node> nodes;
    std::weak_ptr<const Still> source;

    void build(std::size_t begin, std::size_t end) {
        V3 lo = faces[begin].a, hi = lo;
        for (auto i = begin; i < end; ++i) {
            const auto& f = faces[i];
            lo = vmin(lo, vmin(f.a, vmin(f.b, f.c)));
            hi = vmax(hi, vmax(f.a, vmax(f.b, f.c)));
        }
        const auto index = nodes.size();
        nodes.push_back({lo, hi, begin, end - begin, index + 1});
        if (end - begin <= 12) return;
        const V3 span = hi - lo;
        const auto center = [&](const Face& f) {
            const V3 p = f.a + f.b + f.c;
            return span.z > std::max(span.x, span.y) ? p.z : span.x > span.y ? p.x : p.y;
        };
        const auto mid = begin + (end - begin) / 2;
        std::nth_element(faces.begin()+begin, faces.begin()+mid, faces.begin()+end,
                         [&](const Face& a, const Face& b) { return center(a) < center(b); });
        build(begin, mid);
        build(mid, end);
        nodes[index].count = 0;
        nodes[index].next = nodes.size();
    }

    void load(const Still& s) {
        faces.clear();
        nodes.clear();
        const auto n = s.verts.size() / 8;
        const auto point = [&](std::size_t i) {
            const float* p = s.verts.data() + i * 8;
            return V3{p[0], p[1], p[2]};
        };
        for (const Batch& b : s.armourBatches) {
            if (!drawable(s, b)) continue;
            const auto end = std::size_t(b.first) + b.count;
            for (std::size_t i = b.first; i + 2 < end; i += 3) {
                const auto* v = s.armourIndices.data() + i;
                if (v[0] >= n || v[1] >= n || v[2] >= n) continue;
                Face f{point(v[0]), point(v[1]), point(v[2]), s.looks[b.look].twoSided};
                if (finite(f.a) && finite(f.b) && finite(f.c) && len2(cross(f.b-f.a, f.c-f.a)) > 1.e-16f)
                    faces.push_back(f);
            }
        }
        if (!faces.empty()) build(0, faces.size());
    }

    static bool crosses(const Node& n, V3 eye, V3 dir, float lo, float hi) {
        const auto slab = [&](float p, float v, float a, float b) {
            a -= .0005f; b += .0005f;
            if (std::abs(v) < 1.e-9f) return p >= a && p <= b;
            const float x = (a-p)/v, y = (b-p)/v;
            lo = std::max(lo, std::min(x,y));
            hi = std::min(hi, std::max(x,y));
            return lo <= hi;
        };
        return slab(eye.x,dir.x,n.lo.x,n.hi.x) && slab(eye.y,dir.y,n.lo.y,n.hi.y) &&
               slab(eye.z,dir.z,n.lo.z,n.hi.z);
    }

    static double triple(V3 a, V3 b, V3 c) {
        return a.x*(double(b.y)*c.z-double(b.z)*c.y) + a.y*(double(b.z)*c.x-double(b.x)*c.z) +
               a.z*(double(b.x)*c.y-double(b.y)*c.x);
    }
public:
    bool first(const std::shared_ptr<const Still>& s, const Camera& cam, V3 dir, float& depth) {
        if (!s || !finite(dir)) return false;
        if (source.lock() != s) {
            source.reset();
            load(*s);
            source = s;
        }
        depth = cam.farZ;
        bool hit = false;
        for (std::size_t i = 0; i < nodes.size();) {
            const auto& n = nodes[i];
            if (!crosses(n, cam.eye, dir, cam.nearZ, depth)) { i = n.next; continue; }
            ++i;
            for (auto j = n.first; j < n.first + n.count; ++j) {
                const auto& f = faces[j];
                const V3 e = f.b-f.a, g = f.c-f.a, d = cam.eye-f.a;
                const double det = triple(e,dir,g);
                if ((f.two ? std::abs(det) : det) <= 1.e-12) continue;
                const double u = triple(d,dir,g)/det, v = triple(dir,d,e)/det;
                if (u < -1.e-5 || v < -1.e-5 || u+v > 1.00001) continue;
                const double t = triple(g,d,e)/det;
                if (t >= cam.nearZ && t < depth) { depth = float(t); hit = true; }
            }
        }
        return hit;
    }
};

inline Surface& surface() {
    static thread_local Surface index;
    return index;
}
}

inline bool PickArmour(const Frame& frame, const View& view, unsigned width, unsigned height,
                       float px, float py, V3& hit) {
    picking::Camera cam;
    if (!(px >= 0 && px < width && py >= 0 && py < height) || !cam.set(view,width,height)) return false;
    const V3 dir = cam.fwd + cam.right * ((2.f*px/width - 1.f - cam.dx)/cam.sx)
                           + cam.up * ((1.f - 2.f*py/height - cam.dy)/cam.sy);
    float depth;
    if (!picking::surface().first(frame.still,cam,dir,depth)) return false;
    hit = cam.eye + dir * depth;
    return true;
}

inline bool ProjectArmour(const Frame& frame, const View& view, unsigned width, unsigned height,
                          const V3& p, float& px, float& py, float slack = .05f) {
    picking::Camera cam;
    if (!frame.still || !finite(p) || !cam.set(view,width,height)) return false;
    const V3 d = p - cam.eye;
    const float z = dot(d,cam.fwd);
    if (!(z >= cam.nearZ && z < cam.farZ)) return false;
    const float x = (1.f + cam.dx + dot(d,cam.right)*cam.sx/z)*(.5f*width);
    const float y = (1.f - cam.dy - dot(d,cam.up)*cam.sy/z)*(.5f*height);
    if (!(x >= 0 && x < width && y >= 0 && y < height)) return false;
    float depth;
    if (picking::surface().first(frame.still,cam,d/z,depth) && z-depth > slack) return false;
    px = x; py = y;
    return true;
}
}
