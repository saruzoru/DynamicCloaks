// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dc {
struct V3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    V3 operator*(float s) const { return {x * s, y * s, z * s}; }
    V3 operator/(float s) const { return {x / s, y / s, z / s}; }
    V3& operator+=(const V3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    V3& operator-=(const V3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    V3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
};

inline V3 operator*(float s, const V3& v) { return {v.x * s, v.y * s, v.z * s}; }
inline float dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float len2(const V3& v) { return dot(v, v); }
inline float len(const V3& v) { return std::sqrt(dot(v, v)); }

inline bool finite(const V3& v) {
    constexpr float most = 3.402823466e+38f;
    return std::fabs(v.x) <= most && std::fabs(v.y) <= most && std::fabs(v.z) <= most;
}
inline float max3(float a, float b, float c) { return std::max(a, std::max(b, c)); }
inline V3 unitOr(const V3& v, const V3& fallback) {
    const float l2 = dot(v, v);
    return (l2 > 1e-12f && l2 < 1e30f) ? v * (1.0f / std::sqrt(l2)) : fallback;
}
inline V3 vmin(const V3& a, const V3& b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline V3 vmax(const V3& a, const V3& b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }

struct M3 {
    float m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    V3 mul(const V3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        };
    }
};

struct M34 {
    float m[3][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};
    V3 point(const V3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3],
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3],
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3],
        };
    }
    V3 vec(const V3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        };
    }
    V3 trans() const { return {m[0][3], m[1][3], m[2][3]}; }
    M34 mul(const M34& b) const {
        M34 r{};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                r.m[i][j] = m[i][0] * b.m[0][j] + m[i][1] * b.m[1][j] + m[i][2] * b.m[2][j];
            }
            r.m[i][3] = m[i][0] * b.m[0][3] + m[i][1] * b.m[1][3] + m[i][2] * b.m[2][3] + m[i][3];
        }
        return r;
    }
};

inline bool finiteM(const M34& m) {
    for (const auto& row : m.m)
        for (float v : row)
            if (!std::isfinite(v)) return false;
    return true;
}

inline bool invertLinear(const M34& a, M3& inv) {
    const float a00 = a.m[0][0], a01 = a.m[0][1], a02 = a.m[0][2];
    const float a10 = a.m[1][0], a11 = a.m[1][1], a12 = a.m[1][2];
    const float a20 = a.m[2][0], a21 = a.m[2][1], a22 = a.m[2][2];
    const float c00 = a11 * a22 - a12 * a21;
    const float c01 = a12 * a20 - a10 * a22;
    const float c02 = a10 * a21 - a11 * a20;
    const float det = a00 * c00 + a01 * c01 + a02 * c02;
    if (!(std::fabs(det) > 1e-12f) || !std::isfinite(det)) return false;
    const float id = 1.0f / det;
    inv.m[0][0] = c00 * id;
    inv.m[0][1] = (a02 * a21 - a01 * a22) * id;
    inv.m[0][2] = (a01 * a12 - a02 * a11) * id;
    inv.m[1][0] = c01 * id;
    inv.m[1][1] = (a00 * a22 - a02 * a20) * id;
    inv.m[1][2] = (a02 * a10 - a00 * a12) * id;
    inv.m[2][0] = c02 * id;
    inv.m[2][1] = (a01 * a20 - a00 * a21) * id;
    inv.m[2][2] = (a00 * a11 - a01 * a10) * id;
    return true;
}

inline bool invertAffine(const M34& a, M34& inv) {
    M3 lin{};
    if (!invertLinear(a, lin)) return false;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) inv.m[r][c] = lin.m[r][c];
    const V3 nt = lin.mul(a.trans()) * -1.0f;
    inv.m[0][3] = nt.x;
    inv.m[1][3] = nt.y;
    inv.m[2][3] = nt.z;
    return finiteM(inv);
}

inline float uniformScale(const M34& m) {
    const V3 c0{m.m[0][0], m.m[1][0], m.m[2][0]};
    const V3 c1{m.m[0][1], m.m[1][1], m.m[2][1]};
    const V3 c2{m.m[0][2], m.m[1][2], m.m[2][2]};
    const float det = std::fabs(dot(c0, cross(c1, c2)));
    return det > 1e-12f ? std::cbrt(det) : 1.0f;
}

enum ColFlags : std::uint8_t {
    kColTorso = 1 << 0,
    kColLimb  = 1 << 1,
    kColLeg   = 1 << 2,
    kColArm   = 1 << 3,
    kColMount = 1 << 4,
};

struct Capsule {
    V3 a, b;
    float r = 0.0f;
    std::uint8_t flags = 0;
};

inline int MountColliders(const V3& tail, const V3& pelvis, const V3& spine3, const V3& femurL, const V3& femurR,
                          const V3& saddle, Capsule* out) {
    const V3 along = spine3 - pelvis;
    const float l = std::sqrt(along.x * along.x + along.y * along.y + along.z * along.z);
    if (!(l > 5.0f) || !(l < 200.0f)) return 0;
    const float s = std::min(std::max(l / 44.5f, 0.6f), 1.8f);
    const V3 fwd = along * (1.0f / l);
    V3 right = femurR - femurL;
    right = right - fwd * (right.x * fwd.x + right.y * fwd.y + right.z * fwd.z);
    const float rl = std::sqrt(right.x * right.x + right.y * right.y + right.z * right.z);
    if (!(rl > 1.0f)) return 0;
    right = right * (1.0f / rl);
    const V3 up{right.y * fwd.z - right.z * fwd.y, right.z * fwd.x - right.x * fwd.z, right.x * fwd.y - right.y * fwd.x};
    const std::uint8_t kFlags = kColLeg | kColMount;
    int n = 0;
    for (int k = -1; k <= 1; ++k) {
        const V3 o = right * (12.0f * s * float(k));
        out[n++] = {tail + o, spine3 + o, 14.0f * s, kFlags};
    }
    const V3 cantle = saddle + fwd * (-22.0f * s) + up * (-6.0f * s);
    out[n++] = {cantle - right * (13.0f * s), cantle + right * (13.0f * s), 8.0f * s, kFlags};
    return n;
}

struct Plane {
    V3 p;
    V3 n;
    float rad = 1e6f;
};

struct OuterGearBox {
    V3 c;
    V3 ax[3];
    V3 half;
    bool isBackpack = false;
    std::uint32_t tag = 0;
};
constexpr std::uint32_t kMaxHipGear = 12;

struct BoneSkin4 {
    std::uint16_t bone[4] = {0, 0, 0, 0};
    float w[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

constexpr std::uint32_t kMaxOuterGear = 16;

}
