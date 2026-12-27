// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "armour_draw.h"
#include "cloth_mesh.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_map>
#include <utility>
#include <vector>

namespace dc::subdivide {
constexpr std::uint32_t kMaxVerts = 24000;
constexpr std::uint32_t kMaxTris = 40000;
constexpr float kMinAvgEdge = 1.2f;

struct BufferLayout {
    static constexpr std::uint32_t kNo = ~0u;
    std::uint32_t stride = 0;
    std::uint32_t uv = kNo;
    std::uint32_t uv2 = kNo;
    std::uint32_t normal = kNo;
    std::uint32_t tangent = kNo;
    std::uint32_t color = kNo;
    std::uint32_t skin = kNo;
    std::uint32_t eye = kNo;
    bool posFloat = true;
    bool posHasW = false;
};

struct RuntimeResult {
    int passes = 0;
    std::uint32_t origVerts = 0;
    std::uint32_t newVerts = 0;
    std::uint32_t origTris = 0;
    std::uint32_t newTris = 0;
    std::vector<std::uint32_t> patches;
};

inline float UnpackSNorm8(std::uint8_t b) {
    return float(b) / 127.5f - 1.0f;
}

inline std::uint8_t PackSNorm8(float v) {
    const float c = std::clamp(v, -1.0f, 1.0f);
    return std::uint8_t(std::lround((c * 0.5f + 0.5f) * 255.0f));
}

inline std::uint64_t EdgeKey(std::uint32_t a, std::uint32_t b) {
    if (a > b) std::swap(a, b);
    return (std::uint64_t(a) << 32) | std::uint64_t(b);
}

inline V3 ReadBufPos(const std::uint8_t* p, bool posFloat) {
    if (posFloat) {
        float xyz[3];
        std::memcpy(xyz, p, 12);
        return {xyz[0], xyz[1], xyz[2]};
    }
    std::uint16_t h[3];
    std::memcpy(h, p, 6);
    return {cut::fromHalf(h[0]), cut::fromHalf(h[1]), cut::fromHalf(h[2])};
}

inline void WriteBufPos(std::uint8_t* p, const V3& v, bool posFloat) {
    if (posFloat) {
        const float xyz[3] = {v.x, v.y, v.z};
        std::memcpy(p, xyz, 12);
    } else {
        const std::uint16_t h[3] = {cut::toHalf(v.x), cut::toHalf(v.y), cut::toHalf(v.z)};
        std::memcpy(p, h, 6);
    }
}

inline BoneSkin4 BlendSkin4(const BoneSkin4& a, const BoneSkin4& b) {
    std::uint16_t bones[8]{};
    float weights[8]{};
    int n = 0;
    float totalIn = 0.0f;
    for (int side = 0; side < 2; ++side) {
        const BoneSkin4& s = side ? b : a;
        for (int k = 0; k < 4; ++k) {
            const float w = s.w[k] * 0.5f;
            if (!(w > 1e-6f)) continue;
            totalIn += w;
            int j = 0;
            while (j < n && bones[j] != s.bone[k]) ++j;
            if (j == n) {
                bones[n] = s.bone[k];
                weights[n++] = 0.0f;
            }
            weights[j] += w;
        }
    }
    BoneSkin4 out{};
    if (n == 0 || !(totalIn > 0.0f)) return out;
    const int keep = std::min(n, 4);
    float keptSum = 0.0f;
    for (int i = 0; i < keep; ++i) {
        int best = i;
        for (int j = i + 1; j < n; ++j) {
            if (weights[j] > weights[best]) best = j;
        }
        std::swap(weights[i], weights[best]);
        std::swap(bones[i], bones[best]);
        keptSum += weights[i];
    }
    const float inv = keptSum > 0.0f ? (1.0f / keptSum) : 0.0f;
    for (int i = 0; i < keep; ++i) {
        out.bone[i] = bones[i];
        out.w[i] = weights[i] * inv;
    }
    return out;
}

inline std::vector<V3> ComputeWeldedNormals(const std::vector<V3>& pos, const std::vector<std::uint32_t>& tris) {
    struct PosKey {
        std::int64_t x, y, z;
        bool operator==(const PosKey& o) const = default;
    };
    struct PosKeyHash {
        std::size_t operator()(const PosKey& k) const noexcept {
            std::uint64_t h = std::uint64_t(k.x) * 73856093ull;
            h ^= std::uint64_t(k.y) * 19349663ull;
            h ^= std::uint64_t(k.z) * 83492791ull;
            h ^= h >> 33;
            h *= 0xff51afd7ed558ccdull;
            h ^= h >> 33;
            return std::size_t(h);
        }
    };

    const std::size_t n = pos.size();
    std::vector<std::uint32_t> groupOf(n, 0);
    std::vector<V3> groupNorm;
    std::unordered_map<PosKey, std::uint32_t, PosKeyHash> map;
    map.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const V3& p = pos[i];
        const PosKey key{
            std::int64_t(std::llround(double(p.x) * 1000.0)),
            std::int64_t(std::llround(double(p.y) * 1000.0)),
            std::int64_t(std::llround(double(p.z) * 1000.0))
        };
        auto [it, fresh] = map.try_emplace(key, std::uint32_t(groupNorm.size()));
        if (fresh) groupNorm.emplace_back(V3{});
        groupOf[i] = it->second;
    }

    for (std::size_t t = 0; t + 2 < tris.size(); t += 3) {
        const std::uint32_t a = tris[t], b = tris[t + 1], c = tris[t + 2];
        if (a >= n || b >= n || c >= n) continue;
        const V3 fn = cross(pos[b] - pos[a], pos[c] - pos[a]);
        if (!finite(fn)) continue;
        groupNorm[groupOf[a]] += fn;
        groupNorm[groupOf[b]] += fn;
        groupNorm[groupOf[c]] += fn;
    }

    for (V3& gn : groupNorm) {
        const float l2 = len2(gn);
        gn = (l2 > 1e-8f) ? (gn * (1.0f / std::sqrt(l2))) : V3{};
    }

    std::vector<V3> out(n);
    for (std::size_t i = 0; i < n; ++i) out[i] = groupNorm[groupOf[i]];
    return out;
}

inline V3 CurvedMidpoint(const V3& pa, const V3& pb, const V3& na, const V3& nb) {
    const V3 m = (pa + pb) * 0.5f;
    const float e2 = len2(pb - pa);
    if (e2 > 0.25f && len2(na) > 0.5f && len2(nb) > 0.5f && dot(na, nb) > 0.5f) {
        const V3 qa = m - na * dot(m - pa, na);
        const V3 qb = m - nb * dot(m - pb, nb);
        V3 delta = ((qa + qb) * 0.5f - m) * 0.40f;
        const float lim = 0.10f * std::sqrt(e2);
        const float dl = len(delta);
        if (dl > lim && dl > 1e-6f) delta *= lim / dl;
        const V3 res = m + delta;
        if (finite(res)) return res;
    }
    return m;
}

inline void BlendVertex(std::uint8_t* out, const std::uint8_t* a, const std::uint8_t* b,
                        const V3& posSkin, const V3& nSkin, const V3& tSkin, bool mirrored,
                        const BufferLayout& l) {
    std::memcpy(out, a, l.stride);
    WriteBufPos(out, posSkin, l.posFloat);

    auto blendHalf2 = [&](std::uint32_t off) {
        std::uint16_t ha[2], hb[2], hr[2];
        std::memcpy(ha, a + off, 4);
        std::memcpy(hb, b + off, 4);
        hr[0] = cut::toHalf(0.5f * (cut::fromHalf(ha[0]) + cut::fromHalf(hb[0])));
        hr[1] = cut::toHalf(0.5f * (cut::fromHalf(ha[1]) + cut::fromHalf(hb[1])));
        std::memcpy(out + off, hr, 4);
    };
    if (l.uv != BufferLayout::kNo) blendHalf2(l.uv);
    if (l.uv2 != BufferLayout::kNo) blendHalf2(l.uv2);
    if (l.color != BufferLayout::kNo) {
        for (std::uint32_t k = 0; k < 4; ++k) {
            out[l.color + k] = std::uint8_t((std::uint32_t(a[l.color + k]) + std::uint32_t(b[l.color + k]) + 1u) >> 1);
        }
    }
    if (l.eye != BufferLayout::kNo) {
        float ea = 0.0f, eb = 0.0f;
        std::memcpy(&ea, a + l.eye, 4);
        std::memcpy(&eb, b + l.eye, 4);
        const float er = 0.5f * (ea + eb);
        std::memcpy(out + l.eye, &er, 4);
    }
    if (l.normal != BufferLayout::kNo) {
        out[l.normal + 0] = PackSNorm8(nSkin.x);
        out[l.normal + 1] = PackSNorm8(nSkin.y);
        out[l.normal + 2] = PackSNorm8(nSkin.z);
    }
    if (l.tangent != BufferLayout::kNo) {
        const V3 tOrth = unitOr(tSkin - nSkin * dot(tSkin, nSkin), unitOr(tSkin, {1.0f, 0.0f, 0.0f}));
        const V3 bi = unitOr(cross(nSkin, tOrth), {0.0f, 0.0f, 1.0f}) * (mirrored ? -1.0f : 1.0f);
        out[l.tangent + 0] = PackSNorm8(tOrth.x);
        out[l.tangent + 1] = PackSNorm8(tOrth.y);
        out[l.tangent + 2] = PackSNorm8(tOrth.z);
        out[l.tangent + 3] = PackSNorm8(bi.z);
        if (l.normal != BufferLayout::kNo) {
            out[l.normal + 3] = PackSNorm8(bi.y);
        }
        if (l.posFloat && l.posHasW) {
            const float bx = bi.x;
            std::memcpy(out + 12, &bx, 4);
        }
    }
    if (l.skin != BufferLayout::kNo) {
        std::uint8_t bones[8]{};
        float weights[8]{};
        int n = 0;
        float sum = 0.0f;
        for (int side = 0; side < 2; ++side) {
            const std::uint8_t* sp = (side ? b : a) + l.skin;
            std::uint16_t hw[4];
            std::memcpy(hw, sp, 8);
            const std::uint8_t* bi = sp + 8;
            for (int k = 0; k < 4; ++k) {
                const float w = cut::fromHalf(hw[k]) * 0.5f;
                if (!(w > 1e-6f)) continue;
                int j = 0;
                while (j < n && bones[j] != bi[k]) ++j;
                if (j == n) {
                    bones[n] = bi[k];
                    weights[n++] = 0.0f;
                }
                weights[j] += w;
                sum += w;
            }
        }
        const int keep = std::min(n, 4);
        float kept = 0.0f;
        for (int i = 0; i < keep; ++i) {
            int best = i;
            for (int j = i + 1; j < n; ++j) {
                if (weights[j] > weights[best]) best = j;
            }
            std::swap(weights[i], weights[best]);
            std::swap(bones[i], bones[best]);
            kept += weights[i];
        }
        const float targetSum = sum > 0.0f ? sum : 1.0f;
        std::uint16_t hwOut[4]{};
        std::uint8_t biOut[4]{};
        for (int k = 0; k < keep; ++k) {
            hwOut[k] = kept > 0.0f ? cut::toHalf(weights[k] * (targetSum / kept)) : std::uint16_t(0);
            biOut[k] = bones[k];
        }
        std::memcpy(out + l.skin, hwOut, 8);
        std::memcpy(out + l.skin + 8, biOut, 4);
    }
}

inline bool SubdivideRuntimeShape(int level, int maxPasses, const BufferLayout& lay,
                                  std::vector<std::uint8_t>& cpuBytes,
                                  std::vector<std::uint8_t>& vertDrivePal,
                                  std::vector<std::vector<std::uint16_t>>& partIndices,
                                  std::size_t patchTriCount,
                                  ShapeMeshInput& smi,
                                  std::vector<std::uint8_t>& mirrored,
                                  const M34& skinToRef,
                                  RuntimeResult& res) {
    res = RuntimeResult{};
    const int want = std::clamp(level, 0, std::max(0, maxPasses));
    if (want <= 0 || partIndices.empty() || smi.skinPos.empty() || lay.stride < 12) return false;
    const std::size_t n0 = smi.skinPos.size();
    if (smi.pos.size() != n0 || cpuBytes.size() < n0 * lay.stride) return false;

    res.origVerts = std::uint32_t(n0);
    std::size_t origTriSum = 0;
    for (const auto& p : partIndices) origTriSum += p.size() / 3;
    res.origTris = std::uint32_t(origTriSum);
    if (origTriSum == 0) return false;

    std::size_t curPatchTris = patchTriCount;
    std::vector<std::uint32_t> allTris;
    std::unordered_map<std::uint64_t, std::uint32_t> edgeMid;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> newEdges;

    for (int pass = 0; pass < want; ++pass) {
        const std::uint32_t curVerts = std::uint32_t(smi.skinPos.size());
        std::size_t curTris = 0;
        bool partTooBig = false;
        double edgeLenSum = 0.0;
        std::size_t edgeCount = 0;

        for (const auto& p : partIndices) {
            const std::size_t pt = p.size() / 3;
            curTris += pt;
            if (pt * 4 > 65534) partTooBig = true;
            for (std::size_t t = 0; t < pt; ++t) {
                const std::uint32_t i0 = p[t * 3 + 0];
                const std::uint32_t i1 = p[t * 3 + 1];
                const std::uint32_t i2 = p[t * 3 + 2];
                if (i0 < curVerts && i1 < curVerts && i2 < curVerts) {
                    edgeLenSum += len(smi.pos[i1] - smi.pos[i0]);
                    edgeLenSum += len(smi.pos[i2] - smi.pos[i1]);
                    edgeLenSum += len(smi.pos[i0] - smi.pos[i2]);
                    edgeCount += 3;
                }
            }
        }
        if (edgeCount == 0 || (edgeLenSum / double(edgeCount)) < double(kMinAvgEdge)) break;
        if (partTooBig || curTris * 4 > kMaxTris) break;

        allTris.clear();
        allTris.reserve(curTris * 3);
        edgeMid.clear();
        edgeMid.reserve(curTris * 2);
        newEdges.clear();
        newEdges.reserve(curTris * 2);

        for (const auto& p : partIndices) {
            const std::size_t pt = p.size() / 3;
            for (std::size_t t = 0; t < pt; ++t) {
                const std::uint32_t i0 = p[t * 3 + 0];
                const std::uint32_t i1 = p[t * 3 + 1];
                const std::uint32_t i2 = p[t * 3 + 2];
                if (i0 >= curVerts || i1 >= curVerts || i2 >= curVerts) continue;
                allTris.push_back(i0);
                allTris.push_back(i1);
                allTris.push_back(i2);
                const std::uint32_t edges[3][2] = {{i0, i1}, {i1, i2}, {i2, i0}};
                for (const auto& e : edges) {
                    const std::uint64_t key = EdgeKey(e[0], e[1]);
                    if (edgeMid.try_emplace(key, curVerts + std::uint32_t(newEdges.size())).second) {
                        newEdges.emplace_back(std::min(e[0], e[1]), std::max(e[0], e[1]));
                    }
                }
            }
        }
        const std::size_t nextVerts = std::size_t(curVerts) + newEdges.size();
        if (newEdges.empty() || nextVerts > kMaxVerts || nextVerts > 65534) break;

        const std::vector<V3> weldedN = ComputeWeldedNormals(smi.skinPos, allTris);
        const bool hasNorm = smi.normal.size() == curVerts;
        const bool hasTan = smi.tangent.size() == curVerts;
        const bool hasAnchor = smi.anchorWeight.size() == curVerts;
        const bool hasSkin = smi.skin.size() == curVerts;
        const bool hasHood = smi.hood.size() == curVerts;
        const bool hasCowl = smi.cowl.size() == curVerts;
        const bool hasMir = mirrored.size() == curVerts;

        cpuBytes.resize(nextVerts * lay.stride);
        vertDrivePal.resize(nextVerts, 0xFFu);
        smi.skinPos.resize(nextVerts);
        smi.pos.resize(nextVerts);
        if (hasNorm) smi.normal.resize(nextVerts);
        if (hasTan) smi.tangent.resize(nextVerts);
        if (hasAnchor) smi.anchorWeight.resize(nextVerts, 0.0f);
        if (hasSkin) smi.skin.resize(nextVerts);
        if (hasHood) smi.hood.resize(nextVerts, 0.0f);
        if (hasCowl) smi.cowl.resize(nextVerts, 0.0f);
        if (hasMir) mirrored.resize(nextVerts, 0);

        for (std::size_t k = 0; k < newEdges.size(); ++k) {
            const std::uint32_t a = newEdges[k].first;
            const std::uint32_t b = newEdges[k].second;
            const std::uint32_t m = curVerts + std::uint32_t(k);

            const V3 pSkin = CurvedMidpoint(smi.skinPos[a], smi.skinPos[b], weldedN[a], weldedN[b]);
            smi.skinPos[m] = pSkin;
            smi.pos[m] = skinToRef.point(pSkin);

            const std::uint8_t* va = cpuBytes.data() + std::size_t(a) * lay.stride;
            const std::uint8_t* vb = cpuBytes.data() + std::size_t(b) * lay.stride;

            V3 nSkin{0.0f, -1.0f, 0.0f};
            if (lay.normal != BufferLayout::kNo) {
                const V3 na{UnpackSNorm8(va[lay.normal + 0]), UnpackSNorm8(va[lay.normal + 1]), UnpackSNorm8(va[lay.normal + 2])};
                const V3 nb{UnpackSNorm8(vb[lay.normal + 0]), UnpackSNorm8(vb[lay.normal + 1]), UnpackSNorm8(vb[lay.normal + 2])};
                nSkin = unitOr(na + nb, unitOr(na, {0.0f, -1.0f, 0.0f}));
            } else if (hasNorm) {
                nSkin = unitOr(smi.normal[a] + smi.normal[b], {0.0f, -1.0f, 0.0f});
            }
            V3 tSkin{1.0f, 0.0f, 0.0f};
            if (lay.tangent != BufferLayout::kNo) {
                const V3 ta{UnpackSNorm8(va[lay.tangent + 0]), UnpackSNorm8(va[lay.tangent + 1]), UnpackSNorm8(va[lay.tangent + 2])};
                const V3 tb{UnpackSNorm8(vb[lay.tangent + 0]), UnpackSNorm8(vb[lay.tangent + 1]), UnpackSNorm8(vb[lay.tangent + 2])};
                tSkin = unitOr(ta + tb, unitOr(ta, {1.0f, 0.0f, 0.0f}));
            } else if (hasTan) {
                tSkin = unitOr(smi.tangent[a] + smi.tangent[b], {1.0f, 0.0f, 0.0f});
            }

            if (hasNorm) smi.normal[m] = (lay.normal != BufferLayout::kNo) ? unitOr(skinToRef.vec(nSkin), {0.0f, -1.0f, 0.0f}) : unitOr(smi.normal[a] + smi.normal[b], {0.0f, -1.0f, 0.0f});
            if (hasTan) smi.tangent[m] = (lay.tangent != BufferLayout::kNo) ? unitOr(skinToRef.vec(tSkin), {1.0f, 0.0f, 0.0f}) : unitOr(smi.tangent[a] + smi.tangent[b], {1.0f, 0.0f, 0.0f});
            if (hasAnchor) smi.anchorWeight[m] = 0.5f * (smi.anchorWeight[a] + smi.anchorWeight[b]);
            if (hasSkin) smi.skin[m] = BlendSkin4(smi.skin[a], smi.skin[b]);
            if (hasHood) smi.hood[m] = 0.5f * (smi.hood[a] + smi.hood[b]);
            if (hasCowl) smi.cowl[m] = 0.5f * (smi.cowl[a] + smi.cowl[b]);
            const bool mir = hasMir ? (mirrored[a] != 0) : false;
            if (hasMir) mirrored[m] = mir ? 1u : 0u;

            vertDrivePal[m] = (a < vertDrivePal.size() && vertDrivePal[a] != 0xFFu)
                                  ? vertDrivePal[a]
                                  : (b < vertDrivePal.size() ? vertDrivePal[b] : 0xFFu);

            BlendVertex(cpuBytes.data() + std::size_t(m) * lay.stride, va, vb, pSkin, nSkin, tSkin, mir, lay);
        }

        for (auto& p : partIndices) {
            const std::size_t pt = p.size() / 3;
            std::vector<std::uint16_t> next;
            next.reserve(pt * 12);
            for (std::size_t t = 0; t < pt; ++t) {
                const std::uint16_t i0 = p[t * 3 + 0];
                const std::uint16_t i1 = p[t * 3 + 1];
                const std::uint16_t i2 = p[t * 3 + 2];
                if (i0 >= curVerts || i1 >= curVerts || i2 >= curVerts) continue;
                const std::uint16_t m01 = std::uint16_t(edgeMid[EdgeKey(i0, i1)]);
                const std::uint16_t m12 = std::uint16_t(edgeMid[EdgeKey(i1, i2)]);
                const std::uint16_t m20 = std::uint16_t(edgeMid[EdgeKey(i2, i0)]);
                next.push_back(i0);  next.push_back(m01); next.push_back(m20);
                next.push_back(m01); next.push_back(i1);  next.push_back(m12);
                next.push_back(m20); next.push_back(m12); next.push_back(i2);
                next.push_back(m01); next.push_back(m12); next.push_back(m20);
            }
            p.swap(next);
        }

        curPatchTris *= 4;
        ++res.passes;
    }

    if (res.passes <= 0) return false;

    smi.indices.clear();
    res.patches.clear();
    std::size_t finalTriSum = 0;
    for (std::size_t pi = 0; pi < partIndices.size(); ++pi) {
        const auto& p = partIndices[pi];
        finalTriSum += p.size() / 3;
        if (pi == 0 && curPatchTris > 0 && curPatchTris * 3 <= p.size()) {
            const std::size_t mainEnd = p.size() - curPatchTris * 3;
            for (std::size_t i = 0; i < mainEnd; ++i) smi.indices.push_back(p[i]);
            for (std::size_t i = mainEnd; i < p.size(); ++i) res.patches.push_back(p[i]);
        } else {
            for (const std::uint16_t idx : p) smi.indices.push_back(idx);
        }
    }
    res.newVerts = std::uint32_t(smi.skinPos.size());
    res.newTris = std::uint32_t(finalTriSum);
    return true;
}

inline int SubdividePreviewShape(ShapeMeshInput& smi, std::vector<float>& uv,
                                 int level, int maxPasses, const M34& skinToRef) {
    const int want = std::clamp(level, 0, std::max(0, maxPasses));
    if (want <= 0 || smi.skinPos.empty() || smi.pos.size() != smi.skinPos.size() || smi.indices.size() < 3) return 0;

    int passes = 0;
    std::unordered_map<std::uint64_t, std::uint32_t> edgeMid;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> newEdges;

    for (int pass = 0; pass < want; ++pass) {
        const std::uint32_t curVerts = std::uint32_t(smi.skinPos.size());
        const std::size_t curTris = smi.indices.size() / 3;
        if (curTris == 0 || curTris * 4 > kMaxTris) break;

        double edgeLenSum = 0.0;
        std::size_t edgeCount = 0;
        for (std::size_t t = 0; t < curTris; ++t) {
            const std::uint32_t i0 = smi.indices[t * 3 + 0];
            const std::uint32_t i1 = smi.indices[t * 3 + 1];
            const std::uint32_t i2 = smi.indices[t * 3 + 2];
            if (i0 < curVerts && i1 < curVerts && i2 < curVerts) {
                edgeLenSum += len(smi.pos[i1] - smi.pos[i0]);
                edgeLenSum += len(smi.pos[i2] - smi.pos[i1]);
                edgeLenSum += len(smi.pos[i0] - smi.pos[i2]);
                edgeCount += 3;
            }
        }
        if (edgeCount == 0 || (edgeLenSum / double(edgeCount)) < double(kMinAvgEdge)) break;

        edgeMid.clear();
        edgeMid.reserve(curTris * 2);
        newEdges.clear();
        newEdges.reserve(curTris * 2);

        for (std::size_t t = 0; t < curTris; ++t) {
            const std::uint32_t i0 = smi.indices[t * 3 + 0];
            const std::uint32_t i1 = smi.indices[t * 3 + 1];
            const std::uint32_t i2 = smi.indices[t * 3 + 2];
            if (i0 >= curVerts || i1 >= curVerts || i2 >= curVerts) continue;
            const std::uint32_t edges[3][2] = {{i0, i1}, {i1, i2}, {i2, i0}};
            for (const auto& e : edges) {
                const std::uint64_t key = EdgeKey(e[0], e[1]);
                if (edgeMid.try_emplace(key, curVerts + std::uint32_t(newEdges.size())).second) {
                    newEdges.emplace_back(std::min(e[0], e[1]), std::max(e[0], e[1]));
                }
            }
        }
        const std::size_t nextVerts = std::size_t(curVerts) + newEdges.size();
        if (newEdges.empty() || nextVerts > kMaxVerts || nextVerts > 65534) break;

        const std::vector<V3> weldedN = ComputeWeldedNormals(smi.skinPos, smi.indices);
        const bool hasNorm = smi.normal.size() == curVerts;
        const bool hasTan = smi.tangent.size() == curVerts;
        const bool hasAnchor = smi.anchorWeight.size() == curVerts;
        const bool hasSkin = smi.skin.size() == curVerts;
        const bool hasHood = smi.hood.size() == curVerts;
        const bool hasCowl = smi.cowl.size() == curVerts;
        const bool hasUv = uv.size() == std::size_t(curVerts) * 2;

        smi.skinPos.resize(nextVerts);
        smi.pos.resize(nextVerts);
        if (hasNorm) smi.normal.resize(nextVerts);
        if (hasTan) smi.tangent.resize(nextVerts);
        if (hasAnchor) smi.anchorWeight.resize(nextVerts, 0.0f);
        if (hasSkin) smi.skin.resize(nextVerts);
        if (hasHood) smi.hood.resize(nextVerts, 0.0f);
        if (hasCowl) smi.cowl.resize(nextVerts, 0.0f);
        if (hasUv) uv.resize(nextVerts * 2, 0.0f);

        for (std::size_t k = 0; k < newEdges.size(); ++k) {
            const std::uint32_t a = newEdges[k].first;
            const std::uint32_t b = newEdges[k].second;
            const std::uint32_t m = curVerts + std::uint32_t(k);

            const V3 pSkin = CurvedMidpoint(smi.skinPos[a], smi.skinPos[b], weldedN[a], weldedN[b]);
            smi.skinPos[m] = pSkin;
            smi.pos[m] = skinToRef.point(pSkin);
            if (hasNorm) smi.normal[m] = unitOr(smi.normal[a] + smi.normal[b], {0.0f, -1.0f, 0.0f});
            if (hasTan) smi.tangent[m] = unitOr(smi.tangent[a] + smi.tangent[b], {1.0f, 0.0f, 0.0f});
            if (hasAnchor) smi.anchorWeight[m] = 0.5f * (smi.anchorWeight[a] + smi.anchorWeight[b]);
            if (hasSkin) smi.skin[m] = BlendSkin4(smi.skin[a], smi.skin[b]);
            if (hasHood) smi.hood[m] = 0.5f * (smi.hood[a] + smi.hood[b]);
            if (hasCowl) smi.cowl[m] = 0.5f * (smi.cowl[a] + smi.cowl[b]);
            if (hasUv) {
                uv[std::size_t(m) * 2 + 0] = 0.5f * (uv[std::size_t(a) * 2 + 0] + uv[std::size_t(b) * 2 + 0]);
                uv[std::size_t(m) * 2 + 1] = 0.5f * (uv[std::size_t(a) * 2 + 1] + uv[std::size_t(b) * 2 + 1]);
            }
        }

        std::vector<std::uint32_t> nextIdx;
        nextIdx.reserve(curTris * 12);
        for (std::size_t t = 0; t < curTris; ++t) {
            const std::uint32_t i0 = smi.indices[t * 3 + 0];
            const std::uint32_t i1 = smi.indices[t * 3 + 1];
            const std::uint32_t i2 = smi.indices[t * 3 + 2];
            if (i0 >= curVerts || i1 >= curVerts || i2 >= curVerts) continue;
            const std::uint32_t m01 = edgeMid[EdgeKey(i0, i1)];
            const std::uint32_t m12 = edgeMid[EdgeKey(i1, i2)];
            const std::uint32_t m20 = edgeMid[EdgeKey(i2, i0)];
            nextIdx.push_back(i0);  nextIdx.push_back(m01); nextIdx.push_back(m20);
            nextIdx.push_back(m01); nextIdx.push_back(i1);  nextIdx.push_back(m12);
            nextIdx.push_back(m20); nextIdx.push_back(m12); nextIdx.push_back(i2);
            nextIdx.push_back(m01); nextIdx.push_back(m12); nextIdx.push_back(m20);
        }
        smi.indices.swap(nextIdx);
        ++passes;
    }
    return passes;
}

}
