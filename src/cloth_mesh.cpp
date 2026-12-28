// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "cloth_mesh.h"
#include "fur_shell.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace dc {
namespace {
void buildField(ClothMesh& mesh,const std::vector<V3>& rest,const std::vector<std::uint8_t>& skip) {
    std::unordered_map<std::uint64_t,unsigned> grid;
    std::vector<float> mass;
    mesh.field.resize(rest.size());
    for (size_t i=0;i<rest.size();++i) {
        auto& v=mesh.field[i];
        v.rest=rest[i];
        const auto p=rest[i]/7.f;
        if (!(len2(p)<1e8f)) { mesh.field.clear(); return; }
        const int x=int(std::floor(p.x)),y=int(std::floor(p.y)),z=int(std::floor(p.z));
        const float a=p.x-x,b=p.y-y,c=p.z-z;
        for (unsigned k=0;k<8;++k) {
            const auto key=(std::uint64_t(x+32768+(k&1))<<32) |
                (std::uint64_t(y+32768+((k>>1)&1))<<16) | (z+32768+(k>>2));
            auto [it,fresh]=grid.emplace(key,unsigned(grid.size()));
            if (fresh) mass.push_back(0.f);
            v.node[k]=it->second;
            v.weight[k]=(k&1?a:1-a)*(k&2?b:1-b)*(k&4?c:1-c);
            if (!skip.empty() && skip[i]) v.weight[k]=0;
            mass[it->second]+=v.weight[k];
        }
    }
    mesh.fieldNodes=unsigned(mass.size());
    for (auto& v:mesh.field) for (int k=0;k<8;++k)
        v.deposit[k]=v.weight[k]/std::max(1.e-8f,mass[v.node[k]]);
}

inline float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }
inline float smoothstep(float a, float b, float x) {
    const float t = clamp01((x - a) / std::max(b - a, 1e-6f));
    return t * t * (3.0f - 2.0f * t);
}

struct CellKey {
    std::int32_t x, y, z;
    bool operator==(const CellKey& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct CellKeyHash {
    std::size_t operator()(const CellKey& k) const noexcept {
        std::uint64_t h = std::uint64_t(std::uint32_t(k.x)) * 73856093ull;
        h ^= std::uint64_t(std::uint32_t(k.y)) * 19349663ull;
        h ^= std::uint64_t(std::uint32_t(k.z)) * 83492791ull;
        return std::size_t(h);
    }
};

V3 closestPointOnTri(const V3& p, const V3& a, const V3& b, const V3& c, float& w0, float& w1, float& w2) {
    const V3 ab = b - a, ac = c - a, ap = p - a;
    const float d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) { w0 = 1; w1 = 0; w2 = 0; return a; }

    const V3 bp = p - b;
    const float d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) { w0 = 0; w1 = 1; w2 = 0; return b; }

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / std::max(d1 - d3, 1e-12f);
        w0 = 1.0f - v; w1 = v; w2 = 0.0f;
        return a + ab * v;
    }

    const V3 cp = p - c;
    const float d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) { w0 = 0; w1 = 0; w2 = 1; return c; }

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / std::max(d2 - d6, 1e-12f);
        w0 = 1.0f - w; w1 = 0.0f; w2 = w;
        return a + ac * w;
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float w = (d4 - d3) / std::max((d4 - d3) + (d5 - d6), 1e-12f);
        w0 = 0.0f; w1 = 1.0f - w; w2 = w;
        return b + (c - b) * w;
    }

    const float denom = 1.0f / std::max(va + vb + vc, 1e-12f);
    const float v = vb * denom;
    const float w = vc * denom;
    w0 = 1.0f - v - w;
    w1 = v;
    w2 = w;
    return a + ab * v + ac * w;
}

inline std::uint64_t edgeKey(std::uint32_t a, std::uint32_t b) {
    if (a > b) std::swap(a, b);
    return (std::uint64_t(a) << 32) | std::uint64_t(b);
}

void computeSmoothNormals(const std::vector<V3>& pos, const std::vector<std::uint32_t>& tris, std::vector<V3>& out) {
    out.assign(pos.size(), V3{0, 0, 0});
    for (std::size_t t = 0; t + 2 < tris.size(); t += 3) {
        const std::uint32_t i0 = tris[t], i1 = tris[t + 1], i2 = tris[t + 2];
        if (i0 >= pos.size() || i1 >= pos.size() || i2 >= pos.size()) continue;
        const V3 fn = cross(pos[i1] - pos[i0], pos[i2] - pos[i0]);
        out[i0] += fn;
        out[i1] += fn;
        out[i2] += fn;
    }
    for (auto& n : out) n = unitOr(n, V3{0.0f, -1.0f, 0.0f});
}

struct TriGrid {
    float cell = 4.0f;
    std::unordered_map<CellKey, std::vector<std::uint32_t>, CellKeyHash> buckets;
    const std::vector<V3>* pos = nullptr;
    const std::vector<std::uint32_t>* tris = nullptr;
    int cellLo[3] = {0, 0, 0}, cellHi[3] = {-1, -1, -1};

    std::vector<std::uint32_t> first, held;
    std::vector<V3> lows, highs;
    int size[3] = {0, 0, 0};

    void build(const std::vector<V3>& p, const std::vector<std::uint32_t>& t, float cellSize, const std::vector<std::uint8_t>* leaveOut = nullptr) {
        pos = &p;
        tris = &t;
        cell = std::max(cellSize, 0.5f);
        buckets.clear();
        first.clear();
        held.clear();
        cellLo[0] = cellLo[1] = cellLo[2] = 0;
        cellHi[0] = cellHi[1] = cellHi[2] = -1;
        bool any = false;
        const float inv = 1.0f / cell;
        const std::uint32_t nt = std::uint32_t(t.size() / 3);
        for (std::uint32_t ti = 0; ti < nt; ++ti) {
            if (leaveOut && ((*leaveOut)[t[ti * 3]] || (*leaveOut)[t[ti * 3 + 1]] || (*leaveOut)[t[ti * 3 + 2]])) continue;
            const V3& a = p[t[ti * 3]];
            const V3& b = p[t[ti * 3 + 1]];
            const V3& c = p[t[ti * 3 + 2]];
            const V3 lo = vmin(a, vmin(b, c));
            const V3 hi = vmax(a, vmax(b, c));
            const int x0 = int(std::floor(lo.x * inv)), x1 = int(std::floor(hi.x * inv));
            const int y0 = int(std::floor(lo.y * inv)), y1 = int(std::floor(hi.y * inv));
            const int z0 = int(std::floor(lo.z * inv)), z1 = int(std::floor(hi.z * inv));
            for (int x = x0; x <= x1; ++x)
                for (int y = y0; y <= y1; ++y)
                    for (int z = z0; z <= z1; ++z)
                        buckets[{x, y, z}].push_back(ti);
            const int c0[3] = {x0, y0, z0}, c1[3] = {x1, y1, z1};
            for (int k = 0; k < 3; ++k) {
                cellLo[k] = any ? std::min(cellLo[k], c0[k]) : c0[k];
                cellHi[k] = any ? std::max(cellHi[k], c1[k]) : c1[k];
            }
            any = true;
        }
        if (!any) return;
        double cells = 1;
        for (int k = 0; k < 3; ++k) {
            const double wide = double(cellHi[k]) - double(cellLo[k]) + 1.0;
            cells *= wide;
            size[k] = wide < 4096.0 ? int(wide) : 0;
        }
        if (!size[0] || !size[1] || !size[2] || cells > 400000.0) return;
        first.assign(std::size_t(cells) + 1, 0);
        for (const auto& [key, list] : buckets) first[number(key.x, key.y, key.z) + 1] = std::uint32_t(list.size());
        for (std::size_t c = 1; c < first.size(); ++c) first[c] += first[c - 1];
        held.resize(first.back());
        for (const auto& [key, list] : buckets) std::copy(list.begin(), list.end(), held.begin() + first[number(key.x, key.y, key.z)]);
        lows.resize(nt);
        highs.resize(nt);
        for (std::uint32_t ti = 0; ti < nt; ++ti) {
            const V3 &a = p[t[ti * 3]], &b = p[t[ti * 3 + 1]], &c = p[t[ti * 3 + 2]];
            lows[ti] = vmin(a, vmin(b, c));
            highs[ti] = vmax(a, vmax(b, c));
        }
    }
    std::size_t number(int x, int y, int z) const {
        return (std::size_t(x - cellLo[0]) * std::size_t(size[1]) + std::size_t(y - cellLo[1])) * std::size_t(size[2]) + std::size_t(z - cellLo[2]);
    }

    bool nearCells(const V3& q, const int (&at)[3], std::uint32_t& bestTri, float& bw0, float& bw1, float& bw2, V3& bestPt) const {
        const float inv = 1.0f / cell, sure = cell * cell * 0.999f;
        const auto room = [](float d) { return d * 1.0001f + 1e-5f; };
        const auto span = [](float v, float lo, float hi) { return v < lo ? lo - v : v > hi ? v - hi : 0.0f; };
        float bestD2 = 1e30f;
        const auto place = [&](std::uint32_t ti) {
            const int x = std::max(int(std::floor(lows[ti].x * inv)), at[0] - 1), y = std::max(int(std::floor(lows[ti].y * inv)), at[1] - 1);
            const int z = std::max(int(std::floor(lows[ti].z * inv)), at[2] - 1);
            return ((x - at[0] + 1) * 3 + (y - at[1] + 1)) * 3 + (z - at[2] + 1);
        };

        static constexpr int order[27] = {13, 4, 10, 12, 14, 16, 22, 1, 3, 5, 7, 9, 11, 15, 17, 19, 21, 23, 25, 0, 2, 6, 8, 18, 20, 24, 26};
        for (const int o : order) {
            const int c[3] = {at[0] + o / 9 - 1, at[1] + o / 3 % 3 - 1, at[2] + o % 3 - 1};
            if (c[0] < cellLo[0] || c[0] > cellHi[0] || c[1] < cellLo[1] || c[1] > cellHi[1] || c[2] < cellLo[2] || c[2] > cellHi[2]) continue;
            const auto n = number(c[0], c[1], c[2]);
            if (first[n] == first[n + 1]) continue;

            if (bestD2 < sure) {
                const float x = span(q.x, float(c[0]) * cell, float(c[0] + 1) * cell), y = span(q.y, float(c[1]) * cell, float(c[1] + 1) * cell);
                const float z = span(q.z, float(c[2]) * cell, float(c[2] + 1) * cell);
                if (x * x + y * y + z * z > room(bestD2)) continue;
            }
            for (auto i = first[n]; i < first[n + 1]; ++i) {
                const std::uint32_t ti = held[i];
                const float x = span(q.x, lows[ti].x, highs[ti].x), y = span(q.y, lows[ti].y, highs[ti].y), z = span(q.z, lows[ti].z, highs[ti].z);
                if (x * x + y * y + z * z > room(bestD2)) continue;
                float w0, w1, w2;
                const V3 pt = closestPointOnTri(q, (*pos)[(*tris)[ti * 3]], (*pos)[(*tris)[ti * 3 + 1]], (*pos)[(*tris)[ti * 3 + 2]], w0, w1, w2);
                const float d2 = len2(q - pt);
                if (!(d2 < bestD2)) {
                    if (d2 != bestD2 || ti == bestTri || d2 >= 1e30f) continue;
                    const int mine = place(ti), other = place(bestTri);
                    if (mine > other || (mine == other && ti > bestTri)) continue;
                }
                bestD2 = d2;
                bestTri = ti;
                bw0 = w0; bw1 = w1; bw2 = w2;
                bestPt = pt;
            }
        }
        return bestD2 < 1e30f;
    }

    bool findNearest(const V3& q, std::uint32_t& bestTri, float& bw0, float& bw1, float& bw2, V3& bestPt) const {
        if (!pos || !tris || tris->empty()) return false;
        const float inv = 1.0f / cell;
        const int cx = int(std::floor(q.x * inv));
        const int cy = int(std::floor(q.y * inv));
        const int cz = int(std::floor(q.z * inv));
        if (!first.empty() && finite(q) && nearCells(q, {cx, cy, cz}, bestTri, bw0, bw1, bw2, bestPt)) return true;
        float bestD2 = 1e30f;
        bool found = false;

        for (int rad = 1; rad <= 2 && !found; ++rad) {
            for (int dx = -rad; dx <= rad; ++dx)
                for (int dy = -rad; dy <= rad; ++dy)
                    for (int dz = -rad; dz <= rad; ++dz) {
                        auto it = buckets.find({cx + dx, cy + dy, cz + dz});
                        if (it == buckets.end()) continue;
                        for (std::uint32_t ti : it->second) {
                            const V3& a = (*pos)[(*tris)[ti * 3]];
                            const V3& b = (*pos)[(*tris)[ti * 3 + 1]];
                            const V3& c = (*pos)[(*tris)[ti * 3 + 2]];
                            float w0, w1, w2;
                            const V3 pt = closestPointOnTri(q, a, b, c, w0, w1, w2);
                            const float d2 = len2(q - pt);
                            if (d2 < bestD2) {
                                bestD2 = d2;
                                bestTri = ti;
                                bw0 = w0; bw1 = w1; bw2 = w2;
                                bestPt = pt;
                                found = true;
                            }
                        }
                    }
        }
        if (!found) {
            const std::uint32_t nt = std::uint32_t(tris->size() / 3);
            auto consider = [&](std::uint32_t ti) {
                const V3& a = (*pos)[(*tris)[ti * 3]];
                const V3& b = (*pos)[(*tris)[ti * 3 + 1]];
                const V3& c = (*pos)[(*tris)[ti * 3 + 2]];
                float w0, w1, w2;
                const V3 pt = closestPointOnTri(q, a, b, c, w0, w1, w2);
                const float d2 = len2(q - pt);
                if (d2 < bestD2 || (d2 == bestD2 && found && ti < bestTri)) {
                    bestD2 = d2;
                    bestTri = ti;
                    bw0 = w0; bw1 = w1; bw2 = w2;
                    bestPt = pt;
                    found = true;
                }
            };
            const int qc[3] = {cx, cy, cz};
            int rEnd = 0;
            for (int k = 0; k < 3; ++k) rEnd = std::max(rEnd, std::max(cellHi[k] - qc[k], qc[k] - cellLo[k]));
            std::size_t cellsSeen = 0;
            bool done = false;
            for (int rad = 3; rad <= rEnd && !done; ++rad) {
                if (cellsSeen > nt) break;
                for (int dx = -rad; dx <= rad; ++dx) {
                    for (int dy = -rad; dy <= rad; ++dy) {
                        const bool side = std::abs(dx) == rad || std::abs(dy) == rad;
                        for (int dz = -rad; dz <= rad; dz += side ? 1 : 2 * rad) {
                            ++cellsSeen;
                            auto it = buckets.find({cx + dx, cy + dy, cz + dz});
                            if (it == buckets.end()) continue;
                            for (std::uint32_t ti : it->second) consider(ti);
                        }
                    }
                }
                const float reach = float(rad) * cell * (1.0f - 1e-4f);
                if (found && bestD2 < reach * reach) done = true;
                if (rad == rEnd) done = true;
            }
            if (!done) {
                for (std::uint32_t ti = 0; ti < nt; ++ti) consider(ti);
            }
        }
        return found;
    }
};

void bindLining(ClothMesh& mesh,const ShapeMeshInput& primary) {
    constexpr float kGap=.1f,kHold=.6f,kReach=4.f;
    const auto& P=primary.pos;
    const auto& I=primary.indices;
    const std::size_t n=P.size(),nt=I.size()/3;
    std::vector<std::uint8_t> use(n,0);
    std::vector<V3> inward(n);
    std::vector<std::uint32_t> outer;
    for (std::size_t t=0;t<nt;++t) {
        const auto* f=&I[3*t];
        if (f[0]>=n || f[1]>=n || f[2]>=n) continue;
        const V3 a=P[f[0]],b=P[f[1]],c=P[f[2]],fn=cross(b-a,c-a),m=(a+b+c)/3.f;
        if (!(len2(fn)>1e-10f)) continue;

        const V3 out=unitOr({m.x-std::clamp(m.x,-12.f,12.f),m.y-2.5f,std::max(0.f,m.z-14.f)},{0,-1,0});
        const std::uint8_t kind=dot(fn,out)<0 ? 2 : 1;
        for (int k=0;k<3;++k) {
            use[f[k]]|=kind;
            if (kind==2) inward[f[k]]+=fn;
        }
        if (kind==1) outer.insert(outer.end(),f,f+3);
    }
    if (outer.empty()) return;
    TriGrid grid;
    grid.build(P,outer,kReach);
    for (std::uint32_t v=0;v<n;++v) {
        if (use[v]!=2) continue;
        const V3 p=P[v],nl=unitOr(inward[v],{});
        const int cx=int(std::floor(p.x/kReach)),cy=int(std::floor(p.y/kReach)),cz=int(std::floor(p.z/kReach));
        float best=kReach*kReach;
        std::uint32_t face=~0u;
        for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) for (int dz=-1;dz<=1;++dz) {
            const auto it=grid.buckets.find({cx+dx,cy+dy,cz+dz});
            if (it==grid.buckets.end()) continue;
            for (const auto ti:it->second) {
                const V3 a=P[outer[3*ti]],b=P[outer[3*ti+1]],c=P[outer[3*ti+2]];
                const V3 no=unitOr(cross(b-a,c-a),{});
                if (!(dot(no,nl)< -.3f && dot(p-a,no)<=.35f)) continue;
                float w0,w1,w2;
                const float d2=len2(closestPointOnTri(p,a,b,c,w0,w1,w2)-p);
                if (d2<best) { best=d2; face=ti; }
            }
        }
        if (face==~0u) continue;
        const auto* f=&outer[3*face];
        const V3 a=P[f[0]];
        const bool seam=len2(p-a)<4e-6f || len2(p-P[f[1]])<4e-6f || len2(p-P[f[2]])<4e-6f;
        const float h=seam ? 0.f : std::clamp(dot(p-a,unitOr(cross(P[f[1]]-a,P[f[2]]-a),{})),-kHold,-kGap);
        mesh.liningBinds.push_back({v,f[0],f[1],f[2],h});
    }
}

void bindPanels(ClothMesh& mesh,const ShapeMeshInput& primary,const std::vector<std::uint32_t>& weld) {
    constexpr float kHold=4.5f,kReach=5.f,kLeast=.05f,kKeep=1.f;
    const auto& P=primary.pos;
    const auto& I=primary.indices;
    const std::size_t n=std::min(P.size(),weld.size()),nt=I.size()/3;
    if (n>1500) return;
    std::vector<std::uint32_t> root(n);
    for (std::uint32_t i=0;i<n;++i) root[i]=std::min<std::uint32_t>(weld[i],std::uint32_t(n-1));
    std::vector<std::uint32_t> up(n);
    for (std::uint32_t i=0;i<n;++i) up[i]=i;
    auto find=[&](std::uint32_t i) { while (up[i]!=i) i=up[i]=up[up[i]]; return i; };
    std::vector<std::uint32_t> outer;
    std::vector<V3> facing(n);
    for (std::size_t t=0;t<nt;++t) {
        const auto* f=&I[3*t];
        if (f[0]>=n || f[1]>=n || f[2]>=n) continue;
        const V3 a=P[f[0]],fn=cross(P[f[1]]-a,P[f[2]]-a);
        if (!(len2(fn)>1e-10f) || fn.y>=0 || (P[f[0]].y+P[f[1]].y+P[f[2]].y)>-3.f) continue;
        outer.insert(outer.end(),f,f+3);
        for (int k=0;k<3;++k) { facing[f[k]]+=fn; up[find(root[f[k]])]=find(root[f[0]]); }
    }
    if (outer.empty()) return;
    TriGrid grid;
    grid.build(P,outer,kReach);
    for (std::uint32_t v=0;v<n;++v) {
        if (!(len2(facing[v])>0)) continue;
        const V3 p=P[v],nv=unitOr(facing[v],{});
        const auto own=find(root[v]);
        const int cx=int(std::floor(p.x/kReach)),cy=int(std::floor(p.y/kReach)),cz=int(std::floor(p.z/kReach));
        float best=kHold,sign=0;
        std::uint32_t face=~0u;
        for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) for (int dz=-1;dz<=1;++dz) {
            const auto it=grid.buckets.find({cx+dx,cy+dy,cz+dz});
            if (it==grid.buckets.end()) continue;
            for (const auto ti:it->second) {
                const auto* f=&outer[3*ti];
                if (find(root[f[0]])==own) continue;
                const V3 a=P[f[0]],b=P[f[1]],c=P[f[2]],no=unitOr(cross(b-a,c-a),{});
                const float s=dot(p-a,no),h=std::abs(s);
                if (h<kLeast || h>=best || dot(no,nv)<.5f) continue;
                float w0,w1,w2;
                if (len2(closestPointOnTri(p,a,b,c,w0,w1,w2)-p)>h*h+.04f) continue;
                best=h; face=ti; sign=s<0 ? -1.f : 1.f;
            }
        }
        if (face!=~0u) mesh.panelBinds.push_back({v,outer[3*face],outer[3*face+1],outer[3*face+2],sign*std::min(best,kKeep)});
    }
    std::stable_partition(mesh.panelBinds.begin(),mesh.panelBinds.end(),[](const auto& l) { return l.h<0; });
}

inline void trimFrame(const V3& e1, const V3& e2, const V3& n, V3 f[3]) {
    f[2] = n;
    const V3 t = e1 - n * dot(e1, n);
    f[0] = unitOr(t, unitOr(cross(e2, n), V3{1, 0, 0}));
    f[1] = cross(f[2], f[0]);
}

struct Islands {
    std::vector<std::uint32_t> up;
    explicit Islands(std::size_t n) : up(n) { for (std::uint32_t i=0;i<std::uint32_t(n);++i) up[i]=i; }
    std::uint32_t root(std::uint32_t i) { while (up[i]!=i) i=up[i]=up[up[i]]; return i; }
    void join(const std::vector<std::uint32_t>& tris) {
        for (std::size_t t=0;t+2<tris.size();t+=3) {
            up[root(tris[t+1])]=root(tris[t]);
            up[root(tris[t+2])]=root(tris[t]);
        }
    }
};

void markHood(const ShapeMeshInput& in,const std::vector<std::uint32_t>& weld,const std::vector<V3>& pos,
              const std::vector<std::uint32_t>& tris,std::vector<std::uint8_t>& part,bool& loose) {
    part.clear();
    const std::size_t n=pos.size(),nv=in.pos.size();
    const bool up=in.hood.size()==nv,down=in.cowl.size()==nv;
    if (!up && !down) return;
    std::vector<float> hood(n,0.f),cowl(n,0.f);
    for (std::size_t i=0;i<nv;++i) {
        if (up) hood[weld[i]]=std::max(hood[weld[i]],in.hood[i]);
        if (down) cowl[weld[i]]=std::max(cowl[weld[i]],in.cowl[i]);
    }

    const std::uint32_t nt=std::uint32_t(tris.size()/3);
    Islands isl(nt);
    std::unordered_map<std::uint64_t,std::uint32_t> edges;
    edges.reserve(tris.size());
    for (std::uint32_t t=0;t<nt;++t) for (int k=0;k<3;++k) {
        const std::uint64_t a=tris[3*t+k],b=tris[3*t+(k+1)%3];
        const auto [it,fresh]=edges.emplace(a<b ? a<<32|b : b<<32|a,t);
        if (!fresh) isl.up[isl.root(t)]=isl.root(it->second);
    }
    struct Sum { unsigned n=0; float hood=0,cowl=0,lo=1e9f,hi=-1e9f; };
    std::vector<Sum> sum(nt);
    float lo=1e9f,hi=-1e9f;
    for (std::uint32_t t=0;t<nt;++t) for (int k=0;k<3;++k) {
        const auto i=tris[3*t+k];
        auto& s=sum[isl.root(t)];
        ++s.n; s.hood+=hood[i]; s.cowl+=cowl[i];
        s.lo=std::min(s.lo,pos[i].z); s.hi=std::max(s.hi,pos[i].z);
        lo=std::min(lo,pos[i].z); hi=std::max(hi,pos[i].z);
    }
    part.assign(n,ClothMesh::kCloth);
    unsigned marked=0;
    loose=false;
    for (std::uint32_t t=0;t<nt;++t) {
        const auto& s=sum[isl.root(t)];
        const bool small=s.hi-s.lo<.45f*(hi-lo);
        const bool worn=up && small && s.hood>.2f*float(s.n),lying=down && small && s.cowl>.15f*float(s.n);
        for (int k=0;k<3;++k) {
            auto& p=part[tris[3*t+k]];
            if (worn || hood[tris[3*t+k]]>.02f) p=ClothMesh::kHoodUp;
            else if (lying && p==ClothMesh::kCloth) p=ClothMesh::kHoodDown;
        }
        if (worn) loose=true;
    }
    for (const auto p:part) marked+=p!=ClothMesh::kCloth;
    if (marked<12 || marked+12>n) part.clear();
}

void bindTrim(ClothMesh& mesh,const ShapeMeshInput& sh,ShapeBindings& sb) {
    constexpr float kLargest=24.f,kSmall=8.f,kBeyond=1.f;
    const std::size_t n=sh.pos.size();
    Islands isl(n);
    std::unordered_map<CellKey,std::uint32_t,CellKeyHash> weld;
    for (std::uint32_t i=0;i<n;++i) {
        const auto q=sh.pos[i]*100.f;
        const auto [it,fresh]=weld.emplace(CellKey{int(std::lround(q.x)),int(std::lround(q.y)),int(std::lround(q.z))},i);
        if (!fresh) isl.up[isl.root(i)]=isl.root(it->second);
    }
    isl.join(sh.indices);
    struct Piece { V3 lo{1e9f,1e9f,1e9f},hi{-1e9f,-1e9f,-1e9f}; float beyond=0,best=1e9f; std::uint32_t seed=0; bool free=false; };
    std::unordered_map<std::uint32_t,Piece> pieces;
    auto place=[&](const RenderBinding& b,V3& nrm) {
        const auto* t=&mesh.tris[3*std::size_t(b.tri)];
        nrm=unitOr(mesh.restNormal[t[0]]*b.w0+mesh.restNormal[t[1]]*b.w1+mesh.restNormal[t[2]]*b.w2,V3{0,-1,0});
        return mesh.restPos[t[0]]*b.w0+mesh.restPos[t[1]]*b.w1+mesh.restPos[t[2]]*b.w2;
    };
    for (std::uint32_t i=0;i<n;++i) {
        const auto& b=sb.verts[i];
        if (b.tri==RenderBinding::kDirect) return;
        auto& p=pieces[isl.root(i)];
        V3 nrm;
        const V3 at=place(b,nrm);
        p.lo=vmin(p.lo,sh.pos[i]); p.hi=vmax(p.hi,sh.pos[i]);
        p.beyond=std::max(p.beyond,len(sh.pos[i]-(at+nrm*b.normalOff)));
        const float d=len2(sh.pos[i]-at);
        if (d<p.best) { p.best=d; p.seed=i; }
        p.free|=b.freeWeight>0;
    }
    for (std::uint32_t i=0;i<n;++i) {
        const auto& p=pieces[isl.root(i)];
        const float size=len(p.hi-p.lo);
        if (p.free ? size>kLargest || p.beyond<kBeyond : size>kSmall) continue;
        const RenderBinding seed=sb.verts[p.seed];
        V3 nrm,f[3];
        const V3 at=place(seed,nrm);
        const auto* t=&mesh.tris[3*std::size_t(seed.tri)];
        trimFrame(mesh.restPos[t[1]]-mesh.restPos[t[0]],mesh.restPos[t[2]]-mesh.restPos[t[0]],nrm,f);
        auto local=[&](const V3& v) { return V3{dot(v,f[0]),dot(v,f[1]),dot(v,f[2])}; };
        auto& b=sb.verts[i];
        if (i!=p.seed) {
            b.tri=seed.tri; b.w0=seed.w0; b.w1=seed.w1; b.w2=seed.w2; b.normalOff=0;
            if ((b.freeWeight>0)!=(seed.freeWeight>0)) {
                if (seed.freeWeight>0) { ++sb.freeCount; --sb.pinnedCount; }
                else { --sb.freeCount; ++sb.pinnedCount; }
            }
            b.freeWeight=seed.freeWeight;
        }
        b.rigid=std::int32_t(mesh.rigids.size());
        mesh.rigids.push_back({local(sh.pos[i]-at),local(b.restNormal),local(b.restTangent)});
    }
}

void bindRide(ClothMesh& mesh,const std::vector<V3>& pos) {
    constexpr float kReach=9.f,kWide=4.5f;
    const std::size_t n=pos.size();
    std::vector<std::uint8_t> used(n,0);
    std::vector<std::uint32_t> cape;
    std::vector<std::uint8_t> seen(mesh.restPos.size(),0);
    for (std::uint32_t i=0;i<n;++i) {
        const auto& b=mesh.shapes[0].verts[i];
        if (mesh.drawPart[i] || b.tri!=RenderBinding::kDirect || seen[b.p0]) continue;
        seen[b.p0]=1;
        cape.push_back(i);
    }
    for (std::uint32_t i=0;i<n;++i) {
        if (mesh.drawPart[i]!=ClothMesh::kHoodDown) continue;
        const auto first=std::uint32_t(mesh.rideOn.size());
        float sum=0;
        for (const auto j:cape) {
            const float d2=len2(pos[j]-pos[i]);
            if (d2>=kReach*kReach) continue;
            const float w=std::exp(-d2/(2.f*kWide*kWide))-std::exp(-kReach*kReach/(2.f*kWide*kWide));
            mesh.rideOn.push_back({j,w});
            sum+=w;
        }
        for (std::size_t k=first;k<mesh.rideOn.size();++k) {
            mesh.rideOn[k].second/=std::max(sum,1e-6f);
            const auto j=mesh.rideOn[k].first;
            if (!used[j]) { used[j]=1; mesh.rideFrom.push_back(j); }
        }
        mesh.rides.push_back({i,first,std::uint32_t(mesh.rideOn.size())-first});
    }
}

struct PeltSheet {
    enum : std::uint8_t { Edge=1, Tip=2 };
    std::vector<V3> middle;
    std::vector<std::uint8_t> rim;
    std::size_t front=0;

    bool find(const std::vector<ShapeMeshInput>& shapes) {
        const auto& base=shapes.front();
        const auto n=base.pos.size();
        if (n<12 || n>65535) return false;
        bool paired=false,verified=false;
        for (std::size_t si=1;si<shapes.size();++si) {
            const auto& s=shapes[si];
            if (s.hideVertex.size()!=s.pos.size() || (s.pos.size()!=n && s.pos.size()!=4*n)) continue;
            std::vector<FurLink> links;
            if (!MatchFurShell(base,s,links) || links.empty() || !links.front().winding) return false;
            for (std::size_t i=0;i<links.size();++i)
                if (links[i].primary!=s.hideVertex[i]) return false;
            paired=s.pos.size()==n;
            verified=true;
            break;
        }
        if (!verified) return false;
        const auto size=paired ? n/2 : n;
        float lo=base.pos[0].z,hi=lo;
        for (std::size_t i=0;i<size;++i) {
            lo=std::min(lo,base.pos[i].z);
            hi=std::max(hi,base.pos[i].z);
        }
        if (!(hi-lo>=8.f)) return false;
        std::size_t left=0,right=0,back=0;
        for (std::size_t i=0;i<size;++i) {
            const V3 p=base.pos[i];
            if (p.z>hi-.3f*(hi-lo)) continue;
            if (p.y>4.f && p.x< -3.f) ++left;
            if (p.y>4.f && p.x>3.f) ++right;
            if (p.y< -4.f) ++back;
        }
        if (std::min(left,right)<std::max<std::size_t>(2,size/24) || back<std::max<std::size_t>(3,size/12)) return false;
        if (!paired) return true;

        const auto& ids=base.indices;
        while (front<ids.size() && ids[front]<size) ++front;
        rim.resize(size);
        for (std::size_t i=2*front;i<ids.size();i+=6) {
            rim[ids[i]]=Edge;
            rim[std::min(ids[i+1],ids[i+2])]=Edge;
        }
        std::size_t wide=0;
        middle.resize(size);
        for (std::size_t i=0;i<size;++i) {
            const auto a=base.pos[i], b=base.pos[i+size];
            const float d=len2(a-b);
            if (!(d<1.5f*1.5f)) return false;

            const bool tip=rim[i] && d>.6f*.6f;
            if (tip) { rim[i]=Tip; ++wide; }
            middle[i]=tip ? b : (a+b)*.5f;
        }
        return wide<=std::max<std::size_t>(1,size/20);
    }
};

}

constexpr float kStapleEase = 12.0f;

static void easeHeld(std::vector<float>& held, const std::vector<V3>& pos, const std::vector<std::uint32_t>& tris) {
    std::vector<std::uint32_t> first(held.size() + 1, 0u), front, next;
    for (const auto v : tris) ++first[v + 1];
    for (std::size_t v = 0; v < held.size(); ++v) first[v + 1] += first[v];
    std::vector<std::uint32_t> at(tris.size()), fill = first;
    for (std::size_t k = 0; k < tris.size(); ++k) at[fill[tris[k]]++] = std::uint32_t(k - k % 3);
    std::vector<std::uint8_t> queued(held.size(), 0);
    for (std::uint32_t v = 0; v < held.size(); ++v) if (held[v] > 0.0f) front.push_back(v);
    for (int round = 0; round < 256 && !front.empty(); ++round) {
        next.clear();
        for (const auto v : front) queued[v] = 0;
        for (const auto v : front) for (auto k = first[v]; k < first[v + 1]; ++k) for (int j = 0; j < 3; ++j) {
            const auto o = tris[at[k] + j];
            const float have = held[v] - len(pos[o] - pos[v]) * (1.0f / kStapleEase);
            if (o == v || held[o] >= have - 1e-3f) continue;
            held[o] = have;
            if (!queued[o]) { queued[o] = 1; next.push_back(o); }
        }
        front.swap(next);
    }
}

bool ClothMesh::build(const std::vector<ShapeMeshInput>& inputs, ClothMeshInfo& info) {
    info = ClothMeshInfo{};
    ok = false;
    restPos.clear();
    restNormal.clear();
    restSkinPos.clear();
    proxySkin.clear();
    hasLiveSkin = false;
    wrappedPelt = false;
    peltOffset.clear();
    freeWeight.clear();
    staple.clear();
    invMass.clear();
    vertArea.clear();
    dropFrac.clear();
    tris.clear();
    structEdges.clear();
    dihedralBends.clear();
    tetherSrc.clear();
    tetherLen.clear();
    shapes.clear();
    field.clear();
    fieldNodes=0;
    liningBinds.clear();
    panelBinds.clear();
    layerPairs.clear();
    layerSeams.clear();
    rigids.clear();
    part.clear();
    hold.clear();
    drawPart.clear();
    drawHold.clear();
    drawStaple.clear();
    drawAbove.clear();
    rivets.clear();
    shares.clear();
    fastBack = false;
    drawNear.clear();
    rides.clear();
    rideOn.clear();
    rideFrom.clear();

    if (inputs.empty() || inputs[0].pos.empty() || inputs[0].indices.size() < 3) {
        info.err = "primary cloak shape is empty";
        return false;
    }

    const auto& primary = inputs[0];
    const std::size_t nPrimary = primary.pos.size();
    PeltSheet pelt;
    wrappedPelt=pelt.find(inputs);
    const bool pairedPelt=wrappedPelt && !pelt.middle.empty();

    constexpr float kWeldEps = 2e-3f;
    constexpr float kWeldEps2 = kWeldEps * kWeldEps;
    constexpr float kPeltSeam = .15f;
    const float invWeld = 1.0f / (pairedPelt ? kPeltSeam : 0.05f);
    std::vector<std::uint8_t> wRim;
    std::unordered_map<CellKey, std::vector<std::uint32_t>, CellKeyHash> weldGrid;
    std::vector<V3> wPos;
    std::vector<V3> wSkinPos;
    std::vector<BoneSkin4> wSkin;
    std::vector<float> wAnchor;
    std::vector<float> wStaple;
    std::vector<std::uint32_t> wCount;
    std::vector<std::uint32_t> primToWeld(nPrimary, 0);
    const bool primHasSkin = primary.skinPos.size() == nPrimary && primary.skin.size() == nPrimary;
    const bool stapled = primary.staple.size() == nPrimary;

    for (std::size_t i = 0; i < nPrimary; ++i) {
        const auto pi=pairedPelt && i>=pelt.middle.size() ? i-pelt.middle.size() : i;
        const V3 p = pairedPelt ? pelt.middle[pi] : primary.pos[i];
        const bool rim=pairedPelt && pelt.rim[pi];
        const float aw = i < primary.anchorWeight.size() ? primary.anchorWeight[i] : 0.0f;
        if (!finite(p)) { info.err = "non-finite vertex in primary cloak"; return false; }
        const int cx = int(std::floor(p.x * invWeld));
        const int cy = int(std::floor(p.y * invWeld));
        const int cz = int(std::floor(p.z * invWeld));
        std::uint32_t hit = pi!=i ? primToWeld[pi] : 0xFFFFFFFFu;
        for (int dx = -1; dx <= 1 && hit == 0xFFFFFFFFu; ++dx)
            for (int dy = -1; dy <= 1 && hit == 0xFFFFFFFFu; ++dy)
                for (int dz = -1; dz <= 1 && hit == 0xFFFFFFFFu; ++dz) {
                    auto it = weldGrid.find({cx + dx, cy + dy, cz + dz});
                    if (it == weldGrid.end()) continue;
                    for (std::uint32_t idx : it->second) {
                        const float tol=rim && wRim[idx] ? kPeltSeam*kPeltSeam : kWeldEps2;
                        if (len2(wPos[idx] - p) <= tol) { hit = idx; break; }
                    }
                }
        if (hit == 0xFFFFFFFFu) {
            hit = std::uint32_t(wPos.size());
            wPos.push_back(p);
            if (pairedPelt) wRim.push_back(std::uint8_t(rim));
            if (primHasSkin) {
                const auto inner=pi+pelt.middle.size();
                const bool tip=rim && pelt.rim[pi]==PeltSheet::Tip;
                wSkinPos.push_back(pairedPelt && !tip ?
                    (primary.skinPos[pi]+primary.skinPos[inner])*.5f : primary.skinPos[tip ? inner : i]);
                wSkin.push_back(primary.skin[tip ? inner : i]);
            }
            wAnchor.push_back(aw);
            if (stapled) wStaple.push_back(primary.staple[i]);
            wCount.push_back(1);
            weldGrid[{cx, cy, cz}].push_back(hit);
        } else {
            wAnchor[hit] = std::max(wAnchor[hit], aw);
            if (stapled) wStaple[hit] = std::max(wStaple[hit], primary.staple[i]);
            ++wCount[hit];
        }
        primToWeld[i] = hit;
    }
    if (pairedPelt) {
        peltOffset.resize(nPrimary);
        for (std::size_t i=0;i<nPrimary;++i) peltOffset[i]=primary.pos[i]-wPos[primToWeld[i]];
    }

    std::vector<std::uint32_t> wTris;
    const auto indices=pairedPelt ? pelt.front : primary.indices.size();
    wTris.reserve(indices);
    for (std::size_t t = 0; t + 2 < indices; t += 3) {
        const std::uint32_t i0 = primary.indices[t];
        const std::uint32_t i1 = primary.indices[t + 1];
        const std::uint32_t i2 = primary.indices[t + 2];
        if (i0 >= nPrimary || i1 >= nPrimary || i2 >= nPrimary) continue;
        const std::uint32_t a = primToWeld[i0], b = primToWeld[i1], c = primToWeld[i2];
        if (a == b || b == c || c == a) continue;
        wTris.push_back(a);
        wTris.push_back(b);
        wTris.push_back(c);
    }
    if (wTris.empty()) {
        info.err = "primary cloak has no valid triangles";
        return false;
    }

    std::vector<V3> wNorm;
    computeSmoothNormals(wPos, wTris, wNorm);
    std::vector<std::uint8_t> wPart;
    bool looseHood = false;
    markHood(primary, primToWeld, wPos, wTris, wPart, looseHood);
    auto isPart = [&](std::uint32_t i) { return !wPart.empty() && wPart[i] != kCloth; };
    const std::size_t nCloth = wPart.empty() ? wPos.size() : std::size_t(std::count(wPart.begin(), wPart.end(), std::uint8_t(kCloth)));

    std::uint32_t inwardTris = 0, outwardTris = 0;
    const std::size_t nWTris = wTris.size() / 3;
    std::vector<std::uint8_t> triIsOuter(nWTris, 1);

    float ySum = 0.0f;
    for (const auto& p : wPos) ySum += p.y;
    const float yAvg = ySum / float(wPos.size());

    constexpr float kSlabThick = 1.6f;
    const float invSlab = 1.0f / kSlabThick;
    std::unordered_map<CellKey, std::vector<std::uint32_t>, CellKeyHash> slabGrid;
    for (std::uint32_t i = 0; i < wPos.size(); ++i) {
        slabGrid[{int(std::floor(wPos[i].x * invSlab)), int(std::floor(wPos[i].y * invSlab)), int(std::floor(wPos[i].z * invSlab))}].push_back(i);
    }
    std::uint32_t oppositePaired = 0;
    std::vector<std::uint8_t> vertPaired(wPos.size(), 0);
    for (std::uint32_t i = 0; i < wPos.size(); ++i) {
        if (isPart(i)) continue;
        const V3& p = wPos[i];
        const V3& n = wNorm[i];
        const int cx = int(std::floor(p.x * invSlab));
        const int cy = int(std::floor(p.y * invSlab));
        const int cz = int(std::floor(p.z * invSlab));
        bool paired = false;
        for (int dx = -1; dx <= 1 && !paired; ++dx)
            for (int dy = -1; dy <= 1 && !paired; ++dy)
                for (int dz = -1; dz <= 1 && !paired; ++dz) {
                    auto it = slabGrid.find({cx + dx, cy + dy, cz + dz});
                    if (it == slabGrid.end()) continue;
                    for (std::uint32_t j : it->second) {
                        if (j == i || isPart(j)) continue;
                        if (len2(wPos[j] - p) <= kSlabThick * kSlabThick && dot(wNorm[j], n) < -0.45f) {
                            paired = true;
                            break;
                        }
                    }
                }
        if (paired) {
            vertPaired[i] = 1;
            ++oppositePaired;
        }
    }

    const bool isDoubleSided = !wrappedPelt && oppositePaired >= nCloth / 3;
    std::vector<std::uint32_t> weldToProxy(wPos.size(), 0xFFFFFFFFu);

    if (isDoubleSided) {
        const V3 torsoCenter{0.0f, yAvg + 12.0f, 0.0f};
        for (std::size_t ti = 0; ti < nWTris; ++ti) {
            const std::uint32_t ia = wTris[ti * 3];
            const std::uint32_t ib = wTris[ti * 3 + 1];
            const std::uint32_t ic = wTris[ti * 3 + 2];
            const V3& a = wPos[ia];
            const V3& b = wPos[ib];
            const V3& c = wPos[ic];
            const V3 fn = unitOr(cross(b - a, c - a), V3{0, -1, 0});
            const V3 cent = (a + b + c) * (1.0f / 3.0f);
            V3 rad{cent.x - torsoCenter.x, cent.y - torsoCenter.y, 0.0f};
            rad = unitOr(rad, V3{0, -1, 0});
            const int pairedCnt = int(vertPaired[ia]) + int(vertPaired[ib]) + int(vertPaired[ic]);
            if (pairedCnt >= 2 && dot(fn, rad) < -0.10f) {
                triIsOuter[ti] = 0;
                ++inwardTris;
            } else {
                triIsOuter[ti] = 1;
                ++outwardTris;
            }
        }
    }

    if (isDoubleSided && outwardTris >= nWTris / 4 && inwardTris >= std::max<std::size_t>(24, nWTris / 12)) {
        info.doubleSidedCollapsed = true;
        std::vector<std::uint8_t> skip;
        if (!wPart.empty()) for (const auto w : primToWeld) skip.push_back(wPart[w]);
        buildField(*this,primary.pos,skip);
        for (std::size_t ti = 0; ti < nWTris; ++ti) {
            if (!triIsOuter[ti]) continue;
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t wv = wTris[ti * 3 + k];
                if (weldToProxy[wv] == 0xFFFFFFFFu) {
                    weldToProxy[wv] = std::uint32_t(restPos.size());
                    restPos.push_back(wPos[wv]);
                }
                tris.push_back(weldToProxy[wv]);
            }
        }
    } else {
        restPos = wPos;
        tris = wTris;
        for (std::uint32_t i = 0; i < wPos.size(); ++i) weldToProxy[i] = i;
    }

    const std::size_t nProxy = restPos.size();

    constexpr std::size_t kMaxProxyVerts = 24000, kMaxWithHood = 32000;
    if (nProxy < 6 || tris.size() < 6) {
        info.err = "proxy mesh too small";
        return false;
    }
    if (!wPart.empty()) {
        part.assign(nProxy, kCloth);
        for (std::size_t wv = 0; wv < wPos.size(); ++wv)
            if (weldToProxy[wv] != 0xFFFFFFFFu) part[weldToProxy[wv]] = wPart[wv];
    }
    const std::size_t nSheet = part.empty() ? nProxy : std::size_t(std::count(part.begin(), part.end(), std::uint8_t(kCloth)));
    if (nSheet > kMaxProxyVerts || nProxy > kMaxWithHood) {
        info.err = "proxy mesh too dense (" + std::to_string(nSheet) + " > " + std::to_string(kMaxProxyVerts) + " verts)";
        return false;
    }

    std::vector<float> proxyAnchor(nProxy, 0.0f), proxyStaple(stapled ? nProxy : 0, -1.0f);
    if (primHasSkin) {
        restSkinPos.resize(nProxy);
        proxySkin.resize(nProxy);
        hasLiveSkin = true;
    }
    for (std::size_t wv = 0; wv < wPos.size(); ++wv) {
        if (weldToProxy[wv] != 0xFFFFFFFFu) {
            const std::uint32_t pv = weldToProxy[wv];
            proxyAnchor[pv] = std::max(proxyAnchor[pv], wAnchor[wv]);
            if (stapled) proxyStaple[pv] = std::max(proxyStaple[pv], wStaple[wv]);
            if (primHasSkin) {
                restSkinPos[pv] = wSkinPos[wv];
                proxySkin[pv] = wSkin[wv];
            }
        }
    }

    computeSmoothNormals(restPos, tris, restNormal);

    vertArea.assign(nProxy, 0.0f);
    for (std::size_t t = 0; t + 2 < tris.size(); t += 3) {
        const std::uint32_t i0 = tris[t], i1 = tris[t + 1], i2 = tris[t + 2];
        const float triA = 0.5f * len(cross(restPos[i1] - restPos[i0], restPos[i2] - restPos[i0]));
        const float share = triA * (1.0f / 3.0f);
        vertArea[i0] += share;
        vertArea[i1] += share;
        vertArea[i2] += share;
    }
    float areaSum = 0.0f;
    for (float a : vertArea) areaSum += a;
    const float meanArea = std::max(areaSum / std::max<float>(float(nProxy), 1.0f), 0.1f);
    for (float& a : vertArea) a = std::max(a, meanArea * 0.15f);

    zMin = 1e30f;
    zMax = -1e30f;
    for (std::size_t i = 0; i < nProxy; ++i) {
        if (!isCloth(i)) continue;
        const V3& p = restPos[i];
        zMin = std::min(zMin, p.z);
        zMax = std::max(zMax, p.z);
    }
    height = zMax - zMin;
    if (!(height >= 8.0f)) {
        info.err = "cloak height too small (< 8 units)";
        return false;
    }

    freeWeight.assign(nProxy, 1.0f);
    dropFrac.assign(nProxy, 0.0f);
    std::uint32_t pinnedCount = 0;
    for (std::size_t i = 0; i < nProxy; ++i) {
        const float drop = clamp01((zMax - restPos[i].z) / height);
        dropFrac[i] = drop;
        const float hFree = smoothstep(0.08f, 0.24f, drop);
        const float boneFree = 1.0f - smoothstep(0.20f, 0.80f, proxyAnchor[i]);
        float fw = hFree * boneFree;
        if (stapled && proxyStaple[i] >= 0.0f) fw = 1.0f - proxyStaple[i];
        if (fw < 0.02f || !isCloth(i)) fw = 0.0f;
        else if (fw > 0.98f) fw = 1.0f;
        freeWeight[i] = fw;
        if (fw == 0.0f) ++pinnedCount;
    }

    if (pinnedCount < 3) {
        pinnedCount = 0;
        for (std::size_t i = 0; i < nProxy; ++i) {
            if (dropFrac[i] <= 0.10f) {
                freeWeight[i] = 0.0f;
                ++pinnedCount;
            }
        }
    }

    {
        std::vector<float> nbrSum(nProxy, 0.0f);
        std::vector<std::uint32_t> nbrCnt(nProxy, 0);
        for (std::size_t t = 0; t + 2 < tris.size(); t += 3) {
            const std::uint32_t tri[3] = {tris[t], tris[t + 1], tris[t + 2]};
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t a = tri[k], b = tri[(k + 1) % 3];
                if (!isCloth(a) || !isCloth(b)) continue;
                nbrSum[a] += freeWeight[b];
                nbrCnt[a] += 1;
                nbrSum[b] += freeWeight[a];
                nbrCnt[b] += 1;
            }
        }
        for (std::size_t i = 0; i < nProxy; ++i) {
            if (!isCloth(i) || nbrCnt[i] == 0) continue;
            const float fw = freeWeight[i];
            if (!(fw > 0.0f && fw < 1.0f)) continue;
            const float avg = nbrSum[i] / float(nbrCnt[i]);
            float next = fw + (avg - fw) * 0.35f;
            if (next < 0.02f) next = 0.0f;
            else if (next > 0.98f) next = 1.0f;
            freeWeight[i] = next;
        }
        pinnedCount = 0;
        for (std::size_t i = 0; i < nProxy; ++i) {
            if (freeWeight[i] == 0.0f) ++pinnedCount;
        }
    }
    hasNeckHole = detectNeckHole(restPos, {}, {});
    if (!hasNeckHole && !part.empty()) {
        std::vector<float> hoodF(nProxy, 0.0f), cowlF(nProxy, 0.0f);
        for (std::size_t i = 0; i < nProxy; ++i) {
            if (part[i] == kHoodUp) hoodF[i] = 1.0f;
            else if (part[i] == kHoodDown) cowlF[i] = 1.0f;
        }
        hasNeckHole = detectNeckHole(restPos, hoodF, cowlF);
    }

    std::vector<float> wHold, wNear;
    if (std::find(wPart.begin(), wPart.end(), std::uint8_t(kHoodUp)) != wPart.end()) {
        constexpr float kHoldFrom = 1.5f, kHoldTo = 7.0f, kNearFrom = 4.0f, kNearTo = 16.0f;
        std::unordered_map<CellKey, std::vector<std::uint32_t>, CellKeyHash> near;
        auto cell = [](float x) { return int(std::floor(x / kNearTo)); };
        for (std::uint32_t i = 0; i < wPos.size(); ++i)
            if (wPart[i] == kHoodUp) near[{cell(wPos[i].x), cell(wPos[i].y), cell(wPos[i].z)}].push_back(i);
        wHold.assign(wPos.size(), 0.0f);
        wNear.assign(wPos.size(), 0.0f);
        for (std::uint32_t i = 0; i < wPos.size(); ++i) {
            if (wPart[i] == kHoodUp) { wHold[i] = wNear[i] = 1.0f; continue; }
            const V3& p = wPos[i];
            float d2 = kNearTo * kNearTo;
            for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy) for (int dz = -1; dz <= 1; ++dz) {
                const auto it = near.find({cell(p.x) + dx, cell(p.y) + dy, cell(p.z) + dz});
                if (it == near.end()) continue;
                for (auto j : it->second) d2 = std::min(d2, len2(wPos[j] - p));
            }
            wNear[i] = 1.0f - smoothstep(kNearFrom, kNearTo, std::sqrt(d2));
            wHold[i] = 1.0f - smoothstep(kHoldFrom, kHoldTo, std::sqrt(d2));
            if (looseHood) wHold[i] *= smoothstep(0.0f, 4.0f, -p.y) * (1.0f - smoothstep(6.0f, 13.0f, std::fabs(p.x)));
        }
        hold.assign(nProxy, 0.0f);
        for (std::size_t wv = 0; wv < wPos.size(); ++wv)
            if (weldToProxy[wv] != 0xFFFFFFFFu) hold[weldToProxy[wv]] = wHold[wv];
    }

    struct Adj {
        std::uint32_t opp0 = 0xFFFFFFFFu;
        std::uint32_t opp1 = 0xFFFFFFFFu;
        std::uint32_t a = 0, b = 0;
    };
    std::unordered_map<std::uint64_t, Adj> edgeMap;
    edgeMap.reserve(tris.size());

    std::vector<std::vector<std::uint32_t>> nbrs(nProxy);
    const std::size_t nPT = tris.size() / 3;
    for (std::size_t ti = 0; ti < nPT; ++ti) {
        const std::uint32_t v[3] = {tris[ti * 3], tris[ti * 3 + 1], tris[ti * 3 + 2]};
        for (int e = 0; e < 3; ++e) {
            const std::uint32_t a = v[e], b = v[(e + 1) % 3], opp = v[(e + 2) % 3];
            const std::uint64_t k = edgeKey(a, b);
            auto& adj = edgeMap[k];
            if (adj.opp0 == 0xFFFFFFFFu) {
                adj.a = a;
                adj.b = b;
                adj.opp0 = opp;
                nbrs[a].push_back(b);
                nbrs[b].push_back(a);
            } else if (adj.opp1 == 0xFFFFFFFFu && opp != adj.opp0 && a == adj.b && b == adj.a) {
                adj.opp1 = opp;
            }
        }
    }

    std::vector<std::uint32_t> hop(nProxy, 0xFFFFFFFFu);
    std::queue<std::uint32_t> q;
    for (std::uint32_t i = 0; i < nProxy; ++i) {
        if (freeWeight[i] == 0.0f) {
            hop[i] = 0;
            q.push(i);
        }
    }
    while (!q.empty()) {
        const std::uint32_t u = q.front();
        q.pop();
        for (std::uint32_t v : nbrs[u]) {
            if (hop[v] == 0xFFFFFFFFu) {
                hop[v] = hop[u] + 1;
                q.push(v);
            }
        }
    }

    for (std::uint32_t i = 0; i < nProxy; ++i) {
        if (hop[i] == 0xFFFFFFFFu) {
            freeWeight[i] = 0.0f;
            hop[i] = 0;
        }
    }

    tetherSrc.assign(nProxy, 0);
    tetherLen.assign(nProxy, 0.0f);
    {
        std::vector<float> dist(nProxy, 1e30f);
        using QE = std::pair<float, std::uint32_t>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        for (std::uint32_t i = 0; i < nProxy; ++i) {
            if (freeWeight[i] == 0.0f) {
                dist[i] = 0.0f;
                tetherSrc[i] = i;
                pq.push({0.0f, i});
            }
        }
        while (!pq.empty()) {
            const auto [d, u] = pq.top();
            pq.pop();
            if (d > dist[u]) continue;
            for (std::uint32_t v : nbrs[u]) {
                if (freeWeight[v] == 0.0f) continue;
                const float nd = d + len(restPos[v] - restPos[u]);
                if (nd < dist[v]) {
                    dist[v] = nd;
                    tetherSrc[v] = tetherSrc[u];
                    pq.push({nd, v});
                }
            }
        }
        for (std::uint32_t i = 0; i < nProxy; ++i) {
            if (freeWeight[i] > 0.0f && dist[i] < 1e29f) tetherLen[i] = dist[i];
        }
    }

    invMass.assign(nProxy, 0.0f);
    pinnedCount = 0;
    for (std::size_t i = 0; i < nProxy; ++i) {
        if (freeWeight[i] <= 0.0f) {
            invMass[i] = 0.0f;
            ++pinnedCount;
        } else {
            const float relArea = std::clamp(vertArea[i] / meanArea, 0.65f, 1.65f);
            invMass[i] = freeWeight[i] / relArea;
        }
    }

    struct RankedEdge {
        EdgeConstraint c;
        std::uint32_t rank;
    };
    std::vector<RankedEdge> rankedStruct;
    rankedStruct.reserve(edgeMap.size());
    collarEdges.clear();
    dihedralBends.reserve(edgeMap.size());

    for (const auto& [k, adj] : edgeMap) {
        if ((freeWeight[adj.a]==0 || freeWeight[adj.b]==0) && isCloth(adj.a) && isCloth(adj.b))
            collarEdges.push_back({adj.a,adj.b,len(restPos[adj.b]-restPos[adj.a])});
        if (freeWeight[adj.a] > 0.0f || freeWeight[adj.b] > 0.0f) {
            const float L = len(restPos[adj.b] - restPos[adj.a]);
            if (L > 1e-4f) {
                rankedStruct.push_back({{adj.a, adj.b, L}, std::min(hop[adj.a], hop[adj.b])});
            }
        }
        if (adj.opp0 != 0xFFFFFFFFu && adj.opp1 != 0xFFFFFFFFu) {
            const std::uint32_t e0 = adj.a, e1 = adj.b, c0 = adj.opp0, c1 = adj.opp1;
            if (freeWeight[e0] > 0.0f || freeWeight[e1] > 0.0f || freeWeight[c0] > 0.0f || freeWeight[c1] > 0.0f) {
                const V3& p0 = restPos[e0];
                const V3& p1 = restPos[e1];
                const V3& p2 = restPos[c0];
                const V3& p3 = restPos[c1];
                const V3 ed = p1 - p0;
                const float el = len(ed);
                const V3 n1 = cross(ed, p2 - p0);
                const V3 n2 = cross(p3 - p0, ed);
                const float l1 = len(n1), l2 = len(n2);

                if (el > 0.15f && l1 > 0.35f * el && l2 > 0.35f * el) {
                    const V3 u1 = n1 * (1.0f / l1);
                    const V3 u2 = n2 * (1.0f / l2);
                    const float cosP = std::clamp(dot(u1, u2), -1.0f, 1.0f);

                    if (cosP > 0.25f) {
                        const float sinP = dot(cross(u1, u2), ed * (1.0f / el));
                        const float restAng = std::atan2(sinP, cosP);

                        const float softAng = std::clamp(restAng * 0.25f, -0.25f, 0.25f);
                        dihedralBends.push_back({e0, e1, c0, c1, softAng});
                    }
                }
            }
        }
    }
    std::sort(rankedStruct.begin(), rankedStruct.end(), [](const RankedEdge& a, const RankedEdge& b) {
        return a.rank < b.rank;
    });
    structEdges.reserve(rankedStruct.size());
    for (const auto& r : rankedStruct) structEdges.push_back(r.c);

    TriGrid grid;
    grid.build(restPos, tris, 4.0f);
    TriGrid sheetGrid;
    if (!part.empty()) sheetGrid.build(restPos, tris, 4.0f, &part);

    shapes.resize(inputs.size());
    for (std::size_t si = 0; si < inputs.size(); ++si) {
        const auto& sh = inputs[si];
        auto& sb = shapes[si];
        sb.verts.resize(sh.pos.size());

        std::vector<V3> shNorm = sh.normal;
        if (shNorm.size() != sh.pos.size()) computeSmoothNormals(sh.pos, sh.indices, shNorm);

        for (std::size_t vi = 0; vi < sh.pos.size(); ++vi) {
            RenderBinding& rb = sb.verts[vi];
            rb.restNormal = unitOr(shNorm[vi], V3{0, -1, 0});
            if (vi < sh.tangent.size() && len2(sh.tangent[vi]) > 1e-6f) {
                V3 t = sh.tangent[vi];
                t -= rb.restNormal * dot(t, rb.restNormal);
                rb.restTangent = unitOr(t, V3{1, 0, 0});
            } else {
                const V3 ref = std::fabs(rb.restNormal.z) < 0.9f ? V3{0, 0, 1} : V3{1, 0, 0};
                rb.restTangent = unitOr(cross(ref, rb.restNormal), V3{1, 0, 0});
            }

            if (si && vi<sh.hideVertex.size() && sh.hideVertex[vi]<shapes.front().verts.size()) {
                const auto& src=shapes.front().verts[sh.hideVertex[vi]];
                rb.tri=src.tri;
                rb.p0=src.p0;
                rb.w0=src.w0; rb.w1=src.w1; rb.w2=src.w2;
                rb.normalOff=src.normalOff;
                rb.freeWeight=src.freeWeight;
            } else if (si == 0 && weldToProxy[primToWeld[vi]] != 0xFFFFFFFFu) {
                const std::uint32_t pi = weldToProxy[primToWeld[vi]];
                rb.tri = RenderBinding::kDirect;
                rb.p0 = pi;
                rb.normalOff = 0.0f;
                rb.freeWeight = freeWeight[pi];
            } else {
                std::uint32_t bTri = 0;
                float bw0 = 1, bw1 = 0, bw2 = 0;
                V3 bPt{};
                const bool onHood = si == 0 && isPart(primToWeld[vi]);
                if ((si || onHood || part.empty() ? grid : sheetGrid).findNearest(sh.pos[vi], bTri, bw0, bw1, bw2, bPt)) {
                    const std::uint32_t i0 = tris[bTri * 3];
                    const std::uint32_t i1 = tris[bTri * 3 + 1];
                    const std::uint32_t i2 = tris[bTri * 3 + 2];
                    const V3 pn = unitOr(restNormal[i0] * bw0 + restNormal[i1] * bw1 + restNormal[i2] * bw2, V3{0, -1, 0});
                    rb.tri = bTri;
                    rb.w0 = bw0;
                    rb.w1 = bw1;
                    rb.w2 = bw2;
                    rb.normalOff = std::clamp(dot(sh.pos[vi] - bPt, pn), -4.0f, 4.0f);
                    rb.freeWeight = freeWeight[i0] * bw0 + freeWeight[i1] * bw1 + freeWeight[i2] * bw2;
                    if (rb.freeWeight < 0.02f || onHood) rb.freeWeight = 0.0f;
                } else {
                    rb.tri = RenderBinding::kDirect;
                    rb.p0 = 0;
                    rb.freeWeight = 0.0f;
                }
            }
            if (rb.freeWeight > 0.0f) ++sb.freeCount;
            else ++sb.pinnedCount;
        }
        if (si && sh.hideVertex.empty()) bindTrim(*this, sh, sb);
    }

    contactIndices.clear();
    collarIndices.clear();
    const auto& binds = shapes[0].verts;
    for (std::size_t i=0; i+2<primary.indices.size(); i+=3) {
        const auto* t=primary.indices.data()+i;
        if (t[0]>=binds.size() || t[1]>=binds.size() || t[2]>=binds.size()) continue;
        if (!wPart.empty() && (isPart(primToWeld[t[0]]) || isPart(primToWeld[t[1]]) || isPart(primToWeld[t[2]]))) continue;
        if (binds[t[0]].freeWeight>0 && binds[t[1]].freeWeight>0 && binds[t[2]].freeWeight>0)
            contactIndices.insert(contactIndices.end(),t,t+3);
        else collarIndices.insert(collarIndices.end(),t,t+3);
    }

    if (info.doubleSidedCollapsed) {
        std::vector<std::uint32_t> representative(wPos.size(),~0u);
        for (std::uint32_t i=0;i<nPrimary;++i) {
            auto& rep=representative[primToWeld[i]];
            if (rep==~0u) rep=i;
        }
        std::vector<std::uint32_t> panels[2];
        std::vector<unsigned> side(nPrimary);
        for (std::size_t i=0;i+2<primary.indices.size();i+=3) {
            const auto* t=primary.indices.data()+i;
            if (t[0]>=nPrimary || t[1]>=nPrimary || t[2]>=nPrimary) continue;
            const V3 a=primary.pos[t[0]], b=primary.pos[t[1]], c=primary.pos[t[2]];
            if (std::max({a.z,b.z,c.z}) < zMax-.42f*height || (a.y+b.y+c.y)>-6.f) continue;
            if (!wPart.empty() && (isPart(primToWeld[t[0]]) || isPart(primToWeld[t[1]]) || isPart(primToWeld[t[2]]))) continue;
            const V3 n=unitOr(cross(b-a,c-a),{});
            if (std::abs(n.y)<.45f || len2(a-b)>900 || len2(b-c)>900 || len2(c-a)>900) continue;
            const unsigned layer=n.y>0 ? 1 : 0;
            const bool free=binds[t[0]].freeWeight>0 && binds[t[1]].freeWeight>0 && binds[t[2]].freeWeight>0;
            for (int k=0;k<3;++k) {
                const auto v=representative[primToWeld[t[k]]];
                side[v]|=1u<<layer;
                if (free) panels[layer].push_back(v);
            }
        }
        std::vector<bool> paired(nPrimary,false);
        for (unsigned layer=0;layer<2;++layer) {
            const auto& faces=panels[1-layer];
            if (faces.empty()) continue;
            TriGrid opposing;
            opposing.build(primary.pos,faces,4.f);
            std::vector<std::vector<unsigned>> incident(nPrimary);
            for (unsigned j=0;j<faces.size();++j) incident[faces[j]].push_back(j/3);
            for (std::uint32_t i=0;i<nPrimary;++i) {
                if (side[i]!=(1u<<layer) || binds[i].freeWeight<=0) continue;
                const V3 q=primary.pos[i];
                float a,b,c;
                std::uint32_t face;
                V3 pt;
                if (!opposing.findNearest(q,face,a,b,c,pt) || len2(pt-q)>4.f) continue;
                const auto corner=faces[3*face+(a>=b && a>=c ? 0 : b>=c ? 1 : 2)];

                const float maxD2=len2(pt-q)+.25f;
                unsigned count=0;
                for (const auto j:incident[corner]) {
                    if (++count>24) break;
                    const auto* t=faces.data()+3*j;
                    const V3 p0=primary.pos[t[0]],p1=primary.pos[t[1]],p2=primary.pos[t[2]];
                    const auto hit=closestPointOnTri(q,p0,p1,p2,a,b,c);
                    if (len2(hit-q)>maxD2) continue;
                    const float depth=dot(hit-q,unitOr(cross(p1-p0,p2-p0),{}));
                    if (depth<=.04f) continue;
                    layerPairs.push_back({i,t[0],t[1],t[2],std::min(.16f,.45f*depth)});
                    paired[i]=true;
                }
            }
        }
        for (std::uint32_t i=0;i<nPrimary;++i) {
            const auto rep=representative[primToWeld[i]];
            if (rep!=i && paired[rep]) layerSeams.emplace_back(i,rep);
        }
    }
    if (isDoubleSided && primary.twoSided) bindLining(*this,primary);
    bindPanels(*this,primary,primToWeld);
    if (!part.empty()) {
        auto onHood=[&](const LiningBind& l) { return isPart(primToWeld[l.vertex]) || isPart(primToWeld[l.a]) || isPart(primToWeld[l.b]) || isPart(primToWeld[l.c]); };
        std::erase_if(liningBinds,onHood);
        std::erase_if(panelBinds,onHood);
        drawPart.resize(nPrimary);
        for (std::size_t i=0;i<nPrimary;++i) drawPart[i]=wPart[primToWeld[i]];
        if (!wHold.empty()) for (const auto w:primToWeld) {
            drawHold.push_back(wHold[w]);
            drawNear.push_back(wNear[w]);
        }
        bindRide(*this,primary.pos);
    }
    if (stapled) {
        staple.resize(nProxy);
        for (std::size_t i = 0; i < nProxy; ++i) staple[i] = std::max(0.0f, proxyStaple[i]);
        for (auto& w : wStaple) w = std::max(0.0f, w);
        easeHeld(wStaple, wPos, wTris);
        for (const auto w : primToWeld) drawStaple.push_back(wStaple[w]);
        if (primary.above.size() == nPrimary) drawAbove = primary.above;
        fastBack = primary.fastBack;
        if (primary.shares.size() == nPrimary) {
            rivets = primary.rivets;
            shares = primary.shares;
            for (auto& s : shares) for (int k = 0; k < 6; ++k) if (s.of[k] >= rivets.size()) s.part[k] = 0.0f;
        }
    }
    info.proxyVerts = std::uint32_t(nProxy);
    info.proxyTris = std::uint32_t(nPT);
    info.pinnedProxy = pinnedCount;
    info.freeProxy = std::uint32_t(nProxy) - pinnedCount;
    info.structEdges = std::uint32_t(structEdges.size());
    info.bendEdges = std::uint32_t(dihedralBends.size());
    info.height = height;
    ok = info.freeProxy > 0;
    if (!ok) info.err = "all proxy vertices pinned";
    return ok;
}

void ClothMesh::computeProxyNormals(const std::vector<V3>& pos, std::vector<V3>& outNormals) const {
    computeSmoothNormals(pos, tris, outNormals);
}

void ClothMesh::reconstructShape(std::size_t shapeIdx,
                                 const std::vector<V3>& proxyPos,
                                 const std::vector<V3>& proxyNormals,
                                 std::vector<V3>& outPos,
                                 std::vector<V3>& outNorm,
                                 std::vector<V3>& outTan) const {
    if (shapeIdx >= shapes.size()) return;
    const auto& sb = shapes[shapeIdx];
    const std::size_t n = sb.verts.size();
    outPos.resize(n);
    outNorm.resize(n);
    outTan.resize(n);

    for (std::size_t i = 0; i < n; ++i) {
        const RenderBinding& rb = sb.verts[i];
        V3 p{}, nProxy{};
        if (rb.tri == RenderBinding::kDirect) {
            p = proxyPos[rb.p0];
            nProxy = proxyNormals[rb.p0];

            const float sign = dot(rb.restNormal, restNormal[rb.p0]) < 0.0f ? -1.0f : 1.0f;
            outPos[i] = p;
            outNorm[i] = nProxy * sign;
        } else {
            const std::uint32_t i0 = tris[rb.tri * 3];
            const std::uint32_t i1 = tris[rb.tri * 3 + 1];
            const std::uint32_t i2 = tris[rb.tri * 3 + 2];
            p = proxyPos[i0] * rb.w0 + proxyPos[i1] * rb.w1 + proxyPos[i2] * rb.w2;
            nProxy = unitOr(proxyNormals[i0] * rb.w0 + proxyNormals[i1] * rb.w1 + proxyNormals[i2] * rb.w2, V3{0, -1, 0});
            const V3 nRest = unitOr(restNormal[i0] * rb.w0 + restNormal[i1] * rb.w1 + restNormal[i2] * rb.w2, V3{0, -1, 0});
            const float sign = dot(rb.restNormal, nRest) < 0.0f ? -1.0f : 1.0f;
            outPos[i] = p + nProxy * rb.normalOff;
            outNorm[i] = nProxy * sign;
            if (rb.rigid >= 0) {
                const auto& r = rigids[std::size_t(rb.rigid)];
                V3 f[3];
                trimFrame(proxyPos[i1] - proxyPos[i0], proxyPos[i2] - proxyPos[i0], nProxy, f);
                outPos[i] = p + f[0] * r.offset.x + f[1] * r.offset.y + f[2] * r.offset.z;
                outNorm[i] = f[0] * r.normal.x + f[1] * r.normal.y + f[2] * r.normal.z;
                outTan[i] = f[0] * r.tangent.x + f[1] * r.tangent.y + f[2] * r.tangent.z;
                continue;
            }
        }

        V3 t = rb.restTangent - outNorm[i] * dot(rb.restTangent, outNorm[i]);
        if (len2(t) < 1e-6f) {
            const V3 ref = std::fabs(outNorm[i].z) < 0.9f ? V3{0, 0, 1} : V3{1, 0, 0};
            t = cross(ref, outNorm[i]);
        }
        outTan[i] = unitOr(t, V3{1, 0, 0});
    }

    if (!shapeIdx && peltOffset.size()==n)
        for (std::size_t i=0;i<n;++i) outPos[i]+=peltOffset[i];
    if (shapeIdx!=0 || layerPairs.empty()) return;
    for (int iter=0;iter<2;++iter) {
        std::uint32_t last=~0u;
        float remaining=0.f;
        for (const auto& pair:layerPairs) {
            if (last!=pair.point) { last=pair.point; remaining=1.f; }
            if (remaining<=0.f) continue;
            const V3 a=outPos[pair.a], b=outPos[pair.b], c=outPos[pair.c];
            const V3 n=unitOr(cross(b-a,c-a),{});
            auto& p=outPos[pair.point];
            const float push=dot(p-a,n)+pair.gap;
            if (!(push>0.f && push<3.f) || len2(n)<.9f) continue;
            float u,v,w;
            const V3 pt=closestPointOnTri(p,a,b,c,u,v,w);
            const float lateral=len2(p-pt)-(push-pair.gap)*(push-pair.gap);
            const float weight=(1.f-smoothstep(.15f,.65f,lateral))*(1.f-smoothstep(2.f,3.f,push));
            const float move=std::min(remaining,push*weight);
            p-=n*move;
            remaining-=move;
        }
    }
    for (auto [i,rep]:layerSeams) outPos[i]=outPos[rep];
}

bool detectNeckHole(const std::vector<V3>& pos, const std::vector<float>& hood, const std::vector<float>& cowl) {
    if (pos.size() < 6) return false;
    float zMin = 1e30f, zMax = -1e30f;
    std::size_t clothCount = 0;
    for (std::size_t i = 0; i < pos.size(); ++i) {
        if ((i < hood.size() && hood[i] > 0.5f) || (i < cowl.size() && cowl[i] > 0.5f)) continue;
        zMin = std::min(zMin, pos[i].z);
        zMax = std::max(zMax, pos[i].z);
        ++clothCount;
    }
    if (clothCount < 6 || !(zMax > zMin + 4.0f)) return false;
    const float height = zMax - zMin;
    const float bandLo = std::max(4.0f, zMax - 0.35f * height);
    const float bandHi = std::min(34.0f, zMax + 1.0f);
    const bool useBand = bandLo < bandHi;

    bool hasBack = false, hasFront = false;
    std::uint32_t bins = 0;
    int binCount = 0;
    constexpr float kTwoPi = 6.283185307f;
    constexpr int kBins = 12;
    for (std::size_t i = 0; i < pos.size(); ++i) {
        if ((i < hood.size() && hood[i] > 0.5f) || (i < cowl.size() && cowl[i] > 0.5f)) continue;
        const V3& p = pos[i];
        const bool inBand = useBand ? (p.z >= bandLo && p.z <= bandHi) : (p.z >= zMax - 0.35f * height);
        if (!inBand) continue;
        if (p.y < -1.0f) hasBack = true;
        if (p.y > 1.0f) hasFront = true;
        const float dx = p.x, dy = p.y - 2.0f;
        if (dx * dx + dy * dy < 1.0f) continue;
        float ang = std::atan2(dy, dx);
        if (ang < 0.0f) ang += kTwoPi;
        const int b = std::clamp(int(ang / kTwoPi * float(kBins)), 0, kBins - 1);
        const std::uint32_t bit = 1u << b;
        if ((bins & bit) == 0u) {
            bins |= bit;
            ++binCount;
        }
    }
    return (hasBack && hasFront) || binCount >= 5;
}

}
