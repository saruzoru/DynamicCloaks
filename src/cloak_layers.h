// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include <algorithm>
#include <array>
#include <limits>
#include <string>
#include <string_view>
#include <cstdint>
#include <span>

namespace dc::layers {
inline constexpr std::uint32_t kMaxShapes = 64;

struct SkinBinding {
    const void* shape;
    const void* skin;
    const void* bones;
    const void* worlds;

    bool sharesDraw(const SkinBinding& b) const {
        return (shape && shape == b.shape) || (skin && skin == b.skin) ||
               (bones && bones == b.bones) || (worlds && worlds == b.worlds);
    }
};

inline std::uint64_t groupKey(std::uint64_t source, std::span<const std::uintptr_t> surfaces) {
    std::array<std::uintptr_t, kMaxShapes> order;
    if (surfaces.size() > order.size()) return 0;
    std::copy(surfaces.begin(), surfaces.end(), order.begin());
    std::sort(order.begin(), order.begin() + surfaces.size());
    auto h = 14695981039346656037ull ^ source;
    for (std::size_t i = 0; i < surfaces.size(); ++i) h = (h ^ order[i]) * 1099511628211ull;
    return h;
}

inline bool referenceBody(const char* name) {
    if (!name) return false;
    const std::string_view s{name};
    auto is=[&](std::string_view word) {
        if (s.size()<word.size()) return false;
        for (std::size_t i=0;i<word.size();++i) {
            char c=s[i];
            if (c>='A' && c<='Z') c=char(c+('a'-'A'));
            if (c!=word[i]) return false;
        }
        const auto suffix=s.substr(word.size());
        return suffix.empty() || suffix=="_0" || suffix=="_1";
    };
    return is("3ba") || is("3bbb") || is("cbbe") || is("himbo") || is("himbo - body") ||
           is("himbo - body hp") || is("maleunderwearbody:0") || is("femaleunderwearbody:0") ||
           is("maleunderwearfullbody:1_2") || is("dummy");
}

inline bool collisionHelper(const char* name) {
    if (!name) return false;
    std::string s{name};
    for (char& c:s) if (c>='A' && c<='Z') c=char(c+('a'-'A'));
    return s.starts_with("cc_col") || s.starts_with("virtual") || s.find("collision")!=s.npos ||
           s.find("collider")!=s.npos || s=="proxy" || s=="clcol" || s=="topcol" || s=="stabilizer";
}

inline unsigned hideLayer(const char* name) {
    constexpr unsigned other = ~0u;
    if (!name) return other;
    for (char expected : std::string_view("thehide")) {
        char c = *name++;
        if (c >= 'A' && c <= 'Z') c = char(c + ('a'-'A'));
        if (c != expected) return other;
    }
    if (!*name) return 0;
    if (*name++ != '.' || !*name) return other;
    unsigned n = 0;
    while (*name) {
        if (*name < '0' || *name > '9' || n > 999) return other;
        n = n*10 + unsigned(*name++ - '0');
    }
    return n;
}
struct ShapeSize { std::int64_t tris; bool trim; unsigned layer = ~0u; };
inline std::size_t primaryShape(std::span<const ShapeSize> shapes) {
    constexpr std::int64_t kDense=4500,kLeastShare=12;
    std::int64_t most=0;
    for (const auto& s:shapes) if (!s.trim) most=std::max(most,s.tris);
    std::size_t best=0;
    std::int64_t bestScore=std::numeric_limits<std::int64_t>::min();
    for (std::size_t i=0;i<shapes.size();++i) {
        const auto& s=shapes[i];
        std::int64_t score=0;
        if (s.trim) score=s.tris>kDense ? -2000000-s.tris : s.tris;
        else if (s.tris*kLeastShare<most) score=-1000000+s.tris;
        else score=s.tris>kDense ? 1000000-s.tris : 2000000+s.tris;
        if (score>bestScore || (score==bestScore && s.layer<shapes[best].layer)) { bestScore=score; best=i; }
    }
    return best;
}

struct WornPart { const void* item; const void* part; std::uint64_t print; bool hidden; };
inline std::uint64_t secondCopies(std::span<const WornPart> worn) {
    std::uint64_t hide=0;
    for (std::size_t i=1;i<worn.size() && i<64;++i) {
        const auto& w=worn[i];
        if (!w.item || !w.part || w.hidden) continue;
        for (std::size_t j=0;j<i;++j) {
            const auto& k=worn[j];
            if (k.hidden || (hide>>j&1) || k.item!=w.item || !k.part || k.part==w.part || k.print!=w.print) continue;
            hide|=1ull<<i;
            break;
        }
    }
    return hide;
}

inline std::uint32_t previousCloak(std::span<const std::uint32_t> events,
                                   std::uint32_t cape, std::uint32_t pelt) {
    if (!cape || !pelt || cape==pelt) return 0;
    for (auto i=events.rbegin();i!=events.rend();++i) {
        if (*i==pelt) return cape;
        if (*i==cape) return pelt;
    }
    return 0;
}

template<class List, class Step>
void step(const List& cloaks,bool contacts,Step run) {
    constexpr int pelt=57-30, cape=46-30;
    const auto end=cloaks.size();
    auto outer=end,inner=end;
    if (contacts && end>=2) {
        for (std::size_t i=0;i<end;++i) {
            const auto& c=cloaks[i];
            if (!c || !c->ready || c->builtIn || c->frozen || c->rigMode) continue;
            if (c->bipedSlot==pelt) outer=i;
            else if (inner==end || c->bipedSlot==cape) inner=i;
        }
    }
    const bool paired=inner!=end && outer!=end;
    for (std::size_t i=0;i<end;++i) {
        if (paired && i==outer) continue;
        if (cloaks[i] && cloaks[i]->ready) run(*cloaks[i],paired && i==inner,false);
    }
    if (paired) run(*cloaks[outer],false,true);
}
}
