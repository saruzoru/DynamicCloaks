// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include <string_view>
#include <cstdint>
#include <span>

namespace dc::layers {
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
    return is("3ba") || is("3bbb") || is("cbbe") || is("himbo");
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
