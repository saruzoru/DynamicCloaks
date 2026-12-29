// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <span>
#include <string>
#include <string_view>

namespace dcp::filter {
using Words = std::span<const std::string>;

inline std::string searchable(const char* text, Words ignored) {
    std::string result(text ? text : "");
    for (char& ch : result) if (ch >= 'A' && ch <= 'Z') ch = char(ch + ('a' - 'A'));
    for (const auto& word : ignored) {
        if (word.empty()) continue;
        for (auto pos = result.find(word); pos != std::string::npos; pos = result.find(word, pos + word.size()))
            result.replace(pos, word.size(), word.size(), ' ');
    }
    return result;
}

inline bool capeWord(std::string_view s, bool shoulder = false) {
    return s.contains("cloak") || s.contains("cloack") || s.contains("cape") || s.contains("mantle") ||
           (shoulder && (s.contains("pelt") || s.contains("fur")));
}

inline bool allowNameFallback(int slot) {
    switch (slot) {
    case 0: case 1: case 2: case 3: case 4:
    case 7: case 8: case 9:
    case 11: case 12: case 13:
        return false;
    default:
        return true;
    }
}

inline bool wornCape(const char* name, const char* editorID, int slot, bool cloakSlot, Words ignored) {
    if (!cloakSlot && !allowNameFallback(slot)) return false;
    const auto label = searchable(name, ignored);
    if (label.contains("shield") && !capeWord(label)) return false;
    const auto id = searchable(editorID, ignored);
    if (cloakSlot) {
        const auto collar = [](std::string_view s) {
            return s.contains("fur collar") || s.contains("fur_collar") || s.contains("furcollar");
        };
        return !(collar(label) || collar(id)) || capeWord(label) || capeWord(id);
    }
    if (label.contains("tail") || id.contains("tail")) return false;
    return capeWord(label, slot == 27) || capeWord(id, slot == 27);
}

}
