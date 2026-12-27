// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "menu.h"
#include "preview_draw.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace dcp::menu::ui {
struct Item {
    std::uint32_t id = 0;
    std::string name, plugin;
    std::string key;
    std::string search;
    std::string mod, type;
    bool builtIn = false;
    bool variant = false;
    bool unlisted = false;
};

struct WornCape {
    Item item;
    bool builtIn = false;
    bool layered = false;
    bool ownPhysics = false;
    bool usable = false;
    std::string excludedBy;
};

struct Worn {
    bool known = false;
    bool inGame = false;
    std::vector<WornCape> capes;
    bool hasArmour = false;
    Item armour;
};

struct Lists {
    std::vector<Item> capes, armours;
    std::unordered_map<std::string, std::string> names;
};

struct Game {
    bool (*readWorn)() = nullptr;
    bool (*readLists)() = nullptr;
    bool (*wear)(std::uint32_t cape, std::uint32_t armour) = nullptr;
    std::string (*motionVectors)() = nullptr;
    std::string (*loadGuard)() = nullptr;

    bool (*loadPreview)(std::uint64_t ticket, std::uint32_t cape, bool builtIn, std::uint32_t armour, bool fitted) = nullptr;

    void* (*paint)(const dc::preview::Frame&, const dc::preview::View&, unsigned width, unsigned height, std::string& why) = nullptr;
};

enum class Tone { Good, Note, Bad, Plain };
struct Status {
    Tone tone = Tone::Plain;
    std::string line, detail;
};

Status StatusOf(const WornCape& cape, const Worn& worn, const Config& cfg, const LiveStats& live, bool frozen);

struct Page {
    const char* path;
    void (*render)();
};
extern const Page kPages[3];

using FindExport = void* (*)(const char* name);
bool LoadApi(FindExport find);

void Init(const Config& cfg, const Game& game);
void UseRules(const Config& cfg);
Config Edited();
void SetWorn(Worn worn);
void SetLists(Lists lists, std::string problem);
void SetWearResult(std::string text);
void SetStats(const LiveStats& s);
bool Poll(Config& out);
void Closed();

}
