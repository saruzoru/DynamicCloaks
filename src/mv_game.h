// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dcp::mvg {
struct Settings {
    bool on = true;
    bool debug = false;
};
void Apply(const Settings& s);

void Prepare();

void NoteGameThread();

struct ShapeDesc {
    void* vb = nullptr;
    std::string label;
    bool player = false;
    std::uint32_t vertexCount = 0, stride = 0;
    bool posFloat = true;
    const std::uint8_t* bytes = nullptr;
    std::vector<std::uint32_t> indices;
    std::vector<std::uint32_t> boneIdx;
    std::vector<float> weights;
    std::vector<RE::NiPointer<RE::NiAVObject>> bones;
    std::vector<RE::NiTransform> skinToBone;
};

enum class RegResult {
    kOk,
    kFull,
    kNever,
};

RegResult Register(ShapeDesc&& d);
void Unregister(void* vb);

bool Registered(void* vb);

void NoteUpload(void* vb, const std::uint8_t* bytes, std::uint32_t size);

void HookEntry();
void HookExit();

std::string Summary();

std::string StatusText();

}
