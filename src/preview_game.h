// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "config.h"
#include "preview_run.h"

#include <functional>
#include <string>
#include <vector>

namespace dcp::detect { struct CloakGroup; }

namespace dcp::bridge {
struct PreviewBody {
    std::function<bool(const char* bone, dc::M34& out)> bind;
    RE::NiAVObject* armour = nullptr;
    const char* model = nullptr;
    bool female = false;
    float weight = 1.0f;
    bool tinted = false;
    float tint[3]{};
};
bool PlaceInBind(RE::BSTriShape* shape, const PreviewBody& body, dc::M34& out);

bool ReadPreviewPiece(RE::BSTriShape* shape, const PreviewBody& body, const RE::TESModelTextureSwap* swap, RE::BGSTextureSet* skin, dc::preview::Armour& out);

bool ReadPreviewCape(const detect::CloakGroup& group, const std::vector<const RE::TESModelTextureSwap*>& swaps, const PreviewBody& body,
                     bool fitted, const Config& cfg, dc::preview::Cape& out, std::string& why);

ID3D11ShaderResourceView* PictureOf(const dc::preview::Look& look);

}

namespace dcp::shell {
void PreviewShapes(RE::NiAVObject* model, bool leaveCapes, const Config& cfg, std::vector<RE::NiPointer<RE::BSTriShape>>& out);

std::function<void(dc::preview::Armour&)> ReadPreviewShell(const std::vector<RE::NiPointer<RE::BSTriShape>>& shapes,
                                                           const std::vector<RE::NiPointer<RE::BSTriShape>>& worn,
                                                           const bridge::PreviewBody& body, const dc::M34* bind, dc::preview::Armour& out);
}

namespace dcp::world {
void BindLimbs(const std::function<bool(const char*, dc::M34&)>& bind, bool female, std::vector<dc::Capsule>& out);
}

namespace dcp::preview {
void Load(std::uint64_t ticket, std::uint32_t cape, bool builtIn, std::uint32_t armour, bool fitted, const Config& cfg);

void* Paint(const dc::preview::Frame& frame, const dc::preview::View& view, unsigned width, unsigned height, std::string& why);
}
