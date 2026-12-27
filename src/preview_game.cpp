// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "preview_game.h"

#include "cloak_detect.h"
#include "cloak_layers.h"
#include "torso_shell.h"

#include <algorithm>
#include <cctype>

namespace dcp::preview {
namespace {
using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;

std::string Lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = char(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

RE::NiPointer<RE::NiNode> Demand(const std::string& model) {
    RE::BSModelDB::DBTraits::ArgsType args{};
    RE::NiPointer<RE::NiNode> root;
    auto r = RE::BSModelDB::Demand(model.c_str(), root, args);
    if (r != RE::BSResource::ErrorCode::kNone || !root) r = RE::BSModelDB::Demand(("meshes\\" + model).c_str(), root, args);
    return r == RE::BSResource::ErrorCode::kNone ? root : RE::NiPointer<RE::NiNode>();
}

struct Wearer {
    RE::TESRace* race = nullptr;
    int sex = 0;
    float weight = 1.0f;
    std::unordered_map<std::string, dc::M34> bones;
    dc::M34 axis[dc::TorsoShell::kBones]{};
};

void Bones(RE::NiAVObject* o, const RE::NiTransform& up, int depth, std::unordered_map<std::string, dc::M34>& out) {
    if (!o || depth > 40) return;
    const RE::NiTransform at = up * o->local;
    if (const char* name = o->name.c_str(); name && *name) {
        dc::M34 m{};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) m.m[r][c] = at.rotate.entry[r][c] * at.scale;
        m.m[0][3] = at.translate.x;
        m.m[1][3] = at.translate.y;
        m.m[2][3] = at.translate.z;
        if (dc::finiteM(m)) out.emplace(Lower(name), m);
    }
    if (auto* n = o->AsNode())
        for (auto& c : n->GetChildren()) Bones(c.get(), at, depth + 1, out);
}

bool ReadWearer(Wearer& w, std::string& why) {
    auto* player = RE::PlayerCharacter::GetSingleton();
    auto* base = player ? player->GetActorBase() : nullptr;
    w.race = player ? player->GetRace() : nullptr;
    if (!base || !w.race) { why = "Load a game first."; return false; }
    w.sex = base->GetSex() == RE::SEX::kFemale ? 1 : 0;
    w.weight = std::clamp(base->weight * .01f, 0.0f, 1.0f);
    const char* model = w.race->skeletonModels[w.sex].GetModel();
    const auto root = model && *model ? Demand(model) : RE::NiPointer<RE::NiNode>();
    if (!root) { why = "The skeleton of your character was not found."; return false; }
    Bones(root.get(), RE::NiTransform(), 0, w.bones);
    constexpr const char* kAxis[] = {"npc pelvis [pelv]", "npc spine [spn0]", "npc spine1 [spn1]", "npc spine2 [spn2]", "npc neck [neck]", "npc head [head]"};
    static_assert(std::size(kAxis) == dc::TorsoShell::kBones);
    for (std::size_t i = 0; i < std::size(kAxis); ++i) {
        const auto it = w.bones.find(kAxis[i]);
        if (it == w.bones.end()) { why = "Your character has no human skeleton."; return false; }
        w.axis[i] = it->second;
    }
    return true;
}

struct Part {
    RE::NiPointer<RE::NiNode> model;
    const RE::TESModelTextureSwap* file = nullptr;
};

bool ReadPart(RE::TESObjectARMA* addon, const Wearer& w, Part& out) {
    const auto* file = &addon->bipedModels[w.sex];
    const char* model = file->GetModel();
    if (!model || !*model) {
        file = &addon->bipedModels[1 - w.sex];
        model = file->GetModel();
    }
    if (!model || !*model) return false;
    std::string path = model;
    const auto low = Lower(path);
    if (low.ends_with("_1.nif") || low.ends_with("_0.nif")) {
        path[path.size() - 5] = w.weight >= .5f ? '1' : '0';
        out.model = Demand(path);
        if (!out.model) path = model;
    }
    if (!out.model) out.model = Demand(path);
    out.file = file;
    return out.model != nullptr;
}

std::vector<RE::TESObjectARMA*> Addons(const RE::TESObjectARMO* item, const Wearer& w) {
    std::vector<RE::TESObjectARMA*> out;
    for (int hop = 0; item && item->armorAddons.empty() && item->templateArmor && hop < 4; ++hop) item = item->templateArmor;
    if (!item) return out;
    for (auto* a : item->armorAddons) if (a && !a->IsDeleted() && a->IsValidRace(w.race)) out.push_back(a);
    return out;
}

struct Pieces {
    std::vector<RE::NiPointer<RE::BSTriShape>> all, worn;
    std::vector<const RE::TESModelTextureSwap*> swaps;
    std::vector<RE::BGSTextureSet*> skins;
    std::vector<bool> mannequin, bareSkin;
};

bool Anatomy(std::string_view name) {
    for (const auto* word : {"genital", "schlong", "penis", "scrotum", "testicle", "vagina", "vulva"})
        if (name.find(word) != std::string_view::npos) return true;
    return false;
}

bool BodySkin(RE::BSTriShape* shape, std::string_view name) {
    auto* lit = netimmerse_cast<RE::BSLightingShaderProperty*>(shape->GetGeometryRuntimeData().shaderProperty.get());
    if (lit && lit->material) {
        using F = RE::BSShaderMaterial::Feature;
        const auto f = lit->material->GetFeature();
        if (f == F::kFaceGen || f == F::kFaceGenRGBTint) return true;
    }
    return dc::layers::referenceBody(shape->name.c_str()) || name == "body" || name == "unp" ||
           name.starts_with("femalebody") || name.starts_with("malebody");
}

void Add(Pieces& to, const Part& part, RE::BGSTextureSet* skin, bool body, bool leaveCapes, const Config& cfg, bool bare = false) {
    if (const char* path = part.file->GetModel()) {
        const std::string_view file(path);
        if (Anatomy(Lower(file.substr(file.find_last_of("\\/") + 1)))) return;
    }
    std::vector<RE::NiPointer<RE::BSTriShape>> shapes;
    shell::PreviewShapes(part.model.get(), leaveCapes, cfg, shapes);
    for (auto& s : shapes) {
        const auto name = Lower(s->name.c_str() ? s->name.c_str() : "");
        if (Anatomy(name)) continue;
        const bool mannequin = bare ? body : BodySkin(s.get(), name);
        to.all.push_back(s);
        to.swaps.push_back(part.file);
        to.skins.push_back(mannequin ? nullptr : skin);
        to.mannequin.push_back(mannequin);
        to.bareSkin.push_back(bare);
        if (body && !mannequin) to.worn.push_back(std::move(s));
    }
}

std::string Plain(const std::string& why) {
    if (why.find("Spine2") != std::string::npos) return "This cape does not hang on the back of your character.";
    return "The mod found no cloth on this cape that it can move.";
}

std::string Read(std::uint32_t capeId, bool builtIn, std::uint32_t armourId, bool fitted, const Config& cfg, Models& out) {
    std::string why;
    auto w = std::make_shared<Wearer>();
    if (!ReadWearer(*w, why)) return why;
    auto* capeItem = RE::TESForm::LookupByID<RE::TESObjectARMO>(capeId);
    auto* armourItem = armourId ? RE::TESForm::LookupByID<RE::TESObjectARMO>(armourId) : nullptr;
    if (!capeItem) return "This cape is not in the game any more.";

    bridge::PreviewBody body;
    body.bind = [w](const char* bone, dc::M34& at) {
        const auto it = bone ? w->bones.find(Lower(bone)) : w->bones.end();
        if (it == w->bones.end()) return false;
        at = it->second;
        return true;
    };
    body.female = w->sex == 1;
    body.weight = w->weight;
    auto* player = RE::PlayerCharacter::GetSingleton();
    if (const auto& tone = player->GetActorBase()->bodyTintColor; tone.red || tone.green || tone.blue) {
        body.tinted = true;
        body.tint[0] = tone.red / 255.0f;
        body.tint[1] = tone.green / 255.0f;
        body.tint[2] = tone.blue / 255.0f;
    }
    std::vector<RE::TESObjectARMA*> bare;
    if (auto* skin = player->GetSkin()) bare = Addons(skin, *w);
    RE::BGSTextureSet* torso = nullptr;
    for (auto* addon : bare) if (!torso && addon->HasPartOf(Slot::kBody)) torso = addon->skinTextures[w->sex];

    std::vector<Part> capeParts;
    detect::CloakGroup group;
    std::vector<const RE::TESModelTextureSwap*> swaps;
    std::uint32_t covered = 0;
    const auto capeAddons = Addons(capeItem, *w);

    if (builtIn && capeItem->HasPartOf(Slot::kModChestPrimary) && std::ranges::any_of(capeAddons, [](const auto* a) {
            return a->HasPartOf(Slot::kModChestPrimary) && !a->HasPartOf(Slot::kBody);
        })) builtIn = false;

    const bool apart = !builtIn && std::ranges::any_of(capeAddons, [](const auto* a) { return !a->HasPartOf(Slot::kBody); });
    std::vector<const RE::TESObjectARMA*> used;
    for (auto* addon : capeAddons) {
        Part part;
        const bool onBody = addon->HasPartOf(Slot::kBody);
        if (builtIn ? !onBody : onBody && apart) continue;
        if (!ReadPart(addon, *w, part)) continue;
        if (!detect::ModelCape(part.model.get(), builtIn, cfg, group)) continue;
        std::erase_if(group.shapes, [](const auto& shape) {
            const auto name = Lower(shape->name.c_str() ? shape->name.c_str() : "");
            return Anatomy(name) || BodySkin(shape.get(), name);
        });
        if (group.shapes.size() == swaps.size()) continue;
        swaps.resize(group.shapes.size(), part.file);
        capeParts.push_back(std::move(part));
        if (builtIn) continue;

        covered |= (std::uint32_t(addon->GetSlotMask().underlying()) | std::uint32_t(capeItem->GetSlotMask().underlying())) & std::uint32_t(Slot::kTail);
        used.push_back(addon);
    }
    if (group.shapes.empty()) return "The model of this cape was not found, or it has no cloth.";
    group.item = builtIn ? nullptr : capeItem;
    group.label = capeItem->GetName() ? capeItem->GetName() : "";

    Pieces load;
    std::vector<Part> parts;
    if (armourItem) {
        for (auto* addon : Addons(armourItem, *w)) {
            Part part;
            if (std::ranges::find(used, addon) != used.end() || !ReadPart(addon, *w, part)) continue;
            const bool isBody = addon->HasPartOf(Slot::kBody);

            Add(load, part, torso, isBody, isBody && builtIn, cfg);
            if (isBody && !body.armour) {
                body.armour = part.model.get();
                body.model = part.file->GetModel();
            }
            covered |= std::uint32_t(addon->GetSlotMask().underlying());
            parts.push_back(std::move(part));
        }
        if (load.all.empty() && armourItem != capeItem) return "The model of this armour was not found.";
    }
    for (auto* addon : bare) {
        const auto slots = std::uint32_t(addon->GetSlotMask().underlying());

        constexpr auto visible = std::uint32_t(Slot::kBody) | std::uint32_t(Slot::kHands) | std::uint32_t(Slot::kForearms) |
                                 std::uint32_t(Slot::kFeet) | std::uint32_t(Slot::kCalves) | std::uint32_t(Slot::kTail);
        if (!(slots & visible) || (slots & covered) || (slots & std::uint32_t(Slot::kHead))) continue;
        Part part;
        if (!ReadPart(addon, *w, part)) continue;
        Add(load, part, addon->skinTextures[w->sex], addon->HasPartOf(Slot::kBody), false, cfg, true);
        parts.push_back(std::move(part));
    }

    auto cape = std::make_shared<dc::preview::Cape>();
    if (!bridge::ReadPreviewCape(group, swaps, body, fitted, cfg, *cape, why)) return Plain(why);
    if (!cape->shapes.empty()) {
        const auto& sh = cape->shapes[0].in;
        cape->hasNeckHole = dc::detectNeckHole(sh.pos, sh.hood, sh.cowl);
    }
    if (!load.all.empty()) {
        auto armour = std::make_shared<dc::preview::Armour>();
        armour->draw.wholeCloth = GetModuleHandleW(L"GPUSMPPhysicsNG.dll") != nullptr;
        for (std::size_t i = 0; i < load.all.size(); ++i) {
            if (!bridge::ReadPreviewPiece(load.all[i].get(), body, load.swaps[i], load.skins[i], *armour))
                spdlog::info("preview: '{}' is left out, its vertices could not be read", load.all[i]->name.c_str() ? load.all[i]->name.c_str() : "?");
            else if (load.mannequin[i]) {
                auto& look = armour->looks.back();
                look = {};
                look.mannequin = true;
            } else if (load.bareSkin[i]) armour->looks.back().pickable = false;
        }
        auto bake = shell::ReadPreviewShell(load.all, load.worn, body, w->axis, *armour);
        out.finish = [bake = std::move(bake), armour] { bake(*armour); };
        out.armour = std::move(armour);
    }
    for (int i = 0; i < dc::TorsoShell::kBones; ++i) out.figure.bind[i] = w->axis[i];
    world::BindLimbs(body.bind, body.female, out.figure.limbs);
    out.cape = std::move(cape);
    return {};
}

}

void Load(std::uint64_t ticket, std::uint32_t cape, bool builtIn, std::uint32_t armour, bool fitted, const Config& cfg) {
    Models models;
    const auto t0 = std::chrono::steady_clock::now();
    auto why = Read(cape, builtIn, armour, fitted, cfg, models);
    const float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    spdlog::info("preview: cape [{:08X}] over [{:08X}], read in {:.1f} ms{}{}", cape, armour, ms, why.empty() ? "" : ": ", why);
    if (why.empty()) Give(ticket, std::move(models));
    else Fail(ticket, std::move(why));
}

void* Paint(const dc::preview::Frame& frame, const dc::preview::View& view, unsigned width, unsigned height, std::string& why) {
    static auto* painter = new dc::preview::Painter();
    static const auto compile = [] {
        HMODULE lib = ::LoadLibraryW(L"d3dcompiler_47.dll");
        return lib ? reinterpret_cast<dc::preview::Painter::CompileFn>(::GetProcAddress(lib, "D3DCompile")) : nullptr;
    }();
    auto* renderer = RE::BSGraphics::Renderer::GetSingleton();
    if (!renderer || !compile) { why = "No picture can be drawn here."; return nullptr; }
    const auto& rd = renderer->GetRuntimeData();
    auto* dev = reinterpret_cast<ID3D11Device*>(rd.forwarder);
    auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(rd.context);
    if (!dev || !ctx) { why = "No picture can be drawn here."; return nullptr; }
    if (!painter->paint(dev, ctx, compile, frame, view, &bridge::PictureOf, width, height, why)) {
        static std::string logged;
        if (logged != why) { logged = why; spdlog::warn("preview: {}", why); }
        why = "The picture could not be drawn. DynamicCloaks.log has the details.";
        return nullptr;
    }
    return painter->picture();
}

}
