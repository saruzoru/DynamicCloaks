// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "world.h"
#include "preview_game.h"
#include "wet_time.h"

#include <cctype>
#include <string_view>
#include <utility>

namespace dcp::world {
namespace {
constexpr const char* kBoneNames[] = {
    "NPC Spine2 [Spn2]",     "NPC Spine1 [Spn1]",     "NPC L Butt",           "NPC R Butt",
    "NPC Spine [Spn0]",      "NPC Pelvis [Pelv]",     "NPC L UpperArm [LUar]", "NPC R UpperArm [RUar]",
    "NPC L Forearm [LLar]",  "NPC R Forearm [RLar]",  "NPC L Hand [LHnd]",    "NPC R Hand [RHnd]",
    "NPC L Thigh [LThg]",    "NPC R Thigh [RThg]",    "NPC L Calf [LClf]",    "NPC R Calf [RClf]",
    "NPC L Foot [Lft ]",     "NPC R Foot [Rft ]",
};
static_assert(std::size(kBoneNames) == kBodyBoneCount, "kBodyBoneCount (world.h) must match kBoneNames");

constexpr std::uint8_t Bone(std::string_view name) {
    for (std::size_t i = 0; i < std::size(kBoneNames); ++i) {
        if (name == kBoneNames[i]) return std::uint8_t(i);
    }
    return 0xFF;
}

struct SphereDef {
    std::uint8_t bone;
    dc::V3 local;
    float rFemale, rMale;
    std::uint8_t flags;
};
struct CapsuleDef {
    std::uint8_t boneA;
    dc::V3 localA;
    std::uint8_t boneB;
    dc::V3 localB;
    float rFemale, rMale;
    std::uint8_t flags;
};

constexpr float kMaxLegArmour = 16.0f;
constexpr float kMaxArmArmour = 12.0f;

constexpr SphereDef kSpheres[] = {
    {Bone("NPC Spine2 [Spn2]"),     {0.0f,  1.34f, 10.52f}, 7.6f, 8.4f, dc::kColTorso},
    {Bone("NPC Spine1 [Spn1]"),     {0.0f,  2.55f,  6.32f}, 7.4f, 7.9f, dc::kColTorso},
    {Bone("NPC L Butt"),            {0.0f,  0.00f,  0.00f}, 6.4f, 6.0f, dc::kColLeg},
    {Bone("NPC R Butt"),            {0.0f,  0.00f,  0.00f}, 6.4f, 6.0f, dc::kColLeg},
};

constexpr CapsuleDef kCapsules[] = {
    {Bone("NPC Spine1 [Spn1]"),     {0.0f, 2.55f, 6.32f},  Bone("NPC Spine2 [Spn2]"),    {0.0f, 1.34f, 10.52f}, 7.4f, 8.1f, dc::kColTorso},
    {Bone("NPC Spine [Spn0]"),      {0.0f, 2.00f, 2.00f},  Bone("NPC Spine1 [Spn1]"),    {0.0f, 2.55f,  6.32f}, 7.5f, 8.0f, dc::kColTorso},
    {Bone("NPC Pelvis [Pelv]"),     {0.0f,-1.00f, 0.00f},  Bone("NPC Spine [Spn0]"),     {0.0f, 2.00f,  2.00f}, 8.2f, 8.5f, dc::kColTorso},
    {Bone("NPC L UpperArm [LUar]"), {0, 0, 0},             Bone("NPC L Forearm [LLar]"), {0, 0, 0},             3.4f, 4.0f, dc::kColArm | dc::kColLimb},
    {Bone("NPC R UpperArm [RUar]"), {0, 0, 0},             Bone("NPC R Forearm [RLar]"), {0, 0, 0},             3.4f, 4.0f, dc::kColArm | dc::kColLimb},
    {Bone("NPC L Forearm [LLar]"),  {0, 0, 0},             Bone("NPC L Hand [LHnd]"),    {0, 0, 0},             2.7f, 3.2f, dc::kColArm | dc::kColLimb},
    {Bone("NPC R Forearm [RLar]"),  {0, 0, 0},             Bone("NPC R Hand [RHnd]"),    {0, 0, 0},             2.7f, 3.2f, dc::kColArm | dc::kColLimb},
    {Bone("NPC L Thigh [LThg]"),    {0, 0, 0},             Bone("NPC L Calf [LClf]"),    {0, 0, 0},             6.6f, 7.0f, dc::kColLeg | dc::kColLimb},
    {Bone("NPC R Thigh [RThg]"),    {0, 0, 0},             Bone("NPC R Calf [RClf]"),    {0, 0, 0},             6.6f, 7.0f, dc::kColLeg | dc::kColLimb},
    {Bone("NPC L Calf [LClf]"),     {0, 0, 0},             Bone("NPC L Foot [Lft ]"),    {0, 0, 0},             4.3f, 4.7f, dc::kColLeg | dc::kColLimb},
    {Bone("NPC R Calf [RClf]"),     {0, 0, 0},             Bone("NPC R Foot [Rft ]"),    {0, 0, 0},             4.3f, 4.7f, dc::kColLeg | dc::kColLimb},
};

constexpr bool AllBonesKnown() {
    for (const auto& s : kSpheres) {
        if (s.bone >= kBodyBoneCount) return false;
    }
    for (const auto& c : kCapsules) {
        if (c.boneA >= kBodyBoneCount || c.boneB >= kBodyBoneCount) return false;
    }
    return true;
}
static_assert(AllBonesKnown(), "kSpheres / kCapsules name a bone missing from kBoneNames");

std::mutex g_hitMx;
std::unordered_map<RE::FormID, dc::V3> g_kicks;

class HitSink : public RE::BSTEventSink<RE::TESHitEvent> {
public:
    RE::BSEventNotifyControl ProcessEvent(const RE::TESHitEvent* e, RE::BSTEventSource<RE::TESHitEvent>*) override {
        if (!e || !e->target) return RE::BSEventNotifyControl::kContinue;
        auto* tgt = e->target.get()->As<RE::Actor>();
        if (!tgt) return RE::BSEventNotifyControl::kContinue;
        dc::V3 dir{};
        if (auto* src = e->cause.get(); src && src != tgt) {
            const auto a = src->GetPosition(), b = tgt->GetPosition();
            dir = {b.x - a.x, b.y - a.y, 0.0f};
        }
        float l = dc::len(dir);
        if (l < 1e-3f) {
            const float yaw = tgt->GetAngleZ();
            dir = {-std::sin(yaw), -std::cos(yaw), 0.0f};
            l = 1.0f;
        }
        float spd = 140.0f;
        if (e->flags.any(RE::TESHitEvent::Flag::kPowerAttack)) spd *= 1.8f;
        if (e->flags.any(RE::TESHitEvent::Flag::kBashAttack)) spd *= 1.4f;
        if (e->flags.any(RE::TESHitEvent::Flag::kHitBlocked)) spd *= 0.5f;
        std::lock_guard lk(g_hitMx);
        auto& k = g_kicks[tgt->GetFormID()];
        k += dir * (spd / l) + dc::V3{0.0f, 0.0f, spd * 0.15f};
        const float kl = dc::len(k);
        if (kl > 550.0f) k *= 550.0f / kl;
        if (g_kicks.size() > 64) g_kicks.clear();
        return RE::BSEventNotifyControl::kContinue;
    }
};
HitSink g_hitSink;

float SafeBoneScale(RE::NiAVObject* b) {
    return b && std::isfinite(b->world.scale) ? std::clamp(b->world.scale, 0.5f, 2.0f) : 1.0f;
}

dc::V3 WorldPt(RE::NiAVObject* bone, const dc::V3& local) {
    const auto& w = bone->world;
    const RE::NiPoint3 p = w.rotate * RE::NiPoint3(local.x * w.scale, local.y * w.scale, local.z * w.scale);
    return {w.translate.x + p.x, w.translate.y + p.y, w.translate.z + p.z};
}

float ArmourFactor(RE::Actor* actor, ActorEnvCache& cache) {
    if (!actor) return 0.0f;
    const auto& biped = actor->GetBiped(false);
    const RE::TESForm* bodyItem = biped ? biped->objects[int(RE::BIPED_OBJECT::kBody)].item : nullptr;
    const auto now = std::chrono::steady_clock::now();
    if (!cache.armourKnown || bodyItem != cache.armourItem || now - cache.armourAt > std::chrono::seconds(2)) {
        float f = 0.0f;
        if (auto* body = actor->GetWornArmor(RE::BGSBipedObjectForm::BipedObjectSlot::kBody))
            f = body->IsHeavyArmor() ? 1.0f : (body->IsLightArmor() ? 0.6f : 0.25f);
        cache.armourFactor = f;
        cache.armourItem = bodyItem;
        cache.armourAt = now;
        cache.armourKnown = true;
    }
    return cache.armourFactor;
}

float RainIntensity(RE::PlayerCharacter* player, float& snowShare) {
    snowShare = 0.0f;
    auto* cell = player ? player->GetParentCell() : nullptr;
    if (!cell || cell->IsInteriorCell()) return 0.0f;
    auto* sky = RE::Sky::GetSingleton();
    if (!sky || sky->mode.get() == RE::Sky::Mode::kInterior) return 0.0f;
    if (!sky->IsRaining() && !sky->IsSnowing()) return 0.0f;

    using F = RE::TESWeather::WeatherDataFlag;
    auto weatherPrecip = [](RE::TESWeather* w, float wWeight, bool isCurrent, bool& isSnow) -> float {
        isSnow = false;
        if (!w || wWeight <= 0.01f) return 0.0f;
        isSnow = w->data.flags.any(F::kSnow);
        if (!w->data.flags.any(F::kRainy) && !isSnow) return 0.0f;
        float density = 0.85f;
        if (auto* pd = w->precipitationData) {
            const std::uint32_t count = REL::Module::IsVR() ? pd->GetVRRuntimeData().data.size() : pd->GetRuntimeData().data.size();
            constexpr auto kDens = static_cast<std::uint32_t>(RE::BGSShaderParticleGeometryData::DataID::kParticleDensity);
            if (count > kDens) {
                const float d = pd->GetSettingValue(RE::BGSShaderParticleGeometryData::DataID::kParticleDensity).f;
                if (std::isfinite(d) && d > 0.01f) density = d;
            }
        }
        float fade = 1.0f;
        if (isCurrent && wWeight < 0.999f) {
            const float begin = float(w->data.precipitationBeginFadeIn) / 255.0f;
            if (wWeight <= begin) fade = begin > 0.01f ? std::clamp(wWeight / begin, 0.0f, 1.0f) : 0.0f;
        } else if (!isCurrent && wWeight < 0.999f) {
            const float end = float(w->data.precipitationEndFadeOut) / 255.0f;
            const float away = 1.0f - wWeight;
            if (end > 0.01f && away >= end) fade = std::clamp((1.0f - away) / std::max(1.0f - end, 0.05f), 0.0f, 1.0f);
            else fade = std::clamp(wWeight, 0.0f, 1.0f);
        }
        return std::clamp(density / 0.85f, 0.2f, 1.5f) * fade;
    };
    const float pct = std::clamp(sky->currentWeatherPct, 0.0f, 1.0f);
    bool sCur = false, sLast = false;
    const float iCur = weatherPrecip(sky->currentWeather, pct, true, sCur);
    const float iLast = weatherPrecip(sky->lastWeather, 1.0f - pct, false, sLast);
    float est = std::clamp(iCur + iLast, 0.0f, 1.5f);
    snowShare = est > 1e-4f ? std::clamp(((sCur ? iCur : 0.0f) + (sLast ? iLast : 0.0f)) / est, 0.0f, 1.0f) : 0.0f;
    return est;
}

dc::V3 WeatherWind(RE::PlayerCharacter* player) {
    auto* cell = player ? player->GetParentCell() : nullptr;
    if (!cell || cell->IsInteriorCell()) return {};
    auto* sky = RE::Sky::GetSingleton();
    if (!sky || sky->mode.get() == RE::Sky::Mode::kInterior) return {};

    auto sampleW = [](RE::TESWeather* w, float& spd, float& dirRad) {
        if (!w) { spd = 0.0f; dirRad = 0.0f; return; }

        spd = (float(w->data.windSpeed) / 255.0f) * 220.0f;
        dirRad = (float(w->data.windDirection) / 255.0f) * 6.2831853f;
    };
    const float pct = std::clamp(sky->currentWeatherPct, 0.0f, 1.0f);
    float s0 = 0, d0 = 0, s1 = 0, d1 = 0;
    sampleW(sky->currentWeather, s0, d0);
    sampleW(sky->lastWeather, s1, d1);
    const dc::V3 v0{std::sin(d0) * s0, std::cos(d0) * s0, 0.0f};
    const dc::V3 v1{std::sin(d1) * s1, std::cos(d1) * s1, 0.0f};
    return v0 * pct + v1 * (1.0f - pct);
}

bool RoofLayer(RE::COL_LAYER l, float& weight) {
    using L = RE::COL_LAYER;
    switch (l) {
    case L::kStatic: case L::kAnimStatic: case L::kTerrain: case L::kGround: case L::kProps: case L::kDebrisLarge:
        weight = 1.0f; return true;
    case L::kTrees:
        weight = 0.5f; return true;
    default:
        return false;
    }
}

struct SkyRays {
    RE::bhkWorld* world = nullptr;
    RE::NiPoint3 head{};
    float scale = 1.0f;
    RE::NiPoint3 dirs[5]{};
};

bool AimSkyRays(RE::PlayerCharacter* player, SkyRays& r) {
    auto* cell = player ? player->GetParentCell() : nullptr;
    auto* world = cell ? cell->GetbhkWorld() : nullptr;
    auto* root = player ? player->Get3D(false) : nullptr;
    if (!world || !root) return false;
    RE::NiPoint3 head = player->GetPosition() + RE::NiPoint3{0, 0, 115.0f};
    if (auto* h = root->GetObjectByName("NPC Head [Head]")) head = h->world.translate;
    head.z += 5.0f;

    RE::NiPoint3 rainUp{0.0f, 0.0f, 1.0f};
    const RE::NiPoint3 pdir = RE::Precipitation::GetDirection();
    const float plen = std::sqrt(pdir.x * pdir.x + pdir.y * pdir.y + pdir.z * pdir.z);
    if (std::isfinite(plen) && plen > 1e-3f) {
        rainUp = {-pdir.x / plen, -pdir.y / plen, -pdir.z / plen};
        if (rainUp.z < 0.5f) {
            rainUp.z = 0.5f;
            const float rl = std::sqrt(rainUp.x * rainUp.x + rainUp.y * rainUp.y + rainUp.z * rainUp.z);
            rainUp = rl > 1e-4f ? RE::NiPoint3{rainUp.x / rl, rainUp.y / rl, rainUp.z / rl} : RE::NiPoint3{0, 0, 1};
        }
    }
    const RE::NiPoint3 ref = std::fabs(rainUp.z) < 0.95f ? RE::NiPoint3{0, 0, 1} : RE::NiPoint3{1, 0, 0};
    RE::NiPoint3 right{rainUp.y * ref.z - rainUp.z * ref.y, rainUp.z * ref.x - rainUp.x * ref.z, rainUp.x * ref.y - rainUp.y * ref.x};
    const float rlen = std::sqrt(right.x * right.x + right.y * right.y + right.z * right.z);
    right = rlen > 1e-5f ? RE::NiPoint3{right.x / rlen, right.y / rlen, right.z / rlen} : RE::NiPoint3{1, 0, 0};
    const RE::NiPoint3 fwd{rainUp.y * right.z - rainUp.z * right.y, rainUp.z * right.x - rainUp.x * right.z, rainUp.x * right.y - rainUp.y * right.x};
    constexpr float kSinT = 0.2419219f, kCosT = 0.9702957f;

    r.world = world;
    r.head = head;
    r.scale = RE::bhkWorld::GetWorldScale();
    r.dirs[0] = rainUp;
    r.dirs[1] = rainUp * kCosT + right * kSinT;
    r.dirs[2] = rainUp * kCosT - right * kSinT;
    r.dirs[3] = rainUp * kCosT + fwd * kSinT;
    r.dirs[4] = rainUp * kCosT - fwd * kSinT;
    return true;
}

float BlockedAlong(const SkyRays& r, int d) {
    const RE::NiPoint3& head = r.head;
    const float s = r.scale;
    const RE::NiPoint3 to = head + r.dirs[d] * 4000.0f;
    float start = 0.0f;
    for (int k = 0; k < 6 && start < 1.0f; ++k) {
        const RE::NiPoint3 a = head + (to - head) * start;
        RE::bhkPickData pick{};
        pick.rayInput.from = RE::hkVector4(a.x * s, a.y * s, a.z * s, 0.0f);
        pick.rayInput.to = RE::hkVector4(to.x * s, to.y * s, to.z * s, 0.0f);
        pick.rayInput.filterInfo.filter = static_cast<std::uint32_t>(RE::COL_LAYER::kLOS);
        r.world->PickObject(pick);
        if (!pick.rayOutput.HasHit() || !pick.rayOutput.rootCollidable) break;
        float w = 0.0f;
        if (RoofLayer(pick.rayOutput.rootCollidable->GetCollisionLayer(), w)) return w;
        start = start + (1.0f - start) * pick.rayOutput.hitFraction + 15.0f / 4000.0f;
    }
    return 0.0f;
}

constexpr float kSkyDirEvery = 0.09f;
constexpr float kSkyDrySpell = 0.45f;
float g_skyBlocked[5] = {};
bool g_skyWhole = false;
int g_skyNext = 0;
float g_skyStep = 0.0f;
float g_skyDry = 0.0f;

float UpdateSkyExposure(RE::PlayerCharacter* player, float dt, bool raining) {
    if (!raining) {
        g_skyDry += dt;
        if (g_skyDry >= kSkyDrySpell) g_skyWhole = false;
        return 1.0f;
    }
    g_skyDry = 0.0f;
    if (!g_skyWhole) {
        SkyRays r;
        if (AimSkyRays(player, r)) {
            for (int d = 0; d < 5; ++d) g_skyBlocked[d] = BlockedAlong(r, d);
            g_skyWhole = true;
        } else {
            for (float& b : g_skyBlocked) b = 0.0f;
        }
        g_skyNext = 0;
        g_skyStep = 0.0f;
    } else if ((g_skyStep += dt) >= kSkyDirEvery) {
        g_skyStep = std::min(g_skyStep - kSkyDirEvery, kSkyDirEvery);
        SkyRays r;
        if (AimSkyRays(player, r)) {
            g_skyBlocked[g_skyNext] = BlockedAlong(r, g_skyNext);
            g_skyNext = (g_skyNext + 1) % 5;
        } else {
            for (float& b : g_skyBlocked) b = 0.0f;
            g_skyWhole = false;
        }
    }
    float blocked = 0.0f;
    for (const float b : g_skyBlocked) blocked += b;
    return std::clamp(1.0f - blocked / 5.0f, 0.0f, 1.0f);
}

bool LooksLikeFire(RE::TESBoundObject* base) {
    if (!base) return false;
    std::string s;
    if (auto* m = base->As<RE::TESModel>(); m && m->GetModel()) s = m->GetModel();
    if (const char* n = base->GetName(); n && *n) { s += '|'; s += n; }
    for (auto& ch : s) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    for (const char* no : {"firewood", "firefl", "firesalt", "fire salt", "fireproof", "fireball", "fireplacenofire", "unlit", "extinguish"})
        if (s.find(no) != std::string::npos) return false;
    for (const char* yes : {"fire", "brazier", "hearth", "campfire", "bonfire", "forge", "smelter"})
        if (s.find(yes) != std::string::npos) return true;
    return false;
}

constexpr std::size_t kMaxFireCache = 8192;
std::mutex g_fireMx;
std::unordered_map<RE::FormID, std::pair<const RE::TESBoundObject*, bool>> g_fireCache;

bool LooksLikeFireCached(RE::TESBoundObject* base) {
    if (!base) return false;
    const bool cacheable = !base->IsDynamicForm();
    const RE::FormID id = base->GetFormID();
    if (cacheable) {
        std::lock_guard lk(g_fireMx);
        if (const auto it = g_fireCache.find(id); it != g_fireCache.end() && it->second.first == base) {
            return it->second.second;
        }
    }
    const bool fire = LooksLikeFire(base);
    if (cacheable) {
        std::lock_guard lk(g_fireMx);
        if (g_fireCache.size() >= kMaxFireCache && !g_fireCache.contains(id)) g_fireCache.clear();
        auto& entry = g_fireCache[id];
        entry.first = base;
        entry.second = fire;
    }
    return fire;
}

float ScanHeat(RE::PlayerCharacter* player, float radius) {
    auto* tes = RE::TES::GetSingleton();
    if (!tes || !player) return 0.0f;
    const auto pp = player->GetPosition();
    float best = 0.0f;
    tes->ForEachReferenceInRange(player, radius, [&](RE::TESObjectREFR* ref) {
        if (!ref || ref == player || ref->IsDisabled() || ref->IsDeleted()) return RE::BSContainer::ForEachResult::kContinue;
        if (!LooksLikeFireCached(ref->GetBaseObject())) return RE::BSContainer::ForEachResult::kContinue;
        const auto rp = ref->GetPosition();
        const float d = std::sqrt((rp.x - pp.x) * (rp.x - pp.x) + (rp.y - pp.y) * (rp.y - pp.y) + (rp.z - pp.z) * (rp.z - pp.z));
        best = std::max(best, std::clamp(1.0f - d / radius, 0.0f, 1.0f));
        return RE::BSContainer::ForEachResult::kContinue;
    });
    return best;
}

float g_heatAge = 99.0f, g_heatVal = 0.0f;
dc::GameTimeTracker g_clock;

}

void RegisterEvents() {
    if (auto* src = RE::ScriptEventSourceHolder::GetSingleton()) {
        src->AddEventSink<RE::TESHitEvent>(&g_hitSink);
        spdlog::info("world: TESHitEvent sink registered");
    }
}

void ResetCaches() {
    std::lock_guard lk(g_fireMx);
    g_fireCache.clear();
    g_clock.reset();
    g_skyWhole = false;
    g_heatAge = 99.0f;
}

void UpdateGlobal(RE::PlayerCharacter* player, float dt, const Config& cfg, GlobalEnv& out) {
    out.windWorld = WeatherWind(player);
    out.windSpeed = dc::len(out.windWorld);
    float snow = 0.0f;
    out.rainIntensity = RainIntensity(player, snow);

    const float effRain = out.rainIntensity * (1.0f - 0.75f * snow);
    out.raining = effRain > 0.02f;
    out.rainIntensity = effRain;

    out.timeSkipSeconds = 0.0f;
    if (auto* cal = RE::Calendar::GetSingleton(); cal && cal->gameDaysPassed && cal->gameHour) {
        const float ts = cal->timeScale ? cal->timeScale->value : 20.0f;
        out.timeSkipSeconds = g_clock.step(cal->gameDaysPassed->value, cal->gameHour->value, ts, dt);
    }
    if (out.timeSkipSeconds > 0.0f) {
        g_skyWhole = false;
        g_heatAge = 99.0f;
        if (cfg.logVerbose) spdlog::info("world: game time skipped +{:.0f}s eq", out.timeSkipSeconds);
    }

    out.skyExposure = UpdateSkyExposure(player, dt, out.raining);

    g_heatAge += dt;
    if (g_heatAge >= 1.0f) {
        g_heatVal = ScanHeat(player, 320.0f);
        g_heatAge = 0.0f;
    }
    out.playerHeat = g_heatVal;
}

float UpdateActorWetness(RE::Actor* actor, bool isPlayer, ActorEnvCache& cache, float dt,
                         float underwaterShare, const GlobalEnv& env, const Config& cfg) {
    const float skip = std::exchange(cache.pendingWetSkip, 0.0f);
    if (!cfg.wetness || !actor) {
        cache.wetness = 0.0f;
        return 0.0f;
    }
    auto* cell = actor->GetParentCell();
    dc::WetParams wp;
    wp.enabled = cfg.wetness;
    wp.inInterior = cell && cell->IsInteriorCell();
    wp.raining = env.raining;
    wp.rainIntensity = env.rainIntensity;
    wp.skyExposure = env.skyExposure;
    wp.rainSoakTime = cfg.rainSoakTime;
    wp.rainMaxWet = cfg.rainMaxWet;
    wp.dryTime = cfg.dryTime;
    wp.heatBoost = isPlayer ? (1.0f + (cfg.fireDryBoost - 1.0f) * env.playerHeat) : 1.0f;
    cache.wetness = dc::stepWetness(cache.wetness, dt, skip, underwaterShare, wp);
    return cache.wetness;
}

void BindLimbs(const std::function<bool(const char*, dc::M34&)>& bind, bool female, std::vector<dc::Capsule>& out) {
    out.clear();
    dc::M34 at[kBodyBoneCount]{};
    bool known[kBodyBoneCount]{};
    for (std::size_t i = 0; i < kBodyBoneCount; ++i) known[i] = bind(kBoneNames[i], at[i]);
    for (const auto& s : kSpheres) {
        if (!known[s.bone]) continue;
        const dc::V3 p = at[s.bone].point(s.local);
        out.push_back({p, p, female ? s.rFemale : s.rMale, s.flags});
    }
    for (const auto& c : kCapsules)
        if (known[c.boneA] && known[c.boneB])
            out.push_back({at[c.boneA].point(c.localA), at[c.boneB].point(c.localB), female ? c.rFemale : c.rMale, c.flags});
}

void GatherBody(RE::Actor* actor, ActorEnvCache& cache, const Config& cfg, std::vector<dc::Capsule>& out,
                const float* legArmour) {
    out.clear();
    auto* root = actor ? actor->Get3D(false) : nullptr;
    if (!root) return;
    if (root != cache.root) {
        for (std::size_t i = 0; i < kBodyBoneCount; ++i) {
            RE::NiAVObject* o = root->GetObjectByName(RE::BSFixedString(kBoneNames[i]));
            cache.bones[i].reset(o);
        }
        cache.root = root;
    }
    auto* base = actor->GetActorBase();
    const bool female = base && base->GetSex() == RE::SEX::kFemale;
    const float pad = ArmourFactor(actor, cache) * cfg.armourFallbackPad;
    out.reserve(std::size(kSpheres) + std::size(kCapsules));

    for (const auto& s : kSpheres) {
        auto* b = cache.bones[s.bone].get();
        if (!b) continue;
        const float r = (female ? s.rFemale : s.rMale) * SafeBoneScale(b) + ((s.flags & dc::kColTorso) ? pad : pad * 0.4f);
        const dc::V3 p = WorldPt(b, s.local);
        if (dc::finite(p) && r > 0.2f) out.push_back({p, p, r, s.flags});
    }
    for (const auto& c : kCapsules) {
        auto* ba = cache.bones[c.boneA].get();
        auto* bb = cache.bones[c.boneB].get();
        if (!ba || !bb) continue;
        const float sc = 0.5f * (SafeBoneScale(ba) + SafeBoneScale(bb));
        float r = (female ? c.rFemale : c.rMale) * sc + ((c.flags & dc::kColTorso) ? pad : pad * 0.3f);
        if (legArmour) {
            const int leg = c.boneA == Bone("NPC L Thigh [LThg]")    ? 0
                          : c.boneA == Bone("NPC R Thigh [RThg]")    ? 1
                          : c.boneA == Bone("NPC L Calf [LClf]")     ? 2
                          : c.boneA == Bone("NPC R Calf [RClf]")     ? 3
                          : c.boneA == Bone("NPC L UpperArm [LUar]") ? 4
                          : c.boneA == Bone("NPC R UpperArm [RUar]") ? 5
                          : c.boneA == Bone("NPC L Forearm [LLar]")  ? 6
                          : c.boneA == Bone("NPC R Forearm [RLar]")  ? 7 : -1;
            const float cap = leg >= 4 ? kMaxArmArmour : kMaxLegArmour;
            if (leg >= 0 && legArmour[leg] > 0.0f) r = std::max(r, std::min(legArmour[leg], cap) * sc);
        }
        const dc::V3 pa = WorldPt(ba, c.localA);
        const dc::V3 pb = WorldPt(bb, c.localB);
        if (dc::finite(pa) && dc::finite(pb) && r > 0.2f) out.push_back({pa, pb, r, c.flags});
    }

    if (actor->IsOnMount()) {
        RE::NiPointer<RE::Actor> mount;
        auto* m3d = actor->GetMount(mount) && mount ? mount->Get3D(false) : nullptr;
        if (m3d != cache.mountRoot) {
            cache.mountRoot = m3d;
            static constexpr const char* kHorseBones[6] = {"HorseTail1", "HorsePelvis", "HorseSpine3",
                                                           "HorseLFemur", "HorseRFemur", "SaddleBone"};
            for (int k = 0; k < 6; ++k) cache.mountBones[k].reset(m3d ? m3d->GetObjectByName(RE::BSFixedString(kHorseBones[k])) : nullptr);
        }
        bool all = m3d != nullptr;
        dc::V3 p[6]{};
        for (int k = 0; k < 6 && all; ++k) {
            auto* b = cache.mountBones[k].get();
            all = b != nullptr;
            if (all) p[k] = {b->world.translate.x, b->world.translate.y, b->world.translate.z};
        }
        dc::Capsule caps[4];
        const int n = all ? dc::MountColliders(p[0], p[1], p[2], p[3], p[4], p[5], caps) : 0;
        for (int k = 0; k < n; ++k)
            if (dc::finite(caps[k].a) && dc::finite(caps[k].b)) out.push_back(caps[k]);
    } else if (cache.mountRoot) {
        cache.mountRoot = nullptr;
        for (auto& b : cache.mountBones) b.reset();
    }
}

void GatherWorldPlanes(RE::Actor* actor, ActorEnvCache& cache, float dt, const Config& cfg, float torsoZ, std::vector<dc::Plane>& out) {
    out.clear();
    if (!cfg.worldPlanes || !actor) return;

    RE::NiPointer<RE::Actor> mount;
    const bool seated = actor->IsOnMount();
    if (seated != cache.mountedPlanes) {
        cache.planeTimer = 99.f;
        cache.cachedPlanes.clear();
        cache.mountedPlanes = seated;
    }
    if (seated && (!actor->GetMount(mount) || !mount)) return;
    const auto ap = mount ? mount->GetPosition() : actor->GetPosition();
    const bool changing=actor->GetActorRuntimeData().boolFlags.any(RE::Actor::BOOL_FLAGS::kGettingOnOffMount);
    if ((seated && !(torsoZ-ap.z>55.f)) || (!seated && changing && torsoZ-ap.z<36.f)) {
        cache.planeTimer=99.f;
        cache.cachedPlanes.clear();
        return;
    }
    const dc::V3 curPos{ap.x, ap.y, ap.z};
    cache.planeTimer += dt;
    if (cache.planeTimer < 0.25f && dc::len(curPos - cache.lastPlanePos) < 12.0f) {
        out = cache.cachedPlanes;
        return;
    }
    cache.planeTimer = 0.0f;
    cache.lastPlanePos = curPos;
    cache.cachedPlanes.clear();

    auto* cell = actor->GetParentCell();
    auto* world = cell ? cell->GetbhkWorld() : nullptr;
    if (!world) return;
    const float s = RE::bhkWorld::GetWorldScale();

    const RE::NiPoint3 from{ap.x, ap.y, ap.z + 22.0f};
    const RE::NiPoint3 to{ap.x, ap.y, ap.z - 30.0f};
    RE::bhkPickData pick{};
    pick.rayInput.from = RE::hkVector4(from.x * s, from.y * s, from.z * s, 0.0f);
    pick.rayInput.to = RE::hkVector4(to.x * s, to.y * s, to.z * s, 0.0f);
    pick.rayInput.filterInfo.filter = static_cast<std::uint32_t>(RE::COL_LAYER::kLOS);
    world->PickObject(pick);
    if (pick.rayOutput.HasHit()) {
        const float zHit = from.z + (to.z - from.z) * pick.rayOutput.hitFraction;
        const auto n = pick.rayOutput.normal;
        dc::V3 nv = dc::unitOr({n.quad.m128_f32[0], n.quad.m128_f32[1], n.quad.m128_f32[2]}, {0, 0, 1});
        if (nv.z > 0.7f && zHit <= ap.z + 8.0f) {
            cache.cachedPlanes.push_back({{ap.x, ap.y, zHit}, nv, 80.0f});
        } else {
            ++cache.planeRejects;
        }
    }

    cache.cachedPlanes.push_back({{ap.x, ap.y, std::min(ap.z + 1.0f, torsoZ - 8.0f)}, {0.0f, 0.0f, 1.0f}, 260.0f});
    out = cache.cachedPlanes;
}

float WaterZ(RE::Actor* actor) {
    if (!actor) return -1e30f;
    const float wz = actor->GetWaterHeight();
    return (std::isfinite(wz) && wz > -1e10f) ? wz : -1e30f;
}

dc::V3 TakeHitKick(RE::FormID actorID) {
    std::lock_guard lk(g_hitMx);
    auto it = g_kicks.find(actorID);
    if (it == g_kicks.end()) return {};
    const dc::V3 k = it->second;
    g_kicks.erase(it);
    return k;
}

}
