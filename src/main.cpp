// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "pch.h"
#include "gear_fit.h"
#include "cloak_layers.h"
#include "cape_export.h"
#include "cloak_detect.h"
#include "config.h"
#include "load_guard_game.h"
#include "menu.h"
#include "mv_game.h"
#include "render_hook.h"
#include "shell_game.h"
#include "simulation_policy.h"
#include "vb_bridge.h"
#include "world.h"

#include <condition_variable>
#include <thread>

namespace {
constexpr const char* kVersion = "1.30.0";

using Clock = std::chrono::steady_clock;

bool InitLog() {
    wchar_t* docs = nullptr;
    if (::SHGetKnownFolderPath(FOLDERID_Documents, KF_FLAG_DEFAULT, nullptr, &docs) != S_OK || !docs) {
        if (docs) ::CoTaskMemFree(docs);
        return false;
    }
    const char* const game = REL::Module::IsVR() ? "Skyrim VR" : "Skyrim Special Edition";
    const auto dir = std::filesystem::path(docs) / "My Games" / game / "SKSE";
    ::CoTaskMemFree(docs);
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    auto sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>((dir / "DynamicCloaks.log").string(), true);
    auto log = std::make_shared<spdlog::logger>("DynamicCloaks", sink);
    log->set_pattern("%H:%M:%S.%e [%l] %v");
    spdlog::set_default_logger(log);
    spdlog::set_level(spdlog::level::info);
    spdlog::flush_on(spdlog::level::info);
    return true;
}

using CloakPtr = std::unique_ptr<dcp::bridge::CloakInstance>;

struct ActorEntry {
    RE::FormID id = 0;
    bool isPlayer = false;
    std::string name;
    const void* root3d = nullptr;
    const void* source[int(RE::BIPED_OBJECT::kEditorTotal)]{};
    dc::AddedSurfaces extra[int(RE::BIPED_OBJECT::kEditorTotal)]{};
    float distToCam = 0.0f;
    float distToPlayer = 0.0f;
    std::uint32_t rank = 0;
    float owed = 0.0f;
    std::uint64_t lastSeenFrame = 0;

    dcp::shell::ActorShellPtr shell;
    dcp::world::ActorEnvCache env;

    std::vector<CloakPtr> cloaks;

    dc::FrameInput jobIn{};
    std::vector<dc::V3> innerPoints;
    dc::SimParams jobParams{};
    float jobDt = 0.0f;
    bool resultReady = false;
    bool waitingReadback = false;
    float measuring = -1.0f;
    Clock::time_point recoverUntil{};
    Clock::time_point meshRetryAfter{};

    void LostSource() {
        if (isPlayer) recoverUntil = Clock::now() + std::chrono::milliseconds(350);
    }

    bool Recovering() const {
        return isPlayer && recoverUntil != Clock::time_point{} && Clock::now() < recoverUntil;
    }
    bool paused = false;
    float lastUnderwater = 0.0f;

    const void* rootTrackNode = nullptr;
    dc::V3 prevRootT{}, prevActorT{};
    std::uint32_t rootStuckFrames = 0;
    bool rootFromActor = false;

    void DetachAll() {
        for (auto& c : cloaks)
            if (c) c->Detach();
        cloaks.clear();
        for (auto& pending : extra) pending = {};
        if (shell) dcp::shell::RestoreClearances(*shell);
        shell.reset();
        resultReady = false;
        measuring = -1.0f;
    }
    ~ActorEntry() { DetachAll(); }

    dcp::bridge::CloakInstance* RefCloak() const {
        for (const auto& c : cloaks)
            if (c && c->ready) return c.get();
        return nullptr;
    }
};

void StepActorCloaks(ActorEntry& ae) {
    float maxUw = 0.0f;
    dc::CapeLayer layer{ae.innerPoints};
    dc::layers::step(ae.cloaks,ae.jobParams.faceContacts,[&](auto& cloak,bool record,bool cover) {
        auto* c=&cloak;
        const bool covered = c->tuckUnder && !c->fit.showCollar();
        ae.jobIn.manualFit = covered || !c->manualSkin.empty();
        ae.jobIn.tuckSides = covered ? 6u : c->tuckSides;
        ae.jobIn.bindAlign = c->refAlign;
        ae.jobIn.hasBindAlign = true;
        ae.jobIn.boneMats = c->boneMats.empty() ? nullptr : c->boneMats.data();
        ae.jobIn.boneMatCount = std::uint32_t(c->boneMats.size());
        dcp::bridge::StepCloak(*c, ae.jobDt, ae.jobIn, c->jobParams,
            record ? &layer : nullptr, cover && layer.mesh ? &layer : nullptr);
        maxUw = std::max(maxUw, c->lastStats.underwaterShare);
    });
    ae.lastUnderwater = maxUw;
}

struct Worker {
    std::thread th;
    std::mutex m;
    std::condition_variable cv;
    std::condition_variable idleCv;
    bool hasJob = false;
    std::atomic<bool> busy{false};
    std::vector<ActorEntry*> list;
};

constexpr int kNpcWorker = 0, kPlayerWorker = 1;
Worker* g_workers[2] = {nullptr, nullptr};
std::vector<ActorEntry*> g_playerJob;
float g_playerPendingDt = 0.0f;

auto& g_actors = *new std::unordered_map<RE::FormID, std::unique_ptr<ActorEntry>>();
std::vector<ActorEntry*> g_jobList;
dcp::world::GlobalEnv g_globalEnv{};

std::uint64_t g_frame = 0;
float g_simTime = 0.0f;
std::uint64_t g_npcTurn = 0;
float g_scanTimer = 99.0f;
dc::ScanSchedule g_scans;
dc::Wearers g_viewPause;
std::mutex g_tickMutex;
std::atomic<DWORD> g_gameThread{0};
float g_logTimer = 0.0f;

struct PlayerDiag {
    std::uint32_t faces=0, collarHits=0, settled=0, skirtHits=0, armourHits=0, beltHits=0, caps=0, budgetHits=0;
    std::uint32_t shell = 0, limb = 0, ground = 0, gear = 0, hip = 0, hipBoxes = 0, planes = 0, rejects = 0;
    float stretch = 1.0f;
    float stepMs = 0.0f;
    float heldShake = 0.0f, shakeGear = 0.0f, shakeArmour = 0.0f, shakeLimb = 0.0f;

    float actorMax = 0.0f, bodyMax = 0.0f, airMax = 0.0f, hemMax = 0.0f;
    float actorSum = 0.0f, bodySum = 0.0f, airSum = 0.0f, hemSum = 0.0f;
    std::uint32_t fastFrames = 0;

    std::uint32_t airFrames = 0, bandHeld = 0;
    float riseMax = 0.0f, bandFar = 0.0f;
} g_diag;
constexpr float kFast = 150.0f;
float g_playerSpeed = 0.0f;
RE::NiPoint3 g_prevPlayerPos{};
bool g_havePrevPlayerPos = false;
bool g_retryAttachSoon = false;
bool g_loggedFirstUpdate = false;
std::string g_lastPlayerScanSig;
std::atomic<std::int64_t> g_lastUpdateMs{0};
std::atomic<std::int64_t> g_lastFallbackMs{0};

enum Part { kPartUpload, kPartScan, kPartWorld, kPartAttach, kPartInputs, kPartSolve, kPartCount };
constexpr const char* kPartNames[kPartCount] = {"uploads", "scan", "weather", "attach", "inputs", "solve"};
struct MainCost {
    float part[kPartCount]{};
    float sum = 0.0f, worst = 0.0f;
    std::uint32_t frames = 0;
    std::uint32_t pausedMax = 0;
} g_cost;
float g_lastMainMs = 0.0f;

struct Lap {
    Clock::time_point t = Clock::now();
    void to(Part p) {
        const auto n = Clock::now();
        g_cost.part[p] += std::chrono::duration<float, std::milli>(n - t).count();
        t = n;
    }
};

constexpr auto kRetryAfterBuildFail = std::chrono::seconds(60);
constexpr auto kRetryAfterFail = std::chrono::seconds(5);
struct Failure {
    Clock::time_point until;
    std::string why;
};
std::unordered_map<std::uint64_t, Failure> g_failed;

std::uint64_t FailKey(RE::Actor* actor, std::uint64_t groupKey, int bipedSlot) {
    const RE::TESForm* item = nullptr;
    if (const auto& biped = actor ? actor->GetBiped(false) : nullptr;
        biped && bipedSlot >= 0 && bipedSlot < int(RE::BIPED_OBJECT::kEditorTotal)) {
        item = biped->objects[bipedSlot].item;
    }
    std::uint64_t h = groupKey;
    for (const std::uint64_t v : {std::uint64_t(actor ? actor->GetFormID() : 0), std::uint64_t(item ? item->GetFormID() : 0)}) {
        h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
    }
    return h;
}

bool RecentlyFailed(std::uint64_t failKey, Clock::time_point now) {
    auto it = g_failed.find(failKey);
    return it != g_failed.end() && now < it->second.until;
}

constexpr float kMeasureFor = 3.0f;

bool LaidByPoints(const dcp::Setup& s) {
    return s.mode != dcp::CapeMode::NoFit && s.fit.points.enabled &&
           dc::PointWarp::valid(s.fit.points, s.fit.showCollar(), s.fit.showCape());
}

void RememberFailure(std::uint64_t failKey, bool buildFailed, Clock::time_point now, std::string why) {
    g_failed[failKey] = {now + (buildFailed ? kRetryAfterBuildFail : kRetryAfterFail), std::move(why)};
}

struct PlayerCape {
    std::uint64_t groupKey = 0, failKey = 0;
    RE::FormID item = 0;
    bool builtIn = false;
    dcp::CapeMode mode = dcp::CapeMode::NoFit;
};
std::vector<PlayerCape> g_playerCapes;

std::vector<dcp::menu::LiveCape> PlayerCapeStates(const ActorEntry* entry) {
    std::vector<dcp::menu::LiveCape> out;
    out.reserve(g_playerCapes.size());
    for (const auto& cape : g_playerCapes) {
        auto& live = out.emplace_back();
        live.item = cape.item;
        live.builtIn = cape.builtIn;
        live.mode = cape.mode;
        const dcp::bridge::CloakInstance* inst = nullptr;
        if (entry)
            for (const auto& c : entry->cloaks)
                if (c && c->groupKey == cape.groupKey) inst = c.get();
        using State = dcp::menu::CapeState;
        if (inst && inst->ready) {
            live.state = inst->frozen ? State::Still : entry->paused ? State::Paused : State::Moving;
        } else if (const auto it = g_failed.find(cape.failKey); !inst && it != g_failed.end()) {
            live.state = State::Failed;
            live.reason = it->second.why;
        }
    }
    return out;
}

struct NpcScan {
    std::uint64_t sig = 0;
    bool hasCloak = false;
    Clock::time_point at{};
};
constexpr auto kNpcRescan = std::chrono::seconds(3);
std::unordered_map<RE::FormID, NpcScan> g_npcScan;

std::uint64_t WornSignature(RE::Actor* a) {
    std::uint64_t h = 14695981039346656037ull;
    const auto& biped = a->GetBiped(false);
    if (!biped) return h;
    for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
        const auto& bo = biped->objects[s];
        h = (h ^ reinterpret_cast<std::uintptr_t>(bo.partClone.get())) * 1099511628211ull;
        h = (h ^ reinterpret_cast<std::uintptr_t>(bo.item)) * 1099511628211ull;
    }
    return h;
}

std::unordered_map<RE::FormID, NpcScan> g_copyScan;
float g_copyTimer = 99.0f;

void HideSecondCopies(RE::PlayerCharacter* player, const dcp::Config& cfg) {
    g_copyTimer = 0.0f;
    if (!cfg.hideSecondCopy) return;
    static bool logged = false;
    if (player->Get3D(false)) {
        const int n = dcp::detect::HideSecondCopies(player, cfg);
        if (n > 0 && !logged) {
            logged = true;
            spdlog::info("player cape: the game attached it twice (two item slots), the second copy is hidden");
        }
    }
    const auto now = Clock::now();
    if (auto* pl = RE::ProcessLists::GetSingleton()) {
        for (const auto& h : pl->highActorHandles) {
            auto ref = h.get();
            auto* a = ref.get();
            if (!a || a == player || a->IsDisabled() || a->IsDeleted() || !a->Get3D(false)) continue;
            auto& sc = g_copyScan[a->GetFormID()];
            const auto sig = WornSignature(a);
            if (sig == sc.sig && now - sc.at <= kNpcRescan) continue;
            sc.sig = sig;
            sc.at = now;
            dcp::detect::HideSecondCopies(a, cfg);
        }
    }
    std::erase_if(g_copyScan, [now](const auto& e) { return now - e.second.at > std::chrono::seconds(30); });
}

void ForgetScans() {
    g_failed.clear();
    g_npcScan.clear();
    g_copyScan.clear();
    dcp::detect::ResetCaches();
    dcp::world::ResetCaches();
}

using UpdateFn = void (*)(RE::PlayerCharacter*, float);
UpdateFn g_origUpdate = nullptr;

std::int64_t NowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
}

void StartWorker(int idx) {
    if (g_workers[idx]) return;
    auto* w = new Worker();
    g_workers[idx] = w;
    w->th = std::thread([w] {
        for (;;) {
            std::vector<ActorEntry*> batch;
            {
                std::unique_lock lk(w->m);
                w->cv.wait(lk, [&] { return w->hasJob; });
                batch.swap(w->list);
                w->hasJob = false;
            }
            for (auto* ae : batch) {
                if (!ae) continue;
                StepActorCloaks(*ae);
                ae->resultReady = true;
            }
            {
                std::lock_guard lk(w->m);
                w->busy.store(false, std::memory_order_release);
            }
            w->idleCv.notify_all();
        }
    });
    w->th.detach();
}

bool WorkerBusy(int idx) {
    return g_workers[idx] && g_workers[idx]->busy.load(std::memory_order_acquire);
}

void WaitWorkerIdle(int idx) {
    auto* w = g_workers[idx];
    if (!w || !w->busy.load(std::memory_order_acquire)) return;
    std::unique_lock lk(w->m);
    w->idleCv.wait(lk, [&] { return !w->busy.load(std::memory_order_acquire); });
}

void WaitWorkerIdle() {
    WaitWorkerIdle(kNpcWorker);
    WaitWorkerIdle(kPlayerWorker);
}

void DispatchJobs(int idx, const std::vector<ActorEntry*>& jobs) {
    if (jobs.empty()) return;
    StartWorker(idx);
    auto* w = g_workers[idx];
    {
        std::lock_guard lk(w->m);
        w->list = jobs;
        w->busy.store(true, std::memory_order_release);
        w->hasJob = true;
    }
    w->cv.notify_one();
}

void DetachAllActors() {
    WaitWorkerIdle();
    for (auto& [id, ae] : g_actors) {
        if (ae) ae->DetachAll();
    }
    g_actors.clear();
    g_playerCapes.clear();
}

RE::NiPoint3 CameraPos(RE::PlayerCharacter* player) {
    if (auto* cam = RE::PlayerCamera::GetSingleton(); cam && cam->cameraRoot) {
        return cam->cameraRoot->world.translate;
    }
    return player ? player->GetPosition() : RE::NiPoint3{};
}

float Dist(const RE::NiPoint3& a, const RE::NiPoint3& b) {
    const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool NearView(RE::NiCamera* cam, const RE::NiPoint3& chest, float distToCam) {
    constexpr float kAlwaysNear = 400.0f;
    constexpr float kEdge = 0.25f;
    if (!cam || distToCam < kAlwaysNear) return true;
    float x = 0.0f, y = 0.0f, z = 0.0f;
    if (!cam->WorldPtToScreenPt3(chest, x, y, z, 1e-5f) || z < 0.0f) return false;

    struct Port {
        float left, right, top, bottom;
    } port{};
    static_assert(sizeof(Port) == sizeof(RE::NiRect<float>));
    std::memcpy(&port, &cam->GetRuntimeData2().port, sizeof(port));
    const float w = port.right - port.left, h = port.top - port.bottom;
    if (!(std::fabs(w) > 1e-6f) || !(std::fabs(h) > 1e-6f) || !std::isfinite(x) || !std::isfinite(y)) return true;
    const float u = (x - port.left) / w, v = (y - port.bottom) / h;
    return u > -kEdge && u < 1.0f + kEdge && v > -kEdge && v < 1.0f + kEdge;
}

bool KeepLiveSources(ActorEntry& ae, RE::Actor* actor);

bool OnlyAddedSurfaces(const dcp::bridge::CloakInstance& old, const dcp::detect::CloakGroup& group) {
    if (old.sourceKey != group.sourceKey || old.groupKey == group.key) return false;
    const void* shapes[dc::layers::kMaxShapes];
    const auto n = dcp::bridge::ShapeObjects(old, shapes, dc::layers::kMaxShapes);
    if (!n || n >= group.shapes.size() || n > dc::layers::kMaxShapes) return false;
    for (std::uint32_t i = 0; i < n; ++i) {
        if (std::none_of(group.shapes.begin(), group.shapes.end(), [&](const auto& s) {
                return static_cast<const RE::BSGeometry*>(s.get()) == shapes[i];
            })) return false;
    }
    return true;
}

void SyncActorCloaks(ActorEntry& ae, RE::Actor* actor, const dcp::Config& cfg,
                     std::vector<dcp::detect::CloakGroup>& found, bool& anyWaiting) {
    auto* root = actor ? actor->Get3D(false) : nullptr;

    if (!ae.cloaks.empty()) {
        KeepLiveSources(ae, actor);
        if (found.empty() && !ae.cloaks.empty()) ae.LostSource();
    }
    if (root != ae.root3d) {
        ae.DetachAll();
        ae.root3d = root;
    }
    if (ae.isPlayer) g_playerCapes.clear();
    if (!root) return;

    const auto& current=actor->GetBiped(false);
    if (current) {
        constexpr int body=int(RE::BIPED_OBJECT::kBody);
        ae.source[body]=current->objects[body].partClone.get();
        for (auto& group : found) {
            const auto slot = group.bipedSlot;
            if (slot < 0 || slot >= int(RE::BIPED_OBJECT::kEditorTotal)) continue;
            ae.source[slot] = current->objects[slot].partClone.get();
            auto& change = ae.extra[slot];
            const auto existing = std::find_if(ae.cloaks.begin(), ae.cloaks.end(),
                [&](const auto& old) { return old && old->bipedSlot == slot; });
            if (existing == ae.cloaks.end()) { change = {}; continue; }
            const auto& old = **existing;
            if (change.pending(old.groupKey, group.key, OnlyAddedSurfaces(old, group), NowMs()))
                group.key = old.groupKey;
        }
    }

    if (ae.isPlayer) {
        for (const auto& g : found) {
            const auto& biped = actor->GetBiped(false);
            const auto* item = biped ? biped->objects[g.bipedSlot].item : nullptr;
            g_playerCapes.push_back({g.key, FailKey(actor, g.key, g.bipedSlot), item ? item->GetFormID() : 0, g.builtIn, g.set.mode});
        }
        std::string sig = std::format("{} group(s)", found.size());
        for (const auto& g : found) {
            sig += std::format(" [slot={} '{}' shapes={} smp={}]", g.bipedSlot + 30, g.label, g.shapes.size(), int(g.hasSMP));
        }
        if (sig != g_lastPlayerScanSig) {
            g_lastPlayerScanSig = sig;
            spdlog::info("player cloak scan: {}", sig);
            if (found.empty()) {
                if (const auto& biped = actor->GetBiped(false)) {
                    std::string eq;
                    for (int s = 0; s < int(RE::BIPED_OBJECT::kEditorTotal); ++s) {
                        const auto& bo = biped->objects[s];
                        if (!bo.partClone && !bo.item) continue;
                        const char* nm = (bo.item && bo.item->GetName() && *bo.item->GetName()) ? bo.item->GetName() : "(unnamed)";
                        eq += std::format(" [s{}='{}' part={}]", s + 30, nm, bo.partClone != nullptr ? 1 : 0);
                    }
                    spdlog::info("player biped slots:{}", eq.empty() ? " (none)" : eq);
                }
            }
        }
    }

    for (auto it = ae.cloaks.begin(); it != ae.cloaks.end();) {
        const std::uint64_t k = (*it)->groupKey;
        const bool keep = std::any_of(found.begin(), found.end(), [k](const auto& g) { return g.key == k; });
        if (!keep) {
            (*it)->Detach();
            it = ae.cloaks.erase(it);
        } else {
            ++it;
        }
    }

    if (ae.shell && !ae.RefCloak()) dcp::shell::RestoreClearances(*ae.shell);

    const auto now = Clock::now();
    std::shared_ptr<const dc::ArmourSurface> under;
    bool measuring = false;
    const bool laid = std::any_of(found.begin(), found.end(), [&](const auto& g) {
        return LaidByPoints(g.set) && !RecentlyFailed(FailKey(actor, g.key, g.bipedSlot), now) &&
               std::none_of(ae.cloaks.begin(), ae.cloaks.end(), [&](const auto& c) { return c->groupKey == g.key; });
    });
    if (laid) {
        dcp::shell::MeasureNow(ae.shell, actor, cfg, ae.name, ae.measuring < 0.0f);
        under = dcp::shell::RestArmour(ae.shell.get(), measuring);
        ae.measuring = std::max(ae.measuring, 0.0f);
        if (ae.measuring > kMeasureFor) measuring = false;
    }
    if (!laid || under) ae.measuring = -1.0f;
    if (!found.empty()) ae.recoverUntil = {};
    ae.waitingReadback = ae.Recovering();
    if (ae.waitingReadback) anyWaiting = true;
    for (const auto& g : found) {
        const auto worn = std::find_if(ae.cloaks.begin(), ae.cloaks.end(), [&](const auto& c) { return c->groupKey == g.key; });
        const bool exists = worn != ae.cloaks.end();
        if (exists) {
            (*worn)->setup = g.set;
            (*worn)->jobParams = dcp::EffectiveSim(cfg, g.set);
            (*worn)->hide = g.set.hide;
            (*worn)->hideCape = g.set.hideCape;
            (*worn)->tuckUnder = !(*worn)->noFit && g.set.tuckUnder;
        }
        const std::uint64_t failKey = FailKey(actor, g.key, g.bipedSlot);
        if (exists || RecentlyFailed(failKey, now)) continue;
        if (measuring && LaidByPoints(g.set)) {
            ae.waitingReadback = true;
            anyWaiting = true;
            continue;
        }
        dcp::bridge::AttachStatus st;
        if (auto inst = dcp::bridge::Attach(actor, g, cfg, st, under.get())) {
            ae.cloaks.push_back(std::move(inst));
        } else if (st.waitingReadback) {
            ae.waitingReadback = true;
            anyWaiting = true;
        } else if (st.failed) {
            RememberFailure(failKey, st.buildFailed, now, st.reason);
        }
    }
}

void SelectActiveActors(RE::PlayerCharacter* player, const dcp::Config& cfg, dc::Wearers scan) {
    if (!player) return;
    const auto pPos = player->GetPosition();
    const auto camPos = CameraPos(player);
    const auto now = Clock::now();

    struct Cand {
        RE::NiPointer<RE::Actor> actor;
        float dPlayer = 0.0f;
        float dCam = 0.0f;
        float order = 0.0f;
    };
    std::vector<Cand> npcs;
    std::vector<dcp::detect::CloakGroup> tmp;
    if (scan.npcs && cfg.npcs && cfg.maxNPCs > 0) {
        if (auto* pl = RE::ProcessLists::GetSingleton()) {
            const float maxD = cfg.npcDistance;
            for (const auto& h : pl->highActorHandles) {
                auto ref = h.get();
                auto* a = ref.get();
                if (!a || a == player || a->IsDisabled() || a->IsDeleted() || !a->Get3D(false)) continue;
                const float dp = Dist(a->GetPosition(), pPos);

                const auto was = g_actors.find(a->GetFormID());
                const bool held = was != g_actors.end() && (!was->second->cloaks.empty() || was->second->measuring >= 0.0f);
                const bool full = held && int(was->second->rank) <= cfg.npcFullRate;
                if (dp > maxD + (held ? 200.0f : 0.0f)) continue;

                auto& sc = g_npcScan[a->GetFormID()];
                const std::uint64_t sig = WornSignature(a);
                if (sig != sc.sig || now - sc.at > kNpcRescan) {
                    dcp::detect::FindCloaks(a, cfg, tmp);
                    sc.hasCloak = std::any_of(tmp.begin(), tmp.end(),
                                              [&](const auto& g) { return !RecentlyFailed(FailKey(a, g.key, g.bipedSlot), now); });
                    sc.sig = sig;
                    sc.at = now;
                }
                if (!sc.hasCloak) continue;
                npcs.push_back({ref, dp, Dist(a->GetPosition(), camPos), dp - (held ? 150.0f : 0.0f) - (full ? 150.0f : 0.0f)});
            }
        }
        std::sort(npcs.begin(), npcs.end(), [](const Cand& x, const Cand& y) { return x.order < y.order; });
        if (int(npcs.size()) > cfg.maxNPCs) npcs.resize(std::size_t(cfg.maxNPCs));
    }

    bool anyWaiting = false;
    auto touch = [&](RE::Actor* a, bool isPlayer, float dp, float dc, std::uint32_t rank) {
        const RE::FormID id = a->GetFormID();
        auto& ptr = g_actors[id];
        if (!ptr) {
            ptr = std::make_unique<ActorEntry>();
            ptr->id = id;
            ptr->isPlayer = isPlayer;
            ptr->name = a->GetName() && *a->GetName() ? a->GetName() : "Actor";
        }
        ptr->distToPlayer = dp;
        ptr->distToCam = dc;
        ptr->rank = rank;
        ptr->lastSeenFrame = g_frame;
        dcp::detect::FindCloaks(a, cfg, tmp);
        SyncActorCloaks(*ptr, a, cfg, tmp, anyWaiting);
    };

    if (scan.player && cfg.player && player->Get3D(false)) {
        touch(player, true, 0.0f, Dist(pPos, camPos), 0);
    } else if (scan.player) {
        g_playerCapes.clear();
        if (cfg.player) {
            auto it = g_actors.find(player->GetFormID());
            if (it != g_actors.end() && it->second) {
                auto& ae = *it->second;
                if (!ae.cloaks.empty()) {
                    ae.LostSource();
                    ae.DetachAll();
                }
                if (ae.Recovering()) {
                    ae.lastSeenFrame = g_frame;
                    ae.waitingReadback = anyWaiting = true;
                }
            }
        }
    }
    for (std::size_t i = 0; i < npcs.size(); ++i) {
        touch(npcs[i].actor.get(), false, npcs[i].dPlayer, npcs[i].dCam, std::uint32_t(i + 1));
    }

    if (anyWaiting) {
        g_retryAttachSoon = true;
    }

    for (auto it = g_actors.begin(); it != g_actors.end();) {
        if (!scan.includes(it->second->isPlayer)) {
            ++it;
            continue;
        }
        if (it->second->lastSeenFrame != g_frame || (it->second->cloaks.empty() && !it->second->waitingReadback)) {
            it->second->DetachAll();
            it = g_actors.erase(it);
        } else {
            ++it;
        }
    }

    for (auto it = g_npcScan.begin(); it != g_npcScan.end();) {
        it = now - it->second.at > std::chrono::seconds(30) ? g_npcScan.erase(it) : std::next(it);
    }
    for (auto it = g_failed.begin(); it != g_failed.end();) {
        it = now >= it->second.until ? g_failed.erase(it) : std::next(it);
    }
}

void RetryWaitingActors(RE::PlayerCharacter* player, const dcp::Config& cfg, dc::Wearers busy, dc::Wearers scanned) {
    bool anyWaiting = false;
    std::vector<dcp::detect::CloakGroup> found;
    for (auto& [id, ae] : g_actors) {
        if (!ae || !ae->waitingReadback) continue;
        if (busy.includes(ae->isPlayer) || scanned.includes(ae->isPlayer)) {
            anyWaiting = true;
            continue;
        }
        RE::Actor* actor = ae->isPlayer ? static_cast<RE::Actor*>(player) : RE::TESForm::LookupByID<RE::Actor>(id);
        if (!actor || !actor->Get3D(false)) {
            ae->waitingReadback = ae->Recovering();
            if (ae->waitingReadback) anyWaiting = true;
            continue;
        }
        dcp::detect::FindCloaks(actor, cfg, found);
        SyncActorCloaks(*ae, actor, cfg, found, anyWaiting);
    }
    g_retryAttachSoon = anyWaiting;
}

bool KeepLiveSources(ActorEntry& ae, RE::Actor* actor) {
    auto* root=actor ? actor->Get3D(false) : nullptr;
    if (!root || root!=ae.root3d) {
        ae.DetachAll();
    } else {
        const auto& biped=actor->GetBiped(false);
        const auto matches=[&](int slot) {
            return biped && slot>=0 && slot<int(RE::BIPED_OBJECT::kEditorTotal) &&
                biped->objects[slot].partClone.get()==ae.source[slot];
        };
        const bool sameBody=matches(int(RE::BIPED_OBJECT::kBody));
        const auto gone=std::erase_if(ae.cloaks,[&](CloakPtr& c) {
            if (c && sameBody && matches(c->bipedSlot)) return false;
            if (c) c->Detach();
            return true;
        });
        if (!gone) return true;
        if (ae.shell && !ae.RefCloak()) dcp::shell::RestoreClearances(*ae.shell);
    }
    ae.LostSource();
    if (root || ae.Recovering()) ae.waitingReadback=g_retryAttachSoon=true;
    return !ae.cloaks.empty();
}

void PollAttaches(ActorEntry& ae, RE::Actor* actor, const dcp::Config& cfg) {
    for (auto it = ae.cloaks.begin(); it != ae.cloaks.end();) {
        auto& c = *it;
        if (!c || c->ready) {
            ++it;
            continue;
        }
        std::string why;
        const auto& biped=actor->GetBiped(false);
        const bool stale=c->maskBody && (!biped ||
            biped->objects[int(RE::BIPED_OBJECT::kBody)].partClone.get()!=c->maskBody.get());
        if(stale) why="body changed while fitting";
        const auto state = stale ? dcp::bridge::AttachState::Retry : dcp::bridge::PollAttach(*c, cfg, why);
        if (state == dcp::bridge::AttachState::Failed || state == dcp::bridge::AttachState::Retry) {
            if (state == dcp::bridge::AttachState::Failed) RememberFailure(FailKey(actor, c->groupKey, c->bipedSlot), true, Clock::now(), why);
            else {
                const auto now = Clock::now();
                if (ae.isPlayer && now >= ae.meshRetryAfter) {
                    ae.meshRetryAfter = now + std::chrono::milliseconds(450);
                    ae.LostSource();
                    ae.waitingReadback = g_retryAttachSoon = true;
                }
                spdlog::info("attach '{}': {}, tried again at the next scan", c->label, why);
            }
            c->Detach();
            it = ae.cloaks.erase(it);
            continue;
        }
        ++it;
    }
}

void ReleaseReplaced(ActorEntry& ae) {
    const auto gone = std::erase_if(ae.cloaks, [&](CloakPtr& c) {
        if (!c || !c->replaced) return false;
        spdlog::info("'{}' of {:08X}: {}, waiting for a new attachment", c->label, ae.id,
                     c->loose ? "the armour under it is measured" : "its mesh was replaced");
        c->Detach();
        return true;
    });
    if (gone) {
        ae.LostSource();
        ae.waitingReadback=g_retryAttachSoon=true;
    }
}

void UploadActor(ActorEntry& ae, const dcp::Config& cfg, float& totalStepMs) {
    dc::StepStats gear{};
    bool wantGearMove = false;
    float maxGearOff = 0.0f;
    for (auto& c : ae.cloaks) {
        if (!c || !c->ready) continue;
        dcp::bridge::UploadFrame(*c, ae.jobIn.spine2World, ae.distToCam, cfg);
        if (c->replaced) continue;
        dcp::cape::Publish(ae.id, *c, ae.jobIn.spine2World, ae.env.wetness, ae.jobDt);
        dcp::bridge::UpdateWetLook(*c, ae.env.wetness, cfg);
        totalStepMs += c->lastStats.stepMs;
        if (c->setup.gearClearanceOffset && c->setup.sim.outerGearSandwich) {
            wantGearMove = true;
            maxGearOff = std::max(maxGearOff, c->setup.sim.gearMaxOffset);
        }
        if (ae.shell && !c->noFit && c->lastStats.clearanceCount) dc::collectGearContacts(gear,c->lastStats);
    }

    if (ae.shell) dcp::shell::ApplyClearances(*ae.shell,gear.clearances,gear.clearanceCount,ae.jobDt,
                                              gear.clearanceCount && wantGearMove, maxGearOff);
    ReleaseReplaced(ae);
}

void TickImpl(RE::PlayerCharacter* player, float dt);

void Tick(RE::PlayerCharacter* player, float dt, bool midRender = false) {
    std::unique_lock lock(g_tickMutex, std::try_to_lock);
    if (!lock || !std::isfinite(dt)) return;
    if (midRender && NowMs() - g_lastUpdateMs.load(std::memory_order_relaxed) <= 250) return;
    struct Phase {
        explicit Phase(bool drawing) { dcp::bridge::SetMidRender(drawing); }
        ~Phase() { dcp::bridge::SetMidRender(false); }
    } phase(midRender);
    const auto t0 = Clock::now();
    TickImpl(player, dt);
    const float ms = std::chrono::duration<float, std::milli>(Clock::now() - t0).count();
    g_cost.sum += ms;
    g_cost.worst = std::max(g_cost.worst, ms);
    ++g_cost.frames;
}

void TickImpl(RE::PlayerCharacter* player, float dt) {
    if (!player) return;
    ++g_frame;
    dcp::bridge::PumpGraveyard(g_frame);

    auto& cfg = dcp::Cfg();
    if (dcp::menu::PollConfig(cfg)) {
        dcp::menu::ConfigureEquipment(false);

        ForgetScans();
        if (!cfg.enabled) {
            DetachAllActors();
            return;
        }
        g_scanTimer = 99.0f;
    }

    dcp::mvg::Apply({cfg.enabled && cfg.motionVectors, cfg.motionVectorDebug});

    g_copyTimer += dt;
    if ((g_copyTimer >= 0.45f || (cfg.enabled && g_scanTimer + dt >= 0.45f)) &&
        !(RE::UI::GetSingleton() && RE::UI::GetSingleton()->GameIsPaused() &&
          !RE::UI::GetSingleton()->IsMenuOpen(RE::RaceSexMenu::MENU_NAME))) {
        HideSecondCopies(player, cfg);
    }

    if (!cfg.enabled) {
        if (!g_actors.empty()) DetachAllActors();
        return;
    }

    auto* ui = RE::UI::GetSingleton();
    if (ui && ui->GameIsPaused() && !ui->IsMenuOpen(RE::RaceSexMenu::MENU_NAME)) return;
    dcp::render::CheckFlushPoint();
    if (!dcp::render::TakeOverAllowed()) {
        if (!g_actors.empty()) DetachAllActors();
        dcp::menu::LiveStats none{};
        none.canDraw = false;
        none.renderStatus = dcp::render::StatusText();
        dcp::menu::PushStats(none);
        return;
    }

    Lap lap;
    const bool npcWorkerBusy = WorkerBusy(kNpcWorker);
    const bool playerWorkerBusy = WorkerBusy(kPlayerWorker);
    const dc::Wearers busy{playerWorkerBusy, npcWorkerBusy};
    const auto* camera = RE::PlayerCamera::GetSingleton();
    const auto pause = dc::pausedInView(camera && camera->IsInFirstPerson(), cfg.pausePlayerFirstPerson, cfg.pauseNPCFirstPerson);
    if (pause != g_viewPause) {
        if (pause.player != g_viewPause.player) {
            g_playerPendingDt = 0.0f;
            g_havePrevPlayerPos = false;
            if (!pause.player) g_scans.pending.player = true;
        }
        if (!pause.npcs && g_viewPause.npcs) g_scans.pending.npcs = true;
        g_viewPause = pause;
        if (cfg.logVerbose) spdlog::info("first-person pause: player {}, NPCs {}", pause.player, pause.npcs);
    }
    dt = std::clamp(dt, 1e-4f, 0.05f);
    {
        const auto pp = player->GetPosition();
        g_playerSpeed = 0.0f;
        if (g_havePrevPlayerPos) {
            const float d = pp.GetDistance(g_prevPlayerPos) / dt;
            if (d < 3000.0f) g_playerSpeed = d;
        }
        g_prevPlayerPos = pp;
        g_havePrevPlayerPos = true;
        g_diag.actorMax = std::max(g_diag.actorMax, g_playerSpeed);
    }
    if (playerWorkerBusy && !pause.player) g_playerPendingDt = std::min(g_playerPendingDt + dt, 0.05f);
    const float playerDt = std::clamp(dt + (playerWorkerBusy ? 0.0f : g_playerPendingDt), 1e-4f, 0.05f);
    if (!playerWorkerBusy) g_playerPendingDt = 0.0f;

    if (!npcWorkerBusy) ++g_npcTurn;
    for (auto& [id, ae] : g_actors) {
        if (!ae) continue;

        if (!ae->isPlayer) ae->owed = pause.npcs ? 0.0f : std::min(ae->owed + dt, 0.05f);
        if (pause.includes(ae->isPlayer) && busy.includes(ae->isPlayer)) {
            ae->paused = true;
            ae->rootTrackNode = nullptr;
            dcp::world::TakeHitKick(id);
        }
        if (ae->measuring >= 0.0f) ae->measuring += dt;
    }
    g_simTime += dt;

    float totalStepMs = 0.0f;
    std::uint32_t totalCloaks = 0, pausedActors = 0, pausedByView = 0, posedCollars = 0;
    dcp::menu::LiveStats stats{};
    stats.renderStatus = dcp::render::StatusText();

    auto notePlayer = [&](ActorEntry& pe) {
        const auto* rc = pe.RefCloak();
        if (!rc) return;
        const auto& ls = rc->lastStats;
        stats.playerSandwiched = ls.sandwichedVerts;
        g_diag.faces = std::max(g_diag.faces, ls.surfaceFaces);
        g_diag.skirtHits = std::max(g_diag.skirtHits,ls.skirtHits);
        g_diag.settled = std::max(g_diag.settled,ls.settled);
        g_diag.collarHits = std::max(g_diag.collarHits,ls.collarHits);
        g_diag.armourHits = std::max(g_diag.armourHits, ls.armourHits);
        g_diag.beltHits = std::max(g_diag.beltHits, ls.beltHits);
        g_diag.caps = std::max(g_diag.caps, ls.faceCapped);
        g_diag.budgetHits += ls.faceBudgetHit;
        g_diag.shell = std::max(g_diag.shell, ls.shellVerts);
        g_diag.limb = std::max(g_diag.limb, ls.limbVerts);
        g_diag.ground = std::max(g_diag.ground, ls.groundVerts);
        g_diag.gear = std::max(g_diag.gear, ls.sandwichedVerts);
        g_diag.hip = std::max(g_diag.hip, ls.hipVerts);
        g_diag.stretch = std::max(g_diag.stretch, ls.maxStretch);
        g_diag.stepMs = std::max(g_diag.stepMs, ls.stepMs);
        g_diag.heldShake = std::max(g_diag.heldShake, ls.heldShake);
        g_diag.shakeGear = std::max(g_diag.shakeGear, ls.heldShakeGear);
        g_diag.shakeArmour = std::max(g_diag.shakeArmour, ls.heldShakeArmour);
        g_diag.shakeLimb = std::max(g_diag.shakeLimb, ls.heldShakeLimb);
        g_diag.bodyMax = std::max(g_diag.bodyMax, ls.bodySpeed);
        g_diag.airMax = std::max(g_diag.airMax, ls.airSpeed);
        g_diag.hemMax = std::max(g_diag.hemMax, ls.hemOut);
        g_diag.bandHeld = std::max(g_diag.bandHeld, ls.bandHeld);
        g_diag.bandFar = std::max(g_diag.bandFar, ls.bandFar);
        if (pe.jobIn.inAir) {
            ++g_diag.airFrames;
            if (rc->sheetMode) g_diag.riseMax = std::max(g_diag.riseMax, rc->sheet.grid().rise());
        }
        if (g_playerSpeed > kFast) {
            ++g_diag.fastFrames;
            g_diag.actorSum += g_playerSpeed;
            g_diag.bodySum += ls.bodySpeed;
            g_diag.airSum += ls.airSpeed;
            g_diag.hemSum += ls.hemOut;
        }
    };

    for (auto& [id, ae] : g_actors) {
        if (!ae || busy.includes(ae->isPlayer) || !ae->resultReady) continue;
        ae->resultReady = false;
        if (ae->cloaks.empty() || ae->paused || pause.includes(ae->isPlayer)) continue;
        RE::Actor* actor=ae->isPlayer ? static_cast<RE::Actor*>(player) : RE::TESForm::LookupByID<RE::Actor>(id);
        if (!KeepLiveSources(*ae,actor)) continue;
        if (ae->isPlayer) notePlayer(*ae);
        UploadActor(*ae, cfg, totalStepMs);
    }
    lap.to(kPartUpload);

    g_scanTimer += dt;
    if (g_scanTimer >= 0.45f) {
        g_scans.pending = {true, true};
        g_scanTimer = 0.0f;
    }

    const dc::Wearers defer{playerWorkerBusy || (pause.player && cfg.player), npcWorkerBusy};
    const auto scanned = g_scans.take(defer);
    if (scanned.any()) SelectActiveActors(player, cfg, scanned);
    if (g_retryAttachSoon) RetryWaitingActors(player, cfg, defer, scanned);
    lap.to(kPartScan);

    dcp::world::UpdateGlobal(player, dt, cfg, g_globalEnv);
    if (g_globalEnv.timeSkipSeconds > 0.0f) {
        for (auto& [id, ae] : g_actors)
            if (ae) ae->env.pendingWetSkip = std::min(ae->env.pendingWetSkip + g_globalEnv.timeSkipSeconds, 86400.0f);
    }
    lap.to(kPartWorld);

    g_jobList.clear();
    g_playerJob.clear();
    const auto camPos = CameraPos(player);

    RE::NiCamera* const cam = (cfg.pauseOffscreenNPCs || pause.npcs) && !REL::Module::IsVR() ? RE::Main::WorldRootCamera() : nullptr;

    for (auto& [id, ae] : g_actors) {
        if (!ae || ae->cloaks.empty()) continue;
        totalCloaks += std::uint32_t(ae->cloaks.size());
        if (ae->isPlayer ? playerWorkerBusy : npcWorkerBusy) continue;

        RE::Actor* actor = ae->isPlayer ? static_cast<RE::Actor*>(player)
                                        : RE::TESForm::LookupByID<RE::Actor>(id);
        if (!KeepLiveSources(*ae,actor)) continue;

        PollAttaches(*ae, actor, cfg);
        lap.to(kPartAttach);
        auto* refCloak = ae->RefCloak();
        if (!refCloak) {
            if (ae->shell) dcp::shell::RestoreClearances(*ae->shell);
            continue;
        }

        const auto ap = actor->GetPosition();
        ae->distToCam = Dist(ap, camPos);

        const bool cameraPause = pause.includes(ae->isPlayer);
        bool outOfView = false;
        if (!ae->isPlayer && !cameraPause && cfg.pauseOffscreenNPCs) {
            outOfView = cam && !NearView(cam, RE::NiPoint3{ap.x, ap.y, ap.z + 90.0f}, ae->distToCam);
            if (!outOfView && cfg.sim.fadeEnd > cfg.sim.fadeStart && ae->distToCam >= cfg.sim.fadeEnd) {
                outOfView = std::all_of(ae->cloaks.begin(), ae->cloaks.end(),
                    [](const auto& c) { return !c->ready || (!c->sheetMode && !c->rigMode); });
            }
        }
        if (cameraPause || outOfView) {
            ae->paused = true;
            ae->owed = 0.0f;
            ae->rootTrackNode = nullptr;
            ae->env.pendingWetSkip = std::min(ae->env.pendingWetSkip + dt, 86400.0f);
            if (outOfView) ++pausedActors;
            if (cameraPause) ++pausedByView;
            if (ae->shell) dcp::shell::RestoreClearances(*ae->shell);
            if (ae->isPlayer) stats.playerWetness = ae->env.wetness;
            dcp::world::TakeHitKick(id);
            for (auto& c : ae->cloaks) {
                if (!c->ready) continue;
                dcp::bridge::CheckRigidBones(*c);
                if (c->replaced) continue;
                c->ClearCrossings();
                if (cameraPause && !ae->isPlayer && c->linkedFur &&
                    NearView(cam, RE::NiPoint3{ap.x, ap.y, ap.z + 90.0f}, ae->distToCam) &&
                    dcp::bridge::PosePausedFur(*c)) ++posedCollars;
            }
            ReleaseReplaced(*ae);
            lap.to(kPartInputs);
            continue;
        }
        if (ae->paused) {
            ae->paused = false;
            ae->owed = dt;
            for (auto& c : ae->cloaks) dcp::bridge::ResyncCloak(*c);
        }

        const bool halfRate = !ae->isPlayer && int(ae->rank) > cfg.npcFullRate;
        if (halfRate && ((g_npcTurn + ae->rank) & 1ull)) continue;

        for (auto& c : ae->cloaks) {
            if (c->ready) dcp::bridge::CheckRigidBones(*c);
        }

        bool wantShell = false, wantGear = false, wantGearMove = false, wantFace = false;
        float maxGearOff = 0.0f;
        bool laid = ae->measuring >= 0.0f;
        wantShell |= laid;
        for (const auto& c : ae->cloaks) {
            if (!c || !c->ready) continue;
            c->jobParams = dcp::EffectiveSim(cfg, c->setup);
            wantShell |= c->setup.bodyShell;
            wantGear |= c->setup.sim.outerGearSandwich;
            if (c->setup.gearClearanceOffset && c->setup.sim.outerGearSandwich) {
                wantGearMove = true;
                maxGearOff = std::max(maxGearOff, c->setup.sim.gearMaxOffset);
            }
            wantFace |= c->setup.sim.faceContacts;
            laid |= c->fit.points.enabled;
            wantShell |= c->loose;
        }
        dcp::Config shellCfg = cfg;
        shellCfg.bodyShell = wantShell;
        shellCfg.sim.outerGearSandwich = wantGear;
        dcp::shell::Maintain(ae->shell, actor, wantShell || wantGear, shellCfg, ae->name, laid);

        bool soon = false;
        if (const auto worn = laid ? dcp::shell::RestArmour(ae->shell.get(), soon) : nullptr)
            for (auto& c : ae->cloaks)
                if (c->ready && c->fit.points.enabled && c->laidOn != worn->shapeAtRest) c->loose = c->replaced = true;

        dc::M34 refW{};
        if (!dcp::bridge::LiveRefFrame(*refCloak, refW)) {
            for (auto& c:ae->cloaks) if (c->ready) c->ClearCrossings();
            lap.to(kPartInputs);
            continue;
        }

        const auto& biped = actor->GetBiped(false);
        for (auto& c : ae->cloaks) {
            if (!c->ready) continue;
            dcp::bridge::FillBoneMats(*c, c->boneMats);
            if (biped) c->cutBody = biped->objects[int(RE::BIPED_OBJECT::kBody)].partClone;
        }

        const float stepDt = ae->isPlayer ? playerDt : std::clamp(ae->owed, 1e-4f, 0.05f);
        ae->owed = 0.0f;

        ae->jobIn = dc::FrameInput{};
        ae->jobIn.spine2World = refW;
        if (ae->shell) {
            ae->jobIn.shell = dcp::shell::Current(*ae->shell);
            ae->jobIn.hasShell = dcp::shell::FillPose(*ae->shell, ae->jobIn.shellBones,
                                                      ae->jobIn.outerGear, ae->jobIn.outerGearCount,
                                                      ae->jobIn.hipGear, &ae->jobIn.hipGearCount) &&
                                 ae->jobIn.shell != nullptr;
            const bool fit = std::any_of(ae->cloaks.begin(), ae->cloaks.end(), [](const auto& c) {
                return c && c->ready && !c->noFit;
            });
            if (fit && ae->jobIn.hasShell && wantGearMove)
                dcp::shell::PlaceBackPair(*ae->shell, ae->jobIn, maxGearOff);
            const bool cuts = std::any_of(ae->cloaks.begin(), ae->cloaks.end(), [](const auto& c) { return c->tuckUnder || c->hideCape || c->setup.hideCollar || c->hide != dcp::HideMode::Nothing; });

            if (ae->jobIn.hasShell && (halfRate ? cuts && ae->distToCam < 900.0f : (fit && wantFace) || cuts)) {
                dcp::shell::SnapshotArmour(*ae->shell, ae->jobIn);
                ae->jobIn.cutOnly = halfRate;
            }
        }
        if (auto* root3d = actor->Get3D(false)) {
            const auto& rw = root3d->world;
            dc::M34 rm{};
            for (int r = 0; r < 3; ++r) {
                for (int cI = 0; cI < 3; ++cI) rm.m[r][cI] = rw.rotate.entry[r][cI] * rw.scale;
            }
            rm.m[0][3] = rw.translate.x;
            rm.m[1][3] = rw.translate.y;
            rm.m[2][3] = rw.translate.z;

            const auto apos = actor->GetPosition();
            const dc::V3 rootT{rw.translate.x, rw.translate.y, rw.translate.z}, actT{apos.x, apos.y, apos.z};
            if (ae->rootTrackNode != root3d) {
                ae->rootTrackNode = root3d;
                ae->rootStuckFrames = 0;
                ae->rootFromActor = false;
            } else if (!ae->rootFromActor) {
                const float dAct = dc::len(actT - ae->prevActorT), dRoot = dc::len(rootT - ae->prevRootT);
                const bool stuck = dAct > 80.0f * stepDt && dAct < 60.0f && dRoot < 0.05f * dAct;
                ae->rootStuckFrames = stuck ? ae->rootStuckFrames + 1 : 0;
                if (ae->rootStuckFrames >= 15) {
                    ae->rootFromActor = true;
                    for (auto& c : ae->cloaks)
                        if (c->ready) dcp::bridge::ResyncCloak(*c);
                    spdlog::info("'{}' ({:08X}): the 3D root does not follow the actor; the cloak takes the body's speed "
                                 "from the actor's position", ae->name, ae->id);
                }
            }
            ae->prevRootT = rootT;
            ae->prevActorT = actT;
            if (ae->rootFromActor) {
                rm.m[0][3] = actT.x;
                rm.m[1][3] = actT.y;
                rm.m[2][3] = actT.z;
            }
            ae->jobIn.rootWorld = rm;
            ae->jobIn.hasRoot = dc::finiteM(rm);
        }
        float legArmour[8]{};
        if (ae->shell) dcp::shell::LimbArmour(*ae->shell, legArmour);
        dcp::world::GatherBody(actor, ae->env, cfg, ae->jobIn.capsules, legArmour);
        if (ae->shell) dcp::shell::FlapColliders(*ae->shell, ae->jobIn.capsules);
        dcp::world::GatherWorldPlanes(actor, ae->env, stepDt, cfg, refW.m[2][3], ae->jobIn.planes);
        ae->jobIn.windWorld = g_globalEnv.windWorld;

        ae->jobIn.inAir = actor->Is3DLoaded() && actor->IsInMidair();
        ae->jobIn.hitKick = dcp::world::TakeHitKick(id);
        ae->jobIn.waterZ = dcp::world::WaterZ(actor);
        const float uw = (ae->jobIn.waterZ > ap.z - 5.0f) ? ae->lastUnderwater : 0.0f;
        ae->jobIn.wetness = dcp::world::UpdateActorWetness(actor, ae->isPlayer, ae->env,
                                                           stepDt, uw, g_globalEnv, cfg);
        ae->jobIn.cameraDist = ae->distToCam;
        ae->jobIn.simTime = g_simTime;
        ae->jobParams = cfg.sim;
        ae->jobParams.faceContacts = wantFace;
        ae->jobDt = stepDt;
        lap.to(kPartInputs);

        bool allRig = true, allSheetOrRig = true;
        for (const auto& c : ae->cloaks) {
            if (!c->ready) continue;
            allRig &= c->rigMode;
            allSheetOrRig &= c->rigMode || c->sheetMode;
        }
        const bool here = !cfg.async || allRig ||
                          (allSheetOrRig && (ae->isPlayer ? !cfg.playerSolverThread : !cfg.npcSolverThread));
        if (here) {
            StepActorCloaks(*ae);
            lap.to(kPartSolve);
            UploadActor(*ae, cfg, totalStepMs);
            ae->resultReady = false;
            if (ae->isPlayer) notePlayer(*ae);
            lap.to(kPartUpload);
        } else {
            (ae->isPlayer ? g_playerJob : g_jobList).push_back(ae.get());
        }

        if (ae->isPlayer) {
            stats.shellState = ae->shell ? dcp::shell::StateName(*ae->shell) : "off";
            stats.playerOuterGear = ae->jobIn.outerGearCount;
            stats.playerWetness = ae->jobIn.wetness;
            g_diag.hipBoxes = std::max(g_diag.hipBoxes, ae->jobIn.hipGearCount);
            g_diag.planes = std::max(g_diag.planes, std::uint32_t(ae->jobIn.planes.size()));
            g_diag.rejects = ae->env.planeRejects;
        }
    }

    if (cfg.async) {
        if (!npcWorkerBusy) DispatchJobs(kNpcWorker, g_jobList);
        if (!playerWorkerBusy) DispatchJobs(kPlayerWorker, g_playerJob);
    }
    lap.to(kPartSolve);

    g_cost.pausedMax = std::max(g_cost.pausedMax, pausedActors);
    stats.actors = std::uint32_t(g_actors.size());
    stats.cloaks = totalCloaks;
    const ActorEntry* playerEntry = nullptr;
    for (const auto& [id, ae] : g_actors) {
        if (!ae) continue;
        if (ae->isPlayer) playerEntry = ae.get();
        for (const auto& c : ae->cloaks) stats.moving += c && c->ready && !c->frozen && !ae->paused;
    }
    stats.playerCapes = PlayerCapeStates(playerEntry);
    stats.playerPausedInView = pause.player && cfg.player;
    stats.stepMs = totalStepMs;
    stats.mainMs = g_lastMainMs;
    stats.paused = pausedActors;
    stats.windSpeed = g_globalEnv.windSpeed;
    stats.skyExposure = g_globalEnv.skyExposure;
    stats.fireHeat = g_globalEnv.playerHeat;
    dcp::menu::PushStats(stats);

    g_logTimer += dt;
    if (g_logTimer >= 5.0f) {
        g_logTimer = 0.0f;

        const float frames = float(std::max<std::uint32_t>(g_cost.frames, 1));
        g_lastMainMs = g_cost.sum / frames;
        if (totalCloaks > 0) {
            spdlog::info("status: {} actor(s), {} cloak(s), {:.2f} ms/frame | wind {:.0f} u/s, rain {:.2f} (sky {:.0f}%), player wet {:.0f}%, shell {}, gear {}",
                         stats.actors, stats.cloaks, stats.stepMs, stats.windSpeed, g_globalEnv.rainIntensity,
                         stats.skyExposure * 100.0f, stats.playerWetness * 100.0f, stats.shellState, stats.playerOuterGear);
            if (pause.any()) spdlog::info("first-person pause: {} wearer(s) paused, {} cloak(s) moving, {} fur collar(s) posed", pausedByView, stats.moving, posedCollars);
            if (!pause.player) {
                spdlog::info("player cloak: most vertices touching shell {} / gear {} / belt weapon {} ({} box(es)) / limbs {} / ground {} | stretch {:.2f} | slowest step {:.2f} ms",
                             g_diag.shell, g_diag.gear, g_diag.hip, g_diag.hipBoxes, g_diag.limb, g_diag.ground, g_diag.stretch, g_diag.stepMs);
                if (cfg.sim.faceContacts) spdlog::info("player contact peaks: {} faces, {} points settled, collar {} / skirt {} / armour {} / belt {} cloak triangles, {} capped pairs, {} frames at budget",
                    g_diag.faces,g_diag.settled,g_diag.collarHits,g_diag.skirtHits,g_diag.armourHits,g_diag.beltHits,g_diag.caps,g_diag.budgetHits);
                if (g_diag.fastFrames > 0) {
                    const float nf = float(g_diag.fastFrames);
                    spdlog::info("player cloak motion: moving faster than {:.0f} u/s for {} frames: actor {:.0f} u/s, the cloak's "
                                 "solver sees {:.0f}, air through the cloak {:.0f} u/s, hem out {:.1f} units (most {:.1f}, actor "
                                 "fastest {:.0f})",
                                 kFast, g_diag.fastFrames, g_diag.actorSum / nf, g_diag.bodySum / nf, g_diag.airSum / nf,
                                 g_diag.hemSum / nf, g_diag.hemMax, g_diag.actorMax);
                }
                if (g_diag.airFrames > 0)
                    spdlog::info("player in the air for {} frames: the cape let go of hanging down up to {:.0f}%", g_diag.airFrames,
                                 g_diag.riseMax * 100.0f);
                if (g_diag.bandHeld > 0)
                    spdlog::info("player collar held near its place: up to {} vertices a frame, the furthest carried {:.1f} units "
                                 "(limit {:.0f})", g_diag.bandHeld, g_diag.bandFar, 13.0f);
                if (g_diag.gear > 0) {
                    spdlog::info("player cloak: part held by back gear, largest jolt in a frame {:.2f} units (its hold moved {:.2f} / armour push {:.2f} / limb push {:.2f})",
                                 g_diag.heldShake, g_diag.shakeGear, g_diag.shakeArmour, g_diag.shakeLimb);
                }
            }
            spdlog::info("cost on the game's main thread: {:.2f} ms/frame average, {:.2f} worst (solver threads: {:.2f} ms/frame)",
                         g_lastMainMs, g_cost.worst, stats.stepMs);
            if (float cut = 0, worst = 0; dcp::bridge::TakeCutCost(cut, worst))
                spdlog::info("armour cut: {:.2f} ms average, {:.2f} worst (on its own thread)", cut, worst);
            std::string parts;
            for (int p = 0; p < kPartCount; ++p) parts += std::format(" {} {:.3f}", kPartNames[p], g_cost.part[p] / frames);
            spdlog::info("main thread by part (ms/frame):{} | most NPCs paused out of view: {}", parts, g_cost.pausedMax);
            if (const std::string mv = dcp::mvg::Summary(); !mv.empty()) spdlog::info("{}", mv);
            g_diag = PlayerDiag{};
        } else {
            spdlog::info("status: 0 active cloaks (player3D={}, render={}, scan='{}', main thread {:.3f} ms/frame)",
                         player->Get3D(false) != nullptr, stats.renderStatus,
                         g_lastPlayerScanSig.empty() ? "none" : g_lastPlayerScanSig, g_lastMainMs);
        }
        g_cost = MainCost{};
    }
}

void HookedPlayerUpdate(RE::PlayerCharacter* player, float dt) {
    if (g_origUpdate) g_origUpdate(player, dt);
    if (!g_loggedFirstUpdate) {
        g_loggedFirstUpdate = true;
        spdlog::info("hook: first PlayerCharacter::Update on tid={} (render tid={})",
                     ::GetCurrentThreadId(), dcp::render::RenderThreadId());
    }
    g_gameThread.store(::GetCurrentThreadId(), std::memory_order_relaxed);
    g_lastUpdateMs.store(NowMs(), std::memory_order_relaxed);
    dcp::mvg::NoteGameThread();
    Tick(player, dt);
}

void RenderFallbackTick() {
    if (::GetCurrentThreadId() != g_gameThread.load(std::memory_order_relaxed)) return;

    const std::int64_t now = NowMs();
    const std::int64_t last = g_lastUpdateMs.load(std::memory_order_relaxed);
    if (last <= 0 || now - last <= 250) return;
    const std::int64_t since = now - g_lastFallbackMs.load(std::memory_order_relaxed);
    if (since < 16) return;
    auto* ui = RE::UI::GetSingleton();
    if (!ui || !ui->IsMenuOpen(RE::RaceSexMenu::MENU_NAME)) return;
    if (auto* p = RE::PlayerCharacter::GetSingleton()) {
        g_lastFallbackMs.store(now, std::memory_order_relaxed);
        Tick(p, std::min(float(since) * 0.001f, 0.05f), true);
    }
}

void InstallPlayerHook() {
    const std::size_t slot = REL::Module::IsVR() ? 0xAF : 0xAD;
    REL::Relocation<std::uintptr_t> vtbl{RE::VTABLE_PlayerCharacter[0]};
    g_origUpdate = reinterpret_cast<UpdateFn>(vtbl.write_vfunc(slot, &HookedPlayerUpdate));
    spdlog::info("hook: PlayerCharacter::Update (0x{:X}) installed", slot);
}

void OnSKSEMessage(SKSE::MessagingInterface::Message* msg) {
    if (!msg) return;
    switch (msg->type) {
    case SKSE::MessagingInterface::kPostLoad:
        dcp::menu::Register();
        break;
    case SKSE::MessagingInterface::kDataLoaded:
        dcp::world::RegisterEvents();
        dcp::menu::RegisterEquipment();
        dcp::render::Install(&RenderFallbackTick);
        if (dcp::render::CallSiteHooked()) dcp::mvg::Prepare();
        InstallPlayerHook();
        break;
    case SKSE::MessagingInterface::kPostLoadGame:
        dcp::menu::ConfigureEquipment(false);
        dcp::world::ResetCaches();
        break;
    case SKSE::MessagingInterface::kPreLoadGame:
    case SKSE::MessagingInterface::kNewGame: {
        std::lock_guard lock(g_tickMutex);
        g_scans = {};
        g_viewPause = {};
        g_playerPendingDt = 0.0f;
        g_retryAttachSoon = false;
        g_copyTimer = 99.0f;
        dcp::menu::ConfigureEquipment(msg->type==SKSE::MessagingInterface::kPreLoadGame);
        g_havePrevPlayerPos = false;
        DetachAllActors();
        ForgetScans();
        g_scanTimer = 99.0f;
        break;
    }
    default:
        break;
    }
}

}

SKSEPluginInfo(
    .Version = {1, 30, 0, 0},
    .Name = "DynamicCloaks",
    .Author = "Saruzoru",
    .StructCompatibility = SKSE::StructCompatibility::Independent,
    .RuntimeCompatibility = SKSE::VersionIndependence::AddressLibrary
);

SKSEPluginLoad(const SKSE::LoadInterface* skse) {
    InitLog();
    SKSE::Init(skse, false);
    SKSE::AllocTrampoline(256);

    const auto ver = REL::Module::get().version();
    spdlog::info("DynamicCloaks {} loaded on Skyrim {}.{}.{}.{}", kVersion, ver.major(), ver.minor(), ver.patch(), ver.build());

    if (dcp::LoadConfig(dcp::Cfg())) {
        spdlog::info("config: loaded {}", dcp::IniPath().string());
    } else {
        spdlog::info("config: {} not found, using defaults", dcp::IniPath().string());
    }
    dcp::loadguard::Install(dcp::Cfg().loadGuard);

    if (auto* m = SKSE::GetMessagingInterface()) {
        m->RegisterListener(OnSKSEMessage);
    }
    return true;
}
