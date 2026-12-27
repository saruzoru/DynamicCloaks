// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "preview_run.h"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

namespace dcp::preview {
namespace {
using Clock = std::chrono::steady_clock;
using dc::preview::Frame;
constexpr auto kStep = std::chrono::microseconds(16667);
constexpr auto kIdle = std::chrono::milliseconds(400);

struct Runner {
    std::mutex m;
    std::condition_variable cv;
    bool started = false, closed = false;
    std::uint64_t ticket = 0;
    std::optional<Models> next;
    dc::preview::Options options;
    std::uint64_t change = 0;
    Clock::time_point asked{};
    State state = State::Nothing;
    std::string why;
    std::shared_ptr<const Frame> frame;
};
Runner& R() {
    static auto* r = new Runner();
    return *r;
}

bool Equal(const dc::SimParams& a, const dc::SimParams& b) {
    static_assert(std::is_trivially_copyable_v<dc::SimParams>);
    return a.gravity == b.gravity && a.bendStiffness == b.bendStiffness && a.stretchStiffness == b.stretchStiffness && a.damping == b.damping &&
           a.inertia == b.inertia && a.restFollow == b.restFollow && a.windResponse == b.windResponse && a.moveWind == b.moveWind &&
           a.gustStrength == b.gustStrength && a.gustFreq == b.gustFreq && a.furWeight == b.furWeight && a.faceContacts == b.faceContacts &&
           a.bodyMargin == b.bodyMargin && a.limbMargin == b.limbMargin && a.steadyShoulders == b.steadyShoulders &&
           a.shoulderClampHeight == b.shoulderClampHeight && a.avoidShoulderSpikes == b.avoidShoulderSpikes &&
           a.hideCapeAtNeck == b.hideCapeAtNeck &&
           a.substeps == b.substeps && a.iterations == b.iterations;
}
bool Equal(const dc::preview::Options& a, const dc::preview::Options& b) {
    return a.mode == b.mode && a.hide == b.hide && a.hideCape == b.hideCape && a.hideCollar == b.hideCollar &&
           a.tuckUnder == b.tuckUnder &&
           a.shell == b.shell && a.meshSubdivide == b.meshSubdivide && a.placing == b.placing && a.fit == b.fit && a.running == b.running && a.mark == b.mark && Equal(a.params, b.params);
}

void Run() {
    auto& r = R();
    dc::preview::Stage stage;
    bool have = false;
    std::uint64_t mine = 0, seen = 0;
    std::shared_ptr<Frame> pool[3];
    auto due = Clock::now(), last = due;
    for (;;) {
        std::optional<Models> models;
        dc::preview::Options options;
        bool fresh = false, wait = false;
        {
            std::unique_lock lk(r.m);
            const auto live = [&] { return have && mine == r.ticket && Clock::now() - r.asked < kIdle; };
            r.cv.wait(lk, [&] { return r.next || r.closed || (live() && ((r.state != State::Failed && (!r.options.placing || stage.swings()) && r.options.mode != 2) || seen != r.change)); });
            if (r.closed) {
                r.closed = false;
                have = false;
                if (!r.next) { lk.unlock(); stage = {}; for (auto& p : pool) p.reset(); continue; }
            }
            if (r.next) {
                models = std::move(r.next);
                r.next.reset();
                mine = r.ticket;
            }
            options = r.options;
            fresh = seen != r.change;
            seen = r.change;
        }
        std::string why;
        bool ok = true;
        if (models) {
            stage = {};
            if (models->finish) models->finish();
            ok = have = stage.load(models->figure, models->cape, models->armour, options, why);
            due = last = Clock::now();
        } else if (fresh) {
            ok = stage.set(options, why);
            wait = ok;
        } else wait = true;
        if (ok && wait && (!options.placing || (!fresh && stage.swings()))) {
            const auto now = Clock::now();
            if (now - due > std::chrono::milliseconds(100)) due = now;
            else if (now < due) std::this_thread::sleep_until(due);
            due += kStep;
            const auto at = Clock::now();
            stage.step(std::chrono::duration<float>(at - last).count());
            last = at;
        }
        std::shared_ptr<Frame> out;
        if (ok) {
            for (auto& p : pool) if (!p || p.use_count() == 1) { if (!p) p = std::make_shared<Frame>(); out = p; break; }
            if (!out) out = std::make_shared<Frame>();
            stage.write(*out);
        }
        std::lock_guard lk(r.m);
        if (mine != r.ticket) continue;
        r.state = ok ? State::Ready : State::Failed;
        r.why = std::move(why);
        if (ok || models) r.frame = std::move(out);
        if (!ok && !models) have = true;
    }
}
}

std::uint64_t Ticket() {
    auto& r = R();
    std::lock_guard lk(r.m);
    r.next.reset();
    r.frame.reset();
    r.why.clear();
    r.state = State::Loading;
    return ++r.ticket;
}

void Give(std::uint64_t ticket, Models models) {
    auto& r = R();
    std::lock_guard lk(r.m);
    if (ticket != r.ticket) return;
    r.next = std::move(models);
    if (!r.started) {
        r.started = true;
        std::thread(&Run).detach();
    }
    r.cv.notify_one();
}

void Fail(std::uint64_t ticket, std::string why) {
    auto& r = R();
    std::lock_guard lk(r.m);
    if (ticket != r.ticket) return;
    r.state = State::Failed;
    r.why = std::move(why);
}

void Set(const dc::preview::Options& options) {
    auto& r = R();
    std::lock_guard lk(r.m);
    if (!Equal(options, r.options)) { r.options = options; ++r.change; }
    r.asked = Clock::now();
    if (r.started) r.cv.notify_one();
}

std::shared_ptr<const Frame> Now(State& state, std::string& why) {
    auto& r = R();
    std::lock_guard lk(r.m);
    state = r.state;
    why = r.why;
    return r.frame;
}

void Close() {
    auto& r = R();
    std::lock_guard lk(r.m);
    ++r.ticket;
    r.next.reset();
    r.frame.reset();
    r.state = State::Nothing;
    r.closed = r.started;
    if (r.started) r.cv.notify_one();
}

}
