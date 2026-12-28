// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "vb_handoff.h"

#include <array>
#include <atomic>
#include <barrier>
#include <cstdio>
#include <cstdlib>
#include <thread>

using namespace dc::vbq;

static void require(bool ok) {
    if (!ok) std::abort();
}

struct Target {
    unsigned value = 0;
    unsigned count = 0;
    unsigned releases = 0;
};

int main() {
    Target a, b;
    auto release = [](void* ptr) { ++static_cast<Target*>(ptr)->releases; };
    auto upload = [](void* ptr, const std::uint8_t* data, std::uint32_t bytes, std::uint32_t offset) {
        auto& t = *static_cast<Target*>(ptr);
        require(t.releases == 0 && bytes == 1 && offset == 0);
        ++t.count;
        t.value = data[0];
        return true;
    };
    auto x = Open(&a, release), y = Open(&b, release);
    const std::uint8_t one = 1, two = 2;
    PublishTogether({{x.get(), &one, 1}, {y.get(), &two, 1}, {x.get(), &two, 1}, {x.get(), nullptr, 0}});
    require(Flush(upload, {}).packets == 2 && a.value == 2 && b.value == 2);
    PublishTogether({{x.get(), &one, 1}, {nullptr, &one, 1}});
    PublishTogether({{x.get(), &one, 1}, {y.get(), nullptr, 1}});
    require(Flush(upload, {}).packets == 0);

    constexpr int rounds = 1000;
    std::barrier start(3);
    auto writer = [&](Queue* first, Queue* second, std::uint8_t value) {
        for (int i = 0; i < rounds; ++i) {
            start.arrive_and_wait();
            PublishTogether({{first, &value, 1}, {second, &value, 1}});
            start.arrive_and_wait();
        }
    };
    std::thread f(writer, x.get(), y.get(), 3), g(writer, y.get(), x.get(), 4);
    for (int i = 0; i < rounds; ++i) {
        start.arrive_and_wait();
        const auto count = Flush(upload, {}).packets;
        require((count == 0 || count == 2) && a.value == b.value && a.count == b.count);
        start.arrive_and_wait();
        const auto remaining = Flush(upload, {}).packets;
        require((remaining == 0 || remaining == 2) && count + remaining >= 2);
        require(a.value == b.value && a.count == b.count && (a.value == 3 || a.value == 4));
    }
    f.join();
    g.join();
    x->publish(&one, 1);
    Close(*y);
    PublishTogether({{x.get(), &two, 1}, {y.get(), &two, 1}});
    const auto closed = Flush(upload, {});
    require(closed.packets == 1 && closed.released == 1 && a.value == 1 && b.releases == 1);
    Close(*x);
    require(Flush(upload, {}).released == 1);
    x.reset();
    y.reset();
    require(a.releases == 1 && b.releases == 1);
    std::array<Target, 61> layers{};
    std::vector<std::shared_ptr<Queue>> all;
    std::vector<Packet> packets;
    for (auto& target : layers) {
        all.push_back(Open(&target, release));
        packets.push_back({all.back().get(), &one, 1});
    }
    PublishTogether(packets);
    require(Flush(upload, {}).packets == 61);
    Close(*all[30]);
    PublishTogether(packets);
    require(Flush(upload, {}).packets == 0);
    for (auto& queue : all) Close(*queue);
    require(Flush(upload, {}).released == 60);
    for (auto& target : layers) require(target.releases == 1 && target.count == 1 && target.value == 1);

    Target active, pending, consumed, dropped;
    auto p = Open(&active, release), q = Open(&pending, release), d = Open(&consumed, release);
    PublishTogether({{p.get(), &one, 1}, {q.get(), &two, 1}, {d.get(), &two, 1}});
    Drain(*d, upload);
    Close(*d);
    Close(*q);
    require(ReleaseClosedDirect() == 1 && consumed.releases == 1 && consumed.count == 1);
    require(active.releases == 0 && active.count == 0 && pending.releases == 0 && pending.count == 0);
    Drain(*q, upload);
    require(pending.count == 1 && pending.value == 2);
    require(ReleaseClosedDirect() == 1 && pending.releases == 1);
    Drain(*p, upload);
    require(active.value == 1 && active.count == 1 && ReleaseClosedDirect() == 0);
    Close(*p);
    require(ReleaseClosedDirect() == 1 && active.releases == 1);
    {
        auto lost = Open(&dropped, release);
        lost->publish(&one, 1);
        Close(*lost);
        require(ReleaseClosedDirect() == 0);
    }
    require(ReleaseClosedDirect() == 1 && !dropped.count && dropped.releases == 1);
    require(ReleaseClosedDirect() == 0);

    Target source;
    auto r = RequestReadback(&source, release);
    ReadOps ops;
    ops.maxPolls = 2;
    ops.begin = [](void* t, std::string&) { return t; };
    int polls = 0, ends = 0;
    ops.poll = [&](void* t, bool finalTry, std::vector<std::uint8_t>&, std::string&) {
        require(t == &source && finalTry == (polls == 2));
        ++polls;
        return ReadPoll::kPending;
    };
    ops.end = [&](void* t) { require(t == &source); ++ends; };
    require(Flush(upload, ops).readStarts == 1);
    require(Flush(upload, ops).readPending == 1 && r->state.load() == 0);
    require(Flush(upload, ops).readPending == 1 && r->state.load() == 0);
    require(Flush(upload, ops).readbacks == 1 && r->state.load() == 2 && r->why == "GPU readback timed out");
    r.reset();
    require(Flush(upload, ops).readPending == 0 && polls == 3 && ends == 1 && source.releases == 1);
    std::puts("PASS: duplicate queues, 61 layers, cancelled batches, 1000 reverse-order races, direct cleanup, GPU expiry and releases");
}
