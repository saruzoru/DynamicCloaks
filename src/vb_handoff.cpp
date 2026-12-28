// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "vb_handoff.h"

#include <algorithm>
#include <deque>
#include <utility>

namespace dc::vbq {
namespace {
std::mutex& Mx() {
    static auto* m = new std::mutex();
    return *m;
}
std::vector<std::shared_ptr<Queue>>& Registry() {
    static auto* v = new std::vector<std::shared_ptr<Queue>>();
    return *v;
}
std::vector<std::shared_ptr<Readback>>& Requests() {
    static auto* v = new std::vector<std::shared_ptr<Readback>>();
    return *v;
}
std::mutex& ConsumerMx() {
    static auto* m = new std::mutex();
    return *m;
}

struct InFlightRead {
    std::shared_ptr<Readback> r;
    void* token = nullptr;
    std::uint32_t polls = 0;
};
std::deque<std::shared_ptr<Readback>>& NotStarted() {
    static auto* d = new std::deque<std::shared_ptr<Readback>>();
    return *d;
}
std::vector<InFlightRead>& InFlight() {
    static auto* v = new std::vector<InFlightRead>();
    return *v;
}

void Finish(Readback& r, bool ok, std::vector<std::uint8_t>&& bytes, std::string&& why) {
    if (ok) {
        r.bytes = std::move(bytes);
    } else {
        r.why = why.empty() ? std::string("readback failed") : std::move(why);
    }
    r.state.store(ok ? 1 : 2, std::memory_order_release);
}

bool Abandoned(const std::shared_ptr<Readback>& r) { return r.use_count() == 1; }

void PumpReadbacks(const ReadOps& ops, FlushStats& st) {
    auto& flying = InFlight();
    auto& queued = NotStarted();

    if (!ops.begin || !ops.poll || !ops.end) {
        auto fail = [&st](const std::shared_ptr<Readback>& r) {
            if (Abandoned(r)) {
                ++st.readCancels;
            } else {
                Finish(*r, false, {}, "readback not available");
                ++st.readbacks;
            }
        };
        for (auto& f : flying) {
            if (ops.end) ops.end(f.token);
            fail(f.r);
        }
        flying.clear();
        for (auto& r : queued) fail(r);
        queued.clear();
        return;
    }

    std::size_t kept = 0;
    for (std::size_t i = 0; i < flying.size(); ++i) {
        auto& f = flying[i];
        bool keep = false;
        if (Abandoned(f.r)) {
            ++st.readCancels;
        } else {
            const bool finalTry = f.polls >= ops.maxPolls;
            std::vector<std::uint8_t> out;
            std::string why;
            const ReadPoll res = ops.poll(f.token, finalTry, out, why);
            if (res == ReadPoll::kPending && !finalTry) {
                ++f.polls;
                keep = true;
            } else {
                if (res == ReadPoll::kPending && why.empty()) why = "GPU readback timed out";
                Finish(*f.r, res == ReadPoll::kDone, std::move(out), std::move(why));
                ++st.readbacks;
            }
        }
        if (keep) {
            if (kept != i) flying[kept] = std::move(f);
            ++kept;
            continue;
        }
        ops.end(f.token);
        f.token = nullptr;
        f.r.reset();
    }
    flying.erase(flying.begin() + std::ptrdiff_t(kept), flying.end());

    std::uint32_t begun = 0;
    while (!queued.empty() && begun < ops.maxStartsPerFlush) {
        std::shared_ptr<Readback> r = std::move(queued.front());
        queued.pop_front();
        if (Abandoned(r)) {
            ++st.readCancels;
            continue;
        }
        if (!r->src) {
            Finish(*r, false, {}, "no source buffer");
            ++st.readbacks;
            continue;
        }
        ++begun;
        std::string why;
        void* token = ops.begin(r->src, why);
        if (!token) {
            Finish(*r, false, {}, std::move(why));
            ++st.readbacks;
            continue;
        }
        flying.push_back(InFlightRead{std::move(r), token, 0});
        ++st.readStarts;
    }
    st.readPending = std::uint32_t(flying.size() + queued.size());
}

}

struct Access {
    static std::vector<std::uint8_t>& Pending(Queue& q) { return q.pending_; }
    static std::vector<std::uint8_t>& Taken(Queue& q) { return q.taken_; }
    static bool& Closed(Queue& q) { return q.closed_; }
    static std::mutex& Producer(Queue& q) { return q.prodMx_; }
    static std::vector<std::uint8_t>& Build(Queue& q) { return q.build_; }
    static void Release(Queue& q) {
        if (q.released_) return;
        q.released_ = true;
        if (q.target_ && q.release_) q.release_(q.target_);
    }
};

Queue::~Queue() { Access::Release(*this); }

void Queue::publish(const std::uint8_t* data, std::size_t size) {
    std::lock_guard pl(prodMx_);
    if (!data || !size) return;
    build_.assign(data, data + size);
    std::lock_guard lk(Mx());
    if (closed_) return;
    pending_.swap(build_);
}

void PublishTogether(const std::vector<Packet>& packets) {
    std::vector<const Packet*> order;
    order.reserve(packets.size());
    for (const auto& p : packets) {
        if (!p.size) continue;
        if (!p.queue || !p.data || p.size > UINT32_MAX) return;
        order.push_back(&p);
    }
    if (order.empty()) return;
    std::sort(order.begin(), order.end(), [](const Packet* a, const Packet* b) {
        return a->queue == b->queue ? a > b : std::less<Queue*>{}(a->queue, b->queue);
    });
    order.erase(std::unique(order.begin(), order.end(), [](const Packet* a, const Packet* b) {
        return a->queue == b->queue;
    }), order.end());
    std::vector<std::unique_lock<std::mutex>> locks;
    locks.reserve(order.size());
    for (const auto* p : order) {
        locks.emplace_back(Access::Producer(*p->queue));
        Access::Build(*p->queue).assign(p->data, p->data + p->size);
    }
    std::lock_guard lk(Mx());
    for (const auto* p : order) if (Access::Closed(*p->queue)) return;
    for (const auto* p : order) Access::Pending(*p->queue).swap(Access::Build(*p->queue));
}

std::shared_ptr<Queue> Open(void* target, ReleaseFn release, std::uint32_t offset) {
    auto q = std::make_shared<Queue>(target, release, offset);
    std::lock_guard lk(Mx());
    Registry().push_back(q);
    return q;
}

void Close(Queue& q) {
    std::lock_guard lk(Mx());
    Access::Closed(q) = true;
}

namespace {
std::uint32_t ReleaseClosed(bool direct) {
    std::vector<std::shared_ptr<Queue>> dead;
    {
        std::lock_guard lk(Mx());
        std::erase_if(Registry(), [&](const auto& q) {
            if (!Access::Closed(*q)) return false;
            if (!Access::Pending(*q).empty() && (!direct || q.use_count() != 1)) return false;
            dead.push_back(q);
            return true;
        });
    }
    for (const auto& q : dead) Access::Release(*q);
    return std::uint32_t(dead.size());
}
}

std::uint32_t ReleaseClosedDirect() {
    std::lock_guard cl(ConsumerMx());
    return ReleaseClosed(true);
}

Readback::~Readback() {
    if (src && release) release(src);
}

std::shared_ptr<Readback> RequestReadback(void* src, ReleaseFn release) {
    auto r = std::make_shared<Readback>(src, release);
    std::lock_guard lk(Mx());
    Requests().push_back(r);
    return r;
}

FlushStats Flush(const UploadFn& upload, const ReadOps& read) {
    FlushStats st;
    std::lock_guard cl(ConsumerMx());
    static std::vector<std::shared_ptr<Queue>> work;
    std::vector<std::shared_ptr<Readback>> fresh;
    {
        std::lock_guard lk(Mx());
        work = Registry();
        for (auto& q : work) Access::Pending(*q).swap(Access::Taken(*q));
        fresh.swap(Requests());
    }
    for (auto& q : work) {
        auto& bytes = Access::Taken(*q);
        if (!bytes.empty()) {
            if (upload && upload(q->target(), bytes.data(), std::uint32_t(bytes.size()), q->offset())) {
                st.bytes += bytes.size();
            } else {
                ++st.dropped;
            }
            ++st.packets;
            bytes.clear();
        }
    }
    auto& queued = NotStarted();
    for (auto& r : fresh) queued.push_back(std::move(r));
    fresh.clear();
    PumpReadbacks(read, st);
    st.released = ReleaseClosed(false);
    work.clear();
    return st;
}

void Drain(Queue& q, const UploadFn& upload) {
    std::lock_guard cl(ConsumerMx());
    {
        std::lock_guard lk(Mx());
        Access::Pending(q).swap(Access::Taken(q));
    }
    auto& bytes = Access::Taken(q);
    if (!bytes.empty()) {
        if (upload) upload(q.target(), bytes.data(), std::uint32_t(bytes.size()), q.offset());
        bytes.clear();
    }
}

}
