// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace dc::vbq {
using ReleaseFn = void (*)(void*);

class Queue {
public:
    Queue(void* target, ReleaseFn release, std::uint32_t offset) : target_(target), release_(release), offset_(offset) {}
    ~Queue();
    Queue(const Queue&) = delete;
    Queue& operator=(const Queue&) = delete;

    void publish(const std::uint8_t* data, std::size_t size);
    void* target() const { return target_; }
    std::uint32_t offset() const { return offset_; }

private:
    friend struct Access;
    std::mutex prodMx_;
    std::vector<std::uint8_t> build_;
    std::vector<std::uint8_t> pending_;
    std::vector<std::uint8_t> taken_;
    bool closed_ = false;
    void* const target_;
    const ReleaseFn release_;
    const std::uint32_t offset_;
    bool released_ = false;
};

struct Readback {
    Readback(void* s, ReleaseFn r) : src(s), release(r) {}
    ~Readback();
    Readback(const Readback&) = delete;
    Readback& operator=(const Readback&) = delete;
    void* const src;
    const ReleaseFn release;
    std::vector<std::uint8_t> bytes;
    std::string why;
    std::atomic<int> state{0};
};

std::shared_ptr<Queue> Open(void* target, ReleaseFn release, std::uint32_t offset = 0);

struct Packet {
    Queue* queue = nullptr;
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
};
void PublishTogether(const std::vector<Packet>& packets);
void Close(Queue& q);

std::uint32_t ReleaseClosedDirect();
std::shared_ptr<Readback> RequestReadback(void* src, ReleaseFn release);

using UploadFn = std::function<bool(void*, const std::uint8_t*, std::uint32_t size, std::uint32_t offset)>;

enum class ReadPoll { kPending, kDone, kFailed };

struct ReadOps {
    std::function<void*(void* src, std::string& why)> begin;

    std::function<ReadPoll(void* token, bool finalTry, std::vector<std::uint8_t>& out, std::string& why)> poll;
    std::function<void(void* token)> end;
    std::uint32_t maxStartsPerFlush = 8;
    std::uint32_t maxPolls = 60;
};

struct FlushStats {
    std::size_t bytes = 0;
    std::uint32_t packets = 0, dropped = 0, readbacks = 0, released = 0;
    std::uint32_t readStarts = 0;
    std::uint32_t readCancels = 0;
    std::uint32_t readPending = 0;
};

FlushStats Flush(const UploadFn& upload, const ReadOps& read);
void Drain(Queue& q, const UploadFn& upload);

}
