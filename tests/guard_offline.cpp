// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "load_guard.h"

#include <windows.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <vector>

using namespace dcp::loadguard;

namespace {
int g_bad = 0;
void Expect(bool ok, const char* what) {
    std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++g_bad;
}

CONTEXT g_home, g_end;
DWORD g_code;
volatile bool g_running = false, g_done = false;
LONG CALLBACK OnException(EXCEPTION_POINTERS* e) {
    const auto code = e->ExceptionRecord->ExceptionCode;
    if (!g_running || (code != EXCEPTION_BREAKPOINT && code != EXCEPTION_ACCESS_VIOLATION)) return EXCEPTION_CONTINUE_SEARCH;
    g_end = *e->ContextRecord;
    g_code = code;
    g_running = false;
    g_done = true;
    *e->ContextRecord = g_home;
    return EXCEPTION_CONTINUE_EXECUTION;
}

void* g_root;
std::uint32_t g_index;
int g_calls;
bool g_aligned;
void OnSkip(void* root, std::uint32_t index) {
    alignas(16) volatile char probe[16]{};
    g_aligned = reinterpret_cast<std::uintptr_t>(_AddressOfReturnAddress()) % 16 == 8;
    g_root = root;
    g_index = index;
    ++g_calls;

    char text[64];
    std::snprintf(text, sizeof(text), "%f %u", double(index) * 1.5, index);
    probe[0] = text[0];
}

struct Bed {
    std::uint8_t* mem = nullptr;
    std::uint8_t *fn, *stub, *stack, *child, *root;
    explicit Bed(const std::vector<std::uint8_t>& code) {
        mem = static_cast<std::uint8_t*>(VirtualAlloc(nullptr, 0x20000, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE));
        fn = mem, stub = mem + 0x4000, stack = mem + 0x14000, child = mem + 0x18000, root = mem + 0x19000;
        std::memcpy(fn, code.data(), code.size());
    }
    ~Bed() { VirtualFree(mem, 0, MEM_RELEASE); }

    void Go(std::size_t from, void* r12, std::uint32_t index) {
        static CONTEXT c;
        g_done = false;
        g_calls = 0;
        std::memset(&g_end, 0, sizeof(g_end));
        std::memcpy(stack + 0x38, &index, 4);
        const std::uint64_t biped = 0x1111222233334444ull;
        std::memcpy(stack + 0x100 + 0x4F, &biped, 8);
        RtlCaptureContext(&g_home);
        if (g_done) return;
        c = g_home;
        c.Rip = reinterpret_cast<std::uintptr_t>(fn + from);
        c.Rsp = reinterpret_cast<std::uintptr_t>(stack);
        c.Rbp = reinterpret_cast<std::uintptr_t>(stack + 0x100);
        c.R12 = reinterpret_cast<std::uintptr_t>(r12);
        c.R13 = reinterpret_cast<std::uintptr_t>(root);
        c.R14 = 0x1414, c.R15 = ~0ull, c.Rbx = 0xB0B, c.Rsi = 0x51, c.Rdi = 0xD1;
        g_running = true;
        RtlRestoreContext(&c, nullptr);
    }
};

std::vector<std::uint8_t> StandIn() {
    std::vector<std::uint8_t> f(0x850, 0x90);
    const auto put = [&](std::size_t at, std::initializer_list<int> b) { for (int v : b) f[at++] = std::uint8_t(v); };
    put(0x51D, {0x4D, 0x85, 0xE4, 0x74, 0x6D});
    put(0x588, {0x49, 0xC7, 0xC7, 0xFF, 0xFF, 0xFF, 0xFF, 0x49, 0x8B, 0xBC, 0x24, 0x30, 0x01, 0x00, 0x00, 0x48, 0x85, 0xFF, 0x0F, 0x84, 0x9A, 0x01, 0x00, 0x00});
    put(0x73A, {0x48, 0x8B, 0x75, 0x4F, 0x48, 0x8D, 0x1D, 0, 0, 0, 0, 0x33, 0xFF, 0x8B, 0x4C, 0x24, 0x38, 0xFF, 0xC1, 0x89, 0x4C, 0x24, 0x38, 0x41, 0x0F, 0xB7, 0x85, 0x22, 0x01, 0x00, 0x00, 0x3B, 0xC8});
    return f;
}

void Test(const char* name, const std::vector<std::uint8_t>& code) {
    std::printf("%s (%zu bytes)\n", name, code.size());
    Site s;
    const char* why = Find(code, s);
    Expect(!why, why ? why : "the place is found");
    if (why) return;
    std::printf("       patch +0x%zX, resume +0x%zX, exit +0x%zX, counter [rsp+0x%X]\n", s.patch, s.resume, s.skip, s.indexDisp);
    const std::size_t nullTest = s.patch - 0x72, endOfExit = s.skip + 33;

    Bed bed(code);
    const std::uint16_t count = 26;
    std::memcpy(bed.root + 0x122, &count, 2);
    const std::uint8_t stop = 0xCC;
    bed.fn[endOfExit] = stop;
    bed.fn[s.resume + 9] = stop;

    bed.Go(nullTest, nullptr, 24);
    Expect(g_code == EXCEPTION_ACCESS_VIOLATION && g_end.Rip == reinterpret_cast<std::uintptr_t>(bed.fn + s.patch),
           "unpatched: an empty slot crashes at this instruction");

    CONTEXT plain[2];
    bed.Go(nullTest + 0x72 - 7, bed.child, 5);
    plain[0] = g_end;
    void* const skin = bed.child + 0x400;
    std::memcpy(bed.child + 0x130, &skin, 8);
    bed.Go(nullTest + 0x72 - 7, bed.child, 5);
    plain[1] = g_end;

    std::uint8_t stub[kStubSize], patch[kPatchSize];
    const auto fn = reinterpret_cast<std::uintptr_t>(bed.fn);
    WriteStub(stub, fn, s, &OnSkip);
    std::memcpy(bed.stub, stub, sizeof(stub));
    Expect(WritePatch(patch, fn, s, reinterpret_cast<std::uintptr_t>(bed.stub)), "the stub is in reach");
    Expect(!WritePatch(patch, fn, s, fn + 0x100000000ull), "a stub out of reach is refused");
    WritePatch(patch, fn, s, reinterpret_cast<std::uintptr_t>(bed.stub));
    std::memcpy(bed.fn + s.patch, patch, sizeof(patch));
    FlushInstructionCache(GetCurrentProcess(), nullptr, 0);

    bed.Go(nullTest, nullptr, 24);
    std::uint32_t next = 0;
    std::memcpy(&next, bed.stack + 0x38, 4);
    Expect(g_code == EXCEPTION_BREAKPOINT && g_end.Rip == fn + endOfExit, "patched: an empty slot leaves by the game's exit");
    Expect(g_calls == 1 && g_root == bed.root && g_index == 24 && g_aligned, "the callback gets the mesh and the number, on an aligned stack");
    Expect(next == 25 && std::uint32_t(g_end.Rcx) == 25 && std::uint32_t(g_end.Rax) == count, "the loop goes on with the next child");
    Expect(g_end.Rsi == 0x1111222233334444ull && g_end.Rdi == 0 && g_end.R15 == ~0ull && g_end.R12 == 0 &&
               g_end.R13 == reinterpret_cast<std::uintptr_t>(bed.root) && g_end.Rsp == reinterpret_cast<std::uintptr_t>(bed.stack) &&
               g_end.Rbp == reinterpret_cast<std::uintptr_t>(bed.stack + 0x100) && g_end.Rbx == plain[0].Rbx,
           "all registers the loop keeps are right");
    const auto same = [](const CONTEXT& a, const CONTEXT& b) {
        return std::memcmp(&a.Rax, &b.Rax, 16 * 8) == 0 && a.Rip == b.Rip && (a.EFlags & 0xCD5) == (b.EFlags & 0xCD5);
    };
    const std::uint64_t none = 0;
    std::memcpy(bed.child + 0x130, &none, 8);
    bed.Go(nullTest + 0x72 - 7, bed.child, 5);
    Expect(same(g_end, plain[0]) && !g_calls, "a child without a skin: every register as before");
    std::memcpy(bed.child + 0x130, &skin, 8);
    bed.Go(nullTest + 0x72 - 7, bed.child, 5);
    Expect(same(g_end, plain[1]) && !g_calls, "a child with a skin: every register as before");

    std::vector<std::uint8_t> now(bed.fn, bed.fn + code.size());
    Site again;
    Expect(Find(now, again) != nullptr, "a patched function is refused");
    int wrong = 0, tried = 0;
    const auto vary = [&](std::size_t from, std::size_t to) {
        for (std::size_t i = from; i < to; ++i) {
            auto v = code;
            v[i] ^= 0x01;
            Site t;
            ++tried;

            const bool free = i == s.skip + 3 || (i >= s.skip + 7 && i < s.skip + 11);
            if ((Find(v, t) == nullptr) != free) ++wrong;
        }
    };
    vary(nullTest, nullTest + 5);
    vary(s.patch - 7, s.patch + 17);
    vary(s.skip, s.skip + 33);
    std::printf("       %d single-byte changes tried\n", tried);
    Expect(!wrong, "every changed instruction is refused");
    for (const std::size_t n : {std::size_t(0), std::size_t(10), s.patch, s.skip, s.skip + 20}) {
        std::vector<std::uint8_t> cut(code.begin(), code.begin() + n);
        if (!Find(cut, again)) ++wrong;
    }
    Expect(!wrong, "a function cut short is refused");
}

}

int main(int argc, char** argv) {
    AddVectoredExceptionHandler(1, &OnException);
    Test("stand-in", StandIn());
    for (int i = 1; i < argc; ++i) {
        std::ifstream f(argv[i], std::ios::binary);
        Test(argv[i], std::vector<std::uint8_t>(std::istreambuf_iterator<char>(f), {}));
    }
    std::printf(g_bad ? "guard_offline: %d FAILED\n" : "guard_offline: all checks passed\n", g_bad);
    return g_bad ? 1 : 0;
}
