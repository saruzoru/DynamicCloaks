// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "../src/point_text.h"

#include <cstdio>
#include <string>
#include <string_view>
#include <tuple>

namespace {
using namespace dc;

PointReader readPoints(std::string_view text) {
    PointReader reader;
    while (!text.empty()) {
        const auto end = text.find(' ');
        const auto field = text.substr(0, end);
        const auto eq = field.find('=');
        if (eq == std::string_view::npos || !reader.consume(field.substr(0, eq), field.substr(eq + 1))) {
            reader.valid = false;
            break;
        }
        if (end == std::string_view::npos) break;
        text.remove_prefix(end + 1);
        if (text.empty()) reader.valid = false;
    }
    return reader;
}

bool roundTrip(const PointFit& original) {
    for (const bool collar : {false, true}) for (const bool cape : {false, true}) {
        std::string text;
        appendPoints(text, original, collar, cape);
        auto parsed = readPoints(text);
        if (!parsed.valid || !(parsed.fit == original)) return false;
        const auto taken = takePoints(parsed, collar, cape);
        if (!(taken == original)) return false;
        std::string second;
        appendPoints(second, taken, collar, cape);
        if (second != text) return false;
    }
    return true;
}
}

#define CHECK(test) do { if (!(test)) { std::fprintf(stderr, "Failure at line %d: %s\n", __LINE__, #test); return 1; } } while (false)

int main() {
    using namespace dc;
    PointFit fit;
    CHECK(roundTrip(fit));
    std::string output = "showcape=1";
    appendPoints(output, fit, true, true);
    CHECK(output == "showcape=1");
    fit.enabled = true;
    CHECK(roundTrip(fit));
    appendPoints(output, fit, true, true);
    CHECK(output == "showcape=1 pointmode=2");

    fit.groups[0] = {{-4.1234567f, 1.2e-6f, 21.875f}};
    CHECK(fit.ready(true, true) && fit.ready(true, false) && !fit.ready(false, true) && !fit.ready(false, false));
    CHECK(roundTrip(fit));
    fit.enabled = false;
    CHECK(roundTrip(fit));
    fit.groups[0].insert(fit.groups[0].end(), {{0, 7, 20}, {4, 2, 22}, {0, -4, 23}});
    fit.groups[1] = {{-16, 1, 17}, {0, 11, 18}, {16, 1, 17}, {0, -11, 16}};
    fit.groups[2] = {{-16.5f, -10, 8}, {0, -12, 7}, {16.5f, -10, 8}};
    CHECK(fit.ready(true, true));
    CHECK(roundTrip(fit));
    fit.enabled = true;
    CHECK(roundTrip(fit));

    output.clear();
    appendPoints(output, fit, true, true);
    CHECK(output.starts_with("pointmode=1 "));
    for (const auto& [text, collar, cape, on] : {
             std::tuple{"pointmode=1 capeedge=0,-12,7", true, true, false}, {"pointmode=1 capeedge=0,-12,7", false, true, false},
             {"pointmode=1 capeedge=-9,-12,7,0,-12,7,9,-12,7", true, true, false}, {"pointmode=1 capeedge=-9,-12,7,0,-12,7,9,-12,7", false, true, true},
             {"pointmode=2 capeedge=0,-12,7", true, true, true}, {"pointmode=0 capeedge=0,-12,7", true, true, false}}) {
        auto read = readPoints(text);
        CHECK(read.valid);
        const auto count = read.fit.groups[2].size();
        const auto taken = takePoints(read, collar, cape);
        CHECK(taken.enabled == on && taken.groups[2].size() == count);
    }
    auto broken = readPoints("pointmode=1 capeedge=0,-12");
    CHECK(takePoints(broken, true, true).empty());
    const auto ordered = readPoints("capeedge=1,2,3 outerloop=4,5,6 pointmode=0 innerloop=7,8,9");
    CHECK(ordered.valid && !ordered.fit.enabled && ordered.seen == 15u);
    for (const auto& group : ordered.fit.groups) CHECK(group.size() == 1);
    CHECK(ordered.fit.groups[0].front().x == 7 && ordered.fit.groups[1].front().y == 5 &&
          ordered.fit.groups[2].front().z == 3);
    CHECK(roundTrip(ordered.fit));
    PointReader unrelated;
    CHECK(!unrelated.consume("showcape", "1"));
    CHECK(unrelated.valid && unrelated.seen == 0u && unrelated.fit.empty());

    for (auto& group : fit.groups) {
        while (group.size() < PointFit::kLimit) group.push_back({120.f, -120.f, -180.f});
        group.back() = {-120.f, 120.f, 100.f};
    }
    CHECK(roundTrip(fit));
    std::string full;
    appendPoints(full, fit, true, true);
    CHECK(!readPoints(full + ",1,2,3").valid);
    for (auto key : pointKeys) {
        PointReader twice;
        CHECK(twice.consume(key, "1,2,3") && twice.valid);
        CHECK(twice.consume(key, "4,5,6") && !twice.valid);
        for (const char* bad : {"", "1", "1,2", "1,2,3,", "1,,3", ",1,2,3", "1,2,3,4",
                                "1,2,3;4,5,6", "1,2,3x", "a,0,0", "1,2,3,4,5,6e",
                                "nan,1,2", "1,inf,2", "1,2,-inf", "1e500,2,3",
                                "120.01,0,0", "0,-120.01,0", "0,0,-180.1", "0,0,100.1"}) {
            PointReader reader;
            CHECK(reader.consume(key, bad));
            CHECK(!reader.valid);
            CHECK(reader.consume("pointmode", "1") && !reader.valid);
        }
    }
    CHECK(!readPoints("pointmode=1 pointmode=0").valid);
    CHECK(!readPoints("pointmode=1 pointmode=1").valid);
    for (const char* bad : {"", "true", "-1", "3", "01", "1.0", "0x1"}) {
        PointReader reader;
        CHECK(reader.consume("pointmode", bad) && !reader.valid);
    }
    return 0;
}
