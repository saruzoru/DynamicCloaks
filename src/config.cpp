// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include <spdlog/spdlog.h>
#include <fstream>
#include <unordered_map>
#include <unordered_set>
#include "config.h"
#include "point_text.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstdlib>
#include <cstring>
#include <format>
#include <locale>
#include <sstream>
#include <system_error>
#include <utility>

namespace dcp {
namespace {
Config g_cfg;

std::string Trim(std::string s) {
    auto isSp = [](unsigned char c) { return std::isspace(c) != 0; };
    while (!s.empty() && isSp(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
    while (!s.empty() && isSp(static_cast<unsigned char>(s.back()))) s.pop_back();
    return s;
}

std::string Lower(std::string s) {
    for (char& ch : s) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

std::vector<std::string> SplitWords(const std::string& raw) {
    std::vector<std::string> out;
    std::stringstream ss(raw);
    std::string item;
    while (std::getline(ss, item, ',')) {
        item = Lower(Trim(item));
        if (!item.empty()) out.push_back(std::move(item));
    }
    return out;
}

bool ParseMode(const std::string& word, CapeMode& mode) {
    const auto w = Lower(Trim(word));
    for (const auto m : {CapeMode::Full, CapeMode::NoFit, CapeMode::Off})
        if (w == ModeWord(m)) { mode = m; return true; }
    return false;
}

std::size_t PluginEnd(std::string_view text) {
    for (auto at = text.find(".es"); at != std::string_view::npos; at = text.find(".es", at + 1)) {
        const auto end = at + 4;
        if (end > text.size() || (text[at + 3] != 'p' && text[at + 3] != 'm' && text[at + 3] != 'l')) continue;
        if (end == text.size() || text[end] == ' ' || text[end] == '\t' || text[end] == ';' || text[end] == '#') return end;
    }
    return std::string_view::npos;
}

bool ParseKey(const std::string& value, std::string& key) {
    const auto entry = Lower(Trim(value));
    const auto bar = entry.find('|');
    if (bar == std::string::npos) return false;
    auto id = Trim(entry.substr(0, bar));
    if (id.starts_with("0x")) id.erase(0, 2);
    const auto plugin = Trim(entry.substr(bar + 1));
    const auto end = PluginEnd(plugin);
    std::uint32_t local = 0;
    const auto [last, error] = std::from_chars(id.data(), id.data() + id.size(), local, 16);
    if (id.empty() || id.size() > 8 || error != std::errc{} || last != id.data() + id.size() ||
        end == std::string::npos || end <= 4) return false;
    local &= id.size() == 8 && id.starts_with("fe") ? 0xFFFu : 0xFFFFFFu;
    if (!local) return false;
    key = std::format("{:06x}|{}", local, plugin.substr(0, end));
    return true;
}

struct OldRule { std::string key; CapeMode mode = CapeMode::Off; };
bool ParseOldRule(const std::string& value, OldRule& rule) {
    auto entry = Trim(value);
    if (const auto comma = entry.find(','); comma != std::string::npos && comma < entry.find('|')) {
        if (!ParseMode(entry.substr(0, comma), rule.mode)) return false;
        entry = entry.substr(comma + 1);
    }
    return ParseKey(entry, rule.key);
}

bool ParseHide(const std::string& word, HideMode& hide) {
    const auto w = Lower(Trim(word));
    for (const auto h : {HideMode::Nothing, HideMode::Spikes, HideMode::All})
        if (w == HideWord(h)) { hide = h; return true; }
    return false;
}

dc::Fitting ParseFitting(const std::string& text, bool paired = false) {
    dc::PointReader points;
    dc::Fitting fit;
    std::stringstream in(Lower(text));
    std::string part;
    while (in >> part) {
        const auto eq = part.find('=');
        if (eq == std::string::npos) continue;
        if (paired && points.consume(std::string_view(part).substr(0,eq), std::string_view(part).substr(eq+1))) continue;
        float val = 0.f;
        const auto res = std::from_chars(part.data() + eq + 1, part.data() + part.size(), val);
        if (res.ec != std::errc{}) continue;
        const std::string_view key(part.data(), eq);
        bool matched = false;
        for (int i = 0; i < dc::Fitting::Count; ++i) {
            if (key == dc::Fitting::kValues[i].key) {
                fit.v[i] = val;
                matched = true;
                break;
            }
        }
        if (!matched) {
            if (key == "neckinner") { fit.v[dc::Fitting::NeckInnerX] = val; fit.v[dc::Fitting::NeckInnerY] = val; }
            else if (key == "neckouter") { fit.v[dc::Fitting::NeckOuterX] = val; fit.v[dc::Fitting::NeckOuterY] = val; }
            else if (key == "neckboth") { fit.v[dc::Fitting::NeckBothX] = val; fit.v[dc::Fitting::NeckBothY] = val; }
        }
    }
    fit.clean();
    if (paired) fit.points = dc::takePoints(points, fit.showCollar(), fit.showCape());
    return fit;
}

std::string FittingText(const dc::Fitting& fit) {
    std::string out;
    for (int i = 0; i < dc::Fitting::Count; ++i)
        if (fit.v[i] != dc::Fitting::kValues[i].def)
            out += std::format("{}{}={:.4g}", out.empty() ? "" : " ", dc::Fitting::kValues[i].key, fit.v[i]);
    dc::appendPoints(out, fit.points, fit.showCollar(), fit.showCape());
    return out.empty() ? "as made" : out;
}

std::vector<std::string> SplitSlashes(const std::string& text, std::size_t n) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (out.size() + 1 < n) {
        const auto end = text.find('/', at);
        if (end == std::string::npos) break;
        out.push_back(Trim(text.substr(at, end - at)));
        at = end + 1;
    }
    auto rest = text.substr(at);
    if (const auto p = rest.find_first_of(";#"); p != std::string::npos) rest.erase(p);
    out.push_back(Trim(rest));
    return out;
}

bool ParseSetupExtra(const std::string& text, const Setup& base, Setup& set) {
    set.sim = base.sim;
    set.hideCollar = base.hideCollar;
    set.bodyShell = base.bodyShell;
    set.useSingleWeightFits = base.useSingleWeightFits;
    set.closeCapeHoles = base.closeCapeHoles;
    set.meshSubdivide = base.meshSubdivide;
    set.gearClearanceOffset = base.gearClearanceOffset;
    set.wetLook = base.wetLook;
    set.wetDarken = base.wetDarken;
    set.wetGlossBoost = base.wetGlossBoost;
    std::stringstream in(Lower(text));
    std::string tok;
    while (in >> tok) {
        const auto eq = tok.find('=');
        if (eq == std::string::npos) continue;
        const auto k = tok.substr(0, eq);
        const auto v = tok.substr(eq + 1);
        auto asB = [&](bool& out) {
            if (v == "1" || v == "true" || v == "on" || v == "yes") out = true;
            else if (v == "0" || v == "false" || v == "off" || v == "no") out = false;
        };
        auto asF = [&](float& out, float lo, float hi) {
            float f = 0.0f;
            const char* a = v.c_str() + (v.starts_with('+') ? 1 : 0);
            if (std::from_chars(a, v.c_str() + v.size(), f).ec == std::errc{} && std::isfinite(f))
                out = std::clamp(f, lo, hi);
        };
        if (k == "grav") asF(set.sim.gravity, 0.1f, 3.0f);
        else if (k == "bend") asF(set.sim.bendStiffness, 0.0f, 0.9f);
        else if (k == "stretch") asF(set.sim.stretchStiffness, 0.2f, 1.0f);
        else if (k == "damp") asF(set.sim.damping, 0.2f, 15.0f);
        else if (k == "inertia") asF(set.sim.inertia, 0.0f, 1.0f);
        else if (k == "rest") asF(set.sim.restFollow, 0.0f, 0.5f);
        else if (k == "fur") asF(set.sim.furWeight, 0.0f, 1.0f);
        else if (k == "wind") asF(set.sim.windResponse, 0.0f, 5.0f);
        else if (k == "movewind") asF(set.sim.moveWind, 0.0f, 3.0f);
        else if (k == "gust") asF(set.sim.gustStrength, 0.0f, 3.0f);
        else if (k == "gustfreq") asF(set.sim.gustFreq, 0.2f, 8.0f);
        else if (k == "maxair") asF(set.sim.maxAirSpeed, 50.0f, 1200.0f);
        else if (k == "shell") asB(set.bodyShell);
        else if (k == "singlefit") asB(set.useSingleWeightFits);
        else if (k == "closeholes") asB(set.closeCapeHoles);
        else if (k == "subdiv") {
            int iv = 0;
            if (std::from_chars(v.c_str(), v.c_str() + v.size(), iv).ec == std::errc{})
                set.meshSubdivide = std::clamp(iv, 0, 3);
        }
        else if (k == "face") asB(set.sim.faceContacts);
        else if (k == "steady") asB(set.sim.steadyShoulders);
        else if (k == "clamp") asF(set.sim.shoulderClampHeight, dc::kClampMin, dc::kClampMax);
        else if (k == "hidecollar") asB(set.hideCollar);
        else if (k == "neckhide") asB(set.sim.hideCapeAtNeck);
        else if (k == "spikes") asB(set.sim.avoidShoulderSpikes);
        else if (k == "bodymargin") asF(set.sim.bodyMargin, 0.0f, 5.0f);
        else if (k == "limbmargin") asF(set.sim.limbMargin, 0.0f, 5.0f);
        else if (k == "sandwich") asB(set.sim.outerGearSandwich);
        else if (k == "gearmargin") asF(set.sim.gearMargin, 0.0f, 4.0f);
        else if (k == "gearfric") asF(set.sim.gearFriction, 0.0f, 1.0f);
        else if (k == "gearshift") asB(set.gearClearanceOffset);
        else if (k == "gearmax") asF(set.sim.gearMaxOffset, 0.0f, 16.0f);
        else if (k == "ground") asF(set.sim.groundMargin, 0.0f, 6.0f);
        else if (k == "buoy") asF(set.sim.buoyancy, 0.0f, 2.0f);
        else if (k == "waterdrag") asF(set.sim.waterDrag, 0.5f, 20.0f);
        else if (k == "wetwt") asF(set.sim.wetWeight, 0.0f, 2.0f);
        else if (k == "wetdamp") asF(set.sim.wetDamping, 0.0f, 10.0f);
        else if (k == "wetwind") asF(set.sim.wetWindDrag, 0.0f, 8.0f);
        else if (k == "wetstick") asF(set.sim.wetStick, 0.0f, 1.0f);
        else if (k == "wetstiff") asF(set.sim.wetStiffen, 0.0f, 1.0f);
        else if (k == "wetrange") asF(set.sim.wetStickRange, 0.0f, 8.0f);
        else if (k == "wetlook") asB(set.wetLook);
        else if (k == "wetdark") asF(set.wetDarken, 0.0f, 0.7f);
        else if (k == "wetgloss") asF(set.wetGlossBoost, 1.0f, 4.0f);
    }
    return true;
}

std::string SetupExtraText(const Setup& s) {
    const Setup d{};
    std::string out;
    auto addF = [&](const char* k, float v, float dv) {
        if (std::fabs(v - dv) > 1e-4f) out += std::format("{}{}={:.4g}", out.empty() ? "" : " ", k, v);
    };
    auto addB = [&](const char* k, bool v, bool dv) {
        if (v != dv) out += std::format("{}{}={}", out.empty() ? "" : " ", k, v ? 1 : 0);
    };
    addF("grav", s.sim.gravity, d.sim.gravity);
    addF("bend", s.sim.bendStiffness, d.sim.bendStiffness);
    addF("stretch", s.sim.stretchStiffness, d.sim.stretchStiffness);
    addF("damp", s.sim.damping, d.sim.damping);
    addF("inertia", s.sim.inertia, d.sim.inertia);
    addF("rest", s.sim.restFollow, d.sim.restFollow);
    addF("fur", s.sim.furWeight, d.sim.furWeight);
    addF("wind", s.sim.windResponse, d.sim.windResponse);
    addF("movewind", s.sim.moveWind, d.sim.moveWind);
    addF("gust", s.sim.gustStrength, d.sim.gustStrength);
    addF("gustfreq", s.sim.gustFreq, d.sim.gustFreq);
    addF("maxair", s.sim.maxAirSpeed, d.sim.maxAirSpeed);
    addB("shell", s.bodyShell, d.bodyShell);
    addB("singlefit", s.useSingleWeightFits, d.useSingleWeightFits);
    addB("closeholes", s.closeCapeHoles, d.closeCapeHoles);
    if (s.meshSubdivide != d.meshSubdivide)
        out += std::format("{}subdiv={}", out.empty() ? "" : " ", s.meshSubdivide);
    addB("face", s.sim.faceContacts, d.sim.faceContacts);
    addB("steady", s.sim.steadyShoulders, d.sim.steadyShoulders);
    addF("clamp", s.sim.shoulderClampHeight, d.sim.shoulderClampHeight);
    addB("hidecollar", s.hideCollar, d.hideCollar);
    addB("neckhide", s.sim.hideCapeAtNeck, d.sim.hideCapeAtNeck);
    addB("spikes", s.sim.avoidShoulderSpikes, d.sim.avoidShoulderSpikes);
    addF("bodymargin", s.sim.bodyMargin, d.sim.bodyMargin);
    addF("limbmargin", s.sim.limbMargin, d.sim.limbMargin);
    addB("sandwich", s.sim.outerGearSandwich, d.sim.outerGearSandwich);
    addF("gearmargin", s.sim.gearMargin, d.sim.gearMargin);
    addF("gearfric", s.sim.gearFriction, d.sim.gearFriction);
    addB("gearshift", s.gearClearanceOffset, d.gearClearanceOffset);
    addF("gearmax", s.sim.gearMaxOffset, d.sim.gearMaxOffset);
    addF("ground", s.sim.groundMargin, d.sim.groundMargin);
    addF("buoy", s.sim.buoyancy, d.sim.buoyancy);
    addF("waterdrag", s.sim.waterDrag, d.sim.waterDrag);
    addF("wetwt", s.sim.wetWeight, d.sim.wetWeight);
    addF("wetdamp", s.sim.wetDamping, d.sim.wetDamping);
    addF("wetwind", s.sim.wetWindDrag, d.sim.wetWindDrag);
    addF("wetstick", s.sim.wetStick, d.sim.wetStick);
    addF("wetstiff", s.sim.wetStiffen, d.sim.wetStiffen);
    addF("wetrange", s.sim.wetStickRange, d.sim.wetStickRange);
    addB("wetlook", s.wetLook, d.wetLook);
    addF("wetdark", s.wetDarken, d.wetDarken);
    addF("wetgloss", s.wetGlossBoost, d.wetGlossBoost);
    return out.empty() ? "std" : out;
}

bool ParseSetup(const std::vector<std::string>& parts, std::size_t from, Setup& set, const Setup& fallback) {
    if (parts.size() != from + 3 || !ParseMode(parts[from], set.mode) || !ParseHide(parts[from + 1], set.hide)) return false;
    const auto tail = SplitSlashes(parts[from + 2], 4);
    const auto cape = tail.size() > 1 ? Lower(tail[1]) : "off";
    const auto shoulder = tail.size() > 2 ? Lower(tail[2]) : "over";
    if ((cape != "on" && cape != "off") || (shoulder != "over" && shoulder != "under")) return false;
    set.fit = ParseFitting(tail[0], from == 2 && Lower(parts[0]) != "any" && Lower(parts[1]) != "any");
    set.hideCape = cape == "on";
    set.tuckUnder = shoulder == "under";
    if (tail.size() > 3 && !tail[3].empty()) {
        ParseSetupExtra(tail[3], Setup{}, set);
    } else {
        set.sim = fallback.sim;
        set.hideCollar = fallback.hideCollar;
        set.bodyShell = fallback.bodyShell;
        set.useSingleWeightFits = fallback.useSingleWeightFits;
        set.closeCapeHoles = fallback.closeCapeHoles;
        set.meshSubdivide = fallback.meshSubdivide;
        set.gearClearanceOffset = fallback.gearClearanceOffset;
        set.wetLook = fallback.wetLook;
        set.wetDarken = fallback.wetDarken;
        set.wetGlossBoost = fallback.wetGlossBoost;
    }
    return true;
}

std::string SetupText(const Setup& s, bool withExtra) {
    const std::string base = std::format("{} / {} / {} / {} / {}", ModeWord(s.mode), HideWord(s.hide), FittingText(s.fit),
                                         s.hideCape ? "on" : "off", s.tuckUnder ? "under" : "over");
    return withExtra ? (base + " / " + SetupExtraText(s)) : base;
}

bool ParseAnyKey(const std::string& text, std::string& key) {
    key.clear();
    return Lower(text) == "any" || ParseKey(text, key);
}

std::vector<int> SplitInts(const std::string& raw) {
    std::vector<int> out;
    for (const auto& w : SplitWords(raw)) {
        const int v = std::atoi(w.c_str());
        if (v >= 30 && v <= 61) out.push_back(v);
    }
    return out;
}

}

Config& Cfg() { return g_cfg; }

std::string CloakKey(std::uint32_t runtimeID, std::string_view plugin, bool light) {
    if (!runtimeID || runtimeID >= 0xFF000000u || plugin.empty()) return {};

    const auto local = runtimeID & (light ? 0xFFFu : 0xFFFFFFu);
    return Lower(std::format("{:06x}|{}", local, plugin));
}

const char* ModeWord(CapeMode mode) {
    return mode == CapeMode::Off ? "off" : mode == CapeMode::NoFit ? "nofit" : "full";
}

const char* HideWord(HideMode hide) {
    return hide == HideMode::All ? "all" : hide == HideMode::Spikes ? "spikes" : "nothing";
}

const Combo* FindCombo(const Config& c, std::string_view cape, std::string_view armour) {
    for (const auto& e : c.combos)
        if (e.cape == cape && e.armour == armour) return &e;
    return nullptr;
}

void SyncGlobal(Config& c) {
    const int substeps = c.sim.substeps;
    const int iterations = c.sim.iterations;
    const float hitResponse = c.sim.hitResponse;
    const float fadeStart = c.sim.fadeStart;
    const float fadeEnd = c.sim.fadeEnd;
    c.sim = c.all.sim;
    c.sim.substeps = substeps;
    c.sim.iterations = iterations;
    c.sim.hitResponse = hitResponse;
    c.sim.fadeStart = fadeStart;
    c.sim.fadeEnd = fadeEnd;
    c.all.sim.substeps = substeps;
    c.all.sim.iterations = iterations;
    c.all.sim.hitResponse = hitResponse;
    c.all.sim.fadeStart = fadeStart;
    c.all.sim.fadeEnd = fadeEnd;
    c.bodyShell = c.all.bodyShell;
    c.useSingleWeightFits = c.all.useSingleWeightFits;
    c.closeCapeHoles = c.all.closeCapeHoles;
    c.meshSubdivide = c.all.meshSubdivide;
    c.gearClearanceOffset = c.all.gearClearanceOffset;
    c.wetLook = c.all.wetLook;
    c.wetDarken = c.all.wetDarken;
    c.wetGlossBoost = c.all.wetGlossBoost;
}

dc::SimParams EffectiveSim(const Config& c, const Setup& s) {
    dc::SimParams p = s.sim;
    p.substeps = c.sim.substeps;
    p.iterations = c.sim.iterations;
    p.hitResponse = c.sim.hitResponse;
    p.fadeStart = c.sim.fadeStart;
    p.fadeEnd = c.sim.fadeEnd;
    return p;
}

void SetCombo(Config& c, const std::string& cape, const std::string& armour, const Setup& value) {
    Setup set = value;
    if (cape.empty() || armour.empty()) set.fit.points = {};
    if (cape.empty() && armour.empty()) {
        c.all = set;
        SyncGlobal(c);
        return;
    }
    for (auto& e : c.combos)
        if (e.cape == cape && e.armour == armour) { e.set = set; e.enabled = true; e.fromPreset = false; return; }
    c.combos.push_back({cape, armour, set, true, false});
}

void SetComboEnabled(Config& c, const std::string& cape, const std::string& armour, bool enabled) {
    if (cape.empty() && armour.empty()) return;
    for (auto& e : c.combos) {
        if (e.cape != cape || e.armour != armour) continue;
        e.enabled = enabled;
        e.fromPreset = false;
        return;
    }
    if (enabled) c.combos.push_back({cape, armour, RawSetupFor(c, cape, armour), true, false});
}

void ClearCombo(Config& c, std::string_view cape, std::string_view armour) {
    std::erase_if(c.combos, [&](const Combo& e) { return e.cape == cape && e.armour == armour; });
}

const Setup& RawSetupFor(const Config& c, std::string_view cape, std::string_view armour, Level* from) {
    const Combo* at[3] = {};
    for (const auto& e : c.combos) {
        if (!e.enabled) continue;
        const bool isCape = !cape.empty() && e.cape == cape, isArmour = !armour.empty() && e.armour == armour;
        if (isCape && isArmour) at[0] = &e;
        else if (isCape && e.armour.empty()) at[1] = &e;
        else if (isArmour && e.cape.empty()) at[2] = &e;
    }
    for (int i = 0; i < 3; ++i)
        if (at[i]) {
            if (from) *from = Level(i);
            return at[i]->set;
        }
    if (from) *from = Level::All;
    return c.all;
}

const Setup& SetupFor(const Config& c, std::string_view cape, std::string_view armour, Level* from) {
    if (c.forceGlobal) {
        if (from) *from = Level::All;
        return c.all;
    }
    return RawSetupFor(c, cape, armour, from);
}

bool AnyHide(const Config& c) {
    const auto cuts = [](const Setup& s) {
        return s.mode != CapeMode::Off && ((s.mode == CapeMode::Full && s.tuckUnder) ||
               s.hideCape || s.hideCollar || s.hide != HideMode::Nothing);
    };
    if (c.forceGlobal) return cuts(c.all);
    return cuts(c.all) || std::any_of(c.combos.begin(), c.combos.end(),
                                     [&](const Combo& e) { return e.enabled && cuts(e.set); });
}

std::string FittingName(std::string_view typed) {
    std::string out;
    for (const char ch : typed) out += std::strchr("/;#=\r\n\t", ch) ? ' ' : ch;
    return Trim(out);
}

std::filesystem::path IniPath() {
    return std::filesystem::path("Data") / "SKSE" / "Plugins" / "DynamicCloaks.ini";
}

std::filesystem::path PresetsDir() {
    return IniPath().parent_path() / "DynamicCloaks";
}

std::string PresetFileName(std::string_view typed) {
    std::string out;
    for (const char ch : typed) {
        if (std::strchr("\\/:*?\"<>|\r\n\t", ch) || ch == ' ') {
            if (!out.empty() && out.back() != ' ') out += ' ';
        } else {
            out += ch;
        }
    }
    out = Trim(out);
    if (out.size() >= 4 && Lower(out.substr(out.size() - 4)) == ".ini")
        out = Trim(out.substr(0, out.size() - 4));
    while (!out.empty() && (out.back() == '.' || out.back() == ' ')) out.pop_back();
    if (out == "." || out == "..") out.clear();
    if (out.size() > 60) {
        out.resize(60);
        out = Trim(out);
    }
    return out;
}

void RebuildFilters(Config& c) {
    c.extraCapeShapes = SplitWords(c.extraCapeShapesRaw);
    c.notCapeWords = SplitWords(c.notCapeWordsRaw);
    c.furWords = SplitWords(c.furWordsRaw);
    c.excludeShapes = SplitWords(c.excludeShapesRaw);
    c.includeItems = SplitWords(c.includeItemsRaw);
    c.excludeItems = SplitWords(c.excludeItemsRaw);
    c.extraBackpackSlots = SplitInts(c.extraBackpackSlotsRaw);
    c.backpackKeywords = SplitWords(c.backpackKeywordsRaw);
}

void RemoveExcludedName(Config& c, std::string name) {
    std::stringstream names(c.excludeItemsRaw);
    std::string item;
    c.excludeItemsRaw.clear();
    while (std::getline(names, item, ',')) {
        item = Trim(item);
        if (item.empty() || Lower(item) == name) continue;
        if (!c.excludeItemsRaw.empty()) c.excludeItemsRaw += ',';
        c.excludeItemsRaw += item;
    }
    RebuildFilters(c);
}

void ApplyPreset(Preset preset, dc::SimParams& p) {
    switch (preset) {
    case Preset::Default: {
        const dc::SimParams d{};
        p.gravity = d.gravity;
        p.bendStiffness = d.bendStiffness;
        p.stretchStiffness = d.stretchStiffness;
        p.damping = d.damping;
        p.inertia = d.inertia;
        p.restFollow = d.restFollow;
        p.windResponse = d.windResponse;
        p.moveWind = d.moveWind;
        p.gustStrength = d.gustStrength;
        p.gustFreq = d.gustFreq;
        break;
    }
    case Preset::HeavyWool:
        p.gravity = 1.15f;
        p.bendStiffness = 0.55f;
        p.stretchStiffness = 0.98f;
        p.damping = 2.4f;
        p.inertia = 0.84f;
        p.restFollow = 0.0f;
        p.windResponse = 0.95f;
        p.moveWind = 0.45f;
        p.gustStrength = 0.35f;
        p.gustFreq = 1.6f;
        break;
    case Preset::ImperialLinen:
        p.gravity = 1.0f;
        p.bendStiffness = 0.25f;
        p.stretchStiffness = 0.96f;
        p.damping = 1.6f;
        p.inertia = 0.88f;
        p.restFollow = 0.0f;
        p.windResponse = 1.35f;
        p.moveWind = 0.60f;
        p.gustStrength = 0.55f;
        p.gustFreq = 2.0f;
        break;
    case Preset::FlowingSilk:
        p.gravity = 0.85f;
        p.bendStiffness = 0.10f;
        p.stretchStiffness = 0.95f;
        p.damping = 1.15f;
        p.inertia = 0.93f;
        p.restFollow = 0.0f;
        p.windResponse = 1.9f;
        p.moveWind = 0.80f;
        p.gustStrength = 0.90f;
        p.gustFreq = 2.6f;
        break;
    }
}

bool LoadConfig(Config& c) {
    c = Config{};
    RebuildFilters(c);
    std::ifstream f(IniPath());
    if (!f) {
        LoadPresets(c);
        return false;
    }
    std::string line, sec;
    std::vector<OldRule> blacklist, oldCapes, oldArmours;
    std::vector<std::tuple<bool, std::string, std::string>> pendingSetups;
    bool haveAll = false, oldAll = false, oldHide = false;
    CapeMode oldMode = CapeMode::Full;
    std::string rawAll;
    bool first = true;
    while (std::getline(f, line)) {
        if (std::exchange(first, false) && line.starts_with("\xEF\xBB\xBF")) line.erase(0, 3);

        const bool items = sec == "blacklist" || sec == "capes" || sec == "armours";
        const bool setups = sec == "setups";
        if (const auto p = line.find_first_of(";#"); p != std::string::npos &&
            ((!items && !setups) || line.find('=') > p || (items && line.find('|') > p))) line.erase(p);
        line = Trim(line);
        if (line.empty()) continue;
        if (line.front() == '[' && line.back() == ']') {
            sec = Lower(Trim(line.substr(1, line.size() - 2)));
            if (sec == "armors") sec = "armours";
            continue;
        }
        const auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = Lower(Trim(line.substr(0, eq)));
        const std::string val = Trim(line.substr(eq + 1));
        const std::string word = Lower(val);

        const char* const from = val.c_str() + (val.starts_with('+') ? 1 : 0);
        const char* const to = val.c_str() + val.size();
        auto asBool = [&](bool& out) {
            if (word == "1" || word == "true" || word == "yes" || word == "on") out = true;
            else if (word == "0" || word == "false" || word == "no" || word == "off") out = false;
        };
        auto asFloat = [&](float& out, float lo, float hi) {
            float v = 0.0f;
            if (std::from_chars(from, to, v).ec == std::errc{} && std::isfinite(v)) out = std::clamp(v, lo, hi);
        };
        auto asInt = [&](int& out, int lo, int hi) {
            int v = 0;
            if (std::from_chars(from, to, v).ec == std::errc{}) out = std::clamp(v, lo, hi);
        };

        if (sec == "general") {
            if (key == "benabled") asBool(c.enabled);
            else if (key == "bonecloakatatime") asBool(c.oneCloakAtATime);
            else if (key == "basync") asBool(c.async);
            else if (key == "bplayer") asBool(c.player);
            else if (key == "bnpcs") asBool(c.npcs);
            else if (key == "bpauseplayerfirstperson") asBool(c.pausePlayerFirstPerson);
            else if (key == "bpausenpcfirstperson") asBool(c.pauseNPCFirstPerson);
            else if (key == "btakeoversmp") asBool(c.takeOverSMP);
            else if (key == "btakeoverstatic") asBool(c.takeOverStatic);
            else if (key == "bbuiltincapes") asBool(c.builtInCapes);
            else if (key == "blivenormals") asBool(c.liveNormals);
            else if (key == "blogverbose") asBool(c.logVerbose);
        } else if (sec == "motion") {
            if (key == "fgravity") asFloat(c.all.sim.gravity, 0.1f, 3.0f);
            else if (key == "fbendstiffness") asFloat(c.all.sim.bendStiffness, 0.0f, 0.9f);
            else if (key == "fstretchstiffness") asFloat(c.all.sim.stretchStiffness, 0.2f, 1.0f);
            else if (key == "fdamping") asFloat(c.all.sim.damping, 0.2f, 15.0f);
            else if (key == "finertia") asFloat(c.all.sim.inertia, 0.0f, 1.0f);
            else if (key == "frestfollow") asFloat(c.all.sim.restFollow, 0.0f, 0.5f);
            else if (key == "isubsteps") asInt(c.sim.substeps, 6, 16);
            else if (key == "iiterations") asInt(c.sim.iterations, 1, 4);
            else if (key == "ffurweight") asFloat(c.all.sim.furWeight, 0.0f, 1.0f);
            else if (key == "ffadestart") asFloat(c.sim.fadeStart, 100.0f, 5000.0f);
            else if (key == "ffadeend") asFloat(c.sim.fadeEnd, 200.0f, 8000.0f);
        } else if (sec == "wind") {
            if (key == "fwindresponse") asFloat(c.all.sim.windResponse, 0.0f, 5.0f);
            else if (key == "fmovewind") asFloat(c.all.sim.moveWind, 0.0f, 3.0f);
            else if (key == "fguststrength") asFloat(c.all.sim.gustStrength, 0.0f, 3.0f);
            else if (key == "fgustfreq") asFloat(c.all.sim.gustFreq, 0.2f, 8.0f);
            else if (key == "fmaxairspeed") asFloat(c.all.sim.maxAirSpeed, 50.0f, 1200.0f);
        } else if (sec == "collisions") {
            if (key == "bbodyshell") asBool(c.all.bodyShell);
            else if (key == "bclosecapeholes") asBool(c.all.closeCapeHoles);
            else if (key == "imeshsubdivide") asInt(c.all.meshSubdivide, 0, 3);
            else if (key == "busesingleweightfits") asBool(c.all.useSingleWeightFits);
            else if (key == "bhidecollarclipping") asBool(c.all.hideCollar);
            else if (key == "bhidecapeatneck") asBool(c.all.sim.hideCapeAtNeck);
            else if (key == "bhideclippingarmor") asBool(oldHide);
            else if (key == "bfacecontacts") asBool(c.all.sim.faceContacts);
            else if (key == "bsteadyshoulders") asBool(c.all.sim.steadyShoulders);
            else if (key == "fshoulderclampheight") asFloat(c.all.sim.shoulderClampHeight, dc::kClampMin, dc::kClampMax);
            else if (key == "bavoidshoulderspikes") asBool(c.all.sim.avoidShoulderSpikes);
            else if (key == "fbodymargin") asFloat(c.all.sim.bodyMargin, 0.0f, 5.0f);
            else if (key == "flimbmargin") asFloat(c.all.sim.limbMargin, 0.0f, 5.0f);
            else if (key == "farmourfallbackpad") asFloat(c.armourFallbackPad, 0.0f, 8.0f);
            else if (key == "boutergearsandwich") asBool(c.all.sim.outerGearSandwich);
            else if (key == "fgearmargin") asFloat(c.all.sim.gearMargin, 0.0f, 4.0f);
            else if (key == "fgearfriction") asFloat(c.all.sim.gearFriction, 0.0f, 1.0f);
            else if (key == "bgearclearanceoffset") asBool(c.all.gearClearanceOffset);
            else if (key == "fgearmaxoffset") asFloat(c.all.sim.gearMaxOffset, 0.0f, 16.0f);
            else if (key == "bworldplanes") asBool(c.worldPlanes);
            else if (key == "fgroundmargin") asFloat(c.all.sim.groundMargin, 0.0f, 6.0f);
        } else if (sec == "water") {
            if (key == "fbuoyancy") asFloat(c.all.sim.buoyancy, 0.0f, 2.0f);
            else if (key == "fwaterdrag") asFloat(c.all.sim.waterDrag, 0.5f, 20.0f);
        } else if (sec == "wetness") {
            if (key == "bwetness") asBool(c.wetness);
            else if (key == "frainsoaktime") asFloat(c.rainSoakTime, 5.0f, 300.0f);
            else if (key == "frainmaxwet") asFloat(c.rainMaxWet, 0.0f, 1.0f);
            else if (key == "fdrytime") asFloat(c.dryTime, 10.0f, 600.0f);
            else if (key == "ffiredryboost") asFloat(c.fireDryBoost, 1.0f, 20.0f);
            else if (key == "fwetweight") asFloat(c.all.sim.wetWeight, 0.0f, 2.0f);
            else if (key == "fwetdamping") asFloat(c.all.sim.wetDamping, 0.0f, 10.0f);
            else if (key == "fwetwinddrag") asFloat(c.all.sim.wetWindDrag, 0.0f, 8.0f);
            else if (key == "fwetstick") asFloat(c.all.sim.wetStick, 0.0f, 1.0f);
            else if (key == "fwetstiffen") asFloat(c.all.sim.wetStiffen, 0.0f, 1.0f);
            else if (key == "fwetstickrange") asFloat(c.all.sim.wetStickRange, 0.0f, 8.0f);
            else if (key == "bwetlook") asBool(c.all.wetLook);
            else if (key == "fwetdarken") asFloat(c.all.wetDarken, 0.0f, 0.7f);
            else if (key == "iwetdarkendepthtest") c.wetDarkenDepthTest = word == "4" ? 4 : 1;
            else if (key == "fwetglossboost") asFloat(c.all.wetGlossBoost, 1.0f, 4.0f);
        } else if (sec == "hits") {
            if (key == "fhitresponse") asFloat(c.sim.hitResponse, 0.0f, 3.0f);
        } else if (sec == "npcs") {
            if (key == "imaxnpcs") asInt(c.maxNPCs, 0, 40);
            else if (key == "fnpcdistance") asFloat(c.npcDistance, 200.0f, 4000.0f);
            else if (key == "inpcfullrate") asInt(c.npcFullRate, 0, 20);
        } else if (sec == "performance") {
            if (key == "bpauseoffscreennpcs") asBool(c.pauseOffscreenNPCs);
            else if (key == "bnpcsolverthread") asBool(c.npcSolverThread);
            else if (key == "bplayersolverthread") asBool(c.playerSolverThread);
            else if (key == "basyncattach") asBool(c.asyncAttach);
        } else if (sec == "rendering") {
            if (key == "bmotionvectors") asBool(c.motionVectors);
            else if (key == "bmotionvectordebug") asBool(c.motionVectorDebug);
        } else if (sec == "game") {
            if (key == "bloadguard") asBool(c.loadGuard);
            else if (key == "bhidesecondcopy") asBool(c.hideSecondCopy);
        } else if (setups) {
            if (key == "bforceglobal") asBool(c.forceGlobal);
            else if (key == "sall") rawAll = val;
            else if (key.starts_with("ssetup") || key.starts_with("sinactivesetup"))
                pendingSetups.emplace_back(key.starts_with("ssetup"), key, val);
            else if (key.starts_with("sfitting")) {
                const auto parts = SplitSlashes(val, 2);
                const auto name = FittingName(parts[0]);
                if (parts.size() != 2 || name.empty()) spdlog::warn("config: [Setups] {} = {}: not understood, left out", key, val);
                else if (std::none_of(c.fittings.begin(), c.fittings.end(), [&](const auto& f) { return f.name == name; }))
                    c.fittings.push_back({name, ParseFitting(parts[1])});
            } else if (key == "bpreview") asBool(c.preview);
        } else if (sec == "capes" && key == "sallcapes") {
            oldAll = ParseMode(val, oldMode);
            if (!oldAll) spdlog::warn("config: [Capes] sAllCapes = {}: not full, nofit or off", val);
        } else if (items) {
            OldRule rule;
            auto& rules = sec == "armours" ? oldArmours : sec == "blacklist" ? blacklist : oldCapes;
            if (!ParseOldRule(val, rule)) spdlog::warn("config: [{}] {} = {}: not understood, left out", sec, key, val);
            else if (std::none_of(rules.begin(), rules.end(), [&](const auto& o) { return o.key == rule.key; })) rules.push_back(std::move(rule));
        } else if (sec == "filter") {
            if (key == "sextracapeshapes") c.extraCapeShapesRaw = val;
            else if (key == "snotcapewords") c.notCapeWordsRaw = val;
            else if (key == "sfurwords") c.furWordsRaw = val;
            else if (key == "sexcludeshapes") c.excludeShapesRaw = val;
            else if (key == "sincludeitems") c.includeItemsRaw = val;
            else if (key == "sexcludeitems") c.excludeItemsRaw = val;
            else if (key == "sextrabackpackslots") c.extraBackpackSlotsRaw = val;
            else if (key == "sbackpackkeywords") c.backpackKeywordsRaw = val;
        }
    }
    SyncGlobal(c);
    if (!rawAll.empty()) {
        Setup set = c.all;
        if (ParseSetup(SplitSlashes(rawAll, 3), 0, set, c.all)) {
            c.all = set;
            haveAll = true;
            SyncGlobal(c);
        } else {
            spdlog::warn("config: [Setups] sAll = {}: not understood, left out", rawAll);
        }
    }
    for (const auto& [enabled, key, val] : pendingSetups) {
        Combo e;
        e.enabled = enabled;
        const auto parts = SplitSlashes(val, 5);
        if (parts.size() != 5 || !ParseAnyKey(parts[0], e.cape) || !ParseAnyKey(parts[1], e.armour) ||
            (e.cape.empty() && e.armour.empty()) || !ParseSetup(parts, 2, e.set, c.all))
            spdlog::warn("config: [Setups] {} = {}: not understood, left out", key, val);
        else if (!FindCombo(c, e.cape, e.armour)) c.combos.push_back(std::move(e));
    }

    if (!haveAll) {
        if (oldAll) c.all.mode = oldMode;
        if (oldHide) c.all.hide = HideMode::All;
    }
    for (auto& rule : blacklist)
        if (std::none_of(oldCapes.begin(), oldCapes.end(), [&](const auto& o) { return o.key == rule.key; })) oldCapes.push_back(std::move(rule));
    std::erase_if(oldArmours, [](const OldRule& r) { return r.mode == CapeMode::Full; });
    const auto old = [&](const std::string& cape, const std::string& armour, CapeMode mode) {
        if (!FindCombo(c, cape, armour)) {
            Setup s = c.all;
            s.mode = mode;
            s.fit = {};
            c.combos.push_back({cape, armour, s});
        }
    };
    for (const auto& cape : oldCapes) {
        old(cape.key, {}, cape.mode);
        for (const auto& armour : oldArmours)
            if (armour.mode > cape.mode) old(cape.key, armour.key, armour.mode);
    }
    for (const auto& armour : oldArmours) old({}, armour.key, std::max(armour.mode, c.all.mode));
    SyncGlobal(c);
    RebuildFilters(c);
    LoadPresets(c);
    return true;
}

int LoadPresets(Config& c) {
    const auto dir = PresetsDir();
    std::error_code ec;
    if (!std::filesystem::exists(dir, ec) || !std::filesystem::is_directory(dir, ec)) return 0;

    std::vector<std::filesystem::path> files;
    for (const auto& ent : std::filesystem::directory_iterator(dir, ec)) {
        if (ec) break;
        if (!ent.is_regular_file(ec)) continue;
        if (Lower(ent.path().extension().string()) == ".ini") files.push_back(ent.path());
    }
    std::sort(files.begin(), files.end(), [](const auto& a, const auto& b) {
        return Lower(a.filename().string()) < Lower(b.filename().string());
    });

    int loaded = 0;
    for (const auto& path : files) {
        std::ifstream f(path);
        if (!f) continue;
        std::string line, sec;
        bool first = true;
        bool anyEntry = false;
        while (std::getline(f, line)) {
            if (std::exchange(first, false) && line.starts_with("\xEF\xBB\xBF")) line.erase(0, 3);
            const auto t = Trim(line);
            if (t.empty() || t[0] == ';' || t[0] == '#') continue;
            if (t.front() == '[' && t.back() == ']') {
                sec = Lower(Trim(t.substr(1, t.size() - 2)));
                continue;
            }
            if (sec != "setups") continue;
            const auto eq = t.find('=');
            if (eq == std::string::npos) continue;
            const auto key = Lower(Trim(t.substr(0, eq)));
            const auto val = Trim(t.substr(eq + 1));
            if (key.starts_with("ssetup") || key.starts_with("sinactivesetup")) {
                Combo e;
                e.enabled = key.starts_with("ssetup");
                e.fromPreset = true;
                const auto parts = SplitSlashes(val, 5);
                if (parts.size() != 5 || !ParseAnyKey(parts[0], e.cape) || !ParseAnyKey(parts[1], e.armour) ||
                    (e.cape.empty() && e.armour.empty()) || !ParseSetup(parts, 2, e.set, c.all)) {
                    spdlog::warn("config: preset {} {} = {}: not understood, left out", path.filename().string(), key, val);
                    continue;
                }
                const auto it = std::find_if(c.combos.begin(), c.combos.end(),
                                             [&](const Combo& x) { return x.cape == e.cape && x.armour == e.armour; });
                if (it == c.combos.end()) {
                    c.combos.push_back(std::move(e));
                    anyEntry = true;
                } else if (it->fromPreset) {
                    *it = std::move(e);
                    anyEntry = true;
                }
            } else if (key.starts_with("sfitting")) {
                const auto parts = SplitSlashes(val, 2);
                const auto name = parts.empty() ? std::string{} : FittingName(parts[0]);
                if (parts.size() != 2 || name.empty()) {
                    spdlog::warn("config: preset {} {} = {}: not understood, left out", path.filename().string(), key, val);
                    continue;
                }
                NamedFitting nf{name, ParseFitting(parts[1]), true};
                const auto it = std::find_if(c.fittings.begin(), c.fittings.end(),
                                             [&](const NamedFitting& x) { return x.name == nf.name; });
                if (it == c.fittings.end()) {
                    c.fittings.push_back(std::move(nf));
                    anyEntry = true;
                } else if (it->fromPreset) {
                    *it = std::move(nf);
                    anyEntry = true;
                }
            }
        }
        if (anyEntry) ++loaded;
    }
    if (loaded > 0) spdlog::info("config: loaded {} preset file(s) from {}", loaded, dir.string());
    return loaded;
}

bool ExportPreset(const std::filesystem::path& path, const std::vector<Combo>& combos,
                  const std::vector<NamedFitting>& fittings) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "; Dynamic Cloaks preset - drop into Data\\SKSE\\Plugins\\DynamicCloaks\\\n"
        << "[Setups]\n";
    const auto key = [](const std::string& k) { return k.empty() ? std::string("any") : k; };
    std::size_t si = 0;
    for (const auto& e : combos) {
        out << (e.enabled ? "sSetup" : "sInactiveSetup") << ++si << " = "
            << key(e.cape) << " / " << key(e.armour) << " / " << SetupText(e.set, true) << "\n";
    }
    std::size_t fi = 0;
    for (const auto& nf : fittings) {
        out << "sFitting" << ++fi << " = " << nf.name << " / " << FittingText(nf.fit) << "\n";
    }
    std::ofstream f(path, std::ios::trunc);
    if (!f) return false;
    f << out.str();
    f.close();
    return !f.fail();
}

std::string ConfigText(const Config& c) {
    std::ostringstream f;
    f.imbue(std::locale::classic());
    auto b = [](bool v) { return v ? 1 : 0; };
    f << "; Dynamic Cloaks settings\n"
      << "; Dynamic cloth physics is the main feature. All other features are experimental.\n"
      << "; The settings menu writes this file again after every change. Your own notes in it are lost then.\n\n"
      << "[General]\n"
      << "bEnabled = " << b(c.enabled) << "\n"
      << "; Player only. Equipping a cape or pelt cloak removes the other worn cloak.\n"
      << "bOneCloakAtATime = " << b(c.oneCloakAtATime) << "\n"
      << "bAsync = " << b(c.async) << "\n"
      << "bPlayer = " << b(c.player) << "\n"
      << "bNPCs = " << b(c.npcs) << "\n"
      << "; Pause cape physics in first person. Return to third person to resume.\n"
      << "bPausePlayerFirstPerson = " << b(c.pausePlayerFirstPerson) << "\n"
      << "bPauseNPCFirstPerson = " << b(c.pauseNPCFirstPerson) << "\n"
      << "bTakeOverSMP = " << b(c.takeOverSMP) << "\n"
      << "bTakeOverStatic = " << b(c.takeOverStatic) << "\n"
      << "bBuiltInCapes = " << b(c.builtInCapes) << "\n"
      << "bLiveNormals = " << b(c.liveNormals) << "\n"
      << "bLogVerbose = " << b(c.logVerbose) << "\n\n"
      << "[Motion]\n"
      << "; Gravity multiplier (1.0 = ~9.8 m/s^2)\n"
      << "fGravity = " << c.all.sim.gravity << "\n"
      << "; Bending resistance (0 = silk, 0.25 = linen, 0.55 = heavy wool). Cloaks that are not one sheet (fur pelts, layered\n"
      << "; cloaks) keep at least 0.25\n"
      << "fBendStiffness = " << c.all.sim.bendStiffness << "\n"
      << "; Structural edge stretch stiffness (0..1)\n"
      << "fStretchStiffness = " << c.all.sim.stretchStiffness << "\n"
      << "; Air / velocity damping (1/s). Cloaks that are not one sheet keep at least 1.6\n"
      << "fDamping = " << c.all.sim.damping << "\n"
      << "; How much the cloak swings on starts, stops, jumps and turns (0..1). Cloaks that are not one sheet keep at most 0.88\n"
      << "fInertia = " << c.all.sim.inertia << "\n"
      << "; Soft spring back toward rest drape (0 = pure physical cloth, >0 = gentle posture assist)\n"
      << "fRestFollow = " << c.all.sim.restFollow << "\n"
      << "; Most solver steps per frame (6..16). Steps are 1/300 s; below 300 / this value FPS the cloak runs slow\n"
      << "iSubsteps = " << c.sim.substeps << "\n"
      << "; Constraint and collision passes per step (1..4)\n"
      << "iIterations = " << c.sim.iterations << "\n"
      << "; How much heavier fur and pelt cloaks hang than capes: more weight, less lift and flutter (0 = like a cape, 1 = most)\n"
      << "fFurWeight = " << c.all.sim.furWeight << "\n"
      << "; Distance fade start/end (units from camera)\n"
      << "fFadeStart = " << c.sim.fadeStart << "\n"
      << "fFadeEnd = " << c.sim.fadeEnd << "\n\n"
      << "[Wind]\n"
      << "; Response to Skyrim weather wind (0..4)\n"
      << "fWindResponse = " << c.all.sim.windResponse << "\n"
      << "; Oncoming air from actor movement (0..2)\n"
      << "fMoveWind = " << c.all.sim.moveWind << "\n"
      << "; Travelling cloth flutter & gust turbulence (0..2)\n"
      << "fGustStrength = " << c.all.sim.gustStrength << "\n"
      << "; Flutter wave frequency (Hz)\n"
      << "fGustFreq = " << c.all.sim.gustFreq << "\n"
      << "; Air speed ceiling (units/s)\n"
      << "fMaxAirSpeed = " << c.all.sim.maxAirSpeed << "\n\n"
      << "[Collisions]\n"
      << "; Bake per-actor TorsoShell from worn armour meshes\n"
      << "bBodyShell = " << b(c.all.bodyShell) << "\n"
      << "; Switch off to fit single-weight profiles automatically. Two-weight fits still apply.\n"
      << "bUseSingleWeightFits = " << b(c.all.useSingleWeightFits) << "\n"
      << "; Join matching seams and fill small holes on the worn cloak. Leaves mesh files unchanged.\n"
      << "bCloseCapeHoles = " << b(c.all.closeCapeHoles) << "\n"
      << "; Subdivide low-poly capes for smoother curves and fitting (0 = off, 1 = 4x, 2 = 16x, 3 = 64x; auto-capped on dense meshes)\n"
      << "iMeshSubdivide = " << c.all.meshSubdivide << "\n"
      << "; Check cloak triangles against worn armour and belt gear\n"
      << "bFaceContacts = " << b(c.all.sim.faceContacts) << "\n"
      << "; Keep wind below the shoulders and smooth high points around the collar.\n"
      << "bSteadyShoulders = " << b(c.all.sim.steadyShoulders) << "\n"
      << "; Height above Spine2 in game units (0 to 24). Higher frees more cloth. Zero is the old height.\n"
      << "fShoulderClampHeight = " << dc::clampHeight(c.all.sim.shoulderClampHeight) << "\n"
      << "; Hide collar cloth that clips through armour. Requires bBodyShell.\n"
      << "bHideCollarClipping = " << b(c.all.hideCollar) << "\n"
      << "; Temporarily hide cloak faces entering the neck or head. Requires bBodyShell.\n"
      << "bHideCapeAtNeck = " << b(c.all.sim.hideCapeAtNeck) << "\n"
      << "; Pull the cloak towards the neck on a spiked shoulder\n"
      << "bAvoidShoulderSpikes = " << b(c.all.sim.avoidShoulderSpikes) << "\n"
      << "; Minimum clearance outside armour/body surface (units)\n"
      << "fBodyMargin = " << c.all.sim.bodyMargin << "\n"
      << "; Minimum clearance outside limb capsules (units)\n"
      << "fLimbMargin = " << c.all.sim.limbMargin << "\n"
      << "; Extra padding when TorsoShell is not yet baked (units)\n"
      << "fArmourFallbackPad = " << c.armourFallbackPad << "\n"
      << "; Outer gear sandwich (backpacks, quivers, shields, back weapons pin the cape inward)\n"
      << "bOuterGearSandwich = " << b(c.all.sim.outerGearSandwich) << "\n"
      << "; Clearance between cape and inner face of outer gear (units)\n"
      << "fGearMargin = " << c.all.sim.gearMargin << "\n"
      << "; Friction on cape vertices pinned under a backpack/weapon (0..1)\n"
      << "fGearFriction = " << c.all.sim.gearFriction << "\n"
      << "; Gently nudge backpacks/back-weapons outward if zero gap exists between armour & gear\n"
      << "bGearClearanceOffset = " << b(c.all.gearClearanceOffset) << "\n"
      << "; Maximum outward nudge applied to a tight backpack/weapon node (units)\n"
      << "fGearMaxOffset = " << c.all.sim.gearMaxOffset << "\n"
      << "; World ground & furniture planes\n"
      << "bWorldPlanes = " << b(c.worldPlanes) << "\n"
      << "fGroundMargin = " << c.all.sim.groundMargin << "\n\n"
      << "[Water]\n"
      << "; Net upward buoyancy share under water (0..1)\n"
      << "fBuoyancy = " << c.all.sim.buoyancy << "\n"
      << "; Water drag (1/s)\n"
      << "fWaterDrag = " << c.all.sim.waterDrag << "\n\n"
      << "[Wetness]\n"
      << "; Wet cloaks: rain and water soak a cloak; soaked it is heavier and stiffer, clings to the body and\n"
      << "; looks darker. It dries over time. 0 = cloaks stay dry.\n"
      << "bWetness = " << b(c.wetness) << "\n"
      << "; Seconds to soak fully in heavy rain\n"
      << "fRainSoakTime = " << c.rainSoakTime << "\n"
      << "; Maximum wetness reached from rain alone (0..1)\n"
      << "fRainMaxWet = " << c.rainMaxWet << "\n"
      << "; Seconds to dry out of rain (faster near fire)\n"
      << "fDryTime = " << c.dryTime << "\n"
      << "; Fire drying multiplier at heat = 1\n"
      << "fFireDryBoost = " << c.fireDryBoost << "\n"
      << "; Extra gravity share when fully soaked (1 + fWetWeight * wet)\n"
      << "fWetWeight = " << c.all.sim.wetWeight << "\n"
      << "; Extra damping when fully soaked\n"
      << "fWetDamping = " << c.all.sim.wetDamping << "\n"
      << "; Wind resistance when soaked (wind / (1 + fWetWindDrag * wet))\n"
      << "fWetWindDrag = " << c.all.sim.wetWindDrag << "\n"
      << "; How closely a soaked cloak hangs on the back and legs, and how much it sticks to them (0..1)\n"
      << "fWetStick = " << c.all.sim.wetStick << "\n"
      << "; Added bending stiffness when fully soaked (0..1)\n"
      << "fWetStiffen = " << c.all.sim.wetStiffen << "\n"
      << "; Clinging reach from armour/body surface (units); cloaks that are not one sheet only\n"
      << "fWetStickRange = " << c.all.sim.wetStickRange << "\n"
      << "; Wet look: a soaked cloak is drawn darker and glossier. fWetDarken = share of brightness lost when soaked (0..0.7)\n"
      << "bWetLook = " << b(c.all.wetLook) << "\n"
      << "fWetDarken = " << c.all.wetDarken << "\n"
      << "; Depth test of the darkening: 1 = normal, 4 = only where the cloak itself was drawn (try 4 if dark shows in cut-out holes)\n"
      << "iWetDarkenDepthTest = " << c.wetDarkenDepthTest << "\n"
      << "fWetGlossBoost = " << c.all.wetGlossBoost << "\n\n"
      << "[Hits]\n"
      << "fHitResponse = " << c.sim.hitResponse << "\n\n"
      << "[NPCs]\n"
      << "; Maximum simultaneously simulated NPCs (excluding player)\n"
      << "iMaxNPCs = " << c.maxNPCs << "\n"
      << "; Maximum distance from player to simulate NPC cloaks (units)\n"
      << "fNPCDistance = " << c.npcDistance << "\n"
      << "; Nearest N NPCs step every frame; remainder step every second frame\n"
      << "iNPCFullRate = " << c.npcFullRate << "\n\n"
      << "[Performance]\n"
      << "; NPC cloaks out of view keep their shape and are not simulated\n"
      << "bPauseOffscreenNPCs = " << b(c.pauseOffscreenNPCs) << "\n"
      << "; NPC capes are solved on the NPC solver thread (0 = on the game's main thread, as in 1.0)\n"
      << "bNPCSolverThread = " << b(c.npcSolverThread) << "\n"
      << "; The player's cape is solved on its own thread and shown one frame later (0 = on the game's main thread)\n"
      << "bPlayerSolverThread = " << b(c.playerSolverThread) << "\n"
      << "; Cloak meshes are prepared on a background thread (0 = when the cloak is put on)\n"
      << "bAsyncAttach = " << b(c.asyncAttach) << "\n\n"
      << "[Rendering]\n"
      << "; The cloak's own motion is written into the motion-vector target, so TAA, DLSS and frame generation move it\n"
      << "; with the cloth (0 = they move it with the body only: the cloak looks a frame behind with frame generation)\n"
      << "bMotionVectors = " << b(c.motionVectors) << "\n"
      << "; Test only: a constant vector instead, the covered pixels smear\n"
      << "bMotionVectorDebug = " << b(c.motionVectorDebug) << "\n\n"
      << "[Game]\n"
      << "; Stops a crash of the game itself when someone loads in gear with bones their skeleton lacks (all gear, not\n"
      << "; only capes). Read when the game starts\n"
      << "bLoadGuard = " << b(c.loadGuard) << "\n"
      << "; A cape that uses two item slots (Cloaks of Skyrim) is attached twice by the game: show it once\n"
      << "bHideSecondCopy = " << b(c.hideSecondCopy) << "\n\n"
      << "[Filter]\n"
      << "; Comma-separated substring patterns (case-insensitive) for extra built-in cape shapes or excluded shapes\n"
      << "sExtraCapeShapes = " << c.extraCapeShapesRaw << "\n"
      << "; Taken out of a shape name before the words above are looked for (the guard and Stormcloak cuirass is named StormCloak)\n"
      << "sNotCapeWords = " << c.notCapeWordsRaw << "\n"
      << "; A cloak whose item name, editor ID or shape names hold one of these is a fur cloak (see fFurWeight)\n"
      << "sFurWords = " << c.furWordsRaw << "\n"
      << "sExcludeShapes = " << c.excludeShapesRaw << "\n"
      << "; Worn items by name (parts of names, comma-separated, any case). sIncludeItems: always moved as a cloak.\n"
      << "; sExcludeItems: never moved. An item on both lists is not moved.\n"
      << "sIncludeItems = " << c.includeItemsRaw << "\n"
      << "sExcludeItems = " << c.excludeItemsRaw << "\n"
      << "sExtraBackpackSlots = " << c.extraBackpackSlotsRaw << "\n"
      << "sBackpackKeywords = " << c.backpackKeywordsRaw << "\n";
    f << "\n[Setups]\n"
      << "; The picture on the Capes page of the settings menu\n"
      << "bPreview = " << b(c.preview) << "\n"
      << "; Override all per-cape and per-combo setups with Global at runtime without erasing saved overrides\n"
      << "bForceGlobal = " << b(c.forceGlobal) << "\n"
      << "; Physics / hide armour / fitting / hide cape from first armour contact / shoulder fit\n"
      << ";   full = it moves and is fitted to the armour, nofit = it moves and keeps its shape, off = it is left to its own mod\n"
      << ";   nothing = all of the armour is drawn, spikes = tips and small parts are cut off, all = everything outside the cape\n"
      << ";   is cut off (needs bBodyShell)\n"
      << ";   up, back, side, raise, collar, drop in game units. Shoulders, length and hem use 1 for the original size.\n"
      << ";   collarstart sets the lower edge of the collar above Spine2. Default 6. Higher includes less cloth.\n"
      << ";   neckmovex, neckmovey and neckmovez move the collar right, forward and up in game units.\n"
      << ";   wholeheight scales the cloak. Use side, wholemovey and up for its position.\n"
      << ";   showcollar=0 and showcape=0 hide entire parts. Set either to 1 to show it.\n"
      << ";   collarscalez and collarwidth scale the collar. neckinnerx/y, neckouterx/y and neckbothx/y adjust its opening and rim.\n"
      << ";   capeheight scales the cape. capemovex, capemovey and capemovez move it right, forward and up.\n"
      << ";   capeupperwidth and capelowerwidth scale each section. capedivide is the upper share from 0.1 to 0.9.\n"
      << ";   The experimental capeuppercurve and capelowercurve settings range from -1 to 1.\n"
      << ";   hidecollar=1 in the last field hides collar clipping for that setup.\n"
      << ";   on hides the cape from its first entry into armour upwards, even where it comes out again. Requires bBodyShell.\n"
      << ";   over and under apply only in full mode. The default nofit keeps cloth physics on and fitting off.\n"
      << "sAll = " << SetupText(c.all, false) << "\n"
      << "; For exceptions, put cape / armour first. Use the record ID without the load order digits and\n"
      << "; its plugin, or any. sSetup1 = 000d64|Cloaks.esp / any / full / spikes / back=2 drop=-4 / on / under / std\n"
      << "; Order of active overrides is pair, cape, armour, then sAll. sInactiveSetup stores an override that is off.\n";
    const auto key = [](const std::string& k) { return k.empty() ? std::string("any") : k; };
    std::size_t si = 0;
    for (const auto& e : c.combos)
        if (!e.fromPreset)
            f << (e.enabled ? "sSetup" : "sInactiveSetup") << ++si << " = " << key(e.cape) << " / " << key(e.armour) << " / " << SetupText(e.set, true) << "\n";
    f << "; Fittings kept under a name: sFitting1 = Name / back=2 drop=-4\n";
    std::size_t fi = 0;
    for (const auto& nf : c.fittings)
        if (!nf.fromPreset)
            f << "sFitting" << ++fi << " = " << nf.name << " / " << FittingText(nf.fit) << "\n";
    return f.str();
}

bool SaveConfig(const Config& c) {
    std::error_code ec;
    std::filesystem::create_directories(IniPath().parent_path(), ec);
    const auto text = ConfigText(c);
    std::ofstream f(IniPath(), std::ios::trunc);
    if (!f) return false;
    f << text;
    f.close();
    return !f.fail();
}

}
