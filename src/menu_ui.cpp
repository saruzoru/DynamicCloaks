// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "menu_ui.h"

#include "point_fit.h"
#include "preview_run.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <iterator>
#include <map>
#include <mutex>
#include <set>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>

namespace dcp::menu::ui {
namespace {
struct ImVec2 { float x = 0, y = 0; };
struct ImVec4 { float x = 0, y = 0, z = 0, w = 0; };
struct ImGuiInputTextCallbackData;

struct Api {
    bool (*slider)(const char*, float*, float, float, const char*, int) = nullptr;
    bool (*checkbox)(const char*, bool*) = nullptr;
    bool (*button)(const char*, ImVec2) = nullptr;
    void (*text)(const char*, const char*) = nullptr;
    void (*separatorText)(const char*) = nullptr;
    void (*sameLine)(float, float) = nullptr;

    bool (*sliderInt)(const char*, int*, int, int, const char*, int) = nullptr;
    bool (*radio)(const char*, bool) = nullptr;
    bool (*input)(const char*, const char*, char*, std::size_t, int, int (*)(ImGuiInputTextCallbackData*), void*) = nullptr;
    void (*textWrapped)(const char*, ...) = nullptr;
    void (*tooltip)(const char*, ...) = nullptr;
    bool (*hovered)(int) = nullptr;
    void (*beginDisabled)(bool) = nullptr;
    void (*endDisabled)() = nullptr;
    bool (*header)(const char*, int) = nullptr;
    void (*pushColor)(int, ImVec4) = nullptr;
    void (*popColor)(int) = nullptr;
    void (*nextWidth)(float) = nullptr;
    void (*alignText)() = nullptr;
    void (*spacing)() = nullptr;
    void (*available)(ImVec2*) = nullptr;
    void (*textSize)(ImVec2*, const char*, const char*, bool, float) = nullptr;
    float (*frameHeight)() = nullptr;

    bool wide = false;
    bool (*begin)(const char*, bool*, int) = nullptr;
    void (*end)() = nullptr;
    void (*nextPos)(ImVec2, int, ImVec2) = nullptr;
    void (*nextSize)(ImVec2, int) = nullptr;
    void (*backAlpha)(float) = nullptr;
    void (*fontScale)(float) = nullptr;
    float (*fontSize)() = nullptr;
    const void* (*viewport)() = nullptr;
    bool (*beginChild)(const char*, ImVec2, int, int) = nullptr;
    void (*endChild)() = nullptr;
    void (*setScroll)(float) = nullptr;
    float (*scroll)() = nullptr;
    void* (*draw)() = nullptr;
    void (*image)(void*, void*, ImVec2, ImVec2, ImVec2, ImVec2, unsigned) = nullptr;
    void (*drawText)(void*, ImVec2, unsigned, const char*, const char*) = nullptr;
    void (*fill)(void*, ImVec2, ImVec2, unsigned, float, int) = nullptr;
    void (*outline)(void*, ImVec2, ImVec2, unsigned, float, int, float) = nullptr;
    void (*triangle)(void*, ImVec2, ImVec2, ImVec2, unsigned) = nullptr;
    void (*clip)(void*, ImVec2, ImVec2, bool) = nullptr;
    void (*unclip)(void*) = nullptr;
    bool (*area)(const char*, ImVec2, int) = nullptr;
    bool (*active)() = nullptr;
    bool (*anyActive)() = nullptr;
    void (*dragDelta)(ImVec2*, int, float) = nullptr;
    void (*dragReset)(int) = nullptr;
    void (*openPopup)(const char*, int) = nullptr;
    bool (*beginPopup)(const char*, int) = nullptr;
    void (*endPopup)() = nullptr;
    void (*closePopup)() = nullptr;
    bool (*number)(const char*, float*, float, float, const char*, int) = nullptr;
    bool (*doubleClick)(int) = nullptr;
    bool (*selectable)(const char*, bool, int, ImVec2) = nullptr;
    void (*dummy)(ImVec2) = nullptr;
    void (*setPos)(ImVec2) = nullptr;
    void (*pos)(ImVec2*) = nullptr;
    void (*itemMax)(ImVec2*) = nullptr;

    void (*mousePos)(ImVec2*) = nullptr;
    bool (*itemClicked)(int) = nullptr;
    bool (*mouseDown)(int) = nullptr;
    bool (*mouseReleased)(int) = nullptr;
    void (*line)(void*, ImVec2, ImVec2, unsigned, float) = nullptr;
    void (*disc)(void*, ImVec2, float, unsigned, int) = nullptr;
    int button_ = -1, buttonHot = -1, buttonDown = -1, hint = -1;
} g;

constexpr int kColText = 0;
constexpr int kSliderClamp = 1 << 4;
constexpr int kHoverDisabled = 1 << 10;

constexpr ImVec4 kGood{0.52f, 0.88f, 0.50f, 1.0f}, kNote{0.96f, 0.80f, 0.42f, 1.0f}, kBad{1.0f, 0.50f, 0.44f, 1.0f},
    kQuiet{0.74f, 0.74f, 0.74f, 1.0f};

using Clock = std::chrono::steady_clock;
constexpr auto kSaveDelay = std::chrono::milliseconds(700);
constexpr auto kReadEvery = std::chrono::milliseconds(300);

struct Drawer {
    std::string mod;
    std::vector<const Item*> rows;
    int set = 0;
};
struct Listing {
    char query[96]{};
    std::vector<Drawer> drawers;
    std::set<std::string> open{"*saved", "Part of your armour"};
    unsigned rev = ~0u;
    bool reveal = false;
};
using Pair = std::pair<std::string, std::string>;

struct PointEditor {
    Pair pair;
    bool open = false, placing = false;
    int group = 0, selected = -1;
    dc::preview::View camera{};
    struct Change {
        dc::PointFit previous;
        int group, selected;
    };
    std::vector<Change> undo;
    int button = -1, pressed = -1;
    bool moved = false;
    bool cape = true;
    std::optional<dc::PointFit> live;
    ImVec2 origin, last;
    std::string hint;
    Clock::time_point until{};
};

struct State {
    Config edit;
    Game game;
    LiveStats stats;
    Worn worn;
    Lists lists;
    std::unordered_map<std::string_view, const Item*> byKey;
    std::unordered_map<std::string, std::string> seen;

    bool changed = false;
    bool unsaved = false, saveFailed = false, savedOnce = false;
    Clock::time_point saveAt{}, lastTick{};
    std::string fileNote;

    std::optional<Config> undo;
    int undoPage = -1;

    bool readingWorn = false, readingLists = false, listsAsked = false;
    Clock::time_point wornAsked{};
    std::string listsNote, wearNote;
    bool wearing = false;

    std::map<Pair, Setup> drafts;
    std::optional<Item> cape, armour;
    bool picked = false;
    std::vector<Item> builtIn;
    Listing capes, armours;
    unsigned rev = 0;
    bool byType = false, down = false, onlySet = false;
    Level scope = Level::Combo;
    std::string note;
    bool window = false, fitOpen = true, mark = false, run = false, editAll = false;
    int tab = 0;
    int setupTab = 0;
    int fitTab = 0;
    bool fitExtras[3]{};
    float textSize = 18.0f;
    bool compact = false, armourList = false;
    int held = -1;
    char name[48]{};
    char exportName[64]{};
    bool dragging = false;
    dc::preview::View view;
    PointEditor points;
    std::optional<float> turnTo;
    bool wheelReady = false;
    float wheelMiddle = 0.0f;
    std::string shown;
} s;
std::mutex g_mx;

bool g_hide = false;
const char* g_needs = nullptr;

bool Frozen() { return Clock::now() - s.lastTick > std::chrono::milliseconds(500); }

void Save() {
    s.unsaved = false;
    s.saveFailed = !SaveConfig(s.edit);
    s.savedOnce = !s.saveFailed;
}

void SaveIfDue() {
    if (s.unsaved && Clock::now() >= s.saveAt) Save();
}

void Changed(bool saveAtOnce = false) {
    s.changed = true;
    s.unsaved = true;
    s.saveAt = Clock::now() + (saveAtOnce ? Clock::duration::zero() : Clock::duration(kSaveDelay));
    s.fileNote.clear();
    s.undo.reset();
    if (saveAtOnce) Save();
}

struct Now {
    Setup set;
    Level from = Level::All;
    bool draft = false;
    bool inheritedDraft = false;
};
bool Inactive(const std::string& cape, const std::string& armour) {
    const auto* stored = FindCombo(s.edit, cape, armour);
    return stored && !stored->enabled;
}

Now Saved(const std::string& cape, const std::string& armour) {
    Now n;
    n.set = RawSetupFor(s.edit, cape, armour, &n.from);
    if (s.drafts.empty()) return n;
    const auto inherit = [&](const Pair& key, Level from) {
        const auto it = s.drafts.find(key);
        if (it == s.drafts.end() || Inactive(key.first, key.second)) return;
        n.set = it->second;
        n.from = from;
        n.inheritedDraft = true;
    };
    if (!cape.empty() && !armour.empty() && n.from != Level::Combo) inherit({cape, {}}, Level::Cape);
    if (n.from == Level::All && (!cape.empty() || !armour.empty())) inherit({}, Level::All);
    return n;
}

Now Look(const std::string& cape, const std::string& armour) {
    Now n = Saved(cape, armour);
    if (const auto it = s.drafts.find({cape, armour}); it != s.drafts.end()) {
        if (Inactive(cape, armour)) return n;
        n.set = it->second;
        n.draft = true;
    }
    return n;
}

Config WithDrafts() {
    auto c = s.edit;
    for (const auto& [pair, set] : s.drafts)
        if (!Inactive(pair.first, pair.second)) SetCombo(c, pair.first, pair.second, set);
    return c;
}

void Draft(const std::string& cape, const std::string& armour, Setup set, bool atOnce = true) {
    if (cape.empty() && (!s.editAll || !armour.empty())) return;
    set.fit.clean();
    if (set == Saved(cape, armour).set) s.drafts.erase({cape, armour});
    else s.drafts[{cape, armour}] = set;
    s.note.clear();
    ++s.rev;
    (atOnce ? s.changed : s.dragging) = true;
}

Pair KeysOf(Level level, const std::string& cape, const std::string& armour) {
    return {level == Level::Combo || level == Level::Cape ? cape : "", level == Level::Combo || level == Level::Armour ? armour : ""};
}

constexpr const char* kLevels[4] = {"this combo", "this cape on any armour", "any cape on this armour", "all capes"};

void Keep(const std::string& cape, const std::string& armour, Level level) {
    const auto set = Look(cape, armour).set;
    if (!set.fit.points.empty() && !cape.empty() && !armour.empty()) level = Level::Combo;
    s.drafts.erase({cape, armour});
    if ((level == Level::Cape || level == Level::Armour) && !cape.empty() && !armour.empty())
        SetComboEnabled(s.edit, cape, armour, false);
    const auto to = KeysOf(level, cape, armour);
    s.drafts.erase(to);
    SetCombo(s.edit, to.first, to.second, set);
    Changed(true);
    ++s.rev;
    s.note = std::string("Saved for ") + kLevels[int(level)] + ".";
    if (const auto now = Look(cape, armour); now.set != set)
        s.note += std::string(" This combo still uses the setting for ") + kLevels[int(now.from)] + ".";
}

void Forget(const std::string& cape, const std::string& armour) {
    const auto from = Inactive(cape, armour) ? (armour.empty() ? Level::Cape : Level::Combo) : Look(cape, armour).from;
    if (from == Level::All) return;
    const auto keys = KeysOf(from, cape, armour);
    ClearCombo(s.edit, keys.first, keys.second);
    s.drafts.erase({cape, armour});
    Changed(true);
    ++s.rev;
    s.note = std::string("Removed the setting for ") + kLevels[int(from)] + ". Now uses the setting for " + kLevels[int(Look(cape, armour).from)] + ".";
}

std::string Lower(std::string_view text) {
    std::string out(text);
    for (char& c : out)
        if (c >= 'A' && c <= 'Z') c = char(c + ('a' - 'A'));
    return out;
}

void Text(const std::string& t) { g.text(t.c_str(), nullptr); }

void Wrapped(const std::string& t) {
    if (g.textWrapped) g.textWrapped("%s", t.c_str());
    else Text(t);
}

void Colored(const ImVec4& color, const std::string& t) {
    const bool on = g.pushColor && g.popColor;
    if (on) g.pushColor(kColText, color);
    Wrapped(t);
    if (on) g.popColor(1);
}
void Quiet(const std::string& t) { Colored(kQuiet, t); }

void Gap() {
    if (g.spacing) g.spacing();
}

void Title(const std::string& t) {
    Gap();
    g.separatorText(t.c_str());
}

float Width() {
    ImVec2 v{700.0f, 0.0f};
    if (g.available) g.available(&v);
    return v.x;
}

float WidthOf(const std::string& t) {
    ImVec2 v{float(t.size()) * 14.0f, 0.0f};
    if (g.textSize) g.textSize(&v, t.c_str(), nullptr, true, -1.0f);
    return v.x;
}

float RowHeight() { return g.frameHeight ? g.frameHeight() : 42.0f; }

std::string Folded(std::string_view text) {
    constexpr std::size_t kLine = 58;
    std::string out;
    std::size_t used = 0;
    while (!text.empty()) {
        const auto end = std::min(text.find(' '), text.size());
        if (used && used + 1 + end > kLine) { out += '\n'; used = 0; }
        else if (used) { out += ' '; ++used; }
        out += text.substr(0, end);
        used += end;
        text.remove_prefix(std::min(end + 1, text.size()));
    }
    return out;
}

void Tip(std::string_view text) {
    if (!g.hovered || !g.tooltip || !g.hovered(kHoverDisabled)) return;
    auto t = Folded(text);
    if (g_needs) t += (t.empty() ? "" : "\n\n") + Folded(g_needs);
    if (!t.empty()) g.tooltip("%s", t.c_str());
}

class Only {
public:
    Only(bool on, const char* needs) : hide_(g_hide), needs_(g_needs), off_(!on) {
        if (!off_) return;
        if (!g_needs) g_needs = needs;
        if (g.beginDisabled && g.endDisabled) g.beginDisabled(true);
        else g_hide = true;
    }
    ~Only() {
        if (off_ && g.beginDisabled && g.endDisabled) g.endDisabled();
        g_hide = hide_;
        g_needs = needs_;
    }
    Only(const Only&) = delete;
    Only& operator=(const Only&) = delete;

private:
    bool hide_;
    const char* needs_;
    bool off_;
};

bool Button(const std::string& label, std::string_view tip = {}) {
    if (g_hide) return false;
    const bool hit = g.button(label.c_str(), ImVec2{});
    if (!tip.empty()) Tip(tip);
    return hit;
}

void Next() { g.sameLine(0.0f, -1.0f); }

bool Check(const char* label, bool& value, std::string_view tip) {
    if (g_hide) return false;
    const bool hit = g.checkbox(label, &value);
    Tip(tip);
    if (hit) Changed();
    return hit;
}

void Label(const char* label, std::string_view tip) {
    const float width = Width(), column = width * 0.44f;
    if (g.alignText) g.alignText();
    Text(label);
    Tip(tip);
    if (WidthOf(label) + 12.0f < column) g.sameLine(column, -1.0f);
    if (g.nextWidth) g.nextWidth(-FLT_MIN);
}

void Slide(const char* label, float& value, float lo, float hi, const char* format, std::string_view tip,
           float scale = 1.0f, const char* id = nullptr) {
    if (g_hide) return;
    Label(label, tip);
    float shown = value * scale;
    if (g.slider((std::string("##") + (id ? id : label)).c_str(), &shown, lo * scale, hi * scale, format, kSliderClamp)) {
        if (std::isfinite(shown)) {
            value = std::clamp(shown / scale, lo, hi);
            Changed();
        }
    }
    Tip(tip);
}
void Percent(const char* label, float& value, float lo, float hi, std::string_view tip) {
    Slide(label, value, lo, hi, "%.0f%%", tip, 100.0f);
}
constexpr float kCm = 1.42875f;
void Gauge(const char* label, float& value, float lo, float hi, std::string_view tip) {
    Slide(label, value, lo, hi, "%.1f cm", tip, kCm);
}

void Count(const char* label, int& value, int lo, int hi, std::string_view tip) {
    if (g_hide) return;
    if (!g.sliderInt) {
        float v = float(value);
        Label(label, tip);
        if (g.slider((std::string("##") + label).c_str(), &v, float(lo), float(hi), "%.0f", kSliderClamp)) {
            value = std::clamp(int(std::lround(v)), lo, hi);
            Changed();
        }
        return;
    }
    Label(label, tip);
    if (g.sliderInt((std::string("##") + label).c_str(), &value, lo, hi, "%d", kSliderClamp)) {
        value = std::clamp(value, lo, hi);
        Changed();
    }
    Tip(tip);
}

bool Radio(const std::string& label, bool on) {
    if (g.radio) return g.radio(label.c_str(), on);
    return g.button(((on ? "[x] " : "[ ] ") + label).c_str(), ImVec2{});
}

struct Option {
    std::string label, tip;
};

bool Choose(const std::string& id, const std::vector<Option>& options, int& current) {
    if (g_hide) return false;
    float all = 0.0f;
    for (const auto& o : options) all += WidthOf(o.label) + RowHeight() + 30.0f;
    const bool line = g.available && g.textSize && all < Width();
    bool hit = false;
    for (int i = 0; i < int(options.size()); ++i) {
        if (i && line) g.sameLine(0.0f, 24.0f);
        if (Radio(std::format("{}##{}{}", options[i].label, id, i), current == i) && current != i) {
            current = i;
            hit = true;
        }
        Tip(options[i].tip);
    }
    return hit;
}

constexpr const char* kModeShort[3] = {"Move and fit", "Move only", "Off"};
constexpr const char* kModeTips[3] = {"Experimental. Fits the cape to armour and enables manual adjustments.",
                                      "Default. The cape moves in its original shape. Choose Move and fit to adjust the collar and shoulders.",
                                      "The cape uses its own physics. Fitting and hiding are inactive."};
constexpr const char* kHideNames[3] = {"Nothing", "Spikes only", "Everything"};
constexpr const char* kHideTips[3] = {"All of the armour is drawn.", "Cuts off tips and small parts where they come through the cape.",
                                      "Cuts the armour off where it comes through the cape. The rest of each piece stays."};

constexpr const char* kHideCapeNames[2] = {"Off", "To collar"};
constexpr const char* kHideCapeTips[2] = {"No bottom-up cut. Tuck under still hides shoulder patches.",
                                         "Follow the cape up from the hem. Hide it from the first armour crossing to the collar."};
constexpr const char* kHideCollar = "Hide collar clipping";
constexpr const char* kHideCollarTip = "Hides cloth where the collar clips through armour. To hide the entire collar, turn off Show collar in Manual fit.";
constexpr const char* kNeedsShape = "Needs \"Follow the shape of the armour\".";
constexpr const char* kSubdivNames[4] = {"Off", "1x", "2x", "3x"};
constexpr const char* kSubdivTips[4] = {
    "Original mesh geometry.",
    "Subdivide once (4x triangles) for smoother bends and fit.",
    "Subdivide twice (16x triangles). Auto-capped on dense meshes.",
    "Subdivide three times (64x triangles) on very coarse capes. Auto-capped on dense meshes.",
};
constexpr const char* kShoulderNames[2] = {"Over armour", "Tuck under"};
constexpr const char* kShoulderTips[2] = {"Fits the cape over the shoulder pads.",
                                         "Tucks the cape under the shoulder pads. Turn on Show collar to bring the cloth back out at the neck."};

void ExperimentalNotice() {
    Colored(kNote, "All features except dynamic cloth physics are experimental.");
}

bool Tucked(const Setup& set) { return set.mode == CapeMode::Full && set.tuckUnder; }

std::string NameOf(const std::string& key) {
    if (const auto it = s.byKey.find(key); it != s.byKey.end()) return it->second->name;
    if (const auto it = s.seen.find(key); it != s.seen.end()) return it->second;
    if (const auto it = s.lists.names.find(key); it != s.lists.names.end()) return it->second;
    const auto id = key.substr(0, key.find('|'));
    return s.byKey.empty() ? "Item " + id : "Item " + id + " (not installed)";
}

std::string CapeName(const WornCape& c) { return c.builtIn ? "Cape of " + c.item.name : c.item.name; }

std::string PlainReason(const std::string& why) {
    const auto has = [&](std::string_view w) { return why.find(w) != std::string::npos; };
    if (has("too dense")) return "its mesh has too many points";
    if (has("height too small")) return "it is too short";
    if (has("too small") || has("no valid triangles") || has("is empty")) return "its mesh is empty or too small";
    if (has("pinned")) return "all of it is fixed to the body";
    if (has("Spine2")) return "this body has no spine bone to hang it on";
    if (has("readback")) return "its mesh could not be read from the graphics card";
    return why.empty() ? "not known" : why;
}

const char* const kOnClose = "Takes effect when you close this menu.";

}

Status StatusOf(const WornCape& cape, const Worn& worn, const Config& cfg, const LiveStats& live, bool frozen) {
    const auto name = CapeName(cape);
    if (!cape.excludedBy.empty())
        return {Tone::Note, name + ": off", std::format("Its name holds \"{}\", which is on the list of names that are off. "
                                                         "Remove it on the Advanced page.", cape.excludedBy)};
    const auto armourKey = worn.hasArmour ? worn.armour.key : std::string{};
    Level from = Level::All;
    const auto& setup = SetupFor(cfg, cape.item.key, armourKey, &from);
    const auto mode = setup.mode;
    const std::string why = from == Level::Combo    ? "for this cape on " + worn.armour.name
                            : from == Level::Cape   ? "for this cape"
                            : from == Level::Armour ? "for any cape on " + worn.armour.name
                                                    : "for all capes";

    const LiveCape* now = nullptr;
    for (const auto& c : live.playerCapes)
        if (c.item == cape.item.id && c.builtIn == cape.builtIn) now = &c;
    const auto later = [&](std::string text, bool pending) {
        if (!frozen || !pending) return text;
        return text.empty() ? std::string(kOnClose) : text + " " + kOnClose;
    };

    if (mode == CapeMode::Off)
        return {Tone::Note, name + ": off",
                later(std::format("You switched the mod off {}. The cape's own physics are used.", why), now != nullptr)};
    const bool paused = live.playerPausedInView || (now && now->state == CapeState::Paused);
    if (!paused && !cape.usable) return {Tone::Bad, name + ": not moving", "The mod found no cloth on it that it can move."};
    const auto left = [&](const char* what) {
        return Status{Tone::Note, name + ": off", later(std::format("{} are left alone. Change it on the Advanced page.", what),
                                                       now != nullptr)};
    };
    if (cape.builtIn && !cfg.builtInCapes) return left("Capes that are part of an armour");
    if (cape.usable && cape.ownPhysics && !cfg.takeOverSMP) return left("Capes with their own physics (SMP)");
    if (cape.usable && !cape.ownPhysics && !cfg.takeOverStatic) return left("Capes without physics of their own");

    if (now && now->state == CapeState::Failed)
        return {Tone::Bad, name + ": could not be used", std::format("Reason: {}. The cape is left as it is. "
                                                                    "DynamicCloaks.log has the details.", PlainReason(now->reason))};
    if (now && now->mode == mode && now->state == CapeState::Still)
        return {Tone::Good, name + ": still, under your other cape", "The outer cape moves over it."};
    if (paused)
        return {Tone::Note, name + ": paused in first person", "Switch to third person to resume cape physics."};
    if (now && now->mode == mode && now->state == CapeState::Moving) {
        if (mode == CapeMode::NoFit) return {Tone::Good, name + ": moving", std::format("Move only is set {}.", why)};
        if (!setup.bodyShell)
            return {Tone::Good, name + ": moving", "Fitting to armour is switched off in Fitting & clipping."};
        if (worn.hasArmour && setup.tuckUnder) return {Tone::Good, name + ": moving and fitted", "Tucked under the shoulder pads."};
        return {Tone::Good, name + ": moving and fitted", worn.hasArmour ? "Fitted over " + worn.armour.name + "." : ""};
    }
    const std::string goal = mode == CapeMode::Full ? "It will move and be fitted" : "It will move without fitting";
    if (frozen) return {Tone::Note, name + ": waiting", goal + " when you close this menu."};
    return {Tone::Note, name + ": getting ready", goal + " in a moment."};
}

namespace {
void Show(const Status& st) {
    const ImVec4 white{1, 1, 1, 1};
    Colored(st.tone == Tone::Good ? kGood : st.tone == Tone::Note ? kNote : st.tone == Tone::Bad ? kBad : white, st.line);
    if (!st.detail.empty()) Wrapped(st.detail);
}

void AskWorn() {
    const auto now = Clock::now();
    if (s.readingWorn && now - s.wornAsked < std::chrono::seconds(5)) return;
    if (now - s.wornAsked < kReadEvery) return;
    s.wornAsked = now;
    s.readingWorn = s.game.readWorn && s.game.readWorn();
}

void AskLists() {
    s.listsAsked = true;
    s.readingLists = s.game.readLists && s.game.readLists();
    s.listsNote = s.readingLists ? "Reading the installed items..." : "The game is not ready. Try again in a moment.";
}

void SaveNote() {
    if (s.saveFailed) {
        Colored(kBad, "DynamicCloaks.ini could not be written. Your changes last until you quit the game.");
        if (Button("Try again##save")) Save();
    } else {
        Quiet(s.unsaved ? "Saving..." : s.savedOnce ? "Saved." : "Changes are saved automatically.");
    }
}

constexpr const char* kNeedsOn = "Dynamic Cloaks is switched off.";

constexpr const char* kOffTip = "Off: every cape goes back to its own physics, for you and for NPCs.";

void Begin() {
    SaveIfDue();
    ExperimentalNotice();
    if (!s.edit.enabled) Check("Dynamic Cloaks on", s.edit.enabled, kOffTip);
    SaveNote();
}

void ResetRow(int page, void (*reset)(Config&, const Config&)) {
    Gap();
    if (Button(std::format("Reset this page##{}", page), "Sets everything on this page back to the default.")) {
        auto before = s.edit;
        reset(s.edit, Config{});
        Changed();
        s.undo = std::move(before);
        s.undoPage = page;
    }
    if (s.undo && s.undoPage == page) {
        Next();
        if (Button("Undo", "Brings back the settings from before the reset.")) {
            const auto before = *s.undo;
            s.edit = before;
            Changed();
        }
    }
}

constexpr unsigned Rgb(unsigned r, unsigned g_, unsigned b, unsigned a = 255) { return r | g_ << 8 | b << 16 | a << 24; }
constexpr unsigned kWhite = Rgb(255, 255, 255), kDim = Rgb(186, 193, 196), kFaint = Rgb(160, 167, 170), kGreen = Rgb(143, 201, 138),
                   kAmber = Rgb(233, 180, 76), kLine = Rgb(93, 97, 99), kStripe = Rgb(20, 24, 26), kHot = Rgb(38, 44, 48),
                   kPicked = Rgb(54, 61, 65), kDrawer = Rgb(31, 37, 40), kDrawerHot = Rgb(44, 51, 55);
constexpr float kCmPerUnit = 1.42875f;

ImVec2 operator+(ImVec2 a, ImVec2 b) { return {a.x + b.x, a.y + b.y}; }

float Em() { return g.fontSize(); }

void FitTextSize(float target) {
    g.fontScale(1.f);
    const float base = std::max(1.f, Em());
    if (std::abs(target - base) > .01f) g.fontScale(target / base);
}

bool Child(const char* name, ImVec2 size, int border, int flags) {
    if (!g.beginChild(name, size, border, flags)) return false;
    FitTextSize(s.textSize);
    return true;
}

class PageFont {
    float previous = 0.f;
public:
    PageFont() {
        if (!g.fontScale || !g.fontSize || !g.available) return;
        const float current = Em();
        const float target = std::max(18.f, std::min(current, std::round(Width() / 36.f)));
        if (std::abs(current - target) < .01f) return;
        previous = current;
        FitTextSize(target);
    }
    ~PageFont() { if (previous > 0.f) FitTextSize(previous); }
};

void NextIfFits(const std::string& label, float gap = 8.f) {
    if (!g.itemMax) return;
    ImVec2 cursor, end;
    g.pos(&cursor);
    g.itemMax(&end);
    if (end.x + gap + WidthOf(label) + std::max(24.f, RowHeight()) <= cursor.x + Width())
        g.sameLine(0.f, gap);
}

bool Input(const char* id, const char* hint, char* buffer, std::size_t size, int flags = 0) {
    if (g.hint >= 0) g.pushColor(g.hint, kQuiet);
    const bool changed = g.input(id, hint, buffer, size, flags, nullptr, nullptr);
    if (g.hint >= 0) g.popColor(1);
    return changed;
}

void Write(ImVec2 at, float width, float height, unsigned color, const std::string& text) {
    if (width <= 4.0f || text.empty()) return;
    auto* dl = g.draw();
    g.clip(dl, at, at + ImVec2{width, height}, true);
    g.drawText(dl, {at.x, at.y + (height - Em()) * 0.5f}, color, text.c_str(), nullptr);
    g.unclip(dl);
}

void Arrow(ImVec2 mid, float size, bool down, unsigned color) {
    auto* dl = g.draw();
    if (down) g.triangle(dl, {mid.x - size, mid.y - size * .6f}, {mid.x + size, mid.y - size * .6f}, {mid.x, mid.y + size * .7f}, color);
    else g.triangle(dl, {mid.x - size * .6f, mid.y - size}, {mid.x - size * .6f, mid.y + size}, {mid.x + size * .7f, mid.y}, color);
}

bool Lit(const std::string& label, bool on, std::string_view tip = {}, ImVec2 size = {}) {
    if (on) {
        g.pushColor(kColText, {0.05f, 0.06f, 0.07f, 1});
        g.pushColor(g.button_, {1, 1, 1, 1});
        g.pushColor(g.buttonHot, {0.86f, 0.87f, 0.88f, 1});
        g.pushColor(g.buttonDown, {0.8f, 0.8f, 0.8f, 1});
    }
    const bool hit = g.button(label.c_str(), size);
    if (on) g.popColor(4);
    if (!tip.empty()) Tip(tip);
    return hit;
}

bool ListButton(const std::string& label, const std::string& id) {
    ImVec2 at;
    g.pos(&at);
    const bool hit = g.button((label + "      ##" + id).c_str(), ImVec2{});
    const float h = RowHeight();
    Arrow({at.x + WidthOf(label) + h * .75f, at.y + h * .5f}, h * .16f, true, kWhite);
    return hit;
}

bool Popup(const char* id) {
    g.backAlpha(0.97f);
    if (!g.beginPopup(id, 0)) return false;
    FitTextSize(s.textSize);
    return true;
}

template <std::size_t N>
bool Segments(const std::string& id, const char* const (&names)[N], const char* const (&tips)[N], int& current) {
    bool hit = false;
    for (int i = 0; i < int(N); ++i) {
        if (i) NextIfFits(names[i], 1.f);
        if (Lit(std::format("{}##{}{}", names[i], id, i), current == i, tips[i]) && current != i) {
            current = i;
            hit = true;
        }
    }
    return hit;
}

void StateOf(const Now& n) {
    if (n.draft) Colored({0.91f, 0.71f, 0.30f, 1}, "Changed, not saved");
    else if (n.inheritedDraft) Quiet(std::string("Using unsaved settings for ") + kLevels[int(n.from)]);
    else if (n.from == Level::Combo) Colored({0.56f, 0.79f, 0.54f, 1}, "Saved for this combo");
    else Quiet(std::string("Uses the setting for ") + kLevels[int(n.from)]);
}

void OverrideToggle(const std::string& cape, const std::string& armour, const std::string& id) {
    const auto* saved = FindCombo(s.edit, cape, armour);
    const bool draft = s.drafts.contains({cape, armour});
    bool on = saved ? saved->enabled : draft;
    const char* label = armour.empty() ? "Override for this cape" : "Override this combo";
    if (g.checkbox((std::string(label) + "##" + id).c_str(), &on)) {
        if (!saved) SetCombo(s.edit, cape, armour, Saved(cape, armour).set);
        SetComboEnabled(s.edit, cape, armour, on);
        Changed(true);
        ++s.rev;
        s.note.clear();
        s.wearNote.clear();
    }
    Tip("Switch off to use inherited settings. Switch on to restore this override. The switch saves immediately.");
}

constexpr const char* kMadeInPlay =
    "This item was made during play, so a setting for it cannot be saved. The setting for all capes applies.";

std::string KeyOf(const std::optional<Item>& item) { return item ? item->key : std::string{}; }

Item BareSkin() {
    Item none;
    none.name = "No armour";
    return none;
}

bool RowOf(const Item& row, const Item& item) {
    return row.id == item.id || (item.unlisted && !row.variant && !item.key.empty() && row.key == item.key);
}

Level Narrowest(const std::string& armour) { return armour.empty() ? Level::Cape : Level::Combo; }

void PickCape(const Item& item) {
    s.editAll = false;
    s.cape = item;
    if (item.builtIn && s.worn.hasArmour && s.worn.armour.id == item.id) s.armour = s.worn.armour;
    s.picked = true;
    s.note.clear();
    s.wearNote.clear();
    s.scope = Narrowest(KeyOf(s.armour));
}

std::optional<Item> PreviewCapeItem() {
    if (s.cape) return s.cape;
    const WornCape* best = nullptr;
    for (const auto& c : s.worn.capes) {
        if (!best || (best->builtIn && !c.builtIn)) best = &c;
    }
    if (best) {
        Item item = best->item;
        item.builtIn = best->builtIn;
        item.name = CapeName(*best);
        return item;
    }
    if (!s.lists.capes.empty()) return s.lists.capes.front();
    return std::nullopt;
}
void PickArmour(const Item& item) {
    s.armour = item;
    if (s.cape && s.cape->builtIn && !RowOf(item, *s.cape)) s.cape.reset();
    s.picked = true;
    s.note.clear();
    s.wearNote.clear();
    s.scope = Narrowest(item.key);
}
void PickWorn() {
    const auto& w = s.worn;
    if (!w.inGame) return;
    const auto which = [](const std::optional<Item>& item) { return item ? std::pair{item->id, item->builtIn} : std::pair{~0u, false}; };
    const auto cape = which(s.cape), armour = which(s.armour);
    s.cape.reset();
    for (const auto& c : w.capes) {
        if (s.cape && !(s.cape->builtIn && !c.builtIn)) continue;
        s.cape = c.item;
        s.cape->builtIn = c.builtIn;
        s.cape->name = CapeName(c);
    }
    s.armour = w.hasArmour ? w.armour : BareSkin();
    if (s.edit.forceGlobal) s.editAll = true;
    if (s.editAll && !s.cape) s.cape = PreviewCapeItem();
    const bool capeChanged = which(s.cape) != cape;
    const bool armourChanged = which(s.armour) != armour;
    if (!capeChanged && !armourChanged) return;
    s.scope = Narrowest(KeyOf(s.armour));
    if (capeChanged) s.capes.reveal = s.cape.has_value();
    if (armourChanged) s.armours.reveal = true;
}

void Fill(Listing& l, bool armour) {
    if (l.rev == s.rev) return;
    l.rev = s.rev;
    std::vector<std::string> words;
    const auto query = Lower(l.query);
    for (std::size_t at = 0; at < query.size();) {
        const auto end = std::min(query.find(' ', at), query.size());
        if (end > at) words.push_back(query.substr(at, end - at));
        at = end + 1;
    }
    std::unordered_set<std::string_view> set;
    const auto note = [&](const Pair& p) {
        const auto& key = armour ? p.second : p.first;
        if (!key.empty()) set.insert(key);
    };
    std::vector<Pair> pairs;
    for (const auto& c : s.edit.combos) pairs.emplace_back(c.cape, c.armour);
    for (const auto& [p, _] : s.drafts) pairs.push_back(p);
    for (const auto& p : pairs) note(p);

    std::map<std::string, Drawer> mods;
    l.drawers.clear();
    const auto add = [&](Drawer& d, const Item& item) {
        const bool own = set.contains(item.key);
        if (s.onlySet && !armour && !own) return;
        if (!std::all_of(words.begin(), words.end(), [&](const auto& w) { return item.search.find(w) != std::string::npos; })) return;
        d.rows.push_back(&item);
        d.set += own;
    };
    if (armour) {
        static const Item none = BareSkin();
        if (words.empty()) l.drawers.push_back({"", {&none}, 0});
    } else {
        Drawer own{"Part of your armour", {}, 0};
        for (const auto& item : s.builtIn) add(own, item);
        if (!own.rows.empty()) l.drawers.push_back(std::move(own));
    }
    for (const auto& item : armour ? s.lists.armours : s.lists.capes) add(mods[item.mod], item);
    const auto finish = [&](Drawer& d) {
        if (d.rows.empty()) return;
        std::stable_sort(d.rows.begin(), d.rows.end(), [](const Item* a, const Item* b) {
            const auto& x = s.byType ? a->type : a->name;
            const auto& y = s.byType ? b->type : b->name;
            return s.down ? y < x : x < y;
        });
        l.drawers.push_back(std::move(d));
    };
    for (auto& [mod, d] : mods) if (mod != "Skyrim") { d.mod = mod; finish(d); }
    if (const auto it = mods.find("Skyrim"); it != mods.end()) { it->second.mod = "Skyrim"; finish(it->second); }
}

std::string ComboName(const Combo& c) {
    if (!c.cape.empty() && c.cape == c.armour) return "Cape of " + NameOf(c.armour);
    return (c.cape.empty() ? "Any cape" : NameOf(c.cape)) + " on " + (c.armour.empty() ? "any armour" : NameOf(c.armour));
}

void DrawList(bool armour, ImVec2 size) {
    auto& l = armour ? s.armours : s.capes;
    const std::string id = armour ? "armours" : "capes";
    if (!s.listsAsked) AskLists();
    if (!Child(("list" + id).c_str(), size, 1, 8 | 16)) { g.endChild(); return; }

    const float pad = Em() * .3f, rh = std::floor(Em() * 1.42f);
    const float filter = armour ? 0.0f : WidthOf("Only set") + std::max(30.f, RowHeight());
    g.nextWidth(std::max(60.0f, Width() - filter));
    if (Input(("##search" + id).c_str(), armour ? "Search armour" : "Search name, type or mod", l.query, sizeof(l.query))) ++s.rev;
    if (!armour) {
        Next();
        if (Lit("Only set##filter", s.onlySet, "Only capes with a setting of their own.")) { s.onlySet = !s.onlySet; ++s.rev; }
    }
    Fill(l, armour);

    const float w = Width(), bar = std::max(18.f, Em() * .8f);
    const float type = WidthOf(armour ? "Heavy armour" : "Hooded cloak") + Em() * .75f;
    const float roomForName = w - bar - pad - type;
    float mode = armour ? 0.f : WidthOf("Move and fit") + Em() * .5f;
    float hide = armour ? 0.f : std::max(WidthOf("Everything"), WidthOf("Collar+tips")) + Em() * .5f;
    float fit = armour ? 0.f : WidthOf("Fitting") + Em() * .5f;
    if (roomForName - mode - hide - fit < Em() * 9.f) hide = fit = 0.f;
    if (roomForName - mode < Em() * 8.f) mode = 0.f;
    const float name = std::max(Em() * 4.0f, roomForName - mode - hide - fit);
    ImVec2 at;
    g.pos(&at);
    const auto head = [&](const char* label, float x, float width, int sort) {
        const ImVec2 p{at.x + x, at.y};
        unsigned color = kDim;
        if (sort >= 0) {
            g.setPos(p);
            if (g.area((std::string("##sort") + label + id).c_str(), {width, rh}, 0)) {
                if (s.byType == bool(sort)) s.down = !s.down;
                else { s.byType = bool(sort); s.down = false; }
                ++s.rev;
            }
            if (g.hovered(0)) color = kWhite;
        }
        Write(p, width - 4, rh, color, label);
        if (sort >= 0 && s.byType == bool(sort)) Arrow({p.x + WidthOf(label) + Em() * .55f, p.y + rh * .5f}, Em() * .18f, !s.down, color);
    };
    head("Name", pad + Em() * .8f, name - Em() * .8f, 0);
    head("Type", pad + name, type, 1);
    if (mode) head("Physics", pad + name + type, mode, -1);
    if (hide) {
        head("Hides", pad + name + type + mode, hide, -1);
        head("Fitting", pad + name + type + mode + hide, fit, -1);
    }
    g.setPos({at.x, at.y + rh + 2});

    ImVec2 room;
    g.available(&room);
    if (Child(("rows" + id).c_str(), room, 0, 0)) {
        auto* dl = g.draw();
        const float top = g.scroll(), wide = Width();
        ImVec2 origin;
        g.pos(&origin);
        const float view = origin.y + top;
        const bool search = l.query[0] != 0;
        const Item* pick = nullptr;
        const Combo* load = nullptr;
        const auto visible = [&](float y) { return y + rh > top && y < top + room.y; };
        const auto& selected = armour ? s.armour : s.cape;

        const auto header = [&](const std::string& mod, std::size_t count, int set, float y, bool open, bool input, bool draw) {
            const ImVec2 p{origin.x, origin.y + y};
            if (input) {
                g.setPos(p);
                if (g.area(("##drawer" + id + mod).c_str(), {wide, rh}, 0)) { if (open) l.open.erase(mod); else l.open.insert(mod); }
            }
            if (!draw) return;
            g.fill(dl, p, p + ImVec2{wide, rh}, input && g.hovered(0) ? kDrawerHot : kDrawer, 0, 0);
            Arrow({p.x + Em() * .6f, p.y + rh * .5f}, Em() * .2f, open, kWhite);
            const auto total = std::to_string(count);
            const auto assigned = set ? std::format("{} set", set) : std::string{};
            const float x = Em() * 1.15f, totalWidth = WidthOf(total), setWidth = WidthOf(assigned);
            const float tw = std::min(WidthOf(mod), wide - x - totalWidth - setWidth - Em() * 1.8f);
            Write({p.x + x, p.y}, tw + 2, rh, kWhite, mod);
            Write({p.x + x + tw + Em() * .5f, p.y}, totalWidth + 2.f, rh, kDim, total);
            if (set) Write({p.x + wide - setWidth - Em() * .6f, p.y}, setWidth + 2.f, rh, kGreen, assigned);
            if (input && WidthOf(mod) > tw) Tip(mod);
        };
        const auto back = [&](float y, int n, bool on, const std::string& rowId) {
            const ImVec2 p{origin.x, origin.y + y};
            g.setPos(p);
            const bool hit = g.area(rowId.c_str(), {wide, rh}, 0);
            const bool hot = g.hovered(0);
            if (on || hot || n % 2) g.fill(dl, p, p + ImVec2{wide, rh}, on ? kPicked : hot ? kHot : kStripe, 0, 0);
            if (on) g.fill(dl, p, p + ImVec2{Em() * .1f, rh}, kWhite, 0, 0);
            return hit;
        };
        const auto cells = [&](float y, const Now& n, bool own, const std::string& tip) {
            constexpr const char* hidden[3][3] = {{"-", "Spikes", "Everything"}, {"Cape", "Cape+tips", "Both"}, {"Collar", "Collar+tips", "Both"}};
            const int cut = n.set.hideCape || Tucked(n.set) ? 1 : n.set.hideCollar && n.set.bodyShell ? 2 : 0;
            const char* hides = n.set.mode == CapeMode::Off ? "-" : hidden[cut][int(n.set.hide)];
            const char* shape = n.set.mode != CapeMode::Full ? "-" : n.set.tuckUnder ? "Under" : "Over";
            if (!hide && g.hovered(0))
                Tip(std::format("{}\nPhysics  {}\nHides  {}\nFitting  {}", tip, kModeShort[int(n.set.mode)], hides, shape));
            else Tip(tip);
            if (!mode) return;
            const unsigned color = own ? kWhite : kFaint;
            float x = origin.x + pad + name + type;
            if (own) g.fill(dl, {x - Em() * .42f, origin.y + y + rh * .42f}, {x - Em() * .22f, origin.y + y + rh * .42f + Em() * .2f}, n.draft ? kAmber : kGreen, Em(), 0);
            Write({x, origin.y + y}, mode - 4, rh, color, kModeShort[int(n.set.mode)]);
            if (!hide) return;
            x += mode;
            Write({x, origin.y + y}, hide - 4, rh, color, hides);
            Write({x + hide, origin.y + y}, fit - 4, rh, color, shape);
        };

        struct Head { const Drawer* d; float y; bool open; } pinned{nullptr, 0, false};
        const auto isOpen = [&](const std::string& mod) { return search || l.open.contains(mod); };
        const bool showGlobal = !armour && !search;
        const bool saved = !armour && !search;
        const auto& combos = s.edit.combos;
        const float globalH = showGlobal ? rh : 0.0f;
        const float start = globalH + (saved ? rh * (1 + (isOpen("*saved") ? std::max<float>(1, float(combos.size())) : 0)) : 0);
        float y = start;
        for (const auto& d : l.drawers) {
            const bool open = d.mod.empty() || isOpen(d.mod);
            if (!d.mod.empty() && open && y < top && y + rh * float(d.rows.size()) > top) pinned = {&d, y, open};
            if (l.reveal && selected)
                for (std::size_t i = 0; i < d.rows.size(); ++i)
                    if (RowOf(*d.rows[i], *selected) && d.rows[i]->builtIn == selected->builtIn) {
                        if (!d.mod.empty()) l.open.insert(d.mod);
                        const float to = y + rh * float(i + 1);
                        if (to < top + rh || to > top + room.y - rh) g.setScroll(std::max(0.0f, to - room.y * .4f));
                        l.reveal = open ? false : l.reveal;
                    }
            y += (d.mod.empty() ? 0 : rh) + (open ? rh * float(d.rows.size()) : 0);
        }
        const float bottom = y;
        if (pinned.d) header(pinned.d->mod, pinned.d->rows.size(), pinned.d->set, top, true, true, false);

        y = 0;
        if (showGlobal) {
            if (visible(y)) {
                if (back(y, 0, s.editAll, "##globalrow")) {
                    s.editAll = true;
                    if (!s.cape) {
                        if (auto pc = PreviewCapeItem()) {
                            s.cape = pc;
                            if (!s.armour) s.armour = s.worn.hasArmour ? s.worn.armour : BareSkin();
                        }
                    }
                    s.note.clear();
                    s.wearNote.clear();
                }
                Write({origin.x + Em() * .8f, origin.y + y}, pad + name + type - Em() * 1.4f, rh, s.edit.forceGlobal ? kAmber : kWhite,
                      s.edit.forceGlobal ? "GLOBAL (forced)" : "GLOBAL");
                cells(y, Look("", ""), s.editAll || Look("", "").draft,
                      "Edit Global settings applied to all capes without overrides (or all capes when Force global is on).");
            }
            y += rh;
        }
        if (saved) {
            const bool open = isOpen("*saved");
            if (visible(y)) {
                const ImVec2 p{origin.x, origin.y + y};
                g.setPos(p);
                if (g.area("##drawer*saved", {wide, rh}, 0)) { if (open) l.open.erase("*saved"); else l.open.insert("*saved"); }
                g.fill(dl, p, p + ImVec2{wide, rh}, g.hovered(0) ? kDrawerHot : kDrawer, 0, 0);
                Arrow({p.x + Em() * .6f, p.y + rh * .5f}, Em() * .2f, open, kWhite);
                Write({p.x + Em() * 1.15f, p.y}, wide, rh, kWhite, "Saved");
                Write({p.x + Em() * 1.65f + WidthOf("Saved"), p.y}, Em() * 4, rh, kDim, std::to_string(combos.size()));
            }
            y += rh;
            if (open && combos.empty()) { Write({origin.x + Em() * 1.15f, origin.y + y}, wide, rh, kDim, "Nothing saved yet."); y += rh; }
            if (open) for (std::size_t i = 0; i < combos.size(); ++i, y += rh) {
                if (!visible(y)) continue;
                const auto& c = combos[i];
                const bool on = !s.editAll && (c.cape.empty() || c.cape == KeyOf(s.cape)) && (c.armour.empty() || c.armour == KeyOf(s.armour)) &&
                                KeysOf(Look(KeyOf(s.cape), KeyOf(s.armour)).from, KeyOf(s.cape), KeyOf(s.armour)) == Pair{c.cape, c.armour};
                if (back(y, int(i), on, "##saved" + c.cape + "+" + c.armour)) load = &c;
                const auto nameOfSetting = c.enabled ? ComboName(c) : "[Inactive] " + ComboName(c);
                Write({origin.x + Em() * 1.15f, origin.y + y}, pad + name + type - Em() * 1.75f, rh, c.enabled ? kWhite : kDim, nameOfSetting);
                cells(y, {c.set, Level::Combo, false}, c.enabled, nameOfSetting);
            }
        }
        for (const auto& d : l.drawers) {
            const bool open = d.mod.empty() || isOpen(d.mod);
            if (!d.mod.empty()) {
                if (visible(y)) header(d.mod, d.rows.size(), d.set, y, open, pinned.d != &d, true);
                y += rh;
            }
            if (!open) continue;
            const int first = std::clamp(int((top - y) / rh), 0, int(d.rows.size()));
            const int last = std::clamp(int((top + room.y - y) / rh) + 1, first, int(d.rows.size()));
            for (int i = first; i < last; ++i) {
                const Item& item = *d.rows[i];
                const float ry = y + rh * float(i);
                const bool on = (armour || !s.editAll) && selected && RowOf(item, *selected) && selected->builtIn == item.builtIn;
                if (back(ry, i, on, std::format("##row{}{}{:08X}", id, item.builtIn ? "b" : "", item.id))) pick = &item;
                const auto tip = item.id && g.hovered(0) ? std::format("{}\n{}, form ID {:08X}", item.name, item.plugin, item.id) : std::string{};
                if (armour && !tip.empty()) Tip(tip);
                bool worn = armour ? (s.worn.hasArmour ? RowOf(item, s.worn.armour) : s.worn.inGame && !item.id) : false;
                if (!armour) for (const auto& c : s.worn.capes) worn |= RowOf(item, c.item) && c.builtIn == item.builtIn;
                const float x = origin.x + pad + Em() * .8f, space = name - Em() * 1.3f;
                const float tag = worn ? WidthOf("worn") + Em() * .5f : 0;
                const float tw = std::min(WidthOf(item.name), space - tag - Em() * .2f);
                Write({x, origin.y + ry}, tw + 2, rh, kWhite, item.name);
                if (worn) {
                    const ImVec2 a{x + tw + Em() * .3f, origin.y + ry + rh * .12f}, b{a.x + tag - Em() * .1f, origin.y + ry + rh * .88f};
                    g.outline(dl, a, b, kLine, 0, 0, 1);
                    Write({a.x + Em() * .2f, origin.y + ry}, tag, rh, kDim, "worn");
                }
                Write({origin.x + pad + name, origin.y + ry}, type - Em() * .6f, rh, kDim, item.type);
                if (!armour) {
                    const auto n = Look(item.key, item.builtIn ? item.key : KeyOf(s.armour));
                    cells(ry, n, n.draft || n.from == Level::Combo || n.from == Level::Cape, tip);
                }
            }
            y += rh * float(d.rows.size());
        }
        if (pinned.d) header(pinned.d->mod, pinned.d->rows.size(), pinned.d->set, top, true, false, true);
        if (l.drawers.empty() || (search && std::all_of(l.drawers.begin(), l.drawers.end(), [](const auto& d) { return d.rows.empty(); }))) {
            const bool none = (armour ? s.lists.armours : s.lists.capes).empty();
            Write({origin.x + Em() * .6f, origin.y + bottom}, wide, rh, kDim, none ? (s.listsNote.empty() ? "Nothing found." : s.listsNote) : "Nothing found.");
            if (none && !s.readingLists) { g.setPos({origin.x + Em() * .6f, origin.y + bottom + rh}); if (Button("Try again##" + id)) AskLists(); }
        }
        (void)view;
        g.setPos({origin.x, origin.y + bottom});
        g.dummy({1, 1});
        if (pick) armour ? PickArmour(*pick) : PickCape(*pick);
        if (load) {
            s.editAll = false;
            const auto find = [](const std::string& key, const std::vector<Item>& in) -> const Item* {
                for (const auto& i : in) if (i.key == key && !i.variant) return &i;
                for (const auto& i : in) if (i.key == key) return &i;
                return nullptr;
            };
            const Combo c = *load;
            const auto* on = c.armour.empty() ? nullptr : find(c.armour, s.lists.armours);
            if (on) PickArmour(*on);
            if (on && c.cape == c.armour) {
                auto item = *on;
                item.builtIn = true;
                item.name = ComboName(c);
                PickCape(item);
            }
            else if (const auto* i = find(c.cape, s.lists.capes); i && !c.cape.empty()) PickCape(*i);
            else if (const auto* b = find(c.cape, s.builtIn); b && !c.cape.empty()) PickCape(*b);
            s.armours.reveal = true;
        }
    }
    g.endChild();
    g.endChild();
}

constexpr float kPi = 3.14159265f;
constexpr const char* kPointNames[] = {"Inner collar", "Outer collar", "Cape edge"};
constexpr unsigned kPointColors[] = {Rgb(95, 219, 249), Rgb(255, 190, 74), Rgb(225, 141, 244)};
constexpr const char* kPointHelp[] = {
    "Click around the neck opening, in any order.",
    "Click around the shoulders, outside the neck opening.",
    "Click across the back, from shoulder to shoulder. The top edge of the cape is pinned there."
};

bool HasPointInput() {
    return g.mousePos && g.itemClicked && g.mouseDown && g.mouseReleased && g.line && g.disc;
}

const char* PointRequirement() {
    if (!s.cape || s.cape->key.empty() || !s.armour || s.armour->key.empty()) return "Choose a cape on the left and armour on the right.";
    if (s.cape->builtIn) return "Choose a cape worn separately from the armour.";
    if (!HasPointInput()) return "Point editing needs the mouse and drawing tools in SKSE Menu Framework.";
    return nullptr;
}

bool VisibleGroup(const dc::Fitting& fit, int group) {
    return group == 2 ? fit.showCape() : fit.showCollar();
}

std::shared_ptr<const dc::preview::Frame> LaidBy(const dc::PointFit& points) {
    if (!s.edit.preview) return nullptr;
    preview::State state{};
    std::string why;
    auto frame = preview::Now(state, why);
    return frame && state == preview::State::Ready && frame->points == points ? frame : nullptr;
}

bool Unused(const dc::Fitting& fit, int group, const dc::preview::Frame* frame) {
    return frame && fit.points.enabled && VisibleGroup(fit, group) && !fit.points.groups[group].empty() && frame->lines[group].empty();
}

bool ActivePoints(const dc::Fitting& fit) {
    if (!fit.points.enabled || !dc::PointWarp::valid(fit.points, fit.showCollar(), fit.showCape())) return false;
    const auto frame = LaidBy(fit.points);
    for (int i = 0; i < 3; ++i)
        if (VisibleGroup(fit, i) && !fit.points.groups[i].empty() && !Unused(fit, i, frame.get())) return true;
    return false;
}

void PointHint(std::string message) {
    s.points.hint = std::move(message);
    s.points.until = Clock::now() + std::chrono::seconds(3);
}

void PointCamera(bool top) {
    auto& ed = s.points;
    ed.button = -1;
    s.turnTo.reset();
    ed.camera = {};
    ed.camera.yaw = kPi;
    ed.camera.pitch = top ? 1.49f : .18f;
    ed.camera.distance = top ? .43f : ed.placing ? .5f : .82f;
    ed.camera.panY = top ? .04f : .22f;
}

void PointGroup(int group) {
    auto& ed = s.points;
    const bool switchAngle = !ed.placing || (ed.group == 2) != (group == 2);
    ed.group = group;
    ed.selected = ed.button = -1;
    ed.placing = true;
    ed.hint.clear();
    if (switchAngle) PointCamera(group != 2);
}

void PickLine(int group) {
    auto& ed = s.points;
    if (ed.placing) return PointGroup(group);
    ed.group = group;
    ed.selected = ed.button = -1;
}

void LeaveHiddenLine(const dc::Fitting& fit) {
    if (!VisibleGroup(fit, s.points.group) && (fit.showCollar() || fit.showCape())) PickLine(fit.showCollar() ? 0 : 2);
}

void OpenPoints(const dc::Fitting& fit) {
    auto& ed = s.points;
    ed.open = s.fitOpen = true;
    int group = fit.showCollar() ? 0 : 2;
    for (int i = 0; i < 3; ++i)
        if (VisibleGroup(fit, i) && fit.points.groups[i].empty()) {
            group = i;
            break;
        }
    PointGroup(group);
    PointCamera(group != 2);
    s.scope = Level::Combo;
    s.wheelReady = false;
}

void ClosePoints() {
    s.points.open = s.points.placing = false;
    s.points.button = -1;
    s.points.live.reset();
    s.turnTo.reset();
    s.wheelReady = false;
}

void PointPair(const std::string& cape, const std::string& armour) {
    if (s.points.pair.first == cape && s.points.pair.second == armour) return;
    if (s.points.open) ClosePoints();
    s.points = {};
    s.points.pair = {cape, armour};
}

bool PointButton(const std::string& label) {
    const char* needs = PointRequirement();
    const auto cape = KeyOf(s.cape), armour = KeyOf(s.armour);
    const bool inactive = !needs && Inactive(cape, armour);
    const bool confirm = s.edit.forceGlobal || inactive;
    bool start = false;
    {
        Only available(!needs, needs);
        if (Lit(label, s.points.open, "Switch to Move and fit for this combo. Place points on the armour to shape the collar and cape.") &&
            !s.points.open && !needs) {
            if (confirm) g.openPopup("pointOverrides", 0);
            else start = true;
        }
    }
    if (!needs && Popup("pointOverrides")) {
        Text("Fit this combo with points?");
        Quiet(s.cape->name + " on " + s.armour->name);
        if (s.edit.forceGlobal) Wrapped("Turning off Force global restores all active overrides.");
        if (inactive) Wrapped("This also turns on the saved override for this combo.");
        if (Button(s.edit.forceGlobal ? "Turn off Force global and edit" : "Enable override and edit")) {
            s.edit.forceGlobal = false;
            if (inactive) SetComboEnabled(s.edit, cape, armour, true);
            Changed(true);
            ++s.rev;
            start = true;
            g.closePopup();
        }
        Next();
        if (Button("Cancel##points")) g.closePopup();
        g.endPopup();
    }
    if (start) {
        PointPair(cape, armour);
        s.editAll = false;
        s.picked = true;
        s.setupTab = 0;
        s.note.clear();
        auto set = Look(cape, armour).set;
        if (set.mode != CapeMode::Full) {
            set.mode = CapeMode::Full;
            Draft(cape, armour, set);
        }
        OpenPoints(set.fit);
    }
    return start;
}

void PointChange(Setup& set, dc::PointFit next, int selected = -1) {
    auto& ed = s.points;
    if (next.empty()) next.enabled = false;
    if (set.fit.points == next) return;
    if (ed.undo.size() >= 48) ed.undo.erase(ed.undo.begin());
    ed.undo.push_back({set.fit.points, ed.group, ed.selected});
    ed.selected = selected;
    ed.hint.clear();
    set.fit.points = std::move(next);
    s.scope = Level::Combo;
    Draft(ed.pair.first, ed.pair.second, set);
}

void PointCanvas(Setup& set, const dc::preview::Frame& frame, dc::preview::View& view,
                 unsigned width, unsigned height, ImVec2 at, ImVec2 size, float bottom) {
    auto& ed = s.points;
    const bool placing = ed.placing && VisibleGroup(set.fit, ed.group);
    const auto& groups = set.fit.points.groups;
    const auto& group = groups[ed.group];
    ImVec2 mouse;
    g.mousePos(&mouse);
    const bool inside = mouse.x >= at.x && mouse.x < at.x + size.x && mouse.y >= at.y && mouse.y < bottom;
    const bool hover = inside && g.hovered(0);

    const float radius = std::max(4.f, std::min(Em() * .42f, size.y * .018f));

    const auto project = [&](const dc::V3& p, ImVec2& point, float slack = 2.f) {
        float x{}, y{};
        if (!dc::preview::ProjectArmour(frame, view, width, height, p, x, y, slack)) return false;
        point = {at.x + x * size.x / float(width), at.y + y * size.y / float(height)};
        return point.y < bottom;
    };
    struct Mark { ImVec2 screen; bool shown = false; };
    std::array<std::array<Mark, dc::PointFit::kLimit>, 3> marks{};
    int nearest = -1;
    float best = radius * radius * 2.25f;
    if (placing) for (int i = 0; i < 3; ++i) {
        if (!VisibleGroup(set.fit, i)) continue;
        for (std::size_t j = 0; j < std::min(groups[i].size(), marks[i].size()); ++j) {
            auto& m = marks[i][j];
            m.shown = project(groups[i][j], m.screen);
            if (!m.shown || !hover || i != ed.group) continue;
            const float dx = mouse.x - m.screen.x, dy = mouse.y - m.screen.y;
            if (dx * dx + dy * dy < best) { nearest = int(j); best = dx * dx + dy * dy; }
        }
    }
    if (hover && (g.itemClicked(0) || g.itemClicked(1))) {
        ed.button = g.itemClicked(1) ? 1 : 0;
        ed.moved = false;
        ed.origin = ed.last = mouse;
        ed.pressed = ed.button == 0 ? nearest : -1;
        if (ed.pressed >= 0) ed.selected = ed.pressed;
        s.turnTo.reset();
    }
    const bool held = ed.button >= 0 && g.mouseDown(ed.button);
    const bool released = ed.button >= 0 && g.mouseReleased(ed.button);
    if (ed.button >= 0 && !held && !released) ed.button = -1;
    if (ed.button >= 0) {
        const float threshold = std::max(3.f, Em() * .26f);
        const float dx = mouse.x - ed.origin.x, dy = mouse.y - ed.origin.y;
        ed.moved |= dx * dx + dy * dy > threshold * threshold;
    }
    const bool moving = placing && ed.button == 0 && ed.moved && ed.pressed >= 0 && ed.pressed < int(group.size());
    const bool add = placing && ed.button == 0 && !ed.moved && ed.pressed < 0 && released;
    dc::V3 hit{};
    const auto pick = [&](float x, float y) {
        return dc::preview::PickArmour(frame, view, width, height, (x - at.x) * float(width) / size.x,
                                       (y - at.y) * float(height) / size.y, hit) && dc::PointFit::inBounds(hit);
    };
    bool landed = (moving || add) && inside && pick(mouse.x, mouse.y);

    for (int k = 0; (moving || add) && inside && !landed && k < 36; ++k) {
        const float turn = float(k % 12) * kPi / 6.f, r = radius * float(k / 12 + 1) / 3.f;
        landed = pick(mouse.x + r * std::cos(turn), mouse.y + r * std::sin(turn));
    }
    if (!moving) ed.live.reset();
    else if (ed.pressed < int(dc::PointFit::kLimit)) {
        if (landed) {
            ed.live = set.fit.points;
            ed.live->enabled = true;
            ed.live->groups[ed.group][ed.pressed] = hit;
        } else if (ed.live) {
            hit = ed.live->groups[ed.group][ed.pressed];
            landed = true;
        }
        if (landed) {
            auto& m = marks[ed.group][ed.pressed];
            if (!project(hit, m.screen)) m.screen = mouse;
            m.shown = true;
        }
    }
    if (placing) {
        auto* dl = g.draw();
        g.clip(dl, at, {at.x + size.x, bottom}, true);
        for (int layer = 1; layer <= 3; ++layer) {
            const int i = (ed.group + layer) % 3;
            const bool active = i == ed.group;
            const auto n = std::min(groups[i].size(), marks[i].size());
            const auto color = kPointColors[i] & (active ? 0xffffffffu : 0x9fffffffu);
            const float stroke = active ? std::max(1.6f, radius / 3.f) : 1.4f;

            Mark from;
            if (n && VisibleGroup(set.fit, i)) for (const dc::V3& p : frame.lines[i]) {
                Mark to;
                to.shown = project(p, to.screen, 1.f);
                if (from.shown && to.shown) {
                    g.line(dl, from.screen, to.screen, Rgb(8, 10, 12, 165), stroke + 2.f);
                    g.line(dl, from.screen, to.screen, color, stroke);
                }
                from = to;
            }
            for (std::size_t j = 0; j < n; ++j) {
                const auto& m = marks[i][j];
                if (!m.shown) continue;
                const bool picked = active && (ed.selected == int(j) || nearest == int(j));
                const float r = radius * (active ? 1.f : .65f);
                if (picked) g.disc(dl, m.screen, r + 3.5f, kWhite, 18);
                g.disc(dl, m.screen, r + 1.6f, Rgb(10, 12, 14), 18);
                g.disc(dl, m.screen, r, color, 18);
                if (active && (picked || !j || j + 1 == n)) {
                    const auto label = std::to_string(j + 1);
                    const ImVec2 box{WidthOf(label) + 4.f, Em() * 1.1f};
                    ImVec2 p{m.screen.x + r + 4.f, std::clamp(m.screen.y - box.y * .5f, at.y, std::max(at.y, bottom - box.y))};
                    if (p.x + box.x > at.x + size.x) p.x = m.screen.x - r - box.x - 4.f;
                    g.fill(dl, p, p + box, Rgb(12, 15, 18, 214), 2.f, 0);
                    g.drawText(dl, p + ImVec2{2.f, 0.f}, kWhite, label.c_str(), nullptr);
                }
            }
        }
        g.unclip(dl);
    }
    if (released && (add || moving)) {
        if (!landed) PointHint(moving ? "Move cancelled. Release on the armour." : "Click a visible armour surface.");
        else if (add && int(group.size()) >= int(dc::PointFit::kLimit))
            PointHint("This line has 16 points. Move or remove a point.");
        else {
            auto next = set.fit.points;
            next.enabled = true;
            auto& line = next.groups[ed.group];
            if (add) line.push_back(hit);
            else line[ed.pressed] = hit;
            const int selected = add ? int(line.size()) - 1 : ed.pressed;
            PointChange(set, std::move(next), selected);
        }
        ed.live.reset();
    } else if (ed.button >= 0 && ed.moved && !moving) {
        const float dx = mouse.x - ed.last.x, dy = mouse.y - ed.last.y;
        if (ed.button == 1) {
            view.panX = std::clamp(view.panX + dx / size.x, -1.f, 1.f);
            view.panY = std::clamp(view.panY + dy / size.y, -1.5f, 1.5f);
        } else {
            view.yaw = std::remainder(view.yaw + dx * .5f * kPi / 180, 2 * kPi);
            view.pitch = std::clamp(view.pitch + dy * .3f * kPi / 180, -1.56f, 1.56f);
        }
        ed.last = mouse;
    }
    if (released) ed.button = -1;
}

void AskPreview(const Setup& set) {
    if (!s.edit.preview || !s.cape || !s.armour || !s.game.loadPreview || !s.game.paint) return;
    const bool fitted = set.mode == CapeMode::Full;
    const auto want = std::format("{:X} {} {:X} {} {} {} {}", s.cape->id, s.cape->builtIn, s.armour->id, fitted,
                                  set.useSingleWeightFits, set.closeCapeHoles, s.worn.inGame);
    if (want != s.shown) {
        s.shown = want;
        const auto ticket = preview::Ticket();
        if (!s.worn.inGame) preview::Fail(ticket, "Load a game first.");
        else if (!s.game.loadPreview(ticket, s.cape->id, s.cape->builtIn, s.armour->id, fitted)) preview::Fail(ticket, "The game is not ready.");
    }
    dc::preview::Options o;
    o.params = EffectiveSim(s.edit, set);
    o.mode = int(set.mode);
    o.hide = int(set.hide);
    o.hideCape = set.hideCape;
    o.hideCollar = set.hideCollar;
    o.tuckUnder = Tucked(set);
    if (fitted) o.fit = set.fit;
    if (const auto& ed = s.points; fitted && ed.open && ed.placing && ed.button == 0 && ed.live) o.fit.points = *ed.live;
    o.meshSubdivide = std::clamp(set.meshSubdivide, 0, 3);
    o.shell = set.bodyShell;
    o.placing = s.points.open && s.points.placing;
    o.running = !o.placing && s.run;
    o.mark = !o.placing && s.mark;
    preview::Set(o);
}

void DrawView(ImVec2 size, Setup& set) {
    ImVec2 at;
    g.pos(&at);
    auto& ed = s.points;
    auto& view = ed.open ? ed.camera : s.view;
    view.through = ed.open && ed.placing;
    view.armourOnly = view.through && !ed.cape;
    AskPreview(set);

    const bool open = Child("view", size, 0, 8);
    if (open) {
        const float mid = std::floor(size.y);
        if (s.wheelMiddle != mid) {
            s.wheelMiddle = mid;
            s.wheelReady = false;
        }
        if (const float moved = g.scroll() - mid; s.wheelReady && std::fabs(moved) > 1.0f)
            view.distance = std::clamp(view.distance * std::pow(1.1f, std::clamp(moved / (Em() * 5.0f), -4.0f, 4.0f)), ed.open ? .2f : .3f, 1.4f);
        s.wheelReady = std::fabs(g.scroll() - mid) <= 1.0f || s.wheelReady;
        g.setScroll(mid);
        ImVec2 top;
        g.pos(&top);

        auto* dl = g.draw();
        const ImVec2 end = at + size;
        g.fill(dl, at, end, Rgb(53, 62, 66), 0, 0);
        std::string say;
        std::shared_ptr<const dc::preview::Frame> shown;
        const float fine = std::min(1.0f, 1400.0f / std::max(size.x, size.y));
        const auto width = unsigned(std::max(16.0f, size.x * fine)), height = unsigned(std::max(16.0f, size.y * fine));
        if (!s.edit.preview) {
            g.setPos({at.x + std::max(0.f, (size.x - WidthOf("Enable preview") - Em()) * .5f), at.y + size.y * .45f});
            if (Button("Enable preview", "Show the selected cape and armour in Cape Studio.")) {
                s.edit.preview = true;
                Changed(true);
            }
        }
        else if (!s.cape) say = "Pick a cape on the left.";
        else {
            preview::State state{};
            std::string why;
            const auto frame = preview::Now(state, why);
            if (state == preview::State::Failed) say = why;
            else if (!frame) say = "Loading preview...";
            if (frame) {
                if (s.turnTo) {
                    constexpr float kTurn = 6.2831853f;
                    const float left = std::remainder(*s.turnTo - view.yaw, kTurn);
                    view.yaw += left * .2f;
                    if (std::fabs(left) < .01f) { view.yaw = *s.turnTo; s.turnTo.reset(); }
                }
                if (void* picture = s.game.paint(*frame, view, width, height, why)) {
                    g.image(dl, picture, at, end, {0, 0}, {1, 1}, kWhite);
                    shown = frame;
                } else say = why;
            }
        }
        if (!say.empty()) {
            const auto text = Folded(say);
            if (WidthOf(text) > size.x - 16.f) {
                g.setPos({at.x + 8.f, at.y + size.y * .35f});
                Wrapped(say);
            } else {
                g.drawText(dl, {at.x + (size.x - WidthOf(text)) * .5f, at.y + size.y * .45f}, kWhite, text.c_str(), nullptr);
            }
        }
        const float m = Em() * .45f, rh = Em() * 1.2f;
        Write({at.x + m, at.y + m}, size.x - 2 * m, rh, kWhite, s.cape ? s.cape->name : "No cape");
        Write({at.x + m, at.y + m + rh}, size.x - 2 * m, rh, Rgb(200, 206, 208), "on " + (s.armour ? s.armour->name : std::string("no armour")));
        if (s.editAll) Write({at.x + m, at.y + m + rh * 2}, size.x - 2 * m, rh, kAmber, "Global preview");
        else if (s.edit.forceGlobal) Write({at.x + m, at.y + m + rh * 2}, size.x - 2 * m, rh, kAmber, "Paused by Force global");

        g.pushColor(g.button_, {.04f, .05f, .06f, .82f});
        g.pushColor(g.buttonHot, {.2f, .24f, .26f, .95f});
        g.pushColor(g.buttonDown, {.14f, .17f, .19f, 1.f});
        if (ed.open) {
            const bool twoRows = !ed.placing || WidthOf("BackSideFrontTopReset viewCape") + Em() * 9.f > size.x - 2 * m;
            const float bottom = end.y - (RowHeight() + m) * (twoRows ? 2.f : 1.f) - m * .5f;
            if (shown && bottom > at.y) {
                g.setPos(at);
                g.area("##pointCanvas", {size.x, bottom - at.y}, 3);
                PointCanvas(set, *shown, view, width, height, at, size, bottom);
            } else ed.button = -1;
            g.setPos({at.x + m, bottom + m * .5f});
            if (Button("Back")) PointCamera(false);
            Next();
            if (Button("Side")) { PointCamera(false); view.yaw = kPi * .5f; }
            Next();
            if (Button("Front")) { PointCamera(false); view.yaw = 0.f; }
            Next();
            if (Button("Top", "Look down on the neck and shoulders.")) PointCamera(true);
            if (twoRows) g.setPos({at.x + m, end.y - RowHeight() - m});
            else Next();
            if (Button("Reset view", "Restore the full figure.")) { view = {}; s.turnTo.reset(); }
            if (ed.placing) {
                Next();
                if (Lit("Cape##placing", ed.cape, "Show the cape while you place points.")) ed.cape = !ed.cape;
            } else {
                Next();
                if (Lit("Run", s.run)) s.run = !s.run;
                Next();
                if (Lit("Mark clips", s.mark)) s.mark = !s.mark;
            }
        } else {
            const bool twoRows = WidthOf("BackSideFrontRunMark clips") + Em() * 7.5f > size.x - 2 * m;
            g.setPos({at.x + m, end.y - RowHeight() - m - (twoRows ? RowHeight() + m : 0.f)});
            if (Button("Back")) s.turnTo = kPi;
            Next();
            if (Button("Side")) s.turnTo = kPi * .5f;
            Next();
            if (Button("Front")) s.turnTo = 0.0f;
            if (twoRows) g.setPos({at.x + m, end.y - RowHeight() - m});
            else Next();
            if (Lit("Run", s.run, "Shows how the cape moves when you run.")) s.run = !s.run;
            Next();
            if (Lit("Mark clips", s.mark, "Marks armour poking through the cape in red.")) s.mark = !s.mark;
            g.setPos(at);
            g.area("##turn", size, 0);
            if (g.active()) {
                ImVec2 d;
                g.dragDelta(&d, 0, 0.0f);
                if (d.x || d.y) {
                    s.turnTo.reset();
                    s.view.yaw = std::remainder(s.view.yaw + d.x * .5f * kPi / 180, 2 * kPi);
                    s.view.pitch = std::clamp(s.view.pitch + d.y * .3f * kPi / 180, -.6f, 1.05f);
                    g.dragReset(0);
                }
            }
        }
        g.popColor(3);
        g.setPos(top);
        g.dummy({1, size.y * 3});
    }
    g.endChild();
}

using Fit = dc::Fitting;
enum class Part { Whole, Collar, Cape };
enum class Unit { Cm, Percent, Toggle };
struct FitRow {
    Fit::Slot slot;
    Part part;
    Unit unit;
    const char* name;
    const char* tip;
    const char* heading = nullptr;
    bool advanced = false;
};
constexpr const char* kParts[] = {"Whole cloak", "Collar", "Cape"};
constexpr const char* kPartTips[] = {
    "Adjust both parts and set where the cape begins.",
    "Show or hide the collar. Adjust its size, position and opening.",
    "Show or hide the cape. Adjust its height, position and width.",
};
constexpr FitRow kFit[] = {
    {Fit::WholeHeight, Part::Whole, Unit::Percent, "Total height %",
     "Stretches or shortens the whole cloak, including the collar."},
    {Fit::CollarStart, Part::Whole, Unit::Cm, "Cape start (cm)",
     "Sets the line where the collar ends and the cape begins. Raise the line for a smaller collar. Lower it for a larger collar."},
    {Fit::Side, Part::Whole, Unit::Cm, "X  Left / right", "Moves the whole cloak sideways.", "Position (cm)"},
    {Fit::WholeMoveY, Part::Whole, Unit::Cm, "Y  Back / front", "Moves the whole cloak back or forward."},
    {Fit::Up, Part::Whole, Unit::Cm, "Z  Down / up", "Moves the whole cloak down or up."},

    {Fit::ShowCollar, Part::Collar, Unit::Toggle, "Show collar",
     "Shows the collar or hood above Cape start. With Tuck under, it can show between the shoulder pads."},
    {Fit::CollarScaleZ, Part::Collar, Unit::Percent, "Height %", "Stretches or shortens the collar above the cape."},
    {Fit::CollarWidth, Part::Collar, Unit::Percent, "Width %", "Widens or narrows the entire collar."},
    {Fit::NeckMoveX, Part::Collar, Unit::Cm, "X  Left / right", "Moves the collar sideways.", "Position (cm)"},
    {Fit::NeckMoveY, Part::Collar, Unit::Cm, "Y  Back / front", "Moves the collar back or forward."},
    {Fit::NeckMoveZ, Part::Collar, Unit::Cm, "Z  Down / up", "Moves the collar down or up."},
    {Fit::NeckInnerX, Part::Collar, Unit::Cm, "Inner X", "Changes the width of the inner edge around the neck.", "Collar opening (cm)"},
    {Fit::NeckInnerY, Part::Collar, Unit::Cm, "Inner Y", "Changes the depth of the inner edge, front to back."},
    {Fit::NeckOuterX, Part::Collar, Unit::Cm, "Outer X", "Changes the width of the outer edge around the neck."},
    {Fit::NeckOuterY, Part::Collar, Unit::Cm, "Outer Y", "Changes the depth of the outer edge, front to back."},
    {Fit::NeckBothX, Part::Collar, Unit::Cm, "Both X", "Changes the width of both edges together."},
    {Fit::NeckBothY, Part::Collar, Unit::Cm, "Both Y", "Changes the depth of both edges together."},
    {Fit::CollarHeight, Part::Collar, Unit::Cm, "Neckline (cm)", "Raises or lowers the inner edge at the neck.", nullptr, true},

    {Fit::ShowCape, Part::Cape, Unit::Toggle, "Show cape", "Turn off to hide the cloth below Cape start. The collar keeps its own setting."},
    {Fit::CapeHeight, Part::Cape, Unit::Percent, "Height %", "Stretches or shortens the cape below the collar."},
    {Fit::CapeMoveX, Part::Cape, Unit::Cm, "X  Left / right", "Moves the cape sideways.", "Position (cm)"},
    {Fit::CapeMoveY, Part::Cape, Unit::Cm, "Y  Back / front", "Moves the cape back or forward."},
    {Fit::CapeMoveZ, Part::Cape, Unit::Cm, "Z  Down / up", "Moves the cape down or up."},
    {Fit::CapeUpperWidth, Part::Cape, Unit::Percent, "Upper width", "Widens or narrows the upper section of the cape.", "Cape width (%)"},
    {Fit::CapeLowerWidth, Part::Cape, Unit::Percent, "Lower width", "Widens or narrows the lower section of the cape."},
    {Fit::CapeDivide, Part::Cape, Unit::Percent, "Upper section", "Sets how far the upper section extends from collar to hem. At 50% the widths and curves blend halfway down."},
    {Fit::CapeUpperCurve, Part::Cape, Unit::Percent, "Top curve", "Positive values curl the upper sides forward. Negative values curl them back. The centre stays in place.", "Curve % (experimental)"},
    {Fit::CapeLowerCurve, Part::Cape, Unit::Percent, "Bottom curve", "Positive values curl the lower sides forward. Negative values curl them back. The centre stays in place."},
    {Fit::Back, Part::Cape, Unit::Cm, "Back gap (cm)", "Sets how far the cloth stands off the back.", nullptr, true},
    {Fit::Drop, Part::Cape, Unit::Cm, "Drop (cm)", "Sets where the cape leaves the back. Lower values keep it against the back for longer.", nullptr, true},
    {Fit::ShoulderWidth, Part::Cape, Unit::Percent, "Shoulders %", "Scales the original shoulder width before the upper width adjustment.", nullptr, true},
    {Fit::ShoulderHeight, Part::Cape, Unit::Cm, "Shoulder lift (cm)", "Raises or lowers the cloth at the shoulders.", nullptr, true},
    {Fit::Length, Part::Cape, Unit::Percent, "Base length %", "Scales the original length before the cape height adjustment.", nullptr, true},
    {Fit::HemWidth, Part::Cape, Unit::Percent, "Hem width %", "Changes the width at the hem before the lower width adjustment.", nullptr, true},
};
static_assert([] {
    bool seen[Fit::Count]{};
    for (const auto& row : kFit) {
        if (seen[row.slot]) return false;
        seen[row.slot] = true;
    }
    return std::size(kFit) == Fit::Count;
}());

bool PartChanged(Part part, const Fit& fit, const Fit& base, bool advancedOnly = false) {
    for (const auto& row : kFit)
        if (row.part == part && (!advancedOnly || row.advanced) && fit.v[row.slot] != base.v[row.slot]) return true;
    return false;
}

void ResetPart(Part part, Fit& fit, const Fit& base) {
    for (const auto& row : kFit)
        if (row.part == part) fit.v[row.slot] = base.v[row.slot];
}

std::string FitValueText(const FitRow& row, float value) {
    if (row.unit == Unit::Toggle) return value >= .5f ? "on" : "off";
    if (row.unit == Unit::Percent) return std::format("{:.0f}%", value * 100.f);
    return std::format("{:.1f} cm", value * kCmPerUnit);
}

std::string Marked(const char* label, bool changed) {
    return std::string(label) + (changed ? " *" : "");
}

bool ResetButton(const std::string& id, bool changed, const std::string& tip, const char* label = "Reset") {
    Only enabled(changed, nullptr);
    return Button(std::string(label) + "##reset" + id, tip);
}

void MyFittings(const std::string& cape, const std::string& armour, const Setup& set) {
    if (!Popup("fittings")) return;
    auto& list = s.edit.fittings;
    Wrapped("Keep stores the sliders and visible parts.");
    Quiet("Save this combo to keep points and shoulder placement.");
    Gap();
    Quiet(list.empty() ? "No fittings kept yet." : "Use a fitting");
    int use = -1, drop = -1;
    for (int i = 0; i < int(list.size()); ++i) {
        if (Button(std::format("Delete##fit{}", i))) drop = i;
        Next();
        if (g.selectable(std::format("{}##use{}", list[i].name, i).c_str(), false, 0, {Em() * 12, 0})) use = i;
    }
    g.nextWidth(Em() * 11);
    const bool typed = Input("##fitname", "Name for this fitting", s.name, sizeof(s.name), 64  );
    Next();
    if (Button("Keep", "Enter an existing name to replace that fitting.") || typed) {
        if (const auto name = FittingName(s.name); !name.empty()) {
            const auto it = std::find_if(list.begin(), list.end(), [&](const auto& f) { return f.name == name; });
            auto values = set.fit;
            values.points = {};
            if (it != list.end()) { it->fit = values; it->fromPreset = false; }
            else list.push_back({name, values, false});
            Changed(true);
            s.note = "Fitting \"" + name + "\" kept in My fittings.";
            s.name[0] = 0;
            g.closePopup();
        }
    }
    if (use >= 0) {
        auto to = set;
        to.fit = list[use].fit;
        to.fit.points = set.fit.points;
        Draft(cape, armour, to);
        s.note = "Loaded \"" + list[use].name + "\". Points and placement unchanged.";
        g.closePopup();
    }
    if (drop >= 0) {
        list.erase(list.begin() + drop);
        Changed(true);
    }
    g.endPopup();
}

bool EditFitRow(const FitRow& row, float& value, float base, const char* reference, float labelWidth, bool& immediate) {
    const auto& k = Fit::kValues[row.slot];
    const bool changed = value != base;
    const auto name = Marked(row.name, changed);
    const auto target = std::format("{}  {}", reference, FitValueText(row, base));
    const auto tip = std::format("{} {}", row.tip, target);
    const float width = Width(), gap = Em() * .25f;
    const float reset = WidthOf("Reset") + std::max(20.f, Em() * 1.25f);
    std::optional<float> to;
    if (row.unit == Unit::Toggle) {
        bool on = value >= .5f;
        if (changed) g.pushColor(kColText, kNote);
        if (g.checkbox((name + "###fit" + k.key).c_str(), &on)) {
            to = on ? 1.f : 0.f;
            immediate = true;
        }
        if (changed) g.popColor(1);
        Tip(tip);
        const float used = WidthOf(name) + RowHeight() + std::max(6.f, gap);
        if (width - reset > used) g.sameLine(0.f, std::max(gap, width - used - reset));
    } else {
        const bool percent = row.unit == Unit::Percent;
        const float scale = percent ? 100.f : kCmPerUnit;
        const float box = std::max(Em() * 3.2f, WidthOf("-25.7") + Em() * .8f);
        const float track = width - box - reset - 2 * gap;
        const bool inlineLabel = track - labelWidth >= Em() * 3.5f;
        if (inlineLabel) g.alignText();
        if (changed) g.pushColor(kColText, kNote);
        Text(name);
        if (changed) g.popColor(1);
        Tip(tip);
        if (inlineLabel) g.sameLine(0.f, std::max(gap, labelWidth - WidthOf(name)));
        float shown = value * scale;
        g.nextWidth(std::max(Em() * 2.f, track - (inlineLabel ? labelWidth : 0.f)));
        if (g.slider((std::string("##fit") + k.key).c_str(), &shown, k.min * scale, k.max * scale, "", kSliderClamp)) {
            const float precision = percent ? 1.f : 10.f;
            to = std::round(shown * precision) / (precision * scale);
        }
        if (g.hovered(0) && g.doubleClick(0)) {
            to = base;
            immediate = true;
            s.held = row.slot;
        } else if (s.held == row.slot) {
            if (g.active()) to.reset();
            else s.held = -1;
        }
        Tip(tip + "  Double-click to reset.");
        g.sameLine(0.f, gap);
        g.nextWidth(box);
        float typed = to.value_or(value) * scale;
        if (g.number((std::string("##num") + k.key).c_str(), &typed, 0, 0, percent ? "%.0f" : "%.1f", 0)) to = typed / scale;
        Tip(tip);
        g.sameLine(0.f, gap);
    }
    if (ResetButton(k.key, changed, target)) {
        to = base;
        immediate = true;
    }
    if (!to || !std::isfinite(*to)) return false;
    const float next = std::clamp(*to, k.min, k.max);
    if (value == next) return false;
    value = next;
    return true;
}

void FitFields(const std::string& cape, const std::string& armour, Setup& set, const Fit& base, const char* reference) {
    const auto part = Part(s.fitTab);
    const bool advancedChanged = PartChanged(part, set.fit, base, true);
    bool advanced = false;
    float labelWidth = 0;
    for (const auto& row : kFit) {
        if (row.part != part || row.unit == Unit::Toggle) continue;
        if (row.advanced) {
            advanced = true;
            if (!s.fitExtras[s.fitTab]) continue;
        }
        labelWidth = std::max(labelWidth, WidthOf(Marked(row.name, true)) + Em() * .35f);
    }
    bool changed = false, immediate = false;
    const bool byPoints = ActivePoints(set.fit);
    const auto edit = [&](const FitRow& row) {
        if (row.heading) Title(row.heading);
        Only available(!byPoints || row.unit == Unit::Toggle || row.slot == Fit::CollarStart,
                       "Turn off Use points to adjust the shape with sliders.");
        if (EditFitRow(row, set.fit.v[row.slot], base.v[row.slot], reference, labelWidth, immediate)) changed = true;
    };
    for (const auto& row : kFit)
        if (row.part == part && !row.advanced) edit(row);
    if (advanced) {
        bool& open = s.fitExtras[s.fitTab];
        Gap();
        const auto label = Marked(open ? "- Advanced" : "+ Advanced", advancedChanged);
        if (Lit(label + "###fitextras", open, "Fine adjustments from earlier fittings. Reset section includes these values.")) open = !open;
        if (open)
            for (const auto& row : kFit)
                if (row.part == part && row.advanced) edit(row);
    }
    if (changed) Draft(cape, armour, set, immediate);
}

void PointSwitch(Setup& set) {
    if (set.fit.points.empty()) return;
    auto& ed = s.points;
    bool enabled = set.fit.points.enabled;
    if (g.checkbox("Use points##enablepoints", &enabled)) {
        auto next = set.fit.points;
        next.enabled = enabled;
        PointChange(set, std::move(next), ed.selected);
    }
    Tip("Uses points for the visible parts. Turn off to use the sliders without losing any points.");
    const auto& f = set.fit;
    if (!f.showCollar() && !f.showCape()) Colored(kNote, "Both parts are hidden.");
    else if (!enabled) Quiet("Using sliders. Your points are kept.");
    else if (!f.points.ready(f.showCollar(), f.showCape()))
        Colored(kNote, "Sliders apply until a visible part has a point.");
    else if (!ActivePoints(f)) Colored(kNote, "Sliders apply: this cape does not have the marked part.");
    else Colored(kGood, ed.open ? "Point fit active for this combo." : "Points control the shape. Turn off to use sliders.");
}

void PointFields(Setup& set, const Fit& base) {
    auto& ed = s.points;
    auto& fit = set.fit;
    const auto& points = fit.points;
    const float width = Width();
    if (Lit("Place points##armour", ed.placing, "Mark the armour. The cape is see-through and follows every point.")) {
        ed.placing = true;
        PointCamera(ed.group != 2);
    }
    NextIfFits("Preview fit");
    if (Lit("Preview fit##cloak", !ed.placing, "Show the finished cloak. Point editing pauses.") && ed.placing) {
        ed.placing = false;
        PointCamera(false);
    }
    if (!s.edit.preview) Colored(kNote, "Enable the preview to place points.");
    if (!ed.placing) Quiet("Choose a line to resume editing.");
    else if (!fit.showCollar() && !fit.showCape()) Colored(kNote, "Show a part to place points.");
    else Quiet("Choose a line. Add up to 16 points.");
    const float pad = Em() * 1.35f;
    const float lineWidth = std::min(width * .58f, std::max(WidthOf("Outer collar") + Em() * 2.f, Em() * 7.f));
    const auto laid = LaidBy(points);
    bool noCollar = false, noEdge = false;
    for (int i = 0; i < 3; ++i) {
        const int count = int(points.groups[i].size());
        const bool visible = VisibleGroup(fit, i);
        const bool picked = ed.placing && i == ed.group && visible;
        ImVec2 start;
        g.pos(&start);
        g.disc(g.draw(), start + ImVec2{pad * .43f, RowHeight() * .5f}, Em() * .32f, visible ? kPointColors[i] : kFaint, 16);
        g.setPos(start + ImVec2{pad, 0.f});
        {
            Only on(visible, "Show this part to edit its points.");
            if (Lit(kPointNames[i], picked, kPointHelp[i], {lineWidth, 0.f})) PointGroup(i);
        }
        const bool unused = Unused(fit, i, laid.get());
        (i == 2 ? noEdge : noCollar) |= unused;
        const auto text = !visible ? std::string("Hidden") : count == 1 ? "1 point" : count ? std::format("{} points", count) : "No points";
        Write(start + ImVec2{pad + lineWidth + Em() * .45f, 0}, width - pad - lineWidth - Em() * .45f,
              RowHeight(), unused ? kAmber : visible && count ? kGreen : kDim, text);
    }
    if (noCollar) Colored(kNote, "This cape has no collar above Cape start, so the collar points do nothing. Use Cape edge.");
    if (noEdge) Colored(kNote, "This cape has no top edge on the back, so the Cape edge points do nothing.");
    {
        preview::State state{};
        std::string why;
        const auto frame = s.edit.preview ? preview::Now(state, why) : nullptr;
        Only canStaple(fit.showCape() && frame && !frame->staples.empty(),
                       !fit.showCape() ? "Show the cape first." : !s.edit.preview ? "Enable the preview first." :
                       !frame ? "Wait for the preview." : "No armour behind the top edge of the cape.");
        if (Button("Staple to back", "Pins the top edge of the cape to the back with up to five points. Replaces the Cape edge points and turns on Use points.")) {
            auto next = points;
            next.groups[2] = frame->staples;
            next.enabled = true;
            PickLine(2);
            PointChange(set, std::move(next));
        }
    }
    if (ed.placing && VisibleGroup(fit, ed.group)) {
        Wrapped(kPointHelp[ed.group]);
        Quiet("Click to add or select a point. Drag it to move.");
        if (!ed.hint.empty() && Clock::now() < ed.until) Colored(kNote, ed.hint);
    }
    {
        Only canUndo(!ed.undo.empty(), "No point edits to undo.");
        if (Button("Undo##point", "Undo the last point edit, including a cleared line.")) {
            auto change = std::move(ed.undo.back());
            ed.undo.pop_back();
            PickLine(change.group);
            ed.selected = change.selected;
            fit.points = std::move(change.previous);
            Draft(ed.pair.first, ed.pair.second, set);
        }
    }
    if (ed.placing && VisibleGroup(fit, ed.group)) {
        const auto& group = points.groups[ed.group];
        const bool picked = ed.selected >= 0 && ed.selected < int(group.size());
        Next();
        {
            Only canRemove(picked, "Select a point in this line.");
            if (Button(picked ? std::format("Remove {}###delpoint", ed.selected + 1) : "Remove###delpoint", "Remove the selected point.")) {
                auto next = points;
                auto& line = next.groups[ed.group];
                if (ed.selected >= 0 && ed.selected < int(line.size())) {
                    line.erase(line.begin() + ed.selected);
                    PointChange(set, std::move(next));
                }
            }
        }
        if (WidthOf("UndoRemove 16Clear line") + Em() * 5.f < width) Next();
        {
            Only hasLine(!points.groups[ed.group].empty(), "This line is empty.");
            if (Button("Clear line", "Remove every point in the selected line. Undo restores it.")) {
                auto next = points;
                next.groups[ed.group].clear();
                PointChange(set, std::move(next));
            }
        }
    }
    Quiet("Drag to rotate. Right-drag to pan. Scroll to zoom.");
    Gap();
    PointSwitch(set);
    Title("Visible parts");
    bool immediate = false;
    for (const auto& row : kFit) {
        if (row.unit != Unit::Toggle) continue;
        if (!EditFitRow(row, fit.v[row.slot], base.v[row.slot], "Global", 0.f, immediate)) continue;
        LeaveHiddenLine(fit);
        Draft(ed.pair.first, ed.pair.second, set);
    }
    if (ResetButton("points", !points.empty(), "Clear all three lines for this combo. Undo restores them.", "Reset points"))
        PointChange(set, {});
    Quiet("Save this combo to keep all points, including hidden ones.");
}

void DrawFit(ImVec2 size, const std::string& cape, const std::string& armour, Setup set) {
    if (!Child("fit", size, 1, 0)) { g.endChild(); return; }
    const auto base = s.editAll ? Setup{} : Look("", "").set;
    const char* reference = s.editAll ? "Default" : "Global";
    const float width = Width();
    if (Lit("Sliders##fit", !s.points.open, "Adjust the whole cloak, collar and cape.") && s.points.open) {
        ClosePoints();
        g.setScroll(0.f);
    }
    g.sameLine(0.f, 1.f);
    if (PointButton(Marked("Points", !set.fit.points.empty()) + "###fitpoints")) {
        g.setScroll(0.f);
        g.endChild();
        return;
    }
    if (!s.points.open) {
        NextIfFits("My fittings      ");
        if (ListButton("My fittings", "fittings")) g.openPopup("fittings", 0);
        Tip("Keep or load sliders and visible parts. Points and placement stay with this combo.");
        MyFittings(cape, armour, set);
    }
    NextIfFits("Close");
    if (Button("Close##fit", "Reopen Manual fit under Physics.")) {
        s.fitOpen = false;
        if (s.points.open) ClosePoints();
    }
    if (s.points.open) {
        PointFields(set, base.fit);
        g.endChild();
        return;
    }
    PointSwitch(set);

    const bool placed = set.tuckUnder != base.tuckUnder;
    int shoulder = int(set.tuckUnder);
    const auto over = Marked(kShoulderNames[0], placed && !shoulder);
    const auto under = Marked(kShoulderNames[1], placed && shoulder);
    const char* names[] = {over.c_str(), under.c_str()};
    if (Segments("placement", names, kShoulderTips, shoulder)) {
        set.tuckUnder = shoulder != 0;
        Draft(cape, armour, set);
    }
    NextIfFits("Reset");
    if (ResetButton("placement", placed, std::format("{}  {}", reference, kShoulderNames[base.tuckUnder]))) {
        set.tuckUnder = base.tuckUnder;
        Draft(cape, armour, set);
    }
    if (set.tuckUnder) Quiet("Show collar keeps cloth around the neck.");
    Colored(kNote, s.editAll ? "* Differs from default" : "* Differs from Global");
    Tip(s.editAll ? "Reset restores the original values." : "Reset copies the current Global value, including unsaved Global edits.");

    const auto whole = Marked(kParts[0], PartChanged(Part::Whole, set.fit, base.fit));
    const auto collar = Marked(kParts[1], PartChanged(Part::Collar, set.fit, base.fit));
    const auto cloth = Marked(kParts[2], PartChanged(Part::Cape, set.fit, base.fit));
    const char* tabs[] = {whole.c_str(), collar.c_str(), cloth.c_str()};
    const bool switched = Segments("fitpart", tabs, kPartTips, s.fitTab);
    if (!set.fit.showCollar() && !set.fit.showCape()) Colored(kNote, "Both parts are hidden.");
    const auto part = Part(s.fitTab);
    const bool inlineReset = WidthOf("Reset sectionReset all") + Em() * 3.5f < width;
    ImVec2 room;
    g.available(&room);
    const float footer = (RowHeight() + Em() * .5f) * (inlineReset ? 1.f : 2.f);
    if (Child("fitFields", {0.f, std::max(2.f * RowHeight(), room.y - footer)}, 0, 0)) {
        if (switched) g.setScroll(0.f);
        FitFields(cape, armour, set, base.fit, reference);
    }
    g.endChild();

    if (ResetButton("part", PartChanged(part, set.fit, base.fit),
                    std::format("Restore {} values in {}.", reference, kParts[s.fitTab]), "Reset section")) {
        ResetPart(part, set.fit, base.fit);
        Draft(cape, armour, set);
    }
    if (inlineReset) Next();
    if (ResetButton("fit", placed || set.fit != base.fit,
                    std::format("Restore {} values for placement and all three sections. Clear this combo's points.", reference), "Reset all")) {
        set.tuckUnder = base.tuckUnder;
        if (!set.fit.points.empty()) PointChange(set, {});
        set.fit = base.fit;
        Draft(cape, armour, set);
    }
    g.endChild();
}

bool SameLook(const dc::SimParams& a, const dc::SimParams& b) {
    const auto eq = [](float x, float y) { return std::fabs(x - y) < 1e-3f; };
    return eq(a.gravity, b.gravity) && eq(a.bendStiffness, b.bendStiffness) && eq(a.stretchStiffness, b.stretchStiffness) &&
           eq(a.damping, b.damping) && eq(a.inertia, b.inertia) && eq(a.restFollow, b.restFollow) &&
           eq(a.windResponse, b.windResponse) && eq(a.moveWind, b.moveWind) && eq(a.gustStrength, b.gustStrength) &&
           eq(a.gustFreq, b.gustFreq);
}

void ResetSetupLook(Setup& set) {
    const Setup d{};
    ApplyPreset(Preset::Default, set.sim);
    set.sim.furWeight = d.sim.furWeight;
    set.sim.buoyancy = d.sim.buoyancy;
    set.sim.wetStick = d.sim.wetStick;
    set.sim.wetWeight = d.sim.wetWeight;
    set.sim.wetStiffen = d.sim.wetStiffen;
    set.sim.wetWindDrag = d.sim.wetWindDrag;
    set.wetLook = d.wetLook;
    set.wetDarken = d.wetDarken;
    set.wetGlossBoost = d.wetGlossBoost;
}

void ResetSetupFit(Setup& set) {
    const Setup d{};
    set.bodyShell = d.bodyShell;
    set.useSingleWeightFits = d.useSingleWeightFits;
    set.closeCapeHoles = d.closeCapeHoles;
    set.meshSubdivide = d.meshSubdivide;
    set.gearClearanceOffset = d.gearClearanceOffset;
    auto& p = set.sim;
    const auto& q = d.sim;
    p.faceContacts = q.faceContacts;
    p.bodyMargin = q.bodyMargin;
    p.limbMargin = q.limbMargin;
    p.steadyShoulders = q.steadyShoulders;
    p.shoulderClampHeight = q.shoulderClampHeight;
    p.avoidShoulderSpikes = q.avoidShoulderSpikes;
    p.outerGearSandwich = q.outerGearSandwich;
    p.gearMargin = q.gearMargin;
    p.gearFriction = q.gearFriction;
    p.gearMaxOffset = q.gearMaxOffset;
    p.hideCapeAtNeck = q.hideCapeAtNeck;
}

void DrawSetupLook(const std::string& cape, const std::string& armour, Setup& set) {
    auto& p = set.sim;
    bool edited = false;
    bool instant = false;
    auto dCheck = [&](const char* label, bool& v, std::string_view tip) {
        if (g_hide) return false;
        const bool hit = g.checkbox(label, &v);
        Tip(tip);
        if (hit) { edited = true; instant = true; }
        return hit;
    };
    auto dSlide = [&](const char* label, float& v, float lo, float hi, const char* fmt, std::string_view tip, float scale = 1.0f) {
        if (g_hide) return;
        Label(label, tip);
        float shown = v * scale;
        if (g.slider((std::string("##sl") + label).c_str(), &shown, lo * scale, hi * scale, fmt, kSliderClamp) && std::isfinite(shown)) {
            v = std::clamp(shown / scale, lo, hi);
            edited = true;
        }
        Tip(tip);
    };
    auto dPct = [&](const char* label, float& v, float lo, float hi, std::string_view tip) { dSlide(label, v, lo, hi, "%.0f%%", tip, 100.0f); };

    Only on(s.edit.enabled, kNeedsOn);
    Title("Fabric");
    constexpr struct { Preset preset; const char* name; const char* tip; } kFabrics[] = {
        {Preset::Default, "Default", "The settings the mod ships with."},
        {Preset::HeavyWool, "Heavy wool", "Hangs heavy and firm, calm in the wind."},
        {Preset::ImperialLinen, "Linen", "Medium weight, medium wind."},
        {Preset::FlowingSilk, "Silk", "Light and soft, flutters a lot."},
    };
    int fabric = -1;
    for (int i = 0; i < 4; ++i) {
        auto q = p;
        ApplyPreset(kFabrics[i].preset, q);
        if (fabric < 0 && SameLook(p, q)) fabric = i;
        if (i) NextIfFits(kFabrics[i].name);
        if (Lit(std::string(kFabrics[i].name) + "##fab", fabric == i, kFabrics[i].tip)) {
            ApplyPreset(kFabrics[i].preset, p);
            edited = true;
            instant = true;
        }
    }
    Quiet(fabric < 0 ? "Custom mix. Picking a fabric replaces weight, swing and wind below."
                     : "Picking a fabric sets weight, swing and wind below.");

    Title("Weight and swing");
    dPct("Weight", p.gravity, 0.2f, 2.5f, "Low: floats. High: hangs down and falls fast. 100% is normal gravity.");
    dPct("Stiffness", p.bendStiffness, 0.0f, 0.9f, "0% folds like silk, 35% like linen, 70% like thick wool. Fur and layered capes keep at least 25%.");
    dPct("Swing", p.inertia, 0.0f, 1.0f, "How far the cape swings when you start, stop, jump or turn. 0%: it hardly swings.");
    dSlide("How fast the swing calms", p.damping, 0.4f, 10.0f, "%.1f", "Low: the cape swings on for a while. High: it calms down fast. Fur and layered capes keep at least 1.6.");
    dPct("Extra weight of fur cloaks", p.furWeight, 0.0f, 1.0f, "0%: fur and pelt cloaks move like a cape. 100%: much heavier.");

    Title("Wind");
    dPct("Weather wind", p.windResponse, 0.0f, 4.0f, "How strongly the wind of the weather moves the cape. 0%: not at all.");
    dPct("Wind from running and riding", p.moveWind, 0.0f, 2.0f, "How far the cape lifts behind you when you move fast.");
    dPct("Flutter", p.gustStrength, 0.0f, 2.5f, "Ripples and gusts running down the cape.");

    Title("Rain and water (experimental)");
    if (s.editAll) {
        Check("Capes get wet", s.edit.wetness, "Global timer. Rain and water soak cloaks until they dry.");
        Only wet(s.edit.wetness, "Needs \"Capes get wet\".");
        Slide("Time to soak in rain", s.edit.rainSoakTime, 5.0f, 300.0f, "%.0f s", "Global. In heavy rain, from dry to soaked.");
        Slide("Time to dry", s.edit.dryTime, 10.0f, 600.0f, "%.0f s", "Global. Out of the rain. Faster near a fire.");
    }
    {
        Only wet(s.edit.wetness, "Needs \"Capes get wet\" (in GLOBAL).");
        dPct("Clings to the body", p.wetStick, 0.0f, 1.0f, "How closely a soaked cape lies on the back and legs.");
        dCheck("Wet capes look darker", set.wetLook, "A soaked cape is drawn darker and glossier.");
        Only look(set.wetLook, "Needs \"Wet capes look darker\".");
        dPct("How much darker", set.wetDarken, 0.0f, 0.7f, "When soaked.");
        dSlide("Wet gloss boost", set.wetGlossBoost, 1.0f, 4.0f, "%.2fx", "Specular sheen boost when soaked.");
    }
    if (g.header ? g.header("Fine tuning##setup", 0) : (Title("Fine tuning"), true)) {
        dPct("Pull back to its own shape", p.restFollow, 0.0f, 0.3f, "0%: free cloth. Higher: the cape returns to the shape of its mesh.");
        dSlide("Speed of the flutter", p.gustFreq, 0.5f, 6.0f, "%.1f per second", "Ripples per second.");
        dPct("Floats in water", p.buoyancy, 0.0f, 1.5f, "0%: sinks. 100% and more: rises when you swim.");
        Only wet(s.edit.wetness, "Needs \"Capes get wet\" (in GLOBAL).");
        dPct("Heavier when wet", p.wetWeight, 0.0f, 1.5f, "Added weight of a soaked cape.");
        dPct("Stiffer when wet", p.wetStiffen, 0.0f, 1.0f, "Added stiffness of a soaked cape.");
        dSlide("Calmer in wind when wet", p.wetWindDrag, 0.0f, 5.0f, "%.1f", "0: catches wind as when dry. 5: hardly moves in the wind.");
    }
    Gap();
    if (Button("Reset look & motion##setup", "Resets Look & motion settings for this setup to defaults.")) {
        ResetSetupLook(set);
        if (s.editAll) {
            const Config d{};
            s.edit.wetness = d.wetness;
            s.edit.rainSoakTime = d.rainSoakTime;
            s.edit.dryTime = d.dryTime;
            Changed();
        }
        edited = true;
        instant = true;
    }
    if (edited) Draft(cape, armour, set, instant);
}

void DrawSetupFit(const std::string& cape, const std::string& armour, Setup& set) {
    auto& p = set.sim;
    bool edited = false;
    bool instant = false;
    auto dCheck = [&](const char* label, bool& v, std::string_view tip) {
        if (g_hide) return false;
        const bool hit = g.checkbox(label, &v);
        Tip(tip);
        if (hit) { edited = true; instant = true; }
        return hit;
    };
    auto dSlide = [&](const char* label, float& v, float lo, float hi, const char* fmt, std::string_view tip, float scale = 1.0f) {
        if (g_hide) return;
        Label(label, tip);
        float shown = v * scale;
        if (g.slider((std::string("##sf") + label).c_str(), &shown, lo * scale, hi * scale, fmt, kSliderClamp) && std::isfinite(shown)) {
            v = std::clamp(shown / scale, lo, hi);
            edited = true;
        }
        Tip(tip);
    };
    auto dGauge = [&](const char* label, float& v, float lo, float hi, std::string_view tip) { dSlide(label, v, lo, hi, "%.1f cm", tip, kCm); };
    auto dPct = [&](const char* label, float& v, float lo, float hi, std::string_view tip) { dSlide(label, v, lo, hi, "%.0f%%", tip, 100.0f); };

    Only on(s.edit.enabled, kNeedsOn);
    Title("Armour and body (experimental)");
    dCheck("Follow the shape of the armour", set.bodyShell, "The cape lies on the armour you wear. Off: it only keeps clear of a plain body shape.");
    dGauge("Gap to body and armour", p.bodyMargin, 0.0f, 4.0f, "Raise it if armour pokes through the cape. Too much makes the cape stand off.");
    dGauge("Gap to arms and legs", p.limbMargin, 0.0f, 4.0f, "Raise it if arms or legs poke through the cape.");
    dCheck("Check armour and belt edges", p.faceContacts, "Also keeps edges and spikes from passing between two points of the cape.");
    dCheck("Use fits made for one body weight", set.useSingleWeightFits, "Fits made in Blender for one body weight only. Off: those capes are fitted automatically.");

    Title("Shoulders");
    dCheck("Steady shoulders", p.steadyShoulders, "Keeps wind and swing off the collar and shoulders.");
    {
        Only steady(p.steadyShoulders, "Needs \"Steady shoulders\".");
        dGauge("The cape moves up to", p.shoulderClampHeight, dc::kClampMin, dc::kClampMax,
               "Height on the upper back. Higher: more of the cape moves.");
    }
    {
        Only edges(p.faceContacts, "Needs \"Check armour and belt edges\".");
        dCheck("Avoid shoulder spikes", p.avoidShoulderSpikes, "Draws the cape towards the neck on a side with spikes.");
    }

    Title("Back gear (experimental)");
    dCheck("Keep the cape under them", p.outerGearSandwich, "Presses the cape down under whatever you carry on your back.");
    {
        Only gear(p.outerGearSandwich, "Needs \"Keep the cape under them\".");
        dGauge("Gap under them", p.gearMargin, 0.0f, 3.0f, "Space between the cape and what lies on it.");
        dPct("Grip under them", p.gearFriction, 0.0f, 1.0f, "How firmly the cape is held where something presses on it.");
        dCheck("Move them outwards if there is no room", set.gearClearanceOffset, "Makes room for the cape between bulky armour and what you carry.");
        Only move(set.gearClearanceOffset, "Needs \"Move them outwards if there is no room\".");
        dGauge("Move them at most", p.gearMaxOffset, 0.0f, 16.0f, "Quivers on bulky armour need about 11 cm.");
    }

    Title("What still clips");
    {
        Only shape(set.bodyShell, kNeedsShape);
        dCheck("Hide the cape inside neck and head", p.hideCapeAtNeck, "Parts of the cape are not drawn while they are inside the neck or head. Not used for a collar with inner points.");
    }
    dCheck("Close holes in capes", set.closeCapeHoles, "Joins split seams and fills small holes. Leave off for capes torn on purpose.");
    {
        g.alignText();
        Quiet("Mesh detail");
        g.sameLine(0.0f, Em() * 0.6f);
        int subdiv = std::clamp(set.meshSubdivide, 0, 3);
        if (Segments("subdivfit", kSubdivNames, kSubdivTips, subdiv)) {
            set.meshSubdivide = subdiv;
            edited = true;
            instant = true;
        }
    }
    Gap();
    if (Button("Reset fitting & clipping##setup", "Resets Fitting & clipping settings for this setup to defaults.")) {
        ResetSetupFit(set);
        edited = true;
        instant = true;
    }
    if (edited) Draft(cape, armour, set, instant);
}

void DrawSetup(ImVec2 size, const std::string& selectedCape, const std::string& selectedArmour) {
    if (Child("setup", size, 1, 0)) {
        const auto cape = s.editAll ? std::string{} : selectedCape;
        const auto armour = s.editAll ? std::string{} : selectedArmour;
        g.alignText();
        if (s.editAll) {
            Colored(s.edit.forceGlobal ? ImVec4{0.91f, 0.71f, 0.30f, 1} : ImVec4{1, 1, 1, 1},
                    s.edit.forceGlobal ? "GLOBAL settings (forced)" : "GLOBAL settings");
        } else if (s.cape) {
            const auto name = s.cape->name + (s.armour ? " on " + s.armour->name : std::string{});
            const float reserved = cape.empty() ? 0.f : WidthOf("Override for this cape") + RowHeight() + 24.f;
            const float space = std::max(Em() * 3.f, Width() - reserved);
            if (WidthOf(name) > space) {
                ImVec2 at;
                g.pos(&at);
                g.dummy({space, RowHeight()});
                Write(at, space, RowHeight(), kWhite, name);
                Tip(name);
            } else Text(name);
            if (!cape.empty()) {
                Next();
                OverrideToggle(cape, armour, "override");
            }
            if (s.edit.forceGlobal && !s.editAll) {
                Colored({0.91f, 0.71f, 0.30f, 1}, "Force global is on — in-game uses GLOBAL settings.");
                if (Button("Edit GLOBAL##fg", "Switch to GLOBAL settings.")) s.editAll = true;
                NextIfFits("Turn off Force global");
                if (Button("Turn off Force global##fg", "Use per-cape and per-combo settings in-game.")) {
                    s.edit.forceGlobal = false;
                    Changed(true);
                    ++s.rev;
                }
            }
        } else {
            Quiet("Pick a cape or GLOBAL on the left.");
        }
        const auto n = Look(cape, armour);
        if (!s.editAll && !s.cape) Quiet("Pick a cape to change its settings.");
        else if (!s.editAll && cape.empty()) Wrapped(kMadeInPlay);
        else if (!s.editAll && Inactive(cape, armour)) {
            StateOf(n);
            const auto& set = n.set;
            Text(std::string("Mode  ") + kModeShort[int(set.mode)]);
            if (set.mode == CapeMode::Full) Text(std::string("Shoulders  ") + kShoulderNames[set.tuckUnder]);
            if (set.mode != CapeMode::Off) {
                Text(std::string("Hide armour  ") + kHideNames[int(set.hide)]);
                Text(std::string("Cape clipping  ") + kHideCapeNames[set.hideCape]);
                Text(std::string(kHideCollar) + (set.hideCollar ? "  On" : "  Off"));
            }
            Quiet("Turn on the override to restore and edit its settings.");
            if (Button("Forget override", "Remove the inactive settings for this selection.")) Forget(cape, armour);
        } else {
            constexpr const char* kSubTabs[3] = {"Physics & hiding", "Look & motion", "Fitting & clipping"};
            constexpr const char* kSubTips[3] = {
                "Set the physics and shoulder fit. Hide clipping on the armour, cape or collar.",
                "Fabric weight, swing, wind, flutter, water and wetness.",
                "Armour shape, steady shoulders, back gear and clipping.",
            };
            const bool switched = Segments("setuptab", kSubTabs, kSubTips, s.setupTab);
            const float actions = WidthOf("Savefor any cape on this armour      Apply as globalLoad      ReloadForgetWear itExport")
                                + 8.f * std::max(24.f, RowHeight()) + 56.f;
            const float rows = !s.editAll && Width() < actions ? 2.f : 1.f;
            const float footerH = Em() + 4.f + (RowHeight() + 4.f) * rows;
            ImVec2 avail;
            g.available(&avail);
            const float bodyH = std::max(RowHeight() * 2.0f, avail.y - footerH);
            auto set = n.set;
            if (Child("setup_body", {0.0f, bodyH}, 1, 0)) {
                if (switched) g.setScroll(0.f);
                if (s.setupTab == 0) {
                    const float column = std::max(Em() * 7.f, WidthOf("Cape clipping") + Em() * .65f);
                    const auto label = [&](const char* text) { g.alignText(); Quiet(text); g.sameLine(column, -1.0f); };
                    int mode = int(set.mode), hide = int(set.hide);
                    label("Physics");
                    if (Segments("mode", kModeShort, kModeTips, mode)) {
                        set.mode = CapeMode(mode);
                        if (set.mode == CapeMode::Full) s.fitOpen = true;
                        Draft(cape, armour, set);
                    }
                    if (set.mode == CapeMode::Full) {
                        label("Manual fit");
                        if (Lit(s.fitOpen ? "Close fitting" : "Open fitting", s.fitOpen,
                                "Choose shoulder placement and adjust the whole cloak, collar or cape.")) s.fitOpen = !s.fitOpen;
                        Next();
                        Quiet(kShoulderNames[set.tuckUnder]);
                    } else {
                        if (Button("Open fitting", "Switch to Move and fit and open the fitting controls.")) {
                            set.mode = CapeMode::Full;
                            s.fitOpen = true;
                            Draft(cape, armour, set);
                        }
                        Next();
                        Quiet("Switches to Move and fit.");
                        if (set.fit.any() || set.tuckUnder) Quiet("Fitting settings are inactive.");
                    }
                    if (set.mode != CapeMode::Off) {
                        label("Hide armour");
                        if (Segments("hide", kHideNames, kHideTips, hide)) { set.hide = HideMode(hide); Draft(cape, armour, set); }
                        label("Cape clipping");
                        int hideCape = int(set.hideCape);
                        if (Segments("hidecape", kHideCapeNames, kHideCapeTips, hideCape)) { set.hideCape = hideCape != 0; Draft(cape, armour, set); }
                        {
                            Only shape(set.bodyShell, kNeedsShape);
                            if (column + WidthOf("OffTo collar") + WidthOf(kHideCollar) + RowHeight() * 4 < Width()) Next();
                            if (g.checkbox(kHideCollar, &set.hideCollar)) Draft(cape, armour, set);
                            Tip(kHideCollarTip);
                        }
                        if (set.hideCape) Quiet(kHideCapeTips[1]);
                        else if (Tucked(set)) Quiet("Tuck under still hides shoulder patches.");
                        label("Mesh detail");
                        int subdiv = std::clamp(set.meshSubdivide, 0, 3);
                        if (Segments("subdiv", kSubdivNames, kSubdivTips, subdiv)) { set.meshSubdivide = subdiv; Draft(cape, armour, set); }
                        bool closeHoles = set.closeCapeHoles;
                        if (g.checkbox("Close holes in capes##phys", &closeHoles)) {
                            set.closeCapeHoles = closeHoles;
                            Draft(cape, armour, set);
                        }
                        Tip("Joins split seams and fills small holes. Leave off for capes torn on purpose.");
                    }
                } else if (s.setupTab == 1) {
                    DrawSetupLook(cape, armour, set);
                } else {
                    DrawSetupFit(cape, armour, set);
                }
            }
            g.endChild();

            if (!s.note.empty()) Colored(kGood, s.note);
            else if (!s.wearNote.empty()) Colored(kGood, s.wearNote);
            else if (s.editAll && !n.draft) Quiet("Global settings. Active overrides take priority unless Force global is on.");
            else StateOf(n);

            const auto narrow = Narrowest(armour);
            const bool withPoints = !s.editAll && !n.set.fit.points.empty();
            if (withPoints) s.scope = Level::Combo;
            {
                const bool can = n.draft || (!s.editAll && (s.scope != narrow || n.from != narrow));
                Only on(can, "Nothing to save.");
                if (Lit(s.editAll ? "Save global##pair" : "Save##pair", can)) {
                    Keep(cape, armour, s.editAll ? Level::All : s.scope);
                    if (!s.editAll) s.scope = narrow;
                }
            }
            if (!s.editAll) {
                NextIfFits(std::string("for ") + kLevels[int(s.scope)] + "      ");
                if (withPoints) {
                    g.alignText();
                    Text("for this combo");
                    Tip("Points belong to this cape and armour. Reset points to save a broader setup.");
                } else if (ListButton(std::string("for ") + kLevels[int(s.scope)], "scope")) g.openPopup("scope", 0);
            }
            if (!s.editAll && !withPoints && Popup("scope")) {
                Quiet("Save these settings for");
                for (const auto level : {Level::Combo, Level::Cape, Level::Armour, Level::All}) {
                    if (armour.empty() && (level == Level::Combo || level == Level::Armour)) continue;
                    std::string text = kLevels[int(level)];
                    text[0] = char(text[0] - ('a' - 'A'));
                    if (g.selectable((text + "##scope" + std::to_string(int(level))).c_str(), level == s.scope, 0, {})) { s.scope = level; s.note.clear(); }
                }
                g.endPopup();
            }
            if (!s.editAll) {
                NextIfFits("Apply as global");
                if (Button("Apply as global", "Copies these settings to Global. Points stay with this combo.")) {
                    s.edit.all = n.set;
                    s.edit.all.fit.points = {};
                    SyncGlobal(s.edit);
                    s.drafts.erase(Pair{});
                    Changed(true);
                    ++s.rev;
                    s.note = withPoints ? "Copied settings to Global. Points stayed with this combo." : "Applied setup as Global settings.";
                }
            }
            NextIfFits("Load      ");
            if (ListButton("Load", "load")) g.openPopup("load", 0);
            if (Popup("load")) {
                Quiet("Load the settings of");
                Quiet("Points stay with the selected combo.");
                const auto line = [&](const std::string& name, const Setup& from, int id) {
                    const auto text = std::format("{}  ({}{}{}{}{}{})##load{}", name, kModeShort[int(from.mode)],
                                                  Tucked(from) ? ", tuck under" : "",
                                                  from.mode != CapeMode::Off ? ", hide armour " + Lower(kHideNames[int(from.hide)]) : "",
                                                  from.mode != CapeMode::Off && from.hideCape ? ", cape clipping to collar" : "",
                                                  from.mode != CapeMode::Off && from.hideCollar ? ", hide collar clipping" : "",
                                                  from.mode == CapeMode::Full && from.fit.any() ? ", manual fit" : "", id);
                    if (g.selectable(text.c_str(), false, 0, {})) {
                        auto copy = from;
                        copy.fit.points = n.set.fit.points;
                        Draft(cape, armour, copy);
                    }
                };
                line("GLOBAL", s.edit.all, -1);
                for (int i = 0; i < int(s.edit.combos.size()); ++i) {
                    const auto& entry = s.edit.combos[i];
                    line(entry.enabled ? ComboName(entry) : "[Inactive] " + ComboName(entry), entry.set, i);
                }
                g.endPopup();
            }
            NextIfFits("Reload");
            {
                Only on(n.draft, "Nothing was changed.");
                if (Button("Reload", "Back to the last saved setting.")) {
                    s.drafts.erase({cape, armour});
                    s.points.undo.clear();
                    s.points.selected = s.points.button = -1;
                    s.changed = true;
                    ++s.rev;
                    s.note = "Back to the last saved setting.";
                }
            }
            if (!s.editAll) {
                NextIfFits("Forget");
                Only on(n.from != Level::All, "Nothing of its own is saved for it.");
                if (Button("Forget", std::string("Removes the setting for ") + kLevels[int(n.from)] + ".")) {
                    Forget(cape, armour);
                    s.points.undo.clear();
                    s.points.selected = s.points.button = -1;
                }
            }
            if (s.cape && s.armour) {
                NextIfFits("Wear it");
                bool worn = s.worn.hasArmour ? RowOf(*s.armour, s.worn.armour) : !s.armour->id;
                worn &= std::any_of(s.worn.capes.begin(), s.worn.capes.end(), [](const auto& c) { return RowOf(*s.cape, c.item) && c.builtIn == s.cape->builtIn; });
                Only on(!worn && !s.wearing && s.worn.inGame, worn ? "You wear it." : nullptr);
                if (Button("Wear it", "Puts both on. What you do not have is added to your inventory.")) {
                    s.wearing = s.game.wear && s.game.wear(s.cape->builtIn ? 0 : s.cape->id, s.armour->id);
                    s.wearNote = s.wearing ? "Putting it on..." : "The game is not ready. Try again in a moment.";
                    s.note.clear();
                }
            }
            NextIfFits("Export");
            if (Button("Export", "Saves setups to a shareable .ini in Data\\SKSE\\Plugins\\DynamicCloaks\\.")) {
                std::string raw = s.editAll ? "Global"
                                            : (s.cape ? (s.armour && !armour.empty() ? s.cape->name + " on " + s.armour->name : s.cape->name)
                                                      : "Preset");
                const auto stem = PresetFileName(raw);
                std::snprintf(s.exportName, sizeof(s.exportName), "%s", stem.empty() ? "Preset" : stem.c_str());
                g.openPopup("export_preset", 0);
            }
            if (Popup("export_preset")) {
                Quiet("File name (in SKSE/Plugins/DynamicCloaks/)");
                g.nextWidth(Em() * 16.0f);
                Input("##exportname", "Preset name", s.exportName, sizeof(s.exportName));
                Gap();
                const auto writeOut = [&](const std::vector<Combo>& combos, const std::vector<NamedFitting>& fittings) {
                    std::string stem = PresetFileName(s.exportName);
                    if (stem.empty()) stem = "Preset";
                    const auto path = PresetsDir() / (stem + ".ini");
                    if (ExportPreset(path, combos, fittings))
                        s.note = "Exported to SKSE/Plugins/DynamicCloaks/" + stem + ".ini";
                    else
                        s.note = "Could not write preset file.";
                    g.closePopup();
                };
                if (!s.editAll) {
                    if (Button("Export this setup")) {
                        auto keys = KeysOf(s.scope, cape, armour);
                        if (s.scope == Level::All) keys = {cape, armour};
                        writeOut({{keys.first, keys.second, n.set, true, false}}, {});
                    }
                    Next();
                }
                std::vector<Combo> myCombos;
                std::vector<NamedFitting> myFittings;
                for (const auto& e : s.edit.combos)
                    if (!e.fromPreset) myCombos.push_back(e);
                for (const auto& nf : s.edit.fittings)
                    if (!nf.fromPreset) myFittings.push_back(nf);
                {
                    Only has(!myCombos.empty() || !myFittings.empty(), "No custom setups or fittings saved yet.");
                    if (Button("Export all my setups")) writeOut(myCombos, myFittings);
                }
                Next();
                if (Button("Cancel##export")) g.closePopup();
                g.endPopup();
            }
        }
    }
    g.endChild();
}

void DrawWorn() {
    const auto& w = s.worn;
    const char* say = !s.edit.enabled ? "Dynamic Cloaks is switched off. Capes use their own physics." : !w.known ? "Looking at what you wear..."
                      : !w.inGame ? "Load a game first." : !s.stats.canDraw ? "Capes cannot be moved in this game setup."
                      : w.capes.empty() ? "You are not wearing a cape." : !s.edit.player ? "Your own cape is switched off on the NPCs & performance page." : nullptr;
    g.alignText();
    if (say) { Quiet(say); return; }
    const auto armour = w.hasArmour ? w.armour.key : std::string{};
    const auto shown = WithDrafts();
    int i = 0;
    for (const auto& c : w.capes) {
        const auto n = Look(c.item.key, armour);
        g.alignText();
        Quiet(i ? "And" : "Wearing now");
        Next();
        const auto name = CapeName(c) + (c.builtIn ? "" : " on " + (w.hasArmour ? w.armour.name : std::string("no armour")));
        if (WidthOf(name) > Width() * .55f) {
            ImVec2 at;
            g.pos(&at);
            const float space = Width() * .55f;
            g.dummy({space, RowHeight()});
            Write(at, space, RowHeight(), kWhite, name);
            Tip(name);
        } else Text(name);
        const auto status = StatusOf(c, w, shown, s.stats, Frozen());
        if (c.item.key.empty()) {
            Next();
            Quiet(kMadeInPlay);
        } else {
            Next();
            StateOf(n);
            NextIfFits("Show it");
            if (Button(std::format("Show it##{}", i))) {
                s.editAll = false;
                s.armourList = false;
                s.capes.query[0] = s.armours.query[0] = 0;
                s.onlySet = false;
                PickArmour(w.hasArmour ? w.armour : BareSkin());
                auto item = c.item;
                item.builtIn = c.builtIn;
                item.name = CapeName(c);
                PickCape(item);
                s.capes.reveal = s.armours.reveal = true;
                ++s.rev;
            }
        }
        if (status.tone != Tone::Good) {
            if (s.compact) {
                NextIfFits(status.line);
                Colored(status.tone == Tone::Bad ? kBad : kNote, status.line);
                Tip(status.detail);
            } else Show(status);
        }
        ++i;
    }
}

void DrawCapes() {
    ExperimentalNotice();
    AskWorn();
    if (s.compact || s.worn.capes.size() > 1) {
        const float rows = s.worn.capes.size() > 1 ? 2.f : 1.f;
        if (Child("worn", {0.f, (RowHeight() + 4.f) * rows}, 0, 0)) DrawWorn();
        g.endChild();
    } else DrawWorn();
    {
        g.alignText();
        if (g.checkbox("Force global##topforce", &s.edit.forceGlobal)) {
            if (s.edit.forceGlobal) s.editAll = true;
            Changed(true);
            ++s.rev;
        }
        Tip("Overrides all per-cape and per-combo settings with Global at runtime without erasing saved overrides.");
        Next();
        PointButton("Fit with points##top");
        Next();
        if (Button("Apply global to all##topapply", "Overwrites and clears all saved per-cape and per-combo overrides with Global settings.")) {
            g.openPopup("apply_all_confirm", 0);
        }
        if (Popup("apply_all_confirm")) {
            Wrapped("Overwrite and clear all saved per-cape and per-combo overrides with Global settings?");
            Gap();
            if (Button("Apply##confirmall")) {
                if (const auto it = s.drafts.find(Pair{}); it != s.drafts.end()) s.edit.all = it->second;
                SyncGlobal(s.edit);
                s.edit.combos.clear();
                s.drafts.clear();
                Changed(true);
                ++s.rev;
                s.note = "Applied Global settings to all capes.";
                g.closePopup();
            }
            Next();
            if (Button("Cancel##confirmall")) g.closePopup();
            g.endPopup();
        }
        if (s.edit.forceGlobal) {
            Next();
            Colored({0.91f, 0.71f, 0.30f, 1}, "Force global active — overrides paused.");
        }
    }
    Gap();
    if (s.saveFailed) SaveNote();
    if (!s.cape && s.editAll) s.cape = PreviewCapeItem();
    if (!s.armour) s.armour = BareSkin();
    ImVec2 at, room;
    g.pos(&at);
    g.available(&room);
    room.y = std::max(std::floor(room.y), RowHeight() * 16.f);
    const float gap = std::ceil(Em() * .3f), left = std::floor(room.x * .31f);
    if (s.compact) {
        if (Lit("Capes##studio-list", !s.armourList)) s.armourList = false;
        g.sameLine(0.f, 1.f);
        if (Lit("Armour##studio-list", s.armourList)) s.armourList = true;
        ImVec2 listAt;
        g.pos(&listAt);
        DrawList(s.armourList, {left, room.y - (listAt.y - at.y)});
    } else DrawList(false, {left, room.y});
    const auto cape = s.editAll ? std::string{} : KeyOf(s.cape);
    const auto armour = s.editAll ? std::string{} : KeyOf(s.armour);
    auto n = Look(cape, armour);
    const bool canFit = n.set.mode == CapeMode::Full && (s.editAll || (!cape.empty() && !Inactive(cape, armour)));
    const bool fitting = s.fitOpen && canFit;
    const float right = s.compact ? (fitting ? std::min(Em() * 22.5f, std::floor(room.x * .29f)) : 0.f) : std::floor(room.x * .18f);
    const float middle = room.x - left - gap - (right ? right + gap : 0.f);
    const float fit = fitting ? (s.compact ? right : std::min(Em() * 22.5f, middle * .48f)) : 0.f;
    const float setup = s.setupTab == 0 ? std::min(room.y * .48f, RowHeight() * 10 + Em() * 4.5f) : room.y * .62f;
    const float view = room.y - setup - gap;
    PointPair(cape, armour);
    if (s.points.open && (!fit || s.editAll || s.edit.forceGlobal || PointRequirement())) ClosePoints();
    if (s.points.open) LeaveHiddenLine(n.set.fit);
    g.setPos({at.x + left + gap, at.y});
    DrawView({middle - (fit && !s.compact ? fit + gap : 0), view}, n.set);
    if (fit) {
        g.setPos({at.x + room.x - (s.compact ? fit : right + gap + fit), at.y});
        DrawFit({fit, s.compact ? room.y : view}, cape, armour, n.set);
    }
    g.setPos({at.x + left + gap, at.y + view + gap});
    DrawSetup({middle, setup}, KeyOf(s.cape), KeyOf(s.armour));
    if (!s.compact) {
        g.setPos({at.x + room.x - right, at.y});
        DrawList(true, {right, room.y});
    }
    if (s.dragging && !g.anyActive()) {
        s.dragging = false;
        s.changed = true;
    }
}

void DrawPlain() {
    const PageFont pageFont;
    Config& c = s.edit;
    ExperimentalNotice();
    AskWorn();
    if (g.wide) {
        if (Lit("Open Cape Studio", true)) s.window = true;
    } else {
        Colored(kNote, "The list of capes and the preview need a newer SKSE Menu Framework. Here you can set all capes at once.");
    }
    Check("Dynamic Cloaks on", c.enabled, kOffTip);
    const auto& w = s.worn;
    if (!w.known) Quiet("Looking at what you wear...");
    else if (!w.inGame) Quiet("Load a game first.");
    else if (!s.stats.canDraw) Show({Tone::Bad, "Capes cannot be moved in this game setup", "Reason: " + s.stats.renderStatus});
    else if (w.capes.empty()) Quiet("You are not wearing a cape.");
    else if (c.enabled && c.player) for (const auto& cape : w.capes) Show(StatusOf(cape, w, WithDrafts(), s.stats, Frozen()));
    if (g.wide) return;
    Only on(c.enabled, kNeedsOn);
    Title("GLOBAL");
    Check("Force global", c.forceGlobal, "Overrides all per-cape and per-combo settings with Global at runtime without erasing saved overrides.");
    std::vector<Option> modes, hides;
    for (int i = 0; i < 3; ++i) { modes.push_back({kModeShort[i], kModeTips[i]}); hides.push_back({kHideNames[i], kHideTips[i]}); }
    int mode = int(c.all.mode), hide = int(c.all.hide);
    if (Choose("all", modes, mode)) { c.all.mode = CapeMode(mode); SyncGlobal(c); Changed(true); }
    Quiet(kModeTips[mode]);
    if (c.all.mode == CapeMode::Full) {
        Title("Fitting (experimental)");
        const Setup base{};
        Colored(kNote, "* Differs from default");
        int shoulder = int(c.all.tuckUnder);
        const bool placed = c.all.tuckUnder != base.tuckUnder;
        if (Choose("shoulder", {{Marked(kShoulderNames[0], placed && !shoulder), kShoulderTips[0]},
                                {Marked(kShoulderNames[1], placed && shoulder), kShoulderTips[1]}}, shoulder)) {
            c.all.tuckUnder = shoulder != 0;
            SyncGlobal(c);
            Changed(true);
        }
        if (ResetButton("placement", placed, "Restore the original shoulder placement.", "Reset placement")) {
            c.all.tuckUnder = base.tuckUnder;
            SyncGlobal(c);
            Changed(true);
        }
        if (!c.all.fit.showCollar() && !c.all.fit.showCape()) Colored(kNote, "Both parts are hidden.");
        std::vector<Option> parts;
        for (int i = 0; i < int(std::size(kParts)); ++i)
            parts.push_back({Marked(kParts[i], PartChanged(Part(i), c.all.fit, base.fit)), kPartTips[i]});
        Choose("fitpart", parts, s.fitTab);
        const auto part = Part(s.fitTab);
        bool advanced = false;
        for (const auto& row : kFit) {
            if (row.part != part) continue;
            if (row.advanced && !advanced) { Title("Advanced"); advanced = true; }
            if (row.heading) Title(row.heading);
            const auto& k = Fit::kValues[row.slot];
            auto& value = c.all.fit.v[row.slot];
            const bool changed = value != k.def;
            const auto label = Marked(row.name, changed);
            if (row.unit == Unit::Toggle) {
                bool checked = value >= .5f;
                if (Check(label.c_str(), checked, row.tip)) value = checked ? 1.f : 0.f;
            } else if (row.unit == Unit::Percent) Slide(label.c_str(), value, k.min, k.max, "%.0f%%", row.tip, 100.f, k.key);
            else Slide(label.c_str(), value, k.min, k.max, "%.1f cm", row.tip, kCm, k.key);
            if (ResetButton(k.key, changed, FitValueText(row, k.def))) {
                value = k.def;
                Changed();
            }
        }
        if (ResetButton("part", PartChanged(part, c.all.fit, base.fit), "Restore the original values for this section.", "Reset section")) {
            ResetPart(part, c.all.fit, base.fit);
            Changed();
        }
        if (ResetButton("fit", placed || c.all.fit != base.fit, "Restore all fitting values and placement.", "Reset all")) {
            c.all.tuckUnder = base.tuckUnder;
            c.all.fit = base.fit;
            SyncGlobal(c);
            Changed(true);
        }
    }
    if (c.all.mode != CapeMode::Off) {
        Title("Hide armour (experimental)");
        if (Choose("hide", hides, hide)) { c.all.hide = HideMode(hide); SyncGlobal(c); Changed(true); }
        Title("Cape clipping (experimental)");
        int hideCape = int(c.all.hideCape);
        if (Choose("hidecape", {{kHideCapeNames[0], kHideCapeTips[0]}, {kHideCapeNames[1], kHideCapeTips[1]}}, hideCape)) {
            c.all.hideCape = hideCape != 0;
            SyncGlobal(c);
            Changed(true);
        }
        Quiet(kHideCapeTips[hideCape]);
        {
            Only shape(c.all.bodyShell, kNeedsShape);
            Check(kHideCollar, c.all.hideCollar, kHideCollarTip);
        }
        Title("Mesh detail");
        int subdiv = std::clamp(c.all.meshSubdivide, 0, 3);
        if (Choose("subdiv", {{kSubdivNames[0], kSubdivTips[0]}, {kSubdivNames[1], kSubdivTips[1]},
                              {kSubdivNames[2], kSubdivTips[2]}, {kSubdivNames[3], kSubdivTips[3]}}, subdiv)) {
            c.all.meshSubdivide = subdiv;
            SyncGlobal(c);
            Changed(true);
        }
    }
    Title("Look & motion (Global)");
    Percent("Weight", c.all.sim.gravity, 0.2f, 2.5f, "Global gravity scale.");
    Percent("Stiffness", c.all.sim.bendStiffness, 0.0f, 0.9f, "Global bend stiffness.");
    Percent("Swing", c.all.sim.inertia, 0.0f, 1.0f, "Global inertia.");
    Slide("How fast the swing calms", c.all.sim.damping, 0.4f, 10.0f, "%.1f", "Global damping.");
    Check("Follow the shape of the armour", c.all.bodyShell, "Global TorsoShell collision.");
    Check("Steady shoulders", c.all.sim.steadyShoulders, "Global steady shoulders.");
    Check("Close holes in capes", c.all.closeCapeHoles, "Joins split seams and fills small holes. Leave off for capes torn on purpose.");
    SyncGlobal(c);
    SaveNote();
}

void DrawTop() {
    constexpr const char* kTabs[] = {"Cape Studio", "NPCs & performance", "Advanced"};
    s.tab = std::clamp(s.tab, 0, 2);
    g.alignText();
    Text("Dynamic Cloaks");
    g.sameLine(0.0f, Em());
    for (int i = 0; i < 3; ++i) {
        if (i) Next();
        if (Lit(std::string(kTabs[i]) + "##tab", s.tab == i)) s.tab = i;
    }
    const float w = Width();
    g.sameLine(w - WidthOf("Close") - WidthOf("On") - RowHeight() * 2.1f, -1.0f);
    Check("On##master", s.edit.enabled, kOffTip);
    Next();
    if (Button("Close##window", "Back to the list of mods.")) s.window = false;
}

void PageCapes() {
    int tab = 0;
    {
        std::lock_guard lk(g_mx);
        SaveIfDue();
        if (!s.window || !g.wide) { DrawPlain(); return; }
        Quiet("Dynamic Cloaks has a window of its own.");

        ImVec2 at, size;
        const auto* view = static_cast<const char*>(g.viewport());
        std::memcpy(&at, view + 8, sizeof(at));
        std::memcpy(&size, view + 16, sizeof(size));

        g.nextPos(at, 0, {});
        g.nextSize(size, 0);
        g.backAlpha(0.96f);
        if (!g.begin("Dynamic Cloaks##capes", nullptr, 1 | 2 | 4 | 32 | 256)) { g.end(); return; }
        g.fontScale(1.0f);
        s.textSize = std::max(18.f, std::round(std::min(size.x / 100.f, Em() * 1.15f)));
        FitTextSize(s.textSize);
        s.compact = size.x < Em() * 94.f || size.y < RowHeight() * 27.f;
        DrawTop();
        Gap();
        tab = s.window ? s.tab : 0;
        if (tab == 0) DrawCapes();
        else { s.wheelReady = false; s.points.button = -1; }
    }
    if (tab > 0) {
        if (Child(tab == 1 ? "npcs" : "advanced", ImVec2{}, 1, 0)) kPages[tab].render();
        g.endChild();
    }
    g.end();
}

void ResetNpcs(Config& c, const Config& d) {
    c.player = d.player;
    c.npcs = d.npcs;
    c.pausePlayerFirstPerson = d.pausePlayerFirstPerson;
    c.pauseNPCFirstPerson = d.pauseNPCFirstPerson;
    c.maxNPCs = d.maxNPCs;
    c.npcDistance = d.npcDistance;
    c.npcFullRate = d.npcFullRate;
    c.pauseOffscreenNPCs = d.pauseOffscreenNPCs;
}

void PageNpcs() {
    std::lock_guard lk(g_mx);
    const PageFont pageFont;
    Begin();
    Config& c = s.edit;
    Only on(c.enabled, kNeedsOn);

    Title("Whose capes the mod moves");
    Check("Mine", c.player, "Off: your own cape uses its own physics.");
    Check("NPCs'", c.npcs, "Off: NPCs' capes use their own physics.");
    Title("Pause physics in first person");
    {
        Only player(c.player, "Enable your cape first.");
        Check("My cape", c.pausePlayerFirstPerson, "Pause your cape physics until you switch back to third person.");
    }
    {
        Only npcs(c.npcs, "Enable NPC capes first.");
        Check("NPC capes", c.pauseNPCFirstPerson, "Pause NPC cape physics until you switch back to third person.");
    }
    {
        Only npcs(c.npcs, "Needs \"NPCs'\".");
        Title("NPCs (experimental)");
        Count("NPCs at once, at most", c.maxNPCs, 0, 32, "The nearest ones are used. Fewer is faster.");
        Slide("Up to this distance", c.npcDistance, 300.0f, 3500.0f, "%.0f m", "Capes of NPCs further away use their own physics.", kCm / 100.0f);
        Count("NPCs at full smoothness", c.npcFullRate, 0, 16, "The nearest NPCs' capes move every frame, the others every second frame. Fewer is faster.");
        Check("Pause capes out of view", c.pauseOffscreenNPCs, "Capes of NPCs you cannot see keep their shape until you look at them.");
    }

    Title("Cost now");
    Text(std::format("{:.2f} ms of each frame, {} capes on {} people", s.stats.mainMs, s.stats.cloaks, s.stats.actors));
    Tip("At 60 fps a frame has 16.7 ms.");
    if (Frozen()) Quiet("The game is paused. These are the last numbers.");
    ResetRow(4, &ResetNpcs);
}

void ResetAdvanced(Config& c, const Config& d) {
    c.takeOverSMP = d.takeOverSMP;
    c.takeOverStatic = d.takeOverStatic;
    c.builtInCapes = d.builtInCapes;
    c.sim.substeps = d.sim.substeps;
    c.sim.iterations = d.sim.iterations;
    c.async = d.async;
    c.npcSolverThread = d.npcSolverThread;
    c.playerSolverThread = d.playerSolverThread;
    c.asyncAttach = d.asyncAttach;
    c.liveNormals = d.liveNormals;
    c.motionVectors = d.motionVectors;
    c.loadGuard = d.loadGuard;
    c.oneCloakAtATime = d.oneCloakAtATime;
    c.preview = d.preview;
}

void PageAdvanced() {
    std::lock_guard lk(g_mx);
    const PageFont pageFont;
    Begin();
    Config& c = s.edit;
    {
        Only on(c.enabled, kNeedsOn);
        Title("Kinds of capes the mod moves");
        Check("Capes with their own physics (SMP)", c.takeOverSMP, "Off: they stay with FSMP.");
        Check("Capes without physics", c.takeOverStatic, "Off: they stay stiff.");
        Check("Capes that are part of an armour", c.builtInCapes, "For example the Imperial officer's.");
        Quiet("Always moved, by name: " + (c.includeItemsRaw.empty() ? std::string("none") : c.includeItemsRaw));
        Tip("Parts of item names, set with sIncludeItems in DynamicCloaks.ini.");
        std::string gone;
        for (const auto& word : c.excludeItems) {
            if (g.alignText) g.alignText();
            Text(std::format("Never moved: names with \"{}\"", word));
            Tip("sExcludeItems in DynamicCloaks.ini.");
            Next();
            if (Button("Remove##name" + word, "Takes it off the list.")) gone = word;
        }
        if (!gone.empty()) {
            RemoveExcludedName(c, gone);
            Changed(true);
            AskLists();
        }
        Check("One cape at a time", c.oneCloakAtATime,
              "Putting on a cape takes off a fur cloak on the shoulders, and the other way round. Both stay in your inventory. "
              "Only for you, not for NPCs.");

        Title("Accuracy");
        Count("Steps per frame, at most", c.sim.substeps, 6, 16,
              std::format("Below {} fps capes move in slow motion. More steps lower that limit and cost more time.",
                          int(std::ceil(300.0f / float(std::max(c.sim.substeps, 1))))));
        Count("Passes per step", c.sim.iterations, 1, 4, "More: less stretching and clipping, more time.");

        Title("Threads");
        Check("Calculate in the background", c.async, "Off: everything runs on the game's main thread.");
        {
            Only async(c.async, "Needs \"Calculate in the background\".");
            Check("NPCs' capes in the background", c.npcSolverThread, "Shown one frame later. Off: on the game's main thread.");
            Check("My cape in the background", c.playerSolverThread, "Takes the cost off the game's main thread, but my cape is shown one frame later.");
        }
        Check("Prepare new capes in the background", c.asyncAttach, "Off: putting on a cape can stutter.");

        Title("Picture (experimental)");
        Check("Shade folds as they move", c.liveNormals, "Off: light on the cape does not follow its folds. Faster.");
        Check("Preview in this menu", c.preview, "The moving picture on the Capes page. Off: the page opens faster.");
        Check("Motion vectors", c.motionVectors, "For TAA, DLSS and frame generation. Off: they show the cape a frame behind.");
    }

    Title("Game crash");
    Check("Stop a crash when people load", c.loadGuard,
          "The game can crash when someone loads in gear with bones their skeleton lacks, for example SMP capes without XP32 Maximum Skeleton. Works for all gear. Takes effect after a restart.");

    Title("State");
    const auto& v = s.stats;
    if (Frozen()) Quiet("The game is paused. These are the last numbers.");
    Text(std::format("People: {}   Capes: {}   Paused out of view: {}", v.actors, v.cloaks, v.paused));
    Text(std::format("Main thread: {:.2f} ms   Cloth: {:.2f} ms", v.mainMs, v.stepMs));
    Text(std::format("Armour shape: {}   Things on the back: {}   Points under them: {}", v.shellState, v.playerOuterGear, v.playerSandwiched));
    Text(std::format("Wind: {:.0f}   Wet: {:.0f}%   Open sky: {:.0f}%   Fire: {:.0f}%", v.windSpeed, v.playerWetness * 100.0f,
                     v.skyExposure * 100.0f, v.fireHeat * 100.0f));
    Wrapped("Drawing: " + (v.renderStatus.empty() ? std::string("not started") : v.renderStatus));
    Wrapped("Motion vectors: " + (s.game.motionVectors ? s.game.motionVectors() : std::string("not known")));

    Wrapped("Crash guard: " + (s.game.loadGuard ? s.game.loadGuard() : std::string("not known")));

    Title("Settings file");
    Wrapped("Data\\SKSE\\Plugins\\DynamicCloaks.ini");
    if (Button("Read the file again", "After you changed it outside the game.")) {
        Config fresh;
        const bool found = LoadConfig(fresh);
        if (found) {
            s.edit = std::move(fresh);
            s.drafts.clear();
            ++s.rev;
            Changed();
            s.unsaved = false;
            s.savedOnce = s.saveFailed = false;
        }
        s.fileNote = found ? "Read." : "The file was not found. Nothing changed.";
    }
    if (!s.fileNote.empty()) {
        Next();
        Text(s.fileNote);
    }
    ResetRow(5, &ResetAdvanced);
}

}

const Page kPages[3] = {
    {"Dynamic Cloaks/Cape Studio", &PageCapes},
    {"Dynamic Cloaks/NPCs & performance", &PageNpcs},
    {"Dynamic Cloaks/Advanced", &PageAdvanced},
};

bool LoadApi(FindExport find) {
    const auto get = [&](auto& fn, const char* name) {
        fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(find(name));
        return fn != nullptr;
    };
    g = Api{};
    get(g.sliderInt, "igSliderInt");
    get(g.radio, "igRadioButton_Bool");
    get(g.input, "igInputTextWithHint");
    get(g.textWrapped, "igTextWrapped");
    get(g.tooltip, "igSetTooltip");
    get(g.hovered, "igIsItemHovered");
    get(g.beginDisabled, "igBeginDisabled");
    get(g.endDisabled, "igEndDisabled");
    get(g.header, "igCollapsingHeader_TreeNodeFlags");
    get(g.pushColor, "igPushStyleColor_Vec4");
    get(g.popColor, "igPopStyleColor");
    get(g.nextWidth, "igSetNextItemWidth");
    get(g.alignText, "igAlignTextToFramePadding");
    get(g.spacing, "igSpacing");
    get(g.available, "igGetContentRegionAvail");
    get(g.textSize, "igCalcTextSize");
    get(g.itemMax, "igGetItemRectMax");
    get(g.frameHeight, "igGetFrameHeight");
    get(g.mousePos, "igGetMousePos");
    get(g.itemClicked, "igIsItemClicked");
    get(g.mouseDown, "igIsMouseDown_Nil");
    get(g.mouseReleased, "igIsMouseReleased_Nil");
    get(g.line, "ImDrawList_AddLine");
    get(g.disc, "ImDrawList_AddCircleFilled");
    bool wide = true;
    const auto need = [&](auto& fn, const char* name) { wide &= get(fn, name); };
    need(g.begin, "igBegin");
    need(g.end, "igEnd");
    need(g.nextPos, "igSetNextWindowPos");
    need(g.nextSize, "igSetNextWindowSize");
    need(g.backAlpha, "igSetNextWindowBgAlpha");
    need(g.fontScale, "igSetWindowFontScale");
    need(g.fontSize, "igGetFontSize");
    need(g.viewport, "igGetMainViewport");
    need(g.beginChild, "igBeginChild_Str");
    need(g.endChild, "igEndChild");
    need(g.setScroll, "igSetScrollY_Float");
    need(g.scroll, "igGetScrollY");
    need(g.draw, "igGetWindowDrawList");
    need(g.image, "ImDrawList_AddImage");
    need(g.drawText, "ImDrawList_AddText_Vec2");
    need(g.fill, "ImDrawList_AddRectFilled");
    need(g.outline, "ImDrawList_AddRect");
    need(g.triangle, "ImDrawList_AddTriangleFilled");
    need(g.clip, "ImDrawList_PushClipRect");
    need(g.unclip, "ImDrawList_PopClipRect");
    need(g.area, "igInvisibleButton");
    need(g.active, "igIsItemActive");
    need(g.anyActive, "igIsAnyItemActive");
    need(g.dragDelta, "igGetMouseDragDelta");
    need(g.dragReset, "igResetMouseDragDelta");
    need(g.openPopup, "igOpenPopup_Str");
    need(g.beginPopup, "igBeginPopup");
    need(g.endPopup, "igEndPopup");
    need(g.closePopup, "igCloseCurrentPopup");
    need(g.number, "igInputFloat");
    need(g.doubleClick, "igIsMouseDoubleClicked_Nil");
    need(g.selectable, "igSelectable_Bool");
    need(g.dummy, "igDummy");
    need(g.setPos, "igSetCursorScreenPos");
    need(g.pos, "igGetCursorScreenPos");
    const char* (*colorName)(int) = nullptr;
    need(colorName, "igGetStyleColorName");
    g.wide = wide && g.input && g.hovered && g.tooltip && g.available && g.textSize && g.frameHeight && g.pushColor && g.popColor &&
             g.nextWidth && g.alignText && g.beginDisabled && g.endDisabled && g.textWrapped;
    if (g.wide) {
        for (int i = 0; i < 40; ++i) {
            const std::string_view name = colorName(i);
            if (name == "Button") g.button_ = i;
            else if (name == "ButtonHovered") g.buttonHot = i;
            else if (name == "ButtonActive") g.buttonDown = i;
            else if (name == "TextDisabled") g.hint = i;
            else if (name == "Unknown") break;
        }
        g.wide = g.button_ >= 0 && g.buttonHot >= 0 && g.buttonDown >= 0;
    }
    bool ok = get(g.slider, "igSliderFloat");
    ok &= get(g.checkbox, "igCheckbox");
    ok &= get(g.button, "igButton");
    ok &= get(g.text, "igTextUnformatted");
    ok &= get(g.separatorText, "igSeparatorText");
    ok &= get(g.sameLine, "igSameLine");
    return ok;
}

void Init(const Config& cfg, const Game& game) {
    std::lock_guard lk(g_mx);
    s.edit = cfg;
    s.game = game;
    s.drafts.clear();
    ++s.rev;
}

void UseRules(const Config& cfg) {
    std::lock_guard lk(g_mx);
    s.edit = cfg;
    ++s.rev;
    Save();
}

Config Edited() {
    std::lock_guard lk(g_mx);
    return WithDrafts();
}

void SetWorn(Worn worn) {
    std::lock_guard lk(g_mx);
    for (const auto& c : worn.capes)
        if (!c.item.key.empty()) s.seen[c.item.key] = c.item.name;
    if (worn.hasArmour && !worn.armour.key.empty()) s.seen[worn.armour.key] = worn.armour.name;
    std::vector<Item> builtIn;
    for (const auto& c : worn.capes) {
        if (!c.builtIn) continue;
        auto item = c.item;
        item.builtIn = true;
        item.name = CapeName(c);
        builtIn.push_back(std::move(item));
    }
    if (builtIn.size() != s.builtIn.size() || (!builtIn.empty() && builtIn[0].id != s.builtIn[0].id)) {
        s.builtIn = std::move(builtIn);
        ++s.rev;
    }
    s.worn = std::move(worn);
    s.worn.known = true;
    s.readingWorn = false;
    if (!s.picked) PickWorn();
}

void SetLists(Lists lists, std::string problem) {
    std::lock_guard lk(g_mx);
    s.lists = std::move(lists);
    s.byKey.clear();
    for (const bool variant : {false, true})
        for (const auto* list : {&s.lists.capes, &s.lists.armours})
            for (const auto& item : *list)
                if (item.variant == variant) s.byKey.emplace(item.key, &item);
    ++s.rev;
    s.listsNote = std::move(problem);
    s.readingLists = false;
}

void SetWearResult(std::string text) {
    std::lock_guard lk(g_mx);
    s.wearNote = std::move(text);
    s.note.clear();
    s.wearing = false;
    s.wornAsked = {};
}

void SetStats(const LiveStats& stats) {
    std::lock_guard lk(g_mx);
    s.stats = stats;
}

bool Poll(Config& out) {
    std::lock_guard lk(g_mx);
    s.lastTick = Clock::now();
    SaveIfDue();
    if (!s.changed) return false;
    out = WithDrafts();
    s.changed = false;
    return true;
}

void Closed() {
    std::lock_guard lk(g_mx);
    if (s.points.open) ClosePoints();
    s.window = false;
    s.wheelReady = false;
    s.held = -1;
    if (s.unsaved) Save();
    if (s.dragging) s.changed = true;
    s.dragging = false;
    if (!s.shown.empty()) preview::Close();
    s.shown.clear();
}

}
