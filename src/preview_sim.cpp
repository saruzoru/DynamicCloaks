// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "preview_sim.h"
#include "fur_shell.h"
#include "mesh_subdivide.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace dc::preview {
namespace {
using Clock = std::chrono::steady_clock;
float Since(Clock::time_point t) { return std::chrono::duration<float, std::milli>(Clock::now() - t).count(); }

constexpr float kStep = 1.0f / 60.0f;
constexpr int kSettle = 48;
constexpr int kTouch = 6;
constexpr int kAgain = 1;
constexpr float kRunSpeed = 370.0f;

void Put(std::vector<float>& out, const V3& p, const V3& n, float u, float v) {
    out.insert(out.end(), {p.x, p.y, p.z, u, n.x, n.y, n.z, v});
}

V3 Position(const cut::Buffer& b, std::size_t i) {
    V3 p;
    std::memcpy(&p, b.bytes.data() + i * b.layout.stride, sizeof(p));
    return p;
}

void PutArmour(std::vector<float>& out, const cut::Buffer& b, std::size_t i, const M34& place, const V3& spare, const V3* pelvis = nullptr) {
    const auto* p = b.bytes.data() + i * b.layout.stride;
    V3 n = spare;
    if (b.layout.normal != cut::Layout::kNo) {
        const auto* q = p + b.layout.normal;
        n = place.vec({q[0] / 127.5f - 1.0f, q[1] / 127.5f - 1.0f, q[2] / 127.5f - 1.0f});
    }
    float u = 0, v = 0;
    if (b.layout.uv != cut::Layout::kNo) {
        std::uint16_t h[2];
        std::memcpy(h, p + b.layout.uv, 4);
        u = cut::fromHalf(h[0]);
        v = cut::fromHalf(h[1]);
    }
    V3 at = place.point(Position(b, i));
    if (pelvis) {
        const V3 p = at - *pelvis;
        const float scale = std::clamp(-pelvis->z, 25.f, 55.f);
        if (p.y > .13f * scale) {
            const float edge = std::max(std::abs(p.x), std::abs(p.z + .18f * scale) * .55f);
            const float w = std::clamp((.27f * scale - edge) / (.1f * scale), 0.f, 1.f);
            at.y -= (p.y - .13f * scale) * w;
            n = n * (1.f - w) + V3{0, w, 0};
        }
    }
    Put(out, finite(at) ? at : V3{}, unitOr(n, {0, -1, 0}), u, v);
}
}

void Stage::options(const Options& o) {
    opt_ = o;
    if (opt_.mode != 0) {
        opt_.fit = {};
        opt_.tuckUnder = false;
        opt_.params.hideCapeAtNeck = false;
    } else {
        opt_.fit.clean();
        opt_.fit.resolvePoints();
        if (opt_.fit.drawsNeck()) opt_.params.hideCapeAtNeck = false;
    }
}

bool Stage::prepareCut() {
    if (opt_.placing || cutTried_ || !armour_ || !armour_->surface || opt_.mode == 2 ||
        !(opt_.mark || (opt_.shell && (opt_.hide || opt_.hideCape || opt_.hideCollar || opt_.tuckUnder)))) return false;
    cutTried_ = true;
    const auto& points = armour_->surface->points;
    if (std::none_of(points.begin(), points.end(), [](const auto& p) { return p.shape != 0; })) return false;
    auto& d = armour_->draw;
    d.surface = armour_->surface;
    d.mats = armour_->mats;
    for (auto& p : d.pieces) p.fixed.clear();
    cutReady_ = d.build();
    return cutReady_;
}

bool Stage::load(const Figure& figure, std::shared_ptr<const Cape> cape, std::shared_ptr<Armour> armour, const Options& o, std::string& why) {
    figure_ = figure;
    cape_ = std::move(cape);
    armour_ = std::move(armour);
    options(o);
    time_ = travel_ = pace_ = 0;
    staples_.clear();
    if (!cape_ || cape_->shapes.empty()) { why = "it has no cloth"; return false; }
    M34 back{};
    if (!invertAffine(cape_->refAlign, back)) { why = "its place on the back is not known"; return false; }
    ref_ = figure_.bind[3].mul(back);
    in_ = {};
    in_.armour = armour_ ? armour_->surface : nullptr;
    in_.shell = armour_ ? armour_->shell : nullptr;
    in_.hasShell = in_.shell != nullptr;
    in_.bindAlign = cape_->refAlign;
    in_.hasBindAlign = in_.hasRoot = true;
    in_.manualFit = cape_->sculpted;
    in_.tuckSides = cape_->tuckSides;
    cutTried_ = cutReady_ = false;
    prepareCut();
    still();
    return rebuild(why);
}

bool Stage::set(const Options& o, std::string& why) {
    const auto old = opt_;
    options(o);
    if (prepareCut()) still();
    if (cutReady_ && (old.hide != opt_.hide || old.mark != opt_.mark)) armour_->draw.cutter = {};
    auto fit = old.fit;
    fit.points.groups = opt_.fit.points.groups;
    const bool other = !mesh_ || old.placing != opt_.placing || fit != opt_.fit || old.mode != opt_.mode || old.shell != opt_.shell ||
                       old.tuckUnder != opt_.tuckUnder || old.hideCape != opt_.hideCape || old.hideCollar != opt_.hideCollar ||
                       old.meshSubdivide != opt_.meshSubdivide ||
                       old.params.shoulderClampHeight != opt_.params.shoulderClampHeight;
    if (other) return rebuild(why);
    if (old.fit != opt_.fit) return rebuild(why, opt_.placing);
    if (opt_.placing && opt_.mode != 2) left_ = kSettle;
    return true;
}

void Stage::still() {
    auto s = std::make_shared<Still>();
    base_.clear();
    M34 toRef{};
    if (armour_ && invertAffine(ref_, toRef)) {
        s->looks = armour_->looks;
        const auto& d = armour_->draw;
        const V3 pelvis = toRef.point(figure_.bind[0].trans());
        std::vector<bool> body(d.buffers.size());
        for (std::size_t i = 0; i < d.pieces.size(); ++i)
            if (i < armour_->look.size() && armour_->look[i] < s->looks.size() && s->looks[armour_->look[i]].mannequin)
                body[d.pieces[i].buffer] = true;
        for (std::size_t b = 0; b < d.buffers.size(); ++b) {
            const auto& u = d.buffers[b];
            const std::size_t n = cutReady_ ? u.tailAt : u.source;
            const auto place = toRef.mul(armour_->place[b]);
            std::vector<V3> spare;
            if (u.layout.normal == cut::Layout::kNo) {
                spare.resize(n);
                for (const auto& p : d.pieces) {
                    if (p.buffer != b) continue;
                    const auto& ids = cutReady_ ? p.whole : p.source;
                    for (std::size_t t = 0; t + 2 < ids.size(); t += 3) {
                        if (ids[t] >= n || ids[t + 1] >= n || ids[t + 2] >= n) continue;
                        const V3 a = place.point(Position(u, ids[t]));
                        const V3 f = cross(place.point(Position(u, ids[t + 1])) - a, place.point(Position(u, ids[t + 2])) - a);
                        for (int k = 0; k < 3; ++k) spare[ids[t + k]] += f;
                    }
                }
            }
            base_.push_back(std::uint32_t(s->verts.size() / 8));
            for (std::size_t i = 0; i < n; ++i) PutArmour(s->verts, u, i, place, spare.empty() ? V3{} : spare[i], body[b] ? &pelvis : nullptr);
        }
        for (std::size_t p = 0; p < d.pieces.size() && p < armour_->look.size(); ++p) {
            const auto& q = d.pieces[p];
            const auto look = armour_->look[p];
            if (look >= s->looks.size() || !s->looks[look].pickable || s->looks[look].mannequin || q.buffer >= base_.size()) continue;
            const auto& ids = cutReady_ ? q.whole : q.source;
            const auto& u = d.buffers[q.buffer];
            const auto n = cutReady_ ? u.tailAt : u.source;
            const auto first = std::uint32_t(s->armourIndices.size());
            for (std::size_t t = 0; t + 2 < ids.size(); t += 3) {
                if (ids[t] >= n || ids[t+1] >= n || ids[t+2] >= n) continue;
                for (int k = 0; k < 3; ++k) s->armourIndices.push_back(base_[q.buffer] + ids[t+k]);
            }
            const auto count = std::uint32_t(s->armourIndices.size()) - first;
            if (count) s->armourBatches.push_back({look, first, count, false});
        }
    }
    const auto first = std::uint32_t(s->looks.size());
    s->looks.insert(s->looks.end(), cape_->looks.begin(), cape_->looks.end());
    (void)first;
    still_ = std::move(s);
}

bool Stage::rebuild(std::string& why, bool goOn) {
    const auto t0 = Clock::now();
    left_ = 0;
    const auto before = goOn ? mesh_ : nullptr;
    SheetSim sheet;
    std::vector<V3> hung, unused;
    if (before && sheetMode_) sheet = std::move(sheet_);
    else if (before) sim_.writeLocal(ref_, 0, opt_.params, hung, unused);
    const bool wasSheet = sheetMode_;
    std::vector<V3> moved;
    if (before) moved = std::move(shape_[0].pos);

    time_=travel_=pace_=0;
    if (cutReady_) armour_->draw.cutter={};
    shape_.clear();
    uv_.clear();
    fit_ = opt_.fit;
    const bool seat = opt_.mode == 0 && opt_.tuckUnder && !fit_.showCollar();
    bool own = opt_.mode == 0 && (fit_.transforms() || seat);
    ArmourFaces faces;
    if (opt_.mode == 0 && armour_ && armour_->surface) faces = armour_->surface->facesFor(cape_->refAlign, opt_.tuckUnder);
    PointWarp warp;
    lines_ = {};
    float hem = 0;
    tuck_.clear();
    if (seat) tuck_.resize(cape_->shapes.size());
    std::vector<float> collarZ;
    const bool split=opt_.fit.hidesPart();
    std::vector<std::vector<float>> heights(split ? cape_->shapes.size() : 0);

    std::vector<std::vector<std::uint32_t>> shellVertices(cape_->shapes.size());
    std::vector<bool> peltLayer(cape_->shapes.size());
    bool peltHide=false;
    if (cape_->fur) {
        const auto& hide=cape_->shapes.front();
        FurMatchContext furContext;
        std::vector<FurLink> shell;
        for (std::size_t ci=1;ci<cape_->shapes.size();++ci) {
            const auto& c=cape_->shapes[ci];
            if (!MatchFurShell(hide.in,c.in,shell,nullptr,&furContext) || shell.empty()) continue;
            auto& links=shellVertices[ci];
            links.reserve(shell.size());
            for (const auto& x:shell) links.push_back(x.primary);
            if (hide.onTorso && c.onTorso && shell.front().winding) {
                peltLayer[ci]=true;
                peltHide=true;
            }
        }
    }
    for (std::size_t ci = 0; ci < cape_->shapes.size(); ++ci) {
        const auto& c = cape_->shapes[ci];
        auto s = c.in;
        auto uv = c.uv;
        const auto& links=shellVertices[ci];
        if (peltLayer[ci]) s.hideVertex=links;
        if (opt_.meshSubdivide > 0 && links.empty() && (ci || !peltHide)) {
            subdivide::SubdividePreviewShape(s, uv, opt_.meshSubdivide, cape_->fur ? 1 : 3, c.skinToRef);
        }
        if (!ci && opt_.hideCollar) {
            collarZ.reserve(s.pos.size());
            for (const auto& p:s.pos) collarZ.push_back(p.z);
        }
        if (split) {
            heights[ci].reserve(s.pos.size());
            for (const auto& p:s.pos) heights[ci].push_back(p.z);
        }
        M34 back{};
        if (!ci && !faces.empty() && (staples_.empty() || stapledAt_ != fit_.collarStart() || stapledUnder_ != opt_.tuckUnder)) {
            stapledAt_ = fit_.collarStart();
            stapledUnder_ = opt_.tuckUnder;
            staples_ = PointWarp::staples(s.pos, stapledAt_, faces);
        }
        if (!ci && own) {
            hem = Fitting::hemZ(s.pos);
            if (fit_.points.enabled) {
                warp.build(fit_.points, s.pos, s.indices, fit_.collarStart(), fit_.showCollar(), fit_.showCape(), &faces);
                if (warp.active()) {
                    warp.fasten(s);
                    for (int g = 0; g < 3; ++g) lines_[g] = warp.line(g);
                    if (warp.edge()) tuck_.clear();
                } else {
                    fit_.points.enabled = false;
                    own = fit_.transforms() || seat;
                }
            }
        }
        if (own && invertAffine(c.skinToRef, back)) {
            if (ci < tuck_.size()) tuck_[ci].reserve(s.pos.size());
            for (std::size_t i = 0; i < s.pos.size(); ++i) {
                V3 to = fit_.points.enabled ? warp.at(s.pos[i]) : fit_.at(s.pos[i], hem);
                if (fit_.points.enabled && i < links.size()) {
                    const V3 hide = cape_->shapes[0].in.pos[links[i]];
                    to = s.pos[i] + (warp.at(hide) - hide);
                }
                if (ci < tuck_.size()) tuck_[ci].push_back(TuckPoint::from(fit_,s.pos[i],to));
                s.skinPos[i] += back.vec(to - s.pos[i]);
                s.pos[i] = to;
            }
            s.normal.clear();
        }
        shape_.push_back(std::move(s));
        uv_.push_back(std::move(uv));
    }
    auto mesh = std::make_shared<ClothMesh>();
    ClothMeshInfo info;
    if (!mesh->build(shape_, info)) { why = info.err; mesh_.reset(); return false; }
    mesh_ = std::move(mesh);
    sheet_ = {};
    sim_ = {};
    sheetMode_ = sheet_.init(mesh_.get());
    if (before && sheetMode_ == wasSheet && moved.size() == shape_[0].pos.size()) {
        for (std::size_t i = 0; i < moved.size(); ++i) moved[i] = shape_[0].pos[i] - moved[i];
        contact_.reshape(moved);
    } else contact_ = {};
    if (!sheetMode_ && !sim_.init(mesh_.get())) { why = "its cloth cannot be moved"; mesh_.reset(); return false; }
    weights_ = shape_[0].skin;
    std::size_t bones = 1;
    for (auto& w : weights_) for (int k = 0; k < 4; ++k) if (w.w[k] > 0) bones = std::max<std::size_t>(bones, w.bone[k] + 1u);
    boneMats_.assign(bones, {});
    const auto& front = shape_[0];
    capeDraw_.clear();
    dynamicCut_=cutReady_ && !opt_.placing && (opt_.hideCape || opt_.hideCollar || opt_.tuckUnder) && opt_.shell && opt_.mode != 2 &&
        capeCut_.build(front.pos,front.indices,std::move(collarZ),opt_.fit.collarStart());
    if (dynamicCut_ || split) {
        capeDraw_.resize(shape_.size());
        linkedDraw_.assign(shape_.size(),false);
        for (size_t i=0;i<shape_.size();++i) {
            auto& shape=shape_[i];
            const auto& links=shellVertices[i];
            const bool linked=!i || !links.empty();
            if (!linked && !split) continue;
            linkedDraw_[i]=linked;
            cut::CapeDraw::Lists ids(1);
            ids[0].assign(shape.indices.begin(),shape.indices.end());
            const auto& primary=linked ? front : shape;
            auto& layer=capeDraw_[i];
            if (!layer.build(cut::Layout{12},std::uint32_t(shape.pos.size()),ids,
                             std::uint32_t(primary.pos.size()),primary.indices,links) ||
                (split && !layer.setParts(heights[linked ? 0 : i],opt_.fit.collarStart(),opt_.fit.showCape(),opt_.fit.showCollar()))) {
                if (split) { why="the cape cannot be split at the collar"; mesh_.reset(); return false; }
                capeDraw_.clear();
                break;
            }
        }
    }
    std::vector<V3> chest;
    if (!front.hood.empty() || !front.cowl.empty())
        for (std::size_t v = 0; v < front.pos.size(); ++v)
            if ((front.hood.empty() || front.hood[v] <= .02f) && (front.cowl.empty() || front.cowl[v] <= .02f)) chest.push_back(front.pos[v]);
    wrapped_ = !sheetMode_ || (!fit_.points.enabled && wrapsChest(chest.empty() ? front.pos : chest));
    buildMs = Since(t0);
    if (opt_.mode == 2) return true;
    if (!sheetMode_) sim_.reset(ref_);
    const auto t1 = Clock::now();
    int steps = kSettle;
    if (before && wasSheet && sheetMode_) {
        sheet_.hang(sheet);
        steps = kAgain;
    } else if (before && !wasSheet && !sheetMode_ && hung.size() == before->restPos.size()) {
        const auto &was = before->shapes[0].verts, &now = mesh_->shapes[0].verts;
        std::vector<V3> off(mesh_->restPos.size());
        for (std::size_t i = 0; i < std::min(was.size(), now.size()); ++i)
            if (was[i].tri == RenderBinding::kDirect && now[i].tri == RenderBinding::kDirect) off[now[i].p0] = hung[was[i].p0] - before->restPos[was[i].p0];
        sim_.hang(ref_, off);
        steps = kAgain;
    }
    for (int i = 0; i < steps; ++i) solve(kStep, i + kTouch >= steps);
    left_ = kSettle - steps;
    settleMs = Since(t1);
    return true;
}

void Stage::step(float dt) {
    if (!mesh_ || opt_.mode == 2) return;
    if (opt_.placing) {
        if (left_ <= 0) return;
        --left_;
        dt = kStep;
    }
    solve(std::clamp(dt, 1.0f / 240.0f, 0.05f));
}

void Stage::solve(float dt, bool touch) {
    time_ += dt;
    pace_ += ((opt_.running ? 1.0f : 0.0f) - pace_) * std::min(1.0f, dt * 5.0f);
    travel_ += pace_ * kRunSpeed * dt;
    M34 move{};
    move.m[1][3] = travel_;
    move.m[2][3] = pace_ * 2.2f * std::fabs(std::sin(time_ * 9.0f));
    in_.rootWorld = M34{};
    in_.rootWorld.m[1][3] = travel_;
    in_.spine2World = move.mul(ref_);
    for (int k = 0; k < TorsoShell::kBones; ++k) in_.shellBones[k] = move.mul(figure_.bind[k]);
    in_.capsules = figure_.limbs;
    for (auto& c : in_.capsules) { c.a = move.point(c.a); c.b = move.point(c.b); }
    if (armour_) {
        in_.armourMats.resize(armour_->mats.size());
        for (std::size_t i = 0; i < armour_->mats.size(); ++i) in_.armourMats[i] = move.mul(armour_->mats[i]);
    }
    const M34 skin = in_.spine2World.mul(cape_->shapes[0].skinToRef);
    for (auto& m : boneMats_) m = skin;
    in_.boneMats = boneMats_.data();
    in_.boneMatCount = std::uint32_t(boneMats_.size());
    in_.simTime = time_;

    in_.windWorld = opt_.placing ? V3{} : V3{26.0f * std::sin(time_ * .7f), -34.0f - 14.0f * std::sin(time_ * 1.1f), 0};

    const bool plain = opt_.mode == 1;
    in_.armour = armour_ && !plain && opt_.shell ? armour_->surface : nullptr;
    in_.shell = armour_ && opt_.shell ? armour_->shell : nullptr;
    in_.hasShell = in_.shell != nullptr;
    const bool covered=opt_.tuckUnder && !fit_.showCollar();
    in_.manualFit = covered || plain || cape_->sculpted || fit_.points.enabled;
    in_.tuckSides = plain ? 0 : covered ? 6u : cape_->tuckSides;
    auto p = opt_.params;
    p.hideClippingArmor = false;
    if (plain) p.avoidShoulderSpikes = false;
    p.shoulderClampHeight = clampHeight(p.shoulderClampHeight + fit_.lineShift());
    if (cape_->fur && p.furWeight > 0) p = HeavierParams(p);

    auto& c = contact_;
    c.tuckUnder = opt_.tuckUnder && !plain;
    const auto* carry = cape_->shapes[0].onTorso ? c.carry(*mesh_, in_, p) : nullptr;
    StepStats st{};
    if (sheetMode_) sheet_.step(dt, in_, p, st, carry);
    else sim_.step(dt, in_, p, st, carry);
    if (!touch) return;
    c.keepDrawn = false;
    const bool neck = p.hideCapeAtNeck && in_.hasShell && cape_->shapes[0].onTorso;
    if ((!p.faceContacts || !in_.armour) && !neck) { c.clear(); return; }
    if (sheetMode_) sheet_.writeLocal(c.pos, c.normal);
    else sim_.writeLocal(in_.spine2World, 0, p, c.pos, c.normal);
    c.rise = sheetMode_ ? sheet_.grid().rise() : 0;
    if (sheetMode_) c.gears = sheet_.grid().gearLocal();
    else c.gears.clear();
    c.tucked = sheetMode_ ? sheet_.tucked() : 0;
    c.farOut = sheetMode_ ? sheet_.grid().farOut() : 0;
    const auto& first = cape_->shapes[0];
    c.fitCollar = false;
    M34 toSkin{};
    if (first.onTorso && invertAffine(first.skinToRef, toSkin)) {
        c.refToSkin = toSkin;
        c.fitCollar = sheetMode_ && !wrapped_ && !fit_.points.enabled && (!in_.manualFit || cape_->refit);
    }
    if (in_.hasShell && first.onTorso) {
        const auto& at = shape_[0].skinPos;
        const MaskPose draw{weights_, (cape_->sculpted && !c.fitCollar) || fit_.points.enabled || wrapped_ ? &at : nullptr, p.faceContacts, neck, false, nullptr, wrapped_, nullptr, nullptr, &at};
        c.solve(*mesh_, in_, p, dt, st, &draw);
    } else c.solve(*mesh_, in_, p, dt, st);
    if (sheetMode_) c.restGear(in_, p, st);
}

void Stage::write(Frame& out) {
    out.still = still_;
    out.points = opt_.fit.points;
    out.lines = lines_;
    out.staples = staples_;
    out.live.clear();
    out.indices.clear();
    out.batches.clear();
    out.cutTriangles = out.throughTriangles = 0;
    out.hasNeckHole = (cape_ && cape_->hasNeckHole) || (mesh_ && mesh_->hasNeckHole);
    if (!mesh_ || !still_) return;
    if (opt_.placing) {
        out.indices = still_->armourIndices;
        out.batches = still_->armourBatches;
    }
    const auto stillCount = std::uint32_t(still_->verts.size() / 8);
    const auto capeLook = std::uint32_t(still_->looks.size() - cape_->looks.size());
    const auto batch = [&](std::uint32_t look, std::uint32_t first, bool red, bool cloth = false) {
        if (out.indices.size() > first) out.batches.push_back({look, first, std::uint32_t(out.indices.size()) - first, red, cloth});
    };

    const bool moves = opt_.mode != 2;
    if (moves) {
        if (contact_.active) { points_ = contact_.pos; normals_ = contact_.normal; }
        else if (sheetMode_) sheet_.writeLocal(points_, normals_);
        else sim_.writeLocal(in_.spine2World, 0, opt_.params, points_, normals_);
    } else {
        points_ = mesh_->restPos;
        normals_.assign(points_.size(), {0, -1, 0});
    }
    const auto& shift = contact_.drawShift;
    const auto& turn = contact_.drawTurn;
    const bool carry = moves && shape_.size() > 1 && !shift.empty() && layers_.build(*mesh_, cape_->shapes[0].skinToRef, shift);
    if (carry && sheetMode_ && !wrapped_ && !fit_.points.enabled && (!cape_->sculpted || cape_->refit)) layers_.addFit(*mesh_, points_);
    drawn_.clear();
    M34 toRef{};
    invertAffine(ref_, toRef);
    bool clipped=false;
    const auto& neck = contact_.neckHits;
    for (std::size_t si = 0; si < shape_.size(); ++si) {
        const auto& s = shape_[si];
        const auto& bind = mesh_->shapes[si].verts;
        const auto& map = cape_->shapes[si].skinToRef;
        const auto& hide=cape_->shapes.front().in.pos;
        const auto& source=cape_->shapes[si].in.pos;
        const bool pelt=moves && si && !hide.empty() && drawn_.size()==hide.size() &&
            s.hideVertex.size()==s.pos.size() && source.size()==s.pos.size() &&
            (source.size()==hide.size() || source.size()==4*hide.size());
        if (!pelt) mesh_->reconstructShape(si, points_, normals_, pos_, nrm_, tan_);
        const std::size_t n = pelt ? s.pos.size() : std::min(pos_.size(), s.pos.size());
        const auto base = stillCount + std::uint32_t(out.live.size() / 8);
        const auto& uv = si < uv_.size() ? uv_[si] : cape_->shapes[si].uv;
        for (std::size_t i = 0; i < n; ++i) {
            V3 at = pelt ? s.pos[i] : pos_[i], nr = pelt ? bind[i].restNormal : nrm_[i];
            const bool pinned = bind[i].freeWeight <= 0;
            if (!moves) { at = s.pos[i]; nr = bind[i].restNormal; }
            else if (pelt) {
                const auto k=s.hideVertex[i];
                if (k<hide.size()) {
                    at=drawn_[k]+(source[i]-hide[k]);
                    const auto* normal=out.live.data()+8*std::size_t(k)+4;
                    const auto copy=i/hide.size();
                    nr=V3{normal[0],normal[1],normal[2]}*((copy==1 || copy==2) ? -1.f : 1.f);
                }
            }
            else if (si == 0) {
                if (pinned && (wrapped_ || fit_.points.enabled) && opt_.mode == 0) at = map.point(s.skinPos[i]);
                if (shift.size() == n) at += map.vec(shift[i]);
                if (pinned) nr = bind[i].restNormal;
                else if (turn.size() == n) nr = turn[i].apply(nr);
            } else if (pinned) {
                at = s.pos[i];
                nr = bind[i].restNormal;
                if (carry) at += layers_.pinned(*mesh_, bind[i]);
            } else if (carry) at += layers_.at(*mesh_, bind[i]);
            if (!pelt && si < tuck_.size() && i < tuck_[si].size()) {
                tuck_[si][i].apply(at);
            }
            if (!finite(at)) at = s.pos[i];
            if (si == 0) drawn_.push_back(at);
            Put(out.live, at, unitOr(nr, {0, -1, 0}), 2 * i + 1 < uv.size() ? uv[2 * i] : 0, 2 * i + 1 < uv.size() ? uv[2 * i + 1] : 0);
        }
        if (!si && !capeDraw_.empty()) {
            if (dynamicCut_) {
                auto& d=armour_->draw;
                const auto& arm=d.pose(armour_->mats,toRef);
                clipped=capeCut_.solve(drawn_,arm,d.mesh.tris,opt_.tuckUnder,armour_->surface->padSides(),opt_.hideCape);
            }
            if (clipped) for (size_t k=0;k<capeDraw_.size();++k) {
                if (linkedDraw_[k] && !capeDraw_[k].frame(&capeCut_,neck)) {
                    clipped=false;
                    if (!opt_.tuckUnder) capeCut_.protect.clear();
                    break;
                }
            }
            if (!clipped && opt_.fit.hidesPart()) {
                for (size_t k=0;k<capeDraw_.size();++k) if (linkedDraw_[k]) capeDraw_[k].frame(nullptr,neck);
            }
        }

        if (!si && !neck.empty()) {
            visible_.clear();
            const auto& ids = clipped ? capeCut_.tris : s.indices;
            for (std::size_t t = 0; t + 2 < ids.size(); t += 3) {
                const auto* v = s.indices.data() + (clipped ? 3 * capeCut_.from[t / 3] : t);
                if (!std::binary_search(neck.begin(), neck.end(), dcp::fits::triangle(v[0], v[1], v[2])))
                    visible_.insert(visible_.end(), ids.data() + t, ids.data() + t + 3);
            }
        }
        const auto first = std::uint32_t(out.indices.size());
        if (!capeDraw_.empty() && ((clipped && linkedDraw_[si]) || capeDraw_[si].split())) {
            const auto& layer=capeDraw_[si];
            for (const auto& x:layer.tail) {
                const auto a=std::size_t(base-stillCount+x.a)*8,b=std::size_t(base-stillCount+x.b)*8;
                for (int j=0;j<8;++j) {
                    const float p=out.live[a+j],q=out.live[b+j];
                    out.live.push_back(p+(q-p)*x.t);
                }
            }
            for (size_t j=0;j<layer.from[0].size()*3;++j) out.indices.push_back(base+layer.draw[0][j]);
        } else for (const auto v : (!si && !neck.empty() ? visible_ : s.indices)) out.indices.push_back(base + v);
        batch(capeLook + cape_->shapes[si].look, first, false, true);
    }

    if (!armour_ || opt_.placing) return;
    auto& d = armour_->draw;
    const auto addPieces = [&](bool whole, bool red) {
        std::vector<std::uint32_t> tail(d.buffers.size(), 0);
        if (!whole) for (std::size_t b = 0; b < d.buffers.size(); ++b) {
            const auto& u = d.buffers[b];
            tail[b] = stillCount + std::uint32_t(out.live.size() / 8);
            const auto place = toRef.mul(armour_->place[b]);
            for (std::size_t i = 0; i < u.used; ++i) PutArmour(out.live, u, u.tailAt + i, place, {0, -1, 0});
        }
        std::uint32_t drawn = 0;
        for (std::size_t p = 0; p < d.pieces.size(); ++p) {
            const auto& q = d.pieces[p];
            if (red && q.fixed.size() == q.source.size()) continue;
            const auto& ids = !cutReady_ ? q.source : whole ? q.whole : q.draw;
            const auto& u = d.buffers[q.buffer];
            const auto first = std::uint32_t(out.indices.size());
            for (std::size_t t = 0; t + 2 < ids.size(); t += 3) {
                if (ids[t] == ids[t + 1] || ids[t] == ids[t + 2]) continue;
                for (int k = 0; k < 3; ++k) {
                    const std::uint32_t v = ids[t + k];
                    out.indices.push_back(cutReady_ && v >= u.tailAt ? tail[q.buffer] + v - u.tailAt : base_[q.buffer] + v);
                }
                ++drawn;
            }
            batch(armour_->look[p], first, red);
        }
        return drawn;
    };
    const bool can = cutReady_ && moves && !drawn_.empty();
    const bool want = can && (opt_.mark || (opt_.hide != 0 && opt_.shell));
    bool cut = false;
    if (want) {
        if (!dynamicCut_ || capeDraw_.empty()) d.pose(armour_->mats,toRef);
        const auto& ids = !neck.empty() ? visible_ : clipped ? capeCut_.tris : shape_[0].indices;
        const bool split=!capeDraw_.empty() && capeDraw_[0].split();
        if (!split || capeDraw_[0].visible(drawn_,visiblePos_,visible_))
            cut = d.trim(split ? visiblePos_ : clipped ? capeCut_.pos : drawn_, split ? visible_ : ids,
                         opt_.hide == 1 ? cut::Hide::Spikes : cut::Hide::All,
                         !dynamicCut_ || capeDraw_.empty() ? nullptr : &capeCut_.protect);
    }
    const auto kept = addPieces(!cut, false);
    if (cut) {
        std::uint32_t all = 0;
        for (const auto& q : d.pieces) for (std::size_t t = 0; t + 2 < q.whole.size(); t += 3) all += q.whole[t] != q.whole[t + 1] && q.whole[t] != q.whole[t + 2];
        out.cutTriangles = all > kept ? all - kept : 1;
        if (opt_.mark) addPieces(true, true);
    }
}

}
