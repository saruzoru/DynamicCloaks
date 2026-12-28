// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "cloth_mesh.h"
#include "cloth_sim.h"
#include "rig_sim.h"

#include <algorithm>
#include <cstdint>
#include <emmintrin.h>
#include <vector>

namespace dc {
class SheetSim {
public:
    bool init(const ClothMesh* mesh);
    void reset();

    void hang(const SheetSim& as);

    void step(float dt, const FrameInput& in, const SimParams& p, StepStats& stats, const std::vector<float>* carried = nullptr);

    void resync() {
        grid_.resync();
        std::fill(hHeld_.begin(), hHeld_.end(), std::uint8_t(0));
    }

    void writeLocal(std::vector<V3>& outPos, std::vector<V3>& outNorm) const;

    bool takeCollarDirty() {
        const bool d = collarDirty_;
        collarDirty_ = false;
        return d;
    }

    void collarRest(std::vector<V3>& out) const {
        out.resize(collarOff_.size());
        for (std::size_t i = 0; i < out.size(); ++i) out[i] = mesh_->restPos[i] + collarOff_[i];
    }

    bool livePinned(std::size_t i, const M34& invRef, const M34* boneMats, std::uint32_t boneMatCount, V3& out) const {
        if (!init_ || !mesh_->hasLiveSkin || !boneMats || i >= collarOff_.size() || i >= mesh_->proxySkin.size() ||
            i >= mesh_->restSkinPos.size())
            return false;
        const BoneSkin4& sk = mesh_->proxySkin[i];
        V3 acc{};
        float wSum = 0.0f;
        for (int k = 0; k < 4; ++k) {
            if (sk.w[k] <= 0.0f || sk.bone[k] >= boneMatCount) continue;
            acc += boneMats[sk.bone[k]].point(mesh_->restSkinPos[i]) * sk.w[k];
            wSum += sk.w[k];
        }
        if (!(wSum > 0.01f)) return false;
        const V3 l = invRef.point(acc * (1.0f / wSum)) + collarOff_[i];
        if (!finite(l)) return false;
        out = l;
        return true;
    }

    std::size_t cols() const { return cols_; }
    std::size_t rows() const { return rows_; }
    std::uint32_t collarMoved() const { return collarMoved_; }

    float thickness() const { return thickness_; }

    std::size_t lowPinned() const { return lowPinned_; }

    float tucked() const { return tucked_; }
    float buried() const { return buried_; }
    const RigSim& grid() const { return grid_; }
    const std::vector<V3>& positions() const { return out_; }

private:
    struct Bind {
        std::uint32_t n[16];
        float w[16];
    };

    const ClothMesh* mesh_ = nullptr;
    bool init_ = false;
    RigSim grid_;
    std::size_t lowPinned_ = 0;
    float tucked_ = 0.0f;
    float buried_ = 0.0f;
    std::size_t cols_ = 0, rows_ = 0;
    std::vector<Bind> bind_;
    std::vector<V3> out_, norm_;
    std::vector<V3> push_;
    std::vector<V3> hipPush_;
    std::vector<V3> hpWant_, hpTmp_;
    std::vector<float> hpFloor_;
    std::vector<V3> collarOff_;
    std::vector<std::uint8_t> hint_;
    std::vector<M34> pose_;
    std::vector<V3> node_;
    std::vector<__m128> turn_;
    std::vector<V3> detail_;

    std::vector<V3> hFin_[2], hGear_[2], hArm_[2], hLimb_[2];
    std::vector<std::uint8_t> hHeld_;
    std::vector<std::uint64_t> heldLimbs_;
    std::uint32_t shellId_ = 0;
    float fitMargin_ = -1.f;
    std::uint32_t collarMoved_ = 0;
    bool collarDirty_ = false;
    bool first_ = true;
    float thickness_ = 0.0f;
};

}
