// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"

namespace dc {
struct FrameMotion {
    static constexpr int capacity = 8;
    V3 positions[capacity]{}, turns[capacity]{};
    float times[capacity]{};
    int count = 0;
    bool lagged = true, turnLagged = true;
    V3 velocity{}, turnRate{};

    static V3 turn(const V3 (&now)[3], const V3 (&before)[3]) {
        const V3 axis{dot(now[2], before[1]) - dot(now[1], before[2]),
                      dot(now[0], before[2]) - dot(now[2], before[0]),
                      dot(now[1], before[0]) - dot(now[0], before[1])};
        const float s = len(axis);
        if (!(s > 1e-7f)) return {};
        const float c = dot(now[0], before[0]) + dot(now[1], before[1]) + dot(now[2], before[2]) - 1.0f;
        const float angle = std::atan2(s, c);
        return angle < 3.1f ? axis * (angle / s) : V3{};
    }

    float poseTime() const { return times[lagged && count >= 2 ? 1 : 0]; }

    static V3 limited(V3 v, float limit) {
        const float speed = len(v);
        return speed > limit ? v * (limit / speed) : v;
    }

    void align(bool angular, bool& late) const {
        const int n = count - (angular ? 2 : 1);
        if (n < 3) return;
        float variance[2]{};
        for (int offset = 0; offset < 2; ++offset) {
            V3 samples[capacity], mean{};
            for (int j = 0; j < n; ++j) {
                const int k = j + offset;
                samples[j] = angular ? (turns[j] + turns[j + 1]) / (times[k] + times[k + 1])
                                     : (positions[j] - positions[j + 1]) / times[k];
                mean += samples[j];
            }
            mean *= 1.0f / float(n);
            for (int j = 0; j < n; ++j) variance[offset] += len2(samples[j] - mean);
        }
        if (variance[1] < variance[0] * 0.8f) late = true;
        else if (variance[0] < variance[1] * 0.8f) late = false;
    }

    V3 update(V3 position, V3 rotation, float dt, float turnWindow, float turnSmooth, float maxTurnRate) {
        for (int k = capacity - 1; k > 0; --k) {
            positions[k] = positions[k - 1];
            turns[k] = turns[k - 1];
            times[k] = times[k - 1];
        }
        positions[0] = position;
        turns[0] = rotation;
        times[0] = dt;
        count = std::min(count + 1, capacity);
        if (count < 2) return {};
        align(false, lagged);
        align(true, turnLagged);

        float elapsed = 0.0f;
        int m = 0;
        while (m < count - 1 && elapsed < 0.09f) elapsed += times[m++ + int(lagged)];
        const V3 speed = (position - positions[m]) * (1.0f / elapsed);
        const V3 previous = velocity;
        velocity = count == 2 ? speed : velocity + (speed - velocity) * (1.0f - std::exp(-dt / 0.08f));

        V3 sweep = turns[0];
        float duration = times[int(turnLagged)];
        float span = duration;
        for (int j = 1; j < count - 1 && (j == 1 || span < turnWindow); ++j) {
            const int k = j + int(turnLagged);
            span += times[k];
            if (j > 1) {
                sweep += turns[j - 1];
                duration += times[k - 1];
            }
            sweep += turns[j];
            duration += times[k];
        }
        const V3 target = limited(sweep / duration, maxTurnRate);
        const V3 change = (target - turnRate) * (1.0f - std::exp(-dt / turnSmooth));

        turnRate += limited(change, maxTurnRate * dt / 0.08f);
        return count == 2 ? V3{} : limited(velocity - previous, 1600.0f * dt);
    }
};

}
