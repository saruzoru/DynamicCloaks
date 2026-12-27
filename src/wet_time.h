// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <algorithm>
#include <cmath>

namespace dc {
struct GameTimeTracker {
    bool initialized = false;
    float lastDays = 0.0f;
    float lastHour = 0.0f;
    double excessGameSec = 0.0;

    void reset() {
        initialized = false;
        lastDays = 0.0f;
        lastHour = 0.0f;
        excessGameSec = 0.0;
    }

    float step(float curDays, float curHour, float timescale, float realDt) {
        if (!std::isfinite(curDays) || !std::isfinite(curHour)) return 0.0f;
        const float ts = (std::isfinite(timescale) && timescale >= 1.0f) ? std::clamp(timescale, 1.0f, 30.0f) : 20.0f;
        if (!initialized) {
            initialized = true;
            lastDays = curDays;
            lastHour = curHour;
            excessGameSec = 0.0;
            return 0.0f;
        }

        const double dDaysSec = (double(curDays) - double(lastDays)) * 86400.0;
        double dHour = double(curHour) - double(lastHour);
        if (dHour < -12.0 && lastHour > 22.0f && curHour < 2.0f) dHour += 24.0;
        const double dHourSec = dHour * 3600.0;
        const double ulpSec = double(std::nextafter(curDays, curDays + 1.0f) - curDays) * 86400.0;
        const double daysThresh = std::max(60.0, ulpSec * 2.0);

        lastDays = curDays;
        lastHour = curHour;

        if (dDaysSec <= -daysThresh) {
            excessGameSec = 0.0;
            return 0.0f;
        }

        const double dGame = (dDaysSec >= daysThresh) ? dDaysSec : dHourSec;
        const double excess = dGame - std::max(double(realDt), 0.0) * double(ts);
        if (excess <= 5.0) {
            excessGameSec = 0.0;
            return 0.0f;
        }

        excessGameSec += excess;
        if (excessGameSec < 30.0) return 0.0f;

        const double skipReal = excessGameSec / double(ts);
        excessGameSec = 0.0;
        return float(std::clamp(skipReal, 0.0, 86400.0));
    }
};

struct WetParams {
    bool enabled = true;
    bool inInterior = false;
    bool raining = false;
    float rainIntensity = 0.0f;
    float skyExposure = 1.0f;
    float rainSoakTime = 45.0f;
    float rainMaxWet = 0.9f;
    float dryTime = 120.0f;
    float heatBoost = 1.0f;
};

inline float stepWetness(float wetness, float frameDt, float skipSec, float underwaterShare, const WetParams& p) {
    if (!p.enabled) return 0.0f;
    const float dt = std::clamp(frameDt, 0.0f, 0.1f) + std::max(skipSec, 0.0f);
    if (underwaterShare > 0.05f) {
        const float target = std::clamp(underwaterShare * 1.4f, 0.0f, 1.0f);
        if (wetness < target) {
            wetness = std::min(target, wetness + dt * 0.55f);
        }
    }
    const float rainRate = (!p.inInterior && p.raining)
                               ? (p.rainIntensity * p.skyExposure / std::max(p.rainSoakTime, 1.0f))
                               : 0.0f;
    if (rainRate > 0.0f && wetness < p.rainMaxWet) {
        wetness = std::min(p.rainMaxWet, wetness + rainRate * dt);
    } else if (underwaterShare <= 0.05f && rainRate <= 0.0f && wetness > 0.0f) {
        wetness = std::max(0.0f, wetness - (dt / std::max(p.dryTime, 1.0f)) * p.heatBoost);
    }
    return wetness;
}

}
