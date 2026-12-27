#pragma once
#include <math.h>
#include <stdbool.h>
// Rotorflight collective setpoint 1000 corresponds to nominal 12 degrees.
// The active rate curve and mixer input limits are in the same setpoint units.
#define GPS_HOLD_DEG_PER_SETPOINT 0.012f

static inline bool gpsHoldPitchBounds(float rateMin, float rateMax, float mixerMin, float mixerMax,
                                 float *minPitch, float *maxPitch)
{
    if (!isfinite(rateMin) || !isfinite(rateMax) || !isfinite(mixerMin) || !isfinite(mixerMax) ||
        rateMin >= rateMax || mixerMin >= mixerMax) {
        *minPitch = *maxPitch = 0;
        return false;
    }
    *minPitch = fmaxf(rateMin, mixerMin) * GPS_HOLD_DEG_PER_SETPOINT;
    *maxPitch = fminf(rateMax, mixerMax) * GPS_HOLD_DEG_PER_SETPOINT;
    return *minPitch < *maxPitch && *maxPitch > 0;
}

