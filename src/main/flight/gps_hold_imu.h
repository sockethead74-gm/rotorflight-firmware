/*
 * Rotorflight GPS Hold IMU utilities, GPL-3.0-or-later.
 * Sensor sample and frame conversion utilities.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <float.h>

#define GPS_HOLD_IMU_GRAVITY_CMSS 980.665f
#define GPS_HOLD_IMU_ACC_MAX_AGE_US 20000U
#define GPS_HOLD_IMU_MAG_MAX_AGE_US 300000U

// Time is the low 32 bits of the local microsecond scheduler clock.
// Valid ages are small compared with the clock's wrap period.
typedef struct {
    uint32_t attitudeUs, accUs, magUs, sequence;
    float estimatedNeuCmss[3];  // N-like, E-like, up; yaw reference not certified
    float estimatedYawDeg;      // clockwise from estimated north
    bool magCorrectionAvailable;
    bool valid;
} gpsHoldImuSample_t;

typedef struct {
    float accelNECmss[2];       // true north, east; cm/s^2
    float headingDeg;          // clockwise from true north [0,360)
} gpsHoldImuTrueNe_t;

// RF enables -ffast-math; isfinite() can be optimized to always true.
// Check binary32 representation directly on the supported STM32/host targets.
static inline bool gpsHoldImuFinite(float x)
{
    _Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
                   FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128, "binary32 required");
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & UINT32_C(0x7f800000)) != UINT32_C(0x7f800000);
}

static inline bool gpsHoldImuAgeOK(uint32_t now, uint32_t then, uint32_t maxAge)
{
    return (uint32_t)(now - then) <= maxAge;
}

static inline bool gpsHoldImuSampleFresh(const gpsHoldImuSample_t *s, uint32_t now)
{
    return s && s->valid &&
        gpsHoldImuAgeOK(now, s->attitudeUs, GPS_HOLD_IMU_ACC_MAX_AGE_US) &&
        gpsHoldImuAgeOK(now, s->accUs, GPS_HOLD_IMU_ACC_MAX_AGE_US);
}

// rMat in RF 4.6 maps body-specific force to the AHRS NWU frame.
// Non-const matrix argument avoids C17 pointer-to-array qualifier diagnostics;
// no inputs are modified. Acceleration is aligned, trimmed ADC counts.
static inline bool gpsHoldImuBuild(gpsHoldImuSample_t *out, float matrix[3][3],
    const float bodyCounts[3], float reciprocal1G, int16_t yawDeciDeg,
    uint32_t attitudeUs, uint32_t accUs, uint32_t magUs,
    bool magCorrectionAvailable, uint32_t sequence)
{
    if (!out) {
        return false;
    }
    *out = (gpsHoldImuSample_t){0};
    if (!matrix || !bodyCounts || !gpsHoldImuFinite(reciprocal1G) ||
        reciprocal1G <= 0.0f || yawDeciDeg < 0 || yawDeciDeg > 3600 ||
        !gpsHoldImuAgeOK(attitudeUs, accUs, GPS_HOLD_IMU_ACC_MAX_AGE_US)) {
        return false;
    }
    float aG[3];
    float magnitudeSq = 0.0f;
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (!gpsHoldImuFinite(bodyCounts[axis])) {
            return false;
        }
        aG[axis] = bodyCounts[axis] * reciprocal1G;
        // Gross numerical guard: not the AHRS 0.9-1.1g update gate.
        if (!gpsHoldImuFinite(aG[axis]) || fabsf(aG[axis]) > 32.0f) {
            return false;
        }
        magnitudeSq += aG[axis] * aG[axis];
    }
    // Near-zero specific force is valid in unloaded flight/free fall.
    // Retain only the gross upper bound, independent of AHRS gravity correction.
    if (magnitudeSq > 1024.0f) {
        return false;
    }
    float earthG[3] = {0.0f, 0.0f, 0.0f};
    for (unsigned i = 0; i < 3; ++i) {
        float normSq = 0.0f;
        for (unsigned j = 0; j < 3; ++j) {
            const float r = matrix[i][j];
            if (!gpsHoldImuFinite(r) || fabsf(r) > 1.01f) {
                return false;
            }
            normSq += r * r;
            earthG[i] += r * aG[j];
        }
        if (normSq < 0.98f || normSq > 1.02f) {
            return false;
        }
    }
    // Rotation must be right-handed; reject corrupted/reflected matrices.
    const float det =
        matrix[0][0] * (matrix[1][1]*matrix[2][2] - matrix[1][2]*matrix[2][1]) -
        matrix[0][1] * (matrix[1][0]*matrix[2][2] - matrix[1][2]*matrix[2][0]) +
        matrix[0][2] * (matrix[1][0]*matrix[2][1] - matrix[1][1]*matrix[2][0]);
    if (det < 0.98f || det > 1.02f) {
        return false;
    }
    out->estimatedNeuCmss[0] = earthG[0] * GPS_HOLD_IMU_GRAVITY_CMSS;
    out->estimatedNeuCmss[1] = -earthG[1] * GPS_HOLD_IMU_GRAVITY_CMSS;
    out->estimatedNeuCmss[2] = (earthG[2] - 1.0f) * GPS_HOLD_IMU_GRAVITY_CMSS;
    out->estimatedYawDeg = yawDeciDeg == 3600 ? 0.0f : yawDeciDeg * 0.1f;
    out->attitudeUs = attitudeUs;
    out->accUs = accUs;
    out->magUs = magUs;
    out->sequence = sequence;
    out->magCorrectionAvailable = magCorrectionAvailable &&
        gpsHoldImuAgeOK(attitudeUs, magUs, GPS_HOLD_IMU_MAG_MAX_AGE_US);
    out->valid = true;
    return true;
}

// An explicit, externally confirmed magnetic reference is required.
// Caller confirms calibration, mounting/orientation, heading convergence,
// no interference, and supplies local east-positive magnetic declination.
// Do not use GPS course as nose heading at hover.
static inline bool gpsHoldImuToTrueNe(const gpsHoldImuSample_t *s, uint32_t now,
    bool magneticReferenceConfirmed, float declinationEastDeg, gpsHoldImuTrueNe_t *out)
{
    if (!out) {
        return false;
    }
    *out = (gpsHoldImuTrueNe_t){0};
    if (!gpsHoldImuSampleFresh(s, now) || !magneticReferenceConfirmed ||
        !s->magCorrectionAvailable ||
        !gpsHoldImuAgeOK(now, s->magUs, GPS_HOLD_IMU_MAG_MAX_AGE_US) ||
        !gpsHoldImuFinite(declinationEastDeg) ||
        fabsf(declinationEastDeg) > 180.0f ||
        !gpsHoldImuFinite(s->estimatedNeuCmss[0]) ||
        !gpsHoldImuFinite(s->estimatedNeuCmss[1]) ||
        !gpsHoldImuFinite(s->estimatedYawDeg) ||
        s->estimatedYawDeg < 0.0f || s->estimatedYawDeg >= 360.0f) {
        return false;
    }
    const float d = declinationEastDeg * 0.01745329251994329577f;
    const float c = cosf(d), si = sinf(d);
    const float n = s->estimatedNeuCmss[0], e = s->estimatedNeuCmss[1];
    const float trueN = n*c - e*si;
    const float trueE = n*si + e*c;
    if (!gpsHoldImuFinite(trueN) || !gpsHoldImuFinite(trueE)) {
        return false;
    }
    float heading = s->estimatedYawDeg + declinationEastDeg;
    if (heading < 0.0f) {
        heading += 360.0f;
    } else if (heading >= 360.0f) {
        heading -= 360.0f;
    }
    // At the negative boundary, float rounding after +360 can equal 360.
    if (heading >= 360.0f) {
        heading = 0.0f;
    }
    out->accelNECmss[0] = trueN;
    out->accelNECmss[1] = trueE;
    out->headingDeg = heading;
    return true;
}

