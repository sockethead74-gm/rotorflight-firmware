/*
 * Rotorflight position-hold shadow prototype, GPL-3.0-or-later.
 * Diagnostic only: do not connect to attitude targets or mixer.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <float.h>

#define IMU_SHADOW_GRAVITY_CMSS 980.665f
#define IMU_SHADOW_ACC_MAX_AGE_US 20000U
#define IMU_SHADOW_MAG_MAX_AGE_US 300000U

// Time is the low 32 bits of the local microsecond scheduler clock.
// Valid ages are small compared with the clock's wrap period.
typedef struct {
    uint32_t attitudeUs, accUs, magUs, sequence;
    float estimatedNeuCmss[3];  // N-like, E-like, up; yaw reference not certified
    float estimatedYawDeg;      // clockwise from estimated north
    bool magCorrectionAvailable;
    bool valid;
} imuShadowSample_t;

typedef struct {
    float accelNECmss[2];       // true north, east; cm/s^2
    float headingDeg;          // clockwise from true north [0,360)
} imuShadowTrueNe_t;

// RF enables -ffast-math; isfinite() can be optimized to always true.
// Check binary32 representation directly on the supported STM32/host targets.
static inline bool imuShadowFinite(float x)
{
    _Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
                   FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128, "binary32 required");
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & UINT32_C(0x7f800000)) != UINT32_C(0x7f800000);
}

static inline bool imuShadowAgeOK(uint32_t now, uint32_t then, uint32_t maxAge)
{
    return (uint32_t)(now - then) <= maxAge;
}

static inline bool imuShadowSampleFresh(const imuShadowSample_t *s, uint32_t now)
{
    return s && s->valid &&
        imuShadowAgeOK(now, s->attitudeUs, IMU_SHADOW_ACC_MAX_AGE_US) &&
        imuShadowAgeOK(now, s->accUs, IMU_SHADOW_ACC_MAX_AGE_US);
}

// rMat in RF 4.6 maps body-specific force to the AHRS NWU frame.
// Non-const matrix argument avoids C17 pointer-to-array qualifier diagnostics;
// no inputs are modified. Acceleration is aligned, trimmed ADC counts.
static inline bool imuShadowBuild(imuShadowSample_t *out, float matrix[3][3],
    const float bodyCounts[3], float reciprocal1G, int16_t yawDeciDeg,
    uint32_t attitudeUs, uint32_t accUs, uint32_t magUs,
    bool magCorrectionAvailable, uint32_t sequence)
{
    if (!out) {
        return false;
    }
    *out = (imuShadowSample_t){0};
    if (!matrix || !bodyCounts || !imuShadowFinite(reciprocal1G) ||
        reciprocal1G <= 0.0f || yawDeciDeg < 0 || yawDeciDeg > 3600 ||
        !imuShadowAgeOK(attitudeUs, accUs, IMU_SHADOW_ACC_MAX_AGE_US)) {
        return false;
    }
    float aG[3];
    float magnitudeSq = 0.0f;
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (!imuShadowFinite(bodyCounts[axis])) {
            return false;
        }
        aG[axis] = bodyCounts[axis] * reciprocal1G;
        // Gross numerical guard: not the AHRS 0.9-1.1g update gate.
        if (!imuShadowFinite(aG[axis]) || fabsf(aG[axis]) > 32.0f) {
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
            if (!imuShadowFinite(r) || fabsf(r) > 1.01f) {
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
    out->estimatedNeuCmss[0] = earthG[0] * IMU_SHADOW_GRAVITY_CMSS;
    out->estimatedNeuCmss[1] = -earthG[1] * IMU_SHADOW_GRAVITY_CMSS;
    out->estimatedNeuCmss[2] = (earthG[2] - 1.0f) * IMU_SHADOW_GRAVITY_CMSS;
    out->estimatedYawDeg = yawDeciDeg == 3600 ? 0.0f : yawDeciDeg * 0.1f;
    out->attitudeUs = attitudeUs;
    out->accUs = accUs;
    out->magUs = magUs;
    out->sequence = sequence;
    out->magCorrectionAvailable = magCorrectionAvailable &&
        imuShadowAgeOK(attitudeUs, magUs, IMU_SHADOW_MAG_MAX_AGE_US);
    out->valid = true;
    return true;
}

// An explicit, externally confirmed magnetic reference is required.
// Caller confirms calibration, mounting/orientation, heading convergence,
// no interference, and supplies local east-positive magnetic declination.
// Do not use GPS course as nose heading at hover.
static inline bool imuShadowToTrueNe(const imuShadowSample_t *s, uint32_t now,
    bool magneticReferenceConfirmed, float declinationEastDeg, imuShadowTrueNe_t *out)
{
    if (!out) {
        return false;
    }
    *out = (imuShadowTrueNe_t){0};
    if (!imuShadowSampleFresh(s, now) || !magneticReferenceConfirmed ||
        !s->magCorrectionAvailable ||
        !imuShadowAgeOK(now, s->magUs, IMU_SHADOW_MAG_MAX_AGE_US) ||
        !imuShadowFinite(declinationEastDeg) ||
        fabsf(declinationEastDeg) > 180.0f ||
        !imuShadowFinite(s->estimatedNeuCmss[0]) ||
        !imuShadowFinite(s->estimatedNeuCmss[1]) ||
        !imuShadowFinite(s->estimatedYawDeg) ||
        s->estimatedYawDeg < 0.0f || s->estimatedYawDeg >= 360.0f) {
        return false;
    }
    const float d = declinationEastDeg * 0.01745329251994329577f;
    const float c = cosf(d), si = sinf(d);
    const float n = s->estimatedNeuCmss[0], e = s->estimatedNeuCmss[1];
    const float trueN = n*c - e*si;
    const float trueE = n*si + e*c;
    if (!imuShadowFinite(trueN) || !imuShadowFinite(trueE)) {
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
