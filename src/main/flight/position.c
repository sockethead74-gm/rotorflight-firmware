/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <limits.h>
#include <math.h>

#include "platform.h"

#include "build/debug.h"

#include "common/maths.h"
#include "common/filter.h"

#include "fc/runtime_config.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/position.h"

#include "io/gps.h"

#include "sensors/sensors.h"
#include "sensors/barometer.h"

#include "flight/imu.h"
#include "flight/pid.h"
#include "flight/position.h"


typedef struct {

    uint8_t     source;

    float       altitude;
    float       variometer;

    bool        haveBaroAlt;
    bool        haveGpsAlt;

    float       baroAlt;
    float       baroAltOffset;

    float       gpsAlt;
    float       gpsAltOffset;

    difFilter_t varioFilter;

    filter_t    gpsFilter;
    filter_t    baroFilter;

    filter_t    gpsOffsetFilter;
    filter_t    baroOffsetFilter;

} altState_t;

static FAST_DATA altState_t alt;

#if defined(USE_ACC) && defined(USE_BARO)
#include "drivers/time.h"
#include "sensors/acceleration.h"
#include "flight/vertical_estimator.h"

// Independent shadow estimator. No write to alt, setpoint, rescue or mixer.
#define VERTICAL_SHADOW_PERIOD_US 10000U
#define VERTICAL_SHADOW_MAX_STEP_US 100000U
#define VERTICAL_MAX_ACC_AGE_US 50000U
#define VERTICAL_MAX_BARO_AGE_US 500000U
#define VERTICAL_WARMUP_US 1000000U

enum {
    VERT_VALID = 1,
    VERT_ACC_FRESH = 2,
    VERT_BARO_FRESH = 4,
    VERT_BARO_ACCEPTED = 8,
    VERT_BARO_REJECTED = 16,
    VERT_RESET = 32,
};

static struct {
    verticalEstimator_t estimator;
    bool active;
    timeUs_t started, lastStep, lastAcc, lastBaro, lastAcceptedBaro;
    float baroOrigin, accSum, lastAccel, innovation;
    uint16_t accCount;
} vShadow;

static int32_t verticalDebugValue(float v)
{
    return isfinite(v) ? lrintf(constrainf(v * 100.0f, -100000000.0f, 100000000.0f)) : 0;
}

static void verticalShadowLog(float baroRelative, uint32_t baroAgeUs, int flags)
{
    DEBUG_SET(DEBUG_VERTICAL_EST, 0, verticalDebugValue(baroRelative));
    DEBUG_SET(DEBUG_VERTICAL_EST, 1, verticalDebugValue(vShadow.estimator.z));
    DEBUG_SET(DEBUG_VERTICAL_EST, 2, verticalDebugValue(vShadow.estimator.v));
    DEBUG_SET(DEBUG_VERTICAL_EST, 3, verticalDebugValue(vShadow.lastAccel));
    DEBUG_SET(DEBUG_VERTICAL_EST, 4, verticalDebugValue(vShadow.estimator.bias));
    DEBUG_SET(DEBUG_VERTICAL_EST, 5, verticalDebugValue(vShadow.innovation));
    DEBUG_SET(DEBUG_VERTICAL_EST, 6, (int32_t)(baroAgeUs / 1000U));
    DEBUG_SET(DEBUG_VERTICAL_EST, 7, flags);
}

static void verticalShadowUpdate(void)
{
    if (debugMode != DEBUG_VERTICAL_EST) {
        vShadow.active = false;
        return;
    }

    const timeUs_t now = micros();
    const uint32_t baroAge = now - baro.altitudeSampleTimeUs;
    const bool baroFresh = sensors(SENSOR_BARO) && baroIsReady() &&
        baro.altitudeSampleTimeUs != 0 && baroAge <= VERTICAL_MAX_BARO_AGE_US &&
        baro.baroPressure > 10000 && baro.baroPressure < 120000;
    const bool accFresh = sensors(SENSOR_ACC) && acc.isAccelUpdatedAtLeastOnce &&
        accIsCalibrationComplete() && isUpright() && acc.dev.acc_1G_rec > 0.0f &&
        acc.sampleTimeUs != 0 && (uint32_t)(now - acc.sampleTimeUs) <= VERTICAL_MAX_ACC_AGE_US;
    int flags = (baroFresh ? VERT_BARO_FRESH : 0) | (accFresh ? VERT_ACC_FRESH : 0);

    if (!baroFresh || !accFresh) {
        if (vShadow.active) {
            flags |= VERT_RESET;
        }
        vShadow.active = false;
        verticalEstimatorReset(&vShadow.estimator, 0.0f);
        vShadow.lastAccel = vShadow.innovation = 0.0f;
        verticalShadowLog(0.0f, baroFresh ? baroAge : VERTICAL_MAX_BARO_AGE_US, flags);
        return;
    }

    const float rawBaro = baro.baroAltitude * 0.01f;
    if (!vShadow.active) {
        verticalEstimatorReset(&vShadow.estimator, 0.0f);
        vShadow.active = true;
        vShadow.started = vShadow.lastStep = now;
        vShadow.lastAcc = 0;
        vShadow.lastBaro = vShadow.lastAcceptedBaro = baro.altitudeSampleTimeUs;
        vShadow.baroOrigin = rawBaro;
        vShadow.accSum = vShadow.lastAccel = vShadow.innovation = 0.0f;
        vShadow.accCount = 0;
        verticalShadowLog(0.0f, baroAge, flags | VERT_RESET);
    }

    // Use only newly observed, already filtered/calibrated body acceleration.
    // R is body -> earth (up-positive Z); stationary upright specific force is +1 g.
    if (acc.sampleTimeUs != vShadow.lastAcc) {
        vShadow.lastAcc = acc.sampleTimeUs;
        const float upG = (rMat[2][0] * acc.accADC[X] +
                            rMat[2][1] * acc.accADC[Y] +
                            rMat[2][2] * acc.accADC[Z]) * acc.dev.acc_1G_rec;
        const float linearUp = (upG - 1.0f) * 9.80665f;
        if (isfinite(linearUp) && fabsf(linearUp) < 50.0f) {
            vShadow.accSum += linearUp;
            vShadow.accCount++;
        }
    }

    const uint32_t elapsed = now - vShadow.lastStep;
    if (elapsed < VERTICAL_SHADOW_PERIOD_US) {
        return;
    }
    if (elapsed > VERTICAL_SHADOW_MAX_STEP_US || vShadow.accCount == 0) {
        vShadow.active = false;
        verticalShadowLog(rawBaro - vShadow.baroOrigin, baroAge, flags | VERT_RESET);
        return;
    }
    vShadow.lastStep = now;
    vShadow.lastAccel = vShadow.accSum / vShadow.accCount;
    vShadow.accSum = 0.0f;
    vShadow.accCount = 0;
    verticalEstimatorPredict(&vShadow.estimator, vShadow.lastAccel, elapsed * 1e-6f);
    const float relativeBaro = rawBaro - vShadow.baroOrigin;

    // Fuse each pressure conversion once, not every flight-control iteration.
    if (baro.altitudeSampleTimeUs != vShadow.lastBaro) {
        vShadow.lastBaro = baro.altitudeSampleTimeUs;
        if (verticalEstimatorUpdateBaro(&vShadow.estimator, relativeBaro, &vShadow.innovation)) {
            vShadow.lastAcceptedBaro = vShadow.lastBaro;
            flags |= VERT_BARO_ACCEPTED;
        } else {
            flags |= VERT_BARO_REJECTED;
        }
    }

    if (!verticalEstimatorHealthy(&vShadow.estimator)) {
        vShadow.active = false;
        verticalShadowLog(relativeBaro, baroAge, flags | VERT_RESET);
        return;
    }
    if ((uint32_t)(now - vShadow.started) >= VERTICAL_WARMUP_US &&
        (uint32_t)(now - vShadow.lastAcceptedBaro) <= VERTICAL_MAX_BARO_AGE_US) {
        flags |= VERT_VALID;
    }
    verticalShadowLog(relativeBaro, baroAge, flags);
}
#endif


float getAltitude(void)
{
    return alt.altitude;
}

float getVario(void)
{
    return alt.variometer;
}

int getEstimatedAltitudeCm(void)
{
    return lrintf(alt.altitude * 100);
}

int getEstimatedVarioCms(void)
{
    return lrintf(alt.variometer * 100);
}


static float calculateVario(float altitude)
{
    return difFilterApply(&alt.varioFilter, altitude);
}

void positionUpdate(void)
{
#ifdef USE_BARO
    if (alt.source == ALT_SOURCE_DEFAULT || alt.source == ALT_SOURCE_BARO_ONLY) {
        if (sensors(SENSOR_BARO) && baroIsReady()) {
            if (baro.baroAltitude < 15000 && baro.baroAltitude > -2500) {
                alt.baroAlt = filterApply(&alt.baroFilter, baro.baroAltitude / 100.0f);
                alt.haveBaroAlt = true;
            }
        }
        else {
            alt.haveBaroAlt = false;
        }
    }
#endif

#ifdef USE_GPS
    if (alt.source & ALT_SOURCE_DEFAULT || alt.source == ALT_SOURCE_GPS_ONLY) {
        if (sensors(SENSOR_GPS) && STATE(GPS_FIX) && gpsSol.numSat >= positionConfig()->gps_min_sats) {
            alt.gpsAlt = filterApply(&alt.gpsFilter, gpsSol.llh.altCm / 100.0f);
            alt.haveGpsAlt = true;
        }
        else {
            alt.haveGpsAlt = false;
        }
    }
#endif

    if (!ARMING_FLAG(ARMED)) {
        if (alt.haveBaroAlt) {
            alt.baroAltOffset = filterApply(&alt.baroOffsetFilter, alt.baroAlt);
        }
        if (alt.haveGpsAlt) {
            alt.gpsAltOffset = filterApply(&alt.gpsOffsetFilter, alt.gpsAlt);
        }
    }
    else {
        if (alt.haveBaroAlt && alt.haveGpsAlt && alt.gpsAltOffset) {
            alt.baroAltOffset = filterApply(&alt.baroOffsetFilter,
                alt.baroAlt - (alt.gpsAlt - alt.gpsAltOffset));
        }
    }

    if (alt.haveBaroAlt && alt.baroAltOffset) {
        alt.altitude = alt.baroAlt - alt.baroAltOffset;
        alt.variometer = calculateVario(alt.baroAlt);
    }
    else if (alt.haveGpsAlt && alt.gpsAltOffset) {
        alt.altitude = alt.gpsAlt - alt.gpsAltOffset;
        alt.variometer = calculateVario(alt.gpsAlt);
    }
    else {
        alt.altitude = 0;
        alt.variometer = 0;
    }

    DEBUG(ALTITUDE, 0, alt.altitude * 100);
    DEBUG(ALTITUDE, 1, alt.variometer * 100);
    DEBUG(ALTITUDE, 2, alt.baroAlt * 100);
    DEBUG(ALTITUDE, 3, alt.baroAltOffset * 100);
    DEBUG(ALTITUDE, 4, alt.gpsAlt * 100);
    DEBUG(ALTITUDE, 5, alt.gpsAltOffset * 100);
    DEBUG(ALTITUDE, 6, gpsSol.llh.altCm);
    DEBUG(ALTITUDE, 7, gpsSol.numSat);
#if defined(USE_ACC) && defined(USE_BARO)
    verticalShadowUpdate();
#endif
}

void INIT_CODE positionInit(void)
{
    alt.source = positionConfig()->alt_source;

    difFilterInit(&alt.varioFilter, positionConfig()->vario_lpf / 100.0f, pidGetPidFrequency());

    lowpassFilterInit(&alt.gpsFilter, LPF_PT2, positionConfig()->gps_alt_lpf / 100.0f, pidGetPidFrequency(), LPF_EWMA);
    lowpassFilterInit(&alt.baroFilter, LPF_PT2, positionConfig()->baro_alt_lpf / 100.0f, pidGetPidFrequency(), LPF_EWMA);

    lowpassFilterInit(&alt.gpsOffsetFilter, LPF_PT2, positionConfig()->gps_offset_lpf / 1000.0f, pidGetPidFrequency(), LPF_EWMA);
    lowpassFilterInit(&alt.baroOffsetFilter, LPF_PT2, positionConfig()->baro_offset_lpf / 1000.0f, pidGetPidFrequency(), LPF_EWMA);
}
