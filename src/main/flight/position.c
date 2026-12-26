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
#include <string.h>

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
#include "flight/position_controller.h"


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
#include "flight/hold_aux.h"
#include "flight/vertical_shadow_controller.h"
#include "flight/setpoint.h"
#include "fc/rc_rates.h"
#include "pg/mixer.h"
#include "flight/motors.h"
#include "flight/governor.h"
#include "flight/rescue.h"
#include "flight/failsafe.h"
#include "common/axis.h"
#include "rx/rx.h"

// Independent baro/IMU estimator; stock altitude path unchanged.
#define VERTICAL_HOLD_PERIOD_US 10000U
#define VERTICAL_HOLD_MAX_STEP_US 100000U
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
} vVertical;

static vhController_t vController;
static timeUs_t vControllerLast, vEngageStart;
static float vMinPitch, vMaxPitch, vMinCos;
static int vStatus;
static verticalHoldConfig_t vAppliedConfig;
static vhConfig_t vTuning;
static bool vConfigured;

void verticalHoldRefreshConfig(void)
{
    const verticalHoldConfig_t *cfg = verticalHoldConfig();
    if (ARMING_FLAG(ARMED) || (vConfigured && !memcmp(&vAppliedConfig,cfg,sizeof(vAppliedConfig)))) return;
    vAppliedConfig = *cfg;
    vConfigured = true;
    vMinCos = cosf(cfg->max_tilt_deg * 0.01745329252f);
    vTuning = (vhConfig_t){
        .kp = cfg->kp * .01f, .ki = cfg->ki * .01f, .kd = cfg->kd * .01f,
        .altitudeKp = cfg->altitude_kp * .01f, .maxVelocity = cfg->max_v * .01f,
        .hoverPitch = cfg->hover_pitch * .1f, .moveSpeed = cfg->move_speed_x10 * .1f,
        .minMoveSpeed = cfg->min_move_speed * .1f, .deadband = cfg->deadband * .1f,
        .tiltComp = cfg->tilt_comp * .01f,
    };
    vController = (vhController_t){0};
    vControllerLast = vEngageStart = 0;
    vStatus = 0;
}
static bool verticalControllerDebug(void)
{
    return debugMode == DEBUG_VERTICAL_CTRL || debugMode == DEBUG_VERTICAL_PID || debugMode == DEBUG_VERTICAL_MOVE;
}

static int32_t verticalDebugValue(float v)
{
    return isfinite(v) ? lrintf(constrainf(v * 100.0f, -100000000.0f, 100000000.0f)) : 0;
}

// Update the controller independently of debug selection when active hold is enabled.
static void verticalControllerLog(int estimatorFlags)
{
    const verticalHoldConfig_t *cfg = &vAppliedConfig;
    const timeUs_t now = micros();
    const float dt = (uint32_t)(now - vControllerLast) * 1e-6f;
    vControllerLast = now;
    
    const bool rxOk = rxIsReceivingSignal() && rxAreFlightChannelsValid() && !failsafeIsActive() &&
        !FLIGHT_MODE(FAILSAFE_MODE);
    const holdAuxState_e sw = holdAuxState(cfg->aux,cfg->aux_min_us,cfg->aux_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,rxOk);
    const bool switchValid = sw != HOLD_AUX_INVALID;
    const bool requested = sw == HOLD_AUX_ON;
    const float tilt = rMat[2][2];
    // Read the current rate curve, not a fixed profile index. Mixer input
    // endpoints are applied to pidGetCollective() (setpoint / 1000).
    const mixerInput_t *collective = mixerInputs(MIXER_IN_STABILIZED_COLLECTIVE);
    float minPitch, maxPitch;
    const float stickMin = applyRatesCurve(FD_COLL, -1.0f);
    const float stickMax = applyRatesCurve(FD_COLL, 1.0f);
    const bool boundsValid = vhPitchBounds(stickMin, stickMax, collective->min, collective->max, &minPitch, &maxPitch);
    minPitch = fmaxf(cfg->min_pitch * .1f, minPitch);
    const bool pitchConfigured = boundsValid && maxPitch > minPitch && cfg->min_rpm > 0 && cfg->max_tilt_deg >= 5 && cfg->max_tilt_deg <= 75;
    vMinPitch = minPitch;
    vMaxPitch = maxPitch;
    const float manualPitch = getSetpoint(FD_COLL) * VH_DEG_PER_SETPOINT;
    const bool powered = ARMING_FLAG(ARMED) && isAirborne() && isSpooledUp() &&
        getGovernorState() == GOV_STATE_ACTIVE && getHeadSpeedf() >= cfg->min_rpm;
    const bool noRescue = getRescueState() == RESCUE_STATE_OFF &&
        !FLIGHT_MODE(RESCUE_MODE) && !FLIGHT_MODE(GPS_RESCUE_MODE);
    const bool healthy = (estimatorFlags & VERT_VALID) != 0 && !(estimatorFlags & VERT_RESET);
    vhConfig_t c = vTuning;
    c.minPitch = minPitch; c.maxPitch = maxPitch;
    c.stickMin = stickMin * VH_DEG_PER_SETPOINT;
    c.stickMax = stickMax * VH_DEG_PER_SETPOINT;
    // Prior PID iteration's stabilized collective includes the engagement blend.
    // In shadow-only mode use the prior simulated request, never pilot pitch.
    const bool captureReady = vController.mode == VH_HOLD &&
        (uint32_t)(now - vEngageStart) >= 1000U * cfg->engage_ms;
    const float appliedPitch = pidGetCollective() * (1000 * VH_DEG_PER_SETPOINT);
    const vhInput_t in = {
        .requested = requested, .switchValid = switchValid,
        .eligible = healthy && pitchConfigured && powered && noRescue && isfinite(tilt),
        .attitudeAllowed = tilt >= vMinCos,
        .dt = dt, .z = vVertical.estimator.z, .v = vVertical.estimator.v,
        .a = vVertical.lastAccel - vVertical.estimator.bias,
        .manualPitch = isfinite(manualPitch) && boundsValid ? manualPitch : NAN,
        .cosTilt = tilt, .appliedPitch = appliedPitch, .captureSampleValid = captureReady,
    };
    const vhMode_e previous = vController.mode;
    vhControllerStep(&vController, &c, &in);
    if (previous == VH_OFF && vController.mode == VH_BRAKE) vEngageStart = now;

    // Mode 0=off 1=braking 2=hold 3=lockout; other bits are independent flags.
    // Preserve the legacy two-bit modes: MOVE is encoded as HOLD plus bit 12.
    const int status = (vController.mode == VH_MOVE ? VH_HOLD : vController.mode) |
        (vController.hoverValid ? 4 : 0) |
        (vhIsActive(vController.mode) ? 8 : 0) |
        (vController.mode == VH_MOVE ? 4096 : 0) |
        (vController.mode == VH_HOLD && !vController.captured && cfg->move_speed_x10 > 0 ? 8192 : 0) |
        (vController.captured && !vController.synchronized ? 16384 : 0) |
        (vController.limited ? 16 : 0) |
        (healthy ? 32 : 0) | (in.attitudeAllowed ? 64 : 0) |
        (requested ? 128 : 0) | (powered ? 256 : 0) |
        (pitchConfigured ? 512 : 0) | (switchValid ? 1024 : 0) |
        (noRescue ? 2048 : 0);
    vStatus = status;
    if (debugMode == DEBUG_VERTICAL_CTRL) {
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 0, verticalDebugValue(in.z));
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 1, verticalDebugValue(in.v));
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 2, verticalDebugValue(vController.filteredAccel));
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 3, verticalDebugValue(vController.targetZ));
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 4, verticalDebugValue(vController.targetV));
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 5, verticalDebugValue(vController.hover));
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 6, verticalDebugValue(vController.command));
        DEBUG_SET(DEBUG_VERTICAL_CTRL, 7, status);
    } else if (debugMode == DEBUG_VERTICAL_PID) {
        DEBUG_SET(DEBUG_VERTICAL_PID, 0, verticalDebugValue(vController.p));
        DEBUG_SET(DEBUG_VERTICAL_PID, 1, verticalDebugValue(vController.i));
        DEBUG_SET(DEBUG_VERTICAL_PID, 2, verticalDebugValue(vController.d));
        DEBUG_SET(DEBUG_VERTICAL_PID, 3, verticalDebugValue(vController.correction));
        DEBUG_SET(DEBUG_VERTICAL_PID, 4, verticalDebugValue(vController.command));
        DEBUG_SET(DEBUG_VERTICAL_PID, 5, verticalDebugValue(in.manualPitch));
        // Channel 6 is logged in pidApplyCollective after rescue.
        DEBUG_SET(DEBUG_VERTICAL_PID, 7, status);
    } else if (debugMode == DEBUG_VERTICAL_MOVE) {
        DEBUG_SET(DEBUG_VERTICAL_MOVE, 0, verticalDebugValue(in.manualPitch));
        DEBUG_SET(DEBUG_VERTICAL_MOVE, 1, verticalDebugValue(vController.neutralPitch));
        DEBUG_SET(DEBUG_VERTICAL_MOVE, 2, verticalDebugValue(vController.targetV));
        DEBUG_SET(DEBUG_VERTICAL_MOVE, 3, verticalDebugValue(in.v));
        DEBUG_SET(DEBUG_VERTICAL_MOVE, 4, verticalDebugValue(vController.command));
        DEBUG_SET(DEBUG_VERTICAL_MOVE, 5, lrintf(vController.captureTime * 1000));
        // Channel 6 logged after rescue in pidApplyCollective.
        DEBUG_SET(DEBUG_VERTICAL_MOVE, 7, status);
    }
}

static void verticalHoldLog(float baroRelative, uint32_t baroAgeUs, int flags)
{
    DEBUG_SET(DEBUG_VERTICAL_EST, 0, verticalDebugValue(baroRelative));
    DEBUG_SET(DEBUG_VERTICAL_EST, 1, verticalDebugValue(vVertical.estimator.z));
    DEBUG_SET(DEBUG_VERTICAL_EST, 2, verticalDebugValue(vVertical.estimator.v));
    DEBUG_SET(DEBUG_VERTICAL_EST, 3, verticalDebugValue(vVertical.lastAccel));
    DEBUG_SET(DEBUG_VERTICAL_EST, 4, verticalDebugValue(vVertical.estimator.bias));
    DEBUG_SET(DEBUG_VERTICAL_EST, 5, verticalDebugValue(vVertical.innovation));
    DEBUG_SET(DEBUG_VERTICAL_EST, 6, (int32_t)(baroAgeUs / 1000U));
    DEBUG_SET(DEBUG_VERTICAL_EST, 7, flags);
    if (vAppliedConfig.aux || verticalControllerDebug()) verticalControllerLog(flags);
}

static void verticalHoldUpdate(void)
{
    const bool controllerEnabled = vAppliedConfig.aux || verticalControllerDebug();
    if (!controllerEnabled && vControllerLast != 0) {
        vController = (vhController_t){0};
        vControllerLast = 0;
        vStatus = 0;
    }
    if (debugMode != DEBUG_VERTICAL_EST && !controllerEnabled) {
        vVertical.active = false;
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
        if (vVertical.active) {
            flags |= VERT_RESET;
        }
        vVertical.active = false;
        verticalEstimatorReset(&vVertical.estimator, 0.0f);
        vVertical.lastAccel = vVertical.innovation = 0.0f;
        verticalHoldLog(0.0f, baroFresh ? baroAge : VERTICAL_MAX_BARO_AGE_US, flags);
        return;
    }

    const float rawBaro = baro.baroAltitude * 0.01f;
    if (!vVertical.active) {
        verticalEstimatorReset(&vVertical.estimator, 0.0f);
        vVertical.active = true;
        vVertical.started = vVertical.lastStep = now;
        vVertical.lastAcc = 0;
        vVertical.lastBaro = vVertical.lastAcceptedBaro = baro.altitudeSampleTimeUs;
        vVertical.baroOrigin = rawBaro;
        vVertical.accSum = vVertical.lastAccel = vVertical.innovation = 0.0f;
        vVertical.accCount = 0;
        verticalHoldLog(0.0f, baroAge, flags | VERT_RESET);
    }

    // Use only newly observed, already filtered/calibrated body acceleration.
    // R is body -> earth (up-positive Z); stationary upright specific force is +1 g.
    if (acc.sampleTimeUs != vVertical.lastAcc) {
        vVertical.lastAcc = acc.sampleTimeUs;
        const float upG = (rMat[2][0] * acc.accADC[X] +
                            rMat[2][1] * acc.accADC[Y] +
                            rMat[2][2] * acc.accADC[Z]) * acc.dev.acc_1G_rec;
        const float linearUp = (upG - 1.0f) * 9.80665f;
        if (isfinite(linearUp) && fabsf(linearUp) < 50.0f) {
            vVertical.accSum += linearUp;
            vVertical.accCount++;
        }
    }

    const uint32_t elapsed = now - vVertical.lastStep;
    if (elapsed < VERTICAL_HOLD_PERIOD_US) {
        return;
    }
    if (elapsed > VERTICAL_HOLD_MAX_STEP_US || vVertical.accCount == 0) {
        vVertical.active = false;
        verticalHoldLog(rawBaro - vVertical.baroOrigin, baroAge, flags | VERT_RESET);
        return;
    }
    vVertical.lastStep = now;
    vVertical.lastAccel = vVertical.accSum / vVertical.accCount;
    vVertical.accSum = 0.0f;
    vVertical.accCount = 0;
    verticalEstimatorPredict(&vVertical.estimator, vVertical.lastAccel, elapsed * 1e-6f);
    const float relativeBaro = rawBaro - vVertical.baroOrigin;

    // Fuse each pressure conversion once, not every flight-control iteration.
    if (baro.altitudeSampleTimeUs != vVertical.lastBaro) {
        vVertical.lastBaro = baro.altitudeSampleTimeUs;
        if (verticalEstimatorUpdateBaro(&vVertical.estimator, relativeBaro, &vVertical.innovation)) {
            vVertical.lastAcceptedBaro = vVertical.lastBaro;
            flags |= VERT_BARO_ACCEPTED;
        } else {
            flags |= VERT_BARO_REJECTED;
        }
    }

    if (!verticalEstimatorHealthy(&vVertical.estimator)) {
        vVertical.active = false;
        verticalHoldLog(relativeBaro, baroAge, flags | VERT_RESET);
        return;
    }
    if ((uint32_t)(now - vVertical.started) >= VERTICAL_WARMUP_US &&
        (uint32_t)(now - vVertical.lastAcceptedBaro) <= VERTICAL_MAX_BARO_AGE_US) {
        flags |= VERT_VALID;
    }
    verticalHoldLog(relativeBaro, baroAge, flags);
}
#else
void verticalHoldRefreshConfig(void) {}
#endif

void verticalHoldReadLog(int32_t values[VH_LOG_COUNT])
{
    for (unsigned i=0;i<VH_LOG_COUNT;i++) values[i]=0;
#if defined(USE_ACC) && defined(USE_BARO)
    values[VH_LOG_MANUAL]=verticalDebugValue(getSetpoint(FD_COLL)*VH_DEG_PER_SETPOINT);
    values[VH_LOG_APPLIED]=verticalDebugValue(pidGetCollective()*1000*VH_DEG_PER_SETPOINT);
    if (vAppliedConfig.aux) {
        values[VH_LOG_Z]=verticalDebugValue(vVertical.estimator.z);
        values[VH_LOG_V]=verticalDebugValue(vVertical.estimator.v);
        values[VH_LOG_TARGET_Z]=verticalDebugValue(vController.targetZ);
        values[VH_LOG_TARGET_V]=verticalDebugValue(vController.targetV);
        values[VH_LOG_COMMAND]=verticalDebugValue(vController.command);
        values[VH_LOG_NEUTRAL]=verticalDebugValue(vController.neutralPitch);
        values[VH_LOG_CAPTURE]=lrintf(vController.captureTime*1000);
        values[VH_LOG_STATUS]=vStatus;
    }
#endif
}

// Called each PID iteration, so AUX release never waits for the 100 Hz estimator.
float verticalHoldApply(float manual)
{
#ifdef USE_3D_HOLD
    if(hold3dOwnsControl()) return manual;
#endif
#if defined(USE_ACC) && defined(USE_BARO)
    const verticalHoldConfig_t *cfg = &vAppliedConfig;
    if (!cfg->aux || !vhIsActive(vController.mode)) return manual;
    
    const bool rxOk = rxIsReceivingSignal() && rxAreFlightChannelsValid() && !failsafeIsActive() && !FLIGHT_MODE(FAILSAFE_MODE);
    const holdAuxState_e sw = holdAuxState(cfg->aux,cfg->aux_min_us,cfg->aux_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,rxOk);
    const bool switchValid = sw != HOLD_AUX_INVALID;
    const bool requested = sw == HOLD_AUX_ON;
    const timeUs_t now = micros();
    const bool eligible = vVertical.active && (uint32_t)(now - vControllerLast) <= VERTICAL_HOLD_MAX_STEP_US &&
        ARMING_FLAG(ARMED) && isAirborne() && isSpooledUp() && cfg->min_rpm > 0 &&
        getGovernorState() == GOV_STATE_ACTIVE && getHeadSpeedf() >= cfg->min_rpm &&
        getRescueState() == RESCUE_STATE_OFF && !FLIGHT_MODE(RESCUE_MODE) && !FLIGHT_MODE(GPS_RESCUE_MODE) &&
        rMat[2][2] >= vMinCos;
    if (!requested || !eligible) {
        vController.mode = switchValid && !requested ? VH_OFF : VH_LOCKOUT;
        vController.observedOff = switchValid && !requested;
        vhClearOutput(&vController);
        vStatus = (vStatus & ~(3 | 8 | 4096 | 8192 | 16384)) | vController.mode;
        return manual;
    }
    const float pitch = vhBlendPitch(vController.engagePitch, vController.command,
        (uint32_t)(now - vEngageStart), cfg->engage_ms, vMinPitch, vMaxPitch);
    return pitch / VH_DEG_PER_SETPOINT;
#else
    return manual;
#endif
}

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
    verticalHoldUpdate();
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

