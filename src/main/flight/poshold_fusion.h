/* GPL-3.0-or-later. Rotorflight shadow-only GPS/IMU fusion. */
#pragma once
#if defined(USE_POSHOLD_SHADOW) && defined(USE_IMU_SHADOW) && defined(USE_ACC) && defined(USE_MAG) && defined(USE_GPS)
#define POSHOLD_SHADOW_ENABLED
#include <stdint.h>
#include <stdbool.h>
#include "flight/imu_shadow.h"
#include "flight/poshold_shadow_controller.h"
#include "io/gps.h"

#define PS_PERIOD_US 10000U
#define PS_IMU_GAP_US 6000U
#define PS_QUEUE_SIZE 4U
#define PS_MAX_BIN_AGE_US 30000U
#define PS_GPS_MAX_AGE_US 500000U
#define PS_GPS_WEEK_MS 604800000U
#define PS_GPS_RESIDUAL_LIMIT_US 80000
typedef enum {
    PS_DISABLED, PS_WAIT_IMU, PS_IMU_FAULT, PS_WAIT_GPS, PS_GPS_QUALITY,
    PS_GPS_CLOCK, PS_GPS_TIMEOUT, PS_ESTIMATING
} ps_status_t;
typedef struct {
    bool referenceConfirmed;
    float declinationEastDeg;
    uint32_t gpsDelayUs; // diagnostic epoch offset and freshness guard; no replay
    uint16_t gpsVelocityNoiseCms; // legacy config compatibility; BF adaptive R is used
    bool provisionalDiagnostics; // unconfirmed reference: no certified corrections
    bool provisionalControllerLog; // explicitly allow hypothetical log-only controller
    sh_tuning_t tuning; // CLI gain units, degrees
} ps_config_t;
typedef struct {
    uint32_t endUs,tick;
    float accel[2],headingDeg;
} ps_bin_t;
typedef struct {
    ps_status_t status;
    uint32_t tick,binEndUs,imuSequence,gpsSequence,gpsITow,gpsEpochUs,gpsReceiptUs;
    uint32_t gpsHAccMm,gpsSAccMm;
    int32_t gpsClockResidualUs;
    uint32_t bins, gpsAccepted, gpsRejected, resets;
    float acceleration[2],position[2],velocity[2],headingDeg;
    float imuAcceleration[2],estimatedAcceleration[2];
    uint32_t imuSampleUs;
    sh_output correction;
    sh_output hypothetical; // never a certified correction or actuator input
    float hypotheticalTarget[2];
    bool hypotheticalTargetValid;
    bool estimateValid;
} ps_diag_t;
typedef struct {
    ps_config_t config;
    sh_state estimator;
    sh_gains_t gains; // survives estimator resets
    float stick[2]; // smoothed cyclic, forward/right
    ps_diag_t diag;
    bool configured, haveImu, imuFault, haveGpsSequence, haveClock, haveOrigin, pending;
    uint32_t lastImuUs,lastImuSequence,nextBinUs,nextTick,coveredUs;
    float weighted[2],dc,ds;
    ps_bin_t queue[PS_QUEUE_SIZE];
    uint8_t readIndex,count;
    uint32_t lastSequence,lastITow,epochUs,lastReceiptUs;
    int32_t originLat,originLon;
    float cmPerLatE7,cmPerLonE7;
    sh_gps pendingGps;
    uint32_t pendingEpochUs;
} ps_fusion_t;

// All calls are cooperative scheduler-context only. No output reaches control.
bool ps_configure(ps_fusion_t *f, const ps_config_t *config);
void ps_push_imu(ps_fusion_t *f, const imuShadowSample_t *sample, uint32_t nowUs);
void ps_run(ps_fusion_t *f, uint32_t nowUs, const gpsNativePvt_t *gps, bool requested);
bool ps_get_diag(const ps_fusion_t *f, uint32_t nowUs, ps_diag_t *out);
#endif
