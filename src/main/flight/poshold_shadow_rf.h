/* GPL-3.0-or-later. Cooperative diagnostic API only. */
#pragma once
#include "flight/poshold_fusion.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/position_controller.h"
#ifdef POSHOLD_SHADOW_ENABLED
// Explicit bench configuration. No automatic heading certification.
// Changing config resets history and requires a healthy switch OFF then ON.
void posholdShadowInit(void);
void posholdShadowRefreshConfig(void);
bool posholdShadowConfigure(const ps_config_t *config);
void posholdShadowCapture(timeUs_t now);
void posholdShadowUpdate(timeUs_t now);
bool posholdShadowUpdateCheck(timeUs_t now,timeDelta_t sinceLastRun);
bool posholdShadowGetDiagnostics(timeUs_t now,ps_diag_t *out);
// Explicit bench or experimental armed use of provisional angles.
// Returns both trim-relative Angle Mode targets in degrees.
bool posholdShouldForceAngle(timeUs_t now);
bool posholdGetControlAngles(timeUs_t now, float *roll, float *pitch);

// Existing eight signed Blackbox debug channels; status is packed in field 4.
// Angle targets are absolute RF attitude degrees in centidegrees.
enum {
    PS_LOG_SWITCH=1U<<0, PS_LOG_RX_OK=1U<<1, PS_LOG_CONFLICT=1U<<2,
    PS_LOG_READY=1U<<3, PS_LOG_REQUEST=1U<<4, PS_LOG_ESTIMATE_VALID=1U<<5,
    PS_LOG_CORRECTION_VALID=1U<<6, PS_LOG_PILOT_ANGLE_VALID=1U<<7,
    PS_LOG_LARGE_STICK=1U<<8, PS_LOG_ARMED=1U<<9, PS_LOG_NEED_OFF=1U<<10,
    PS_LOG_ANGLE_MODE=1U<<11, PS_LOG_RECOVERING=1U<<12
};
#define PS_LOG_STATUS_SHIFT 16
void posholdShadowReadLog(timeUs_t now,int32_t values[8]);
// Dedicated, optional Blackbox fields. Arrays: N,E; mm, mm/s, mm/s^2.
// Flags low bits: estimate, IMU, bin, GPS clock, provisional, configured;
// status in bits 16..23. Validity must be checked before interpreting values.
enum {
    PH_LOG_ESTIMATE=1U<<0, PH_LOG_IMU=1U<<1, PH_LOG_BIN=1U<<2,
    PH_LOG_CLOCK=1U<<3, PH_LOG_PROVISIONAL=1U<<4, PH_LOG_CONFIGURED=1U<<5
};
enum {
    PH_POS_N, PH_POS_E, PH_VEL_N, PH_VEL_E, PH_ACC_N, PH_ACC_E,
    PH_IMU_N, PH_IMU_E, PH_EST_ACC_N, PH_EST_ACC_E,
    PH_FLAGS, PH_IMU_SEQ, PH_IMU_AGE, PH_BIN_AGE, PH_GPS_AGE,
    PH_GPS_ACCEPTED, PH_GPS_REJECTED, PH_RESETS, PH_CLOCK_RESIDUAL,
    PH_TICK, PH_GPS_SEQ, PH_CTRL_TARGET_N, PH_CTRL_TARGET_E,
    PH_CTRL_ROLL, PH_CTRL_PITCH, PH_CTRL_N, PH_CTRL_E, PH_CTRL_FLAGS, PH_CTRL_VEL_N, PH_CTRL_VEL_E, PH_VERT_START, PH_3D_START=PH_VERT_START+VH_LOG_COUNT,
#ifdef USE_3D_HOLD
    PH_3DC_START=PH_3D_START+H3_LOG_COUNT,
    PH_LOG_COUNT=PH_3DC_START+H3C_LOG_COUNT
#else
    PH_LOG_COUNT=PH_3D_START
#endif

};
// Controller-specific flags. Targets in mm; angles in centidegrees.
enum {
    PH_CTRL_SWITCH=1U<<0, PH_CTRL_REQUEST=1U<<1, PH_CTRL_TARGET=1U<<2,
    PH_CTRL_VALID=1U<<3, PH_CTRL_PROVISIONAL=1U<<4, PH_CTRL_RX_OK=1U<<5,
    PH_CTRL_CONFLICT=1U<<6, PH_CTRL_NEED_OFF=1U<<7, PH_CTRL_ARMED=1U<<8,
    PH_CTRL_READY=1U<<9, PH_CTRL_LARGE_STICK=1U<<10, PH_CTRL_BRAKING=1U<<11,
    PH_CTRL_RECOVERING=1U<<12, PH_CTRL_BENCH_APPLIED=1U<<13, PH_CTRL_FLIGHT_APPLIED=1U<<14, PH_CTRL_SLEWING=1U<<15, PH_CTRL_ANGLE_FALLBACK=1U<<16
};
void posholdShadowReadFusionLog(timeUs_t now,int32_t values[PH_LOG_COUNT]);
#endif


