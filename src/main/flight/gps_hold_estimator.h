// GPL-3.0-or-later. GPS Hold v0.4: diagnostic estimator, no actuator interface.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "flight/gps_hold_kalman.h"
#include "flight/vertical_estimator.h"

#define GPS_HOLD_PERIOD_US 5000U
#define GPS_HOLD_FRESH_US 500000U
enum { H3_XY=1, H3_Z=2, H3_IMU=4, H3_MAG=8, H3_GPS=16, H3_BARO=32, H3_GPS_Z=64, H3_DEGRADED_Z=128 };
typedef struct {
    bool valid, horizontal, velocity, altitude;
    uint32_t sequence, epoch, receipt, intervalUs;
    float p[3], v[3], rP, rV, rZ, rVerticalV;
} gpsHoldGps_t;
typedef struct {
    uint32_t stamp;
    float altitude;
    bool valid;
} gpsHoldBaro_t;
typedef struct {
    positionKalman_t xy[2];
    verticalEstimator_t z;
    float p[3], v[3], a[3];
    float drift, baroOrigin, gpsOrigin;
    uint32_t lastGps, lastBaro, acceptedBaro, acceptedGpsZ, acceptedGpsAlt, startedZ, tick;
    bool xyStarted, zStarted, haveGps, haveBaro, haveGpsOrigin, haveBaroAccepted, haveGpsZAccepted, haveGpsAltAccepted;
    gpsHoldGps_t gps;
    unsigned flags;
} gpsHoldState_t;
void gpsHoldReset(gpsHoldState_t *s);
void gpsHoldStep(gpsHoldState_t *s, uint32_t now, const float a[3], bool imu, bool mag,
                const gpsHoldGps_t *g, const gpsHoldBaro_t *b, float driftTau);
#ifdef USE_GPS_HOLD
#include "flight/gps_hold_imu.h"
#include "common/time.h"
void gpsHoldInit(void);
void gpsHoldCapture(timeUs_t now, const gpsHoldImuSample_t *sample);
void gpsHoldUpdate(timeUs_t now);
unsigned gpsHoldEstimateFlags(timeUs_t now);
bool gpsHoldGetEstimate(timeUs_t now,gpsHoldState_t *out);
bool gpsHoldOriginToLatLon(const float p[3],int32_t *lat,int32_t *lon);
enum { H3_LOG_COUNT=18 };
void gpsHoldReadLog(timeUs_t now, int32_t values[H3_LOG_COUNT]);
#endif

