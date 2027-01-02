// GPL-3.0-or-later. GPS Hold v0.10, controller core and flight adapter.
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef enum { H3C_OFF, H3C_ALIGN, H3C_BRAKE, H3C_HOLD, H3C_SLEW } h3cMode_t;
typedef struct {
    float trackingTolerance,kpRadial,kiRadial,kdRadial,kpAxial,kiAxial,kdAxial,brakingAccel,brakingMin,brakingTime,slewAccel,jerk,rate,angularAccel,alignStart,alignFull,exitSpeed,settle,blend;
    float slewDecel,slewAccelTime,slewDecelTime,slewAccelJerk,slewDecelJerk,accelFF;
    float slewAccelZ,slewDecelZ,slewAccelTimeZ,slewDecelTimeZ,slewAccelJerkZ,slewDecelJerkZ;
    float hoverPitch,pitchMin,pitchMax,maxXY,maxZ,minZ,deadbandXY,deadbandZ;
    float integralMax,tiltLow,tiltLowSpeed,tiltHighSpeed,airflowComp,rotorRadius;
    float dragPct[3]; // drag/weight in percent at 20 m/s, body axes: X linear, Y/Z quadratic
    float alignMinSpeed,alignMaxAngle,trimGain; // path braking: m/s, disc-to-path deg (0=off), 1=nominal
    bool uprightOnly,verticalOnly;
} h3cConfig_t;
typedef struct {
    float p[3],v[3],a[3],r[3][3],yaw,cyclic[2],pitch,gyro[2],dt;
    bool request,valid;
    float appliedPitch,rpm;
    bool captureSampleValid;
    bool floorRecovery; // arrest the descent; never follow a descending path
    bool waypointTrigger, waypointAllowed, waypointAbsolute, waypointHold;
    float waypointOffset[3], waypointSpeed, waypointPositionTolerance, waypointVelocityTolerance;
} h3cInput_t;
enum {
    H3C_LIMIT_TARGET=1U<<0, H3C_LIMIT_COLLECTIVE=1U<<1,
    H3C_LIMIT_ALIGNMENT=1U<<2, H3C_LIMIT_BLEND=1U<<3,
    H3C_LIMIT_RATE=1U<<4, H3C_LIMIT_ANG_ACCEL=1U<<5, H3C_LIMIT_TILT=1U<<6, H3C_LIMIT_UP_THRUST=1U<<7,
    H3C_LOG_SLEW_DECEL=1U<<8 // diagnostic phase bit; not physical saturation
};
typedef struct {
    h3cMode_t mode;
    float sign, thrustSign; // recovery orientation, instantaneous signed thrust
    float target[3], vref[3], integral[3], accel[3], thrust[3], rate[2], pitch;
    float path[3],pathOrigin[3],brakeAccel,trim; // ALIGN: latched direction, origin, decel target, collective trim
    bool pathStarted,pathEnded;
    float pathStall;
    float alignment,authority,settled,elapsed,hover,engagePitch;
    float neutralPitch,captureTime,captureSum;
    float targetAccel[3],accelLimit,trajectoryJerk;
    bool trajectoryDecel,trajectorySplit;
    float trajectoryJerkGroup[2];
    float refPosition[3],axisTarget[3],feedforward[3],tiltLimit,airflowPitch,rpmReference,rpmScale,currentRpm;
    uint32_t limitFlags;
    bool initialSlew;
    bool waypointActive, waypointBraking;
    float waypointTarget[3];
    bool neutralCaptured;
    bool cyclicReady; // cyclic has been inside its deadband since engagement
    bool established, neutralReady, saturated, valid;
} h3cState_t;
// Telemetry-only state: preserve the internal trajectory mode.
static inline int16_t h3cTelemetryMode(const h3cState_t *s) { return s->waypointActive ? 5 : (int16_t)s->mode; }
// Waypoint outer heading loop; rate uses Rotorflight gyro sign (CW negative).
typedef struct { bool latched,active; float heading,rate; } h3cWaypointYaw_t;
bool h3cWaypointYawStep(h3cWaypointYaw_t *s,const h3cInput_t *i,const float target[3],
    bool request,bool upright,bool settled,bool horizontal,float kp,float maxRate,float tolerance);
void h3cReset(h3cState_t *s);
bool h3cStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *in);
#ifdef USE_GPS_HOLD
#include "common/time.h"
void gpsHoldControllerUpdate(timeUs_t now);
bool gpsHoldFlightAuthority(void);
int16_t gpsHoldTelemetryValue(timeUs_t now);
#include "flight/box_mode.h"
uint8_t gpsBoxStatus(timeUs_t now);
int16_t gpsBoxAltitude(timeUs_t now);
bool gpsBoxAck(boxDimensions_t dims);
void gpsBoxResetReference(void);
bool gpsBoxHome(timeUs_t now,int32_t *lat,int32_t *lon,uint16_t *heading);
bool gpsWaypointSnapshot(timeUs_t now, uint32_t *id, int32_t out[3]);
bool gpsWaypointAck(timeUs_t now, uint32_t id, const int32_t data[3]);
bool gpsWaypointSyncRequired(timeUs_t now);

float gpsHoldApplyRate(timeUs_t now,unsigned axis,float manual);
float gpsHoldApplyCollective(timeUs_t now,float manual);
enum { H3C_LOG_COUNT=50 };
void gpsHoldReadControllerLog(timeUs_t now,int32_t out[H3C_LOG_COUNT]);
#endif

