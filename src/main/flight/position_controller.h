// GPL-3.0-or-later. 3D Hold v0.2, controller core and flight adapter.
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef enum { H3C_OFF, H3C_ALIGN, H3C_BRAKE, H3C_HOLD, H3C_SLEW } h3cMode_t;
typedef struct {
    float kpPos,kp,ki,kd,kpZ,kiZ,kdZ,brakingAccel,slewAccel,rate,angularAccel,alignStart,alignFull,exitSpeed,settle,blend;
    float hoverUp,hoverInv,pitchMin,pitchMax,maxXY,maxZ,minZ,deadbandXY,deadbandZ;
    bool uprightOnly,verticalOnly,adapt;
} h3cConfig_t;
typedef struct {
    float p[3],v[3],a[3],r[3][3],yaw,cyclic[2],pitch,gyro[2],dt;
    bool request,valid;
} h3cInput_t;
typedef struct {
    h3cMode_t mode;
    float sign, thrustSign; // recovery orientation, instantaneous signed thrust
    float target[3], vref[3], integral[3], accel[3], thrust[3], rate[2], pitch;
    float alignment,authority,settled,elapsed,hover,engagePitch;
    float neutralPitch;
    bool established, neutralReady, saturated, valid;
} h3cState_t;
void h3cReset(h3cState_t *s);
bool h3cStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *in);
#ifdef USE_3D_HOLD
#include "common/time.h"
void hold3dControllerUpdate(timeUs_t now);
bool hold3dOwnsControl(void);
float hold3dApplyRate(timeUs_t now,unsigned axis,float manual);
float hold3dApplyCollective(timeUs_t now,float manual);
enum { H3C_LOG_COUNT=21 };
void hold3dReadControllerLog(timeUs_t now,int32_t out[H3C_LOG_COUNT]);
#endif
