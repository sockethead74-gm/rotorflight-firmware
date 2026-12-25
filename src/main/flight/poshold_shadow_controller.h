/* GPL-3.0-or-later. Horizontal shadow port of Betaflight 2026.12.2. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "flight/poshold_shadow_filter.h"
/* Fixed 100 Hz ticks, cm, cm/s, cm/s², true-north heading degrees. */
typedef struct { uint32_t tick; float p[2],v[2],positionVariance,velocityVariance; uint16_t holdTicks; bool valid; } sh_gps;
typedef struct { float north,east,pitch,roll; bool valid; } sh_output;
typedef struct {
    positionKalman_t k[2];
    sh_gps gps;
    uint32_t now,lastGps;
    bool started,engaged,braking,slewing;
    float target[2],integral[2],virtualError[2],targetVelocity[2];
} sh_state;
// Betaflight integer gain settings and precomputed coefficients.
typedef struct { uint8_t p,i,d,a,maxAngle,brakeMaxAngle,slewDeadband; uint16_t brakeExitSpeed,slewMaxSpeed; } sh_tuning_t;
typedef struct { float kp,ki,kd,ka,drag,maxAngle,brakeMaxAngle,brakeExitSpeed,slewMaxSpeed,slewDeadband; } sh_gains_t;
bool sh_make_gains(const sh_tuning_t *t,sh_gains_t *g);
void sh_reset(sh_state *s);
float sh_gps_accuracy_r(uint32_t accuracyMm,float accuracyDenom,float baseR,float maxR);
bool sh_step(sh_state *s,uint32_t tick,const float a[2],bool imuValid,const sh_gps *gps);
sh_output sh_control_stick(sh_state *s,bool requested,bool headingValid,float heading,const sh_gains_t *g,const float stick[2]);
sh_output sh_control(sh_state *s,bool requested,bool headingValid,float heading,const sh_gains_t *g);
