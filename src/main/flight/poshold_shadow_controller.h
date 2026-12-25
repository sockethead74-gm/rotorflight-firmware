/* GPL-3.0-or-later. Diagnostic controller port from RF shadow v0.2. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "flight/poshold_shadow_filter.h"
#define SH_HISTORY 64
/* Fixed 100 Hz ticks, cm, cm/s, cm/s², true-north heading degrees. */
typedef struct { uint32_t tick; float a[2]; positionKalman_t k[2]; } sh_history;
typedef struct { uint32_t tick; float p[2],v[2],velocityVariance; bool valid; } sh_gps;
typedef struct { float north,east,pitch,roll; bool valid; } sh_output;
typedef struct { sh_history h[SH_HISTORY]; uint32_t now,lastGps,firstTick; bool started,engaged,haveGps; float target[2],integral[2]; } sh_state;
void sh_reset(sh_state *s);
bool sh_step(sh_state *s,uint32_t tick,const float a[2],bool imuValid,const sh_gps *gps);
sh_output sh_control(sh_state *s,bool requested,bool headingValid,float heading);
