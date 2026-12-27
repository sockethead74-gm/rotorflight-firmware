// GPL-3.0-or-later. Host regression tests for v0.3 trajectory and recovery.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "flight/gps_hold_controller.h"
static h3cConfig_t config(void) {
    return (h3cConfig_t){.kpPos=1,.kp=2,.ki=.1f,.kd=.26f,.kpZ=5.88f,.kiZ=1.96f,
        .brakingAccel=10,.brakingMin=2,.brakingTime=1,.slewAccel=3,
        .rate=300,.angularAccel=1500,.alignStart=45,.alignFull=15,.exitSpeed=.6f,.settle=.3f,
        .blend=.2f,.hoverPitch=5,.pitchMin=-14,.pitchMax=14,.maxXY=7.0f,.maxZ=5,
        .minZ=.3f,.deadbandXY=.02f,.deadbandZ=3,.uprightOnly=true};
}
static h3cInput_t upright(void) {
    return (h3cInput_t){.valid=true,.request=true,.dt=.005f,.pitch=5,.appliedPitch=5,
        .captureSampleValid=true,.r={{1,0,0},{0,-1,0},{0,0,1}}};
}
static float magnitude(const float v[3]) {return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);}
static void step(h3cState_t *s,h3cConfig_t *c,h3cInput_t *i) {
    assert(h3cStep(s,c,i));assert(s->valid);
    assert(magnitude(s->targetAccel)<=s->accelLimit+.005f);
    assert(s->pitch>=c->pitchMin && s->pitch<=c->pitchMax);
}
int main(void) {
    h3cConfig_t c=config();h3cInput_t i=upright();h3cState_t s;
    h3cReset(&s);
    // Zero speed: limit floor is not an acceleration demand.
    step(&s,&c,&i);assert(s.accelLimit==2 && magnitude(s.accel)<.001f);
    for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    assert(s.mode==H3C_HOLD && s.established && s.neutralCaptured && s.neutralReady);
    assert(fabsf(s.pitch-5)<.01f);
    // Slew target acceleration, not PID output, is capped.
    i.cyclic[0]=1;i.pitch=10;step(&s,&c,&i);
    assert(s.mode==H3C_SLEW && s.accelLimit==3);
    i.cyclic[0]=0;i.pitch=5;i.v[0]=2;step(&s,&c,&i);
    assert(s.established && s.accelLimit==3 && s.mode==H3C_BRAKE);
    assert(magnitude(s.accel)>3);
    // Start at measured velocity, use norm-based acceleration target.
    i=upright();i.v[0]=3;i.v[2]=4;h3cReset(&s);
    step(&s,&c,&i);assert(fabsf(s.accelLimit-5)<.001f);
    assert(fabsf(s.vref[0]-2.985f)<.001f && fabsf(s.vref[2]-3.98f)<.001f);
    assert(fabsf(magnitude(s.targetAccel)-5)<.001f);
    // User's recorded second engagement, no sideways recovery or zero pitch.
    i=upright();i.v[0]=-1.219f;i.v[1]=.971f;i.v[2]=1.873f;i.pitch=7.33f;
    h3cReset(&s);step(&s,&c,&i);assert(s.alignment<20 && s.pitch>0 && s.mode==H3C_BRAKE);
    // Cyclic interrupts initial braking even when collective has not crossed neutral.
    i=upright();i.v[0]=.5f;i.pitch=10;h3cReset(&s);step(&s,&c,&i);
    i.cyclic[0]=.5f;step(&s,&c,&i);
    assert(s.mode==H3C_SLEW && !s.neutralReady && fabsf(s.vref[2])<.001f);
    i.cyclic[0]=0;step(&s,&c,&i);assert(s.mode==H3C_BRAKE);
    i.pitch=5;step(&s,&c,&i);assert(s.neutralReady);
    i.pitch=10;step(&s,&c,&i);assert(s.mode==H3C_SLEW && s.vref[2]>0);
    i.pitch=5;step(&s,&c,&i);assert(s.mode==H3C_BRAKE);
    // Capture a 1 s mean of applied collective, distinct from thrust reference.
    i=upright();i.appliedPitch=5.81f;h3cReset(&s);
    for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    assert(s.neutralCaptured && fabsf(s.neutralPitch-5.81f)<.002f && s.hover==5);
    i.pitch=8.87f;step(&s,&c,&i);assert(s.mode==H3C_SLEW);
    // Neutral capture is not a command: a shifted band must wait for re-entry.
    i=upright();i.appliedPitch=8.5f;h3cReset(&s);
    for(unsigned k=0;k<310;k++) step(&s,&c,&i);
    assert(s.neutralCaptured && !s.neutralReady && s.mode==H3C_HOLD);
    i.pitch=8.5f;step(&s,&c,&i);assert(s.neutralReady && s.mode==H3C_HOLD);
    // Full negative collective still available to brake upward motion above g.
    c=config();c.blend=0;c.kiZ=0;
    i=upright();i.v[2]=12;h3cReset(&s);step(&s,&c,&i);
    assert(s.sign==1 && s.thrustSign==-1 && s.pitch<0 && s.accelLimit==10);
    assert(fabsf(s.targetAccel[2]+10)<.002f);
    c.uprightOnly=false;i.r[1][1]=1;i.r[2][2]=-1;i.pitch=-5;h3cReset(&s);step(&s,&c,&i);
    assert(s.sign==-1 && s.thrustSign==1 && s.pitch>0);
    c=config();c.blend=0;c.brakingAccel=100;c.brakingTime=.1f;
    i=upright();i.v[2]=60;h3cReset(&s);step(&s,&c,&i);
    assert(s.accelLimit==100 && s.pitch==-14 && s.saturated && (s.limitFlags&H3C_LIMIT_COLLECTIVE));
    i.v[2]=-60;h3cReset(&s);step(&s,&c,&i);assert(s.pitch==14 && s.saturated);
    c.brakingAccel=100.01f;h3cReset(&s);assert(!h3cStep(&s,&c,&i));
    c=config();c.brakingMin=11;assert(!h3cStep(&s,&c,&i));
    // Upright-only recovery retains alignment gating and rate limits.
    c=config();i=upright();i.r[1][1]=1;i.r[2][2]=-1;h3cReset(&s);step(&s,&c,&i);
    assert(s.sign==1 && s.mode==H3C_ALIGN && s.pitch==0 && fabsf(s.rate[0])>0);
    assert(hypotf(s.rate[0],s.rate[1])<=7.501f);
    c.uprightOnly=false;i.pitch=-5;h3cReset(&s);step(&s,&c,&i);
    assert(s.sign==-1 && s.pitch<0);
    i.request=false;assert(!h3cStep(&s,&c,&i));assert(!s.valid && s.mode==H3C_OFF);
    i=upright();i.valid=false;assert(!h3cStep(&s,&c,&i));
    // Simplified vertical plant, 40% hover-reference error. PID must be able
    // to command more than 2 m/s² equivalent thrust correction near hover.
    c=config();i=upright();i.pitch=7;i.appliedPitch=7;h3cReset(&s);
    for(unsigned k=0;k<4000;k++) {
        step(&s,&c,&i);
        i.a[2]=9.80665f*(s.pitch/7-1);i.v[2]+=i.a[2]*i.dt;i.p[2]+=i.v[2]*i.dt;i.appliedPitch=s.pitch;
    }
    assert(s.established && fabsf(i.v[2])<.02f && fabsf(s.pitch-7)<.03f && s.integral[2]>3);
    puts("GPS Hold v0.4 trajectory, slew, neutral, recovery and model mismatch checks passed");
}
