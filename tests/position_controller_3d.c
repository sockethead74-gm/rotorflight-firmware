// Source-only tests, not executed during v0.2 development.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "flight/position_controller.h"
static h3cConfig_t config(void) {
    return (h3cConfig_t){.kpPos=1,.kp=2,.ki=.3f,.kpZ=2,.kiZ=.3f,.brakingAccel=10,.slewAccel=3,
        .rate=300,.angularAccel=1500,.alignStart=45,.alignFull=15,.exitSpeed=.3f,.settle=.3f,
        .blend=.2f,.hoverPitch=5,.pitchMin=-10,.pitchMax=10,.maxXY=5,.maxZ=5,
        .minZ=.3f,.deadbandXY=.02f,.deadbandZ=3,.uprightOnly=true};
}
static h3cInput_t upright(void) {
    return (h3cInput_t){.valid=true,.request=true,.dt=.005f,.pitch=5,.r={{1,0,0},{0,-1,0},{0,0,1}}};
}
int main(void) {
    h3cConfig_t c=config();h3cInput_t i=upright();h3cState_t s;
    h3cReset(&s);
    for(unsigned k=0;k<100;k++) assert(h3cStep(&s,&c,&i));
    assert(s.mode==H3C_HOLD && fabsf(s.pitch-5)<.01f);
    assert(s.established);
    // A: after first capture, use slew limit in all axes, including stick release.
    i.cyclic[0]=1; i.cyclic[1]=1; i.pitch=10;
    assert(h3cStep(&s,&c,&i));assert(s.mode==H3C_SLEW);
    assert(hypotf(hypotf(s.accel[0],s.accel[1]),s.accel[2])<=3.001f);
    i.cyclic[0]=i.cyclic[1]=0;i.pitch=5;i.v[0]=12;
    assert(h3cStep(&s,&c,&i));assert(s.established);
    assert(hypotf(hypotf(s.accel[0],s.accel[1]),s.accel[2])<=3.001f);
    // Initial fast motion uses the 10 m/s² cap, not the slew cap.
    i=upright();i.v[0]=12;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));assert(!s.established);
    assert(fabsf(s.accel[0]+10)<.001f);
    // Above-g downward braking preserves upright attitude, using negative pitch.
    // Disable integrator and entry blend for exact force/attitude assertions.
    c.kiZ=0;c.blend=0;
    i=upright();i.v[2]=12;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));
    assert(s.sign==1 && s.thrustSign==-1 && s.pitch<0);
    assert(fabsf(s.accel[2]+10)<.001f && fabsf(s.thrust[2]+.19335f)<.001f);
    assert(fabsf(s.rate[0])<.001f && fabsf(s.rate[1])<.001f);
    // At zero required thrust, hold the hover attitude, command zero pitch.
    i.v[2]=9.80665f/2;
    assert(h3cStep(&s,&c,&i));
    assert(s.sign==1 && s.thrustSign==0 && fabsf(s.pitch)<.001f);
    assert(fabsf(s.rate[0])<.001f && fabsf(s.rate[1])<.001f);
    // As climb slows, resume positive collective without changing orientation.
    i.v[2]=3;
    assert(h3cStep(&s,&c,&i));
    assert(s.sign==1 && s.thrustSign==1 && s.pitch>0 && s.alignment<.01f);
    // Inverted-capable engagement chooses the upright axis for an upright
    // aircraft even if the force is directed down; inverted aircraft uses
    // positive collective temporarily to create the same downward force.
    c.uprightOnly=false;i=upright();i.v[2]=12;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));assert(s.sign==1 && s.thrustSign==-1 && s.pitch<0);
    const float negativeMagnitude=-s.pitch;
    i.r[1][1]=1;i.r[2][2]=-1;i.pitch=-5;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));assert(s.sign==-1 && s.thrustSign==1 && s.pitch>0);
    assert(fabsf(s.pitch-negativeMagnitude)<.001f);
    i.v[2]=3;assert(h3cStep(&s,&c,&i));
    assert(s.sign==-1 && s.thrustSign==-1 && s.pitch<0 && s.alignment<.01f);
    // The configured acceleration ceiling can reach 100 m/s², but pitch
    // saturates at the airframe-specific bounds, not a separate hold limit.
    c=config();c.brakingAccel=100;c.slewAccel=100;c.pitchMin=-12;c.pitchMax=14;c.blend=0;
    i=upright();i.v[2]=60;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));assert(fabsf(s.accel[2]+100)<.001f && s.pitch==-12 && s.saturated);
    i.v[2]=-60;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));assert(fabsf(s.accel[2]-100)<.001f && s.pitch==14 && s.saturated);
    c.brakingAccel=100.01f;h3cReset(&s);assert(!h3cStep(&s,&c,&i));
    c=config();c.uprightOnly=true;c.kiZ=.3f;c.blend=.2f;
    i=upright();i.v[0]=3;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));
    assert(s.accel[0]<0 && s.rate[1]<0 && s.mode!=H3C_HOLD);
    assert(hypotf(s.rate[0],s.rate[1])<=7.501f);
    i=upright();i.r[1][1]=1;i.r[2][2]=-1;
    h3cReset(&s);assert(h3cStep(&s,&c,&i));
    assert(s.sign==1 && s.mode==H3C_ALIGN && s.pitch==0 && fabsf(s.rate[0])>0);
    c.uprightOnly=false;h3cReset(&s);i.pitch=-5;
    assert(h3cStep(&s,&c,&i));assert(s.sign==-1 && s.pitch<0);
    i.request=false;assert(!h3cStep(&s,&c,&i));assert(!s.valid && s.mode==H3C_OFF);
    i=upright();i.valid=false;assert(!h3cStep(&s,&c,&i));
    puts("3D controller core checks passed");
}
