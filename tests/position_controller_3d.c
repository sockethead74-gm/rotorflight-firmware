// Source-only tests, not executed during v0.2 development.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "flight/position_controller.h"
static h3cConfig_t config(void) {
    return (h3cConfig_t){.kpPos=1,.kp=2,.ki=.3f,.kpZ=2,.kiZ=.3f,.accel=3,.decel=3,
        .rate=300,.angularAccel=1500,.alignStart=45,.alignFull=15,.exitSpeed=.3f,.settle=.3f,
        .blend=.2f,.hoverUp=5,.hoverInv=6,.pitchMin=-10,.pitchMax=10,.maxXY=5,.maxZ=5,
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
    i.v[0]=3;h3cReset(&s);
    assert(h3cStep(&s,&c,&i));
    assert(s.accel[0]<0 && s.rate[1]<0 && s.mode!=H3C_HOLD);
    assert(hypotf(s.rate[0],s.rate[1])<=7.501f);
    i=upright();i.r[1][1]=1;i.r[2][2]=-1;
    h3cReset(&s);assert(h3cStep(&s,&c,&i));
    assert(s.sign==1 && s.mode==H3C_ALIGN && s.pitch==0 && fabsf(s.rate[0])>0);
    c.uprightOnly=false;h3cReset(&s);i.pitch=-6;
    assert(h3cStep(&s,&c,&i));assert(s.sign==-1 && s.pitch<0);
    i.request=false;assert(!h3cStep(&s,&c,&i));assert(!s.valid && s.mode==H3C_OFF);
    i=upright();i.valid=false;assert(!h3cStep(&s,&c,&i));
    puts("3D controller core checks passed");
}
