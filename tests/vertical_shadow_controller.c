#include <assert.h>
#include <stdio.h>
#include "../src/main/flight/vertical_shadow_controller.h"

static const vsConfig_t config = {1.5f, 0.5f, 0, 1.0f, 0.5f, 0.0f, 14.0f, 5.0f};
static vsInput_t input = {.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,.manualPitch=5};
static void steps(vsController_t *s, unsigned n) { while(n--) vsControllerStep(s,&config,&input); }

int main(void) {
    vsController_t s={0};
    input.requested=true; steps(&s,1); assert(s.mode==VS_LOCKOUT);
    input.requested=false; input.v=2; input.a=1; steps(&s,1);
    assert(s.hoverValid && s.mode==VS_OFF && s.hover==5 && s.command==0);
    input.a=0;
    input.v=1; input.manualPitch=6; input.requested=true; steps(&s,1);
    assert(s.mode==VS_BRAKE && s.targetV==0 && s.p<0 && s.d==0);
    assert(fabsf(s.integral + .005f)<.0001f && fabsf(s.command - 3.495f)<.001f);
    assert(s.hover==5);
    input.v=.1f; input.z=1; steps(&s,20); assert(s.mode==VS_BRAKE);
    input.v=.16f; steps(&s,1); assert(s.settle==0);
    input.v=.1f; steps(&s,31); assert(s.mode==VS_HOLD && s.targetZ==1);
    input.z=2; steps(&s,1); assert(s.targetV==-.5f);
    input.v=2; steps(&s,200); assert(s.mode==VS_HOLD && s.command>=0 && s.command<=14);
    assert(fabsf(s.integral)<=5);
    input.eligible=false; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.command==0);
    input.eligible=true; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.command==0);
    input.requested=false; input.v=0; steps(&s,1); assert(s.hoverValid);
    input.requested=true; input.v=-1; steps(&s,1); assert(s.mode==VS_BRAKE && s.p>0);
    vsConfig_t withD=config; withD.kd=1; input.a=1; vsControllerStep(&s,&withD,&input); assert(s.d<0);
    input.attitudeAllowed=false; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.hoverValid);
    input.attitudeAllowed=true; steps(&s,1); assert(s.mode==VS_LOCKOUT);
    input.requested=false; steps(&s,1); assert(s.mode==VS_OFF);
    input.requested=true; steps(&s,1); assert(s.mode==VS_BRAKE);
    input.a=NAN; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.command==0);
    // Active rate profile and independently configured mixer input limits.
    float lo, hi;
    assert(vsPitchBounds(-14/.012f,14/.012f,-1083,1083,&lo,&hi));
    assert(fabsf(lo+12.996f)<.001f && fabsf(hi-12.996f)<.001f);
    assert(vsPitchBounds(-8/.012f,8/.012f,-1083,1083,&lo,&hi));
    assert(fabsf(lo+8)<.001f && fabsf(hi-8)<.001f);
    assert(vsPitchBounds(-14/.012f,14/.012f,-800,1000,&lo,&hi));
    assert(fabsf(lo+9.6f)<.001f && fabsf(hi-12)<.001f);
    assert(!vsPitchBounds(NAN,1000,-1000,1000,&lo,&hi));
    assert(!vsPitchBounds(-1000,1000,1000,-1000,&lo,&hi));

    // Configure 7.5 degrees, engage while descending, then switch 14 -> 8.
    // Upper correction is now only +0.5 degrees; neither command nor integral
    // may wind up into the reduced envelope.
    s=(vsController_t){0};
    input=(vsInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .manualPitch=7.5f};
    vsConfig_t high=config; high.hoverPitch=7.5f;
    vsControllerStep(&s,&high,&input); assert(s.hoverValid && fabsf(s.hover-7.5f)<.001f);
    input.requested=true; input.v=-2; for (int n=0;n<100;n++) vsControllerStep(&s,&high,&input);
    assert(s.mode==VS_BRAKE && s.command>8);
    vsConfig_t narrow=high; narrow.minPitch=0; narrow.maxPitch=8;
    vsControllerStep(&s,&narrow,&input);
    assert(s.mode==VS_BRAKE && s.command<=8 && s.limited);
    float oldI=s.integral;
    for (int n=0;n<100;n++) vsControllerStep(&s,&narrow,&input);
    assert(s.command<=8 && s.integral<=oldI+.0001f);
    // An even narrower profile excludes configured hover: lock out.
    narrow.maxPitch=7;
    vsControllerStep(&s,&narrow,&input);
    assert(s.mode==VS_LOCKOUT && !s.hoverValid && s.command==0);
    narrow.maxPitch=8;
    vsControllerStep(&s,&narrow,&input); assert(s.mode==VS_LOCKOUT);
    input.requested=false; vsControllerStep(&s,&narrow,&input); assert(s.mode==VS_OFF);
    input.requested=true; vsControllerStep(&s,&narrow,&input); assert(s.mode==VS_BRAKE);
    // Test asymmetric lower mixer clamp and anti-windup.
    s=(vsController_t){0};
    input=(vsInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .manualPitch=5};
    steps(&s,1);
    input.requested=true; input.v=2; steps(&s,100);
    narrow=config; narrow.minPitch=4.8f; narrow.maxPitch=12;
    vsControllerStep(&s,&narrow,&input);
    assert(s.command>=4.8f && s.limited);
    oldI=s.integral;
    for (int n=0;n<100;n++) vsControllerStep(&s,&narrow,&input);
    assert(s.command>=4.8f && s.integral>=oldI-.0001f);
    // Widening restores authority without modifying the nominal pitch scale.
    vsControllerStep(&s,&config,&input); assert(s.command>=0 && s.command<4.8f);
    // Exercise malformed bounds: never produce a shadow command.
    narrow.minPitch=13; narrow.maxPitch=12;
    vsControllerStep(&s,&narrow,&input); assert(s.mode==VS_LOCKOUT && s.command==0);

    // Both directions reach the full 0..14 degree envelope, and the
    // integral does not accumulate further into sustained saturation.
    s=(vsController_t){0};
    input=(vsInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,.manualPitch=5};
    steps(&s,1); input.requested=true; input.v=-10; steps(&s,1);
    assert(s.mode==VS_BRAKE && s.limited && fabsf(s.command-14)<.001f);
    oldI=s.integral; steps(&s,500); assert(fabsf(s.integral-oldI)<.001f);
    input.v=10; steps(&s,500); assert(s.limited && fabsf(s.command)<.001f);
    oldI=s.integral; steps(&s,500); assert(fabsf(s.integral-oldI)<.001f);
    vsConfig_t custom=config; custom.maxPitch=8;
    input.v=-10;
    vsControllerStep(&s,&custom,&input); assert(fabsf(s.command-8)<.001f && s.limited);
    // After positive saturation, an opposing error unwinds the integrator.
    input.requested=false; steps(&s,1);
    input.requested=true; input.v=-1; steps(&s,200);
    assert(s.integral>0);
    oldI=s.integral; input.v=1; steps(&s,10); assert(s.integral<oldI);
    // Captured entry pitch and blend timing, no stick movement changes entry.
    input.requested=false; steps(&s,1);
    input.manualPitch=6; input.requested=true; input.v=-2; steps(&s,1);
    assert(s.engagePitch==6);
    input.manualPitch=1; steps(&s,5); assert(s.engagePitch==6);
    assert(vsBlendPitch(6,10,0,200,0,14)==6);
    assert(vsBlendPitch(6,10,100000,200,0,14)==8);
    assert(vsBlendPitch(6,10,200000,200,0,14)==10);
    assert(vsBlendPitch(6,10,0,0,0,14)==10);
    assert(vsBlendPitch(-1,10,0,200,0,14)==0);
    input.requested=false; steps(&s,1);
    assert(s.mode==VS_OFF && s.command==0 && s.integral==0 && s.engagePitch==0);

    // Reproduce both high-speed engagement cases from the v0.4 flight.
    // A zero-initialized I receives only the normal first integration step.
    s=(vsController_t){0};
    input=(vsInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .manualPitch=7.2f,.v=2.98f};
    steps(&s,1); input.requested=true; steps(&s,1);
    assert(s.mode==VS_BRAKE && fabsf(s.integral + .0149f)<.0001f);
    assert(fabsf(s.command - .5151f)<.001f);
    input.requested=false; steps(&s,1);
    input.manualPitch=2.556f; input.v=-2.9f; input.requested=true; steps(&s,1);
    assert(s.mode==VS_BRAKE && fabsf(s.integral - .0145f)<.0001f);
    assert(fabsf(s.command - 9.3645f)<.001f);
    // Retain accumulated I when braking settles into HOLD.
    input.v=-1; steps(&s,20); oldI=s.integral;
    input.v=0; steps(&s,31);
    assert(s.mode==VS_HOLD && fabsf(s.integral-oldI)<.0001f);

    puts("Vertical hold: fixed feedforward, entry blend, braking, hold, limits, D feedback, lockout passed");
}
