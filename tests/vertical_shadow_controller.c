#include <assert.h>
#include <stdio.h>
#include "../src/main/flight/vertical_shadow_controller.h"

static const vhConfig_t config = {.kp=1.5f,.ki=.5f,.kd=0,.altitudeKp=1,.maxVelocity=.5f,.minPitch=0,.maxPitch=14,.hoverPitch=5};
static vhInput_t input = {.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,.manualPitch=5};
static void steps(vhController_t *s, unsigned n) { while(n--) vhControllerStep(s,&config,&input); }

int main(void) {
    vhController_t s={0};
    input.requested=true; steps(&s,1); assert(s.mode==VH_LOCKOUT);
    input.requested=false; input.v=2; input.a=1; steps(&s,1);
    assert(s.hoverValid && s.mode==VH_OFF && s.hover==5 && s.command==0);
    input.a=0;
    input.v=1; input.manualPitch=6; input.requested=true; steps(&s,1);
    assert(s.mode==VH_BRAKE && s.targetV==0 && s.p<0 && s.d==0);
    assert(fabsf(s.integral + .005f)<.0001f && fabsf(s.command - 3.495f)<.001f);
    assert(s.hover==5);
    input.v=.1f; input.z=1; steps(&s,20); assert(s.mode==VH_BRAKE);
    input.v=.16f; steps(&s,1); assert(s.settle==0);
    input.v=.1f; steps(&s,31); assert(s.mode==VH_HOLD && s.targetZ==1);
    input.z=2; steps(&s,1); assert(s.targetV==-.5f);
    input.v=2; steps(&s,200); assert(s.mode==VH_HOLD && s.command>=0 && s.command<=14);
    assert(fabsf(s.integral)<=5);
    input.eligible=false; steps(&s,1); assert(s.mode==VH_LOCKOUT && s.command==0);
    input.eligible=true; steps(&s,1); assert(s.mode==VH_LOCKOUT && s.command==0);
    input.requested=false; input.v=0; steps(&s,1); assert(s.hoverValid);
    input.requested=true; input.v=-1; steps(&s,1); assert(s.mode==VH_BRAKE && s.p>0);
    vhConfig_t withD=config; withD.kd=1; input.a=1; vhControllerStep(&s,&withD,&input); assert(s.d<0);
    input.attitudeAllowed=false; steps(&s,1); assert(s.mode==VH_LOCKOUT && s.hoverValid);
    input.attitudeAllowed=true; steps(&s,1); assert(s.mode==VH_LOCKOUT);
    input.requested=false; steps(&s,1); assert(s.mode==VH_OFF);
    input.requested=true; steps(&s,1); assert(s.mode==VH_BRAKE);
    input.a=NAN; steps(&s,1); assert(s.mode==VH_LOCKOUT && s.command==0);
    // Active rate profile and independently configured mixer input limits.
    float lo, hi;
    assert(vhPitchBounds(-14/.012f,14/.012f,-1083,1083,&lo,&hi));
    assert(fabsf(lo+12.996f)<.001f && fabsf(hi-12.996f)<.001f);
    assert(vhPitchBounds(-8/.012f,8/.012f,-1083,1083,&lo,&hi));
    assert(fabsf(lo+8)<.001f && fabsf(hi-8)<.001f);
    assert(vhPitchBounds(-14/.012f,14/.012f,-800,1000,&lo,&hi));
    assert(fabsf(lo+9.6f)<.001f && fabsf(hi-12)<.001f);
    assert(!vhPitchBounds(NAN,1000,-1000,1000,&lo,&hi));
    assert(!vhPitchBounds(-1000,1000,1000,-1000,&lo,&hi));

    // Configure 7.5 degrees, engage while descending, then switch 14 -> 8.
    // Upper correction is now only +0.5 degrees; neither command nor integral
    // may wind up into the reduced envelope.
    s=(vhController_t){0};
    input=(vhInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .manualPitch=7.5f};
    vhConfig_t high=config; high.hoverPitch=7.5f;
    vhControllerStep(&s,&high,&input); assert(s.hoverValid && fabsf(s.hover-7.5f)<.001f);
    input.requested=true; input.v=-2; for (int n=0;n<100;n++) vhControllerStep(&s,&high,&input);
    assert(s.mode==VH_BRAKE && s.command>8);
    vhConfig_t narrow=high; narrow.minPitch=0; narrow.maxPitch=8;
    vhControllerStep(&s,&narrow,&input);
    assert(s.mode==VH_BRAKE && s.command<=8 && s.limited);
    float oldI=s.integral;
    for (int n=0;n<100;n++) vhControllerStep(&s,&narrow,&input);
    assert(s.command<=8 && s.integral<=oldI+.0001f);
    // An even narrower profile excludes configured hover: lock out.
    narrow.maxPitch=7;
    vhControllerStep(&s,&narrow,&input);
    assert(s.mode==VH_LOCKOUT && !s.hoverValid && s.command==0);
    narrow.maxPitch=8;
    vhControllerStep(&s,&narrow,&input); assert(s.mode==VH_LOCKOUT);
    input.requested=false; vhControllerStep(&s,&narrow,&input); assert(s.mode==VH_OFF);
    input.requested=true; vhControllerStep(&s,&narrow,&input); assert(s.mode==VH_BRAKE);
    // Test asymmetric lower mixer clamp and anti-windup.
    s=(vhController_t){0};
    input=(vhInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .manualPitch=5};
    steps(&s,1);
    input.requested=true; input.v=2; steps(&s,100);
    narrow=config; narrow.minPitch=4.8f; narrow.maxPitch=12;
    vhControllerStep(&s,&narrow,&input);
    assert(s.command>=4.8f && s.limited);
    oldI=s.integral;
    for (int n=0;n<100;n++) vhControllerStep(&s,&narrow,&input);
    assert(s.command>=4.8f && s.integral>=oldI-.0001f);
    // Widening restores authority without modifying the nominal pitch scale.
    vhControllerStep(&s,&config,&input); assert(s.command>=0 && s.command<4.8f);
    // Exercise malformed bounds: never produce a shadow command.
    narrow.minPitch=13; narrow.maxPitch=12;
    vhControllerStep(&s,&narrow,&input); assert(s.mode==VH_LOCKOUT && s.command==0);

    // Both directions reach the full 0..14 degree envelope, and the
    // integral does not accumulate further into sustained saturation.
    s=(vhController_t){0};
    input=(vhInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,.manualPitch=5};
    steps(&s,1); input.requested=true; input.v=-10; steps(&s,1);
    assert(s.mode==VH_BRAKE && s.limited && fabsf(s.command-14)<.001f);
    oldI=s.integral; steps(&s,500); assert(fabsf(s.integral-oldI)<.001f);
    input.v=10; steps(&s,500); assert(s.limited && fabsf(s.command)<.001f);
    oldI=s.integral; steps(&s,500); assert(fabsf(s.integral-oldI)<.001f);
    vhConfig_t custom=config; custom.maxPitch=8;
    input.v=-10;
    vhControllerStep(&s,&custom,&input); assert(fabsf(s.command-8)<.001f && s.limited);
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
    assert(vhBlendPitch(6,10,0,200,0,14)==6);
    assert(vhBlendPitch(6,10,100000,200,0,14)==8);
    assert(vhBlendPitch(6,10,200000,200,0,14)==10);
    assert(vhBlendPitch(6,10,0,0,0,14)==10);
    assert(vhBlendPitch(-1,10,0,200,0,14)==0);
    input.requested=false; steps(&s,1);
    assert(s.mode==VH_OFF && s.command==0 && s.integral==0 && s.engagePitch==0);

    // Reproduce both high-speed engagement cases from the v0.4 flight.
    // A zero-initialized I receives only the normal first integration step.
    s=(vhController_t){0};
    input=(vhInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .manualPitch=7.2f,.v=2.98f};
    steps(&s,1); input.requested=true; steps(&s,1);
    assert(s.mode==VH_BRAKE && fabsf(s.integral + .0149f)<.0001f);
    assert(fabsf(s.command - .5151f)<.001f);
    input.requested=false; steps(&s,1);
    input.manualPitch=2.556f; input.v=-2.9f; input.requested=true; steps(&s,1);
    assert(s.mode==VH_BRAKE && fabsf(s.integral - .0145f)<.0001f);
    assert(fabsf(s.command - 9.3645f)<.001f);
    // Retain accumulated I when braking settles into HOLD.
    input.v=-1; steps(&s,20); oldI=s.integral;
    input.v=0; steps(&s,31);
    assert(s.mode==VH_HOLD && fabsf(s.integral-oldI)<.0001f);

    // v0.8: doubled PI, signed minimum, combined tilt scaling.
    vhConfig_t live = config;
    live.kp=3; live.ki=1; live.minPitch=-3; live.moveSpeed=2;
    live.deadband=1; live.stickMin=-14; live.stickMax=14; live.tiltComp=.5f;
    assert(fabsf(vhTiltScale(.70710678f,.5f)-1.20710678f)<.0001f);
    assert(vhTiltScale(.70710678f,0)==1);
    assert(fabsf(vhTiltScale(.5f,.5f)-1.5f)<.0001f);
    assert(fabsf(vhMoveSpan(5.8f,1,-14,14)-7.2f)<.0001f);
    assert(fabsf(vhMoveVelocity(10.4f,5.8f,1,7.2f,0,2)-1)<.0001f);
    assert(fabsf(vhMoveVelocity(1.2f,5.8f,1,7.2f,0,2)+1)<.0001f);
    assert(vhMoveVelocity(-14,5.8f,1,7.2f,0,2)==-2);
    assert(vhMoveVelocity(5.8f,5.8f,1,7.2f,0,2)==0);
    assert(vhMoveVelocity(6.8f,5.8f,1,7.2f,.3f,2)==0);
    assert(fabsf(vhMoveVelocity(6.81f,5.8f,1,7.2f,.3f,2)-.3023611f)<.0001f);
    assert(fabsf(vhMoveVelocity(4.79f,5.8f,1,7.2f,.3f,2)+.3023611f)<.0001f);
    assert(fabsf(vhMoveVelocity(10.4f,5.8f,1,7.2f,.3f,2)-1.15f)<.0001f);
    assert(fabsf(vhMoveVelocity(1.2f,5.8f,1,7.2f,.3f,2)+1.15f)<.0001f);
    assert(vhMoveVelocity(-14,5.8f,1,7.2f,.3f,2)==-2);
    assert(vhMoveVelocity(14,5.8f,1,7.2f,.3f,0)==0);
    assert(vhMoveVelocity(14,5.8f,1,0,.3f,2)==0);
    assert(vhMoveSpan(14,1,-14,14)==0);
    s=(vhController_t){0};
    input=(vhInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .cosTilt=.70710678f,.manualPitch=5};
    vhControllerStep(&s,&live,&input);
    input.requested=true; input.v=1;
    vhControllerStep(&s,&live,&input);
    assert(fabsf(s.command-(5+s.p+s.i+s.d)*s.tiltScale)<.0001f);
    input.v=2.5f; vhControllerStep(&s,&live,&input);
    assert(s.command<0 && s.command>=-3);
    input.v=10; vhControllerStep(&s,&live,&input);
    assert(fabsf(s.command+3)<.0001f && s.limited);
    oldI=s.integral;
    for (int n=0;n<100;n++) vhControllerStep(&s,&live,&input);
    assert(fabsf(s.integral-oldI)<.0001f);
    input.v=-10; vhControllerStep(&s,&live,&input);
    assert(fabsf(s.command-14)<.0001f && s.limited);
    oldI=s.integral;
    for (int n=0;n<100;n++) vhControllerStep(&s,&live,&input);
    assert(fabsf(s.integral-oldI)<.0001f);

    // One-time capture; ignore stick until synchronized, including while capture runs.
    s=(vhController_t){0};
    input=(vhInput_t){.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,
        .cosTilt=1,.manualPitch=14,.appliedPitch=5.8f,.captureSampleValid=true};
    vhControllerStep(&s,&live,&input); input.requested=true;
    for (int n=0;n<31;n++) vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_HOLD && !s.captured && !s.synchronized);
    input.captureSampleValid=false;
    for (int n=0;n<110;n++) vhControllerStep(&s,&live,&input);
    assert(!s.captured && s.captureTime==0);
    input.captureSampleValid=true;
    for (int n=0;n<99;n++) vhControllerStep(&s,&live,&input);
    assert(!s.captured && s.mode==VH_HOLD && !s.synchronized);
    vhControllerStep(&s,&live,&input);
    assert(s.captured && !s.synchronized && s.mode==VH_HOLD && fabsf(s.neutralPitch-5.8f)<.0001f);
    for (int n=0;n<50;n++) vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_HOLD && !s.synchronized);
    input.manualPitch=5.8f; vhControllerStep(&s,&live,&input);
    assert(s.synchronized && s.mode==VH_HOLD);
    input.manualPitch=10.4f; vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_MOVE && fabsf(s.targetV-1)<.0001f && vhIsActive(s.mode));
    input.manualPitch=1.2f; vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_MOVE && fabsf(s.targetV+1)<.0001f);
    input.manualPitch=-14; vhControllerStep(&s,&live,&input);
    assert(s.targetV==-2);
    input.manualPitch=5.8f; input.v=-.4f; vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_BRAKE && s.targetV==0 && s.captured && s.synchronized);
    input.z=2; input.v=0;
    for (int n=0;n<31;n++) vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_HOLD && s.targetZ==2 && s.synchronized && fabsf(s.neutralPitch-5.8f)<.0001f);
    input.manualPitch=14; vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_MOVE && fabsf(s.targetV-2)<.0001f);
    input.requested=false; vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_OFF && !s.captured && !s.synchronized && s.captureTime==0 && s.command==0 && s.integral==0);
    // Re-entry in-band still requires new capture. Invalid span stays HOLD only.
    input.requested=true; input.manualPitch=5.8f;
    for (int n=0;n<31;n++) vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_HOLD && !s.captured);
    input.appliedPitch=13.9f;
    for (int n=0;n<101;n++) vhControllerStep(&s,&live,&input);
    assert(s.captured && !s.synchronized && s.stickSpan==0 && s.mode==VH_HOLD);
    input.manualPitch=14; vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_HOLD);
    input.eligible=false; vhControllerStep(&s,&live,&input);
    assert(s.mode==VH_LOCKOUT && !s.captured && !s.synchronized);
    puts("v0.8 tests: tilt, signed limits, anti-windup, capture, synchronization, symmetric MOVE, re-brake and release passed");

    puts("Vertical hold: fixed feedforward, entry blend, braking, hold, limits, D feedback, lockout passed");
}

