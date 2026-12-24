#include <assert.h>
#include <stdio.h>
#include "../src/main/flight/vertical_shadow_controller.h"

static const vsConfig_t config = {1.5f, 0.5f, 0, 1.0f, 0.5f, 2.0f};
static vsInput_t input = {.dt=.01f,.eligible=true,.switchValid=true,.attitudeAllowed=true,.learnEligible=true,.manualPitch=5};
static void steps(vsController_t *s, unsigned n) { while(n--) vsControllerStep(s,&config,&input); }

int main(void) {
    vsController_t s={0};
    input.requested=true; steps(&s,1); assert(s.mode==VS_LOCKOUT);
    input.requested=false; steps(&s,110); assert(s.hoverValid && s.learning && fabsf(s.hover-5)<.001);
    input.v=1; input.manualPitch=6; input.requested=true; steps(&s,1);
    assert(s.mode==VS_BRAKE && s.targetV==0 && s.p<0 && s.d==0);
    assert(fabsf(s.command-input.manualPitch)<.6f);
    assert(s.hover==5);
    input.v=.1f; input.z=1; steps(&s,20); assert(s.mode==VS_BRAKE);
    input.v=.16f; steps(&s,1); assert(s.settle==0);
    input.v=.1f; steps(&s,31); assert(s.mode==VS_HOLD && s.targetZ==1);
    input.z=2; steps(&s,1); assert(s.targetV==-.5f);
    input.v=2; steps(&s,200); assert(s.mode==VS_HOLD && s.command>=3 && s.command<=7);
    assert(fabsf(s.integral)<=2);
    input.eligible=false; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.command==0);
    input.eligible=true; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.command==0);
    input.requested=false; input.v=0; steps(&s,110); assert(s.hoverValid);
    input.requested=true; input.v=-1; steps(&s,1); assert(s.mode==VS_BRAKE && s.p>0);
    vsConfig_t withD=config; withD.kd=1; input.a=1; vsControllerStep(&s,&withD,&input); assert(s.d<0);
    input.attitudeAllowed=false; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.hoverValid);
    input.attitudeAllowed=true; steps(&s,1); assert(s.mode==VS_LOCKOUT);
    input.requested=false; steps(&s,1); assert(s.mode==VS_OFF);
    input.requested=true; steps(&s,1); assert(s.mode==VS_BRAKE);
    input.a=NAN; steps(&s,1); assert(s.mode==VS_LOCKOUT && s.command==0);
    puts("Vertical shadow: learning, engagement, braking, hold, limits, D feedback, lockout passed");
}
