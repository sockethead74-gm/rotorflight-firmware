// GPL-3.0-or-later. Host regression tests for v0.10 trajectory and recovery.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "flight/gps_hold_controller.h"
static h3cConfig_t config(void) {
    return (h3cConfig_t){.trackingTolerance=.3f,.kpRadial=1,.kiRadial=.2f,.kdRadial=2,.kpAxial=4,.kiAxial=.3f,.kdAxial=5.6f,
        .brakingAccel=10,.brakingMin=2,.brakingTime=1,.slewAccel=2,.jerk=50,.slewDecel=2,.slewAccelTime=3,.slewDecelTime=1,.slewAccelJerk=2.5f,.slewDecelJerk=2.5f,.accelFF=1,.slewAccelZ=3,.slewDecelZ=5,.slewAccelTimeZ=1,.slewDecelTimeZ=.5f,.slewAccelJerkZ=5,.slewDecelJerkZ=10,
        .rate=300,.angularAccel=1500,.alignStart=45,.alignFull=15,.exitSpeed=.6f,.settle=.3f,
        .blend=.2f,.hoverPitch=5,.pitchMin=-14,.pitchMax=14,.maxXY=7.0f,.maxZ=5,
        .minZ=.3f,.deadbandXY=.02f,.deadbandZ=3,.integralMax=3,.tiltLow=45,.tiltLowSpeed=7,.tiltHighSpeed=13,.airflowComp=1,.rotorRadius=.25f,.uprightOnly=true};
}
static h3cInput_t upright(void) {
    return (h3cInput_t){.valid=true,.request=true,.dt=.005f,.pitch=5,.appliedPitch=5,
        .captureSampleValid=true,.r={{1,0,0},{0,-1,0},{0,0,1}}};
}
static float magnitude(const float v[3]) {return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);}
static void step(h3cState_t *s,h3cConfig_t *c,h3cInput_t *i) {
    float previous[3]; for(unsigned j=0;j<3;j++) previous[j]=s->targetAccel[j];
    assert(h3cStep(s,c,i));assert(s->valid);
    float da[3]; for(unsigned j=0;j<3;j++) da[j]=s->targetAccel[j]-previous[j];
    if(s->trajectorySplit) {
        assert(hypotf(da[0],da[1])<=s->trajectoryJerkGroup[0]*i->dt+.001f);
        assert(fabsf(da[2])<=s->trajectoryJerkGroup[1]*i->dt+.001f);
    } else {
        assert(magnitude(da)<=c->jerk*i->dt+.001f);
        assert(magnitude(s->targetAccel)<=fmaxf(s->accelLimit,magnitude(previous))+.005f);
    }
    assert(s->pitch>=c->pitchMin && s->pitch<=c->pitchMax);
}
static void yawTests(void) {
    const float rad=.01745329251994329577f;
    h3cConfig_t c=config();h3cInput_t i=upright();h3cState_t nav;h3cWaypointYaw_t yaw={0};
    h3cReset(&nav);i.waypointHold=true;i.waypointAbsolute=true;
    i.waypointSpeed=1;i.waypointPositionTolerance=.5f;i.waypointVelocityTolerance=.3f;
    for(unsigned k=0;k<300;k++)step(&nav,&c,&i);
    assert(nav.established&&nav.mode==H3C_HOLD);
    const float target[3]={0,10,0};
    memcpy(i.waypointOffset,target,sizeof(target));
    // Unacknowledged/ARM: no yaw; inverted or unsettled cannot latch/start.
    assert(!h3cWaypointYawStep(&yaw,&i,target,false,true,true,true,2,120,5)&&!yaw.active);
    assert(!h3cWaypointYawStep(&yaw,&i,target,true,false,true,true,2,120,5)&&!yaw.latched&&!yaw.active);
    assert(!h3cWaypointYawStep(&yaw,&i,target,true,true,false,true,2,120,5)&&!yaw.latched&&!yaw.active);
    // GO and ACK: stationary turn to east; clockwise-negative gyro convention.
    assert(!h3cWaypointYawStep(&yaw,&i,target,true,true,true,true,2,120,5));
    assert(yaw.latched&&yaw.active&&fabsf(yaw.rate+120)<.001f);
    unsigned k;
    for(k=0;k<500;k++) {
        const bool aligned=h3cWaypointYawStep(&yaw,&i,target,true,true,true,true,2,120,5);
        i.waypointAllowed=i.waypointTrigger=aligned;
        step(&nav,&c,&i);
        if(aligned) {assert(nav.waypointActive&&yaw.rate<0);break;}
        assert(!nav.waypointActive&&magnitude(nav.vref)<1e-6f&&magnitude(nav.refPosition)<1e-6f);
        // Ideal yaw rate tracking, not a plant simulation.
        i.yaw-=yaw.rate*rad*i.dt;
        i.r[0][0]=cosf(i.yaw);i.r[0][1]=sinf(i.yaw);
        i.r[1][0]=sinf(i.yaw);i.r[1][1]=-cosf(i.yaw);
    }
    assert(k>250&&k<350);
    // Once started, correction continues despite heading error, without re-latching.
    i.waypointTrigger=false;i.waypointAllowed=true;i.yaw=0;
    i.p[0]=1;
    assert(!h3cWaypointYawStep(&yaw,&i,target,true,true,false,true,2,120,5));
    assert(yaw.active&&fabsf(yaw.heading-90*rad)<.001f&&yaw.rate<0);
    step(&nav,&c,&i);assert(nav.waypointActive);
    // Inversion inhibits yaw, arrival/cancel/manual resets it.
    assert(!h3cWaypointYawStep(&yaw,&i,target,true,false,false,true,2,120,5)&&!yaw.active&&yaw.rate==0);
    assert(!h3cWaypointYawStep(&yaw,&i,target,false,true,true,true,2,120,5)&&!yaw.active&&!yaw.latched);
    // Vertical-only target retains existing heading and shortest wrapped error.
    i=upright();i.waypointPositionTolerance=.5f;i.yaw=179*rad;
    assert(h3cWaypointYawStep(&yaw,&i,target,true,true,true,false,2,120,5)&&yaw.active&&yaw.rate==0);
    i.yaw=-179*rad;
    assert(h3cWaypointYawStep(&yaw,&i,target,true,true,false,false,2,120,5));
    assert(fabsf(yaw.rate-4)<.001f); // -2 deg shortest error => +4 deg/s gyro command
    assert(!h3cWaypointYawStep(&yaw,&i,target,false,true,true,false,2,120,5)&&!yaw.active);
    puts("Waypoint auto yaw: no pre-ACK/ARM output, upright gate, rate sign/limit, align-before-translation, fixed heading, wrap and release passed");
}
static void waypointTests(void) {
    h3cConfig_t c=config(); h3cInput_t i=upright(); h3cState_t s;
    h3cReset(&s);
    i.waypointAllowed=true;i.waypointSpeed=1;i.waypointPositionTolerance=.5f;i.waypointVelocityTolerance=.3f;
    for(unsigned k=0;k<300;k++)step(&s,&c,&i);
    assert(s.mode==H3C_HOLD);
    i.yaw=1.57079632679f;i.waypointOffset[0]=3;i.waypointOffset[1]=1;i.waypointOffset[2]=2;
    i.waypointTrigger=true;step(&s,&c,&i);i.waypointTrigger=false;
    assert(s.waypointActive && fabsf(s.waypointTarget[0]+1)<.001f && fabsf(s.waypointTarget[1]-3)<.001f && fabsf(s.waypointTarget[2]-2)<.001f);
    i.yaw=0;i.cyclic[0]=.8f;i.pitch=10;
    unsigned k;
    for(k=0;k<15000 && s.waypointActive;k++){
        // Perfect trajectory following; checks heading latch, reference bounds,
        // endpoint settling and arrival state, not actual plant flight performance.
        for(unsigned j=0;j<3;j++){i.p[j]=s.refPosition[j];i.v[j]=s.vref[j];}
        step(&s,&c,&i);
        assert(magnitude(s.vref)<=1.05f);
    }
    printf("waypoint iterations %u, reference %.3f %.3f %.3f\n",k,(double)s.refPosition[0],(double)s.refPosition[1],(double)s.refPosition[2]);
    assert(!s.waypointActive && fabsf(s.refPosition[0]+1)<.001f && fabsf(s.refPosition[1]-3)<.001f && fabsf(s.refPosition[2]-2)<.001f);
    i.cyclic[0]=0;i.pitch=5;step(&s,&c,&i);assert(!s.waypointActive && s.mode==H3C_HOLD);
}
static void waypointPreviewTests(void) {
    h3cConfig_t c=config(); h3cInput_t i=upright(); h3cState_t s;
    h3cReset(&s);
    i.waypointHold=true;i.waypointAbsolute=true;i.waypointSpeed=1;
    i.waypointPositionTolerance=.5f;i.waypointVelocityTolerance=.3f;
    i.cyclic[0]=.5f;i.pitch=9;
    for(unsigned k=0;k<300;k++)step(&s,&c,&i);
    assert(s.mode==H3C_HOLD && magnitude(s.refPosition)<.001f);
    i.waypointOffset[0]=4;i.waypointOffset[1]=1;i.waypointOffset[2]=2;
    i.yaw=1.57f;
    for(unsigned k=0;k<100;k++)step(&s,&c,&i);
    assert(!s.waypointActive && s.mode==H3C_HOLD); // pending ACK
    i.waypointAllowed=true;i.waypointTrigger=true;step(&s,&c,&i);i.waypointTrigger=false;
    assert(s.waypointActive && s.waypointTarget[0]==4 && s.waypointTarget[1]==1 && s.waypointTarget[2]==2);
    for(unsigned k=0;k<300;k++){
        for(unsigned j=0;j<3;j++){i.p[j]=s.refPosition[j];i.v[j]=s.vref[j];}
        step(&s,&c,&i);
    }
    i.waypointAllowed=false;
    for(unsigned k=0;k<3000;k++){
        for(unsigned j=0;j<3;j++){i.p[j]=s.refPosition[j];i.v[j]=s.vref[j];}
        step(&s,&c,&i);if(s.mode==H3C_HOLD)break;
    }
    assert(!s.waypointActive && s.mode==H3C_HOLD && magnitude(s.vref)<.001f);
    i.waypointOffset[0]=i.p[0]+3;i.waypointOffset[1]=i.p[1];i.waypointOffset[2]=i.p[2];
    i.waypointAllowed=true;i.waypointTrigger=true;step(&s,&c,&i);i.waypointTrigger=false;
    assert(s.waypointActive && s.waypointTarget[0]==i.waypointOffset[0]);
    puts("standalone waypoint latched absolute target, pending hold and continuous cancellation PASS");
}
static void dragTests(void) {
    h3cConfig_t on=config(),off=config();
    on.dragPct[0]=14;on.dragPct[1]=43;on.dragPct[2]=21;
    for(int direction=-1;direction<=1;direction+=2) {
        for(unsigned axis=0;axis<3;axis++) {
            h3cInput_t i=upright();
            i.v[axis]=(float)direction*20.0f;
            h3cState_t a,b;h3cReset(&a);h3cReset(&b);
            step(&a,&on,&i);step(&b,&off,&i);
            for(unsigned j=0;j<3;j++) {
                assert(fabsf(a.accel[j]-b.accel[j])<.001f);
                const float expected=j==axis?(float)direction*9.80665f*on.dragPct[axis]*.01f:0;
                assert(fabsf(a.thrust[j]-b.thrust[j]-expected)<.001f);
            }
        }
    }
    // X is linear in speed, Y quadratic.
    for(unsigned axis=0;axis<2;axis++) {
        h3cInput_t h=upright();h.v[axis]=10;h3cState_t p,q;h3cReset(&p);h3cReset(&q);step(&p,&on,&h);step(&q,&off,&h);
        assert(fabsf(p.thrust[axis]-q.thrust[axis]-9.80665f*(axis?.43f*.25f:.14f*.5f))<.001f);
    }
    // 90-degree yaw: earth X velocity is body Y, not body X.
    h3cInput_t i=upright();i.r[0][0]=0;i.r[0][1]=1;i.r[1][0]=1;i.r[1][1]=0;i.v[0]=20;
    h3cState_t a,b;h3cReset(&a);h3cReset(&b);step(&a,&on,&i);step(&b,&off,&i);
    assert(fabsf(a.thrust[0]-b.thrust[0]-9.80665f*.43f)<.001f);
    // A telemetry-only mode covers traversal and braking.
    a.mode=H3C_BRAKE;a.waypointActive=true;a.waypointBraking=true;assert(h3cTelemetryMode(&a)==5);
    a.waypointActive=false;a.mode=H3C_HOLD;assert(h3cTelemetryMode(&a)==3);
}
int main(void) {
    dragTests();
    waypointTests();yawTests();
    waypointPreviewTests();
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
    assert(s.established && s.accelLimit==5 && s.mode==H3C_BRAKE);
    assert(s.target[0]>0); // integrated reference, not a predicted endpoint
    // Start at measured velocity, use norm-based acceleration target.
    i=upright();i.v[0]=3;i.v[2]=4;h3cReset(&s);
    step(&s,&c,&i);assert(fabsf(s.accelLimit-5)<.001f);
    assert(fabsf(s.vref[0]-2.999625f)<.001f && fabsf(s.vref[2]-3.9995f)<.001f);
    assert(fabsf(magnitude(s.targetAccel)-.25f)<.001f);
    // User's recorded second engagement, no sideways recovery or zero pitch.
    i=upright();i.v[0]=-1.219f;i.v[1]=.971f;i.v[2]=1.873f;i.pitch=7.33f;
    h3cReset(&s);step(&s,&c,&i);assert(s.alignment<20 && s.pitch>0 && s.mode==H3C_BRAKE);
    // Cyclic interrupts initial braking even when collective has not crossed neutral.
    i=upright();i.v[0]=.5f;i.pitch=10;h3cReset(&s);step(&s,&c,&i);
    i.cyclic[0]=.5f;step(&s,&c,&i);
    assert(s.mode==H3C_SLEW && !s.neutralReady && fabsf(s.vref[2])<.001f);
    i.cyclic[0]=0;step(&s,&c,&i);assert(s.mode==H3C_BRAKE);
    i.pitch=5;step(&s,&c,&i);assert(s.neutralReady);
    i.pitch=10;step(&s,&c,&i);assert(s.mode==H3C_SLEW && s.targetAccel[2]>0);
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
    // No downward earth-frame thrust during initial upward braking; signed collective remains independent.
    c=config();c.blend=0;c.kiAxial=0;
    i=upright();i.v[2]=12;h3cReset(&s);step(&s,&c,&i);
    for(unsigned k=0;k<45;k++) step(&s,&c,&i);
    assert(s.sign==1 && s.thrust[2]>=0 && s.accelLimit==10);
    assert(fabsf(s.targetAccel[2]+10)<.002f);
    c.uprightOnly=false;i.r[1][1]=1;i.r[2][2]=-1;i.pitch=-5;h3cReset(&s);step(&s,&c,&i);
    for(unsigned k=0;k<45;k++) step(&s,&c,&i);
    assert(s.sign==-1 && s.thrust[2]>=0);
    c=config();c.blend=0;c.brakingAccel=100;c.brakingTime=.1f;
    i=upright();i.v[2]=60;h3cReset(&s);step(&s,&c,&i);
    for(unsigned k=0;k<100;k++) step(&s,&c,&i);
    assert(s.accelLimit==100 && s.thrust[2]>=0);
    i.v[2]=-60;h3cReset(&s);step(&s,&c,&i);for(unsigned k=0;k<100;k++) {i.p[2]+=i.v[2]*i.dt;step(&s,&c,&i);}assert(s.pitch==14 && s.saturated);
    c.brakingAccel=100.01f;h3cReset(&s);assert(!h3cStep(&s,&c,&i));
    c=config();c.brakingMin=11;assert(!h3cStep(&s,&c,&i));
    // v0.19: no ALIGN gate. Inverted upright-only entry uses BRAKE, whose
    // projected collective lifts immediately (negative while inverted).
    c=config();i=upright();i.r[1][1]=1;i.r[2][2]=-1;h3cReset(&s);step(&s,&c,&i);
    assert(s.sign==1 && s.mode==H3C_BRAKE && s.pitch<0 && fabsf(s.rate[0])>0);
    assert(hypotf(s.rate[0],s.rate[1])<=7.501f);
    c.uprightOnly=false;i.pitch=-5;h3cReset(&s);step(&s,&c,&i);
    assert(s.sign==-1 && s.pitch<0);
    i.request=false;assert(!h3cStep(&s,&c,&i));assert(!s.valid && s.mode==H3C_OFF);
    i=upright();i.valid=false;assert(!h3cStep(&s,&c,&i));
    // Simplified vertical plant, 20% hover-reference error. PID must be able
    // to command more than 2 m/s² equivalent thrust correction near hover.
    c=config();i=upright();i.pitch=6;i.appliedPitch=6;h3cReset(&s);
    for(unsigned k=0;k<8000;k++) {
        step(&s,&c,&i);
        i.a[2]=9.80665f*(s.pitch/6-1);i.v[2]+=i.a[2]*i.dt;i.p[2]+=i.v[2]*i.dt;i.appliedPitch=s.pitch;
    }
    assert(s.established && fabsf(i.v[2])<.02f && fabsf(s.pitch-6)<.03f && s.integral[2]>1 && s.integral[2]<=3);
    // Normal tracking error never re-enters ALIGN or attenuates collective.
    c=config();i=upright();h3cReset(&s);
    for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    s.integral[0]=2;i.r[0][0]=0;i.r[0][2]=1;i.r[2][0]=-1;i.r[2][2]=0;
    step(&s,&c,&i);assert(s.mode==H3C_HOLD && s.authority==1 && s.integral[0]>1.9f);
    assert(!(s.limitFlags&H3C_LIMIT_ALIGNMENT));
    // After initial capture, horizontal slew retains the Z position goal and
    // vertical slew retains XY. Release captures only the commanded group.
    c=config();i=upright();h3cReset(&s);
    for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    i.p[2]=1;i.cyclic[0]=.5f;step(&s,&c,&i);
    assert(s.mode==H3C_SLEW && s.target[2]==0 && s.vref[2]==0 && s.accel[2]<-3.9f);
    i.cyclic[0]=0;i.p[2]=0;step(&s,&c,&i);const float endpoint=s.target[0];
    for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    assert(s.mode==H3C_HOLD && fabsf(s.target[0]-endpoint)<.01f && s.target[2]==0);
    i.p[0]=3;i.pitch=10;step(&s,&c,&i);
    assert(s.mode==H3C_SLEW && fabsf(s.target[0]-endpoint)<.01f && s.targetAccel[0]==0 && s.accel[0]<-2.9f);
    // Reference integration and jerk continuity during stick reversals.
    i=upright();h3cReset(&s);
    for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    for(unsigned k=0;k<240;k++) {
        i.cyclic[0]=k<120?1:-1;
        float v0=s.vref[0],a0=s.targetAccel[0];step(&s,&c,&i);
        assert(fabsf(s.vref[0]-v0-.5f*(a0+s.targetAccel[0])*i.dt)<.00001f);
    }
    // Clipped thrust permits orthogonal integral growth and blocks outward growth.
    i=upright();h3cReset(&s);c.blend=0;
    for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    c.integralMax=100;s.integral[2]=50;i.p[0]=-1;i.p[2]=-1;
    const float oldZ=s.integral[2];step(&s,&c,&i);
    assert(s.limitFlags&H3C_LIMIT_COLLECTIVE);
    assert(s.integral[0]>0 && s.integral[2]<=oldZ+.001f);
    // RPM reference capture and dynamic gain; no change to reference on RPM switch.
    c=config();i=upright();i.rpm=2000;h3cReset(&s);for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    i.rpm=2500;step(&s,&c,&i);assert(s.rpmReference==2000 && fabsf(s.rpmScale-1.5625f)<.001f && fabsf(s.pitch-3.2f)<.01f);
    // Direct velocity-error D and mainshaft gain projection.
    i=upright();h3cReset(&s);for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    i.v[0]=1;step(&s,&c,&i);assert(fabsf(s.accel[0]+2)<.001f);
    i.v[0]=0;i.p[2]=-1;step(&s,&c,&i);assert(fabsf(s.accel[2]-4)<.001f);
    i.r[0][0]=0.70710678f;i.r[0][2]=0.70710678f;i.r[2][0]=-.70710678f;i.r[2][2]=.70710678f;
    step(&s,&c,&i);assert(fabsf(s.accel[0]-1.5f)<.002f && fabsf(s.accel[2]-2.5015f)<.002f);
    // A stalled slew cannot accumulate position backlog; hold must not move.
    i=upright();h3cReset(&s);for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    i.cyclic[0]=.02f+.98f*3/7;
    for(unsigned k=0;k<2400;k++) step(&s,&c,&i);
    assert(fabsf(s.refPosition[0]-1.8f)<.01f && magnitude(s.integral)<=3.001f);
    i.cyclic[0]=0;for(unsigned k=0;k<2400;k++) step(&s,&c,&i);
    assert(s.mode==H3C_HOLD);float fixed=s.refPosition[0];i.p[0]+=10;
    step(&s,&c,&i);assert(s.refPosition[0]==fixed);
    // Tilt envelope caps only the target relative to the recovery pole.
    i=upright();h3cReset(&s);for(unsigned k=0;k<300;k++) step(&s,&c,&i);
    s.integral[0]=100;step(&s,&c,&i);assert(s.tiltLimit==45 && s.axisTarget[2]>.70f && (s.limitFlags&H3C_LIMIT_TILT));
    // Upright entry cannot latch inverted, even when force points sideways.
    c.uprightOnly=false;i=upright();i.v[0]=20;h3cReset(&s);step(&s,&c,&i);assert(s.sign==1);
    puts("GPS Hold v0.10 trajectory, slew, neutral, recovery, jerk, axis hold and anti-windup checks passed");
}

