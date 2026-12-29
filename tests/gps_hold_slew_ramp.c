// GPS Hold v0.10 trajectory tests at the actual 200 Hz update rate.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "flight/gps_hold_controller.h"
static h3cConfig_t config(void) {return (h3cConfig_t){
    .trackingTolerance=.3f,.kpRadial=1,.kiRadial=.2f,.kdRadial=2,.kpAxial=4,.kiAxial=.3f,.kdAxial=5.6f,
    .brakingAccel=10,.brakingMin=2,.brakingTime=1,.jerk=50,
    .slewAccel=2,.slewDecel=2,.slewAccelTime=3,.slewDecelTime=1,
    .slewAccelJerk=2.5f,.slewDecelJerk=2.5f,.accelFF=1,.slewAccelZ=3,.slewDecelZ=5,.slewAccelTimeZ=1,.slewDecelTimeZ=.5f,.slewAccelJerkZ=5,.slewDecelJerkZ=10,
    .rate=300,.angularAccel=1500,.alignStart=45,.alignFull=15,.exitSpeed=.6f,.settle=.3f,
    .blend=.2f,.hoverPitch=5,.pitchMin=-14,.pitchMax=14,.maxXY=7,.maxZ=5,.minZ=.3f,
    .deadbandXY=.02f,.deadbandZ=3,.integralMax=3,.tiltLow=45,.tiltLowSpeed=7,.tiltHighSpeed=13,
    .airflowComp=1,.rotorRadius=.3f,.uprightOnly=true};}
static h3cInput_t input(void) {return (h3cInput_t){.valid=true,.request=true,.dt=.005f,.pitch=5,
    .appliedPitch=5,.captureSampleValid=true,.rpm=2600,.r={{1,0,0},{0,-1,0},{0,0,1}}};}
static float mag(const float v[3]){return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);}
static void step(h3cState_t *s,h3cConfig_t *c,h3cInput_t *i) {
    float old[3];for(unsigned j=0;j<3;j++)old[j]=s->targetAccel[j];
    assert(h3cStep(s,c,i));float da[3];
    for(unsigned j=0;j<3;j++){
        da[j]=s->targetAccel[j]-old[j];i->v[j]=s->vref[j];i->p[j]+=i->v[j]*i->dt;i->a[j]=s->targetAccel[j];
    }
    if(s->trajectorySplit) {
        assert(hypotf(da[0],da[1])<=s->trajectoryJerkGroup[0]*i->dt+.0001f);
        assert(fabsf(da[2])<=s->trajectoryJerkGroup[1]*i->dt+.0001f);
    } else assert(mag(da)<=s->trajectoryJerk*i->dt+.0001f);
}
int main(void){
    h3cConfig_t c=config();h3cInput_t i=input();h3cState_t s;h3cReset(&s);
    for(unsigned k=0;k<350;k++)step(&s,&c,&i);
    assert(s.established);
    i.cyclic[0]=.02f+.98f*.2f/7;
    float peak=0;
    for(unsigned k=0;k<1000;k++){
        step(&s,&c,&i);peak=fmaxf(peak,mag(s.targetAccel));
        assert(fabsf(s.feedforward[2])<.0001f);
    }
    printf("0.2 m/s command: max reference acceleration %.3f m/s^2, steady velocity %.3f m/s\n",peak,s.vref[0]);
    assert(peak<.5f && fabsf(s.vref[0]-.2f)<.002f && mag(s.targetAccel)<.01f);
    i.cyclic[0]=1;for(unsigned k=0;k<600;k++)step(&s,&c,&i);
    assert(fabsf(s.targetAccel[0]-2)<.02f);
    i.cyclic[0]=-1;
    bool crossed=false;float maxReverse=0;
    for(unsigned k=0;k<2400;k++){
        step(&s,&c,&i);
        if(s.vref[0]<0)crossed=true;
        if(crossed)maxReverse=fmaxf(maxReverse,-s.vref[0]);
    }
    assert(crossed&&maxReverse>6.9f&&fabsf(s.vref[0]+7)<.01f);
    i.cyclic[0]=0;for(unsigned k=0;k<2400;k++)step(&s,&c,&i);
    assert(s.mode==H3C_HOLD&&mag(s.vref)<.01f);
    // Verify independent feedforward gain without changing trajectory.
    h3cState_t a,b;h3cReset(&a);h3cReset(&b);
    h3cConfig_t d=c;d.accelFF=0; i=input(); h3cInput_t j=i;
    for(unsigned k=0;k<350;k++){step(&a,&c,&i);step(&b,&d,&j);}
    i.cyclic[0]=j.cyclic[0]=.6f;
    for(unsigned k=0;k<200;k++){step(&a,&c,&i);step(&b,&d,&j);}
    assert(mag(b.feedforward)==0&&mag(a.feedforward)>.1f&&fabsf(a.vref[0]-b.vref[0])<.0001f);
    // New optional zero settings remain finite with fallback and no ramp time.
    c.slewDecel=c.slewAccelTime=c.slewDecelTime=c.slewAccelJerk=c.slewDecelJerk=0;
    i.cyclic[0]=0;for(unsigned k=0;k<1500;k++)step(&a,&c,&i);
    assert(a.mode==H3C_HOLD);
    // Compare a disturbed held axis against pure HOLD, with the opposite
    // group slewing and then braking. The hold response must be identical.
    c=config();
    for(unsigned group=0;group<2;group++) {
        const unsigned held=group?0:2, moving=group?2:0;
        h3cReset(&a);h3cReset(&b);i=input();j=i;
        for(unsigned k=0;k<350;k++){assert(h3cStep(&a,&c,&i));assert(h3cStep(&b,&c,&j));}
        assert(a.established && b.established);
        if(group) i.pitch=10; else i.cyclic[0]=.6f;
        i.p[held]=j.p[held]=.6f;
        for(unsigned k=0;k<200;k++) {
            if(k==100) {i.cyclic[0]=0;i.pitch=5;}
            const float prev=a.targetAccel[moving];
            assert(h3cStep(&a,&c,&i));assert(h3cStep(&b,&c,&j));
            assert(a.vref[held]==0 && a.targetAccel[held]==0 && a.target[held]==0);
            assert(fabsf(a.accel[held]-b.accel[held])<.00001f);
            assert(fabsf(a.feedforward[held])<.00001f);
            if(k<100) assert(fabsf(a.targetAccel[moving]-prev)<=(group?3.0f:.667f)*i.dt+.0001f);
        }
    }
    // Reproduce the reference at the problematic descending stick release.
    // Keep horizontal slew active to ensure the Z decel envelope is independent.
    c=config();d=c;
    d.slewAccelZ=2;d.slewDecelZ=2;d.slewAccelTimeZ=3;d.slewDecelTimeZ=1;
    d.slewAccelJerkZ=2.5f;d.slewDecelJerkZ=2.5f;
    h3cReset(&a);h3cReset(&b);i=input();j=i;
    for(unsigned k=0;k<350;k++){step(&a,&c,&i);step(&b,&d,&j);}
    i.cyclic[0]=j.cyclic[0]=.8f;i.pitch=j.pitch=0;
    assert(h3cStep(&a,&c,&i));assert(h3cStep(&b,&d,&j));
    a.vref[2]=b.vref[2]=i.v[2]=j.v[2]=-2.57f;
    a.targetAccel[2]=b.targetAccel[2]=-.55f;
    i.pitch=j.pitch=5;
    unsigned fast=0,slow=0;
    for(unsigned k=1;k<=600;k++) {
        step(&a,&c,&i);step(&b,&d,&j);
        if(!fast && fabsf(a.vref[2])<.15f) fast=k;
        if(!slow && fabsf(b.vref[2])<.15f) slow=k;
        assert(fabsf(a.vref[0]-b.vref[0])<.00001f);
        if(k==100) assert(a.targetAccel[2]>3 && b.targetAccel[2]<1);
    }
    assert(fast && slow && fast<slow && fast<240);
    printf("Vertical reference stop from -2.57 m/s: old %.2f s, new %.2f s (ideal reference only)\n",slow*.005,fast*.005);
    // v0.10a flight at 42.30 s: interrupted descending brake. Replay
    // the measured collective samples (100 ms apart), interpolated at 200 Hz.
    const float stick[]={3.194f,2.921f,2.714f,2.560f,2.440f,2.135f,1.802f,1.534f,1.530f};
    for(int sign=-1;sign<=1;sign+=2) {
        c=config();c.kdAxial=1.5f;
        i=input();i.pitch=i.appliedPitch=6.018f;h3cReset(&s);
        for(unsigned k=0;k<350;k++)step(&s,&c,&i);
        assert(s.established);
        s.vref[2]=i.v[2]=-.944f*sign;
        s.targetAccel[2]=3.497f*sign;
        s.mode=H3C_BRAKE;
        float wrongDirection=0;
        for(unsigned k=0;k<800;k++) {
            const unsigned n=k/20;
            const float f=(float)(k%20)/20.0f;
            const float command=n>=8?stick[8]:stick[n]+f*(stick[n+1]-stick[n]);
            i.pitch=6.018f+sign*(command-6.018f);
            i.cyclic[0]=.3f; // concurrent horizontal slew
            step(&s,&c,&i);
            wrongDirection=fmaxf(wrongDirection,s.vref[2]*sign);
        }
        printf("Interrupted descent/climb reference: wrong-direction speed %.4f m/s\n",(double)wrongDirection);
        assert(wrongDirection<.01f && s.vref[2]*sign<-1.0f);
        i.pitch=6.018f;i.cyclic[0]=0;
        for(unsigned k=0;k<1800;k++)step(&s,&c,&i);
        assert(s.mode==H3C_HOLD && mag(s.vref)<.001f);
    }
    puts("GPS Hold v0.10 ramp, release, reversal, feedforward and held-axis isolation checks passed");
}
