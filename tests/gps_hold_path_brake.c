// GPL-3.0-or-later. v0.19 path-holding ALIGN. Runs the real controller against a
// reduced 3D plant: rigid rotor, first-order rate/collective/thrust lag, delayed
// position/velocity. Thrust coefficients come from two 450-size flight logs.
// This is a regression model, not flight validation.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "flight/gps_hold_controller.h"
#define G 9.80665f
#define RAD .01745329252f
#define DELAY 45
typedef struct {const char *name;float v[3],roll,pitch;float accel,rate,angular,inflow,lag;int inverted;float jump;} scenario_t;
typedef struct {float deviation,up,down,tilt,peak,finalSpeed,alignTime,step,back,collMin,collMax,exitSpeed,settled,finalAlt;bool aligned,held;float trace[3],maxThrust,firstPitch,jump;} result_t;
static h3cConfig_t config(void) {
    return (h3cConfig_t){.trackingTolerance=.3f,.kpRadial=1,.kiRadial=.2f,.kdRadial=2,.kpAxial=4,.kiAxial=.3f,.kdAxial=1.5f,
        .brakingAccel=10,.brakingMin=2,.brakingTime=1,.slewAccel=2,.jerk=50,.slewDecel=2,.slewAccelJerk=2.5f,.slewDecelJerk=2.5f,.accelFF=1,
        .slewAccelZ=5,.slewDecelZ=8,.slewAccelJerkZ=20,.slewDecelJerkZ=50,.rate=300,.angularAccel=500,.alignStart=25,.alignFull=10,
        .exitSpeed=1.2f,.settle=.3f,.blend=.2f,.hoverPitch=5.5f,.pitchMin=-13,.pitchMax=13,.maxXY=14,.maxZ=5,.minZ=.3f,.deadbandXY=.02f,.deadbandZ=3,
        .integralMax=3,.tiltLow=45,.tiltLowSpeed=7,.tiltHighSpeed=13,.airflowComp=1,.rotorRadius=.3f,.dragPct={26,43,21},
        .alignMinSpeed=3,.alignMaxAngle=45,.trimGain=1,.uprightOnly=true};
}
static float dot(const float a[3],const float b[3]) {return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static float len(const float a[3]) {return sqrtf(dot(a,a));}
static void unit(float a[3]) {const float n=len(a);for(int j=0;j<3;j++)a[j]/=n;}
static result_t fly(const scenario_t *q,h3cConfig_t c,bool floorRecovery) {
    // x/y/z are body axes in NEU; roll tilts z along y, pitch>0 is nose down.
    float x[3]={1,0,0},y[3]={0,-1,0},z[3]={0,0,1};
    const float sg=q->inverted?-1:1;
    if(q->inverted) {y[1]=1;z[2]=-1;}
    for(int k=0;k<1000;k++) {
        const float a=q->pitch*RAD/1000*sg,b=q->roll*RAD/1000;
        for(int j=0;j<3;j++){const float X=x[j],Y=y[j],Z=z[j];z[j]=Z+a*X-b*Y;x[j]=X-a*Z;y[j]=Y+b*Z;}
        unit(z);{const float d=dot(x,z);for(int j=0;j<3;j++)x[j]-=d*z[j];}unit(x);
        {const float d=dot(y,z),e=dot(y,x);for(int j=0;j<3;j++)y[j]-=d*z[j]+e*x[j];}unit(y);
    }
    if(q->accel>0)c.brakingAccel=q->accel;
    if(q->rate>0)c.rate=q->rate;
    if(q->angular>0)c.angularAccel=q->angular;
    c.uprightOnly=!q->inverted;
    float p[3]={0},v[3],a[3]={0},hp[DELAY+1][3],hv[DELAY+1][3],rate[2]={0},filtered[3]={0};memcpy(v,q->v,sizeof(v));
    for(int k=0;k<=DELAY;k++){memset(hp[k],0,sizeof(hp[k]));memcpy(hv[k],v,sizeof(v));}
    for(int k=0;k<=DELAY;k++)for(int j=0;j<3;j++)hp[k][j]=-v[j]*.005f*(float)k;
    float d0[3];memcpy(d0,v,sizeof(v));unit(d0);
    const float K[4]={.148f,-.156f*(q->inflow>0?q->inflow:1),.0263f*sg,.2306f*sg};
    float thrust=sg,va=dot(v,z),vi=sqrtf(fmaxf(0,dot(v,v)-va*va)),coll=(thrust-K[1]*va-K[2]*vi-K[3])/K[0];
    h3cState_t s;h3cReset(&s);result_t r={.collMin=99,.collMax=-99,.exitSpeed=-1};
    const int lag=(int)((q->lag>0?q->lag:.1f)/.005f);
    float last=coll,target[3]={0};const float stick=fmaxf(-13,fminf(13,coll));h3cMode_t previous=H3C_OFF;
    for(int k=0;k<4000;k++) {
        const float t=(float)k*.005f;
        h3cInput_t i={.request=true,.valid=true,.dt=.005f,.pitch=stick,.appliedPitch=coll,.rpm=2300,.captureSampleValid=true,.floorRecovery=floorRecovery,
            .gyro={rate[0],rate[1]}};
        memcpy(i.p,hp[lag],sizeof(i.p));memcpy(i.v,hv[lag],sizeof(i.v));
        // False estimator step like the logged one, recovering over 0.5 s.
        if(t>.9f&&t<1.4f){i.p[2]-=.32f*q->jump*(1.4f-t)/.5f;i.v[2]-=q->jump*(1.4f-t)/.5f;}memcpy(i.a,filtered,sizeof(i.a));
        for(int j=0;j<3;j++){i.r[j][0]=x[j];i.r[j][1]=y[j];i.r[j][2]=z[j];}
        i.yaw=atan2f(x[1],x[0]);
        assert(h3cStep(&s,&c,&i));
        if(k==0)r.firstPitch=s.pitch-stick;
        if(s.mode==H3C_ALIGN){r.aligned=true;r.alignTime=t;}
        if(previous==H3C_ALIGN&&s.mode!=H3C_ALIGN){r.step=fabsf(s.pitch-last);r.exitSpeed=len(v);}
        // Largest one-step swing of the rotor target while aligning (after entry).
        if(s.mode==H3C_ALIGN){if(previous==H3C_ALIGN)r.jump=fmaxf(r.jump,acosf(fmaxf(-1,fminf(1,dot(target,s.axisTarget))))/RAD);memcpy(target,s.axisTarget,sizeof(target));}
        previous=s.mode;last=s.pitch;
        if(getenv("TRACE")&&k%30==0&&t<5)printf("   %.2f mode%d v %5.1f vz %5.1f tilt %4.0f coll %5.1f T %5.2f trim %5.1f z %5.2f flags %x\n",(double)t,s.mode,(double)len(v),(double)v[2],(double)(acosf(fmaxf(-1,fminf(1,sg*z[2])))/RAD),(double)coll,(double)thrust,(double)s.trim,(double)p[2],s.limitFlags);
        for(int j=0;j<2;j++)rate[j]+=(s.rate[j]-rate[j])*.005f/.06f;
        const float A=rate[1]*RAD*.005f,B=rate[0]*RAD*.005f;
        for(int j=0;j<3;j++){const float X=x[j],Y=y[j],Z=z[j];z[j]=Z+A*X-B*Y;x[j]=X-A*Z;y[j]=Y+B*Z;}
        unit(z);{const float d=dot(x,z);for(int j=0;j<3;j++)x[j]-=d*z[j];}unit(x);
        {const float d=dot(y,z),e=dot(y,x);for(int j=0;j<3;j++)y[j]-=d*z[j]+e*x[j];}unit(y);
        coll+=(s.pitch-coll)*.005f/.03f;
        va=dot(v,z);vi=sqrtf(fmaxf(0,dot(v,v)-va*va));
        thrust+=(K[0]*coll+K[1]*va+K[2]*vi+K[3]-thrust)*.005f/.03f;
        const float bx=dot(v,x),by=dot(v,y);
        for(int j=0;j<3;j++)a[j]=G*(thrust*z[j]-.26f*bx/20*x[j]-.43f*by*fabsf(by)/400*y[j]-.21f*va*fabsf(va)/400*z[j]);
        a[2]-=G;
        for(int j=0;j<3;j++){v[j]+=a[j]*.005f;p[j]+=v[j]*.005f;filtered[j]+=(a[j]-filtered[j])*.005f/.03f;}
        memmove(hp[1],hp[0],sizeof(hp[0])*DELAY);memmove(hv[1],hv[0],sizeof(hv[0])*DELAY);memcpy(hp[0],p,sizeof(p));memcpy(hv[0],v,sizeof(v));
        const float along=dot(p,d0);float off[3];for(int j=0;j<3;j++)off[j]=p[j]-along*d0[j];
        if(s.mode==H3C_ALIGN)r.deviation=fmaxf(r.deviation,len(off));
        r.up=fmaxf(r.up,p[2]);r.down=fminf(r.down,p[2]);
        r.tilt=fmaxf(r.tilt,acosf(fmaxf(-1,fminf(1,sg*z[2])))/RAD);
        if(s.mode==H3C_ALIGN)r.peak=fmaxf(r.peak,-dot(a,d0));
        r.maxThrust=fmaxf(r.maxThrust,fabsf(thrust));r.back=fmaxf(r.back,-dot(v,d0));r.collMin=fminf(r.collMin,coll);r.collMax=fmaxf(r.collMax,coll);
        if(len(v)>.3f)r.settled=t;
    }
    r.finalSpeed=len(v);r.held=s.mode==H3C_HOLD;r.finalAlt=p[2];memcpy(r.trace,p,sizeof(p));return r;
}
static const struct {scenario_t s;float deviation,climb;bool align;} cases[]={
    {{"level 8",{8,0,0},0,8,0,0,0,0,0,0,0},.3f,.3f,true},
    {{"level 12",{12,0,0},0,10,0,0,0,0,0,0,0},.3f,.3f,true},
    {{"level 15",{15,0,0},0,12,0,0,0,0,0,0,0},.4f,.4f,true},
    {{"level 15, 0.2 s lag",{15,0,0},0,12,0,0,0,0,.2f,0,0},.5f,.5f,true},
    {{"level 15, harsh inflow",{15,0,0},0,12,0,0,0,1.6f,0,0,0},.8f,.8f,true},
    {{"level 12, 1500 deg/s2",{12,0,0},0,10,0,300,1500,0,0,0,0},.3f,.3f,true},
    {{"climb 20 deg",{11.3f,0,4.1f},0,10,0,0,0,0,0,0,0},.4f,99,true},
    {{"descend 20 deg",{11.3f,0,-4.1f},0,10,0,0,0,0,0,0,0},.4f,.1f,true},
    {{"banked 30 deg",{12,0,0},30,8,0,0,0,0,0,0,0},2,.6f,true},
    {{"banked 42 deg",{12,0,0},42,0,0,0,0,0,0,0,0},4,1.5f,true},
    {{"banked 55 deg",{12,0,0},55,0,0,0,0,0,0,0,0},99,4,true},
    {{"banked 80 deg",{12,0,0},80,0,0,0,0,0,0,0,0},99,4,true},
    {{"sideways 10",{0,10,0},-8,0,0,0,0,0,0,0,0},.3f,.3f,true},
    {{"backward 8",{-8,0,0},0,-8,0,0,0,0,0,0,0},.3f,.3f,true},
    {{"level 12, false sink 2.5 m/s",{12,0,0},0,10,0,0,0,0,0,0,2.5f},1,1,true},
    {{"level 40, hard",{40,0,0},0,27,0,0,0,0,0,0,0},1,1,true},
    {{"too slow",{2.5f,0,0},0,3,0,0,0,0,0,0,0},99,99,false},
    {{"vertical descent",{0,0,-6},0,0,0,0,0,0,0,0,0},99,99,false},
    {{"steep descent 60 deg",{3,0,-5.2f},0,0,0,0,0,0,0,0,0},99,99,false},
};
int main(void) {
    for(unsigned k=0;k<sizeof(cases)/sizeof(cases[0]);k++) {
        scenario_t q=cases[k].s;const h3cConfig_t c=config();
        const result_t r=fly(&q,c,false);
        printf("%-29s align %d path error %.2f climb %.2f sink %.2f tilt %2.0f decel %4.1f max thrust %.1f g back %.2f settled %.1f s\n",q.name,r.aligned,
            (double)r.deviation,(double)r.up,(double)r.down,(double)r.tilt,(double)r.peak,(double)r.maxThrust,(double)r.back,(double)r.settled);
        fflush(stdout);
        assert(r.aligned==cases[k].align);
        assert(r.held && r.finalSpeed<.1f);
        if(r.aligned) {
            assert(r.deviation<cases[k].deviation && r.up<cases[k].climb);
            if(q.v[0]<20) assert(fabsf(r.firstPitch)<.01f); // starts at the pilot's collective (if within travel)
            assert(r.step<.3f);                // no step into BRAKE
            assert(r.back<1 && r.tilt<fmaxf(75,fabsf(q.roll)+5));
        }
        // Inverted is the exact mirror image: same path, opposite collective.
        if(q.v[2]==0 && q.roll==0 && q.jump==0) {
            q.inverted=1;const result_t m=fly(&q,c,false);
            assert(m.aligned==r.aligned && m.held);
            for(int j=0;j<3;j++) assert(fabsf(m.trace[j]-r.trace[j])<.05f);
            assert(fabsf(m.collMin+r.collMax)<.05f && fabsf(m.collMax+r.collMin)<.05f);
        }
    }
    // Any attitude, any direction, 0-25 m/s: the end state must be a stable hover.
    srand(19);unsigned aligned=0,worst=0,flips=0;float jump=0,slow=0,low=0,high=0;const unsigned trials=6000;
    for(unsigned k=0;k<trials;k++) {
        #define RND ((float)rand()/(float)RAND_MAX)
        const float speed=25*RND,az=6.2831853f*RND,el=asinf(2*RND-1);
        scenario_t q={"random",{speed*cosf(el)*cosf(az),speed*cosf(el)*sinf(az),speed*sinf(el)},360*RND-180,180*RND-90,5+15*RND,0,0,1+.6f*RND,.05f+.15f*RND,(int)(k&1),0};
        const result_t r=fly(&q,config(),false);
        aligned+=r.aligned;jump=fmaxf(jump,r.jump);flips+=r.jump>30;slow=fmaxf(slow,r.settled);low=fminf(low,r.down);high=fmaxf(high,r.up);
        if(!r.held || r.finalSpeed>.1f || r.step>.3f) {worst++;
            if(worst<12)printf("NOT SETTLED v %.1f %.1f %.1f roll %.0f pitch %.0f inverted-capable %d aligned %d final %.2f step %.2f hold %d\n",(double)q.v[0],(double)q.v[1],(double)q.v[2],(double)q.roll,(double)q.pitch,q.inverted,r.aligned,(double)r.finalSpeed,(double)r.step,r.held);}
    }
    printf("random sweep: %u/%u stable hover, %u used path braking, slowest %.1f s, height %.0f to +%.0f m\n",trials-worst,trials,aligned,(double)slow,(double)low,(double)high);
    printf("rotor target: largest one-step swing %.0f deg, %u runs above 30 deg (braking target 5-20 m/s2)\n",(double)jump,flips);
    fflush(stdout);assert(!worst && !flips);
    // Floor recovery and a zero entry angle never follow the path.
    h3cConfig_t c=config();result_t r=fly(&cases[1].s,c,true);assert(!r.aligned && r.held);
    c.alignMaxAngle=0;r=fly(&cases[1].s,c,false);assert(!r.aligned && r.held);
    // Trim off still stops, on feedforward and path correction alone.
    c=config();c.trimGain=0;r=fly(&cases[1].s,c,false);assert(r.aligned && r.held);
    printf("level 12 with trim off: climb %.2f\n",(double)r.up);

    // State changes while aligning.
    c=config();h3cState_t s;h3cReset(&s);
    h3cInput_t i={.request=true,.valid=true,.dt=.005f,.pitch=7,.rpm=2300,.v={12,0,0},.r={{1,0,0},{0,-1,0},{0,0,1}}};
    assert(h3cStep(&s,&c,&i) && s.mode==H3C_ALIGN && fabsf(s.pitch-7)<.01f);
    i.pitch=-5;assert(h3cStep(&s,&c,&i) && s.mode==H3C_ALIGN);       // collective stick ignored
    i.cyclic[0]=.9f;i.cyclic[1]=-.9f;
    for(int k=0;k<50;k++)assert(h3cStep(&s,&c,&i) && s.mode==H3C_ALIGN); // cyclic ignored, even after centering
    i.pitch=5.5f;i.v[0]=1;assert(h3cStep(&s,&c,&i) && s.mode==H3C_BRAKE);
    assert(h3cStep(&s,&c,&i) && s.mode==H3C_SLEW);                   // centered at engagement: live after ALIGN
    // Stick held from engagement: no slew through ALIGN, BRAKE or HOLD until centered once.
    h3cReset(&s);i.v[0]=12;i.cyclic[0]=.3f;i.cyclic[1]=0;assert(h3cStep(&s,&c,&i) && s.mode==H3C_ALIGN);
    i.v[0]=1;assert(h3cStep(&s,&c,&i) && s.mode==H3C_BRAKE);i.v[0]=0;
    for(int k=0;k<1500;k++)assert(h3cStep(&s,&c,&i) && s.mode!=H3C_SLEW);
    assert(s.mode==H3C_HOLD && !s.cyclicReady);
    i.cyclic[0]=0;assert(h3cStep(&s,&c,&i) && s.cyclicReady && s.mode==H3C_HOLD);
    i.cyclic[0]=.3f;assert(h3cStep(&s,&c,&i) && s.mode==H3C_SLEW);
    // Centered then pushed during BRAKE: slew is live before HOLD. Same for a slow entry.
    h3cReset(&s);i.v[0]=2;assert(h3cStep(&s,&c,&i) && s.mode==H3C_BRAKE);
    i.cyclic[0]=0;assert(h3cStep(&s,&c,&i) && s.mode==H3C_BRAKE && !s.established);
    i.cyclic[0]=.3f;assert(h3cStep(&s,&c,&i) && s.mode==H3C_SLEW);
    i.cyclic[0]=0;i.v[0]=12;i.pitch=7;h3cReset(&s);assert(h3cStep(&s,&c,&i));
    i.floorRecovery=true;assert(h3cStep(&s,&c,&i) && s.mode==H3C_BRAKE);
    i.floorRecovery=false;assert(h3cStep(&s,&c,&i) && s.mode==H3C_BRAKE); // one way
    // Inverted with upright-only set rolls upright through BRAKE; collective still lifts.
    h3cReset(&s);i.r[1][1]=1;i.r[2][2]=-1;
    assert(h3cStep(&s,&c,&i) && s.mode==H3C_BRAKE && s.sign==1 && hypotf(s.rate[0],s.rate[1])>0);
    for(int k=0;k<60;k++)assert(h3cStep(&s,&c,&i));
    assert(s.pitch<0);
    puts("Path braking: entry gates, path hold, handover, mirror, limits and takeover passed");
}
