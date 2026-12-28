// GPL-3.0-or-later. GPS Hold v0.9. No motor or governor commands.
#include "platform.h"
#if defined(USE_GPS_HOLD) || defined(GPS_HOLD_CONTROLLER_HOST_TEST)
#include "flight/gps_hold_controller.h"
#include "flight/gps_hold_imu.h"
#include <math.h>
#include <string.h>

#define H3C_G 9.80665f
#define H3C_RAD 0.01745329251994329577f
static float clamp(float x,float lo,float hi) { return fmaxf(lo,fminf(hi,x)); }
static float norm(const float v[3]) { return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); }
static bool finiteVec(const float v[3]) { return gpsHoldImuFinite(v[0])&&gpsHoldImuFinite(v[1])&&gpsHoldImuFinite(v[2]); }
static bool limit3(float v[3],float max) {
    const float len=norm(v);
    if (len<=max || len<=1e-6f) return false;
    const float scale=max/len;
    for(unsigned j=0;j<3;j++) v[j]*=scale;
    return true;
}
static bool limitXY(float v[3],float max) {
    const float len=hypotf(v[0],v[1]);
    if (len<=max || len<=1e-6f) return false;
    v[0]*=max/len; v[1]*=max/len; return true;
}
void h3cReset(h3cState_t *s) { memset(s,0,sizeof(*s)); }
static bool configOK(const h3cConfig_t *c) {
    const float values[]={c->kpPos,c->kp,c->ki,c->kd,c->kpZ,c->kiZ,c->kdZ,c->brakingAccel,c->brakingMin,c->brakingTime,c->slewAccel,c->jerk,c->rate,c->angularAccel,
        c->alignStart,c->alignFull,c->exitSpeed,c->settle,c->blend,c->hoverPitch,
        c->pitchMin,c->pitchMax,c->maxXY,c->maxZ,c->minZ,c->deadbandXY,c->deadbandZ,
        c->slewDecel,c->slewAccelTime,c->slewDecelTime,c->slewAccelJerk,c->slewDecelJerk,c->accelFF,
        c->slewAccelZ,c->slewDecelZ,c->slewAccelTimeZ,c->slewDecelTimeZ,c->slewAccelJerkZ,c->slewDecelJerkZ,
        c->dFilter,c->tiltLow,c->tiltLowSpeed,c->tiltHighSpeed,c->airflowComp,c->rotorRadius};
    for(unsigned j=0;j<sizeof(values)/sizeof(values[0]);j++) if(!gpsHoldImuFinite(values[j])) return false;
    return c->kpPos>0&&c->kp>0&&c->ki>=0&&c->kd>=0&&c->kpZ>0&&c->kiZ>=0&&c->kdZ>=0&&c->brakingAccel>0&&c->slewAccel>0&&
        c->jerk>0 && c->brakingMin>=0 && c->brakingMin<=c->brakingAccel && c->brakingTime>0 && c->brakingAccel<=100.0f&&c->slewAccel<=100.0f&&c->rate>0&&c->angularAccel>0&&c->alignStart<=90&&
        c->alignFull>=0&&c->alignFull<c->alignStart&&c->exitSpeed>0&&c->settle>0&&c->blend>=0&&
        c->hoverPitch>0&&c->pitchMin<0&&c->pitchMax>0&&c->pitchMin<=-c->hoverPitch&&
        c->pitchMax>=c->hoverPitch&&c->maxXY>=0&&c->maxZ>=0&&c->minZ>=0&&c->minZ<=c->maxZ&&
        c->deadbandXY>=0&&c->deadbandXY<1&&c->deadbandZ>=0 &&
        c->slewDecel>=0 && c->slewDecel<=100 && c->slewAccelTime>=0 && c->slewDecelTime>=0 &&
        c->slewAccelJerk>=0 && c->slewDecelJerk>=0 && c->accelFF>=0 && c->accelFF<=10 &&
        c->slewAccelZ>=0 && c->slewAccelZ<=100 && c->slewDecelZ>=0 && c->slewDecelZ<=100 &&
        c->slewAccelTimeZ>=0 && c->slewDecelTimeZ>=0 && c->slewAccelJerkZ>=0 && c->slewDecelJerkZ>=0 &&
        c->dFilter>=0 && c->tiltLow>=0 && c->tiltLow<=90 && c->tiltLowSpeed>=0 &&
        c->tiltHighSpeed>c->tiltLowSpeed && c->airflowComp>=0 && c->airflowComp<=1 && c->rotorRadius>0;
}
static float brakeLimit(const h3cConfig_t *c,const h3cInput_t *i) { return fminf(c->brakingAccel,fmaxf(c->brakingMin,norm(i->v)/c->brakingTime)); }
static bool inputOK(const h3cInput_t *i) {
    if (!i->valid || !finiteVec(i->p)||!finiteVec(i->v)||!finiteVec(i->a)||
        !gpsHoldImuFinite(i->rpm)||i->rpm<0||!gpsHoldImuFinite(i->yaw)||!gpsHoldImuFinite(i->pitch)||!gpsHoldImuFinite(i->dt)||
        i->dt<=0||i->dt>0.03f) return false;
    for(unsigned j=0;j<2;j++) if(!gpsHoldImuFinite(i->cyclic[j])||!gpsHoldImuFinite(i->gyro[j])) return false;
    // R columns map body axes into NEU (left-handed). Dot products only here.
    for(unsigned j=0;j<3;j++) {
        if(!finiteVec(i->r[j])||fabsf(norm(i->r[j])-1)>0.03f) return false;
    }
    for(unsigned j=0;j<3;j++) for(unsigned k=j+1;k<3;k++) {
        float d=0; for(unsigned n=0;n<3;n++) d+=i->r[j][n]*i->r[k][n];
        if(fabsf(d)>0.03f) return false;
    }
    return true;
}
// Force direction and collective polarity are independent. The target normal
// remains in the latched recovery hemisphere; near zero force blend to its pole.
static void chooseAxis(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,float body[3]) {
    const float len=norm(s->thrust), polarity=s->thrust[2]>=0?s->sign:-s->sign;
    float a[3]={s->thrust[0]*polarity,s->thrust[1]*polarity,
        s->thrust[2]*polarity+s->sign*fmaxf(0,1-len)};
    const float h=hypotf(a[0],a[1]), z=fabsf(a[2]);
    const float tilt=atan2f(h,z);
    s->tiltLimit=c->tiltLow+(90-c->tiltLow)*clamp((norm(i->v)-c->tiltLowSpeed)/(c->tiltHighSpeed-c->tiltLowSpeed),0,1);
    const float t=fminf(tilt,s->tiltLimit*H3C_RAD);
    if(t<tilt) s->limitFlags|=H3C_LIMIT_TILT;
    const float f=h>1e-6f?sinf(t)/h:0;
    s->axisTarget[0]=a[0]*f;s->axisTarget[1]=a[1]*f;s->axisTarget[2]=s->sign*cosf(t);
    for(unsigned j=0;j<3;j++) {
        body[j]=0;for(unsigned k=0;k<3;k++) body[j]+=i->r[k][j]*s->axisTarget[k];
    }
}
static void makePilotVelocity(const h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,float v[3]) {
    const float mag=hypotf(i->cyclic[0],i->cyclic[1]);
    if (!c->verticalOnly && mag>c->deadbandXY) {
        const float rate=c->maxXY*clamp((mag-c->deadbandXY)/(1-c->deadbandXY),0,1)/mag;
        const float co=cosf(i->yaw),sn=sinf(i->yaw);
        v[0]=rate*(i->cyclic[0]*co-i->cyclic[1]*sn);
        v[1]=rate*(i->cyclic[0]*sn+i->cyclic[1]*co);
    }
    const float offset=(i->pitch-s->neutralPitch)*s->sign;
    const float span=fminf(c->pitchMax-s->neutralPitch,s->neutralPitch-c->pitchMin)-c->deadbandZ;
    if(c->maxZ>0 && span>0 && fabsf(offset)>c->deadbandZ) {
        float f=clamp((fabsf(offset)-c->deadbandZ)/span,0,1);
        v[2]=copysignf(c->minZ+(c->maxZ-c->minZ)*f,offset);
    }
}
// Independent horizontal (vector) and vertical slew envelopes. A zero
// vertical acceleration inherits horizontal acceleration; zero decel
// inherits the same group's accel, zero jerk inherits braking jerk.
enum { H3C_XY_GROUP=1, H3C_Z_GROUP=2 };
static float h3cSlewLimit(const h3cConfig_t *c,bool decel,bool vertical) {
    const float accel=vertical && c->slewAccelZ>0?c->slewAccelZ:c->slewAccel;
    const float stop=vertical?c->slewDecelZ:c->slewDecel;
    return decel && stop>0?stop:accel;
}
static float h3cSlewJerk(const h3cConfig_t *c,bool decel,bool vertical) {
    const float limit=h3cSlewLimit(c,decel,vertical);
    const float ramp=vertical?(decel?c->slewDecelTimeZ:c->slewAccelTimeZ):(decel?c->slewDecelTime:c->slewAccelTime);
    const float configured=vertical?(decel?c->slewDecelJerkZ:c->slewAccelJerkZ):(decel?c->slewDecelJerk:c->slewAccelJerk);
    const float cap=configured>0?configured:c->jerk;
    return ramp>0?fminf(cap,limit/ramp):cap;
}
// For a collinear stop use the discrete trajectory's effective deceleration
// and jerk. For simultaneous non-collinear motion the integrated reference
// terminal position below corrects the initial prediction, not GPS recapture.
static void predictStop(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,unsigned first,unsigned end) {
    float v[3]={0},a[3]={0};
    for(unsigned j=first;j<end;j++){v[j]=s->vref[j];a[j]=s->targetAccel[j];}
    const float speed=norm(v);
    float dir[3]={0},along=0;
    if(speed>1e-5f) for(unsigned j=first;j<end;j++) dir[j]=v[j]/speed;
    else {const float m=norm(a);if(m>1e-5f) for(unsigned j=first;j<end;j++) dir[j]=a[j]/m;}
    for(unsigned j=first;j<end;j++) along+=dir[j]*a[j];
    const float J=h3cSlewJerk(c,true,first==2);
    const float peak=fminf(h3cSlewLimit(c,true,first==2),sqrtf(fmaxf(0,J*speed+0.5f*along*along)));
    const float t1=fmaxf(0,(along+peak)/J),t3=peak/J;
    float distance=speed*t1+0.5f*along*t1*t1-J*t1*t1*t1/6;
    float vs=speed+along*t1-0.5f*J*t1*t1;
    if(along<0 && speed<along*along/(2*J)) {
        const float t=-along/J;
        distance=speed*t+0.5f*along*t*t+J*t*t*t/6;
    } else if(peak>1e-6f) {
        const float t2=fmaxf(0,(vs-0.5f*peak*t3)/peak);
        distance+=vs*t2-0.5f*peak*t2*t2;
        vs-=peak*t2;
        distance+=vs*t3-0.5f*peak*t3*t3+J*t3*t3*t3/6;
    }
    for(unsigned j=first;j<end;j++) {
        s->target[j]=i->p[j]+dir[j]*distance;
        s->refPosition[j]=i->p[j];
    }
}
static void referenceGoal(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,
                          const float pilotV[3],float goal[3]) {
    const bool xy= !c->verticalOnly && hypotf(pilotV[0],pilotV[1])>1e-5f;
    const bool z= fabsf(pilotV[2])>1e-5f;
    if(s->mode==H3C_ALIGN) return;
    if(!s->established) {
        if(xy||z) {s->initialSlew=true;s->mode=H3C_SLEW;s->settled=0;memcpy(goal,pilotV,3*sizeof(float));}
        else if(s->mode==H3C_SLEW) {s->mode=H3C_BRAKE;s->settled=0;}
        return;
    }
    for(unsigned group=0;group<2;group++) {
        if(group==0 && c->verticalOnly) continue;
        const unsigned first=group?2:0, end=group?3:2;
        const uint8_t bit=(uint8_t)(1U<<group);
        const bool commanded=group?z:xy;
        if(commanded) {
            if(!(s->slewCommanded&bit)) for(unsigned j=first;j<end;j++) s->refPosition[j]=i->p[j];
            s->slewCommanded|=bit;s->slewPending|=bit;s->slewSettled[group]=0;
            for(unsigned j=first;j<end;j++) {goal[j]=pilotV[j];s->target[j]=s->refPosition[j];}
        } else {
            if(s->slewCommanded&bit) {predictStop(s,c,i,first,end);s->slewCommanded&=(uint8_t)~bit;}
            if(s->slewPending&bit) {
                const float speed=group?fabsf(i->v[2]):hypotf(i->v[0],i->v[1]);
                const float refSpeed=group?fabsf(s->vref[2]):hypotf(s->vref[0],s->vref[1]);
                const float refAccel=group?fabsf(s->targetAccel[2]):hypotf(s->targetAccel[0],s->targetAccel[1]);
                if(speed<c->exitSpeed && refSpeed<c->exitSpeed && refAccel<=h3cSlewJerk(c,true,group!=0)*i->dt && refSpeed<=0.001f) s->slewSettled[group]+=i->dt;
                else s->slewSettled[group]=0;
                if(s->slewSettled[group]>=c->settle) {
                    // Use the integrated stopping trajectory endpoint, not measured position.
                    for(unsigned j=first;j<end;j++) s->target[j]=s->refPosition[j];
                    s->slewPending&=(uint8_t)~bit;s->slewSettled[group]=0;
                }
            }
            if(!(s->slewPending&bit))
                for(unsigned j=first;j<end;j++) goal[j]=c->kpPos*(s->target[j]-i->p[j]);
        }
    }
    limitXY(goal,c->maxXY); goal[2]=clamp(goal[2],-c->maxZ,c->maxZ);
    s->mode=(xy||z)?H3C_SLEW:s->slewPending?H3C_BRAKE:H3C_HOLD;
}
// Common velocity/acceleration trajectory. The acceleration envelope is a
// target: if it falls abruptly, jerk continuity takes precedence while the
// reference converges to it. Integrate acceleration with a trapezoidal step.
static void referenceStepMasked(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,
                                const float goal[3],unsigned mask,bool normal) {
    const float dt=i->dt;
    const bool vertical=mask==4;
    float dv[3]={0},desired[3]={0},da[3]={0};
    float adjusted[3];memcpy(adjusted,goal,sizeof(adjusted));
    if(normal) {
        // Stop a reversing velocity group before accelerating in the opposite
        // direction. Other groups retain their requested velocities.
        for(unsigned group=0;group<2;group++) {
            const unsigned first=group?2:0,end=group?3:2;
            if(!(mask&(1U<<first))) continue;
            float dot=0,speed2=0;
            for(unsigned j=first;j<end;j++){dot+=goal[j]*s->vref[j];speed2+=s->vref[j]*s->vref[j];}
            if(dot<0 && speed2>1e-6f) for(unsigned j=first;j<end;j++) adjusted[j]=0;
        }
    }
    float dot=0;
    for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) {dv[j]=adjusted[j]-s->vref[j];dot+=dv[j]*s->vref[j];}
    const float distance=norm(dv);
    // Select the motion envelope only for this group.
    bool decel=dot<0;
    if(normal && s->established && (s->slewPending & ~s->slewCommanded & (vertical?H3C_Z_GROUP:H3C_XY_GROUP))) decel=true;
    const float aLimit=normal?h3cSlewLimit(c,decel,vertical):s->established?c->slewAccel:brakeLimit(c,i);
    const float jerk=normal?h3cSlewJerk(c,decel,vertical):c->jerk;
    if(mask&3U) s->trajectoryJerkGroup[0]=jerk;
    if(mask&4U) s->trajectoryJerkGroup[1]=jerk;
    s->trajectoryJerk=fmaxf(s->trajectoryJerk,jerk);
    s->trajectoryDecel|=normal&&decel;
    s->accelLimit=fmaxf(s->accelLimit,aLimit);
    if(distance>1e-7f) {
        const float amag=fminf(aLimit,fminf((normal?sqrtf(2*jerk*distance+0.25f*jerk*jerk*dt*dt)-0.5f*jerk*dt:sqrtf(2*jerk*distance)),distance/dt));
        if(amag<distance/dt) s->limitFlags|=H3C_LIMIT_TARGET;
        for(unsigned j=0;j<3;j++) desired[j]=dv[j]*amag/distance;
    }
    for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) da[j]=desired[j]-s->targetAccel[j];
    if(limit3(da,jerk*dt)) s->limitFlags|=H3C_LIMIT_TARGET;
    for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) {
        const float old=s->targetAccel[j];
        s->targetAccel[j]+=da[j];
        const float v0=s->vref[j];
        s->vref[j]+=(old+s->targetAccel[j])*0.5f*dt;
        if(!s->established || (s->slewPending&(j==2?H3C_Z_GROUP:H3C_XY_GROUP)))
            s->refPosition[j]+=(v0+s->vref[j])*0.5f*dt;
        else s->refPosition[j]=s->target[j];
    }
}
// Retain the original common XYZ path for initial braking and pure hold.
// Once pilot slew is requested, each moving group has its own envelope.
// Held corrections remain responsive, without consuming the slew budget.
static void referenceStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,
                          const float goal[3]) {
    enum { XY_AXES=3, Z_AXIS=4, ALL_AXES=7 };
    s->trajectoryJerk=0;s->accelLimit=0;s->trajectoryDecel=false;
    s->trajectorySplit=false;
    if(!s->established && !(s->initialSlew||s->mode==H3C_SLEW)) {
        referenceStepMasked(s,c,i,goal,ALL_AXES,false);
        return;
    }
    const unsigned moving=!s->established?ALL_AXES:
                          (((s->slewPending&H3C_XY_GROUP)?XY_AXES:0)|
                           ((s->slewPending&H3C_Z_GROUP)?Z_AXIS:0));
    const unsigned held=ALL_AXES^moving;
    s->trajectorySplit=moving!=0;
    if(held) referenceStepMasked(s,c,i,goal,held,false);
    if(moving&XY_AXES) referenceStepMasked(s,c,i,goal,XY_AXES,true);
    if(moving&Z_AXIS) referenceStepMasked(s,c,i,goal,Z_AXIS,true);
}
bool h3cStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i) {
    if(!i->request||!configOK(c)||!inputOK(i)) { h3cReset(s); return false; }
    const float dt=i->dt;
    if(s->mode==H3C_OFF) {
        s->sign=c->uprightOnly||i->r[2][2]>=-1e-6f?1:-1;
        s->rpmReference=i->rpm;
        memcpy(s->refPosition,i->p,sizeof(s->refPosition));
        memcpy(s->dAccel,i->a,sizeof(s->dAccel));
        s->hover=c->hoverPitch;
        s->neutralPitch=s->hover*s->sign;
        s->engagePitch=i->pitch;
        memcpy(s->vref,i->v,sizeof(s->vref));
        if(c->verticalOnly) s->vref[0]=s->vref[1]=0;
        s->mode=H3C_ALIGN;
        s->rate[0]=i->gyro[0]; s->rate[1]=i->gyro[1];
        const float r=hypotf(s->rate[0],s->rate[1]); if(r>c->rate) {s->rate[0]*=c->rate/r;s->rate[1]*=c->rate/r;}
    }
    s->valid=false;
    s->elapsed+=dt;
    s->limitFlags=0;
    if(!s->neutralCaptured && c->maxZ>0) {
        if(s->mode==H3C_HOLD && i->captureSampleValid && gpsHoldImuFinite(i->appliedPitch) && s->elapsed>=c->blend) {
            const float sampleDt=fminf(dt,1.0f-s->captureTime);
            s->captureSum+=i->appliedPitch*sampleDt;
            s->captureTime+=sampleDt;
            if(s->captureTime>=0.999999f) {
                s->neutralPitch=s->captureSum/s->captureTime;
                s->neutralCaptured=true;
                // A shifted band must never itself trigger a vertical slew.
                s->neutralReady=false;
            }
        } else {s->captureTime=0;s->captureSum=0;}
    }
    float pilotV[3]={0};
    makePilotVelocity(s,c,i,pilotV);
    if(s->mode!=H3C_ALIGN) {
        if(!s->neutralReady && fabsf(i->pitch-s->neutralPitch)<=c->deadbandZ) s->neutralReady=true;
        if(!s->neutralReady) pilotV[2]=0;
    }
    float goal[3]={0};
    referenceGoal(s,c,i,pilotV,goal);
    if(c->verticalOnly) goal[0]=goal[1]=0;
    referenceStep(s,c,i,goal);
    // Feedforward only while a group follows a braking/slew trajectory.
    // Held axes rely on PID feedback, not artificial position-correction acceleration.
    float ff[3];const float alpha=dt/(c->dFilter+dt);
    for(unsigned j=0;j<3;j++) {
        const bool moving=!s->established || (s->slewPending&(j==2?H3C_Z_GROUP:H3C_XY_GROUP));
        ff[j]=(moving?c->accelFF*s->targetAccel[j]:0)-s->feedforward[j];
        s->dAccel[j]+=alpha*(i->a[j]-s->dAccel[j]);
    }
    if(s->trajectorySplit) {
        limitXY(ff,s->trajectoryJerkGroup[0]*dt*c->accelFF);
        const float maxZ=s->trajectoryJerkGroup[1]*dt*c->accelFF;
        ff[2]=clamp(ff[2],-maxZ,maxZ);
    } else limit3(ff,s->trajectoryJerk*dt*c->accelFF);
    for(unsigned j=0;j<3;j++){s->feedforward[j]+=ff[j];ff[j]=s->feedforward[j];}
    float error[3], candidateI[3], raw[3];
    for(unsigned j=0;j<3;j++) {
        error[j]=s->vref[j]-i->v[j];
        candidateI[j]=s->integral[j]+(j==2?c->kiZ:c->ki)*error[j]*dt;
    }
    for(unsigned j=0;j<3;j++) raw[j]=(j==2?c->kpZ:c->kp)*error[j]+s->integral[j]-(j==2?c->kdZ:c->kd)*s->dAccel[j]+ff[j];
    if(c->verticalOnly) raw[0]=raw[1]=candidateI[0]=candidateI[1]=0;
    bool saturated=false;
    memcpy(s->accel,raw,sizeof(raw));
    memcpy(s->thrust,raw,sizeof(raw)); s->thrust[2]+=H3C_G;
    // Gravity and drag arrest a climb; do not request downward earth thrust.
    if(!s->established && !s->initialSlew && i->v[2]>0 && s->thrust[2]<0) {
        s->thrust[2]=0;s->limitFlags|=H3C_LIMIT_UP_THRUST;
        if(candidateI[2]<s->integral[2]) candidateI[2]=s->integral[2];
    }
    const float thrust=norm(s->thrust);
    if(!gpsHoldImuFinite(thrust)) {h3cReset(s);return false;}
    float body[3];chooseAxis(s,c,i,body);
    s->alignment=acosf(clamp(body[2],-1,1))/H3C_RAD;
    // ALIGN is an engagement-only state. Do not re-enter or attenuate
    // collective for normal thrust-vector tracking error after recovery.
    s->authority=s->mode==H3C_ALIGN?clamp((c->alignStart-s->alignment)/(c->alignStart-c->alignFull),0,1):1;
    // Body Z cross desired body-axis. Deterministic roll for exact antipodal case.
    const float axisNorm=hypotf(body[0],body[1]);
    float rateWanted[2]={0};
    if(s->alignment>0.01f) {
        const float stopSpeed=sqrtf(2*c->angularAccel*s->alignment);
        if(stopSpeed>c->rate) s->limitFlags|=H3C_LIMIT_RATE;
        const float speed=fminf(c->rate,stopSpeed);
        if(axisNorm>1e-4f) {rateWanted[0]=-body[1]*speed/axisNorm;rateWanted[1]=body[0]*speed/axisNorm;}
        else rateWanted[0]=speed;
        // Proportional near zero suppresses rate chatter.
        const float gain=fminf(1,s->alignment*4.0f/fmaxf(speed,0.001f));
        rateWanted[0]*=gain;rateWanted[1]*=gain;
    }
    float dr[2]={rateWanted[0]-s->rate[0],rateWanted[1]-s->rate[1]};
    const float drLen=hypotf(dr[0],dr[1]), maxStep=c->angularAccel*dt;
    if(drLen>maxStep) {s->limitFlags|=H3C_LIMIT_ANG_ACCEL;dr[0]*=maxStep/drLen;dr[1]*=maxStep/drLen;}
    for(unsigned j=0;j<2;j++) s->rate[j]=c->verticalOnly?0:s->rate[j]+dr[j];
    // Project requested acceleration on measured rotor normal, independent
    // of the latched orientation. Airflow feedforward uses planned velocity.
    float projected=0, axial=0;
    for(unsigned j=0;j<3;j++){projected+=s->thrust[j]*i->r[j][2];axial+=s->vref[j]*i->r[j][2];}
    if(c->verticalOnly) projected=s->thrust[2]*s->sign/fmaxf(0.2f,s->sign*i->r[2][2]);
    s->currentRpm=i->rpm;s->rpmScale=1;s->airflowPitch=0;
    if(s->rpmReference>0 && i->rpm>0) {
        const float ratio=i->rpm/s->rpmReference;
        s->rpmScale=ratio*ratio;
        s->airflowPitch=c->airflowComp*atan2f(axial,i->rpm*0.1047197551f*c->rotorRadius)/H3C_RAD;
    }
    s->thrustSign=projected>0?1:projected<0?-1:0;
    const float requestedPitch=s->hover*projected/(H3C_G*s->rpmScale)+s->airflowPitch;
    const float achievable=clamp(requestedPitch,c->pitchMin,c->pitchMax);
    if(achievable!=requestedPitch) s->limitFlags|=H3C_LIMIT_COLLECTIVE;
    if(s->authority<0.999f) s->limitFlags|=H3C_LIMIT_ALIGNMENT;
    saturated=achievable!=requestedPitch||s->authority<0.999f||(s->limitFlags&(H3C_LIMIT_TILT|H3C_LIMIT_UP_THRUST));
    s->pitch=achievable*s->authority;
    // Blend only within the aligned sector; do not retain a wrong-sign pilot
    // collective during an unusual-attitude engagement.
    if(thrust>=0.01f && s->alignment<=c->alignFull && s->elapsed<c->blend && s->engagePitch*s->thrustSign>=0) {
        const float f=clamp(s->elapsed/fmaxf(c->blend,dt),0,1);
        s->pitch=clamp(s->engagePitch+(s->pitch-s->engagePitch)*f,c->pitchMin,c->pitchMax);
        s->limitFlags|=H3C_LIMIT_BLEND;
        saturated=true;
    }
    if(s->mode==H3C_ALIGN && s->alignment<=c->alignFull) {s->mode=H3C_BRAKE;s->settled=0;}
    // Physical thrust clipping: remove only the integral increment that
    // pushes farther along the saturated force vector. Permit orthogonal
    // and unwinding corrections. ALIGN/blend retain existing gating.
    if(s->mode==H3C_ALIGN) memset(s->integral,0,sizeof(s->integral));
    else if(!(s->limitFlags&(H3C_LIMIT_ALIGNMENT|H3C_LIMIT_BLEND))) {
        if((s->limitFlags&H3C_LIMIT_COLLECTIVE) && thrust>0.01f) {
            float dot=0;
            for(unsigned j=0;j<3;j++) dot+=(candidateI[j]-s->integral[j])*s->thrust[j];
            if(dot>0) for(unsigned j=0;j<3;j++) candidateI[j]-=dot*s->thrust[j]/(thrust*thrust);
        }
        if(s->limitFlags&H3C_LIMIT_TILT) {
            // Freeze only the component of the increment pushing beyond the
            // feasible thrust direction. Orthogonal corrections remain available.
            float along=0,residual[3],dot=0;
            for(unsigned j=0;j<3;j++) along+=s->thrust[j]*s->axisTarget[j];
            for(unsigned j=0;j<3;j++) {residual[j]=s->thrust[j]-along*s->axisTarget[j];dot+=(candidateI[j]-s->integral[j])*residual[j];}
            const float r=norm(residual);
            if(dot>0 && r>1e-5f) for(unsigned j=0;j<3;j++) candidateI[j]-=dot*residual[j]/(r*r);
        }
        memcpy(s->integral,candidateI,sizeof(candidateI));
    }
    s->saturated=saturated;
    if(s->mode==H3C_BRAKE && !s->established) {
        const float speed=c->verticalOnly?fabsf(i->v[2]):norm(i->v);
        if(speed<c->exitSpeed&&norm(s->vref)<c->exitSpeed&&s->alignment<=c->alignFull) s->settled+=dt;
        else s->settled=0;
        if(s->settled>=c->settle) {
            memcpy(s->target,i->p,sizeof(s->target));
            memcpy(s->refPosition,i->p,sizeof(s->refPosition));
            s->mode=H3C_HOLD;s->established=true;
            }
    }
    s->valid=finiteVec(s->vref)&&finiteVec(s->targetAccel)&&finiteVec(s->integral)&&finiteVec(s->accel)&&finiteVec(s->thrust)&&gpsHoldImuFinite(s->rate[0])&&
        gpsHoldImuFinite(s->rate[1])&&gpsHoldImuFinite(s->pitch);
    if(!s->valid) h3cReset(s);
    return s->valid;
}
#endif

#if defined(USE_GPS_HOLD) && !defined(GPS_HOLD_CONTROLLER_HOST_TEST)
#include "flight/gps_hold_estimator.h"
#include "flight/imu.h"
#include "flight/setpoint.h"
#include "flight/pid.h"
#include "flight/hold_aux.h"
#include "flight/motors.h"
#include "flight/rescue.h"
#include "flight/failsafe.h"
#include "flight/gps_hold_collective.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/rc_rates.h"
#include "fc/runtime_config.h"
#include "rx/rx.h"
#include "pg/gps_hold.h"
#include "pg/mixer.h"
#include "common/axis.h"
#include "sensors/gyro.h"

static h3cState_t controller;
static gpsHoldConfig_t applied;
static bool configured, ready, haveTick;
static uint32_t lastTick, outputStamp;
bool gpsHoldFlightAuthority(void) { return configured ? applied.active==1 : gpsHoldConfig()->active==1; }
static holdAuxState_e switchState(void) {
    return holdAuxState(applied.aux_channel,applied.aux_min_us,applied.aux_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,
        rxIsReceivingSignal()&&rxAreFlightChannelsValid());
}
static bool noConflict(void) {
    return !failsafeIsActive() && getRescueState()==RESCUE_STATE_OFF &&
        !FLIGHT_MODE(FAILSAFE_MODE|RESCUE_MODE|GPS_RESCUE_MODE) &&
        !IS_RC_MODE_ACTIVE(BOXFAILSAFE) && !IS_RC_MODE_ACTIVE(BOXRESCUE) &&
        !IS_RC_MODE_ACTIVE(BOXGPSRESCUE);
}
static bool powered(timeUs_t now) {
    return ARMING_FLAG(ARMED) && applied.min_rpm>0 &&
        gpsHoldRpmHealthy(now,applied.min_rpm);
}
static unsigned requiredFlags(void) {
    return H3_IMU|H3_Z|(applied.vertical_only?0:H3_XY|H3_MAG|H3_GPS);
}
static bool estimateOK(timeUs_t now) {
    return (gpsHoldEstimateFlags(now)&requiredFlags())==requiredFlags();
}
static void invalidate(void) { h3cReset(&controller); ready=false; haveTick=false; }
void gpsHoldControllerUpdate(timeUs_t now) {
    if(!ARMING_FLAG(ARMED)) {
        if(!configured || memcmp(&applied,gpsHoldConfig(),sizeof(applied))) {
            applied=*gpsHoldConfig(); configured=true; invalidate();
        }
    }
    if(!configured) return;
    if(applied.braking_jerk_x10<10U) {invalidate();return;}
    if(ARMING_FLAG(ARMED) && memcmp(&applied,gpsHoldConfig(),sizeof(applied))) {invalidate();return;}
    const holdAuxState_e sw=switchState();
    const bool eligible=noConflict() && estimateOK(now) && (!gpsHoldFlightAuthority() || powered(now));
    if(sw!=HOLD_AUX_ON || !eligible) {
        invalidate();
        if(sw==HOLD_AUX_OFF && eligible) ready=true;
        return;
    }
    if(!ready) return;
    gpsHoldState_t e;
    if(!gpsHoldGetEstimate(now,&e)) {invalidate();return;}
    if(haveTick && e.tick==lastTick) return;
    const uint32_t delta=haveTick?e.tick-lastTick:1;
    if(delta>6) {invalidate();return;}
    haveTick=true;lastTick=e.tick;
    const mixerInput_t *mix=mixerInputs(MIXER_IN_STABILIZED_COLLECTIVE);
    float lo,hi;
    if(!gpsHoldPitchBounds(applyRatesCurve(FD_COLL,-1),applyRatesCurve(FD_COLL,1),mix->min,mix->max,&lo,&hi)) {invalidate();return;}
    h3cConfig_t c={
        .kpPos=applied.pos_kp*.01f,.kp=applied.vel_kp*.01f,
        .ki=applied.vel_ki*.01f,.kd=applied.vel_kd*.01f,
        .kpZ=applied.vel_z_kp*.01f,.kiZ=applied.vel_z_ki*.01f,.kdZ=applied.vel_z_kd*.01f,
        .brakingAccel=applied.braking_accel_max_x10*.1f,.brakingMin=applied.braking_accel_min_x10*.1f,.brakingTime=applied.braking_time_ms*.001f,
        .slewAccel=applied.slew_horz_accel_x10*.1f,.jerk=applied.braking_jerk_x10*.1f,
        .slewDecel=applied.slew_horz_decel_x10*.1f,.slewAccelTime=applied.slew_horz_accel_time_x10*.1f,.slewDecelTime=applied.slew_horz_decel_time_x10*.1f,
        .slewAccelJerk=applied.slew_horz_accel_jerk_x10*.1f,.slewDecelJerk=applied.slew_horz_decel_jerk_x10*.1f,.accelFF=applied.accel_ff_pct*.01f,
         .slewAccelZ=applied.slew_vert_accel_x10*.1f,.slewDecelZ=applied.slew_vert_decel_x10*.1f,
        .slewAccelTimeZ=applied.slew_vert_accel_time_x10*.1f,.slewDecelTimeZ=applied.slew_vert_decel_time_x10*.1f,
        .slewAccelJerkZ=applied.slew_vert_accel_jerk_x10*.1f,.slewDecelJerkZ=applied.slew_vert_decel_jerk_x10*.1f,
        .rate=applied.max_angular_rate_x10*.1f,.angularAccel=applied.max_angular_accel_x10*.1f,
        .alignStart=applied.align_collective_start_deg,.alignFull=applied.align_collective_full_deg,
        .exitSpeed=applied.brake_exit_velocity_x_10*.1f,.settle=applied.settle_ms*.001f,
        .blend=applied.engage_ms*.001f,
        .hoverPitch=applied.hover_pitch_x_10*.1f,
        // Use the full configured collective travel; the mixer still enforces its limits.
        .pitchMin=lo,.pitchMax=hi,
        .maxXY=applied.max_horz_slew_velocity_x10*.1f,.maxZ=applied.max_vert_slew_velocity_x10*.1f,.minZ=applied.min_vert_slew_velocity_x_10*.1f,
        .deadbandXY=applied.cyclic_deadband_pct*.01f,.deadbandZ=applied.collective_deadband_x_10*.1f,
        .dFilter=applied.d_filter_ms*.001f,.tiltLow=applied.tilt_low_deg,
        .tiltLowSpeed=applied.tilt_low_speed_x10*.1f,.tiltHighSpeed=applied.tilt_high_speed_x10*.1f,
        .airflowComp=applied.airflow_comp_pct*.01f,.rotorRadius=applied.rotor_radius_mm*.001f,
        .uprightOnly=applied.upright_only,.verticalOnly=applied.vertical_only
    };
    h3cInput_t i={.request=true,.valid=true,.dt=delta*.005f,
        .rpm=gpsHoldRpmHealthy(now,applied.min_rpm)?getHeadSpeedf():0,
        .pitch=getSetpoint(FD_COLL)*GPS_HOLD_DEG_PER_SETPOINT,
        .appliedPitch=pidGetCollective()*(1000*GPS_HOLD_DEG_PER_SETPOINT),.captureSampleValid=ARMING_FLAG(ARMED),
        .cyclic={getDeflection(FD_PITCH),getDeflection(FD_ROLL)},
        .gyro={gyro.gyroADCf[FD_ROLL],gyro.gyroADCf[FD_PITCH]}};
    memcpy(i.p,e.p,sizeof(i.p));memcpy(i.v,e.v,sizeof(i.v));memcpy(i.a,e.a,sizeof(i.a));
    if(c.verticalOnly) i.p[0]=i.p[1]=i.v[0]=i.v[1]=i.a[0]=i.a[1]=0;
    const float decl=applied.declination_deg*H3C_RAD;
    const float co=cosf(decl),sn=sinf(decl);
    for(unsigned j=0;j<3;j++) {
        const float n=rMat[0][j],east=-rMat[1][j];
        i.r[0][j]=co*n-sn*east;i.r[1][j]=sn*n+co*east;i.r[2][j]=rMat[2][j];
    }
    i.yaw=atan2f(i.r[1][0],i.r[0][0]);
    if(c.verticalOnly && (c.uprightOnly?rMat[2][2]:fabsf(rMat[2][2])) < cosf(c.alignFull*H3C_RAD)) {invalidate();return;}
    if(!h3cStep(&controller,&c,&i)) {invalidate();return;}
    outputStamp=(uint32_t)now;
}
static bool outputAvailable(timeUs_t now) {
    if(!gpsHoldFlightAuthority()||!configured||!controller.valid) return false;
    if((uint32_t)now-outputStamp>30000U || switchState()!=HOLD_AUX_ON ||
       !powered(now) || !noConflict() || !estimateOK(now) ||
       (applied.vertical_only && (controller.sign*rMat[2][2])<cosf(applied.align_collective_start_deg*H3C_RAD))) {invalidate();return false;}
    return true;
}
float gpsHoldApplyRate(timeUs_t now,unsigned axis,float manual) {
    if(!outputAvailable(now)||applied.vertical_only) return manual;
    if(axis==FD_ROLL) return controller.rate[0];
    if(axis==FD_PITCH) return controller.rate[1];
    return manual;
}
float gpsHoldApplyCollective(timeUs_t now,float manual) {
    return outputAvailable(now)?controller.pitch/GPS_HOLD_DEG_PER_SETPOINT:manual;
}
static int32_t scaled(float value) {
    return gpsHoldImuFinite(value)?(int32_t)lrintf(clamp(value,-2000000,2000000)*1000):0;
}
void gpsHoldReadControllerLog(timeUs_t now,int32_t out[H3C_LOG_COUNT]) {
    memset(out,0,sizeof(int32_t)*H3C_LOG_COUNT);
    out[31]=controller.valid?(int32_t)(now-outputStamp):-1;
    out[32]=scaled(pidGetSetpoint(FD_ROLL));
    out[33]=scaled(pidGetSetpoint(FD_PITCH));
    out[34]=scaled(pidGetCollective()*1000*GPS_HOLD_DEG_PER_SETPOINT);
    out[35]=scaled(getSetpoint(FD_COLL)*GPS_HOLD_DEG_PER_SETPOINT);
    if(!controller.valid || (uint32_t)now-outputStamp>30000U) return;
    for(unsigned j=0;j<3;j++) {
        out[j]=scaled(controller.target[j]);out[3+j]=scaled(controller.vref[j]);
        out[6+j]=scaled(controller.accel[j]);out[9+j]=scaled(controller.thrust[j]);
    }
    out[12]=scaled(controller.rate[0]);out[13]=scaled(controller.rate[1]);
    out[14]=scaled(controller.pitch);out[15]=scaled(controller.alignment);
    out[16]=scaled(controller.authority);out[17]=controller.mode;
    out[18]=1|(gpsHoldFlightAuthority()?2:0)|(controller.saturated?4:0)|(controller.neutralReady?8:0)|(controller.mode!=H3C_ALIGN?16:0)|(controller.neutralCaptured?32:0);
    out[19]=(int32_t)controller.sign;
    out[20]=(int32_t)controller.thrustSign;
    for(unsigned j=0;j<3;j++) {out[21+j]=scaled(controller.integral[j]);out[24+j]=scaled(controller.targetAccel[j]);}
    out[27]=scaled(controller.accelLimit);
    out[28]=(int32_t)(controller.limitFlags|(controller.trajectoryDecel?H3C_LOG_SLEW_DECEL:0U));
    out[29]=scaled(controller.neutralPitch);
    out[30]=scaled(controller.captureTime);
    for(unsigned j=0;j<3;j++) {out[36+j]=scaled(controller.refPosition[j]);out[39+j]=scaled(controller.axisTarget[j]);}
    out[42]=scaled(controller.tiltLimit);out[43]=scaled(controller.airflowPitch);
    out[44]=scaled(controller.rpmReference);out[45]=scaled(controller.currentRpm);out[46]=scaled(controller.rpmScale);
    for(unsigned j=0;j<3;j++) out[47+j]=scaled(controller.feedforward[j]);
}
#endif


