// GPL-3.0-or-later. GPS Hold v0.11. No motor or governor commands.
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
void h3cReset(h3cState_t *s) { memset(s,0,sizeof(*s)); }
// Outer heading P only. Heading is NEU clockwise-positive; Rotorflight gyro
// and PID yaw setpoint are clockwise-negative. Do not hold yaw when unrequested.
bool h3cWaypointYawStep(h3cWaypointYaw_t *s,const h3cInput_t *i,const float target[3],
    bool request,bool upright,bool settled,bool horizontal,float kp,float maxRate,float tolerance) {
    if(!request) {memset(s,0,sizeof(*s));return false;}
    s->active=false;s->rate=0;
    if(!upright || !gpsHoldImuFinite(i->yaw) || !finiteVec(i->p) || !finiteVec(target) ||
       !gpsHoldImuFinite(kp) || !gpsHoldImuFinite(maxRate) || !gpsHoldImuFinite(tolerance) ||
       kp<=0 || maxRate<=0 || tolerance<=0) return false;
    if(!s->latched) {
        if(!settled)return false;
        const float n=target[0]-i->p[0],e=target[1]-i->p[1];
        s->heading=horizontal && hypotf(n,e)>i->waypointPositionTolerance?atan2f(e,n):i->yaw;
        s->latched=true;
    }
    const float difference=s->heading-i->yaw;
    const float error=atan2f(sinf(difference),cosf(difference))/H3C_RAD;
    s->active=true;s->rate=clamp(-kp*error,-maxRate,maxRate);
    return fabsf(error)<=tolerance;
}
static bool configOK(const h3cConfig_t *c) {
    const float values[]={c->trackingTolerance,c->kpRadial,c->kiRadial,c->kdRadial,c->kpAxial,c->kiAxial,c->kdAxial,c->brakingAccel,c->brakingMin,c->brakingTime,c->slewAccel,c->jerk,c->rate,c->angularAccel,
        c->alignStart,c->alignFull,c->exitSpeed,c->settle,c->blend,c->hoverPitch,
        c->pitchMin,c->pitchMax,c->maxXY,c->maxZ,c->minZ,c->deadbandXY,c->deadbandZ,
        c->slewDecel,c->slewAccelTime,c->slewDecelTime,c->slewAccelJerk,c->slewDecelJerk,c->accelFF,
        c->slewAccelZ,c->slewDecelZ,c->slewAccelTimeZ,c->slewDecelTimeZ,c->slewAccelJerkZ,c->slewDecelJerkZ,
        c->integralMax,c->tiltLow,c->tiltLowSpeed,c->tiltHighSpeed,c->airflowComp,c->rotorRadius,c->dragPct[0],c->dragPct[1],c->dragPct[2],
        c->alignMinSpeed,c->alignMaxAngle,c->trimGain};
    for(unsigned j=0;j<sizeof(values)/sizeof(values[0]);j++) if(!gpsHoldImuFinite(values[j])) return false;
    return c->dragPct[0]>=0 && c->dragPct[0]<=100 && c->dragPct[1]>=0 && c->dragPct[1]<=100 && c->dragPct[2]>=0 && c->dragPct[2]<=100 &&
        c->alignMinSpeed>=0 && c->alignMaxAngle>=0 && c->alignMaxAngle<90 && c->trimGain>=0 && c->trimGain<=10 &&
        c->trackingTolerance>=0&&c->trackingTolerance<=1&&c->kpRadial>0&&c->kiRadial>=0&&c->kdRadial>=0&&c->kpAxial>0&&c->kiAxial>=0&&c->kdAxial>=0&&c->brakingAccel>0&&c->slewAccel>0&&
        c->jerk>0 && c->brakingMin>=0 && c->brakingMin<=c->brakingAccel && c->brakingTime>0 && c->brakingAccel<=100.0f&&c->slewAccel<=100.0f&&c->rate>0&&c->angularAccel>0&&c->alignStart<=90&&
        c->alignFull>=0&&c->alignFull<c->alignStart&&c->exitSpeed>0&&c->settle>0&&c->blend>=0&&
        c->hoverPitch>0&&c->pitchMin<0&&c->pitchMax>0&&c->pitchMin<=-c->hoverPitch&&
        c->pitchMax>=c->hoverPitch&&c->maxXY>=0&&c->maxZ>=0&&c->minZ>=0&&c->minZ<=c->maxZ&&
        c->deadbandXY>=0&&c->deadbandXY<1&&c->deadbandZ>=0 &&
        c->slewDecel>=0 && c->slewDecel<=100 && c->slewAccelTime>=0 && c->slewDecelTime>=0 &&
        c->slewAccelJerk>=0 && c->slewDecelJerk>=0 && c->accelFF>=0 && c->accelFF<=10 &&
        c->slewAccelZ>=0 && c->slewAccelZ<=100 && c->slewDecelZ>=0 && c->slewDecelZ<=100 &&
        c->slewAccelTimeZ>=0 && c->slewDecelTimeZ>=0 && c->slewAccelJerkZ>=0 && c->slewDecelJerkZ>=0 &&
        c->integralMax>=0 && c->tiltLow>=0 && c->tiltLow<=90 && c->tiltLowSpeed>=0 &&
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
static float dot3(const float a[3],const float b[3]) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
static void gainVector(const h3cInput_t *i,const float error[3],float radial,float axial,float out[3]) {
    const float shaft[3]={i->r[0][2],i->r[1][2],i->r[2][2]};
    const float k=(axial-radial)*dot3(error,shaft);
    for(unsigned j=0;j<3;j++) out[j]=radial*error[j]+k*shaft[j];
}
// Clamp only along the commanded 3D direction, never the lateral path.
// Scalar projected P/D gives equivalent corrective velocity along that direction.
// A zero effective D has no finite velocity equivalence, so skip the clamp.
static void adaptReference(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,const float pilotV[3]) {
    const float speed=norm(pilotV);
    if(c->trackingTolerance<=0 || speed<1e-5f) return;
    float dir[3],error[3];
    for(unsigned j=0;j<3;j++){dir[j]=pilotV[j]/speed;error[j]=s->refPosition[j]-i->p[j];}
    if(dot3(s->vref,dir)<=0) return; // don't clamp opposite a reversing trajectory
    const float shaft[3]={i->r[0][2],i->r[1][2],i->r[2][2]};
    const float axial=dot3(dir,shaft),w=axial*axial;
    const float kp=c->kpRadial+(c->kpAxial-c->kpRadial)*w;
    const float kd=c->kdRadial+(c->kdAxial-c->kdRadial)*w;
    if(kd<=1e-6f || kp<=1e-6f) return;
    const float excess=dot3(error,dir)-c->trackingTolerance*speed*kd/kp;
    if(excess>0) for(unsigned j=0;j<3;j++) s->refPosition[j]-=excess*dir[j];
}
// Common velocity/acceleration trajectory. The acceleration envelope is a
// target: if it falls abruptly, jerk continuity takes precedence while the
// reference converges to it. Integrate acceleration with a trapezoidal step.
static void referenceStepMasked(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,
                                const float goal[3],unsigned mask,bool normal) {
    const float dt=i->dt;
    const bool vertical=mask==4;
    float dv[3]={0},desired[3]={0},da[3]={0},a[3]={0},v[3]={0},g[3]={0};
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
    for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) {
        v[j]=s->vref[j];a[j]=s->targetAccel[j];g[j]=adjusted[j];
        dv[j]=g[j]-v[j];dot+=dv[j]*v[j];
    }
    const float distance=norm(dv);
    // Select the motion envelope only for this group.
    bool decel=dot<0;
    const float an=norm(a), ae=dot3(a,dv);
    // Finish unwinding braking acceleration with the braking jerk, even if
    // a new command asks to accelerate again before the stop has completed.
    // This is the actual acceleration phase, not just the new velocity error.
    if(normal && ae<=0 && (dot3(a,v)<0 || dot3(a,g)<0)) decel=true;

    const float aLimit=normal?h3cSlewLimit(c,decel,vertical):s->established?c->slewAccel:brakeLimit(c,i);
    const float jerk=normal?h3cSlewJerk(c,decel,vertical):c->jerk;
    if(mask&3U) s->trajectoryJerkGroup[0]=jerk;
    if(mask&4U) s->trajectoryJerkGroup[1]=jerk;
    s->trajectoryJerk=fmaxf(s->trajectoryJerk,jerk);
    s->trajectoryDecel|=normal&&decel;
    s->accelLimit=fmaxf(s->accelLimit,aLimit);
    // Snap only a tiny terminal remainder, with an acceleration change
    // within the current jerk budget. The fixed hold reference is then exact.
    float v2=0,a2=0,g2=0;
    for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) {
        v2+=s->vref[j]*s->vref[j];a2+=s->targetAccel[j]*s->targetAccel[j];g2+=goal[j]*goal[j];
    }
    if(g2<1e-12f && sqrtf(v2)<=jerk*dt*dt && sqrtf(a2)<=jerk*dt) {
        for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) {
            s->refPosition[j]+=.5f*s->vref[j]*dt;
            s->vref[j]=s->targetAccel[j]=0;
        }
        return;
    }
    // The velocity still to be gained while unwinding current acceleration
    // at the selected jerk is a*|a|/(2J). If that passes the goal along the
    // current acceleration direction, unwind now instead of building more.
    const bool unwind=an>1e-7f && ae<=an*an*an/(2.0f*jerk);
    if(!unwind && distance>1e-7f) {
        // Bound next acceleration using its trapezoidal velocity integral
        // this step plus its remaining jerk-limited stopping impulse.
        const float along=ae/distance;
        const float budget=fmaxf(0.0f,distance-.5f*dt*along);
        const float half=.5f*jerk*dt;
        const float amag=fminf(aLimit,sqrtf(2.0f*jerk*budget+half*half)-half);
        if(amag<aLimit) s->limitFlags|=H3C_LIMIT_TARGET;
        for(unsigned j=0;j<3;j++) desired[j]=dv[j]*amag/distance;
    } else if(unwind) s->limitFlags|=H3C_LIMIT_TARGET;
    for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) da[j]=desired[j]-s->targetAccel[j];
    if(limit3(da,jerk*dt)) s->limitFlags|=H3C_LIMIT_TARGET;
    for(unsigned j=0;j<3;j++) if(mask&(1U<<j)) {
        const float old=s->targetAccel[j];
        s->targetAccel[j]+=da[j];
        const float v0=s->vref[j];
        s->vref[j]+=(old+s->targetAccel[j])*0.5f*dt;
        s->refPosition[j]+=(v0+s->vref[j])*0.5f*dt;
    }
}
// Initial recovery uses the common braking envelope. Normal commanded
// motion uses independent earth-frame limits but a single reference vector.
static void referenceStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,
                          const float goal[3]) {
    s->trajectoryJerk=0;s->accelLimit=0;s->trajectoryDecel=false;
    s->trajectorySplit=s->established||s->initialSlew;
    if(!s->trajectorySplit) referenceStepMasked(s,c,i,goal,7,false);
    else {
        referenceStepMasked(s,c,i,goal,3,true);
        referenceStepMasked(s,c,i,goal,4,true);
    }

}
static bool waypointGoal(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,float goal[3]) {
    if(!i->waypointAllowed) {s->waypointActive=false;s->waypointBraking=false;return false;}
    if(i->waypointTrigger && !s->waypointActive && s->established && s->mode==H3C_HOLD &&
       norm(i->v)<=i->waypointVelocityTolerance && i->waypointSpeed>0 && !c->verticalOnly &&
       finiteVec(i->waypointOffset) && (i->waypointAbsolute || norm(i->waypointOffset)>1e-5f)) {
        if(i->waypointAbsolute) memcpy(s->waypointTarget,i->waypointOffset,sizeof(s->waypointTarget));
        else {
        const float co=cosf(i->yaw),sn=sinf(i->yaw);
        s->waypointTarget[0]=i->p[0]+i->waypointOffset[0]*co-i->waypointOffset[1]*sn;
        s->waypointTarget[1]=i->p[1]+i->waypointOffset[0]*sn+i->waypointOffset[1]*co;
        s->waypointTarget[2]=i->p[2]+i->waypointOffset[2];
        }
        s->waypointActive=true;s->waypointBraking=false;
    }
    if(!s->waypointActive)return false;
    float remaining[3],error[3];
    for(unsigned j=0;j<3;j++){remaining[j]=s->waypointTarget[j]-s->refPosition[j];error[j]=s->waypointTarget[j]-i->p[j];}
    const float dist=norm(remaining);
    // Target speed from a conservative stopping envelope: allow the entire
    // deceleration ramp, then constant deceleration. Existing referenceStep
    // still enforces independent XY/Z acceleration and jerk bounds.
    const float a=fminf(h3cSlewLimit(c,true,false),h3cSlewLimit(c,true,true));
    const float jerk=fminf(h3cSlewJerk(c,true,false),h3cSlewJerk(c,true,true));
    const float ramp=a/jerk;
    const float stopSpeed=fmaxf(0.0f,sqrtf(a*a*ramp*ramp+2*a*dist)-a*ramp);
    // Finish stopped at the exact waypoint, within a small reference error.
    // Measured position/velocity must also satisfy the requested arrival criteria.
    if(dist<=.01f && norm(s->vref)<=.02f && norm(s->targetAccel)<=.03f) {
        s->waypointBraking=true;
    }
    if(s->waypointBraking) {
        if(norm(s->vref)<=1e-6f && norm(s->targetAccel)<=1e-6f) {
            memcpy(s->refPosition,s->waypointTarget,sizeof(s->refPosition));
            if(norm(error)<=i->waypointPositionTolerance && norm(i->v)<=i->waypointVelocityTolerance) {
                s->waypointActive=false;s->waypointBraking=false;
            }
        }
        return true;
    }
    if(dist>1e-6f) {
        const float speed=fminf(i->waypointSpeed,stopSpeed);
        for(unsigned j=0;j<3;j++)goal[j]=remaining[j]*speed/dist;
    }
    return true;
}
// Rotor acceleration needed to cancel airframe drag, earth frame. Body axes are
// summed as a vector: X is linear in speed (rotor in-plane force dominates in the
// logs), Y/Z remain quadratic. Coefficients are percent of weight at 20 m/s.
static void dragCompensation(const h3cConfig_t *c,const h3cInput_t *i,float out[3]) {
    out[0]=out[1]=out[2]=0;
    for(unsigned b=0;b<3;b++) {
        if(c->dragPct[b]==0) continue;
        const float vb=i->r[0][b]*i->v[0]+i->r[1][b]*i->v[1]+i->r[2][b]*i->v[2];
        const float ratio=b==0?vb/20.0f:vb*fabsf(vb)/400.0f;
        const float compensate=H3C_G*0.01f*c->dragPct[b]*ratio;
        for(unsigned e=0;e<3;e++) out[e]+=i->r[e][b]*compensate;
    }
}
static void updateRpm(h3cState_t *s,const h3cInput_t *i) {
    s->currentRpm=i->rpm;s->rpmScale=1;
    if(s->rpmReference>0 && i->rpm>0) {const float ratio=i->rpm/s->rpmReference;s->rpmScale=ratio*ratio;}
}
static float airflowPitch(const h3cConfig_t *c,const h3cState_t *s,const h3cInput_t *i,float axial) {
    return s->rpmReference>0 && i->rpm>0?c->airflowComp*atan2f(axial,i->rpm*0.1047197551f*c->rotorRadius)/H3C_RAD:0;
}
// Slew the two rotor-axis rate commands toward the desired body-frame normal.
static void attitudeRate(h3cState_t *s,const h3cConfig_t *c,const float body[3],float dt) {
    s->alignment=acosf(clamp(body[2],-1,1))/H3C_RAD;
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
}
// ALIGN: brake along the velocity direction latched at engagement while the
// rotor is still turning. Eligible only when the disc is roughly edge-on to the
// path and already in the recovery hemisphere, at any bank; otherwise BRAKE.
static bool pathEligible(const h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i) {
    const float speed=norm(i->v);
    if(c->verticalOnly || i->floorRecovery || i->waypointHold || c->alignMaxAngle<=0 ||
       speed<fmaxf(c->alignMinSpeed,c->exitSpeed) || s->sign*i->r[2][2]<=0) return false;
    const float axial=i->r[0][2]*i->v[0]+i->r[1][2]*i->v[1]+i->r[2][2]*i->v[2];
    return fabsf(axial)<=speed*sinf(c->alignMaxAngle*H3C_RAD);
}
#define H3C_PATH_CORRECTION 4.0f // m/s^2, bounds the response to an estimate jump
#define H3C_PITCH_MARGIN 1.0f    // deg of opposite collective kept in reserve
static void pathBrakeStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,float along) {
    const float dt=i->dt,*d=s->path;
    // Decel target fades with speed: this alone raises and then levels the nose.
    float want=fminf(c->brakingAccel,fmaxf(c->brakingMin,along/c->brakingTime));
    s->accelLimit=c->brakingAccel;s->trajectoryJerk=c->jerk;s->trajectoryDecel=true;s->trajectorySplit=false;
    // Flare inflow is using up opposite collective: ease the tilt instead.
    const bool guard=s->pathStarted && (s->sign>0?s->pitch<=c->pitchMin+H3C_PITCH_MARGIN:s->pitch>=c->pitchMax-H3C_PITCH_MARGIN);
    if(guard) {want=0;s->limitFlags|=H3C_LIMIT_ALIGNMENT;}
    s->brakeAccel+=clamp(want-s->brakeAccel,-c->jerk*dt,c->jerk*dt);
    // Fully eased and still short of collective: after 0.5 s, let BRAKE recover.
    if(guard && s->brakeAccel<=0) s->pathStall+=dt; else s->pathStall=0;
    // Deviation across the path only; existing position/velocity gains.
    float ep[3],ev[3],pTerm[3],dTerm[3],fix[3],drag[3],travelled=0;
    for(unsigned j=0;j<3;j++) travelled+=(i->p[j]-s->pathOrigin[j])*d[j];
    for(unsigned j=0;j<3;j++) {
        s->refPosition[j]=s->pathOrigin[j]+travelled*d[j];
        s->vref[j]=along*d[j];
        ep[j]=s->refPosition[j]-i->p[j];ev[j]=s->vref[j]-i->v[j];
    }
    memcpy(s->target,s->refPosition,sizeof(s->target));
    gainVector(i,ep,c->kpRadial,c->kpAxial,pTerm);
    gainVector(i,ev,c->kdRadial,c->kdAxial,dTerm);
    for(unsigned j=0;j<3;j++) fix[j]=pTerm[j]+dTerm[j];
    const float leak=dot3(fix,d);
    for(unsigned j=0;j<3;j++) fix[j]-=leak*d[j];
    limit3(fix,H3C_PATH_CORRECTION);
    // rotor = braking target + gravity support - drag force
    dragCompensation(c,i,drag);
    // Climbing: gravity and drag already slow the climb. Keep at least 0.3 g of
    // upward rotor force, or the rotor target would swing through the horizon.
    if(d[2]>0) {
        const float most=fmaxf(0,0.7f*H3C_G+drag[2]+fix[2])/d[2];
        if(s->brakeAccel>most) {s->brakeAccel=most;s->limitFlags|=H3C_LIMIT_UP_THRUST;}
    }
    for(unsigned j=0;j<3;j++) s->feedforward[j]=s->targetAccel[j]=-s->brakeAccel*d[j];
    for(unsigned j=0;j<3;j++) {s->accel[j]=s->targetAccel[j]+fix[j];s->thrust[j]=s->accel[j]+drag[j];}
    s->thrust[2]+=H3C_G;
    float body[3];chooseAxis(s,c,i,body);
    attitudeRate(s,c,body,dt);
    // Collective supports the component across the path at the present attitude;
    // the remainder of that thrust is braking. It does not chase lagging tilt.
    const float shaft[3]={i->r[0][2],i->r[1][2],i->r[2][2]};
    float across[3];const float fd=dot3(s->thrust,d);
    for(unsigned j=0;j<3;j++) across[j]=s->thrust[j]-fd*d[j];
    const float need=norm(across);
    const float facing=need>1e-4f?s->sign*dot3(across,shaft)/need:1;
    // When the rotor can hardly act across the path (steep path or bank), use
    // the useful projection of the whole force instead. Equal once aligned.
    const float hold=clamp((facing-0.3f)*2.5f,0,1), project=fmaxf(0,s->sign*dot3(s->thrust,shaft));
    const float thrust=s->sign*(hold*need/fmaxf(0.3f,facing)+(1-hold)*project);
    updateRpm(s,i);
    s->airflowPitch=airflowPitch(c,s,i,dot3(i->v,shaft));
    const float ff=s->hover*thrust/(H3C_G*s->rpmScale)+s->airflowPitch;
    // The accelerometer feels drag as well as thrust, so compare total force.
    const float measured=dot3(i->a,shaft)+H3C_G*shaft[2];
    const float error=(thrust-dot3(drag,shaft)-measured)/H3C_G;
    if(!s->pathStarted) {s->trim=i->pitch-ff;s->pathStarted=true;} // begin at the pilot's collective
    else {
        const float step=c->trimGain*44.0f*error*dt, pitch=ff+s->trim;
        if(!((pitch>=c->pitchMax&&step>0)||(pitch<=c->pitchMin&&step<0))) s->trim+=step;
    }
    const float requested=ff+s->trim+(s->elapsed>dt*1.5f?c->trimGain*2.0f*error:0);
    s->pitch=clamp(requested,c->pitchMin,c->pitchMax);
    if(s->pitch!=requested) s->limitFlags|=H3C_LIMIT_COLLECTIVE;
    s->thrustSign=thrust>0?1:thrust<0?-1:0;
    s->authority=1;s->saturated=s->limitFlags&(H3C_LIMIT_COLLECTIVE|H3C_LIMIT_TILT|H3C_LIMIT_ALIGNMENT);
    memset(s->integral,0,sizeof(s->integral));
}
static bool finishStep(h3cState_t *s) {
    s->valid=finiteVec(s->refPosition)&&finiteVec(s->vref)&&finiteVec(s->targetAccel)&&finiteVec(s->integral)&&finiteVec(s->accel)&&finiteVec(s->thrust)&&gpsHoldImuFinite(s->rate[0])&&
        gpsHoldImuFinite(s->rate[1])&&gpsHoldImuFinite(s->pitch)&&gpsHoldImuFinite(s->trim);
    if(!s->valid) h3cReset(s);
    return s->valid;
}
bool h3cStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i) {
    if(!i->request||!configOK(c)||!inputOK(i)) { h3cReset(s); return false; }
    const float dt=i->dt;
    if(s->mode==H3C_OFF) {
        s->sign=c->uprightOnly||i->r[2][2]>=-1e-6f?1:-1;
        s->rpmReference=i->rpm;
        memcpy(s->refPosition,i->p,sizeof(s->refPosition));
        s->hover=c->hoverPitch;
        s->neutralPitch=s->hover*s->sign;
        s->engagePitch=i->pitch;
        memcpy(s->vref,i->v,sizeof(s->vref));
        if(c->verticalOnly) s->vref[0]=s->vref[1]=0;
        s->mode=pathEligible(s,c,i)?H3C_ALIGN:H3C_BRAKE;
        if(s->mode==H3C_ALIGN) {
            const float speed=norm(i->v);
            for(unsigned j=0;j<3;j++) s->path[j]=i->v[j]/speed;
            memcpy(s->pathOrigin,i->p,sizeof(s->pathOrigin));
        }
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
    // Stick held at engagement is not a slew command: wait until it is centered once.
    if(hypotf(i->cyclic[0],i->cyclic[1])<=c->deadbandXY) s->cyclicReady=true;
    if(!s->cyclicReady) pilotV[0]=pilotV[1]=0;
    if(s->mode!=H3C_ALIGN) {
        if(!s->neutralReady && fabsf(i->pitch-s->neutralPitch)<=c->deadbandZ) s->neutralReady=true;
        if(!s->neutralReady) pilotV[2]=0;
    }
    if(i->waypointHold) memset(pilotV,0,sizeof(pilotV));
    if(s->mode==H3C_ALIGN) {
        const float along=dot3(i->v,s->path);
        // Sticks are ignored while aligning; switch and outer-travel override still release.
        if(along>c->exitSpeed && s->pathStall<0.5f && !i->floorRecovery && s->sign*i->r[2][2]>0) {
            pathBrakeStep(s,c,i,along);
            return finishStep(s);
        }
        // Hand over from where the helicopter is, with the decel still applied.
        s->mode=H3C_BRAKE;s->settled=0;
        memcpy(s->refPosition,i->p,sizeof(s->refPosition));
        memcpy(s->vref,i->v,sizeof(s->vref));
        memset(pilotV,0,sizeof(pilotV));s->pathEnded=s->pathStarted;
    }
    float goal[3]={0};
    const bool waypoint=waypointGoal(s,c,i,goal);
    const bool commanded=(waypoint ? norm(goal)>1e-5f : norm(pilotV)>1e-5f);
    if(commanded) {
        s->initialSlew=true;
        s->mode=H3C_SLEW;
        if(!waypoint) memcpy(goal,pilotV,sizeof(goal));
    } else if((norm(s->vref)>1e-6f || norm(s->targetAccel)>1e-6f || !s->established)) s->mode=H3C_BRAKE;
    else s->mode=H3C_HOLD;
    if(c->verticalOnly) goal[0]=goal[1]=0;
    referenceStep(s,c,i,goal);
    if(commanded && !waypoint) adaptReference(s,c,i,pilotV);
    memcpy(s->target,s->refPosition,sizeof(s->target));
    float ep[3],ev[3],pTerm[3],dTerm[3],iRate[3],candidateI[3],raw[3];
    for(unsigned j=0;j<3;j++) {
        ep[j]=s->refPosition[j]-i->p[j];ev[j]=s->vref[j]-i->v[j];
        s->feedforward[j]=c->accelFF*s->targetAccel[j];
    }
    gainVector(i,ep,c->kpRadial,c->kpAxial,pTerm);
    gainVector(i,ev,c->kdRadial,c->kdAxial,dTerm);
    gainVector(i,ep,c->kiRadial,c->kiAxial,iRate);
    for(unsigned j=0;j<3;j++) {
        candidateI[j]=s->integral[j]+iRate[j]*dt;
        raw[j]=pTerm[j]+dTerm[j]+s->integral[j]+s->feedforward[j];
    }
    if(c->verticalOnly) raw[0]=raw[1]=candidateI[0]=candidateI[1]=0;
    bool saturated=false;
    memcpy(s->accel,raw,sizeof(raw));
    memcpy(s->thrust,raw,sizeof(raw)); s->thrust[2]+=H3C_G;
    float drag[3];
    dragCompensation(c,i,drag);
    for(unsigned e=c->verticalOnly?2:0;e<3;e++) s->thrust[e]+=drag[e];
    // Gravity and drag arrest a climb; do not request downward earth thrust.
    if(!s->established && !s->initialSlew && i->v[2]>0 && s->thrust[2]<0) {
        s->thrust[2]=0;s->limitFlags|=H3C_LIMIT_UP_THRUST;
        if(candidateI[2]<s->integral[2]) candidateI[2]=s->integral[2];
    }
    const float thrust=norm(s->thrust);
    if(!gpsHoldImuFinite(thrust)) {h3cReset(s);return false;}
    float body[3];chooseAxis(s,c,i,body);
    s->authority=1;
    attitudeRate(s,c,body,dt);
    // Project requested acceleration on measured rotor normal, independent
    // of the latched orientation. Airflow feedforward uses planned velocity.
    float projected=0, axial=0;
    for(unsigned j=0;j<3;j++){projected+=s->thrust[j]*i->r[j][2];axial+=s->vref[j]*i->r[j][2];}
    if(c->verticalOnly) projected=s->thrust[2]*s->sign/fmaxf(0.2f,s->sign*i->r[2][2]);
    updateRpm(s,i);
    s->airflowPitch=airflowPitch(c,s,i,axial);
    s->thrustSign=projected>0?1:projected<0?-1:0;
    const float modelPitch=s->hover*projected/(H3C_G*s->rpmScale)+s->airflowPitch;
    // Carry the last ALIGN collective across the handover, then fade it while
    // the normal feedback takes over.
    if(s->pathEnded) {s->trim=s->pitch-modelPitch;s->pathEnded=false;}
    else if(s->trim!=0) {s->trim*=1-fminf(1,dt);if(fabsf(s->trim)<0.01f) s->trim=0;}
    const float requestedPitch=modelPitch+s->trim;
    const float achievable=clamp(requestedPitch,c->pitchMin,c->pitchMax);
    if(achievable!=requestedPitch) s->limitFlags|=H3C_LIMIT_COLLECTIVE;
    saturated=achievable!=requestedPitch||(s->limitFlags&(H3C_LIMIT_TILT|H3C_LIMIT_UP_THRUST));
    s->pitch=achievable;
    // Blend only within the aligned sector; do not retain a wrong-sign pilot
    // collective during an unusual-attitude engagement.
    if(thrust>=0.01f && s->alignment<=c->alignFull && s->elapsed<c->blend && !s->pathStarted && s->engagePitch*s->thrustSign>=0) {
        const float f=clamp(s->elapsed/fmaxf(c->blend,dt),0,1);
        s->pitch=clamp(s->engagePitch+(s->pitch-s->engagePitch)*f,c->pitchMin,c->pitchMax);
        s->limitFlags|=H3C_LIMIT_BLEND;
        saturated=true;
    }
    // Physical thrust clipping: remove only the integral increment that
    // pushes farther along the saturated force vector. Permit orthogonal
    // and unwinding corrections. Engagement blend retains existing gating.
    if(!(s->limitFlags&H3C_LIMIT_BLEND)) {
        if(s->limitFlags&H3C_LIMIT_COLLECTIVE) {
            const float shaft[3]={i->r[0][2],i->r[1][2],i->r[2][2]};
            float component=0;
            for(unsigned j=0;j<3;j++) component+=(candidateI[j]-s->integral[j])*shaft[j];
            if(component*(requestedPitch-achievable)>0)
                for(unsigned j=0;j<3;j++) candidateI[j]-=component*shaft[j];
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
        if(c->verticalOnly) candidateI[0]=candidateI[1]=0;
        limit3(candidateI,c->integralMax);
        memcpy(s->integral,candidateI,sizeof(candidateI));
    }
    s->saturated=saturated;
    if(s->mode==H3C_BRAKE && !s->established) {
        const float speed=c->verticalOnly?fabsf(i->v[2]):norm(i->v);
        if(speed<c->exitSpeed&&norm(s->vref)<1e-6f&&norm(s->targetAccel)<1e-6f&&s->alignment<=c->alignFull) s->settled+=dt;
        else s->settled=0;
        if(s->settled>=c->settle) {
            s->established=true;
            if(norm(s->vref)<1e-6f && norm(s->targetAccel)<1e-6f) s->mode=H3C_HOLD;
        }
    }
    return finishStep(s);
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
#include "pg/gps_box.h"
#include "pg/mixer.h"
#include "common/axis.h"
#include "sensors/gyro.h"

static h3cState_t controller;
static gpsHoldConfig_t applied;
static bool configured, ready, haveTick;
static bool overrideLatched, waypointOwner, waypointReady, waypointOverride;
typedef enum { WP_INVALID, WP_OFF, WP_ARM, WP_GO } waypointSwitch_e;
typedef enum { WP_CAPTURE, WP_PENDING, WP_ACKED, WP_YAW_ALIGN, WP_MOVING, WP_ARRIVED } waypointPhase_e;
static waypointPhase_e waypointPhase;
static h3cWaypointYaw_t waypointYaw;
static uint32_t waypointId;
static int32_t waypointWire[3];
static float waypointTarget[3];
static uint32_t lastTick, outputStamp;
static int16_t gpsHoldTelemetryState;
static boxMode_t box;
static bool boxInitialized,boxOwner,homeWasArmed,homeWindow;
static uint32_t homeArmStamp;
static gpsBoxConfig_t boxApplied;
static holdAuxState_e boxSwitch(void) {
    if(!boxApplied.aux_channel) return HOLD_AUX_OFF;
    return holdAuxState(boxApplied.aux_channel,boxApplied.aux_min_us,boxApplied.aux_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,
        rxIsReceivingSignal()&&rxAreFlightChannelsValid());
}
static bool boxConfigOK(void) {
    const gpsBoxConfig_t *c=gpsBoxConfig();
    return c->aux_channel<=MAX_AUX_CHANNEL_COUNT && c->aux_min_us>=900 && c->aux_max_us<=2100 &&
        c->aux_min_us<c->aux_max_us && boxDimensionsValid(c->dims);
}
static void boxSync(void) {
    if(!boxInitialized) {boxInit(&box,gpsBoxConfig()->dims);boxInitialized=true;}
    if(!ARMING_FLAG(ARMED)) {
        const gpsBoxConfig_t *c=gpsBoxConfig();
        if(boxConfigOK()) {boxSetDimensions(&box,c->dims,false);boxApplied=*c;}
        else box.dirty=true;
    }
}
bool gpsBoxAck(boxDimensions_t dims) {
    boxSync();return boxConfigOK()&&boxAcknowledgeData(&box,dims,ARMING_FLAG(ARMED),box.refValid);
}
void gpsBoxResetReference(void) {if(boxInitialized && box.refValid)boxInvalidateReference(&box);}
static bool fullEstimate(timeUs_t now) {
    const unsigned flags=H3_IMU|H3_Z|H3_XY|H3_MAG|H3_GPS;
    return (gpsHoldEstimateFlags(now)&flags)==flags;
}
uint8_t gpsBoxStatus(timeUs_t now) {
    if(!boxInitialized)return 8;
    uint8_t status=boxStatus(&box);
    if(!ARMING_FLAG(ARMED)|| (homeWindow&&(uint32_t)(now-homeArmStamp)<5000000U&&getHeadSpeedf()<500))status|=32;
    return status;
}
int16_t gpsBoxAltitude(timeUs_t now) {
    gpsHoldState_t e;float p[3];
    if(!fullEstimate(now)||!gpsHoldGetEstimate(now,&e)||!boxLocalPosition(&box,e.p,p))return -32768;
    return (int16_t)lrintf(clamp(p[2]*10,-32767,32767));
}
bool gpsBoxHome(timeUs_t now,int32_t *lat,int32_t *lon,uint16_t *heading) {
    if(!box.refValid || !(gpsBoxStatus(now)&32) || !gpsHoldOriginToLatLon(box.home,lat,lon))return false;
    int32_t h=lrintf(atan2f(box.sinHeading,box.cosHeading)/H3C_RAD*100);
    *heading=(uint16_t)((h+36000)%36000);return true;
}

bool gpsHoldFlightAuthority(void) { return configured ? applied.active==1 : gpsHoldConfig()->active==1; }
static holdAuxState_e switchState(void) {
    return holdAuxState(applied.aux_channel,applied.aux_min_us,applied.aux_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,
        rxIsReceivingSignal()&&rxAreFlightChannelsValid());
}
static bool emergencyOverride(void) {
    const float sticks[4]={getRcDeflection(FD_ROLL),getRcDeflection(FD_PITCH),
                           getRcDeflection(FD_YAW),getRcDeflection(FD_COLL)};
    return gpsHoldOverrideTriggered(&applied,sticks);
}
static waypointSwitch_e waypointSwitch(void) {
    if(!applied.waypoint_aux_channel)return WP_OFF;
    if(applied.waypoint_arm_min_us>=applied.waypoint_arm_max_us ||
       applied.waypoint_aux_min_us>=applied.waypoint_aux_max_us ||
       !(applied.waypoint_arm_max_us<applied.waypoint_aux_min_us || applied.waypoint_aux_max_us<applied.waypoint_arm_min_us))return WP_INVALID;
    const bool rxOK=rxIsReceivingSignal()&&rxAreFlightChannelsValid();
    const holdAuxState_e a=holdAuxState(applied.waypoint_aux_channel,applied.waypoint_arm_min_us,applied.waypoint_arm_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,rxOK);
    const holdAuxState_e g=holdAuxState(applied.waypoint_aux_channel,applied.waypoint_aux_min_us,applied.waypoint_aux_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,rxOK);
    if(a==HOLD_AUX_INVALID || g==HOLD_AUX_INVALID)return WP_INVALID;
    return a==HOLD_AUX_ON?WP_ARM:g==HOLD_AUX_ON?WP_GO:WP_OFF;
}
static bool waypointSelected(waypointSwitch_e ws) {return ws==WP_ARM || ws==WP_GO;}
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
static void invalidate(void) {
    if(boxOwner && box.recoveryRequested) {
        // Internal output/timing failure during automatic recovery: no silent reacquisition.
        box.cycleRequired=true;box.state=BOX_OFF;box.unavailable=true;box.recoveryRequested=false;
    }
    h3cReset(&controller); boxOwner=false; ready=false; haveTick=false;
    if(waypointOwner)waypointReady=false;
    waypointOwner=false;waypointPhase=WP_CAPTURE;gpsHoldTelemetryState=0;
    memset(&waypointYaw,0,sizeof(waypointYaw));
}
void gpsHoldControllerUpdate(timeUs_t now) {
    if(!ARMING_FLAG(ARMED)) {
        if(!configured || memcmp(&applied,gpsHoldConfig(),sizeof(applied))) {
            applied=*gpsHoldConfig(); configured=true; invalidate();
        }
    }
    if(!configured) return;
    boxSync();
    const bool armed=ARMING_FLAG(ARMED);
    if(armed&&!homeWasArmed){homeArmStamp=(uint32_t)now;homeWindow=true;}
    if(!armed || getHeadSpeedf()>=500 || (uint32_t)(now-homeArmStamp)>=5000000U)homeWindow=false;
    homeWasArmed=armed;
    const holdAuxState_e bs=boxSwitch(), hs=switchState();
    gpsHoldState_t be;
    const bool full=fullEstimate(now)&&gpsHoldGetEstimate(now,&be);
    boxInput_t bi={.armed=armed,.selected=bs==HOLD_AUX_ON,.switchValid=bs!=HOLD_AUX_INVALID,
        .regularHoldSelected=hs==HOLD_AUX_ON,.valid=full,.powered=powered(now),.noConflict=noConflict(),
        .flightAuthority=gpsHoldFlightAuthority() && boxConfigOK() && !applied.vertical_only};
    if(full) {
        memcpy(bi.p,be.p,sizeof(bi.p));
        // Conventional Box recovery retains its upright orientation and full-stop latch.
        bi.predictedFloorDistance=boxPredictFloorDistance(be.v[2],rMat[2][2],
            applied.braking_accel_max_x10*.1f,applied.max_angular_rate_x10*.1f,applied.max_angular_accel_x10*.1f);
    }
    bi.headingRad=atan2f(-rMat[1][0],rMat[0][0])+applied.declination_deg*H3C_RAD;
    boxUpdate(&box,&bi);

    if(applied.waypoint_bench_test) {
        // Bench-only preview: no automatic controller execution, even in GO.
        const waypointSwitch_e ws=waypointSwitch();
        const bool eligible=armed && full && noConflict() && gpsHoldFlightAuthority() &&
            !applied.vertical_only && hs!=HOLD_AUX_ON && bs!=HOLD_AUX_ON &&
            !memcmp(&applied,gpsHoldConfig(),sizeof(applied));
        if(!eligible || !waypointSelected(ws)) {
            invalidate();waypointReady=eligible && ws==WP_OFF;return;
        }
        if(!waypointReady)return;
        waypointOwner=true;
        if(waypointPhase==WP_CAPTURE) {
            const float f=applied.waypoint_forward_x10*.1f,r=applied.waypoint_right_x10*.1f,u=applied.waypoint_up_x10*.1f;
            if(f!=0 || r!=0 || u!=0) {
                const float co=cosf(bi.headingRad),sn=sinf(bi.headingRad);
                waypointTarget[0]=be.p[0]+f*co-r*sn;
                waypointTarget[1]=be.p[1]+f*sn+r*co;
                waypointTarget[2]=be.p[2]+u;
                if(gpsHoldOriginToLatLon(waypointTarget,&waypointWire[0],&waypointWire[1])) {
                    waypointWire[2]=(int32_t)lrintf(clamp(waypointTarget[2]*100,-2000000000.0f,2000000000.0f));
                    waypointId=(waypointId%2147483646U)+1U;
                    waypointPhase=WP_PENDING;
                }
            }
        }
        outputStamp=(uint32_t)now;return;
    }

    if(applied.braking_jerk_x10<10U) {invalidate();return;}
    if(ARMING_FLAG(ARMED) && memcmp(&applied,gpsHoldConfig(),sizeof(applied))) {invalidate();return;}
    const holdAuxState_e sw=hs;
    if(sw==HOLD_AUX_OFF) overrideLatched=false;
    if(sw==HOLD_AUX_ON && emergencyOverride()) overrideLatched=true;
    if(sw==HOLD_AUX_ON && overrideLatched) {invalidate();return;}
    const waypointSwitch_e ws=waypointSwitch();
    const bool eligible=noConflict() && estimateOK(now) && (!gpsHoldFlightAuthority() || powered(now));
    const bool wpEligible=eligible && full && gpsHoldFlightAuthority() && powered(now) && !applied.vertical_only;
    if(ws==WP_OFF){waypointOverride=false;waypointReady=wpEligible;}
    else if(waypointSelected(ws) && emergencyOverride()){waypointOverride=true;waypointReady=false;}
    else if(ws==WP_INVALID || !wpEligible)waypointReady=false;
    // Cross-mode arbitration deliberately deferred. Existing regular HOLD/BOX paths
    // remain unchanged; standalone waypoint is tested with their switches off.
    const bool wpRequested=waypointSelected(ws) && waypointReady && !waypointOverride && wpEligible &&
        sw!=HOLD_AUX_ON && bs!=HOLD_AUX_ON;
    const bool boxRequested=box.recoveryRequested&&hs!=HOLD_AUX_ON;
    if(waypointOwner && !wpRequested) {invalidate();if(ws==WP_OFF)waypointReady=wpEligible;}
    if(boxOwner!=boxRequested || waypointOwner!=wpRequested) {
        h3cReset(&controller);haveTick=false;boxOwner=boxRequested;waypointOwner=wpRequested;waypointPhase=WP_CAPTURE;
        memset(&waypointYaw,0,sizeof(waypointYaw));
    }
    if((sw!=HOLD_AUX_ON && !boxRequested && !wpRequested) || !eligible) {
        invalidate();
        if(sw==HOLD_AUX_OFF && eligible) ready=true;
        return;
    }
    if(sw==HOLD_AUX_OFF && eligible)ready=true;
    if(!ready && !boxRequested && !wpRequested) return;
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
        .trackingTolerance=applied.slew_tracking_tolerance_pct*.01f,
        .kpRadial=applied.radial_kp_x100*.01f,.kiRadial=applied.radial_ki_x100*.01f,.kdRadial=applied.radial_kd_x100*.01f,
        .kpAxial=applied.axial_kp_x100*.01f,.kiAxial=applied.axial_ki_x100*.01f,.kdAxial=applied.axial_kd_x100*.01f,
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
        .integralMax=applied.integral_accel_max_x10*.1f,.tiltLow=applied.tilt_low_deg,
        .tiltLowSpeed=applied.tilt_low_speed_x10*.1f,.tiltHighSpeed=applied.tilt_high_speed_x10*.1f,
        .airflowComp=applied.airflow_comp_pct*.01f,.rotorRadius=applied.rotor_radius_mm*.001f,
        .dragPct={applied.drag_x_pct,applied.drag_y_pct,applied.drag_z_pct},
        .alignMinSpeed=applied.min_brake_speed_x10*.1f,.alignMaxAngle=applied.max_entry_angle_deg,.trimGain=applied.thrust_trim_gain_pct*.01f,
        .uprightOnly=applied.upright_only,.verticalOnly=applied.vertical_only
    };
    if(boxRequested){c.uprightOnly=true;c.verticalOnly=false;c.maxXY=c.maxZ=c.minZ=0;}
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
    i.waypointHold=waypointOwner;
    i.floorRecovery=boxRequested && box.floorRecovery;
    i.waypointAbsolute=true;
    if(waypointOwner && ws==WP_ARM && (waypointPhase==WP_YAW_ALIGN || waypointPhase==WP_MOVING || waypointPhase==WP_ARRIVED)) {
        waypointPhase=WP_CAPTURE;
        controller.waypointActive=false;controller.waypointBraking=false;
        // Retain continuous reference velocity/acceleration; existing trajectory
        // decelerates to hover with the zero pilot reference.
    }
    memcpy(i.waypointOffset,waypointTarget,sizeof(waypointTarget));
    i.waypointSpeed=applied.waypoint_velocity_x10*.1f;
    i.waypointPositionTolerance=applied.waypoint_position_tolerance_cm*.01f;
    i.waypointVelocityTolerance=applied.waypoint_velocity_tolerance_x10*.1f;
    // Enter yaw alignment only after acknowledged target and GO. The existing
    // hover continues until the heading tolerance is satisfied; no trajectory
    // changes after translation begins. ARM, cancel, arrival and loss release yaw.
    if(waypointOwner && applied.waypoint_auto_yaw && wpRequested && ws==WP_GO && waypointPhase==WP_ACKED)
        waypointPhase=WP_YAW_ALIGN;
    const bool yawRequested=waypointOwner && applied.waypoint_auto_yaw && ws==WP_GO &&
        (waypointPhase==WP_YAW_ALIGN || waypointPhase==WP_MOVING);
    const bool yawUpright=controller.sign>0 && i.r[2][2]>0 &&
        hypotf(i.r[0][0],i.r[1][0])>1e-3f;
    const bool yawSettled=controller.established && controller.mode==H3C_HOLD &&
        norm(i.v)<=i.waypointVelocityTolerance;
    const bool yawAligned=h3cWaypointYawStep(&waypointYaw,&i,waypointTarget,yawRequested,
        yawUpright,yawSettled,applied.waypoint_forward_x10!=0 || applied.waypoint_right_x10!=0,
        applied.waypoint_yaw_p_x100*.01f,applied.waypoint_yaw_max_rate,applied.waypoint_heading_tolerance);
    i.waypointTrigger=waypointOwner && ws==WP_GO &&
        (waypointPhase==WP_ACKED || (waypointPhase==WP_YAW_ALIGN && yawAligned));
    i.waypointAllowed=waypointOwner && (waypointPhase==WP_MOVING || i.waypointTrigger);

    if(c.verticalOnly && (c.uprightOnly?rMat[2][2]:fabsf(rMat[2][2])) < cosf(c.alignFull*H3C_RAD)) {invalidate();return;}
    if(!h3cStep(&controller,&c,&i)) {invalidate();return;}
    if(waypointOwner) {
        if(i.waypointTrigger && controller.waypointActive)waypointPhase=WP_MOVING;
        else if(waypointPhase==WP_MOVING && !controller.waypointActive) {
            waypointPhase=WP_ARRIVED;
            memset(&waypointYaw,0,sizeof(waypointYaw));
        }
        if(waypointPhase==WP_CAPTURE && controller.mode==H3C_HOLD && controller.established &&
            norm(i.v)<=i.waypointVelocityTolerance && norm(controller.vref)<1e-6f && norm(controller.targetAccel)<1e-6f) {
            const float f=applied.waypoint_forward_x10*.1f,r=applied.waypoint_right_x10*.1f,u=applied.waypoint_up_x10*.1f;
            if(f!=0 || r!=0 || u!=0) {
                const float co=cosf(i.yaw),sn=sinf(i.yaw);
                waypointTarget[0]=i.p[0]+f*co-r*sn;
                waypointTarget[1]=i.p[1]+f*sn+r*co;
                waypointTarget[2]=i.p[2]+u;
                if(gpsHoldOriginToLatLon(waypointTarget,&waypointWire[0],&waypointWire[1])) {
                    waypointWire[2]=(int32_t)lrintf(clamp(waypointTarget[2]*100,-2000000000.0f,2000000000.0f));
                    waypointId=(waypointId%2147483646U)+1U;
                    waypointPhase=WP_PENDING;
                }
            }
        }
    }
    outputStamp=(uint32_t)now;
    // Diagnostic snapshot only: actual pilot collective vs adaptive neutral.
    const int16_t mode=waypointOwner && waypointPhase==WP_PENDING?7:
        waypointOwner && (waypointPhase==WP_ACKED || waypointPhase==WP_YAW_ALIGN)?6:h3cTelemetryMode(&controller);
    gpsHoldTelemetryState=fabsf(i.pitch-controller.neutralPitch)<=c.deadbandZ?mode:-mode;
}

static bool requestStillValid(timeUs_t now) {
    if(waypointOwner)return waypointSelected(waypointSwitch()) && !waypointOverride && !emergencyOverride() && fullEstimate(now);
    if(boxOwner)return boxSwitch()==HOLD_AUX_ON && switchState()!=HOLD_AUX_ON &&
        box.recoveryRequested && fullEstimate(now);
    return switchState()==HOLD_AUX_ON && !overrideLatched && !emergencyOverride();
}
int16_t gpsHoldTelemetryValue(timeUs_t now) {
    if(applied.waypoint_bench_test) {
        return configured && gpsHoldFlightAuthority() && ARMING_FLAG(ARMED) &&
            waypointOwner && (waypointPhase==WP_PENDING || waypointPhase==WP_ACKED) &&
            (uint32_t)now-outputStamp<=30000U && waypointSelected(waypointSwitch()) &&
            switchState()!=HOLD_AUX_ON && boxSwitch()!=HOLD_AUX_ON &&
            fullEstimate(now) && noConflict() ? (waypointPhase==WP_PENDING?7:6) : 0;
    }
    // Match output authority checks without calling outputAvailable(), which can invalidate the controller.
    if(!configured || !gpsHoldFlightAuthority() || !controller.valid ||
        (uint32_t)now-outputStamp>30000U || !requestStillValid(now) ||
        !powered(now) || !noConflict() || !estimateOK(now) ||
        (applied.vertical_only && (controller.sign*rMat[2][2])<cosf(applied.align_collective_start_deg*H3C_RAD))) return 0;
    if(waypointOwner && (waypointPhase==WP_PENDING || waypointPhase==WP_ACKED || waypointPhase==WP_YAW_ALIGN)) {
        const int16_t mode=waypointPhase==WP_PENDING?7:6;
        return gpsHoldTelemetryState<0?-mode:mode;
    }
    return gpsHoldTelemetryState;
}
bool gpsWaypointSyncRequired(timeUs_t now) {
    return waypointOwner && waypointPhase==WP_PENDING && gpsHoldTelemetryValue(now)!=0;
}
bool gpsWaypointSnapshot(timeUs_t now,uint32_t *id,int32_t out[3]) {
    if(!gpsWaypointSyncRequired(now))return false;
    *id=waypointId;memcpy(out,waypointWire,sizeof(waypointWire));return true;
}
bool gpsWaypointAck(timeUs_t now,uint32_t id,const int32_t data[3]) {
    if(!gpsWaypointSyncRequired(now) || id!=waypointId || memcmp(data,waypointWire,sizeof(waypointWire)))return false;
    waypointPhase=WP_ACKED;return true;
}
static bool outputAvailable(timeUs_t now) {
    if(applied.waypoint_bench_test || gpsHoldConfig()->waypoint_bench_test)return false;
    if(!gpsHoldFlightAuthority()||!configured||!controller.valid) return false;
    if(waypointOwner && emergencyOverride()) {waypointOverride=true;waypointReady=false;invalidate();return false;}
    if(!boxOwner && switchState()==HOLD_AUX_ON && emergencyOverride()) {
        overrideLatched=true;invalidate();return false;
    }
    if(!requestStillValid(now))return false;
    if((uint32_t)now-outputStamp>30000U ||
       !powered(now) || !noConflict() || !estimateOK(now) ||
       (applied.vertical_only && (controller.sign*rMat[2][2])<cosf(applied.align_collective_start_deg*H3C_RAD))) {invalidate();return false;}
    return true;
}
float gpsHoldApplyRate(timeUs_t now,unsigned axis,float manual) {
    if(!outputAvailable(now)||(applied.vertical_only&&!boxOwner)) return manual;
    if(axis==FD_ROLL) return controller.rate[0];
    if(axis==FD_PITCH) return controller.rate[1];
    if(axis==FD_YAW && waypointOwner && waypointYaw.active && rMat[2][2]>0 &&
       waypointSwitch()==WP_GO && (waypointPhase==WP_YAW_ALIGN || waypointPhase==WP_MOVING))
        return waypointYaw.rate;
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


