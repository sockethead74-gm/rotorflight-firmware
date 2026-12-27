// GPL-3.0-or-later. GPS Hold v0.5. No motor or governor commands.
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
        c->pitchMin,c->pitchMax,c->maxXY,c->maxZ,c->minZ,c->deadbandXY,c->deadbandZ};
    for(unsigned j=0;j<sizeof(values)/sizeof(values[0]);j++) if(!gpsHoldImuFinite(values[j])) return false;
    return c->kpPos>0&&c->kp>0&&c->ki>=0&&c->kd>=0&&c->kpZ>0&&c->kiZ>=0&&c->kdZ>=0&&c->brakingAccel>0&&c->slewAccel>0&&
        c->jerk>0 && c->brakingMin>=0 && c->brakingMin<=c->brakingAccel && c->brakingTime>0 && c->brakingAccel<=100.0f&&c->slewAccel<=100.0f&&c->rate>0&&c->angularAccel>0&&c->alignStart<=90&&
        c->alignFull>=0&&c->alignFull<c->alignStart&&c->exitSpeed>0&&c->settle>0&&c->blend>=0&&
        c->hoverPitch>0&&c->pitchMin<0&&c->pitchMax>0&&c->pitchMin<=-c->hoverPitch&&
        c->pitchMax>=c->hoverPitch&&c->maxXY>=0&&c->maxZ>=0&&c->minZ>=0&&c->minZ<=c->maxZ&&
        c->deadbandXY>=0&&c->deadbandXY<1&&c->deadbandZ>=0;
}
static float brakeLimit(const h3cConfig_t *c,const h3cInput_t *i) { return fminf(c->brakingAccel,fmaxf(c->brakingMin,norm(i->v)/c->brakingTime)); }
static bool inputOK(const h3cInput_t *i) {
    if (!i->valid || !finiteVec(i->p)||!finiteVec(i->v)||!finiteVec(i->a)||
        !gpsHoldImuFinite(i->yaw)||!gpsHoldImuFinite(i->pitch)||!gpsHoldImuFinite(i->dt)||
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
static void rotorAxisBody(const h3cInput_t *i,const float thrust[3],float sign,float body[3]) {
    const float len=norm(thrust);
    // At zero thrust the direction is undefined. Use the latched hover
    // orientation as the attitude reference while commanding zero collective.
    if(len<0.01f) {for(unsigned j=0;j<3;j++) body[j]=i->r[2][j]*sign;return;}
    for(unsigned j=0;j<3;j++) {
        body[j]=0;
        for(unsigned k=0;k<3;k++) body[j]+=i->r[k][j]*thrust[k]*sign/len;
    }
}
// The force F has two equivalent rotor-axis solutions: +F with positive
// collective, or -F with negative collective. Select the axis in the latched
// recovery hemisphere. A narrow near-horizontal hysteresis band holds the
// preceding polarity to prevent chatter at the ambiguous hemisphere boundary.
// At zero force, collective is zero and the latched hover axis is used.
static float thrustPolarity(const h3cState_t *s,const h3cInput_t *i,const float thrust[3],float len) {
    if(len<0.01f) return 0;
    const float up=thrust[2]/len;
    if(up>0.05f) return s->sign;
    if(up< -0.05f) return -s->sign;
    if(s->thrustSign!=0) return s->thrustSign;
    const float dot=(i->r[0][2]*thrust[0]+i->r[1][2]*thrust[1]+i->r[2][2]*thrust[2])/len;
    if(fabsf(dot)<0.001f) return up>=0?s->sign:-s->sign;
    return dot>0?1:-1;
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
// Shared reference planner: position-held groups produce velocity goals,
// velocity-commanded groups produce direct velocity goals. Initial capture
// remains one XYZ event; after capture each group can slew and recapture.
enum { H3C_XY_GROUP=1, H3C_Z_GROUP=2 };
static void referenceGoal(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,
                          const float pilotV[3],float goal[3]) {
    const bool xy= !c->verticalOnly && hypotf(pilotV[0],pilotV[1])>1e-5f;
    const bool z= fabsf(pilotV[2])>1e-5f;
    if(s->mode==H3C_ALIGN) return;
    if(!s->established) {
        if(xy||z) {s->mode=H3C_SLEW;s->settled=0;memcpy(goal,pilotV,3*sizeof(float));}
        else if(s->mode==H3C_SLEW) {s->mode=H3C_BRAKE;s->settled=0;}
        return;
    }
    for(unsigned group=0;group<2;group++) {
        if(group==0 && c->verticalOnly) continue;
        const unsigned first=group?2:0, end=group?3:2;
        const uint8_t bit=(uint8_t)(1U<<group);
        const bool commanded=group?z:xy;
        if(commanded) {
            s->slewPending|=bit;s->slewSettled[group]=0;
            for(unsigned j=first;j<end;j++) goal[j]=pilotV[j];
        } else {
            if(s->slewPending&bit) {
                const float speed=group?fabsf(i->v[2]):hypotf(i->v[0],i->v[1]);
                const float refSpeed=group?fabsf(s->vref[2]):hypotf(s->vref[0],s->vref[1]);
                if(speed<c->exitSpeed && refSpeed<c->exitSpeed && s->alignment<=c->alignFull)
                    s->slewSettled[group]+=i->dt;
                else s->slewSettled[group]=0;
                if(s->slewSettled[group]>=c->settle) {
                    for(unsigned j=first;j<end;j++) s->target[j]=i->p[j];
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
static void referenceStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i,
                          const float goal[3]) {
    const float dt=i->dt, jerk=c->jerk;
    float dv[3],desired[3]={0},da[3];
    for(unsigned j=0;j<3;j++) dv[j]=goal[j]-s->vref[j];
    const float distance=norm(dv);
    const float aLimit=(s->established||s->mode==H3C_SLEW)?c->slewAccel:brakeLimit(c,i);
    s->accelLimit=aLimit;
    if(distance>1e-7f) {
        const float amag=fminf(aLimit,fminf(sqrtf(2*jerk*distance),distance/dt));
        if(amag<distance/dt) s->limitFlags|=H3C_LIMIT_TARGET;
        for(unsigned j=0;j<3;j++) desired[j]=dv[j]*amag/distance;
    }
    for(unsigned j=0;j<3;j++) da[j]=desired[j]-s->targetAccel[j];
    if(limit3(da,jerk*dt)) s->limitFlags|=H3C_LIMIT_TARGET;
    for(unsigned j=0;j<3;j++) {
        const float old=s->targetAccel[j];
        s->targetAccel[j]+=da[j];
        s->vref[j]+=(old+s->targetAccel[j])*0.5f*dt;
    }
}
bool h3cStep(h3cState_t *s,const h3cConfig_t *c,const h3cInput_t *i) {
    if(!i->request||!configOK(c)||!inputOK(i)) { h3cReset(s); return false; }
    const float dt=i->dt;
    if(s->mode==H3C_OFF) {
        float brake[3]; memcpy(brake,i->v,sizeof(brake)); for(unsigned j=0;j<3;j++) brake[j]=-brake[j]/dt; if(c->verticalOnly) brake[0]=brake[1]=0; limit3(brake,brakeLimit(c,i)); brake[2]+=H3C_G;
        // Compare the shaft to the upright candidate, not the signed force.
        // A downward braking force must not choose inverted recovery by itself.
        const float uprightPolarity=brake[2]<0?-1:1;
        float body[3]; rotorAxisBody(i,brake,norm(brake)<0.01f?1:uprightPolarity,body);
        s->sign=c->uprightOnly||body[2]>=-0.001f?1:-1;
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
    // Use the same continuous reference acceleration across all phases.
    const float *ff=s->targetAccel;
    float error[3], candidateI[3], raw[3];
    for(unsigned j=0;j<3;j++) {
        error[j]=s->vref[j]-i->v[j];
        candidateI[j]=s->integral[j]+(j==2?c->kiZ:c->ki)*error[j]*dt;
    }
    for(unsigned j=0;j<3;j++) raw[j]=(j==2?c->kpZ:c->kp)*error[j]+s->integral[j]-(j==2?c->kdZ:c->kd)*i->a[j]+ff[j];
    if(c->verticalOnly) raw[0]=raw[1]=candidateI[0]=candidateI[1]=0;
    bool saturated=false;
    memcpy(s->accel,raw,sizeof(raw));
    memcpy(s->thrust,raw,sizeof(raw)); s->thrust[2]+=H3C_G;
    const float thrust=norm(s->thrust);
    if(!gpsHoldImuFinite(thrust)) {h3cReset(s);return false;}
    s->thrustSign=thrustPolarity(s,i,s->thrust,thrust);
    const float axisSign=s->thrustSign!=0?s->thrustSign:s->sign;
    float body[3]; rotorAxisBody(i,s->thrust,axisSign,body);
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
    // Symmetric linear thrust model: one hover magnitude for both signs.
    float requestedPitch=s->thrustSign*s->hover*thrust/H3C_G;
    if(c->verticalOnly) {
        // Explicit vertical-only mode leaves cyclic to pilot; compensate only
        // within the allowed alignment region (no division near sideways).
        requestedPitch/=fmaxf(0.2f,body[2]);
    }
    const float achievable=clamp(requestedPitch,c->pitchMin,c->pitchMax);
    if(achievable!=requestedPitch) s->limitFlags|=H3C_LIMIT_COLLECTIVE;
    if(s->authority<0.999f) s->limitFlags|=H3C_LIMIT_ALIGNMENT;
    saturated=achievable!=requestedPitch||s->authority<0.999f;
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
        memcpy(s->integral,candidateI,sizeof(candidateI));
    }
    s->saturated=saturated;
    if(s->mode==H3C_BRAKE && !s->established) {
        const float speed=c->verticalOnly?fabsf(i->v[2]):norm(i->v);
        if(speed<c->exitSpeed&&norm(s->vref)<c->exitSpeed&&s->alignment<=c->alignFull) s->settled+=dt;
        else s->settled=0;
        if(s->settled>=c->settle) {
            memcpy(s->target,i->p,sizeof(s->target));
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
        .brakingAccel=applied.braking_accel_max,.brakingMin=applied.braking_accel_min,.brakingTime=applied.braking_time_ms*.001f,.slewAccel=applied.slew_accel,.jerk=applied.jerk,
        .rate=applied.max_angular_rate,.angularAccel=applied.max_angular_accel,
        .alignStart=applied.align_collective_start_deg,.alignFull=applied.align_collective_full_deg,
        .exitSpeed=applied.brake_exit_velocity_x_10*.1f,.settle=applied.settle_ms*.001f,
        .blend=applied.engage_ms*.001f,
        .hoverPitch=applied.hover_pitch_x_10*.1f,
        // Use the full configured collective travel; the mixer still enforces its limits.
        .pitchMin=lo,.pitchMax=hi,
        .maxXY=applied.max_horz_slew_velocity,.maxZ=applied.max_vert_slew_velocity,.minZ=applied.min_vert_slew_velocity_x_10*.1f,
        .deadbandXY=applied.cyclic_deadband_pct*.01f,.deadbandZ=applied.collective_deadband_x_10*.1f,
        .uprightOnly=applied.upright_only,.verticalOnly=applied.vertical_only
    };
    h3cInput_t i={.request=true,.valid=true,.dt=delta*.005f,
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
    out[28]=(int32_t)controller.limitFlags;
    out[29]=scaled(controller.neutralPitch);
    out[30]=scaled(controller.captureTime);
}
#endif

