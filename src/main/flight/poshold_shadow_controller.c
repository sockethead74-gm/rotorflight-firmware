/* GPL-3.0-or-later.
 * Horizontal subset of Betaflight 2026.12.2 position_estimator.c
 * (gpsAccuracyR, GPS measurement hold, feedGPSMeasurements,
 * positionEstimatorUpdate) and autopilot_multirotor.c
 * (setBrakingMode, xyBrakingUpdate, xySettledHoldUpdate, positionControl).
 * See tools/poshold-v04/V07-BENCH.md for port differences.
 * RF diagnostic only; no actuator path.
 */
#include "platform.h"
#if defined(USE_POSHOLD_SHADOW) && defined(USE_IMU_SHADOW) && defined(USE_ACC) && defined(USE_MAG) && defined(USE_GPS)
#include "flight/poshold_shadow_controller.h"
#include "flight/imu_shadow.h"
#include <math.h>
#include <string.h>

static float clamp(float x, float limit) { return fmaxf(-limit, fminf(limit, x)); }
static bool pair(const float x[2]) { return imuShadowFinite(x[0]) && imuShadowFinite(x[1]); }
void sh_reset(sh_state *s) { memset(s, 0, sizeof(*s)); }

// Betaflight gain scaling; calculate once, outside the estimator reset state.
bool sh_make_gains(const sh_tuning_t *t,sh_gains_t *g)
{
    if (t->p>200 || t->i>200 || t->d>200 || t->a>200 || t->maxAngle<5 || t->maxAngle>50 ||
        t->brakeMaxAngle<5 || t->brakeMaxAngle>50 || t->brakeExitSpeed<5 || t->brakeExitSpeed>100 ||
        t->slewMaxSpeed<50 || t->slewMaxSpeed>2000 || t->slewDeadband>25)
        return false;
    *g=(sh_gains_t){
        .kp=t->p*.004f, .ki=t->i*.00017f, .kd=t->d*.01f,
        .ka=t->a*.0015f, .maxAngle=t->maxAngle, .brakeMaxAngle=t->brakeMaxAngle,
        .brakeExitSpeed=t->brakeExitSpeed, .slewMaxSpeed=t->slewMaxSpeed, .slewDeadband=t->slewDeadband*.01f
    };
    // Preserve the upstream default drag coefficient (50), bounded to
    // half of D like Betaflight, including when D is zero.
    g->drag=fminf(50*.0002f,.5f*g->kd);
    return true;
}

// Betaflight gpsAccuracyR: accuracy-scaled, bounded measurement noise.
float sh_gps_accuracy_r(uint32_t accuracyMm,float accuracyDenom,float baseR,float maxR)
{
    const float scale=fminf(maxR/baseR,fmaxf(1.0f,(float)accuracyMm/accuracyDenom));
    return baseR*scale;
}
static bool healthy(const sh_state *s)
{
    for (int j=0;j<2;j++) {
        for (int i=0;i<3;i++) {
            if (!imuShadowFinite(s->k[j].x[i]) || s->k[j].P[i][i]<0.0f) return false;
            for (int l=0;l<3;l++) if (!imuShadowFinite(s->k[j].P[i][l])) return false;
        }
    }
    return true;
}

bool sh_step(sh_state *s,uint32_t tick,const float a[2],bool imuValid,const sh_gps *gps)
{
    if (!imuValid || !pair(a) || (s->started && tick-s->now!=1) ||
        (gps && (!gps->valid || gps->tick!=tick || !pair(gps->p) || !pair(gps->v) ||
                 !imuShadowFinite(gps->positionVariance) || gps->positionVariance<=0.0f ||
                 !imuShadowFinite(gps->velocityVariance) || gps->velocityVariance<=0.0f ||
                 gps->holdTicks<1 || gps->holdTicks>50))) {
        sh_reset(s); return false;
    }
    if (!s->started) {
        if (!gps) return false;
        sh_reset(s);
        for (int j=0;j<2;j++) kalmanInit(&s->k[j],0.0f,0.0f,0.0f,10000,10000,10000,1500);
        s->started=true;
    }
    s->now=tick;
    if (gps) { s->gps=*gps; s->lastGps=tick; }
    if (tick-s->lastGps>50) { sh_reset(s); return false; }
    // Betaflight positionEstimatorUpdate: acceleration update then predict.
    // In bench shadow mode only, allow actual IMU measurements while disarmed.
    for (int j=0;j<2;j++) {
        kalmanUpdateAcceleration(&s->k[j],a[j],1500);
        kalmanPredict(&s->k[j],.01f);
        // Betaflight feedGPSMeasurements: hold the most recent fix for
        // one measurement interval, then predict only until a fresh fix.
        if (tick-s->lastGps<s->gps.holdTicks) {
            kalmanUpdateVelocityToPosition(&s->k[j],s->gps.v[j],s->gps.velocityVariance);
            kalmanUpdatePosition(&s->k[j],s->gps.p[j],s->gps.positionVariance);
        }
    }
    if (!healthy(s)) { sh_reset(s); return false; }
    return true;
}
// Betaflight xyProcessTransitions / sticksSetTargetVelocity / positionControl.
// The RF adapter supplies smoothed normalized cyclic in forward/right order.
// Use the same D velocity-error feedback as upstream D + velocity feedforward;
// no separate acceleration feedforward gain or second velocity PID.
sh_output sh_control_stick(sh_state *s,bool requested,bool headingValid,float heading,const sh_gains_t *g,const float stick[2])
{
    sh_output o={0};
    if (!requested || !headingValid || !imuShadowFinite(heading) || !s->started || !pair(stick)) {
        s->engaged=s->braking=s->slewing=false;
        memset(s->integral,0,sizeof(s->integral));
        memset(s->virtualError,0,sizeof(s->virtualError));
        memset(s->targetVelocity,0,sizeof(s->targetVelocity));
        return o;
    }
    const float v[2]={s->k[0].x[1],s->k[1].x[1]};
    const float speed=hypotf(v[0],v[1]);
    const float stickMagnitude=hypotf(stick[0],stick[1]);
    if (!imuShadowFinite(speed) || !imuShadowFinite(stickMagnitude)) { sh_reset(s); return o; }
    const float psi=heading*.01745329252f, c=cosf(psi), sn=sinf(psi);
    const bool active=stickMagnitude>g->slewDeadband;
    if (!s->engaged) {
        for (int j=0;j<2;j++) s->target[j]=s->k[j].x[0];
        s->braking=!active && speed>g->brakeExitSpeed;
        s->engaged=true;
        // Preserve one-bin capture before publishing authority.
        if (!active) return o;
    }
    if (active) {
        if (!s->slewing) memset(s->virtualError,0,sizeof(s->virtualError));
        s->slewing=true; s->braking=false;
        const float scale=g->slewMaxSpeed*(fminf(stickMagnitude,1.0f)-g->slewDeadband)/
            ((1.0f-g->slewDeadband)*stickMagnitude);
        s->targetVelocity[0]=scale*(stick[0]*c-stick[1]*sn);
        s->targetVelocity[1]=scale*(stick[0]*sn+stick[1]*c);
    } else {
        if (s->slewing) { s->slewing=false; s->braking=true; }
        s->targetVelocity[0]=s->targetVelocity[1]=0;
    }
    const bool freeze=s->braking || s->slewing;
    if (freeze) {
        for (int j=0;j<2;j++) s->target[j]=s->k[j].x[0];
        // Capture the actual stopping point, not a timer or one-axis reversal.
        if (s->braking && speed<=g->brakeExitSpeed) s->braking=false;
    }
    const float limit=s->braking?g->brakeMaxAngle:g->maxAngle;
    float q[2],next[2],nextVirtual[2];
    for (int j=0;j<2;j++) {
        const float velocityError=s->targetVelocity[j]-v[j];
        nextVirtual[j]=s->slewing?clamp(s->virtualError[j]+velocityError*.01f,2000):0;
        const float e=s->slewing?nextVirtual[j]:clamp(s->target[j]-s->k[j].x[0],2000);
        next[j]=freeze?s->integral[j]:clamp(s->integral[j]+e*.01f,2000);
        q[j]=e*g->kp+next[j]*g->ki+velocityError*g->kd*(1+fabsf(v[j])*.0005f)+v[j]*g->drag-s->k[j].x[2]*g->ka;
    }
    if (!pair(q)) { sh_reset(s); return o; }
    const float mag=hypotf(q[0],q[1]);
    if (!imuShadowFinite(mag)) { sh_reset(s); return o; }
    if (mag<=limit) {
        memcpy(s->integral,next,sizeof(next));
        memcpy(s->virtualError,nextVirtual,sizeof(nextVirtual));
    } else {
        // Allow virtual distance error to unwind even under vector saturation.
        for (int j=0;j<2;j++)
            if (fabsf(nextVirtual[j])<fabsf(s->virtualError[j])) s->virtualError[j]=nextVirtual[j];
        q[0]*=limit/mag; q[1]*=limit/mag;
    }
    o.north=q[0]; o.east=q[1];
    o.pitch=q[0]*c+q[1]*sn;
    o.roll=-q[0]*sn+q[1]*c;
    o.valid=true; return o;
}
sh_output sh_control(sh_state *s,bool requested,bool headingValid,float heading,const sh_gains_t *g)
{
    const float zero[2]={0,0};
    return sh_control_stick(s,requested,headingValid,heading,g,zero);
}
#endif
