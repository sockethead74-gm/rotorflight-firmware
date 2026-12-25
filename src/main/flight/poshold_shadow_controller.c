/* GPL-3.0-or-later. Diagnostic controller port from RF shadow v0.2. */
#include "platform.h"
#if defined(USE_POSHOLD_SHADOW) && defined(USE_IMU_SHADOW) && defined(USE_ACC) && defined(USE_MAG) && defined(USE_GPS)
#include "flight/poshold_shadow_controller.h"
#include "flight/imu_shadow.h"
#include <math.h>
#include <string.h>

static float clamp(float x, float limit) { return fmaxf(-limit, fminf(limit, x)); }
static bool pair(const float x[2]) { return imuShadowFinite(x[0]) && imuShadowFinite(x[1]); }
void sh_reset(sh_state *s) { memset(s, 0, sizeof(*s)); }
static void predict(sh_history *h, const sh_history *prev)
{
    for (int j=0;j<2;j++) {
        h->k[j]=prev->k[j];
        kalmanUpdateAcceleration(&h->k[j],h->a[j],1500);
        kalmanPredict(&h->k[j],.01f);
    }
}
static bool healthy(const sh_history *h)
{
    for (int j=0;j<2;j++) {
        for (int i=0;i<3;i++) {
            if (!imuShadowFinite(h->k[j].x[i]) || h->k[j].P[i][i] < 0.0f) return false;
            for (int l=0;l<3;l++) if (!imuShadowFinite(h->k[j].P[i][l])) return false;
        }
    }
    return true;
}
bool sh_step(sh_state *s,uint32_t tick,const float a[2],bool imuValid,const sh_gps *gps)
{
    if (!imuValid || !pair(a) || (s->started && tick-s->now!=1) ||
        (gps && (!gps->valid || !pair(gps->p) || !pair(gps->v) ||
                 !imuShadowFinite(gps->velocityVariance) || gps->velocityVariance<=0.0f))) {
        sh_reset(s); return false;
    }
    if (!s->started) {
        if (!gps || tick-gps->tick>50) return false;
        sh_reset(s);
        s->started=s->haveGps=true;
        // Seed history at the measurement epoch, not at receipt. For the
        // unavailable pre-start IMU intervals assume zero acceleration.
        // Later delayed observations can now update the seeded history
        // instead of being discarded until their epoch reaches startup.
        s->now=tick; s->firstTick=gps->tick; s->lastGps=gps->tick;
        sh_history *h=&s->h[gps->tick%SH_HISTORY]; h->tick=gps->tick;
        for (int j=0;j<2;j++) kalmanInit(&h->k[j],gps->p[j],
            gps->v[j],0.0f,10000,10000,10000,1500);
        for (uint32_t i=1;i<=tick-gps->tick;i++) {
            uint32_t t=gps->tick+i;
            sh_history *next=&s->h[t%SH_HISTORY]; next->tick=t;
            if (t==tick) memcpy(next->a,a,sizeof(next->a));
            predict(next,h); h=next;
            if (!healthy(h)) { sh_reset(s); return false; }
        }
        if (!healthy(h)) { sh_reset(s); return false; }
        return true;
    }
    sh_history *h=&s->h[tick%SH_HISTORY];
    h->tick=tick; memcpy(h->a,a,sizeof(h->a)); predict(h,&s->h[s->now%SH_HISTORY]); s->now=tick;
    if (!healthy(h)) { sh_reset(s); return false; }
    if (gps && (int32_t)(gps->tick-s->lastGps)>0) {
        uint32_t age=tick-gps->tick;
        if (age>50) { sh_reset(s); return false; }
        sh_history *old=&s->h[gps->tick%SH_HISTORY];
        if (old->tick==gps->tick && (int32_t)(gps->tick-s->firstTick)>=0) {
            for (int j=0;j<2;j++) {
                kalmanUpdateVelocityToPosition(&old->k[j],gps->v[j],gps->velocityVariance);
                kalmanUpdatePosition(&old->k[j],gps->p[j],102400);
            }
            if (!healthy(old)) { sh_reset(s); return false; }
            for (uint32_t i=1;i<=age;i++) {
                uint32_t t=gps->tick+i;
                sh_history *replay=&s->h[t%SH_HISTORY];
                if (replay->tick!=t) { sh_reset(s); return false; }
                predict(replay,&s->h[(t-1)%SH_HISTORY]);
                if (!healthy(replay)) { sh_reset(s); return false; }
            }
            s->lastGps=gps->tick;
        }
    }
    if (tick-s->lastGps>50) { sh_reset(s); return false; }
    return true;
}
sh_output sh_control(sh_state *s,bool requested,bool headingValid,float heading)
{
    sh_output o={0};
    if (!requested || !headingValid || !imuShadowFinite(heading) || !s->started) {
        s->engaged=false; memset(s->integral,0,sizeof(s->integral)); return o;
    }
    sh_history *h=&s->h[s->now%SH_HISTORY];
    if (!s->engaged) {
        for (int j=0;j<2;j++) s->target[j]=h->k[j].x[0];
        s->engaged=true; return o;
    }
    float q[2],next[2];
    for (int j=0;j<2;j++) {
        float e=clamp(s->target[j]-h->k[j].x[0],2000),v=h->k[j].x[1];
        next[j]=clamp(s->integral[j]+e*.01f,2000);
        q[j]=e*.12f+next[j]*.0051f-v*.3f*(1+fabsf(v)*.0005f)+v*.01f-h->k[j].x[2]*.045f;
    }
    if (!pair(q)) { sh_reset(s); return o; }
    float mag=hypotf(q[0],q[1]);
    if (!imuShadowFinite(mag)) { sh_reset(s); return o; }
    if (mag<=15) memcpy(s->integral,next,sizeof(next));
    else { q[0]*=15/mag; q[1]*=15/mag; }
    float psi=heading*.01745329252f;
    o.north=q[0]; o.east=q[1];
    o.pitch=q[0]*cosf(psi)+q[1]*sinf(psi);
    o.roll=-q[0]*sinf(psi)+q[1]*cosf(psi);
    o.valid=true; return o;
}
#endif
