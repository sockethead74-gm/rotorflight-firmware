// GPL-3.0-or-later. 3D Hold v0.1: NEU, SI, diagnostic only.
#include "platform.h"
#if defined(USE_3D_HOLD) || defined(HOLD3D_HOST_TEST)
#include "flight/position_estimator.h"
#include "flight/position_controller.h"
#include "flight/imu_shadow.h"
#include <math.h>
#include <string.h>

static bool fresh(uint32_t now, uint32_t then) { return now-then <= HOLD3D_FRESH_US; }
static bool finite3(const float a[3]) {
    return imuShadowFinite(a[0]) && imuShadowFinite(a[1]) && imuShadowFinite(a[2]);
}
void hold3dReset(hold3dState_t *s) { memset(s,0,sizeof(*s)); }
static bool healthyXY(const positionKalman_t *k) {
    if (!finite3(k->x)) return false;
    for (unsigned j=0;j<3;j++) if (!finite3(k->P[j]) || k->P[j][j]<0) return false;
    return true;
}
static bool healthyZ(const verticalEstimator_t *k) {
    if (!imuShadowFinite(k->z) || !imuShadowFinite(k->v) || !imuShadowFinite(k->bias)) return false;
    for (unsigned j=0;j<3;j++) if (!finite3(k->p[j]) || k->p[j][j]<=0) return false;
    return true;
}
// Same scalar Kalman correction as baro, with velocity observation H=[0,1,0].
// Reject innovations before changing state; covariance update in Joseph form.
static bool updateZ( verticalEstimator_t *s, unsigned axis, float measured, float r) {
    const float e=measured-(axis==0?s->z:s->v), variance=s->p[axis][axis]+r;
    if (!imuShadowFinite(e) || !imuShadowFinite(variance) || variance<=0 || e*e>16.0f*variance) return false;
    float c[3], k[3];
    for (unsigned j=0;j<3;j++) { c[j]=s->p[j][axis]; k[j]=c[j]/variance; }
    s->z+=k[0]*e; s->v+=k[1]*e; s->bias+=k[2]*e;
    for (unsigned i=0;i<3;i++) for (unsigned j=i;j<3;j++) {
        const float v=s->p[i][j]-k[i]*c[j]-c[i]*k[j]+k[i]*variance*k[j];
        s->p[i][j]=s->p[j][i]=v;
    }
    return healthyZ(s);
}
void hold3dStep(hold3dState_t *s, uint32_t now, const float a[3], bool imu, bool mag,
                const hold3dGps_t *g, const hold3dBaro_t *b, float driftTau) {
    s->flags=0;
    ++s->tick;
    if (!imu || !finite3(a)) { s->xyStarted=s->zStarted=false; s->haveGps=false; return; }
    s->flags=H3_IMU | (mag?H3_MAG:0);
    bool newGps=false;
    if (g && g->valid && fresh(now,g->epoch) && (!s->haveGps || g->sequence!=s->gps.sequence)) {
        s->gps=*g; s->haveGps=true; s->lastGps=now; newGps=true;
    }
    const bool gps=s->haveGps && fresh(now,s->gps.epoch);
    if (gps) s->flags|=H3_GPS;
    const bool baro=b && b->valid && fresh(now,b->stamp) && imuShadowFinite(b->altitude);
    const bool newBaro=baro && (!s->haveBaro || b->stamp!=s->lastBaro);
    if (baro) s->flags|=H3_BARO;
    if (mag && gps && s->gps.horizontal) {
        if (!s->xyStarted) {
            for (unsigned j=0;j<2;j++) kalmanInit(&s->xy[j],s->gps.p[j],s->gps.v[j],0,1,1,1,0.15f);
            s->xyStarted=true;
        }
        // Double discrete observation variance at twice the original update rate.
        for (unsigned j=0;j<2;j++) {
            kalmanUpdateAcceleration(&s->xy[j],a[j],0.30f);
            kalmanPredict(&s->xy[j],0.005f);
            // Hold the observation for its measured inter-fix period.
            if (now-s->lastGps<s->gps.intervalUs) {
                kalmanUpdateVelocityToPosition(&s->xy[j],s->gps.v[j],s->gps.rV*2);
                kalmanUpdatePosition(&s->xy[j],s->gps.p[j],s->gps.rP*2);
            }
            s->p[j]=kalmanGetPosition(&s->xy[j]); s->v[j]=kalmanGetVelocity(&s->xy[j]); s->a[j]=kalmanGetAcceleration(&s->xy[j]);
            if (!healthyXY(&s->xy[j])) s->xyStarted=false;
        }
        if (s->xyStarted) s->flags|=H3_XY;
    } else s->xyStarted=false;

    const bool gpsVel=gps && s->gps.velocity;
    const bool gpsAlt=gps && s->gps.altitude;
    if (!s->zStarted && (baro || gpsAlt)) {
        verticalEstimatorReset(&s->z,0);
        s->startedZ=now; s->zStarted=true;
        s->haveBaro=s->haveGpsOrigin=s->haveBaroAccepted=s->haveGpsZAccepted=s->haveGpsAltAccepted=false;
        s->drift=0;
        if (gpsVel) s->z.v=s->gps.v[2];
    }
    if (!s->zStarted) return;
    verticalEstimatorPredict(&s->z,a[2],0.005f);
    if (gpsAlt && !s->haveGpsOrigin) {
        s->gpsOrigin=s->gps.p[2]-s->z.z;
        s->haveGpsOrigin=true;
    }
    if (baro && !s->haveBaro) {
        s->baroOrigin=b->altitude-s->z.z; s->drift=0;
    }
    if (newGps && gpsVel && updateZ(&s->z,1,s->gps.v[2],s->gps.rVerticalV)) {
        s->acceptedGpsZ=now; s->haveGpsZAccepted=true;
    }
    // Slow drift correction only with good altitude and near-hover velocity.
    // Limit per-fix correction; do not couple transient GPS altitude directly into baro.
    if (newGps && gpsAlt && s->haveGpsOrigin) {
        const float relative=s->gps.p[2]-s->gpsOrigin;
        if (baro && driftTau>0 && fabsf(s->z.v)<0.5f) {
            const float error=relative-(b->altitude-s->baroOrigin+s->drift);
            if (fabsf(error)<10.0f) s->drift+=fmaxf(-0.02f,fminf(0.02f,error*((float)s->gps.intervalUs*1e-6f)/driftTau));
        } else if (!baro && updateZ(&s->z,0,relative,s->gps.rZ)) {
            s->acceptedGpsAlt=now; s->haveGpsAltAccepted=true;
        }
    }
    if (newBaro || (baro && !s->haveBaro)) {
        s->lastBaro=b->stamp; s->haveBaro=true;
        float innovation=0;
        if (verticalEstimatorUpdateBaro(&s->z,b->altitude-s->baroOrigin+s->drift,&innovation)) {
            s->acceptedBaro=b->stamp; s->haveBaroAccepted=true;
        }
    }
    if (!healthyZ(&s->z)) { s->zStarted=false; return; }
    s->p[2]=s->z.z; s->v[2]=s->z.v; s->a[2]=a[2]-s->z.bias;
    const bool zBaro=baro && s->haveBaroAccepted && fresh(now,s->acceptedBaro);
    const bool zVel=gpsVel && s->haveGpsZAccepted && fresh(now,s->acceptedGpsZ);
    const bool zAlt=gpsAlt && s->haveGpsAltAccepted && fresh(now,s->acceptedGpsAlt);
    if (zVel) s->flags|=H3_GPS_Z;
    if (now-s->startedZ>=1000000U && (zBaro || (zVel && zAlt))) {
        s->flags|=H3_Z; if (!zBaro) s->flags|=H3_DEGRADED_Z;
    }
    if (!baro && !gpsAlt && (!s->haveBaroAccepted || !fresh(now,s->acceptedBaro)) &&
        (!s->haveGpsAltAccepted || !fresh(now,s->acceptedGpsAlt))) s->zStarted=false;
}
#endif

#if defined(USE_3D_HOLD) && !defined(HOLD3D_HOST_TEST)
#include "fc/runtime_config.h"
#include "io/gps.h"
#include "pg/poshold_shadow.h"
#include "sensors/sensors.h"
#include "sensors/barometer.h"
#include "common/axis.h"

// Timestamped acceleration bins, independent of the legacy controller task.
#define H3_QUEUE 8U
typedef struct { uint32_t end; float a[3]; bool mag; } h3Bin_t;
static hold3dState_t state;
static h3Bin_t queue[H3_QUEUE];
static unsigned head,count;
static uint32_t lastImu,lastSeq,nextEnd,covered,lastBin;
static bool anchored,imuFault,magBin;
static float weighted[3];
static bool clockReady,originReady,seqReady;
static uint32_t gpsSeq,lastTow,lastReceipt,epoch;
static int32_t originLat,originLon;
static float mPerLat,mPerLon;
static hold3dGps_t observation;
static bool observationReady;
static hold3dBaro_t pressure, previousPressure;
static float rawUp,rawGpsUp;
static uint32_t gpsRejected;

void hold3dInit(void) {
    hold3dReset(&state);
    head=count=covered=0; anchored=false; imuFault=false;
    clockReady=originReady=seqReady=observationReady=false;
    pressure=previousPressure=(hold3dBaro_t){0}; gpsRejected=0; lastBin=0;
    memset(weighted,0,sizeof(weighted));
}
static void handleImuFault(void) {
    anchored=false; imuFault=true; count=head=covered=0;
    memset(weighted,0,sizeof(weighted));
}
void hold3dCapture(timeUs_t now, const imuShadowSample_t *s) {
    if (!imuShadowSampleFresh(s,(uint32_t)now) || !finite3(s->estimatedNeuCmss)) {
        handleImuFault(); return;
    }
    static int16_t cachedDeclination=32767;
    static float c=1, sn=0;
    const int16_t declination=posholdShadowConfig()->declination_deg;
    if (declination!=cachedDeclination) {
        const float dec=(float)declination*0.01745329251994329577f;
        c=cosf(dec); sn=sinf(dec); cachedDeclination=declination;
    }
    const float a[3]={
        (s->estimatedNeuCmss[0]*c-s->estimatedNeuCmss[1]*sn)*0.01f,
        (s->estimatedNeuCmss[0]*sn+s->estimatedNeuCmss[1]*c)*0.01f,
        s->estimatedNeuCmss[2]*0.01f
    };
    if (!finite3(a) || fabsf(a[0])>320 || fabsf(a[1])>320 || fabsf(a[2])>320) {
        handleImuFault(); return;
    }
    const bool mag=s->magCorrectionAvailable && imuShadowAgeOK((uint32_t)now,s->magUs,IMU_SHADOW_MAG_MAX_AGE_US);
    if (!anchored) {
        anchored=true; lastImu=s->attitudeUs; lastSeq=s->sequence;
        nextEnd=lastImu+HOLD3D_PERIOD_US; magBin=true; return;
    }
    uint32_t remaining=s->attitudeUs-lastImu,cursor=lastImu;
    if (s->sequence-lastSeq!=1 || remaining==0 || remaining>6000U) { handleImuFault(); return; }
    while (remaining) {
        const uint32_t until=nextEnd-cursor, part=remaining<until?remaining:until;
        if (!part || until>HOLD3D_PERIOD_US || covered+part>HOLD3D_PERIOD_US) { handleImuFault(); return; }
        for (unsigned j=0;j<3;j++) weighted[j]+=a[j]*(float)part;
        magBin=magBin && mag;
        covered+=part; cursor+=part; remaining-=part;
        if (cursor==nextEnd) {
            if (count==H3_QUEUE || covered!=HOLD3D_PERIOD_US) { handleImuFault(); return; }
            h3Bin_t *b=&queue[(head+count)%H3_QUEUE];
            b->end=cursor; b->mag=magBin;
            for (unsigned j=0;j<3;j++) b->a[j]=weighted[j]/(float)HOLD3D_PERIOD_US;
            ++count; nextEnd+=HOLD3D_PERIOD_US; covered=0; magBin=true;
            memset(weighted,0,sizeof(weighted));
        }
    }
    lastImu=s->attitudeUs; lastSeq=s->sequence;
}
static void readGps(uint32_t now) {
    gpsNativePvt_t g;
    if (!gpsGetNativePvt(&g)) { clockReady=false; observationReady=false; return; }
    if (seqReady && g.sequence==gpsSeq) return;
    gpsSeq=g.sequence; seqReady=true;
    if (g.iTOW>=604800000U || g.numSat<6 || !g.sAcc || g.sAcc>1000 ||
        g.lat < -900000000 || g.lat>900000000 || g.lon < -1800000000 || g.lon>1800000000 ||
        g.velN < -100000 || g.velN>100000 || g.velE < -100000 || g.velE>100000 ||
        g.velD < -100000 || g.velD>100000) { clockReady=false; observationReady=false; ++gpsRejected; return; }
    const uint32_t delay=(uint32_t)posholdShadowConfig()->gps_delay_ms*1000U;
    uint32_t mapped=g.receiptUs-delay, interval=100000U;
    if (clockReady) {
        const uint32_t delta=(g.iTOW+604800000U-lastTow)%604800000U;
        if (delta==0 || delta>604798000U) { ++gpsRejected; return; }
        if (delta<10 || delta>1000 || !imuShadowAgeOK(g.receiptUs,lastReceipt,1500000U)) {
            clockReady=false; ++gpsRejected; return;
        }
        interval=delta*1000U;
        const uint32_t predicted=epoch+interval;
        const int32_t residual=(int32_t)(mapped-predicted);
        if (residual>80000 || residual< -80000) { clockReady=false; ++gpsRejected; return; }
        int32_t trim=residual/16;
        if (trim>1000) trim=1000;
        if (trim< -1000) trim=-1000;
        mapped=predicted+(uint32_t)trim;
    }
    if ((int32_t)(mapped-g.receiptUs)>0) mapped=g.receiptUs;
    if (!fresh(now,mapped)) { clockReady=false; ++gpsRejected; return; }
    epoch=mapped; lastTow=g.iTOW; lastReceipt=g.receiptUs; clockReady=true;
    if (!originReady) {
        const float lat=(float)g.lat*1.745329252e-9f, si=sinf(lat),co=cosf(lat);
        const float w=sqrtf(1.0f-0.00669437999f*si*si);
        mPerLat=1.745329252e-9f*6378137.0f*(1.0f-0.00669437999f)/(w*w*w);
        mPerLon=1.745329252e-9f*6378137.0f*co/w;
        originLat=g.lat; originLon=g.lon; originReady=true;
    }
    int64_t dlon=(int64_t)g.lon-originLon;
    if (dlon>1800000000LL) dlon-=3600000000LL;
    if (dlon< -1800000000LL) dlon+=3600000000LL;
    const float n=(float)((int64_t)g.lat-originLat)*mPerLat,e=(float)dlon*mPerLon;
    const float sigmaV=(float)g.sAcc*0.001f, sigmaZ=(float)g.vAcc*0.001f;
    observation=(hold3dGps_t){
        .valid=true,.horizontal=g.hAcc>0 && g.hAcc<=3000 && fabsf(n)<=1000 && fabsf(e)<=1000 && fabsf(mPerLon)>0.0001f,
        .velocity=true,.altitude=g.vAcc>0 && g.vAcc<=5000,
        .sequence=g.sequence,.epoch=mapped,.receipt=g.receiptUs,.intervalUs=interval>500000U?500000U:interval,
        .p={n,e,(float)g.hMSL*0.001f},.v={(float)g.velN*0.001f,(float)g.velE*0.001f,-(float)g.velD*0.001f},
        .rP=0.016f*fminf(10.0f,fmaxf(1.0f,(float)g.hAcc*0.001f)),
        .rV=0.020f*fminf(10.0f,fmaxf(1.0f,(float)g.sAcc/300.0f)),
        .rZ=fmaxf(1.0f,sigmaZ*sigmaZ),
        .rVerticalV=fmaxf(0.04f,sigmaV*sigmaV)
    };
    observationReady=true; rawGpsUp=observation.v[2];
}
void hold3dUpdate(timeUs_t now) {
    const uint32_t t=(uint32_t)now;
    readGps(t);
#ifdef USE_BARO
    if (pressure.stamp!=baro.altitudeSampleTimeUs) previousPressure=pressure;
    pressure=(hold3dBaro_t){.stamp=baro.altitudeSampleTimeUs,.altitude=(float)baro.baroAltitude*0.01f,
        .valid=sensors(SENSOR_BARO) && baroIsReady() && baro.altitudeSampleTimeUs!=0 &&
               fresh(t,baro.altitudeSampleTimeUs) && baro.baroPressure>10000 && baro.baroPressure<120000};
#endif
    if (imuFault || !anchored || t-lastImu>6000U || (count && t-queue[head].end>30000U)) {
        hold3dReset(&state); imuFault=false; observationReady=false; head=count=0; anchored=false; covered=0;
        memset(weighted,0,sizeof(weighted)); lastBin=0; hold3dControllerUpdate(now); return;
    }
    while (count) {
        const h3Bin_t b=queue[head]; head=(head+1U)%H3_QUEUE; --count;
        const hold3dGps_t *g=NULL;
        if (observationReady && (int32_t)(b.end-observation.receipt)>=0) {
            g=&observation; observationReady=false;
        }
        // Receipt-time GPS fusion: mapped age used for freshness only.
        const hold3dBaro_t *p=pressure.valid && (int32_t)(b.end-pressure.stamp)>=0?&pressure:
            (pressure.valid && previousPressure.valid && (int32_t)(b.end-previousPressure.stamp)>=0?&previousPressure:NULL);
        hold3dStep(&state,b.end,b.a,true,b.mag,g,p,(float)posholdShadowConfig()->hold3d_baro_drift_tau_s);
        lastBin=b.end; rawUp=b.a[2];
    }
    hold3dControllerUpdate(now);
}
unsigned hold3dEstimateFlags(timeUs_t now) {
    return lastBin && anchored && !imuFault && (uint32_t)now-lastImu<=6000U && (uint32_t)now-lastBin<=30000U ? state.flags:0;
}
bool hold3dGetEstimate(timeUs_t now,hold3dState_t *out) {
    if(!out || !hold3dEstimateFlags(now)) return false;
    *out=state;return true;
}
static int32_t milli3(float f) {
    return imuShadowFinite(f)?(int32_t)lrintf(fmaxf(-2000000.0f,fminf(2000000.0f,f))*1000.0f):0;
}
void hold3dReadLog(timeUs_t now, int32_t v[H3_LOG_COUNT]) {
    memset(v,0,H3_LOG_COUNT*sizeof(*v));
    const unsigned flags=lastBin && (uint32_t)now-lastBin<=30000U && !imuFault?state.flags:0;
    for (unsigned j=0;j<3;j++) {
        const bool valid=flags & (j==2?H3_Z:H3_XY);
        if (valid) { v[j]=milli3(state.p[j]); v[3+j]=milli3(state.v[j]); v[6+j]=milli3(state.a[j]); }
    }
    v[9]=(int32_t)flags; v[10]=milli3(state.z.bias); v[11]=milli3(state.drift);
    v[12]=milli3(rawGpsUp); v[13]=milli3(pressure.altitude); v[14]=milli3(rawUp);
    v[15]=(int32_t)(state.tick&0x3fffffffU); v[16]=(int32_t)(gpsRejected&0x3fffffffU);
}
#endif
