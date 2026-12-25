/* GPL-3.0-or-later. Diagnostic GPS/IMU fusion; no actuator path. */
#include "platform.h"
#include "flight/poshold_fusion.h"
#ifdef POSHOLD_SHADOW_ENABLED
#include <math.h>
#include <string.h>

static void stopTrack(ps_fusion_t *f, ps_status_t why)
{
    if (f->estimator.started || f->haveClock || f->pending) ++f->diag.resets;
    if (f->estimator.started || f->estimator.engaged) sh_reset(&f->estimator);
    f->haveClock=false; f->haveOrigin=false; f->pending=false;
    f->diag.status=why; f->diag.estimateValid=false;
    f->diag.correction=(sh_output){0};
    f->diag.hypothetical=(sh_output){0}; f->diag.hypotheticalTargetValid=false;
    memset(f->diag.position,0,sizeof(f->diag.position));
    memset(f->diag.velocity,0,sizeof(f->diag.velocity));
}

bool ps_configure(ps_fusion_t *f, const ps_config_t *config)
{
    // config may point inside f, so copy before clearing.
    const ps_config_t c=config ? *config : (ps_config_t){0};
    memset(f,0,sizeof(*f));
    f->config=c;
    if ((!c.referenceConfirmed && !c.provisionalDiagnostics) || !imuShadowFinite(c.declinationEastDeg) ||
        c.gpsVelocityNoiseCms<1U || c.gpsVelocityNoiseCms>100U ||
        fabsf(c.declinationEastDeg)>180.0f || c.gpsDelayUs>300000U ||
        !sh_make_gains(&c.tuning,&f->gains)) {
        f->diag.status=PS_DISABLED; return false;
    }
    const float d=c.declinationEastDeg*.01745329252f;
    f->dc=cosf(d); f->ds=sinf(d);
    f->configured=true; f->diag.status=PS_WAIT_IMU;
    return true;
}

// Ingest path at the existing ATTITUDE task rate. Never run the Kalman
// calculations or clear the entire estimator history in this task.
static void imuFault(ps_fusion_t *f)
{
    f->haveImu=false; f->imuFault=true;
    f->readIndex=0; f->count=0; f->coveredUs=0;
    f->weighted[0]=f->weighted[1]=0.0f;
    f->diag.estimateValid=false; f->diag.correction=(sh_output){0};
    f->diag.hypothetical=(sh_output){0}; f->diag.hypotheticalTargetValid=false;
    f->diag.status=PS_IMU_FAULT;
}

static void anchorImu(ps_fusion_t *f,const imuShadowSample_t *s)
{
    f->haveImu=true; f->lastImuUs=s->attitudeUs; f->lastImuSequence=s->sequence;
    f->nextBinUs=s->attitudeUs+PS_PERIOD_US; f->nextTick=1U;
}

void ps_push_imu(ps_fusion_t *f,const imuShadowSample_t *s,uint32_t nowUs)
{
    if (!f->configured) return;
    if (!imuShadowSampleFresh(s,nowUs) || !s->magCorrectionAvailable ||
        !imuShadowAgeOK(nowUs,s->magUs,IMU_SHADOW_MAG_MAX_AGE_US) ||
        !imuShadowAgeOK(nowUs,s->attitudeUs,PS_IMU_GAP_US) ||
        !imuShadowFinite(s->estimatedNeuCmss[0]) || !imuShadowFinite(s->estimatedNeuCmss[1]) ||
        !imuShadowFinite(s->estimatedYawDeg) || s->estimatedYawDeg<0.0f ||
        s->estimatedYawDeg>=360.0f) { imuFault(f); return; }
    const float n=s->estimatedNeuCmss[0],e=s->estimatedNeuCmss[1];
    const float a[2]={n*f->dc-e*f->ds,n*f->ds+e*f->dc};
    // Gross magnitude guard, well above hover accelerations.
    if (!imuShadowFinite(a[0]) || !imuShadowFinite(a[1]) ||
        fabsf(a[0])>32000.0f || fabsf(a[1])>32000.0f) { imuFault(f); return; }
    float heading=s->estimatedYawDeg+f->config.declinationEastDeg;
    if (heading<0.0f) heading+=360.0f;
    if (heading>=360.0f) heading-=360.0f;
    f->diag.imuSampleUs=s->attitudeUs;
    f->diag.imuSequence=s->sequence;
    memcpy(f->diag.imuAcceleration,a,sizeof(a));
    if (!f->haveImu) { anchorImu(f,s); return; }
    uint32_t remaining=s->attitudeUs-f->lastImuUs;
    if (s->sequence-f->lastImuSequence!=1U || remaining==0 || remaining>PS_IMU_GAP_US) {
        imuFault(f); anchorImu(f,s); return;
    }
    uint32_t cursor=f->lastImuUs;
    // Each RF ACC average represents the preceding attitude interval.
    // Split that interval across fixed 10ms boundaries, weighting by duration.
    while (remaining) {
        const uint32_t until=f->nextBinUs-cursor;
        const uint32_t part=remaining<until?remaining:until;
        if (until==0 || until>PS_PERIOD_US || part==0 ||
            f->coveredUs+part>PS_PERIOD_US) { imuFault(f); return; }
        for (unsigned j=0;j<2;j++) f->weighted[j]+=a[j]*(float)part;
        f->coveredUs+=part; cursor+=part; remaining-=part;
        if (cursor==f->nextBinUs) {
            if (f->coveredUs!=PS_PERIOD_US || f->count==PS_QUEUE_SIZE) {
                imuFault(f); anchorImu(f,s); return;
            }
            ps_bin_t *b=&f->queue[(f->readIndex+f->count)%PS_QUEUE_SIZE];
            *b=(ps_bin_t){.endUs=cursor,.tick=f->nextTick,.headingDeg=heading};
            for (unsigned j=0;j<2;j++) b->accel[j]=f->weighted[j]/(float)PS_PERIOD_US;
            ++f->count; ++f->nextTick; f->nextBinUs+=PS_PERIOD_US;
            f->coveredUs=0; f->weighted[0]=f->weighted[1]=0.0f;
        }
    }
    f->lastImuUs=s->attitudeUs; f->lastImuSequence=s->sequence;
}

static bool goodGps(const gpsNativePvt_t *g,uint32_t now)
{
    return g && g->valid && g->iTOW<PS_GPS_WEEK_MS &&
        g->lat>=-900000000 && g->lat<=900000000 &&
        g->lon>=-1800000000 && g->lon<=1800000000 &&
        g->numSat>=6 && g->hAcc>0 && g->hAcc<=3000 &&
        g->sAcc>0 && g->sAcc<=1000 &&
        g->velN>=-100000 && g->velN<=100000 &&
        g->velE>=-100000 && g->velE<=100000 &&
        imuShadowAgeOK(now,g->receiptUs,PS_GPS_MAX_AGE_US);
}

static bool makeLocal(ps_fusion_t *f,const gpsNativePvt_t *g,sh_gps *out)
{
    // Tangent-plane WGS84 scales at first fix, computed once. Subtract
    // integer coordinates BEFORE conversion so a small displacement is not lost.
    if (!f->haveOrigin) {
        const float lat=(float)g->lat*1.745329252e-9f;
        const float si=sinf(lat),co=cosf(lat);
        if (fabsf(co)<0.01f) return false;
        const float e2=0.00669437999f;
        const float w=sqrtf(1.0f-e2*si*si);
        const float radE7ToCm=1.745329252e-7f;
        f->cmPerLatE7=radE7ToCm*6378137.0f*(1.0f-e2)/(w*w*w);
        f->cmPerLonE7=radE7ToCm*6378137.0f*co/w;
        f->originLat=g->lat; f->originLon=g->lon; f->haveOrigin=true;
    }
    int64_t dlon=(int64_t)g->lon-f->originLon;
    if (dlon>1800000000LL) dlon-=3600000000LL;
    else if (dlon< -1800000000LL) dlon+=3600000000LL;
    out->p[0]=(float)((int64_t)g->lat-f->originLat)*f->cmPerLatE7;
    out->p[1]=(float)dlon*f->cmPerLonE7;
    out->v[0]=(float)g->velN*.1f; out->v[1]=(float)g->velE*.1f;
    // Betaflight 2026.12.2 horizontal GPS R defaults and accuracy scaling.
    out->positionVariance=sh_gps_accuracy_r(g->hAcc,1000.0f,160.0f,1600.0f);
    out->velocityVariance=sh_gps_accuracy_r(g->sAcc,300.0f,200.0f,2000.0f);
    out->valid=true;
    // Local hover plane only; this is not an innovation/outlier filter.
    return fabsf(out->p[0])<=100000.0f && fabsf(out->p[1])<=100000.0f;
}

static void noteSequence(ps_fusion_t *f,const gpsNativePvt_t *g)
{
    if (g) { f->haveGpsSequence=true; f->lastSequence=g->sequence; }
}

// One local clock mapping, anchored by the configured approximate GPS latency.
// iTOW supplies inter-frame measurement spacing. A slow bounded offset trim
// tolerates serial/scheduler jitter without assigning each frame its receipt time.
static void ingestGps(ps_fusion_t *f,const gpsNativePvt_t *g,uint32_t now)
{
    if (!g) {
        if (f->haveClock || f->estimator.started) stopTrack(f,PS_GPS_TIMEOUT);
        return;
    }
    if (!goodGps(g,now)) {
        if (!f->haveGpsSequence || g->sequence!=f->lastSequence) ++f->diag.gpsRejected;
        noteSequence(f,g); stopTrack(f,PS_GPS_QUALITY); return;
    }
    if (f->haveGpsSequence && g->sequence==f->lastSequence) return;
    noteSequence(f,g);
    if (f->pending) { ++f->diag.gpsRejected; stopTrack(f,PS_GPS_CLOCK); return; }
    uint32_t intervalMs=100U; // initial default: configured 10Hz sensor
    int32_t residual=0;
    uint32_t mapped=g->receiptUs-f->config.gpsDelayUs;
    if (f->haveClock) {
        const uint32_t delta=(g->iTOW+PS_GPS_WEEK_MS-f->lastITow)%PS_GPS_WEEK_MS;
        // Repeat epoch or small backwards step: ignore without refreshing age.
        if (delta==0 || delta>PS_GPS_WEEK_MS-2000U) { ++f->diag.gpsRejected; return; }
        if (delta<10U || delta>1000U ||
            !imuShadowAgeOK(g->receiptUs,f->lastReceiptUs,1500000U)) {
            ++f->diag.gpsRejected; stopTrack(f,PS_GPS_CLOCK); return;
        }
        intervalMs=delta;
        const uint32_t predicted=f->epochUs+delta*1000U;
        residual=(int32_t)(mapped-predicted);
        if (residual>PS_GPS_RESIDUAL_LIMIT_US || residual< -PS_GPS_RESIDUAL_LIMIT_US) {
            ++f->diag.gpsRejected; stopTrack(f,PS_GPS_CLOCK); return;
        }
        int32_t trim=residual/16;
        if (trim>1000) trim=1000;
        if (trim< -1000) trim=-1000;
        mapped=predicted+(uint32_t)trim;
    }
    // Receipt is a causal upper bound. Clock jitter/trim may otherwise
    // put a low-delay observation in the future and cause a false reset.
    if ((int32_t)(mapped-g->receiptUs)>0) mapped=g->receiptUs;
    // Never fuse a future or >500 ms old epoch.
    if (!imuShadowAgeOK(now,mapped,PS_GPS_MAX_AGE_US) ||
        !imuShadowAgeOK(g->receiptUs,mapped,PS_GPS_MAX_AGE_US)) {
        ++f->diag.gpsRejected; stopTrack(f,PS_GPS_CLOCK); return;
    }
    sh_gps local={0};
    if (!makeLocal(f,g,&local)) {
        ++f->diag.gpsRejected; stopTrack(f,PS_GPS_QUALITY); return;
    }
    f->haveClock=true; f->lastITow=g->iTOW; f->epochUs=mapped; f->lastReceiptUs=g->receiptUs;
    // BF receipt-time measurement hold. Never apply a GPS observation to
    // a queued IMU bin that ended before it was available. Epoch mapping
    // remains for diagnostics and conservative loss/clock guards only.
    local.holdTicks=(uint16_t)((intervalMs+9U)/10U);
    if (local.holdTicks>50U) local.holdTicks=50U;
    f->pendingGps=local; f->pendingEpochUs=g->receiptUs; f->pending=true;
    f->diag.gpsSequence=g->sequence; f->diag.gpsITow=g->iTOW;
    f->diag.gpsEpochUs=mapped; f->diag.gpsReceiptUs=g->receiptUs;
    f->diag.gpsHAccMm=g->hAcc; f->diag.gpsSAccMm=g->sAcc;
    f->diag.gpsClockResidualUs=residual;
}

void ps_run(ps_fusion_t *f,uint32_t now,const gpsNativePvt_t *gps,bool requested)
{
    if (!f->configured) return;
    const bool hypothetical=requested && f->config.provisionalDiagnostics && f->config.provisionalControllerLog;
    const bool certified=requested && f->config.referenceConfirmed && !f->config.provisionalDiagnostics;
    requested=hypothetical || certified;
    if (!requested) {
        f->diag.correction=(sh_output){0};
        f->diag.hypothetical=(sh_output){0}; f->diag.hypotheticalTargetValid=false;
        if (f->estimator.engaged) (void)sh_control(&f->estimator,false,false,0,&f->gains);
    }
    if (f->imuFault || !f->haveImu || !imuShadowAgeOK(now,f->lastImuUs,PS_IMU_GAP_US)) {
        if (!f->haveImu || !imuShadowAgeOK(now,f->lastImuUs,PS_IMU_GAP_US)) imuFault(f);
        stopTrack(f,PS_IMU_FAULT); f->imuFault=false; noteSequence(f,gps); return;
    }
    if (f->count && !imuShadowAgeOK(now,f->queue[f->readIndex].endUs,PS_MAX_BIN_AGE_US)) {
        imuFault(f); stopTrack(f,PS_IMU_FAULT); f->imuFault=false; noteSequence(f,gps); return;
    }
    ingestGps(f,gps,now);
    if (f->haveClock && !imuShadowAgeOK(now,f->epochUs,PS_GPS_MAX_AGE_US)) stopTrack(f,PS_GPS_TIMEOUT);
    // The 100Hz scheduler may be jittered; actual estimator ticks are formed
    // by IMU timestamp boundaries. Maximum 4 queued ticks; stale backlog rejected.
    while (f->count) {
        const ps_bin_t b=f->queue[f->readIndex];
        f->readIndex=(f->readIndex+1U)%PS_QUEUE_SIZE; --f->count;
        ++f->diag.bins;
        f->diag.tick=b.tick; f->diag.binEndUs=b.endUs;
        memcpy(f->diag.acceleration,b.accel,sizeof(b.accel)); f->diag.headingDeg=b.headingDeg;
        sh_gps *observation=NULL;
        if (f->pending && (int32_t)(b.endUs-f->pendingEpochUs)>=0) {
            const uint32_t age=b.endUs-f->pendingEpochUs;
            if (age>PS_GPS_MAX_AGE_US) { stopTrack(f,PS_GPS_TIMEOUT); continue; }
            f->pendingGps.tick=b.tick;
            observation=&f->pendingGps; f->pending=false;
        }
        if (!f->haveClock) {
            if (f->diag.status==PS_WAIT_IMU || f->diag.status==PS_ESTIMATING) f->diag.status=PS_WAIT_GPS;
            continue;
        }
        const bool wasStarted=f->estimator.started;
        const uint32_t lastGps=f->estimator.lastGps;
        if (!sh_step(&f->estimator,b.tick,b.accel,true,observation)) {
            if (wasStarted || observation) stopTrack(f,PS_GPS_TIMEOUT);
            else f->diag.status=PS_WAIT_GPS;
            continue;
        }
        if (observation && (!wasStarted || f->estimator.lastGps!=lastGps)) ++f->diag.gpsAccepted;
        const sh_state *h=&f->estimator;
        for (unsigned j=0;j<2;j++) {
            f->diag.position[j]=kalmanGetPosition(&h->k[j]);
            f->diag.velocity[j]=kalmanGetVelocity(&h->k[j]);
            f->diag.estimatedAcceleration[j]=kalmanGetAcceleration(&h->k[j]);
        }
        f->diag.status=PS_ESTIMATING; f->diag.estimateValid=true;
        const sh_output calculated=sh_control_stick(&f->estimator,requested,true,b.headingDeg,&f->gains,f->stick);
        f->diag.correction=certified?calculated:(sh_output){0};
        f->diag.hypothetical=hypothetical?calculated:(sh_output){0};
        f->diag.hypotheticalTargetValid=hypothetical && f->estimator.engaged;
        if (f->diag.hypotheticalTargetValid)
            memcpy(f->diag.hypotheticalTarget,f->estimator.target,sizeof(f->diag.hypotheticalTarget));
        if (!f->estimator.started) stopTrack(f,PS_GPS_TIMEOUT);
    }
}

bool ps_get_diag(const ps_fusion_t *f,uint32_t now,ps_diag_t *out)
{
    if (!out) return false;
    *out=f->diag;
    if (!out->estimateValid) {
        out->correction=(sh_output){0}; out->hypothetical=(sh_output){0}; out->hypotheticalTargetValid=false; return false;
    }
    if (!f->configured) out->status=PS_DISABLED;
    else if (f->imuFault || !f->haveImu ||
        !imuShadowAgeOK(now,f->lastImuUs,PS_IMU_GAP_US) ||
        !imuShadowAgeOK(now,out->binEndUs,PS_MAX_BIN_AGE_US)) out->status=PS_IMU_FAULT;
    else if (!f->haveClock || !imuShadowAgeOK(now,f->epochUs,PS_GPS_MAX_AGE_US)) out->status=PS_GPS_TIMEOUT;
    if (out->status!=PS_ESTIMATING) {
        out->estimateValid=false; out->correction=(sh_output){0}; out->hypothetical=(sh_output){0}; out->hypotheticalTargetValid=false; return false;
    }
    return true;
}
#endif
