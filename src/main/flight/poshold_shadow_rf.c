/* GPL-3.0-or-later. Shadow diagnostics; no writes into the control path. */
#include "platform.h"
#include "flight/poshold_shadow_rf.h"
#ifdef POSHOLD_SHADOW_ENABLED
#include "flight/imu.h"
#include "flight/leveling.h"
#include "flight/failsafe.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "io/gps.h"
#include "rx/rx.h"
#include <math.h>

typedef enum { WAIT_OFF, READY, REQUESTED } gate_t;
static gate_t gate;
static ps_fusion_t fusion;
static bool request;
typedef struct {
    bool sw, rx, conflict, angle, largeStick;
} modeInputs_t;
static modeInputs_t readModeInputs(void)
{
    return (modeInputs_t){
        .sw=IS_RC_MODE_ACTIVE(BOXPOSHOLDSHADOW),
        .rx=rxIsReceivingSignal() && rxAreFlightChannelsValid(),
        .conflict=failsafeIsActive() || FLIGHT_MODE(FAILSAFE_MODE | RESCUE_MODE | GPS_RESCUE_MODE) ||
            IS_RC_MODE_ACTIVE(BOXFAILSAFE) || IS_RC_MODE_ACTIVE(BOXRESCUE) || IS_RC_MODE_ACTIVE(BOXGPSRESCUE),
        .angle=FLIGHT_MODE(ANGLE_MODE)!=0,
        .largeStick=fabsf(getRcDeflection(FD_ROLL))>0.5f || fabsf(getRcDeflection(FD_PITCH))>0.5f
    };
}
static bool gateSafe(modeInputs_t in) { return in.rx && !in.conflict; }
static void setRequest(bool requested)
{
    if (!requested && request) {
        (void)sh_control(&fusion.estimator,false,false,0);
        fusion.diag.correction=(sh_output){0};
    }
    request=requested;
}
void posholdShadowInit(void)
{
    // Default OFF; a later explicit confirmed reference and estimated latency
    // are required. Switch must still be observed OFF before engagement.
#if defined(POSHOLD_SHADOW_BENCH_REFERENCE_CONFIRMED) && defined(POSHOLD_SHADOW_DECLINATION_CDEG) && defined(POSHOLD_SHADOW_GPS_DELAY_MS)
    _Static_assert(POSHOLD_SHADOW_GPS_DELAY_MS>=0 && POSHOLD_SHADOW_GPS_DELAY_MS<=300,
                   "GPS latency estimate must be 0..300ms");
    _Static_assert(POSHOLD_SHADOW_DECLINATION_CDEG>=-18000 && POSHOLD_SHADOW_DECLINATION_CDEG<=18000,
                   "declination must be -18000..18000 centidegrees");
    const ps_config_t config={
        .referenceConfirmed=POSHOLD_SHADOW_BENCH_REFERENCE_CONFIRMED==1,
        .declinationEastDeg=(float)POSHOLD_SHADOW_DECLINATION_CDEG*.01f,
        .gpsDelayUs=(uint32_t)POSHOLD_SHADOW_GPS_DELAY_MS*1000U
    };
    (void)posholdShadowConfigure(&config);
#else
    (void)posholdShadowConfigure(NULL);
#endif
}
bool posholdShadowConfigure(const ps_config_t *config)
{
    request=false; gate=WAIT_OFF;
    return ps_configure(&fusion,config);
}
void posholdShadowCapture(timeUs_t now)
{
    if (!fusion.configured) return;
    imuShadowSample_t sample;
    const bool valid=imuGetShadowSample(now,&sample);
    ps_push_imu(&fusion,valid?&sample:NULL,(uint32_t)now);
}
void posholdShadowUpdate(timeUs_t now)
{
    if (!fusion.configured) return;
    const modeInputs_t in=readModeInputs();
    ps_diag_t snapshot;
    const bool estimateBefore=ps_get_diag(&fusion,(uint32_t)now,&snapshot);
    if (!gateSafe(in)) gate=WAIT_OFF;
    else if (!in.sw) gate=READY;
    else if (gate==READY || gate==REQUESTED) {
        gate=estimateBefore ? REQUESTED : WAIT_OFF;
    }
    // Large sticks are deliberately logged, not an override of a shadow-only
    // computation. Pilot already has 100% control. No hidden target recapture.
    setRequest(gate==REQUESTED);
    gpsNativePvt_t gps;
    const bool valid=gpsGetNativePvt(&gps);
    ps_run(&fusion,(uint32_t)now,valid?&gps:NULL,request);
    if (request && !ps_get_diag(&fusion,(uint32_t)now,&snapshot)) {
        // Never silently recapture after a sensor/clock fault during a run.
        gate=WAIT_OFF;
        setRequest(false);
    }
}
bool posholdShadowGetDiagnostics(timeUs_t now,ps_diag_t *out)
{
    const bool valid=ps_get_diag(&fusion,(uint32_t)now,out);
    const modeInputs_t in=readModeInputs();
    if (out && (!request || !in.sw || !gateSafe(in))) out->correction=(sh_output){0};
    return valid;
}
void posholdShadowReadLog(timeUs_t now,int32_t values[8])
{
    // Called only from Blackbox loadMainState when selected. No state mutation,
    // filter update, sensor bus access or changes to global debug[].
    for (unsigned i=0;i<8;i++) values[i]=0;
    values[5]=-1; // no valid bin age
    const modeInputs_t in=readModeInputs();
    ps_diag_t d;
    const bool estimate=ps_get_diag(&fusion,(uint32_t)now,&d);
    const bool requested=request && in.sw && gateSafe(in);
    const bool correction=estimate && requested && d.correction.valid &&
        imuShadowFinite(d.correction.roll) && imuShadowFinite(d.correction.pitch);
    uint32_t flags=((uint32_t)d.status<<PS_LOG_STATUS_SHIFT);
    if (in.sw) flags|=PS_LOG_SWITCH;
    if (in.rx) flags|=PS_LOG_RX_OK;
    if (in.conflict) flags|=PS_LOG_CONFLICT;
    if (gate==READY && gateSafe(in)) flags|=PS_LOG_READY;
    if (requested) flags|=PS_LOG_REQUEST;
    if (estimate) flags|=PS_LOG_ESTIMATE_VALID;
    if (in.angle) flags|=PS_LOG_ANGLE_MODE;
    if (in.largeStick) flags|=PS_LOG_LARGE_STICK;
    if (ARMING_FLAG(ARMED)) flags|=PS_LOG_ARMED;
    if (gate==WAIT_OFF || !gateSafe(in)) flags|=PS_LOG_NEED_OFF;
    float pilotRoll,pilotPitch;
    if (gateSafe(in) && in.angle && getCosTiltAngle()>0.0f &&
        levelingGetShadowPilotTarget(FD_ROLL,&pilotRoll) &&
        levelingGetShadowPilotTarget(FD_PITCH,&pilotPitch) &&
        imuShadowFinite(pilotRoll) && imuShadowFinite(pilotPitch) &&
        fabsf(pilotRoll)<=360.0f && fabsf(pilotPitch)<=360.0f) {
        flags|=PS_LOG_PILOT_ANGLE_VALID;
        values[0]=(int32_t)lrintf(pilotRoll*100.0f);
        values[1]=(int32_t)lrintf(pilotPitch*100.0f);
    }
    if (correction) {
        flags|=PS_LOG_CORRECTION_VALID;
        values[2]=(int32_t)lrintf(d.correction.roll*100.0f);
        values[3]=(int32_t)lrintf(d.correction.pitch*100.0f);
    }
    if (estimate) {
        values[5]=(int32_t)((uint32_t)now-d.binEndUs);
        // Bound before conversion; keep deltas/encoding in range.
        values[6]=(int32_t)lrintf(fmaxf(-100000.0f,fminf(100000.0f,d.velocity[0])));
        values[7]=(int32_t)lrintf(fmaxf(-100000.0f,fminf(100000.0f,d.velocity[1])));
    }
    values[4]=(int32_t)flags;
}
#endif
