/* GPL-3.0-or-later. Shadow diagnostics and opt-in experimental Angle Mode targets. */
#include "platform.h"
#include "flight/poshold_shadow_rf.h"
#include "flight/position_estimator.h"
#ifdef POSHOLD_SHADOW_ENABLED
#include "flight/imu.h"
#include "flight/hold_aux.h"
#include "flight/leveling.h"
#include "flight/setpoint.h"
#include "flight/governor.h"
#include "flight/failsafe.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "io/gps.h"
#include "rx/rx.h"
#include "pg/poshold_shadow.h"
#include <math.h>
#include <string.h>

typedef enum { WAIT_OFF, READY, REQUESTED, RECOVERING } gate_t;
#define RECOVERY_HEALTHY_US 500000U
#define RECOVERY_GPS_FIXES 2U
static bool recoveryHealthy;
static uint32_t recoveryStartUs, recoveryGpsAccepted;
static gate_t gate;
static ps_fusion_t fusion;
static posholdShadowConfig_t appliedConfig;
static bool initialized;
static bool request;
typedef enum { CONTROL_NONE, CONTROL_BENCH, CONTROL_FLIGHT } controlMode_t;
static controlMode_t controlMode;
static bool controlReady, controlApplied, angleFallback;
static void setRequest(bool requested);
typedef struct {
    bool sw, rx, conflict, angle, largeStick;
} modeInputs_t;
static modeInputs_t readModeInputs(void)
{
    const posholdShadowConfig_t *cfg=posholdShadowConfig();
    const holdAuxState_e sw=holdAuxState(cfg->aux,cfg->aux_min_us,cfg->aux_max_us,
        CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,
        rxIsReceivingSignal() && rxAreFlightChannelsValid());
    return (modeInputs_t){
        .sw=sw==HOLD_AUX_ON,
        .rx=sw!=HOLD_AUX_INVALID,
        .conflict=failsafeIsActive() || FLIGHT_MODE(FAILSAFE_MODE | RESCUE_MODE | GPS_RESCUE_MODE) ||
            IS_RC_MODE_ACTIVE(BOXFAILSAFE) || IS_RC_MODE_ACTIVE(BOXRESCUE) || IS_RC_MODE_ACTIVE(BOXGPSRESCUE),
        .angle=FLIGHT_MODE(ANGLE_MODE)!=0,
        .largeStick=fabsf(getRcDeflection(FD_ROLL))>0.5f || fabsf(getRcDeflection(FD_PITCH))>0.5f
    };
}
static bool gateSafe(modeInputs_t in) { return in.rx && !in.conflict; }
// Same validated angle path as v0.8; AUX-only armed authority.
// No authority transition with switch held; no automatic re-engagement after
// an applied control fault. Shadow-only automatic recovery is unchanged.
static controlMode_t controlConditions(modeInputs_t in)
{
    if (!gateSafe(in) || !(getCosTiltAngle()>0.0f))
        return CONTROL_NONE;
    if (ARMING_FLAG(ARMED))
        return isSpooledUp() ? CONTROL_FLIGHT : CONTROL_NONE;
    return posholdShadowConfig()->bench_enable==1 ? CONTROL_BENCH : CONTROL_NONE;
}
static void controlService(modeInputs_t in)
{
    const controlMode_t mode=controlConditions(in);
    if (mode!=controlMode || mode==CONTROL_NONE) controlReady=controlApplied=angleFallback=false;
    if (!in.sw) angleFallback=false;
    controlMode=mode;
    if (mode!=CONTROL_NONE && !in.sw) { controlReady=true; controlApplied=false; }
}
static bool controlAvailable(timeUs_t now,ps_diag_t *d)
{
#ifdef USE_3D_HOLD
    if(hold3dOwnsControl()) { controlReady=false;controlApplied=false;angleFallback=false;return false; }
#endif
    const modeInputs_t in=readModeInputs();
    controlService(in);
    if (!controlReady || !in.sw || !request || !ps_get_diag(&fusion,(uint32_t)now,d) ||
        !d->hypothetical.valid || !imuShadowFinite(d->hypothetical.roll) ||
        !imuShadowFinite(d->hypothetical.pitch)) {
        if (controlApplied) {
            if (controlMode==CONTROL_FLIGHT && in.sw && gateSafe(in)) {
                angleFallback=true; gate=WAIT_OFF; setRequest(false);
            }
            controlReady=false;
        }
        controlApplied=false;
        return false;
    }
    return true;
}
bool posholdShouldForceAngle(timeUs_t now)
{
    ps_diag_t d;
    const bool available=controlAvailable(now,&d);
    return available || angleFallback;
}
bool posholdGetControlAngles(timeUs_t now,float *roll,float *pitch)
{
    ps_diag_t d;
    if (!roll || !pitch || !controlAvailable(now,&d)) return false;
    // Reference remains marked provisional in
    // logs. Do not claim heading certification from the bench verification.
    *roll=d.hypothetical.roll;
    *pitch=d.hypothetical.pitch;
    controlApplied=true;
    return true;
}
static void setRequest(bool requested)
{
    if (!requested && request) {
        (void)sh_control(&fusion.estimator,false,false,0,&fusion.gains);
        fusion.diag.correction=(sh_output){0};
        fusion.diag.hypothetical=(sh_output){0}; fusion.diag.hypotheticalTargetValid=false;
    }
    request=requested;
}
void posholdShadowInit(void)
{
    const posholdShadowConfig_t *settings=posholdShadowConfig();
    appliedConfig=*settings;
    initialized=true;
    const ps_config_t config={
        .referenceConfirmed=false,
        .provisionalDiagnostics=true,
        .provisionalControllerLog=true,
        .declinationEastDeg=(float)settings->declination_deg,
        .gpsDelayUs=(uint32_t)settings->gps_delay_ms*1000U,
        .tuning={.p=settings->position_p,.i=settings->position_i,
            .d=settings->position_d,.a=settings->position_a,.maxAngle=settings->max_angle,
            .brakeMaxAngle=settings->brake_max_angle,.brakeExitSpeed=settings->brake_exit_speed,
            .slewMaxSpeed=settings->slew_max_speed_x10 * 10U,.slewDeadband=settings->slew_deadband}
    };
    // Navigation remains provisional; opt-in flight authority is independently gated.
    (void)posholdShadowConfigure(&config);
}
void posholdShadowRefreshConfig(void)
{
    if (initialized && !ARMING_FLAG(ARMED) && memcmp(&appliedConfig,posholdShadowConfig(),sizeof(appliedConfig))) {
        posholdShadowInit();
    }
}
bool posholdShadowConfigure(const ps_config_t *config)
{
    request=false; gate=WAIT_OFF; recoveryHealthy=false;
    controlMode=CONTROL_NONE; controlReady=controlApplied=angleFallback=false;
    return ps_configure(&fusion,config);
}
void posholdShadowCapture(timeUs_t now)
{
#ifndef USE_3D_HOLD
    if (!fusion.configured) return;
#endif
    imuShadowSample_t sample;
    const bool valid=imuGetShadowSample(now,&sample);
    ps_push_imu(&fusion,valid?&sample:NULL,(uint32_t)now);
#ifdef USE_3D_HOLD
    hold3dCapture(now,valid?&sample:NULL);
#endif
}
// Wake on a complete estimator input bin (Betaflight's data-ready pattern).
// Periodic fallback continues servicing GPS, switch and hard-fault guards.
bool posholdShadowUpdateCheck(timeUs_t now,timeDelta_t sinceLastRun)
{
    (void)now;
    return fusion.configured && (fusion.count>0 || fusion.imuFault || sinceLastRun>=(timeDelta_t)PS_PERIOD_US);
}
void posholdShadowUpdate(timeUs_t now)
{
    if (!fusion.configured) return;
    const modeInputs_t in=readModeInputs();
    controlService(in);
    const bool allowed=fusion.config.provisionalDiagnostics ? fusion.config.provisionalControllerLog : fusion.config.referenceConfirmed;
    gpsNativePvt_t gps;
    const bool valid=gpsGetNativePvt(&gps);
    const uint32_t resetsBefore=fusion.diag.resets;
    if (!allowed || !gateSafe(in)) gate=WAIT_OFF;
    else if (!in.sw) gate=READY;
    const bool newRequest=allowed && gateSafe(in) && in.sw && gate==READY;
    // Publish a complete estimator update before accepting a new request.
    // A queued, fresh bin is not treated as a stale-sensor fault.
    setRequest(gate==REQUESTED);
    fusion.stick[0]=getDeflection(FD_PITCH);
    fusion.stick[1]=getDeflection(FD_ROLL);
    ps_run(&fusion,(uint32_t)now,valid?&gps:NULL,request);
    ps_diag_t snapshot;
    const bool fresh=ps_get_diag(&fusion,(uint32_t)now,&snapshot) &&
        fusion.diag.resets==resetsBefore && fusion.estimator.started;
    if (newRequest || gate==RECOVERING) {
        // Pilot has deliberately selected hold. A navigation fault may
        // recover without a switch cycle, unlike RX/failsafe/rescue lockout.
        bool capture=newRequest && fresh;
        if (!fresh) recoveryHealthy=false;
        else if (!newRequest) {
            if (!recoveryHealthy) {
                recoveryHealthy=true;
                recoveryStartUs=(uint32_t)now;
                recoveryGpsAccepted=snapshot.gpsAccepted;
            }
            capture=(uint32_t)((uint32_t)now-recoveryStartUs)>=RECOVERY_HEALTHY_US &&
                (uint32_t)(snapshot.gpsAccepted-recoveryGpsAccepted)>=RECOVERY_GPS_FIXES;
        }
        gate=RECOVERING;
        if (controlMode==CONTROL_FLIGHT && !capture) {
            angleFallback=true;
            controlReady=controlApplied=false;
            gate=WAIT_OFF;
        }
        if (capture && !fusion.estimator.engaged) {
            // Start with a new braking anchor, never the pre-fault target/I.
            (void)sh_control_stick(&fusion.estimator,true,true,snapshot.headingDeg,&fusion.gains,fusion.stick);
            if (fusion.estimator.engaged) {
                if (fusion.config.provisionalDiagnostics) {
                    fusion.diag.hypotheticalTarget[0]=fusion.estimator.target[0];
                    fusion.diag.hypotheticalTarget[1]=fusion.estimator.target[1];
                    fusion.diag.hypotheticalTargetValid=true;
                }
                gate=REQUESTED;
                setRequest(true);
            }
        }
    } else if (request && !fresh) {
        if (controlMode==CONTROL_FLIGHT) {
            angleFallback=true;
            controlReady=controlApplied=false;
            gate=WAIT_OFF;
        } else gate=RECOVERING;
        recoveryHealthy=false;
        setRequest(false);
    }
    if (gate!=RECOVERING) recoveryHealthy=false;
    if (controlApplied && (!request || !fresh)) controlReady=controlApplied=false;
}

bool posholdShadowGetDiagnostics(timeUs_t now,ps_diag_t *out)
{
    const bool valid=ps_get_diag(&fusion,(uint32_t)now,out);
    const modeInputs_t in=readModeInputs();
    if (out && (!request || !in.sw || !gateSafe(in))) {
        out->correction=(sh_output){0};
        out->hypothetical=(sh_output){0}; out->hypotheticalTargetValid=false;
    }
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
    if (gate==RECOVERING && in.sw && gateSafe(in)) flags|=PS_LOG_RECOVERING;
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
// Fixed range avoids overflow in signed I/P predictors. Internal units are cm.
static int32_t milli(float x)
{
    if (!imuShadowFinite(x)) return 0;
    return (int32_t)lrintf(fmaxf(-10000000.0f,fminf(10000000.0f,x*10.0f)));
}
static int32_t logCount(uint32_t n) { return (int32_t)(n & 0x3fffffffU); }

void posholdShadowReadFusionLog(timeUs_t now,int32_t values[PH_LOG_COUNT])
{
    for (unsigned i=0;i<PH_LOG_COUNT;i++) values[i]=0;
    values[PH_IMU_AGE]=values[PH_BIN_AGE]=values[PH_GPS_AGE]=-1;
    ps_diag_t d;
    const bool valid=ps_get_diag(&fusion,(uint32_t)now,&d);
    const bool imu=fusion.configured && fusion.haveImu && !fusion.imuFault &&
        imuShadowAgeOK((uint32_t)now,d.imuSampleUs,PS_IMU_GAP_US);
    const bool bin=imu && d.bins>0 && imuShadowAgeOK((uint32_t)now,d.binEndUs,PS_MAX_BIN_AGE_US);
    const bool clock=fusion.haveClock && imuShadowAgeOK((uint32_t)now,d.gpsEpochUs,PS_GPS_MAX_AGE_US);
    uint32_t flags=(uint32_t)d.status<<16;
    if (valid) flags|=PH_LOG_ESTIMATE;
    if (imu) flags|=PH_LOG_IMU;
    if (bin) flags|=PH_LOG_BIN;
    if (clock) flags|=PH_LOG_CLOCK;
    if (fusion.config.provisionalDiagnostics) flags|=PH_LOG_PROVISIONAL;
    if (fusion.configured) flags|=PH_LOG_CONFIGURED;
    for (unsigned j=0;j<2;j++) {
        if (valid) {
            values[PH_POS_N+j]=milli(d.position[j]);
            values[PH_VEL_N+j]=milli(d.velocity[j]);
            values[PH_EST_ACC_N+j]=milli(d.estimatedAcceleration[j]);
        }
        if (bin) values[PH_ACC_N+j]=milli(d.acceleration[j]);
        if (imu) values[PH_IMU_N+j]=milli(d.imuAcceleration[j]);
    }
    values[PH_FLAGS]=(int32_t)flags;
    if (imu) values[PH_IMU_AGE]=(int32_t)((uint32_t)now-d.imuSampleUs);
    if (bin) values[PH_BIN_AGE]=(int32_t)((uint32_t)now-d.binEndUs);
    if (clock) values[PH_GPS_AGE]=(int32_t)((uint32_t)now-d.gpsEpochUs);
    values[PH_IMU_SEQ]=logCount(d.imuSequence);
    values[PH_TICK]=logCount(d.tick);
    values[PH_GPS_SEQ]=logCount(d.gpsSequence);
    values[PH_GPS_ACCEPTED]=logCount(d.gpsAccepted);
    values[PH_GPS_REJECTED]=logCount(d.gpsRejected);
    values[PH_RESETS]=logCount(d.resets);
    values[PH_CLOCK_RESIDUAL]=d.gpsClockResidualUs;
    const modeInputs_t in=readModeInputs();
    const bool requested=request && in.sw && gateSafe(in);
    uint32_t cf=0;
    if (in.sw) cf|=PH_CTRL_SWITCH;
    if (angleFallback && in.sw && gateSafe(in)) cf|=PH_CTRL_ANGLE_FALLBACK;
    if (requested) cf|=PH_CTRL_REQUEST;
    if (fusion.config.provisionalDiagnostics && fusion.config.provisionalControllerLog) cf|=PH_CTRL_PROVISIONAL;
    if (in.rx) cf|=PH_CTRL_RX_OK;
    if (in.conflict) cf|=PH_CTRL_CONFLICT;
    if (gate==WAIT_OFF || !gateSafe(in)) cf|=PH_CTRL_NEED_OFF;
    if (gate==RECOVERING && in.sw && gateSafe(in)) cf|=PH_CTRL_RECOVERING;
    if (gate==READY && gateSafe(in)) cf|=PH_CTRL_READY;
    if (ARMING_FLAG(ARMED)) cf|=PH_CTRL_ARMED;
    if (in.largeStick) cf|=PH_CTRL_LARGE_STICK;
    if (controlApplied && controlReady && valid && requested && controlMode==controlConditions(in)) {
        if (controlMode==CONTROL_BENCH) cf|=PH_CTRL_BENCH_APPLIED;
        if (controlMode==CONTROL_FLIGHT) cf|=PH_CTRL_FLIGHT_APPLIED;
    }
    if (valid && requested && d.hypotheticalTargetValid) {
        cf|=PH_CTRL_TARGET;
        if (fusion.estimator.braking) cf|=PH_CTRL_BRAKING;
        if (fusion.estimator.slewing) cf|=PH_CTRL_SLEWING;
        values[PH_CTRL_VEL_N]=milli(fusion.estimator.targetVelocity[0]);
        values[PH_CTRL_VEL_E]=milli(fusion.estimator.targetVelocity[1]);
        values[PH_CTRL_TARGET_N]=milli(d.hypotheticalTarget[0]);
        values[PH_CTRL_TARGET_E]=milli(d.hypotheticalTarget[1]);
        if (d.hypothetical.valid && imuShadowFinite(d.hypothetical.roll) &&
            imuShadowFinite(d.hypothetical.pitch) && imuShadowFinite(d.hypothetical.north) &&
            imuShadowFinite(d.hypothetical.east)) {
            cf|=PH_CTRL_VALID;
            values[PH_CTRL_ROLL]=(int32_t)lrintf(d.hypothetical.roll*100.0f);
            values[PH_CTRL_PITCH]=(int32_t)lrintf(d.hypothetical.pitch*100.0f);
            values[PH_CTRL_N]=(int32_t)lrintf(d.hypothetical.north*100.0f);
            values[PH_CTRL_E]=(int32_t)lrintf(d.hypothetical.east*100.0f);
        }
    }
    values[PH_CTRL_FLAGS]=(int32_t)cf;
}
#endif


