/* Host regression tests of the RF source adapter. Transport is scripted.
 * Synthetic truth is not a real flight model or measured GPS latency.
 */
#include "platform.h"
#include "flight/poshold_shadow_rf.h"
#include "flight/leveling.h"
#include "flight/imu.h"
#include "fc/rc.h"
#include "rx/rx.h"
#include "flight/hold_aux.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "msp/msp_box.h"
#include "common/bitarray.h"
#include "build/debug.h"
#include "pg/accel.h"
#include "pg/poshold_shadow.h"
#include "pg/modes.h"
#include "io/piniobox.h"
#include "scheduler/scheduler.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

static imuShadowSample_t scriptedImu;
static gpsNativePvt_t scriptedGps;
static bool imuValid,gpsValid;
static bool rxHealthy=true,rxChannels=true,failsafeActive=false;
static float deflection[4],cosTilt=1.0f;
uint8_t armingFlags;
uint16_t flightModeFlags;
float rcInput[MAX_SUPPORTED_RC_CHANNEL_COUNT];
rxRuntimeState_t rxRuntimeState={.channelCount=MAX_SUPPORTED_RC_CHANNEL_COUNT};
modeActivationCondition_t modeActivationConditions_SystemArray[MAX_MODE_ACTIVATION_CONDITION_COUNT];
accelerometerConfig_t accelerometerConfig_System;
static controlRateConfig_t rates;
controlRateConfig_t *currentControlRateProfile=&rates;
bool rxIsReceivingSignal(void) { return rxHealthy; }
bool rxAreFlightChannelsValid(void) { return rxChannels; }
bool failsafeIsActive(void) { return failsafeActive; }
float getRcDeflection(int axis) { return deflection[axis]; }
float getDeflection(int axis) { return deflection[axis]; }
float getCosTiltAngle(void) { return cosTilt; }
static timeUs_t testMicros=10000000U;
timeUs_t micros(void) { return testMicros; }
attitudeEulerAngles_t attitude;
static bool testAirborne, testSpooled;
bool isAirborne(void) { return testAirborne; }
bool isSpooledUp(void) { return testSpooled; }
bool isUpsidedown(void) { return cosTilt<0; }
unsigned pinioWrites;
void pinioSet(int index,bool on) { (void)index;(void)on;++pinioWrites; }
void setTaskEnabled(taskId_e taskId,bool enabled) { (void)taskId;(void)enabled; }
static void setSwitch(bool on)
{
    posholdShadowConfig_System.aux=2;
    posholdShadowConfig_System.aux_min_us=1700;
    posholdShadowConfig_System.aux_max_us=2100;
    rcInput[CONTROL_CHANNEL_COUNT+1]=on?1950:1500;
    boxBitmask_t modes={0};
    rcModeUpdate(&modes);
}

bool imuGetShadowSample(timeUs_t now,imuShadowSample_t *out)
{
    (void)now; *out=scriptedImu; return imuValid;
}
bool gpsGetNativePvt(gpsNativePvt_t *out)
{
    *out=scriptedGps; return gpsValid;
}
extern const posholdShadowConfig_t pgResetTemplate_posholdShadowConfig;
static const ps_config_t config={.referenceConfirmed=true,.declinationEastDeg=0.0f,.gpsDelayUs=100000U,
    .tuning={.p=30,.i=30,.d=30,.a=30,.maxAngle=15,.brakeMaxAngle=45,.brakeExitSpeed=20,.slewMaxSpeed=650,.slewDeadband=2}};
static void closeTo(float a,float b,float tol)
{
    if (!imuShadowFinite(a)||fabsf(a-b)>tol) {
        fprintf(stderr,"actual %.5f expected %.5f tolerance %.5f\n",(double)a,(double)b,(double)tol);
        assert(false);
    }
}
static imuShadowSample_t sample(uint32_t t,uint32_t seq,float north,float east,float heading)
{
    return (imuShadowSample_t){.attitudeUs=t,.accUs=t-500U,.magUs=t-2000U,.sequence=seq,
        .estimatedNeuCmss={north,east,0},.estimatedYawDeg=heading,
        .magCorrectionAvailable=true,.valid=true};
}
static gpsNativePvt_t fix(uint32_t t,uint32_t seq,uint32_t itow)
{
    return (gpsNativePvt_t){.lat=400000000,.lon=-830000000,.velN=0,.velE=0,.hAcc=800,
        .sAcc=120,.numSat=12,.iTOW=itow,.receiptUs=t,.sequence=seq,.valid=true};
}
static void push(ps_fusion_t *f,uint32_t t,uint32_t seq,float n,float e)
{
    imuShadowSample_t s=sample(t,seq,n,e,0);
    ps_push_imu(f,&s,t);
}
static float fromBits(uint32_t bits)
{
    float v; memcpy(&v,&bits,sizeof(v)); return v;
}

static void testLowG(void)
{
    float matrix[3][3]={{1,0,0},{0,1,0},{0,0,1}};
    float counts[3]={0,0,0};
    imuShadowSample_t imu;
    const float values[]={0.0f,0.004f,0.099f,0.1f,1.0f};
    for (unsigned i=0;i<sizeof(values)/sizeof(values[0]);i++) {
        counts[2]=values[i];
        assert(imuShadowBuild(&imu,matrix,counts,1.0f,0,10000,10000,10000,true,i));
        closeTo(imu.estimatedNeuCmss[2],(values[i]-1)*IMU_SHADOW_GRAVITY_CMSS,.001f);
    }
    counts[2]=33;
    assert(!imuShadowBuild(&imu,matrix,counts,1.0f,0,10000,10000,10000,true,1));
    counts[2]=24; counts[0]=24;
    assert(!imuShadowBuild(&imu,matrix,counts,1.0f,0,10000,10000,10000,true,1));
    counts[0]=fromBits(0x7fc00000U);
    assert(!imuShadowBuild(&imu,matrix,counts,1.0f,0,10000,10000,10000,true,1));
    puts("PASS unloaded/free-fall specific force including zero; upper and nonfinite guards retained");
}

static void testBins(void)
{
    ps_fusion_t f;
    assert(ps_configure(&f,&config));
    uint32_t t=UINT32_MAX-5000;
    push(&f,t,UINT32_MAX-1,0,0);
    push(&f,t+=2000,UINT32_MAX,10,-10);
    push(&f,t+=3000,0,20,-20);
    push(&f,t+=2000,1,30,-30);
    push(&f,t+=4000,2,40,-40);
    assert(f.count==1 && f.coveredUs==1000);
    closeTo(f.queue[0].accel[0],26,0.001f);
    closeTo(f.queue[0].accel[1],-26,0.001f);
    assert(f.queue[0].endUs==t-1000 && f.queue[0].tick==1);
    push(&f,t+=3000,3,50,-50);
    push(&f,t+=3000,4,60,-60);
    push(&f,t+=3000,5,70,-70);
    assert(f.count==2 && f.coveredUs==0);
    closeTo(f.queue[1].accel[0],58.0f,0.001f);
    // Invalid/nonfinite / sequence discontinuity / overflow clear queue immediately.
    push(&f,t+=2000,7,0,0); assert(f.imuFault && f.count==0);
    push(&f,t+=2000,8,fromBits(0x7fc00000U),0); assert(f.imuFault && !f.haveImu);
    assert(ps_configure(&f,&config));
    for (uint32_t i=0;i<=25;i++) push(&f,1000+i*2000,i,0,0);
    assert(f.imuFault && f.count==0);
    ps_config_t bad=config; bad.referenceConfirmed=false;
    assert(!ps_configure(&f,&bad));
    bad=config;bad.declinationEastDeg=fromBits(0x7f800000U);
    assert(!ps_configure(&f,&bad));
    printf("PASS duration-weighted 10 ms bins, boundary split, local/sequence wrap, missing sample, overflow and invalid config\n");
}

static void testClock(void)
{
    ps_fusion_t f;
    assert(ps_configure(&f,&config));
    uint32_t t=UINT32_MAX-40000U,seq=0;
    gpsNativePvt_t g=fix(t,UINT32_MAX,PS_GPS_WEEK_MS-120);
    push(&f,t,seq++,0,0); ps_run(&f,t,&g,false);
    assert(f.haveClock && f.epochUs==t-100000U && f.pending);
    for (unsigned k=1;k<=60;k++) {
        push(&f,t+2000*k,seq++,0,0);
        if (k%5==0) ps_run(&f,t+2000*k,&g,false);
    }
    assert(f.diag.gpsAccepted==1 && f.estimator.started);
    // Next frame across GPS week + micros wrap. 4ms transport variation.
    uint32_t nextReceipt=t+124000U;
    g=fix(nextReceipt,0,0);
    push(&f,t+122000U,seq++,0,0);
    push(&f,t+124000U,seq++,0,0);
    ps_run(&f,nextReceipt,&g,false);
    assert(f.haveClock && f.diag.gpsClockResidualUs==4000);
    assert(f.epochUs==t+20250U); // 120ms true delta, slowly trimmed by 250us
    assert(f.pending);
    for (unsigned k=0;k<3;k++) push(&f,nextReceipt+2000*(k+1),seq++,0,0);
    t=nextReceipt+6000U;ps_run(&f,t,&g,false);
    assert(f.diag.gpsAccepted==2 && f.estimator.started);
    uint32_t mapped=f.epochUs;
    g.sequence++;g.receiptUs=t; // same measurement, different parser publication
    ps_run(&f,t,&g,false);assert(f.diag.gpsAccepted==2 && f.diag.gpsRejected==1 && f.epochUs==mapped);
    g.sequence++;g.iTOW=PS_GPS_WEEK_MS-100; // out-of-order previous epoch
    ps_run(&f,t,&g,false);assert(f.diag.gpsRejected==2 && f.epochUs==mapped);
    g.sequence++;g.iTOW=10000; // receiver clock discontinuity
    ps_run(&f,t,&g,false);assert(!f.haveClock && !f.estimator.started && f.diag.status==PS_GPS_CLOCK);
    g.sequence++;g.iTOW=10100;g.receiptUs=t;
    ps_run(&f,t,&g,false);assert(f.haveClock && f.pending);
    // Bad GPS accuracy invalidates even while IMU healthy.
    g.sequence++;g.hAcc=3001; ps_run(&f,t,&g,true);
    assert(f.diag.status==PS_GPS_QUALITY && !f.haveClock && !f.diag.correction.valid);
    g.sequence++;g.hAcc=800;g.iTOW+=100;ps_run(&f,t,&g,true);
    assert(f.haveClock);
    ps_run(&f,t,NULL,true);assert(f.diag.status==PS_GPS_TIMEOUT && !f.haveClock);
    printf("PASS GPS week/micros/sequence wrap, receipt jitter mapping, duplicate, out-of-order, clock reset, accuracy and loss\n");
}

// Feed real native PVT units and actual RF IMU transform, through wrapper.
// Ideal 100Hz truth with 500Hz IMU observations, 10Hz GPS, 100ms latency,
// deterministic +/-8ms receipt jitter and an irregular estimator service period.
static void testDirection(unsigned axis,unsigned cardinal)
{
    uint32_t base=UINT32_MAX-300000U;
    assert(posholdShadowConfigure(&config));
    setSwitch(false);
    flightModeFlags=ANGLE_MODE;
    rxHealthy=true; rxChannels=true; failsafeActive=false; cosTilt=1.0f;
    const float heading=90.0f*cardinal;
    const float psi=heading*.01745329252f;
    const float a=14.709975f;
    uint32_t epoch=0,nextPoll=10000,seq=0,gseq=0;
    const int jitter[]={0,8000,-6000,4000,-8000};
    gpsValid=false;imuValid=true;
    ps_diag_t d={0};
    for (uint32_t t=0;t<=2000000;t+=2000) {
        float u=t>1000000U?a:0;
        float n=axis==0?u:0,e=axis==1?u:0;
        // Body axes X forward, Y left. RF pure-yaw matrix uses NWU.
        float r[3][3]={{cosf(psi),sinf(psi),0},{-sinf(psi),cosf(psi),0},{0,0,1}};
        float raw[3]={(n*cosf(psi)+e*sinf(psi))/IMU_SHADOW_GRAVITY_CMSS,
                      (n*sinf(psi)-e*cosf(psi))/IMU_SHADOW_GRAVITY_CMSS,1};
        assert(imuShadowBuild(&scriptedImu,r,raw,1.0f,(int16_t)(heading*10),
            base+t,base+t-500U,base+t-1000U,true,seq++));
        posholdShadowCapture(base+t);
        const uint32_t expectedReceipt=epoch+100000U+(uint32_t)jitter[(epoch/100000U)%5U];
        if (t>=expectedReceipt) {
            scriptedGps=fix(base+t,gseq++,(PS_GPS_WEEK_MS-500U+epoch/1000U)%PS_GPS_WEEK_MS);
            float elapsed=epoch>1000000U?(float)(epoch-1000000U)*1e-6f:0;
            const float p=.5f*a*elapsed*elapsed,v=a*elapsed;
            // Independent local meters/degree values near 40N: ~111034.6m, 85393.9m.
            if (axis==0) {
                scriptedGps.lat+=(int32_t)lrintf(p/1.110346f);
                scriptedGps.velN=(int32_t)lrintf(v*10.0f);
            } else {
                scriptedGps.lon+=(int32_t)lrintf(p/.853939f);
                scriptedGps.velE=(int32_t)lrintf(v*10.0f);
            }
            gpsValid=true;epoch+=100000U;
        }
        if (t>=500000U) setSwitch(true);
        if (t>=nextPoll) {
            posholdShadowUpdate(base+t);
            const uint32_t periods[]={9000,11000,10000};
            nextPoll+=periods[(nextPoll/1000U)%3U];
        }
    }
    posholdShadowUpdate(base+2000000U);
    assert(posholdShadowGetDiagnostics(base+2000000U,&d));
    assert(d.correction.valid && d.gpsAccepted>=17 && d.bins==200);
    float pos=d.position[axis],vel=d.velocity[axis];
    closeTo(pos,.5f*a,3.0f);closeTo(vel,a,3.0f);
    closeTo(d.position[1-axis],0,0.2f);
    closeTo(d.velocity[1-axis],0,0.2f);
    assert((axis==0?d.correction.north:d.correction.east)<-0.5f);
    const int pitch[2][4]={{-1,0,1,0},{0,-1,0,1}};
    const int roll[2][4]={{0,1,0,-1},{-1,0,1,0}};
    int ps=pitch[axis][cardinal],rs=roll[axis][cardinal];
    assert(ps?d.correction.pitch*ps>.5f:fabsf(d.correction.pitch)<.1f);
    assert(rs?d.correction.roll*rs>.5f:fabsf(d.correction.roll)<.1f);
    assert(hypotf(d.correction.pitch,d.correction.roll)<=15.001f);
    printf("PASS drift=%s heading=%.0f pos=%.2fcm vel=%.2fcm/s pitch=%+.2f roll=%+.2f GPS=%u bins=%u\n",
        axis==0?"N":"E",(double)heading,(double)pos,(double)vel,(double)d.correction.pitch,
        (double)d.correction.roll,d.gpsAccepted,d.bins);
    int32_t log[8];posholdShadowReadLog(base+2000000U,log);
    assert(log[4]&PS_LOG_CORRECTION_VALID);
    assert(log[4]&PS_LOG_PILOT_ANGLE_VALID);
    closeTo((float)log[2]*.01f,d.correction.roll,.011f);
    closeTo((float)log[3]*.01f,d.correction.pitch,.011f);
    assert(log[5]>=0 && log[5]<=30000);
    setSwitch(false); // logger immediately masks stale held correction
    assert(posholdShadowGetDiagnostics(base+2000000U,&d) && !d.correction.valid);
    posholdShadowReadLog(base+2000000U,log);
    assert(!(log[4]&PS_LOG_CORRECTION_VALID) && log[2]==0 && log[3]==0);
    assert(!posholdShadowGetDiagnostics(base+2040000U,&d) && !d.correction.valid);
}

static void testCoordinates(void)
{
    ps_fusion_t f;
    ps_config_t c=config;c.gpsDelayUs=0;c.declinationEastDeg=90.0f;
    assert(ps_configure(&f,&c));
    uint32_t t=1000000,seq=1;
    gpsNativePvt_t g=fix(t,1,1000);g.lon=1799999999;
    push(&f,t,seq++,10,0);ps_run(&f,t,&g,false);
    for (unsigned i=1;i<=50;i++) {
        push(&f,t+2000*i,seq++,10,0);
        if (i%5==0) ps_run(&f,t+2000*i,&g,false);
    }
    closeTo(f.diag.acceleration[0],0,.001f);
    closeTo(f.diag.acceleration[1],10,.001f);
    closeTo(f.diag.headingDeg,90,.001f);
    t+=100000;
    g=fix(t,2,1100);g.lat++;g.lon=-1799999998;g.velN=123;g.velE=-456;
    ps_run(&f,t,&g,false);
    assert(f.pending);
    closeTo(f.pendingGps.p[0],1.110346f,.002f);
    closeTo(f.pendingGps.p[1],3*.853939f,.002f);
    closeTo(f.pendingGps.v[0],12.3f,.001f);
    closeTo(f.pendingGps.v[1],-45.6f,.001f);
    sh_state k;sh_reset(&k);float invalid[2]={fromBits(0x7fc00000U),0};
    sh_gps observation={.valid=true};
    assert(!sh_step(&k,0,invalid,true,&observation) && !k.started);
    printf("PASS declination rotation, centimeter precision, dateline and native Doppler units, fast-math invalid input\n");
}

static void testTimeouts(void)
{
    ps_fusion_t f;
    assert(ps_configure(&f,&config));
    uint32_t t=1000000,seq=1;
    gpsNativePvt_t g=fix(t,1,1000);
    // First fix anchors local position; a repeated snapshot is not a new observation.
    for (unsigned i=0;i<=250;i++) {
        push(&f,t+2000*i,seq++,0,0);
        if (i%5==0) ps_run(&f,t+2000*i,&g,true);
        if (i==100) assert(f.estimator.started && f.diag.correction.valid && f.diag.gpsAccepted==1);
    }
    assert(!f.estimator.started && !f.diag.correction.valid && f.diag.gpsAccepted==1);
    g=fix(t+502000,2,1502);
    push(&f,t+502000,seq++,0,0);ps_run(&f,t+502000,&g,true);
    for (unsigned i=1;i<=10;i++) {
        push(&f,t+502000+2000*i,seq++,0,0);
        if (i%5==0) ps_run(&f,t+502000+2000*i,&g,true);
    }
    assert(f.estimator.started && f.diag.gpsAccepted==2);
    // MAG loss immediately invalidates and prevents old GPS reuse.
    imuShadowSample_t bad=sample(t+524000,seq++,0,0,0);
    bad.magCorrectionAvailable=false;
    ps_push_imu(&f,&bad,bad.attitudeUs);
    ps_diag_t d;assert(!ps_get_diag(&f,bad.attitudeUs,&d)&&!d.correction.valid);
    ps_run(&f,bad.attitudeUs,&g,true);
    assert(!f.estimator.started && f.diag.status==PS_IMU_FAULT);
    printf("PASS GPS measurement timeout, recovery on fresh epoch, immediate MAG loss invalidation\n");
}

static void testModeIds(void)
{
    const box_t *box=findBoxByPermanentId(58);
    assert(box && box->boxId==BOXPOSHOLDSHADOW && strcmp(box->boxName,"GPS POSITION HOLD")==0);
    assert(BOXPOSHOLDSHADOW==32 && BOXUSER4==31 && sizeof(boxBitmask_t)==8);
    assert(!strcmp(debugModeNames[DEBUG_POSHOLD_SHADOW],"POSHOLD_SHADOW"));
    modeActivationConditions_SystemArray[0]=(modeActivationCondition_t){
        .modeId=BOXPOSHOLDSHADOW,.auxChannelIndex=1,.range={60,100}};
    // Even an invalid linked ARM condition must not be evaluated.
    modeActivationConditions_SystemArray[1]=(modeActivationCondition_t){
        .modeId=BOXARM,.linkedTo=BOXPOSHOLDSHADOW};
    modeActivationConditions_SystemArray[2]=(modeActivationCondition_t){
        .modeId=BOXPOSHOLDSHADOW,.linkedTo=BOXARM};
    pinioBoxConfig_t noPins;
    memset(&noPins,PERMANENT_ID_NONE,sizeof(noPins));pinioBoxInit(&noPins);
    analyzeModeActivationConditions();
    rcInput[CONTROL_CHANNEL_COUNT+1]=1500; updateActivatedModes();
    assert(!IS_RC_MODE_ACTIVE(BOXPOSHOLDSHADOW) && !IS_RC_MODE_ACTIVE(BOXARM));
    rcInput[CONTROL_CHANNEL_COUNT+1]=1950; updateActivatedModes();
    assert(!IS_RC_MODE_ACTIVE(BOXPOSHOLDSHADOW) && !IS_RC_MODE_ACTIVE(BOXARM));
    pinioBoxConfig_t pc;
    memset(&pc,PERMANENT_ID_NONE,sizeof(pc));pc.permanentId[0]=58;
    pinioBoxInit(&pc);pinioWrites=0;pinioBoxUpdate(1000000);
    assert(pinioWrites==0);
    rcInput[CONTROL_CHANNEL_COUNT+1]=1500; updateActivatedModes();
    assert(!IS_RC_MODE_ACTIVE(BOXPOSHOLDSHADOW));
    memset(modeActivationConditions_SystemArray,0,sizeof(modeActivationConditions_SystemArray));
    analyzeModeActivationConditions();setSwitch(false);
    assert(holdAuxState(0,1700,2100,CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,true)==HOLD_AUX_INVALID);
    float *v=&rcInput[CONTROL_CHANNEL_COUNT+1];
    *v=1700; assert(holdAuxState(2,1700,2100,CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,true)==HOLD_AUX_ON);
    *v=2100; assert(holdAuxState(2,1700,2100,CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,true)==HOLD_AUX_ON);
    *v=2101; assert(holdAuxState(2,1700,2100,CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,true)==HOLD_AUX_OFF);
    assert(holdAuxState(2,2100,1700,CONTROL_CHANNEL_COUNT,MAX_AUX_CHANNEL_COUNT,rxRuntimeState.channelCount,rcInput,true)==HOLD_AUX_INVALID);
    puts("PASS legacy mode inert, CLI inclusive AUX range, invalid/disabled rejection and linked ARM isolation");
}

static uint32_t gateTime,gateSeq;
static void gateCapture(unsigned samples)
{
    for (unsigned i=0;i<samples;i++) {
        gateTime+=2000;scriptedImu=sample(gateTime,++gateSeq,0,0,0);
        posholdShadowCapture(gateTime);
        if (gateTime%100000U==0) scriptedGps=fix(gateTime,scriptedGps.sequence+1,
            (scriptedGps.iTOW+100U)%PS_GPS_WEEK_MS);
    }
}
static void gateStep(unsigned ticks)
{
    for (unsigned j=0;j<ticks;j++) {
        gateCapture(5);
        posholdShadowUpdate(gateTime);
    }
}
static void testGateAndLog(void)
{
    assert(posholdShadowConfigure(&config));
    gateTime=1000000;gateSeq=1;
    imuValid=gpsValid=true;rxHealthy=rxChannels=true;failsafeActive=false;
    flightModeFlags=ANGLE_MODE;cosTilt=1;armingFlags=0;
    scriptedGps=fix(gateTime,1,1000);
    scriptedImu=sample(gateTime,gateSeq,0,0,0);posholdShadowCapture(gateTime);
    assert(!posholdShadowUpdateCheck(gateTime,0));
    assert(posholdShadowUpdateCheck(gateTime,PS_PERIOD_US));
    gateCapture(5); assert(posholdShadowUpdateCheck(gateTime,0));
    setSwitch(true); // switch high at boot is not enough
    gateStep(30);
    int32_t log[8];posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_ESTIMATE_VALID);assert(log[4]&PS_LOG_NEED_OFF);
    assert(!(log[4]&PS_LOG_REQUEST));
    setSwitch(false);gateStep(1);
    posholdShadowReadLog(gateTime,log);assert(log[4]&PS_LOG_READY);
    setSwitch(true);gateStep(1);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_REQUEST);assert(!(log[4]&PS_LOG_CORRECTION_VALID)); // captures target first tick
    gateStep(1);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_CORRECTION_VALID);
    // Actual level mode math: 50 deg limit, 30% expo, trim +1 roll/-2 pitch.
    deflection[0]=.6f;deflection[1]=-.4f;
    posholdShadowReadLog(gateTime,log);
    closeTo((float)log[0]*.01f,50*(.6f*.7f+.216f*.3f)+1,.011f);
    closeTo((float)log[1]*.01f,50*(-.4f*.7f-.064f*.3f)-2,.011f);
    assert(log[4]&PS_LOG_LARGE_STICK);assert(log[4]&PS_LOG_CORRECTION_VALID);
    flightModeFlags=0;posholdShadowReadLog(gateTime,log);
    assert(!(log[4]&PS_LOG_PILOT_ANGLE_VALID) && log[0]==0 && log[1]==0);
    flightModeFlags=ANGLE_MODE;
    // RX invalid immediately masks log; returning signal with switch high is latched off.
    rxChannels=false;posholdShadowReadLog(gateTime,log);
    assert(!(log[4]&PS_LOG_CORRECTION_VALID) && log[3]==0);
    gateStep(1);rxChannels=true;gateStep(3);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_NEED_OFF);assert(!(log[4]&PS_LOG_REQUEST));
    setSwitch(false);gateStep(1);setSwitch(true);gateStep(2);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_CORRECTION_VALID);
    // Switched rescue inhibits without modifying resolved flight mode.
    flightModeFlags=RESCUE_MODE;gateStep(1);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_CONFLICT);assert(!(log[4]&PS_LOG_CORRECTION_VALID));assert(flightModeFlags==RESCUE_MODE);
    flightModeFlags=ANGLE_MODE;gateStep(2);posholdShadowReadLog(gateTime,log);assert(log[4]&PS_LOG_NEED_OFF);
    setSwitch(false);gateStep(1);setSwitch(true);gateStep(2);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_CORRECTION_VALID);
    // Loss of GPS suppresses corrections; healthy recovery does not require toggle.
    gpsValid=false;gateStep(1);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_RECOVERING);assert(!(log[4]&(PS_LOG_NEED_OFF|PS_LOG_CORRECTION_VALID)));
    gpsValid=true;gateStep(25);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_ESTIMATE_VALID);assert(!(log[4]&PS_LOG_REQUEST));
    gateStep(55);posholdShadowReadLog(gateTime,log);
    assert(log[4]&PS_LOG_CORRECTION_VALID);assert(!(log[4]&PS_LOG_RECOVERING));
    posholdShadowReadLog(gateTime+40000,log);
    assert(!(log[4]&PS_LOG_ESTIMATE_VALID) && !(log[4]&PS_LOG_CORRECTION_VALID) && log[5]==-1);
    deflection[0]=deflection[1]=0;
    puts("PASS boot-high lockout, off/on capture, large-stick annotation, angle target/expo/trim, RX/rescue lockout, GPS auto recovery and stale log");
}

static void testHypotheticalController(void)
{
    ps_config_t c=config;
    c.referenceConfirmed=false; c.provisionalDiagnostics=true; c.provisionalControllerLog=true;
    assert(posholdShadowConfigure(&c));
    gateTime=1000000; gateSeq=1;
    imuValid=gpsValid=rxHealthy=rxChannels=true; failsafeActive=false;
    flightModeFlags=0; armingFlags=0;
    scriptedGps=fix(gateTime,1,1000);
    scriptedImu=sample(gateTime,gateSeq,0,0,0); posholdShadowCapture(gateTime);
    int32_t out[PH_LOG_COUNT]; ps_diag_t d;
    setSwitch(true); gateStep(30);
    posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_FLAGS]&PH_LOG_ESTIMATE);
    assert((out[PH_CTRL_FLAGS]&(PH_CTRL_PROVISIONAL|PH_CTRL_NEED_OFF))==(PH_CTRL_PROVISIONAL|PH_CTRL_NEED_OFF));
    assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    setSwitch(false); gateStep(1); setSwitch(true); gateStep(1);
    posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_TARGET); assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    gateStep(1);
    assert(posholdShadowGetDiagnostics(gateTime,&d) && d.hypothetical.valid && !d.correction.valid);
    posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_VALID);
    assert(out[PH_CTRL_TARGET_N]==lrintf(d.hypotheticalTarget[0]*10));
    assert(out[PH_CTRL_ROLL]==lrintf(d.hypothetical.roll*100));
    assert(hypotf(d.hypothetical.roll,d.hypothetical.pitch)<=15.001f);
    int32_t debug[8]; posholdShadowReadLog(gateTime,debug); assert(!(debug[4]&PS_LOG_CORRECTION_VALID));
    setSwitch(false); posholdShadowReadFusionLog(gateTime,out);
    assert(!(out[PH_CTRL_FLAGS]&(PH_CTRL_REQUEST|PH_CTRL_TARGET|PH_CTRL_VALID)));
    assert(out[PH_CTRL_ROLL]==0 && out[PH_CTRL_PITCH]==0);
    gateStep(1); setSwitch(true); gateStep(2);
    rxChannels=false; posholdShadowReadFusionLog(gateTime,out);
    assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    gateStep(1); rxChannels=true; gateStep(3);
    posholdShadowReadFusionLog(gateTime,out); assert(out[PH_CTRL_FLAGS]&PH_CTRL_NEED_OFF);
    setSwitch(false); gateStep(1); setSwitch(true); gateStep(2);
    posholdShadowReadFusionLog(gateTime+40000,out); assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    gpsValid=false; gateStep(1); gpsValid=true; gateStep(25);
    posholdShadowReadFusionLog(gateTime,out); assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_RECOVERING);
    gateStep(55);posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_VALID);
    assert(!(out[PH_CTRL_FLAGS]&(PH_CTRL_RECOVERING|PH_CTRL_NEED_OFF)));
    puts("PASS hypothetical-only controller: switch capture, no certified corrections, immediate masking, RX lockout and GPS recovery");
}

static void testShadowSchedulerCatchUp(void)
{
    ps_config_t c=config;
    c.referenceConfirmed=false; c.provisionalDiagnostics=true; c.provisionalControllerLog=true;
    assert(posholdShadowConfigure(&c));
    gateTime=1000000; gateSeq=1;
    imuValid=gpsValid=rxHealthy=rxChannels=true; failsafeActive=false;
    flightModeFlags=0; armingFlags=0;
    scriptedGps=fix(gateTime,1,1000);
    scriptedImu=sample(gateTime,gateSeq,0,0,0); posholdShadowCapture(gateTime);
    setSwitch(false); gateStep(30); setSwitch(true); gateStep(2);
    ps_diag_t before,after;
    int32_t out[PH_LOG_COUNT];
    assert(posholdShadowGetDiagnostics(gateTime,&before) && before.hypothetical.valid);
    // Match field failure: stale published bin (>30ms), fresh IMU,
    // oldest queued bin still within the pre-existing 30ms backlog limit.
    gateCapture(16); // 32ms without servicing fusion
    posholdShadowReadFusionLog(gateTime,out);
    assert(!(out[PH_FLAGS]&PH_LOG_ESTIMATE) && !(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_REQUEST);
    posholdShadowUpdate(gateTime);
    assert(posholdShadowGetDiagnostics(gateTime,&after) && after.hypothetical.valid && !after.correction.valid);
    assert(after.resets==before.resets && after.tick==before.tick+3);
    assert(after.hypotheticalTargetValid && after.hypotheticalTarget[0]==before.hypotheticalTarget[0] &&
        after.hypotheticalTarget[1]==before.hypotheticalTarget[1]);
    posholdShadowReadFusionLog(gateTime,out);
    assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_NEED_OFF) && (out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    // True stale queue: reset, mask, and auto-recover.
    gateCapture(21); posholdShadowUpdate(gateTime);
    assert(!posholdShadowGetDiagnostics(gateTime,&after) && !after.hypothetical.valid);
    assert(after.resets>before.resets);
    gateStep(30); posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_FLAGS]&PH_LOG_ESTIMATE);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_RECOVERING);
    assert(!(out[PH_CTRL_FLAGS]&(PH_CTRL_VALID|PH_CTRL_NEED_OFF)));
    gateStep(50);
    assert(posholdShadowGetDiagnostics(gateTime,&after) && after.hypothetical.valid);
    // Missing IMU sample while switch held: recovery timer restarts after a repeat fault.
    imuValid=false; gateCapture(1); posholdShadowUpdate(gateTime);
    imuValid=true; gateStep(30); posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_FLAGS]&PH_LOG_ESTIMATE);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_RECOVERING);
    assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    imuValid=false;gateStep(1);imuValid=true;gateStep(30);
    posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_RECOVERING);
    assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    gateStep(50);assert(posholdShadowGetDiagnostics(gateTime,&after) && after.hypothetical.valid);
    // Field failure #2: new switch engagement with fresh IMU backlog but
    // stale published state. Process queued bins first; capture newest state.
    setSwitch(false); gateStep(1);
    assert(posholdShadowGetDiagnostics(gateTime,&before));
    gateCapture(16); setSwitch(true);
    posholdShadowReadFusionLog(gateTime,out);
    assert(!(out[PH_FLAGS]&PH_LOG_ESTIMATE) && !(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
    posholdShadowUpdate(gateTime); posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_FLAGS]&PH_LOG_ESTIMATE);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_REQUEST);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_TARGET);
    assert(!(out[PH_CTRL_FLAGS]&(PH_CTRL_NEED_OFF|PH_CTRL_VALID)));
    assert(posholdShadowGetDiagnostics(gateTime,&after) && after.hypotheticalTargetValid);
    assert(after.tick-before.tick>=3 && after.tick-before.tick<=4 && after.resets==before.resets && !after.correction.valid);
    assert(gateTime-after.binEndUs<=PS_PERIOD_US);
    assert(after.hypotheticalTarget[0]==after.position[0] && after.hypotheticalTarget[1]==after.position[1]);
    gateStep(1);
    assert(posholdShadowGetDiagnostics(gateTime,&after) && after.hypothetical.valid);
    // A genuinely stale queue rejects immediate engagement, not the pilot request.
    setSwitch(false); gateStep(1); gateCapture(21); setSwitch(true);
    posholdShadowUpdate(gateTime); posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_RECOVERING);
    assert(!(out[PH_CTRL_FLAGS]&(PH_CTRL_REQUEST|PH_CTRL_VALID)));
    gateStep(30); posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_FLAGS]&PH_LOG_ESTIMATE);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_RECOVERING);
    // OFF cancels pending recovery.
    setSwitch(false);gateStep(80);posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_READY);
    assert(!(out[PH_CTRL_FLAGS]&(PH_CTRL_REQUEST|PH_CTRL_VALID|PH_CTRL_RECOVERING)));
    // Navigation unavailable at initial request: wait, then capture new target.
    gpsValid=false;setSwitch(true);gateStep(1);
    gpsValid=true;gateStep(30);posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_RECOVERING);
    bool captured=false;
    for (unsigned k=0;k<60;k++) {
        gateStep(1);posholdShadowReadFusionLog(gateTime,out);
        if (out[PH_CTRL_FLAGS]&PH_CTRL_REQUEST) {
            assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_SLEWING));
            assert(out[PH_CTRL_FLAGS]&PH_CTRL_TARGET);
            assert(!(out[PH_CTRL_FLAGS]&PH_CTRL_VALID));
            assert(posholdShadowGetDiagnostics(gateTime,&after));
            assert(after.position[0]==after.hypotheticalTarget[0] &&
                   after.position[1]==after.hypotheticalTarget[1]);
            captured=true;break;
        }
    }
    assert(captured);
    gateStep(1);assert(posholdShadowGetDiagnostics(gateTime,&after) && after.hypothetical.valid);
    // RX loss during recovery requires a deliberate OFF/ON, even after GPS returns.
    gpsValid=false;gateStep(1);rxHealthy=false;gateStep(1);
    rxHealthy=true;gpsValid=true;gateStep(80);posholdShadowReadFusionLog(gateTime,out);
    assert(out[PH_CTRL_FLAGS]&PH_CTRL_NEED_OFF);
    assert(!(out[PH_CTRL_FLAGS]&(PH_CTRL_REQUEST|PH_CTRL_VALID|PH_CTRL_RECOVERING)));
    puts("PASS scheduler catch-up, stale queue and repeated IMU/GPS fault recovery, target recapture, switch cancellation, RX lockout");
}

static void testProvisionalAndDelay(void)
{
    // Start with first PVT already 64ms old, 100Hz service and 500Hz IMU.
    // Exercise 0 and 300ms latency, receipt jitter and uint32 clock wrap.
    for (unsigned pass=0;pass<2;pass++) {
        posholdShadowConfig_System=(posholdShadowConfig_t){
            .gps_delay_ms=pass?300:0,.reserved_velocity_noise=5,.declination_deg=0,
            .position_p=30,.position_i=30,.position_d=30,.position_a=30,.max_angle=25,.brake_max_angle=45,.brake_exit_speed=20,.legacy_slew_max_speed=650,.slew_max_speed_x10=65,.slew_deadband=2};
        posholdShadowInit();
        uint32_t t=UINT32_MAX-600000U;
        uint32_t seq=1;
        imuValid=gpsValid=true;
        setSwitch(true);
        scriptedGps=fix(t-64000U,100,2000);
        unsigned epoch=1;
        const int jitter[]={0,8000,-6000,4000,-8000};
        uint32_t nextReceipt=t-64000U+100000U+(uint32_t)jitter[1];
        ps_diag_t d;
        for (unsigned k=0;k<=1500;k++) {
            uint32_t now=t+k*2000U;
            scriptedImu=sample(now,seq++,12.0f,-7.0f,0);
            posholdShadowCapture(now);
            if ((int32_t)(now-nextReceipt)>=0) {
                scriptedGps=fix(now,100+epoch,2000+epoch*100U);
                ++epoch;
                nextReceipt=t-64000U+epoch*100000U+(uint32_t)jitter[epoch%5];
            }
            if (k%5==0) posholdShadowUpdate(now);
            if (k==500) setSwitch(false);
            if (k==505) setSwitch(true);
        }
        uint32_t end=t+3000000U;
        assert(posholdShadowGetDiagnostics(end,&d) && !d.correction.valid);
        assert(d.gpsRejected==0 && d.resets==0 && d.gpsAccepted>=28);
        int32_t out[PH_LOG_COUNT];
        posholdShadowReadFusionLog(end,out);
        assert((out[PH_FLAGS] & (PH_LOG_ESTIMATE|PH_LOG_IMU|PH_LOG_BIN|PH_LOG_CLOCK|PH_LOG_PROVISIONAL|PH_LOG_CONFIGURED)) ==
            (PH_LOG_ESTIMATE|PH_LOG_IMU|PH_LOG_BIN|PH_LOG_CLOCK|PH_LOG_PROVISIONAL|PH_LOG_CONFIGURED));
        assert(out[PH_IMU_N]==120 && out[PH_IMU_E]==-70 && out[PH_ACC_N]==120 && out[PH_ACC_E]==-70);
        assert(out[PH_IMU_AGE]==0 && out[PH_GPS_AGE]>=0 && out[PH_RESETS]==0);
        assert(out[PH_POS_N]==lrintf(d.position[0]*10.0f) && out[PH_VEL_N]==lrintf(d.velocity[0]*10.0f));
        posholdShadowReadFusionLog(end+40000U,out);
        assert(!(out[PH_FLAGS] & (PH_LOG_ESTIMATE|PH_LOG_IMU|PH_LOG_BIN)) && out[PH_IMU_AGE]==-1);
    }
    assert(!posholdShadowConfigure(NULL));
    int32_t out[PH_LOG_COUNT];posholdShadowReadFusionLog(0,out);
    assert(!(out[PH_FLAGS] & PH_LOG_CONFIGURED));
    puts("PASS provisional estimator and logging, 0/300ms startup/wrap and clock jitter, actual IMU/bin/state log, stale and disabled validity");
}

static void testBetaflightGpsHold(void)
{
    closeTo(sh_gps_accuracy_r(800,1000,160,1600),160,.01f);
    closeTo(sh_gps_accuracy_r(3000,1000,160,1600),480,.01f);
    closeTo(sh_gps_accuracy_r(20000,1000,160,1600),1600,.01f);
    closeTo(sh_gps_accuracy_r(600,300,200,2000),400,.01f);
    sh_state s; sh_reset(&s);
    const float zero[2]={0,0};
    sh_gps g={.tick=UINT32_MAX-4U,.p={100,-50},.v={10,0},
        .positionVariance=160,.velocityVariance=200,.holdTicks=10,.valid=true};
    assert(sh_step(&s,g.tick,zero,true,&g));
    const float first=kalmanGetPositionVariance(&s.k[0]);
    for (unsigned i=1;i<10;i++) assert(sh_step(&s,g.tick+i,zero,true,NULL));
    const float held=kalmanGetPositionVariance(&s.k[0]);
    assert(held<first);
    assert(sh_step(&s,g.tick+10U,zero,true,NULL));
    // At the hold boundary: identical to a predict-only copy.
    sh_state copy=s;
    kalmanUpdateAcceleration(&copy.k[0],0,1500);kalmanPredict(&copy.k[0],.01f);
    assert(sh_step(&s,g.tick+11U,zero,true,NULL));
    closeTo(s.k[0].P[0][0],copy.k[0].P[0][0],.001f);
    closeTo(s.k[0].x[0],copy.k[0].x[0],.001f);
    assert(s.lastGps==g.tick);
    for (unsigned i=12;i<=50;i++) assert(sh_step(&s,g.tick+i,zero,true,NULL));
    assert(!sh_step(&s,g.tick+51U,zero,true,NULL));
    puts("PASS Betaflight GPS R scaling, hold interval, predict-only after expiry, tick wrap and hard timeout");
}
static void testBraking(void)
{
    sh_state s; sh_reset(&s); s.started=true;
    sh_gains_t gains; assert(sh_make_gains(&config.tuning,&gains));
    s.k[0].x[0]=100; s.k[0].x[1]=100;
    assert(!sh_control(&s,true,true,0,&gains).valid && s.braking);
    s.k[0].x[0]=130;
    sh_output o=sh_control(&s,true,true,0,&gains);
    assert(o.valid && o.north<0 && s.braking && s.target[0]==130 && s.integral[0]==0);
    s.k[0].x[0]=150; s.k[0].x[1]=5;
    assert(sh_control(&s,true,true,0,&gains).valid && !s.braking && s.target[0]==150);
    s.k[0].x[0]=200;s.k[0].x[1]=0;
    assert(sh_control(&s,true,true,0,&gains).north<0 && s.target[0]==150);
    (void)sh_control(&s,false,false,0,&gains);
    s.k[0].x[1]=100;
    (void)sh_control(&s,true,true,0,&gains);
    s.k[0].x[1]=-30;
    assert(sh_control(&s,true,true,0,&gains).valid && s.braking);
    for (unsigned i=0;i<250;i++) {
        s.k[0].x[1]=300;
        assert(sh_control(&s,true,true,0,&gains).valid && s.braking);
    }
    o=sh_control(&s,true,true,0,&gains);
    closeTo(hypotf(o.north,o.east),45,.0001f);
    s.k[0].x[1]=0;s.k[1].x[1]=30;
    assert(sh_control(&s,true,true,0,&gains).valid && s.braking);
    s.k[1].x[1]=19;
    assert(sh_control(&s,true,true,0,&gains).valid && !s.braking);
    (void)sh_control(&s,false,false,0,&gains);assert(!s.engaged && !s.braking);
    puts("PASS braking: fixed total speed, independent cap, no timeout or reversal exit, moving anchor");

}
static void testSlew(void)
{
    sh_state s; sh_reset(&s); s.started=true;
    sh_gains_t g; assert(sh_make_gains(&config.tuning,&g));
    const float forward[2]={1,0}, right[2]={0,1}, diagonal[2]={1,1}, zero[2]={0,0}, dead[2]={.01f,0};
    assert(!sh_control_stick(&s,true,true,0,&g,dead).valid && !s.slewing);
    sh_output o=sh_control_stick(&s,true,true,0,&g,forward);
    assert(o.valid && s.slewing && o.north>0 && !s.braking);
    closeTo(s.targetVelocity[0],650,.01f);
    closeTo(s.targetVelocity[1],0,.01f);
    o=sh_control_stick(&s,true,true,90,&g,forward);
    closeTo(s.targetVelocity[0],0,.01f);
    closeTo(s.targetVelocity[1],650,.01f);
    o=sh_control_stick(&s,true,true,90,&g,right);
    closeTo(s.targetVelocity[0],-650,.01f);
    o=sh_control_stick(&s,true,true,0,&g,diagonal);
    closeTo(hypotf(s.targetVelocity[0],s.targetVelocity[1]),650,.01f);
    s.k[0].x[1]=100;s.integral[0]=20;
    o=sh_control_stick(&s,true,true,0,&g,zero);
    assert(o.valid && s.braking && !s.slewing && o.north<0 && s.integral[0]==20);
    o=sh_control_stick(&s,true,true,0,&g,right);
    assert(o.valid && s.slewing && !s.braking);
    s.k[0].x[1]=10;s.k[0].x[0]=123;
    o=sh_control_stick(&s,true,true,0,&g,zero);
    assert(o.valid && !s.braking && !s.slewing && s.target[0]==123);
    (void)sh_control_stick(&s,false,true,0,&g,forward);
    assert(!s.engaged && !s.slewing && !s.braking);
    puts("PASS slew: heading rotation, vector speed cap, deadband, brake/hold transitions, frozen I");
}
static void testTuning(void)
{
    // Version-0 PG prefix is 8 bytes. pgLoad copies that prefix over
    // defaults, preserving old settings without overwriting new defaults.
    _Static_assert(offsetof(posholdShadowConfig_t,position_p)==8,"legacy PG layout changed");
    _Static_assert(offsetof(posholdShadowConfig_t,bench_enable)==14,"old PG padding must not enable bench");
    assert(pgResetTemplate_posholdShadowConfig.bench_enable==0);
    _Static_assert(offsetof(posholdShadowConfig_t,reserved_flight_enable)==16,"v0.8 padding must not enable flight");
    _Static_assert(offsetof(posholdShadowConfig_t,brake_max_angle)==18,"legacy v0.9 PG prefix");
    const posholdShadowConfig_t legacy={.gps_delay_ms=123,
        .reserved_velocity_noise=17,.declination_deg=-3};
    posholdShadowConfig_t cfg=pgResetTemplate_posholdShadowConfig;
    memcpy(&cfg,&legacy,offsetof(posholdShadowConfig_t,position_p));
    assert(cfg.gps_delay_ms==123 && cfg.reserved_velocity_noise==17 &&
        cfg.declination_deg==-3 && cfg.position_p==30 && cfg.position_i==30 &&
        cfg.position_d==10 && cfg.position_a==10 && cfg.max_angle==25);
    sh_tuning_t t={.p=30,.i=30,.d=30,.a=30,.maxAngle=25,.brakeMaxAngle=45,.brakeExitSpeed=20,.slewMaxSpeed=650,.slewDeadband=2};
    sh_gains_t g;
    assert(sh_make_gains(&t,&g));
    closeTo(g.kp,.12f,.000001f);closeTo(g.ki,.0051f,.000001f);
    closeTo(g.kd,.3f,.000001f);closeTo(g.ka,.045f,.000001f);
    closeTo(g.drag,.01f,.000001f);closeTo(g.maxAngle,25,.000001f);
    sh_state s;sh_reset(&s);s.started=s.engaged=true;
    s.target[0]=100;s.target[1]=100;
    sh_output o=sh_control(&s,true,true,0,&g);
    closeTo(o.north,12.0051f,.0001f);closeTo(o.east,12.0051f,.0001f);
    t.maxAngle=15;assert(sh_make_gains(&t,&g));
    o=sh_control(&s,true,true,90,&g);
    closeTo(hypotf(o.pitch,o.roll),15,.0001f);
    // Each slider independently controls its corresponding term.
    t=(sh_tuning_t){.p=15,.maxAngle=25,.brakeMaxAngle=45,.brakeExitSpeed=20,.slewMaxSpeed=650,.slewDeadband=2};assert(sh_make_gains(&t,&g));
    sh_reset(&s);s.started=s.engaged=true;s.target[0]=100;
    closeTo(sh_control(&s,true,true,0,&g).north,6,.0001f);
    t=(sh_tuning_t){.i=30,.maxAngle=25,.brakeMaxAngle=45,.brakeExitSpeed=20,.slewMaxSpeed=650,.slewDeadband=2};assert(sh_make_gains(&t,&g));
    s.integral[0]=99;
    closeTo(sh_control(&s,true,true,0,&g).north,.51f,.0001f);
    t=(sh_tuning_t){.d=15,.maxAngle=25,.brakeMaxAngle=45,.brakeExitSpeed=20,.slewMaxSpeed=650,.slewDeadband=2};assert(sh_make_gains(&t,&g));
    s.k[0].x[1]=100;
    closeTo(sh_control(&s,true,true,0,&g).north,-14.75f,.0001f);
    t=(sh_tuning_t){.a=15,.maxAngle=25,.brakeMaxAngle=45,.brakeExitSpeed=20,.slewMaxSpeed=650,.slewDeadband=2};assert(sh_make_gains(&t,&g));
    s.k[0].x[2]=100;
    closeTo(sh_control(&s,true,true,0,&g).north,-2.25f,.0001f);
    t=(sh_tuning_t){.d=1,.maxAngle=25,.brakeMaxAngle=45,.brakeExitSpeed=20,.slewMaxSpeed=650,.slewDeadband=2};assert(sh_make_gains(&t,&g));
    closeTo(g.drag,.005f,.000001f);
    t.d=0;assert(sh_make_gains(&t,&g));closeTo(g.drag,0,0);
    o=sh_control(&s,true,true,0,&g);assert(o.valid&&o.north==0&&o.east==0);
    t.maxAngle=0;assert(!sh_make_gains(&t,&g));t.maxAngle=51;assert(!sh_make_gains(&t,&g));
    t.maxAngle=25;t.p=201;assert(!sh_make_gains(&t,&g));
    ps_config_t bad=config;bad.tuning.maxAngle=0;ps_fusion_t f;
    assert(!ps_configure(&f,&bad));
    puts("PASS append-only PG defaults, independent configurable P/I/D/A, zero and bounded drag, angle clamp and invalid settings");
}

static void testTuningAdapter(void)
{
    // Actual PG -> posholdShadowInit -> estimator -> controller, including
    // navigation auto-recovery; zero gains must not be treated as defaults.
    for (unsigned pass=0;pass<2;pass++) {
        posholdShadowConfig_System=pgResetTemplate_posholdShadowConfig;
        posholdShadowConfig_System.position_p=0;
        posholdShadowConfig_System.position_i=0;
        posholdShadowConfig_System.position_d=pass?30:0;
        posholdShadowConfig_System.position_a=0;
        posholdShadowConfig_System.max_angle=7;
        posholdShadowConfig_System.brake_max_angle=7;
        posholdShadowInit();
        gateTime=1000000;gateSeq=1;
        imuValid=gpsValid=rxHealthy=rxChannels=true;failsafeActive=false;
        flightModeFlags=0;armingFlags=0;setSwitch(false);
        scriptedGps=fix(gateTime,1,1000);scriptedGps.velN=1000;
        scriptedImu=sample(gateTime,gateSeq,0,0,0);posholdShadowCapture(gateTime);
        for (unsigned k=0;k<120;k++) {
            if (k==30) setSwitch(true);
            if (k==40) gpsValid=false;
            if (k==41) gpsValid=true;
            gateCapture(5);scriptedGps.velN=1000;posholdShadowUpdate(gateTime);
        }
        ps_diag_t d;
        assert(posholdShadowGetDiagnostics(gateTime,&d)&&d.hypothetical.valid&&!d.correction.valid);
        assert(d.resets>=1 && d.velocity[0]>50);
        closeTo(hypotf(d.hypothetical.north,d.hypothetical.east),pass?7:0,.001f);
    }
    puts("PASS actual PG settings reach shadow control and persist through estimator auto-recovery");
}

// Exercise the real Angle Mode angle -> rate conversion, not a reimplementation.
static void testBenchAdapter(void)
{
    posholdShadowConfig_System=pgResetTemplate_posholdShadowConfig;
    posholdShadowInit();
    gateTime=1000000;gateSeq=1;
    imuValid=gpsValid=rxHealthy=rxChannels=true;failsafeActive=false;
    flightModeFlags=ANGLE_MODE;armingFlags=0;cosTilt=1;
    scriptedGps=fix(gateTime,1,1000);
    scriptedImu=sample(gateTime,gateSeq,0,0,0);posholdShadowCapture(gateTime);
    setSwitch(false);gateStep(30);setSwitch(true);
    for (unsigned k=0;k<30;k++) {
        gateCapture(5);scriptedGps.velN=600;scriptedGps.velE=300;posholdShadowUpdate(gateTime);
    }
    testMicros=gateTime;
    ps_diag_t d;
    assert(posholdShadowGetDiagnostics(gateTime,&d)&&d.hypothetical.valid);
    attitude.values.roll=30;attitude.values.pitch=-50;
    // Stock angle gain=5 and disarmed ground scale=.25. Trim +1/-2.
    const float manualRoll=-2*1.25f, manualPitch=3*1.25f;
    closeTo(angleModeApply(FD_ROLL,0),manualRoll,.001f);
    closeTo(angleModeApply(FD_PITCH,0),manualPitch,.001f);
    posholdShadowConfig_System.bench_enable=1;
    // Enabling with switch already high cannot grant authority.
    closeTo(angleModeApply(FD_ROLL,0),manualRoll,.001f);
    setSwitch(false);gateStep(2);setSwitch(true);
    for (unsigned k=0;k<20;k++) {
        gateCapture(5);scriptedGps.velN=600;scriptedGps.velE=300;posholdShadowUpdate(gateTime);
    }
    testMicros=gateTime;
    assert(posholdShadowGetDiagnostics(gateTime,&d)&&d.hypothetical.valid&&!d.correction.valid);
    assert(fabsf(d.hypothetical.roll)+fabsf(d.hypothetical.pitch)>1);
    closeTo(angleModeApply(FD_ROLL,0),(d.hypothetical.roll-2)*1.25f,.001f);
    closeTo(angleModeApply(FD_PITCH,0),(d.hypothetical.pitch+3)*1.25f,.001f);
    closeTo(angleModeApply(FD_YAW,123),123,.001f);
    int32_t log[PH_LOG_COUNT];posholdShadowReadFusionLog(gateTime,log);
    assert(log[PH_CTRL_FLAGS]&PH_CTRL_BENCH_APPLIED);
    // Immediate switch release, even before estimator update.
    setSwitch(false);
    closeTo(angleModeApply(FD_ROLL,0),manualRoll,.001f);
    posholdShadowReadFusionLog(gateTime,log);assert(!(log[PH_CTRL_FLAGS]&PH_CTRL_BENCH_APPLIED));
    gateStep(1);setSwitch(true);gateStep(2);testMicros=gateTime;
    float roll,pitch;assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    // Armed state never receives bench correction.
    armingFlags=ARMED;
    closeTo(angleModeApply(FD_PITCH,0),manualPitch,.001f);
    armingFlags=0;assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    setSwitch(false);gateStep(1);setSwitch(true);gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    // RX fault immediate mask, no auto resume with switch held.
    rxChannels=false;assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    rxChannels=true;assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    setSwitch(false);gateStep(1);setSwitch(true);gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    assert(!posholdGetControlAngles(gateTime+40000,&roll,&pitch));
    assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    setSwitch(false);gateStep(1);setSwitch(true);gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    deflection[0]=.6f;gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    posholdShadowReadFusionLog(gateTime,log);assert(log[PH_CTRL_FLAGS]&PH_CTRL_SLEWING);
    deflection[0]=0;gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    // v0.9: separately enabled armed path, no transfer with switch high,
    // stock full airborne leveling gain, immediate release and no re-engagement
    // after disarm or spool loss without a new switch cycle.
    armingFlags=ARMED;testAirborne=testSpooled=true;
    assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    setSwitch(false);gateStep(1);setSwitch(true);gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    flightModeFlags=0;assert(posholdShouldForceAngle(gateTime));
    flightModeFlags=ANGLE_MODE;
    closeTo(angleModeApply(FD_ROLL,0),(roll-2)*5,.001f);
    closeTo(angleModeApply(FD_PITCH,0),(pitch+3)*5,.001f);
    posholdShadowReadFusionLog(gateTime,log);
    assert((log[PH_CTRL_FLAGS]&PH_CTRL_FLIGHT_APPLIED) && !(log[PH_CTRL_FLAGS]&PH_CTRL_BENCH_APPLIED));
    gpsValid=false; gateStep(1); testMicros=gateTime;
    assert(posholdShouldForceAngle(gateTime));
    assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    posholdShadowReadFusionLog(gateTime,log);
    assert(log[PH_CTRL_FLAGS]&PH_CTRL_ANGLE_FALLBACK);
    gpsValid=true; gateStep(80); testMicros=gateTime;
    assert(posholdShouldForceAngle(gateTime));
    assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    setSwitch(false); assert(!posholdShouldForceAngle(gateTime));
    gateStep(1); setSwitch(true); gateStep(2); testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    setSwitch(false);
    assert(!posholdShouldForceAngle(gateTime));
    closeTo(angleModeApply(FD_PITCH,0),15,.001f);
    gateStep(1);setSwitch(true);gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    testSpooled=false;assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    testSpooled=true;assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    setSwitch(false);gateStep(1);setSwitch(true);gateStep(2);testMicros=gateTime;
    assert(posholdGetControlAngles(gateTime,&roll,&pitch));
    armingFlags=0;assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    armingFlags=ARMED;assert(!posholdGetControlAngles(gateTime,&roll,&pitch));
    armingFlags=0;testAirborne=testSpooled=false;
    puts("PASS v0.10 automatic angle request, AUX-only armed authority, stock airborne gain, active flag, release, spool loss and arm-transition lockout");
    posholdShadowConfig_System.bench_enable=0;setSwitch(false);
    attitude=(attitudeEulerAngles_t){0};
    puts("PASS v0.8 real Angle Mode injection, trim, stock ground gain, yaw pass-through, opt-in, release, armed/RX/age lockout and stick slew");
}

int main(void)
{
    pidProfile_t profile={0};profile.angle.level_limit=50;profile.angle.level_strength=50;
    levelingInit(&profile);
    rates.levelExpo[0]=rates.levelExpo[1]=30;
    accelerometerConfig_System.accelerometerTrims.values.roll=10;
    accelerometerConfig_System.accelerometerTrims.values.pitch=-20;
    setSwitch(false);
    testTuning();testTuningAdapter();testLowG();testBetaflightGpsHold();testBraking();testSlew();testModeIds();testGateAndLog();testBins();testClock();testCoordinates();
    for (unsigned axis=0;axis<2;axis++) for (unsigned cardinal=0;cardinal<4;cardinal++) testDirection(axis,cardinal);
    testTimeouts();testHypotheticalController();testShadowSchedulerCatchUp();testProvisionalAndDelay();
    testBenchAdapter();
    printf("PASS all fusion regressions; fusion state %zu bytes without replay history\n",sizeof(ps_fusion_t));
    return 0;
}

