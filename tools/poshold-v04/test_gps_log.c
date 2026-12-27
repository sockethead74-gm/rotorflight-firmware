/* GPL-3.0-or-later; test the real Blackbox G frame writer, not the device. */
#include <assert.h>
#include <stdio.h>
#include "blackbox/blackbox.c"

gpsSolutionData_t gpsSol;
int32_t GPS_home[2]={390000000,-770000000};
mag_t mag;
static gpsNativePvt_t observation;
static bool havePvt;
static uint32_t clockUs;
timeUs_t micros(void) { return clockUs; }
bool sensors(uint32_t mask) { return (mask & SENSOR_MAG)!=0; }
bool compassIsCalibrationComplete(void) { return true; }
bool compassIsHealthy(void) { return true; }
bool gpsGetNativePvtLog(gpsNativePvt_t *out) {
    if (!havePvt) return false;
    *out=observation; return true;
}
enum { WORD_CAPACITY = H3_LOG_COUNT + H3C_LOG_COUNT + ARRAYLEN(blackboxGpsGFields) };
static uint32_t words[WORD_CAPACITY];
static bool signedField[WORD_CAPACITY];
static unsigned n;
static uint8_t tag;
void blackboxWrite(uint8_t b) { tag=b; }
void blackboxWriteUnsignedVB(uint32_t u) { assert(n<WORD_CAPACITY); words[n]=u; signedField[n++]=false; }
void blackboxWriteSignedVB(int32_t i) { assert(n<WORD_CAPACITY); words[n]=(uint32_t)i; signedField[n++]=true; }

int main(void)
{
    clockUs=2000000;
    mag.gpsHoldHasSample=true; mag.gpsHoldLastSampleUs=1999000;
    havePvt=true;
    observation=(gpsNativePvt_t){.sequence=1,.valid=true,.iTOW=100,.receiptUs=1998000,
        .velN=-34,.velE=56,.velD=-78,.hMSL=100123,.hAcc=123,.vAcc=456,.sAcc=789,.pDOP=112};
    gpsSol.numSat=20; gpsSol.llh.lat=GPS_home[0]; gpsSol.llh.lon=GPS_home[1];
    gpsSol.llh.altCm=10012; gpsSol.groundSpeed=7; gpsSol.groundCourse=32;
    writeGPSHomeFrame();
    assert(gpsHistory.homeWritten && n==2 && tag=='H');
    n=0;
    blackboxHistory[1]=&blackboxHistoryRing[1]; blackboxHistory[1]->time=clockUs-100;
    blackboxConditionCache=BITLL(CONDITION(NOT_EVERY_FRAME));
    writeGPSFrame(clockUs);
    assert(tag=='G' && n==ARRAYLEN(blackboxGpsGFields));
    for(unsigned i=0;i<n;i++) assert(signedField[i]==(blackboxGpsGFields[i].isSigned==SIGNED));
    assert(words[0]==100 && words[1]==20 && words[2]==0 && words[3]==0);
    assert(words[7]==1 && words[8]==1 && words[9]==100 && words[10]==1998000);
    assert((int32_t)words[11]==-34 && (int32_t)words[12]==56 && (int32_t)words[13]==-78);
    assert(words[14]==100123 && words[15]==123 && words[16]==456 && words[17]==789 && words[18]==112);
    assert(words[19]==1 && words[20]==1000 && gpsHistory.pvtSeen && gpsHistory.pvtSequence==1);
    n=0; mag.gpsHoldHasSample=false; observation.valid=false; observation.sequence=2;
    writeGPSFrame(clockUs);
    assert(words[7]==2 && words[8]==0 && words[19]==0 && words[20]==UINT32_MAX);
    n=0; havePvt=false;
    writeGPSFrame(clockUs);
    assert(words[7]==0 && words[8]==0 && !gpsHistory.pvtSeen);
    n=0; blackboxConditionCache=0; writeGPSFrame(clockUs);
    assert(n==ARRAYLEN(blackboxGpsGFields)-1); // no explicit time at full frame rate
    // Test actual GPS Hold field serializer and its corresponding header metadata.
    int32_t current[(H3_LOG_COUNT+H3C_LOG_COUNT)],previous[(H3_LOG_COUNT+H3C_LOG_COUNT)];
    unsigned first=ARRAYLEN(blackboxMainFields)-(H3_LOG_COUNT+H3C_LOG_COUNT);
    for (unsigned i=0;i<(H3_LOG_COUNT+H3C_LOG_COUNT);i++) {
        const blackboxDeltaFieldDefinition_t *field=&blackboxMainFields[first+i];
        assert(field->condition==CONDITION(POSHOLD) && field->isSigned==SIGNED);
        assert(field->Ipredict==PREDICT(0) && field->Ppredict==PREDICT(PREVIOUS));
        assert(field->Iencode==ENCODING(SIGNED_VB) && field->Pencode==ENCODING(SIGNED_VB));
        current[i]=(int32_t)(i*100)-500; previous[i]=(int32_t)(i*90)-200;
    }
    n=0;blackboxConditionCache=BITLL(CONDITION(POSHOLD));
    writePosholdFields(current,NULL);assert(n==(H3_LOG_COUNT+H3C_LOG_COUNT));
    for(unsigned i=0;i<n;i++) assert(signedField[i] && (int32_t)words[i]==current[i]);
    n=0;writePosholdFields(current,previous);assert(n==(H3_LOG_COUNT+H3C_LOG_COUNT));
    for(unsigned i=0;i<n;i++) assert(signedField[i] && (int32_t)words[i]==current[i]-previous[i]);
    n=0;blackboxConditionCache=0;writePosholdFields(current,NULL);assert(n==0);
    puts("PASS optional GPS Hold I/P logger: correct headers, signed values and deltas, field count and disabled path");
    puts("PASS actual Blackbox G frame writer: field count, signedness, raw GPS, compass age, invalid/no PVT, full-rate time omission.");
    return 0;
}

