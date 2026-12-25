/* GPL-3.0-or-later; host-only diagnostic test of the real UBX parser. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "io/gps.c"

uint8_t stateFlags;
static timeUs_t fakeUs;
timeUs_t micros(void) { return fakeUs; }
bool rtcHasTime(void) { return true; }
bool rtcSetDateTime(dateTime_t *dt) { (void)dt; return true; }
static uint8_t tx[32];
static unsigned txlen;
void serialWrite(serialPort_t *instance, uint8_t ch) {
    (void)instance;
    if (txlen < sizeof(tx)) tx[txlen++] = ch;
}

static void put32(uint8_t *b, uint32_t v)
{
    for (unsigned i=0;i<4;i++) b[i]=(uint8_t)(v>>(8U*i));
}

static void pvt(uint32_t tow, bool fix, bool badChecksum)
{
    // UBX-NAV-PVT wire layout, not a copy of the firmware struct.
    uint8_t frame[100]={0xb5,0x62,0x01,0x07,92,0};
    uint8_t *p=frame+6;
    put32(p+0,tow);
    p[20]=fix?3:0; p[21]=fix?1:0; p[23]=20;
    put32(p+24,(uint32_t)-770000000);
    put32(p+28,390000000);
    put32(p+36,112345);
    put32(p+40,456); put32(p+44,987);
    put32(p+48,(uint32_t)-1234); put32(p+52,567); put32(p+56,(uint32_t)-89);
    put32(p+60,1358); put32(p+68,45);
    p[76]=123;
    for(unsigned i=2;i<98;i++) { frame[98]+=frame[i]; frame[99]+=frame[98]; }
    if(badChecksum) frame[99]^=1;
    for(unsigned i=0;i<sizeof(frame);i++) (void)gpsNewFrame(frame[i]);
}

int main(void)
{
    extern const gpsConfig_t pgResetTemplate_gpsConfig;
    gpsConfig_System=pgResetTemplate_gpsConfig;
    assert(gpsConfig()->update_rate_hz==10);
    gpsConfig_System.provider=GPS_UBLOX;
    gpsData.state=GPS_STATE_RECEIVING_DATA;
    gpsNativePvt_t out={0}; uint32_t sequence=0;
    assert(!gpsGetNativePvtLog(&out) && !gpsGetNativePvtSequence(&sequence));
    fakeUs=1000000;
    pvt(1000,true,false);
    assert(gpsGetNativePvtLog(&out) && out.valid && gpsGetNativePvtSequence(&sequence));
    assert(sequence==1 && out.sequence==1 && out.iTOW==1000 && out.receiptUs==fakeUs);
    assert(out.lat==390000000 && out.lon==-770000000 && out.hMSL==112345);
    assert(out.velN==-1234 && out.velE==567 && out.velD==-89);
    assert(out.hAcc==456 && out.vAcc==987 && out.sAcc==45 && out.pDOP==123);
    assert(out.numSat==20 && gpsGetNativePvt(&out));
    fakeUs+=100000;
    pvt(1100,true,false); // same coordinates, distinct epoch
    assert(gpsGetNativePvtLog(&out) && out.sequence==2 && out.iTOW==1100);
    pvt(1200,true,true); // rejected checksum, not a new observation
    assert(gpsGetNativePvtLog(&out) && out.sequence==2 && out.iTOW==1100);
    fakeUs+=500001;
    assert(gpsGetNativePvtLog(&out) && !out.valid && !gpsGetNativePvt(&out));
    pvt(1300,false,false); // still logged, but explicitly invalid
    assert(gpsGetNativePvtLog(&out) && out.sequence==3 && !out.valid);
    nativePvt.sequence=UINT32_MAX;
    pvt(1400,true,false);
    assert(gpsGetNativePvtSequence(&sequence) && sequence==0);
    assert(gpsGetNativePvtLog(&out) && out.valid && out.sequence==0);
    gpsConfig_System.provider=GPS_NMEA;
    assert(!gpsGetNativePvtLog(&out) && !gpsGetNativePvtSequence(&sequence));
    puts("PASS real NAV-PVT parser: signed NED, MSL/accuracy, epoch, stationary updates, checksum rejection, invalid/stale fix, wrap, provider isolation.");
    return 0;
}
