#include <assert.h>
#include "flight/gps_hold_telemetry.h"
#include <stdio.h>
int main(void) {
    unsigned cases=0;
    for(int mode=-8;mode<=8;mode++) for(unsigned box=0;box<64;box++) {
        const int16_t value=gpsHoldPackTelemetry((int16_t)mode,(uint8_t)box);
        const uint16_t word=(uint16_t)value;
        assert((word&0x7c00u)==0);
        assert((word&15u)==(unsigned)(mode<0?-mode:mode));
        assert(!!(word&0x8000u)==(mode<0));
        assert(((word>>4)&63u)==box);
        assert((value<0)==(mode<0));
        ++cases;
    }
    printf("GPST v0.18 signed packing: %u assertions groups passed\n",cases);
}
