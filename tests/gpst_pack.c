#include <assert.h>
#include "flight/gps_hold_telemetry.h"
int main(void) {
    for (int mode=-6;mode<=6;mode++) for(unsigned box=0;box<64;box++) {
        unsigned v=gpsHoldPackTelemetry(mode,box);
        assert((v & 0x4000u) && v < 32768);
        assert((v & 7u)==(unsigned)(mode<0?-mode:mode));
        assert(!!(v&8u)==(mode>0));
        assert(((v>>4)&63u)==box);
    }
}

