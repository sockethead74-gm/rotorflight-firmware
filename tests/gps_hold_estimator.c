// Standalone host tests for diagnostic 3D fusion.
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "flight/gps_hold_estimator.h"
static gpsHoldGps_t gps(uint32_t t, unsigned seq, float up) {
    return (gpsHoldGps_t){.valid=true,.horizontal=true,.velocity=true,.altitude=true,
        .sequence=seq,.epoch=t,.receipt=t,.intervalUs=100000,.p={0,0,100},.v={0,0,up},
        .rP=.016f,.rV=.02f,.rZ=1,.rVerticalV=.04f};
}
int main(void) {
    gpsHoldState_t s; gpsHoldReset(&s);
    float a[3]={0};
    gpsHoldGps_t g={0}; gpsHoldBaro_t b={.valid=true,.altitude=0};
    for (uint32_t t=5000;t<=3000000;t+=5000) {
        if (t%100000==5000) g=gps(t,t,0);
        if (t%50000==5000) b.stamp=t;
        gpsHoldStep(&s,t,a,true,true,&g,&b,60);
    }
    assert((s.flags&(H3_XY|H3_Z|H3_GPS_Z))==(H3_XY|H3_Z|H3_GPS_Z));
    assert(fabsf(s.v[2])<.01f && fabsf(s.p[2])<.01f);
    for (uint32_t t=3005000;t<=4000000;t+=5000) {
        if (t%50000==5000) b.stamp=t;
        gpsHoldStep(&s,t,a,true,false,NULL,&b,60);
    }
    assert(!(s.flags&H3_XY) && (s.flags&H3_Z));
    gpsHoldStep(&s,4005000,a,false,false,NULL,NULL,60);
    assert(s.flags==0);
    gpsHoldReset(&s);
    for (uint32_t t=5000;t<=4000000;t+=5000) {
        if (t%100000==5000) { g=gps(t,t,1); g.p[2]=100+(float)t*1e-6f; }
        if (t%50000==5000) { b.stamp=t; b.altitude=(float)t*1e-6f; }
        gpsHoldStep(&s,t,a,true,true,&g,&b,60);
    }
    assert(s.flags&H3_Z); assert(fabsf(s.v[2]-1)<.15f);
    for (uint32_t t=4005000;t<=6000000;t+=5000) {
        if (t%100000==5000) { g=gps(t,t,1); g.p[2]=100+(float)t*1e-6f; }
        gpsHoldStep(&s,t,a,true,true,&g,NULL,60);
    }
    assert((s.flags&(H3_Z|H3_DEGRADED_Z))==(H3_Z|H3_DEGRADED_Z));
    assert(fabsf(s.v[2]-1)<.15f);
    puts("PASS GPS Hold: stationary, climb, GPS/mag loss, IMU loss, baro loss");
}

