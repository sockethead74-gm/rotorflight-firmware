#include "flight/box_mode.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static unsigned cases;
#define CHECK(x) do {assert(x); ++cases;} while(0)
static const boxDimensions_t test={5,5,10,5,-5,5};
static boxInput_t base(void) {
    return (boxInput_t){.valid=true,.switchValid=true,.powered=true,.noConflict=true,.flightAuthority=true,.p={10,20,3}};
}
static boxMode_t fresh(boxInput_t *i) {
    boxMode_t b;boxInit(&b,test);
    CHECK((boxStatus(&b)&8)!=0);CHECK(boxAcknowledge(&b,test,false));
    *i=base();boxUpdate(&b,i);i->armed=true;boxUpdate(&b,i);
    CHECK(b.refValid);CHECK(b.state==BOX_OFF);
    return b;
}
int main(void) {
    boxInput_t i;boxMode_t b=fresh(&i);
    // Six faces; exact edge inside; one metre beyond triggers and latches.
    const float edge[][3]={{0,-5,0},{0,5,0},{10,0,0},{-5,0,0},{0,0,-5},{0,0,5}};
    for(unsigned j=0;j<6;j++){
        b=fresh(&i); i.selected=true;boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);
        for(unsigned k=0;k<3;k++) i.p[k]=b.home[k]+edge[j][k];
        boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);CHECK(!b.recoveryRequested);
        for(unsigned k=0;k<3;k++) i.p[k]=b.home[k]+edge[j][k]*1.2f;
        boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(b.recoveryRequested);
        for(unsigned k=0;k<3;k++) i.p[k]=b.home[k];
        boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(b.recoveryRequested);
        i.selected=false;boxUpdate(&b,&i);CHECK(b.state==BOX_OFF);CHECK(!b.recoveryRequested);
    }
    b=fresh(&i); i.p[0]=30;i.selected=true;boxUpdate(&b,&i);CHECK(b.state==BOX_WAIT);
    i.p[0]=10;boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);
    i.regularHoldSelected=true;i.p[0]=30;boxUpdate(&b,&i);CHECK(b.state==BOX_OFF);CHECK(!b.recoveryRequested);
    i.regularHoldSelected=false;boxUpdate(&b,&i);CHECK(b.state==BOX_WAIT);
    i.p[0]=10;boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);
    i.valid=false;boxUpdate(&b,&i);CHECK(b.unavailable);CHECK(b.cycleRequired);
    i.valid=true;boxUpdate(&b,&i);CHECK(b.state==BOX_OFF);CHECK(!b.recoveryRequested);
    i.regularHoldSelected=true;boxUpdate(&b,&i);i.regularHoldSelected=false;boxUpdate(&b,&i);CHECK(b.cycleRequired);
    i.selected=false;boxUpdate(&b,&i);i.selected=true;boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);
    // Dirty bit, echo, stale ack, no writes while armed.
    boxInit(&b,test);boxDimensions_t changed=test;changed.forward++;
    CHECK(boxSetDimensions(&b,changed,false));CHECK(b.dirty);
    CHECK(!boxAcknowledge(&b,test,false));CHECK(b.dirty);
    CHECK(!boxAcknowledge(&b,changed,true));CHECK(!boxSetDimensions(&b,test,true));
    CHECK(boxAcknowledge(&b,changed,false));CHECK(!b.dirty);
    CHECK(boxSetDimensions(&b,changed,false));CHECK(!b.dirty);
    changed.ceiling=-5;CHECK(!boxSetDimensions(&b,changed,false));CHECK(!b.dirty);
    // Home capture raises the data-sync dirty bit independently of the
    // Box Mode configuration lockout. Exact snapshot ACK clears it.
    boxInit(&b,test);CHECK(b.dirty&&b.dataDirty);
    CHECK(boxAcknowledge(&b,test,false));CHECK(!b.dirty&&!b.dataDirty);
    i=base();i.armed=false;boxUpdate(&b,&i);i.armed=true;boxUpdate(&b,&i);
    CHECK(b.refValid&&b.dataDirty&&!b.dirty);
    changed=test;changed.forward++;
    CHECK(!boxAcknowledgeData(&b,changed,true,true));
    CHECK(b.dataDirty);
    CHECK(!boxAcknowledgeData(&b,test,true,false));
    CHECK(b.dataDirty);
    CHECK(boxAcknowledgeData(&b,test,true,true));
    CHECK(!b.dataDirty&&!b.dirty);
    CHECK(boxSetDimensions(&b,changed,false));
    CHECK(b.dataDirty&&b.dirty);
    CHECK(!boxAcknowledgeData(&b,changed,true,true));
    CHECK(b.dataDirty);
    CHECK(boxAcknowledgeData(&b,changed,false,true));
    CHECK(!b.dataDirty&&!b.dirty);
    // East-facing takeoff; relative altitude/rotation.
    boxInit(&b,test);boxAcknowledge(&b,test,false);i=base();i.headingRad=1.57079632679f;
    boxUpdate(&b,&i);i.armed=true;boxUpdate(&b,&i);i.p[0]=8;i.p[1]=24;i.p[2]=4;
    float p[3];CHECK(boxLocalPosition(&b,i.p,p));CHECK(fabsf(p[0]-2)<1e-5f);CHECK(fabsf(p[1]-4)<1e-5f);CHECK(p[2]==1);
    // No late capture after arming with no position.
    boxInit(&b,test);boxAcknowledge(&b,test,false);i=base();boxUpdate(&b,&i);
    i.armed=true;i.valid=false;boxUpdate(&b,&i);i.valid=true;boxUpdate(&b,&i);CHECK(!b.refValid);
    // Walk test: red while motor unpowered, never takes control on later spool-up.
    b=fresh(&i);i.powered=false;i.selected=true;boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);
    i.p[0]=22;boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(!b.recoveryRequested);
    i.powered=true;boxUpdate(&b,&i);CHECK(!b.recoveryRequested);CHECK(b.state==BOX_VIOLATED);
    // No authority if powered recovery loses RPM, or if conflicting rescue activates.
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);i.p[0]=22;boxUpdate(&b,&i);CHECK(b.recoveryRequested);
    i.powered=false;boxUpdate(&b,&i);CHECK(!b.recoveryRequested);CHECK(b.cycleRequired);
    i.powered=true;boxUpdate(&b,&i);CHECK(!b.recoveryRequested);
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);i.noConflict=false;boxUpdate(&b,&i);CHECK(b.unavailable);CHECK(!b.recoveryRequested);
    // Startup dirty flag cannot take authority.
    boxInit(&b,test);i=base();boxUpdate(&b,&i);i.armed=true;i.selected=true;boxUpdate(&b,&i);
    CHECK(b.unavailable);CHECK(!b.recoveryRequested);
    // RX invalid never acts like a debounced OFF switch.
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);i.switchValid=false;i.selected=false;
    boxUpdate(&b,&i);CHECK(b.cycleRequired);i.switchValid=true;i.selected=true;
    boxUpdate(&b,&i);CHECK(b.unavailable);CHECK(!b.recoveryRequested);
    // Estimator frame discontinuity: no in-flight recapture.
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);boxInvalidateReference(&b);
    boxUpdate(&b,&i);CHECK(!b.refValid);CHECK(b.cycleRequired);CHECK(!b.recoveryRequested);
    // Predictive floor only: positive estimated stopping distance triggers
    // the original full-3D recovery latch before a reactive crossing.
    CHECK(boxPredictFloorDistance(1,1,10,300,1e9f)==0);
    CHECK(boxPredictFloorDistance(0,1,10,300,1e9f)==0);
    CHECK(boxPredictFloorDistance(-2,1,0,300,1e9f)==0);
    CHECK(fabsf(boxPredictFloorDistance(-2,1,10,300,1e9f)-.2f)<1e-5f);
    CHECK(fabsf(boxPredictFloorDistance(-2,0,10,300,1e9f)-.8f)<1e-5f);
    // Finite angular acceleration: 45 deg at 500 deg/s2 is rate-unlimited, 0.6 s.
    CHECK(fabsf(boxPredictFloorDistance(-5,.70710678f,10,300,500)-4.25f)<1e-3f);
    CHECK(fabsf(boxPredictFloorDistance(-2,0,10,100,500)-(.2f+2*1.1f))<1e-4f);
    CHECK(boxPredictFloorDistance(-2,1,10,300,0)==0);
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);
    i.p[2]=b.home[2]+test.floor+1.1f;i.predictedFloorDistance=1;
    boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);CHECK(!b.recoveryRequested);
    i.p[2]=b.home[2]+test.floor+.9f;
    boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(b.recoveryRequested);
    i.p[2]=b.home[2];i.predictedFloorDistance=0;
    boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(b.recoveryRequested);
    b=fresh(&i);i.powered=false;i.selected=true;boxUpdate(&b,&i);
    i.p[2]=b.home[2]+test.floor+.9f;i.predictedFloorDistance=1;
    boxUpdate(&b,&i);CHECK(b.state==BOX_ACTIVE);CHECK(!b.recoveryRequested);
    i.p[2]=b.home[2]+test.floor-.1f;
    boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(!b.recoveryRequested);
    // Only a floor crossing, at once or later during a wall recovery, marks a floor recovery.
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);i.p[2]=b.home[2]+test.ceiling+1;
    boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(!b.floorRecovery);
    i.p[2]=b.home[2]+test.floor+.5f;i.predictedFloorDistance=1;
    boxUpdate(&b,&i);CHECK(b.floorRecovery);CHECK(b.recoveryRequested);
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);i.p[2]=b.home[2]+test.floor-1;
    boxUpdate(&b,&i);CHECK(b.state==BOX_VIOLATED);CHECK(b.floorRecovery);
    // Unavailable is enumerated for telemetry but preserves internal OFF and latch.
    b=fresh(&i);i.selected=true;boxUpdate(&b,&i);i.valid=false;boxUpdate(&b,&i);
    CHECK(b.state==BOX_OFF);CHECK((boxStatus(&b)&7)==BOX_UNAVAILABLE);
    printf("PASS: %u assertions\n",cases);
}
