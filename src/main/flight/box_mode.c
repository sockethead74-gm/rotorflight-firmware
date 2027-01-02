#include "flight/box_mode.h"
#include <math.h>
#include <string.h>

static bool same(boxDimensions_t a,boxDimensions_t b) {
    return a.left==b.left && a.right==b.right && a.forward==b.forward &&
        a.rear==b.rear && a.floor==b.floor && a.ceiling==b.ceiling;
}
bool boxDimensionsValid(boxDimensions_t d) {
    // Proposed limits for bench prototype; estimator has 1000 m radius-ish limit.
    return d.left<=500 && d.right<=500 && d.forward<=500 && d.rear<=500 &&
        d.left+d.right>0 && d.forward+d.rear>0 &&
        d.floor>=-100 && d.ceiling>0 && d.ceiling<=500 && d.floor<d.ceiling;
}
void boxInit(boxMode_t *s, boxDimensions_t d) {
    memset(s,0,sizeof(*s)); s->dimensions=d; s->dirty=true; s->dataDirty=true;
}
bool boxSetDimensions(boxMode_t *s,boxDimensions_t d,bool armed) {
    if (armed || !boxDimensionsValid(d)) return false;
    if (!same(s->dimensions,d)) {s->dimensions=d;s->dirty=true;s->dataDirty=true;}
    return true;
}
bool boxAcknowledge(boxMode_t *s,boxDimensions_t echoed,bool armed) {
    if (armed || !boxDimensionsValid(echoed) || !same(s->dimensions,echoed)) return false;
    s->dirty=false;s->dataDirty=false;return true;
}
bool boxAcknowledgeData(boxMode_t *s,boxDimensions_t echoed,bool armed,bool homeValid) {
    if (!boxDimensionsValid(echoed) || !same(s->dimensions,echoed)) return false;
    if (armed) {
        // In-flight ACK only confirms the complete snapshot; it never clears
        // a pending configuration change or makes Box Mode available.
        if (s->dirty || !s->dataDirty || !homeValid) return false;
        s->dataDirty=false;return true;
    }
    s->dirty=false;s->dataDirty=false;return true;
}
static bool finite3(const float p[3]) {return isfinite(p[0])&&isfinite(p[1])&&isfinite(p[2]);}
bool boxLocalPosition(const boxMode_t *s,const float p[3],float local[3]) {
    if (!s->refValid||!finite3(p)) return false;
    const float n=p[0]-s->home[0],e=p[1]-s->home[1];
    local[0]=e*s->cosHeading-n*s->sinHeading;
    local[1]=n*s->cosHeading+e*s->sinHeading;
    local[2]=p[2]-s->home[2];
    return finite3(local);
}
static bool inside(const boxMode_t *s,const float p[3]) {
    const boxDimensions_t d=s->dimensions;
    return p[0]>=-(float)d.left && p[0]<=d.right &&
        p[1]>=-(float)d.rear && p[1]<=d.forward &&
        p[2]>=d.floor && p[2]<=d.ceiling;
}
void boxInvalidateReference(boxMode_t *s) {
    s->refValid=false;s->state=BOX_OFF;s->cycleRequired=true;
    s->unavailable=true;s->recoveryRequested=false;s->recoveryAuthorized=false;
}
// First-order estimate only; not a guaranteed stopping-distance bound.
// The other five faces retain their reactive crossing conditions.
float boxPredictFloorDistance(float upwardVelocity, float uprightCosTilt, float brakingAccel, float angularRateDeg, float angularAccelDeg) {
    if(!isfinite(upwardVelocity) || !isfinite(uprightCosTilt) || !isfinite(brakingAccel) ||
        !isfinite(angularRateDeg) || !isfinite(angularAccelDeg) || upwardVelocity>=0 || brakingAccel<=0 || angularRateDeg<=0 || angularAccelDeg<=0) return 0;
    const float vd=-upwardVelocity;
    const float angle=acosf(fmaxf(-1.0f,fminf(1.0f,uprightCosTilt)));
    // Level from rest to rest: accelerate, optionally cruise at the rate limit, decelerate.
    const float rate=angularRateDeg*0.01745329251994329577f, accel=angularAccelDeg*0.01745329251994329577f;
    const float level=angle*accel<rate*rate?2.0f*sqrtf(angle/accel):angle/rate+rate/accel;
    const float distance=vd*vd/(2.0f*brakingAccel)+vd*level;
    return isfinite(distance) ? distance : 0;
}
void boxUpdate(boxMode_t *s,const boxInput_t *i) {
    const bool valid=i->valid && finite3(i->p);
    // First healthy observed disarmed-to-armed edge. No late in-flight capture.
    if (!i->armed) s->observedDisarmed=true;
    if (i->armed && !s->previousArmed && s->observedDisarmed &&
        !s->refValid && valid && isfinite(i->headingRad)) {
        memcpy(s->home,i->p,sizeof(s->home));
        s->cosHeading=cosf(i->headingRad);s->sinHeading=sinf(i->headingRad);
        s->refValid=true;s->dataDirty=true;
    }
    s->previousArmed=i->armed;
    s->recoveryRequested=false;s->unavailable=false;
    // A real estimator frame reset must explicitly invalidate the home reference
    // in the integration adapter; merely regaining health is not enough.
    if (!i->switchValid) {
        s->state=BOX_OFF;s->cycleRequired=true;s->unavailable=true;return;
    }
    if (!i->selected) {
        s->state=BOX_OFF;s->cycleRequired=false;s->poweredSeen=false;s->recoveryAuthorized=false;return;
    }
    if (!i->armed) {
        s->state=BOX_OFF;s->poweredSeen=false;s->recoveryAuthorized=false;
        // Config dirtiness / sensor loss while selected needs an actual cycle.
        if(s->dirty || !valid || !i->flightAuthority || !i->noConflict) s->cycleRequired=true;
        s->unavailable=s->cycleRequired;return;
    }
    // Regular Hold selection suspends monitoring and clears the violation latch,
    // but cannot clear a previously latched fault/cycle requirement.
    if (i->regularHoldSelected) {s->state=BOX_OFF;s->poweredSeen=false;s->recoveryAuthorized=false;return;}
    if (!valid || s->dirty || !s->refValid || !boxDimensionsValid(s->dimensions) ||
        !i->noConflict || !i->flightAuthority) {
        s->cycleRequired=true;s->state=BOX_OFF;s->unavailable=true;return;
    }
    if (s->cycleRequired) {s->state=BOX_OFF;s->unavailable=true;return;}
    // Before spool-up, allow the walking test to report boundaries only.
    // Once powered, loss of RPM invalidates protection; no automatic resume.
    if (s->poweredSeen && !i->powered) {
        s->cycleRequired=true;s->state=BOX_OFF;s->unavailable=true;return;
    }
    if (i->powered) s->poweredSeen=true;
    float local[3];
    if (!boxLocalPosition(s,i->p,local)) {
        s->cycleRequired=true;s->state=BOX_OFF;s->unavailable=true;return;
    }
    const bool floorCrossing=local[2]<s->dimensions.floor ||
        (i->powered && isfinite(i->predictedFloorDistance) && i->predictedFloorDistance>0 &&
         local[2]-(float)s->dimensions.floor<=i->predictedFloorDistance);
    if (s->state==BOX_VIOLATED) {
        // A wall or ceiling recovery that later threatens the floor becomes one.
        if (floorCrossing) s->floorRecovery=true;
        // A violation during unpowered testing cannot arm later on spool-up.
        // Authorization is sampled only at the crossing, never on later spool-up.
        s->recoveryRequested=i->powered && s->recoveryAuthorized;return;
    }
    if (s->state==BOX_OFF) s->state=BOX_WAIT;
    if (s->state==BOX_WAIT && inside(s,local)) s->state=BOX_ACTIVE;
    else if (s->state==BOX_ACTIVE && (!inside(s,local) || floorCrossing)) {
        s->state=BOX_VIOLATED;s->floorRecovery=floorCrossing;s->recoveryAuthorized=i->powered;
        s->recoveryRequested=i->powered;
    }
}
uint8_t boxStatus(const boxMode_t *s) {
    return (uint8_t)((s->unavailable?BOX_UNAVAILABLE:s->state)|(s->dataDirty?8:0)|(s->refValid?16:0));
}
