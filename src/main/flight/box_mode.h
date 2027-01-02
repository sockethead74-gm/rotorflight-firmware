// GPL-3.0-or-later. Box Mode v0.1 standalone supervisory prototype.
// No actuator outputs, no Rotorflight dependencies.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t left, right, forward, rear;
    int16_t floor, ceiling;
} boxDimensions_t;
typedef enum { BOX_OFF=0, BOX_WAIT=1, BOX_ACTIVE=2, BOX_VIOLATED=3, BOX_UNAVAILABLE=4 } boxState_e;
typedef struct {
    boxState_e state;
    bool cycleRequired, dirty, dataDirty, unavailable, recoveryRequested;
    bool refValid, previousArmed, observedDisarmed;
    bool poweredSeen, recoveryAuthorized;
    bool floorRecovery; // latched with the violation once the floor is involved
    float home[3], sinHeading, cosHeading;
    boxDimensions_t dimensions;
} boxMode_t;
typedef struct {
    bool armed, selected, switchValid, regularHoldSelected, valid, powered, noConflict, flightAuthority;
    // valid includes full NEU estimator health, finite position and reference integrity.
    float p[3], headingRad;
    float predictedFloorDistance; // positive downward-stopping estimate, floor only
} boxInput_t;
void boxInit(boxMode_t *s, boxDimensions_t dims);
bool boxDimensionsValid(boxDimensions_t d);
bool boxSetDimensions(boxMode_t *s, boxDimensions_t d, bool armed);
bool boxAcknowledge(boxMode_t *s, boxDimensions_t echoed, bool armed);
bool boxAcknowledgeData(boxMode_t *s, boxDimensions_t echoed, bool armed, bool homeValid);
void boxInvalidateReference(boxMode_t *s);
void boxUpdate(boxMode_t *s, const boxInput_t *i);
bool boxLocalPosition(const boxMode_t *s, const float p[3], float local[3]);
uint8_t boxStatus(const boxMode_t *s);
float boxPredictFloorDistance(float upwardVelocity, float uprightCosTilt, float brakingAccel, float angularRateDeg, float angularAccelDeg);
