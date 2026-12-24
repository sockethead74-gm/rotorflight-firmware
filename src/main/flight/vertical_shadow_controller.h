/*
 * Experimental vertical controller, shadow only. No actuator interfaces.
 * GPL-3.0-or-later; units: m, s, m/s, m/s^2, blade-pitch degrees.
 */
#pragma once
#include <stdbool.h>
#include <math.h>

typedef enum { VS_OFF, VS_BRAKE, VS_HOLD, VS_LOCKOUT } vsMode_e;
typedef struct {
    float kp, ki, kd, altitudeKp, maxVelocity, maxCorrection;
    float minPitch, maxPitch; // active profile/mixer intersection in degrees
} vsConfig_t;
typedef struct {
    bool requested, switchValid, eligible, attitudeAllowed, learnEligible;
    float dt, z, v, a, manualPitch;
} vsInput_t;
typedef struct {
    vsMode_e mode;
    bool hoverValid, observedOff, limited, learning;
    float hover, hoverAge, learnTime, learnMean, learnStart;
    float targetZ, targetV, settle, integral, filteredAccel;
    float p, i, d, correction, command;
} vsController_t;

static inline float vsClamp(float x, float lo, float hi)
{
    return fminf(fmaxf(x, lo), hi);
}

// Rotorflight collective setpoint 1000 corresponds to nominal 12 degrees.
// The active rate curve and mixer input limits are in the same setpoint units.
#define VS_DEG_PER_SETPOINT 0.012f

static inline bool vsPitchBounds(float rateMin, float rateMax, float mixerMin, float mixerMax,
                                 float *minPitch, float *maxPitch)
{
    if (!isfinite(rateMin) || !isfinite(rateMax) || !isfinite(mixerMin) || !isfinite(mixerMax) ||
        rateMin >= rateMax || mixerMin >= mixerMax) {
        *minPitch = *maxPitch = 0;
        return false;
    }
    *minPitch = fmaxf(rateMin, mixerMin) * VS_DEG_PER_SETPOINT;
    *maxPitch = fminf(rateMax, mixerMax) * VS_DEG_PER_SETPOINT;
    return *minPitch < *maxPitch && *maxPitch > 0;
}

static inline float vsOutside(float value, float lo, float hi)
{
    return fabsf(value - vsClamp(value, lo, hi));
}

static inline void vsClearOutput(vsController_t *s)
{
    s->targetV = s->targetZ = s->settle = s->integral = 0;
    s->p = s->i = s->d = s->correction = s->command = 0;
    s->limited = false;
}

static inline void vsControllerStep(vsController_t *s, const vsConfig_t *c, const vsInput_t *in)
{
    // Invalid data cannot enter the controller or generate a shadow request.
    const bool valid = in->switchValid && in->eligible && isfinite(in->dt) && in->dt > 0 && in->dt <= 0.1f &&
        isfinite(in->z) && isfinite(in->v) && isfinite(in->a) && isfinite(in->manualPitch) &&
        isfinite(c->minPitch) && isfinite(c->maxPitch) && c->minPitch < c->maxPitch && c->maxPitch > 0;
    s->learning = false;
    if (!valid) {
        s->hoverValid = false;
        s->learnTime = s->hoverAge = s->filteredAccel = 0;
        s->mode = (!in->switchValid || in->requested) ? VS_LOCKOUT : VS_OFF;
        s->observedOff = in->switchValid && !in->requested;
        vsClearOutput(s);
        return;
    }
    const float dt = in->dt;
    if (s->learnTime > 0 && (s->learnMean < c->minPitch || s->learnMean > c->maxPitch ||
        s->learnStart < c->minPitch || s->learnStart > c->maxPitch)) {
        s->learnTime = 0;
    }
    // Profile/mixer limits are live. A previously learned pitch outside a changed
    // envelope is no longer usable; require a valid manual learning window again.
    if (s->hoverValid && (s->hover < c->minPitch || s->hover > c->maxPitch)) {
        s->hoverValid = false;
        s->learnTime = 0;
        if (in->requested) {
            s->mode = VS_LOCKOUT;
            s->observedOff = false;
            vsClearOutput(s);
            return;
        }
    }
    // 5 Hz first-order LPF on independent measured acceleration (no derivative kick).
    s->filteredAccel += (dt / (0.031831f + dt)) * (in->a - s->filteredAccel);
    s->hoverAge = fminf(s->hoverAge + dt, 3600.0f);
    if (in->requested && !in->attitudeAllowed) {
        s->mode = VS_LOCKOUT;
        s->observedOff = false;
        s->learnTime = 0;
        vsClearOutput(s);
        return;
    }

    if (!in->requested) {
        s->mode = VS_OFF;
        s->observedOff = true;
        vsClearOutput(s);
        // Learn only in manual settled flight, with a contiguous 1 s stable window.
        if (in->attitudeAllowed && in->learnEligible && fabsf(in->v) <= 0.10f && fabsf(in->a) <= 0.30f && in->manualPitch > 0 &&
            in->manualPitch >= c->minPitch && in->manualPitch <= c->maxPitch) {
            if (s->learnTime <= 0 || fabsf(in->manualPitch - s->learnStart) > 0.25f) {
                s->learnTime = 0;
                s->learnMean = s->learnStart = in->manualPitch;
            }
            if (s->learnTime < 1.0f) {
                s->learnMean += (in->manualPitch - s->learnMean) * (dt / (s->learnTime + dt));
                s->learnTime += dt;
            } else {
                s->learnMean += (in->manualPitch - s->learnMean) * (dt / (1.0f + dt));
            }
            if (s->learnTime >= 1.0f) {
                s->hover = s->learnMean;
                s->hoverValid = true;
                s->hoverAge = 0;
                s->learning = true;
            }
        } else {
            s->learnTime = 0;
        }
        return;
    }

    s->learnTime = 0;
    if (s->mode == VS_LOCKOUT) return;
    if (s->mode == VS_OFF) {
        if (!s->observedOff || !s->hoverValid || s->hoverAge > 60.0f) {
            s->mode = VS_LOCKOUT;
            vsClearOutput(s);
            return;
        }
        s->observedOff = false;
        s->mode = VS_BRAKE;
        s->targetZ = in->z; // diagnostic only until HOLD
        s->targetV = s->settle = 0;
        // Match manual pitch at entry if feasible inside the correction envelope.
        const float initialP = -c->kp * in->v;
        const float initialD = -c->kd * s->filteredAccel;
        s->integral = c->ki > 0 ? vsClamp(in->manualPitch - s->hover - initialP - initialD,
            -c->maxCorrection, c->maxCorrection) : 0;
    }
    if (s->mode == VS_BRAKE) {
        s->targetV = 0;
        s->settle = fabsf(in->v) <= 0.15f ? s->settle + dt : 0;
        if (s->settle >= 0.30f) {
            s->targetZ = in->z;
            s->mode = VS_HOLD;
        }
    }
    if (s->mode == VS_HOLD) {
        s->targetV = vsClamp(c->altitudeKp * (s->targetZ - in->z), -c->maxVelocity, c->maxVelocity);
    }
    // Limit correction in both directions using the intersection of the fixed
    // +/-2 deg hover envelope and the live (possibly asymmetric) command bounds.
    const float correctionMin = fmaxf(-c->maxCorrection, c->minPitch - s->hover);
    const float correctionMax = fminf(c->maxCorrection, c->maxPitch - s->hover);
    const float error = s->targetV - in->v;
    s->p = c->kp * error;
    s->d = -c->kd * s->filteredAccel;
    const float delta = c->ki * error * dt;
    const float current = s->p + s->integral + s->d;
    // Conditional integration: allow unwinding, never integrate into saturation.
    if (c->ki <= 0) s->integral = 0;
    else if (!((current >= correctionMax && delta > 0) ||
               (current <= correctionMin && delta < 0))) {
        const float next = vsClamp(s->integral + delta, -c->maxCorrection, c->maxCorrection);
        const float before = s->p + s->d + next;
        if (vsOutside(before, correctionMin, correctionMax) <= vsOutside(current, correctionMin, correctionMax)) {
            s->integral = next;
        }
    }
    s->i = s->integral;
    const float raw = s->p + s->i + s->d;
    s->correction = vsClamp(raw, correctionMin, correctionMax);
    s->limited = fabsf(raw - s->correction) > 0.00001f;
    s->command = vsClamp(s->hover + s->correction, c->minPitch, c->maxPitch);
}
