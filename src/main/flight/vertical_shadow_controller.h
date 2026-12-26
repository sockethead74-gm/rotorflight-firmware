/*
 * Experimental upright vertical controller. No hardware interfaces.
 * GPL-3.0-or-later; units: m, s, m/s, m/s^2, blade-pitch degrees.
 */
#pragma once
#include <stdbool.h>
#include <math.h>

typedef enum { VS_OFF, VS_BRAKE, VS_HOLD, VS_LOCKOUT } vsMode_e;
typedef struct {
    float kp, ki, kd, altitudeKp, maxVelocity;
    float minPitch, maxPitch; // active profile/mixer intersection in degrees
    float hoverPitch; // fixed configured nominal upright hover feedforward, degrees
} vsConfig_t;
typedef struct {
    bool requested, switchValid, eligible, attitudeAllowed;
    float dt, z, v, a, manualPitch;
} vsInput_t;
typedef struct {
    vsMode_e mode;
    bool hoverValid, observedOff, limited;
    float hover;
    float targetZ, targetV, settle, integral, filteredAccel;
    float engagePitch;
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
    s->targetV = s->targetZ = s->settle = s->integral = s->engagePitch = 0;
    s->p = s->i = s->d = s->correction = s->command = 0;
    s->limited = false;
}

static inline void vsControllerStep(vsController_t *s, const vsConfig_t *c, const vsInput_t *in)
{
    // The fixed nominal hover is a configuration value, not a learned state.
    // Reject an unreachable baseline rather than silently moving it.
    s->hoverValid = isfinite(c->hoverPitch) && c->hoverPitch > 0 &&
        isfinite(c->minPitch) && isfinite(c->maxPitch) &&
        c->minPitch < c->maxPitch && c->hoverPitch >= c->minPitch && c->hoverPitch <= c->maxPitch;
    s->hover = s->hoverValid ? c->hoverPitch : 0;
    // Invalid data cannot enter the controller or generate a shadow request.
    const bool valid = s->hoverValid && in->switchValid && in->eligible && isfinite(in->dt) && in->dt > 0 && in->dt <= 0.1f &&
        isfinite(in->z) && isfinite(in->v) && isfinite(in->a) && isfinite(in->manualPitch) &&
        isfinite(c->minPitch) && isfinite(c->maxPitch) && c->minPitch < c->maxPitch && c->maxPitch > 0;
    if (!valid) {
        s->filteredAccel = 0;
        s->mode = (!in->switchValid || in->requested) ? VS_LOCKOUT : VS_OFF;
        s->observedOff = in->switchValid && !in->requested;
        vsClearOutput(s);
        return;
    }
    const float dt = in->dt;
    // 5 Hz first-order LPF on independent measured acceleration (no derivative kick).
    s->filteredAccel += (dt / (0.031831f + dt)) * (in->a - s->filteredAccel);
    if (in->requested && !in->attitudeAllowed) {
        s->mode = VS_LOCKOUT;
        s->observedOff = false;
        vsClearOutput(s);
        return;
    }

    if (!in->requested) {
        s->mode = VS_OFF;
        s->observedOff = true;
        vsClearOutput(s);
        return;
    }

    if (s->mode == VS_LOCKOUT) return;
    if (s->mode == VS_OFF) {
        if (!s->observedOff) {
            s->mode = VS_LOCKOUT;
            vsClearOutput(s);
            return;
        }
        s->observedOff = false;
        s->mode = VS_BRAKE;
        s->targetZ = in->z; // diagnostic only until HOLD
        s->targetV = s->settle = 0;
        // Start braking without cancelling P/D feedback to match pilot pitch.
        // Normal conditional integration begins below, including this step.
        s->integral = 0;
        s->engagePitch = vsClamp(in->manualPitch, c->minPitch, c->maxPitch);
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
    // Use the entire upright collective range, not a symmetric hover envelope.
    const float correctionMin = c->minPitch - s->hover;
    const float correctionMax = c->maxPitch - s->hover;
    const float error = s->targetV - in->v;
    s->p = c->kp * error;
    s->d = -c->kd * s->filteredAccel;
    const float delta = c->ki * error * dt;
    const float current = s->p + s->integral + s->d;
    // Conditional integration: allow unwinding, never integrate into saturation.
    if (c->ki <= 0) s->integral = 0;
    else if (!((current >= correctionMax && delta > 0) ||
               (current <= correctionMin && delta < 0))) {
        const float next = vsClamp(s->integral + delta, correctionMin, correctionMax);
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

// Blend only on entry. On release the caller bypasses the controller entirely.
static inline float vsBlendPitch(float entry, float command, unsigned elapsedUs, unsigned durationMs,
                                 float minPitch, float maxPitch)
{
    const float mix = durationMs ? vsClamp(elapsedUs / (durationMs * 1000.0f), 0, 1) : 1;
    return vsClamp(entry + mix * (command - entry), minPitch, maxPitch);
}
