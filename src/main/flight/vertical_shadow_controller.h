/*
 * Experimental upright vertical controller. No hardware interfaces.
 * GPL-3.0-or-later; units: m, s, m/s, m/s^2, blade-pitch degrees.
 */
#pragma once
#include <stdbool.h>
#include <math.h>

typedef enum { VH_OFF, VH_BRAKE, VH_HOLD, VH_LOCKOUT, VH_MOVE } vhMode_e;
typedef struct {
    float kp, ki, kd, altitudeKp, maxVelocity;
    float minPitch, maxPitch; // active profile/mixer intersection in degrees
    float hoverPitch; // fixed configured nominal upright hover feedforward, degrees
    float moveSpeed, minMoveSpeed, deadband, stickMin, stickMax, tiltComp;
} vhConfig_t;
typedef struct {
    bool requested, switchValid, eligible, attitudeAllowed;
    float dt, z, v, a, manualPitch;
    float cosTilt, appliedPitch;
    bool captureSampleValid;
} vhInput_t;
typedef struct {
    vhMode_e mode;
    bool hoverValid, observedOff, limited;
    bool captured, synchronized;
    float hover;
    float targetZ, targetV, settle, integral, filteredAccel;
    float engagePitch;
    float captureTime, captureSum, neutralPitch, stickSpan, tiltScale;
    float p, i, d, correction, command;
} vhController_t;

static inline float vhClamp(float x, float lo, float hi)
{
    return fminf(fmaxf(x, lo), hi);
}

// Rotorflight collective setpoint 1000 corresponds to nominal 12 degrees.
// The active rate curve and mixer input limits are in the same setpoint units.
#define VH_DEG_PER_SETPOINT 0.012f

static inline bool vhPitchBounds(float rateMin, float rateMax, float mixerMin, float mixerMax,
                                 float *minPitch, float *maxPitch)
{
    if (!isfinite(rateMin) || !isfinite(rateMax) || !isfinite(mixerMin) || !isfinite(mixerMax) ||
        rateMin >= rateMax || mixerMin >= mixerMax) {
        *minPitch = *maxPitch = 0;
        return false;
    }
    *minPitch = fmaxf(rateMin, mixerMin) * VH_DEG_PER_SETPOINT;
    *maxPitch = fminf(rateMax, mixerMax) * VH_DEG_PER_SETPOINT;
    return *minPitch < *maxPitch && *maxPitch > 0;
}

static inline float vhOutside(float value, float lo, float hi)
{
    return fabsf(value - vhClamp(value, lo, hi));
}

static inline bool vhIsActive(vhMode_e mode)
{
    return mode == VH_BRAKE || mode == VH_HOLD || mode == VH_MOVE;
}

static inline float vhTiltScale(float cosine, float fraction)
{
    if (fraction <= 0) return 1;
    return 1 + fraction * (1 / vhClamp(cosine, 0.25881905f, 1) - 1);
}

// Symmetric sensitivity in pitch-equivalent units; saturate the longer side.
static inline float vhMoveSpan(float neutral, float deadband, float stickMin, float stickMax)
{
    return fmaxf(0, fminf(stickMax - neutral - deadband, neutral - deadband - stickMin));
}

static inline float vhMoveVelocity(float pitch, float neutral, float deadband, float span, float minV, float maxV)
{
    if (span <= 0 || maxV <= 0) return 0;
    const float offset = pitch - neutral;
    if (fabsf(offset) <= deadband) return 0;
    const float fraction = vhClamp((fabsf(offset) - deadband) / span, 0, 1);
    minV = vhClamp(minV, 0, maxV);
    return copysignf(minV + fraction * (maxV - minV), offset);
}

static inline void vhClearOutput(vhController_t *s)
{
    s->targetV = s->targetZ = s->settle = s->integral = s->engagePitch = 0;
    s->p = s->i = s->d = s->correction = s->command = 0;
    s->limited = false;
    s->captured = s->synchronized = false;
    s->captureTime = s->captureSum = s->neutralPitch = s->stickSpan = 0;
    s->tiltScale = 1;
}

static inline void vhControllerStep(vhController_t *s, const vhConfig_t *c, const vhInput_t *in)
{
    // The fixed nominal hover is a configuration value, not a learned state.
    // Reject an unreachable baseline rather than silently moving it.
    s->hoverValid = isfinite(c->hoverPitch) && c->hoverPitch > 0 &&
        isfinite(c->minPitch) && isfinite(c->maxPitch) &&
        c->minPitch < c->maxPitch && c->hoverPitch >= c->minPitch && c->hoverPitch <= c->maxPitch;
    s->hover = s->hoverValid ? c->hoverPitch : 0;
    // Invalid data cannot enter the controller or generate a shadow request.
    const bool valid = s->hoverValid && isfinite(c->tiltComp) && c->tiltComp >= 0 && c->tiltComp <= 1 &&
        (c->tiltComp == 0 || isfinite(in->cosTilt)) &&
        isfinite(c->moveSpeed) && c->moveSpeed >= 0 && isfinite(c->minMoveSpeed) && c->minMoveSpeed >= 0 &&
        (c->moveSpeed == 0 || c->minMoveSpeed <= c->moveSpeed) && isfinite(c->deadband) && c->deadband >= 0 &&
        (c->moveSpeed == 0 || (isfinite(c->stickMin) && isfinite(c->stickMax) && c->stickMax > c->stickMin)) && in->switchValid && in->eligible && isfinite(in->dt) && in->dt > 0 && in->dt <= 0.1f &&
        isfinite(in->z) && isfinite(in->v) && isfinite(in->a) && isfinite(in->manualPitch) &&
        isfinite(c->minPitch) && isfinite(c->maxPitch) && c->minPitch < c->maxPitch && c->maxPitch > 0;
    if (!valid) {
        s->filteredAccel = 0;
        s->mode = (!in->switchValid || in->requested) ? VH_LOCKOUT : VH_OFF;
        s->observedOff = in->switchValid && !in->requested;
        vhClearOutput(s);
        return;
    }
    const float dt = in->dt;
    // 5 Hz first-order LPF on independent measured acceleration (no derivative kick).
    s->filteredAccel += (dt / (0.031831f + dt)) * (in->a - s->filteredAccel);
    if (in->requested && !in->attitudeAllowed) {
        s->mode = VH_LOCKOUT;
        s->observedOff = false;
        vhClearOutput(s);
        return;
    }

    if (!in->requested) {
        s->mode = VH_OFF;
        s->observedOff = true;
        vhClearOutput(s);
        return;
    }

    if (s->mode == VH_LOCKOUT) return;
    if (s->mode == VH_OFF) {
        if (!s->observedOff) {
            s->mode = VH_LOCKOUT;
            vhClearOutput(s);
            return;
        }
        s->observedOff = false;
        s->mode = VH_BRAKE;
        s->targetZ = in->z; // diagnostic only until HOLD
        s->targetV = s->settle = 0;
        // Start braking without cancelling P/D feedback to match pilot pitch.
        // Normal conditional integration begins below, including this step.
        s->integral = 0;
        s->engagePitch = vhClamp(in->manualPitch, c->minPitch, c->maxPitch);
    }
    const bool wasHold = s->mode == VH_HOLD;
    if (s->mode == VH_BRAKE) {
        s->targetV = 0;
        s->settle = fabsf(in->v) <= 0.15f ? s->settle + dt : 0;
        if (s->settle >= 0.30f) {
            s->targetZ = in->z;
            s->mode = VH_HOLD;
        }
    }
    // Capture only once, after one second in initial HOLD, from the applied
    // collective (prior PID cycle). Capture waits for engagement blend completion.
    if (wasHold && !s->captured && c->moveSpeed > 0) {
        if (in->captureSampleValid && isfinite(in->appliedPitch)) {
            const float sampleDt = fminf(dt, 1.0f - s->captureTime);
            s->captureSum += in->appliedPitch * sampleDt;
            s->captureTime += sampleDt;
            if (s->captureTime >= 0.999999f) {
                s->neutralPitch = s->captureSum / s->captureTime;
                s->captured = true;
            }
        } else {
            s->captureTime = s->captureSum = 0;
        }
    }
    if (s->captured) {
        s->stickSpan = vhMoveSpan(s->neutralPitch, c->deadband, c->stickMin, c->stickMax);
        const bool inBand = fabsf(in->manualPitch - s->neutralPitch) <= c->deadband;
        if (s->mode == VH_HOLD && !s->synchronized && inBand && s->stickSpan > 0)
            s->synchronized = true;
        if (s->synchronized && s->mode == VH_HOLD && !inBand && s->stickSpan > 0 && c->moveSpeed > 0)
            s->mode = VH_MOVE;
        if (s->mode == VH_MOVE) {
            if (inBand || s->stickSpan <= 0 || c->moveSpeed <= 0) {
                s->mode = VH_BRAKE;
                s->targetV = s->settle = 0;
            } else {
                s->targetV = vhMoveVelocity(in->manualPitch, s->neutralPitch, c->deadband, s->stickSpan, c->minMoveSpeed, c->moveSpeed);
            }
        }
    }
    if (s->mode == VH_HOLD) {
        s->targetV = vhClamp(c->altitudeKp * (s->targetZ - in->z), -c->maxVelocity, c->maxVelocity);
    }
    // Transform the actual output bounds into the unscaled PID domain.
    // All terms, including feedforward and negative collective, are scaled.
    s->tiltScale = vhTiltScale(in->cosTilt, c->tiltComp);
    const float correctionMin = c->minPitch / s->tiltScale - s->hover;
    const float correctionMax = c->maxPitch / s->tiltScale - s->hover;
    const float error = s->targetV - in->v;
    s->p = c->kp * error;
    s->d = -c->kd * s->filteredAccel;
    const float delta = c->ki * error * dt;
    const float current = s->p + s->integral + s->d;
    // Conditional integration: allow unwinding, never integrate into saturation.
    if (c->ki <= 0) s->integral = 0;
    else if (!((current >= correctionMax && delta > 0) ||
               (current <= correctionMin && delta < 0))) {
        const float next = vhClamp(s->integral + delta, correctionMin, correctionMax);
        const float before = s->p + s->d + next;
        if (vhOutside(before, correctionMin, correctionMax) <= vhOutside(current, correctionMin, correctionMax)) {
            s->integral = next;
        }
    }
    s->i = s->integral;
    const float raw = s->p + s->i + s->d;
    s->correction = vhClamp(raw, correctionMin, correctionMax);
    s->limited = fabsf(raw - s->correction) > 0.00001f;
    s->command = vhClamp((s->hover + s->correction) * s->tiltScale, c->minPitch, c->maxPitch);
}

// Blend only on entry. On release the caller bypasses the controller entirely.
static inline float vhBlendPitch(float entry, float command, unsigned elapsedUs, unsigned durationMs,
                                 float minPitch, float maxPitch)
{
    const float mix = durationMs ? vhClamp(elapsedUs / (durationMs * 1000.0f), 0, 1) : 1;
    return vhClamp(entry + mix * (command - entry), minPitch, maxPitch);
}

