/*
 * Experimental vertical inertial/barometric estimator (shadow mode only).
 * Coordinates: positive up; SI units. No actuator interfaces.
 */
#pragma once
#include <stdbool.h>
#include <math.h>

typedef struct {
    float z, v, bias;
    float p[3][3];
} verticalEstimator_t;

static inline void verticalEstimatorReset(verticalEstimator_t *s, float altitude)
{
    *s = (verticalEstimator_t){ .z = altitude, .p = {
        {0.25f, 0, 0}, {0, 1.0f, 0}, {0, 0, 0.25f}
    }};
}

static inline bool verticalEstimatorHealthy(const verticalEstimator_t *s)
{
    if (!isfinite(s->z) || !isfinite(s->v) || !isfinite(s->bias)) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        if (!(s->p[i][i] > 0.0f)) {
            return false;
        }
        for (int j = 0; j < 3; j++) {
            if (!isfinite(s->p[i][j])) {
                return false;
            }
        }
    }
    return true;
}

static inline void verticalEstimatorPredict(verticalEstimator_t *s, float a, float dt)
{
    const float dt2 = dt * dt;
    const float h = 0.5f * dt2;
    const float corrected = a - s->bias;
    s->z += s->v * dt + h * corrected;
    s->v += dt * corrected;

    // F P F^T, with acceleration white noise and a slow bias random walk.
    const float f[3][3] = {{1, dt, -h}, {0, 1, -dt}, {0, 0, 1}};
    float fp[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            fp[i][j] = f[i][0] * s->p[0][j] + f[i][1] * s->p[1][j] + f[i][2] * s->p[2][j];
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int j = i; j < 3; j++) {
            const float p = fp[i][0] * f[j][0] + fp[i][1] * f[j][1] + fp[i][2] * f[j][2];
            s->p[i][j] = s->p[j][i] = p;
        }
    }
    const float qa = 0.8f;    // acceleration process-noise spectral density (initial test value)
    const float qb = 0.003f;  // effective bias random-walk spectral density
    s->p[0][0] += qa * dt2 * dt / 3.0f;
    s->p[0][1] += qa * dt2 * 0.5f;
    s->p[1][0] = s->p[0][1];
    s->p[1][1] += qa * dt;
    s->p[2][2] += qb * dt;
}

// Scalar position observation H=[1,0,0]. Returns false for an outlier; state stays unchanged.
static inline bool verticalEstimatorUpdateBaro(verticalEstimator_t *s, float measured, float *innovation)
{
    const float r = 0.25f; // provisional 0.5 m standard deviation, to be tuned from logs
    const float e = measured - s->z;
    const float variance = s->p[0][0] + r;
    *innovation = e;
    if (!isfinite(e) || !isfinite(variance) || variance <= 0.0f || e * e > 16.0f * variance) {
        return false;
    }
    const float c[3] = {s->p[0][0], s->p[1][0], s->p[2][0]};
    const float k[3] = {c[0] / variance, c[1] / variance, c[2] / variance};
    s->z += k[0] * e;
    s->v += k[1] * e;
    s->bias += k[2] * e;
    for (int i = 0; i < 3; i++) {
        for (int j = i; j < 3; j++) {
            const float p = s->p[i][j] - k[i] * c[j];
            s->p[i][j] = s->p[j][i] = p;
        }
    }
    return verticalEstimatorHealthy(s);
}

