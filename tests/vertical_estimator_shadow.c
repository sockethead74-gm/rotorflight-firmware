#include <assert.h>
#include <stdio.h>
#include "../src/main/flight/vertical_estimator.h"

int main(void)
{
    verticalEstimator_t x;
    verticalEstimatorReset(&x, 0.0f);
    float e;
    // 30 s with stationary vehicle, constant 0.1 m/s^2 acceleration bias, 25 Hz baro.
    for (int i = 1; i <= 3000; i++) {
        verticalEstimatorPredict(&x, 0.1f, 0.01f);
        if (i % 4 == 0) assert(verticalEstimatorUpdateBaro(&x, 0.0f, &e));
        assert(verticalEstimatorHealthy(&x));
    }
    assert(fabsf(x.z) < 0.05f && fabsf(x.v) < 0.05f && fabsf(x.bias - 0.1f) < 0.03f);
    printf("Stationary/bias: z=%.4f v=%.4f bias=%.4f\n", x.z, x.v, x.bias);
    // Smooth climb: accelerate 1 second, decelerate 1 second -> +1 m, then hover.
    float z = 0.0f, v = 0.0f;
    for (int i = 1; i <= 1000; i++) {
        const float a = i <= 100 ? 1.0f : i <= 200 ? -1.0f : 0.0f;
        z += 0.01f * v + 0.00005f * a;
        v += a * 0.01f;
        verticalEstimatorPredict(&x, a + 0.1f, 0.01f);
        if (i % 4 == 0) assert(verticalEstimatorUpdateBaro(&x, z, &e));
        assert(verticalEstimatorHealthy(&x));
        assert(fabsf(x.z - z) < 0.1f && fabsf(x.v - v) < 0.1f);
    }
    printf("Climb: true %.4f estimated %.4f v=%.4f\n", z, x.z, x.v);
    const float before = x.z;
    assert(!verticalEstimatorUpdateBaro(&x, z + 20.0f, &e));
    assert(x.z == before);
    assert(!verticalEstimatorUpdateBaro(&x, NAN, &e));
    printf("Outlier and non-finite baro rejection: passed\n");
}

