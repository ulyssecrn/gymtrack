// Nicla IMU (104 Hz, g and deg/s, Nicla axes) -> RecGym-style 20 Hz samples.
//
// 1. Gravity removal: track the gravity vector in the sensor frame by rotating it
//    with the gyro and pulling it slowly toward the accelerometer (complementary
//    filter, ~1 s). RecGym's acc is linear acceleration (gravity removed even
//    while the wrist rotates during curls), so a plain high-pass is not enough.
// 2. Average every 5 samples: 104 Hz -> 20.8 Hz (RecGym is 20 Hz).
// 3. Axes: the Nicla's axes line up with RecGym's (curls rotate mostly about
//    Y, then Z, least about X, as in RecGym), with X and Y mirrored, i.e. the
//    sensor turned 180 degrees flat on the wrist. Found on our first recordings
//    (data/recordings, 2026-11-30) with tools/replay: the Edge Impulse model's
//    features depend on axis signs; our own model's do not.
// 4. Scale to RecGym units (0..1, 0.5 = zero). KG from our curls (94 deg/s on
//    the main axis = RecGym's 0.070), KA from the replay sweep (0.15/g gave the
//    best curl/other separation for the Edge Impulse model).
#pragma once
#include <math.h>

struct Preproc {
    float ka = 0.15f;           // RecGym units per g
    float kg = 1.0f / 1350.0f;  // RecGym units per deg/s
    float g[3] = {0, 0, 1};
    float sum[6] = {0};
    int n = 0;
    bool init = false;

    // a: g, w: deg/s, dt: s. Writes out[6] and returns true every 5th sample.
    bool push(const float a[3], const float w[3], float dt, float out[6]) {
        if (!init) {
            for (int i = 0; i < 3; i++) g[i] = a[i];
            init = true;
        }
        const float r = dt * (float)M_PI / 180.0f;
        float c[3] = {w[1] * g[2] - w[2] * g[1], w[2] * g[0] - w[0] * g[2], w[0] * g[1] - w[1] * g[0]};
        for (int i = 0; i < 3; i++) g[i] -= r * c[i];  // dg/dt = -w x g
        float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        float alpha = dt / 1.0f;
        if (fabsf(an - 1.0f) > 0.25f) alpha *= 0.1f;  // trust the gyro during hard accelerations
        for (int i = 0; i < 3; i++) {
            g[i] += alpha * (a[i] - g[i]);
            sum[i] += a[i] - g[i];
            sum[3 + i] += w[i];
        }
        if (++n < 5) return false;
        static const float sign[3] = {-1, -1, 1};
        for (int i = 0; i < 3; i++) {
            out[i] = 0.5f + sign[i] * ka * sum[i] / 5;
            out[3 + i] = 0.5f + sign[i] * kg * sum[3 + i] / 5;
        }
        for (int i = 0; i < 6; i++) sum[i] = 0;
        n = 0;
        return true;
    }
};
