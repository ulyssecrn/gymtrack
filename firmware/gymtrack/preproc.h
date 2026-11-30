// Nicla IMU (104 Hz, g and deg/s, Nicla axes) -> RecGym-style 20 Hz samples.
//
// 1. Gravity removal: track the gravity vector in the sensor frame by rotating it
//    with the gyro and pulling it slowly toward the accelerometer (complementary
//    filter, ~1 s). RecGym's acc is linear acceleration (gravity removed even
//    while the wrist rotates during curls), so a plain high-pass is not enough.
// 2. Average every 5 samples: 104 Hz -> 20.8 Hz (RecGym is 20 Hz).
// 3. Axis order: RecGym X = along the forearm = Nicla Y, RecGym Y = across the
//    wrist = Nicla X, RecGym Z = out of the wrist = Nicla Z (camera up, USB toward
//    the elbow). Signs do not matter: every classifier feature is sign-invariant,
//    so the left wrist works too.
// 4. Scale to RecGym units (0..1, 0.5 = zero). KA and KG are estimated from
//    RecGym's typical curl/bench amplitudes; the model was trained to tolerate
//    x0.6..x1.6 errors. Recalibrate them from our own recordings.
#pragma once
#include <math.h>

struct Preproc {
    float ka = 1.0f / 3.2f;     // RecGym units per g
    float kg = 1.0f / 1750.0f;  // RecGym units per deg/s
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
        static const int map[3] = {1, 0, 2};
        for (int i = 0; i < 3; i++) {
            out[i] = 0.5f + ka * sum[map[i]] / 5;
            out[3 + i] = 0.5f + kg * sum[3 + map[i]] / 5;
        }
        for (int i = 0; i < 6; i++) sum[i] = 0;
        n = 0;
        return true;
    }
};
