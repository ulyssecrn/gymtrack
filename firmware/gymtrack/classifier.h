// Feature extraction and MLP inference. Must match features() in
// model/train_recgym.py exactly. Plain C++ so tools/sim.cpp can use it too.
#pragma once
#include <math.h>
#ifdef MODEL_DATA_FILE  // tools/sim.cpp can swap in the held-out model
#include MODEL_DATA_FILE
#else
#include "model_data.h"
#endif

#define WIN 60  // 3 s at 20 Hz
#define N_CH 6

static const int FEAT_BANDS[5][2] = {{1, 2}, {3, 4}, {5, 7}, {8, 12}, {13, 30}};

// win[t][c]: RecGym units (acc x3, gyro x3, RecGym axis order). f: MODEL_N_FEAT values.
inline void compute_features(const float win[WIN][N_CH], float *f) {
    static float cos_t[WIN], sin_t[WIN], hann[WIN];
    static bool tables = false;
    if (!tables) {
        for (int n = 0; n < WIN; n++) {
            cos_t[n] = cosf(2.0f * (float)M_PI * n / WIN);
            sin_t[n] = sinf(2.0f * (float)M_PI * n / WIN);
            hann[n] = 0.5f - 0.5f * cos_t[n];
        }
        tables = true;
    }
    float xc[WIN][N_CH], sd[N_CH];
    for (int c = 0; c < N_CH; c++) {
        float m = 0;
        for (int t = 0; t < WIN; t++) m += win[t][c];
        m /= WIN;
        float v = 0;
        for (int t = 0; t < WIN; t++) {
            xc[t][c] = win[t][c] - m;
            v += xc[t][c] * xc[t][c];
        }
        sd[c] = sqrtf(v / WIN);
        f[c] = logf(sd[c] + 1e-4f);
    }
    // |DFT|^2 of the Hann-windowed signal, summed per band
    for (int c = 0; c < N_CH; c++) {
        float power[31];
        for (int k = 1; k <= 30; k++) {
            float re = 0, im = 0;
            for (int n = 0; n < WIN; n++) {
                int i = (k * n) % WIN;
                float x = xc[n][c] * hann[n];
                re += x * cos_t[i];
                im -= x * sin_t[i];
            }
            power[k] = re * re + im * im;
        }
        for (int b = 0; b < 5; b++) {
            float s = 0;
            for (int k = FEAT_BANDS[b][0]; k <= FEAT_BANDS[b][1]; k++) s += power[k];
            f[N_CH + b * N_CH + c] = logf(s + 1e-6f);
        }
    }
    int o = N_CH + 5 * N_CH;
    for (int i = 0; i < N_CH; i++)
        for (int j = i + 1; j < N_CH; j++) {
            float s = 0;
            for (int t = 0; t < WIN; t++) s += xc[t][i] * xc[t][j];
            f[o++] = fabsf(s / WIN) / (sd[i] * sd[j] + 1e-8f);
        }
}

inline void mlp_predict(const float *feat, float *prob) {
    float a[64], b[64];
    for (int i = 0; i < MODEL_N_FEAT; i++) a[i] = (feat[i] - MODEL_MU[i]) / MODEL_SD[i];
    for (int l = 0; l < MODEL_N_LAYERS; l++) {
        int n_in = MODEL_SIZES[l], n_out = MODEL_SIZES[l + 1];
        for (int j = 0; j < n_out; j++) {
            float s = MODEL_B[l][j];
            for (int i = 0; i < n_in; i++) s += a[i] * MODEL_W[l][i * n_out + j];
            b[j] = (l < MODEL_N_LAYERS - 1 && s < 0) ? 0 : s;
        }
        for (int j = 0; j < n_out; j++) a[j] = b[j];
    }
    float mx = a[0], sum = 0;
    for (int j = 1; j < MODEL_N_CLASSES; j++) mx = a[j] > mx ? a[j] : mx;
    for (int j = 0; j < MODEL_N_CLASSES; j++) sum += (prob[j] = expf(a[j] - mx));
    for (int j = 0; j < MODEL_N_CLASSES; j++) prob[j] /= sum;
}
