// Set detection and rep counting on the 20 Hz RecGym-unit stream.
// Plain C++ (no Arduino) so tools/sim.cpp can replay RecGym through it.
//
// Every 0.5 s the classifier looks at the last 3 s. A set starts when the same
// exercise wins N_START windows in a row with probability >= P_START. Reps are
// then counted retroactively from the start of the first of those windows, so
// the reps done while the classifier was deciding are not lost. The set ends
// after N_END windows that are not that exercise.
//
// Reps: project the gyro (or acc, for bench) onto its main axis, found once at
// set start, low-pass, and count cycles with an adaptive Schmitt trigger.
#pragma once
#include <stdint.h>
#include <string.h>
#include "classifier.h"
#ifdef USE_EI
// Edge Impulse model (our EI project): 2 s window, 20 Hz, same RecGym
// units and axes. Labels are ArmCurl, BenchPress, Null, Squat.
#ifdef ARDUINO
#include <exercise_recognition_inferencing.h>
#else  // PC build (tools/ei_native)
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#endif
#endif

#define HIST 512   // 25.6 s of 20 Hz history
#define HOP 10     // classify every 0.5 s
#define MAX_SETS 32
#define OTHER 3

struct SetRecord {
    int8_t ex;
    uint16_t reps;
    uint32_t start_ms, end_ms;
};

class RepCounter {
  public:
    float axis[3] = {1, 0, 0};
    float lp = 0, amp = 0, mean = 0;
    int side = 0;  // +1 above +thr, -1 below -thr, 0 not yet
    int halves = 0;
    uint32_t last_half_ms = 0;
    int reps = 0;
    // tuning (see tools/sim.cpp)
    float lp_alpha = 0.35f;    // 1st-order low-pass at 20 Hz
    float amp_alpha = 0.02f;   // amplitude tracker (~2.5 s)
    float thr_frac = 0.45f;    // hysteresis = thr_frac * amplitude
    uint32_t min_period_ms = 900;

    void reset(const float ax[3], float init_amp, float init_mean) {
        memcpy(axis, ax, sizeof(axis));
        lp = 0;
        amp = init_amp;
        mean = init_mean;
        side = 0;
        halves = 0;
        reps = 0;
        last_half_ms = 0;
    }
    // A rep is one full cycle (e.g. lift + lower). Count half-cycles in whichever
    // order they come, so the first one is not lost: reps = halves / 2, i.e. a
    // rep counts once it is complete, and one stray half-cycle does not add a rep.
    bool push(const float g[3], uint32_t t) {
        float s = g[0] * axis[0] + g[1] * axis[1] + g[2] * axis[2];
        mean += 0.01f * (s - mean);
        lp += lp_alpha * (s - mean - lp);
        amp += amp_alpha * (fabsf(lp) - amp);
        float thr = thr_frac * amp;
        int now = lp > thr ? 1 : (lp < -thr ? -1 : 0);
        if (now && now != side && t - last_half_ms >= min_period_ms / 2) {
            side = now;
            halves++;
            last_half_ms = t;
            int r = halves / 2;
            if (r != reps) {
                reps = r;
                return true;
            }
        }
        return false;
    }
};

// Per-exercise rep counter settings: which sensor (0 = acc, 3 = gyro) and filter.
struct RepParams {
    int sensor;
    float lp_alpha, thr_frac;
    uint32_t min_period_ms;
};

class Tracker {
  public:
    RepParams rep_cfg[3] = {
        // tuned on RecGym with tools/sim.cpp (RecGym sets are 10 reps)
        {3, 0.25f, 0.45f, 900},  // ArmCurl: gyro, 80% of sets within 1 rep
        {0, 0.25f, 0.60f, 900},  // BenchPress: acc, ~50% within 1 rep (weak wrist rotation)
        {3, 0.35f, 0.45f, 900},  // Squat: gyro, ~77% within 1 rep
    };
    // tuning
    float p_start = 0.6f;
    int n_start = 3;
    int n_end = 6;
    float p_keep = 0.15f;  // a window keeps the set alive if its exercise has at least this probability
    int min_reps = 3;  // shorter "sets" are dropped as false positives
#ifdef USE_EI
    bool use_ei = true;  // false = our own model (classifier.h)
#endif

    // live state (read by the web page)
    float prob[4] = {0, 0, 0, 1};
    int win_class = OTHER;
    int cur_ex = -1;  // -1 = no set
    uint32_t set_start_ms = 0, last_ex_ms = 0;
    uint32_t windows = 0;
    RepCounter counter;
    SetRecord sets[MAX_SETS];
    int n_sets = 0;  // total ever; sets[i % MAX_SETS]

    void clear() {
        n_hist = since_win = streak = other_streak = 0;
        cand = -1;
        cur_ex = -1;
        n_sets = 0;
    }

    int reps() const { return cur_ex >= 0 ? counter.reps : 0; }

    // close the current set (e.g. when inference is switched off)
    void finish() {
        if (cur_ex >= 0) end_set();
        streak = other_streak = 0;
        cand = -1;
    }

    // v: one 20 Hz sample in RecGym units/axes. Returns true when a window was classified.
    bool push(const float v[6], uint32_t t) {
        int i = n_hist % HIST;
        memcpy(hist[i], v, sizeof(float) * 6);
        hist_t[i] = t;
        n_hist++;
        if (cur_ex >= 0) counter.push(v + rep_cfg[cur_ex].sensor, t);
        if (n_hist < WIN || ++since_win < HOP) return false;
        since_win = 0;
        classify(t);
        return true;
    }

  private:
    float hist[HIST][6];
    uint32_t hist_t[HIST];
    uint32_t n_hist = 0;
    int since_win = 0, cand = -1, streak = 0, other_streak = 0, reps_at_last_ex = 0;

    const float *at(int back) const { return hist[(n_hist - 1 - back) % HIST]; }

    void classify(uint32_t t) {
        float win[WIN][N_CH], f[MODEL_N_FEAT];
        for (int k = 0; k < WIN; k++) memcpy(win[k], at(WIN - 1 - k), sizeof(float) * 6);
#ifdef USE_EI
        if (use_ei) {
            static float buf[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
            const int n = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
            for (int k = 0; k < n; k++) memcpy(&buf[k * 6], at(n - 1 - k), sizeof(float) * 6);
            signal_t sig;
            numpy::signal_from_buffer(buf, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &sig);
            ei_impulse_result_t res = {0};
            if (run_classifier(&sig, &res, false) == EI_IMPULSE_OK) {
                static const int to_ours[4] = {0, 1, 3, 2};  // EI label order -> ours
                for (int c = 0; c < 4; c++) prob[to_ours[c]] = res.classification[c].value;
            }
        } else
#endif
        {
            compute_features(win, f);
            mlp_predict(f, prob);
        }
        windows++;
        win_class = 0;
        for (int c = 1; c < 4; c++)
            if (prob[c] > prob[win_class]) win_class = c;

        int c = (win_class != OTHER && prob[win_class] >= p_start) ? win_class : -1;
        streak = (c >= 0 && c == cand) ? streak + 1 : (c >= 0 ? 1 : 0);
        cand = c;

        if (cur_ex >= 0) {
            if (prob[cur_ex] >= p_keep) {
                last_ex_ms = t;
                reps_at_last_ex = counter.reps;
                other_streak = 0;
            } else if (++other_streak >= n_end || (streak >= n_start && cand != cur_ex)) {
                end_set();
            }
        }
        if (cur_ex < 0 && streak >= n_start) start_set(cand, t);
    }

    void start_set(int ex, uint32_t t) {
        // first window of the streak started WIN + (n_start-1)*HOP samples ago
        int back = WIN + (n_start - 1) * HOP - 1;
        if (back >= (int)n_hist) back = n_hist - 1;
        cur_ex = ex;
        set_start_ms = hist_t[(n_hist - 1 - back) % HIST];
        last_ex_ms = t;
        other_streak = 0;

        // main axis of the counting sensor over the history since set start (power iteration)
        const int so = rep_cfg[ex].sensor;
        float m[3] = {0, 0, 0}, C[3][3] = {{0}};
        for (int k = 0; k <= back; k++)
            for (int a = 0; a < 3; a++) m[a] += at(k)[so + a] / (back + 1);
        for (int k = 0; k <= back; k++)
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++) C[a][b] += (at(k)[so + a] - m[a]) * (at(k)[so + b] - m[b]);
        float e[3] = {1, 1, 1};
        for (int it = 0; it < 30; it++) {
            float n[3], norm = 0;
            for (int a = 0; a < 3; a++) {
                n[a] = C[a][0] * e[0] + C[a][1] * e[1] + C[a][2] * e[2];
                norm += n[a] * n[a];
            }
            norm = sqrtf(norm) + 1e-12f;
            for (int a = 0; a < 3; a++) e[a] = n[a] / norm;
        }
        float var = 0, pm = m[0] * e[0] + m[1] * e[1] + m[2] * e[2];
        for (int k = 0; k <= back; k++) {
            float s = at(k)[so] * e[0] + at(k)[so + 1] * e[1] + at(k)[so + 2] * e[2] - pm;
            var += s * s / (back + 1);
        }
        // a sinusoid's mean |x| is 0.64 of its amplitude; the low-pass shaves a bit more
        counter.lp_alpha = rep_cfg[ex].lp_alpha;
        counter.thr_frac = rep_cfg[ex].thr_frac;
        counter.min_period_ms = rep_cfg[ex].min_period_ms;
        counter.reset(e, 0.6f * sqrtf(var), pm);
        for (int k = back; k >= 0; k--) counter.push(at(k) + so, hist_t[(n_hist - 1 - k) % HIST]);
        reps_at_last_ex = counter.reps;
    }

    void end_set() {
        if (reps_at_last_ex >= min_reps) {
            SetRecord &r = sets[n_sets % MAX_SETS];
            r.ex = cur_ex;
            r.reps = reps_at_last_ex;
            r.start_ms = set_start_ms;
            r.end_ms = last_ex_ms;
            n_sets++;
        }
        cur_ex = -1;
    }
};
