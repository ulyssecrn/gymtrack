// Replay one of our recordings (CSV downloaded from the GymTrack page) through
// the firmware's preprocessing and tracker, and suggest unit calibration.
// Build: g++ -O2 -I../firmware/gymtrack replay.cpp -o replay
// Run:   ./replay ArmCurl_0.csv [ka kg]
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "preproc.h"
#include "tracker.h"

// RecGym wrist std (RecGym units) of each channel during each exercise, 3 s windows
static const float REF_STD[3][6] = {
    {0.020f, 0.016f, 0.019f, 0.014f, 0.071f, 0.047f},  // ArmCurl
    {0.025f, 0.013f, 0.011f, 0.010f, 0.017f, 0.025f},  // BenchPress
    {0.027f, 0.037f, 0.038f, 0.081f, 0.032f, 0.100f},  // Squat
};
static const char *NAMES[4] = {"ArmCurl", "BenchPress", "Squat", "Other"};

int main(int argc, char **argv) {
    FILE *f = fopen(argv[1], "r");
    if (!f) { perror(argv[1]); return 1; }
    static Preproc pre;
    static Tracker tr;
    if (argc >= 4) { pre.ka = atof(argv[2]); pre.kg = atof(argv[3]); }
#ifdef USE_EI
    if (getenv("OWN")) tr.use_ei = false;
#endif
    char line[256];
    fgets(line, sizeof(line), f);  // header
    double t, a[3], w[3], prev_t = -1;
    // running per-window std, to compare with RecGym
    static float buf[WIN][6];
    int nb = 0, n20 = 0;
    double sum_ratio[3][6] = {{0}};
    int n_ratio[3] = {0};
    int last_ex = -1, last_reps = 0;
    int win_counts[4] = {0};
    while (fgets(line, sizeof(line), f)) {
        if (sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &t, &a[0], &a[1], &a[2], &w[0], &w[1], &w[2]) != 7) continue;
        float af[3] = {(float)a[0], (float)a[1], (float)a[2]}, wf[3] = {(float)w[0], (float)w[1], (float)w[2]};
        // FLIP=bitmask: mirror Nicla axis i (acc and gyro) before preprocessing, to test RecGym axis signs
        static int flip = getenv("FLIP") ? atoi(getenv("FLIP")) : 0;
        for (int i = 0; i < 3; i++)
            if (flip >> i & 1) { af[i] = -af[i]; wf[i] = -wf[i]; }
        float dt = prev_t < 0 ? 1.0f / 104 : (float)(t - prev_t) / 1000.0f;
        prev_t = t;
        float s[6];
        if (!pre.push(af, wf, dt, s)) continue;
        // DUMP=file: write the preprocessed 20 Hz stream (RecGym units) as CSV
        static FILE *dump = getenv("DUMP") ? fopen(getenv("DUMP"), "w") : nullptr;
        if (dump) fprintf(dump, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s[0], s[1], s[2], s[3], s[4], s[5]);
        if (tr.push(s, (uint32_t)t)) win_counts[tr.win_class]++;
        for (int c = 0; c < 6; c++) buf[nb % WIN][c] = s[c];
        nb++;
        if (++n20 % 10 == 0 && nb >= WIN && tr.win_class < 3 && tr.prob[tr.win_class] > 0.6f) {
            int ex = tr.win_class;
            for (int c = 0; c < 6; c++) {
                float m = 0, v = 0;
                for (int k = 0; k < WIN; k++) m += buf[k][c] / WIN;
                for (int k = 0; k < WIN; k++) v += (buf[k][c] - m) * (buf[k][c] - m) / WIN;
                sum_ratio[ex][c] += sqrtf(v) / REF_STD[ex][c];
            }
            n_ratio[ex]++;
        }
        if (tr.cur_ex != last_ex) {
            if (tr.cur_ex >= 0) printf("%7.1f s  set start %s\n", t / 1000, NAMES[tr.cur_ex]);
            else printf("%7.1f s  set end\n", t / 1000);
            last_ex = tr.cur_ex;
            last_reps = 0;
        }
        if (tr.cur_ex >= 0 && tr.reps() != last_reps) {
            last_reps = tr.reps();
            printf("%7.1f s    rep %d\n", t / 1000, last_reps);
        }
    }
    tr.finish();
    int tot = win_counts[0] + win_counts[1] + win_counts[2] + win_counts[3];
    printf("\nwindows classified as: ArmCurl %d%%  BenchPress %d%%  Squat %d%%  Other %d%%\n", 100 * win_counts[0] / tot,
           100 * win_counts[1] / tot, 100 * win_counts[2] / tot, 100 * win_counts[3] / tot);
    printf("\nsets:\n");
    for (int k = 0; k < tr.n_sets && k < MAX_SETS; k++)
        printf("  %-10s %2d reps  %5.1f-%5.1f s\n", NAMES[tr.sets[k].ex], tr.sets[k].reps,
               tr.sets[k].start_ms / 1000.0, tr.sets[k].end_ms / 1000.0);
    printf("\nour std / RecGym std during confident windows (1.0 = scales match):\n");
    for (int ex = 0; ex < 3; ex++) {
        if (!n_ratio[ex]) continue;
        printf("  %-10s acc %.2f %.2f %.2f  gyro %.2f %.2f %.2f  (%d windows)\n", NAMES[ex],
               sum_ratio[ex][0] / n_ratio[ex], sum_ratio[ex][1] / n_ratio[ex], sum_ratio[ex][2] / n_ratio[ex],
               sum_ratio[ex][3] / n_ratio[ex], sum_ratio[ex][4] / n_ratio[ex], sum_ratio[ex][5] / n_ratio[ex], n_ratio[ex]);
    }
    printf("  divide ka (now %.4f) by the acc ratio and kg (now %.7f) by the gyro ratio of the main axes\n", pre.ka, pre.kg);
    return 0;
}
