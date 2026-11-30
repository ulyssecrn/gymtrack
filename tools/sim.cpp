// Replay RecGym sessions through the firmware's Tracker (same code as on the Nicla).
// Build: g++ -O2 -I../firmware/gymtrack sim.cpp -o sim
// Run:   ./sim ../data/wrist_sessions.bin > sets.csv
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include "tracker.h"

int main(int argc, char **argv) {
    FILE *f = fopen(argv[1], "rb");
    if (!f) return 1;
    int hdr[3];
    static Tracker tr;
    // optional end-of-set tuning from the environment: N_END, P_KEEP
    if (getenv("N_END")) tr.n_end = atoi(getenv("N_END"));
    if (getenv("P_KEEP")) tr.p_keep = atof(getenv("P_KEEP"));
    // optional override for one exercise: sim FILE ex sensor lp_alpha thr_frac min_period_ms
    if (argc >= 7) {
        RepParams &p = tr.rep_cfg[atoi(argv[2])];
        p = {atoi(argv[3]), (float)atof(argv[4]), (float)atof(argv[5]), (uint32_t)atoi(argv[6])};
    }
    printf("subject,session,kind,ex,reps,start_s,end_s\n");
    while (fread(hdr, 4, 3, f) == 3) {
        tr.clear();
        int prev = -1, seg_start = 0;
        for (int i = 0; i <= hdr[2]; i++) {
            float v[6];
            int lab = 3;
            if (i < hdr[2]) {
                if (fread(v, 4, 6, f) != 6 || fread(&lab, 4, 1, f) != 1) return 1;
            }
            if (lab != prev) {
                if (prev >= 0 && prev != 3)
                    printf("%d,%d,truth,%d,,%.1f,%.1f\n", hdr[0], hdr[1], prev, seg_start / 20.0, i / 20.0);
                prev = lab;
                seg_start = i;
            }
            if (i < hdr[2]) tr.push(v, (uint32_t)i * 50);
        }
        for (int k = 0; k < tr.n_sets && k < MAX_SETS; k++) {
            SetRecord &r = tr.sets[k];
            printf("%d,%d,det,%d,%d,%.1f,%.1f\n", hdr[0], hdr[1], r.ex, r.reps, r.start_ms / 1000.0, r.end_ms / 1000.0);
        }
        fflush(stdout);
    }
    return 0;
}
