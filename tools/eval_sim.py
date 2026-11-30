"""Score tools/sim.cpp output: set detection per exercise and rep count spread.

RecGym has no rep labels, so true reps are estimated per set from the dominant
period (autocorrelation of the main gyro axis) times the set duration.
Usage: python3 eval_sim.py sets.csv [wrist_sessions.bin]
"""
import csv
import struct
import sys
from collections import defaultdict

import numpy as np

NAMES = ["ArmCurl", "BenchPress", "Squat"]
truth, det = defaultdict(list), defaultdict(list)
for r in csv.DictReader(open(sys.argv[1])):
    k = (int(r["subject"]), int(r["session"]))
    s, e = float(r["start_s"]), float(r["end_s"])
    if r["kind"] == "truth":
        if e - s >= 5:
            truth[k].append((int(r["ex"]), s, e))
    else:
        det[k].append((int(r["ex"]), int(r["reps"]), s, e))

signals = {}
if len(sys.argv) > 2:
    with open(sys.argv[2], "rb") as f:
        while (h := f.read(12)):
            subj, sess, n = struct.unpack("<iii", h)
            a = np.frombuffer(f.read(n * 28), dtype=np.dtype([("v", "<f4", 6), ("l", "<i4")]))
            signals[(subj, sess)] = a["v"]


def est_reps(sig, s, e):
    x = sig[int(s * 20):int(e * 20), 3:]
    x = x - x.mean(0)
    w = np.linalg.eigh(np.cov(x.T))[1][:, -1]
    p = x @ w
    ac = np.correlate(p, p, "full")[len(p) - 1:]
    lag = np.argmax(ac[20:120]) + 20
    return (e - s) * 20 / lag


hit = np.zeros((3, 4), int)  # true ex x detected ex (3 = missed)
false_pos = np.zeros(3, int)
rep_err = defaultdict(list)
for k in truth.keys() | det.keys():
    used = set()
    for ex, s, e in truth[k]:
        best, ov = None, 0
        for j, (dex, reps, ds, de) in enumerate(det[k]):
            o = min(e, de) - max(s, ds)
            if o > ov:
                best, ov = j, o
        if best is None or ov < 0.3 * (e - s):
            hit[ex, 3] += 1
            continue
        used.add(best)
        dex, reps, ds, de = det[k][best]
        hit[ex, dex] += 1
        if k in signals and dex == ex:
            rep_err[ex].append((reps, est_reps(signals[k], s, e)))
    for j, d in enumerate(det[k]):
        if j not in used:
            false_pos[d[0]] += 1

print("true set -> detected as", NAMES + ["missed"])
for i, n in enumerate(NAMES):
    print(f"  {n:10s} {hit[i]}  recall {hit[i, i] / hit[i].sum():.2f}   extra detections: {false_pos[i]}")
for ex, v in sorted(rep_err.items()):
    v = np.array(v)
    print(f"{NAMES[ex]:10s} reps counted median {np.median(v[:, 0]):.0f} (IQR {np.percentile(v[:, 0], 25):.0f}-{np.percentile(v[:, 0], 75):.0f}),"
          f" vs autocorr estimate: median |diff| {np.median(np.abs(v[:, 0] - v[:, 1])):.1f}, within 1 rep {np.mean(np.abs(v[:, 0] - v[:, 1]) <= 1.0):.0%}")
