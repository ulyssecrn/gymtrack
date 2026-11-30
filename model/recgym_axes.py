"""Infer RecGym's wrist IMU axes and units from the data itself.

RecGym does not document how the sensor was mounted, its units, or how the
data was "normalized". From the pocket rows we could recover, every channel is
scaled to 0..1 with 0.5 = zero, and gravity is removed (1 s means stay within
~0.01 of 0.5 even when posture changes), so the mean acceleration does NOT give
the gravity direction. What still identifies the axes is which one moves most.

This prints, for the wrist position:
  - overall per-channel mean/std/min/max (to confirm the 0..1 scaling)
  - per-exercise acc and gyro std per axis (for ArmCurl, the largest gyro axis
    is the elbow-flexion axis; for BenchPress and Squat, the largest acc axis is
    the direction the wrist travels)

Usage: python3 recgym_axes.py RecGym.csv
"""

import csv
import sys

import numpy as np

CHANNELS = ["A_x", "A_y", "A_z", "G_x", "G_y", "G_z"]
CLASSES = ["ArmCurl", "BenchPress", "Squat", "Null"]


def load_wrist(path):
    rows = {c: [] for c in CLASSES}
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for r in reader:
            if r["Position"].strip().lower() != "wrist":
                continue
            w = r["Workout"].strip()
            if w in rows:
                rows[w].append([float(r[c]) for c in CHANNELS])
    return {c: np.array(v) for c, v in rows.items() if v}


def main(path):
    data = load_wrist(path)
    allrows = np.concatenate(list(data.values()))
    np.set_printoptions(precision=3, suppress=True)
    print(f"wrist rows: {len(allrows)}  ({', '.join(f'{c}={len(v)}' for c, v in data.items())})")
    print(f"channels:        {CHANNELS}")
    print(f"overall mean:    {allrows.mean(0)}")
    print(f"overall std:     {allrows.std(0)}")
    print(f"overall min:     {allrows.min(0)}")
    print(f"overall max:     {allrows.max(0)}")

    for c, v in data.items():
        acc, gyr = v[:, :3], v[:, 3:]
        mean_acc = acc.mean(0)
        mag = np.linalg.norm(acc, axis=1)
        print(f"\n== {c} ({len(v)} rows)")
        print(f"  mean acc (gravity dir):  {mean_acc}  |mean|={np.linalg.norm(mean_acc):.3f}")
        print(f"  acc magnitude mean/std:  {mag.mean():.3f} / {mag.std():.3f}")
        print(f"  acc std per axis:        {acc.std(0)}")
        print(f"  gyro std per axis:       {gyr.std(0)}  -> dominant G_{'xyz'[gyr.std(0).argmax()]}")


if __name__ == "__main__":
    main(sys.argv[1])
