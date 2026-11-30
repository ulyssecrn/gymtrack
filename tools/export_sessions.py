"""Write RecGym wrist sessions as a flat binary for tools/sim.cpp.

Format per session: int32 subject, int32 session, int32 n, then n x (6 float32, int32 label).
Labels: 0 ArmCurl, 1 BenchPress, 2 Squat, 3 Other.
Usage: python3 export_sessions.py ../data/RecGym.csv ../data/wrist_sessions.bin
"""
import csv
import struct
import sys

CLASSES = ["ArmCurl", "BenchPress", "Squat"]
sessions = {}
with open(sys.argv[1], newline="") as f:
    for r in csv.DictReader(f):
        if r["Position"].strip().lower() != "wrist":
            continue
        key = (int(r["Subject"]), int(r["Session"]))
        w = r["Workout"].strip()
        sessions.setdefault(key, []).append(
            [float(r[c]) for c in ["A_x", "A_y", "A_z", "G_x", "G_y", "G_z"]] + [CLASSES.index(w) if w in CLASSES else 3])
with open(sys.argv[2], "wb") as out:
    for (subj, sess), rows in sorted(sessions.items()):
        out.write(struct.pack("<iii", subj, sess, len(rows)))
        for r in rows:
            out.write(struct.pack("<6fi", *r))
print(len(sessions), "sessions")
