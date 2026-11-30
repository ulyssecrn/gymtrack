"""Train the GymTrack exercise classifier on RecGym (wrist) and export it as C.

Classes: ArmCurl, BenchPress, Squat, Other (Null plus every other RecGym activity:
walking, running, leg machines...), so moving around the gym is not counted.

Input: 3 s windows (60 samples at 20 Hz) of RecGym-scaled linear acceleration and
gyro, in RecGym axis order. Features are sign-invariant (std, band powers, |corr|),
because the signs of the RecGym axes relative to the Nicla are unknown. The
on-device code in firmware/gymtrack/classifier.h computes exactly the same thing.

Training randomly rescales acc and gyro (x0.6 to x1.6) so the model tolerates our
guess of the RecGym unit scaling.

Usage: python3 train_recgym.py ../data/RecGym.csv ../firmware/gymtrack/model_data.h [../data/model_holdout.h]
"""

import csv
import sys

import numpy as np

CLASSES = ["ArmCurl", "BenchPress", "Squat", "Other"]
W = 60          # window, samples (3 s at 20 Hz)
HOP = 10        # training hop for exercise windows (0.5 s)
HOP_OTHER = 30  # sparser hop for the (much larger) Other class
BANDS = [(1, 2), (3, 4), (5, 7), (8, 12), (13, 30)]  # DFT bins, 1/3 Hz each
PAIRS = [(i, j) for i in range(6) for j in range(i + 1, 6)]
N_FEAT = 6 + 6 * len(BANDS) + len(PAIRS)
HIDDEN = [32, 16]
HOLDOUT = {"9", "10"}


def load(path):
    sessions = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if r["Position"].strip().lower() != "wrist":
                continue
            key = (r["Subject"].strip(), r["Session"].strip())
            w = r["Workout"].strip()
            label = CLASSES.index(w) if w in CLASSES[:3] else 3
            sessions.setdefault(key, []).append(
                [float(r[c]) for c in ["A_x", "A_y", "A_z", "G_x", "G_y", "G_z"]] + [label])
    return {k: np.array(v, dtype=np.float32) for k, v in sessions.items()}


def windows(sessions, subjects):
    X, y = [], []
    for (subj, _), arr in sessions.items():
        if subj not in subjects:
            continue
        lab = arr[:, 6].astype(int)
        s = 0
        while s + W <= len(arr):
            counts = np.bincount(lab[s:s + W], minlength=4)
            c = counts.argmax()
            if counts[c] >= 0.8 * W:
                X.append(arr[s:s + W, :6])
                y.append(c)
            s += HOP_OTHER if c == 3 else HOP
    return np.array(X), np.array(y)


HANN = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(W) / W)


def features(win):
    """win: (n, W, 6) RecGym units -> (n, N_FEAT). Mirrored in features.h."""
    xc = win - win.mean(1, keepdims=True)
    std = np.sqrt((xc ** 2).mean(1))                       # (n, 6)
    spec = np.abs(np.fft.rfft(xc * HANN[None, :, None], axis=1)) ** 2  # (n, 31, 6)
    bands = [np.log(spec[:, a:b + 1].sum(1) + 1e-6) for a, b in BANDS]  # each (n, 6)
    corr = [np.abs((xc[:, :, i] * xc[:, :, j]).mean(1)) / (std[:, i] * std[:, j] + 1e-8)
            for i, j in PAIRS]
    return np.concatenate([np.log(std + 1e-4)] + bands + [np.stack(corr, 1)], 1).astype(np.float32)


def augment(win, rng, copies=2):
    out = [win]
    for _ in range(copies):
        sa = np.exp(rng.uniform(np.log(0.6), np.log(1.6), (len(win), 1, 1)))
        sg = np.exp(rng.uniform(np.log(0.6), np.log(1.6), (len(win), 1, 1)))
        out.append(np.concatenate([win[:, :, :3] * sa, win[:, :, 3:] * sg], 2))
    return np.concatenate(out)


class MLP:
    def __init__(self, sizes, rng):
        self.W = [rng.normal(0, np.sqrt(2 / a), (a, b)).astype(np.float32) for a, b in zip(sizes, sizes[1:])]
        self.b = [np.zeros(b, np.float32) for b in sizes[1:]]

    def forward(self, x):
        acts = [x]
        for i, (w, b) in enumerate(zip(self.W, self.b)):
            x = x @ w + b
            if i < len(self.W) - 1:
                x = np.maximum(x, 0)
            acts.append(x)
        return acts

    def predict(self, x):
        z = self.forward(x)[-1]
        z = np.exp(z - z.max(1, keepdims=True))
        return z / z.sum(1, keepdims=True)

    def fit(self, X, y, cw, rng, epochs=40, lr=2e-3, batch=256, l2=1e-4):
        params = self.W + self.b
        m = [np.zeros_like(p) for p in params]
        v = [np.zeros_like(p) for p in params]
        t = 0
        for ep in range(epochs):
            perm = rng.permutation(len(X))
            for s in range(0, len(X), batch):
                idx = perm[s:s + batch]
                acts = self.forward(X[idx])
                p = np.exp(acts[-1] - acts[-1].max(1, keepdims=True))
                p /= p.sum(1, keepdims=True)
                wts = cw[y[idx]][:, None]
                g = (p - np.eye(4, dtype=np.float32)[y[idx]]) * wts / wts.sum()
                gW, gb = [], []
                for i in range(len(self.W) - 1, -1, -1):
                    gW.insert(0, acts[i].T @ g + l2 * self.W[i])
                    gb.insert(0, g.sum(0))
                    if i:
                        g = (g @ self.W[i].T) * (acts[i] > 0)
                t += 1
                for k, (p_, g_) in enumerate(zip(params, gW + gb)):
                    m[k] = 0.9 * m[k] + 0.1 * g_
                    v[k] = 0.999 * v[k] + 0.001 * g_ ** 2
                    p_ -= lr * (m[k] / (1 - 0.9 ** t)) / (np.sqrt(v[k] / (1 - 0.999 ** t)) + 1e-8)


def train(Xw, y, rng):
    Xa = augment(Xw, rng)
    ya = np.tile(y, len(Xa) // len(Xw))
    F = features(Xa)
    mu, sd = F.mean(0), F.std(0) + 1e-6
    cw = (len(ya) / (4 * np.bincount(ya, minlength=4))).astype(np.float32)
    net = MLP([N_FEAT] + HIDDEN + [4], rng)
    net.fit((F - mu) / sd, ya, cw, rng)
    return net, mu, sd


def confusion(net, mu, sd, Xw, y):
    p = net.predict((features(Xw) - mu) / sd).argmax(1)
    cm = np.zeros((4, 4), int)
    for a, b in zip(y, p):
        cm[a, b] += 1
    print("rows = true, cols = predicted:", CLASSES)
    for c, row in zip(CLASSES, cm):
        print(f"  {c:10s} {row}  recall {row[CLASSES.index(c)] / max(row.sum(), 1):.2f}")
    print(f"  balanced accuracy {np.mean(np.diag(cm) / cm.sum(1)):.3f}")


def c_array(name, a):
    flat = ", ".join(f"{x:.8e}f" for x in np.asarray(a).ravel())
    return f"static const float {name}[{np.asarray(a).size}] = {{{flat}}};\n"


def export(path, net, mu, sd, test_win):
    with open(path, "w") as f:
        f.write("// Generated by model/train_recgym.py. Do not edit.\n#pragma once\n\n")
        f.write(f"#define MODEL_N_FEAT {N_FEAT}\n#define MODEL_N_CLASSES 4\n#define MODEL_N_LAYERS {len(net.W)}\n")
        f.write(f"static const int MODEL_SIZES[{len(net.W) + 1}] = {{{', '.join(str(w.shape[0]) for w in net.W)}, 4}};\n")
        f.write(f'static const char *MODEL_CLASSES[4] = {{{", ".join(chr(34) + c + chr(34) for c in CLASSES)}}};\n\n')
        f.write(c_array("MODEL_MU", mu) + c_array("MODEL_SD", sd))
        for i, (w, b) in enumerate(zip(net.W, net.b)):
            f.write(c_array(f"MODEL_W{i}", w) + c_array(f"MODEL_B{i}", b))
        f.write("static const float *MODEL_W[] = {" + ", ".join(f"MODEL_W{i}" for i in range(len(net.W))) + "};\n")
        f.write("static const float *MODEL_B[] = {" + ", ".join(f"MODEL_B{i}" for i in range(len(net.W))) + "};\n\n")
        f.write("// Self-test: one window per class (RecGym units) and the expected probabilities.\n")
        f.write(f"#define MODEL_N_TEST {len(test_win)}\n")
        f.write(c_array("MODEL_TEST_WIN", test_win))
        f.write(c_array("MODEL_TEST_FEAT", features(test_win)))
        f.write(c_array("MODEL_TEST_PROB", net.predict((features(test_win) - mu) / sd)))


def main(csv_path, out_path):
    rng = np.random.default_rng(0)
    sessions = load(csv_path)
    subjects = {s for s, _ in sessions}
    Xtr, ytr = windows(sessions, subjects - HOLDOUT)
    Xte, yte = windows(sessions, HOLDOUT)
    print(f"train windows {np.bincount(ytr)}  test windows (subjects {sorted(HOLDOUT)}) {np.bincount(yte)}")
    net, mu, sd = train(Xtr, ytr, rng)
    print("\n== held-out subjects")
    confusion(net, mu, sd, Xte, yte)
    rescaled = np.concatenate([Xte[:, :, :3] * 1.5, Xte[:, :, 3:] * 0.7], 2)
    print("\n== held-out subjects, acc x1.5 and gyro x0.7 (unit-scale mismatch)")
    confusion(net, mu, sd, rescaled, yte)

    if len(sys.argv) > 3:  # also export the held-out model, for an honest tools/sim.cpp run
        export(sys.argv[3], net, mu, sd, Xte[:4])
        print(f"wrote held-out model {sys.argv[3]}")

    print("\nretraining on all subjects for export")
    Xall, yall = np.concatenate([Xtr, Xte]), np.concatenate([ytr, yte])
    net, mu, sd = train(Xall, yall, rng)
    test_win = np.stack([Xte[np.where(yte == c)[0][len(np.where(yte == c)[0]) // 2]] for c in range(4)])
    export(out_path, net, mu, sd, test_win)
    print(f"wrote {out_path}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
