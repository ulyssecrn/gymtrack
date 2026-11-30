# GymTrack

Wrist-worn exercise tracker on the Arduino Nicla Vision (Carnegie Mellon Embedded ML course project).
It detects arm curls, bench press and squats, counts reps, and hosts a Wi-Fi page for the phone.

```
firmware/gymtrack/   Arduino sketch (M7 core)
model/               RecGym training script -> firmware/gymtrack/model_data.h
tools/               simulator (RecGym through the firmware code), replay of our recordings
cad/                 3D-printed case: base (battery + band lugs), tray (board), lid
data/                not in git: RecGym.csv, recordings, build output
```

## Use it

1. Turn it on and join Wi-Fi **GymTrack**, password `gymtrack123`.
2. Open **http://192.168.3.1**.

From the page you can:

- **Live:** start or stop detection, see the current set and its rep count, and watch the classifier's output.
- **Sets:** the sets done so far (exercise, reps, duration, seconds per rep).
- **Record data:** pick a label, then Start/Stop. Recordings stay in flash across reboots. The CSV link downloads `timestamp(ms),accX,accY,accZ (g),gyrX,gyrY,gyrZ (deg/s)` at 104 Hz. That is the format for Edge Impulse and for `tools/replay`.

LEDs: blue while booting, red while recording, green flash on each rep.

## Flash

```sh
arduino-cli lib install Arduino_LSM6DSOX Arduino_PowerManagement
arduino-cli compile -b arduino:mbed_nicla:nicla_vision --build-path data/build firmware/gymtrack
arduino-cli upload  -b arduino:mbed_nicla:nicla_vision -p /dev/ttyACM0 --input-dir data/build
```

Flashing Edge Impulse firmware erases the Wi-Fi firmware in the QSPI flash. If serial then says "Failed to mount the filesystem containing the WiFi firmware", run the core's `STM32H747_System/WiFiFirmwareUpdater` example once.

The serial console (115200) also takes commands: `s` state, `i1`/`i0` detection on/off, `l<label>`/`L` record, `d<i>` check recording i, `t` model self-test. Use `python3 tools/serial_term.py /dev/ttyACM0 10 s` to send them.

## How it works

1. **Preprocessing** (`preproc.h`). The IMU runs at 104 Hz.
   - Gravity is removed by tracking it with the gyro, a complementary filter. RecGym's acceleration has gravity removed even while the wrist rotates, so a plain high-pass filter would not match.
   - Every 5 samples are averaged, giving about 20 Hz like RecGym.
   - Axes are reordered to RecGym's: forearm, across the wrist, out of the wrist.
   - Values are scaled to RecGym units.
2. **Classifier.** The default is our Edge Impulse model, stored as `firmware/libraries/exercise_recognition_inferencing.zip`. It takes 2 s windows at 20 Hz, Spectral Analysis on all 6 RecGym axes, and a neural network, and runs in 1.8 ms on the M7. Install the library with `arduino-cli lib install --zip-path` (or unzip it into `~/Arduino/libraries`). Comment out `#define USE_EI` in `gymtrack.ino` to use our own model instead, described below (`classifier.h`, `model/train_recgym.py`). Every 0.5 s our model looks at the last 3 s.
   - Classes: ArmCurl / BenchPress / Squat / Other. Other is RecGym's Null plus walking, running and the leg machines.
   - Inputs are 51 hand-made features: per-axis std, 5 band powers, and |correlation| between axes. All are sign-invariant, so the unknown RecGym axis signs, and wearing it on the left wrist, do not matter.
   - The network is a small MLP (51-32-16-4), about 1.2 ms per inference on the M7.
   - Training rescales acc and gyro by ×0.6 to ×1.6, so a wrong unit guess is tolerated.
3. **Sets** (`tracker.h`).
   - A set starts when the same exercise wins 3 windows in a row at ≥ 0.6 probability.
   - Reps are counted retroactively from the start of those windows, so the reps done while it was deciding are not lost.
   - The set ends after 3 s in which that exercise stays below 0.15. Sets under 3 reps are dropped.
4. **Reps.** The counting signal is the gyro (acc for bench), projected on its main axis at set start. It is then low-passed, and full cycles are counted with an adaptive hysteresis.

## Results on RecGym (tools/sim.cpp runs the firmware code on all 50 wrist sessions)

These numbers use a model trained without subjects 9 and 10, tested on them. RecGym has no rep labels, but its sets are 10 reps.

| | sets found | reps: median | within ±1 of 10 |
|---|---|---|---|
| Arm curl | 30/30 | 10 | 61 % |
| Bench press | 30/30 | 10 | 52 % |
| Squat | 40/47 | 10 | 63 % |

Window-level balanced accuracy on held-out subjects is 0.90.

```sh
cd model && python3 train_recgym.py ../data/RecGym.csv ../firmware/gymtrack/model_data.h ../data/model_holdout.h
python3 tools/export_sessions.py data/RecGym.csv data/wrist_sessions.bin
g++ -O2 -Ifirmware/gymtrack tools/sim.cpp -o data/sim && ./data/sim data/wrist_sessions.bin > data/sets.csv
python3 tools/eval_sim.py data/sets.csv data/wrist_sessions.bin
```

## To do with our first recordings

- **Calibrate the unit scale.** Run `g++ -O2 -Ifirmware/gymtrack tools/replay.cpp -o data/replay && ./data/replay curl.csv`. It prints our signal size against RecGym's for each exercise and says how to adjust `ka`/`kg`. You can set them live under "Calibration" on the page, or change the defaults in `preproc.h`.
- **Check rep counts** against hand counts with `replay`. Retune `rep_cfg` in `tracker.h` if needed; bench press is the weakest.
- **Fine-tune on our own data.** Add our recordings to training, or retrain in Edge Impulse on our CSVs.
