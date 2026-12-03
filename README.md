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

<p align="center">
<img src="docs/webpage.png" height="420" alt="Phone page">
&nbsp;&nbsp;
<img src="docs/renders/case_exploded.png" height="420" alt="Case, exploded: base with band lugs, board tray, lid">
</p>

The phone page (example data) and the case. Blue is the base: battery and 20 mm band lugs, with M2 screws. Orange is the tray for the board. Grey is the lid, with the camera and reset-pin holes. More renders are in `docs/renders/`. Photos of the printed case go in `docs/`.

## Use it

1. Turn it on and join its Wi-Fi, **GymTrack1**, **GymTrack2** or **GymTrack3** (plain **GymTrack** until a number is set), password `gymtrack123`.
2. Open **http://192.168.3.1**, typing the `http://`: Brave and Chrome may switch a bare address to https, which the board does not serve ("connection refused").

From the page you can:

- **Live:** start or stop detection, see the current set and its rep count, and watch the classifier's output.
- **Sets:** the sets done so far (exercise, reps, duration, seconds per rep).
- **Settings:** switch between the Edge Impulse model and our own model, and set the unit scale.
- **Record data:** pick a label, then Start/Stop. Recordings stay in flash across reboots. The CSV link downloads `timestamp(ms),accX,accY,accZ (g),gyrX,gyrY,gyrZ (deg/s)` at 104 Hz. That is the format for Edge Impulse and for `tools/replay`.

LEDs: blue while booting, red while recording, green flash on each rep.

## Flash

```sh
arduino-cli lib install Arduino_LSM6DSOX Arduino_PowerManagement
arduino-cli compile -b arduino:mbed_nicla:nicla_vision --build-path data/build firmware/gymtrack
arduino-cli upload  -b arduino:mbed_nicla:nicla_vision -p /dev/ttyACM0 --input-dir data/build
```

Flashing Edge Impulse firmware erases the Wi-Fi firmware in the QSPI flash. If serial then says "Failed to mount the filesystem containing the WiFi firmware", run the core's `STM32H747_System/WiFiFirmwareUpdater` example once.

The serial console (115200) also takes commands: `s` state, `i1`/`i0` detection on/off, `l<label>`/`L` record, `d<i>` check recording i, `t` model self-test. Use `python3 tools/serial_term.py /dev/ttyACM0 10 s` to send them. `D<i>` prints recording i as CSV, and `m1`/`m0` switch between the Edge Impulse model and ours. `n<k>` sets the board number (Wi-Fi **GymTrack&lt;k&gt;**, kept across reflashing, `n0` for plain **GymTrack**), `o` turns the board off (reset turns it back on), and `w` shows the Wi-Fi state.

To copy all recordings to the laptop over USB: `python3 tools/pull_logs.py /dev/ttyACM0 data/recordings`.

The network stack in the Arduino core has only 4 sockets in total. The access point's DHCP server and the web server use 2, so the server keeps one browser connection alive at a time. Use the page from one phone at a time.

## How it works

1. **Preprocessing** (`preproc.h`). The IMU runs at 104 Hz.
   - Gravity is removed by tracking it with the gyro, a complementary filter. RecGym's acceleration has gravity removed even while the wrist rotates, so a plain high-pass filter would not match.
   - Every 5 samples are averaged, giving about 20 Hz like RecGym.
   - Axes: the Nicla's axes line up with RecGym's, with X and Y mirrored (the sensor turned 180° flat on the wrist). This was found from our first recordings, below.
   - Values are scaled to RecGym units: 0.15 per g and 1/1350 per deg/s.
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

### Edge Impulse model on the same simulator

`tools/ei_native/build.sh` builds the Edge Impulse library for the PC. Link the simulator against it with `-DUSE_EI`:

```sh
tools/ei_native/build.sh path/to/exercise_recognition_inferencing
L=path/to/exercise_recognition_inferencing/src
g++ -std=c++17 -O2 -DUSE_EI -DEI_PORTING_ARDUINO=0 -Ifirmware/gymtrack -I$L tools/sim.cpp data/ei_native/libei.a -o data/sim_ei
```

On all 50 sessions, the Edge Impulse model finds the sets: curl 140/145, bench 150/151, squat 264/264. It also triggers many extra sets: 29 curl, 156 bench and 133 squat. Its Null class has only RecGym's rest periods, so walking, running and the leg machines look like exercises to it. Extra bench detections also merge into real sets, so bench reps come out at a median of 29. Our model was trained with all of those activities as "Other" and gives 6/7/17 extra sets on the same run. Its numbers are also on training subjects, so they are optimistic for both models.

## To do with our first recordings

- **Calibrate the unit scale.** Done for curls on 2026-11-30. On curls the main rotation axis (Y), then Z, then X match RecGym's order, so there's no axis swap. The scale is 94 deg/s = RecGym 0.070. With X and Y mirrored and acc at 0.15/g, replay (`tools/replay.cpp`, build with `-DUSE_EI` against `data/ei_native/libei.a`) gives this with the Edge Impulse model:

  | Recording | Result |
  |---|---|
  | Curls | 91 % of windows arm curl, 10/10 reps |
  | Bench mimic (lying, no bar) | a bench press set, 11 reps for 10 done |
  | 30 s walking and moving | 89 % Other, no false set |
  | Squats, hands at chest | counted as bench (10 reps) |

  RecGym's squats rotate the wrist a lot (about 110 deg/s), ours almost not at all, so their squat style was probably different.
- **Check rep counts** against hand counts with `replay`. Retune `rep_cfg` in `tracker.h` if needed; bench press is the weakest.
- **Fine-tune on our own data.** Add our recordings to training, or retrain in Edge Impulse on our CSVs.

## Credits

- **RecGym dataset:** S. Bian and P. Lukowicz, "RecGym: Gym Workouts Recognition Dataset with IMU and Capacitive Sensor", UCI Machine Learning Repository, 2025, https://doi.org/10.24432/C5PW4K. Licensed CC BY 4.0. Both classifiers are trained on its wrist data, and the simulator replays it. Introductory paper: S. Bian, V. F. Rey, S. Yuan and P. Lukowicz, "The Contribution of Human Body Capacitance/Body-Area Electric Field To Individual and Collaborative Activity Recognition", ABC 2025, https://arxiv.org/abs/2503.06311.
- **Edge Impulse:** the default classifier was trained and exported with [Edge Impulse](https://edgeimpulse.com). The library in `firmware/libraries/` includes the Edge Impulse SDK, TensorFlow Lite Micro and CMSIS under their own licenses, which are included in the zip.
- **Arduino:** the Nicla Vision core and the Arduino_LSM6DSOX and Arduino_PowerManagement libraries.
