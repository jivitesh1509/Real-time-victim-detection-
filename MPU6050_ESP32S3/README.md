# MPU6050 IMU Module — Integration and Validation Guide

**Project:** Multi-Modal Sensor Fusion and UWB Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses
**Module:** MPU6050 6-axis IMU on ESP32-S3-WROOM-1-N16R8 (Phase 3: IMU integration)
**Firmware:** `MPU6050_ESP32S3.ino`, a single file with no external libraries

---

## 1. Role of the IMU in the system

As described in the Phase 2 architecture, the IMU covers *tapping and structural shifts*. It replaces the vibration sensor in the Fusion Core:

| IMU output | Meaning | Fusion Core use |
|---|---|---|
| `imu_movement_flag` | A victim **tapping pattern** was confirmed (3 or more knocks) | **+20** to the Life Probability Index (radar 40 + CO₂ 25 + IMU 20 = 85, which is at or above the 75 alert threshold) |
| `structural_shift_flag` | The node's resting orientation changed by 5° or more (debris settling) | Rescuer safety alert and a UWB re-localisation trigger. **Not** a sign of life |
| `collapse_flag` | Free fall followed by impact (secondary collapse) | Rescuer safety alert. **Not** a sign of life |
| `vibration_flag` | Continuous ambient vibration (machinery, drilling) | Tap detection is suspended, to prevent false positives |

---

## 2. Wiring

The MPU6050 shares the I²C bus with the SCD40. Their addresses (0x68 and 0x62) do not conflict, so **no extra GPIOs are used**.

| MPU6050 (GY-521) pin | ESP32-S3 pin | Notes |
|---|---|---|
| VCC | 3V3 | Same rail as the SCD40 |
| GND | GND | Common ground |
| SDA | GPIO 8 | Shared with SCD40 SDA |
| SCL | GPIO 9 | Shared with SCD40 SCL |
| AD0 | GND | Address 0x68 (the firmware also finds 0x69) |
| INT, XDA, XCL | not connected | |

> **Mounting matters.** Fix the MPU6050 **rigidly** to the node base plate or enclosure with screws or double-sided foam tape. A sensor hanging on jumper wires wobbles. That produces false tilt and vibration readings and weakens the knock signal.

GPIO 17/18 (LD2410C radar UART) and GPIO 35–37 (used internally by the N16R8's octal PSRAM) are left untouched.

---

## 3. Arduino IDE setup

| Setting | Value |
|---|---|
| Board | **ESP32S3 Dev Module** (ESP32 core by Espressif, 2.0.x or 3.x) |
| Flash Size | 16MB (128Mb) |
| PSRAM | OPI PSRAM |
| Partition Scheme | any 16 MB scheme, or the default |
| Core Debug Level | **None** |
| Serial Monitor | **115200 baud**, line ending "Newline" |

No libraries need to be installed: the firmware talks to the MPU6050 registers directly through `Wire`. If a non-S3 board is selected, compilation stops with a clear error message.

**Build verification (done before handover):** the sketch compiles with **0 warnings** (`--warnings all`) on ESP32 core **2.0.9** (9 % flash, 6 % RAM) and **3.3.12** (11 % flash, 7 % RAM). Settings used: ESP32S3 Dev Module, 16 MB flash, OPI PSRAM.

---

## 4. First run

1. Wire the sensor, upload, open the Serial Monitor at 115200 baud.
2. **Keep the node still for about 3 s after reset.** The firmware calibrates the gyro bias, the noise floor and the reference orientation. If it detects movement, it tells you and retries.
3. After `[READY]`, a status report is printed every second, followed by one JSON line (the same style as the SCD40 output). Events such as taps and shifts are printed as they happen.

Startup messages in order: `[INIT] MPU6050 detected at 0x68`, then `[CAL] Calibration complete` (gyro bias, noise, thresholds, reference tilt), then `[READY] Monitoring started`.

Report fields:

| Field | Meaning |
|---|---|
| ACCEL / GYRO | Calibrated sensor values |
| KALMAN TILT | Roll and pitch from gyro + accelerometer fusion |
| TILT CHANGE | Change in degrees from the reference orientation (alert at 5° or more) |
| DWT HF ENERGY | Knock-band energy after wavelet denoising: about 0 at rest, rising sharply on a knock |
| NODE STATE | STATIC / TAPPING / AMBIENT VIBRATION / ROTATING / SHIFTING / FREE FALL / SENSOR FAULT |
| MOVEMENT FLAG | IMU contribution to the LPI (0 or 20) |

---

## 5. How the detection works (for the viva)

Acquisition runs at **500 Hz** in a dedicated FreeRTOS task on core 1. Serial printing therefore never delays sampling.

| Stage | Method | Why |
|---|---|---|
| Configuration | ±4 g, ±500 °/s, on-chip DLPF 184 Hz, 1 kHz output, I²C 400 kHz | Keeps the knock transients while staying low-noise |
| Calibration | 2 s at rest: gyro bias, per-band noise σ, reference orientation, plus a stillness check | Thresholds adapt to each sensor and environment |
| Gyro bias tracking | Slow update (τ = 20 s) only while the node is at rest | Removes warm-up drift |
| **Kalman filter** | 2-state (angle, bias) filter per axis for roll and pitch. The accelerometer correction is gated off during free fall and impacts | Stable tilt that ignores knocks (simulated excursion: 0.05°) |
| **Haar DWT** | 3-level decomposition of each 32 ms block per axis, giving bands of 125–250, 62–125 and 31–62 Hz. Soft-threshold denoising at 3σ (the same shrinkage as the SCD40 code) | Gravity and tilt fall in the discarded approximation band; sensor noise is shrunk to zero |
| Knock test | Burst energy above threshold (4σ, minimum 15 mg), lasting 160 ms or less, with **at least 50 % of the energy above 62 Hz** | Knocks are high-frequency; footsteps and floor vibration sit below 62 Hz |
| Pattern | 3 or more knocks, each gap 0.1–2 s, node orientation stable (≤ 2.5°), no rotation, vibration or impact nearby | A deliberate sign of life, not random impacts |
| Ambient vibration | Activity in 40 % or more of the last 2 s, or 0.5 s continuous. Tap detection is suspended until 2 s after it stops | Rejects machinery, drilling and generators |
| Structural shift | Tilt change of 5° or more after the node has settled for 1.5 s, then re-reference | Debris settling. A safety alert, not a life sign |
| Secondary collapse | Total acceleration below 0.35 g for 80 ms or more (free fall), then the impact peak | Reports fall time, approximate drop height and impact in g |
| Fault handling | 10 failed reads, 100 ms of frozen data, or a blank frame means a fault. Recovery: I²C bus clear, re-probe and re-configure every 2 s, keeping the calibration | Survives loose wires without a reset |

---

## 6. Validation test protocol

Run the tests from the Serial Monitor: type the key and press Enter. Each test prints its instructions and a 3-second countdown, then captures events for the test window (plus 2 s to finalise) and prints a **PASS/FAIL result block plus a JSON line**. Type `s` for the summary table at any time.

| Key | Scenario | How to perform it | Pass criteria |
|---|---|---|---|
| `1` | **Baseline: node at rest** (30 s) | Do not touch the node or the surface | No tap pattern, no vibration, no shift, no collapse, no fault |
| `2` | **Victim tapping** (15 s) | Knock **firmly** on a hard surface (table, brick, concrete) **15–30 cm** from the node, 3–5 times, about 2 knocks per second. A pen, key or stone also works | At least 1 tap pattern, MOVEMENT FLAG TRUE (LPI +20), no shift or collapse |
| `3` | **Ambient vibration rejection** (15 s) | Hold a vibrating phone (call it, or use a vibration app), a small DC motor or an electric toothbrush on the surface **within 10 cm** of the node for 5 s or more | At least 1 vibration event **and** no tap pattern (LPI +0) |
| `4` | **Structural shift** (15 s) | Tilt the base plate by **10–15°** (slide a book under one end) and leave it still | At least 1 shift (≥ 5°) **and** no tap pattern |
| `5` | **Secondary collapse** (15 s) | Hold the node 20–30 cm above a cushion or pillow and release it. Keep the USB cable slack | At least 1 collapse event **and** no tap pattern |
| `6` | **Sensor fault and recovery** (20 s) | Pull out the MPU6050 **SDA** wire for about 3 s, then plug it back in | At least 1 fault, at least 1 recovery, sensor running at the end |

Other keys: `c` = recalibrate (node still), `x` = abort the running test, `h` = menu.

**Suggested order for the demonstration:** 1, 2, 3, 4, 5, 6, then `s`. Copy the summary and the JSON lines into the report as evidence.

### Results table (fill in from the hardware runs)

| # | Scenario | Key measured values (from the result block) | Result |
|---|---|---|---|
| S1 | Baseline (30 s) | taps ___ / patterns ___ / peak DWT energy ___ g | |
| S2 | Victim tapping | taps ___ / patterns ___ / LPI +___ | |
| S3 | Ambient vibration | vibration events ___ / patterns ___ | |
| S4 | Structural shift | shifts ___ / largest ___ ° | |
| S5 | Secondary collapse | free fall ___ ms / impact ___ g | |
| S6 | Fault and recovery | faults ___ / recoveries ___ | |

---

## 7. Pre-hardware validation (software-in-the-loop)

The detection engine was tested on a PC before handover, using `simulation/run_tests.sh`. The engine is extracted verbatim from the `.ino`. The simulator models the MPU6050 signal chain: 4 kHz physics, the chip's 184 Hz DLPF, 500 Hz polling, sensor noise (about 4 mg and 0.06 °/s), accelerometer offsets, gyro bias and drift, and int16 quantisation.

**Result: 32 / 32 checks pass.** Highlights:

| Check | Result |
|---|---|
| 3 × 5 min at rest, plus 5 min with gyro drift | 0 taps, 0 false alarms |
| Noise-only DWT energy ceiling (30 min) | 7.8 mg (threshold 15.7 mg, a 2× margin) |
| Heavy footsteps up to 0.30 g (14 and 25 Hz) | 0 taps |
| Phone motor, ring pattern, broadband machinery | Vibration detected, no false pattern |
| Knocks during vibration / after it stops | Suppressed / detected |
| Tilt 12° with handling bumps; slow creep | Shift detected, no false pattern |
| 30 cm drop | Free fall 244 ms (true value 247 ms), impact 3.1 g |
| Knock tilt disturbance | 0.05° (tolerance 2.5°) |

Knock sensitivity (4 knocks, 60–300 Hz, 20 trials per amplitude):

| Peak knock at sensor | 0.04 g | 0.05 g | 0.06 g | 0.08 g | ≥ 0.10 g |
|---|---|---|---|---|---|
| Pattern detected | 0/20 | 6/20 | 19/20 | 20/20 | 20/20 |

**Known limits** (state these honestly in the report):

- Knocks whose energy lies mostly below about 70 Hz are partly missed, because they are spectrally similar to footsteps.
- Accelerometer offsets on uncalibrated modules make tilt magnitudes read about 5 % low (a 12° tilt reads 11.5°).
- A person stamping directly on the debris near the node is physically the same kind of event as a knock. Field use should follow the standard USAR "silence period" while listening for victims.

These are simulation results. The hardware tests in Section 6 are what validate the module.

---

## 8. Tuning (only if a hardware test fails)

All parameters are in the **USER CONFIGURATION** block at the top of the sketch.

| Symptom | Parameter | Change |
|---|---|---|
| Firm knocks not detected | `TAP_MIN_THRESHOLD_G` / `TAP_NOISE_K` | Lower them, e.g. 0.012 / 3.5 |
| Knocks on a soft or wooden surface rejected | `TAP_MIN_HF_RATIO` | 0.45 (going below 0.45 lets footsteps through) |
| Need more or fewer knocks for a sign of life | `TAP_PATTERN_COUNT` | e.g. 5 for a stricter protocol |
| Phone vibration not flagged | Move the phone closer, or lower `VIB_DUTY_ON` | 0.30 |
| Shift too sensitive or not sensitive enough | `SHIFT_THRESHOLD_DEG` | 3–10° |
| Calibration keeps retrying | Surface vibrating (laptop fan, people walking) | Place the node on a stable surface; `CAL_MAX_ACCEL_STD_G` 0.03 |

## 9. Troubleshooting

| Message | Action |
|---|---|
| `[INIT] MPU6050 not detected` | Check VCC = 3V3, GND, SDA = GPIO 8, SCL = GPIO 9. Check that AD0 is not floating |
| `MPU6050-compatible IMU detected (WHO_AM_I 0x70/0x72/0x98)` | A clone chip. It is supported, no action needed |
| `[FAULT] MPU6050 communication lost` | Loose wire. Recovery is automatic after reconnection |
| Garbled text in the Serial Monitor | Set 115200 baud |
| Sample rate in the report is well below 500 Hz | Shorten the I²C wires; check the pull-ups (the GY-521 has them on board) |
