# MPU6050 IMU Module — Integration and Validation Guide (v2.0)

**Project:** Multi-Modal Sensor Fusion and UWB Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses
**Module:** MPU6050 6-axis IMU on ESP32-S3-WROOM-1-N16R8 (Phase 3: IMU integration)
**Firmware:** `MPU6050_ESP32S3.ino`, a single file with no external libraries

---

## What is new in v2.0

| Change | What it does |
|---|---|
| **Fast knocking is never vibration** | Short bursts (160 ms or less) separated by quiet gaps always count as knocks, at any speed up to about 10 per second. Only *continuous* shaking (bursts longer than a knock) counts toward ambient vibration. A pattern is confirmed 300 ms after the 3rd knock, even while knocking continues. |
| **Rejection reasons** | Every rejected knock, tap pattern or body movement is printed with its reason and value, e.g. `node tilted 3.2 deg while knocking`. |
| **Calibration fallback** | After 5 attempts in which the node is not still, the quietest attempt is accepted and marked **degraded**. Thresholds rise automatically to the vibration level. Noise and gyro bias now use median-based (robust) estimates, so a single bump does not spoil calibration. |
| **Slow body movement** | Small, reversible tilts of the node (0.3–2°, lasting 0.4–8 s), seen twice within 30 s, are counted as a sign of life. Same +20 LPI as tapping. |
| **Fusion Core interface** | `imuFusionOutput()` returns the IMU's inputs for the Phase 3 Fusion Core, read thread-safely. |
| **Validation menu** | 8 scenarios. New: S7 fast knocking, S8 slow body movement. |

v1.0 remains in the git history (commit `1eb326e`).

---

## 1. Role of the IMU in the system

As described in the Phase 2 architecture, the IMU covers *tapping and structural shifts*. It replaces the vibration sensor in the Fusion Core:

| IMU output | Meaning | Fusion Core use |
|---|---|---|
| `imu_movement_flag` | A victim **tapping pattern** (3 or more knocks) **or** a confirmed **slow body movement** | **+20** to the Life Probability Index (radar 40 + CO₂ 25 + IMU 20 = 85, which is at or above the 75 alert threshold) |
| `structural_shift_flag` | The node's resting orientation changed by 5° or more (debris settling) | Rescuer safety alert and a UWB re-localisation trigger. **Not** a sign of life |
| `collapse_flag` | Free fall followed by impact (secondary collapse) | Rescuer safety alert. **Not** a sign of life |
| `vibration_flag` | Continuous ambient vibration (machinery, drilling) | Knock detection is paused, to prevent false positives |

In code, the Fusion Core calls `imuFusionOutput()`, which returns `valid`, `movement`, `lpiContribution`, `structuralShift`, `collapse` and `vibration`.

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

> **Mounting matters.** Fix the MPU6050 **rigidly** to the node base plate or enclosure with screws or double-sided foam tape. A sensor hanging on jumper wires wobbles. That produces false tilt and body-movement readings and weakens the knock signal.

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

No libraries need to be installed. If a non-S3 board is selected, compilation stops with a clear error message.

**Build verification:** see Section 7.

---

## 4. First run

1. Wire the sensor, upload, open the Serial Monitor at 115200 baud.
2. **Keep the node still for about 3 s after reset** while it calibrates. If it is not still, it tells you and retries. After 5 attempts it accepts the quietest one and prints a `DEGRADED` warning: knock sensitivity is reduced until you type `c` on a quiet site.
3. After `[READY]`, a status report is printed every second, followed by one JSON line. Events are printed as they happen.

### Message types

| Prefix | Meaning |
|---|---|
| `[EVENT]` | Something detected: knock, tap pattern, body movement, vibration, shift, collapse |
| `[REJECT]` | A tap pattern or body movement was considered and **rejected**, with the reason |
| `[INFO]` | A single burst or twitch was ignored, with the reason (at most one line per second; the rest are counted as "suppressed") |
| `[CAL]`, `[INIT]`, `[FAULT]`, `[RECOVERY]`, `[TEST]` | Calibration, start-up, sensor faults and the validation menu |

### Rejection reasons you may see

| Message | Meaning |
|---|---|
| `Burst not counted as a knock: low-frequency (footstep-like), 31 % of energy above 62 Hz` | Footsteps or floor vibration, not a knock |
| `Burst not counted as a knock: 224 ms long` | Longer than a knock (160 ms or less) |
| `Knock ignored: vibration stopped 0.8 s ago` / `node handled 0.4 s ago` | Hold-off after vibration (2 s) or after handling or impact (1 s) |
| `Tap sequence ended with 2 of 3 knocks` | Too few knocks: no further knock within 2 s |
| `Tap pattern of 4 knocks rejected: node tilted 3.2 deg while knocking` | The node itself was moving, so the "knocks" were handling, not a victim |
| `Movement not counted: lasting tilt of 3.0 deg (settling debris)` | Debris settled; a body movement is (mostly) reversible |
| `Movement not counted: node rotated at 25 deg/s (handling)` | Faster than 10 °/s means a person is handling the node |
| `Movement not counted: too short (0.2 s)` | A twitch shorter than 0.4 s |

### Report fields

| Field | Meaning |
|---|---|
| ACCEL / GYRO | Calibrated sensor values |
| KALMAN TILT | Roll and pitch from gyro + accelerometer fusion |
| TILT CHANGE | Change in degrees from the reference orientation (alert at 5° or more) |
| DWT HF ENERGY | Knock-band energy after wavelet denoising: about 0 at rest, rising sharply on a knock |
| NODE STATE | STATIC / TAPPING / BODY MOVEMENT / AMBIENT VIBRATION / ROTATING / SHIFTING / FREE FALL / SENSOR FAULT |
| BODY MOVEMENT | Flag, valid episodes in the 30 s window, confirmations, current deviation from rest |
| REJECTED | Running counts of rejected bursts, patterns and movements |
| MOVEMENT FLAG | IMU contribution to the LPI (0 or 20) and its source (`tapping`, `body`, or both) |

---

## 5. How the detection works (for the viva)

Acquisition runs at **500 Hz** in a dedicated FreeRTOS task on core 1. Serial printing therefore never delays sampling.

| Stage | Method | Why |
|---|---|---|
| Configuration | ±4 g, ±500 °/s, on-chip DLPF 184 Hz, 1 kHz output, I²C 400 kHz | Keeps the knock transients while staying low-noise |
| Calibration | 2 s at rest. Gyro bias = **median** of 32 ms block means. Wavelet noise σ = **MAD** (median absolute deviation / 0.6745, Donoho's estimator). Stillness check; up to 5 attempts, then the quietest attempt is accepted as degraded | Thresholds adapt to each sensor and environment; robust to a bump; works on a vibrating site |
| Gyro bias tracking | Slow update (τ = 20 s) only while the node is at rest | Removes warm-up drift |
| **Kalman filter** | 2-state (angle, bias) filter per axis for roll and pitch. The accelerometer correction is gated off during free fall and impacts | Stable tilt that ignores knocks and footsteps (simulated: below 0.1°) |
| **Haar DWT** | 3-level decomposition of each 32 ms block per axis (bands 125–250, 62–125, 31–62 Hz) with soft-threshold denoising at 3σ | Gravity and tilt fall in the discarded approximation band; sensor noise shrinks to zero |
| Knock | Burst above threshold (4σ, minimum 15 mg), **lasting 160 ms or less, followed by a quiet block**, with at least 50 % of its energy above 62 Hz | Knocks are short and high-frequency; footsteps sit below 62 Hz |
| Tap pattern | 3 or more knocks, each gap 0.1–2 s, node orientation stable (≤ 2.5°). Confirmed 300 ms after the 3rd knock; continued knocking keeps the flag alive | Works for slow and for frantic knocking |
| Ambient vibration | Only blocks inside runs **longer than a knock** count: 30 % or more of the last 2 s, or 0.5 s unbroken. Knock detection pauses until 2 s after it stops | Machinery is continuous; knocks have gaps |
| **Slow body movement** | Angle between the Kalman orientation and a slow resting baseline (τ = 3 s, frozen during an episode). Episode: 0.3° or more, lasting 0.4–8 s, rotating slower than 10 °/s, net lasting tilt 2° or less. Two episodes within 30 s confirm it | A trapped person shifting moves the debris under the node a little and reversibly; settling debris tilts it permanently |
| Structural shift | Tilt change of 5° or more after the node has settled for 1.5 s, then re-reference | Debris settling. A safety alert, not a life sign |
| Secondary collapse | Total acceleration below 0.35 g for 80 ms or more (free fall), then the impact peak | Reports fall time, approximate drop height and impact in g |
| Fault handling | 10 failed reads, 100 ms of frozen data, or a blank frame means a fault. Recovery: I²C bus clear, re-probe and re-configure every 2 s, keeping the calibration | Survives loose wires without a reset |

---

## 6. Validation test protocol

Run the tests from the Serial Monitor: type the key and press Enter. Each test prints its instructions and a 3-second countdown, then captures events for the test window (plus 2 s to finalise) and prints a **PASS/FAIL result block plus a JSON line**. Type `s` for the summary table.

| Key | Scenario | How to perform it | Pass criteria |
|---|---|---|---|
| `1` | **Baseline: node at rest** (30 s) | Do not touch the node or the surface | No tap pattern, no body movement, no vibration, no shift, no collapse, no fault |
| `2` | **Victim tapping** (15 s) | Knock **firmly** on a hard surface **15–30 cm** from the node, 3–5 times, about 2 per second | At least 1 tap pattern; no shift, collapse or fault |
| `3` | **Ambient vibration** (15 s) | Hold a vibrating phone, small motor or toothbrush on the surface **within 10 cm** of the node for 5 s or more | At least 1 vibration event, no tap pattern, no body movement |
| `4` | **Structural shift** (15 s) | Tilt the base plate by **10–15°** (slide a book under one end) and leave it still | At least 1 shift, no tap pattern, no body movement |
| `5` | **Secondary collapse** (15 s) | Hold the node 20–30 cm above a cushion and release it; keep the USB cable slack | At least 1 collapse, no tap pattern |
| `6` | **Sensor fault and recovery** (20 s) | Pull out the MPU6050 **SDA** wire for about 3 s, then plug it back in | At least 1 fault, at least 1 recovery, sensor running at the end |
| `7` | **Fast knocking** (15 s) | Knock **rapidly**, 5–8 times per second, for about 3 s, 15–30 cm from the node | At least 1 tap pattern **and no vibration event** |
| `8` | **Slow body movement** (30 s) | Place the node on a cushion. Press the cushion gently beside the node for about 2 s, release, wait about 3 s; repeat 3 times | At least 1 body movement; no shift, collapse or fault |

Other keys: `c` = recalibrate (node still), `x` = abort the running test, `h` = menu.

**Suggested order for the demonstration:** 1, 2, 7, 3, 4, 8, 5, 6, then `s`. Copy the summary and the JSON lines into the report as evidence.

### Results table (fill in from the hardware runs)

| # | Scenario | Key measured values (from the result block) | Result |
|---|---|---|---|
| S1 | Baseline (30 s) | patterns ___ / body ___ / peak DWT energy ___ g | |
| S2 | Victim tapping | knocks ___ / patterns ___ / LPI +___ | |
| S3 | Ambient vibration | vibration events ___ / patterns ___ / rejected bursts ___ | |
| S4 | Structural shift | shifts ___ / largest ___ ° | |
| S5 | Secondary collapse | free fall ___ ms / impact ___ g | |
| S6 | Fault and recovery | faults ___ / recoveries ___ | |
| S7 | Fast knocking | knocks ___ / patterns ___ / vibration ___ | |
| S8 | Slow body movement | body movements ___ / largest tilt ___ ° | |

---

## 7. Verification before handover

**Build:** to be completed after the final run.

**Software-in-the-loop simulation** (`simulation/run_tests.sh`; the engine is extracted verbatim from the `.ino`): to be completed after the final run.

---

## 8. Tuning (only if a hardware test fails)

All parameters are in the **USER CONFIGURATION** block at the top of the sketch.

| Symptom | Parameter | Change |
|---|---|---|
| Firm knocks not detected | `TAP_MIN_THRESHOLD_G` / `TAP_NOISE_K` | Lower them, e.g. 0.012 / 3.5 |
| Knocks on a soft or wooden surface rejected as low-frequency | `TAP_MIN_HF_RATIO` | 0.45 (going below 0.45 lets footsteps through) |
| Very fast knocking merges into "too long" bursts | `TAP_MAX_BLOCKS` | 6 (192 ms) |
| Need more or fewer knocks for a sign of life | `TAP_PATTERN_COUNT` | e.g. 5 for a stricter protocol |
| Phone vibration not flagged | Move the phone closer, or lower `VIB_DUTY_ON` | 0.20 |
| Body movement not detected on your cushion | `BODY_ANGLE_DEG` | 0.2 (the noise floor is about 0.1°) |
| Body movement too sensitive | `BODY_EPISODES_REQUIRED` / `BODY_ANGLE_DEG` | 3 / 0.4 |
| Turn body movement off | `BODY_MOTION_ENABLED` | `false` |
| Shift too sensitive or not sensitive enough | `SHIFT_THRESHOLD_DEG` | 3–10° |
| Calibration fallback too early or too late | `CAL_MAX_ATTEMPTS` | 3–10 |

## 9. Troubleshooting

| Message | Action |
|---|---|
| `[INIT] MPU6050 not detected` | Check VCC = 3V3, GND, SDA = GPIO 8, SCL = GPIO 9. Check that AD0 is not floating |
| `MPU6050-compatible IMU detected (WHO_AM_I 0x70/0x72/0x98)` | A clone chip. It is supported, no action needed |
| `[CAL] Accelerometer reads 0.30 g at rest` | Faulty sensor or wrong module; calibration will not proceed |
| `CALIBRATION : DEGRADED` in the report | The site was vibrating at start-up. Type `c` when quiet |
| `[FAULT] MPU6050 communication lost` | Loose wire. Recovery is automatic after reconnection |
| Sample rate in the report is well below 500 Hz | Shorten the I²C wires; check the pull-ups (the GY-521 has them on board) |
