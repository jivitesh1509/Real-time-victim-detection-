# MPU6050 IMU Module — Integration and Validation Guide (v2.1)

**Project:** Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses
**Module:** MPU6050 6-axis IMU on ESP32-S3-WROOM-1-N16R8 (Phase 3: IMU integration)
**Firmware:** `MPU6050_ESP32S3.ino`, a single file with no external libraries

---

## What is new in v2

| Change | What it does |
|---|---|
| **Fast knocking is never vibration** | A knock is a short, sharp burst: it rises out of silence within 16 ms and decays within 192 ms. Bursts like this always count as knocks, at any speed up to about 11 per second. Only *continuous* shaking (runs longer than a knock) counts as ambient vibration. A knock that starts while the previous one is still ringing is split off and counted on its own. |
| **Rejection reasons** | Every rejected knock, tap pattern or body movement is printed with its reason and value, e.g. `node tilted 3.8 deg while knocking (limit 2.5 deg)`. Nothing ends silently. A sequence cut short by a sensor fault or a recalibration also says so. |
| **Calibration fallback** | After 5 attempts in which the node is not still, the **latest** attempt is accepted and marked **degraded**. The latest attempt matches the node's current position, so the fallback cannot cause a false structural shift. Thresholds rise to the vibration level. When the site goes quiet, they come back down **automatically** (`full sensitivity restored`), so no key press is needed. |
| **Slow body movement** | Small reversible tilts of the node (0.3–2.5°, lasting 0.4–8 s) count as a sign of life when the gyro confirms each one as a real rotation and it happens twice within 30 s. It earns the same +20 LPI as tapping. |
| **Machinery and debris vetoes** | Metronomic impacts (breakers, pumps, beating motors) and bouncing debris do not raise a tap pattern. A pattern is **withdrawn** if continuous vibration starts within 2 s after it. |
| **Self-correcting gyro** | If the gyro reports a steady rotation for 5 s while the accelerometer shows the node is still, the gyro zero point is corrected. This happens, for example, when the node was turned during calibration. |
| **Fusion Core interface** | `imuFusionOutput()` returns the IMU's inputs for the Phase 3 Fusion Core, read thread-safely. |
| **Validation menu** | 8 scenarios. New: S7 fast knocking and S8 slow body movement. A test will not start while the node is still settling or an old movement flag is held. |

v2.1 is the hardened v2.0: a structured review raised 28 findings. Each real finding was fixed and is covered by a simulation regression test (Section 7). v1.0 remains in the git history (commit `1eb326e`).

---

## 1. Role of the IMU in the system

As described in the Phase 2 architecture, the IMU covers *tapping and structural shifts*. It replaces the vibration sensor in the Fusion Core:

| IMU output | Meaning | Fusion Core use |
|---|---|---|
| `imu_movement_flag` | A victim **tapping pattern** (3 or more knocks) **or** a confirmed **slow body movement** | **+20** to the Life Probability Index (radar 40 + CO₂ 25 + IMU 20 = 85, which is at or above the 75 alert threshold) |
| `structural_shift_flag` | The node's resting orientation changed by 5° or more (debris settling) | Rescuer safety alert and a Wi-Fi FTM re-localisation trigger. **Not** a sign of life |
| `collapse_flag` | Free fall followed by impact (secondary collapse) | Rescuer safety alert. **Not** a sign of life |
| `vibration_flag` | Continuous ambient vibration (machinery, drilling) | Knock detection is paused, to prevent false positives |

In code, the Fusion Core calls `imuFusionOutput()`. It returns `valid`, `movement`, `lpiContribution`, `structuralShift`, `collapse`, `vibration` and `reducedSensitivity`, which is true while a degraded calibration still limits knock sensitivity.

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
| USB CDC On Boot | either setting (with "Enabled", use the native USB port) |
| Core Debug Level | **None** |
| Serial Monitor | **115200 baud**, line ending "Newline" |

No libraries need to be installed. If a non-S3 board is selected, compilation stops with a clear error message.

**Build verification:** see Section 7.

---

## 4. First run

1. Wire the sensor, upload, and open the Serial Monitor at 115200 baud.
2. **Keep the node still for about 3 s after reset** while it calibrates. If it is not still, it says why (`motion 2.4x the limit, turned 0.3 deg`) and retries. After 5 attempts it accepts the latest attempt and prints a `DEGRADED` warning. Knock sensitivity is then reduced until the site is quiet; it recovers by itself.
3. After `[READY]`, a status report is printed every second, followed by one JSON line. Events are printed as they happen.

### Message types

| Prefix | Meaning |
|---|---|
| `[EVENT]` | Something detected: knock, tap pattern, body movement, vibration, shift, collapse |
| `[REJECT]` | A tap pattern or body movement was considered and **rejected** (or withdrawn), with the reason |
| `[INFO]` | A single burst or twitch was ignored, with the reason (at most one line per second; the rest are counted as "suppressed") |
| `[CAL]` | Calibration, automatic sensitivity recovery, gyro zero-rate correction |
| `[INIT]`, `[FAULT]`, `[RECOVERY]`, `[TEST]` | Start-up, sensor faults and the validation menu |

### Rejection reasons you may see

**Single bursts** (`[INFO]`):

| Message | Meaning |
|---|---|
| `Burst not counted as a knock: low-frequency (footstep-like), 31 % of energy above 62 Hz, needs 50 %` | Footsteps or floor vibration, not a knock |
| `Burst not counted as a knock: 224 ms without decaying, a knock decays within 192 ms` | Longer than a knock |
| `Burst not counted as a knock: no sharp onset (rise 40 ms, a knock rises within 16 ms) - hum or buzz` | It swelled up gradually; a knock is an impact |
| `Burst not counted as a knock: steady buzz for 96 ms, a knock decays` | Constant strength, like a phone buzzer |
| `Burst merged with the previous knock: only 60 ms apart (echo)` | Rebound or echo of the same knock |
| `Impact ignored: same metronomic rhythm as the machine` | Part of a machine sequence that was already identified |
| `Knock ignored: vibration stopped 0.8 s ago` / `node handled 0.4 s ago` | Hold-off after vibration (2 s) or after handling or impact (1 s) |

**Tap patterns** (`[REJECT]`):

| Message | Meaning |
|---|---|
| `Tap sequence ended with 2 of 3 knocks (no further knock within 2 s)` | Too few knocks |
| `Tap pattern of 4 knocks rejected: node tilted 3.8 deg while knocking (limit 2.5 deg)` | The node itself was moving, so the "knocks" were handling |
| `... rejected: node rotated at 40 deg/s (handling)` | Someone was handling the node |
| `... rejected: metronomic impacts (timing spread 0.8 %) - machine, not a person` | Every gap fits one fixed period and every impact has the same strength |
| `... rejected: each impact weaker and sooner - bouncing debris` | A falling object bouncing to rest |
| `... rejected: continuous ambient vibration started` / `free fall or impact` / `structural shift of 6.2 deg` | Context made the knocks untrustworthy |
| `Tapping pattern WITHDRAWN: continuous vibration began 0.6 s after it` | A machine started up; its first impacts looked like knocks. The movement flag is cleared |
| `Tap sequence of 2 knocks interrupted by sensor fault` | A fault or recalibration reset the detector |

**Body movement** (`[REJECT]`, or `[INFO]` for too-short twitches):

| Message | Meaning |
|---|---|
| `Movement not counted: node did not return to rest (lasting tilt 2.87 deg) - settling debris` | A body movement is (mostly) reversible |
| `Movement not counted: tilt of 3.5 deg is too large (limit 2.5 deg)` | Handling or a rocking slab |
| `Movement not counted: node swung back and forth (4 swings, 0.80 deg) - ground shaking or aftershock` | It swung through its rest position |
| `Movement not counted: gyro saw only 0.12 of 0.80 deg - ground motion, not a real tilt` | The accelerometer was pushed sideways and the node did not actually rotate |
| `Movement not counted: node rotated at 50 deg/s (handling)` | Faster than 25 °/s |
| `Movement not counted: too short (0.2 s, needs 0.4 s)` | A twitch |
| `Body movement not confirmed: only 1 of 2 episodes within 30 s` | A single movement is not enough |

### Report fields

| Field | Meaning |
|---|---|
| CALIBRATION | Shown only while a degraded calibration still limits sensitivity |
| ACCEL / GYRO | Calibrated sensor values |
| KALMAN TILT | Roll and pitch from gyro + accelerometer fusion |
| TILT CHANGE | Change in degrees from the reference orientation (alert at 5° or more) |
| DWT HF ENERGY | Knock-band energy after wavelet denoising (about 0 at rest, rising sharply on a knock), its 1 s peak, and the current knock threshold |
| NODE STATE | STATIC / TAPPING / BODY MOVEMENT / AMBIENT VIBRATION / ROTATING / SHIFTING / FREE FALL / SENSOR FAULT |
| TAP SEQUENCE | Knocks in the current sequence, total knocks, confirmed patterns (withdrawn ones are not counted) |
| BODY MOVEMENT | Flag, valid episodes in the 30 s window, confirmations, current deviation from rest |
| REJECTED | Running counts of rejected bursts, patterns and movements |
| MOVEMENT FLAG | IMU contribution to the LPI (0 or 20) and its source (`tapping`, `body`, or both) |

The JSON line carries the same values, plus `knock_threshold_g` and `cal_degraded`.

---

## 5. How the detection works (for the viva)

Acquisition runs at **500 Hz** in a dedicated FreeRTOS task on core 1. Serial printing therefore never delays sampling.

| Stage | Method | Why |
|---|---|---|
| Configuration | ±4 g, ±500 °/s, on-chip DLPF 184 Hz, 1 kHz output, I²C 400 kHz | Keeps the knock transients while staying low-noise |
| Calibration | 2 s at rest. Gyro bias = **median** of 32 ms block means. Wavelet noise σ = **MAD** (median absolute deviation / 0.6745, Donoho's estimator). Stillness check on gyro, accelerometer and orientation change (≤ 1°). Up to 5 attempts, then the latest is accepted as degraded | Thresholds adapt to each sensor and site; robust to a bump; works on a vibrating site |
| Run-time noise tracking | Wavelet noise is re-estimated continuously. Thresholds may only fall below the calibrated values, never rise above them | A noisy start-up does not leave the node deaf after the machinery stops |
| Gyro zero-rate | Slow update (τ = 20 s) while at rest, and a re-zero when the gyro reads a steady rate for 5 s but the accelerometer direction does not move | Removes warm-up drift and a calibration taken while turning |
| **Kalman filter** | 2-state (angle, bias) filter per axis for roll and pitch. The accelerometer correction is gated off during free fall and impacts | Stable tilt that ignores knocks and footsteps (simulated: 0.07° for 0.5 g knocks) |
| **Haar DWT** | 3-level decomposition of each 32 ms block per axis (bands 125–250, 62–125, 31–62 Hz), evaluated at all 8 alignments (shift-invariant), with soft-threshold denoising at 3σ | Gravity and tilt fall in the discarded approximation band; sensor noise shrinks to zero; a knock scores the same wherever it lands in a block |
| Knock | Energy above threshold (4σ, minimum 15 mg) that: comes out of a quieter block and reaches half its peak within 16 ms; falls below 25 % of its peak within 192 ms; has at least 50 % of its energy above 62 Hz; and is not flat for 3 blocks. A 3× jump after the energy has dropped below 30 % starts a new knock | Knocks are short, sharp impacts. Footsteps sit below 62 Hz; hums and buzzers rise slowly or stay flat |
| Tap pattern | 3 or more knocks, each gap 80 ms – 2 s, node orientation stable (≤ 2.5°). Confirmed 300 ms after the 3rd knock, or at the 6th if knocking never pauses. Further knocks keep the flag on (15 s hold) | Works for slow and for frantic knocking |
| Machinery veto | Every gap is a whole multiple of one base period within 3 % (at least 5 ms) **and** the impact strength varies by less than 15 %. If only 3–5 knocks match, the pattern is confirmed when the sequence ends; 6 or more are rejected as a machine | Human knocking varies in timing and force; breakers and pumps do not |
| Bounce veto | Every impact is weaker (< 80 %) and every gap shorter (< 80 %) than the one before | Debris bouncing to rest |
| Ambient vibration | Only blocks inside runs **longer than a knock** count: 30 % or more of the last 2 s, or 0.5 s unbroken. Knock detection pauses until 2 s after it stops, and a pattern from the last 2 s is withdrawn | Machinery is continuous; knocks have gaps |
| **Slow body movement** | Angle between the Kalman orientation and a slow resting baseline (τ = 3 s, frozen during an episode). An episode starts at 0.3° and must: last 0.4–8 s; peak at 2.5° or less; return at least half way to rest; be confirmed by the gyro (≥ 50 % of the tilt, integrated rotation with drift removed); not swing through rest or more than 3 times; rotate slower than 25 °/s (except the release back to rest). Two episodes within 30 s confirm it | A trapped person pushes the debris under the node a little and lets it return. Ground shaking swings it both ways, sideways acceleration fools only the accelerometer, and settling debris does not return |
| Structural shift | Tilt change of 5° or more after the node has settled for 1.5 s, then re-reference | Debris settling. A safety alert, not a life sign |
| Secondary collapse | Total acceleration below 0.35 g for 80 ms or more (free fall), then the impact peak | Reports fall time, approximate drop height and impact in g; still reported if the sensor faults on impact |
| Fault handling | 10 failed reads, 100 ms of frozen data, or a blank frame means a fault. Recovery: I²C bus clear, re-probe and re-configure every 2 s, keeping the calibration | Survives loose wires without a reset |

---

## 6. Validation test protocol

Run the tests from the Serial Monitor: type the key and press Enter. Each test prints its instructions and a 3-second countdown. It then captures events for the test window (plus 2 s to finalise) and prints a **PASS/FAIL result block plus a JSON line**. Type `s` for the summary table. A test only starts when NODE STATE shows STATIC and MOVEMENT FLAG shows FALSE; otherwise the firmware tells you what to wait for.

| Key | Scenario | How to perform it | Pass criteria |
|---|---|---|---|
| `1` | **Baseline: node at rest** (30 s) | Do not touch the node or the surface | No tap pattern, no body movement, no vibration, no shift, no collapse, no fault |
| `2` | **Victim tapping** (15 s) | Knock **firmly** on a hard surface **15–30 cm** from the node, 3–5 times, about 2 per second | At least 1 tap pattern; no shift, collapse or fault |
| `3` | **Ambient vibration** (15 s) | Hold a vibrating phone, small motor or toothbrush on the surface **within 10 cm** of the node for 5 s or more | At least 1 vibration event, no tap pattern, no body movement |
| `4` | **Structural shift** (15 s) | Tilt the base plate by **10–15°** (slide a book under one end) and leave it still | At least 1 shift, no tap pattern, no body movement |
| `5` | **Secondary collapse** (15 s) | Hold the node 20–30 cm above a cushion and release it; keep the USB cable slack | At least 1 collapse, no tap pattern |
| `6` | **Sensor fault and recovery** (20 s) | Pull out the MPU6050 **SDA** wire for about 3 s, then plug it back in | At least 1 fault, at least 1 recovery, sensor running at the end |
| `7` | **Fast knocking** (15 s) | Knock **rapidly**, 5–8 times per second, for about 3 s, 15–30 cm from the node | At least 1 tap pattern **and no vibration event** |
| `8` | **Slow body movement** (30 s) | Put the node on a cushion **before** starting the test. Press the cushion gently beside the node (about 1 s), hold about 1 s, release; wait about 3 s; repeat 3 times. Keep the BODY deviation in the report between 0.3 and 2° | At least 1 body movement; no shift, collapse or fault |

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

### Build

Compiled with `arduino-cli --warnings all`, board `esp32:esp32:esp32s3`, Flash 16 MB, OPI PSRAM, partition scheme "16M Flash (3MB APP/9.9MB FATFS)":

| ESP32 Arduino core | Result | Warnings | Flash (program) | RAM (globals) |
|---|---|---|---|---|
| 2.0.9 | OK | 0 | 324,841 bytes (10 %) | 37,920 bytes (11 %) |
| 3.3.12 | OK | 0 | 371,372 bytes (11 %) | 41,592 bytes (12 %) |
| 3.3.12, USB CDC On Boot enabled | OK | 0 | 366,756 bytes (11 %) | 41,784 bytes (12 %) |

### Software-in-the-loop simulation

`simulation/run_tests.sh` extracts the detection engine **verbatim** from the `.ino` and runs it against a physics model of the node. The model runs at 4 kHz, applies the MPU6050's 184 Hz filter, samples at 500 Hz, and adds sensor noise, offsets, gyro drift and 16-bit quantisation. Result: **96 passed, 0 failed**.

| Group | What was simulated | Result |
|---|---|---|
| Calibration | Still node; 5 attempts under constant vibration (accepted as degraded); implausible accelerometer (never accepted); a 0.4 g bump; turning during calibration; calibration in machinery followed by a quiet site; 8 °/s yaw during calibration | All pass. After a degraded calibration in 0.04–0.10 g machinery, 0.15 g knocks are detected once the site is quiet. The gyro is re-zeroed |
| S1 Baseline | 4 × 300 s at rest (with gyro drift); footsteps 0.04–0.30 g; 24 aftershocks; 28 ground translations; 12 building-sway runs; settling steps; creep; 3–8° reversible tilts; 12 bouncing-debris cases | 0 false tap patterns, 0 false body movements |
| S2 Tapping | 3–4 knocks at 1–2/s; two patterns; too few knocks; knocks 3 s apart; slow continued knocking | All pass, with the correct reason for each rejection |
| S7 Fast knocking | 4, 6, 8, 10 knocks/s with human timing and force spread; ringing surfaces; quick groups of 3 at about 11/s; 8 s of non-stop knocking | Pattern and **no vibration** in every run, except ringing τ = 50 ms at 8/s (see limits) |
| S3 Vibration and machinery | Phone motor, ringing, short buzzes, broadband machinery, hold-off; 32 steady tones and 12 distant-machinery runs near the threshold; start-up ramps; 20 weak phone runs; 24 notification buzz trains; 12 breaker/pump runs at 2–12 blows/s; 6 beating-motor runs | Vibration detected where expected; **0 net false patterns, movement flag on 0.0 s** across all machinery runs |
| S4 Shift | 12° tilt with handling bumps; slow creep; lasting 3° tilt; knocking while tilting 4° (rejected TILT 3.8°); two successive shifts | All pass |
| S5 Collapse | 30 cm drop (244 ms free fall, 3.1 g impact); sensor fault 20–450 ms after impact; 50 ms weightless jolt | Collapse reported in all drops, including the fault cases; no false collapse |
| S6 Recovery | Resume from a noisy sample (50 runs each) | 0 false body episodes |
| S8 Body movement | 2–3 presses of 0.6–1°; single press; 0.15° presses; twitches; 50 °/s jerks; lasting shifts; knocks; phone vibration; footsteps nearby; gyro drift; a 36-case cushion-press grid (0.5–2°, press 0.15–0.6 s, release 0.08–0.6 s) | All pass; grid 36 / 36 |
| Kalman | 0.5 g knocks | Tilt deviation 0.07° (body threshold 0.30°) |

**Knock sensitivity** (4 knocks at 2/s, 60–300 Hz, 20 random runs per level):

| Peak acceleration | 0.04 g | 0.05 g | 0.06 g | 0.08 g | 0.10 g | 0.15 g | 0.50 g |
|---|---|---|---|---|---|---|---|
| Pattern detected | 4/20 | 13/20 | **20/20** | 20/20 | 20/20 | 20/20 | 20/20 |

**Knock frequency** (0.3 g, 10 runs each): 55 Hz 0/10 (footstep band, rejected by design), 65 Hz, 75 Hz, 90 Hz and 110 Hz 10/10.

### Known limits (state these in the report)

1. **Dull, low-pitched knocks.** A knock with most of its energy below 62 Hz (thick timber, soft ground) is treated as footstep-like and rejected. This is the price of footstep immunity. See `TAP_MIN_HF_RATIO` in Section 8.
2. **Very fast knocks on a ringing surface.** When a surface rings for about 50 ms and is knocked 8 times per second, the knocks physically overlap (2/5 detected). At 6/s or slower, or on less resonant surfaces, every run passes.
3. **Perfectly even knocking.** 3–5 knocks with machine-like regularity (every gap within 3 % and every knock within 15 % of the same strength) are confirmed only when the sequence ends, 2 s after the last knock. Six or more such knocks are treated as a machine. Normal human knocking varies far more than this.
4. **Who is knocking.** The IMU cannot tell a victim's knocks from a rescuer knocking or stamping near the node. The Fusion Core resolves this with the radar and CO₂ evidence and the Wi-Fi FTM position.
5. **Body movement that does not return.** A movement that leaves a lasting tilt of more than half its peak looks exactly like settling debris, so it is not counted.
6. **Simulation is not hardware.** The simulation checks the logic against modelled physics. The hardware tests S1–S8 are the acceptance evidence.

---

## 8. Tuning (only if a hardware test fails)

All parameters are in the **USER CONFIGURATION** block at the top of the sketch. Each value suggested below was checked in the simulation; unless the row says otherwise, all 96 checks still pass.

| Symptom | Parameter | Change |
|---|---|---|
| Firm knocks not detected | `TAP_MIN_THRESHOLD_G` / `TAP_NOISE_K` | Lower them, e.g. 0.012 / 3.5. Trade-off: distant machinery close to the threshold produced 1 false pattern in 12 simulated runs (0 at the default) |
| Knocks on a soft or wooden surface rejected as low-frequency | `TAP_MIN_HF_RATIO` | 0.45 (going below 0.45 lets footsteps through) |
| Knocks rejected with "no sharp onset" | `KNOCK_MAX_RISE_MS` | 24 |
| Knocks on a ringing surface rejected as "without decaying" | `TAP_MAX_BLOCKS` | 8 (256 ms) |
| Slow knocking (a knock every 2–4 s) never forms a pattern | `TAP_MAX_INTERVAL_MS` | 4000. Side effect: perfectly even, equally strong knocks every 3 s then form one long sequence and are treated as a machine after 6 knocks (the three 2 s-gap checks fail by design) |
| Need more or fewer knocks for a sign of life | `TAP_PATTERN_COUNT` | e.g. 5 for a stricter protocol. Knock 5+ times in tests 2 and 7 (the 3–4 knock simulation checks then fail by design) |
| Phone vibration not flagged | Move the phone closer, or lower `VIB_DUTY_ON` | 0.20 |
| Body movement not detected on your cushion | `BODY_ANGLE_DEG` | 0.2 (the noise floor is about 0.1°) |
| Body movement rejected with "gyro saw only" | `BODY_GYRO_RATIO` | 0.35 (check the sensor is mounted rigidly first) |
| Body movement too sensitive | `BODY_EPISODES_REQUIRED` / `BODY_ANGLE_DEG` | 3 / 0.4. Press 4 times in test 8 (the 2-press simulation checks then fail by design) |
| Turn body movement off | `BODY_MOTION_ENABLED` | `false` |
| Shift too sensitive or not sensitive enough | `SHIFT_THRESHOLD_DEG` | 3–10° |
| Calibration fallback too early or too late | `CAL_MAX_ATTEMPTS` | 3–10 |

After any change, run `simulation/run_tests.sh` (Linux or WSL with g++) to confirm that nothing else broke.

## 9. Troubleshooting

| Message | Action |
|---|---|
| `[INIT] MPU6050 not detected` | Check VCC = 3V3, GND, SDA = GPIO 8, SCL = GPIO 9. Check that AD0 is not floating |
| `MPU6050-compatible IMU detected (WHO_AM_I 0x70 ...)` | A clone or MPU6500-family chip. It is supported, no action needed |
| `[CAL] Accelerometer reads 0.30 g at rest` | Faulty sensor or wrong module; calibration will not proceed |
| `CALIBRATION : DEGRADED` in the report | The site was vibrating at start-up. Sensitivity recovers by itself when the site is quiet (`full sensitivity restored`); `c` recalibrates at once |
| `[CAL] Gyro zero-rate corrected by 8.40 dps` | The node was moving during calibration; corrected automatically |
| `[TEST] Node not settled yet` / `Movement flag ... still held` | Wait until NODE STATE shows STATIC and MOVEMENT FLAG shows FALSE, then start the test |
| `[FAULT] MPU6050 communication lost` | Loose wire. Recovery is automatic after reconnection |
| Sample rate in the report is well below 500 Hz | Shorten the I²C wires; check the pull-ups (the GY-521 has them on board) |
