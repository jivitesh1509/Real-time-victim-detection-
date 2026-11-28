# Victim-Detection Tag — Three-Sensor Fusion Node with Wi-Fi FTM Localization (v1.3)

**Project:** Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses
**Module:** the tag node of Phase 3: HLK-LD2410C radar + SCD40 CO₂ + MPU6050 IMU on one ESP32-S3-WROOM-1-N16R8, fused into the Life Probability Index (LPI), and located on the floor plan by Wi-Fi FTM ranging to ESP32-C3 anchors (section 10)
**Firmware:** `VictimTag_ESP32S3.ino`, a single file with no external libraries

---

## 1. What the tag does

The tag is pushed into a void in the rubble. It watches for signs of life, rejects environmental noise and the rescuers themselves, and raises a **VICTIM ALERT** when the evidence from at least two sensors agrees.

| Sensor | What it detects | LPI points |
|---|---|---|
| HLK-LD2410C 24 GHz radar | A **stable target within 3 m** for 10 s (moving or still person); held up to 2 min when a still person's return fades | **40** |
| HLK-LD2410C (engineering mode) | A **breathing rhythm** (8–40 breaths/min) in the target's radar energy — *experimental* | **15** |
| SCD40 CO₂ sensor | CO₂ **rising ≥ 15 ppm/min for 60 s and by ≥ 30 ppm**, still rising after the tag was armed (a person breathing in a closed void) | **25** |
| MPU6050 IMU | A victim's **tapping**, as **two separate tap groups within 30 s** (3+ knocks, a pause, 3+ knocks), or **slow body movement** (engine v2.1, unchanged) | **20** |

**VICTIM ALERT** when the LPI is **≥ 75 for 3 s**. It stays active while the LPI is ≥ 60 and clears after 30 s below 60. No single sensor can reach 75 on its own, which is the main defence against false alarms. For example:
- radar presence + breathing + CO₂ = 80 → alert (an unconscious, motionless victim)
- radar presence + CO₂ + tapping = 85 → alert
- radar presence + breathing = 55 → no alert (could be a rescuer standing still)

The IMU also gives two **rescuer safety alerts** that are not signs of life: **structural shift** (debris settling, ≥ 5°) and **secondary collapse** (free fall + impact).

**New in v1.3 (false alarms seen in a crowded demo room):**
- **Taps:** one group of knocks gives nothing; the +20 needs a second group within 30 s, and a group within 10 s after vibration does not count (vibration also cancels a group recorded just before it). One group can be a bumped table, typing on a laptop on the same table, or a machine's clunks; a victim keeps signalling. Slow body movement still counts at once.
- **Breath puffs:** a jump of **60 ppm** (was 100) between two readings, or **30 ppm together with a 2 %RH humidity jump** (exhaled air is near saturated), is a puff.
- **People around the tag:** a CO₂ rise is held, as after a passer-by, when a confirmed radar target moves 1.2 m or more (several people moving around the tag), not only when someone walks past.

The weights follow the Phase 2 plan (radar 40, CO₂ 25, IMU 20, alert 75). The plan's "+15 heart rate" slot is filled by the radar **breathing rhythm**, because the LD2410C gives no heart rate.

**Where is the tag?** The tag measures its distance to 3 or more ESP32-C3 anchors placed around the search area (Wi-Fi FTM, 802.11mc round-trip time) and works out its x, y position on the floor. Every 2 s it broadcasts the position with the LPI, the alert and the sensor flags. Any anchor plugged into a laptop shows them on the live map `BaseStation/VictimMap.html`. Section 10 covers set-up, calibration and accuracy.

---

## 2. Wiring

All three sensors share the ESP32-S3's ground. The SCD40 (0x62) and the MPU6050 (0x68) share the I²C bus; their addresses do not clash.

| Module | Pin | ESP32-S3 | Notes |
|---|---|---|---|
| HLK-LD2410C | VCC | **5 V** | from the 5 V boost converter (the radar needs 5 V) |
| | GND | GND | common ground |
| | TX | **GPIO 18** | ESP32 receives the radar's reports |
| | RX | **GPIO 17** | ESP32 sends configuration commands |
| | OUT | not connected | |
| SCD40 | VDD | **3V3** | not 5 V: the I²C levels follow VDD |
| | GND | GND | |
| | SDA / SCL | **GPIO 8 / GPIO 9** | shared with the MPU6050 |
| MPU6050 (GY-521) | VCC / GND | 3V3 / GND | |
| | SDA / SCL | GPIO 8 / GPIO 9 | |
| | AD0 | GND | address 0x68 |

**Mounting:**
- Point the radar's antenna face **into the void**. Nothing metal in front of it.
- Mount the SCD40 **low** and with free air access. CO₂ is heavier than air and pools low in still voids. Keep it away from the regulator and the ESP32, whose heat disturbs it.
- Fix the MPU6050 **rigidly** to the tag body (screws or foam tape), as for the IMU module.

---

## 3. Arduino IDE setup

| Setting | Value |
|---|---|
| Board | **ESP32S3 Dev Module** (ESP32 core 2.0.x or 3.x) |
| Flash Size / PSRAM | 16MB (128Mb) / OPI PSRAM |
| USB CDC On Boot | **Enabled** if the cable is in the board's native **USB** socket; **Disabled** for the **COM/UART** socket |
| Core Debug Level | None |
| Serial Monitor | **115200 baud**, "Newline" (the menu also works with "No line ending") |
| Partition Scheme | the default is fine (the sketch uses about 0.8–1.0 MB of the 1.25 MB app partition) |

No libraries are needed (Wi-Fi, ESP-NOW and Preferences come with the ESP32 core). Open the folder `VictimTag_ESP32S3`: the folder name and the `.ino` name must match.

---

## 4. First run

1. Upload. Open the Serial Monitor and press **RST**.
2. **Keep the tag still for about 3 s** while the IMU calibrates.
3. You will see each sensor start (`[INIT] ...`), then:
   ```
   [FUSION] Tag placed and still - 60 s hold-off so rescuers can step away (type 'a' to arm now)
   ...
   [FUSION] TAG ARMED - victim detection active (LPI alert at 75)
   ```
4. A status report and one JSON line follow every 2 s. For bench tests, type **`a`** to skip the 60 s hold-off.

### Tag states

| State | Meaning |
|---|---|
| STARTING | IMU calibrating |
| PLACING | the tag is being handled: sustained rotation (> 1 s), a fast turn (> 45 °/s) or a fall (≥ 80 ms of free fall + impact). Scoring is paused |
| HOLD-OFF | the tag is still. For **60 s** nothing counts, so the people who placed it can step away |
| SETTLING | 15 s after the armed tag fell on its own (secondary collapse). An active VICTIM ALERT **stays active** through it |
| ARMED | the LPI is calculated and alerts can be raised |

A victim's small body movement does not count as handling. Picking the tag up again restarts the hold-off; so does a drop while people hold the tag (a small drop when it is put down) or during the hold-off. When people pick the tag up during an alert, the alert clears with the reason "the tag was picked up / moved".

### Message types

| Prefix | Meaning |
|---|---|
| `[RADAR]`, `[CO2]`, `[IMU]` | a sensor found something (presence, breathing, CO₂ accumulation, knocks, ...) |
| `[RADAR-REJECT]`, `[CO2-REJECT]`, `[IMU-REJECT]`, `[IMU-INFO]` | something was considered and **rejected**, with the reason |
| `[FUSION]` | tag state changes; evidence the Fusion Core refused to count |
| `[ALERT]` | **VICTIM ALERT** raised or cleared |
| `[INIT]`, `[FAULT]`, `[RECOVERY]` | sensor start-up, loss and automatic recovery |
| `[LOC]` | localization: anchors found, position found or lost, an anchor left out (blocked path), calibration |
| `[TEST]`, `[CMD]` | validation menu |

### Rejection messages you may see

| Message | Meaning |
|---|---|
| `[RADAR-REJECT] Target moved 1.8 m in 3 s - a person walking past` | someone walked through the range |
| `[RADAR-REJECT] Target at 2.10 m seen for only 4.2 s (needs 10 s) - passer-by` | someone passed briefly |
| `[RADAR-REJECT] Target ... seen in only 55 % of the last 10 s - too intermittent` | a weak, flickering return |
| `[CO2-REJECT] Breath puff on the sensor (+640 ppm in one reading ...)` | someone breathed onto the sensor |
| `[CO2-REJECT] CO2 rise lasted only 35 s (+22 ppm) - needs 60 s` | a short rise, e.g. a breath that decayed |
| `[CO2-REJECT] CO2 rose for 80 s but only by 24 ppm, or the readings were decaying` | a slow or decaying rise |
| `[FUSION] CO2 rise on hold: a person passed the tag 40 s ago (their breath) - it counts if CO2 is still rising ...` | a CO₂ rise right after a passer-by must go on after their breath has cleared |
| `[ALERT] Victim alert cleared after 95 s - the tag was picked up / moved` | people handled the tag; scoring resumes after the next hold-off |
| IMU messages | as in the MPU6050 module (footsteps, machinery vibration, handling, settling, ...) |

### Report

```
TAG-01 | Report #57 | Uptime 00:03:34 | State ARMED
LIFE PROBABILITY INDEX : 80 / 100 (alert at 75) | VICTIM ALERT: ACTIVE
  Radar presence  : +40 stationary target at 1.62 m for 95 s
  Radar breathing : +15 rhythm 14.6 breaths/min (quality 0.71)
  CO2 rise        : +25 +38.2 ppm/min, 112 ppm above the start of the rise
  IMU movement    : +0  none
RADAR  : stationary | moving 0 cm E0 | still 162 cm E58 | 10.0 frames/s | engineering ON
CO2    : 655 ppm (filtered 641) | 29.4 C 71 % RH | NORMAL
IMU    : STATIC | tilt change 0.1 deg | DWT 0.004 g (thr 0.016) | 500 Hz
SAFETY : structural shift FALSE | secondary collapse FALSE | ambient vibration FALSE
LOCATION: x 3.81 m, y 2.12 m (+/- 0.4 m, 4 anchors) | person within 1.62 m of the tag
{"node":"TAG-01","report":57,...}
```

Other presence texts: `stationary (gate energy) target` = the person is seen only in the radar's per-gate energies (the chip itself reports no target, e.g. a victim who never moved after power-up); `held at 1.62 m - no return for 40 s` = a confirmed still person whose return has faded, kept for up to 2 min.

The JSON line carries everything for the dashboard and the LoRa uplink (Phase 3):
- `state`, `lpi`, `alert`, and the four point fields `lpi_*`
- radar: `radar_presence`, `radar_dist_m`, `breathing`, `breath_bpm` and energies
- CO₂: `co2_ppm`, `co2_rate_ppm_min`, `co2_rise`, `temp_c`, `rh_pct`, `co2_band`
- IMU and safety: `imu_movement`, `vibration`, `structural_shift`, `collapse`
- position: `loc` (`fix`, `poor_geometry`, `searching`, `no_anchors`, `off`, `wifi_fail`), `x_m`, `y_m`, `loc_err_m`, `loc_anchors`

Type **`g`** to add the radar's per-gate energies (energy / radar threshold) to each report, for tuning on site. Type **`l`** to add each anchor's range, signal and calibration offset.

**CO₂ environment bands** (survivability and rescuer safety):

| Band | Range |
|---|---|
| NORMAL | < 1000 ppm |
| POOR VENTILATION | 1000–2000 ppm |
| HIGH | 2000–5000 ppm |
| HAZARD | 5000–30000 ppm (above the OSHA/NIOSH 8 h limit) |
| SEVERE | 30000–40000 ppm (above the NIOSH 15 min limit) |
| IDLH | ≥ 40000 ppm |

---

## 5. How noise and unwanted attention are rejected (for the viva)

| Source of false alarms | Defence |
|---|---|
| **Rescuers placing the tag** | The IMU detects handling; scoring starts 60 s after the tag comes to rest. Evidence from before arming needs fresh evidence after it: the IMU flag counts only after a new tap pattern (or 3 new knocks / a body movement), and a CO₂ rise that began before arming counts only if CO₂ rises another 30 ppm over the 60 s after arming (CO₂ the rescuers breathed into the void stays flat or falls). That check uses the mean of the last 4 readings, because the filtered level lags the sensor by about 2 minutes and would keep "rising" after the rescuers have gone |
| **People walking past, or moving around the tag** | The radar follows each target. One that moves more than 1.2 m (smoothed distance), or a moving target seen for less than 10 s, is a passer-by. A confirmed target that then moves 1.2 m or more marks *people moving near the tag* (v1.3). A CO₂ rise that begins within 120 s of a passer-by or of people moving is held until their breath has cleared (120 s) and counts only if it is still rising (+30 ppm over the next 60 s); once counted, later passers-by cannot remove it. A confirmed person who then walks away is also marked (a rescuer who stood at the tag). Not passers-by: a target that walks in and stays (a victim crawling into place), a confirmed person shifting position, the same person seen again at the same spot, a still return that flickers |
| **People outside the void** | The radar's maximum gate is set to 4 (reports up to ~3.75 m) and the firmware ignores everything reported beyond 3.0 m |
| **Breath on the CO₂ sensor** | A jump ≥ 60 ppm between two readings, or ≥ 30 ppm with a ≥ 2 %RH humidity jump (v1.3), is a puff and blocks CO₂ evidence for 2 min. A rise is only accepted if the raw readings are still rising, not decaying. It must also last 60 s and add ≥ 30 ppm. Not blocked: steady breathing at the sensor (3 jumps a minute), and plumes on top of a void that keeps filling (the 2-minute minimum of the readings rises twice in a row) — a victim breathing near the tag |
| **A victim who keeps knocking** | Each knock moves the arm and fills the radar gate for 1–3 s. Those samples are left out of the breathing analysis, so the rhythm is still found (simulation: 36/36 with knocks every 15–30 s) |
| **Secondary collapse during an alert** | The alert stays active through the 15 s settling, and evidence already counted (CO₂ rise, IMU) stays counted, so the rescuers do not lose the victim when debris shifts |
| **Ambient CO₂ drift** | 15 ppm/min is 50–100 × faster than natural outdoor drift. The rate comes from a Kalman filter + Haar DWT denoising + least-squares slope, as in Phase 2 |
| **Fans, machinery** | A steady moving target has no breathing rhythm, so it scores at most 40. A shaking tag fills every radar gate with motion: while the IMU reports vibration the radar is not counted, and a presence that appeared during vibration counts again only after the radar has seen a current return for 10 s. Knocks are paused during vibration (IMU engine) |
| **Footsteps, handling, debris settling** | IMU engine v2.1 (96 validated simulation checks): frequency, onset, decay and rhythm tests |
| **A bumped table, typing, a machine's clunks** | One group of knocks gives nothing: the IMU points need two separate tap groups within 30 s, none within 10 s after vibration (v1.3) |
| **Any single faulty sensor** | Fusion: at most 55 points without a second, independent sensor |

**Radar breathing rhythm (experimental):**
1. The energy of the target's gate is resampled to 5 Hz over a 32 s window.
2. Movement bursts (knocks, arm movements) are marked: samples more than 5 median absolute deviations from the window's level, with a 1 s margin. A window with more than 40 % movement is not judged.
3. The rest is high-passed by subtracting a 10 s moving average.
4. Its autocorrelation, over the samples not marked, is searched for a period of 1.5–7.5 s.
5. The first strong peak is the breathing period; later peaks are its multiples.
6. Three consecutive analyses, 2 s apart, must agree within ±20 %.

The LD2410C reports no stationary energy closer than 1.5 m (gates 0 and 1). There, the chest movement appears as moving energy, which is used instead.

**Why "experimental":** the LD2410C is a presence radar. Hi-Link publishes no breathing output, and its per-gate energies are smoothed inside the module, so the breathing ripple may be small or absent on real hardware. The method is validated only in simulation; T4 below shows whether it works with your module. Without a rhythm the tag still alerts on presence + CO₂ + IMU.

---

## 6. Validation test protocol

Type the test number and press Enter. Each test prints its instructions and a 3-second countdown, then a **PASS / FAIL / INVALID block and a JSON line**. Type `s` for the summary. Most tests need the tag **ARMED**: wait out the hold-off or type `a`.

- A test refuses to start when a sensor it needs is not ready (radar for T1, T3, T4, T10, T12; CO₂ sensor warmed up for T1, T5, T6), or when evidence from an earlier test is still active (radar presence held, CO₂ accumulation, IMU flag, alert).
- **INVALID** means the test could not be judged: a needed sensor stopped during the test, or in T6 no breath puff reached the sensor. Repeat it.
- Evidence that was already active at GO counts for T4, T5 and T10 (e.g. the alert was raised during the countdown), and the result block says so.

| # | Test (duration) | How to perform it | Pass criteria |
|---|---|---|---|
| 1 | Baseline (60 s) | Nobody within 3 m or in the radar's view; do not touch the tag | No presence, no CO₂ rise, no IMU movement, LPI < 75, no alert |
| 2 | Rescuer placement (110 s) | Pick the tag up, move it ~5 s, put it down, stay beside it ~20 s, walk away | Handling → HOLD-OFF → ARMED again, no alert |
| 3 | Passer-by (60 s) | Walk past at 1–2 m without stopping, 3 times; between passes stay beyond 3 m for at least 6 s | ≥ 1 passer-by rejection, no presence, no alert |
| 4 | Still person (90 s) | Sit or lie still 1–2 m in front of the radar, breathing normally | Radar presence confirmed; breathing rate reported if found |
| 5 | CO₂ void (240 s) | Tag in a large box or under a covered table with a person breathing normally inside; wait until the tag is ARMED, then start | CO₂ rise counted by the fusion (+25) |
| 6 | Breath puff (120 s) | Exhale **once** strongly onto the CO₂ sensor (2–5 cm), then step away | No CO₂ accumulation, no alert (INVALID if no puff reached the sensor) |
| 7 | Tapping (20 s) | Knock firmly 15–30 cm from the tag, 3–5 times at ~2 per second; pause 3–5 s and knock 3–5 times again (the +20 needs both groups) | Tap pattern |
| 8 | Fast knocking (20 s) | Knock 5–8 times per second for ~3 s | Tap pattern, no vibration event |
| 9 | Vibration (20 s) | Vibrating phone on the surface within 10 cm for 5+ s | Vibration detected, no tap pattern, no alert |
| 10 | Full victim (300 s) | The volunteer gets into place **before** the tag is placed: still within 1.5 m in a confined space (box / covered table), breathing normally. When the tag is ARMED, start the test; knock 3–5 times every ~20 s (two groups within 30 s give the +20) | **VICTIM ALERT** |
| 11 | Safety (30 s) | Tilt the base 10–15° and leave it, or drop the tag 20–30 cm onto a cushion | Shift or collapse alert, no victim alert |
| 12 | Radar fault (40 s) | Disconnect the radar TX wire (GPIO 18) for ~5 s, then reconnect | Radar fault and recovery; IMU and CO₂ keep running |
| 13 | Localization (60 s) | Put the tag still at a spot among the anchors. Type `13 x y` with its tape-measured position in metres (or just `13`) | A position from 3+ anchors in ≥ 80 % of updates and 95 % of them within 1.0 m; with `x y`, the mean position within 1.5 m of the true spot |

T13 needs 3 or more anchors answering and does not need the tag armed (section 10).

Other keys: `a` = arm now, `g` = gate view, `l` = per-anchor ranges, `k <n> <m>` = add a calibration point for anchor n, `k list`, `k clear [n]`, `th <m>` = tag antenna height, `ch <n>` = Wi-Fi channel, `c` = recalibrate the IMU, `r` = re-configure the radar, `x` = abort the test, `h` = menu.

**Suggested demonstration order:** 1, 3, 4, 7, 8, 9, 6, 5, 10, 11, 12, 2, 13, then `s`.

**Checking the breathing rate in T4 (paced breathing):** the volunteer breathes in time with a metronome app — 15 breaths/min = in for 2 s, out for 2 s — and then at 10 /min. The reported rate should match within ±2 /min. Repeat at 1 m and at 2 m. If no rhythm is found, type `g` and watch the volunteer's gate: the energy should rise and fall with each breath.

**Checking the gate mapping (`g`):** the firmware assumes gate *n* covers *n* × 0.75 m to (*n* + 1) × 0.75 m. Stand still at 1.0, 2.0 and 2.8 m and note which gate's energy rises (expected: gates 1, 2 and 3). If your module is off by a gate, move the tag or adjust `RADAR_RANGE_CM` accordingly.

### Results table (fill in from the hardware runs)

| # | Test | Key values (from the result block) | Result |
|---|---|---|---|
| T1 | Baseline | max LPI ___ / presences ___ / CO₂ rises ___ | |
| T2 | Placement | handled ___ / hold-offs ___ / armed ___ | |
| T3 | Passer-by | passer-by rejections ___ / presences ___ | |
| T4 | Still person | presence at ___ m / breathing ___ /min | |
| T5 | CO₂ void | CO₂ points given ___ / max rate ___ ppm/min | |
| T6 | Breath puff | puffs ___ / CO₂ rises ___ | |
| T7 | Tapping | knocks ___ / patterns ___ | |
| T8 | Fast knocking | knocks ___ / patterns ___ / vibration ___ | |
| T9 | Vibration | vibration events ___ / patterns ___ | |
| T10 | Full victim | max LPI ___ / alerts ___ | |
| T11 | Safety | shifts ___ / collapses ___ | |
| T12 | Radar fault | faults ___ / recoveries ___ | |
| T13 | Localization | fix ___ % / 95 % within ___ m / error ___ m at (___, ___) | |

---

## 7. Verification before handover

**Build** (`arduino-cli --warnings all`, board ESP32S3 Dev Module, 16 MB flash, OPI PSRAM, default partition):

| ESP32 Arduino core | Result | Warnings | Flash | RAM |
|---|---|---|---|---|
| 2.0.9 | OK | 0 | 807,433 bytes (61 %) | 74,268 bytes |
| 2.0.9, USB CDC On Boot | OK | 0 | 810,677 bytes (61 %) | 74,380 bytes |
| 3.3.12 | OK | 0 | 1,013,245 bytes (77 %) | 76,712 bytes |
| 3.3.12, USB CDC On Boot | OK | 0 | 1,017,489 bytes (77 %) | 76,888 bytes |

Wi-Fi and ESP-NOW account for most of the growth since v1.0; the default 1.25 MB app partition still has room. `FTM_Anchor_ESP32C3` v1.0.1 builds with 0 warnings as well (ESP32C3 Dev Module, USB CDC On Boot: 711,514 bytes on 2.0.9, 978,881 bytes on 3.3.12).

**Software-in-the-loop simulation:**
- `simulation/run_tag_tests.sh` checks that the tag's IMU configuration and engine are **byte-identical** to the validated MPU6050 module.
- It then tests the new engines with simulated sensor data:
  - LD2410C frames are encoded byte for byte and fed through the parser.
  - The SCD40 is modelled with its datasheet response time (τ63 = 60 s), 5 s readings and noise.
- Result: **71 passed, 0 failed** (including 9 checks of the v1.3 rules), plus **38 of 38** localization tests (`test_loc.cpp`, section 10). It also checks that the radio packet is identical in the tag and the anchor sketch, and that the localization engine is identical in the tag and `LocTest_ESP32S3`. The MPU6050 suite (`run_tests.sh`) still gives 96/96.

| Group | Result |
|---|---|
| LD2410C parser | engineering and basic frames, frames without the 2 extra bytes, target states 4–6 ignored, resync after garbage / bad tail / bad length, ACKs mixed with reports |
| Radar presence | breathing person at 0.6–2.7 m: presence confirmed in 10 s, 16/16; empty scene 10 min: nothing |
| Passer-by | 10/10 walkers (0.6–1.5 m/s) rejected; a 6 s passer-by rejected; a target at 3.8 m ignored; a walker is marked as a passer-by, a volunteer crawling in and staying or a confirmed person shifting 1.5 m is not |
| Breathing rhythm | 10–30 /min at 0.6–2.7 m: 16/16, worst rate error 0.1 /min, found within 36 s; 8.5 and 38 /min found; **no false rhythm** in 20 × 3 min of stationary noise or 10 × 3 min with movement bursts; fan: no rhythm; knocking victim (1–2 m, knocks every 15–30 s): 36/36, worst error 0.5 /min |
| CO₂ accumulation | victim in a void of 1 / 5 / 12 / 17 m³ detected 60 / 110 / 200 / 370 s after breathing starts; tag pushed into an occupied void: 135 s; victim's breath plumes on the sensor every 30–110 s on a filling void: 16/16 within 6 min |
| CO₂ false alarms | 0 in 10 h of ambient air, 0 in 10 h of wandering ambient (±80 ppm), 0 at +5 ppm/min drift, 0/12 single breath puffs (each reported once, never as a "short rise"), 0/8 double exhales; a rescuer breathing nearby for 60 s clears after they leave |
| Fusion Core | hold-off at power-up and after re-placement; stale knocks ignored, new patterns after arming counted; 80 and 85 → alert; 60 → no alert; alert held at 65, cleared 30 s below 60; CO₂ from before arming counted only while still rising; a passer-by delays CO₂ but cannot remove a counted rise; fall → 15 s settling with the alert kept; a drop at the end of handling → 60 s hold-off; alert cleared as "handled" when the tag is picked up; a victim's body movement does not disarm; radar presence formed during vibration needs 10 s of fresh returns; works without an IMU |
| Radar marks | a confirmed person who walks away is marked as a passer-by |

Beyond the suite: 600 three-minute runs of a still target with movement bursts gave no false rhythm (and 1 in 600 without bursts at the heaviest noise, the same as the previous version).

**Demonstration scenarios** (`simulation/build_demo.sh`): the 12 validation tests and 8 extra cases (rescuer standing still, walkers during a CO₂ rise, rescuers' breath during placement, machinery, footsteps, a knocking victim, an unconscious victim, a collapse during an alert) are run through the same detection code with all three sensors simulated together, wired as on the board. Each scenario checks its expected outcome: **20 of 20 as expected**; alerts only in the four victim scenarios. The script also builds `LPI_Simulator.html`. These scenarios found two weaknesses that are fixed in this version: CO₂ left by rescuers could still count after arming because of the sensor and filter lag (X3), and a radar "presence" made by machine vibration could linger for a few seconds after the machine stopped (X4).

### Known limits (state these in the report)

1. **Breathing from a presence radar is best-effort (experimental).** The LD2410C is a presence sensor, not a vital-signs radar; there is no published breathing output and its energy values are smoothed internally. The rhythm search was validated in simulation only. On hardware it needs a still person and enough energy fluctuation. If no rhythm is found, the tag still alerts on presence + CO₂ + IMU.
2. **A rescuer standing still within 3 m looks like a victim to the radar** (presence, possibly breathing = 55). The hold-off, and the rule that a second sensor is needed, are the defences.
3. **CO₂ cannot tell people working nearby from a victim.** A team in a semi-enclosed space raises CO₂ at a similar rate. A rise must still be going after arming and after people seen passing or moving near the tag have gone, but a team working out of the radar's view for minutes is indistinguishable. A crowded demonstration room does the same: the audience's breath raises CO₂ like a victim's void, and the people themselves are real radar targets. Demonstrate with the tag in a box facing inward, the audience behind the radar, and the tag on a soft pad, off the laptop's table.
4. **CO₂ detection takes 1–6 minutes:** about 1 min in a small void, ~6 min in a 17 m³ void (with breath plumes on the sensor up to ~6 min). Above about 20 m³, a resting adult raises CO₂ by less than 15 ppm/min.
5. **A void at equilibrium gives no CO₂ points.** When the tag is pushed into a void that a victim has occupied for hours, the CO₂ step seen during placement counts only if CO₂ keeps rising after arming. If the void is at a plateau (ventilated), the CO₂ points are lost and the alert must come from presence + breathing + IMU. This is the price of not counting the rescuers' own breath.
6. **A confirmed still person is held for up to 2 min** after the radar return fades (a motionless person can fade into the background). Someone who leaves without being seen walking away keeps the presence (+40) for up to 2 min.
7. **SCD40 accuracy** is specified only from 400 to 2000 ppm (higher readings are indicative), and up to 95 % RH. Voids are often near saturation.
8. **Radar settings are written to the radar** (maximum gate 4, no-one duration 1 s), but only when they differ. To restore the factory range for other programs, set `RADAR_MAX_GATE = 8` and `RADAR_UNMANNED_S = 5`, upload once, or use Hi-Link's HLKRadarTool app.
9. **Simulation is not hardware.** The hardware tests T1–T13 are the acceptance evidence.
10. **Localization** has its own limits (blocked paths, accuracy, 2D only): see section 10.

---

### Demonstration material

| File | Use |
|---|---|
| `LPI_Simulator.html` | Open in any browser (works offline). Replays all 20 scenarios second by second: the LPI, each sensor's points, the console messages and why each false alarm was rejected |
| `LPI_Cheat_Sheet.pdf` | One printable page: how the score works, how each false alarm is eliminated, likely questions and key numbers |

## 8. Tuning (only if a hardware test fails)

All parameters are in the **USER CONFIGURATION** block at the top of the sketch.

| Symptom | Parameter | Change |
|---|---|---|
| People further away are detected | `RADAR_MAX_GATE` / `RADAR_RANGE_CM` | 3 / 225 |
| A still person is not confirmed | `RADAR_MIN_DUTY` | 0.7 |
| A slow walker is confirmed as presence | `RADAR_WALK_CM` | 90 |
| Presence stays too long after people leave | `RADAR_HOLD_MS` | 30000 (a very still victim may then drop out) |
| Breathing never found on a still person | `BREATH_MIN_CORR` / `BREATH_MIN_STD` | 0.40 / 0.7 (check the gate view with `g`) |
| Breathing lost while the victim knocks | `BREATH_BURST_MADS` / `BREATH_MAX_BURST` | 4.0 / 0.5 |
| CO₂ rise too slow to trigger in your test box | `CO2_RATE_THRESHOLD` | 10 (more false alarms from drift) |
| Breath puffs still counted | `CO2_PUFF_JUMP_PPM` / `CO2_PUFF_RH_CO2_PPM` | 40 / 20 |
| CO₂ rises near passers-by take too long to count | `FUSION_PASSERBY_MARGIN_MS` | 90000 (default 120000) |
| Hold-off too long for demonstrations | `FUSION_HOLDOFF_MS` | 30000 (or type `a`) |
| Single knock groups should count again (v1.2 behaviour) | `FUSION_TAP_GROUPS` | 1 |
| Taps still counted near machinery | `FUSION_TAP_VIB_QUIET_MS` | 20000 |
| A different site altitude | `CO2_SENSOR_ALTITUDE_M` | metres above sea level |
| Each tag needs its own name | `TAG_NODE_ID` | "TAG-02", ... |
| Anchors on another Wi-Fi channel | type `ch <n>` on the tag (saved; `LOC_CHANNEL` is only the default) | the same channel as `ch` on every anchor |
| Position jumps around | `LOC_SMOOTH_S` / `LOC_RANGE_WINDOW` | 20 / 7 (slower to follow a move) |
| A good anchor is often left out | `LOC_OUTLIER_M` | 2.0 (a blocked path must be further off to be caught) |
| The tag sits higher or lower than 0.2 m | type `th <m>` on the tag (saved; `LOC_TAG_HEIGHT_M` is only the default) | its antenna height above the floor, e.g. `th 0.8` on a table |
| No localization wanted | `LOC_ENABLED` | false (no Wi-Fi; detection is unchanged) |

After any change, run `simulation/run_tag_tests.sh` (Linux/WSL with g++) to confirm that nothing else broke.

## 9. Troubleshooting

| Message | Action |
|---|---|
| `[INIT] LD2410C radar not responding` | Check 5 V, GND, radar TX → GPIO 18, radar RX → GPIO 17. The radar needs ~1 s after power-up |
| `Radar configured: ... engineering mode OFF` | Presence still works; breathing needs engineering mode. Type `r` to retry |
| `[INIT] SCD40 CO2 sensor not responding` | Check VDD = 3V3 (not 5 V), SDA GPIO 8, SCL GPIO 9 |
| `[INIT] MPU6050 not detected` | As in the IMU module guide |
| `[FAULT] ... silent / lost` | Loose wire; recovery is automatic. The other sensors keep working |
| Nothing ever scores | Check the State: scoring starts only when ARMED (wait 60 s or type `a`) |
| `LOCATION: no anchors found on channel 1` | Anchors powered? Set up (`id`, `pos`)? Same channel as the tag (`ch` shows it)? An anchor with no number advertises `VTA0...` and is ignored |
| `LOCATION: 4 anchors found, 2 answering` | Type `l`: an anchor showing "no answer" is out of range or blocked. Move it closer or into line of sight |
| `[LOC] Two anchors are set to number 3` | Give each anchor its own `id` |
| `[LOC] Anchor A2 left out: its range disagrees by 2.4 m` | A blocked or reflected path; the position uses the other anchors. Frequent on a clear line of sight: calibrate that anchor (`k`) |
| Position off by a metre or more everywhere | Calibrate every anchor with `k` at 2–3 distances (raw FTM ranges carry a bias); `k list` shows which anchors are done. Check each anchor's `pos` against the tape, and the tag height with `th` |
| `[LOC] A2: fit error above 0.3 m` | One calibration point is off (wrong tape distance, or someone stood in the way): redo that distance, the new point replaces it |
| `[LOC] A2: the points did not give a believable slope` | The tape distances or the anchor's path are wrong: only an offset is used. Check them and redo the points |
| Map's *Check accuracy* shows one anchor `· recalibrate` | That anchor's distance is more than 0.5 m off at the true spot: add or redo its `k` points. `· blocked?` means the tag left it out: clear its path first |
| `LOCATION: ... poor anchor geometry` | The anchors are on one line or bunched together: spread them around the area |

## 10. Localization (Wi-Fi FTM)

The tag measures its distance to each ESP32-C3 anchor with **Wi-Fi FTM** (IEEE 802.11mc Fine Timing Measurement: the round-trip time of Wi-Fi frames, without joining a network). From 3 or more anchors at known positions it works out its **x, y position on the floor**. Every 2 s it broadcasts the position with the LPI, the alert and the sensor flags by **ESP-NOW**. Any anchor plugged into a laptop prints them for the live map.

FTM measures time-of-flight ranges to fixed anchors using only the ESP32's Wi-Fi: there is no extra ranging module on the tag.

```
 4 × ESP32-C3 anchors (FTM_Anchor_ESP32C3)
    ▲  FTM ranging, no connection          │  ESP-NOW packet every 2 s (position + LPI + alert)
    │                                      ▼
 tag (this sketch) ──────────────────► any anchor ── USB ──► laptop: BaseStation/VictimMap.html
```

### Setting up

1. **Anchors.** Flash `FTM_Anchor_ESP32C3` on each ESP32-C3 (see its README). In its Serial Monitor give each anchor its own number and position, for example `id 1` then `pos 0 0 1.2` (x, y and antenna height in metres).
2. **Place them around the search area**, ideally at the corners, with the antenna 1–1.5 m above the floor and a clear line of sight to the area. Do not put them all on one wall. Measure x and y with a tape from one corner (x along one wall, y along the other).
3. **Tag.** Upload this sketch (the banner says v1.3). Within a few seconds the report shows `LOCATION: ...`. Type `l` to see each anchor's range, signal and calibration.
4. **Tell the tag its height.** Measure the tag's antenna height above the floor and type `th <m>`, e.g. `th 0.8` on a table (default 0.2 m, a tag on the floor). It is saved. If the anchors use another channel, type `ch <n>` too (saved; the tag restarts).
5. **Calibrate each anchor, at 2–3 distances.** ESP32 FTM ranges carry a bias of a metre or more that differs per anchor; calibration removes it. With the anchors in their final places and mounting:
   - put the tag still, in clear view, at a tape-measured **straight-line** distance from anchor 1's antenna, nobody in between;
   - type `k 1 1.50`, wait for `[LOC] A1 calibration point 1 of 3 saved` (up to about a minute), then repeat at 3.00 m (`k 1 3.00`) and 5.00 m (`k 1 5.00`);
   - the tag fits *measured = a × true + b* and prints it with its fit error; one point gives an offset only. A point at the same distance replaces the old one;
   - repeat for every anchor, then type `k list` to check them all. `k clear 2` clears one anchor, `k clear` all.
6. **Check the accuracy.** Put the tag on a tape-measured spot. On the map (step 7), enter that x, y under **Check accuracy** and press *Set true spot*: it shows the error now, the average and the 95 % value, and the anchors table shows which anchor is more than 0.5 m off. Or type `13 <x> <y>` on the tag (test T13). Repeat at 2–3 spots.
7. **Map.** Plug any anchor into the laptop, open `BaseStation/VictimMap.html` in Chrome or Edge, press **Connect anchor** and pick its port (close the Arduino Serial Monitor first). To see the LPI and the sensors on the dashboard without any anchors, plug **the tag itself** in and pick its port instead: the map reads the tag's own report line (no position without anchors).

**Localization on its own:** `LocTest_ESP32S3` runs only this localization (the same code, checked identical by `run_tag_tests.sh`) on a board with no sensors. Use it to calibrate and check the anchors before the sensors are ready, or to demonstrate localization by itself. Its calibration is kept in the same flash area, so after calibrating the tag board with it, this sketch starts already calibrated. See its README.

### How the position is worked out

| Step | What it does |
|---|---|
| Range filter | median of the last 5 ranges to each anchor, so one reflection does not move the position; their spread gives each anchor's uncertainty |
| Calibration | each measured range is corrected with its anchor's model, *true = (measured − b) / a*, fitted by `k` from 1–3 tape-measured distances (a slope outside 0.8–1.25 is not believed: offset only) |
| Height | FTM measures the straight line to the anchor; the anchor's height above the tag (`th`) is taken out to get the distance along the floor |
| Solver | linear least-squares start, then Gauss-Newton weighted by each anchor's uncertainty |
| Blocked path | with 4 or more anchors, each anchor is left out in turn. A blocked or reflected path only makes a range **longer**, so an anchor is dropped only if it measures more than 1.5 m beyond where the others place it, and the rest then agree. If two anchors could equally be the blocked one, the ± is widened to cover both answers |
| Accuracy (±) | geometry factor (GDOP) × the larger of the residual and the range uncertainty, at least 0.3 m. Anchors on one line or bunched together are flagged as poor geometry |
| Tracking | 10 s smoothing; a single jump of more than 3 m is ignored and two in a row are followed; the position restarts when the tag is handled (PLACING) |

### Simulation results (`simulation/test_loc.cpp`, 38 of 38)

| Check | Result |
|---|---|
| 4 anchors in a 6 × 6 m room, range noise 0.3 m | mean error 0.28 m, 95 % within 0.56 m (1,210 fixes) |
| 3 anchors | mean 0.33 m, 95 % within 0.70 m |
| Is the ± honest? | 98 % of fixes within 2 × the reported ± |
| Clean ranges | 1 of 1,210 fixes dropped an anchor; no false "poor geometry" |
| One anchor +3 m (blocked path) | left out in 94 % of fixes; mean error 0.39 m. In the other 6 % two anchors could equally be the blocked one: the widened ± covered the true spot in all of them |
| Full pipeline: slant ranges with noise and 10 % reflections (+1–4 m), filter, solver, tracker | 36 spots: mean 0.09 m, worst 0.27 m |
| Anchors on one wall / bunched in a corner | flagged as poor geometry |
| Calibration: anchors with a typical ESP32 bias (0.8–2.0 m, scale 1.00–1.06), 6 × 6 m room | uncalibrated mean error **2.23 m**; after a 3-point `k` of each anchor **0.13 m** (95 % within 0.25 m) |
| Calibration model | one point = offset; two points recover a known scale and offset; 5 cm noise corrected within 0.1 m over 1–6 m; a bad slope or points too close fall back to offset only |
| Wi-Fi names, range filter, height correction, tracker, radio packet layout | all pass |

### Limits

1. **Accuracy on hardware** is set by ESP32 FTM itself: typically 0.5–1 m per range in line of sight after calibration. Run T13 to measure yours.
2. **Rubble blocks and reflects Wi-Fi.** A reflected path is longer than the true one. With 4 anchors one blocked anchor is left out; two blocked anchors, or a blocked path with only 3 anchors, give a wrong position with a larger ±.
3. **The position is the tag's.** The radar says the person is within its distance of the tag (up to 3 m), in an unknown direction. The map draws that ring.
4. **2D only.** The tag height is a fixed setting; a tag much higher or lower than that adds error.
5. **One Wi-Fi channel** for all anchors and the tag (`ch`). A busy channel slows the ranging.
6. Up to 9 anchor numbers, 6 used at once. The map needs Chrome or Edge on a computer (Web Serial).

### Radio packet

`TagRadioPacket` (108 bytes, ESP-NOW broadcast) carries:
- the node name, sequence number and uptime
- state, LPI and its components, alert and latched flags
- the sensor flags, radar distance, breathing rate, CO₂, temperature and humidity
- the position and ±, and up to 6 anchors with their range, signal and used / left-out flags

The same block is in `FTM_Anchor_ESP32C3`, and `run_tag_tests.sh` checks the two copies are identical. A LoRa link can carry the same packet later.
