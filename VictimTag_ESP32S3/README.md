# Victim-Detection Tag — Three-Sensor Fusion Node (v1.0)

**Project:** Multi-Modal Sensor Fusion and UWB Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses
**Module:** the tag node of Phase 3: HLK-LD2410C radar + SCD40 CO₂ + MPU6050 IMU on one ESP32-S3-WROOM-1-N16R8, fused into the Life Probability Index (LPI)
**Firmware:** `VictimTag_ESP32S3.ino`, a single file with no external libraries

---

## 1. What the tag does

The tag is pushed into a void in the rubble. It watches for signs of life, rejects environmental noise and the rescuers themselves, and raises a **VICTIM ALERT** when the evidence from at least two sensors agrees.

| Sensor | What it detects | LPI points |
|---|---|---|
| HLK-LD2410C 24 GHz radar | A **stable target within 3 m** for 10 s (moving or still person) | **40** |
| HLK-LD2410C (engineering mode) | A **breathing rhythm** (8–40 breaths/min) in the target's radar energy | **15** |
| SCD40 CO₂ sensor | CO₂ **rising ≥ 15 ppm/min for 60 s** (a person breathing in a closed void) | **25** |
| MPU6050 IMU | A victim's **tapping pattern** or **slow body movement** (engine v2.1, unchanged) | **20** |

**VICTIM ALERT** when the LPI is **≥ 75 for 3 s**. It stays active while the LPI is ≥ 60 and clears after 30 s below 60. No single sensor can reach 75 on its own, which is the main defence against false alarms. For example:
- radar presence + breathing + CO₂ = 80 → alert (an unconscious, motionless victim)
- radar presence + CO₂ + tapping = 85 → alert
- radar presence + breathing = 55 → no alert (could be a rescuer standing still)

The IMU also gives two **rescuer safety alerts** that are not signs of life: **structural shift** (debris settling, ≥ 5°) and **secondary collapse** (free fall + impact).

The weights follow the Phase 2 plan (radar 40, CO₂ 25, IMU 20, alert 75). The plan's "+15 heart rate" slot is filled by the radar **breathing rhythm**, because the LD2410C gives no heart rate.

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

No libraries are needed. Open the folder `VictimTag_ESP32S3`: the folder name and the `.ino` name must match.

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
| PLACING | the tag is being handled: sustained rotation (> 1 s), a fast turn (> 45 °/s) or a fall. Scoring is paused |
| HOLD-OFF | the tag is still. For **60 s** nothing counts, so the people who placed it can step away |
| SETTLING | 15 s after a fall or secondary collapse (no rescuer hold-off needed) |
| ARMED | the LPI is calculated and alerts can be raised |

A victim's small body movement does not count as handling. Picking the tag up again restarts the hold-off.

### Message types

| Prefix | Meaning |
|---|---|
| `[RADAR]`, `[CO2]`, `[IMU]` | a sensor found something (presence, breathing, CO₂ accumulation, knocks, ...) |
| `[RADAR-REJECT]`, `[CO2-REJECT]`, `[IMU-REJECT]`, `[IMU-INFO]` | something was considered and **rejected**, with the reason |
| `[FUSION]` | tag state changes; evidence the Fusion Core refused to count |
| `[ALERT]` | **VICTIM ALERT** raised or cleared |
| `[INIT]`, `[FAULT]`, `[RECOVERY]` | sensor start-up, loss and automatic recovery |
| `[TEST]`, `[CMD]` | validation menu |

### Rejection messages you may see

| Message | Meaning |
|---|---|
| `[RADAR-REJECT] Target moved 1.8 m in 3 s - a person walking past` | someone walked through the range |
| `[RADAR-REJECT] Target at 2.10 m seen for only 4.2 s (needs 10 s) - passer-by` | someone passed briefly |
| `[RADAR-REJECT] Target ... seen in only 55 % of the last 10 s - too intermittent` | a weak, flickering return |
| `[CO2-REJECT] Breath puff on the sensor (+640 ppm in one reading ...)` | someone breathed onto the sensor |
| `[CO2-REJECT] CO2 rise lasted only 35 s (+22 ppm) - needs 60 s` | a short rise, e.g. a breath that decayed |
| `[FUSION] CO2 rise not counted: a person passed the tag 40 s ago (their breath)` | the CO₂ rise coincides with a passer-by |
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
{"node":"TAG-01","report":57,...}
```

The JSON line carries everything for the dashboard and the LoRa uplink (Phase 3):
- `state`, `lpi`, `alert`, and the four point fields `lpi_*`
- radar: `radar_presence`, `radar_dist_m`, `breathing`, `breath_bpm` and energies
- CO₂: `co2_ppm`, `co2_rate_ppm_min`, `co2_rise`, `temp_c`, `rh_pct`, `co2_band`
- IMU and safety: `imu_movement`, `vibration`, `structural_shift`, `collapse`

Type **`g`** to add the radar's per-gate energies (energy / radar threshold) to each report, for tuning on site.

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
| **Rescuers placing the tag** | The IMU detects handling; scoring starts 60 s after the tag comes to rest. Knocks and CO₂ rises from before arming are ignored |
| **People walking past** | The radar follows each target. One that moves more than 1.2 m (smoothed distance), or stays less than 10 s, is rejected as a passer-by. A CO₂ rise within 90 s of a passer-by is not counted |
| **People outside the void** | The radar range is limited to 3 m: the radar's maximum gate is set to 4, and the reported distance is checked as well |
| **Breath on the CO₂ sensor** | A jump ≥ 100 ppm between two readings is a puff and blocks CO₂ evidence for 2 min. A rise is only accepted if the raw readings are still rising, not decaying. It must also last 60 s and add ≥ 30 ppm |
| **Ambient CO₂ drift** | 15 ppm/min is 50–100 × faster than natural outdoor drift. The rate comes from a Kalman filter + Haar DWT denoising + least-squares slope, as in Phase 2 |
| **Fans, machinery** | A steady moving target has no breathing rhythm, so it scores at most 40. Machinery vibration is rejected by the IMU engine |
| **Footsteps, handling, debris settling** | IMU engine v2.1 (96 validated simulation checks): frequency, onset, decay and rhythm tests |
| **Any single faulty sensor** | Fusion: at most 55 points without a second, independent sensor |

**Radar breathing rhythm:**
1. The energy of the target's gate is resampled to 5 Hz over a 32 s window.
2. It is high-passed by subtracting a 10 s moving average.
3. Its autocorrelation is searched for a period of 1.5–7.5 s.
4. The first strong peak is the breathing period; later peaks are its multiples.
5. Three consecutive analyses, 2 s apart, must agree within ±20 %.

The LD2410C reports no stationary energy closer than 1.5 m (gates 0 and 1). There, the chest movement appears as moving energy, which is used instead.

---

## 6. Validation test protocol

Type the test number and press Enter. Each test prints its instructions and a 3-second countdown, then a **PASS/FAIL block and a JSON line**. Type `s` for the summary. Most tests need the tag **ARMED**: wait out the hold-off or type `a`.

| # | Test (duration) | How to perform it | Pass criteria |
|---|---|---|---|
| 1 | Baseline (60 s) | Nobody within 3 m or in the radar's view; do not touch the tag | No presence, no CO₂ rise, no IMU movement, LPI < 75, no alert |
| 2 | Rescuer placement (110 s) | Pick the tag up, move it ~5 s, put it down, stay beside it ~20 s, walk away | Handling → HOLD-OFF → ARMED again, no alert |
| 3 | Passer-by (60 s) | Walk past at 1–2 m without stopping, 3 times | ≥ 1 passer-by rejection, no presence, no alert |
| 4 | Still person (90 s) | Sit or lie still 1–2 m in front of the radar, breathing normally | Radar presence confirmed; breathing rate reported if found |
| 5 | CO₂ void (240 s) | Tag in a large box or under a covered table with a person breathing normally inside | Sustained CO₂ rise confirmed |
| 6 | Breath puff (120 s) | Exhale **once** strongly onto the CO₂ sensor, then step away | No CO₂ accumulation, no alert |
| 7 | Tapping (20 s) | Knock firmly 15–30 cm from the tag, 3–5 times at ~2 per second | Tap pattern |
| 8 | Fast knocking (20 s) | Knock 5–8 times per second for ~3 s | Tap pattern, no vibration event |
| 9 | Vibration (20 s) | Vibrating phone on the surface within 10 cm for 5+ s | Vibration detected, no tap pattern, no alert |
| 10 | Full victim (300 s) | Person still within 1.5 m in a confined space (box / covered table), breathing normally, knocking 3–5 times every ~20 s | **VICTIM ALERT** |
| 11 | Safety (30 s) | Tilt the base 10–15° and leave it, or drop the tag 20–30 cm onto a cushion | Shift or collapse alert, no victim alert |
| 12 | Radar fault (40 s) | Disconnect the radar TX wire (GPIO 18) for ~5 s, then reconnect | Radar fault and recovery; IMU and CO₂ keep running |

Other keys: `a` = arm now, `g` = gate view, `c` = recalibrate the IMU, `r` = re-configure the radar, `x` = abort the test, `h` = menu.

**Suggested demonstration order:** 1, 3, 4, 7, 8, 9, 6, 5, 10, 11, 12, 2, then `s`.

### Results table (fill in from the hardware runs)

| # | Test | Key values (from the result block) | Result |
|---|---|---|---|
| T1 | Baseline | max LPI ___ / presences ___ / CO₂ rises ___ | |
| T2 | Placement | handled ___ / hold-offs ___ / armed ___ | |
| T3 | Passer-by | passer-by rejections ___ / presences ___ | |
| T4 | Still person | presence at ___ m / breathing ___ /min | |
| T5 | CO₂ void | CO₂ rises ___ / max rate ___ ppm/min | |
| T6 | Breath puff | puffs ___ / CO₂ rises ___ | |
| T7 | Tapping | knocks ___ / patterns ___ | |
| T8 | Fast knocking | knocks ___ / patterns ___ / vibration ___ | |
| T9 | Vibration | vibration events ___ / patterns ___ | |
| T10 | Full victim | max LPI ___ / alerts ___ | |
| T11 | Safety | shifts ___ / collapses ___ | |
| T12 | Radar fault | faults ___ / recoveries ___ | |

---

## 7. Verification before handover

**Build** (`arduino-cli --warnings all`, board ESP32S3 Dev Module, 16 MB flash, OPI PSRAM, default partition):

| ESP32 Arduino core | Result | Warnings | Flash | RAM |
|---|---|---|---|---|
| 2.0.9 | OK | 0 | 346,873 bytes | 42,416 bytes |
| 3.3.12 | OK | 0 | 393,556 bytes | 46,104 bytes |
| 3.3.12, USB CDC On Boot | OK | 0 | 397,944 bytes | 46,296 bytes |

**Software-in-the-loop simulation:**
- `simulation/run_tag_tests.sh` checks that the tag's IMU configuration and engine are **byte-identical** to the validated MPU6050 module.
- It then tests the new engines with simulated sensor data:
  - LD2410C frames are encoded byte for byte and fed through the parser.
  - The SCD40 is modelled with its datasheet response time (τ63 = 60 s), 5 s readings and noise.
- Result: **40 passed, 0 failed**. The MPU6050 suite (`run_tests.sh`) still gives 96/96.

| Group | Result |
|---|---|
| LD2410C parser | engineering and basic frames, frames without the 2 extra bytes, target states 4–6 ignored, resync after garbage / bad tail / bad length, ACKs mixed with reports |
| Radar presence | breathing person at 0.6–2.7 m: presence confirmed in 10 s, 16/16; empty scene 10 min: nothing |
| Passer-by | 10/10 walkers (0.6–1.5 m/s) rejected; a 6 s passer-by rejected; a target at 3.8 m ignored |
| Breathing rhythm | 10–30 /min at 0.6–2.7 m: 16/16, worst rate error 0.1 /min, found within 36 s; 8.5 and 38 /min found; **no false rhythm** in 20 × 3 min of stationary noise; fan: no rhythm |
| CO₂ accumulation | victim in a void of 1 / 5 / 12 / 17 m³ detected 60 / 110 / 200 / 370 s after breathing starts; tag pushed into an occupied void: 135 s |
| CO₂ false alarms | 0 in 10 h of ambient air, 0 in 10 h of wandering ambient (±80 ppm), 0 at +5 ppm/min drift, 0/12 single breath puffs; a rescuer breathing nearby for 60 s clears after they leave |
| Fusion Core | hold-off at power-up and after re-placement; stale knocks ignored; 80 and 85 → alert; 60 → no alert; alert held at 65, cleared 30 s below 60; CO₂ after a passer-by ignored; fall → 15 s settling; a victim's body movement does not disarm; works without an IMU |

### Known limits (state these in the report)

1. **Breathing from a presence radar is best-effort.** The LD2410C is a presence sensor, not a vital-signs radar, and its energy values are smoothed internally. The rhythm search was validated in simulation only. On hardware it needs a still person and enough energy fluctuation. If no rhythm is found, the tag still alerts on presence + CO₂ + IMU.
2. **A rescuer standing still within 3 m looks like a victim to the radar** (presence, possibly breathing = 55). The hold-off, and the rule that a second sensor is needed, are the defences.
3. **CO₂ cannot tell rescuers working nearby from a victim.** A team in a semi-enclosed space raises CO₂ at a similar rate. A rise must continue 60 s after arming, and rises next to passers-by are ignored.
4. **CO₂ detection takes 1–6 minutes:** about 1 min in a small void, ~6 min in a 17 m³ void. Above about 20 m³, a resting adult raises CO₂ by less than 15 ppm/min. A void that has been occupied for hours sits at a plateau; pushing the tag in still shows the rise (135 s in simulation).
5. **SCD40 accuracy** is specified only from 400 to 2000 ppm (higher readings are indicative), and up to 95 % RH. Voids are often near saturation.
6. **Radar settings are written to the radar** (maximum gate 4, no-one duration 1 s), but only when they differ. To restore the factory range for other programs, set `RADAR_MAX_GATE = 8` and `RADAR_UNMANNED_S = 5`, upload once, or use Hi-Link's HLKRadarTool app.
7. **Simulation is not hardware.** The hardware tests T1–T12 are the acceptance evidence.

---

## 8. Tuning (only if a hardware test fails)

All parameters are in the **USER CONFIGURATION** block at the top of the sketch.

| Symptom | Parameter | Change |
|---|---|---|
| People further away are detected | `RADAR_MAX_GATE` / `RADAR_RANGE_CM` | 3 / 225 |
| A still person is not confirmed | `RADAR_MIN_DUTY` | 0.7 |
| A slow walker is confirmed as presence | `RADAR_WALK_CM` | 90 |
| Breathing never found on a still person | `BREATH_MIN_CORR` / `BREATH_MIN_STD` | 0.40 / 0.7 (check the gate view with `g`) |
| CO₂ rise too slow to trigger in your test box | `CO2_RATE_THRESHOLD` | 10 (more false alarms from drift) |
| Breath puffs still counted | `CO2_PUFF_JUMP_PPM` | 60 |
| Hold-off too long for demonstrations | `FUSION_HOLDOFF_MS` | 30000 (or type `a`) |
| A different site altitude | `CO2_SENSOR_ALTITUDE_M` | metres above sea level |
| Each tag needs its own name | `TAG_NODE_ID` | "TAG-02", ... |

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

## 10. Phase 3 hooks

- `tagFusionPacket()` returns a `TagPacket` with everything the **RFM95W LoRa** uplink needs: node id, state, LPI, alert, the radar distance, breathing rate, CO₂, temperature, humidity and the safety flags.
- The **DWM1000 UWB** position (X, Y) of the tag can be added to the same packet.
- The radar's target distance gives the victim's range from the tag.
