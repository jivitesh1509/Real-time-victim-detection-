# Localization Test — Wi-Fi FTM position only (v1.0)

**Project:** Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses
**Module:** a small stand-alone program that runs only the localization part of the victim tag. No sensors are needed.
**Firmware:** `LocTest_ESP32S3.ino`, no external libraries

---

## 1. What it is and when to use it

The victim tag (`VictimTag_ESP32S3`) does two jobs at once:
- **detection:** radar, CO₂ and IMU give the Life Probability Index;
- **localization:** Wi-Fi FTM to the anchors gives x, y.

This sketch is the **localization part on its own**. Its settings and its maths are the tag's, copied without a single change. `simulation/run_tag_tests.sh` fails if the two copies ever differ, so what you measure here is what the tag will do.

Use it to:
- **Set up and calibrate the anchors** without the sensors, for example while the tag is still on the breadboard or being moved to the zero PCB.
- **Measure the accuracy** at tape-measured spots (`t x y`). You get a pass or fail and a hint for each anchor.
- **Show localization on its own** to the evaluators. Carry the board around on a power bank and the map follows it.

| | Victim tag | Localization test |
|---|---|---|
| Sensors | LD2410C, SCD40, MPU6050 | none |
| Position engine | v1.2 | the same code |
| Commands | `k`, `k list`, `k clear`, `th`, `ch`, `l`, `13 x y` | the same, plus `t x y` |
| On the map | LPI, sensors, position | "position test": position only |

## 2. Hardware

- **One ESP32-S3 board.** The tag's own ESP32-S3-WROOM-1 N16R8 is fine: its sensors can stay wired, they are simply not used. An ESP32-C3 or ESP32-S2 also works. The original ESP32 does not: it has no FTM.
- **The anchors**, running `FTM_Anchor_ESP32C3` and set up with `id` and `pos` (see the anchor README).
- **Power:** the laptop's USB while you calibrate, and a phone power bank to walk around.

**The calibration is shared with the tag.**
- Both sketches keep the calibration, the channel (`ch`) and the antenna height (`th`) in the same place in flash (`vtag-loc`).
- So you can calibrate the tag's own board with this sketch, then upload `VictimTag_ESP32S3`. The tag starts already calibrated; type `k list` on it to see.
- The FTM bias belongs to the board and its antenna. Calibrate with the board that will be the tag: a calibration done on another board does not carry over.
- Uploading does not erase the calibration, unless *Erase All Flash Before Sketch Upload* is enabled in the Tools menu.

## 3. Arduino IDE setup

| Setting | Value |
|---|---|
| Board | **ESP32S3 Dev Module** (or **ESP32C3 Dev Module** for an ESP32-C3), ESP32 core 2.0.x or 3.x |
| USB CDC On Boot | **Enabled** if the cable is in the chip's own **USB** socket (every ESP32-C3 SuperMini); **Disabled** for the **COM/UART** socket |
| Other settings | the defaults (on the tag board you may keep 16 MB flash / OPI PSRAM) |
| Serial Monitor | **115200 baud**, "Newline" |

Open the folder `LocTest_ESP32S3`: the folder name and the `.ino` name must match. When you are done, upload `VictimTag_ESP32S3` again to get the full tag back.

## 4. What it prints

A start-up banner, then `[LOC]` messages as things happen, for example:

```
[LOC] Wi-Fi ready for FTM ranging on channel 1 - looking for anchors named VTA<n>_x_y_h
[LOC] Anchors found: 4 (was 0)
[LOC] POSITION: x 2.48 m, y 1.77 m (+/- 0.4 m) from 4 anchors
```

Every second, a report:

```
------------------------------------------------------------
LOCTEST | Report #42 | Uptime 00:00:42 | channel 1 | tag antenna 0.20 m high
POSITION: x 2.48 m, y 1.77 m (+/- 0.4 m, 3 anchors)
  A1 at (0.00, 0.00) h 1.20 m : raw 4.26 -> 3.24 m, floor 3.08 m | -52 dBm | ok 120, failed 3 | cal x1.031 +0.92 m | used
  A2 at (6.00, 0.00) h 1.20 m : raw 5.03 -> 4.07 m, floor 3.94 m | -58 dBm | ok 118, failed 5 | cal +0.96 m | used
  A3 at (6.00, 5.00) h 1.20 m : raw 5.90 -> 4.84 m, floor 4.74 m | -61 dBm | ok 117, failed 6 | cal x0.992 +1.10 m | used
  A4 at (0.00, 5.00) h 1.20 m : no range (no answer) | -79 dBm | ok 40, failed 60 | NOT CALIBRATED
  radio packets sent 21, failed 0 | scans 3
{"type":"loctest","node":"LOCTEST","report":42,...,"anchors":[...]}
```

| Part | Meaning |
|---|---|
| `POSITION` | the board's position on the floor and its ± accuracy, or why there is none yet |
| `raw 4.26 -> 3.24 m` | the FTM distance as measured, then after this anchor's calibration (straight line, antenna to antenna) |
| `floor 3.08 m` | the same distance along the floor (the height difference taken out); this is what the position uses |
| `ok 120, failed 3` | FTM measurements that worked and that got no answer |
| `cal x1.031 +0.92 m` | this anchor's calibration (*measured = 1.031 × true + 0.92 m*); `NOT CALIBRATED` means it has none yet |
| `used` / `LEFT OUT (blocked path)` | in the position, or left out because its distance disagrees with the others |
| JSON line | the same values, for logging the run |

Type `l` to hide or show the anchor lines.

## 5. Commands

| Command | What it does |
|---|---|
| `k <n> <m>` | Calibrate anchor *n*. Put the board still, in clear view, at a tape-measured **straight-line** distance *m* from the anchor's antenna, e.g. `k 1 3.00`. It takes the median of 20 ranges (up to about a minute) and saves one calibration point. Do 1.5, 3 and 5 m for each anchor; a point at the same distance replaces the old one |
| `k list` | Each anchor's points, its model and its fit error |
| `k clear` / `k clear <n>` | Forget all calibrations, or anchor *n*'s |
| `t <x> <y>` | 60 s **accuracy check** with the board at a tape-measured spot, e.g. `t 2.50 1.80` (3 s to step away first). `t` alone measures only the spread. `13 x y` works too, as on the tag. `x` cancels |
| `th <m>` | The board's antenna height above the floor (saved), e.g. `th 0.8` on a table. Default 0.2 m |
| `ch <n>` | Wi-Fi channel 1–13 (saved, the board restarts). It must be the same on every anchor |
| `l` | Anchor lines in the report on or off |
| `h` | Help |

### The accuracy check (`t x y`)

It uses the tag's test 13 rule:
- a position in **at least 80 %** of the updates;
- **95 %** of the positions within **1.0 m** of their mean;
- and, with the true spot given, a mean position within **1.5 m** of it.

At the end, each anchor's mean distance is compared with the distance it should have from the true spot:

```
============================================================
 ACCURACY CHECK - PASS
------------------------------------------------------------
 Position : 236 updates, fix in 98 % (up to 4 anchors) | mean x 2.61 m, y 1.74 m | 95 % within 0.31 m
 Error    : 0.13 m from the true spot (2.50, 1.80)
 Anchors  : distance along the floor from the true spot (mean over the check)
   A1 : expected 3.08 m, measured 3.12 m, difference +0.04 m - ok
   A2 : expected 3.94 m, measured 4.61 m, difference +0.67 m - RECALIBRATE: from this spot type 'k 2 4.07' (the straight-line distance)
   A3 : expected 4.74 m, measured 4.80 m, difference +0.06 m - ok
   A4 : expected 4.06 m, measured 4.02 m, difference -0.04 m - ok
============================================================
```

The suggested `k` uses the anchor's `pos` and the true spot, so it is only right if both were measured with a tape.

## 6. A 15-minute calibration and accuracy session

1. **Anchors in their final places**, all mounted the same way, set up with `id` and `pos` (anchor README). They must stay there: the calibration belongs to that placement.
2. **Upload this sketch** to the board that will be the tag. Within a few seconds: `[LOC] Anchors found: 4`.
3. **Height:** measure the board's antenna height above the floor and type `th`, e.g. `th 0.8` on a table.
4. **Calibrate each anchor at 3 distances.** For each anchor *n*, put the board at 1.5 m, 3 m and 5 m straight-line distance from its antenna, in clear view with nobody in between. Type:
   - `k n 1.50`
   - `k n 3.00`
   - `k n 5.00`

   Wait for `calibration point ... saved` each time.
5. **`k list`:** every anchor should show 3 points and a fit error below 0.3 m.
6. **Check 2–3 spots.** Put the board on a tape-measured spot, type `t <x> <y>` and step back. Read the result after 60 s. Redo any anchor the check says to recalibrate.
7. **Upload `VictimTag_ESP32S3`** to the same board: it keeps the calibration, channel and height.

## 7. A 2-minute demo for the evaluators

**Before:**
- Anchors at the corners; anchor 1 on the laptop's USB; `BaseStation/VictimMap.html` open in Chrome or Edge and connected (**Connect anchor**).
- The test board on a power bank.
- Three spots marked on the floor with tape, their x, y written next to them.

**Script:**
1. *"These four ESP32-C3 boards are the anchors. Each one knows where it is and says so in its Wi-Fi name."* Point at the squares on the map.
2. *"This board measures how long Wi-Fi signals take to reach each anchor and back. That gives four distances, and from them it works out where it is: the same code that runs in our victim tag."* The dot appears with its ± circle and the four distance rings crossing.
3. Put the board on spot 1. Enter its x, y under **Check accuracy** and press *Set true spot*. *"The green cross is the tape-measured spot; the error is shown live."*
4. Carry the board to spot 2, then spot 3. The map follows within a few seconds; the trail shows the path.
5. Optional: stand between the board and one anchor. *"A body or a wall makes that distance too long. With four anchors, the board notices the disagreement and leaves that anchor out."* The anchor's ring turns dashed: blocked path, left out.

## 8. Troubleshooting

| Symptom | Action |
|---|---|
| `POSITION: no anchors found on channel 1 yet` | Anchors powered and set up (`show` on each)? Same channel (`ch`) on the anchors and here? An anchor with no number advertises `VTA0...` and is ignored |
| `POSITION: 4 anchors found, 2 answering` | The anchor lines show which say `no answer`: out of range or blocked. Move closer or into line of sight |
| `[LOC] Calibration failed: anchor A2 not found` | That anchor is not in the scans: check its power and `id` |
| `[LOC] Calibration of A2 failed: only 6 of 20 ranges` | Too far or blocked: keep line of sight, try a shorter distance |
| `[LOC] A2: fit error above 0.3 m` | One point is off (wrong tape distance, someone in the way): redo it, the same distance replaces it |
| The check says `RECALIBRATE` for one anchor | Add or redo its `k` points; check its `pos` with the tape |
| The check says `LEFT OUT most of the time` | Its path is blocked: clear the line of sight, or move that anchor |
| `[LOC] Wi-Fi / ESP-NOW did not start` | Wrong board selected in the IDE (ESP32S3 or ESP32C3 Dev Module); restart |
| Not on the map | The map must be connected to an anchor on the same channel; a packet goes out every 2 s |
| `#error "The original ESP32 has no Wi-Fi FTM"` | Select the ESP32-S3 (or C3 / S2) board in the IDE |

## 9. Build check

`arduino-cli --warnings all`, no warnings in any build:

| Board | ESP32 core | Flash | RAM |
|---|---|---|---|
| ESP32S3 Dev Module | 2.0.9 | 712,065 bytes (54 %) | 50,532 bytes |
| ESP32S3 Dev Module, USB CDC On Boot | 2.0.9 | 698,533 bytes (53 %) | 50,316 bytes |
| ESP32S3 Dev Module | 3.3.12 | 895,636 bytes (68 %) | 52,128 bytes |
| ESP32S3 Dev Module, USB CDC On Boot | 3.3.12 | 916,065 bytes (69 %) | 52,528 bytes |
| ESP32C3 Dev Module, USB CDC On Boot | 2.0.9 | 726,944 bytes (55 %) | 45,972 bytes |
| ESP32C3 Dev Module, USB CDC On Boot | 3.3.12 | 1,011,841 bytes (77 %) | 43,960 bytes |

`simulation/run_tag_tests.sh` checks that this sketch's localization settings and engine (508 lines) are identical to the tag's. The engine itself is tested there by `test_loc.cpp`: 38 of 38 pass, including the calibration tests (a 2.23 m mean error uncalibrated, 0.13 m after calibration, in a simulated 6 × 6 m room).
