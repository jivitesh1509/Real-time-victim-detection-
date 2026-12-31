# Start here: latest version

**Project:** Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for Real-Time Victim Detection in Structural Collapses
**Dept. of EEE, The Oxford College of Engineering, Bengaluru**

This repository holds the project as it stands now: the latest code (tag v1.3, anchor v1.0.1, saved
28 Nov 2026) and the latest presentation files from December. Use these versions for any new hardware
set-up or demonstration. The code exactly as demonstrated at the 16–17 November review is described in
[`docs/Demo_16-17_Nov_2026.md`](docs/Demo_16-17_Nov_2026.md).

---

## 1. What is inside

| Folder / file | What it is | Version |
|---|---|---|
| `VictimTag_ESP32S3/VictimTag_ESP32S3.ino` | Victim tag firmware: radar + CO₂ + IMU fusion (LPI), Wi-Fi FTM localization, ESP-NOW reports | **v1.3** |
| `VictimTag_ESP32S3/README.md` | Full tag guide: wiring, settings, tests T1–T13, calibration, troubleshooting | v1.3 |
| `VictimTag_ESP32S3/LPI_Simulator.html` | Offline simulator: 20 scenarios second by second | v1.3 rules |
| `VictimTag_ESP32S3/LPI_Cheat_Sheet.pdf` | One-page summary for the judges | v1.3 rules |
| `FTM_Anchor_ESP32C3/FTM_Anchor_ESP32C3.ino` | Anchor firmware, the same file on all 4 ESP32-C3 boards | **v1.0.1** |
| `BaseStation/VictimMap.html` | Live map and alarm for the laptop (Chrome/Edge, Web Serial) | latest |
| `LocTest_ESP32S3/` | Localization-only sketch: calibrate and test the anchors without the sensors | v1.0 |
| `MPU6050_ESP32S3/` | The IMU module, validated on its own (its engine is inside the tag, unchanged) | v2.1 |
| `simulation/` | PC test suites that run the firmware's logic with simulated sensors | |
| `FinalReview/` | 12-slide internal review deck and the four A3 posters (editable PPTX + print PDF) | |
| `FinalReview/Final_Review_Dec2026.pptx` | The 40-slide final review deck (simulation slides + live dashboard photo) | Dec 2026 |
| `FinalReview/assets/System_Flowchart_corrected.png` | Corrected system flowchart (source in `FinalReview/flowchart/`) | Dec 2026 |
| `README.md` | Project overview | |

No external Arduino libraries are needed: everything uses the ESP32 board package only.

---

## 2. What changed since the 16–17 November review

| Date | Change |
|---|---|
| 21 Nov | **Tag v1.2:** 2–3 point calibration per anchor (`k`, `k list`, `k clear <n>`), tag antenna height `th`, Wi-Fi channel `ch` (both saved) |
| 21 Nov | **LocTest_ESP32S3:** localization-only sketch (same position engine as the tag, checked by the tests) |
| 21 Nov | **Map:** "Check accuracy" panel (true spot, live error, per-anchor check); LocTest boards shown as position tests |
| 26 Nov | **Map:** tag-only mode (plug the tag itself into USB to see LPI and sensors without anchors) |
| 26 Nov | **Map:** victim-alert alarm: red banner, buzzer (Silence / Sound buttons), screen glow, pulsing rings |
| 27 Nov | **Anchor v1.0.1:** larger USB send buffer, so the map receives whole report lines (fixes missed updates) |
| 27 Nov | **Map:** warning when report lines arrive cut short (old anchor firmware) |
| 27–28 Nov | **A3 posters:** colour, black-and-white, LifeTrace portrait and LifeTrace landscape (with the working-model photos) |
| 28 Nov | **Tag v1.3:** fixes for false alerts seen in a crowded room: the IMU +20 needs **two tap groups within 30 s** (none within 10 s after vibration); a breath puff is a **60 ppm** jump (or 30 ppm with a humidity jump); a CO₂ rise is held while the radar sees people moving near the tag |
| Dec | **Presentation:** corrected system flowchart (ESP-NOW, hold-off, 4 anchors), simulation slides added, live dashboard photo on the IoT slide |

---

## 3. Hardware and power

| Unit | Parts |
|---|---|
| Victim tag | ESP32-S3-WROOM-1 N16R8, HLK-LD2410C radar, SCD40 CO₂ sensor, MPU6050 (GY-521), breadboard + jumper wires, **10,000 mAh USB power bank** |
| Anchors | 4 × ESP32-C3 SuperMini; **A1 on the laptop's USB** (power + data), A2–A4 on power banks or chargers |
| Base station | Laptop with Chrome or Edge |

### Tag wiring (power off while wiring)

| Module | Pin | ESP32-S3 |
|---|---|---|
| LD2410C radar | VCC / GND | **5 V** / GND |
| | TX / RX | **GPIO 18** / **GPIO 17** |
| SCD40 | VDD / GND | **3V3** (not 5 V) / GND |
| | SDA / SCL | GPIO 8 / GPIO 9 |
| MPU6050 | VCC / GND | 3V3 / GND |
| | SDA / SCL | GPIO 8 / GPIO 9 (shared bus) |
| | AD0 | GND (address 0x68) |

---

## 4. Arduino IDE settings

Install **Arduino IDE 2** and, in the Boards Manager, **esp32 by Espressif Systems**
(URL: `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`).
Each sketch must sit in a folder of the same name, with **no other `.ino` files** in it.

| Setting | Tag / LocTest (ESP32-S3) | Anchor (ESP32-C3) |
|---|---|---|
| Board | ESP32S3 Dev Module | ESP32C3 Dev Module |
| Flash size | 16MB (128Mb) | 4MB |
| PSRAM | OPI PSRAM | — |
| USB CDC On Boot | Enabled for the board's USB socket, Disabled for the COM/UART socket | Enabled |
| Serial Monitor | 115200 baud, "Newline" | 115200 baud, "Newline" |

If an upload does not start: hold **BOOT**, tap **RST**, release **BOOT**, upload again, then press **RST**.
If the build stops with `undefined reference to '__wrap_esp_panic_handler'`: close the IDE, delete the
`cores` and `sketches` folders in `%LOCALAPPDATA%\arduino`, reopen and build again (stale build cache).

---

## 5. Step by step

1. **Flash the 4 anchors** with `FTM_Anchor_ESP32C3.ino` (v1.0.1). In each one's Serial Monitor type
   `id <n>`, `pos <x> <y> <height>` and `ch 1`, then `show`. Example for a 6 × 5 m area:
   A1 `pos 0 0 1.2`, A2 `pos 6 0 1.2`, A3 `pos 6 5 1.2`, A4 `pos 0 5 1.2`.
2. **Place the anchors** at the corners, 1–1.5 m high, in clear view of the area.
3. **Flash the tag** with `VictimTag_ESP32S3.ino`. Press RST and keep it still for about 3 s.
   The banner must say **`ESP32-S3 Fusion Node v1.3`**.
4. **Wait for `TAG ARMED`** (60 s hold-off after it is put down) or type `a` on the bench.
5. **Tell the tag its height:** `th 0.2` on the floor, `th 0.8` on a table. `l` shows each anchor's range.
6. **Calibrate every anchor at 2–3 distances:** tag still, in clear view, at a tape-measured straight-line
   distance, then `k 1 1.50`, `k 1 3.00`, `k 1 5.00`; repeat for anchors 2–4; check with `k list`.
   (You can also do this with `LocTest_ESP32S3` on the same board: the calibration is shared.)
7. **Check the accuracy:** on the map's *Check accuracy* panel enter a tape-measured spot, or type `13 <x> <y>`.
8. **Open the map:** close the Serial Monitor, plug **anchor A1** into the laptop, open `BaseStation/VictimMap.html`
   in Chrome/Edge, **Connect anchor**, pick its port, and click the page once so the buzzer may sound.
   Without anchors, plug the tag itself in instead (LPI and sensors, no position).

### Demonstration sequence (v1.3)

| Step | Action | Expected LPI |
|---|---|---|
| 1 | Empty area, tag armed | 0 |
| 2 | Volunteer sits still 1–2 m in front of the radar (10 s) | 40 (radar presence) |
| 3 | Volunteer breathes **steadily** into the enclosure around the tag for 1–2 min (one strong puff is rejected) | 65 (+25 CO₂ rise) |
| 4 | Volunteer taps 3 times, **pauses 3–5 s, taps 3 times again** | 85 → **VICTIM ALERT** (banner + buzzer) |
| 5 | Volunteer leaves | alert clears after 30 s below 60 |

**Set-up tips for a crowded room:** tag on a soft pad, not on the laptop's table; radar facing into a box
or away from the audience; nobody breathing on the sensor; re-arm (lift and put down) once the area is clear.

### Tag commands (v1.3)

`h` test menu · `1`–`13` validation tests · `s` summary · `x` abort · `a` arm now · `g` radar gate view ·
`l` per-anchor ranges · `k <n> <m>` add a calibration point · `k list` · `k clear [n]` ·
`th <m>` tag antenna height · `ch <n>` Wi-Fi channel · `c` recalibrate IMU · `r` re-configure radar

---

## 6. Verification (29 Dec 2026, this code)

- Tests: **71/71** tag (radar, CO₂, fusion, v1.3 rules), **38/38** localization, **96/96** IMU;
  **20/20** demonstration scenarios; identity checks (IMU engine, radio packet, LocTest engine) pass.
- Builds with "esp32 by Espressif Systems" 3.3.11, 0 errors and 0 warnings: tag 77 %, anchor 74 %,
  LocTest 68 %, MPU6050 module 28 % of program space. The tag was also checked on 3.3.12 and 4.0.0.

---

## 7. Presentation files: still to correct

`FinalReview/Final_Review_Dec2026.pptx` is the latest deck from the December review (40 slides). Checked on
29 Dec, these lines still need the corrections noted during that review:

| Slide | Still says | Change to |
|---|---|---|
| 9, 10, 11, 13, 14, 15, 17 | "three" / "3" ESP32-C3 anchors | four / 4 |
| 10 | "Live dashboard: LPI, map, **trends**, alerts" | LPI, map, sensor breakdown, alerts |
| 12 | a stray "." at the start of the LoRa sentence | remove it |
| 13 | "phone hotspot" in the Communication & IoT row | ESP-NOW → anchor A1 → USB |
| 23 | "heart-rate input"; "one sign gives at most 45, two give 65" | breathing input; one sign ≤ 40, two signs 45–65 |
| 24 | "The same formula runs on the tag in firmware." | The tag uses the same principle with a least-squares solver. |
| 36 | big number "₹5.5k" next to "₹4,500 per tag" | ₹4.5k (and use one price on the deck and the poster, which says ₹5,150) |
| 39 | reference [17] Mosquitto / Node-RED (not used) | ESP-NOW (Espressif docs) and Web Serial API references |
