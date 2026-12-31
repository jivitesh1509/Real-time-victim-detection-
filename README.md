# Real-Time Victim Detection: Multi-Modal Sensor Fusion and Wi-Fi FTM Localization

Final-year project (BEE786, Major Project Phase II), Department of Electrical and Electronics Engineering,
The Oxford College of Engineering, Bengaluru (VTU).

**Team:** Ananya B K · Benny Hinn · L Jivitesh · Mohammed Zenin P
**Guide:** Dr. Nisha C. Rani, Associate Professor, Dept. of EEE

**See it working:** demo video, photos and an interactive walkthrough on L Jivitesh's portfolio,
[jivitesh1509.github.io](https://jivitesh1509.github.io).

A low-cost tag is placed in a void in the rubble. It fuses three independent signs of life (24 GHz radar
presence, a rise in exhaled CO₂, and the victim's tapping) into a **Life Probability Index (LPI, 0–100)**,
finds its own position by **Wi-Fi FTM** ranging to four anchors (no GPS, no extra ranging chip), and
reports every 2 s to a live map on the rescuers' laptop, which raises a **VICTIM ALERT** with a buzzer.

**New here? Read [`START_HERE.md`](START_HERE.md)**: hardware, wiring, Arduino settings, step-by-step
set-up, the demonstration sequence and all commands.

---

## How it works

```
 LD2410C radar ─UART─┐                                   Wi-Fi FTM ranging
 SCD40 CO₂ ──── I²C ─┼─► ESP32-S3 tag (LPI + position) ◄──────────────────► 4 × ESP32-C3 anchors
 MPU6050 IMU ── I²C ─┘        │                                               (A1–A4)
                              └── ESP-NOW packet every 2 s ──► anchor A1 ──USB──► laptop: VictimMap.html
```

| Sign of life | Sensor | Rule in the firmware | LPI points |
|---|---|---|---|
| Presence | HLK-LD2410C radar | stable target within 3 m for 10 s; passers-by rejected | +40 |
| Breathing rhythm (experimental) | HLK-LD2410C radar | regular rhythm of 8–40 breaths/min | +15 |
| Exhaled CO₂ | SCD40 | rise ≥ 15 ppm/min for 60 s and +30 ppm; breath puffs rejected | +25 |
| Tapping or body movement | MPU6050 IMU | two groups of 3+ sharp knocks within 30 s, or slow body movement | +20 |

**VICTIM ALERT** when the LPI stays at 75 or more for 3 s; it holds while the LPI is 60 or more and clears
after 30 s below 60. The radar alone reaches at most 55, so an alert always needs the radar plus two more signs.

## Repository layout

| Folder | Contents | Version |
|---|---|---|
| [`VictimTag_ESP32S3/`](VictimTag_ESP32S3) | Victim tag firmware (ESP32-S3), README, LPI simulator, judges' cheat sheet | **v1.3** |
| [`FTM_Anchor_ESP32C3/`](FTM_Anchor_ESP32C3) | Anchor firmware (ESP32-C3), the same file on every anchor | **v1.0.1** |
| [`BaseStation/`](BaseStation) | `VictimMap.html`: live map and alarm in Chrome/Edge (Web Serial) | latest |
| [`LocTest_ESP32S3/`](LocTest_ESP32S3) | Localization-only sketch for calibrating and testing the anchors | v1.0 |
| [`MPU6050_ESP32S3/`](MPU6050_ESP32S3) | The IMU module, validated on its own (its engine runs inside the tag) | v2.1 |
| [`simulation/`](simulation) | PC test suites that run the firmware's logic with simulated sensors | |
| [`FinalReview/`](FinalReview) | Review decks (12-slide and the 40-slide December deck), four A3 posters, flowchart | |
| [`docs/`](docs) | The version demonstrated at the 16–17 November review | |

No external Arduino libraries are needed; everything uses the "esp32 by Espressif Systems" board package.

## Testing

```
cd simulation
sh run_tests.sh        # MPU6050 IMU engine: 96 checks
sh run_tag_tests.sh    # tag: 71 checks (radar, CO₂, fusion) + localization: 38 checks
sh build_demo.sh       # 20 demonstration scenarios; rebuilds VictimTag_ESP32S3/LPI_Simulator.html
```

The hardware acceptance tests T1–T13 are run from the tag's Serial Monitor (type `h`); see the tag README.
