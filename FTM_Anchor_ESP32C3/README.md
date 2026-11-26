# FTM Anchor — ESP32-C3 (v1.1)

**Project:** Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses
**Module:** the fixed anchors of the localization system. The VictimTag (`VictimTag_ESP32S3`) measures its distance to each anchor with Wi-Fi FTM and works out where it is. Any anchor on USB also passes the tag's reports to the laptop map.
**Firmware:** `FTM_Anchor_ESP32C3.ino`, the same file on every anchor, no external libraries

---

## 1. What an anchor does

- **FTM responder.** It runs a Wi-Fi access point with the 802.11mc Fine Timing Measurement responder switched on. The tag times Wi-Fi frames to and from it without joining the network.
- **Says where it is.** It puts its number and position in its Wi-Fi name: `VTA<n>_<x>_<y>_<height>` in centimetres, e.g. `VTA2_600_0_120` = anchor 2 at x 6.00 m, y 0.00 m, 1.20 m high. The tag reads the positions from the names, so nothing has to be typed into the tag.
- **Base station.** It receives the tag's ESP-NOW packet (every 2 s) and prints it as one readable line and one JSON line. With the anchor plugged into a laptop, `BaseStation/VictimMap.html` turns these lines into the live map.

## 2. Hardware

- ESP32-C3 SuperMini (any ESP32-C3, -S2 or -S3 board works; the original ESP32 has no FTM and the sketch stops with an error)
- USB-C cable for power and set-up. A phone power bank is enough in the field
- No wiring needed. The blue LED on GPIO 8 shows the status
- Optional: a buzzer that beeps on a victim alert (below)

### Buzzer (optional, new in v1.1)

Any anchor can sound a buzzer while a tag reports a **VICTIM ALERT**: three beeps every 1.5 s, the same rhythm as the map. Fit it to the base anchor beside the laptop, where the team stands. An anchor without a buzzer works exactly as before.

| Buzzer | Wiring to the SuperMini |
|---|---|
| **3-pin active buzzer module** (easiest) | VCC → **3.3**, GND → **G**, I/O (or S) → **10** |
| **Bare 5 V active buzzer + NPN transistor** (louder) | buzzer + → **5V**; buzzer − → transistor collector; emitter → **G**; GPIO **10** → 1 kΩ → base (S8050, BC547 or 2N2222: check its pin order) |

- Use an **active** buzzer: it beeps by itself on DC (sealed back). A passive one (open back, green board visible) only clicks: set `BUZZER_TONE_HZ = 2700` at the top of the sketch.
- Power the 3-pin module from **3.3**, not 5V: "low level trigger" modules powered at 5 V never switch off from a 3.3 V pin.
- If the buzzer sounds **all the time** and goes quiet on a beep, the module is low-level triggered: set `BUZZER_ACTIVE_LOW = true` and upload again.
- The **BOOT button** silences the current alert; a new alert sounds again. The LED keeps flickering while the alert lasts.

| Command | What it does |
|---|---|
| `buzz test` | three beeps now: checks the wiring |
| `buzz off` / `buzz on` | turn this anchor's buzzer off or on (saved; on by default) |
| `buzz` | show whether it is on |

## 3. Arduino IDE setup

| Setting | Value |
|---|---|
| Board | **ESP32C3 Dev Module** (ESP32 core 2.0.x or 3.x) |
| USB CDC On Boot | **Enabled** (the SuperMini's USB socket is the chip's own USB) |
| Flash Size | 4MB |
| Serial Monitor | **115200 baud**, "Newline" |

If the upload does not start: hold **BOOT**, tap **RESET**, release **BOOT**, upload again, then press **RESET**.

## 4. Set up each anchor (once, kept in flash)

Open the Serial Monitor and type:

| Command | Meaning |
|---|---|
| `id 1` | anchor number 1–9, **different on every anchor** |
| `pos 0 0 1.2` | x, y and antenna height in metres, measured with a tape from one corner of the area |
| `ch 1` | Wi-Fi channel (default 1). It must be the same on every anchor and on the tag (type `ch <n>` on the tag too) |
| `show` | print the settings |
| `buzz on` / `buzz off` / `buzz test` | buzzer on a victim alert (see section 2) |

The anchor saves each setting and restarts under its new Wi-Fi name. A board that has no number yet advertises `VTA0_...`, which the tag ignores.

Example for a 6 × 5 m area:

| Anchor | Command | Place |
|---|---|---|
| 1 | `id 1`, `pos 0 0 1.2` | corner at the origin |
| 2 | `id 2`, `pos 6 0 1.2` | along x |
| 3 | `id 3`, `pos 6 5 1.2` | opposite corner |
| 4 | `id 4`, `pos 0 5 1.2` | along y |

**Placement:** around the area, ideally at the corners; antenna 1–1.5 m above the floor; line of sight to where the tag will be; not all on one wall. Mount all four the same way (antenna end up, chip side facing the area) and keep them there: calibration belongs to the mounting. Then calibrate each anchor from the tag with `k` at 2–3 distances (VictimTag README, section 10). To test the anchors before the tag's sensors are ready, use `LocTest_ESP32S3`: the tag's localization alone, on a board with no sensors.

## 5. LED (GPIO 8)

| LED | Meaning |
|---|---|
| fast blink | no anchor number yet: type `id` and `pos` |
| short blink every 2 s | running |
| a flash | a tag packet arrived |
| rapid flicker | a tag reports a **VICTIM ALERT** |

## 6. What it prints

```
[TAG] TAG-01 #812 | ARMED | LPI 85 | *** VICTIM ALERT *** | x 3.81 m, y 2.12 m (+/- 0.4 m, 4 anchors) | link -54 dBm
{"type":"tag","via":1,"rssi":-54,"node":"TAG-01","seq":812,"state":"ARMED","lpi":85,"alert":true,...,"x":3.81,"y":2.12,"err":0.40,"used":4,"anchors":[{"id":1,"x":0.00,"y":0.00,"z":1.20,"r":4.29,...}]}
{"type":"anchor","id":1,"x":0.00,"y":0.00,"z":1.20,"channel":1,"ssid":"VTA1_0_0_120",...}
{"type":"tag_lost","via":1,"node":"TAG-01","age_s":10}
```

| Line | When |
|---|---|
| `{"type":"tag",...}` | every tag packet: state, LPI and its components, alert, sensor flags, position and ±, and each anchor's floor range, signal and whether it was used or left out |
| `{"type":"anchor",...}` | every 5 s: this anchor's settings and how many tags it hears |
| `{"type":"tag_lost",...}` | a tag not heard for 10 s |

## 7. Live map

1. Plug any anchor into the laptop.
2. Close the Arduino Serial Monitor; only one program can use the port.
3. Open `BaseStation/VictimMap.html` in **Chrome or Edge**. It works offline.
4. Press **Connect anchor** and pick the anchor's port.

The page opens with demo data, so it can be shown without hardware. Connecting replaces the demo with the real tags. The anchor may restart when the page connects; that is normal.

**Victim alert alarm:** when a tag raises a VICTIM ALERT, the page sounds a buzzer (three beeps every 1.5 s), shows a red banner with the tag, its position and LPI, glows red at the edges, flashes the browser tab title and pulses rings around the tag on the map. *Silence buzzer* stops the sound for the current alert (a new alert sounds again); *Sound on/off* turns the buzzer off altogether. Browsers only allow sound after one click on the page: pressing **Connect anchor** counts. Turn the laptop's volume up before the demo; switching *Sound* off and on again plays one test beep.

## 8. Troubleshooting

| Symptom | Action |
|---|---|
| The tag says `no anchors found` | Anchor powered and set up (`show`)? Same channel as the tag (type `ch` on the tag to see it)? |
| The tag finds the anchor but it shows "no answer" | Too far or blocked. SuperMini antennas are weak: keep anchors within about 10–15 m in line of sight |
| `[FAULT] Wi-Fi access point did not start` | Wrong board selected (choose ESP32C3 Dev Module), then restart |
| No `[TAG]` lines | The tag must be running v1.1 or later (or `LocTest_ESP32S3`) with `LOC_ENABLED = true`, on the same channel |
| The map cannot open the port | Close the Serial Monitor; use Chrome or Edge on a computer |

The transmit power is set to 8.5 dBm (`ANCHOR_TX_POWER`). Many SuperMini boards have a poorly tuned antenna and lose Wi-Fi at full power. If yours is stable at a higher setting, raise it for more range.
