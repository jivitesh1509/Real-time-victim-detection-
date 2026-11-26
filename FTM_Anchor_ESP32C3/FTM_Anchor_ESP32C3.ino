/*
 * ===========================================================================
 *  Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for
 *  High-Precision Real-Time Victim Detection in Structural Collapses
 *  Department of EEE, The Oxford College of Engineering, Bengaluru (VTU)
 * ---------------------------------------------------------------------------
 *  Module     : Wi-Fi FTM anchor for the VictimTag (localization, Phase 3)
 *  Version    : 1.1 (buzzer on a victim alert)
 *  Controller : ESP32-C3 SuperMini (any ESP32-C3 / S2 / S3 board works)
 *  IDE setup  : Board "ESP32C3 Dev Module", USB CDC On Boot "Enabled",
 *               Flash Size "4MB", Core Debug Level "None"
 *  Libraries  : none (ESP32 Arduino core only: WiFi, ESP-NOW, Preferences)
 * ---------------------------------------------------------------------------
 *  What it does
 *    - Runs a Wi-Fi access point with the FTM responder switched on. The tag
 *      measures its distance to it with Wi-Fi FTM (IEEE 802.11mc round-trip
 *      time) without joining the network.
 *    - Advertises its number and position in its Wi-Fi name:
 *      VTA<n>_<x>_<y>_<height>, in centimetres, e.g. VTA2_450_0_120.
 *      The tag reads the positions from there: nothing to edit in the tag.
 *    - Receives the tag's ESP-NOW packets (LPI, alert, position) and prints
 *      each one as a JSON line. Plug any anchor into the laptop and open
 *      VictimMap.html to see the live map.
 *
 *  Setup (once per board, saved in flash), in the Serial Monitor at 115200:
 *    id 1                 anchor number 1-9, different on every anchor
 *    pos 0 0 1.2          x, y and antenna height in metres
 *    ch 1                 Wi-Fi channel (must match LOC_CHANNEL in the tag)
 *    show                 print the settings
 *    buzz on | off | test buzzer on a victim alert (saved) / three test beeps
 *
 *  LED (GPIO 8): fast blink = not set up; short blink every 2 s = running;
 *  flash = tag packet received; rapid blink = a tag reports a VICTIM ALERT.
 *
 *  Buzzer (optional, any anchor): an active buzzer module on GPIO 10
 *  (VCC -> 3.3, GND -> G, I/O -> 10) beeps three times every 1.5 s while a
 *  tag reports a VICTIM ALERT. The BOOT button silences the current alert;
 *  a new alert sounds again. Without a buzzer nothing changes.
 * ===========================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <stdio.h>
#include <string.h>
#include "esp_now.h"
#include "esp_wifi.h"

#if defined(CONFIG_IDF_TARGET_ESP32)
#error "The original ESP32 has no Wi-Fi FTM. Use an ESP32-C3 (or ESP32-S2 / S3) and select its board."
#endif

// =========================== USER CONFIGURATION ===========================
static const char *const ANCHOR_SSID_PREFIX = "VTA";            // = LOC_SSID_PREFIX in the tag
static const char *const ANCHOR_PASSWORD    = "victimtag-ftm";  // nobody needs to join: FTM works without
static const uint8_t  DEFAULT_CHANNEL       = 1;                // = LOC_CHANNEL in the tag
static const wifi_power_t ANCHOR_TX_POWER   = WIFI_POWER_8_5dBm; // SuperMini antenna fix; raise if your boards allow
static const int      LED_PIN               = 8;                // SuperMini blue LED
static const bool     LED_ACTIVE_LOW        = true;
static const uint32_t HEARTBEAT_MS          = 5000UL;           // {"type":"anchor"} status line
static const uint32_t TAG_TIMEOUT_MS        = 10000UL;          // tag not heard this long -> "tag_lost" line
static const uint32_t SERIAL_BAUD           = 115200;
static const int      BUZZER_PIN            = 10;               // buzzer signal (a free GPIO: not 2, 8 or 9)
static const bool     BUZZER_ACTIVE_LOW     = false;            // true for a "low level trigger" buzzer module
static const uint16_t BUZZER_TONE_HZ        = 0;                // 0 = active buzzer (beeps by itself); 2700 for a passive one
static const int      SILENCE_BUTTON_PIN    = 9;                // the SuperMini's BOOT button silences the buzzer
// ======================== END OF USER CONFIGURATION ========================

static const uint8_t LOC_MAX_ANCHORS = 6;      // = the tag's

// ---- RADIO PACKET (the tag sends it by ESP-NOW; VictimTag_ESP32S3 has the same copy) ----
static const uint8_t RADIO_VERSION = 1;

enum LocState : uint8_t {
  LOC_OFF,                           // disabled in the configuration
  LOC_NO_ANCHORS,                    // no anchor found on the channel
  LOC_SEARCHING,                     // fewer than 3 anchors answering
  LOC_FIX,                           // position known
  LOC_POOR_GEOMETRY,                 // position known, anchors badly placed for it
  LOC_WIFI_FAIL                      // Wi-Fi or ESP-NOW did not start
};

static const uint16_t RP_ALERT      = 0x0001;
static const uint16_t RP_LATCHED    = 0x0002;   // alert kept through a fall
static const uint16_t RP_RADAR_OK   = 0x0004;
static const uint16_t RP_PRESENCE   = 0x0008;
static const uint16_t RP_BREATHING  = 0x0010;
static const uint16_t RP_CO2_OK     = 0x0020;
static const uint16_t RP_CO2_RISE   = 0x0040;
static const uint16_t RP_IMU_OK     = 0x0080;
static const uint16_t RP_IMU_MOVE   = 0x0100;
static const uint16_t RP_VIBRATION  = 0x0200;
static const uint16_t RP_SHIFT      = 0x0400;
static const uint16_t RP_COLLAPSE   = 0x0800;

static const uint8_t RA_FRESH   = 0x01;          // ranged recently
static const uint8_t RA_USED    = 0x02;          // in the position fix
static const uint8_t RA_OUTLIER = 0x04;          // left out: blocked path

struct __attribute__((packed)) RadioAnchor {
  uint8_t  id;
  int16_t  xCm, yCm, zCm;
  uint16_t rangeCm;                  // filtered range along the floor, 0 = none
  int8_t   rssi;                     // dBm, 0 = unknown
  uint8_t  flags;                    // RA_*
};

struct __attribute__((packed)) TagRadioPacket {
  char     magic[2];                 // "VT"
  uint8_t  version, size;            // RADIO_VERSION, sizeof(TagRadioPacket)
  char     node[8];                  // tag name, zero padded
  uint16_t seq;
  uint32_t uptimeS;
  uint8_t  state, lpi, components;   // TagState, 0-100, LPI_BIT_* mask
  uint8_t  locState;                 // LocState
  uint16_t flags;                    // RP_*
  uint16_t targetCm;                 // radar distance to the person, 0 = none
  uint16_t breathBpm10;              // breaths/min x 10, 0 = none
  uint16_t co2Ppm;
  int16_t  tempC10;
  uint8_t  rhPct, co2Band;
  int16_t  xCm, yCm;                 // tag position
  uint16_t errCm;                    // +/- accuracy
  uint8_t  used, anchorCount;
  RadioAnchor anchors[LOC_MAX_ANCHORS];
};
// ---- END RADIO PACKET ----

static_assert(sizeof(TagRadioPacket) == 42 + 11 * LOC_MAX_ANCHORS, "radio packet layout");

struct AnchorConfig {
  uint8_t id;                        // 0 = not set up
  int16_t xCm, yCm, zCm;
  uint8_t channel;
  uint8_t buzzer;                    // 1 = sound the buzzer on a victim alert
};

struct RxItem {
  TagRadioPacket pkt;
  int8_t         rssi;               // 0 = unknown (older cores)
  uint8_t        mac[6];
};

struct TagSeen {
  char     node[9];
  uint32_t lastMs;
  bool     alert, lostReported;
  bool     silenced;                 // its current alert was silenced with the BOOT button
};

static AnchorConfig  g_cfg = {0, 0, 0, 120, DEFAULT_CHANNEL, 1};
static char          g_ssid[33];
static QueueHandle_t g_rx = nullptr;
static TagSeen       g_tags[4];
static uint32_t      g_packets = 0, g_badPackets = 0;
static uint32_t      g_lastHeartbeatMs = 0, g_flashUntilMs = 0;
static char          g_cmdBuf[40];
static uint8_t       g_cmdLen = 0;
static uint32_t      g_cmdLastMs = 0;
static bool          g_cmdEol = false;

// ================= ESP-NOW RECEIVE (Wi-Fi task: copy and queue only) =================
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onRadio(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *mac = info->src_addr;
  const int8_t rssi = info->rx_ctrl != nullptr ? (int8_t)info->rx_ctrl->rssi : 0;
#else
static void onRadio(const uint8_t *mac, const uint8_t *data, int len) {
  const int8_t rssi = 0;
#endif
  if (len != (int)sizeof(TagRadioPacket) || data[0] != 'V' || data[1] != 'T') {
    g_badPackets++;
    return;
  }
  RxItem item;
  memcpy(&item.pkt, data, sizeof(TagRadioPacket));
  item.rssi = rssi;
  memcpy(item.mac, mac, 6);
  xQueueSend(g_rx, &item, 0);
}

// ================= SETTINGS =================
static void loadConfig() {
  Preferences p;
  p.begin("vtag-anchor", true);
  g_cfg.id = p.getUChar("id", 0);
  g_cfg.xCm = p.getShort("x", 0);
  g_cfg.yCm = p.getShort("y", 0);
  g_cfg.zCm = p.getShort("z", 120);
  g_cfg.channel = p.getUChar("ch", DEFAULT_CHANNEL);
  g_cfg.buzzer = p.getUChar("bz", 1) ? 1 : 0;
  p.end();
  if (g_cfg.id > 9) g_cfg.id = 0;
  if (g_cfg.channel < 1 || g_cfg.channel > 13) g_cfg.channel = DEFAULT_CHANNEL;
}

static void saveConfig() {
  Preferences p;
  p.begin("vtag-anchor", false);
  p.putUChar("id", g_cfg.id);
  p.putShort("x", g_cfg.xCm);
  p.putShort("y", g_cfg.yCm);
  p.putShort("z", g_cfg.zCm);
  p.putUChar("ch", g_cfg.channel);
  p.putUChar("bz", g_cfg.buzzer);
  p.end();
}

static void printConfig() {
  Serial.println("================================================================");
  if (g_cfg.id == 0) {
    Serial.println("[ANCHOR] NOT SET UP - the tag ignores this anchor until it has a number:");
    Serial.println("         type 'id <1-9>' and 'pos <x> <y> <height>' in metres, e.g. 'id 1' then 'pos 0 0 1.2'");
  } else {
    Serial.printf("[ANCHOR] A%u at x %.2f m, y %.2f m, antenna height %.2f m\n", (unsigned)g_cfg.id, g_cfg.xCm / 100.0f,
                  g_cfg.yCm / 100.0f, g_cfg.zCm / 100.0f);
  }
  Serial.printf("[ANCHOR] Wi-Fi \"%s\" on channel %u, FTM responder ON, MAC %s\n", g_ssid, (unsigned)g_cfg.channel,
                WiFi.softAPmacAddress().c_str());
  Serial.println("[ANCHOR] Tag packets are printed as JSON lines (open VictimMap.html with this board on USB)");
  Serial.printf("[ANCHOR] Buzzer on GPIO %d: %s on a victim alert (BOOT button silences it)\n", BUZZER_PIN,
                g_cfg.buzzer ? "ON, beeps" : "OFF, silent");
  Serial.println("[ANCHOR] Commands: id <1-9> | pos <x> <y> <height> | ch <1-13> | buzz on|off|test | show | h");
  Serial.println("================================================================");
}

// ================= OUTPUT =================
static const char *stateName(uint8_t s) {
  static const char *names[] = {"STARTING", "PLACING", "HOLD-OFF", "SETTLING", "ARMED"};
  return s < 5 ? names[s] : "?";
}

static const char *locName(uint8_t s) {
  static const char *names[] = {"off", "no_anchors", "searching", "fix", "poor_geometry", "wifi_fail"};
  return s < 6 ? names[s] : "?";
}

static const char *jb(bool v) { return v ? "true" : "false"; }

static void nodeName(const TagRadioPacket &p, char *out) {
  for (uint8_t i = 0; i < 8; i++) {
    const char c = p.node[i];
    out[i] = (c >= 32 && c < 127 && c != '"' && c != '\\') ? c : (c == 0 ? 0 : '_');
    if (c == 0) break;
  }
  out[8] = 0;
}

static void printTag(const RxItem &it) {
  const TagRadioPacket &p = it.pkt;
  char node[9];
  nodeName(p, node);
  const bool alert = p.flags & RP_ALERT;
  // one readable line ...
  Serial.printf("[TAG] %s #%u | %s | LPI %u%s", node, (unsigned)p.seq, stateName(p.state), (unsigned)p.lpi,
                alert ? " | *** VICTIM ALERT ***" : "");
  if (p.locState == LOC_FIX || p.locState == LOC_POOR_GEOMETRY) {
    Serial.printf(" | x %.2f m, y %.2f m (+/- %.1f m, %u anchors)", p.xCm / 100.0f, p.yCm / 100.0f, p.errCm / 100.0f,
                  (unsigned)p.used);
  } else {
    Serial.printf(" | position: %s", locName(p.locState));
  }
  if (it.rssi != 0) Serial.printf(" | link %d dBm", (int)it.rssi);
  Serial.println();
  // ... and one JSON line for the map
  Serial.printf("{\"type\":\"tag\",\"via\":%u,\"rssi\":%d,\"node\":\"%s\",\"seq\":%u,\"uptime_s\":%lu,\"state\":\"%s\","
                "\"lpi\":%u,\"components\":%u,\"alert\":%s,\"latched\":%s,\"radar_ok\":%s,\"presence\":%s,"
                "\"breathing\":%s,\"target_m\":%.2f,\"bpm\":%.1f,\"co2_ok\":%s,\"co2_rise\":%s,\"co2_ppm\":%u,"
                "\"temp_c\":%.1f,\"rh\":%u,\"imu_ok\":%s,\"imu_move\":%s,\"vibration\":%s,\"shift\":%s,"
                "\"collapse\":%s,\"loc\":\"%s\",\"x\":%.2f,\"y\":%.2f,\"err\":%.2f,\"used\":%u,\"anchors\":[",
                (unsigned)g_cfg.id, (int)it.rssi, node, (unsigned)p.seq, (unsigned long)p.uptimeS, stateName(p.state),
                (unsigned)p.lpi, (unsigned)p.components, jb(alert), jb(p.flags & RP_LATCHED),
                jb(p.flags & RP_RADAR_OK), jb(p.flags & RP_PRESENCE), jb(p.flags & RP_BREATHING),
                p.targetCm / 100.0f, p.breathBpm10 / 10.0f, jb(p.flags & RP_CO2_OK), jb(p.flags & RP_CO2_RISE),
                (unsigned)p.co2Ppm, p.tempC10 / 10.0f, (unsigned)p.rhPct, jb(p.flags & RP_IMU_OK),
                jb(p.flags & RP_IMU_MOVE), jb(p.flags & RP_VIBRATION), jb(p.flags & RP_SHIFT),
                jb(p.flags & RP_COLLAPSE), locName(p.locState), p.xCm / 100.0f, p.yCm / 100.0f, p.errCm / 100.0f,
                (unsigned)p.used);
  const uint8_t n = p.anchorCount <= LOC_MAX_ANCHORS ? p.anchorCount : LOC_MAX_ANCHORS;
  for (uint8_t i = 0; i < n; i++) {
    const RadioAnchor &a = p.anchors[i];
    Serial.printf("%s{\"id\":%u,\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"r\":%.2f,\"rssi\":%d,\"fresh\":%s,\"used\":%s,"
                  "\"outlier\":%s}", i ? "," : "", (unsigned)a.id, a.xCm / 100.0f, a.yCm / 100.0f, a.zCm / 100.0f,
                  a.rangeCm / 100.0f, (int)a.rssi, jb(a.flags & RA_FRESH), jb(a.flags & RA_USED),
                  jb(a.flags & RA_OUTLIER));
  }
  Serial.println("]}");
}

static void rememberTag(const RxItem &it, uint32_t now) {
  char node[9];
  nodeName(it.pkt, node);
  int slot = -1, oldest = 0;
  for (int i = 0; i < 4; i++) {
    if (strcmp(g_tags[i].node, node) == 0) slot = i;
    if (g_tags[i].lastMs < g_tags[oldest].lastMs) oldest = i;
  }
  if (slot < 0) {
    slot = oldest;
    strcpy(g_tags[slot].node, node);
    g_tags[slot].silenced = false;
  }
  const bool alert = it.pkt.flags & RP_ALERT;
  if (!alert) g_tags[slot].silenced = false;      // the next alert sounds again
  g_tags[slot].lastMs = now;
  g_tags[slot].alert = alert;
  g_tags[slot].lostReported = false;
}

static void checkLostTags(uint32_t now) {
  for (int i = 0; i < 4; i++) {
    TagSeen &t = g_tags[i];
    if (t.node[0] == 0 || t.lostReported || now - t.lastMs < TAG_TIMEOUT_MS) continue;
    t.lostReported = true;
    t.alert = false;
    t.silenced = false;
    Serial.printf("[TAG] %s not heard for %lu s\n", t.node, (unsigned long)((now - t.lastMs) / 1000UL));
    Serial.printf("{\"type\":\"tag_lost\",\"via\":%u,\"node\":\"%s\",\"age_s\":%lu}\n", (unsigned)g_cfg.id, t.node,
                  (unsigned long)((now - t.lastMs) / 1000UL));
  }
}

static void heartbeat(uint32_t now) {
  uint8_t heard = 0;
  for (int i = 0; i < 4; i++) heard += (g_tags[i].node[0] && now - g_tags[i].lastMs < TAG_TIMEOUT_MS) ? 1 : 0;
  Serial.printf("{\"type\":\"anchor\",\"id\":%u,\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"channel\":%u,\"ssid\":\"%s\","
                "\"mac\":\"%s\",\"uptime_s\":%lu,\"tags\":%u,\"packets\":%lu,\"bad_packets\":%lu,\"configured\":%s}\n",
                (unsigned)g_cfg.id, g_cfg.xCm / 100.0f, g_cfg.yCm / 100.0f, g_cfg.zCm / 100.0f,
                (unsigned)g_cfg.channel, g_ssid, WiFi.softAPmacAddress().c_str(), (unsigned long)(now / 1000UL),
                (unsigned)heard, (unsigned long)g_packets, (unsigned long)g_badPackets, jb(g_cfg.id != 0));
}

// ================= LED =================
static void led(bool on) { digitalWrite(LED_PIN, (on != LED_ACTIVE_LOW) ? HIGH : LOW); }

static void updateLed(uint32_t now) {
  bool alert = false;
  for (int i = 0; i < 4; i++) alert |= g_tags[i].alert && now - g_tags[i].lastMs < TAG_TIMEOUT_MS;
  if (g_cfg.id == 0) led((now / 100UL) % 2 == 0);                 // not set up
  else if (alert) led((now / 50UL) % 2 == 0);                      // a tag reports a victim alert
  else if ((int32_t)(g_flashUntilMs - now) > 0) led(true);         // packet received
  else led(now % 2000UL < 40UL);                                   // running
}

// ================= BUZZER =================
static bool     g_buzzOn = false;      // buzzer sounding right now
static uint32_t g_testUntilMs = 0;     // 'buzz test': beep until then

static void buzzer(bool on) {
  if (on == g_buzzOn) return;
  g_buzzOn = on;
  if (BUZZER_TONE_HZ > 0) {
    if (on) tone(BUZZER_PIN, BUZZER_TONE_HZ);
    else noTone(BUZZER_PIN);
  } else {
    digitalWrite(BUZZER_PIN, (on != BUZZER_ACTIVE_LOW) ? HIGH : LOW);
  }
}

// A tag heard recently reports a VICTIM ALERT that was not silenced.
static bool alertToSound(uint32_t now) {
  for (int i = 0; i < 4; i++) {
    const TagSeen &t = g_tags[i];
    if (t.alert && !t.silenced && now - t.lastMs < TAG_TIMEOUT_MS) return true;
  }
  return false;
}

// Three 150 ms beeps every 1.5 s: the same rhythm as the map's buzzer.
static bool beepNow(uint32_t ms) {
  const uint32_t p = ms % 1500UL;
  return p < 150UL || (p >= 250UL && p < 400UL) || (p >= 500UL && p < 650UL);
}

static void updateBuzzer(uint32_t now) {
  // BOOT button: silence the alerts sounding now (debounced)
  static bool pressed = false;
  static uint32_t changedMs = 0;
  const bool down = digitalRead(SILENCE_BUTTON_PIN) == LOW;
  if (down != pressed && now - changedMs > 30UL) {
    pressed = down;
    changedMs = now;
    if (pressed) {
      bool any = (int32_t)(g_testUntilMs - now) > 0;
      g_testUntilMs = now;
      for (int i = 0; i < 4; i++) {
        if (g_tags[i].alert && !g_tags[i].silenced) {
          g_tags[i].silenced = true;
          any = true;
        }
      }
      if (any) Serial.println("[BUZZER] Silenced with the BOOT button - a new alert will sound again");
    }
  }
  static bool sounding = false;
  static uint32_t startMs = 0;
  const bool want = (int32_t)(g_testUntilMs - now) > 0 || (g_cfg.buzzer && alertToSound(now));
  if (want && !sounding) startMs = now;            // start the rhythm with a beep
  sounding = want;
  buzzer(sounding && beepNow(now - startMs));
}

// ================= COMMANDS =================
static void runCommand(const char *cmd) {
  while (*cmd == ' ') cmd++;
  if (*cmd == 0) return;
  int iv = 0;
  float x = 0, y = 0, z = 0;
  if (sscanf(cmd, "id %d", &iv) == 1) {
    if (iv < 1 || iv > 9) {
      Serial.println("[CMD] Anchor number must be 1-9");
      return;
    }
    g_cfg.id = (uint8_t)iv;
  } else if (sscanf(cmd, "pos %f %f %f", &x, &y, &z) == 3) {
    if (fabsf(x) > 300 || fabsf(y) > 300 || z < 0 || z > 30) {
      Serial.println("[CMD] Position out of range: x and y within +/-300 m, height 0-30 m");
      return;
    }
    g_cfg.xCm = (int16_t)lroundf(x * 100.0f);
    g_cfg.yCm = (int16_t)lroundf(y * 100.0f);
    g_cfg.zCm = (int16_t)lroundf(z * 100.0f);
  } else if (sscanf(cmd, "ch %d", &iv) == 1) {
    if (iv < 1 || iv > 13) {
      Serial.println("[CMD] Channel must be 1-13");
      return;
    }
    g_cfg.channel = (uint8_t)iv;
  } else if (strncmp(cmd, "buzz", 4) == 0) {
    const char *arg = cmd + 4;
    while (*arg == ' ') arg++;
    if (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0) {
      g_cfg.buzzer = strcmp(arg, "on") == 0 ? 1 : 0;
      saveConfig();
      Serial.printf("[CMD] Buzzer %s (saved)\n", g_cfg.buzzer ? "ON: it beeps while a tag reports a victim alert"
                                                              : "OFF: it stays silent");
    } else if (strcmp(arg, "test") == 0) {
      g_testUntilMs = millis() + 1500UL;
      Serial.printf("[CMD] Buzzer test: three beeps on GPIO %d\n", BUZZER_PIN);
    } else {
      Serial.printf("[CMD] Buzzer is %s. Use: buzz on | buzz off | buzz test\n", g_cfg.buzzer ? "ON" : "OFF");
    }
    return;
  } else if (strcmp(cmd, "show") == 0 || strcmp(cmd, "h") == 0 || strcmp(cmd, "help") == 0) {
    printConfig();
    return;
  } else {
    Serial.printf("[CMD] Unknown command '%s' - type 'h'\n", cmd);
    return;
  }
  saveConfig();
  Serial.println("[CMD] Saved - restarting with the new Wi-Fi name");
  delay(300);
  ESP.restart();
}

static void handleSerial(uint32_t now) {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    g_cmdLastMs = now;
    if (c == '\r' || c == '\n') {
      g_cmdEol = true;
      if (g_cmdLen > 0) {
        g_cmdBuf[g_cmdLen] = 0;
        runCommand(g_cmdBuf);
        g_cmdLen = 0;
      }
    } else if (g_cmdLen < sizeof(g_cmdBuf) - 1) {
      g_cmdBuf[g_cmdLen++] = c;
    }
  }
  // "No line ending" in the Serial Monitor: run the command after a pause.
  if (g_cmdLen > 0 && now - g_cmdLastMs > (g_cmdEol ? 3000UL : 1500UL)) {
    g_cmdBuf[g_cmdLen] = 0;
    runCommand(g_cmdBuf);
    g_cmdLen = 0;
  }
}

// ================= SETUP / LOOP =================
void setup() {
  pinMode(LED_PIN, OUTPUT);
  led(false);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, (BUZZER_TONE_HZ == 0 && BUZZER_ACTIVE_LOW) ? HIGH : LOW);   // silent
  pinMode(SILENCE_BUTTON_PIN, INPUT_PULLUP);
  Serial.begin(SERIAL_BAUD);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);           // never block when no laptop reads the USB port
#endif
  const uint32_t start = millis();
  while (!Serial && millis() - start < 2000UL) delay(10);
  delay(300);

  loadConfig();
  snprintf(g_ssid, sizeof(g_ssid), "%s%u_%d_%d_%d", ANCHOR_SSID_PREFIX, (unsigned)g_cfg.id, (int)g_cfg.xCm,
           (int)g_cfg.yCm, (int)g_cfg.zCm);
  g_rx = xQueueCreate(16, sizeof(RxItem));

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  // Access point with the FTM responder on (last argument): the tag ranges it without joining.
  const bool apOk = WiFi.softAP(g_ssid, ANCHOR_PASSWORD, g_cfg.channel, 0, 1, true);
  WiFi.setTxPower(ANCHOR_TX_POWER);
  WiFi.setSleep(false);
  const bool nowOk = esp_now_init() == ESP_OK && esp_now_register_recv_cb(onRadio) == ESP_OK;

  Serial.println();
  Serial.println("================================================================");
  Serial.println("  VICTIMTAG FTM ANCHOR (ESP32-C3) v1.1");
  printConfig();
  if (!apOk) Serial.println("[FAULT] Wi-Fi access point did not start - check the board selection and restart");
  if (!nowOk) Serial.println("[FAULT] ESP-NOW did not start - tag packets will not be received");
  heartbeat(millis());
  g_lastHeartbeatMs = millis();
}

void loop() {
  const uint32_t now = millis();
  handleSerial(now);
  RxItem item;
  while (xQueueReceive(g_rx, &item, 0) == pdTRUE) {
    if (item.pkt.version != RADIO_VERSION || item.pkt.size != sizeof(TagRadioPacket)) {
      g_badPackets++;
      continue;
    }
    g_packets++;
    g_flashUntilMs = now + 30;
    rememberTag(item, now);
    printTag(item);
  }
  checkLostTags(now);
  if (now - g_lastHeartbeatMs >= HEARTBEAT_MS) {
    g_lastHeartbeatMs = now;
    heartbeat(now);
  }
  updateLed(now);
  updateBuzzer(now);
  delay(5);
}
