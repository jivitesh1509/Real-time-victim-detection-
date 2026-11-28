/*
 * ===========================================================================
 *  Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for
 *  High-Precision Real-Time Victim Detection in Structural Collapses
 *  Department of EEE, The Oxford College of Engineering, Bengaluru (VTU)
 * ---------------------------------------------------------------------------
 *  Module     : Victim-detection TAG - three-sensor fusion node with Wi-Fi
 *               FTM localization (Phase 3)
 *  Version    : 1.2
 *  Controller : ESP32-S3-WROOM-1-N16R8
 *  IDE setup  : Board "ESP32S3 Dev Module", Flash Size "16MB (128Mb)",
 *               PSRAM "OPI PSRAM", Core Debug Level "None"
 *               (the default partition scheme is fine)
 *  Libraries  : none (ESP32 Arduino core only: Wire, WiFi, ESP-NOW, Preferences)
 *  Anchors    : 3 or more ESP32-C3 boards running FTM_Anchor_ESP32C3
 * ---------------------------------------------------------------------------
 *  Wiring
 *    HLK-LD2410C radar : VCC -> 5 V   GND -> GND   TX -> GPIO 18   RX -> GPIO 17
 *    SCD40 CO2 sensor  : VDD -> 3V3   GND -> GND   SDA -> GPIO 8   SCL -> GPIO 9
 *    MPU6050 IMU       : VCC -> 3V3   GND -> GND   SDA -> GPIO 8   SCL -> GPIO 9
 *                        AD0 -> GND; INT, XDA, XCL not connected
 *    (SCD40 0x62 and MPU6050 0x68 share the I2C bus; their addresses do not clash)
 * ---------------------------------------------------------------------------
 *  Life Probability Index (Fusion Core, 0-100)
 *    Radar presence  (stable target within 3 m for 10 s)        40
 *    Radar breathing (rhythm 8-40 /min in the target's energy)  15
 *    CO2 rise        (>= 15 ppm/min sustained for 60 s)         25
 *    IMU movement    (victim tapping pattern / slow body move)  20
 *    VICTIM ALERT when LPI >= 75 for 3 s (held while LPI >= 60)
 *
 *  Rejection of environmental noise and unwanted attention
 *    - Rescuer hold-off: the IMU sees the tag being placed; scoring starts
 *      60 s after it comes to rest, so the people placing it can step away
 *    - Radar: targets beyond 3 m are ignored; people walking past or
 *      passing briefly are rejected (they move through the range or stay
 *      less than 10 s); presence needs 80 % of frames for 10 s
 *    - CO2: a single breath puff on the sensor is ignored; a rise while
 *      people walked past the tag is not counted; it must last 60 s
 *    - IMU: machinery vibration, footsteps, handling and debris settling
 *      are rejected by the MPU6050 engine (v2.1, unchanged)
 *    - Fusion: no single sensor can raise an alert on its own
 *    Every rejection is printed with its reason.
 *
 *  Localization (Wi-Fi FTM, IEEE 802.11mc round-trip time)
 *    The tag measures its distance to each ESP32-C3 anchor without joining a
 *    network and works out its 2D floor position from 3 or more anchors. With
 *    4 or more, an anchor whose path is blocked (its range too long) is left
 *    out. Position + LPI + alerts go out by ESP-NOW every 2 s; any anchor on
 *    USB passes them to the laptop map (BaseStation/VictimMap.html).
 *    Commands: 'l' per-anchor ranges, 'k' calibration, '13' localization test.
 *
 *  Tasks: I2C bus (MPU6050 500 Hz + SCD40 every 5 s) on core 1, radar UART
 *  and Wi-Fi localization on core 0, Fusion Core + reports + test menu in the
 *  Arduino loop.
 *
 *  Serial Monitor at 115200 baud. Type 'h' for the validation test menu.
 * ===========================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_now.h"
#include "esp_wifi.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "This firmware targets the ESP32-S3-WROOM-1-N16R8. Select Tools > Board > ESP32S3 Dev Module."
#endif

// =========================== USER CONFIGURATION ===========================
// ---------- Tag identity and reporting ----------
static const char *const TAG_NODE_ID      = "TAG-01";   // shown in reports and JSON
static const uint32_t TAG_REPORT_PERIOD_MS   = 2000UL;     // status report + JSON line
static const uint32_t FUSION_PERIOD_MS       = 100UL;      // Fusion Core update rate (10 Hz)

// ---------- HLK-LD2410C mmWave radar (UART) ----------
static const int      RADAR_RX_PIN           = 18;       // ESP32 RX  <- radar TX
static const int      RADAR_TX_PIN           = 17;       // ESP32 TX  -> radar RX
static const uint32_t RADAR_BAUD             = 256000UL;
static const uint8_t  RADAR_MAX_GATE         = 4;        // 4 x 0.75 m = 3.0 m detection range
static const uint16_t RADAR_RANGE_CM         = 300;      // targets further away are ignored
static const uint16_t RADAR_UNMANNED_S       = 1;        // radar's own hold time after a target leaves
static const uint32_t RADAR_CONFIRM_MS       = 10000UL;  // presence must persist this long ...
static const float    RADAR_MIN_DUTY         = 0.80f;    // ... in at least 80 % of that time
static const float    RADAR_WALK_CM          = 120.0f;   // distance change that marks a walking person
static const float    RADAR_DIST_TAU_MS      = 1500.0f;  // smoothing of the target distance
static const uint32_t RADAR_LOST_MS          = 5000UL;   // absence that ends an unconfirmed target
static const uint32_t RADAR_HOLD_MS          = 120000UL; // a confirmed, still person may fade for minutes
static const uint32_t RADAR_REACQUIRE_MS     = 30000UL;  // back at the same spot this soon = same person
static const uint32_t RADAR_MIN_TRACK_FRAMES = 10;       // shorter blips are radar noise
static const uint32_t RADAR_TIMEOUT_MS       = 2000UL;   // no report frame -> radar fault
static const uint32_t RADAR_RETRY_MS         = 3000UL;   // re-configuration interval
// Breathing rhythm from the stationary energy of the victim's gate
static const uint8_t  BREATH_WINDOW_S        = 32;       // analysis window
static const uint8_t  BREATH_MIN_BPM         = 8;        // slowest rhythm searched
static const uint8_t  BREATH_MAX_BPM         = 40;       // fastest rhythm searched
static const float    BREATH_MIN_CORR        = 0.45f;    // autocorrelation peak needed
static const float    BREATH_MIN_STD         = 1.0f;     // energy fluctuation needed (0-100 scale)
static const uint8_t  BREATH_CONFIRM_COUNT   = 3;        // consecutive analyses that must agree
static const float    BREATH_RATE_TOL        = 0.20f;    // ... within +/- 20 %
static const uint32_t BREATH_ANALYSIS_MS     = 2000UL;   // analysis interval
static const uint8_t  BREATH_MISS_LIMIT      = 5;        // failed analyses that end the rhythm
static const uint8_t  BREATH_GATE_SWITCH     = 10;       // energy lead needed to change gate
static const uint32_t BREATH_GATE_HOLD_MS    = 3000UL;   // ... held this long
static const float    BREATH_BURST_MADS      = 5.0f;     // movement burst: this many MADs off the level
static const float    BREATH_MAX_BURST       = 0.40f;    // windows with more movement hold no rhythm

// ---------- SCD40 CO2 sensor (I2C 0x62, shared bus) ----------
static const uint16_t CO2_SENSOR_ALTITUDE_M  = 920;      // site altitude (Bengaluru ~920 m)
static const uint32_t SCD_POLL_MS            = 1000UL;   // data-ready poll interval
static const uint32_t SCD_DATA_TIMEOUT_MS    = 15000UL;  // no new reading -> CO2 fault
static const uint32_t SCD_RETRY_MS           = 3000UL;
static const uint16_t CO2_MIN_VALID_PPM      = 250;
static const uint16_t CO2_MAX_VALID_PPM      = 40000;
static const uint8_t  CO2_WARMUP_SAMPLES     = 3;        // first readings after start are discarded
static const float    CO2_KALMAN_Q           = 1.0f;     // Phase 2 values
static const float    CO2_KALMAN_R           = 100.0f;
static const float    CO2_DWT_THRESHOLD      = 6.0f;     // ppm, soft threshold of the Haar details
static const float    CO2_RATE_THRESHOLD     = 15.0f;    // ppm/min (Phase 2)
static const uint32_t CO2_SUSTAIN_MS         = 60000UL;  // rise must last this long ...
static const float    CO2_MIN_RISE_PPM       = 30.0f;    // ... and add at least this much
static const float    CO2_HOLD_FRACTION      = 0.5f;     // plateau above half the rise keeps the flag
static const uint32_t CO2_RELEASE_MS         = 60000UL;  // below the plateau this long -> flag off
static const uint32_t CO2_REPORT_RISE_MS     = 20000UL;  // shorter aborted rises are not reported
static const float    CO2_PUFF_JUMP_PPM      = 60.0f;    // jump between two readings = breath puff (v1.3: was 100)
static const float    CO2_PUFF_RH_JUMP       = 2.0f;     // %RH jump in one reading, together with ...
static const float    CO2_PUFF_RH_CO2_PPM    = 30.0f;    // ... a CO2 jump of this much = breath puff (v1.3)
static const uint32_t CO2_PUFF_BLOCK_MS      = 120000UL; // an isolated puff blocks CO2 evidence
static const uint32_t CO2_PUFF_WINDOW_MS     = 60000UL;  // 3+ jumps in this window = steady breathing
static const float    CO2_FLOOR_STEP_PPM     = 15.0f;    // 2-min floor rising this much twice = void filling
static const uint16_t CO2_POOR_PPM           = 1000;     // environment bands (UBA indoor guide)
static const uint16_t CO2_HIGH_PPM           = 2000;
static const uint16_t CO2_HAZARD_PPM         = 5000;     // OSHA PEL / NIOSH REL 8 h TWA
static const uint16_t CO2_SEVERE_PPM         = 30000;    // NIOSH / ACGIH 15 min STEL
static const uint16_t CO2_IDLH_PPM           = 40000;    // NIOSH IDLH (SCD40 maximum output)

// ---------- Fusion Core (Life Probability Index) ----------
static const uint8_t  LPI_RADAR_PRESENCE     = 40;
static const uint8_t  LPI_RADAR_BREATHING    = 15;
static const uint8_t  LPI_CO2_RISE           = 25;
static const uint8_t  LPI_IMU_MOVEMENT       = 20;
static const uint8_t  LPI_ALERT_THRESHOLD    = 75;
static const uint8_t  LPI_HOLD_THRESHOLD     = 60;       // an active alert holds down to this
static const uint32_t FUSION_CONFIRM_MS      = 3000UL;   // LPI >= 75 this long raises the alert
static const uint32_t FUSION_CLEAR_MS        = 30000UL;  // LPI < 60 this long clears it
static const uint32_t FUSION_HOLDOFF_MS      = 60000UL;  // rescuers step away after placing the tag
static const uint32_t FUSION_SETTLE_MS       = 15000UL;  // after a fall / secondary collapse
static const uint32_t FUSION_STILL_MS        = 3000UL;   // tag still this long = placed
static const uint32_t FUSION_NO_IMU_MS       = 30000UL;  // start without an IMU after this
static const uint32_t FUSION_ROTATION_MS     = 1000UL;   // sustained rotation = handling
static const float    FUSION_HANDLING_DPS    = 45.0f;    // fast turn = handling
static const uint32_t FUSION_FALL_LINK_MS    = 3000UL;   // a fall this soon after the first movement = its own tumble
static const uint32_t FUSION_PASSERBY_MARGIN_MS = 120000UL; // breath of people who passed or moved near the tag may raise CO2 this long
static const uint8_t  FUSION_TAP_GROUPS      = 2;        // separate tap groups needed for the IMU points (v1.3) ...
static const uint32_t FUSION_TAP_WINDOW_MS   = 30000UL;  // ... within this time
static const uint32_t FUSION_TAP_VIB_QUIET_MS = 10000UL; // a tap group this soon after vibration does not count (v1.3)

// ---------- Localization: Wi-Fi FTM to the ESP32-C3 anchors (FTM_Anchor_ESP32C3) ----------
static const bool     LOC_ENABLED            = true;     // false: no Wi-Fi, no position, no radio packet
static const uint8_t  LOC_CHANNEL            = 1;        // default Wi-Fi channel; 'ch <n>' changes it (same on every anchor)
static const char *const LOC_SSID_PREFIX     = "VTA";    // anchors are named VTA<n>_<x>_<y>_<h> (cm)
static const uint32_t LOC_SCAN_MS            = 30000UL;  // look for anchors this often
static const uint32_t LOC_RESCAN_MS          = 5000UL;   // ... this often while fewer than 3 are known
static const uint32_t LOC_SCAN_DWELL_MS      = 120UL;    // listening time on the channel per scan
static const uint32_t LOC_ANCHOR_LOST_MS     = 95000UL;  // anchor missing from the scans this long -> dropped
static const uint8_t  FTM_FRAMES             = 16;       // frames per FTM measurement (16, 24, 32 or 64)
static const uint16_t FTM_BURST_PERIOD       = 2;        // x 100 ms between bursts
static const uint32_t FTM_TIMEOUT_MS         = 1500UL;   // no FTM report this long -> no answer
static const float    LOC_TAG_HEIGHT_M       = 0.2f;     // default tag antenna height above the floor; 'th <m>' changes it
static const uint8_t  LOC_RANGE_WINDOW       = 5;        // median of the last ranges to each anchor
static const uint32_t LOC_RANGE_MAX_AGE_MS   = 10000UL;  // older ranges are not used
static const float    LOC_OUTLIER_M          = 1.5f;     // an anchor this much too far is left out (blocked path)
static const float    LOC_MAX_GDOP           = 3.0f;     // weaker anchor geometry is flagged
static const float    LOC_MIN_ERR_M          = 0.3f;     // floor of the +/- accuracy estimate
static const float    LOC_SMOOTH_S           = 10.0f;    // position smoothing time constant (s)
static const float    LOC_JUMP_M             = 3.0f;     // a jump this large needs two fixes to be believed
static const uint32_t LOC_FIX_MAX_AGE_MS     = 30000UL;  // no new fix this long -> position lost
static const uint8_t  LOC_CAL_SAMPLES        = 20;       // ranges taken by 'k' (calibration)
static const uint32_t RADIO_PERIOD_MS        = 2000UL;   // ESP-NOW packet to the anchors

// ------------- IMU CONFIGURATION (identical to MPU6050_ESP32S3 v2.1) -------------
// ---------- Hardware and reporting ----------
static const int      I2C_SDA_PIN            = 8;        // shared with SCD40
static const int      I2C_SCL_PIN            = 9;        // shared with SCD40
static const uint32_t I2C_CLOCK_HZ           = 400000UL; // MPU6050 and SCD40 support 400 kHz
static const uint16_t I2C_TIMEOUT_MS         = 20;
static const uint32_t SERIAL_BAUD            = 115200UL;
static const uint32_t SAMPLE_PERIOD_MS       = 2;        // 500 Hz acquisition
static const uint32_t REPORT_PERIOD_MS       = 1000UL;   // status report interval
static const uint32_t INFO_PRINT_INTERVAL_MS = 1000UL;   // rate limit for [INFO] lines
static const uint32_t RETRY_MS               = 2000UL;   // sensor re-initialisation interval
static const uint8_t  MAX_READ_FAILURES      = 10;       // consecutive failed reads -> fault
static const uint16_t MAX_FROZEN_FRAMES      = 50;       // identical frames (100 ms) -> fault

// ---------- Calibration (node at rest for ~2 s) ----------
static const uint16_t CAL_SAMPLES            = 1024;     // 2.05 s, multiple of 16
static const uint16_t CAL_DISCARD_SAMPLES    = 50;       // filter settling after power-up
static const float    CAL_MAX_GYRO_STD_DPS   = 1.0f;
static const float    CAL_MAX_ACCEL_STD_G    = 0.02f;
static const float    CAL_MAX_TURN_DEG       = 1.0f;     // orientation change within an attempt
static const uint8_t  CAL_MAX_ATTEMPTS       = 5;        // then accept the latest attempt
static const float    NOISE_TRACK_STEP       = 0.005f;   // run-time noise tracker step
static const uint32_t NOISE_REPORT_MS        = 10000UL;  // minimum time between threshold reports
static const uint32_t GYRO_REZERO_MS         = 5000UL;   // still node reading a steady rate -> re-zero

// ---------- Haar DWT knock detector ----------
static const float    DWT_SOFT_K             = 3.0f;     // soft threshold = K x detail noise
static const float    TAP_NOISE_K            = 4.0f;     // energy threshold = K x noise
static const float    TAP_MIN_THRESHOLD_G    = 0.015f;   // lower bound of energy threshold
static const float    TAP_MIN_HF_RATIO       = 0.50f;    // share of burst energy above 62 Hz
static const uint8_t  TAP_MAX_BLOCKS         = 6;        // a knock decays within 192 ms
static const float    BURST_END_RATIO        = 0.25f;    // burst ends below 25 % of its peak
static const float    ONSET_RATIO            = 3.0f;     // 3x jump = a new knock starts
static const float    ONSET_FLOOR_RATIO      = 0.30f;    // ... after falling below 30 % of peak
static const float    PRE_SILENCE_RATIO      = 0.30f;    // block before a knock below 30 % of it
static const float    BUZZ_LEVEL             = 0.70f;    // blocks this close to the peak ...
static const uint8_t  BUZZ_BLOCKS            = 3;        // ... 3 or more = steady buzz, not a knock
static const uint32_t KNOCK_MAX_RISE_MS      = 16;       // a knock reaches half its peak this fast
static const uint32_t TAP_MIN_INTERVAL_MS    = 80;       // closer peaks belong to one knock
static const uint32_t TAP_MAX_INTERVAL_MS    = 2000;     // larger gap ends the sequence
static const uint8_t  TAP_PATTERN_COUNT      = 3;        // knocks that form a sign of life
static const uint32_t TAP_SETTLE_MS          = 300;      // quiet time after the knocks
static const uint8_t  TAP_FAST_CONFIRM       = 6;        // confirm continuous knocking here
static const float    PERIODIC_MAX_CV        = 0.03f;    // interval spread of a machine
static const float    PERIODIC_MAX_AMP_CV    = 0.15f;    // amplitude spread of a machine
static const float    PERIODIC_MIN_TOL_MS    = 5.0f;     // timing resolution (2 samples + margin)
static const float    BOUNCE_RATIO           = 0.80f;    // shrinking gaps and peaks = bouncing
static const float    TAP_TILT_TOLERANCE_DEG = 2.5f;     // node must not rotate while knocking
static const uint32_t MOVEMENT_HOLD_MS       = 15000UL;  // movement flag hold time
static const uint8_t  IMU_LPI_WEIGHT         = 20;       // Fusion Core LPI contribution

// ---------- Ambient vibration (continuous shaking only) ----------
static const uint8_t  VIB_WINDOW_BLOCKS      = 64;       // 2.05 s window
static const float    VIB_DUTY_ON            = 0.30f;    // window share in continuous runs
static const float    VIB_DUTY_OFF           = 0.10f;
static const uint8_t  VIB_RUN_BLOCKS         = 16;       // 512 ms of unbroken vibration
static const uint32_t VIB_HOLDOFF_MS         = 2000;

// ---------- Slow body movement ----------
static const bool     BODY_MOTION_ENABLED    = true;     // counts toward the movement flag
static const float    BODY_ANGLE_DEG         = 0.30f;    // tilt away from the resting baseline
static const float    BODY_MAX_PEAK_DEG      = 2.5f;     // larger = handling or a rocking slab
static const float    BODY_RETURN_RATIO      = 0.5f;     // must return at least half way
static const float    BODY_GYRO_RATIO        = 0.5f;     // gyro must see >= half of the tilt
static const uint32_t BODY_MIN_MS            = 400;
static const uint32_t BODY_MAX_MS            = 8000;     // longer = settling, not a body
static const uint32_t BODY_GAP_MS            = 500;      // quiet time that ends an episode
static const uint8_t  BODY_MAX_SWINGS        = 3;        // more swings = shaking
static const float    BODY_HANDLING_DPS      = 25.0f;    // faster rotation = handling
static const uint8_t  BODY_EPISODES_REQUIRED = 2;
static const uint32_t BODY_WINDOW_MS         = 30000UL;
static const float    BODY_BASELINE_TAU_S    = 3.0f;
static const uint32_t BODY_HOLDOFF_MS        = 2000;     // re-learn rest after shaking/handling

// ---------- Rotation and structural shift ----------
static const float    ROTATION_DPS           = 10.0f;    // faster rotation pauses knocks
static const float    SETTLED_DPS            = 3.0f;
static const uint32_t DISTURBANCE_HOLDOFF_MS = 1000;
static const float    SHIFT_THRESHOLD_DEG    = 5.0f;
static const uint32_t SHIFT_SETTLE_MS        = 1500;
static const uint32_t ALERT_HOLD_MS          = 30000UL;

// ---------- Free fall (secondary collapse) ----------
static const float    FREEFALL_G             = 0.35f;
static const uint32_t FREEFALL_MIN_MS        = 80;
static const uint32_t IMPACT_WINDOW_MS       = 500;

// ---------- Kalman filter (roll / pitch) ----------
static const float    KALMAN_Q_ANGLE         = 0.001f;
static const float    KALMAN_Q_BIAS          = 0.003f;
static const float    KALMAN_R_MEASURE       = 0.03f;
static const float    KALMAN_ACCEL_GATE_G    = 0.15f;
static const float    GYRO_BIAS_TAU_S        = 20.0f;
// ------------- END OF IMU CONFIGURATION -------------
// ======================== END OF USER CONFIGURATION ========================

// ================= DETECTION ENGINE (hardware independent) =================
// ------------- IMU ENGINE (identical to MPU6050_ESP32S3 v2.1) -------------
static const uint8_t  DWT_BLOCK          = 16;   // samples per block (32 ms)
static const uint8_t  DWT_LEVELS         = 3;    // 125-250, 62-125, 31-62 Hz bands
static const uint8_t  DWT_DETAILS        = DWT_BLOCK - (DWT_BLOCK >> DWT_LEVELS);
static const uint8_t  DWT_SHIFTS         = 8;    // shift-invariant energy over 8 offsets
static const uint16_t CAL_BLOCKS         = CAL_SAMPLES / DWT_BLOCK;
static const uint16_t CAL_EDGE_SAMPLES   = CAL_SAMPLES / 4;
static const uint32_t BLOCK_MS           = DWT_BLOCK * SAMPLE_PERIOD_MS;
static const float    BLOCK_SECONDS      = DWT_BLOCK * SAMPLE_PERIOD_MS * 0.001f;
static const float    DWT_MIN_LAMBDA_G   = 0.002f;
static const float    MAD_TO_SIGMA       = 1.4826f;
static const float    BODY_RELEARN_TAU_S = 0.5f;
static const float    TAIL_DECAY_RATIO   = 0.9f;
static const uint16_t NOISE_SETTLE_BLOCKS = (uint16_t)(10000UL / BLOCK_MS);
static const uint16_t EPISODE_BLOCKS     = (uint16_t)(BODY_MAX_MS / BLOCK_MS + 2);
static const uint8_t  MAX_EPISODES       = 8;
static const uint8_t  KNOCK_HISTORY      = 8;
static const uint8_t  RUN_HISTORY        = 8;
static const uint8_t  HP_WINDOW          = 5;    // 10 ms envelope of the sample-to-sample change
static const uint16_t HP_RING            = 128;  // 256 ms of envelope history
static const float    K_RAD2DEG          = 57.29578f;
static const float    K_INV_SQRT2        = 0.70710678f;

static_assert(CAL_SAMPLES % DWT_BLOCK == 0 && CAL_SAMPLES >= 4 * DWT_BLOCK,
              "CAL_SAMPLES must be a multiple of DWT_BLOCK");
static_assert(BODY_EPISODES_REQUIRED >= 1 && BODY_EPISODES_REQUIRED <= MAX_EPISODES,
              "BODY_EPISODES_REQUIRED out of range");
static_assert(TAP_MAX_BLOCKS < VIB_RUN_BLOCKS && VIB_RUN_BLOCKS < VIB_WINDOW_BLOCKS,
              "vibration window must be longer than a knock");
static_assert(TAP_PATTERN_COUNT >= 2 && TAP_FAST_CONFIRM <= KNOCK_HISTORY && TAP_FAST_CONFIRM > TAP_PATTERN_COUNT,
              "knock counts out of range");

struct ImuSample {
  float ax, ay, az;                  // acceleration (g)
  float gx, gy, gz;                  // angular rate (deg/s), bias not removed
};

enum ImuEventType : uint8_t {
  IMU_EV_TAP,
  IMU_EV_TAP_PATTERN,
  IMU_EV_TAP_SEQUENCE_END,
  IMU_EV_PATTERN_REJECTED,
  IMU_EV_PATTERN_WITHDRAWN,
  IMU_EV_KNOCK_REJECTED,
  IMU_EV_BODY_EPISODE,
  IMU_EV_BODY_MOVEMENT,
  IMU_EV_BODY_REJECTED,
  IMU_EV_VIBRATION_ON,
  IMU_EV_VIBRATION_OFF,
  IMU_EV_STRUCTURAL_SHIFT,
  IMU_EV_COLLAPSE,
  IMU_EV_NOISE_UPDATE,
  IMU_EV_GYRO_REZERO,
  IMU_EV_SENSOR_FOUND,
  IMU_EV_SENSOR_MISSING,
  IMU_EV_CAL_START,
  IMU_EV_CAL_RETRY,
  IMU_EV_CAL_IMPLAUSIBLE,
  IMU_EV_CAL_DONE,
  IMU_EV_SENSOR_FAULT,
  IMU_EV_SENSOR_RECOVERED
};

enum RejectReason : uint8_t {
  REASON_NONE,
  REASON_LOW_FREQUENCY,
  REASON_TOO_LONG,
  REASON_NO_ONSET,
  REASON_BUZZ,
  REASON_ECHO,
  REASON_VIBRATION,
  REASON_VIBRATION_HOLDOFF,
  REASON_HANDLING,
  REASON_IMPACT,
  REASON_TILT,
  REASON_TOO_FEW,
  REASON_PERIODIC,
  REASON_BOUNCE,
  REASON_TOO_SHORT,
  REASON_TOO_LARGE,
  REASON_SETTLING,
  REASON_OSCILLATION,
  REASON_NO_ROTATION,
  REASON_SHIFT,
  REASON_SENSOR_FAULT,
  REASON_RECALIBRATION
};

struct ImuEvent {
  ImuEventType type;
  RejectReason reason;
  uint32_t     timeMs;
  uint32_t     count;
  float        value1;
  float        value2;
};

typedef void (*ImuEventHandler)(const ImuEvent &event);

enum CalStatus : uint8_t {
  CAL_STATUS_OK,
  CAL_STATUS_MOTION,                 // node moving, turning or vibrating
  CAL_STATUS_IMPLAUSIBLE             // accelerometer does not read ~1 g
};

struct CalibrationResult {
  float   gyroBias[3];               // deg/s (median of block means)
  float   gyroStd;                   // deg/s, worst axis
  float   accelMagRef;               // g, |a| at rest
  float   accelStd;                  // g
  float   turnDeg;                   // orientation change during the attempt
  float   roll, pitch;               // deg, reference orientation
  float   lambda[3][DWT_LEVELS];     // soft thresholds per axis and level (g)
  float   noiseSigma;                // g, pooled detail noise (MAD)
  float   tapThreshold;              // g
  float   motionScore;               // 1.0 = stillness limit
  uint8_t attempts;
  bool    degraded;                  // accepted with vibration present
};

struct ImuStatus {
  float    ax, ay, az, accelMag;     // g
  float    gx, gy, gz;               // deg/s, bias removed
  float    roll, pitch;              // deg
  float    tiltChange, totalTilt;    // deg
  float    hfEnergy, tapThreshold;   // g (threshold tracks site noise)
  float    lastShiftDeg;             // deg
  float    bodyDeviation;            // deg from the resting baseline
  uint16_t tapSequence;
  uint8_t  bodyEpisodes;             // valid episodes in the current window
  uint32_t taps, patterns, patternsWithdrawn, bodyMovements, vibrationEvents, shifts, collapses;
  uint32_t knockRejections, patternRejections, bodyRejections;
  bool     vibration, rotating, freeFall, shiftPending, bodyEpisodeActive, calDegraded;
  bool     tapFlag, bodyFlag, movementFlag, shiftFlag, collapseFlag;
  uint8_t  lpiContribution;
};

// ---------- Two-state (angle, gyro bias) Kalman filter ----------
class KalmanAngle {
public:
  void reset(float angle) {
    angle_ = angle;
    bias_ = 0.0f;
    p00_ = p01_ = p10_ = p11_ = 0.0f;
  }

  void setAngle(float angle) { angle_ = angle; }

  void predict(float rate, float dt) {
    angle_ += dt * (rate - bias_);
    p00_ += dt * (dt * p11_ - p01_ - p10_ + KALMAN_Q_ANGLE);
    p01_ -= dt * p11_;
    p10_ -= dt * p11_;
    p11_ += KALMAN_Q_BIAS * dt;
  }

  void correct(float measuredAngle) {
    const float s  = p00_ + KALMAN_R_MEASURE;
    const float k0 = p00_ / s;
    const float k1 = p10_ / s;
    const float y  = measuredAngle - angle_;
    angle_ += k0 * y;
    bias_  += k1 * y;
    const float p00 = p00_;
    const float p01 = p01_;
    p00_ -= k0 * p00;
    p01_ -= k0 * p01;
    p10_ -= k1 * p00;
    p11_ -= k1 * p01;
  }

  float angle() const { return angle_; }

private:
  float angle_ = 0.0f, bias_ = 0.0f;
  float p00_ = 0.0f, p01_ = 0.0f, p10_ = 0.0f, p11_ = 0.0f;
};

// ---------- Multi-level Haar DWT ----------
class HaarDwt {
public:
  // Number of detail coefficients at a level (0 = finest).
  static uint8_t length(uint8_t level) { return (uint8_t)(DWT_BLOCK >> (level + 1)); }

  // d[level][k] receives the detail coefficients of one 16-sample window.
  static void decompose(const float *x, float d[DWT_LEVELS][DWT_BLOCK / 2]) {
    float approx[DWT_BLOCK];
    for (uint8_t i = 0; i < DWT_BLOCK; i++) approx[i] = x[i];
    uint8_t len = DWT_BLOCK;
    for (uint8_t level = 0; level < DWT_LEVELS; level++) {
      const uint8_t half = len / 2;
      for (uint8_t i = 0; i < half; i++) {
        const float a = approx[2 * i];
        const float b = approx[2 * i + 1];
        d[level][i] = (a - b) * K_INV_SQRT2;
        approx[i]   = (a + b) * K_INV_SQRT2;
      }
      len = half;
    }
  }

  // Soft threshold (wavelet shrinkage).
  static float shrink(float c, float lambda) {
    if (c > lambda) return c - lambda;
    if (c < -lambda) return c + lambda;
    return 0.0f;
  }
};

// ---------- Robust statistics and vector helpers ----------
class Stats {
public:
  // Median by in-place quickselect (reorders v).
  static float median(float *v, int n) {
    if (n <= 0) return 0.0f;
    const int k = n / 2;
    int lo = 0, hi = n - 1;
    while (lo < hi) {
      const float pivot = v[(lo + hi) / 2];
      int i = lo, j = hi;
      while (i <= j) {
        while (v[i] < pivot) i++;
        while (v[j] > pivot) j--;
        if (i <= j) {
          const float t = v[i];
          v[i] = v[j];
          v[j] = t;
          i++;
          j--;
        }
      }
      if (k <= j) hi = j;
      else if (k >= i) lo = i;
      else break;
    }
    return v[k];
  }

  // Coefficient of variation (std / mean) of n values.
  static float cv(const float *v, int n) {
    if (n < 2) return 1.0f;
    float mean = 0.0f;
    for (int i = 0; i < n; i++) mean += v[i];
    mean /= n;
    if (mean <= 0.0f) return 1.0f;
    float var = 0.0f;
    for (int i = 0; i < n; i++) var += (v[i] - mean) * (v[i] - mean);
    return sqrtf(var / n) / mean;
  }

  static float angleBetween(const float *a, const float *b) {
    const float cx = a[1] * b[2] - a[2] * b[1];
    const float cy = a[2] * b[0] - a[0] * b[2];
    const float cz = a[0] * b[1] - a[1] * b[0];
    const float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    return atan2f(sqrtf(cx * cx + cy * cy + cz * cz), dot) * K_RAD2DEG;
  }
};

// ---------- Calibration (node at rest) ----------
// Gyro bias = median of 32 ms block means; DWT noise = MAD of the detail
// coefficients. Both ignore a brief bump during the 2 s window. A steady
// turn is caught by comparing the orientation at the start and the end.
class ImuCalibrator {
public:
  void reset() {
    count_ = 0;
    blocks_ = 0;
    blockIdx_ = 0;
    magSum_ = magSq_ = 0.0;
    for (uint8_t i = 0; i < 3; i++) {
      gyroSum_[i] = gyroSq_[i] = accelSum_[i] = 0.0;
      accelFirst_[i] = accelLast_[i] = 0.0f;
      blockGyro_[i] = 0.0f;
    }
  }

  void add(const ImuSample &s) {
    const float g[3] = {s.gx, s.gy, s.gz};
    const float a[3] = {s.ax, s.ay, s.az};
    for (uint8_t i = 0; i < 3; i++) {
      gyroSum_[i]  += g[i];
      gyroSq_[i]   += (double)g[i] * g[i];
      accelSum_[i] += a[i];
      blockGyro_[i] += g[i];
      block_[i][blockIdx_] = a[i];
      if (count_ < CAL_EDGE_SAMPLES) accelFirst_[i] += a[i];
      if (count_ >= CAL_SAMPLES - CAL_EDGE_SAMPLES) accelLast_[i] += a[i];
    }
    const double mag = sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
    magSum_ += mag;
    magSq_  += mag * mag;
    count_++;
    if (++blockIdx_ < DWT_BLOCK) return;
    blockIdx_ = 0;
    if (blocks_ < CAL_BLOCKS) {
      for (uint8_t i = 0; i < 3; i++) {
        gyroBlockMean_[i][blocks_] = blockGyro_[i] / DWT_BLOCK;
        float d[DWT_LEVELS][DWT_BLOCK / 2];
        HaarDwt::decompose(block_[i], d);
        for (uint8_t l = 0; l < DWT_LEVELS; l++) {
          float *dst = &absDetail_[i][offset(l) + blocks_ * HaarDwt::length(l)];
          for (uint8_t k = 0; k < HaarDwt::length(l); k++) dst[k] = fabsf(d[l][k]);
        }
      }
      blocks_++;
    }
    for (uint8_t i = 0; i < 3; i++) blockGyro_[i] = 0.0f;
  }

  bool complete() const { return count_ >= CAL_SAMPLES; }

  // Fills the result (reorders the stored coefficients).
  CalStatus finish(CalibrationResult &r) {
    const double n = (double)count_;
    r.gyroStd = 0.0f;
    for (uint8_t i = 0; i < 3; i++) {
      const double mean = gyroSum_[i] / n;
      const double var  = gyroSq_[i] / n - mean * mean;
      const float  sd   = (float)sqrt(var > 0.0 ? var : 0.0);
      if (sd > r.gyroStd) r.gyroStd = sd;
      r.gyroBias[i] = Stats::median(gyroBlockMean_[i], blocks_);
    }
    const double magMean = magSum_ / n;
    const double magVar  = magSq_ / n - magMean * magMean;
    r.accelMagRef = (float)magMean;
    r.accelStd    = (float)sqrt(magVar > 0.0 ? magVar : 0.0);
    r.turnDeg     = Stats::angleBetween(accelFirst_, accelLast_);

    const double ax = accelSum_[0] / n;
    const double ay = accelSum_[1] / n;
    const double az = accelSum_[2] / n;
    r.roll  = (float)(atan2(ay, az) * K_RAD2DEG);
    r.pitch = (float)(atan2(-ax, sqrt(ay * ay + az * az)) * K_RAD2DEG);

    double pooledSq = 0.0, pooledN = 0.0;
    for (uint8_t i = 0; i < 3; i++) {
      for (uint8_t l = 0; l < DWT_LEVELS; l++) {
        const int   len    = blocks_ * HaarDwt::length(l);
        const float sigma  = MAD_TO_SIGMA * Stats::median(&absDetail_[i][offset(l)], len);
        const float lambda = DWT_SOFT_K * sigma;
        r.lambda[i][l] = lambda > DWT_MIN_LAMBDA_G ? lambda : DWT_MIN_LAMBDA_G;
        pooledSq += (double)len * sigma * sigma;
        pooledN  += len;
      }
    }
    r.noiseSigma = (float)sqrt(pooledN > 0.0 ? pooledSq / pooledN : 0.0);
    const float threshold = TAP_NOISE_K * r.noiseSigma;
    r.tapThreshold = threshold > TAP_MIN_THRESHOLD_G ? threshold : TAP_MIN_THRESHOLD_G;

    float score = r.gyroStd / CAL_MAX_GYRO_STD_DPS;
    if (r.accelStd / CAL_MAX_ACCEL_STD_G > score) score = r.accelStd / CAL_MAX_ACCEL_STD_G;
    if (r.turnDeg / CAL_MAX_TURN_DEG > score) score = r.turnDeg / CAL_MAX_TURN_DEG;
    r.motionScore = score;
    r.attempts = 1;
    r.degraded = false;

    if (magMean < 0.7 || magMean > 1.3) return CAL_STATUS_IMPLAUSIBLE;
    return r.motionScore <= 1.0f ? CAL_STATUS_OK : CAL_STATUS_MOTION;
  }

private:
  static uint16_t offset(uint8_t level) { return (uint16_t)(CAL_BLOCKS * (DWT_BLOCK - (DWT_BLOCK >> level))); }

  uint32_t count_ = 0;
  uint16_t blocks_ = 0;
  uint8_t  blockIdx_ = 0;
  double   gyroSum_[3], gyroSq_[3], accelSum_[3];
  double   magSum_ = 0.0, magSq_ = 0.0;
  float    accelFirst_[3], accelLast_[3];
  float    blockGyro_[3];
  float    block_[3][DWT_BLOCK];
  float    gyroBlockMean_[3][CAL_BLOCKS];
  float    absDetail_[3][CAL_BLOCKS * DWT_DETAILS];
};

// ---------- Calibration retry policy ----------
// Retries while the node is not still. After CAL_MAX_ATTEMPTS the latest
// attempt is accepted as degraded: it holds the node's current position and
// the current vibration level. Implausible readings never count.
class CalibrationPolicy {
public:
  void reset() { attempts_ = 0; }

  // Returns true when `cal` holds the calibration to use.
  bool decide(CalStatus status, CalibrationResult &cal) {
    if (status == CAL_STATUS_IMPLAUSIBLE) return false;
    attempts_++;
    cal.attempts = attempts_;
    if (status == CAL_STATUS_OK) return true;
    if (attempts_ < CAL_MAX_ATTEMPTS) return false;
    cal.degraded = true;
    return true;
  }

  uint8_t attempts() const { return attempts_; }

private:
  uint8_t attempts_ = 0;
};

// ---------- Knock / body movement / vibration / shift / collapse ----------
class ImuDetector {
public:
  void setEventHandler(ImuEventHandler handler) { handler_ = handler; }

  // Starts monitoring with a new calibration and reference orientation.
  void begin(const CalibrationResult &cal, uint32_t now) {
    closeActivity(now, REASON_RECALIBRATION);
    cal_ = cal;
    for (uint8_t i = 0; i < 3; i++) bias_[i] = cal.gyroBias[i];
    roll_  = cal.roll;
    pitch_ = cal.pitch;
    kRoll_.reset(roll_);
    kPitch_.reset(pitch_);
    gravityFromAngles(roll_, pitch_, gravityDir_);
    copy3(gRef_, gravityDir_);
    copy3(gInitial_, gravityDir_);
    tiltChange_ = 0.0f;
    totalTilt_  = 0.0f;
    initNoiseTracking(now);
    resetDynamicState(now);
    lastDisturbanceMs_ = now - DISTURBANCE_HOLDOFF_MS;
    lastBodyBlockMs_ = now - BODY_HOLDOFF_MS;
  }

  // Continues after a sensor fault; calibration and reference are kept.
  void resume(const ImuSample &s, uint32_t now) {
    flushCollapse(now);
    closeActivity(now, REASON_SENSOR_FAULT);
    ax_ = s.ax;
    ay_ = s.ay;
    az_ = s.az;
    roll_  = atan2f(ay_, az_) * K_RAD2DEG;
    pitch_ = atan2f(-ax_, sqrtf(ay_ * ay_ + az_ * az_)) * K_RAD2DEG;
    kRoll_.reset(roll_);
    kPitch_.reset(pitch_);
    gravityFromAngles(roll_, pitch_, gravityDir_);
    resetDynamicState(now);
    lastDisturbanceMs_ = now;
    lastBodyBlockMs_ = now;      // the baseline converges before movements count
  }

  void process(const ImuSample &s, float dt, uint32_t now) {
    ax_ = s.ax;
    ay_ = s.ay;
    az_ = s.az;
    gx_ = s.gx - bias_[0];
    gy_ = s.gy - bias_[1];
    gz_ = s.gz - bias_[2];
    accelMag_ = sqrtf(ax_ * ax_ + ay_ * ay_ + az_ * az_);

    // Envelope of the sample-to-sample change of acceleration: used to time
    // knocks and to check that they rise abruptly.
    float hp = 0.0f;
    if (hpPrimed_) {
      const float dx = ax_ - lastAccel_[0], dy = ay_ - lastAccel_[1], dz = az_ - lastAccel_[2];
      hp = sqrtf(dx * dx + dy * dy + dz * dz);
    }
    lastAccel_[0] = ax_;
    lastAccel_[1] = ay_;
    lastAccel_[2] = az_;
    hpPrimed_ = true;
    hpWindow_[sampleIdx_ % HP_WINDOW] = hp;
    float env = 0.0f;
    for (uint8_t i = 0; i < HP_WINDOW; i++) {
      if (hpWindow_[i] > env) env = hpWindow_[i];
    }
    hpEnv_[sampleIdx_ % HP_RING] = env;
    hpTime_[sampleIdx_ % HP_RING] = now;
    sampleIdx_++;

    updateOrientation(dt);
    updateFreeFall(now);
    if (episodeActive_) integrateEpisodeGyro(dt);

    block_[0][blockIdx_] = ax_;
    block_[1][blockIdx_] = ay_;
    block_[2][blockIdx_] = az_;
    blockGyroSum_     += sqrtf(gx_ * gx_ + gy_ * gy_ + gz_ * gz_);
    blockAccelMagSum_ += accelMag_;
    blockRawGyro_[0]  += s.gx;
    blockRawGyro_[1]  += s.gy;
    blockRawGyro_[2]  += s.gz;
    blockAccel_[0]    += ax_;
    blockAccel_[1]    += ay_;
    blockAccel_[2]    += az_;
    if (++blockIdx_ >= DWT_BLOCK) {
      processBlock(now);
      for (uint8_t a = 0; a < 3; a++) {
        for (uint8_t i = 0; i < DWT_BLOCK; i++) prevBlock_[a][i] = block_[a][i];
        blockRawGyro_[a] = 0.0f;
        blockAccel_[a] = 0.0f;
      }
      havePrev_ = true;
      blockIdx_ = 0;
      blockGyroSum_ = blockAccelMagSum_ = 0.0f;
    }
  }

  // Peak DWT energy since the previous call.
  float takePeak() {
    const float peak = hfPeak_;
    hfPeak_ = 0.0f;
    return peak;
  }

  void getStatus(uint32_t now, ImuStatus &st) const {
    st.ax = ax_;
    st.ay = ay_;
    st.az = az_;
    st.accelMag = accelMag_;
    st.gx = gx_;
    st.gy = gy_;
    st.gz = gz_;
    st.roll  = roll_;
    st.pitch = pitch_;
    st.tiltChange = tiltChange_;
    st.totalTilt  = totalTilt_;
    st.hfEnergy   = hfEnergy_;
    st.tapThreshold  = thrEff_;
    st.lastShiftDeg  = lastShiftDeg_;
    st.bodyDeviation = bodyDeviation_;
    st.tapSequence   = tapSeq_;
    st.bodyEpisodes  = episodeCount_;
    st.taps = taps_;
    st.patterns = patterns_;
    st.patternsWithdrawn = patternsWithdrawn_;
    st.bodyMovements = bodyMovements_;
    st.vibrationEvents = vibrationEvents_;
    st.shifts = shifts_;
    st.collapses = collapses_;
    st.knockRejections   = knockRejections_;
    st.patternRejections = patternRejections_;
    st.bodyRejections    = bodyRejections_;
    st.vibration = vibration_;
    st.rotating = (now - lastRotationMs_) < 500UL;
    st.freeFall = freeFall_ || collapsePending_;
    st.shiftPending = tiltChange_ >= SHIFT_THRESHOLD_DEG;
    st.bodyEpisodeActive = episodeActive_;
    st.calDegraded = cal_.degraded && !degradedCleared_;
    st.tapFlag  = tapFlagActive(now);
    st.bodyFlag = BODY_MOTION_ENABLED && bodySeen_ && (now - lastBodyMs_) < MOVEMENT_HOLD_MS;
    st.movementFlag = st.tapFlag || st.bodyFlag;
    st.shiftFlag    = shiftSeen_ && (now - lastShiftMs_) < ALERT_HOLD_MS;
    st.collapseFlag = collapseSeen_ && (now - lastCollapseMs_) < ALERT_HOLD_MS;
    st.lpiContribution = st.movementFlag ? IMU_LPI_WEIGHT : 0;
  }

  const CalibrationResult &calibration() const { return cal_; }

private:
  // ---------- ORIENTATION (Kalman roll / pitch) ----------
  void updateOrientation(float dt) {
    const bool  accelValid = fabsf(accelMag_ - cal_.accelMagRef) < KALMAN_ACCEL_GATE_G;
    const float accRoll  = atan2f(ay_, az_) * K_RAD2DEG;
    const float accPitch = atan2f(-ax_, sqrtf(ay_ * ay_ + az_ * az_)) * K_RAD2DEG;

    if (accelValid && ((accRoll < -90.0f && roll_ > 90.0f) || (accRoll > 90.0f && roll_ < -90.0f))) {
      kRoll_.setAngle(accRoll);
    } else {
      kRoll_.predict(gx_, dt);
      if (accelValid) kRoll_.correct(accRoll);
    }
    roll_ = kRoll_.angle();

    kPitch_.predict(fabsf(roll_) > 90.0f ? -gy_ : gy_, dt);
    if (accelValid) kPitch_.correct(accPitch);
    pitch_ = kPitch_.angle();

    gravityFromAngles(roll_, pitch_, gravityDir_);
  }

  // ---------- FREE FALL + IMPACT (secondary collapse) ----------
  void updateFreeFall(uint32_t now) {
    if (accelMag_ < FREEFALL_G) {
      if (!freeFall_) {
        freeFall_ = true;
        freeFallStartMs_ = now;
      }
    } else if (freeFall_) {
      freeFall_ = false;
      const uint32_t fallMs = now - freeFallStartMs_;
      if (fallMs >= FREEFALL_MIN_MS && !collapsePending_) {
        collapsePending_  = true;
        collapseFallMs_   = fallMs;
        impactPeak_       = accelMag_;
        impactDeadlineMs_ = now + IMPACT_WINDOW_MS;
        markDisturbance(now, REASON_IMPACT, 0.0f);
      }
    }

    if (collapsePending_) {
      if (accelMag_ > impactPeak_) impactPeak_ = accelMag_;
      if ((int32_t)(now - impactDeadlineMs_) >= 0) flushCollapse(now);
    }
  }

  void flushCollapse(uint32_t now) {
    if (!collapsePending_) return;
    collapsePending_ = false;
    collapses_++;
    collapseSeen_ = true;
    lastCollapseMs_ = now;
    markDisturbance(now, REASON_IMPACT, 0.0f);
    emit(IMU_EV_COLLAPSE, REASON_NONE, now, collapses_, (float)collapseFallMs_, impactPeak_);
  }

  // ---------- 32 ms BLOCK ----------
  void processBlock(uint32_t now) {
    if (!havePrev_) {
      for (uint8_t a = 0; a < 3; a++) {
        for (uint8_t i = 0; i < DWT_BLOCK; i++) prevBlock_[a][i] = block_[a][i];
      }
    }

    // ---------- SHIFT-INVARIANT DWT ENERGY ----------
    // The 16-sample window is evaluated at 8 offsets (previous + current
    // block), so the result does not depend on where a knock starts: the
    // strongest offset gives the burst energy, the mean gives the band split.
    float band[DWT_LEVELS] = {0.0f, 0.0f, 0.0f};
    float shiftTotal[DWT_SHIFTS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float d0[3][DWT_LEVELS][DWT_BLOCK / 2];
    for (uint8_t axis = 0; axis < 3; axis++) {
      float buf[2 * DWT_BLOCK];
      for (uint8_t i = 0; i < DWT_BLOCK; i++) {
        buf[i] = prevBlock_[axis][i];
        buf[DWT_BLOCK + i] = block_[axis][i];
      }
      for (uint8_t s = 0; s < DWT_SHIFTS; s++) {
        float d[DWT_LEVELS][DWT_BLOCK / 2];
        HaarDwt::decompose(&buf[DWT_BLOCK - s], d);
        for (uint8_t l = 0; l < DWT_LEVELS; l++) {
          for (uint8_t k = 0; k < HaarDwt::length(l); k++) {
            if (s == 0) d0[axis][l][k] = d[l][k];
            const float c = HaarDwt::shrink(d[l][k], lambdaEff_[axis][l]);
            band[l] += c * c;
            shiftTotal[s] += c * c;
          }
        }
      }
    }
    float maxTotal = 0.0f;
    for (uint8_t s = 0; s < DWT_SHIFTS; s++) {
      if (shiftTotal[s] > maxTotal) maxTotal = shiftTotal[s];
    }
    for (uint8_t l = 0; l < DWT_LEVELS; l++) band[l] /= DWT_SHIFTS;
    const float highEnergy  = band[0] + band[1];               // 62-250 Hz (mean)
    const float totalEnergy = highEnergy + band[2];            // 31-250 Hz (mean)
    hfEnergy_ = sqrtf(maxTotal);
    if (hfEnergy_ > hfPeak_) hfPeak_ = hfEnergy_;
    const bool above = hfEnergy_ > thrEff_;

    const float gyroMean     = blockGyroSum_ / DWT_BLOCK;
    const float accelMagMean = blockAccelMagSum_ / DWT_BLOCK;

    // ---------- TILT ----------
    tiltChange_ = Stats::angleBetween(gRef_, gravityDir_);
    totalTilt_  = Stats::angleBetween(gInitial_, gravityDir_);
    bodyDeviation_ = Stats::angleBetween(gBody_, gravityDir_);

    // ---------- ROTATION / SETTLING ----------
    if (gyroMean > ROTATION_DPS) {
      lastRotationMs_ = now;
      lastRotationDps_ = gyroMean;
      markDisturbance(now, REASON_HANDLING, gyroMean);
    }
    if (gyroMean > BODY_HANDLING_DPS) {
      lastBodyHandlingMs_ = now;
      lastBodyHandlingDps_ = gyroMean;
    }
    if (gyroMean > SETTLED_DPS || above || inRun_ || freeFall_ || collapsePending_) lastUnsettledMs_ = now;

    updateGyroZero(now, gyroMean, accelMagMean, above);
    updateBursts(now, above, highEnergy, totalEnergy);

    // ---------- RUN-TIME NOISE TRACKING (quiet blocks only) ----------
    if (!above && !inRun_ && !inTail_ && !vibration_ && gyroMean < SETTLED_DPS && !freeFall_ &&
        !collapsePending_ && (now - lastDisturbanceMs_) >= DISTURBANCE_HOLDOFF_MS) {
      trackNoise(now, d0);
    }

    updateTapSequence(now);
    if (BODY_MOTION_ENABLED) updateBodyMovement(now);
    checkStructuralShift(now);
    prevEnergy2_ = prevEnergy_;
    prevEnergy_ = hfEnergy_;
  }

  // ---------- GYRO ZERO-RATE: TRACKING AND SELF RE-ZERO ----------
  void updateGyroZero(uint32_t now, float gyroMean, float accelMagMean, bool above) {
    const bool restingAccel = fabsf(accelMagMean - cal_.accelMagRef) < 0.05f;
    if (gyroMean < SETTLED_DPS && !above && !inRun_ && !episodeActive_ &&
        bodyDeviation_ < 0.5f * BODY_ANGLE_DEG && restingAccel) {
      const float alpha = BLOCK_SECONDS / GYRO_BIAS_TAU_S;
      for (uint8_t i = 0; i < 3; i++) bias_[i] += alpha * (blockRawGyro_[i] / DWT_BLOCK - bias_[i]);
    }

    // The gyro reports a steady rate while the accelerometer direction does
    // not move: the zero-rate is wrong (e.g. turned during calibration).
    float accelDir[3] = {blockAccel_[0], blockAccel_[1], blockAccel_[2]};
    if (gyroMean >= SETTLED_DPS && !above && !inRun_ && !vibration_ && restingAccel && !freeFall_) {
      if (!rezeroActive_) {
        rezeroActive_ = true;
        rezeroStartMs_ = now;
        rezeroBlocks_ = 0;
        copy3(rezeroDir_, accelDir);
        for (uint8_t i = 0; i < 3; i++) rezeroSum_[i] = 0.0f;
      } else if (Stats::angleBetween(rezeroDir_, accelDir) > 0.2f) {
        rezeroActive_ = false;
        return;
      }
      for (uint8_t i = 0; i < 3; i++) rezeroSum_[i] += blockRawGyro_[i] / DWT_BLOCK;
      rezeroBlocks_++;
      if ((now - rezeroStartMs_) >= GYRO_REZERO_MS) {
        float err = 0.0f;
        for (uint8_t i = 0; i < 3; i++) {
          const float b = rezeroSum_[i] / rezeroBlocks_;
          err += (b - bias_[i]) * (b - bias_[i]);
          bias_[i] = b;
        }
        rezeroActive_ = false;
        lastRotationMs_ = now - DISTURBANCE_HOLDOFF_MS;
        emit(IMU_EV_GYRO_REZERO, REASON_NONE, now, 0, sqrtf(err), 0.0f);
      }
    } else {
      rezeroActive_ = false;
    }
  }

  // ---------- BURSTS: KNOCK CANDIDATES AND CONTINUOUS VIBRATION ----------
  // A burst ends when its energy falls below 25 % of its own peak, so a
  // ringing knock is measured by its decay, not by time above threshold.
  // A 3x jump after the energy has fallen starts a new burst (fast knocks).
  void updateBursts(uint32_t now, bool above, float highEnergy, float totalEnergy) {
    bool endRun = false, startRun = false;
    if (inRun_) {
      const bool onset = above && hfEnergy_ > ONSET_RATIO * prevEnergy_ && prevEnergy_ < ONSET_FLOOR_RATIO * runPeak_;
      const bool faded = !above || hfEnergy_ < BURST_END_RATIO * runPeak_;
      if (onset) {
        endRun = true;
        startRun = true;
      } else if (faded) {
        endRun = true;
      }
    } else if (above && (!inTail_ || hfEnergy_ > ONSET_RATIO * prevEnergy_)) {
      startRun = true;
    }

    if (endRun) {
      classifyBurst(now);
      inRun_ = false;
      inTail_ = above && !startRun;
      tailBlocks_ = 0;
    }
    if (startRun) {
      inRun_ = true;
      inTail_ = false;
      runBlocks_ = 0;
      runPeak_ = 0.0f;
      runHighEnergy_ = runTotalEnergy_ = 0.0f;
      runPre_ = prevEnergy_ < prevEnergy2_ ? prevEnergy_ : prevEnergy2_;
      runPeakIdx_ = 0;
      runStartSample_ = sampleIdx_ > 2 * DWT_BLOCK ? sampleIdx_ - 2 * DWT_BLOCK : 0;
    }
    if (inRun_) {
      if (runBlocks_ < RUN_HISTORY) runEnergy_[runBlocks_] = hfEnergy_;
      if (hfEnergy_ > runPeak_) {
        runPeak_ = hfEnergy_;
        runPeakIdx_ = runBlocks_;
      }
      if (runBlocks_ < 0xFFFF) runBlocks_++;
      runHighEnergy_  += highEnergy;
      runTotalEnergy_ += totalEnergy;
    } else if (inTail_) {
      if (!above) inTail_ = false;
      else if (hfEnergy_ >= TAIL_DECAY_RATIO * prevEnergy_ && tailBlocks_ < 0xFFFF) tailBlocks_++;
    }

    // Continuous-activity window: only runs longer than a knock, and
    // non-decaying tails, count toward ambient vibration.
    if (continuous_[contIdx_]) contCount_--;
    continuous_[contIdx_] = false;
    if (inRun_ && runBlocks_ > TAP_MAX_BLOCKS) {
      const uint8_t back = (runBlocks_ == TAP_MAX_BLOCKS + 1) ? TAP_MAX_BLOCKS : 0;
      for (uint8_t k = 1; k <= back; k++) {
        const uint8_t idx = (uint8_t)((contIdx_ + VIB_WINDOW_BLOCKS - k) % VIB_WINDOW_BLOCKS);
        if (!continuous_[idx]) {
          continuous_[idx] = true;
          contCount_++;
        }
      }
      continuous_[contIdx_] = true;
      contCount_++;
    } else if (inTail_ && tailBlocks_ > VIB_RUN_BLOCKS) {
      continuous_[contIdx_] = true;
      contCount_++;
    }
    contIdx_ = (uint8_t)((contIdx_ + 1) % VIB_WINDOW_BLOCKS);
    const float duty = (float)contCount_ / VIB_WINDOW_BLOCKS;

    const bool longRun = (inRun_ && runBlocks_ >= VIB_RUN_BLOCKS) || (inTail_ && tailBlocks_ >= VIB_RUN_BLOCKS);
    if (!vibration_ && (duty >= VIB_DUTY_ON || longRun)) {
      vibration_ = true;
      vibrationStartMs_ = now;
      vibrationEvents_++;
      withdrawRecentPattern(now);
      endSequence(now, REASON_VIBRATION, 0.0f);
      emit(IMU_EV_VIBRATION_ON, REASON_NONE, now, vibrationEvents_, duty * 100.0f,
           (inRun_ ? runBlocks_ : tailBlocks_) * BLOCK_SECONDS);
    } else if (vibration_ && !above && duty <= VIB_DUTY_OFF) {
      vibration_ = false;
      vibrationEndMs_ = now;
      emit(IMU_EV_VIBRATION_OFF, REASON_NONE, now, vibrationEvents_, (now - vibrationStartMs_) / 1000.0f, 0.0f);
    }
  }

  // Onset of the burst: peak of the change envelope, then back to where it
  // was last below half of that peak. Returns the rise time in ms.
  uint32_t burstOnset(uint32_t &onsetMs) const {
    uint32_t first = runStartSample_;
    if (sampleIdx_ - first > HP_RING) first = sampleIdx_ - HP_RING;
    uint32_t peakIdx = first;
    float peak = 0.0f;
    for (uint32_t i = first; i < sampleIdx_; i++) {
      if (hpEnv_[i % HP_RING] > peak) {
        peak = hpEnv_[i % HP_RING];
        peakIdx = i;
      }
    }
    uint32_t i = peakIdx;
    while (i > first && hpEnv_[(i - 1) % HP_RING] >= 0.5f * peak) i--;
    onsetMs = hpTime_[i % HP_RING];
    if (i == first) return 0xFFFF;          // never quiet before the peak: gradual
    return hpTime_[peakIdx % HP_RING] - onsetMs;
  }

  void classifyBurst(uint32_t now) {
    if (runBlocks_ > TAP_MAX_BLOCKS) {
      if (!vibration_) rejectKnock(now, REASON_TOO_LONG, (float)(runBlocks_ * BLOCK_MS));
      return;
    }
    uint32_t onsetMs = now;
    const uint32_t riseMs = burstOnset(onsetMs);
    const float hfShare = runTotalEnergy_ > 0.0f ? runHighEnergy_ / runTotalEnergy_ : 0.0f;
    float preLimit = PRE_SILENCE_RATIO * runPeak_;
    if (0.25f * thrEff_ > preLimit) preLimit = 0.25f * thrEff_;
    uint8_t flat = 0;
    const uint8_t stored = runBlocks_ < RUN_HISTORY ? (uint8_t)runBlocks_ : RUN_HISTORY;
    for (uint8_t k = 0; k < stored; k++) {
      if (runEnergy_[k] >= BUZZ_LEVEL * runPeak_) flat++;
    }

    if (hfShare < TAP_MIN_HF_RATIO) {
      rejectKnock(now, REASON_LOW_FREQUENCY, hfShare * 100.0f);
    } else if (runPre_ > preLimit || runPeakIdx_ > 1 || riseMs > KNOCK_MAX_RISE_MS) {
      rejectKnock(now, REASON_NO_ONSET, riseMs > 999 ? 999.0f : (float)riseMs);
    } else if (flat >= BUZZ_BLOCKS) {
      rejectKnock(now, REASON_BUZZ, (float)(flat * BLOCK_MS));
    } else if (vibration_) {
      rejectKnock(now, REASON_VIBRATION, 0.0f);
    } else if ((now - vibrationEndMs_) < VIB_HOLDOFF_MS) {
      rejectKnock(now, REASON_VIBRATION_HOLDOFF, (now - vibrationEndMs_) / 1000.0f);
    } else if (freeFall_ || collapsePending_) {
      rejectKnock(now, REASON_IMPACT, 0.0f);
    } else if ((now - lastDisturbanceMs_) < DISTURBANCE_HOLDOFF_MS) {
      rejectKnock(now, REASON_HANDLING, (now - lastDisturbanceMs_) / 1000.0f);
    } else {
      registerKnock(now, onsetMs, runPeak_);
    }
  }

  void rejectKnock(uint32_t now, RejectReason reason, float value) {
    knockRejections_++;
    emit(IMU_EV_KNOCK_REJECTED, reason, now, 0, value, 0.0f);
  }

  void registerKnock(uint32_t now, uint32_t peakMs, float amplitude) {
    expireSequence(now);
    if (tapSeq_ > 0 && (peakMs - lastTapPeakMs_) < TAP_MIN_INTERVAL_MS) {
      rejectKnock(now, REASON_ECHO, (float)(peakMs - lastTapPeakMs_));
      return;
    }
    if (tapSeq_ == 0) {
      tapSeqStartMs_ = now;
      copy3(gSeqStart_, gravityDir_);
      seqConfirmed_ = false;
      seqRefreshed_ = false;
      seqDeferred_ = false;
      seqMachine_ = false;
      knockStored_ = 0;
    }
    knockTimes_[knockHead_] = peakMs;
    knockAmps_[knockHead_] = amplitude;
    knockHead_ = (uint8_t)((knockHead_ + 1) % KNOCK_HISTORY);
    if (knockStored_ < KNOCK_HISTORY) knockStored_++;
    if (tapSeq_ < 0xFFFF) tapSeq_++;
    lastTapMs_ = now;
    lastTapPeakMs_ = peakMs;
    if (seqMachine_) {
      rejectKnock(now, REASON_PERIODIC, intervalCv_ * 100.0f);   // same machine, not a knock
      return;
    }
    taps_++;
    if (tapSeq_ == TAP_PATTERN_COUNT) countReachedMs_ = now;
    if (seqConfirmed_ || tapFlagActive(now)) {
      if (!seqConfirmed_) seqRefreshed_ = true;
      lastPatternMs_ = now;        // continued knocking keeps the flag alive
    }
    emit(IMU_EV_TAP, REASON_NONE, now, tapSeq_, amplitude, (seqConfirmed_ || seqRefreshed_) ? 1.0f : 0.0f);
    if (seqConfirmed_ && knockStored_ >= TAP_FAST_CONFIRM && knocksPeriodic()) {
      withdrawPattern(now, REASON_PERIODIC, intervalCv_ * 100.0f);
      seqConfirmed_ = false;
      seqMachine_ = true;
    }
  }

  // ---------- TAP PATTERN ----------
  void updateTapSequence(uint32_t now) {
    expireSequence(now);
    if (tapSeq_ < TAP_PATTERN_COUNT || seqConfirmed_ || seqMachine_) return;
    const bool quiet = (now - lastTapMs_) >= TAP_SETTLE_MS && (now - countReachedMs_) >= TAP_SETTLE_MS;
    const bool fast  = tapSeq_ >= TAP_FAST_CONFIRM;
    if (!quiet && !fast) return;

    // Metronomic impacts: with 6+ they are a machine; with fewer, wait for
    // more evidence (a person who stops after 3-5 knocks is confirmed when
    // the sequence ends).
    if (knocksPeriodic()) {
      if (knockStored_ >= TAP_FAST_CONFIRM) {
        seqMachine_ = true;
        patternRejections_++;
        emit(IMU_EV_PATTERN_REJECTED, REASON_PERIODIC, now, tapSeq_, intervalCv_ * 100.0f, 0.0f);
        return;
      }
      seqDeferred_ = true;
      return;
    }
    confirmSequence(now);
  }

  void confirmSequence(uint32_t now) {
    const float tilt = Stats::angleBetween(gSeqStart_, gravityDir_);
    if (vibration_) {
      endSequence(now, REASON_VIBRATION, 0.0f);
    } else if (freeFall_ || collapsePending_) {
      endSequence(now, REASON_IMPACT, 0.0f);
    } else if ((now - lastDisturbanceMs_) < DISTURBANCE_HOLDOFF_MS) {
      endSequence(now, REASON_HANDLING, lastRotationDps_);
    } else if (tilt > TAP_TILT_TOLERANCE_DEG) {
      endSequence(now, REASON_TILT, tilt);
    } else if (knocksBounce()) {
      endSequence(now, REASON_BOUNCE, 0.0f);
    } else {
      seqConfirmed_ = true;
      patterns_++;
      patternSeen_ = true;
      lastPatternMs_ = now;
      emit(IMU_EV_TAP_PATTERN, REASON_NONE, now, tapSeq_, (lastTapMs_ - tapSeqStartMs_) / 1000.0f,
           (float)IMU_LPI_WEIGHT);
    }
  }

  // Metronomic, constant-strength impacts (breaker, pump, beating motors):
  // every gap is a whole multiple of one base period (missed impacts allowed).
  bool knocksPeriodic() {
    const uint8_t n = knockStored_ < KNOCK_HISTORY ? knockStored_ : KNOCK_HISTORY;
    if (n < TAP_PATTERN_COUNT) return false;
    float intervals[KNOCK_HISTORY];
    float amps[KNOCK_HISTORY];
    const uint8_t first = (uint8_t)((knockHead_ + KNOCK_HISTORY - n) % KNOCK_HISTORY);
    float base = 1.0e9f;
    for (uint8_t i = 0; i < n; i++) {
      const uint8_t idx = (uint8_t)((first + i) % KNOCK_HISTORY);
      amps[i] = knockAmps_[idx];
      if (i > 0) {
        const uint8_t prev = (uint8_t)((first + i - 1) % KNOCK_HISTORY);
        intervals[i - 1] = (float)(knockTimes_[idx] - knockTimes_[prev]);
        if (intervals[i - 1] < base) base = intervals[i - 1];
      }
    }
    if (base <= 0.0f) return false;
    float num = 0.0f, den = 0.0f;
    for (uint8_t i = 0; i + 1 < n; i++) {
      const float m = floorf(intervals[i] / base + 0.5f);
      num += intervals[i] * m;
      den += m * m;
    }
    base = num / den;                       // least-squares base period
    float worst = 0.0f;
    for (uint8_t i = 0; i + 1 < n; i++) {
      const float m = floorf(intervals[i] / base + 0.5f);
      const float dev = fabsf(intervals[i] - m * base);
      if (dev > worst) worst = dev;
    }
    intervalCv_ = worst / base;
    float tolerance = PERIODIC_MAX_CV * base;
    if (tolerance < PERIODIC_MIN_TOL_MS) tolerance = PERIODIC_MIN_TOL_MS;
    return worst <= tolerance && Stats::cv(amps, n) < PERIODIC_MAX_AMP_CV;
  }

  // Debris bouncing after a fall: every gap and every impact shrinks.
  bool knocksBounce() const {
    const uint8_t n = knockStored_ < KNOCK_HISTORY ? knockStored_ : KNOCK_HISTORY;
    if (n < 3) return false;
    const uint8_t first = (uint8_t)((knockHead_ + KNOCK_HISTORY - n) % KNOCK_HISTORY);
    for (uint8_t i = 1; i < n; i++) {
      const uint8_t cur  = (uint8_t)((first + i) % KNOCK_HISTORY);
      const uint8_t prev = (uint8_t)((first + i - 1) % KNOCK_HISTORY);
      if (knockAmps_[cur] >= BOUNCE_RATIO * knockAmps_[prev]) return false;
      if (i >= 2) {
        const uint8_t prev2 = (uint8_t)((first + i - 2) % KNOCK_HISTORY);
        const float gap  = (float)(knockTimes_[cur] - knockTimes_[prev]);
        const float gap0 = (float)(knockTimes_[prev] - knockTimes_[prev2]);
        if (gap >= BOUNCE_RATIO * gap0) return false;
      }
    }
    return true;
  }

  void expireSequence(uint32_t now) {
    if (tapSeq_ > 0 && (now - lastTapMs_) > TAP_MAX_INTERVAL_MS) {
      if (seqDeferred_ && !seqMachine_ && !seqConfirmed_ && tapSeq_ >= TAP_PATTERN_COUNT) confirmSequence(now);
      endSequence(now, REASON_TOO_FEW, TAP_MAX_INTERVAL_MS / 1000.0f);
    }
  }

  // Ends the knock sequence; an unconfirmed one is reported as rejected.
  void endSequence(uint32_t now, RejectReason reason, float value) {
    if (tapSeq_ == 0) return;
    if (seqMachine_) {
      emit(IMU_EV_TAP_SEQUENCE_END, REASON_PERIODIC, now, tapSeq_, (lastTapMs_ - tapSeqStartMs_) / 1000.0f, 2.0f);
    } else if (seqConfirmed_ || (seqRefreshed_ && reason == REASON_TOO_FEW)) {
      emit(IMU_EV_TAP_SEQUENCE_END, REASON_NONE, now, tapSeq_, (lastTapMs_ - tapSeqStartMs_) / 1000.0f,
           seqConfirmed_ ? 0.0f : 1.0f);
    } else {
      patternRejections_++;
      emit(IMU_EV_PATTERN_REJECTED, reason, now, tapSeq_, value, 0.0f);
    }
    tapSeq_ = 0;
    seqConfirmed_ = false;
    seqRefreshed_ = false;
    seqDeferred_ = false;
    seqMachine_ = false;
    knockStored_ = 0;
  }

  bool tapFlagActive(uint32_t now) const {
    return patternSeen_ && (now - lastPatternMs_) < MOVEMENT_HOLD_MS;
  }

  // Knocks that turn into continuous vibration were machinery after all.
  void withdrawRecentPattern(uint32_t now) {
    if (patternSeen_ && (now - lastPatternMs_) < VIB_HOLDOFF_MS) {
      withdrawPattern(now, REASON_VIBRATION, (now - lastPatternMs_) / 1000.0f);
    }
  }

  void withdrawPattern(uint32_t now, RejectReason reason, float value) {
    if (!patternSeen_) return;
    patternSeen_ = false;
    patternsWithdrawn_++;
    patternRejections_++;
    emit(IMU_EV_PATTERN_WITHDRAWN, reason, now, tapSeq_, value, 0.0f);
  }

  // ---------- SLOW BODY MOVEMENT ----------
  // A reversible tilt that the accelerometer AND the gyro see: a trapped
  // person pushes the debris under the node and lets it return. Ground
  // motion tilts only the accelerometer reading; shaking swings the node
  // through its rest position; settling debris does not return.
  void updateBodyMovement(uint32_t now) {
    pruneEpisodes(now);
    RejectReason blocked = REASON_NONE;
    float blockedValue = 0.0f;
    if (vibration_) {
      blocked = REASON_VIBRATION;
    } else if (freeFall_ || collapsePending_) {
      blocked = REASON_IMPACT;
    } else if ((now - lastBodyHandlingMs_) < DISTURBANCE_HOLDOFF_MS) {
      blocked = REASON_HANDLING;
      blockedValue = lastBodyHandlingDps_;
    }
    if (blocked != REASON_NONE) lastBodyBlockMs_ = now;

    if (!episodeActive_) {
      if (blocked != REASON_NONE || (now - lastBodyBlockMs_) < BODY_HOLDOFF_MS) {
        // Re-learn the resting orientation quickly; never snap to a mid-swing sample.
        const float alpha = BLOCK_SECONDS / BODY_RELEARN_TAU_S;
        for (uint8_t i = 0; i < 3; i++) gBody_[i] += alpha * (gravityDir_[i] - gBody_[i]);
        normalise3(gBody_);
      } else if (bodyDeviation_ >= BODY_ANGLE_DEG) {
        startEpisode(now);
      } else {
        const float alpha = BLOCK_SECONDS / BODY_BASELINE_TAU_S;
        for (uint8_t i = 0; i < 3; i++) gBody_[i] += alpha * (gravityDir_[i] - gBody_[i]);
        normalise3(gBody_);
      }
      return;
    }

    storeEpisodeGyro();
    // A fast return toward rest is the release of the movement, not handling.
    const bool releasing = blocked == REASON_HANDLING && bodyDeviation_ < 0.7f * episodePeak_;
    if (blocked != REASON_NONE && !releasing) {
      cancelEpisode(now, blocked, blockedValue);
      return;
    }
    if (bodyDeviation_ >= 0.5f * BODY_ANGLE_DEG) episodeLastActiveMs_ = now;
    if (bodyDeviation_ > episodePeak_) episodePeak_ = bodyDeviation_;
    if (bodyDeviation_ >= BODY_ANGLE_DEG) {
      const float dot = (gravityDir_[0] - gBody_[0]) * episodeDir_[0] + (gravityDir_[1] - gBody_[1]) * episodeDir_[1] +
                        (gravityDir_[2] - gBody_[2]) * episodeDir_[2];
      if (dot < 0.0f) episodeOscillates_ = true;
      if (swingArmed_) {
        swingArmed_ = false;
        if (++episodeSwings_ > BODY_MAX_SWINGS) episodeOscillates_ = true;
      }
    } else if (bodyDeviation_ < 0.5f * BODY_ANGLE_DEG) {
      swingArmed_ = true;
    }
    const bool ended    = (now - episodeLastActiveMs_) >= BODY_GAP_MS;
    const bool timedOut = (now - episodeStartMs_) >= BODY_MAX_MS;
    if (ended || timedOut) finishEpisode(now, timedOut);
  }

  void startEpisode(uint32_t now) {
    episodeActive_ = true;
    episodeStartMs_ = now;
    episodeLastActiveMs_ = now;
    episodePeak_ = bodyDeviation_;
    copy3(gEpisodeStart_, gBody_);
    for (uint8_t i = 0; i < 3; i++) episodeDir_[i] = gravityDir_[i] - gBody_[i];
    episodeSwings_ = 1;
    swingArmed_ = false;
    episodeOscillates_ = false;
    for (uint8_t i = 0; i < 3; i++) episodeTheta_[i] = 0.0f;
    episodeGyroBlocks_ = 0;
    storeEpisodeGyro();
  }

  void integrateEpisodeGyro(float dt) {
    const float w[3] = {gx_, gy_, gz_};
    const float along = w[0] * gravityDir_[0] + w[1] * gravityDir_[1] + w[2] * gravityDir_[2];
    for (uint8_t i = 0; i < 3; i++) episodeTheta_[i] += (w[i] - along * gravityDir_[i]) * dt;
  }

  void storeEpisodeGyro() {
    if (episodeGyroBlocks_ >= EPISODE_BLOCKS) return;
    copy3(episodeGyro_[episodeGyroBlocks_], episodeTheta_);
    episodeGyroBlocks_++;
  }

  // Tilt seen by the gyro during the episode, with the straight line from
  // the first to the last sample removed (absorbs any residual bias).
  float episodeGyroExcursion() const {
    if (episodeGyroBlocks_ < 2) return 0.0f;
    const uint16_t last = episodeGyroBlocks_ - 1;
    float best = 0.0f;
    for (uint16_t k = 0; k <= last; k++) {
      const float f = (float)k / last;
      float m = 0.0f;
      for (uint8_t i = 0; i < 3; i++) {
        const float trend = episodeGyro_[0][i] + f * (episodeGyro_[last][i] - episodeGyro_[0][i]);
        const float v = episodeGyro_[k][i] - trend;
        m += v * v;
      }
      if (m > best) best = m;
    }
    return sqrtf(best);
  }

  void finishEpisode(uint32_t now, bool timedOut) {
    const uint32_t durationMs = (timedOut ? now : episodeLastActiveMs_) - episodeStartMs_;
    const float    netDeg = Stats::angleBetween(gEpisodeStart_, gravityDir_);
    const float    gyroDeg = episodeGyroExcursion();
    episodeActive_ = false;
    copy3(gBody_, gravityDir_);

    RejectReason reason = REASON_NONE;
    float value = 0.0f;
    if (episodeOscillates_) {
      reason = REASON_OSCILLATION;
      value = episodePeak_;
      lastBodyBlockMs_ = now;
    } else if (timedOut || netDeg > BODY_RETURN_RATIO * episodePeak_) {
      reason = REASON_SETTLING;
      value = netDeg;
    } else if (durationMs < BODY_MIN_MS) {
      reason = REASON_TOO_SHORT;
      value = durationMs / 1000.0f;
    } else if (episodePeak_ > BODY_MAX_PEAK_DEG) {
      reason = REASON_TOO_LARGE;
      value = episodePeak_;
    } else if (gyroDeg < BODY_GYRO_RATIO * episodePeak_) {
      reason = REASON_NO_ROTATION;
      value = gyroDeg;
    }
    if (reason != REASON_NONE) {
      bodyRejections_++;
      emit(IMU_EV_BODY_REJECTED, reason, now, episodeSwings_, value, episodePeak_);
      return;
    }

    if (bodySeen_ && (now - lastBodyMs_) < MOVEMENT_HOLD_MS) {
      lastBodyMs_ = now;    // movement continues: keep the flag alive
      emit(IMU_EV_BODY_EPISODE, REASON_NONE, now, 0, episodePeak_, durationMs / 1000.0f);
      return;
    }
    addEpisode(now);
    emit(IMU_EV_BODY_EPISODE, REASON_NONE, now, episodeCount_, episodePeak_, durationMs / 1000.0f);
    if (episodeCount_ >= BODY_EPISODES_REQUIRED) {
      bodyMovements_++;
      bodySeen_ = true;
      lastBodyMs_ = now;
      emit(IMU_EV_BODY_MOVEMENT, REASON_NONE, now, episodeCount_, (now - episodeTimes_[0]) / 1000.0f,
           (float)IMU_LPI_WEIGHT);
      episodeCount_ = 0;
    }
  }

  void cancelEpisode(uint32_t now, RejectReason reason, float value) {
    if (!episodeActive_) return;
    episodeActive_ = false;
    lastBodyBlockMs_ = now;
    bodyRejections_++;
    emit(IMU_EV_BODY_REJECTED, reason, now, 0, value, episodePeak_);
  }

  void addEpisode(uint32_t now) {
    if (episodeCount_ >= MAX_EPISODES) {
      for (uint8_t i = 1; i < MAX_EPISODES; i++) episodeTimes_[i - 1] = episodeTimes_[i];
      episodeCount_ = MAX_EPISODES - 1;
    }
    episodeTimes_[episodeCount_++] = now;
  }

  // Drops episodes older than the window; an unconfirmed one says why.
  void pruneEpisodes(uint32_t now) {
    if (episodeCount_ == 0 || (now - episodeTimes_[0]) <= BODY_WINDOW_MS) return;
    const uint8_t before = episodeCount_;
    uint8_t kept = 0;
    for (uint8_t i = 0; i < episodeCount_; i++) {
      if ((now - episodeTimes_[i]) <= BODY_WINDOW_MS) episodeTimes_[kept++] = episodeTimes_[i];
    }
    episodeCount_ = kept;
    bodyRejections_++;
    emit(IMU_EV_BODY_REJECTED, REASON_TOO_FEW, now, before, BODY_WINDOW_MS / 1000.0f, 0.0f);
  }

  // ---------- STRUCTURAL SHIFT ----------
  void checkStructuralShift(uint32_t now) {
    if (tiltChange_ < SHIFT_THRESHOLD_DEG || (now - lastUnsettledMs_) < SHIFT_SETTLE_MS || vibration_) return;
    shifts_++;
    shiftSeen_ = true;
    lastShiftMs_ = now;
    lastShiftDeg_ = tiltChange_;
    endSequence(now, REASON_SHIFT, lastShiftDeg_);
    cancelEpisode(now, REASON_SHIFT, lastShiftDeg_);
    episodeCount_ = 0;           // episodes leading into a shift were settling
    copy3(gRef_, gravityDir_);
    copy3(gBody_, gravityDir_);
    emit(IMU_EV_STRUCTURAL_SHIFT, REASON_NONE, now, shifts_, lastShiftDeg_, totalTilt_);
    tiltChange_ = 0.0f;
    bodyDeviation_ = 0.0f;
  }

  // ---------- RUN-TIME NOISE TRACKING ----------
  // Thresholds follow the quietest site noise seen since calibration (never
  // above the calibrated values), so a noisy start-up does not leave the
  // node deaf after the machinery stops.
  void initNoiseTracking(uint32_t now) {
    for (uint8_t a = 0; a < 3; a++) {
      for (uint8_t l = 0; l < DWT_LEVELS; l++) {
        noiseMedian_[a][l] = cal_.lambda[a][l] / (DWT_SOFT_K * MAD_TO_SIGMA);
        lambdaEff_[a][l] = cal_.lambda[a][l];
      }
    }
    thrEff_ = cal_.tapThreshold;
    quietBlocks_ = 0;
    reportedThr_ = cal_.tapThreshold;
    lastNoiseReportMs_ = now;
    degradedCleared_ = false;
  }

  void trackNoise(uint32_t now, float d0[3][DWT_LEVELS][DWT_BLOCK / 2]) {
    const float floorMedian = DWT_MIN_LAMBDA_G / (DWT_SOFT_K * MAD_TO_SIGMA);
    double pooledSq = 0.0, pooledN = 0.0;
    for (uint8_t a = 0; a < 3; a++) {
      for (uint8_t l = 0; l < DWT_LEVELS; l++) {
        float m = noiseMedian_[a][l];
        for (uint8_t k = 0; k < HaarDwt::length(l); k++) {
          m *= (fabsf(d0[a][l][k]) > m) ? (1.0f + NOISE_TRACK_STEP) : (1.0f - NOISE_TRACK_STEP);
        }
        if (m < floorMedian) m = floorMedian;
        noiseMedian_[a][l] = m;
        float lambda = DWT_SOFT_K * MAD_TO_SIGMA * m;
        if (lambda < DWT_MIN_LAMBDA_G) lambda = DWT_MIN_LAMBDA_G;
        if (lambda > cal_.lambda[a][l]) lambda = cal_.lambda[a][l];
        lambdaEff_[a][l] = lambda;
        const float sigma = lambda / DWT_SOFT_K;
        pooledSq += (double)HaarDwt::length(l) * sigma * sigma;
        pooledN  += HaarDwt::length(l);
      }
    }
    float thr = TAP_NOISE_K * (float)sqrt(pooledSq / pooledN);
    if (thr < TAP_MIN_THRESHOLD_G) thr = TAP_MIN_THRESHOLD_G;
    if (thr > cal_.tapThreshold) thr = cal_.tapThreshold;
    thrEff_ = thr;
    if (quietBlocks_ < 0xFFFF) quietBlocks_++;

    if (quietBlocks_ >= NOISE_SETTLE_BLOCKS && (now - lastNoiseReportMs_) >= NOISE_REPORT_MS &&
        thrEff_ < 0.8f * reportedThr_) {
      bool restored = false;
      if (cal_.degraded && !degradedCleared_ && thrEff_ <= 0.5f * cal_.tapThreshold) {
        degradedCleared_ = true;
        restored = true;
      }
      emit(IMU_EV_NOISE_UPDATE, REASON_NONE, now, restored ? 1 : 0, thrEff_, reportedThr_);
      reportedThr_ = thrEff_;
      lastNoiseReportMs_ = now;
    }
  }

  void markDisturbance(uint32_t now, RejectReason reason, float value) {
    lastDisturbanceMs_ = now;
    endSequence(now, reason, value);
  }

  // Reports what a reset interrupts (R2: nothing ends silently).
  void closeActivity(uint32_t now, RejectReason reason) {
    endSequence(now, reason, 0.0f);
    cancelEpisode(now, reason, 0.0f);
    if (vibration_) {
      vibration_ = false;
      vibrationEndMs_ = now;
      emit(IMU_EV_VIBRATION_OFF, REASON_NONE, now, vibrationEvents_, (now - vibrationStartMs_) / 1000.0f, 0.0f);
    }
  }

  void resetDynamicState(uint32_t now) {
    blockIdx_ = 0;
    blockGyroSum_ = blockAccelMagSum_ = 0.0f;
    for (uint8_t i = 0; i < HP_WINDOW; i++) hpWindow_[i] = 0.0f;
    for (uint8_t i = 0; i < 3; i++) {
      blockRawGyro_[i] = 0.0f;
      blockAccel_[i] = 0.0f;
    }
    havePrev_ = false;
    hpPrimed_ = false;
    for (uint8_t i = 0; i < VIB_WINDOW_BLOCKS; i++) continuous_[i] = false;
    contIdx_ = 0;
    contCount_ = 0;
    inRun_ = false;
    inTail_ = false;
    runBlocks_ = 0;
    tailBlocks_ = 0;
    runPeak_ = 0.0f;
    runHighEnergy_ = runTotalEnergy_ = 0.0f;
    prevEnergy_ = prevEnergy2_ = 0.0f;
    hfEnergy_ = 0.0f;
    vibration_ = false;
    vibrationEndMs_ = now - VIB_HOLDOFF_MS;
    tapSeq_ = 0;
    seqConfirmed_ = false;
    seqRefreshed_ = false;
    seqDeferred_ = false;
    seqMachine_ = false;
    knockStored_ = 0;
    lastRotationMs_ = now - DISTURBANCE_HOLDOFF_MS;
    lastBodyHandlingMs_ = now - DISTURBANCE_HOLDOFF_MS;
    lastUnsettledMs_ = now;
    rezeroActive_ = false;
    freeFall_ = false;
    collapsePending_ = false;
    episodeActive_ = false;
    episodeCount_ = 0;
    copy3(gBody_, gravityDir_);
    bodyDeviation_ = 0.0f;
  }

  void emit(ImuEventType type, RejectReason reason, uint32_t now, uint32_t count, float v1, float v2) {
    if (handler_ == nullptr) return;
    const ImuEvent ev = {type, reason, now, count, v1, v2};
    handler_(ev);
  }

  static void copy3(float *dst, const float *src) {
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
  }

  static void normalise3(float *v) {
    const float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (n < 1.0e-6f) return;
    v[0] /= n;
    v[1] /= n;
    v[2] /= n;
  }

  static void gravityFromAngles(float rollDeg, float pitchDeg, float *g) {
    const float r = rollDeg / K_RAD2DEG;
    const float p = pitchDeg / K_RAD2DEG;
    g[0] = -sinf(p);
    g[1] = cosf(p) * sinf(r);
    g[2] = cosf(p) * cosf(r);
  }

  CalibrationResult cal_ = {};
  ImuEventHandler   handler_ = nullptr;
  KalmanAngle       kRoll_, kPitch_;

  float bias_[3] = {0.0f, 0.0f, 0.0f};
  float ax_ = 0.0f, ay_ = 0.0f, az_ = 1.0f, accelMag_ = 1.0f;
  float gx_ = 0.0f, gy_ = 0.0f, gz_ = 0.0f;
  float roll_ = 0.0f, pitch_ = 0.0f;
  float gravityDir_[3]    = {0.0f, 0.0f, 1.0f};
  float gRef_[3]          = {0.0f, 0.0f, 1.0f};
  float gInitial_[3]      = {0.0f, 0.0f, 1.0f};
  float gSeqStart_[3]     = {0.0f, 0.0f, 1.0f};
  float gBody_[3]         = {0.0f, 0.0f, 1.0f};
  float gEpisodeStart_[3] = {0.0f, 0.0f, 1.0f};
  float tiltChange_ = 0.0f, totalTilt_ = 0.0f, bodyDeviation_ = 0.0f;

  // block buffers
  float   block_[3][DWT_BLOCK];
  float   prevBlock_[3][DWT_BLOCK];
  bool    havePrev_ = false;
  uint8_t blockIdx_ = 0;
  float   blockGyroSum_ = 0.0f, blockAccelMagSum_ = 0.0f;
  float   blockRawGyro_[3] = {0.0f, 0.0f, 0.0f};
  float   blockAccel_[3] = {0.0f, 0.0f, 0.0f};
  float   lastAccel_[3] = {0.0f, 0.0f, 0.0f};
  bool    hpPrimed_ = false;
  float   hpWindow_[HP_WINDOW] = {};
  float   hpEnv_[HP_RING] = {};
  uint32_t hpTime_[HP_RING] = {};
  uint32_t sampleIdx_ = 0;
  float   hfEnergy_ = 0.0f, hfPeak_ = 0.0f, prevEnergy_ = 0.0f, prevEnergy2_ = 0.0f;

  // noise tracking
  float    noiseMedian_[3][DWT_LEVELS];
  float    lambdaEff_[3][DWT_LEVELS];
  float    thrEff_ = TAP_MIN_THRESHOLD_G, reportedThr_ = TAP_MIN_THRESHOLD_G;
  uint16_t quietBlocks_ = 0;
  uint32_t lastNoiseReportMs_ = 0;
  bool     degradedCleared_ = false;

  // gyro re-zero
  bool     rezeroActive_ = false;
  uint32_t rezeroStartMs_ = 0;
  uint16_t rezeroBlocks_ = 0;
  float    rezeroDir_[3] = {0.0f, 0.0f, 1.0f};
  float    rezeroSum_[3] = {0.0f, 0.0f, 0.0f};

  // bursts and vibration
  bool     inRun_ = false, inTail_ = false;
  uint16_t runBlocks_ = 0, tailBlocks_ = 0;
  float    runPeak_ = 0.0f, runPre_ = 0.0f;
  uint16_t runPeakIdx_ = 0;
  uint32_t runStartSample_ = 0;
  float    runHighEnergy_ = 0.0f, runTotalEnergy_ = 0.0f;
  float    runEnergy_[RUN_HISTORY] = {};
  bool     continuous_[VIB_WINDOW_BLOCKS] = {};
  uint8_t  contIdx_ = 0, contCount_ = 0;
  bool     vibration_ = false;
  uint32_t vibrationStartMs_ = 0, vibrationEndMs_ = 0;

  // knock sequence
  uint16_t tapSeq_ = 0;
  bool     seqConfirmed_ = false, seqRefreshed_ = false, seqDeferred_ = false, seqMachine_ = false;
  uint32_t tapSeqStartMs_ = 0, lastTapMs_ = 0, lastTapPeakMs_ = 0, countReachedMs_ = 0;
  uint32_t knockTimes_[KNOCK_HISTORY] = {};
  float    knockAmps_[KNOCK_HISTORY] = {};
  uint8_t  knockHead_ = 0, knockStored_ = 0;
  float    intervalCv_ = 1.0f;

  // body movement
  bool     episodeActive_ = false;
  uint32_t episodeStartMs_ = 0, episodeLastActiveMs_ = 0;
  float    episodePeak_ = 0.0f;
  float    episodeDir_[3] = {0.0f, 0.0f, 0.0f};
  uint8_t  episodeSwings_ = 0;
  bool     swingArmed_ = false, episodeOscillates_ = false;
  float    episodeTheta_[3] = {0.0f, 0.0f, 0.0f};
  float    episodeGyro_[EPISODE_BLOCKS][3];
  uint16_t episodeGyroBlocks_ = 0;
  uint32_t episodeTimes_[MAX_EPISODES] = {};
  uint8_t  episodeCount_ = 0;

  // disturbances
  uint32_t lastRotationMs_ = 0, lastDisturbanceMs_ = 0, lastUnsettledMs_ = 0;
  uint32_t lastBodyHandlingMs_ = 0, lastBodyBlockMs_ = 0;
  float    lastRotationDps_ = 0.0f, lastBodyHandlingDps_ = 0.0f;

  // free fall
  bool     freeFall_ = false, collapsePending_ = false;
  uint32_t freeFallStartMs_ = 0, collapseFallMs_ = 0, impactDeadlineMs_ = 0;
  float    impactPeak_ = 0.0f;

  // counters and alerts
  uint32_t taps_ = 0, patterns_ = 0, patternsWithdrawn_ = 0, bodyMovements_ = 0;
  uint32_t vibrationEvents_ = 0, shifts_ = 0, collapses_ = 0;
  uint32_t knockRejections_ = 0, patternRejections_ = 0, bodyRejections_ = 0;
  bool     patternSeen_ = false, bodySeen_ = false, shiftSeen_ = false, collapseSeen_ = false;
  uint32_t lastPatternMs_ = 0, lastBodyMs_ = 0, lastShiftMs_ = 0, lastCollapseMs_ = 0;
  float    lastShiftDeg_ = 0.0f;
};
// ------------- END OF IMU ENGINE -------------

// --------------------------- TAG EVENTS (radar, CO2, fusion) ---------------------------
enum TagEventType : uint8_t {
  TEV_RADAR_FOUND,                   // count = firmware major, v1 = minor, v2 = bugfix
  TEV_RADAR_CONFIGURED,              // count = max gate, v1 = engineering mode (1/0), v2 = gates written (1/0)
  TEV_RADAR_MISSING,                 // count = attempt
  TEV_RADAR_FAULT,                   // count = fault number
  TEV_RADAR_RECOVERED,               // count = recovery number
  TEV_RADAR_RESOLUTION,              // radar was at 0.2 m gates: set back to 0.75 m and restarted
  TEV_PRESENCE_ON,                   // v1 = distance m, v2 = seconds followed, count = 1 moving / 2 still / 3 both,
                                     //   + 4 when seen only in the per-gate energies
  TEV_PRESENCE_OFF,                  // v1 = seconds present
  TEV_PRESENCE_REJECTED,             // reason, v1 / v2 per reason
  TEV_BREATHING_ON,                  // v1 = breaths/min, v2 = rhythm quality, count = gate
  TEV_BREATHING_OFF,                 // v1 = seconds the rhythm was held
  TEV_CO2_FOUND,                     // count = serial (low 32 bits)
  TEV_CO2_MISSING,                   // count = attempt
  TEV_CO2_FAULT,                     // count = fault number
  TEV_CO2_RECOVERED,                 // count = recovery number
  TEV_CO2_READY,                     // warm-up finished, v1 = ppm
  TEV_CO2_RISE_ON,                   // v1 = ppm/min, v2 = ppm risen, v3 = seconds
  TEV_CO2_RISE_OFF,                  // v1 = peak ppm, v2 = seconds held
  TEV_CO2_REJECTED,                  // reason, v1 / v2 per reason
  TEV_CO2_BAND,                      // count = new band, v1 = ppm
  TEV_TAG_STATE,                     // count = new TagState, v1 = hold-off seconds
  TEV_ALERT_ON,                      // count = LPI, v1 = component bit mask, v2 = radar distance m
  TEV_ALERT_OFF,                     // v1 = seconds the alert was active; reason TR_NONE = LPI low, TR_HANDLED
  TEV_FUSION_IGNORED,                // reason, v1 per reason
  TEV_LOC_READY,                     // Wi-Fi started for ranging, count = channel, v1 = calibrated anchors
  TEV_LOC_WIFI_FAIL,                 // Wi-Fi or ESP-NOW could not start
  TEV_LOC_ANCHORS,                   // anchors found changed: count = now, v1 = before
  TEV_LOC_DUPLICATE,                 // two anchors share a number: count = id
  TEV_LOC_FIX_ON,                    // position found: v1 = x m, v2 = y m, v3 = +/- m, count = anchors used
  TEV_LOC_FIX_LOST,                  // no position for LOC_FIX_MAX_AGE_MS; count = 1: tag being moved
  TEV_LOC_OUTLIER,                   // anchor left out (blocked path): count = id, v1 = its residual m
  TEV_LOC_CAL_DONE,                  // calibration point saved: count = anchor id, v1 = measured m, v2 = true m, v3 = points
  TEV_LOC_CAL_MODEL,                 // count = id | points << 8 | 0x1000 if the slope was dropped; v1 = a, v2 = b m, v3 = fit error m
  TEV_LOC_CAL_CLEARED,               // count = anchor id, 0 = all
  TEV_LOC_CAL_FAILED                 // count = anchor id, v1 = ranges obtained
};

enum TagReason : uint8_t {
  TR_NONE,
  TR_TRANSIENT,                      // radar target present only briefly (v1 = s, v2 = m)
  TR_WALKING,                        // radar target moved through the range (v1 = m moved, v2 = s)
  TR_INTERMITTENT,                   // radar target seen in too few frames (v1 = %)
  TR_PUFF,                           // isolated breath puff on the CO2 sensor (v1 = ppm jump)
  TR_SHORT_RISE,                     // CO2 rise ended before it was sustained (v1 = s, v2 = ppm)
  TR_WEAK_RISE,                      // CO2 rise long enough but too small or decaying (v1 = s, v2 = ppm)
  TR_PASSERBY,                       // CO2 rise waits: people passed the tag (v1 = s ago, v2 = s to wait)
  TR_HANDLED,                        // alert cleared because the tag was picked up / moved
  TR_HOLDOFF,                        // evidence arrived before the tag was armed
  TR_STALE_MOVEMENT,                 // IMU movement flag started before arming
  TR_TAP_GROUP,                      // one tap group: IMU points wait for another (count = groups, v1 = window s)
  TR_TAP_VIBRATION                   // tap group ignored: vibration ended v1 s ago
};

struct TagEvent {
  TagEventType type;
  TagReason    reason;
  uint32_t     timeMs;
  uint32_t     count;
  float        value1, value2, value3;
};

typedef void (*TagEventHandler)(const TagEvent &event);

// Milliseconds from t to now; 0 if t is (slightly) in the future, e.g. a
// time stamped by another task just after `now` was read. (A class member,
// so the Arduino IDE does not insert function prototypes up here.)
struct Elapsed {
  static uint32_t ms(uint32_t now, uint32_t t) { return (int32_t)(now - t) > 0 ? now - t : 0; }
};

// =============================== RADAR ENGINE ===============================
// HLK-LD2410C 24 GHz FMCW radar. Report frames arrive about 10 times per second.
// Gate n covers n x 0.75 m; engineering mode adds the energy of every gate.
static const uint8_t  RADAR_GATES        = 9;      // gates 0..8
static const uint16_t RADAR_GATE_CM      = 75;
static const uint8_t  RADAR_SLOTS        = (uint8_t)(RADAR_CONFIRM_MS / 100UL);  // 100 ms presence slots
static const uint8_t  BREATH_FS_HZ       = 5;      // energy resampled to 5 Hz
static const uint16_t BREATH_SAMPLES     = (uint16_t)(BREATH_WINDOW_S * BREATH_FS_HZ);
static const uint16_t BREATH_HP_HALF     = (uint16_t)(5 * BREATH_FS_HZ);         // 10 s moving-average high-pass
static const uint8_t  BREATH_MIN_LAG     = (uint8_t)((60.0f * BREATH_FS_HZ) / BREATH_MAX_BPM);
static const uint8_t  BREATH_MAX_LAG     = (uint8_t)((60.0f * BREATH_FS_HZ) / BREATH_MIN_BPM + 0.5f);
static const uint32_t BREATH_PERIOD_MS   = 1000UL / BREATH_FS_HZ;
// Gate i covers i x 0.75 m to (i + 1) x 0.75 m: the last gate wholly inside the range.
static const uint8_t  RADAR_LAST_GATE    = (uint8_t)((RADAR_RANGE_CM - 1) / RADAR_GATE_CM);
static const uint8_t  RADAR_MIN_GATE_ENERGY = 10;  // weaker gate energy is treated as empty

static_assert(RADAR_MAX_GATE >= 2 && RADAR_MAX_GATE <= 8, "RADAR_MAX_GATE must be 2..8");
static_assert(RADAR_LAST_GATE <= RADAR_MAX_GATE && RADAR_LAST_GATE < RADAR_GATES,
              "RADAR_RANGE_CM must lie inside the radar's gates");
static_assert(RADAR_SLOTS >= 20 && RADAR_SLOTS <= 250, "RADAR_CONFIRM_MS must be 2-25 s");
static_assert(BREATH_MAX_LAG + 2 < BREATH_SAMPLES / 2, "breathing window too short for the slowest rate");

enum RadarTarget : uint8_t {
  RADAR_NONE       = 0x00,
  RADAR_MOVING     = 0x01,
  RADAR_STATIONARY = 0x02,
  RADAR_BOTH       = 0x03
};

struct RadarFrame {
  uint8_t  target;                   // RadarTarget bits
  uint16_t movingCm, stillCm, detectCm;
  uint8_t  movingEnergy, stillEnergy;
  bool     engineering;              // per-gate energies valid
  uint8_t  maxMovingGate, maxStillGate;
  uint8_t  gateMoving[RADAR_GATES];
  uint8_t  gateStill[RADAR_GATES];
};

struct RadarStatus {
  bool     frameSeen, engineering;
  uint8_t  target;
  uint16_t movingCm, stillCm;
  uint8_t  movingEnergy, stillEnergy;
  uint8_t  gateMoving[RADAR_GATES], gateStill[RADAR_GATES];
  bool     inRange;                  // a target inside the range in the latest frame
  bool     tracking;                 // a candidate target is being followed
  float    trackSeconds, trackDistM, duty;
  bool     presence;                 // confirmed, stable presence      -> LPI presence points
  bool     presenceHeld;             // ... held, no return for more than 1 s (heldSeconds)
  bool     fromGates;                // ... seen only in the per-gate energies (chip reports no target)
  float    heldSeconds;
  bool     breathing;                // breathing rhythm confirmed      -> LPI breathing points
  float    breathBpm, breathQuality, presenceSeconds;
  uint8_t  breathGate, breathBurstPct;   // gate followed, % of the last window bridged (movement)
  bool     passerBySeen;
  uint32_t lastPasserByMs;
  bool     movedSeen;                // a confirmed target moved >= RADAR_WALK_CM (people moving near the tag)
  uint32_t lastMovedMs;
  uint32_t frames, presences, breathings, rejections, passerBys;
};

class RadarDetector {
public:
  void setEventHandler(TagEventHandler handler) { handler_ = handler; }

  // The radar's own stationary thresholds per gate (read from the module).
  void setStillThresholds(const uint8_t *th) {
    for (uint8_t i = 0; i < RADAR_GATES; i++) stillThreshold_[i] = th[i];
  }

  // Forgets every target (sensor fault or reconfiguration).
  void reset(uint32_t now) {
    if (pendingPasserBy_) markPasserBy(pendingPasserByMs_);
    pendingPasserBy_ = false;
    if (presence_) endPresence(now);
    tracking_ = false;
    reacquired_ = false;
    presence_ = false;
    inRange_ = false;
    frameSeen_ = false;
    clearSlots(now);
    breathReset();
  }

  void addFrame(const RadarFrame &f, uint32_t now) {
    uint32_t dt = frameSeen_ ? Elapsed::ms(now, lastFrameMs_) : 100UL;
    if (dt > 1000UL) dt = 1000UL;
    frame_ = f;
    frameSeen_ = true;
    lastFrameMs_ = now;
    frames_++;
    advanceSlots(now);

    uint16_t stillCm = 0, movingCm = 0;
    bool still = (f.target & RADAR_STATIONARY) && stationaryDistance(f, stillCm) && stillCm <= RADAR_RANGE_CM;
    // The chip may not report a motionless person it never saw move (a victim
    // already present at power-up). Its per-gate stationary energies above
    // its own thresholds are therefore checked here as well.
    bool fromGates = false;
    if (!still && f.engineering) still = fromGates = stillFromGates(f, stillCm);
    const bool moving = (f.target & RADAR_MOVING) && movingDistance(f, movingCm) && movingCm <= RADAR_RANGE_CM;
    inRange_ = moving || still;
    if (inRange_) gateOnly_ = fromGates && !moving;
    if (presence_) {
      // A moving target more than a gate away from where the person was
      // confirmed: they are getting up and leaving (or someone else walks
      // by), so a later loss of evidence is not bridged by the long hold.
      if (moving && fabsf((float)movingCm - presenceCm_) > RADAR_GATE_CM) leaving_ = true;
      else if (still && fabsf((float)stillCm - presenceCm_) <= RADAR_GATE_CM) leaving_ = false;
    }
    if (inRange_) {
      const float d = still ? (float)stillCm : (float)movingCm;
      markSlot();
      if (!tracking_) {
        // Back at the same spot soon after a presence ended: the same person,
        // whose return faded - not someone passing the tag.
        reacquired_ = presenceEnded_ && Elapsed::ms(now, presenceEndMs_) <= RADAR_REACQUIRE_MS &&
                      fabsf(d - presenceEndCm_) <= RADAR_GATE_CM;
        startTrack(d, now);
      } else {
        followTrack(d, dt, now);
      }
      if (moving) trackMovingFrames_++;
      lastSeenMs_ = now;
    }
    if (f.engineering && tracking_) selectBreathGate(f, now);
  }

  // Timeouts, presence confirmation and breathing analysis. Call at >= 10 Hz.
  void tick(uint32_t now) {
    advanceSlots(now);
    if (tracking_) {
      const uint32_t lostAfter = (presence_ && !leaving_) ? RADAR_HOLD_MS : RADAR_LOST_MS;
      if (Elapsed::ms(now, lastSeenMs_) > lostAfter) {
        endTrack(now);
      } else if (!presence_ && Elapsed::ms(now, trackStartMs_) >= RADAR_CONFIRM_MS) {
        const float duty = slotDuty();
        if (duty >= RADAR_MIN_DUTY) {
          presence_ = true;
          presenceStartMs_ = now;
          presenceCm_ = distEma_;
          leaving_ = false;
          pendingPasserBy_ = false;      // the person who walked in stayed: not a passer-by
          presences_++;
          emit(TEV_PRESENCE_ON, TR_NONE, now, (frame_.target & RADAR_BOTH) | (gateOnly_ ? 4u : 0u),
               distEma_ / 100.0f, Elapsed::ms(now, trackStartMs_) / 1000.0f);
        }
      }
    }
    sampleBreath(now);
  }

  void getStatus(uint32_t now, RadarStatus &st) const {
    st.frameSeen = frameSeen_;
    st.engineering = frameSeen_ && frame_.engineering;
    st.target = frameSeen_ ? frame_.target : (uint8_t)RADAR_NONE;
    st.movingCm = frame_.movingCm;
    st.stillCm = frame_.stillCm;
    st.movingEnergy = frame_.movingEnergy;
    st.stillEnergy = frame_.stillEnergy;
    for (uint8_t i = 0; i < RADAR_GATES; i++) {
      st.gateMoving[i] = frame_.gateMoving[i];
      st.gateStill[i] = frame_.gateStill[i];
    }
    st.inRange = inRange_;
    st.tracking = tracking_;
    st.trackSeconds = tracking_ ? Elapsed::ms(now, trackStartMs_) / 1000.0f : 0.0f;
    st.trackDistM = tracking_ ? distEma_ / 100.0f : 0.0f;
    st.duty = slotDuty();
    st.presence = presence_;
    st.presenceSeconds = presence_ ? Elapsed::ms(now, presenceStartMs_) / 1000.0f : 0.0f;
    st.presenceHeld = presence_ && Elapsed::ms(now, lastSeenMs_) > 1000UL;
    st.heldSeconds = st.presenceHeld ? Elapsed::ms(now, lastSeenMs_) / 1000.0f : 0.0f;
    st.fromGates = presence_ && gateOnly_;
    st.breathing = breathing_;
    st.breathBpm = breathBpm_;
    st.breathQuality = lastQuality_;
    st.breathGate = breathGate_;
    st.breathBurstPct = (uint8_t)(lastBurst_ * 100UL / BREATH_SAMPLES);
    st.passerBySeen = passerBySeen_;
    st.lastPasserByMs = lastPasserByMs_;
    st.movedSeen = movedSeen_;
    st.lastMovedMs = lastMovedMs_;
    st.frames = frames_;
    st.presences = presences_;
    st.breathings = breathings_;
    st.rejections = rejections_;
    st.passerBys = passerBys_;
  }

private:
  // ---------- TARGET DISTANCE ----------
  // Some firmware reports a stationary target with its distance field at 0
  // (or at a value whose gate holds no energy). In engineering mode the
  // strongest stationary gate is used instead - including gates beyond the
  // range, so a person standing just outside it is not pulled inside by the
  // energy that leaks into the neighbouring gate.
  static uint8_t strongestStillGate(const RadarFrame &f) {
    const uint8_t last = f.maxStillGate < RADAR_GATES ? f.maxStillGate : RADAR_GATES - 1;
    uint8_t best = 0xFF;
    for (uint8_t g = 2; g <= last; g++) {            // gates 0-1 carry no stationary energy
      if (f.gateStill[g] >= RADAR_MIN_GATE_ENERGY && (best == 0xFF || f.gateStill[g] > f.gateStill[best])) best = g;
    }
    return best;
  }

  static bool stationaryDistance(const RadarFrame &f, uint16_t &cm) {
    cm = f.stillCm;
    if (f.engineering) {
      const uint8_t best = strongestStillGate(f);
      const uint8_t reported = (uint8_t)(cm / RADAR_GATE_CM);
      const bool reportedOk = cm > 0 && reported >= 2 && reported < RADAR_GATES &&
                              (best == 0xFF || f.gateStill[reported] * 2 >= f.gateStill[best]);
      if (reportedOk) return true;
      if (best != 0xFF) {
        cm = (uint16_t)(best * RADAR_GATE_CM + RADAR_GATE_CM / 2);
        return true;
      }
      return cm > 0 && cm < 2 * RADAR_GATE_CM;      // close target: gates 0-1 have no stationary energy
    }
    if (cm == 0) cm = f.detectCm != 0 ? f.detectCm : f.movingCm;    // basic mode: best available
    return true;
  }

  bool stillFromGates(const RadarFrame &f, uint16_t &cm) const {
    const uint8_t best = strongestStillGate(f);
    if (best == 0xFF || best > RADAR_LAST_GATE) return false;      // nothing, or strongest beyond the range
    const uint8_t th = stillThreshold_[best] > RADAR_MIN_GATE_ENERGY ? stillThreshold_[best] : RADAR_MIN_GATE_ENERGY;
    if (f.gateStill[best] <= th) return false;
    cm = (uint16_t)(best * RADAR_GATE_CM + RADAR_GATE_CM / 2);
    return true;
  }

  static bool movingDistance(const RadarFrame &f, uint16_t &cm) {
    cm = f.movingCm != 0 ? f.movingCm : f.detectCm;
    return true;
  }

  // ---------- TARGET TRACK ----------
  // A victim stays at one distance; a rescuer walks through the range or
  // passes by in a few seconds. Presence needs RADAR_CONFIRM_MS of stable,
  // near-continuous detection.
  void startTrack(float d, uint32_t now) {
    tracking_ = true;
    leaving_ = false;
    trackStartMs_ = now;
    lastSeenMs_ = now;
    distEma_ = d;
    distMin_ = distMax_ = d;
    trackFrames_ = 1;
    trackMovingFrames_ = 0;
    clearSlots(now);
    markSlot();
  }

  void followTrack(float d, uint32_t dt, uint32_t now) {
    trackFrames_++;
    const float alpha = (float)dt / ((float)dt + RADAR_DIST_TAU_MS);
    distEma_ += alpha * (d - distEma_);
    if (distEma_ < distMin_) distMin_ = distEma_;
    if (distEma_ > distMax_) distMax_ = distEma_;
    if (distMax_ - distMin_ <= RADAR_WALK_CM) return;
    if (!presence_) {
      // The target walked through the range: a person passing the tag. The
      // mark becomes final when the new track ends - someone who walked in
      // and stayed (a victim crawling into place) is not a passer-by.
      if (!reacquired_) holdPasserBy(now);
      rejections_++;
      emit(TEV_PRESENCE_REJECTED, TR_WALKING, now, 0, (distMax_ - distMin_) / 100.0f,
           Elapsed::ms(now, trackStartMs_) / 1000.0f);
      startTrack(distEma_, now);       // follow it again from where it is now
    } else {
      // The confirmed person moves (not a passer-by): keep the presence, re-centre.
      // Someone moving this far near the tag is usually one of several people
      // around it (a trapped victim cannot walk): their breath may raise CO2.
      distMin_ = distMax_ = distEma_;
      leaving_ = true;                 // if it disappears now, it walked away: no long hold
      movedSeen_ = true;
      lastMovedMs_ = now;
    }
  }

  void endTrack(uint32_t now) {
    const float seconds = Elapsed::ms(lastSeenMs_, trackStartMs_) / 1000.0f;
    if (pendingPasserBy_) markPasserBy(pendingPasserByMs_);
    pendingPasserBy_ = false;
    if (presence_) {
      // A confirmed person who walked away was a visitor - a rescuer whose
      // breath stays in the void for a while.
      if (leaving_ && !reacquired_) markPasserBy(lastSeenMs_);
      endPresence(now);
    } else if (trackFrames_ >= RADAR_MIN_TRACK_FRAMES) {
      rejections_++;
      if (Elapsed::ms(lastSeenMs_, trackStartMs_) < RADAR_CONFIRM_MS) {
        // A brief target that moved: a person passing. A still return that
        // flickers is not marked - it may be a weakly seen victim.
        if (!reacquired_ && trackMovingFrames_ * 2 >= trackFrames_) markPasserBy(lastSeenMs_);
        emit(TEV_PRESENCE_REJECTED, TR_TRANSIENT, now, 0, seconds, distEma_ / 100.0f);
      } else {
        emit(TEV_PRESENCE_REJECTED, TR_INTERMITTENT, now, 0, slotDuty() * 100.0f, distEma_ / 100.0f);
      }
    }
    tracking_ = false;
    reacquired_ = false;
    breathReset();
  }

  void endPresence(uint32_t now) {
    if (breathing_) stopBreathing(now);
    presence_ = false;
    presenceEnded_ = true;
    presenceEndMs_ = now;
    presenceEndCm_ = presenceCm_;
    emit(TEV_PRESENCE_OFF, TR_NONE, now, 0, Elapsed::ms(now, presenceStartMs_) / 1000.0f, 0.0f);
  }

  // People passing the tag (their breath can raise CO2 for a while).
  void markPasserBy(uint32_t t) {
    if (!passerBySeen_ || (int32_t)(t - lastPasserByMs_) > 0) lastPasserByMs_ = t;
    passerBySeen_ = true;
    passerBys_++;
  }

  void holdPasserBy(uint32_t t) {
    if (pendingPasserBy_) markPasserBy(pendingPasserByMs_);
    pendingPasserBy_ = true;
    pendingPasserByMs_ = t;
  }

  // ---------- 100 ms PRESENCE SLOTS (duty over the last RADAR_CONFIRM_MS) ----------
  void clearSlots(uint32_t now) {
    for (uint8_t i = 0; i < RADAR_SLOTS; i++) slots_[i] = 0;
    slotCount_ = 0;
    slotAbs_ = now / 100UL;
  }

  void advanceSlots(uint32_t now) {
    const uint32_t abs = now / 100UL;
    if ((int32_t)(abs - slotAbs_) <= 0) return;      // same slot, or a slightly older time
    if (abs - slotAbs_ >= RADAR_SLOTS) {
      clearSlots(now);
      return;
    }
    while (slotAbs_ != abs) {
      slotAbs_++;
      uint8_t &s = slots_[slotAbs_ % RADAR_SLOTS];
      if (s) slotCount_--;
      s = 0;
    }
  }

  void markSlot() {
    uint8_t &s = slots_[slotAbs_ % RADAR_SLOTS];
    if (!s) slotCount_++;
    s = 1;
  }

  float slotDuty() const { return (float)slotCount_ / RADAR_SLOTS; }

  // ---------- BREATHING RHYTHM ----------
  // The stationary energy of the victim's gate rises and falls with each
  // breath. It is resampled to 5 Hz over a 32 s window, high-passed, and its
  // autocorrelation searched for a period of 1.5-7.5 s (8-40 breaths/min).
  // Three consecutive analyses that agree confirm the rhythm.
  // Gates 0 and 1 (< 1.5 m) report no stationary energy; there the chest
  // movement shows up as moving energy instead.
  static uint8_t gateEnergy(const RadarFrame &f, uint8_t g) {
    return g <= 1 ? f.gateMoving[g] : f.gateStill[g];
  }

  // The strongest gate inside the range is followed (independent of the
  // reported distance, which some firmware leaves at 0).
  void selectBreathGate(const RadarFrame &f, uint32_t now) {
    uint8_t last = RADAR_LAST_GATE;
    if (f.maxStillGate < last) last = f.maxStillGate;
    if (f.maxMovingGate < last) last = f.maxMovingGate;
    uint8_t best = 0;
    for (uint8_t g = 1; g <= last; g++) {
      if (gateEnergy(f, g) > gateEnergy(f, best)) best = g;
    }
    if (breathGate_ == 0xFF) {
      breathGate_ = best;
      gateCandidate_ = 0xFF;
    } else if (best != breathGate_ && gateEnergy(f, best) >= gateEnergy(f, breathGate_) + BREATH_GATE_SWITCH) {
      if (gateCandidate_ != best) {
        gateCandidate_ = best;
        gateCandidateSinceMs_ = now;
      } else if (Elapsed::ms(now, gateCandidateSinceMs_) >= BREATH_GATE_HOLD_MS) {
        breathGate_ = best;              // the strongest return moved: restart the window
        gateCandidate_ = 0xFF;
        breathCount_ = 0;
        misses_ = 0;
        validRun_ = 0;
      }
    } else {
      gateCandidate_ = 0xFF;
    }
    latestEnergy_ = gateEnergy(f, breathGate_);
    haveEnergy_ = true;
  }

  void sampleBreath(uint32_t now) {
    if (!tracking_ || !haveEnergy_) return;
    const int32_t lag = (int32_t)(now - nextSampleMs_);
    if (nextSampleMs_ == 0 || lag > 2000) {
      if (nextSampleMs_ != 0) breathCount_ = 0;   // data gap: restart the window
      nextSampleMs_ = now;
    }
    while ((int32_t)(now - nextSampleMs_) >= 0) {
      breathBuf_[breathHead_] = latestEnergy_;
      breathHead_ = (uint16_t)((breathHead_ + 1) % BREATH_SAMPLES);
      if (breathCount_ < BREATH_SAMPLES) breathCount_++;
      nextSampleMs_ += BREATH_PERIOD_MS;
    }
    if (breathCount_ >= BREATH_SAMPLES && Elapsed::ms(now, lastAnalysisMs_) >= BREATH_ANALYSIS_MS) {
      lastAnalysisMs_ = now;
      analyseBreath(now);
    }
  }

  void analyseBreath(uint32_t now) {
    static float x[BREATH_SAMPLES];
    static float y[BREATH_SAMPLES];
    static bool  burst[BREATH_SAMPLES];
    for (uint16_t i = 0; i < BREATH_SAMPLES; i++) x[i] = breathBuf_[(breathHead_ + i) % BREATH_SAMPLES];
    // A knock or an arm movement puts a burst of energy into the gate. Those
    // samples are left out of the rhythm search, so a victim who keeps
    // knocking still shows the breathing in between. A window that is mostly
    // movement holds no rhythm (large body movements cannot fake one), and
    // without a current return there is no evidence at all.
    const uint16_t bursts = markBursts(x, y, burst);
    const bool usable = presence_ && Elapsed::ms(now, lastSeenMs_) <= 2000UL &&
                        bursts <= (uint16_t)(BREATH_MAX_BURST * BREATH_SAMPLES);
    float bpm = 0.0f;
    float quality = 0.0f;
    const bool valid = usable && findRhythm(x, burst, y, bpm, quality);
    lastQuality_ = quality;
    lastBurst_ = bursts;

    if (valid) {
      misses_ = 0;
      undecided_ = 0;
      rates_[validRun_ % BREATH_CONFIRM_COUNT] = bpm;
      if (validRun_ < 0xFF) validRun_++;
      if (breathing_) {
        breathBpm_ += 0.3f * (bpm - breathBpm_);
      } else if (validRun_ >= BREATH_CONFIRM_COUNT) {
        float lo = rates_[0], hi = rates_[0], sum = 0.0f;
        for (uint8_t i = 0; i < BREATH_CONFIRM_COUNT; i++) {
          if (rates_[i] < lo) lo = rates_[i];
          if (rates_[i] > hi) hi = rates_[i];
          sum += rates_[i];
        }
        const float mean = sum / BREATH_CONFIRM_COUNT;
        if (hi - lo <= 2.0f * BREATH_RATE_TOL * mean) {
          breathing_ = true;
          breathBpm_ = mean;
          breathStartMs_ = now;
          breathings_++;
          emit(TEV_BREATHING_ON, TR_NONE, now, breathGate_, breathBpm_, quality);
        }
      }
    } else if (usable && bursts > 0) {
      // Movement in the window and no clear rhythm: undecided. It neither
      // confirms nor breaks the rhythm, unless it goes on for long.
      if (breathing_ && ++undecided_ >= 3 * BREATH_MISS_LIMIT) stopBreathing(now);
    } else {
      validRun_ = 0;
      if (breathing_ && ++misses_ >= BREATH_MISS_LIMIT) stopBreathing(now);
    }
  }

  // Marks the samples that lie more than BREATH_BURST_MADS median absolute
  // deviations from the window's level (the median of each quarter, joined
  // linearly), with a 1 s margin. Returns the number of samples marked.
  static uint16_t markBursts(const float *x, float *tmp, bool *burst) {
    static float dev[BREATH_SAMPLES];
    const uint16_t n = BREATH_SAMPLES;
    float centre[4];
    for (uint8_t b = 0; b < 4; b++) {
      const uint16_t lo = (uint16_t)(b * n / 4), hi = (uint16_t)((b + 1) * n / 4);
      for (uint16_t i = lo; i < hi; i++) tmp[i - lo] = x[i];
      centre[b] = median(tmp, hi - lo);
    }
    for (uint16_t i = 0; i < n; i++) {
      const float pos = (i + 0.5f) * 4.0f / n - 0.5f;   // in quarters; quarter b is centred at b
      float level = centre[0];
      if (pos >= 3.0f) {
        level = centre[3];
      } else if (pos > 0.0f) {
        const uint8_t b = (uint8_t)pos;
        level = centre[b] + (pos - b) * (centre[b + 1] - centre[b]);
      }
      dev[i] = fabsf(x[i] - level);
      tmp[i] = dev[i];
      burst[i] = false;
    }
    float mad = median(tmp, n);
    if (mad < BREATH_MIN_STD) mad = BREATH_MIN_STD;
    const float limit = BREATH_BURST_MADS * mad;
    for (uint16_t i = 0; i < n; i++) {
      if (dev[i] <= limit) continue;
      const uint16_t lo = i >= BREATH_FS_HZ ? i - BREATH_FS_HZ : 0;
      const uint16_t hi = i + BREATH_FS_HZ < n ? i + BREATH_FS_HZ : n - 1;
      for (uint16_t k = lo; k <= hi; k++) burst[k] = true;
    }
    uint16_t count = 0;
    for (uint16_t i = 0; i < n; i++) count += burst[i] ? 1 : 0;
    return count;
  }

  // Sorts v (insertion sort; n <= BREATH_SAMPLES) and returns its median.
  static float median(float *v, uint16_t n) {
    for (uint16_t i = 1; i < n; i++) {
      const float key = v[i];
      int j = (int)i - 1;
      while (j >= 0 && v[j] > key) {
        v[j + 1] = v[j];
        j--;
      }
      v[j + 1] = key;
    }
    return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
  }

  // Autocorrelation search for the breathing period over the samples not
  // marked as movement. Returns false when the window holds no clear rhythm.
  static bool findRhythm(const float *x, const bool *skip, float *y, float &bpm, float &quality) {
    static double cumX[BREATH_SAMPLES + 1];
    static uint16_t cumN[BREATH_SAMPLES + 1];
    cumX[0] = 0.0;
    cumN[0] = 0;
    for (uint16_t i = 0; i < BREATH_SAMPLES; i++) {
      cumX[i + 1] = cumX[i] + (skip[i] ? 0.0 : x[i]);
      cumN[i + 1] = (uint16_t)(cumN[i] + (skip[i] ? 0 : 1));
    }
    const uint16_t used = cumN[BREATH_SAMPLES];
    if (used < BREATH_SAMPLES / 2) return false;
    // 10 s moving-average high-pass
    double energy = 0.0;
    for (uint16_t i = 0; i < BREATH_SAMPLES; i++) {
      y[i] = 0.0f;
      if (skip[i]) continue;
      const int lo = i >= BREATH_HP_HALF ? i - BREATH_HP_HALF : 0;
      const int hi = i + BREATH_HP_HALF < BREATH_SAMPLES ? i + BREATH_HP_HALF : BREATH_SAMPLES - 1;
      const double ma = (cumX[hi + 1] - cumX[lo]) / (cumN[hi + 1] - cumN[lo]);
      y[i] = (float)(x[i] - ma);
      energy += (double)y[i] * y[i];
    }
    const double var = energy / used;
    if (sqrt(var) < BREATH_MIN_STD || var <= 0.0) return false;

    // Biased autocorrelation: long lags (few overlapping samples) are
    // discounted, so slow noise does not pass for a slow rhythm. With
    // movement left out, each lag is averaged over the pairs it still has
    // and discounted by the square root of the share of pairs lost (fewer
    // pairs, noisier estimate).
    float r[BREATH_MAX_LAG + 2];
    for (uint8_t k = BREATH_MIN_LAG - 1; k <= BREATH_MAX_LAG + 1; k++) {
      double acc = 0.0;
      uint16_t pairs = 0;
      for (uint16_t i = 0; i + k < BREATH_SAMPLES; i++) {
        if (skip[i] || skip[i + k]) continue;
        acc += (double)y[i] * y[i + k];
        pairs++;
      }
      const double full = BREATH_SAMPLES - k;
      r[k] = pairs < BREATH_SAMPLES / 4 ? 0.0f
                                        : (float)(acc / pairs / var * (full / BREATH_SAMPLES) * sqrt(pairs / full));
    }
    int strongest = -1;
    for (uint8_t k = BREATH_MIN_LAG; k <= BREATH_MAX_LAG; k++) {
      if (r[k] >= r[k - 1] && r[k] >= r[k + 1] && (strongest < 0 || r[k] > r[strongest])) strongest = k;
    }
    if (strongest < 0) return false;
    // The breathing period is the FIRST strong peak; later peaks are its multiples.
    int best = strongest;
    for (uint8_t k = BREATH_MIN_LAG; k < strongest; k++) {
      if (r[k] >= r[k - 1] && r[k] >= r[k + 1] && r[k] >= 0.85f * r[strongest]) {
        best = k;
        break;
      }
    }
    quality = r[best];
    if (quality < BREATH_MIN_CORR) return false;
    float lag = (float)best;
    const float denom = r[best - 1] - 2.0f * r[best] + r[best + 1];
    if (denom < -1.0e-6f) lag += 0.5f * (r[best - 1] - r[best + 1]) / denom;
    bpm = 60.0f * BREATH_FS_HZ / lag;
    return bpm >= BREATH_MIN_BPM && bpm <= BREATH_MAX_BPM;
  }

  void stopBreathing(uint32_t now) {
    breathing_ = false;
    emit(TEV_BREATHING_OFF, TR_NONE, now, 0, Elapsed::ms(now, breathStartMs_) / 1000.0f, 0.0f);
  }

  void breathReset() {
    breathCount_ = 0;
    breathHead_ = 0;
    breathGate_ = 0xFF;
    gateCandidate_ = 0xFF;
    haveEnergy_ = false;
    nextSampleMs_ = 0;
    misses_ = 0;
    undecided_ = 0;
    validRun_ = 0;
    lastQuality_ = 0.0f;
    lastBurst_ = 0;
  }

  void emit(TagEventType type, TagReason reason, uint32_t now, uint32_t count, float v1, float v2) {
    if (!handler_) return;
    const TagEvent ev = {type, reason, now, count, v1, v2, 0.0f};
    handler_(ev);
  }

  TagEventHandler handler_ = nullptr;
  RadarFrame frame_ = {};
  bool     frameSeen_ = false, inRange_ = false, gateOnly_ = false;
  uint32_t lastFrameMs_ = 0, lastSeenMs_ = 0;
  bool     tracking_ = false, presence_ = false, leaving_ = false, reacquired_ = false;
  bool     presenceEnded_ = false;
  uint32_t presenceEndMs_ = 0;
  float    presenceEndCm_ = 0.0f;
  uint8_t  stillThreshold_[RADAR_GATES] = {0, 0, 40, 40, 30, 30, 20, 20, 20};   // factory defaults
  uint32_t trackStartMs_ = 0, presenceStartMs_ = 0, trackFrames_ = 0, trackMovingFrames_ = 0;
  float    distEma_ = 0.0f, distMin_ = 0.0f, distMax_ = 0.0f, presenceCm_ = 0.0f;
  uint8_t  slots_[RADAR_SLOTS] = {};
  uint16_t slotCount_ = 0;
  uint32_t slotAbs_ = 0;
  bool     passerBySeen_ = false, pendingPasserBy_ = false;
  uint32_t lastPasserByMs_ = 0, pendingPasserByMs_ = 0;
  bool     movedSeen_ = false;
  uint32_t lastMovedMs_ = 0;
  uint32_t frames_ = 0, presences_ = 0, breathings_ = 0, rejections_ = 0, passerBys_ = 0;
  // breathing
  float    breathBuf_[BREATH_SAMPLES] = {};
  uint16_t breathHead_ = 0, breathCount_ = 0;
  uint8_t  breathGate_ = 0xFF, gateCandidate_ = 0xFF;
  uint32_t gateCandidateSinceMs_ = 0;
  float    latestEnergy_ = 0.0f;
  bool     haveEnergy_ = false;
  uint32_t nextSampleMs_ = 0, lastAnalysisMs_ = 0, breathStartMs_ = 0;
  float    rates_[BREATH_CONFIRM_COUNT] = {};
  uint8_t  validRun_ = 0, misses_ = 0, undecided_ = 0;
  uint16_t lastBurst_ = 0;
  bool     breathing_ = false;
  float    breathBpm_ = 0.0f, lastQuality_ = 0.0f;
};

// ================================ CO2 ENGINE ================================
// SCD40 readings every 5 s -> Kalman filter -> 8-sample Haar DWT denoising ->
// least-squares rate of rise (ppm/min) from the true sample times. A trapped
// person breathing in a void raises CO2 steadily for minutes; a rescuer's
// breath is a short puff that decays.
static const uint8_t CO2_DWT_WINDOW = 8;
static const uint8_t CO2_RAW_WINDOW = 12;   // 1 min of raw readings for the decay check
static const uint8_t CO2_FLOOR_BIN  = 24;   // 2 min of readings per floor (lowest reading)

enum Co2Band : uint8_t {
  CO2_BAND_NORMAL,                   // < 1000 ppm
  CO2_BAND_POOR,                     // 1000-1999 ppm: poorly ventilated (UBA)
  CO2_BAND_HIGH,                     // 2000-4999 ppm: unacceptable indoor air
  CO2_BAND_HAZARD,                   // 5000-29999 ppm: above the 8 h exposure limit
  CO2_BAND_SEVERE,                   // 30000-39999 ppm: above the 15 min limit
  CO2_BAND_IDLH                      // >= 40000 ppm: immediately dangerous (sensor maximum)
};

struct Co2Status {
  bool     valid, ready;             // a reading arrived / warm-up done
  uint16_t ppm;
  float    filtered, denoised, rate; // ppm, ppm, ppm/min
  float    recentPpm;                // mean of the last 4 readings (20 s): the level now, without filter lag
  bool     rateValid;
  float    tempC, rh;
  bool     rising;                   // rate above threshold now
  float    risingSeconds;
  bool     accumulation;             // sustained rise (or the plateau after it) -> LPI CO2 points
  uint32_t riseStartMs;
  float    riseStartPpm, peakPpm;
  uint8_t  band;
  bool     puffRecent;               // a breath puff blocks the CO2 evidence now
  bool     floorRising;              // the 2-min floor rose twice in a row: the void fills under the plumes
  uint32_t samples, accumulations, rejections, puffs;
};

class Kalman1D {
public:
  void reset() { initialised_ = false; p_ = 1.0f; }
  float update(float z) {
    if (!initialised_) {
      x_ = z;
      p_ = 1.0f;
      initialised_ = true;
      return x_;
    }
    p_ += CO2_KALMAN_Q;
    const float k = p_ / (p_ + CO2_KALMAN_R);
    x_ += k * (z - x_);
    p_ *= (1.0f - k);
    return x_;
  }
private:
  float x_ = 0.0f, p_ = 1.0f;
  bool  initialised_ = false;
};

class Co2Detector {
public:
  void setEventHandler(TagEventHandler handler) { handler_ = handler; }

  // Forgets every reading (sensor fault): warm-up and both windows restart.
  void reset() {
    kalman_.reset();
    count_ = 0;
    warm_ = 0;
    valid_ = false;
    ready_ = false;
    rateValid_ = false;
    riseActive_ = false;
    accumulation_ = false;
    puffHeld_ = false;
    blockReported_ = false;
    havePrev_ = false;
    jumpCount_ = 0;
    jumpHead_ = 0;
    rawCount_ = 0;
    rawHead_ = 0;
    floorCount_ = 0;
    floorSamples_ = 0;
    floorRising_ = false;
  }

  void addSample(uint16_t ppm, float tC, float rh, uint32_t now) {
    samples_++;
    if (ppm < CO2_MIN_VALID_PPM || ppm > CO2_MAX_VALID_PPM) return;
    ppm_ = ppm;
    tempC_ = tC;
    rh_ = rh;
    valid_ = true;
    updateBand(now);
    if (!ready_) {
      if (++warm_ < CO2_WARMUP_SAMPLES) return;
      ready_ = true;
      emit(TEV_CO2_READY, TR_NONE, now, 0, ppm, 0.0f, 0.0f);
    }
    // Breath puff: a jump far faster than any void can fill - in CO2 alone, or
    // a smaller CO2 jump that arrives with a humidity jump (exhaled air is near
    // saturated; a void fills its humidity slowly).
    const float jump = havePrev_ ? (float)ppm - prevPpm_ : 0.0f;
    const bool humidPuff = havePrev_ && rh - prevRh_ >= CO2_PUFF_RH_JUMP && jump >= CO2_PUFF_RH_CO2_PPM;
    if (havePrev_ && (jump >= CO2_PUFF_JUMP_PPM || humidPuff)) {
      if (jumpCount_ == 0 || now - lastJumpMs_ >= CO2_PUFF_BLOCK_MS) blockReported_ = false;   // a new block
      jumpTimes_[jumpHead_] = now;
      jumpHead_ = (uint8_t)((jumpHead_ + 1) % 4);
      if (jumpCount_ < 4) jumpCount_++;
      lastJumpMs_ = now;
      lastJumpPpm_ = (float)ppm - prevPpm_;
      puffs_++;
    }
    prevPpm_ = ppm;
    prevRh_ = rh;
    havePrev_ = true;
    raw_[rawHead_] = (float)ppm;
    rawTimes_[rawHead_] = now;
    rawHead_ = (uint8_t)((rawHead_ + 1) % CO2_RAW_WINDOW);
    if (rawCount_ < CO2_RAW_WINDOW) rawCount_++;
    updateFloor(ppm);

    filtered_ = kalman_.update((float)ppm);
    push(filtered_, now);
    if (count_ >= CO2_DWT_WINDOW) {
      denoise();
      rate_ = slopePerMinute();
      rateValid_ = true;
      evaluate(now);
    }
  }

  void getStatus(uint32_t now, Co2Status &st) const {
    st.valid = valid_;
    st.ready = ready_;
    st.ppm = ppm_;
    st.filtered = filtered_;
    st.denoised = rateValid_ ? out_[CO2_DWT_WINDOW - 1] : filtered_;
    st.recentPpm = recentMean();
    st.rate = rateValid_ ? rate_ : 0.0f;
    st.rateValid = rateValid_;
    st.tempC = tempC_;
    st.rh = rh_;
    st.rising = riseActive_;
    st.risingSeconds = riseActive_ ? (now - riseStartMs_) / 1000.0f : 0.0f;
    st.accumulation = accumulation_;
    st.riseStartMs = riseStartMs_;
    st.riseStartPpm = riseStartPpm_;
    st.peakPpm = peakPpm_;
    st.band = band_;
    st.puffRecent = puffBlocking(now);
    st.floorRising = floorRising_;
    st.samples = samples_;
    st.accumulations = accumulations_;
    st.rejections = rejections_;
    st.puffs = puffs_;
  }

private:
  void push(float v, uint32_t now) {
    if (count_ < CO2_DWT_WINDOW) {
      buf_[count_] = v;
      times_[count_] = now;
      count_++;
      return;
    }
    for (uint8_t i = 1; i < CO2_DWT_WINDOW; i++) {
      buf_[i - 1] = buf_[i];
      times_[i - 1] = times_[i];
    }
    buf_[CO2_DWT_WINDOW - 1] = v;
    times_[CO2_DWT_WINDOW - 1] = now;
  }

  // One-level Haar DWT with soft-threshold shrinkage of the details.
  void denoise() {
    const uint8_t half = CO2_DWT_WINDOW / 2;
    for (uint8_t i = 0; i < half; i++) {
      const float a = buf_[2 * i], b = buf_[2 * i + 1];
      float approx = (a + b) * K_INV_SQRT2;
      float detail = (a - b) * K_INV_SQRT2;
      if (detail > CO2_DWT_THRESHOLD) detail -= CO2_DWT_THRESHOLD;
      else if (detail < -CO2_DWT_THRESHOLD) detail += CO2_DWT_THRESHOLD;
      else detail = 0.0f;
      out_[2 * i]     = (approx + detail) * K_INV_SQRT2;
      out_[2 * i + 1] = (approx - detail) * K_INV_SQRT2;
    }
  }

  // Least-squares slope of the denoised window against the real sample times.
  float slopePerMinute() const {
    double sx = 0, sy = 0, sxy = 0, sxx = 0;
    const double t0 = (double)times_[0];
    for (uint8_t i = 0; i < CO2_DWT_WINDOW; i++) {
      const double t = ((double)(times_[i] - (uint32_t)t0)) / 60000.0;
      sx += t;
      sy += out_[i];
      sxy += t * out_[i];
      sxx += t * t;
    }
    const double n = CO2_DWT_WINDOW;
    const double den = n * sxx - sx * sx;
    if (fabs(den) < 1.0e-9) return 0.0f;
    return (float)((n * sxy - sx * sy) / den);
  }

  float recentMean() const {
    if (rawCount_ == 0) return filtered_;
    const uint8_t n = rawCount_ < 4 ? rawCount_ : 4;
    float sum = 0.0f;
    for (uint8_t i = 1; i <= n; i++) sum += raw_[(rawHead_ + CO2_RAW_WINDOW - i) % CO2_RAW_WINDOW];
    return sum / n;
  }

  // Least-squares slope (ppm/min) of the raw readings of the last minute.
  // A breath puff decays at the sensor; a filling void keeps rising.
  float rawSlopePerMinute() const {
    if (rawCount_ < CO2_RAW_WINDOW) return 0.0f;
    double sx = 0, sy = 0, sxy = 0, sxx = 0;
    const uint32_t t0 = rawTimes_[rawHead_];
    for (uint8_t i = 0; i < CO2_RAW_WINDOW; i++) {
      const double t = (double)(rawTimes_[i] - t0) / 60000.0;
      sx += t;
      sy += raw_[i];
      sxy += t * raw_[i];
      sxx += t * t;
    }
    const double n = CO2_RAW_WINDOW;
    const double den = n * sxx - sx * sx;
    if (fabs(den) < 1.0e-9) return 0.0f;
    return (float)((n * sxy - sx * sy) / den);
  }

  // The lowest reading of each 2 minutes. Breath plumes on the sensor add
  // peaks that decay; a filling void lifts the floor underneath them.
  void updateFloor(uint16_t ppm) {
    if (floorSamples_ == 0 || ppm < floorMin_) floorMin_ = ppm;
    if (++floorSamples_ < CO2_FLOOR_BIN) return;
    floorSamples_ = 0;
    floors_[0] = floors_[1];
    floors_[1] = floors_[2];
    floors_[2] = floorMin_;
    if (floorCount_ < 3) floorCount_++;
    floorRising_ = floorCount_ >= 3 && (float)floors_[2] - floors_[1] >= CO2_FLOOR_STEP_PPM &&
                   (float)floors_[1] - floors_[0] >= CO2_FLOOR_STEP_PPM;
  }

  // A puff blocks CO2 evidence for a while. Not blocked: breathing that keeps
  // puffing (three or more jumps within the window), and plumes on top of a
  // void that keeps filling (its floor rises - a victim breathing nearby).
  bool puffBlocking(uint32_t now) const {
    if (jumpCount_ == 0 || now - lastJumpMs_ >= CO2_PUFF_BLOCK_MS) return false;
    if (floorRising_) return false;
    uint8_t recent = 0;
    for (uint8_t i = 0; i < jumpCount_; i++) {
      if (now - jumpTimes_[i] < CO2_PUFF_WINDOW_MS) recent++;
    }
    return recent < 3;
  }

  void evaluate(uint32_t now) {
    const float level = out_[CO2_DWT_WINDOW - 1];
    const bool rising = rate_ >= CO2_RATE_THRESHOLD;
    if (rising && !riseActive_) {
      riseActive_ = true;
      riseStartMs_ = times_[0];
      riseStartPpm_ = out_[0];
      peakPpm_ = level;
      puffHeld_ = false;
    }
    if (riseActive_ && level > peakPpm_) peakPpm_ = level;

    if (accumulation_) {
      const float hold = riseStartPpm_ + CO2_HOLD_FRACTION * (peakPpm_ - riseStartPpm_);
      if (level >= hold || rising) {
        belowSinceMs_ = 0;
      } else {
        if (belowSinceMs_ == 0) belowSinceMs_ = now;
        if (now - belowSinceMs_ >= CO2_RELEASE_MS) {
          accumulation_ = false;
          riseActive_ = false;
          emit(TEV_CO2_RISE_OFF, TR_NONE, now, 0, peakPpm_, (now - confirmMs_) / 1000.0f, 0.0f);
        }
      }
      return;
    }
    if (!riseActive_) return;
    if (!rising) {
      const uint32_t held = now - riseStartMs_;
      if (held < CO2_SUSTAIN_MS) {
        if (held >= CO2_REPORT_RISE_MS) {
          rejections_++;
          emit(TEV_CO2_REJECTED, TR_SHORT_RISE, now, 0, held / 1000.0f, peakPpm_ - riseStartPpm_, 0.0f);
        }
      } else if (!puffHeld_) {
        // Long enough, but too small or with the readings decaying (a puff
        // already reported needs no second message).
        rejections_++;
        emit(TEV_CO2_REJECTED, TR_WEAK_RISE, now, 0, held / 1000.0f, peakPpm_ - riseStartPpm_, 0.0f);
      }
      riseActive_ = false;
      return;
    }
    if (now - riseStartMs_ < CO2_SUSTAIN_MS || level - riseStartPpm_ < CO2_MIN_RISE_PPM) return;
    if (puffBlocking(now)) {
      puffHeld_ = true;
      if (!blockReported_) {                        // once per puff block, not once per rise
        blockReported_ = true;
        rejections_++;
        emit(TEV_CO2_REJECTED, TR_PUFF, now, 0, lastJumpPpm_, (now - lastJumpMs_) / 1000.0f, 0.0f);
      }
      return;
    }
    if (rawSlopePerMinute() < 0.0f && !floorRising_) return;   // readings decaying: a puff, not a filling void
    accumulation_ = true;
    confirmMs_ = now;
    belowSinceMs_ = 0;
    accumulations_++;
    emit(TEV_CO2_RISE_ON, TR_NONE, now, 0, rate_, level - riseStartPpm_, (now - riseStartMs_) / 1000.0f);
  }

  void updateBand(uint32_t now) {
    static const uint16_t limits[6] = {0, CO2_POOR_PPM, CO2_HIGH_PPM, CO2_HAZARD_PPM, CO2_SEVERE_PPM, CO2_IDLH_PPM};
    uint8_t b = CO2_BAND_NORMAL;
    while (b < CO2_BAND_IDLH && ppm_ >= limits[b + 1]) b++;
    if (b == band_) return;
    if (b < band_ && ppm_ + 100 >= limits[band_]) return;   // 100 ppm hysteresis on the way down
    band_ = b;
    emit(TEV_CO2_BAND, TR_NONE, now, b, ppm_, 0.0f, 0.0f);
  }

  void emit(TagEventType type, TagReason reason, uint32_t now, uint32_t count, float v1, float v2, float v3) {
    if (!handler_) return;
    const TagEvent ev = {type, reason, now, count, v1, v2, v3};
    handler_(ev);
  }

  TagEventHandler handler_ = nullptr;
  Kalman1D kalman_;
  float    buf_[CO2_DWT_WINDOW] = {}, out_[CO2_DWT_WINDOW] = {};
  uint32_t times_[CO2_DWT_WINDOW] = {};
  uint8_t  count_ = 0, warm_ = 0;
  bool     valid_ = false, ready_ = false, rateValid_ = false;
  uint16_t ppm_ = 0;
  float    filtered_ = 0.0f, rate_ = 0.0f, tempC_ = 0.0f, rh_ = 0.0f;
  bool     riseActive_ = false, accumulation_ = false, puffHeld_ = false, blockReported_ = false;
  uint32_t riseStartMs_ = 0, confirmMs_ = 0, belowSinceMs_ = 0;
  float    riseStartPpm_ = 0.0f, peakPpm_ = 0.0f;
  bool     havePrev_ = false;
  float    prevPpm_ = 0.0f, prevRh_ = 0.0f, lastJumpPpm_ = 0.0f;
  float    raw_[CO2_RAW_WINDOW] = {};
  uint32_t rawTimes_[CO2_RAW_WINDOW] = {};
  uint8_t  rawHead_ = 0, rawCount_ = 0;
  uint32_t jumpTimes_[4] = {};
  uint8_t  jumpHead_ = 0, jumpCount_ = 0;
  uint32_t lastJumpMs_ = 0;
  uint16_t floors_[3] = {}, floorMin_ = 0;
  uint8_t  floorCount_ = 0, floorSamples_ = 0;
  bool     floorRising_ = false;
  uint8_t  band_ = CO2_BAND_NORMAL;
  uint32_t samples_ = 0, accumulations_ = 0, rejections_ = 0, puffs_ = 0;
};

// ================================ FUSION CORE ================================
// Life Probability Index (0-100) from the three sensors, as in the project plan:
//   radar presence 40 + radar breathing rhythm 15 + CO2 rise 25 + IMU movement 20
// An alert needs LPI >= 75 for FUSION_CONFIRM_MS. Nothing counts until the tag
// has been placed and the rescuers have had FUSION_HOLDOFF_MS to step away.
enum TagState : uint8_t {
  TAG_STARTING,                      // IMU calibrating
  TAG_PLACING,                       // tag being handled
  TAG_HOLD_OFF,                      // still; rescuers stepping away
  TAG_SETTLING,                      // after a fall / collapse
  TAG_ARMED                          // scoring
};

static const uint8_t LPI_BIT_PRESENCE  = 0x01;
static const uint8_t LPI_BIT_BREATHING = 0x02;
static const uint8_t LPI_BIT_CO2       = 0x04;
static const uint8_t LPI_BIT_IMU       = 0x08;

struct FusionInputs {
  uint32_t now;
  bool  imuValid, imuMovement, imuRotating, imuShift, imuCollapse, imuVibration;
  float imuGyroDps;
  uint32_t imuCollapses;             // falls (>= 80 ms free fall + impact) counted by the IMU
  uint32_t imuPatterns, imuBodyMovements, imuTaps;   // IMU evidence counters
  bool  imuTapFlag, imuBodyFlag;     // which kind of IMU movement holds the flag
  bool  radarValid, radarPresence, radarBreathing, radarHeld, radarPasserBySeen;   // held: no current return
  uint32_t radarLastPasserByMs;
  bool  radarMovedSeen;              // people moved near the tag (a confirmed target moved)
  uint32_t radarLastMovedMs;
  bool  co2Valid, co2Accumulation;
  uint32_t co2RiseStartMs;
  float co2Level;                    // ppm now (mean of the last 4 readings: the filtered level lags ~2 min)
};

struct FusionStatus {
  uint8_t  state;                    // TagState
  uint32_t stateRemainingMs;         // hold-off / settling time left
  uint8_t  lpi, maxLpi, components;  // components = LPI_BIT_* mask
  uint8_t  presencePts, breathingPts, co2Pts, imuPts;
  bool     alert, alertLatched;      // latched = held through a fall until the tag is armed again
  bool     co2Suppressed, imuStale, co2Waiting, radarSuppressed;
  bool     imuWaitingTaps;           // one tap group seen: the IMU points wait for another
  float    co2GainPpm;               // CO2 rise since the reference (arming / passer-by cleared)
  uint32_t co2WaitMs;                // time until the rise may count (0 = only the gain is missing)
  uint32_t alerts, placements, alertSinceMs;
  bool     shiftAlert, collapseAlert;
};

class FusionCore {
public:
  void setEventHandler(TagEventHandler handler) { handler_ = handler; }

  // Skips the remaining hold-off (bench tests).
  void armNow(uint32_t now) {
    if (state_ != TAG_ARMED) enter(TAG_ARMED, now);
  }

  void update(const FusionInputs &in) {
    updateHandling(in);
    updateState(in);
    score(in);
    updateAlert(in.now);
    shift_ = in.imuShift;
    collapse_ = in.imuCollapse;
  }

  void getStatus(uint32_t now, FusionStatus &st) const {
    st.state = state_;
    st.stateRemainingMs = 0;
    if (state_ == TAG_HOLD_OFF) st.stateRemainingMs = remaining(now, FUSION_HOLDOFF_MS);
    if (state_ == TAG_SETTLING) st.stateRemainingMs = remaining(now, FUSION_SETTLE_MS);
    st.lpi = lpi_;
    st.maxLpi = maxLpi_;
    st.components = components_;
    st.presencePts = presencePts_;
    st.breathingPts = breathingPts_;
    st.co2Pts = co2Pts_;
    st.imuPts = imuPts_;
    st.alert = alert_;
    st.alertLatched = alert_ && state_ != TAG_ARMED;
    st.co2Suppressed = co2Suppressed_;
    st.imuStale = imuStale_;
    st.imuWaitingTaps = imuWaitTaps_;
    st.co2Waiting = co2Waiting_;
    st.radarSuppressed = radarSuppressed_;
    st.co2GainPpm = co2Gain_;
    st.co2WaitMs = co2WaitMs_;
    st.alerts = alerts_;
    st.placements = placements_;
    st.alertSinceMs = alertSinceMs_;
    st.shiftAlert = shift_;
    st.collapseAlert = collapse_;
  }

private:
  // ---------- HANDLING (tag picked up, carried, dropped) ----------
  // Sustained rotation (> 1 s) or a fast turn means people are handling the
  // tag; a victim's small body movement rotates the debris far less. A fall
  // is the IMU's free fall of >= 80 ms with its impact - one low-g sample
  // while the tag is carried is not a fall.
  void updateHandling(const FusionInputs &in) {
    const uint32_t now = in.now;
    if (in.imuValid && in.imuRotating) {
      if (rotatingSinceMs_ == 0) rotatingSinceMs_ = now;
    } else {
      rotatingSinceMs_ = 0;
    }
    const bool sustained = rotatingSinceMs_ != 0 && now - rotatingSinceMs_ >= FUSION_ROTATION_MS;
    const bool fastTurn = in.imuValid && in.imuRotating && in.imuGyroDps >= FUSION_HANDLING_DPS;
    const bool turning = sustained || fastTurn;
    const bool fall = in.imuValid && collapsesKnown_ && in.imuCollapses > collapsesSeen_;
    if (in.imuValid) {
      collapsesSeen_ = in.imuCollapses;
      collapsesKnown_ = true;
    }
    if (fall) {
      // A secondary collapse: the fall moved a resting, armed tag, or came
      // within seconds of a brief jolt that started its own tumble. A drop
      // while people handle the tag (sustained rotation first), or during
      // the hold-off, is a re-placement.
      lastFallMs_ = now;
      const uint8_t from = state_ == TAG_PLACING ? placingFrom_ : state_;
      const bool ownTumble = state_ != TAG_PLACING ||
                             (!placingByRotation_ && Elapsed::ms(now, stateSinceMs_) <= FUSION_FALL_LINK_MS);
      fell_ = (from == TAG_ARMED || from == TAG_SETTLING) && ownTumble;
    } else if (state_ != TAG_PLACING) {
      fell_ = false;
    } else if (fell_ && turning && (int32_t)(rotatingSinceMs_ - lastFallMs_) > 0) {
      fell_ = false;                   // picked up after the fall
    }
    handled_ = in.imuValid && (turning || fall);
    handledByRotation_ = in.imuValid && sustained;
    if (handled_) lastHandledMs_ = now;
  }

  void updateState(const FusionInputs &in) {
    const uint32_t now = in.now;
    switch (state_) {
      case TAG_STARTING:
        if (startMs_ == 0) startMs_ = now;
        // Holds off from power-up; without an IMU only the timer is used.
        if (in.imuValid || now - startMs_ >= FUSION_NO_IMU_MS) enter(TAG_HOLD_OFF, now);
        break;
      case TAG_PLACING:
        if (now - lastHandledMs_ >= FUSION_STILL_MS) enter(fell_ ? TAG_SETTLING : TAG_HOLD_OFF, now);
        break;
      case TAG_HOLD_OFF:
        if (handled_) enter(TAG_PLACING, now);
        else if (now - stateSinceMs_ >= FUSION_HOLDOFF_MS) enter(TAG_ARMED, now);
        break;
      case TAG_SETTLING:
        if (handled_) enter(TAG_PLACING, now);
        else if (now - stateSinceMs_ >= FUSION_SETTLE_MS) enter(TAG_ARMED, now);
        break;
      case TAG_ARMED:
        if (handled_) enter(TAG_PLACING, now);
        break;
    }
  }

  void enter(uint8_t s, uint32_t now) {
    if (s == TAG_PLACING) {
      placements_++;
      placingFrom_ = state_;
      placingByRotation_ = handledByRotation_;
    }
    if (s == TAG_ARMED && state_ != TAG_SETTLING) {
      // A new placement: evidence from before arming does not count. After a
      // fall (secondary collapse) the tag is still in the same place, so
      // evidence already counted - CO2 rise, IMU movement - stays counted.
      co2ArmMs_ = now;
      co2Counted_ = false;
      imuFresh_ = false;
      imuBaselinePending_ = true;
      tapGroupCount_ = 0;
      tapPaired_ = false;
    }
    state_ = s;
    stateSinceMs_ = now;
    float seconds = 0.0f;
    if (s == TAG_HOLD_OFF) seconds = FUSION_HOLDOFF_MS / 1000.0f;
    if (s == TAG_SETTLING) seconds = FUSION_SETTLE_MS / 1000.0f;
    emit(TEV_TAG_STATE, TR_NONE, now, s, seconds, 0.0f);
  }

  void score(const FusionInputs &in) {
    presencePts_ = breathingPts_ = co2Pts_ = imuPts_ = 0;
    co2Suppressed_ = co2Waiting_ = radarSuppressed_ = imuStale_ = imuWaitTaps_ = false;
    co2Gain_ = 0.0f;
    co2WaitMs_ = 0;
    followCo2Reference(in);
    followTapGroups(in);
    if (state_ != TAG_ARMED) {
      lpi_ = 0;
      components_ = 0;
      return;
    }
    // A vibrating tag fills every radar gate with motion, which can look like
    // a target. Radar evidence is not counted while the IMU reports
    // vibration, nor afterwards until the radar has seen a current return for
    // RADAR_CONFIRM_MS (a presence made of vibration is only held, never seen).
    if (in.radarPresence && in.imuVibration) {
      radarTainted_ = true;
      freshMs_ = 0;
    }
    if (!in.radarPresence) radarTainted_ = false;
    if (radarTainted_ && !in.imuVibration && in.radarValid && !in.radarHeld) {
      freshMs_ += FUSION_PERIOD_MS;
      if (freshMs_ >= RADAR_CONFIRM_MS) radarTainted_ = false;
    }
    radarSuppressed_ = in.radarValid && in.radarPresence && (in.imuVibration || radarTainted_);
    if (in.radarValid && in.radarPresence && !radarSuppressed_) {
      presencePts_ = LPI_RADAR_PRESENCE;
      if (in.radarBreathing) breathingPts_ = LPI_RADAR_BREATHING;
    }
    scoreCo2(in);
    // IMU movement counts once the IMU confirms something after arming (a tap
    // pattern, a body movement, or a pattern's worth of knocks). A flag held
    // from knocks before arming - rescuers testing the tag - does not.
    if (in.imuValid) {
      if (imuBaselinePending_) {
        imuBaselinePending_ = false;
        imuPatterns0_ = in.imuPatterns;
        imuBody0_ = in.imuBodyMovements;
        imuTaps0_ = in.imuTaps;
      }
      if (in.imuPatterns != imuPatterns0_ || in.imuBodyMovements != imuBody0_ ||
          (in.imuTaps > imuTaps0_ && in.imuTaps - imuTaps0_ >= TAP_PATTERN_COUNT)) {
        imuFresh_ = true;
      }
      if (in.imuMovement) {
        // Taps alone count only as FUSION_TAP_GROUPS separate groups (3 taps,
        // pause, 3 taps): one group can be a bumped table, typing or a machine.
        const bool tapsOnly = in.imuTapFlag && !in.imuBodyFlag;
        if (!imuFresh_) imuStale_ = true;
        else if (tapsOnly && !tapPaired_) imuWaitTaps_ = true;
        else imuPts_ = LPI_IMU_MOVEMENT;
      }
    }

    uint16_t sum = presencePts_ + breathingPts_ + co2Pts_ + imuPts_;
    lpi_ = sum > 100 ? 100 : (uint8_t)sum;
    if (lpi_ > maxLpi_) maxLpi_ = lpi_;
    components_ = (presencePts_ ? LPI_BIT_PRESENCE : 0) | (breathingPts_ ? LPI_BIT_BREATHING : 0) |
                  (co2Pts_ ? LPI_BIT_CO2 : 0) | (imuPts_ ? LPI_BIT_IMU : 0);
  }

  // ---------- CO2 ----------
  // A CO2 rise counts once it has gone on for CO2_SUSTAIN_MS, and added
  // CO2_MIN_RISE_PPM, after the later of: arming, and the moment the breath of
  // people seen passing the tag has cleared (FUSION_PASSERBY_MARGIN_MS after
  // them). CO2 left by the rescuers, or a passer-by's breath, therefore never
  // counts by itself, while a victim's keeps rising. Once counted, the rise
  // stays counted for the whole accumulation; later passers-by cannot undo it.
  void followCo2Reference(const FusionInputs &in) {
    const uint32_t now = in.now;
    if (in.radarPasserBySeen && (!markSeen_ || (int32_t)(in.radarLastPasserByMs - lastMarkMs_) > 0)) {
      markSeen_ = true;
      lastMarkMs_ = in.radarLastPasserByMs;
    }
    // People moving near the tag (several people around it) breathe as much
    // as a passer-by: their breath holds the CO2 rise the same way.
    if (in.radarMovedSeen && (!markSeen_ || (int32_t)(in.radarLastMovedMs - lastMarkMs_) > 0)) {
      markSeen_ = true;
      lastMarkMs_ = in.radarLastMovedMs;
    }
    uint32_t ref = co2ArmMs_;
    co2RefByPasser_ = false;
    if (markSeen_ && (int32_t)(lastMarkMs_ + FUSION_PASSERBY_MARGIN_MS - ref) > 0) {
      ref = lastMarkMs_ + FUSION_PASSERBY_MARGIN_MS;
      co2RefByPasser_ = true;
    }
    if (!co2RefKnown_ || ref != co2RefMs_) {
      co2RefKnown_ = true;
      co2RefMs_ = ref;
      co2RefSet_ = false;
    }
    // The level at the reference time, taken as that time passes.
    if (!co2RefSet_ && in.co2Valid && (int32_t)(now - co2RefMs_) >= 0) {
      co2RefSet_ = true;
      co2RefPpm_ = in.co2Level;
    }
  }

  // ---------- IMU TAP GROUPS ----------
  // A new tap pattern from the IMU is one group. Groups count while armed and
  // not within FUSION_TAP_VIB_QUIET_MS of vibration (machinery); vibration also
  // cancels a group recorded just before it. FUSION_TAP_GROUPS groups within
  // FUSION_TAP_WINDOW_MS make the taps count.
  void followTapGroups(const FusionInputs &in) {
    const uint32_t now = in.now;
    if (in.imuVibration) {
      vibSeen_ = true;
      lastVibMs_ = now;
      while (tapGroupCount_ > 0 && Elapsed::ms(now, tapGroups_[tapGroupCount_ - 1]) < FUSION_TAP_VIB_QUIET_MS) {
        tapGroupCount_--;            // a group just before the vibration: the machine, not a victim
      }
      if (tapGroupCount_ < FUSION_TAP_GROUPS) tapPaired_ = false;
    }
    if (!in.imuValid) return;
    const bool fresh = tapPatternsKnown_ && in.imuPatterns != tapPatternsSeen_;
    tapPatternsSeen_ = in.imuPatterns;
    tapPatternsKnown_ = true;
    if (!fresh || state_ != TAG_ARMED) return;
    if (vibSeen_ && Elapsed::ms(now, lastVibMs_) < FUSION_TAP_VIB_QUIET_MS) {
      emit(TEV_FUSION_IGNORED, TR_TAP_VIBRATION, now, 0, Elapsed::ms(now, lastVibMs_) / 1000.0f, 0.0f);
      return;
    }
    // keep the groups inside the window, then add this one
    uint8_t kept = 0;
    for (uint8_t i = 0; i < tapGroupCount_; i++) {
      if (Elapsed::ms(now, tapGroups_[i]) <= FUSION_TAP_WINDOW_MS) tapGroups_[kept++] = tapGroups_[i];
    }
    if (kept == TAP_GROUP_SLOTS) {
      for (uint8_t i = 1; i < kept; i++) tapGroups_[i - 1] = tapGroups_[i];
      kept--;
    }
    tapGroups_[kept++] = now;
    tapGroupCount_ = kept;
    if (tapGroupCount_ >= FUSION_TAP_GROUPS) {
      tapPaired_ = true;
    } else {
      tapPaired_ = false;
      emit(TEV_FUSION_IGNORED, TR_TAP_GROUP, now, tapGroupCount_, FUSION_TAP_WINDOW_MS / 1000.0f, 0.0f);
    }
  }

  void scoreCo2(const FusionInputs &in) {
    const uint32_t now = in.now;
    if (!in.co2Valid || !in.co2Accumulation) return;
    if (!co2Episode_ || in.co2RiseStartMs != co2EpisodeMs_) {   // a new accumulation
      co2Episode_ = true;
      co2EpisodeMs_ = in.co2RiseStartMs;
      co2Counted_ = false;
      co2Reported_ = false;
    }
    if (!co2Counted_) {
      if ((int32_t)(in.co2RiseStartMs - co2RefMs_) >= 0) {
        co2Counted_ = true;            // the whole rise came after the reference (checked by the detector)
      } else if (co2RefSet_) {
        co2Gain_ = in.co2Level - co2RefPpm_;
        const uint32_t since = Elapsed::ms(now, co2RefMs_);
        if (since >= CO2_SUSTAIN_MS && co2Gain_ >= CO2_MIN_RISE_PPM) co2Counted_ = true;
        else co2WaitMs_ = since >= CO2_SUSTAIN_MS ? 0 : CO2_SUSTAIN_MS - since;
      } else {
        co2WaitMs_ = Elapsed::ms(co2RefMs_, now) + CO2_SUSTAIN_MS;
      }
    }
    if (co2Counted_) {
      co2Pts_ = LPI_CO2_RISE;
      return;
    }
    if (co2RefByPasser_) {
      co2Suppressed_ = true;
      if (!co2Reported_ || reportedMarkMs_ != lastMarkMs_) {
        co2Reported_ = true;
        reportedMarkMs_ = lastMarkMs_;
        emit(TEV_FUSION_IGNORED, TR_PASSERBY, now, 0, Elapsed::ms(now, lastMarkMs_) / 1000.0f,
             Elapsed::ms(co2RefMs_, now) / 1000.0f);
      }
    } else {
      co2Waiting_ = true;
    }
  }

  // ---------- ALERT (with confirmation and hysteresis) ----------
  void updateAlert(uint32_t now) {
    if (!alert_) {
      if (lpi_ >= LPI_ALERT_THRESHOLD) {
        if (aboveSinceMs_ == 0) aboveSinceMs_ = now;
        if (now - aboveSinceMs_ >= FUSION_CONFIRM_MS) {
          alert_ = true;
          alerts_++;
          alertSinceMs_ = now;
          belowSinceMs_ = 0;
          emit(TEV_ALERT_ON, TR_NONE, now, lpi_, (float)components_, 0.0f);
        }
      } else {
        aboveSinceMs_ = 0;
      }
      return;
    }
    if (state_ != TAG_ARMED) {
      // A fall (secondary collapse) does not clear the alert - the victim is
      // still there; it is judged again once the tag is armed. When people
      // pick the tag up, the alert clears (once it is clear that the movement
      // was not the start of a fall).
      belowSinceMs_ = 0;
      if (state_ == TAG_SETTLING || fell_) return;
      if (state_ == TAG_PLACING && Elapsed::ms(now, stateSinceMs_) <= FUSION_FALL_LINK_MS) return;
      clearAlert(now, TR_HANDLED);
      return;
    }
    if (lpi_ >= LPI_HOLD_THRESHOLD) {
      belowSinceMs_ = 0;
    } else {
      if (belowSinceMs_ == 0) belowSinceMs_ = now;
      if (now - belowSinceMs_ >= FUSION_CLEAR_MS) clearAlert(now, TR_NONE);
    }
  }

  void clearAlert(uint32_t now, TagReason reason) {
    alert_ = false;
    aboveSinceMs_ = 0;
    belowSinceMs_ = 0;
    emit(TEV_ALERT_OFF, reason, now, 0, Elapsed::ms(now, alertSinceMs_) / 1000.0f, 0.0f);
  }

  uint32_t remaining(uint32_t now, uint32_t total) const {
    const uint32_t spent = Elapsed::ms(now, stateSinceMs_);
    return spent >= total ? 0 : total - spent;
  }

  void emit(TagEventType type, TagReason reason, uint32_t now, uint32_t count, float v1, float v2) {
    if (!handler_) return;
    const TagEvent ev = {type, reason, now, count, v1, v2, 0.0f};
    handler_(ev);
  }

  TagEventHandler handler_ = nullptr;
  uint8_t  state_ = TAG_STARTING, placingFrom_ = TAG_STARTING;
  uint32_t startMs_ = 0, stateSinceMs_ = 0;
  // handling
  uint32_t rotatingSinceMs_ = 0, lastHandledMs_ = 0, lastFallMs_ = 0;
  uint32_t collapsesSeen_ = 0;
  bool     collapsesKnown_ = false, handled_ = false, handledByRotation_ = false;
  bool     placingByRotation_ = false, fell_ = false;
  // score
  uint8_t  lpi_ = 0, maxLpi_ = 0, components_ = 0;
  uint8_t  presencePts_ = 0, breathingPts_ = 0, co2Pts_ = 0, imuPts_ = 0;
  bool     co2Suppressed_ = false, imuStale_ = false, co2Waiting_ = false, radarSuppressed_ = false;
  bool     radarTainted_ = false;
  uint32_t freshMs_ = 0;
  // CO2 reference and accumulation episode
  uint32_t co2ArmMs_ = 0, co2RefMs_ = 0, co2EpisodeMs_ = 0, lastMarkMs_ = 0, reportedMarkMs_ = 0;
  uint32_t co2WaitMs_ = 0;
  float    co2RefPpm_ = 0.0f, co2Gain_ = 0.0f;
  bool     markSeen_ = false, co2RefKnown_ = false, co2RefSet_ = false, co2RefByPasser_ = false;
  bool     co2Episode_ = false, co2Counted_ = false, co2Reported_ = false;
  // IMU evidence after arming
  uint32_t imuPatterns0_ = 0, imuBody0_ = 0, imuTaps0_ = 0;
  bool     imuFresh_ = false, imuBaselinePending_ = true, imuWaitTaps_ = false;
  // IMU tap groups (times of the recent groups, oldest first)
  static const uint8_t TAP_GROUP_SLOTS = 4;
  static_assert(FUSION_TAP_GROUPS >= 1 && FUSION_TAP_GROUPS <= TAP_GROUP_SLOTS, "FUSION_TAP_GROUPS must be 1-4");
  uint32_t tapGroups_[TAP_GROUP_SLOTS] = {};
  uint8_t  tapGroupCount_ = 0;
  uint32_t tapPatternsSeen_ = 0, lastVibMs_ = 0;
  bool     tapPatternsKnown_ = false, tapPaired_ = false, vibSeen_ = false;
  // alert
  bool     alert_ = false;
  uint32_t aboveSinceMs_ = 0, belowSinceMs_ = 0, alertSinceMs_ = 0;
  uint32_t alerts_ = 0, placements_ = 0;
  bool     shift_ = false, collapse_ = false;
};

// ---------- LD2410C serial protocol (report frames and command ACKs) ----------
// Report : F4 F3 F2 F1 | length (2, LE) | type, 0xAA, target data ..., 0x55, 0x00 | F8 F7 F6 F5
// Command: FD FC FB FA | length (2, LE) | command word (2, LE), value ...        | 04 03 02 01
// ACK    : FD FC FB FA | length (2, LE) | command | 0x0100, status (0 = OK), ... | 04 03 02 01
static const uint8_t LD_REPORT_HEAD[4] = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t LD_REPORT_TAIL[4] = {0xF8, 0xF7, 0xF6, 0xF5};
static const uint8_t LD_CMD_HEAD[4]    = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t LD_CMD_TAIL[4]    = {0x04, 0x03, 0x02, 0x01};
static const uint8_t LD_MAX_PAYLOAD    = 64;
static const uint8_t LD_TYPE_ENGINEERING = 0x01;
static const uint8_t LD_TYPE_BASIC       = 0x02;

struct RadarAck {
  uint16_t command;                  // command word this ACK answers
  uint16_t status;                   // 0 = success
  uint8_t  length;                   // bytes in data[]
  uint8_t  data[LD_MAX_PAYLOAD];
};

class Ld2410Parser {
public:
  enum Result : uint8_t { LD_NONE, LD_FRAME, LD_ACK };

  // Feeds one received byte; returns LD_FRAME or LD_ACK when one is complete.
  Result push(uint8_t b) {
    switch (state_) {
      case S_HEAD:
        reportMatch_ = nextMatch(LD_REPORT_HEAD, reportMatch_, b);
        cmdMatch_    = nextMatch(LD_CMD_HEAD, cmdMatch_, b);
        if (reportMatch_ == 4 || cmdMatch_ == 4) {
          report_ = reportMatch_ == 4;
          reportMatch_ = cmdMatch_ = 0;
          state_ = S_LEN0;
        }
        return LD_NONE;
      case S_LEN0:
        len_ = b;
        state_ = S_LEN1;
        return LD_NONE;
      case S_LEN1:
        len_ |= (uint16_t)b << 8;
        if (len_ < 4 || len_ > LD_MAX_PAYLOAD) {
          errors_++;
          state_ = S_HEAD;
        } else {
          pos_ = 0;
          state_ = S_PAYLOAD;
        }
        return LD_NONE;
      case S_PAYLOAD:
        buf_[pos_++] = b;
        if (pos_ >= len_) {
          tailPos_ = 0;
          state_ = S_TAIL;
        }
        return LD_NONE;
      case S_TAIL: {
        const uint8_t expected = report_ ? LD_REPORT_TAIL[tailPos_] : LD_CMD_TAIL[tailPos_];
        if (b != expected) {
          errors_++;
          state_ = S_HEAD;
          return push(b);                // the byte may start the next frame
        }
        if (++tailPos_ < 4) return LD_NONE;
        state_ = S_HEAD;
        if (report_) {
          if (decodeReport()) {
            frames_++;
            return LD_FRAME;
          }
        } else if (decodeAck()) {
          return LD_ACK;
        }
        errors_++;
        return LD_NONE;
      }
    }
    return LD_NONE;
  }

  const RadarFrame &frame() const { return frame_; }
  const RadarAck &ack() const { return ack_; }
  uint32_t errors() const { return errors_; }
  uint32_t frames() const { return frames_; }

private:
  enum State : uint8_t { S_HEAD, S_LEN0, S_LEN1, S_PAYLOAD, S_TAIL };

  static uint8_t nextMatch(const uint8_t *pattern, uint8_t matched, uint8_t b) {
    if (b == pattern[matched]) return (uint8_t)(matched + 1);
    return b == pattern[0] ? 1 : 0;
  }

  static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }

  bool decodeReport() {
    if (len_ < 13 || buf_[1] != 0xAA) return false;
    if (buf_[len_ - 2] != 0x55 || buf_[len_ - 1] != 0x00) return false;
    RadarFrame &f = frame_;
    const uint8_t state = buf_[2] & 0x07;  // 4-6 = auto-threshold status (FW 2.44+), not a target
    f.target       = state <= RADAR_BOTH ? state : (uint8_t)RADAR_NONE;
    f.movingCm     = u16(&buf_[3]);
    f.movingEnergy = buf_[5];
    f.stillCm      = u16(&buf_[6]);
    f.stillEnergy  = buf_[8];
    f.detectCm     = u16(&buf_[9]);
    f.engineering  = false;
    f.maxMovingGate = f.maxStillGate = 0;
    for (uint8_t i = 0; i < RADAR_GATES; i++) f.gateMoving[i] = f.gateStill[i] = 0;
    if (buf_[0] == LD_TYPE_BASIC) return true;
    if (buf_[0] != LD_TYPE_ENGINEERING) return false;
    const uint8_t n = buf_[11], m = buf_[12];
    if (n >= RADAR_GATES || m >= RADAR_GATES) return false;
    const uint16_t need = (uint16_t)(13 + (n + 1) + (m + 1) + 2);
    if (need > len_) return false;
    for (uint8_t i = 0; i <= n; i++) f.gateMoving[i] = buf_[13 + i];
    for (uint8_t i = 0; i <= m; i++) f.gateStill[i] = buf_[14 + n + i];
    f.maxMovingGate = n;
    f.maxStillGate = m;
    f.engineering = true;
    return true;
  }

  bool decodeAck() {
    const uint16_t word = u16(&buf_[0]);
    if (!(word & 0x0100)) return false;
    ack_.command = (uint16_t)(word & ~0x0100);
    ack_.status  = u16(&buf_[2]);
    ack_.length  = (uint8_t)(len_ - 4);
    for (uint8_t i = 0; i < ack_.length; i++) ack_.data[i] = buf_[4 + i];
    return true;
  }

  State    state_ = S_HEAD;
  bool     report_ = false;
  uint8_t  reportMatch_ = 0, cmdMatch_ = 0, tailPos_ = 0;
  uint16_t len_ = 0, pos_ = 0;
  uint8_t  buf_[LD_MAX_PAYLOAD] = {};
  RadarFrame frame_ = {};
  RadarAck ack_ = {};
  uint32_t errors_ = 0, frames_ = 0;
};

// =========================== LOCALIZATION ENGINE ===========================
// Wi-Fi FTM (IEEE 802.11mc round-trip time) gives the distance from the tag to
// each ESP32-C3 anchor; with three or more anchors at known floor positions
// the tag works out its own 2D position. The anchors advertise their number
// and position in their Wi-Fi name: VTA<id>_<x>_<y>_<h>, in centimetres.
static const uint8_t LOC_MAX_ANCHOR_ID = 9;    // anchors 1-9
static const uint8_t LOC_MAX_ANCHORS   = 6;    // used at once (and carried in the radio packet)
static const float   LOC_LINE_M        = 0.3f; // anchors closer than this to one straight line: mirror ambiguity
static const uint8_t LOC_CAL_POINTS    = 3;    // calibration distances kept per anchor
static const float   LOC_CAL_SPAN_M    = 1.0f; // points must span this much for a slope to be fitted
static const float   LOC_CAL_SAME_M    = 0.3f; // a new point this close to an old one replaces it

static_assert(LOC_RANGE_WINDOW >= 1 && LOC_RANGE_WINDOW <= 15, "LOC_RANGE_WINDOW must be 1-15");

struct AnchorInfo {
  uint8_t id;                        // 1-9
  float   x, y, z;                   // m; z = antenna height above the floor
};

struct AnchorSsid {
  // "VTA3_450_600_120" -> anchor 3 at x 4.50 m, y 6.00 m, 1.20 m high. False
  // for anything else, including an anchor not set up yet (number 0).
  static bool parse(const char *ssid, AnchorInfo &a) {
    const size_t pre = strlen(LOC_SSID_PREFIX);
    if (ssid == nullptr || strncmp(ssid, LOC_SSID_PREFIX, pre) != 0) return false;
    const char *p = ssid + pre;
    if (*p < '1' || *p > '0' + LOC_MAX_ANCHOR_ID) return false;
    const uint8_t id = (uint8_t)(*p - '0');
    p++;
    long v[3];
    for (uint8_t i = 0; i < 3; i++) {
      if (*p != '_') return false;
      p++;
      if (!(*p == '-' || (*p >= '0' && *p <= '9'))) return false;
      char *end = nullptr;
      v[i] = strtol(p, &end, 10);
      if (end == p || v[i] < -32768 || v[i] > 32767) return false;
      p = end;
    }
    if (*p != '\0') return false;
    a.id = id;
    a.x = v[0] / 100.0f;
    a.y = v[1] / 100.0f;
    a.z = v[2] / 100.0f;
    return true;
  }
};

// The last LOC_RANGE_WINDOW ranges to one anchor: their median (robust to the
// odd reflection) and their spread.
class RangeFilter {
public:
  void reset() { count_ = 0; head_ = 0; }
  void add(float m) {
    buf_[head_] = m;
    head_ = (uint8_t)((head_ + 1) % LOC_RANGE_WINDOW);
    if (count_ < LOC_RANGE_WINDOW) count_++;
  }
  uint8_t count() const { return count_; }
  float median() const {
    float v[LOC_RANGE_WINDOW];
    return sorted(v) ? middle(v, count_) : 0.0f;
  }
  // Median absolute deviation, scaled to a standard deviation (m).
  float spread() const {
    float v[LOC_RANGE_WINDOW];
    if (!sorted(v)) return 0.0f;
    const float m = middle(v, count_);
    for (uint8_t i = 0; i < count_; i++) v[i] = fabsf(v[i] - m);
    sortValues(v, count_);
    return 1.4826f * middle(v, count_);
  }

private:
  bool sorted(float *v) const {
    if (count_ == 0) return false;
    for (uint8_t i = 0; i < count_; i++) v[i] = buf_[i];
    sortValues(v, count_);
    return true;
  }
  static void sortValues(float *v, uint8_t n) {
    for (uint8_t i = 1; i < n; i++) {
      const float key = v[i];
      int j = (int)i - 1;
      while (j >= 0 && v[j] > key) {
        v[j + 1] = v[j];
        j--;
      }
      v[j + 1] = key;
    }
  }
  static float middle(const float *v, uint8_t n) { return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]); }

  float   buf_[LOC_RANGE_WINDOW] = {};
  uint8_t count_ = 0, head_ = 0;
};

// ESP32 FTM ranges carry a bias of up to a few metres (and sometimes a small
// scale error) that differs per anchor. 'k' measures it at 1-3 tape-measured
// distances and fits  measured = a * true + b.
struct RangeCal {
  // One point, or points closer together than LOC_CAL_SPAN_M: offset only
  // (a = 1). A slope outside 0.8-1.25 is not believed: offset only, and false
  // is returned. rms = fit error of the points (m).
  static bool fit(const float *truth, const float *meas, uint8_t n, float &a, float &b, float &rms) {
    a = 1.0f;
    b = 0.0f;
    rms = 0.0f;
    if (n == 0) return true;
    float mt = 0.0f, mm = 0.0f, tmin = truth[0], tmax = truth[0];
    for (uint8_t i = 0; i < n; i++) {
      mt += truth[i];
      mm += meas[i];
      if (truth[i] < tmin) tmin = truth[i];
      if (truth[i] > tmax) tmax = truth[i];
    }
    mt /= n;
    mm /= n;
    bool slopeOk = true;
    if (n >= 2 && tmax - tmin >= LOC_CAL_SPAN_M) {
      double sxx = 0.0, sxy = 0.0;
      for (uint8_t i = 0; i < n; i++) {
        const double dx = truth[i] - mt;
        sxx += dx * dx;
        sxy += dx * (meas[i] - mm);
      }
      const float slope = sxx > 1e-9 ? (float)(sxy / sxx) : 1.0f;
      if (slope >= 0.8f && slope <= 1.25f) a = slope;
      else slopeOk = false;
    }
    b = mm - a * mt;
    double s = 0.0;
    for (uint8_t i = 0; i < n; i++) {
      const double e = meas[i] - (a * truth[i] + b);
      s += e * e;
    }
    rms = (float)sqrt(s / n);
    return slopeOk;
  }
  // The true range for a measured one.
  static float apply(float meas, float a, float b) { return (meas - b) / (a > 0.5f ? a : 1.0f); }
  // Adds a point (true t, measured m) and returns the new count: replaces a
  // point within LOC_CAL_SAME_M of t, else appends, else replaces the nearest.
  static uint8_t addPoint(float *truth, float *meas, uint8_t n, float t, float m) {
    int near = -1;
    float best = 0.0f;
    for (uint8_t i = 0; i < n; i++) {
      const float d = fabsf(truth[i] - t);
      if (near < 0 || d < best) {
        near = i;
        best = d;
      }
    }
    if (near >= 0 && (best <= LOC_CAL_SAME_M || n >= LOC_CAL_POINTS)) {
      truth[near] = t;
      meas[near] = m;
      return n;
    }
    truth[n] = t;
    meas[n] = m;
    return (uint8_t)(n + 1);
  }
};

struct LocRange {
  float x, y;                        // anchor floor position (m)
  float r;                           // horizontal range to it (m)
  float sigma;                       // its uncertainty (m)
};

struct LocFix {
  bool    valid, poorGeometry;
  float   x, y, err;                 // m; err = +/- estimate
  float   gdop, rms;                 // geometry factor, residual RMS (m)
  uint8_t used;                      // anchors in the solution
  int8_t  outlier;                   // input index left out as a blocked path, -1 = none
  float   outlierResidual;           // m
};

class LocSolver {
public:
  // FTM measures the straight line to the anchor; the floor distance follows
  // from the height difference.
  static float horizontalRange(float slant, float dz) {
    const float h2 = slant * slant - dz * dz;
    return h2 > 0.01f ? sqrtf(h2) : 0.1f;
  }

  // 2D position from three or more ranges. With four or more, one anchor that
  // disagrees with all the others (a blocked, reflected path) is left out.
  static void solve(const LocRange *in, uint8_t n, LocFix &fix) {
    fix.valid = false;
    fix.poorGeometry = false;
    fix.x = fix.y = fix.err = fix.gdop = fix.rms = 0.0f;
    fix.used = 0;
    fix.outlier = -1;
    fix.outlierResidual = 0.0f;
    if (n < 3) return;
    float x, y, rms, gdop, line;
    if (!fit(in, n, -1, x, y, rms, gdop, line)) return;
    uint8_t used = n;
    float ambiguity = 0.0f;             // m between two equally good explanations
    if (n >= 4) {
      // Leave each anchor out in turn. A blocked path only makes a range
      // longer, so an anchor is a candidate when it measures more than
      // LOC_OUTLIER_M beyond what the others place it at; the candidate whose
      // removal leaves the most consistent fix is left out. Two candidates
      // can both fit (the blocked range then matches the mirror point of two
      // other anchors): the +/- is widened to cover the other one as well.
      int best = -1;
      float bx = 0, by = 0, brms = 0, bgdop = 0, bline = 0, res = 0;
      float candX[LOC_MAX_ANCHORS], candY[LOC_MAX_ANCHORS];
      uint8_t cands = 0;
      for (uint8_t k = 0; k < n && k < LOC_MAX_ANCHORS; k++) {
        float xk, yk, rk, gk, lk;
        if (!fit(in, n, k, xk, yk, rk, gk, lk)) continue;
        const float excess = in[k].r - hypotf(xk - in[k].x, yk - in[k].y);
        if (excess <= LOC_OUTLIER_M || rk >= 0.5f * LOC_OUTLIER_M || gk > LOC_MAX_GDOP) continue;
        candX[cands] = xk;
        candY[cands++] = yk;
        if (best >= 0 && rk >= brms) continue;
        best = k;
        bx = xk;
        by = yk;
        brms = rk;
        bgdop = gk;
        bline = lk;
        res = excess;
      }
      if (best >= 0) {
        for (uint8_t c = 0; c < cands; c++) {
          const float apart = hypotf(candX[c] - bx, candY[c] - by);
          if (apart > ambiguity) ambiguity = apart;
        }
        x = bx;
        y = by;
        rms = brms;
        gdop = bgdop;
        line = bline;
        used = (uint8_t)(n - 1);
        fix.outlier = (int8_t)best;
        fix.outlierResidual = res;
      }
    }
    float sigma = 0.0f;
    uint8_t m = 0;
    for (uint8_t i = 0; i < n; i++) {
      if ((int)i == fix.outlier) continue;
      sigma += in[i].sigma;
      m++;
    }
    sigma = m ? sigma / m : 0.0f;
    fix.valid = true;
    fix.x = x;
    fix.y = y;
    fix.rms = rms;
    fix.gdop = gdop;
    fix.used = used;
    // Anchors on one line cannot tell the position from its mirror image.
    fix.poorGeometry = gdop > LOC_MAX_GDOP || line < LOC_LINE_M;
    float e = gdop * (rms > sigma ? rms : sigma);
    if (ambiguity > e) e = ambiguity;
    fix.err = e > LOC_MIN_ERR_M ? e : LOC_MIN_ERR_M;
  }

private:
  // Linear least-squares start, then weighted Gauss-Newton on the ranges.
  // `skip` = an input left out (-1 = none); `line` = how far the anchors are
  // from lying on one straight line (m). False if no position can be formed.
  static bool fit(const LocRange *in, uint8_t n, int skip, float &x, float &y, float &rms, float &gdop, float &line) {
    int ref = -1;
    double cx = 0.0, cy = 0.0;
    uint8_t m = 0;
    for (uint8_t i = 0; i < n; i++) {
      if ((int)i == skip) continue;
      if (ref < 0) ref = i;
      cx += in[i].x;
      cy += in[i].y;
      m++;
    }
    if (m < 3) return false;
    cx /= m;
    cy /= m;
    // Spread of the anchors across their main axis, and that axis' normal.
    double sxx = 0, sxy = 0, syy = 0;
    for (uint8_t i = 0; i < n; i++) {
      if ((int)i == skip) continue;
      const double dx = in[i].x - cx, dy = in[i].y - cy;
      sxx += dx * dx;
      sxy += dx * dy;
      syy += dy * dy;
    }
    sxx /= m;
    sxy /= m;
    syy /= m;
    const double half = 0.5 * (sxx + syy), q = sqrt(0.25 * (sxx - syy) * (sxx - syy) + sxy * sxy);
    const double minorVar = half - q > 0.0 ? half - q : 0.0;
    double nx = sxx <= syy ? 1.0 : 0.0, ny = sxx <= syy ? 0.0 : 1.0;
    if (fabs(sxy) > 1e-9) {
      nx = sxy;
      ny = (half - q) - sxx;
      const double len = sqrt(nx * nx + ny * ny);
      nx /= len;
      ny /= len;
    }
    // Subtracting the reference anchor's circle gives linear equations.
    double a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
    const LocRange &r0 = in[ref];
    for (uint8_t i = 0; i < n; i++) {
      if ((int)i == skip || (int)i == ref) continue;
      const double ax = 2.0 * (in[i].x - r0.x), ay = 2.0 * (in[i].y - r0.y);
      const double b = (double)r0.r * r0.r - (double)in[i].r * in[i].r + (double)in[i].x * in[i].x -
                       (double)r0.x * r0.x + (double)in[i].y * in[i].y - (double)r0.y * r0.y;
      a11 += ax * ax;
      a12 += ax * ay;
      a22 += ay * ay;
      b1 += ax * b;
      b2 += ay * b;
    }
    const double det0 = a11 * a22 - a12 * a12;
    double px = cx + nx, py = cy + ny;  // anchors on a line: start 1 m to one side of it
    if (fabs(det0) > 1e-6 * (a11 + a22 + 1e-9) * (a11 + a22 + 1e-9)) {
      px = (a22 * b1 - a12 * b2) / det0;
      py = (a11 * b2 - a12 * b1) / det0;
    }
    for (uint8_t it = 0; it < 20; it++) {
      double h11 = 0, h12 = 0, h22 = 0, g1 = 0, g2 = 0;
      for (uint8_t i = 0; i < n; i++) {
        if ((int)i == skip) continue;
        const double dx = px - in[i].x, dy = py - in[i].y;
        double d = sqrt(dx * dx + dy * dy);
        if (d < 1e-3) d = 1e-3;
        const double ux = dx / d, uy = dy / d, res = d - in[i].r;
        const double s = in[i].sigma > 0.05f ? in[i].sigma : 0.05;
        const double w = 1.0 / (s * s);
        h11 += w * ux * ux;
        h12 += w * ux * uy;
        h22 += w * uy * uy;
        g1 += w * ux * res;
        g2 += w * uy * res;
      }
      const double det = h11 * h22 - h12 * h12;
      if (det < 1e-12) break;
      double sx = -(h22 * g1 - h12 * g2) / det, sy = -(h11 * g2 - h12 * g1) / det;
      const double step = sqrt(sx * sx + sy * sy);
      if (step > 5.0) {                 // weak geometry: no wild jumps
        sx *= 5.0 / step;
        sy *= 5.0 / step;
      }
      px += sx;
      py += sy;
      if (sx * sx + sy * sy < 1e-8) break;
    }
    // Residuals and the geometry factor of the anchors as seen from the fix.
    double sum = 0, j11 = 0, j12 = 0, j22 = 0;
    for (uint8_t i = 0; i < n; i++) {
      if ((int)i == skip) continue;
      const double dx = px - in[i].x, dy = py - in[i].y;
      double d = sqrt(dx * dx + dy * dy);
      if (d < 1e-3) d = 1e-3;
      const double res = d - in[i].r;
      sum += res * res;
      j11 += (dx / d) * (dx / d);
      j12 += (dx / d) * (dy / d);
      j22 += (dy / d) * (dy / d);
    }
    const double detJ = j11 * j22 - j12 * j12;
    if (!isfinite(px) || !isfinite(py)) return false;
    x = (float)px;
    y = (float)py;
    rms = (float)sqrt(sum / m);
    gdop = detJ > 1e-9 ? (float)sqrt((j11 + j22) / detJ) : 99.0f;
    line = (float)sqrt(minorVar);
    return true;
  }
};

// Smooths the fixes of a still tag; starts again when the tag is handled, and
// follows a real move once two fixes in a row agree on it.
class LocTracker {
public:
  void reset() {
    have_ = false;
    jumps_ = 0;
  }
  void update(const LocFix &f, uint32_t now) {
    if (!f.valid) return;
    if (have_ && hypotf(f.x - x_, f.y - y_) > LOC_JUMP_M && ++jumps_ < 2) return;
    if (!have_ || jumps_ >= 2) {
      have_ = true;
      x_ = f.x;
      y_ = f.y;
      err_ = f.err;
    } else {
      const float dt = Elapsed::ms(now, lastMs_) / 1000.0f;
      const float a = dt / (dt + LOC_SMOOTH_S);
      x_ += a * (f.x - x_);
      y_ += a * (f.y - y_);
      err_ += a * (f.err - err_);
    }
    jumps_ = 0;
    used_ = f.used;
    poor_ = f.poorGeometry;
    lastMs_ = now;
  }
  bool valid(uint32_t now) const { return have_ && Elapsed::ms(now, lastMs_) <= LOC_FIX_MAX_AGE_MS; }
  float x() const { return x_; }
  float y() const { return y_; }
  float err() const { return err_; }
  uint8_t used() const { return used_; }
  bool poorGeometry() const { return poor_; }

private:
  bool     have_ = false, poor_ = false;
  uint8_t  jumps_ = 0, used_ = 0;
  float    x_ = 0.0f, y_ = 0.0f, err_ = 0.0f;
  uint32_t lastMs_ = 0;
};

// ---- RADIO PACKET (the tag sends it by ESP-NOW; FTM_Anchor_ESP32C3 has the same copy) ----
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

static_assert(sizeof(RadioAnchor) == 11, "radio anchor layout");
static_assert(sizeof(TagRadioPacket) == 42 + 11 * LOC_MAX_ANCHORS, "radio packet layout");
static_assert(sizeof(TagRadioPacket) <= 250, "ESP-NOW payload limit");
// ========================== END OF DETECTION ENGINE ==========================

// ============================== HARDWARE LAYER ==============================
// ---------- MPU6050 registers ----------
static const uint8_t  MPU_ADDR_LOW      = 0x68;   // AD0 = GND
static const uint8_t  MPU_ADDR_HIGH     = 0x69;   // AD0 = VCC
static const uint8_t  REG_SMPLRT_DIV    = 0x19;
static const uint8_t  REG_CONFIG        = 0x1A;
static const uint8_t  REG_GYRO_CONFIG   = 0x1B;
static const uint8_t  REG_ACCEL_CONFIG  = 0x1C;
static const uint8_t  REG_ACCEL_CONFIG2 = 0x1D;   // MPU6500-family clones only
static const uint8_t  REG_INT_ENABLE    = 0x38;
static const uint8_t  REG_ACCEL_XOUT_H  = 0x3B;
static const uint8_t  REG_PWR_MGMT_1    = 0x6B;
static const uint8_t  REG_PWR_MGMT_2    = 0x6C;
static const uint8_t  REG_WHO_AM_I      = 0x75;
static const uint8_t  VAL_DEVICE_RESET  = 0x80;
static const uint8_t  VAL_CLOCK_PLL_X   = 0x01;
static const uint8_t  VAL_DLPF_184HZ    = 0x01;   // accel 184 Hz / gyro 188 Hz, 1 kHz output
static const uint8_t  VAL_GYRO_500DPS   = 0x08;
static const uint8_t  VAL_ACCEL_4G      = 0x08;
static const float    ACCEL_LSB_PER_G   = 8192.0f;
static const float    GYRO_LSB_PER_DPS  = 65.5f;

// ---------- SCD40 commands (Sensirion SCD4x datasheet) ----------
static const uint8_t  SCD_ADDR                 = 0x62;
static const uint16_t SCD_CMD_START_PERIODIC   = 0x21B1;
static const uint16_t SCD_CMD_READ_MEASUREMENT = 0xEC05;
static const uint16_t SCD_CMD_STOP_PERIODIC    = 0x3F86;
static const uint16_t SCD_CMD_DATA_READY       = 0xE4B8;
static const uint16_t SCD_CMD_GET_SERIAL       = 0x3682;
static const uint16_t SCD_CMD_SET_ASC          = 0x2416;
static const uint16_t SCD_CMD_SET_ALTITUDE     = 0x2427;
static const uint32_t SCD_POWERUP_MS           = 1000;   // >= 30 ms after power-up (datasheet v1.7)
static const uint32_t SCD_STOP_MS              = 500;    // after stop_periodic_measurement
static const uint32_t SCD_CMD_MS               = 2;      // 1 ms execution time + margin
static const uint8_t  SCD_MAX_ERRORS           = 3;

// ---------- LD2410C commands ----------
static const uint16_t LD_CMD_SET_GATES      = 0x0060;
static const uint16_t LD_CMD_READ_PARAMS    = 0x0061;
static const uint16_t LD_CMD_ENGINEERING_ON = 0x0062;
static const uint16_t LD_CMD_READ_FIRMWARE  = 0x00A0;
static const uint16_t LD_CMD_RESTART        = 0x00A3;
static const uint16_t LD_CMD_SET_RESOLUTION = 0x00AA;
static const uint16_t LD_CMD_GET_RESOLUTION = 0x00AB;
static const uint16_t LD_CMD_END_CONFIG     = 0x00FE;
static const uint16_t LD_CMD_ENABLE_CONFIG  = 0x00FF;
static const uint32_t LD_ACK_TIMEOUT_MS     = 300;
static const uint32_t LD_CMD_GAP_MS         = 50;     // pause after each ACK (reference drivers)
static const uint32_t LD_BOOT_MS            = 1000;   // radar start-up time
static const uint32_t LD_SLOW_RETRY_MS      = 30000;  // after repeated configuration failures
static const uint32_t LD_RESTART_MS         = 2000;   // radar reboot after a resolution change
static const uint8_t  LD_MAX_ENG_ATTEMPTS   = 3;      // then stay in basic mode (presence only)

// ---------- Localization ----------
static const uint8_t  BROADCAST_MAC[6]  = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};   // ESP-NOW to every anchor
static const uint8_t  FTM_NO_ANSWER     = 0xFF;   // AnchorTrack.lastStatus: no FTM report came back

static const uint32_t TEST_COUNTDOWN_S  = 3;
static const uint32_t TEST_FINALISE_MS  = 3000;
static const uint8_t  SCENARIO_COUNT    = 13;
static const uint16_t LOC_TEST_SAMPLES  = 240;    // T13 positions kept for the spread

struct RawFrame {
  int16_t ax, ay, az, temp, gx, gy, gz;
};

enum SensorState : uint8_t {
  SENSOR_SEARCHING,
  SENSOR_CALIBRATING,
  SENSOR_RUNNING,
  SENSOR_FAULT
};

struct AcquisitionState {             // owned by the I2C task
  SensorState state;
  bool        calibrated;
  uint32_t    faults, recoveries;
  uint32_t    sampleRate;
  float       tempC;
  float       hfPeak;
};

struct ImuSnapshot {                  // IMU copy shared with the main loop
  SensorState       state;
  uint8_t           address, whoAmI;
  ImuStatus         status;
  CalibrationResult cal;
  uint32_t          faults, recoveries;
  uint32_t          sampleRate;
  float             tempC;
  float             hfPeak;
};

enum ScdStep : uint8_t {
  SCD_BOOT, SCD_STOP, SCD_GET_SERIAL, SCD_READ_SERIAL, SCD_SET_ASC, SCD_SET_ALTITUDE, SCD_START,
  SCD_IDLE, SCD_READ_READY, SCD_READ_DATA, SCD_RETRY
};

struct ScdDriver {                    // owned by the I2C task
  uint8_t  step;
  uint32_t dueMs;                     // the step runs at or after this time
  uint8_t  errors;
  bool     found, running, fault;
  uint16_t serial[3];
  uint32_t lastDataMs;
  uint32_t faults, recoveries, missing, readings;
};

struct Co2Snapshot {
  Co2Status status;
  bool      found, running, fault;
  uint16_t  serial[3];
  uint32_t  faults, recoveries, readings;
};

struct RadarHealth {                  // owned by the radar task
  bool     responding, configured, engineering, fault, paramsRead, gatesWritten;
  uint8_t  fwMajor, fwMinor;
  uint32_t fwBugfix;
  uint8_t  maxMovingGate, maxStillGate;
  uint16_t unmannedS;
  uint8_t  movingSens[RADAR_GATES], stillSens[RADAR_GATES];
  uint32_t faults, recoveries, configAttempts, configFailures, parseErrors;
  uint8_t  engineeringFailures;
  float    fps;
};

struct RadarSnapshot {
  RadarStatus status;
  RadarHealth health;
};

// Everything the uplink needs (sent by ESP-NOW as TagRadioPacket; a LoRa link can carry the same).
struct TagPacket {
  const char *nodeId;
  uint32_t uptimeS;
  uint8_t  state, lpi, components;
  bool     alert, alertLatched;
  bool     radarOk, presence, breathing;
  float    targetDistM, breathBpm;
  bool     co2Ok, co2Rise;
  uint16_t co2Ppm;
  float    co2RatePpmMin, tempC, rhPct;
  uint8_t  co2Band;
  bool     imuOk, imuMovement, vibration, structuralShift, collapse;
  uint8_t  locState;                  // LocState
  bool     locFix;
  float    xM, yM, locErrM;           // tag position on the floor and its +/- (m)
  uint8_t  locAnchors;                // anchors in the fix
};

struct AnchorTrack {                  // owned by the localization task
  bool        known;                  // seen in a recent scan
  AnchorInfo  info;
  uint8_t     mac[6];
  int8_t      scanRssi, ftmRssi;      // dBm, 0 = unknown
  uint32_t    seenMs, rangeMs;        // last scan sighting, last good range (0 = none)
  RangeFilter filter;                 // ranges after the calibration offset
  uint32_t    ok, failed;
  uint8_t     lastStatus;             // wifi_ftm_status_t, or FTM_NO_ANSWER
  bool        used, outlier;          // in the last fix / left out of it
};

struct AnchorView {                   // copy shown in reports and sent by radio
  uint8_t  id;
  float    x, y, z;
  int8_t   rssi;
  float    rangeM;                    // filtered straight-line range, 0 = none
  float    floorM;                    // the same along the floor (height taken out), 0 = none
  bool     fresh, used, outlier;
  uint32_t ok, failed;
  uint8_t  lastStatus;
  uint8_t  calN;                      // calibration points (0 = none, or an old v1.1 offset when calB != 0)
  float    calA, calB;                // measured = calA * true + calB
};

struct AnchorCal {                    // 'k' calibration of one anchor, kept in flash (vtag-loc / k<id>)
  uint8_t n;                          // points
  float   truth[LOC_CAL_POINTS], meas[LOC_CAL_POINTS];
  float   a, b, rms;                  // measured = a * true + b
  bool    slopeDropped, legacy;       // legacy: one offset saved by v1.1, no points
};

struct LocSnapshot {
  uint8_t    state;                   // LocState
  uint8_t    anchorCount;
  AnchorView anchors[LOC_MAX_ANCHORS];
  bool       fix, poorGeometry;
  bool       moving;                  // tag being handled: position restarts once it is placed
  float      x, y, err;
  uint8_t    used;
  uint32_t   solveSeq, scans, radioSent, radioFailed;
};

enum TestPhase : uint8_t {
  TEST_IDLE,
  TEST_COUNTDOWN,
  TEST_RUNNING
};

enum ScenarioId : uint8_t {
  SC_BASELINE, SC_PLACEMENT, SC_PASSER_BY, SC_STILL_PERSON, SC_CO2_VOID, SC_BREATH_PUFF,
  SC_TAPPING, SC_FAST_KNOCKING, SC_VIBRATION, SC_FULL_VICTIM, SC_SAFETY, SC_RADAR_FAULT, SC_LOCATION
};

static const uint8_t NEED_RADAR = 0x01;   // the scenario needs a responding radar
static const uint8_t NEED_CO2   = 0x02;   // ... a running, warmed-up CO2 sensor
static const uint8_t NEED_LOC   = 0x04;   // ... 3 or more anchors answering

struct ScenarioDef {
  const char *key;
  const char *title;
  const char *action;
  const char *expected;
  uint32_t    durationMs;
  bool        needsArmed;
  uint8_t     needs;                  // NEED_* sensors besides the IMU
};

struct TestCounters {
  uint32_t taps, patterns, withdrawn, body, vibration, shifts, collapses, imuFaults, imuRecoveries;
  uint32_t presences, breathings, radarRejections, radarFaults, radarRecoveries;
  uint32_t co2Rises, co2Rejections, co2Jumps, co2Faults, co2Recoveries;
  uint32_t alerts, placements;
};

struct TestContext {
  TestPhase    phase;
  uint8_t      scenario;
  uint32_t     phaseStartMs;
  uint32_t     countdownShown;
  bool         windowClosed;
  TestCounters start;
  uint8_t      maxLpi;
  uint32_t     armed, holdOffs, settlings, passerBy, puffs, co2Ignored;
  float        maxShiftDeg, fallMs, impactG, maxRate, bestBpm, presenceDist;
  // seen in the snapshots during the window (also evidence that began before GO)
  bool         alertSeen, co2PtsSeen, accumulationSeen, presenceSeen, breathingSeen;
  bool         alertAtGo, co2RunningAtGo, presenceAtGo, breathingAtGo;
  bool         sensorLost;            // a sensor the scenario needs stopped during the window
  // T13 localization: position updates in the window and the fixes among them
  uint32_t     locUpdates, locFixes, lastSolveSeq;
  uint8_t      locMaxUsed;
  uint16_t     locSamples;
  float        locX[LOC_TEST_SAMPLES], locY[LOC_TEST_SAMPLES];
  bool         truthGiven;            // '13 x y': the tape-measured spot
  float        truthX, truthY;
};

struct LocStats {                     // T13 result
  float fixPct;                       // updates with a fix from 3+ anchors (%)
  float meanX, meanY;                 // mean position (m)
  float spread95;                     // radius around the mean holding 95 % of the fixes (m)
  float error;                        // mean position to the true spot (m), when given
};

static const ScenarioDef SCENARIOS[SCENARIO_COUNT] = {
  {"baseline", "Baseline - empty scene (no victim)",
   "Keep everyone more than 3 m from the tag and out of the radar's view. Do not touch the tag.",
   "No radar presence, no CO2 rise, no IMU movement, LPI stays below 75, no alert", 60000UL, true,
   NEED_RADAR | NEED_CO2},
  {"placement", "Rescuer placement hold-off",
   "Pick the tag up, move it for ~5 s, put it down, stay beside it ~20 s, then walk away beyond 3 m.",
   "Handling detected -> HOLD-OFF (60 s) -> ARMED again; no alert", 110000UL, false, 0},
  {"passer_by", "Passer-by rejection",
   "Walk past the tag at 1-2 m without stopping, 3 times; between passes stay beyond 3 m for at least 6 s.",
   "Walking / transient targets rejected; no radar presence; no alert", 60000UL, true, NEED_RADAR},
  {"still_person", "Still person - radar presence and breathing",
   "Sit or lie still 1-2 m in front of the radar, breathing normally, for the whole test.",
   "Radar presence confirmed (+40); breathing rhythm reported when found (+15)", 90000UL, true, NEED_RADAR},
  {"co2_void", "CO2 accumulation in a confined void",
   "Put the tag in a large box / under a covered table with a person breathing normally inside, wait until "
   "the tag is ARMED, then start (or breathe gently towards the sensor from 20-30 cm every few seconds).",
   "Sustained CO2 rise counted by the fusion (+25)", 240000UL, true, NEED_CO2},
  {"breath_puff", "Rescuer breath rejection",
   "Exhale ONCE strongly onto the CO2 sensor, then step back beyond 3 m and wait.",
   "Isolated breath puff not counted: no CO2 accumulation, no alert", 120000UL, true, NEED_CO2},
  {"tapping", "Victim tapping (IMU)",
   "Knock firmly on the surface 15-30 cm from the tag 3-5 times, about 2 knocks per second.",
   "Tap pattern confirmed -> IMU movement (+20)", 20000UL, true, 0},
  {"fast_knocking", "Fast knocking (frightened victim)",
   "Knock rapidly on the surface 15-30 cm from the tag, 5-8 knocks per second, for about 3 s.",
   "Tap pattern confirmed, NOT classified as vibration", 20000UL, true, 0},
  {"vibration", "Ambient vibration rejection",
   "Hold a vibrating phone (or small motor) on the surface within 10 cm of the tag for 5+ s.",
   "Vibration detected; no tap pattern; no alert", 20000UL, true, 0},
  {"full_victim", "Full victim simulation (VICTIM ALERT)",
   "A person gets into place BEFORE the tag is placed: lies still within 1.5 m in a confined space (box / "
   "covered table), breathing normally; once the tag is ARMED start the test, then knock 3-5 times every ~20 s.",
   "LPI >= 75 for 3 s -> VICTIM ALERT", 300000UL, true, NEED_RADAR},
  {"safety", "Structural shift / secondary collapse",
   "Tilt the base plate 10-15 deg and leave it, OR drop the tag 20-30 cm onto a cushion.",
   "Shift or collapse safety alert; no victim alert", 30000UL, true, 0},
  {"radar_fault", "Radar fault and auto-recovery",
   "Disconnect the radar TX wire (GPIO 18) for ~5 s, then reconnect it.",
   "Radar fault detected and recovered; IMU and CO2 keep running", 40000UL, false, NEED_RADAR},
  {"location", "Localization (Wi-Fi FTM to the anchors)",
   "Put the tag down at a spot among the anchors and leave it still for the whole test. Type '13 x y' with the "
   "tape-measured position in metres to check the error as well.",
   "A position from 3+ anchors in >= 80 % of updates, 95 % of them within 1.0 m (error <= 1.5 m if x y given)",
   60000UL, false, NEED_LOC}
};

static ImuDetector       g_detector;
static ImuCalibrator     g_calibrator;
static CalibrationPolicy g_calPolicy;
static AcquisitionState  g_acq = {SENSOR_SEARCHING, false, 0, 0, 0, NAN, 0.0f};
static ImuSnapshot       g_imuSnap;
static portMUX_TYPE      g_imuMux = portMUX_INITIALIZER_UNLOCKED;
static ScdDriver         g_scd = {SCD_BOOT, SCD_POWERUP_MS, 0, false, false, false, {0, 0, 0}, 0, 0, 0, 0, 0};
static Co2Detector       g_co2;
static Co2Snapshot       g_co2Snap;
static portMUX_TYPE      g_co2Mux = portMUX_INITIALIZER_UNLOCKED;
static Ld2410Parser      g_ldParser;
static RadarDetector     g_radar;
static RadarHealth       g_radarHealth;
static RadarSnapshot     g_radarSnap;
static portMUX_TYPE      g_radarMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t          g_lastRadarFrameMs = 0;
static uint32_t          g_radarFrameCount = 0;
static FusionCore        g_fusion;           // owned by the fusion task
static FusionStatus      g_fusionSnap;
static portMUX_TYPE      g_fusionMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     g_armRequest = false;
static QueueHandle_t     g_imuEvents = nullptr;
static QueueHandle_t     g_tagEvents = nullptr;
static volatile bool     g_recalRequest = false;
static volatile bool     g_radarReconfigure = false;
static uint8_t           g_mpuAddr = MPU_ADDR_LOW;
static uint8_t           g_whoAmI = 0;
static TestContext       g_test;
static uint8_t           g_results[SCENARIO_COUNT];   // 0 = not run, 1 = pass, 2 = fail, 3 = invalid
static uint32_t          g_lastReportMs = 0;
static uint32_t          g_reportNo = 0;
static uint32_t          g_infoLastMs = 0;
static uint32_t          g_infoSuppressed = 0;
static bool              g_infoStarted = false;
static bool              g_gateView = false;
static LocSnapshot       g_locSnap;
static portMUX_TYPE      g_locMux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t g_ftmDone = nullptr;    // given by the FTM report event
static volatile uint8_t  g_calAnchor = 0;        // 'k': anchor to calibrate (0 = none)
static volatile float    g_calMetres = 0.0f;     // ... at this tape-measured distance
static volatile uint8_t  g_calClearId = 0;       // 'k clear [n]': anchor to clear, 255 = all, 0 = none
static AnchorCal         g_cal[LOC_MAX_ANCHOR_ID + 1];   // written by the localization task under g_locMux
static uint8_t           g_locChannel = LOC_CHANNEL;     // 'ch': from flash, else LOC_CHANNEL
static volatile float    g_tagHeightM = LOC_TAG_HEIGHT_M; // 'th': from flash, else LOC_TAG_HEIGHT_M
static bool              g_locDetail = false;    // 'l': per-anchor lines in the report
static char              g_cmdBuf[24];
static uint8_t           g_cmdLen = 0;
static uint32_t          g_cmdLastMs = 0;
static bool              g_cmdEol = false;   // the terminal sends a line ending with Enter

// ================= EVENTS =================
static void postImuEvent(ImuEventType type, uint32_t now, uint32_t count, float v1, float v2) {
  const ImuEvent ev = {type, REASON_NONE, now, count, v1, v2};
  xQueueSend(g_imuEvents, &ev, 0);
}

static void queueImuEvent(const ImuEvent &ev) {
  xQueueSend(g_imuEvents, &ev, 0);
}

static void queueTagEvent(const TagEvent &ev) {
  xQueueSend(g_tagEvents, &ev, 0);
}

static void postTagEvent(TagEventType type, uint32_t now, uint32_t count, float v1, float v2) {
  const TagEvent ev = {type, TR_NONE, now, count, v1, v2, 0.0f};
  xQueueSend(g_tagEvents, &ev, 0);
}

// ================= MPU6050 REGISTER ACCESS =================
static bool isMpu6500Family(uint8_t id) {
  return id == 0x70 || id == 0x71 || id == 0x73 || id == 0x74;
}

static bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(g_mpuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(g_mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(g_mpuAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

// I2C bus clear: frees a device left holding SDA low by an interrupted
// transfer (up to 16 SCL pulses, then a STOP), then restarts the I2C driver.
static void i2cBusClear() {
  Wire.end();
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  for (uint8_t i = 0; i < 16 && digitalRead(I2C_SDA_PIN) == LOW; i++) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }
  pinMode(I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(5);
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

static bool mpuProbe() {
  const uint8_t candidates[2] = {MPU_ADDR_LOW, MPU_ADDR_HIGH};
  for (uint8_t i = 0; i < 2; i++) {
    g_mpuAddr = candidates[i];
    uint8_t id = 0;
    if (mpuRead(REG_WHO_AM_I, &id, 1) && id != 0x00 && id != 0xFF) {
      g_whoAmI = id;
      return true;
    }
  }
  g_mpuAddr = MPU_ADDR_LOW;
  return false;
}

static bool mpuConfigure() {
  if (!mpuWrite(REG_PWR_MGMT_1, VAL_DEVICE_RESET)) return false;
  delay(100);
  if (!mpuWrite(REG_PWR_MGMT_1, VAL_CLOCK_PLL_X)) return false;
  delay(10);
  bool ok = mpuWrite(REG_PWR_MGMT_2, 0x00) &&
            mpuWrite(REG_SMPLRT_DIV, 0x00) &&
            mpuWrite(REG_CONFIG, VAL_DLPF_184HZ) &&
            mpuWrite(REG_GYRO_CONFIG, VAL_GYRO_500DPS) &&
            mpuWrite(REG_ACCEL_CONFIG, VAL_ACCEL_4G) &&
            mpuWrite(REG_INT_ENABLE, 0x00);
  if (ok && isMpu6500Family(g_whoAmI)) ok = mpuWrite(REG_ACCEL_CONFIG2, VAL_DLPF_184HZ);
  if (!ok) return false;

  uint8_t check[3];
  if (!mpuRead(REG_CONFIG, check, 3)) return false;
  if ((check[0] & 0x07) != VAL_DLPF_184HZ || (check[1] & 0x18) != VAL_GYRO_500DPS ||
      (check[2] & 0x18) != VAL_ACCEL_4G) {
    return false;
  }
  delay(50);
  return true;
}

// Reads one accel/temp/gyro frame; a blank frame means the device is asleep or absent.
static bool mpuReadFrame(RawFrame &f) {
  uint8_t b[14];
  if (!mpuRead(REG_ACCEL_XOUT_H, b, 14)) return false;
  f.ax   = (int16_t)((b[0] << 8) | b[1]);
  f.ay   = (int16_t)((b[2] << 8) | b[3]);
  f.az   = (int16_t)((b[4] << 8) | b[5]);
  f.temp = (int16_t)((b[6] << 8) | b[7]);
  f.gx   = (int16_t)((b[8] << 8) | b[9]);
  f.gy   = (int16_t)((b[10] << 8) | b[11]);
  f.gz   = (int16_t)((b[12] << 8) | b[13]);
  return !(f.ax == 0 && f.ay == 0 && f.az == 0 && f.gx == 0 && f.gy == 0 && f.gz == 0);
}

static bool sameFrame(const RawFrame &a, const RawFrame &b) {
  return a.ax == b.ax && a.ay == b.ay && a.az == b.az && a.temp == b.temp &&
         a.gx == b.gx && a.gy == b.gy && a.gz == b.gz;
}

static ImuSample frameToSample(const RawFrame &f) {
  ImuSample s;
  s.ax = f.ax / ACCEL_LSB_PER_G;
  s.ay = f.ay / ACCEL_LSB_PER_G;
  s.az = f.az / ACCEL_LSB_PER_G;
  s.gx = f.gx / GYRO_LSB_PER_DPS;
  s.gy = f.gy / GYRO_LSB_PER_DPS;
  s.gz = f.gz / GYRO_LSB_PER_DPS;
  return s;
}

static float frameTemperature(const RawFrame &f) {
  return isMpu6500Family(g_whoAmI) ? f.temp / 333.87f + 21.0f : f.temp / 340.0f + 36.53f;
}

// Mean of 16 consecutive samples, used to restart the filters after a fault.
static bool mpuReadSample(ImuSample &s) {
  ImuSample sum = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  uint8_t good = 0;
  for (uint8_t attempt = 0; attempt < 32 && good < 16; attempt++) {
    RawFrame f;
    if (mpuReadFrame(f)) {
      const ImuSample x = frameToSample(f);
      sum.ax += x.ax;
      sum.ay += x.ay;
      sum.az += x.az;
      sum.gx += x.gx;
      sum.gy += x.gy;
      sum.gz += x.gz;
      good++;
    }
    delay(SAMPLE_PERIOD_MS);
  }
  if (good < 4) return false;
  s.ax = sum.ax / good;
  s.ay = sum.ay / good;
  s.az = sum.az / good;
  s.gx = sum.gx / good;
  s.gy = sum.gy / good;
  s.gz = sum.gz / good;
  return true;
}

// ================= SCD40 CO2 SENSOR (non-blocking driver on the shared bus) =================
// Every step performs at most one short I2C transaction, so the 500 Hz IMU
// sampling in the same task is never held up. The 1 ms command execution
// times are waited out between steps.
static uint8_t scdCrc(uint8_t msb, uint8_t lsb) {
  uint8_t crc = 0xFF;
  const uint8_t data[2] = {msb, lsb};
  for (uint8_t i = 0; i < 2; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static bool scdCommand(uint16_t cmd) {
  Wire.beginTransmission(SCD_ADDR);
  Wire.write((uint8_t)(cmd >> 8));
  Wire.write((uint8_t)(cmd & 0xFF));
  return Wire.endTransmission() == 0;
}

static bool scdCommandArg(uint16_t cmd, uint16_t arg) {
  const uint8_t msb = (uint8_t)(arg >> 8), lsb = (uint8_t)(arg & 0xFF);
  Wire.beginTransmission(SCD_ADDR);
  Wire.write((uint8_t)(cmd >> 8));
  Wire.write((uint8_t)(cmd & 0xFF));
  Wire.write(msb);
  Wire.write(lsb);
  Wire.write(scdCrc(msb, lsb));
  return Wire.endTransmission() == 0;
}

static bool scdReadWords(uint16_t *words, uint8_t count) {
  const uint8_t len = (uint8_t)(count * 3);
  if (Wire.requestFrom(SCD_ADDR, len) != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  bool ok = true;
  for (uint8_t i = 0; i < count; i++) {
    const uint8_t msb = (uint8_t)Wire.read();
    const uint8_t lsb = (uint8_t)Wire.read();
    const uint8_t crc = (uint8_t)Wire.read();
    if (crc != scdCrc(msb, lsb)) ok = false;
    words[i] = (uint16_t)((msb << 8) | lsb);
  }
  return ok;
}

static void publishCo2Snapshot(uint32_t now) {
  Co2Status st;
  g_co2.getStatus(now, st);
  portENTER_CRITICAL(&g_co2Mux);
  g_co2Snap.status     = st;
  g_co2Snap.found      = g_scd.found;
  g_co2Snap.running    = g_scd.running;
  g_co2Snap.fault      = g_scd.fault;
  g_co2Snap.serial[0]  = g_scd.serial[0];
  g_co2Snap.serial[1]  = g_scd.serial[1];
  g_co2Snap.serial[2]  = g_scd.serial[2];
  g_co2Snap.faults     = g_scd.faults;
  g_co2Snap.recoveries = g_scd.recoveries;
  g_co2Snap.readings   = g_scd.readings;
  portEXIT_CRITICAL(&g_co2Mux);
}

static void scdGoto(uint8_t step, uint32_t now, uint32_t delayMs) {
  g_scd.step = step;
  g_scd.dueMs = now + delayMs;
}

// Sensor lost while measuring, or repeated errors: restart the init sequence.
static void scdFault(uint32_t now) {
  if (g_scd.running) {
    g_scd.faults++;
    g_scd.fault = true;
    g_co2.reset();                                // readings from before the outage are not reused
    postTagEvent(TEV_CO2_FAULT, now, g_scd.faults, 0.0f, 0.0f);
  }
  g_scd.running = false;
  g_scd.errors = 0;
  publishCo2Snapshot(now);
  scdGoto(SCD_RETRY, now, SCD_RETRY_MS);
}

static void scdError(uint32_t now) {
  if (++g_scd.errors >= SCD_MAX_ERRORS || !g_scd.running) {
    scdFault(now);
    return;
  }
  scdGoto(SCD_IDLE, now, SCD_POLL_MS);
}

static void scdMissing(uint32_t now) {
  if (!g_scd.found && !g_scd.fault) {
    g_scd.missing++;
    postTagEvent(TEV_CO2_MISSING, now, g_scd.missing, 0.0f, 0.0f);
  }
  scdGoto(SCD_RETRY, now, SCD_RETRY_MS);
}

static void scdService(uint32_t now) {
  if ((int32_t)(now - g_scd.dueMs) < 0) return;
  switch (g_scd.step) {
    case SCD_BOOT:
    case SCD_RETRY:
      scdGoto(SCD_STOP, now, 0);
      break;
    case SCD_STOP:
      scdCommand(SCD_CMD_STOP_PERIODIC);          // NACK is normal when the sensor is idle
      scdGoto(SCD_GET_SERIAL, now, SCD_STOP_MS);
      break;
    case SCD_GET_SERIAL:
      if (!scdCommand(SCD_CMD_GET_SERIAL)) { scdMissing(now); break; }
      scdGoto(SCD_READ_SERIAL, now, SCD_CMD_MS);
      break;
    case SCD_READ_SERIAL:
      if (!scdReadWords(g_scd.serial, 3)) { scdMissing(now); break; }
      if (!g_scd.found) {
        g_scd.found = true;
        publishCo2Snapshot(now);                  // the message reads the serial from the snapshot
        postTagEvent(TEV_CO2_FOUND, now, 0, 0.0f, 0.0f);
      }
      scdGoto(SCD_SET_ASC, now, 0);
      break;
    case SCD_SET_ASC:
      // A void never sees fresh air, so automatic self-calibration would pull
      // the baseline. Switched off in RAM at every start: no EEPROM writes.
      if (!scdCommandArg(SCD_CMD_SET_ASC, 0x0000)) { scdFault(now); break; }
      scdGoto(SCD_SET_ALTITUDE, now, SCD_CMD_MS);
      break;
    case SCD_SET_ALTITUDE:                        // RAM only, set at every start
      if (!scdCommandArg(SCD_CMD_SET_ALTITUDE, CO2_SENSOR_ALTITUDE_M)) { scdFault(now); break; }
      scdGoto(SCD_START, now, SCD_CMD_MS);
      break;
    case SCD_START:
      if (!scdCommand(SCD_CMD_START_PERIODIC)) { scdFault(now); break; }
      g_scd.running = true;
      g_scd.errors = 0;
      g_scd.lastDataMs = now;
      if (g_scd.fault) {
        g_scd.fault = false;
        g_scd.recoveries++;
        postTagEvent(TEV_CO2_RECOVERED, now, g_scd.recoveries, 0.0f, 0.0f);
      }
      publishCo2Snapshot(now);
      scdGoto(SCD_IDLE, now, SCD_POLL_MS);
      break;
    case SCD_IDLE:
      if (now - g_scd.lastDataMs > SCD_DATA_TIMEOUT_MS) { scdFault(now); break; }
      if (!scdCommand(SCD_CMD_DATA_READY)) { scdError(now); break; }
      scdGoto(SCD_READ_READY, now, SCD_CMD_MS);
      break;
    case SCD_READ_READY: {
      uint16_t status = 0;
      if (!scdReadWords(&status, 1)) { scdError(now); break; }
      if ((status & 0x07FF) == 0) {               // no new measurement yet
        scdGoto(SCD_IDLE, now, SCD_POLL_MS);
        break;
      }
      if (!scdCommand(SCD_CMD_READ_MEASUREMENT)) { scdError(now); break; }
      scdGoto(SCD_READ_DATA, now, SCD_CMD_MS);
      break;
    }
    case SCD_READ_DATA: {
      uint16_t w[3];
      if (!scdReadWords(w, 3)) { scdError(now); break; }
      g_scd.errors = 0;
      g_scd.lastDataMs = now;
      g_scd.readings++;
      const float tempC = -45.0f + 175.0f * (float)w[1] / 65535.0f;
      const float rh = 100.0f * (float)w[2] / 65535.0f;
      g_co2.addSample(w[0], tempC, rh, now);
      publishCo2Snapshot(now);
      scdGoto(SCD_IDLE, now, SCD_POLL_MS);
      break;
    }
  }
}

// ================= I2C BUS TASK (MPU6050 500 Hz + SCD40) =================
static void publishImuSnapshot() {
  ImuStatus st;
  g_detector.getStatus(millis(), st);
  portENTER_CRITICAL(&g_imuMux);
  g_imuSnap.state      = g_acq.state;
  g_imuSnap.address    = g_mpuAddr;
  g_imuSnap.whoAmI     = g_whoAmI;
  g_imuSnap.status     = st;
  g_imuSnap.cal        = g_detector.calibration();
  g_imuSnap.faults     = g_acq.faults;
  g_imuSnap.recoveries = g_acq.recoveries;
  g_imuSnap.sampleRate = g_acq.sampleRate;
  g_imuSnap.tempC      = g_acq.tempC;
  g_imuSnap.hfPeak     = g_acq.hfPeak;
  portEXIT_CRITICAL(&g_imuMux);
}

static void enterImuFault() {
  g_acq.faults++;
  g_acq.state = SENSOR_FAULT;
  publishImuSnapshot();
  postImuEvent(IMU_EV_SENSOR_FAULT, millis(), g_acq.faults, 0.0f, 0.0f);
}

// Calibrates with the tag at rest. Retries while it moves; after
// CAL_MAX_ATTEMPTS the latest attempt is accepted (vibration present).
// Returns false only if the sensor stops responding.
static bool runCalibration() {
  g_calPolicy.reset();
  for (;;) {
    g_acq.state = SENSOR_CALIBRATING;
    publishImuSnapshot();
    postImuEvent(IMU_EV_CAL_START, millis(), g_calPolicy.attempts() + 1, 0.0f, 0.0f);
    g_calibrator.reset();
    uint16_t discard = CAL_DISCARD_SAMPLES;
    uint8_t failures = 0;
    TickType_t wake = xTaskGetTickCount();
    while (!g_calibrator.complete()) {
      vTaskDelayUntil(&wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
      RawFrame f;
      const bool ok = mpuReadFrame(f);
      scdService(millis());
      if (!ok) {
        if (++failures >= MAX_READ_FAILURES) return false;
        continue;
      }
      failures = 0;
      g_acq.tempC = frameTemperature(f);
      if (discard > 0) {
        discard--;
        continue;
      }
      g_calibrator.add(frameToSample(f));
    }
    CalibrationResult cal;
    const CalStatus status = g_calibrator.finish(cal);
    if (g_calPolicy.decide(status, cal)) {
      g_detector.begin(cal, millis());
      g_acq.calibrated = true;
      g_acq.state = SENSOR_RUNNING;
      publishImuSnapshot();
      postImuEvent(IMU_EV_CAL_DONE, millis(), cal.attempts, 0.0f, 0.0f);
      return true;
    }
    if (status == CAL_STATUS_IMPLAUSIBLE) {
      postImuEvent(IMU_EV_CAL_IMPLAUSIBLE, millis(), 0, cal.accelMagRef, 0.0f);
    } else {
      postImuEvent(IMU_EV_CAL_RETRY, millis(), g_calPolicy.attempts(), cal.motionScore, cal.turnDeg);
    }
    for (uint8_t i = 0; i < 50; i++) {              // 1 s pause, CO2 keeps running
      vTaskDelay(pdMS_TO_TICKS(20));
      scdService(millis());
    }
  }
}

static void i2cTask(void *param) {
  (void)param;
  bool       firstAttempt = true;
  uint32_t   lastRetryMs = 0;
  uint32_t   missingCount = 0;
  uint8_t    failures = 0;
  uint16_t   frozen = 0;
  RawFrame   prev = {};
  uint32_t   rateCount = 0;
  uint32_t   rateStartMs = millis();
  uint8_t    publishDivider = 0;
  uint32_t   lastMicros = micros();
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    // ---------- MPU6050 SEARCH / RECOVERY (CO2 keeps running) ----------
    if (g_acq.state != SENSOR_RUNNING) {
      const uint32_t now = millis();
      if (firstAttempt || now - lastRetryMs >= RETRY_MS) {
        firstAttempt = false;
        lastRetryMs = now;
        const bool wasFault = (g_acq.state == SENSOR_FAULT);
        const bool wasCalibrated = g_acq.calibrated;
        if (wasFault) i2cBusClear();
        if (mpuProbe() && mpuConfigure()) {
          missingCount = 0;
          if (!wasFault) postImuEvent(IMU_EV_SENSOR_FOUND, now, g_whoAmI, (float)g_mpuAddr, 0.0f);
          bool ok;
          if (wasCalibrated) {
            ImuSample first;
            ok = mpuReadSample(first);
            if (ok) {
              g_detector.resume(first, millis());
              g_acq.state = SENSOR_RUNNING;
            }
          } else {
            ok = runCalibration();
          }
          if (ok) {
            if (wasFault) {
              g_acq.recoveries++;
              publishImuSnapshot();
              postImuEvent(IMU_EV_SENSOR_RECOVERED, millis(), g_acq.recoveries, wasCalibrated ? 1.0f : 0.0f, 0.0f);
            }
            failures = 0;
            frozen = 0;
            prev = RawFrame();
            rateCount = 0;
            rateStartMs = millis();
            lastMicros = micros();
            lastWake = xTaskGetTickCount();
            continue;
          }
          enterImuFault();
        } else {
          missingCount++;
          postImuEvent(IMU_EV_SENSOR_MISSING, now, missingCount, wasFault ? 1.0f : 0.0f, 0.0f);
        }
      }
      scdService(millis());
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    // ---------- RECALIBRATION REQUEST ----------
    if (g_recalRequest) {
      g_recalRequest = false;
      if (!runCalibration()) {
        enterImuFault();
        continue;
      }
      rateCount = 0;
      rateStartMs = millis();
      lastMicros = micros();
      lastWake = xTaskGetTickCount();
    }

    // ---------- 500 Hz ACQUISITION ----------
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    RawFrame f;
    const bool readOk = mpuReadFrame(f);
    scdService(millis());
    if (!readOk) {
      if (++failures >= MAX_READ_FAILURES) {
        failures = 0;
        enterImuFault();
      }
      continue;
    }
    failures = 0;
    frozen = sameFrame(f, prev) ? (uint16_t)(frozen + 1) : 0;
    prev = f;
    if (frozen >= MAX_FROZEN_FRAMES) {
      frozen = 0;
      enterImuFault();
      continue;
    }

    const uint32_t nowUs = micros();
    float dt = (float)(nowUs - lastMicros) * 1.0e-6f;
    lastMicros = nowUs;
    if (dt <= 0.0f || dt > 0.05f) dt = SAMPLE_PERIOD_MS * 0.001f;

    const uint32_t now = millis();
    g_acq.tempC = frameTemperature(f);
    g_detector.process(frameToSample(f), dt, now);

    rateCount++;
    if (now - rateStartMs >= 1000UL) {
      g_acq.sampleRate = (rateCount * 1000UL) / (now - rateStartMs);
      g_acq.hfPeak = g_detector.takePeak();
      rateCount = 0;
      rateStartMs = now;
    }
    if (++publishDivider >= 10) {
      publishDivider = 0;
      publishImuSnapshot();
    }
  }
}

// ================= HLK-LD2410C RADAR TASK (UART2) =================
static void publishRadarSnapshot(uint32_t now) {
  RadarStatus st;
  g_radar.getStatus(now, st);
  g_radarHealth.parseErrors = g_ldParser.errors();
  portENTER_CRITICAL(&g_radarMux);
  g_radarSnap.status = st;
  g_radarSnap.health = g_radarHealth;
  portEXIT_CRITICAL(&g_radarMux);
}

static void radarOnFrame(const RadarFrame &f, uint32_t now) {
  g_lastRadarFrameMs = now;
  g_radarFrameCount++;
  g_radarHealth.engineering = f.engineering;
  if (!g_radarHealth.responding) {
    g_radarHealth.responding = true;
    if (g_radarHealth.fault) {
      g_radarHealth.fault = false;
      g_radarHealth.recoveries++;
      postTagEvent(TEV_RADAR_RECOVERED, now, g_radarHealth.recoveries, 0.0f, 0.0f);
    }
  }
  g_radar.addFrame(f, now);
}

// Reads every waiting byte. Returns true when an ACK for `waitCmd` arrived.
static bool radarPump(uint16_t waitCmd, RadarAck *ack) {
  bool got = false;
  while (Serial2.available() > 0) {
    const Ld2410Parser::Result r = g_ldParser.push((uint8_t)Serial2.read());
    if (r == Ld2410Parser::LD_FRAME) {
      radarOnFrame(g_ldParser.frame(), millis());
    } else if (r == Ld2410Parser::LD_ACK && ack != nullptr && g_ldParser.ack().command == waitCmd) {
      *ack = g_ldParser.ack();
      got = true;
    }
  }
  return got;
}

static bool radarCommand(uint16_t cmd, const uint8_t *value, uint8_t len, RadarAck &ack) {
  uint8_t out[4 + 2 + 2 + 24 + 4];
  uint8_t n = 0;
  for (uint8_t i = 0; i < 4; i++) out[n++] = LD_CMD_HEAD[i];
  out[n++] = (uint8_t)(2 + len);
  out[n++] = 0x00;
  out[n++] = (uint8_t)(cmd & 0xFF);
  out[n++] = (uint8_t)(cmd >> 8);
  for (uint8_t i = 0; i < len && i < 24; i++) out[n++] = value[i];
  for (uint8_t i = 0; i < 4; i++) out[n++] = LD_CMD_TAIL[i];
  radarPump(0xFFFF, nullptr);
  Serial2.write(out, n);
  const uint32_t start = millis();
  while (millis() - start < LD_ACK_TIMEOUT_MS) {
    if (radarPump(cmd, &ack)) {
      vTaskDelay(pdMS_TO_TICKS(LD_CMD_GAP_MS));
      return ack.status == 0;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return false;
}

static bool radarCommandRetry(uint16_t cmd, const uint8_t *value, uint8_t len, RadarAck &ack) {
  return radarCommand(cmd, value, len, ack) || radarCommand(cmd, value, len, ack);
}

static void putU32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
  p[2] = (uint8_t)((v >> 16) & 0xFF);
  p[3] = (uint8_t)((v >> 24) & 0xFF);
}

// Configuration mode -> read firmware and parameters -> limit the range to
// RADAR_MAX_GATE (written only if different) -> engineering mode -> end.
static bool radarConfigure(uint32_t now) {
  RadarAck ack;
  const uint8_t enable[2] = {0x01, 0x00};
  g_radarHealth.configAttempts++;
  if (!radarCommandRetry(LD_CMD_ENABLE_CONFIG, enable, 2, ack)) return false;

  // Distance resolution: the gate maths assumes 0.75 m gates. A module left at
  // 0.2 m (HLKRadarTool app, other firmware) is set back and restarted.
  // Older firmware without this command simply does not answer.
  if (radarCommand(LD_CMD_GET_RESOLUTION, nullptr, 0, ack) && ack.length >= 2 && ack.data[0] != 0x00) {
    const uint8_t gate075[2] = {0x00, 0x00};
    if (radarCommand(LD_CMD_SET_RESOLUTION, gate075, 2, ack)) {
      radarCommand(LD_CMD_RESTART, nullptr, 0, ack);   // takes effect after a restart
      postTagEvent(TEV_RADAR_RESOLUTION, now, 0, 0.0f, 0.0f);
      g_lastRadarFrameMs = millis() + LD_RESTART_MS;  // silent while rebooting: not a fault
      return false;
    }
  }

  bool firstTime = g_radarHealth.fwMajor == 0 && g_radarHealth.fwMinor == 0;
  if (radarCommand(LD_CMD_READ_FIRMWARE, nullptr, 0, ack) && ack.length >= 8) {
    g_radarHealth.fwMinor = ack.data[2];
    g_radarHealth.fwMajor = ack.data[3];
    g_radarHealth.fwBugfix = (uint32_t)ack.data[4] | ((uint32_t)ack.data[5] << 8) |
                             ((uint32_t)ack.data[6] << 16) | ((uint32_t)ack.data[7] << 24);
    if (firstTime) {
      publishRadarSnapshot(now);                  // the message reads the version from the snapshot
      postTagEvent(TEV_RADAR_FOUND, now, g_radarHealth.fwMajor, g_radarHealth.fwMinor, 0.0f);
    }
  }

  bool needGates = true;
  if (radarCommand(LD_CMD_READ_PARAMS, nullptr, 0, ack) && ack.length >= 24 && ack.data[0] == 0xAA) {
    g_radarHealth.paramsRead    = true;
    g_radarHealth.maxMovingGate = ack.data[2];
    g_radarHealth.maxStillGate  = ack.data[3];
    for (uint8_t i = 0; i < RADAR_GATES; i++) {
      g_radarHealth.movingSens[i] = ack.data[4 + i];
      g_radarHealth.stillSens[i]  = ack.data[13 + i];
    }
    g_radarHealth.unmannedS = (uint16_t)(ack.data[22] | (ack.data[23] << 8));
    g_radar.setStillThresholds(g_radarHealth.stillSens);
    needGates = g_radarHealth.maxMovingGate != RADAR_MAX_GATE || g_radarHealth.maxStillGate != RADAR_MAX_GATE ||
                g_radarHealth.unmannedS != RADAR_UNMANNED_S;
  }
  g_radarHealth.gatesWritten = false;
  if (needGates) {
    uint8_t v[18];
    v[0] = 0x00; v[1] = 0x00; putU32(&v[2], RADAR_MAX_GATE);      // max moving gate
    v[6] = 0x01; v[7] = 0x00; putU32(&v[8], RADAR_MAX_GATE);      // max stationary gate
    v[12] = 0x02; v[13] = 0x00; putU32(&v[14], RADAR_UNMANNED_S); // unmanned duration (s)
    if (radarCommandRetry(LD_CMD_SET_GATES, v, 18, ack)) {
      g_radarHealth.gatesWritten = true;
      g_radarHealth.maxMovingGate = g_radarHealth.maxStillGate = RADAR_MAX_GATE;
      g_radarHealth.unmannedS = RADAR_UNMANNED_S;
    }
  }
  const bool engineering = radarCommandRetry(LD_CMD_ENGINEERING_ON, nullptr, 0, ack);
  const bool ended = radarCommandRetry(LD_CMD_END_CONFIG, nullptr, 0, ack);
  if (!ended) return false;
  g_radarHealth.configured = true;
  postTagEvent(TEV_RADAR_CONFIGURED, now, RADAR_MAX_GATE, engineering ? 1.0f : 0.0f,
               g_radarHealth.gatesWritten ? 1.0f : 0.0f);
  return true;
}

static void radarTask(void *param) {
  (void)param;
  Serial2.setRxBufferSize(1024);
  Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  uint32_t nextConfigMs = millis() + LD_BOOT_MS;
  uint32_t basicSinceMs = 0;
  uint32_t missing = 0;
  uint32_t fpsStartMs = millis();
  uint32_t fpsFrames = 0;
  uint32_t lastPublishMs = 0;

  for (;;) {
    radarPump(0xFFFF, nullptr);
    const uint32_t now = millis();                // read after the frames were stamped
    g_radar.tick(now);

    // Silent radar -> fault; it is re-configured when it speaks again.
    if (g_radarHealth.responding && Elapsed::ms(now, g_lastRadarFrameMs) > RADAR_TIMEOUT_MS) {
      g_radarHealth.responding = false;
      g_radarHealth.configured = false;
      g_radarHealth.fault = true;
      g_radarHealth.faults++;
      g_radar.reset(now);
      postTagEvent(TEV_RADAR_FAULT, now, g_radarHealth.faults, 0.0f, 0.0f);
      nextConfigMs = now + RADAR_RETRY_MS;
    }
    // Engineering mode is lost if the radar restarts on its own. A radar that
    // keeps refusing it stays in basic mode (presence still works).
    if (g_radarHealth.engineering) g_radarHealth.engineeringFailures = 0;
    if (g_radarHealth.configured && g_radarHealth.responding && !g_radarHealth.engineering &&
        g_radarHealth.engineeringFailures < LD_MAX_ENG_ATTEMPTS) {
      if (basicSinceMs == 0) basicSinceMs = now;
      if (Elapsed::ms(now, basicSinceMs) > 3000UL) {
        g_radarHealth.engineeringFailures++;
        g_radarHealth.configured = false;
        basicSinceMs = 0;
        nextConfigMs = now;
      }
    } else {
      basicSinceMs = 0;
    }
    if (g_radarReconfigure) {
      g_radarReconfigure = false;
      g_radarHealth.configured = false;
      nextConfigMs = now;
    }
    if (!g_radarHealth.configured && (int32_t)(now - nextConfigMs) >= 0) {
      if (radarConfigure(now)) {
        g_radarHealth.configFailures = 0;
        missing = 0;
      } else {
        g_radarHealth.configFailures++;
        if (!g_radarHealth.responding && !g_radarHealth.fault) {
          missing++;
          postTagEvent(TEV_RADAR_MISSING, now, missing, 0.0f, 0.0f);
        }
      }
      const bool slow = g_radarHealth.configFailures >= 3 && g_radarHealth.responding;
      nextConfigMs = millis() + (slow ? LD_SLOW_RETRY_MS : RADAR_RETRY_MS);
      // The radar sends no reports while it is being configured; the mode is
      // judged again from the frames that follow.
      if (g_radarHealth.responding && Elapsed::ms(millis(), g_lastRadarFrameMs) > 0) g_lastRadarFrameMs = millis();
      g_radarHealth.engineering = false;
      basicSinceMs = 0;
    }

    if (now - fpsStartMs >= 2000UL) {
      g_radarHealth.fps = (g_radarFrameCount - fpsFrames) * 1000.0f / (now - fpsStartMs);
      fpsFrames = g_radarFrameCount;
      fpsStartMs = now;
    }
    if (now - lastPublishMs >= 100UL) {
      lastPublishMs = now;
      publishRadarSnapshot(now);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ================= SNAPSHOTS AND FUSION CORE INTERFACE =================
static void readImuSnapshot(ImuSnapshot &out) {
  portENTER_CRITICAL(&g_imuMux);
  out = g_imuSnap;
  portEXIT_CRITICAL(&g_imuMux);
}

static void readCo2Snapshot(Co2Snapshot &out) {
  portENTER_CRITICAL(&g_co2Mux);
  out = g_co2Snap;
  portEXIT_CRITICAL(&g_co2Mux);
}

static void readRadarSnapshot(RadarSnapshot &out) {
  portENTER_CRITICAL(&g_radarMux);
  out = g_radarSnap;
  portEXIT_CRITICAL(&g_radarMux);
}

static void runFusion(uint32_t now) {
  ImuSnapshot is;
  Co2Snapshot cs;
  RadarSnapshot rs;
  readImuSnapshot(is);
  readCo2Snapshot(cs);
  readRadarSnapshot(rs);
  const ImuStatus &st = is.status;
  FusionInputs in;
  in.now           = now;
  in.imuValid      = is.state == SENSOR_RUNNING;
  in.imuMovement   = in.imuValid && st.movementFlag;
  in.imuRotating   = in.imuValid && st.rotating;
  in.imuShift      = in.imuValid && st.shiftFlag;
  in.imuCollapse   = in.imuValid && st.collapseFlag;
  in.imuVibration  = in.imuValid && st.vibration;
  in.imuGyroDps    = in.imuValid ? sqrtf(st.gx * st.gx + st.gy * st.gy + st.gz * st.gz) : 0.0f;
  in.imuCollapses  = st.collapses;
  in.imuPatterns   = st.patterns;
  in.imuBodyMovements = st.bodyMovements;
  in.imuTaps       = st.taps;
  in.imuTapFlag    = in.imuValid && st.tapFlag;
  in.imuBodyFlag   = in.imuValid && st.bodyFlag;
  in.radarValid    = rs.health.responding;
  in.radarPresence = rs.health.responding && rs.status.presence;
  in.radarBreathing = rs.health.responding && rs.status.breathing;
  in.radarHeld     = rs.status.presenceHeld;
  in.radarPasserBySeen   = rs.status.passerBySeen;
  in.radarLastPasserByMs = rs.status.lastPasserByMs;
  in.radarMovedSeen    = rs.status.movedSeen;
  in.radarLastMovedMs   = rs.status.lastMovedMs;
  in.co2Valid        = cs.running && cs.status.ready;
  in.co2Accumulation = cs.status.accumulation;
  in.co2RiseStartMs  = cs.status.riseStartMs;
  in.co2Level        = cs.status.recentPpm;
  g_fusion.update(in);
}

static void publishFusionSnapshot(uint32_t now) {
  FusionStatus fs;
  g_fusion.getStatus(now, fs);
  portENTER_CRITICAL(&g_fusionMux);
  g_fusionSnap = fs;
  portEXIT_CRITICAL(&g_fusionMux);
}

static void readFusionSnapshot(FusionStatus &out) {
  portENTER_CRITICAL(&g_fusionMux);
  out = g_fusionSnap;
  portEXIT_CRITICAL(&g_fusionMux);
}

// ================= FUSION CORE TASK (10 Hz) =================
// Runs on its own so that console output can never delay an alert.
static void fusionTask(void *param) {
  (void)param;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(FUSION_PERIOD_MS));
    const uint32_t now = millis();
    if (g_armRequest) {
      g_armRequest = false;
      g_fusion.armNow(now);
    }
    runFusion(now);
    publishFusionSnapshot(now);
  }
}

static void publishLocSnapshot(const LocSnapshot &ls) {
  portENTER_CRITICAL(&g_locMux);
  g_locSnap = ls;
  portEXIT_CRITICAL(&g_locMux);
}

static void readLocSnapshot(LocSnapshot &out) {
  portENTER_CRITICAL(&g_locMux);
  out = g_locSnap;
  portEXIT_CRITICAL(&g_locMux);
}

// Everything the uplink needs in one structure (sent as TagRadioPacket).
TagPacket tagFusionPacket() {
  ImuSnapshot is;
  Co2Snapshot cs;
  RadarSnapshot rs;
  LocSnapshot ls;
  readImuSnapshot(is);
  readCo2Snapshot(cs);
  readRadarSnapshot(rs);
  readLocSnapshot(ls);
  const uint32_t now = millis();
  FusionStatus fs;
  readFusionSnapshot(fs);
  TagPacket p;
  p.nodeId          = TAG_NODE_ID;
  p.uptimeS         = now / 1000UL;
  p.state           = fs.state;
  p.lpi             = fs.lpi;
  p.components      = fs.components;
  p.alert           = fs.alert;
  p.alertLatched    = fs.alertLatched;
  p.radarOk         = rs.health.responding;
  p.presence        = rs.status.presence;
  p.breathing       = rs.status.breathing;
  p.targetDistM     = rs.status.trackDistM;
  p.breathBpm       = rs.status.breathing ? rs.status.breathBpm : 0.0f;
  p.co2Ok           = cs.running && cs.status.ready;
  p.co2Rise         = p.co2Ok && cs.status.accumulation;
  p.co2Ppm          = cs.status.ppm;
  p.co2RatePpmMin   = cs.status.rate;
  p.tempC           = cs.status.tempC;
  p.rhPct           = cs.status.rh;
  p.co2Band         = cs.status.band;
  p.imuOk           = is.state == SENSOR_RUNNING;
  p.imuMovement     = p.imuOk && is.status.movementFlag;
  p.vibration       = p.imuOk && is.status.vibration;
  p.structuralShift = p.imuOk && is.status.shiftFlag;
  p.collapse        = p.imuOk && is.status.collapseFlag;
  p.locState        = ls.state;
  p.locFix          = ls.fix;
  p.xM              = ls.fix ? ls.x : 0.0f;
  p.yM              = ls.fix ? ls.y : 0.0f;
  p.locErrM         = ls.fix ? ls.err : 0.0f;
  p.locAnchors      = ls.fix ? ls.used : 0;
  return p;
}

// ================= LOCALIZATION (Wi-Fi FTM ranging + ESP-NOW radio, core 0) =================
// The tag scans for the anchors, ranges them one after another with FTM (no
// connection needed), solves its position and broadcasts the radio packet.
struct FtmResult {                    // one measurement, as the Wi-Fi event reports it
  uint8_t  mac[6];
  uint8_t  status;                    // wifi_ftm_status_t
  uint32_t distCm;                    // estimated straight-line distance
  int8_t   rssi;                      // mean over the frames, 0 = unknown
};

static FtmResult g_ftmResult;

// Runs in the Wi-Fi event task.
static void onFtmReport(arduino_event_t *event) {
  wifi_event_ftm_report_t *r = &event->event_info.wifi_ftm_report;
  static wifi_ftm_report_entry_t entries[64];
  FtmResult res;
  memcpy(res.mac, r->peer_mac, 6);
  res.status = (uint8_t)r->status;
  res.distCm = r->dist_est;
  res.rssi = 0;
  uint8_t n = r->ftm_report_num_entries > 64 ? 64 : r->ftm_report_num_entries;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  if (n == 0 || esp_wifi_ftm_get_report(entries, n) != ESP_OK) n = 0;
#else
  if (r->ftm_report_data != nullptr && n > 0) memcpy(entries, r->ftm_report_data, n * sizeof(entries[0]));
  else n = 0;
#endif
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
  free(r->ftm_report_data);           // the driver's copy (NULL when the report API was used)
  r->ftm_report_data = nullptr;
#endif
  if (n > 0) {
    int32_t sum = 0;
    for (uint8_t i = 0; i < n; i++) sum += entries[i].rssi;
    res.rssi = (int8_t)(sum / n);
  }
  g_ftmResult = res;
  xSemaphoreGive(g_ftmDone);
}

static bool locRadioStart() {
  WiFi.persistent(false);
  WiFi.onEvent(onFtmReport, ARDUINO_EVENT_WIFI_FTM_REPORT);
  if (!WiFi.mode(WIFI_STA)) return false;
  WiFi.disconnect();
  WiFi.setSleep(false);               // no power save: FTM and ESP-NOW answer at once
  if (esp_wifi_set_channel(g_locChannel, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
  if (esp_now_init() != ESP_OK) return false;
  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = g_locChannel;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// Finds the anchors on the channel from their Wi-Fi names.
static void locScan(AnchorTrack *tracks, uint8_t &known) {
  const uint32_t now = millis();
  const int n = WiFi.scanNetworks(false, false, false, LOC_SCAN_DWELL_MS, g_locChannel);
  bool seen[LOC_MAX_ANCHOR_ID + 1] = {};
  for (int i = 0; i < n; i++) {
    AnchorInfo info;
    if (!AnchorSsid::parse(WiFi.SSID(i).c_str(), info)) continue;
    const wifi_ap_record_t *rec = (const wifi_ap_record_t *)WiFi.getScanInfoByIndex(i);
    if (rec != nullptr && !rec->ftm_responder) continue;
    const uint8_t *mac = WiFi.BSSID(i);
    const int rssi = WiFi.RSSI(i);
    AnchorTrack &t = tracks[info.id];
    if (seen[info.id]) {              // two anchors set to the same number: keep the stronger
      postTagEvent(TEV_LOC_DUPLICATE, now, info.id, 0.0f, 0.0f);
      if (rssi <= t.scanRssi) continue;
    }
    const bool moved = !t.known || memcmp(t.mac, mac, 6) != 0 || fabsf(t.info.x - info.x) > 0.01f ||
                       fabsf(t.info.y - info.y) > 0.01f || fabsf(t.info.z - info.z) > 0.01f;
    if (moved) {
      t.filter.reset();
      t.ok = t.failed = 0;
      t.lastStatus = FTM_NO_ANSWER;
      t.rangeMs = 0;
    }
    t.known = true;
    t.info = info;
    memcpy(t.mac, mac, 6);
    t.scanRssi = (int8_t)rssi;
    t.seenMs = now;
    seen[info.id] = true;
  }
  WiFi.scanDelete();
  const uint8_t before = known;
  known = 0;
  for (uint8_t id = 1; id <= LOC_MAX_ANCHOR_ID; id++) {
    AnchorTrack &t = tracks[id];
    if (t.known && Elapsed::ms(now, t.seenMs) > LOC_ANCHOR_LOST_MS) t.known = false;
    if (t.known) known++;
  }
  if (known != before) postTagEvent(TEV_LOC_ANCHORS, now, known, before, 0.0f);
}

// One FTM measurement: the straight-line range in metres, before calibration.
static bool locMeasure(AnchorTrack &t, float &rangeM) {
  xSemaphoreTake(g_ftmDone, 0);       // drop a report that came in late
  if (!WiFi.initiateFTM(FTM_FRAMES, FTM_BURST_PERIOD, g_locChannel, t.mac)) {
    t.lastStatus = FTM_NO_ANSWER;
    vTaskDelay(pdMS_TO_TICKS(100));
    return false;
  }
  if (xSemaphoreTake(g_ftmDone, pdMS_TO_TICKS(FTM_TIMEOUT_MS)) != pdTRUE) {
    esp_wifi_ftm_end_session();
    t.lastStatus = FTM_NO_ANSWER;
    return false;
  }
  const FtmResult r = g_ftmResult;
  if (memcmp(r.mac, t.mac, 6) != 0) {
    t.lastStatus = FTM_NO_ANSWER;
    return false;
  }
  t.lastStatus = r.status;
  if (r.status != FTM_STATUS_SUCCESS) return false;
  if (r.rssi != 0) t.ftmRssi = r.rssi;
  rangeM = r.distCm / 100.0f;
  return true;
}

struct CalBlob {                      // what is stored per anchor
  uint8_t n;
  float   truth[LOC_CAL_POINTS], meas[LOC_CAL_POINTS];
};

static void calKey(char *key, size_t size, const char *prefix, uint8_t id) {
  snprintf(key, size, "%s%u", prefix, (unsigned)id);
}

// Copies a model into g_cal under the lock (the report reads it from the loop).
static void calStore(uint8_t id, const AnchorCal &c) {
  portENTER_CRITICAL(&g_locMux);
  g_cal[id] = c;
  portEXIT_CRITICAL(&g_locMux);
}

static void calRead(uint8_t id, AnchorCal &c) {
  portENTER_CRITICAL(&g_locMux);
  c = g_cal[id];
  portEXIT_CRITICAL(&g_locMux);
}

static void calReset(AnchorCal &c) {
  memset(&c, 0, sizeof(c));
  c.a = 1.0f;
}

// Loads every anchor's calibration points from flash and fits the models. An
// offset saved by v1.1 ("off<id>") is used as an offset-only model.
static uint8_t locLoadCal() {
  Preferences prefs;
  prefs.begin("vtag-loc", true);
  uint8_t calibrated = 0;
  for (uint8_t id = 0; id <= LOC_MAX_ANCHOR_ID; id++) {
    AnchorCal c;
    calReset(c);
    if (id > 0) {
      char key[8];
      CalBlob blob;
      calKey(key, sizeof(key), "k", id);
      if (prefs.getBytesLength(key) == sizeof(blob) && prefs.getBytes(key, &blob, sizeof(blob)) == sizeof(blob) &&
          blob.n >= 1 && blob.n <= LOC_CAL_POINTS) {
        c.n = blob.n;
        for (uint8_t i = 0; i < c.n; i++) {
          c.truth[i] = blob.truth[i];
          c.meas[i] = blob.meas[i];
        }
        c.slopeDropped = !RangeCal::fit(c.truth, c.meas, c.n, c.a, c.b, c.rms);
      } else {
        calKey(key, sizeof(key), "off", id);
        const float off = prefs.getFloat(key, NAN);
        if (!isnan(off)) {
          c.b = off;
          c.legacy = true;
        }
      }
      if (c.n > 0 || c.legacy) calibrated++;
    }
    calStore(id, c);
  }
  prefs.end();
  return calibrated;
}

// 'k clear [n]': forgets one anchor's calibration, or all of them.
static void locClearCal(AnchorTrack *tracks, uint8_t which) {
  Preferences prefs;
  prefs.begin("vtag-loc", false);
  for (uint8_t id = 1; id <= LOC_MAX_ANCHOR_ID; id++) {
    if (which != 255 && which != id) continue;
    char key[8];
    calKey(key, sizeof(key), "k", id);
    prefs.remove(key);
    calKey(key, sizeof(key), "off", id);
    prefs.remove(key);
    AnchorCal c;
    calReset(c);
    calStore(id, c);
    tracks[id].filter.reset();
  }
  prefs.end();
  postTagEvent(TEV_LOC_CAL_CLEARED, millis(), which == 255 ? 0 : which, 0.0f, 0.0f);
}

// 'k <id> <m>': with the tag still, in line of sight, at a tape-measured
// straight-line distance from the anchor, the median of LOC_CAL_SAMPLES
// ranges becomes one calibration point (up to LOC_CAL_POINTS per anchor, at
// different distances); the anchor's model is refitted and saved in flash.
static void locCalibrate(AnchorTrack *tracks) {
  if (g_calClearId != 0) {
    const uint8_t which = g_calClearId;
    g_calClearId = 0;
    locClearCal(tracks, which);
    return;
  }
  const uint8_t id = g_calAnchor;
  const float truth = g_calMetres;
  g_calAnchor = 0;
  if (id < 1 || id > LOC_MAX_ANCHOR_ID || !tracks[id].known) {
    postTagEvent(TEV_LOC_CAL_FAILED, millis(), id, 0.0f, 0.0f);
    return;
  }
  AnchorTrack &t = tracks[id];
  float v[LOC_CAL_SAMPLES];
  uint8_t got = 0;
  for (uint8_t k = 0; k < 2 * LOC_CAL_SAMPLES && got < LOC_CAL_SAMPLES; k++) {
    float m;
    if (locMeasure(t, m)) v[got++] = m;
  }
  if (got < LOC_CAL_SAMPLES / 2) {
    postTagEvent(TEV_LOC_CAL_FAILED, millis(), id, got, 0.0f);
    return;
  }
  for (uint8_t i = 1; i < got; i++) {   // median
    const float key = v[i];
    int j = (int)i - 1;
    while (j >= 0 && v[j] > key) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = key;
  }
  const float med = (got & 1) ? v[got / 2] : 0.5f * (v[got / 2 - 1] + v[got / 2]);
  AnchorCal c;
  calRead(id, c);
  Preferences prefs;
  prefs.begin("vtag-loc", false);
  char key[8];
  if (c.legacy) {                       // an old v1.1 offset: start again with points
    calKey(key, sizeof(key), "off", id);
    prefs.remove(key);
    calReset(c);
  }
  c.n = RangeCal::addPoint(c.truth, c.meas, c.n, truth, med);
  c.slopeDropped = !RangeCal::fit(c.truth, c.meas, c.n, c.a, c.b, c.rms);
  CalBlob blob;
  memset(&blob, 0, sizeof(blob));
  blob.n = c.n;
  for (uint8_t i = 0; i < c.n; i++) {
    blob.truth[i] = c.truth[i];
    blob.meas[i] = c.meas[i];
  }
  calKey(key, sizeof(key), "k", id);
  prefs.putBytes(key, &blob, sizeof(blob));
  prefs.end();
  calStore(id, c);
  t.filter.reset();
  const TagEvent done = {TEV_LOC_CAL_DONE, TR_NONE, millis(), id, med, truth, (float)c.n};
  xQueueSend(g_tagEvents, &done, 0);
  const uint32_t info = id | ((uint32_t)c.n << 8) | (c.slopeDropped ? 0x1000UL : 0UL);
  const TagEvent model = {TEV_LOC_CAL_MODEL, TR_NONE, millis(), info, c.a, c.b, c.rms};
  xQueueSend(g_tagEvents, &model, 0);
}

static void sendRadioPacket(LocSnapshot &ls) {
  static uint16_t seq = 0;
  const TagPacket t = tagFusionPacket();
  TagRadioPacket p;
  memset(&p, 0, sizeof(p));
  p.magic[0] = 'V';
  p.magic[1] = 'T';
  p.version = RADIO_VERSION;
  p.size = (uint8_t)sizeof(p);
  strncpy(p.node, TAG_NODE_ID, sizeof(p.node));
  p.seq = seq++;
  p.uptimeS = t.uptimeS;
  p.state = t.state;
  p.lpi = t.lpi;
  p.components = t.components;
  p.locState = ls.state;
  uint16_t f = 0;
  if (t.alert) f |= RP_ALERT;
  if (t.alertLatched) f |= RP_LATCHED;
  if (t.radarOk) f |= RP_RADAR_OK;
  if (t.radarOk && t.presence) f |= RP_PRESENCE;
  if (t.radarOk && t.breathing) f |= RP_BREATHING;
  if (t.co2Ok) f |= RP_CO2_OK;
  if (t.co2Rise) f |= RP_CO2_RISE;
  if (t.imuOk) f |= RP_IMU_OK;
  if (t.imuMovement) f |= RP_IMU_MOVE;
  if (t.vibration) f |= RP_VIBRATION;
  if (t.structuralShift) f |= RP_SHIFT;
  if (t.collapse) f |= RP_COLLAPSE;
  p.flags = f;
  p.targetCm = (t.radarOk && t.presence) ? (uint16_t)lroundf(t.targetDistM * 100.0f) : 0;
  p.breathBpm10 = (uint16_t)lroundf(t.breathBpm * 10.0f);
  p.co2Ppm = t.co2Ok ? t.co2Ppm : 0;
  p.tempC10 = (int16_t)lroundf(t.tempC * 10.0f);
  p.rhPct = (uint8_t)constrain(lroundf(t.rhPct), 0L, 100L);
  p.co2Band = t.co2Band;
  if (ls.fix) {
    p.xCm = (int16_t)constrain(lroundf(ls.x * 100.0f), -32768L, 32767L);
    p.yCm = (int16_t)constrain(lroundf(ls.y * 100.0f), -32768L, 32767L);
    p.errCm = (uint16_t)constrain(lroundf(ls.err * 100.0f), 0L, 65535L);
    p.used = ls.used;
  }
  p.anchorCount = ls.anchorCount;
  for (uint8_t i = 0; i < ls.anchorCount; i++) {
    const AnchorView &a = ls.anchors[i];
    RadioAnchor &ra = p.anchors[i];
    ra.id = a.id;
    ra.xCm = (int16_t)lroundf(a.x * 100.0f);
    ra.yCm = (int16_t)lroundf(a.y * 100.0f);
    ra.zCm = (int16_t)lroundf(a.z * 100.0f);
    ra.rangeCm = (uint16_t)constrain(lroundf(a.floorM * 100.0f), 0L, 65535L);
    ra.rssi = a.rssi;
    ra.flags = (a.fresh ? RA_FRESH : 0) | (a.used ? RA_USED : 0) | (a.outlier ? RA_OUTLIER : 0);
  }
  if (esp_now_send(BROADCAST_MAC, (const uint8_t *)&p, sizeof(p)) == ESP_OK) ls.radioSent++;
  else ls.radioFailed++;
}

static void locTask(void *param) {
  (void)param;
  static AnchorTrack tracks[LOC_MAX_ANCHOR_ID + 1];
  LocSnapshot ls;
  memset(&ls, 0, sizeof(ls));
  if (!locRadioStart()) {
    ls.state = LOC_WIFI_FAIL;
    publishLocSnapshot(ls);
    postTagEvent(TEV_LOC_WIFI_FAIL, millis(), 0, 0.0f, 0.0f);
    vTaskDelete(nullptr);
    return;
  }
  const uint8_t calibrated = locLoadCal();
  postTagEvent(TEV_LOC_READY, millis(), g_locChannel, calibrated, 0.0f);
  ls.state = LOC_NO_ANCHORS;
  publishLocSnapshot(ls);
  LocTracker tracker;
  uint8_t known = 0, next = 1;
  uint32_t lastScanMs = 0, lastRadioMs = 0;
  bool scanned = false, fixShown = false;
  int8_t lastOutlierId = 0;
  for (;;) {
    if (g_calAnchor != 0 || g_calClearId != 0) locCalibrate(tracks);
    uint32_t now = millis();
    if (!scanned || Elapsed::ms(now, lastScanMs) >= LOC_SCAN_MS ||
        (known < 3 && Elapsed::ms(now, lastScanMs) >= LOC_RESCAN_MS)) {
      locScan(tracks, known);
      scanned = true;
      lastScanMs = millis();
      ls.scans++;
    }
    // range the next known anchor (round robin)
    uint8_t id = 0;
    for (uint8_t k = 0; k < LOC_MAX_ANCHOR_ID && id == 0; k++) {
      const uint8_t c = (uint8_t)((next - 1 + k) % LOC_MAX_ANCHOR_ID + 1);
      if (tracks[c].known) id = c;
    }
    if (id != 0) {
      AnchorTrack &t = tracks[id];
      float m;
      if (locMeasure(t, m)) {
        float r = RangeCal::apply(m, g_cal[id].a, g_cal[id].b);
        t.filter.add(r > 0.0f ? r : 0.0f);
        t.rangeMs = millis();
        t.ok++;
      } else {
        t.failed++;
      }
      next = (uint8_t)(id % LOC_MAX_ANCHOR_ID + 1);
    } else {
      vTaskDelay(pdMS_TO_TICKS(250));
    }
    now = millis();
    // A handled tag is being moved: its position starts again.
    FusionStatus fs;
    readFusionSnapshot(fs);
    ls.moving = fs.state == TAG_PLACING;
    if (ls.moving) tracker.reset();
    // Solve with the anchors ranged recently.
    LocRange in[LOC_MAX_ANCHORS];
    uint8_t ids[LOC_MAX_ANCHORS];
    uint8_t n = 0;
    for (uint8_t a = 1; a <= LOC_MAX_ANCHOR_ID; a++) {
      AnchorTrack &t = tracks[a];
      t.used = t.outlier = false;
      if (!t.known || t.filter.count() == 0 || t.rangeMs == 0 || Elapsed::ms(now, t.rangeMs) > LOC_RANGE_MAX_AGE_MS)
        continue;
      if (n >= LOC_MAX_ANCHORS) break;
      const float s = t.filter.spread();
      in[n].x = t.info.x;
      in[n].y = t.info.y;
      in[n].r = LocSolver::horizontalRange(t.filter.median(), t.info.z - g_tagHeightM);
      in[n].sigma = s > LOC_MIN_ERR_M ? s : LOC_MIN_ERR_M;
      ids[n++] = a;
    }
    LocFix fix;
    LocSolver::solve(in, n, fix);
    if (fix.valid) {
      for (uint8_t i = 0; i < n; i++) {
        tracks[ids[i]].used = (int)i != fix.outlier;
        tracks[ids[i]].outlier = (int)i == fix.outlier;
      }
      const int8_t outId = fix.outlier >= 0 ? (int8_t)ids[fix.outlier] : 0;
      if (outId != 0 && outId != lastOutlierId) postTagEvent(TEV_LOC_OUTLIER, now, outId, fix.outlierResidual, 0.0f);
      lastOutlierId = outId;
      tracker.update(fix, now);
    }
    // Publish.
    const bool fixNow = tracker.valid(now);
    if (fixNow && !fixShown) {
      const TagEvent ev = {TEV_LOC_FIX_ON, TR_NONE, now, tracker.used(), tracker.x(), tracker.y(), tracker.err()};
      xQueueSend(g_tagEvents, &ev, 0);
    }
    if (!fixNow && fixShown) postTagEvent(TEV_LOC_FIX_LOST, now, ls.moving ? 1 : 0, 0.0f, 0.0f);
    fixShown = fixNow;
    ls.fix = fixNow;
    ls.x = tracker.x();
    ls.y = tracker.y();
    ls.err = tracker.err();
    ls.used = fixNow ? tracker.used() : 0;
    ls.poorGeometry = fixNow && tracker.poorGeometry();
    ls.state = known == 0 ? LOC_NO_ANCHORS : (!fixNow ? LOC_SEARCHING : (ls.poorGeometry ? LOC_POOR_GEOMETRY : LOC_FIX));
    ls.solveSeq++;
    ls.anchorCount = 0;
    for (uint8_t a = 1; a <= LOC_MAX_ANCHOR_ID && ls.anchorCount < LOC_MAX_ANCHORS; a++) {
      const AnchorTrack &t = tracks[a];
      if (!t.known) continue;
      AnchorView &v = ls.anchors[ls.anchorCount++];
      v.id = a;
      v.x = t.info.x;
      v.y = t.info.y;
      v.z = t.info.z;
      v.rssi = t.ftmRssi != 0 ? t.ftmRssi : t.scanRssi;
      v.fresh = t.filter.count() > 0 && t.rangeMs != 0 && Elapsed::ms(now, t.rangeMs) <= LOC_RANGE_MAX_AGE_MS;
      v.rangeM = v.fresh ? t.filter.median() : 0.0f;
      v.floorM = v.fresh ? LocSolver::horizontalRange(v.rangeM, t.info.z - g_tagHeightM) : 0.0f;
      v.calN = g_cal[a].n;
      v.calA = g_cal[a].a;
      v.calB = g_cal[a].b;
      v.used = t.used;
      v.outlier = t.outlier;
      v.ok = t.ok;
      v.failed = t.failed;
      v.lastStatus = t.lastStatus;
    }
    if (Elapsed::ms(now, lastRadioMs) >= RADIO_PERIOD_MS) {
      lastRadioMs = now;
      sendRadioPacket(ls);
    }
    publishLocSnapshot(ls);
  }
}

static const char *boolText(bool value) {
  return value ? "TRUE" : "FALSE";
}

static const char *jsonBool(bool value) {
  return value ? "true" : "false";
}

static void printDivider(char c) {
  char line[62];
  memset(line, c, 60);
  line[60] = '\n';
  line[61] = '\0';
  Serial.print(line);                            // one write, not 61
}

// ================= IMU EVENT MESSAGES (MPU6050 module v2.1) =================
static void printCalibration() {
  ImuSnapshot s;
  readImuSnapshot(s);
  const CalibrationResult &c = s.cal;
  Serial.printf("[IMU-CAL] Calibration complete (attempt %u)\n", (unsigned)c.attempts);
  Serial.printf("[IMU-CAL] Gyro bias (dps)  : X %+.2f  Y %+.2f  Z %+.2f\n", c.gyroBias[0], c.gyroBias[1], c.gyroBias[2]);
  Serial.printf("[IMU-CAL] |a| at rest      : %.3f g (noise %.1f mg)\n", c.accelMagRef, c.accelStd * 1000.0f);
  Serial.printf("[IMU-CAL] DWT noise sigma  : %.1f mg -> knock energy threshold %.3f g\n",
                c.noiseSigma * 1000.0f, c.tapThreshold);
  Serial.printf("[IMU-CAL] Reference tilt   : Roll %+.1f deg  Pitch %+.1f deg\n", c.roll, c.pitch);
  if (c.degraded) {
    Serial.printf("[IMU-CAL] WARNING: node not still after %u attempts - accepted the latest one "
                  "(gyro sd %.2f dps, accel sd %.1f mg, turn %.1f deg).\n",
                  (unsigned)c.attempts, c.gyroStd, c.accelStd * 1000.0f, c.turnDeg);
    Serial.println("[IMU-CAL] Knock sensitivity is reduced; it is restored automatically once the site is quiet.");
  }
  Serial.println("[IMU-CAL] IMU ready - tapping, body movement, shift and collapse detection running");
}

// [INFO] lines (rejected bursts, too-short movements) are rate limited.
static bool infoAllowed(uint32_t now) {
  if (g_infoStarted && (now - g_infoLastMs) < INFO_PRINT_INTERVAL_MS) {
    g_infoSuppressed++;
    return false;
  }
  g_infoStarted = true;
  g_infoLastMs = now;
  return true;
}

static void endInfoLine() {
  if (g_infoSuppressed > 0) Serial.printf(" (+%lu more suppressed)", (unsigned long)g_infoSuppressed);
  Serial.println();
  g_infoSuppressed = 0;
}

static const char *interruptText(RejectReason reason) {
  return reason == REASON_SENSOR_FAULT ? "sensor fault" : "recalibration";
}

static void printKnockRejected(const ImuEvent &ev) {
  if (!infoAllowed(ev.timeMs)) return;
  switch (ev.reason) {
    case REASON_LOW_FREQUENCY:
      Serial.printf("[IMU-INFO] Burst not counted as a knock: low-frequency (footstep-like), "
                    "%.0f %% of energy above 62 Hz, needs %.0f %%", ev.value1, TAP_MIN_HF_RATIO * 100.0f);
      break;
    case REASON_TOO_LONG:
      Serial.printf("[IMU-INFO] Burst not counted as a knock: %.0f ms without decaying, a knock decays within %lu ms",
                    ev.value1, (unsigned long)(TAP_MAX_BLOCKS * BLOCK_MS));
      break;
    case REASON_NO_ONSET:
      Serial.printf("[IMU-INFO] Burst not counted as a knock: no sharp onset (rise %.0f ms, a knock rises within %lu ms) - "
                    "hum or buzz, not an impact", ev.value1, (unsigned long)KNOCK_MAX_RISE_MS);
      break;
    case REASON_BUZZ:
      Serial.printf("[IMU-INFO] Burst not counted as a knock: steady buzz for %.0f ms, a knock decays", ev.value1);
      break;
    case REASON_ECHO:
      Serial.printf("[IMU-INFO] Burst merged with the previous knock: only %.0f ms apart (echo)", ev.value1);
      break;
    case REASON_PERIODIC:
      Serial.printf("[IMU-INFO] Impact ignored: same metronomic rhythm as the machine (timing spread %.1f %%)", ev.value1);
      break;
    case REASON_VIBRATION:
      Serial.print("[IMU-INFO] Knock ignored: ambient vibration active");
      break;
    case REASON_VIBRATION_HOLDOFF:
      Serial.printf("[IMU-INFO] Knock ignored: vibration stopped %.1f s ago (waiting %.0f s)",
                    ev.value1, VIB_HOLDOFF_MS / 1000.0f);
      break;
    case REASON_IMPACT:
      Serial.print("[IMU-INFO] Knock ignored: free fall or impact in progress");
      break;
    case REASON_HANDLING:
      Serial.printf("[IMU-INFO] Knock ignored: node handled %.1f s ago (waiting %.0f s)",
                    ev.value1, DISTURBANCE_HOLDOFF_MS / 1000.0f);
      break;
    default:
      Serial.print("[IMU-INFO] Knock ignored");
      break;
  }
  endInfoLine();
}

static void printPatternRejected(const ImuEvent &ev) {
  const unsigned long n = (unsigned long)ev.count;
  switch (ev.reason) {
    case REASON_TOO_FEW:
      Serial.printf("[IMU-REJECT] Tap sequence ended with %lu of %u knocks (no further knock within %.0f s)\n",
                    n, (unsigned)TAP_PATTERN_COUNT, ev.value1);
      break;
    case REASON_TILT:
      Serial.printf("[IMU-REJECT] Tap pattern of %lu knocks rejected: node tilted %.1f deg while knocking (limit %.1f deg)\n",
                    n, ev.value1, TAP_TILT_TOLERANCE_DEG);
      break;
    case REASON_HANDLING:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks rejected: node rotated at %.0f deg/s (handling)\n",
                    n, ev.value1);
      break;
    case REASON_VIBRATION:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks rejected: continuous ambient vibration started\n", n);
      break;
    case REASON_IMPACT:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks rejected: free fall or impact\n", n);
      break;
    case REASON_PERIODIC:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks rejected: metronomic impacts (timing spread %.1f %%) - "
                    "machine, not a person\n", n, ev.value1);
      break;
    case REASON_BOUNCE:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks rejected: each impact weaker and sooner - bouncing debris\n", n);
      break;
    case REASON_SHIFT:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks rejected: structural shift of %.1f deg\n", n, ev.value1);
      break;
    case REASON_SENSOR_FAULT:
    case REASON_RECALIBRATION:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks interrupted by %s\n", n, interruptText(ev.reason));
      break;
    default:
      Serial.printf("[IMU-REJECT] Tap sequence of %lu knocks rejected\n", n);
      break;
  }
}

static void printPatternWithdrawn(const ImuEvent &ev) {
  if (ev.reason == REASON_PERIODIC) {
    Serial.printf("[IMU-REJECT] Tapping pattern WITHDRAWN: impacts became metronomic (timing spread %.1f %%) - "
                  "machine, not a person. Movement flag cleared.\n", ev.value1);
  } else {
    Serial.printf("[IMU-REJECT] Tapping pattern WITHDRAWN: continuous vibration began %.1f s after it - "
                  "machinery, not a victim. Movement flag cleared.\n", ev.value1);
  }
}

static void printBodyRejected(const ImuEvent &ev) {
  switch (ev.reason) {
    case REASON_TOO_SHORT:
      if (!infoAllowed(ev.timeMs)) return;
      Serial.printf("[IMU-INFO] Movement not counted: too short (%.1f s, needs %.1f s)",
                    ev.value1, BODY_MIN_MS / 1000.0f);
      endInfoLine();
      break;
    case REASON_SETTLING:
      Serial.printf("[IMU-REJECT] Movement not counted: node did not return to rest (lasting tilt %.2f deg) - "
                    "settling debris, not a body\n", ev.value1);
      break;
    case REASON_TOO_LARGE:
      Serial.printf("[IMU-REJECT] Movement not counted: tilt of %.1f deg is too large (limit %.1f deg) - "
                    "handling or a rocking slab\n", ev.value1, BODY_MAX_PEAK_DEG);
      break;
    case REASON_OSCILLATION:
      Serial.printf("[IMU-REJECT] Movement not counted: node swung back and forth (%lu swings, %.2f deg) - "
                    "ground shaking or aftershock, not a body\n", (unsigned long)ev.count, ev.value1);
      break;
    case REASON_NO_ROTATION:
      Serial.printf("[IMU-REJECT] Movement not counted: gyro saw only %.2f of %.2f deg - "
                    "ground motion, not a real tilt\n", ev.value1, ev.value2);
      break;
    case REASON_HANDLING:
      Serial.printf("[IMU-REJECT] Movement not counted: node rotated at %.0f deg/s (handling)\n", ev.value1);
      break;
    case REASON_VIBRATION:
      Serial.println("[IMU-REJECT] Movement not counted: continuous ambient vibration");
      break;
    case REASON_IMPACT:
      Serial.println("[IMU-REJECT] Movement not counted: free fall or impact");
      break;
    case REASON_SHIFT:
      Serial.printf("[IMU-REJECT] Movement not counted: structural shift of %.1f deg\n", ev.value1);
      break;
    case REASON_TOO_FEW:
      Serial.printf("[IMU-REJECT] Body movement not confirmed: only %lu of %u episodes within %.0f s\n",
                    (unsigned long)ev.count, (unsigned)BODY_EPISODES_REQUIRED, ev.value1);
      break;
    case REASON_SENSOR_FAULT:
    case REASON_RECALIBRATION:
      Serial.printf("[IMU-REJECT] Movement interrupted by %s\n", interruptText(ev.reason));
      break;
    default:
      Serial.println("[IMU-REJECT] Movement not counted");
      break;
  }
}

static void printImuEvent(const ImuEvent &ev) {
  switch (ev.type) {
    case IMU_EV_TAP:
      if (ev.value2 > 0.5f) {
        Serial.printf("[IMU] Knock %lu | DWT energy %.3f g (tapping continues)\n", (unsigned long)ev.count, ev.value1);
      } else if (ev.count < TAP_PATTERN_COUNT) {
        Serial.printf("[IMU] Knock %lu/%u detected | DWT energy %.3f g\n",
                      (unsigned long)ev.count, (unsigned)TAP_PATTERN_COUNT, ev.value1);
      } else {
        Serial.printf("[IMU] Knock %lu detected | DWT energy %.3f g\n", (unsigned long)ev.count, ev.value1);
      }
      break;
    case IMU_EV_TAP_PATTERN:
      Serial.printf("[IMU] TAPPING PATTERN CONFIRMED: %lu knocks in %.1f s -> sign of life, "
                    "IMU movement flag TRUE (LPI +%.0f)\n",
                    (unsigned long)ev.count, ev.value1, ev.value2);
      break;
    case IMU_EV_TAP_SEQUENCE_END:
      if (ev.value2 > 1.5f) {
        Serial.printf("[IMU] Machine impacts ended: %lu impacts over %.1f s (not counted as knocks)\n",
                      (unsigned long)ev.count, ev.value1);
      } else if (ev.value2 > 0.5f) {
        Serial.printf("[IMU] Tapping continues: %lu more knock(s) kept the movement flag on\n", (unsigned long)ev.count);
      } else {
        Serial.printf("[IMU] Tapping ended: %lu knocks over %.1f s\n", (unsigned long)ev.count, ev.value1);
      }
      break;
    case IMU_EV_PATTERN_REJECTED:
      printPatternRejected(ev);
      break;
    case IMU_EV_PATTERN_WITHDRAWN:
      printPatternWithdrawn(ev);
      break;
    case IMU_EV_KNOCK_REJECTED:
      printKnockRejected(ev);
      break;
    case IMU_EV_BODY_EPISODE:
      if (ev.count == 0) {
        Serial.printf("[IMU] Body movement continues (%.2f deg, %.1f s) - movement flag refreshed\n",
                      ev.value1, ev.value2);
      } else {
        Serial.printf("[IMU] Body movement episode %lu/%u (%.2f deg peak, %.1f s)\n",
                      (unsigned long)ev.count, (unsigned)BODY_EPISODES_REQUIRED, ev.value1, ev.value2);
      }
      break;
    case IMU_EV_BODY_MOVEMENT:
      Serial.printf("[IMU] SLOW BODY MOVEMENT CONFIRMED: %lu episodes in %.0f s -> sign of life, "
                    "IMU movement flag TRUE (LPI +%.0f)\n",
                    (unsigned long)ev.count, ev.value1, ev.value2);
      break;
    case IMU_EV_BODY_REJECTED:
      printBodyRejected(ev);
      break;
    case IMU_EV_VIBRATION_ON:
      Serial.printf("[IMU] AMBIENT VIBRATION detected (continuous %.1f s, %.0f %% of last 2 s) - "
                    "knock detection paused\n", ev.value2, ev.value1);
      break;
    case IMU_EV_VIBRATION_OFF:
      Serial.printf("[IMU] Ambient vibration ended after %.1f s - knock detection resumes in %.0f s\n",
                    ev.value1, VIB_HOLDOFF_MS / 1000.0f);
      break;
    case IMU_EV_STRUCTURAL_SHIFT:
      Serial.printf("[IMU] STRUCTURAL SHIFT confirmed: %.1f deg (%.1f deg since start) - "
                    "rescuer safety alert, node re-referenced\n",
                    ev.value1, ev.value2);
      break;
    case IMU_EV_COLLAPSE: {
      const float t = ev.value1 / 1000.0f;
      Serial.printf("[IMU] SECONDARY COLLAPSE: free fall %.0f ms (approx. %.2f m drop), impact %.2f g\n",
                    ev.value1, 0.5f * 9.81f * t * t, ev.value2);
      break;
    }
    case IMU_EV_NOISE_UPDATE:
      Serial.printf("[IMU-CAL] Site quieter than at calibration - knock threshold %.3f g (was %.3f g)%s\n",
                    ev.value1, ev.value2, ev.count ? " - full sensitivity restored" : "");
      break;
    case IMU_EV_GYRO_REZERO:
      Serial.printf("[IMU-CAL] Gyro zero-rate corrected by %.2f dps (node still, gyro read a steady rate)\n", ev.value1);
      break;
    case IMU_EV_SENSOR_FOUND:
      Serial.printf("[INIT] %s detected at 0x%02X (WHO_AM_I 0x%02X)\n",
                    ev.count == 0x68 ? "MPU6050" : "MPU6050-compatible IMU",
                    (unsigned)ev.value1, (unsigned)ev.count);
      Serial.println("[INIT] Configured: +/-4 g, +/-500 dps, DLPF 184 Hz, 500 Hz sampling");
      break;
    case IMU_EV_SENSOR_MISSING:
      if (ev.value1 > 0.5f) {
        Serial.printf("[RECOVERY] MPU6050 not responding - retry %lu\n", (unsigned long)ev.count);
      } else if (ev.count == 1) {
        Serial.println("[INIT] MPU6050 not detected. Check wiring:");
        Serial.println("       VCC -> 3V3, GND -> GND, SDA -> GPIO 8, SCL -> GPIO 9, AD0 -> GND");
        Serial.printf("[INIT] Retrying every %lu s...\n", (unsigned long)(RETRY_MS / 1000UL));
      } else {
        Serial.printf("[INIT] MPU6050 not detected - retry %lu\n", (unsigned long)ev.count);
      }
      break;
    case IMU_EV_CAL_START:
      Serial.printf("[IMU-CAL] Calibrating (attempt %lu/%u) - keep the node completely still for 2 s...\n",
                    (unsigned long)ev.count, (unsigned)CAL_MAX_ATTEMPTS);
      break;
    case IMU_EV_CAL_RETRY:
      Serial.printf("[IMU-CAL] Attempt %lu/%u: node not still (motion %.1fx the limit, turned %.1f deg) - retrying\n",
                    (unsigned long)ev.count, (unsigned)CAL_MAX_ATTEMPTS, ev.value1, ev.value2);
      if (ev.count + 1 == CAL_MAX_ATTEMPTS) {
        Serial.println("[IMU-CAL] Next attempt is the last; if vibration persists it is accepted as is.");
      }
      break;
    case IMU_EV_CAL_IMPLAUSIBLE:
      Serial.printf("[IMU-CAL] Accelerometer reads %.2f g at rest (expected about 1 g) - check the sensor; retrying\n",
                    ev.value1);
      break;
    case IMU_EV_CAL_DONE:
      printCalibration();
      break;
    case IMU_EV_SENSOR_FAULT:
      Serial.printf("[FAULT] MPU6050 communication lost (fault #%lu) - auto-recovery every %lu s\n",
                    (unsigned long)ev.count, (unsigned long)(RETRY_MS / 1000UL));
      break;
    case IMU_EV_SENSOR_RECOVERED:
      if (ev.value1 > 0.5f) {
        Serial.println("[RECOVERY] MPU6050 recovered - calibration and reference orientation retained");
      } else {
        Serial.println("[RECOVERY] MPU6050 recovered and calibrated");
      }
      break;
  }
}

// ================= TAG EVENT MESSAGES =================
static const char *locStateText(uint8_t s) {
  switch (s) {
    case LOC_OFF:           return "off";
    case LOC_NO_ANCHORS:    return "no_anchors";
    case LOC_SEARCHING:     return "searching";
    case LOC_FIX:           return "fix";
    case LOC_POOR_GEOMETRY: return "poor_geometry";
    case LOC_WIFI_FAIL:     return "wifi_fail";
    default:                return "?";
  }
}

static const char *ftmStatusText(uint8_t s) {
  switch (s) {
    case FTM_STATUS_SUCCESS:       return "ok";
    case FTM_STATUS_UNSUPPORTED:   return "FTM not supported by the anchor";
    case FTM_STATUS_CONF_REJECTED: return "request rejected";
    case FTM_STATUS_NO_RESPONSE:   return "no response";
    case FTM_STATUS_FAIL:          return "failed";
    case FTM_NO_ANSWER:            return "no answer";
    default:                       return "error";
  }
}

static const char *tagStateText(uint8_t s) {
  switch (s) {
    case TAG_STARTING: return "STARTING";
    case TAG_PLACING:  return "PLACING";
    case TAG_HOLD_OFF: return "HOLD-OFF";
    case TAG_SETTLING: return "SETTLING";
    case TAG_ARMED:    return "ARMED";
    default:           return "?";
  }
}

static const char *co2BandText(uint8_t b) {
  switch (b) {
    case CO2_BAND_NORMAL:    return "NORMAL";
    case CO2_BAND_POOR:      return "POOR VENTILATION";
    case CO2_BAND_HIGH:      return "HIGH";
    case CO2_BAND_HAZARD:    return "HAZARD";
    case CO2_BAND_SEVERE:    return "SEVERE";
    case CO2_BAND_IDLH:      return "IDLH";
    default:                 return "?";
  }
}

static const char *co2BandAdvice(uint8_t b) {
  switch (b) {
    case CO2_BAND_NORMAL:    return "fresh to normal indoor air";
    case CO2_BAND_POOR:      return "poorly ventilated space";
    case CO2_BAND_HIGH:      return "unacceptable indoor air; above the SCD40's specified range, value indicative";
    case CO2_BAND_HAZARD:    return "above the 8 h exposure limit (OSHA/NIOSH 5000 ppm) - rescuers use breathing protection";
    case CO2_BAND_SEVERE:    return "above the 15 min exposure limit (NIOSH 30000 ppm)";
    case CO2_BAND_IDLH:      return "at the sensor's maximum: immediately dangerous to life (NIOSH IDLH 40000 ppm)";
    default:                 return "";
  }
}

static const char *radarTargetText(uint8_t target) {
  switch (target & RADAR_BOTH) {
    case RADAR_MOVING:     return "moving";
    case RADAR_STATIONARY: return "stationary";
    case RADAR_BOTH:       return "moving+stationary";
    default:               return "none";
  }
}

// What the radar's presence rests on: the chip's target, the per-gate
// energies only, or the hold after the return faded.
static const char *presenceText(const RadarStatus &r) {
  if (r.presenceHeld) return "held";
  if (r.fromGates) return "stationary (gate energy)";
  return radarTargetText(r.target);
}

static void componentsText(uint8_t mask, char *out, size_t size) {
  out[0] = '\0';
  if (mask & LPI_BIT_PRESENCE)  strlcat(out, "radar presence + ", size);
  if (mask & LPI_BIT_BREATHING) strlcat(out, "breathing + ", size);
  if (mask & LPI_BIT_CO2)       strlcat(out, "CO2 rise + ", size);
  if (mask & LPI_BIT_IMU)       strlcat(out, "IMU movement + ", size);
  const size_t len = strlen(out);
  if (len >= 3) out[len - 3] = '\0';
  else strlcpy(out, "none", size);
}

static void printTagEvent(const TagEvent &ev) {
  switch (ev.type) {
    case TEV_RADAR_FOUND: {
      RadarSnapshot rs;
      readRadarSnapshot(rs);
      Serial.printf("[INIT] HLK-LD2410C radar found - firmware V%u.%02X.%08lX\n", (unsigned)rs.health.fwMajor,
                    (unsigned)rs.health.fwMinor, (unsigned long)rs.health.fwBugfix);
      break;
    }
    case TEV_RADAR_CONFIGURED:
      Serial.printf("[INIT] Radar configured: gates 0-%lu, targets counted within %.2f m, engineering mode %s%s\n",
                    (unsigned long)ev.count, RADAR_RANGE_CM / 100.0f,
                    ev.value1 > 0.5f ? "ON" : "OFF (presence only, no breathing analysis)",
                    ev.value2 > 0.5f ? ", gate limit stored in the radar" : "");
      break;
    case TEV_RADAR_RESOLUTION:
      Serial.println("[INIT] Radar was set to 0.2 m gates - restored the 0.75 m gates this firmware expects and "
                     "restarted the radar");
      break;
    case TEV_RADAR_MISSING:
      if (ev.count == 1 || ev.count % 10 == 0) {
        Serial.printf("[INIT] LD2410C radar not responding (attempt %lu) - check: VCC 5 V, GND, radar TX -> GPIO %d, "
                      "radar RX -> GPIO %d\n", (unsigned long)ev.count, RADAR_RX_PIN, RADAR_TX_PIN);
      }
      break;
    case TEV_RADAR_FAULT:
      Serial.printf("[FAULT] Radar silent for %.0f s (fault #%lu) - reconnecting every %.0f s; IMU and CO2 continue\n",
                    RADAR_TIMEOUT_MS / 1000.0f, (unsigned long)ev.count, RADAR_RETRY_MS / 1000.0f);
      break;
    case TEV_RADAR_RECOVERED:
      Serial.println("[RECOVERY] Radar reporting again - re-configuring");
      break;
    case TEV_PRESENCE_ON:
      Serial.printf("[RADAR] PRESENCE CONFIRMED: %s target at %.2f m, stable for %.0f s (worth LPI +%u)\n",
                    (ev.count & 4) ? "stationary (gate energy)" : radarTargetText((uint8_t)ev.count), ev.value1,
                    ev.value2, (unsigned)LPI_RADAR_PRESENCE);
      break;
    case TEV_PRESENCE_OFF:
      Serial.printf("[RADAR] Presence ended after %.0f s\n", ev.value1);
      break;
    case TEV_PRESENCE_REJECTED:
      switch (ev.reason) {
        case TR_WALKING:
          Serial.printf("[RADAR-REJECT] Target moved %.1f m in %.0f s - a person walking past, not counted\n",
                        ev.value1, ev.value2);
          break;
        case TR_TRANSIENT:
          Serial.printf("[RADAR-REJECT] Target at %.2f m seen for only %.1f s (needs %.0f s) - passer-by, not counted\n",
                        ev.value2, ev.value1, RADAR_CONFIRM_MS / 1000.0f);
          break;
        case TR_INTERMITTENT:
          Serial.printf("[RADAR-REJECT] Target at %.2f m seen in only %.0f %% of the last %.0f s - too intermittent\n",
                        ev.value2, ev.value1, RADAR_CONFIRM_MS / 1000.0f);
          break;
        default:
          Serial.println("[RADAR-REJECT] Target not counted");
          break;
      }
      break;
    case TEV_BREATHING_ON:
      Serial.printf("[RADAR] BREATHING RHYTHM (experimental): %.1f /min at gate %lu (~%.2f-%.2f m), quality %.2f (worth LPI +%u)\n",
                    ev.value1, (unsigned long)ev.count, ev.count * RADAR_GATE_CM / 100.0f,
                    (ev.count + 1) * RADAR_GATE_CM / 100.0f, ev.value2, (unsigned)LPI_RADAR_BREATHING);
      break;
    case TEV_BREATHING_OFF:
      Serial.printf("[RADAR] Breathing rhythm lost after %.0f s\n", ev.value1);
      break;
    case TEV_CO2_FOUND: {
      Co2Snapshot cs;
      readCo2Snapshot(cs);
      Serial.printf("[INIT] SCD40 CO2 sensor found (serial %04X%04X%04X) - altitude %u m, "
                    "self-calibration off (a void never sees fresh air)\n",
                    cs.serial[0], cs.serial[1], cs.serial[2], (unsigned)CO2_SENSOR_ALTITUDE_M);
      break;
    }
    case TEV_CO2_MISSING:
      if (ev.count == 1 || ev.count % 10 == 0) {
        Serial.printf("[INIT] SCD40 CO2 sensor not responding (attempt %lu) - check: VDD 3V3, GND, SDA GPIO %d, "
                      "SCL GPIO %d\n", (unsigned long)ev.count, I2C_SDA_PIN, I2C_SCL_PIN);
      }
      break;
    case TEV_CO2_FAULT:
      Serial.printf("[FAULT] SCD40 CO2 sensor lost (fault #%lu) - retrying every %.0f s; radar and IMU continue\n",
                    (unsigned long)ev.count, SCD_RETRY_MS / 1000.0f);
      break;
    case TEV_CO2_RECOVERED:
      Serial.println("[RECOVERY] SCD40 CO2 sensor measuring again");
      break;
    case TEV_CO2_READY:
      Serial.printf("[CO2] Warm-up done: %.0f ppm - rate of rise available after %u readings (~%u s)\n",
                    ev.value1, (unsigned)CO2_DWT_WINDOW, (unsigned)(CO2_DWT_WINDOW * 5));
      break;
    case TEV_CO2_RISE_ON:
      Serial.printf("[CO2] CO2 ACCUMULATION: +%.1f ppm/min sustained for %.0f s (+%.0f ppm) (worth LPI +%u)\n",
                    ev.value1, ev.value3, ev.value2, (unsigned)LPI_CO2_RISE);
      break;
    case TEV_CO2_RISE_OFF:
      Serial.printf("[CO2] CO2 accumulation ended (peak %.0f ppm, flag held %.0f s)\n", ev.value1, ev.value2);
      break;
    case TEV_CO2_REJECTED:
      if (ev.reason == TR_PUFF) {
        Serial.printf("[CO2-REJECT] Breath puff on the sensor (+%.0f ppm in one reading, %.0f s ago) - "
                      "a rescuer's breath, not counted\n", ev.value1, ev.value2);
      } else if (ev.reason == TR_WEAK_RISE) {
        Serial.printf("[CO2-REJECT] CO2 rose for %.0f s but only by %.0f ppm, or the readings were decaying - "
                      "not counted\n", ev.value1, ev.value2);
      } else {
        Serial.printf("[CO2-REJECT] CO2 rise lasted only %.0f s (+%.0f ppm) - needs %.0f s, not counted\n",
                      ev.value1, ev.value2, CO2_SUSTAIN_MS / 1000.0f);
      }
      break;
    case TEV_CO2_BAND:
      Serial.printf("[CO2] Environment: %s (%.0f ppm) - %s\n", co2BandText((uint8_t)ev.count), ev.value1,
                    co2BandAdvice((uint8_t)ev.count));
      break;
    case TEV_TAG_STATE:
      switch (ev.count) {
        case TAG_PLACING:
          Serial.println("[FUSION] Tag is being handled - scoring paused");
          break;
        case TAG_HOLD_OFF:
          Serial.printf("[FUSION] Tag placed and still - %.0f s hold-off so rescuers can step away "
                        "(type 'a' to arm now)\n", ev.value1);
          break;
        case TAG_SETTLING: {
          FusionStatus fs;
          readFusionSnapshot(fs);
          Serial.printf("[FUSION] Tag fell (secondary collapse) - %.0f s settling before scoring resumes%s\n", ev.value1,
                        fs.alert ? "; the victim alert stays active" : "");
          break;
        }
        case TAG_ARMED:
          printDivider('=');
          Serial.println("[FUSION] TAG ARMED - victim detection active (LPI alert at 75)");
          printDivider('=');
          break;
        default:
          break;
      }
      break;
    case TEV_ALERT_ON: {
      char parts[96];
      componentsText((uint8_t)ev.value1, parts, sizeof(parts));
      RadarSnapshot rs;
      readRadarSnapshot(rs);
      printDivider('!');
      Serial.printf("[ALERT] *** VICTIM ALERT *** %s | LPI %lu / 100 (%s)\n", TAG_NODE_ID, (unsigned long)ev.count, parts);
      if (rs.status.presence) {
        Serial.printf("[ALERT] Radar target at %.2f m from the tag", rs.status.trackDistM);
        if (rs.status.breathing) Serial.printf(", breathing %.1f /min", rs.status.breathBpm);
        Serial.println();
      }
      printDivider('!');
      break;
    }
    case TEV_ALERT_OFF:
      if (ev.reason == TR_HANDLED) {
        Serial.printf("[ALERT] Victim alert cleared after %.0f s - the tag was picked up / moved (scoring paused "
                      "until it is placed again)\n", ev.value1);
      } else {
        Serial.printf("[ALERT] Victim alert cleared after %.0f s (LPI below %u for %.0f s)\n", ev.value1,
                      (unsigned)LPI_HOLD_THRESHOLD, FUSION_CLEAR_MS / 1000.0f);
      }
      break;
    case TEV_FUSION_IGNORED:
      if (ev.reason == TR_PASSERBY) {
        Serial.printf("[FUSION] CO2 rise on hold: people passed or moved near the tag %.0f s ago (their breath) - it "
                      "counts if CO2 is still rising (+%.0f ppm) %.0f s from now\n", ev.value1, CO2_MIN_RISE_PPM,
                      ev.value2 + CO2_SUSTAIN_MS / 1000.0f);
      } else if (ev.reason == TR_TAP_GROUP) {
        Serial.printf("[FUSION] Tap group %lu of %u - the IMU points need another group (pause, then tap again) "
                      "within %.0f s\n", (unsigned long)ev.count, (unsigned)FUSION_TAP_GROUPS, ev.value1);
      } else if (ev.reason == TR_TAP_VIBRATION) {
        Serial.printf("[FUSION] Tap group ignored: vibration ended %.1f s ago (needs %.0f s of quiet - machinery?)\n",
                      ev.value1, FUSION_TAP_VIB_QUIET_MS / 1000.0f);
      }
      break;
    case TEV_LOC_READY:
      Serial.printf("[LOC] Wi-Fi ready for FTM ranging on channel %lu - looking for anchors named %s<n>_x_y_h\n",
                    (unsigned long)ev.count, LOC_SSID_PREFIX);
      if (ev.value1 < 0.5f) {
        Serial.println("[LOC] No anchor is calibrated yet: put the tag 3.00 m from an anchor, in clear view, and type "
                       "'k <anchor> 3.00'");
      } else {
        Serial.printf("[LOC] Calibration loaded for %.0f anchor(s) - type 'k list' to see it\n", ev.value1);
      }
      break;
    case TEV_LOC_WIFI_FAIL:
      Serial.println("[LOC] Wi-Fi / ESP-NOW did not start - localization off; detection keeps running");
      break;
    case TEV_LOC_ANCHORS:
      if (ev.count == 0) {
        Serial.printf("[LOC] No anchors found on channel %u - check that they are powered and set up "
                      "(id + pos), on the same channel\n", (unsigned)g_locChannel);
      } else {
        Serial.printf("[LOC] Anchors found: %lu (was %.0f)%s\n", (unsigned long)ev.count, ev.value1,
                      ev.count < 3 ? " - 3 are needed for a position" : "");
      }
      break;
    case TEV_LOC_DUPLICATE:
      Serial.printf("[LOC] Two anchors are set to number %lu - give each anchor its own number ('id' on the anchor)\n",
                    (unsigned long)ev.count);
      break;
    case TEV_LOC_FIX_ON:
      Serial.printf("[LOC] POSITION: x %.2f m, y %.2f m (+/- %.1f m) from %lu anchors\n", ev.value1, ev.value2,
                    ev.value3, (unsigned long)ev.count);
      break;
    case TEV_LOC_FIX_LOST:
      if (ev.count == 1) Serial.println("[LOC] Position cleared: the tag is being moved - a new one follows once it is placed");
      else Serial.printf("[LOC] Position lost - fewer than 3 anchors answered for %.0f s\n", LOC_FIX_MAX_AGE_MS / 1000.0f);
      break;
    case TEV_LOC_OUTLIER:
      Serial.printf("[LOC] Anchor A%lu left out: its range disagrees by %.1f m (blocked or reflected path)\n",
                    (unsigned long)ev.count, ev.value1);
      break;
    case TEV_LOC_CAL_DONE:
      Serial.printf("[LOC] A%lu calibration point %.0f of %u saved: the tag measured %.2f m at a true %.2f m\n",
                    (unsigned long)ev.count, ev.value3, (unsigned)LOC_CAL_POINTS, ev.value1, ev.value2);
      break;
    case TEV_LOC_CAL_MODEL: {
      const unsigned id = ev.count & 0xFFu, points = (ev.count >> 8) & 0x0Fu;
      if (points <= 1 || (ev.value1 == 1.0f && !(ev.count & 0x1000u))) {
        Serial.printf("[LOC] A%u correction: offset %+.2f m", id, ev.value2);
        if (points <= 1) Serial.print(" - add points at other distances (e.g. 1.5 m and 5 m) for a better fit");
        else if (ev.count & 0x1000u) Serial.printf(" (fit error %.2f m)", ev.value3);
        else Serial.printf(" (fit error %.2f m; the points are too close together for a slope)", ev.value3);
        Serial.println();
      } else {
        Serial.printf("[LOC] A%u correction: measured = %.3f x true %+.2f m, fit error %.2f m, from %u points\n", id,
                      ev.value1, ev.value2, ev.value3, points);
      }
      if (ev.count & 0x1000u) {
        Serial.printf("[LOC] A%u: the points did not give a believable slope, so only an offset is used - check the "
                      "tape distances and that nothing blocked the anchor\n", id);
      } else if (ev.value3 > 0.3f) {
        Serial.printf("[LOC] A%u: fit error above 0.3 m - redo the point that looks wrong (same distance replaces it)\n",
                      id);
      }
      break;
    }
    case TEV_LOC_CAL_CLEARED:
      if (ev.count == 0) Serial.println("[LOC] All anchor calibrations cleared");
      else Serial.printf("[LOC] Calibration of A%lu cleared\n", (unsigned long)ev.count);
      break;
    case TEV_LOC_CAL_FAILED:
      if (ev.value1 > 0.5f) {
        Serial.printf("[LOC] Calibration of A%lu failed: only %.0f of %u ranges - keep line of sight, try again\n",
                      (unsigned long)ev.count, ev.value1, (unsigned)LOC_CAL_SAMPLES);
      } else {
        Serial.printf("[LOC] Calibration failed: anchor A%lu not found\n", (unsigned long)ev.count);
      }
      break;
  }
}

// ================= STATUS REPORT =================
static void printReport(uint32_t now) {
  ImuSnapshot is;
  Co2Snapshot cs;
  RadarSnapshot rs;
  FusionStatus fs;
  readImuSnapshot(is);
  readCo2Snapshot(cs);
  readRadarSnapshot(rs);
  readFusionSnapshot(fs);
  const RadarStatus &r = rs.status;
  const Co2Status &c = cs.status;
  const ImuStatus &m = is.status;
  const bool imuOk = is.state == SENSOR_RUNNING;
  const bool radarOk = rs.health.responding;
  const bool co2Ok = cs.running && c.ready;
  const uint32_t up = now / 1000UL;
  g_reportNo++;

  printDivider('-');
  if (g_test.phase == TEST_RUNNING && !g_test.windowClosed) {
    const uint32_t elapsed = Elapsed::ms(now, g_test.phaseStartMs);
    const uint32_t duration = SCENARIOS[g_test.scenario].durationMs;
    const uint32_t remaining = elapsed < duration ? (duration - elapsed + 999UL) / 1000UL : 0;
    Serial.printf("[TEST] Scenario %u running - %lu s remaining\n", (unsigned)(g_test.scenario + 1),
                  (unsigned long)remaining);
  }
  Serial.printf("%s | Report #%lu | Uptime %02lu:%02lu:%02lu | State %s", TAG_NODE_ID, (unsigned long)g_reportNo,
                (unsigned long)(up / 3600UL), (unsigned long)((up / 60UL) % 60UL), (unsigned long)(up % 60UL),
                tagStateText(fs.state));
  if (fs.state == TAG_HOLD_OFF || fs.state == TAG_SETTLING) {
    Serial.printf(" (%lu s left)", (unsigned long)((fs.stateRemainingMs + 999UL) / 1000UL));
  }
  Serial.println();
  if (fs.state == TAG_ARMED) {
    Serial.printf("LIFE PROBABILITY INDEX : %u / 100 (alert at %u) | VICTIM ALERT: %s\n", (unsigned)fs.lpi,
                  (unsigned)LPI_ALERT_THRESHOLD, fs.alert ? "ACTIVE" : "NO");
  } else if (fs.alertLatched) {
    Serial.println("LIFE PROBABILITY INDEX : -- (tag settling after a fall) | VICTIM ALERT: ACTIVE (kept through the fall)");
  } else {
    Serial.println("LIFE PROBABILITY INDEX : -- (scoring starts when the tag is armed)");
  }

  // Radar presence
  Serial.printf("  Radar presence  : +%-2u ", (unsigned)fs.presencePts);
  if (!radarOk) Serial.println("radar not responding");
  else if (fs.radarSuppressed) Serial.println("ignored during and just after vibration (vibration fills every radar gate)");
  else if (r.presence && r.presenceHeld) Serial.printf("held at %.2f m - no return for %.0f s (kept up to %.0f s; a "
                                                       "still person can fade)\n", r.trackDistM, r.heldSeconds,
                                                       RADAR_HOLD_MS / 1000.0f);
  else if (r.presence) Serial.printf("%s target at %.2f m for %.0f s\n", presenceText(r), r.trackDistM,
                                     r.presenceSeconds);
  else if (r.tracking) Serial.printf("target at %.2f m, confirming (%.0f / %.0f s, %.0f %% seen)\n", r.trackDistM,
                                     r.trackSeconds, RADAR_CONFIRM_MS / 1000.0f, r.duty * 100.0f);
  else Serial.printf("no target within %.1f m\n", RADAR_RANGE_CM / 100.0f);
  // Breathing
  Serial.printf("  Radar breathing : +%-2u ", (unsigned)fs.breathingPts);   // experimental
  if (r.breathing) Serial.printf("rhythm %.1f /min (quality %.2f, experimental)\n", r.breathBpm, r.breathQuality);
  else if (r.presence && !r.engineering) Serial.println("unavailable (radar engineering mode off)");
  else if (r.presence && r.breathBurstPct > 0) Serial.printf("searching for a rhythm (quality %.2f, needs %.2f; movement in "
                                                             "%u %% of the window left out)\n", r.breathQuality,
                                                             BREATH_MIN_CORR, (unsigned)r.breathBurstPct);
  else if (r.presence) Serial.printf("searching for a rhythm (quality %.2f, needs %.2f)\n", r.breathQuality, BREATH_MIN_CORR);
  else Serial.println("needs a confirmed radar presence");
  // CO2
  Serial.printf("  CO2 rise        : +%-2u ", (unsigned)fs.co2Pts);
  if (!cs.running) Serial.println(cs.fault ? "CO2 sensor fault" : "CO2 sensor starting");
  else if (!c.ready || !c.rateValid) Serial.println("collecting readings for the rate of rise");
  else if (fs.co2Pts) Serial.printf("%+.1f ppm/min, %.0f ppm above the start of the rise\n", c.rate, c.denoised - c.riseStartPpm);
  else if (fs.co2Suppressed) Serial.printf("rise on hold - people passed the tag; counts if still rising in %.0f s "
                                           "(+%.0f of %.0f ppm)\n", fs.co2WaitMs / 1000.0f, fs.co2GainPpm,
                                           CO2_MIN_RISE_PPM);
  else if (fs.co2Waiting && fs.co2WaitMs) Serial.printf("rise began before arming - counts if it keeps rising for %.0f s "
                                                       "more (+%.0f of %.0f ppm since arming)\n", fs.co2WaitMs / 1000.0f,
                                                       fs.co2GainPpm, CO2_MIN_RISE_PPM);
  else if (fs.co2Waiting) Serial.printf("rise began before arming - counts once it has risen %.0f ppm since arming "
                                        "(+%.0f so far)\n", CO2_MIN_RISE_PPM, fs.co2GainPpm);
  else if (c.puffRecent) Serial.println("breath puff on the sensor - ignored for 2 min");
  else if (c.rising) Serial.printf("rising %+.1f ppm/min for %.0f s (needs %.0f s)\n", c.rate, c.risingSeconds,
                                   CO2_SUSTAIN_MS / 1000.0f);
  else Serial.printf("stable (%+.1f ppm/min, rise needs %+.0f)\n", c.rate, CO2_RATE_THRESHOLD);
  // IMU
  Serial.printf("  IMU movement    : +%-2u ", (unsigned)fs.imuPts);
  if (!imuOk) Serial.println("IMU not ready");
  else if (fs.imuPts) Serial.printf("%s\n", m.tapFlag && m.bodyFlag ? "tapping + body movement" :
                                    (m.tapFlag ? "victim tapping pattern" : "slow body movement"));
  else if (fs.imuStale) Serial.println("movement before arming ignored (counts after a new knock pattern)");
  else if (fs.imuWaitingTaps) Serial.printf("one tap group - tap again after a pause (within %.0f s)\n",
                                            FUSION_TAP_WINDOW_MS / 1000.0f);
  else if (m.tapSequence > 0) Serial.printf("knocks %u / %u\n", (unsigned)m.tapSequence, (unsigned)TAP_PATTERN_COUNT);
  else Serial.println("none");

  if (radarOk) {
    Serial.printf("RADAR  : %s | moving %u cm E%u | still %u cm E%u | %.1f frames/s | engineering %s\n",
                  radarTargetText(r.target), (unsigned)r.movingCm, (unsigned)r.movingEnergy, (unsigned)r.stillCm,
                  (unsigned)r.stillEnergy, rs.health.fps, r.engineering ? "ON" : "OFF");
  } else {
    Serial.printf("RADAR  : not responding (faults %lu)\n", (unsigned long)rs.health.faults);
  }
  if (cs.running && c.valid) {
    Serial.printf("CO2    : %u ppm (filtered %.0f) | %.1f C %.0f %% RH | %s\n", (unsigned)c.ppm, c.filtered, c.tempC,
                  c.rh, co2BandText(c.band));
  } else {
    Serial.printf("CO2    : %s\n", cs.fault ? "sensor fault" : "waiting for the first reading");
  }
  if (imuOk) {
    Serial.printf("IMU    : %s | tilt change %.1f deg | DWT %.3f g (thr %.3f) | %lu Hz\n",
                  m.freeFall ? "FREE FALL" : (m.rotating ? "ROTATING" : (m.vibration ? "VIBRATION" : "STATIC")),
                  m.tiltChange, is.hfPeak, m.tapThreshold, (unsigned long)is.sampleRate);
  } else {
    Serial.printf("IMU    : %s\n", is.state == SENSOR_FAULT ? "sensor fault" : "initialising");
  }
  Serial.printf("SAFETY : structural shift %s | secondary collapse %s | ambient vibration %s\n",
                boolText(imuOk && m.shiftFlag), boolText(imuOk && m.collapseFlag), boolText(imuOk && m.vibration));

  // Location
  LocSnapshot ls;
  readLocSnapshot(ls);
  uint8_t fresh = 0;
  for (uint8_t i = 0; i < ls.anchorCount; i++) fresh += ls.anchors[i].fresh ? 1 : 0;
  switch (ls.state) {
    case LOC_OFF:
      Serial.println("LOCATION: off (LOC_ENABLED = false)");
      break;
    case LOC_WIFI_FAIL:
      Serial.println("LOCATION: Wi-Fi did not start - localization off");
      break;
    case LOC_NO_ANCHORS:
      Serial.printf("LOCATION: no anchors found on channel %u yet (looking every %.0f s)\n", (unsigned)g_locChannel,
                    LOC_RESCAN_MS / 1000.0f);
      break;
    case LOC_SEARCHING:
      if (ls.moving) Serial.println("LOCATION: tag being moved - new position once it is placed");
      else Serial.printf("LOCATION: %u anchors found, %u answering - 3 are needed for a position\n",
                         (unsigned)ls.anchorCount, (unsigned)fresh);
      break;
    default:
      Serial.printf("LOCATION: x %.2f m, y %.2f m (+/- %.1f m, %u anchors%s)", ls.x, ls.y, ls.err, (unsigned)ls.used,
                    ls.poorGeometry ? ", poor anchor geometry" : "");
      if (radarOk && r.presence) Serial.printf(" | person within %.2f m of the tag", r.trackDistM);
      Serial.println();
      break;
  }
  if (g_locDetail) {
    for (uint8_t i = 0; i < ls.anchorCount; i++) {
      const AnchorView &a = ls.anchors[i];
      Serial.printf("  A%u at (%.2f, %.2f) h %.2f m : ", (unsigned)a.id, a.x, a.y, a.z);
      if (a.fresh) Serial.printf("%.2f m", a.rangeM);
      else Serial.printf("no range (%s)", ftmStatusText(a.lastStatus));
      Serial.printf(" | %d dBm | ok %lu, failed %lu", (int)a.rssi, (unsigned long)a.ok, (unsigned long)a.failed);
      if (a.calN >= 2 && a.calA != 1.0f) Serial.printf(" | cal x%.3f %+.2f m", a.calA, a.calB);
      else if (a.calN >= 1) Serial.printf(" | cal %+.2f m", a.calB);
      else if (a.calB != 0.0f) Serial.printf(" | cal %+.2f m (old)", a.calB);
      else Serial.print(" | NOT CALIBRATED");
      Serial.println(a.outlier ? " | LEFT OUT (blocked path)" : (a.used ? " | used" : ""));
    }
    Serial.printf("  radio packets sent %lu, failed %lu | scans %lu | channel %u | tag antenna %.2f m high\n",
                  (unsigned long)ls.radioSent, (unsigned long)ls.radioFailed, (unsigned long)ls.scans,
                  (unsigned)g_locChannel, (float)g_tagHeightM);
  }

  if (g_gateView && radarOk && r.engineering) {
    Serial.print("GATES  : gate  ");
    for (uint8_t g = 0; g <= RADAR_MAX_GATE && g < RADAR_GATES; g++) Serial.printf("%6u", (unsigned)g);
    Serial.print("\n         move  ");
    for (uint8_t g = 0; g <= RADAR_MAX_GATE && g < RADAR_GATES; g++) {
      Serial.printf("%3u/%-2u", (unsigned)r.gateMoving[g], (unsigned)rs.health.movingSens[g]);
    }
    Serial.print("\n         still ");
    for (uint8_t g = 0; g <= RADAR_MAX_GATE && g < RADAR_GATES; g++) {
      Serial.printf("%3u/%-2u", (unsigned)r.gateStill[g], (unsigned)rs.health.stillSens[g]);
    }
    Serial.println("   (energy / radar threshold)");
  }

  Serial.printf("{\"node\":\"%s\",\"report\":%lu,\"uptime_s\":%lu,\"state\":\"%s\",\"lpi\":%u,\"alert\":%s,"
                "\"lpi_presence\":%u,\"lpi_breathing\":%u,\"lpi_co2\":%u,\"lpi_imu\":%u,"
                "\"radar_ok\":%s,\"radar_presence\":%s,\"radar_target\":\"%s\",\"radar_dist_m\":%.2f,"
                "\"breathing\":%s,\"breath_bpm\":%.1f,\"radar_move_energy\":%u,\"radar_still_energy\":%u,"
                "\"co2_ok\":%s,\"co2_ppm\":%u,\"co2_filtered_ppm\":%.1f,\"co2_rate_ppm_min\":%.2f,\"co2_rise\":%s,"
                "\"temp_c\":%.1f,\"rh_pct\":%.1f,\"co2_band\":\"%s\",\"imu_ok\":%s,\"imu_movement\":%s,"
                "\"vibration\":%s,\"structural_shift\":%s,\"collapse\":%s,\"loc\":\"%s\",\"x_m\":%.2f,"
                "\"y_m\":%.2f,\"loc_err_m\":%.2f,\"loc_anchors\":%u}\n",
                TAG_NODE_ID, (unsigned long)g_reportNo, (unsigned long)up, tagStateText(fs.state), (unsigned)fs.lpi,
                jsonBool(fs.alert), (unsigned)fs.presencePts, (unsigned)fs.breathingPts, (unsigned)fs.co2Pts,
                (unsigned)fs.imuPts, jsonBool(radarOk), jsonBool(r.presence),
                r.presence ? presenceText(r) : radarTargetText(r.target),
                r.presence || r.tracking ? r.trackDistM : 0.0f, jsonBool(r.breathing), r.breathing ? r.breathBpm : 0.0f,
                (unsigned)r.movingEnergy, (unsigned)r.stillEnergy, jsonBool(co2Ok), (unsigned)c.ppm, c.filtered,
                c.rate, jsonBool(co2Ok && c.accumulation), c.tempC, c.rh, co2BandText(c.band), jsonBool(imuOk),
                jsonBool(imuOk && m.movementFlag), jsonBool(imuOk && m.vibration), jsonBool(imuOk && m.shiftFlag),
                jsonBool(imuOk && m.collapseFlag), locStateText(ls.state), ls.fix ? ls.x : 0.0f, ls.fix ? ls.y : 0.0f,
                ls.fix ? ls.err : 0.0f, (unsigned)(ls.fix ? ls.used : 0));
}

// ================= VALIDATION TESTS =================
static TestCounters currentCounters() {
  ImuSnapshot is;
  Co2Snapshot cs;
  RadarSnapshot rs;
  FusionStatus fs;
  readImuSnapshot(is);
  readCo2Snapshot(cs);
  readRadarSnapshot(rs);
  readFusionSnapshot(fs);
  const ImuStatus &m = is.status;
  TestCounters c;
  c.taps = m.taps;
  c.patterns = m.patterns;
  c.withdrawn = m.patternsWithdrawn;
  c.body = m.bodyMovements;
  c.vibration = m.vibrationEvents;
  c.shifts = m.shifts;
  c.collapses = m.collapses;
  c.imuFaults = is.faults;
  c.imuRecoveries = is.recoveries;
  c.presences = rs.status.presences;
  c.breathings = rs.status.breathings;
  c.radarRejections = rs.status.rejections;
  c.radarFaults = rs.health.faults;
  c.radarRecoveries = rs.health.recoveries;
  c.co2Rises = cs.status.accumulations;
  c.co2Rejections = cs.status.rejections;
  c.co2Jumps = cs.status.puffs;
  c.co2Faults = cs.faults;
  c.co2Recoveries = cs.recoveries;
  c.alerts = fs.alerts;
  c.placements = fs.placements;
  return c;
}

static TestCounters counterDelta(const TestCounters &a, const TestCounters &b) {
  TestCounters d;
  d.taps = a.taps - b.taps;
  d.patterns = a.patterns - b.patterns;
  d.withdrawn = a.withdrawn - b.withdrawn;
  d.body = a.body - b.body;
  d.vibration = a.vibration - b.vibration;
  d.shifts = a.shifts - b.shifts;
  d.collapses = a.collapses - b.collapses;
  d.imuFaults = a.imuFaults - b.imuFaults;
  d.imuRecoveries = a.imuRecoveries - b.imuRecoveries;
  d.presences = a.presences - b.presences;
  d.breathings = a.breathings - b.breathings;
  d.radarRejections = a.radarRejections - b.radarRejections;
  d.radarFaults = a.radarFaults - b.radarFaults;
  d.radarRecoveries = a.radarRecoveries - b.radarRecoveries;
  d.co2Rises = a.co2Rises - b.co2Rises;
  d.co2Rejections = a.co2Rejections - b.co2Rejections;
  d.co2Jumps = a.co2Jumps - b.co2Jumps;
  d.co2Faults = a.co2Faults - b.co2Faults;
  d.co2Recoveries = a.co2Recoveries - b.co2Recoveries;
  d.alerts = a.alerts - b.alerts;
  d.placements = a.placements - b.placements;
  return d;
}

static const char *resultText(uint8_t r) {
  return r == 1 ? "PASS" : (r == 2 ? "FAIL" : (r == 3 ? "INVALID" : "NOT RUN"));
}

// T13: share of updates with a fix, the mean position, the radius around it
// that holds 95 % of the fixes, and the error when the true spot was given.
static void locTestStats(LocStats &s) {
  s.fixPct = g_test.locUpdates ? 100.0f * (float)g_test.locFixes / (float)g_test.locUpdates : 0.0f;
  s.meanX = s.meanY = s.spread95 = s.error = 0.0f;
  const uint16_t n = g_test.locSamples;
  if (n == 0) return;
  for (uint16_t i = 0; i < n; i++) {
    s.meanX += g_test.locX[i];
    s.meanY += g_test.locY[i];
  }
  s.meanX /= n;
  s.meanY /= n;
  static float d[LOC_TEST_SAMPLES];
  for (uint16_t i = 0; i < n; i++) d[i] = hypotf(g_test.locX[i] - s.meanX, g_test.locY[i] - s.meanY);
  for (uint16_t i = 1; i < n; i++) {
    const float key = d[i];
    int j = (int)i - 1;
    while (j >= 0 && d[j] > key) {
      d[j + 1] = d[j];
      j--;
    }
    d[j + 1] = key;
  }
  s.spread95 = d[(uint16_t)lroundf(0.95f * (float)(n - 1))];
  if (g_test.truthGiven) s.error = hypotf(s.meanX - g_test.truthX, s.meanY - g_test.truthY);
}

// 1 = pass, 2 = fail, 3 = invalid: the sensors (or the action) did not allow a
// judgement, *why says what to fix.
static uint8_t evaluateScenario(uint8_t scenario, const TestCounters &d, uint32_t patterns, bool imuOk, bool radarOk,
                                bool co2Ok, bool co2Running, bool armedNow, bool co2AccNow, uint8_t lpiNow,
                                const char **why) {
  const ScenarioDef &sc = SCENARIOS[scenario];
  *why = "";
  if (!imuOk) {
    *why = "the IMU stopped during the test";
    return 3;
  }
  if (g_test.sensorLost || ((sc.needs & NEED_RADAR) && !radarOk && scenario != SC_RADAR_FAULT) ||
      ((sc.needs & NEED_CO2) && !co2Ok)) {
    *why = "a sensor this test needs stopped responding during the test";
    return 3;
  }
  bool pass = false;
  switch (scenario) {
    case SC_BASELINE:
      pass = d.presences == 0 && !g_test.presenceSeen && d.co2Rises == 0 && !g_test.accumulationSeen && !co2AccNow &&
             patterns == 0 && d.body == 0 && d.alerts == 0 && g_test.maxLpi < LPI_ALERT_THRESHOLD && lpiNow == 0;
      break;
    case SC_PLACEMENT:
      pass = d.placements >= 1 && g_test.holdOffs >= 1 && armedNow && d.alerts == 0;
      break;
    case SC_PASSER_BY:
      pass = d.presences == 0 && !g_test.presenceSeen && g_test.passerBy >= 1 && d.alerts == 0;
      break;
    case SC_STILL_PERSON:
      pass = d.presences >= 1 || g_test.presenceSeen;
      break;
    case SC_CO2_VOID:
      pass = g_test.co2PtsSeen;
      break;
    case SC_BREATH_PUFF:
      if (d.co2Jumps == 0 && d.co2Rejections == 0 && g_test.maxRate < CO2_RATE_THRESHOLD) {
        *why = "no breath puff reached the CO2 sensor - exhale onto it from 2-5 cm";
        return 3;
      }
      pass = d.co2Rises == 0 && !g_test.co2PtsSeen && d.alerts == 0;
      break;
    case SC_TAPPING:
      pass = patterns >= 1;
      break;
    case SC_FAST_KNOCKING:
      pass = patterns >= 1 && d.vibration == 0;
      break;
    case SC_VIBRATION:
      pass = d.vibration >= 1 && patterns == 0 && d.alerts == 0;
      break;
    case SC_FULL_VICTIM:
      pass = d.alerts >= 1 || g_test.alertSeen;
      break;
    case SC_SAFETY:
      pass = (d.shifts + d.collapses) >= 1 && d.alerts == 0;
      break;
    case SC_RADAR_FAULT:
      pass = d.radarFaults >= 1 && d.radarRecoveries >= 1 && (co2Running || !g_test.co2RunningAtGo);
      break;
    case SC_LOCATION: {
      LocStats s;
      locTestStats(s);
      if (g_test.locUpdates < 5) {
        *why = "fewer than 5 position updates - check that 3 or more anchors answer (type 'l')";
        return 3;
      }
      pass = s.fixPct >= 80.0f && s.spread95 <= 1.0f && (!g_test.truthGiven || s.error <= 1.5f);
      break;
    }
    default:
      break;
  }
  return pass ? 1 : 2;
}

static void printHelp() {
  printDivider('=');
  Serial.println(" VICTIM TAG - VALIDATION TEST MENU (type the number or letter and press Enter)");
  printDivider('-');
  for (uint8_t i = 0; i < SCENARIO_COUNT; i++) {
    Serial.printf(" %2u : %s (%lu s)\n", (unsigned)(i + 1), SCENARIOS[i].title,
                  (unsigned long)(SCENARIOS[i].durationMs / 1000UL));
  }
  Serial.println(" 13 x y : test 13 at a tape-measured spot (x, y in m): also checks the position error");
  Serial.println("  s : Validation summary");
  Serial.println("  a : Arm now (skip the rescuer hold-off - bench tests only)");
  Serial.println("  g : Show / hide the radar gate energies in each report");
  Serial.println("  l : Show / hide each anchor's range in each report");
  Serial.println("  k <n> <m> : Calibrate anchor n: tag still, in clear view, <m> metres from it (tape-measured);");
  Serial.println("              repeat at 2-3 distances (e.g. 1.5, 3, 5 m) for the best fit");
  Serial.println("  k list : Show each anchor's calibration");
  Serial.println("  k clear [n] : Clear the calibration of anchor n, or of all anchors");
  Serial.println("  th <m> : Tag antenna height above the floor (saved), e.g. 'th 0.8' on a table");
  Serial.println("  ch <n> : Wi-Fi channel of the anchors (saved; the tag restarts)");
  Serial.println("  c : Recalibrate the IMU (keep the tag still)");
  Serial.println("  r : Re-configure the radar");
  Serial.println("  x : Abort the running test");
  Serial.println("  h : Show this menu");
  printDivider('=');
}

static void printSummary() {
  uint8_t passed = 0, invalid = 0;
  printDivider('=');
  Serial.printf(" VALIDATION SUMMARY - %s (radar + CO2 + IMU + Fusion Core + Wi-Fi FTM v1.3)\n", TAG_NODE_ID);
  printDivider('-');
  for (uint8_t i = 0; i < SCENARIO_COUNT; i++) {
    if (g_results[i] == 1) passed++;
    if (g_results[i] == 3) invalid++;
    Serial.printf(" T%-2u %-46s : %s\n", (unsigned)(i + 1), SCENARIOS[i].title, resultText(g_results[i]));
  }
  printDivider('-');
  Serial.printf(" Passed %u / %u", (unsigned)passed, (unsigned)SCENARIO_COUNT);
  if (invalid) Serial.printf(" (%u invalid - repeat them with the sensors ready)", (unsigned)invalid);
  Serial.println();
  printDivider('=');
}

static void startTest(uint8_t index, bool truthGiven, float truthX, float truthY) {
  if (g_test.phase != TEST_IDLE) {
    Serial.println("[TEST] A test is already running. Type 'x' to abort it.");
    return;
  }
  ImuSnapshot is;
  Co2Snapshot cs;
  RadarSnapshot rs;
  FusionStatus fs;
  readImuSnapshot(is);
  readCo2Snapshot(cs);
  readRadarSnapshot(rs);
  readFusionSnapshot(fs);
  const ScenarioDef &sc = SCENARIOS[index];
  const ImuStatus &m = is.status;
  if (is.state != SENSOR_RUNNING) {
    Serial.println("[TEST] IMU not ready - wait until the IMU line of the report shows STATIC.");
    return;
  }
  if ((sc.needs & NEED_RADAR) && !rs.health.responding) {
    Serial.printf("[TEST] Radar not responding - test %u needs it (check the wiring; wait for '[INIT] Radar configured').\n",
                  (unsigned)(index + 1));
    return;
  }
  if ((sc.needs & NEED_CO2) && !(cs.running && cs.status.ready)) {
    Serial.printf("[TEST] CO2 sensor not ready (%s) - test %u needs it.\n",
                  cs.running ? "warming up" : (cs.fault ? "sensor fault" : "starting"), (unsigned)(index + 1));
    return;
  }
  if (sc.needs & NEED_LOC) {
    LocSnapshot ls;
    readLocSnapshot(ls);
    uint8_t fresh = 0;
    for (uint8_t i = 0; i < ls.anchorCount; i++) fresh += ls.anchors[i].fresh ? 1 : 0;
    if (ls.state == LOC_OFF || ls.state == LOC_WIFI_FAIL) {
      Serial.printf("[TEST] Localization is %s - test %u needs it.\n",
                    ls.state == LOC_OFF ? "off (LOC_ENABLED = false)" : "not running (Wi-Fi did not start)",
                    (unsigned)(index + 1));
      return;
    }
    if (fresh < 3) {
      Serial.printf("[TEST] %u anchors answering - test %u needs 3 or more (type 'l' to see each anchor).\n",
                    (unsigned)fresh, (unsigned)(index + 1));
      return;
    }
  }
  if (sc.needsArmed && fs.state != TAG_ARMED) {
    if (fs.state == TAG_HOLD_OFF || fs.state == TAG_SETTLING) {
      Serial.printf("[TEST] Tag not armed yet (%s, %lu s left) - wait, or type 'a' to arm now.\n",
                    tagStateText(fs.state), (unsigned long)((fs.stateRemainingMs + 999UL) / 1000UL));
    } else if (fs.state == TAG_PLACING) {
      Serial.println("[TEST] Tag is being handled - put it down and keep it still, then wait for the hold-off "
                     "(or type 'a').");
    } else {
      Serial.println("[TEST] Tag starting - wait until the IMU has calibrated.");
    }
    return;
  }
  if (index != SC_PLACEMENT && (m.rotating || m.freeFall || m.tapSequence > 0 || m.bodyEpisodeActive)) {
    Serial.println("[TEST] Tag not settled yet - wait until the IMU line shows STATIC.");
    return;
  }
  if ((index == SC_TAPPING || index == SC_FAST_KNOCKING || index == SC_VIBRATION || index == SC_BASELINE) &&
      m.movementFlag) {
    Serial.println("[TEST] IMU movement flag from an earlier event is still held (up to 15 s) - start when "
                   "'IMU movement' shows none.");
    return;
  }
  if ((index == SC_BASELINE || index == SC_PASSER_BY) && (rs.status.presence || rs.status.tracking)) {
    if (rs.status.presence && rs.status.presenceHeld) {
      Serial.printf("[TEST] Radar presence still held (kept up to %.0f s after the last return, %.0f s so far) - "
                    "keep the area clear and wait.\n", RADAR_HOLD_MS / 1000.0f, rs.status.heldSeconds);
    } else {
      Serial.printf("[TEST] Radar sees a target within %.1f m - clear the area first.\n", RADAR_RANGE_CM / 100.0f);
    }
    return;
  }
  if ((index == SC_BASELINE || index == SC_BREATH_PUFF) && cs.status.accumulation) {
    Serial.println("[TEST] CO2 accumulation from an earlier test is still active - air the area and wait until "
                   "'CO2 rise' shows stable.");
    return;
  }
  if (fs.alert && index != SC_FULL_VICTIM && index != SC_STILL_PERSON && index != SC_CO2_VOID && index != SC_LOCATION) {
    Serial.println("[TEST] A victim alert is still active - wait until it clears.");
    return;
  }
  g_test.phaseStartMs = millis();                 // before the header is printed
  g_test.countdownShown = 0;
  printDivider('=');
  Serial.printf(" VALIDATION TEST %u of %u - %s\n", (unsigned)(index + 1), (unsigned)SCENARIO_COUNT, sc.title);
  printDivider('-');
  Serial.printf(" Action   : %s\n", sc.action);
  Serial.printf(" Expected : %s\n", sc.expected);
  Serial.printf(" Duration : %lu s (after a %lu s countdown)\n", (unsigned long)(sc.durationMs / 1000UL),
                (unsigned long)TEST_COUNTDOWN_S);
  if (truthGiven) Serial.printf(" True spot: x %.2f m, y %.2f m (tape-measured) - the error is checked too\n", truthX, truthY);
  printDivider('=');
  g_test.truthGiven = truthGiven;
  g_test.truthX = truthX;
  g_test.truthY = truthY;
  g_test.phase = TEST_COUNTDOWN;
  g_test.scenario = index;
  g_test.windowClosed = false;
}

static void finishTest() {
  ImuSnapshot is;
  Co2Snapshot cs;
  RadarSnapshot rs;
  FusionStatus fs;
  readImuSnapshot(is);
  readCo2Snapshot(cs);
  readRadarSnapshot(rs);
  readFusionSnapshot(fs);
  const TestCounters d = counterDelta(currentCounters(), g_test.start);
  const uint32_t patterns = d.patterns > d.withdrawn ? d.patterns - d.withdrawn : 0;
  const uint8_t index = g_test.scenario;
  const char *why = "";
  const uint8_t result = evaluateScenario(index, d, patterns, is.state == SENSOR_RUNNING, rs.health.responding,
                                          cs.running && cs.status.ready, cs.running, fs.state == TAG_ARMED,
                                          cs.status.accumulation, fs.lpi, &why);
  g_results[index] = result;

  printDivider('=');
  Serial.printf(" TEST %u RESULT : %s - %s\n", (unsigned)(index + 1), resultText(result), SCENARIOS[index].title);
  if (result == 3) Serial.printf(" Not judged          : %s - repeat the test\n", why);
  printDivider('-');
  Serial.printf(" Expected            : %s\n", SCENARIOS[index].expected);
  Serial.printf(" Highest LPI         : %u / 100 | victim alerts %lu%s\n", (unsigned)g_test.maxLpi, (unsigned long)d.alerts,
                g_test.alertAtGo ? " (alert already active at GO)" : (g_test.alertSeen ? " (alert active)" : ""));
  Serial.printf(" Radar presence      : %lu confirmed", (unsigned long)d.presences);
  if (g_test.presenceAtGo) Serial.print(" + held from before GO");
  if (g_test.presenceDist > 0.0f) Serial.printf(" (at %.2f m)", g_test.presenceDist);
  Serial.printf(" | rejected %lu (passer-by %lu)\n", (unsigned long)d.radarRejections, (unsigned long)g_test.passerBy);
  Serial.printf(" Breathing rhythm    : ");
  if (g_test.breathingSeen || g_test.bestBpm > 0.0f) {
    Serial.printf("found, %.1f breaths/min%s\n", g_test.bestBpm,
                  g_test.breathingAtGo && d.breathings == 0 ? " (found before GO)" : "");
  } else {
    Serial.println("not found");
  }
  Serial.printf(" CO2 accumulation    : %lu%s | LPI points given %s | rejected %lu (puffs %lu, passer-by %lu) | "
                "jumps %lu | max rate %+.1f ppm/min\n",
                (unsigned long)d.co2Rises, g_test.accumulationSeen && d.co2Rises == 0 ? " (active from before GO)" : "",
                g_test.co2PtsSeen ? "yes" : "no", (unsigned long)d.co2Rejections, (unsigned long)g_test.puffs,
                (unsigned long)g_test.co2Ignored, (unsigned long)d.co2Jumps, g_test.maxRate);
  Serial.printf(" IMU                 : knocks %lu | tap patterns %lu | body movements %lu | vibration %lu\n",
                (unsigned long)d.taps, (unsigned long)patterns, (unsigned long)d.body, (unsigned long)d.vibration);
  Serial.printf(" Safety              : shifts %lu (largest %.1f deg) | collapses %lu", (unsigned long)d.shifts,
                g_test.maxShiftDeg, (unsigned long)d.collapses);
  if (d.collapses > 0) Serial.printf(" (free fall %.0f ms, impact %.2f g)", g_test.fallMs, g_test.impactG);
  Serial.println();
  Serial.printf(" Tag state           : handled %lu | hold-offs %lu | settlings %lu | armed %lu | now %s\n",
                (unsigned long)d.placements, (unsigned long)g_test.holdOffs, (unsigned long)g_test.settlings,
                (unsigned long)g_test.armed, tagStateText(fs.state));
  Serial.printf(" Sensor faults       : radar %lu (recovered %lu) | CO2 %lu (recovered %lu) | IMU %lu (recovered %lu)\n",
                (unsigned long)d.radarFaults, (unsigned long)d.radarRecoveries, (unsigned long)d.co2Faults,
                (unsigned long)d.co2Recoveries, (unsigned long)d.imuFaults, (unsigned long)d.imuRecoveries);
  LocStats loc;
  locTestStats(loc);
  if (index == SC_LOCATION) {
    Serial.printf(" Position            : %lu updates, fix in %.0f %% (up to %u anchors) | mean x %.2f m, y %.2f m | "
                  "95 %% within %.2f m\n", (unsigned long)g_test.locUpdates, loc.fixPct, (unsigned)g_test.locMaxUsed,
                  loc.meanX, loc.meanY, loc.spread95);
    if (g_test.truthGiven) {
      Serial.printf(" Position error      : %.2f m from the measured spot (%.2f, %.2f)\n", loc.error, g_test.truthX,
                    g_test.truthY);
    }
  }
  printDivider('=');
  Serial.printf("{\"test\":%u,\"scenario\":\"%s\",\"result\":\"%s\",\"max_lpi\":%u,\"alerts\":%lu,\"alert_seen\":%s,"
                "\"radar_presences\":%lu,\"presence_seen\":%s,\"radar_rejections\":%lu,\"passer_by\":%lu,"
                "\"breathing_bpm\":%.1f,\"co2_rises\":%lu,\"co2_points\":%s,\"co2_rejections\":%lu,\"co2_puffs\":%lu,"
                "\"co2_jumps\":%lu,\"co2_max_rate\":%.1f,\"knocks\":%lu,\"tap_patterns\":%lu,\"body_movements\":%lu,"
                "\"vibration_events\":%lu,\"shifts\":%lu,\"collapses\":%lu,\"placements\":%lu,\"armed\":%lu,"
                "\"radar_faults\":%lu,\"radar_recoveries\":%lu,\"co2_faults\":%lu,\"imu_faults\":%lu",
                (unsigned)(index + 1), SCENARIOS[index].key, resultText(result), (unsigned)g_test.maxLpi,
                (unsigned long)d.alerts, jsonBool(g_test.alertSeen), (unsigned long)d.presences,
                jsonBool(g_test.presenceSeen), (unsigned long)d.radarRejections, (unsigned long)g_test.passerBy,
                g_test.bestBpm, (unsigned long)d.co2Rises, jsonBool(g_test.co2PtsSeen), (unsigned long)d.co2Rejections,
                (unsigned long)g_test.puffs, (unsigned long)d.co2Jumps, g_test.maxRate, (unsigned long)d.taps,
                (unsigned long)patterns, (unsigned long)d.body, (unsigned long)d.vibration, (unsigned long)d.shifts,
                (unsigned long)d.collapses, (unsigned long)d.placements, (unsigned long)g_test.armed,
                (unsigned long)d.radarFaults, (unsigned long)d.radarRecoveries, (unsigned long)d.co2Faults,
                (unsigned long)d.imuFaults);
  if (index == SC_LOCATION) {
    Serial.printf(",\"loc_updates\":%lu,\"loc_fix_pct\":%.0f,\"loc_x\":%.2f,\"loc_y\":%.2f,\"loc_spread95\":%.2f",
                  (unsigned long)g_test.locUpdates, loc.fixPct, loc.meanX, loc.meanY, loc.spread95);
    if (g_test.truthGiven) Serial.printf(",\"loc_error\":%.2f", loc.error);
  }
  Serial.println("}");
  g_test.phase = TEST_IDLE;
}

// Evidence visible in the snapshots during the window - including evidence
// that started before GO (an alert or presence already held).
static void sampleTestState(bool atGo) {
  Co2Snapshot cs;
  RadarSnapshot rs;
  FusionStatus fs;
  readCo2Snapshot(cs);
  readRadarSnapshot(rs);
  readFusionSnapshot(fs);
  const uint8_t needs = SCENARIOS[g_test.scenario].needs;
  if (atGo) {
    g_test.alertAtGo = fs.alert;
    g_test.co2RunningAtGo = cs.running;
    g_test.presenceAtGo = rs.status.presence;
    g_test.breathingAtGo = rs.status.breathing;
  }
  if (fs.lpi > g_test.maxLpi) g_test.maxLpi = fs.lpi;
  if (fs.alert) g_test.alertSeen = true;
  if (fs.co2Pts > 0) g_test.co2PtsSeen = true;
  if (cs.status.accumulation) g_test.accumulationSeen = true;
  if (cs.status.rateValid && cs.status.rate > g_test.maxRate) g_test.maxRate = cs.status.rate;
  if (rs.status.presence) {
    g_test.presenceSeen = true;
    g_test.presenceDist = rs.status.trackDistM;
  }
  if (rs.status.breathing) {
    g_test.breathingSeen = true;
    g_test.bestBpm = rs.status.breathBpm;
  }
  if ((needs & NEED_RADAR) && !rs.health.responding && g_test.scenario != SC_RADAR_FAULT) g_test.sensorLost = true;
  if ((needs & NEED_CO2) && !(cs.running && cs.status.ready)) g_test.sensorLost = true;
  // T13: every new position update in the window, and the fixes among them
  if (g_test.scenario == SC_LOCATION) {
    LocSnapshot ls;
    readLocSnapshot(ls);
    if (atGo) {
      g_test.lastSolveSeq = ls.solveSeq;
    } else if (ls.solveSeq != g_test.lastSolveSeq && !g_test.windowClosed) {
      g_test.lastSolveSeq = ls.solveSeq;
      g_test.locUpdates++;
      if (ls.fix && ls.used >= 3) {
        g_test.locFixes++;
        if (ls.used > g_test.locMaxUsed) g_test.locMaxUsed = ls.used;
        if (g_test.locSamples < LOC_TEST_SAMPLES) {
          g_test.locX[g_test.locSamples] = ls.x;
          g_test.locY[g_test.locSamples] = ls.y;
          g_test.locSamples++;
        }
      }
    }
  }
}

static void updateTest() {
  const uint32_t now = millis();
  if (g_test.phase == TEST_COUNTDOWN) {
    const uint32_t elapsed = Elapsed::ms(now, g_test.phaseStartMs) / 1000UL;
    if (elapsed >= TEST_COUNTDOWN_S) {
      g_test.start = currentCounters();
      g_test.maxLpi = 0;
      g_test.armed = g_test.holdOffs = g_test.settlings = g_test.passerBy = g_test.puffs = g_test.co2Ignored = 0;
      g_test.maxShiftDeg = g_test.fallMs = g_test.impactG = g_test.maxRate = 0.0f;
      g_test.bestBpm = g_test.presenceDist = 0.0f;
      g_test.alertSeen = g_test.co2PtsSeen = g_test.accumulationSeen = false;
      g_test.presenceSeen = g_test.breathingSeen = g_test.sensorLost = false;
      g_test.locUpdates = g_test.locFixes = 0;
      g_test.locMaxUsed = 0;
      g_test.locSamples = 0;
      g_test.phase = TEST_RUNNING;
      g_test.phaseStartMs = now;
      sampleTestState(true);
      Serial.printf("[TEST] GO - perform the action now (%lu s window)\n",
                    (unsigned long)(SCENARIOS[g_test.scenario].durationMs / 1000UL));
    } else if (elapsed + 1 > g_test.countdownShown) {
      g_test.countdownShown = elapsed + 1;
      Serial.printf("[TEST] Starting in %lu...\n", (unsigned long)(TEST_COUNTDOWN_S - elapsed));
    }
  } else if (g_test.phase == TEST_RUNNING) {
    sampleTestState(false);
    const uint32_t elapsed = Elapsed::ms(now, g_test.phaseStartMs);
    const uint32_t duration = SCENARIOS[g_test.scenario].durationMs;
    if (!g_test.windowClosed && elapsed >= duration) {
      g_test.windowClosed = true;
      Serial.println("[TEST] Action window closed - finalising result...");
    }
    if (elapsed >= duration + TEST_FINALISE_MS) finishTest();
  }
}

static void recordImuTestEvent(const ImuEvent &ev) {
  if (g_test.phase != TEST_RUNNING) return;
  if (ev.type == IMU_EV_STRUCTURAL_SHIFT && ev.value1 > g_test.maxShiftDeg) g_test.maxShiftDeg = ev.value1;
  if (ev.type == IMU_EV_COLLAPSE) {
    g_test.fallMs = ev.value1;
    g_test.impactG = ev.value2;
  }
}

static void recordTagTestEvent(const TagEvent &ev) {
  if (g_test.phase != TEST_RUNNING) return;
  switch (ev.type) {
    case TEV_PRESENCE_ON:
      g_test.presenceDist = ev.value1;
      break;
    case TEV_PRESENCE_REJECTED:
      if (ev.reason == TR_WALKING || ev.reason == TR_TRANSIENT || ev.reason == TR_INTERMITTENT) g_test.passerBy++;
      break;
    case TEV_BREATHING_ON:
      g_test.bestBpm = ev.value1;
      break;
    case TEV_CO2_REJECTED:
      if (ev.reason == TR_PUFF) g_test.puffs++;
      break;
    case TEV_FUSION_IGNORED:
      if (ev.reason == TR_PASSERBY) g_test.co2Ignored++;
      break;
    case TEV_TAG_STATE:
      if (ev.count == TAG_ARMED) g_test.armed++;
      if (ev.count == TAG_HOLD_OFF) g_test.holdOffs++;
      if (ev.count == TAG_SETTLING) g_test.settlings++;
      break;
    default:
      break;
  }
}

// ================= LOCALIZATION SETTINGS ('k list', 'th', 'ch') =================
static void printCalList() {
  printDivider('-');
  Serial.println(" ANCHOR CALIBRATION (measured = a x true + b)");
  uint8_t shown = 0;
  for (uint8_t id = 1; id <= LOC_MAX_ANCHOR_ID; id++) {
    AnchorCal c;
    calRead(id, c);
    if (c.n == 0 && !c.legacy) continue;
    shown++;
    if (c.legacy) {
      Serial.printf("  A%u: old offset %+.2f m from v1.1 - recalibrate with 'k %u <m>' at 2-3 distances\n",
                    (unsigned)id, c.b, (unsigned)id);
      continue;
    }
    Serial.printf("  A%u: %u point(s) at", (unsigned)id, (unsigned)c.n);
    for (uint8_t i = 0; i < c.n; i++) Serial.printf(" %.2f", c.truth[i]);
    Serial.print(" m ->");
    if (c.n >= 2 && !c.slopeDropped && c.a != 1.0f) Serial.printf(" a %.3f,", c.a);
    Serial.printf(" b %+.2f m, fit error %.2f m%s\n", c.b, c.rms, c.slopeDropped ? " (slope dropped)" : "");
  }
  if (!shown) Serial.println("  No anchor is calibrated yet: tag 3.00 m from an anchor, in clear view, then 'k <n> 3.00'");
  Serial.printf("  Channel %u | tag antenna height %.2f m\n", (unsigned)g_locChannel, (float)g_tagHeightM);
  printDivider('-');
}

static void saveLocSetting(const char *key, float value) {
  Preferences prefs;
  prefs.begin("vtag-loc", false);
  prefs.putFloat(key, value);
  prefs.end();
}

// Channel and tag height saved with 'ch' / 'th' (else the USER CONFIGURATION defaults).
static void loadLocSettings() {
  Preferences prefs;
  prefs.begin("vtag-loc", true);
  const float ch = prefs.getFloat("ch", (float)LOC_CHANNEL);
  const float th = prefs.getFloat("th", LOC_TAG_HEIGHT_M);
  prefs.end();
  g_locChannel = (ch >= 1.0f && ch <= 13.0f) ? (uint8_t)lroundf(ch) : LOC_CHANNEL;
  g_tagHeightM = (th >= 0.0f && th <= 3.0f) ? th : LOC_TAG_HEIGHT_M;
}

// ================= SERIAL COMMANDS (line based; also works without a line ending) =================
static void runCommand(const char *cmd) {
  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;
  if (cmd[0] >= '0' && cmd[0] <= '9') {
    int n = 0;
    float tx = 0.0f, ty = 0.0f;
    const int got = sscanf(cmd, "%d %f %f", &n, &tx, &ty);
    if (n >= 1 && n <= SCENARIO_COUNT) startTest((uint8_t)(n - 1), got == 3 && n - 1 == SC_LOCATION, tx, ty);
    else Serial.printf("[CMD] Test number must be 1-%u\n", (unsigned)SCENARIO_COUNT);
    return;
  }
  // two-letter settings first: 'ch' is not the IMU's 'c', 'th' has no one-letter twin
  if ((cmd[0] == 'c' || cmd[0] == 'C') && (cmd[1] == 'h' || cmd[1] == 'H')) {
    int ch = 0;
    if (sscanf(cmd + 2, "%d", &ch) != 1) {
      Serial.printf("[CMD] Wi-Fi channel is %u. Change it with 'ch <1-13>' (set the same 'ch' on every anchor)\n",
                    (unsigned)g_locChannel);
    } else if (ch < 1 || ch > 13) {
      Serial.println("[CMD] Channel must be 1-13");
    } else {
      saveLocSetting("ch", (float)ch);
      Serial.printf("[CMD] Channel %d saved - restarting. Type 'ch %d' on every anchor too.\n", ch, ch);
      delay(300);
      ESP.restart();
    }
    return;
  }
  if ((cmd[0] == 't' || cmd[0] == 'T') && (cmd[1] == 'h' || cmd[1] == 'H')) {
    float h = 0.0f;
    if (sscanf(cmd + 2, "%f", &h) != 1) {
      Serial.printf("[CMD] Tag antenna height is %.2f m. Change it with 'th <m>', e.g. 'th 0.8'\n", (float)g_tagHeightM);
    } else if (h < 0.0f || h > 3.0f) {
      Serial.println("[CMD] Height must be 0-3 m (the tag's antenna above the floor)");
    } else {
      g_tagHeightM = h;
      saveLocSetting("th", h);
      Serial.printf("[CMD] Tag antenna height set to %.2f m (saved)\n", h);
    }
    return;
  }
  switch (cmd[0]) {
    case 'h': case 'H':
      printHelp();
      break;
    case 's': case 'S':
      printSummary();
      break;
    case 'a': case 'A':
      g_armRequest = true;
      Serial.println("[CMD] Arm requested - skipping the hold-off");
      break;
    case 'g': case 'G':
      g_gateView = !g_gateView;
      Serial.printf("[CMD] Radar gate view %s\n", g_gateView ? "ON" : "OFF");
      break;
    case 'l': case 'L':
      g_locDetail = !g_locDetail;
      Serial.printf("[CMD] Per-anchor ranges %s\n", g_locDetail ? "ON" : "OFF");
      break;
    case 'k': case 'K': {
      const char *arg = cmd + 1;
      while (*arg == ' ') arg++;
      int id = 0;
      float metres = 0.0f;
      if (!LOC_ENABLED) {
        Serial.println("[CMD] Localization is off (LOC_ENABLED = false)");
      } else if (strcmp(arg, "list") == 0) {
        printCalList();
      } else if (strcmp(arg, "clear") == 0) {
        g_calClearId = 255;
        Serial.println("[CMD] Clearing all anchor calibrations");
      } else if (sscanf(arg, "clear %d", &id) == 1) {
        if (id >= 1 && id <= LOC_MAX_ANCHOR_ID) {
          g_calClearId = (uint8_t)id;
          Serial.printf("[CMD] Clearing the calibration of A%d\n", id);
        } else {
          Serial.println("[CMD] Anchor number must be 1-9");
        }
      } else if (sscanf(arg, "%d %f", &id, &metres) == 2 && id >= 1 && id <= LOC_MAX_ANCHOR_ID && metres >= 0.5f &&
                 metres <= 50.0f) {
        g_calMetres = metres;
        g_calAnchor = (uint8_t)id;
        Serial.printf("[CMD] Calibrating A%d at %.2f m: keep the tag still and in clear view (up to %u s)\n", id,
                      metres, (unsigned)(LOC_CAL_SAMPLES * 2 * FTM_TIMEOUT_MS / 1000UL));
      } else {
        Serial.println("[CMD] Usage: k <anchor 1-9> <straight-line distance in m>, e.g. 'k 2 3.00' - or 'k list', "
                       "'k clear', 'k clear 2'");
      }
      break;
    }
    case 'r': case 'R':
      g_radarReconfigure = true;
      Serial.println("[CMD] Radar re-configuration requested");
      break;
    case 'c': case 'C': {
      ImuSnapshot is;
      readImuSnapshot(is);
      if (g_test.phase != TEST_IDLE) Serial.println("[CMD] Finish or abort ('x') the running test first.");
      else if (is.state != SENSOR_RUNNING) Serial.println("[CMD] IMU not ready.");
      else g_recalRequest = true;
      break;
    }
    case 'x': case 'X':
      if (g_test.phase != TEST_IDLE) {
        g_test.phase = TEST_IDLE;
        Serial.printf("[TEST] Test %u aborted\n", (unsigned)(g_test.scenario + 1));
      }
      break;
    default:
      Serial.printf("[CMD] Unknown command '%s' - type 'h' for the menu\n", cmd);
      break;
  }
}

static void handleSerialCommands(uint32_t now) {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    g_cmdLastMs = now;
    if (c == '\r' || c == '\n') {
      g_cmdEol = true;
      if (g_cmdLen > 0) {
        g_cmdBuf[g_cmdLen] = '\0';
        runCommand(g_cmdBuf);
        g_cmdLen = 0;
      }
    } else if (g_cmdLen < sizeof(g_cmdBuf) - 1) {
      g_cmdBuf[g_cmdLen++] = c;
    }
  }
  // "No line ending" in the Serial Monitor: run the command after a pause. A
  // lone '1' may still become 10-12 in a terminal that sends each key; a
  // terminal that sends Enter gets a long fallback only.
  const uint32_t wait = g_cmdEol ? 3000UL : ((g_cmdLen == 1 && g_cmdBuf[0] == '1') ? 1500UL : 400UL);
  if (g_cmdLen > 0 && now - g_cmdLastMs > wait) {
    g_cmdBuf[g_cmdLen] = '\0';
    runCommand(g_cmdBuf);
    g_cmdLen = 0;
  }
}

// ================= SETUP =================
void setup() {
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxBufferSize(4096);                   // native USB port: a whole report fits
#endif
  Serial.begin(SERIAL_BAUD);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);                       // never block when no host reads the USB port
#endif
  const uint32_t serialStart = millis();
  while (!Serial && (millis() - serialStart < 3000UL)) delay(10);
  delay(500);
  esp_log_level_set("*", ESP_LOG_NONE);

  printDivider('=');
  Serial.printf("  VICTIM DETECTION TAG %s | ESP32-S3 Fusion Node v1.3\n", TAG_NODE_ID);
  Serial.println("  LD2410C radar + SCD40 CO2 + MPU6050 IMU -> Life Probability Index");
  Serial.println("  Wi-Fi FTM to the ESP32-C3 anchors -> position on the floor");
  printDivider('=');
  Serial.printf("[INIT] I2C (MPU6050 + SCD40) on SDA GPIO %d / SCL GPIO %d at %lu kHz\n", I2C_SDA_PIN, I2C_SCL_PIN,
                (unsigned long)(I2C_CLOCK_HZ / 1000UL));
  Serial.printf("[INIT] Radar UART on RX GPIO %d / TX GPIO %d at %lu baud, range %.1f m\n", RADAR_RX_PIN,
                RADAR_TX_PIN, (unsigned long)RADAR_BAUD, RADAR_RANGE_CM / 100.0f);
  if (LOC_ENABLED) {
    loadLocSettings();
    Serial.printf("[INIT] Localization: Wi-Fi FTM on channel %u to anchors named %s<n>_x_y_h; radio packet every %.0f s\n",
                  (unsigned)g_locChannel, LOC_SSID_PREFIX, RADIO_PERIOD_MS / 1000.0f);
    Serial.printf("[INIT] Tag antenna %.2f m above the floor ('th <m>' to change); 'k list' shows the calibration\n",
                  (float)g_tagHeightM);
  } else {
    Serial.println("[INIT] Localization off (LOC_ENABLED = false)");
  }
  Serial.println("[INIT] Keep the tag still for ~3 s while the IMU calibrates. Type 'h' for the test menu.");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  g_imuEvents = xQueueCreate(64, sizeof(ImuEvent));
  g_tagEvents = xQueueCreate(64, sizeof(TagEvent));
  g_detector.setEventHandler(queueImuEvent);
  g_co2.setEventHandler(queueTagEvent);
  g_radar.setEventHandler(queueTagEvent);
  g_fusion.setEventHandler(queueTagEvent);
  publishImuSnapshot();
  publishCo2Snapshot(millis());
  publishRadarSnapshot(millis());
  publishFusionSnapshot(millis());
  LocSnapshot ls0;
  memset(&ls0, 0, sizeof(ls0));
  ls0.state = LOC_ENABLED ? LOC_NO_ANCHORS : LOC_OFF;
  publishLocSnapshot(ls0);
  xTaskCreatePinnedToCore(i2cTask, "i2c_task", 8192, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(radarTask, "radar_task", 8192, nullptr, 4, nullptr, 0);
  xTaskCreatePinnedToCore(fusionTask, "fusion_task", 6144, nullptr, 3, nullptr, 1);
  if (LOC_ENABLED) {
    g_ftmDone = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(locTask, "loc_task", 6144, nullptr, 2, nullptr, 0);
  }
  g_lastReportMs = millis();
}

// ================= LOOP =================
void loop() {
  const uint32_t now = millis();
  handleSerialCommands(now);

  ImuEvent iev;
  while (xQueueReceive(g_imuEvents, &iev, 0) == pdTRUE) {
    printImuEvent(iev);
    recordImuTestEvent(iev);
  }
  TagEvent tev;
  while (xQueueReceive(g_tagEvents, &tev, 0) == pdTRUE) {
    printTagEvent(tev);
    recordTagTestEvent(tev);
  }
  if (now - g_lastReportMs >= TAG_REPORT_PERIOD_MS) {
    g_lastReportMs = now;
    printReport(now);
  }
  updateTest();
  delay(5);
}
