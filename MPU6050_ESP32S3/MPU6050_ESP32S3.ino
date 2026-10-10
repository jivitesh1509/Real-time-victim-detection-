/*
 * ===========================================================================
 *  Multi-Modal Sensor Fusion and UWB Based Localization Framework for
 *  High-Precision Real-Time Victim Detection in Structural Collapses
 *  Department of EEE, The Oxford College of Engineering, Bengaluru (VTU)
 * ---------------------------------------------------------------------------
 *  Module     : MPU6050 6-axis IMU - sign-of-life and structural monitoring
 *  Version    : 2.0
 *  Controller : ESP32-S3-WROOM-1-N16R8
 *  IDE setup  : Board "ESP32S3 Dev Module", Flash Size "16MB (128Mb)",
 *               PSRAM "OPI PSRAM", Core Debug Level "None"
 *  Libraries  : none (ESP32 Arduino core only)
 * ---------------------------------------------------------------------------
 *  Wiring (same I2C bus as the SCD40; addresses 0x68 and 0x62 do not clash)
 *    MPU6050 VCC -> 3V3          MPU6050 SDA -> GPIO 8
 *    MPU6050 GND -> GND          MPU6050 SCL -> GPIO 9
 *    MPU6050 AD0 -> GND (I2C address 0x68); INT, XDA, XCL not connected
 * ---------------------------------------------------------------------------
 *  Outputs for the Fusion Core (imuFusionOutput() and a JSON line per second)
 *    Movement flag (+20 LPI) : victim tap pattern OR slow body movement
 *    Safety alerts           : structural shift, secondary collapse
 *    Vibration flag          : continuous machinery vibration (knocks paused)
 *
 *  Processing chain (500 Hz acquisition task on core 1)
 *    1. Gyro zero-rate bias removal (robust calibration + tracking at rest)
 *    2. Kalman filter : roll / pitch from gyro + accelerometer fusion
 *    3. Haar DWT      : 3-level decomposition of 32 ms blocks, median (MAD)
 *                       noise estimate, soft-threshold denoising, energy of
 *                       the 31-250 Hz detail bands
 *    4. Knocks        : short bursts (<= 160 ms, separated by quiet gaps)
 *                       with >= 50 % of their energy above 62 Hz, at any
 *                       rhythm including fast frightened knocking
 *    5. Body movement : small reversible tilts of the Kalman orientation
 *                       (>= 0.3 deg for 0.4-8 s), repeated within 30 s
 *    6. Vibration     : only continuous shaking (runs longer than a knock)
 *    7. Rejections    : every rejected knock, pattern or movement is printed
 *                       with its reason (footstep-like, node tilted, ...)
 *
 *  Serial Monitor at 115200 baud. Type 'h' for the validation test menu.
 * ===========================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "esp_log.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "This firmware targets the ESP32-S3-WROOM-1-N16R8. Select Tools > Board > ESP32S3 Dev Module."
#endif

// =========================== USER CONFIGURATION ===========================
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
static const uint8_t  CAL_MAX_ATTEMPTS       = 5;        // then accept the quietest attempt

// ---------- Haar DWT knock detector ----------
static const float    DWT_SOFT_K             = 3.0f;     // soft threshold = K x detail noise
static const float    TAP_NOISE_K            = 4.0f;     // energy threshold = K x noise
static const float    TAP_MIN_THRESHOLD_G    = 0.015f;   // lower bound of energy threshold
static const float    TAP_MIN_HF_RATIO       = 0.50f;    // share of burst energy above 62 Hz
static const uint8_t  TAP_MAX_BLOCKS         = 5;        // a knock lasts <= 160 ms
static const uint32_t TAP_MIN_INTERVAL_MS    = 100;      // closer bursts belong to one knock
static const uint32_t TAP_MAX_INTERVAL_MS    = 2000;     // larger gap ends the sequence
static const uint8_t  TAP_PATTERN_COUNT      = 3;        // knocks that form a sign of life
static const uint32_t TAP_SETTLE_MS          = 300;      // wait after the 3rd knock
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
static const uint32_t BODY_MIN_MS            = 400;
static const uint32_t BODY_MAX_MS            = 8000;
static const uint32_t BODY_GAP_MS            = 500;      // quiet time that ends an episode
static const float    BODY_MAX_NET_DEG       = 2.0f;     // larger lasting tilt = settling debris
static const uint8_t  BODY_EPISODES_REQUIRED = 2;
static const uint32_t BODY_WINDOW_MS         = 30000UL;
static const float    BODY_BASELINE_TAU_S    = 3.0f;

// ---------- Rotation and structural shift ----------
static const float    ROTATION_DPS           = 10.0f;    // faster rotation = node handled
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
// ======================== END OF USER CONFIGURATION ========================

// ================= DETECTION ENGINE (hardware independent) =================
static const uint8_t  DWT_BLOCK        = 16;     // samples per block (32 ms)
static const uint8_t  DWT_LEVELS       = 3;      // 125-250, 62-125, 31-62 Hz bands
static const uint8_t  DWT_DETAILS      = DWT_BLOCK - (DWT_BLOCK >> DWT_LEVELS);
static const uint16_t CAL_BLOCKS       = CAL_SAMPLES / DWT_BLOCK;
static const uint32_t BLOCK_MS         = DWT_BLOCK * SAMPLE_PERIOD_MS;
static const float    BLOCK_SECONDS    = DWT_BLOCK * SAMPLE_PERIOD_MS * 0.001f;
static const float    DWT_MIN_LAMBDA_G = 0.002f;
static const float    MAD_TO_SIGMA     = 1.4826f;
static const float    K_RAD2DEG        = 57.29578f;
static const float    K_INV_SQRT2      = 0.70710678f;
static const uint8_t  MAX_EPISODES     = 8;

static_assert(CAL_SAMPLES % DWT_BLOCK == 0 && CAL_SAMPLES >= 4 * DWT_BLOCK,
              "CAL_SAMPLES must be a multiple of DWT_BLOCK");
static_assert(BODY_EPISODES_REQUIRED >= 1 && BODY_EPISODES_REQUIRED <= MAX_EPISODES,
              "BODY_EPISODES_REQUIRED out of range");
static_assert(TAP_MAX_BLOCKS < VIB_RUN_BLOCKS && VIB_RUN_BLOCKS < VIB_WINDOW_BLOCKS,
              "vibration window must be longer than a knock");

struct ImuSample {
  float ax, ay, az;                  // acceleration (g)
  float gx, gy, gz;                  // angular rate (deg/s), bias not removed
};

enum ImuEventType : uint8_t {
  IMU_EV_TAP,
  IMU_EV_TAP_PATTERN,
  IMU_EV_TAP_SEQUENCE_END,
  IMU_EV_PATTERN_REJECTED,
  IMU_EV_KNOCK_REJECTED,
  IMU_EV_BODY_EPISODE,
  IMU_EV_BODY_MOVEMENT,
  IMU_EV_BODY_REJECTED,
  IMU_EV_VIBRATION_ON,
  IMU_EV_VIBRATION_OFF,
  IMU_EV_STRUCTURAL_SHIFT,
  IMU_EV_COLLAPSE,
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
  REASON_VIBRATION,
  REASON_VIBRATION_HOLDOFF,
  REASON_HANDLING,
  REASON_IMPACT,
  REASON_TILT,
  REASON_TOO_FEW,
  REASON_TOO_SHORT,
  REASON_SETTLING,
  REASON_SHIFT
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
  CAL_STATUS_MOTION,                 // node moving or vibrating
  CAL_STATUS_IMPLAUSIBLE             // accelerometer does not read ~1 g
};

struct CalibrationResult {
  float   gyroBias[3];               // deg/s (median of block means)
  float   gyroStd;                   // deg/s, worst axis
  float   accelMagRef;               // g, |a| at rest
  float   accelStd;                  // g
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
  float    hfEnergy;                 // g
  float    lastShiftDeg;             // deg
  float    bodyDeviation;            // deg from the resting baseline
  uint16_t tapSequence;
  uint8_t  bodyEpisodes;             // valid episodes in the current window
  uint32_t taps, patterns, bodyMovements, vibrationEvents, shifts, collapses;
  uint32_t knockRejections, patternRejections, bodyRejections;
  bool     vibration, rotating, freeFall, shiftPending, bodyEpisodeActive;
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

  // d[level][k] receives the detail coefficients of one block.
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

// ---------- Robust statistics ----------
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
};

// ---------- Calibration (node at rest) ----------
// Gyro bias = median of 32 ms block means; DWT noise = MAD of the detail
// coefficients. Both ignore a brief bump during the 2 s window.
class ImuCalibrator {
public:
  void reset() {
    count_ = 0;
    blocks_ = 0;
    blockIdx_ = 0;
    magSum_ = magSq_ = 0.0;
    for (uint8_t i = 0; i < 3; i++) {
      gyroSum_[i] = gyroSq_[i] = accelSum_[i] = 0.0;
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

    const float gyroScore  = r.gyroStd / CAL_MAX_GYRO_STD_DPS;
    const float accelScore = r.accelStd / CAL_MAX_ACCEL_STD_G;
    r.motionScore = gyroScore > accelScore ? gyroScore : accelScore;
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
  float    blockGyro_[3];
  float    block_[3][DWT_BLOCK];
  float    gyroBlockMean_[3][CAL_BLOCKS];
  float    absDetail_[3][CAL_BLOCKS * DWT_DETAILS];
};

// ---------- Calibration retry policy ----------
// Retries while the node is not still; after CAL_MAX_ATTEMPTS the quietest
// attempt is accepted (vibration present). Implausible readings never count.
class CalibrationPolicy {
public:
  void reset() {
    attempts_ = 0;
    haveBest_ = false;
  }

  // Returns true when `cal` holds the calibration to use.
  bool decide(CalStatus status, CalibrationResult &cal) {
    if (status == CAL_STATUS_IMPLAUSIBLE) return false;
    attempts_++;
    cal.attempts = attempts_;
    if (status == CAL_STATUS_OK) return true;
    if (!haveBest_ || cal.motionScore < best_.motionScore) {
      best_ = cal;
      haveBest_ = true;
    }
    if (attempts_ < CAL_MAX_ATTEMPTS) return false;
    cal = best_;
    cal.attempts = attempts_;
    cal.degraded = true;
    return true;
  }

  uint8_t attempts() const { return attempts_; }

private:
  CalibrationResult best_ = {};
  uint8_t attempts_ = 0;
  bool    haveBest_ = false;
};

// ---------- Knock / body movement / vibration / shift / collapse ----------
class ImuDetector {
public:
  void setEventHandler(ImuEventHandler handler) { handler_ = handler; }

  // Starts monitoring with a new calibration and reference orientation.
  void begin(const CalibrationResult &cal, uint32_t now) {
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
    resetDynamicState(now);
    lastDisturbanceMs_ = now - DISTURBANCE_HOLDOFF_MS;
  }

  // Continues after a sensor fault; calibration and reference are kept.
  void resume(const ImuSample &s, uint32_t now) {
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
  }

  void process(const ImuSample &s, float dt, uint32_t now) {
    ax_ = s.ax;
    ay_ = s.ay;
    az_ = s.az;
    gx_ = s.gx - bias_[0];
    gy_ = s.gy - bias_[1];
    gz_ = s.gz - bias_[2];
    accelMag_ = sqrtf(ax_ * ax_ + ay_ * ay_ + az_ * az_);

    updateOrientation(dt);
    updateFreeFall(now);

    block_[0][blockIdx_] = ax_;
    block_[1][blockIdx_] = ay_;
    block_[2][blockIdx_] = az_;
    blockGyroSum_     += sqrtf(gx_ * gx_ + gy_ * gy_ + gz_ * gz_);
    blockAccelMagSum_ += accelMag_;
    blockRawGyro_[0]  += s.gx;
    blockRawGyro_[1]  += s.gy;
    blockRawGyro_[2]  += s.gz;
    if (++blockIdx_ >= DWT_BLOCK) {
      processBlock(now);
      blockIdx_ = 0;
      blockGyroSum_ = blockAccelMagSum_ = 0.0f;
      blockRawGyro_[0] = blockRawGyro_[1] = blockRawGyro_[2] = 0.0f;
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
    st.lastShiftDeg  = lastShiftDeg_;
    st.bodyDeviation = bodyDeviation_;
    st.tapSequence   = tapSeq_;
    st.bodyEpisodes  = episodeCount_;
    st.taps = taps_;
    st.patterns = patterns_;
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
    st.tapFlag  = patternSeen_ && (now - lastPatternMs_) < MOVEMENT_HOLD_MS;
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
      if ((int32_t)(now - impactDeadlineMs_) >= 0) {
        collapsePending_ = false;
        collapses_++;
        collapseSeen_ = true;
        lastCollapseMs_ = now;
        markDisturbance(now, REASON_IMPACT, 0.0f);
        emit(IMU_EV_COLLAPSE, REASON_NONE, now, collapses_, (float)collapseFallMs_, impactPeak_);
      }
    }
  }

  // ---------- 32 ms BLOCK: DWT ENERGY AND CLASSIFICATION ----------
  void processBlock(uint32_t now) {
    float bandEnergy[DWT_LEVELS] = {0.0f, 0.0f, 0.0f};
    for (uint8_t axis = 0; axis < 3; axis++) {
      float d[DWT_LEVELS][DWT_BLOCK / 2];
      HaarDwt::decompose(block_[axis], d);
      for (uint8_t l = 0; l < DWT_LEVELS; l++) {
        for (uint8_t k = 0; k < HaarDwt::length(l); k++) {
          const float c = HaarDwt::shrink(d[l][k], cal_.lambda[axis][l]);
          bandEnergy[l] += c * c;
        }
      }
    }
    const float highEnergy  = bandEnergy[0] + bandEnergy[1];   // 62-250 Hz
    const float totalEnergy = highEnergy + bandEnergy[2];      // 31-250 Hz
    hfEnergy_ = sqrtf(totalEnergy);
    if (hfEnergy_ > hfPeak_) hfPeak_ = hfEnergy_;
    const bool active = hfEnergy_ > cal_.tapThreshold;

    const float gyroMean     = blockGyroSum_ / DWT_BLOCK;
    const float accelMagMean = blockAccelMagSum_ / DWT_BLOCK;

    // ---------- TILT ----------
    tiltChange_ = angleBetween(gRef_, gravityDir_);
    totalTilt_  = angleBetween(gInitial_, gravityDir_);
    bodyDeviation_ = angleBetween(gBody_, gravityDir_);

    // ---------- ROTATION / SETTLING ----------
    if (gyroMean > ROTATION_DPS) {
      lastRotationMs_ = now;
      lastRotationDps_ = gyroMean;
      markDisturbance(now, REASON_HANDLING, gyroMean);
    }
    if (gyroMean > SETTLED_DPS || active || freeFall_ || collapsePending_) lastUnsettledMs_ = now;

    // ---------- GYRO ZERO-RATE TRACKING AT REST ----------
    if (gyroMean < SETTLED_DPS && !active && !episodeActive_ &&
        bodyDeviation_ < 0.5f * BODY_ANGLE_DEG && fabsf(accelMagMean - cal_.accelMagRef) < 0.05f) {
      const float alpha = BLOCK_SECONDS / GYRO_BIAS_TAU_S;
      for (uint8_t i = 0; i < 3; i++) bias_[i] += alpha * (blockRawGyro_[i] / DWT_BLOCK - bias_[i]);
    }

    // ---------- BURST RUN AND CONTINUOUS-ACTIVITY WINDOW ----------
    if (active) {
      if (runBlocks_ < 0xFFFF) runBlocks_++;
      if (hfEnergy_ > runPeak_) runPeak_ = hfEnergy_;
      runHighEnergy_  += highEnergy;
      runTotalEnergy_ += totalEnergy;
    }
    if (continuous_[contIdx_]) contCount_--;
    continuous_[contIdx_] = false;
    if (active && runBlocks_ > TAP_MAX_BLOCKS) {
      // A run longer than a knock is continuous from its first block.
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
    }
    contIdx_ = (uint8_t)((contIdx_ + 1) % VIB_WINDOW_BLOCKS);
    const float duty = (float)contCount_ / VIB_WINDOW_BLOCKS;

    // ---------- AMBIENT VIBRATION (continuous shaking only) ----------
    if (!vibration_ && (duty >= VIB_DUTY_ON || runBlocks_ >= VIB_RUN_BLOCKS)) {
      vibration_ = true;
      vibrationStartMs_ = now;
      vibrationEvents_++;
      endSequence(now, REASON_VIBRATION, 0.0f);
      emit(IMU_EV_VIBRATION_ON, REASON_NONE, now, vibrationEvents_, duty * 100.0f, runBlocks_ * BLOCK_SECONDS);
    }

    // ---------- BURST END: KNOCK OR NOT ----------
    if (!active && runBlocks_ > 0) {
      classifyBurst(now);
      runBlocks_ = 0;
      runPeak_ = 0.0f;
      runHighEnergy_ = runTotalEnergy_ = 0.0f;
    }

    if (vibration_ && !active && duty <= VIB_DUTY_OFF) {
      vibration_ = false;
      vibrationEndMs_ = now;
      emit(IMU_EV_VIBRATION_OFF, REASON_NONE, now, vibrationEvents_, (now - vibrationStartMs_) / 1000.0f, 0.0f);
    }

    updateTapSequence(now);
    if (BODY_MOTION_ENABLED) updateBodyMovement(now);
    checkStructuralShift(now);
  }

  // ---------- KNOCK CLASSIFICATION ----------
  void classifyBurst(uint32_t now) {
    if (runBlocks_ > TAP_MAX_BLOCKS) {
      if (!vibration_) rejectKnock(now, REASON_TOO_LONG, (float)(runBlocks_ * BLOCK_MS));
      return;
    }
    const float hfShare = runTotalEnergy_ > 0.0f ? runHighEnergy_ / runTotalEnergy_ : 0.0f;
    if (hfShare < TAP_MIN_HF_RATIO) {
      rejectKnock(now, REASON_LOW_FREQUENCY, hfShare * 100.0f);
    } else if (vibration_) {
      rejectKnock(now, REASON_VIBRATION, 0.0f);
    } else if ((now - vibrationEndMs_) < VIB_HOLDOFF_MS) {
      rejectKnock(now, REASON_VIBRATION_HOLDOFF, (now - vibrationEndMs_) / 1000.0f);
    } else if (freeFall_ || collapsePending_) {
      rejectKnock(now, REASON_IMPACT, 0.0f);
    } else if ((now - lastDisturbanceMs_) < DISTURBANCE_HOLDOFF_MS) {
      rejectKnock(now, REASON_HANDLING, (now - lastDisturbanceMs_) / 1000.0f);
    } else {
      registerKnock(now, runPeak_);
    }
  }

  void rejectKnock(uint32_t now, RejectReason reason, float value) {
    knockRejections_++;
    emit(IMU_EV_KNOCK_REJECTED, reason, now, 0, value, 0.0f);
  }

  void registerKnock(uint32_t now, float peak) {
    expireSequence(now);
    if (tapSeq_ > 0 && (now - lastTapMs_) < TAP_MIN_INTERVAL_MS) return;   // echo of the same knock
    if (tapSeq_ == 0) {
      tapSeqStartMs_ = now;
      copy3(gSeqStart_, gravityDir_);
      seqConfirmed_ = false;
    }
    if (tapSeq_ < 0xFFFF) tapSeq_++;
    taps_++;
    lastTapMs_ = now;
    if (tapSeq_ == TAP_PATTERN_COUNT) countReachedMs_ = now;
    if (seqConfirmed_) lastPatternMs_ = now;    // continued knocking keeps the flag alive
    emit(IMU_EV_TAP, REASON_NONE, now, tapSeq_, peak, seqConfirmed_ ? 1.0f : 0.0f);
  }

  // ---------- TAP PATTERN ----------
  void updateTapSequence(uint32_t now) {
    expireSequence(now);
    if (tapSeq_ < TAP_PATTERN_COUNT || seqConfirmed_ || (now - countReachedMs_) < TAP_SETTLE_MS) return;
    const float tilt = angleBetween(gSeqStart_, gravityDir_);
    if (vibration_) {
      endSequence(now, REASON_VIBRATION, 0.0f);
    } else if (freeFall_ || collapsePending_) {
      endSequence(now, REASON_IMPACT, 0.0f);
    } else if ((now - lastDisturbanceMs_) < DISTURBANCE_HOLDOFF_MS) {
      endSequence(now, REASON_HANDLING, lastRotationDps_);
    } else if (tilt > TAP_TILT_TOLERANCE_DEG) {
      endSequence(now, REASON_TILT, tilt);
    } else {
      seqConfirmed_ = true;
      patterns_++;
      patternSeen_ = true;
      lastPatternMs_ = now;
      emit(IMU_EV_TAP_PATTERN, REASON_NONE, now, tapSeq_, (lastTapMs_ - tapSeqStartMs_) / 1000.0f,
           (float)IMU_LPI_WEIGHT);
    }
  }

  void expireSequence(uint32_t now) {
    if (tapSeq_ > 0 && (now - lastTapMs_) > TAP_MAX_INTERVAL_MS) {
      endSequence(now, REASON_TOO_FEW, TAP_MAX_INTERVAL_MS / 1000.0f);
    }
  }

  // Ends the knock sequence; an unconfirmed one is reported as rejected.
  void endSequence(uint32_t now, RejectReason reason, float value) {
    if (tapSeq_ == 0) return;
    if (seqConfirmed_) {
      emit(IMU_EV_TAP_SEQUENCE_END, REASON_NONE, now, tapSeq_, (lastTapMs_ - tapSeqStartMs_) / 1000.0f, 0.0f);
    } else {
      patternRejections_++;
      emit(IMU_EV_PATTERN_REJECTED, reason, now, tapSeq_, value, 0.0f);
    }
    tapSeq_ = 0;
    seqConfirmed_ = false;
  }

  // ---------- SLOW BODY MOVEMENT ----------
  // A reversible tilt of the node away from its resting baseline. The Kalman
  // orientation ignores knocks and footsteps, so only real rotation counts.
  void updateBodyMovement(uint32_t now) {
    pruneEpisodes(now);
    RejectReason blocked = REASON_NONE;
    float blockedValue = 0.0f;
    if (vibration_) {
      blocked = REASON_VIBRATION;
    } else if (freeFall_ || collapsePending_) {
      blocked = REASON_IMPACT;
    } else if ((now - lastRotationMs_) < DISTURBANCE_HOLDOFF_MS) {
      blocked = REASON_HANDLING;
      blockedValue = lastRotationDps_;
    }

    if (!episodeActive_) {
      if (blocked != REASON_NONE) {
        copy3(gBody_, gravityDir_);
      } else if (bodyDeviation_ >= BODY_ANGLE_DEG) {
        episodeActive_ = true;
        episodeStartMs_ = now;
        episodeLastActiveMs_ = now;
        episodePeak_ = bodyDeviation_;
        copy3(gEpisodeStart_, gBody_);
      } else {
        const float alpha = BLOCK_SECONDS / BODY_BASELINE_TAU_S;
        for (uint8_t i = 0; i < 3; i++) gBody_[i] += alpha * (gravityDir_[i] - gBody_[i]);
        normalise3(gBody_);
      }
      return;
    }

    if (blocked != REASON_NONE) {
      cancelEpisode(now, blocked, blockedValue);
      return;
    }
    if (bodyDeviation_ >= 0.5f * BODY_ANGLE_DEG) episodeLastActiveMs_ = now;
    if (bodyDeviation_ > episodePeak_) episodePeak_ = bodyDeviation_;
    const bool ended    = (now - episodeLastActiveMs_) >= BODY_GAP_MS;
    const bool timedOut = (now - episodeStartMs_) >= BODY_MAX_MS;
    if (ended || timedOut) finishEpisode(now, timedOut);
  }

  void finishEpisode(uint32_t now, bool timedOut) {
    const uint32_t durationMs = (timedOut ? now : episodeLastActiveMs_) - episodeStartMs_;
    const float    netDeg = angleBetween(gEpisodeStart_, gravityDir_);
    episodeActive_ = false;
    copy3(gBody_, gravityDir_);
    if (durationMs < BODY_MIN_MS) {
      bodyRejections_++;
      emit(IMU_EV_BODY_REJECTED, REASON_TOO_SHORT, now, 0, durationMs / 1000.0f, 0.0f);
      return;
    }
    if (netDeg > BODY_MAX_NET_DEG) {
      bodyRejections_++;
      emit(IMU_EV_BODY_REJECTED, REASON_SETTLING, now, 0, netDeg, 0.0f);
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
    copy3(gBody_, gravityDir_);
    bodyRejections_++;
    emit(IMU_EV_BODY_REJECTED, reason, now, 0, value, 0.0f);
  }

  void addEpisode(uint32_t now) {
    if (episodeCount_ >= MAX_EPISODES) {
      for (uint8_t i = 1; i < MAX_EPISODES; i++) episodeTimes_[i - 1] = episodeTimes_[i];
      episodeCount_ = MAX_EPISODES - 1;
    }
    episodeTimes_[episodeCount_++] = now;
  }

  void pruneEpisodes(uint32_t now) {
    uint8_t kept = 0;
    for (uint8_t i = 0; i < episodeCount_; i++) {
      if ((now - episodeTimes_[i]) <= BODY_WINDOW_MS) episodeTimes_[kept++] = episodeTimes_[i];
    }
    episodeCount_ = kept;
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
    copy3(gRef_, gravityDir_);
    copy3(gBody_, gravityDir_);
    emit(IMU_EV_STRUCTURAL_SHIFT, REASON_NONE, now, shifts_, lastShiftDeg_, totalTilt_);
    tiltChange_ = 0.0f;
    bodyDeviation_ = 0.0f;
  }

  void markDisturbance(uint32_t now, RejectReason reason, float value) {
    lastDisturbanceMs_ = now;
    endSequence(now, reason, value);
  }

  void resetDynamicState(uint32_t now) {
    blockIdx_ = 0;
    blockGyroSum_ = blockAccelMagSum_ = 0.0f;
    blockRawGyro_[0] = blockRawGyro_[1] = blockRawGyro_[2] = 0.0f;
    for (uint8_t i = 0; i < VIB_WINDOW_BLOCKS; i++) continuous_[i] = false;
    contIdx_ = 0;
    contCount_ = 0;
    runBlocks_ = 0;
    runPeak_ = 0.0f;
    runHighEnergy_ = runTotalEnergy_ = 0.0f;
    hfEnergy_ = 0.0f;
    vibration_ = false;
    vibrationEndMs_ = now - VIB_HOLDOFF_MS;
    tapSeq_ = 0;
    seqConfirmed_ = false;
    lastRotationMs_ = now - DISTURBANCE_HOLDOFF_MS;
    lastUnsettledMs_ = now;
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

  static float angleBetween(const float *a, const float *b) {
    const float cx = a[1] * b[2] - a[2] * b[1];
    const float cy = a[2] * b[0] - a[0] * b[2];
    const float cz = a[0] * b[1] - a[1] * b[0];
    const float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    return atan2f(sqrtf(cx * cx + cy * cy + cz * cz), dot) * K_RAD2DEG;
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

  float   block_[3][DWT_BLOCK];
  uint8_t blockIdx_ = 0;
  float   blockGyroSum_ = 0.0f, blockAccelMagSum_ = 0.0f;
  float   blockRawGyro_[3] = {0.0f, 0.0f, 0.0f};
  float   hfEnergy_ = 0.0f, hfPeak_ = 0.0f;

  bool     continuous_[VIB_WINDOW_BLOCKS] = {};
  uint8_t  contIdx_ = 0, contCount_ = 0;
  uint16_t runBlocks_ = 0;
  float    runPeak_ = 0.0f;
  float    runHighEnergy_ = 0.0f, runTotalEnergy_ = 0.0f;
  bool     vibration_ = false;
  uint32_t vibrationStartMs_ = 0, vibrationEndMs_ = 0;

  uint16_t tapSeq_ = 0;
  bool     seqConfirmed_ = false;
  uint32_t tapSeqStartMs_ = 0, lastTapMs_ = 0, countReachedMs_ = 0;

  bool     episodeActive_ = false;
  uint32_t episodeStartMs_ = 0, episodeLastActiveMs_ = 0;
  float    episodePeak_ = 0.0f;
  uint32_t episodeTimes_[MAX_EPISODES] = {};
  uint8_t  episodeCount_ = 0;

  uint32_t lastRotationMs_ = 0, lastDisturbanceMs_ = 0, lastUnsettledMs_ = 0;
  float    lastRotationDps_ = 0.0f;

  bool     freeFall_ = false, collapsePending_ = false;
  uint32_t freeFallStartMs_ = 0, collapseFallMs_ = 0, impactDeadlineMs_ = 0;
  float    impactPeak_ = 0.0f;

  uint32_t taps_ = 0, patterns_ = 0, bodyMovements_ = 0, vibrationEvents_ = 0, shifts_ = 0, collapses_ = 0;
  uint32_t knockRejections_ = 0, patternRejections_ = 0, bodyRejections_ = 0;
  bool     patternSeen_ = false, bodySeen_ = false, shiftSeen_ = false, collapseSeen_ = false;
  uint32_t lastPatternMs_ = 0, lastBodyMs_ = 0, lastShiftMs_ = 0, lastCollapseMs_ = 0;
  float    lastShiftDeg_ = 0.0f;
};
// ========================== END OF DETECTION ENGINE ==========================

// ============================== HARDWARE LAYER ==============================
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

static const uint32_t TEST_COUNTDOWN_S  = 3;
static const uint32_t TEST_FINALISE_MS  = 2000;
static const uint8_t  SCENARIO_COUNT    = 8;

struct RawFrame {
  int16_t ax, ay, az, temp, gx, gy, gz;
};

enum SensorState : uint8_t {
  SENSOR_SEARCHING,
  SENSOR_CALIBRATING,
  SENSOR_RUNNING,
  SENSOR_FAULT
};

struct AcquisitionState {             // owned by the IMU task
  SensorState state;
  bool        calibrated;
  uint32_t    faults, recoveries;
  uint32_t    sampleRate;
  float       tempC;
  float       hfPeak;
};

struct ImuSnapshot {                  // copy shared with the reporting loop
  SensorState       state;
  uint8_t           address, whoAmI;
  ImuStatus         status;
  CalibrationResult cal;
  uint32_t          faults, recoveries;
  uint32_t          sampleRate;
  float             tempC;
  float             hfPeak;
};

struct ImuFusionOutput {              // inputs for the Phase 3 Fusion Core
  bool    valid;                      // sensor running and calibrated
  bool    movement;                   // tap pattern or slow body movement
  uint8_t lpiContribution;            // 0 or IMU_LPI_WEIGHT
  bool    structuralShift;            // rescuer safety alert
  bool    collapse;                   // rescuer safety alert
  bool    vibration;                  // knock detection paused
};

enum TestPhase : uint8_t {
  TEST_IDLE,
  TEST_COUNTDOWN,
  TEST_RUNNING
};

struct ScenarioDef {
  const char *key;
  const char *title;
  const char *action;
  const char *expected;
  uint32_t    durationMs;
};

struct TestCounters {
  uint32_t taps, patterns, body, vibration, shifts, collapses, faults, recoveries;
  uint32_t knockRejections, patternRejections, bodyRejections;
};

struct TestContext {
  TestPhase    phase;
  uint8_t      scenario;
  uint32_t     phaseStartMs;
  uint32_t     countdownShown;
  bool         windowClosed;
  TestCounters start;
  float        maxHf, maxShiftDeg, maxBodyDeg, fallMs, impactG;
};

static const ScenarioDef SCENARIOS[SCENARIO_COUNT] = {
  {"baseline", "Baseline - node at rest (no victim)",
   "Leave the node untouched. Nobody touches the test surface.",
   "No tap pattern, no body movement, no vibration, no shift, no collapse", 30000UL},
  {"victim_tapping", "Victim tapping (sign of life)",
   "Knock firmly on the surface 15-30 cm from the node 3-5 times, about 2 knocks per second.",
   "Tap pattern confirmed -> movement flag TRUE -> LPI +20", 15000UL},
  {"ambient_vibration", "Ambient vibration rejection",
   "Hold a vibrating phone (or small motor / toothbrush) on the surface within 10 cm of the node for 5+ s.",
   "Continuous vibration detected and rejected, no tap pattern, no body movement, LPI +0", 15000UL},
  {"structural_shift", "Structural shift (debris settling)",
   "Tilt the base plate by 10-15 deg (slide a book under one end) and leave it still.",
   "Structural shift >= 5 deg confirmed, no tap pattern, no body movement", 15000UL},
  {"secondary_collapse", "Secondary collapse (free fall)",
   "Hold the node 20-30 cm above a cushion and release it (keep the USB cable slack).",
   "Free fall + impact detected -> collapse alert, no tap pattern", 15000UL},
  {"sensor_fault", "Sensor fault and auto-recovery",
   "Pull out the MPU6050 SDA wire for about 3 s, then plug it back in.",
   "Fault detected and sensor recovered automatically without reset", 20000UL},
  {"fast_knocking", "Fast knocking (frightened victim)",
   "Knock rapidly on the surface 15-30 cm from the node, 5-8 knocks per second, for about 3 s.",
   "Knocks counted, tap pattern confirmed, NOT classified as vibration", 15000UL},
  {"body_movement", "Slow body movement (sign of life)",
   "Node on a cushion: press the cushion gently beside the node for ~2 s, release, wait ~3 s; repeat 3 times.",
   "Body movement confirmed -> movement flag TRUE -> LPI +20, no structural shift", 30000UL}
};

static ImuDetector       g_detector;
static ImuCalibrator     g_calibrator;
static CalibrationPolicy g_calPolicy;
static AcquisitionState  g_acq = {SENSOR_SEARCHING, false, 0, 0, 0, NAN, 0.0f};
static ImuSnapshot       g_snapshot;
static portMUX_TYPE      g_snapshotMux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t     g_eventQueue = nullptr;
static volatile bool     g_recalRequest = false;
static uint8_t           g_mpuAddr = MPU_ADDR_LOW;
static uint8_t           g_whoAmI = 0;
static TestContext       g_test;
static uint8_t           g_results[SCENARIO_COUNT];   // 0 = not run, 1 = pass, 2 = fail
static uint32_t          g_lastReportMs = 0;
static uint32_t          g_reportNo = 0;
static uint32_t          g_infoLastMs = 0;
static uint32_t          g_infoSuppressed = 0;
static bool              g_infoStarted = false;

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

static bool mpuReadSample(ImuSample &s) {
  for (uint8_t attempt = 0; attempt < 5; attempt++) {
    RawFrame f;
    if (mpuReadFrame(f)) {
      s = frameToSample(f);
      return true;
    }
    delay(SAMPLE_PERIOD_MS);
  }
  return false;
}

// ================= IMU ACQUISITION TASK =================
static void postEvent(ImuEventType type, uint32_t now, uint32_t count, float v1, float v2) {
  const ImuEvent ev = {type, REASON_NONE, now, count, v1, v2};
  xQueueSend(g_eventQueue, &ev, 0);
}

static void queueDetectorEvent(const ImuEvent &ev) {
  xQueueSend(g_eventQueue, &ev, 0);
}

static void publishSnapshot() {
  ImuStatus st;
  g_detector.getStatus(millis(), st);
  portENTER_CRITICAL(&g_snapshotMux);
  g_snapshot.state      = g_acq.state;
  g_snapshot.address    = g_mpuAddr;
  g_snapshot.whoAmI     = g_whoAmI;
  g_snapshot.status     = st;
  g_snapshot.cal        = g_detector.calibration();
  g_snapshot.faults     = g_acq.faults;
  g_snapshot.recoveries = g_acq.recoveries;
  g_snapshot.sampleRate = g_acq.sampleRate;
  g_snapshot.tempC      = g_acq.tempC;
  g_snapshot.hfPeak     = g_acq.hfPeak;
  portEXIT_CRITICAL(&g_snapshotMux);
}

static void enterFault() {
  g_acq.faults++;
  g_acq.state = SENSOR_FAULT;
  publishSnapshot();
  postEvent(IMU_EV_SENSOR_FAULT, millis(), g_acq.faults, 0.0f, 0.0f);
}

// Calibrates with the node at rest. Retries while it moves; after
// CAL_MAX_ATTEMPTS the quietest attempt is accepted (vibration present).
// Returns false only if the sensor stops responding.
static bool runCalibration() {
  g_calPolicy.reset();
  for (;;) {
    g_acq.state = SENSOR_CALIBRATING;
    publishSnapshot();
    postEvent(IMU_EV_CAL_START, millis(), g_calPolicy.attempts() + 1, 0.0f, 0.0f);
    g_calibrator.reset();
    uint16_t discard = CAL_DISCARD_SAMPLES;
    uint8_t failures = 0;
    TickType_t wake = xTaskGetTickCount();
    while (!g_calibrator.complete()) {
      vTaskDelayUntil(&wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
      RawFrame f;
      if (!mpuReadFrame(f)) {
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
      publishSnapshot();
      postEvent(IMU_EV_CAL_DONE, millis(), cal.attempts, 0.0f, 0.0f);
      return true;
    }
    if (status == CAL_STATUS_IMPLAUSIBLE) {
      postEvent(IMU_EV_CAL_IMPLAUSIBLE, millis(), 0, cal.accelMagRef, 0.0f);
    } else {
      postEvent(IMU_EV_CAL_RETRY, millis(), g_calPolicy.attempts(), cal.gyroStd, cal.accelStd);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

static void imuTask(void *param) {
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
    // ---------- SEARCH / RECOVERY ----------
    if (g_acq.state != SENSOR_RUNNING) {
      const uint32_t now = millis();
      if (firstAttempt || now - lastRetryMs >= RETRY_MS) {
        firstAttempt = false;
        lastRetryMs = now;
        const bool wasFault = (g_acq.state == SENSOR_FAULT);
        if (wasFault) i2cBusClear();
        if (mpuProbe() && mpuConfigure()) {
          missingCount = 0;
          if (!wasFault) postEvent(IMU_EV_SENSOR_FOUND, now, g_whoAmI, (float)g_mpuAddr, 0.0f);
          bool ok;
          if (g_acq.calibrated) {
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
              publishSnapshot();
              postEvent(IMU_EV_SENSOR_RECOVERED, millis(), g_acq.recoveries, 0.0f, 0.0f);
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
          enterFault();
        } else {
          missingCount++;
          postEvent(IMU_EV_SENSOR_MISSING, now, missingCount, wasFault ? 1.0f : 0.0f, 0.0f);
        }
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    // ---------- RECALIBRATION REQUEST ----------
    if (g_recalRequest) {
      g_recalRequest = false;
      if (!runCalibration()) {
        enterFault();
        continue;
      }
      lastMicros = micros();
      lastWake = xTaskGetTickCount();
    }

    // ---------- 500 Hz ACQUISITION ----------
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    RawFrame f;
    if (!mpuReadFrame(f)) {
      if (++failures >= MAX_READ_FAILURES) {
        failures = 0;
        enterFault();
      }
      continue;
    }
    failures = 0;
    frozen = sameFrame(f, prev) ? (uint16_t)(frozen + 1) : 0;
    prev = f;
    if (frozen >= MAX_FROZEN_FRAMES) {
      frozen = 0;
      enterFault();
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
      publishSnapshot();
    }
  }
}

// ================= FUSION CORE INTERFACE =================
static void readSnapshot(ImuSnapshot &out) {
  portENTER_CRITICAL(&g_snapshotMux);
  out = g_snapshot;
  portEXIT_CRITICAL(&g_snapshotMux);
}

// Thread-safe IMU outputs for the Fusion Core (radar + CO2 + IMU -> LPI).
ImuFusionOutput imuFusionOutput() {
  ImuSnapshot s;
  readSnapshot(s);
  ImuFusionOutput out;
  out.valid           = s.state == SENSOR_RUNNING;
  out.movement        = out.valid && s.status.movementFlag;
  out.lpiContribution = out.movement ? IMU_LPI_WEIGHT : 0;
  out.structuralShift = out.valid && s.status.shiftFlag;
  out.collapse        = out.valid && s.status.collapseFlag;
  out.vibration       = out.valid && s.status.vibration;
  return out;
}

// ================= REPORTING =================
static const char *boolText(bool value) {
  return value ? "TRUE" : "FALSE";
}

static const char *jsonBool(bool value) {
  return value ? "true" : "false";
}

static const char *movementSource(const ImuStatus &st) {
  if (st.tapFlag && st.bodyFlag) return "tapping+body";
  if (st.tapFlag) return "tapping";
  if (st.bodyFlag) return "body";
  return "none";
}

static const char *nodeStateText(const ImuSnapshot &s) {
  if (s.state == SENSOR_FAULT) return "SENSOR FAULT";
  if (s.state != SENSOR_RUNNING) return "INITIALISING";
  const ImuStatus &st = s.status;
  if (st.freeFall) return "FREE FALL";
  if (st.rotating) return "ROTATING";
  if (st.vibration) return "AMBIENT VIBRATION";
  if (st.shiftPending) return "SHIFTING";
  if (st.tapSequence > 0) return "TAPPING";
  if (st.bodyEpisodeActive) return "BODY MOVEMENT";
  return "STATIC";
}

static void printDivider(char c) {
  for (uint8_t i = 0; i < 60; i++) Serial.print(c);
  Serial.println();
}

static void printReport(const ImuSnapshot &s, uint32_t now) {
  const ImuStatus &st = s.status;
  const ImuFusionOutput fusion = imuFusionOutput();
  const uint32_t up = now / 1000UL;
  g_reportNo++;

  printDivider('-');
  if (g_test.phase == TEST_RUNNING && !g_test.windowClosed) {
    const uint32_t elapsed = now - g_test.phaseStartMs;
    const uint32_t duration = SCENARIOS[g_test.scenario].durationMs;
    const uint32_t remaining = elapsed < duration ? (duration - elapsed + 999UL) / 1000UL : 0;
    Serial.printf("[TEST] Scenario %u running - %lu s remaining\n",
                  (unsigned)(g_test.scenario + 1), (unsigned long)remaining);
  }
  Serial.printf("Report #%lu | Uptime %02lu:%02lu:%02lu | %lu Hz | %.1f C\n",
                (unsigned long)g_reportNo, (unsigned long)(up / 3600UL),
                (unsigned long)((up / 60UL) % 60UL), (unsigned long)(up % 60UL),
                (unsigned long)s.sampleRate, s.tempC);
  if (s.cal.degraded) {
    Serial.println("CALIBRATION    : DEGRADED (vibration at start-up) - type 'c' when the site is quiet");
  }
  Serial.printf("ACCEL (g)      : X %+.3f  Y %+.3f  Z %+.3f  |a| %.3f\n", st.ax, st.ay, st.az, st.accelMag);
  Serial.printf("GYRO (dps)     : X %+.2f  Y %+.2f  Z %+.2f\n", st.gx, st.gy, st.gz);
  Serial.printf("KALMAN TILT    : Roll %+.1f deg  Pitch %+.1f deg\n", st.roll, st.pitch);
  Serial.printf("TILT CHANGE    : %.1f deg (alert >= %.1f) | since start %.1f deg\n",
                st.tiltChange, SHIFT_THRESHOLD_DEG, st.totalTilt);
  Serial.printf("DWT HF ENERGY  : %.3f g | 1 s peak %.3f g | threshold %.3f g\n",
                st.hfEnergy, s.hfPeak, s.cal.tapThreshold);
  Serial.printf("NODE STATE     : %s\n", nodeStateText(s));
  Serial.printf("TAP SEQUENCE   : %u / %u | taps %lu | patterns %lu\n",
                (unsigned)st.tapSequence, (unsigned)TAP_PATTERN_COUNT,
                (unsigned long)st.taps, (unsigned long)st.patterns);
  Serial.printf("BODY MOVEMENT  : %s | episodes %u / %u | confirmed %lu | deviation %.2f deg\n",
                BODY_MOTION_ENABLED ? boolText(st.bodyFlag) : "DISABLED",
                (unsigned)st.bodyEpisodes, (unsigned)BODY_EPISODES_REQUIRED,
                (unsigned long)st.bodyMovements, st.bodyDeviation);
  Serial.printf("VIBRATION      : %s | events %lu\n", boolText(st.vibration), (unsigned long)st.vibrationEvents);
  Serial.printf("STRUCT SHIFT   : %s | events %lu | last %.1f deg\n",
                boolText(st.shiftFlag), (unsigned long)st.shifts, st.lastShiftDeg);
  Serial.printf("COLLAPSE       : %s | events %lu\n", boolText(st.collapseFlag), (unsigned long)st.collapses);
  Serial.printf("REJECTED       : bursts %lu | patterns %lu | movements %lu\n",
                (unsigned long)st.knockRejections, (unsigned long)st.patternRejections,
                (unsigned long)st.bodyRejections);
  Serial.printf("MOVEMENT FLAG  : %s (%s) -> IMU LPI contribution %u / %u\n",
                boolText(fusion.movement), movementSource(st),
                (unsigned)fusion.lpiContribution, (unsigned)IMU_LPI_WEIGHT);
  Serial.printf("{\"status\":\"ok\",\"report\":%lu,\"uptime_s\":%lu,"
                "\"ax_g\":%.3f,\"ay_g\":%.3f,\"az_g\":%.3f,"
                "\"gx_dps\":%.2f,\"gy_dps\":%.2f,\"gz_dps\":%.2f,"
                "\"roll_deg\":%.1f,\"pitch_deg\":%.1f,\"tilt_change_deg\":%.1f,"
                "\"hf_energy_g\":%.3f,\"temp_c\":%.1f,\"node_state\":\"%s\","
                "\"tap_count\":%lu,\"tap_patterns\":%lu,\"tap_pattern_flag\":%s,"
                "\"body_movements\":%lu,\"body_movement_flag\":%s,\"body_deviation_deg\":%.2f,"
                "\"vibration_flag\":%s,\"structural_shift_flag\":%s,\"collapse_flag\":%s,"
                "\"imu_movement_flag\":%s,\"movement_source\":\"%s\",\"imu_lpi_contribution\":%u,"
                "\"cal_degraded\":%s}\n",
                (unsigned long)g_reportNo, (unsigned long)up,
                st.ax, st.ay, st.az, st.gx, st.gy, st.gz,
                st.roll, st.pitch, st.tiltChange, st.hfEnergy, s.tempC, nodeStateText(s),
                (unsigned long)st.taps, (unsigned long)st.patterns, jsonBool(st.tapFlag),
                (unsigned long)st.bodyMovements, jsonBool(st.bodyFlag), st.bodyDeviation,
                jsonBool(st.vibration), jsonBool(st.shiftFlag), jsonBool(st.collapseFlag),
                jsonBool(fusion.movement), movementSource(st), (unsigned)fusion.lpiContribution,
                jsonBool(s.cal.degraded));
}

static void printCalibration() {
  ImuSnapshot s;
  readSnapshot(s);
  const CalibrationResult &c = s.cal;
  Serial.printf("[CAL] Calibration complete (attempt %u)\n", (unsigned)c.attempts);
  Serial.printf("[CAL] Gyro bias (dps)  : X %+.2f  Y %+.2f  Z %+.2f\n", c.gyroBias[0], c.gyroBias[1], c.gyroBias[2]);
  Serial.printf("[CAL] |a| at rest      : %.3f g (noise %.1f mg)\n", c.accelMagRef, c.accelStd * 1000.0f);
  Serial.printf("[CAL] DWT noise sigma  : %.1f mg -> knock energy threshold %.3f g\n",
                c.noiseSigma * 1000.0f, c.tapThreshold);
  Serial.printf("[CAL] Reference tilt   : Roll %+.1f deg  Pitch %+.1f deg\n", c.roll, c.pitch);
  if (c.degraded) {
    Serial.printf("[CAL] WARNING: node not still after %u attempts - accepted the quietest one "
                  "(gyro sd %.2f dps, accel sd %.1f mg).\n",
                  (unsigned)c.attempts, c.gyroStd, c.accelStd * 1000.0f);
    Serial.println("[CAL] Thresholds are raised to the vibration level; type 'c' to recalibrate when quiet.");
  }
  Serial.println("[READY] Monitoring started. Type 'h' for the validation test menu.");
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

static void printKnockRejected(const ImuEvent &ev) {
  if (!infoAllowed(ev.timeMs)) return;
  switch (ev.reason) {
    case REASON_LOW_FREQUENCY:
      Serial.printf("[INFO] Burst not counted as a knock: low-frequency (footstep-like), "
                    "%.0f %% of energy above 62 Hz, needs %.0f %%", ev.value1, TAP_MIN_HF_RATIO * 100.0f);
      break;
    case REASON_TOO_LONG:
      Serial.printf("[INFO] Burst not counted as a knock: %.0f ms long, a knock lasts <= %lu ms",
                    ev.value1, (unsigned long)(TAP_MAX_BLOCKS * BLOCK_MS));
      break;
    case REASON_VIBRATION:
      Serial.print("[INFO] Knock ignored: ambient vibration active");
      break;
    case REASON_VIBRATION_HOLDOFF:
      Serial.printf("[INFO] Knock ignored: vibration stopped %.1f s ago (waiting %.0f s)",
                    ev.value1, VIB_HOLDOFF_MS / 1000.0f);
      break;
    case REASON_IMPACT:
      Serial.print("[INFO] Knock ignored: free fall or impact in progress");
      break;
    case REASON_HANDLING:
      Serial.printf("[INFO] Knock ignored: node handled %.1f s ago (waiting %.0f s)",
                    ev.value1, DISTURBANCE_HOLDOFF_MS / 1000.0f);
      break;
    default:
      Serial.print("[INFO] Knock ignored");
      break;
  }
  endInfoLine();
}

static void printPatternRejected(const ImuEvent &ev) {
  const unsigned long n = (unsigned long)ev.count;
  switch (ev.reason) {
    case REASON_TOO_FEW:
      Serial.printf("[REJECT] Tap sequence ended with %lu of %u knocks (no further knock within %.0f s)\n",
                    n, (unsigned)TAP_PATTERN_COUNT, ev.value1);
      break;
    case REASON_TILT:
      Serial.printf("[REJECT] Tap pattern of %lu knocks rejected: node tilted %.1f deg while knocking (limit %.1f deg)\n",
                    n, ev.value1, TAP_TILT_TOLERANCE_DEG);
      break;
    case REASON_HANDLING:
      Serial.printf("[REJECT] Tap sequence of %lu knocks rejected: node rotated at %.0f deg/s (handling)\n",
                    n, ev.value1);
      break;
    case REASON_VIBRATION:
      Serial.printf("[REJECT] Tap sequence of %lu knocks rejected: continuous ambient vibration started\n", n);
      break;
    case REASON_IMPACT:
      Serial.printf("[REJECT] Tap sequence of %lu knocks rejected: free fall or impact\n", n);
      break;
    case REASON_SHIFT:
      Serial.printf("[REJECT] Tap sequence of %lu knocks rejected: structural shift of %.1f deg\n", n, ev.value1);
      break;
    default:
      Serial.printf("[REJECT] Tap sequence of %lu knocks rejected\n", n);
      break;
  }
}

static void printBodyRejected(const ImuEvent &ev) {
  switch (ev.reason) {
    case REASON_TOO_SHORT:
      if (!infoAllowed(ev.timeMs)) return;
      Serial.printf("[INFO] Movement not counted: too short (%.1f s, needs %.1f s)",
                    ev.value1, BODY_MIN_MS / 1000.0f);
      endInfoLine();
      break;
    case REASON_SETTLING:
      Serial.printf("[REJECT] Movement not counted: lasting tilt of %.1f deg (settling debris, limit %.1f deg)\n",
                    ev.value1, BODY_MAX_NET_DEG);
      break;
    case REASON_HANDLING:
      Serial.printf("[REJECT] Movement not counted: node rotated at %.0f deg/s (handling)\n", ev.value1);
      break;
    case REASON_VIBRATION:
      Serial.println("[REJECT] Movement not counted: continuous ambient vibration");
      break;
    case REASON_IMPACT:
      Serial.println("[REJECT] Movement not counted: free fall or impact");
      break;
    case REASON_SHIFT:
      Serial.printf("[REJECT] Movement not counted: structural shift of %.1f deg\n", ev.value1);
      break;
    default:
      Serial.println("[REJECT] Movement not counted");
      break;
  }
}

static void printEvent(const ImuEvent &ev) {
  switch (ev.type) {
    case IMU_EV_TAP:
      if (ev.value2 > 0.5f) {
        Serial.printf("[EVENT] Knock %lu | DWT energy %.3f g (tapping continues)\n", (unsigned long)ev.count, ev.value1);
      } else if (ev.count < TAP_PATTERN_COUNT) {
        Serial.printf("[EVENT] Knock %lu/%u detected | DWT energy %.3f g\n",
                      (unsigned long)ev.count, (unsigned)TAP_PATTERN_COUNT, ev.value1);
      } else {
        Serial.printf("[EVENT] Knock %lu detected | DWT energy %.3f g\n", (unsigned long)ev.count, ev.value1);
      }
      break;
    case IMU_EV_TAP_PATTERN:
      Serial.printf("[EVENT] TAPPING PATTERN CONFIRMED: %lu knocks in %.1f s -> sign of life, "
                    "IMU movement flag TRUE (LPI +%.0f)\n",
                    (unsigned long)ev.count, ev.value1, ev.value2);
      break;
    case IMU_EV_TAP_SEQUENCE_END:
      Serial.printf("[EVENT] Tapping ended: %lu knocks over %.1f s\n", (unsigned long)ev.count, ev.value1);
      break;
    case IMU_EV_PATTERN_REJECTED:
      printPatternRejected(ev);
      break;
    case IMU_EV_KNOCK_REJECTED:
      printKnockRejected(ev);
      break;
    case IMU_EV_BODY_EPISODE:
      if (ev.count == 0) {
        Serial.printf("[EVENT] Body movement continues (%.2f deg, %.1f s) - movement flag refreshed\n",
                      ev.value1, ev.value2);
      } else {
        Serial.printf("[EVENT] Body movement episode %lu/%u (%.2f deg peak, %.1f s)\n",
                      (unsigned long)ev.count, (unsigned)BODY_EPISODES_REQUIRED, ev.value1, ev.value2);
      }
      break;
    case IMU_EV_BODY_MOVEMENT:
      Serial.printf("[EVENT] SLOW BODY MOVEMENT CONFIRMED: %lu episodes in %.0f s -> sign of life, "
                    "IMU movement flag TRUE (LPI +%.0f)\n",
                    (unsigned long)ev.count, ev.value1, ev.value2);
      break;
    case IMU_EV_BODY_REJECTED:
      printBodyRejected(ev);
      break;
    case IMU_EV_VIBRATION_ON:
      Serial.printf("[EVENT] AMBIENT VIBRATION detected (continuous %.1f s, %.0f %% of last 2 s) - "
                    "knock detection paused\n", ev.value2, ev.value1);
      break;
    case IMU_EV_VIBRATION_OFF:
      Serial.printf("[EVENT] Ambient vibration ended after %.1f s - knock detection resumes in %.0f s\n",
                    ev.value1, VIB_HOLDOFF_MS / 1000.0f);
      break;
    case IMU_EV_STRUCTURAL_SHIFT:
      Serial.printf("[EVENT] STRUCTURAL SHIFT confirmed: %.1f deg (%.1f deg since start) - "
                    "rescuer safety alert, node re-referenced\n",
                    ev.value1, ev.value2);
      break;
    case IMU_EV_COLLAPSE: {
      const float t = ev.value1 / 1000.0f;
      Serial.printf("[EVENT] SECONDARY COLLAPSE: free fall %.0f ms (approx. %.2f m drop), impact %.2f g\n",
                    ev.value1, 0.5f * 9.81f * t * t, ev.value2);
      break;
    }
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
      Serial.printf("[CAL] Calibrating (attempt %lu/%u) - keep the node completely still for 2 s...\n",
                    (unsigned long)ev.count, (unsigned)CAL_MAX_ATTEMPTS);
      break;
    case IMU_EV_CAL_RETRY:
      Serial.printf("[CAL] Attempt %lu/%u: node not still (gyro sd %.2f dps, accel sd %.1f mg) - retrying\n",
                    (unsigned long)ev.count, (unsigned)CAL_MAX_ATTEMPTS, ev.value1, ev.value2 * 1000.0f);
      if (ev.count + 1 == CAL_MAX_ATTEMPTS) {
        Serial.println("[CAL] Next attempt is the last; if vibration persists the quietest attempt is used.");
      }
      break;
    case IMU_EV_CAL_IMPLAUSIBLE:
      Serial.printf("[CAL] Accelerometer reads %.2f g at rest (expected about 1 g) - check the sensor; retrying\n",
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
      Serial.println("[RECOVERY] MPU6050 recovered - calibration and reference orientation retained");
      break;
  }
}

// ================= VALIDATION TESTS =================
static TestCounters countersOf(const ImuSnapshot &s) {
  const ImuStatus &st = s.status;
  const TestCounters c = {st.taps, st.patterns, st.bodyMovements, st.vibrationEvents, st.shifts,
                          st.collapses, s.faults, s.recoveries,
                          st.knockRejections, st.patternRejections, st.bodyRejections};
  return c;
}

static bool evaluateScenario(uint8_t scenario, const TestCounters &d, const ImuSnapshot &s) {
  switch (scenario) {
    case 0: return d.patterns == 0 && d.body == 0 && d.vibration == 0 && d.shifts == 0 &&
                   d.collapses == 0 && d.faults == 0;
    case 1: return d.patterns >= 1 && d.shifts == 0 && d.collapses == 0 && d.faults == 0;
    case 2: return d.vibration >= 1 && d.patterns == 0 && d.body == 0;
    case 3: return d.shifts >= 1 && d.patterns == 0 && d.body == 0;
    case 4: return d.collapses >= 1 && d.patterns == 0;
    case 5: return d.faults >= 1 && d.recoveries >= 1 && s.state == SENSOR_RUNNING;
    case 6: return d.patterns >= 1 && d.vibration == 0;
    case 7: return d.body >= 1 && d.shifts == 0 && d.collapses == 0 && d.faults == 0;
    default: return false;
  }
}

static void printHelp() {
  printDivider('=');
  Serial.println(" VALIDATION TEST MENU (type the key and press Enter)");
  printDivider('-');
  for (uint8_t i = 0; i < SCENARIO_COUNT; i++) {
    Serial.printf(" %u : %s (%lu s)\n", (unsigned)(i + 1), SCENARIOS[i].title,
                  (unsigned long)(SCENARIOS[i].durationMs / 1000UL));
  }
  Serial.println(" s : Validation summary");
  Serial.println(" c : Recalibrate (keep the node still)");
  Serial.println(" x : Abort the running test");
  Serial.println(" h : Show this menu");
  printDivider('=');
}

static void printSummary() {
  uint8_t passed = 0;
  printDivider('=');
  Serial.println(" VALIDATION SUMMARY - MPU6050 IMU MODULE v2.0");
  printDivider('-');
  for (uint8_t i = 0; i < SCENARIO_COUNT; i++) {
    const char *result = g_results[i] == 1 ? "PASS" : (g_results[i] == 2 ? "FAIL" : "NOT RUN");
    if (g_results[i] == 1) passed++;
    Serial.printf(" S%u %-40s : %s\n", (unsigned)(i + 1), SCENARIOS[i].title, result);
  }
  printDivider('-');
  Serial.printf(" Passed %u / %u\n", (unsigned)passed, (unsigned)SCENARIO_COUNT);
  printDivider('=');
}

static void startTest(uint8_t index) {
  if (g_test.phase != TEST_IDLE) {
    Serial.println("[TEST] A test is already running. Type 'x' to abort it.");
    return;
  }
  ImuSnapshot s;
  readSnapshot(s);
  if (s.state != SENSOR_RUNNING) {
    Serial.println("[TEST] Sensor not ready - wait for [READY] before starting a test.");
    return;
  }
  const ScenarioDef &sc = SCENARIOS[index];
  printDivider('=');
  Serial.printf(" VALIDATION TEST - SCENARIO %u of %u\n", (unsigned)(index + 1), (unsigned)SCENARIO_COUNT);
  Serial.printf(" %s\n", sc.title);
  printDivider('-');
  Serial.printf(" Action   : %s\n", sc.action);
  Serial.printf(" Expected : %s\n", sc.expected);
  Serial.printf(" Duration : %lu s (after a %lu s countdown)\n",
                (unsigned long)(sc.durationMs / 1000UL), (unsigned long)TEST_COUNTDOWN_S);
  printDivider('=');
  g_test.phase = TEST_COUNTDOWN;
  g_test.scenario = index;
  g_test.phaseStartMs = millis();
  g_test.countdownShown = 0;
  g_test.windowClosed = false;
}

static void finishTest() {
  ImuSnapshot s;
  readSnapshot(s);
  const TestCounters end = countersOf(s);
  const TestCounters &st = g_test.start;
  const TestCounters d = {end.taps - st.taps, end.patterns - st.patterns, end.body - st.body,
                          end.vibration - st.vibration, end.shifts - st.shifts,
                          end.collapses - st.collapses, end.faults - st.faults,
                          end.recoveries - st.recoveries, end.knockRejections - st.knockRejections,
                          end.patternRejections - st.patternRejections,
                          end.bodyRejections - st.bodyRejections};
  const uint8_t index = g_test.scenario;
  const bool pass = evaluateScenario(index, d, s);
  g_results[index] = pass ? 1 : 2;
  const uint8_t lpi = (d.patterns > 0 || d.body > 0) ? IMU_LPI_WEIGHT : 0;

  printDivider('=');
  Serial.printf(" SCENARIO %u RESULT : %s\n", (unsigned)(index + 1), pass ? "PASS" : "FAIL");
  printDivider('-');
  Serial.printf(" Test              : %s\n", SCENARIOS[index].title);
  Serial.printf(" Expected          : %s\n", SCENARIOS[index].expected);
  Serial.printf(" Knocks detected   : %lu\n", (unsigned long)d.taps);
  Serial.printf(" Tap patterns      : %lu\n", (unsigned long)d.patterns);
  Serial.printf(" Body movements    : %lu (largest tilt %.2f deg)\n", (unsigned long)d.body, g_test.maxBodyDeg);
  Serial.printf(" Ambient vibration : %lu event(s)\n", (unsigned long)d.vibration);
  Serial.printf(" Structural shifts : %lu (largest %.1f deg)\n", (unsigned long)d.shifts, g_test.maxShiftDeg);
  Serial.printf(" Collapse events   : %lu", (unsigned long)d.collapses);
  if (d.collapses > 0) Serial.printf(" (free fall %.0f ms, impact %.2f g)", g_test.fallMs, g_test.impactG);
  Serial.println();
  Serial.printf(" Sensor faults     : %lu | recoveries %lu\n", (unsigned long)d.faults, (unsigned long)d.recoveries);
  Serial.printf(" Rejected          : bursts %lu | patterns %lu | movements %lu\n",
                (unsigned long)d.knockRejections, (unsigned long)d.patternRejections,
                (unsigned long)d.bodyRejections);
  Serial.printf(" Peak DWT energy   : %.3f g (threshold %.3f g)\n", g_test.maxHf, s.cal.tapThreshold);
  Serial.printf(" IMU LPI output    : +%u\n", (unsigned)lpi);
  printDivider('=');
  Serial.printf("{\"test\":%u,\"scenario\":\"%s\",\"result\":\"%s\",\"knocks\":%lu,\"tap_patterns\":%lu,"
                "\"body_movements\":%lu,\"vibration_events\":%lu,\"structural_shifts\":%lu,"
                "\"max_shift_deg\":%.1f,\"collapse_events\":%lu,\"sensor_faults\":%lu,\"recoveries\":%lu,"
                "\"rejected_bursts\":%lu,\"rejected_patterns\":%lu,\"rejected_movements\":%lu,"
                "\"peak_hf_energy_g\":%.3f,\"imu_lpi_contribution\":%u}\n",
                (unsigned)(index + 1), SCENARIOS[index].key, pass ? "PASS" : "FAIL",
                (unsigned long)d.taps, (unsigned long)d.patterns, (unsigned long)d.body,
                (unsigned long)d.vibration, (unsigned long)d.shifts, g_test.maxShiftDeg,
                (unsigned long)d.collapses, (unsigned long)d.faults, (unsigned long)d.recoveries,
                (unsigned long)d.knockRejections, (unsigned long)d.patternRejections,
                (unsigned long)d.bodyRejections, g_test.maxHf, (unsigned)lpi);
  g_test.phase = TEST_IDLE;
}

static void updateTest(uint32_t now) {
  if (g_test.phase == TEST_COUNTDOWN) {
    const uint32_t elapsed = (now - g_test.phaseStartMs) / 1000UL;
    if (elapsed >= TEST_COUNTDOWN_S) {
      ImuSnapshot s;
      readSnapshot(s);
      g_test.start = countersOf(s);
      g_test.maxHf = 0.0f;
      g_test.maxShiftDeg = 0.0f;
      g_test.maxBodyDeg = 0.0f;
      g_test.fallMs = 0.0f;
      g_test.impactG = 0.0f;
      g_test.phase = TEST_RUNNING;
      g_test.phaseStartMs = now;
      Serial.printf("[TEST] GO - perform the action now (%lu s window)\n",
                    (unsigned long)(SCENARIOS[g_test.scenario].durationMs / 1000UL));
    } else if (elapsed + 1 > g_test.countdownShown) {
      g_test.countdownShown = elapsed + 1;
      Serial.printf("[TEST] Starting in %lu...\n", (unsigned long)(TEST_COUNTDOWN_S - elapsed));
    }
  } else if (g_test.phase == TEST_RUNNING) {
    const uint32_t elapsed = now - g_test.phaseStartMs;
    const uint32_t duration = SCENARIOS[g_test.scenario].durationMs;
    if (!g_test.windowClosed && elapsed >= duration) {
      g_test.windowClosed = true;
      Serial.println("[TEST] Action window closed - finalising result...");
    }
    if (elapsed >= duration + TEST_FINALISE_MS) finishTest();
  }
}

static void recordTestEvent(const ImuEvent &ev) {
  if (g_test.phase != TEST_RUNNING) return;
  switch (ev.type) {
    case IMU_EV_STRUCTURAL_SHIFT:
      if (ev.value1 > g_test.maxShiftDeg) g_test.maxShiftDeg = ev.value1;
      break;
    case IMU_EV_BODY_EPISODE:
      if (ev.value1 > g_test.maxBodyDeg) g_test.maxBodyDeg = ev.value1;
      break;
    case IMU_EV_COLLAPSE:
      g_test.fallMs = ev.value1;
      g_test.impactG = ev.value2;
      break;
    default:
      break;
  }
}

static void handleSerialCommands() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    if (c >= '1' && c < (char)('1' + SCENARIO_COUNT)) {
      startTest((uint8_t)(c - '1'));
      continue;
    }
    switch (c) {
      case 'h':
      case 'H':
        printHelp();
        break;
      case 's':
      case 'S':
        printSummary();
        break;
      case 'c':
      case 'C': {
        ImuSnapshot s;
        readSnapshot(s);
        if (g_test.phase != TEST_IDLE) {
          Serial.println("[CAL] Finish or abort ('x') the running test first.");
        } else if (s.state != SENSOR_RUNNING) {
          Serial.println("[CAL] Sensor not ready.");
        } else {
          g_recalRequest = true;
        }
        break;
      }
      case 'x':
      case 'X':
        if (g_test.phase != TEST_IDLE) {
          g_test.phase = TEST_IDLE;
          Serial.printf("[TEST] Scenario %u aborted\n", (unsigned)(g_test.scenario + 1));
        }
        break;
      default:
        Serial.printf("[CMD] Unknown command '%c' - type 'h' for the menu\n", c);
        break;
    }
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(SERIAL_BAUD);
  const uint32_t serialStart = millis();
  while (!Serial && (millis() - serialStart < 3000UL)) delay(10);
  delay(500);
  esp_log_level_set("*", ESP_LOG_NONE);

  printDivider('=');
  Serial.println("  MPU6050 IMU + ESP32-S3 | Victim Detection Sensor Node v2.0");
  Serial.println("  Knocks, Body Movement, Structural Shift and Collapse");
  printDivider('=');
  Serial.printf("[INIT] I2C on SDA GPIO %d / SCL GPIO %d at %lu kHz\n",
                I2C_SDA_PIN, I2C_SCL_PIN, (unsigned long)(I2C_CLOCK_HZ / 1000UL));

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  g_eventQueue = xQueueCreate(32, sizeof(ImuEvent));
  g_detector.setEventHandler(queueDetectorEvent);
  publishSnapshot();
  xTaskCreatePinnedToCore(imuTask, "imu_task", 8192, nullptr, 5, nullptr, 1);
}

// ================= LOOP =================
void loop() {
  handleSerialCommands();

  ImuEvent ev;
  while (xQueueReceive(g_eventQueue, &ev, 0) == pdTRUE) {
    printEvent(ev);
    recordTestEvent(ev);
  }

  const uint32_t now = millis();
  ImuSnapshot snap;
  readSnapshot(snap);
  if (g_test.phase == TEST_RUNNING && snap.hfPeak > g_test.maxHf) g_test.maxHf = snap.hfPeak;
  if (snap.state == SENSOR_RUNNING && now - g_lastReportMs >= REPORT_PERIOD_MS) {
    g_lastReportMs = now;
    printReport(snap, now);
  }
  updateTest(now);
  delay(5);
}
