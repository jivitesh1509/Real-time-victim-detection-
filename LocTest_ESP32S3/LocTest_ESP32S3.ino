/*
 * ===========================================================================
 *  Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for
 *  High-Precision Real-Time Victim Detection in Structural Collapses
 *  Department of EEE, The Oxford College of Engineering, Bengaluru (VTU)
 * ---------------------------------------------------------------------------
 *  Module     : Localization test - Wi-Fi FTM position only, no sensors
 *  Version    : 1.0
 *  Controller : any ESP32-S3 board (an ESP32-C3 or ESP32-S2 works too). The
 *               tag's own ESP32-S3-WROOM-1-N16R8 works as well: its sensors
 *               are simply not used
 *  IDE setup  : Board "ESP32S3 Dev Module" (or "ESP32C3 Dev Module"), default
 *               settings; on a board with only the chip's own USB socket set
 *               "USB CDC On Boot" to Enabled
 *  Libraries  : none (ESP32 Arduino core only: WiFi, ESP-NOW, Preferences)
 *  Anchors    : 3 or more ESP32-C3 boards running FTM_Anchor_ESP32C3
 * ---------------------------------------------------------------------------
 *  What it does
 *    The board measures its distance to each anchor with Wi-Fi FTM and works
 *    out its 2D position on the floor, exactly as the victim tag does: the
 *    localization settings and engine below are copied unchanged from
 *    VictimTag_ESP32S3 v1.2 (simulation/run_tag_tests.sh checks that they
 *    stay identical). Every second it prints the position and each anchor's
 *    raw and corrected range. Every 2 s it sends the tag's radio packet (node
 *    "LOCTEST", no sensor data), so the anchors and the laptop map
 *    (BaseStation/VictimMap.html) show it like a tag.
 *
 *  Use it to
 *    - check the anchors and calibrate them ('k') before the full tag is
 *      assembled, or while the sensors are being worked on
 *    - measure the accuracy at tape-measured spots ('t x y')
 *    - show the localization on its own: carry the board around on a power
 *      bank and the map follows it
 *
 *  Calibration is kept in flash under the same name as the tag's ("vtag-loc"),
 *  so calibrating the tag board with this sketch and then uploading
 *  VictimTag_ESP32S3 keeps the calibration, channel and antenna height. The
 *  calibration belongs to the board: calibrate with the board that will be
 *  the tag.
 *
 *  Serial Monitor at 115200 baud. Type 'h' for the commands.
 * ===========================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_now.h"
#include "esp_wifi.h"

#if defined(CONFIG_IDF_TARGET_ESP32)
#error "The original ESP32 has no Wi-Fi FTM. Use an ESP32-S3 (or ESP32-C3 / S2) and select its board."
#endif

// =========================== USER CONFIGURATION ===========================
static const char *const TEST_NODE_ID       = "LOCTEST"; // name on the map (up to 8 characters; a name
                                                         // starting with LOC is shown as a position test)
static const uint32_t SERIAL_BAUD           = 115200UL;
static const uint32_t REPORT_PERIOD_MS      = 1000UL;    // position report
static const uint32_t CHECK_COUNTDOWN_MS    = 3000UL;    // 't': time to step away from the board
static const uint32_t CHECK_DURATION_MS     = 60000UL;   // 't': length of the accuracy check (as tag test 13)
static const uint16_t CHECK_SAMPLES         = 240;       // positions kept for the spread
static const float    CHECK_RANGE_WARN_M    = 0.5f;      // an anchor's range this far off at the true spot: recalibrate it

// The settings below are copied unchanged from VictimTag_ESP32S3; keep them the same in both.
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
// ======================== END OF USER CONFIGURATION ========================

// ============== SHARED WITH THE TAG (copied unchanged from VictimTag_ESP32S3) ==============
// Milliseconds from t to now; 0 if t is (slightly) in the future, e.g. a
// time stamped by another task just after `now` was read. (A class member,
// so the Arduino IDE does not insert function prototypes up here.)
struct Elapsed {
  static uint32_t ms(uint32_t now, uint32_t t) { return (int32_t)(now - t) > 0 ? now - t : 0; }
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
// ==================== END OF THE PART SHARED WITH THE TAG ====================

// ============================== HARDWARE LAYER ==============================
static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};   // ESP-NOW to every anchor
static const uint8_t FTM_NO_ANSWER    = 0xFF;   // AnchorTrack.lastStatus: no FTM report came back
static const uint8_t PACKET_STATE     = 0;      // tag state in the radio packet: 0 = STARTING (no detection here)

enum LocEventType : uint8_t {
  TEV_LOC_READY,                     // Wi-Fi started for ranging, count = channel, v1 = calibrated anchors
  TEV_LOC_WIFI_FAIL,                 // Wi-Fi or ESP-NOW could not start
  TEV_LOC_ANCHORS,                   // anchors found changed: count = now, v1 = before
  TEV_LOC_DUPLICATE,                 // two anchors share a number: count = id
  TEV_LOC_FIX_ON,                    // position found: v1 = x m, v2 = y m, v3 = +/- m, count = anchors used
  TEV_LOC_FIX_LOST,                  // no position for LOC_FIX_MAX_AGE_MS
  TEV_LOC_OUTLIER,                   // anchor left out (blocked path): count = id, v1 = its residual m
  TEV_LOC_CAL_DONE,                  // calibration point saved: count = anchor id, v1 = measured m, v2 = true m, v3 = points
  TEV_LOC_CAL_MODEL,                 // count = id | points << 8 | 0x1000 if the slope was dropped; v1 = a, v2 = b m, v3 = fit error m
  TEV_LOC_CAL_CLEARED,               // count = anchor id, 0 = all
  TEV_LOC_CAL_FAILED                 // count = anchor id, v1 = ranges obtained
};

struct LocEvent {
  LocEventType type;
  uint32_t     ms;
  uint32_t     count;
  float        value1, value2, value3;
};

struct FtmResult {                    // one measurement, as the Wi-Fi event reports it
  uint8_t  mac[6];
  uint8_t  status;                    // wifi_ftm_status_t
  uint32_t distCm;                    // estimated straight-line distance
  int8_t   rssi;                      // mean over the frames, 0 = unknown
};

struct AnchorTrack {                  // owned by the localization task
  bool        known;                  // seen in a recent scan
  AnchorInfo  info;
  uint8_t     mac[6];
  int8_t      scanRssi, ftmRssi;      // dBm, 0 = unknown
  uint32_t    seenMs, rangeMs;        // last scan sighting, last good range (0 = none)
  RangeFilter filter;                 // ranges after the calibration
  RangeFilter raw;                    // the same ranges before it (shown in the report)
  uint32_t    ok, failed;
  uint8_t     lastStatus;             // wifi_ftm_status_t, or FTM_NO_ANSWER
  bool        used, outlier;          // in the last fix / left out of it
};

struct AnchorView {                   // copy shown in reports and sent by radio
  uint8_t  id;
  float    x, y, z;
  int8_t   rssi;
  float    rawM;                      // filtered straight-line range before calibration, 0 = none
  float    rangeM;                    // ... after calibration, 0 = none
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
  bool    slopeDropped, legacy;       // legacy: one offset saved by tag v1.1, no points
};

struct CalBlob {                      // what is stored per anchor (the same as the tag's)
  uint8_t n;
  float   truth[LOC_CAL_POINTS], meas[LOC_CAL_POINTS];
};

struct LocSnapshot {
  uint8_t    state;                   // LocState
  uint8_t    anchorCount;
  AnchorView anchors[LOC_MAX_ANCHORS];
  bool       fix, poorGeometry;
  float      x, y, err;
  uint8_t    used;
  uint32_t   solveSeq, scans, radioSent, radioFailed;
};

enum CheckPhase : uint8_t {
  CHECK_IDLE,
  CHECK_COUNTDOWN,
  CHECK_RUNNING
};

struct CheckContext {                 // 't x y' accuracy check
  CheckPhase phase;
  uint32_t   phaseMs;
  bool       truthGiven;
  float      truthX, truthY;
  uint32_t   updates, fixes, lastSolveSeq;
  uint8_t    maxUsed;
  uint16_t   samples;
  float      x[CHECK_SAMPLES], y[CHECK_SAMPLES];
  bool       listed[LOC_MAX_ANCHOR_ID + 1];   // anchor seen during the check
  float      ax[LOC_MAX_ANCHOR_ID + 1], ay[LOC_MAX_ANCHOR_ID + 1], az[LOC_MAX_ANCHOR_ID + 1];
  float      floorSum[LOC_MAX_ANCHOR_ID + 1];
  uint16_t   fresh[LOC_MAX_ANCHOR_ID + 1];    // updates with a range to it
  uint16_t   leftOut[LOC_MAX_ANCHOR_ID + 1];  // ... and left out of the fix
};

static LocSnapshot       g_locSnap;
static portMUX_TYPE      g_locMux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t g_ftmDone = nullptr;    // given by the FTM report event
static FtmResult         g_ftmResult;
static QueueHandle_t     g_events = nullptr;
static volatile uint8_t  g_calAnchor = 0;        // 'k': anchor to calibrate (0 = none)
static volatile float    g_calMetres = 0.0f;     // ... at this tape-measured distance
static volatile uint8_t  g_calClearId = 0;       // 'k clear [n]': anchor to clear, 255 = all, 0 = none
static AnchorCal         g_cal[LOC_MAX_ANCHOR_ID + 1];   // written by the localization task under g_locMux
static uint8_t           g_locChannel = LOC_CHANNEL;     // 'ch': from flash, else LOC_CHANNEL
static volatile float    g_tagHeightM = LOC_TAG_HEIGHT_M; // 'th': from flash, else LOC_TAG_HEIGHT_M
static bool              g_locDetail = true;     // 'l': per-anchor lines in the report
static CheckContext      g_check;
static uint32_t          g_lastReportMs = 0;
static uint32_t          g_reportNo = 0;
static char              g_cmdBuf[24];
static uint8_t           g_cmdLen = 0;
static uint32_t          g_cmdLastMs = 0;
static bool              g_cmdEol = false;   // the terminal sends a line ending with Enter

// ================= EVENTS AND SNAPSHOT =================
static void postLocEvent(LocEventType type, uint32_t now, uint32_t count, float v1, float v2) {
  const LocEvent ev = {type, now, count, v1, v2, 0.0f};
  xQueueSend(g_events, &ev, 0);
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

// ================= LOCALIZATION (Wi-Fi FTM ranging + ESP-NOW radio) =================
// The same steps as the tag's localization task: scan for the anchors, range
// them one after another with FTM (no connection needed), solve the position
// and broadcast the radio packet.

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
      postLocEvent(TEV_LOC_DUPLICATE, now, info.id, 0.0f, 0.0f);
      if (rssi <= t.scanRssi) continue;
    }
    const bool moved = !t.known || memcmp(t.mac, mac, 6) != 0 || fabsf(t.info.x - info.x) > 0.01f ||
                       fabsf(t.info.y - info.y) > 0.01f || fabsf(t.info.z - info.z) > 0.01f;
    if (moved) {
      t.filter.reset();
      t.raw.reset();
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
  if (known != before) postLocEvent(TEV_LOC_ANCHORS, now, known, before, 0.0f);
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
// offset saved by tag v1.1 ("off<id>") is used as an offset-only model.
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
    tracks[id].raw.reset();
  }
  prefs.end();
  postLocEvent(TEV_LOC_CAL_CLEARED, millis(), which == 255 ? 0 : which, 0.0f, 0.0f);
}

// 'k <id> <m>': with the board still, in line of sight, at a tape-measured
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
    postLocEvent(TEV_LOC_CAL_FAILED, millis(), id, 0.0f, 0.0f);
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
    postLocEvent(TEV_LOC_CAL_FAILED, millis(), id, got, 0.0f);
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
  if (c.legacy) {                       // an old tag v1.1 offset: start again with points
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
  t.raw.reset();
  const LocEvent done = {TEV_LOC_CAL_DONE, millis(), id, med, truth, (float)c.n};
  xQueueSend(g_events, &done, 0);
  const uint32_t info = id | ((uint32_t)c.n << 8) | (c.slopeDropped ? 0x1000UL : 0UL);
  const LocEvent model = {TEV_LOC_CAL_MODEL, millis(), info, c.a, c.b, c.rms};
  xQueueSend(g_events, &model, 0);
}

// The tag's radio packet with the position only: no sensor flags, LPI 0.
static void sendRadioPacket(LocSnapshot &ls) {
  static uint16_t seq = 0;
  TagRadioPacket p;
  memset(&p, 0, sizeof(p));
  p.magic[0] = 'V';
  p.magic[1] = 'T';
  p.version = RADIO_VERSION;
  p.size = (uint8_t)sizeof(p);
  strncpy(p.node, TEST_NODE_ID, sizeof(p.node));
  p.seq = seq++;
  p.uptimeS = millis() / 1000UL;
  p.state = PACKET_STATE;
  p.locState = ls.state;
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
    postLocEvent(TEV_LOC_WIFI_FAIL, millis(), 0, 0.0f, 0.0f);
    vTaskDelete(nullptr);
    return;
  }
  const uint8_t calibrated = locLoadCal();
  postLocEvent(TEV_LOC_READY, millis(), g_locChannel, calibrated, 0.0f);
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
        t.raw.add(m > 0.0f ? m : 0.0f);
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
      if (outId != 0 && outId != lastOutlierId) postLocEvent(TEV_LOC_OUTLIER, now, outId, fix.outlierResidual, 0.0f);
      lastOutlierId = outId;
      tracker.update(fix, now);
    }
    // Publish.
    const bool fixNow = tracker.valid(now);
    if (fixNow && !fixShown) {
      const LocEvent ev = {TEV_LOC_FIX_ON, now, tracker.used(), tracker.x(), tracker.y(), tracker.err()};
      xQueueSend(g_events, &ev, 0);
    }
    if (!fixNow && fixShown) postLocEvent(TEV_LOC_FIX_LOST, now, 0, 0.0f, 0.0f);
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
      v.rawM = v.fresh && t.raw.count() > 0 ? t.raw.median() : 0.0f;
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

// ================= MESSAGES =================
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

// The same messages as the tag's.
static void printLocEvent(const LocEvent &ev) {
  switch (ev.type) {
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
      Serial.println("[LOC] Wi-Fi / ESP-NOW did not start - check the board selected in the IDE, then restart");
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
      Serial.printf("[LOC] Position lost - fewer than 3 anchors answered for %.0f s\n", LOC_FIX_MAX_AGE_MS / 1000.0f);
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

// ================= POSITION REPORT =================
static void printReport(uint32_t now) {
  LocSnapshot ls;
  readLocSnapshot(ls);
  const uint32_t up = now / 1000UL;
  g_reportNo++;
  uint8_t fresh = 0;
  for (uint8_t i = 0; i < ls.anchorCount; i++) fresh += ls.anchors[i].fresh ? 1 : 0;

  printDivider('-');
  if (g_check.phase == CHECK_RUNNING) {
    const uint32_t elapsed = Elapsed::ms(now, g_check.phaseMs);
    const uint32_t left = elapsed < CHECK_DURATION_MS ? (CHECK_DURATION_MS - elapsed + 999UL) / 1000UL : 0;
    Serial.printf("[CHECK] Accuracy check running - %lu s left, keep away from the tag\n", (unsigned long)left);
  }
  Serial.printf("%s | Report #%lu | Uptime %02lu:%02lu:%02lu | channel %u | tag antenna %.2f m high\n", TEST_NODE_ID,
                (unsigned long)g_reportNo, (unsigned long)(up / 3600UL), (unsigned long)((up / 60UL) % 60UL),
                (unsigned long)(up % 60UL), (unsigned)g_locChannel, (float)g_tagHeightM);
  switch (ls.state) {
    case LOC_OFF:
      Serial.println("POSITION: off (LOC_ENABLED = false)");
      break;
    case LOC_WIFI_FAIL:
      Serial.println("POSITION: Wi-Fi did not start - localization off");
      break;
    case LOC_NO_ANCHORS:
      Serial.printf("POSITION: no anchors found on channel %u yet (looking every %.0f s)\n", (unsigned)g_locChannel,
                    LOC_RESCAN_MS / 1000.0f);
      break;
    case LOC_SEARCHING:
      Serial.printf("POSITION: %u anchors found, %u answering - 3 are needed for a position\n",
                    (unsigned)ls.anchorCount, (unsigned)fresh);
      break;
    default:
      Serial.printf("POSITION: x %.2f m, y %.2f m (+/- %.1f m, %u anchors%s)\n", ls.x, ls.y, ls.err, (unsigned)ls.used,
                    ls.poorGeometry ? ", poor anchor geometry" : "");
      break;
  }
  if (g_locDetail) {
    for (uint8_t i = 0; i < ls.anchorCount; i++) {
      const AnchorView &a = ls.anchors[i];
      Serial.printf("  A%u at (%.2f, %.2f) h %.2f m : ", (unsigned)a.id, a.x, a.y, a.z);
      if (a.fresh) Serial.printf("raw %.2f -> %.2f m, floor %.2f m", a.rawM, a.rangeM, a.floorM);
      else Serial.printf("no range (%s)", ftmStatusText(a.lastStatus));
      Serial.printf(" | %d dBm | ok %lu, failed %lu", (int)a.rssi, (unsigned long)a.ok, (unsigned long)a.failed);
      if (a.calN >= 2 && a.calA != 1.0f) Serial.printf(" | cal x%.3f %+.2f m", a.calA, a.calB);
      else if (a.calN >= 1) Serial.printf(" | cal %+.2f m", a.calB);
      else if (a.calB != 0.0f) Serial.printf(" | cal %+.2f m (old)", a.calB);
      else Serial.print(" | NOT CALIBRATED");
      Serial.println(a.outlier ? " | LEFT OUT (blocked path)" : (a.used ? " | used" : ""));
    }
    Serial.printf("  radio packets sent %lu, failed %lu | scans %lu\n", (unsigned long)ls.radioSent,
                  (unsigned long)ls.radioFailed, (unsigned long)ls.scans);
  }
  Serial.printf("{\"type\":\"loctest\",\"node\":\"%s\",\"report\":%lu,\"uptime_s\":%lu,\"channel\":%u,\"tag_h_m\":%.2f,"
                "\"loc\":\"%s\",\"x_m\":%.2f,\"y_m\":%.2f,\"err_m\":%.2f,\"used\":%u,\"anchors\":[",
                TEST_NODE_ID, (unsigned long)g_reportNo, (unsigned long)up, (unsigned)g_locChannel, (float)g_tagHeightM,
                locStateText(ls.state), ls.fix ? ls.x : 0.0f, ls.fix ? ls.y : 0.0f, ls.fix ? ls.err : 0.0f,
                (unsigned)(ls.fix ? ls.used : 0));
  for (uint8_t i = 0; i < ls.anchorCount; i++) {
    const AnchorView &a = ls.anchors[i];
    Serial.printf("%s{\"id\":%u,\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"fresh\":%s,\"raw_m\":%.2f,\"m\":%.2f,\"floor_m\":%.2f,"
                  "\"rssi\":%d,\"used\":%s,\"outlier\":%s,\"cal_points\":%u}", i ? "," : "", (unsigned)a.id, a.x, a.y,
                  a.z, jsonBool(a.fresh), a.rawM, a.rangeM, a.floorM, (int)a.rssi, jsonBool(a.used),
                  jsonBool(a.outlier), (unsigned)a.calN);
  }
  Serial.println("]}");
}

// ================= ACCURACY CHECK ('t x y', the same rule as tag test 13) =================
static void checkStart(bool truthGiven, float x, float y) {
  memset(&g_check, 0, sizeof(g_check));
  g_check.truthGiven = truthGiven;
  g_check.truthX = x;
  g_check.truthY = y;
  g_check.phase = CHECK_COUNTDOWN;
  g_check.phaseMs = millis();
  printDivider('=');
  Serial.println(" ACCURACY CHECK (the same pass rule as tag test 13)");
  printDivider('-');
  if (truthGiven) Serial.printf(" True spot : x %.2f m, y %.2f m (tape-measured)\n", x, y);
  else Serial.println(" True spot : not given - only the spread is measured ('t <x> <y>' to give it)");
  Serial.printf(" Action    : leave the tag still at that spot and step back from it (people block Wi-Fi).\n"
                "             Starts in %lu s, runs %lu s. 'x' cancels.\n",
                (unsigned long)(CHECK_COUNTDOWN_MS / 1000UL), (unsigned long)(CHECK_DURATION_MS / 1000UL));
  Serial.println(" Pass      : a position in >= 80 % of updates, 95 % of them within 1.0 m, error <= 1.5 m");
  printDivider('=');
}

static void checkFinish() {
  g_check.phase = CHECK_IDLE;
  const uint16_t n = g_check.samples;
  const float fixPct = g_check.updates ? 100.0f * (float)g_check.fixes / (float)g_check.updates : 0.0f;
  float meanX = 0.0f, meanY = 0.0f, spread95 = 0.0f, error = 0.0f;
  if (n > 0) {
    for (uint16_t i = 0; i < n; i++) {
      meanX += g_check.x[i];
      meanY += g_check.y[i];
    }
    meanX /= n;
    meanY /= n;
    static float d[CHECK_SAMPLES];
    for (uint16_t i = 0; i < n; i++) d[i] = hypotf(g_check.x[i] - meanX, g_check.y[i] - meanY);
    for (uint16_t i = 1; i < n; i++) {
      const float key = d[i];
      int j = (int)i - 1;
      while (j >= 0 && d[j] > key) {
        d[j + 1] = d[j];
        j--;
      }
      d[j + 1] = key;
    }
    spread95 = d[(uint16_t)lroundf(0.95f * (float)(n - 1))];
    if (g_check.truthGiven) error = hypotf(meanX - g_check.truthX, meanY - g_check.truthY);
  }
  const bool enough = g_check.updates >= 5 && n > 0;
  const bool pass = enough && fixPct >= 80.0f && spread95 <= 1.0f && (!g_check.truthGiven || error <= 1.5f);
  const char *result = !enough ? "INVALID" : (pass ? "PASS" : "FAIL");

  printDivider('=');
  Serial.printf(" ACCURACY CHECK - %s\n", result);
  printDivider('-');
  if (!enough) Serial.println(" No position during the check - 3 or more anchors must answer (see the anchor lines)");
  Serial.printf(" Position : %lu updates, fix in %.0f %% (up to %u anchors) | mean x %.2f m, y %.2f m | "
                "95 %% within %.2f m\n", (unsigned long)g_check.updates, fixPct, (unsigned)g_check.maxUsed, meanX,
                meanY, spread95);
  if (g_check.truthGiven && n > 0) {
    Serial.printf(" Error    : %.2f m from the true spot (%.2f, %.2f)\n", error, g_check.truthX, g_check.truthY);
  }
  Serial.println(g_check.truthGiven ? " Anchors  : distance along the floor from the true spot (mean over the check)"
                                    : " Anchors  : distance along the floor (mean over the check)");
  for (uint8_t id = 1; id <= LOC_MAX_ANCHOR_ID; id++) {
    if (!g_check.listed[id]) continue;
    if (g_check.fresh[id] == 0) {
      Serial.printf("   A%u : no range during the check - out of reach or blocked\n", (unsigned)id);
      continue;
    }
    const float measured = g_check.floorSum[id] / g_check.fresh[id];
    const bool blocked = 2UL * g_check.leftOut[id] > (uint32_t)g_check.fresh[id];
    if (!g_check.truthGiven) {
      Serial.printf("   A%u : measured %.2f m%s\n", (unsigned)id, measured,
                    blocked ? " - LEFT OUT most of the time (blocked path?)" : "");
      continue;
    }
    const float expected = hypotf(g_check.ax[id] - g_check.truthX, g_check.ay[id] - g_check.truthY);
    const float diff = measured - expected;
    Serial.printf("   A%u : expected %.2f m, measured %.2f m, difference %+.2f m", (unsigned)id, expected, measured,
                  diff);
    if (blocked) {
      Serial.println(" - LEFT OUT most of the time: clear the line of sight to it");
    } else if (fabsf(diff) > CHECK_RANGE_WARN_M) {
      const float dz = g_check.az[id] - g_tagHeightM;
      Serial.printf(" - RECALIBRATE: from this spot type 'k %u %.2f' (the straight-line distance)\n", (unsigned)id,
                    sqrtf(expected * expected + dz * dz));
    } else {
      Serial.println(" - ok");
    }
  }
  printDivider('=');
  Serial.printf("{\"type\":\"loctest_check\",\"result\":\"%s\",\"updates\":%lu,\"fix_pct\":%.0f,\"x_m\":%.2f,"
                "\"y_m\":%.2f,\"spread95_m\":%.2f", result, (unsigned long)g_check.updates, fixPct, meanX, meanY,
                spread95);
  if (g_check.truthGiven) {
    Serial.printf(",\"true_x\":%.2f,\"true_y\":%.2f,\"error_m\":%.2f", g_check.truthX, g_check.truthY, error);
  }
  Serial.print(",\"anchors\":[");
  bool first = true;
  for (uint8_t id = 1; id <= LOC_MAX_ANCHOR_ID; id++) {
    if (!g_check.listed[id] || g_check.fresh[id] == 0) continue;
    const float measured = g_check.floorSum[id] / g_check.fresh[id];
    Serial.printf("%s{\"id\":%u,\"measured_m\":%.2f,\"left_out_pct\":%.0f", first ? "" : ",", (unsigned)id, measured,
                  100.0f * g_check.leftOut[id] / g_check.fresh[id]);
    if (g_check.truthGiven) {
      const float expected = hypotf(g_check.ax[id] - g_check.truthX, g_check.ay[id] - g_check.truthY);
      Serial.printf(",\"expected_m\":%.2f,\"diff_m\":%.2f", expected, measured - expected);
    }
    Serial.print("}");
    first = false;
  }
  Serial.println("]}");
}

// Every new position update during the check, and the fixes among them.
static void checkUpdate(uint32_t now) {
  if (g_check.phase == CHECK_IDLE) return;
  LocSnapshot ls;
  readLocSnapshot(ls);
  if (g_check.phase == CHECK_COUNTDOWN) {
    if (Elapsed::ms(now, g_check.phaseMs) < CHECK_COUNTDOWN_MS) return;
    g_check.phase = CHECK_RUNNING;
    g_check.phaseMs = now;
    g_check.lastSolveSeq = ls.solveSeq;
    Serial.println("[CHECK] GO - measuring");
    return;
  }
  if (ls.solveSeq != g_check.lastSolveSeq) {
    g_check.lastSolveSeq = ls.solveSeq;
    g_check.updates++;
    if (ls.fix && ls.used >= 3) {
      g_check.fixes++;
      if (ls.used > g_check.maxUsed) g_check.maxUsed = ls.used;
      if (g_check.samples < CHECK_SAMPLES) {
        g_check.x[g_check.samples] = ls.x;
        g_check.y[g_check.samples] = ls.y;
        g_check.samples++;
      }
    }
    for (uint8_t i = 0; i < ls.anchorCount; i++) {
      const AnchorView &a = ls.anchors[i];
      if (a.id < 1 || a.id > LOC_MAX_ANCHOR_ID) continue;
      g_check.listed[a.id] = true;
      g_check.ax[a.id] = a.x;
      g_check.ay[a.id] = a.y;
      g_check.az[a.id] = a.z;
      if (!a.fresh || g_check.fresh[a.id] == 0xFFFF) continue;
      g_check.fresh[a.id]++;
      g_check.floorSum[a.id] += a.floorM;
      if (a.outlier) g_check.leftOut[a.id]++;
    }
  }
  if (Elapsed::ms(now, g_check.phaseMs) >= CHECK_DURATION_MS) checkFinish();
}

// ================= LOCALIZATION SETTINGS ('k list', 'th', 'ch'; the same as the tag's) =================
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
static void printHelp() {
  printDivider('=');
  Serial.println(" LOCALIZATION TEST - COMMANDS (type the command and press Enter)");
  printDivider('-');
  Serial.println("  k <n> <m>  calibrate anchor n: tag still, in clear view, at a tape-measured straight-line");
  Serial.println("             distance of m metres from its antenna, e.g. 'k 1 3.00'. Do 1.5, 3 and 5 m per anchor");
  Serial.println("  k list     each anchor's calibration       k clear [n]  forget it (anchor n, or all)");
  Serial.println("  t <x> <y>  60 s accuracy check with the tag at a tape-measured spot, e.g. 't 2.50 1.80'");
  Serial.println("             ('t' alone measures the spread only; '13 x y' works too; 'x' cancels)");
  Serial.println("  th <m>     tag antenna height above the floor (saved), e.g. 'th 0.8' on a table");
  Serial.println("  ch <n>     Wi-Fi channel 1-13 (saved, restarts) - the same as on every anchor");
  Serial.println("  l          anchor lines in the report on / off");
  Serial.println("  h          this help");
  printDivider('-');
  Serial.printf("  Now: channel %u, tag antenna %.2f m high, node \"%s\" on the map\n", (unsigned)g_locChannel,
                (float)g_tagHeightM, TEST_NODE_ID);
  printDivider('=');
}

static void commandCheck(const char *arg) {
  float tx = 0.0f, ty = 0.0f;
  const int got = sscanf(arg, "%f %f", &tx, &ty);
  if (!LOC_ENABLED) {
    Serial.println("[CMD] Localization is off (LOC_ENABLED = false)");
  } else if (got == 2) {
    checkStart(true, tx, ty);
  } else if (got <= 0) {
    if (g_check.phase != CHECK_IDLE) {
      g_check.phase = CHECK_IDLE;
      Serial.println("[CHECK] Accuracy check cancelled");
    } else {
      checkStart(false, 0.0f, 0.0f);
    }
  } else {
    Serial.println("[CMD] Usage: t <x> <y> with the tape-measured spot in metres, e.g. 't 2.50 1.80'");
  }
}

static void runCommand(const char *cmd) {
  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;
  if (cmd[0] == '1' && cmd[1] == '3' && (cmd[2] == '\0' || cmd[2] == ' ')) {   // the tag's test 13
    commandCheck(cmd + 2);
    return;
  }
  // two-letter settings first: 'ch', 'th'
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
    case 'h': case 'H': case '?':
      printHelp();
      break;
    case 'l': case 'L':
      g_locDetail = !g_locDetail;
      Serial.printf("[CMD] Per-anchor ranges %s\n", g_locDetail ? "ON" : "OFF");
      break;
    case 't': case 'T':
      commandCheck(cmd + 1);
      break;
    case 'x': case 'X':
      if (g_check.phase != CHECK_IDLE) {
        g_check.phase = CHECK_IDLE;
        Serial.println("[CHECK] Accuracy check cancelled");
      }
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
    default:
      Serial.printf("[CMD] Unknown command '%s' - type 'h' for the commands\n", cmd);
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
  // "No line ending" in the Serial Monitor: run the command after a pause (a
  // terminal that sends Enter gets a long fallback only).
  const uint32_t wait = g_cmdEol ? 3000UL : 400UL;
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
  Serial.printf("  LOCALIZATION TEST %s | Wi-Fi FTM position only (v1.0)\n", TEST_NODE_ID);
  Serial.println("  The victim tag's localization engine (v1.2), no sensors needed");
  printDivider('=');
  g_events = xQueueCreate(32, sizeof(LocEvent));
  LocSnapshot ls0;
  memset(&ls0, 0, sizeof(ls0));
  ls0.state = LOC_ENABLED ? LOC_NO_ANCHORS : LOC_OFF;
  publishLocSnapshot(ls0);
  if (LOC_ENABLED) {
    loadLocSettings();
    Serial.printf("[INIT] Wi-Fi FTM on channel %u to anchors named %s<n>_x_y_h; radio packet every %.0f s as \"%s\"\n",
                  (unsigned)g_locChannel, LOC_SSID_PREFIX, RADIO_PERIOD_MS / 1000.0f, TEST_NODE_ID);
    Serial.printf("[INIT] Tag antenna %.2f m above the floor ('th <m>' to change); 'k list' shows the calibration\n",
                  (float)g_tagHeightM);
    g_ftmDone = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(locTask, "loc_task", 6144, nullptr, 2, nullptr, 0);
  } else {
    Serial.println("[INIT] Localization off (LOC_ENABLED = false)");
  }
  Serial.println("[INIT] Type 'h' for the commands.");
  g_lastReportMs = millis();
}

// ================= LOOP =================
void loop() {
  const uint32_t now = millis();
  handleSerialCommands(now);
  LocEvent ev;
  while (xQueueReceive(g_events, &ev, 0) == pdTRUE) printLocEvent(ev);
  checkUpdate(now);
  if (now - g_lastReportMs >= REPORT_PERIOD_MS) {
    g_lastReportMs = now;
    printReport(now);
  }
  delay(5);
}
