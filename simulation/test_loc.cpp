// Software-in-the-loop tests of the tag's localization engine (Wi-Fi FTM to
// ESP32-C3 anchors): anchor Wi-Fi name parser, range filter, height
// correction, 2D solver with blocked-path rejection and geometry checks, the
// position tracker and the radio packet layout. The engine is extracted
// verbatim from VictimTag_ESP32S3.ino by run_tag_tests.sh.
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <random>
#include <vector>

#include "tag_engine.inc"

static int g_pass = 0, g_fail = 0;
static void check(bool ok, const char *name, const char *detail) {
  printf("%-66s %s | %s\n", name, ok ? "PASS" : "FAIL", detail);
  if (ok) g_pass++; else g_fail++;
}

struct P2 { float x, y; };
static const P2 SQUARE[4] = {{0, 0}, {6, 0}, {6, 6}, {0, 6}};   // anchors at the corners of a 6 x 6 m room

static float pct(std::vector<float> v, float p) {
  if (v.empty()) return 0.0f;
  std::sort(v.begin(), v.end());
  size_t i = (size_t)lroundf(p * (float)(v.size() - 1));
  return v[i];
}
static float mean(const std::vector<float> &v) {
  double s = 0;
  for (float e : v) s += e;
  return v.empty() ? 0.0f : (float)(s / v.size());
}

static void testSsid() {
  printf("\n=== Anchor Wi-Fi name ===\n");
  AnchorInfo a = {};
  bool ok = AnchorSsid::parse("VTA3_450_600_120", a) && a.id == 3 && fabsf(a.x - 4.5f) < 1e-4f &&
            fabsf(a.y - 6.0f) < 1e-4f && fabsf(a.z - 1.2f) < 1e-4f;
  check(ok, "SSID VTA3_450_600_120 -> A3 at (4.50, 6.00), 1.20 m high", "parsed");
  ok = AnchorSsid::parse("VTA1_-120_0_95", a) && a.id == 1 && fabsf(a.x + 1.2f) < 1e-4f && a.y == 0.0f &&
       fabsf(a.z - 0.95f) < 1e-4f;
  check(ok, "SSID with a negative coordinate", "VTA1_-120_0_95");
  const char *bad[] = {"VTA0_0_0_120", "VTA3_450_600", "VTA3_450_600_120_5", "VTB3_1_2_3", "VTA3_45a_600_120",
                       "VTA3__600_120", "VTA12_1_2_3", "VTA3_40000_0_0", "VTA3_1_2_3 ", "VTA", "", "HomeWiFi",
                       "VTA3_+1_2_3"};
  int rejected = 0;
  char d[200] = "";
  for (const char *s : bad) {
    AnchorInfo b = {};
    if (!AnchorSsid::parse(s, b)) rejected++;
    else snprintf(d + strlen(d), sizeof d - strlen(d), "accepted '%s' ", s);
  }
  AnchorInfo c = {};
  if (!AnchorSsid::parse(nullptr, c)) rejected++;
  const int total = (int)(sizeof bad / sizeof bad[0]) + 1;
  if (!d[0]) snprintf(d, sizeof d, "%d of %d rejected (not set up, missing/extra/bad fields, other networks)", rejected, total);
  check(rejected == total, "SSID malformed names and other networks rejected", d);
}

static void testFilter() {
  printf("\n=== Range filter ===\n");
  RangeFilter f;
  const float v[5] = {5.0f, 5.1f, 9.0f, 4.9f, 5.0f};   // one reflection
  for (float m : v) f.add(m);
  char d[160];
  snprintf(d, sizeof d, "median %.2f m, spread %.2f m", f.median(), f.spread());
  check(f.count() == 5 && fabsf(f.median() - 5.0f) < 1e-4f && f.spread() < 0.2f,
        "FIL  median ignores one reflected range (+4 m)", d);
  for (int i = 0; i < 5; i++) f.add(7.0f + 0.01f * i);
  snprintf(d, sizeof d, "count %u, median %.2f m", (unsigned)f.count(), f.median());
  check(f.count() == LOC_RANGE_WINDOW && fabsf(f.median() - 7.02f) < 1e-3f, "FIL  window keeps only the last 5 ranges", d);
  RangeFilter g;
  g.add(2.0f);
  g.add(3.0f);
  snprintf(d, sizeof d, "median %.2f m", g.median());
  check(fabsf(g.median() - 2.5f) < 1e-4f, "FIL  even count -> mean of the middle two", d);
  g.reset();
  check(g.count() == 0 && g.median() == 0.0f, "FIL  reset empties it", "count 0");
}

static void testHeight() {
  printf("\n=== Height correction ===\n");
  char d[160];
  const float h = LocSolver::horizontalRange(5.0f, 3.0f), s = LocSolver::horizontalRange(0.8f, 1.0f);
  snprintf(d, sizeof d, "5 m slant, 3 m higher -> %.2f m; 0.8 m slant, 1 m higher -> %.2f m", h, s);
  check(fabsf(h - 4.0f) < 1e-4f && s > 0.0f && s <= 0.11f, "HGT  slant range -> floor range", d);
}

static void ranges(const P2 *anc, int n, P2 t, float sigma, std::mt19937 &rng, LocRange *out, float biasOn = -1,
                   int biasIdx = -1) {
  std::normal_distribution<float> N(0.0f, 1.0f);
  for (int i = 0; i < n; i++) {
    float r = hypotf(t.x - anc[i].x, t.y - anc[i].y) + sigma * N(rng);
    if (i == biasIdx) r += biasOn;
    out[i].x = anc[i].x;
    out[i].y = anc[i].y;
    out[i].r = r > 0.05f ? r : 0.05f;
    out[i].sigma = sigma > LOC_MIN_ERR_M ? sigma : LOC_MIN_ERR_M;
  }
}

static void testSolver() {
  printf("\n=== 2D solver ===\n");
  char d[200];
  std::mt19937 rng(11);
  // exact ranges
  {
    float worst = 0.0f;
    const P2 pts[] = {{3, 3}, {1, 1}, {5.5f, 0.5f}, {0.2f, 5.8f}, {7, 3}, {-1, -1}};
    for (P2 t : pts) {
      for (int n = 3; n <= 4; n++) {
        LocRange in[4];
        ranges(SQUARE, n, t, 0.0f, rng, in);
        LocFix f;
        LocSolver::solve(in, (uint8_t)n, f);
        const float e = f.valid ? hypotf(f.x - t.x, f.y - t.y) : 99.0f;
        worst = std::max(worst, e);
      }
    }
    snprintf(d, sizeof d, "worst error %.4f m over 6 points (2 outside the room) x 3 and 4 anchors", worst);
    check(worst < 0.01f, "SOL  exact ranges -> exact position", d);
  }
  // grid with noise
  std::vector<float> err, err3;
  int covered = 0, falseOut = 0, poor = 0, total = 0;
  for (float x = 0.5f; x <= 5.51f; x += 0.5f) {
    for (float y = 0.5f; y <= 5.51f; y += 0.5f) {
      for (int rep = 0; rep < 10; rep++) {
        LocRange in[4];
        ranges(SQUARE, 4, {x, y}, 0.3f, rng, in);
        LocFix f;
        LocSolver::solve(in, 4, f);
        const float e = hypotf(f.x - x, f.y - y);
        err.push_back(e);
        if (e <= 2.0f * f.err) covered++;
        if (f.outlier >= 0) falseOut++;
        if (f.poorGeometry) poor++;
        total++;
        LocFix f3;
        LocSolver::solve(in, 3, f3);
        err3.push_back(hypotf(f3.x - x, f3.y - y));
      }
    }
  }
  snprintf(d, sizeof d, "mean %.2f m, 95%% %.2f m over %d fixes (range noise 0.3 m)", mean(err), pct(err, 0.95f), total);
  check(mean(err) < 0.5f && pct(err, 0.95f) < 1.0f, "SOL  4 anchors, 6 x 6 m room: position error", d);
  snprintf(d, sizeof d, "mean %.2f m, 95%% %.2f m", mean(err3), pct(err3, 0.95f));
  check(mean(err3) < 0.7f, "SOL  3 anchors (one switched off): position error", d);
  snprintf(d, sizeof d, "%.0f%% of fixes within 2 x the reported +/-", 100.0 * covered / total);
  check(covered >= 0.9 * total, "SOL  reported +/- accuracy is honest", d);
  snprintf(d, sizeof d, "%d of %d fixes dropped an anchor, %d flagged poor geometry", falseOut, total, poor);
  check(falseOut <= total / 50 && poor == 0, "SOL  clean ranges: no anchor dropped, geometry good", d);

  // one blocked path: +3 m on one anchor (a reflection around the rubble)
  {
    std::vector<float> e;
    int found = 0, n = 0, missed = 0, missedCovered = 0;
    for (float x = 0.5f; x <= 5.51f; x += 0.5f) {
      for (float y = 0.5f; y <= 5.51f; y += 0.5f) {
        for (int k = 0; k < 4; k++) {
          LocRange in[4];
          ranges(SQUARE, 4, {x, y}, 0.2f, rng, in, 3.0f, k);
          LocFix f;
          LocSolver::solve(in, 4, f);
          const float ek = hypotf(f.x - x, f.y - y);
          e.push_back(ek);
          if (f.outlier == k && f.used == 3) {
            found++;
          } else {
            missed++;
            if (ek <= 1.2f * f.err) missedCovered++;
          }
          n++;
        }
      }
    }
    snprintf(d, sizeof d, "blocked anchor left out in %.0f%% of %d fixes; error mean %.2f m, median %.2f m",
             100.0 * found / n, n, mean(e), pct(e, 0.5f));
    check(found >= 0.9 * n && mean(e) < 0.6f, "SOL  one anchor +3 m (blocked path) -> left out", d);
    snprintf(d, sizeof d, "%d of the %d others: true spot inside the widened +/- (two anchors could be the blocked one)",
             missedCovered, missed);
    check(missedCovered >= 0.9 * missed, "SOL  ambiguous blocked path -> +/- covers both answers", d);
  }
  // same blocked anchor without rejection (only 3 anchors): it cannot be found, error shows
  {
    LocRange in[3];
    ranges(SQUARE, 3, {3, 3}, 0.0f, rng, in, 3.0f, 0);
    LocFix f;
    LocSolver::solve(in, 3, f);
    snprintf(d, sizeof d, "error %.2f m, reported +/- %.2f m, outlier %d", hypotf(f.x - 3, f.y - 3), f.err, f.outlier);
    check(f.valid && f.outlier < 0 && f.err > 0.5f, "SOL  3 anchors with a blocked path: kept, +/- grows", d);
  }
  // fewer than 3 anchors
  {
    LocRange in[2];
    ranges(SQUARE, 2, {3, 3}, 0.0f, rng, in);
    LocFix f;
    LocSolver::solve(in, 2, f);
    check(!f.valid, "SOL  2 anchors -> no position", "needs 3");
  }
  // anchors along one wall: mirror ambiguity
  {
    const P2 wall[3] = {{0, 0}, {3, 0}, {6, 0}};
    LocRange in[3];
    ranges(wall, 3, {2, 3}, 0.0f, rng, in);
    LocFix f;
    LocSolver::solve(in, 3, f);
    const float e = std::min(hypotf(f.x - 2, f.y - 3), hypotf(f.x - 2, f.y + 3));
    snprintf(d, sizeof d, "fix (%.2f, %.2f), error to the true point or its mirror %.2f m, poor %d", f.x, f.y, e,
             f.poorGeometry);
    check(f.valid && f.poorGeometry && e < 0.05f, "SOL  3 anchors on one wall -> poor geometry flagged", d);
  }
  // anchors bunched in a corner, tag far away
  {
    const P2 bunch[3] = {{0, 0}, {0.6f, 0}, {0, 0.6f}};
    LocRange in[3];
    ranges(bunch, 3, {9, 9}, 0.0f, rng, in);
    LocFix f;
    LocSolver::solve(in, 3, f);
    snprintf(d, sizeof d, "GDOP %.1f, poor %d", f.gdop, f.poorGeometry);
    check(f.valid && f.poorGeometry && f.gdop > LOC_MAX_GDOP, "SOL  anchors bunched together, tag far away -> poor", d);
  }
}

// FTM as measured: straight-line range with noise and the odd reflection,
// through the median filter and the height correction, as locTask does.
static void testPipeline() {
  printf("\n=== Ranging pipeline (as in locTask) ===\n");
  std::mt19937 rng(23);
  std::normal_distribution<float> N(0.0f, 1.0f);
  std::uniform_real_distribution<float> U(0.0f, 1.0f);
  const float az = 1.2f;
  std::vector<float> err;
  for (float x = 0.5f; x <= 5.51f; x += 1.0f) {
    for (float y = 0.5f; y <= 5.51f; y += 1.0f) {
      RangeFilter f[4];
      LocTracker tr;
      uint32_t now = 0;
      for (int round = 0; round < 30; round++) {
        for (int a = 0; a < 4; a++) {
          const float floor = hypotf(x - SQUARE[a].x, y - SQUARE[a].y), dz = az - LOC_TAG_HEIGHT_M;
          float m = sqrtf(floor * floor + dz * dz) + 0.3f * N(rng);
          if (U(rng) < 0.1f) m += 1.0f + 3.0f * U(rng);       // reflection
          f[a].add(m > 0 ? m : 0);
        }
        now += 1000;
        if (round < 4) continue;
        LocRange in[4];
        for (int a = 0; a < 4; a++) {
          const float s = f[a].spread();
          in[a] = {SQUARE[a].x, SQUARE[a].y, LocSolver::horizontalRange(f[a].median(), az - LOC_TAG_HEIGHT_M),
                   s > LOC_MIN_ERR_M ? s : LOC_MIN_ERR_M};
        }
        LocFix fix;
        LocSolver::solve(in, 4, fix);
        tr.update(fix, now);
      }
      err.push_back(hypotf(tr.x() - x, tr.y() - y));
    }
  }
  char d[200];
  snprintf(d, sizeof d, "36 spots, 30 s each: mean %.2f m, worst %.2f m (noise 0.3 m, 10%% reflections +1..4 m)",
           mean(err), pct(err, 1.0f));
  check(mean(err) < 0.4f && pct(err, 1.0f) < 0.9f, "PIPE slant ranges -> filter -> solver -> tracker", d);
}

static LocFix at(float x, float y, float e = 0.4f) {
  LocFix f = {};
  f.valid = true;
  f.x = x;
  f.y = y;
  f.err = e;
  f.used = 4;
  f.outlier = -1;
  return f;
}

static void testTracker() {
  printf("\n=== Position tracker ===\n");
  char d[200];
  LocTracker t;
  uint32_t now = 1000;
  check(!t.valid(now), "TRK  no fix yet -> not valid", "empty");
  t.update(at(2, 2), now);
  check(t.valid(now) && t.x() == 2.0f && t.y() == 2.0f, "TRK  first fix taken as it is", "(2, 2)");
  now += 1000;
  t.update(at(3, 2), now);
  const float after1 = t.x();
  for (int i = 0; i < 40; i++) {
    now += 1000;
    t.update(at(3, 2), now);
  }
  snprintf(d, sizeof d, "1 m step: %.2f m after 1 s, %.2f m after 41 s", after1 - 2.0f, t.x() - 2.0f);
  check(after1 - 2.0f < 0.2f && fabsf(t.x() - 3.0f) < 0.05f, "TRK  small change smoothed (10 s time constant)", d);
  const float bx = t.x(), by = t.y();
  now += 1000;
  t.update(at(9, 9), now);
  snprintf(d, sizeof d, "one fix 8.5 m away -> still at (%.2f, %.2f)", t.x(), t.y());
  check(t.x() == bx && t.y() == by, "TRK  a single wild fix is ignored", d);
  now += 1000;
  t.update(at(3.1f, 2), now);
  now += 1000;
  t.update(at(8, 8), now);
  now += 1000;
  t.update(at(8, 8), now);
  snprintf(d, sizeof d, "two fixes in a row at (8, 8) -> (%.2f, %.2f)", t.x(), t.y());
  check(t.x() == 8.0f && t.y() == 8.0f, "TRK  a real move (two fixes agree) is followed at once", d);
  t.reset();
  check(!t.valid(now), "TRK  reset (tag handled) -> no position", "cleared");
  now += 1000;
  t.update(at(1, 5), now);
  check(t.valid(now) && t.x() == 1.0f && t.y() == 5.0f, "TRK  after reset the next fix is taken directly", "(1, 5)");
  LocFix bad = at(4, 4);
  bad.valid = false;
  t.update(bad, now + 1000);
  check(t.x() == 1.0f, "TRK  invalid fix ignored", "unchanged");
  snprintf(d, sizeof d, "valid %d at +%lu s, %d at +%lu s", t.valid(now + LOC_FIX_MAX_AGE_MS),
           (unsigned long)(LOC_FIX_MAX_AGE_MS / 1000), t.valid(now + LOC_FIX_MAX_AGE_MS + 1000),
           (unsigned long)(LOC_FIX_MAX_AGE_MS / 1000 + 1));
  check(t.valid(now + LOC_FIX_MAX_AGE_MS) && !t.valid(now + LOC_FIX_MAX_AGE_MS + 1000),
        "TRK  position expires without new fixes", d);
}

static void testPacket() {
  printf("\n=== Radio packet ===\n");
  char d[200];
  snprintf(d, sizeof d, "%u bytes (anchor %u), anchors at offset %u", (unsigned)sizeof(TagRadioPacket),
           (unsigned)sizeof(RadioAnchor), (unsigned)offsetof(TagRadioPacket, anchors));
  check(sizeof(TagRadioPacket) == 108 && sizeof(RadioAnchor) == 11 && offsetof(TagRadioPacket, anchors) == 42 &&
            offsetof(TagRadioPacket, seq) == 12 && offsetof(TagRadioPacket, flags) == 22 &&
            offsetof(TagRadioPacket, xCm) == 34,
        "PKT  layout fixed (the anchor sketch has the same block)", d);
  TagRadioPacket p;
  memset(&p, 0, sizeof p);
  p.xCm = -1234;
  p.yCm = 32000;
  p.anchors[5].rangeCm = 65000;
  p.anchors[5].rssi = -71;
  uint8_t wire[sizeof p];
  memcpy(wire, &p, sizeof p);
  TagRadioPacket q;
  memcpy(&q, wire, sizeof q);
  check(q.xCm == -1234 && q.yCm == 32000 && q.anchors[5].rangeCm == 65000 && q.anchors[5].rssi == -71,
        "PKT  signed position and last anchor survive the copy", "round trip");
}

// 'k' calibration model: measured = a * true + b, fitted from 1-3 points.
static void testCal() {
  printf("\n=== Range calibration (k) ===\n");
  char d[200];
  {
    float t[3] = {3.0f}, m[3] = {4.2f}, a, b, rms;
    const bool ok = RangeCal::fit(t, m, 1, a, b, rms);
    snprintf(d, sizeof d, "a %.3f, b %+.2f m, 4.20 m -> %.2f m", a, b, RangeCal::apply(4.2f, a, b));
    check(ok && a == 1.0f && fabsf(b - 1.2f) < 1e-4f && fabsf(RangeCal::apply(4.2f, a, b) - 3.0f) < 1e-4f,
          "CAL  one point = offset (same as v1.1)", d);
  }
  {
    float t[3] = {1.5f, 5.0f}, m[3] = {1.05f * 1.5f + 0.9f, 1.05f * 5.0f + 0.9f}, a, b, rms;
    const bool ok = RangeCal::fit(t, m, 2, a, b, rms);
    const float back = RangeCal::apply(1.05f * 3.0f + 0.9f, a, b);
    snprintf(d, sizeof d, "a %.3f, b %+.3f m, fit error %.3f m; a 3.00 m range -> %.3f m", a, b, rms, back);
    check(ok && fabsf(a - 1.05f) < 1e-3f && fabsf(b - 0.9f) < 1e-3f && fabsf(back - 3.0f) < 1e-3f,
          "CAL  two points recover a known scale and offset", d);
  }
  {
    std::mt19937 rng(5);
    std::normal_distribution<float> N(0.0f, 0.05f);
    float t[3] = {1.5f, 3.0f, 5.0f}, m[3], a, b, rms;
    for (int i = 0; i < 3; i++) m[i] = 1.03f * t[i] + 1.1f + N(rng);
    const bool ok = RangeCal::fit(t, m, 3, a, b, rms);
    float worst = 0.0f;
    for (float x = 1.0f; x <= 6.01f; x += 0.5f) worst = std::max(worst, fabsf(RangeCal::apply(1.03f * x + 1.1f, a, b) - x));
    snprintf(d, sizeof d, "a %.3f, b %+.2f m, fit error %.3f m; worst corrected error 1-6 m: %.3f m", a, b, rms, worst);
    check(ok && worst < 0.1f, "CAL  three noisy points (5 cm noise) correct 1-6 m within 0.1 m", d);
  }
  {
    float t[3] = {1.5f, 5.0f}, m[3] = {2.0f, 9.0f}, a, b, rms;
    const bool ok = RangeCal::fit(t, m, 2, a, b, rms);
    snprintf(d, sizeof d, "slope would be 2.0 -> a %.2f, b %+.2f m (mean offset)", a, b);
    check(!ok && a == 1.0f && fabsf(b - 2.25f) < 1e-4f, "CAL  unbelievable slope -> offset only, reported", d);
  }
  {
    float t[3] = {3.0f, 3.5f}, m[3] = {4.0f, 4.7f}, a, b, rms;
    const bool ok = RangeCal::fit(t, m, 2, a, b, rms);
    snprintf(d, sizeof d, "points 0.5 m apart -> a %.2f, b %+.2f m", a, b);
    check(ok && a == 1.0f && fabsf(b - 1.1f) < 1e-4f, "CAL  points too close for a slope -> offset only", d);
  }
  {
    float t[3], m[3];
    uint8_t n = 0;
    n = RangeCal::addPoint(t, m, n, 3.0f, 4.0f);
    n = RangeCal::addPoint(t, m, n, 3.1f, 4.1f);          // same distance: replaces
    const bool replaced = n == 1 && t[0] == 3.1f && m[0] == 4.1f;
    n = RangeCal::addPoint(t, m, n, 1.5f, 2.4f);
    n = RangeCal::addPoint(t, m, n, 5.0f, 6.1f);
    n = RangeCal::addPoint(t, m, n, 4.6f, 5.7f);          // full: replaces the nearest (5.0)
    const bool full = n == 3 && t[0] == 3.1f && t[1] == 1.5f && t[2] == 4.6f;
    snprintf(d, sizeof d, "after 5 adds: %u points at %.1f, %.1f, %.1f m", (unsigned)n, t[0], t[1], t[2]);
    check(replaced && full, "CAL  points: same distance replaces, a 4th replaces the nearest", d);
  }
  {
    // 4 anchors with a typical ESP32 bias (offsets 0.8-2.0 m, scale 1.00-1.06):
    // the position with and without a 3-point calibration of each anchor.
    std::mt19937 rng(17);
    std::normal_distribution<float> N(0.0f, 1.0f);
    const float bias[4] = {1.2f, 0.8f, 2.0f, 1.5f}, scale[4] = {1.03f, 1.0f, 1.06f, 1.02f};
    float ca[4], cb[4];
    for (int k = 0; k < 4; k++) {
      float t[3] = {1.5f, 3.0f, 5.0f}, m[3], rms;
      for (int i = 0; i < 3; i++) m[i] = scale[k] * t[i] + bias[k] + 0.05f * N(rng);
      RangeCal::fit(t, m, 3, ca[k], cb[k], rms);
    }
    std::vector<float> raw, cal;
    for (float x = 0.5f; x <= 5.51f; x += 1.0f) {
      for (float y = 0.5f; y <= 5.51f; y += 1.0f) {
        LocRange r0[4], r1[4];
        for (int k = 0; k < 4; k++) {
          const float meas = scale[k] * hypotf(x - SQUARE[k].x, y - SQUARE[k].y) + bias[k] + 0.15f * N(rng);
          r0[k] = {SQUARE[k].x, SQUARE[k].y, meas, 0.3f};
          r1[k] = {SQUARE[k].x, SQUARE[k].y, RangeCal::apply(meas, ca[k], cb[k]), 0.3f};
        }
        LocFix f0, f1;
        LocSolver::solve(r0, 4, f0);
        LocSolver::solve(r1, 4, f1);
        raw.push_back(hypotf(f0.x - x, f0.y - y));
        cal.push_back(hypotf(f1.x - x, f1.y - y));
      }
    }
    snprintf(d, sizeof d, "6 x 6 m room, 36 spots: uncalibrated mean %.2f m, calibrated mean %.2f m (95%% %.2f m)",
             mean(raw), mean(cal), pct(cal, 0.95f));
    check(mean(raw) > 0.8f && mean(cal) < 0.3f, "CAL  calibrating each anchor removes the FTM bias from the position", d);
  }
}

int main() {
  testSsid();
  testFilter();
  testHeight();
  testSolver();
  testPipeline();
  testTracker();
  testPacket();
  testCal();
  printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}
