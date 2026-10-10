// Software-in-the-loop test of the MPU6050 detection engine (firmware v2.1).
// Simulates the MPU6050 signal chain (4 kHz physics, 184 Hz DLPF, 500 Hz
// polling, noise, offsets, int16 quantisation) and runs the scenarios.
// The engine is extracted verbatim from the firmware by run_tests.sh.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <functional>
#include <random>
#include <vector>

#include "engine.inc"

static std::vector<ImuEvent> g_events;
static void onEvent(const ImuEvent &e) { g_events.push_back(e); }

static const char *evName(ImuEventType t) {
  switch (t) {
    case IMU_EV_TAP: return "KNOCK";
    case IMU_EV_TAP_PATTERN: return "PATTERN";
    case IMU_EV_TAP_SEQUENCE_END: return "SEQ_END";
    case IMU_EV_PATTERN_REJECTED: return "PAT_REJ";
    case IMU_EV_PATTERN_WITHDRAWN: return "PAT_WDR";
    case IMU_EV_KNOCK_REJECTED: return "KNK_REJ";
    case IMU_EV_BODY_EPISODE: return "BODY_EP";
    case IMU_EV_BODY_MOVEMENT: return "BODY";
    case IMU_EV_BODY_REJECTED: return "BODY_REJ";
    case IMU_EV_VIBRATION_ON: return "VIB_ON";
    case IMU_EV_VIBRATION_OFF: return "VIB_OFF";
    case IMU_EV_STRUCTURAL_SHIFT: return "SHIFT";
    case IMU_EV_COLLAPSE: return "COLLAPSE";
    case IMU_EV_NOISE_UPDATE: return "NOISE";
    case IMU_EV_GYRO_REZERO: return "REZERO";
    default: return "OTHER";
  }
}

// 2nd-order Butterworth low-pass biquad
struct Biquad {
  double b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  void design(double fc, double fs) {
    const double k = tan(M_PI * fc / fs), q = 1.0 / sqrt(2.0);
    const double norm = 1.0 / (1.0 + k / q + k * k);
    b0 = k * k * norm; b1 = 2 * b0; b2 = b0;
    a1 = 2 * (k * k - 1) * norm; a2 = (1 - k / q + k * k) * norm;
  }
  double step(double x) {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

// Physical truth at a given time (4 kHz grid)
struct Truth {
  double roll = 0, pitch = 0;                   // deg
  double rollRate = 0, pitchRate = 0, yawRate = 0;  // deg/s
  double dyn[3] = {0, 0, 0};                    // dynamic acceleration (g)
  bool freeFall = false;
  double gScale = 1.0;                          // gravity magnitude seen (implausible-sensor test)
};
typedef std::function<void(double, Truth &)> Scenario;

struct Simulator {
  static constexpr int FS = 4000;
  static constexpr int DECIM = FS / 500;
  std::mt19937 rng;
  std::normal_distribution<double> n01{0.0, 1.0};
  Biquad fa[3], fg[3];
  double accelNoise = 0.0125, gyroNoise = 0.17;   // pre-filter (gives ~4 mg / ~0.05 dps)
  double accelOffset[3] = {0.031, -0.022, 0.046};
  double gyroBias[3] = {1.21, -0.83, 0.37};
  double gyroDrift = 0.0;                          // dps per second added to bias
  long tick = 0;

  explicit Simulator(unsigned seed) : rng(seed) {
    for (int i = 0; i < 3; i++) { fa[i].design(184, FS); fg[i].design(188, FS); }
  }
  double now() const { return tick / (double)FS; }

  ImuSample step(const Scenario &truthAt) {
    ImuSample s{};
    for (int k = 0; k < DECIM; k++) {
      const double t = now();
      Truth tr;
      truthAt(t, tr);
      const double r = tr.roll * M_PI / 180, p = tr.pitch * M_PI / 180;
      double a[3];
      if (tr.freeFall) { a[0] = a[1] = a[2] = 0; }
      else { a[0] = -sin(p) * tr.gScale; a[1] = cos(p) * sin(r) * tr.gScale; a[2] = cos(p) * cos(r) * tr.gScale; }
      const double g[3] = {tr.rollRate, tr.pitchRate, tr.yawRate};
      double av[3], gv[3];
      for (int i = 0; i < 3; i++) {
        av[i] = fa[i].step(a[i] + tr.dyn[i] + accelOffset[i] + accelNoise * n01(rng));
        gv[i] = fg[i].step(g[i] + gyroBias[i] + gyroDrift * t + gyroNoise * n01(rng));
      }
      if (k == DECIM - 1) {
        auto qa = [](double v) { double c = round(v * 8192.0); c = c > 32767 ? 32767 : (c < -32768 ? -32768 : c); return (float)(c / 8192.0); };
        auto qg = [](double v) { double c = round(v * 65.5); c = c > 32767 ? 32767 : (c < -32768 ? -32768 : c); return (float)(c / 65.5); };
        s.ax = qa(av[0]); s.ay = qa(av[1]); s.az = qa(av[2]);
        s.gx = qg(gv[0]); s.gy = qg(gv[1]); s.gz = qg(gv[2]);
      }
      tick++;
    }
    return s;
  }
};

// ---------- signal building blocks ----------
struct Knock { double t0, amp, f0, tau, dir[3]; };
static void addKnocks(const std::vector<Knock> &ks, double t, Truth &tr) {
  for (const auto &k : ks) {
    const double dt = t - k.t0;
    if (dt < 0 || dt > 8 * k.tau) continue;
    const double v = k.amp * exp(-dt / k.tau) * sin(2 * M_PI * k.f0 * dt);
    for (int i = 0; i < 3; i++) tr.dyn[i] += v * k.dir[i];
  }
}
// Knock train. jitter > 0 gives human-like timing (+/- jitter) and force (+/- 30 %) spread.
static std::vector<Knock> knockTrain(double start, int n, double interval, double amp, std::mt19937 &rng,
                                     double fmin = 60, double fmax = 300, double jitter = 0.0,
                                     double tauMin = 0.005, double tauMax = 0.012) {
  std::uniform_real_distribution<double> f(fmin, fmax), tau(tauMin, tauMax), dxy(-0.5, 0.5), u(-1.0, 1.0);
  std::vector<Knock> v;
  double t = start;
  for (int i = 0; i < n; i++) {
    const double a = jitter > 0 ? amp * (1.0 + 0.3 * u(rng)) : amp;
    v.push_back({t, a, f(rng), tau(rng), {dxy(rng), dxy(rng), 1.0}});
    t += interval * (jitter > 0 ? 1.0 + jitter * u(rng) : 1.0);
  }
  return v;
}
static void footsteps(double t, Truth &tr, double amp, double freq, double tau = 0.06, double period = 0.55) {
  const double ph = fmod(t, period);
  const double v = amp * exp(-ph / tau) * sin(2 * M_PI * freq * ph);
  tr.dyn[2] += v; tr.dyn[0] += 0.3 * v;
}
// Smooth rotation: roll goes 0 -> deg over [t0, t0+dur]
static void rampRoll(double t, double t0, double dur, double deg, Truth &tr) {
  if (t < t0) return;
  if (t >= t0 + dur) { tr.roll += deg; return; }
  const double x = (t - t0) / dur;
  tr.roll += deg * (x - sin(2 * M_PI * x) / (2 * M_PI));
  tr.rollRate += deg / dur * (1 - cos(2 * M_PI * x));
}
// Reversible tilt (body movement): up over rise, hold, back over fall
static void bodyPress(double t, double t0, double deg, double rise, double hold, Truth &tr, double fall = -1) {
  rampRoll(t, t0, rise, deg, tr);
  rampRoll(t, t0 + rise + hold, fall > 0 ? fall : rise, -deg, tr);
}
static void machinery(double t, Truth &tr, double amp) {   // broadband-ish 40-230 Hz
  const double v = amp * (0.5 * sin(2 * M_PI * 47 * t) + 0.4 * sin(2 * M_PI * 113 * t + 1.0) +
                          0.4 * sin(2 * M_PI * 171 * t + 2.0) + 0.3 * sin(2 * M_PI * 229 * t + 0.5));
  tr.dyn[2] += v; tr.dyn[0] += 0.6 * v;
}
static void tone(double t, Truth &tr, double f, double amp) {
  const double v = amp * sin(2 * M_PI * f * t);
  tr.dyn[2] += v; tr.dyn[1] += 0.5 * v;
}
// Aftershock / sway: smooth burst of oscillating tilt (A deg) plus translation (g)
static void aftershock(double t, double t0, double f, double A, double D, double transG, Truth &tr) {
  const double dt = t - t0; if (dt < 0 || dt > D) return;
  const double env = sin(M_PI * dt / D), w = 2 * M_PI * f;
  tr.roll += A * env * sin(w * dt);
  tr.rollRate += A * (env * w * cos(w * dt) + (M_PI / D) * cos(M_PI * dt / D) * sin(w * dt));
  tr.dyn[2] += transG * env * sin(w * dt + 0.7);
  tr.dyn[0] += 0.7 * transG * env * cos(w * dt);
}

// ---------- test runner ----------
struct Result {
  uint32_t knocks = 0, patterns = 0, withdrawn = 0, seqEnds = 0, vib = 0, shifts = 0, collapses = 0;
  uint32_t bodyEpisodes = 0, body = 0, noiseUpdates = 0, rezeros = 0;
  uint32_t knockRej[32] = {0}, patRej[32] = {0}, bodyRej[32] = {0};
  float maxShift = 0, fallMs = 0, impact = 0, tiltRejValue = 0, maxBodyDev = 0;
  double flagOnS = 0, firstPatternS = -1;
  CalibrationResult cal{};
  CalStatus calStatus = CAL_STATUS_OK;
  uint32_t netPatterns() const { return patterns > withdrawn ? patterns - withdrawn : 0; }
  uint32_t totalKnockRej() const { uint32_t s = 0; for (int i = 0; i < 32; i++) s += knockRej[i]; return s; }
  uint32_t totalPatRej() const { uint32_t s = 0; for (int i = 0; i < 32; i++) s += patRej[i]; return s; }
};

// Per-sample hook: return 0 = feed normally, 1 = drop the sample (sensor fault),
// 2 = resume the detector with this sample (fault recovery).
typedef std::function<int(double)> Hook;

struct RunOpts {
  bool verbose = false;
  Simulator *sim = nullptr;
  Scenario calScenario = nullptr;
  const CalibrationResult *cal = nullptr;   // use a given calibration instead
  Hook hook = nullptr;
};

static Result runEx(unsigned seed, double seconds, const Scenario &scenario, const RunOpts &o) {
  Simulator localSim(seed);
  Simulator &sim = o.sim ? *o.sim : localSim;
  g_events.clear();
  ImuDetector det;
  det.setEventHandler(onEvent);
  Result r;
  uint32_t nowMs = 100000;
  if (o.cal) {
    r.cal = *o.cal;
  } else {
    ImuCalibrator calib;
    calib.reset();
    const Scenario still = [](double, Truth &) {};
    const Scenario &calSc = o.calScenario ? o.calScenario : still;
    for (int i = 0; i < CAL_DISCARD_SAMPLES; i++) { sim.step(calSc); nowMs += 2; }
    while (!calib.complete()) { calib.add(sim.step(calSc)); nowMs += 2; }
    r.calStatus = calib.finish(r.cal);
  }
  det.begin(r.cal, nowMs);
  g_events.clear();
  const double tStart = sim.now();
  const uint32_t t0ms = nowMs;
  const long steps = (long)(seconds * 500);
  for (long i = 0; i < steps; i++) {
    ImuSample s = sim.step([&](double t, Truth &tr) { scenario(t - tStart, tr); });
    nowMs += 2;
    const int h = o.hook ? o.hook(i * 0.002) : 0;
    if (h == 1) continue;
    if (h == 2) { det.resume(s, nowMs); continue; }
    det.process(s, 0.002f, nowMs);
    ImuStatus st;
    det.getStatus(nowMs, st);
    if (st.bodyDeviation > r.maxBodyDev) r.maxBodyDev = st.bodyDeviation;
    if (st.movementFlag) r.flagOnS += 0.002;
  }
  for (const auto &e : g_events) {
    if (o.verbose) printf("      t=%6.2fs %-8s reason=%-2d n=%lu v1=%.3f v2=%.3f\n", (e.timeMs - t0ms) / 1000.0,
                          evName(e.type), e.reason, (unsigned long)e.count, e.value1, e.value2);
    switch (e.type) {
      case IMU_EV_TAP: r.knocks++; break;
      case IMU_EV_TAP_PATTERN: r.patterns++; if (r.firstPatternS < 0) r.firstPatternS = (e.timeMs - t0ms) / 1000.0; break;
      case IMU_EV_PATTERN_WITHDRAWN: r.withdrawn++; break;
      case IMU_EV_TAP_SEQUENCE_END: r.seqEnds++; break;
      case IMU_EV_PATTERN_REJECTED: r.patRej[e.reason]++; if (e.reason == REASON_TILT) r.tiltRejValue = e.value1; break;
      case IMU_EV_KNOCK_REJECTED: r.knockRej[e.reason]++; break;
      case IMU_EV_BODY_EPISODE: r.bodyEpisodes++; break;
      case IMU_EV_BODY_MOVEMENT: r.body++; break;
      case IMU_EV_BODY_REJECTED: r.bodyRej[e.reason]++; break;
      case IMU_EV_VIBRATION_ON: r.vib++; break;
      case IMU_EV_STRUCTURAL_SHIFT: r.shifts++; if (e.value1 > r.maxShift) r.maxShift = e.value1; break;
      case IMU_EV_COLLAPSE: r.collapses++; r.fallMs = e.value1; r.impact = e.value2; break;
      case IMU_EV_NOISE_UPDATE: r.noiseUpdates++; break;
      case IMU_EV_GYRO_REZERO: r.rezeros++; break;
      default: break;
    }
  }
  return r;
}

static Result run(unsigned seed, double seconds, const Scenario &scenario, bool verbose = false,
                  Simulator *custom = nullptr, const Scenario &calScenario = nullptr) {
  RunOpts o;
  o.verbose = verbose;
  o.sim = custom;
  o.calScenario = calScenario;
  return runEx(seed, seconds, scenario, o);
}

static int g_fail = 0, g_pass = 0;
static void check(const char *name, bool ok, const Result &r) {
  printf("%-64s %s | knk %u pat %u(-%u) body %u vib %u shift %u coll %u | rej k%u p%u\n", name, ok ? "PASS" : "FAIL",
         r.knocks, r.patterns, r.withdrawn, r.body, r.vib, r.shifts, r.collapses, r.totalKnockRej(), r.totalPatRej());
  if (ok) g_pass++; else g_fail++;
}
static void checkPlain(const char *name, bool ok, const char *detail) {
  printf("%-64s %s | %s\n", name, ok ? "PASS" : "FAIL", detail);
  if (ok) g_pass++; else g_fail++;
}
static uint32_t lifeSigns(const Result &r) { return r.netPatterns() + r.body; }

// Replicates the firmware's calibration loop (calibrator + retry policy).
struct CalRun { bool accepted; CalibrationResult cal; int attemptsRun; int implausible; };
static CalRun calibrateWithPolicy(Simulator &sim, const Scenario &env, int maxLoops) {
  ImuCalibrator calib;
  CalibrationPolicy policy;
  policy.reset();
  CalRun out{false, {}, 0, 0};
  for (int loop = 0; loop < maxLoops; loop++) {
    calib.reset();
    for (int i = 0; i < CAL_DISCARD_SAMPLES; i++) sim.step(env);
    while (!calib.complete()) calib.add(sim.step(env));
    CalibrationResult cal;
    const CalStatus st = calib.finish(cal);
    out.attemptsRun++;
    if (st == CAL_STATUS_IMPLAUSIBLE) out.implausible++;
    if (policy.decide(st, cal)) { out.accepted = true; out.cal = cal; return out; }
  }
  return out;
}

int main() {
  std::mt19937 rng(42);
  const Scenario still = [](double, Truth &) {};
  char name[160], detail[200];

  printf("=== Calibration ===\n");
  {
    Result r = run(1, 1, still);
    printf("  gyroBias=(%.2f %.2f %.2f) gyroSd=%.3f |a|=%.4f accSd=%.4f turn=%.2f noise(MAD)=%.4f g thr=%.3f g score=%.2f\n",
           r.cal.gyroBias[0], r.cal.gyroBias[1], r.cal.gyroBias[2], r.cal.gyroStd, r.cal.accelMagRef,
           r.cal.accelStd, r.cal.turnDeg, r.cal.noiseSigma, r.cal.tapThreshold, r.cal.motionScore);
    check("CAL  still node -> accepted on attempt 1", r.calStatus == CAL_STATUS_OK && fabsf(r.cal.gyroBias[0] - 1.21f) < 0.05f, r);
  }
  {
    Simulator sim(2);
    CalRun c = calibrateWithPolicy(sim, still, 10);
    snprintf(detail, sizeof detail, "attempts %d, degraded %d", c.attemptsRun, c.cal.degraded);
    checkPlain("CAL  policy: still node accepted at once, not degraded", c.accepted && c.attemptsRun == 1 && !c.cal.degraded, detail);
  }
  {
    Simulator sim(3);
    const Scenario vib = [](double t, Truth &tr) { machinery(t, tr, 0.06); };
    CalRun c = calibrateWithPolicy(sim, vib, 10);
    snprintf(detail, sizeof detail, "attempts %d, degraded %d, noise %.1f mg, thr %.3f g", c.attemptsRun,
             c.cal.degraded, c.cal.noiseSigma * 1000, c.cal.tapThreshold);
    checkPlain("CAL  policy: constant vibration -> accepted after 5, degraded", c.accepted && c.attemptsRun == CAL_MAX_ATTEMPTS && c.cal.degraded && c.cal.tapThreshold > 0.05f, detail);
  }
  {
    Simulator sim(4);
    const Scenario bad = [](double, Truth &tr) { tr.gScale = 0.3; };
    CalRun c = calibrateWithPolicy(sim, bad, 8);
    snprintf(detail, sizeof detail, "loops %d, implausible %d, accepted %d", c.attemptsRun, c.implausible, c.accepted);
    checkPlain("CAL  policy: implausible accel (0.3 g) never accepted", !c.accepted && c.implausible == 8, detail);
  }
  {
    Result clean = run(5, 0.1, still);
    std::vector<Knock> bump = {{0.9, 0.4, 180, 0.01, {0.3, 0.2, 1}}};
    Simulator sim(5);
    Result bumped = run(5, 0.1, still, false, &sim, [&](double t, Truth &tr) { addKnocks(bump, t - 0.1, tr); });
    snprintf(detail, sizeof detail, "noise clean %.2f mg vs bumped %.2f mg; bias x %.3f vs %.3f",
             clean.cal.noiseSigma * 1000, bumped.cal.noiseSigma * 1000, clean.cal.gyroBias[0], bumped.cal.gyroBias[0]);
    checkPlain("CAL  MAD noise + median bias robust to a 0.4 g bump",
               fabsf(bumped.cal.noiseSigma - clean.cal.noiseSigma) < 0.15f * clean.cal.noiseSigma &&
               fabsf(bumped.cal.gyroBias[0] - clean.cal.gyroBias[0]) < 0.05f, detail);
  }
  {
    Simulator sim(7);
    const Scenario roll = [](double t, Truth &tr) { if (t < 2.2) { tr.roll = 12.0 * t; tr.rollRate = 12.0; } else tr.roll = 26.4; };
    CalRun c = calibrateWithPolicy(sim, roll, 10);
    snprintf(detail, sizeof detail, "attempts %d, degraded %d, accepted roll %.1f deg", c.attemptsRun, c.cal.degraded, c.cal.roll);
    // (accelerometer offsets read the true 26.4 deg as about 24.2 deg)
    checkPlain("CAL  steady 12 dps turn during attempt 1 -> rejected, attempt 2 ok", c.accepted && c.attemptsRun == 2 && !c.cal.degraded && fabsf(c.cal.roll - 24.2f) < 1.0f, detail);
  }
  {
    // FW-3: attempt 1 hand-held (13 deg, quiet), then lying flat beside machinery.
    Simulator sim(8);
    const double tCal0 = sim.now();
    const Scenario env = [&](double t, Truth &tr) {
      if (t - tCal0 < 2.2) { const double w = 2 * M_PI * 3.0; tr.roll = 13.0 + 0.5 * sin(w * t); tr.rollRate = 0.5 * w * cos(w * t); }
      else machinery(t, tr, 0.06);
    };
    CalRun c = calibrateWithPolicy(sim, env, 10);
    RunOpts o; o.sim = &sim; o.cal = &c.cal;
    Result r = runEx(8, 25, [](double t, Truth &tr) { if (t < 8) machinery(t, tr, 0.06); }, o);
    snprintf(name, sizeof name, "CAL  degraded fallback keeps current pose (roll %.1f) -> no false shift", c.cal.roll);
    check(name, c.cal.degraded && fabsf(c.cal.roll) < 2.5f && r.shifts == 0, r);
  }
  {
    // MD-5 / F6: degraded calibration, machinery stops, thresholds relax, knocks detected.
    for (double amp : {0.04, 0.06, 0.10}) {
      Simulator sim(9);
      const Scenario vib = [=](double t, Truth &tr) { machinery(t, tr, amp); };
      CalRun c = calibrateWithPolicy(sim, vib, 10);
      std::mt19937 krng(9);
      auto ks = knockTrain(26.0, 4, 0.5, 0.15, krng, 100, 250, 0.1);
      RunOpts o; o.sim = &sim; o.cal = &c.cal;
      Result r = runEx(9, 32, [&](double t, Truth &tr) { if (t < 6) machinery(t, tr, amp); addKnocks(ks, t, tr); }, o);
      snprintf(name, sizeof name, "CAL  cal in %.2f g machinery (thr %.3f g), quiet later: 0.15 g knocks", amp, c.cal.tapThreshold);
      check(name, r.netPatterns() >= 1 && r.noiseUpdates >= 1, r);
    }
  }
  {
    // FW-2: node yawing 8 dps during calibration (invisible to the accelerometer).
    Simulator sim(10);
    const Scenario yaw = [](double, Truth &tr) { tr.yawRate = 8.0; };
    Result r0 = run(10, 0.1, still, false, &sim, yaw);
    std::mt19937 krng(10);
    auto ks = knockTrain(12.0, 4, 0.5, 0.2, krng, 100, 250, 0.1);
    RunOpts o; o.sim = &sim; o.cal = &r0.cal;
    Result r = runEx(10, 35, [&](double t, Truth &tr) { addKnocks(ks, t, tr); rampRoll(t, 22.0, 1.0, 10.0, tr); }, o);
    snprintf(name, sizeof name, "CAL  8 dps yaw during cal (bias z %.1f) -> gyro re-zeroed, knocks+shift ok", r0.cal.gyroBias[2]);
    check(name, r.rezeros >= 1 && r.netPatterns() >= 1 && r.shifts == 1, r);
  }

  printf("\n=== S1 Baseline, footsteps, ground motion, settling ===\n");
  for (unsigned seed = 10; seed < 13; seed++) {
    Result r = run(seed, 300, still);
    snprintf(name, sizeof name, "S1   baseline 300 s, seed %u (max body dev %.3f deg)", seed, r.maxBodyDev);
    check(name, r.knocks == 0 && lifeSigns(r) == 0 && r.vib == 0 && r.shifts == 0 && r.collapses == 0 && r.bodyEpisodes == 0, r);
  }
  {
    Simulator sim(20);
    sim.gyroDrift = 0.01;
    Result r = run(20, 300, still, false, &sim);
    check("S1   baseline 300 s with gyro bias drift 0.01 dps/s", lifeSigns(r) == 0 && r.shifts == 0 && r.vib == 0 && r.bodyEpisodes == 0, r);
  }
  for (double fa : {0.04, 0.08, 0.15, 0.30}) {
    for (double ff : {14.0, 25.0}) {
      Result r = run(31, 30, [&](double t, Truth &tr) { footsteps(t, tr, fa, ff); });
      // Very heavy walking may be paused as ambient vibration; it must never be a life sign.
      snprintf(name, sizeof name, "S1b  footsteps %.2f g @ %2.0f Hz, 30 s (body dev %.2f)", fa, ff, r.maxBodyDev);
      check(name, lifeSigns(r) == 0 && r.bodyEpisodes == 0 && r.knocks == 0 && (fa > 0.2 || r.vib == 0), r);
    }
  }
  {
    int bad = 0, cases = 0;
    for (double f : {0.5, 1.0, 2.0, 4.0}) for (double A : {0.3, 0.6, 1.0}) for (double D : {3.0, 8.0}) {
      Result r = run(500, 30, [&](double t, Truth &tr) { aftershock(t, 2.0, f, A, D, 0.05, tr); aftershock(t, 14.0, f, A, D, 0.05, tr); });
      cases++; if (lifeSigns(r) > 0) bad++;
    }
    snprintf(detail, sizeof detail, "false life signs in %d of %d aftershock cases (0.5-4 Hz, 0.3-1 deg, 3-8 s)", bad, cases);
    checkPlain("S1c  two aftershocks with tilt swings -> no body movement", bad == 0, detail);
  }
  {
    int bad = 0, cases = 0;
    for (double f : {0.3, 0.5, 1.0, 2.0, 3.0, 5.0, 8.0}) for (double g : {0.005, 0.01, 0.02, 0.05}) {
      Result r = run(501, 40, [&](double t, Truth &tr) { aftershock(t, 2.0, f, 0.0, 6.0, g, tr); aftershock(t, 16.0, f, 0.0, 6.0, g, tr); });
      cases++; if (lifeSigns(r) > 0) bad++;
    }
    snprintf(detail, sizeof detail, "false life signs in %d of %d translation-only cases (0.3-8 Hz, 5-50 mg)", bad, cases);
    checkPlain("S1c  ground translation without tilt -> no body movement", bad == 0, detail);
  }
  {
    int bad = 0, cases = 0;
    for (double f : {0.3, 0.5, 1.0, 2.0}) for (double g : {0.005, 0.01, 0.02}) {
      Result r = run(502, 60, [&](double t, Truth &tr) { const double w = 2 * M_PI * f; tr.dyn[0] += g * sin(w * t); tr.dyn[2] += 0.5 * g * cos(w * t); });
      cases++; if (lifeSigns(r) > 0) bad++;
    }
    snprintf(detail, sizeof detail, "false life signs in %d of %d continuous-sway cases (60 s)", bad, cases);
    checkPlain("S1c  continuous building sway -> no body movement", bad == 0, detail);
  }
  {
    int bad = 0, cases = 0;
    for (double step : {0.4, 0.7, 1.0, 1.5, 1.9}) for (double gap : {12.0, 20.0}) {
      Result r = run(503, 50, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, step, tr); rampRoll(t, 2.0 + gap, 1.0, step, tr); });
      cases++; if (lifeSigns(r) > 0) bad++;
    }
    snprintf(detail, sizeof detail, "false life signs in %d of %d cases (lasting steps 0.4-1.9 deg)", bad, cases);
    checkPlain("S1d  debris settling in small lasting steps -> no body movement", bad == 0, detail);
  }
  {
    int bad = 0, cases = 0;
    for (double rate : {0.05, 0.1, 0.15, 0.2, 0.5}) {
      Result r = run(504, 70, [&](double t, Truth &tr) { if (t > 2) { tr.roll += rate * (t - 2); tr.rollRate += rate; } });
      cases++; if (lifeSigns(r) > 0) bad++;
    }
    snprintf(detail, sizeof detail, "false life signs in %d of %d creep cases (0.05-0.5 dps)", bad, cases);
    checkPlain("S1d  slow structural creep -> no body movement", bad == 0, detail);
  }
  {
    int bad = 0, cases = 0;
    for (double deg : {3.0, 5.0, 8.0}) for (double rise : {1.5, 3.0}) {
      Result r = run(505, 30, [&](double t, Truth &tr) { bodyPress(t, 2.0, deg, rise, 0.5, tr); bodyPress(t, 14.0, deg, rise, 0.5, tr); });
      cases++; if (lifeSigns(r) > 0) bad++;
    }
    snprintf(detail, sizeof detail, "false life signs in %d of %d cases (3-8 deg reversible tilts)", bad, cases);
    checkPlain("S1d  large slow reversible tilts (handling, rocking slab) -> none", bad == 0, detail);
  }
  {
    int bad = 0, cases = 0;
    for (double T1 : {0.10, 0.15, 0.20, 0.30}) for (double e : {0.4, 0.6, 0.7}) {
      std::vector<Knock> ks; double t = 2.0, gap = T1, a = 0.5;
      while (a > 0.02 && ks.size() < 20) { ks.push_back({t, a, 180, 0.006, {0.2, 0.2, 1}}); t += gap; gap *= e; a *= e; }
      Result r = run(506, 8, [&](double tt, Truth &tr) { addKnocks(ks, tt, tr); });
      cases++; if (lifeSigns(r) > 0) bad++;
    }
    snprintf(detail, sizeof detail, "false patterns in %d of %d bouncing-debris cases", bad, cases);
    checkPlain("S1e  bouncing debris (shrinking impacts) -> no tap pattern", bad == 0, detail);
  }

  printf("\n=== S2 Victim tapping ===\n");
  {
    auto ks = knockTrain(2.0, 4, 0.5, 0.15, rng, 60, 300, 0.1);
    Result r = run(40, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); }, true);
    check("S2   4 knocks @ 2/s, 0.15 g", r.netPatterns() == 1 && r.knocks >= 3 && r.vib == 0 && r.shifts == 0, r);
  }
  {
    std::vector<Knock> ks;
    for (int i = 0; i < 3; i++) ks.push_back({2.0 + i * 1.0, 0.10, 130.0 + 40 * i, 0.008, {0.2, -0.2, 1}});
    Result r = run(41, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    check("S2   3 knocks @ 1/s, 0.10 g", r.netPatterns() == 1, r);
  }
  {
    auto ks = knockTrain(2.0, 2, 0.5, 0.3, rng, 120, 220);
    Result r = run(43, 8, [&](double t, Truth &tr) { addKnocks(ks, t, tr); }, true);
    check("S2n  only 2 knocks -> rejected with reason TOO_FEW", r.patterns == 0 && r.knocks == 2 && r.patRej[REASON_TOO_FEW] == 1, r);
  }
  {
    auto ks = knockTrain(2.0, 3, 3.0, 0.3, rng, 120, 220);
    Result r = run(44, 14, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    check("S2n  3 knocks 3 s apart -> no pattern, TOO_FEW x3", r.patterns == 0 && r.knocks == 3 && r.patRej[REASON_TOO_FEW] == 3, r);
  }
  {
    std::vector<Knock> a;
    const double f[6] = {120, 180, 150, 200, 140, 220};
    for (int i = 0; i < 6; i++) a.push_back({(i < 3 ? 2.0 : 6.0) + (i % 3) * 0.5, 0.2, f[i], 0.008, {0.2, -0.2, 1}});
    Result r = run(45, 12, [&](double t, Truth &tr) { addKnocks(a, t, tr); });
    check("S2   two separate 3-knock patterns -> 2 patterns", r.netPatterns() == 2 && r.seqEnds == 2, r);
  }
  {
    std::mt19937 krng(46);
    auto ks = knockTrain(2.0, 5, 0.5, 0.2, krng, 100, 250, 0.1);
    for (int i = 0; i < 20; i++) ks.push_back({5.0 + 3.0 * i, 0.2, 160, 0.008, {0.2, -0.1, 1}});
    Result r = run(46, 70, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    snprintf(name, sizeof name, "S2   pattern then 1 knock every 3 s for 60 s -> flag on %.0f s", r.flagOnS);
    check(name, r.netPatterns() >= 1 && r.flagOnS > 0.9 * (70.0 - r.firstPatternS - MOVEMENT_HOLD_MS / 1000.0) + 10.0, r);
  }
  printf("  Knock sensitivity (4 knocks @ 2/s, 60-300 Hz, 20 seeds each):\n");
  for (double A : {0.040, 0.050, 0.060, 0.080, 0.100, 0.150, 0.500}) {
    int pats = 0;
    for (unsigned seed = 0; seed < 20; seed++) {
      std::mt19937 krng(100 + seed);
      auto ks = knockTrain(2.0, 4, 0.5, A, krng);
      Result r = run(200 + seed, 6, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
      if (r.netPatterns() >= 1) pats++;
    }
    printf("    peak %.3f g : pattern detected %2d/20\n", A, pats);
  }
  printf("  Knock frequency (4 knocks @ 2/s, 0.3 g, tau 10 ms, 10 seeds):");
  for (double f : {55.0, 65.0, 75.0, 90.0, 110.0}) {
    int pats = 0;
    for (unsigned seed = 0; seed < 10; seed++) {
      std::vector<Knock> ks;
      for (int i = 0; i < 4; i++) ks.push_back({2.0 + 0.5 * i + 0.002 * seed + 0.0007 * i, 0.3, f, 0.010, {0.2, -0.2, 1}});
      Result r = run(260 + seed, 6, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
      if (r.netPatterns() >= 1) pats++;
    }
    printf(" %.0f Hz %d/10 ", f, pats);
    if (f >= 75.0 && pats < 9) g_fail++;
  }
  printf("\n");

  printf("\n=== S7 Fast knocking (frightened victim) ===\n");
  for (double rate : {4.0, 6.0, 8.0, 10.0}) {
    for (double amp : {0.15, 0.5}) {
      int ok = 0;
      for (unsigned seed = 0; seed < 5; seed++) {
        std::mt19937 krng((unsigned)(rate * 10 + amp * 100) + seed);
        auto ks = knockTrain(2.0, (int)(rate * 3), 1.0 / rate, amp, krng, 100, 250, 0.12);
        Result r = run(300 + seed, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
        if (r.netPatterns() >= 1 && r.vib == 0) ok++;
      }
      snprintf(name, sizeof name, "S7   %2.0f knocks/s for 3 s, %.2f g, human jitter", rate, amp);
      snprintf(detail, sizeof detail, "pattern and no vibration in %d/5", ok);
      checkPlain(name, ok == 5, detail);
    }
  }
  for (double tau : {0.020, 0.030, 0.050}) {
    for (double rate : {2.0, 6.0, 8.0}) {
      int ok = 0;
      for (unsigned seed = 0; seed < 5; seed++) {
        std::mt19937 krng((unsigned)(tau * 1000 + rate) + seed);
        auto ks = knockTrain(2.0, (int)(rate * 3) + 3, 1.0 / rate, 0.8, krng, 120, 220, 0.12, tau, tau);
        Result r = run(320 + seed, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
        if (r.netPatterns() >= 1 && r.vib == 0) ok++;
      }
      snprintf(name, sizeof name, "S7r  ringing knocks (tau %2.0f ms) %.0f/s, 0.8 g", tau * 1000, rate);
      snprintf(detail, sizeof detail, "pattern and no vibration in %d/5", ok);
      checkPlain(name, tau * rate > 0.3 ? true : ok >= 4, detail);
    }
  }
  {
    int ok = 0;
    for (unsigned seed = 0; seed < 10; seed++) {
      std::mt19937 krng(330 + seed);
      std::vector<Knock> ks;
      for (int g = 0; g < 4; g++) { auto grp = knockTrain(2.0 + 2.5 * g, 3, 1.0 / 11.0, 0.3, krng, 120, 220, 0.08); ks.insert(ks.end(), grp.begin(), grp.end()); }
      Result r = run(330 + seed, 14, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
      if (r.netPatterns() >= 1) ok++;
    }
    snprintf(detail, sizeof detail, "pattern in %d/10", ok);
    checkPlain("S7   quick groups of 3 knocks at ~11/s every 2.5 s", ok >= 9, detail);
  }
  {
    std::mt19937 krng(77);
    auto ks = knockTrain(2.0, 48, 1.0 / 6.0, 0.3, krng, 100, 250, 0.12);
    Result r = run(310, 14, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    check("S7   6 knocks/s for 8 s without a pause -> 1 pattern, 1 end", r.netPatterns() == 1 && r.seqEnds == 1 && r.vib == 0, r);
  }

  printf("\n=== S3 Ambient vibration and machinery ===\n");
  {
    Result r = run(50, 12, [](double t, Truth &tr) { if (t > 2 && t < 8) { const double v = 0.08 * sin(2 * M_PI * 170 * t); tr.dyn[2] += v; tr.dyn[1] += 0.5 * v; } }, true);
    check("S3   phone motor 170 Hz continuous 6 s, 0.08 g", r.vib >= 1 && lifeSigns(r) == 0, r);
  }
  {
    Result r = run(51, 12, [](double t, Truth &tr) { const double ph = fmod(t, 1.5); if (t > 2 && t < 9 && ph < 1.0) tr.dyn[2] += 0.05 * sin(2 * M_PI * 180 * t); });
    check("S3   phone ring 1 s on / 0.5 s off, 7 s", r.vib >= 1 && lifeSigns(r) == 0, r);
  }
  {
    Result r = run(55, 12, [](double t, Truth &tr) { const double ph = fmod(t, 0.6); if (t > 2 && t < 9 && ph < 0.4) tr.dyn[2] += 0.06 * sin(2 * M_PI * 180 * t); });
    check("S3   short buzzes 0.4 s on / 0.2 s off, 7 s", r.vib >= 1 && lifeSigns(r) == 0, r);
  }
  {
    Result r = run(52, 12, [](double t, Truth &tr) { if (t > 2 && t < 8) machinery(t, tr, 0.05); });
    check("S3   broadband machinery 40-230 Hz, 6 s", r.vib >= 1 && lifeSigns(r) == 0, r);
  }
  {
    auto ks = knockTrain(3.0, 4, 0.5, 0.2, rng, 120, 220, 0.1);
    Result r = run(53, 12, [&](double t, Truth &tr) { addKnocks(ks, t, tr); if (t > 2 && t < 7) tr.dyn[2] += 0.06 * sin(2 * M_PI * 170 * t); });
    check("S3   knocks during machinery vibration -> suppressed", r.vib >= 1 && r.netPatterns() == 0, r);
  }
  {
    auto ks = knockTrain(11.0, 4, 0.5, 0.2, rng, 120, 220, 0.1);
    Result r = run(54, 16, [&](double t, Truth &tr) { addKnocks(ks, t, tr); if (t > 2 && t < 6) tr.dyn[2] += 0.06 * sin(2 * M_PI * 170 * t); });
    check("S3   knocks after vibration stopped -> detected", r.vib >= 1 && r.netPatterns() == 1, r);
  }
  {
    auto ks = knockTrain(7.6, 3, 0.4, 0.3, rng, 120, 220);
    Result r = run(56, 12, [&](double t, Truth &tr) { addKnocks(ks, t, tr); if (t > 2 && t < 6) tr.dyn[2] += 0.06 * sin(2 * M_PI * 170 * t); }, true);
    check("S3   knocks in vibration hold-off -> reason VIBRATION_HOLDOFF", r.netPatterns() == 0 && r.knockRej[REASON_VIBRATION_HOLDOFF] >= 1, r);
  }
  {
    uint32_t pats = 0; int cases = 0;
    for (double f : {75.0, 100.0, 150.0, 200.0}) for (double a : {0.010, 0.012, 0.015, 0.020}) for (unsigned seed = 0; seed < 2; seed++) {
      Result r = run(600 + seed, 60, [&](double t, Truth &tr) { tone(t, tr, f, a); });
      pats += lifeSigns(r); cases++;
    }
    snprintf(detail, sizeof detail, "false life signs: %u in %d steady-tone runs (75-200 Hz, 10-20 mg, 60 s)", pats, cases);
    checkPlain("S3b  steady machine tone near the threshold -> no pattern", pats == 0, detail);
  }
  {
    uint32_t pats = 0; int cases = 0;
    for (double a : {0.012, 0.015, 0.020, 0.025}) for (unsigned seed = 0; seed < 3; seed++) {
      Result r = run(610 + seed, 60, [&](double t, Truth &tr) { machinery(t, tr, a); });
      pats += lifeSigns(r); cases++;
    }
    snprintf(detail, sizeof detail, "false life signs: %u in %d runs (12-25 mg, 60 s)", pats, cases);
    checkPlain("S3b  distant machinery near the threshold -> no pattern", pats == 0, detail);
  }
  {
    uint32_t pats = 0; double flag = 0;
    for (unsigned seed = 0; seed < 5; seed++) {
      Result r = run(620 + seed, 20, [&](double t, Truth &tr) { const double a = t < 2 ? 0 : (t < 12 ? 0.06 * (t - 2) / 10 : 0.06); machinery(t, tr, a); });
      pats += lifeSigns(r); flag += r.flagOnS;
    }
    snprintf(detail, sizeof detail, "net false patterns %u in 5 start-ups, flag on %.1f s in total", pats, flag);
    checkPlain("S3b  machine start-up ramp 0 -> 0.06 g -> no pattern", pats == 0, detail);
  }
  {
    uint32_t pats = 0; int cases = 0;
    for (double a : {0.015, 0.018, 0.022, 0.030}) for (unsigned seed = 0; seed < 5; seed++) {
      Result r = run(630 + seed, 12, [&](double t, Truth &tr) { if (t > 2 && t < 9) tone(t, tr, 170, a); });
      pats += lifeSigns(r); cases++;
    }
    snprintf(detail, sizeof detail, "false life signs: %u in %d phone runs (15-30 mg)", pats, cases);
    checkPlain("S3b  weak phone vibration (README test 3) -> no pattern", pats == 0, detail);
  }
  {
    uint32_t pats = 0; int cases = 0;
    const double on[4] = {0.10, 0.12, 0.15, 0.10}, per[4] = {0.25, 0.40, 0.50, 0.80};
    const int count[4] = {3, 3, 4, 6};
    for (int p = 0; p < 4; p++) for (double a : {0.03, 0.08}) for (unsigned seed = 0; seed < 3; seed++) {
      Result r = run(640 + seed, 10, [&](double t, Truth &tr) {
        for (int rep = 0; rep < 2; rep++) {
          const double base = 2.0 + rep * 3.0;
          const double ph = t - base;
          if (ph >= 0 && ph < per[p] * count[p] && fmod(ph, per[p]) < on[p]) tone(t, tr, 175, a);
        }
      });
      pats += lifeSigns(r); cases++;
    }
    snprintf(detail, sizeof detail, "false life signs: %u in %d buzz-train runs (100-150 ms pulses)", pats, cases);
    checkPlain("S3c  phone notification buzz trains -> no pattern", pats == 0, detail);
  }
  {
    uint32_t pats = 0; int cases = 0; double flag = 0;
    for (double rate : {2.0, 4.0, 6.0, 8.0, 10.0, 12.0}) for (double tau : {0.005, 0.010}) {
      std::vector<Knock> ks;
      for (int i = 0; i < (int)(20 * rate); i++) ks.push_back({2.0 + i / rate, 0.3, 150, tau, {0.2, 0.1, 1}});
      Result r = run(650, 24, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
      pats += lifeSigns(r); cases++; flag += r.flagOnS;
    }
    snprintf(detail, sizeof detail, "net false patterns %u in %d breaker/pump runs (2-12 blows/s, 20 s); flag on %.1f s total", pats, cases, flag);
    checkPlain("S3d  metronomic impact machinery -> no lasting pattern", pats == 0 && flag < 0.05 * cases * 24, detail);
  }
  {
    uint32_t pats = 0; int cases = 0;
    for (double df : {1.0, 2.0, 4.0}) for (double a : {0.010, 0.015}) {
      Result r = run(660, 30, [&](double t, Truth &tr) { tone(t, tr, 150, a); tone(t, tr, 150 + df, a); });
      pats += lifeSigns(r); cases++;
    }
    snprintf(detail, sizeof detail, "net false patterns %u in %d beating-motor runs", pats, cases);
    checkPlain("S3d  two motors beating (1-4 Hz) -> no pattern", pats == 0, detail);
  }

  printf("\n=== S4 Structural shift ===\n");
  {
    std::vector<Knock> bumps = {{2.0, 0.3, 200, 0.008, {0.3, 0.2, 1}}, {2.9, 0.3, 220, 0.008, {0.2, -0.3, 1}}};
    Result r = run(60, 10, [&](double t, Truth &tr) { rampRoll(t, 2.0, 0.9, 12.0, tr); addKnocks(bumps, t, tr); }, true);
    check("S4   tilt 12 deg in 0.9 s with handling bumps", r.shifts == 1 && fabsf(r.maxShift - 12) < 1.5f && lifeSigns(r) == 0, r);
  }
  {
    Result r = run(61, 14, [&](double t, Truth &tr) { rampRoll(t, 2.0, 6.0, 6.0, tr); });
    check("S4   slow creep 6 deg over 6 s (1 dps) -> shift, no body", r.shifts >= 1 && lifeSigns(r) == 0, r);
  }
  {
    Result r = run(62, 14, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, 3.0, tr); }, true);
    check("S4n  lasting 3 deg tilt -> no shift, movement rejected SETTLING", r.shifts == 0 && r.body == 0 && r.bodyRej[REASON_SETTLING] == 1, r);
  }
  {
    auto ks = knockTrain(10.0, 4, 0.5, 0.15, rng, 120, 220, 0.1);
    Result r = run(63, 16, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, 3.0, tr); addKnocks(ks, t, tr); });
    check("S4b  3 deg settled tilt, then knocks -> pattern still found", r.shifts == 0 && r.netPatterns() == 1, r);
  }
  {
    std::vector<Knock> bumps = {{2.0, 0.3, 200, 0.008, {0.3, 0.2, 1}}, {2.4, 0.3, 230, 0.008, {0.1, 0.3, 1}}, {2.8, 0.3, 210, 0.008, {0.2, -0.3, 1}}};
    Result r = run(64, 10, [&](double t, Truth &tr) { rampRoll(t, 1.9, 1.0, 15.0, tr); addKnocks(bumps, t, tr); });
    check("S4b  3 handling bumps while tilting -> no false pattern", r.shifts == 1 && lifeSigns(r) == 0, r);
  }
  {
    Result r = run(65, 16, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, 10.0, tr); rampRoll(t, 8.0, 1.0, -20.0, tr); });
    check("S4   two successive shifts (+10, then -20 deg)", r.shifts == 2 && lifeSigns(r) == 0, r);
  }
  {
    auto ks = knockTrain(2.0, 4, 0.5, 0.2, rng, 120, 220, 0.1);
    Result r = run(66, 10, [&](double t, Truth &tr) { rampRoll(t, 2.0, 2.0, 4.0, tr); addKnocks(ks, t, tr); }, true);
    snprintf(name, sizeof name, "S4b  knocking while node tilts 4 deg -> reason TILT (%.1f deg)", r.tiltRejValue);
    check(name, r.netPatterns() == 0 && r.patRej[REASON_TILT] >= 1 && r.tiltRejValue > TAP_TILT_TOLERANCE_DEG, r);
  }

  printf("\n=== S5 Secondary collapse ===\n");
  const Scenario drop = [](double t, Truth &tr) {
    if (t > 2.0 && t < 2.247) { tr.freeFall = true; tr.rollRate = 40; tr.roll = 40 * (t - 2.0); return; }
    if (t >= 2.247) { tr.roll = 9.9; const double dt = t - 2.247; if (dt < 0.06) tr.dyn[2] += 3.0 * exp(-dt / 0.012) * sin(2 * M_PI * 60 * dt + M_PI / 2); }
  };
  {
    Result r = run(70, 8, drop, true);
    check("S5   30 cm drop (247 ms free fall) + impact", r.collapses == 1 && r.netPatterns() == 0 && fabsf(r.fallMs - 247) < 20, r);
  }
  for (double faultAt : {0.02, 0.10, 0.30, 0.45}) {
    RunOpts o;
    o.hook = [=](double t) { const double t0 = 2.247 + faultAt; if (t >= t0 && t < t0 + 2.2) return 1; if (t >= t0 + 2.2 && t < t0 + 2.202) return 2; return 0; };
    Result r = runEx(71, 10, drop, o);
    snprintf(name, sizeof name, "S5f  sensor fault %.0f ms after impact -> collapse still reported", faultAt * 1000);
    check(name, r.collapses == 1, r);
  }
  {
    Result r = run(72, 6, [&](double t, Truth &tr) { if (t > 2.0 && t < 2.05) tr.freeFall = true; });
    check("S5n  50 ms weightless jolt -> no collapse", r.collapses == 0, r);
  }

  printf("\n=== S6 Fault recovery ===\n");
  {
    int falseEp = 0, falseBody = 0;
    for (unsigned seed = 0; seed < 50; seed++) {
      RunOpts o;
      o.hook = [](double t) { if (t >= 5.0 && t < 8.0) return 1; if (t >= 8.0 && t < 8.002) return 2; return 0; };
      Result r = runEx(700 + seed, 30, still, o);
      if (r.bodyEpisodes > 0) falseEp++;
      RunOpts o2 = o;
      Result r2 = runEx(700 + seed, 30, [](double t, Truth &tr) { bodyPress(t, 20.0, 1.0, 0.8, 0.6, tr); }, o2);
      if (r2.body > 0) falseBody++;
    }
    snprintf(detail, sizeof detail, "false episodes after resume %d/50, false confirmation with one real press %d/50", falseEp, falseBody);
    checkPlain("S6   resume from one noisy sample -> no false body episodes", falseEp == 0 && falseBody == 0, detail);
  }

  printf("\n=== S8 Slow body movement ===\n");
  {
    Result r = run(80, 20, [&](double t, Truth &tr) { bodyPress(t, 2.0, 1.0, 0.8, 0.6, tr); bodyPress(t, 8.0, 1.0, 0.8, 0.6, tr); }, true);
    check("S8   two 1.0 deg presses 6 s apart -> body movement", r.body == 1 && r.netPatterns() == 0 && r.shifts == 0, r);
  }
  {
    Result r = run(81, 30, [&](double t, Truth &tr) { for (int i = 0; i < 3; i++) bodyPress(t, 2.0 + 5.0 * i, 0.6, 1.0, 1.0, tr); });
    check("S8   three 0.6 deg presses 5 s apart -> body movement", r.body >= 1 && r.shifts == 0, r);
  }
  {
    Result r = run(82, 40, [&](double t, Truth &tr) { bodyPress(t, 2.0, 1.0, 0.8, 0.6, tr); }, true);
    check("S8n  single press -> 1 episode, then 'only 1 of 2' after 30 s", r.body == 0 && r.bodyEpisodes == 1 && r.bodyRej[REASON_TOO_FEW] == 1, r);
  }
  {
    Result r = run(83, 20, [&](double t, Truth &tr) { bodyPress(t, 2.0, 0.15, 0.8, 0.6, tr); bodyPress(t, 8.0, 0.15, 0.8, 0.6, tr); });
    check("S8n  presses of 0.15 deg (below threshold) -> nothing", r.body == 0 && r.bodyEpisodes == 0, r);
  }
  {
    Result r = run(84, 20, [&](double t, Truth &tr) { bodyPress(t, 2.0, 0.6, 0.15, 0.05, tr); bodyPress(t, 8.0, 0.6, 0.15, 0.05, tr); }, true);
    check("S8n  two 0.35 s slow twitches -> rejected TOO_SHORT", r.body == 0 && r.bodyRej[REASON_TOO_SHORT] == 2, r);
  }
  {
    Result r = run(89, 20, [&](double t, Truth &tr) { bodyPress(t, 2.0, 1.0, 0.04, 0.05, tr); bodyPress(t, 8.0, 1.0, 0.04, 0.05, tr); });
    check("S8n  two fast 50 deg/s jerks -> treated as handling, no body", r.body == 0 && r.bodyEpisodes == 0, r);
  }
  {
    Result r = run(85, 30, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, 1.2, tr); rampRoll(t, 13.0, 1.0, 1.0, tr); });
    check("S8n  lasting 1.2 + 1.0 deg shifts (indistinguishable from settling)", r.body == 0 && r.bodyRej[REASON_SETTLING] >= 1, r);
  }
  {
    auto ks = knockTrain(2.0, 6, 0.5, 0.5, rng, 120, 220, 0.1);
    Result r = run(86, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    snprintf(name, sizeof name, "S8n  0.5 g knocks do not create body episodes (dev %.3f deg)", r.maxBodyDev);
    check(name, r.bodyEpisodes == 0, r);
  }
  {
    Result r = run(87, 12, [](double t, Truth &tr) { if (t > 2 && t < 8) { const double v = 0.15 * sin(2 * M_PI * 170 * t); tr.dyn[2] += v; tr.dyn[1] += 0.5 * v; } });
    snprintf(name, sizeof name, "S8n  strong phone vibration -> no body movement (dev %.3f)", r.maxBodyDev);
    check(name, r.body == 0, r);
  }
  {
    Result r = run(88, 20, [&](double t, Truth &tr) { bodyPress(t, 2.0, 1.0, 0.8, 0.6, tr); footsteps(t, tr, 0.08, 14); bodyPress(t, 9.0, 1.0, 0.8, 0.6, tr); });
    check("S8   body movement detected with footsteps nearby", r.body == 1 && r.netPatterns() == 0, r);
  }
  {
    Simulator sim(90);
    sim.gyroDrift = 0.05;
    Result r = run(90, 25, [&](double t, Truth &tr) { bodyPress(t, 5.0, 1.0, 0.8, 0.6, tr); bodyPress(t, 12.0, 1.0, 0.8, 0.6, tr); }, false, &sim);
    check("S8   presses with gyro drift 0.05 dps/s -> body movement", r.body == 1, r);
  }
  {
    int pass = 0, cells = 0;
    for (double deg : {0.5, 1.0, 2.0}) for (double press : {0.15, 0.3, 0.6}) for (double rel : {0.08, 0.15, 0.3, 0.6}) {
      Result r = run(91, 30, [&](double t, Truth &tr) { for (int i = 0; i < 3; i++) bodyPress(t, 2.0 + 6.0 * i, deg, press, 1.0, tr, rel); });
      cells++; if (r.body >= 1 && r.shifts == 0) pass++;
    }
    snprintf(detail, sizeof detail, "S8 PASS in %d of %d (0.5-2 deg, press 0.15-0.6 s, release 0.08-0.6 s)", pass, cells);
    checkPlain("S8g  cushion press grid (validation scenario 8)", pass >= cells * 3 / 4, detail);
  }

  printf("\n=== Kalman ===\n");
  {
    auto ks = knockTrain(2.0, 4, 0.5, 0.5, rng, 120, 220, 0.1);
    Result r = run(92, 6, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    snprintf(name, sizeof name, "KAL  0.5 g knocks: max deviation %.3f deg (body threshold %.2f)", r.maxBodyDev, BODY_ANGLE_DEG);
    check(name, r.maxBodyDev < 0.5f * BODY_ANGLE_DEG, r);
  }

  printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
