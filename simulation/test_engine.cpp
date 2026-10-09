// Software-in-the-loop test of the MPU6050 detection engine.
// Simulates the MPU6050 signal chain (4 kHz physics, 184 Hz DLPF, 500 Hz
// polling, noise, offsets, int16 quantisation) and runs the scenarios.
// The engine is extracted verbatim from the firmware by run_tests.sh.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <random>
#include <vector>
#include <string>
#include <functional>

#include "engine.inc"

static std::vector<ImuEvent> g_events;
static void onEvent(const ImuEvent &e) { g_events.push_back(e); }

static const char *evName(ImuEventType t) {
  switch (t) {
    case IMU_EV_TAP: return "TAP";
    case IMU_EV_TAP_PATTERN: return "PATTERN";
    case IMU_EV_VIBRATION_ON: return "VIB_ON";
    case IMU_EV_VIBRATION_OFF: return "VIB_OFF";
    case IMU_EV_STRUCTURAL_SHIFT: return "SHIFT";
    case IMU_EV_COLLAPSE: return "COLLAPSE";
    default: return "OTHER";
  }
}

// 2nd-order Butterworth low-pass biquad
struct Biquad {
  double b0, b1, b2, a1, a2, z1 = 0, z2 = 0;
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
  double roll = 0, pitch = 0;        // deg
  double rollRate = 0, pitchRate = 0; // deg/s
  double dyn[3] = {0, 0, 0};          // dynamic acceleration (g)
  bool freeFall = false;
};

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
  long tick = 0;                                   // 4 kHz ticks

  explicit Simulator(unsigned seed) : rng(seed) {
    for (int i = 0; i < 3; i++) { fa[i].design(184, FS); fg[i].design(188, FS); }
  }

  // Advances 2 ms and returns the polled sample.
  ImuSample step(const std::function<void(double, Truth &)> &truthAt) {
    ImuSample s{};
    for (int k = 0; k < DECIM; k++) {
      const double t = tick / (double)FS;
      Truth tr;
      truthAt(t, tr);
      const double r = tr.roll * M_PI / 180, p = tr.pitch * M_PI / 180;
      double a[3];
      if (tr.freeFall) { a[0] = a[1] = a[2] = 0; }
      else { a[0] = -sin(p); a[1] = cos(p) * sin(r); a[2] = cos(p) * cos(r); }
      double g[3] = {tr.rollRate, tr.pitchRate, 0};
      double av[3], gv[3];
      for (int i = 0; i < 3; i++) {
        av[i] = fa[i].step(a[i] + tr.dyn[i] + accelOffset[i] + accelNoise * n01(rng));
        gv[i] = fg[i].step(g[i] + gyroBias[i] + gyroDrift * t + gyroNoise * n01(rng));
      }
      if (k == DECIM - 1) {
        auto qa = [](double v) { double c = round(v * 8192.0); if (c > 32767) c = 32767; if (c < -32768) c = -32768; return (float)(c / 8192.0); };
        auto qg = [](double v) { double c = round(v * 65.5); if (c > 32767) c = 32767; if (c < -32768) c = -32768; return (float)(c / 65.5); };
        s.ax = qa(av[0]); s.ay = qa(av[1]); s.az = qa(av[2]);
        s.gx = qg(gv[0]); s.gy = qg(gv[1]); s.gz = qg(gv[2]);
      }
      tick++;
    }
    return s;
  }
};

// Knock transient: damped sinusoid starting at t0
struct Knock {
  double t0, amp, f0, tau, dir[3];
};
static void addKnocks(const std::vector<Knock> &ks, double t, Truth &tr) {
  for (const auto &k : ks) {
    const double dt = t - k.t0;
    if (dt < 0 || dt > 8 * k.tau) continue;
    const double v = k.amp * exp(-dt / k.tau) * sin(2 * M_PI * k.f0 * dt);
    for (int i = 0; i < 3; i++) tr.dyn[i] += v * k.dir[i];
  }
}
static std::vector<Knock> knockTrain(double start, int n, double interval, double amp, std::mt19937 &rng) {
  std::uniform_real_distribution<double> f(60, 300), tau(0.005, 0.012), dxy(-0.5, 0.5);
  std::vector<Knock> v;
  for (int i = 0; i < n; i++) v.push_back({start + i * interval, amp, f(rng), tau(rng), {dxy(rng), dxy(rng), 1.0}});
  return v;
}

struct Result {
  uint32_t taps = 0, patterns = 0, vib = 0, shifts = 0, collapses = 0;
  float maxShift = 0, fallMs = 0, impact = 0;
  float maxTiltDuringRun = 0;
  CalibrationResult cal{};
  bool calOk = false;
};

// Runs calibration (static) followed by the scenario for `seconds`.
static Result run(unsigned seed, double seconds, const std::function<void(double, Truth &)> &scenario,
                  bool verbose = false, Simulator *custom = nullptr) {
  Simulator localSim(seed);
  Simulator &sim = custom ? *custom : localSim;
  g_events.clear();
  ImuCalibrator calib;
  calib.reset();
  ImuDetector det;
  det.setEventHandler(onEvent);
  Result r;
  auto still = [](double, Truth &) {};
  uint32_t nowMs = 0;
  for (int i = 0; i < CAL_DISCARD_SAMPLES; i++) { sim.step(still); nowMs += 2; }
  while (!calib.complete()) { calib.add(sim.step(still)); nowMs += 2; }
  r.calOk = calib.finish(r.cal);
  det.begin(r.cal, nowMs);
  const double tStart = sim.tick / (double)Simulator::FS;
  const long steps = (long)(seconds * 500);
  for (long i = 0; i < steps; i++) {
    ImuSample s = sim.step([&](double t, Truth &tr) { scenario(t - tStart, tr); });
    nowMs += 2;
    det.process(s, 0.002f, nowMs);
    ImuStatus st;
    det.getStatus(nowMs, st);
    if (st.tiltChange > r.maxTiltDuringRun) r.maxTiltDuringRun = st.tiltChange;
  }
  for (const auto &e : g_events) {
    if (verbose) printf("      t=%6.2fs %-8s n=%lu v1=%.3f v2=%.3f\n", (e.timeMs) / 1000.0 - tStart, evName(e.type), (unsigned long)e.count, e.value1, e.value2);
    switch (e.type) {
      case IMU_EV_TAP: r.taps++; break;
      case IMU_EV_TAP_PATTERN: r.patterns++; break;
      case IMU_EV_VIBRATION_ON: r.vib++; break;
      case IMU_EV_STRUCTURAL_SHIFT: r.shifts++; if (e.value1 > r.maxShift) r.maxShift = e.value1; break;
      case IMU_EV_COLLAPSE: r.collapses++; r.fallMs = e.value1; r.impact = e.value2; break;
      default: break;
    }
  }
  return r;
}

static int g_fail = 0, g_pass = 0;
static void check(const char *name, bool ok, const Result &r) {
  printf("%-58s %s | taps %u pat %u vib %u shift %u (%.1f deg) coll %u\n", name, ok ? "PASS" : "FAIL",
         r.taps, r.patterns, r.vib, r.shifts, r.maxShift, r.collapses);
  if (ok) g_pass++; else g_fail++;
}

// Smooth rotation profile: angle goes 0 -> deg over [t0, t0+dur]
static void rampRoll(double t, double t0, double dur, double deg, Truth &tr) {
  if (t < t0) return;
  if (t >= t0 + dur) { tr.roll += deg; return; }
  const double x = (t - t0) / dur;
  tr.roll += deg * (x - sin(2 * M_PI * x) / (2 * M_PI));
  tr.rollRate += deg / dur * (1 - cos(2 * M_PI * x));
}

int main() {
  std::mt19937 rng(42);

  // ---------- Calibration sanity ----------
  {
    Result r = run(1, 1, [](double, Truth &) {});
    printf("Calibration: ok=%d gyroBias=(%.2f %.2f %.2f) gyroSd=%.3f |a|=%.4f accSd=%.4f noise=%.4f g tapThr=%.3f g\n",
           r.calOk, r.cal.gyroBias[0], r.cal.gyroBias[1], r.cal.gyroBias[2], r.cal.gyroStd, r.cal.accelMagRef,
           r.cal.accelStd, r.cal.noiseSigma, r.cal.tapThreshold);
    printf("  lambda (mg): x %.1f %.1f %.1f | y %.1f %.1f %.1f | z %.1f %.1f %.1f\n",
           r.cal.lambda[0][0]*1000, r.cal.lambda[0][1]*1000, r.cal.lambda[0][2]*1000,
           r.cal.lambda[1][0]*1000, r.cal.lambda[1][1]*1000, r.cal.lambda[1][2]*1000,
           r.cal.lambda[2][0]*1000, r.cal.lambda[2][1]*1000, r.cal.lambda[2][2]*1000);
    check("CAL  calibration accepted at rest", r.calOk, r);
  }

  // ---------- S1 baseline (long) ----------
  for (unsigned seed = 10; seed < 13; seed++) {
    Result r = run(seed, 300, [](double, Truth &) {});
    char name[80]; snprintf(name, sizeof name, "S1   baseline 300 s, seed %u", seed);
    check(name, r.taps == 0 && r.patterns == 0 && r.vib == 0 && r.shifts == 0 && r.collapses == 0, r);
  }
  {
    Simulator sim(20);
    sim.gyroDrift = 0.01;   // 0.01 dps/s -> 3 dps after 300 s
    Result r = run(20, 300, [](double, Truth &) {}, false, &sim);
    check("S1   baseline 300 s with gyro bias drift 0.01 dps/s", r.patterns == 0 && r.shifts == 0 && r.vib == 0, r);
  }

  // ---------- footsteps (low-frequency floor vibration) ----------
  {
    Result r = run(30, 30, [](double t, Truth &tr) {
      const double period = 0.55;
      const double ph = fmod(t, period);
      const double v = 0.040 * exp(-ph / 0.06) * sin(2 * M_PI * 14 * ph);
      tr.dyn[2] += v; tr.dyn[0] += 0.3 * v;
    });
    check("S1b  footsteps nearby (14 Hz, 40 mg, 1.8 steps/s)", r.patterns == 0 && r.taps == 0, r);
  }
  for (double fa : {0.08, 0.15, 0.30}) {
    for (double ff : {14.0, 25.0}) {
      Result r = run(31, 30, [&](double t, Truth &tr) {
        const double ph = fmod(t, 0.55);
        const double v = fa * exp(-ph / 0.06) * sin(2 * M_PI * ff * ph);
        tr.dyn[2] += v; tr.dyn[0] += 0.3 * v;
      });
      char name[80]; snprintf(name, sizeof name, "S1b  heavy footsteps %.2f g @ %2.0f Hz, 30 s", fa, ff);
      check(name, r.patterns == 0, r);
    }
  }

  // ---------- S2 tapping ----------
  {
    auto ks = knockTrain(2.0, 4, 0.5, 0.15, rng);
    Result r = run(40, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); }, true);
    check("S2   4 knocks @ 2/s, 0.15 g", r.patterns == 1 && r.taps >= 3 && r.vib == 0 && r.shifts == 0, r);
  }
  {
    auto ks = knockTrain(2.0, 3, 1.0, 0.10, rng);
    Result r = run(41, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    check("S2   3 knocks @ 1/s, 0.10 g", r.patterns == 1, r);
  }
  {
    auto ks = knockTrain(2.0, 5, 0.25, 0.3, rng);
    Result r = run(42, 10, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    check("S2   5 fast knocks @ 4/s, 0.3 g", r.patterns == 1 && r.vib == 0, r);
  }
  {
    auto ks = knockTrain(2.0, 2, 0.5, 0.3, rng);
    Result r = run(43, 8, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    check("S2n  only 2 knocks -> no pattern", r.patterns == 0 && r.taps == 2, r);
  }
  {
    auto ks = knockTrain(2.0, 3, 3.0, 0.3, rng);
    Result r = run(44, 14, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    check("S2n  3 knocks 3 s apart -> no pattern", r.patterns == 0 && r.taps == 3, r);
  }
  {
    knockTrain(2.0, 3, 0.5, 0.2, rng); knockTrain(6.0, 3, 0.5, 0.2, rng);   // keep rng sequence
    std::vector<Knock> a;
    const double f[6] = {120, 180, 150, 200, 140, 220};
    for (int i = 0; i < 6; i++) a.push_back({(i < 3 ? 2.0 : 6.0) + (i % 3) * 0.5, 0.2, f[i], 0.008, {0.2, -0.2, 1}});
    Result r = run(45, 12, [&](double t, Truth &tr) { addKnocks(a, t, tr); });
    check("S2   two separate 3-knock patterns -> 2 patterns", r.patterns == 2, r);
  }

  // Sensitivity sweep
  printf("\nKnock sensitivity (4 knocks @ 2/s, 60-300 Hz, 20 seeds each):\n");
  const double amps[] = {0.020, 0.030, 0.040, 0.050, 0.060, 0.080, 0.100, 0.150, 0.500, 1.500};
  for (double A : amps) {
    int pats = 0, falseVib = 0;
    for (unsigned seed = 0; seed < 20; seed++) {
      std::mt19937 krng(100 + seed);
      auto ks = knockTrain(2.0, 4, 0.5, A, krng);
      Result r = run(200 + seed, 6, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
      if (r.patterns >= 1) pats++;
      if (r.vib) falseVib++;
    }
    printf("  peak %.3f g : pattern detected %2d/20, vibration misclass %d/20\n", A, pats, falseVib);
  }
  printf("\n");

  // ---------- S3 ambient vibration ----------
  {
    Result r = run(50, 12, [](double t, Truth &tr) {
      if (t > 2 && t < 8) { const double v = 0.08 * sin(2 * M_PI * 170 * t); tr.dyn[2] += v; tr.dyn[1] += 0.5 * v; }
    }, true);
    check("S3   phone motor 170 Hz continuous 6 s, 0.08 g", r.vib >= 1 && r.patterns == 0, r);
  }
  {
    Result r = run(51, 12, [](double t, Truth &tr) {
      const double ph = fmod(t, 1.5);
      if (t > 2 && t < 9 && ph < 1.0) { const double v = 0.05 * sin(2 * M_PI * 180 * t); tr.dyn[2] += v; }
    });
    check("S3   phone ring pattern (1 s on / 0.5 s off) 7 s, 0.05 g", r.vib >= 1 && r.patterns == 0, r);
  }
  {
    std::mt19937 vr(7);
    std::normal_distribution<double> n(0, 1);
    Biquad bp; bp.design(250, 4000);
    Biquad hp; hp.design(30, 4000);
    Result r = run(52, 12, [&](double t, Truth &tr) {
      if (t > 2 && t < 8) { double x = n(vr) * 0.12; double lp = bp.step(x); double v = lp - hp.step(lp); tr.dyn[2] += v; tr.dyn[0] += 0.6 * v; }
    });
    check("S3   broadband machinery 30-250 Hz, 6 s", r.vib >= 1 && r.patterns == 0, r);
  }
  {
    auto ks = knockTrain(3.0, 4, 0.5, 0.2, rng);
    Result r = run(53, 12, [&](double t, Truth &tr) {
      addKnocks(ks, t, tr);
      if (t > 2 && t < 7) { const double v = 0.06 * sin(2 * M_PI * 170 * t); tr.dyn[2] += v; }
    });
    check("S3   knocks during machinery vibration -> suppressed", r.vib >= 1 && r.patterns == 0, r);
  }
  {
    auto ks = knockTrain(11.0, 4, 0.5, 0.2, rng);
    Result r = run(54, 16, [&](double t, Truth &tr) {
      addKnocks(ks, t, tr);
      if (t > 2 && t < 6) { const double v = 0.06 * sin(2 * M_PI * 170 * t); tr.dyn[2] += v; }
    });
    check("S3   knocks after vibration stopped -> detected", r.vib >= 1 && r.patterns == 1, r);
  }

  // ---------- S4 structural shift ----------
  {
    std::vector<Knock> bumps = {{2.0, 0.3, 200, 0.008, {0.3, 0.2, 1}}, {2.9, 0.3, 220, 0.008, {0.2, -0.3, 1}}};
    Result r = run(60, 10, [&](double t, Truth &tr) { rampRoll(t, 2.0, 0.9, 12.0, tr); addKnocks(bumps, t, tr); }, true);
    check("S4   tilt 12 deg in 0.9 s with handling bumps", r.shifts == 1 && fabsf(r.maxShift - 12) < 1.5f && r.patterns == 0, r);
  }
  {
    Result r = run(61, 14, [&](double t, Truth &tr) { rampRoll(t, 2.0, 6.0, 6.0, tr); });
    check("S4   slow creep 6 deg over 6 s (1 dps)", r.shifts >= 1 && r.patterns == 0, r);
  }
  {
    Result r = run(62, 10, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, 3.0, tr); });
    check("S4n  small tilt 3 deg -> no shift", r.shifts == 0, r);
  }
  {
    auto ks = knockTrain(6.0, 4, 0.5, 0.15, rng);
    Result r = run(63, 12, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, 3.0, tr); addKnocks(ks, t, tr); });
    check("S4b  3 deg settled tilt, then knocks -> pattern still found", r.shifts == 0 && r.patterns == 1, r);
  }
  {
    std::vector<Knock> bumps = {{2.0, 0.3, 200, 0.008, {0.3, 0.2, 1}}, {2.4, 0.3, 230, 0.008, {0.1, 0.3, 1}}, {2.8, 0.3, 210, 0.008, {0.2, -0.3, 1}}};
    Result r = run(64, 10, [&](double t, Truth &tr) { rampRoll(t, 1.9, 1.0, 15.0, tr); addKnocks(bumps, t, tr); });
    check("S4b  3 handling bumps while tilting -> no false pattern", r.shifts == 1 && r.patterns == 0, r);
  }
  {
    Result r = run(65, 16, [&](double t, Truth &tr) { rampRoll(t, 2.0, 1.0, 10.0, tr); rampRoll(t, 8.0, 1.0, -20.0, tr); });
    check("S4   two successive shifts (+10, then -20 deg)", r.shifts == 2 && r.patterns == 0, r);
  }

  // ---------- S5 free fall ----------
  {
    Result r = run(70, 8, [&](double t, Truth &tr) {
      if (t > 2.0 && t < 2.247) { tr.freeFall = true; tr.rollRate = 40; tr.roll = 40 * (t - 2.0); return; }
      if (t >= 2.247) {
        tr.roll = 9.9;
        const double dt = t - 2.247;
        if (dt < 0.06) tr.dyn[2] += 3.0 * exp(-dt / 0.012) * sin(2 * M_PI * 60 * dt + M_PI / 2);
      }
    }, true);
    check("S5   30 cm drop (247 ms free fall) + impact", r.collapses == 1 && r.patterns == 0 && fabsf(r.fallMs - 247) < 20, r);
  }
  {
    Result r = run(71, 6, [&](double t, Truth &tr) {
      if (t > 2.0 && t < 2.05) { tr.freeFall = true; }
    });
    check("S5n  50 ms weightless jolt -> no collapse", r.collapses == 0, r);
  }

  // ---------- Kalman behaviour ----------
  {
    auto ks = knockTrain(2.0, 4, 0.5, 0.5, rng);
    Result r = run(80, 6, [&](double t, Truth &tr) { addKnocks(ks, t, tr); });
    printf("Kalman: max tilt excursion during 0.5 g knocks = %.2f deg (tolerance %.1f)\n", r.maxTiltDuringRun, TAP_TILT_TOLERANCE_DEG);
    check("KAL  knocks do not disturb tilt beyond tolerance", r.maxTiltDuringRun < TAP_TILT_TOLERANCE_DEG, r);
  }

  printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
