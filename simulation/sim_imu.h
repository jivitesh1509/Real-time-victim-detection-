// MPU6050 signal-chain model shared by the IMU tests (test_engine.cpp) and the
// scenario generator (demo_scenarios.cpp): 4 kHz physics, 184 Hz DLPF, 500 Hz
// polling, noise, offsets, int16 quantisation, and the physical building
// blocks (knocks, footsteps, tilt, machinery, aftershock). Include after the
// engine (it needs ImuSample).
#pragma once
#include <math.h>
#include <functional>
#include <random>
#include <vector>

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
static inline void addKnocks(const std::vector<Knock> &ks, double t, Truth &tr) {
  for (const auto &k : ks) {
    const double dt = t - k.t0;
    if (dt < 0 || dt > 8 * k.tau) continue;
    const double v = k.amp * exp(-dt / k.tau) * sin(2 * M_PI * k.f0 * dt);
    for (int i = 0; i < 3; i++) tr.dyn[i] += v * k.dir[i];
  }
}
// Knock train. jitter > 0 gives human-like timing (+/- jitter) and force (+/- 30 %) spread.
static inline std::vector<Knock> knockTrain(double start, int n, double interval, double amp, std::mt19937 &rng,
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
static inline void footsteps(double t, Truth &tr, double amp, double freq, double tau = 0.06, double period = 0.55) {
  const double ph = fmod(t, period);
  const double v = amp * exp(-ph / tau) * sin(2 * M_PI * freq * ph);
  tr.dyn[2] += v; tr.dyn[0] += 0.3 * v;
}
// Smooth rotation: roll goes 0 -> deg over [t0, t0+dur]
static inline void rampRoll(double t, double t0, double dur, double deg, Truth &tr) {
  if (t < t0) return;
  if (t >= t0 + dur) { tr.roll += deg; return; }
  const double x = (t - t0) / dur;
  tr.roll += deg * (x - sin(2 * M_PI * x) / (2 * M_PI));
  tr.rollRate += deg / dur * (1 - cos(2 * M_PI * x));
}
// Reversible tilt (body movement): up over rise, hold, back over fall
static inline void bodyPress(double t, double t0, double deg, double rise, double hold, Truth &tr, double fall = -1) {
  rampRoll(t, t0, rise, deg, tr);
  rampRoll(t, t0 + rise + hold, fall > 0 ? fall : rise, -deg, tr);
}
static inline void machinery(double t, Truth &tr, double amp) {   // broadband-ish 40-230 Hz
  const double v = amp * (0.5 * sin(2 * M_PI * 47 * t) + 0.4 * sin(2 * M_PI * 113 * t + 1.0) +
                          0.4 * sin(2 * M_PI * 171 * t + 2.0) + 0.3 * sin(2 * M_PI * 229 * t + 0.5));
  tr.dyn[2] += v; tr.dyn[0] += 0.6 * v;
}
static inline void tone(double t, Truth &tr, double f, double amp) {
  const double v = amp * sin(2 * M_PI * f * t);
  tr.dyn[2] += v; tr.dyn[1] += 0.5 * v;
}
// Aftershock / sway: smooth burst of oscillating tilt (A deg) plus translation (g)
static inline void aftershock(double t, double t0, double f, double A, double D, double transG, Truth &tr) {
  const double dt = t - t0; if (dt < 0 || dt > D) return;
  const double env = sin(M_PI * dt / D), w = 2 * M_PI * f;
  tr.roll += A * env * sin(w * dt);
  tr.rollRate += A * (env * w * cos(w * dt) + (M_PI / D) * cos(M_PI * dt / D) * sin(w * dt));
  tr.dyn[2] += transG * env * sin(w * dt + 0.7);
  tr.dyn[0] += 0.7 * transG * env * cos(w * dt);
}
