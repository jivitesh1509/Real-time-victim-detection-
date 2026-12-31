// LD2410C frame encoding, radar scene and SCD40 sensor models shared by the
// tag tests (test_tag.cpp) and the scenario generator (demo_scenarios.cpp).
// Include after tag_engine.inc.
#pragma once
#include <math.h>
#include <stdint.h>
#include <functional>
#include <random>
#include <vector>

// ---------------------------------------------------------------------------
// LD2410C frame encoding (protocol as implemented by the radar)
// ---------------------------------------------------------------------------
static inline void put16(std::vector<uint8_t> &v, uint16_t x) { v.push_back(x & 0xFF); v.push_back(x >> 8); }

static inline std::vector<uint8_t> encodeReport(const RadarFrame &f, bool engineering, bool extra = true) {
  std::vector<uint8_t> p;
  p.push_back(engineering ? 0x01 : 0x02);
  p.push_back(0xAA);
  p.push_back(f.target);
  put16(p, f.movingCm); p.push_back(f.movingEnergy);
  put16(p, f.stillCm);  p.push_back(f.stillEnergy);
  put16(p, f.detectCm);
  if (engineering) {
    p.push_back(8); p.push_back(8);
    for (int i = 0; i < 9; i++) p.push_back(f.gateMoving[i]);
    for (int i = 0; i < 9; i++) p.push_back(f.gateStill[i]);
    if (extra) { p.push_back(0x5A); p.push_back(0x00); }   // light sensor, OUT pin (newer firmware)
  }
  p.push_back(0x55); p.push_back(0x00);
  std::vector<uint8_t> out = {0xF4, 0xF3, 0xF2, 0xF1};
  put16(out, (uint16_t)p.size());
  out.insert(out.end(), p.begin(), p.end());
  out.insert(out.end(), {0xF8, 0xF7, 0xF6, 0xF5});
  return out;
}

// ---------------------------------------------------------------------------
// Radar scene simulation (10 Hz frames through the parser)
// ---------------------------------------------------------------------------
struct RadarSim {
  std::mt19937 rng;
  std::normal_distribution<double> n01{0.0, 1.0};
  double ar = 0.0;            // coloured noise state
  explicit RadarSim(unsigned seed) : rng(seed) {}
  double noise(double sigma, double rho = 0.8) { ar = rho * ar + sqrt(1 - rho * rho) * n01(rng); return sigma * ar; }
  double white(double s) { return s * n01(rng); }
};

static inline uint8_t clampE(double e) { return (uint8_t)(e < 0 ? 0 : (e > 100 ? 100 : e + 0.5)); }

struct RadarRun {
  RadarDetector det;
  Ld2410Parser parser;
  uint32_t t = 0;
  void feed(const RadarFrame &f) {
    for (uint8_t b : encodeReport(f, true)) {
      if (parser.push(b) == Ld2410Parser::LD_FRAME) det.addFrame(parser.frame(), t);
    }
  }
  // scene(t_seconds, frame&) fills one frame; run for seconds at 10 Hz
  void run(double seconds, const std::function<void(double, RadarFrame &)> &scene) {
    const uint32_t end = t + (uint32_t)(seconds * 1000);
    while (t < end) {
      RadarFrame f = {};
      scene(t / 1000.0, f);
      feed(f);
      det.tick(t);
      t += 100;
      det.tick(t - 50);
    }
  }
};

// Real LD2410C engineering frames always report 0 stationary energy for
// gates 0 and 1 (< 1.5 m); close-range movement appears as moving energy.
static inline void emptyGates(RadarSim &s, RadarFrame &f) {
  for (int g = 0; g < 9; g++) {
    f.gateMoving[g] = clampE((g <= 1 ? 8 : 4) + s.white(2));
    f.gateStill[g] = g <= 1 ? 0 : clampE(6 + s.white(2));
  }
}

// Still person breathing at `cm`, breathing amplitude `amp` (energy units)
// Gate i covers i x 0.75 m to (i + 1) x 0.75 m. Beyond 1.5 m the breathing
// modulates the stationary energy; closer than that (gates 0-1) the chest
// movement registers as moving energy and the radar reports a moving target.
static inline void breathingPerson(RadarSim &s, RadarFrame &f, double t, double cm, double bpm, double amp, double noiseSigma) {
  emptyGates(s, f);
  const int g = (int)(cm / 75.0);
  const double e = 52 + amp * sin(2 * M_PI * bpm / 60.0 * t) + s.noise(noiseSigma);
  if (g <= 1) {
    f.gateMoving[g] = clampE(e);
    if (g < 8) f.gateMoving[g + 1] = clampE(e * 0.4);
    f.target = RADAR_MOVING;
    f.movingCm = (uint16_t)(cm + s.white(15));
    f.movingEnergy = f.gateMoving[g];
    f.detectCm = f.movingCm;
    return;
  }
  f.gateStill[g] = clampE(e);
  f.gateStill[g - 1] = clampE(g - 1 >= 2 ? e * 0.45 : 0);
  if (g < 8) f.gateStill[g + 1] = clampE(e * 0.35);
  f.target = RADAR_STATIONARY;
  f.stillCm = (uint16_t)(cm + s.white(15));
  f.stillEnergy = f.gateStill[g];
  f.detectCm = f.stillCm;
}

// A knock: the victim's arm moves for 1.5-3 s, filling the person's gate.
static inline void knockBurst(RadarSim &s, RadarFrame &f, double cm) {
  const int g = (int)(cm / 75.0);
  f.gateMoving[g] = clampE(85 + s.white(8));
  if (g >= 2) f.gateStill[g] = clampE(80 + s.white(8));
  f.target |= RADAR_MOVING;
  f.movingCm = (uint16_t)(cm + s.white(15));
  f.movingEnergy = f.gateMoving[g];
}

// ---------------------------------------------------------------------------
// SCD40 simulation: true CO2 at the sensor -> first-order sensor response ->
// 5 s readings with noise, integer ppm
// ---------------------------------------------------------------------------
struct Co2Sim {
  std::mt19937 rng;
  std::normal_distribution<double> n01{0.0, 1.0};
  double reading = 420, tau = 60;
  explicit Co2Sim(unsigned seed, double start = 420, double tauS = 60) : rng(seed), reading(start), tau(tauS) {}
};

struct Co2Run {
  Co2Detector det;
  uint32_t t = 0;
  // truth(t) in ppm at the sensor inlet; returns events
  void run(Co2Sim &s, double seconds, const std::function<double(double)> &truth, double noise = 6.0) {
    const uint32_t end = t + (uint32_t)(seconds * 1000);
    double sensed = s.reading;
    while (t < end) {
      for (int k = 0; k < 50; k++) {              // 100 ms physics
        const double c = truth((t + k * 100) / 1000.0);
        sensed += (c - sensed) * (0.1 / s.tau);
      }
      t += 5000;
      s.reading = sensed;
      double v = sensed + noise * s.n01(s.rng);
      det.addSample((uint16_t)(v + 0.5), 26.0f, 60.0f, t);
    }
  }
};
