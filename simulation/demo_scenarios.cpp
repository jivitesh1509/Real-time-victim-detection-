// Scenario generator for the LPI simulator page (VictimTag_ESP32S3 v1.0).
// Runs the tag's real detection code - IMU engine, LD2410C parser, radar
// detector, CO2 detector and Fusion Core, extracted verbatim from the firmware
// by build_demo.sh - on simulated sensor signals, wired as the firmware wires
// them. Every scenario checks its expected outcome; the timelines and events
// are written to demo_data.json for the page.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "tag_engine.inc"
#include "sim_imu.h"
#include "sim_tag.h"

static const uint32_t T0_MS = 200000;          // scenario time 0 (engine clock)

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------
struct Ev {
  double t;
  const char *src, *name, *reason;
  uint32_t count;
  float v1, v2, v3;
};
static std::vector<Ev> g_events;

static const char *tagEventName(TagEventType t) {
  switch (t) {
    case TEV_RADAR_FAULT: return "RADAR_FAULT";
    case TEV_RADAR_RECOVERED: return "RADAR_RECOVERED";
    case TEV_PRESENCE_ON: return "PRESENCE_ON";
    case TEV_PRESENCE_OFF: return "PRESENCE_OFF";
    case TEV_PRESENCE_REJECTED: return "PRESENCE_REJECTED";
    case TEV_BREATHING_ON: return "BREATHING_ON";
    case TEV_BREATHING_OFF: return "BREATHING_OFF";
    case TEV_CO2_READY: return "CO2_READY";
    case TEV_CO2_RISE_ON: return "CO2_RISE_ON";
    case TEV_CO2_RISE_OFF: return "CO2_RISE_OFF";
    case TEV_CO2_REJECTED: return "CO2_REJECTED";
    case TEV_CO2_BAND: return "CO2_BAND";
    case TEV_TAG_STATE: return "TAG_STATE";
    case TEV_ALERT_ON: return "ALERT_ON";
    case TEV_ALERT_OFF: return "ALERT_OFF";
    case TEV_FUSION_IGNORED: return "FUSION_IGNORED";
    default: return "OTHER";
  }
}

static const char *tagReasonName(TagReason r) {
  switch (r) {
    case TR_TRANSIENT: return "TRANSIENT";
    case TR_WALKING: return "WALKING";
    case TR_INTERMITTENT: return "INTERMITTENT";
    case TR_PUFF: return "PUFF";
    case TR_SHORT_RISE: return "SHORT_RISE";
    case TR_WEAK_RISE: return "WEAK_RISE";
    case TR_PASSERBY: return "PASSERBY";
    case TR_HANDLED: return "HANDLED";
    case TR_TAP_GROUP: return "TAP_GROUP";
    case TR_TAP_VIBRATION: return "TAP_VIBRATION";
    default: return "";
  }
}

static const char *imuEventName(ImuEventType t) {
  switch (t) {
    case IMU_EV_TAP: return "KNOCK";
    case IMU_EV_TAP_PATTERN: return "TAP_PATTERN";
    case IMU_EV_PATTERN_REJECTED: return "PATTERN_REJECTED";
    case IMU_EV_PATTERN_WITHDRAWN: return "PATTERN_WITHDRAWN";
    case IMU_EV_KNOCK_REJECTED: return "KNOCK_REJECTED";
    case IMU_EV_BODY_MOVEMENT: return "BODY_MOVEMENT";
    case IMU_EV_BODY_REJECTED: return "BODY_REJECTED";
    case IMU_EV_VIBRATION_ON: return "VIBRATION_ON";
    case IMU_EV_VIBRATION_OFF: return "VIBRATION_OFF";
    case IMU_EV_STRUCTURAL_SHIFT: return "STRUCTURAL_SHIFT";
    case IMU_EV_COLLAPSE: return "COLLAPSE";
    default: return nullptr;                    // bookkeeping events are not shown
  }
}

static const char *imuReasonName(RejectReason r) {
  switch (r) {
    case REASON_LOW_FREQUENCY: return "LOW_FREQUENCY";
    case REASON_TOO_LONG: return "TOO_LONG";
    case REASON_NO_ONSET: return "NO_ONSET";
    case REASON_BUZZ: return "BUZZ";
    case REASON_ECHO: return "ECHO";
    case REASON_VIBRATION: return "VIBRATION";
    case REASON_VIBRATION_HOLDOFF: return "VIBRATION_HOLDOFF";
    case REASON_HANDLING: return "HANDLING";
    case REASON_IMPACT: return "IMPACT";
    case REASON_TILT: return "TILT";
    case REASON_TOO_FEW: return "TOO_FEW";
    case REASON_PERIODIC: return "PERIODIC";
    case REASON_BOUNCE: return "BOUNCE";
    case REASON_TOO_SHORT: return "TOO_SHORT";
    case REASON_TOO_LARGE: return "TOO_LARGE";
    case REASON_SETTLING: return "SETTLING";
    case REASON_OSCILLATION: return "OSCILLATION";
    case REASON_NO_ROTATION: return "NO_ROTATION";
    case REASON_SHIFT: return "SHIFT";
    default: return "";
  }
}

static void onTag(const TagEvent &e) {
  g_events.push_back({((int32_t)(e.timeMs - T0_MS)) / 1000.0, "tag", tagEventName(e.type), tagReasonName(e.reason),
                      e.count, e.value1, e.value2, e.value3});
}

static void onImu(const ImuEvent &e) {
  const char *name = imuEventName(e.type);
  if (!name) return;
  g_events.push_back({((int32_t)(e.timeMs - T0_MS)) / 1000.0, "imu", name, imuReasonName(e.reason), e.count,
                      e.value1, e.value2, 0.0f});
}

static void postTag(TagEventType type, uint32_t now, uint32_t count) {
  const TagEvent ev = {type, TR_NONE, now, count, 0.0f, 0.0f, 0.0f};
  onTag(ev);
}

// ---------------------------------------------------------------------------
// Scene building blocks (radar frames, CO2 at the inlet, IMU physics)
// ---------------------------------------------------------------------------
static void rEmpty(RadarSim &s, RadarFrame &f) {
  emptyGates(s, f);
  f.target = RADAR_NONE;
}

static void rPerson(RadarSim &s, RadarFrame &f, double t, double cm, double bpm) {
  breathingPerson(s, f, t, cm, bpm, 6.0, 1.5);
}

// A person moving at distance cm (walking, handling the tag, leaning in).
static void rMover(RadarSim &s, RadarFrame &f, double cm) {
  emptyGates(s, f);
  const int g = (int)(cm / 75.0 + 0.5) > 8 ? 8 : (int)(cm / 75.0 + 0.5);
  f.gateMoving[g] = clampE(75 + s.white(8));
  f.target = RADAR_MOVING;
  f.movingCm = (uint16_t)(cm + s.white(10));
  f.movingEnergy = f.gateMoving[g];
  f.detectCm = f.movingCm;
}

// Walk past the tag: lateral offset off cm, speed cm/s, starting 3.5 m to one side at t0.
static bool rWalk(RadarSim &s, RadarFrame &f, double t, double t0, double speed, double off) {
  const double x = -350 + speed * (t - t0);
  const double cm = sqrt(x * x + off * off);
  if (t < t0 || cm >= 300 || x > 350) return false;
  rMover(s, f, cm);
  return true;
}

// The tag itself shaking (machinery, a fall): every gate fills with motion.
static void rShaking(RadarSim &s, RadarFrame &f) {
  for (int g = 0; g < 9; g++) {
    f.gateMoving[g] = clampE(70 + s.white(15));
    f.gateStill[g] = g <= 1 ? 0 : clampE(35 + s.white(10));
  }
  std::uniform_int_distribution<int> gate(0, 4);
  const int g = gate(s.rng);
  f.target = RADAR_MOVING;
  f.movingCm = (uint16_t)(g * 75 + 37);
  f.movingEnergy = f.gateMoving[g];
  f.detectCm = f.movingCm;
}

static double co2Ambient(double t) { return 430.0 + 6.0 * sin(t / 97.0); }

// A void filling at rate ppm/min from t0.
static double co2Void(double t, double t0, double rate) {
  return t < t0 ? co2Ambient(t) : co2Ambient(t) + rate * (t - t0) / 60.0;
}

static void imuStill(double, Truth &) {}

// A 30 cm drop (247 ms free fall), landing 10 deg tilted, as in the IMU suite.
static void imuDrop(double t, double t0, Truth &tr) {
  if (t > t0 && t < t0 + 0.247) {
    tr.freeFall = true;
    tr.rollRate = 40;
    tr.roll = 40 * (t - t0);
    return;
  }
  if (t >= t0 + 0.247) {
    tr.roll += 9.9;
    const double dt = t - t0 - 0.247;
    if (dt < 0.06) tr.dyn[2] += 3.0 * exp(-dt / 0.012) * sin(2 * M_PI * 60 * dt + M_PI / 2);
  }
}

// Picked up, turned and carried for dur s from t0, then put down level.
static void imuHandle(double t, double t0, double dur, Truth &tr) {
  if (t < t0 || t > t0 + dur) return;
  const double x = (t - t0) / dur;
  tr.roll += 35.0 * sin(M_PI * x);
  tr.rollRate += 35.0 * M_PI / dur * cos(M_PI * x);
  tr.yawRate += 40.0 * sin(2 * M_PI * x);
  tr.dyn[0] += 0.08 * sin(2 * M_PI * 1.8 * (t - t0));
  tr.dyn[2] += 0.10 * sin(2 * M_PI * 2.1 * (t - t0));
}

// ---------------------------------------------------------------------------
// Scenario definition and outcome
// ---------------------------------------------------------------------------
struct Seg {
  double t0, t1;
  const char *actor, *text;
};

struct Outcome {
  int maxLpi = 0, finalState = 0, finalLpi = 0;
  uint32_t alerts = 0, alertsOff = 0, presences = 0, breathings = 0, walkRejects = 0, co2Rises = 0,
           co2Rejects = 0, puffs = 0, ignored = 0, patterns = 0, knocks = 0, vibrations = 0, shifts = 0,
           collapses = 0, placements = 0, holdOffs = 0, settlings = 0, radarFaults = 0, radarRecoveries = 0;
  bool co2PtsSeen = false, accumulationSeen = false, radarSuppressedSeen = false, imuPtsSeen = false;
  uint8_t alertComponents = 0;
  double firstAlertS = -1;
};

struct DemoScene {
  const char *id, *group, *title, *expect, *story, *lesson;
  double seconds;
  double armAt;                              // >= 0: 'a' typed at this time; < 0: real hold-off
  unsigned seed;
  std::function<void(double, Truth &)> imu;
  std::function<bool(double, RadarSim &, RadarFrame &)> radar;   // false: no frame (radar silent)
  std::function<double(double)> co2;
  std::vector<Seg> segs;
  std::function<bool(const Outcome &)> check;
};

struct Series {
  std::vector<int> st, lpi, comp, flags, wait, gain;
  std::vector<float> dist, bpm, ppm, rate;
};

// Flags per sample
static const int F_CO2_HOLD = 1, F_CO2_WAIT = 2, F_IMU_STALE = 4, F_RADAR_SUPP = 8, F_LATCHED = 16, F_RADAR_DOWN = 32,
                 F_HELD = 64, F_PUFF = 128, F_ACCUM = 256, F_IMU_MOVE = 512, F_VIB = 1024, F_SHIFT = 2048,
                 F_COLLAPSE = 4096, F_BREATH = 8192, F_PRESENCE = 16384, F_TRACK = 32768, F_ALERT = 65536,
                 F_RISING = 131072;

struct RunResult {
  Outcome out;
  Series s;
  std::vector<Ev> events;
};

static RunResult runScenario(const DemoScene &sc) {
  RunResult rr;
  g_events.clear();

  // ---- IMU: calibrate at rest, then monitor ----
  Simulator imuSim(sc.seed);
  ImuCalibrator calib;
  calib.reset();
  const Scenario still = [](double, Truth &) {};
  for (int i = 0; i < CAL_DISCARD_SAMPLES; i++) imuSim.step(still);
  while (!calib.complete()) calib.add(imuSim.step(still));
  CalibrationResult cal;
  calib.finish(cal);
  ImuDetector imu;
  imu.begin(cal, T0_MS);
  imu.setEventHandler(onImu);
  const double imuStart = imuSim.now();

  // ---- CO2: one minute of readings before t = 0 (warm-up, rate window) ----
  Co2Sim csim(sc.seed + 2, sc.co2(-60.0));
  Co2Detector co2;
  double sensed = csim.reading;
  for (uint32_t ms = T0_MS - 60000; ms < T0_MS; ms += 100) {
    sensed += (sc.co2((int32_t)(ms - T0_MS) / 1000.0) - sensed) * (0.1 / csim.tau);
    if (ms % 5000 == 0) co2.addSample((uint16_t)(sensed + 6.0 * csim.n01(csim.rng) + 0.5), 26.0f, 70.0f, ms);
  }
  co2.setEventHandler(onTag);

  // ---- radar and fusion ----
  RadarSim rsim(sc.seed + 1);
  RadarDetector radar;
  Ld2410Parser parser;
  radar.setEventHandler(onTag);
  bool radarOk = true;
  uint32_t lastFrameMs = T0_MS, radarFaults = 0, radarRecoveries = 0;
  FusionCore fusion;
  fusion.setEventHandler(onTag);
  bool armed = false;

  const long steps = (long)(sc.seconds * 500.0 + 0.5);
  for (long k = 0; k <= steps; k++) {
    const uint32_t ms = T0_MS + (uint32_t)k * 2;
    const double t = k * 0.002;
    ImuSample smp = imuSim.step([&](double tt, Truth &tr) { sc.imu(tt - imuStart, tr); });
    imu.process(smp, 0.002f, ms);
    if (ms % 50 == 0) radar.tick(ms);
    if (ms % 100 != 0) continue;

    // radar frame (radar task: a 2 s silence is a fault and resets the detector)
    RadarFrame f = {};
    if (sc.radar(t, rsim, f)) {
      for (uint8_t b : encodeReport(f, true)) {
        if (parser.push(b) == Ld2410Parser::LD_FRAME) radar.addFrame(parser.frame(), ms);
      }
      lastFrameMs = ms;
      if (!radarOk) {
        radarOk = true;
        postTag(TEV_RADAR_RECOVERED, ms, ++radarRecoveries);
      }
    } else if (radarOk && Elapsed::ms(ms, lastFrameMs) > RADAR_TIMEOUT_MS) {
      radarOk = false;
      radar.reset(ms);
      postTag(TEV_RADAR_FAULT, ms, ++radarFaults);
    }
    // SCD40: first-order response, a reading every 5 s
    sensed += (sc.co2(t) - sensed) * (0.1 / csim.tau);
    if (ms % 5000 == 0) co2.addSample((uint16_t)(sensed + 6.0 * csim.n01(csim.rng) + 0.5), 26.0f, 70.0f, ms);

    if (sc.armAt >= 0 && !armed && t >= sc.armAt) {
      fusion.armNow(ms);
      armed = true;
    }
    // Fusion inputs, as runFusion() in the firmware
    ImuStatus st;
    imu.getStatus(ms, st);
    RadarStatus rs;
    radar.getStatus(ms, rs);
    Co2Status cs;
    co2.getStatus(ms, cs);
    FusionInputs in;
    in.now = ms;
    in.imuValid = true;
    in.imuMovement = st.movementFlag;
    in.imuRotating = st.rotating;
    in.imuShift = st.shiftFlag;
    in.imuCollapse = st.collapseFlag;
    in.imuVibration = st.vibration;
    in.imuGyroDps = sqrtf(st.gx * st.gx + st.gy * st.gy + st.gz * st.gz);
    in.imuCollapses = st.collapses;
    in.imuPatterns = st.patterns;
    in.imuBodyMovements = st.bodyMovements;
    in.imuTaps = st.taps;
    in.imuTapFlag = st.tapFlag;
    in.imuBodyFlag = st.bodyFlag;
    in.radarValid = radarOk;
    in.radarPresence = radarOk && rs.presence;
    in.radarBreathing = radarOk && rs.breathing;
    in.radarHeld = rs.presenceHeld;
    in.radarPasserBySeen = rs.passerBySeen;
    in.radarLastPasserByMs = rs.lastPasserByMs;
    in.radarMovedSeen = rs.movedSeen;
    in.radarLastMovedMs = rs.lastMovedMs;
    in.co2Valid = cs.ready;
    in.co2Accumulation = cs.accumulation;
    in.co2RiseStartMs = cs.riseStartMs;
    in.co2Level = cs.recentPpm;
    fusion.update(in);

    FusionStatus fs;
    fusion.getStatus(ms, fs);
    Outcome &o = rr.out;
    if (fs.lpi > o.maxLpi) o.maxLpi = fs.lpi;
    if (fs.co2Pts) o.co2PtsSeen = true;
    if (fs.imuPts) o.imuPtsSeen = true;
    if (fs.radarSuppressed) o.radarSuppressedSeen = true;
    if (cs.accumulation) o.accumulationSeen = true;
    o.finalState = fs.state;
    o.finalLpi = fs.lpi;
    o.radarFaults = radarFaults;
    o.radarRecoveries = radarRecoveries;

    if (ms % 500 != 0) continue;
    Series &s = rr.s;
    int flags = 0;
    if (fs.co2Suppressed) flags |= F_CO2_HOLD;
    if (fs.co2Waiting) flags |= F_CO2_WAIT;
    if (fs.imuStale) flags |= F_IMU_STALE;
    if (fs.radarSuppressed) flags |= F_RADAR_SUPP;
    if (fs.alertLatched) flags |= F_LATCHED;
    if (!radarOk) flags |= F_RADAR_DOWN;
    if (rs.presenceHeld) flags |= F_HELD;
    if (cs.puffRecent) flags |= F_PUFF;
    if (cs.accumulation) flags |= F_ACCUM;
    if (cs.rising) flags |= F_RISING;
    if (st.movementFlag) flags |= F_IMU_MOVE;
    if (st.vibration) flags |= F_VIB;
    if (st.shiftFlag) flags |= F_SHIFT;
    if (st.collapseFlag) flags |= F_COLLAPSE;
    if (radarOk && rs.breathing) flags |= F_BREATH;
    if (radarOk && rs.presence) flags |= F_PRESENCE;
    if (radarOk && rs.tracking) flags |= F_TRACK;
    if (fs.alert) flags |= F_ALERT;
    s.st.push_back(fs.state);
    s.lpi.push_back(fs.lpi);
    s.comp.push_back(fs.components);
    s.flags.push_back(flags);
    s.wait.push_back((int)((fs.co2WaitMs + 999) / 1000));
    s.gain.push_back((int)lroundf(fs.co2GainPpm));
    s.dist.push_back(radarOk && (rs.presence || rs.tracking) ? rs.trackDistM : -1.0f);
    s.bpm.push_back(radarOk && rs.breathing ? rs.breathBpm : 0.0f);
    s.ppm.push_back(cs.ppm);
    s.rate.push_back(cs.rateValid ? cs.rate : 0.0f);
  }

  // ---- outcome from the events ----
  Outcome &o = rr.out;
  for (const Ev &e : g_events) {
    const std::string n = e.name, r = e.reason;
    if (n == "ALERT_ON") {
      o.alerts++;
      if (o.firstAlertS < 0) {
        o.firstAlertS = e.t;
        o.alertComponents = (uint8_t)e.v1;
      }
    }
    if (n == "ALERT_OFF") o.alertsOff++;
    if (n == "PRESENCE_ON") o.presences++;
    if (n == "BREATHING_ON") o.breathings++;
    if (n == "PRESENCE_REJECTED") o.walkRejects++;
    if (n == "CO2_RISE_ON") o.co2Rises++;
    if (n == "CO2_REJECTED") o.co2Rejects++;
    if (n == "CO2_REJECTED" && r == "PUFF") o.puffs++;
    if (n == "FUSION_IGNORED") o.ignored++;
    if (n == "TAP_PATTERN") o.patterns++;
    if (n == "KNOCK") o.knocks++;
    if (n == "VIBRATION_ON") o.vibrations++;
    if (n == "STRUCTURAL_SHIFT") o.shifts++;
    if (n == "COLLAPSE") o.collapses++;
    if (n == "TAG_STATE" && e.count == TAG_PLACING) o.placements++;
    if (n == "TAG_STATE" && e.count == TAG_HOLD_OFF) o.holdOffs++;
    if (n == "TAG_STATE" && e.count == TAG_SETTLING) o.settlings++;
  }
  rr.events = g_events;
  return rr;
}

// ---------------------------------------------------------------------------
// The scenarios
// ---------------------------------------------------------------------------
static std::vector<Knock> groups(double start, double every, int count, int knocks, double interval, double amp,
                                 unsigned seed) {
  std::mt19937 rng(seed);
  std::vector<Knock> all;
  for (int g = 0; g < count; g++) {
    std::vector<Knock> k = knockTrain(start + g * every, knocks, interval, amp, rng, 120, 220, 0.1);
    all.insert(all.end(), k.begin(), k.end());
  }
  return all;
}

static bool inKnock(double t, double start, double every, int count, double len) {
  if (t < start) return false;
  const int g = (int)((t - start) / every);
  return g < count && fmod(t - start, every) < len;
}

static std::vector<DemoScene> buildScenarios() {
  std::vector<DemoScene> v;
  const auto empty = [](double, RadarSim &s, RadarFrame &f) { rEmpty(s, f); return true; };

  // ===== The 12 validation tests =====
  v.push_back({"T1", "false", "Baseline: empty scene", "No alert - LPI stays 0",
               "Nobody within 3 m of the tag, nothing touches it. Ambient CO2 wanders slightly.",
               "With no person, no rising CO2 and no knocks, every sensor scores 0. The tag does not raise alarms from an empty void.",
               60, 0, 101, imuStill, empty, co2Ambient,
               {{0, 60, "scene", "Empty scene - nobody within 3 m, tag untouched"}},
               [](const Outcome &o) { return o.maxLpi == 0 && o.alerts == 0 && o.presences == 0; }});

  v.push_back({"T2", "false", "Rescuer placement hold-off", "No alert - nothing counts during the 60 s hold-off",
               "A rescuer picks the tag up, carries it for 5 s, puts it down with a small drop, stays beside it for 20 s "
               "breathing on it, then walks away.",
               "The IMU sees the handling. Nothing is scored until the tag has been still for 60 s, so the rescuer's "
               "presence, breath and the small drop are ignored. The drop at the end of handling is a re-placement, not a collapse.",
               110, 0, 102,
               [](double t, Truth &tr) {
                 imuHandle(t, 5.0, 5.0, tr);
                 if (t > 10.0 && t < 10.09) tr.freeFall = true;   // 4 cm drop when it is put down
                 if (t >= 10.09 && t < 10.15) tr.dyn[2] += 1.5 * exp(-(t - 10.09) / 0.01);
               },
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t >= 5 && t < 30) { rMover(s, f, 60 + 10 * sin(t)); return true; }
                 if (t >= 30 && t < 33) { rMover(s, f, 70 + (t - 30) * 85); return true; }
                 rEmpty(s, f);
                 return true;
               },
               [](double t) { return co2Ambient(t) + (t > 5 && t < 30 ? 2.0 * (t - 5) : (t >= 30 ? 50.0 * exp(-(t - 30) / 60.0) : 0.0)); },
               {{0, 5, "scene", "Tag armed, area empty"},
                {5, 10, "rescuer", "Rescuer picks the tag up and carries it"},
                {10, 30, "rescuer", "Puts it down (small drop), stays beside it breathing on it"},
                {30, 33, "rescuer", "Walks away"},
                {33, 110, "scene", "Area empty - hold-off runs out, tag arms again"}},
               [](const Outcome &o) { return o.placements >= 1 && o.holdOffs >= 1 && o.finalState == TAG_ARMED && o.alerts == 0 && o.maxLpi == 0; }});

  v.push_back({"T3", "false", "Passer-by rejection", "No alert - walkers rejected",
               "A person walks past the tag at about 1.2 m, three times, leaving the 3 m range between passes.",
               "Presence needs a target that stays put for 10 s (seen 80 % of the time). A walker moves more than 1.2 m or "
               "leaves within seconds, so each pass is rejected and the LPI stays 0.",
               60, 0, 103, imuStill,
               [](double t, RadarSim &s, RadarFrame &f) {
                 for (double t0 : {5.0, 23.0, 41.0}) if (rWalk(s, f, t, t0, 120, 120)) return true;
                 rEmpty(s, f);
                 return true;
               },
               co2Ambient,
               {{5, 11, "walker", "Walks past at 1.2 m"}, {23, 29, "walker", "Walks past again"}, {41, 47, "walker", "Third pass"}},
               [](const Outcome &o) { return o.walkRejects >= 1 && o.presences == 0 && o.maxLpi == 0; }});

  v.push_back({"T4", "victim", "Still person: presence and breathing", "LPI 55 - no alert (needs a second sensor)",
               "A person sits still 1.2 m in front of the radar, breathing 14 times a minute.",
               "Radar presence (+40) and the breathing rhythm (+15) give 55. That is below 75 on purpose: a rescuer standing "
               "still would look the same, so a second, independent sensor is required for an alert.",
               90, 0, 104, imuStill,
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t < 5) { rEmpty(s, f); return true; }
                 rPerson(s, f, t, 120, 14);
                 return true;
               },
               co2Ambient,
               {{0, 5, "scene", "Area empty"}, {5, 90, "victim", "Person sits still at 1.2 m, breathing 14 /min"}},
               [](const Outcome &o) { return o.presences >= 1 && o.breathings >= 1 && o.maxLpi == 55 && o.alerts == 0; }});

  v.push_back({"T5", "victim", "CO2 accumulation in a confined void", "LPI 25 - CO2 alone never alerts",
               "A person breathes inside a large box with the tag (radar turned away to show the CO2 channel on its own). "
               "CO2 rises about 150 ppm per minute.",
               "The CO2 rate must stay above 15 ppm/min for 60 s and add 30 ppm. It is counted (+25), but one sensor can "
               "never reach 75.",
               240, 0, 105, imuStill, empty,
               [](double t) { return co2Void(t, 20, 150); },
               {{0, 20, "scene", "Box closed, CO2 normal"}, {20, 240, "victim", "Person breathing in the box: CO2 rising ~150 ppm/min"}},
               [](const Outcome &o) { return o.co2PtsSeen && o.maxLpi == 25 && o.alerts == 0; }});

  v.push_back({"T6", "false", "Rescuer breath puff", "No alert - puff rejected",
               "A rescuer leans in, exhales once onto the CO2 sensor, then steps back.",
               "A breath puff makes the reading jump 60+ ppm between two readings and then decay. A void filled by a victim "
               "never jumps like that, so the puff blocks CO2 evidence for 2 minutes and is never counted.",
               120, 0, 106, imuStill,
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t >= 12 && t < 17) { rMover(s, f, 40); return true; }
                 if (t >= 17 && t < 20) { rMover(s, f, 40 + (t - 17) * 100); return true; }
                 rEmpty(s, f);
                 return true;
               },
               [](double t) { return (t > 15 && t < 18) ? 5000.0 : co2Ambient(t); },
               {{12, 15, "rescuer", "Rescuer leans in"}, {15, 18, "rescuer", "Exhales once onto the CO2 sensor"},
                {18, 20, "rescuer", "Steps back"}, {20, 120, "scene", "Area empty"}},
               [](const Outcome &o) { return o.puffs >= 1 && o.co2Rises == 0 && o.alerts == 0 && o.maxLpi == 0; }});

  {
    const std::vector<Knock> ks = groups(5.0, 6, 2, 4, 0.5, 0.2, 107);
    v.push_back({"T7", "victim", "Victim tapping", "LPI 20 - two tap groups confirmed",
                 "Someone knocks firmly on the surface 15-30 cm from the tag, 4 times at 2 knocks per second, pauses, "
                 "and knocks 4 times again.",
                 "The IMU confirms each tap pattern (3+ sharp knocks with a human rhythm). The first group alone could be a "
                 "bumped table, so the +20 comes with the second group. Alone it cannot alert.",
                 20, 0, 107, [ks](double t, Truth &tr) { addKnocks(ks, t, tr); }, empty, co2Ambient,
                 {{5, 7, "victim", "4 firm knocks, 2 per second"}, {11, 13, "victim", "Pause, then 4 knocks again"}},
                 [](const Outcome &o) { return o.patterns >= 2 && o.maxLpi == 20 && o.alerts == 0; }});
  }
  {
    std::mt19937 rng(108);
    std::vector<Knock> ks = knockTrain(5.0, 18, 1.0 / 6.0, 0.3, rng, 100, 250, 0.12);
    const std::vector<Knock> ks2 = knockTrain(12.0, 18, 1.0 / 6.0, 0.3, rng, 100, 250, 0.12);
    ks.insert(ks.end(), ks2.begin(), ks2.end());
    v.push_back({"T8", "victim", "Fast knocking (frightened victim)", "LPI 20 - pattern, not vibration",
                 "A frightened victim knocks rapidly: 6 knocks per second for 3 s, stops, and does it again.",
                 "Fast human knocking has uneven timing and force, so it is confirmed as a tap pattern and not mistaken for "
                 "machine vibration. The second burst makes the +20 count.",
                 20, 0, 108, [ks](double t, Truth &tr) { addKnocks(ks, t, tr); }, empty, co2Ambient,
                 {{5, 8, "victim", "Rapid knocking, 6 per second"}, {12, 15, "victim", "Again after a pause"}},
                 [](const Outcome &o) { return o.patterns >= 2 && o.vibrations == 0 && o.maxLpi == 20 && o.alerts == 0; }});
  }
  v.push_back({"T9", "false", "Ambient vibration rejection", "No alert - vibration is not knocking",
               "A vibrating phone (or a small motor) touches the surface near the tag for 9 s.",
               "Continuous vibration is recognised as such: knocks are not counted while it lasts, so a machine cannot "
               "fake a tap pattern.",
               20, 0, 109, [](double t, Truth &tr) { if (t > 5 && t < 14) machinery(t, tr, 0.06); }, empty, co2Ambient,
               {{5, 14, "machine", "Phone vibrating on the surface"}},
               [](const Outcome &o) { return o.vibrations >= 1 && o.patterns == 0 && o.maxLpi == 0; }});

  {
    const std::vector<Knock> ks = groups(110.0, 20, 10, 4, 0.5, 0.2, 110);
    v.push_back({"T10", "victim", "Full victim simulation", "VICTIM ALERT",
                 "A volunteer lies still 1.2 m from the tag in a covered space before it is placed. CO2 rises about 60 ppm/min. "
                 "After the tag arms, the volunteer knocks 4 times every 20 s.",
                 "Radar presence (+40) + breathing (+15) + knocking (+20) + rising CO2 (+25): three independent sensors agree "
                 "and the LPI passes 75 for 3 s, so the VICTIM ALERT is raised. Nothing counted during the hold-off.",
                 300, -1, 110, [ks](double t, Truth &tr) { addKnocks(ks, t, tr); },
                 [](double t, RadarSim &s, RadarFrame &f) {
                   rPerson(s, f, t, 120, 15);
                   if (inKnock(t, 110.0, 20, 10, 2.0)) knockBurst(s, f, 120);
                   return true;
                 },
                 [](double t) { return co2Void(t, 0, 60); },
                 {{0, 60, "scene", "Tag placed - 60 s hold-off"}, {0, 300, "victim", "Volunteer lies still at 1.2 m, breathing 15 /min; CO2 rising"},
                  {110, 300, "victim", "Knocks 4 times every 20 s"}},
                 [](const Outcome &o) { return o.alerts >= 1; }});
  }
  v.push_back({"T11", "safety", "Structural shift (rescuer safety)", "Safety flag - no victim alert",
               "Debris settles and the tag's base tilts by 12 degrees and stays there.",
               "A lasting tilt of 5 degrees or more raises the structural-shift safety flag for the rescuers. It is not a "
               "sign of life, so the LPI is unaffected.",
               30, 0, 111, [](double t, Truth &tr) { rampRoll(t, 5.0, 1.0, 12.0, tr); }, empty, co2Ambient,
               {{5, 6, "debris", "Base tilts 12 degrees and stays"}},
               [](const Outcome &o) { return o.shifts >= 1 && o.alerts == 0 && o.maxLpi == 0; }});

  v.push_back({"T12", "safety", "Radar fault and auto-recovery", "Fault detected, recovered; others keep running",
               "A person sits still at 1.5 m. The radar's TX wire is disconnected for 5 s, then reconnected.",
               "After 2 s without frames the radar is declared faulty and its evidence is dropped (no stale +40). The CO2 "
               "sensor and IMU keep working. When frames return the radar recovers and presence is confirmed again.",
               50, 0, 112, imuStill,
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t >= 20 && t < 25) return false;
                 rPerson(s, f, t, 150, 14);
                 return true;
               },
               co2Ambient,
               {{0, 50, "victim", "Person sits still at 1.5 m"}, {20, 25, "fault", "Radar TX wire disconnected"}},
               [](const Outcome &o) { return o.radarFaults >= 1 && o.radarRecoveries >= 1 && o.alerts == 0; }});

  // ===== Extra false cases and situations judges ask about =====
  v.push_back({"X1", "false", "Rescuer standing still in front of the tag", "LPI 55 at most - no alert",
               "A rescuer stands still 1.5 m from the tag for two minutes, breathing normally.",
               "To the radar a still rescuer looks exactly like a victim (presence +40, breathing +15 = 55). Because one "
               "sensor type can never reach 75, the rescuer cannot cause a victim alert.",
               150, 0, 113, imuStill,
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t < 5) { rEmpty(s, f); return true; }
                 rPerson(s, f, t, 150, 16);
                 return true;
               },
               co2Ambient,
               {{5, 150, "rescuer", "Rescuer stands still at 1.5 m"}},
               [](const Outcome &o) { return o.presences >= 1 && o.maxLpi <= 55 && o.alerts == 0; }});

  v.push_back({"X2", "false", "Rescuers walking past while CO2 rises", "No alert - CO2 rise put on hold",
               "A rescue team works nearby: people walk past the tag four times while their breath raises the CO2 in the "
               "space for two minutes, then it levels off.",
               "A CO2 rise that starts within 90 s of people passing is put on hold. It counts only if CO2 is still rising "
               "60 s after their breath has cleared. Here it levels off, so the +25 is never given.",
               300, 0, 114, imuStill,
               [](double t, RadarSim &s, RadarFrame &f) {
                 for (double t0 : {20.0, 50.0, 80.0, 110.0}) if (rWalk(s, f, t, t0, 110, 100)) return true;
                 rEmpty(s, f);
                 return true;
               },
               [](double t) { return t < 30 ? co2Ambient(t) : co2Ambient(t) + 40.0 * (fmin(t, 150.0) - 30) / 60.0; },
               {{20, 120, "walker", "Rescuers walk past the tag (4 times)"}, {30, 150, "rescuer", "Their breath raises the CO2"},
                {150, 300, "scene", "CO2 levels off"}},
               [](const Outcome &o) { return o.accumulationSeen && !o.co2PtsSeen && o.ignored >= 1 && o.alerts == 0; }});

  v.push_back({"X3", "false", "Rescuers breathe into the void while placing", "No alert - old CO2 not counted",
               "Two rescuers lean into a semi-enclosed void for 50 s while placing the tag. Their breath raises the CO2 "
               "and it stays high after they leave.",
               "Evidence from before arming only counts if it keeps growing afterwards. The CO2 stays flat after arming, so "
               "it is not counted - the rescuers' own breath cannot produce +25.",
               240, -1, 115,
               [](double t, Truth &tr) { imuHandle(t, 2.0, 6.0, tr); },
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t < 50) { rMover(s, f, 50 + 15 * sin(t)); return true; }
                 if (t < 53) { rMover(s, f, 60 + (t - 50) * 85); return true; }
                 rEmpty(s, f);
                 return true;
               },
               [](double t) { return t < 0 ? co2Ambient(t) : co2Ambient(t) + (t < 50 ? 5.0 * t : 250.0 * exp(-(t - 50) / 3600.0)); },
               {{0, 50, "rescuer", "Rescuers leaning in, placing the tag, breathing into the void"},
                {50, 53, "rescuer", "They leave"}, {53, 240, "scene", "CO2 stays high (poor ventilation)"}},
               [](const Outcome &o) { return o.accumulationSeen && !o.co2PtsSeen && o.alerts == 0 && o.maxLpi == 0; }});

  v.push_back({"X4", "false", "Machinery running next to the tag", "No alert - radar ignored while vibrating",
               "A generator next to the tag shakes it for 30 s.",
               "A shaking tag fills every radar gate with motion. While the IMU reports vibration the radar is not "
               "counted, and the IMU does not count knocks, so machinery cannot raise the LPI.",
               60, 0, 116, [](double t, Truth &tr) { if (t > 10 && t < 40) machinery(t, tr, 0.08); },
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t > 10 && t < 40) rShaking(s, f); else rEmpty(s, f);
                 return true;
               },
               co2Ambient,
               {{10, 40, "machine", "Generator running - tag shaking"}},
               [](const Outcome &o) { return o.vibrations >= 1 && o.alerts == 0 && o.maxLpi == 0; }});

  v.push_back({"X5", "false", "Footsteps near the tag", "No alert - footsteps are not knocks",
               "Rescuers walk around the tag for 45 s; their footsteps shake the floor.",
               "Footsteps are soft, low-frequency thumps with a slow onset. The IMU's knock tests (frequency, onset, decay, "
               "rhythm) reject them, and the walkers themselves are rejected by the radar.",
               60, 0, 117, [](double t, Truth &tr) { if (t > 5 && t < 50) footsteps(t, tr, 0.08, 25); },
               [](double t, RadarSim &s, RadarFrame &f) {
                 for (double t0 : {6.0, 28.0}) if (rWalk(s, f, t, t0, 90, 90)) return true;
                 rEmpty(s, f);
                 return true;
               },
               co2Ambient,
               {{5, 50, "walker", "Rescuers walking around the tag"}},
               [](const Outcome &o) { return o.patterns == 0 && o.alerts == 0 && o.maxLpi == 0; }});

  {
    const std::vector<Knock> ks = groups(8.0, 15, 15, 4, 0.5, 0.2, 118);
    v.push_back({"X6", "victim", "Victim who keeps knocking", "VICTIM ALERT",
                 "A conscious victim 1.3 m from the tag in a large, ventilated void (no CO2 rise) breathes normally and knocks "
                 "4 times every 15 s.",
                 "Each knock moves the arm and fills the radar gate for a moment. Those samples are left out of the breathing "
                 "analysis, so the rhythm is still found: presence 40 + breathing 15 + knocking 20 = 75, VICTIM ALERT.",
                 240, 0, 118, [ks](double t, Truth &tr) { addKnocks(ks, t, tr); },
                 [](double t, RadarSim &s, RadarFrame &f) {
                   rPerson(s, f, t, 130, 16);
                   if (inKnock(t, 8.0, 15, 15, 2.0)) knockBurst(s, f, 130);
                   return true;
                 },
                 co2Ambient,
                 {{0, 240, "victim", "Victim at 1.3 m, breathing 16 /min"}, {8, 240, "victim", "Knocks 4 times every 15 s"}},
                 [](const Outcome &o) { return o.breathings >= 1 && o.alerts >= 1; }});
  }
  v.push_back({"X7", "victim", "Unconscious victim (no movement)", "VICTIM ALERT without any knocking",
               "An unconscious victim lies 1.0 m from the tag in a small void (about 3 m3). No movement, no knocking; CO2 "
               "rises about 100 ppm/min.",
               "Presence (+40), breathing (+15) and the rising CO2 (+25) give 80: the tag finds a victim who cannot signal.",
               300, 0, 119, imuStill,
               [](double t, RadarSim &s, RadarFrame &f) { rPerson(s, f, t, 100, 12); return true; },
               [](double t) { return co2Void(t, 0, 100); },
               {{0, 300, "victim", "Unconscious victim at 1.0 m, breathing 12 /min; CO2 rising"}},
               [](const Outcome &o) { return o.alerts >= 1 && (o.alertComponents & LPI_BIT_IMU) == 0; }});

  v.push_back({"X8", "safety", "Secondary collapse during an alert", "Alert kept through the collapse",
               "A victim alert is active (presence, breathing, CO2). Debris knocks the tag: it falls 30 cm and lands 10 "
               "degrees tilted.",
               "The fall is detected (free fall + impact) and the secondary-collapse safety flag is raised. Scoring pauses "
               "for 15 s while the tag settles, but the VICTIM ALERT stays active - the victim is still there.",
               240, 0, 120, [](double t, Truth &tr) { imuDrop(t, 180.0, tr); },
               [](double t, RadarSim &s, RadarFrame &f) {
                 if (t >= 180 && t < 181) { rShaking(s, f); return true; }
                 rPerson(s, f, t, 120, 14);
                 return true;
               },
               [](double t) { return co2Void(t, 0, 80); },
               {{0, 240, "victim", "Victim at 1.2 m, breathing; CO2 rising"}, {180, 181, "debris", "Debris knocks the tag - 30 cm fall"}},
               [](const Outcome &o) {
                 return o.alerts >= 1 && o.firstAlertS < 180 && o.collapses >= 1 && o.settlings >= 1 && o.alertsOff == 0;
               }});
  return v;
}

// ---------------------------------------------------------------------------
// JSON output
// ---------------------------------------------------------------------------
static void jstr(FILE *f, const char *s) {
  fputc('"', f);
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') fputc('\\', f);
    fputc(*s, f);
  }
  fputc('"', f);
}

template <typename T>
static void jarrI(FILE *f, const char *name, const std::vector<T> &v) {
  fprintf(f, "\"%s\":[", name);
  for (size_t i = 0; i < v.size(); i++) fprintf(f, "%s%d", i ? "," : "", (int)v[i]);
  fputs("]", f);
}

static void jarrF(FILE *f, const char *name, const std::vector<float> &v, int decimals) {
  fprintf(f, "\"%s\":[", name);
  for (size_t i = 0; i < v.size(); i++) fprintf(f, "%s%.*f", i ? "," : "", decimals, v[i]);
  fputs("]", f);
}

int main(int argc, char **argv) {
  const char *outPath = argc > 1 ? argv[1] : "demo_data.json";
  const std::vector<DemoScene> scenarios = buildScenarios();
  FILE *f = fopen(outPath, "w");
  if (!f) {
    printf("cannot write %s\n", outPath);
    return 2;
  }
  fprintf(f, "{\"firmware\":\"VictimTag_ESP32S3 v1.0\",\"step\":0.5,\"constants\":{");
  fprintf(f, "\"presence\":%u,\"breathing\":%u,\"co2\":%u,\"imu\":%u,\"alert\":%u,\"hold\":%u,", LPI_RADAR_PRESENCE,
          LPI_RADAR_BREATHING, LPI_CO2_RISE, LPI_IMU_MOVEMENT, LPI_ALERT_THRESHOLD, LPI_HOLD_THRESHOLD);
  fprintf(f, "\"confirmS\":%.0f,\"clearS\":%.0f,\"holdoffS\":%.0f,\"settleS\":%.0f,\"rangeM\":%.1f,\"radarConfirmS\":%.0f,",
          FUSION_CONFIRM_MS / 1000.0, FUSION_CLEAR_MS / 1000.0, FUSION_HOLDOFF_MS / 1000.0, FUSION_SETTLE_MS / 1000.0,
          RADAR_RANGE_CM / 100.0, RADAR_CONFIRM_MS / 1000.0);
  fprintf(f, "\"radarDuty\":%.0f,\"walkM\":%.1f,\"holdS\":%.0f,\"co2Rate\":%.0f,\"co2SustainS\":%.0f,\"co2MinRise\":%.0f,"
             "\"puffJump\":%.0f,\"puffBlockS\":%.0f,\"passerS\":%.0f,\"shiftDeg\":%.0f,\"knocks\":%u},",
          RADAR_MIN_DUTY * 100, RADAR_WALK_CM / 100.0, RADAR_HOLD_MS / 1000.0, CO2_RATE_THRESHOLD, CO2_SUSTAIN_MS / 1000.0,
          CO2_MIN_RISE_PPM, CO2_PUFF_JUMP_PPM, CO2_PUFF_BLOCK_MS / 1000.0, FUSION_PASSERBY_MARGIN_MS / 1000.0,
          SHIFT_THRESHOLD_DEG, TAP_PATTERN_COUNT);
  fputs("\"scenarios\":[\n", f);

  int failed = 0;
  printf("%-4s %-46s %-8s %-6s %-7s %s\n", "ID", "Scenario", "Result", "maxLPI", "alerts", "key evidence");
  for (size_t i = 0; i < scenarios.size(); i++) {
    const DemoScene &sc = scenarios[i];
    const RunResult r = runScenario(sc);
    const Outcome &o = r.out;
    const bool ok = sc.check(o);
    if (!ok) failed++;
    printf("%-4s %-46s %-8s %-6d %-7u pres %u breath %u co2 %u/%s imu %u rej %u/%u puff %u vib %u shift %u coll %u holdoff %u\n",
           sc.id, sc.title, ok ? "PASS" : "FAIL", o.maxLpi, o.alerts, o.presences, o.breathings, o.co2Rises,
           o.co2PtsSeen ? "pts" : "-", o.patterns, o.walkRejects, o.co2Rejects, o.puffs, o.vibrations, o.shifts,
           o.collapses, o.holdOffs);

    fputs(i ? ",\n{" : "{", f);
    fputs("\"id\":", f); jstr(f, sc.id);
    fputs(",\"group\":", f); jstr(f, sc.group);
    fputs(",\"title\":", f); jstr(f, sc.title);
    fputs(",\"expect\":", f); jstr(f, sc.expect);
    fputs(",\"story\":", f); jstr(f, sc.story);
    fputs(",\"lesson\":", f); jstr(f, sc.lesson);
    fprintf(f, ",\"seconds\":%.0f,\"armedByKey\":%s,\"result\":\"%s\"", sc.seconds, sc.armAt >= 0 ? "true" : "false",
            ok ? "PASS" : "FAIL");
    fprintf(f, ",\"summary\":{\"maxLpi\":%d,\"alerts\":%u,\"firstAlertS\":%.1f,\"alertComponents\":%u,\"presences\":%u,"
               "\"breathings\":%u,\"radarRejects\":%u,\"co2Rises\":%u,\"co2Counted\":%s,\"co2Rejects\":%u,\"puffs\":%u,"
               "\"co2OnHold\":%u,\"patterns\":%u,\"knocks\":%u,\"vibrations\":%u,\"shifts\":%u,\"collapses\":%u,"
               "\"placements\":%u,\"holdOffs\":%u,\"settlings\":%u,\"radarFaults\":%u,\"radarRecoveries\":%u}",
            o.maxLpi, o.alerts, o.firstAlertS, o.alertComponents, o.presences, o.breathings, o.walkRejects, o.co2Rises,
            o.co2PtsSeen ? "true" : "false", o.co2Rejects, o.puffs, o.ignored, o.patterns, o.knocks, o.vibrations,
            o.shifts, o.collapses, o.placements, o.holdOffs, o.settlings, o.radarFaults, o.radarRecoveries);
    fputs(",\"segs\":[", f);
    for (size_t k = 0; k < sc.segs.size(); k++) {
      fprintf(f, "%s{\"t0\":%.1f,\"t1\":%.1f,\"actor\":", k ? "," : "", sc.segs[k].t0, sc.segs[k].t1);
      jstr(f, sc.segs[k].actor);
      fputs(",\"text\":", f);
      jstr(f, sc.segs[k].text);
      fputs("}", f);
    }
    fputs("],\"series\":{", f);
    jarrI(f, "st", r.s.st); fputc(',', f);
    jarrI(f, "lpi", r.s.lpi); fputc(',', f);
    jarrI(f, "comp", r.s.comp); fputc(',', f);
    jarrI(f, "flags", r.s.flags); fputc(',', f);
    jarrI(f, "wait", r.s.wait); fputc(',', f);
    jarrI(f, "gain", r.s.gain); fputc(',', f);
    jarrF(f, "dist", r.s.dist, 2); fputc(',', f);
    jarrF(f, "bpm", r.s.bpm, 1); fputc(',', f);
    jarrF(f, "ppm", r.s.ppm, 0); fputc(',', f);
    jarrF(f, "rate", r.s.rate, 1);
    fputs("},\"events\":[", f);
    for (size_t k = 0; k < r.events.size(); k++) {
      const Ev &e = r.events[k];
      fprintf(f, "%s[%.2f,", k ? "," : "", e.t);
      jstr(f, e.src); fputc(',', f);
      jstr(f, e.name); fputc(',', f);
      jstr(f, e.reason);
      fprintf(f, ",%u,%.2f,%.2f,%.2f]", e.count, e.v1, e.v2, e.v3);
    }
    fputs("]}", f);
  }
  fputs("\n]}\n", f);
  fclose(f);
  printf("\n%zu scenarios, %d as expected, %d not\n", scenarios.size(), (int)scenarios.size() - failed, failed);
  return failed == 0 ? 0 : 1;
}
