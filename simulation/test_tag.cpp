// Software-in-the-loop tests of the victim tag engines (VictimTag_ESP32S3 v1.0):
// LD2410C frame parser, radar presence / passer-by / breathing detector, SCD40
// CO2 accumulation detector and the Fusion Core. The engines are extracted
// verbatim from the firmware by run_tests.sh.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <functional>
#include <random>
#include <vector>

#include "tag_engine.inc"
#include "sim_tag.h"

static int g_pass = 0, g_fail = 0;
static void check(bool ok, const char *name, const char *detail) {
  printf("%-66s %s | %s\n", name, ok ? "PASS" : "FAIL", detail);
  if (ok) g_pass++; else g_fail++;
}

static std::vector<TagEvent> g_ev;
static void onTagEvent(const TagEvent &e) { g_ev.push_back(e); }
static int countEv(TagEventType t, TagReason r = (TagReason)255) {
  int n = 0;
  for (const TagEvent &e : g_ev) if (e.type == t && (r == (TagReason)255 || e.reason == r)) n++;
  return n;
}
static const TagEvent *firstEv(TagEventType t) {
  for (const TagEvent &e : g_ev) if (e.type == t) return &e;
  return nullptr;
}

static std::vector<uint8_t> encodeAck(uint16_t cmd, uint16_t status, const std::vector<uint8_t> &data) {
  std::vector<uint8_t> p;
  put16(p, cmd | 0x0100);
  put16(p, status);
  p.insert(p.end(), data.begin(), data.end());
  std::vector<uint8_t> out = {0xFD, 0xFC, 0xFB, 0xFA};
  put16(out, (uint16_t)p.size());
  out.insert(out.end(), p.begin(), p.end());
  out.insert(out.end(), {0x04, 0x03, 0x02, 0x01});
  return out;
}

static void testParser() {
  printf("\n=== LD2410C parser ===\n");
  std::mt19937 rng(7);
  RadarFrame f = {};
  f.target = RADAR_BOTH; f.movingCm = 123; f.movingEnergy = 45; f.stillCm = 256; f.stillEnergy = 67; f.detectCm = 260;
  for (int i = 0; i < 9; i++) { f.gateMoving[i] = (uint8_t)(10 + i); f.gateStill[i] = (uint8_t)(0xF4 - i); }  // header-like bytes
  std::vector<uint8_t> eng = encodeReport(f, true);
  {
    Ld2410Parser p; int frames = 0; RadarFrame got = {};
    for (uint8_t b : eng) if (p.push(b) == Ld2410Parser::LD_FRAME) { frames++; got = p.frame(); }
    bool ok = frames == 1 && got.engineering && got.target == RADAR_BOTH && got.movingCm == 123 && got.movingEnergy == 45 &&
              got.stillCm == 256 && got.stillEnergy == 67 && got.maxMovingGate == 8 && got.maxStillGate == 8 &&
              got.gateMoving[8] == 18 && got.gateStill[0] == 0xF4 && got.gateStill[8] == 0xEC;
    char d[160]; snprintf(d, sizeof d, "len %u, frames %d, gates 0..8 decoded (incl. 0xF4.. values)", (unsigned)eng.size(), frames);
    check(ok, "PAR  engineering frame (35-byte payload) decoded", d);
  }
  {
    Ld2410Parser p; int frames = 0; RadarFrame got = {};
    for (uint8_t b : encodeReport(f, true, false)) if (p.push(b) == Ld2410Parser::LD_FRAME) { frames++; got = p.frame(); }
    check(frames == 1 && got.engineering && got.gateStill[8] == 0xEC, "PAR  engineering frame without the 2 extra bytes", "older firmware layout");
  }
  {
    Ld2410Parser p; int frames = 0; RadarFrame got = {};
    for (uint8_t b : encodeReport(f, false)) if (p.push(b) == Ld2410Parser::LD_FRAME) { frames++; got = p.frame(); }
    check(frames == 1 && !got.engineering && got.stillCm == 256, "PAR  basic frame decoded", "13-byte payload");
  }
  {
    // FW 2.44+: target state 0x04-0x06 = auto-threshold status, not a target
    int wrong = 0;
    for (uint8_t st = 4; st <= 6; st++) {
      RadarFrame g = f; g.target = st;
      Ld2410Parser p; RadarFrame got = {};
      for (uint8_t b : encodeReport(g, true)) if (p.push(b) == Ld2410Parser::LD_FRAME) got = p.frame();
      if (got.target != RADAR_NONE) wrong++;
    }
    check(wrong == 0, "PAR  target state 4-6 (auto-threshold status) is not a target", wrong ? "misread" : "ignored");
  }
  {
    // garbage, split chunks, a corrupted frame, then good frames
    std::vector<uint8_t> stream;
    for (int i = 0; i < 37; i++) stream.push_back((uint8_t)rng());
    std::vector<uint8_t> bad = eng; bad[bad.size() - 2] ^= 0xFF;           // corrupt the tail
    stream.insert(stream.end(), bad.begin(), bad.end());
    for (int k = 0; k < 5; k++) stream.insert(stream.end(), eng.begin(), eng.end());
    std::vector<uint8_t> bad2 = eng; bad2[4] = 0xFF; bad2[5] = 0x7F;         // absurd length
    stream.insert(stream.end(), bad2.begin(), bad2.end());
    stream.insert(stream.end(), eng.begin(), eng.end());
    Ld2410Parser p; int frames = 0;
    for (uint8_t b : stream) if (p.push(b) == Ld2410Parser::LD_FRAME) frames++;
    char d[96]; snprintf(d, sizeof d, "good frames %d of 6, errors %u", frames, (unsigned)p.errors());
    check(frames == 6 && p.errors() >= 2, "PAR  resync after garbage, bad tail and bad length", d);
  }
  {
    std::vector<uint8_t> params = {0xAA, 8, 4, 4, 50, 50, 40, 30, 20, 15, 15, 15, 15, 0, 0, 40, 40, 30, 30, 20, 20, 20, 1, 0};
    std::vector<uint8_t> stream = encodeAck(0x0061, 0, params);
    std::vector<uint8_t> fw = encodeAck(0x00A0, 0, {0x00, 0x01, 0x04, 0x02, 0x11, 0x25, 0x02, 0x23});
    stream.insert(stream.end(), eng.begin(), eng.end());
    stream.insert(stream.end(), fw.begin(), fw.end());
    Ld2410Parser p; int acks = 0, frames = 0; RadarAck a1 = {}, a2 = {};
    for (uint8_t b : stream) {
      const Ld2410Parser::Result r = p.push(b);
      if (r == Ld2410Parser::LD_ACK) { if (acks == 0) a1 = p.ack(); else a2 = p.ack(); acks++; }
      if (r == Ld2410Parser::LD_FRAME) frames++;
    }
    bool ok = acks == 2 && frames == 1 && a1.command == 0x0061 && a1.status == 0 && a1.length == 24 && a1.data[0] == 0xAA &&
              a1.data[2] == 4 && a1.data[22] == 1 && a2.command == 0x00A0 && a2.data[3] == 0x02 && a2.data[2] == 0x04;
    check(ok, "PAR  ACKs (read parameters, firmware) between report frames", "command, status, payload");
  }
}

static void testRadar() {
  printf("\n=== Radar presence, passer-by and breathing ===\n");
  char d[200];
  // Empty scene
  {
    g_ev.clear(); RadarSim s(1); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(600, [&](double, RadarFrame &f) { emptyGates(s, f); f.target = RADAR_NONE; });
    snprintf(d, sizeof d, "presence %d, breathing %d, rejections %d", countEv(TEV_PRESENCE_ON), countEv(TEV_BREATHING_ON),
             countEv(TEV_PRESENCE_REJECTED));
    check(countEv(TEV_PRESENCE_ON) == 0 && countEv(TEV_BREATHING_ON) == 0, "RAD  empty scene 10 min -> nothing", d);
  }
  // Still breathing person, several distances and rates
  int found = 0, total = 0, breathFound = 0; double worstErr = 0, worstConfirm = 0, worstBreathT = 0;
  const double dists[] = {60, 120, 200, 270};
  const double rates[] = {10, 15, 22, 30};
  for (double cm : dists) for (double bpm : rates) {
    g_ev.clear(); RadarSim s((unsigned)(cm * 7 + bpm)); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(90, [&](double t, RadarFrame &f) { breathingPerson(s, f, t, cm, bpm, 6.0, 1.5); });
    total++;
    const TagEvent *p = firstEv(TEV_PRESENCE_ON), *b = firstEv(TEV_BREATHING_ON);
    if (p) { found++; if (p->timeMs / 1000.0 > worstConfirm) worstConfirm = p->timeMs / 1000.0; }
    if (b) {
      breathFound++;
      worstErr = fmax(worstErr, fabs(b->value1 - bpm));
      worstBreathT = fmax(worstBreathT, b->timeMs / 1000.0);
    }
  }
  snprintf(d, sizeof d, "presence %d/%d (by %.1f s), breathing %d/%d (by %.0f s, worst rate error %.1f /min)", found, total,
           worstConfirm, breathFound, total, worstBreathT, worstErr);
  check(found == total && breathFound == total && worstErr <= 2.5 && worstConfirm <= 11.5, "RAD  still breathing person 0.6-2.7 m, 10-30 /min", d);

  // Breathing at the limits
  {
    int ok = 0;
    for (double bpm : {8.5, 38.0}) {
      g_ev.clear(); RadarSim s((unsigned)bpm); RadarRun r; r.det.setEventHandler(onTagEvent);
      r.run(120, [&](double t, RadarFrame &f) { breathingPerson(s, f, t, 150, bpm, 6.0, 1.0); });
      const TagEvent *b = firstEv(TEV_BREATHING_ON);
      if (b && fabs(b->value1 - bpm) < 0.15 * bpm) ok++;
    }
    snprintf(d, sizeof d, "%d/2 of 8.5 and 38 /min found within 15 %%", ok);
    check(ok == 2, "RAD  breathing at the ends of the range (8.5, 38 /min)", d);
  }
  // Still person with no rhythm (random fluctuation) -> presence but no breathing
  {
    int falseBreath = 0, presence = 0;
    for (int seed = 0; seed < 20; seed++) {
      g_ev.clear(); RadarSim s(100 + seed); RadarRun r; r.det.setEventHandler(onTagEvent);
      r.run(180, [&](double t, RadarFrame &f) { breathingPerson(s, f, t, 150, 15, 0.0, 4.0); });
      if (countEv(TEV_PRESENCE_ON)) presence++;
      if (countEv(TEV_BREATHING_ON)) falseBreath++;
    }
    snprintf(d, sizeof d, "presence %d/20, false breathing %d/20 (3 min each, coloured noise)", presence, falseBreath);
    check(presence == 20 && falseBreath == 0, "RAD  stationary target without a rhythm", d);
  }
  // Person walking through the range
  {
    int falsePresence = 0, rejected = 0;
    for (int k = 0; k < 10; k++) {
      g_ev.clear(); RadarSim s(200 + k); RadarRun r; r.det.setEventHandler(onTagEvent);
      const double speed = 60 + 10 * k;          // cm/s
      r.run(40, [&](double t, RadarFrame &f) {
        emptyGates(s, f);
        const double x = -350 + speed * (t - 2);  // walks past at 80 cm lateral offset
        const double cm = sqrt(x * x + 80 * 80);
        if (t > 2 && cm < 300) {
          const int g = (int)(cm / 75 + 0.5);
          f.gateMoving[g] = clampE(75 + s.white(8));
          f.target = RADAR_MOVING; f.movingCm = (uint16_t)cm; f.movingEnergy = f.gateMoving[g]; f.detectCm = (uint16_t)cm;
        } else f.target = RADAR_NONE;
      });
      if (countEv(TEV_PRESENCE_ON)) falsePresence++;
      if (countEv(TEV_PRESENCE_REJECTED, TR_WALKING) + countEv(TEV_PRESENCE_REJECTED, TR_TRANSIENT)) rejected++;
    }
    snprintf(d, sizeof d, "false presence %d/10, rejected as walking/transient %d/10 (0.6-1.5 m/s)", falsePresence, rejected);
    check(falsePresence == 0 && rejected == 10, "RAD  person walking past the tag", d);
  }
  // Passer-by at constant range for a few seconds
  {
    g_ev.clear(); RadarSim s(300); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(30, [&](double t, RadarFrame &f) {
      emptyGates(s, f);
      if (t > 5 && t < 11) { f.target = RADAR_MOVING; f.movingCm = (uint16_t)(200 + s.white(10)); f.movingEnergy = 70; f.gateMoving[3] = 70; }
      else f.target = RADAR_NONE;
    });
    snprintf(d, sizeof d, "presence %d, transient rejections %d", countEv(TEV_PRESENCE_ON), countEv(TEV_PRESENCE_REJECTED, TR_TRANSIENT));
    check(countEv(TEV_PRESENCE_ON) == 0 && countEv(TEV_PRESENCE_REJECTED, TR_TRANSIENT) == 1, "RAD  6 s passer-by at 2 m", d);
  }
  // Target beyond the range
  {
    g_ev.clear(); RadarSim s(301); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(60, [&](double t, RadarFrame &f) { breathingPerson(s, f, t, 380, 15, 6, 1.5); });
    check(countEv(TEV_PRESENCE_ON) == 0, "RAD  breathing person at 3.8 m (outside the 3 m range)", "ignored");
  }
  // Victim moving occasionally keeps presence; brief dropouts tolerated
  {
    g_ev.clear(); RadarSim s(302); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(120, [&](double t, RadarFrame &f) {
      breathingPerson(s, f, t, 150, 14, 6, 1.5);
      if (fmod(t, 30) > 20 && fmod(t, 30) < 22) { f.target = RADAR_BOTH; f.movingCm = 150; f.movingEnergy = 60; f.gateMoving[2] = 60; }
      if (t > 60 && t < 63) f.target = RADAR_NONE;      // 3 s dropout
    });
    snprintf(d, sizeof d, "presence on %d, off %d", countEv(TEV_PRESENCE_ON), countEv(TEV_PRESENCE_OFF));
    check(countEv(TEV_PRESENCE_ON) == 1 && countEv(TEV_PRESENCE_OFF) == 0, "RAD  victim moving now and then, 3 s dropout", d);
  }
  // Firmware that leaves the stationary distance at 0 (vendor examples, Tasmota captures)
  {
    int ok = 0;
    for (double cm : {170.0, 260.0}) {
      g_ev.clear(); RadarSim s((unsigned)cm + 400); RadarRun r; r.det.setEventHandler(onTagEvent);
      r.run(90, [&](double t, RadarFrame &f) { breathingPerson(s, f, t, cm, 15, 6, 1.5); f.stillCm = 0; f.detectCm = 0; });
      const TagEvent *p = firstEv(TEV_PRESENCE_ON), *b = firstEv(TEV_BREATHING_ON);
      if (p && fabs(p->value1 * 100 - cm) < 80 && b && fabs(b->value1 - 15) < 2) ok++;
    }
    snprintf(d, sizeof d, "%d/2 with presence at the right distance and breathing found", ok);
    check(ok == 2, "RAD  stationary distance field 0: distance from the gate energies", d);
  }
  {
    g_ev.clear(); RadarSim s(410); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(60, [&](double t, RadarFrame &f) { breathingPerson(s, f, t, 330, 15, 6, 1.5); f.stillCm = 0; f.detectCm = 0; });
    check(countEv(TEV_PRESENCE_ON) == 0, "RAD  distance 0 with the energy only beyond 3 m -> not counted",
          countEv(TEV_PRESENCE_ON) ? "counted" : "ignored");
  }
  // Frames stamped 1 ms after the radar task read its clock (task timing)
  {
    g_ev.clear(); RadarSim s(420); RadarDetector det; Ld2410Parser parser; det.setEventHandler(onTagEvent);
    for (uint32_t t = 0; t < 60000; t += 100) {
      RadarFrame f = {}; breathingPerson(s, f, t / 1000.0, 150, 15, 6, 1.5);
      for (uint8_t b : encodeReport(f, true)) if (parser.push(b) == Ld2410Parser::LD_FRAME) det.addFrame(parser.frame(), t + 1);
      det.tick(t);                                   // tick with the older time
    }
    snprintf(d, sizeof d, "presence %d, transient/false ends %d", countEv(TEV_PRESENCE_ON),
             countEv(TEV_PRESENCE_REJECTED) + countEv(TEV_PRESENCE_OFF));
    check(countEv(TEV_PRESENCE_ON) == 1 && countEv(TEV_PRESENCE_REJECTED) == 0 && countEv(TEV_PRESENCE_OFF) == 0,
          "RAD  frame times 1 ms ahead of the task clock -> no false loss", d);
  }
  // Fan / machine: steady moving target, no breathing rhythm
  {
    g_ev.clear(); RadarSim s(303); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(120, [&](double, RadarFrame &f) {
      emptyGates(s, f);
      f.gateMoving[1] = clampE(70 + s.white(10));
      f.gateStill[1] = clampE(35 + s.white(6));
      f.target = RADAR_MOVING; f.movingCm = 100; f.movingEnergy = f.gateMoving[1];
    });
    snprintf(d, sizeof d, "presence %d, breathing %d (fusion max 40 < 75)", countEv(TEV_PRESENCE_ON), countEv(TEV_BREATHING_ON));
    check(countEv(TEV_BREATHING_ON) == 0, "RAD  fan / machine at 1 m -> no breathing rhythm", d);
  }
  // Person vanishes (no radar evidence): a confirmed presence is held for
  // RADAR_HOLD_MS, because a very still person can fade to ambient for minutes
  {
    g_ev.clear(); RadarSim s(304); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(240, [&](double t, RadarFrame &f) { if (t < 50) breathingPerson(s, f, t, 120, 16, 6, 1.5); else { emptyGates(s, f); f.target = RADAR_NONE; } });
    const TagEvent *off = firstEv(TEV_PRESENCE_OFF), *boff = firstEv(TEV_BREATHING_OFF);
    snprintf(d, sizeof d, "breathing off at %.0f s, presence off at %.0f s (evidence ended at 50 s, hold %.0f s)",
             boff ? boff->timeMs / 1000.0 : -1.0, off ? off->timeMs / 1000.0 : -1.0, RADAR_HOLD_MS / 1000.0);
    check(off && off->timeMs >= 49500 + RADAR_HOLD_MS && off->timeMs <= 50000 + RADAR_HOLD_MS + 1500 && boff && boff->timeMs < 75000,
          "RAD  evidence stops -> breathing ends, presence held 2 min", d);
  }
  // Person gets up and walks out of the range -> presence ends quickly
  {
    g_ev.clear(); RadarSim s(305); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(90, [&](double t, RadarFrame &f) {
      if (t < 40) { breathingPerson(s, f, t, 150, 15, 6, 1.5); return; }
      emptyGates(s, f);
      const double cm = 150 + 100 * (t - 40);                  // walks away at 1 m/s
      if (cm < 300) { const int g = (int)(cm / 75); f.gateMoving[g] = 80; f.target = RADAR_MOVING; f.movingCm = (uint16_t)cm; f.movingEnergy = 80; }
      else f.target = RADAR_NONE;
    });
    const TagEvent *off = firstEv(TEV_PRESENCE_OFF);
    snprintf(d, sizeof d, "presence off at %.1f s (left the range at ~41.5 s)", off ? off->timeMs / 1000.0 : -1.0);
    check(off && off->timeMs < 50000, "RAD  person walks out of the range -> presence ends within ~8 s", d);
  }
  // Chip reports no target although the stationary gate energy is above its
  // threshold ("motion-first" latching: a victim already still at power-up)
  {
    g_ev.clear(); RadarSim s(306); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(60, [&](double t, RadarFrame &f) { breathingPerson(s, f, t, 200, 14, 6, 1.5); f.target = RADAR_NONE; f.stillCm = 0; });
    const TagEvent *p = firstEv(TEV_PRESENCE_ON);
    snprintf(d, sizeof d, "presence %s at %.2f m from the gate energies", p ? "confirmed" : "NOT confirmed", p ? p->value1 : 0.0);
    check(p != nullptr, "RAD  motionless victim the chip never latched -> found from gate energies", d);
  }
  // Empty scene with gate energy just under the radar's thresholds -> nothing
  {
    g_ev.clear(); RadarSim s(307); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(300, [&](double, RadarFrame &f) { emptyGates(s, f); f.gateStill[2] = clampE(34 + s.white(3)); f.gateStill[3] = clampE(32 + s.white(3)); f.target = RADAR_NONE; });
    check(countEv(TEV_PRESENCE_ON) == 0, "RAD  clutter below the radar's gate thresholds -> no presence", countEv(TEV_PRESENCE_ON) ? "presence" : "nothing");
  }
  // Victim breathing and knocking every 15-30 s (each knock moves the arm 1.5-3 s)
  {
    int found = 0, total = 0, kept = 0; double worstErr = 0, worstT = 0;
    for (double cm : {100.0, 130.0, 200.0}) for (double every : {15.0, 20.0, 30.0}) for (int seed = 0; seed < 4; seed++) {
      g_ev.clear(); RadarSim s((unsigned)(cm * 3 + every * 11 + seed)); RadarRun r; r.det.setEventHandler(onTagEvent);
      std::mt19937 rng(seed + 7); std::uniform_real_distribution<double> len(1.5, 3.0), off(0.0, 5.0);
      double nextKnock = 12 + off(rng), knockEnd = 0;
      const double bpm = 12 + 2 * seed;
      r.run(240, [&](double t, RadarFrame &f) {
        breathingPerson(s, f, t, cm, bpm, 6.0, 1.5);
        if (t >= nextKnock) { knockEnd = t + len(rng); nextKnock += every; }
        if (t < knockEnd) knockBurst(s, f, cm);
      });
      total++;
      const TagEvent *b = firstEv(TEV_BREATHING_ON);
      if (b) { found++; worstErr = fmax(worstErr, fabs(b->value1 - bpm)); worstT = fmax(worstT, b->timeMs / 1000.0); }
      RadarStatus st; r.det.getStatus(r.t, st);
      if (st.breathing) kept++;
    }
    snprintf(d, sizeof d, "breathing found %d/%d (by %.0f s, worst error %.1f /min), still held at 4 min %d/%d", found, total,
             worstT, worstErr, kept, total);
    check(found >= total - 1 && worstErr <= 2.5 && kept >= total - 2, "RAD  knocking victim (1-2 m, knock every 15-30 s): breathing found", d);
  }
  // Still target without a rhythm, with knock-like bursts: no false breathing
  {
    int falseBreath = 0;
    for (int seed = 0; seed < 10; seed++) {
      g_ev.clear(); RadarSim s(500 + seed); RadarRun r; r.det.setEventHandler(onTagEvent);
      r.run(180, [&](double t, RadarFrame &f) {
        breathingPerson(s, f, t, 150, 15, 0.0, 4.0);
        if (fmod(t + seed, 20.0) < 2.0) knockBurst(s, f, 150);
      });
      if (countEv(TEV_BREATHING_ON)) falseBreath++;
    }
    snprintf(d, sizeof d, "false breathing %d/10", falseBreath);
    check(falseBreath == 0, "RAD  still target + movement bursts, no rhythm -> no breathing", d);
  }
  // Passer-by marks (used by the fusion against rescuers' breath)
  {
    // a person walking past is marked
    g_ev.clear(); RadarSim s(600); RadarRun r; r.det.setEventHandler(onTagEvent);
    r.run(40, [&](double t, RadarFrame &f) {
      emptyGates(s, f);
      const double x = -350 + 100 * (t - 2), cm = sqrt(x * x + 80 * 80);
      if (t > 2 && cm < 300) {
        const int g = (int)(cm / 75 + 0.5);
        f.gateMoving[g] = clampE(75 + s.white(8));
        f.target = RADAR_MOVING; f.movingCm = (uint16_t)cm; f.movingEnergy = f.gateMoving[g]; f.detectCm = (uint16_t)cm;
      } else f.target = RADAR_NONE;
    });
    RadarStatus a; r.det.getStatus(r.t, a);
    // a volunteer crawling in from 3 m to 1.2 m and staying is not a passer-by
    g_ev.clear(); RadarSim s2(601); RadarRun r2; r2.det.setEventHandler(onTagEvent);
    r2.run(120, [&](double t, RadarFrame &f) {
      if (t < 5) { emptyGates(s2, f); f.target = RADAR_NONE; return; }
      const double cm = t < 11 ? 300 - (t - 5) * 30 : 120;         // 6 s crawl, then lies still
      if (t < 11) {
        emptyGates(s2, f);
        const int g = (int)(cm / 75);
        f.gateMoving[g] = clampE(70 + s2.white(8));
        f.target = RADAR_MOVING; f.movingCm = (uint16_t)cm; f.movingEnergy = f.gateMoving[g]; f.detectCm = (uint16_t)cm;
      } else {
        breathingPerson(s2, f, t, cm, 14, 6.0, 1.5);
      }
    });
    RadarStatus b; r2.det.getStatus(r2.t, b);
    const int walk2 = countEv(TEV_PRESENCE_REJECTED, TR_WALKING);
    // a confirmed victim shifting 1.5 m is not a passer-by
    g_ev.clear(); RadarSim s3(602); RadarRun r3; r3.det.setEventHandler(onTagEvent);
    r3.run(120, [&](double t, RadarFrame &f) { breathingPerson(s3, f, t, t < 60 ? 100 : (t < 64 ? 100 + (t - 60) * 37 : 250), 14, 6.0, 1.5); });
    RadarStatus c; r3.det.getStatus(r3.t, c);
    snprintf(d, sizeof d, "walker marked %d | crawl-in: walking %d, marked %d, presence %d | shifting victim marked %d",
             a.passerBySeen, walk2, b.passerBySeen, b.presence, c.passerBySeen);
    check(a.passerBySeen && b.presence && !b.passerBySeen && c.presence && !c.passerBySeen,
          "RAD  passer-by marks: walker yes; victim crawling in or shifting no", d);
    // a rescuer who stood beside the tag (confirmed presence) and walks away is marked
    g_ev.clear(); RadarSim s4(603); RadarRun r4; r4.det.setEventHandler(onTagEvent);
    r4.run(60, [&](double t, RadarFrame &f) {
      if (t < 30) { breathingPerson(s4, f, t, 80, 15, 6.0, 1.5); return; }
      emptyGates(s4, f);
      const double cm = 80 + (t - 30) * 90;
      if (cm < 300) {
        const int g = (int)(cm / 75 + 0.5);
        f.gateMoving[g] = clampE(75 + s4.white(8));
        f.target = RADAR_MOVING; f.movingCm = (uint16_t)cm; f.movingEnergy = f.gateMoving[g]; f.detectCm = (uint16_t)cm;
      } else {
        f.target = RADAR_NONE;
      }
    });
    RadarStatus e4; r4.det.getStatus(r4.t, e4);
    const TagEvent *off4 = firstEv(TEV_PRESENCE_OFF);
    snprintf(d, sizeof d, "presence ended at %.1f s (walked away at 30 s), marked %d at %.1f s", off4 ? off4->timeMs / 1000.0 : -1.0,
             e4.passerBySeen, e4.lastPasserByMs / 1000.0);
    check(off4 && off4->timeMs < 40000 && e4.passerBySeen, "RAD  confirmed person who walks away -> marked as a passer-by", d);
  }
}

static void testCo2() {
  printf("\n=== CO2 accumulation ===\n");
  char d[200];
  {
    int falsePos = 0;
    for (int seed = 0; seed < 10; seed++) {
      g_ev.clear(); Co2Sim s(seed); Co2Run r; r.det.setEventHandler(onTagEvent);
      r.run(s, 3600, [&](double) { return 420.0; });
      falsePos += countEv(TEV_CO2_RISE_ON);
    }
    snprintf(d, sizeof d, "false accumulations %d in 10 h of ambient air (noise 6 ppm)", falsePos);
    check(falsePos == 0, "CO2  constant ambient 420 ppm, 10 x 1 h", d);
  }
  {
    int falsePos = 0;
    for (int seed = 0; seed < 10; seed++) {
      g_ev.clear(); Co2Sim s(50 + seed, 450); Co2Run r; r.det.setEventHandler(onTagEvent);
      std::mt19937 w(seed); std::normal_distribution<double> step(0, 1.5); double drift = 0;
      r.run(s, 3600, [&](double) { drift += step(w) * 0.1; if (drift > 80) drift = 80; if (drift < -80) drift = -80; return 450.0 + drift; });
      falsePos += countEv(TEV_CO2_RISE_ON);
    }
    snprintf(d, sizeof d, "false accumulations %d in 10 h (random walk +/-80 ppm)", falsePos);
    check(falsePos == 0, "CO2  wandering ambient (people in the building, HVAC)", d);
  }
  {
    g_ev.clear(); Co2Sim s(70); Co2Run r; r.det.setEventHandler(onTagEvent);
    r.run(s, 3600, [&](double t) { return 420.0 + 0.1 * t / 60.0 * 60.0 / 60.0 * 5; });   // +5 ppm/min drift
    check(countEv(TEV_CO2_RISE_ON) == 0, "CO2  slow drift +5 ppm/min for 1 h", countEv(TEV_CO2_RISE_ON) ? "accumulation" : "no accumulation");
  }
  // Victim breathing in voids of different sizes (0.3 L/min CO2 -> 300 ppm/min per m^3)
  {
    const double rates[] = {300, 60, 25, 18};
    const char *names[] = {"1 m^3", "5 m^3", "12 m^3", "17 m^3"};
    for (int i = 0; i < 4; i++) {
      g_ev.clear(); Co2Sim s(80 + i); Co2Run r; r.det.setEventHandler(onTagEvent);
      const double rate = rates[i];
      r.run(s, 900, [&](double t) { return t < 60 ? 430.0 : fmin(430.0 + rate * (t - 60) / 60.0, 40000.0); });
      const TagEvent *on = firstEv(TEV_CO2_RISE_ON);
      snprintf(d, sizeof d, "%s void (+%.0f ppm/min): detected %s%.0f s after breathing started", names[i], rate,
               on ? "" : "NOT ", on ? on->timeMs / 1000.0 - 60 : 0.0);
      const double limit = rate >= 60 ? 150 : 420;
      char name[80]; snprintf(name, sizeof name, "CO2  victim in a %s void", names[i]);
      check(on && on->timeMs / 1000.0 - 60 <= limit, name, d);
    }
  }
  // Accumulation holds on the plateau, ends when ventilated
  {
    g_ev.clear(); Co2Sim s(90); Co2Run r; r.det.setEventHandler(onTagEvent);
    r.run(s, 1800, [&](double t) {
      if (t < 60) return 430.0;
      if (t < 360) return 430.0 + 100.0 * (t - 60) / 60.0;      // rise to 930
      if (t < 1200) return 930.0;                               // equilibrium (ventilated void)
      return 430.0;                                             // void opened
    });
    const TagEvent *on = firstEv(TEV_CO2_RISE_ON), *off = firstEv(TEV_CO2_RISE_OFF);
    snprintf(d, sizeof d, "on at %.0f s, off at %.0f s (plateau 360-1200 s, opened at 1200 s)", on ? on->timeMs / 1000.0 : -1.0,
             off ? off->timeMs / 1000.0 : -1.0);
    check(on && off && off->timeMs > 1200000 && off->timeMs < 1500000, "CO2  flag held on the plateau, cleared after opening", d);
  }
  // Rescuer breath puff: exhaled air (4-5 % CO2) mixing at the sensor for a few seconds
  {
    int falsePos = 0, puffs = 0;
    for (int seed = 0; seed < 12; seed++) {
      g_ev.clear(); Co2Sim s(100 + seed); Co2Run r; r.det.setEventHandler(onTagEvent);
      const double peak = 2000 + 500 * seed;                     // 2000-7500 ppm at the inlet
      const double dur = 2 + seed % 4;                           // 2-5 s
      r.run(s, 600, [&](double t) { return (t > 120 && t < 120 + dur) ? peak : 430.0; });
      falsePos += countEv(TEV_CO2_RISE_ON);
      puffs += countEv(TEV_CO2_REJECTED);
    }
    snprintf(d, sizeof d, "false accumulations %d / 12, puffs/short rises reported %d", falsePos, puffs);
    check(falsePos == 0, "CO2  single breath puff on the sensor (2-7.5 % mixed, 2-5 s)", d);
  }
  // Tag pushed into a void a victim has occupied for hours: CO2 already at a
  // plateau, the sensor sees a step (filtered by its 60 s response), not a ramp.
  {
    g_ev.clear(); Co2Sim s(140); Co2Run r; r.det.setEventHandler(onTagEvent);
    r.run(s, 900, [&](double t) { return t < 60 ? 430.0 : 1800.0; });
    Co2Status st; r.det.getStatus(r.t, st);
    const TagEvent *on = firstEv(TEV_CO2_RISE_ON);
    snprintf(d, sizeof d, "accumulation at %.0f s after insertion, still held at 15 min: %s", on ? on->timeMs / 1000.0 - 60 : -1.0,
             st.accumulation ? "yes" : "no");
    check(on && on->timeMs <= 240000 && st.accumulation, "CO2  tag inserted into a long-occupied void (step to 1800 ppm)", d);
  }
  // A rescuer breathing close to the tag for a minute, then leaving: like a
  // victim while it lasts (fusion hold-off covers it); must clear once gone.
  {
    g_ev.clear(); Co2Sim s(150); Co2Run r; r.det.setEventHandler(onTagEvent);
    r.run(s, 900, [&](double t) { return (t > 60 && t < 120 && fmod(t, 4.0) < 1.5) ? 5000.0 : 430.0; });
    Co2Status st; r.det.getStatus(r.t, st);
    const TagEvent *off = firstEv(TEV_CO2_RISE_OFF);
    snprintf(d, sizeof d, "accumulations %d, cleared %s (left at 120 s), active at 15 min: %s", countEv(TEV_CO2_RISE_ON),
             off ? "yes" : "n/a", st.accumulation ? "yes" : "no");
    check(!st.accumulation && (countEv(TEV_CO2_RISE_ON) == 0 || (off && off->timeMs < 480000)),
          "CO2  rescuer breathing near the tag for 60 s, then leaving", d);
  }
  // Sensor fault: reset() forgets the old accumulation (no stale +25 after recovery)
  {
    g_ev.clear(); Co2Sim s(160); Co2Run r; r.det.setEventHandler(onTagEvent);
    r.run(s, 600, [&](double t) { return t < 60 ? 430.0 : 430.0 + 100.0 * (t - 60) / 60.0; });
    Co2Status a; r.det.getStatus(r.t, a);
    r.det.reset();
    Co2Status b; r.det.getStatus(r.t, b);
    Co2Sim s2(161, 430); r.run(s2, 300, [&](double) { return 430.0; });
    Co2Status c; r.det.getStatus(r.t, c);
    snprintf(d, sizeof d, "before %d, after reset %d (valid %d), after 5 min fresh air %d", a.accumulation, b.accumulation, b.valid,
             c.accumulation);
    check(a.accumulation && !b.accumulation && !b.valid && !c.accumulation, "CO2  reset on sensor fault clears the accumulation", d);
  }
  // Someone breathing repeatedly right next to the tag (victim's face nearby)
  {
    g_ev.clear(); Co2Sim s(130); Co2Run r; r.det.setEventHandler(onTagEvent);
    r.run(s, 600, [&](double t) {
      if (t < 60) return 430.0;
      const double phase = fmod(t, 4.0);
      return (phase < 1.5 ? 1500.0 : 430.0) + 40.0 * (t - 60) / 60.0;   // exhalations every 4 s + accumulation
    });
    const TagEvent *on = firstEv(TEV_CO2_RISE_ON);
    snprintf(d, sizeof d, "accumulation %s at %.0f s", on ? "confirmed" : "NOT confirmed", on ? on->timeMs / 1000.0 : 0.0);
    check(on != nullptr, "CO2  steady breathing close to the sensor", d);
  }
  // Victim's face near the tag: some breath plumes reach the sensor directly
  // (one 100+ ppm jump every 30-110 s) while the void fills
  {
    int ok = 0, total = 0, maxPuffMsgs = 0; double worst = 0;
    for (double every : {30.0, 45.0, 70.0, 110.0}) for (int seed = 0; seed < 4; seed++) {
      g_ev.clear(); Co2Sim s(700 + seed + (int)every); Co2Run r; r.det.setEventHandler(onTagEvent);
      r.run(s, 1200, [&](double t) {
        const double base = t < 60 ? 430.0 : 430.0 + 40.0 * (t - 60) / 60.0;
        return (t > 60 && fmod(t - 60 + seed * 7, every) < 2.0) ? 5000.0 : base;
      });
      total++;
      const TagEvent *on = firstEv(TEV_CO2_RISE_ON);
      if (on && on->timeMs <= 720000) { ok++; worst = fmax(worst, on->timeMs / 1000.0 - 60); }
      if (countEv(TEV_CO2_REJECTED, TR_PUFF) > maxPuffMsgs) maxPuffMsgs = countEv(TEV_CO2_REJECTED, TR_PUFF);
    }
    snprintf(d, sizeof d, "accumulation within 11 min %d/%d (worst %.0f s), most puff messages in one run %d", ok, total, worst,
             maxPuffMsgs);
    check(ok == total && maxPuffMsgs <= 3, "CO2  victim plumes on the sensor (every 30-110 s) + void filling", d);
  }
  // A puff whose rise lasts over 60 s is reported as a puff, not as a 'short rise'
  {
    int wrong = 0, messages = 0;
    for (int seed = 0; seed < 12; seed++) {
      g_ev.clear(); Co2Sim s(100 + seed); Co2Run r; r.det.setEventHandler(onTagEvent);
      const double peak = 2000 + 500 * seed, dur = 2 + seed % 4;
      r.run(s, 600, [&](double t) { return (t > 120 && t < 120 + dur) ? peak : 430.0; });
      for (const TagEvent &e : g_ev) {
        if (e.type != TEV_CO2_REJECTED) continue;
        messages++;
        if (e.reason == TR_SHORT_RISE && e.value1 * 1000.0f >= CO2_SUSTAIN_MS) wrong++;
      }
    }
    snprintf(d, sizeof d, "'short rise' messages for rises of 60 s or more: %d, rejection messages %d for 12 puffs", wrong, messages);
    check(wrong == 0 && messages <= 12, "CO2  puff reported once, never as a 'short rise'", d);
  }
  // Two exhales onto the sensor 40 s apart (test 6 done twice) are still rejected
  {
    int falsePos = 0;
    for (int seed = 0; seed < 8; seed++) {
      g_ev.clear(); Co2Sim s(800 + seed); Co2Run r; r.det.setEventHandler(onTagEvent);
      r.run(s, 600, [&](double t) { return ((t > 120 && t < 123) || (t > 160 && t < 163)) ? 4000.0 + 300 * seed : 430.0; });
      falsePos += countEv(TEV_CO2_RISE_ON);
    }
    snprintf(d, sizeof d, "false accumulations %d / 8", falsePos);
    check(falsePos == 0, "CO2  two exhales on the sensor 40 s apart -> not counted", d);
  }
}

// ---------------------------------------------------------------------------
// Fusion Core
// ---------------------------------------------------------------------------
static const char *tagName(uint8_t s) {
  static const char *names[] = {"STARTING", "PLACING", "HOLD-OFF", "SETTLING", "ARMED"};
  return s < 5 ? names[s] : "?";
}

struct FusionRun {
  FusionCore f;
  FusionInputs in = {};
  uint32_t t = 0;
  FusionRun() {
    in.imuValid = true; in.radarValid = true; in.co2Valid = true;
  }
  void run(double seconds, const std::function<void(double, FusionInputs &)> &step = nullptr) {
    const uint32_t end = t + (uint32_t)(seconds * 1000);
    while (t < end) {
      in.now = t;
      if (step) step(t / 1000.0, in);
      f.update(in);
      t += 100;
    }
  }
  FusionStatus st() { FusionStatus s; f.getStatus(t, s); return s; }
};

static void testFusion() {
  printf("\n=== Fusion Core ===\n");
  char d[200];
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.in.radarPresence = true; r.in.radarBreathing = true; r.in.co2Accumulation = true; r.in.co2RiseStartMs = 0;
    const auto rising = [](double t, FusionInputs &in) { in.co2Level = (float)(600 + 0.5 * t); };   // +30 ppm/min
    r.run(59, rising);
    FusionStatus a = r.st();
    r.run(2, rising);
    FusionStatus b = r.st();
    snprintf(d, sizeof d, "state at 59 s %s/LPI %u, at 61 s %s/LPI %u", a.state == TAG_HOLD_OFF ? "HOLD-OFF" : "?", a.lpi,
             b.state == TAG_ARMED ? "ARMED" : "?", b.lpi);
    check(a.state == TAG_HOLD_OFF && a.lpi == 0 && b.state == TAG_ARMED, "FUS  power-up hold-off: nothing counts for 60 s", d);
    r.run(70, rising);
    FusionStatus c = r.st();
    snprintf(d, sizeof d, "LPI %u (presence %u, breathing %u, CO2 %u), alerts %u", c.lpi, c.presencePts, c.breathingPts, c.co2Pts, c.alerts);
    check(c.lpi == 80 && c.alert && c.alerts == 1, "FUS  presence + breathing + CO2 still rising after arming = 80 -> ALERT", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.radarPresence = true; r.in.imuMovement = true; r.in.imuPatterns = 1;   // a tap pattern after arming
    r.run(30);
    FusionStatus a = r.st();
    snprintf(d, sizeof d, "LPI %u, alert %d", a.lpi, a.alert);
    check(a.lpi == 60 && !a.alert, "FUS  presence + tapping = 60 -> no alert", d);
    const uint32_t riseStart = r.t;                                   // the rise starts after arming ...
    r.run(59);
    FusionStatus b = r.st();
    r.in.co2Accumulation = true; r.in.co2RiseStartMs = riseStart;     // ... and the detector confirms it 60 s later
    r.run(5);
    FusionStatus c = r.st();
    snprintf(d, sizeof d, "before the detector confirms LPI %u, after LPI %u alert %d", b.lpi, c.lpi, c.alert);
    check(b.lpi == 60 && c.lpi == 85 && c.alert, "FUS  + CO2 rise that began after arming counts at once -> 85, alert", d);
    r.in.imuMovement = false;
    r.run(60);
    FusionStatus e = r.st();
    snprintf(d, sizeof d, "LPI %u after tapping stops, alert %d", e.lpi, e.alert);
    check(e.lpi == 65 && e.alert, "FUS  alert held at 65 (>= 60) after tapping stops", d);
    r.in.radarPresence = false; r.in.co2Accumulation = false;
    r.run(29);
    FusionStatus g = r.st();
    r.run(2);
    FusionStatus h = r.st();
    check(g.alert && !h.alert && countEv(TEV_ALERT_OFF) == 1, "FUS  alert clears 30 s after LPI falls below 60", "hysteresis");
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    // rescuer handles the tag: sustained rotation
    r.run(4, [](double, FusionInputs &in) { in.imuRotating = true; in.imuGyroDps = 30; });
    r.in.imuRotating = false; r.in.imuGyroDps = 0;
    FusionStatus a = r.st();
    r.run(4);
    FusionStatus b = r.st();
    r.in.radarPresence = true; r.in.radarBreathing = true; r.in.co2Accumulation = true; r.in.co2RiseStartMs = r.t;
    r.in.imuMovement = true;                                          // knocks while placing
    r.run(50);
    FusionStatus c = r.st();
    snprintf(d, sizeof d, "after handling %s, still 4 s -> %s, LPI during hold-off %u", a.state == TAG_PLACING ? "PLACING" : "?",
             b.state == TAG_HOLD_OFF ? "HOLD-OFF" : "?", c.lpi);
    check(a.state == TAG_PLACING && b.state == TAG_HOLD_OFF && c.lpi == 0 && c.alerts == 0, "FUS  re-placement: handling -> hold-off, nothing counts", d);
    r.run(15);
    FusionStatus e = r.st();
    snprintf(d, sizeof d, "armed: IMU stale %d (pts %u), CO2 waiting %d, LPI %u", e.imuStale, e.imuPts, e.co2Waiting, e.lpi);
    check(e.state == TAG_ARMED && e.imuPts == 0 && e.imuStale, "FUS  movement flag from before arming is ignored", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.radarPresence = true;
    r.in.radarPasserBySeen = true; r.in.radarLastPasserByMs = r.t;      // someone walked past
    r.run(20);
    r.in.co2Accumulation = true; r.in.co2RiseStartMs = r.t - 10000;
    r.run(90);
    FusionStatus a = r.st();
    snprintf(d, sizeof d, "CO2 pts %u, suppressed %d, ignored events %d", a.co2Pts, a.co2Suppressed, countEv(TEV_FUSION_IGNORED, TR_PASSERBY));
    check(a.co2Pts == 0 && a.co2Suppressed && countEv(TEV_FUSION_IGNORED, TR_PASSERBY) == 1, "FUS  CO2 rise after a passer-by is not counted", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.imuCollapses = 1;                                            // free fall + impact
    r.run(1, [](double, FusionInputs &in) { in.imuRotating = true; });
    r.in.imuRotating = false;
    r.run(4);
    FusionStatus a = r.st();
    r.run(16);
    FusionStatus b = r.st();
    snprintf(d, sizeof d, "after the fall %s, 20 s later %s", a.state == TAG_SETTLING ? "SETTLING" : "?", b.state == TAG_ARMED ? "ARMED" : "?");
    check(a.state == TAG_SETTLING && b.state == TAG_ARMED, "FUS  secondary collapse -> 15 s settling (no rescuer hold-off)", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    // victim body movement: short rotation bursts below the handling limits
    r.run(60, [](double t, FusionInputs &in) { const double p = fmod(t, 6); in.imuRotating = p < 0.6; in.imuGyroDps = p < 0.6 ? 15 : 0; });
    FusionStatus a = r.st();
    check(a.state == TAG_ARMED && a.placements == 0, "FUS  victim body movement (0.6 s, 15 deg/s) does not disarm", a.state == TAG_ARMED ? "stays ARMED" : "disarmed");
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.radarPresence = true; r.in.radarBreathing = true; r.in.imuVibration = true;
    r.run(10);
    FusionStatus a = r.st();
    r.in.imuVibration = false;
    r.run(1);
    FusionStatus b = r.st();
    r.run(10);
    FusionStatus c = r.st();
    snprintf(d, sizeof d, "while vibrating LPI %u (suppressed %d), 1 s after %u, 11 s after %u", a.lpi, a.radarSuppressed,
             b.lpi, c.lpi);
    check(a.lpi == 0 && a.radarSuppressed && b.lpi == 0 && c.lpi == 55,
          "FUS  radar not counted while the tag vibrates (and 10 s after)", d);
  }
  {
    // presence that appeared during vibration and is only held afterwards (no return) is not counted;
    // once the radar sees the target again for 10 s it counts
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.imuVibration = true; r.run(15);
    r.in.radarPresence = true; r.run(15);                             // radar "presence" made of vibration
    r.in.imuVibration = false; r.in.radarHeld = true; r.run(20);      // machine off: only held
    FusionStatus a = r.st();
    r.in.radarHeld = false; r.run(5);
    FusionStatus b = r.st();
    r.run(6);
    FusionStatus c = r.st();
    snprintf(d, sizeof d, "after vibration, held only: LPI %u; current return 5 s: %u; 11 s: %u", a.lpi, b.lpi, c.lpi);
    check(a.lpi == 0 && a.radarSuppressed && b.lpi == 0 && c.lpi == 40, "FUS  radar presence formed during vibration needs fresh returns", d);
  }
  // CO2 the rescuers left in a semi-enclosed void (rise confirmed before arming,
  // then flat) is not counted; it counts once the level keeps rising
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.in.co2Accumulation = true; r.in.co2RiseStartMs = 0; r.in.co2Level = 900;
    r.run(400);
    FusionStatus a = r.st();
    r.run(120, [](double t, FusionInputs &in) { in.co2Level = (float)(900 + (t - 400) * 0.5); });
    FusionStatus b = r.st();
    snprintf(d, sizeof d, "flat plateau after arming: CO2 pts %u (waiting %d); rising 2 min: CO2 pts %u", a.co2Pts, a.co2Waiting, b.co2Pts);
    check(a.co2Pts == 0 && a.co2Waiting && b.co2Pts == LPI_CO2_RISE, "FUS  CO2 from before arming counts only if it keeps rising", d);
  }
  // Passer-by: the rise must continue after their breath has cleared; once
  // counted, a later passer-by does not undo it
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    const auto rising = [](double t, FusionInputs &in) { in.co2Level = (float)(500 + t * 0.5); };
    r.run(100, rising);
    r.in.radarPasserBySeen = true; r.in.radarLastPasserByMs = r.t;      // passer-by at 100 s
    r.run(30, rising);
    r.in.co2Accumulation = true; r.in.co2RiseStartMs = 70000;          // rise from 70 s, confirmed at 130 s
    const double counts = 100 + (FUSION_PASSERBY_MARGIN_MS + CO2_SUSTAIN_MS) / 1000.0;   // mark + margin + 60 s
    r.run(counts - 130 - 20, rising);                                  // 20 s before it may count
    FusionStatus a = r.st();
    r.run(30, rising);                                                 // 10 s after
    FusionStatus b = r.st();
    r.in.radarLastPasserByMs = r.t;                                    // another passer-by while it is counted
    r.run(60, rising);
    FusionStatus c = r.st();
    snprintf(d, sizeof d, "20 s before: CO2 %u (on hold %d), 10 s after: %u, after a later passer-by %u", a.co2Pts,
             a.co2Suppressed, b.co2Pts, c.co2Pts);
    check(a.co2Pts == 0 && a.co2Suppressed && b.co2Pts == LPI_CO2_RISE && c.co2Pts == LPI_CO2_RISE,
          "FUS  passer-by delays the CO2 rise; a later one cannot remove it", d);
  }
  // Victim already knocking during the hold-off and still knocking after
  // arming (flag never drops): new patterns after arming count
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.in.imuMovement = true; r.in.imuPatterns = 3; r.in.imuTaps = 12;
    r.run(70);
    FusionStatus a = r.st();
    r.in.imuPatterns = 4; r.in.imuTaps = 15;
    r.run(1);
    FusionStatus b = r.st();
    snprintf(d, sizeof d, "after arming IMU pts %u (stale %d); after a new pattern %u", a.imuPts, a.imuStale, b.imuPts);
    check(a.imuPts == 0 && a.imuStale && b.imuPts == LPI_IMU_MOVEMENT, "FUS  knocking through arming: new pattern counts", d);
  }
  // A small drop at the end of handling is a re-placement (HOLD-OFF), not a collapse
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.run(4, [](double, FusionInputs &in) { in.imuRotating = true; in.imuGyroDps = 30; });
    r.in.imuRotating = false; r.in.imuGyroDps = 0; r.in.imuCollapses = 1;   // dropped 4 s into the handling
    r.run(5);
    FusionStatus a = r.st();
    snprintf(d, sizeof d, "after the put-down drop: %s", a.state == TAG_HOLD_OFF ? "HOLD-OFF" : tagName(a.state));
    check(a.state == TAG_HOLD_OFF, "FUS  drop at the end of handling -> 60 s hold-off", d);
  }
  // Secondary collapse during an alert: the alert is kept through the settling
  // and the CO2 rise already counted stays counted
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    const auto rising = [](double t, FusionInputs &in) { in.co2Level = (float)(500 + t * 0.5); };
    r.run(65, rising);
    r.in.radarPresence = true; r.in.radarBreathing = true; r.in.co2Accumulation = true; r.in.co2RiseStartMs = 66000;
    r.run(10, rising);
    FusionStatus a = r.st();
    r.in.imuCollapses = 1;
    r.run(1, [&](double t, FusionInputs &in) { rising(t, in); in.imuRotating = true; in.imuGyroDps = 120; });
    r.in.imuRotating = false; r.in.imuGyroDps = 0;
    r.run(10, rising);
    FusionStatus b = r.st();
    r.run(10, rising);
    FusionStatus c = r.st();
    snprintf(d, sizeof d, "alert %d LPI %u | during settling: %s alert %d (latched %d) | re-armed LPI %u alert %d, off events %d",
             a.alert, a.lpi, tagName(b.state), b.alert, b.alertLatched, c.lpi, c.alert, countEv(TEV_ALERT_OFF));
    check(a.alert && b.state == TAG_SETTLING && b.alert && b.alertLatched && c.state == TAG_ARMED && c.lpi == 80 && c.alert &&
          countEv(TEV_ALERT_OFF) == 0, "FUS  secondary collapse keeps the alert; counted CO2 stays counted", d);
  }
  // Alert cleared when people pick the tag up, with the reason
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.radarPresence = true; r.in.radarBreathing = true; r.in.imuMovement = true; r.in.imuPatterns = 1;
    r.run(10);
    FusionStatus a = r.st();
    r.run(6, [](double, FusionInputs &in) { in.imuRotating = true; in.imuGyroDps = 30; });
    FusionStatus b = r.st();
    const TagEvent *off = firstEv(TEV_ALERT_OFF);
    snprintf(d, sizeof d, "alert %d, after 6 s of handling alert %d, reason %s", a.alert, b.alert,
             off ? (off->reason == TR_HANDLED ? "handled" : "LPI low") : "none");
    check(a.alert && !b.alert && off && off->reason == TR_HANDLED, "FUS  tag picked up -> alert cleared as 'handled'", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.in.imuValid = false;
    r.run(29);
    FusionStatus a = r.st();
    r.run(2);
    FusionStatus b = r.st();
    check(a.state == TAG_STARTING && b.state == TAG_HOLD_OFF, "FUS  no IMU: hold-off starts on the 30 s timer", "fallback");
  }
}

// v1.3: false alarms seen on hardware in a crowded demo room - one group of
// knocks from a bumped table or a machine, a softer breath puff, and the
// breath of several people moving around the tag.
static void testHardening() {
  printf("\n=== v1.3 false-alarm hardening ===\n");
  char d[200];
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.imuMovement = true; r.in.imuTapFlag = true; r.in.imuPatterns = 1;   // one tap group
    r.run(5);
    FusionStatus a = r.st();
    r.run(10);
    r.in.imuPatterns = 2;                                                   // a second group 15 s later
    r.run(2);
    FusionStatus b = r.st();
    snprintf(d, sizeof d, "one group: IMU %u (waiting %d, %d messages); second group: IMU %u", a.imuPts, a.imuWaitingTaps,
             countEv(TEV_FUSION_IGNORED, TR_TAP_GROUP), b.imuPts);
    check(a.imuPts == 0 && a.imuWaitingTaps && countEv(TEV_FUSION_IGNORED, TR_TAP_GROUP) == 1 && b.imuPts == LPI_IMU_MOVEMENT,
          "V13  one tap group gives nothing; a second within 30 s gives +20", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.imuMovement = true; r.in.imuTapFlag = true; r.in.imuPatterns = 1;
    r.run(40);
    r.in.imuPatterns = 2;                                                   // 40 s apart: two single groups
    r.run(2);
    FusionStatus a = r.st();
    snprintf(d, sizeof d, "IMU %u, group messages %d", a.imuPts, countEv(TEV_FUSION_IGNORED, TR_TAP_GROUP));
    check(a.imuPts == 0 && countEv(TEV_FUSION_IGNORED, TR_TAP_GROUP) == 2, "V13  two groups 40 s apart do not pair", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.imuVibration = true; r.run(3); r.in.imuVibration = false;          // a machine runs for 3 s
    r.run(5);
    r.in.imuMovement = true; r.in.imuTapFlag = true; r.in.imuPatterns = 1; r.run(3);
    r.in.imuPatterns = 2; r.run(2);                                         // both groups < 10 s after it
    FusionStatus a = r.st();
    const int ignored = countEv(TEV_FUSION_IGNORED, TR_TAP_VIBRATION);
    r.run(10);
    r.in.imuPatterns = 3; r.run(3);
    r.in.imuPatterns = 4; r.run(2);                                         // after 10 s of quiet
    FusionStatus b = r.st();
    snprintf(d, sizeof d, "just after vibration: IMU %u, ignored %d; after quiet: IMU %u", a.imuPts, ignored, b.imuPts);
    check(a.imuPts == 0 && ignored == 2 && b.imuPts == LPI_IMU_MOVEMENT, "V13  tap groups within 10 s of vibration are ignored", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.imuMovement = true; r.in.imuTapFlag = true; r.in.imuPatterns = 1;
    r.run(5);
    r.in.imuVibration = true; r.run(2); r.in.imuVibration = false;          // vibration 5 s after the group
    r.run(12);
    r.in.imuPatterns = 2; r.run(2);
    FusionStatus a = r.st();
    snprintf(d, sizeof d, "IMU %u after a group, vibration, then one more group", a.imuPts);
    check(a.imuPts == 0, "V13  vibration cancels the tap group just before it", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.imuMovement = true; r.in.imuBodyFlag = true; r.in.imuBodyMovements = 1;
    r.run(2);
    FusionStatus a = r.st();
    snprintf(d, sizeof d, "IMU %u", a.imuPts);
    check(a.imuPts == LPI_IMU_MOVEMENT, "V13  slow body movement still counts at once", d);
  }
  {
    g_ev.clear(); FusionRun r; r.f.setEventHandler(onTagEvent);
    r.run(65);
    r.in.radarPresence = true;
    r.in.radarMovedSeen = true; r.in.radarLastMovedMs = r.t;          // people moving around the tag
    r.run(20);
    r.in.co2Accumulation = true; r.in.co2RiseStartMs = r.t - 10000;
    r.run(90);
    FusionStatus a = r.st();
    snprintf(d, sizeof d, "CO2 pts %u, suppressed %d, LPI %u", a.co2Pts, a.co2Suppressed, a.lpi);
    check(a.co2Pts == 0 && a.co2Suppressed && a.lpi == 40, "V13  CO2 rise while people move near the tag is held", d);
  }
  {
    Co2Detector c1; uint32_t t = 0;
    for (int i = 0; i < 20; i++) c1.addSample(430, 26.0f, 60.0f, t += 5000);
    c1.addSample(500, 26.0f, 60.0f, t += 5000);                            // +70 ppm in one reading
    Co2Status a; c1.getStatus(t, a);
    Co2Detector c2; t = 0;
    for (int i = 0; i < 20; i++) c2.addSample(430, 26.0f, 60.0f, t += 5000);
    c2.addSample(470, 26.0f, 63.5f, t += 5000);                            // +40 ppm with +3.5 %RH
    Co2Status b; c2.getStatus(t, b);
    Co2Detector c3; t = 0;
    for (int i = 0; i < 20; i++) c3.addSample(430, 26.0f, 60.0f, t += 5000);
    c3.addSample(470, 26.0f, 60.5f, t += 5000);                            // +40 ppm, humidity steady
    Co2Status c; c3.getStatus(t, c);
    snprintf(d, sizeof d, "+70 ppm: puff %d | +40 ppm +3.5 %%RH: puff %d | +40 ppm alone: puff %d", (int)a.puffs, (int)b.puffs,
             (int)c.puffs);
    check(a.puffs == 1 && a.puffRecent && b.puffs == 1 && c.puffs == 0, "V13  breath puff: 60+ ppm jump, or 30+ ppm with a humidity jump", d);
  }
  {
    // a victim's void: CO2 +60 ppm/min and humidity creeping up 0.1 %RH per reading
    g_ev.clear(); Co2Sim s(140); Co2Detector det; det.setEventHandler(onTagEvent);
    double sensed = 430, rh = 70;
    uint32_t t = 0;
    for (int k = 0; k < 120; k++) {
      t += 5000;
      const double truth = t < 60000 ? 430.0 : 430.0 + 60.0 * (t - 60000) / 60000.0;
      sensed += (truth - sensed) * (5.0 / 60.0);
      rh = fmin(rh + 0.1, 95.0);
      det.addSample((uint16_t)(sensed + 6.0 * s.n01(s.rng) + 0.5), 26.0f, (float)rh, t);
    }
    const TagEvent *on = firstEv(TEV_CO2_RISE_ON);
    Co2Status st; det.getStatus(t, st);
    snprintf(d, sizeof d, "accumulation %s at %.0f s, puffs %d", on ? "found" : "NOT found", on ? on->timeMs / 1000.0 : -1.0, (int)st.puffs);
    check(on && on->timeMs <= 240000 && st.puffs == 0, "V13  victim void with slowly rising humidity still detected, no puff", d);
  }
  {
    // a confirmed person who moves 1.5 m marks "people moving", not a passer-by
    g_ev.clear(); RadarSim s3(602); RadarRun r3; r3.det.setEventHandler(onTagEvent);
    r3.run(120, [&](double t, RadarFrame &f) { breathingPerson(s3, f, t, t < 60 ? 100 : (t < 64 ? 100 + (t - 60) * 37 : 250), 14, 6.0, 1.5); });
    RadarStatus c; r3.det.getStatus(r3.t, c);
    RadarSim s5(604); RadarRun r5; r5.det.setEventHandler(onTagEvent);
    r5.run(120, [&](double t, RadarFrame &f) { breathingPerson(s5, f, t, 150, 14, 6.0, 1.5); });
    RadarStatus e; r5.det.getStatus(r5.t, e);
    snprintf(d, sizeof d, "moving person: moved %d, passer-by %d, presence %d | still victim: moved %d", c.movedSeen, c.passerBySeen,
             c.presence, e.movedSeen);
    check(c.movedSeen && !c.passerBySeen && c.presence && !e.movedSeen, "V13  a confirmed person moving 1.5 m marks people moving", d);
  }
}

int main() {
  testParser();
  testRadar();
  testCo2();
  testFusion();
  testHardening();
  printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}
