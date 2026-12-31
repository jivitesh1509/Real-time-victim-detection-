// Builds LifeTrace_Poster_A3.pptx: the team's LifeTrace poster (A3 portrait, 297 x 420 mm) rebuilt as a
// clean, fully editable PowerPoint in its navy / cream / orange scheme, Times New Roman, no text below
// 12 pt, with the project's evidence: the prototype and anchor photos, the live dashboard (monitoring and
// victim alert), the dashboard event log of the hardware run, simulation results and the LPI build-up.
//
// Run:   node build_lifetrace.js       (needs pptxgenjs: npm install pptxgenjs@3.12.0)
const path = require('path');
const pptxgen = require('pptxgenjs');

const HERE = __dirname;
const A = (...p) => path.join(HERE, 'assets', ...p);
const L = (f) => A('lifetrace', f);
const OUT = path.join(HERE, 'LifeTrace_Poster_A3.pptx');

// ---------------------------------------------------------------- style (sampled from the original poster)
const W = 11.69, H = 16.54;
const M = 0.4, CW = W - 2 * M, GUT = 0.25;
const COL2 = (CW - GUT) / 2;                  // two equal columns
const NARROW = 3.7, WIDE = CW - NARROW - GUT;  // 1/3 + 2/3 rows
const FONT = 'Times New Roman';
const NAVY = '0F2A4A', INK = '1E2A3A', CREAM = 'FBF7EF', HEADER = 'FFF8EC', ORANGE = 'F5A623', ORANGE_DK = 'C77700';
const RED = 'C0392B', BLUE = '1F4E8C', WHITE = 'FFFFFF', MUTED = '4F5B6B';
const TEAL = '1A9BC2', GREEN = '2E9E5B', AMBER = 'D68910', PURPLE = '7B5EA7';
const PEACH = 'FDEBD6', HW_TILE = 'FDEBD6', SIM_TILE = 'E6EEF7';
const BODY = 12;                              // nothing smaller than 12 pt anywhere
const THEME = {
  name: 'LifeTrace', headFontFace: FONT, bodyFontFace: FONT,
  colors: { dk1: INK, lt1: WHITE, dk2: NAVY, lt2: CREAM, accent1: ORANGE, accent2: RED, accent3: TEAL, accent4: GREEN,
    accent5: PURPLE, accent6: BLUE, hlink: BLUE, folHlink: MUTED },
};

const pres = new pptxgen();
pres.defineLayout({ name: 'A3_PORTRAIT', width: W, height: H });
pres.layout = 'A3_PORTRAIT';
pres.theme = { headFontFace: FONT, bodyFontFace: FONT };
pres.title = 'LifeTrace - victim detection and Wi-Fi FTM localization (A3 poster)';
pres.author = 'Dept. of EEE, The Oxford College of Engineering';
const SH = pres.shapes;
const s = pres.addSlide();
s.background = { path: L('background.png') };

// ---------------------------------------------------------------- helpers
let nObj = 0;
const nm = (b) => `${b}_${++nObj}`;
function txt(text, o) {
  s.addText(text, Object.assign({ isTextBox: true, fontFace: FONT, color: INK, margin: 0, valign: 'top', fontSize: BODY,
    objectName: nm('text') }, o));
}
function card(x, y, w, h, o = {}) {
  s.addShape(SH.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: o.r == null ? 0.12 : o.r, fill: { color: o.fill || CREAM },
    line: o.line ? { color: o.line, width: o.lw || 1.25, dashType: o.dash || 'solid' } : { color: o.fill || CREAM, width: 0 },
    objectName: nm(o.name || 'card') });
}
function rect(x, y, w, h, fill, o = {}) {
  s.addShape(SH.RECTANGLE, { x, y, w, h, fill: { color: fill }, line: o.line ? { color: o.line, width: o.lw || 1 } : { color: fill, width: 0 },
    objectName: nm(o.name || 'rect') });
}
// section title on the navy background, as on the original poster: spaced capitals with a short orange bar
function section(t, x, y, w) {
  txt(t, { x, y, w, h: 0.3, fontSize: 15, bold: true, color: WHITE, align: 'center', valign: 'middle', charSpacing: 4,
    objectName: nm('section_title') });
  rect(x + w / 2 - 0.35, y + 0.31, 0.7, 0.045, ORANGE, { name: 'section_bar' });
}
function bullets(items, o) {
  const runs = [];
  items.forEach((it, i) => {
    const parts = Array.isArray(it) ? it : [it];
    parts.forEach((p, j) => {
      const t = typeof p === 'string' ? { text: p } : p;
      const opt = Object.assign({}, t.options || {});
      if (j === 0) opt.bullet = { code: '25C6', indent: 13 };   // ◆ as on the original
      if (j === parts.length - 1 && i < items.length - 1) opt.breakLine = true;
      runs.push({ text: t.text, options: opt });
    });
  });
  txt(runs, Object.assign({ paraSpaceAfter: 1.5 }, o));
}
function img(file, x, y, w, h, alt) {
  s.addImage({ path: file, x, y, w, h, sizing: { type: 'cover', w, h }, altText: alt, objectName: nm('photo') });
  s.addShape(SH.RECTANGLE, { x, y, w, h, fill: { color: WHITE, transparency: 100 }, line: { color: 'C9CED6', width: 0.75 }, objectName: nm('photo_frame') });
}
function contain(file, w0, h0, x, y, w, h, alt) {
  const k = Math.min(w / w0, h / h0);
  s.addImage({ path: file, x: x + (w - w0 * k) / 2, y: y + (h - h0 * k) / 2, w: w0 * k, h: h0 * k, altText: alt, objectName: nm('logo') });
}
function arrow(x1, y1, x2, y2, o = {}) {
  s.addShape(SH.LINE, { x: Math.min(x1, x2), y: Math.min(y1, y2), w: Math.max(Math.abs(x2 - x1), 0.001), h: Math.max(Math.abs(y2 - y1), 0.001),
    flipH: x2 < x1, flipV: y2 < y1, line: { color: o.color || NAVY, width: o.width || 1.75, endArrowType: 'triangle',
      beginArrowType: o.both ? 'triangle' : undefined, dashType: o.dash || 'solid' }, objectName: nm('arrow') });
}
// a diagram box: coloured title line + plain second line
function dbox(x, y, w, h, title, sub, o = {}) {
  card(x, y, w, h, { fill: o.fill || WHITE, line: o.line || NAVY, lw: o.lw || 1.5, r: 0.07, name: 'diagram_box' });
  txt([{ text: title, options: { bold: true, color: o.titleColor || o.line || NAVY, breakLine: !!sub } }]
    .concat(sub ? [{ text: sub, options: { color: o.subColor || INK } }] : []),
  { x: x + 0.05, y, w: w - 0.1, h, align: 'center', valign: 'middle', fontSize: BODY, lineSpacingMultiple: 0.95 });
}

// ================================================================ HEADER
const HY = 0.35, HH = 1.74;
card(M, HY, CW, HH, { fill: HEADER, line: ORANGE, lw: 2.25, r: 0.16, name: 'header_card' });
const LG = 1.05;
contain(A('logo_college.png'), 258, 289, M + 0.2, HY + (HH - LG) / 2, LG, LG, 'The Oxford College of Engineering logo');
contain(A('logo_vtu.png'), 194, 200, M + CW - 0.2 - LG, HY + (HH - LG) / 2, LG, LG, 'VTU logo');
const TX = M + 0.2 + LG + 0.12, TW = CW - 2 * (0.2 + LG + 0.12);
txt('THE OXFORD COLLEGE OF ENGINEERING', { x: TX, y: HY + 0.13, w: TW, h: 0.42, fontSize: 25, bold: true, color: NAVY, align: 'center', valign: 'middle' });
txt('DEPARTMENT OF ELECTRICAL & ELECTRONICS ENGINEERING', { x: TX, y: HY + 0.56, w: TW, h: 0.28, fontSize: 13.5, bold: true, color: BLUE, align: 'center', valign: 'middle' });
txt('MULTI-MODAL SENSOR FUSION AND Wi-Fi FTM BASED LOCALIZATION FRAMEWORK FOR REAL-TIME VICTIM DETECTION IN STRUCTURAL COLLAPSES',
  { x: TX, y: HY + 0.94, w: TW, h: 0.62, fontSize: 14, bold: true, color: RED, align: 'center', valign: 'middle', lineSpacingMultiple: 1.0,
    objectName: 'poster_title' });

// ================================================================ ROW 1: abstract | block diagram
const R1 = HY + HH + 0.12, C1 = R1 + 0.4, C1H = 2.3;
section('ABSTRACT', M, R1, NARROW);
card(M, C1, NARROW, C1H, { name: 'abstract_card' });
txt([
  { text: 'Collapsed buildings trap victims under rubble, where one sensor alone either misses them or raises false alarms. Our low-cost ESP32-S3 node fuses a 24 GHz radar, an SCD40 CO₂ sensor and an MPU6050 IMU into a ' },
  { text: 'Life Probability Index', options: { bold: true } },
  { text: ' (LPI, 0–100); an alert needs the radar plus two more signs. ' },
  { text: 'Wi-Fi FTM', options: { bold: true } },
  { text: ' ranging to four ESP32-C3 anchors locates it without GPS or UWB, and a live map shows LPI, position and alerts.' },
], { x: M + 0.16, y: C1 + 0.12, w: NARROW - 0.32, h: C1H - 0.2, align: 'justify', lineSpacingMultiple: 1.0 });

const BX = M + NARROW + GUT;
section('BLOCK DIAGRAM', BX, R1, WIDE);
card(BX, C1, WIDE, C1H, { name: 'block_card' });
{
  const x0 = BX + 0.15, y0 = C1 + 0.13, ih = C1H - 0.26;
  const lw = 1.66, cw = 2.6, rw = WIDE - 0.3 - lw - cw - 2 * 0.27;
  const cx = x0 + lw + 0.27, rx = cx + cw + 0.27;
  const bh = (ih - 2 * 0.08) / 3;
  [['HLK-LD2410C', '24 GHz radar', TEAL], ['SCD40', 'CO₂ from breath', GREEN], ['MPU6050', 'IMU taps, 500 Hz', AMBER]]
    .forEach(([t, sub, col], i) => {
      const y = y0 + i * (bh + 0.08);
      dbox(x0, y, lw, bh, t, sub, { line: col, titleColor: col });
      arrow(x0 + lw + 0.02, y + bh / 2, cx - 0.02, y + bh / 2);
    });
  // ESP32-S3 node with its three stages
  card(cx, y0, cw, ih, { fill: WHITE, line: NAVY, lw: 2, r: 0.07, name: 'node_box' });
  txt('ESP32-S3 NODE (TAG-01)', { x: cx, y: y0 + 0.05, w: cw, h: 0.24, bold: true, color: NAVY, align: 'center', valign: 'middle' });
  const sh = (ih - 0.36 - 2 * 0.05 - 0.07) / 3;
  [['Signal conditioning', 'Kalman + Haar DWT'], ['LPI fusion engine', 'radar 40 · CO₂ 25 · IMU 20'],
    ['Alert state machine', 'LPI ≥ 75 → VICTIM ALERT']].forEach(([t, sub], i) => {
    dbox(cx + 0.09, y0 + 0.34 + i * (sh + 0.05), cw - 0.18, sh, t, sub, { fill: PEACH, line: ORANGE, lw: 1, titleColor: NAVY });
  });
  // anchors, anchor A1 on USB, live map
  const ay = [y0, y0 + bh + 0.08, y0 + 2 * (bh + 0.08)];
  dbox(rx, ay[0], rw, bh, '4 FTM ANCHORS', 'ESP32-C3, 802.11mc', { line: PURPLE, titleColor: PURPLE });
  dbox(rx, ay[1], rw, bh, 'ANCHOR A1 · USB', 'relays node packets', { line: NAVY });
  dbox(rx, ay[2], rw, bh, 'LIVE VICTIM MAP', 'map, LPI, alert, buzzer', { fill: ORANGE, line: ORANGE_DK, titleColor: NAVY, subColor: NAVY });
  arrow(cx + cw + 0.02, ay[0] + bh / 2, rx - 0.02, ay[0] + bh / 2, { color: PURPLE, both: true });
  arrow(cx + cw + 0.02, ay[1] + bh / 2, rx - 0.02, ay[1] + bh / 2);
  arrow(rx + rw / 2, ay[1] + bh + 0.01, rx + rw / 2, ay[2] - 0.01);
}

// ================================================================ ROW 2: hardware & software | prototype
const R2 = C1 + C1H + 0.12, C2 = R2 + 0.4, C2H = 2.2;
section('HARDWARE & SOFTWARE', M, R2, COL2);
card(M, C2, COL2, C2H, { name: 'hw_sw_card' });
{
  const sw = (COL2 - 0.32 - 0.2) / 2, x1 = M + 0.16, x2 = x1 + sw + 0.2;
  txt('Hardware', { x: x1, y: C2 + 0.1, w: sw, h: 0.26, fontSize: 13.5, bold: true, color: NAVY });
  txt('Software', { x: x2, y: C2 + 0.1, w: sw, h: 0.26, fontSize: 13.5, bold: true, color: NAVY });
  const b = (k, v) => [{ text: k, options: { bold: true } }, { text: v }];
  bullets([b('ESP32-S3 N16R8: ', 'node MCU'), b('HLK-LD2410C: ', '24 GHz radar'), b('SCD40: ', 'CO₂, temp., RH'),
    b('MPU6050: ', 'IMU, 500 Hz'), b('4 × ESP32-C3: ', 'FTM anchors'), b('I²C: ', 'SCD40 + MPU6050'), b('Power: ', 'USB power bank')],
  { x: x1, y: C2 + 0.4, w: sw, h: C2H - 0.48 });
  bullets([b('Arduino IDE: ', 'C++ firmware'), b('Filtering: ', 'Kalman + Haar DWT'), b('IMU: ', '500 Hz tap detection'),
    b('Fusion: ', 'LPI + alert states'), b('Wi-Fi FTM: ', 'ranging, (x, y) fit'), b('Live map: ', 'browser, A1 on USB'),
    b('MATLAB/Simulink: ', 'model')],
  { x: x2, y: C2 + 0.4, w: sw, h: C2H - 0.48 });
}
const PX2 = M + COL2 + GUT;
section('PROTOTYPE MODEL', PX2, R2, COL2);
card(PX2, C2, COL2, C2H, { name: 'prototype_card' });
{
  const aspects = [947 / 434, 460 / 840, 960 / 916], gap = 0.1;
  const ph = (COL2 - 0.32 - 2 * gap) / aspects.reduce((a, b) => a + b, 0);
  const files = [['proto_node.jpg', 'Sensor node TAG-01 on the breadboard'], ['anchor_leg.jpg', 'Anchor taped to a table leg'],
    ['anchor_powerbank.jpg', 'Anchor powered by a power bank']];
  let x = PX2 + 0.16;
  files.forEach(([f, alt], i) => { const w = ph * aspects[i]; img(L(f), x, C2 + 0.13, w, ph, alt); x += w + gap; });
  txt([{ text: 'Left: ', options: { bold: true } }, { text: 'sensor node TAG-01 (radar, CO₂, IMU on the ESP32-S3).  ' },
    { text: 'Middle and right: ', options: { bold: true } }, { text: 'two of the four ESP32-C3 anchors, on a table leg and on a power bank.' }],
  { x: PX2 + 0.16, y: C2 + 0.13 + ph + 0.08, w: COL2 - 0.32, h: C2H - ph - 0.28 });
}

// ================================================================ ROW 3: live demonstration
const R3 = C2 + C2H + 0.12, C3 = R3 + 0.4, C3H = 2.94;
section('LIVE DEMONSTRATION', M, R3, CW);
card(M, C3, CW, C3H, { name: 'demo_card' });
{
  const ih = 1.58, aspects = [995 / 406, 995 / 406, 808 / 668];
  const used = ih * aspects.reduce((a, b) => a + b, 0), gap = (CW - 0.32 - used) / 2;
  const shots = [
    ['dash_monitor.jpg', [{ text: 'Monitoring: ', options: { bold: true } }, { text: 'radar presence only, LPI 40, no alert' }]],
    ['dash_alert.jpg', [{ text: 'Victim alert: ', options: { bold: true, color: RED } }, { text: 'radar + CO₂ + IMU taps, LPI 85, buzzer' }]],
    ['event_log.jpg', [{ text: 'Event log: ', options: { bold: true } }, { text: '2 alerts' }]],
  ];
  let x = M + 0.16;
  shots.forEach(([f, cap], i) => {
    const w = ih * aspects[i];
    img(L(f), x, C3 + 0.13, w, ih, cap.map((r) => r.text).join(''));
    txt(cap, { x, y: C3 + 0.13 + ih + 0.06, w, h: 0.42 });
    x += w + gap;
  });
  // demo steps as a flow
  const sy = C3 + 0.13 + ih + 0.56, sh = C3H - (sy - C3) - 0.13, n = 5, sg = 0.22;
  const sw = (CW - 0.32 - (n - 1) * sg) / n;
  [['1', 'Empty room', '→ LPI 0'], ['2', 'Person in view:', 'radar +40 → 40'], ['3', 'Breathe near SCD40:', 'CO₂ +25 → 65'],
    ['4', 'Tap 3 times:', 'IMU +20 → 85, ALERT'], ['5', 'Person leaves:', 'alert clears below 60']].forEach(([k, a, b], i) => {
    const x0 = M + 0.16 + i * (sw + sg), hot = i === 3;
    card(x0, sy, sw, sh, { fill: hot ? ORANGE : WHITE, line: hot ? ORANGE_DK : NAVY, lw: 1.25, r: 0.08, name: 'demo_step' });
    txt([{ text: `${k}. `, options: { bold: true, color: hot ? NAVY : RED } }, { text: a, options: { bold: true, breakLine: true } }, { text: b }],
      { x: x0 + 0.08, y: sy, w: sw - 0.16, h: sh, align: 'center', valign: 'middle', color: NAVY });
    if (i < n - 1) arrow(x0 + sw + 0.02, sy + sh / 2, x0 + sw + sg - 0.02, sy + sh / 2, { color: NAVY, width: 1.5 });
  });
}

// ================================================================ ROW 4: results & features | LPI scoring
const R4 = C3 + C3H + 0.12, C4 = R4 + 0.4, C4H = 3.45;
section('RESULTS & SALIENT FEATURES', M, R4, COL2);
card(M, C4, COL2, C4H, { name: 'results_card' });
{
  const tw = (COL2 - 0.32 - 3 * 0.1) / 4, th = 0.8;
  txt([{ text: 'Orange: ', options: { bold: true, color: ORANGE_DK } }, { text: 'our hardware runs.   ' },
    { text: 'Blue: ', options: { bold: true, color: BLUE } }, { text: 'simulation, same firmware code.' }],
  { x: M + 0.16, y: C4 + 0.1, w: COL2 - 0.32, h: 0.24 });
  const tiles = [
    ['85', 'LPI at both alerts', true], ['4 s', 'third sign → alert', true], ['4/4', 'anchors in the fix', true], ['±1.9 m', 'node position', true],
    ['20/20', 'LPI scenarios passed', false], ['0/16', 'false alarms', false], ['10/10', 'passers-by rejected', false], ['(0.998, 1.5)', 'Simulink fix (m)', false],
  ];
  tiles.forEach(([big, lab, hw], i) => {
    const x = M + 0.16 + (i % 4) * (tw + 0.1), y = C4 + 0.4 + Math.floor(i / 4) * (th + 0.08);
    card(x, y, tw, th, { fill: hw ? HW_TILE : SIM_TILE, r: 0.07, name: 'stat_tile' });
    txt(big, { x, y: y + 0.04, w: tw, h: 0.36, fontSize: big.length > 6 ? 14 : 18, bold: true, color: hw ? ORANGE_DK : BLUE, align: 'center', valign: 'middle' });
    txt(lab, { x: x + 0.04, y: y + 0.4, w: tw - 0.08, h: 0.38, align: 'center', valign: 'top', color: INK });
  });
  const fy = C4 + 0.4 + 2 * th + 0.08 + 0.1;
  txt('Salient features', { x: M + 0.16, y: fy, w: COL2 - 0.32, h: 0.26, fontSize: 13.5, bold: true, color: NAVY });
  const b = (k, v) => [{ text: k, options: { bold: true } }, { text: v }];
  bullets([b('Sensor fusion: ', 'radar + CO₂ + IMU in one LPI; radar is mandatory'),
    b('Low false alarms: ', 'no single sensor can raise an alert'),
    b('Localization: ', 'Wi-Fi FTM to 4 anchors, no GPS or UWB'),
    b('Low cost: ', '≈ ₹7,000 per node; live map updated every 2 s')],
  { x: M + 0.16, y: fy + 0.28, w: COL2 - 0.32, h: C4 + C4H - fy - 0.36 });
}
const LX = M + COL2 + GUT;
section('LPI SCORING', LX, R4, COL2);
card(LX, C4, COL2, C4H, { name: 'lpi_card' });
{
  const tw = COL2 - 0.32;
  const H_ = (t) => ({ text: t, options: { bold: true, color: WHITE, fill: { color: NAVY } } });
  const P = (t) => ({ text: t, options: { bold: true, color: ORANGE_DK, align: 'center' } });
  s.addTable([
    [H_('Sensor'), H_('Role'), { text: 'LPI', options: { bold: true, color: WHITE, fill: { color: NAVY }, align: 'center' } }],
    ['LD2410C', 'Presence within 3 m', P('+40')],
    ['SCD40', 'CO₂ rise ≥ 15 ppm/min', P('+25')],
    ['MPU6050', 'Tap pattern', P('+20')],
    ['Radar (exp.)', 'Breathing rhythm', P('+15')],
  ].map((r) => r.map((c) => (typeof c === 'string' ? { text: c } : c))), {
    x: LX + 0.16, y: C4 + 0.14, w: tw, colW: [1.35, tw - 1.35 - 0.7, 0.7], rowH: 0.27, fontFace: FONT, fontSize: BODY, color: INK,
    fill: { color: WHITE }, border: { type: 'solid', pt: 0.75, color: 'B8C0CC' }, margin: [0.02, 0.06, 0.02, 0.06], valign: 'middle',
    objectName: 'lpi_table',
  });
  // LPI build-up in the hardware run: radar -> + CO2 -> + IMU taps, alert line at 75
  const gx = LX + 0.75, gy = C4 + 1.62, gw = tw - 1.3, gh = 0.98, base = gy + gh;
  const Y = (v) => base - gh * v / 100;
  [[40, 'Radar'], [65, '+ CO₂'], [85, '+ IMU taps']].forEach(([v, lab], i) => {
    const bw = 0.62, x = gx + 0.15 + i * (gw - 0.3 - bw) / 2;
    rect(x, Y(v), bw, base - Y(v), i === 2 ? ORANGE : NAVY, { name: 'lpi_bar' });
    txt(String(v), { x: x - 0.1, y: i === 2 ? Y(v) - 0.24 : Y(v) + 0.04, w: bw + 0.2, h: 0.22, bold: true, color: i === 2 ? ORANGE_DK : WHITE, align: 'center' });
    txt(lab, { x: x - 0.3, y: base + 0.03, w: bw + 0.6, h: 0.22, align: 'center' });
  });
  s.addShape(SH.LINE, { x: gx, y: base, w: gw, h: 0.001, line: { color: MUTED, width: 1 }, objectName: 'lpi_axis' });
  s.addShape(SH.LINE, { x: gx, y: Y(75), w: gw, h: 0.001, line: { color: RED, width: 1.5, dashType: 'dash' }, objectName: 'lpi_alert_line' });
  txt('alert 75', { x: gx + gw + 0.04, y: Y(75) - 0.11, w: 0.6, h: 0.22, bold: true, color: RED });
  txt('LPI', { x: LX + 0.16, y: Y(50) - 0.11, w: 0.5, h: 0.22, bold: true, color: MUTED });
  txt([{ text: 'Hardware run: ', options: { bold: true } },
    { text: 'radar at 1.87 m → 40; CO₂ +46.5 ppm/min → 65; 6 taps in 1.2 s → 85, VICTIM ALERT at report #214, 14 s after the first report.' }],
  { x: LX + 0.16, y: base + 0.3, w: tw, h: C4 + C4H - base - 0.38 });
}

// ================================================================ FOOTER: quote | submitted by
const R5 = C4 + C4H + 0.15, R5H = 1.1;
card(M, R5, NARROW, R5H, { fill: ORANGE, line: ORANGE_DK, lw: 1.5, r: 0.14, name: 'quote_box' });
txt([{ text: '“EVERY SECOND COUNTS –', options: { breakLine: true } }, { text: 'FIND LIFE FAST”' }], { x: M + 0.1, y: R5, w: NARROW - 0.2, h: R5H, fontSize: 17, bold: true, color: NAVY,
  align: 'center', valign: 'middle', charSpacing: 1 });
card(BX, R5, WIDE, R5H, { fill: NAVY, line: ORANGE, lw: 2, r: 0.14, name: 'submitted_box' });
txt([
  { text: 'SUBMITTED BY', options: { bold: true, color: ORANGE, fontSize: 14, breakLine: true, charSpacing: 2 } },
  { text: 'ANANYA B K (1OX23EE002)  ·  BENNY HINN (1OX23EE005)', options: { bold: true, breakLine: true } },
  { text: 'L JIVITESH (1OX23EE024)  ·  MOHAMMED ZENIN P (1OX22EE017)', options: { bold: true, breakLine: true } },
  { text: 'GUIDE – Dr. NISHA C. RANI, Associate Professor, Dept. of EEE, TOCE', options: { bold: true } },
], { x: BX + 0.15, y: R5, w: WIDE - 0.3, h: R5H, fontSize: BODY, color: WHITE, align: 'center', valign: 'middle', lineSpacingMultiple: 1.0 });

if (require.main === module) {
  (async () => {
    await pres.writeFile({ fileName: OUT });
    const themeJs = process.env.APPLY_THEME;   // the pptx skill's apply_theme.js, when available
    if (themeJs) await require(themeJs).applyTheme(OUT, THEME);
    await require('./fix_pptx_paragraphs')(OUT);   // drop pptxgenjs' stray mid-paragraph <a:pPr> so bullets render
    console.log('wrote', OUT, '| footer ends at', (R5 + R5H).toFixed(2), 'in of', H, '| bottom margin', (H - R5 - R5H).toFixed(2));
  })();
}
