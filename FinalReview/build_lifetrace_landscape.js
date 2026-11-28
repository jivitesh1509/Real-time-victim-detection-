// Builds LifeTrace_Poster_A3_Landscape.pptx: the team's landscape LifeTrace poster (A3, 420 x 297 mm) as a
// fully editable PowerPoint in its navy / cream / orange scheme, Times New Roman, no text below 12 pt.
// Three columns as on the team's draft: abstract + block diagram | prototype model (working-model photo strip
// from the demo video, LPI table, serial result) + salient features + quote | results + LPI chart + team.
//
// Run:   node build_lifetrace_landscape.js       (needs pptxgenjs: npm install pptxgenjs@3.12.0)
const path = require('path');
const pptxgen = require('pptxgenjs');

const HERE = __dirname;
const A = (...p) => path.join(HERE, 'assets', ...p);
const L = (f) => A('lifetrace', f);
const OUT = path.join(HERE, 'LifeTrace_Poster_A3_Landscape.pptx');

// ---------------------------------------------------------------- style (same palette as the portrait poster)
const W = 16.54, H = 11.69;
const M = 0.4, CW = W - 2 * M, GUT = 0.3;
const COLW = (CW - 2 * GUT) / 3;               // three equal columns
const X1 = M, X2 = M + COLW + GUT, X3 = M + 2 * (COLW + GUT);
const IW = COLW - 0.3;                          // inner width of a card
const FONT = 'Times New Roman';
const NAVY = '0F2A4A', INK = '1E2A3A', CREAM = 'FBF7EF', HEADER = 'FFF8EC', ORANGE = 'F5A623', ORANGE_DK = 'C77700';
const RED = 'C0392B', BLUE = '1F4E8C', WHITE = 'FFFFFF', MUTED = '5F6B7A', GRID = 'D9DEE5';
const TEAL = '1A9BC2', GREEN = '2E9E5B', AMBER = 'D68910', PURPLE = '7B5EA7';
const PEACH = 'FDEBD6', HW_TILE = 'FDEBD6', SIM_TILE = 'E6EEF7';
const BODY = 12;                              // nothing smaller than 12 pt anywhere
const THEME = {
  name: 'LifeTrace', headFontFace: FONT, bodyFontFace: FONT,
  colors: { dk1: INK, lt1: WHITE, dk2: NAVY, lt2: CREAM, accent1: ORANGE, accent2: RED, accent3: TEAL, accent4: GREEN,
    accent5: PURPLE, accent6: BLUE, hlink: BLUE, folHlink: MUTED },
};

const pres = new pptxgen();
pres.defineLayout({ name: 'A3_LANDSCAPE', width: W, height: H });
pres.layout = 'A3_LANDSCAPE';
pres.theme = { headFontFace: FONT, bodyFontFace: FONT };
pres.title = 'LifeTrace - victim detection and Wi-Fi FTM localization (A3 landscape poster)';
pres.author = 'Dept. of EEE, The Oxford College of Engineering';
const SH = pres.shapes;
const s = pres.addSlide();
s.background = { path: L('background_landscape.png') };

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
function hline(x, y, w, color, width, dash, name) {
  s.addShape(SH.LINE, { x, y, w, h: 0.001, line: { color, width, dashType: dash || 'solid' }, objectName: nm(name || 'line') });
}
function vline(x, y, h, color, width, name) {
  s.addShape(SH.LINE, { x, y, w: 0.001, h, line: { color, width }, objectName: nm(name || 'line') });
}
// section title on the navy background: spaced capitals with a short orange bar
const SEC = 0.48, G = 0.14;                    // section-title block height, gap between blocks
function section(t, x, y, w) {
  txt(t, { x, y, w, h: 0.36, fontSize: 19, bold: true, color: WHITE, align: 'center', valign: 'middle', charSpacing: 4,
    objectName: nm('section_title') });
  rect(x + w / 2 - 0.4, y + 0.39, 0.8, 0.05, ORANGE, { name: 'section_bar' });
}
function bullets(items, o) {
  const runs = [];
  items.forEach((it, i) => {
    const parts = Array.isArray(it) ? it : [it];
    parts.forEach((p, j) => {
      const t = typeof p === 'string' ? { text: p } : p;
      const opt = Object.assign({}, t.options || {});
      if (j === 0) opt.bullet = { code: '25C6', indent: 15 };   // ◆ as on the original
      if (j === parts.length - 1 && i < items.length - 1) opt.breakLine = true;
      runs.push({ text: t.text, options: opt });
    });
  });
  txt(runs, Object.assign({ paraSpaceAfter: 4 }, o));
}
const b = (k, v, o = {}) => [{ text: k, options: Object.assign({ bold: true }, o) }, { text: v }];
function img(file, x, y, w, h, alt) {
  s.addImage({ path: file, x, y, w, h, sizing: { type: 'cover', w, h }, altText: alt, objectName: nm('photo') });
  s.addShape(SH.RECTANGLE, { x, y, w, h, fill: { color: WHITE, transparency: 100 }, line: { color: 'B8C0CC', width: 0.75 }, objectName: nm('photo_frame') });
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
  card(x, y, w, h, { fill: o.fill || WHITE, line: o.line || NAVY, lw: o.lw || 1.5, r: 0.07, dash: o.dash, name: o.name || 'diagram_box' });
  txt([{ text: title, options: { bold: true, color: o.titleColor || o.line || NAVY, breakLine: !!sub } }]
    .concat(sub ? [{ text: sub, options: { color: o.subColor || INK } }] : []),
  { x: x + 0.04, y, w: w - 0.08, h, align: 'center', valign: 'middle', fontSize: BODY, lineSpacingMultiple: 0.95 });
}

// ================================================================ HEADER
const HY = 0.3, HH = 1.62;
card(M, HY, CW, HH, { fill: HEADER, line: ORANGE, lw: 2.5, r: 0.18, name: 'header_card' });
const LG = 1.28;
contain(A('logo_college.png'), 258, 289, M + 0.3, HY + (HH - LG) / 2, LG, LG, 'The Oxford College of Engineering logo');
contain(A('logo_vtu.png'), 194, 200, M + CW - 0.3 - LG, HY + (HH - LG) / 2, LG, LG, 'VTU logo');
const TX = M + 0.3 + LG + 0.2, TW = CW - 2 * (0.3 + LG + 0.2);
txt('THE OXFORD COLLEGE OF ENGINEERING', { x: TX, y: HY + 0.08, w: TW, h: 0.48, fontSize: 30, bold: true, color: NAVY, align: 'center',
  valign: 'middle', charSpacing: 1 });
txt('DEPARTMENT OF ELECTRICAL & ELECTRONICS ENGINEERING', { x: TX, y: HY + 0.56, w: TW, h: 0.3, fontSize: 16, bold: true, color: BLUE,
  align: 'center', valign: 'middle', charSpacing: 1 });
rect(M + CW / 2 - 1.3, HY + 0.9, 2.6, 0.04, ORANGE, { name: 'header_rule' });
txt([{ text: 'MULTI-MODAL SENSOR FUSION AND Wi-Fi FTM BASED LOCALIZATION', options: { breakLine: true } },
  { text: 'FRAMEWORK FOR REAL-TIME VICTIM DETECTION IN STRUCTURAL COLLAPSES' }],
{ x: TX, y: HY + 0.97, w: TW, h: 0.6, fontSize: 18, bold: true, color: RED, align: 'center', valign: 'middle', lineSpacingMultiple: 1.0,
  objectName: 'poster_title' });

const TOP = HY + HH + 0.14;                     // section titles of the three columns
const CARD0 = TOP + SEC;                        // first card of each column
const BOTTOM = H - 0.32;                        // last card ends here

// ================================================================ COLUMN 1: abstract | block diagram
const BH = 4.86;                                // block-diagram card
const AH = BOTTOM - CARD0 - G - SEC - BH;       // abstract card takes the rest
section('ABSTRACT', X1, TOP, COLW);
card(X1, CARD0, COLW, AH, { name: 'abstract_card' });
txt([
  { text: 'Structural collapses trap victims for hours under rubble, and a single sensor either misses them or raises false alarms. This project presents a low-cost ESP32-S3 node that fuses a 24 GHz HLK-LD2410C mmWave radar, an SCD40 CO₂ sensor and an MPU6050 IMU into one ' },
  { text: 'Life Probability Index', options: { bold: true } },
  { text: ' (LPI, 0–100). An alert is raised only when radar presence is backed by two more signs: CO₂ accumulation, the victim’s tap pattern or breathing. Kalman and Haar-DWT filtering clean the data, and ' },
  { text: 'Wi-Fi Fine Time Measurement', options: { bold: true } },
  { text: ' (802.11mc) to four ESP32-C3 anchors replaces costly UWB for location. A 20-scenario simulation passed 20/20, and the working prototype raised a victim alert on the live map within 14 s.' },
], { x: X1 + 0.2, y: CARD0 + 0.14, w: COLW - 0.4, h: AH - 0.24, fontSize: 14, align: 'justify', lineSpacingMultiple: 1.02 });

const BT = CARD0 + AH + G, BY = BT + SEC;
section('BLOCK DIAGRAM', X1, BT, COLW);
card(X1, BY, COLW, BH, { name: 'block_card' });
{
  const x0 = X1 + 0.15, iw = IW;
  // sensors
  const sy = BY + 0.13, sh = 0.58, sw = (iw - 2 * 0.15) / 3;
  const ny = sy + sh + 0.26, nh = 1.22;
  [['HLK-LD2410C', '24 GHz radar', TEAL], ['SCD40', 'CO₂ · breath rise', GREEN], ['MPU6050', 'IMU · taps', AMBER]]
    .forEach(([t, sub, col], i) => {
      const x = x0 + i * (sw + 0.15);
      dbox(x, sy, sw, sh, t, sub, { line: col, titleColor: col, name: 'sensor_box' });
      arrow(x + sw / 2, sy + sh + 0.02, x + sw / 2, ny - 0.02);
    });
  // the ESP32-S3 node and its four stages
  card(x0, ny, iw, nh, { fill: WHITE, line: NAVY, lw: 2, r: 0.07, name: 'node_box' });
  txt('ESP32-S3 NODE (TAG-01)', { x: x0, y: ny + 0.04, w: iw, h: 0.28, fontSize: 13, bold: true, color: NAVY, align: 'center', valign: 'middle' });
  const cw = (iw - 0.2 - 0.12) / 2, ch = 0.36;
  [['Filter: ', 'Kalman + Haar DWT'], ['Fuse: ', 'LPI score 0–100'], ['Locate: ', 'FTM fit (x, y)'], ['Alert: ', 'LPI ≥ 75 for 3 s']]
    .forEach(([k, v], i) => {
      const cx = x0 + 0.1 + (i % 2) * (cw + 0.12), cy = ny + 0.36 + Math.floor(i / 2) * (ch + 0.07);
      card(cx, cy, cw, ch, { fill: PEACH, line: ORANGE, lw: 1, r: 0.06, name: 'node_stage' });
      txt([{ text: k, options: { bold: true, color: NAVY } }, { text: v }], { x: cx, y: cy, w: cw, h: ch, align: 'center', valign: 'middle' });
    });
  // four FTM anchors: dashed orange = Wi-Fi FTM ranging, solid navy = ESP-NOW report to anchor A1
  const ay = ny + nh + 0.42, ah = 0.58, aw = (iw - 3 * 0.12) / 4;
  for (let i = 0; i < 4; i++) {
    const ax = x0 + i * (aw + 0.12);
    dbox(ax, ay, aw, ah, `Anchor A${i + 1}`, 'ESP32-C3', { line: PURPLE, titleColor: PURPLE, lw: i === 0 ? 2.25 : 1.5, name: 'anchor_box' });
    const fx = i === 0 ? ax + aw * 0.7 : ax + aw / 2;
    arrow(fx, ny + nh + 0.03, fx, ay - 0.03, { both: true, color: ORANGE_DK, dash: 'dash', width: 1.5 });
  }
  arrow(x0 + aw * 0.3, ny + nh + 0.03, x0 + aw * 0.3, ay - 0.03, { color: NAVY, width: 2.25 });
  // anchor A1 -> laptop live map (working path) and the planned LoRa / MQTT / SMS link (dashed)
  const by = ay + ah + 0.3, bh = 0.62, mw = 2.15, pw = iw - mw - 0.3;
  dbox(x0, by, mw, bh, 'LIVE VICTIM MAP', 'laptop · LPI · alert · buzzer', { fill: ORANGE, line: ORANGE_DK, titleColor: NAVY, subColor: NAVY, name: 'live_map_box' });
  arrow(x0 + aw / 2, ay + ah + 0.03, x0 + aw / 2, by - 0.03, { color: NAVY, width: 2.25 });
  txt('USB (Web Serial)', { x: x0 + aw / 2 + 0.08, y: ay + ah + 0.04, w: 1.6, h: 0.22, color: NAVY, italic: true, valign: 'middle' });
  dbox(x0 + mw + 0.3, by, pw, bh, 'NEXT STEP (PLANNED)', 'LoRa → MQTT → SMS alert', { line: MUTED, titleColor: MUTED, subColor: MUTED, dash: 'dash', lw: 1.5, name: 'planned_box' });
  arrow(x0 + mw + 0.03, by + bh / 2, x0 + mw + 0.27, by + bh / 2, { color: MUTED, dash: 'dash', width: 1.5 });
  // legend (two rows)
  const ly = by + bh + 0.12, lh = 0.25;
  arrow(x0, ly + lh / 2, x0 + 0.4, ly + lh / 2, { color: NAVY, width: 2.25 });
  txt('data: ESP-NOW packet every 2 s, then USB to the laptop', { x: x0 + 0.48, y: ly, w: iw - 0.48, h: lh, valign: 'middle', color: NAVY });
  const l2 = ly + lh;
  arrow(x0, l2 + lh / 2, x0 + 0.4, l2 + lh / 2, { both: true, color: ORANGE_DK, dash: 'dash', width: 1.5 });
  txt('Wi-Fi FTM ranging, d = c·RTT/2', { x: x0 + 0.48, y: l2, w: 2.5, h: lh, valign: 'middle', color: ORANGE_DK });
  card(x0 + 3.2, l2 + 0.04, 0.34, lh - 0.08, { fill: WHITE, line: MUTED, dash: 'dash', lw: 1, r: 0.03, name: 'legend_planned' });
  txt('planned', { x: x0 + 3.62, y: l2, w: 0.9, h: lh, valign: 'middle', color: MUTED });
}

// ================================================================ COLUMN 2: prototype model | salient features | quote
const PH = 4.22, QH = 0.8;
const SFH = BOTTOM - CARD0 - PH - G - SEC - G - QH;
section('PROTOTYPE MODEL', X2, TOP, COLW);
card(X2, CARD0, COLW, PH, { name: 'prototype_card' });
{
  const x0 = X2 + 0.15, iw = IW;
  txt([{ text: 'Working model demonstration', options: { bold: true, color: NAVY } }, { text: '  (frames from our demo video)', options: { italic: true, color: MUTED, fontSize: 12 } }],
    { x: x0, y: CARD0 + 0.1, w: iw, h: 0.3, fontSize: 14, valign: 'middle' });
  // photo strip: 1 node on the floor -> 2 anchor on a table leg -> 3 laptop live map with the alert
  const gap = 0.2, pw = (iw - 2 * gap) / 3, ph = pw / 1.25, py = CARD0 + 0.48;
  const shots = [
    ['demo_node.jpg', 'Node + power bank placed on the floor'],
    ['demo_anchor.jpg', 'Anchor taped to a table leg'],
    ['demo_alert.jpg', 'Live map raises the VICTIM ALERT'],
  ];
  shots.forEach(([f, cap], i) => {
    const x = x0 + i * (pw + gap);
    img(L(f), x, py, pw, ph, cap);
    const by = py + ph - 0.36;                  // badge bottom-left, clear of the node and the alert banner
    s.addShape(SH.OVAL, { x: x + 0.06, y: by, w: 0.3, h: 0.3, fill: { color: ORANGE }, line: { color: WHITE, width: 1 }, objectName: nm('step_badge') });
    txt(String(i + 1), { x: x + 0.06, y: by, w: 0.3, h: 0.3, fontSize: 13, bold: true, color: NAVY, align: 'center', valign: 'middle' });
    txt(cap, { x: x - 0.04, y: py + ph + 0.05, w: pw + 0.08, h: 0.42, align: 'center', color: INK });
    if (i < 2) arrow(x + pw + 0.03, py + ph / 2, x + pw + gap - 0.03, py + ph / 2, { color: ORANGE_DK, width: 2.25 });
  });
  // LPI scoring table
  const ty = py + ph + 0.56, rh = 0.27;
  const H_ = (t, al) => ({ text: t, options: { bold: true, color: WHITE, fill: { color: NAVY }, align: al || 'left' } });
  const P = (t) => ({ text: t, options: { bold: true, color: ORANGE_DK, align: 'center' } });
  s.addTable([
    [H_('Sensor'), H_('Role'), H_('LPI', 'center')],
    ['LD2410C radar', 'Presence within 3 m', P('+40')],
    ['SCD40 CO₂', 'Rise ≥ 15 ppm/min', P('+25')],
    ['MPU6050 IMU', 'Tap pattern', P('+20')],
    ['Radar (exp.)', 'Breathing rhythm', P('+15')],
  ].map((r) => r.map((c) => (typeof c === 'string' ? { text: c } : c))), {
    x: x0, y: ty, w: iw, colW: [1.45, iw - 1.45 - 0.7, 0.7], rowH: rh, fontFace: FONT, fontSize: BODY, color: INK,
    fill: { color: WHITE }, border: { type: 'solid', pt: 0.75, color: 'B8C0CC' }, margin: [0.02, 0.07, 0.02, 0.07], valign: 'middle',
    objectName: 'lpi_table',
  });
  // serial result of the hardware run
  const sy = ty + 5 * rh + 0.12;
  card(x0, sy, iw, 0.42, { fill: NAVY, r: 0.06, name: 'serial_result' });
  txt([{ text: 'Serial output, #214:  ', options: { color: WHITE } }, { text: 'VICTIM ALERT: ACTIVE, LPI 85/100', options: { bold: true, color: ORANGE } }],
    { x: x0, y: sy, w: iw, h: 0.42, align: 'center', valign: 'middle' });
}
const ST = CARD0 + PH + G, SY = ST + SEC;
section('SALIENT FEATURES', X2, ST, COLW);
card(X2, SY, COLW, SFH, { name: 'features_card' });
bullets([
  b('Sensor fusion: ', 'radar + CO₂ + IMU combined into one LPI score (0–100).'),
  b('Low false alarms: ', 'radar is mandatory and radar alone gives at most 55, so no single sensor can raise an alert.'),
  b('Signal filtering: ', 'Kalman filter and Haar DWT on CO₂; tap detection at 500 Hz.'),
  b('Localization: ', 'Wi-Fi FTM trilateration with 4 anchors; no extra ranging chip on the node.'),
  b('Live reporting: ', 'ESP-NOW packet every 2 s via anchor A1 to the live map; LoRa/MQTT planned.'),
  b('Low cost: ', '≈ ₹5,150 per node; ≈ ₹30,050 for the full kit.'),
], { x: X2 + 0.2, y: SY + 0.14, w: COLW - 0.4, h: SFH - 0.22, fontSize: 13 });
const QY = BOTTOM - QH;
card(X2, QY, COLW, QH, { fill: ORANGE, line: ORANGE_DK, lw: 1.5, r: 0.16, name: 'quote_box' });
txt([{ text: '“EVERY SECOND COUNTS –', options: { breakLine: true } }, { text: 'FIND LIFE FAST”' }], { x: X2 + 0.1, y: QY, w: COLW - 0.2, h: QH,
  fontSize: 19, bold: true, color: NAVY, align: 'center', valign: 'middle', charSpacing: 2, lineSpacingMultiple: 0.95 });

// ================================================================ COLUMN 3: result | LPI chart | submitted by
const CH = 2.4, SBH = 1.76;
const RH = BOTTOM - CARD0 - G - CH - G - SBH;
section('RESULT', X3, TOP, COLW);
card(X3, CARD0, COLW, RH, { name: 'result_card' });
{
  const x0 = X3 + 0.15, iw = IW;
  txt([{ text: 'Orange: ', options: { bold: true, color: ORANGE_DK } }, { text: 'our hardware runs.    ' },
    { text: 'Blue: ', options: { bold: true, color: BLUE } }, { text: 'simulation, same firmware code.' }],
  { x: x0, y: CARD0 + 0.1, w: iw, h: 0.24, valign: 'middle' });
  const tw = (iw - 3 * 0.1) / 4, th = 0.82, ty = CARD0 + 0.42;
  [['14 s', 'first report to alert', true], ['±1.9 m', 'node on the live map', true], ['20/20', 'scenarios passed', false], ['0/16', 'false alarms', false]]
    .forEach(([big, lab, hw], i) => {
      const x = x0 + i * (tw + 0.1);
      card(x, ty, tw, th, { fill: hw ? HW_TILE : SIM_TILE, r: 0.07, name: 'stat_tile' });
      txt(big, { x, y: ty + 0.04, w: tw, h: 0.38, fontSize: 20, bold: true, color: hw ? ORANGE_DK : BLUE, align: 'center', valign: 'middle' });
      txt(lab, { x: x + 0.04, y: ty + 0.4, w: tw - 0.08, h: 0.4, align: 'center', valign: 'top', color: INK });
    });
  const by = ty + th + 0.14;
  bullets([
    b('Hardware run: ', 'report #207 LPI 40 (radar, still target at 1.87\u00A0m); #208 LPI 65 (CO₂ +46.5 ppm/min); #209 LPI 85 (6 taps in 1.2\u00A0s).'),
    b('VICTIM ALERT: ACTIVE ', 'at report #214 (LPI 85/100), 14\u00A0s after the first report.', { color: RED }),
    b('No single-sensor alarm: ', 'radar alone reaches only 40–55; fusion crossed the 75 threshold.'),
    b('Live demo: ', '4/4 anchors in the FTM fix; node on the live map at ±1.9\u00A0m; alert banner and buzzer on the laptop.'),
    b('Event log: ', '2 alerts at LPI 85, the second 4 s after the third sign.'),
    b('Simulation: ', '20/20 LPI scenarios passed; Simulink fix (0.998,\u00A01.5)\u00A0m with anchors at (0,0), (3,0), (0,3).'),
  ], { x: x0 + 0.05, y: by, w: iw - 0.05, h: CARD0 + RH - by - 0.1, fontSize: 12.5, paraSpaceAfter: 3 });
}
// LPI rise during the hardware run: step chart, reports every 2 s from report #207, alert line at 75
const CY = CARD0 + RH + G;
card(X3, CY, COLW, CH, { name: 'chart_card' });
{
  const x0 = X3 + 0.15;
  txt('LPI rise during the hardware run', { x: x0, y: CY + 0.08, w: IW, h: 0.28, fontSize: 13.5, bold: true, color: NAVY, align: 'center', valign: 'middle' });
  const px = x0 + 0.5, pw = IW - 0.62, py = CY + 0.5, ph = CH - 0.5 - 0.6;
  const X = (t) => px + pw * t / 14, Y = (v) => py + ph * (1 - v / 100);
  [25, 50, 100].forEach((v) => hline(px, Y(v), pw, GRID, 0.75, 'solid', 'grid'));
  [[0, 2, 40], [2, 4, 65], [4, 14, 85]].forEach(([t0, t1, v]) => rect(X(t0), Y(v), X(t1) - X(t0), Y(0) - Y(v), PEACH, { name: 'lpi_area' }));
  hline(px, Y(75), pw, RED, 1.5, 'dash', 'lpi_alert_line');
  hline(px, Y(0), pw, MUTED, 1, 'solid', 'lpi_axis');
  vline(px, Y(100), ph, MUTED, 1, 'lpi_axis');
  // the step line
  hline(X(0), Y(40), X(2) - X(0), NAVY, 2.5, 'solid', 'lpi_step');
  vline(X(2), Y(65), Y(40) - Y(65), NAVY, 2.5, 'lpi_step');
  hline(X(2), Y(65), X(4) - X(2), NAVY, 2.5, 'solid', 'lpi_step');
  vline(X(4), Y(85), Y(65) - Y(85), NAVY, 2.5, 'lpi_step');
  hline(X(4), Y(85), X(14) - X(4), NAVY, 2.5, 'solid', 'lpi_step');
  s.addShape(SH.OVAL, { x: X(14) - 0.08, y: Y(85) - 0.08, w: 0.16, h: 0.16, fill: { color: RED }, line: { color: WHITE, width: 1 }, objectName: 'lpi_alert_dot' });
  // axes
  [0, 25, 50, 75, 100].forEach((v) => txt(String(v), { x: px - 0.5, y: Y(v) - 0.11, w: 0.42, h: 0.22, align: 'right', valign: 'middle',
    color: v === 75 ? RED : MUTED, bold: v === 75 }));
  txt('LPI', { x: X3 + 0.06, y: Y(37.5) - 0.11, w: 0.36, h: 0.22, bold: true, color: MUTED, align: 'center', valign: 'middle' });
  for (let t = 0; t <= 14; t += 2) txt(String(t), { x: X(t) - 0.2, y: Y(0) + 0.04, w: 0.4, h: 0.22, align: 'center', color: MUTED });
  txt('seconds since report #207 (a report every 2 s)', { x: px, y: Y(0) + 0.28, w: pw, h: 0.22, align: 'center', color: MUTED });
  // labels
  txt('alert 75', { x: X(0) + 0.04, y: Y(75) - 0.24, w: 0.9, h: 0.22, bold: true, color: RED, valign: 'middle' });
  [[0, 2, 40, 'radar'], [2, 4, 65, '+ CO₂']].forEach(([t0, t1, v, lab]) => {
    txt([{ text: String(v), options: { bold: true, breakLine: true } }, { text: lab }],
      { x: X(t0) - 0.05, y: Y(v) + 0.04, w: X(t1) - X(t0) + 0.1, h: 0.44, align: 'center', color: NAVY, lineSpacingMultiple: 0.95 });
  });
  txt([{ text: '85', options: { bold: true } }, { text: ' = radar + CO₂ + IMU taps' }], { x: X(4) + 0.08, y: Y(85) - 0.25, w: X(14) - X(4) - 0.3, h: 0.22, color: NAVY, valign: 'middle' });
  txt('VICTIM ALERT at report #214', { x: X(5), y: Y(75) + 0.06, w: X(14) - X(5) - 0.06, h: 0.22, bold: true, color: RED, align: 'right', valign: 'middle' });
}
const SBY = BOTTOM - SBH;
card(X3, SBY, COLW, SBH, { fill: NAVY, line: ORANGE, lw: 2.25, r: 0.16, name: 'submitted_box' });
txt([
  { text: 'SUBMITTED BY', options: { bold: true, color: ORANGE, fontSize: 16, breakLine: true, charSpacing: 3 } },
  { text: 'ANANYA B K (1OX23EE002)', options: { bold: true, breakLine: true } },
  { text: 'BENNY HINN (1OX23EE005)', options: { bold: true, breakLine: true } },
  { text: 'L JIVITESH (1OX23EE024)', options: { bold: true, breakLine: true } },
  { text: 'MUHAMMED ZENIN P (1OX22EE017)', options: { bold: true, breakLine: true } },
  { text: 'GUIDE – Dr. NISHA C. RANI', options: { bold: true, color: ORANGE, fontSize: 13.5, breakLine: true } },
  { text: 'Associate Professor, Dept. of EEE, TOCE' },
], { x: X3 + 0.1, y: SBY, w: COLW - 0.2, h: SBH, fontSize: BODY, color: WHITE, align: 'center', valign: 'middle', lineSpacingMultiple: 1.05 });

if (require.main === module) {
  (async () => {
    await pres.writeFile({ fileName: OUT });
    const themeJs = process.env.APPLY_THEME;   // the pptx skill's apply_theme.js, when available
    if (themeJs) await require(themeJs).applyTheme(OUT, THEME);
    const fixed = await require('./fix_pptx_paragraphs')(OUT);
    console.log('wrote', OUT, '| stray pPr removed', fixed, '| abstract', AH.toFixed(2), '| features', SFH.toFixed(2), '| result', RH.toFixed(2), 'in');
  })();
}
