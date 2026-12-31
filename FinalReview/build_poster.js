// Builds Victim_Detection_Poster_A3.pptx: one A3 portrait page (297 x 420 mm) explaining the project
// from the problem to the results. Every element is a native, editable PowerPoint shape or text box.
//
// Run:   node build_poster.js          (needs pptxgenjs: npm install pptxgenjs@3.12.0)
// Print: open the .pptx in PowerPoint and File > Export > PDF, or use the PDF built next to it.
//
// Photos and hardware numbers: fill PHOTOS and HW below and run again. Anything left null is drawn
// as a clearly marked placeholder (grey photo box / amber "fill in" box): no number is invented.
const path = require('path');
const pptxgen = require('pptxgenjs');

const HERE = __dirname;
const A = (...p) => path.join(HERE, 'assets', ...p);
const OUT = path.join(HERE, 'Victim_Detection_Poster_A3.pptx');

// ---------------------------------------------------------------- fill in
const PHOTOS = {            // file names in assets/poster/, or null for a placeholder
  tag: 'photo_tag.jpg',     // the assembled victim tag (frame from the team's demo video)
  anchor: 'photo_anchor.jpg', // one ESP32-C3 anchor taped to a table leg (same video)
};
// Hardware results [big, label]: read from the event log in the team's demo video (27-11-2026 run).
// A null big value is drawn as an amber "fill in" box.
const HW = [
  ['2', 'VICTIM ALERTs, both at LPI 85'],
  ['4 s', 'from the third sign of life to the alert'],
  ['4/4', 'anchors answering, all used in the fix'],
  ['±1.5–2 m', 'position ±, anchors not yet calibrated'],
];
const DASHBOARD = ['dashboard_real_alert.jpg', 1512, 640];   // frame of the live alert in the demo video

// ---------------------------------------------------------------- style
const W = 11.69, H = 16.54;                 // A3 portrait, inches
const M = 0.45, CW = W - 2 * M, GUT = 0.25;
const COL = (CW - GUT) / 2, X1 = M, X2 = M + COL + GUT;
const GAPY = 0.2;                           // between rows
const FONT = 'Calibri';
const DARK = '17212B', INK = '1B2430', MUTED = '55606C', CARD = 'F2F5F8', LINE = 'D5DCE4', WHITE = 'FFFFFF';
const RED = 'C62828', RED_SOFT = 'FBE9E9', HEAD_SOFT = 'B8C6D4', TAGLINE = 'FF9E94';
const S1 = '2A78D6', S2 = 'EB6834', S3 = '1BAF7A', S4 = 'EDA100';   // radar, breathing, CO2, IMU (as on the map)
const AMB_FILL = 'FFF2B3', AMB_LINE = 'B58900', AMB_INK = '5C4A00';
const THEME = {
  name: 'VictimTag Poster', headFontFace: FONT, bodyFontFace: FONT,
  colors: { dk1: INK, lt1: WHITE, dk2: DARK, lt2: CARD, accent1: RED, accent2: S1, accent3: S2, accent4: S3,
    accent5: S4, accent6: MUTED, hlink: S1, folHlink: MUTED },
};

const pres = new pptxgen();
pres.defineLayout({ name: 'A3_PORTRAIT', width: W, height: H });
pres.layout = 'A3_PORTRAIT';
pres.theme = { headFontFace: FONT, bodyFontFace: FONT };
pres.title = 'Victim detection and Wi-Fi FTM localization - A3 poster';
pres.author = 'Dept. of EEE, The Oxford College of Engineering';
const SH = pres.shapes;
const s = pres.addSlide();
s.background = { color: WHITE };

// ---------------------------------------------------------------- helpers
let nObj = 0;
const nm = (base) => `${base}_${++nObj}`;
function txt(text, o) {
  s.addText(text, Object.assign({ isTextBox: true, fontFace: FONT, color: INK, margin: 0, valign: 'top',
    fontSize: 11, objectName: nm('text') }, o));
}
function rect(x, y, w, h, o = {}) {
  s.addShape(o.round === false ? SH.RECTANGLE : SH.ROUNDED_RECTANGLE, Object.assign({
    x, y, w, h, fill: { color: o.fill || CARD },
    line: o.line ? { color: o.line, width: o.lw || 1, dashType: o.dash || 'solid' } : { color: o.fill || CARD, width: 0 },
    objectName: nm(o.name || 'box') }, o.round === false ? {} : { rectRadius: o.r == null ? 0.12 : o.r }));
}
function icon(name, x, y, d, variant = 'w') {
  s.addImage({ path: A('poster', 'icons', `${name}_${variant}.png`), x, y, w: d, h: d, altText: name, objectName: nm('icon') });
}
function iconDisc(name, x, y, d, fill = DARK, variant = 'w') {
  s.addShape(SH.OVAL, { x, y, w: d, h: d, fill: { color: fill }, line: { color: fill, width: 0 }, objectName: nm('disc') });
  icon(name, x + d * 0.2, y + d * 0.2, d * 0.6, variant);
}
function heading(name, title, x, y, w, size = 16) {
  iconDisc(name, x, y, 0.4);
  txt(title, { x: x + 0.52, y, w: w - 0.52, h: 0.4, fontSize: size, bold: true, valign: 'middle', color: INK });
}
function bullets(items, o) {
  const runs = [];
  items.forEach((it, i) => {
    const parts = Array.isArray(it) ? it : [it];
    parts.forEach((p, j) => {
      const t = typeof p === 'string' ? { text: p } : p;
      const opt = Object.assign({}, t.options || {});
      if (j === 0) opt.bullet = { indent: 12 };
      if (j === parts.length - 1 && i < items.length - 1) opt.breakLine = true;
      runs.push({ text: t.text, options: opt });
    });
  });
  txt(runs, Object.assign({ paraSpaceAfter: 3 }, o));
}
function imageContain(file, w0, h0, x, y, w, h, alt) {
  const k = Math.min(w / w0, h / h0), iw = w0 * k, ih = h0 * k;
  s.addImage({ path: file, x: x + (w - iw) / 2, y: y + (h - ih) / 2, w: iw, h: ih, altText: alt, objectName: nm('image') });
}
function photo(key, label, x, y, w, h) {
  if (PHOTOS[key]) {
    s.addImage({ path: A('poster', PHOTOS[key]), x, y, w, h, sizing: { type: 'cover', w, h }, altText: label,
      objectName: `photo_${key}` });
    return;
  }
  rect(x, y, w, h, { fill: 'E8EDF2', line: 'A3AFBC', dash: 'dash', lw: 1.25, r: 0.08, name: `photo_${key}_placeholder` });
  const d = Math.min(0.42, h * 0.3);
  icon('camera', x + (w - d) / 2, y + h / 2 - d - 0.02, d, 'm');
  txt([{ text: 'PHOTO', options: { bold: true, breakLine: true, charSpacing: 2 } }, { text: label }],
    { x: x + 0.06, y: y + h / 2 + 0.04, w: w - 0.12, h: Math.min(0.62, h / 2 - 0.06), fontSize: 9.5, color: MUTED, align: 'center' });
}
function line(x1, y1, x2, y2, o = {}) {
  s.addShape(SH.LINE, { x: Math.min(x1, x2), y: Math.min(y1, y2), w: Math.max(Math.abs(x2 - x1), 0.001),
    h: Math.max(Math.abs(y2 - y1), 0.001), flipH: x2 < x1, flipV: y2 < y1,
    line: { color: o.color || MUTED, width: o.width || 1.25, dashType: o.dash || 'solid' }, objectName: nm('line') });
}

// ================================================================ HEADER
const HH = 2.28;
rect(0, 0, W, HH, { fill: DARK, round: false, name: 'header_background' });
const LD = 1.3, LY = 0.5;
for (const [lx, file, w0, h0, alt] of [[M, 'logo_college.png', 258, 289, 'College logo'],
  [W - M - LD, 'logo_vtu.png', 194, 200, 'VTU logo']]) {
  s.addShape(SH.OVAL, { x: lx, y: LY, w: LD, h: LD, fill: { color: WHITE }, line: { color: WHITE, width: 0 }, objectName: nm('logo_disc') });
  imageContain(A(file), w0, h0, lx + 0.17, LY + 0.17, LD - 0.34, LD - 0.34, alt);
}
const TX = M + LD + 0.3, TW = W - 2 * TX;
txt('DEPARTMENT OF EEE  ·  THE OXFORD COLLEGE OF ENGINEERING, BENGALURU  ·  VTU',
  { x: TX, y: 0.22, w: TW, h: 0.24, fontSize: 9.5, color: HEAD_SOFT, align: 'center', charSpacing: 1.5, bold: true });
txt('Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses',
  { x: TX, y: 0.5, w: TW, h: 1.16, fontSize: 22, bold: true, color: WHITE, align: 'center', valign: 'middle',
    lineSpacingMultiple: 0.95, objectName: 'poster_title' });
txt('Who is alive under the rubble, and where.',
  { x: TX, y: 1.68, w: TW, h: 0.28, fontSize: 14, italic: true, color: TAGLINE, align: 'center' });
txt([{ text: 'Ananya B. K.  ·  Benny Hinn  ·  L. Jivitesh  ·  Mohammed Zenin P', options: { bold: true } },
  { text: '      Guide: Dr. Nisha C. Rani' }],
{ x: 0.3, y: 1.96, w: W - 0.6, h: 0.24, fontSize: 11, color: 'E6ECF2', align: 'center' });

// ================================================================ ROW A: problem | solution
const AY = HH + GAPY, AH = 1.5;
rect(X1, AY, COL, AH, { fill: CARD, name: 'problem_card' });
heading('problem', 'The problem', X1 + 0.18, AY + 0.13, COL - 0.3);
bullets([
  'After a collapse, trapped survivors must be found fast: the chance of survival falls sharply after 72 hours.',
  'Rescuers search blind, and a single sensor gives false alarms.',
  'A sign of life is not enough: the team must know where it is.',
], { x: X1 + 0.2, y: AY + 0.6, w: COL - 0.36, h: AH - 0.66, fontSize: 10.5 });

rect(X2, AY, COL, AH, { fill: RED_SOFT, name: 'solution_card' });
heading('idea', 'Our solution', X2 + 0.18, AY + 0.13, COL - 0.3);
txt([
  { text: 'A low-cost sensor tag is pushed into a void in the rubble. It fuses ' },
  { text: 'three independent signs of life', options: { bold: true } },
  { text: ' (radar, CO₂, motion) into a ' },
  { text: 'Life Probability Index', options: { bold: true } },
  { text: ', alerts only when they agree, and ' },
  { text: 'locates itself with Wi-Fi FTM', options: { bold: true } },
  { text: '. The command post sees who is alive and where.' },
], { x: X2 + 0.2, y: AY + 0.6, w: COL - 0.38, h: AH - 0.66, fontSize: 11 });

// ================================================================ ROW B: how it works (3 stages)
const BY = AY + AH + GAPY + 0.02;
heading('sense', 'How it works: from the void to the command post', X1, BY, CW, 17);
const PY = BY + 0.5, PH = 3.34, GAP = 0.34;
const PWS = [3.0, 3.15, CW - 3.0 - 3.15 - 2 * GAP];
const PX = [X1, X1 + PWS[0] + GAP, X1 + PWS[0] + PWS[1] + 2 * GAP];
const MY = PY + 0.62, MH = 2.0, DESC_Y = MY + MH + 0.1, DESC_H = PY + PH - DESC_Y - 0.06;
[['1', 'SENSE', 'Victim tag in the void'], ['2', 'LOCATE', 'Wi-Fi FTM anchors'], ['3', 'ALERT', 'Live command-post map']]
  .forEach(([n, k, t], i) => {
    const x = PX[i], w = PWS[i];
    rect(x, PY, w, PH, { fill: WHITE, line: LINE, lw: 1, name: `stage_${n}` });
    s.addShape(SH.OVAL, { x: x + 0.14, y: PY + 0.14, w: 0.36, h: 0.36, fill: { color: RED }, line: { color: RED, width: 0 }, objectName: nm('step_disc') });
    txt(n, { x: x + 0.14, y: PY + 0.14, w: 0.36, h: 0.36, fontSize: 14, bold: true, color: WHITE, align: 'center', valign: 'middle' });
    txt([{ text: k, options: { bold: true, color: RED, charSpacing: 2, fontSize: 10, breakLine: true } },
      { text: t, options: { bold: true, fontSize: 13 } }], { x: x + 0.6, y: PY + 0.1, w: w - 0.7, h: 0.5 });
    if (i < 2) {
      s.addShape(SH.RIGHT_ARROW, { x: x + w + 0.05, y: MY + MH / 2 - 0.16, w: GAP - 0.1, h: 0.32,
        fill: { color: DARK }, line: { color: DARK, width: 0 }, objectName: nm('flow_arrow') });
    }
  });
const desc = (i, runs) => txt(runs, { x: PX[i] + 0.16, y: DESC_Y, w: PWS[i] - 0.32, h: DESC_H, fontSize: 10 });
// stage 1: the tag
photo('tag', 'assembled victim tag (top view)', PX[0] + 0.14, MY, PWS[0] - 0.28, MH);
desc(0, [{ text: 'Our prototype: ESP32-S3 + ' }, { text: '24 GHz radar', options: { bold: true } }, { text: ' (LD2410C), ' },
  { text: 'CO₂ sensor', options: { bold: true } }, { text: ' (SCD40) and ' }, { text: 'IMU', options: { bold: true } },
  { text: ' (MPU6050). Scores signs of life 10× a second.' }]);
// stage 2: a small native diagram + the anchor photo
{
  const x = PX[1] + 0.14, dw = 1.62, y = MY, h = MH;
  rect(x, y, dw, h, { fill: CARD, r: 0.08, name: 'ftm_diagram_area' });
  const rx = x + 0.34, ry = y + 0.34, rw = dw - 0.68, rh = h - 0.68;
  rect(rx, ry, rw, rh, { fill: WHITE, line: '8C99A8', lw: 1, round: false, name: 'ftm_room' });
  const tag = [rx + rw * 0.62, ry + rh * 0.42];
  const anchors = [['A4', rx, ry, -1, -1], ['A3', rx + rw, ry, 1, -1], ['A1', rx, ry + rh, -1, 1], ['A2', rx + rw, ry + rh, 1, 1]];
  anchors.forEach(([, ax, ay]) => line(tag[0], tag[1], ax, ay, { color: S1, dash: 'dash', width: 1.25 }));
  anchors.forEach(([lab, ax, ay, sx, sy]) => {
    rect(ax - 0.09, ay - 0.09, 0.18, 0.18, { fill: WHITE, line: DARK, lw: 1.5, round: false, name: `ftm_${lab}` });
    txt(lab, { x: ax + (sx < 0 ? -0.36 : 0.1), y: ay + (sy < 0 ? -0.29 : 0.09), w: 0.26, h: 0.2, fontSize: 9, bold: true,
      color: DARK, align: sx < 0 ? 'right' : 'left' });
  });
  s.addShape(SH.OVAL, { x: tag[0] - 0.1, y: tag[1] - 0.1, w: 0.2, h: 0.2, fill: { color: RED }, line: { color: WHITE, width: 1.5 }, objectName: 'ftm_tag' });
  txt('tag', { x: tag[0] - 0.25, y: tag[1] + 0.12, w: 0.5, h: 0.2, fontSize: 9, bold: true, color: RED, align: 'center' });
  photo('anchor', 'one anchor (ESP32-C3)', x + dw + 0.1, y, PWS[1] - 0.28 - dw - 0.1, h);
}
desc(1, [{ text: '4 ESP32-C3 anchors', options: { bold: true } }, { text: ' at the corners (here on a table leg). The tag times Wi-Fi round trips (802.11mc ' },
  { text: 'FTM', options: { bold: true } }, { text: ') and solves its x, y.' }]);
// stage 3: the dashboard
imageContain(A('poster', DASHBOARD[0]), DASHBOARD[1], DASHBOARD[2], PX[2] + 0.12, MY, PWS[2] - 0.24, MH, 'Live map during a victim alert, from our demo');
desc(2, [{ text: 'Our live run: an anchor on USB relays the tag\'s packets to a laptop, and the map raises a ' },
  { text: 'red VICTIM ALERT with a buzzer', options: { bold: true, color: RED } },
  { text: ' at LPI 85 (radar + CO₂ + knocks).' }]);

// ================================================================ ROW C: LPI | false alarms
const CY = PY + PH + GAPY, CH = 2.95;
rect(X1, CY, COL, CH, { fill: CARD, name: 'lpi_card' });
heading('score', 'Detecting a victim: Life Probability Index', X1 + 0.18, CY + 0.13, COL - 0.3);
{
  const bx = X1 + 0.22, bw = COL - 0.44, by = CY + 0.92, bh = 0.42;
  const segs = [[40, S1, 'Radar presence', '+40'], [15, S2, 'Breathing', '+15'], [25, S3, 'CO₂ rise', '+25'], [20, S4, 'Knocks/motion', '+20']];
  let cx = bx;
  segs.forEach(([v, col, name, pts]) => {
    const sw = bw * v / 100;
    rect(cx, by, sw, bh, { fill: col, round: false, name: `lpi_${name}` });
    txt(pts, { x: cx, y: by, w: sw, h: bh, fontSize: 13, bold: true, color: WHITE, align: 'center', valign: 'middle' });
    txt(name, { x: cx - 0.05, y: by + bh + 0.05, w: sw + 0.1, h: 0.2, fontSize: 9.5, color: INK, align: 'center' });
    cx += sw;
  });
  const tx = bx + bw * 0.75;
  line(tx, by - 0.12, tx, by + bh + 0.02, { color: DARK, width: 2.5 });
  txt('VICTIM ALERT at 75', { x: tx - 1.1, y: by - 0.36, w: 2.2, h: 0.22, fontSize: 10.5, bold: true, color: RED, align: 'center' });
  const ry0 = by + bh + 0.36;
  bullets([
    [{ text: 'Alert', options: { bold: true, color: RED } }, ' when the LPI stays ≥ 75 for 3 s; it holds while ≥ 60.'],
    [{ text: 'No single sensor can reach 75', options: { bold: true } }, ': the radar alone gives at most 55.'],
  ], { x: X1 + 0.22, y: ry0, w: COL - 0.42, h: 0.44, fontSize: 10.5, paraSpaceAfter: 2 });
  [['40 + 25 + 20 = 85', 'person + CO₂ + knocks', true], ['40 + 15 + 25 = 80', 'unconscious, still victim', true],
    ['40 + 15 = 55', 'maybe a rescuer standing near', false]].forEach(([sum, why, alert], i) => {
    const ey = ry0 + 0.5 + i * 0.24;
    txt(sum, { x: X1 + 0.24, y: ey, w: 1.45, h: 0.22, fontSize: 10.5, bold: true, valign: 'middle' });
    rect(X1 + 1.72, ey + 0.01, 0.86, 0.2, { fill: alert ? RED : 'C9D1DA', r: 0.06, name: 'example_chip' });
    txt(alert ? 'ALERT' : 'no alert', { x: X1 + 1.72, y: ey + 0.01, w: 0.86, h: 0.2, fontSize: 9, bold: true,
      color: alert ? WHITE : INK, align: 'center', valign: 'middle' });
    txt(why, { x: X1 + 2.68, y: ey, w: COL - 2.9, h: 0.22, fontSize: 10, color: MUTED, valign: 'middle' });
  });
}

rect(X2, CY, COL, CH, { fill: CARD, name: 'false_alarm_card' });
heading('shield', 'Rejecting false alarms', X2 + 0.18, CY + 0.13, COL - 0.3);
[
  ['timer', 'Rescuers placing the tag', '60 s hold-off after it comes to rest; their CO₂ must keep rising after arming to count.'],
  ['walk', 'People walking past', 'each radar target is tracked; moving over 1.2 m or seen under 10 s = passer-by.'],
  ['air', 'Breath on the CO₂ sensor', 'a sudden jump of 100 ppm or more is a puff: ignored for 2 min.'],
  ['vib', 'Machinery and vibration', 'radar not counted while the IMU feels vibration; knocks paused.'],
  ['ruler', 'People outside the void', 'everything the radar sees beyond 3 m is ignored.'],
  ['rule', 'One faulty sensor', 'at most 55 points: a second, independent sensor must agree.'],
].forEach(([ic, head, body], i) => {
  const ry = CY + 0.6 + i * 0.38;
  iconDisc(ic, X2 + 0.22, ry + 0.03, 0.3, WHITE, 'd');
  txt([{ text: head + ': ', options: { bold: true } }, { text: body }],
    { x: X2 + 0.62, y: ry, w: COL - 0.8, h: 0.37, fontSize: 10.5, valign: 'middle' });
});

// ================================================================ ROW D: inside the tag | results
const DY = CY + CH + GAPY, DH = 2.62;
rect(X1, DY, COL, DH, { fill: CARD, name: 'inside_card' });
heading('chip', 'Inside the tag', X1 + 0.18, DY + 0.13, COL - 0.3);
{
  const cx = X1 + COL / 2, cy = DY + 1.22;
  const blk = (x, y, w, h, title, sub, fill, ink = WHITE) => {
    rect(x, y, w, h, { fill, r: 0.06, name: 'block' });
    txt([{ text: title, options: { bold: true, breakLine: !!sub } }].concat(sub ? [{ text: sub, options: { fontSize: 8.5 } }] : []),
      { x: x + 0.04, y, w: w - 0.08, h, fontSize: 10, color: ink, align: 'center', valign: 'middle' });
  };
  line(X1 + 1.62, cy, cx - 0.7, cy, { color: MUTED, width: 1.5 });
  line(cx + 0.7, cy - 0.12, X1 + COL - 1.62, cy - 0.32, { color: MUTED, width: 1.5 });
  line(cx + 0.7, cy + 0.12, X1 + COL - 1.62, cy + 0.3, { color: MUTED, width: 1.5 });
  line(cx, DY + 0.86, cx, cy - 0.28, { color: MUTED, width: 1.5 });
  line(cx, cy + 0.28, cx, cy + 0.44, { color: MUTED, width: 1.5 });
  blk(cx - 0.7, cy - 0.28, 1.4, 0.56, 'ESP32-S3', 'FreeRTOS, 2 cores', DARK);
  blk(X1 + 0.22, cy - 0.27, 1.4, 0.54, 'LD2410C radar', '24 GHz · UART', S1);
  blk(X1 + COL - 1.62, cy - 0.56, 1.4, 0.48, 'SCD40 CO₂', 'I²C', '138A60');
  blk(X1 + COL - 1.62, cy + 0.06, 1.4, 0.48, 'MPU6050 IMU', 'I²C · 500 Hz', 'A87100');
  blk(cx - 0.95, DY + 0.56, 1.9, 0.3, 'Wi-Fi FTM + ESP-NOW', null, 'DDE4EC', INK);
  blk(cx - 0.95, cy + 0.44, 1.9, 0.3, '18650 · TP4056 · MT3608', null, 'DDE4EC', INK);
  bullets([
    'Kalman filter and wavelet (Haar DWT) denoising; breathing found by autocorrelation.',
    'Radar and radio on one core; sensors and the 10 Hz fusion core on the other.',
  ], { x: X1 + 0.22, y: DY + 2.02, w: COL - 0.42, h: 0.56, fontSize: 10, paraSpaceAfter: 1 });
}

rect(X2, DY, COL, DH, { fill: WHITE, line: LINE, lw: 1, name: 'results_card' });
heading('results', 'Results', X2 + 0.18, DY + 0.13, COL - 0.3);
{
  const cwid = (COL - 0.36 - 3 * 0.1) / 4;
  const stat = (x, y, h, big, small, amber) => {
    rect(x, y, cwid, h, { fill: amber ? AMB_FILL : CARD, line: amber ? AMB_LINE : null, lw: 1, r: 0.08, name: 'stat' });
    txt(big, { x: x + 0.03, y: y + 0.04, w: cwid - 0.06, h: 0.32, fontSize: big.length > 6 ? 14 : 18, bold: true,
      color: amber ? AMB_INK : RED, align: 'center', valign: 'middle' });
    txt(small, { x: x + 0.05, y: y + 0.37, w: cwid - 0.1, h: h - 0.4, fontSize: 8.5, color: amber ? AMB_INK : INK, align: 'center' });
  };
  const label = (head, rest, y) => txt([{ text: head, options: { bold: true, charSpacing: 1 } }, { text: '   ' + rest }],
    { x: X2 + 0.2, y, w: COL - 0.4, h: 0.18, fontSize: 8.5, color: MUTED });
  label('IN SIMULATION', 'the same firmware code with realistic sensor models', DY + 0.6);
  [['20/20', 'scenarios OK: 4/4 victims found, 0/16 false alarms'],
    ['10/10', 'people walking past rejected'],
    ['0/12', 'breath puffs counted as a CO₂ rise'],
    ['2.23→0.13', 'm position error, before → after calibration']].forEach(([b, t], i) =>
    stat(X2 + 0.18 + i * (cwid + 0.1), DY + 0.8, 0.82, b, t, false));
  label('ON HARDWARE', 'our live run, from the dashboard event log', DY + 1.68);
  HW.forEach(([v, t], i) => stat(X2 + 0.18 + i * (cwid + 0.1), DY + 1.88, 0.68, v || '__', t, !v));
}

// ================================================================ ROW E: limitations | future
const EY = DY + DH + GAPY, EH = 1.48;
rect(X1, EY, COL, EH, { fill: CARD, name: 'limits_card' });
heading('limits', 'Limitations', X1 + 0.18, EY + 0.12, COL - 0.3, 15);
bullets([
  'The radar sees 3 m, not through thick concrete: the tag goes into the void.',
  'Breathing from a low-cost radar is experimental; alerts never rely on it.',
  'CO₂ takes 1–6 min and cannot tell rescuers from a victim.',
  'Position is 2D, ±1.5–2 m before anchor calibration; tested indoors so far.',
], { x: X1 + 0.2, y: EY + 0.56, w: COL - 0.36, h: EH - 0.6, fontSize: 10, paraSpaceAfter: 1 });

rect(X2, EY, COL, EH, { fill: CARD, name: 'future_card' });
heading('future', 'Future scope', X2 + 0.18, EY + 0.12, COL - 0.3, 15);
bullets([
  'Vital-signs radar for heartbeat; a microphone as a 4th sign of life.',
  'UWB anchors for ~10 cm positioning, and 3D.',
  'LoRa uplink and a cloud dashboard; several tags per site.',
  'Tags placed by drones or robots; field trials in a mock collapse.',
], { x: X2 + 0.2, y: EY + 0.56, w: COL - 0.36, h: EH - 0.6, fontSize: 10, paraSpaceAfter: 1 });

// ================================================================ FOOTER
const FY = EY + EH + 0.1;
txt([
  { text: 'Hardware: ', options: { bold: true } },
  { text: 'ESP32-S3 · HLK-LD2410C 24 GHz radar · Sensirion SCD40 · MPU6050 · 4 × ESP32-C3 SuperMini.   ' },
  { text: 'Software: ', options: { bold: true } },
  { text: 'FreeRTOS · ESP-NOW · Wi-Fi FTM (IEEE 802.11mc) · browser dashboard (Web Serial).' },
], { x: M, y: FY, w: CW, h: 0.26, fontSize: 9, color: MUTED, align: 'center', valign: 'middle' });

if (require.main === module) {
  (async () => {
    await pres.writeFile({ fileName: OUT });
    const themeJs = process.env.APPLY_THEME;   // the pptx skill's apply_theme.js, when available
    if (themeJs) await require(themeJs).applyTheme(OUT, THEME);
    await require('./fix_pptx_paragraphs')(OUT);   // drop pptxgenjs' stray mid-paragraph <a:pPr> so bullets render
    console.log('wrote', OUT, '| footer ends at', (FY + 0.26).toFixed(2), 'in of', H, '| bottom margin', (H - FY - 0.26).toFixed(2), 'in');
  })();
}
