// Builds Victim_Detection_Poster_A3_BW.pptx: the A3 portrait poster (297 x 420 mm) in plain black and
// white, Times New Roman, no text smaller than 13 pt, written to be read by visitors. Photos and logos
// are greyscale. Every element is a native, editable PowerPoint shape, table or text box.
//
// Run:   node build_poster_bw.js       (needs pptxgenjs: npm install pptxgenjs@3.12.0)
// The colour version is build_poster.js.
const path = require('path');
const pptxgen = require('pptxgenjs');

const HERE = __dirname;
const A = (...p) => path.join(HERE, 'assets', ...p);
const OUT = path.join(HERE, 'Victim_Detection_Poster_A3_BW.pptx');

const W = 11.69, H = 16.54;                  // A3 portrait, inches
const M = 0.5, CW = W - 2 * M, GUT = 0.3;
const COL = (CW - GUT) / 2, X1 = M, X2 = M + COL + GUT;
const PAD = 0.2, GAPY = 0.2;
const FONT = 'Times New Roman';
const BLACK = '000000', WHITE = 'FFFFFF', RULE = '000000';
const BODY = 13.5, HEAD = 20;                // body text and section headings (pt); nothing below 13 pt
const THEME = {
  name: 'Black and white poster', headFontFace: FONT, bodyFontFace: FONT,
  colors: { dk1: BLACK, lt1: WHITE, dk2: BLACK, lt2: 'F2F2F2', accent1: '404040', accent2: '595959', accent3: '7F7F7F',
    accent4: 'A6A6A6', accent5: 'BFBFBF', accent6: '262626', hlink: BLACK, folHlink: '404040' },
};

const pres = new pptxgen();
pres.defineLayout({ name: 'A3_PORTRAIT', width: W, height: H });
pres.layout = 'A3_PORTRAIT';
pres.theme = { headFontFace: FONT, bodyFontFace: FONT };
pres.title = 'Victim detection and Wi-Fi FTM localization - A3 poster (black and white)';
pres.author = 'Dept. of EEE, The Oxford College of Engineering';
const s = pres.addSlide();
s.background = { color: WHITE };

let nObj = 0;
const nm = (b) => `${b}_${++nObj}`;
function txt(text, o) {
  s.addText(text, Object.assign({ isTextBox: true, fontFace: FONT, color: BLACK, margin: 0, valign: 'top',
    fontSize: BODY, objectName: nm('text') }, o));
}
function box(x, y, w, h, name) {
  s.addShape(pres.shapes.RECTANGLE, { x, y, w, h, fill: { color: WHITE }, line: { color: RULE, width: 0.75 }, objectName: nm(name || 'box') });
}
function heading(t, x, y, w) {
  txt(t, { x, y, w, h: 0.38, fontSize: HEAD, bold: true, valign: 'middle' });
}
// paragraphs: array of strings or arrays of runs; bullet lists set bullet: true
function para(items, o, bullet = false) {
  const runs = [];
  items.forEach((it, i) => {
    const parts = Array.isArray(it) ? it : [it];
    parts.forEach((p, j) => {
      const t = typeof p === 'string' ? { text: p } : p;
      const opt = Object.assign({}, t.options || {});
      if (j === 0 && bullet) opt.bullet = { indent: 14 };
      if (j === parts.length - 1 && i < items.length - 1) opt.breakLine = true;
      runs.push({ text: t.text, options: opt });
    });
  });
  txt(runs, Object.assign({ paraSpaceAfter: 4, lineSpacingMultiple: 1.0 }, o));
}
function image(file, w0, h0, x, y, w, h, alt) {
  const k = Math.min(w / w0, h / h0), iw = w0 * k, ih = h0 * k;
  s.addImage({ path: file, x: x + (w - iw) / 2, y: y + (h - ih) / 2, w: iw, h: ih, altText: alt, objectName: nm('image') });
}
function photo(file, x, y, w, h, alt) {   // fills the frame (cropped to fit)
  s.addImage({ path: file, x, y, w, h, sizing: { type: 'cover', w, h }, altText: alt, objectName: nm('photo') });
  s.addShape(pres.shapes.RECTANGLE, { x, y, w, h, fill: { color: WHITE, transparency: 100 }, line: { color: RULE, width: 0.5 }, objectName: nm('photo_frame') });
}

// ================================================================ HEADER (no band: logos, title, names)
const LG = 1.2;
image(A('poster', 'bw_logo_college.png'), 258, 289, M, 0.42, LG, LG, 'College logo');
image(A('poster', 'bw_logo_vtu.png'), 194, 200, W - M - LG, 0.42, LG, LG, 'VTU logo');
const TX = M + LG + 0.25, TW = W - 2 * TX;
txt('The Oxford College of Engineering, Bengaluru  ·  Department of EEE  ·  VTU',
  { x: TX, y: 0.32, w: TW, h: 0.28, fontSize: 15, align: 'center' });
txt('Multi-Modal Sensor Fusion and Wi-Fi FTM Based Localization Framework for High-Precision Real-Time Victim Detection in Structural Collapses',
  { x: TX, y: 0.64, w: TW, h: 1.14, fontSize: 24, bold: true, align: 'center', valign: 'middle', lineSpacingMultiple: 0.95,
    objectName: 'poster_title' });
txt('Ananya B. K.   ·   Benny Hinn   ·   L. Jivitesh   ·   Mohammed Zenin P',
  { x: 0.4, y: 1.86, w: W - 0.8, h: 0.3, fontSize: 16, bold: true, align: 'center' });
txt('Guided by Dr. Nisha C. Rani', { x: 0.4, y: 2.16, w: W - 0.8, h: 0.28, fontSize: 15, italic: true, align: 'center' });

// ================================================================ ROW 1: why | idea
const Y1 = 2.6, H1 = 1.78;
box(X1, Y1, COL, H1, 'why');
heading('Why we built this', X1 + PAD, Y1 + 0.12, COL - 2 * PAD);
para(['When a building collapses, people can survive for days in the gaps under the rubble, but the chance of reaching them alive falls sharply after the first 72 hours. Rescuers often search blind, and a single sensor is easily fooled. Even when a sign of life is found, the team still has to work out where it is.'],
  { x: X1 + PAD, y: Y1 + 0.56, w: COL - 2 * PAD, h: H1 - 0.66 });
box(X2, Y1, COL, H1, 'idea');
heading('Our idea', X2 + PAD, Y1 + 0.12, COL - 2 * PAD);
para(['We built a small, low-cost tag that rescuers push into the rubble. It looks for three separate signs of life and raises an alert only when they agree. Four Wi-Fi anchors tell the tag where it is, so the team outside sees who is alive and where, on a live map.'],
  { x: X2 + PAD, y: Y1 + 0.56, w: COL - 2 * PAD, h: H1 - 0.66 });

// ================================================================ ROW 2: how it works (three photos)
const Y2 = Y1 + H1 + GAPY, H2 = 3.3;
box(X1, Y2, CW, H2, 'how');
heading('How it works', X1 + PAD, Y2 + 0.12, CW - 2 * PAD);
{
  const cg = 0.26, py = Y2 + 0.58, aspects = [2.0, 2.0, 1512 / 640];
  const ph = (CW - 2 * PAD - 2 * cg) / aspects.reduce((a, b) => a + b, 0);
  const steps = [
    ['bw_tag.jpg', 'Our prototype victim tag',
      [{ text: '1. Sense. ', options: { bold: true } }, { text: 'The tag goes into a gap in the rubble. A radar, a CO₂ sensor and a motion sensor on an ESP32-S3 check for signs of life ten times a second.' }]],
    ['bw_anchor.jpg', 'One anchor taped to a table leg',
      [{ text: '2. Locate. ', options: { bold: true } }, { text: 'Four small ESP32-C3 anchors sit around the area. The tag times Wi-Fi signals to each one and back (Wi-Fi FTM) and works out where it is.' }]],
    ['bw_dashboard.jpg', 'Our live map during a victim alert',
      [{ text: '3. Alert. ', options: { bold: true } }, { text: 'One anchor plugged into a laptop passes everything to a live map. When a victim is found, it shows the spot and sounds a buzzer.' }]],
  ];
  let x = X1 + PAD;
  steps.forEach(([file, alt, cap], i) => {
    const cw = ph * aspects[i];
    photo(A('poster', file), x, py, cw, ph, alt);
    para([cap], { x, y: py + ph + 0.12, w: cw, h: H2 - (py - Y2) - ph - 0.2 });
    x += cw + cg;
  });
}

// ================================================================ ROW 3: deciding | false alarms
const Y3 = Y2 + H2 + GAPY, H3 = 3.66;
box(X1, Y3, COL, H3, 'decide');
heading('How the tag decides someone is alive', X1 + PAD, Y3 + 0.12, COL - 2 * PAD);
{
  const hdr = (t) => ({ text: t, options: { bold: true } });
  const rows = [
    [hdr('What it notices'), hdr('Sensor'), hdr('Points')],
    ['A person nearby', '24 GHz radar', '40'],
    ['Breathing (experimental)', 'the same radar', '15'],
    ['CO₂ building up from breath', 'CO₂ sensor', '25'],
    ['Knocking or body movement', 'motion sensor', '20'],
  ];
  const tw = COL - 2 * PAD;
  s.addTable(rows.map((r) => r.map((c) => (typeof c === 'string' ? { text: c } : c))), {
    x: X1 + PAD, y: Y3 + 0.58, w: tw, colW: [tw - 1.45 - 0.72, 1.45, 0.72], fontFace: FONT, fontSize: BODY, color: BLACK,
    border: { type: 'solid', pt: 0.75, color: RULE }, fill: { color: WHITE }, margin: 0.05, valign: 'middle',
    rowH: [0.31, 0.31, 0.31, 0.31, 0.31], objectName: 'lpi_table',
  });
  para([
    [{ text: 'The points add up to a Life Probability Index (LPI). When it stays at ' }, { text: '75 or more for 3 seconds', options: { bold: true } },
      { text: ', the tag raises a VICTIM ALERT. No single sensor can get there alone, so one wrong reading never sets it off.' }],
    [{ text: 'Example: person + CO₂ + knocking = 85, so the alert goes off.', options: { italic: true } }],
  ], { x: X1 + PAD, y: Y3 + 2.32, w: COL - 2 * PAD, h: H3 - 2.4 });
}
box(X2, Y3, COL, H3, 'false_alarms');
heading('How we avoid false alarms', X2 + PAD, Y3 + 0.12, COL - 2 * PAD);
para([
  [{ text: 'Rescuers placing the tag: ', options: { bold: true } }, { text: 'it waits 60 seconds after being put down, so the team can step away.' }],
  [{ text: 'People walking past: ', options: { bold: true } }, { text: 'anyone moving through, or seen for under 10 seconds, is ignored.' }],
  [{ text: 'A breath on the sensor: ', options: { bold: true } }, { text: 'a sudden CO₂ jump is a puff and is ignored for 2 minutes.' }],
  [{ text: 'Machines and vibration: ', options: { bold: true } }, { text: 'radar readings do not count while the tag is shaking.' }],
  [{ text: 'Anyone beyond 3 metres: ', options: { bold: true } }, { text: 'ignored, so only the void counts.' }],
], { x: X2 + PAD, y: Y3 + 0.58, w: COL - 2 * PAD, h: H3 - 0.66, paraSpaceAfter: 5 }, true);

// ================================================================ ROW 4: results | limits + next
const Y4 = Y3 + H3 + GAPY, H4 = H - M - Y4 + 0.12;
box(X1, Y4, COL, H4, 'results');
heading('What we found', X1 + PAD, Y4 + 0.12, COL - 2 * PAD);
para([
  [{ text: 'On our hardware (live run)', options: { bold: true } }],
], { x: X1 + PAD, y: Y4 + 0.56, w: COL - 2 * PAD, h: 0.28 });
para([
  'The tag raised 2 victim alerts, both at LPI 85 (person + CO₂ + knocking).',
  'Each alert came 4 seconds after the third sign of life.',
  'All 4 anchors answered and were used for the position, accurate to about ±1.5–2 m before calibration.',
], { x: X1 + PAD, y: Y4 + 0.86, w: COL - 2 * PAD, h: 1.3 }, true);
para([
  [{ text: 'In simulation (same code, realistic sensor data)', options: { bold: true } }],
], { x: X1 + PAD, y: Y4 + 2.2, w: COL - 2 * PAD, h: 0.28 });
para([
  '20 of 20 test scenarios behaved as expected: all 4 victims found, no false alarm in the other 16.',
  '10 of 10 people walking past were ignored; 0 of 12 breath puffs were mistaken for a victim.',
  'Calibrating the anchors cut the position error from 2.23 m to 0.13 m.',
], { x: X1 + PAD, y: Y4 + 2.5, w: COL - 2 * PAD, h: H4 - 2.58 }, true);

box(X2, Y4, COL, H4, 'limits_next');
heading('What it cannot do yet', X2 + PAD, Y4 + 0.12, COL - 2 * PAD);
para([
  'The radar reaches about 3 m and cannot see through thick concrete, so the tag must go into the void.',
  'CO₂ builds up slowly (1–6 minutes) and cannot tell a rescuer\'s breath from a victim\'s.',
  'Breathing detection with a low-cost radar is still experimental.',
], { x: X2 + PAD, y: Y4 + 0.56, w: COL - 2 * PAD, h: 1.62 }, true);
heading('What comes next', X2 + PAD, Y4 + 2.2, COL - 2 * PAD);
para([
  'Calibrated anchors, then UWB for about 10 cm accuracy.',
  'A microphone to hear calls for help.',
  'A long-range LoRa link, and field trials in a mock collapse.',
], { x: X2 + PAD, y: Y4 + 2.62, w: COL - 2 * PAD, h: H4 - 2.7 }, true);

if (require.main === module) {
  (async () => {
    await pres.writeFile({ fileName: OUT });
    const themeJs = process.env.APPLY_THEME;   // the pptx skill's apply_theme.js, when available
    if (themeJs) await require(themeJs).applyTheme(OUT, THEME);
    await require('./fix_pptx_paragraphs')(OUT);   // drop pptxgenjs' stray mid-paragraph <a:pPr> so bullets render
    console.log('wrote', OUT, '| last box ends at', (Y4 + H4).toFixed(2), 'in of', H);
  })();
}
