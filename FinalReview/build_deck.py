#!/usr/bin/env python3
"""Builds Final_Internal_Review.pptx (12 slides, speaker notes on each).

Run:  python3 build_deck.py        (needs python-pptx and Pillow)
Images come from ./assets. Anything that needs the team's own measurements is a
yellow "FILL IN" box: no number in the deck is invented.
"""
import os
from lxml import etree
from PIL import Image
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.dml import MSO_LINE
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

HERE = os.path.dirname(os.path.abspath(__file__))
ASSETS = os.path.join(HERE, 'assets')
OUT = os.path.join(HERE, 'Final_Internal_Review.pptx')
TOTAL = 12

FONT = 'Calibri'
NAVY, BLUE, LIGHT, PALE = '1F3A5F', '2A78D6', 'DCE6F2', 'F2F5F9'
INK, MUTED, RUST, GOOD = '1B2430', '5B6672', 'B5541C', '2E7D32'
S1, S2, S3, S4 = '2A78D6', 'EB6834', '1BAF7A', 'EDA100'      # radar, breathing, CO2, IMU (as in the simulator and the map)
AMBER_FILL, AMBER_LINE, AMBER_INK = 'FFF2B3', 'B58900', '5C4A00'
WHITE = 'FFFFFF'


def rgb(h):
    return RGBColor.from_string(h)


prs = Presentation()
prs.slide_width = Inches(13.333)
prs.slide_height = Inches(7.5)
BLANK = prs.slide_layouts[6]


# ------------------------------------------------------------------ helpers
def tbox(sl, x, y, w, h, paras, size=18, color=INK, bold=False, align='l', anchor='t', line=None, after=0):
    tb = sl.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = Inches(0.05)
    tf.margin_top = tf.margin_bottom = Inches(0.03)
    tf.vertical_anchor = {'t': MSO_ANCHOR.TOP, 'm': MSO_ANCHOR.MIDDLE, 'b': MSO_ANCHOR.BOTTOM}[anchor]
    for i, p in enumerate(paras):
        para = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        for r in (p if isinstance(p, list) else [p]):
            text, o = (r, {}) if isinstance(r, str) else r
            run = para.add_run()
            run.text = text
            f = run.font
            f.name = FONT
            f.size = Pt(o.get('size', size))
            f.bold = o.get('bold', bold)
            f.italic = o.get('italic', False)
            f.color.rgb = rgb(o.get('color', color))
        para.alignment = {'l': PP_ALIGN.LEFT, 'c': PP_ALIGN.CENTER, 'r': PP_ALIGN.RIGHT}[align]
        if line:
            para.line_spacing = line
        para.space_after = Pt(after)
    return tb


def box(sl, x, y, w, h, fill=None, line=None, lw=1.0, shape=MSO_SHAPE.ROUNDED_RECTANGLE, radius=0.08, dash=False, rot=0):
    s = sl.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        s.adjustments[0] = radius
    if fill:
        s.fill.solid()
        s.fill.fore_color.rgb = rgb(fill)
    else:
        s.fill.background()
    if line:
        s.line.color.rgb = rgb(line)
        s.line.width = Pt(lw)
        if dash:
            s.line.dash_style = MSO_LINE.DASH
    else:
        s.line.fill.background()
    s.shadow.inherit = False
    st = s._element.find(qn('p:style'))          # drops the theme's shadow / outline defaults
    if st is not None:
        s._element.remove(st)
    s.rotation = rot
    return s


def arrow(sl, x1, y1, x2, y2, color=NAVY, w=2.25, dash=False, head=True):
    c = sl.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1), Inches(x2), Inches(y2))
    c.line.color.rgb = rgb(color)
    c.line.width = Pt(w)
    if dash:
        c.line.dash_style = MSO_LINE.DASH
    if head:
        ln = c.line._get_or_add_ln()
        tail = etree.SubElement(ln, qn('a:tailEnd'))
        tail.set('type', 'triangle')
    return c


def pic(sl, name, x, y, w, h, align='c'):
    """Place an image inside the box (x, y, w, h), keeping its aspect ratio."""
    path = os.path.join(ASSETS, name)
    iw, ih = Image.open(path).size
    k = min(w / iw, h / ih)
    pw, ph = iw * k, ih * k
    px = x + (w - pw) / 2 if align == 'c' else x
    py = y + (h - ph) / 2 if align == 'c' else y
    p = sl.shapes.add_picture(path, Inches(px), Inches(py), Inches(pw), Inches(ph))
    return p, (px, py, pw, ph)


def placeholder(sl, x, y, w, h, heading, lines, size=16):
    box(sl, x, y, w, h, fill=AMBER_FILL, line=AMBER_LINE, lw=1.75, dash=True, radius=0.05)
    paras = [[(heading, {'bold': True, 'size': 13, 'color': AMBER_INK})]]
    paras += [[(ln, {'size': size, 'color': AMBER_INK})] for ln in lines]
    tbox(sl, x + 0.15, y + 0.1, w - 0.3, h - 0.2, paras, color=AMBER_INK, anchor='m', after=4)


def new_slide(n, title=None, notes=''):
    sl = prs.slides.add_slide(BLANK)
    if title:
        tbox(sl, 0.6, 0.32, 12.13, 0.85, [title], size=32, color=NAVY, bold=True, anchor='m')
        box(sl, 0.6, 1.2, 12.13, 0.03, fill=LIGHT, shape=MSO_SHAPE.RECTANGLE)
    tbox(sl, 0.6, 7.05, 6.0, 0.3, ['DEPT. OF EEE  |  TOCE    ·    Final Internal Review'], size=11, color=MUTED)
    tbox(sl, 11.2, 7.05, 1.53, 0.3, [f'{n} / {TOTAL}'], size=11, color=MUTED, align='r')
    sl.notes_slide.notes_text_frame.text = notes.strip()
    return sl


def badge(sl, x, y, d, fill, text, size=20):
    box(sl, x, y, d, d, fill=fill, shape=MSO_SHAPE.OVAL)
    tbox(sl, x, y, d, d, [text], size=size, color=WHITE, bold=True, align='c', anchor='m')


# ================================================================== 1. title
sl = new_slide(1, notes="""
Respected madam and panel members, thank you for having us. We are Ananya, Benny, Jivitesh and Zenin, and this is the final internal review of our project, guided by Dr. Nisha C. Rani.

In the next ten minutes we will show you a small device that can tell whether a person is alive under collapsed rubble, and tell the rescuers where to look.

At Phase 2 we had two sensors working on a breadboard. Today you will see the complete system working together.
""")
pic(sl, 'logo_vtu.png', 0.7, 0.45, 1.3, 1.3)
pic(sl, 'logo_college.png', 11.33, 0.45, 1.3, 1.3)
tbox(sl, 2.2, 0.45, 8.93, 1.4, [
    [('VISVESVARAYA TECHNOLOGICAL UNIVERSITY', {'bold': True, 'size': 22})],
    [('THE OXFORD COLLEGE OF ENGINEERING', {'bold': True, 'size': 26})],
    [('Department of Electrical and Electronics Engineering', {'size': 18, 'color': MUTED})],
], align='c', anchor='m', color=NAVY, after=2)
tbox(sl, 1.0, 2.2, 11.33, 1.9, [
    'Multi-Modal Sensor Fusion and Ultra Wide Band (UWB) Based Localization Framework for High-Precision '
    'Real-Time Victim Detection in Structural Collapses'], size=32, color=NAVY, bold=True, align='c', anchor='m')
box(sl, 4.67, 4.3, 4.0, 0.6, fill=NAVY, radius=0.5)
tbox(sl, 4.67, 4.3, 4.0, 0.6, ['FINAL INTERNAL REVIEW'], size=20, color=WHITE, bold=True, align='c', anchor='m')
tbox(sl, 1.2, 5.25, 6.2, 1.6, [
    [('Submitted by', {'bold': True, 'color': MUTED, 'size': 14})],
    'Ananya B. K.  (1OX23EE002)', 'Benny Hinn  (1OX23EE005)', 'L. Jivitesh  (1OX23EE024)',
    'Mohammed Zenin P  (1OX22EE017)'], size=18, color=INK)
tbox(sl, 8.0, 5.25, 4.2, 1.6, [
    [('Under the guidance of', {'bold': True, 'color': MUTED, 'size': 14})],
    [('Dr. Nisha C. Rani', {'bold': True})], 'Associate Professor', 'Department of EEE'], size=18, color=INK)

# ================================================================== 2. story
sl = new_slide(2, 'Somewhere under the rubble, someone is waiting', notes="""
Picture a building that has just come down. The first one to three days decide who lives and who does not.

Rescuers have trained dogs, thermal cameras and listening devices. But rubble hides everything, machines drown out the sounds, and GPS does not work inside a collapsed building.

And the person may be unconscious. They cannot shout, they cannot knock.

So the rescuers' real question is simple: is someone alive in there, and where exactly?

Our project answers those two questions.
""")
tbox(sl, 0.6, 1.55, 6.7, 3.6, [
    [('A building has collapsed. ', {'bold': True, 'color': NAVY}), 'The first 24 to 72 hours decide who survives.'],
    [('Dogs, cameras and microphones ', {'bold': True, 'color': NAVY}),
     'struggle: rubble blocks the view, machines drown out sound, and GPS does not work inside.'],
    [('The person may be unconscious, ', {'bold': True, 'color': NAVY}), 'and unable to call for help.'],
], size=22, after=14, line=1.05)
box(sl, 0.6, 5.2, 6.7, 1.45, fill=PALE, line=LIGHT, radius=0.1)
tbox(sl, 0.8, 5.2, 6.3, 1.45, [
    [('Is someone alive in there?', {'bold': True})], [('And exactly where?', {'bold': True})]],
    size=30, color=NAVY, anchor='m')
# rubble illustration
box(sl, 7.7, 1.55, 5.03, 5.1, fill=PALE, line=LIGHT, radius=0.04)
for (x, y, w, h, rot, c) in [(8.0, 2.05, 3.4, 0.5, -7, 'B8BEC6'), (9.4, 2.85, 3.0, 0.5, 11, '9AA3AD'),
                             (7.95, 3.75, 2.9, 0.5, 6, 'A9B1BA'), (10.0, 4.3, 2.5, 0.5, -9, '8C96A1'),
                             (11.95, 2.2, 0.45, 3.5, 4, '7F8995'), (8.4, 4.85, 2.2, 0.45, -4, 'A0A8B1')]:
    box(sl, x, y, w, h, fill=c, shape=MSO_SHAPE.RECTANGLE, rot=rot)
box(sl, 7.7, 5.85, 5.03, 0.8, fill='6F7A86', shape=MSO_SHAPE.RECTANGLE)
for r, op in [(1.3, LIGHT), (0.95, 'B9CDE8')]:
    box(sl, 9.5 - r / 2, 4.55 - r / 2 + 0.3, r, r, fill=None, line=S1, lw=1.5, shape=MSO_SHAPE.OVAL, dash=True)
badge(sl, 9.28, 4.33 + 0.3, 0.45, S1, '?', 20)

# ================================================================== 3. one picture
sl = new_slide(3, 'Our answer in one picture', notes="""
Here is our answer in one picture.

A small tag is pushed into a gap in the rubble. It carries three kinds of sensor that look for signs of life, and it combines them into one score, which we call the Life Probability Index.

Around the area we place four small anchor boards. The tag measures how far it is from each of them and works out where it is.

Everything appears on a laptop map for the rescue team, through whichever anchor is plugged into the laptop.

So the system has two jobs. Detect: is someone alive? Locate: where?
""")
AX0, AY0, AW, AH = 1.0, 1.9, 6.2, 4.1
box(sl, AX0, AY0, AW, AH, fill=None, line=NAVY, lw=2, radius=0.02)                 # the search area
tbox(sl, AX0 + AW / 2 - 1.2, AY0 + 0.05, 2.4, 0.35, ['Search area'], size=13, color=MUTED, align='c')
box(sl, 3.05, 3.15, 2.3, 1.9, fill='D5DAE0', radius=0.12)                          # rubble
tbox(sl, 3.05, 4.72, 2.3, 0.3, ['rubble'], size=12, color=MUTED, align='c')
corners = [('A4', AX0, AY0), ('A3', AX0 + AW, AY0), ('A1', AX0, AY0 + AH), ('A2', AX0 + AW, AY0 + AH)]
tag_c = (4.2, 4.05)
for name, cx, cy in corners:
    arrow(sl, tag_c[0], tag_c[1], cx, cy, color='9AA7B6', w=1.5, dash=True, head=False)
for name, cx, cy in corners:
    box(sl, cx - 0.2, cy - 0.2, 0.4, 0.4, fill=WHITE, line=NAVY, lw=2.25, shape=MSO_SHAPE.RECTANGLE)
    left = cx == AX0
    tbox(sl, cx + 0.3 if left else cx - 1.05, cy + 0.12 if cy == AY0 else cy - 0.47, 0.75, 0.35, [name], size=14,
         color=NAVY, bold=True, align='l' if left else 'r')
box(sl, tag_c[0] - 0.62, tag_c[1] - 0.62, 1.24, 1.24, fill=None, line=S1, lw=2, shape=MSO_SHAPE.OVAL, dash=True)
box(sl, tag_c[0] - 0.2, tag_c[1] - 0.2, 0.4, 0.4, fill=RUST, shape=MSO_SHAPE.OVAL)
tbox(sl, tag_c[0] + 0.25, tag_c[1] - 0.15, 0.8, 0.3, ['tag'], size=14, color=RUST, bold=True)
tbox(sl, AX0, AY0 + AH + 0.15, AW, 0.3, ['4 anchors measure their distance to the tag over Wi-Fi'], size=13, color=MUTED,
     align='c')
for (yy, big, small, c) in [(1.9, 'DETECT', 'Is someone alive? Radar, CO₂ and motion give one score.', S3),
                            (3.25, 'LOCATE', 'Where is the tag? Four anchors give its x, y position.', S1)]:
    box(sl, 8.4, yy, 4.33, 1.2, fill=PALE, line=LIGHT, radius=0.08)
    tbox(sl, 8.55, yy + 0.05, 1.7, 1.1, [big], size=22, color=c, bold=True, anchor='m')
    tbox(sl, 10.1, yy + 0.05, 2.55, 1.1, [small], size=15, color=INK, anchor='m')
box(sl, 8.4, 4.85, 4.33, 1.65, fill=NAVY, radius=0.06)
tbox(sl, 8.6, 4.9, 3.95, 1.55, [
    [('Laptop: live map', {'bold': True, 'size': 17})],
    [('TAG-01   LPI 85', {'size': 16})],
    [('VICTIM ALERT', {'bold': True, 'size': 18, 'color': 'FFB38A'})],
    [('x 3.8 m,  y 2.1 m', {'size': 16})]], color=WHITE, anchor='m', after=1)
arrow(sl, AX0 + AW + 0.25, AY0 + AH, 8.4, 5.9, color=NAVY, w=2.5)
tbox(sl, AX0 + AW + 0.2, 5.45, 1.0, 0.3, ['USB'], size=13, color=NAVY, bold=True, align='c')

# ================================================================== 4. plan vs delivered
sl = new_slide(4, 'Plan vs. delivered: what changed, and why', notes="""
An honest slide first, because you saw our Phase 2 plan. Four things changed.

One. Instead of the UWB module we use Wi-Fi time-of-flight, called FTM, with four low-cost ESP32-C3 boards. Same principle: measure time, get distance. The tag needs no extra module, since the ESP32-S3 already has Wi-Fi. The trade-off is precision: UWB can reach centimetres, Wi-Fi is typically half a metre to a metre.

Two. The radar gives no heart rate, so those fifteen points now come from breathing.

Three. LoRa and the cloud dashboard are not built yet. Today the tag talks to a laptop through the nearest anchor.

Four. The battery lasts about seven to eight hours, not forty-eight. Power saving is future work.
""")
rows = [
    ('Planned in Phase 2', 'What we built', 'Why', 'Status'),
    ('UWB localization\n(DWM1000)', 'Wi-Fi FTM with 4 × ESP32-C3 anchors',
     'Same time-of-flight idea; the tag needs no extra module. Trade-off: less precise than UWB', 'Built'),
    ('Heart-rate clue (+15)', 'Breathing rhythm from the radar (+15)',
     'The LD2410C gives no heart rate. Breathing is experimental', 'Built'),
    ('LoRa uplink + cloud\n(MQTT) dashboard', 'ESP-NOW to the nearest anchor, laptop map over USB',
     'Works with no internet or gateway on site', 'Next'),
    ('48-hour battery', 'About 7–8 hours on one 18650 cell', 'Sleep modes and power saving not done yet', 'Next'),
    ('Fusion score (MATLAB)', 'LPI running on the tag; 20 simulated scenarios', 'Moved from simulation to real code', 'Built'),
]
cw = [2.7, 3.6, 4.6, 1.23]
tbl = sl.shapes.add_table(len(rows), 4, Inches(0.6), Inches(1.5), Inches(sum(cw)), Inches(5.1)).table
for i, w in enumerate(cw):
    tbl.columns[i].width = Inches(w)
for r, row in enumerate(rows):
    tbl.rows[r].height = Inches(0.55 if r == 0 else 0.9)
    for c, text in enumerate(row):
        cell = tbl.cell(r, c)
        cell.fill.solid()
        cell.fill.fore_color.rgb = rgb(NAVY if r == 0 else (PALE if r % 2 else WHITE))
        cell.vertical_anchor = MSO_ANCHOR.MIDDLE
        cell.margin_left = cell.margin_right = Inches(0.1)
        tf = cell.text_frame
        tf.word_wrap = True
        tf.paragraphs[0].text = ''
        run = tf.paragraphs[0].add_run()
        run.text = text
        f = run.font
        f.name = FONT
        f.size = Pt(17 if r == 0 else 16)
        f.bold = (r == 0) or c == 3 or c == 0
        f.color.rgb = rgb(WHITE if r == 0 else (INK if c < 3 else (GOOD if text == 'Built' else RUST)))

# ================================================================== 5. the tag
sl = new_slide(5, 'The tag: three sensors, four clues', notes="""
Here are the three sensors and the four clues they give.

The radar says someone is there, even if they are not moving, within three metres. That is forty points.

The same radar looks for the slow rhythm of breathing in its signal. Fifteen points. We call this experimental: the radar is a presence sensor, not a medical device.

The CO2 sensor notices when a person's breath is filling a closed space. Twenty-five points.

And the motion sensor feels knocking or slow body movement. Twenty points.

The photo is from Phase 2, when the radar was first tested on the ESP32-S3. The yellow box is where the photo of the finished tag goes.
""")
cards = [(S1, '+40', 'Radar presence', 'Someone is there: a stable target within 3 m for 10 s, even if they do not move.'),
         (S2, '+15', 'Breathing rhythm', 'A slow 8–40 per minute pulse in the radar signal. Experimental.'),
         (S3, '+25', 'CO₂ rising', 'Breath fills a closed space: at least 15 ppm per minute, for 60 s.'),
         (S4, '+20', 'Knocks or movement', 'A trapped person tapping, or slowly moving: the motion sensor feels it.')]
for i, (c, pts, head, desc) in enumerate(cards):
    y = 1.5 + i * 1.3
    box(sl, 0.6, y, 7.3, 1.15, fill=PALE, line=LIGHT, radius=0.1)
    badge(sl, 0.8, y + 0.17, 0.82, c, pts, 20)
    tbox(sl, 1.8, y + 0.04, 6.0, 1.07, [[(head, {'bold': True, 'size': 20, 'color': NAVY})], [(desc, {'size': 16})]],
         anchor='m', after=1)
pic(sl, 'radar_photo.jpg', 8.3, 1.5, 4.43, 2.85)
tbox(sl, 8.3, 4.35, 4.43, 0.3, ['Phase 2: radar and ESP32-S3 on the bench'], size=13, color=MUTED, align='c')
placeholder(sl, 8.3, 4.85, 4.43, 1.75, 'INSERT PHOTO', ['The finished tag: ESP32-S3 with radar, CO₂ and motion sensor on one board'], size=15)

# ================================================================== 6. LPI
sl = new_slide(6, 'One score, four clues: the Life Probability Index', notes="""
The four clues add up to a score out of one hundred.

The tag raises a victim alert when the score stays at seventy-five or more for three seconds. Once raised, the alert is held while the score stays above sixty, so it does not flicker.

Notice that no single sensor can reach seventy-five on its own.

Radar presence, breathing and CO2 give eighty. That is an unconscious victim, so: alert.
Radar, CO2 and tapping give eighty-five. Alert.
But radar and breathing alone give only fifty-five. That could be a rescuer standing still, so: no alert.

That one rule, two independent sensors must agree, is our main defence against false alarms.
""")
X0, K = 0.6, 0.1213
segs = [(S1, 40, 'Radar presence 40'), (S2, 15, 'Breathing 15'), (S3, 25, 'CO₂ rise 25'), (S4, 20, 'Motion 20')]
x = X0
for c, v, label in segs:
    box(sl, x, 2.1, v * K, 0.85, fill=c, shape=MSO_SHAPE.RECTANGLE)
    tbox(sl, x, 2.1, v * K, 0.85, [label], size=17, color=WHITE, bold=True, align='c', anchor='m')
    x += v * K
for val, label, col in [(60, 'alert is held down to 60', MUTED), (75, 'ALERT at 75', RUST)]:
    xx = X0 + val * K
    box(sl, xx - 0.015, 1.85, 0.03, 1.3, fill=INK, shape=MSO_SHAPE.RECTANGLE)
    tbox(sl, xx - 2.7 if val == 60 else xx + 0.1, 1.4, 2.6 if val == 60 else 2.5, 0.4, [label], size=15, color=col,
         bold=(val == 75), align='r' if val == 60 else 'l')
tbox(sl, 0.6, 3.25, 12.13, 0.5, [[('The alert needs 75 or more for 3 seconds. ', {'bold': True, 'color': NAVY}),
                                  'No single sensor can get there alone.']], size=21)
KM = 0.07
rows6 = [('Radar + breathing + CO₂', 'an unconscious, motionless victim', [(S1, 40), (S2, 15), (S3, 25)], 80, True),
         ('Radar + CO₂ + knocking', 'a victim who taps', [(S1, 40), (S3, 25), (S4, 20)], 85, True),
         ('Radar + breathing only', 'could be a rescuer standing still', [(S1, 40), (S2, 15)], 55, False)]
for i, (head, sub, parts, total, alert) in enumerate(rows6):
    y = 4.05 + i * 0.95
    tbox(sl, 0.6, y - 0.05, 3.85, 0.85, [[(head, {'bold': True, 'size': 19})], [(sub, {'size': 14, 'color': MUTED})]],
         anchor='m')
    box(sl, 4.6, y + 0.05, 100 * KM, 0.6, fill=PALE, shape=MSO_SHAPE.RECTANGLE)
    xx = 4.6
    for c, v in parts:
        box(sl, xx, y + 0.05, v * KM, 0.6, fill=c, shape=MSO_SHAPE.RECTANGLE)
        xx += v * KM
    box(sl, 4.6 + 75 * KM - 0.01, y - 0.02, 0.02, 0.74, fill=RUST, shape=MSO_SHAPE.RECTANGLE)
    tbox(sl, 11.7, y - 0.05, 1.03, 0.85, [[(f'{total}', {'bold': True, 'size': 26, 'color': NAVY})],
                                          [('ALERT' if alert else 'no alert', {'bold': True, 'size': 15,
                                                                               'color': RUST if alert else GOOD})]],
         align='c', anchor='m')

# ================================================================== 7. false alarms
sl = new_slide(7, 'Rescuers, passers-by and machines must not trigger it', notes="""
A rescue tag that cries wolf is useless, so we worked hard on what should NOT trigger it.

Rescuers placing the tag: it feels the handling and waits sixty seconds after it settles. Someone walking past: the radar needs a target to stay in one place for ten seconds. A breath on the CO2 sensor: a sudden jump is recognised as a puff and ignored. Machinery: when the tag shakes, it ignores the radar and pauses knock detection.

We tested these in a simulator that runs the tag's own code against twenty scenarios. All twenty behave as expected.

The chart is a real victim run. Radar and breathing give fifty-five. The first knocks lift it to seventy-five, and three seconds later the alert is raised, at one hundred and fourteen seconds.
""")
cases = [('Rescuers placing the tag', 'The tag feels the handling and waits 60 s after it settles, so they can step away.'),
         ('Someone walking past', 'A target must stay in one place for 10 s. Walkers are rejected.'),
         ('A breath on the CO₂ sensor', 'A sudden jump is a puff: ignored for 2 minutes.'),
         ('A machine or vibrating phone', 'Knocks are paused and the radar is ignored while the tag shakes.')]
for i, (h, d) in enumerate(cases):
    y = 1.5 + i * 1.18
    tbox(sl, 0.6, y, 5.6, 1.1, [[(h, {'bold': True, 'size': 20, 'color': NAVY})], [(d, {'size': 17})]], anchor='m', after=2)
    if i:
        box(sl, 0.6, y - 0.04, 5.6, 0.015, fill=LIGHT, shape=MSO_SHAPE.RECTANGLE)
box(sl, 0.6, 6.3, 5.6, 0.55, fill='E6F4EA', radius=0.5)
tbox(sl, 0.6, 6.3, 5.6, 0.55, ['20 of 20 simulated scenarios behave as expected'], size=17, color=GOOD, bold=True,
     align='c', anchor='m')
p, (px, py, pw, ph) = pic(sl, 'fig_t10.png', 6.5, 1.5, 6.23, 4.2)
tbox(sl, 6.5, py + ph + 0.05, 6.23, 0.75,
     ['Simulator, real victim (test T10): radar and breathing give 55; the first knocks lift it to 75; '
      'the alert follows 3 s later.'], size=14, color=MUTED, align='c')

# ================================================================== 8. localization
sl = new_slide(8, 'Where is it? Four anchors, four distances', notes="""
Now the second question: where?

The tag sends Wi-Fi messages to each anchor and times the round trip. Time multiplied by the speed of light gives distance.

Four distances draw four circles, and the tag is where they meet.

Rubble is a problem, because a blocked path makes a distance read too long. With four anchors, the tag tries leaving each one out, and drops the one that does not fit.

In simulation, the average error with four anchors in a six-by-six metre room was twenty-eight centimetres, and a blocked anchor was spotted ninety-four times out of a hundred. These are simulation numbers; the hardware results are on the verification slide.

Finally, the radar tells us the person is within a certain distance of the tag. That is the dashed blue ring on the map.
""")
pic(sl, 'fig_loc.png', 0.6, 1.45, 4.9, 4.65)
steps = [('Time the Wi-Fi messages', 'The tag times a round trip to each anchor. Time × speed of light = distance.'),
         ('Where the circles cross', 'Four distances draw four circles. The tag is where they meet: its x, y.'),
         ('Spot the blocked one', 'Rubble makes a path read too long. The tag leaves out the anchor that does not fit.'),
         ('Add the radar', 'The person is within the radar’s distance of the tag: a ring on the live map.')]
for i, (h, d) in enumerate(steps):
    y = 1.5 + i * 1.12
    badge(sl, 5.85, y + 0.12, 0.7, NAVY, str(i + 1), 20)
    tbox(sl, 6.75, y, 5.98, 1.05, [[(h, {'bold': True, 'size': 20, 'color': NAVY})], [(d, {'size': 17})]], anchor='m',
         after=1)
box(sl, 0.6, 6.2, 12.13, 0.65, fill=PALE, line=LIGHT, radius=0.2)
tbox(sl, 0.6, 6.2, 12.13, 0.65, [[('Simulation: ', {'bold': True, 'color': NAVY}),
                                  'average error 0.28 m (4 anchors, 6 × 6 m room)   ·   blocked anchor spotted in 94 % of cases']],
     size=18, align='c', anchor='m')

# ================================================================== 9. live demo
sl = new_slide(9, 'Live demo: the tag, the anchors and the map', notes="""
Now the live demo. Keep it to about a minute and say plainly what is live.

BEFORE THE REVIEW (do this in advance)
1. Place the four anchors at the corners you measured and power them. Each LED blinks briefly every 2 seconds. Plug one anchor into the laptop.
2. Close the Arduino Serial Monitor. Open BaseStation/VictimMap.html in Chrome, press Connect anchor, pick the anchor's port.
3. Set the scene a few minutes early, because CO2 takes one to six minutes: a volunteer lies still 1 to 2 metres from the tag, in a box or under a covered table. Power the tag, let it settle, and wait for its 60-second hold-off to pass. Then the map should already be showing the alert when you start.

WHAT TO SAY AND SHOW
- "This is the tag. These four boards are the anchors." Point to the map: the tag's position and its plus-or-minus circle appear.
- "Here is the score building up: radar presence, then CO2, then knocks." Knock three to five times near the tag and let the panel watch the motion clue appear.
- "The dashed ring means: the person is within this distance of the tag."

IF SOMETHING GOES WRONG (Wi-Fi, USB, no signal)
Press the Play demo button on the map. It shows the same screen with simulated data. Tell the panel clearly that it is the simulation, and continue with slide 10.
""")
p, (px, py, pw, ph) = pic(sl, 'map_alert_crop.png', 0.6, 1.5, 8.3, 5.0, align='l')
tbox(sl, 0.6, py + ph + 0.06, 8.3, 0.3, ['Screenshot of the map in demo mode; the live run replaces it'], size=13,
     color=MUTED, align='c')
tbox(sl, 9.2, 1.5, 3.53, 0.4, ['What to watch'], size=20, color=NAVY, bold=True)
for i, (h, d, c) in enumerate([('Position', 'The tag appears with its ± circle.', NAVY),
                               ('Score', 'The LPI climbs as each sensor agrees.', S3),
                               ('Alert', 'VICTIM ALERT, and the ring: the person is within d metres.', RUST)]):
    y = 2.1 + i * 1.5
    box(sl, 9.2, y, 3.53, 1.35, fill=PALE, line=LIGHT, radius=0.1)
    tbox(sl, 9.35, y + 0.05, 3.25, 1.25, [[(h, {'bold': True, 'size': 20, 'color': c})], [(d, {'size': 16})]],
         anchor='m', after=2)

# ================================================================== 10. verified
sl = new_slide(10, 'What we have verified so far', notes="""
PRESENTER: fill in the yellow box with your own measured results before the review. If you do not have them, delete the box. Never leave a blank and never guess a number.

What have we verified?

In simulation, the code that runs on the tag passes ninety-six motion-sensor tests, sixty-two radar, CO2 and fusion tests, and thirty-one localization tests. All twenty scenarios behave as expected.

On hardware, from Phase 2: the radar sees a still person at seventy-three centimetres. The CO2 sensor reads about minus thirty ppm per minute in ambient air and plus seventy-four with exhaled breath, which is how it recognises someone breathing.

The yellow box holds the full-system results from our own runs: how long the alert took, and how far the position was from the tape-measured spot.
""")
tbox(sl, 0.6, 1.45, 6.0, 0.4, ['In simulation: the tag’s own code'], size=20, color=NAVY, bold=True)
tiles = [('96 / 96', 'motion-sensor (IMU) checks'), ('62 / 62', 'radar, CO₂ and fusion checks'),
         ('31 / 31', 'localization checks'), ('20 / 20', 'scenarios behave as expected')]
for i, (big, small) in enumerate(tiles):
    x = 0.6 + (i % 2) * 3.1
    y = 2.0 + (i // 2) * 1.75
    box(sl, x, y, 2.95, 1.6, fill=PALE, line=LIGHT, radius=0.08)
    tbox(sl, x, y + 0.1, 2.95, 0.8, [big], size=34, color=GOOD, bold=True, align='c', anchor='m')
    tbox(sl, x + 0.1, y + 0.9, 2.75, 0.65, [small], size=15, align='c')
tbox(sl, 0.6, 5.6, 6.05, 0.9, ['All pass. The detection engines are run against simulated sensors; localization '
                               'against noisy ranges, reflections and blocked paths.'], size=15, color=MUTED)
tbox(sl, 7.0, 1.45, 5.73, 0.4, ['On hardware'], size=20, color=NAVY, bold=True)
p1, (x1, y1, w1, h1) = pic(sl, 'serial_radar.jpg', 7.0, 1.95, 2.8, 1.45)
p2, (x2, y2, w2, h2) = pic(sl, 'serial_co2.jpg', 9.93, 1.95, 2.8, 1.45)
tbox(sl, 7.0, 3.42, 2.8, 0.6, ['Phase 2 radar: still person at 73 cm, energy 100'], size=13, color=MUTED, align='c')
tbox(sl, 9.93, 3.42, 2.8, 0.6, ['Phase 2 CO₂: breath +74 ppm/min → accumulation'], size=13, color=MUTED, align='c')
placeholder(sl, 7.0, 4.2, 5.73, 2.2, 'FILL IN FROM YOUR OWN RUNS (delete this box if you have none)',
             ['Victim alert raised after  _____  s', 'Position error  _____  m  (spot x ___ , y ___ )',
              'Test 13: fix in  ____  % of updates; 95 % within  ____  m'], size=17)

# ================================================================== 11. limits
sl = new_slide(11, 'What it can and cannot do: we state our limits', notes="""
We want to be clear about what this device can and cannot do.

It is a void-space sensor, pushed into the gap where a victim may be. It is not a scanner that looks through walls.

The radar works at 24 gigahertz, and concrete absorbs that, so through concrete the radar sees nothing. Knocks, however, travel through concrete very well, so the motion sensor still works. The CO2 sensor needs air to reach it, and Wi-Fi is weakened by rubble.

So the position can be off by metres in rubble. Our Phase 2 target of ten to thirty centimetres is a UWB figure; with Wi-Fi we expect half a metre to a metre in clear view. The position is the tag's: the victim is somewhere inside the radar's ring.

Breathing detection is experimental, and the battery gives about seven to eight hours. We prefer to state these limits ourselves.
""")
box(sl, 0.6, 1.45, 12.13, 0.75, fill=PALE, line=LIGHT, radius=0.15)
tbox(sl, 0.8, 1.45, 11.7, 0.75, ['Built as a void-space sensor node: pushed into the gap where a victim may be, '
                                 'not a scanner that sees through walls.'], size=20, color=NAVY, bold=True, anchor='m')
rows11 = [('Sensor', 'Thin wall, gaps', 'Concrete'),
          ('Radar (24 GHz)', 'Yes', 'No'),
          ('CO₂ sensor', 'Yes, if air reaches it', 'Only through cracks'),
          ('Knock (motion) sensor', 'Yes', 'Yes'),
          ('Wi-Fi ranging', 'Yes', 'Weakened')]
cw11 = [2.6, 2.3, 1.9]
t11 = sl.shapes.add_table(len(rows11), 3, Inches(0.6), Inches(2.5), Inches(sum(cw11)), Inches(3.75)).table
for i, w in enumerate(cw11):
    t11.columns[i].width = Inches(w)
for r, row in enumerate(rows11):
    t11.rows[r].height = Inches(0.75)
    for c, text in enumerate(row):
        cell = t11.cell(r, c)
        cell.fill.solid()
        cell.fill.fore_color.rgb = rgb(NAVY if r == 0 else (PALE if r % 2 else WHITE))
        cell.vertical_anchor = MSO_ANCHOR.MIDDLE
        cell.margin_left = cell.margin_right = Inches(0.1)
        cell.text_frame.word_wrap = True
        run = cell.text_frame.paragraphs[0].add_run()
        run.text = text
        run.font.name = FONT
        run.font.size = Pt(18)
        run.font.bold = (r == 0) or c == 0
        if r == 0:
            run.font.color.rgb = rgb(WHITE)
        elif c == 0:
            run.font.color.rgb = rgb(INK)
        else:
            run.font.color.rgb = rgb(GOOD if text.startswith('Yes') else (RUST if text == 'No' else AMBER_INK))
tbox(sl, 7.9, 2.5, 4.83, 0.4, ['Other limits, stated openly'], size=19, color=NAVY, bold=True)
tbox(sl, 7.9, 2.95, 4.83, 3.7, [
    ['•  Breathing from this radar is experimental.'],
    ['•  Position accuracy: typically 0.5–1 m in clear view, metres through rubble. UWB would be finer '
     '(Phase 2 target: 10–30 cm).'],
    ['•  The position is the tag’s: the person is within the radar ring (up to 3 m).'],
    ['•  Battery: about 7–8 hours.']], size=19, after=10)

# ================================================================== 12. next
sl = new_slide(12, 'What comes next', notes="""
Next steps.

First, finish what we planned: the LoRa link and the cloud dashboard, and power saving to stretch the battery towards forty-eight hours.

Second, test in real rubble, with rescue professionals.

Third, improve the brain. We can learn the score weights from recorded sessions, and keep today's rule-based score as the safety net, so a model error can never silently suppress an alert.

Fourth, a lower-frequency radar to see through more rubble, and a knock sensor that listens through concrete.

And fifth, a smaller board in a compact case, for tighter gaps.

Thank you. We would be glad to take your questions, and we can run any scenario live.
""")
nxt = [('LoRa uplink + cloud dashboard', 'Alerts beyond the laptop: LoRa to a gateway, MQTT, SMS and push.'),
       ('Longer battery', 'Sleep modes and duty cycling, towards the 48-hour target.'),
       ('Field trials', 'Test in real rubble with rescue professionals.'),
       ('A smarter score', 'Learn the LPI weights from recorded sessions; keep the rule-based score as the safety net.'),
       ('See through more rubble', 'A lower-frequency radar, and a knock sensor for concrete.'),
       ('A smaller tag', 'A soldered board in a compact case, for tighter gaps.')]
for i, (h, d) in enumerate(nxt):
    x = 0.6 + (i % 3) * 4.115
    y = 1.5 + (i // 3) * 1.95
    box(sl, x, y, 3.9, 1.8, fill=PALE, line=LIGHT, radius=0.08)
    tbox(sl, x + 0.15, y + 0.08, 3.6, 1.64, [[(h, {'bold': True, 'size': 20, 'color': NAVY})], [(d, {'size': 16})]],
         anchor='m', after=3)
tbox(sl, 0.6, 5.55, 12.13, 0.9, ['Thank you.  Questions?'], size=40, color=NAVY, bold=True, align='c', anchor='m')
tbox(sl, 0.6, 6.45, 12.13, 0.4, ['Ananya B. K.  ·  Benny Hinn  ·  L. Jivitesh  ·  Mohammed Zenin P'], size=15,
     color=MUTED, align='c')

prs.core_properties.title = 'Final Internal Review: Victim Detection in Structural Collapses'
prs.core_properties.author = 'Ananya B. K., Benny Hinn, L. Jivitesh, Mohammed Zenin P'
prs.save(OUT)
print('saved', OUT, len(prs.slides), 'slides')
