#!/usr/bin/env python3
"""Figures for the deck, drawn with large labels so they read on a projector.
Needs simulation/demo_data.json: run `sh ../simulation/build_demo.sh` first (it is not kept in git).
fig_t10.png : the simulator's real T10 run (demo_data.json), LPI built from its four clues.
fig_loc.png : an illustration of how four ranges give a position, and a blocked one is left out."""
import json, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = os.path.dirname(os.path.abspath(__file__))
for f in font_manager.findSystemFonts():
    if 'Carlito' in f:
        font_manager.fontManager.addfont(f)
plt.rcParams['font.family'] = 'Carlito'
S1, S2, S3, S4 = '#2A78D6', '#EB6834', '#1BAF7A', '#EDA100'
NAVY, RUST, MUTED = '#1F3A5F', '#B5541C', '#5B6672'

# ---------------------------------------------------------------- T10
d = json.load(open(os.path.join(HERE, '..', 'simulation', 'demo_data.json')))
sc = [s for s in d['scenarios'] if s['id'] == 'T10'][0]
step = d['step']
comp = np.array(sc['series']['comp'])
t = np.arange(len(comp)) * step
pts = [(1, 40, S1, 'Radar presence'), (2, 15, S2, 'Breathing'), (4, 25, S3, 'CO₂ rise'), (8, 20, S4, 'Knocks')]
fig, ax = plt.subplots(figsize=(7.2, 4.8), dpi=220)
base = np.zeros_like(t)
for bit, p, col, name in pts:
    on = ((comp & bit) > 0).astype(float) * p
    ax.fill_between(t, base, base + on, step='post', color=col, lw=0, alpha=0.9)
    base = base + on
ax.axhline(75, color=RUST, lw=1.6, ls='--')
ax.text(296, 73.3, 'alert at 75', color='white', fontsize=15, fontweight='bold', ha='right', va='top')
first = sc['summary']['firstAlertS']
ax.axvline(first, color=RUST, lw=2)
ax.text(first - 4, 98, f'VICTIM ALERT\nat {first:.0f} s', color=RUST, fontsize=16, fontweight='bold', ha='right', va='top')
ax.axvspan(0, 60, color='#E3E6EA', zorder=0)
ax.text(30, 50, 'hold-off:\nnothing\ncounts', ha='center', va='center', color=MUTED, fontsize=14)
ax.set_xlim(0, 300); ax.set_ylim(0, 100)
ax.set_xticks([0, 60, 120, 180, 240, 300]); ax.set_yticks([0, 25, 50, 75, 100])
ax.tick_params(labelsize=15, colors=MUTED)
ax.set_xlabel('seconds', fontsize=15, color=MUTED); ax.set_ylabel('Life Probability Index', fontsize=15, color=MUTED)
for sp in ['top', 'right']:
    ax.spines[sp].set_visible(False)
handles = [plt.Rectangle((0, 0), 1, 1, color=c) for _, _, c, _ in pts]
ax.legend(handles, [f'{n} +{p}' for _, p, _, n in pts], loc='upper center', bbox_to_anchor=(0.5, -0.2), ncol=4,
          frameon=False, fontsize=14, handlelength=1.1, columnspacing=1.2)
fig.tight_layout()
fig.savefig(os.path.join(HERE, 'assets', 'fig_t10.png'), facecolor='white')
print('T10 first alert', first, 's')

# ---------------------------------------------------------------- localization illustration
A = [('A1', 0, 0), ('A2', 6, 0), ('A3', 6, 5), ('A4', 0, 5)]
tag = np.array([3.8, 2.1])
fig, ax = plt.subplots(figsize=(5.4, 5.3), dpi=220)
ax.add_patch(plt.Rectangle((0, 0), 6, 5, fill=False, ec=NAVY, lw=2))
for name, x, y in A:
    r = float(np.hypot(*(tag - [x, y])))
    blocked = name == 'A3'
    if blocked:
        r += 1.9
    th = np.linspace(0, 2 * np.pi, 400)
    ln, = ax.plot(x + r * np.cos(th), y + r * np.sin(th), color=(RUST if blocked else '#6F8FB8'), lw=(2.2 if blocked else 1.8),
                  ls=(':' if blocked else '--'))
    clip = plt.Rectangle((-0.5, -0.55), 7.0, 6.05, transform=ax.transData)
    ln.set_clip_path(clip)
    ax.add_patch(plt.Rectangle((x - 0.17, y - 0.17), 0.34, 0.34, fc='white', ec=NAVY, lw=2, zorder=5))
    dx = 0.28 if x == 0 else -0.28
    dy = 0.28 if y == 0 else -0.28
    ax.text(x + dx, y + dy, name, fontsize=16, fontweight='bold', color=NAVY, ha='left' if x == 0 else 'right',
            va='bottom' if y == 0 else 'top', zorder=6)
ax.plot(*tag, 'o', ms=13, color=RUST, zorder=7)
ax.text(tag[0] + 0.25, tag[1] - 0.15, 'tag', color=RUST, fontsize=17, fontweight='bold', va='top', zorder=7)
ax.text(-0.4, -1.15, "Illustration. Orange: A3's path is blocked, so its range\nreads too long. The tag leaves it out.",
        color=RUST, fontsize=15, ha='left', va='center')
ax.set_xlim(-0.5, 6.5); ax.set_ylim(-1.7, 5.5); ax.set_aspect('equal'); ax.axis('off')
fig.tight_layout(pad=0.2)
fig.savefig(os.path.join(HERE, 'assets', 'fig_loc.png'), facecolor='white')
print('figures done')

# ---------------------------------------------------------------- crop of the map screenshot for slide 9
from PIL import Image
im = Image.open(os.path.join(HERE, 'assets', 'map_alert.png'))
im.crop((0, 215, im.width, im.height)).save(os.path.join(HERE, 'assets', 'map_alert_crop.png'), optimize=True)
