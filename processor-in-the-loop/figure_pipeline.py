"""Figure 2 of B3-AST: detection pipeline of the twin (illustrative curves, not campaign data).
Adapted from fig2() of simulator/X1-c/figures_x1c.py, keeping panels (a)-(c): the effectiveness update and the fallback
rollout of the original figure belong to the follow-up studies.
Output: figures_pil/fig2_twin_pipeline_b3.pdf. Usage: python3 figure_pipeline.py
"""
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
C = {'blue': '#2a78d6', 'orange': '#eb6834', 'grey': '#52514c', 'violet': '#8a5cc2', 'light': '#e4e3dd'}
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 7.5, 'axes.edgecolor': '#777777', 'axes.linewidth': 0.6,
                     'axes.grid': True, 'grid.color': '#dddddd', 'grid.linewidth': 0.5})


def box(ax, x, y, w, h, txt, fc, fs=7):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.03,rounding_size=0.08', fc=fc, ec=C['grey'], lw=0.9))
    ax.text(x + w / 2, y + h / 2, txt, ha='center', va='center', fontsize=fs)


def arrow(ax, a, b):
    ax.annotate('', b, a, arrowprops=dict(arrowstyle='->', lw=0.9, color=C['grey']))


fig = plt.figure(figsize=(7.0, 2.5))
gs = fig.add_gridspec(1, 3, wspace=0.38, left=0.08, right=0.98, top=0.88, bottom=0.18)
t = np.linspace(0, 6, 600)
rng = np.random.default_rng(3)
a = fig.add_subplot(gs[0, 0])
meas = np.sin(1.6 * t) + 0.12 * rng.normal(size=t.size)
pred = np.sin(1.6 * t)
meas[t > 3] = 0.25 * np.sin(1.6 * t[t > 3]) + 0.12 * rng.normal(size=(t > 3).sum())
a.plot(t, meas, color=C['grey'], lw=0.8, label='measured')
a.plot(t, pred, color=C['violet'], lw=1.3, ls='--', label='twin prediction')
a.axvline(3, color='#b3261e', lw=0.8)
a.text(3.1, 1.35, 'fault', color='#b3261e', fontsize=6.5)
a.set_title('(a) predict with the nominal model', fontsize=7.5)
a.set_xlabel('time (s)')
a.set_ylabel('roll accel. (rad/s²)')
a.set_ylim(-1.6, 1.7)
a.legend(frameon=False, fontsize=6, loc='lower left')
b = fig.add_subplot(gs[0, 1])
z = (meas - pred) / 0.05
zm = np.convolve(z, np.ones(20) / 20, 'same')
b.plot(t, z, color=C['light'], lw=0.6)
b.plot(t, zm, color=C['blue'], lw=1.3, label='0.2 s moving mean')
b.axhline(-8, color=C['orange'], ls='--', lw=0.9, label='threshold')
b.axhline(8, color=C['orange'], ls='--', lw=0.9)
k = np.argmax(np.abs(zm) > 8)
b.annotate('alarm', (t[k] + 0.05, 8), (4.3, -4.0), fontsize=6, arrowprops=dict(arrowstyle='->', lw=0.7))
b.set_ylim(-20, 12)
b.set_title('(b) normalise, average, test', fontsize=7.5)
b.set_xlabel('time (s)')
b.set_ylabel('residual z')
b.legend(frameon=False, fontsize=6, loc='lower left')
c = fig.add_subplot(gs[0, 2])
c.set_axis_off()
c.set_xlim(0, 10)
c.set_ylim(0, 10)
c.set_title('(c) classify and alert A6', fontsize=7.5)
rows = [('longitudinal\nresidual', 'MOTOR'), ('roll/pitch,\nelevon frozen', 'ELEVON'), ('roll/pitch,\nelevon moving', 'EFFLOSS')]
for i_, (cond, cls) in enumerate(rows):
    y = 8.4 - i_ * 3.3
    box(c, 0.0, y - 1.3, 5.0, 2.5, cond, C['light'])
    box(c, 6.0, y - 1.3, 4.0, 2.5, cls, '#f3d9cc')
    arrow(c, (5.0, y - 0.05), (6.0, y - 0.05))
os.makedirs(os.path.join(ICI, 'figures_pil'), exist_ok=True)
fig.savefig(os.path.join(ICI, 'figures_pil', 'fig2_twin_pipeline_b3.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(ICI, 'figures_pil', 'fig2_twin_pipeline_b3.png'), dpi=300, bbox_inches='tight')
print('ok')
