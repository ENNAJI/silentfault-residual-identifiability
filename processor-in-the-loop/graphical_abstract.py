"""Graphical abstract of B3-AST: (1) the listen-only twin on the avionics bus, (2) identifiability in simulation,
(3) processor-in-the-loop replay. Numbers: Tables 3-5 of the manuscript (T2, I1) and pil_synthese.json (Table 10).
Output: figures_pil/graphical_abstract.pdf and .png (3000 x 1200 px). Usage: python3 graphical_abstract.py
"""
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(ICI, 'pil_synthese.json')))
C1, C2, C3, RED, INK, MUTED, BG = '#2a78d6', '#eb6834', '#1baf7a', '#e34948', '#222222', '#777777', '#f4f6f9'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10})
fig = plt.figure(figsize=(10, 4), dpi=300, facecolor='white')

# ---------------------------------------------------------------- (1) architecture
ax = fig.add_axes([0.01, 0.04, 0.34, 0.86])
ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.axis('off')
ax.set_title('1. Silent faults keep heartbeats valid', loc='left', fontsize=10.5, fontweight='bold', color=INK)
ax.plot([0.5, 9.5], [5.2, 5.2], color=INK, lw=3)
ax.text(4.7, 5.55, 'CAN-FD bus', ha='center', fontsize=8, color=MUTED)
for i, (lab, x) in enumerate((('A1\nattitude', 1.4), ('A3\nnavigation', 3.6), ('A6\nsupervisor', 5.8))):
    ax.add_patch(FancyBboxPatch((x - 0.9, 6.3), 1.8, 1.7, boxstyle='round,pad=0.05', fc=BG, ec=MUTED))
    ax.text(x, 7.15, lab, ha='center', va='center', fontsize=8)
    ax.plot([x, x], [5.2, 6.3], color=MUTED, lw=1)
    ax.text(x, 8.45, '♥ OK', ha='center', fontsize=8, color=C3)
ax.add_patch(FancyBboxPatch((7.0, 6.3), 2.2, 1.7, boxstyle='round,pad=0.05', fc='#e8f1fc', ec=C1, lw=1.6))
ax.text(8.1, 7.15, 'A7 twin\nlisten-only', ha='center', va='center', fontsize=8, color=C1, fontweight='bold')
ax.add_patch(FancyArrowPatch((8.1, 5.2), (8.1, 6.3), arrowstyle='-|>', mutation_scale=10, color=C1))
ax.add_patch(FancyBboxPatch((0.6, 1.0), 3.8, 3.0, boxstyle='round,pad=0.05', fc='#fdecea', ec=RED))
ax.text(2.5, 2.5, 'motor failure\nelevon jam\nauthority loss', ha='center', va='center', fontsize=8.5, color=RED)
ax.plot([2.5, 2.5], [4.0, 5.2], color=RED, lw=1, ls=':')
ax.text(5.1, 4.5, 'residual: measured − nominal', fontsize=7.5, color=INK)
xs = [5.1 + 0.1 * k for k in range(42)]
ys = [1.4 + (0.25 if k % 3 else -0.2) + (1.9 if k > 24 else 0) for k in range(42)]
ax.plot(xs, ys, color=C1, lw=1.2)
ax.plot([5.1, 9.3], [2.6, 2.6], color=RED, lw=1, ls='--')
ax.text(9.3, 2.75, 'threshold', ha='right', fontsize=7, color=RED)
ax.text(8.6, 4.35 - 0.6, 'alarm', fontsize=8, color=RED, fontweight='bold')

# ---------------------------------------------------------------- (2) identifiability
ax = fig.add_axes([0.42, 0.20, 0.24, 0.62])
cls = ['Elevon\njam', 'Authority\nloss', 'Motor\nfailure']
evt = [60, 60, 60]
w1 = [60, 60, 33]
x = range(3)
ax.bar(x, [100 * e / 60 for e in evt], color='#dfe7f2', width=0.6, label='detected')
ax.bar(x, [100 * w / 60 for w in w1], color=[C1, C1, C2], width=0.6, label='within 1 s')
for i in x:
    ax.text(i, 100 * w1[i] / 60 - 9, f'{w1[i]}/60', ha='center', color='white', fontsize=8, fontweight='bold')
ax.set_xticks(list(x), cls, fontsize=8)
ax.set_ylim(0, 118); ax.set_yticks([0, 50, 100], ['0', '50', '100 %'], fontsize=8)
ax.legend(fontsize=7.5, loc='upper right', frameon=False, ncol=2, bbox_to_anchor=(1.02, 1.13))
for s in ('top', 'right'):
    ax.spines[s].set_visible(False)
fig.text(0.405, 0.905, '2. Fault-dependent identifiability', fontsize=10.5, fontweight='bold', color=INK)
fig.text(0.405, 0.05, 'False alarms in 160 fault-free flights: 0;\n7 / 15 with an independent plant (σ 0.1 / 0.2)',
         fontsize=7.5, color=INK)

# ---------------------------------------------------------------- (3) embedded replay
ax = fig.add_axes([0.74, 0.20, 0.24, 0.62])
B = [('L475\nM4F 80 MHz', 'L475', C3), ('F103\nM3 72 MHz', 'F103', C2), ('WL55\nM4 48 MHz', 'WL55', C2)]
vals = [P[k]['us_max'] / 1000 for _, k, _ in B]
ax.bar(range(3), vals, color=[c for *_, c in B], width=0.6)
ax.axhline(2.5, color=RED, ls='--', lw=1)
ax.text(2.4, 2.56, '2.5 ms control step', ha='right', fontsize=7.5, color=RED)
for i, (_, k, _) in enumerate(B):
    ax.text(i, vals[i] + 0.07, f"{P[k]['us_max']:.0f} µs" if vals[i] < 1 else f"{vals[i]:.2f} ms", ha='center', fontsize=8)
ax.set_xticks(range(3), [b[0] for b in B], fontsize=7.5)
ax.set_ylim(0, 2.9); ax.set_ylabel('Worst twin step (ms)', fontsize=8)
for s in ('top', 'right'):
    ax.spines[s].set_visible(False)
n = sum(P[k]['vols'] for k in P)
fig.text(0.715, 0.905, '3. MIL → SIL → PIL: same alarm', fontsize=10.5, fontweight='bold', color=INK)
fig.text(0.735, 0.05, f'44/44 PC (SIL) and {n}/{n} board (PIL) replays\nraise every alarm at the same step; green: FPU', fontsize=7.5, color=INK)

os.makedirs(os.path.join(ICI, 'figures_pil'), exist_ok=True)
fig.savefig(os.path.join(ICI, 'figures_pil', 'graphical_abstract.pdf'))
fig.savefig(os.path.join(ICI, 'figures_pil', 'graphical_abstract.png'), dpi=300, facecolor='white')
print('ok', n)
