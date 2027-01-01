"""Typical residuals of the twin (B3-AST): one doublet flight of T2 (seed 14000, PID law, moderate turbulence) flown
without fault and with each silent fault injected at 15 s; windowed normalised residuals of the three channels against
the frozen thresholds. Runs the B3 simulator (four 30 s flights, about one minute).
Output: figures_pil/fig_residuals.pdf (+ .png). Usage: python3 figure_residus.py
"""
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
X1C = os.path.normpath(os.path.join(ICI, '..', '..', 'simulator', 'X1-c'))
sys.path.insert(0, X1C)
os.chdir(X1C)
import chemins  # noqa: E402,F401
import timing  # noqa: E402
import twin as twin_mod  # noqa: E402
import flight  # noqa: E402

timing.apply_hardware('H523')
twin_mod.AIRDATA = 'full'
INST = []


class Capture(twin_mod.Twin):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        INST.append(self)


twin_mod.Twin = Capture
CAS = [('no fault', None, 0.0), ('motor failure', 'MOTOR', 0.0), ('elevon jam', 'ELEVON', 0.0), ('authority loss (30 %)', 'EFFLOSS', 0.3)]
res = []
for nom, f, b in CAS:
    INST.clear()
    r = flight.run(arch='SMART', law='PID', profile='doublet', wind='moderate', seed=14000, duration=30.0, fault=f, block=b,
                   twin=dict(react=False), cf_backup=True, design='V2', w_pitch=1.0)
    h = np.array(INST[-1].hist)
    t, z = h[:, 0], h[:, 1:]
    zw = np.column_stack([np.convolve(z[:, 0], np.ones(80) / 80, 'full')[:len(t)], np.convolve(z[:, 1], np.ones(80) / 80, 'full')[:len(t)],
                          np.convolve(z[:, 2], np.ones(400) / 400, 'full')[:len(t)]])
    zw[:80, :2] = np.nan
    zw[:400, 2] = np.nan
    res.append((nom, t, zw, r.get('twin_alarm', ''), r.get('twin_detect_ms', float('nan'))))
    print(nom, r.get('twin_alarm'), r.get('twin_detect_ms'))

plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 7, 'axes.edgecolor': '#777777', 'axes.linewidth': 0.6,
                     'axes.grid': True, 'grid.color': '#dddddd', 'grid.linewidth': 0.5})
fig, axs = plt.subplots(3, 4, figsize=(7.2, 4.6), sharex=True, sharey='row')
voies = [('roll', 8.0, '#2a78d6'), ('pitch', 8.0, '#1baf7a'), ('longitudinal', 30.0, '#eb6834')]
for j, (nom, t, zw, al, dms) in enumerate(res):
    for i, (v, thr, col) in enumerate(voies):
        a = axs[i, j]
        a.plot(t, zw[:, i], color=col, lw=0.9)
        a.axhline(thr, color='#e34948', ls='--', lw=0.7)
        a.axhline(-thr, color='#e34948', ls='--', lw=0.7)
        if j > 0:
            a.axvline(15.0, color='#555555', ls=':', lw=0.8)
        a.set_yscale('symlog', linthresh=10)
        if j == 0:
            a.set_ylabel(f'{v}\nwindowed z̄')
        if i == 0:
            titre = nom if not al else f'{nom}\n{"actuator" if al == "ACT" else "motor"} alarm at +{dms:.0f} ms'
            a.set_title(titre, fontsize=7)
        if i == 2:
            a.set_xlabel('time (s)')
axs[0, 0].set_xlim(13, 30)
fig.tight_layout()
OUT = os.path.join(ICI, '..')
fig.savefig(os.path.join(OUT, 'fig_residuals.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(OUT, 'fig_residuals.png'), dpi=300, bbox_inches='tight')
print('ok')
