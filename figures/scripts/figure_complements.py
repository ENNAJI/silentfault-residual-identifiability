"""Complementary result figures of B3-AST, from the recorded per-flight residuals (no new simulation):
fig_channels.pdf  largest windowed roll/pitch residual versus largest windowed longitudinal residual of every flight
                  (T1 fault-free, T2 faults, D4 combined fault), with the two frozen thresholds (per-channel alarms, B3C3);
fig_sideslip.pdf  distribution of the largest windowed roll residual in the 160 fault-free flights for the three sideslip
                  estimates (kinematic, lateral accelerometer, zero; campaign D5).
Inputs: data repository results (T1, T2) and Campagnes-B1-B3/resultats (B3I4 = D4, B3C1 = D5).
Usage: python3 figure_complements.py
"""
import os

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
DEP = os.path.normpath(os.path.join(ICI, '..', '..', 'results'))
RES = DEP
OUT = os.path.join(ICI, '..')
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 7.5, 'axes.edgecolor': '#777777', 'axes.linewidth': 0.6,
                     'axes.grid': True, 'grid.color': '#dddddd', 'grid.linewidth': 0.5})
t1 = pd.read_csv(os.path.join(DEP, 'T1_false_alarms.csv'))
t2 = pd.read_csv(os.path.join(DEP, 'T2_detection_reaction.csv'))
t2 = t2[t2.twin_zw_fx.notna()]
d4 = pd.read_csv(os.path.join(RES, 'B3I4.csv'))
c1 = pd.read_csv(os.path.join(RES, 'B3C1.csv'))


def att(d):
    return np.maximum(d.twin_zw_roll, d.twin_zw_pitch)


# ---------------------------------------------------------------------------- alarmes par voie
fig, ax = plt.subplots(figsize=(5.2, 3.6))
series = [(t1, 'fault-free (T1, 160)', '#777777', 'o'),
          (t2[t2.fault == 'MOTOR'], 'motor failure (T2, 60)', '#eb6834', 's'),
          (t2[t2.fault == 'ELEVON'], 'elevon jam (T2, 60)', '#2a78d6', '^'),
          (t2[t2.fault == 'EFFLOSS'], 'authority loss (T2, 60)', '#1baf7a', 'v'),
          (d4[d4.tag == 'MOTOR+ELEVON'], 'motor failure + elevon jam (D4, 60)', '#8a5cc2', 'D')]
for d, lab, col, mk in series:
    ax.scatter(att(d), d.twin_zw_fx, s=10, color=col, marker=mk, alpha=0.75, lw=0, label=lab)
ax.axvline(8, color='#e34948', ls='--', lw=0.9)
ax.axhline(30, color='#e34948', ls='--', lw=0.9)
ax.text(8.4, 0.35, 'roll/pitch threshold 8', color='#e34948', fontsize=6.5, rotation=90, va='bottom')
ax.text(0.32, 33, 'longitudinal threshold 30', color='#e34948', fontsize=6.5)
ax.set_xscale('log')
ax.set_yscale('log')
ax.set_xlim(0.3, 600)
ax.set_ylim(0.3, 1000)
ax.set_xlabel('largest windowed roll or pitch residual |z̄| of the flight')
ax.set_ylabel('largest windowed longitudinal residual |z̄|')
ax.legend(fontsize=6.3, loc='upper left', frameon=True, framealpha=0.9)
fig.tight_layout()
fig.savefig(os.path.join(OUT, 'fig_channels.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(OUT, 'fig_channels.png'), dpi=300, bbox_inches='tight')
plt.close(fig)

# ---------------------------------------------------------------------------- dérapage (D5)
fig, ax = plt.subplots(figsize=(5.2, 2.8))
ff = c1[c1.fault.isna()]
cas = [(t1.twin_zw_roll, 'kinematic sideslip (reference, T1)', '#2a78d6'),
       (ff[ff.tag == 'beta_ay'].twin_zw_roll, 'sideslip from the lateral accelerometer (D5)', '#1baf7a'),
       (ff[ff.tag == 'beta_zero'].twin_zw_roll, 'zero sideslip (D5)', '#eb6834')]
for v, lab, col in cas:
    v = np.sort(v.values)
    ax.step(v, 100 * (1 - np.arange(1, len(v) + 1) / len(v)), where='post', color=col, lw=1.5,
            label=f'{lab}: {int((v > 8).sum())}/{len(v)} above 8')
ax.axvline(8, color='#e34948', ls='--', lw=0.9)
ax.set_xlabel('largest windowed roll residual |z̄| of a fault-free flight')
ax.set_ylabel('share of flights above (%)')
ax.set_xlim(0, 22)
ax.set_ylim(-2, 102)
ax.legend(fontsize=6.3, loc='upper right', frameon=False)
fig.tight_layout()
fig.savefig(os.path.join(OUT, 'fig_sideslip.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(OUT, 'fig_sideslip.png'), dpi=300, bbox_inches='tight')
print('ok')

# ---------------------------------------------------------------------------- sensibilité aux réglages (D6)
c2 = pd.read_csv(os.path.join(RES, 'B3C2.csv'))
NOMS = {'win 40': 'W_att 0.1 s', 'win 160': 'W_att 0.4 s', 'win_fx 200': 'W_fx 0.5 s', 'win_fx 800': 'W_fx 2 s',
        'confirm 10': 'N_c 10', 'confirm 40': 'N_c 40', 't_cal 5-9': 't_cal [5, 9] s'}
EXP = {'MOTOR': 'MOTOR', 'ELEVON': 'ACT', 'EFFLOSS': 'ACT'}
rows = [('published', t1, t2)]
for k in NOMS:
    g = c2[c2.tag == k]
    rows.append((NOMS[k], g[g.fault.isna()], g[g.fault.notna()]))
fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.8))
lab = [r[0] for r in rows]
y = np.arange(len(rows))
le1 = []
for nom, ff, fl in rows:
    h = fl[fl.fault == 'MOTOR']
    ok = h.twin_alarm == 'MOTOR'
    le1.append(100 * (ok & (h.twin_detect_ms <= 1000)).sum() / len(h))
fa = [int(ff.twin_false_alarm.fillna(False).astype(bool).sum()) for _, ff, _ in rows]
axs[0].barh(y, le1, color=['#444444'] + ['#eb6834'] * (len(rows) - 1), height=0.6)
for i, (v, f) in enumerate(zip(le1, fa)):
    axs[0].text(v + 1.5, i, f'{v:.0f} %  (FA {f}/160)', va='center', fontsize=6.5, color='#e34948' if f else '#222222')
axs[0].set_yticks(y, lab)
axs[0].invert_yaxis()
axs[0].set_xlim(0, 115)
axs[0].set_xlabel('motor failures detected within 1 s (%)')
axs[0].set_title('(a) motor latency and false alarms', loc='left', fontsize=7.5)
for f, col, dy in (('MOTOR', '#eb6834', -0.22), ('ELEVON', '#2a78d6', 0.0), ('EFFLOSS', '#1baf7a', 0.22)):
    med = []
    for _, ff, fl in rows:
        h = fl[fl.fault == f]
        med.append(h.twin_detect_ms[h.twin_alarm == EXP[f]].median() / 1000)
    axs[1].barh(y + dy, med, height=0.22, color=col, label={'MOTOR': 'motor failure', 'ELEVON': 'elevon jam', 'EFFLOSS': 'authority loss'}[f])
axs[1].set_yticks(y, [''] * len(y))
axs[1].invert_yaxis()
axs[1].set_xlabel('median detection delay (s)')
axs[1].set_title('(b) median delay by fault class', loc='left', fontsize=7.5)
axs[1].legend(fontsize=6.3, frameon=False, loc='lower right')
fig.tight_layout()
fig.savefig(os.path.join(OUT, 'fig_sensitivity.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(OUT, 'fig_sensitivity.png'), dpi=300, bbox_inches='tight')
print('ok D6')
