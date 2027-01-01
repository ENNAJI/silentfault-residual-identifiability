"""Figure 8 of B3-AST: false-alarm / detection trade-off when both frozen thresholds are scaled by k, with an independent
plant (campaigns I1 and I2), from the largest windowed residual of each flight (no 20-sample confirmation).
Inputs: Depots-GitHub/silentfault-residual-identifiability/results/I1_false_alarms.csv, I2_detection.csv.
Output: figures_pil/fig_threshold_tradeoff.pdf (+ .png). Usage: python3 figure_seuils.py
"""
import os

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
RES = os.path.normpath(os.path.join(ICI, '..', '..', 'results'))
I1 = pd.read_csv(os.path.join(RES, 'I1_false_alarms.csv'))
I2 = pd.read_csv(os.path.join(RES, 'I2_detection.csv'))
K = np.round(np.arange(0.75, 2.51, 0.05), 2)
C = {'MOTOR': '#eb6834', 'ELEVON': '#2a78d6', 'EFFLOSS': '#1baf7a'}
NOM = {'MOTOR': 'motor failure', 'ELEVON': 'elevon jam', 'EFFLOSS': 'authority loss'}


def part(d, k):
    return float(((d.twin_zw_roll > 8 * k) | (d.twin_zw_pitch > 8 * k) | (d.twin_zw_fx > 30 * k)).mean())


plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 7.5, 'axes.edgecolor': '#777777', 'axes.linewidth': 0.6,
                     'axes.grid': True, 'grid.color': '#dddddd', 'grid.linewidth': 0.5})
fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.7), sharey=True)
for ax, sg in zip(axs, (0.10, 0.20)):
    fa = [100 * part(I1[I1.sigma == sg], k) for k in K]
    ax.plot(K, fa, color='#e34948', lw=1.8, label='false alarms (160 fault-free flights)')
    for fl in ('MOTOR', 'ELEVON', 'EFFLOSS'):
        d = I2[(I2.sigma == sg) & (I2.fault == fl) & (I2.unstable_before_fault != True)]
        ax.plot(K, [100 * part(d, k) for k in K], color=C[fl], lw=1.4, label=f'{NOM[fl]} detected')
    ax.axvline(1.0, color='#777777', ls=':', lw=0.8)
    ax.text(1.02, 50, 'frozen\nthresholds', fontsize=6.5, color='#555555')
    ax.set_title(f'({"a" if sg == 0.10 else "b"}) independent plant, σ = {sg:.2f}', loc='left', fontsize=7.5)
    ax.set_xlabel('threshold scale factor k (roll/pitch 8k, longitudinal 30k)')
    ax.set_xlim(K[0], K[-1])
axs[0].set_ylabel('share of flights (%)')
axs[0].set_ylim(-3, 103)
fig.tight_layout(rect=(0, 0.12, 1, 1))
h, l = axs[1].get_legend_handles_labels()
fig.legend(h, l, loc='lower center', ncol=2, fontsize=6.5, frameon=False)
os.makedirs(os.path.join(ICI, '..'), exist_ok=True)
fig.savefig(os.path.join(ICI, '..', 'fig_threshold_tradeoff.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(ICI, '..', 'fig_threshold_tradeoff.png'), dpi=300, bbox_inches='tight')
print('ok')
