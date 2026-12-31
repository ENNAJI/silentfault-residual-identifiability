"""Figure and table data of the processor-in-the-loop (PIL) measurements of B3-AST, from the raw IoT-LAB results.

Inputs : Validation-IoT-LAB/resultats/ (exp 467630-467631 Saclay STM32L475, 468100 Grenoble STM32F103, 468138 Grenoble
         STM32WL55): resume_rejeu.json of the 44-flight lot, autotest.txt, cache.json, bench.json, synthese_energie.json.
Outputs: figures_pil/fig_pil.pdf, pil_synthese.json (numbers quoted in the manuscript).
Usage  : python3 figure_pil.py
"""
import glob
import json
import os
import re
import statistics as st

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(ICI, 'results')
BOARDS = [
    dict(cle='L475', nom='STM32L475\nM4F, 80 MHz', f=80e6, lot='exp467630-467631/st-iotnode-*/lot/resume_rejeu.json',
         autotest='exp467630-467631/st-iotnode-2/autotest.txt', cache='exp467630-467631/st-iotnode-2/cache.json',
         bench='exp467630-467631/st-iotnode-3/bench.json', site='Saclay, exp. 467631'),
    dict(cle='F103', nom='STM32F103\nM3, 72 MHz', f=72e6, lot='exp468100-complet/m3g/m3-10[01]/lot/resume_rejeu.json',
         autotest='exp468100-complet/m3g/m3-100/autotest.txt', cache='exp467630-467631/m3-9/cache.json',
         bench='exp468100-complet/m3g/m3-95/bench.json', site='Grenoble, exp. 468100'),
    dict(cle='WL55', nom='STM32WL55\nM4, 48 MHz', f=48e6, lot='exp468138-wl55/wl55/nucleo-wl55jc-[12]/lot/resume_rejeu.json',
         autotest='exp468138-wl55/wl55/nucleo-wl55jc-1/autotest.txt', cache='exp468138-wl55/wl55/nucleo-wl55jc-2/cache.json',
         bench='exp468138-wl55/wl55/nucleo-wl55jc-1/bench.json', site='Grenoble, exp. 468138'),
]


def champ(txt, nom):
    return float(re.search(nom + r'=([0-9.eE+-]+)', txt).group(1))


out = {}
for b in BOARDS:
    rj = []
    for p in glob.glob(os.path.join(RES, b['lot'])):
        rj += json.load(open(p))
    auto = open(os.path.join(RES, b['autotest'])).read()
    cache = json.load(open(os.path.join(RES, b['cache'])))
    bench = {int(r['mode']): r['ligne'] for r in json.load(open(os.path.join(RES, b['bench'])))}
    cyc_max = max(r['cycles_max'] for r in rj)
    out[b['cle']] = dict(
        site=b['site'], f_MHz=b['f'] / 1e6, vols=len({r['trace'] for r in rj}), equivalents=sum(r['resultat'] == 'OK' for r in rj),
        pas=sum(r['pas'] for r in rj), dz_max=max(r['dz_max'] for r in rj if r['dz_max'] is not None),
        cycles_mediane=st.median(r['cycles_mediane'] for r in rj), cycles_p99=max(r['cycles_p99'] for r in rj), cycles_max=cyc_max,
        us_mediane=st.median(r['cycles_mediane'] for r in rj) / b['f'] * 1e6, us_max=cyc_max / b['f'] * 1e6,
        charge_max_pct=100 * cyc_max / b['f'] / 2.5e-3,
        autotest_err_rel=champ(auto, 'err_rel_max'), autotest_cycles=champ(auto, 'cycles_moy'),
        cache_on=champ(cache['cache_on'], 'cycles_moy'), cache_off=champ(cache['cache_off'], 'cycles_moy'),
        occupation_400Hz_pct=100 * champ(bench[3], 'occupation'))
E = json.load(open(os.path.join(RES, 'exp468100-complet', 'synthese_energie.json')))
for mode, cle in ((0, 'jumeau_continu'), (3, 'agent_400Hz')):
    v = [r['dE_pas_uJ'] for r in E if r['mode'] == mode]
    p = [r['dP_mW'] for r in E if r['mode'] == mode]
    out['F103']['energie_' + cle] = dict(dE_pas_uJ_moy=st.mean(v), min=min(v), max=max(v), dP_mW_moy=st.mean(p), cartes=len(v))
json.dump(out, open(os.path.join(ICI, 'pil_synthese.json'), 'w'), indent=1)

os.makedirs(os.path.join(ICI, 'figures_pil'), exist_ok=True)
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 8, 'axes.edgecolor': '#777777', 'axes.linewidth': 0.6,
                     'axes.grid': True, 'grid.color': '#dddddd', 'grid.linewidth': 0.5})
fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.7))
c = ['#2a78d6', '#eb6834', '#1baf7a']
x = range(len(BOARDS))
med = [out[b['cle']]['us_mediane'] / 1000 for b in BOARDS]
mx = [out[b['cle']]['us_max'] / 1000 for b in BOARDS]
axs[0].bar(x, med, color=c, width=0.55, label='median')
axs[0].scatter(x, mx, color='#222222', marker='_', s=300, zorder=3, label='maximum')
axs[0].axhline(2.5, color='#e34948', ls='--', lw=0.9)
axs[0].text(2.45, 2.42, '2.5 ms step (400 Hz)', ha='right', va='top', fontsize=6.5, color='#e34948')
axs[0].set_xticks(list(x), [b['nom'] for b in BOARDS], fontsize=6.5)
axs[0].text(0.03, 0.55, 'F103, WL55:\nno FPU', transform=axs[0].transAxes, ha='left', fontsize=6.5, color='#777777')
axs[0].set_ylabel('Twin step execution time (ms)')
axs[0].set_ylim(0, 2.8)
axs[0].legend(fontsize=6.5, loc='upper left', frameon=False)
axs[0].set_title('(a) 44-flight replay, -O2 (L475: 22 flights)', loc='left', fontsize=7.5)
for i, b in enumerate(BOARDS):
    axs[0].text(i, mx[i] + 0.08, f"{out[b['cle']]['charge_max_pct']:.1f} %", ha='center', fontsize=6.5)
on = [out[b['cle']]['cache_on'] / 1000 for b in BOARDS]
off = [out[b['cle']]['cache_off'] / 1000 for b in BOARDS]
w = 0.35
axs[1].bar([i - w / 2 for i in x], on, width=w, color=c, label='flash cache and prefetch on')
axs[1].bar([i + w / 2 for i in x], off, width=w, color=c, alpha=0.45, hatch='//', label='off')
axs[1].set_xticks(list(x), [b['cle'] for b in BOARDS])
axs[1].set_ylabel('Mean cycles per step, self-test (×1000)')
axs[1].set_yscale('log')
axs[1].set_ylim(3, 400)
axs[1].legend(fontsize=6.5, loc='upper left', frameon=False)
axs[1].set_title('(b) Effect of the flash cache (400 self-test steps)', loc='left', fontsize=7.5)
fig.tight_layout()
fig.savefig(os.path.join(ICI, 'figures_pil', 'fig_pil.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(ICI, 'figures_pil', 'fig_pil.png'), dpi=300, bbox_inches='tight')
print(json.dumps(out, indent=1))
