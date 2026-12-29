"""Statistiques et figures à partir de results/V<n>/ ; écrit results/V<n>/stats.json, tables.md et figures/V<n>/.

Usage : python3 analysis.py --version 1
"""
import argparse
import json
import math
import os

import numpy as np
import pandas as pd
from scipy import stats

import timing

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

from flight import run, RECT, CIRCLE

HERE = os.path.dirname(os.path.abspath(__file__))
COL = {'SMART': '#2a78d6', 'REF': '#eb6834', 'SITL': '#6f6e68', 'PART': '#1baf7a'}
LAB = {'SMART': 'SMART-FW', 'REF': 'Single-processor reference', 'SITL': 'SITL (ideal timing)', 'PART': 'Partitioned single processor'}
import figstyle  # noqa: E402,F401  style commun (corrections V9)


def boot_ratio_ci(a, b, n=5000, seed=0):
    """IC 95 % bootstrap apparié du rapport des moyennes a/b."""
    rng = np.random.default_rng(seed)
    a, b = np.asarray(a), np.asarray(b)
    idx = rng.integers(0, len(a), (n, len(a)))
    r = a[idx].mean(1) / b[idx].mean(1)
    return float(a.mean() / b.mean()), float(np.percentile(r, 2.5)), float(np.percentile(r, 97.5))


def mw(a, b):
    u, p = stats.mannwhitneyu(a, b, alternative='two-sided')
    return dict(U=float(u), p=float(p), n1=len(a), n2=len(b))


def fmt(m, s, d=3):
    return f"{m:.{d}f} ± {s:.{d}f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--version', type=int, required=True)
    ap.add_argument('--no-traces', action='store_true')
    a = ap.parse_args()
    rd = os.path.join(HERE, 'results', f'V{a.version}')
    fd = os.path.join(HERE, 'figures', f'V{a.version}')
    os.makedirs(fd, exist_ok=True)
    S, T = {}, []
    if a.version >= 7:  # les tracés (figures 4 et 5) relancent des vols : même matériel que les campagnes
        timing.apply_hardware('H523')

    # ---------------- E1 : temps nominal
    e1 = pd.read_csv(os.path.join(rd, 'E1_timing.csv'))
    S['E1'] = {}
    T.append('## Table E1 — Attitude-loop latency, nominal load (8 kB/s), per-run statistics (ms)\n')
    T.append('| Architecture | Law | n runs | Mean ± SD | P50 | P95 | P99 | Jitter P99−P50 | Max | Missed cycles (%) |')
    T.append('|---|---|---|---|---|---|---|---|---|---|')
    for (ar, lw), g in e1.groupby(['arch', 'law']):
        d = {c: (float(g[c].mean()), float(g[c].std(ddof=1))) for c in ('mean', 'p50', 'p95', 'p99', 'jitter', 'max', 'miss_rate')}
        S['E1'][f'{ar}_{lw}'] = dict(n=len(g), **{k: v[0] for k, v in d.items()}, **{k + '_sd': v[1] for k, v in d.items()})
        T.append(f"| {ar} | {lw} | {len(g)} | {fmt(*d['mean'])} | {d['p50'][0]:.3f} | {d['p95'][0]:.3f} | {d['p99'][0]:.3f} | "
                 f"{d['jitter'][0]:.3f} | {d['max'][0]:.3f} | {100 * d['miss_rate'][0]:.3f} |")
    for lw in ('PID', 'INDI'):
        r, s = e1[(e1.arch == 'REF') & (e1.law == lw)], e1[(e1.arch == 'SMART') & (e1.law == lw)]
        S['E1'][f'H2_{lw}'] = dict(p99=mw(r.p99, s.p99), jitter=mw(r.jitter, s.jitter),
                                   jitter_ratio=float(r.jitter.mean() / s.jitter.mean()),
                                   p99_ratio=float(r.p99.mean() / s.p99.mean()))
    if 'PART' in set(e1.arch):
        for lw in ('PID', 'INDI'):
            p_, s_ = e1[(e1.arch == 'PART') & (e1.law == lw)], e1[(e1.arch == 'SMART') & (e1.law == lw)]
            S['E1'][f'SMART_vs_PART_{lw}'] = dict(p99=mw(p_.p99, s_.p99), jitter=mw(p_.jitter, s_.jitter),
                                                  jitter_ratio=float(p_.jitter.mean() / s_.jitter.mean()))
    smp = np.load(os.path.join(rd, 'E1_samples.npz'))
    fig, ax = plt.subplots(figsize=(6.5, 3.6))
    keys = [k for k in ('SMART_PID', 'PART_PID', 'REF_PID', 'SMART_INDI', 'PART_INDI', 'REF_INDI') if k in smp]
    bp = ax.boxplot([smp[k] for k in keys], orientation='horizontal', widths=0.55, whis=(1, 99), showfliers=False, patch_artist=True)
    for patch, k in zip(bp['boxes'], keys):
        patch.set_facecolor(COL[k.split('_')[0]] + '55')
        patch.set_edgecolor(COL[k.split('_')[0]])
    for med in bp['medians']:
        med.set_color('#1a1a19')
    nm = {'SMART': 'SMART-FW', 'PART': 'Partitioned', 'REF': 'Reference'}
    ax.set_yticks(range(1, len(keys) + 1), [f"{nm[k.split('_')[0]]}, {k.split('_')[1]}" for k in keys])
    ax.set_xlabel('Attitude-loop latency, IMU sample to actuator command (ms)')
    ax.set_xlim(left=0)
    fig.tight_layout()
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig2_latency_nominal.{ext}'), dpi=300)
    plt.close(fig)

    # ---------------- E2 : charge de télémétrie
    e2 = pd.read_csv(os.path.join(rd, 'E2_timing_load.csv'))
    S['E2'] = {}
    nb = e2[~e2.burst]
    archs2 = [x for x in ('REF', 'SMART', 'PART') if x in set(nb.arch)]
    for ar in archs2:
        g = nb[nb.arch == ar]
        lr = stats.linregress(g.tel_Bps / 1000.0, g['mean'])
        lr99 = stats.linregress(g.tel_Bps / 1000.0, g['p99'])
        S['E2'][f'H1_{ar}'] = dict(slope_mean_ms_per_kBps=float(lr.slope), p_mean=float(lr.pvalue),
                                   slope_p99_ms_per_kBps=float(lr99.slope), p_p99=float(lr99.pvalue),
                                   r2_mean=float(lr.rvalue ** 2))
        for tel, gg in g.groupby('tel_Bps'):
            S['E2'][f'{ar}_{tel}'] = dict(mean=float(gg['mean'].mean()), p99=float(gg.p99.mean()), jitter=float(gg.jitter.mean()),
                                         miss=float(gg.miss_rate.mean()))
        gb = e2[e2.burst & (e2.arch == ar)]
        S['E2'][f'{ar}_burst16k'] = dict(mean=float(gb['mean'].mean()), p99=float(gb.p99.mean()), jitter=float(gb.jitter.mean()),
                                        max=float(gb['max'].max()), miss=float(gb.miss_rate.mean()))
    T.append('\n## Table E2 — Latency versus telemetry rate (PID; mean of per-run values, ms)\n')
    T.append('| Telemetry (kB/s) | REF mean | REF P99 | REF jitter | SMART mean | SMART P99 | SMART jitter |')
    T.append('|---|---|---|---|---|---|---|')
    for tel in sorted(nb.tel_Bps.unique()):
        r_, s_ = S['E2'][f'REF_{tel}'], S['E2'][f'SMART_{tel}']
        T.append(f"| {tel / 1000:g} | {r_['mean']:.3f} | {r_['p99']:.3f} | {r_['jitter']:.3f} | {s_['mean']:.3f} | {s_['p99']:.3f} | {s_['jitter']:.3f} |")
    r_, s_ = S['E2']['REF_burst16k'], S['E2']['SMART_burst16k']
    T.append(f"| 16 + bursts | {r_['mean']:.3f} | {r_['p99']:.3f} | {r_['jitter']:.3f} | {s_['mean']:.3f} | {s_['p99']:.3f} | {s_['jitter']:.3f} |")
    fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.6), sharex=True)
    for ar in archs2:
        g = nb[nb.arch == ar].groupby('tel_Bps')
        x = np.array(sorted(nb.tel_Bps.unique())) / 1000
        for ax, col, ttl in ((axs[0], 'mean', 'Mean latency'), (axs[1], 'p99', '99th-percentile latency')):
            m = g[col].mean().values
            ci = 1.96 * g[col].std(ddof=1).values / np.sqrt(g[col].count().values)
            ax.errorbar(x, m, yerr=ci, color=COL[ar], marker='o', ms=4, capsize=2, label=LAB[ar])
            ax.set_title(ttl, fontsize=9)
            ax.set_xlabel('Telemetry rate (kB/s)')
            ax.set_ylim(bottom=0)
    axs[0].set_ylabel('Latency (ms)')
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig3_latency_load.{ext}'), dpi=300)
    plt.close(fig)

    # sensibilité
    es = pd.read_csv(os.path.join(rd, 'E2S_sensitivity.csv'))
    S['E2S'] = {f'gcs{g}_k{k}': dict(mean=float(gg['mean'].mean()), p99=float(gg.p99.mean()), jitter=float(gg.jitter.mean()),
                                     miss=float(gg.miss_rate.mean()))
                for (g, k), gg in es.groupby(['gcs_scale', 'kappa'])}
    T.append('\n## Table E2S — Sensitivity of the reference model at 32 kB/s (P99 latency, ms)\n')
    T.append('| Telemetry cost factor | κ = 0 | κ = 0.15 | κ = 0.30 |')
    T.append('|---|---|---|---|')
    for g in (0.5, 1.0, 2.0):
        T.append(f"| {g} | " + ' | '.join(f"{S['E2S'][f'gcs{g}_k{k}']['p99']:.3f}" for k in (0.0, 0.15, 0.3)) + ' |')
    bus = pd.read_csv(os.path.join(rd, 'BUS_attitude_age.csv'))
    S['BUS'] = {int(t): dict(age_mean=float(g.age_mean_ms.mean()), age_max=float(g.age_max_ms.max()),
                             late=float(g.late_rate.mean()), util=float(g.bus_util_tel.mean()))
                for t, g in bus.groupby('tel_Bps')}
    S['BUS']['frame_att_us'] = float(bus.frame_att.iloc[0] * 1e6)
    S['BUS']['frame_tel_us'] = float(bus.frame_tel.iloc[0] * 1e6)

    # ---------------- E3 : pannes
    e3 = pd.read_csv(os.path.join(rd, 'E3_faults.csv'))
    S['E3'] = {}
    T.append('\n## Table E3 — Fault injection on SMART-FW (both laws pooled; mean ± SD, max)\n')
    T.append('| Failed agent | Phase | n | Detection (ms) | Reconfiguration (ms) | Failure-induced attitude deviation before reconfiguration (°) | Deviation within 10 s (°) | Attitude error before reconfiguration (°) | Altitude change at +10 s (m) | Unsafe |')
    T.append('|---|---|---|---|---|---|---|---|---|---|')
    for (f, ph), g in e3.groupby(['fault', 'profile'], sort=False):
        S['E3'][f'{f}_{ph}'] = dict(n=len(g), det=float(g.detect_ms.mean()), det_sd=float(g.detect_ms.std(ddof=1)),
                                    det_max=float(g.detect_ms.max()), rec=float(g.reconf_ms.mean()),
                                    rec_max=float(g.reconf_ms.max()), err_pre=float(g.att_err_pre_deg.mean()),
                                    err_pre_max=float(g.att_err_pre_deg.max()), err_post_max=float(g.att_err_post_deg.max()),
                                    dh=float(g.dh_10s.mean()), dh_sd=float(g.dh_10s.std(ddof=1)), unsafe=int(g.unsafe.sum()),
                                    dev_pre_max=float(g.dev_pre_deg.max()), dev_10s=float(g.dev_10s_deg.mean()), dev_10s_max=float(g.dev_10s_deg.max()))
        s = S['E3'][f'{f}_{ph}']
        T.append(f"| {f} | {ph} | {len(g)} | {fmt(s['det'], s['det_sd'], 1)} (max {s['det_max']:.1f}) | {s['rec']:.1f} (max {s['rec_max']:.1f}) | "
                 f"{s['dev_pre_max']:.2f} | {s['dev_10s']:.1f} (max {s['dev_10s_max']:.1f}) | {s['err_pre']:.2f} (max {s['err_pre_max']:.2f}) | {fmt(s['dh'], s['dh_sd'], 1)} | {s['unsafe']} |")
    S['E3']['H3'] = dict(n=len(e3), exceed_5deg=int((e3.dev_pre_deg > 5.0).sum()), exceed_rate=float((e3.dev_pre_deg > 5.0).mean()),
                         dev_pre_max=float(e3.dev_pre_deg.max()), err_pre_max=float(e3.att_err_pre_deg.max()),
                         err_exceed_5deg=int((e3.att_err_pre_deg > 5.0).sum()), unsafe=int(e3.unsafe.sum()),
                         det_mean=float(e3.detect_ms.mean()), rec_mean=float(e3.reconf_ms.mean()),
                         det_max=float(e3.detect_ms.max()), rec_max=float(e3.reconf_ms.max()))

    # ---------------- E5 : faute logicielle (référence) contre panne de l'agent A5 (SMART-FW)
    p5 = os.path.join(rd, 'E5_software_fault.csv')
    if os.path.exists(p5):
        e5 = pd.read_csv(p5)
        S['E5'] = {}
        ref5, sm5 = e5[e5.arch == 'REF'], e5[e5.arch == 'SMART']
        T.append('\n## Table E5 — Software fault: processor blocked on the reference vs communication-agent failure on SMART-FW (failure-induced attitude deviation, °; mean and max over n runs)\n')
        T.append('| Blocking duration (ms) | Cruise mean (max) | Turn mean (max) | Manoeuvre mean (max) | Unsafe runs |')
        T.append('|---|---|---|---|---|')
        for b, g in ref5.groupby('block'):
            row = {ph: (float(g[g.profile == ph].dev_10s_deg.mean()), float(g[g.profile == ph].dev_10s_deg.max())) for ph in ('cruise', 'turn', 'doublet')}
            S['E5'][f'REF_{b * 1000:.0f}'] = dict(**{f'{ph}_mean': v[0] for ph, v in row.items()}, **{f'{ph}_max': v[1] for ph, v in row.items()},
                                                 n=int(len(g)), unsafe=int(g.unsafe.sum()), max_all=float(g.dev_10s_deg.max()),
                                                 unsafe_induced=int(g.unsafe_induced.sum()) if 'unsafe_induced' in g else -1)
            T.append(f"| {b * 1000:.0f} | " + ' | '.join(f"{row[ph][0]:.2f} ({row[ph][1]:.2f})" for ph in ('cruise', 'turn', 'doublet')) + f" | {int(g.unsafe_induced.sum()) if 'unsafe_induced' in g else int(g.unsafe.sum())} |")
        S['E5']['SMART_A5'] = dict(n=int(len(sm5)), max=float(sm5.dev_10s_deg.max()), mean=float(sm5.dev_10s_deg.mean()), unsafe=int(sm5.unsafe.sum()),
                                   unsafe_induced=int(sm5.unsafe_induced.sum()) if 'unsafe_induced' in sm5 else -1)
        if 'unsafe_cf' in e5:
            S['E5']['unsafe_induced_total'] = int(e5.unsafe_induced.sum())
            S['E5']['unsafe_cf_seeds'] = int(e5[e5.unsafe_cf].groupby(['law', 'seed']).ngroups)
        T.append(f"| SMART-FW, A5 failure | — | — | — | max deviation {S['E5']['SMART_A5']['max']:.3f}° over {len(sm5)} runs |")
        man = ref5[ref5.profile == 'doublet']
        lr5 = stats.linregress(man.block * 1000, man.dev_10s_deg)
        S['E5']['slope_doublet_deg_per_100ms'] = float(lr5.slope * 100)
        S['E5']['p_doublet'] = float(lr5.pvalue)
        thr = [b for b, g in ref5.groupby('block') if (g.dev_10s_deg > 5.0).any()]
        S['E5']['first_block_over_5deg_ms'] = float(min(thr) * 1000) if thr else float('nan')
        fig, ax = plt.subplots(figsize=(6.5, 2.8))
        for ph, mk in (('cruise', 's'), ('turn', '^'), ('doublet', 'o')):
            g = ref5[ref5.profile == ph].groupby('block').dev_10s_deg
            x_ = np.array(sorted(ref5.block.unique())) * 1000
            m_, ci_ = g.mean().values, 1.96 * g.std(ddof=1).values / np.sqrt(g.count().values)
            ax.errorbar(x_, m_, yerr=ci_, color=COL['REF'], marker=mk, ms=4, capsize=2, lw=1.5,
                        label=f"Reference, {'manoeuvre' if ph == 'doublet' else ph}")
        ax.axhline(S['E5']['SMART_A5']['max'], color=COL['SMART'], lw=2, label='SMART-FW, communication-agent failure (all phases)')
        ax.axhline(5.0, color='#a3a29b', lw=1, ls=':')
        ax.set_xscale('log')
        ax.set_xlabel('Duration of the processor blocking on the reference (ms, log scale)')
        ax.set_ylabel('Failure-induced attitude\ndeviation (°)')
        ax.legend(frameon=False, fontsize=7.5)
        fig.tight_layout()
        for ext in ('svg', 'pdf', 'png'):
            fig.savefig(os.path.join(fd, f'fig7_software_fault.{ext}'), dpi=300)
        plt.close(fig)

    # ---------------- E7 : écart de modèle
    p7 = os.path.join(rd, 'E7_model_mismatch.csv')
    if os.path.exists(p7):
        e7 = pd.read_csv(p7)
        S['E7'] = {'unstable': int(e7.unstable.sum())}
        d7 = e7[e7.profile == 'doublet']
        T.append('\n## Table E7 — Model mismatch: RMS roll tracking error (°), SMART-FW, doublets in moderate turbulence (mean over n runs); ratio INDI/PID\n')
        T.append('| Inertia × | Effectiveness × | PID | INDI | INDI/PID [95 % CI] | Path error PID (m) | Path error INDI (m) |')
        T.append('|---|---|---|---|---|---|---|')
        for (i, ef), g in d7[d7.arch == 'SMART'].groupby(['plant_inertia', 'plant_eff']):
            piv = g.pivot(index='seed', columns='law', values='att_rms_roll')
            rr = boot_ratio_ci(piv.INDI, piv.PID)
            gp = e7[(e7.profile == 'rectangle') & (e7.plant_inertia == i) & (e7.plant_eff == ef)]
            key = f'i{i:.1f}_e{ef:.1f}'
            S['E7'][key] = dict(PID=float(piv.PID.mean()), INDI=float(piv.INDI.mean()), ratio=rr,
                                path_PID=float(gp[gp.law == 'PID'].xte_mean.mean()), path_INDI=float(gp[gp.law == 'INDI'].xte_mean.mean()))
            s_ = S['E7'][key]
            T.append(f"| {i:.1f} | {ef:.1f} | {s_['PID']:.2f} | {s_['INDI']:.2f} | {rr[0]:.3f} [{rr[1]:.3f}, {rr[2]:.3f}] | {s_['path_PID']:.2f} | {s_['path_INDI']:.2f} |")
        nom = S['E7']['i1.0_e1.0']
        for lw in ('PID', 'INDI'):
            S['E7'][f'worst_increase_{lw}'] = float(max(v[lw] for k, v in S['E7'].items() if k.startswith('i')) / nom[lw] - 1)
        archp = d7.pivot_table(index=['plant_inertia', 'plant_eff', 'law', 'seed'], columns='arch', values='att_rms_roll')
        S['E7']['arch_ratio'] = boot_ratio_ci(archp.SMART, archp.REF)
        lawp = d7.pivot_table(index=['plant_inertia', 'plant_eff', 'arch', 'seed'], columns='law', values='att_rms_roll')
        mis = lawp.drop(index=(1.0, 1.0), level=None, errors='ignore') if False else lawp[~((lawp.index.get_level_values(0) == 1.0) & (lawp.index.get_level_values(1) == 1.0))]
        S['E7']['INDI_vs_PID_mismatch'] = dict(ratio=boot_ratio_ci(mis.INDI, mis.PID), wilcoxon_p=float(stats.wilcoxon(mis.INDI, mis.PID).pvalue), n=int(len(mis)))
        allv = [S['E7'][f'i{i:.1f}_e{ef:.1f}'][lw] for lw in ('PID', 'INDI') for i in (0.7, 1.0, 1.3) for ef in (0.7, 1.0, 1.3)]
        VMIN, VMAX = math.floor(min(allv)), math.ceil(max(allv))
        fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.7), sharey=True, layout='constrained')
        for ax, lw in zip(axs, ('PID', 'INDI')):
            M = np.array([[S['E7'][f'i{i:.1f}_e{ef:.1f}'][lw] for ef in (0.7, 1.0, 1.3)] for i in (0.7, 1.0, 1.3)])
            im = ax.imshow(M, cmap='Blues', vmin=VMIN, vmax=VMAX, origin='lower')
            for a_ in range(3):
                for b_ in range(3):
                    ax.text(b_, a_, f'{M[a_, b_]:.2f}', ha='center', va='center', fontsize=7.5, color='#1a1a19' if M[a_, b_] < 0.5 * (VMIN + VMAX) else 'white')
            ax.set_xticks(range(3), ['0.7', '1.0', '1.3'])
            ax.set_yticks(range(3), ['0.7', '1.0', '1.3'])
            ax.set_xlabel('Control effectiveness factor')
            ax.set_title(f'{lw}', fontsize=9)
            ax.grid(False)
        axs[0].set_ylabel('Inertia factor')
        fig.colorbar(im, ax=axs, shrink=0.9, label='RMS roll error (°)')
        for ext in ('svg', 'pdf', 'png'):
            fig.savefig(os.path.join(fd, f'fig8_model_mismatch.{ext}'), dpi=300, bbox_inches='tight')
        plt.close(fig)

    # ---------------- E8 : architecture partitionnée et perte de processeur
    p8 = os.path.join(rd, 'E8_partitioned.csv')
    if os.path.exists(p8):
        e8 = pd.read_csv(p8)
        S['E8'] = {}
        pt = e8[(e8.arch == 'PART') & (e8.fault == 'TASK')]
        S['E8']['PART_task'] = dict(n=int(len(pt)), max=float(pt.dev_10s_deg.max()))
        T.append('\n## Table E8 — Loss of the processor hosting navigation and guidance (10 s, moderate wind; n runs per architecture)\n')
        T.append('| Architecture | Fault | n | Loss of control (%) | Fault-induced unsafe (%) | Deviation before reconfiguration, max (°) |')
        T.append('|---|---|---|---|---|---|')
        for ar, flt in (('REF', 'HW'), ('PART', 'HW'), ('SMART', 'A3')):
            g = e8[(e8.arch == ar) & (e8.fault == flt)]
            S['E8'][f'{ar}_{flt}'] = dict(n=int(len(g)), unstable=float(g.unstable.mean()), unsafe=float(g.unsafe_induced.mean()),
                                          dev_pre_max=float(g.dev_pre_deg.max()),
                                          **{f'unstable_{ph}': float(g[g.profile == ph].unstable.mean()) for ph in ('cruise', 'turn', 'doublet')},
                                          **{f'unsafe_{ph}': float(g[g.profile == ph].unsafe_induced.mean()) for ph in ('cruise', 'turn', 'doublet')})
            s_ = S['E8'][f'{ar}_{flt}']
            T.append(f"| {LAB[ar]} | {'processor loss' if flt == 'HW' else 'navigation-agent (A3) loss'} | {s_['n']} | {100 * s_['unstable']:.0f} | {100 * s_['unsafe']:.0f} | {s_['dev_pre_max']:.2f} |")
        T.append(f"| Partitioned single processor | software fault (100 and 1000 ms) | {S['E8']['PART_task']['n']} | — | — | max deviation {S['E8']['PART_task']['max']:.3f} |")

    # ---------------- E4 : suivi de trajectoire
    e4 = pd.read_csv(os.path.join(rd, 'E4_tracking.csv'))
    S['E4'] = {'unstable': int(e4.unstable.sum())}
    T.append('\n## Table E4 — Path-following error (distance to nominal path, m; mean ± SD over runs of the per-run mean)\n')
    T.append('| Profile | Wind | Law | SITL | Reference | SMART-FW | Ratio SMART/REF [95 % CI] |')
    T.append('|---|---|---|---|---|---|---|')
    ratios = []
    for (pr, wd, lw), g in e4.groupby(['profile', 'wind', 'law'], sort=False):
        piv = g.pivot(index='seed', columns='arch', values='xte_mean')
        rr = boot_ratio_ci(piv.SMART, piv.REF)
        ratios.append((pr, wd, lw) + rr)
        S['E4'][f'{pr}_{wd}_{lw}'] = {ar: dict(mean=float(piv[ar].mean()), sd=float(piv[ar].std(ddof=1))) for ar in piv}
        S['E4'][f'{pr}_{wd}_{lw}']['ratio'] = rr
        T.append(f"| {pr} | {wd} | {lw} | {fmt(piv.SITL.mean(), piv.SITL.std(ddof=1), 2)} | {fmt(piv.REF.mean(), piv.REF.std(ddof=1), 2)} | "
                 f"{fmt(piv.SMART.mean(), piv.SMART.std(ddof=1), 2)} | {rr[0]:.3f} [{rr[1]:.3f}, {rr[2]:.3f}] |")
    allp = e4.pivot_table(index=['profile', 'wind', 'law', 'seed'], columns='arch', values='xte_mean')
    rr = boot_ratio_ci(allp.SMART, allp.REF)
    w = stats.wilcoxon(allp.SMART, allp.REF)
    S['E4']['H4'] = dict(ratio=rr[0], ci_low=rr[1], ci_high=rr[2], margin=1.10, noninferior=bool(rr[2] < 1.10),
                         wilcoxon_p=float(w.pvalue), n_pairs=len(allp), worst_cell_ci_high=float(max(r[5] for r in ratios)))
    lawc = e4.pivot_table(index=['profile', 'wind', 'arch', 'seed'], columns='law', values='xte_mean')
    S['E4']['INDI_vs_PID'] = dict(ratio=boot_ratio_ci(lawc.INDI, lawc.PID), wilcoxon_p=float(stats.wilcoxon(lawc.INDI, lawc.PID).pvalue))

    # ---------------- E6 : sensibilité au retard
    e6 = pd.read_csv(os.path.join(rd, 'E6_delay.csv'))
    S['E6'] = {'unstable': int(e6.unstable.sum())}
    T.append('\n## Table E6 — Roll tracking error (RMS, °) versus added delay, moderate turbulence (mean over runs)\n')
    T.append('| Added delay (ms) | REF PID | SMART PID | REF INDI | SMART INDI |')
    T.append('|---|---|---|---|---|')
    for d, g in e6.groupby('added_delay'):
        row = {f'{ar}_{lw}': float(g[(g.arch == ar) & (g.law == lw)].att_rms_roll.mean()) for ar in ('REF', 'SMART') for lw in ('PID', 'INDI')}
        S['E6'][f'{d * 1000:.0f}'] = row
        T.append(f"| {d * 1000:.0f} | {row['REF_PID']:.3f} | {row['SMART_PID']:.3f} | {row['REF_INDI']:.3f} | {row['SMART_INDI']:.3f} |")
    for lw in ('PID', 'INDI'):
        g = e6[e6.law == lw]
        piv = g.pivot_table(index=['added_delay', 'seed'], columns='arch', values='att_rms_roll')
        base = piv.xs(0.0, level='added_delay')
        degr = {ar: (piv[ar].unstack(0).sub(base[ar], axis=0)) for ar in ('REF', 'SMART')}
        diff = (degr['SMART'] - degr['REF']).values.ravel()
        diff = diff[~np.isnan(diff)]
        S['E6'][f'H5_{lw}'] = dict(mean_diff_degradation=float(diff.mean()), wilcoxon_p=float(stats.wilcoxon(diff[diff != 0]).pvalue) if (diff != 0).sum() > 5 else 1.0,
                                   slope_REF=float(stats.linregress(g[g.arch == 'REF'].added_delay * 1000, g[g.arch == 'REF'].att_rms_roll).slope),
                                   slope_SMART=float(stats.linregress(g[g.arch == 'SMART'].added_delay * 1000, g[g.arch == 'SMART'].att_rms_roll).slope))
    lc = e6.pivot_table(index=['added_delay', 'arch', 'seed'], columns='law', values='att_rms_roll')
    S['E6']['INDI_vs_PID'] = {f'{d * 1000:.0f}': boot_ratio_ci(lc.xs(d, level=0).INDI, lc.xs(d, level=0).PID) for d in sorted(e6.added_delay.unique())}
    fig, ax = plt.subplots(figsize=(6.5, 2.8))
    for lw, ls in (('PID', '--'), ('INDI', '-')):
        for ar in ('REF', 'SMART'):
            g = e6[(e6.arch == ar) & (e6.law == lw)].groupby('added_delay').att_rms_roll
            x = np.array(sorted(e6.added_delay.unique())) * 1000
            m, ci = g.mean().values, 1.96 * g.std(ddof=1).values / np.sqrt(g.count().values)
            ax.plot(x, m, ls, color=COL[ar], marker='o', ms=3.5, label=f'{LAB[ar]}, {lw}')
            ax.fill_between(x, m - ci, m + ci, color=COL[ar], alpha=0.12, lw=0)
    ax.set_xlabel('Added sensor-to-actuator delay (ms)')
    ax.set_ylabel('Roll tracking error, RMS (°)')
    ax.legend(frameon=False, fontsize=7.5, ncol=2)
    ax.set_ylim(bottom=0)
    fig.tight_layout()
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig6_delay_sensitivity.{ext}'), dpi=300)
    plt.close(fig)

    # ---------------- traces (figures 4 et 5)
    if not a.no_traces:
        r = run('SMART', 'PID', 'turn', 'moderate', seed=1001, duration=30.0, fault='A3', trace=True,
                design='V1' if a.version == 1 else 'V2')
        tr = np.array([row[:10] for row in r['trace']], float)
        t0 = 15.0
        sel = (tr[:, 0] > t0 - 2) & (tr[:, 0] < t0 + 8)
        fig, axs = plt.subplots(2, 1, figsize=(6.5, 3.6), sharex=True)
        axs[0].plot(tr[sel, 0] - t0, tr[sel, 4], color=COL['SMART'], label='Roll angle')
        axs[0].plot(tr[sel, 0] - t0, tr[sel, 6], color='#1a1a19', lw=1.2, ls='--', label='Roll set-point (A1)')
        axs[0].set_ylabel('Roll (°)')
        axs[0].legend(frameon=False, fontsize=8, loc='lower left')
        axs[1].plot(tr[sel, 0] - t0, tr[sel, 3], color=COL['SMART'], label='Altitude')
        axs[1].set_ylabel('Altitude (m)')
        axs[1].set_xlabel('Time from navigation-agent (A3) failure (s)')
        for ax in axs:
            ax.axvline(0, color='#a3a29b', lw=1)
            ax.axvline(r['reconf_ms'] / 1000.0, color='#a3a29b', lw=1, ls=':')
        axs[0].annotate('failure', (0, axs[0].get_ylim()[1]), fontsize=7.5, color='#52514c', ha='left', va='top')
        axs[0].annotate('reconfiguration', (r['reconf_ms'] / 1000.0, axs[0].get_ylim()[1] * 0.8), fontsize=7.5, color='#52514c', ha='left')
        fig.tight_layout()
        for ext in ('svg', 'pdf', 'png'):
            fig.savefig(os.path.join(fd, f'fig4_fault_timeline.{ext}'), dpi=300)
        plt.close(fig)
        S['E3']['trace_example'] = dict(fault='A3', phase='turn', detect_ms=r['detect_ms'], reconf_ms=r['reconf_ms'])
        fig, axs = plt.subplots(1, 2, figsize=(6.5, 3.0))
        for ax, prof in zip(axs, ('rectangle', 'circle')):
            for ar in ('SITL', 'REF', 'SMART'):
                rr_ = run(ar, 'INDI', prof, 'gusts', seed=2000, duration=100.0, trace=True)
                tt = np.array([row[:4] for row in rr_['trace']], float)
                ax.plot(tt[:, 2], tt[:, 1], color=COL[ar], lw=1.2 if ar != 'SITL' else 2.4, alpha=0.9 if ar != 'SITL' else 0.4, label=LAB[ar])
            if prof == 'rectangle':
                xs = [p[1] for p in RECT + [RECT[0]]]
                ys = [p[0] for p in RECT + [RECT[0]]]
            else:
                th = np.linspace(0, 2 * np.pi, 200)
                xs, ys = CIRCLE[0][1] + CIRCLE[1] * np.sin(th), CIRCLE[0][0] + CIRCLE[1] * np.cos(th)
            ax.plot(xs, ys, color='#1a1a19', lw=0.8, ls=':', label='Nominal path')
            ax.set_aspect('equal')
            ax.set_xlabel('East (m)')
            ax.set_ylabel('North (m)')
            ax.set_title(f'{prof.capitalize()}, gusts, INDI', fontsize=9)
        axs[0].legend(frameon=False, fontsize=7, loc='center')
        fig.tight_layout()
        for ext in ('svg', 'pdf', 'png'):
            fig.savefig(os.path.join(fd, f'fig5_trajectories.{ext}'), dpi=300)
        plt.close(fig)

    # ---------------- figure 1 : architecture (schéma, redessiné V9)
    fig, ax = plt.subplots(figsize=(6.5, 3.4))
    ax.set_axis_off()
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 5.6)
    boxes = {'A1': ('Attitude\n400 Hz', 0.3, 3.0), 'A2': ('Guidance (L1)\nTECS, 50 Hz', 2.3, 3.0), 'A3': ('Navigation\nEKF, 200 Hz', 4.3, 3.0),
             'A4': ('Propulsion\nand energy', 6.3, 3.0), 'A5': ('Communication\n(MAVLink)', 8.3, 3.0), 'A6': ('Supervision\nmodes, health', 4.3, 0.55)}
    for k, (txt, x0, y0) in boxes.items():
        crit = k in ('A1', 'A2', 'A3', 'A6')
        ax.add_patch(FancyBboxPatch((x0, y0), 1.5, 1.25, boxstyle='round,pad=0.04,rounding_size=0.12',
                                    fc=COL['SMART'] + ('40' if crit else '14'), ec=COL['SMART'], lw=1.1))
        ax.text(x0 + 0.75, y0 + 0.88, k, ha='center', va='center', fontsize=9, fontweight='bold')
        ax.text(x0 + 0.75, y0 + 0.40, txt, ha='center', va='center', fontsize=7.5, linespacing=1.15)
    ax.plot([0.2, 9.9], [2.45, 2.45], color='#1a1a19', lw=2.5)
    ax.text(9.9, 2.12, 'CAN FD bus, time-triggered critical slots', ha='right', va='center', fontsize=7.5)
    for x0 in (1.05, 3.05, 5.05, 7.05, 9.05):
        ax.plot([x0, x0], [2.45, 2.96], color='#1a1a19', lw=1)
    ax.plot([5.05, 5.05], [1.84, 2.45], color='#1a1a19', lw=1)
    for x0, lab in ((1.05, 'IMU (SPI)'), (5.05, 'IMU, GNSS, baro, Pitot'), (9.05, 'radio link to ground')):
        ax.annotate('', (x0, 4.32), (x0, 4.72), arrowprops=dict(arrowstyle='->', color='#52514c', lw=0.9))
        ax.text(x0, 4.8, lab, ha='center', va='bottom', fontsize=7.5, color='#52514c')
    if a.version >= 9:  # échelles de temps (règle de répartition des agents)
        for x0, x1, lab, c in ((0.3, 1.8, 'fast scale', COL['SMART']), (2.3, 5.8, 'slow scale', '#52514c')):
            ax.plot([x0, x0, x1, x1], [5.25, 5.35, 5.35, 5.25], color=c, lw=1)
            ax.text((x0 + x1) / 2, 5.42, lab, ha='center', va='bottom', fontsize=7.5, color=c, style='italic')
    ax.text(0.3, 0.75, ('One STM32H523 (Cortex-M33, 250 MHz)\nper agent' if a.version >= 7 else 'One STM32 microcontroller per agent')
            + '\nDarker: critical agents', fontsize=7.5, color='#52514c', va='center')
    fig.tight_layout(pad=0.2)
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig1_architecture.{ext}'), dpi=300)
    plt.close(fig)

    if a.version >= 7:
        v7_sections(S, T, rd, a.version)
    if a.version >= 8:
        v8_sections(S, T, rd, fd, a.version)
    if a.version >= 9:
        v4 = os.path.join(HERE, 'results', 'V4', 'stats.json')  # modèles aux temps d'origine (Cortex-M7 H743, V4)
        if os.path.exists(v4):
            e1v4 = json.load(open(v4))['E1']
            S['V6REF'] = e1v4['REF_PID']
            S['H743'] = dict(REF=e1v4['REF_PID'], PART=e1v4['PART_PID'], SMART=e1v4['SMART_PID'])
        v9_sections(S, T, rd, fd, a.version)
    with open(os.path.join(rd, 'stats.json'), 'w') as f:
        json.dump(S, f, indent=1, default=float)
    with open(os.path.join(rd, 'tables.md'), 'w') as f:
        f.write('\n'.join(T) + '\n')
    print('stats ->', rd, '| figures ->', fd)


def cliff_delta(a, b):
    """Delta de Cliff : P(a > b) - P(a < b)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    gt = (a[:, None] > b[None, :]).mean()
    lt = (a[:, None] < b[None, :]).mean()
    return float(gt - lt)


def tost_ratio(a, b, low=0.9, high=1.1):
    """Test d'équivalence (deux tests unilatéraux) sur le log du rapport apparié a/b, bornes [low, high]."""
    d = np.log(np.asarray(a, float)) - np.log(np.asarray(b, float))
    t1 = stats.ttest_1samp(d, math.log(low), alternative='greater').pvalue
    t2 = stats.ttest_1samp(d, math.log(high), alternative='less').pvalue
    return dict(p=float(max(t1, t2)), low=low, high=high, equivalent=bool(max(t1, t2) < 0.05))


def v7_sections(S, T, rd, version):
    """Ajouts V7 : matériel, tailles d'effet et équivalence, marges analytiques, âge des données, E6 (INDI mesurée),
    E7A (INDI adaptative), E9 (bus saturé, élevon figé)."""
    S['HW'] = dict(timing.HARDWARE)
    # tailles d'effet et équivalence
    e1 = pd.read_csv(os.path.join(rd, 'E1_timing.csv'))
    S['EFF'] = {}
    for lw in ('PID', 'INDI'):
        g = e1[e1.law == lw]
        S['EFF'][f'E1_jitter_{lw}'] = cliff_delta(g[g.arch == 'REF'].jitter, g[g.arch == 'SMART'].jitter)
        S['EFF'][f'E1_jitter_PART_{lw}'] = cliff_delta(g[g.arch == 'PART'].jitter, g[g.arch == 'SMART'].jitter)
    e4 = pd.read_csv(os.path.join(rd, 'E4_tracking.csv'))
    allp = e4.pivot_table(index=['profile', 'wind', 'law', 'seed'], columns='arch', values='xte_mean')
    S['EFF']['H4_tost'] = tost_ratio(allp.SMART, allp.REF, 0.95, 1.05)
    S['EFF']['H4_cliff'] = cliff_delta(allp.SMART, allp.REF)
    # marges analytiques (margins.py)
    mp = os.path.join(rd, 'margins.json')
    if os.path.exists(mp):
        S['MARG'] = json.load(open(mp))
    # âge des données de la chaîne de guidage (borne par propagation immédiate : période + temps de réponse)
    pp = timing.PARAMS
    c_a3 = (pp['a3_ekf'] + pp['a3_gps']) * 1.2
    fr = timing.can_fd_frame_time(64)
    smart_age = (0.020 + c_a3 + 2 * fr) + (0.020 + 0.2e-3 + timing.can_fd_frame_time(16)) + (0.0025 + 0.3e-3)
    ref_age = 0.020 + 0.0025 + 2 * 0.0025  # tâche de guidage à 50 Hz, prise en compte au cycle rapide suivant (+ débordements)
    S['AGE'] = dict(smart_guidance_ms=smart_age * 1e3, ref_guidance_ms=ref_age * 1e3)
    # E6 : INDI avec gouvernes mesurées et tangage
    e6 = pd.read_csv(os.path.join(rd, 'E6_delay.csv'))
    S['E6X'] = {}
    for d, g in e6.groupby('added_delay'):
        S['E6X'][f'{d * 1000:.0f}'] = {f'{ar}_{lw}': dict(roll=float(g[(g.arch == ar) & (g.law == lw)].att_rms_roll.mean()),
                                                          pitch=float(g[(g.arch == ar) & (g.law == lw)].att_rms_pitch.mean()))
                                       for ar in ('REF', 'SMART') for lw in sorted(g.law.unique())}
    lc = e6.pivot_table(index=['added_delay', 'arch', 'seed'], columns='law', values='att_rms_roll')
    if 'INDIM' in lc:
        S['E6X']['INDI_vs_INDIM'] = {f'{d * 1000:.0f}': boot_ratio_ci(lc.xs(d, level=0).INDI, lc.xs(d, level=0).INDIM)
                                     for d in sorted(e6.added_delay.unique())}
    lp = e6.pivot_table(index=['added_delay', 'arch', 'seed'], columns='law', values='att_rms_pitch')
    S['E6X']['pitch_INDI_vs_PID_60'] = boot_ratio_ci(lp.xs(0.06, level=0).INDI, lp.xs(0.06, level=0).PID)
    S['E6X']['unstable_by_law'] = {lw: int(e6[e6.law == lw].unstable.sum()) for lw in e6.law.unique()}
    T.append('\n## Table E6X — RMS roll / pitch error (°) by law (SMART-FW)\n')
    T.append('| Delay (ms) | ' + ' | '.join(f'{lw} roll | {lw} pitch' for lw in sorted(e6.law.unique())) + ' |')
    T.append('|---|' + '---|---|' * len(e6.law.unique()))
    for d in ('0', '20', '40', '60'):
        r = S['E6X'][d]
        T.append(f'| {d} | ' + ' | '.join(f"{r[f'SMART_{lw}']['roll']:.2f} | {r[f'SMART_{lw}']['pitch']:.2f}" for lw in sorted(e6.law.unique())) + ' |')
    # E7A : INDI adaptative
    p7 = os.path.join(rd, 'E7A_adaptive.csv')
    if os.path.exists(p7):
        e7a = pd.read_csv(p7)
        S['E7A'] = {}
        for (i, ef, wd), g in e7a.groupby(['plant_inertia', 'plant_eff', 'wind']):
            S['E7A'][f'i{i}_e{ef}_{wd}'] = dict(theta_roll=float(g.theta_roll.mean()), theta_roll_sd=float(g.theta_roll.std(ddof=1)),
                                                theta_pitch=float(g.theta_pitch.mean()), theta_pitch_sd=float(g.theta_pitch.std(ddof=1)),
                                                true=ef / i, rms_roll=float(g.att_rms_roll.mean()), unstable=int(g.unstable.sum()))
    # E9 : bus saturé et élevon figé
    p9 = os.path.join(rd, 'E9_bus_actuator.csv')
    if os.path.exists(p9):
        e9 = pd.read_csv(p9)
        S['E9'] = {}
        T.append('\n## Table E9 — Babbling node on the bus (SMART-FW) and stuck elevon\n')
        T.append('| Fault | Phase | Law | n | Loss of control (%) | Induced unsafe (%) | Deviation within 10 s, mean (max) (°) | Altitude change (m) |')
        T.append('|---|---|---|---|---|---|---|---|')
        for (f, ar, b), g in e9.groupby(['fault', 'arch', 'block']):
            key = f'{f}_{ar}' + (f'_{b:g}' if f == 'BABBLE' else '')
            S['E9'][key] = dict(n=int(len(g)), unstable=float(g.unstable.mean()), unsafe=float(g.unsafe_induced.mean()),
                                dev10_mean=float(g.dev_10s_deg.mean()), dev10_max=float(g.dev_10s_deg.max()),
                                dh=float(g.dh_10s.mean()), detect_ms=float(g.detect_ms.mean()))
            for (ph, lw), gg in g.groupby(['profile', 'law']):
                S['E9'][f'{key}_{ph}_{lw}'] = dict(n=int(len(gg)), unstable=float(gg.unstable.mean()), dev10_mean=float(gg.dev_10s_deg.mean()),
                                                   dev10_max=float(gg.dev_10s_deg.max()), unsafe=float(gg.unsafe_induced.mean()))
                T.append(f"| {key} | {ph} | {lw} | {len(gg)} | {gg.unstable.mean() * 100:.0f} | {gg.unsafe_induced.mean() * 100:.0f} | "
                         f"{gg.dev_10s_deg.mean():.2f} ({gg.dev_10s_deg.max():.2f}) | {gg.dh_10s.mean():.1f} |")


def holm(pvals):
    """Correction de Holm–Bonferroni : {nom: p} -> {nom: p ajusté}."""
    items = sorted(pvals.items(), key=lambda kv: kv[1])
    m, run_max, out = len(items), 0.0, {}
    for i, (k, p) in enumerate(items):
        run_max = max(run_max, min(1.0, (m - i) * p))
        out[k] = run_max
    return out


def mde_paired(d, power=0.8, alpha=0.05):
    """Plus petit écart moyen détectable (test t apparié bilatéral) pour la dispersion observée des différences d."""
    d = np.asarray(d, float)
    n = len(d)
    return float((stats.t.ppf(1 - alpha / 2, n - 1) + stats.t.ppf(power, n - 1)) * d.std(ddof=1) / math.sqrt(n))


def v8_sections(S, T, rd, fd, version):
    """Ajouts V8 : A1 redondant (E10), gardien de bus (E9B), marges sur l'enveloppe et fraction consommée,
    correction de Holm, puissance, figures 6 (tangage, INDI-M), 9 (marges) et 10 (nouvelles pannes)."""
    # ---- E10 : panne de A1
    e10 = pd.read_csv(os.path.join(rd, 'E10_a1_failover.csv'))
    e10['failover'] = e10.failover.fillna('none')
    S['E10'] = {}
    T.append('\n## Table E10 — Attitude-agent (A1) failure: no backup, hot-standby A1\' on heartbeat, on command frames\n')
    T.append('| Failover | Phase | n | Detection (ms) | Switch-over (ms) | Loss of control (%) | Induced unsafe (%) | Deviation before switch-over, mean (max) (°) | Deviation within 10 s, max (°) |')
    T.append('|---|---|---|---|---|---|---|---|---|')
    for fo, g in e10.groupby('failover'):
        S['E10'][fo] = dict(n=int(len(g)), unstable=float(g.unstable.mean()), unsafe=float(g.unsafe_induced.mean()),
                            det_mean=float(g.detect_ms.mean()), det_max=float(g.detect_ms.max()),
                            rec_mean=float(g.reconf_ms.mean()), rec_max=float(g.reconf_ms.max()),
                            dev_pre_mean=float(g.dev_pre_deg.mean()), dev_pre_max=float(g.dev_pre_deg.max()),
                            dev10_mean=float(g.dev_10s_deg.mean()), dev10_max=float(g.dev_10s_deg.max()),
                            **{f'unstable_{ph}': float(g[g.profile == ph].unstable.mean()) for ph in ('cruise', 'turn', 'doublet')},
                            **{f'dev10_max_{ph}': float(g[g.profile == ph].dev_10s_deg.max()) for ph in ('cruise', 'turn', 'doublet')})
        for ph, gg in g.groupby('profile'):
            T.append(f"| {fo} | {ph} | {len(gg)} | {gg.detect_ms.mean():.1f} | {gg.reconf_ms.mean():.1f} | {gg.unstable.mean() * 100:.0f} | "
                     f"{gg.unsafe_induced.mean() * 100:.0f} | {gg.dev_pre_deg.mean():.3f} ({gg.dev_pre_deg.max():.3f}) | {gg.dev_10s_deg.max():.2f} |")
    # ---- E9B : gardien de bus
    e9b = pd.read_csv(os.path.join(rd, 'E9B_bus_guardian.csv'))
    S['E9B'] = {}
    T.append('\n## Table E9B — Babbling node cut by a bus guardian (SMART-FW; three phases and two laws pooled)\n')
    T.append('| Guardian delay (ms) | Babbling duration (s) | n | Loss of control (%) | Deviation within 10 s, mean (max) (°) | A1 safe mode entered (%) |')
    T.append('|---|---|---|---|---|---|')
    for (gd, b), g in e9b.groupby(['guard', 'block']):
        key = f'g{gd * 1000:g}_{b:g}'
        S['E9B'][key] = dict(n=int(len(g)), unstable=float(g.unstable.mean()), dev10_mean=float(g.dev_10s_deg.mean()),
                             dev10_max=float(g.dev_10s_deg.max()), detect_ms=float(g.detect_ms.mean()), dh=float(g.dh_10s.mean()))
        T.append(f"| {gd * 1000:g} | {b:g} | {len(g)} | {g.unstable.mean() * 100:.0f} | {g.dev_10s_deg.mean():.3f} ({g.dev_10s_deg.max():.3f}) | 0 |")
    for gd, g in e9b.groupby('guard'):
        S['E9B'][f'g{gd * 1000:g}'] = dict(n=int(len(g)), unstable=float(g.unstable.mean()), dev10_max=float(g.dev_10s_deg.max()),
                                           dev10_mean=float(g.dev_10s_deg.mean()))
    # ---- marges sur l'enveloppe et fraction de marge consommée
    M = S.get('MARG', {})
    env = M.get('envelope', {})
    if env:
        S['ENV'] = {}
        for ax in ('roll', 'pitch'):
            for lw in ('PID', 'INDI'):
                dm = {V: r[ax][lw]['delay_margin_ms'] for V, r in env.items() if float(V) <= 20}
                vmin = min(dm, key=dm.get)
                S['ENV'][f'{ax}_{lw}'] = dict(min_ms=float(dm[vmin]), at_V=float(vmin), max_ms=float(max(dm.values())))
        dmin = min(v['min_ms'] for v in S['ENV'].values())
        S['ENV']['min_ms'] = dmin
        S['ENV']['PID_min_ms'] = min(S['ENV']['roll_PID']['min_ms'], S['ENV']['pitch_PID']['min_ms'])
        S['ENV']['INDI_min_ms'] = min(S['ENV']['roll_INDI']['min_ms'], S['ENV']['pitch_INDI']['min_ms'])
        T.append('\n## Table ENV — Delay margin (ms) of the rate loops over the flight envelope\n')
        T.append('| Airspeed (m/s) | Roll PID | Roll INDI | Pitch PID | Pitch INDI |')
        T.append('|---|---|---|---|---|')
        for V, r in env.items():
            T.append(f"| {V} | {r['roll']['PID']['delay_margin_ms']:.0f} | {r['roll']['INDI']['delay_margin_ms']:.0f} | "
                     f"{r['pitch']['PID']['delay_margin_ms']:.0f} | {r['pitch']['INDI']['delay_margin_ms']:.0f} |")
        # fraction de la marge consommée par le 99e centile (et par le maximum en rafales de télémétrie)
        frac = {}
        for ar in ('REF', 'PART', 'SMART'):
            p99 = S['E1'][f'{ar}_INDI']['p99']
            frac[ar] = dict(p99_ms=p99, frac_x8=p99 / S['ENV']['INDI_min_ms'],
                            frac_100=p99 / (math.radians(45.0) / 100.0 * 1e3))
        frac['REF_burst_max'] = dict(p99_ms=S['E2']['REF_burst16k']['max'], frac_x8=S['E2']['REF_burst16k']['max'] / S['ENV']['INDI_min_ms'],
                                     frac_100=S['E2']['REF_burst16k']['max'] / (math.radians(45.0) / 100.0 * 1e3))
        frac['dm_100_ms'] = math.radians(45.0) / 100.0 * 1e3
        S['FRAC'] = frac
    # ---- corrections pour comparaisons multiples (famille des tests confirmatoires) et puissance
    e8 = pd.read_csv(os.path.join(rd, 'E8_partitioned.csv'))
    lr_, ls_ = e8[(e8.arch == 'REF') & (e8.fault == 'HW')], e8[(e8.arch == 'SMART') & (e8.fault == 'A3')]
    p7 = stats.fisher_exact([[int(lr_.unstable.sum()), int((~lr_.unstable).sum())], [int(ls_.unstable.sum()), int((~ls_.unstable).sum())]]).pvalue
    e5 = pd.read_csv(os.path.join(rd, 'E5_software_fault.csv'))
    r5 = e5[(e5.arch == 'REF') & (e5.block >= 0.2) & (e5.profile == 'doublet')]
    s5 = e5[(e5.arch == 'SMART') & (e5.profile == 'doublet')]
    p6 = stats.mannwhitneyu(r5.dev_10s_deg, s5.dev_10s_deg, alternative='greater').pvalue
    fam = {'H2_PID': S['E1']['H2_PID']['jitter']['p'], 'H2_INDI': S['E1']['H2_INDI']['jitter']['p'],
           'H4_TOST': S['EFF']['H4_tost']['p'], 'H5_INDI': S['E6']['H5_INDI']['wilcoxon_p'], 'H6': float(p6), 'H7': float(p7)}
    S['HOLM'] = dict(raw=fam, adjusted=holm(fam), m=len(fam), max_adjusted=max(holm(fam).values()),
                     H6_n=(int(len(r5)), int(len(s5))), H7_counts=(int(lr_.unstable.sum()), int(len(lr_)), int(ls_.unstable.sum()), int(len(ls_))))
    e2 = pd.read_csv(os.path.join(rd, 'E2_timing_load.csv'))
    g = e2[(~e2.burst) & (e2.arch == 'SMART')]
    lr = stats.linregress(g.tel_Bps / 1000.0, g['mean'])
    S['HOLM']['H1_slope_ci_us'] = [float((lr.slope - 1.96 * lr.stderr) * 1000), float((lr.slope + 1.96 * lr.stderr) * 1000)]
    e4 = pd.read_csv(os.path.join(rd, 'E4_tracking.csv'))
    cells = []
    for _, gg in e4.groupby(['profile', 'wind', 'law']):
        piv = gg.pivot(index='seed', columns='arch', values='xte_mean')
        cells.append(mde_paired(np.log(piv.SMART / piv.REF)))
    e6 = pd.read_csv(os.path.join(rd, 'E6_delay.csv'))
    piv6 = e6[e6.law == 'INDI'].pivot_table(index=['added_delay', 'seed'], columns='arch', values='att_rms_roll')
    S['POWER'] = dict(E4_cell_mde_pct=float(100 * (math.exp(np.median(cells)) - 1)), E4_cell_mde_pct_max=float(100 * (math.exp(max(cells)) - 1)),
                      E6_cell_mde_deg=float(np.median([mde_paired(piv6.xs(d, level=0).SMART - piv6.xs(d, level=0).REF) for d in sorted(e6.added_delay.unique())])),
                      zero_of_60_upper_pct=float(100 * (1 - 0.05 ** (1 / 60))), zero_of_120_upper_pct=float(100 * (1 - 0.05 ** (1 / 120))))
    # ---- figure 6 (nouvelle) : roulis et tangage, PID, INDI, INDI-M
    fig, axs = plt.subplots(1, 2, figsize=(6.5, 3.2), sharex=True)
    x = np.array(sorted(e6.added_delay.unique())) * 1000
    for ax, var, ttl in ((axs[0], 'att_rms_roll', 'Roll'), (axs[1], 'att_rms_pitch', 'Pitch')):
        for lw, ls in (('PID', '--'), ('INDI', '-'), ('INDIM', ':')):
            for ar in ('REF', 'SMART'):
                gg = e6[(e6.arch == ar) & (e6.law == lw)].groupby('added_delay')[var]
                if not len(gg):
                    continue
                m, ci = gg.mean().values, 1.96 * gg.std(ddof=1).values / np.sqrt(gg.count().values)
                ax.plot(x, m, ls, color=COL[ar], marker='o', ms=2.5, lw=1.6, label=f"{LAB[ar] if ar == 'SMART' else 'Reference'}, {'INDI-M' if lw == 'INDIM' else lw}")
                ax.fill_between(x, m - ci, m + ci, color=COL[ar], alpha=0.10, lw=0)
        ax.set_title(ttl, fontsize=9)
        ax.set_xlabel('Added delay (ms)')
        ax.set_ylim(bottom=0)
    if 'MARG' in S:
        axs[1].axvline(S['MARG']['pitch']['INDI']['delay_margin_ms'], color='#a3a29b', lw=1, ls='-.')
        axs[1].annotate('INDI pitch\ndelay margin', (S['MARG']['pitch']['INDI']['delay_margin_ms'], axs[1].get_ylim()[1] * 0.92), fontsize=7, color='#52514c', ha='right')
    axs[0].set_ylabel('RMS tracking error (°)')
    h_, l_ = axs[0].get_legend_handles_labels()
    fig.legend(h_, l_, frameon=False, ncol=3, loc='lower center', bbox_to_anchor=(0.5, 0.0))
    fig._rect = (0, 0.17, 1, 1)
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig6_delay_sensitivity.{ext}'), dpi=300)
    plt.close(fig)
    # ---- figure 9 : marge de retard sur l'enveloppe et fraction consommée
    if env:
        fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.7), gridspec_kw=dict(width_ratios=[1.3, 1]))
        Vs = [float(V) for V in env]
        for (ax_, lw), (c, ls) in zip([(a_, l_) for a_ in ('roll', 'pitch') for l_ in ('PID', 'INDI')],
                                      [('#52514c', '--'), ('#52514c', '-'), ('#8a5cc2', '--'), ('#8a5cc2', '-')]):
            axs[0].plot(Vs, [env[V][ax_][lw]['delay_margin_ms'] for V in env], ls, color=c, marker='o', ms=3, lw=1.5, label=f'{ax_.capitalize()}, {lw}')
        for ar in ('REF', 'SMART'):
            axs[0].axhline(S['E1'][f'{ar}_INDI']['p99'], color=COL[ar], lw=1.2, label=f"P99 latency, {'reference' if ar == 'REF' else 'SMART-FW'}")
        axs[0].set_yscale('log')
        axs[0].set_xlabel('Airspeed (m/s)')
        axs[0].set_ylabel('Delay margin (ms, log scale)')
        axs[0].legend(frameon=False, fontsize=6.3, ncol=2, loc='upper left')
        labs = ['Reference', 'Partitioned', 'SMART-FW', 'Reference,\nburst max']
        keys = ['REF', 'PART', 'SMART', 'REF_burst_max']
        xx = np.arange(len(keys))
        axs[1].bar(xx - 0.2, [100 * frac[k]['frac_x8'] for k in keys], 0.4, color='#52514c', label='X8 (min. INDI margin)')
        axs[1].bar(xx + 0.2, [100 * frac[k]['frac_100'] for k in keys], 0.4, color='#a3a29b', label='100 rad/s loop, 45° margin')
        axs[1].set_xticks(xx, labs, fontsize=6.5)
        axs[1].set_ylabel('Delay margin consumed (%)')
        axs[1].legend(frameon=False, fontsize=6.5)
        fig.tight_layout()
        for ext in ('svg', 'pdf', 'png'):
            fig.savefig(os.path.join(fd, f'fig9_margins.{ext}'), dpi=300)
        plt.close(fig)
    # ---- figure 10 : chronogrammes des nouvelles pannes (écart contrefactuel)
    if version < 9:
        def dev_series(**kw):
            r = run(series=True, **kw)
            kw0 = dict(kw)
            kw0['fault'] = None
            r0 = run(series=True, **kw0)
            s, s0 = r['series'], r0['series']
            n = min(len(s), len(s0))
            return s[:n, 0] - r['t_f_cf'], np.degrees(np.maximum(np.abs(s[:n, 1] - s0[:n, 1]), np.abs(s[:n, 2] - s0[:n, 2])))
        fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.7))
        for fo, c, lab in ((None, '#eb6834', 'No backup'), ('hb', '#8a5cc2', "A1' on heartbeat"), ('fast', '#2a78d6', "A1' on command frames")):
            t_, d_ = dev_series(arch='SMART', law='PID', profile='doublet', wind='moderate', seed=9001, duration=30.0, fault='A1', failover=fo, design='V2')
            sel = (t_ > -0.2) & (t_ < 3.0)
            axs[0].plot(t_[sel], d_[sel], color=c, lw=1.4, label=lab)
        axs[0].set_yscale('symlog', linthresh=0.1)
        axs[0].set_xlabel('Time from A1 failure (s)')
        axs[0].set_ylabel('Failure-induced deviation (°)')
        axs[0].set_title('Attitude-agent failure, manoeuvre', fontsize=8.5)
        axs[0].legend(frameon=False, fontsize=6.5)
        for gd, c, lab in ((None, '#eb6834', 'No guardian'), (0.0025, '#2a78d6', 'Guardian, 2.5 ms')):
            t_, d_ = dev_series(arch='SMART', law='PID', profile='doublet', wind='moderate', seed=7001, duration=30.0, fault='BABBLE', block=1.0, guard=gd, design='V2')
            sel = (t_ > -0.2) & (t_ < 6.0)
            axs[1].plot(t_[sel], d_[sel], color=c, lw=1.4, label=lab)
        axs[1].axvspan(0, 1.0, color='#e4e3dd', alpha=0.6, lw=0)
        axs[1].set_yscale('symlog', linthresh=0.1)
        axs[1].set_xlabel('Time from bus saturation (s)')
        axs[1].set_title('Babbling node for 1 s, manoeuvre', fontsize=8.5)
        axs[1].legend(frameon=False, fontsize=6.5)
        fig.tight_layout()
        for ext in ('svg', 'pdf', 'png'):
            fig.savefig(os.path.join(fd, f'fig10_redundancy_guardian.{ext}'), dpi=300)
        plt.close(fig)


def v9_sections(S, T, rd, fd, version):
    """Ajouts V9 : A1' dissimilaire (E10D), réallocation après élevon figé (E11), contrôle croisé A3/A1 (E12, E12F),
    INDI-SM (E6SM, E7SM), budgets de retard par lien (échelles de temps), journaux PX4."""
    def pooled(g):
        return dict(n=int(len(g)), unstable=float(g.unstable.mean()), unsafe=float(g.unsafe_induced.mean()) if 'unsafe_induced' in g else float('nan'),
                    dev10_mean=float(g.dev_10s_deg.mean()), dev10_max=float(g.dev_10s_deg.max()),
                    **{f'unstable_{ph}': float(g[g.profile == ph].unstable.mean()) for ph in ('cruise', 'turn', 'doublet')})
    # E10D
    d = pd.read_csv(os.path.join(rd, 'E10D_dissimilar.csv'))
    S['E10D'] = {lb: dict(**pooled(g), **{f'dev10_max_{ph}': float(g[g.profile == ph].dev_10s_deg.max()) for ph in ('cruise', 'turn', 'doublet')},
                          **{f'dev10_mean_{ph}': float(g[g.profile == ph].dev_10s_deg.mean()) for ph in ('cruise', 'turn', 'doublet')})
                 for lb, g in d.groupby('law_backup')}
    # E11
    e11 = pd.read_csv(os.path.join(rd, 'E11_elevon_realloc.csv'))
    e11['realloc'] = e11.realloc.fillna(-1)
    S['E11'] = {}
    T.append('\n## Table E11 — Stuck left elevon, SMART-FW: without and with reallocation (detection 0.25 s)\n')
    T.append('| Reallocation | Law | Phase | n | Loss of control (%) | Deviation within 10 s, mean (max) (°) | Altitude change (m) |')
    T.append('|---|---|---|---|---|---|---|')
    for (rl, lw), g in e11.groupby(['realloc', 'law']):
        key = f"{'none' if rl < 0 else 'realloc'}_{lw}"
        S['E11'][key] = dict(**pooled(g), dh=float(g.dh_10s.mean()))
        for ph, gg in g.groupby('profile'):
            T.append(f"| {'no' if rl < 0 else 'yes'} | {lw} | {ph} | {len(gg)} | {gg.unstable.mean() * 100:.0f} | {gg.dev_10s_deg.mean():.1f} ({gg.dev_10s_deg.max():.1f}) | {gg.dh_10s.mean():.1f} |")
    for rl, g in e11.groupby('realloc'):
        S['E11']['none' if rl < 0 else 'realloc'] = pooled(g)
    a_, b_ = e11[e11.realloc < 0], e11[e11.realloc >= 0]
    S['E11']['fisher_p'] = float(stats.fisher_exact([[int(a_.unstable.sum()), int((~a_.unstable).sum())], [int(b_.unstable.sum()), int((~b_.unstable).sum())]]).pvalue)
    # E12 et E12F
    e12 = pd.read_csv(os.path.join(rd, 'E12_sensor_crosscheck.csv'))
    S['E12'] = {}
    T.append('\n## Table E12 — Drift of the attitude estimated by A3 (IMU fault), SMART-FW, without and with cross-check by A1\n')
    T.append('| Drift (°/s) | Cross-check | n | Detection (ms), mean (max) | Loss of control (%) | Deviation within 10 s, mean (max) (°) |')
    T.append('|---|---|---|---|---|---|')
    for (b, xc), g in e12.groupby(['block', 'crosscheck']):
        key = f"{b:g}_{'xc' if xc else 'no'}"
        S['E12'][key] = dict(**pooled(g), det_mean=float(g.detect_ms.mean()), det_max=float(g.detect_ms.max()),
                             detected=float(g.detect_ms.notna().mean()))
        T.append(f"| {b:g} | {'yes' if xc else 'no'} | {len(g)} | {g.detect_ms.mean():.0f} ({g.detect_ms.max():.0f}) | {g.unstable.mean() * 100:.0f} | {g.dev_10s_deg.mean():.1f} ({g.dev_10s_deg.max():.1f}) |")
    for xc, g in e12.groupby('crosscheck'):
        S['E12']['xc' if xc else 'no'] = pooled(g)
    e12f = pd.read_csv(os.path.join(rd, 'E12F_false_alarms.csv'))
    S['E12F'] = dict(n=int(len(e12f)), false_alarms=int(e12f.xc_false_alarm.sum()), xc_max_deg=float(e12f.xc_max_deg.max()),
                     xc_thr_deg=2.0, hours=float(e12f.t_end.sum() / 3600.0),
                     upper95_pct=float(100 * (1 - 0.05 ** (1 / len(e12f)))) if e12f.xc_false_alarm.sum() == 0 else float('nan'))
    # INDI-SM
    e6sm = pd.read_csv(os.path.join(rd, 'E6SM_delay.csv'))
    e6 = pd.read_csv(os.path.join(rd, 'E6_delay.csv'))
    S['E6SM'] = {}
    for dl in (0.0, 0.04, 0.06):
        a1 = e6sm[(e6sm.arch == 'SMART') & np.isclose(e6sm.added_delay, dl)].sort_values('seed')
        b1 = e6[(e6.arch == 'SMART') & (e6.law == 'INDI') & np.isclose(e6.added_delay, dl)].sort_values('seed')
        c1 = e6[(e6.arch == 'SMART') & (e6.law == 'PID') & np.isclose(e6.added_delay, dl)].sort_values('seed')
        S['E6SM'][f'{dl * 1000:.0f}'] = dict(roll=float(a1.att_rms_roll.mean()), pitch=float(a1.att_rms_pitch.mean()),
                                              ratio_INDI=boot_ratio_ci(a1.att_rms_roll.values, b1.att_rms_roll.values),
                                              ratio_PID=boot_ratio_ci(a1.att_rms_roll.values, c1.att_rms_roll.values))
    S['E6SM']['unstable'] = int(e6sm.unstable.sum())
    e7sm = pd.read_csv(os.path.join(rd, 'E7SM_model_mismatch.csv'))
    e7 = pd.read_csv(os.path.join(rd, 'E7_model_mismatch.csv'))
    g7 = e7[(e7.arch == 'SMART') & (e7.profile == 'rectangle')]
    S['E7SM'] = dict(unstable_rect=int(e7sm[e7sm.profile == 'rectangle'].unstable.sum()), n_rect=int((e7sm.profile == 'rectangle').sum()),
                     unstable_rect_INDI=int(g7[g7.law == 'INDI'].unstable.sum()), unstable_rect_PID=int(g7[g7.law == 'PID'].unstable.sum()),
                     unstable_e07=int(e7sm[(e7sm.profile == 'rectangle') & np.isclose(e7sm.plant_eff, 0.7)].unstable.sum()))
    dsm = e7sm[e7sm.profile == 'doublet']
    nom = dsm[np.isclose(dsm.plant_inertia, 1.0) & np.isclose(dsm.plant_eff, 1.0)].att_rms_roll.mean()
    S['E7SM']['nominal_roll'] = float(nom)
    S['E7SM']['worst_increase'] = float(dsm.groupby(['plant_inertia', 'plant_eff']).att_rms_roll.mean().max() / nom - 1)
    d7 = e7[(e7.arch == 'SMART') & (e7.profile == 'doublet') & (e7.law == 'INDI')]
    mm = dsm.merge(d7, on=['plant_inertia', 'plant_eff', 'seed'], suffixes=('_sm', '_indi'))
    mm = mm[~(np.isclose(mm.plant_inertia, 1.0) & np.isclose(mm.plant_eff, 1.0))]
    S['E7SM']['ratio_mismatch_vs_INDI'] = boot_ratio_ci(mm.att_rms_roll_sm.values, mm.att_rms_roll_indi.values)
    # budgets de retard par lien (échelles de temps) : 10 % de la plus petite marge de la boucle fermée par le lien
    M = S['MARG']
    ts = M['timescales']
    links = {}
    links['rate'] = dict(margin_ms=S['ENV']['INDI_min_ms'], REF=S['E1']['REF_INDI']['p99'], PART=S['E1']['PART_INDI']['p99'],
                         SMART=S['E1']['SMART_INDI']['p99'])
    links['angle'] = dict(margin_ms=min(v['delay_margin_ms'] for k, v in ts.items() if k.startswith('angle')),
                          REF=0.0025 * 1e3, PART=0.0025 * 1e3, SMART=S['BUS']['8000']['age_max'] if '8000' in S['BUS'] else S['BUS'][8000]['age_max'])
    links['guidance'] = dict(margin_ms=ts['guidance_L1']['delay_margin_ms'], REF=S['AGE']['ref_guidance_ms'], PART=S['AGE']['ref_guidance_ms'],
                             SMART=S['AGE']['smart_guidance_ms'])
    for k, v in links.items():
        v['budget_ms'] = 0.1 * v['margin_ms']
        v['use_SMART_pct'] = 100 * v['SMART'] / v['budget_ms']
        v['use_REF_pct'] = 100 * v['REF'] / v['budget_ms']
    S['LINKS'] = links
    S['LINKS']['angle_wc_max'] = max(v['wc'] for k, v in ts.items() if k.startswith('angle'))
    S['LINKS']['angle_wc_min'] = min(v['wc'] for k, v in ts.items() if k.startswith('angle'))
    S['LINKS']['guidance_wc'] = ts['guidance_L1']['wc']
    S['LINKS']['weakly_hard_cycles'] = int(round(100 / 2.5))  # E5 : 100 ms de cycles manqués consécutifs restent sous 5°
    # journaux PX4
    pp = os.path.join(rd, 'PX4_latency.csv')
    if os.path.exists(pp):
        px = pd.read_csv(pp)
        S['PX4'] = dict(n_logs=int(len(px)), n_hw=int(px.sys_hw.nunique()), hw=sorted(px.sys_hw.dropna().unique().tolist()),
                        p50_median=float(px.p50.median()), p99_median=float(px.p99.median()), p99_q90=float(px.p99.quantile(0.9)),
                        p99_max=float(px.p99.max()), jitter_median=float(px.jitter.median()), jitter_max=float(px.jitter.max()),
                        samples=int(px.n.sum()))
        if 'out_p99' in px:
            S['PX4'].update(out_p50_median=float(px.out_p50.median()), out_p99_median=float(px.out_p99.median()))
        S['PX4']['ref_model_h743_p99'] = float(S.get('V6REF', {}).get('p99', float('nan')))
    # figure : calibration sur journaux PX4 (latence par journal, comparée aux modèles aux temps H743)
    if 'PX4' in S:
        px = pd.read_csv(pp).sort_values('p99')
        fig, ax = plt.subplots(figsize=(6.5, 2.6))
        xx = np.arange(len(px))
        ax.vlines(xx, px.p50, px.p99, color='#a3a29b', lw=1.2)
        ax.scatter(xx, px.p50, s=10, color='#52514c', label='PX4 log: P50')
        ax.scatter(xx, px.p99, s=12, color='#1a1a19', marker='^', label='PX4 log: P99')
        if 'H743' in S:
            for ar, ls in (('REF', '-'), ('PART', '--')):
                ax.axhline(S['H743'][ar]['p99'], color=COL[ar], lw=1.4, ls=ls, label=f"Model P99 (Cortex-M7), {'reference' if ar == 'REF' else 'partitioned'}")
        ax.set_yscale('log')
        ax.set_xlabel(f"Public PX4 fixed-wing flight logs on STM32H7 boards, sorted by P99 (n = {len(px)})")
        ax.set_ylabel('Gyro sample to servo\nset-point latency (ms)')
        ax.set_xticks([])
        ax.legend(frameon=False, fontsize=6.5, ncol=2)
        fig.tight_layout()
        for ext in ('svg', 'pdf', 'png'):
            fig.savefig(os.path.join(fd, f'fig11_px4_calibration.{ext}'), dpi=300)
        plt.close(fig)
    # figure : chronogrammes de quatre pannes (écart contrefactuel)
    def dev_series(**kw):
        r = run(series=True, **kw)
        kw0 = dict(kw)
        kw0['fault'] = None
        r0 = run(series=True, **kw0)
        s_, s0 = r['series'], r0['series']
        n = min(len(s_), len(s0))
        return s_[:n, 0] - r['t_f_cf'], np.degrees(np.maximum(np.abs(s_[:n, 1] - s0[:n, 1]), np.abs(s_[:n, 2] - s0[:n, 2])))
    fig, axs = plt.subplots(2, 2, figsize=(6.5, 4.8))
    panels = [
        (axs[0, 0], 'Navigation agent (A3) lost, turn', [(dict(fault='A3', profile='turn', seed=1001), '#2a78d6', 'SMART-FW, gyro backup')], 8.0),
        (axs[0, 1], 'Attitude agent (A1) silent, manoeuvre', [(dict(fault='A1', profile='doublet', seed=9001), '#eb6834', 'No backup'),
                                                              (dict(fault='A1', profile='doublet', seed=9001, failover='hb'), '#8a5cc2', "A1' on heartbeat"),
                                                              (dict(fault='A1', profile='doublet', seed=9001, failover='fast'), '#2a78d6', "A1' on command frames")], 3.0),
        (axs[1, 0], 'Babbling node for 1 s, manoeuvre', [(dict(fault='BABBLE', profile='doublet', seed=7001, block=1.0), '#eb6834', 'No guardian'),
                                                         (dict(fault='BABBLE', profile='doublet', seed=7001, block=1.0, guard=0.0025), '#2a78d6', 'Guardian 2.5 ms')], 6.0),
        (axs[1, 1], 'A3 attitude drift 5°/s, manoeuvre', [(dict(fault='IMU3', profile='doublet', seed=10001, block=5.0), '#eb6834', 'No cross-check'),
                                                          (dict(fault='IMU3', profile='doublet', seed=10001, block=5.0, crosscheck=True), '#2a78d6', 'Cross-check by A1')], 8.0)]
    for ax, ttl, cases, tmax in panels:
        for kw, c, lab in cases:
            t_, d_ = dev_series(arch='SMART', law='PID', wind='moderate', duration=30.0, design='V2', cf_backup=True, **kw)
            sel = (t_ > -0.2) & (t_ < tmax)
            ax.plot(t_[sel], d_[sel], color=c, lw=1.3, label=lab)
        ax.set_yscale('symlog', linthresh=0.1)
        ax.set_title(ttl, fontsize=8.5)
        ax.legend(frameon=False)
    for ax in axs[1]:
        ax.set_xlabel('Time from fault (s)')
    for ax in axs[:, 0]:
        ax.set_ylabel('Fault-induced deviation (°)')
    fig.tight_layout()
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig4_fault_timelines.{ext}'), dpi=300)
    plt.close(fig)
    # figure 9 (V9) : marges sur l'enveloppe et budget de retard par lien
    env = M['envelope']
    fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.8), gridspec_kw=dict(width_ratios=[1.15, 1]))
    Vs = [float(V) for V in env]
    for (ax_, lw), (c, ls) in zip([(a_, l_) for a_ in ('roll', 'pitch') for l_ in ('PID', 'INDI')],
                                  [('#52514c', '--'), ('#52514c', '-'), ('#8a5cc2', '--'), ('#8a5cc2', '-')]):
        axs[0].plot(Vs, [env[V][ax_][lw]['delay_margin_ms'] for V in env], ls, color=c, marker='o', ms=3, lw=1.5, label=f'{ax_.capitalize()}, {lw}')
    axs[0].set_yscale('log')
    axs[0].set_xlabel('Airspeed (m/s)')
    axs[0].set_ylabel('Rate-loop delay margin (ms)')
    axs[0].legend(frameon=False, fontsize=6.5, ncol=2, loc='upper left')
    names = ['rate', 'angle', 'guidance']
    xx = np.arange(3)
    axs[1].bar(xx, [links[k]['budget_ms'] for k in names], 0.6, color='#e4e3dd', edgecolor='#a3a29b', label='Budget (10 % of margin)')
    for ar, mk, dx in (('REF', 's', -0.15), ('PART', '^', 0.0), ('SMART', 'o', 0.15)):
        axs[1].scatter(xx + dx, [links[k][ar] for k in names], color=COL[ar], marker=mk, s=22, zorder=3, label=LAB[ar].replace('Single-processor reference', 'Reference'))
    axs[1].set_yscale('log')
    axs[1].set_xticks(xx, ['IMU → A1\n(rate loop)', 'A3 → A1\n(angle loop)', 'A3 → A2 → A1\n(guidance)'], fontsize=6.5)
    axs[1].set_ylabel('Delay / data age (ms)')
    axs[1].legend(frameon=False, ncol=2, loc='upper center', bbox_to_anchor=(0.5, -0.30))
    fig.set_size_inches(6.5, 3.3)
    fig._rect = (0, 0.06, 1, 1)
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig9_margins.{ext}'), dpi=300)
    plt.close(fig)


if __name__ == '__main__':
    main()
