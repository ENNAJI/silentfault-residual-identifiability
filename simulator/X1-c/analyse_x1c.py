"""Statistiques de l'article X1-c (clé TW de results/stats.json) à partir des CSV de twin_campaigns.py.

Usage : python3 analyse_x1c.py
"""
import chemins  # noqa: F401  noyau du simulateur : <racine>/simulation/
import ast
import json
import math
import os

import numpy as np
import pandas as pd
from scipy import stats

HERE = os.path.dirname(os.path.abspath(__file__))
RD = chemins.RES
PHASES = ('cruise', 'turn', 'doublet')


def wilson(k, n, z=1.96):
    if n == 0:
        return float('nan'), float('nan')
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return 100 * (c - h), 100 * (c + h)


def newcombe(k1, n1, k2, n2):
    """Différence de proportions p1 - p2 (points de %) et intervalle de Newcombe (hybride de Wilson), 95 %."""
    l1, u1 = (v / 100 for v in wilson(k1, n1))
    l2, u2 = (v / 100 for v in wilson(k2, n2))
    p1, p2 = k1 / n1, k2 / n2
    d = p1 - p2
    lo = d - math.sqrt((p1 - l1) ** 2 + (u2 - p2) ** 2)
    hi = d + math.sqrt((u1 - p1) ** 2 + (p2 - l2) ** 2)
    return 100 * d, 100 * lo, 100 * hi


def upper0(n):
    return 100 * (1 - 0.05 ** (1 / n)) if n else float('nan')


def twin_on(v):
    return isinstance(v, str) and v.startswith('{')


def main():
    TW = {}
    p1 = os.path.join(RD, 'T1_false_alarms.csv')
    if os.path.exists(p1):
        t1 = pd.read_csv(p1)
        fa = int(t1.twin_false_alarm.sum())
        TW['fa'] = dict(n=int(len(t1)), hours=float(t1.t_end.sum() / 3600), false_alarms=fa, zmax=float(t1.twin_zmax.max()),
                        upper95_pct=upper0(len(t1)) if fa == 0 else float('nan'),
                        by_profile={p: float(g.twin_zmax.max()) for p, g in t1.groupby('profile')})
        if 'twin_zw_roll' in t1:
            TW['fa'].update(zw_roll=float(t1.twin_zw_roll.max()), zw_pitch=float(t1.twin_zw_pitch.max()), zw_fx=float(t1.twin_zw_fx.max()),
                            zw_roll_p95=float(t1.twin_zw_roll.quantile(0.95)))
    p2 = os.path.join(RD, 'T2_detection_reaction.csv')
    if os.path.exists(p2):
        t2 = pd.read_csv(p2)
        t2['tw'] = t2['twin'].apply(twin_on)
        on, off = t2[t2.tw], t2[~t2.tw]
        TW['det'], TW['react'] = {}, {}
        expect = {'MOTOR': 'MOTOR', 'ELEVON': 'ACT', 'EFFLOSS': 'ACT'}
        for f, g in on.groupby('fault'):
            det = g.twin_detect_ms.notna() & (g.twin_detect_ms >= 0)
            k, n = int(det.sum()), len(g)
            lo, hi = wilson(k, n)
            d = g.twin_detect_ms[det]
            TW['det'][f] = dict(n=n, detected=k, detected_pct=100 * k / n, ci_low=lo, ci_high=hi,
                                med_ms=float(d.median()) if k else float('nan'), p95_ms=float(d.quantile(0.95)) if k else float('nan'),
                                within1s_pct=100 * float((g.twin_detect_ms <= 1000).sum()) / n,
                                class_ok_pct=100 * float((g.twin_alarm[det] == expect[f]).mean()) if k else float('nan'))
            for ph, gg in g.groupby('profile'):
                dd = gg.twin_detect_ms[gg.twin_detect_ms.notna() & (gg.twin_detect_ms >= 0)]
                TW['det'][f'{f}_{ph}'] = dict(n=len(gg), detected_pct=100 * len(dd) / len(gg), med_ms=float(dd.median()) if len(dd) else float('nan'))
        for f in ('MOTOR', 'ELEVON', 'EFFLOSS'):
            a, b = off[off.fault == f], on[on.fault == f]
            if not len(a):
                continue
            ua, ub = int(a.unsafe_induced.sum()), int(b.unsafe_induced.sum())
            la, lb = int(a.unstable.sum()), int(b.unstable.sum())
            TW['react'][f] = dict(n=len(a), unsafe_none=ua, unsafe_twin=ub, unstable_none=la, unstable_twin=lb,
                                  unsafe_none_pct=100 * ua / len(a), unsafe_twin_pct=100 * ub / len(b),
                                  unstable_none_pct=100 * la / len(a), unstable_twin_pct=100 * lb / len(b),
                                  p_unsafe=float(stats.fisher_exact([[ua, len(a) - ua], [ub, len(b) - ub]]).pvalue),
                                  p_unstable=float(stats.fisher_exact([[la, len(a) - la], [lb, len(b) - lb]]).pvalue),
                                  dh_none=float(a.dh_10s.mean()), dh_twin=float(b.dh_10s.mean()),
                                  dev10_none=float(a.dev_10s_deg.mean()), dev10_twin=float(b.dev_10s_deg.mean()))
        jam = on[(on.fault == 'ELEVON') & on.twin_L0_err_deg.notna()]
        TW['jam'] = dict(n=int(len(jam)), L0err_med_deg=float(jam.twin_L0_err_deg.abs().median()) if len(jam) else float('nan'),
                         realloc_pct=100 * float((on[on.fault == 'ELEVON'].twin_mode == 'REALLOC').mean()))
        m = TW['react'].get('MOTOR')
        if m:
            TW['motor_summary'] = (f"changed unsafe-flight events from {m['unsafe_none']} to {m['unsafe_twin']} of {m['n']} runs "
                                   f"and loss of control from {m['unstable_none']} to {m['unstable_twin']}")
    p4 = os.path.join(RD, 'T4_effectiveness_update.csv')
    if os.path.exists(p4):
        t4 = pd.read_csv(p4)
        t4['tw'] = t4['twin'].apply(twin_on)
        TW['upd'] = {}
        for i, g in t4.groupby('plant_inertia'):
            a, b = g[~g.tw], g[g.tw]
            TW['upd'][f'i{i:g}'] = dict(n=len(a), div_none=int(a.unstable.sum()), div_twin=int(b.unstable.sum()),
                                        theta_roll=float(b.twin_theta_roll.mean()), theta_pitch=float(b.twin_theta_pitch.mean()),
                                        true=0.7 / i, xte_none=float(a.xte_mean.mean()), xte_twin=float(b.xte_mean.mean()))
        a, b = t4[~t4.tw], t4[t4.tw]
        TW['upd']['div_none'], TW['upd']['div_twin'], TW['upd']['n'] = int(a.unstable.sum()), int(b.unstable.sum()), len(a)
        TW['upd']['p'] = float(stats.fisher_exact([[TW['upd']['div_none'], len(a) - TW['upd']['div_none']],
                                                   [TW['upd']['div_twin'], len(b) - TW['upd']['div_twin']]]).pvalue)
    p5 = os.path.join(RD, 'T5_rollout.csv')
    if os.path.exists(p5):
        t5 = pd.read_csv(p5)
        t5['ro'] = t5['twin'].apply(lambda v: "'rollout': True" in v if isinstance(v, str) else False)
        TW['roll'] = {}
        for ro, g in t5.groupby('ro'):
            TW['roll']['rollout' if ro else 'glide' + ''] = dict(unsafe_cruise_turn=int(g[g.profile != 'doublet'].unsafe_induced.sum()),
                                                            unsafe_doublet=int(g[g.profile == 'doublet'].unsafe_induced.sum()),
                                                            loiter=int((g.twin_mode == 'LOITER').sum()), **dict(n=len(g), unsafe=int(g.unsafe_induced.sum()), unstable=int(g.unstable.sum()),
                                                            dh=float(g.dh_10s.mean()), modes=g.twin_mode.value_counts().to_dict()))
    # ventilations détaillées (analyse des résultats)
    if os.path.exists(p1) and 'twin_zw_roll' in t1:
        TW['fa']['prof'] = {p: dict(roll=float(g.twin_zw_roll.max()), pitch=float(g.twin_zw_pitch.max()), fx=float(g.twin_zw_fx.max()))
                            for p, g in t1.groupby('profile')}
        TW['fa']['wind'] = {w: dict(roll_med=float(g.twin_zw_roll.median()), roll_max=float(g.twin_zw_roll.max()),
                                    fx_med=float(g.twin_zw_fx.median()), fx_max=float(g.twin_zw_fx.max())) for w, g in t1.groupby('wind')}
    if os.path.exists(p2):
        for f, g in on.groupby('fault'):
            d = g[g.twin_detect_ms >= 0]
            TW['det'][f].update(min_ms=float(d.twin_detect_ms.min()), max_ms=float(d.twin_detect_ms.max()),
                                **{f'med_{lw}': float(gg.twin_detect_ms.median()) for lw, gg in d.groupby('law')},
                                **{f'p95_{ph}': float(gg.twin_detect_ms.quantile(0.95)) for ph, gg in d.groupby('profile')})
        for f in ('MOTOR', 'ELEVON', 'EFFLOSS'):
            a, b = off[off.fault == f], on[on.fault == f]
            if len(a):
                TW['react'][f]['ph'] = {ph: dict(unsafe_none=int(a[a.profile == ph].unsafe_induced.sum()),
                                                 unsafe_twin=int(b[b.profile == ph].unsafe_induced.sum()),
                                                 unstable_none=int(a[a.profile == ph].unstable.sum()),
                                                 unstable_twin=int(b[b.profile == ph].unstable.sum()),
                                                 dh_none=float(a[a.profile == ph].dh_10s.mean()), dh_twin=float(b[b.profile == ph].dh_10s.mean()))
                                        for ph in PHASES}
        jj = on[on.fault == 'ELEVON']
        TW['jam'].update(L0err_p90_deg=float(jj.twin_L0_err_deg.abs().quantile(0.9)), L0err_max_deg=float(jj.twin_L0_err_deg.abs().max()),
                         realloc_by_phase={ph: int((jj[jj.profile == ph].twin_mode == 'REALLOC').sum()) for ph in PHASES})
    if os.path.exists(p4):
        for i, g in t4.groupby('plant_inertia'):
            a, b = g[~g.tw], g[g.tw]
            TW['upd'][f'i{i:g}'].update(theta_roll_std=float(b.twin_theta_roll.std()), theta_pitch_std=float(b.twin_theta_pitch.std()),
                                        theta_roll_min=float(b.twin_theta_roll.min()), theta_roll_max=float(b.twin_theta_roll.max()),
                                        t_end_none=float(a.t_end.mean()))
    if os.path.exists(p5):
        for ro, g in t5.groupby('ro'):
            TW['roll']['rollout' if ro else 'glide']['ph'] = {ph: dict(unsafe=int(g[g.profile == ph].unsafe_induced.sum()),
                                                                       dh=float(g[g.profile == ph].dh_10s.mean()),
                                                                       loiter=int((g[g.profile == ph].twin_mode == 'LOITER').sum()))
                                                              for ph in PHASES}
    for f, r in TW.get('react', {}).items():
        r['rd_unsafe'], r['rd_unsafe_lo'], r['rd_unsafe_hi'] = newcombe(r['unsafe_none'], r['n'], r['unsafe_twin'], r['n'])
        r['rd_unstable'], r['rd_unstable_lo'], r['rd_unstable_hi'] = newcombe(r['unstable_none'], r['n'], r['unstable_twin'], r['n'])
    if 'upd' in TW:
        u = TW['upd']
        u['rd'], u['rd_lo'], u['rd_hi'] = newcombe(u['div_none'], u['n'], u['div_twin'], u['n'])
    if 'roll' in TW and 'glide' in TW['roll']:
        g, ro = TW['roll']['glide'], TW['roll']['rollout']
        ro['rd'], ro['rd_lo'], ro['rd_hi'] = newcombe(ro['unsafe'], ro['n'], g['unsafe'], g['n'])
        ro['p'] = float(stats.fisher_exact([[ro['unsafe'], ro['n'] - ro['unsafe']], [g['unsafe'], g['n'] - g['unsafe']]]).pvalue)
        ro['p_s'] = '< 0.001' if ro['p'] < 0.001 else f"= {ro['p']:.3f}"
    if 'fa' in TW:
        TW['fa']['wilson_hi'] = wilson(TW['fa']['false_alarms'], TW['fa']['n'])[1]
    fmtp = lambda p: '< 0.001' if p < 0.001 else f'= {p:.3f}'  # p-valeurs lisibles dans le texte
    for f, r in TW.get('react', {}).items():
        r['p_unsafe_s'], r['p_unstable_s'] = fmtp(r['p_unsafe']), fmtp(r['p_unstable'])
    if 'upd' in TW:
        TW['upd']['p_s'] = fmtp(TW['upd']['p'])
    TW['rt'] = cost()
    S = {}
    sp = os.path.join(RD, 'stats.json')
    if os.path.exists(sp):
        S = json.load(open(sp))
    S['TW'] = TW
    json.dump(S, open(sp, 'w'), indent=1, default=float)
    print(json.dumps(TW, indent=1, default=float)[:3000])


def cost(cyc_op=2.0, cyc_tr=80.0, f_hz=250e6):
    """Coût estimé d'un pas du jumeau et d'une simulation anticipée sur Cortex-M33 (comptage statique des opérations)."""
    import inspect
    import textwrap
    import x8
    import control

    def count(fn):
        tree = ast.parse(textwrap.dedent(inspect.getsource(fn)))
        ar = sum(isinstance(n, (ast.BinOp, ast.UnaryOp)) for n in ast.walk(tree))
        tr = sum(isinstance(n, ast.Call) and getattr(n.func, 'attr', '') in ('sin', 'cos', 'tan', 'atan2', 'asin', 'sqrt', 'exp')
                 for n in ast.walk(tree))
        return ar, tr
    fm, dv, ad, fl = count(x8.forces_moments), count(x8.deriv), count(x8.air_data), count(control.SecondOrderFilter.step)
    deriv = (fm[0] + dv[0] + ad[0], fm[1] + dv[1] + ad[1])            # deriv appelle forces_moments et air_data
    filt = (fl[0] * 4, fl[1])                                          # 4 sous-pas par filtre
    step = (2 * deriv[0] + fm[0] + ad[0] + 8 * filt[0] + 60, 2 * deriv[1] + fm[1] + ad[1])
    us_step = (step[0] * cyc_op + step[1] * cyc_tr) / f_hz * 1e6
    att = count(control.Attitude.step)
    roll_step = (4 * deriv[0] + att[0] + 6 * filt[0], 4 * deriv[1] + att[1])
    ms_roll = 3 * 4000 * (roll_step[0] * cyc_op + roll_step[1] * cyc_tr) / f_hz * 1e3
    return dict(ops_deriv=deriv[0], tr_deriv=deriv[1], ops_step=step[0], tr_step=step[1], us_step=us_step,
                cpu_pct=100 * us_step * 1e-6 * 400, ms_rollout=ms_roll, cyc_op=cyc_op, cyc_tr=cyc_tr)


if __name__ == '__main__':
    main()
