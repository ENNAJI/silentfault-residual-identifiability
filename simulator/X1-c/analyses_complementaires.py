"""Analyses propres aux articles B5, B7 et B8, à partir des résultats publiés X1-c et des campagnes nouvelles.

B7 (information) : contenu informatif de chaque voie de résidu (roulis, tangage, force longitudinale) : rapport entre
  le maximum de la moyenne glissante normalisée en vol avec panne (T2) et son 99e centile en vol sans panne (T1).
B8 (intégration) : temps de réponse CAN FD des trames de vol avec et sans les trames publiées par A7 (alarme sporadique,
  efficacité à 1 Hz), même méthode que l'analyse de A4.
B5 (reproductibilité) : vols sans panne de la campagne I1 à sigma = 0 comparés vol par vol à la campagne T1 publiée.
Sortie : ../../resultats/analyses_complementaires.json
"""
import csv, json, math, os, statistics as st, sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', '..', 'resultats')
PUB = os.path.join(OUT, 'publies')
rd = lambda p: list(csv.DictReader(open(p)))
res = {}

# --- B7 : information par voie
t1, t2 = rd(os.path.join(PUB, 'T1_false_alarms.csv')), rd(os.path.join(PUB, 'T2_detection_reaction.csv'))
ch = ('twin_zw_roll', 'twin_zw_pitch', 'twin_zw_fx')
q99 = {}
for c in ch:
    v = sorted(float(r[c]) for r in t1 if r[c])
    q99[c] = v[int(0.99 * (len(v) - 1))]
b7 = {'fault_free_p99': q99, 'faults': {}}
for f in ('MOTOR', 'ELEVON', 'EFFLOSS'):
    sel = [r for r in t2 if r['fault'] == f and r['twin'] not in ('', 'None')]
    b7['faults'][f] = {c.replace('twin_zw_', ''): dict(median_ratio=st.median(float(r[c]) / q99[c] for r in sel if r[c]),
                                                       frac_above_p99=sum(float(r[c]) > q99[c] for r in sel if r[c]) / len(sel))
                       for c in ch}
    b7['faults'][f]['n'] = len(sel)
res['B7_information'] = b7

# --- B8 : trames de A7 sur le bus
sys.path.insert(0, os.environ.get('SMARTFW_A4_ANALYSIS', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'a4')))  # analyse_wcrt_canfd.py from github.com/ENNAJI/smartfw-timescale-allocation
import analyse_wcrt_canfd as W  # noqa: E402
base = W.wcrt(W.MSGS)
a7 = W.MSGS[:-1] + [dict(id='heartbeat A7', s=8, T=20e-3, J=0.05e-3), W.MSGS[-1],
                    dict(id='A7 alarm (sporadic)', s=8, T=20e-3, J=0.05e-3), dict(id='A7 effectiveness 1 Hz', s=8, T=1.0, J=0.05e-3)]
with_a7 = W.wcrt(a7)
rb = {r['id']: r for r in base}
res['B8_bus'] = dict(
    utilisation_without=sum(r['U'] for r in base), utilisation_with=sum(r['U'] for r in with_a7),
    frames=[dict(id=r['id'], R_without_us=rb[r['id']]['R_us'] if r['id'] in rb else None, R_with_us=r['R_us']) for r in with_a7])

# --- B5 : reproductibilité (si la campagne I1 existe)
p = os.path.join(OUT, 'I1_false_alarms.csv')
if os.path.exists(p):
    i1 = [r for r in rd(p) if float(r['sigma']) == 0.0]
    key = lambda r: (r['law'], r['profile'], r['wind'], r['seed'])
    pub = {key(r): r for r in t1}
    diffs, same_alarm, n = [], 0, 0
    for r in i1:
        q = pub.get(key(r))
        if not q:
            continue
        n += 1
        for c in ('twin_zmax', 'xte_rms', 'twin_zw_roll', 'twin_zw_pitch', 'twin_zw_fx'):
            if r.get(c) and q.get(c):
                diffs.append(abs(float(r[c]) - float(q[c])) / max(1e-12, abs(float(q[c]))))
        same_alarm += (r['twin_false_alarm'] == q['twin_false_alarm'])
    res['B5_reproducibility'] = dict(pairs=n, max_rel_diff=max(diffs) if diffs else None, identical_alarm_outcome=same_alarm,
                                     bitwise_identical=sum(d == 0 for d in diffs), compared_values=len(diffs))
json.dump(res, open(os.path.join(OUT, 'analyses_complementaires.json'), 'w'), indent=1)
print(json.dumps({k: (v if k != 'B8_bus' else {kk: vv for kk, vv in v.items() if kk != 'frames'}) for k, v in res.items()}, indent=1)[:3000])
for f in res['B8_bus']['frames']:
    print(f"{f['id']:28} {f['R_without_us'] or 0:8.1f} -> {f['R_with_us']:8.1f} µs")
