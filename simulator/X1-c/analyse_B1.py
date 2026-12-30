"""Analyse des campagnes B1R1, B1R2, B1R4 (réaction du jumeau et sécurité) : synthese_B1.json.

Tests appariés exacts de McNemar sur les paires (même loi, phase, graine) sans et avec réaction.
B1R3 (hauteur sol) : part des vols dont la hauteur minimale après la panne descend sous -h, h = 30, 60, 120 m (B1R1, sigma = 0).
Usage : python3 analyse_B1.py
"""
import csv, json, math, os, statistics
from collections import defaultdict

RES = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'resultats'))


def load(n):
    f = os.path.join(RES, n + '.csv')
    return list(csv.DictReader(open(f))) if os.path.exists(f) else None


def mcnemar(b, c):
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, k) for k in range(min(b, c) + 1)) / 2 ** n)


def B(v):
    return v in (True, 'True')


def paired(rows, key, split):
    """rows -> {groupe: dict(n, sans, avec, b, c, p)} ; split(r) = (groupe, bras 'none'/'react', clé de paire)."""
    P = defaultdict(dict)
    for r in rows:
        g, arm, k = split(r)
        P[g].setdefault(k, {})[arm] = r
    out = {}
    for g, pairs in sorted(P.items()):
        pp = [v for v in pairs.values() if len(v) == 2 and not any(B(x.get('unstable_before_fault')) for x in v.values())]
        a = sum(B(v['none'].get(key)) for v in pp); w = sum(B(v['react'].get(key)) for v in pp)
        b = sum(B(v['none'].get(key)) and not B(v['react'].get(key)) for v in pp)
        c = sum(B(v['react'].get(key)) and not B(v['none'].get(key)) for v in pp)
        out[g] = dict(n=len(pp), without=a, with_=w, b=b, c=c, p=mcnemar(b, c))
    return out


S = {}
R = load('B1R1')
if R:
    sp = lambda r: ((r['fault'], r['sigma']), 'react' if r['twin'] not in ('None', '', None) else 'none', (r['law'], r['profile'], r['seed']))
    S['B1R1_unsafe_induced'] = {f'{f} sigma={s}': v for (f, s), v in paired(R, 'unsafe_induced', sp).items()}
    S['B1R1_loss_of_control'] = {f'{f} sigma={s}': v for (f, s), v in paired(R, 'unstable', sp).items()}
    dh = defaultdict(list)
    for r in R:
        if r['fault'] == 'MOTOR' and r.get('dh_min') not in ('', 'nan', None):
            dh[(r['sigma'], 'react' if r['twin'] not in ('None', '', None) else 'none')].append(float(r['dh_min']))
    S['B1R3_height'] = {f'sigma={s} {arm}': dict(n=len(v), median_dh_min=round(statistics.median(v), 1),
                                                   **{f'below_{h}m': sum(x < -h for x in v) for h in (10, 20, 30, 60, 120)})
                        for (s, arm), v in sorted(dh.items())}
R = load('B1R2')
if R:
    P = defaultdict(dict)
    for r in R:
        P[(r['law'], r['profile'], r['seed'])]['react' if 'spurious True' in r['tag'] else 'none'] = r
    pp = [v for v in P.values() if len(v) == 2]
    dh_n = [float(v['none']['dh_spur_10s']) for v in pp if v['none'].get('dh_spur_10s') not in ('', None, 'nan')]
    dh_r = [float(v['react']['dh_spur_10s']) for v in pp if v['react'].get('dh_spur_10s') not in ('', None, 'nan')]
    b = sum(B(v['none']['unsafe']) and not B(v['react']['unsafe']) for v in pp)
    c = sum(B(v['react']['unsafe']) and not B(v['none']['unsafe']) for v in pp)
    S['B1R2'] = dict(pairs=len(pp), unsafe_without=sum(B(v['none']['unsafe']) for v in pp), unsafe_with=sum(B(v['react']['unsafe']) for v in pp),
                     b=b, c=c, p=mcnemar(b, c), median_dh10_without=round(statistics.median(dh_n), 1), median_dh10_with=round(statistics.median(dh_r), 1),
                     min_dh10_with=round(min(dh_r), 1), loss_of_control_with=sum(B(v['react']['unstable']) for v in pp))
R = load('B1R4')
if R:
    sp = lambda r: (r['fault'], 'react' if r['twin'] not in ('None', '', None) else 'none', (r['law'], r['seed']))
    S['B1R4_unsafe_induced'] = paired(R, 'unsafe_induced', sp)
    S['B1R4_loss_of_control'] = paired(R, 'unstable', sp)
json.dump(S, open(os.path.join(RES, 'synthese_B1.json'), 'w'), indent=1)
print(json.dumps(S, indent=1))
