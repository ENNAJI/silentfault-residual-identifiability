"""Analyse des campagnes B3I1–B3I4 (frontières d'identifiabilité) : synthese_B3.json et figure fig_boundaries.pdf.

Détection correcte : alarme de la bonne classe (moteur -> MOTOR ; élevon, perte d'autorité, moteur + élevon -> ACT).
Les vols devenus instables avant l'injection de la panne sont exclus ; les vols devenus instables après restent comptés.
Usage : python3 analyse_B3.py [dossier de sortie de la figure]
"""
import csv, json, math, os, statistics, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RES = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'resultats'))
FIGDIR = sys.argv[1] if len(sys.argv) > 1 else RES


def load(n):
    return list(csv.DictReader(open(os.path.join(RES, n + '.csv'))))


def wilson(k, n, z=1.96):
    if n == 0:
        return (float('nan'), float('nan'))
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (max(0.0, c - h), min(1.0, c + h))


def cp_upper(k, n, a=0.05):
    lo, hi = 0.0, 1.0
    for _ in range(60):
        m = (lo + hi) / 2
        c = sum(math.comb(n, i) * m ** i * (1 - m) ** (n - i) for i in range(k + 1))
        lo, hi = (m, hi) if c > a else (lo, m)
    return lo


def expected(f):
    return 'MOTOR' if f == 'MOTOR' else 'ACT'


def det(rows):
    rows = [r for r in rows if r.get('unstable_before_fault') != 'True']
    ok = [r for r in rows if r['twin_alarm'] == expected(r['fault'])]
    d = [float(r['twin_detect_ms']) for r in ok if r['twin_detect_ms'] not in ('', 'nan')]
    within = sum(1 for x in d if x <= 1000)
    return dict(n=len(rows), k=len(ok), any_alarm=sum(1 for r in rows if r['twin_alarm']), within1s=within,
                median_ms=round(statistics.median(d)) if d else None, ci=wilson(len(ok), len(rows)))


def fa(rows):
    rows = [r for r in rows if not r.get('fault')]
    k = sum(r['twin_false_alarm'] == 'True' for r in rows)
    return dict(n=len(rows), k=k, upper=cp_upper(k, len(rows)))


S = {}
R = load('B3I1')
S['ablation'] = {a: dict(fa=fa([r for r in R if r['airdata'] == a]),
                         **{f: det([r for r in R if r['airdata'] == a and r.get('fault') == f]) for f in ('MOTOR', 'ELEVON', 'EFFLOSS')})
                 for a in ('full', 'pitot', 'none')}
R = load('B3I2')
S['amplitude'] = {r_: det([r for r in R if r['tag'] == r_]) for r_ in sorted({r['tag'] for r in R})}
R = load('B3I3')
S['turbulence'] = {w: dict(fa=fa([r for r in R if r['tag'] == w]),
                           **{f: det([r for r in R if r['tag'] == w and r.get('fault') == f]) for f in ('MOTOR', 'ELEVON', 'EFFLOSS')})
                   for w in ('light', 'moderate', 'severe')}
R = load('B3I4')
S['intermittent'] = {t: det([r for r in R if r['tag'] == t]) for t in sorted({r['tag'] for r in R})}
S['intermittent_classes'] = {t: {c or 'none': sum(1 for r in R if r['tag'] == t and r['twin_alarm'] == c) for c in ('MOTOR', 'ACT', '')}
                             for t in sorted({r['tag'] for r in R})}
json.dump(S, open(os.path.join(RES, 'synthese_B3.json'), 'w'), indent=1)

# figure : probabilité de détection selon l'amplitude de la panne
fig, ax = plt.subplots(1, 2, figsize=(7.0, 2.8), sharey=True)
for a_, f, lab in ((ax[0], 'EFFLOSS', 'left-elevon authority loss (%)'), (ax[1], 'MOTOR', 'thrust loss (%)')):
    pts = sorted((100 * (1 - float(t.split()[1])), v) for t, v in S['amplitude'].items() if t.startswith(f))
    x = [p for p, _ in pts]
    y = [v['k'] / v['n'] for _, v in pts]
    lo = [max(0.0, y_ - v['ci'][0]) for y_, (_, v) in zip(y, pts)]
    hi = [max(0.0, v['ci'][1] - y_) for y_, (_, v) in zip(y, pts)]
    a_.errorbar(x, y, yerr=[lo, hi], marker='o', ms=4, capsize=2, color='#2a78d6')
    a_.set_xlabel(lab)
    a_.set_xlim(0, 105)
    a_.grid(alpha=0.3)
ax[0].set_ylabel('detected and correctly classified')
ax[0].set_title('(a) authority loss', fontsize=9)
ax[1].set_title('(b) propulsion loss', fontsize=9)
fig.tight_layout()
fig.savefig(os.path.join(FIGDIR, 'fig_boundaries.pdf'))
print(json.dumps({k: (v if k != 'amplitude' else {t: (d['k'], d['n'], d['median_ms']) for t, d in v.items()}) for k, v in S.items()}, indent=0)[:3000])
