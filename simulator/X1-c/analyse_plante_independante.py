"""Synthèse des campagnes I1 (fausses alarmes) et I2 (détection) avec plante indépendante. Sortie : resultats/synthese.json."""
import csv, json, math, os, statistics as st

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'resultats')
rd = lambda f: list(csv.DictReader(open(os.path.join(OUT, f))))
ub95 = lambda k, n: 1 - 0.05 ** (1 / n) if k == 0 else None
res = {'I1': {}, 'I2': {}}

i1 = rd('I1_false_alarms.csv')
for sg in sorted({r['sigma'] for r in i1}, key=float):
    sel = [r for r in i1 if r['sigma'] == sg]
    fa = sum(r['twin_false_alarm'] == 'True' for r in sel)
    # borne exacte (Clopper-Pearson) unilatérale à 95 %
    from math import comb
    def cdf(p): return sum(comb(len(sel), i) * p ** i * (1 - p) ** (len(sel) - i) for i in range(fa + 1))
    lo, hi = fa / len(sel), 1.0
    for _ in range(100):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if cdf(mid) > 0.05 else (lo, mid)
    res['I1'][f'σ = {float(sg):.2f}'] = dict(n=len(sel), false_alarms=fa, ub95_pct=100 * hi,
                                              alarms=sorted({r['twin_alarm'] for r in sel if r['twin_false_alarm'] == 'True'}),
                                              unstable=sum(r['unstable'] == 'True' for r in sel),
                                              zmax_median=st.median(float(r['twin_zmax']) for r in sel))

i2 = rd('I2_detection.csv') if os.path.exists(os.path.join(OUT, 'I2_detection.csv')) else []
for sg in sorted({r['sigma'] for r in i2}, key=float):
    for f in ('MOTOR', 'ELEVON', 'EFFLOSS'):
        sel = [r for r in i2 if r['sigma'] == sg and r['fault'] == f and r.get('unstable_before_fault') != 'True']
        det = [r for r in sel if r['twin_alarm'] not in ('', None)]
        ok = [r for r in det if r['twin_alarm'] == ('MOTOR' if f == 'MOTOR' else 'ACT')]  # classes du jumeau : moteur ou actionneur
        d = [float(r['twin_detect_ms']) for r in det if r['twin_detect_ms'] not in ('', 'nan')]
        res['I2'][f'{f}, σ = {float(sg):.2f}'] = dict(n=len(sel), detected=len(det), correct=len(ok),
                                                     median_ms=st.median(d) if d else float('nan'),
                                                     within_1s=sum(x <= 1000 for x in d),
                                                     wrong_class=sorted({r['twin_alarm'] for r in det if r['twin_alarm'] != ('MOTOR' if f == 'MOTOR' else 'ACT')}))
fa0 = res['I1']['σ = 0.00']['false_alarms']
res['note'] = ('Référence σ = 0 : même code et mêmes graines que T1 publié. Les seuils de A7 n’ont pas été recalibrés '
               'pour la plante indépendante.')
json.dump(res, open(os.path.join(OUT, 'synthese.json'), 'w'), indent=1, ensure_ascii=False)
for k, v in res['I1'].items(): print('I1', k, v)
for k, v in res['I2'].items(): print('I2', k, v)
