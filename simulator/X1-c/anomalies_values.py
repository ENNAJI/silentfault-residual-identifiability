"""Valeurs du tableau C1 et de l'annexe C ({{ANOM.cas.clé}}) depuis anomalies.json : moyennes sur les 10 vols de chaque
cas, sans (none) et avec (twin) jumeau ; écrit anom_values.json dans le dossier de résultats de la cellule active.
Usage : [AIRCRAFT=t28] python3 anomalies_values.py
"""
import json
import os

import numpy as np

import chemins  # noqa: F401

METRIC = {'pitot': 'Va_max', 'imu_a1': 'att_rms_deg', 'imu_a1b': 'att_rms_deg', 'prop': 'thr_mean', 'power': 'h_min',
          'motor': 'dh', 'servo': 'att_rms_deg', 'gnss': 'xtrack_end', 'radio': 'dist_end'}
A = json.load(open(os.path.join(chemins.RES, 'anomalies.json')))
out = {}
for c, rows in A.items():
    e = {}
    for tag, tw in (('none', False), ('twin', True)):
        R = [r for r in rows if r['twin'] == tw]
        e[f'lost_{tag}'] = int(sum(r['unstable'] for r in R))
        e[f'unsafe_{tag}'] = int(sum(r['unsafe'] for r in R))
        e[f'metric_{tag}'] = float(np.mean([r[METRIC[c]] for r in R]))
        e[f'abort_{tag}'] = int(sum(r['low_batt_abort'] for r in R))
        e[f'hmin_{tag}'] = float(np.mean([r['h_min'] for r in R]))
        e[f'thr_{tag}'] = float(np.mean([r['thr_mean'] for r in R]))
        e[f'vamax_{tag}'] = float(np.mean([r['Va_max'] for r in R]))
        e[f'n_{tag}'] = len(R)
    d = [r['detect_s'] for r in rows if r['twin'] and r['detect_s'] is not None]
    e['det_med'] = float(np.median(d)) if d else None
    e['det_n'] = len(d)
    e['false_alarms'] = int(sum(r['false_alarm'] for r in rows))
    out[c] = e
json.dump(out, open(os.path.join(chemins.RES, 'anom_values.json'), 'w'), indent=1)
print(json.dumps(out, indent=0)[:1500])
