"""Latence capteur -> commande mesurée dans des journaux PX4 publics (Flight Review), avions sur STM32H7.

Pour chaque journal : actuator_servos.timestamp - actuator_servos.timestamp_sample (échantillon gyrométrique
-> publication des consignes des servos, après la loi de vitesse et l'allocation) et, si disponible, l'instant de
l'actuator_outputs suivant (sortie du pilote PWM). Les messages sont journalisés sous-échantillonnés ; seules les
distributions sont exploitées. Sortie : results/V<n>/PX4_latency.csv (un journal par ligne, identifiants inclus).
Usage : <venv>/bin/python px4_latency.py --version 9 --logs ~/.cache/x1-px4/logs --meta ~/.cache/x1-px4/selection.json
"""
import argparse
import csv
import glob
import json
import os

import numpy as np
from pyulog import ULog

HERE = os.path.dirname(os.path.abspath(__file__))


def one(path):
    u = ULog(path, message_name_filter_list=['actuator_servos', 'actuator_outputs'])
    sv = [d for d in u.data_list if d.name == 'actuator_servos' and d.multi_id == 0]
    if not sv or 'timestamp_sample' not in sv[0].data:
        return None
    ts, tss = sv[0].data['timestamp'].astype(float), sv[0].data['timestamp_sample'].astype(float)
    ok = (tss > 0) & (ts >= tss)
    lat = (ts[ok] - tss[ok]) * 1e-3  # ms
    lat = lat[lat < 50.0]
    if len(lat) < 200:
        return None
    r = dict(n=len(lat), mean=lat.mean(), p50=np.percentile(lat, 50), p95=np.percentile(lat, 95),
             p99=np.percentile(lat, 99), max=lat.max())
    r['jitter'] = r['p99'] - r['p50']
    ao = [d for d in u.data_list if d.name == 'actuator_outputs']
    if ao:
        to = np.sort(np.concatenate([d.data['timestamp'].astype(float) for d in ao]))
        idx = np.searchsorted(to, ts[ok])
        m = idx < len(to)
        full = (to[idx[m]] - tss[ok][m]) * 1e-3
        full = full[full < 50.0]
        if len(full) > 200:
            r.update(out_p50=np.percentile(full, 50), out_p99=np.percentile(full, 99))
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--version', type=int, required=True)
    ap.add_argument('--logs', required=True)
    ap.add_argument('--meta', required=True)
    a = ap.parse_args()
    meta = {m['log_id']: m for m in json.load(open(os.path.expanduser(a.meta)))}
    rows = []
    for p in sorted(glob.glob(os.path.join(os.path.expanduser(a.logs), '*.ulg'))):
        lid = os.path.basename(p)[:-4]
        try:
            r = one(p)
        except Exception as e:  # journal tronqué ou illisible
            print('ignoré', lid, e)
            continue
        if r is None:
            print('sans actuator_servos.timestamp_sample', lid)
            continue
        m = meta.get(lid, {})
        rows.append(dict(log_id=lid, sys_hw=m.get('sys_hw'), ver_sw_release=m.get('ver_sw_release'),
                         duration_s=m.get('duration_s'), **{k: float(v) if not isinstance(v, int) else v for k, v in r.items()}))
    out = os.path.join(HERE, 'results', f'V{a.version}', 'PX4_latency.csv')
    keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0]).index(k) if k in rows[0] else 99)
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print(len(rows), 'journaux ->', out)


if __name__ == '__main__':
    main()
