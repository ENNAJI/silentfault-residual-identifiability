"""Campagnes de l'article X1-c (agent jumeau A7). Sorties : results/X1c/*.csv et run_log.json.

T1 fausses alarmes (graines 15000+, jamais vues : calibration 12000+, mise au point 13000+) ; T2/T3 détection et réaction
(vol rejoué sans panne pour l'écart contrefactuel ; sans jumeau / avec jumeau) ; T4 recalage de l'efficacité (INDI,
efficacité × 0,7) ; T5 choix du repli par simulation anticipée après panne moteur.
Usage : python3 twin_campaigns.py [T1,T2,T4,T5]
"""
import chemins  # noqa: F401  noyau du simulateur : <racine>/simulation/
import csv
import json
import os
import sys
import time
from multiprocessing import Pool

import timing
from experiments import _fault_job, _flight_job, write_csv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = chemins.RES  # simulateur autonome de l'article X1-c


def main():
    only = set((sys.argv[1] if len(sys.argv) > 1 else 'T1,T2,T4,T5').split(','))
    os.makedirs(OUT, exist_ok=True)
    timing.apply_hardware('H523')
    log, t0 = {}, time.time()
    TW = dict(react=True)
    with Pool(os.cpu_count(), initializer=timing.apply_hardware, initargs=('H523',)) as pool:
        if 'T1' in only:
            jobs = [dict(arch='SMART', law=lw, profile=pr, wind=wd, seed=15000 + r, duration=100.0, twin=dict(react=False), cf_backup=True)
                    for pr in ('rectangle', 'circle', 'climbturn', 'doublet') for wd in ('moderate', 'gusts') for lw in ('PID', 'INDI')
                    for r in range(10)]
            write_csv(os.path.join(OUT, 'T1_false_alarms.csv'), pool.map(_flight_job, jobs, chunksize=2))
            log['T1'] = time.time() - t0
        if 'T2' in only:
            jobs = []
            for f, b in (('MOTOR', 0.0), ('ELEVON', 0.0), ('EFFLOSS', 0.3)):
                for tw in (None, TW):
                    jobs += [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=14000 + r, duration=30.0, fault=f, block=b,
                                  twin=tw, cf_backup=True, design='V2', w_pitch=(1.0 if lw == 'PID' else 0.3))
                             for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(10)]
            write_csv(os.path.join(OUT, 'T2_detection_reaction.csv'), pool.map(_fault_job, jobs))
            log['T2'] = time.time() - t0
        if 'T4' in only:
            jobs = [dict(arch='SMART', law='INDI', profile='rectangle', wind='gusts', seed=5000 + r, duration=100.0, plant_inertia=i,
                         plant_eff=0.7, twin=(dict(update=True, react=False) if up else None), cf_backup=True)
                    for i in (1.0, 1.3) for up in (False, True) for r in range(10)]
            write_csv(os.path.join(OUT, 'T4_effectiveness_update.csv'), pool.map(_flight_job, jobs, chunksize=1))
            log['T4'] = time.time() - t0
        if 'T5' in only:
            jobs = [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=15000 + r, duration=30.0, fault='MOTOR',
                         twin=dict(react=True, rollout=ro), cf_backup=True, design='V2')
                    for ro in (False, True) for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(5)]
            write_csv(os.path.join(OUT, 'T5_rollout.csv'), pool.map(_fault_job, jobs))
            log['T5'] = time.time() - t0
    log['wall_s'] = time.time() - t0
    json.dump(log, open(os.path.join(OUT, 'run_log_' + '_'.join(sorted(only)) + '.json'), 'w'), indent=1)
    print('fini', round(log['wall_s']), 's')


if __name__ == '__main__':
    main()
