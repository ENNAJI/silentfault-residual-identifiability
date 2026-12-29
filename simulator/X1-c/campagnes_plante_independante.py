"""Campagnes « plante indépendante » du jumeau A7 : l'avion simulé n'est plus le modèle du jumeau.

Dans les campagnes X1-c publiées, l'avion simulé et le jumeau utilisent le même modèle nominal du X8 (sauf
l'écart d'inertie et d'efficacité de T3/T4). Ici, chaque vol tire, avec sa graine, un facteur multiplicatif
1 + sigma * N(0, 1) (borné à ±3 sigma) sur chaque dérivée aérodynamique de l'avion simulé ; le jumeau garde le
modèle nominal. Mêmes graines et plans que T1 (fausses alarmes) et T2 (détection) de X1-c.
  I1 : fausses alarmes, sigma = 0 ; 0,05 ; 0,10 ; 0,20 ; 4 profils x 2 vents x 2 lois x 10 vols de 100 s.
  I2 : détection des pannes MOTOR, ELEVON, EFFLOSS (0,3), sigma = 0,10 et 0,20 ; 3 phases x 2 lois x 10 vols de 30 s.
Usage : python3 campagnes_plante_independante.py [I1,I2] [reps]
"""
import chemins  # noqa: F401
import csv, json, os, sys, time
from multiprocessing import Pool
import numpy as np

import aircraft
import timing
from experiments import _flight_job

COEFS = ('CL0', 'CLa', 'CLq', 'CLde', 'CD0', 'CDa1', 'CDa2', 'CDde', 'Cm0', 'Cma', 'Cmq', 'Cmde',
         'Clb', 'Clp', 'Clr', 'Clda', 'Cnb', 'Cnp', 'Cnr', 'Cnda', 'CYb')
_orig_set_plant = aircraft.set_plant
PERT = {}


def _set_plant(inertia=1.0, effectiveness=1.0):
    _orig_set_plant(inertia, effectiveness)
    x8 = aircraft.module()
    for k, f in PERT.items():
        if k in x8.PP:
            x8.PP[k] = x8.PP[k] * f


aircraft.set_plant = _set_plant


def factors(seed, sigma):
    rng = np.random.default_rng([seed, 77])
    return {k: float(1.0 + sigma * np.clip(rng.standard_normal(), -3, 3)) for k in COEFS}


def job(kw):
    kw = dict(kw)
    sigma = kw.pop('sigma')
    PERT.clear()
    PERT.update(factors(kw['seed'], sigma) if sigma > 0 else {})
    try:
        r = _flight_job(kw)
    except TypeError:  # l'avion perturbé est devenu instable avant l'injection de la panne : vol compté à part
        r = dict(kw, twin=str(kw.get('twin')), unstable=True, unstable_before_fault=True, twin_alarm='', twin_false_alarm=False)
    r['sigma'] = sigma
    r['pert_max_dev'] = max((abs(f - 1) for f in PERT.values()), default=0.0)
    return r


def write(path, rows):
    keys = sorted({k for r in rows for k in r})
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    only = set((sys.argv[1] if len(sys.argv) > 1 else 'I1,I2').split(','))
    reps = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'resultats')
    os.makedirs(out, exist_ok=True)
    timing.apply_hardware('H523')
    log = {'coefs': COEFS, 'reps': reps}
    with Pool(os.cpu_count(), initializer=timing.apply_hardware, initargs=('H523',)) as pool:
        if 'I1' in only:
            t0 = time.time()
            jobs = [dict(sigma=sg, arch='SMART', law=lw, profile=pr, wind=wd, seed=15000 + r, duration=100.0, twin=dict(react=False), cf_backup=True)
                    for sg in (0.0, 0.05, 0.10, 0.20) for pr in ('rectangle', 'circle', 'climbturn', 'doublet')
                    for wd in ('moderate', 'gusts') for lw in ('PID', 'INDI') for r in range(reps)]
            write(os.path.join(out, 'I1_false_alarms.csv'), pool.map(job, jobs, chunksize=2))
            log['I1'] = dict(runs=len(jobs), wall_s=round(time.time() - t0))
            print('I1', log['I1'], flush=True)
        if 'I2' in only:
            t0 = time.time()
            jobs = [dict(sigma=sg, arch='SMART', law=lw, profile=ph, wind='moderate', seed=14000 + r, duration=30.0, fault=f, block=b,
                         twin=dict(react=False), cf_backup=True, design='V2', w_pitch=(1.0 if lw == 'PID' else 0.3))
                    for sg in (0.10, 0.20) for f, b in (('MOTOR', 0.0), ('ELEVON', 0.0), ('EFFLOSS', 0.3))
                    for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(reps)]
            write(os.path.join(out, 'I2_detection.csv'), pool.map(job, jobs, chunksize=2))
            log['I2'] = dict(runs=len(jobs), wall_s=round(time.time() - t0))
            print('I2', log['I2'], flush=True)
    json.dump(log, open(os.path.join(out, f'log_{"_".join(sorted(only))}.json'), 'w'), indent=1)
