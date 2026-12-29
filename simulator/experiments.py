"""Campagnes E1 à E6 ; sorties dans results/V<n>/ (CSV bruts + résumé JSON).

Usage : python3 experiments.py --version 1 [--reps-scale 1.0]
"""
import argparse
import csv
import json
import os
import time
from multiprocessing import Pool

import numpy as np

import timing
from flight import run

HERE = os.path.dirname(os.path.abspath(__file__))
TEL_LEVELS = [1000, 4000, 8000, 16000, 32000]
TEL_NOMINAL = 8000
N_CYCLES = 24000  # 60 s à 400 Hz


def _timing_job(a):
    arch, law, tel, rep, burst, gcs_scale, kappa = a
    rng = np.random.default_rng([rep, 7, int(tel), int(burst), int(gcs_scale * 10), int((kappa or 0) * 100)])
    if arch == 'REF':
        L, m = timing.reference_sequence(law, tel, N_CYCLES, rng, burst=burst, gcs_scale=gcs_scale, kappa=kappa)
    else:
        L, m = timing.SEQ[arch](law, tel, N_CYCLES, rng)
    s = timing.summary(L, m)
    s.update(arch=arch, law=law, tel_Bps=tel, rep=rep, burst=burst, gcs_scale=gcs_scale,
             kappa=timing.PARAMS['kappa_mem'] if kappa is None else kappa)
    return s, (L[~np.isnan(L)] * 1e3)[::20]  # sous-échantillon pour les distributions


def _fault_job(kw):
    """Vol avec panne et vol sans panne (mêmes graines) : écart d'attitude causé par la panne."""
    import math
    r = run(series=True, **kw)
    kw0 = dict(kw)
    kw0['fault'] = None
    r0 = run(series=True, **kw0)
    s, s0 = r.pop('series'), r0.pop('series')
    n = min(len(s), len(s0))
    dev = np.degrees(np.maximum(np.abs(s[:n, 1] - s0[:n, 1]), np.abs(s[:n, 2] - s0[:n, 2])))
    t = s[:n, 0]
    tf = r['t_f_cf']
    tr = tf + (r['reconf_ms'] / 1000.0 if not math.isnan(r['reconf_ms']) else 10.0)
    w_pre = (t >= tf) & (t <= tr)
    w_10 = (t >= tf) & (t <= tf + 10.0)
    r['unsafe_cf'] = bool(r0.get('unsafe', False))
    r['unsafe_induced'] = bool(r.get('unsafe', False)) and not r['unsafe_cf']
    r['dev_pre_deg'] = float(dev[w_pre].max()) if w_pre.any() else 0.0
    r['dev_10s_deg'] = float(dev[w_10].max()) if w_10.any() else 0.0
    r.pop('t_f_cf', None)
    r.pop('trace', None)
    for k, v in list(r.items()):
        if isinstance(v, (np.floating, np.bool_)):
            r[k] = v.item()
    return r


def _flight_job(kw):
    r = run(**kw)
    r.pop('trace', None)
    for k, v in list(r.items()):
        if isinstance(v, (np.floating, np.bool_)):
            r[k] = v.item()
    return r


def write_csv(path, rows):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--version', type=int, required=True)
    ap.add_argument('--reps-scale', type=float, default=1.0)
    ap.add_argument('--only', default='E1,E2,E2S,BUS,E3,E5,E4,E6,E7,E8,E7A,E9,E9B,E10,E10D,E11,E12,E12F,E6SM,E7SM,E13')
    a = ap.parse_args()
    out = os.path.join(HERE, 'results', f'V{a.version}')
    os.makedirs(out, exist_ok=True)
    R = lambda n: max(3, int(round(n * a.reps_scale)))
    only = set(a.only.split(','))
    design = 'V1' if a.version == 1 else 'V2'
    cfb = dict(cf_backup=True) if a.version >= 9 else {}  # V9 : secours de A1 par intégration gyrométrique réelle
    hw = 'H523' if a.version >= 7 else None
    if hw:  # V7 : tous les agents et la référence sur STM32H523 (appliqué aussi dans chaque processus)
        timing.apply_hardware(hw)
        TEL_LEVELS.append(128000)  # inondation MAVLink soutenue
    laws6 = ('PID', 'INDI', 'INDIM') if a.version >= 7 else ('PID', 'INDI')
    import flight
    log = {'version': a.version, 'design': design, 'hardware': timing.HARDWARE, 'aircraft': flight.P['name'], 'params': {k: v for k, v in timing.PARAMS.items() if k != 'tasks'},
           'tasks': timing.PARAMS['tasks'], 'timing': {}}
    t0 = time.time()
    with Pool(os.cpu_count(), initializer=timing.apply_hardware if hw else None, initargs=(hw,) if hw else ()) as pool:
        if 'E1' in only:
            jobs = [(ar, lw, TEL_NOMINAL, r, False, 1.0, None) for ar in ('REF', 'SMART', 'PART') for lw in ('PID', 'INDI')
                    for r in range(R(30))]
            res = pool.map(_timing_job, jobs)
            write_csv(os.path.join(out, 'E1_timing.csv'), [s for s, _ in res])
            np.savez_compressed(os.path.join(out, 'E1_samples.npz'),
                                **{f"{s['arch']}_{s['law']}": np.concatenate([d for s2, d in res if (s2['arch'], s2['law']) == (s['arch'], s['law'])])
                                   for s, _ in res})
            log['timing']['E1'] = time.time() - t0
        if 'E2' in only:
            jobs = [(ar, 'PID', tel, r, False, 1.0, None) for ar in ('REF', 'SMART', 'PART') for tel in TEL_LEVELS for r in range(R(30))]
            jobs += [(ar, 'PID', 16000, r, True, 1.0, None) for ar in ('REF', 'SMART', 'PART') for r in range(R(30))]
            write_csv(os.path.join(out, 'E2_timing_load.csv'), [s for s, _ in pool.map(_timing_job, jobs)])
            log['timing']['E2'] = time.time() - t0
        if 'E2S' in only:
            jobs = [('REF', 'PID', 32000, r, False, g, k) for g in (0.5, 1.0, 2.0) for k in (0.0, 0.15, 0.3) for r in range(R(10))]
            write_csv(os.path.join(out, 'E2S_sensitivity.csv'), [s for s, _ in pool.map(_timing_job, jobs)])
        if 'BUS' in only:
            rows = []
            for tel in TEL_LEVELS:
                for r in range(R(10)):
                    ages, late, info = timing.smart_attitude_age(tel, 12000, np.random.default_rng([r, 9, tel]))
                    rows.append(dict(tel_Bps=tel, rep=r, age_mean_ms=ages.mean() * 1e3, age_max_ms=ages.max() * 1e3,
                                     late_rate=late.mean(), **info))
            write_csv(os.path.join(out, 'BUS_attitude_age.csv'), rows)
        if 'E3' in only:
            jobs = [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=1000 + r, duration=30.0, fault=f, design=design, **cfb)
                    for f in ('A2', 'A3', 'A4', 'A5', 'A6') for ph in ('cruise', 'turn', 'climb')
                    for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E3_faults.csv'), pool.map(_fault_job, jobs))
            log['timing']['E3'] = time.time() - t0
        if 'E5' in only:  # faute logicielle : tâche bloquante sur la référence (SMART-FW : panne de A5, voir E3)
            jobs = [dict(arch='REF', law=lw, profile=ph, wind='moderate', seed=4000 + r, duration=30.0, fault='TASK',
                         block=b / 1000.0, design=design)
                    for b in (10, 25, 50, 100, 200, 400, 1000) for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            jobs += [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=4000 + r, duration=30.0, fault='A5', design=design)
                     for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E5_software_fault.csv'), pool.map(_fault_job, jobs))
            log['timing']['E5'] = time.time() - t0
        if 'E4' in only:
            jobs = [dict(arch=ar, law=lw, profile=pr, wind=wd, seed=2000 + r, duration=100.0)
                    for pr in ('rectangle', 'circle', 'climbturn') for wd in ('none', 'moderate', 'gusts')
                    for ar in ('SITL', 'REF', 'SMART') for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E4_tracking.csv'), pool.map(_flight_job, jobs, chunksize=4))
            log['timing']['E4'] = time.time() - t0
        if 'E6' in only:
            jobs = [dict(arch=ar, law=lw, profile='doublet', wind='moderate', seed=3000 + r, duration=30.0,
                         added_delay=d / 1000.0)
                    for d in range(0, 65, 5) for ar in ('REF', 'SMART') for lw in laws6 for r in range(R(10))]
            write_csv(os.path.join(out, 'E6_delay.csv'), pool.map(_flight_job, jobs, chunksize=4))
            log['timing']['E6'] = time.time() - t0
        if 'E7' in only:  # robustesse à l'écart de modèle (avion simulé différent du modèle des lois)
            grid = [(i, ef) for i in (0.7, 1.0, 1.3) for ef in (0.7, 1.0, 1.3)]
            jobs = [dict(arch=ar, law=lw, profile='doublet', wind='moderate', seed=5000 + r, duration=30.0,
                         plant_inertia=i, plant_eff=ef) for i, ef in grid for ar in ('REF', 'SMART') for lw in ('PID', 'INDI')
                    for r in range(R(10))]
            jobs += [dict(arch='SMART', law=lw, profile='rectangle', wind='gusts', seed=5000 + r, duration=100.0,
                          plant_inertia=i, plant_eff=ef) for i, ef in grid for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E7_model_mismatch.csv'), pool.map(_flight_job, jobs, chunksize=4))
            log['timing']['E7'] = time.time() - t0
        if 'E8' in only:  # architecture partitionnée : faute logicielle (contenue) et perte du processeur (10 s)
            jobs = [dict(arch='PART', law=lw, profile=ph, wind='moderate', seed=4000 + r, duration=30.0, fault='TASK',
                         block=b / 1000.0, design=design)
                    for b in (100, 1000) for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            jobs += [dict(arch=ar, law=lw, profile=ph, wind='moderate', seed=6000 + r, duration=30.0, fault='HW', block=10.0,
                          design=design)
                     for ar in ('REF', 'PART') for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            jobs += [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=6000 + r, duration=30.0, fault='A3', design=design, **cfb)
                     for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E8_partitioned.csv'), pool.map(_fault_job, jobs))
            log['timing']['E8'] = time.time() - t0
        if 'E7A' in only and a.version >= 7:  # INDI adaptative : estimation de l'efficacité en boucle fermée
            jobs = [dict(arch='SMART', law='INDIA', profile='doublet', wind=wd, seed=5000 + r, duration=30.0,
                         plant_inertia=i, plant_eff=ef) for i, ef in ((1.0, 1.0), (1.3, 0.7), (0.7, 1.3))
                    for wd in ('none', 'moderate') for r in range(R(10))]
            write_csv(os.path.join(out, 'E7A_adaptive.csv'), pool.map(_flight_job, jobs, chunksize=2))
        if 'E9' in only and a.version >= 7:  # bus saturé par un nœud bavard ; élevon figé
            jobs = [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=7000 + r, duration=30.0, fault='BABBLE',
                         block=b, design=design, **cfb)
                    for b in (0.1, 1.0, 10.0) for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            jobs += [dict(arch=ar, law=lw, profile=ph, wind='moderate', seed=8000 + r, duration=30.0, fault='ELEVON', design=design, **cfb)
                     for ar in ('REF', 'SMART') for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E9_bus_actuator.csv'), pool.map(_fault_job, jobs))
            log['timing']['E9'] = time.time() - t0
        if 'E9B' in only and a.version >= 8:  # nœud bavard coupé par un gardien de bus (mêmes graines que E9)
            jobs = [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=7000 + r, duration=30.0, fault='BABBLE',
                         block=b, guard=g, design=design, **cfb)
                    for g in (0.0025, 0.010) for b in (0.1, 1.0, 10.0) for ph in ('cruise', 'turn', 'doublet')
                    for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E9B_bus_guardian.csv'), pool.map(_fault_job, jobs))
            log['timing']['E9B'] = time.time() - t0
        if 'E10' in only and a.version >= 8:  # panne de A1 : sans secours, A1' sur battement, A1' sur trame de commande
            jobs = [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=9000 + r, duration=30.0, fault='A1',
                         failover=fo, design=design)
                    for fo in (None, 'hb', 'fast') for ph in ('cruise', 'turn', 'doublet')
                    for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E10_a1_failover.csv'), pool.map(_fault_job, jobs))
            log['timing']['E10'] = time.time() - t0
        if 'E10D' in only and a.version >= 9:  # A1' dissimilaire : A1 en INDI, A1' en PID (bascule sur trame de commande)
            jobs = [dict(arch='SMART', law='INDI', profile=ph, wind='moderate', seed=9000 + r, duration=30.0, fault='A1',
                         failover='fast', law_backup=lb, design=design, **cfb)
                    for lb in ('INDI', 'PID') for ph in ('cruise', 'turn', 'doublet') for r in range(R(10))]
            write_csv(os.path.join(out, 'E10D_dissimilar.csv'), pool.map(_fault_job, jobs))
            log['timing']['E10D'] = time.time() - t0
        if 'E11' in only and a.version >= 9:  # élevon figé : sans et avec réallocation (graines distinctes du réglage 8000-8009)
            wp = {'PID': 1.0, 'INDI': 0.3}
            jobs = [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=8100 + r, duration=30.0, fault='ELEVON',
                         realloc=rl, w_pitch=wp[lw], design=design, **cfb)
                    for rl in (None, 0.25) for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E11_elevon_realloc.csv'), pool.map(_fault_job, jobs))
            log['timing']['E11'] = time.time() - t0
        if 'E12' in only and a.version >= 9:  # dérive de l'attitude estimée par A3 (IMU de A3), avec et sans contrôle croisé
            jobs = [dict(arch='SMART', law=lw, profile=ph, wind='moderate', seed=10000 + r, duration=30.0, fault='IMU3',
                         block=b, crosscheck=xc, design=design, **cfb)
                    for b in (1.0, 2.0, 5.0, 20.0) for xc in (False, True) for ph in ('cruise', 'turn', 'doublet')
                    for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E12_sensor_crosscheck.csv'), pool.map(_fault_job, jobs))
            log['timing']['E12'] = time.time() - t0
        if 'E12F' in only and a.version >= 9:  # fausses alarmes du contrôle croisé en vol nominal (profils de E4)
            jobs = [dict(arch='SMART', law=lw, profile=pr, wind=wd, seed=2000 + r, duration=100.0, crosscheck=True, **cfb)
                    for pr in ('rectangle', 'circle', 'climbturn') for wd in ('none', 'moderate', 'gusts')
                    for lw in ('PID', 'INDI') for r in range(R(10))]
            write_csv(os.path.join(out, 'E12F_false_alarms.csv'), pool.map(_flight_job, jobs, chunksize=4))
            log['timing']['E12F'] = time.time() - t0
        if 'E6SM' in only and a.version >= 9:  # INDI-SM : sensibilité au retard (mêmes graines que E6)
            jobs = [dict(arch=ar, law='INDISM', profile='doublet', wind='moderate', seed=3000 + r, duration=30.0,
                         added_delay=d / 1000.0) for d in range(0, 65, 5) for ar in ('REF', 'SMART') for r in range(R(10))]
            write_csv(os.path.join(out, 'E6SM_delay.csv'), pool.map(_flight_job, jobs, chunksize=4))
            log['timing']['E6SM'] = time.time() - t0
        if 'E7SM' in only and a.version >= 9:  # INDI-SM : écart de modèle (mêmes graines que E7, SMART-FW)
            grid = [(i, ef) for i in (0.7, 1.0, 1.3) for ef in (0.7, 1.0, 1.3)]
            jobs = [dict(arch='SMART', law='INDISM', profile='doublet', wind='moderate', seed=5000 + r, duration=30.0,
                         plant_inertia=i, plant_eff=ef) for i, ef in grid for r in range(R(10))]
            jobs += [dict(arch='SMART', law='INDISM', profile='rectangle', wind='gusts', seed=5000 + r, duration=100.0,
                          plant_inertia=i, plant_eff=ef) for i, ef in grid for r in range(R(10))]
            write_csv(os.path.join(out, 'E7SM_model_mismatch.csv'), pool.map(_flight_job, jobs, chunksize=4))
            log['timing']['E7SM'] = time.time() - t0
        if 'E13' in only and a.version >= 10:  # correction d'une perturbation d'attitude en vol (assiette et inclinaison)
            ups = [(45.0, 0.0), (-60.0, 0.0), (30.0, 15.0), (0.0, -15.0)]
            jobs = [dict(arch=ar, law=lw, profile='cruise', wind='moderate', seed=11000 + r, duration=20.0, settle=0.0,
                         init_att=u, trace=True) for u in ups for ar in ('REF', 'SMART') for lw in ('PID', 'INDI', 'INDISM')
                    for r in range(R(10))]
            write_csv(os.path.join(out, 'E13_attitude_recovery.csv'), pool.map(_flight_job, jobs, chunksize=4))
            log['timing']['E13'] = time.time() - t0
    log['wall_s'] = time.time() - t0
    with open(os.path.join(out, 'run_log.json' if only >= {'E1', 'E3'} else 'run_log_' + '_'.join(sorted(only)) + '.json'), 'w') as f:
        json.dump(log, f, indent=1, default=str)
    print('fini en', round(log['wall_s']), 's ->', out)


if __name__ == '__main__':
    main()
