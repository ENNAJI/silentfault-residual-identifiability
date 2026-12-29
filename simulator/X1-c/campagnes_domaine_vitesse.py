"""Domaine de validité du jumeau A7 selon la vitesse de croisière, avec plante indépendante (sigma = 0,10).

V1 : fausses alarmes à 14, 18 et 22 m/s (4 profils x 2 vents x 2 lois x reps vols de 100 s).
V2 : détection MOTOR, ELEVON, EFFLOSS (0,3) aux mêmes vitesses (3 phases x 2 lois x reps vols de 30 s).
Le jumeau garde ses réglages (calibrés à 18 m/s). Usage : python3 campagnes_domaine_vitesse.py [V1,V2] [reps]
"""
import chemins  # noqa: F401
import json, os, sys, time
from multiprocessing import Pool

import timing
import flight
import campagnes_plante_independante as C


def job(kw):
    kw = dict(kw)
    V = kw.pop('V')
    flight.V_C = V
    import signal
    def _timeout(*_):
        raise TimeoutError('vol trop long')
    signal.signal(signal.SIGALRM, _timeout)
    signal.alarm(180)  # un vol de 30 s dure ~5 s : au-delà, intégration bloquée
    try:
        r = C.job(kw)
    except Exception as e:  # vol rejeté (instabilité ou erreur numérique) : compté à part, sans bloquer le pool
        r = dict(kw, twin=str(kw.get('twin')), error=type(e).__name__, unstable=True, twin_alarm='', twin_false_alarm=False)
    finally:
        signal.alarm(0)
    r['V_cruise'] = V
    return r


if __name__ == '__main__':
    only = set((sys.argv[1] if len(sys.argv) > 1 else 'V1,V2').split(','))
    reps = int(sys.argv[2]) if len(sys.argv) > 2 else 5
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'resultats')
    timing.apply_hardware('H523')
    log = {}
    with Pool(os.cpu_count(), initializer=timing.apply_hardware, initargs=('H523',), maxtasksperchild=20) as pool:
        if 'V1' in only:
            t0 = time.time()
            jobs = [dict(V=V, sigma=0.10, arch='SMART', law=lw, profile=pr, wind=wd, seed=15000 + r, duration=100.0, twin=dict(react=False), cf_backup=True)
                    for V in (14.0, 18.0, 22.0) for pr in ('rectangle', 'circle', 'climbturn', 'doublet') for wd in ('moderate', 'gusts')
                    for lw in ('PID', 'INDI') for r in range(reps)]
            C.write(os.path.join(out, 'V1_false_alarms_speed.csv'), pool.map(job, jobs, chunksize=2))
            log['V1'] = dict(runs=len(jobs), wall_s=round(time.time() - t0))
            print('V1', log['V1'], flush=True)
        if 'V2' in only:
            t0 = time.time()
            jobs = [dict(V=V, sigma=0.10, arch='SMART', law=lw, profile=ph, wind='moderate', seed=14000 + r, duration=30.0, fault=f, block=b,
                         twin=dict(react=False), cf_backup=True, design='V2', w_pitch=(1.0 if lw == 'PID' else 0.3))
                    for V in (14.0, 18.0, 22.0) for f, b in (('MOTOR', 0.0), ('ELEVON', 0.0), ('EFFLOSS', 0.3))
                    for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(reps)]
            C.write(os.path.join(out, 'V2_detection_speed.csv'), list(pool.imap_unordered(job, jobs, chunksize=1)))
            log['V2'] = dict(runs=len(jobs), wall_s=round(time.time() - t0))
            print('V2', log['V2'], flush=True)
    json.dump(log, open(os.path.join(out, f'log_{"_".join(sorted(only))}.json'), 'w'), indent=1)
