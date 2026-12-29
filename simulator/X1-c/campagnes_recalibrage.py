"""Recalibrage des seuils roulis/tangage du jumeau sur plante indépendante, puis évaluation en aveugle.

R1 calibration : vols sans panne, plante indépendante sigma = 0,10, graines de calibration 12000+ (disjointes des graines
   d'évaluation), seuils thr_att candidats 8, 10, 12, 14 (thr_fx inchangé, 30). Le seuil retenu est le plus petit qui ne
   donne aucune fausse alarme sur la cohorte de calibration.
R2 évaluation en aveugle des fausses alarmes : seuil retenu, graines 15000+, sigma = 0,10 et 0,20.
R3 évaluation en aveugle de la détection : seuil retenu, graines 14000+, sigma = 0,10 et 0,20.
Usage : python3 campagnes_recalibrage.py [reps_calibration] [reps_evaluation]
"""
import chemins  # noqa: F401
import json, os, sys, time, signal
from multiprocessing import Pool

import timing
import twin as twin_mod
import campagnes_plante_independante as C

DEF = list(twin_mod.Twin.__init__.__defaults__)   # (div, t_cal, thr_att, thr_fx, win, win_fx, confirm, theta_tau)


def job(kw):
    kw = dict(kw)
    thr = kw.pop('thr_att')
    d = list(DEF); d[2] = thr
    twin_mod.Twin.__init__.__defaults__ = tuple(d)

    def _timeout(*_):
        raise TimeoutError('vol trop long')
    signal.signal(signal.SIGALRM, _timeout)
    signal.alarm(400)
    try:
        r = C.job(kw)
    except Exception as e:
        r = dict(kw, twin=str(kw.get('twin')), error=type(e).__name__, unstable=True, twin_alarm='', twin_false_alarm=False)
    finally:
        signal.alarm(0)
    r['thr_att'] = thr
    return r


def ff(sg, seeds, thr):
    return [dict(thr_att=thr, sigma=sg, arch='SMART', law=lw, profile=pr, wind=wd, seed=s, duration=100.0, twin=dict(react=False), cf_backup=True)
            for pr in ('rectangle', 'circle', 'climbturn', 'doublet') for wd in ('moderate', 'gusts') for lw in ('PID', 'INDI') for s in seeds]


if __name__ == '__main__':
    rc = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    re_ = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'resultats')
    timing.apply_hardware('H523')
    log = {}
    with Pool(os.cpu_count(), initializer=timing.apply_hardware, initargs=('H523',), maxtasksperchild=20) as pool:
        t0 = time.time()
        jobs = [j for thr in (8.0, 10.0, 12.0, 14.0) for j in ff(0.10, [12000 + r for r in range(rc)], thr)]
        rows = list(pool.imap_unordered(job, jobs, chunksize=1))
        C.write(os.path.join(out, 'R1_calibration.csv'), rows)
        fa = {thr: sum(r['twin_false_alarm'] in (True, 'True') for r in rows if r['thr_att'] == thr) for thr in (8.0, 10.0, 12.0, 14.0)}
        chosen = next((thr for thr in (8.0, 10.0, 12.0, 14.0) if fa[thr] == 0), 14.0)
        log['R1'] = dict(runs=len(rows), wall_s=round(time.time() - t0), false_alarms=fa, chosen=chosen)
        print('R1', log['R1'], flush=True)
        t0 = time.time()
        jobs = [j for sg in (0.10, 0.20) for j in ff(sg, [15000 + r for r in range(re_)], chosen)]
        rows = list(pool.imap_unordered(job, jobs, chunksize=1))
        C.write(os.path.join(out, 'R2_false_alarms_recal.csv'), rows)
        log['R2'] = dict(runs=len(rows), wall_s=round(time.time() - t0))
        print('R2', log['R2'], flush=True)
        t0 = time.time()
        jobs = [dict(thr_att=chosen, sigma=sg, arch='SMART', law=lw, profile=ph, wind='moderate', seed=14000 + r, duration=30.0, fault=f, block=b,
                     twin=dict(react=False), cf_backup=True, design='V2', w_pitch=(1.0 if lw == 'PID' else 0.3))
                for sg in (0.10, 0.20) for f, b in (('MOTOR', 0.0), ('ELEVON', 0.0), ('EFFLOSS', 0.3))
                for ph in ('cruise', 'turn', 'doublet') for lw in ('PID', 'INDI') for r in range(re_)]
        rows = list(pool.imap_unordered(job, jobs, chunksize=1))
        C.write(os.path.join(out, 'R3_detection_recal.csv'), rows)
        log['R3'] = dict(runs=len(rows), wall_s=round(time.time() - t0))
        print('R3', log['R3'], flush=True)
    json.dump(log, open(os.path.join(out, 'log_recalibrage.json'), 'w'), indent=1)
