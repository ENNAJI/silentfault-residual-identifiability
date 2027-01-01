"""Campagnes complémentaires de B3-AST (jumeau A7, Skywalker X8), mêmes graines et plans que T1 (160 vols sans panne) et
T2 (180 pannes) :
  B3C1 dérapage sans l'état vrai : twin.AIRDATA 'beta_zero' (dérapage nul) et 'beta_ay' (accéléromètre latéral) ;
  B3C2 sensibilité aux réglages, seuils inchangés (8 et 30) : fenêtre roulis/tangage 40 et 160 échantillons (0,1 et 0,4 s ;
       publié 80), fenêtre longitudinale 200 et 800 (0,5 et 2 s ; publié 400), confirmation 10 et 40 (25 et 100 ms ; publié 20),
       calibration raccourcie [5, 9] s (publié [5, 14] s).
Usage : python3 campagnes_B3_complements.py [B3C1,B3C2] [reps]   -> ../../resultats/B3C1.csv, B3C2.csv
"""
import chemins  # noqa: F401
import json, os, sys, time
from multiprocessing import Pool

import timing
import twin as twin_mod
import campagnes_plante_independante as C
import campagnes_B1_B3 as B
from suivi_progress import suivre

DEFAUTS = twin_mod.Twin.__init__.__defaults__   # (div, t_cal, thr_att, thr_fx, win, win_fx, confirm, theta_tau)
VARIANTES = {
    'win 40': dict(win=40), 'win 160': dict(win=160),
    'win_fx 200': dict(win_fx=200), 'win_fx 800': dict(win_fx=800),
    'confirm 10': dict(confirm=10), 'confirm 40': dict(confirm=40),
    't_cal 5-9': dict(t_cal=(5.0, 9.0)),
}
NOMS = ('div', 't_cal', 'thr_att', 'thr_fx', 'win', 'win_fx', 'confirm', 'theta_tau')


def job(kw):
    kw = dict(kw)
    reglage = kw.pop('reglage', {})
    d = dict(zip(NOMS, DEFAUTS))
    d.update(reglage)
    twin_mod.Twin.__init__.__defaults__ = tuple(d[n] for n in NOMS)
    try:
        r = B.job(kw)
    finally:
        twin_mod.Twin.__init__.__defaults__ = DEFAUTS
    r.update(reglage=json.dumps(reglage))
    return r


def plan(name, reps):
    S14, S15 = [14000 + r for r in range(reps)], [15000 + r for r in range(reps)]
    base = B.ff(S15) + B.faults(S14)
    if name == 'B3C1':
        return [dict(j, airdata=a, tag=a) for a in ('beta_zero', 'beta_ay') for j in base]
    if name == 'B3C2':
        return [dict(j, reglage=v, tag=k) for k, v in VARIANTES.items() for j in base]
    raise ValueError(name)


if __name__ == '__main__':
    only = (sys.argv[1] if len(sys.argv) > 1 else 'B3C1,B3C2').split(',')
    reps = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    os.makedirs(B.OUT, exist_ok=True)
    timing.apply_hardware('H523')
    logf = os.path.join(B.OUT, 'log_campagnes_B1_B3.json')
    with Pool(os.cpu_count(), initializer=timing.apply_hardware, initargs=('H523',), maxtasksperchild=20) as pool:
        for name in only:
            jobs = plan(name, reps)
            t0 = time.time()
            rows = suivre(pool, job, jobs, f'{name} B3-AST ({len(jobs)} vols)')
            C.write(os.path.join(B.OUT, f'{name}.csv'), rows)
            log = json.load(open(logf)) if os.path.exists(logf) else {}
            log[name] = dict(runs=len(jobs), wall_s=round(time.time() - t0), reps=reps, date=time.strftime('%Y-%m-%d %H:%M'))
            json.dump(log, open(logf, 'w'), indent=1)
            print(name, log[name], flush=True)
