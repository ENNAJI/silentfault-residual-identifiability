"""Campagnes distinctes des articles B1 (réaction et sécurité) et B3 (identifiabilité), jumeau A7 sur Skywalker X8.

Plan : CAMPAGNES-DISTINCTES_B1-B3_2026-12-29.md. Simulateur copié de Campagnes-PlanteIndependante avec des extensions
dont les valeurs par défaut gardent le comportement publié : panne moteur partielle (block = poussée restante),
pannes intermittentes (intermittent = (on, off) s), panne simultanée 'MOTOR+ELEVON', turbulence 'light' et 'severe',
alarme moteur intempestive (twin['spurious'] = instant), variantes de données air du jumeau (twin.AIRDATA), hauteur
minimale après la panne (dh_min).

B3 (graines d'évaluation 14000+ pour les pannes, 15000+ pour les vols sans panne, comme T1/T2) :
  B3I1 ablation des données air : 'full', 'pitot', 'none' ; vols sans panne (100 s) et pannes (30 s)
  B3I2 amplitude : perte d'autorité restante 0,1–0,9 ; poussée restante 0, 0,25, 0,5, 0,75
  B3I3 turbulence : 'light', 'moderate', 'severe' ; vols sans panne et pannes
  B3I4 pannes intermittentes (moteur et autorité 0,3 ; 0,5/0,5, 1/1, 2/2 s) et simultanée moteur + élevon
B1 (vol avec panne et même vol rejoué sans panne : vols dangereux induits) :
  B1R1 réaction avec plante indépendante : sigma 0, 0,10, 0,20 ; sans et avec réaction
  B1R2 coût d'une alarme moteur intempestive : vols sans panne, instant tiré dans [15, 35] s ; sans et avec alarme
  B1R4 réaction aux élevons en manœuvre : blocage et perte d'autorité 0,3, phase doublet, 75 graines
  (B1R3 hauteur sol : analyse a posteriori de dh_min sur B1R1)
Usage : python3 campagnes_B1_B3.py [B3I1,B3I2,B3I3,B3I4,B1R1,B1R2,B1R4] [reps]
"""
import chemins  # noqa: F401
import json, os, signal, sys, time
from multiprocessing import Pool

import numpy as np

import timing
import twin as twin_mod
from experiments import _fault_job, _flight_job
import campagnes_plante_independante as C
from suivi_progress import suivre

OUT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'resultats'))
FAULTS = (('MOTOR', 0.0), ('ELEVON', 0.0), ('EFFLOSS', 0.3))
PHASES = ('cruise', 'turn', 'doublet')
LAWS = ('PID', 'INDI')


def job(kw):
    """Un vol (ou une paire avec/sans panne si pair=True), plante perturbée par sigma, variante de données air."""
    kw = dict(kw)
    sigma = kw.pop('sigma', 0.0)
    airdata = kw.pop('airdata', 'full')
    pair = kw.pop('pair', False)
    tag = kw.pop('tag', '')
    twin_mod.AIRDATA = airdata
    C.PERT.clear()
    C.PERT.update(C.factors(kw['seed'], sigma) if sigma > 0 else {})

    def _timeout(*_):
        raise TimeoutError('vol trop long')
    signal.signal(signal.SIGALRM, _timeout)
    signal.alarm(600)
    try:
        r = (_fault_job if pair else _flight_job)(kw)
    except Exception as e:  # avion perturbé instable avant la panne, ou vol trop long : compté à part
        r = dict(kw, twin=str(kw.get('twin')), error=type(e).__name__, unstable=True, unstable_before_fault=True,
                 twin_alarm='', twin_false_alarm=False)
    finally:
        signal.alarm(0)
    r.update(sigma=sigma, airdata=airdata, tag=tag, intermittent=str(kw.get('intermittent')))
    return r


def ff(seeds, winds=('moderate', 'gusts'), **extra):
    return [dict(arch='SMART', law=lw, profile=pr, wind=wd, seed=s, duration=100.0, twin=dict(react=False), cf_backup=True, **extra)
            for pr in ('rectangle', 'circle', 'climbturn', 'doublet') for wd in winds for lw in LAWS for s in seeds]


def faults(seeds, faults=FAULTS, phases=PHASES, wind='moderate', twin=None, **extra):
    twin = twin if twin is not None else dict(react=False)
    return [dict(arch='SMART', law=lw, profile=ph, wind=wind, seed=s, duration=30.0, fault=f, block=b, twin=twin, cf_backup=True,
                 design='V2', w_pitch=(1.0 if lw == 'PID' else 0.3), **extra)
            for f, b in faults for ph in phases for lw in LAWS for s in seeds]


def plan(name, reps):
    S14, S15 = [14000 + r for r in range(reps)], [15000 + r for r in range(reps)]
    if name == 'B3I1':
        return [dict(j, airdata=a, tag=a) for a in ('full', 'pitot', 'none') for j in ff(S15) + faults(S14)]
    if name == 'B3I2':
        return ([dict(j, tag=f'EFFLOSS {b:.1f}') for b in np.round(np.arange(0.1, 0.95, 0.1), 1) for j in faults(S14, faults=(('EFFLOSS', float(b)),))]
                + [dict(j, tag=f'MOTOR {b:.2f}') for b in (0.0, 0.25, 0.5, 0.75) for j in faults(S14, faults=(('MOTOR', b),))])
    if name == 'B3I3':
        return [dict(j, tag=w) for w in ('light', 'moderate', 'severe') for j in ff(S15, winds=(w,)) + faults(S14, wind=w)]
    if name == 'B3I4':
        jobs = [dict(j, tag=f'{f} intermittent {on}/{on}') for f, b in (('MOTOR', 0.0), ('EFFLOSS', 0.3)) for on in (0.5, 1.0, 2.0)
                for j in faults(S14, faults=((f, b),), intermittent=(on, on))]
        return jobs + [dict(j, tag='MOTOR+ELEVON') for j in faults(S14, faults=(('MOTOR+ELEVON', 0.0),))]
    if name == 'B1R1':
        return [dict(j, sigma=sg, pair=True, twin=tw, tag=f'sigma {sg} {"react" if tw else "none"}') for sg in (0.0, 0.10, 0.20)
                for tw in (None, dict(react=True)) for j in faults(S14)]
    if name == 'B1R2':
        rng = np.random.default_rng(2026)
        out = []
        for pr in ('rectangle', 'circle', 'climbturn', 'doublet'):
            for lw in LAWS:
                for s in [16000 + r for r in range(2 * reps)]:
                    ts = float(np.round(rng.uniform(15.0, 35.0), 2))
                    for spur in (False, True):
                        out.append(dict(arch='SMART', law=lw, profile=pr, wind='moderate', seed=s, duration=50.0, cf_backup=True,
                                        twin=dict(react=True, spurious=ts, mark=ts) if spur else dict(react=False, mark=ts), tag=f'spurious {spur} t={ts}'))
        return out
    if name == 'B1R4':
        return [dict(j, pair=True, twin=tw, tag=f'manoeuvre {"react" if tw else "none"}') for tw in (None, dict(react=True))
                for j in faults([17000 + r for r in range(int(7.5 * reps))], faults=(('ELEVON', 0.0), ('EFFLOSS', 0.3)), phases=('doublet',))]
    raise ValueError(name)


if __name__ == '__main__':
    only = (sys.argv[1] if len(sys.argv) > 1 else 'B3I1,B3I2,B3I3,B3I4,B1R1,B1R2,B1R4').split(',')
    reps = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    os.makedirs(OUT, exist_ok=True)
    timing.apply_hardware('H523')
    logf = os.path.join(OUT, 'log_campagnes_B1_B3.json')
    log = json.load(open(logf)) if os.path.exists(logf) else {}
    with Pool(os.cpu_count(), initializer=timing.apply_hardware, initargs=('H523',), maxtasksperchild=20) as pool:
        for name in only:
            jobs = plan(name, reps)
            t0 = time.time()
            rows = suivre(pool, job, jobs, f'{name} B1/B3 ({len(jobs)} vols)')
            C.write(os.path.join(OUT, f'{name}.csv'), rows)
            log[name] = dict(runs=len(jobs), wall_s=round(time.time() - t0), reps=reps, date=time.strftime('%Y-%m-%d %H:%M'))
            json.dump(log, open(logf, 'w'), indent=1)
            print(name, log[name], flush=True)
