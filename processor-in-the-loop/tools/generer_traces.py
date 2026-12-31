"""Traces de référence pour la validation du jumeau A7 sur microcontrôleur (FIT IoT-LAB).

Fait voler le simulateur X1-c (Skywalker X8) et enregistre, à chaque pas du jumeau (400 Hz), ses 20 entrées et ses sorties
de référence (résidus normalisés z, alarme) calculées par le jumeau Python en double précision.
Fichier binaire par vol : en-tête (magic 'A7TR', version, nb de pas, trim de, trim dt) puis, par pas, 20 float32 d'entrée
et 4 float32 de référence (z0, z1, z2, alarme 0/1/2 ; z = nan avant la fin de la calibration).
Entrées : t, u, v, w, phi_est, theta_est, Va_est, p, q, r (gyro), ax, ay, az (accéléromètres), da, de, dr, dt (commandes),
wind_b (3) — le pas du jumeau n'utilise de l'état vrai que u, v, w (dérapage cinématique).
Usage : python3 generer_traces.py [dossier de sortie] [lot44]
"""
import os, struct, sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.normpath(os.path.join(HERE, '..', '..', 'Campagnes-B1-B3', 'simulateur'))
sys.path.insert(0, SIM)
sys.path.insert(0, os.path.join(SIM, 'X1-c'))
import chemins  # noqa: F401,E402
import numpy as np  # noqa: E402
import timing  # noqa: E402
import twin as twin_mod  # noqa: E402
from flight import run  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'traces')
CODE = {None: 0.0, 'ACT': 1.0, 'MOTOR': 2.0}
REC = []
_orig_step = twin_mod.Twin.step
_orig_init = twin_mod.Twin.__init__
TRIM = {}


def _init(self, tr, *a, **k):
    TRIM['de'], TRIM['dt'] = tr['de'], tr['dt']
    _orig_init(self, tr, *a, **k)


def _step(self, t, x, est, gyro, acc_meas, ucmd, wind_b):
    n_hist = len(self.hist)
    al = _orig_step(self, t, x, est, gyro, acc_meas, ucmd, wind_b)
    z = self.hist[-1][1:] if len(self.hist) > n_hist else (float('nan'),) * 3
    REC.append([t, x[3], x[4], x[5], est['phi'], est['theta'], est['Va'], *gyro, *acc_meas, *ucmd[:4], *wind_b, *z, CODE[self.alarm]])
    return al


twin_mod.Twin.__init__ = _init
twin_mod.Twin.step = _step

FLIGHTS = [
    ('nofault_rect_PID', dict(profile='rectangle', law='PID', seed=15000, duration=30.0)),
    ('motor_cruise_PID', dict(profile='cruise', law='PID', seed=14000, duration=30.0, fault='MOTOR', block=0.0)),
    ('jam_cruise_PID', dict(profile='cruise', law='PID', seed=14000, duration=30.0, fault='ELEVON', block=0.0)),
    ('effloss_turn_INDI', dict(profile='turn', law='INDI', seed=14001, duration=30.0, fault='EFFLOSS', block=0.3, w_pitch=0.3)),
    ('motor_doublet_INDI', dict(profile='doublet', law='INDI', seed=14002, duration=30.0, fault='MOTOR', block=0.0, w_pitch=0.3)),
]

if len(sys.argv) > 2 and sys.argv[2] == 'lot44':   # équivalence à grande échelle : vols sans panne de T1, pannes de T2
    FLIGHTS = [(f'T1_{pr}_{lw}', dict(profile=pr, law=lw, seed=15000, duration=30.0))
               for pr in ('rectangle', 'circle', 'climbturn', 'doublet') for lw in ('PID', 'INDI')]
    FLIGHTS += [(f'T2_{f}_{ph}_{lw}_{s}', dict(profile=ph, law=lw, seed=s, duration=30.0, fault=f, block=b, w_pitch=(1.0 if lw == 'PID' else 0.3)))
                for f, b in (('MOTOR', 0.0), ('ELEVON', 0.0), ('EFFLOSS', 0.3)) for ph in ('cruise', 'turn', 'doublet')
                for lw in ('PID', 'INDI') for s in (14000, 14001)]

if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    timing.apply_hardware('H523')
    for name, kw in FLIGHTS:
        REC.clear()
        r = run(arch='SMART', wind='moderate', twin=dict(react=False), cf_backup=True, design='V2', **kw)
        a = np.array(REC, dtype=np.float64)
        with open(os.path.join(OUT, name + '.a7tr'), 'wb') as f:
            f.write(b'A7TR' + struct.pack('<IIff', 1, len(a), TRIM['de'], TRIM['dt']))
            f.write(a.astype('<f4').tobytes())
        print(f"{name:22} pas {len(a):6}  alarme {r.get('twin_alarm') or '-':5} délai {r.get('twin_detect_ms', float('nan')):8.1f} ms  fausse alarme {r.get('twin_false_alarm')}", flush=True)
