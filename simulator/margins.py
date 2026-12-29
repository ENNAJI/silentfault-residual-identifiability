"""Marges de stabilité analytiques des boucles de vitesse angulaire (PID et INDI) du X8 au point d'équilibre.

Modèles linéaires au vol en palier à 18 m/s : roulis p' = Lp p + Ld da (mode de roulis pur) ; tangage à courte
période a' = Za a + q, q' = Ma a + Mq q + Md de. Servo A(s) = 1/(tau s + 1) ; filtres INDI F(s) du 2e ordre
(40 rad/s, 0,8). Boucle ouverte coupée à la commande de gouverne :
  PID  : L(s) = (Kp + Ki/s) A(s) |P(s)| (séquencement s(q) = 1 au point de réglage) ;
  INDI : L(s) = (Kv + s) F(s) P(s) A(s) / (g (1 - F(s) Am(s))), Am = A (modèle d'actionneur exact ou mesure).
Sorties : pulsation de coupure, marge de phase, marge de gain, marge de retard = PM / wc.
Usage : python3 margins.py --version 7   (écrit results/V7/margins.json)
"""
import argparse
import json
import math
import os

import numpy as np

from aircraft import P, trim, G3, G4
from control import GAINS

HERE = os.path.dirname(os.path.abspath(__file__))


def plants(V=None):
    x, t = trim() if V is None else trim(V, 100.0)
    V = t['V']
    qS = 0.5 * P['rho'] * V * V * P['S']
    Lp = qS * P['b'] * P['b'] / (2 * V) * (G3 * P['Clp'] + G4 * P['Cnp'])
    Ld = qS * P['b'] * (G3 * P['Clda'] + G4 * P['Cnda'])
    Za = -qS * P['CLa'] / (P['m'] * V)
    Ma = qS * P['c'] * P['Cma'] / P['Jy']
    Mq = qS * P['c'] * P['c'] / (2 * V) * P['Cmq'] / P['Jy']
    Md = qS * P['c'] * P['Cmde'] / P['Jy']
    roll = lambda s: Ld / (s - Lp)
    pitch = lambda s: Md * (s - Za) / ((s - Za) * (s - Mq) - Ma)  # q / de
    return dict(roll=(roll, Ld), pitch=(pitch, Md)), dict(Lp=Lp, Ld=Ld, Za=Za, Ma=Ma, Mq=Mq, Md=Md)


def margins(Lfun, w):
    s = 1j * w
    Lw = np.array([Lfun(si) for si in s])
    mag, ph = np.abs(Lw), np.unwrap(np.angle(Lw))
    i = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if not len(i):
        return None
    i = i[-1]
    f = (math.log(mag[i]) - 0.0) / (math.log(mag[i]) - math.log(mag[i + 1]))
    wc = math.exp(math.log(w[i]) + f * (math.log(w[i + 1]) - math.log(w[i])))
    phc = ph[i] + f * (ph[i + 1] - ph[i])
    pm = math.degrees(phc) + 180.0
    while pm > 180:
        pm -= 360
    j = np.where((ph[:-1] + math.pi) * (ph[1:] + math.pi) <= 0)[0]
    gm = -20 * math.log10(mag[j[0]]) if len(j) else float('inf')
    return dict(wc=wc, pm_deg=pm, gm_db=gm, delay_margin_ms=math.radians(pm) / wc * 1e3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--version', type=int, required=True)
    a = ap.parse_args()
    pl, coef = plants()
    tau = P['tau_servo']
    A = lambda s: 1.0 / (tau * s + 1.0)
    F = lambda s: 40.0 ** 2 / (s * s + 2 * 0.8 * 40.0 * s + 40.0 ** 2)
    w = np.logspace(-1, 3, 20000)
    out = {'coefficients': coef}
    for ax, gk, kv in (('roll', 'p', GAINS['knu'][0]), ('pitch', 'q', GAINS['knu'][1])):
        Pf, g = pl[ax]
        kp, ki = GAINS[gk]
        pid = lambda s, Pf=Pf, kp=kp, ki=ki: (kp + ki / s) * A(s) * abs(1.0) * Pf(s) * (1 if g > 0 else -1)
        indi = lambda s, Pf=Pf, g=g, kv=kv: (kv + s) * F(s) * Pf(s) * A(s) / (g * (1 - F(s) * A(s)))
        out[ax] = {'PID': margins(pid, w), 'INDI': margins(indi, w)}
    if a.version >= 8:  # V8 : marges sur l'enveloppe de vol (séquencement du PID sur la pression dynamique)
        out['envelope'] = {}
        for V in (12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0):
            plV, _ = plants(V)
            sch = min(2.0, max(0.5, (P['V_trim'] / V) ** 2))  # s(q) = q_ref / q, borné à [0,5 ; 2]
            row = {}
            for ax, gk, kv in (('roll', 'p', GAINS['knu'][0]), ('pitch', 'q', GAINS['knu'][1])):
                Pf, g = plV[ax]
                kp, ki = GAINS[gk]
                pid = lambda s, Pf=Pf, kp=kp, ki=ki, g=g: sch * (kp + ki / s) * A(s) * Pf(s) * (1 if g > 0 else -1)
                indi = lambda s, Pf=Pf, g=g, kv=kv: (kv + s) * F(s) * Pf(s) * A(s) / (g * (1 - F(s) * A(s)))
                row[ax] = {'PID': margins(pid, w), 'INDI': margins(indi, w)}
            out['envelope'][f'{V:g}'] = row
    if a.version >= 9:  # V9 : échelles de temps -> marge de retard de la boucle fermée par chaque lien
        ka = 4.0  # gain de la boucle d'angle (s^-1)
        out['timescales'] = {}
        for ax, gk, kv in (('roll', 'p', GAINS['knu'][0]), ('pitch', 'q', GAINS['knu'][1])):
            for V in (12.0, 18.0):
                plV, _ = plants(V)
                Pf, g = plV[ax]
                sch = min(2.0, max(0.5, (P['V_trim'] / V) ** 2))
                kp, ki = GAINS[gk]
                Lr = {'PID': lambda s, Pf=Pf, kp=kp, ki=ki, g=g: sch * (kp + ki / s) * A(s) * Pf(s) * (1 if g > 0 else -1),
                      'INDI': lambda s, Pf=Pf, g=g, kv=kv: (kv + s) * F(s) * Pf(s) * A(s) / (g * (1 - F(s) * A(s)))}
                for lw, L in Lr.items():
                    ang = lambda s, L=L: ka / s * L(s) / (1 + L(s))  # boucle d'angle autour de la boucle de vitesse fermée
                    out['timescales'][f'angle_{ax}_{lw}_{V:g}'] = margins(ang, w)
        # guidage L1 : boucle du 2e ordre (pulsation 2 pi / T, amortissement 0,75 ; T = 15 s)
        wn, zt = 2 * math.pi / 15.0, 0.75
        out['timescales']['guidance_L1'] = margins(lambda s: wn * wn / (s * (s + 2 * zt * wn)), np.logspace(-3, 2, 20000))
    d = os.path.join(HERE, 'results', f'V{a.version}')
    os.makedirs(d, exist_ok=True)
    json.dump(out, open(os.path.join(d, 'margins.json'), 'w'), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
