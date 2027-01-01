"""Agent jumeau numérique embarqué A7 (article X1-c).

A7 écoute le bus : état estimé (A3), gyromètres et accéléromètres, commandes de A1 (trame publiée à chaque cycle) et
consignes de A2. Il évalue, avec le modèle NOMINAL du X8 (sans connaître ni les pannes ni l'écart de modèle de l'avion
simulé), l'accélération angulaire et la force spécifique longitudinale attendues pour les commandes reçues, et :
  1. détecte les pannes silencieuses par CUSUM sur les résidus normalisés (mesuré − attendu) ;
  2. estime en ligne l'efficacité des gouvernes (roulis, tangage) et la transmet à A1 (INDI) à 1 Hz ;
  3. choisit le mode de repli par simulation anticipée des modes candidats (stabilisé, attente, plané).
A7 n'entre jamais dans la boucle de A1 : ses sorties sont des alertes (vers A6) et des paramètres lents.
"""
import copy
import math

import numpy as np

import aircraft
from aircraft import P, rk4, air_data, sat

x8 = aircraft.module()  # module de la cellule active (x8 par défaut)
from control import SecondOrderFilter, DT

NOM = dict(P)
NOM_G = [x8.G1, x8.G2, x8.G3, x8.G4, x8.G5, x8.G6, x8.G7, x8.G8]


# campagnes B3-I1 : 'full' (Pitot + incidence reconstruite, défaut publié), 'pitot' (Pitot seul), 'none' (aucune donnée air) ;
# B3-AST : 'beta_zero' et 'beta_ay' (incidence reconstruite, dérapage sans l'état vrai : nul, ou depuis l'accéléromètre latéral)
AIRDATA = 'full'

class _Nominal:
    """Contexte : modèle nominal, sans panne (le jumeau ignore l'état réel de l'avion)."""

    def __enter__(self):
        self.s = (dict(x8.PP), list(x8.PG), x8.STUCK, x8.MOTOR_OFF, x8.EFF_L, getattr(x8, 'MOTOR_K', 1.0))
        x8.PP.clear()
        x8.PP.update(NOM)
        x8.PG[:] = NOM_G
        x8.STUCK, x8.MOTOR_OFF, x8.EFF_L = None, False, None
        x8.MOTOR_K = 1.0  # panne partielle : le jumeau garde la poussée nominale

    def __exit__(self, *a):
        pp, pg, x8.STUCK, x8.MOTOR_OFF, x8.EFF_L, x8.MOTOR_K = self.s
        x8.PP.clear()
        x8.PP.update(pp)
        x8.PG[:] = pg


def specific_force_x(x, wb):
    fx = x8.forces_moments(x, wb)[0]
    return (fx + x8.PP['m'] * x8.PP['g'] * math.sin(x[7])) / x8.PP['m']


class Twin:
    def __init__(self, tr, div=1, t_cal=(5.0, 14.0), thr_att=8.0, thr_fx=30.0, win=80, win_fx=400, confirm=20, theta_tau=5.0):
        self.div, self.dt = div, DT * div
        self.t_cal, self.thr_att, self.thr_fx, self.win, self.win_fx, self.confirm = t_cal, thr_att, thr_fx, win, win_fx, confirm
        self.fxbuf = []
        self.sig_floor = np.array([1.5, 0.06, 0.04])  # roulis (rad/s²), tangage (rad/s²), force longitudinale (m/s²)
        self.track = 1.0 / (5.0 * 400.0 / div)  # gain du suivi de moyenne (constante de temps 5 s)
        self.zbuf = []
        self.uc_hist = []
        self.L_ok = None
        self.cnt = 0
        self.fw = [SecondOrderFilter(40.0, 0.8, dt=self.dt) for _ in range(2)]   # gyromètres p, q -> dérivée
        self.fp = [SecondOrderFilter(40.0, 0.8, dt=self.dt) for _ in range(3)]   # prédictions p', q', fx (même filtre)
        self.fc = [SecondOrderFilter(40.0, 0.8, dt=self.dt) for _ in range(2)]   # part due aux commandes (recalage)
        self.fa = SecondOrderFilter(40.0, 0.8, dt=self.dt)                       # accéléromètre longitudinal
        self.um = [0.0, tr['de'], 0.0, tr['dt']]                                 # modèle de servos / moteur
        self.al_trim = tr.get('alpha', tr.get('theta', 0.0))  # vol de trim en palier : incidence = assiette
        self.u0 = [0.0, tr['de'], 0.0, tr['dt']]
        self.var = np.zeros(3)
        self.mean = np.zeros(3)
        self.ncal = 0
        self.S = np.zeros((3, 2))
        self.alarm = None
        self.t_alarm = None
        self.hist = []
        self.theta = np.array([1.0, 1.0])
        self.Pth = np.array([100.0, 100.0])
        self.lam = 1.0 - self.dt / theta_tau
        self.L_est = []
        self.zmax = np.zeros(3)
        self.zwmax = np.zeros(3)  # maximum des moyennes fenêtrées testées (sortie de diagnostic)

    def step(self, t, x, est, gyro, acc_meas, ucmd, wind_b):
        """Un pas du jumeau (appelé tous les div cycles de A1). Renvoie l'alerte éventuelle ('ACT' ou 'MOTOR')."""
        a = 1.0 - math.exp(-self.dt / x8.P['tau_servo'])  # servos et moteur : premier ordre, discrétisation exacte
        da_s, de_s = x8.mix_limit(ucmd[0], ucmd[1])           # saturation des élevons, comme sur l'avion
        ucmd = [da_s, de_s, 0.0, sat(ucmd[3], 0.0, 1.0)]
        self.um = [m + a * (c - m) for m, c in zip(self.um, ucmd)]
        self.uc_hist.append(ucmd[0] if P.get('has_rudder') else ucmd[1] + ucmd[0])  # commande de la gouverne gauche (aileron ; élevon = δe + δa)
        if len(self.uc_hist) > self.win:
            self.uc_hist.pop(0)
        # données air reconstruites : vitesse air mesurée par A3 (Pitot), incidence déduite de l'accéléromètre normal
        # (portance ≈ -m fz, coefficients nominaux) ; les rafales dans l'axe et verticales sont ainsi en partie captées
        ax_meas, ay_meas, az_meas = acc_meas
        Va_m = max(est['Va'], 8.0) if AIRDATA != 'none' else P['V_trim']
        qS = 0.5 * P['rho'] * Va_m ** 2 * P['S']
        de_m, da_m = self.um[1], self.um[0]
        CL = -P['m'] * az_meas / qS
        al_h = (CL - P['CL0'] - P['CLq'] * P['c'] / (2 * Va_m) * gyro[1] - P['CLde'] * de_m) / P['CLa']
        # dérapage : cinématique (vitesse et vent moyen) ; sa reconstruction par l'accélération latérale est mal
        # conditionnée (C_Yβ petit) et le moment de roulis y est très sensible
        rk = (x[3] - wind_b[0], x[4] - wind_b[1], x[5] - wind_b[2])
        be_h = math.asin(sat(rk[1] / max(math.sqrt(rk[0] ** 2 + rk[1] ** 2 + rk[2] ** 2), 1.0), -1.0, 1.0))
        al_h, be_h = sat(al_h, -0.3, 0.3), sat(be_h, -0.3, 0.3)
        if AIRDATA in ('pitot', 'none'):  # ablation : incidence de trim, dérapage nul (pas de reconstruction)
            al_h, be_h = self.al_trim, 0.0
        elif AIRDATA == 'beta_zero':  # B3-AST : dérapage par capteurs seuls, hypothèse de vol symétrique
            be_h = 0.0
        elif AIRDATA == 'beta_ay':    # B3-AST : dérapage inversé depuis l'accéléromètre latéral (coefficients nominaux)
            bV = P['b'] / (2 * Va_m)
            be_h = sat((P['m'] * ay_meas / qS - P['CY0'] - P['CYp'] * bV * gyro[0] - P['CYr'] * bV * gyro[2]
                        - P['CYda'] * da_m) / P['CYb'], -0.3, 0.3)
        rel = (Va_m * math.cos(al_h) * math.cos(be_h), Va_m * math.sin(be_h), Va_m * math.sin(al_h) * math.cos(be_h))
        wind_b = (x[3] - rel[0], x[4] - rel[1], x[5] - rel[2])
        xe = list(x)
        xe[6], xe[7] = est['phi'], est['theta']
        xe[9], xe[10], xe[11] = gyro
        xe[12], xe[13], xe[15] = self.um[0], self.um[1], self.um[3]
        with _Nominal():
            d = x8.deriv(xe, self.um, wind_b)
            x0 = list(xe)
            x0[12], x0[13] = self.u0[0], self.u0[1]
            d0 = x8.deriv(x0, self.u0, wind_b)
            fx_pred = specific_force_x(xe, wind_b)
        meas = [self.fw[0].step(gyro[0])[1], self.fw[1].step(gyro[1])[1], self.fa.step(ax_meas)[0]]
        pred = [self.fp[0].step(d[9])[0], self.fp[1].step(d[10])[0], self.fp[2].step(fx_pred)[0]]
        ctrl = [self.fc[0].step(d[9] - d0[9])[0], self.fc[1].step(d[10] - d0[10])[0]]
        r = np.array(meas) - np.array(pred)
        # recalage de l'efficacité (moindres carrés récursifs scalaires, garde d'excitation)
        for i in range(2):
            c = ctrl[i]
            if abs(c) > 0.3:
                y = meas[i] - (pred[i] - c)
                kk = self.Pth[i] * c / (self.lam + c * self.Pth[i] * c)
                self.theta[i] = sat(self.theta[i] + kk * (y - self.theta[i] * c), 0.3, 3.0)
                self.Pth[i] = (self.Pth[i] - kk * c * self.Pth[i]) / self.lam
        # calibration des résidus sans panne, puis CUSUM bilatéral
        if self.t_cal[0] <= t < self.t_cal[1]:
            self.ncal += 1
            dlt = r - self.mean
            self.mean += dlt / self.ncal
            self.var += (dlt * (r - self.mean) - self.var) / self.ncal
            return None
        if t < self.t_cal[1] or self.ncal < 10:
            return None
        # écart-type : plancher par voie (médiane des vols de calibration, graines 12100+) ; 9 s de vol ne suffisent pas à
        # estimer la turbulence, l'écart-type calibré varie d'un facteur 3 d'un vol à l'autre
        z = (r - self.mean) / np.maximum(np.sqrt(self.var + 1e-9), self.sig_floor)
        self.zmax = np.maximum(self.zmax, np.abs(z))
        self.hist.append((t, *z))
        self.zbuf.append(z)
        if len(self.zbuf) > self.win:
            self.zbuf.pop(0)
        zm = np.mean(self.zbuf, axis=0)  # moyenne glissante des résidus normalisés (0,2 s)
        self.fxbuf.append(z[2])
        if len(self.fxbuf) > self.win_fx:
            self.fxbuf.pop(0)
        zm[2] = np.mean(self.fxbuf)  # voie longitudinale : 1 s (une panne moteur est persistante, les pics de manœuvre brefs)
        self.zwmax = np.maximum(self.zwmax, np.abs(zm))
        # suivi lent de la moyenne roulis/tangage (5 s) : absorbe la dérive due à la turbulence basse fréquence, inconnue
        # du jumeau, qui fausse le dérapage cinématique ; gelé dès qu'une alarme se prépare (une panne est un saut brusque)
        if np.abs(zm[:2]).max() < 0.5 * self.thr_att:
            self.mean[:2] += (r[:2] - self.mean[:2]) * self.track
            # variance suivie de même (constante 20 s) : la normalisation suit l'intensité de la turbulence
            self.var[:2] += ((r[:2] - self.mean[:2]) ** 2 - self.var[:2]) * self.track / 4.0
        if abs(zm[2]) < 0.5 * self.thr_fx:  # idem pour la force longitudinale (vent dans l'axe, poussée hors modèle)
            self.mean[2] += (r[2] - self.mean[2]) * self.track
        # position réelle de l'élevon gauche déduite du résidu (si l'élevon droit répond normalement)
        qb = 0.5 * P['rho'] * max(est['Va'], 10.0) ** 2
        g11 = qb * P['S'] * P['b'] * (x8.G3 * P['Clda'] + x8.G4 * P['Cnda'])
        g22 = qb * P['S'] * P['c'] * P['Cmde'] / P['Jy']
        # avion classique (T-28, X1-c V12) : l'aileron gauche n'agit qu'en roulis, effet (δG + δD)/2 avec δD = commande
        vL = np.array([0.5 * g11, 0.0]) if P.get('has_rudder') else np.array([0.5 * g11, 0.5 * g22])
        uL = self.um[0] if P.get('has_rudder') else self.um[1] + self.um[0]
        dLact = (vL @ (r[:2] - self.mean[:2])) / (vL @ vL)  # résidu centré (moyenne de calibration retirée)
        self.L_est.append(uL + dLact)
        if abs(z[0]) < 2.0 and abs(z[1]) < 2.0:  # dernier instant « normal » : position commandée de la gouverne gauche
            self.L_ok = uL
        if len(self.L_est) > self.win:
            self.L_est.pop(0)
        if self.alarm is None and len(self.zbuf) == self.win:
            cls = 'ACT' if np.abs(zm[:2]).max() > self.thr_att else ('MOTOR' if zm[2] < -self.thr_fx else None)
            self.cnt = self.cnt + 1 if cls else 0
            if self.cnt >= self.confirm:                  # confirmation sur 50 ms
                self.alarm, self.t_alarm = cls, t
        return self.alarm

    def is_jam(self):
        """Blocage si l'élevon gauche a été commandé de façon variée (> 1°) alors que sa position estimée est restée figée."""
        if len(self.L_est) < self.win:
            return False
        sc, se = float(np.std(self.uc_hist)), float(np.std(self.L_est))
        return sc > math.radians(1.0) and se < 0.3 * sc

    def jam_position(self):
        """Position de blocage estimée par l'équation (3) (médiane sur la fenêtre)."""
        return float(np.median(self.L_est)) if self.L_est else None  # médiane sur 0,2 s (erreur typique 3-5°, cf. article)


def rollout(x, att, tecs, tr, wind_b, mode, motor_off, duration=10.0):
    """Simulation anticipée (modèle nominal, commande copiée) d'un mode de repli ; renvoie (perte d'altitude, inclinaison
    max, vitesse min). Les commandes sont celles des modes de repli de A1/A2."""
    xr = list(x)
    a = copy.deepcopy(att)
    te = copy.deepcopy(tecs)
    h0 = -xr[2]
    bank, vmin = 0.0, 1e9
    n = int(duration / DT)
    u = [0.0, tr['de'], 0.0, tr['dt']]
    with _Nominal():
        x8.MOTOR_OFF = motor_off
        for k in range(n):
            Va, al, be = air_data(xr, wind_b)
            if k % 8 == 0:
                if mode == 'GLIDE':
                    thc, dtc = te.step(-xr[2], 0.0, Va, h0, P['V_trim'], glide=True)
                    phc = 0.0
                elif mode == 'LOITER':
                    phc, thc, dtc = math.radians(15.0), tr['theta'] + 0.02, tr['dt'] + 0.05
                else:
                    phc, thc, dtc = 0.0, tr['theta'] + 0.03, tr['dt']
            est = dict(phi=xr[6], theta=xr[7], Va=Va)
            qb = 0.5 * P['rho'] * max(Va, 10.0) ** 2
            surf = a.step(est, xr[9:12], xr[12:15], phc, thc, Va, qb)
            u = surf + [dtc]
            xr = rk4(xr, u, wind_b, DT)
            bank = max(bank, abs(math.degrees(xr[6])))
            vmin = min(vmin, Va)
            if abs(xr[6]) > math.radians(85) or Va < 0.5 * P['V_trim']:
                return 1e3, 90.0, Va
    return h0 - (-xr[2]), bank, vmin


def choose_mode(x, att, tecs, tr, wind_b, motor_off, candidates=('STAB', 'LOITER', 'GLIDE')):
    """Mode de repli minimisant la perte d'altitude sous contraintes (inclinaison < 45°, vitesse > vitesse minimale)."""
    res = {m: rollout(x, att, tecs, tr, wind_b, m, motor_off) for m in candidates}
    ok = {m: v for m, v in res.items() if v[1] < 45.0 and v[2] > P['V_min']}
    pool = ok or res
    return min(pool, key=lambda m: pool[m][0]), res
