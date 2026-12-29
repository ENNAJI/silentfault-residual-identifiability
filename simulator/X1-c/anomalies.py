"""Scénarios d'anomalies par composant, sans et avec agent jumeau (article X1-c, annexe C).

Simulateur de scénarios autonome : même modèle d'avion (x8), mêmes lois (Attitude PID, TECS, guidage L1) et même jumeau
(twin.Twin) que les campagnes, avec des capteurs propres à chaque agent (IMU de A1, de A1' et de A3, Pitot, GNSS, module de
puissance), une batterie simple et une radio. Le modèle temporel du bus n'est pas représenté (échelle de temps des
scénarios : la seconde). Les fonctions du jumeau propres à chaque composant sont décrites dans JUMEAU ci-dessous et dans
l'annexe C de l'article. Les résultats sont ceux de ce simulateur ; aucun n'est imposé.

Usage : python3 anomalies.py [composants] [--seeds N]   (écrit results/anomalies.json et results/anomalies_series.json)
"""
import chemins  # noqa: F401  noyau du simulateur : <racine>/simulation/
import json
import math
import os
import sys

import numpy as np

import aircraft
from aircraft import P, trim, rk4, air_data, sat
from control import Attitude, TECS, L1Guidance, roll_command, DT
from flight import forces_moments_nongrav
import twin as twin_mod

HERE = os.path.dirname(os.path.abspath(__file__))
x8 = aircraft.module()  # module de la cellule active (x8 par défaut ; t28 pour X1-c V12)
H0, V_C = 100.0, P['V_trim']

# composant : (profil, instant de la panne, durée, description de la panne)
CASES = {
    'pitot':  ('cruise', 20.0, 45.0, 'partial blockage of the Pitot tube: the measured airspeed falls to 60 % of the true one'),
    'imu_a1': ('cruise', 20.0, 45.0, 'roll gyroscope of the A1 inertial unit stuck at full scale, +2000 deg/s (A1 stays alive)'),
    'imu_a1b': ('cruise', 15.0, 45.0, "roll gyroscope of the A1' inertial unit stuck at full scale (latent), then crash of A1 at 25 s"),
    'prop':   ('climbturn', 20.0, 45.0, 'propeller blade loss: thrust reduced to 25 % and vibration proportional to throttle'),
    'power':  ('cruise', 20.0, 45.0, 'power-module voltage sensor drifts low at 1 V/s (up to 4 V below the true pack voltage)'),
    'motor':  ('cruise', 20.0, 45.0, 'motor failure: thrust drops to zero while the propulsion agent stays alive'),
    'servo':  ('doublet', 20.0, 45.0, 'left elevon servo jammed at its current position' if P['name'] == 'Skywalker X8'
               else 'left aileron servo jammed at neutral'),
    'gnss':   ('line', 20.0, 45.0, 'GNSS position jump of 80 m to the east (multipath or spoofing), velocity unaffected'),
    'radio':  ('line', 20.0, 60.0, 'telemetry link lost (radio silent) while the communication agent stays alive'),
}
WIND = (5.0, 1.0, 0.7)   # vent moyen (du nord), turbulence horizontale et verticale (m/s) : turbulence modérée
V_CRIT = 13.2            # seuil « batterie critique » de A4/A6 (V, 4S)


class Battery:
    """Batterie 4S simple : tension à vide fonction de l'état de charge, résistance interne, capacité 5 Ah."""

    def __init__(self, soc=0.8):
        self.soc, self.R, self.Q = soc, 0.03, 5.0 * 3600

    def ocv(self, soc):
        return 13.6 + 3.0 * soc        # 13,6 V vide (3,4 V/élément) à 16,6 V plein [hypothèse]

    def step(self, p_elec, dt):
        v = self.ocv(self.soc)
        i = p_elec / max(v, 10.0)
        self.soc -= i * dt / self.Q
        return v - self.R * i, i


def thrust(Va, dt_):
    if hasattr(x8, 'thrust_per_mass'):  # T-28 : poussée identifiée sur les journaux ALFA
        return x8.PP['m'] * x8.thrust_per_mass(dt_, Va)
    pp = x8.PP
    Vd = Va + dt_ * (pp['kmotor'] - Va)
    return 0.5 * pp['rho'] * pp['Sprop'] * pp['Cprop'] * Vd * (Vd - Va)


def run(case, twin_on, seed=0, series=False):
    prof, t_f, dur, _ = CASES[case]
    rng = np.random.default_rng([seed, 11])
    rng_w = np.random.default_rng([seed, 13])
    x, tr = trim(V_C, H0)
    x = list(x)
    att, att_b = Attitude('PID', tr), Attitude('PID', tr)   # A1 et A1' (redondance chaude, même loi)
    tecs, l1 = TECS(tr), L1Guidance()
    tw = twin_mod.Twin(tr) if case in ('motor', 'servo') else None
    bat = Battery()
    x8.MOTOR_OFF, x8.EFF_L, x8.STUCK = False, None, None
    gust = [0.0, 0.0, 0.0]
    Vw, s_uv, s_w = WIND
    wind_ned = (-Vw, 0.0, 0.0)
    mode, active, t_det, reason = 'NOMINAL', 'A1', None, ''
    phi_c, th_c, dt_c = 0.0, tr['theta'], tr['dt']
    thr_eff = 1.0
    va_bias_flag = False
    # états des fonctions du jumeau
    st = dict(va_err=0.0, vote=[0.0, 0.0], dr=None, pos_gnss_ok=True, eta=1.0, P_eta=10.0, link_age=0.0, vres=0.0,
              soc_pred=bat.soc, jam=None, L0=None, a1p_src='own', crash=False, low_batt=False)
    gnss_off = 0.0
    out, unsafe, unstable = [], False, False
    va_max, h_min, att_err, thr_log = 0.0, 1e9, [], []
    h_f, x_f = None, None
    n = int(dur / DT)
    u_prev = [0.0, tr['de'], 0.0, tr['dt']]
    for k in range(n):
        t = k * DT
        Va_t, al, be = air_data(x, (0, 0, 0))
        a_u, a_w = math.exp(-max(Va_t, 10) * DT / 200.0), math.exp(-max(Va_t, 10) * DT / 50.0)
        gust[0] = a_u * gust[0] + s_uv * math.sqrt(1 - a_u ** 2) * rng_w.normal()
        gust[1] = a_u * gust[1] + s_uv * math.sqrt(1 - a_u ** 2) * rng_w.normal()
        gust[2] = a_w * gust[2] + s_w * math.sqrt(1 - a_w ** 2) * rng_w.normal()
        ph, th, ps = x[6], x[7], x[8]
        c1, s1, c2, s2, c3, s3 = math.cos(ph), math.sin(ph), math.cos(th), math.sin(th), math.cos(ps), math.sin(ps)
        wn, we, wd = wind_ned
        wmb = (c2 * c3 * wn + c2 * s3 * we - s2 * wd, (s1 * s2 * c3 - c1 * s3) * wn + (s1 * s2 * s3 + c1 * c3) * we + s1 * c2 * wd,
               (c1 * s2 * c3 + s1 * s3) * wn + (c1 * s2 * s3 - s1 * c3) * we + c1 * c2 * wd)
        wb = (wmb[0] + gust[0], wmb[1] + gust[1], wmb[2] + gust[2])
        Va, al, be = air_data(x, wb)
        fault = t >= t_f
        # --- vitesses sol et position vraies
        R = np.array([[c2 * c3, s1 * s2 * c3 - c1 * s3, c1 * s2 * c3 + s1 * s3], [c2 * s3, s1 * s2 * s3 + c1 * c3, c1 * s2 * s3 - s1 * c3],
                      [-s2, s1 * c2, c1 * c2]])
        vned = R @ np.array(x[3:6])
        # --- capteurs (bruits tirés à chaque pas pour garder le même flux aléatoire avec et sans jumeau)
        nz = rng.normal(size=12)
        vib = 0.0
        if case == 'prop' and fault:
            vib = 0.6 * dt_c                                        # vibration ∝ gaz (écart-type en rad/s), pale perdue
        g1 = [x[9] + 0.003 * nz[0] + vib * nz[9], x[10] + 0.003 * nz[1] + vib * nz[10], x[11] + 0.003 * nz[2]]
        g1b = [x[9] + 0.003 * nz[3] + vib * nz[11], x[10] + 0.003 * nz[4], x[11] + 0.003 * nz[5]]
        g3 = [x[9] + 0.003 * nz[6], x[10] + 0.003 * nz[7], x[11] + 0.003 * nz[8]]
        if case == 'imu_a1' and fault:
            g1[0] = math.radians(2000.0)                            # gyromètre de roulis de A1 bloqué en butée
        if case == 'imu_a1b' and fault:
            g1b[0] = math.radians(2000.0)                           # gyromètre de roulis de A1' bloqué en butée (latent)
        Va_m = Va + 0.3 * rng.normal()
        if case == 'pitot' and fault:
            Va_m = 0.6 * Va + 0.3 * rng.normal()                    # obstruction partielle (pression ∝ V²)
        gnss = (x[0] + 0.5 * rng.normal(), x[1] + 0.5 * rng.normal())
        if case == 'gnss' and fault:
            gnss = (gnss[0], gnss[1] + 80.0)
        est = dict(phi=ph + math.radians(0.2) * rng.normal(), theta=th + math.radians(0.2) * rng.normal(), psi=ps,
                   Va=Va_m, h=-x[2] + 0.3 * rng.normal(), hdot=-vned[2], vn=vned[0], ve=vned[1])
        # --- batterie et module de puissance
        T = 0.0 if x8.MOTOR_OFF else thrust(Va, x[15]) * thr_eff
        p_el = T * Va / 0.45 + 6.0                                  # puissance électrique (rendement 0,45) + avionique [hypothèse]
        v_true, i_true = bat.step(p_el, DT)
        v_meas = v_true + 0.02 * rng.normal() - (min(4.0, 1.0 * (t - t_f)) if (case == 'power' and fault) else 0.0)
        link = not (case == 'radio' and fault)
        # =========================== JUMEAU (A7) : fonctions par composant ===========================
        if twin_on and t_det is None and t > 10.0:
            if case == 'pitot':          # redondance analytique : vitesse air cinématique = |v_sol - vent moyen|
                va_kin = math.hypot(vned[0] - wn, vned[1] - we)
                st['va_err'] += (Va_m - va_kin - st['va_err']) * DT / 1.0
                if abs(st['va_err']) > 3.0:
                    t_det, reason = t, 'Pitot inconsistent with kinematic airspeed'
            elif case in ('imu_a1', 'imu_a1b'):  # vote à trois IMU (A1, A1', A3) sur 0,1 s
                med = [float(np.median([g1[i], g1b[i], g3[i]])) for i in range(2)]
                e1 = max(abs(g1[i] - med[i]) for i in range(2))
                e1b = max(abs(g1b[i] - med[i]) for i in range(2))
                st['vote'][0] += (e1 - st['vote'][0]) * DT / 0.1
                st['vote'][1] += (e1b - st['vote'][1]) * DT / 0.1
                if st['vote'][0] > 0.05:
                    t_det, reason = t, 'A1 inertial unit outvoted'
                elif st['vote'][1] > 0.05:
                    t_det, reason = t, "A1' inertial unit outvoted"
            elif case == 'prop':         # efficacité de poussée estimée sur le résidu de force longitudinale
                fx_meas = forces_moments_nongrav(x, wb)[0] - (1 - thr_eff) * thrust(Va, x[15]) / P['m'] + 0.05 * nz[9]
                xn = list(x)
                with twin_mod._Nominal():
                    fx_no_t = (x8.forces_moments(xn, wb)[0] + P['m'] * P['g'] * math.sin(x[7]) - thrust(Va, x[15])) / P['m']
                Tm = thrust(Va, x[15]) / P['m']
                if Tm > 0.5:
                    kk = st['P_eta'] * Tm / (0.999 + Tm * st['P_eta'] * Tm)
                    st['eta'] = sat(st['eta'] + kk * (fx_meas - fx_no_t - st['eta'] * Tm), 0.0, 1.5)
                    st['P_eta'] = (st['P_eta'] - kk * Tm * st['P_eta']) / 0.999
                if st['eta'] < 0.7 and t > 15.0:
                    t_det, reason = t, f"propeller efficiency estimated at {st['eta']:.2f}"
            elif case == 'power':        # tension prédite par le modèle de batterie (état de charge intégré)
                i_pred = p_el / max(bat.ocv(st['soc_pred']), 10.0)
                st['soc_pred'] -= i_pred * DT / bat.Q
                v_pred = bat.ocv(st['soc_pred']) - bat.R * i_pred
                st['vres'] += (v_meas - v_pred - st['vres']) * DT / 0.5
                if abs(st['vres']) > 0.8:
                    t_det, reason = t, 'voltage measurement inconsistent with the battery model'
            elif case == 'gnss':         # navigation à l'estime (vitesses) contre position GNSS
                if st['dr'] is None:
                    st['dr'] = [gnss[0], gnss[1]]
                innov = math.hypot(gnss[0] - st['dr'][0], gnss[1] - st['dr'][1])
                if innov > 20.0:
                    t_det, reason = t, f'GNSS position jump of {innov:.0f} m'
                else:
                    st['dr'] = [st['dr'][0] + 0.02 * (gnss[0] - st['dr'][0]), st['dr'][1] + 0.02 * (gnss[1] - st['dr'][1])]
            elif case == 'radio':        # âge du dernier message sol (A5 vivant mais muet) puis simulation anticipée du retour
                st['link_age'] = 0.0 if link else st['link_age'] + DT
                if st['link_age'] > 2.0:
                    t_det, reason = t, 'ground link silent for 2 s'
            if t_det is not None:
                if case == 'pitot':
                    mode = 'VA_SYNTH'
                elif case == 'imu_a1':
                    active = "A1'"
                elif case == 'imu_a1b':
                    st['a1p_src'] = 'A3'                           # A1' passera sur les vitesses angulaires de A3
                elif case == 'prop':
                    mode = 'DEGRADED'
                elif case == 'power':
                    mode = 'IGNORE_V'
                elif case == 'gnss':
                    mode = 'DEAD_RECK'
                elif case == 'radio':
                    mode = 'RTL'
        if st['dr'] is not None and mode == 'DEAD_RECK':           # estime : intégration des vitesses (biais 0,1 m/s)
            st['dr'] = [st['dr'][0] + DT * (vned[0] + 0.1), st['dr'][1] + DT * (vned[1] + 0.1)]
        elif st['dr'] is not None and case == 'gnss' and twin_on:
            st['dr'] = [st['dr'][0] + DT * vned[0], st['dr'][1] + DT * vned[1]]
        # --- jumeau modèle (moteur, servo) : twin.Twin des campagnes
        if tw is not None and twin_on:
            fs = forces_moments_nongrav(x, wb)[:3]
            acc = (fs[0] + 0.05 * nz[9], fs[1] + 0.05 * nz[10], fs[2] + 0.05 * nz[11])
            al_ = tw.step(t, x, est, g1, acc, list(u_prev[:3]) + [u_prev[3]], wmb)  # commandes publiées sur le bus
            if al_ and t_det is None:
                t_det, reason = t, f'model residual ({al_})'
                if al_ == 'MOTOR':
                    mode = 'GLIDE'
                else:
                    st['jam'], st['L0'] = tw.is_jam(), tw.jam_position()
                    mode = 'STAB'
        # --- défauts « réactions de base » sans jumeau
        if case == 'power' and v_meas < V_CRIT and mode != 'IGNORE_V':
            st['low_batt'] = True
            mode = 'GLIDE' if mode == 'NOMINAL' else mode          # A4/A6 : batterie critique -> plané d'atterrissage
        if case == 'imu_a1b' and t >= 25.0:
            st['crash'] = True
            active = "A1'"                                          # A1 muet : A1' reprend (deux trames manquées)
        # --- A2 : guidage et énergie (50 Hz)
        if k % 8 == 0:
            pos = (gnss[0], gnss[1])
            if case == 'gnss' and mode == 'DEAD_RECK':
                pos = tuple(st['dr'])
            vel = (vned[0], vned[1])
            if mode == 'RTL':                                       # retour : ligne vers le point de départ puis cercle d'attente
                if st.get('rtl_a') is None:
                    st['rtl_a'] = pos
                acc_l = l1.line(pos, vel, st['rtl_a'], (0.0, 0.0)) if math.hypot(*pos) > 120.0 else l1.circle(pos, vel, (0.0, 0.0), 80.0)
            elif prof in ('cruise', 'line', 'doublet'):
                acc_l = l1.line(pos, vel, (0.0, 0.0), (10000.0, 0.0))
            else:
                acc_l = l1.circle(pos, vel, (0.0, 200.0), 200.0)
            h_c = H0 + (sat(t - 10.0, 0.0, 60.0) if prof == 'climbturn' else 0.0)
            va_for = est['Va']
            if mode == 'VA_SYNTH':
                va_for = math.hypot(vned[0] - wn, vned[1] - we)     # vitesse air reconstruite par le jumeau
            v_cmd = V_C
            if mode == 'DEGRADED':
                h_c = st.setdefault('h_hold', -x[2])                # hélice endommagée : montée suspendue, vitesse conservée
            phi_c = roll_command(acc_l)
            th_c, dt_c = tecs.step(est['h'], est['hdot'], va_for, h_c, v_cmd, glide=(mode == 'GLIDE'), vdot=0.0)
            if prof == 'doublet' and t >= 5.0 and mode == 'NOMINAL':
                phi_c = math.radians(20.0) * (1 if ((t - 5.0) % 6.0) < 3.0 else -1)
                th_c = tr['theta'] + math.radians(4.0) * (1 if ((t - 5.0) % 8.0) < 4.0 else -1)
            if mode == 'STAB':
                phi_c, th_c = 0.0, tr['theta'] + 0.03
            if mode == 'GLIDE':
                dt_c = 0.0
        # --- A1 / A1' : boucles d'attitude (400 Hz)
        va_ctl = est['Va'] if mode != 'VA_SYNTH' else math.hypot(vned[0] - wn, vned[1] - we)
        qbar = 0.5 * P['rho'] * max(va_ctl, 10.0) ** 2
        s1_ = att.step(est, g1, x[12:15], phi_c, th_c, va_ctl, qbar)
        gb = g1b if st['a1p_src'] == 'own' else g3
        s2_ = att_b.step(est, gb, x[12:15], phi_c, th_c, va_ctl, qbar)
        surf = s1_ if active == 'A1' else s2_
        if case == 'servo' and st['jam'] and st['L0'] is not None:  # réallocation sur l'élevon droit (Eq. 9)
            L0, dm = st['L0'], P['dmax']
            if P.get('has_rudder'):  # T-28 : l'aileron droit seul fournit le roulis demandé
                surf = [sat(2 * surf[0] - L0, -dm, dm), surf[1], surf[2]]
            else:
                Rr = sat(((L0 - 2 * surf[0]) + 1.0 * (2 * surf[1] - L0)) / 2.0, -dm, dm)
                surf = [0.5 * (L0 - Rr), 0.5 * (L0 + Rr), 0.0]
        # --- pannes physiques
        if case == 'motor' and fault:
            x8.MOTOR_OFF = True
        if case == 'prop' and fault:
            thr_eff = 0.25
        if case == 'servo' and fault and x8.STUCK is None:
            x8.STUCK = ('L', 0.0 if P.get('has_rudder') else x[13] + x[12])  # T-28 : aileron gauche au neutre
        u = list(surf) + [dt_c]
        u_prev = u
        xp = rk4(x, u, wb, DT)
        if case == 'prop' and fault:                               # correction de poussée : 55 % de la poussée perdue
            xp[3] -= DT * (1 - thr_eff) * thrust(Va, x[15]) / P['m']
        x = xp
        # --- métriques
        t_w = 25.0 if case == 'imu_a1b' else t_f                   # fenêtre d'évaluation (après le crash de A1 pour imu_a1b)
        if t_w <= t <= t_w + 10.0 and (abs(x[6]) > math.radians(60) or Va < P['V_min'] or al > P['alpha_stall']):
            unsafe = True
        if abs(x[6]) > math.radians(85) or Va < 0.5 * V_C or abs(x[7]) > math.radians(60):
            unstable = True
        if t >= t_f:
            va_max, h_min = max(va_max, Va), min(h_min, -x[2])
            att_err.append(abs(x[6] - phi_c))
            thr_log.append(dt_c)
        if h_f is None and t >= t_f:
            h_f, x_f = -x[2], (x[0], x[1])
        if series and k % 20 == 0:
            out.append(dict(t=t, pn=x[0], pe=x[1], h=-x[2], phi=math.degrees(x[6]), theta=math.degrees(x[7]), psi=math.degrees(x[8]),
                            Va=Va, Va_m=Va_m, v_meas=v_meas, v_true=v_true, mode=mode, active=active, xtrack=x[1],
                            pos_used_e=(st['dr'][1] if (st['dr'] is not None and mode == 'DEAD_RECK') else gnss[1]),
                            eta=st['eta'], dist=math.hypot(x[0], x[1])))
        if unstable:
            break
    x8.MOTOR_OFF, x8.EFF_L, x8.STUCK = False, None, None
    res = dict(case=case, twin=twin_on, seed=seed, unsafe=bool(unsafe), unstable=bool(unstable), t_end=t,
               detect_s=(t_det - t_f) if (t_det is not None and t_det >= t_f) else None, false_alarm=bool(t_det is not None and t_det < t_f),
               reason=reason, dh=(-x[2] - h_f) if h_f is not None else None, xtrack_end=abs(x[1]), dist_end=math.hypot(x[0], x[1]),
               low_batt_abort=bool(st['low_batt']), Va_end=Va, Va_max=va_max, h_min=h_min,
               thr_mean=float(np.mean(thr_log)) if thr_log else None,
               att_rms_deg=math.degrees(float(np.sqrt(np.mean(np.square(att_err))))) if att_err else None)
    if series:
        res['series'] = out
    return res


def _job(a):
    c, tw, s = a
    return run(c, tw, s)


def main():
    from multiprocessing import Pool
    cases = sys.argv[1].split(',') if len(sys.argv) > 1 and not sys.argv[1].startswith('--') else list(CASES)
    ns = int(sys.argv[sys.argv.index('--seeds') + 1]) if '--seeds' in sys.argv else 10
    jobs = [(c, tw, 16000 + s) for c in cases for tw in (False, True) for s in range(ns)]
    with Pool(os.cpu_count()) as p:
        R = p.map(_job, jobs)
    ser = {c: {('twin' if tw else 'none'): run(c, tw, 16000, series=True) for tw in (False, True)} for c in cases}
    old = {}
    fp = os.path.join(chemins.RES, 'anomalies.json')
    if os.path.exists(fp):
        old = json.load(open(fp))
    for c in cases:
        old[c] = [r for r in R if r['case'] == c]
    json.dump(old, open(fp, 'w'), indent=1, default=float)
    sp = os.path.join(chemins.RES, 'anomalies_series.json')
    so = json.load(open(sp)) if os.path.exists(sp) else {}
    so.update(ser)
    json.dump(so, open(sp, 'w'), default=float)
    for c in cases:
        for tw in (False, True):
            rr = [r for r in R if r['case'] == c and r['twin'] == tw]
            d = [r['detect_s'] for r in rr if r['detect_s'] is not None]
            print(f"{c:8s} {'twin' if tw else 'none':5s} unsafe {sum(r['unsafe'] for r in rr)}/{len(rr)} LOC {sum(r['unstable'] for r in rr)}"
                  f" FA {sum(r['false_alarm'] for r in rr)} det {len(d)} med {np.median(d) if d else float('nan'):.2f}s"
                  f" dh {np.mean([r['dh'] for r in rr if r['dh'] is not None]):.1f} xtr {np.mean([r['xtrack_end'] for r in rr]):.0f}"
                  f" dist {np.mean([r['dist_end'] for r in rr]):.0f} abort {sum(r['low_batt_abort'] for r in rr)} Vmax {np.mean([r['Va_max'] for r in rr]):.1f}"
                  f" thr {np.mean([r['thr_mean'] for r in rr]):.2f} hmin {np.mean([r['h_min'] for r in rr]):.1f} att {np.mean([r['att_rms_deg'] for r in rr if r['att_rms_deg'] is not None]):.1f}")


if __name__ == '__main__':
    main()
