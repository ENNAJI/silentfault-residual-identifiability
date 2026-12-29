"""Simulation en boucle fermée avec prise en compte du temps de calcul (« HIL émulé »).

arch : 'SITL'  -> temps idéal (latence nulle, aucune gigue) ;
       'REF'   -> autopilote monoprocesseur (timing.reference_sequence) ;
       'SMART' -> SMART-FW (latence A1, âge de l'attitude A3 transmise sur CAN FD, consignes A2 décalées d'un cycle).
"""
import math
import numpy as np
from aircraft import P, trim, rk4, air_data, sat
from control import Attitude, TECS, L1Guidance, roll_command, DT
import timing

V_C, H0 = P['V_trim'], 100.0
# conception supervisée : V1 (A6 à 20 Hz, 3 battements manqués) ; V2 (A6 à 100 Hz, 2 battements manqués)
DESIGNS = {'V1': dict(hb=0.02, timeout=0.06, check=0.05), 'V2': dict(hb=0.02, timeout=0.04, check=0.01)}
WINDS = {'none': (0.0, 0.0, 0.0), 'light': (3.0, 0.5, 0.35), 'moderate': (5.0, 1.0, 0.7), 'gusts': (8.0, 2.0, 1.4), 'severe': (10.0, 3.0, 2.1)}  # vent moyen, sigma_uv, sigma_w
RECT = [(0.0, 0.0), (800.0, 0.0), (800.0, 500.0), (0.0, 500.0)]
CIRCLE = ((0.0, 200.0), 200.0)


def _dist_seg(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    t = sat(((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy), 0.0, 1.0)
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def path_error(profile, pos):
    if profile == 'rectangle':
        return min(_dist_seg(pos, RECT[i], RECT[(i + 1) % 4]) for i in range(4))
    if profile in ('circle', 'climbturn', 'turn'):
        c, r = CIRCLE
        return abs(math.hypot(pos[0] - c[0], pos[1] - c[1]) - r)
    return abs(pos[1])  # ligne droite vers le nord


DEBUG = None
XC_THR = 2.0  # seuil du contrôle croisé (écart sur une fenêtre de 1 s, °)


def forces_moments_nongrav(x, wb):
    """Force spécifique (accéléromètre) : efforts aérodynamiques et propulsifs divisés par la masse."""
    import aircraft
    fx, fy, fz, l, m, n = aircraft.forces_moments(x, wb)
    pp = aircraft.PP if hasattr(aircraft, 'PP') else P
    mg = pp['m'] * pp['g']
    fx += mg * math.sin(x[7])
    fy -= mg * math.cos(x[7]) * math.sin(x[6])
    fz -= mg * math.cos(x[7]) * math.cos(x[6])
    return fx / pp['m'], fy / pp['m'], fz / pp['m'], l, m, n


def run(arch='SMART', law='PID', profile='circle', wind='none', seed=0, duration=100.0, tel_Bps=8000.0,
        added_delay=0.0, fault=None, t_fault=15.0, trace=False, settle=10.0, design='V2', series=False, block=0.0,
        plant_inertia=1.0, plant_eff=1.0, failover=None, guard=None, cf_backup=False, crosscheck=False,
        realloc=None, w_pitch=0.3, law_backup=None, init_att=None, twin=None,
        realistic_actuators=False, actuator_faults=None, realistic_navigation=False,
        sensor_faults=None, abort_manoeuvre=None, intermittent=None):
    """fault : agent SMART-FW en panne ('A2'..'A6') ou 'TASK' (référence : une tâche coopérative bloque le processeur pendant block s).

    V8 : fault='A1' (A1 se tait, les servos gardent la dernière commande) ; failover = None (pas de secours),
    'hb' (A1' en attente chaude détecte l'absence du battement de A1 à 50 Hz, délai 40 ms) ou 'fast' (A1 publie sa
    commande à chaque cycle sur le bus, A1' bascule après 2 trames manquées) ; guard (s) : gardien de bus qui coupe
    le nœud bavard ('BABBLE') après ce délai.
    """
    # V9 : cf_backup -> estimation de secours de A1 par filtre complémentaire réel (sinon état vrai + biais) ;
    # fault='IMU3' (dérive de l'attitude estimée par A3, block °/s), crosscheck -> A1 compare A3 à son filtre ;
    # realloc (s) -> après élevon figé, A1 passe à une allocation sur l'élevon restant (poids w_pitch du tangage).
    D = DESIGNS[design]
    rng = np.random.default_rng(seed)
    rng_cf = np.random.default_rng([seed, 6])
    cf_bias = rng_cf.normal(0.0, math.radians(0.3), 3)  # biais gyrométriques de l'IMU de A1
    cf = None
    xc_count = 0
    xc_max = 0.0
    xc_ref, xc_int = None, [0.0, 0.0]
    cf_v = (V_C, 0.0, 0.0)
    a1_hb_phase = np.random.default_rng([seed, 5]).uniform(0, D['hb'])  # flux séparé : tirages V7 inchangés
    import aircraft
    if hasattr(aircraft, 'set_plant'):
        aircraft.set_plant(plant_inertia, plant_eff)
    x8 = aircraft.module()  # module de la cellule active (x8 par défaut)
    # interruption de la manœuvre en cours pendant un mode de repli : défaut actif avec le jumeau (article X1-c),
    # inactif sans jumeau (comportement des résultats publiés V1–V10)
    if abort_manoeuvre is None:
        abort_manoeuvre = twin is not None
    actuator_suite = None
    if realistic_actuators:
        from actuators import ActuatorSuite
        actuator_suite = ActuatorSuite(dt=DT, faults=actuator_faults)
    sensor_suite = ekf15 = None
    if realistic_navigation:
        from sensors import SensorSuite
        from ekf import EKF15
        sensor_suite = SensorSuite(seed=seed, dt=DT, faults=sensor_faults)
        ekf15 = EKF15(dt=DT)
    x8.STUCK = None
    x8.MOTOR_OFF, x8.EFF_L = False, None
    x8.MOTOR_K = 1.0
    h_min_after = None
    h_spur = h_spur10 = None
    x, tr = trim(V_C, H0)
    x = list(x)
    if init_att is not None:  # V10 (E13) : perturbation initiale d'attitude (°) à corriger par la loi
        x[6] += math.radians(init_att[0])
        x[7] += math.radians(init_att[1])
    n = int(round(duration / DT))
    # séquences temporelles
    if arch == 'SITL':
        L, missed = np.zeros(n), np.zeros(n, bool)
    else:
        L, missed = timing.SEQ[arch](law, tel_Bps, n, np.random.default_rng([seed, 1]))
    if arch == 'SMART':
        ages, _, _ = timing.smart_attitude_age(tel_Bps, n // 2 + 2, np.random.default_rng([seed, 2]))
    elif arch == 'PART':  # estimation produite par la partition de navigation de la trame précédente
        ages = np.full(n // 2 + 2, DT)
    att = Attitude(law, tr)
    att_b = Attitude(law_backup, tr) if law_backup else None  # A1' dissimilaire (E10)
    tecs = TECS(tr)
    l1 = L1Guidance()
    Vw, s_uv, s_w = WINDS[wind]
    wind_ned = (-Vw, 0.0, 0.0)  # vent du nord
    gust = [0.0, 0.0, 0.0]
    Lu, Lw = 200.0, 50.0
    # bruits d'estimation
    gm_pos = [0.0, 0.0]
    a_gm = math.exp(-DT / 2.0)
    vi_hist = []
    h_10s = None
    hist = []  # instantanés de l'état vrai à chaque cycle (pour l'âge de l'estimation)
    ucmd = [0.0, tr['de'], 0.0, tr['dt']]
    pending = []
    phi_c, th_c, dt_c = 0.0, tr['theta'], tr['dt']
    sp_next = None
    leg = 0
    # pannes (SMART)
    alive = {a: True for a in ('A2', 'A3', 'A4', 'A5', 'A6')}
    hb_phase = {a: rng.uniform(0, D['hb']) for a in alive}
    a6_phase = rng.uniform(0, D['check'])
    t_off = rng.uniform(0, 0.05)  # tiré même sans panne : même flux aléatoire que le vol contrefactuel
    t_f = t_fault + t_off if fault else None
    rng_w = np.random.default_rng([seed, 3])  # turbulence : flux séparé
    ser = []
    detect_t = reconf_t = None
    a1_backup = False
    held_cmd = [0.0, tr['de'], 0.0]
    stuck_true = None
    # X1-c : agent jumeau A7 ; twin = dict(react=bool, update=bool, rollout=bool) ou None
    tw = None
    if twin is not None:
        import twin as twin_mod
        tw = twin_mod.Twin(tr)
        rng_tw = np.random.default_rng([seed, 7])
    tw_state = dict(reacted=False, mode=None, L0=None, jam=None, rollres=None)
    backup_bias = [math.radians(b) for b in rng.normal(0, 1.0, 2)]
    mode = 'NOMINAL'
    loiter_dir = 1.0
    last_est = None
    err_hist, att_err_pre, att_err_post = [], 0.0, 0.0
    unsafe = False
    h_start_fault = None
    tr_rows = []
    track_err = []
    att_track = []
    unstable = False
    ref_m = [0.0, tr['theta']]
    for k in range(n):
        t = k * DT
        Va_true, al, be = air_data(x, (0, 0, 0))
        # turbulence (Dryden simplifiée, premier ordre)
        if s_uv > 0:
            a_u = math.exp(-max(Va_true, 10) * DT / Lu)
            a_w = math.exp(-max(Va_true, 10) * DT / Lw)
            gust[0] = a_u * gust[0] + s_uv * math.sqrt(1 - a_u * a_u) * rng_w.normal()
            gust[1] = a_u * gust[1] + s_uv * math.sqrt(1 - a_u * a_u) * rng_w.normal()
            gust[2] = a_w * gust[2] + s_w * math.sqrt(1 - a_w * a_w) * rng_w.normal()
        phi, th, psi = x[6], x[7], x[8]
        cph, sph, cth, sth, cps, sps = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th), math.cos(psi), math.sin(psi)
        wn, we, wd = wind_ned
        wb = (cth * cps * wn + cth * sps * we - sth * wd + gust[0],
              (sph * sth * cps - cph * sps) * wn + (sph * sth * sps + cph * cps) * we + sph * cth * wd + gust[1],
              (cph * sth * cps + sph * sps) * wn + (cph * sth * sps - sph * cps) * we + cph * cth * wd + gust[2])
        Va, al, be = air_data(x, wb)
        # vitesse sol (NED)
        u, v, w = x[3], x[4], x[5]
        vn = cth * cps * u + (sph * sth * cps - cph * sps) * v + (cph * sth * cps + sph * sps) * w
        ve = cth * sps * u + (sph * sth * sps + cph * cps) * v + (cph * sth * sps - sph * cps) * w
        vd = -sth * u + sph * cth * v + cph * cth * w
        snap = (x[0], x[1], -x[2], phi, th, psi, Va, vn, ve, -vd)
        hist.append(snap)
        vi = math.sqrt(u * u + v * v + w * w)
        vi_hist.append(vi)
        # estimation (agent A3 ou EKF de la référence)
        for i in range(2):
            gm_pos[i] = a_gm * gm_pos[i] + 0.5 * math.sqrt(1 - a_gm * a_gm) * rng.normal()
        # 'BABBLE' : un nœud défaillant sature le bus CAN FD pendant block s (SMART-FW) ; aucune trame ne passe
        bus_down = fault == 'BABBLE' and t_f is not None and t_f <= t < t_f + (min(block, guard) if guard else block)
        if arch in ('SMART', 'PART'):
            age = ages[k // 2] if not ((fault == 'A3' and t >= t_f) or bus_down) else None
            if age is not None:
                j = k - age / DT
                j0 = max(0, int(math.floor(j)))
                j1 = min(k, j0 + 1)
                f = sat(j - j0, 0.0, 1.0)
                s = tuple(a + f * (b - a) for a, b in zip(hist[j0], hist[j1]))
                last_est = s
                last_a3_t = t
            else:
                s = last_est
        else:
            s = snap
        est = dict(pn=s[0] + gm_pos[0], pe=s[1] + gm_pos[1], h=s[2] + 0.3 * rng.normal(),
                   phi=s[3] + math.radians(0.2) * rng.normal(), theta=s[4] + math.radians(0.2) * rng.normal(),
                   psi=s[5], Va=s[6] + 0.3 * rng.normal(), vn=s[7], ve=s[8], hdot=s[9])
        if sensor_suite is not None:
            fx_m, fy_m, fz_m, _, _, _ = forces_moments_nongrav(x, wb)
            measurements = sensor_suite.measure(t, {
                'gyro': np.asarray(x[9:12]), 'accel': np.asarray([fx_m, fy_m, fz_m]),
                'pos_ned': np.asarray([x[0], x[1], -x[2]]),
                'vel_ned': np.asarray([vn, ve, vd]), 'airspeed': Va,
            }, wind=wb)
            gnss = measurements.get('gnss')
            xhat, _ = ekf15.step(measurements['imu'], gnss=gnss,
                                 baro=measurements.get('baro'), pitot=measurements.get('pitot'))
            est.update(pn=xhat[6], pe=xhat[7], h=-xhat[8], phi=xhat[0], theta=xhat[1],
                       psi=xhat[2], vn=xhat[3], ve=xhat[4], hdot=-xhat[5],
                       Va=float(measurements.get('pitot') or est['Va']))
        if fault == 'IMU3' and t_f is not None and t >= t_f and not a1_backup:  # attitude de A3 corrompue
            est['phi'] += math.radians(block) * (t - t_f)
        # filtre complémentaire de A1 (IMU propre ; compensation centripète avec la vitesse nominale)
        if cf_backup or crosscheck:
            fx_, fy_, fz_, _, _, _ = forces_moments_nongrav(x, wb)
            pg, qg, rg = (x[9] + cf_bias[0] + 0.003 * rng_cf.normal(), x[10] + cf_bias[1] + 0.003 * rng_cf.normal(),
                          x[11] + cf_bias[2] + 0.003 * rng_cf.normal())
            if not ((fault == 'A3' and t >= t_f) or bus_down):  # vitesse sol (repère avion) reçue de A3, tenue sinon
                cf_v = (x[3] + 0.1 * rng_cf.normal(), x[4] + 0.1 * rng_cf.normal(), x[5] + 0.1 * rng_cf.normal())
            uu, vv, ww = cf_v
            fxc = fx_ + 0.05 * rng_cf.normal() - (qg * ww - rg * vv)
            fyc = fy_ + 0.05 * rng_cf.normal() - (rg * uu - pg * ww)
            fzc = fz_ + 0.05 * rng_cf.normal() - (pg * vv - qg * uu)
            ph_a = math.atan2(-fyc, -fzc)
            th_a = math.asin(sat(fxc / P['g'], -1.0, 1.0))
            a3_ok = not ((fault == 'A3' and t >= t_f) or bus_down or a1_backup)
            if cf is None or a3_ok:  # tant que A3 est valide, le secours repart de sa dernière attitude
                cf = [est['phi'], est['theta']]
            else:  # intégration gyrométrique, recalage lent sur l'accéléromètre (constante de temps 10 s)
                c0, s0_, t0_ = math.cos(cf[0]), math.sin(cf[0]), math.tan(cf[1])
                cf[0] += DT * (pg + (qg * s0_ + rg * c0) * t0_ + (ph_a - cf[0]) / 10.0)
                cf[1] += DT * (qg * c0 - rg * s0_ + (th_a - cf[1]) / 10.0)
            if DEBUG is not None:
                DEBUG.append((t, phi, th, ph_a, th_a, cf[0], cf[1], x[9], x[10], x[11]))
            if crosscheck and not a1_backup:  # cohérence sur 1 s : variation d'attitude de A3 / intégrale des gyros de A1
                if xc_ref is None:
                    xc_ref, xc_int = (est['phi'], est['theta']), [0.0, 0.0]
                c0, s0_, t0_ = math.cos(est['phi']), math.sin(est['phi']), math.tan(est['theta'])
                xc_int[0] += DT * (pg + (qg * s0_ + rg * c0) * t0_)
                xc_int[1] += DT * (qg * c0 - rg * s0_)
                if k % 400 == 399:
                    xc_d = max(abs(est['phi'] - xc_ref[0] - xc_int[0]), abs(est['theta'] - xc_ref[1] - xc_int[1]))
                    if t >= settle:
                        xc_max = max(xc_max, xc_d)
                    xc_count = xc_count + 1 if xc_d > math.radians(XC_THR) else 0
                    if xc_count >= 1:
                        a1_backup = True
                        cf = [xc_ref[0] + xc_int[0], xc_ref[1] + xc_int[1]]  # attitude propagée depuis le début de la fenêtre
                        if fault == 'IMU3' and t_f is not None and t >= t_f and detect_t is None:
                            detect_t = reconf_t = t
                    xc_ref, xc_int = (est['phi'], est['theta']), [0.0, 0.0]
        # pannes : détection et reconfiguration
        if fault and t >= t_f:
            if h_start_fault is None:
                h_start_fault = -x[2]
            if fault in alive:
                alive[fault] = False
            if fault == 'A3' and not a1_backup and t - last_a3_t > 0.015:
                a1_backup = True
            if fault in ('MOTOR', 'MOTOR+ELEVON') and not x8.MOTOR_OFF and x8.MOTOR_K == 1.0:  # panne moteur silencieuse : A4 vivant, poussée nulle
                if block > 0.0 and fault == 'MOTOR':
                    x8.MOTOR_K = block  # B3-I2 : panne partielle, block = poussée restante
                else:
                    x8.MOTOR_OFF = True
            if fault == 'EFFLOSS' and x8.EFF_L is None:  # perte d'autorité de l'élevon gauche (block = autorité restante)
                x8.EFF_L = block
            if fault in ('ELEVON', 'MOTOR+ELEVON') and x8.STUCK is None:  # élevon gauche figé à sa position courante
                x8.STUCK = ('L', 0.0 if P.get('has_rudder') else x[13] + x[12])  # T-28 : aileron gauche au neutre (ALFA)
                stuck_true = x8.STUCK[1]
                detect_t = reconf_t = t
            if fault == 'BABBLE':  # A1 : estimation A3 et consignes A2 périmées depuis 15 ms -> mode sûr local
                if bus_down and t - t_f > 0.015 and not a1_backup:
                    a1_backup = True
                    mode = 'STAB'
                    detect_t = reconf_t = t
                elif not bus_down and a1_backup:  # bus rétabli : retour à l'estimation de A3 et au guidage
                    a1_backup = False
                    mode = 'NOMINAL'
            if fault == 'BABBLE' and guard and detect_t is None and t >= t_f + min(block, guard):
                detect_t = reconf_t = t  # nœud coupé par le gardien
            if fault == 'A1' and failover and detect_t is None:
                if failover == 'hb':  # dernier battement émis par A1 avant la panne
                    last = math.floor((t_f - a1_hb_phase) / D['hb']) * D['hb'] + a1_hb_phase
                    to = D['timeout']
                else:  # trame de commande à chaque cycle de A1
                    last = math.floor(t_f / DT) * DT
                    to = 2 * DT
                if t - last > to:
                    detect_t = t
            if fault == 'A1' and detect_t is not None and reconf_t is None and t >= detect_t + DT:
                reconf_t = t  # A1' prend les sorties (commutateur) au cycle suivant
            if fault == 'A4':
                pass
            if detect_t is None and fault in alive:
                last_hb = math.floor((t_f - hb_phase[fault]) / D['hb']) * D['hb'] + hb_phase[fault]
                if fault == 'A6':  # A1 surveille le battement de A6 à chaque cycle
                    if t - last_hb > D['timeout']:
                        detect_t = t
                else:  # A6 vérifie toutes les 50 ms
                    if (t - a6_phase) % D['check'] < DT and t - last_hb > D['timeout']:
                        detect_t = t
            if detect_t is not None and reconf_t is None:
                cmd_arrival = detect_t + timing.can_fd_frame_time(8)
                if fault in ('A4',):  # exécuté par A2 au cycle 50 Hz suivant
                    if t >= cmd_arrival and k % 8 == 0:
                        reconf_t = t
                        mode = 'GLIDE'
                elif t >= cmd_arrival:  # exécuté par A1 au cycle suivant
                    reconf_t = t
                    mode = {'A2': 'LOITER', 'A3': 'STAB', 'A5': 'NOMINAL', 'A6': 'NOMINAL'}[fault]
                    loiter_dir = 1.0 if phi_c >= 0 else -1.0
                    pass
        nb = (rng.normal(), rng.normal())  # tiré à chaque cycle (flux aléatoire identique avec et sans panne)
        if a1_backup:
            est['phi'] = phi + backup_bias[0] + math.radians(0.5) * nb[0]
            est['theta'] = th + backup_bias[1] + math.radians(0.5) * nb[1]
            if cf is not None:
                est['phi'], est['theta'] = cf[0], cf[1]
        # agent A2 (50 Hz) : guidage L1 et TECS
        if k % 8 == 0 and (alive['A2'] or not fault):
            pos, vel = (est['pn'], est['pe']), (est['vn'], est['ve'])
            nav_ok = not (fault == 'A3' and t >= t_f)
            if nav_ok or mode == 'NOMINAL':
                if profile == 'rectangle':
                    A, B = RECT[leg % 4], RECT[(leg + 1) % 4]
                    if math.hypot(B[0] - pos[0], B[1] - pos[1]) < 60.0:
                        leg += 1
                        A, B = RECT[leg % 4], RECT[(leg + 1) % 4]
                    acc = l1.line(pos, vel, A, B)
                elif profile in ('circle', 'climbturn', 'turn'):
                    acc = l1.circle(pos, vel, CIRCLE[0], CIRCLE[1], cw=True)
                else:
                    acc = l1.line(pos, vel, (0.0, 0.0), (10000.0, 0.0))
                h_c = H0
                if profile == 'climbturn':
                    h_c = H0 + sat(t - 10.0, 0.0, 60.0)
                if profile == 'climb':
                    h_c = H0 + (40.0 if t >= 10.0 else 0.0)
                pc = roll_command(acc)
                vdot = (vi_hist[-1] - vi_hist[max(0, len(vi_hist) - 9)]) / 0.02 + 0.05 * rng.normal()
                thc, dtc = tecs.step(est['h'], est['hdot'], est['Va'], h_c, V_C, glide=(mode == 'GLIDE'), vdot=vdot)
                if profile == 'doublet' and t >= 5.0 and (mode == 'NOMINAL' or not abort_manoeuvre):  # un mode de repli interrompt la manœuvre
                    ph = ((t - 5.0) % 6.0) < 3.0
                    pc = math.radians(20.0) * (1 if ph else -1)
                    thc = tr['theta'] + math.radians(4.0) * (1 if ((t - 5.0) % 8.0) < 4.0 else -1)
                if arch == 'SMART':
                    sp_next = (pc, thc, dtc)
                else:
                    phi_c, th_c, dt_c = pc, thc, dtc
        elif arch == 'SMART' and sp_next is not None and not bus_down:
            phi_c, th_c, dt_c = sp_next
            sp_next = None
        # modes de secours (exécutés par A1 / A4)
        if mode == 'LOITER':
            phi_c, th_c, dt_c = math.radians(15.0) * loiter_dir, tr['theta'] + 0.02, tr['dt'] + 0.05
        elif mode == 'STAB':
            phi_c, th_c, dt_c = 0.0, tr['theta'] + 0.03, tr['dt']
        # agent A1 (400 Hz) : commande d'attitude
        # 'TASK' : faute logicielle (bloque le processeur unique, contenue par le partitionnement) ;
        # 'HW' : perte du processeur hébergeant la commande (référence et partitionnée)
        blocked = t_f is not None and t_f <= t < t_f + block and (fault == 'HW' or (fault == 'TASK' and arch == 'REF'))
        gyro = [x[9] + 0.003 * rng.normal(), x[10] + 0.003 * rng.normal(), x[11] + 0.003 * rng.normal()]  # tiré à chaque cycle
        # 'A1' : A1 muet jusqu'à la reprise par A1' ; A1' calcule la loi en parallèle (états chauds), sorties inhibées
        a1_silent = fault == 'A1' and t_f is not None and t >= t_f and reconf_t is None
        if not missed[k] and not blocked:
            qbar = 0.5 * P['rho'] * max(est['Va'], 10.0) ** 2
            surf = att.step(est, gyro, x[12:15], phi_c, th_c, est['Va'], qbar)
            if att_b is not None and fault == 'A1':  # A1' calcule sa propre loi en parallèle ; elle prend la main après bascule
                surf_b = att_b.step(est, gyro, x[12:15], phi_c, th_c, est['Va'], qbar)
                if t_f is not None and t >= t_f and reconf_t is not None:
                    surf = surf_b
            thr = 0.0 if (fault == 'A4' and t >= t_f) else dt_c
            if tw is not None and k % tw.div == 0:  # agent jumeau A7 (100 Hz), à l'écoute des trames du bus
                fsx, fsy, fsz = forces_moments_nongrav(x, wb)[:3]  # accéléromètres (bruit 0,05 m/s²)
                ax_m = (fsx + 0.05 * rng_tw.normal(), fsy + 0.05 * rng_tw.normal(), fsz + 0.05 * rng_tw.normal())
                cph_, sph_, cth_, sth_ = math.cos(est['phi']), math.sin(est['phi']), math.cos(est['theta']), math.sin(est['theta'])
                cps_, sps_ = math.cos(est['psi']), math.sin(est['psi'])
                wn_, we_, wd_ = wind_ned  # vent moyen estimé par A3 (les rafales restent inconnues du jumeau)
                wmb = (cth_ * cps_ * wn_ + cth_ * sps_ * we_ - sth_ * wd_,
                       (sph_ * sth_ * cps_ - cph_ * sps_) * wn_ + (sph_ * sth_ * sps_ + cph_ * cps_) * we_ + sph_ * cth_ * wd_,
                       (cph_ * sth_ * cps_ + sph_ * sps_) * wn_ + (cph_ * sth_ * sps_ - sph_ * cps_) * we_ + cph_ * cth_ * wd_)
                al_ = tw.step(t, x, est, gyro, ax_m, surf + [thr], wmb)
                if twin.get('spurious') is not None and t >= twin['spurious'] and not tw_state['reacted']:
                    al_ = 'MOTOR'  # B1-R2 : alarme moteur intempestive injectée (vol sans panne)
                if twin.get('mark') is not None and h_spur is None and t >= twin['mark']:
                    h_spur = -x[2]  # B1-R2 : hauteur au repère (instant de l'alarme, ou même instant dans le vol témoin)
                if h_spur is not None and h_spur10 is None and t >= twin['mark'] + 10.0:
                    h_spur10 = -x[2]
                if twin.get('update') and k % 400 == 0:
                    att.ext_theta = tw.theta.copy()
                if al_ and twin.get('react') and not tw_state['reacted']:
                    tw_state['reacted'] = True
                    if al_ == 'MOTOR':
                        if twin.get('rollout'):
                            m_, tw_state['rollres'] = twin_mod.choose_mode(x, att, tecs, tr, wmb, True)
                        else:
                            m_ = 'GLIDE'
                        mode = m_
                        tw_state['mode'] = m_
                    else:
                        tw_state['jam'] = tw.is_jam()
                        tw_state['L0'] = tw.jam_position()
                        mode = 'STAB'
                        tw_state['mode'] = 'REALLOC' if tw_state['jam'] else 'STAB'
                    reconf_t = reconf_t or t
            jam_twin = bool(tw is not None and tw_state['jam'] and tw_state['L0'] is not None)
            if (fault == 'ELEVON' and x8.STUCK is not None and realloc is not None and t >= t_f + realloc) or jam_twin:
                if mode != 'STAB':
                    mode = 'STAB'
                    reconf_t = t
                L0, dm = (tw_state['L0'] if jam_twin else x8.STUCK[1]), P['dmax']
                if P.get('has_rudder'):  # avion classique : l'aileron droit seul fournit le roulis demandé, 2 δa* − δG
                    surf = [sat(2 * surf[0] - L0, -dm, dm), surf[1], surf[2]]
                else:
                    Rr = sat(((L0 - 2 * surf[0]) + w_pitch * (2 * surf[1] - L0)) / (1.0 + w_pitch), -dm, dm)
                    surf = [0.5 * (L0 - Rr), 0.5 * (L0 + Rr), 0.0]
                if hasattr(att, 'u_cmd'):
                    att.u_cmd = list(surf)
            if not a1_silent:
                pending.append((t + float(L[k]) + added_delay, surf + [thr]))
                held_cmd = list(getattr(att, 'u_cmd', surf))
            elif hasattr(att, 'u_cmd'):  # INDI de A1' : son modèle d'actionneur suit la commande tenue par les servos
                att.u_cmd = list(held_cmd)
        if series:
            ser.append((t, phi, th))
        # métriques
        e_att = max(abs(phi - phi_c), abs(th - th_c))
        if fault and t >= t_f:
            if reconf_t is None:
                att_err_pre = max(att_err_pre, e_att)
            elif t <= t_f + 10.0:
                att_err_post = max(att_err_post, e_att)
            if intermittent and fault in ('MOTOR', 'EFFLOSS'):  # B3-I4 : panne intermittente (on, off) en s
                on_ = ((t - t_f) % (intermittent[0] + intermittent[1])) < intermittent[0]
                if fault == 'MOTOR':
                    x8.MOTOR_OFF = on_
                else:
                    x8.EFF_L = block if on_ else 1.0
            h_min_after = -x[2] if h_min_after is None else min(h_min_after, -x[2])
            if h_10s is None and t >= t_f + 10.0:
                h_10s = -x[2]
        t_w = t_fault + t_off  # fenêtre d'évaluation identique avec et sans panne (vol contrefactuel)
        if t_w <= t <= t_w + 10.0 and (abs(phi) > math.radians(60) or Va < P['V_min'] or al > P['alpha_stall']):
            unsafe = True
        if t >= settle and k % 40 == 0:
            track_err.append(path_error(profile, (x[0], x[1])))
        if profile == 'doublet':  # modèle de référence du 1er ordre (constante de temps 0,3 s)
            ref_m[0] += DT / 0.3 * (phi_c - ref_m[0])
            ref_m[1] += DT / 0.3 * (th_c - ref_m[1])
            if t >= 5.0:
                att_track.append((phi - ref_m[0], th - ref_m[1]))
        if abs(phi) > math.radians(85) or Va < 0.5 * V_C or abs(th) > math.radians(60):
            unstable = True
            break
        if trace and k % 8 == 0:
            tr_rows.append((t, x[0], x[1], -x[2], math.degrees(phi), math.degrees(th), math.degrees(phi_c),
                            math.degrees(th_c), Va, x[15], mode, math.degrees(psi), math.degrees(x[12]), math.degrees(x[13])))
        # intégration jusqu'au cycle suivant, en appliquant les commandes à leur instant de sortie
        t_end = t + DT
        tc = t
        pending.sort(key=lambda e: e[0])
        while pending and pending[0][0] < t_end:
            ta, cmd = pending.pop(0)
            if ta > tc + 1e-9:
                if actuator_suite is not None:
                    aa = actuator_suite.step((ucmd[0], ucmd[1], ucmd[3]), ta)
                    ucmd = [(aa['elevon_left'] - aa['elevon_right']) / 2.0,
                            (aa['elevon_left'] + aa['elevon_right']) / 2.0,
                            ucmd[2], aa['throttle']]
                x = rk4(x, ucmd, wb, ta - tc)
                tc = ta
            ucmd = cmd
        if t_end > tc + 1e-9:
            if actuator_suite is not None:
                aa = actuator_suite.step((ucmd[0], ucmd[1], ucmd[3]), t_end)
                ucmd = [(aa['elevon_left'] - aa['elevon_right']) / 2.0,
                        (aa['elevon_left'] + aa['elevon_right']) / 2.0,
                        ucmd[2], aa['throttle']]
            x = rk4(x, ucmd, wb, t_end - tc)
    out = dict(design=design, aircraft=P['name'], block=block, plant_inertia=plant_inertia, plant_eff=plant_eff, failover=failover, guard=guard, cf_backup=cf_backup, crosscheck=crosscheck, realloc=realloc, law_backup=law_backup, init_att=str(init_att) if init_att else None, twin=str(twin) if twin else None, arch=arch, law=law, profile=profile, wind=wind, seed=seed, added_delay=added_delay,
               unstable=unstable, t_end=k * DT)
    if track_err:
        te = np.array(track_err)
        out.update(xte_mean=te.mean(), xte_rms=math.sqrt((te ** 2).mean()), xte_max=te.max())
    if att_track:
        a = np.degrees(np.array(att_track))
        out.update(att_rms_roll=math.sqrt((a[:, 0] ** 2).mean()), att_rms_pitch=math.sqrt((a[:, 1] ** 2).mean()))
    if fault:
        out.update(fault=fault, detect_ms=(detect_t - t_f) * 1e3 if detect_t else np.nan,
                   reconf_ms=(reconf_t - t_f) * 1e3 if reconf_t else np.nan,
                   att_err_pre_deg=math.degrees(att_err_pre), att_err_post_deg=math.degrees(att_err_post),
                   dh_10s=((h_10s if h_10s is not None else -x[2]) - h_start_fault),
                   dh_min=((h_min_after if h_min_after is not None else -x[2]) - h_start_fault))
    if h_spur is not None:
        out.update(dh_spur_10s=((h_spur10 if h_spur10 is not None else -x[2]) - h_spur))
    x8.STUCK = None
    if getattr(att, 'th_n', 0):  # INDI adaptative : facteurs d'efficacité estimés (moyenne sur le vol)
        out.update(theta_roll=att.th_sum[0] / att.th_n, theta_pitch=att.th_sum[1] / att.th_n)
    if init_att is not None and tr_rows:
        a = np.array([r[:10] for r in tr_rows], float)
        e_phi, e_th = np.abs(a[:, 4] - a[:, 6]), np.abs(a[:, 5] - a[:, 7])
        ok = (e_phi < 5.0) & (e_th < 3.0)
        k_ok = len(ok)
        for i in range(len(ok) - 1, -1, -1):  # premier instant à partir duquel l'erreur reste dans les tolérances
            if not ok[i]:
                break
            k_ok = i
        out.update(recovery_s=float(a[k_ok, 0]) if k_ok < len(ok) else float('nan'), alt_loss_m=float(a[0, 3] - a[:, 3].min()),
                   overshoot_phi_deg=(float(max(0.0, -a[:, 4].min())) if init_att[0] > 0 else float(max(0.0, a[:, 4].max())) if init_att[0] < 0 else float('nan')),
                   min_Va=float(a[:, 8].min()))
    out['unsafe'] = unsafe
    if tw is not None:
        silent = ('MOTOR', 'EFFLOSS', 'ELEVON', 'MOTOR+ELEVON')
        out.update(twin_alarm=tw.alarm or '', twin_detect_ms=((tw.t_alarm - t_f) * 1e3 if (tw.t_alarm is not None and t_f is not None) else float('nan')),
                   twin_false_alarm=bool(tw.alarm is not None and (fault not in silent or (t_f is not None and tw.t_alarm < t_f))),
                   twin_theta_roll=float(tw.theta[0]), twin_theta_pitch=float(tw.theta[1]), twin_mode=tw_state['mode'] or '',
                   twin_L0_err_deg=(math.degrees(tw_state['L0'] - stuck_true) if (tw_state['L0'] is not None and stuck_true is not None) else float('nan')),
                   twin_zmax=float(tw.zmax.max()),
                   twin_zw_roll=float(tw.zwmax[0]), twin_zw_pitch=float(tw.zwmax[1]), twin_zw_fx=float(tw.zwmax[2]))
    x8.MOTOR_OFF, x8.EFF_L = False, None
    if crosscheck:
        out['xc_max_deg'] = math.degrees(xc_max)
        out['xc_false_alarm'] = bool(a1_backup and (t_f is None or (detect_t is None)))
    if trace:
        out['trace'] = tr_rows
    if series:
        out['series'] = np.array(ser)
        out['t_f_cf'] = t_fault + t_off
    return out
