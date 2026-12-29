"""Lois de commande : attitude PID séquencé ou INDI (agent A1), TECS et guidage L1 (agent A2)."""
import math
from aircraft import P, G1, G2, G3, G4, G5, G6, G7, G8, sat

DT = 2.5e-3
V_REF = P['V_trim']
# gains par cellule : boucle de vitesse PID (P, I) en roulis, tangage, lacet ; INDI K_nu ; TECS poussée (P, I)
GAINS = {
    # X8 : boucles de vitesse réglées pour une bande passante de 15 rad/s (servo : 25 rad/s) pour les deux lois
    'Skywalker X8': dict(p=(0.22, 0.30), q=(0.20, 0.60), r=(0.0, 0.0), knu=(15.0, 15.0, 0.0), thr=(1.0, 0.3)),
    'Aerosonde': dict(p=(0.15, 0.30), q=(0.50, 0.80), r=(0.50, 0.20), knu=(14.0, 12.0, 6.0), thr=(0.6, 0.25)),
    # T-28 (X1-c V12) : gains de l'Aerosonde comme point de départ, ajustés sur les graines de calibration 12000+
    'Carbon Z T-28': dict(p=(0.15, 0.30), q=(0.50, 0.80), r=(0.50, 0.20), knu=(14.0, 12.0, 6.0), thr=(0.6, 0.25)),
}[P['name']]
Q_REF = 0.5 * P['rho'] * V_REF ** 2
PHI_MAX = math.radians(35.0)
SM = dict(lam=2.0, ks=10.0, phi=0.2)
PI_NU = 5.0  # INDI+PID : gain intégral de la commande virtuelle (s^-2), temps intégral Kν/KI = 3 s (réglé sur les graines 2000-2002, 3000)


class SecondOrderFilter:
    """Filtre passe-bas du 2e ordre (wn, zeta) ; fournit aussi la dérivée filtrée."""

    def __init__(self, wn, zeta, x0=0.0, dt=DT):
        self.wn, self.z, self.dt = wn, zeta, dt
        self.y, self.yd = x0, 0.0

    def step(self, x):
        n = 4  # sous-pas pour la stabilité de l'intégration
        h = self.dt / n
        for _ in range(n):
            ydd = self.wn ** 2 * (x - self.y) - 2 * self.z * self.wn * self.yd
            self.yd += h * ydd
            self.y += h * self.yd
        return self.y, self.yd


class Attitude:
    """Boucle d'angle (P) + boucle de vitesse angulaire (PID séquencé ou INDI)."""

    def __init__(self, law, trim):
        self.law = law
        self.trim = trim
        self.ip = self.iq = self.ir = 0.0
        self.k_ang = (4.0, 4.0)  # phi, theta -> consigne de vitesse
        # variantes INDI : 'INDIM' position des gouvernes mesurée ; 'INDI' position estimée par un modèle
        # d'actionneur du 1er ordre (servos sans retour de position, Smeur et al. 2016) ; 'INDIA' idem avec
        # estimation en ligne de l'efficacité des gouvernes (gradient normalisé sur les incréments filtrés)
        if law.startswith('INDI'):
            self.fw = [SecondOrderFilter(40.0, 0.8) for _ in range(3)]
            self.fu = [SecondOrderFilter(40.0, 0.8, x0=v) for v in (0.0, trim['de'], 0.0)]
            self.knu = GAINS['knu']
            self.u_model = [0.0, trim['de'], 0.0]
            self.u_cmd = [0.0, trim['de'], 0.0]
            self.theta = [1.0, 1.0]  # facteurs d'efficacité estimés (roulis, tangage)
            self.prev = None
            self.ie = [0.0, 0.0]

    def rate_setpoints(self, est, phi_c, th_c, Va):
        phi, th = est['phi'], est['theta']
        g = P['g']
        Va = max(Va, 8.0)
        p_c = sat(self.k_ang[0] * (phi_c - phi), -1.5, 1.5)
        q_c = sat(self.k_ang[1] * (th_c - th), -0.8, 0.8) + g / Va * math.sin(phi) * math.tan(phi) * math.cos(th)
        r_c = g / Va * math.sin(phi) * math.cos(th)
        return p_c, q_c, r_c

    def step(self, est, gyro, act, phi_c, th_c, Va, qbar):
        p_c, q_c, r_c = self.rate_setpoints(est, phi_c, th_c, Va)
        p, q, r = gyro
        dm = P['dmax']
        if self.law == 'PID':
            s = sat(Q_REF / max(qbar, 50.0), 0.5, 2.0)  # séquencement sur la pression dynamique
            ep, eq, er = p_c - p, q_c - q, r_c - r
            self.ip = sat(self.ip + ep * DT, -0.5, 0.5)
            self.iq = sat(self.iq + eq * DT, -0.5, 0.5)
            self.ir = sat(self.ir + er * DT, -0.5, 0.5)
            kp, kq, kr = GAINS['p'], GAINS['q'], GAINS['r']
            da = s * (kp[0] * ep + kp[1] * self.ip)
            de = self.trim['de'] - s * (kq[0] * eq + kq[1] * self.iq)
            dr = -s * (kr[0] * er + kr[1] * self.ir)  # nul sans gouverne de direction
            return [sat(da, -dm, dm), sat(de, -dm, dm), sat(dr, -dm, dm)]
        # INDI
        if self.law != 'INDIM':  # modèle d'actionneur (constante de temps nominale) piloté par la commande
            a = DT / P['tau_servo']
            self.u_model = [m + a * (c - m) for m, c in zip(self.u_model, self.u_cmd)]
            act = self.u_model
        wf = [f.step(w) for f, w in zip(self.fw, gyro)]
        uf = [f.step(u)[0] for f, u in zip(self.fu, act)]
        wdot0 = [d for _, d in wf]
        nu = [self.knu[0] * (p_c - wf[0][0]), self.knu[1] * (q_c - wf[1][0]), self.knu[2] * (r_c - wf[2][0])]
        Sb, Sc = qbar * P['S'] * P['b'], qbar * P['S'] * P['c']
        # G = J^-1 * dM/du avec u = (da, de, dr)
        Ll_a, Ll_r = Sb * P['Clda'], Sb * P['Cldr']
        Nn_a, Nn_r = Sb * P['Cnda'], Sb * P['Cndr']
        Mm_e = Sc * P['Cmde']
        g11, g13 = G3 * Ll_a + G4 * Nn_a, G3 * Ll_r + G4 * Nn_r
        g31, g33 = G4 * Ll_a + G8 * Nn_a, G4 * Ll_r + G8 * Nn_r
        g22 = Mm_e / P['Jy']
        if getattr(self, 'ext_theta', None) is not None:  # X1-c : efficacité recalée par l'agent jumeau A7 (1 Hz)
            g11, g13, g22 = g11 * self.ext_theta[0], g13 * self.ext_theta[0], g22 * self.ext_theta[1]
        if self.law == 'INDIA':
            # amortissement nominal retiré de l'incrément mesuré (sinon l'estimation est biaisée en boucle fermée)
            Vn = max(Va, 8.0)
            Lp = Sb * P['b'] / (2 * Vn) * (G3 * P['Clp'] + G4 * P['Cnp'])
            Mq = Sc * P['c'] / (2 * Vn) * P['Cmq'] / P['Jy']
            if self.prev is not None:
                for i, (gi, ui, dmp) in enumerate(((g11, 0, Lp), (g22, 1, Mq))):
                    du = uf[ui] - self.prev[1][ui]
                    dw = wdot0[ui] - self.prev[0][ui] - dmp * (wf[ui][0] - self.prev[2][ui])
                    phi_r = gi * du
                    if abs(phi_r) > 0.05:  # mise à jour seulement si l'incrément de commande est excitant
                        err = dw - self.theta[i] * phi_r
                        self.theta[i] = sat(self.theta[i] + 0.02 * err * phi_r / (1e-3 + phi_r * phi_r), 0.3, 3.0)
            self.prev = (list(wdot0), list(uf), [w for w, _ in wf])
            self.th_sum = [getattr(self, 'th_sum', [0.0, 0.0])[j] + self.theta[j] for j in range(2)]
            self.th_n = getattr(self, 'th_n', 0) + 1
            g11, g13, g22 = g11 * self.theta[0], g13 * self.theta[0], g22 * self.theta[1]
        if self.law == 'INDIPI':  # INDI+PID : commande virtuelle PI (terme intégral sur l'erreur de vitesse angulaire)
            ew = [p_c - wf[0][0], q_c - wf[1][0]]
            self.ie = [sat(self.ie[i] + ew[i] * DT, -0.5, 0.5) for i in range(2)]
            nu[0] += PI_NU * self.ie[0]
            nu[1] += PI_NU * self.ie[1]
        if self.law == 'INDISM':  # terme glissant borné (surface s = e + lambda * intégrale de e), inspiré du SMC-MFC
            ew = [p_c - wf[0][0], q_c - wf[1][0]]
            self.ie = [sat(self.ie[i] + ew[i] * DT, -0.5, 0.5) for i in range(2)]
            for i in range(2):
                sig = ew[i] + SM['lam'] * self.ie[i]
                nu[i] += SM['ks'] * sat(sig / SM['phi'], -1.0, 1.0)
        e1, e2, e3 = nu[0] - wdot0[0], nu[1] - wdot0[1], nu[2] - wdot0[2]
        if P['has_rudder']:
            det = g11 * g33 - g13 * g31
            dda = (g33 * e1 - g13 * e3) / det
            ddr = (-g31 * e1 + g11 * e3) / det
        else:  # aile volante : INDI sur roulis et tangage seulement, lacet non commandé
            dda, ddr = e1 / g11, 0.0
        dde = e2 / g22
        self.u_cmd = [sat(uf[0] + dda, -dm, dm), sat(uf[1] + dde, -dm, dm), sat(uf[2] + ddr, -dm, dm)]
        return list(self.u_cmd)


class TECS:
    """Commande d'énergie totale : gaz <- taux d'énergie totale, assiette <- répartition."""

    def __init__(self, trim, dt=0.02):
        self.trim, self.dt = trim, dt
        self.iT = self.iD = 0.0
        self.vprev = None
        self.vdot = 0.0

    def step(self, h, hdot, Va, h_c, V_c, glide=False, vdot=0.0):
        g = P['g']
        self.vdot += 0.5 * (vdot - self.vdot)  # accélération inertielle le long de la trajectoire
        gam = hdot / max(Va, 10.0)
        if glide:  # propulsion perdue : l'assiette tient la vitesse de plané
            th_c = self.trim['theta'] - 0.04 * (V_c - Va) - 0.05
            return sat(th_c, -0.35, 0.35), 0.0
        gam_c = sat(0.4 * (h_c - h) / max(Va, 10.0), -0.15, 0.15)
        vdot_c = sat(0.3 * (V_c - Va), -2.0, 2.0)
        eT = (gam_c + vdot_c / g) - (gam + self.vdot / g)
        eD = (gam_c - vdot_c / g) - (gam - self.vdot / g)
        self.iT = sat(self.iT + eT * self.dt, -1.0, 1.0)
        self.iD = sat(self.iD + eD * self.dt, -1.0, 1.0)
        dt_c = self.trim['dt'] + GAINS['thr'][0] * eT + GAINS['thr'][1] * self.iT
        th_c = self.trim['theta'] + 0.8 * eD + 0.25 * self.iD
        return sat(th_c, -0.35, 0.35), sat(dt_c, 0.0, 1.0)


class L1Guidance:
    """Guidage latéral non linéaire L1 (Park et al., 2007), formulation proche d'ArduPilot."""

    def __init__(self, period=15.0, damping=0.75):
        self.T, self.z = period, damping

    def _lat_acc(self, vel, u, xtrack_left, ff=0.0):
        """u : direction de la trajectoire ; xtrack_left : écart positif à gauche ; retour positif = virage à droite."""
        vg = max(math.hypot(*vel), 5.0)
        L1 = self.T * self.z * vg / math.pi
        x_vel_left = vel[0] * u[1] - vel[1] * u[0]
        l_vel = vel[0] * u[0] + vel[1] * u[1]
        nu2 = math.atan2(x_vel_left, l_vel)
        nu1 = math.asin(sat(xtrack_left / L1, -0.7071, 0.7071))
        nu = sat(nu1 + nu2, -math.pi / 2, math.pi / 2)
        return 4 * self.z ** 2 * vg ** 2 / L1 * math.sin(nu) + ff

    def line(self, pos, vel, A, B):
        dx, dy = B[0] - A[0], B[1] - A[1]
        d = math.hypot(dx, dy)
        u = (dx / d, dy / d)
        rx, ry = pos[0] - A[0], pos[1] - A[1]
        return self._lat_acc(vel, u, rx * u[1] - ry * u[0])

    def circle(self, pos, vel, C, R, cw=True):
        """Cercle horaire (cw, vu de dessus, nord en haut) ou antihoraire."""
        rx, ry = pos[0] - C[0], pos[1] - C[1]
        d = max(math.hypot(rx, ry), 1.0)
        er = (rx / d, ry / d)
        vg = math.hypot(*vel)
        if cw:
            return self._lat_acc(vel, (-er[1], er[0]), d - R, vg ** 2 / R)
        return self._lat_acc(vel, (er[1], -er[0]), R - d, -vg ** 2 / R)


def roll_command(lat_acc):
    return sat(math.atan(lat_acc / P['g']), -PHI_MAX, PHI_MAX)
