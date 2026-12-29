"""Modèle 6 ddl de l'aile volante Skywalker X8.

Coefficients aérodynamiques : Gryte et al., « Aerodynamic modeling of the Skywalker X8 fixed-wing unmanned aerial
vehicle », ICUAS 2018 (DOI 10.1109/ICUAS.2018.8453370), valeurs lues dans ressources/x8_param.mat du dépôt
github.com/krisgry/x8 (fichier créé le 14/06/2018, SHA-256 b0472b8f…e090). Formulation des efforts identique à
forces.m de ce dépôt : portance linéaire, traînée quadratique en incidence, dérapage et braquage d'élevons,
poussée de type soufflante (Beard & McLain). Selon le README du dépôt, l'inertie provient d'essais
« très approximatifs » et C_n_r a été multiplié par 6 par rapport à XFLR5.

Commandes : u = (delta_a, delta_e, delta_r, delta_t) ; delta_r est sans effet (aucune gouverne de direction).
Les élevons gauche/droit valent delta_e ± delta_a, chacun limité à ±30°.
État x (16) : pn, pe, pd, u, v, w, phi, theta, psi, p, q, r, da, de, dr, dt.
"""
import math

P = dict(
    name='Skywalker X8', m=3.364, Jx=1.229, Jy=0.1702, Jz=0.8808, Jxz=0.9343,
    S=0.75, b=2.1, c=0.35714285714285715, Sprop=0.10178760197630929, kmotor=40.0, Cprop=1.0, rho=1.225,
    CL0=0.08673556671610734, CLa=4.020328244000679, CLq=3.87, CLde=0.2780736201734713,
    CD0=0.01970001181915082, CDa1=0.07909146315766297, CDa2=1.0554699867680841, CDq=0.0,
    CDb1=-0.005842980345415388, CDb2=0.14781193079241584, CDde=0.06334739678180232,
    Cm0=0.02275, Cma=-0.4629, Cmq=-1.3012370370370372, Cmde=-0.2292,
    CY0=0.0, CYb=-0.22387215700254048, CYp=-0.13735505263157893, CYr=0.08386876842105263,
    CYda=0.043276402502774876, CYdr=0.0,
    Cl0=0.0, Clb=-0.08489628639662417, Clp=-0.40419799999999995, Clr=0.055520599999999996,
    Clda=0.12018814125782745, Cldr=0.0,
    Cn0=0.0, Cnb=0.0283, Cnp=0.004365511578947368, Cnr=-0.07200000000000001, Cnda=-0.00339, Cndr=0.0,
    g=9.81, tau_servo=0.04, dmax=math.radians(30.0), V_trim=18.0,
    has_rudder=False, alpha_stall=math.radians(15.0), V_min=12.0,
)
_G = P['Jx'] * P['Jz'] - P['Jxz'] ** 2
G1 = P['Jxz'] * (P['Jx'] - P['Jy'] + P['Jz']) / _G
G2 = (P['Jz'] * (P['Jz'] - P['Jy']) + P['Jxz'] ** 2) / _G
G3, G4 = P['Jz'] / _G, P['Jxz'] / _G
G5, G6 = (P['Jz'] - P['Jx']) / P['Jy'], P['Jxz'] / P['Jy']
G7 = ((P['Jx'] - P['Jy']) * P['Jx'] + P['Jxz'] ** 2) / _G
G8 = P['Jx'] / _G


# Paramètres de l'avion simulé (« plante ») : identiques au modèle nominal P sauf écart volontaire (essai E7).
# Les lois de commande utilisent toujours P et G1..G8 nominaux.
PP = dict(P)
PG = [G1, G2, G3, G4, G5, G6, G7, G8]
# panne d'actionneur (essai E9) : None ou ('L' | 'R', braquage figé de l'élevon en rad)
STUCK = None
# pannes silencieuses (X1-c) : MOTOR_OFF -> poussée nulle (agent A4 vivant) ; EFF_L -> autorité de l'élevon gauche × EFF_L
MOTOR_OFF = False
MOTOR_K = 1.0  # campagnes B3-I : fraction de poussée restante (panne partielle)
EFF_L = None


def set_plant(inertia=1.0, effectiveness=1.0):
    """Écart de modèle : inerties de l'avion × inertia, dérivées de commande (Clda, Cmde, Cnda, CYda, CLde, CDde) × effectiveness."""
    PP.clear()
    PP.update(P)
    for k in ('Jx', 'Jy', 'Jz', 'Jxz'):
        PP[k] = P[k] * inertia
    for k in ('Clda', 'Cmde', 'Cnda', 'CYda', 'CLde', 'CDde'):
        PP[k] = P[k] * effectiveness
    g = PP['Jx'] * PP['Jz'] - PP['Jxz'] ** 2
    PG[:] = [PP['Jxz'] * (PP['Jx'] - PP['Jy'] + PP['Jz']) / g, (PP['Jz'] * (PP['Jz'] - PP['Jy']) + PP['Jxz'] ** 2) / g,
             PP['Jz'] / g, PP['Jxz'] / g, (PP['Jz'] - PP['Jx']) / PP['Jy'], PP['Jxz'] / PP['Jy'],
             ((PP['Jx'] - PP['Jy']) * PP['Jx'] + PP['Jxz'] ** 2) / g, PP['Jx'] / g]


def sat(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def mix_limit(da, de):
    """Limite les élevons (de ± da) à ±dmax en conservant les commandes autant que possible."""
    dm = P['dmax']
    l, r = sat(de + da, -dm, dm), sat(de - da, -dm, dm)
    return 0.5 * (l - r), 0.5 * (l + r)


def air_data(x, wind_b):
    ur, vr, wr = x[3] - wind_b[0], x[4] - wind_b[1], x[5] - wind_b[2]
    Va = math.sqrt(ur * ur + vr * vr + wr * wr)
    if Va < 1e-5:
        Va = 1e-5
    return Va, math.atan2(wr, ur), math.asin(sat(vr / Va, -1.0, 1.0))


def forces_moments(x, wind_b):
    p = PP
    phi, th = x[6], x[7]
    pr, qr, rr = x[9], x[10], x[11]
    da, de, dt = x[12], x[13], x[15]
    Va, al, be = air_data(x, wind_b)
    qS = 0.5 * p['rho'] * Va * Va * p['S']
    cq, bq = p['c'] / (2 * Va), p['b'] / (2 * Va)
    lift = qS * (p['CL0'] + p['CLa'] * al + p['CLq'] * cq * qr + p['CLde'] * de)
    drag = qS * (p['CD0'] + p['CDa1'] * al + p['CDa2'] * al * al + p['CDb1'] * be + p['CDb2'] * be * be
                 + p['CDq'] * cq * qr + p['CDde'] * de * de)
    fy_s = qS * (p['CY0'] + p['CYb'] * be + p['CYp'] * bq * pr + p['CYr'] * bq * rr + p['CYda'] * da)
    l = qS * p['b'] * (p['Cl0'] + p['Clb'] * be + p['Clp'] * bq * pr + p['Clr'] * bq * rr + p['Clda'] * da)
    m = qS * p['c'] * (p['Cm0'] + p['Cma'] * al + p['Cmq'] * cq * qr + p['Cmde'] * de)
    n = qS * p['b'] * (p['Cn0'] + p['Cnb'] * be + p['Cnp'] * bq * pr + p['Cnr'] * bq * rr + p['Cnda'] * da)
    # repère stabilité -> corps : F = (Rz(beta) Ry(alpha))^T [-D, fy, -L]
    ca, sa, cb, sb = math.cos(al), math.sin(al), math.cos(be), math.sin(be)
    s0, s1, s2 = -drag, fy_s, -lift
    fx = ca * cb * s0 + ca * sb * s1 - sa * s2
    fy = -sb * s0 + cb * s1
    fz = sa * cb * s0 + sa * sb * s1 + ca * s2
    Vd = Va + dt * (p['kmotor'] - Va)
    thrust = 0.0 if MOTOR_OFF else MOTOR_K * 0.5 * p['rho'] * p['Sprop'] * p['Cprop'] * Vd * (Vd - Va)
    mg = p['m'] * p['g']
    fx += -mg * math.sin(th) + thrust
    fy += mg * math.cos(th) * math.sin(phi)
    fz += mg * math.cos(th) * math.cos(phi)
    return fx, fy, fz, l, m, n


def deriv(x, ucmd, wind_b):
    p = PP
    g1, g2, g3, g4, g5, g6, g7, g8 = PG
    fx, fy, fz, l, mm, n = forces_moments(x, wind_b)
    u, v, w = x[3], x[4], x[5]
    phi, th, psi = x[6], x[7], x[8]
    pr, qr, rr = x[9], x[10], x[11]
    cph, sph, cth, sth, cps, sps = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th), math.cos(psi), math.sin(psi)
    pn_d = cth * cps * u + (sph * sth * cps - cph * sps) * v + (cph * sth * cps + sph * sps) * w
    pe_d = cth * sps * u + (sph * sth * sps + cph * cps) * v + (cph * sth * sps - sph * cps) * w
    pd_d = -sth * u + sph * cth * v + cph * cth * w
    m = p['m']
    tth = sth / cth
    t = p['tau_servo']
    da_c, de_c = mix_limit(ucmd[0], ucmd[1])
    if EFF_L is not None:  # perte partielle d'autorité de l'élevon gauche
        e_l, e_r = (de_c + da_c) * EFF_L, de_c - da_c
        da_c, de_c = 0.5 * (e_l - e_r), 0.5 * (e_l + e_r)
    if STUCK is not None:  # élevon figé : l'autre élevon reste commandé
        # (V9) noms distincts : avant V9, « l » écrasait le moment de roulis calculé plus haut
        e_l, e_r = de_c + da_c, de_c - da_c
        if STUCK[0] == 'L':
            e_l = STUCK[1]
        else:
            e_r = STUCK[1]
        da_c, de_c = 0.5 * (e_l - e_r), 0.5 * (e_l + e_r)
    return [pn_d, pe_d, pd_d,
            rr * v - qr * w + fx / m, pr * w - rr * u + fy / m, qr * u - pr * v + fz / m,
            pr + qr * sph * tth + rr * cph * tth, qr * cph - rr * sph, (qr * sph + rr * cph) / cth,
            g1 * pr * qr - g2 * qr * rr + g3 * l + g4 * n,
            g5 * pr * rr - g6 * (pr * pr - rr * rr) + mm / p['Jy'],
            g7 * pr * qr - g1 * qr * rr + g4 * l + g8 * n,
            (da_c - x[12]) / t, (de_c - x[13]) / t, -x[14] / t, (sat(ucmd[3], 0.0, 1.0) - x[15]) / t]


def rk4(x, ucmd, wind_b, h):
    k1 = deriv(x, ucmd, wind_b)
    x2 = [a + 0.5 * h * b for a, b in zip(x, k1)]
    k2 = deriv(x2, ucmd, wind_b)
    x3 = [a + 0.5 * h * b for a, b in zip(x, k2)]
    k3 = deriv(x3, ucmd, wind_b)
    x4 = [a + h * b for a, b in zip(x, k3)]
    k4 = deriv(x4, ucmd, wind_b)
    return [a + h / 6.0 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(x, k1, k2, k3, k4)]


def trim(Va=None, h=100.0):
    """Vol rectiligne en palier : résout alpha, delta_e, delta_t."""
    from scipy.optimize import fsolve
    Va = Va or P['V_trim']

    def res(z):
        al, de, dt = z
        x = [0, 0, -h, Va * math.cos(al), 0, Va * math.sin(al), 0, al, 0, 0, 0, 0, 0, de, 0, dt]
        d = deriv(x, [0, de, 0, dt], (0, 0, 0))
        return [d[3], d[5], d[10]]
    al, de, dt = (float(v) for v in fsolve(res, [0.03, 0.03, 0.12]))
    x = [0, 0, -h, Va * math.cos(al), 0, Va * math.sin(al), 0, al, 0, 0, 0, 0, 0, de, 0, dt]
    return x, dict(alpha=al, de=de, dt=dt, theta=al, V=Va)


if __name__ == '__main__':
    x, t = trim()
    print({k: round(v, 4) for k, v in t.items()}, 'Gryte (simX8.m) : de=0.0370, dt=0.1219, theta=0.0308')
