"""Modèle 6 ddl de l'Aerosonde (Beard & McLain, Small Unmanned Aircraft, 2012, ISBN 978-0-691-14921-9).

Paramètres repris de l'annexe du livre (édition 2012) ; à vérifier sur l'ouvrage avant publication.
État x (16) : pn, pe, pd, u, v, w, phi, theta, psi, p, q, r, da, de, dr, dt (gouvernes en rad, gaz 0..1).
"""
import math

P = dict(
    m=13.5, Jx=0.8244, Jy=1.135, Jz=1.759, Jxz=0.1204,
    S=0.55, b=2.8956, c=0.18994, Sprop=0.2027, rho=1.2682, kmotor=80.0, Cprop=1.0, e=0.9,
    CL0=0.28, Cm0=-0.02338, CLa=3.45, Cma=-0.38, CLq=0.0, Cmq=-3.6, CLde=-0.36, Cmde=-0.5,
    CDp=0.0437, CDq=0.0, CDde=0.0, M=50.0, alpha0=0.4712,
    CY0=0.0, Cl0=0.0, Cn0=0.0, CYb=-0.98, Clb=-0.12, Cnb=0.25, CYp=0.0, Clp=-0.26, Cnp=0.022,
    CYr=0.0, Clr=0.14, Cnr=-0.35, CYda=0.0, Clda=0.08, Cnda=0.06, CYdr=-0.17, Cldr=0.105, Cndr=-0.032,
    g=9.81, tau_servo=0.04, dmax=math.radians(25.0),
)
AR = P['b'] ** 2 / P['S']
_G = P['Jx'] * P['Jz'] - P['Jxz'] ** 2
G1 = P['Jxz'] * (P['Jx'] - P['Jy'] + P['Jz']) / _G
G2 = (P['Jz'] * (P['Jz'] - P['Jy']) + P['Jxz'] ** 2) / _G
G3, G4 = P['Jz'] / _G, P['Jxz'] / _G
G5, G6 = (P['Jz'] - P['Jx']) / P['Jy'], P['Jxz'] / P['Jy']
G7 = ((P['Jx'] - P['Jy']) * P['Jx'] + P['Jxz'] ** 2) / _G
G8 = P['Jx'] / _G


def sat(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def air_data(x, wind_b):
    ur, vr, wr = x[3] - wind_b[0], x[4] - wind_b[1], x[5] - wind_b[2]
    Va = math.sqrt(ur * ur + vr * vr + wr * wr)
    alpha = math.atan2(wr, ur)
    beta = math.asin(sat(vr / Va, -1.0, 1.0)) if Va > 1e-3 else 0.0
    return Va, alpha, beta


def forces_moments(x, wind_b):
    p = P
    phi, th = x[6], x[7]
    pr, qr, rr = x[9], x[10], x[11]
    da, de, dr, dt = x[12], x[13], x[14], x[15]
    Va, al, be = air_data(x, wind_b)
    qbar = 0.5 * p['rho'] * Va * Va
    a1 = min(50.0, -p['M'] * (al - p['alpha0']))
    a2 = min(50.0, p['M'] * (al + p['alpha0']))
    sig = (1 + math.exp(a1) + math.exp(a2)) / ((1 + math.exp(a1)) * (1 + math.exp(a2)))
    CLlin = p['CL0'] + p['CLa'] * al
    CL = (1 - sig) * CLlin + sig * (2 * math.copysign(1.0, al) * math.sin(al) ** 2 * math.cos(al))
    CD = p['CDp'] + CLlin ** 2 / (math.pi * p['e'] * AR)
    ca, sa = math.cos(al), math.sin(al)
    cq = p['c'] / (2 * Va) if Va > 1e-3 else 0.0
    bq = p['b'] / (2 * Va) if Va > 1e-3 else 0.0
    CX = -CD * ca + CL * sa
    CXq = -p['CDq'] * ca + p['CLq'] * sa
    CXde = -p['CDde'] * ca + p['CLde'] * sa
    CZ = -CD * sa - CL * ca
    CZq = -p['CDq'] * sa - p['CLq'] * ca
    CZde = -p['CDde'] * sa - p['CLde'] * ca
    mg = p['m'] * p['g']
    thrust = max(0.0, 0.5 * p['rho'] * p['Sprop'] * p['Cprop'] * ((p['kmotor'] * dt) ** 2 - Va * Va))  # traînée d'hélice en moulinet négligée
    fx = -mg * math.sin(th) + qbar * p['S'] * (CX + CXq * cq * qr + CXde * de) + thrust
    fy = mg * math.cos(th) * math.sin(phi) + qbar * p['S'] * (
        p['CY0'] + p['CYb'] * be + p['CYp'] * bq * pr + p['CYr'] * bq * rr + p['CYda'] * da + p['CYdr'] * dr)
    fz = mg * math.cos(th) * math.cos(phi) + qbar * p['S'] * (CZ + CZq * cq * qr + CZde * de)
    l = qbar * p['S'] * p['b'] * (p['Cl0'] + p['Clb'] * be + p['Clp'] * bq * pr + p['Clr'] * bq * rr
                                  + p['Clda'] * da + p['Cldr'] * dr)
    m = qbar * p['S'] * p['c'] * (p['Cm0'] + p['Cma'] * al + p['Cmq'] * cq * qr + p['Cmde'] * de)
    n = qbar * p['S'] * p['b'] * (p['Cn0'] + p['Cnb'] * be + p['Cnp'] * bq * pr + p['Cnr'] * bq * rr
                                  + p['Cnda'] * da + p['Cndr'] * dr)
    return fx, fy, fz, l, m, n


def deriv(x, ucmd, wind_b):
    p = P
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
    dm = p['dmax']
    return [pn_d, pe_d, pd_d,
            rr * v - qr * w + fx / m, pr * w - rr * u + fy / m, qr * u - pr * v + fz / m,
            pr + qr * sph * tth + rr * cph * tth, qr * cph - rr * sph, (qr * sph + rr * cph) / cth,
            G1 * pr * qr - G2 * qr * rr + G3 * l + G4 * n,
            G5 * pr * rr - G6 * (pr * pr - rr * rr) + mm / p['Jy'],
            G7 * pr * qr - G1 * qr * rr + G4 * l + G8 * n,
            (sat(ucmd[0], -dm, dm) - x[12]) / t, (sat(ucmd[1], -dm, dm) - x[13]) / t,
            (sat(ucmd[2], -dm, dm) - x[14]) / t, (sat(ucmd[3], 0.0, 1.0) - x[15]) / t]


def rk4(x, ucmd, wind_b, h):
    k1 = deriv(x, ucmd, wind_b)
    x2 = [a + 0.5 * h * b for a, b in zip(x, k1)]
    k2 = deriv(x2, ucmd, wind_b)
    x3 = [a + 0.5 * h * b for a, b in zip(x, k2)]
    k3 = deriv(x3, ucmd, wind_b)
    x4 = [a + h * b for a, b in zip(x, k3)]
    k4 = deriv(x4, ucmd, wind_b)
    return [a + h / 6.0 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(x, k1, k2, k3, k4)]


def trim(Va=25.0, h=100.0):
    """Vol rectiligne en palier : résout alpha, delta_e, delta_t."""
    from scipy.optimize import fsolve

    def res(z):
        al, de, dt = z
        x = [0, 0, -h, Va * math.cos(al), 0, Va * math.sin(al), 0, al, 0, 0, 0, 0, 0, de, 0, dt]
        d = deriv(x, [0, de, 0, dt], (0, 0, 0))
        return [d[3], d[5], d[10]]
    al, de, dt = fsolve(res, [0.08, -0.12, 0.35])
    x = [0, 0, -h, Va * math.cos(al), 0, Va * math.sin(al), 0, al, 0, 0, 0, 0, 0, de, 0, dt]
    return x, dict(alpha=al, de=de, dt=dt, theta=al)


if __name__ == '__main__':
    x, t = trim()
    print({k: round(v, 4) for k, v in t.items()})
