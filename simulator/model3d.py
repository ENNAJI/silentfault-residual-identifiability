"""Modèle 3D paramétrique de l'aile volante (type Skywalker X8) et intégration des agents SMART-FW.

Géométrie APPROCHÉE, cohérente avec les paramètres du modèle aérodynamique (x8.py) : envergure 2,10 m, surface 0,75 m²
(corde d'emplanture 0,50 m, corde de bout 0,214 m), flèche de bord d'attaque 30°, profil symétrique de 12 %,
élevons sur les 60 % extérieurs de la demi-envergure (25 % de la corde locale), winglets de 0,15 m, hélice propulsive
de 0,254 m. Les cotes réelles du X8 ne sont pas publiées avec le modèle de Gryte et al. ; elles sont à relever sur la
cellule. Repère avion : x vers l'arrière depuis l'apex du bord d'attaque, y vers la droite, z vers le haut.

Sorties (python3 model3d.py --version 10) : figures/V<n>/fig_design3d.{svg,pdf,png}, results/V<n>/x8_model.stl,
results/V<n>/design3d.json (positions des agents, longueur du bus, corde aérodynamique moyenne, foyer).
draw_aircraft(ax, pos, phi, theta, psi, scale) trace l'avion orienté dans un repère 3D (figures de vol).
"""
import argparse
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GEOM = dict(span=2.10, c_root=0.50, c_tip=0.214, sweep_le_deg=30.0, t_c=0.12, elevon_start=0.40, elevon_chord=0.25,
            winglet_h=0.15, prop_d=0.254)


def _airfoil(n=24, t=0.12):
    """Profil symétrique NACA 00xx (corde unitaire) : contour fermé (x, z)."""
    x = 0.5 * (1 - np.cos(np.linspace(0, math.pi, n)))
    zt = 5 * t * (0.2969 * np.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1036 * x ** 4)
    return np.concatenate([x, x[::-1][1:]]), np.concatenate([zt, -zt[::-1][1:]])


def wing_sections(g=GEOM, n_span=9):
    """Sections du demi-voilure droit : liste de (y, x_bord_attaque, corde)."""
    b2 = g['span'] / 2
    tl = math.tan(math.radians(g['sweep_le_deg']))
    out = []
    for eta in np.linspace(0, 1, n_span):
        y = eta * b2
        out.append((y, y * tl, g['c_root'] + eta * (g['c_tip'] - g['c_root'])))
    return out


def geometry_summary(g=GEOM):
    lam = g['c_tip'] / g['c_root']
    S = (g['c_root'] + g['c_tip']) / 2 * g['span']
    mac = 2 / 3 * g['c_root'] * (1 + lam + lam ** 2) / (1 + lam)
    y_mac = g['span'] / 6 * (1 + 2 * lam) / (1 + lam)
    x_le_mac = y_mac * math.tan(math.radians(g['sweep_le_deg']))
    return dict(S=S, AR=g['span'] ** 2 / S, taper=lam, mac=mac, y_mac=y_mac, x_le_mac=x_le_mac,
                x_ac=x_le_mac + 0.25 * mac)


def wing_mesh(g=GEOM):
    """Maillage triangulaire du voilure complet (deux demi-voilures + bouts fermés)."""
    ax_, az_ = _airfoil(t=g['t_c'])
    secs = wing_sections(g)
    rings = []
    for y, xle, c in secs:
        rings.append(np.stack([xle + ax_ * c, np.full_like(ax_, y), az_ * c], 1))
    tris = []
    for side in (1, -1):
        R = [r * np.array([1, side, 1]) for r in rings]
        for a, b in zip(R[:-1], R[1:]):
            for i in range(len(a) - 1):
                tris += [(a[i], b[i], b[i + 1]), (a[i], b[i + 1], a[i + 1])]
        tip = R[-1]
        c0 = tip.mean(0)
        tris += [(c0, tip[i], tip[i + 1]) for i in range(len(tip) - 1)]
    # winglets (plaques planes au bout)
    y, xle, c = secs[-1]
    for side in (1, -1):
        p = [np.array([xle, side * y, 0]), np.array([xle + c, side * y, 0]),
             np.array([xle + c, side * y, g['winglet_h']]), np.array([xle + 0.5 * c, side * y, g['winglet_h']])]
        tris += [(p[0], p[1], p[2]), (p[0], p[2], p[3])]
    return np.array(tris)


def write_stl(path, tris, name='x8_like'):
    with open(path, 'w') as f:
        f.write(f'solid {name}\n')
        for t in tris:
            nrm = np.cross(t[1] - t[0], t[2] - t[0])
            nn = np.linalg.norm(nrm)
            nrm = nrm / nn if nn > 0 else nrm
            f.write(f' facet normal {nrm[0]:.6e} {nrm[1]:.6e} {nrm[2]:.6e}\n  outer loop\n')
            for v in t:
                f.write(f'   vertex {v[0]:.6e} {v[1]:.6e} {v[2]:.6e}\n')
            f.write('  endloop\n endfacet\n')
        f.write(f'endsolid {name}\n')


def agent_layout(g=GEOM):
    """Positions proposées des agents (m, repère avion) : A1 et A1' près du centre de gravité (IMU propres),
    A3 et GNSS sur le dessus, A4 près du moteur propulsif, A5 près de l'antenne ; bus CAN FD en chaîne."""
    gs = geometry_summary(g)
    xcg = gs['x_ac'] - 0.06  # marge statique supposée d'environ 15 % de la corde moyenne (à mesurer)
    L = {'A1': (xcg - 0.03, 0.04, 0.0), "A1'": (xcg - 0.03, -0.04, 0.0), 'A2': (xcg + 0.06, 0.05, 0.0),
         'A3': (xcg - 0.10, 0.0, 0.03), 'A4': (g['c_root'] - 0.06, 0.0, 0.0), 'A5': (xcg + 0.12, -0.10, 0.0),
         'A6': (xcg + 0.06, -0.05, 0.0)}
    order = ['A3', 'A1', "A1'", 'A6', 'A2', 'A5', 'A4']
    pts = np.array([L[k] for k in order])
    bus_len = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
    servo = {'servo_L': (0.75 * math.tan(math.radians(g['sweep_le_deg'])) + 0.24, -0.75, 0.0),
             'servo_R': (0.75 * math.tan(math.radians(g['sweep_le_deg'])) + 0.24, 0.75, 0.0)}
    return dict(agents=L, order=order, bus_length_m=bus_len, x_cg=xcg, servos=servo,
                servo_cable_m=float(np.linalg.norm(np.array(servo['servo_R']) - np.array(L['A1']))))


def rot(phi, theta, psi):
    """Matrice corps -> inertiel (NED), angles en radians."""
    cf, sf, ct, st, cp, sp = math.cos(phi), math.sin(phi), math.cos(theta), math.sin(theta), math.cos(psi), math.sin(psi)
    return np.array([[ct * cp, sf * st * cp - cf * sp, cf * st * cp + sf * sp],
                     [ct * sp, sf * st * sp + cf * cp, cf * st * sp - sf * cp],
                     [-st, sf * ct, cf * ct]])


def outline(g=GEOM):
    """Contour plan (x, y) de l'aile, pour les glyphes de vol."""
    secs = wing_sections(g, 2)
    (y0, x0, c0), (y1, x1, c1) = secs
    return np.array([[x0, 0], [x1, y1], [x1 + c1, y1], [x0 + c0, 0], [x1 + c1, -y1], [x1, -y1], [x0, 0]])


def draw_aircraft(ax, pos_neu, phi, theta, psi, scale=20.0, color='#2a78d6', alpha=0.85):
    """Trace l'aile orientée à la position (nord, est, hauteur) ; angles en radians ; scale = facteur d'agrandissement."""
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    o = outline()
    gs = geometry_summary()
    body = np.stack([-(o[:, 0] - gs['x_ac']), o[:, 1], np.zeros(len(o))], 1) * scale  # x avion vers l'avant
    Rm = rot(phi, theta, psi)
    ned = body @ Rm.T
    P = np.stack([pos_neu[0] + ned[:, 0], pos_neu[1] + ned[:, 1], pos_neu[2] - ned[:, 2]], 1)  # NED -> (N, E, h)
    ax.add_collection3d(Poly3DCollection([P[:, [1, 0, 2]]], facecolor=color, edgecolor='#1a1a19', lw=0.4, alpha=alpha))
    fin = np.array([[0, 0, 0], [0, 0, -0.15]]) * scale @ Rm.T  # mât indiquant le haut de l'avion
    ax.plot([pos_neu[1], pos_neu[1] + fin[1, 1]], [pos_neu[0], pos_neu[0] + fin[1, 0]], [pos_neu[2], pos_neu[2] - fin[1, 2]],
            color='#1a1a19', lw=0.8)


def _body_to_plot(P, phi, theta, psi, pos, scale):
    """Points du repère avion (x arrière depuis l'apex, y droite, z haut) -> axes de tracé (est, nord, hauteur)."""
    gs = geometry_summary()
    frd = np.stack([-(P[:, 0] - gs['x_ac']), P[:, 1], -P[:, 2]], 1) * scale  # avant, droite, bas, origine au foyer
    ned = frd @ rot(phi, theta, psi).T
    return np.stack([pos[1] + ned[:, 1], pos[0] + ned[:, 0], pos[2] - ned[:, 2]], 1)


def render_x8(ax, phi=0.0, theta=0.0, psi=0.0, pos=(0.0, 0.0, 0.0), scale=1.0, color='#9db8d6', alpha=1.0, edge=None,
              elevons=(0.0, 0.0), faults=(), coarse=False, light=(0.3, -0.5, 0.8), span_crop=None, show_elevons=True, show_prop=True, elevon_cols=None):
    """Rendu 3D ombré de l'aile volante (voilure profilée, winglets, élevons, hélice) dans un axe 3D matplotlib.

    phi, theta, psi en radians ; pos = (nord, est, hauteur) ; elevons = braquages (gauche, droit) en degrés, positifs
    vers le bas ; faults : 'motor' (hélice barrée en rouge), 'elevon_L' (élevon gauche en rouge) ; coarse : maillage
    allégé pour les glyphes de trajectoire."""
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from matplotlib.colors import to_rgb
    g = GEOM
    tris = wing_mesh_coarse() if coarse else wing_mesh()
    if span_crop is not None:  # partie centrale seulement (vues rapprochées sans débordement des faces 3D)
        tris = np.array([t for t in tris if np.abs(t[:, 1]).max() <= span_crop])
    T = np.array([_body_to_plot(t, phi, theta, psi, pos, scale) for t in tris])
    nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    L = np.array(light) / np.linalg.norm(light)
    shade = 0.55 + 0.45 * np.abs(nrm @ L)
    base = np.array(to_rgb(color))
    fc = np.clip(base[None, :] * shade[:, None], 0, 1)
    ax.add_collection3d(Poly3DCollection(T, facecolors=np.c_[fc, np.full(len(fc), alpha)], edgecolor=edge or 'none',
                                         lw=0.15 if edge else 0))
    # élevons : 25 % arrière de la corde sur les 60 % extérieurs de la demi-envergure, braqués autour de la charnière
    b2, tl = g['span'] / 2, math.tan(math.radians(g['sweep_le_deg']))
    for side, d, key in (() if not show_elevons else ((-1, elevons[0], 'elevon_L'), (1, elevons[1], 'elevon_R'))):
        quad = []
        for eta in (g['elevon_start'], 1.0):
            y = eta * b2
            c = g['c_root'] + eta * (g['c_tip'] - g['c_root'])
            xh = y * tl + (1 - g['elevon_chord']) * c
            ce = g['elevon_chord'] * c
            quad.append((xh, side * y, 0.0))
            quad.append((xh + ce * math.cos(math.radians(d)), side * y, -ce * math.sin(math.radians(d))))
        Q = _body_to_plot(np.array([quad[0], quad[1], quad[3], quad[2]]), phi, theta, psi, pos, scale)
        col = '#b3261e' if key in faults else '#5b6f86'
        if elevon_cols is not None:
            col = elevon_cols[0 if key == 'elevon_L' else 1]
        bad = key in faults
        ax.add_collection3d(Poly3DCollection([Q], facecolor=col, edgecolor=col if bad else '#1a1a19', lw=1.6 if bad else 0.3,
                                             alpha=1.0 if bad else min(1.0, alpha + 0.1)))
    # hélice propulsive (disque) au bord de fuite de l'emplanture
    if not show_prop:
        return T
    a = np.linspace(0, 2 * math.pi, 28)
    r = g['prop_d'] / 2
    D = np.stack([np.full_like(a, g['c_root'] + 0.080), r * np.cos(a), r * np.sin(a)], 1)  # plan d'hélice déporté (= x1c_elements)
    Dp = _body_to_plot(D, phi, theta, psi, pos, scale)
    bad = 'motor' in faults
    ax.add_collection3d(Poly3DCollection([Dp], facecolor='#b3261e' if bad else '#c9c9c4', edgecolor='#b3261e' if bad else '#52514c',
                                         lw=0.5, alpha=0.55))
    if bad:
        for k in (0, 7):
            seg = _body_to_plot(np.array([D[k], D[k + 14]]), phi, theta, psi, pos, scale)
            ax.plot(seg[:, 0], seg[:, 1], seg[:, 2], color='#b3261e', lw=1.2)
    return T


def box_faces(center, size):
    """Six faces (repère avion : x arrière, y droite, z haut) d'un boîtier centré en center, de dimensions size (L, l, h)."""
    cx, cy, cz = center
    L, W, H = size
    xs, ys, zs = (cx - L / 2, cx + L / 2), (cy - W / 2, cy + W / 2), (cz - H / 2, cz + H / 2)
    v = np.array([[x, y, z] for x in xs for y in ys for z in zs])
    idx = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [v[list(f)] for f in idx]


def render_box(ax, center, size, color='#2f6f3e', alpha=1.0, edge='#1a1a19', phi=0.0, theta=0.0, psi=0.0, pos=(0.0, 0.0, 0.0), scale=1.0):
    """Trace un boîtier (carte électronique, batterie) dans un axe 3D, dans le même repère que render_x8."""
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    F = [_body_to_plot(f, phi, theta, psi, pos, scale) for f in box_faces(center, size)]
    ax.add_collection3d(Poly3DCollection(F, facecolor=color, edgecolor=edge, lw=0.4, alpha=alpha))


def planform_centroid(g=GEOM):
    """Centre géométrique de la forme en plan (centroïde de surface du contour), en x depuis l'apex."""
    o = outline(g)[:-1]
    x, y = o[:, 0], o[:, 1]
    a = x * np.roll(y, -1) - np.roll(x, -1) * y
    A = a.sum() / 2
    return float(((x + np.roll(x, -1)) * a).sum() / (6 * A))


BOARD = (0.053, 0.021, 0.012)   # carte WeAct « Black Pill » STM32H523CE : format supposé, à mesurer
BATTERY = (0.140, 0.045, 0.030)  # batterie générique (4S, ~5 Ah) : format supposé


def x1c_layout(g=GEOM):
    """Disposition des agents demandée pour l'article X1-c (repère avion, m) : A1/A1' au niveau du CG, A3 sur le dos à
    l'avant dans l'axe, A2 à côté de la batterie, A6 au centre géométrique, A4 à l'arrière près du moteur, A5 sous le
    ventre à l'arrière, A7 au barycentre des autres agents. Positions proposées, à confirmer sur la cellule."""
    gs = geometry_summary(g)
    xcg = gs['x_ac'] - 0.11514 * 0.35714  # CG implicite du modèle aérodynamique : marge -Cmα/CLα = 11,5 % de c
    xg = planform_centroid(g)
    bat = (xcg - 0.11, 0.0, 0.0)
    A = {'A1': (xcg, 0.035, 0.0), "A1'": (xcg, -0.035, 0.0), 'A3': (xcg - 0.17, 0.0, 0.034),
         'A2': (bat[0], 0.06, 0.0), 'A6': (xg, 0.0, 0.0), 'A4': (g['c_root'] - 0.055, 0.035, 0.0),
         'A5': (g['c_root'] - 0.075, -0.035, -0.022)}  # ventre arrière, dans la nacelle
    others = np.array(list(A.values()))
    A['A7'] = (float(others[:, 0].mean()), float(others[:, 1].mean()), 0.0)  # barycentre : entre A1 et A1'
    order = ['A3', 'A2', 'A1', 'A7', "A1'", 'A5', 'A6', 'A4']
    pts = np.array([A[k] for k in order])
    return dict(agents=A, battery=bat, order=order, x_cg=xcg, x_geo=xg,
                bus_length_m=float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1))))


def x1c_elements(g=GEOM):
    """Tous les éléments du drone (configuration X1-c) : nom -> dict(c=centre, size=(L, l, h), col, cat, m=masse en kg).
    Positions et formats proposés, masses typiques de composants de cette classe : HYPOTHÈSES à remplacer par des mesures.
    Le tube de Pitot et l'antenne sont représentés par des boîtiers fins ; l'hélice est un disque (render_x8)."""
    L = x1c_layout(g)
    A, bat, xcg = L['agents'], L['battery'], L['x_cg']
    tl = math.tan(math.radians(g['sweep_le_deg']))
    a3, a5 = A['A3'], A['A5']
    E = {}
    for k, c in A.items():
        E[k] = dict(c=c, size=BOARD, col='#2f6f3e' if k in ('A1', "A1'") else ('#8a5cc2' if k == 'A7' else '#3d5a80'), cat='agent', m=0.008)
    S = lambda name, c, size, col, cat, m: E.__setitem__(name, dict(c=c, size=size, col=col, cat=cat, m=m))
    S('IMU A1', (A['A1'][0], A['A1'][1], 0.009), (0.02, 0.02, 0.005), '#1b9e77', 'sensor', 0.003)
    S("IMU A1'", (A["A1'"][0], A["A1'"][1], 0.009), (0.02, 0.02, 0.005), '#1b9e77', 'sensor', 0.003)
    S('GNSS + magnetometer', (a3[0] - 0.05, 0.0, 0.045), (0.035, 0.035, 0.010), '#1b9e77', 'sensor', 0.025)
    S('diff. pressure + baro', (a3[0] + 0.04, 0.0, a3[2]), (0.02, 0.015, 0.008), '#1b9e77', 'sensor', 0.006)
    S('Pitot tube', (-0.045, 0.0, 0.0), (0.09, 0.006, 0.006), '#1b9e77', 'sensor', 0.010)
    S('servo switch', (xcg + 0.035, 0.0, -0.022), (0.025, 0.02, 0.008), '#d35400', 'actuator', 0.005)
    S('servo L', (0.75 * tl + 0.24, -0.75, 0.0), (0.023, 0.012, 0.025), '#d35400', 'actuator', 0.020)
    S('servo R', (0.75 * tl + 0.24, 0.75, 0.0), (0.023, 0.012, 0.025), '#d35400', 'actuator', 0.020)
    S('ESC', (g['c_root'] - 0.04, 0.0, -0.02), (0.05, 0.025, 0.010), '#d35400', 'actuator', 0.060)  # dans la nacelle, devant le moteur
    # Moteur et hélice propulsifs déportés vers l'arrière (correction V0 du 25/12/2026) : le bord de fuite
    # atteint x = 0,5387 m dans le disque (y = +-R = 0,127 m) ; le plan d'hélice (0,580 m, pales +-6 mm)
    # laisse donc > 35 mm de dégagement. Arbre moteur et cône porte-moteur sont modélisés dans le CAD V0.
    S('motor', (g['c_root'] + 0.045, 0.0, 0.0), (0.035, 0.035, 0.035), '#555555', 'actuator', 0.150)
    S('propeller', (g['c_root'] + 0.080, 0.0, 0.0), (0.006, 0.254, 0.02), '#555555', 'actuator', 0.020)
    S('battery 4S', bat, BATTERY, '#b8860b', 'power', 0.520)
    S('power module', (bat[0] + 0.09, 0.0, -0.02), (0.03, 0.02, 0.010), '#b8860b', 'power', 0.020)
    S('telemetry radio', (a5[0] - 0.055, a5[1], a5[2]), (0.04, 0.02, 0.010), '#7f8c8d', 'comms', 0.025)
    S('antenna', (a5[0] - 0.055, a5[1], a5[2] - 0.05), (0.004, 0.004, 0.06), '#7f8c8d', 'comms', 0.010)  # sous le ventre
    return E


def wing_mesh_coarse(g=GEOM):
    """Maillage allégé (profil à 8 points, 3 sections) pour les glyphes de trajectoire."""
    ax_, az_ = _airfoil(n=6, t=g['t_c'])
    secs = wing_sections(g, 3)
    rings = [np.stack([xle + ax_ * c, np.full_like(ax_, y), az_ * c], 1) for y, xle, c in secs]
    tris = []
    for side in (1, -1):
        R = [r * np.array([1, side, 1]) for r in rings]
        for a, b in zip(R[:-1], R[1:]):
            for i in range(len(a) - 1):
                tris += [(a[i], b[i], b[i + 1]), (a[i], b[i + 1], a[i + 1])]
    return np.array(tris)


def style_3d(ax, lim, elev=22, azim=-60):
    """Axe 3D sans cadre, centré, échelle égale (demi-étendue lim)."""
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(-lim * 0.6, lim * 0.6)
    ax.set_box_aspect((1, 1, 0.6))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--version', type=int, required=True)
    a = ap.parse_args()
    rd, fd = os.path.join(HERE, 'results', f'V{a.version}'), os.path.join(HERE, 'figures', f'V{a.version}')
    os.makedirs(rd, exist_ok=True)
    os.makedirs(fd, exist_ok=True)
    tris = wing_mesh()
    write_stl(os.path.join(rd, 'x8_model.stl'), tris)
    gs, lay = geometry_summary(), agent_layout()
    json.dump(dict(geometry=GEOM, summary=gs, layout={k: v for k, v in lay.items()}), open(os.path.join(rd, 'design3d.json'), 'w'), indent=1)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    import figstyle  # noqa: F401  style commun
    fig = plt.figure(figsize=(6.8, 3.4))
    ax = fig.add_subplot(1, 2, 1, projection='3d')
    ax.add_collection3d(Poly3DCollection(tris[:, :, [1, 0, 2]] * np.array([1, -1, 1]), facecolor='#d8e6f5', edgecolor='#7d9cc0', lw=0.15, alpha=0.9))
    for k, (x, y, z) in lay['agents'].items():
        ax.scatter([y], [-x], [z + 0.03], color='#eb6834' if k.startswith('A1') else '#2a78d6', s=14, depthshade=False)
        ax.text(y, -x, z + 0.07, k, fontsize=6)
    pts = np.array([lay['agents'][k] for k in lay['order']])
    ax.plot(pts[:, 1], -pts[:, 0], pts[:, 2] + 0.03, color='#1a1a19', lw=1.2)
    ax.set_xlim(-1.1, 1.1)
    ax.set_ylim(-1.3, 0.2)
    ax.set_zlim(-0.4, 0.4)
    ax.set_box_aspect((2.2, 1.5, 0.8))
    ax.view_init(28, -60)
    ax.set_axis_off()
    ax.set_title('Flying wing (X8-like) with SMART-FW agents', fontsize=8)
    ax2 = fig.add_subplot(1, 2, 2)
    o = outline()
    ax2.fill(o[:, 1], -o[:, 0], color='#d8e6f5', ec='#7d9cc0')
    for side in (1, -1):  # élevons
        secs = wing_sections(GEOM, 11)
        ys = [s for s in secs if s[0] >= GEOM['elevon_start'] * GEOM['span'] / 2]
        poly = [(side * y, -(xle + c * (1 - GEOM['elevon_chord']))) for y, xle, c in ys] + \
               [(side * y, -(xle + c)) for y, xle, c in ys[::-1]]
        ax2.fill(*zip(*poly), color='#a3c4e6', ec='#4a78a8', lw=0.6)
    for k, (x, y, z) in lay['agents'].items():
        ax2.scatter(y, -x, color='#eb6834' if k.startswith('A1') else '#2a78d6', s=16, zorder=3)
        ax2.annotate(k, (y, -x), xytext=(3, 3), textcoords='offset points', fontsize=6)
    ax2.plot(pts[:, 1], -pts[:, 0], color='#1a1a19', lw=1.0, label=f"CAN FD bus ({lay['bus_length_m']:.2f} m)")
    ax2.axhline(-gs['x_ac'], color='#52514c', lw=0.6, ls=':')
    ax2.annotate('aerodynamic centre', (0.55, -gs['x_ac']), fontsize=6, color='#52514c', va='bottom')
    ax2.scatter(0, -lay['x_cg'], marker='P', color='#1a1a19', s=30, zorder=4, label='assumed centre of gravity')
    ax2.set_aspect('equal')
    ax2.set_xlabel('y (m)')
    ax2.set_ylabel('x, aft (m)')
    ax2.legend(frameon=False, fontsize=6, loc='lower center')
    ax2.set_title('Plan view: elevons, agents and bus', fontsize=8)
    fig.tight_layout()
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(fd, f'fig_design3d.{ext}'), dpi=300)
    plt.close(fig)
    print(json.dumps(dict(summary=gs, bus_length_m=lay['bus_length_m'], servo_cable_m=lay['servo_cable_m'], n_tris=len(tris)), indent=1))


_style_3d_x8 = style_3d
if os.environ.get('AIRCRAFT', 'x8').lower() == 't28':  # Carbon Z T-28 (X1-c V12) : même interface, géométrie du T-28
    from model3d_t28 import (GEOM, _airfoil, wing_sections, geometry_summary, wing_mesh, wing_mesh_coarse, write_stl,  # noqa: F401,E402
                             rot, outline, draw_aircraft, _body_to_plot, render_x8, box_faces, render_box, planform_centroid,
                             BOARD, BATTERY, x1c_layout, x1c_elements)


if __name__ == '__main__':
    main()
