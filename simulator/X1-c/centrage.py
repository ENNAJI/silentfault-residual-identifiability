"""Centrage et équilibrage du drone (configuration X1-c) : masses, positions, centre de gravité, marge statique.

Repère avion : x vers l'arrière depuis l'apex, y vers la droite, z vers le haut (m). Masses en kg.
Les masses des composants sont des HYPOTHÈSES (valeurs typiques de composants de cette classe), à remplacer par des
pesées ; la masse totale est celle du modèle aérodynamique (3,364 kg, Gryte et al. 2018). Le point neutre d'une aile
volante est pris au foyer de l'aile ; la marge statique implicite du modèle vaut -Cmα/CLα.
Usage : python3 centrage.py   (écrit results/centrage.json et figures/desc_centrage.*)
"""
import chemins  # noqa: F401  noyau du simulateur : <racine>/simulation/
import json
import os

import numpy as np

import aircraft
import model3d

x8 = aircraft.module()  # cellule active (x8 par défaut ; t28 pour X1-c V12)

HERE = os.path.dirname(os.path.abspath(__file__))
G = model3d.GEOM
GS = model3d.geometry_summary()
LAY = model3d.x1c_layout()
A = LAY['agents']

MAC = GS['mac']
X_NP = GS.get('x_np', GS['x_ac'])                     # point neutre (aile volante : foyer de l'aile ; T-28 : avec l'empennage)
SM_MODEL = -x8.P['Cma'] / x8.P['CLa']                 # marge statique implicite du modèle (en corde de référence c)
X_CG_MODEL = X_NP - SM_MODEL * x8.P['c']              # centre de gravité implicite du modèle aérodynamique
SM_MIN, SM_MAX = 0.05, 0.15                           # plage de marge statique visée (fraction de la CAM)
X_CG_FWD, X_CG_AFT = X_NP - SM_MAX * MAC, X_NP - SM_MIN * MAC
M_TOTAL = x8.P['m']


def items(battery_x=None, payload_x=None):
    """Liste (nom, masse, position, catégorie) depuis model3d.x1c_elements() ; battery_x et payload_x déplacent les masses
    réglables (batterie et charge utile)."""
    E = model3d.x1c_elements()
    L = []
    for n, e in E.items():
        c = list(e['c'])
        if n == 'battery 4S' and battery_x is not None:
            c[0] = battery_x
        L.append((n.replace("'", '′'), e['m'], tuple(c), e['cat']))
    W = LAY.get('wiring')  # positions des câblages : propres à la cellule si le modèle 3D les fournit
    if W is None:
        L += [('CAN FD cable (1.0 m)', 0.010, (0.30, 0.0, 0.0), 'wiring'), ('servo cables (2.9 m)', 0.023, (0.48, 0.0, 0.0), 'wiring'),
              ('power cables (0.5 m)', 0.020, (0.30, 0.0, -0.015), 'wiring'), ('5 V harness (1.6 m)', 0.008, (0.33, 0.0, -0.01), 'wiring')]
    else:
        mw = {'CAN FD cable (1.0 m)': 0.010, 'servo cables (3.6 m)': 0.029, 'power cables (0.5 m)': 0.020, '5 V harness (1.6 m)': 0.008}
        L += [(n, mw[n], c, 'wiring') for n, c in W.items()]
    # structure : mousse et longerons répartis sur la surface -> centre de gravité au centre géométrique de la forme en plan [H]
    L.append(('airframe structure', 1.200 if 'structure_x' not in LAY else 1.600, (LAY.get('structure_x', LAY['x_geo']), 0.0, 0.0), 'structure'))
    m_fixed = sum(m for _, m, _, _ in L)
    # charge utile (caméra, lest) : masse restante jusqu'à la masse du modèle, position réglable [H]
    px = payload_x if payload_x is not None else 0.20
    L.append(('payload / ballast', M_TOTAL - m_fixed, (px, 0.0, -0.01), 'payload'))
    return L


def cg(L):
    m = np.array([x[1] for x in L])
    p = np.array([x[2] for x in L])
    return float(m.sum()), p.T @ m / m.sum()


def sm(xcg):
    return (X_NP - xcg) / MAC


def main():
    base = items()
    M, c0 = cg(base)
    # position de la charge utile qui place le CG au point du modèle, la batterie restant à sa place
    def solve(var, target):
        lo, hi = (-0.05, 0.6) if 'structure_x' not in LAY else (-0.45, 0.8)
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            x = cg(items(**{var: mid}))[1][0]
            lo, hi = (mid, hi) if x < target else (lo, mid)
        return 0.5 * (lo + hi)
    pay_model = solve('payload_x', X_CG_MODEL)
    pay_fwd, pay_aft = solve('payload_x', X_CG_FWD), solve('payload_x', X_CG_AFT)
    bat_model = solve('battery_x', X_CG_MODEL)
    bat_fwd, bat_aft = solve('battery_x', X_CG_FWD), solve('battery_x', X_CG_AFT)
    final = items(payload_x=pay_model)
    Mf, cf = cg(final)
    # sensibilité : décalage du CG pour 10 mm de déplacement de chaque masse
    sens = {n: 1000 * m * 0.01 / M for n, m, _, _ in final if m >= 0.02}
    # moment latéral : correction de y par la charge utile
    lat = {n: m * p[1] for n, m, p, _ in final}
    res = dict(
        assumptions='component masses are typical values, to be weighed; structure CG at the planform centroid; payload mass = model mass minus all components',
        M_total=M, x_np=X_NP, mac=MAC, sm_model=SM_MODEL, x_cg_model=X_CG_MODEL, x_cg_fwd_limit=X_CG_FWD, x_cg_aft_limit=X_CG_AFT,
        cg_initial=dict(x=c0[0], y=c0[1], z=c0[2], sm=sm(c0[0])),
        cg_final=dict(x=cf[0], y=cf[1], z=cf[2], sm=sm(cf[0])),
        payload=dict(mass=final[-1][1], x_for_model_cg=pay_model, x_range=[pay_fwd, pay_aft]),
        battery_only=dict(x_for_model_cg=bat_model, x_range=[bat_fwd, bat_aft]),
        cg_shift_mm_per_10mm=sens, lateral_moment_kgm=sum(lat.values()),
        items=[dict(name=n, mass=m, x=p[0], y=p[1], z=p[2], cat=c) for n, m, p, c in final])
    json.dump(res, open(os.path.join(chemins.RES, 'centrage.json'), 'w'), indent=1, ensure_ascii=False, default=float)
    print(json.dumps({k: v for k, v in res.items() if k not in ('items', 'cg_shift_mm_per_10mm')}, indent=1, default=float, ensure_ascii=False))
    figure(res, base, final)


def figure(res, base, final):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import figstyle  # noqa: F401
    from matplotlib.patches import Rectangle
    colc = {'agent': '#3d5a80', 'sensor': '#1b9e77', 'actuator': '#d35400', 'power': '#b8860b', 'comms': '#7f8c8d', 'wiring': '#999999',
            'structure': '#c9d6e6', 'payload': '#8a5cc2'}
    fig, axs = plt.subplots(1, 2, figsize=(6.8, 3.4), gridspec_kw=dict(width_ratios=[1.25, 1]))
    ax = axs[0]
    o = model3d.outline()
    ax.fill(o[:, 1], o[:, 0], color='#eef2f6', ec='#52514c', lw=0.8)
    for it in res['items']:
        if it['cat'] == 'structure':
            continue
        s_ = 15 + 900 * it['mass']
        ax.scatter(it['y'], it['x'], s=s_, color=colc[it['cat']], alpha=0.3 if it['cat'] == 'payload' else 0.8, edgecolor='#1a1a19', lw=0.4,
                   zorder=2 if it['cat'] == 'payload' else 3)
    ax.axhspan(res['x_cg_fwd_limit'], res['x_cg_aft_limit'], color='#1baf7a', alpha=0.18, zorder=1)
    ax.axhline(res['x_np'], color='#b3261e', lw=0.9, ls='--')
    ax.text(1.0, res['x_np'] + 0.014, 'neutral point', fontsize=6, color='#b3261e', ha='right', va='top')
    ax.text(-0.02, res['payload']['x_for_model_cg'] - 0.07, 'payload', fontsize=6, color='#8a5cc2', ha='center')
    ax.text(0.08, res['items'][[i['name'] for i in res['items']].index('battery 4S')]['x'], 'battery', fontsize=6, color='#8a6508', va='center')
    ax.text(1.0, res['x_cg_fwd_limit'] - 0.008, 'stable CG range, SM 5 to 15 %', fontsize=6, color='#147a55', ha='right', va='bottom')
    ax.scatter(res['cg_initial']['y'], res['cg_initial']['x'], marker='X', s=70, color='#b3261e', zorder=5)
    ax.annotate('CG, payload at 0.20 m', (res['cg_initial']['y'], res['cg_initial']['x']), (-1.0, res['cg_initial']['x'] + 0.17),
                fontsize=6, color='#b3261e', arrowprops=dict(arrowstyle='-', color='#b3261e', lw=0.5))
    ax.scatter(res['cg_final']['y'], res['cg_final']['x'], marker='P', s=80, color='#147a55', zorder=5)
    ax.annotate('balanced CG (model)', (res['cg_final']['y'], res['cg_final']['x']), (0.3, res['cg_final']['x'] - 0.2),
                fontsize=6, color='#147a55', arrowprops=dict(arrowstyle='-', color='#147a55', lw=0.5))
    ax.set_xlim(-1.1, 1.1)
    ax.set_ylim(0.9, -0.12)
    ax.set_xlabel('span position (m)')
    ax.set_ylabel('aft of apex (m)')
    ax.set_title('masses (marker area proportional to mass), CG, neutral point', fontsize=7)
    for i_, (c, t) in enumerate((('agent', 'agents'), ('sensor', 'sensors'), ('actuator', 'actuators, motor'), ('power', 'battery, power'),
                                 ('payload', 'payload / ballast'), ('wiring', 'wiring'))):
        ax.scatter([], [], s=25, color=colc[c], label=t)
    ax.legend(frameon=False, fontsize=5.5, loc='lower left', ncol=2)
    # (b) marge statique en fonction de la position de la charge utile et de la batterie
    b = axs[1]
    xs = np.linspace(0.0, 0.45, 50)
    for var, lab, cc in (('payload_x', 'payload position', '#8a5cc2'), ('battery_x', 'battery position', '#b8860b')):
        smv = [100 * sm(cg(items(**{var: x}))[1][0]) for x in xs]
        b.plot(xs, smv, color=cc, lw=1.4, label=lab)
    b.axhspan(5, 15, color='#1baf7a', alpha=0.18)
    b.axhline(100 * res['sm_model'], color='#52514c', ls=':', lw=0.9)
    b.text(0.44, 100 * res['sm_model'] + 0.8, 'model', fontsize=6, ha='right', color='#52514c')
    b.axhline(0, color='#b3261e', lw=0.8)
    b.text(0.44, -2.5, 'unstable below 0', fontsize=6, ha='right', color='#b3261e')
    b.set_xlabel('position of the moved mass, aft of apex (m)')
    b.set_ylabel('static margin (% of MAC)')
    b.legend(frameon=False, fontsize=6)
    b.set_title('static margin vs position (others fixed)', fontsize=7)
    fig.tight_layout()
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(chemins.FIG, f'desc_centrage.{ext}'), dpi=300)


def figure_centres():
    """Vecteur et ses centres : foyer (point neutre), centre géométrique, centre de gravité, centre de pression (aile seule
    et total à l'équilibre), ligne de poussée de l'hélice, centres aérodynamiques des demi-ailes gauche et droite ; forces
    en palier à 18 m/s ; position du centre de pression en fonction de la vitesse."""
    import math
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import figstyle  # noqa: F401
    res = json.load(open(os.path.join(chemins.RES, 'centrage.json')))
    pp = x8.P
    xcg, zcg = res['cg_final']['x'], res['cg_final']['z']
    xnp, xg = X_NP, LAY['x_geo']
    W = pp['m'] * pp['g']

    def trim_at(V):
        q = 0.5 * pp['rho'] * V ** 2
        CL = W / (q * pp['S'])
        # équilibre en palier : portance = poids et moment de tangage nul (incidence et braquage des élevons)
        M = np.array([[pp['CLa'], pp['CLde']], [pp['Cma'], pp['Cmde']]])
        al, de = np.linalg.solve(M, [CL - pp['CL0'], -pp['Cm0']])
        if 'CD0' in pp:
            CD = pp['CD0'] + pp['CDa1'] * al + pp['CDa2'] * al ** 2 + pp['CDde'] * de ** 2
        else:  # T-28 : polaire parabolique du modèle
            CD = pp['CDp'] + (pp['CL0'] + pp['CLa'] * al) ** 2 / (math.pi * pp['e'] * G['span'] ** 2 / pp['S'])
        CLw = pp['CL0'] + pp['CLa'] * al                    # aile seule (élevons au neutre) à la même incidence
        cm = pp['Cm0'] + pp['Cma'] * al
        return dict(CL=CL, al=float(al), D=q * pp['S'] * CD, xcp=xcg - cm * pp['c'] / CLw, de=float(de))
    T18 = trim_at(pp['V_trim'])   # 18 m/s pour le X8
    ymac, xlem, mac = GS['y_mac'], GS['x_le_mac'], MAC
    xprop = G['prop_x'] if 'prop_x' in G else G['c_root'] + 0.03   # T-28 : hélice tractive au nez
    cols = dict(cg='#eb6834', np='#b3261e', geo='#7f3c8d', cp='#1baf7a', ac='#2a78d6', thr='#52514c')
    fig = plt.figure(figsize=(6.8, 6.2))
    fig._no_letters = True
    fig._keep_layout = True
    Q = lambda x, y, z: model3d._body_to_plot(np.array([[x, y, z]]), 0, 0, 0, (0, 0, 0), 1)[0]
    # (a) 3D : avion translucide, centres et forces
    ax = fig.add_axes([-0.04, 0.47, 0.6, 0.56], projection='3d')
    ax.computed_zorder = False
    model3d.render_x8(ax, color='#c9d6e6', alpha=0.35)
    k = 0.3 / W                                                      # échelle des forces : 33 N -> 0,30 m
    pts = [('CG', (xcg, 0, zcg), cols['cg'], 'P'), ('NP', (xnp, 0, 0), cols['np'], 'o'), ('GC', (xg, 0, 0), cols['geo'], 'X'),
           ('AC-L', (xlem + 0.25 * mac, -ymac, 0), cols['ac'], '^'), ('AC-R', (xlem + 0.25 * mac, ymac, 0), cols['ac'], '^')]
    for lab, c, cc, mk in pts:
        ax.scatter(*Q(*c), s=36, color=cc, marker=mk, depthshade=False, zorder=10)
        if lab.startswith('AC'):
            q_ = Q(*c)
            ax.text(q_[0], q_[1], q_[2] + 0.07, {'AC-L': 'left half-wing AC', 'AC-R': 'right half-wing AC'}[lab], fontsize=5.8, color=cc, ha='center', zorder=11)
    def arrow3(c, d, col, lw=1.6):
        a, b = Q(*c), Q(c[0] + d[0], c[1] + d[1], c[2] + d[2])
        ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], color=col, lw=lw, zorder=9)
        ax.scatter(*b, s=10, color=col, marker='o', depthshade=False, zorder=9)
    arrow3((xcg, 0, zcg), (0, 0, k * W), cols['cp'])                 # portance totale (passe par le CG à l'équilibre)
    arrow3((xcg, 0, zcg), (0, 0, -k * W), '#1a1a19')                 # poids
    for sd in (-1, 1):
        arrow3((xlem + 0.25 * mac, sd * ymac, 0), (0, 0, k * W / 2), cols['ac'], 1.0)  # portance de chaque demi-aile
    arrow3((xprop, 0, 0), (-k * T18['D'] * 8, 0, 0), cols['thr'])    # poussée (×8 pour la lisibilité)
    arrow3((xcg + 0.03, 0, zcg), (k * T18['D'] * 8, 0, 0), '#999999')  # traînée (×8)
    model3d.style_3d(ax, 0.8, elev=28, azim=-120)
    fig.text(0.02, 0.965, f"(a) centres and forces in level flight at {pp['V_trim']:.0f} m/s", fontsize=7)
    # (b) vue en plan
    b = fig.add_axes([0.56, 0.62, 0.42, 0.33])
    o = model3d.outline()
    b.fill(o[:, 1], o[:, 0], color='#e6edf4', ec='#52514c', lw=0.8)
    for sd in (-1, 1):
        b.plot([sd * ymac, sd * ymac], [xlem, xlem + mac], color=cols['ac'], lw=1.0)
        b.scatter([sd * ymac], [xlem + 0.25 * mac], marker='^', s=30, color=cols['ac'], zorder=4)
    b.text(-ymac, xlem - 0.03, 'MAC', fontsize=5.8, color=cols['ac'], ha='center')
    b.text(ymac, xlem - 0.03, 'MAC', fontsize=5.8, color=cols['ac'], ha='center')
    b.plot([-ymac, ymac], [xlem + 0.25 * mac] * 2, color=cols['ac'], lw=0.6, ls=':')
    for lab, x_, cc, mk in (('centre of gravity', xcg, cols['cg'], 'P'), ('neutral point (aerodynamic centre)', xnp, cols['np'], 'o'),
                            ('geometric centre', xg, cols['geo'], 'X'), ('centre of pressure, wing alone', T18['xcp'], cols['cp'], 'D')):
        b.scatter([0], [x_], marker=mk, s=34, color=cc, zorder=5)
    b.plot([-0.15, 0.15], [xprop, xprop], color=cols['thr'], lw=2.0)
    b.annotate('', (0.0, xprop - 0.12), (0.0, xprop), arrowprops=dict(arrowstyle='->', color=cols['thr'], lw=1.2))
    from matplotlib.lines import Line2D
    hs = [Line2D([], [], color=cols['cg'], marker='P', ls='', label='centre of gravity'),
          Line2D([], [], color=cols['np'], marker='o', ls='', label='neutral point (aerodynamic centre, foyer)'),
          Line2D([], [], color=cols['geo'], marker='X', ls='', label='geometric centre of the planform'),
          Line2D([], [], color=cols['cp'], marker='D', ls='', label='centre of pressure, wing alone'),
          Line2D([], [], color=cols['ac'], marker='^', ls='', label='half-wing aerodynamic centres (MAC/4)'),
          Line2D([], [], color=cols['thr'], lw=2, label='propeller, thrust line')]
    b.legend(handles=hs, frameon=False, fontsize=5.2, loc='upper center', bbox_to_anchor=(0.45, -0.25), ncol=1)
    b.set_xlim(-1.1, 1.1)
    b.set_ylim(0.9, -0.08)
    b.set_aspect('equal')
    b.set_xlabel('span position (m)', fontsize=6)
    b.set_ylabel('aft of apex (m)', fontsize=6)
    b.tick_params(labelsize=5.5)
    b.set_title('(b) plan view: centres and half-wing aerodynamic centres', fontsize=7)
    # (c) vue de côté : bras de levier et marge statique
    c = fig.add_axes([0.07, 0.08, 0.5, 0.36])
    xa, za = model3d._airfoil(t=G['t_c'])
    c.fill(xa * G['c_root'], za * G['c_root'], color='#e6edf4', ec='#52514c', lw=0.8)
    s_ = 0.004  # m/N pour les forces verticales
    c.annotate('', (T18['xcp'], s_ * W * 0.6), (T18['xcp'], 0), arrowprops=dict(arrowstyle='->', color=cols['cp'], lw=1.0, ls='--'))
    c.annotate('', (xcg, s_ * W), (xcg, zcg), arrowprops=dict(arrowstyle='->', color=cols['cp'], lw=1.6))
    c.annotate('', (xcg, -s_ * W), (xcg, zcg), arrowprops=dict(arrowstyle='->', color='#1a1a19', lw=1.6))
    c.annotate('', (xprop - 0.12, 0), (xprop, 0), arrowprops=dict(arrowstyle='->', color=cols['thr'], lw=1.4))
    c.text(xcg + 0.01, s_ * W * 0.9, f'lift L = W = {W:.1f} N\n(total, at the CG in trim)', fontsize=5.8, color='#147a55')
    c.text(xcg + 0.01, -s_ * W * 0.95, f'weight W = {W:.1f} N', fontsize=5.8)
    c.text(T18['xcp'] - 0.01, s_ * W * 0.62, 'wing alone\n(elevons neutral)', fontsize=5.5, color=cols['cp'], ha='right')
    c.text(xprop - 0.12, 0.012, f'thrust = drag = {T18["D"]:.1f} N', fontsize=5.8, color=cols['thr'], ha='left')
    c.scatter([xnp], [0], color=cols['np'], s=26, zorder=5)
    c.scatter([xg], [0], color=cols['geo'], marker='X', s=26, zorder=5)
    c.annotate('', (xnp, -0.04), (xcg, -0.04), arrowprops=dict(arrowstyle='<->', color=cols['np'], lw=0.8))
    c.text(xnp + 0.01, -0.06, f'static margin {1000 * (xnp - xcg):.0f} mm = {100 * res["cg_final"]["sm"]:.1f} % MAC', fontsize=5.8,
           color=cols['np'], ha='left')
    c.set_xlim(-0.02, 0.6)
    c.set_ylim(-0.16, 0.16)
    c.set_aspect('equal')
    c.set_xlabel('aft of apex (m)', fontsize=6)
    c.tick_params(labelsize=5.5)
    c.set_title(f"(c) side view, level flight at {pp['V_trim']:.0f} m/s: α = {math.degrees(T18['al']):.2f}°, CL = {T18['CL']:.3f}, elevon trim {math.degrees(T18['de']):.2f}°", fontsize=6.6)
    # (d) centre de pression de l'aile seule en fonction de la vitesse
    d = fig.add_axes([0.66, 0.2, 0.27, 0.24])
    V = np.linspace(12.5, 26, 60)
    tt = [trim_at(v) for v in V]
    d.plot(V, [t_['xcp'] for t_ in tt], color=cols['cp'], lw=1.4, label='centre of pressure, wing alone')
    d.axhline(xcg, color=cols['cg'], lw=1.0, label='centre of gravity (total CP in trim)')
    d.axhline(xnp, color=cols['np'], lw=1.0, ls='--', label='neutral point')
    d.plot(V, [xcg] * len(V), color=cols['cg'], lw=1.0)
    d2 = d.twinx()
    d2.plot(V, [math.degrees(t_['de']) for t_ in tt], color='#52514c', lw=0.9, ls=':')
    d2.set_ylabel('elevon trim (°), dotted', fontsize=5.8)
    d2.tick_params(labelsize=5.5)
    d.set_xlabel('airspeed (m/s)', fontsize=6)
    d.set_ylabel('aft of apex (m)', fontsize=6)
    d.tick_params(labelsize=5.5)
    d.legend(frameon=False, fontsize=5.0, loc='upper center', bbox_to_anchor=(0.5, -0.22), ncol=1)
    d.set_title('(d) centre of pressure vs airspeed', fontsize=7)
    for ext in ('svg', 'pdf', 'png'):
        fig.savefig(os.path.join(chemins.FIG, f'desc_centres.{ext}'), dpi=300)
    plt.close(fig)
    return T18


if __name__ == '__main__':
    main()
    figure_centres()
