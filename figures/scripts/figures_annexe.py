"""Appendix figures of B3-AST redrawn from the X8 model of the B3 simulator (Campagnes-B1-B3/simulateur/model3d.py):
(1) three-dimensional model in three views with the planform dimensions, (2) location and nature of the three simulated
silent faults, (3) installation of the SMART-FW agents with the CAN-FD bus route (positions and masses are assumptions).
Outputs: figures_pil/fig_x8_rendu3d_b3.pdf, fig_x8_pannes_b3.pdf, fig_x8_agents_b3.pdf (+ .png).
Usage: python3 figures_annexe.py
"""
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.normpath(os.path.join(ICI, '..', '..', 'simulator'))
sys.path.insert(0, SIM)
import model3d as M  # noqa: E402

OUT = os.path.join(ICI, '..')
os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 7.5})
RED, ORANGE, BLUE, INK = '#b3261e', '#e07b00', '#2a78d6', '#222222'
G = M.GEOM
B2 = G['span'] / 2
TL = math.tan(math.radians(G['sweep_le_deg']))


def save(fig, nom):
    fig.savefig(os.path.join(OUT, nom + '.pdf'), bbox_inches='tight', pad_inches=0.03)
    fig.savefig(os.path.join(OUT, nom + '.png'), dpi=300, bbox_inches='tight', pad_inches=0.03)
    plt.close(fig)


def vue3d(ax, elev, azim, titre, elevons=(0.0, 0.0), faults=(), elevon_cols=None, zoom=1.35):
    ax.computed_zorder = False  # élevons et hélice dessinés après la voilure (pas de tri de profondeur)
    M.render_x8(ax, elevons=elevons, faults=faults, elevon_cols=elevon_cols, color='#b9c7d6')
    ax.set_xlim(-0.30, 0.90)
    ax.set_ylim(-B2 * 1.02, B2 * 1.02)
    ax.set_zlim(-0.30, 0.30)
    ax.set_box_aspect((1.2, 2 * B2 * 1.02, 0.6), zoom=zoom)
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(titre, fontsize=7.5, loc='left', pad=0)


def point_elevon(side, eta=0.75):
    y = eta * B2
    c = G['c_root'] + eta * (G['c_tip'] - G['c_root'])
    return np.array([y * TL + (1 - G['elevon_chord'] / 2) * c, side * y, 0.0])


def legende3d(ax, p, txt, d, col=INK):
    """Étiquette placée au point 3D p + d, reliée au point p par un trait."""
    q = p + np.asarray(d)
    ax.plot([p[0], q[0]], [p[1], q[1]], [p[2], q[2]], color=col, lw=0.6)
    ax.text(q[0], q[1], q[2], txt, fontsize=6.6, color=col, ha='center', va='bottom')


# ---------------------------------------------------------------------------- (1) modèle 3D en trois vues
fig = plt.figure(figsize=(7.2, 5.0))
a1 = fig.add_subplot(2, 2, 1, projection='3d')
vue3d(a1, 25, 225, '(a) front-left view', zoom=1.55)
a2 = fig.add_subplot(2, 2, 2, projection='3d')
vue3d(a2, 30, 35, '(b) rear view: elevons deflected for a roll command', elevons=(-12.0, 12.0), zoom=1.55)
a3 = fig.add_subplot(2, 1, 2)
o = np.asarray(M.outline())
a3.fill(o[:, 1], o[:, 0], color='#dde5ee', ec='#334455', lw=0.8)
for side in (-1, 1):
    q = []
    for eta in (G['elevon_start'], 1.0):
        y = eta * B2
        c = G['c_root'] + eta * (G['c_tip'] - G['c_root'])
        q += [(side * y, y * TL + (1 - G['elevon_chord']) * c), (side * y, y * TL + c)]
    a3.add_patch(Polygon([q[0], q[2], q[3], q[1]], closed=True, fc='#5b6f86', ec=INK, lw=0.5))
a3.annotate('', (-B2, -0.05), (B2, -0.05), arrowprops=dict(arrowstyle='<->', lw=0.6))
a3.text(-0.55, -0.065, f"span {G['span']:.2f} m", ha='center', va='bottom', fontsize=6.8)
a3.annotate('', (0.04, 0.0), (0.04, G['c_root']), arrowprops=dict(arrowstyle='<->', lw=0.6))
a3.text(0.055, G['c_root'] / 2, f"root chord {G['c_root']:.2f} m", va='center', fontsize=6.8)
a3.text(B2 - 0.02, B2 * TL + G['c_tip'] + 0.04, f"tip chord {G['c_tip']:.3f} m", ha='right', va='top', fontsize=6.8)
a3.text(0.66, 0.36, f"leading-edge sweep {G['sweep_le_deg']:.0f}°", fontsize=6.8, ha='center')
a3.text(-0.62, 0.96, f"elevons (dark): outer {100 * (1 - G['elevon_start']):.0f} % of the half-span,\n{100 * G['elevon_chord']:.0f} % of the local chord", fontsize=6.8, ha='center')
a3.set_aspect('equal')
a3.set_xlim(-B2 - 0.05, B2 + 0.05)
a3.set_ylim(1.08, -0.12)
a3.set_xlabel('y (m)')
a3.set_ylabel('x (m, aft of nose)')
a3.set_title('(c) planform and control surfaces', fontsize=7.5, loc='left')
fig.subplots_adjust(left=0.07, right=0.98, top=0.96, bottom=0.08, hspace=0.12, wspace=0.0)
save(fig, 'fig_x8_rendu3d_b3')

# ---------------------------------------------------------------------------- (2) pannes silencieuses simulées
fig = plt.figure(figsize=(7.2, 2.9))
cas = [('(a) motor failure (MOTOR)', dict(faults=('motor',)), 'thrust falls to zero;\nthe propulsion agent A4 stays alive'),
       ('(b) jammed elevon (ELEVON)', dict(elevons=(4.0, 12.0), elevon_cols=(RED, '#5b6f86')),
        'left elevon frozen at its position;\nthe right elevon still follows its command'),
       ('(c) loss of authority (EFFLOSS)', dict(elevons=(6.0, 12.0), elevon_cols=(ORANGE, '#5b6f86')),
        'left elevon moves but produces\nonly a fraction of its moment\n(remaining authority 0.1–0.9 in D2)')]
for i, (titre, kw, txt) in enumerate(cas):
    ax = fig.add_subplot(1, 3, i + 1, projection='3d')
    vue3d(ax, 30, 35, titre, zoom=1.45, **kw)
    ax.text2D(0.5, -0.02, txt, transform=ax.transAxes, ha='center', va='top', fontsize=6.6,
              color=RED if i < 2 else ORANGE)
fig.subplots_adjust(left=0.0, right=1.0, top=0.93, bottom=0.18, wspace=0.0)
save(fig, 'fig_x8_pannes_b3')

# ---------------------------------------------------------------------------- (3) agents et bus CAN-FD
E = M.x1c_elements()
lay = M.x1c_layout()
fig, ax = plt.subplots(1, 2, figsize=(7.2, 3.4), gridspec_kw=dict(width_ratios=[1.7, 1]))
a = ax[0]
a.fill(o[:, 1], o[:, 0], color='#e6ecf3', ec='#334455', lw=0.7)
cats = {}
for k, e in E.items():
    (x, y, z), (L, l, h) = e['c'], e['size']
    a.add_patch(Rectangle((y - l / 2, x - L / 2), l, L, fc=e['col'], ec='k', lw=0.3, alpha=0.9, zorder=3))
    cats[e['cat']] = cats.get(e['cat'], 0) + e['m']
bus = np.array([lay['agents'][k] for k in lay['order']])
a.plot(bus[:, 1], bus[:, 0], color=BLUE, lw=1.2, zorder=2, label='CAN-FD bus (daisy chain)')
a.plot(bus[[0, -1], 1], bus[[0, -1], 0], 's', color=BLUE, ms=3, zorder=4, label='120 Ω terminations')
ag = sorted([(k, e['c']) for k, e in E.items() if e['cat'] == 'agent'], key=lambda t: t[1][0])
gauche = [t for t in ag if t[1][1] < 0.02]
droite = [t for t in ag if t[1][1] >= 0.02]
for groupe, xlab, ha in ((gauche, -0.30, 'right'), (droite, 0.30, 'left')):
    ys = np.linspace(0.08, 0.58, len(groupe)) if len(groupe) > 1 else [groupe[0][1][0]] if groupe else []
    for (k, (x, y, z)), yl in zip(groupe, ys):
        nom = k + (' (twin)' if k == 'A7' else '')
        a.annotate(nom, (y, x), (xlab, yl), ha=ha, va='center', fontsize=7, color=RED if k == 'A7' else INK,
                   arrowprops=dict(arrowstyle='-', lw=0.5, color='#555555'), zorder=4)
a.axhline(lay['x_cg'], color=RED, lw=0.6, ls='--', zorder=2)
a.text(0.43, lay['x_cg'] - 0.01, 'CG', color=RED, fontsize=7, va='bottom', ha='right')
a.set_xlim(-0.45, 0.45)
a.set_ylim(0.72, -0.08)
a.set_aspect('equal')
a.set_xlabel('y (m)')
a.set_ylabel('x (m, aft of nose)')
a.set_title('(a) agents, sensors and actuators in the central bay', fontsize=7.5, loc='left')
a.legend(loc='lower center', fontsize=6.2, frameon=False, ncol=2, bbox_to_anchor=(0.5, -0.02))
nom_cat = {'agent': 'agents', 'sensor': 'sensors', 'actuator': 'actuators', 'power': 'power', 'comms': 'comms'}
ks = list(cats)
ax[1].barh([nom_cat.get(k, k) for k in ks], [cats[k] * 1000 for k in ks],
           color=['#3d5a80', '#1b9e77', '#d35400', '#b8860b', '#7f8c8d'][:len(ks)])
for i, k in enumerate(ks):
    ax[1].text(cats[k] * 1000 + 8, i, f'{cats[k] * 1000:.0f} g', va='center', fontsize=6.5)
ax[1].set_xlim(0, max(cats.values()) * 1000 * 1.25)
ax[1].set_xlabel('installed mass (g; typical values, assumptions)')
ax[1].set_title('(b) installed mass by category', fontsize=7.5, loc='left')
ax[1].grid(axis='x', color='#dddddd', lw=0.5)
fig.tight_layout()
save(fig, 'fig_x8_agents_b3')
print('ok')
