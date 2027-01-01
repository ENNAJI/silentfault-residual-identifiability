"""Figure 3 of B3-AST: verification ladder of the twin (MIL, SIL, PIL done in this paper; HIL specified; integrated drone,
wind tunnel and flight planned). Output: figures_pil/fig_verification_ladder.pdf (+ .png). Usage: python3 figure_echelle.py
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 7})
DONE, SPEC, PLAN, INK = '#2a78d6', '#eb6834', '#9aa5b1', '#222222'
ETAPES = [
    ('MIL', 'model-in-\nthe-loop', 'Python twin\n(double),\n6-DOF X8 plant;\nT1–T2, I1–I2,\nD1–D6', '7 400 flights\nSect. 3.1–3.3', 'done'),
    ('SIL', 'software-in-\nthe-loop', 'C port\n(float32)\non a PC;\n44 recorded\nflights', '44/44: same\nalarm, same\nstep', 'done'),
    ('PIL', 'processor-in-\nthe-loop', 'C port on\n3 Cortex-M\n(FIT IoT-LAB);\n44 recorded\nflights', '110/110: same\nalarm; 116 µs\non M4F', 'done'),
    ('HIL', 'hardware-in-\nthe-loop', 'STM32H523\nagents, CAN-FD\nbus, real-time\nindependent\nplant', 'HIL-0 to HIL-6;\ncompanion\npaper', 'spec'),
    ('Drone', 'integrated\naircraft', 'avionics in\nthe airframe,\nground tests', 'planned', 'plan'),
    ('Tunnel', 'wind\ntunnel', 'aerodynamic\nmodel checks', 'planned', 'plan'),
    ('Flight', 'flight\ntests', 'real fault\nflights, model\nerror (follow-\nup studies)', 'planned', 'plan'),
]
fig, ax = plt.subplots(figsize=(7.2, 3.2))
ax.set_xlim(-0.3, 7 * 1.0 + 0.1)
ax.set_ylim(-0.05, 3.3)
ax.axis('off')
for i, (nom, long_, quoi, res, etat) in enumerate(ETAPES):
    x = 0.08 + i * 1.0
    col = {'done': DONE, 'spec': SPEC, 'plan': PLAN}[etat]
    fc = col if etat == 'done' else 'white'
    hatch = None if etat != 'plan' else '////'
    ax.add_patch(FancyBboxPatch((x, 2.15), 0.86, 0.75, boxstyle='round,pad=0.02', fc=fc, ec=col, lw=1.4, hatch=hatch))
    bb = None if etat == 'done' else dict(fc='white', ec='none', pad=0.6)
    ax.text(x + 0.43, 2.70, nom, ha='center', va='center', fontsize=8.5, fontweight='bold', color='white' if etat == 'done' else col, bbox=bb)
    ax.text(x + 0.43, 2.38, long_, ha='center', va='center', fontsize=5.3, color='white' if etat == 'done' else INK, bbox=bb)
    ax.text(x + 0.43, 1.45, quoi, ha='center', va='center', fontsize=5.3, color=INK)
    ax.text(x + 0.43, 0.38, res, ha='center', va='center', fontsize=5.4, color=col if etat != 'plan' else '#666666',
            fontweight='bold' if etat == 'done' else 'normal')
    if i < len(ETAPES) - 1:
        ax.add_patch(FancyArrowPatch((x + 0.87, 2.52), (x + 1.0, 2.52), arrowstyle='-|>', mutation_scale=8, color='#555555'))
ax.text(0.08, 3.15, 'this paper', color=DONE, fontsize=7, fontweight='bold')
ax.plot([0.08, 3.0], [3.05, 3.05], color=DONE, lw=1.2)
ax.text(3.1, 3.15, 'specified here', color=SPEC, fontsize=6.5, fontweight='bold')
ax.plot([3.1, 4.0], [3.05, 3.05], color=SPEC, lw=1.2)
ax.text(4.1, 3.15, 'planned (follow-up publications)', color='#666666', fontsize=7)
ax.plot([4.1, 7.0], [3.05, 3.05], color=PLAN, lw=1.2)
ax.text(-0.2, 1.45, 'what is real', rotation=90, va='center', ha='center', fontsize=5.5, color='#666666')
ax.text(-0.2, 0.38, 'result', rotation=90, va='center', ha='center', fontsize=5.5, color='#666666')
os.makedirs(os.path.join(ICI, '..'), exist_ok=True)
fig.savefig(os.path.join(ICI, '..', 'fig_verification_ladder.pdf'), bbox_inches='tight')
fig.savefig(os.path.join(ICI, '..', 'fig_verification_ladder.png'), dpi=300, bbox_inches='tight')
print('ok')
