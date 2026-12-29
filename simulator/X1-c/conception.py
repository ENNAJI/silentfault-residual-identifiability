"""Conception physique du drone (configuration X1-c) : longueurs de câbles et document de conception.

Sources : model3d.x1c_layout() et x1c_elements() (positions, formats, masses), x8.P (modèle aérodynamique),
results/centrage.json (produit par centrage.py, à lancer avant). Écrit results/conception_physique.json et
../conception-physique-drone.md. Les éléments marqués [H] sont des hypothèses à valider.
Usage : python3 centrage.py && python3 conception.py
"""
import chemins  # noqa: F401  noyau du simulateur : <racine>/simulation/
import json
import math
import os

import numpy as np

import aircraft
import model3d as m

x8 = aircraft.module()  # cellule active (x8 par défaut ; t28 pour X1-c V12)

HERE = os.path.dirname(os.path.abspath(__file__))


def cables(E, L):
    A = L['agents']
    P = {k: e['c'] for k, e in E.items()}

    def manh(a, b, slack=1.15, conn=0.03):
        return float(np.abs(np.array(P[a]) - np.array(P[b])).sum() * slack + conn)
    rows = []
    o = L['order']
    for a, b in zip(o[:-1], o[1:]):
        rows.append(('CAN FD (paire torsadée)', a, b, manh(a, b)))
    rows += [('Servo (PWM, 3 fils)', 'A1', 'servo switch', manh('A1', 'servo switch')),
             ('Servo (PWM, 3 fils)', "A1'", 'servo switch', manh("A1'", 'servo switch')),
             ('Servo (PWM, 3 fils)', 'servo switch', 'servo L', manh('servo switch', 'servo L')),
             ('Servo (PWM, 3 fils)', 'servo switch', 'servo R', manh('servo switch', 'servo R')),
             ('IMU (SPI)', 'A1', 'IMU A1', manh('A1', 'IMU A1')), ('IMU (SPI)', "A1'", "IMU A1'", manh("A1'", "IMU A1'")),
             ('GNSS + magnétomètre (UART + I²C)', 'A3', 'GNSS + magnetometer', manh('A3', 'GNSS + magnetometer')),
             ('Capteur de pression (I²C)', 'A3', 'diff. pressure + baro', manh('A3', 'diff. pressure + baro')),
             ('Tube silicone (pression)', 'diff. pressure + baro', 'Pitot tube', manh('diff. pressure + baro', 'Pitot tube')),
             ('ESC (signal PWM)', 'A4', 'ESC', manh('A4', 'ESC')), ('Moteur (3 phases)', 'ESC', 'motor', manh('ESC', 'motor', 1.1, 0.0)),
             ('Puissance batterie → module de puissance', 'battery 4S', 'power module', manh('battery 4S', 'power module', 1.1, 0.05)),
             ('Puissance module → ESC', 'power module', 'ESC', manh('power module', 'ESC', 1.1, 0.05)),
             ('Mesure tension/courant (A4)', 'A4', 'power module', manh('A4', 'power module')),
             ('Radio (UART)', 'A5', 'telemetry radio', manh('A5', 'telemetry radio')),
             ('Antenne (coaxial)', 'telemetry radio', 'antenna', manh('telemetry radio', 'antenna'))]
    for k in ('servo elevator', 'servo rudder'):  # T-28 : profondeur et direction
        if k in P:
            rows.append(('Servo (PWM, 3 fils)', 'servo switch', k, manh('servo switch', k)))
    for k in A:
        rows.append(('Alimentation 5 V (étoile depuis le module)', 'power module', k, manh('power module', k)))
    return rows


def main():
    L, E = m.x1c_layout(), m.x1c_elements()
    g, gs, pp = m.GEOM, m.geometry_summary(), x8.P
    rows = cables(E, L)
    tot = {}
    for t, a, b, l in rows:
        tot[t] = tot.get(t, 0.0) + l
    json.dump(dict(rows=rows, totals=tot, P={k: list(e['c']) for k, e in E.items()}, bus=L['bus_length_m']),
              open(os.path.join(chemins.RES, 'conception_physique.json'), 'w'), indent=1, ensure_ascii=False)
    if chemins.CELLULE != 'x8':  # la fiche de conception rédigée décrit le X8 ; pour le T-28, seules les longueurs sont produites
        print({k: round(v, 2) for k, v in tot.items()})
        return
    CG = json.load(open(os.path.join(chemins.RES, 'centrage.json')))
    b2 = g['span'] / 2
    q = 0.5 * 1.225 * 18.0 ** 2
    CL = pp['m'] * 9.81 / (q * pp['S'])
    al = (CL - pp['CL0']) / pp['CLa']
    D = q * pp['S'] * (pp['CD0'] + pp['CDa1'] * al + pp['CDa2'] * al ** 2)
    Pd = D * 18.0
    nm = lambda k: k.replace("'", '′')
    doc = f"""# Conception physique du drone SMART-FW (Skywalker X8, configuration X1-c)

*Document généré par `simulation/conception.py` (positions et masses : `model3d.x1c_elements()` ; centrage :
`simulation/centrage.py`). Les valeurs du modèle aérodynamique (Gryte et al. 2018) et de la géométrie paramétrique sont
exactes au sens du modèle ; les éléments marqués **[H]** sont des hypothèses à valider (positions, formats, masses,
références de composants).*

## 1. Cellule et caractéristiques géométriques

| Grandeur | Valeur | Source |
|---|---|---|
| Type | Aile volante sans dérive, deux élevons, hélice propulsive | X8 |
| Envergure | {g['span']:.2f} m | paramétrique |
| Surface alaire | {gs['S']:.2f} m² | modèle aéro |
| Cordes d'emplanture / de bout | {g['c_root']:.3f} m / {g['c_tip']:.3f} m | paramétrique |
| Effilement ; allongement | {gs['taper']:.2f} ; {gs['AR']:.2f} | calculé |
| Flèche du bord d'attaque | {g['sweep_le_deg']:.0f}° | paramétrique |
| Profil | symétrique, {100 * g['t_c']:.0f} % | paramétrique |
| Corde aérodynamique moyenne (CAM) | {gs['mac']:.3f} m, à {gs['y_mac']:.3f} m de l'axe | calculé |
| Foyer = point neutre (depuis l'apex) | {CG['x_np']:.3f} m | calculé |
| Centre de gravité retenu | {L['x_cg']:.3f} m (CG implicite du modèle, marge statique {100 * CG['sm_model']:.1f} % de c = {100 * (CG['x_np'] - L['x_cg']) / gs['mac']:.1f} % de la CAM) | §8 |
| Centre géométrique de la forme en plan | {L['x_geo']:.3f} m | calculé |
| Élevons | 25 % de la corde, 60 % extérieurs de chaque demi-envergure (≈ {(1 - g['elevon_start']) * b2:.2f} m), ±30° | paramétrique |
| Winglets ; hélice | {g['winglet_h']:.2f} m ; {g['prop_d']:.3f} m (10 pouces), propulsive | paramétrique |

**Masse et inerties (modèle) :** m = {pp['m']:.3f} kg ; Jx = {pp['Jx']:.3f}, Jy = {pp['Jy']:.4f}, Jz = {pp['Jz']:.4f}, Jxz = {pp['Jxz']:.4f} kg·m².
**Point de vol :** 18 m/s (incidence et assiette 1,77°, gaz 0,122) ; vitesse minimale 12 m/s ; décrochage 15° ;
traînée ≈ {D:.1f} N, puissance de traînée ≈ {Pd:.0f} W, soit ≈ {Pd / 0.6:.0f} W d'arbre avec un rendement d'hélice de 0,6 **[H]**.

## 2. Éléments embarqués (positions, formats, masses)

Repère avion : x vers l'arrière depuis l'apex, y vers la droite, z vers le haut. Cartes des agents : WeAct « Black Pill »
STM32H523CE (Cortex-M33 250 MHz, 512 Ko de flash, 272 Ko de RAM, deux FDCAN), format {m.BOARD[0] * 1e3:.0f} × {m.BOARD[1] * 1e3:.0f} × {m.BOARD[2] * 1e3:.0f} mm **[H]**.

| Élément | Catégorie | Masse (g) [H] | Position x, y, z (m) | Format (mm) |
|---|---|---|---|---|
"""
    for k, e in E.items():
        c, s_ = e['c'], e['size']
        doc += f"| {nm(k)} | {e['cat']} | {1000 * e['m']:.0f} | ({c[0]:.3f}, {c[1]:+.3f}, {c[2]:+.3f}) | {s_[0] * 1e3:.0f} × {s_[1] * 1e3:.0f} × {s_[2] * 1e3:.0f} |\n"
    roles = {'A1': ("boucles d'angle et de vitesse angulaire, estimation de secours", '400 Hz', 'critique', 'IMU propre ; PWM des élevons via le commutateur'),
             "A1'": ('redondance chaude de A1', '400 Hz', 'critique', 'IMU propre ; entrée du commutateur'),
             'A2': ('guidage L1, TECS, plané', '50 Hz', 'critique', 'aucun'),
             'A3': ('navigation (filtre de Kalman étendu)', '200 Hz', 'critique', 'IMU, GNSS + magnétomètre, baromètre, pression différentielle + Pitot'),
             'A4': ('propulsion, batterie', '50 Hz', 'semi-critique', 'ESC, module de puissance'),
             'A5': ('communication MAVLink', 'variable', 'non critique', 'radio de télémétrie + antenne'),
             'A6': ('supervision, modes, battements de cœur', '100 Hz', 'critique', 'aucun'),
             'A7': ('jumeau numérique en écoute seule', '400 Hz', 'non critique pour le vol', 'aucun')}
    doc += "\n| Agent | Rôle | Fréquence | Criticité | Composants liés |\n|---|---|---|---|---|\n"
    for k in ('A1', "A1'", 'A2', 'A3', 'A4', 'A5', 'A6', 'A7'):
        r = roles[k]
        doc += f"| {nm(k)} | {r[0]} | {r[1]} | {r[2]} | {r[3]} |\n"
    doc += f"""
## 3. Nomenclature pour la construction

| # | Élément | Qté | Remarque |
|---|---|---|---|
| 1 | Cellule Skywalker X8 (ailes, nacelle centrale, winglets) | 1 | cotes du §1 à relever |
| 2 | Carte WeAct Black Pill STM32H523CE | 8 | A1, A1′, A2–A7 |
| 3 | Émetteur-récepteur CAN FD 3,3 V | 8 | un par carte |
| 4 | Résistance de terminaison 120 Ω | 2 | extrémités du bus ({nm(L['order'][0])} et {nm(L['order'][-1])}) |
| 5 | IMU 6 axes | 3 | A1, A1′, A3 |
| 6 | Module GNSS avec magnétomètre | 1 | A3, sur le dos |
| 7 | Baromètre + capteur de pression différentielle | 1 | A3 |
| 8 | Tube de Pitot + tube silicone | 1 | au nez |
| 9 | Servo d'élevon | 2 | |
| 10 | Commutateur de sortie de servos 2 voies | 1 | A1 / A1′ |
| 11 | Moteur brushless, ESC, hélice propulsive 10 pouces | 1 | |
| 12 | Batterie LiPo 4S ≈ 5 Ah + module de puissance (mesure + 5 V) | 1 | |
| 13 | Radio de télémétrie + antenne | 1 | A5, MAVLink |
| 14 | Câbles : CAN paire torsadée, rallonges servo, fil silicone, câbles capteurs | — | §4 |
| 15 | Connecteurs verrouillables, supports, fixations | — | |
| 16 | Récepteur de radiocommande pour pilote de sécurité (recommandé en essai) | 1 | **[H]** |

## 4. Longueurs de câbles

Distance de Manhattan entre éléments × 1,15 (mou) + 3 cm de connectique (puissance : × 1,10 + 5 cm ; phases moteur :
× 1,10).

| Liaison | De | Vers | Longueur (m) |
|---|---|---|---|
"""
    for t, a, b, l in rows:
        doc += f"| {t} | {nm(a)} | {nm(b)} | {l:.2f} |\n"
    doc += "\n| Type | Total (m) |\n|---|---|\n" + "".join(f"| {t} | {v:.2f} |\n" for t, v in tot.items())
    doc += f"\nBus CAN FD : {' → '.join(nm(k) for k in L['order'])}, longueur géométrique {L['bus_length_m']:.2f} m.\n"
    ci, cf = CG['cg_initial'], CG['cg_final']
    sh = sorted(CG['cg_shift_mm_per_10mm'].items(), key=lambda kv: -kv[1])[:6]
    doc += f"""
## 5. Centrage et équilibrage

**Méthode.** Le centre de gravité est la moyenne des positions pondérée par les masses de tous les éléments du §2, du
câblage (masses linéiques typiques), de la structure (1,20 kg, centrée au centre géométrique de la forme en plan, la
mousse et les longerons étant répartis sur la surface) **[H]** et d'une charge utile ou d'un lest qui complète la masse du
modèle ({CG['payload']['mass']:.2f} kg) **[H]**. La stabilité longitudinale d'une aile volante exige que le centre de gravité
soit devant le point neutre, ici le foyer de l'aile à {CG['x_np']:.3f} m de l'apex ; la marge statique visée est de 5 à 15 %
de la CAM, soit un centre de gravité entre **{CG['x_cg_fwd_limit']:.3f} m** et **{CG['x_cg_aft_limit']:.3f} m**. Le modèle
aérodynamique impose −Cmα/CLα = {100 * CG['sm_model']:.1f} % de sa corde de référence, soit un centre de gravité à
{CG['x_cg_model']:.3f} m : c'est la cible, car les lois de commande et les campagnes de l'article ont été réglées sur ce modèle.

**Résultats.**

| Configuration | x_CG (m) | Marge statique (% CAM) | y_CG (mm) | z_CG (mm) |
|---|---|---|---|---|
| Charge utile à 0,20 m (avant réglage) | {ci['x']:.3f} | {100 * ci['sm']:.1f} | {1000 * ci['y']:+.1f} | {1000 * ci['z']:+.1f} |
| Charge utile à {CG['payload']['x_for_model_cg']:.3f} m (réglage retenu) | {cf['x']:.3f} | {100 * cf['sm']:.1f} | {1000 * cf['y']:+.1f} | {1000 * cf['z']:+.1f} |

**Positions qui garantissent la stabilité.**

- Charge utile ({CG['payload']['mass']:.2f} kg) : entre **{CG['payload']['x_range'][0]:.3f} et {CG['payload']['x_range'][1]:.3f} m** de l'apex
  pour une marge de 15 à 5 % ; **{CG['payload']['x_for_model_cg']:.3f} m** pour retrouver le centrage du modèle.
- Si la charge utile est fixée à 0,20 m, la batterie seule doit être entre **{CG['battery_only']['x_range'][0]:.3f} et
  {CG['battery_only']['x_range'][1]:.3f} m** ; **{CG['battery_only']['x_for_model_cg']:.3f} m** pour le centrage du modèle.
- Ne jamais reculer le centre de gravité au-delà de {CG['x_cg_aft_limit']:.3f} m (marge 5 %) ; au-delà de {CG['x_np']:.3f} m
  l'aile est instable en tangage.
- Équilibre latéral : moment résiduel {1000 * CG['lateral_moment_kgm']:+.1f} g·m (y_CG = {1000 * cf['y']:+.1f} mm), corrigé en
  décalant la charge utile de {-1000 * CG['lateral_moment_kgm'] / CG['payload']['mass']:+.0f} mm vers la droite (ou en
  déplaçant la radio vers l'axe).
- Les cartes d'attitude A1 et A1′ sont au niveau du centre de gravité retenu ({L['x_cg']:.3f} m), ce qui limite l'effet de
  bras de levier sur leurs accéléromètres.

**Sensibilité** (déplacement du centre de gravité, en mm, pour 10 mm de déplacement de l'élément) :
{', '.join(f'{k} {v:.2f}' for k, v in sh)}. La charge utile et la batterie sont les deux leviers de réglage ; les cartes
électroniques ont un effet négligeable.

**À faire avant le premier vol :** peser chaque élément, mesurer le centre de gravité réel (suspension ou balance à trois
points), vérifier qu'il tombe dans la plage ci-dessus, puis contrôler la marge statique par des essais de stabilité
(réponse en tangage) au sol et à basse vitesse.

## 6. Figures associées

- `simulation/figures/desc_s21_integration3d.*` : disposition de tous les éléments (3D, plan, côté).
- `simulation/figures/desc_x8_transparent.*` : vue 3D transparente avec le câblage.
- `simulation/figures/desc_s21b_blocks.*`, `desc_s21c_dataflow.*` : schéma-blocs et flux de données.
- `simulation/figures/desc_centrage.*` : masses, centre de gravité, point neutre, marge statique.
"""
    open(chemins.DOC_CONCEPTION, 'w', encoding='utf-8').write(doc)
    for t, v in tot.items():
        print(f'{t:45s} {v:.2f} m')


if __name__ == '__main__':
    main()
