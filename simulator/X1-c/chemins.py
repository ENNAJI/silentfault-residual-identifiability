"""Accès au noyau du simulateur X8 (01-Modeles/X8/Simulateur/) depuis les scripts de l'article X1-c.

À importer avant tout module du noyau (aircraft, control, experiments, figstyle, flight, model3d, timing, twin, x8…).
"""
import os
import sys

_ICI = os.path.dirname(os.path.abspath(__file__))
NOYAU = os.path.normpath(os.path.join(_ICI, '..'))
if NOYAU not in sys.path:
    sys.path.insert(1, NOYAU)

# Simulateur du X8 (articles X1-c V1–V11). Le T-28 a son propre simulateur : 01-Modeles/T-28/Simulateur/.
CELLULE = os.environ.get('AIRCRAFT', 'x8').lower()
assert CELLULE in ('x8', 'aerosonde'), f'AIRCRAFT={CELLULE} : utiliser le simulateur de 01-Modeles/{CELLULE.upper()}/Simulateur'
RES, FIG = os.path.join(_ICI, 'results'), os.path.join(_ICI, 'figures')
DOC_CONCEPTION = os.path.normpath(os.path.join(_ICI, '..', '..', 'Articles', 'X1-c', 'conception-physique-drone.md'))
os.makedirs(RES, exist_ok=True)
os.makedirs(FIG, exist_ok=True)
