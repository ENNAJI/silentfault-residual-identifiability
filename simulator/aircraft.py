"""Sélection de la cellule (variable d'environnement AIRCRAFT : x8 par défaut, aerosonde ou t28)."""
import os

if os.environ.get('AIRCRAFT', 'x8').lower() == 'aerosonde':
    from aerosonde import *  # noqa: F401,F403
    from aerosonde import P
    P.setdefault('name', 'Aerosonde')
    P.setdefault('V_trim', 25.0)
    P.setdefault('has_rudder', True)
    P.setdefault('alpha_stall', 0.35)
    P.setdefault('V_min', 14.0)
elif os.environ.get('AIRCRAFT', 'x8').lower() == 't28':  # Carbon Z T-28 (plateforme ALFA, X1-c V12)
    from t28 import *  # noqa: F401,F403
    from t28 import P, PP, set_plant  # noqa: F401
else:
    from x8 import *  # noqa: F401,F403
    from x8 import set_plant  # noqa: F401


def module():
    """Module de la cellule active (x8, aerosonde ou t28), pour les états partagés (STUCK, MOTOR_OFF, EFF_L, PP, PG)."""
    import importlib
    return importlib.import_module(os.environ.get('AIRCRAFT', 'x8').lower())
