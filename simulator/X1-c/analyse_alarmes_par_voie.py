"""Analyse a posteriori de B3-AST : alarmes séparées par voie (roulis/tangage et longitudinale), non exclusives, à partir des
résidus déjà enregistrés (plus grand résidu moyenné de chaque vol : twin_zw_roll, twin_zw_pitch, twin_zw_fx), sans
nouvelle simulation. Une voie « alarme » si son résidu moyenné dépasse son seuil figé (8 en roulis/tangage, 30 en
longitudinal) ; la confirmation sur 20 échantillons n'est pas reproduite.
Entrées : T1_false_alarms.csv, T2_detection_reaction.csv (dépôt de données), B3I4.csv (D4).
Sortie  : ../../resultats/B3C3_alarmes_par_voie.csv. Usage : python3 analyse_alarmes_par_voie.py
"""
import os

import pandas as pd

ICI = os.path.dirname(os.path.abspath(__file__))
RES = os.path.normpath(os.path.join(ICI, '..', '..', 'results'))
DEP = RES
THR_ATT, THR_FX = 8.0, 30.0


def voies(g, cas):
    att = (g.twin_zw_roll > THR_ATT) | (g.twin_zw_pitch > THR_ATT)
    fx = g.twin_zw_fx > THR_FX
    inst = g.unstable.astype(bool) if 'unstable' in g else pd.Series(False, index=g.index)
    return dict(cas=cas, vols=len(g), voie_attitude=int(att.sum()), voie_longitudinale=int(fx.sum()),
                deux_voies=int((att & fx).sum()), vols_controles=int((~inst).sum()),
                longitudinale_vols_controles=int((fx & ~inst).sum()), fx_max=round(float(g.twin_zw_fx.max()), 1),
                fx_min=round(float(g.twin_zw_fx.min()), 1), fx_min_controles=round(float(g.twin_zw_fx[~inst].min()), 1), att_max=round(float(g[['twin_zw_roll', 'twin_zw_pitch']].max().max()), 1))


lignes = [voies(pd.read_csv(os.path.join(DEP, 'T1_false_alarms.csv')), 'T1 sans panne')]
t2 = pd.read_csv(os.path.join(DEP, 'T2_detection_reaction.csv'))
for f, g in t2.groupby('fault'):
    # T2 contient aussi les vols appariés sans jumeau (résidus vides) : seuls les vols avec jumeau sont gardés
    g = g[g.twin_zw_fx.notna()]
    lignes.append(voies(g, f'T2 {f}'))
d4 = pd.read_csv(os.path.join(RES, 'B3I4.csv'))
for tag, g in d4.groupby('tag', sort=False):
    lignes.append(voies(g, f'D4 {tag}'))
out = pd.DataFrame(lignes)
out.to_csv(os.path.join(RES, 'B3C3_alarmes_par_voie.csv'), index=False)
print(out.to_string(index=False))
