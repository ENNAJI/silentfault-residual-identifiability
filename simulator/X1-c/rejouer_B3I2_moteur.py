"""Relance les vols de perte de poussée partielle de B3I2 (poussée restante 0,25 ; 0,5 ; 0,75) après correction du contexte
nominal du jumeau (MOTOR_K remis à 1) et remplace ces lignes dans B3I2.csv. Les autres lignes de B3I2 ne sont pas affectées."""
import chemins  # noqa: F401
import csv, os
from multiprocessing import Pool
import timing
import campagnes_B1_B3 as M
import campagnes_plante_independante as C
from suivi_progress import suivre

if __name__ == '__main__':
    timing.apply_hardware('H523')
    jobs = [j for j in M.plan('B3I2', 10) if j['tag'] in ('MOTOR 0.25', 'MOTOR 0.50', 'MOTOR 0.75')]
    with Pool(os.cpu_count(), initializer=timing.apply_hardware, initargs=('H523',), maxtasksperchild=20) as pool:
        new = suivre(pool, M.job, jobs, f'B3I2 moteur partiel corrigé ({len(jobs)} vols)')
    f = os.path.join(M.OUT, 'B3I2.csv')
    old = [r for r in csv.DictReader(open(f)) if r['tag'] not in ('MOTOR 0.25', 'MOTOR 0.50', 'MOTOR 0.75')]
    C.write(f, old + new)
    print('remplacé', len(new), 'lignes')
