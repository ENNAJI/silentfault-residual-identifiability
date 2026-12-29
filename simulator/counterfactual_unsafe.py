"""Ajoute unsafe_cf (vol sans faute, mêmes graines) et unsafe_induced aux fichiers E3/E5 d'une version.

Usage : python3 counterfactual_unsafe.py --version 2
"""
import argparse
import os
from multiprocessing import Pool

import pandas as pd

from flight import run

HERE = os.path.dirname(os.path.abspath(__file__))


def job(k):
    arch, law, ph, seed, design = k
    return k, bool(run(arch, law, ph, 'moderate', seed=seed, duration=30.0, design=design, fault=None).get('unsafe', False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--version', type=int, required=True)
    a = ap.parse_args()
    design = 'V1' if a.version == 1 else 'V2'
    for name in ('E5_software_fault.csv', 'E3_faults.csv'):
        f = os.path.join(HERE, 'results', f'V{a.version}', name)
        if not os.path.exists(f):
            continue
        d = pd.read_csv(f)
        keys = sorted({(ar, lw, ph, int(s), design) for ar, lw, ph, s in zip(d.arch, d.law, d.profile, d.seed)})
        with Pool(os.cpu_count()) as pool:
            res = dict(pool.map(job, keys))
        d['unsafe_cf'] = [res[(ar, lw, ph, int(s), design)] for ar, lw, ph, s in zip(d.arch, d.law, d.profile, d.seed)]
        d['unsafe_induced'] = d.unsafe.astype(bool) & ~d.unsafe_cf
        d.to_csv(f, index=False)
        print(name, 'unsafe', int(d.unsafe.sum()), 'sans faute', int(d.unsafe_cf.sum()), 'induits', int(d.unsafe_induced.sum()))


if __name__ == '__main__':
    main()
