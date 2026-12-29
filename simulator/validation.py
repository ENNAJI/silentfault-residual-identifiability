"""Statistiques de validation et contrôles de reproductibilité pour WP7."""
import hashlib
import json
import numpy as np


def summary(values, confidence=.95):
    x = np.asarray(values, dtype=float)
    if x.size == 0:
        raise ValueError('échantillon vide')
    mean = float(np.mean(x))
    se = float(np.std(x, ddof=1) / np.sqrt(x.size)) if x.size > 1 else 0.0
    # approximation normale ; les quantiles restent non paramétriques
    z = 1.96 if confidence == .95 else 2.576
    return {'n': int(x.size), 'mean': mean, 'sd': float(np.std(x, ddof=1)) if x.size > 1 else 0.,
            'ci_low': mean-z*se, 'ci_high': mean+z*se,
            'p50': float(np.quantile(x, .50)), 'p95': float(np.quantile(x, .95)),
            'p99': float(np.quantile(x, .99)), 'max': float(np.max(x))}


def failure_rate(flags):
    x = np.asarray(flags, dtype=bool)
    return {'n': int(x.size), 'failures': int(x.sum()), 'rate': float(x.mean()) if x.size else None}


def reproducibility_digest(result):
    payload = json.dumps(result, sort_keys=True, separators=(',', ':'), default=str).encode()
    return hashlib.sha256(payload).hexdigest()


def assert_reproducible(factory, seed=1234):
    a = factory(seed)
    b = factory(seed)
    da, db = reproducibility_digest(a), reproducibility_digest(b)
    if da != db:
        raise AssertionError(f'résultat non reproductible: {da} != {db}')
    return da
