"""Réglage reproductible des lois de commande pour WP4."""
import json
from dataclasses import dataclass, asdict
import numpy as np


@dataclass
class TuningResult:
    law: str
    parameters: dict
    cost: float
    rms: float
    overshoot: float
    divergence: float
    delay_margin: float
    split: str


def split_seeds(seed=2401, n_train=30, n_valid=15, n_test=30):
    """Créer trois ensembles disjoints et reproductibles."""
    rng = np.random.default_rng(seed)
    values = rng.choice(10_000_000, n_train + n_valid + n_test, replace=False)
    return {'train': values[:n_train].tolist(), 'validation': values[n_train:n_train+n_valid].tolist(),
            'test': values[n_train+n_valid:].tolist()}


def objective(metrics, min_margin=0.05):
    """Coût commun aux lois ; les métriques absentes sont explicitement invalides."""
    required = ('rms', 'overshoot', 'divergence', 'delay_margin')
    missing = [k for k in required if k not in metrics]
    if missing:
        raise ValueError('métriques manquantes: ' + ', '.join(missing))
    margin_penalty = max(0., min_margin - metrics['delay_margin']) / min_margin
    return (metrics['rms'] + 0.25 * metrics['overshoot'] +
            10.0 * metrics['divergence'] + 2.0 * margin_penalty)


def evaluate(law, parameters, simulator, seeds, split):
    """Évaluer une loi avec un simulateur callable(law, parameters, seed)."""
    rows = [simulator(law, parameters, int(seed)) for seed in seeds]
    avg = {k: float(np.mean([r[k] for r in rows])) for k in ('rms', 'overshoot', 'divergence', 'delay_margin')}
    return TuningResult(law, dict(parameters), objective(avg), avg['rms'], avg['overshoot'],
                        avg['divergence'], avg['delay_margin'], split)


def random_search(law, candidates, simulator, splits=None):
    """Sélectionner les paramètres sur train, puis rapporter validation/test séparément."""
    splits = splits or split_seeds()
    scored = [evaluate(law, p, simulator, splits['train'], 'train') for p in candidates]
    best = min(scored, key=lambda r: r.cost)
    return {'best_train': asdict(best),
            'validation': asdict(evaluate(law, best.parameters, simulator, splits['validation'], 'validation')),
            'test': asdict(evaluate(law, best.parameters, simulator, splits['test'], 'test')),
            'seeds': splits}


def save_report(path, report):
    with open(path, 'w') as f:
        json.dump(report, f, indent=2)
