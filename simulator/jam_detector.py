"""Détecteur de blocage d'élevon pour WP3.

Le résidu est l'accélération angulaire mesurée moins l'accélération prédite.
Les seuils sont normalisés par la pression dynamique et confirmés par CUSUM.
"""
from dataclasses import dataclass
import numpy as np


@dataclass
class JamDecision:
    fault: bool = False
    side: str | None = None
    t_detect: float | None = None
    confidence: float = 0.0


class ElevonJamDetector:
    def __init__(self, dt=0.0025, threshold=5.0, drift=0.15, confirm=12,
                 tau=0.04, min_qbar=50.0):
        self.dt, self.threshold, self.drift = dt, threshold, drift
        self.confirm, self.min_qbar = confirm, min_qbar
        self.alpha = dt / (tau + dt)
        self.filtered = np.zeros(2)
        self.cusum = np.zeros(2)
        self.count = np.zeros(2, dtype=int)
        self.decision = JamDecision()

    def reset(self):
        self.filtered[:] = 0.0
        self.cusum[:] = 0.0
        self.count[:] = 0
        self.decision = JamDecision()

    def update(self, t, measured, predicted, command, qbar):
        """Update with roll/pitch angular accelerations and elevon commands.

        ``command`` is ``(left, right)``. A blocked elevon is inferred only if
        the command is sufficiently excited; turbulence alone then cannot
        accumulate a persistent fault as readily.
        """
        residual = np.asarray(measured, dtype=float)[:2] - np.asarray(predicted, dtype=float)[:2]
        scale = max(float(qbar), self.min_qbar) / self.min_qbar
        z = residual / scale
        self.filtered += self.alpha * (z - self.filtered)
        excitation = abs(float(command[0]) - float(command[1])) > np.deg2rad(1.0)
        if self.decision.fault:
            return self.decision
        for i, side in enumerate(('left', 'right')):
            signal = abs(self.filtered[i]) - self.drift
            if excitation and signal > 0.0:
                self.cusum[i] = max(0.0, self.cusum[i] + signal)
                self.count[i] += 1
            else:
                self.cusum[i] = max(0.0, self.cusum[i] - self.drift * self.dt)
                self.count[i] = max(0, self.count[i] - 1)
            if self.cusum[i] >= self.threshold and self.count[i] >= self.confirm:
                confidence = min(1.0, self.cusum[i] / (2.0 * self.threshold))
                self.decision = JamDecision(True, side, float(t), float(confidence))
                break
        return self.decision

