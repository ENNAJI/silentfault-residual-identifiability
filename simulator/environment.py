"""Environnement et écarts aérodynamiques pour la priorité 5."""
from dataclasses import dataclass
import numpy as np


@dataclass
class AeroVariation:
    mass_scale: float = 1.0
    inertia_scale: float = 1.0
    cg_shift_m: tuple = (0.0, 0.0, 0.0)
    control_efficiency: float = 1.0
    lift_scale: float = 1.0
    drag_scale: float = 1.0
    stall_alpha: float = np.deg2rad(15.0)
    stall_width: float = np.deg2rad(4.0)

    def coefficients(self, alpha, cl, cd):
        """Apply smooth stall loss instead of an abrupt coefficient switch."""
        excess = max(0.0, abs(float(alpha)) - self.stall_alpha)
        loss = 1.0 / (1.0 + np.exp((excess - self.stall_width) / max(self.stall_width / 3., 1e-6)))
        return cl * self.lift_scale * loss, cd * self.drag_scale * (1.0 + 0.8 * (1.0 - loss))


class WindField:
    """Vent moyen + cisaillement vertical + rafales spatialement corrélées."""
    def __init__(self, mean=(0., 0., 0.), shear=(0., 0., 0.02), sigma=1.0, length=80., seed=0, dt=.0025):
        self.mean = tuple(float(v) for v in mean)
        self.shear = tuple(float(v) for v in shear)
        self.sigma, self.length, self.dt = float(sigma), float(length), float(dt)
        self.rng = np.random.default_rng(seed)
        self.gust = np.zeros(3)

    def sample(self, position, airspeed):
        z = float(position[2])
        base = np.asarray(self.mean) + np.asarray(self.shear) * z
        a = np.exp(-max(float(airspeed), 5.) * self.dt / self.length)
        self.gust = a * self.gust + self.sigma * np.sqrt(max(0., 1-a*a)) * self.rng.normal(size=3)
        return base + self.gust


def randomized_variation(rng, sigma=0.1):
    """Tirer un modèle plante indépendant du modèle nominal du contrôleur."""
    return AeroVariation(mass_scale=float(rng.normal(1., sigma)),
                         inertia_scale=float(rng.normal(1., sigma)),
                         cg_shift_m=tuple(rng.normal(0., .01, 3)),
                         control_efficiency=float(np.clip(rng.normal(1., sigma), .6, 1.3)),
                         lift_scale=float(np.clip(rng.normal(1., sigma), .7, 1.3)),
                         drag_scale=float(np.clip(rng.normal(1., sigma), .7, 1.4)))
