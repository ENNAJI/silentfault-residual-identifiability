"""Modèles de capteurs réalistes pour WP2.

Les capteurs produisent des mesures horodatées et indépendantes de l'état vrai
utilisé par la plante. Les fautes sont injectées dans ce module, jamais dans le
contrôleur.
"""
from dataclasses import dataclass
import numpy as np


@dataclass
class SensorFault:
    kind: str = 'none'       # none, freeze, bias_step, bias_ramp, dropout, scale, stuck
    start: float = 0.0
    value: float = 0.0
    duration: float | None = None

    def active(self, t):
        return t >= self.start and (self.duration is None or t < self.start + self.duration)


class SensorSuite:
    """IMU, GNSS, baromètre, pitot et magnétomètre avec biais et latence."""

    def __init__(self, seed=0, dt=0.0025, latency=None, faults=None):
        self.rng = np.random.default_rng(seed)
        self.dt = dt
        self.latency = {'imu': 0.0, 'gnss': 0.20, 'baro': 0.04, 'pitot': 0.03, 'mag': 0.05}
        if latency:
            self.latency.update(latency)
        self.faults = faults or {}
        self.bias = {
            'gyro': self.rng.normal(0., np.deg2rad(0.08), 3),
            'accel': self.rng.normal(0., 0.015, 3),
            'baro': self.rng.normal(0., 0.4),
            'pitot': self.rng.normal(0., 0.15),
            'mag': self.rng.normal(0., 0.01, 3),
        }
        self._last = {}
        self._queues = {k: [] for k in self.latency}

    def _fault(self, name, value, t):
        f = self.faults.get(name, SensorFault())
        if not f.active(t):
            return value
        v = np.asarray(value, dtype=float).copy()
        if f.kind in ('freeze', 'stuck'):
            return np.asarray(self._last.get(name, v), dtype=float).copy()
        if f.kind == 'dropout':
            return None
        if f.kind == 'bias_step':
            return v + f.value
        if f.kind == 'bias_ramp':
            return v + f.value * (t - f.start)
        if f.kind == 'scale':
            return v * f.value
        return v

    def _delay(self, name, value, t):
        q = self._queues[name]
        q.append((t, value))
        target = t - self.latency[name]
        old = None
        while q and q[0][0] <= target:
            old = q.pop(0)[1]
        return old if old is not None else (self._last.get(name) if name in self._last else value)

    def measure(self, t, truth, wind=(0., 0., 0.)):
        """Return measurements from a truth dictionary.

        Required truth keys: ``gyro``, ``accel``, ``pos_ned``, ``vel_ned``,
        ``airspeed`` and optionally ``mag``. GNSS is emitted at 5 Hz.
        """
        out = {}
        gyro = np.asarray(truth['gyro']) + self.bias['gyro'] + self.rng.normal(0., np.deg2rad(0.03), 3)
        accel = np.asarray(truth['accel']) + self.bias['accel'] + self.rng.normal(0., 0.01, 3)
        out['imu'] = self._delay('imu', {'gyro': self._fault('gyro', gyro, t),
                                         'accel': self._fault('accel', accel, t)}, t)
        if int(round(t / self.dt)) % max(1, int(round(0.2 / self.dt))) == 0:
            pos = np.asarray(truth['pos_ned']) + self.rng.normal(0., [2., 2., 3.])
            vel = np.asarray(truth['vel_ned']) + self.rng.normal(0., 0.5, 3)
            gnss = self._fault('gnss', np.r_[pos, vel], t)
            out['gnss'] = self._delay('gnss', gnss, t)
        else:
            out['gnss'] = None
        out['baro'] = self._delay('baro', self._fault('baro', truth['pos_ned'][2] + self.bias['baro'] + self.rng.normal(0., .25), t), t)
        out['pitot'] = self._delay('pitot', self._fault('pitot', truth['airspeed'] + self.bias['pitot'] + self.rng.normal(0., .12), t), t)
        mag = np.asarray(truth.get('mag', [1., 0., 0.])) + self.bias['mag'] + self.rng.normal(0., .005, 3)
        out['mag'] = self._delay('mag', self._fault('mag', mag, t), t)
        for k, v in out.items():
            if v is not None:
                self._last[k] = v
        return out
