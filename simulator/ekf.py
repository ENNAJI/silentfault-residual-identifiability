"""EKF léger à 15 états pour WP2.

États : [phi, theta, psi, vn, ve, vd, pn, pe, pd, bgx, bgy, bgz, bax, bay, baz].
Les angles sont en radians, les vitesses en m/s, les positions en mètres.
L'interface est volontairement indépendante du simulateur de vol afin de permettre
les essais unitaires et l'injection de pannes capteurs.
"""
import numpy as np


class EKF15:
    """Filtre de Kalman étendu discret, modèle de navigation local NED."""

    def __init__(self, dt=0.0025, x0=None, p0=None, gravity=9.80665):
        self.dt = float(dt)
        self.g = float(gravity)
        self.x = np.zeros(15) if x0 is None else np.asarray(x0, dtype=float).copy()
        self.P = np.eye(15) * 0.1 if p0 is None else np.asarray(p0, dtype=float).copy()
        self.Q = np.diag([1e-5] * 3 + [2e-2] * 3 + [1e-3] * 3 + [2e-7] * 3 + [2e-5] * 3)
        self.last_innovations = {}

    @staticmethod
    def _skew(v):
        x, y, z = v
        return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])

    def _rotation(self, angles):
        phi, th, psi = angles
        cp, sp = np.cos(phi), np.sin(phi)
        ct, st = np.cos(th), np.sin(th)
        cy, sy = np.cos(psi), np.sin(psi)
        return np.array([[ct * cy, sp * st * cy - cp * sy, cp * st * cy + sp * sy],
                         [ct * sy, sp * st * sy + cp * cy, cp * st * sy - sp * cy],
                         [-st, sp * ct, cp * ct]])

    def predict(self, imu):
        """Propagate with ``imu={'gyro': (rad/s), 'accel': (m/s²)}``."""
        gyro = np.asarray(imu['gyro'], dtype=float) - self.x[9:12]
        accel = np.asarray(imu['accel'], dtype=float) - self.x[12:15]
        dt = self.dt
        R = self._rotation(self.x[:3])
        a_n = R @ accel + np.array([0., 0., self.g])
        self.x[:3] += gyro * dt
        self.x[3:6] += a_n * dt
        self.x[6:9] += self.x[3:6] * dt + 0.5 * a_n * dt * dt

        F = np.eye(15)
        F[3:6, 3:6] = np.eye(3)
        F[3:6, 12:15] = -R * dt
        F[6:9, 3:6] = np.eye(3) * dt
        F[6:9, 12:15] = -0.5 * R * dt * dt
        F[3:6, :3] = -R @ self._skew(accel) * dt
        F[6:9, :3] = -0.5 * R @ self._skew(accel) * dt * dt
        F[6:9, 6:9] = np.eye(3)
        self.P = F @ self.P @ F.T + self.Q * dt
        self.P = 0.5 * (self.P + self.P.T)
        return self.x.copy(), self.P.copy()

    def update(self, name, measurement, indices, variance):
        """Generic measurement update used by GNSS, barometer and pitot."""
        z = np.atleast_1d(np.asarray(measurement, dtype=float))
        idx = np.asarray(indices, dtype=int)
        H = np.zeros((len(idx), 15))
        H[np.arange(len(idx)), idx] = 1.
        R = np.eye(len(idx)) * np.asarray(variance, dtype=float)
        y = z - self.x[idx]
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T
        self.x += K @ y
        self.P = (np.eye(15) - K @ H) @ self.P
        self.P = 0.5 * (self.P + self.P.T)
        self.last_innovations[name] = y.copy()
        return self.x.copy(), self.P.copy()

    def step(self, imu, gnss=None, baro=None, pitot=None):
        """One cycle; missing measurements are valid and cause no reset.

        GNSS is ``(pn, pe, pd, vn, ve, vd)``. Barometer is down position.
        Pitot is airspeed and is currently associated with north speed in this
        local filter; callers may disable it when the aircraft is manoeuvring.
        """
        self.predict(imu)
        if gnss is not None:
            self.update('gnss', gnss, [6, 7, 8, 3, 4, 5], [4., 4., 9., .25, .25, .25])
        if baro is not None:
            self.update('baro', [baro], [8], [1.0])
        if pitot is not None:
            self.update('pitot', [pitot], [3], [1.5])
        return self.x.copy(), self.P.copy()
