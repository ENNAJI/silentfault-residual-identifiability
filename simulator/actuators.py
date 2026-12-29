"""Actionneurs non idéaux pour WP3 : servos d'élevons et propulsion."""
from dataclasses import dataclass
import numpy as np


@dataclass
class ActuatorFault:
    kind: str = 'none'       # none, jam, intermittent, efficiency, dead, motor_off
    start: float = 0.0
    value: float = 0.0
    duration: float | None = None
    period: float = 0.2

    def active(self, t):
        return t >= self.start and (self.duration is None or t < self.start + self.duration)


class Servo:
    def __init__(self, dt=0.0025, tau=0.04, rate=np.deg2rad(400), limit=np.deg2rad(25),
                 deadzone=np.deg2rad(.3), backlash=np.deg2rad(.15), fault=None):
        self.dt, self.tau, self.rate = dt, tau, rate
        self.limit, self.deadzone, self.backlash = limit, deadzone, backlash
        self.fault = fault or ActuatorFault()
        self.position = 0.0
        self._last_command = 0.0

    def step(self, command, t):
        command = float(np.clip(command, -self.limit, self.limit))
        f = self.fault
        if f.active(t):
            if f.kind == 'jam':
                return self.position
            if f.kind == 'efficiency':
                command *= float(np.clip(f.value, 0., 1.))
            elif f.kind == 'dead':
                if abs(command - self.position) < abs(f.value or self.deadzone):
                    command = self.position
            elif f.kind == 'intermittent' and f.period > 0:
                if int((t - f.start) / f.period) % 2:
                    return self.position
        delta = command - self.position
        if abs(delta) < self.deadzone:
            delta = 0.0
        elif abs(command - self._last_command) < self.backlash:
            delta = 0.0
        self.position += np.clip(delta * self.dt / self.tau, -self.rate * self.dt, self.rate * self.dt)
        self.position = float(np.clip(self.position, -self.limit, self.limit))
        self._last_command = command
        return self.position


class Propulsion:
    def __init__(self, dt=0.0025, tau=0.15, fault=None):
        self.dt, self.tau = dt, tau
        self.fault = fault or ActuatorFault()
        self.throttle = 0.0

    def step(self, command, t):
        command = float(np.clip(command, 0., 1.))
        f = self.fault
        if f.active(t):
            if f.kind in ('motor_off', 'jam'):
                command = 0.0 if f.kind == 'motor_off' else self.throttle
            elif f.kind == 'efficiency':
                command *= float(np.clip(f.value, 0., 1.))
            elif f.kind == 'intermittent' and f.period > 0 and int((t-f.start)/f.period) % 2:
                command = 0.0
        self.throttle += (command - self.throttle) * self.dt / self.tau
        return float(np.clip(self.throttle, 0., 1.))


class ActuatorSuite:
    def __init__(self, dt=0.0025, faults=None):
        faults = faults or {}
        self.left = Servo(dt=dt, fault=faults.get('elevon_left'))
        self.right = Servo(dt=dt, fault=faults.get('elevon_right'))
        self.motor = Propulsion(dt=dt, fault=faults.get('motor'))

    def step(self, commands, t):
        da, de, throttle = commands
        return {'elevon_left': self.left.step(de + da, t),
                'elevon_right': self.right.step(de - da, t),
                'throttle': self.motor.step(throttle, t)}
