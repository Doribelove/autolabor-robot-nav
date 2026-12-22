#!/usr/bin/env python3
"""Independent offline delayed bicycle surrogate; never imports ROS or hardware APIs.

The nominal parameters summarize plausible response scenarios, not a vehicle
calibration. The observed data do not separate transport latency from actuator
latency and do not uniquely identify speed tau. yaw_gain captures net turning
response (geometry/tire/compliance/estimator effects), not a friction coefficient.
"""
from collections import deque
from dataclasses import dataclass, replace
import math
from typing import Optional, Tuple


@dataclass(frozen=True)
class PlantParams:
    wheelbase: float = .65
    max_steering: float = math.radians(28.)
    max_speed: float = 1.63284  # Previous CAN queried chassis cap; not a new controller cap.
    command_delay: float = .15
    steering_tau: float = .20
    steering_rate: float = .60
    speed_tau: float = .50  # Sensitivity assumption; not uniquely identified.
    accel: float = .70
    decel: float = .30
    yaw_gain: float = .75
    integration_dt: float = .02
    stiction_speed: float = .0  # Optional synthetic deadband; NOT calibrated.

    def __post_init__(self):
        positive = ('wheelbase', 'max_steering', 'max_speed', 'steering_rate',
                    'accel', 'decel', 'integration_dt')
        nonnegative = ('command_delay', 'steering_tau', 'speed_tau', 'yaw_gain',
                       'stiction_speed')
        for name in positive + nonnegative:
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0 or (name in positive and value == 0):
                raise ValueError('invalid plant parameter: ' + name)


@dataclass
class VehicleState:
    x: float = 0.
    y: float = 0.
    yaw: float = 0.
    speed: float = 0.
    steering: float = 0.


def _clip(x, low, high):
    return max(low, min(high, x))


def _angle(x):
    return math.atan2(math.sin(x), math.cos(x))


class DelayedBicyclePlant:
    """step(v_cmd, omega_cmd, dt) advances independent physical state.

    Commands are stamped in simulator time and applied after command_delay.
    At zero requested speed the steering target holds the measured wheel angle,
    matching the production driver's holding-stop behavior. No controller or
    Optimizer::advance implementation is called. History before construction
    defaults to holding the supplied initial speed and steering.
    """
    def __init__(self, state: Optional[VehicleState] = None,
                 params: Optional[PlantParams] = None,
                 initial_command: Optional[Tuple[float, float]] = None):
        self.params = params or PlantParams()
        self.state = replace(state) if state else VehicleState()
        self.time = 0.
        self._pending = deque()
        if initial_command is None:
            self._active = (self.state.speed, self.state.steering)
        else:
            self._active = self._twist_command(*initial_command)

    def _twist_command(self, v, omega):
        if not math.isfinite(v) or not math.isfinite(omega):
            raise ValueError('command must be finite')
        delta = None if abs(v) <= 1e-8 else math.atan(self.params.wheelbase * omega / v)
        return (_clip(v, -self.params.max_speed, self.params.max_speed),
                None if delta is None else _clip(delta, -self.params.max_steering, self.params.max_steering))

    @property
    def wheel_odom_omega(self):
        """Driver-derived odom yaw rate; not independent physical yaw feedback."""
        return self.state.speed * math.tan(self.state.steering) / self.params.wheelbase

    @property
    def physical_yaw_rate(self):
        return self.params.yaw_gain * self.wheel_odom_omega

    def step(self, v_cmd: float, omega_cmd: float, dt: float = .1):
        return self._step(self._twist_command(v_cmd, omega_cmd), dt)

    def step_steering(self, v_cmd: float, steering_cmd: float, dt: float = .1):
        if not math.isfinite(v_cmd) or not math.isfinite(steering_cmd):
            raise ValueError('command must be finite')
        command = (_clip(v_cmd, -self.params.max_speed, self.params.max_speed),
                   None if abs(v_cmd) <= 1e-8 else _clip(steering_cmd, -self.params.max_steering, self.params.max_steering))
        return self._step(command, dt)

    def _step(self, command, dt):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('dt must be finite and positive')
        self._pending.append((self.time + self.params.command_delay, command))
        end = self.time + dt
        while self.time < end - 1e-12:
            while self._pending and self._pending[0][0] <= self.time + 1e-12:
                self._active = self._pending.popleft()[1]
            h = min(self.params.integration_dt, end - self.time)
            if self._pending:
                h = min(h, self._pending[0][0] - self.time)
            if h <= 1e-12:
                continue
            self._integrate(h)
            self.time += h
        return replace(self.state)

    def _integrate(self, h):
        p = self.params
        s = self.state
        target_v, target_delta = self._active
        # Synthetic stiction is an optional stress scenario, disabled by default.
        if 0 < abs(target_v) < p.stiction_speed:
            target_v = 0.
        old_v, old_delta = s.speed, s.steering
        if target_delta is None:
            target_delta = old_delta
        alpha_delta = 1. if p.steering_tau == 0 else 1. - math.exp(-h / p.steering_tau)
        s.steering += _clip((target_delta - s.steering) * alpha_delta,
                            -p.steering_rate * h, p.steering_rate * h)
        s.steering = _clip(s.steering, -p.max_steering, p.max_steering)
        # Opposite gear first decelerates to zero; acceleration begins on the
        # following small integration step, not through a discontinuous reversal.
        reversing = old_v * target_v < 0.
        speed_target = 0. if reversing else target_v
        accelerating = not reversing and abs(speed_target) > abs(old_v)
        rate = p.accel if accelerating else p.decel
        alpha_v = 1. if p.speed_tau == 0 else 1. - math.exp(-h / p.speed_tau)
        s.speed += _clip((speed_target - old_v) * alpha_v, -rate * h, rate * h)
        if reversing and abs(s.speed) < .002:
            s.speed = 0.
        if abs(target_v) < 1e-10 and abs(s.speed) < 1e-5:
            s.speed = 0.
        v_mid = .5 * (old_v + s.speed)
        delta_mid = .5 * (old_delta + s.steering)
        omega = p.yaw_gain * v_mid * math.tan(delta_mid) / p.wheelbase
        yaw_mid = s.yaw + .5 * omega * h
        s.x += v_mid * math.cos(yaw_mid) * h
        s.y += v_mid * math.sin(yaw_mid) * h
        s.yaw = _angle(s.yaw + omega * h)


def sensitivity_cases():
    """One-at-a-time + combined stress cases; bounds are hypotheses, not CIs."""
    nominal = PlantParams()
    cases = {'nominal': nominal}
    for name, values in [('command_delay', (.1, .3)), ('yaw_gain', (.65, 1.)),
                         ('steering_tau', (.15, .4)), ('speed_tau', (.2, .8))]:
        for value in values:
            cases[name + '_' + str(value)] = replace(nominal, **{name: value})
    cases['slow_response'] = replace(nominal, command_delay=.3, steering_tau=.4,
                                     speed_tau=.8, yaw_gain=.65, accel=.4, decel=.18)
    cases['fast_response'] = replace(nominal, command_delay=.1, steering_tau=.15,
                                     speed_tau=.2, yaw_gain=1., accel=1., decel=.5)
    cases['synthetic_stiction_008'] = replace(nominal, stiction_speed=.08)
    return cases


if __name__ == '__main__':
    import json
    from dataclasses import asdict
    print(json.dumps({k: asdict(v) for k, v in sensitivity_cases().items()}, indent=2))
