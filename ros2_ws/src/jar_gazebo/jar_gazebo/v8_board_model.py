"""Line-protocol and encoder-metrology model of the v8 ESP32 board.

This module has no ROS and no pty dependency so it can be unit tested on any
host.  The ROS wrapper is :mod:`jar_gazebo.v8_board`.

What is modelled
----------------
* the ASCII command/response protocol the production
  :mod:`jar_bringup.v8_serial_bridge` speaks (``STOP``, ``STATUS``, ``MOTOR``,
  ``E``, ``V``, ``A``, ``CAL``, ``SAVE_CAL``, ``READY``);
* the gating that decides whether the board reports usable wheel speeds
  (encoder calibration mask, motor fault, lift interlock);
* the metrology that turns true wheel motion into what the firmware actually
  reports: per-wheel scale, offset, slip, quantisation, noise, transport
  latency, sample-and-hold;
* the first-order actuator lag between a ``V`` command and the wheels.

What is *not* modelled
----------------------
ESP32 machine code, CP2102 USB/UART electronics, flash timing, encoder
interrupt jitter, battery sag, motor current limits, thermal effects and
servo torque.  Those stay on the "must test on hardware" list.
"""

from __future__ import annotations

import json
import math
import os
import random
from dataclasses import dataclass

READY_LINE = 'READY,YAHBOOM_ESP32_CONTROL,8'
MAX_ANGLE = 250
SETTLED_DOWN = 200
SETTLED_UP = 25

# Must match jar_bringup.v8_serial_bridge.body_velocity().
HALF_LENGTH = 0.095
HALF_WIDTH = 0.110

WHEELS = 4  # connector order: front-left, rear-left, front-right, rear-right


def body_to_wheels(vx, vy, wz):
    """Inverse of the production bridge's wheel->body mapping (m/s)."""
    k = HALF_LENGTH + HALF_WIDTH
    return (
        vx - vy - k * wz,
        vx + vy - k * wz,
        vx + vy + k * wz,
        vx - vy + k * wz,
    )


def wheels_to_body(wheels):
    fl, rl, fr, rr = wheels
    k = HALF_LENGTH + HALF_WIDTH
    return (
        (fl + rl + fr + rr) / 4,
        (-fl + rl + fr - rr) / 4,
        (-fl - rl + fr + rr) / (4 * k),
    )


@dataclass(frozen=True)
class Metrology:
    """Everything between "the wheel turned" and "the firmware said so"."""

    # Per-wheel multiplicative error.  A real robot never has four identical
    # wheels; the bridge applies one scale to all four, so this leak shows up
    # as yaw drift that no single scale factor can remove.
    wheel_scale: tuple = (1.0, 1.0, 1.0, 1.0)
    # Per-wheel additive error (m/s), e.g. a dragging wheel or a biased Hall
    # sensor zero.
    wheel_bias: tuple = (0.0, 0.0, 0.0, 0.0)
    # Fraction of wheel rotation that is not translated into motion.  The
    # wheels report 1/(1-slip) more speed than the body travels, so odometry
    # over-estimates distance and yaw exactly like a slipping mecanum base.
    slip: float = 0.0
    # Reported speed is rounded to this quantum, mimicking a fixed encoder
    # count window (0.002 m/s at 10 counts/rev is realistic for this base).
    quantum: float = 0.0
    noise_sigma: float = 0.0
    # Delay between sampling the wheels and the STATUS/MOTOR line leaving the
    # UART, and how many STATUS replies reuse one sample.
    latency: float = 0.0
    hold: int = 0
    status_period: float = 0.05
    status_jitter: float = 0.0
    # Actuator response.  Gazebo's MecanumDrive applies a Twist instantly.
    lag_tau: float = 0.0
    deadband: float = 0.0
    # Calibration takes real time on the board.
    cal_seconds: float = 0.4
    seed: int = 0

    def validated(self):
        if len(self.wheel_scale) != WHEELS or len(self.wheel_bias) != WHEELS:
            raise ValueError('wheel_scale and wheel_bias need four entries')
        if not all(0.5 <= s <= 1.5 for s in self.wheel_scale):
            raise ValueError('wheel_scale outside 0.5..1.5')
        if not 0.0 <= self.slip <= 0.9:
            raise ValueError('slip outside 0..0.9')
        if self.quantum < 0 or self.noise_sigma < 0 or self.latency < 0:
            raise ValueError('quantum, noise_sigma and latency must be >= 0')
        if self.hold < 0 or self.lag_tau < 0 or self.deadband < 0:
            raise ValueError('hold, lag_tau and deadband must be >= 0')
        if not 0.0 <= self.status_jitter < self.status_period:
            raise ValueError('status_jitter must be below status_period')
        return self

    @classmethod
    def uniform_error(cls, scale=1.0, spread=0.0, **kwargs):
        """Same nominal scale on every wheel, with a per-wheel spread."""
        values = spread_scale(scale, spread)
        return cls(wheel_scale=values, **kwargs).validated()


def spread_scale(scale=1.0, spread=0.0):
    """Four wheel scales around ``scale``; spread 0.05 = -7.5%..+7.5%."""
    return tuple(scale * (1.0 + (index - 1.5) * spread) for index in range(WHEELS))


@dataclass
class Nvs:
    """What survives a power cycle (and what a full reflash wipes)."""

    path: str = ''
    mask: int = 0
    angle: float = SETTLED_DOWN

    def load(self):
        if not self.path or not os.path.exists(self.path):
            return self
        try:
            data = json.loads(open(self.path, encoding='utf-8').read())
            self.mask = int(data.get('calibrated_mask', 0)) & 0b1111
            self.angle = float(data.get('angle', SETTLED_DOWN))
        except (OSError, ValueError, TypeError):
            self.mask = 0
        return self

    def save(self):
        if not self.path:
            return
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        with open(self.path, 'w', encoding='utf-8') as stream:
            json.dump({'calibrated_mask': self.mask, 'angle': self.angle}, stream)

    def wipe(self):
        self.mask = 0
        if self.path and os.path.exists(self.path):
            os.unlink(self.path)

    @property
    def calibrated(self):
        return self.mask == 0b1111


class BoardModel:
    """Deterministic v8 board state machine.

    :meth:`feed` handles one received line and returns the lines to write
    back; :meth:`step` advances plant sampling, actuator lag and timers.
    """

    def __init__(self, metrology: Metrology | None = None, nvs: Nvs | None = None,
                 enabled_mask: int | None = None):
        self.metrology = (metrology or Metrology()).validated()
        self.nvs = (nvs or Nvs()).load()
        if enabled_mask is not None:
            self.nvs.mask = enabled_mask & 0b1111
        self.rng = random.Random(self.metrology.seed)
        self.enabled = False
        self.inhibited = False
        self.stop_acknowledged = False
        self.booted = False
        self.motor_fault = 0
        self.fault_wheel = 0
        self.calibrating = 0
        self.lift_state = 0
        self.lift_fault = 0
        self.angle = float(self.nvs.angle)
        self.lift_until = 0.0
        self.lift_target = None
        self.last_velocity_at = -1e9
        self.target = (0.0, 0.0, 0.0)
        self.actuated = (0.0, 0.0, 0.0)
        self.true_wheels = (0.0,) * WHEELS
        self.samples = []          # [(t, reported wheels)] when latency > 0
        self.latest = (0.0,) * WHEELS
        self.last_reported = (0.0,) * WHEELS
        self.status_requests = 0
        self.next_status_at = 0.0
        self.pending = []          # [(due, line)]
        self.cal_due = {}
        self.cal_queue = []
        self.save_after_cal = False
        self.drops = False

    # ---------------------------------------------------------------- output
    def boot(self):
        if self.booted:
            return ()
        self.booted = True
        return (READY_LINE,)

    def status_due(self, now):
        return now >= self.next_status_at

    def poll(self, now):
        """Timed lines: delayed CAL_RESULT, lift settling."""
        out = []
        if self.lift_target is not None and now >= self.lift_until:
            self.angle = float(self.lift_target)
            self.nvs.angle = self.angle
            self.nvs.save()
            self.lift_state = {SETTLED_DOWN: 1, SETTLED_UP: 3}.get(self.angle, 5)
            self.lift_target = None
        for due, line in list(self.pending):
            if now >= due:
                self.pending.remove((due, line))
                out.append(line)
        for wheel, due in list(self.cal_due.items()):
            if now >= due:
                del self.cal_due[wheel]
                self.nvs.mask |= 1 << (wheel - 1)
                self.calibrating = 0
                out.append(f'CAL_RESULT,{wheel},OK,{self.nvs.mask}')
                self._next_calibration(now)
        return tuple(out)

    def request_calibration(self, now):
        """Queue all four wheels, then persist - the one-shot SIL entrypoint."""
        if self.enabled or any(abs(w) > 0.01 for w in self.true_wheels):
            return False
        self.cal_queue = [1, 2, 3, 4]
        self.save_after_cal = True
        self._next_calibration(now)
        return True

    def _next_calibration(self, now):
        if self.cal_queue:
            wheel = self.cal_queue.pop(0)
            self.calibrating = 1
            self.cal_due[wheel] = now + self.metrology.cal_seconds
        elif self.save_after_cal:
            self.save_after_cal = False
            self.nvs.save()

    # ----------------------------------------------------------------- input
    def feed(self, line, now):
        parts = [p for p in line.strip().split(',') if p != '']
        if not parts:
            return ()
        name = parts[0]
        if name == 'STOP':
            self.enabled = False
            self.stop_acknowledged = True
            self.target = (0.0, 0.0, 0.0)
            return ('OK,STOP',)
        if not self.stop_acknowledged:
            return ()
        if name == 'STATUS':
            return self.status_reply(now)
        if name == 'E':
            requested = len(parts) > 1 and parts[1] == '1'
            ready = (self.nvs.calibrated and not self.motor_fault
                     and not self.calibrating and not self.lift_fault
                     and now >= self.lift_until
                     and self.lift_state not in (2, 4, 7, 8))
            self.enabled = requested and ready
            self.last_velocity_at = now
            if not self.enabled:
                self.target = (0.0, 0.0, 0.0)
            return ('OK,E',)
        if name == 'V':
            if not self.enabled:
                return ('ERR,NOT_ENABLED',)
            try:
                values = tuple(float(p) for p in parts[1:4])
            except ValueError:
                return ('ERR,BAD_ARGUMENT',)
            if len(values) != 3 or not all(math.isfinite(v) for v in values):
                return ('ERR,BAD_ARGUMENT',)
            self.target = values
            self.last_velocity_at = now
            return ('OK,V',)
        if name == 'A':
            if not self.enabled or self.motor_fault or self.calibrating:
                return ('ERR,NOT_ENABLED',)
            try:
                angle = int(float(parts[1]))
            except (IndexError, ValueError):
                return ('ERR,BAD_ARGUMENT',)
            if not 0 <= angle <= MAX_ANGLE:
                return ('ERR,BAD_ARGUMENT',)
            self.enabled = False
            self.target = (0.0, 0.0, 0.0)
            self.lift_target = angle
            self.lift_state = 7
            self.lift_until = now + 0.2 + abs(angle - self.angle) / 45.0
            return ('OK,A',)
        if name == 'CAL':
            if self.enabled or any(abs(w) > 0.01 for w in self.true_wheels):
                return ('ERR,BUSY',)
            try:
                wheel = int(parts[1])
            except (IndexError, ValueError):
                return ('ERR,BAD_ARGUMENT',)
            if not 1 <= wheel <= WHEELS:
                return ('ERR,BAD_ARGUMENT',)
            self.calibrating = 1
            self.cal_due[wheel] = now + self.metrology.cal_seconds
            return ('OK,CAL_STARTED',)
        if name == 'SAVE_CAL':
            if self.calibrating:
                return ('ERR,BUSY',)
            self.nvs.save()
            return ('OK,SAVE_CAL',)
        # Unknown lines are ignored: the production bridge raises on any
        # ERR,<something else>, which would drop the link for no reason.
        return ()

    def status_reply(self, now):
        self.status_requests += 1
        if self.metrology.hold and (self.status_requests - 1) % (self.metrology.hold + 1):
            wheels = self.last_reported
        else:
            wheels = self.reported_wheels(now)
            self.last_reported = wheels
        status = 'STATUS,{},{},{},{},{:.1f}'.format(
            int(self.enabled), int(self.inhibited), self.lift_state,
            self.lift_fault, self.angle)
        motor = ('MOTOR,{},{},{},{},1,1,-1,-1,'.format(
            self.motor_fault, self.fault_wheel, self.nvs.mask, self.calibrating)
            + ','.join('{:.5f}'.format(w) for w in wheels))
        jitter = self.rng.uniform(-1, 1) * self.metrology.status_jitter
        self.next_status_at = now + self.metrology.status_period + jitter
        return (status, motor)

    # ------------------------------------------------------------- metrology
    def reported_wheels(self, now):
        """Wheels as the firmware would report them right now."""
        if self.metrology.latency > 0.0 and self.samples:
            horizon = now - self.metrology.latency
            picked = self.samples[0][1]
            while self.samples and self.samples[0][0] <= horizon:
                picked = self.samples.pop(0)[1]
            return picked
        return self.latest

    def sample(self, plant_velocity, now):
        """Latch one wheel sample from the plant's true body velocity."""
        vx, vy, wz = plant_velocity
        true = body_to_wheels(vx, vy, wz)
        self.true_wheels = true
        slip = self.metrology.slip
        reported = []
        for index, value in enumerate(true):
            value = value * self.metrology.wheel_scale[index]
            value += self.metrology.wheel_bias[index]
            if slip > 0.0:
                value /= max(1e-3, 1.0 - slip)
            if self.metrology.quantum > 0.0:
                value = round(value / self.metrology.quantum) * self.metrology.quantum
            if self.metrology.noise_sigma > 0.0:
                value += self.rng.gauss(0.0, self.metrology.noise_sigma)
            reported.append(value)
        wheels = tuple(reported)
        if self.metrology.latency > 0.0:
            self.samples.append((now, wheels))
            if len(self.samples) > 2000:
                self.samples.pop(0)
        else:
            self.latest = wheels
        return wheels

    def step(self, plant_velocity, dt, now):
        """Advance actuator lag and the command watchdog."""
        target = self.target
        if now - self.last_velocity_at > 0.15:
            target = (0.0, 0.0, 0.0)
        if self.metrology.deadband > 0.0 and abs(target[0]) < self.metrology.deadband:
            target = (0.0, target[1], target[2])
        if self.metrology.lag_tau <= 0.0 or dt <= 0.0:
            self.actuated = target
        else:
            alpha = 1.0 - math.exp(-dt / self.metrology.lag_tau)
            self.actuated = tuple(a + (t - a) * alpha
                                  for a, t in zip(self.actuated, target))
        self.sample(plant_velocity, now)
        return self.actuated
