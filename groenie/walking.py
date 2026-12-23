"""Experimental, simulation-only C09 gait and instrumented flat-floor trials."""

import json
from dataclasses import dataclass
from math import acos, atan2, cos, degrees, hypot, sin, sqrt, tau

import numpy as np

from . import ROOT
from .firmware import TICK

PROFILE = ROOT / "model/mujoco/walk-c09.json"

# One cycle is a left and a right step. Ramp over the first and last half-cycle.
PERIOD = 48
SETTLE = 30
STOP = 75
# Same C09 sagittal projection as firmware/controller.cpp, in millimeters.
LINK = 42
Y = 22.366 - 18.3819
Z = sqrt(LINK**2 - 22.366**2) + sqrt(LINK**2 - 18.3819**2)
BEND = acos(hypot(Z, Y) / (2 * LINK))
ANGLE = atan2(Y, Z)


@dataclass(frozen=True)
class Gait:
    travel_mm: float = 10
    lift_mm: float = 6
    bank_cos: float = 0
    bank_sin: float = 0
    lag: float = 0
    lean: float = 0
    crouch_mm: float = 2
    offset_mm: float = 0
    yaw: float = 0

    @classmethod
    def load(cls, path=PROFILE):
        return cls(**json.loads(path.read_text()))

    def targets(self, home, tick, duration, *, travel=None):
        """Generate mirrored leg angles. The head and jaw keep their HOME targets."""
        q = home.copy()
        if tick <= 0 or tick >= duration:
            return q
        k = min(1, 2 * min(tick, duration - tick) / PERIOD)
        amplitude = k * k * (3 - 2 * k)
        phase = tau * (tick % PERIOD) / PERIOD
        bank = amplitude * (self.bank_cos * cos(phase) + self.bank_sin * sin(phase))
        for i, side in ((0, 1), (5, -1)):
            swing = max(0, -side * sin(phase - self.lag)) ** 2
            stride = self.travel_mm if travel is None else travel[i // 5]
            y = Y + amplitude * (self.offset_mm - side * stride * cos(phase))
            z = Z - amplitude * (self.crouch_mm + self.lift_mm * swing) - side * 17.5 * sin(bank)
            bend = acos(hypot(z, y) / (2 * LINK)) - BEND
            angle = atan2(y, z) - ANGLE
            q[i] += amplitude * self.yaw * sin(phase)
            q[i + 1] += bank
            q[i + 2] += side * (bend + angle - amplitude * self.lean)
            q[i + 3] += side * 2 * bend
            q[i + 4] += side * (bend - angle)
        return q


@dataclass(frozen=True)
class Trial:
    command_s: float
    forward_m: float
    lateral_m: float
    heading_deg: float
    max_tilt_deg: float
    steps: int
    flight_fraction: float
    peak_load_n: float
    max_rate: float
    min_bus_v: float
    settled: bool
    fell: bool

    @property
    def progress_per_second(self):
        return self.forward_m / self.command_s


class Foot:
    """Count landings only after the entire sole cleared the floor and moved forward."""

    def __init__(self, sim, name):
        self.geom = sim.data.geom(name + "_sole")
        self.size = sim.model.geom(name + "_sole").size
        self.load = sim.data.sensor(name + "_load").data
        self.air = 0
        self.start = self.geom.xpos[1]
        self.clearance = 0

    def landed(self):
        self.clearance = self.geom.xpos[2] - np.abs(self.geom.xmat[6:]) @ self.size
        y = self.geom.xpos[1]
        if self.load[0] > 1:
            step = self.air >= 3 and self.start - y > 0.008
            self.air = 0
            self.start = y
            return step
        if self.air < 3:
            self.air = self.air + 1 if self.clearance > 0.0015 else 0
        return False


def trial(sim, gait, cycles, on_tick=None):
    if cycles < 2:
        raise ValueError("At least two gait cycles are needed")
    if sim.motors is None:
        raise ValueError("Walking trials require the XL330 drive model")
    sim.reset()
    home = sim.controller.target.copy()
    d = sim.data
    start = d.qpos[:2].copy()
    feet = [Foot(sim, name) for name in ("left", "right")]
    duration = PERIOD * cycles
    lowest_vertical = 1.0
    peak = rate = 0.0
    voltage = sim.motors.config.voltage
    steps = flight = 0
    last = -1
    quiet_ticks = 0
    fell = False
    trunk = d.body("trunk")
    for tick in range(-SETTLE, duration + STOP):
        target = gait.targets(home, tick, duration)
        rate = max(rate, float(np.max(np.abs(target - sim.controller.target))) / TICK)
        sim.step_targets(target)
        if tick == -1:
            start = d.qpos[:2].copy()
        for i, foot in enumerate(feet):
            if foot.landed() and i != last:
                steps += 1
                last = i
        left, right = (foot.load[0] for foot in feet)
        peak = max(peak, left, right)
        if 0 <= tick < duration and left < 0.1 and right < 0.1:
            flight += 1
        voltage = min(voltage, sim.motors.voltage)
        lowest_vertical = min(lowest_vertical, trunk.xmat[8])
        if tick >= duration:
            quiet = (
                min(left, right) > 1
                and np.linalg.norm(d.qvel[:3]) < 0.01
                and np.linalg.norm(d.qvel[3:6]) < 0.1
            )
            quiet_ticks = quiet_ticks + 1 if quiet else 0
        if on_tick:
            on_tick(tick, sim, feet, steps)
        if lowest_vertical < 0.90 or d.qpos[2] < 0.085:
            fell = True
            break
    x, y = d.qpos[:2] - start
    heading = atan2(trunk.xmat[3], trunk.xmat[0])
    return Trial(
        command_s=duration * TICK,
        forward_m=float(-y),
        lateral_m=float(x),
        heading_deg=degrees(heading),
        max_tilt_deg=degrees(acos(lowest_vertical)),
        steps=steps,
        flight_fraction=flight / duration,
        peak_load_n=float(peak),
        max_rate=rate,
        min_bus_v=float(voltage),
        settled=quiet_ticks >= 15,
        fell=fell,
    )
