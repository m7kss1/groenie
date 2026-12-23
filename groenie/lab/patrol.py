"""Sensor-driven v01 office patrol. Ground-truth poses are used only for scoring."""

from dataclasses import replace
from math import degrees

import numpy as np

from ..firmware import TICK
from ..navigation import choose_turn, obstacle
from ..walking import PERIOD, STOP


def office_gait(gait):
    """Raise the swing foot and shift its timing relative to the weight transfer."""
    return replace(gait, lift_mm=7.8, bank_sin=0.076, lag=0.19, yaw=-0.045)


class Patrol:
    def __init__(self, gait, home):
        self.home = home
        self.turn_gait = gait
        self.gait = office_gait(gait)
        self.phase = "Walk"
        self.elapsed = self.turns = 0
        self.end = None
        self.direction = 0
        self.yaw = 0

    def change(self, phase, end=None):
        self.phase = phase
        self.elapsed = 0
        self.end = end

    def turn(self, scan):
        self.direction = choose_turn(scan)
        if not self.direction:
            self.change("No range", STOP)
            return
        self.yaw = 0
        self.legs = [
            replace(self.turn_gait, travel_mm=self.direction * d, yaw=-0.03) for d in (6, -6)
        ]
        self.change("Turn left" if self.direction == 1 else "Turn right", 28 * PERIOD)

    def targets(self, sim, remaining):
        if self.elapsed == self.end:
            if self.phase == "Brake":
                self.change("Check", STOP)
            elif self.phase.startswith("Turn"):
                self.turns += 1
                self.change("Recheck", STOP)
            elif self.phase in ("Check", "Recheck", "No range"):
                scan = sim.tof()
                if self.phase == "Check" or obstacle(scan):
                    self.turn(scan)
                else:
                    self.change("Walk")
        if (
            remaining <= STOP + PERIOD
            and self.phase not in ("Walk", "Brake")
            and not self.phase.startswith("Turn")
        ):
            self.change("Rest")
        if self.phase == "Walk" and self.elapsed % 10 == 0:
            scan = sim.tof()
            if (
                np.any((scan > 0) & (scan < 0.35))
                or obstacle(scan)
                or remaining <= STOP + 2 * PERIOD
            ):
                self.change_from_walk(remaining)
        k = self.elapsed
        self.elapsed += 1
        if self.phase in ("Walk", "Brake"):
            q = self.gait.targets(self.home, k, self.end or k + PERIOD)
            q[11] += 0.2 * min(1, k / 35, ((self.end or k + 35) - k) / 35)
            return q
        if self.phase.startswith("Turn"):
            self.yaw += degrees(float(sim.data.sensor("gyro").data[2])) * TICK
            if self.direction * self.yaw >= 68 or remaining <= STOP + PERIOD // 2:
                self.end = min(self.end, k + PERIOD // 2)
            q = self.legs[0].targets(self.home, k, self.end)
            q[5:10] = self.legs[1].targets(self.home, k, self.end)[5:10]
            return q
        return self.home

    def change_from_walk(self, remaining):
        self.end = min(
            self.elapsed + remaining - STOP, (self.elapsed // PERIOD + 1) * PERIOD + PERIOD // 2
        )
        self.phase = "Brake"
