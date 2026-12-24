"""One simulated get-up attempt. Keep the fall in the episode outcome."""

import json

import numpy as np

from .. import ROOT


class Recovery:
    def __init__(self):
        self.frames = np.array(json.loads((ROOT / "model/v07/rise.json").read_text()))
        if self.frames.shape != (4, 5) or not np.isfinite(self.frames).all():
            raise ValueError("Invalid get-up sequence")
        self.roll = np.array(json.loads((ROOT / "model/v16/roll.json").read_text()))
        if self.roll.shape != (6, 14) or not np.isfinite(self.roll).all():
            raise ValueError("Invalid roll sequence")
        self.elapsed = 0
        self.rolled = False
        self.result = ""

    def step(self, sim, home):
        if self.result:
            return
        q = home.copy()
        # After rolling onto the front, wait for a fresh stationary IMU
        # measurement before the rise. Never attempt a second roll.
        tick = self.elapsed - (234 if self.rolled else 0)
        if tick == 90:
            d = sim.data
            x, y, z = d.sensor("accel").data
            still = abs(x) <= 1.5 and abs(z) <= 2 and np.linalg.norm(d.sensor("gyro").data) <= 0.3
            if still and y < -8.9 and not self.rolled:
                self.rolled = True
                tick -= 234
            elif not (still and y > 8.9):
                self.result = "Unsupported fall"
                return
        if tick < 0:
            q[:14] += self.roll[(self.elapsed - 90) // 24]
        elif 90 <= tick < 158:
            row = self.frames[(tick - 90) // 17]
            q[2:5] += row[:3]
            q[7:10] -= row[:3]
            q[10:12] += row[3:]
        sim.step_targets(np.clip(q, *sim.motors.bounds.T))
        self.elapsed += 1
        if tick == 299:
            d = sim.data
            upright = (
                d.sensor("accel").data[2] > 9.4
                and np.linalg.norm(d.sensor("gyro").data) < 0.12
                and min(d.sensordata[-2:]) > 1
            )
            self.result = "Recovered after fall" if upright else "Recovery failed"
