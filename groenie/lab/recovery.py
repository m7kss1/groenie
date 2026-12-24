"""One simulated get-up attempt. Keep the fall in the episode outcome."""

import json

import numpy as np

from .. import ROOT


class Recovery:
    def __init__(self):
        self.frames = np.array(json.loads((ROOT / "model/v07/rise.json").read_text()))
        if self.frames.shape != (4, 5) or not np.isfinite(self.frames).all():
            raise ValueError("Invalid get-up sequence")
        self.elapsed = 0
        self.result = ""

    def step(self, sim, home):
        if self.result:
            return
        q = home.copy()
        if self.elapsed == 90:
            d = sim.data
            x, y, z = d.sensor("accel").data
            if abs(x) > 1.5 or y < 8.9 or abs(z) > 2 or np.linalg.norm(d.sensor("gyro").data) > 0.3:
                self.result = "Unsupported fall"
                return
        if 90 <= self.elapsed < 158:
            row = self.frames[(self.elapsed - 90) // 17]
            q[2:5] += row[:3]
            q[7:10] -= row[:3]
            q[10:12] += row[3:]
        sim.step_targets(np.clip(q, *sim.motors.bounds.T))
        self.elapsed += 1
        if self.elapsed == 300:
            d = sim.data
            upright = (
                d.sensor("accel").data[2] > 9.4
                and np.linalg.norm(d.sensor("gyro").data) < 0.12
                and min(d.sensordata[-2:]) > 1
            )
            self.result = "Recovered after fall" if upright else "Recovery failed"
