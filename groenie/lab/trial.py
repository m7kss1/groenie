"""One fixed-step trial. Only simulation ticks drive the controller and recording."""

from math import atan2, degrees

import numpy as np

from ..c10 import PROFILE, bench_sim
from ..desk import Desk
from ..media import Cameras
from ..walking import PERIOD, SETTLE, Gait
from .policy import WEIGHTS, Walker

WALK = 20 * PERIOD
END = SETTLE + WALK + 150
MODES = ("observe", "gait", *WEIGHTS)


class Trial:
    def __init__(self, mode, networks, *, speed=0.1, delay=20, live=False):
        if mode not in MODES or speed not in (0, 0.1, 0.2) or delay not in (16, 20, 24):
            raise ValueError("Invalid trial settings")
        if live and mode != "observe":
            raise ValueError("Only a standing desk can run indefinitely")
        self.mode = mode
        self.live = live
        self.duration = 0 if live else 1200 if mode == "observe" else END
        self.speed = speed if mode in WEIGHTS else 0
        self.delay = delay
        self.tick = self.quiet = self.limits = 0
        self.tilt = self.peak = 0
        self.result = ""
        self.phase = "Ready"
        self.sim = s = bench_sim(targets=True, delay_ms=delay)
        self.eye = Cameras(s)
        self.home = s.controller.target.copy()
        self.start = s.data.qpos[:2].copy()
        self.walker = Walker(s, networks[mode]) if mode in WEIGHTS else None
        self.gait = Gait.load(PROFILE)
        if mode == "observe":
            s.desk = Desk(self.eye)
        else:
            # A distant calibration card gives the eye a landmark beyond the test lane.
            s.model.geom_pos[s.model.geom_group == 1, 1] -= 2.8
            s.reset()
            s.autonomous = False

    def close(self):
        self.eye.close()

    def step(self, on_inference):
        s = self.sim
        d = s.data
        k = self.tick - SETTLE
        if self.result:
            return
        if s.desk:
            if not self.live and self.tick in (300, 780):
                s.desk.event("move_ball")
            s.advance()
            self.phase = s.desk.pet.attention
        elif k < 0:
            if self.walker:
                s.advance()
            else:
                s.step_targets(self.home)
            self.phase = "Ready"
            self.start = d.qpos[:2].copy()
        else:
            self.phase = "Walking" if k < WALK else "Stopping"
            if self.walker:
                speed = self.speed if k < WALK else 0.0
                if not speed:
                    self.phase = "Stopping" if self.speed else "Standing"
                if k % 2 == 0:
                    self.target = self.walker.infer(speed)
                    on_inference(self)
            else:
                self.target = self.gait.targets(self.home, k, WALK)
            s.step_targets(self.target)
        self.tick += 1
        self.tilt = float(degrees(np.arccos(np.clip(d.body("trunk").xmat[8], -1, 1))))
        self.peak = max(self.peak, self.tilt)
        lo, hi = s.motors.bounds.T
        self.limits += int(np.any((s.controller.target < lo) | (s.controller.target > hi)))
        still = (
            min(d.sensordata[-2:]) > 1
            and np.linalg.norm(d.qvel[:3]) < 0.01
            and np.linalg.norm(d.qvel[3:6]) < 0.1
        )
        self.quiet = self.quiet + 1 if still else 0
        if self.tilt > 45 or d.qpos[2] < 0.075:
            self.result = "Balance limit"
        elif self.tick == self.duration:
            if s.desk:
                self.result = "Complete"
            else:
                self.result = "Settled" if self.quiet >= 15 else "Still moving"

    def state(self):
        s = self.sim
        d = s.data
        x, y = d.qpos[:2] - self.start
        rot = d.body("trunk").xmat
        return {
            "mode": self.mode,
            "phase": self.phase,
            "result": self.result,
            "time_s": self.tick / 100,
            "duration_s": self.duration / 100,
            "command_m_s": self.speed if SETTLE <= self.tick < SETTLE + WALK else 0,
            "request_m_s": self.speed,
            "delay_ms": self.delay,
            "forward_m": round(float(-y), 5),
            "left_m": round(float(x), 5),
            "heading_deg": round(degrees(atan2(-rot[1], rot[4])), 2),
            "tilt_deg": round(self.tilt, 2),
            "peak_deg": round(self.peak, 2),
            "left_N": round(float(d.sensor("left_load").data[0]), 3),
            "right_N": round(float(d.sensor("right_load").data[0]), 3),
            "bus_V": round(float(s.motors.voltage), 3),
            "limit_ticks": self.limits,
        }
