"""One fixed-step trial. Only simulation ticks drive the controller and recording."""

from math import atan2, degrees

import numpy as np

from ..c10 import PROFILE, bench_sim
from ..desk import Desk
from ..media import Cameras
from ..walking import PERIOD, SETTLE, Gait
from .explore import MOBILE, Explorer
from .office import office_sim
from .patrol import Patrol
from .policy import WEIGHTS, Walker
from .recovery import Recovery
from .rover import Rover
from .vision import SAMPLE_COLOR, VISION, Tracker, move_props

WALK = 20 * PERIOD
END = SETTLE + WALK + 150
MODES = ("observe", "gait", *WEIGHTS)
SCENARIOS = ("office", *VISION, *MOBILE)


class Trial:
    def __init__(self, mode, networks, *, speed=0.1, delay=20, live=False):
        if (
            mode not in (*MODES, *SCENARIOS)
            or speed not in (0, 0.1, 0.2)
            or delay not in (16, 20, 24)
        ):
            raise ValueError("Invalid trial settings")
        if live and mode not in ("observe", *SCENARIOS):
            raise ValueError("Use a standing desk or an office episode for live mode")
        self.mode = mode
        self.presented = False
        self.sample_color = SAMPLE_COLOR
        self.live = live
        self.duration = {"office": 6000, "observe": 0 if live else 1200}.get(mode, END)
        if mode in MOBILE:
            self.duration = 0 if live and mode in ("neural", "rover") else 6000
        if mode in VISION:
            self.duration = 1400
        self.speed = speed if mode in WEIGHTS else 0
        self.delay = delay
        self.tick = self.quiet = self.limits = 0
        self.tilt = self.peak = 0
        self.result = ""
        self.recovery = None
        self.phase = "Ready"
        self.sim = s = (
            office_sim(delay=delay, mode=mode)
            if mode in SCENARIOS
            else bench_sim(targets=True, delay_ms=delay)
        )
        self.eye = Cameras(s)
        self.home = s.controller.target.copy()
        self.start = s.data.qpos[:2].copy()
        self.walker = Walker(s, networks[mode]) if mode in WEIGHTS else None
        self.gait = None if mode in ("neural", "rover") else Gait.load(PROFILE)
        self.patrol = self.tracker = self.explorer = None
        if mode == "office":
            s.watch_contacts = True
            self.patrol = Patrol(self.gait, self.home)
        elif mode in MOBILE:
            s.watch_contacts = True
            self.explorer = (Rover if mode == "rover" else Explorer)(
                mode, self.home, self.gait, s.model.camera("head_camera").fovy[0], sim=s
            )
            if mode == "follow":
                move_props(s, mode, 0)
        elif mode in VISION:
            self.tracker = Tracker(
                self.home, mode == "select", s.model.camera("head_camera").fovy[0]
            )
            move_props(s, mode, 0)
        elif mode == "observe":
            s.desk = Desk(self.eye)
        else:
            # A distant calibration card gives the eye a landmark beyond the test lane.
            s.model.geom_pos[s.model.geom_group == 1, 1] -= 2.8
            s.reset()
            s.autonomous = False

    def close(self):
        if self.explorer:
            self.explorer.close()
        self.eye.close()

    def step(self, on_inference):
        s = self.sim
        d = s.data
        k = self.tick - SETTLE
        if self.result:
            return
        if self.recovery:
            self.phase = "Get up"
            self.recovery.step(s, self.home)
        elif s.desk:
            if not self.live and self.tick in (300, 780):
                s.desk.event("move_ball")
            s.advance()
            self.phase = s.desk.pet.attention
        elif self.tracker:
            move_props(s, self.mode, self.tick / 100)
            if self.tick % 10 == 0:
                self.tracker.observe(
                    self.eye.pixels("head_camera"), d.qpos[s.qaddr], self.tick / 100
                )
            s.step_targets(self.tracker.targets())
            self.phase = self.tracker.phase
        elif k < 0:
            if self.walker:
                s.advance()
            else:
                s.step_targets(self.home)
            self.phase = "Ready"
            self.start = d.qpos[:2].copy()
        elif self.explorer:
            if self.mode == "follow":
                move_props(s, self.mode, k / 100)
            remaining = self.duration - self.tick if self.duration else None
            self.explorer.step(s, self.eye, remaining)
            self.phase = self.explorer.phase
        elif self.patrol:
            s.step_targets(self.patrol.targets(s, self.duration - self.tick))
            self.phase = self.patrol.phase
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
        if self.recovery:
            self.result = "Office contact" if s.environment_contact else self.recovery.result
        elif self.tilt > 45 or d.qpos[2] < 0.075:
            if self.mode == "rover" and self.live and not s.environment_contact:
                self.recovery = Recovery()
            else:
                self.result = "Balance limit"
        elif s.environment_contact:
            self.result = "Office contact"
        elif self.tick == self.duration:
            if s.desk or self.tracker:
                self.result = "Complete"
            else:
                self.result = "Settled" if self.quiet >= 15 else "Still moving"

    def focus(self):
        if self.explorer and self.explorer.discovery:
            return self.explorer.discovery.focus(self.explorer.tick)
        if self.explorer and self.explorer.tracker:
            return self.explorer.tracker.metrics()
        return (
            self.tracker.metrics()
            if self.tracker
            else {
                "object": "",
                "visible": False,
                "acquisitions": 0,
                "coverage_pct": 0,
                "error_deg": -1,
                "mean_error_deg": -1,
            }
        )

    def state(self):
        s = self.sim
        d = s.data
        x, y = d.qpos[:2] - self.start
        rot = d.body("trunk").xmat
        if self.explorer:
            details = {**self.focus(), **self.explorer.state()}
            if self.explorer.discovery:
                details.update(presented=self.presented, sample_color=self.sample_color)
        elif self.patrol or self.tracker:
            details = {"turns": self.patrol.turns if self.patrol else 0, **self.focus()}
        else:
            details = {
                "command_m_s": self.speed if SETTLE <= self.tick < SETTLE + WALK else 0,
                "request_m_s": self.speed,
            }
        return {
            "model": "v01",
            "mode": self.mode,
            "phase": self.phase,
            "result": self.result,
            "time_s": self.tick / 100,
            "duration_s": self.duration / 100,
            **details,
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
