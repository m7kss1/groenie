"""One fixed-step trial. Only simulation ticks drive the controller and recording."""

from math import atan2, degrees

import numpy as np

from ..media import Cameras
from ..model import PROFILE
from ..sil import Trip, VirtualBoard
from ..walking import SETTLE, Gait
from .explore import MOBILE, Explorer
from .office import office_sim, validate_seed
from .patrol import Patrol
from .recovery import Recovery
from .rover import Rover
from .scenarios import CATALOG, GUIDED
from .survey import Survey
from .vision import SAMPLE_COLOR, VISION, Tracker, move_props

SCENARIOS = tuple(CATALOG)


class Trial:
    def __init__(self, mode, *, delay=20, live=False, seed=None, sil=False):
        if mode not in SCENARIOS or delay not in (16, 20, 24):
            raise ValueError("Invalid trial settings")
        validate_seed(seed)
        if seed is not None and mode != "rover":
            raise ValueError("Floor plans are available in Free roam")
        self.seed = seed
        self.survey = None
        self.scenario = mode
        self.challenge = GUIDED[mode]() if mode in GUIDED else None
        if self.challenge:
            mode = "rover"
        if sil and (mode != "rover" or live):
            raise ValueError("SIL requires a recorded Rover scenario")
        self.mode = mode
        self.visual_mode = "person" if self.scenario == "person" else mode
        self.presented = False
        self.sample_color = SAMPLE_COLOR
        self.live = live
        self.duration = CATALOG[self.scenario].seconds * 100
        if live and self.scenario in ("rover", "neural"):
            self.duration = 0
        self.delay = delay
        self.tick = self.quiet = self.limits = 0
        self.tilt = self.peak = 0
        self.result = ""
        self.recovery = None
        self.phase = "Ready"
        self.sim = s = office_sim(delay=delay, mode=self.visual_mode, seed=seed)
        if self.visual_mode == "rover":
            self.survey = Survey(seed, s.data.qpos[:2])
        self.body = VirtualBoard(s) if sil else s
        self.eye = Cameras(s)
        self.home = s.controller.target.copy()
        self.start = s.data.qpos[:2].copy()
        self.gait = None if mode in ("neural", "rover") else Gait.load(PROFILE)
        self.patrol = self.tracker = self.explorer = None
        if mode == "office":
            s.watch_contacts = True
            self.patrol = Patrol(self.gait, self.home)
        elif mode in MOBILE:
            s.watch_contacts = True
            self.explorer = (Rover if mode == "rover" else Explorer)(
                mode, self.home, self.gait, s.model.camera("head_camera").fovy[0], sim=self.body
            )
            if self.scenario == "person":
                self.explorer.discovery.marker_trial = True
            if mode == "follow":
                move_props(s, mode, 0)
        elif mode in VISION:
            self.tracker = Tracker(
                self.home, mode == "select", s.model.camera("head_camera").fovy[0]
            )
            move_props(s, mode, 0)

    def close(self):
        if self.body is not self.sim:
            self.body.stop()
        if self.explorer:
            self.explorer.close()
        self.eye.close()

    def step(self):
        if self.body is self.sim:
            return self._step()
        if self.result:
            return
        try:
            if not self.tick:
                self.body.arm()
            self.body.read()
            self._step()
        except Trip as exc:
            self.result = f"Board stopped ({exc})"
        if self.result:
            self.body.stop()

    def _step(self):
        s = self.sim
        d = s.data
        k = self.tick - SETTLE
        if self.result:
            return
        if self.recovery:
            self.phase = "Get up"
            self.recovery.step(s, self.home)
        elif self.tracker:
            move_props(s, self.mode, self.tick / 100)
            if self.tick % 10 == 0:
                self.tracker.observe(
                    self.eye.pixels("head_camera"), d.qpos[s.qaddr], self.tick / 100
                )
            s.step_targets(self.tracker.targets())
            self.phase = self.tracker.phase
        elif k < 0:
            self.body.step_targets(self.home)
            self.phase = "Ready"
            self.start = d.qpos[:2].copy()
        elif self.explorer:
            if self.challenge:
                self.challenge.before(self)
            if self.mode == "follow":
                move_props(s, self.mode, k / 100)
            remaining = self.duration - self.tick if self.duration else None
            if self.survey and self.explorer.tick % 10 == 0:
                self.survey.observe(s, s.tof())
            self.explorer.step(self.body, self.eye, remaining)
            self.phase = self.explorer.phase
            if self.challenge:
                self.challenge.after(self)
        elif self.patrol:
            s.step_targets(self.patrol.targets(s, self.duration - self.tick))
            self.phase = self.patrol.phase
        self.tick += 1
        if self.survey:
            self.survey.update(self)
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
            if self.scenario == "rover" and self.live and not s.environment_contact:
                self.recovery = Recovery()
            else:
                self.result = "Balance limit"
        elif s.environment_contact:
            self.result = "Office contact"
        elif self.tick == self.duration:
            if self.challenge:
                self.result = "Pass" if self.challenge.passed() and self.quiet >= 15 else "Fail"
            elif self.tracker:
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
        else:
            details = {"turns": self.patrol.turns if self.patrol else 0, **self.focus()}
        return {
            "model": "v01",
            "mode": self.mode,
            "visual_mode": self.visual_mode,
            "scenario": self.scenario,
            **(self.challenge.state() if self.challenge else {}),
            "phase": self.phase,
            "result": self.result,
            "time_s": self.tick / 100,
            "duration_s": self.duration / 100,
            **details,
            **(
                {
                    "sil": True,
                    "board": self.body.port.fault,
                    "peak_cycle_us": self.body.port.peak_us,
                }
                if self.body is not s
                else {}
            ),
            **(
                {"floor_seed": self.seed if self.seed is not None else -1, **self.survey.state()}
                if self.survey
                else {}
            ),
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
