"""Office navigation from gyro, loads, joint encoders, depth and RGB only."""

import os
from collections import Counter
from math import cos, pi, sin

import mujoco as mj

from ..model import TEMPLATE
from ..navigation import choose_turn
from .advisor import Advisor
from .discovery import Discovery
from .neural import Navigator, NeuralWalk, body_observation
from .patrol import office_gait
from .stride import Stride, bound, weights
from .vision import Tracker

MOBILE = ("rover", "v02", "v03", "explore", "follow", "discover", "neural")


class Visits:
    """Estimate displacement from stance-foot kinematics without a world pose."""

    def __init__(self):
        self.x = self.y = 0.0
        self.last = self.feet = self.local = None
        self.cells = Counter()

    def cell(self, heading=0.0, distance=0.0):
        return (
            round((self.x + distance * sin(heading)) / 0.30),
            round((self.y - distance * cos(heading)) / 0.30),
        )

    def advance(self, attitude, joints, loads):
        # Reconstruct the two sole centres relative to a base at the origin.
        # The free base orientation comes from gyro integration, not qpos.
        if self.local is None:
            model = mj.MjModel.from_xml_path(str(TEMPLATE))
            self.local = mj.MjData(model)
            self.addresses = model.jnt_qposadr[model.actuator_trnid[:, 0]]
            self.local.qpos[:3] = 0.0
            self.solids = [model.geom(side + "_sole") for side in ("left", "right")]
        d = self.local
        d.qpos[3:7] = attitude
        d.qpos[self.addresses] = joints
        mj.mj_kinematics(d.model, d)
        feet = []
        for sole in self.solids:
            i = sole.bodyid[0]
            feet.append((d.xpos[i] + d.xmat[i].reshape(3, 3) @ sole.pos)[:2])
        if self.feet is not None and sum(loads) > 1.0:
            # Reject transfer impulses and integrate only a loaded stance foot.
            i = int(loads[1] > loads[0])
            if self.loads[i] > 1.0 and loads[i] > 1.0:
                dx, dy = self.feet[i] - feet[i]
                self.x += float(dx)
                self.y += float(dy)
        self.feet = feet
        self.loads = loads
        cell = self.cell()
        if self.last != cell:
            self.cells[cell] += 1
            self.last = cell

    def sides(self, heading):
        return tuple(
            sum(self.cells[self.cell(heading + sign * 1.35, d)] for d in (0.33, 0.63))
            for sign in (1, -1)
        )


class MotionLimits:
    """Bound office commands and allow the learned stop to complete on reversals."""

    def __init__(self):
        self.settle = 0

    def command(self, motor, speed, rate, yaw, pitch):
        motor.correct_gravity()
        if speed:
            rate = bound(rate, getattr(motor, "moving_turn_limit", 0.10))
        stopped = not (speed or rate)
        pivot = abs(motor.speed - speed) > 0.05 and (not speed or not motor.speed)
        if motor.power and (stopped or pivot or abs(motor.turn - rate) > 0.24):
            self.settle = 26
        if self.settle:
            if not motor.power:
                self.settle -= 1
            speed = rate = 0.0
        if speed or rate:
            # Tuck the heavy head closer to the body while moving.
            speed = min(speed, getattr(motor, "moving_speed_limit", 0.086))
            rate = bound(rate, getattr(motor, "pivot_limit", 0.16))
            yaw = bound(yaw, 0.16)
            pitch = max(0.075, min(0.22, pitch))
        elif motor.power:
            # Finish braking before accelerating the heavy camera toward a new goal.
            yaw = motor.head[1] - motor.home[12]
            pitch = motor.head[0] - motor.home[11]
        return speed, rate, yaw, pitch


class Explorer:
    """Walk, look around and favour new territory. No access to world poses."""

    def __init__(self, mode, home, gait, fovy, *, sim=None):
        self.mode = mode
        self.navigator = None
        if mode == "neural":
            self.motor = NeuralWalk(sim)
            self.navigator = Navigator()
            self.limits = MotionLimits()
        else:
            self.motor = Stride(home, office_gait(gait), None if mode == "v02" else weights())
        self.adaptive = mode in ("explore", "follow", "discover", "neural")
        self.tracker = Tracker(home, False, fovy) if mode == "follow" else None
        self.discovery = Discovery(fovy, home[11]) if mode in ("discover", "neural") else None
        self.advisor = (
            Advisor()
            if self.adaptive and not self.discovery and os.getenv("GROENIE_NVIDIA") == "1"
            else None
        )
        self.visits = Visits()
        self.tick = self.turns = self.walk_ticks = self.watch_ticks = 0
        self.phase = "Ready"
        self.direction = 0
        self.turn_goal = 0.0
        self.stop_until = 0
        self.next_look = 1050
        self.near = False
        self.clearance = 0.0
        self.yaw = 0.0
        self.pitch = 0.08
        self.watching = False
        self.speed = self.rate = 0.0
        self.scan = None
        self.applied = 0

    def close(self):
        if self.discovery:
            self.discovery.close()
        if self.advisor:
            self.advisor.close()

    def observe(self, sim, eye):
        self.scan = sim.tof()
        ranges = self.scan[self.scan > 0]
        self.clearance = float(ranges.min()) if ranges.size else 0.0
        self.near = self.clearance < (0.385 if self.near else 0.325)
        if self.discovery:
            self.discovery.observe(
                self.tick,
                eye.pixels("head_camera"),
                self.motor.heading,
                sim.read().position,
                self.clearance,
            )
        if self.tracker:
            self.tracker.observe(eye.pixels("head_camera"), sim.read().position, self.tick / 100)
        if self.advisor:
            self.advisor.update(
                self.tick,
                bool(self.tracker and self.tracker.visible),
                self.clearance < 0.445,
                self.visits.sides(self.motor.heading),
                lambda: eye.capture("head_camera", "JPEG"),
            )

    def choose(self):
        # Only break ties between viable directions. Depth always vetoes forward travel.
        turn = choose_turn(self.scan)
        if self.adaptive and turn:
            left, right = self.visits.sides(self.motor.heading)
            if left != right:
                turn = 1 if left < right else -1
            elif self.advisor and self.advisor.action in ("left", "right"):
                turn = 1 if self.advisor.action == "left" else -1
                self.applied += 1
        return turn

    def command(self):
        c = self.motor
        # A partial scan or an old model decision must never override a stop.
        if self.clearance <= 0:
            return "No range", 0.0, 0.0, 0.0, 0.16
        if self.direction:
            remaining = (self.turn_goal - c.heading) * self.direction
            if remaining > 0.045:
                rate = self.direction * min(0.22, 0.085 + 0.35 * remaining)
                return "Turn", 0.0, rate, 0.11 * self.direction, 0.13
            self.direction = 0
            self.turns += 1
            self.stop_until = self.tick + 60
        if self.tick < self.stop_until:
            return "Check", 0.0, 0.0, 0.0, 0.18
        tr = self.tracker
        if tr and tr.visible:
            # Avoid feeding the stride-frequency oscillation of the body back
            # through the heavy camera assembly.
            self.yaw += 0.045 * (float(tr.goal[12]) - self.yaw)
            self.pitch += 0.025 * (float(tr.goal[11] - tr.home[11]) + c.pitch - self.pitch)
            yaw = bound(self.yaw, 0.42 if c.power else 0.75)
            pitch = bound(self.pitch, 0.17 if c.power else 0.34)
            advice = self.advisor
            self.watching = self.clearance < (0.62 if self.watching else 0.435)
            watch = self.watching
            if advice and advice.scene == "ball" and advice.action in ("watch", "approach"):
                watch = watch or advice.action == "watch"
                self.applied += 1
            if watch:
                self.watch_ticks += 1
                return "Watch", 0.0, 0.0, yaw, pitch
            self.walk_ticks += 1
            pace = 0.090 if advice and advice.action == "approach" else 0.082
            return (
                "Approach",
                min(pace, 0.076 + 0.07 * (self.clearance - 0.4)),
                bound(0.22 * yaw, 0.075),
                yaw,
                pitch,
            )
        if tr and tr.last_seen is not None and self.tick / 100 - tr.last_seen < 1.6:
            return "Search", 0.0, 0.0, tr.goal[12], 0.06
        if self.near:
            if c.power > 0 or self.phase not in ("Brake", "Check"):
                return "Brake", 0.0, 0.0, 0.0, 0.18
            self.direction = self.choose()
            self.turn_goal = c.heading + self.direction * 1.46
            return "Check", 0.0, 0.0, 0.0, 0.16
        if self.discovery:
            request = self.discovery.command(self.tick, c.heading, self.clearance)
            if request:
                phase = request[0]
                self.applied += int(phase != "Observe")
                self.watch_ticks += int(phase == "Watch")
                self.walk_ticks += int(phase == "Approach")
                return request
        if self.adaptive and self.tick >= self.next_look:
            if self.tick - self.next_look < 145:
                return "Look", 0.0, 0.0, 0.36 * sin((self.tick - self.next_look) * pi / 72), 0.08
            self.next_look = self.tick + 1150
        # Slow down before the junction. Steer along a curve toward new cells.
        rate = 0.0
        if self.adaptive and self.clearance > 0.54:
            left, right = self.visits.sides(c.heading)
            if left != right:
                rate = 0.085 if left < right else -0.085
            elif self.advisor and self.advisor.action in ("left", "right"):
                rate = 0.075 if self.advisor.action == "left" else -0.075
                self.applied += 1
        speed = min(0.106, 0.06 + 0.19 * (self.clearance - 0.325))
        gaze = 0.075 * sin(self.tick * 0.009) if self.adaptive else 0.0
        return "Explore" if self.adaptive else "Walk", speed, rate, gaze, 0.18

    def step(self, sim, eye, remaining):
        sample = sim.read()
        left, right = sample.loads
        c = self.motor
        c.sense(sample.gyro, left, right)
        if self.tick % 10 == 0:
            self.observe(sim, eye)
        if remaining is not None and remaining <= 120:
            request = "Rest", 0.0, 0.0, 0.0, 0.0
        else:
            request = self.command()
        self.phase, self.speed, self.rate, yaw, pitch = request
        if self.discovery:
            # Head inertia matters when a new goal arrives halfway through a stride.
            self.yaw += bound(yaw - self.yaw, 0.005)
            self.pitch += bound(pitch - self.pitch, 0.003)
            yaw, pitch = self.yaw, self.pitch
        if self.navigator:
            if self.tick % 2 == 0:
                self.navigator.infer(
                    body_observation(sample, c),
                    self.scan,
                    (self.tick % 10) / 100,
                    self.speed if self.phase in ("Explore", "Approach", "Follow person") else 0.0,
                    self.rate,
                )
            if self.phase in ("Explore", "Approach", "Follow person"):
                vx, _, wz = self.navigator.command
                self.speed = min(self.speed, float(vx))
                # Groenie cannot sidestep. Project the requested turn into its trained range.
                self.rate = bound(float(wz) * 0.3, 0.22)
            self.speed, self.rate, yaw, pitch = self.limits.command(
                c, self.speed, self.rate, yaw, pitch
            )
        q = self.targets(c, yaw, pitch)
        if c.recovering:
            self.phase = "Balance"
        self.visits.advance(c.attitude, sample.position, (left, right))
        self.tick += 1
        sim.step_targets(q)

    def targets(self, c, yaw, pitch):
        return c.targets(self.speed, self.rate, yaw, pitch)

    def state(self):
        advisor = self.advisor
        return {
            "controller": self.mode if not self.adaptive else "v04",
            "turns": self.turns,
            "visited": len(self.visits.cells),
            "odom_x": round(self.visits.x, 3),
            "odom_y": round(self.visits.y, 3),
            "range_m": round(self.clearance, 3),
            "command_m_s": round(self.speed, 3),
            "yaw_rate_rad_s": round(self.rate, 3),
            "catches": self.motor.catches,
            "approach_s": self.walk_ticks / 100,
            "watch_s": self.watch_ticks / 100,
            "planner": advisor.status if advisor else "Onboard",
            "decisions": advisor.count if advisor else 0,
            "scene": advisor.scene if advisor else "",
            "intent": advisor.action if advisor else "",
            "assisted_ticks": self.applied,
            **({"controller": "v05", **self.discovery.state()} if self.discovery else {}),
            **(
                {
                    "controller": "v06",
                    "leg_policy": "Isaac Lab + Groenie",
                    "leg_updates": self.motor.count,
                    "leg_clips": self.motor.clipped,
                    "nav_updates": self.navigator.count,
                    "nav_twist": self.navigator.command.tolist(),
                }
                if self.navigator
                else {}
            ),
        }
