"""Sensor-driven autonomy, with map and attention state shared across activities."""

from collections import deque
from dataclasses import asdict, dataclass
from math import atan, sin

import numpy as np

from .explore import Explorer
from .locomotion import Locomotion
from .mapping import Grid, cell, frame
from .perception import Memory
from .stride import bound


@dataclass
class Mood:
    curiosity: float = 0.6
    familiarity: float = 0.0
    caution: float = 0.0
    boredom: float = 0.0
    fatigue: float = 0.0
    social: float = 0.0

    def update(self, seen, new, danger, effort, human):
        self.familiarity += 0.05 * (seen - self.familiarity)
        self.caution += 0.25 * (float(danger) - self.caution)
        self.social += 0.25 * (float(human) - self.social)
        self.fatigue = float(np.clip(self.fatigue + (0.00095 if effort else -0.003), 0, 1))
        self.boredom = float(np.clip(self.boredom + (0.004 if not new else -0.6), 0, 1))
        self.curiosity = float(
            np.clip(0.4 + 0.5 * self.boredom + 0.4 * new - 0.25 * seen - 0.3 * self.fatigue, 0, 1)
        )

    @property
    def name(self):
        if self.caution > 0.45:
            return "Cautious"
        if self.fatigue > 0.8:
            return "Tired"
        if self.social > 0.35:
            return "Friendly"
        if self.boredom > 0.7:
            return "Restless"
        return "Curious" if self.curiosity > 0.36 else "Content"

    def values(self):
        return {k: round(v, 3) for k, v in asdict(self).items()}


COLORS = {
    "Curious": (0.7, 1.0, 0.04),
    "Cautious": (1.0, 0.32, 0.01),
    "Tired": (0.23, 0.36, 0.78),
    "Restless": (0.61, 0.24, 1.0),
    "Friendly": (1.0, 0.3, 0.5),
    "Content": (0.16, 0.88, 0.4),
}


class Rover(Explorer):
    def __init__(self, mode, home, gait, fovy, *, sim):
        super().__init__("neural", home, None, fovy, sim=sim)
        self.mode = mode
        self.motor = Locomotion(sim, terrain=True)
        self.cruise_limit = self.motor.moving_speed_limit
        self.slow_bus = self.motor.terrain
        self.discovery = Memory(fovy, home[11])
        self.grid = Grid()
        self.mood = Mood()
        self.smile = 0.0
        self.returning = False
        self.rest_until = 0
        self.route_kind = "Explore"
        self.last_floor = -1000
        self.orienting = False
        self.camera_interval = 10
        self.anchor = np.zeros(2)
        self.pivot_arc = self.last_heading = 0.0
        self.escape = self.detours = 0
        self.last_turn = 0
        self.turn_origin = np.zeros(2)
        self.clear_scans = 0
        self.early_stops = deque(maxlen=8)
        self.greeting_until = 0
        self.following = False
        self.pause_until = self.lost_until = 0
        self.gesture = ""

    def progress(self):
        # A pivot still moves the soles. Measure net displacement rather than
        # summing individual steps when testing for an unproductive turn.
        heading = self.motor.heading
        if np.linalg.norm(self.grid.xy - self.anchor) > 0.22:
            self.anchor = self.grid.xy.copy()
            self.pivot_arc = 0.0
            self.escape = 0
        elif self.phase in ("Orient", "Turn", "Find path"):
            self.pivot_arc += abs(heading - self.last_heading)
        self.last_heading = heading
        if self.pivot_arc > 3.7 and not self.escape:
            self.escape = self.direction or self.choose() or 1
            self.detours += 1
            self.orienting = False

    def choose(self):
        if self.escape:
            return self.escape
        # Do not reverse a turn on the same spot when a briefly visible
        # opening closes between steps. Keep looking in the same direction.
        if self.last_turn and np.linalg.norm(self.grid.xy - self.turn_origin) < 0.25:
            return self.last_turn
        turn = self.grid.route()
        if turn is not None and 0.45 < abs(turn) < 2.8:
            return 1 if turn > 0 else -1
        return super().choose()

    def go_home(self):
        self.returning = not self.returning
        self.grid.retracing = self.returning
        if self.slow_bus:
            self.motor.moving_speed_limit = 0.065 if self.returning else self.cruise_limit
        self.escape = self.last_turn = 0
        self.pivot_arc = 0.0
        self.anchor = self.grid.xy.copy()
        self.direction = 0
        self.grid.plan((0, 0) if self.returning else None)

    def observe(self, sim, eye):
        mem, c, g = self.discovery, self.motor, self.grid
        self.scan = sim.tof()
        ranges = self.scan[self.scan > 0]
        self.clearance = float(ranges.min()) if ranges.size else 0.0
        self.near = self.clearance < (0.385 if self.near else 0.325)
        joints = sim.data.qpos[sim.qaddr]
        mem.rotation = frame(c.rotation, joints)
        mem.scan = self.scan
        g.observe((self.visits.x, self.visits.y), c.heading, mem.rotation, self.scan)
        self.progress()
        clear = not (self.near or g.obstructed or g.danger) and g.floor_clear
        self.clear_scans = self.clear_scans + 1 if clear else 0
        if g.floor_clear and not g.danger and abs(joints[12]) < 0.3:
            self.last_floor = self.tick
        mem.context = f"{self.mood.name}. " + ", ".join(
            f"{k} {v:.2f}" for k, v in self.mood.values().items()
        )
        if self.tick % self.camera_interval == 0:
            mem.observe(self.tick, eye.pixels("head_camera"), c.heading, joints, self.clearance)
        visible = [o for o in mem.objects.values() if o.last == self.tick and o.hits >= 3]
        for item in visible:
            g.landmark(item.key, item.bearing, item.depth)
        g.objects = {k: v for k, v in g.objects.items() if k in mem.objects}
        familiar = sum(o.studied >= 140 for o in visible) / max(1, len(visible))
        self.mood.update(
            familiar,
            bool(mem.fresh and self.tick % self.camera_interval == 0),
            g.danger or self.near,
            c.power > 0.1,
            mem.social.get("center") is not None,
        )
        if self.mood.fatigue > 0.82 and self.tick >= self.rest_until:
            self.rest_until = self.tick + 1800
        if self.tick % 50 == 0:
            goal = mem.goal
            target = None
            self.route_kind = "Explore"
            if self.returning:
                target = (0, 0)
                self.route_kind = "Home"
            elif goal and goal.action == "seek" and goal.target in g.objects:
                pos = g.objects[goal.target]
                delta = pos - g.xy
                distance = np.linalg.norm(delta)
                if distance > 0.6:
                    target = cell(pos - 0.45 * delta / distance)
                    self.route_kind = "Recall"
            g.plan(target)
        if not self.returning:
            g.remember()

    def command(self):
        g = self.grid
        if self.clearance <= 0:
            return "No range", 0.0, 0.0, 0.0, 0.21
        if self.tick < self.rest_until:
            return "Rest", 0.0, 0.0, 0.0, 0.23
        # On a slow bus, starting a voluntary scan on a negative pitch
        # excursion can pitch the robot over its toes as the step ends.
        # Only the scheduled look can wait. All braking vetoes run as usual.
        if (
            self.tick == self.next_look
            and self.slow_bus
            and self.motor.power > 0.5
            and self.motor.pitch < 0
        ):
            self.next_look += 1
        social = self.discovery.social
        if social.get("gesture") == "Open_Palm":
            self.pause_until = max(self.pause_until, social["seen"] + 300)
        if self.tick < self.pause_until:
            self.following = False
            return "Palm stop", 0.0, 0.0, 0.0, 0.14
        if social.get("center") and not self.returning:
            x, y = social["center"]
            gesture = social.get("gesture")
            if gesture != self.gesture:
                self.greeting_until = self.tick + 100
                self.gesture = gesture
            yaw = self.yaw + atan((0.5 - x) * 640 / self.discovery.focal)
            pitch = self.pitch + atan((y - 0.5) * 360 / self.discovery.focal)
            self.lost_until = self.tick + 310
            if social.get("person") and not gesture:
                distance = social.get("depth")
                fresh = self.tick - social["seen"] <= 70
                self.following = bool(
                    social.get("confirmed")
                    and fresh
                    and distance
                    and (0.72 if self.following else 0.88) < distance < 2.4
                    and not (self.near or g.obstructed or g.danger)
                    and g.floor_clear
                    and self.clearance > 0.39
                    and abs(yaw) < 0.48
                )
                if self.following:
                    self.direction = 0
                    return (
                        "Follow person",
                        min(0.076, 0.18 * (distance - 0.58)),
                        bound(0.46 * yaw, 0.05),
                        bound(yaw, 0.15),
                        0.14,
                    )
                return "Watch person", 0.0, 0.0, bound(yaw, 0.36), 0.13
            self.following = False
            if gesture == "Pointing_Up":
                pitch -= 0.16
            elif gesture == "Thumb_Up" and self.tick < self.greeting_until:
                pitch += 0.10 * sin(0.063 * (self.greeting_until - self.tick))
            return (
                "Greet" if gesture else "Watch person",
                0.0,
                0.0,
                bound(yaw, 0.6),
                bound(pitch, 0.3),
            )
        self.gesture = ""
        self.following = False
        if not self.returning and self.tick < self.lost_until:
            return "Lost person", 0.0, 0.0, self.yaw, 0.14
        if self.returning and np.linalg.norm(g.xy) < 0.125:
            return "Home", 0.0, 0.0, 0.0, 0.15
        if not self.returning and not g.danger and self.discovery.enabled:
            # Brake while a large foreground candidate is being confirmed.
            # It may interrupt a pivot, but cannot initiate a translation.
            if any(
                o.last == self.discovery.latest
                and o.hits < 3
                and o.error < 0.22
                and o.box[2] > 88
                and o.depth is not None
                and o.depth < 0.55
                for o in self.discovery.objects.values()
            ):
                return "Observe", 0.0, 0.0, self.yaw, self.pitch
            if self.discovery.offer(self.tick):
                self.direction = 0
                gaze = self.discovery.command(self.tick, self.motor.heading, self.clearance)
                if gaze:
                    self.watch_ticks += int(gaze[0] == "Watch")
                    return "Watch" if gaze[0] == "Approach" else gaze[0], 0.0, 0.0, *gaze[3:]
        if g.obstructed and not g.danger and not self.returning and not self.direction:
            # An object held up close calls for a stationary look, even if it
            # masks the floor. The depth veto still prohibits translation.
            gaze = self.discovery.command(self.tick, self.motor.heading, self.clearance)
            if gaze and gaze[0] in ("Observe", "Watch", "Hold"):
                self.watch_ticks += int(gaze[0] == "Watch")
                return gaze[0], 0.0, 0.0, *gaze[3:]
        if g.danger or g.obstructed:
            self.near = True
        if self.returning and self.clear_scans >= 4 and not self.near:
            # Stop the turn when we can see the way back. After repeated
            # pivots, move clear before trying to line up with the trail again.
            bearing = g.route()
            if self.direction and bearing is not None and abs(bearing) < 0.75:
                self.direction = 0
                self.turns += 1
                self.stop_until = self.tick + 45
            if (
                self.escape
                and g.path
                and not self.direction
                and self.tick >= self.stop_until
                and np.linalg.norm(g.xy) > 0.25
                and self.tick - self.last_floor <= 20
            ):
                return "Explore", 0.064, 0.0, 0.0, 0.18
        if self.direction and self.phase != "Turn":
            self.last_turn = self.direction
            self.turn_origin = g.xy.copy()
        # The slow profile can chatter at grazing angles. Let it continue a
        # pivot after repeated false starts. The standard profile can brake.
        if self.direction and self.clear_scans >= 4 and not self.returning:
            if (
                self.slow_bus
                and len(self.early_stops) == self.early_stops.maxlen
                and self.tick - self.early_stops[0] < 2000
            ):
                return super().command()
            self.early_stops.append(self.tick)
            # Stop the pivot once a new, consistently clear corridor is visible.
            self.direction = 0
            self.turns += 1
            self.stop_until = self.tick + 45
            g.destination = None
            g.plan()
        if self.near or self.direction or self.tick < self.stop_until:
            if g.danger and not self.direction and not self.motor.power:
                self.direction = self.choose() or 1
                self.turn_goal = self.motor.heading + self.direction * 1.25
            return super().command()
        # Stop chasing an unreachable frontier. Scan in a consistent direction
        # until the floor and corridor are clear, then reacquire a route.
        if self.escape and not (self.returning and g.path):
            if self.tick - self.last_floor > 20:
                return "Check floor", 0.0, 0.0, 0.0, 0.24
            return "Explore", 0.076, 0.0, 0.0, 0.18
        route = g.route()
        if self.returning or (self.route_kind == "Recall" and route is not None):
            if route is None:
                return "Find path", 0.0, 0.12, 0.0, 0.2
            request = "Explore", 0.076, 0.0, 0.0, 0.19
        else:
            request = super().command()
        phase, speed, rate, yaw, pitch = request
        if not speed:
            return request
        if self.tick - self.last_floor > 20:
            return "Check floor", 0.0, 0.0, 0.0, 0.27
        if phase == "Explore" and route is not None:
            if self.returning or self.route_kind == "Recall":
                threshold = 0.28 if self.orienting else 1.05
            else:
                threshold = 0.42 if self.orienting else 1.3
            self.orienting = abs(route) > threshold
            if self.orienting:
                return "Orient", 0.0, bound(route * 0.42, 0.19), 0.0, 0.19
            rate = bound(route * 0.3, 0.1)
        if self.mood.caution > 0.4:
            speed = min(0.059, speed)
        if self.mood.boredom > 0.7 and phase == "Explore":
            yaw = 0.15 * sin(0.008 * self.tick)
        return phase, speed, rate, yaw, pitch

    def targets(self, c, yaw, pitch):
        q = c.targets(self.speed, self.rate, yaw, pitch)
        name = self.mood.name
        target = (
            0.19
            if name == "Friendly"
            else 0.13
            if name == "Content"
            else 0.07
            if name == "Curious"
            else 0.0
        )
        self.smile += bound(target - self.smile, 0.003)
        q[14] = self.smile
        c.sim.controller.ring[:] = COLORS[name]
        return q

    def state(self):
        return {
            **super().state(),
            "controller": "v16",
            "gait_profile": "terrain" if self.motor.terrain else "standard",
            "leg_policy": "Isaac Lab + Groenie PPO",
            "mood": self.mood.name,
            **self.mood.values(),
            "returning": self.returning,
            "destination": "Detour" if self.escape else self.route_kind,
            "detours": self.detours,
            "map_cells": len(self.grid.odds),
            "map_matches": self.grid.matches,
            "floor_seen": self.grid.floor_clear,
            "drop": self.grid.danger,
            "obstructed": self.grid.obstructed,
            "route_cells": len(self.grid.path),
        }
