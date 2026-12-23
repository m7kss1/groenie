"""Desk companion. All deadlines use simulation time and every action is a standing pose."""

import math
import random

from .firmware import TICK, Command


class Companion:
    """Choose one focus at a time from observations, with short-lived memory."""

    def __init__(self, now=0.0, seed=41):
        self.random = random.Random(seed)
        self.present = False
        self.last_contact = now
        self.sleep_after = 42
        self.social = 0.0
        self.mood = 0.0
        self.energy = 1.0
        self.last_tick = now
        self.greeting_until = self.hand_until = self.departure_until = now
        self.hand = (0, 0)
        self.work_until = self.result_until = now
        self.ball = None
        self.anchor = None
        self.last_seen = self.interest_until = now
        self.next_glance = now + 6
        self.glance_until = now
        self.attention = "Resting"

    def event(self, now, kind, yaw=None, pitch=None):
        """Only explicit simulation cues and coarse job status. No prompt or task content."""
        if kind == "hand":
            if not all(type(v) in (float, int) and -40 <= v <= 40 for v in (yaw, pitch)):
                raise ValueError("Hand position requires two finite angles")
            # Validate the range before changing state.
            target = Command("curious", yaw, pitch)
            self.hand = (target.yaw, target.pitch)
            if now >= self.hand_until:
                self.social = min(1.0, self.social + 0.2)
            self.hand_until = now + 1.35
            self.departure_until = self.greeting_until = now
        elif kind == "arrive":
            if self.present:
                return
            self.present = True
            self.social = min(1.0, self.social + 0.35)
            self.greeting_until = now + 2.0
            self.departure_until = now
        elif kind == "leave":
            self.present = False
            self.departure_until = now + 2.4
            self.greeting_until = self.hand_until = self.interest_until = now
        elif kind == "start":
            if now < self.work_until:
                return
            self.work_until = now + 90
            self.result_until = now
        elif kind in ("done", "failed"):
            self.work_until = now
            self.result_until = now + 2.8
            self.mood = 1.0 if kind == "done" else -1.0
        else:
            raise ValueError("Unknown desk event")
        if kind in ("arrive", "leave", "hand"):
            self.result_until = now
        self.interest_until = now
        self.sleep_after = 7 if kind == "leave" else 42
        self.last_contact = now
        self.glance_until = now
        self.next_glance = now + self.random.uniform(7, 13)

    def see(self, now, bearing):
        """Only a change of bearing renews interest. Ignore jitter and brief occlusion."""
        if bearing is None:
            return
        self.ball = bearing
        moved = self.anchor is not None and abs(bearing[0] - self.anchor) >= 10
        if moved or self.anchor is None:
            self.anchor = bearing[0]
            self.interest_until = now + (3.4 if moved else 2.4)
            self.last_contact = now
            self.sleep_after = 42
            self.glance_until = now
            self.next_glance = now + self.random.uniform(8, 14)
        elif now < self.interest_until:
            # Settle the reference as the off-centre eye turns toward the object.
            self.anchor += 0.25 * (bearing[0] - self.anchor)
        self.last_seen = now

    def choose(self, now):
        elapsed = now - self.last_tick
        self.last_tick = now
        self.mood *= math.exp(-elapsed / 16)
        self.social *= math.exp(-elapsed / 150)
        # Activity is simulated wakefulness, independent of the electrical supply.
        if now < self.work_until:
            self.last_contact = now
        quiet = now - self.last_contact
        timeout = 135 if self.present else self.sleep_after
        self.energy = max(0.0, 1 - quiet / timeout)
        interest = self.interest(now)

        if now < self.result_until:
            if self.mood > 0:
                return self.focus("Celebrating", "success", 5, 5)
            return self.focus("Disappointed", "sad", -6)
        if now < self.hand_until:
            return self.focus("Following your hand", "curious", *self.hand)
        if now < self.greeting_until:
            return self.focus("Saying hello", "greet", 2, 5)
        if now < self.departure_until:
            return self.focus("Watching you leave", "rest", 28, 4)
        if interest:
            return self.focus("Watching the ball", "curious", *self.ball)
        if now < self.work_until:
            if self.work_until - now > 86:
                return self.focus("Reading the screen", "working", -9, 3)
            return self.focus("Waiting for the task", "rest", -10, -3)
        if not self.energy:
            return self.focus("Asleep", "sleeping")
        if now >= self.next_glance and self.energy > 0.24:
            self.next_glance = now + self.random.uniform(10, 21) / (0.7 + self.social)
            self.glance_until = now + self.random.uniform(1.2, 2.5)
            if self.present and self.random.random() < 0.45 + 0.5 * self.social:
                self.glance = ("Checking in", "rest", 3, 10)
            else:
                self.glance = ("Looking around", "rest", self.random.choice((-19, 17)), -5)
        if now < self.glance_until:
            return self.focus(*self.glance)
        return self.focus("Resting", "rest", 0, 5 * self.mood - 8 * (1 - self.energy))

    def focus(self, label, *pose):
        self.attention = label
        return Command(*pose)

    def interest(self, now):
        if now - self.last_seen > 0.55:
            return 0.0
        return min(1.0, max(0.0, (self.interest_until - now) / 3.4))

    def status(self, now):
        return {
            "attention": self.attention,
            "present": self.present,
            "working": now < self.work_until,
            "energy": round(self.energy, 3),
            "curiosity": round(self.interest(now), 3),
            "social": round(self.social, 3),
            "mood": round(self.mood, 3),
        }


class Desk:
    """Drive a simulated calibration target independently of the companion's RGB input."""

    def __init__(self, cameras):
        self.cameras = cameras
        self.sim = cameras.sim
        self.home = float(self.sim.model.geom("ball").pos[0])
        self.reset()

    def reset(self):
        self.enabled = True
        self.pet = Companion(self.sim.data.time)
        self.next_image = self.sim.data.time
        self.observed_at = None
        self.bearing = None
        self.destination = self.home
        self.place(self.home)

    def place(self, x):
        for name in ("ball", "stand"):
            self.sim.model.geom(name).pos[0] = x

    def event(self, kind, **angles):
        if not self.enabled:
            raise ValueError("Switch to Desk pet first")
        if kind == "move_ball":
            self.destination *= -1
        else:
            self.pet.event(self.sim.data.time, kind, **angles)

    def tick(self):
        now = self.sim.data.time
        x = self.sim.model.geom("ball").pos[0]
        if x != self.destination:
            # Slide the optical fixture at 18 cm/s. Only the camera informs the pet.
            step = 0.18 * TICK
            self.place(x + max(-step, min(step, self.destination - x)))
        if now >= self.next_image:
            self.observed_at = now
            self.bearing = self.cameras.ball_bearing()
            self.pet.see(now, self.bearing)
            self.next_image = now + (0.20 if self.pet.energy else 0.5)
        return self.pet.choose(now)
