"""Office experiments. Only the evaluator sees ground truth and the stimulus schedule."""

from dataclasses import asdict, dataclass
from math import hypot

from .vision import present


@dataclass(frozen=True)
class Scenario:
    title: str
    group: str
    goal: str
    seconds: int = 60
    isaac: bool = False


CATALOG = {
    "rover": Scenario(
        "Free roam", "Rover", "Explore the office and inspect unfamiliar objects.", isaac=True
    ),
    "person": Scenario(
        "Follow a person",
        "Rover",
        "Follow the pink leg markers, stop when they disappear and reacquire them.",
        34,
        True,
    ),
    "memory": Scenario(
        "Object memory",
        "Rover",
        "Recognize the same cylinder after it disappears for 6 seconds.",
        30,
        True,
    ),
    "return": Scenario(
        "Round trip",
        "Rover",
        "Travel at least 40 cm from home and return within 25 cm of the start.",
        150,
        True,
    ),
    "track": Scenario(
        "Follow ball", "Vision", "Keep a moving ball centered in the head camera.", 14
    ),
    "recover": Scenario(
        "Occlusion", "Vision", "Find the ball after it passes behind a screen.", 14
    ),
    "select": Scenario(
        "Pick blue", "Vision", "Stay on the blue cube while a ball crosses the view.", 14
    ),
    "follow": Scenario(
        "Approach", "Baselines", "v04 · Walk toward the ball and look for it when it disappears."
    ),
    "neural": Scenario(
        "Autonomy", "Baselines", "v06 · Test the original Isaac Lab controller.", isaac=True
    ),
    "discover": Scenario("Discover", "Baselines", "v05 · Inspect objects with the previous gait."),
    "explore": Scenario("Explore", "Baselines", "v04 · Prefer less visited parts of the office."),
    "v03": Scenario("Balance", "Baselines", "v03 · Test learned balance corrections."),
    "v02": Scenario("Stride", "Baselines", "v02 · Check head stabilization and steering."),
    "office": Scenario("Patrol", "Baselines", "v01 · Brake and turn at the end of the aisle."),
}


def catalog(has_isaac):
    return {
        name: {**asdict(spec), "available": not spec.isaac or has_isaac}
        for name, spec in CATALOG.items()
    }


class ObjectMemory:
    """Two independent camera acquisitions, with an observed absence in between."""

    def __init__(self):
        self.stage = "Explore"
        self.first = self.second = 0
        self.last_frame = -1
        self.hidden = self.false_hits = 0
        self.counts = {}

    def before(self, trial):
        if trial.tick in (500, 1200, 1800, 2500):
            trial.presented = trial.tick in (500, 1800)
            present(trial.sim, trial.presented, trial.sample_color)
            self.stage = {
                500: "First look",
                1200: "Out of sight",
                1800: "Second look",
                2500: "Settle",
            }[trial.tick]
            self.counts.clear()

    def after(self, trial):
        mem = trial.explorer.discovery
        if mem.latest == self.last_frame or mem.latest < 0:
            return
        self.last_frame = mem.latest
        # The office has just one cyan cylinder. Count fresh RGB detections,
        # never a cached language-model name or a stale track.
        seen = {
            o.key
            for o in mem.objects.values()
            if o.last == mem.latest
            and o.label == 3
            and o.colour[0] < 95
            and o.colour[1] > 170
            and o.colour[2] > 95
        }
        if self.stage == "Out of sight":
            self.hidden += 1
            self.false_hits += int(bool(seen))
        elif trial.presented:
            for key in seen:
                self.counts[key] = self.counts.get(key, 0) + 1
                if self.counts[key] >= 3:
                    if self.stage == "First look" and not self.first:
                        self.first = key
                    elif self.stage == "Second look" and not self.second:
                        self.second = key

    def passed(self):
        return bool(
            self.first and self.first == self.second and self.hidden >= 3 and not self.false_hits
        )

    def state(self):
        return {
            "stage": self.stage,
            "first_id": self.first,
            "second_id": self.second,
            "hidden_frames": self.hidden,
            "false_hits": self.false_hits,
        }


class RoundTrip:
    def __init__(self):
        self.stage = "Outbound"
        self.distance = self.farthest = 0.0
        self.home = False

    def before(self, trial):
        if self.stage == "Outbound" and (
            hypot(*trial.explorer.grid.xy) >= 0.6 or trial.tick >= 7500
        ):
            trial.explorer.go_home()
            self.stage = "Returning"

    def after(self, trial):
        self.distance = hypot(*(trial.sim.data.qpos[:2] - trial.start))
        if self.stage == "Outbound":
            self.farthest = max(self.farthest, self.distance)
        elif trial.phase != "Rest":
            self.home = trial.phase == "Home"
            self.stage = "At home" if self.home else "Returning"

    def passed(self):
        return self.home and self.farthest >= 0.4 and self.distance <= 0.25

    def state(self):
        return {
            "stage": self.stage,
            "farthest_m": round(self.farthest, 3),
            "home_error_m": round(self.distance, 3),
        }


class FollowPerson:
    def __init__(self):
        self.stage = "Follow"
        self.distance = self.lost = self.before_gap = self.after_gap = 0

    def before(self, trial):
        from .pedestrian import move

        t = trial.explorer.tick / 100
        self.stage = "Follow" if t < 12 else "Out of sight" if t < 15 else "Reacquire"
        move(trial.sim, t)

    def after(self, trial):
        self.distance = trial.start[1] - trial.sim.data.qpos[1]
        following = trial.phase == "Follow person"
        if self.stage == "Follow":
            self.before_gap += int(following)
        elif self.stage == "Out of sight":
            self.lost += int(trial.phase == "Lost person" and not trial.explorer.speed)
        else:
            self.after_gap += int(following)

    def state(self):
        return {
            "stage": self.stage,
            "follow_s": (self.before_gap + self.after_gap) / 100,
            "lost_stop_s": self.lost / 100,
        }

    def passed(self):
        return (
            self.distance > 0.55 and min(self.before_gap, self.after_gap) > 200 and self.lost >= 290
        )


GUIDED = {"memory": ObjectMemory, "return": RoundTrip, "person": FollowPerson}
