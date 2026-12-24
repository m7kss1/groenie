"""Train a bounded v03 feedback policy by augmented random search in MuJoCo."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from math import degrees
from pathlib import Path

import mujoco as mj
import numpy as np

from ..model import PROFILE, XML
from ..servos import Drive
from ..sim import Simulation
from ..walking import PERIOD, Gait, trial
from .neural import NeuralWalk
from .patrol import office_gait
from .stride import SHAPE, Stride


@dataclass(frozen=True)
class Course:
    delay: int = 20
    volts: float = 5.0
    mass: float = 1.0
    friction: float = 0.9
    bar_mm: float = 0.0
    distance: float = 0.21
    push: int = -1
    carpet: bool = False
    speed: float = 0.106

    def build(self):
        spec = mj.MjSpec.from_file(str(XML))
        if self.bar_mm:
            h = self.bar_mm / 1000
            spec.worldbody.add_geom(
                name="bar",
                type=mj.mjtGeom.mjGEOM_BOX,
                pos=[0, -self.distance - 0.015, h / 2],
                size=[1, 0.015, h / 2],
                contype=1,
                conaffinity=0,
            )
        s = Simulation(
            visual=False,
            calibration=False,
            physics=spec,
            drive=Drive(voltage=self.volts, delay_ms=self.delay, plastic_only=True),
        )
        m = s.model
        for name in ["floor", "left_sole", "right_sole"]:
            m.geom(name).friction[0] = self.friction
            if self.carpet:
                m.geom(name).solref[0] = 0.011
        m.body("head").mass[:] *= self.mass
        m.body("head").inertia[:] *= self.mass
        mj.mj_setConst(m, s.data)
        s.reset()  # mj_setConst replaces the actuator home pose with the XML defaults.
        s.watch_contacts = True
        return s


class Episode:
    def __init__(self, course, policy, *, baseline=False, neural=False):
        self.baseline = baseline
        self.course = course
        self.sim = course.build()
        self.motor = (
            NeuralWalk(self.sim)
            if neural
            else Stride(self.sim.controller.target, office_gait(Gait.load(PROFILE)), policy)
        )
        self.jitter = self.effort = 0.0
        self.prev = None
        self.tilts = []

    def targets(self, home, k, n):
        s = self.sim
        d = s.data
        self.motor.sense(d.sensor("gyro").data, *d.sensordata[-2:])
        if self.course.push >= 0 and k == self.course.push:
            s.nudge()
        if self.baseline:
            q = self.motor.gait.targets(home, k, n)
        else:
            q = self.motor.targets(self.course.speed if 0 <= k < n - PERIOD // 2 else 0.0, 0.0)
        if 0 <= k < n:
            rate = q - s.controller.target
            if self.prev is not None:
                self.jitter += np.linalg.norm(rate - self.prev)
            self.prev = rate
            self.effort += np.abs(s.motors.torque * d.qvel[s.motors.dofs]).sum()
            self.tilts.append(d.body("head").xmat[6:8].copy())
        return q

    def run(self, cycles):
        result = trial(self.sim, self, cycles)
        target = self.course.speed * result.command_s
        heading = abs(result.heading_deg)
        rms = degrees(float(np.linalg.norm(np.std(self.tilts, axis=0)))) if self.tilts else 90.0
        reward = (
            90 * min(1.0, result.forward_m / target)
            + 25 * result.steps / (2 * cycles)
            - 100 * abs(result.lateral_m)
            - 0.65 * heading
            - 1.6 * result.max_tilt_deg
            - 0.6 * max(0, self.sim.peak_load - 24)
            - 0.8 * rms
            - 200 * result.flight_fraction
            - 0.7 * self.jitter
            - 0.015 * self.effort
            - 70 * result.fell
            - 25 * (not result.settled)
        )
        return {
            **asdict(result),
            "reward": float(reward),
            "peak_500hz_n": float(self.sim.peak_load),
            "head_rms_deg": rms,
            "catches": self.motor.catches,
        }


def score(args):
    course, policy = args
    episode = Episode(course, policy)
    # Keep the original camera excitation during training. Deployment uses
    # a softer, independently calibrated stabiliser at all three bus delays.
    episode.motor.reflex = False
    episode.motor.gains = (-0.03, 1.0, -0.045, 1.0)
    return episode.run(9)["reward"]


def sample(rng, kind):
    return Course(
        delay=int(rng.choice([16, 20, 24])),
        volts=rng.uniform(4.65, 5.25),
        mass=rng.uniform(0.91, 1.09),
        friction=rng.uniform(0.62, 1.1),
        bar_mm=rng.uniform(2, 5.5) if kind == 1 else 0.0,
        distance=rng.uniform(0.17, 0.22),
        push=int(rng.integers(96, 192)) if kind == 2 else -1,
        carpet=kind == 3,
        speed=rng.uniform(0.088, 0.106),
    )


def train(args):
    rng = np.random.default_rng(args.seed)
    w = np.zeros(SHAPE)
    best = -np.inf
    args.output.parent.mkdir(exist_ok=True, parents=True)
    validation = [
        Course(),
        Course(delay=16),
        Course(delay=24),
        Course(push=126),
        Course(carpet=True),
        Course(bar_mm=3),
        Course(bar_mm=5),
        Course(volts=4.75, mass=1.05),
    ]
    with ProcessPoolExecutor(args.workers) as pool:
        for i in range(args.iterations + 1):
            # Paired rollouts have identical physics and perturbations.
            if i:
                noise = rng.normal(size=(args.directions, *SHAPE))
                sigma = 0.048 / (1 + 0.08 * i)
                courses = [sample(rng, (i + j) % 4) for j in range(2)]
                tasks = [
                    (c, w + sign * sigma * delta)
                    for delta in noise
                    for sign in (-1, 1)
                    for c in courses
                ]
                returns = (
                    np.array(list(pool.map(score, tasks))).reshape(args.directions, 2, -1).mean(2)
                )
                top = np.argsort(returns.max(1))[-max(2, args.directions // 2) :]
                std = returns[top].std()
                grad = (returns[top, 1] - returns[top, 0])[:, None, None] * noise[top]
                w = np.clip(w + (0.024 / (1 + 0.06 * i)) * grad.mean(0) / max(1.0, std), -0.6, 0.6)
            scores = list(pool.map(score, [(c, w) for c in validation]))
            value = float(np.mean(scores))
            print(i, round(value, 3), [round(x, 2) for x in scores], flush=True)
            if value > best:
                best = value
                checkpoint = {
                    "format": "groenie.balance.1",
                    "seed": args.seed,
                    "directions": args.directions,
                    "iteration": i,
                    "validation_reward": value,
                    "weights": w.tolist(),
                }
                args.output.write_text(json.dumps(checkpoint, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--iterations", type=int, default=24)
    parser.add_argument("--directions", type=int, default=12)
    parser.add_argument("--output", type=Path, default=Path("build/office/candidate.json"))
    args = parser.parse_args()
    if min(args.workers, args.iterations) < 1 or args.directions < 2:
        parser.error("Use positive workers and iterations and at least two directions")
    train(args)


if __name__ == "__main__":
    main()
