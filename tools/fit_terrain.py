"""Refine the forward branch on randomized shallow thresholds in MuJoCo on CPU."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from groenie.lab.learn import Course, Episode
from groenie.lab.locomotion import CHECKPOINT, Locomotion


def configure(motor, delta):
    # Optimize the forward column of the trained actor, not the other four skills.
    motor.policy[:5, 0] += delta[:5]
    motor.net = {**motor.net, "balance": motor.net["balance"] + delta[5:]}


def score(task):
    course, delta = task
    test = Episode(course, None, neural=True)
    test.motor = Locomotion(test.sim)
    configure(test.motor, delta)
    r = test.run(13)
    if r["fell"] or not r["settled"]:
        return -200 + 80 * r["forward_m"]
    heading = abs(r["heading_deg"])
    return (
        r["reward"]
        - 1.6 * heading
        - 180 * abs(r["lateral_m"])
        - 55 * (heading >= 12)
        - 60 * (r["forward_m"] < 0.53)
        - 60 * abs(r["forward_m"] - 0.66)
        - min(50, test.motor.clipped)
    )


def export(delta, dest):
    cfg = json.loads(CHECKPOINT.read_text())
    actor = np.asarray(cfg["actor"], np.float32)
    actor[:5, 0] += delta[:5]
    cfg.update(actor=actor.tolist(), balance=(np.array(cfg["balance"]) + delta[5:]).tolist())
    dest.write_text(json.dumps(cfg, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--generations", type=int, default=15)
    parser.add_argument("--output", type=Path, default=Path("build/learning/terrain"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(16731)
    mean = np.zeros(11)
    scale = np.array([0.14, 0.20, 0.2, 0.39, 0.09, 0.13, 0.14, 0.12, 0.17, 0.22, 0.21])
    with ProcessPoolExecutor(args.workers) as pool:
        for i in range(args.generations):
            changes = rng.normal(size=(24, 11)) * scale + mean
            changes[0] = mean
            changes[1] = 0
            courses = [
                Course(delay=(16, 20, 24)[i % 3]),
                Course(bar_mm=3, distance=rng.uniform(0.22, 0.38)),
            ]
            for delay in (16, 20, 24):
                courses.append(
                    Course(
                        delay=delay,
                        bar_mm=5,
                        distance=rng.uniform(0.19, 0.42),
                        mass=rng.uniform(0.98, 1.02),
                        friction=rng.uniform(0.76, 1),
                        volts=rng.uniform(4.85, 5.15),
                    )
                )
            values = np.array(
                list(pool.map(score, [(c, d) for c in courses for d in changes]))
            ).reshape(len(courses), -1)
            fit = values.mean(axis=0) + 0.16 * values.min(axis=0)
            elite = changes[np.argsort(fit)[-6:]]
            mean = elite.mean(axis=0)
            scale = np.maximum(0.02, 0.65 * scale + 0.32 * elite.std(axis=0))
            print(
                i,
                "baseline",
                round(fit[1], 1),
                "mean",
                round(fit[0], 1),
                "best",
                round(max(fit), 1),
                flush=True,
            )
            export(mean, args.output / f"{i:02d}.json")


if __name__ == "__main__":
    main()
