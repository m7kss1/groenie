"""Fit camera stabilisation coefficients using MuJoCo head motion at a level gait."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from groenie import ROOT
from groenie.lab.learn import Course, Episode
from groenie.lab.locomotion import Locomotion, load_policy

SOURCE = ROOT / "build/learning/ppo030.json"


def evaluate(values):
    e = Episode(Course(), None, neural=True)
    e.motor = Locomotion(e.sim, load_policy(SOURCE))
    e.motor.camera = values
    r = e.run(10)
    return (
        r["head_rms_deg"] + abs(r["heading_deg"]) * 0.04 + abs(r["lateral_m"]) * 18 + 50 * r["fell"]
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    rng = np.random.default_rng(16)
    mean = np.zeros(4)
    with ProcessPoolExecutor(args.workers) as pool:
        for i in range(6):
            a = mean + rng.normal(0, 0.036 * 0.80**i, (20, 4))
            a[0] = mean
            scores = list(pool.map(evaluate, a))
            mean = a[np.argsort(scores)[:5]].mean(0)
            print(i, mean.round(5), flush=True)
    policy = json.loads(SOURCE.read_text())
    policy["camera"] = (0.70 * mean.round(5)).tolist()
    SOURCE.with_name("policy.json").write_text(json.dumps(policy, indent=2) + "\n")


if __name__ == "__main__":
    main()
