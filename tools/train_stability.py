"""Fit the v07 balance branch by cross-entropy search over MuJoCo returns."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from groenie import ROOT
from groenie.lab.learn import Course, Episode
from groenie.lab.locomotion import Locomotion, load_policy
from groenie.lab.neural import parameters

CANDIDATE = ROOT / "build/learning/policy.json"


def rollout(args):
    c, net = args
    episode = Episode(c, None, neural=True)
    episode.motor = Locomotion(episode.sim, load_policy(CANDIDATE))
    episode.motor.camera = np.asarray(json.loads(CANDIDATE.read_text())["camera"])
    m = episode.motor
    m.net = {**parameters("walk"), "balance": net}
    r = episode.run(12)
    reward = (
        r["reward"]
        - 80 * abs(r["forward_m"] - 0.58)
        - min(50, abs(r["heading_deg"]) * 3)
        - min(100, 5 * m.clipped)
    )
    if r["fell"]:
        reward = -135 + 120 * max(0, r["forward_m"])
    return reward


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    rng = np.random.default_rng(411)
    mean = parameters("walk")["balance"].copy()
    sigma = np.array([0.1, 0.12, 0.1, 0.13, 0.13, 0.23])
    with ProcessPoolExecutor(args.workers) as pool:
        for k in range(14):
            sample = rng.normal(size=(22, 6)) * sigma + mean
            sample[0] = mean
            sample[1] = 0
            courses = [
                Course(delay=int(rng.choice([16, 20, 24]))),
                Course(bar_mm=3, distance=rng.uniform(0.20, 0.29)),
                Course(bar_mm=5, distance=rng.uniform(0.20, 0.29)),
                Course(
                    bar_mm=5,
                    distance=rng.uniform(0.20, 0.29),
                    volts=rng.uniform(4.85, 5.15),
                    friction=rng.uniform(0.8, 0.98),
                ),
            ]
            scores = (
                np.array(list(pool.map(rollout, [(c, s) for c in courses for s in sample])))
                .reshape((4, 22))
                .T
            )
            result = scores.mean(axis=1)
            ix = np.argsort(result)[-5:]
            print(
                f"Generation {k + 1} mean return {result[0]:.1f}, elite return {result[ix].mean():.1f}",
                flush=True,
            )
            mean = sample[ix].mean(axis=0)
            sigma = np.maximum(0.02, sigma * 0.89)
    policy = json.loads(CANDIDATE.read_text())
    policy["balance"] = mean.tolist()
    policy["camera"] = [0.85 * round(v / 0.70, 5) for v in policy["camera"]]
    CANDIDATE.with_name("stabilized.json").write_text(json.dumps(policy, indent=2) + "\n")


if __name__ == "__main__":
    main()
