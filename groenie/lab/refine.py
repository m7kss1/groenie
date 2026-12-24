"""Fit the v06 balance branch by cross-entropy search over MuJoCo returns."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import numpy as np

from .learn import Course, Episode
from .neural import CACHE


@lru_cache
def candidate():
    with np.load(CACHE / "candidate.npz", allow_pickle=False) as data:
        return dict(data)


def rollout(args):
    c, net = args
    episode = Episode(c, None, neural=True)
    m = episode.motor
    m.net = {**candidate(), "balance": net}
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
    mean = np.array([1.0, 0.5, 1.05, 0, 0, 0])
    sigma = np.array([0.15, 0.18, 0.1, 0.4, 0.3, 0.85])
    with ProcessPoolExecutor(args.workers) as pool:
        for k in range(18):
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
    np.savez(CACHE / "refined.npz", **candidate(), balance=mean)


if __name__ == "__main__":
    main()
