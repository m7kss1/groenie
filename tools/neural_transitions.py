"""Stress-test command transitions without the camera or model servers.

Generate 48 changing intentions per seed, including deliberately abrupt turns,
target changes and noisy forward requests. Only use ground truth for scoring.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from groenie.lab.explore import MotionLimits
from groenie.lab.learn import Course
from groenie.lab.locomotion import Locomotion
from groenie.lab.neural import NeuralWalk
from groenie.lab.stride import bound


def simulate(seed, rover=False):
    limits = MotionLimits()
    s = Course(delay=(16, 20, 24)[seed % 3]).build()
    m = Locomotion(s, terrain=True) if rover else NeuralWalk(s)
    rng = np.random.default_rng(349 + seed)
    d = s.data
    for _ in range(30):
        s.step_targets(m.home)
    yaw = 0
    pitch = 0.08
    vx = 0
    wz = 0
    peak = 0
    t = 0
    for _ in range(48):
        state = rng.choice(
            ["walk", "turn", "watch", "seek", "look"], p=[0.44, 0.15, 0.14, 0.12, 0.15]
        )
        rate, gaze, down = {
            "walk": (0, 0, 0.18),
            "turn": (rng.choice([-0.22, 0.22]), 0.11, 0.13),
            "watch": (0, rng.uniform(-0.68, 0.68), rng.uniform(-0.25, 0.35)),
            "seek": (
                rng.choice([-0.16, 0.16]),
                rng.choice([-0.65, 0.65]),
                rng.uniform(-0.25, 0.35),
            ),
            "look": (0, 0.35, 0.08),
        }[state]
        n = rng.integers(60, 410)
        for j in range(n):
            m.sense(d.sensor("gyro").data, *d.sensordata[-2:])
            yaw += bound(gaze - yaw, 0.005)
            pitch += bound(down - pitch, 0.003)
            if state == "walk" and j % 10 == 0:
                vx = np.clip(0.106 + rng.normal() * 0.032, 0, 0.106)
                wz = np.clip(wz * 0.55 + rng.normal() * 0.073, -0.22, 0.22)
            if state != "walk":
                vx, wz = 0, rate
            request = limits.command(m, vx, wz, yaw, pitch)
            q = m.targets(*request)
            s.step_targets(q)
            t += 1
            peak = max(peak, np.arccos(np.clip(d.body("trunk").xmat[8], -1, 1)))
            if peak > 0.45 or d.qpos[2] < 0.085:
                return seed, t, state, round(np.degrees(peak), 1)
    return seed, t, "pass", round(np.degrees(peak), 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument("--rover", action="store_true")
    args = parser.parse_args()
    with ProcessPoolExecutor(args.workers) as pool:
        runs = list(
            pool.map(simulate, range(args.first_seed, args.first_seed + 9), [args.rover] * 9)
        )
    for seed, ticks, outcome, peak in runs:
        print(f"Seed {seed}   {ticks / 100:6.2f} s   peak tilt {peak:4.1f}°   {outcome}")
    passed = sum(row[2] == "pass" for row in runs)
    print("Completed", passed, "of", len(runs))
    if passed != len(runs):
        raise SystemExit("Balance limit reached during a command transition")


if __name__ == "__main__":
    main()
