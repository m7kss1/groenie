"""Cross-entropy search for a get-up trajectory in the free-base MuJoCo model."""

import argparse
import json
from multiprocessing import Pool

import mujoco as mj
import numpy as np

from groenie import ROOT
from groenie.lab.learn import Course
from groenie.lab.recovery import Recovery


def init():
    global s
    s = Course().build()


def run(args):
    side, qs = args
    s.reset()
    d = s.data
    h = s.controller.target.copy()
    d.qpos[3:7] = [0.7071, side * 0.7071, 0.0, 0.0]
    d.qpos[2] = 0.108
    mj.mj_forward(s.model, d)
    for _ in range(90):
        s.step_targets(h)
    high = -10
    for row in qs:
        q = h.copy()
        q[2:5] += row[:3]
        q[7:10] -= row[:3]
        q[10:12] += row[3:5]
        q = np.clip(q, *s.motors.bounds.T)
        for _ in range(17):
            s.step_targets(q)
    score = 0
    for t in range(92):
        s.step_targets(h)
        m = d.body("trunk").xmat
        value = d.qpos[2] * 8 + m[8] - abs(m[7]) * 0.12
        high = max(value, high)
        if t > 65:
            score += value / 26
    return score + 0.6 * high, score, high, d.qpos[2], m[8]


def score_roll(sequence):
    peak = 0.0
    for delay in (16, 20, 24):
        sim = Course(delay=delay).build()
        d = sim.data
        home = sim.controller.target.copy()
        d.qpos[3:7] = [0.7071, -0.7071, 0.0, 0.0]
        d.qpos[2] = 0.108
        mj.mj_forward(sim.model, d)
        motion = Recovery()
        motion.roll = sequence
        for _ in range(540):
            motion.step(sim, home)
            if motion.result:
                break
        if motion.result != "Recovered after fall" or d.body("trunk").xmat[8] < 0.98:
            return float("inf")
        peak = max(peak, sim.peak_load)
    return peak


def search_roll(workers):
    """Select the smallest worst-case load across three delays on level ground."""
    sim = Course().build()
    home = sim.controller.target[:14]
    sigma = np.array([0.5, 0.4, 1.3, 1.1, 1.2] * 2 + [0.65, 0.5, 1.1, 0.4])
    samples = np.random.default_rng(515).normal(size=(64, 6, 14)) * sigma
    samples[0] = 0
    candidates = (np.clip(samples + home, *sim.motors.bounds[:14].T) - home).round(8)
    with Pool(workers) as pool:
        scores = pool.map(score_roll, candidates)
    best = int(np.argmin(scores))
    if not np.isfinite(scores[best]):
        raise RuntimeError("No roll passed all three servo delays")
    out = ROOT / "build/learning/roll.json"
    out.parent.mkdir(exist_ok=True, parents=True)
    out.write_text(json.dumps(candidates[best].tolist(), indent=2) + "\n")
    print("Selected", best, "peak load", round(scores[best], 1), "N")


def search_rise(workers):
    rng = np.random.default_rng(705)
    with Pool(workers, initializer=init) as p:
        for side in (-1, 1):
            mean = np.zeros((4, 5))
            sd = np.tile([1.0, 1.0, 1.0, 0.55, 0.4], (4, 1))
            best = -10
            for i in range(52):
                a = mean + rng.normal(size=(64, *mean.shape)) * sd
                a[0] = mean
                r = np.array(list(p.imap(run, [(side, row) for row in a])))
                ix = np.argsort(-r[:, 0])[:9]
                if best < r[ix[0], 0]:
                    print(side, i, r[ix[0]].round(4), flush=True)
                    best = r[ix[0], 0]
                    if side == 1 and r[ix[0], 4] > 0.993 and r[ix[0], 3] > 0.115:
                        out = ROOT / "build/learning/rise.json"
                        out.parent.mkdir(exist_ok=True, parents=True)
                        out.write_text(json.dumps(a[ix[0]].tolist(), indent=2) + "\n")
                mean = a[ix].mean(0)
                sd = np.maximum(0.035, 0.65 * sd + 0.35 * a[ix].std(0))
                if r[ix[0], 4] > 0.993 and r[ix[0], 3] > 0.115:
                    break


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--roll", action="store_true")
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args()
    if args.roll:
        search_roll(args.workers)
    else:
        search_rise(args.workers)
