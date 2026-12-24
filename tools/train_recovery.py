"""Cross-entropy search for a get-up trajectory in the free-base MuJoCo model."""

import json
from multiprocessing import Pool

import mujoco as mj
import numpy as np

from groenie import ROOT
from groenie.lab.learn import Course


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


if __name__ == "__main__":
    rng = np.random.default_rng(705)
    with Pool(10, initializer=init) as p:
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
