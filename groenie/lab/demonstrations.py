"""Record teacher demonstrations offline for the v06 recurrent head."""

import argparse
from math import cos, sin, tau
from multiprocessing import Pool

import numpy as np

from groenie.c10 import PROFILE
from groenie.lab.patrol import office_gait
from groenie.lab.stride import Stride, weights
from groenie.walking import PERIOD, Gait

from .learn import Course
from .neural import CACHE, ORDER
from .policy import TO_DUCK


def sample(seed):
    rng = np.random.default_rng(seed)
    c = Course(
        delay=int(rng.choice([16, 20, 24])),
        volts=rng.uniform(4.72, 5.25),
        mass=rng.uniform(0.94, 1.065),
        friction=rng.uniform(0.62, 1.08),
        carpet=seed % 8 == 0,
    )
    s = c.build()
    d = s.data
    home = s.controller.target.copy()
    motor = Stride(home, office_gait(Gait.load(PROFILE)), weights())
    for _ in range(30):
        s.step_targets(home)
    off = np.zeros(14)
    rows = []
    hidden = np.array([0.0, 1.0, 0.0])
    for k in range(5):
        speed, turn = [
            (0.106, 0),
            (0.106, 0),
            (rng.uniform(0.058, 0.106), rng.uniform(-0.11, 0.11)),
            (0, rng.choice([-1, 1]) * rng.uniform(0.08, 0.26)),
            (0, rng.choice([-1, 1]) * 0.22),
            (0.074, rng.choice([-1, 1]) * 0.1),
        ][rng.integers(6)]
        gaze = rng.uniform(-0.25, 0.25)
        down = rng.uniform(0.05, 0.26)
        if k == 0 and seed % 2 == 0:
            speed, turn = 0.106, 0
        n = int(rng.integers(52, 171))
        m = int(rng.integers(40, 74)) if rng.random() < 0.78 else 0
        for j in range(n + m):
            if j >= n:
                speed = turn = 0.0
            gyro = d.sensor("gyro").data
            motor.sense(gyro, *d.sensordata[-2:])
            # Isaac Lab observation, recurrent state, motion request, next state and targets.
            x = np.r_[
                TO_DUCK @ gyro,
                TO_DUCK @ -motor.rotation[6:9],
                d.qpos[s.qaddr[ORDER]] - home[ORDER],
                d.qvel[s.motors.dofs[ORDER]],
                off,
                speed,
                0.0,
                turn,
                0.0,
                down,
                gaze,
                np.zeros(7),
            ]
            q = motor.targets(speed, turn, gaze, down)
            off = q[ORDER] - home[ORDER]
            phase = tau * motor.phase / PERIOD
            next_hidden = [sin(phase), cos(phase), motor.power] if motor.power else [0.0, 1.0, 0.0]
            rows.append(
                np.r_[
                    x,
                    hidden,
                    float(bool(speed or turn)),
                    motor.speed * 9.434,
                    motor.turn * 4 + motor.steer * (4 / 30),
                    motor.support,
                    next_hidden,
                    (q - home)[:10],
                ]
            )
            hidden = next_hidden
            s.step_targets(q)
            if d.body("trunk").xmat[8] < 0.95:
                return np.asarray(rows[:-12], np.float32)
    return np.asarray(rows, np.float32)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    with Pool(args.workers) as workers:
        data = np.concatenate([rows for rows in workers.imap(sample, range(120)) if len(rows)])
    CACHE.mkdir(exist_ok=True, parents=True)
    np.save(CACHE / "demos.npy", data)
    print(f"Recorded {len(data)} samples across 120 trials.")


if __name__ == "__main__":
    main()
