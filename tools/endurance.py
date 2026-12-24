"""Run an uninterrupted office endurance test. No resets or retries."""

import argparse
import json
import time
from collections import Counter

import cv2
import mujoco as mj
import numpy as np

from groenie.lab.trial import Trial
from groenie.lab.vision import present


class Camera:
    """Render at network resolution when running the accelerated local suite."""

    def __init__(self, sim):
        self.sim = sim
        sim.model.vis.quality.offsamples = 1
        self.renderer = mj.Renderer(sim.model, height=90, width=160)
        self.options = mj.MjvOption()
        self.options.geomgroup[2] = 0

    def pixels(self, name):
        self.renderer.update_scene(self.sim.data, camera=name, scene_option=self.options)
        for flag in (mj.mjtRndFlag.mjRND_FOG, mj.mjtRndFlag.mjRND_SHADOW):
            self.renderer.scene.flags[flag] = 0
        return cv2.resize(self.renderer.render(), (640, 360), interpolation=cv2.INTER_NEAREST)

    def close(self):
        self.renderer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=1800)
    parser.add_argument("--delay", type=int, default=20, choices=(16, 20, 24))
    parser.add_argument("--fast-camera", action="store_true")
    parser.add_argument("--home-at", type=int)
    args = parser.parse_args()
    t = Trial("rover", {}, delay=args.delay, live=True)
    if args.fast_camera:
        t.eye.close()
        t.eye = Camera(t.sim)
        t.explorer.camera_interval = 30
    before = time.monotonic()
    path = 0.0
    phases = Counter()
    last = t.start
    try:
        while t.tick < args.seconds * 100 and not t.result:
            if t.tick % 12000 in (1100, 2050):
                t.presented = t.tick % 12000 == 1100
                present(t.sim, t.presented, "0ed18a")
            if args.home_at and t.tick == args.home_at * 100:
                t.explorer.go_home()
            t.step(None)
            phases[t.phase] += 1
            if t.tick % 100 == 0:
                pos = t.sim.data.qpos[:2].copy()
                path += np.linalg.norm(pos - last)
                last = pos
            if t.result or t.tick % 3000 == 0 or t.tick == args.seconds * 100:
                print(
                    json.dumps(
                        {
                            **t.state(),
                            "wall_s": round(time.monotonic() - before, 1),
                            "path_m": round(path, 2),
                            "phases": phases,
                            "position": last.tolist(),
                        }
                    ),
                    flush=True,
                )
    finally:
        t.close()
    if args.home_at:
        if t.result or t.phase != "Home" or np.linalg.norm(last - t.start) > 0.25 or path < 0.25:
            raise SystemExit(1)
    elif t.result or path < 0.01 * args.seconds:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
