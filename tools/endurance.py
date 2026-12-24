"""Run an uninterrupted office endurance test. No resets or retries."""

import argparse
import json
import time
from collections import Counter
from pathlib import Path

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
    parser.add_argument("--seed", type=int)
    parser.add_argument("--home-at", type=int)
    parser.add_argument("--output", type=Path, help="Save 30-second samples as JSON lines")
    args = parser.parse_args()
    if args.seconds <= 0 or (args.home_at is not None and not 0 < args.home_at < args.seconds):
        parser.error("Use a positive duration and request a return during the trial")
    if args.output:
        args.output.parent.mkdir(exist_ok=True, parents=True)
    t = Trial("rover", {}, delay=args.delay, live=True, seed=args.seed)
    if args.fast_camera:
        t.eye.close()
        t.eye = Camera(t.sim)
        t.explorer.camera_interval = 30
    before = time.monotonic()
    path = 0.0
    phases = Counter()
    last = t.start
    samples = []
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
                sample = json.dumps(
                    {
                        **t.state(),
                        "fall": t.recovery is not None or t.peak >= 45,
                        "contact": t.sim.environment_contact,
                        "wall_s": round(time.monotonic() - before, 1),
                        "path_m": round(path, 2),
                        "phases": phases,
                        "position": t.sim.data.qpos[:2].tolist(),
                        "camera_interval_ms": t.explorer.camera_interval * 10,
                    }
                )
                print(sample, flush=True)
                samples.append(sample)
    finally:
        t.close()
        if args.output:
            args.output.write_text("".join(row + "\n" for row in samples))
    if t.result or t.recovery is not None or t.peak >= 45 or t.sim.environment_contact:
        raise SystemExit(1)
    if args.home_at:
        if t.phase != "Home" or np.linalg.norm(last - t.start) > 0.25 or path < 0.25:
            raise SystemExit(1)
    elif path < 0.01 * args.seconds:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
