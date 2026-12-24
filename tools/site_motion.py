"""Record a short CPU walk for Pages. Regenerate after changing locomotion weights."""

import gzip
import json

from groenie import ROOT
from groenie.c10 import bench_sim
from groenie.lab.locomotion import Locomotion
from groenie.lab.rover import COLORS
from groenie.stream import pose_event


def record():
    sim = bench_sim()
    motor = Locomotion(sim)
    poses = []
    for tick in range(940):
        d = sim.data
        motor.sense(d.sensor("gyro").data, *d.sensordata[-2:])
        speed = 0.076 if 170 <= tick < 750 else 0
        gaze = -0.16 if 50 <= tick < 140 else 0.12 if 480 <= tick < 600 else 0
        target = motor.targets(speed, 0, gaze, 0.09 if speed else 0)
        sim.step_targets(target)
        if tick >= 40 and tick % 4 == 0:
            sim.controller.ring[:] = COLORS["Curious"]
            poses.append(json.loads(pose_event(sim)[5:]))
            if d.body("trunk").xmat[8] < 0.95:
                raise RuntimeError("Unstable motion")
    if -d.qpos[1] < 0.25 or min(d.sensordata[-2:]) < 1:
        raise RuntimeError("Walk did not finish on both feet")
    data = json.dumps(poses, separators=(",", ":"), allow_nan=False).encode()
    (ROOT / "site/motion.json.gz").write_bytes(gzip.compress(data, mtime=0))
    print(len(poses), "poses at 25 Hz,", round(-d.qpos[1], 3), "m")


if __name__ == "__main__":
    record()
