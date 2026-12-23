"""Film the same control loop as the studio. Optional, invoked by make clip."""

import os
import sys

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

import imageio_ffmpeg as ffmpeg

from . import ROOT
from .media import Cameras
from .sim import Command, Simulation

sequence = [
    (Command(), 58),
    (Command("curious", 17), 35),
    (Command("working", 0, -1), 35),
    (None, 35),
    (Command("success", 15), 42),
    ("nudge", 36),
    (Command("alert", 6, 2), 22),
    (Command(), 20),
]


def main():
    sim = Simulation()
    cameras = Cameras(sim, 800)
    writer = ffmpeg.write_frames(
        str(ROOT / "build/Groenie-C09.mp4"),
        (800, 800),
        fps=25,
        quality=8,
        output_params=["-movflags", "+faststart"],
    )
    writer.send(None)
    try:
        sim.advance(80)
        for motion, count in sequence:
            if motion == "nudge":
                sim.nudge()
            elif motion is None:
                if not cameras.aim_at_ball():
                    raise RuntimeError("Missing calibration ball")
            else:
                sim.set_command(motion)
            for _ in range(count):
                sim.advance(4)
                writer.send(cameras.pixels("portrait"))
    finally:
        writer.close()
        cameras.close()


if __name__ == "__main__":
    main()
