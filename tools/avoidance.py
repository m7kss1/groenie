"""Film the bounded v01 ToF demonstration with a fixed overhead camera."""

import os
import sys

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

import imageio_ffmpeg as ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from groenie.model import XML
from groenie.navigation import navigate
from groenie.sim import bench_sim


def main():
    sim = bench_sim(visual=True, targets=True)
    view = mj.MjvCamera()
    view.type = mj.mjtCamera.mjCAMERA_FREE
    view.azimuth = 153
    view.elevation = -37
    view.distance = 1.025
    view.lookat[:] = (0.065, -0.20, 0.135)
    option = mj.MjvOption()
    option.geomgroup[3:] = 0
    size = (960, 720)
    font = ImageFont.load_default(size=20)
    small = ImageFont.load_default(size=15)
    out = XML.parent / "avoidance.mp4"
    writer = ffmpeg.write_frames(
        str(out), size, fps=25, quality=8, output_params=["-movflags", "+faststart"]
    )
    writer.send(None)
    try:
        with mj.Renderer(sim.model, height=size[1], width=size[0]) as renderer:

            def capture(tick, mode):
                if tick % 4:
                    return
                renderer.update_scene(sim.data, camera=view, scene_option=option)
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.rounded_rectangle((24, 23, 275, 68), 10, fill="#143129")
                draw.text((40, 34), "Groenie   /   v01", font=font, fill="white")
                draw.text((195, 34), "1x", font=font, fill="#d2ff3f")
                draw.rounded_rectangle((24, 541, 174, 697), 10, fill="#143129")
                draw.text((38, 551), "Depth   /   8 x 8", font=small, fill="white")
                for i, row in enumerate(sim.tof()):
                    for j, r in enumerate(row):
                        x, y = 39 + 15 * j, 573 + 14 * i
                        color = (
                            "#355147"
                            if r < 0
                            else "#ff874b"
                            if r < 0.30
                            else "#c3f342"
                            if r < 0.65
                            else "#628f73"
                        )
                        draw.rounded_rectangle((x, y, x + 12, y + 11), 2, fill=color)
                draw.rounded_rectangle((771, 648, 935, 697), 10, fill="#143129")
                draw.text((853, 672), mode, font=font, fill="#d2ff3f", anchor="mm")
                if tick in (0, 240, 900):
                    frame.save(out.with_name(f"view-{tick}.png"))
                writer.send(np.asarray(frame).tobytes())

            print(navigate(sim, capture))
    finally:
        writer.close()


if __name__ == "__main__":
    main()
