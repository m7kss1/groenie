"""Film a fresh, real-time v01 patrol with a tracking camera and an office overview."""

import argparse
import os
import sys

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

import imageio_ffmpeg as ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from groenie.lab.office import office_sim
from groenie.lab.studio import OUTPUT
from groenie.lab.trial import SCENARIOS, Trial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, default="office")
    parser.add_argument("--seconds", type=int, default=60)
    args = parser.parse_args()
    trial = Trial(args.scenario, {})
    name = {
        "office": "PATROL",
        "track": "FOLLOW BALL",
        "recover": "OCCLUSION",
        "select": "PICK BLUE",
    }[trial.mode]
    # The renderer mirrors the measured poses. Only the trial steps the physics.
    visual = office_sim(visual=True, mode=trial.mode)
    m = visual.model
    m.vis.quality.shadowsize = 2048
    m.vis.map.shadowscale = 11
    m.vis.map.shadowclip = 15
    m.light_castshadow[0] = 1
    m.vis.headlight.ambient[:] = 0.51
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    opt = mj.MjvOption()
    opt.geomgroup[3:] = 0
    size = 1152, 648
    font = ImageFont.load_default(size=20)
    small = ImageFont.load_default(size=16)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    writer = ffmpeg.write_frames(
        str(OUTPUT / f"{trial.mode}.mp4"),
        size,
        fps=25,
        quality=8,
        macro_block_size=8,
        output_params=["-movflags", "+faststart"],
    )
    writer.send(None)
    try:
        with mj.Renderer(m, height=size[1], width=size[0]) as renderer:
            while not trial.result and trial.tick < args.seconds * 100:
                if trial.tick % 4 == 0:
                    t = trial.tick / 100
                    wide = t < 1.8 and not trial.tracker
                    visual.data.mocap_pos[:] = trial.sim.data.mocap_pos
                    visual.data.qpos[:] = trial.sim.data.qpos
                    mj.mj_forward(m, visual.data)
                    m.vis.map.znear = (0.02 if wide else 0.398) / m.stat.extent
                    cam.azimuth = -126 if wide else 139
                    cam.elevation = -43 if wide else -17
                    cam.distance = 11 if wide else 0.76
                    cam.lookat[:] = [0, 0, 0.7] if wide else [*visual.data.qpos[:2], 0.171]
                    if trial.tracker:
                        m.vis.map.znear = 0.03 / m.stat.extent
                        cam.azimuth = -156
                        cam.elevation = -22
                        cam.distance = 1.19
                        cam.lookat[:] = [0, -0.32, 0.19]
                    renderer.update_scene(visual.data, camera=cam, scene_option=opt)
                    renderer.scene.flags[mj.mjtRndFlag.mjRND_FOG] = 0
                    frame = Image.fromarray(renderer.render())
                    draw = ImageDraw.Draw(frame)
                    draw.rounded_rectangle((24, 23, 349, 72), 9, fill="#183530")
                    draw.text((40, 36), "Groenie   /   v01", font=font, fill="white")
                    draw.text((202, 39), name, font=small, fill="#d2ff3f")
                    draw.rounded_rectangle((861, 574, 1128, 625), 9, fill="#183530")
                    draw.text((879, 591), f"{t:05.2f} s    1x", font=small, fill="white")
                    draw.text((1107, 600), trial.phase, font=font, fill="#d2ff3f", anchor="rm")
                    writer.send(np.asarray(frame).tobytes())
                trial.step(None)
        print(trial.state())
    finally:
        writer.close()
        trial.close()


if __name__ == "__main__":
    main()
