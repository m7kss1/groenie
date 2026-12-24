"""Film a fresh office trial with a tracking camera and an office overview."""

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
from groenie.lab.scenarios import CATALOG
from groenie.lab.studio import OUTPUT
from groenie.lab.trial import SCENARIOS, Trial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, default="office")
    parser.add_argument("--seconds", type=int, default=60)
    args = parser.parse_args()
    trial = Trial(args.scenario, {})
    name = CATALOG[trial.scenario].title.upper()
    version = trial.state().get("controller", "v01")
    # The renderer mirrors the measured poses. Only the trial steps the physics.
    visual = office_sim(visual=True, mode=trial.visual_mode)
    m = visual.model
    m.vis.quality.shadowsize = 2048
    m.vis.map.shadowscale = 11
    m.vis.map.shadowclip = 15
    m.light_castshadow[0] = 1
    m.vis.headlight.ambient[:] = 0.51
    if trial.scenario == "person":
        # A cutaway for the spectator camera only. The sensor still sees all desks.
        for i in range(m.ngeom):
            if m.geom(i).name.startswith("office_") and m.geom_pos[i, 0] > 0.35:
                m.geom_group[i] = 5
        m.vis.quality.offsamples = 1
        m.vis.quality.shadowsize = 1024
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    opt = mj.MjvOption()
    opt.geomgroup[3:] = 0
    size = 1152, 648
    font = ImageFont.load_default(size=20)
    small = ImageFont.load_default(size=16)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    writer = ffmpeg.write_frames(
        str(OUTPUT / f"{trial.scenario}.mp4"),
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
                    visual.data.mocap_quat[:] = trial.sim.data.mocap_quat
                    visual.data.qpos[:] = trial.sim.data.qpos
                    mj.mj_forward(m, visual.data)
                    m.vis.map.znear = (0.02 if wide else 0.398) / m.stat.extent
                    cam.azimuth = -126 if wide else 139
                    cam.elevation = -43 if wide else -17
                    cam.distance = 11 if wide else 0.76
                    cam.lookat[:] = [0, 0, 0.7] if wide else [*visual.data.qpos[:2], 0.171]
                    if trial.scenario == "person":
                        # Frame both subjects. Keep the missing walker's space in view.
                        m.vis.map.znear = 0.03 / m.stat.extent
                        zoom = np.clip(min(t - 3, 32 - t) / 3, 0, 1)
                        zoom = zoom**2 * (3 - 2 * zoom)
                        cam.azimuth = 151 + 10 * zoom
                        cam.elevation = -11
                        cam.distance = 3.1 - 1.16 * zoom
                        x, y = visual.data.qpos[:2]
                        cam.lookat[:] = [x, y - 0.52, 0.81 - 0.38 * zoom]
                    elif trial.mode in ("neural", "rover", "discover", "follow"):
                        m.vis.map.znear = 0.03 / m.stat.extent
                        cam.azimuth = 19
                        cam.elevation = -12
                        cam.distance = 1.12
                        cam.lookat[:] = [*visual.data.qpos[:2], 0.235]
                        cam.lookat[1] -= 0.29
                    elif trial.tracker:
                        m.vis.map.znear = 0.03 / m.stat.extent
                        cam.azimuth = -156
                        cam.elevation = -22
                        cam.distance = 1.19
                        cam.lookat[:] = [0, -0.32, 0.19]
                    renderer.update_scene(visual.data, camera=cam, scene_option=opt)
                    renderer.scene.flags[mj.mjtRndFlag.mjRND_FOG] = 0
                    frame = Image.fromarray(renderer.render())
                    draw = ImageDraw.Draw(frame)
                    label_width = max(349, 220 + draw.textlength(name, font=small))
                    draw.rounded_rectangle((24, 23, label_width, 72), 9, fill="#183530")
                    draw.text((40, 36), f"Groenie   /   {version}", font=font, fill="white")
                    draw.text((202, 39), name, font=small, fill="#d2ff3f")
                    draw.rounded_rectangle((861, 574, 1128, 625), 9, fill="#183530")
                    draw.text((879, 591), f"{t:05.2f} s    1x", font=small, fill="white")
                    draw.text((1107, 600), trial.phase, font=font, fill="#d2ff3f", anchor="rm")
                    if trial.mode in ("neural", "rover", "discover", "follow"):
                        if trial.tick % 20 == 0:
                            inset = Image.fromarray(trial.eye.pixels("head_camera")).resize(
                                (256, 144)
                            )
                        frame.paste(inset, (872, 24))
                        draw.rectangle((872, 168, 1127, 200), fill="#183530")
                        state = trial.state()
                        draw.text((883, 174), state["planner"], font=small, fill="white")
                        draw.text(
                            (1114, 184), state["intent"], anchor="rm", font=small, fill="#d2ff3f"
                        )
                        if trial.mode in ("discover", "neural", "rover") and state["reason"]:
                            line = f"{state['object'] or 'Explore'}  /  {state['reason']}"
                            width = draw.textlength(line, font=small)
                            draw.rounded_rectangle((24, 574, 58 + width, 625), 9, fill="#183530")
                            draw.text((40, 589), line, font=small, fill="white")
                    writer.send(np.asarray(frame).tobytes())
                trial.step(None)
        print(trial.state())
    finally:
        writer.close()
        trial.close()


if __name__ == "__main__":
    main()
