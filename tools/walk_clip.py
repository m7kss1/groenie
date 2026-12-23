"""Tracking camera with a stationary 10 cm floor scale. No physics changes."""

from contextlib import contextmanager

import imageio_ffmpeg as ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from groenie.walking import SETTLE

SIZE = (960, 720)


def ruler(scene, forward):
    # Render-only marks, added after the physics step. The floor is still a plane.
    start = round(forward * 10)
    for i in range(start - 10, start + 11):
        for side in (-1, 1):
            geom = scene.geoms[scene.ngeom]
            major = i % 5 == 0
            mj.mjv_initGeom(
                geom,
                mj.mjtGeom.mjGEOM_BOX,
                np.array([0.037 if major else 0.019, 0.0015, 0.00005]),
                np.array([side * 0.16, -i * 0.10, 0.00012]),
                np.eye(3).ravel(),
                np.array([0.13, 0.28, 0.21, 0.9 if major else 0.43], dtype=np.float32),
            )
            scene.ngeom += 1


@contextmanager
def film(sim, output, revision="C09"):
    camera = mj.MjvCamera()
    camera.type = mj.mjtCamera.mjCAMERA_FREE
    camera.elevation = -12
    camera.distance = 0.535
    camera.lookat[:] = (0, 0, 0.155)
    option = mj.MjvOption()
    option.geomgroup[3:] = 0
    font = ImageFont.load_default(size=21)
    writer = ffmpeg.write_frames(
        str(output), SIZE, fps=25, quality=8, output_params=["-movflags", "+faststart"]
    )
    writer.send(None)
    try:
        with mj.Renderer(sim.model, height=SIZE[1], width=SIZE[0]) as renderer:

            def capture(tick, steps, progress):
                camera.lookat[0] += 0.06 * (sim.data.qpos[0] - camera.lookat[0])
                camera.lookat[1] += 0.06 * (sim.data.qpos[1] - 0.015 - camera.lookat[1])
                if (tick + SETTLE) % 4:
                    return
                blend = min(1, max(0, (tick - 190) / 470))
                camera.azimuth = 60 - 43 * blend**2 * (3 - 2 * blend)
                renderer.update_scene(sim.data, camera=camera, scene_option=option)
                # Keep the original key lights over the walking lane as the camera travels.
                for light in renderer.scene.lights[: renderer.scene.nlight]:
                    if not light.headlight:
                        light.pos[:2] += camera.lookat[:2]
                ruler(renderer.scene, progress)
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.text((28, 24), f"Groenie   /   {revision}", fill="#17362c", font=font)
                draw.text(
                    (SIZE[0] - 28, 24), "MuJoCo   /   1x", fill="#17362c", font=font, anchor="ra"
                )
                draw.rounded_rectangle(
                    (24, SIZE[1] - 65, 272, SIZE[1] - 21), radius=10, fill="#17362c"
                )
                draw.text(
                    (41, SIZE[1] - 56), f"{max(0, progress):.2f} m", fill="#cff53b", font=font
                )
                draw.text(
                    (151, SIZE[1] - 56),
                    "1 step" if steps == 1 else f"{steps} steps",
                    fill="white",
                    font=font,
                )
                writer.send(np.asarray(frame).tobytes())

            yield capture
    finally:
        writer.close()
