"""A desk session at real time. Replay external stimuli, never joint angles or poses."""

import math
import os
import sys

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

import imageio_ffmpeg as ffmpeg
from PIL import Image, ImageDraw, ImageFont

from groenie.c10 import XML, bench_sim
from groenie.desk import Desk
from groenie.media import Cameras

FPS = 25
EVENTS = {
    0: ("arrive", "Someone sits down"),
    6: ("move_ball", "The ball moves"),
    11: ("start", "Task started"),
    14: ("done", "Task succeeded"),
    17: ("start", "Another task started"),
    19: ("failed", "Task failed"),
    22: ("leave", "The person leaves"),
    32: ("arrive", "Someone returns"),
}


def font(size, bold=False):
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default(size=size)


def main():
    sim = bench_sim(visual=True, targets=True)
    camera = Cameras(sim, 720)
    sim.desk = desk = Desk(camera)
    out = XML.parent / "desk.mp4"
    small, normal, title = font(17), font(23), font(28, bold=True)
    writer = ffmpeg.write_frames(
        str(out), (1152, 720), fps=FPS, quality=8, output_params=["-movflags", "+faststart"]
    )
    writer.send(None)
    try:
        sim.advance(300)
        previous = None
        for frame in range(35 * FPS):
            sec = frame / FPS
            if sec in EVENTS:
                kind, note = EVENTS[sec]
                desk.event(kind)
            if 2.4 <= sec < 4.65:
                phase = (sec - 2.4) * math.pi / 2.25
                note = "A hand waves"
                desk.event("hand", yaw=30 * math.sin(phase * 2), pitch=9 * math.cos(phase * 2))
            sim.advance(4)
            if min(sim.data.sensordata[-2:]) < 1:
                raise RuntimeError(f"Unloaded foot at {sec}")
            focus = desk.pet.attention
            if focus != previous:
                print(f"{sec:5.2f} {focus}", flush=True)
                previous = focus
            image = Image.new("RGB", (1152, 720), "#123329")
            image.paste(Image.fromarray(camera.pixels("portrait")))
            eye = Image.fromarray(camera.pixels("head_camera")).resize((368, 207))
            image.paste(eye, (752, 128))
            draw = ImageDraw.Draw(image)
            draw.text((752, 31), "Groenie", font=title, fill="#ccf542")
            draw.text((1120, 40), "v01   /   MuJoCo", anchor="ra", font=small, fill="white")
            draw.text((752, 98), "EYE CAMERA", font=small, fill="#b3c7b9")
            draw.text((752, 378), "SIMULATED EVENT", font=small, fill="#b3c7b9")
            draw.text((752, 410), note, font=normal, fill="white")
            draw.text((752, 494), "ATTENTION", font=small, fill="#b3c7b9")
            draw.text((752, 526), focus, font=title, fill="#ccf542")
            draw.text((752, 632), "Desk pet", font=small, fill="white")
            draw.text((1120, 632), f"{sec:04.1f} s   /   1×", anchor="ra", font=small, fill="white")
            draw.line((752, 678, 1120, 678), fill="#48655b", width=4)
            draw.line((752, 678, 752 + 368 * sec / 35, 678), fill="#ccf542", width=4)
            writer.send(image.tobytes())
    finally:
        writer.close()
        camera.close()
    print(out)


if __name__ == "__main__":
    main()
