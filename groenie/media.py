"""Off-screen cameras and calibration target detection."""

import io
import math

import mujoco as mj
import numpy as np
from PIL import Image

from .firmware import Command

VIEWS = ("portrait", "front", "side", "rear")


class Cameras:
    def __init__(self, sim, size=640):
        self.sim = sim
        self.size = size
        self.renderers = {}

    def pixels(self, view):
        onboard = view == "head_camera"
        if not onboard and view not in VIEWS:
            raise ValueError(f"Unknown camera: {view}")
        if onboard not in self.renderers:
            w, h = (640, 360) if onboard else (self.size, self.size)
            self.renderers[onboard] = mj.Renderer(self.sim.model, height=h, width=w)
        renderer = self.renderers[onboard]
        option = mj.MjvOption()
        # The card is just for the sensors. The lens sits inside its CAD envelope.
        option.geomgroup[1] = onboard
        option.geomgroup[2] = not onboard
        renderer.update_scene(self.sim.data, camera=view, scene_option=option)
        renderer.scene.flags[mj.mjtRndFlag.mjRND_FOG] = not onboard
        renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = not onboard
        return renderer.render()

    def capture(self, view="portrait", encoding="PNG"):
        buffer = io.BytesIO()
        Image.fromarray(self.pixels(view)).save(buffer, format=encoding, quality=91)
        return buffer.getvalue()

    @staticmethod
    def _orange(rgb):
        r, g, b = rgb.transpose(2, 0, 1)
        return np.nonzero((r > 165) & (g < 155) & (b < 100))

    def objects(self):
        """Classify only the two known calibration targets in a fresh frame."""
        rgb = self.pixels("head_camera")
        _, cols = self._orange(rgb)
        r, g, b = rgb.transpose(2, 0, 1)
        seen = set()
        if len(cols) >= 64:
            seen.add("an orange ball")
        if np.count_nonzero((r > 145) & (g > 175) & (b < 110)) >= 64:
            seen.add("a striped panel")
        return seen

    def ball_bearing(self):
        """World angles in degrees from the orange blob and the eye orientation."""
        rgb = self.pixels("head_camera")
        rows, cols = self._orange(rgb)
        if len(rows) < 64:
            return None
        height, width = rgb.shape[:2]
        fovy = self.sim.model.camera("head_camera").fovy[0]
        focal = height / (2 * math.tan(math.radians(fovy) / 2))
        ray = [cols.mean() + 0.5 - width / 2, height / 2 - rows.mean() - 0.5, -focal]
        rotation = self.sim.data.camera("head_camera").xmat.reshape(3, 3)
        x, y, z = rotation @ ray
        yaw = math.degrees(math.atan2(x, -y))
        pitch = math.degrees(math.atan2(z, math.hypot(x, y)))
        return float(np.clip(yaw, -40, 40)), float(np.clip(pitch, -12, 12))

    def aim_at_ball(self):
        """One visual correction using the orange blob and the eye orientation."""
        angles = self.ball_bearing()
        if angles is None:
            return False
        self.sim.set_command(Command("idle", *angles))
        return True

    def close(self):
        for renderer in self.renderers.values():
            renderer.close()
        self.renderers.clear()
