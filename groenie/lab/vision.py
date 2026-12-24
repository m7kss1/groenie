"""Scripted stimuli in the world and a separate, image-only head controller."""

from dataclasses import dataclass
from math import atan, cos, degrees, radians, sin, tan, tau

import mujoco as mj
import numpy as np

from .office import INK, rgb

SAMPLE_COLOR = "19c680"
VISION = ("track", "recover", "select")


@dataclass(frozen=True)
class Stimulus:
    name: str
    color: str
    dimensions: tuple
    position: tuple
    shape: str = "box"


def props(mode, seed=None):
    if mode == "person":
        from .pedestrian import pedestrian

        return pedestrian()
    if mode in ("discover", "neural", "rover"):
        # Static floor objects. Only the simulator and renderer know their poses.
        # The four keep-outs on the generated floor sit in the cross aisle.
        y = -0.12 if seed is not None else -0.77
        side = 2.28 if seed is not None else 1.29
        return [
            Stimulus("prop_a", "f7c018", (0.18,) * 3, (0.225, y, 0.09), "sphere"),
            Stimulus("prop_b", "9640ef", (0.145,) * 3, (-0.225, y + 0.03, 0.0725)),
            Stimulus(
                "prop_c", "2e5ad9", (0.15,) * 3, (side, -0.04 if seed is not None else -0.35, 0.075)
            ),
            Stimulus(
                "prop_d",
                "d83252",
                (0.16,) * 3,
                (-side - 0.06, -0.04 if seed is not None else -0.35, 0.08),
                "sphere",
            ),
            Stimulus("sample", SAMPLE_COLOR, (0.105, 0.105, 0.15), (0, 0, -2), "cylinder"),
        ]
    if mode == "follow":
        return [Stimulus("orange_ball", "ff4408", (0.112,) * 3, (0, -0.78, 0.22), "sphere")]
    if mode not in VISION:
        return []
    objects = [Stimulus("orange_ball", "ff4408", (0.112,) * 3, (0, -0.63, 0.24), "sphere")]
    if mode == "select":
        objects.append(Stimulus("blue_cube", "2653ff", (0.105,) * 3, (0, -0.73, 0.32)))
    if mode == "recover":
        objects.append(Stimulus("screen", INK, (0.19, 0.024, 0.52), (0, -0.39, 0.26)))
    return objects


def add_props(spec, mode, seed=None):
    for obj in props(mode, seed):
        body = spec.worldbody.add_body(name=obj.name, pos=obj.position, mocap=True)
        size = np.asarray(obj.dimensions) / 2
        if obj.shape == "cylinder":
            size = [size[0], size[2], 0]
        body.add_geom(
            name=obj.name,
            group=1,
            type={
                "sphere": mj.mjtGeom.mjGEOM_SPHERE,
                "box": mj.mjtGeom.mjGEOM_BOX,
                "cylinder": mj.mjtGeom.mjGEOM_CYLINDER,
            }[obj.shape],
            size=size,
            rgba=[*rgb(obj.color), 1],
            contype=1,
            conaffinity=0,
        )


def present(sim, show, color=SAMPLE_COLOR):
    """Place a sample once, as if held up by a person. Send no event to the controller."""
    pos = sim.data.mocap_pos[sim.model.body("sample").mocapid[0]]
    if show:
        sim.model.geom("sample").rgba[:3] = rgb(color)
        camera = sim.data.camera("head_camera")
        pos[:] = camera.xpos - 0.47 * camera.xmat.reshape(3, 3)[:, 2]
        pos[2] = max(0.17, pos[2])
    else:
        pos[:] = [0, 0, -2]
    mj.mj_fwdPosition(sim.model, sim.data)


def move_props(sim, mode, t):
    # All stimuli are externally moved, as if presented by a person.
    pose = sim.data.mocap_pos
    if mode == "follow":
        # A hand presents a ball, takes it away, then shows it again.
        lift = min(1.0, max(0.0, min(t - 7, 10 - t))) + min(1.0, max(0.0, t - 15))
        pose[0] = (
            0.145 * sin(tau * t / 7.0),
            -0.78 + 0.045 * sin(tau * t / 6),
            0.215 + 0.55 * lift,
        )
    elif mode == "recover":
        pose[0] = (-0.36 * cos(tau * t / 10), -0.68, 0.235)
    elif mode == "select":
        pose[0] = (-0.29 * sin(tau * t / 4.5), -0.53, 0.165 + 0.035 * sin(tau * t / 3))
        pose[1] = (0.34 * sin(tau * t / 7), -0.73, 0.33 + 0.045 * sin(tau * t / 5))
    else:
        pose[0] = (
            0.325 * sin(tau * t / 6.5),
            -0.63 + 0.06 * sin(tau * t / 4),
            0.25 + 0.11 * sin(tau * t / 4.75),
        )
    mj.mj_fwdPosition(sim.model, sim.data)


def detect(image, blue):
    """Use only the saturated foreground in the RGB camera. Reject small specks."""
    r, g, b = image.transpose(2, 0, 1).astype(np.int16)
    mask = (
        ((b > 125) & (b > 2 * g) & (b > 3 * r)) if blue else ((r > 135) & (r > 3 * g) & (r > 5 * b))
    )
    rows, cols = np.nonzero(mask)
    if len(rows) < 100:
        return None
    return float(cols.mean()), float(rows.mean())


class Tracker:
    """Hold briefly on dropout, then scan. No access to mocap poses or target timing."""

    def __init__(self, home, blue, fovy):
        self.home = home.copy()
        self.goal = home.copy()
        self.pose = home.copy()
        self.blue = blue
        self.focal = 180 / tan(radians(fovy / 2))
        self.phase = "Looking"
        self.last_seen = None
        self.visible = False
        self.error = 0.0
        self.acquisitions = self.detections = self.samples = 0
        self.errors = []
        self.center = None

    def observe(self, image, joints, t):
        self.samples += 1
        self.center = detect(image, self.blue)
        self.visible = self.center is not None
        if not self.visible:
            self.error = 0.0
            missing = t - (self.last_seen or 0)
            if missing > 0.35:
                self.phase = "Searching"
                self.goal[12] = 0.45 * sin(2.2 * (missing - 0.35))
                self.goal[11] = self.home[11]
            else:
                self.phase = "Holding"
            return
        if self.last_seen is None or t - self.last_seen > 0.35:
            self.acquisitions += 1
        self.last_seen = t
        self.detections += 1
        x, y = self.center
        yaw = atan((319.5 - x) / self.focal)
        pitch = atan((y - 179.5) / self.focal)
        self.goal[12] = np.clip(joints[12] + 0.85 * yaw, -0.85, 0.85)
        self.goal[11] = np.clip(joints[11] + 0.85 * pitch, 0.02, 0.72)
        self.phase = "Tracking"
        self.error = degrees(np.hypot(yaw, pitch))
        self.errors.append(self.error)

    def targets(self):
        delta = self.goal - self.pose
        self.pose += np.clip(0.24 * delta, -0.016, 0.016)
        return self.pose

    def metrics(self):
        return {
            "object": "Blue cube" if self.blue else "Orange ball",
            "visible": self.visible,
            "acquisitions": self.acquisitions,
            "coverage_pct": round(100 * self.detections / max(1, self.samples), 1),
            "error_deg": round(self.error, 2) if self.visible else -1,
            "mean_error_deg": round(float(np.mean(self.errors)), 2) if self.errors else -1,
        }
