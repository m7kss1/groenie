"""Simulation-only exploration measurements. Never sent to a motion controller."""

from collections import deque
from math import hypot

import numpy as np

from ..sim import _RAYS
from .office import office
from .vision import props

STEP = 0.1
SAMPLES = np.arange(0.05, 4.01, 0.05)
SHAPE = (80, 60)


def index(xy):
    return np.floor(np.asarray(xy) / STEP).astype(int) + (40, 30)


def accessible(seed, origin):
    """Flood-fill a 10 cm raster for a 12 cm radius, 33 cm high upright body."""
    x, y = np.ogrid[-3.95:4:STEP, -2.95:3:STEP]
    free = (np.abs(x) < 3.88) & (np.abs(y) < 2.88)

    def block(pos, a, b, yaw=0, circular=False):
        dx, dy = x - pos[0], y - pos[1]
        if circular:
            free[:] &= dx**2 + dy**2 > (a + 0.12) ** 2
        else:
            c, s = np.cos(yaw), np.sin(yaw)
            u = np.maximum(0, np.abs(dx * c + dy * s) - a)
            v = np.maximum(0, np.abs(dy * c - dx * s) - b)
            free[:] &= u * u + v * v > 0.12**2

    for part in office(seed):
        cyl = part.shape == "cylinder"
        if part.solid and part.pos[2] - part.size[1 if cyl else 2] < 0.33:
            block(part.pos, *part.size[:2], part.yaw, cyl)
    for obj in props("rover", seed):
        if obj.position[2] > 0:
            block(
                obj.position,
                obj.dimensions[0] / 2,
                obj.dimensions[1] / 2,
                circular=obj.shape == "sphere",
            )
    start = tuple(index(origin))
    if not free[start]:
        raise ValueError("Start overlaps a fixture")
    mask = np.zeros(SHAPE, bool)
    queue = deque([start])
    mask[start] = True
    while queue:
        i, j = queue.popleft()
        for p in ((i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)):
            if free[p] and not mask[p]:
                mask[p] = True
                queue.append(p)
    return mask


class Survey:
    def __init__(self, seed, origin):
        self.origin = self.last = origin.copy()
        self.walkable = accessible(seed, origin)
        self.total = int(self.walkable.sum())
        self.seen = np.zeros_like(self.walkable)
        self.path = self.radius = self.farthest = 0.0
        self.turns = self.samples = 0

    def observe(self, sim, scan):
        # Use the true sensor transform only for evaluation. Count accessible
        # columns traversed by actual low rays, never a camera's bounding cone.
        sensor = sim.data.site("tof")
        rays = _RAYS @ sensor.xmat.reshape(3, 3).T
        distance = scan.ravel()
        valid = (distance > 0) & np.isfinite(distance)
        lengths = np.where(distance == -1, 4.0, np.where(valid, distance, 0.0))
        rows, cols = np.nonzero(SAMPLES <= lengths[:, None])
        xyz = sensor.xpos + rays[rows] * SAMPLES[cols, None]
        cells = index(xyz[(xyz[:, 2] >= 0) & (xyz[:, 2] <= 0.33), :2])
        cells = cells[((cells >= 0) & (cells < SHAPE)).all(axis=1)]
        self.seen[cells[:, 0], cells[:, 1]] = True

    def update(self, trial):
        self.samples += 1
        self.turns += int(trial.phase in ("Turn", "Orient", "Find path", "Face person"))
        if trial.tick % 100 == 0:
            now = trial.sim.data.qpos[:2].copy()
            self.path += hypot(*(now - self.last))
            self.last = now
            self.radius = hypot(*(now - self.origin))
            self.farthest = max(self.farthest, self.radius)

    def state(self):
        return {
            "path_m": round(self.path, 3),
            "from_start_m": round(self.radius, 3),
            "max_radius_m": round(self.farthest, 3),
            "turn_pct": round(100 * self.turns / max(1, self.samples), 2),
            "surveyed_pct": round(
                100 * int(np.count_nonzero(self.seen & self.walkable)) / self.total, 2
            ),
        }
