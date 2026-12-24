"""Local 2D SLAM with stance odometry, gravity-aligned ToF scans and grid routing."""

import heapq
from collections import Counter
from math import atan2, cos, hypot, pi, sin

import numpy as np

from ..sim import _RAYS

STEP = 0.08
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))


NEAR = tuple((i, j) for i in range(-2, 3) for j in range(-2, 3))


def corridor(start, end, free):
    """Trace a straight path, rejecting corner cuts and unobserved cells."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    steps = 2 * max(abs(dx), abs(dy))
    previous = start
    line = []
    for i in range(1, steps + 1):
        pos = (start[0] + round(dx * i / steps), start[1] + round(dy * i / steps))
        if pos == previous:
            continue
        x, y = pos
        crossed = {pos, (previous[0], y), (x, previous[1])} - {start}
        if not crossed.issubset(free):
            return []
        line.append(pos)
        previous = pos
    return line


def angle(x):
    return (x + pi) % (2 * pi) - pi


def cell(point):
    return tuple(round(v / STEP) for v in point)


def frame(orientation, joints):
    """Head frame in the local map from estimated torso attitude and encoders."""
    p, y, r = joints[11] - joints[10], joints[12], joints[13]
    rx = np.array([[1, 0, 0], [0, cos(p), -sin(p)], [0, sin(p), cos(p)]])
    rz = np.array([[cos(y), -sin(y), 0], [sin(y), cos(y), 0], [0, 0, 1]])
    ry = np.array([[cos(r), 0, sin(r)], [0, 1, 0], [-sin(r), 0, cos(r)]])
    return orientation.reshape(3, 3) @ rx @ rz @ ry


class Grid:
    """Map coordinates follow the CAD axes. Forward is negative Y at startup."""

    def __init__(self):
        self.xy = np.zeros(2)
        self.correction = np.zeros(2)
        self.odds = Counter()
        self.confirmed = {}
        self.visits = Counter()
        self.cliffs = set()
        self.objects = {}
        self.path = []
        self.destination = None
        self.trail = [(0.0, 0.0)]
        self.retracing = False
        self.danger = False
        self.scans = self.matches = 0
        self.anchor = np.zeros(2)
        self.yaw = 0.0
        self.floor_clear = False
        self.obstructed = False

    def align(self, points):
        # Match only to occupied evidence from earlier viewpoints.
        if len(points) < 6 or np.linalg.norm(self.xy - self.anchor) < 0.09:
            return
        self.anchor = self.xy.copy()
        cells = {cell(p) for p in points}
        if len(cells) < 4:
            return
        scores = {}
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                scores[dx, dy] = sum(self.odds[x + dx, y + dy] >= 4 for x, y in cells)
        best = max(scores, key=scores.get)
        if scores[best] >= max(4, scores[0, 0] + 3):
            adjustment = 0.3 * STEP * np.array(best)
            self.xy += adjustment
            self.correction += adjustment
            self.matches += 1

    def observe(self, odom, heading, rotation, scan):
        self.xy = np.asarray(odom) + self.correction
        self.yaw = heading
        self.scans += 1
        rays = _RAYS @ rotation.T
        dist = np.asarray(scan).ravel()
        valid = np.isfinite(dist) & (dist >= 0.06) & (dist <= 4)
        start = self.xy + (rotation @ np.array([0.023, -0.054, 0.0]))[:2]
        dz = rays[:, 2]
        # With no downward view, never assume that an unseen floor is traversable.
        probes = (dz < -0.38) & (abs(_RAYS[:, 0]) < 0.24)
        z = 0.252 + dz * dist
        drops = probes & (~valid | (z < -0.065))
        self.danger = bool(drops.sum() >= 2)
        self.floor_clear = bool((probes & valid & (np.abs(z) < 0.05)).sum() >= 2)
        for v in rays[drops]:
            self.cliffs.add(cell(start - 0.25 * v[:2] / v[2]))
        points = rays[:, :2] * dist[:, None] + start
        walls = valid & (z > 0.035) & (z < 0.35)
        # Casters move below the ToF field of view at short range. Keep earlier
        # evidence inside the projected walking corridor through the next stop.
        self.obstructed = bool(np.any(walls & (dist < 0.46) & (abs(_RAYS[:, 0]) < 0.31)))
        self.align(points[walls])
        # Reproject from the corrected origin before integrating this frame.
        new_start = self.xy + (rotation @ np.array([0.023, -0.054, 0.0]))[:2]
        points += new_start - start
        start = new_start
        occupied = {cell(p) for p in points[walls]}
        lengths = np.where(valid & (z < 0.35) & ~drops, np.minimum(2.5, dist - 0.04), 0)
        ids, steps = np.nonzero(np.arange(1, 32) <= (lengths / STEP)[:, None])
        projected = np.rint(start / STEP + rays[ids, :2] * (steps + 1)[:, None]).astype(int)
        free = set(map(tuple, projected.tolist()))
        here = cell(self.xy)
        self.visits[here] += 1
        free.add(here)
        for k in free - occupied:
            self.odds[k] = max(-8, self.odds[k] - 1)
        for k in occupied:
            self.odds[k] = min(10, self.odds[k] + 3)
            if self.odds[k] >= 9 and all(
                (k[0] + i, k[1] + j) not in occupied for i, j in DIRECTIONS
            ):
                self.confirmed[k] = self.scans
        # A desk leg can slip between rays. Clear readings on either side
        # then erase its 8 cm cell before the hood passes it. Keep a short
        # braking veto without leaving a permanent obstacle on the map.
        self.confirmed = {k: seen for k, seen in self.confirmed.items() if self.scans - seen < 70}
        fwd = np.array([sin(heading), -cos(heading)])
        side = np.array([cos(heading), sin(heading)])
        for k in self.recent_obstacles():
            offset = np.array(k) * STEP - self.xy
            if 0.045 < offset @ fwd < 0.32 and abs(offset @ side) < 0.17:
                self.obstructed = True
                break
        if not self.obstructed:
            for k in self.confirmed:
                offset = np.array(k) * STEP - self.xy
                if self.odds[k] < 0 and 0.14 < offset @ fwd < 0.235 and abs(offset @ side) < 0.10:
                    self.obstructed = True
                    break

    def recent_obstacles(self):
        x, y = cell(self.xy)
        for i in range(x - 4, x + 5):
            for j in range(y - 4, y + 5):
                if self.odds[i, j] >= 4 or (i, j) in self.cliffs:
                    yield i, j

    def landmark(self, key, bearing, distance):
        if distance is None:
            return
        pos = self.xy + np.array([sin(bearing), -cos(bearing)]) * distance
        old = self.objects.get(key)
        self.objects[key] = pos if old is None else 0.65 * old + 0.35 * pos

    def plan(self, target=None):
        """Shortest safe path to home, a landmark standoff or an unexplored frontier."""
        start = cell(self.xy)
        blocked = {k for k, v in self.odds.items() if v >= 2} | self.cliffs
        unsafe = {(x + i, y + j) for x, y in blocked for i in (-1, 0, 1) for j in (-1, 0, 1)}
        free = {k for k, v in self.odds.items() if v < 0} - unsafe
        # Commit to an observable corridor until the goal is reached, mapped
        # or blocked. New observations can invalidate it on every scan.
        explore = target is None
        if not explore:
            self.destination = None
        if explore and self.destination in free:
            x, y = self.destination
            if hypot(x - start[0], y - start[1]) >= 4 and self.unknown(x, y):
                target = self.destination
        if target is not None and start != target:
            direct = corridor(start, target, free)
            if direct:
                self.path = direct
                return direct
        queue = [(0, start)]
        parent = {start: None}
        cost = {start: 0}
        candidates = []
        while queue:
            d, pos = heapq.heappop(queue)
            if d != cost[pos]:
                continue
            x, y = pos
            neighbours = [(x + i, y + j) for i, j in DIRECTIONS]
            if target is not None:
                error = hypot(x - target[0], y - target[1])
                if error <= 1.5:
                    candidates.append((d + error, pos))
            elif d >= 3 and any(k not in self.odds for k in neighbours):
                turn = abs(angle(atan2(x - start[0], start[1] - y) - self.yaw))
                # Prefer useful sight lines over nearby gaps between depth rays.
                fresh = self.unknown(x, y)
                visited = sum(min(3, self.visits[x + i, y + j]) for i, j in NEAR)
                gain = 0.17 * fresh + 0.32 * min(14, d)
                cost_to_view = 0.12 * d + 3.9 * turn + 0.22 * visited
                candidates.append((cost_to_view - gain, pos))
            for k in neighbours:
                if k in free and d + 1 < cost.get(k, 1e9):
                    parent[k] = pos
                    cost[k] = d + 1
                    heapq.heappush(queue, (d + 1, k))
        self.path = []
        if explore and target is not None and not candidates:
            self.destination = None
            return self.plan()
        if candidates:
            end = min(candidates)[1]
            if explore:
                self.destination = end
            shortcut = corridor(start, end, free)
            if shortcut:
                self.path = shortcut
                return self.path
            while end != start:
                self.path.append(end)
                end = parent[end]
            self.path.reverse()
        return self.path

    def unknown(self, x, y):
        return sum((x + i, y + j) not in self.odds for i, j in NEAR)

    def remember(self):
        if hypot(*(self.xy - self.trail[-1])) > 0.14:
            self.trail.append(tuple(self.xy))

    def route(self):
        if not self.path:
            return None
        if self.retracing:
            # At crossings prefer the oldest nearby outbound step. A gap in
            # the trail falls back to the grid. An unreachable goal stays blocked.
            for i, point in enumerate(self.trail):
                if hypot(*(self.xy - point)) < 0.4:
                    x, y = self.trail[max(0, i - 1)] - self.xy
                    return angle(atan2(x, -y) - self.yaw)
        look = self.path[min(4 if self.destination else 2, len(self.path) - 1)]
        x, y = np.array(look) * STEP - self.xy
        return angle(atan2(x, -y) - self.yaw)

    def packet(self):
        return {
            "cell_m": STEP,
            "xy": self.xy.tolist(),
            "heading": self.yaw,
            "occupied": [list(k) for k, v in self.odds.items() if v >= 2],
            "free": [list(k) for k, v in self.odds.items() if v < 0],
            "path": self.path,
            "cliffs": list(self.cliffs),
            "objects": {str(k): v.tolist() for k, v in self.objects.items()},
        }
