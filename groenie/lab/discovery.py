"""Visual discovery from head-camera pixels, encoders and the body gyro."""

import os
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from math import atan, atan2, cos, degrees, hypot, radians, sin, tan

import cv2
import httpx
import numpy as np

from .advisor import _POOL, Sighting, caption, discover
from .stride import bound

_VISION = ThreadPoolExecutor(max_workers=1, thread_name_prefix="groenie-vision")


def angle(a):
    return atan2(sin(a), cos(a))


def regions(image):
    """Propose compact surfaces bounded by colour edges, without a palette or class list."""
    small = cv2.resize(image, (160, 90), interpolation=cv2.INTER_AREA).astype(np.float32)
    # Discount shading while retaining contrast on achromatic surfaces.
    rgb = (small * 255 / (small.max(2, keepdims=True) + 60)).astype(np.uint8)
    gradient = cv2.morphologyEx(rgb, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
    interior = (gradient.max(axis=2) < 31).astype(np.uint8)
    _, labels, stats, centers = cv2.connectedComponentsWithStats(interior, connectivity=4)
    for i in np.argsort(-stats[:, 4]):
        x, y, w, h, area = map(int, stats[i])
        if not i or not 150 <= area <= 4100 or not 0.48 < w / h < 2.1 or area < 0.55 * w * h:
            continue
        colour = rgb[labels == i].mean(0)
        # Repeated background surfaces like wall panels are poor landmarks.
        if cv2.inRange(rgb, colour - 18, colour + 18).astype(bool).sum() > area * 3.5:
            continue
        clipped = x == 0 or y == 0 or x + w == 160 or y + h == 90
        cx, cy = centers[i] * 4 + 1.5
        yield colour, float(cx), float(cy), 4 * max(w, h), clipped


def crop(image, x, y, size):
    r = round(size * 0.77)
    patch = image[max(0, round(y) - r) : round(y) + r, max(0, round(x) - r) : round(x) + r]
    if max(patch.shape) > 176:
        patch = cv2.resize(patch, (176, 176), interpolation=cv2.INTER_AREA)
    return cv2.imencode(".jpg", cv2.cvtColor(patch, cv2.COLOR_RGB2BGR))[1].tobytes()


@dataclass
class Landmark:
    key: int
    colour: np.ndarray
    bearing: float
    down: float
    last: int
    hits: int = 0
    studied: int = 0
    name: str = ""
    error: float = 0.0
    box: tuple = ()


class Discovery:
    def __init__(self, fovy, neutral):
        self.focal = 180 / tan(radians(fovy / 2))
        self.neutral = neutral
        self.enabled = os.getenv("GROENIE_NVIDIA") == "1"
        self.objects = {}
        self.serial = self.decisions = self.matches = 0
        self.samples = self.detections = self.error_sum = 0
        self.pending = self.goal = self.labels = None
        self.noticed = -1000
        self.pause_gaze = (0.0, 0.0)
        self.started = self.issued = self.captured = -1000
        self.status = "Observing" if self.enabled else "Local exploration"

    def close(self):
        for job in (self.pending, self.labels):
            if job:
                job.cancel()

    def track(self, tick, image, heading, joints):
        for colour, x, y, size, clipped in regions(image):
            yaw = atan((319.5 - x) / self.focal)
            pitch = atan((y - 179.5) / self.focal)
            bearing = heading + joints[12] + yaw
            down = joints[11] - self.neutral + pitch
            candidates = []
            for item in self.objects.values():
                if item.last == tick:
                    continue
                distance = np.linalg.norm(item.colour - colour)
                delta = abs(angle(item.bearing - bearing))
                if distance < 32 and delta < (0.28 if tick - item.last <= 20 else 0.65):
                    candidates.append((distance + 65 * delta, item.key))
            if candidates:
                item = self.objects[min(candidates)[1]]
                if tick - item.last > 50 and item.name:
                    self.matches += 1
            elif clipped:
                continue
            else:
                self.serial += 1
                item = Landmark(self.serial, colour, bearing, down, tick)
                self.objects[item.key] = item
            item.hits += 1
            item.last = tick
            item.bearing, item.down, item.error = bearing, down, hypot(yaw, pitch)
            item.box = (x, y, size)
            if self.goal and self.goal.target == item.key and item.error < 0.19:
                item.studied += 10
        # Reserve space for new observations even after the memory is full.
        ranked = sorted(
            self.objects.values(),
            key=lambda o: (o.last == tick, bool(o.name), o.last, o.hits),
            reverse=True,
        )
        self.objects = {o.key: o for o in ranked[:16] if o.hits >= 3 or o.last == tick}

    def snapshot(self, tick):
        return tuple(
            Sighting(o.key, o.name, (tick - o.last) / 100, o.studied / 100)
            for o in self.objects.values()
            if o.name and tick - o.last <= 1500
        )[:6]

    def observe(self, tick, image, heading, joints, clearance):
        self.track(tick, image, heading, joints)
        target = self.objects.get(self.goal.target) if self.goal else None
        if target:
            self.samples += 1
            if target.last == tick:
                self.detections += 1
                self.error_sum += degrees(target.error)
        if not self.enabled:
            return
        if self.goal and tick - self.issued >= 500:
            self.goal = None
        # Labels belong to persistent tracks. Motor goals use a separate, fresh snapshot.
        self.identify(tick, image, joints)
        self.choose(tick, clearance)

    def identify(self, tick, image, joints):
        if self.labels and self.labels.done():
            try:
                for key, name in self.labels.result().items():
                    if key in self.objects and tick - self.captured < 500:
                        self.objects[key].name = name
            except (httpx.HTTPError, ValueError, TypeError, KeyError, IndexError):
                self.status = "Vision offline"
            self.labels = None
        # Pause briefly for new foreground detail while the models run.
        # This reflex cannot pick a target or move the robot toward it.
        if tick - self.noticed > 650 and any(
            o.last == tick and o.hits == 3 and o.error < 0.35 and o.box[2] >= 68
            for o in self.objects.values()
        ):
            self.noticed = tick
            self.pause_gaze = (joints[12], joints[11] - self.neutral)
        if self.labels is None and tick - self.captured >= 200:
            fresh = sorted(
                (o for o in self.objects.values() if o.last == tick and o.hits >= 3 and not o.name),
                key=lambda o: o.error,
            )
            if fresh:
                self.captured = tick
                self.labels = _VISION.submit(
                    caption, {o.key: crop(image, *o.box) for o in fresh[:2]}
                )

    def choose(self, tick, clearance):
        if self.pending and self.pending.done():
            try:
                goal = self.pending.result()
                if tick - self.started < 500:
                    self.goal = goal
                    self.issued = self.started
                    self.decisions += 1
                    self.status = "Cosmos + Nemotron"
                else:
                    self.status = "Expired"
            except (httpx.HTTPError, ValueError, TypeError, KeyError, IndexError):
                self.status = "Local fallback"
                self.goal = None
            self.pending = None
        if tick - self.noticed < 300 and any(
            o.last == tick and o.hits >= 3 and o.error < 0.35 and not o.name
            for o in self.objects.values()
        ):
            return
        if self.pending is None and tick - self.started >= 300:
            items = self.snapshot(tick)
            if not items:
                return
            previous = "none"
            if self.goal:
                previous = self.goal.action
                if self.goal.target:
                    previous += f"_{self.goal.target}"
            self.started = tick
            self.pending = (
                _POOL.submit(discover, items, clearance, previous, self.context)
                if getattr(self, "context", "")
                else _POOL.submit(discover, items, clearance, previous)
            )

    def command(self, tick, heading, clearance):
        if not self.enabled or self.status in ("Local fallback", "Vision offline"):
            return None
        if not self.decisions and tick < 650 and self.status == "Observing":
            return "Observe", 0.0, 0.0, 0.0, 0.20
        if self.issued < self.noticed and tick - self.noticed < 400:
            return "Observe", 0.0, 0.0, *self.pause_gaze
        if not self.goal:
            return None
        item = self.objects.get(self.goal.target)
        if item is None:
            return None
        yaw = angle(item.bearing - heading)
        pitch = bound(item.down, 0.35)
        if tick - item.last >= 10:
            if self.goal.action != "seek":
                if tick - item.last < 60:
                    return "Hold", 0.0, 0.0, bound(yaw, 0.65), pitch
                return None
            return "Seek", 0.0, bound(yaw * 0.4, 0.16), bound(yaw, 0.65), pitch
        if self.goal.action == "approach" and clearance > 0.43 and abs(yaw) < 0.65:
            return "Approach", 0.076, bound(yaw * 0.29, 0.11), bound(yaw, 0.49), pitch
        turn = bound(yaw * 0.35, 0.14) if abs(yaw) > 0.68 else 0.0
        return "Watch", 0.0, turn, bound(yaw, 0.68), pitch

    def focus(self, tick):
        target = self.objects.get(self.goal.target) if self.goal else None
        visible = bool(target and tick - target.last <= 10)
        return {
            "object": target.name if target else "",
            "visible": visible,
            "acquisitions": self.matches,
            "coverage_pct": round(100 * self.detections / max(1, self.samples), 1),
            "error_deg": round(degrees(target.error), 2) if visible else -1,
            "mean_error_deg": round(self.error_sum / self.detections, 2) if self.detections else -1,
        }

    def state(self):
        names = [obj.name for obj in self.objects.values() if obj.name]
        return {
            "planner": self.status,
            "decisions": self.decisions,
            "intent": self.goal.action if self.goal else "",
            "reason": self.goal.reason if self.goal else "",
            "scene": ", ".join(names),
            "remembered": len(names),
            "reacquired": self.matches,
        }
