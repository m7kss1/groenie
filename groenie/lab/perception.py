"""Segment toys in RGB, project ToF returns into each mask and maintain visual tracks."""

import hashlib
import json
import os
import select
import struct
import subprocess
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from math import atan, atan2, hypot

import cv2
import numpy as np
import onnxruntime as ort

from .. import ROOT
from ..sim import _RAYS
from .advisor import Goal
from .discovery import Discovery, Landmark, angle

DIGEST = "fe8aae3e5b7733327179c721ff23808491e2e6ce94cb3eb738b426cf5c64f921"
SHAPES = ("background", "sphere", "cube", "cylinder")


@lru_cache(maxsize=1)
def network():
    data = (ROOT / "model/v08/masks.onnx").read_bytes()
    if hashlib.sha256(data).hexdigest() != DIGEST:
        raise ValueError("Invalid v08 weights")
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = opts.inter_op_num_threads = 1
    return ort.InferenceSession(data, opts, providers=["CPUExecutionProvider"])


def ranges(scan, focal, rotation=None):
    if scan is None:
        return
    dist = np.ravel(scan)
    valid = np.isfinite(dist) & (dist >= 0.06) & (dist <= 4)
    points = dist[valid, None] * _RAYS[valid] + [0.046, 0.0041, 0.008]
    if rotation is not None:
        # A person's bounding box often includes the floor between the shoes.
        points = points[(points @ rotation.T)[:, 2] > -0.19]
    for x, y, z in points:
        u, v = int(40 - focal * x / (-8 * y)), int(24 - focal * z / (-7.5 * y))
        if 0 <= u < 80 and 0 <= v < 48:
            yield u, v, float(hypot(x, y))


def masks(image, scan, focal):
    rgb = cv2.resize(image, (160, 96), interpolation=cv2.INTER_AREA).astype(np.float32)
    raw = network().run(None, {"rgb": rgb.transpose(2, 0, 1)[None] / 255})[0][0]
    scores = np.exp(raw - raw.max(0))
    scores /= scores.sum(0)
    depth = list(ranges(scan, focal))
    for label in (1, 2, 3):
        _, segments, stats, centers = cv2.connectedComponentsWithStats(
            (scores[label] > 0.65).astype(np.uint8)
        )
        for i, (x, y, w, h, area) in enumerate(stats[1:], 1):
            if area < 25 or not 0.48 < w / h < 1.85 or area < 0.54 * w * h:
                continue
            region = segments == i
            if scores[label, region].mean() < 0.89:
                continue
            col = rgb[::2, ::2][region].mean(0)
            colour = 255 * col / max(35.0, col.max())
            if np.ptp(colour) < 102:
                continue
            cx, cy = centers[i]
            hits = [d for u, v, d in depth if region[v, u]]
            distance = float(np.median(hits)) if hits else None
            yield (
                label,
                colour,
                float(cx * 8 + 3.5),
                float(cy * 7.5 + 3.25),
                float(max(8 * w, 7.5 * h)),
                distance,
                bool(x == 0 or y == 0 or x + w == 80 or y + h == 48),
            )


def marker(image):
    """High-visibility leggings in the guided trial, measured in the head image."""
    pixels = cv2.resize(image, (160, 90)).astype(np.int16)
    r, g, b = pixels.transpose(2, 0, 1)
    y, x = np.where((r > 130) & (b > 80) & (r > g * 2) & (b > g * 2) & (r > b))
    if len(x) < 65 or np.ptp(y) < 8:
        return {}
    left, top, w, h = cv2.boundingRect(np.column_stack((x, y)).astype(np.int32))
    return {
        "person": True,
        "center": [(left + w / 2) / 160, (top + h / 2) / 90],
        "box": [left / 160, top / 90, w / 160, h / 90],
    }


class People:
    """One bounded, asynchronous request. No video is persisted by the worker."""

    def __init__(self):
        self.python = ROOT / "build/people/env/bin/python"
        self.worker = self.job = None
        self.pool = ThreadPoolExecutor(1)
        self.enabled = self.python.is_file() and os.getenv("GROENIE_PEOPLE", "1") != "0"
        self.seen = self.sent = -1000
        self.result = {}

    def infer(self, image):
        if self.worker is None:
            self.worker = subprocess.Popen(
                [self.python, ROOT / "tools/people.py"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
            )
        p = self.worker
        jpg = cv2.imencode(".jpg", cv2.cvtColor(image, cv2.COLOR_RGB2BGR))[1].tobytes()
        p.stdin.write(struct.pack("!I", len(jpg)) + jpg)
        p.stdin.flush()
        if not select.select([p.stdout], [], [], 8)[0]:
            raise TimeoutError
        return json.loads(p.stdout.readline())

    def observe(self, tick, image):
        if self.job and self.job.done():
            try:
                self.result = self.job.result()
                self.seen = self.sent
            except (OSError, ValueError):
                self.enabled = False
            self.job = None
        if self.enabled and not self.job and tick - self.sent >= 50:
            self.sent = tick
            self.job = self.pool.submit(self.infer, image)
        return self.result if tick - self.seen <= 110 else {}

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)
        if self.worker:
            self.worker.terminate()
            self.worker.wait()
            self.worker.stdin.close()
            self.worker.stdout.close()


@dataclass
class Track(Landmark):
    label: int = 0
    depth: float | None = None
    velocity: float = 0.0
    attention: int = 0


class Memory(Discovery):
    def __init__(self, fovy, neutral):
        super().__init__(fovy, neutral)
        self.scan = self.rotation = None
        self.people = People()
        self.social = {}
        self.marker_trial = False
        self.social_frames = {}
        self.last_body = -1000
        self.body_hits = 0
        self.resume_at = self.attend_since = 0
        self.fresh = 0
        self.latest = -1000
        self.offered = None
        self.offer_until = 0

    def close(self):
        super().close()
        self.people.close()

    def social_observation(self, tick, image):
        if not (self.people.enabled or self.marker_trial):
            return {}
        # The detector runs asynchronously. Pair it with depth from the
        # exposure, and never count a repeated result as a new observation.
        self.social_frames[tick] = (self.scan, self.rotation)
        self.social_frames = {k: v for k, v in self.social_frames.items() if tick - k <= 80}
        if self.marker_trial:
            result, seen = marker(image), tick
        else:
            result = self.people.observe(tick, image)
            seen = self.people.seen
        if seen not in self.social_frames:
            self.body_hits = 0
            return {}
        box = result.get("box")
        if not box:
            self.body_hits = 0
            return {**result, "seen": seen}
        x, y, w, h = box
        scan, rotation = self.social_frames[seen]
        hits = sorted(
            d
            for u, v, d in ranges(scan, self.focal, rotation)
            if x <= (u + 0.5) / 80 <= x + w and y <= (v + 0.5) / 48 <= y + h
        )
        near = [d for d in hits if d - hits[0] < 0.23]
        distance = float(np.median(near)) if len(near) >= 2 else None
        if seen != self.last_body:
            consecutive = (
                seen - self.last_body <= 70 and abs(x + w / 2 - getattr(self, "body_x", 0)) < 0.2
            )
            self.body_hits = (self.body_hits + 1 if consecutive else 1) if distance else 0
            self.last_body = seen
            self.body_x = x + w / 2
        return {**result, "seen": seen, "depth": distance, "confirmed": self.body_hits >= 2}

    def track(self, tick, image, heading, joints):
        self.latest = tick
        self.social = self.social_observation(tick, image)
        self.fresh = 0
        for label, colour, x, y, size, depth, clipped in masks(image, self.scan, self.focal):
            ray = np.array([319.5 - x, -self.focal, 179.5 - y])
            if self.rotation is not None:
                a, b, c = self.rotation @ ray
                bearing, down = atan2(a, -b), atan2(-c, hypot(a, b))
            else:
                bearing = heading + joints[12] + atan(ray[0] / self.focal)
                down = joints[11] - self.neutral - atan(ray[2] / self.focal)
            candidates = []
            for item in self.objects.values():
                age = tick - item.last
                if age <= 0 or item.label != label:
                    continue
                delta = abs(angle(bearing - item.bearing - item.velocity * min(30, age)))
                chroma = np.linalg.norm(item.colour - colour)
                if chroma < (54 if age <= 30 else 32) and (
                    delta < 0.35 or age > 30 and chroma < 24
                ):
                    candidates.append((chroma + 45 * delta, item.key))
            if candidates:
                item = self.objects[min(candidates)[1]]
                age = tick - item.last
                item.velocity = (
                    (0.55 * item.velocity + 0.45 * angle(bearing - item.bearing) / age)
                    if age <= 20
                    else 0.0
                )
                if age > 50 and item.hits >= 3:
                    self.matches += 1
                item.colour = 0.9 * item.colour + 0.1 * colour
            elif clipped:
                continue
            else:
                self.serial += 1
                item = Track(self.serial, colour, bearing, down, tick, label=label)
                self.objects[item.key] = item
            returning = tick - item.last >= 120
            item.last = tick
            item.hits += 1
            if item.hits == 3:
                self.fresh += 1
                if not self.enabled:
                    item.name = SHAPES[label]
            item.bearing, item.down, item.depth = bearing, down, depth
            item.error = atan(hypot(ray[0], ray[2]) / self.focal)
            item.box = x, y, size
            # A large, new silhouette close to the camera earns a brief look.
            # Only camera evidence can trigger it. Do not follow a stale plan
            # made for a different object before the silhouette appeared.
            if (
                self.enabled
                and (item.hits == 3 or returning)
                and depth is not None
                and depth < 0.55
                and item.error < 0.22
                and size > 88
            ):
                self.offered = item.key
                self.offer_until = tick + 450
                self.goal = None
                if self.pending:
                    self.pending.cancel()
                    self.pending = None
                self.started = tick - 300
            if self.goal and self.goal.target == item.key:
                item.attention += 10
                if item.error < 0.19:
                    item.studied += 10
        ranked = sorted(
            self.objects.values(),
            key=lambda o: (o.last == tick, bool(o.name), o.last, o.hits),
            reverse=True,
        )
        self.objects = {o.key: o for o in ranked[:16] if o.hits >= 3 or o.last == tick}
        if not self.enabled:
            visible = [
                o
                for o in self.objects.values()
                if o.name and o.last == tick and o.studied < 240 and o.attention < 520
            ]
            if self.goal and tick - self.attend_since >= 550:
                self.resume_at = tick + 1100
            if visible and tick >= self.resume_at:
                if self.goal is None:
                    self.attend_since = tick
                best = min(
                    visible,
                    key=lambda o: (not (self.goal and o.key == self.goal.target), -o.box[2]),
                )
                self.goal = Goal("watch", best.key, "Inspect an unfamiliar shape")
            else:
                if self.goal and tick - self.attend_since > 120:
                    self.resume_at = tick + 750
                self.goal = None

    def offer(self, tick):
        item = self.objects.get(self.offered)
        if item and tick < self.offer_until and tick - item.last < 20:
            return item
        return None

    def snapshot(self, tick):
        items = super().snapshot(tick)
        fresh = self.offer(tick)
        if fresh:
            return tuple(i for i in items if i.key == fresh.key)
        return items

    def command(self, tick, heading, clearance):
        fresh = self.offer(tick)
        if fresh and (not self.goal or self.goal.target != fresh.key):
            return (
                "Observe",
                0.0,
                0.0,
                float(np.clip(angle(fresh.bearing - heading), -0.6, 0.6)),
                float(np.clip(fresh.down, -0.3, 0.35)),
            )
        if not self.enabled and self.goal:
            item = self.objects[self.goal.target]
            return (
                "Watch",
                0.0,
                0.0,
                float(np.clip(angle(item.bearing - heading), -0.6, 0.6)),
                float(np.clip(item.down, -0.3, 0.35)),
            )
        cmd = super().command(tick, heading, clearance)
        if cmd and cmd[0] == "Approach":
            distance = self.objects[self.goal.target].depth
            if distance is None or distance < 0.46:
                return "Watch", 0.0, 0.0, *cmd[3:]
        return cmd

    def state(self):
        target = self.objects.get(self.goal.target) if self.goal else None
        return {
            **super().state(),
            "person_range_m": round(self.social.get("depth") or -1, 3),
            "person": self.social.get("person", False),
            "gesture": self.social.get("gesture", ""),
            "people_enabled": self.people.enabled,
            "object_range_m": round(target.depth, 3)
            if target and target.last == self.latest and target.depth is not None
            else -1.0,
        }
