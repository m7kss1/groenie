"""Hierarchical motion. A PPO actor modulates the Isaac Lab recurrent leg policy."""

import json
from pathlib import Path

import numpy as np

from .. import ROOT
from .neural import NeuralWalk

CHECKPOINT = ROOT / "model/v07/policy.json"
TERRAIN = ROOT / "model/v16/terrain.json"
ACTIONS = 7
INPUTS = 9
HORIZON = 72


def load_policy(path=CHECKPOINT):
    config = json.loads(Path(path).read_text())
    matrix = np.asarray(config["actor"], dtype=np.float32)
    if (
        config["format"] != "groenie.ppo.1"
        or matrix.shape != (ACTIONS, INPUTS)
        or not np.isfinite(matrix).all()
    ):
        raise ValueError("Invalid locomotion policy")
    return matrix


class Locomotion(NeuralWalk):
    """Bounded, symmetric residuals driven by learned recurrent state and body feedback."""

    # Stopping after a tight curve can tip the camera over the toes.
    pivot_limit = 0.20
    moving_turn_limit = 0.05
    moving_speed_limit = 0.078

    def __init__(self, sim, policy=None, *, terrain=False):
        super().__init__(sim)
        self.terrain = terrain and sim.motors.config.delay_ms == 24
        checkpoint = TERRAIN if self.terrain else CHECKPOINT
        if self.terrain:
            self.moving_speed_limit = 0.076
        self.policy = load_policy(checkpoint) if policy is None else policy
        self.camera = np.zeros(4)
        if policy is None:
            cfg = json.loads(checkpoint.read_text())
            self.camera = np.array(cfg["camera"])
            balance = np.array(cfg["balance"])
            if (
                self.camera.shape != (4,)
                or balance.shape != (6,)
                or not np.isfinite(np.r_[self.camera, balance]).all()
            ):
                raise ValueError("Invalid camera or balance weights")
            self.net = {**self.net, "balance": balance}
        self.actions = np.zeros(ACTIONS)
        self.goal = np.zeros(ACTIONS)
        self.update = 0
        self.skill = 0
        self.offset = np.zeros(2)

    def inputs(self, skill):
        return np.array(
            [
                *(float(i == skill) for i in range(5)),
                self.pitch * 2,
                self.roll * 2,
                self.support * 0.1,
                self.power * 0.18,
            ],
            np.float32,
        )

    def move(self, vx, vy, wz, gaze=0.0, down=0.18, *, sample=None):
        if not np.isfinite([vx, vy, wz, gaze, down]).all():
            raise ValueError("Invalid velocity")
        # A pivot, forward travel and each additional travel direction are separate skills.
        skill = (2 if vy > 0 else 3) if abs(vy) > abs(vx) else (1 if vx < 0 else (0 if vx else 4))
        active = bool(vx or vy or wz) and not self.recovering
        if active:
            if skill != self.skill or self.update % HORIZON == 0:
                self.skill = skill
                self.goal = np.tanh(self.policy @ self.inputs(skill) if sample is None else sample)
                self.update = 0
            self.update += 1
        else:
            self.update = 0
        self.actions += 0.12 * (self.goal - self.actions)
        self.translate = active and skill in (1, 2, 3)
        q = super().targets(max(0, vx) if skill == 0 else 0, wz, gaze, down)
        if not self.power:
            self.actions.fill(0)
            self.offset.fill(0)
            return q
        a = self.actions
        x, y = self.memory[:2] * self.power
        stride, side = (0.125, 0.080) if self.skill in (1, 2, 3) else (0.006, 0.003)
        lateral = side * (a[1] * y + 0.4 * a[2] * x)
        fore = stride * a[0] * y
        lift = 0.045 * a[3]
        q[1] += lateral
        q[6] -= lateral
        for i, sign in ((0, 1), (5, -1)):
            bend = sign * lift * max(0.0, -sign * x) ** 2
            q[i + 2] += fore + bend
            q[i + 3] += 2 * bend
            q[i + 4] += -fore + bend
            q[i] += 0.02 * a[4] * x
        # The last two actor outputs control camera damping during locomotion.
        predicted = np.array([self.pitch, self.roll]) + 0.04 * self.gyro[:2]
        self.offset += np.clip(-0.46 * a[5:] * predicted * self.power - self.offset, -0.006, 0.006)
        q[11] += self.offset[0]
        q[13] += self.offset[1]
        u, v, j, k = self.camera if self.skill != 1 else (0.0, 0.0, 0.0, 0.0)
        x, y = self.memory[:2]
        q[11] += self.power * (u * 2 * x * y + v * (y * y - x * x))
        q[13] += self.power * (j * x + k * y)
        limited = np.clip(q, *self.sim.motors.bounds.T)
        self.clipped += int(np.any(limited != q))
        return limited

    def targets(self, speed, yaw_rate, gaze=0.0, down=0.0):
        return self.move(speed, 0.0, yaw_rate, gaze, down)
