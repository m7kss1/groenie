"""Sensor feedback for the v02 stride and v03 residual policy. Simulation only."""

import json
from functools import lru_cache
from math import atan2, cos, sin, tau

import mujoco as mj
import numpy as np

from .. import ROOT
from ..firmware import TICK
from ..walking import PERIOD, Gait

CHECKPOINT = ROOT / "model" / "v03" / "balance.json"
# Each row controls a symmetry-preserving pair of joints. The stride provides
# the nominal angles. The network only supplies small, filtered corrections.
SHAPE = (3, 10)
LIMIT = np.array([0.075, 0.105, 0.085])


@lru_cache
def weights(path=CHECKPOINT):
    data = json.loads(path.read_text())
    w = np.asarray(data["weights"], dtype=float)
    if data["format"] != "groenie.balance.1" or w.shape != SHAPE or not np.isfinite(w).all():
        raise ValueError("Invalid balance checkpoint")
    return w


def bound(x, limit):
    return min(limit, max(-limit, x))


class Feedback:
    """Body orientation and contact state shared by both motion controllers."""

    def __init__(self, home):
        self.home = home.copy()
        self.attitude = np.array([1.0, 0.0, 0.0, 0.0])
        self.rotation = np.zeros(9)
        self.heading = self.pitch = self.roll = self.last_yaw = 0.0
        self.loss = self.catches = 0
        self.recovering = False
        self.support = 0.0
        self.gyro = np.zeros(3)

    def sense(self, gyro, left, right):
        # The lab always initialises upright. Integrate in the body frame.
        mj.mju_quatIntegrate(self.attitude, gyro, TICK)
        mj.mju_quat2Mat(self.rotation, self.attitude)
        m = self.rotation
        yaw = atan2(m[3], m[0])
        delta = yaw - self.last_yaw
        self.heading += atan2(sin(delta), cos(delta))
        self.last_yaw = yaw
        self.pitch = atan2(m[7], m[8])
        self.roll = atan2(-m[6], m[8])
        self.gyro += 0.27 * (gyro - self.gyro)
        self.support += 0.25 * ((left - right) / max(1.0, left + right) - self.support)
        self.loss = self.loss + 1 if left + right < 0.25 else 0
        if self.loss >= 5 or max(abs(self.pitch), abs(self.roll)) > 0.26:
            self.catches += int(not self.recovering)
            self.recovering = True
        elif (
            self.recovering and min(left, right) > 1 and max(abs(self.pitch), abs(self.roll)) < 0.08
        ):
            self.recovering = False


class Stride(Feedback):
    """100 Hz controller. Inputs are body gyro, sole forces and user commands."""

    def __init__(self, home, gait: Gait, policy=None):
        super().__init__(home)
        self.gait = gait
        self.gains = (-0.015, 0.65, -0.045, 0.85)
        self.policy = policy
        self.speed = self.turn = self.power = self.phase = self.steer = 0.0
        self.head = self.home[11:14].copy()
        self.residual = np.zeros(3)
        self.reflex = policy is not None
        self.catch_pitch = 0.0
        self.requested_heading = 0.0

    def targets(self, speed, yaw_rate, gaze=0.0, down=0.0):
        """Forward m/s, yaw rate in rad/s, gaze and downward tilt in radians."""
        if not np.isfinite((speed, yaw_rate, gaze, down)).all():
            raise ValueError("Motion commands must be finite")
        speed = min(0.106, max(0.0, speed))
        yaw_rate = bound(yaw_rate, 0.25)
        if self.recovering:
            speed = yaw_rate = 0.0
        moving = bool(speed or yaw_rate)
        self.power = min(1.0, max(0.0, self.power + (1 if moving else -1) * 1 / 24))
        a = self.power * self.power * (3 - 2 * self.power)
        if not a:
            self.phase = self.turn = self.speed = self.steer = 0.0
            self.requested_heading = self.heading
        if moving:
            if self.phase == 0 and self.power < 0.05:
                self.speed, self.turn = speed, yaw_rate
            self.speed += bound(speed - self.speed, 0.0025)
            self.turn += bound(yaw_rate - self.turn, 0.006)
        self.requested_heading += self.turn * TICK * a
        self.steer += 0.04 * (bound((self.requested_heading - self.heading) * 13, 2.0) - self.steer)
        t = self.phase
        if a:
            self.phase = (t + 1) % PERIOD
        phase = t * tau / PERIOD
        forward = self.gait.travel_mm * self.speed / 0.106
        steer = bound(30 * self.turn + self.steer, 7.0)
        forward = min(forward, 15.5 - abs(steer))
        # Sample the original IK away from its own start and stop ramps.
        q = self.gait.targets(
            self.home, PERIOD + t, 4 * PERIOD, travel=(forward + steer, forward - steer)
        )
        gx, gy, _ = self.gyro
        # Damping and weight transfer remain active without a learned policy.
        p = self.pitch + 0.035 * gx
        r = self.roll + 0.035 * gy
        hip, ankle, bank = bound(0.02 * p, 0.025), bound(0.02 * p, 0.025), bound(-0.015 * r, 0.022)
        if self.policy is not None:
            obs = np.array(
                [
                    self.pitch * 8,
                    self.roll * 8,
                    gx * 0.45,
                    gy * 0.45,
                    self.support,
                    sin(phase),
                    cos(phase),
                    self.speed * 9,
                    self.turn * 4,
                    self.loss > 1,
                ]
            )
            self.residual += 0.28 * (LIMIT * np.tanh(self.policy @ obs) - self.residual)
            hip += self.residual[0]
            ankle += self.residual[1]
            bank += self.residual[2]
        q[2] += hip
        q[7] -= hip
        q[4] += ankle
        q[9] -= ankle
        q[1] += bank
        q[6] += bank
        q[:10] = self.home[:10] + a * (q[:10] - self.home[:10])
        # A toe on a raised edge tilts both soles. Outside the normal pitch
        # envelope, use a filtered ankle response in addition to the policy.
        if self.reflex:
            predicted = self.pitch + 0.05 * gx
            extra = bound(predicted - bound(predicted, 0.092), 0.16)
            self.catch_pitch += 0.18 * (extra - self.catch_pitch)
            for i, gain in ((2, 0.4), (4, 1.3)):
                q[i] += gain * self.catch_pitch
                q[i + 5] -= gain * self.catch_pitch
        # Counter-rotate the camera about the body pitch and roll axes.
        A, B, C, D = self.gains
        goal = self.home[11:14] + [
            bound(down - 0.05 * a * p, 0.40),
            bound(gaze, 0.80),
            bound(-0.08 * a * r, 0.25),
        ]
        self.head += np.clip(0.24 * (goal - self.head), -0.014, 0.014)
        q[11:14] = self.head
        q[11] += a * self.speed / 0.106 * A * sin(2 * phase + B)
        q[13] += a * C * sin(phase + D)
        return q
