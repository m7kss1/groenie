"""Groenie v06. Frozen Isaac Lab actors and a learned recurrent leg controller."""

import io
from functools import lru_cache
from hashlib import sha256

import mujoco as mj
import numpy as np

from .. import ROOT
from .stride import Feedback, bound

CACHE = ROOT / "build" / "isaac"
HEAD = ROOT / "model" / "v06" / "walk.npz"
DIGESTS = {
    "velocity": "1c0faa9654d6d6862d4f9174bf08214d8ab4ac037b1cc7ef130b1012a18b4fed",
    "avoid": "97101602c2ed391f5a028e39577eaae2843b372aad7b16c527854fca2fd8b282",
    "walk": "c12fc42a95c7384b04c68252069aec485668230d9689614e2b53889bec13ebd8",
}
# Isaac Lab's servo order is left leg, head, right leg. The jaw is independent.
ORDER = np.r_[0:5, 10:14, 5:10]
# Convert trunk axes to the forward, left, up frame of the Isaac Lab observations.
TO_ISAAC = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])


@lru_cache
def parameters(name):
    path = HEAD if name == "walk" else CACHE / (name + ".npz")
    if not path.is_file():
        raise ValueError(f"Missing {path.name}. Run make isaac-setup first.")
    data = path.read_bytes()
    if sha256(data).hexdigest() != DIGESTS[name]:
        raise ValueError(f"Unexpected v06 model file {path.name}")
    with np.load(io.BytesIO(data), allow_pickle=False) as archive:
        return dict(archive)


def actor(weights, obs, *, navigation=False):
    """Isaac Lab RSL-RL empirical normalization and deterministic actor layers."""
    x = (obs - weights["obs_normalizer._mean"][0]) / (weights["obs_normalizer._std"][0] + 0.01)
    for layer in ("mlp.0.", "mlp.2.", "mlp.4."):
        x = weights[layer + "weight"] @ x + weights[layer + "bias"]
        if navigation:
            if layer != "mlp.4.":
                x = np.tanh(x)
        else:
            x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
    if not np.isfinite(x).all():
        raise ValueError("Non-finite Isaac Lab output")
    return x


def body_observation(sim, feedback):
    d = sim.data
    return np.concatenate(
        (
            TO_ISAAC @ d.sensor("gyro").data,
            TO_ISAAC @ -feedback.rotation[6:9],
            d.qpos[sim.qaddr[ORDER]] - feedback.home[ORDER],
            d.qvel[sim.motors.dofs[ORDER]],
        )
    ).astype(np.float32)


TWIST_MIRROR = np.array([1, -1, -1], np.float32)


def reflect(obs):
    """Reflect a navigation observation about the robot's sagittal plane."""
    other = obs.copy()
    other[:6] *= [-1, 1, -1, 1, -1, 1]  # angular velocity, gravity
    for start in (6, 20):
        q = obs[start : start + 14]
        other[start : start + 5] = -q[9:]
        other[start + 7 : start + 9] = -q[7:9]
        other[start + 9 : start + 14] = -q[:5]
    for start in (34, 37, 50):
        other[start : start + 3] *= TWIST_MIRROR
    # Each frame contains a depth map followed by its validity mask.
    other[53:-10] = obs[53:-10].reshape(10, 2, 8, 8)[:, :, :, ::-1].ravel()
    return other


class Navigator:
    """10 frames of ToF history and proprioception to a twist correction at 50 Hz."""

    def __init__(self):
        self.weights = parameters("avoid")
        self.action = np.zeros(3, np.float32)
        self.command = np.zeros(3, np.float32)
        self.velocity = None
        self.frames = np.zeros((10, 128), np.float32)
        self.age = np.ones(10, np.float32)
        self.count = 0

    def predict(self, obs):
        logits = actor(self.weights, obs, navigation=True)
        # Expected value of the three bounded beta distributions in the export.
        alpha, beta = 1 + np.logaddexp(0, logits.reshape(2, 3))
        return 2 * alpha / (alpha + beta) - 1

    def infer(self, body, scan, age, speed, yaw_rate):
        valid = np.isfinite(scan) & (scan >= 0.12) & (scan <= 4.0)
        if not 0 <= age <= 0.25:
            valid.fill(False)
        self.frames[:-1] = self.frames[1:]
        self.frames[-1, :64] = np.where(valid, scan, 0.0).ravel()
        self.frames[-1, 64:] = valid.ravel()
        self.age[:-1] = self.age[1:]
        self.age[-1] = age if 0 <= age <= 0.25 else 1.0
        previous = body[20:] if self.velocity is None else self.velocity
        self.velocity = body[20:].copy()
        request = np.array([speed, 0.0, yaw_rate], np.float32)
        if not valid.any() or speed <= 0:
            self.action.fill(0)
            self.command.fill(0)
            return
        obs = np.concatenate(
            (
                body[:20],
                previous,
                self.action,
                request,
                np.zeros(10, np.float32),
                self.command,
                self.frames.ravel(),
                self.age,
            )
        )
        # Average both views to remove a persistent turn bias on symmetric scans.
        self.action = (self.predict(obs) + TWIST_MIRROR * self.predict(reflect(obs))) * 0.5
        proposed = request + self.action * [0.35, 0.12, 0.75]
        proposed = np.clip(proposed, [0, -0.12, -0.75], [0.35, 0.12, 0.75])
        proposed[:2] *= min(1.0, speed / max(np.linalg.norm(proposed[:2]), 1e-6))
        slew = np.array([0.02, 0.02, 0.06])
        self.command += np.clip(proposed - self.command, -slew, slew)
        self.command[1] = bound(self.command[1], 0.35 * self.command[0])
        self.count += 1


class NeuralWalk(Feedback):
    """Generate all ten joint setpoints at 100 Hz from sensor data and learned memory."""

    def __init__(self, sim):
        super().__init__(sim.controller.target)
        self.sim = sim
        self.base = parameters("velocity")
        self.net = parameters("walk")
        self.head = self.home[11:14].copy()
        self.speed = self.turn = self.steer = self.requested_heading = self.power = 0.0
        self.memory = np.array([0.0, 1.0, 0.0])
        self.previous = np.zeros(14)
        self.count = self.clipped = 0
        self.balance = self.turn_activity = 0.0
        self.translate = False

    def correct_gravity(self):
        """Trim accumulated gyro drift between bouts of autonomous movement."""
        d = self.sim.data
        if not self.power and np.linalg.norm(d.sensor("gyro").data) < 0.03:
            accel = d.sensor("accel").data
            if abs(np.linalg.norm(accel) - 9.81) < 0.1:
                error = np.cross(accel / 9.81, self.rotation[6:])
                mj.mju_quatIntegrate(self.attitude, error, 0.05)

    def targets(self, speed, yaw_rate, gaze=0.0, down=0.0):
        if not np.isfinite((speed, yaw_rate, gaze, down)).all():
            raise ValueError("Invalid motion command")
        speed = max(0.0, min(speed, 0.106))
        yaw_rate = bound(yaw_rate, 0.25)
        if self.recovering:
            speed = yaw_rate = 0.0
        moving = bool(speed or yaw_rate or (self.translate and not self.recovering))
        # Slew and heading feedback act on the desired twist, never on a joint.
        if moving:
            if not self.power:
                self.speed, self.turn = speed, yaw_rate
            self.speed += bound(speed - self.speed, 0.0025)
            self.turn += bound(yaw_rate - self.turn, 0.006)
            self.requested_heading += self.turn * 0.01 * self.power
        else:
            self.requested_heading = self.heading
        self.steer += 0.04 * (bound(13 * (self.requested_heading - self.heading), 2) - self.steer)
        command = [speed, 0, yaw_rate, 0, down, gaze, 0, 0, 0, 0, 0, 0, 0]
        obs = np.concatenate((body_observation(self.sim, self), self.previous, command)).astype(
            np.float32
        )
        self.observation = obs
        features = actor(self.base, obs)
        w = self.net
        context = [moving, self.speed * 9.434, (self.turn + self.steer / 30) * 4, self.support]
        x = np.concatenate(
            (self.memory, context, np.clip((features - w["mu"]) / w["sd"], -0.15, 0.15))
        ).astype(np.float32)
        for layer in ("0.", "2.", "4."):
            x = w[layer + "weight"] @ x + w[layer + "bias"]
            if layer != "4.":
                x = x / (1 + np.exp(-x))
        if not np.isfinite(x).all():
            raise ValueError("Non-finite locomotion output")
        self.count += 1
        q = self.home.copy()
        self.power = float(np.clip(x[2], 0, 1))
        if not moving and self.power < 0.023:
            self.memory[:] = [0, 1, 0]
            self.power = self.speed = self.turn = self.steer = 0.0
        else:
            self.memory[:2] = x[:2] / max(0.1, np.linalg.norm(x[:2]))
            self.memory[2] = self.power
            q[:10] += x[3:] * w["scale"]
        # The gaze controller owns the neck and head, independently of leg inference.
        self.head += np.clip(0.24 * (self.home[11:14] + [down, gaze, 0] - self.head), -0.005, 0.005)
        q[11:14] = self.head
        # The recurrent head was trained with its own previous action. The learned
        # balance branch adds a symmetric, bounded adjustment before servo limits.
        self.previous = q[ORDER] - self.home[ORDER]
        b = w["balance"]
        z = b[0] * self.pitch * 10 + b[1] * self.gyro[0]
        activation = max(0, z - b[2]) - max(0, -z - b[2])
        self.balance = 0.75 * self.balance + 0.25 * activation
        # This branch learned to cross edges during straight walks. Attenuate its
        # output as the recent turn request moves out of that training regime.
        self.turn_activity += 0.04 * (abs(yaw_rate) - self.turn_activity)
        gains = b[3:] / (1 + (self.turn_activity / 0.015) ** 2)
        delta = 0.1 * np.tanh(self.balance * gains)
        q[2:5] += delta
        q[7:10] -= delta
        limited = np.clip(q, *self.sim.motors.bounds.T)
        self.clipped += int(np.any(limited != q))
        return limited
