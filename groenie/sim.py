"""MuJoCo hardware adapter. One 100 Hz controller update per five physics steps."""

from dataclasses import asdict

import mujoco as mj
import numpy as np

from .body import FeedbackFrame
from .firmware import TICK, Command, Controller
from .model import build_model
from .servos import DEFAULT_DRIVE, Drive, Motors

# Centers of 8x8 angular bins. Image right is -X, and row zero is at the top.
_BINS = (np.arange(8) - 3.5) / 4 * np.tan(np.deg2rad(22.5))
_RAYS = np.array([[-x, -1, -y] for y in _BINS for x in _BINS])
_RAYS /= np.linalg.norm(_RAYS, axis=1, keepdims=True)
_WORLD = np.array([1, 1, 0, 0, 0, 0], np.uint8)


class Simulation:
    def __init__(self, *, visual=True, drive=DEFAULT_DRIVE, calibration=True, physics=None):
        self.controller = Controller()
        self.model = model = build_model(visual=visual, calibration=calibration, physics=physics)
        self.data = mj.MjData(model)
        self.substeps = round(TICK / model.opt.timestep)
        if not np.isclose(self.substeps * model.opt.timestep, TICK):
            raise ValueError("Controller interval must be a multiple of the physics step")
        indices = [model.actuator(name).id for name in self.controller.names]
        self.channels = np.asarray(indices)
        joints = model.actuator_trnid[self.channels, 0]
        self.qaddr = model.jnt_qposadr[joints]
        if (
            len(set(indices)) != model.nu
            or [model.joint(j).name for j in joints] != self.controller.names
            or not np.allclose(model.qpos0[self.qaddr], self.controller.target)
        ):
            raise ValueError("MJCF and firmware axis map or HOME disagree")
        self.home = self.controller.target.copy()
        self.bounds = model.jnt_range[joints]
        self.delay_ms = drive.delay_ms if drive else 0
        self.dofs = model.jnt_dofadr[joints]
        self.motors = Motors(self, drive) if drive is not None else None
        self.watch_contacts = False
        self.on_drive_step = None
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        self.controller.reset()
        if self.motors is not None:
            self.motors.reset(self.model, self.data)
        self.environment_contact = False
        self.peak_load = 0.0
        self.command = Command()
        self.autonomous = True
        self.started = 0.0
        self.push_ticks = 0
        self.next_push = 0.0
        self.push_direction = -1
        self._write()
        mj.mj_forward(self.model, self.data)

    def read(self):
        d = self.data
        return FeedbackFrame(
            d.qpos[self.qaddr],
            d.qvel[self.dofs],
            d.sensor("gyro").data.copy(),
            d.sensor("accel").data.copy(),
            d.sensordata[-2:].copy(),
        )

    def set_ring(self, rgb):
        self.controller.ring[:] = rgb

    def set_command(self, command, *, restart=True):
        if restart or command.expression != self.command.expression:
            self.started = self.data.time
        self.command = command

    def nudge(self):
        """Apply a bounded lateral push at the head, not an angle override."""
        if self.data.time >= self.next_push:
            self.push_direction *= -1
            self.push_ticks = 7
            self.next_push = self.data.time + 1.15

    def _write(self):
        if self.motors is None:
            self.data.ctrl[self.channels] = self.controller.target
        self.model.material("signal").rgba[:3] = self.controller.ring

    def advance(self, ticks=1):
        for _ in range(ticks):
            # The local host resends its selected pose on each control tick.
            gyro = self.data.sensor("gyro").data
            self.controller.tick(
                self.command,
                self.data.time - self.started,
                gyro[0],
                gyro_y=gyro[1],
                autonomous=self.autonomous,
                load_delta=self.data.sensor("left_load").data[0]
                - self.data.sensor("right_load").data[0],
            )
            self._step()

    def step_targets(self, targets):
        """Apply one 100 Hz policy action in firmware order. Reset before returning to idle."""
        targets = np.asarray(targets)
        if targets.shape != self.controller.target.shape or not np.isfinite(targets).all():
            raise ValueError("Expected one finite angle per servo")
        self.controller.target[:] = targets
        self._step()

    def _step(self):
        self._write()
        if self.push_ticks:
            self.data.body("head").xfrc_applied[0] = self.push_direction * 1.65
            self.push_ticks -= 1
        if self.motors is not None:
            for _ in range(self.substeps):
                self.motors.apply(self.model, self.data, self.controller.target)
                mj.mj_step(self.model, self.data)
                if self.on_drive_step is not None:
                    self.on_drive_step(self)
                # Catch short contacts with group 1 obstacles between controller ticks.
                if self.watch_contacts and self.data.ncon:
                    self.peak_load = max(self.peak_load, *self.data.sensordata[-2:])
                    self.environment_contact |= bool(
                        np.any(self.model.geom_group[self.data.contact.geom] == 1)
                    )
        else:
            mj.mj_step(self.model, self.data, nstep=self.substeps)
        self.data.body("head").xfrc_applied[0] = 0

    def tof(self):
        """Ideal range in metres to the environment. -1 means no return within 4 m."""
        sensor = self.data.site("tof")
        geom_id = np.empty(1, dtype=np.int32)
        distances = []
        for ray in _RAYS @ sensor.xmat.reshape(3, 3).T:
            distance = mj.mj_ray(self.model, self.data, sensor.xpos, ray, _WORLD, True, -1, geom_id)
            distances.append(distance if 0 < distance <= 4 else -1)
        return np.array(distances).reshape(8, 8)

    def telemetry(self):
        data = self.data
        return {
            "drive": self.motors.telemetry(data, self.controller.target) if self.motors else None,
            "time_s": round(data.time, 3),
            "command": asdict(self.command),
            "autonomous": self.autonomous,
            "joints_rad": dict(zip(self.controller.names, data.qpos[self.qaddr].round(5).tolist())),
            "ring_rgb": (self.controller.ring * 255).round().astype(int).tolist(),
            "imu": {
                key: data.sensor(key).data.round(5).tolist()
                for key in ("gyro", "accel", "head_gyro", "head_accel")
            },
            "feet_N": [
                round(float(data.sensor(side + "_load").data[0]), 3) for side in ("left", "right")
            ],
            "tof_m": self.tof().round(4).tolist(),
        }


def bench_sim(voltage=5.0, delay_ms=20, visual=False, targets=False):
    """Flat walking lane with optional camera targets."""
    return Simulation(
        visual=visual,
        calibration=targets,
        drive=Drive(voltage=voltage, delay_ms=delay_ms),
    )
