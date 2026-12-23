"""XL330 drive and M6 gearbox model, one update per MuJoCo substep.

NumPy adaptation of Rhoban BAM (Apache-2.0, Marc Duclusaud & Grégoire Passault)
and Pollen Robotics' Microduck mixing and bus model. See model/servos/README.md.
"""

import json
from dataclasses import dataclass

import mujoco as mj
import numpy as np

from . import ROOT

METAL = {"left_hip_pitch", "right_hip_pitch", "left_knee", "right_knee", "neck_pitch"}
ERROR_GAIN = 4096 / (2 * np.pi * 256 * 885)
PROFILES = ROOT / "model/servos"


@dataclass(frozen=True)
class Drive:
    voltage: float = 5.0
    drop_v_per_nm: float = 0.10
    delay_ms: int = 20
    kp: int = 1600
    leg_kp: int = 4800
    plastic_only: bool = False

    def __post_init__(self):
        if not (3.7 <= self.voltage <= 6 and 0 <= self.drop_v_per_nm <= 0.2):
            raise ValueError("Expected 3.7–6 V and 0–0.2 V/Nm droop")
        if not (0 <= self.delay_ms <= 100 and 0 < self.kp <= 16383 and 0 < self.leg_kp <= 16383):
            raise ValueError("Invalid delay or position gain")


DEFAULT_DRIVE = Drive()


class Motors:
    """All arrays are in the C++ controller's channel order, including the jaw."""

    def __init__(self, sim, config):
        self.config = config
        self.names = sim.controller.names
        self.gain = (
            np.array(
                [
                    config.leg_kp if name.startswith(("left_", "right_")) else config.kp
                    for name in self.names
                ]
            )
            * ERROR_GAIN
        )
        self.channels = sim.channels
        model = sim.model
        joints = model.actuator_trnid[self.channels, 0]
        self.qaddr = model.jnt_qposadr[joints]
        self.dofs = model.jnt_dofadr[joints]
        self.bounds = model.jnt_range[joints]
        pg, mg = [
            json.loads((PROFILES / f"{name}.json").read_text())
            for name in ("xl330", "xl330m288t-MG")
        ]
        rows = [mg if name in METAL and not config.plastic_only else pg for name in self.names]
        self.params = {
            key: np.array([r[key] for r in rows]) for key in pg if isinstance(pg[key], (float, int))
        }
        self.limit = np.array([row.get("current_limit", np.inf) for row in rows])
        self.kt = self.params["kt"]
        self.resistance = self.params["R"]
        delay = config.delay_ms / (1000 * model.opt.timestep)
        if not np.isclose(delay, round(delay)):
            raise ValueError("Delay must be a multiple of the physics step")
        self.queue = np.zeros((round(delay) + 1, model.nu))
        # The XML is also a standalone positional preview. In this instance
        # replace its PD actuators with direct torque motors, without a second PD.
        model.actuator_gainprm[:] = 0
        model.actuator_gainprm[:, 0] = 1
        model.actuator_biastype[:] = mj.mjtBias.mjBIAS_NONE
        model.actuator_biasprm[:] = 0
        cap = config.voltage * np.max(self.kt / self.resistance)
        model.actuator_ctrlrange[:] = [-cap, cap]
        model.actuator_forcerange[:] = [-cap, cap]
        model.key_ctrl[:] = 0
        model.dof_armature[self.dofs] = self.params["armature"]
        model.dof_damping[self.dofs] = self.params["friction_viscous"]
        model.dof_solref[self.dofs] = [-5e4, -200]
        model.dof_solimp[self.dofs] = [0.99, 0.9999, 0.001, 0.5, 2.0]
        model.dof_frictionloss[self.dofs] = self.params["friction_base"]
        mj.mj_setConst(model, sim.data)

    def reset(self, model, data):
        self.queue[:] = data.qpos[self.qaddr]
        self.index = 0
        self.target = self.queue[0].copy()
        self.voltage = self.config.voltage
        self.torque = np.zeros(model.nu)
        self.duty = np.zeros(model.nu)
        self.current = np.zeros(model.nu)
        self.limited = np.zeros(model.nu, dtype=bool)
        self.friction = self.friction_budget(self.torque, self.torque, self.torque)
        model.dof_frictionloss[self.dofs] = self.friction

    def drive(self, error, speed):
        # Shared supply sag from the previous step, as in BAM's CPU controller.
        cfg = self.config
        self.voltage = max(3.7, cfg.voltage - cfg.drop_v_per_nm * np.abs(self.torque).sum())
        emf = self.kt * speed
        request = np.clip(error * self.gain, -1, 1)
        # MG limits bridge INPUT current, not the current in the winding.
        span = np.sqrt(emf**2 + 4 * self.voltage * self.resistance * self.limit)
        self.duty = np.clip(
            request, (emf - span) / (2 * self.voltage), (emf + span) / (2 * self.voltage)
        )
        self.limited = self.duty != request
        self.current = (self.duty * self.voltage - emf) / self.resistance
        self.torque = self.kt * self.current

    def friction_budget(self, motor, external, speed):
        p = self.params
        weight = np.exp(-(np.abs(speed / p["dtheta_stribeck"]) ** p["alpha"]))
        constant = p["friction_base"] + np.abs(
            external * p["load_friction_external"] - motor * p["load_friction_motor"]
        )
        static = p["friction_stribeck"] + np.abs(
            external * p["load_friction_external_stribeck"]
            - motor * p["load_friction_motor_stribeck"]
        )
        # Quadratic term of the weaker load, only for opposing torques.
        quadratic = np.where(
            np.abs(motor) > np.abs(external),
            p["load_friction_external_quad"] * external**2,
            np.where(
                np.abs(motor) < np.abs(external), p["load_friction_motor_quad"] * motor**2, 0.0
            ),
        )
        return constant + weight * (static + np.where(motor * external < 0, quadratic, 0.0))

    def apply(self, model, data, command):
        self.queue[self.index] = np.clip(command, self.bounds[:, 0], self.bounds[:, 1])
        self.index = (self.index + 1) % len(self.queue)
        self.target = self.queue[self.index]
        speed = data.qvel[self.dofs]
        self.drive(self.target - data.qpos[self.qaddr], speed)
        data.ctrl[self.channels] = self.torque
        # Previous solver forces include static friction. Remove it before
        # estimating external load. efc_id here is a DOF, not a joint ID.
        friction_rows = data.efc_type == mj.mjtConstraint.mjCNSTR_FRICTION_DOF
        load = data.qfrc_constraint - data.qfrc_bias
        load[data.efc_id[friction_rows]] -= data.efc_force[friction_rows]
        self.friction = self.friction_budget(data.qfrc_actuator[self.dofs], load[self.dofs], speed)
        model.dof_frictionloss[self.dofs] = self.friction

    def telemetry(self, data, command):
        def series(values):
            return dict(zip(self.names, values.round(6).tolist(), strict=True))

        return {
            "model": "BAM M6",
            "source_V": self.config.voltage,
            "bus_V": round(float(self.voltage), 5),
            "delay_ms": self.config.delay_ms,
            "command_rad": series(command),
            "delayed_rad": series(self.target),
            "pwm": series(self.duty),
            "phase_A": series(self.current),
            "supply_A": series(self.current * self.duty),
            "torque_Nm": series(data.actuator_force[self.channels]),
            "friction_limit_Nm": series(self.friction),
            "limited": [name for name, hit in zip(self.names, self.limited, strict=True) if hit],
            "metal": [
                name
                for name, limit in zip(self.names, self.limit, strict=True)
                if np.isfinite(limit)
            ],
        }
