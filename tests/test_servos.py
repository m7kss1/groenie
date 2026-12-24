"""Integration and scalar reference checks for the XL330 gearbox simulation."""

import json

import mujoco as mj
import numpy as np
import pytest

from groenie.firmware import Command
from groenie.servos import METAL, Drive
from groenie.sim import Simulation


@pytest.fixture
def sim():
    return Simulation(visual=False, drive=Drive(plastic_only=False))


def test_torque_mode_and_telemetry(sim):
    motors, model = sim.motors, sim.model
    assert len(METAL) == 5
    assert {
        name for name, limit in zip(motors.names, motors.limit, strict=True) if limit == 1
    } == METAL
    assert np.isinf(motors.limit).sum() == 10
    assert (model.actuator_biastype == mj.mjtBias.mjBIAS_NONE).all()
    np.testing.assert_array_equal(model.dof_armature[motors.dofs], motors.params["armature"])
    np.testing.assert_array_equal(model.dof_damping[motors.dofs], motors.params["friction_viscous"])
    sim.set_command(Command("working", 35, -10))
    sim.advance(45)
    np.testing.assert_allclose(sim.data.actuator_force[sim.channels], motors.torque)
    np.testing.assert_allclose(model.dof_frictionloss[motors.dofs], motors.friction)
    info = json.loads(json.dumps(sim.telemetry(), allow_nan=False))["drive"]
    assert info["model"] == "BAM M6" and set(info["metal"]) == METAL
    assert 3.7 < info["bus_V"] < info["source_V"] == 5
    assert info["command_rad"] != info["delayed_rad"]
    assert set(info["supply_A"]) == set(info["torque_Nm"]) == set(motors.names)
    assert info["torque_Nm"]["head_yaw"] == pytest.approx(
        sim.data.actuator("head_yaw").force[0], abs=1e-6
    )


@pytest.mark.parametrize("sign", (-1, 1))
def test_current_limiting_and_bus_sag(sim, sign):
    bank = sim.motors
    cmd = np.full(15, sign * 1.0)
    speed = np.full(15, sign * 0.25)
    bank.drive(cmd, speed)
    clipped = np.isfinite(bank.limit)
    np.testing.assert_array_equal(bank.limited, clipped)
    np.testing.assert_allclose((bank.current * bank.duty)[clipped], 1)
    assert np.all(abs(bank.current[clipped]) > 1)
    assert np.all(bank.duty[~clipped] == sign)
    assert np.all(sign * bank.torque > 0)
    initial = bank.torque.copy()
    bank.drive(cmd, speed)
    assert bank.voltage == pytest.approx(5 - 0.1 * np.abs(initial).sum())
    assert np.all(abs(bank.torque) < abs(initial))


def test_voltage_back_emf_and_plastic_variant():
    idle = np.zeros(15)
    low = Simulation(visual=False, drive=Drive(voltage=3.7, plastic_only=True)).motors
    high = Simulation(
        visual=False, drive=Drive(voltage=5, plastic_only=True, drop_v_per_nm=0)
    ).motors
    for bank in [low, high]:
        bank.drive(np.ones(15), idle)
        assert not bank.limited.any()
        np.testing.assert_allclose(
            bank.torque, 0.36601349688984386 * bank.voltage / 2.8113923539223227
        )
    assert (low.torque < high.torque).all()
    low.drive(np.ones(15), idle)
    assert low.voltage == 3.7
    high.drive(np.ones(15), high.voltage / high.kt)
    np.testing.assert_allclose(high.torque, 0, atol=1e-12)


def test_gearbox_static_and_load_friction(sim):
    bank = sim.motors
    zero = np.zeros(15)
    static = bank.friction_budget(zero, zero, zero)
    # BAM M6 profiles, order PG then MG.
    np.testing.assert_allclose(static[[0, 2]], [0.009447528965052616, 0.01247672263673256])
    assert np.all(bank.friction_budget(zero, zero, zero + 10) < static)
    opposing = bank.friction_budget(zero + 0.2, zero - 0.15, zero)
    assert np.all(opposing > bank.friction_budget(zero + 0.2, zero + 0.15, zero))


@pytest.mark.parametrize("lag", (0, 20))
def test_delay_in_physics_steps_and_reset(lag):
    sim = Simulation(visual=False, drive=Drive(delay_ms=lag))
    bank = sim.motors
    home = sim.data.qpos[sim.qaddr].copy()
    new = home.copy()
    new[bank.names.index("head_yaw")] = 0.3
    for _ in range(lag // 2):
        bank.apply(sim.model, sim.data, new)
        np.testing.assert_array_equal(bank.target, home)
    bank.apply(sim.model, sim.data, new)
    np.testing.assert_array_equal(bank.target, new)
    sim.reset()
    assert not sim.data.ctrl.any() and not bank.torque.any()
    np.testing.assert_array_equal(bank.target, home)
    sim.advance(25)
    pose = sim.data.qpos.copy()
    sim.reset()
    sim.advance(25)
    np.testing.assert_allclose(sim.data.qpos, pose, atol=1e-12)


def test_standalone_pd_is_separate(sim):
    old = Simulation(visual=False, drive=None)
    assert old.telemetry()["drive"] is None
    np.testing.assert_allclose(old.data.ctrl[old.channels], old.controller.target)
    assert not sim.data.ctrl.any()


@pytest.mark.parametrize(
    "args", [{"voltage": 7.4}, {"delay_ms": 3}, {"leg_kp": 0}, {"drop_v_per_nm": -0.1}]
)
def test_bad_configuration(args):
    with pytest.raises(ValueError):
        Simulation(visual=False, drive=Drive(**args))
