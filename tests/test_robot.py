import csv
import json

import mujoco as mj
import numpy as np
import pytest
import trimesh

from groenie import ROOT
from groenie.firmware import EXPRESSIONS, Command
from groenie.model import OUT
from groenie.sim import Simulation


@pytest.fixture
def sim():
    return Simulation(visual=False)


def test_shell_parts_match_drawing():
    shell = ROOT / "model/shell"
    layout = json.loads((shell / "layout.json").read_text())
    expected = set(layout["volume_cm3"])
    assert expected == {row[0] for row in layout["home"]}
    files = {f.stem: f for f in (shell / "STL").glob("*.stl")}
    assert set(files) == expected | {"90_InsertGauge", "91_HornGauge"}
    for name, path in files.items():
        mesh = trimesh.load_mesh(path)
        assert mesh.is_volume, name
        if name in expected:
            assert mesh.volume / 1000 == pytest.approx(layout["volume_cm3"][name], rel=0.002)


def test_home_corresponds_to_blender(sim):
    m, d = sim.model, sim.data
    assert m.nu == 15 and m.nv == 21
    assert m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
    np.testing.assert_allclose(m.key("HOME").ctrl, d.ctrl, atol=1e-6)
    poses = json.loads((ROOT / "model/Source/positions.json").read_text())
    for side in ("left", "right"):
        for prefix, ref in [("thigh", "upper_leg"), ("shin", "leg"), ("foot", "ankle")]:
            origin = np.asarray(poses[f"{ref}_{side}"][0]) - [0, 0, 2.82]
            np.testing.assert_allclose(d.body(f"{side}_{prefix}").xpos * 1000, origin, atol=0.01)
    np.testing.assert_allclose(d.body("jaw").xpos * 1000, [40, -10.040486, 233.181225], atol=0.01)
    eye = d.camera("head_camera").xpos
    np.testing.assert_allclose(eye * 1000, [-23, -58.2, 246], atol=0.01)
    np.testing.assert_allclose((d.site("tof").xpos - eye) * 1000, [46, 4.1, 8], atol=0.01)


def test_mass_budget_matches_mjcf(sim):
    with (OUT / "mass.csv").open() as stream:
        links = list(csv.DictReader(stream))
    assert {r["link"] for r in links} == {sim.model.body(i).name for i in range(1, sim.model.nbody)}
    for row in links:
        body = sim.model.body(row["link"])
        assert body.mass[0] * 1000 == pytest.approx(float(row["estimated_g"]), abs=0.006)
        center = [float(row[f"center_{axis}_mm"]) for axis in "XYZ"]
        np.testing.assert_allclose(sim.data.body(row["link"]).xipos * 1000, center, atol=0.006)
        assert np.all(body.inertia > 0) and max(body.inertia) * 2 < sum(body.inertia)


def test_free_stance_and_sensors(sim):
    sim.autonomous = False  # isolate static IMU and gravity calibration
    sim.advance(1000)
    state = sim.telemetry()
    assert state["time_s"] == 10 and sim.data.qpos[2] > 0.116
    weight = sim.model.body_mass.sum() * -sim.model.opt.gravity[2]
    assert min(state["feet_N"]) > 0.48 * weight
    assert sum(state["feet_N"]) == pytest.approx(weight, abs=0.01)
    assert np.linalg.norm(state["imu"]["accel"]) == pytest.approx(9.81, abs=0.01)
    assert np.shape(state["tof_m"]) == (8, 8)
    assert 0.55 < state["tof_m"][3][3] < 0.6


@pytest.mark.parametrize("expression", EXPRESSIONS)
def test_extreme_gaze_and_reset(sim, expression):
    for sign in (-1, 1):
        sim.set_command(Command(expression, yaw=sign * 40, pitch=-sign * 12))
        sim.advance(180)
        assert np.isfinite(sim.data.qpos).all()
        assert sim.data.joint("head_yaw").qpos[0] * sign > 0.50
        assert min(sim.telemetry()["feet_N"]) > 2
        limits = sim.model.actuator_ctrlrange
        assert np.all((sim.data.ctrl >= limits[:, 0]) & (sim.data.ctrl <= limits[:, 1]))
    sim.reset()
    assert sim.command == Command()
    np.testing.assert_allclose(sim.data.qpos, sim.model.qpos0)


def test_command_validation():
    for kwargs in ({"expression": "walk"}, {"yaw": np.nan}, {"pitch": 13}, {"yaw": -45}):
        with pytest.raises(ValueError):
            Command(**kwargs)


def test_idle_is_alive_and_supported(sim):
    positions = []
    loads = []
    for _ in range(400):
        sim.advance(3)
        positions.append(sim.data.qpos.copy())
        loads.append(sim.data.sensordata[-2:].copy())
    poses = np.asarray(positions)
    assert np.ptp(poses[:, 2]) > 0.002
    for joint in ["left_knee", "right_knee", "neck_pitch", "head_yaw", "head_roll"]:
        coord = sim.model.joint(joint).qposadr[0]
        assert np.ptp(poses[:, coord]) > 0.03, joint
    assert np.min(loads) > 2
    assert np.max(np.abs(poses[:, :2])) < 0.004


def test_repeated_reversals_hold_both_feet(sim):
    for i, expression in enumerate(("working", "alert", "success", "curious", "idle") * 3):
        side = (-1) ** i
        sim.set_command(Command(expression, side * 40, -side * 12))
        for _ in range(75):
            sim.advance()
            assert np.min(sim.data.sensordata[-2:]) > 1
            assert sim.data.qpos[2] > 0.106
            assert abs(sim.data.qpos[4]) < 0.1


def test_foot_load_reflex_and_release(sim):
    weight = sim.model.body_mass.sum() * -sim.model.opt.gravity[2]
    sim.autonomous = False
    sim.advance(120)
    for side in (-1, 1):
        sim.nudge()
        sim.advance(3)
        loads = sim.data.sensordata[-2:]
        assert abs(loads[0] - loads[1]) > 2 * weight / 3
        sim.advance(47)
        assert sim.data.joint("head_yaw").qpos[0] * side > 0.35
        assert not sim.data.xfrc_applied.any()
        sim.advance(130)
        assert abs(sim.data.joint("head_yaw").qpos[0]) < 0.01
        assert np.min(sim.data.sensordata[-2:]) > 0.42 * weight
