import json
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import mujoco as mj
import numpy as np
import pytest
import trimesh

from groenie import ROOT
from groenie.firmware import EXPRESSIONS, Command
from groenie.mass import estimate
from groenie.model import TO_WORLD
from groenie.sim import Simulation


@pytest.fixture
def sim():
    return Simulation(visual=False)


def test_archive_parts():
    files = sorted((ROOT / "model/STL").glob("*.stl"))
    assert len(files) == 8
    for stl in files:
        assert trimesh.load_mesh(stl).is_volume, stl.name
    for plate in ("A", "B"):
        with ZipFile(ROOT / f"model/Plate-{plate}.3mf") as archive:
            assert archive.testzip() is None
            assert "3D/3dmodel.model" in archive.namelist()


def test_c06_print_parts_and_layout():
    directory = ROOT / "model/C06"
    for filename in ("04_Patch.stl", "09_Temple_x2.stl"):
        assert trimesh.load_mesh(directory / filename).is_volume
    with ZipFile(directory / "Plate-B.3mf") as archive:
        root = ET.fromstring(archive.read("3D/3dmodel.model"))
        ids = sorted(item.attrib["objectid"] for item in root.findall(".//{*}item"))
        assert ids == ["3", "4", "5", "6", "6", "9", "9"]


@pytest.mark.parametrize("revision,count,unique,plates_n", [("C08", 16, 13, 6), ("C09", 21, 19, 7)])
def test_prints_match_assembly_and_bed(revision, count, unique, plates_n):
    folder = ROOT / "model" / revision
    layout = json.loads((folder / "layout.json").read_text())
    expected = [part[0] for part in layout["home"]]
    assert len(expected) == count and len(set(expected)) == unique
    expected += ["90_InsertGauge", "91_HornGauge"]
    meshes = {p.stem: trimesh.load_mesh(p) for p in (folder / "STL").glob("*.stl")}
    assert set(meshes) == set(expected)
    for name, mesh in meshes.items():
        assert mesh.is_volume, name
        if name in layout["volume_cm3"]:
            assert mesh.volume / 1000 == pytest.approx(layout["volume_cm3"][name], rel=0.002)
    found = []
    plates = sorted(folder.glob("*.3mf"))
    assert len(plates) == plates_n
    for plate in plates:
        with ZipFile(plate) as archive:
            root = ET.fromstring(archive.read("3D/3dmodel.model"))
            assert root.get("unit", "millimeter") == "millimeter"
            objects = {o.attrib["id"]: o.attrib["name"] for o in root.findall(".//{*}object")}
            bounds = []
            for item in root.findall(".//{*}item"):
                name = objects[item.attrib["objectid"]]
                found.append(name)
                xyz = np.fromstring(item.attrib["transform"], sep=" ")[-3:]
                low, high = meshes[name].bounds + xyz
                assert min(low[:2]) >= 5 and max(high[:2]) <= 215 and abs(low[2]) < 1e-5
                for a, b in bounds:
                    assert np.any(low >= b + 4) or np.any(a >= high + 4)
                bounds.append((low, high))
    assert sorted(found) == sorted(expected)


@pytest.mark.parametrize("revision", ["C08", "C09"])
def test_stl_to_blender_is_a_rigid_placement(revision):
    folder = ROOT / "model" / revision
    layout = json.loads((folder / "layout.json").read_text())
    scene = trimesh.load_scene(folder / f"Groenie{revision}.glb", process=False)
    nodes = {name for name in scene.graph.nodes_geometry if name[:2].isdigit()}
    for part, _, link, xyz, axis, degrees in layout["home"]:
        mesh = trimesh.load_mesh(folder / "STL" / (part + ".stl"))
        matrix = trimesh.transformations.rotation_matrix(np.radians(degrees), axis)
        mesh.apply_transform(matrix).apply_translation(xyz)
        for node in sorted(nodes):
            if node.split(".")[0] != part:
                continue
            transform, key = scene.graph[node]
            visual = scene.geometry[key].copy().apply_transform(transform)
            points = visual.vertices @ TO_WORLD.T * 1000
            bounds = np.array([points.min(axis=0), points.max(axis=0)])
            if not np.allclose(mesh.bounds, bounds, atol=0.005):
                continue
            assert scene.graph.transforms.parents[node] == f"Link / {link}"
            np.testing.assert_allclose(
                TO_WORLD @ visual.center_mass * 1000, mesh.center_mass, atol=0.005
            )
            nodes.remove(node)
            break
        else:
            pytest.fail(f"{part} has no matching GLB placement")
    assert not nodes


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
    np.testing.assert_allclose(eye * 1000, [-23, -57.55, 246], atol=0.01)
    np.testing.assert_allclose((d.site("tof").xpos - eye) * 1000, [46, 0.70, 8], atol=0.01)


def test_mass_budget_matches_mjcf(sim):
    for name, mass, center, inertia in estimate():
        body = sim.model.body(name)
        np.testing.assert_allclose(body.mass, mass, rtol=1e-6)
        np.testing.assert_allclose(body.ipos, center, atol=1e-7)
        np.testing.assert_allclose(sorted(body.inertia), np.linalg.eigvalsh(inertia), rtol=1e-5)


def test_free_stance_and_sensors(sim):
    sim.autonomous = False  # isolate static IMU and gravity calibration
    sim.advance(1000)
    state = sim.telemetry()
    assert state["time_s"] == 10 and sim.data.qpos[2] > 0.116
    assert min(state["feet_N"]) > 4
    assert sum(state["feet_N"]) == pytest.approx(sim.model.body_mass.sum() * 9.81, abs=0.01)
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
    sim.autonomous = False
    sim.advance(120)
    for side in (-1, 1):
        sim.nudge()
        sim.advance(3)
        loads = sim.data.sensordata[-2:]
        assert abs(loads[0] - loads[1]) > 6.6
        sim.advance(47)
        assert sim.data.joint("head_yaw").qpos[0] * side > 0.35
        assert not sim.data.xfrc_applied.any()
        sim.advance(130)
        assert abs(sim.data.joint("head_yaw").qpos[0]) < 0.01
        assert np.min(sim.data.sensordata[-2:]) > 4
