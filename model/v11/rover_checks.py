"""Offline v07-v16 checks, including real RGB masks and unscripted recovery physics."""

import json

import mujoco as mj
import numpy as np
import pytest

from groenie.lab.learn import Course
from groenie.lab.locomotion import load_policy
from groenie.lab.mapping import Grid, frame
from groenie.lab.office import office_sim
from groenie.lab.perception import Memory
from groenie.lab.recovery import Recovery
from groenie.lab.rover import Mood
from groenie.lab.vision import present
from groenie.media import Cameras
from groenie.sim import _RAYS


def test_policy_is_finite_and_trained():
    actor = load_policy()
    assert actor.shape == (7, 9) and np.linalg.norm(actor) > 0.1


@pytest.mark.parametrize("delay", [16, 20, 24])
@pytest.mark.parametrize("side", [-1, 1])
def test_get_up_from_front_and_back(delay, side):
    s = Course(delay=delay).build()
    h = s.controller.target.copy()
    s.data.qpos[3:7] = [0.7071, side * 0.7071, 0.0, 0.0]
    s.data.qpos[2] = 0.108
    mj.mj_forward(s.model, s.data)
    recovery = Recovery()
    for _ in range(540):
        recovery.step(s, h)
    assert recovery.result == "Recovered after fall"
    assert recovery.rolled == (side < 0)
    assert s.data.body("trunk").xmat[8] > 0.98


def test_recovery_rejects_an_unsupported_orientation():
    s = Course().build()
    recovery = Recovery()
    for _ in range(100):
        recovery.step(s, s.controller.target)
    assert recovery.elapsed == 90 and recovery.result == "Unsupported fall"


def test_frame_floor_drop_and_route():
    g = Grid()
    joints = np.zeros(15)
    joints[11] = 0.23
    rot = frame(np.eye(3), joints)
    z = (_RAYS @ rot.T)[:, 2]
    plane = 0.252 / np.maximum(-z, 0.01)
    g.observe((0.0, 0.0), 0.0, rot, plane)
    assert g.floor_clear and not g.danger
    g.observe((0.0, 0.0), 0.0, rot, plane * 1.6)
    assert g.danger and g.cliffs
    g.observe((0.0, 0.0), 0.0, rot, np.full(64, np.nan))
    assert not g.floor_clear
    assert json.dumps(g.packet(), allow_nan=False)
    g = Grid()
    for x in range(-3, 4):
        for y in range(-6, 1):
            g.odds[x, y] = -2
    g.odds[0, -3] = 5
    assert g.plan() and g.route() is not None
    g.xy[:] = [0, -0.48]
    path = g.plan((0, 0))
    assert path and max(abs(x) for x, y in path) >= 2
    g.cliffs.update((x, -3) for x in range(-4, 5))
    assert not g.plan((0, 0))


def test_visual_identity_depth_and_occlusion(monkeypatch):
    monkeypatch.delenv("GROENIE_NVIDIA", raising=False)
    monkeypatch.setenv("GROENIE_PEOPLE", "0")
    sim = office_sim(mode="rover")
    eye = Cameras(sim)
    q = sim.data.qpos[sim.qaddr]
    memory = Memory(sim.model.camera("head_camera").fovy[0], q[11])
    try:
        for tick, show in ((0, True), (40, False), (120, True)):
            present(sim, show, "0ed18a")
            memory.scan = sim.tof()
            image = eye.pixels("head_camera")
            for t in range(tick, tick + 40, 10):
                memory.observe(t, image, 0.0, q, 0.5)
            visible = [
                o for o in memory.objects.values() if o.name == "cylinder" and o.last == tick + 30
            ]
            if tick == 0:
                assert len(visible) == 1 and 0.3 < visible[0].depth < 0.55
                key = visible[0].key
            elif show:
                assert visible[0].key == key and memory.matches >= 1
            else:
                assert not visible
                assert any(
                    o.name == "cube" and o.last == tick + 30 for o in memory.objects.values()
                )
    finally:
        memory.close()
        eye.close()


def test_mood_and_recovery():
    m = Mood()
    for _ in range(10):
        m.update(0, False, False, False, True)
    assert m.name == "Friendly"
    for _ in range(10):
        m.update(0, False, True, False, True)
    assert m.name == "Cautious"
    for _ in range(900):
        m.update(1, False, False, True, False)
    assert m.name == "Tired"
    for _ in range(350):
        m.update(0, False, False, False, False)
    assert m.fatigue == 0 and m.boredom == 1


def test_prioritize_a_new_object_and_forget_stale_depth(monkeypatch):
    from groenie.lab.advisor import Goal
    from groenie.lab.perception import Track

    monkeypatch.setenv("GROENIE_NVIDIA", "1")
    monkeypatch.setenv("GROENIE_PEOPLE", "0")
    memory = Memory(54.5, 0.0)
    memory.objects[1] = Track(1, np.zeros(3), 0.0, 0.0, 0, hits=30, name="sphere", label=1)
    memory.serial = 1
    memory.goal = Goal("seek", 1, "previous")
    mask = (3, np.array([25.0, 208.0, 102.0]), 319.0, 179.0, 120.0, 0.42, False)
    monkeypatch.setattr("groenie.lab.perception.masks", lambda *a: [mask])
    for tick in (0, 10, 20):
        memory.track(tick, None, 0.0, np.zeros(15))
    assert memory.goal is None
    assert memory.command(20, 0.0, 0.42)[0] == "Observe"
    memory.objects[2].name = "cylinder"
    assert [s.key for s in memory.snapshot(20)] == [2]
    memory.goal = Goal("approach", 2, "investigate")
    assert memory.command(20, 0.0, 0.6)[0] in ("Watch", "Observe")
    assert memory.state()["object_range_m"] == 0.42
    monkeypatch.setattr("groenie.lab.perception.masks", lambda *a: [])
    memory.track(40, None, 0.0, np.zeros(15))
    assert memory.state()["object_range_m"] == -1.0
    assert memory.offer(40) is None
    memory.close()


def test_recent_obstacle_veto_survives_a_blind_spot():
    g = Grid()
    g.odds[0, -2] = 9
    g.observe((0.0, 0.0), 0.0, np.eye(3), np.ones(64))
    assert g.obstructed
    g.observe((0.0, 0.0), np.pi, np.diag([-1, -1, 1]), np.ones(64))
    assert not g.obstructed


@pytest.mark.parametrize("drop", [0.0, 0.14])
def test_real_mujoco_floor_rays_detect_the_edge(drop):
    from groenie.c10 import XML
    from groenie.sim import Simulation

    spec = mj.MjSpec.from_file(str(XML))
    floor = spec.geom("floor")
    floor.type = mj.mjtGeom.mjGEOM_BOX
    floor.size = [2, 2, 0.07]
    floor.pos = [0, 1.58, -0.07]
    spec.worldbody.add_geom(
        type=mj.mjtGeom.mjGEOM_BOX, size=[2, 2, 0.05], pos=[0, -2.42, -0.05 - drop]
    )
    s = Simulation(physics=spec, visual=False, calibration=False)
    s.data.qpos[s.qaddr[11]] += 0.22
    mj.mj_forward(s.model, s.data)
    g = Grid()
    g.observe((0.0, 0.0), 0.0, frame(np.eye(3), s.data.qpos[s.qaddr]), s.tof())
    assert g.danger == bool(drop) and g.floor_clear != bool(drop)
    assert bool(g.cliffs) == bool(drop)


def test_rover_records_controller_map_and_visual_tracks(monkeypatch, tmp_path):
    from mcap.reader import make_reader

    from groenie.lab import neural
    from groenie.lab.experiments import Lab
    from model.v06.neural_checks import dummy_actor

    monkeypatch.delenv("GROENIE_NVIDIA", raising=False)
    monkeypatch.setenv("GROENIE_PEOPLE", "0")
    weights = {
        "walk": neural.parameters("walk"),
        "velocity": dummy_actor(61, 128),
        "avoid": dummy_actor(1343, 6),
    }
    monkeypatch.setattr(neural, "parameters", weights.__getitem__)
    lab = Lab(tmp_path, networks={})
    try:
        lab.begin("rover")
        for _ in range(120):
            lab.advance()
        rover = lab.trial.explorer
        assert rover.grid.scans > 0 and rover.motor.count > 0
        assert rover.state()["controller"] == "v16"
        rover.go_home()
        assert rover.command()[0] == "Home"
        rover.go_home()
        assert not rover.returning
        lab.finish("Stopped")
        with (tmp_path / (lab.run_id + ".mcap")).open("rb") as stream:
            packets = {
                ch.topic: json.loads(msg.data)
                for _, ch, msg in make_reader(stream).iter_messages(
                    topics=[
                        "/groenie/ppo",
                        "/groenie/map",
                        "/groenie/objects",
                        "/groenie/experiment",
                    ]
                )
            }
        assert packets["/groenie/map"]["free"]
        assert len(packets["/groenie/ppo"]["action"]) == 7
        assert packets["/groenie/objects"]["tracks"]
        meta = packets["/groenie/experiment"]
        assert {"masks", "policy", "rise", "roll"} <= meta["weights_sha256"].keys()
        assert meta["scenario"] == "rover" and meta["floor_seed"] == -1
        assert meta["gait_profile"] == "standard"
    finally:
        lab.close()


def test_route_detour_requires_turning_without_progress(monkeypatch):
    from types import SimpleNamespace

    from groenie.lab.rover import Rover

    # A reversal must count towards the pivot arc. It is not net yaw.
    rover = object.__new__(Rover)
    rover.motor = SimpleNamespace(heading=0.0)
    rover.grid = Grid()
    rover.anchor = np.zeros(2)
    rover.pivot_arc = rover.last_heading = 0.0
    rover.escape = rover.detours = rover.direction = 0
    rover.phase = "Orient"
    rover.orienting = True
    monkeypatch.setattr(rover, "choose", lambda: -1)
    for yaw in (1.4, 0.0, 1.4):
        rover.motor.heading = yaw
        rover.progress()
    assert rover.escape == -1 and rover.detours == 1 and not rover.orienting
    rover.grid.xy[0] += 0.23
    rover.progress()
    assert rover.escape == 0 and rover.pivot_arc == 0
    rover.phase = "Watch"
    rover.motor.heading += 4.0
    rover.progress()
    assert rover.detours == 1 and rover.escape == 0


def test_object_memory_requires_two_fresh_matches_and_an_absence():
    from types import SimpleNamespace

    from groenie.lab.scenarios import ObjectMemory

    mem = SimpleNamespace(latest=0, objects={})
    trial = SimpleNamespace(explorer=SimpleNamespace(discovery=mem), presented=True)
    task = ObjectMemory()

    def detect(key):
        mem.latest += 10
        mem.objects = {
            key: SimpleNamespace(last=mem.latest, key=key, label=3, colour=(24, 255, 170))
        }
        task.after(trial)

    task.stage = "First look"
    detect(4)
    for _ in range(5):
        task.after(trial)
    assert not task.first
    detect(4)
    detect(4)
    assert task.first == 4
    trial.presented = False
    task.stage = "Out of sight"
    for _ in range(4):
        mem.latest += 10
        task.after(trial)
    assert task.hidden == 4 and task.false_hits == 0
    task.counts.clear()
    task.stage = "Second look"
    trial.presented = True
    detect(4)
    detect(4)
    assert not task.passed()
    detect(4)
    assert task.passed()
    task.second = 9
    assert not task.passed()
    task.second = 4
    task.false_hits = 1
    assert not task.passed()


def test_home_evaluation_rejects_staying_at_start_and_bad_odometry():
    from groenie.lab.scenarios import RoundTrip

    test = RoundTrip()
    test.home = True
    assert not test.passed()
    test.farthest = 0.62
    test.distance = 0.43
    assert not test.passed()
    test.distance = 0.14
    assert test.passed()


def test_home_route_uses_clear_diagonals_only():
    grid = Grid()
    grid.xy = np.array([0.32, 0.32])
    grid.odds.update({(x, y): -5 for x in range(6) for y in range(6)})
    assert grid.plan((0, 0)) == [(3, 3), (2, 2), (1, 1), (0, 0)]
    grid.cliffs.add((2, 2))
    assert grid.plan((0, 0))
    assert all(x != y for x, y in grid.path[:-1])
    assert (2, 2) not in grid.path
