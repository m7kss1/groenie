"""Offline v02–v04 tests. Test the real NVIDIA models separately with make nvidia-test."""

import json
from concurrent.futures import Future
from types import SimpleNamespace

import httpx
import numpy as np
import pytest
from mcap.reader import make_reader

from groenie.c10 import PROFILE, bench_sim
from groenie.lab.advisor import Advisor, Snapshot, decide
from groenie.lab.experiments import Lab
from groenie.lab.learn import Course, Episode
from groenie.lab.patrol import office_gait
from groenie.lab.stride import LIMIT, Stride, weights
from groenie.lab.trial import Trial
from groenie.walking import Gait


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    monkeypatch.delenv("GROENIE_NVIDIA", raising=False)


def test_stride_acceleration_turning_and_support():
    sim = bench_sim()
    motor = Stride(sim.controller.target, office_gait(Gait.load(PROFILE)), weights())
    gyro = np.zeros(3)
    with pytest.raises(ValueError):
        motor.targets(float("nan"), 0)
    motor.sense(gyro, 4, 4)
    start = motor.targets(0.08, 0.10)
    assert np.max(abs(start - motor.home)) < 0.01
    for _ in range(90):
        motor.sense(gyro, 6, 2)
        q = motor.targets(0.08, 0.10)
        assert np.all(abs(motor.residual) <= LIMIT)
        assert np.all(q >= sim.motors.bounds[:, 0]) and np.all(q <= sim.motors.bounds[:, 1])
    assert motor.turn > 0 and motor.requested_heading > 0 and motor.speed > 0
    assert np.linalg.norm(motor.residual) > 1e-5
    for _ in range(32):
        motor.sense(gyro, 0, 0)
        q = motor.targets(0.08, 0.1)
    assert motor.recovering and motor.catches == 1
    np.testing.assert_allclose(q[:10], motor.home[:10])
    motor.sense(gyro, 4, 4)
    assert not motor.recovering


def test_checkpoint_and_training_fixture(tmp_path):
    bad = tmp_path / "weights.json"
    bad.write_text(json.dumps({"format": "groenie.balance.1", "weights": [[0]]}))
    with pytest.raises(ValueError, match="checkpoint"):
        weights(bad)
    result = Episode(Course(), weights()).run(20)
    assert result["steps"] >= 38 and result["forward_m"] > 0.97 and result["settled"]
    assert abs(result["lateral_m"]) < 0.05 and result["head_rms_deg"] < 3.0
    assert np.isfinite(result["reward"]) and result["peak_500hz_n"] < 40


@pytest.mark.parametrize("mode", ["v02", "v03", "explore", "follow"])
def test_office_skills(mode):
    trial = Trial(mode, {})
    phases = set()
    if mode == "follow":
        trial.duration = 2000
    try:
        while not trial.result:
            trial.step(None)
            phases.add(trial.phase)
        state = trial.state()
        assert trial.result == "Settled" and state["limit_ticks"] == 0
        assert state["visited"] >= 2 and state["decisions"] == 0
        assert abs(state["odom_x"] - state["left_m"]) < 0.45
        assert abs(state["odom_y"] + state["forward_m"]) < 0.45
        if mode == "follow":
            assert {"Approach", "Watch", "Search", "Explore"} <= phases
            assert state["approach_s"] > 2 and state["watch_s"] > 3
            assert state["acquisitions"] >= 2 and state["forward_m"] > 0.15
        else:
            assert {"Brake", "Turn"} <= phases and state["turns"] > 0
            assert state["visited"] >= 5
            if mode == "explore":
                assert "Look" in phases
    finally:
        trial.close()


def test_memory_and_range_override_model():
    trial = Trial("explore", {})
    robot = trial.explorer
    try:
        robot.advisor = SimpleNamespace(action="left", close=lambda: None)
        robot.scan = np.full((8, 8), 0.30)
        assert robot.choose() == 1
        robot.visits.cells[robot.visits.cell(1.35, 0.33)] = 3
        assert robot.choose() == -1
        assert robot.command()[:3] == ("No range", 0, 0)
        robot.clearance = 0.20
        robot.near = True
        assert robot.command()[:3] == ("Brake", 0, 0)
    finally:
        trial.close()


def test_late_and_unavailable_advice_is_discarded(monkeypatch):
    planner = Advisor()
    future = Future()
    future.set_result(("ball", "approach"))
    planner.last = 0
    planner.pending = future
    planner.update(90, True, False, (0, 0), lambda: b"")
    assert planner.action == "approach"
    monkeypatch.setattr("groenie.lab.advisor._POOL.submit", lambda *_: Future())
    planner.update(500, True, False, (0, 0), lambda: b"")
    assert planner.action == ""
    planner.pending.set_exception(httpx.ReadTimeout("offline"))
    planner.update(510, True, False, (0, 0), lambda: b"")
    assert planner.status == "Local fallback" and not planner.action
    planner.pending = Future()
    planner.pending.set_result(("ball", "watch"))
    planner.update(1010, True, False, (0, 0), lambda: b"")
    assert planner.status == "Expired" and not planner.action
    planner.close()


def test_camera_protocol_and_invalid_skill(monkeypatch):
    requests = []

    def fake_post(self, url, json):
        requests.append(json)
        return httpx.Response(
            200,
            request=httpx.Request("POST", url),
            json={"choices": [{"message": {"content": "ball" if len(requests) == 1 else "run"}}]},
        )

    monkeypatch.setattr(httpx.Client, "post", fake_post)
    with pytest.raises(ValueError, match="decision"):
        decide(Snapshot(0, True, False, 0, 0, b"rgb"))
    assert (
        requests[0]["messages"][0]["content"][1]["image_url"]["url"]
        == "data:image/jpeg;base64,cmdi"
    )
    assert "distant" in requests[1]["messages"][0]["content"]


def test_mcap_includes_policy_and_odometry(tmp_path):
    lab = Lab(tmp_path, networks={})
    try:
        lab.begin("explore")
        for _ in range(64):
            lab.advance()
        lab.finish("Stopped")
        with next(tmp_path.glob("*.mcap")).open("rb") as f:
            frames = [
                json.loads(m.data)
                for _, _, m in make_reader(f).iter_messages(topics=["/groenie/state"])
            ]
        assert frames[-1]["controller"] == "v04" and frames[-1]["visited"] == 1
        assert frames[-1]["planner"] == "Onboard"
    finally:
        lab.close()


def test_discovery_uses_visual_memory_and_only_offers_grounded_goals(monkeypatch):
    from groenie.lab.advisor import Sighting, caption, discover

    prompts = []

    def describe(jpeg, question):
        assert "teapot" not in question and "orange" not in question
        return "white teapot" if jpeg == b"a" else "<bad>"

    def choose(task, **kwargs):
        prompts.append(task)
        return "seek_6 | another view of the teapot"

    monkeypatch.setattr("groenie.lab.advisor.describe", describe)
    monkeypatch.setattr("groenie.lab.advisor.plan", choose)
    assert caption({6: b"a", 7: b"b"}) == {6: "white teapot"}
    items = (Sighting(6, "white teapot", 2, 0), Sighting(9, "pink bowl", 0, 3))
    goal = discover(items, 0.21, "roam")
    assert (goal.action, goal.target) == ("seek", 6)
    assert "studied for 3.0s" in prompts[0] and "white teapot" in prompts[0]
    assert "watch_6" not in prompts[0] and "approach_9" not in prompts[0]
    for invalid in ("approach_9", "watch_6", "seek_1", "watch_9 extra"):
        monkeypatch.setattr("groenie.lab.advisor.plan", lambda *_, result=invalid, **kw: result)
        with pytest.raises(ValueError, match="action"):
            discover(items, 0.21, "roam")


def test_discovery_reacquires_by_appearance_and_never_approaches_a_memory():
    from groenie.lab.advisor import Goal
    from groenie.lab.discovery import Discovery

    camera = Discovery(55, 0)
    frame = np.full((360, 640, 3), 227, np.uint8)
    blank = frame.copy()
    frame[140:220, 178:256] = [189, 24, 155]
    frame[140:220, 410:490] = [35, 38, 42]
    joints = np.zeros(15)
    for tick in (0, 10, 20):
        camera.track(tick, frame, 0, joints)
    left, right = sorted(camera.objects.values(), key=lambda o: o.box[0])
    left.name, right.name = "magenta", "charcoal"
    camera.enabled = True
    camera.decisions = 1
    for target, sign in ((left, 1), (right, -1)):
        camera.goal = Goal("approach", target.key, "")
        assert camera.command(20, 0, 1)[3] * sign > 0
        assert camera.command(20, 0, 1)[1] > 0
        assert camera.command(20, 0, 0.3)[1] == 0
    camera.track(30, blank, 0, joints)
    assert camera.command(30, 0, 1)[1] == 0
    camera.goal = Goal("seek", right.key, "")
    assert camera.command(90, 0, 1)[:2] == ("Seek", 0)
    camera.track(100, np.roll(frame, 12, 1), 0, joints)
    assert camera.command(100, 0, 1)[0] == "Watch"
    assert camera.focus(100)["object"] == "charcoal" and camera.matches == 2
    assert len(camera.snapshot(100)) == 2 and not camera.snapshot(1700)


def test_discovery_rejects_stale_labels_and_plans(monkeypatch):
    from groenie.lab.advisor import Goal
    from groenie.lab.discovery import Discovery

    monkeypatch.setenv("GROENIE_NVIDIA", "1")
    discovery = Discovery(55, 0)
    discovery.captured = discovery.started = 0
    discovery.labels, discovery.pending = Future(), Future()
    discovery.labels.set_result({1: "invented"})
    discovery.pending.set_result(Goal("approach", 1, ""))
    image = np.zeros((360, 640, 3), np.uint8)
    image[90:240, 250:390] = 224
    discovery.observe(510, image, 0, np.zeros(15), 1.0)
    assert discovery.objects[1].name == ""
    assert discovery.status == "Expired" and not discovery.goal
    discovery.pending = Future()
    discovery.pending.set_exception(httpx.ReadTimeout("offline"))
    discovery.observe(520, image, 0, np.zeros(15), 1.0)
    assert discovery.status == "Local fallback" and discovery.command(520, 0, 1) is None


def test_discovery_sample_only_changes_the_scene(tmp_path):
    from starlette.testclient import TestClient

    from groenie.lab.protocol import Hub
    from groenie.lab.studio import application

    (tmp_path / "index.html").write_text("/*FOXGLOVE_STUDIO_DEFAULT_LAYOUT_PLACEHOLDER*/")
    lab = Lab(tmp_path / "runs", networks={})
    try:
        lab.begin("discover")
        with TestClient(application(lab, Hub(), ["testserver"], tmp_path)) as client:
            trial = lab.trial
            initial = trial.eye.pixels("head_camera")
            body = {"mode": "discover", "action": "show", "delay": 20, "color": "c725ad"}
            assert client.post("/run", json={**body, "color": "999"}).status_code == 400
            state = client.post("/run", json=body).json()
            assert state["presented"] and state["sample_color"] == "c725ad"
            assert state["time_s"] == state["decisions"] == state["remembered"] == 0
            assert np.count_nonzero(initial != trial.eye.pixels("head_camera")) > 5000
            assert client.post("/run", json={**body, "action": "hide"}).status_code == 200
            np.testing.assert_array_equal(initial, trial.eye.pixels("head_camera"))
            for _ in range(100):
                lab.advance()
            assert trial.state()["planner"] == "Local exploration" and trial.phase == "Explore"
            assert not trial.state()["intent"] and trial.state()["remembered"] == 0
    finally:
        lab.close()
