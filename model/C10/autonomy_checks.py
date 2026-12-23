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
