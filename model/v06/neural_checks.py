"""Offline v06 integration tests. No downloads or planner services."""

import numpy as np
import pytest

from groenie.lab import neural
from groenie.lab.learn import Course
from groenie.lab.stride import Stride
from groenie.lab.trial import Trial
from groenie.walking import Gait


def dummy_actor(n, size):
    params = {
        "obs_normalizer._mean": np.zeros((1, n), np.float32),
        "obs_normalizer._std": np.ones((1, n), np.float32),
    }
    for i, width in enumerate((4, 4, size)):
        params[f"mlp.{2 * i}.weight"] = np.eye(width, n, dtype=np.float32)
        params[f"mlp.{2 * i}.bias"] = np.zeros(width, np.float32)
        n = width
    return params


def test_no_legacy_gait(monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("A scripted gait was requested")

    monkeypatch.delenv("GROENIE_NVIDIA", raising=False)
    monkeypatch.setattr(Gait, "load", forbidden)
    monkeypatch.setattr(Stride, "targets", forbidden)
    weights = {
        "walk": neural.parameters("walk"),
        "velocity": dummy_actor(61, 128),
        "avoid": dummy_actor(1343, 6),
    }
    monkeypatch.setattr(neural, "parameters", weights.__getitem__)
    trial = Trial("neural", {}, live=True)
    try:
        for _ in range(90):
            trial.step(None)
        state = trial.state()
        assert state["duration_s"] == 0 and state["phase"] == "Explore"
        assert state["controller"] == "v06" and state["leg_updates"] == 60
        assert state["nav_updates"] == 30 and not state["leg_clips"]
        motor = trial.explorer.motor
        assert np.any(trial.sim.controller.target[:10] != motor.home[:10])
        with pytest.raises(ValueError, match="Invalid motion"):
            motor.targets(np.nan, 0)
        weights["velocity"]["mlp.4.bias"][0] = np.nan
        with pytest.raises(ValueError, match="Non-finite"):
            motor.targets(0.1, 0)
    finally:
        trial.close()


def test_missing_or_changed_weights_abort(monkeypatch, tmp_path):
    monkeypatch.setattr(neural, "CACHE", tmp_path)
    neural.parameters.cache_clear()
    with pytest.raises(ValueError, match="isaac-setup"):
        neural.parameters("velocity")
    (tmp_path / "velocity.npz").write_bytes(b"corrupt")
    with pytest.raises(ValueError, match="Unexpected v06"):
        neural.parameters("velocity")


def test_navigation_reflection_and_invalid_ranges(monkeypatch):
    obs = np.arange(1343, dtype=np.float32)
    np.testing.assert_array_equal(neural.reflect(neural.reflect(obs)), obs)
    monkeypatch.setattr(neural, "parameters", lambda _: dummy_actor(1343, 6))
    nav = neural.Navigator()
    for age, depth in [(0, -1), (0.26, 1), (0, np.nan)]:
        nav.command.fill(0.1)
        nav.infer(np.zeros(34), np.full((8, 8), depth), age, 0.1, 0)
        assert not nav.command.any() and not nav.action.any()


def test_course_starts_at_servo_home():
    sim = Course(mass=1.05).build()
    np.testing.assert_allclose(sim.data.qpos[sim.qaddr], sim.controller.target)
