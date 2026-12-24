"""Exercise the actual downloaded NVIDIA checkpoints in MuJoCo."""

import numpy as np
import pytest

from groenie.lab.learn import Course
from groenie.lab.neural import Navigator, NeuralWalk
from groenie.lab.trial import Trial
from groenie.walking import Gait


def steering(left, right):
    nav = Navigator()
    body = np.zeros(34, np.float32)
    body[5] = -1
    scan = np.full((8, 8), left, np.float32)
    scan[:, 4:] = right
    for i in range(60):
        nav.infer(body, scan, (i % 5) * 0.02, 0.106, 0)
    return nav.command


def test_real_tof_policy_steers_away_from_either_side():
    assert steering(1, 1)[0] > 0.09 and abs(steering(1, 1)[2]) < 0.001
    assert steering(0.34, 2)[2] < -0.1
    assert steering(2, 0.34)[2] > 0.1


@pytest.mark.parametrize("rate", [-0.22, 0.22])
def test_neural_turn_and_stop(rate):
    sim = Course().build()
    motor = NeuralWalk(sim)
    for k in range(680):
        motor.sense(sim.data.sensor("gyro").data, *sim.data.sensordata[-2:])
        sim.step_targets(motor.targets(0, rate if 30 <= k < 550 else 0, down=0.16))
        assert sim.data.body("trunk").xmat[8] > 0.95
    assert 0.7 < motor.heading * np.sign(rate) < 1.65
    assert not motor.clipped and motor.power == 0
    assert np.linalg.norm(sim.data.qvel[:3]) < 0.01


def test_real_office_without_gait(monkeypatch):
    monkeypatch.delenv("GROENIE_NVIDIA", raising=False)
    monkeypatch.setattr(Gait, "load", lambda *_: pytest.fail("Unexpected gait load"))
    trial = Trial("neural", {})
    try:
        while not trial.result:
            trial.step(None)
        s = trial.state()
        assert s["result"] == "Settled" and s["leg_updates"] == 5970
        assert s["nav_updates"] > 500 and s["visited"] >= 3
        assert s["leg_clips"] == s["limit_ticks"] == 0
    finally:
        trial.close()


def test_encoders_reach_the_leg_head_through_isaac_lab():
    sim = Course().build()
    first, second = NeuralWalk(sim), NeuralWalk(sim)
    for motor in (first, second):
        motor.sense(np.zeros(3), 4, 4)
    q = first.targets(0.106, 0)
    # Same command, memory, gyro and loads. Encoders only enter the frozen network.
    sim.data.qpos[sim.qaddr[2]] += 0.1
    other = second.targets(0.106, 0)
    assert np.max(abs(other[:10] - q[:10])) > 1e-6
