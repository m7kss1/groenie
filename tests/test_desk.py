"""Desk decisions are driven by simulation time, never by polling the web panel."""

import math

import numpy as np
import pytest

from groenie.desk import Companion, Desk
from groenie.firmware import Command
from groenie.media import Cameras
from groenie.sim import Simulation


def test_absence_sleep_and_contact():
    pet = Companion()
    assert pet.choose(43).expression == "sleeping"
    pet.event(44, "arrive")
    assert pet.choose(44).expression == "greet"
    pet.event(45, "arrive")
    assert pet.choose(46.1).expression == "rest"
    assert pet.social > 0
    assert pet.choose(90).expression == "rest"
    pet.event(91, "leave")
    assert pet.choose(92).yaw > 20
    assert pet.choose(99).expression == "sleeping"
    pet.event(100, "hand", yaw=-20, pitch=8)
    assert pet.choose(100) == Command("curious", -20, 8)
    assert pet.choose(102).expression == "rest"


def test_task_status_and_interruptions():
    pet = Companion()
    pet.event(0, "start")
    assert pet.choose(1).expression == "working"
    pet.event(2, "hand", yaw=20, pitch=4)
    assert pet.choose(2).yaw == 20
    assert pet.choose(3.5).expression == "working"
    pet.event(4, "start")
    assert pet.choose(5).expression == "rest"
    assert pet.status(5)["working"]
    pet.event(6, "done")
    assert pet.choose(6).expression == "success"
    assert not pet.status(6)["working"]
    assert pet.choose(10).pitch > 0
    pet.event(11, "failed")
    assert pet.choose(11).expression == "sad"
    assert pet.choose(15).pitch < 0
    pet.event(17, "start")
    assert pet.choose(106).expression == "rest"
    assert not pet.status(108)["working"]
    assert pet.choose(151).expression == "sleeping"


def test_no_repeat_on_static_ball_and_no_stale_tracking():
    pet = Companion()
    pet.see(0, (-20, 1))
    assert pet.choose(0).expression == "curious"
    pet.see(0.2, None)
    assert pet.choose(0.4).expression == "curious"
    assert pet.choose(0.8).expression == "rest"
    for i in range(1, 25):
        t = 0.8 + i / 5
        pet.see(t, (-20 + math.sin(i) * 4, 1))
        if t > 2.4:
            assert pet.choose(t).expression == "rest"
    pet.see(6, (16, -3))
    assert pet.choose(6) == Command("curious", 16, -3)


@pytest.mark.parametrize("bad", [None, "4", True, float("nan"), 13, float("inf")])
def test_bad_hand_cue_is_atomic(bad):
    pet = Companion()
    with pytest.raises(ValueError):
        pet.event(45, "hand", yaw=-30, pitch=bad)
    assert pet.choose(45).expression == "sleeping"


def test_moving_fixture_only_attracts_attention_through_simulated_eye(monkeypatch):
    sim = Simulation(visual=False)
    cameras = Cameras(sim)
    sim.desk = desk = Desk(cameras)
    try:
        sim.advance(300)
        assert sim.command.expression == "rest"
        with monkeypatch.context() as patch:
            patch.setattr(cameras, "ball_bearing", lambda: None)
            desk.event("move_ball")
            sim.advance(200)
            assert sim.model.geom("ball").pos[0] > 0.15
            assert sim.command.expression == "rest"
        sim.advance(90)
        assert sim.command.expression == "curious" and sim.command.yaw > 14
        assert sim.data.joint("head_yaw").qpos[0] > 0.2
        sim.advance(360)
        assert sim.command.expression == "rest"
        sim.reset()
        assert sim.model.geom("ball").pos[0] == desk.home
    finally:
        cameras.close()


def test_standing_pet():
    sim = Simulation(visual=False)
    cameras = Cameras(sim)
    sim.desk = desk = Desk(cameras)
    try:
        desk.event("arrive")
        jaw = []
        for tick in range(1200):
            if tick == 230:
                desk.event("hand", yaw=-30, pitch=8)
            if tick == 370:
                desk.event("leave")
            sim.advance()
            jaw.append(float(sim.data.joint("mouth").qpos[0]))
            assert np.min(sim.data.sensordata[-2:]) > 1
            assert np.max(np.abs(sim.data.qpos[:2])) < 0.006
        assert 0.11 < max(jaw) < math.radians(12)
        assert sim.command.expression == "sleeping"
        assert sim.controller.ring.max() < 0.1
        sim.set_command(Command("alert"))
        sim.advance(50)
        assert sim.command.expression == "alert" and sim.telemetry()["pet"] is None
        sim.reset()
        assert sim.telemetry()["pet"]["present"] is False
    finally:
        cameras.close()
