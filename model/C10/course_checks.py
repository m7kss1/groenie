"""Run via make hardware-check after generating the C10 twin."""

import numpy as np
import pytest

from groenie.c10 import bench_sim
from groenie.navigation import navigate


@pytest.mark.parametrize("direction", ["left", "right"])
def test_obstacle_avoidance(direction):
    sim = bench_sim(targets=True)
    if direction == "right":
        for name in ("ball", "stand"):
            sim.model.geom(name).pos[0] *= -1
    result = navigate(sim)
    assert result["events"] == ["brake", direction, "resume"]
    sign = 1 if direction == "left" else -1
    assert sign * result["left_m"] > 0.12
    assert 60 < sign * result["gyro_turn_deg"] < 105
    assert result["state"] == "stopped"


@pytest.mark.parametrize("fail_at", [0.0, 1.6])
def test_range_loss(fail_at):
    sim = bench_sim(targets=True)
    sensor = sim.tof
    sim.tof = lambda: sensor() if sim.data.time < fail_at else np.full((8, 8), -1)
    result = navigate(sim)
    assert result["events"] == (["brake"] if fail_at else [])
    assert abs(sim.data.qpos[1]) < 0.25
