"""Integration with the installed NVIDIA checkpoints and simulated sensor transport."""

import numpy as np
import pytest

from groenie.lab.learn import Course
from groenie.lab.locomotion import Locomotion
from tools.fixture import simulate
from tools.train_ppo import COMMANDS


@pytest.mark.parametrize("delay", [16, 20, 24])
@pytest.mark.parametrize("skill", range(5))
def test_direction_and_stop(delay, skill):
    s = Course(delay=delay).build()
    m = Locomotion(s, terrain=True)
    for _ in range(30):
        s.step_targets(m.home)
    d = s.data
    for i in range(640):
        m.sense(d.sensor("gyro").data, *d.sensordata[-2:])
        s.step_targets(m.move(*(COMMANDS[skill] if i < 520 else (0.0, 0.0, 0.0))))
        assert d.body("trunk").xmat[8] > 0.95
    x, y = d.qpos[:2]
    assert [-y > 0.44, y > 0.22, x > 0.16, x < -0.16, m.heading > 0.7][skill]
    assert m.power == 0 and np.linalg.norm(d.qvel[:3]) < 0.01 and min(d.sensordata[-2:]) > 1
    assert abs(m.heading) < 0.24 or skill == 4


def test_virtual_sensor_loop():
    data = simulate()
    assert data["frames"] == 650 and data["upright"] and data["forward_m"] > 0.40
