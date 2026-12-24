"""Run via make hardware-check after generating the v01 twin."""

import numpy as np
import pytest

from groenie.navigation import navigate
from groenie.sim import bench_sim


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


def test_drive_trace_includes_impacts_between_actions():
    import io

    from groenie.model import PROFILE
    from groenie.walking import Gait, trial
    from tools.walk import drive_trace, summarize_drive

    sim = bench_sim()
    sim.watch_contacts = True
    output = io.StringIO()
    samples = drive_trace(sim, output)
    result = trial(sim, Gait.load(PROFILE), 4)
    report = summarize_drive(sim, samples)
    output.seek(0)
    rows = np.loadtxt(output, delimiter=",", skiprows=1)
    assert len(rows) == report["samples"] == round(sim.data.time / sim.model.opt.timestep)
    assert np.allclose(np.diff(rows[:, 0]), sim.model.opt.timestep)
    assert np.allclose(rows[:, 4:7].sum(axis=1), rows[:, 7])
    assert np.min(rows[:, 4:]) >= 0
    assert report["peak_draw_A"] == max(rows[:, 7])
    assert report["peak_foot_N"] == pytest.approx(sim.peak_load)
    assert report["peak_foot_N"] > result.peak_load_n
