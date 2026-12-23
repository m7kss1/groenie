import numpy as np
import pytest

from groenie.fit_walk import score
from groenie.servos import Drive
from groenie.sim import Simulation
from groenie.walking import PERIOD, Gait, trial


def test_targets_ramp_from_home_and_obey_limits():
    sim = Simulation(visual=False, calibration=False)
    gait = Gait.load()
    home = sim.controller.target.copy()
    commands = np.array([gait.targets(home, i, 3 * PERIOD) for i in range(3 * PERIOD + 1)])
    np.testing.assert_array_equal(commands[0], home)
    np.testing.assert_array_equal(commands[-1], home)
    assert np.all(commands[:, 10:] == home[10:])
    assert np.all(commands >= sim.motors.bounds[:, 0])
    assert np.all(commands <= sim.motors.bounds[:, 1])
    assert np.abs(np.diff(commands, axis=0)).max() < 0.05
    for bad in ([1.0], [np.nan] * len(home)):
        with pytest.raises(ValueError):
            sim.step_targets(bad)
    assert sim.data.time == 0


@pytest.mark.parametrize("drive", [Drive(), Drive(voltage=4.8), Drive(delay_ms=24)])
def test_free_base_steps_and_stops(drive):
    sim = Simulation(visual=False, drive=drive, calibration=False)
    assert sim.model.nq == sim.model.nu + 7
    assert not np.any(sim.model.geom_group == 1)
    result = trial(sim, Gait.load(), 10)
    assert result.settled and not result.fell
    assert 18 <= result.steps <= 21
    assert 0.40 < result.forward_m < 0.65
    assert abs(result.lateral_m) < 0.09
    assert abs(result.heading_deg) < 15
    assert result.max_tilt_deg < 12
    assert result.flight_fraction < 0.03
    assert not sim.data.xfrc_applied.any()
    np.testing.assert_array_equal(sim.controller.target, sim.model.qpos0[sim.qaddr].astype("f"))


def test_no_steps_at_rest_and_fitted_gait_improves_on_seed():
    sim = Simulation(visual=False, calibration=False)
    rest = trial(sim, Gait(travel_mm=0, lift_mm=0, crouch_mm=0), 4)
    assert rest.steps == 0 and abs(rest.forward_m) < 0.001
    seed = trial(sim, Gait(), 4)
    gait = trial(sim, Gait.load(), 4)
    assert score(gait, 4) > score(seed, 4)
    assert trial(sim, Gait.load(), 4) == gait
