"""Sensor and scoring regressions. Run on CPU without downloaded actors."""

from types import SimpleNamespace

import numpy as np
import pytest

from groenie.lab.mapping import Grid
from groenie.lab.office import office, office_sim, spawn
from groenie.lab.pedestrian import move
from groenie.lab.perception import Memory
from groenie.lab.rover import Rover
from groenie.lab.survey import Survey, accessible, index
from groenie.lab.trial import Trial
from groenie.media import Cameras
from tools.rover_suite import summary


def test_reproducible_layouts_and_clear_starts():
    seen = set()
    for seed in range(100):
        origin = spawn(seed)
        seen.add(origin)
        assert accessible(seed, origin)[tuple(index(origin))]
    assert len(seen) == 100
    a = office(42)
    office.cache_clear()
    assert a == office(42) and a != office(43)
    s = office_sim(mode="rover", seed=42)
    assert np.allclose(s.data.qpos[:2], spawn(42))
    s.reset()
    assert np.allclose(s.data.qpos[:2], spawn(42))


@pytest.mark.parametrize("seed", [-1, 1.3, False, {}, [0], 1000000])
def test_bad_layout_does_not_start_a_trial(seed):
    with pytest.raises(ValueError, match="Floor plan"):
        Trial("rover", {}, seed=seed)


def test_survey_separates_path_radius_turns_and_visibility():
    sim = office_sim(mode="rover")
    survey = Survey(None, sim.data.qpos[:2])
    survey.observe(sim, np.full(64, np.nan))
    assert survey.state()["surveyed_pct"] == 0
    survey.observe(sim, sim.tof())
    pct = survey.state()["surveyed_pct"]
    assert 0 < pct < 100
    survey.observe(sim, sim.tof())
    assert survey.state()["surveyed_pct"] == pct
    for i, x in enumerate((0.5, 0), 1):
        sim.data.qpos[0] = x
        survey.update(SimpleNamespace(sim=sim, tick=i * 100, phase="Turn" if i == 1 else "Explore"))
    r = survey.state()
    assert (r["path_m"], r["max_radius_m"], r["from_start_m"], r["turn_pct"]) == (1, 0.5, 0, 50)
    assert (
        summary([{**r, "contact": False, "fall": True, "outcome": "Recovered after fall"}])[
            "failed"
        ]
        == 1
    )


def test_grid_keeps_a_frontier_until_blocked():
    g = Grid()
    g.odds.update({(x, y): -3 for x in range(-4, 5) for y in range(-18, 1)})
    assert g.plan()
    original = g.destination
    g.yaw = 1.6
    assert g.plan()[-1] == original
    g.cliffs.add(original)
    assert g.plan() and g.destination != original and original not in g.path


def test_guided_marker_uses_camera_and_can_disappear(monkeypatch):
    monkeypatch.setenv("GROENIE_PEOPLE", "0")
    sim = office_sim(mode="person")
    eye = Cameras(sim)
    memory = Memory(sim.model.camera("head_camera").fovy[0], 0.0)
    memory.marker_trial = True
    try:
        for tick in (0, 10, 1200, 1500, 1510):
            move(sim, tick / 100)
            memory.scan = sim.tof()
            memory.rotation = sim.data.site("tof").xmat.reshape(3, 3).copy()
            obs = memory.social_observation(tick, eye.pixels("head_camera"))
            if tick == 1200:
                assert not obs.get("person")
            else:
                assert obs["person"] and 0.8 < obs["depth"] < 2.2
                assert obs["confirmed"] == (tick in (10, 1510))
    finally:
        memory.close()
        eye.close()


def test_async_person_requires_two_unique_boxes_at_matching_depth(monkeypatch):
    memory = Memory(54.5, 0.0)
    people = memory.people
    people.enabled = True
    box = {"person": True, "center": [0.5, 0.5], "box": [0.1, 0.1, 0.8, 0.8]}
    monkeypatch.setattr(people, "observe", lambda *_: box)
    try:
        memory.rotation = np.eye(3)
        memory.scan = np.ones(64)
        people.seen = 0
        assert not memory.social_observation(0, None)["confirmed"]
        memory.scan = np.full(64, -1.0)
        repeated = memory.social_observation(10, None)
        assert not repeated["confirmed"] and repeated["depth"] > 0.8
        people.seen = 50
        memory.scan = np.ones(64)
        assert memory.social_observation(50, None)["confirmed"]
        people.seen = 100
        memory.scan = np.full(64, -1.0)
        assert not memory.social_observation(100, None)["confirmed"]
        box["box"] = None
        assert not memory.social_observation(110, None).get("confirmed")
        assert not memory.social_observation(190, None)
    finally:
        memory.close()


def test_person_commands_veto_stale_depth_floor_and_hand():
    r = object.__new__(Rover)
    r.grid = Grid()
    r.grid.floor_clear = True
    r.tick = 100
    r.next_look = 1050
    r.rest_until = r.pause_until = r.greeting_until = 0
    r.returning = r.near = r.following = False
    r.clearance = 0.65
    r.yaw = r.pitch = 0.0
    r.gesture = ""
    obs = {"person": True, "center": [0.5, 0.52], "seen": 100, "confirmed": True, "depth": 1.1}
    r.discovery = SimpleNamespace(social=obs, focal=350)
    assert r.command()[0] == "Follow person"
    r.grid.danger = True
    assert r.command()[1] == 0
    r.grid.danger = False
    obs["depth"] = 0.60
    assert r.command()[1] == 0
    obs["depth"] = 1.1
    r.tick = 180
    assert r.command()[1] == 0
    obs.update(gesture="Pointing_Up", seen=180)
    assert r.command()[4] < 0
    obs["gesture"] = "Open_Palm"
    assert r.command()[0] == "Palm stop"
    obs.clear()
    r.tick += 180
    assert r.command()[0] == "Palm stop"


def test_time_limit_during_recovery_still_fails():
    row = {
        "path_m": 1,
        "turn_pct": 0,
        "surveyed_pct": 20,
        "max_radius_m": 1,
        "outcome": "Complete",
        "contact": False,
        "fall": True,
    }
    assert summary([row])["failed"] == 1


def test_slow_profile_has_a_distinct_recorded_policy():
    from groenie.lab.telemetry import rover_hashes

    base = rover_hashes()
    slow = rover_hashes(True)
    assert base["policy"] != slow["policy"]
    assert {k for k in base if base[k] != slow[k]} == {"policy"}


def test_return_follows_the_outbound_trail_only_while_a_path_exists():
    g = Grid()
    for y in (-0.08, -0.2, -0.4, -0.6, -0.8):
        g.xy = np.array([0.0, y])
        g.remember()
    assert len(g.trail) == 5
    g.path = [(1, -10)]
    assert g.route() == pytest.approx(np.pi / 2)
    g.retracing = True
    assert abs(g.route()) == pytest.approx(np.pi)
    g.path.clear()
    assert g.route() is None
    g.xy = np.array([0.8, -0.8])
    g.path = [(10, -11)]
    assert g.route() == pytest.approx(0.0)


def test_resuming_exploration_restores_the_slow_bus_limit():
    r = object.__new__(Rover)
    r.returning = False
    r.grid = Grid()
    r.slow_bus = True
    r.motor = SimpleNamespace(moving_speed_limit=0.076)
    r.cruise_limit = r.motor.moving_speed_limit
    r.go_home()
    assert r.grid.retracing and r.motor.moving_speed_limit == 0.065
    r.go_home()
    assert not r.grid.retracing and r.motor.moving_speed_limit == r.cruise_limit


def test_thin_leg_between_rays_still_blocks_the_hood():
    g = Grid()
    leg = np.full((8, 8), -1.0)
    leg[3:5, 3] = 0.5
    for _ in range(5):
        g.observe((0, 0), 0.0, np.eye(3), leg)
    assert not g.obstructed
    # Rays can pass either side of a 45 mm leg within the same 80 mm map cell.
    for _ in range(21):
        g.observe((0, 0), 0.0, np.eye(3), np.ones((8, 8)))
    assert g.odds[1, -7] < 0
    unseen = np.full((8, 8), -1.0)
    g.observe((0, -0.34), 0.0, np.eye(3), unseen)
    assert g.obstructed
    for _ in range(47):
        g.observe((0, -0.34), 0.0, np.eye(3), unseen)
    assert g.obstructed
    g.observe((0, -0.34), 0.0, np.eye(3), unseen)
    assert not g.obstructed


def test_solid_wall_uses_the_regular_map_without_the_extra_brake():
    g = Grid()
    scan = np.full((8, 8), 0.5)
    for _ in range(5):
        g.observe((0, 0), 0.0, np.eye(3), scan)
    assert max(g.odds.values()) == 10
    assert not g.confirmed
