"""One bounded obstacle-avoidance exercise in MuJoCo using ToF and trunk gyro."""

from dataclasses import replace
from math import degrees

import numpy as np

from .firmware import TICK
from .model import PROFILE
from .sim import bench_sim
from .walking import PERIOD, SETTLE, STOP, Gait


def choose_turn(grid):
    """Turn toward the less obstructed half. Positive yaw faces the robot's left."""
    if grid.shape != (8, 8) or not np.isfinite(grid).all() or not (grid > 0).any():
        return 0
    values = np.where(grid > 0, grid, 4)
    return 1 if np.percentile(values[:, :4], 10) >= np.percentile(values[:, 4:], 10) else -1


def obstacle(grid):
    if not choose_turn(grid):
        return True
    return np.any((grid > 0) & (grid < 0.30))


def navigate(sim, capture=None):
    """Approach, brake, turn once, recheck, and walk a second bounded segment."""
    sim.reset()
    home = sim.controller.target.copy()
    initial = sim.data.qpos[:2].copy()
    gait = Gait.load(PROFILE)
    events = []
    gyro = sim.data.sensor("gyro").data
    time = 0

    def step(target, mode):
        nonlocal time
        sim.step_targets(target)
        if sim.data.body("trunk").xmat[8] < 0.90 or sim.data.qpos[2] < 0.085:
            raise RuntimeError("Unstable base")
        for contact in sim.data.contact:
            if 1 in sim.model.geom_group[contact.geom]:
                raise RuntimeError("Contact with a target")
        if capture:
            capture(time, mode)
        time += 1

    def hold():
        for _ in range(STOP):
            step(home, "Hold")
        if min(sim.data.sensor(side + "_load").data[0] for side in ("left", "right")) < 1:
            raise RuntimeError("Unstable stop")

    def walk(cycles):
        end = cycles * PERIOD
        tick = 0
        brake = False
        while tick < end:
            if tick % 10 == 0 and not brake:
                grid = sim.tof()
                if obstacle(grid):
                    if tick == 0:
                        return False
                    brake = True
                    # Finish the current weight transfer and ramp to HOME.
                    end = min(end, (tick // PERIOD + 1) * PERIOD + PERIOD // 2)
                    events.append("brake")
            step(gait.targets(home, tick, end), "Brake" if brake else "Walk")
            tick += 1
        hold()
        return brake

    for _ in range(SETTLE):
        step(home, "Ready")
    if not walk(12):
        return {"events": events, "state": "stopped"}
    direction = choose_turn(sim.tof())
    if not direction:
        return {"events": events, "state": "no range"}
    events.append("left" if direction > 0 else "right")
    # Opposite fore-aft excursions on the two legs. The gyro ends the turn.
    turn = [replace(gait, travel_mm=direction * distance, yaw=-0.03) for distance in (6, -6)]
    end = PERIOD * 28
    yaw = 0.0
    tick = 0
    while tick < end:
        if direction * yaw >= 75:
            end = min(end, tick + PERIOD // 2)
        q = turn[0].targets(home, tick, end)
        q[5:10] = turn[1].targets(home, tick, end)[5:10]
        step(q, "Turn " + events[-1])
        yaw += degrees(float(gyro[2])) * TICK
        tick += 1
    hold()
    if direction * yaw >= 75 and not obstacle(sim.tof()):
        events.append("resume")
        walk(6)
    pos = sim.data.qpos[:2] - initial
    return {
        "events": events,
        "state": "stopped",
        "gyro_turn_deg": round(yaw, 1),
        "left_m": round(float(pos[0]), 3),
        "forward_m": round(float(-pos[1]), 3),
    }


if __name__ == "__main__":
    print(navigate(bench_sim(targets=True)))
