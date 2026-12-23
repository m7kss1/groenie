"""Measure commanded and simulated idle motion independently of browser rendering."""

import csv
from pathlib import Path

import numpy as np

from .firmware import TICK
from .servos import DEFAULT_DRIVE
from .sim import Simulation


def sample(autonomous, drive=DEFAULT_DRIVE):
    sim = Simulation(visual=False, drive=drive)
    sim.autonomous = autonomous
    sim.advance(round(2 / TICK))  # let the initial contact transient settle
    yaw = sim.controller.names.index("head_yaw")
    rows = []
    for _ in range(round(10 / TICK)):
        sim.advance()
        motors = sim.motors
        d = sim.data
        rows.append(
            (
                d.time,
                np.degrees(sim.controller.target[yaw]),
                np.degrees(d.joint("head_yaw").qpos[0]),
                1000 * d.body("trunk").xpos[2],
                d.sensor("left_load").data[0],
                d.sensor("right_load").data[0],
                np.max(np.abs(d.actuator_force)),
                motors.voltage if motors else np.nan,
                np.max(np.abs(motors.current)) if motors else np.nan,
                np.max(motors.current * motors.duty) if motors else np.nan,
                np.sum(motors.limited) if motors else np.nan,
            )
        )
    return np.array(rows)


if __name__ == "__main__":
    path = Path("build/motion.csv")
    path.parent.mkdir(exist_ok=True, parents=True)
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "mode",
                "time_s",
                "yaw_command_deg",
                "yaw_deg",
                "trunk_z_mm",
                "left_N",
                "right_N",
                "peak_abs_torque_Nm",
                "bus_V",
                "peak_abs_phase_A",
                "peak_supply_A",
                "limited_channels",
            ]
        )
        for mode, auto, drive in [
            ("legacy_pd", True, None),
            ("quiet", False, DEFAULT_DRIVE),
            ("live", True, DEFAULT_DRIVE),
        ]:
            traces = sample(auto, drive)
            writer.writerows([mode, *row] for row in traces)
            _, goal, yaw, z, left, right, torque, bus, phase, supply, limited = traces.T
            print(f"{mode} / 10 s")
            print(
                f"  yaw command {goal.min():.4f}..{goal.max():.4f}°, measured {yaw.min():.4f}..{yaw.max():.4f}°"
            )
            print(
                f"  max yaw rate {np.max(abs(np.diff(yaw))) / TICK:.2f}°/s, trunk travel {np.ptp(z):.4f} mm"
            )
            print(
                f"  minimum foot load {min(left.min(), right.min()):.3f} N, peak torque {torque.max():.3f} Nm"
            )
            if drive:
                print(
                    f"  minimum bus {bus.min():.3f} V, peak winding {phase.max():.3f} A, peak input per servo {supply.max():.3f} A, samples at current limit {np.count_nonzero(limited)}"
                )
