"""Measure a walk at both the controller rate and the drive physics rate."""

import argparse
import csv
import json
import os
import sys
from contextlib import ExitStack
from dataclasses import asdict
from pathlib import Path

import numpy as np

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

from groenie import ROOT, c10
from groenie.firmware import TICK
from groenie.servos import Drive
from groenie.sim import Simulation
from groenie.walking import PROFILE, SETTLE, Gait, trial


def drive_trace(sim, stream):
    """Observe every physics step, including impacts between controller ticks."""
    with (ROOT / "hardware/axes.csv").open() as axes:
        assert list(sim.motors.names) == [r["firmware_axis"] for r in csv.DictReader(axes)]
    writer = csv.writer(stream)
    writer.writerow(
        [
            "time_s",
            "left_N",
            "right_N",
            "bus_V",
            "left_leg_A",
            "right_leg_A",
            "head_neck_A",
            "total_A",
        ]
    )
    samples = []

    def observe(s):
        # Input draw without credit for regeneration. No electronics overhead.
        supply = np.maximum(0, s.motors.current * s.motors.duty)
        left, right = (s.data.sensor(side + "_load").data[0] for side in ("left", "right"))
        branches = supply.reshape(3, 5).sum(axis=1)
        row = (left, right, s.motors.voltage, *branches, branches.sum())
        samples.append(row)
        writer.writerow([round(s.data.time - SETTLE * TICK, 8), *row])

    sim.on_drive_step = observe
    return samples


def summarize_drive(sim, samples):
    values = np.asarray(samples)
    return {
        "sample_interval_s": sim.model.opt.timestep,
        "samples": len(samples),
        "peak_foot_N": float(values[:, :2].max()),
        "min_bus_V": float(values[:, 2].min()),
        "branch_peak_A": dict(
            zip(("left", "right", "head"), values[:, 3:6].max(axis=0).tolist(), strict=True)
        ),
        "peak_draw_A": float(values[:, -1].max()),
        "mean_draw_A": float(values[:, -1].mean()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--c10", action="store_true")
    parser.add_argument("--cycles", type=int, default=20)
    parser.add_argument("--voltage", type=float, default=5)
    parser.add_argument("--delay-ms", type=int, default=20)
    parser.add_argument("--out", type=Path, default=Path("build/walk"))
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    gait = Gait.load(args.profile or (c10.PROFILE if args.c10 else PROFILE))
    drive = Drive(voltage=args.voltage, delay_ms=args.delay_ms)
    if args.c10:
        sim = c10.bench_sim(args.voltage, args.delay_ms, args.record)
        drive = sim.motors.config
    else:
        sim = Simulation(visual=args.record, drive=drive, calibration=False)
    with ExitStack() as stack:
        if args.record:
            from tools.walk_clip import film

            capture = stack.enter_context(
                film(sim, args.out / "walk.mp4", "v01" if args.c10 else "C09")
            )
        load_file = stack.enter_context((args.out / "loads.csv").open("w", newline=""))
        samples = drive_trace(sim, load_file)
        stream = stack.enter_context((args.out / "trace.csv").open("w", newline=""))
        writer = csv.writer(stream)
        writer.writerow(
            [
                "time_s",
                "forward_m",
                "left_m",
                "height_m",
                "left_N",
                "right_N",
                "left_clearance_m",
                "right_clearance_m",
                "steps",
                "bus_V",
            ]
        )
        origin = sim.data.qpos[:2].copy()

        def trace(tick, sim, feet, steps):
            if tick == -1:
                origin[:] = sim.data.qpos[:2]
            x, y = sim.data.qpos[:2] - origin
            writer.writerow(
                [
                    (tick + 1) * TICK,
                    -y,
                    x,
                    sim.data.qpos[2],
                    *(foot.load[0] for foot in feet),
                    *(foot.clearance for foot in feet),
                    steps,
                    sim.motors.voltage,
                ]
            )
            if args.record:
                capture(tick, steps, -y)

        result = trial(sim, gait, args.cycles, trace)
        sim.on_drive_step = None
    report = {
        "gait": asdict(gait),
        "drive": asdict(drive),
        "cycles": args.cycles,
        "trial": asdict(result),
        "physics": summarize_drive(sim, samples),
    }
    (args.out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(asdict(result), indent=2))
    if result.fell or not result.settled or result.steps < args.cycles or result.forward_m <= 0:
        raise SystemExit("Walking trial failed")


if __name__ == "__main__":
    main()
