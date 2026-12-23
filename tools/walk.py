"""Measure one C09 walk, optionally filming the same simulation in real time."""

import argparse
import csv
import json
import os
import sys
from contextlib import ExitStack
from dataclasses import asdict
from pathlib import Path

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

from groenie import c10
from groenie.firmware import TICK
from groenie.servos import Drive
from groenie.sim import Simulation
from groenie.walking import PROFILE, Gait, trial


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
    report = {
        "gait": asdict(gait),
        "drive": asdict(drive),
        "cycles": args.cycles,
        "trial": asdict(result),
    }
    (args.out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(asdict(result), indent=2))
    if result.fell or not result.settled or result.steps < args.cycles or result.forward_m <= 0:
        raise SystemExit("Walking trial failed")


if __name__ == "__main__":
    main()
