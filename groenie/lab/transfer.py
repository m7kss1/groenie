"""Reproducible CPU trials through the OpenRB body controller and simulated TTL bus."""

import argparse
import csv
import json
import struct
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from ..sil import Trip, VirtualBoard
from ..walking import PERIOD, SETTLE, trial
from .learn import Course
from .locomotion import Locomotion

FAULTS = {
    "missing": "status",
    "crc": "status",
    "servo": "torque",
    "encoder": "encoder",
    "brownout": "voltage",
    "hot": "temperature",
    "overcurrent": "current",
    "enable": "interlock",
    "disconnect": "interlock",
    "imu": "interlock",
    "slow_bus": "timeout",
    "host": "timeout",
}


@dataclass(frozen=True)
class Case:
    seed: int
    fault: str = ""
    delay: int = 20
    randomize: bool = True
    cycles: int = 10
    speed: float = 0.076


def cases(seed, count):
    # Identical perturbations on each clean walk and its faulted counterpart.
    for i in range(count):
        delay = (16, 20, 24)[(i + i // len(FAULTS)) % 3]
        yield Case(seed + i, delay=delay)
        yield Case(seed + i, tuple(FAULTS)[i % len(FAULTS)], delay)


def inject(port, fault, axis):
    row = port.bus.rows[axis - 1]
    if fault == "missing":
        port.bus.drop = axis
    elif fault == "crc":
        port.bus.corrupt = axis
    elif fault == "servo":
        row[64] = 0
    elif fault == "encoder":
        struct.pack_into("<i", row, 132, 4096)
    elif fault == "brownout":
        struct.pack_into("<H", row, 144, 42)
    elif fault == "hot":
        row[146] = 55
    elif fault == "overcurrent":
        struct.pack_into("<h", row, 126, 1800)
    elif fault in ("enable", "disconnect", "imu"):
        port.flags &= ~{"enable": 1, "disconnect": 2, "imu": 4}[fault]
    elif fault == "slow_bus":
        port.bus.baud = 57600
    elif fault == "host":
        port.watch(35000)
    else:
        raise ValueError(f"Unknown fault {fault}")


def assembly(case, rng):
    if not case.randomize:
        return Course(delay=case.delay, speed=case.speed).build(), {}
    draw = rng.uniform
    course = Course(
        delay=case.delay,
        speed=case.speed,
        volts=draw(4.85, 5.15),
        mass=draw(0.92, 1.08),
        friction=draw(0.55, 1.1),
        carpet=bool(rng.integers(2)),
        bar_mm=float(rng.choice([0, 0, 1, 3])),
        distance=draw(0.12, 0.22),
    )
    sim = course.build()
    m = sim.model
    head = draw(-0.002, 0.002, 3)
    sole = draw(-0.0005, 0.0005)
    stiffness = draw(0, 0.01)
    m.body("head").ipos[:] += head
    m.geom("left_sole").pos[2] += sole
    m.jnt_stiffness[m.actuator_trnid[sim.channels, 0]] += stiffness
    m.qpos_spring[sim.qaddr] = sim.home
    sim.motors.kt *= draw(0.96, 1.04, 15)
    sim.motors.resistance *= draw(0.96, 1.04, 15)
    sim.motors.params["friction_base"] *= draw(0.85, 1.15, 15)
    mj.mj_setConst(m, sim.data)
    sim.reset()
    return sim, {
        "course": asdict(course),
        "head_m": head.tolist(),
        "sole_m": sole,
        "cable_nm_rad": stiffness,
    }


class Walk:
    def __init__(self, body, speed):
        self.body = body
        self.motor = Locomotion(body, terrain=True)
        self.speed = speed

    def targets(self, home, tick, duration):
        sample = self.body.read()
        self.motor.sense(sample.gyro, *sample.loads)
        return self.motor.targets(self.speed if 0 <= tick < duration - PERIOD // 2 else 0, 0)


def run(case, trace=None):
    rng = np.random.default_rng(case.seed)
    sim, build = assembly(case, rng)
    board = VirtualBoard(sim)
    port = board.port
    gait = Walk(board, case.speed)
    axis = int(rng.integers(1, 16))
    when = int(rng.integers(SETTLE + 15, SETTLE + min(128, case.cycles * PERIOD)))
    if case.randomize:
        port.offset = rng.integers(-2, 3, 15)
        port.play = rng.uniform(0, 0.004)
        build.update(play_rad=port.play, offset_ticks=port.offset.tolist())
    injected = False

    def inputs(p):
        nonlocal injected
        if case.randomize:
            p.host_us = int(rng.integers(200, 1000))
            p.bus.delay_us = int(rng.integers(40, 350))
            p.imu_noise = rng.normal(size=6) * [0.002, 0.002, 0.002, 0.05, 0.05, 0.05]
            p.load_noise = rng.normal(0, 0.04, 2)
        if case.fault and p.tick == when:
            injected = True
            inject(p, case.fault, axis)

    def record(tick, s, feet, steps):
        trace.writerow(
            [
                tick,
                steps,
                *s.data.qpos[:3],
                s.motors.voltage,
                *s.read().loads,
                *s.controller.target,
                *s.read().position,
            ]
        )

    port.inject = inputs
    metrics = {}
    trip = ""
    try:
        board.arm()
        if trace:
            trace.writerow(
                [
                    "tick",
                    "steps",
                    "x_m",
                    "y_m",
                    "z_m",
                    "V",
                    "left_N",
                    "right_N",
                    *["goal_" + n for n in sim.controller.names],
                    *sim.controller.names,
                ]
            )
        result = trial(sim, gait, case.cycles, record if trace else None, body=board)
        metrics = asdict(result)
    except Trip as exc:
        trip = str(exc)
    finally:
        board.stop()
    off = not any(port.bus.enabled)
    if case.fault:
        passed = injected and trip == FAULTS[case.fault] and port.tick == when and off
    else:
        passed = bool(
            not trip
            and off
            and result.settled
            and not result.fell
            and result.forward_m > 0.7 * case.speed * result.command_s
            and abs(result.lateral_m) < 0.15
            and abs(result.heading_deg) < 15
        )
    return dict(
        case=asdict(case),
        build=build,
        axis=axis if case.fault else None,
        injected_at=when if injected else None,
        frames=port.tick,
        trip=trip,
        off=off,
        peak_cycle_us=port.peak_us,
        passed=passed,
        **metrics,
    )


def summarize(rows):
    walks = [r for r in rows if not r["case"]["fault"]]
    faults = [r for r in rows if r["case"]["fault"]]
    return {
        "walks": len(walks),
        "by_threshold_mm": {
            str(height): {
                "walks": len(group),
                "passed": sum(r["passed"] for r in group),
                "falls": sum(r.get("fell", False) for r in group),
            }
            for height in (0, 1, 3)
            if (group := [r for r in walks if r["build"]["course"]["bar_mm"] == height])
        },
        "passed": sum(r["passed"] for r in walks),
        "falls": sum(r.get("fell", False) for r in walks),
        "unexpected_trips": dict(Counter(r["trip"] for r in walks if r["trip"])),
        "fault_trials": len(faults),
        "injected": sum(r["injected_at"] is not None for r in faults),
        "detected": sum(r["passed"] for r in faults),
        "still_enabled": sum(not r["off"] for r in rows),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("build/transfer"))
    parser.add_argument("--seed", type=int, default=19000)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--delay", type=int, choices=(16, 20, 24), default=20)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--pairs", type=int)
    mode.add_argument("--replay", choices=("walk", *FAULTS))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.pairs is not None:
        if args.pairs < 1 or args.workers < 1:
            parser.error("Use positive pair and worker counts")
        with ProcessPoolExecutor(args.workers) as pool:
            rows = list(pool.map(run, cases(args.seed, args.pairs)))
        summary = summarize(rows)
        (args.output / "trials.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
        (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps(summary, indent=2))
        if summary["detected"] != args.pairs or summary["still_enabled"]:
            raise SystemExit("Review fault report")
    else:
        case = (
            Case(args.seed, "" if args.replay == "walk" else args.replay, args.delay)
            if args.replay
            else Case(args.seed, delay=args.delay, randomize=False, cycles=20)
        )
        with (args.output / "trace.csv").open("w") as stream:
            row = run(case, csv.writer(stream))
        (args.output / "run.json").write_text(json.dumps(row, indent=2) + "\n")
        print(json.dumps(row, indent=2))
        if not row["passed"]:
            raise SystemExit("Review run.json")


if __name__ == "__main__":
    main()
