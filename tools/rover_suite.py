"""Reproducible, sensor-driven CPU runs across independent office layouts."""

import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import median

import numpy as np

from groenie.lab.trial import Trial
from tools.endurance import Camera


def run(settings):
    seed, delay, seconds, home_at, quick = settings
    t = Trial("rover", {}, live=True, delay=delay, seed=seed)
    try:
        if quick:
            t.eye.close()
            t.eye = Camera(t.sim)
            t.explorer.camera_interval = 30
        outbound = 0
        while t.tick < 100 * seconds and not t.result:
            if home_at and t.tick == home_at * 100:
                outbound = t.survey.farthest
                t.explorer.go_home()
            t.step(None)
        info = t.state()
        home_error = float(np.linalg.norm(t.sim.data.qpos[:2] - t.start))
        # A fall near the time limit may still be in the get-up sequence.
        fell = t.recovery is not None or t.peak >= 45
        outcome = t.result or ("Fall" if fell else "Complete")
        if home_at and outcome == "Complete":
            parked = t.phase == "Home" and home_error <= 0.25 and t.quiet >= 15
            outcome = "Home" if parked and outbound >= 0.40 else "Missed home"
        return dict(
            seed=seed,
            delay_ms=delay,
            time_s=t.tick / 100,
            outcome=outcome,
            start=t.survey.origin.tolist(),
            **t.survey.state(),
            peak_deg=info["peak_deg"],
            contact=t.sim.environment_contact,
            fall=fell,
            home_error_m=round(home_error, 3) if home_at else None,
            outward_m=round(outbound, 3) if home_at else None,
            planner=info["planner"],
            camera_interval_ms=t.explorer.camera_interval * 10,
        )
    finally:
        t.close()


def summary(data):
    return {
        **{
            k: round(median(r[k] for r in data), 2)
            for k in ("path_m", "turn_pct", "surveyed_pct", "max_radius_m")
        },
        "runs": len(data),
        "contacts": sum(r["contact"] for r in data),
        "falls": sum(r["fall"] for r in data),
        "returned": sum(r["outcome"] == "Home" for r in data),
        "failed": sum(
            r["fall"] or r["contact"] or r["outcome"] not in ("Home", "Complete") for r in data
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--first", type=int, default=0)
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--home-at", type=int)
    parser.add_argument("--full-camera", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("build/office/layouts.jsonl"))
    args = parser.parse_args()
    if (
        args.count <= 0
        or args.first < 0
        or args.first + args.count > 1000000
        or args.seconds <= 0
        or args.workers <= 0
        or (args.home_at is not None and not 0 < args.home_at < args.seconds)
    ):
        parser.error("Use positive durations and a valid range of seeds")
    os.environ.update(GROENIE_PEOPLE="0", GROENIE_NVIDIA="0")
    args.output.parent.mkdir(exist_ok=True, parents=True)
    jobs = [
        (i, (16, 20, 24)[i % 3], args.seconds, args.home_at, not args.full_camera)
        for i in range(args.first, args.first + args.count)
    ]
    rows = []
    with ProcessPoolExecutor(args.workers) as pool, args.output.open("w") as out:
        for result in pool.map(run, jobs):
            line = json.dumps(result, allow_nan=False)
            print(line, file=out, flush=True)
            print(line, flush=True)
            rows.append(result)
    stats = summary(rows)
    print("Medians and counts", json.dumps(stats))
    if stats["failed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
