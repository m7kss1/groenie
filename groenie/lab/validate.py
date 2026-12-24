"""Compare level walks, development fixtures and independent perturbations."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .learn import Course, Episode
from .locomotion import Locomotion
from .stride import weights


def courses():
    for delay in (16, 20, 24):
        yield "level", Course(delay=delay)
    for i in range(10):
        for h in (3, 5):
            yield f"{h}mm", Course(bar_mm=h, distance=0.40 + 0.005 * i)
    rng = np.random.default_rng(20261223)
    for h in (3, 5):
        for _ in range(12):
            yield (
                f"random-{h}mm",
                Course(
                    bar_mm=h,
                    distance=rng.uniform(0.31, 0.53),
                    delay=int(rng.choice((16, 20, 24))),
                    mass=rng.uniform(0.96, 1.04),
                    friction=rng.uniform(0.75, 1.0),
                    volts=rng.uniform(4.85, 5.15),
                ),
            )
    for k in range(0, 48, 4):
        yield "push", Course(push=288 + k)
    for mu in (0.25, 0.4, 0.6, 0.75, 1, 1.15):
        yield "friction", Course(friction=mu)
    for v in (4.5, 4.75, 5.25, 5.5):
        yield "voltage", Course(volts=v)
    for delta in (-30, -15, 15, 30, 50):
        yield "head", Course(mass=1 + delta / 283.2897155)
    for delay in (16, 20, 24):
        yield "soft", Course(delay=delay, carpet=True)


def evaluate(task):
    name, course, version = task
    sim = Episode(
        course,
        weights() if version == "v03" else None,
        baseline=version == "v01",
        neural=version in ("v06", "v07"),
    )
    if version == "v07":
        sim.motor = Locomotion(sim.sim)
    result = sim.run(20)
    return dict(
        test=name,
        version=version,
        physics=asdict(course),
        **result,
        passed=bool(
            result["settled"]
            and not result["fell"]
            and result["forward_m"] > 0.80
            and abs(result["lateral_m"]) < 0.15
            and abs(result["heading_deg"]) < 15
        ),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--output", type=Path, default=Path("build/office/validation.json"))
    parser.add_argument(
        "--neural",
        action="store_true",
        help="Evaluate v06 with the downloaded Isaac Lab checkpoints",
    )
    parser.add_argument("--rover", action="store_true")
    args = parser.parse_args()
    versions = ("v07",) if args.rover else ("v06",) if args.neural else ("v01", "v02", "v03")
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(evaluate, [(n, c, v) for n, c in courses() for v in versions]))
    for version in versions:
        for test in dict.fromkeys(r["test"] for r in rows):
            runs = [r for r in rows if r["test"] == test and r["version"] == version]
            print(
                version,
                test,
                sum(r["passed"] for r in runs),
                "/",
                len(runs),
                "mean reward",
                round(np.mean([r["reward"] for r in runs]), 2),
            )
    args.output.parent.mkdir(exist_ok=True, parents=True)
    partial = args.output.with_suffix(".partial")
    partial.write_text(json.dumps(rows, indent=2) + "\n")
    partial.replace(args.output)
    if (args.neural or args.rover) and any(not r["passed"] for r in rows if r["test"] == "level"):
        raise SystemExit("Neural gait failed a level course")


if __name__ == "__main__":
    main()
