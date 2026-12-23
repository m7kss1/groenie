"""Seeded cross-entropy search over smooth gait parameters, using C09 physics."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, astuple
from functools import partial
from pathlib import Path

import numpy as np

from .c10 import bench_sim
from .sim import Simulation
from .walking import Gait, trial

# Parameter order follows the Gait dataclass. Limits keep the two-link IK reachable.

BOUNDS = np.array(
    [
        [6, 14],
        [3, 9],
        [-0.09, 0.09],
        [-0.12, 0.12],
        [-0.8, 0.8],
        [-0.05, 0.05],
        [0, 4],
        [-4, 4],
        [-0.09, 0.09],
    ]
)
SCALE = np.array([2, 1.5, 0.04, 0.055, 0.31, 0.024, 1.3, 1.7, 0.04])


def score(t, cycles):
    if t.fell or not t.settled:
        return -1000
    # Prefer alternating footfalls to sliding, then straight progress with low impact.
    return (
        min(125, 1000 * t.progress_per_second)
        + 5 * min(2 * cycles, t.steps)
        - 600 * abs(t.lateral_m)
        - 2 * abs(t.heading_deg)
        - 2 * t.max_tilt_deg
        - 200 * t.flight_fraction
        - 0.7 * max(0, t.peak_load_n - 20)
        - 10 * max(0, t.max_rate - 5)
    )


def evaluate(row, c10):
    gait = Gait(*row)
    cycles = 8 if c10 else 4
    sim = bench_sim() if c10 else Simulation(visual=False, calibration=False)
    result = trial(sim, gait, cycles)
    return score(result, cycles), result, row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--generations", type=int, default=24)
    parser.add_argument("--population", type=int, default=48)
    parser.add_argument("--c10", action="store_true")
    args = parser.parse_args()
    if min(args.workers, args.generations) < 1 or args.population < 4:
        parser.error("Use at least one worker, one generation and four candidates")
    rng = np.random.default_rng(args.seed)
    mean = np.array(astuple(Gait.load() if args.c10 else Gait()))
    std = SCALE * (0.55 if args.c10 else 1.0)
    elite = []
    dest = Path("build/walk")
    dest.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.workers) as pool:
        for i in range(args.generations):
            rows = np.clip(rng.normal(mean, std, (args.population, len(mean))), *BOUNDS.T)
            results = list(pool.map(partial(evaluate, c10=args.c10), rows))
            elite = sorted(results + elite[:2], key=lambda item: -item[0])[
                : max(2, args.population // 6)
            ]
            samples = np.array([row for _, _, row in elite])
            mean = samples.mean(axis=0)
            std = 0.3 * std + 0.7 * np.maximum(samples.std(axis=0), 0.10 * SCALE)
            best, t, _ = elite[0]
            print(
                f"{i + 1:3}  score {best:6.1f}  {t.progress_per_second * 1000:5.1f} mm/s  {t.steps} steps  {t.peak_load_n:.1f} N  {t.heading_deg:.2f} deg",
                flush=True,
            )
    if best <= -1000:
        raise SystemExit("No viable gait found")
    if args.c10:
        # Select among the finalists on full 20-cycle starts and stops.
        def validation(row):
            return score(trial(bench_sim(), Gait(*row), 20), 20)

        winner = max(samples, key=validation)
        path = dest / "candidate-c10.json"
    else:
        winner = samples[0]
        path = dest / "candidate.json"
    path.write_text(json.dumps(asdict(Gait(*winner)), indent=2) + "\n")
    print(f"Saved {path}")


if __name__ == "__main__":
    main()
