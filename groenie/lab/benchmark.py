"""A/B test v01 walking profiles over identical 20-cycle tracks at three bus delays."""

import json

import numpy as np

from .. import ROOT
from ..model import PROFILE
from ..sim import bench_sim
from ..walking import PERIOD, Gait, trial
from .patrol import office_gait


def measure(name, gait, delay):
    sim = bench_sim(delay_ms=delay)
    sim.watch_contacts = True
    peaks = []

    def observe(tick, sim, feet, steps):
        if 0 <= tick < 20 * PERIOD:
            if tick % (PERIOD // 2) == 0:
                peaks.append(0.0)
            peaks[-1] = max(peaks[-1], *(1000 * f.clearance for f in feet))

    run = trial(sim, gait, 20, observe)
    return {
        "profile": name,
        "delay_ms": delay,
        "lift_mm": round(float(np.median(peaks)), 2),
        "drift_mm": round(1000 * run.lateral_m, 1),
        "forward_m": round(run.forward_m, 4),
        "tilt_deg": round(run.max_tilt_deg, 2),
        "heading_deg": round(run.heading_deg, 2),
        "load_N": round(float(sim.peak_load), 2),
        "steps": run.steps,
        "settled": run.settled,
        "flight_pct": round(run.flight_fraction * 100, 2),
    }


def main():
    gait = Gait.load(PROFILE)
    results = []
    for delay in (16, 20, 24):
        for name, profile in [("Baseline", gait), ("Office", office_gait(gait))]:
            record = measure(name, profile, delay)
            print(record, flush=True)
            results.append(record)
            if not (record["settled"] and record["steps"] >= 38 and record["forward_m"] > 0.95):
                raise RuntimeError(f"Walking regression: {record}")
    path = ROOT / "build/office/benchmark.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    partial = path.with_suffix(".partial")
    partial.write_text(json.dumps(results, indent=2) + "\n")
    partial.replace(path)


if __name__ == "__main__":
    main()
