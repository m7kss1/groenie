"""Write the measurements from this CI run to the GitHub job summary."""

import csv
from collections import defaultdict
from pathlib import Path


def main():
    rows = defaultdict(list)
    with Path("build/motion.csv").open() as stream:
        for record in csv.DictReader(stream):
            rows[record["mode"]].append(record)
    print("## Groenie C09 · 10 seconds per run")
    print("| Drive | Samples | Minimum foot load | Peak torque | Minimum bus voltage |")
    print("| --- | ---: | ---: | ---: | ---: |")
    for key, name in [
        ("legacy_pd", "Position PD"),
        ("quiet", "XL330 · still"),
        ("live", "XL330 · idle motion"),
    ]:
        samples = rows[key]
        load = min(float(s[k]) for s in samples for k in ("left_N", "right_N"))
        peak = max(float(s["peak_abs_torque_Nm"]) for s in samples)
        bus = min(float(s["bus_V"]) for s in samples)
        voltage = "—" if key == "legacy_pd" else f"{bus:.2f} V"
        print(f"| {name} | {len(samples)} | {load:.2f} N | {peak:.3f} N·m | {voltage} |")
    print("\nSimulated measurements. Download **groenie-simulation** for the CSV and camera views.")


if __name__ == "__main__":
    main()
