"""Lay out unpowered fitting parts on two 220 mm beds, without machine settings."""

import csv
from collections import Counter

import numpy as np
import trimesh as tm

from groenie import ROOT

OUT = ROOT / "build/C10"
FIT = {
    "90_InsertGauge": (70, 145),
    "91_HornGauge": (118, 145),
    "92_CasePlain": (138, 90),
    "93_CaseRecess": (172, 90),
    "94_LinkGauge": (151, 145),
    "95_AxisCradle": (71, 90),
}
SENSORS = ["96_ForceBed", "97_ForceButton"]
BLANK = "98_XL330Blank"
LEG = {
    "20_Pelvis": (54, 57),
    "21_Yaw_L": (120, 24),
    "22_Hip_L": (164, 29),
    "23_Thigh_L": (150, 86),
    "24_Shin_L": (46, 135),
    "25_Foot_L": (107, 145),
}
PLATES = ("01-Fit.3mf", "02-LeftLeg.3mf")


def plate(filename, items):
    scene = tm.Scene()
    bounds = []
    for i, (part, (x, y)) in enumerate(items):
        m = tm.load_mesh(OUT / "STL" / f"{part}.stl")
        m.units = "mm"
        m.apply_translation([x, y, 0] - np.r_[m.bounds.mean(axis=0)[:2], m.bounds[0, 2]])
        lo, hi = m.bounds[:, :2]
        if not m.is_volume or min(lo) < 5 or max(hi) > 215 or m.extents[2] > 220:
            raise ValueError(f"{part} does not fit on the bed")
        for a, b in bounds:
            if (hi + 5 > a).all() and (b + 5 > lo).all():
                raise ValueError(f"Less than 5 mm clearance at {part}")
        bounds.append((lo, hi))
        scene.add_geometry(m, geom_name=f"{part}_{i}", node_name=f"{part}_{i}")
    path = OUT / filename
    scene.export(path)
    check = tm.load_scene(path)
    assert len(check.graph.nodes_geometry) == len(items)
    assert np.allclose(check.bounds, scene.bounds) and check.units == "millimeter"
    assert all(m.is_volume for m in check.geometry.values())


def build():
    leg = list(LEG.items()) + [(BLANK, (x, 192)) for x in (65, 95, 125, 155)]
    plate(PLATES[0], list(FIT.items()))
    plate(PLATES[1], leg)
    with (OUT / "parts.csv").open() as stream:
        counts = Counter({r["part"]: int(r["quantity"]) for r in csv.DictReader(stream)})
    assert set(LEG) <= counts.keys()
    tools = Counter([*FIT, *SENSORS] + [BLANK] * 4)
    with (OUT / "print-plan.csv").open("w", newline="") as stream:
        rows = csv.writer(stream)
        rows.writerow(
            ["batch", "part", "quantity", "material", "installed", "printed", "measured_g"]
        )
        plan = []
        for part, qty in (tools + counts).items():
            batch = (
                "01 Fit"
                if part in FIT
                else "02 Left leg"
                if part in LEG or part == BLANK
                else "03 Sensor test"
                if part in SENSORS
                else "04 Body"
            )
            material = {"06": "TPU 95A", "34": "Translucent PETG"}.get(part[:2], "PETG")
            plan.append([batch, part, qty, material, counts[part], "", ""])
        rows.writerows(sorted(plan))


if __name__ == "__main__":
    build()
