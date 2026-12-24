"""Check M2 seats on the actual solids. All lengths are in millimetres."""

import csv
from math import cos, pi, sin

import numpy as np

from groenie import ROOT
from groenie.model import OUT

from .frame import AXES, HORN_PADS, PADS, PLATE, along_x, local


def interfaces(i):
    # Side, shoulder, separation from motor, test screw length, shim, head height.
    if i in (0, 1, 2, 11):
        yield "case", -1, 1.3, 0, 8, 0, 1.5
    elif i == 10:
        yield "case", -1, 1.1, 0, 8, 0, 1.5
    elif i == 9:
        yield "case", 1, 3, 0.03, 8, 0, 1.5
    else:
        yield "case", 1, PLATE, 0, 8, 0, 1.5
    shoulder = 3 if i in (0, 1, 10) else PLATE
    yield "horn", -1, shoulder, 0.25 if i == 9 else 0, 6, 0.4, 1.3 if i in (0, 1) else 1.5


def check_seat(part, i, face, side, y, z, gap, shoulder):
    # Probe the bearing annulus and check that the fastener axis is open.
    t, r = AXES[i]
    normal = side * r[:, 0]
    center = t + r @ [side * face, y, z]
    if part.ray_cast(center - 0.1 * normal, center + 8 * normal):
        raise ValueError(f"Blocked hole at motor {i}, {y}, {z}")
    for k in range(12):
        angle = k * pi / 6
        origin = center + r @ [0, 1.6 * cos(angle), 1.6 * sin(angle)]
        hits = part.ray_cast(origin - 0.1 * normal, origin + 8 * normal)
        depths = [np.dot(hit.position - origin, normal) for hit in hits[:2]]
        if len(depths) != 2 or not np.allclose(depths, [gap, gap + shoulder], atol=0.01):
            raise ValueError(f"Uneven seat at motor {i}, {y}, {z}: {depths}")


def fasteners(parts):
    """Emit moving clearance solids for four candidate heads on each of 30 faces."""
    with (ROOT / "hardware/axes.csv").open() as stream:
        axes = list(csv.DictReader(stream))
    assert [int(a["ID"]) for a in axes] == list(range(1, 16))
    assert {int(a["envelope"]) for a in axes} == set(AXES)
    with (OUT / "fasteners.csv").open("w", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(
            [
                "ID",
                "part",
                "face",
                "qty",
                "shoulder_mm",
                "gap_mm",
                "trial_M2_length_mm",
                "under_head_shim_mm",
                "head_OD_mm",
                "head_height_mm",
                "projection_mm",
                "physical_check",
            ]
        )
        for axis in axes:
            i = int(axis["envelope"])
            for kind, side, shoulder, gap, length, shim, height in interfaces(i):
                ref = axis[kind + "_attaches_to"]
                ((name, link, part),) = [
                    p for p in parts if p[0].startswith(ref[:2] + "_") and p[0].endswith(ref[2:])
                ]
                horn = kind == "horn"
                face = 14.5 if horn else 11.5
                projection = length - shoulder - shim - gap
                if horn and not 0 < projection <= 3:
                    raise ValueError(f"Unsafe nominal horn projection on {name}")
                surface = "horn" if horn else ("case A" if side < 0 else "case B")
                out.writerow(
                    [
                        axis["ID"],
                        name,
                        surface,
                        4,
                        shoulder,
                        gap,
                        length,
                        shim,
                        4,
                        height,
                        round(projection, 2),
                        "UNTESTED",
                    ]
                )
                # Include 0.05 radial and 0.10 axial clearance around the candidate.
                # Start just outside the 0.01 mm seat tolerance on mating surfaces.
                h = height + shim + 0.1 - 0.01
                x = side * (face + gap + shoulder + 0.01 + h / 2)
                for k, (y, z) in enumerate(HORN_PADS if horn else PADS):
                    check_seat(part, i, face, side, y, z, gap, shoulder)
                    yield f"{kind}{axis['ID']}.{k}", link, local(i, along_x(2.05, h, x, y, z))
