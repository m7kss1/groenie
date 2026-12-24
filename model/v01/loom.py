"""Generate a measurement sheet. Straight chords are references, never cut lengths."""

import csv

import numpy as np

from groenie import ROOT
from groenie.model import OUT

from .frame import AXES


def measure(poses, links):
    with (ROOT / "hardware/axes.csv").open() as stream:
        axes = list(csv.DictReader(stream))
    with (OUT / "loom.csv").open("w", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(
            [
                "ID",
                "branch",
                "axis",
                "case_part",
                "home_chord_mm",
                "min_chord_mm",
                "max_chord_mm",
                "max_pose",
                "measured_route_mm",
                "service_loop_mm",
                "termination_allowance_mm",
                "approved_cut_mm",
            ]
        )
        for axis in axes:
            i = int(axis["envelope"])
            branch = ["left", "right", "head"][(int(axis["ID"]) - 1) // 5]
            t, r = AXES[i]
            center = np.r_[t + r @ [0, 0, -7.5], 1]
            chords = []
            for _, matrices in poses:
                # Rear opening of 29 in HOME. Actual plugs have yet to be located.
                exit_point = matrices["trunk"] @ [0, 52, 141, 1]
                chords.append(np.linalg.norm((matrices[links[i]] @ center - exit_point)[:3]))
            out.writerow(
                [
                    axis["ID"],
                    branch,
                    axis["firmware_axis"],
                    axis["case_attaches_to"],
                    *(round(d, 1) for d in [chords[0], min(chords), max(chords)]),
                    poses[int(np.argmax(np.round(chords, 1)))][0],
                    "",
                    "",
                    "",
                    "",
                ]
            )
