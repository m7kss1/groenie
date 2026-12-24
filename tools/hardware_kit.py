"""Bundle only v01 release inputs. Never include local port settings or test captures."""

import csv
import json
from pathlib import Path
from xml.etree import ElementTree
from zipfile import ZIP_DEFLATED, ZipFile

from groenie import ROOT
from groenie.model import OUT
from model.v01.plates import BLANK, FIT, LEG, PLATES, SENSORS


def bundle():
    dest = OUT.parent / "Groenie-v01.zip"
    with (OUT / "parts.csv").open() as stream:
        parts = list(csv.DictReader(stream))
    assert sum(int(row["quantity"]) for row in parts) == 35
    files = [Path("STL") / (row["part"] + ".stl") for row in parts]
    files += [Path("STL") / f"{name}.stl" for name in [*FIT, *SENSORS, BLANK]]
    files += list(map(Path, [*PLATES, "loom.csv", "fasteners.csv", "print-plan.csv"]))
    for node in ElementTree.parse(OUT / "groenie-visual.xml").iter("mesh"):
        path = Path(node.get("file"))
        assert path.parent == Path("rig")
        files.append(path)
    report = json.loads((OUT / "walk/report.json").read_text())["trial"]
    assert report["settled"] and not report["fell"] and report["steps"] >= 35
    assert report["forward_m"] > 0.8 and abs(report["lateral_m"]) < 0.15
    files.extend(
        map(
            Path,
            [
                "parts.csv",
                "mass.csv",
                "Groenie-build.xlsx",
                "Left-leg.glb",
                "groenie.xml",
                "groenie-visual.xml",
                "Groenie-v01.glb",
                "Vinyl.svg",
                "walk/report.json",
                "walk/trace.csv",
                "walk/loads.csv",
            ],
        )
    )
    sources = [
        "hardware/*.md",
        "hardware/*.csv",
        "hardware/*.svg",
        "hardware/groenie-shadow.service",
        "hardware/build.sh",
        "firmware/bench/*ino",
        "firmware/face/*ino",
        "firmware/sensors/*ino",
        "firmware/sensors/inputs.h",
        "firmware/body/*",
        "tools/fixture.py",
        "tools/shadow.py",
        "groenie/fixture.py",
        "groenie/body.py",
        "tools/rig.py",
        "model/v01/*.py",
        "model/v01/*.md",
        "model/v01/walk.json",
        "docs/walking.md",
        "groenie/walking.py",
        "groenie/fit_walk.py",
        "groenie/navigation.py",
        "tools/walk.py",
        "LICENSE",
    ]
    with ZipFile(dest, "w", ZIP_DEFLATED) as kit:
        kit.writestr(
            "README.md",
            """# Groenie v01

Print 01-Fit.3mf first. Read the [first build guide](hardware/first-build.md) before printing 02-LeftLeg.3mf. Use the [assembly sequence](model/v01/README.md), [fixture wiring](hardware/README.md) and [test record](hardware/acceptance.csv). This is an unpowered fit set and one-axis bench experiment. Walking is simulation only.

Open Groenie-v01.glb for the assembly, parts.csv for print quantities and STL for millimeter-scale parts. Keep the rig folder next to groenie-visual.xml. The firmware source is included without preflashed settings. Build from the [main branch](https://github.com/m7kss1/groenie/tree/main).
""",
        )
        for path in files:
            kit.write(OUT / path, path)
        for pattern in sources:
            matched = sorted(ROOT.glob(pattern))
            if not matched:
                raise FileNotFoundError(pattern)
            for path in matched:
                kit.write(path, path.relative_to(ROOT))
    with ZipFile(dest) as kit:
        trial = OUT.parent / "Groenie-first-build.zip"
        with ZipFile(trial, "w", ZIP_DEFLATED) as small:
            small.writestr(
                "README.md",
                """# Groenie / First print

Open [first-build.md](hardware/first-build.md). Start with 01-Fit.3mf only.
02-LeftLeg.3mf is a later mock-up. STL files are alternatives to the plates.
The full assembly and electronics instructions are in the [repository](https://github.com/m7kss1/groenie/tree/main/hardware).
""",
            )
            for name in [
                *PLATES,
                "hardware/first-build.md",
                "Groenie-build.xlsx",
                "Left-leg.glb",
                "hardware/BOM.csv",
                "hardware/axes.csv",
                "hardware/acceptance.csv",
                "fasteners.csv",
                "hardware/fit.svg",
                "loom.csv",
                "LICENSE",
                *(f"STL/{part}.stl" for part in [*FIT, *LEG, BLANK, *SENSORS]),
            ]:
                small.writestr(name, kit.read(name))
        with ZipFile(trial) as small:
            assert small.testzip() is None
        print(f"Verified small print set in {trial}")
        assert len(kit.namelist()) == len(set(kit.namelist()))
        assert kit.testzip() is None
        print(f"Verified {len(kit.namelist())} entries in {dest}")


if __name__ == "__main__":
    bundle()
