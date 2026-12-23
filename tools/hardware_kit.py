"""Bundle only C10 release inputs. Never include local port settings or test captures."""

import csv
import json
from pathlib import Path
from xml.etree import ElementTree
from zipfile import ZIP_DEFLATED, ZipFile

from groenie import ROOT

OUT = ROOT / "build/C10"


def bundle():
    dest = OUT.parent / "Groenie-C10.zip"
    with (OUT / "parts.csv").open() as stream:
        parts = list(csv.DictReader(stream))
    assert sum(int(row["quantity"]) for row in parts) == 35
    files = [Path("STL") / (row["part"] + ".stl") for row in parts]
    files += [Path("STL/90_InsertGauge.stl"), Path("STL/91_HornGauge.stl")]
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
                "groenie.xml",
                "groenie-visual.xml",
                "Groenie-C10.glb",
                "Vinyl.svg",
                "walk/report.json",
                "walk/trace.csv",
            ],
        )
    )
    sources = [
        "hardware/*.md",
        "hardware/*.csv",
        "hardware/wiring.svg",
        "hardware/build.sh",
        "firmware/bench/*ino",
        "firmware/face/*ino",
        "tools/rig.py",
        "model/C10/*.py",
        "model/C10/*.md",
        "model/C10/walk.json",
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
            """# Groenie C10

Start with the [assembly sequence](model/C10/README.md), [fixture wiring](hardware/README.md) and [test record](hardware/acceptance.csv). This is an unpowered fit set and one-axis bench experiment. Walking is simulation only.

Open Groenie-C10.glb for the assembly, parts.csv for print quantities and STL for millimeter-scale parts. Keep the rig folder next to groenie-visual.xml. The firmware source is included without preflashed settings. Build from the [full feature branch](https://github.com/m7kss1/groenie/tree/feature/walking).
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
        assert len(kit.namelist()) == len(set(kit.namelist()))
        assert kit.testzip() is None
        print(f"Verified {len(kit.namelist())} entries in {dest}")


if __name__ == "__main__":
    bundle()
