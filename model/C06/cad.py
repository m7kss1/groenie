"""Generate C06's two new parts and complete fit-check assembly. Millimetres."""

import json
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
BUILD = HERE.parents[1] / "build/c06"
BUILD.mkdir(parents=True, exist_ok=True)
XY = cq.Workplane("XY")

# Outer face down. The tapered lower edge gives the cat muzzle more space.
outline = [(-3, 28), (46, 28), (46, -6), (31, -14), (15, -9), (-3, 3)]
shield = XY.polyline(outline).close().extrude(12.5).edges("|Z").fillet(6)
shield = shield.faces(">Z").shell(-1.8).faces("<Z").edges().chamfer(0.65)
window = XY.box(20, 7.6, 6).edges("|Z").fillet(3.6).translate((9, 9, 1))
shield = shield.cut(window)

# Removable cheek disc. Only the 18 mm diameter pad rests on the flat of the hood.
# The shallow central relief and annulus receive separate vinyl graphics.
disc = XY.circle(16).extrude(4).edges("<Z").fillet(1.2)
disc = disc.union(XY.workplane(offset=4).circle(9).extrude(1.2))
disc = disc.cut(XY.circle(11.25).extrude(0.5))
disc = disc.cut(XY.circle(14.1).circle(12.8).extrude(0.55))

records = {}
for key, part in {"04_Patch": shield, "09_Temple_x2": disc}.items():
    assert part.val().isValid() and len(part.solids().vals()) == 1
    cq.exporters.export(part, str(HERE / f"{key}.stl"), tolerance=0.025, angularTolerance=0.07)
    v, f = part.val().tessellate(0.025, 0.07)
    records[key] = {"vertices": [point.toTuple() for point in v], "faces": f}
    print(key, round(part.val().Volume() / 1000, 3), "cm³")

base = cq.importers.importStep(str(HERE.parent / "GroeniePirate.step")).solids().vals()
assert len(base) == 10 and abs(base[3].BoundingBox().ymin + 67.5) < 1e-4
names = (
    "01_Hood",
    "02_EarFrame",
    "03_Face",
    "04_Patch",
    "05_Chest",
    "06_Sole_R",
    "07_Shoe_R",
    "06_Sole_L",
    "07_Shoe_L",
    "08_Sprout",
)
parts = {name: part for name, part in zip(names, base) if name != "04_Patch"}
parts["04_Patch"] = (
    shield.rotate((0, 0, 0), (1, 0, 0), -90).mirror("XY").translate((0, -67.5, 237)).val()
)
for sign, name in ((-1, "R"), (1, "L")):
    placed = disc.rotate((0, 0, 0), (0, 1, 0), -90 * sign)
    parts[f"09_Temple_{name}"] = placed.translate((75.2 * sign, -3, 236)).val()

assembly = cq.Assembly(name="Groenie_Pirate_C06")
layout = cq.importers.importStep(str(HERE.parent / "LayoutStudy.step")).solids().vals()
assert len(layout) == 31
checked = list(layout[10:])
for name, solid in parts.items():
    if name.startswith(("04_", "09_")):
        for other in checked:
            assert solid.intersect(other).Volume() < 0.001, name
    assembly.add(solid, name=name)
    checked.append(solid)
assembly.export(str(HERE / "GroenieC06.step"))
(BUILD / "parts.json").write_text(json.dumps(records))
