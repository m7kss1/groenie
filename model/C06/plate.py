"""Repack plate B on a 220 mm square bed, keeping plate A from C05."""

import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
NS = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
ET.register_namespace("", NS[1:-1])
layout = [
    ("03_Face", [(64, 44)]),
    ("04_Patch", [(161, 185)]),
    ("05_Chest", [(55, 150)]),
    ("06_Sole_x2", [(182, 44), (182, 125)]),
    ("09_Temple_x2", [(129, 112), (129, 152)]),
]
with ZipFile(HERE.parent / "Plate-B.3mf") as source:
    files = {name: source.read(name) for name in source.namelist()}
model = ET.fromstring(files["3D/3dmodel.model"])
model.find(NS + "metadata").text = "Groenie Pirate C06 / B"
resources = model.find(NS + "resources")
build = model.find(NS + "build")
resources.clear()
build.clear()
bounds = []
for name, positions in layout:
    key = str(int(name[:2]))
    directory = HERE if key in ("4", "9") else HERE.parent / "STL"
    mesh = trimesh.load_mesh(directory / (name + ".stl"))
    assert mesh.is_volume
    obj = ET.SubElement(resources, NS + "object", id=key, type="model", name=name)
    data = ET.SubElement(obj, NS + "mesh")
    vertices = ET.SubElement(data, NS + "vertices")
    triangles = ET.SubElement(data, NS + "triangles")
    for x, y, z in mesh.vertices:
        ET.SubElement(vertices, NS + "vertex", x=str(x), y=str(y), z=str(z))
    for a, b, c in mesh.faces:
        ET.SubElement(triangles, NS + "triangle", v1=str(a), v2=str(b), v3=str(c))
    for x, y in positions:
        low, high = mesh.bounds + [x, y, 0]
        assert min(low[:2]) >= 5 and max(high[:2]) <= 215 and abs(low[2]) < 1e-5
        for other_low, other_high in bounds:
            assert np.any(low >= other_high + 4) or np.any(other_low >= high + 4)
        bounds.append((low, high))
        ET.SubElement(build, NS + "item", objectid=key, transform=f"1 0 0 0 1 0 0 0 1 {x} {y} 0")
files["3D/3dmodel.model"] = ET.tostring(model, encoding="utf-8", xml_declaration=True)
with ZipFile(HERE / "Plate-B.3mf", "w", ZIP_DEFLATED) as out:
    for name, blob in files.items():
        out.writestr(name, blob)
