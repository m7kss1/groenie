"""Place C09 parts by filament on 220 × 220 mm beds. No printer commands."""

import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
NS = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
ET.register_namespace("", NS[1:-1])

plates = {
    "00-Fit": [("90_InsertGauge", [(90, 110)]), ("91_HornGauge", [(137, 110)])],
    "01-Jade": [
        ("01_Hood", [(110, 56)]),
        ("15_Ear_L", [(95, 213)]),
        ("15_Ear_R", [(127, 213)]),
        ("08_Sprout", [(115, 147)]),
    ],
    "02-Jade": [("02_Rim", [(110, 55)]), ("07_Shoe_x2", [(77, 165), (143, 165)])],
    "03-Graphite": [
        ("03_Mask", [(110, 60)]),
        ("14_Patch", [(52, 135)]),
        ("09_Carrier", [(155, 129)]),
        ("10_JawArm", [(165, 178)]),
        ("11_Shutter", [(34, 196)]),
        ("12_RGBCap", [(103, 202)]),
        ("13_ToFCap", [(166, 202)]),
    ],
    "04-Lime": [
        ("04_Eye", [(110, 108)]),
        ("17_Leaf", [(158, 99)]),
        ("16_Inset_L", [(90, 54)]),
        ("16_Inset_R", [(17, 112)]),
    ],
    "05-TPU": [("06_Sole_x2", [(72, 110), (145, 110)])],
    "06-Jade": [("05_Chest", [(110, 110)])],
}

for plate, layout in plates.items():
    with ZipFile(HERE.parent / "Plate-B.3mf") as source:
        files = {name: source.read(name) for name in source.namelist()}
    model = ET.fromstring(files["3D/3dmodel.model"])
    model.find(NS + "metadata").text = f"Groenie C09 / {plate}"
    resources = model.find(NS + "resources")
    build = model.find(NS + "build")
    resources.clear()
    build.clear()
    bounds = []
    for name, positions in layout:
        key = str(len(resources) + 1)
        directory = HERE / "STL"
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
                assert np.any(low >= other_high + 4) or np.any(other_low >= high + 4), (
                    name,
                    low,
                    high,
                    other_low,
                    other_high,
                )
            bounds.append((low, high))
            ET.SubElement(
                build, NS + "item", objectid=key, transform=f"1 0 0 0 1 0 0 0 1 {x} {y} 0"
            )
    files["3D/3dmodel.model"] = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    with ZipFile(HERE / (plate + ".3mf"), "w", ZIP_DEFLATED) as out:
        for name, blob in files.items():
            out.writestr(name, blob)
