"""Place C08 parts by filament on 220 × 220 mm beds. No printer commands."""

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
    "01-Jade": [("01_Hood", [(110, 52)]), ("05_Chest", [(110, 158)])],
    "02-Jade": [("02_Ears", [(110, 57)]), ("07_Shoe_x2", [(77, 169), (143, 169)])],
    "03-Graphite": [
        ("03_Mask", [(110, 49)]),
        ("09_Carrier", [(48, 115)]),
        ("10_JawArm", [(157, 124)]),
        ("11_Shutter", [(41, 157)]),
        ("12_RGBCap", [(112, 164)]),
        ("13_ToFCap", [(168, 164)]),
    ],
    "04-Lime": [("04_Eye_x2", [(66, 110), (113, 110)]), ("08_Sprout", [(168, 99)])],
    "05-TPU": [("06_Sole_x2", [(72, 110), (145, 110)])],
}

for plate, layout in plates.items():
    with ZipFile(HERE.parent / "Plate-B.3mf") as source:
        files = {name: source.read(name) for name in source.namelist()}
    model = ET.fromstring(files["3D/3dmodel.model"])
    model.find(NS + "metadata").text = f"Groenie C08 / {plate}"
    resources = model.find(NS + "resources")
    build = model.find(NS + "build")
    resources.clear()
    build.clear()
    bounds = []
    for name, positions in layout:
        key = str(int(name[:2]))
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
                assert np.any(low >= other_high + 4) or np.any(other_low >= high + 4)
            bounds.append((low, high))
            ET.SubElement(
                build, NS + "item", objectid=key, transform=f"1 0 0 0 1 0 0 0 1 {x} {y} 0"
            )
    files["3D/3dmodel.model"] = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    with ZipFile(HERE / (plate + ".3mf"), "w", ZIP_DEFLATED) as out:
        for name, blob in files.items():
            out.writestr(name, blob)
