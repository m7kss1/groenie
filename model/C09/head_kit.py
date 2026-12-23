"""Bundle the unpowered C09 head fit check using the existing 220 mm print plates."""

import io
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

HERE = Path(__file__).resolve().parent
NS = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
STAGES = [
    ("A-Fit", "00-Fit", {"90_InsertGauge", "91_HornGauge"}),
    ("B-Jaw", "03-Graphite", {"09_Carrier", "10_JawArm", "11_Shutter"}),
    ("C-Hood", "01-Jade", {"01_Hood", "08_Sprout", "15_Ear_L", "15_Ear_R"}),
    ("D-Rim", "02-Jade", {"02_Rim"}),
    ("E-Mask", "03-Graphite", {"03_Mask", "14_Patch"}),
    ("F-Lime", "04-Lime", {"04_Eye", "16_Inset_L", "16_Inset_R", "17_Leaf"}),
]


def plate(name, source, keep):
    """Filter the build and resources together. Preserve coordinates and orientation."""
    ET.register_namespace("", NS[1:-1])
    with ZipFile(HERE / f"{source}.3mf") as archive:
        files = {path: archive.read(path) for path in archive.namelist()}
    key = "3D/3dmodel.model"
    model = ET.fromstring(files[key])
    model.find(NS + "metadata").text = f"Groenie C09 / {name}"
    resources = model.find(NS + "resources")
    build = model.find(NS + "build")
    names = {obj.get("id"): obj.get("name") for obj in resources}
    resources[:] = [obj for obj in resources if obj.get("name") in keep]
    build[:] = [item for item in build if names[item.get("objectid")] in keep]
    actual = [names[item.get("objectid")] for item in build]
    if sorted(actual) != sorted(keep):
        raise ValueError(f"{name} has unexpected parts: {actual}")
    files[key] = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    data = io.BytesIO()
    with ZipFile(data, "w", ZIP_DEFLATED) as result:
        for path, contents in files.items():
            result.writestr(path, contents)
    return data.getvalue()


def bundle(destination):
    destination.parent.mkdir(exist_ok=True, parents=True)
    with ZipFile(destination, "w", ZIP_DEFLATED) as archive:
        for filename in ["Head-NL.pdf", "Vinyl.svg"]:
            archive.write(HERE / filename, filename)
        for stage, source, parts in STAGES:
            archive.writestr(f"{stage}.3mf", plate(stage, source, parts))


if __name__ == "__main__":
    bundle(HERE.parents[1] / "build/Groenie-C09-Head-NL.zip")
