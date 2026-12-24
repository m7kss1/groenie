"""Estimate the tethered v01 mass and inertia from HOME solids and hardware allowances."""

import csv
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from groenie.model import PHYSICS
from groenie.sim import Simulation

from .build import OUT, finish, markings, mesh
from .check import contents, devices

# Nominal board assembly budgets in grams. Include lens mass in the camera stack.
GRAMS = {"ring": 5, "camera stack": 8, "lens": 1, "depth": 1.4, "depth package": 0.2, "OpenRB": 17}


def vector(values):
    return " ".join(f"{v:.10g}" for v in values)


def publish_xml(root, path):
    """Allow running simulation workers to reopen the model during a rebuild."""
    with TemporaryDirectory(dir=path.parent) as temp:
        staged = Path(temp) / path.name
        root.write(staged)
        staged.replace(path)


def build():
    OUT.mkdir(exist_ok=True, parents=True)
    ref = Simulation(visual=False)
    root = ET.parse(PHYSICS)
    root.getroot().set("model", "Groenie v01 tethered estimate")
    root.find(".//site[@name='tof']").set("pos", ".0231 -.0600595 .0240188")
    root.find(".//camera[@name='head_camera']").set("pos", "-.0229 -.0641595 .0160188")
    groups = defaultdict(list)
    printed = list(contents())
    visuals = []
    for i, (name, link, part) in enumerate(printed + list(devices())):
        m = mesh(part)
        m.apply_scale(0.001)
        grams = 18 if name.startswith("motor") else GRAMS.get(name, m.volume * 1e6)
        m.density = grams * 0.001 / m.volume
        groups[link].append(m)
        visuals.append((name, link, m, finish(name, i < len(printed))))
    with (OUT / "mass.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["link", "estimated_g", "allowance_g", "center_X_mm", "center_Y_mm", "center_Z_mm"]
        )
        for body in root.iter("body"):
            link = body.get("name")
            pieces = groups[link]
            # Distributed allowance for fasteners and harness, at the link COM.
            extra = {"head": 15, "trunk": 22, "jaw": 2}.get(link, 4)
            base_mass = sum(m.mass for m in pieces)
            mass = base_mass + extra * 0.001
            com = sum(m.mass * m.center_mass for m in pieces) / base_mass
            inertia = np.zeros((3, 3))
            for m in pieces:
                r = m.center_mass - com
                inertia += m.moment_inertia + m.mass * (np.eye(3) * (r @ r) - np.outer(r, r))
            inertia *= mass / base_mass
            origin = ref.data.body(link).xpos
            writer.writerow([link, round(mass * 1000, 2), extra, *(1000 * com).round(2)])
            old = body.find("inertial")
            if old is not None:
                body.remove(old)
            ET.SubElement(
                body,
                "inertial",
                mass=f"{mass:.10g}",
                pos=vector(com - origin),
                fullinertia=vector(inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]),
            )
    xml = OUT / "groenie.xml"
    publish_xml(root, xml)
    (OUT / "rig").mkdir(exist_ok=True)
    for i, (name, link, m, color) in enumerate(visuals + list(markings())):
        tag = (
            "visual_shell_" if name.startswith(("01_", "29_", "ClickHouse")) else "visual_"
        ) + str(i)
        m.apply_translation(-ref.data.body(link).xpos)
        path = "rig/" + tag + ".stl"
        m.export(OUT / path)
        ET.SubElement(root.find("asset"), "mesh", name=tag, file=path, inertia="shell")
        body = root.find(f".//body[@name='{link}']")
        geom = ET.SubElement(
            body,
            "geom",
            name=tag,
            type="mesh",
            mesh=tag,
            group="2",
            contype="0",
            conaffinity="0",
            mass="0",
        )
        if name.startswith("34"):
            geom.set("material", "signal")
            geom.set("rgba", "0.5 0.5 0.5 1")
        else:
            rgb = [int(color[j : j + 2], 16) / 255 for j in (1, 3, 5)]
            geom.set("rgba", vector(rgb + [1]))
    publish_xml(root, OUT / "groenie-visual.xml")
    s = Simulation(visual=False, physics=xml)
    print(
        f"v01 estimate {s.model.body_mass.sum():.3f} kg, HOME COM {s.data.subtree_com[1] * 1000} mm"
    )


if __name__ == "__main__":
    build()
