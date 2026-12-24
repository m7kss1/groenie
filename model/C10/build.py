"""Export a complete unpowered fit set, CAD preview and cut list in millimetres."""

import csv
import shutil
from collections import Counter

import numpy as np
import trimesh as tm

from groenie import ROOT

from .bench import motor_blank, tools
from .check import contents, devices
from .frame import local, motor
from .plates import LEG

OUT = ROOT / "build/C10"
C09 = ROOT / "model/C09"


def mesh(part):
    m = part.simplify(0.001).to_mesh64()
    return tm.Trimesh(m.vert_properties[:, :3].copy(), m.tri_verts.copy(), process=False)


def print_pose(name, piece):
    # Local bed normal in the assembly frame. L-shaped pieces may need supports.
    axis = {
        "20": (0, 0, 1),
        "21": (0, 0, -1),
        "22": (0, 0, 1),
        "23": (-1, 0, 0),
        "24": (1, 0, 0),
        "25": (0, 0, 1),
        "26": (1, 0, 0),
        "27": (-1, 0, 0),
        "28": (0, 0, -1),
        "29": (0, 0, -1),
        "30": (0, 1, 0),
        "31": (0, 1, 0),
        "32": (0, 1, 0),
        "33": (0, -1, 0),
        "34": (0, 1, 0),
    }[name[:2]]
    if name[:2] in ("23", "24"):
        side = 1 if name.endswith("_L") else -1
        axis = np.array([0.996192 * side, 0, -0.087189]) * axis[0]
    piece.apply_transform(tm.geometry.align_vectors(axis, [0, 0, 1]))
    piece.apply_translation(-piece.bounds[0])
    return piece


def markings():
    """Reuse the original C09 vinyl geometry in the mechanical preview only."""
    from groenie.model import GLB, TO_WORLD

    scene = tm.load_scene(GLB, process=False)
    for name in scene.graph.nodes_geometry:
        if not name.startswith(
            ("Whisker", "Smile", "Crossed tools", "ClickHouse | bar", "Shutter tongue")
        ):
            continue
        matrix, key = scene.graph[name]
        obj = scene.geometry[key].copy().apply_transform(matrix)
        obj.vertices = obj.vertices @ TO_WORLD.T
        link = "head"
        color = "#dcfa27"
        if name.startswith("Crossed"):
            color = "#fff4c4"
        if name.startswith("ClickHouse"):
            link = "trunk"
            color = "#fff4c4"
        if name.startswith("Shutter"):
            link = "jaw"
            color = "#ff6640"
        yield name, link, obj, color


def finish(name, printed):
    if name in ("lens", "depth package", "camera stack"):
        return "#101520"
    if not printed:
        return "#526c63"
    if name.startswith(("01", "02", "07", "08", "15", "29")):
        return "#234236"
    if name.startswith(("06", "16", "17", "34")):
        return "#c1ee2b"
    if name.startswith(("30", "33", "14", "11")):
        return "#111514"
    return "#25302d"


def preview_mesh(part, color):
    m = mesh(part)
    m.visual.vertex_colors = np.tile(tm.visual.color.hex_to_rgba(color), (len(m.vertices), 1))
    m.apply_scale(0.001)
    m.apply_transform(tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
    return m


def leg_preview(parts):
    """Show the six printed links, a single knee actuator and four stationary blanks."""
    scene = tm.Scene()
    for name, _, part in parts:
        if name in LEG:
            scene.add_geometry(preview_mesh(part, "#206651"), geom_name=name, node_name=name)
    # Centre the output and rotate the printed +Z disc onto the motor's local -X.
    block = motor_blank().transform(np.array([[0, 0, -1, 11.5], [-1, 0, 0, 0], [0, 1, 0, -7.5]]))
    with (ROOT / "hardware/axes.csv").open() as stream:
        for axis in csv.DictReader(stream):
            if not axis["firmware_axis"].startswith("left_"):
                continue
            i = int(axis["envelope"])
            knee = axis["firmware_axis"] == "left_knee"
            part = motor(i) if knee else local(i, block)
            if not knee and (part - motor(i)).volume() > 0.001:
                raise ValueError(f"Printed blank exceeds motor envelope {i}")
            name = "ID" + axis["ID"] + ("_XL330_envelope" if knee else "_Blank")
            m = preview_mesh(part, "#b5dc2b" if knee else "#b9c6c6")
            scene.add_geometry(m, geom_name=name, node_name=name)
    assert len(scene.geometry) == len(LEG) + 5
    scene.export(OUT / "Left-leg.glb")


def build():
    dest = OUT / "STL"
    dest.mkdir(parents=True, exist_ok=True)
    parts = list(contents())
    leg_preview(parts)
    counts = Counter(name for name, _, _ in parts)
    scene = tm.Scene()
    for i, (name, link, part) in enumerate(parts + list(devices())):
        m = preview_mesh(part, finish(name, name in counts))
        scene.add_geometry(m, node_name=f"{link}/{i}_{name}", geom_name=f"{i}_{name}")
    for name, link, m, color in markings():
        m.apply_transform(tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
        m.visual = tm.visual.ColorVisuals(
            m, vertex_colors=np.tile(tm.visual.color.hex_to_rgba(color), (len(m.vertices), 1))
        )
        scene.add_geometry(m, node_name=link + "/" + name, geom_name=name)
    scene.export(OUT / "Groenie-v01.glb")
    with (OUT / "parts.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["part", "quantity", "X_mm", "Y_mm", "Z_mm", "solid_volume_cm3"])
        for name, _, part in parts:
            if name not in counts:
                continue
            path = dest / (name + ".stl")
            if (C09 / "STL" / path.name).exists():
                shutil.copyfile(C09 / "STL" / path.name, path)
            else:
                print_pose(name, mesh(part)).export(path)
            check = tm.load_mesh(path)
            if not check.is_volume:
                raise ValueError(f"Invalid exported solid {name}")
            writer.writerow(
                [name, counts.pop(name), *check.extents.round(2), round(check.volume / 1000, 3)]
            )
    for name in ["90_InsertGauge.stl", "91_HornGauge.stl"]:
        shutil.copyfile(C09 / "STL" / name, dest / name)
    for name, tool in tools():
        path = dest / (name + ".stl")
        mesh(tool).export(path)
        part = tm.load_mesh(path)
        if not part.is_volume or len(tool.decompose()) != 1 or abs(part.bounds[0, 2]) > 1e-5:
            raise ValueError(f"Bad bench tool {name}")
    shutil.copyfile(C09 / "Vinyl.svg", OUT / "Vinyl.svg")
    print(f"{len(parts)} instances. All STL files passed the volume check.")


if __name__ == "__main__":
    build()
