"""Build the editable C06 and export the simulator asset from the unmodified C05."""

import json
import math
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Vector

HERE = Path(__file__).resolve().parent
BUILD = HERE.parents[1] / "build/c06"
parts = json.loads((BUILD / "parts.json").read_text())
bpy.ops.wm.open_mainfile(filepath=str(HERE.parent / "GroeniePirate.blend"), use_scripts=False)
objects = bpy.data.objects
head = objects["Head pivot"]
face = objects["Graphics | face"]
scene = bpy.context.scene
design = bpy.data.collections["GROENIE PIRATE   /   05"]
design.name = "GROENIE PIRATE   /   06"
objects["Groenie Pirate 05"].name = "Groenie Pirate 06"
printable = bpy.data.collections["01 | Printed parts"]
graphics = bpy.data.collections["02 | Surface graphics"]


def mesh(name, parent, xyz, angles, material, vertices, faces, collection=graphics):
    data = bpy.data.meshes.new(name)
    data.from_pydata((np.array(vertices) / 1000).tolist(), [], faces)
    bm = bmesh.new()
    bm.from_mesh(data)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=1e-8)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    for f in bm.faces:
        f.smooth = True
    for edge in bm.edges:
        edge.smooth = edge.calc_face_angle(2.0) < 0.28
    bm.to_mesh(data)
    bm.free()
    data.update()
    data.materials.append(bpy.data.materials[material])
    obj = bpy.data.objects.new(name, data)
    collection.objects.link(obj)
    obj.parent = parent
    obj.location = Vector(xyz) / 1000
    obj.rotation_euler = tuple(map(math.radians, angles))
    return obj


def overlay(name, parent, xyz, angles, material, outline, depth=0.12):
    """Thin vinyl. Outline in XY, thickness along local Z."""
    count = len(outline)
    vertices = [(x, y, z) for z in (0, depth) for x, y in outline]
    faces = [list(range(count)), list(range(count, 2 * count))]
    for i in range(count):
        j = (i + 1) % count
        faces.append((i, j, j + count, i + count))
    return mesh(name, parent, xyz, angles, material, vertices, faces)


def trim(name, parent, xyz, angles, material, radius, width, half=0):
    """Thin annulus or rounded aperture surround."""
    vertices = []
    n = 96
    for r, z in ((radius, 0), (radius + width, 0), (radius + width, 0.1), (radius, 0.1)):
        for i in range(n):
            angle = 2 * math.pi * (i + 0.5) / n
            c = math.cos(angle)
            vertices.append((r * c + math.copysign(half, c), r * math.sin(angle), z))
    faces = []
    for row in range(4):
        for i in range(n):
            a, b = row * n, (row + 1) % 4 * n
            j = (i + 1) % n
            faces.append((a + i, a + j, b + j, b + i))
    return mesh(name, parent, xyz, angles, material, vertices, faces)


# Keep the optics unchanged. The new shield clears the smile and the smaller ring.
bpy.data.objects.remove(objects["04 | Patch"], do_unlink=True)
patch = mesh(
    "04 | Patch",
    head,
    (0, -67.5, 0),
    (90, 0, 0),
    "Patch | charcoal",
    **parts["04_Patch"],
    collection=printable,
)
patch.scale.z = -1
patch["file"] = "04_Patch.stl"
for key in ("Light guide | lime", "Light guide | rim"):
    obj = objects[key]
    obj.location.x = -0.0175
    obj.scale.x = obj.scale.z = 0.86
for tool in [obj for obj in objects if obj.name.startswith("Tools | crossed")]:
    tool.location.x = 0.0315
    tool.location.z = 0.0055
    tool.scale = (0.94, 1, 0.94)
trim("ToF | surround", head, (9, -67.55, 9), (90, 0, 0), "Frame | steel", 3.84, 0.48, 6.2)
nose = [
    (-3.8, 0.45),
    (-3.55, 1.15),
    (-2.9, 1.45),
    (2.9, 1.45),
    (3.55, 1.15),
    (3.8, 0.45),
    (3.45, -0.25),
    (1.1, -2.05),
    (0, -2.35),
    (-1.1, -2.05),
    (-3.45, -0.25),
]
overlay("Nose | lime", face, (0, -0.1, -8.7), (90, 0, 0), "Graphics | lime", nose)

for sign in (-1, 1):
    disc = mesh(
        "09 | Temple",
        head,
        (sign * 75.2, -3, -1),
        (0, -90 * sign, 0),
        "Frame | graphite",
        **parts["09_Temple_x2"],
        collection=printable,
    )
    disc["file"] = "09_Temple_x2.stl"
    trim(
        "Temple | stripe",
        head,
        (sign * 74.68, -3, -1),
        (0, 90 * sign, 0),
        "Pad | spring green",
        12.9,
        1.1,
    )
    for n, length in enumerate([5, 10, 14, 10, 5]):
        overlay(
            "Temple | meter",
            head,
            (sign * 74.72, -3 + 3.05 * (n - 2), -1),
            (0, 90 * sign, 0),
            "Graphics | lime" if n == 2 else "Frame | satin alloy",
            [(-length / 2, -0.82), (length / 2, -0.82), (length / 2, 0.82), (-length / 2, 0.82)],
        )

# A cooler studio sweep and slightly brighter green polymer.
for name, rgb in (
    ("Shell | spring green", (0.022, 0.129, 0.067, 1)),
    ("Photo sweep", (0.69, 0.77, 0.74, 1)),
):
    mat = bpy.data.materials[name]
    mat.diffuse_color = rgb
    mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = rgb

for text in list(bpy.data.texts):
    bpy.data.texts.remove(text)
for filename in ("cad.py", "blender.py"):
    bpy.data.texts.new(filename).from_string((HERE / filename).read_text())
bpy.data.texts.new("Read me").from_string(
    "Groenie Pirate C06. Rebuild from the parent C05 .blend and STEP with the scripts in model/C06. "
    "Local XY midplane in mm in CAD, Blender in metres. HOME pose. Mock hardware only."
)
bpy.ops.object.select_all(action="DESELECT")
for obj in design.all_objects:
    obj.select_set(True)
bpy.context.view_layer.objects.active = objects["Groenie Pirate 06"]
scene.render.resolution_x, scene.render.resolution_y = 1280, 720
bpy.ops.export_scene.gltf(
    filepath=str(HERE / "GroenieC06.glb"),
    export_format="GLB",
    use_selection=True,
    export_cameras=True,
    export_animations=False,
    export_apply=True,
    export_yup=True,
    export_extras=True,
)
bpy.ops.object.select_all(action="DESELECT")
scene.render.resolution_x = scene.render.resolution_y = 1200
scene.render.filepath = "//GroenieC06.png"
scene.cycles.use_denoising = True
scene.cycles.samples = 32
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=str(HERE / "GroenieC06.blend"), compress=True)
