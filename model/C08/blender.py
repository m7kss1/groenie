"""Rig the actual STL files in Blender. The C06 hardware remains a layout reference."""

import json
import math
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Quaternion, Vector

HERE = Path(__file__).resolve().parent
bpy.ops.wm.open_mainfile(filepath=str(HERE.parent / "C06/GroenieC06.blend"), use_scripts=False)
scene = bpy.context.scene
design = bpy.data.collections["GROENIE PIRATE   /   06"]
design.name = "GROENIE   /   08"
parts = bpy.data.collections["01 | Printed parts"]
decals = bpy.data.collections["02 | Surface graphics"]
root = bpy.data.objects["Groenie Pirate 06"]
root.name = "Groenie C08"
head = bpy.data.objects["Head pivot"]
for obj in list(design.all_objects):
    if obj.type != "MESH":
        continue
    if (
        (
            obj.name in parts.objects
            or (obj.name in decals.objects and not obj.name.startswith("ClickHouse | bar"))
            or obj.name.startswith(
                (
                    "Hood |",
                    "Optics | support",
                    "RGB | flex",
                    "ToF |",
                    "Compute | rail",
                    "Compute | standoff",
                )
            )
        )
        or obj.parent
        and obj.parent.name in {"XL330 | Jaw", "XL330 | Head roll"}
    ):
        bpy.data.objects.remove(obj, do_unlink=True)
    elif obj.name.startswith("RGB |"):
        obj.location.x -= 0.0055
        obj.location.y -= 0.002
        # The board bears on the 16 mm pads. Extend the mount to meet the PCB.
        if obj.name.startswith("RGB | PCB"):
            obj.location.y += 0.0008
        elif obj.name == "RGB | mount":
            obj.location.y += 0.0004
            obj.scale.y *= 7.4 / 6.6
    elif obj.name.startswith("ClickHouse | bar"):
        obj.location.z += 0.001

for key, xyz in [("head_camera", (-23, -57.55, 9)), ("tof", (23, -56.85, 9))]:
    bpy.data.objects[key].location = Vector(xyz) / 1000


def color(key, hexcode, rough=0.39, metal=0):
    c = tuple((v / 255) ** 2.2 for v in bytes.fromhex(hexcode)) + (1,)
    m = bpy.data.materials.new(key)
    m.use_nodes = True
    p = m.node_tree.nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = m.diffuse_color = c
    p.inputs["Roughness"].default_value = rough
    p.inputs["Metallic"].default_value = metal
    return m


colors = {
    "jade": color("Evergreen", "08775e"),
    "slate": color("Graphite", "323e45"),
    "onyx": color("Onyx", "151c24", 0.5),
    "signal": color("Signal", "bcea35"),
    "lime": color("Citron", "b9e63a"),
    "pearl": color("Warm white", "fff5cc"),
    "coral": color("Coral", "ff6640"),
    "silver": color("Nickel", "a0a9ae", 0.29, 0.72),
    "glass": color("Dark glass", "090d13", 0.14),
    "brass": color("Brass", "c88b21", 0.3, 0.52),
}
origins = {
    "head": (0, 0, 237),
    "jaw": (40, -10.040486, 233.181225),
    "trunk": (0, 0, 0),
    "left_foot": (58.427, -1.25976, 22.5044),
    "right_foot": (-58.427, -1.25976, 22.5044),
}
groups = {}
for link, xyz in origins.items():
    obj = bpy.data.objects.new("Link / " + link, None)
    parts.objects.link(obj)
    obj.empty_display_size = 0.008
    obj.parent = head if link in ("jaw", "head") else root
    obj.location = (Vector(xyz) - Vector((0, 0, 237) if obj.parent == head else (0, 0, 0))) / 1000
    groups[link] = obj


def add(name, v, f, link, mat, coll=decals):
    data = bpy.data.meshes.new(name)
    data.from_pydata(((np.array(v) - np.asarray(origins[link])) / 1000).tolist(), [], f)
    bm = bmesh.new()
    bm.from_mesh(data)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=1e-8)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    for p in bm.faces:
        p.smooth = True
    for edge in bm.edges:
        edge.smooth = edge.calc_face_angle(2.0) < 0.31
    bm.to_mesh(data)
    bm.free()
    data.update()
    data.materials.append(colors[mat])
    obj = bpy.data.objects.new(name, data)
    coll.objects.link(obj)
    obj.parent = groups[link]
    return obj


for name, mat, link, xyz, axis, degrees in json.loads((HERE / "layout.json").read_text())["home"]:
    stl = HERE / "STL" / (name + ".stl")
    dtype = np.dtype([("normal", "<3f4"), ("corners", "<9f4"), ("misc", "<u2")])
    xyzs = np.fromfile(stl, dtype=dtype, offset=84)["corners"].reshape(-1, 3)
    v, indices = np.unique(xyzs, axis=0, return_inverse=True)
    R = np.array(Quaternion(Vector(axis), math.radians(degrees)).to_matrix())
    obj = add(name, v @ R.T + xyz, indices.reshape(-1, 3).tolist(), link, mat, parts)
    obj["file"] = stl.name


def disc(key, mat, x, y, z, r, d, link="head", n=56, along=False):
    v = []
    for h in [-d / 2, d / 2]:
        for i in range(n):
            t = i * math.tau / n
            a, b = r * math.cos(t), r * math.sin(t)
            v.append((x + h, y + a, z + b) if along else (x + a, y + h, z + b))
    return add(
        key,
        v,
        [list(range(n)), list(range(n, n * 2))]
        + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)],
        link,
        mat,
    )


def rect(key, mat, x, y, z, w, d, h, link="head"):
    v = [
        (x + i * w / 2, y + j * d / 2, z + k * h / 2)
        for k in (-1, 1)
        for j in (-1, 1)
        for i in (-1, 1)
    ]
    return add(
        key,
        v,
        [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (3, 7, 6, 2), (0, 2, 6, 4), (1, 5, 7, 3)],
        link,
        mat,
    )


def screw(x, y, z, r=2.7, sign=-1, mat="silver"):
    disc("Pan screw", mat, x, y + sign * 0.72, z, r, 1.44)
    disc("Socket", "onyx", x, y + sign * 1.49, z, r * 0.48, 0.12, n=6)


# Keep the half-degree tilt of the roll servo and rear screw axes in HOME.
def tilt_roll(obj):
    pivot = Vector((0, 0.022153814, -0.00691842))
    rotation = Quaternion((1, 0, 0), math.radians(0.5))
    for v in obj.data.vertices:
        v.co = pivot + rotation @ (v.co - pivot)
    obj.data.update()


tilt_roll(rect("Roll motor case", "onyx", -7.6, 22.153814, 230.08158, 34, 23, 20))
for y in (9.153814, 35.153814):
    tilt_roll(disc("Roll hub", "slate", -0.1, y, 230.08158, 8, 3))

# The presentation geometry of the 15th servo follows the X330 drawing.
J = -10.040486
K = 233.181225
rect("Jaw motor case", "onyx", 25.5, J - 7.5, K, 23, 34, 20)
disc("Jaw hub", "slate", 38.5, J, K, 8, 3, along=True)
# No idler here. A second flange would hit the adjacent yaw motor in roll.
for y in (-22.5, 7.5):
    for z in (-8, 8):
        disc("Carrier tap", "silver", 38.76, J + y, K + z, 1.85, 1.32, along=True)
for dy, dz in ((6, 0), (-6, 0), (0, 6), (0, -6), (-38, -13), (-38, -21)):
    disc("Jaw tap", "silver", 43.66, J + dy, K + dz, 1.85, 1.32, "jaw", along=True)
for x, z in [(57, 20), (57, -20), (-57, 20), (-57, -20)]:
    screw(x, -60.2, 237 + z)
for x in (-22.6, 7.4):
    for z in (222.08158, 238.08158):
        tilt_roll(disc("Roll tap", "silver", x, 37.403814, z, 1.95, 1.44))
        tilt_roll(disc("Roll socket", "onyx", x, 38.173814, z, 0.94, 0.12, n=6))
for z in (225, 241):
    screw(48, 45, z, 2.7, 1)
rect("ToF board", "onyx", 23, -54.5, 246, 14, 1, 10)
rect("ToF sensor", "glass", 23, -55.875, 246, 6.4, 1.75, 3)
for x in [12, 34]:
    screw(x, -57, 246, 1.66, -1, "slate")
for x in [-39, -7]:
    screw(x, -37.4, 246, 1.9, 1)
for x in (-23, 23):
    disc("Catchlight", "pearl", x - 6.1, -58.72, 258.9, 1.05, 0.17)

# Vinyl cutting template. Coordinates are also used by the Blender decals.
svg = [
    '<svg xmlns="http://www.w3.org/2000/svg" width="160mm" height="154mm" viewBox="0 0 160 154">'
]


def mark(name, mat, path, y=-57.03, link="head", offset=(80, 313)):
    n = len(path)
    verts = [(x, y - i * 0.13, z) for i in range(2) for x, z in path]
    add(
        name,
        verts,
        [tuple(range(n)), tuple(range(n, 2 * n))]
        + [(i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n)],
        link,
        mat,
    )
    xy = " ".join(f"{x + offset[0]:.2f},{offset[1] - z:.2f}" for x, z in path)
    code = {"lime": "b9e63a", "coral": "ff6640", "pearl": "fff5cc", "onyx": "151c24"}[mat]
    svg.append(f'<polygon fill="#{code}" points="{xy}"/>')


def line(name, mat, a, b, r=1.05):
    theta = math.atan2(b[1] - a[1], b[0] - a[0])
    path = []
    for p, phase in ((b, -math.pi / 2), (a, math.pi / 2)):
        for t in range(13):
            angle = theta + phase + t * math.pi / 12
            path.append((p[0] + r * math.cos(angle), p[1] + r * math.sin(angle)))
    mark(name, mat, path)


for s in (-1, 1):
    mark(
        "Ear inlay",
        "lime",
        [(s * x, z) for x, z in [(31, 281), (51, 299), (53, 298), (57, 273), (47, 278)]],
        -60.24,
    )
    line("Whisker", "pearl", (34 * s, 226), (45 * s, 228))
    line("Whisker", "pearl", (34 * s, 221.5), (44 * s, 222))
    line("Cheek", "coral", (28 * s, 230), (35 * s, 231), 1.25)
    line("Brow", "lime", (18 * s, 266), (29 * s, 265), 1.15)
    pts = []
    for r in (6.45, 4.65):
        arc = [
            (s * (5.6 - r * math.cos(t * 0.145)), 226 - r * 0.77 * math.sin(t * 0.145))
            for t in range(20)
        ]
        pts += arc if not pts else arc[::-1]
    mark("Smile", "pearl", pts)
mark("Nose", "lime", [(-4.2, 231.3), (-3.2, 232.3), (3.2, 232.3), (4.2, 231.3), (0, 227.7)])
mark(
    "Shutter tongue",
    "coral",
    [(-9, 224.5), (9, 224.5), (8, 222.5), (0, 221.6), (-8, 222.5)],
    -51.99,
    "jaw",
    (80, 347),
)
# Paired wrenches on both flat sides, placed using the local YZ plane.
for side in (-1, 1):
    for k in (-1, 1):
        half = [
            (-1.3, 0),
            (-1.3, 9),
            (-3.8, 11),
            (-3.8, 14),
            (-1.7, 16),
            (-1.7, 13),
            (0, 11.8),
            (1.7, 13),
            (1.7, 16),
            (3.8, 14),
            (3.8, 11),
            (1.3, 9),
            (1.3, 0),
        ]
        p = half + [(-u, -v) for u, v in half[1:-1]]
        points = [((u + k * v) * 0.707, (v - k * u) * 0.707) for u, v in p]
        n = len(points)
        v = [
            (side * (70.06 + 0.16 * i + 0.15 * (k + 1)), a - 3, b + 237)
            for i in (0, 1)
            for a, b in points
        ]
        add(
            "Crossed tools",
            v,
            [list(range(n)), list(range(n, 2 * n))]
            + [(i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n)],
            "head",
            "pearl",
        )
        xy = " ".join(f"{a + 80 + 42 * side + k * 15:.2f},{128 - b:.2f}" for a, b in points)
        svg.append(f'<polygon fill="#fff5cc" points="{xy}"/>')
for x in (11, 19):
    svg.append(f'<circle cx="{x}" cy="92" r="1.05" fill="#fff5cc"/>')
for i in range(5):
    h = 18 if i < 4 else 4
    svg.append(f'<rect fill="#fff5cc" x="{71 + i * 4}" y="{141 - h / 2}" width="2" height="{h}"/>')
(HERE / "Vinyl.svg").write_text("\n".join(svg + ["</svg>"]) + "\n")

# A neutral studio photo. Blender always opens in mechanical HOME.
for txt in list(bpy.data.texts):
    bpy.data.texts.remove(txt)
bpy.data.texts.new("About").from_string(
    "C08 fit study. Orange tongue moves with Link / jaw. Parts in 01 correspond to STL files. Servo and board shapes are reservations. See model/C08/README.md for the assembly limits."
)
for name in ["blender.py", "cad.py"]:
    bpy.data.texts.new(name).from_string((HERE / name).read_text())
bpy.ops.object.select_all(action="DESELECT")
for ob in design.all_objects:
    ob.select_set(True)
bpy.context.view_layer.objects.active = root
bpy.ops.export_scene.gltf(
    filepath=str(HERE / "GroenieC08.glb"),
    export_format="GLB",
    use_selection=True,
    export_apply=True,
    export_yup=True,
    export_cameras=True,
    export_animations=False,
)
bpy.ops.object.select_all(action="DESELECT")
scene.render.resolution_x = scene.render.resolution_y = 1280
scene.render.filepath = "//GroenieC08.png"
scene.camera.location = Vector((0.341, -0.76, 0.295))
scene.camera.rotation_euler = (
    (Vector((0, -0.005, 0.155)) - scene.camera.location).to_track_quat("-Z", "Y").to_euler()
)
scene.camera.data.type = "PERSP"
scene.camera.data.lens = 78
scene.camera.data.sensor_width = 36
scene.cycles.samples = 36
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type == "VIEW_3D":
            space = area.spaces.active
            space.overlay.show_overlays = False
            space.shading.color_type = "MATERIAL"
            space.clip_start = 0.001
            space.region_3d.view_distance = 0.57
            space.region_3d.view_location = (0, 0, 0.155)
            space.region_3d.view_rotation = scene.camera.rotation_euler.to_quaternion()
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=str(HERE / "GroenieC08.blend"), compress=True)
