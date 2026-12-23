"""Rebuild Groenie C07 in Blender 4.3. All design coordinates in mm, in C06 HOME."""

from math import copysign, cos, pi, radians, sin
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector

HERE = Path(__file__).resolve().parent
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
scene.unit_settings.length_unit = "MILLIMETERS"
root = bpy.data.collections.new("Groenie   /   07")
scene.collection.children.link(root)
assembly = {}
# Match the origins in model/mujoco/groenie.xml at HOME. World-space assembly
# coordinates keep the neutral state editable even when an axis is off-centre.
for name, xyz in {
    "head": (-0.1, 5.9595, 229.9812),
    "neck": (14.5, -27.1439, 149.68),
    "trunk": (0, 0, 117.18),
    **{
        f"{side}_{part}": (x * s, y, z)
        for side, s in (("left", 1), ("right", -1))
        for part, x, y, z in (
            ("thigh", 38.42, -5.24386, 97.849),
            ("shin", 35.3205, 17.12214, 62.4349),
            ("foot", 58.427, -1.25976, 22.5044),
        )
    },
}.items():
    group = bpy.data.objects.new("Link / " + name, None)
    root.objects.link(group)
    group.location = Vector(xyz) / 1000
    group.empty_display_size = 0.006
    assembly[name] = group

paints = {}


def paint(key, code, rough=0.35, glow=0, metal=0):
    mat = bpy.data.materials.new(key)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get("Principled BSDF")
    rgba = tuple((v / 255) ** 2.2 for v in bytes.fromhex(code)) + (1,)
    mat.diffuse_color = rgba
    shader.inputs["Base Color"].default_value = rgba
    shader.inputs["Roughness"].default_value = rough
    shader.inputs["Metallic"].default_value = metal
    if glow:
        shader.inputs["Emission Color"].default_value = rgba
        shader.inputs["Emission Strength"].default_value = glow
    paints[key] = mat


paint("Jade", "0da676")
paint("Mint", "35da93")
paint("Pine", "095649")
paint("Trim", "06383a")
paint("Carbon", "142833", 0.47)
paint("Screen", "10162a", 0.39)
paint("Pupil", "080d22", 0.19)
paint("Iris", "128571", 0.22, 0.05)
paint("Lime", "c5fa46", 0.3, 0.14)
paint("Signal", "acff46", 0.25, 0.4)
paint("Star", "fffde8", 0.22, 0.5)
paint("Vanilla", "fff5cc", 0.43)
paint("Blush", "ff8580", 0.38, 0.13)
paint("Peach", "ffb277")
paint("Tangerine", "ff7635", 0.44)
paint("Coral", "da3c25", 0.46)
paint("Brass", "ffb72b", 0.32, 0.22, 0.23)

link = "head"


def put(obj, name, pos, material, ang=(0, 0, 0)):
    obj.name = name
    obj.parent = assembly[link]
    obj.location = Vector(pos) / 1000 - obj.parent.location
    obj.rotation_euler = tuple(map(radians, ang))
    obj.data.materials.append(paints[material])
    root.objects.link(obj)
    return obj


def surface(name, mat, pos, verts, faces, ang=(0, 0, 0)):
    data = bpy.data.meshes.new(name)
    data.from_pydata([Vector(p) / 1000 for p in verts], [], faces)
    bm = bmesh.new()
    bm.from_mesh(data)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    for f in bm.faces:
        f.smooth = True
    bm.to_mesh(data)
    bm.free()
    data.update()
    return put(bpy.data.objects.new(name, data), name, pos, mat, ang)


def sp(v, e):
    return copysign(abs(v) ** e, v)


def oval(name, mat, pos, r, e=1, ang=(0, 0, 0), n=32, taper=0):
    # A superellipsoid with independent roundness at the meridian and equator.
    a, b, c = r
    u, v = e if isinstance(e, tuple) else (e, e)
    m = n // 2
    pts = [(0, 0, -c)]
    for i in range(1, m):
        phi = pi * (i / m - 0.5)
        z = sp(sin(phi), u)
        f = sp(cos(phi), u) * (1 - taper * z)
        for j in range(n):
            t = 2 * pi * j / n
            pts.append((a * f * sp(cos(t), v), b * f * sp(sin(t), v), c * z))
    top = len(pts)
    pts.append((0, 0, c))
    faces = []
    for j in range(n):
        k = (j + 1) % n
        faces.extend([(0, j + 1, k + 1), (top, top - n + j, top - n + k)])
        for i in range(m - 2):
            p = 1 + i * n
            faces.append((p + j, p + k, p + k + n, p + j + n))
    return surface(name, mat, pos, pts, faces, ang)


def stroke(name, mat, points, r, loop=False):
    curve = bpy.data.curves.new(name, "CURVE")
    curve.dimensions = "3D"
    curve.resolution_u = 8
    curve.bevel_depth = r / 1000
    curve.bevel_resolution = 3
    curve.use_fill_caps = True
    line = curve.splines.new("BEZIER")
    line.bezier_points.add(len(points) - 1)
    for p, co in zip(line.bezier_points, points):
        p.co = Vector(co) / 1000
        p.handle_left_type = p.handle_right_type = "AUTO"
    line.use_cyclic_u = loop
    put(bpy.data.objects.new(name, curve), name, (0, 0, 0), mat)
    if not loop:
        for tip in (points[0], points[-1]):
            oval(name + " end", mat, tip, (r, r, r), n=16)


def leaf(name, mat, start, end, width, depth):
    # A plump, pointed leaf, its centre ridge bows toward the viewer.
    a, b = Vector(start), Vector(end)
    d = b - a
    cross = Vector((-d.z, 0, d.x)).normalized()
    pts = []
    n, m = 24, 24
    for i in range(m + 1):
        t = i / m
        swell = max(0.014, sin(t * pi) ** 0.72)
        mid = a + d * t + Vector((0, -2 * swell, 3 * swell))
        for j in range(n):
            w = 2 * pi * j / n
            pts.append(mid + swell * (width * cos(w) * cross + Vector((0, depth * sin(w), 0))))
    faces = [tuple(range(n)), tuple(range(m * n, (m + 1) * n))]
    for i in range(m):
        for j in range(n):
            k = (j + 1) % n
            p = i * n
            faces.append((p + j, p + k, p + n + k, p + n + j))
    surface(name, mat, (0, 0, 0), pts, faces)


# Helmet and inset glass. Two concentric rounded brows give the visor a soft lip.
oval("Hood", "Jade", (0, -3, 236), (87, 56, 60), (0.74, 0.76), n=80)
oval("Face seal", "Pine", (0, -37, 235), (79, 26, 52), (0.78, 0.78), n=72)
oval("Visor", "Screen", (0, -43, 235), (75.5, 23, 48.8), (0.79, 0.76), n=80)
for s in (-1, 1):
    oval(
        "Ear shell", "Jade", (56 * s, -7, 287), (26, 24, 33), (0.8, 0.85), (6, s * 17, 0), 48, 0.52
    )
    oval(
        "Ear inlay",
        "Pine",
        (57 * s, -24, 286),
        (19.6, 11.8, 25),
        (0.78, 0.9),
        (0, s * 17, 0),
        48,
        0.49,
    )
    oval(
        "Ear light",
        "Lime",
        (57 * s, -30, 286),
        (14.6, 8.2, 18.3),
        (0.77, 0.89),
        (0, s * 17, 0),
        48,
        0.51,
    )
    oval(
        "Ear heart", "Vanilla", (58 * s, -35, 284), (8, 4, 11), (0.8, 0.9), (0, s * 17, 0), 32, 0.45
    )
    # Headsets and paired open-ended spanners, inherited from the pirate badge.
    for title, mat, x, ry, rz, w in [
        ("Ear cushion", "Trim", 81, 29, 30, 12),
        ("Ear cup", "Jade", 87, 27, 27, 11),
        ("Cup ring", "Lime", 93, 22, 22, 6.6),
        ("Cup pad", "Pine", 96, 19.5, 19.5, 5),
    ]:
        oval(title, mat, (s * x, -2, 233), (w, ry, rz), (0.9, 0.9), n=48)
    for sign in (-1, 1):
        stroke(
            "Spanner", "Vanilla", [(s * 101, -2 + i * 7, 233 + i * sign * 7) for i in (-1, 1)], 1.35
        )
        for i in (-1, 1):
            stroke(
                "Spanner jaw",
                "Vanilla",
                [
                    (s * 100.8, -2 + i * y, 233 + i * sign * z)
                    for y, z in [(7, 11), (6, 7), (7, 6), (11, 7)]
                ],
                1.22,
            )

oval("Bud", "Pine", (0, -7, 295), (12, 11, 4), 0.7)
stroke("Stem", "Mint", [(0, -8, 296), (0, -8, 303), (2, -9, 309)], 3)
leaf("Sprout left", "Mint", (0, -8, 302), (-32, -9, 319), 10.2, 5.6)
leaf("Sprout right", "Lime", (0, -9, 302), (32, -9, 331), 11.5, 6.1)

# Glossy eye modules carry the LED border. Glints are modelled in 3D.
for s in (-1, 1):
    x = 30 * s
    for title, mat, y, z, rx, ry, rz in [
        ("Eye bezel", "Trim", -63, 240, 21, 5, 23),
        ("Eye rim", "Signal", -64.3, 240, 19.3, 5.2, 21.5),
        ("Eye iris", "Iris", -66, 241.3, 16.9, 5, 18.6),
        ("Eye lens", "Pupil", -67.2, 242, 14.4, 5.3, 16.1),
    ]:
        oval(title, mat, (x, y, z), (rx, ry, rz), 0.96, (0, 0, s * 8), 48)
    for dx, dz, r in [(-5, 8, 4.7), (4.1, 11, 2.1), (8, -6, 1.85)]:
        oval("Eye glint", "Star", (x + dx, -72 + dx * s * 0.13, 241 + dz), (r, 1.6, r), n=24)
    oval("Cheek", "Blush", (45 * s, -62.7, 215.4), (9, 2, 4.35), 0.93, (0, s * 5, s * 17))
    for i in (-1, 1):
        stroke(
            "Cheek sparkle",
            "Vanilla",
            [(s * (45 + i * 2 + u), -64.7 + u * 0.36 + i * 0.65, 215.6 + 1.6 * u) for u in (-1, 1)],
            0.65,
        )
    for i in (0, 1):
        stroke(
            "Whisker",
            "Vanilla",
            [
                (s * 53, -62.4, 226 - i * 5.4),
                (s * 60, -59.6, 227.5 - i * 6.2),
                (s * 66, -56.4, 229 - i * 7.4),
            ],
            1.05,
        )
    stroke("Brow", "Mint", [(s * 21, -63.7, 266), (s * 28, -62.8, 268), (s * 34, -62.1, 267)], 1.65)
oval("Nose", "Lime", (0, -66.2, 229.9), (5.4, 2.7, 3.55), 0.87, taper=-0.39)
oval("Nose shine", "Star", (-1.6, -68.5, 231.4), (1.6, 0.6, 0.7))
oval("Mouth lining", "Vanilla", (0, -64.4, 216.2), (9.3, 1.7, 7.5), 0.87, taper=-0.12)
oval("Mouth", "Pupil", (0, -65.4, 216.8), (8.1, 1.45, 6.5), 0.88, taper=-0.16)
oval("Tongue", "Blush", (0, -66.6, 213.3), (5.5, 0.75, 2.6))
stroke(
    "Smile",
    "Vanilla",
    [
        (-14, -66, 222.8),
        (-8.5, -66.9, 219.3),
        (0, -67.5, 223.2),
        (8.5, -66.9, 219.3),
        (14, -66, 222.8),
    ],
    1.65,
)

link = "neck"
oval("Bellows", "Carbon", (0, -16, 173), (23, 22, 33), 0.7, (-17, 0, 0))
for i in range(3):
    oval("Collar", "Pine", (0, -20 + i * 3, 167 + i * 8), (26, 25, 5.6), 0.69, (-17, 0, 0))

link = "trunk"
oval("Jacket", "Jade", (0, 1, 123), (54, 50, 45), (0.8, 0.86), n=56, taper=0.04)
oval("Belly", "Vanilla", (0, -32, 122), (43, 21, 33), 0.84, n=48)
oval("Badge", "Pine", (0, -51, 124), (23, 5, 17), (0.61, 0.72), n=40)
for i in range(5):
    oval("ClickHouse", "Lime", (-11 + 5.5 * i, -56, 124), (1.75, 1.4, 9.7 if i < 4 else 2.45), 0.48)
oval("Kerchief", "Coral", (0, -6, 157), (55, 51, 13.3), 0.8, (2, 6, 0), 48)
oval("Scarf", "Tangerine", (0, -7, 163), (54, 50, 12), 0.78, (4, -4, 0), 48)
oval("Knot", "Tangerine", (40, -41, 153), (12, 10, 12), 0.8)
leaf("Scarf tail", "Coral", (40, -42, 153), (59, -51, 126), 8, 4)
leaf("Scarf tail", "Tangerine", (43, -42, 154), (74, -43, 145), 8.6, 4)
for s in (-1, 1):
    link = "trunk"
    oval("Shoulder", "Pine", (s * 48, 1, 134), (14, 20, 19), 0.8)
    oval("Sleeve", "Jade", (s * 60, -4, 121), (16, 19, 25), 0.87, (-19, -18 * s, 0), 40)
    oval("Cuff", "Pine", (s * 65, -11, 106), (16, 17, 9), 0.77, (-23, -10 * s, 0))
    oval("Cuff light", "Lime", (s * 65, -13, 102), (16.4, 17.5, 5), 0.77, (-23, -10 * s, 0))
    oval("Mitten", "Vanilla", (s * 66, -18, 91), (16, 17, 16.5), 0.84)
    oval("Thumb", "Vanilla", (s * 56, -29, 95), (7.7, 7.5, 9), 0.9, (0, 25 * s, 0))
    side = "left" if s == 1 else "right"
    link = side + "_thigh"
    oval("Hip joint", "Carbon", (s * 34, -3, 94), (20, 17, 18))
    oval("Leg guard", "Pine", (s * 37, 6, 78), (19, 19, 27), 0.82, (31, 0, 0))
    link = side + "_shin"
    oval("Knee", "Carbon", (s * 36, 16, 62), (17, 16, 16))
    oval("Knee trim", "Mint", (s * 51, 16, 62), (4, 10, 10))
    oval("Shin", "Trim", (s * 40, 7, 43), (16.7, 17, 26), 0.8, (-25, -8 * s, 0))
    link = side + "_foot"
    oval("Sock", "Mint", (s * 42, -1, 35), (22, 24, 8), 0.76)
    oval("Sole", "Trim", (s * 42.43, -6.26, 6.1), (28, 37.5, 6.1), (0.48, 0.68), n=48)
    oval("Sole stripe", "Lime", (s * 42.43, -6.26, 10), (28.8, 38.2, 5.2), (0.56, 0.68), n=48)
    oval("Boot", "Jade", (s * 42.43, -6.26, 20), (28, 37.5, 15), (0.76, 0.71), n=48)
    oval("Toe", "Vanilla", (s * 42.43, -25, 19.4), (25.7, 21, 9), (0.87, 0.75), n=40)
    for x in (-7.5, 0, 7.5):
        oval("Paw", "Brass", (s * 42.43 + x, -43.6 + abs(x) * 0.11, 21.8), (2.4, 2.4, 3.2))

# Export only the visual assembly. Camera and lights below belong to the photo studio.
for obj in root.all_objects:
    obj.select_set(True)
bpy.context.view_layer.objects.active = assembly["trunk"]
bpy.ops.export_scene.gltf(
    filepath=str(HERE / "GroenieC07.glb"),
    export_format="GLB",
    use_selection=True,
    export_apply=True,
    export_yup=True,
    export_animations=False,
)
bpy.ops.object.select_all(action="DESELECT")
bpy.data.texts.new("Rebuild.py").from_string(Path(__file__).read_text())
bpy.data.texts.new("About").from_string(
    "C07 | Visual prototype in C06 HOME. The mittens are fixed to the torso. Render only, not a print assembly. Edit the Link groups, then export +Y up, with applied modifiers and curves as meshes."
)
scene.world = bpy.data.worlds.new("Sky")
scene.world.use_nodes = True
bg = scene.world.node_tree.nodes["Background"]
bg.inputs[0].default_value = (0.75, 0.85, 1, 1)
bg.inputs[1].default_value = 0.5


def direct(obj, xyz, target):
    obj.location = Vector(xyz) / 1000
    obj.rotation_euler = (Vector(target) - Vector(xyz)).to_track_quat("-Z", "Y").to_euler()
    scene.collection.objects.link(obj)
    return obj


for key, xyz, energy, size, tint in [
    ("Softbox", (-310, -400, 560), 5, 0.39, (1, 0.92, 0.79)),
    ("Fill", (390, -270, 330), 1.85, 0.32, (0.78, 0.9, 1)),
    ("Rim", (70, 290, 460), 4.8, 0.32, (1, 1, 0.84)),
]:
    light = bpy.data.lights.new(key, "AREA")
    light.energy = energy
    light.size = size
    light.color = tint
    direct(bpy.data.objects.new(key, light), xyz, (0, 0, 169))
paint("Backdrop", "d2ebe1", 0.84)
# A cyclorama avoids the hard line where the ground would meet the world.
yz = (
    [(-2000, -0.15)]
    + [(320 + 400 * sin(i * pi / 64), 399.85 - 400 * cos(i * pi / 64)) for i in range(33)]
    + [(720, 2000)]
)
strip = bpy.data.meshes.new("Cyclorama")
strip.from_pydata(
    [(x, y / 1000, z / 1000) for y, z in yz for x in (-3, 3)],
    [],
    [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(yz) - 1)],
)
for poly in strip.polygons:
    poly.use_smooth = True
strip.materials.append(paints["Backdrop"])
scene.collection.objects.link(bpy.data.objects.new("Cyclorama", strip))
cam = bpy.data.cameras.new("Portrait")
cam.lens = 72
cam.clip_start = 0.01
scene.camera = direct(bpy.data.objects.new("Portrait", cam), (295, -735, 282), (0, -5, 166))
scene.render.engine = "CYCLES"
scene.cycles.samples = 32
scene.cycles.use_denoising = True
scene.render.resolution_x = scene.render.resolution_y = 1280
scene.render.resolution_percentage = 100
scene.render.filepath = "//GroenieC07.png"
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
scene.view_settings.exposure = -0.25
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type == "VIEW_3D":
            space = area.spaces.active
            space.overlay.show_overlays = False
            space.shading.color_type = "MATERIAL"
            space.clip_start = 0.001
            space.region_3d.view_distance = 0.58
            space.region_3d.view_location = (0, 0, 0.165)
            space.region_3d.view_rotation = scene.camera.rotation_euler.to_quaternion()
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=str(HERE / "GroenieC07.blend"), compress=True)
