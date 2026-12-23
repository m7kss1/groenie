"""C09 shells and jaw in millimetres. Export from the print orientation into HOME."""

import json
import math
import runpy
from contextlib import chdir
from pathlib import Path

import cadquery as cq
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.StdFail import StdFail_NotDone

HERE = Path(__file__).resolve().parent
OUT = HERE / "STL"
BUILD = HERE.parents[1] / "build/c09"
OUT.mkdir(exist_ok=True)
BUILD.mkdir(parents=True, exist_ok=True)
XY = cq.Workplane("XY")
X = (1, 0, 0)
Y = (0, 1, 0)
Z = (0, 0, 1)
ORIGIN = (0, 0, 0)
H = 237
J = (40, -10.040486, 233.181225)
PINS = [(6, 0), (-6, 0), (0, 6), (0, -6)]
BOLTS = [(s * x, y) for s in (-1, 1) for x, y in [(57, 20), (64, -20)]]


def box(w, h, d, x=0, y=0, z=0, r=0):
    part = XY.box(w, h, d, centered=(True, True, False))
    if r:
        part = part.edges("|Z").fillet(r)
    return part.translate((x, y, z))


def pin(r, d, x=0, y=0, z=0):
    return XY.circle(r).extrude(d).translate((x, y, z))


def punch(part, holes, r, depth=200, z=-1):
    for x, y in holes:
        part = part.cut(pin(r, depth, x, y, z))
    return part


# A wider jawline, rounded cheeks and a narrower crown. Sections are smooth
# periodic splines through dimensions measured in the front plane.
profile = [
    (0, 54),
    (26, 51),
    (47, 43),
    (61, 30),
    (70, 13),
    (74, -5),
    (73, -20),
    (65, -34),
    (49, -43),
    (26, -47),
    (0, -48),
]
profile += [(-x, y) for x, y in profile[-2:0:-1]]


def curve(points, z=0):
    return cq.Workplane("XY").workplane(offset=z).spline(points, periodic=True).close()


def eased(part, radius):
    for r in (radius, radius * 0.65, radius * 0.35):
        try:
            rounded = part.faces(">Z").edges().fillet(r)
        except (ValueError, RuntimeError, StdFail_NotDone) as exc:
            print(f"Fillet at {r} mm failed, reducing radius. {exc}")
            continue
        if rounded.val().isValid():
            return rounded
    return part


def outline(inset=0, z=0):
    return curve([(x * (1 - inset / 74), y * (1 - inset / 51)) for x, y in profile], z)


def skin(levels):
    wires = [outline(d, z).val() for z, d in levels]
    return cq.Workplane(obj=cq.Solid.makeLoft(wires))


outer = skin([(0, 6), (15, 0), (50, -3.3), (80, -2.8), (100, 0)])
hood = outer.cut(skin([(2, 7.5), (15, 2.1), (50, -1.2), (80, -0.7), (102, 2.5)]))
hood = hood.cut(box(74, 25, 84, 0, -49, 23, 4))
for x, y in BOLTS:
    sign = 1 if x > 0 else -1
    inner = abs(x) - 5.2
    section = [(sign * a, b) for a, b in [(82, 57), (82, 100), (inner, 100), (inner, 89)]]
    ramp = cq.Workplane("XZ", origin=(0, y + 5, 0)).polyline(section).close().extrude(10)
    hood = hood.union(ramp.intersect(outer))
hood = punch(hood, BOLTS, 2.05, 9, 92)
for x in (-30, -24, -18, -12, -6, 0, 6, 12, 18, 24, 30):
    hood = hood.cut(box(3, 14, 6, x, 26, -1, 1.45))
hood = hood.cut(box(18, 9, 5, 21, -4, -1, 3))
# Roll shaft is tilted 0.5 degrees in the supplied HOME. Leave 0.03 mm
# nominal relief at the case and a 3 mm shoulder under the screw head.
c, s = math.cos(math.radians(0.5)), math.sin(math.radians(0.5))
for x in (-22.6, 7.4):
    for offset in (-8, 8):
        py = 230.08158 - H + 11.53 * s + offset * c
        depth = 45 - (22.153814 + 11.53 * c - offset * s)
        end = (x, py, depth)
        hood = hood.union(pin(3.2, 10.6).rotate(ORIGIN, X, 180.5).translate(end))
        hood = hood.cut(pin(1.2, 15, z=-1).rotate(ORIGIN, X, 180.5).translate(end))
        hood = hood.cut(pin(2.35, 12, z=3).rotate(ORIGIN, X, 180.5).translate(end))
# Relief around the optional rear idler (Ø16). Its rim grazes two posts.
center = (-0.1, 230.08158 - H, 45 - 22.153814)
hood = hood.cut(pin(8.35, 16).rotate(ORIGIN, X, 180.5).translate(center))
# Two holes for a removable motor bracket. Shoulder at Y=43.
hood = punch(hood, [(48, -12), (48, 4)], 1.7)
# Locating socket for the leaf tab.
hood = hood.cut(box(9.6, 12, 3.8, 0, 56, 65.6))
# Continuous removable face. Front-down. One eye, separate optical apertures.
face = outline(0.35).extrude(2)
face = punch(face, BOLTS, 1.7)
face = face.cut(pin(10.65, 6, -23, 9, -1))
face = face.cut(box(12, 6.6, 6, 23, 17, -1, 2.9))
# Lower half ellipse under the nose, viewed through the fixed face.
smile = XY.moveTo(-10, -16).lineTo(10, -16).threePointArc((0, -25), (-10, -16)).close().extrude(5)
face = face.cut(smile)
# RGB PCB shelf at 16 mm behind front, ToF board at 2 mm. Two printed straps.
# Each board slides in axially and is trapped around its edges. No assumed PCB holes.
for c, w, h, height in [(-23, 24, 24, 16), (23, 14, 10, 2)]:
    level = 9 if c < 0 else 17
    dx = w / 2 + 4
    for s in (-1, 1):
        x = c + dx * s
        # The clamp screws enter printed pilot holes outside the board perimeter.
        boss = box(7, 8, height + (1.6 if c < 0 else 1), x, level, 0, 1)
        if height > 2:
            boss = boss.union(box(4, h + 4, height, c + s * (w / 2 - 0.75), level))
            boss = boss.cut(pin(10.65, 20, c, 9, -1))
        face = face.union(boss)
        face = face.cut(pin(0.85, 7, x, level, max(1, height - 4.8)))
    for s in (-1, 1):
        face = face.union(box(w + 2, 1.8, height + 1.2, c, level + s * (h / 2 + 1.25), 0, 0.6))
# the ToF strap uses through holes and front-accessible screw heads
face = punch(face, [(12, 17), (34, 17)], 1.15)

# Print rim back down. Counterbores leave a 3.2 mm M3 shoulder.
bezel = outline().extrude(7).faces(">Z").edges().fillet(5.5)
bezel = bezel.cut(outline(15, -1).extrude(10))
bezel = bezel.faces(">Z").edges().fillet(1.3)
bezel = punch(bezel, BOLTS, 1.7)
bezel = punch(bezel, BOLTS, 3.35, 6, 3.2)
ring = pin(17, 2.6).cut(pin(13, 5, z=-1)).faces(">Z").edges().fillet(1)
# Ears have a saddle cut against the hood, plus contrasting inlays.
# In bed coordinates the flat front sits at Z=0. Cut using the reversed hood.
ear_profile = [
    (16, 45),
    (26, 60),
    (39, 72),
    (47, 75),
    (54, 71),
    (60, 58),
    (63, 39),
    (62, 25),
    (47, 27),
    (29, 36),
]
ears = []
tips = []
cap = outer.mirror("XY").translate((0, 0.30, 100))
for sign in (-1, 1):
    ear = curve([(sign * x, y) for x, y in ear_profile]).extrude(16)
    ear = eased(ear, 4).cut(cap)
    ears.append(ear)
    tip = curve(
        [
            (sign * x, y)
            for x, y in [
                (31, 54),
                (39, 62),
                (46, 67),
                (50, 65),
                (55, 53),
                (56, 43),
                (50, 44),
                (40, 49),
            ]
        ]
    ).extrude(2.6)
    tips.append(eased(tip, 1.8))
# One removable patch with a thin integrated band. The opening sees the ToF.
shield = [
    (2, 20),
    (6, 26),
    (21, 28),
    (38, 26),
    (45, 20),
    (44, 7),
    (39, -6),
    (30, -14),
    (20, -14),
    (11, -8),
    (5, 2),
]
patch = eased(curve(shield).extrude(5.0), 3.2)
band = XY.polyline([(-57, 43), (61, 11), (61, 5), (-57, 37)]).close().extrude(1.7)
band = band.intersect(outline(15.6).extrude(3))
patch = patch.union(band).cut(box(18, 8, 7, 23, 17, -1, 3.8))
for x in [12, 34]:
    patch = patch.cut(pin(2.05, 3, x, 17, -1))


# Retainers printed flat. Clear open centre for camera cable / ToF connector.
def strap(dist):
    t = box(dist + 6, 7, 2, r=2)
    t = t.cut(box(dist - 10, 4, 5, z=-1, r=1.5))
    return punch(t, [(dist / 2, 0), (-dist / 2, 0)], 1.2)


rgbclip = strap(32)
tofclip = strap(22)
# On the right inside wall a removable XL330 carrier, bed face at X=37.
# xy = world YZ relative to jaw axis. Four attachment holes on 30x16.
carrier = box(79.4, 26, 2.6, 13.34, 0, r=2)
carrier = carrier.cut(pin(8.55, 9, z=-1))
case = [(a, b) for a in (-22.5, 7.5) for b in (-8, 8)]
carrier = punch(carrier, case, 1.18)
carrier = punch(carrier, case, 2.15, 3, 1.1)
carrier = carrier.union(box(7.5, 26, 16.5, 49.29, 0))
for z in (-8.181225, 7.818775):
    carrier = carrier.cut(cq.Workplane("YZ", origin=(44, z, 11)).circle(2.05).extrude(11))
# Service aperture for jaw wiring.
carrier = carrier.cut(box(20, 14, 6, 28, 0, -1, r=4))
# T=3 horn. PCD 12, central access, parallel extension for shutter.
arm = pin(9.6, 3)
arm = arm.union(
    XY.polyline([(-3, 7), (-42, -9), (-42, -25), (-33, -25), (-1, -9)]).close().extrude(3)
)
arm = punch(arm, PINS, 1.17).cut(pin(3.1, 6, z=-1))
armholes = [(-38, -13), (-38, -21)]
arm = punch(arm, armholes, 1.15)
# Coral decal on the flap drops into the smile opening. Printed face down.
flap = box(55, 18, 2.2, 12.5, 0, r=2)
flap = flap.union(box(9, 18, 7.8, 35.5, 0))
for z in (-4, 4):
    flap = flap.cut(cq.Workplane("YZ", origin=(30, z, 3.9)).circle(0.85).extrude(12))
# Insert/screw trial and physical horn pattern. Do these before any large part.
coupon = box(46, 18, 9, r=3)
for i, r in enumerate((1.95, 2.05, 2.15, 1.7)):
    coupon = coupon.cut(pin(r, 10, -16.5 + 11 * i, 0, 1 if i < 3 else -1))
trial = punch(pin(9.6, 3), PINS, 1.17).cut(pin(3.1, 6, z=-1))

# Sculpted sprout. The stem fits in the socket, second leaf glued to the pad.
leaf = box(9, 12, 3, 0, 1, r=1.3).union(box(5, 15, 3, 0, 6, r=2))
leaf = leaf.union(
    curve([(0, 9), (-10, 10), (-19, 16), (-20, 21), (-16, 23), (-7, 21), (-1, 15)]).extrude(3)
)

bud = curve(
    [(-0.9, 10), (0, 18), (5, 25), (15, 31), (20, 31), (19, 23), (14, 16), (5, 10)]
).extrude(4.5)
bud = eased(bud, 2.8)
# Re-use the user's C05 torso and sole profile, relieve neck / ankle clearance.
with chdir(BUILD):
    original = runpy.run_path(str(HERE.parent / "Source/GroeniePirate.py"))
body, sole, boot = (original[key] for key in ("body", "sole", "boot"))
body = body.cut(box(45, 43, 7, 0, 24, -1, 5))
boot = boot.cut(box(43, 48, 20, 0, 4, -1, 5))

# Each row: print coordinates to the HOME frame (rotation about X, then Z).
parts = {}
placed = []


def register(name, part, material, link, xyz, angle=0, axis=X):
    shape = part.val()
    assert len(part.solids().vals()) == 1 and shape.isValid(), name
    if name not in parts:
        assert abs(shape.BoundingBox().zmin) < 1e-4, name
        # Absolute chordal tolerance keeps spline faces accurate even on long edges.
        ok = shape.exportStl(
            str(OUT / (name + ".stl")), tolerance=0.017, angularTolerance=0.072, relative=False
        )
        assert ok, name
        # Split integration at the spline knots. The default mass integrator can
        # drift by several percent on a periodic face with trimmed edges.
        properties = GProp_GProps()
        BRepGProp.VolumePropertiesGK_s(shape.wrapped, properties, 1e-8, False, True)
        parts[name] = round(properties.Mass() / 1000, 4)
        print(name, parts[name], flush=True)
    obj = part.rotate(ORIGIN, axis, angle) if angle else part
    obj = obj.translate(xyz)
    placed.append((obj.val(), [name, material, link, xyz, axis, angle]))


register("01_Hood", hood, "jade", "head", (0, 45, H), 90)
register("02_Rim", bezel, "jade", "head", (0, -57, H), 90)


# Front-down prints need the Y reversal in the actual file on the print bed.
# Only proper rigid transforms are allowed between bed and assembly.
def front(name, part, mat, link, xyz):
    register(name, part.mirror("XZ"), mat, link, xyz, -90)


front("03_Mask", face, "onyx", "head", (0, -57, H))
register("04_Eye", ring, "signal", "head", (-23, -57, 246), 90)
register("14_Patch", patch, "patch", "head", (0, -57, H), 90)
for i, side in enumerate(("L", "R")):
    front("15_Ear_" + side, ears[i], "jade", "head", (0, -55, H))
    register("16_Inset_" + side, tips[i], "lime", "head", (0, -55, H), 90)
register("17_Leaf", bud, "lime", "head", (0, -24, 294.5), 90)
register("05_Chest", body, "jade", "trunk", (0, 3, 160), 180)
for s, side in [(-1, "right"), (1, "left")]:
    register("06_Sole_x2", sole, "lime", side + "_foot", (s * 42.43, -6.26, 0))
    register("07_Shoe_x2", boot, "jade", side + "_foot", (s * 42.43, -6.26, 6.5))
register("08_Sprout", leaf, "jade", "head", (0, -21, 294.5), 90)
register("09_Carrier", carrier, "slate", "head", (37, J[1], J[2]), 120, (1, 1, 1))
register("10_JawArm", arm, "slate", "jaw", J, 120, (1, 1, 1))
front("11_Shutter", flap, "onyx", "jaw", (0, J[1] - 41.9, J[2] - 17))
front("12_RGBCap", rgbclip, "slate", "head", (-23, -39.4, 246))
front("13_ToFCap", tofclip, "slate", "head", (23, -54, 254))
for name, p in [("90_InsertGauge", coupon), ("91_HornGauge", trial)]:
    cq.exporters.export(p, str(OUT / (name + ".stl")), tolerance=0.02, angularTolerance=0.08)


# Check all printed shapes and the opening arc, before generating the STEP.
def overlap(a, b):
    aa, bb = a.BoundingBox(), b.BoundingBox()
    if any(
        getattr(aa, s + "max") < getattr(bb, s + "min") + 1e-5
        or getattr(bb, s + "max") < getattr(aa, s + "min") + 1e-5
        for s in "xyz"
    ):
        return 0
    return a.intersect(b).Volume()


assembly = cq.Assembly(name="Groenie_C09")
fail = []
for i, (p, row) in enumerate(placed):
    assembly.add(p, name=row[0] + "_" + str(i))
    print("Checking", row[0], flush=True)
    for q, r in placed[:i]:
        v = overlap(p, q)
        if v > 0.001:
            fail.append((row[0], r[0], round(v, 4)))
print("intersections", fail, flush=True)
for degree in range(1, 13):
    for a, r in placed:
        if r[2] != "jaw":
            continue
        moved = a.rotate(J, (41, J[1], J[2]), degree)
        for b, s in placed:
            if s[2] == "head":
                v = overlap(moved, b)
                if v > 0.001:
                    fail.append((degree, r[0], s[0], round(v, 3)))
print("sweep", fail[:15])
assert not fail
assembly.export(str(HERE / "GroenieC09.step"))
(HERE / "layout.json").write_text(
    json.dumps({"volume_cm3": parts, "home": [r for p, r in placed]}, indent=2) + "\n"
)
