"""C08 shells and jaw in millimetres. Export from the print orientation into HOME."""

import json
import math
import runpy
from contextlib import chdir
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
OUT = HERE / "STL"
BUILD = HERE.parents[1] / "build/c08"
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
BOLTS = [(s * 57, t * 20) for s in (-1, 1) for t in (-1, 1)]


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


# Rear down. Open U-shaped neck pass-through. Four ramps support front inserts.
hood = box(140, 92, 100, r=34).faces("<Z").edges().chamfer(3)
hood = hood.cut(box(136.4, 88.4, 102, z=2, r=32.2).faces("<Z").edges().chamfer(2.4))
hood = hood.cut(box(53, 18, 80, 0, -46, 27))
for x, y in BOLTS:
    sign = 1 if x > 0 else -1
    section = [(sign * a, b) for a, b in [(67, 72), (67, 100), (51.8, 100), (51.8, 88)]]
    ramp = cq.Workplane("XZ", origin=(0, y + 5, 0)).polyline(section).close().extrude(10)
    # Trim the ramp at the rounded outside wall.
    hood = hood.union(ramp.intersect(box(140, 92, 100, r=34)))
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
hood = hood.cut(box(9.6, 8, 3.8, 0, 45, 65.6))
# Continuous removable face. Front-down. Two equal light pipes, separate optical apertures.
face = box(128, 78, 2, r=26)
face = punch(face, BOLTS, 1.7)
face = face.cut(pin(10.65, 6, -23, 9, -1))
face = face.cut(box(12, 6.6, 6, 23, 9, -1, 2.9))
# Lower half ellipse under the nose, viewed through the fixed face.
smile = XY.moveTo(-10, -16).lineTo(10, -16).threePointArc((0, -25), (-10, -16)).close().extrude(5)
face = face.cut(smile)
# RGB PCB shelf at 16 mm behind front, ToF board at 2 mm. Two printed straps.
# Each board slides in axially and is trapped around its edges. No assumed PCB holes.
for c, w, h, height in [(-23, 24, 24, 16), (23, 14, 10, 2)]:
    dx = w / 2 + 4
    for s in (-1, 1):
        x = c + dx * s
        # The clamp screws enter printed pilot holes outside the board perimeter.
        boss = box(7, 8, height + (1.6 if c < 0 else 1), x, 9, 0, 1)
        if height > 2:
            boss = boss.union(box(4, h + 4, height, c + s * (w / 2 - 0.75), 9))
            boss = boss.cut(pin(10.65, 20, c, 9, -1))
        face = face.union(boss)
        face = face.cut(pin(0.85, 7, x, 9, max(1, height - 4.8)))
    for s in (-1, 1):
        face = face.union(box(w + 2, 1.8, height + 1.2, c, 9 + s * (h / 2 + 1.25), 0, 0.6))
# the ToF strap uses through holes and front-accessible screw heads
face = punch(face, [(12, 9), (34, 9)], 1.15)
bezel = box(140, 92, 3.2, r=34)
for s in (-1, 1):
    ear = (
        XY.polyline([(s * x, y) for x, y in [(15, 34), (55, 72), (66, 12), (37, 4)]])
        .close()
        .extrude(3.2)
    )
    ear = ear.edges("|Z").fillet(6)
    bezel = bezel.union(ear)
bezel = bezel.cut(box(108, 66, 8, z=-1, r=22)).clean()
bezel = punch(bezel, BOLTS, 1.7)
# The outer ring of each eye is an adhesive-backed, flat diffuser.
ring = pin(16.7, 1.6).cut(pin(12.8, 4, z=-1)).faces(">Z").edges().chamfer(0.45)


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
# Small glued sprout with a rectangular tab.
leaf = box(9, 12, 3, 0, 2, r=1.2)
leaf = leaf.union(box(17, 2.8, 3, 0, 1.4, r=1))
for s, x, y, L in [(-1, -8, 12, 12), (1, 9, 15, 15)]:
    leaf = leaf.union(XY.ellipse(L, 5.9).extrude(3).rotate(ORIGIN, Z, s * 42).translate((x, y, 0)))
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
        cq.exporters.export(
            part, str(OUT / (name + ".stl")), tolerance=0.025, angularTolerance=0.082
        )
        parts[name] = round(shape.Volume() / 1000, 4)
        print(name, parts[name], flush=True)
    obj = part.rotate(ORIGIN, axis, angle) if angle else part
    obj = obj.translate(xyz)
    placed.append((obj.val(), [name, material, link, xyz, axis, angle]))


register("01_Hood", hood, "jade", "head", (0, 45, H), 90)
register("02_Ears", bezel, "jade", "head", (0, -57, H), 90)


# Front-down prints need the Y reversal in the actual file on the print bed.
# Only proper rigid transforms are allowed between bed and assembly.
def front(name, part, mat, link, xyz):
    register(name, part.mirror("XZ"), mat, link, xyz, -90)


front("03_Mask", face, "onyx", "head", (0, -57, H))
for x in (-23, 23):
    register("04_Eye_x2", ring, "signal", "head", (x, -57, 246), 90)
register("05_Chest", body, "jade", "trunk", (0, 3, 160), 180)
for s, side in [(-1, "right"), (1, "left")]:
    register("06_Sole_x2", sole, "lime", side + "_foot", (s * 42.43, -6.26, 0))
    register("07_Shoe_x2", boot, "jade", side + "_foot", (s * 42.43, -6.26, 6.5))
register("08_Sprout", leaf, "lime", "head", (0, -21, 283), 90)
register("09_Carrier", carrier, "slate", "head", (37, J[1], J[2]), 120, (1, 1, 1))
register("10_JawArm", arm, "slate", "jaw", J, 120, (1, 1, 1))
front("11_Shutter", flap, "onyx", "jaw", (0, J[1] - 41.9, J[2] - 17))
front("12_RGBCap", rgbclip, "slate", "head", (-23, -39.4, 246))
front("13_ToFCap", tofclip, "slate", "head", (23, -54, 246))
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


assembly = cq.Assembly(name="Groenie_C08")
fail = []
for i, (p, row) in enumerate(placed):
    assembly.add(p, name=row[0] + "_" + str(i))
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
assembly.export(str(HERE / "GroenieC08.step"))
(HERE / "layout.json").write_text(
    json.dumps({"volume_cm3": parts, "home": [r for p, r in placed]}, indent=2) + "\n"
)
