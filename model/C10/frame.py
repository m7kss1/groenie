"""v01 unpowered fitting parts. Coordinates in millimetres in Groenie's HOME frame."""

import json
from pathlib import Path

import numpy as np
from manifold3d import Manifold as M

HERE = Path(__file__).parent
LAYOUT = json.loads((HERE.parent / "Source/positions.json").read_text())
AXES = {
    int(name.split("_")[-1]): (np.array(t) - [0, 0, 2.82], np.array(r))
    for name, (t, r) in LAYOUT.items()
    if name.startswith("xl330_")
}
# Joint output is on local -X. XL330 case screw centers span 16 by 30.
PLATE = 2.8
HORN_PADS = ((6, 0), (-6, 0), (0, 6), (0, -6))
PADS = [(a, b) for a in (-8, 8) for b in (-22.5, 7.5)]


def box(dims, center):
    return M.cube(dims, center=True).translate(center)


def tube(r, h, c):
    return M.cylinder(h, r, quality=48, center=True).translate(c)


def local(id, part):
    t, r = AXES[id]
    return part.transform(np.column_stack((r, t)))


def along_x(radius, length, x, y=0, z=0):
    return tube(radius, length, (0, 0, 0)).rotate((0, 90, 0)).translate((x, y, z))


def motor(i):
    return local(
        i,
        box((23, 20, 34), (0, 0, -7.5)) + along_x(8, 26 if i == 10 else 29, -1.5 if i == 10 else 0),
    )


def horn(i):
    return local(i, along_x(9.4, PLATE, -14.5 - PLATE / 2))


def drill_horn(part, i, spotface=False):
    holes = along_x(3.1, 8, -16)
    for y, z in HORN_PADS:
        holes += along_x(1.17, 8, -16, y, z)
        if spotface:
            # The sloping shin and foot webs would tilt a washer. Leave the disc intact.
            holes += along_x(2.25, 4, -14.5 - PLATE - 2, y, z)
    return part - local(i, holes)


def flange(i, side=1):
    return local(i, box((PLATE, 21, 35), (side * (11.5 + PLATE / 2), 0, -7.5)))


def drill_case(part, i, side=1, flush=False):
    holes = along_x(8.35, 6, side * 13)
    for y, z in PADS:
        holes += along_x(1.17, 6, side * 13, y, z)
        if flush:
            holes += along_x(2.15, 2, side * 13.8, y, z)
    return part - local(i, holes)


def frame():
    # Bridge the two vertical yaw housings. Forward rib carries the neck output.
    base = M.batch_hull([flange(i, -1) for i in (0, 1)])
    base += box((44, 8, 2.8), (0, -18.5, 115.78))
    base += box((PLATE, 11, 30), (15.9, -22.75, 130))
    base += box((PLATE, 12, 16), (15.9, -25, 141))
    base += horn(6)
    # Rear mezzanine for a USB-tethered OpenRB-150 on an insulating pad.
    # Extend the yaw deck sideways for two M3 shell fasteners.
    for sign in (-1, 1):
        x = 34 * sign
        base += box((14, 11, PLATE), (sign * 31, 9, 115.78))
        base += tube(4.5, 42.5, (x, 9, 136.55))
        base += box((5, 21, 4), (sign * 34, 19, 123.8))
        base -= tube(2.05, 9, (x, 9, 154.6))
    base += box((73, 28, 2.4), (0, 34, 124.6))
    for sign in (-1, 1):
        for y in (22.5, 45.5):
            base -= box((4, 1.9, 6), (sign * 21, y, 124.6))
    for i in (0, 1):
        base = drill_case(base, i, -1, True)
    yield "20_Pelvis", "trunk", drill_horn(base, 6)
    for side, sign, yaw, roll, pitch, knee, ankle in [
        ("left", 1, 0, 2, 4, 3, 5),
        ("right", -1, 1, 11, 13, 12, 14),
    ]:
        suffix = side[0].upper()
        # The yaw output turns the entire roll housing.
        cap = horn(yaw) + local(roll, box((26.8, 21, 2.4), (0, 0, 10.8)))
        cap += local(roll, box((20, 16, 2.8), (0, 0, 11.65)))
        cap += flange(roll, -1)
        cap = drill_case(drill_horn(cap, yaw), roll, -1, True)
        # Leave a 3 mm shoulder. Flush horn screws must clear the roll housing.
        for y, z in HORN_PADS:
            cap -= local(yaw, along_x(2.2, 2.4, -18.7, y, z))
        yield "21_Yaw_" + suffix, side + "_yaw", cap
        hip = horn(roll) + horn(pitch)
        hip += box((22, PLATE, 16), (sign * 28, -23.14386, 99.68))
        hip += M.batch_hull([horn(pitch), horn(pitch).translate((0, -15, 0))])
        hip = drill_horn(drill_horn(hip, roll), pitch)
        yield "22_Hip_" + suffix, side + "_hip", hip
        thigh = M.batch_hull([flange(pitch), flange(knee)])
        yield "23_Thigh_" + suffix, side + "_thigh", drill_case(drill_case(thigh, pitch), knee)
        # A stepped rail goes from the knee horn to the idler side of the ankle.
        shin = flange(ankle) + M.batch_hull(
            [horn(knee), local(ankle, box((PLATE, 14, 3), (12.9, 0, -22.5)))]
        )
        shin = drill_case(drill_horn(shin, knee, spotface=True), ankle) - motor(ankle)
        yield "24_Shin_" + suffix, side + "_shin", shin
        # Bonding pad on the top surface of the C09 TPU sole.
        shoe = horn(ankle) + box((3, 17, 14), (sign * 60, -1.26, 15))
        shoe += box((36, 41, 2.6), (sign * 43.2, -2.26, 7.8))
        yield "25_Foot_" + suffix, side + "_foot", drill_horn(shoe, ankle, spotface=True)
    neck = M.batch_hull([flange(6), flange(7)])
    yield "26_Neck", "neck", drill_case(drill_case(neck, 6), 7)
    tilt = horn(7) + horn(8)
    tilt += box((PLATE, 16, 19), (15.9, -10.04, 205.9))
    tilt += box((18, 16, PLATE), (7.7, -10.04, 214.08))
    yield "27_Tilt", "tilt", drill_horn(drill_horn(tilt, 7), 8)
    pan = flange(8) + horn(9).translate((0, -0.25, 0))
    pan += box((16, 12, PLATE), (-0.1, 1.4, 242.88158))
    pan += local(9, box((PLATE, 14, 16), (-16.15, 7, 0)))
    yield "28_Pan", "pan", drill_horn(drill_case(pan, 8), 9)


def chest(existing):
    cover = existing
    for sign in (-1, 1):
        cover -= tube(1.7, 6, (sign * 34, 9, 159))
    # USB-C access on right and a strain relief slot for the tether at the rear.
    cover -= box((23, 17, 13), (45, 34, 134))
    cover -= box((24, 12, 13), (0, 52, 141))
    return cover
