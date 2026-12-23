"""Alternate C09 face for a 12-pixel eye, XIAO camera and Pololu 3417."""

from .frame import box, tube


def ypin(x, y, z, r, h):
    return tube(r, h, (0, 0, 0)).rotate((90, 0, 0)).translate((x, y, z))


def lens(r, h, y):
    return ypin(-23, y, 246, r, h)


def optics(parts):
    # The two original shelves were based on placeholder board footprints.
    mask = parts["03_Mask"] - box((120, 40, 65), (0, -35, 241))
    mask -= box((12, 8.0, 12), (23, -56, 254))
    mask -= box((4.8, 6, 6), (-38, -56, 246))
    # Camera cassette with tape slots. Keep both short edges open to pass USB.
    tray = box((25, 2.4, 34), (-23, -39.8, 246))
    for sign in (-1, 1):
        z = 246 + sign * 14
        mask += ypin(-23, -48.25, z, 3.0, 14.5)
        mask -= ypin(-23, -44, z, 0.85, 7)
        tray -= ypin(-23, -39.8, z, 1.18, 5)
        tray -= box((16, 6, 1.6), (-23, -39.8, 246 + sign * 10))
    # Pololu top view. Sensor center is 7.6 mm from the left edge.
    # Seat the PCB at Y=-52.5 leaving 2.5 mm for the front components.
    clamp = box((28, 2.2, 22), (23, -50.38, 254))
    clamp -= box((13.7, 5, 16.3), (21.75, -50, 254.1))
    for sign in (-1, 1):
        x = 23 + sign * 11
        mask += ypin(x, -53.3, 254, 2.7, 3.64)
        mask -= ypin(x, -54, 254, 1.17, 10)
        clamp -= ypin(x, -50, 254, 1.17, 9)
        z = 254.1 + sign * 8.4
        mask += box((13, 2.7, 1.2), (21.75, -53.85, z))
    for x in (12, 34):
        mask -= ypin(x, -54, 254, 1.17, 10)
    patch = parts["14_Patch"] - box((17.4, 16, 13.4), (23, -58, 254))
    patch -= lens(20.3, 16, -59)
    # Front diffuser prints face-down. Use the actual electronics to index cable exit.
    eye = lens(20, 9.3, -61.65) - lens(18.9, 9, -60.65) - lens(10.65, 13, -61)
    eye += lens(11.25, 8.6, -61.7) - lens(10.65, 11, -61.7)
    return {
        "30_Mask": mask,
        "31_Camera": tray,
        "32_Depth": clamp,
        "33_Patch": patch,
        "34_Diffuser": eye,
    }


def envelopes():
    yield "ring", lens(18.4, 6.7, -61.35) - lens(11.65, 8, -61.35)
    yield "camera stack", box((21, 13.2, 17.8), (-23, -47.6, 246))
    yield "lens", lens(4, 4, -56.2)
    yield "depth", box((12.7, 1.02, 17.8), (21.75, -51.99, 254.1))
    yield "depth package", box((6.4, 1.6, 3), (23, -53.3, 254))
