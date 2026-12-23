"""HOME clearances against nominal hardware envelopes, in millimetres.

Uses the user-supplied references, with a 2.82 mm floor correction. The case
includes a horn and optional idler except for the cantilevered jaw. Does not
check cable runs, fasteners, stress, or continuous whole-body motion.
"""

import json
from pathlib import Path

import numpy as np
import trimesh as tm

p = Path(__file__).resolve().parent


def assembly():
    for name, _, link, xyz, axis, angle in json.loads((p / "layout.json").read_text())["home"]:
        m = tm.load_mesh(p / "STL" / (name + ".stl"))
        r = tm.transformations.rotation_matrix(np.radians(angle), axis)
        r[:3, 3] = xyz
        yield name, link, m.apply_transform(r)


def motor(t, R, *, idler=True):
    F = np.eye(4)
    F[:3, :3] = R
    F[:3, 3] = np.array(t) - [0, 0, 2.82]
    case = tm.creation.box(extents=[23, 20, 34]).apply_translation([0, 0, -7.5])
    hub = tm.creation.cylinder(radius=8, height=29 if idler else 26, sections=64).apply_transform(
        tm.transformations.rotation_matrix(np.pi / 2, [0, 1, 0])
    )
    if not idler:
        # Output at world +X (local -X). Leave the yaw side free for head roll.
        hub.apply_translation([-1.5, 0, 0])
    return case.union(hub).apply_transform(F)


def hw():
    for k, (t, R) in json.loads((p.parent / "Source/positions.json").read_text()).items():
        if k.startswith("xl330"):
            yield k, motor(t, R, idler=k != "xl330_pg_10")
    yield (
        "lens",
        tm.creation.cylinder(radius=10, height=17.2, sections=64)
        .apply_transform(tm.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
        .apply_translation([-23, -49.6, 246]),
    )
    for k, xyz, dims in [
        ("battery", (0, 33, 115.2), (70.6, 26, 38.4)),
        ("power", (0, 34, 140), (61, 30, 1.6)),
        ("compute", (0, 4, 266), (68, 42, 1.6)),
        ("cooling", (0, 3, 273.5), (29, 29, 12.9)),
        ("RGB", (-23, -40.2, 246), (24, 1.6, 24)),
        ("ToF", (23, -54.5, 254), (14, 1, 10)),
        ("ToF window", (23, -55.875, 254), (6.4, 1.75, 3)),
    ]:
        yield k, tm.creation.box(extents=dims).apply_translation(xyz)


def intersect(a, b):
    if (a.bounds[0] >= b.bounds[1]).any() or (b.bounds[0] >= a.bounds[1]).any():
        return 0
    shared = a.intersection(b)
    return abs(shared.volume) if len(shared.faces) else 0


def check():
    parts = list(assembly())
    hardware = list(hw())
    assert len(parts) == 21 and sum(k.startswith("xl330") for k, _ in hardware) == 15
    pivot = next(
        row[3]
        for row in json.loads((p / "layout.json").read_text())["home"]
        if row[0] == "10_JawArm"
    )
    failures = []
    for i, (name, a) in enumerate(hardware):
        for other, b in hardware[:i]:
            v = intersect(a, b)
            if v > 0.001:
                failures.append((0, name, other, round(v, 5)))
    for degree in range(13):
        transform = tm.transformations.rotation_matrix(np.radians(degree), [1, 0, 0], pivot)
        for name, link, mesh in parts:
            if degree and link != "jaw":
                continue
            moved = mesh.copy().apply_transform(transform) if degree else mesh
            for key, body in hardware:
                volume = intersect(moved, body)
                if volume > 0.001:
                    failures.append((degree, name, key, round(volume, 6)))
    if failures:
        raise ValueError(f"Overlap in mm³ {failures}")
    print(
        f"Clear in HOME ({len(parts)} prints × {len(hardware)} envelopes), jaw at 0..12° every 1°"
    )


def check_gaze():
    """Sample six controller poses. Include the head, neck motors and chest."""
    from itertools import combinations, product

    from groenie.firmware import EXPRESSIONS, Command
    from groenie.sim import Simulation

    sim = Simulation(visual=False)

    def frame(link):
        body = sim.data.body(link)
        matrix = np.eye(4)
        matrix[:3, :3] = body.xmat.reshape(3, 3)
        matrix[:3, 3] = body.xpos * 1000
        return matrix

    home = {name: np.linalg.inv(frame(name)) for name in ("head", "pan", "neck", "trunk", "jaw")}
    links = {
        "xl330_mg_6": "neck",
        "xl330_pg_7": "neck",
        "xl330_pg_8": "pan",
        "xl330_pg_9": "head",
        "xl330_pg_10": "head",
        "power": "trunk",
        "battery": "trunk",
    }
    pieces = [(key, link, part) for key, link, part in assembly() if link in home]
    for key, part in hw():
        if key.startswith("xl330") and key not in links:
            continue
        pieces.append((key, links.get(key, "head"), part))
    for yaw, pitch in product((-40, 0, 40), (-12, 12)):
        sim.reset()
        sim.set_command(Command("curious", yaw, pitch))
        sim.advance(140)
        transform = {link: frame(link) @ inv for link, inv in home.items()}
        moved = [
            (key, link, part.copy().apply_transform(transform[link])) for key, link, part in pieces
        ]
        for (name, link, a), (other, parent, b) in combinations(moved, 2):
            # The entire jaw range w.r.t. the head is checked independently.
            if link == parent or {link, parent} == {"head", "jaw"}:
                continue
            volume = intersect(a, b)
            if volume > 0.001:
                raise ValueError(f"{yaw=}, {pitch=}, {name} vs {other}, {volume:g} mm³")
        print(f"Clear at t=1.4 s, commanded gaze ({yaw}°, {pitch}°)")

    # The lower lip can catch the pitch motor during a nod. Sample the two
    # motors in the hood frame so the large shell mesh stays stationary.
    hood = next(part for key, _, part in pieces if key == "01_Hood")
    neck = [(name, part) for name, link, part in pieces if link == "neck"]
    head_home = np.linalg.inv(home["head"])
    samples = 0
    for yaw, pitch, expression in product((-40, 0, 40), (-12, 12), EXPRESSIONS):
        sim.reset()
        sim.set_command(Command(expression, yaw, pitch))
        for _ in range(10):
            sim.advance(20)
            relative = head_home @ np.linalg.inv(frame("head")) @ frame("neck") @ home["neck"]
            for name, part in neck:
                volume = intersect(hood, part.copy().apply_transform(relative))
                if volume > 0.001:
                    raise ValueError(
                        f"{expression} {yaw=} {pitch=} at {sim.data.time:.2f} s, hood vs {name}, {volume:g} mm³"
                    )
            samples += 1
    print(
        f"Clear hood vs {len(neck)} neck motors at {samples} samples across {len(EXPRESSIONS)} expressions"
    )


if __name__ == "__main__":
    check()
    check_gaze()
