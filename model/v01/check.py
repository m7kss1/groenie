"""Check moving v01 frame against other links and the shell."""

import json
from collections import Counter

import manifold3d as md
import mujoco as mj
import numpy as np
import trimesh as tm

from groenie import ROOT
from groenie.firmware import Command
from groenie.model import PROFILE
from groenie.sim import bench_sim
from groenie.walking import Gait, trial

from .face import envelopes, optics
from .fasteners import fasteners
from .frame import box, chest, frame, motor
from .loom import measure

MOTORS = [
    "trunk",
    "trunk",
    "left_yaw",
    "left_thigh",
    "left_thigh",
    "left_shin",
    "neck",
    "neck",
    "pan",
    "head",
    "head",
    "right_yaw",
    "right_thigh",
    "right_thigh",
    "right_shin",
]


def solid(mesh):
    part = md.Manifold(md.Mesh(np.array(mesh.vertices, dtype="f"), np.array(mesh.faces, dtype="I")))
    assert part.status() == md.Error.NoError and not part.is_empty()
    return part


def matrix(sim, name):
    body = sim.data.body(name)
    m = np.eye(4)
    m[:3, :3] = body.xmat.reshape(3, 3)
    m[:3, 3] = body.xpos * 1000
    return m


def samples(sim):
    links = set(MOTORS) | {link for _, link, _ in frame()} | {"left_foot", "right_foot", "jaw"}
    home = {k: np.linalg.inv(matrix(sim, k)) for k in links}
    poses = []

    def capture(name):
        poses.append((name, {link: matrix(sim, link) @ home[link] for link in links}))

    capture("home")

    def walking(tick, sim, feet, steps):
        if tick % 8 == 0:
            capture("walk" + str(tick))

    # Kinematic jaw sweep on the fixture, independent of the walking rollout.
    for angle in range(1, 13):
        sim.data.joint("mouth").qpos[0] = np.deg2rad(angle)
        mj.mj_forward(sim.model, sim.data)
        capture("jaw" + str(angle))
    trial(sim, Gait.load(PROFILE), 4, walking)
    for yaw in [-40, 0, 40]:
        for pitch in [-12, 12]:
            sim.reset()
            sim.set_command(Command("curious", yaw, pitch))
            sim.advance(140)
            capture(f"gaze{yaw}/{pitch}")
    return poses


def shell_parts():
    folder = ROOT / "model/shell"
    for name, _, link, xyz, axis, angle in json.loads((folder / "layout.json").read_text())["home"]:
        mesh = tm.load_mesh(folder / "STL" / (name + ".stl"))
        matrix = tm.transformations.rotation_matrix(np.radians(angle), axis)
        matrix[:3, 3] = xyz
        yield name, link, solid(mesh.apply_transform(matrix))


def contents():
    shell = list(shell_parts())
    by_name = {name: part for name, _, part in shell}
    yield from frame()
    yield "29_Chest", "trunk", chest(by_name["05_Chest"])
    for k, m in optics(by_name).items():
        yield k, "head", m
    for k, l, m in shell:
        if not k.startswith(("03", "05", "14")):
            yield k, l, m


def devices():
    for i, link in enumerate(MOTORS):
        yield f"motor{i}", link, motor(i)
    for k, m in envelopes():
        yield k, "head", m
    yield "OpenRB", "trunk", box((66, 25, 17), (0, 34, 135))


def sight_lines(parts):
    # Circular pupil at the center of the reserved lens. Check the corners too.
    tested = 0
    for name, x, y, z, sx, sy in [
        ("camera", -23, -58.2, 246, np.tan(np.deg2rad(42.5)), np.tan(np.deg2rad(42.5)) * 9 / 16),
        ("depth", 23, -54.1, 254, np.tan(np.deg2rad(28.8)), np.tan(np.deg2rad(28.8))),
    ]:
        for u in np.linspace(-sx, sx, 33):
            for v in np.linspace(-sy, sy, 19):
                for key, _, part in parts:
                    if key.startswith(("30", "33", "34", "02_", "01_")) and part.ray_cast(
                        (x, y, z), (x + 30 * u, y - 30, z + 30 * v)
                    ):
                        raise ValueError(f"{name} obstructed by {key} at {u},{v}")
                tested += 1
    print(f"Clear optical samples {tested} from nominal lens centers.")


def check():
    parts = list(contents())
    n = len(parts)
    parts.extend(devices())
    for name, _, part in parts:
        assert part.status() == md.Error.NoError and len(part.decompose()) == 1, name
    sight_lines(parts)
    device_count = len(parts) - n
    heads = list(fasteners(parts))
    assert len(heads) == 120
    parts.extend(heads)
    poses = samples(bench_sim())
    measure(poses, MOTORS)
    errors = Counter()
    for pose, mats in poses:
        moved = [(k, l, m.transform(mats[l][:3, :])) for k, l, m in parts]
        bounds = np.array([p.bounding_box() for _, _, p in moved])
        for i, (name, link, part) in enumerate(moved):
            possible = np.where(
                (bounds[:, 3:] > bounds[i, :3] + 1e-4).all(axis=1)
                & (bounds[:, :3] < bounds[i, 3:] - 1e-4).all(axis=1)
            )[0]
            for j in possible:
                other, node, b = moved[j]
                if j <= i or (pose != "home" and link == node):
                    continue
                volume = (part ^ b).volume()
                if volume > 0.001:
                    key = name, other
                    if volume > errors[key]:
                        if not errors[key]:
                            print("interference", pose, name, other, round(volume, 4), flush=True)
                        errors[key] = volume
    if errors:
        raise ValueError(dict(errors))
    print(
        f"Clear at {len(poses)} poses across {n} printed pieces and {device_count} devices and {len(heads)} screw heads."
    )


if __name__ == "__main__":
    check()
