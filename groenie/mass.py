"""Estimate shell-link inertias in HOME, independently of the contact primitives."""

from collections import defaultdict

import mujoco as mj
import numpy as np
import trimesh

from .model import GLB, PHYSICS, TO_WORLD, body_for

# Effective printed density, including voids, in kg/m³. Replace with weighed parts.
DENSITY = 1000
# Mock hardware budgets: mass (g), center and envelope (mm) in Blender HOME axes.
# The limb links in the XML already carry the leg and neck servos. The jaw motor is stationary in the head.
BUDGET = {
    "head": [
        (18, (-7.6, 22.15, 230.08), (34, 23, 20)),  # roll
        (20, (0, 4, 266), (68, 42, 1.6)),  # compute
        (16, (0, 3, 273.5), (29, 29, 13)),  # cooling
        (18, (25.5, -17.54, 233.18), (23, 34, 20)),  # jaw
        (12, (-23, -48, 246), (24, 18, 24)),  # RGB
        (5, (23, -55, 254), (14, 8, 10)),  # ToF
        (15, (0, 0, 227), (96, 65, 50)),  # supports and cabling
    ],
    "jaw": [(1.0, (41, -21, 228), (5, 42, 18))],  # screws
    "trunk": [
        (112, (0, 33, 115.2), (70.6, 26, 38.4)),  # battery
        (18, (0, 34, 140), (61, 30, 2)),  # power
        (36, (0, 0, 128.7), (56, 34, 26)),  # yaw pair
        (32, (0, 0, 119), (80, 52, 23)),  # chassis
    ],
    "left_foot": [(8, (42.43, -1.3, 10.1), (36.55, 41, 7.1))],
    "right_foot": [(8, (-42.43, -1.3, 10.1), (36.55, 41, 7.1))],
}


def estimate():
    scene = trimesh.load_scene(GLB, process=False)
    transform = np.eye(4)
    transform[:3, :3] = TO_WORLD
    links = defaultdict(list)
    for node in scene.graph.nodes_geometry:
        if not node[:2].isdigit():
            continue
        placement, key = scene.graph[node]
        mesh = scene.geometry[key].copy().apply_transform(transform @ placement)
        link = body_for(node, scene.graph.transforms.parents, mesh.center_mass)
        mesh.density = DENSITY
        links[link].append(mesh)

    model = mj.MjModel.from_xml_path(str(PHYSICS))
    home = mj.MjData(model)
    mj.mj_forward(model, home)
    for link, items in BUDGET.items():
        parts = links[link]
        for grams, center, size in items:
            box = trimesh.creation.box(extents=np.array(size) / 1000)
            box.apply_translation(np.array(center) / 1000)
            box.density = grams / (1000 * box.volume)
            parts.append(box)
        mass = sum(p.mass for p in parts)
        com = sum(p.mass * p.center_mass for p in parts) / mass
        inertia = np.zeros((3, 3))
        for p in parts:
            d = p.center_mass - com
            inertia += p.moment_inertia + p.mass * ((d @ d) * np.eye(3) - np.outer(d, d))
        yield link, mass, com - home.body(link).xpos, inertia


if __name__ == "__main__":
    for name, mass, pos, tensor in estimate():
        xyz = " ".join(f"{x:.8g}" for x in pos)
        values = tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]
        full = " ".join(f"{x:.8g}" for x in values)
        print(f'<!-- {name} -->\n<inertial pos="{xyz}" mass="{mass:.8g}" fullinertia="{full}"/>')
