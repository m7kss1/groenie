"""Rig the supplied neutral Blender export directly onto the MuJoCo HOME frames."""

from collections import defaultdict

import mujoco as mj
import numpy as np

from . import ROOT

PHYSICS = ROOT / "model/mujoco/groenie.xml"
GLB = ROOT / "model/C09/GroenieC09.glb"
# glTF Y up, Blender Z up, the robot looks down -Y.
TO_WORLD = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
SERVO_BODY = {
    "Neck pitch": "neck",
    "Head pitch": "neck",
    "Head yaw": "pan",
    "Head roll": "head",
    "Jaw": "head",
}


def body_for(node, parents, center):
    """Use Blender's hierarchy for assemblies and the HOME location for loose links."""
    parent = parents[node]
    if parent.startswith("Link / "):
        return parent.removeprefix("Link / ")
    side = "left" if center[0] > 0 else "right"
    if parent.startswith("XL330 | "):
        servo = parent.split(" | ")[1]
        if servo in SERVO_BODY:
            return SERVO_BODY[servo]
        joint = servo[2:]
        if joint == "hip yaw":
            return "trunk"
        return (
            side
            + "_"
            + {"hip roll": "yaw", "hip pitch": "thigh", "knee": "thigh", "ankle": "shin"}[joint]
        )
    while parent in parents:
        if parent == "Head pivot":
            return "head"
        parent = parents[parent]
    if node.startswith(("06 |", "07 |", "Frame | boot")):
        return side + "_foot"
    if node.startswith("Neck |"):
        return "neck"
    if node.startswith("Head |"):
        return "tilt"
    if node.startswith(("Frame |", "Leg |", "Strap |")):
        x, _, z = np.abs(center) * 1000
        if z > 140:
            return "neck"
        if z < 22:
            return side + "_foot"
        if x < 33 and z > 90:
            return side + "_hip"
        if z < 60 or node.startswith("Frame | lower"):
            return side + "_shin"
        return side + "_thigh"
    return "trunk"


def build_model(*, visual=True, calibration=True, physics=PHYSICS):
    spec = physics if isinstance(physics, mj.MjSpec) else mj.MjSpec.from_file(str(physics))
    if not calibration:
        # Clear the optical test targets from the walking lane, including their collisions.
        for geom in list(spec.worldbody.geoms):
            if geom.group == 1:
                spec.delete(geom)
    base = spec.compile()
    if not visual:
        return base

    import trimesh

    home = mj.MjData(base)
    mj.mj_forward(base, home)
    scene = trimesh.load_scene(GLB, process=False)
    groups = defaultdict(list)
    for node in scene.graph.nodes_geometry:
        transform, key = scene.graph[node]
        mesh = scene.geometry[key]
        linear = TO_WORLD @ transform[:3, :3]
        vertices = mesh.vertices @ linear.T + TO_WORLD @ transform[:3, 3]
        body = body_for(node, scene.graph.transforms.parents, vertices.mean(axis=0))
        vertices -= home.body(body).xpos
        normals = mesh.vertex_normals @ np.linalg.inv(linear)
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
        # Respect mirrored parts in a user-edited GLB.
        faces = mesh.faces[:, ::-1] if np.linalg.det(linear) < 0 else mesh.faces
        material = mesh.visual.material
        label = material.name
        # Tag removable exterior parts for the browser cutaway. Interior fixtures
        # stay visible even when their material matches a shell.
        if label == "Signal":
            label = "signal"
        elif node.startswith(
            (
                "01_",
                "02_",
                "03_",
                "05_",
                "06_",
                "07_",
                "08_",
                "14_",
                "15_",
                "16_",
                "17_",
                "Ear inlay",
                "Whisker",
                "Cheek",
                "Brow",
                "Nose",
                "Smile",
                "Crossed tools",
                "ClickHouse |",
                "Catchlight",
                "Pan screw",
                "Socket",
            )
        ):
            label = "shell_" + label
        groups[body, label].append((vertices, normals, faces, material))

    # One visual per link and finish, independent of collision and inertia.
    for index, ((link, label), parts) in enumerate(groups.items()):
        vertices, normals, faces, materials = zip(*parts)
        offsets = np.cumsum([0] + [len(v) for v in vertices[:-1]])
        triangles = np.concatenate([f + offset for f, offset in zip(faces, offsets)]).ravel()
        name = f"{link}_{label}_{index}"
        spec.add_mesh(
            name=name,
            uservert=np.concatenate(vertices).ravel(),
            usernormal=np.concatenate(normals).ravel(),
            userface=triangles,
            userfacenormal=triangles,
            inertia=mj.mjtMeshInertia.mjMESH_INERTIA_SHELL,
        )
        color = (materials[0].baseColorFactor[:3] / 255.0) ** (1 / 2.2)
        finish = (
            {"material": "signal", "rgba": [0.5, 0.5, 0.5, 1]}
            if label == "signal"
            else {"rgba": [*color, 1]}
        )
        spec.body(link).add_geom(
            name=name,
            type=mj.mjtGeom.mjGEOM_MESH,
            meshname=name,
            group=2,
            contype=0,
            conaffinity=0,
            mass=0,
            **finish,
        )
    return spec.compile()
