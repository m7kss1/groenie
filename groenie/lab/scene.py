"""Embedded glTF assets: a static floor and one moving model per physical link."""

from collections import defaultdict
from functools import cache, lru_cache

import numpy as np
import trimesh
from foxglove.messages import (
    Color,
    CubePrimitive,
    CylinderPrimitive,
    ModelPrimitive,
    Pose,
    Quaternion,
    SceneEntity,
    SceneEntityDeletion,
    SceneEntityDeletionType,
    SceneUpdate,
    SpherePrimitive,
    Vector3,
)

from ..c10 import bench_sim
from ..stream import link_meshes
from .office import FLOOR, Part, office, rgb
from .vision import SAMPLE_COLOR, props


def glb(parts):
    vertices, faces, normals, colors = [], [], [], []
    offset = 0
    for xyz, normal, indices, color in parts:
        vertices.append(xyz)
        normals.append(normal)
        faces.append(indices + offset)
        # glTF vertex colors are linear. Source swatches are in display space.
        colors.append(np.tile(np.rint(255 * np.power(color, 2.2)).astype(np.uint8), (len(xyz), 1)))
        offset += len(xyz)
    mesh = trimesh.Trimesh(
        vertices=np.vstack(vertices),
        faces=np.vstack(faces),
        vertex_normals=np.vstack(normals),
        vertex_colors=np.vstack(colors),
        process=False,
    )
    # MuJoCo Z up -> glTF Y up.
    mesh.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))

    def matte(tree):
        tree["materials"] = [
            {"pbrMetallicRoughness": {"metallicFactor": 0, "roughnessFactor": 0.85}}
        ]
        tree["meshes"][0]["primitives"][0]["material"] = 0

    return trimesh.exchange.gltf.export_glb(mesh, include_normals=True, tree_postprocessor=matte)


@lru_cache(maxsize=4)
def room_glb(seed=None):
    parts = []
    floor = Part("box", (0, 0, -0.045), (4.08, 3.08, 0.045), FLOOR)
    for p in (floor, *office(seed)):
        if p.shape == "box":
            obj = trimesh.creation.box(extents=2 * np.asarray(p.size))
        else:
            obj = trimesh.creation.cylinder(radius=p.size[0], height=2 * p.size[1], sections=20)
        obj.apply_transform(trimesh.transformations.rotation_matrix(p.yaw, [0, 0, 1]))
        obj.apply_translation(p.pos)
        obj.unmerge_vertices()
        parts.append(
            (obj.vertices, np.repeat(obj.face_normals, 3, axis=0), obj.faces, rgb(p.color))
        )
    return glb(parts)


@cache
def robot_glbs():
    model = bench_sim(visual=True).model
    parts = defaultdict(list)
    for i, xyz, normals, faces in link_meshes(model, stl=True):
        frame = model.body(model.geom_bodyid[i]).name
        color = model.geom_rgba[i, :3]
        if model.geom_matid[i] == model.material("signal").id:
            frame = "signal"
            color = model.material("signal").rgba[:3]
        parts[frame].append((xyz, normals, faces, color))
    return {name: glb(meshes) for name, meshes in parts.items()}


def link_frame(name):
    return "head" if name == "signal" else name


def scene(stamp, mode, sample_color=SAMPLE_COLOR, seed=None):
    objects = []
    for obj in props(mode, seed):
        r, g, b = rgb(sample_color if obj.name == "sample" else obj.color)
        x, y, z = obj.dimensions
        primitive = {
            "sphere": SpherePrimitive,
            "box": CubePrimitive,
            "cylinder": CylinderPrimitive,
        }[obj.shape](
            pose=Pose(orientation=Quaternion(w=1)),
            size=Vector3(x=x, y=y, z=z),
            color=Color(r=r, g=g, b=b, a=1),
            **({"top_scale": 1.0, "bottom_scale": 1.0} if obj.shape == "cylinder" else {}),
        )
        objects.append(
            SceneEntity(
                id=obj.name,
                frame_id=obj.name,
                frame_locked=True,
                timestamp=stamp,
                spheres=[primitive] if obj.shape == "sphere" else [],
                cubes=[primitive] if obj.shape == "box" else [],
                cylinders=[primitive] if obj.shape == "cylinder" else [],
            )
        )
    return SceneUpdate(
        deletions=[SceneEntityDeletion(timestamp=stamp, type=SceneEntityDeletionType.All)],
        entities=[
            SceneEntity(
                id=name,
                timestamp=stamp,
                frame_id=link_frame(name),
                frame_locked=True,
                models=[
                    ModelPrimitive(
                        pose=Pose(orientation=Quaternion(w=1)),
                        scale=Vector3(x=1, y=1, z=1),
                        media_type="model/gltf-binary",
                        data=data,
                    )
                ],
            )
            for name, data in {"world": room_glb(seed), **robot_glbs()}.items()
        ]
        + objects,
    )


def trail(points, stamp):
    """Ground-truth trace for evaluation only."""
    from foxglove.messages import Color, LinePrimitive, LinePrimitiveLineType, Point3

    return SceneUpdate(
        entities=[
            SceneEntity(
                id="path",
                timestamp=stamp,
                frame_id="world",
                frame_locked=True,
                lines=[
                    LinePrimitive(
                        type=LinePrimitiveLineType.LineStrip,
                        pose=Pose(orientation=Quaternion(w=1)),
                        points=[Point3(x=x, y=y, z=0.004) for x, y in points],
                        thickness=0.016,
                        color=Color(r=0.98, g=0.31, b=0.10, a=1),
                    )
                ],
            )
        ]
    )
