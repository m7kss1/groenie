"""The browser renders the same rigid links as MuJoCo, with no local dynamics."""

import gzip
import json
import struct

import meshoptimizer
import mujoco as mj
import numpy as np


def simplify(xyz, normals, faces):
    """Weld CAD seams for decimation, then restore the best normal for each corner."""
    positions, mapping, counts = np.unique(
        np.round(xyz, 6), axis=0, return_inverse=True, return_counts=True
    )
    indices = mapping[faces].astype(np.uint32).ravel()
    result = np.empty_like(indices)
    used = meshoptimizer.simplify(
        result,
        indices,
        positions.astype(np.float32),
        target_index_count=max(36, int(len(indices) * 0.21)),
        target_error=0.00016,
        options=meshoptimizer.SIMPLIFY_ERROR_ABSOLUTE,
    )
    reduced = result[:used].reshape(-1, 3)
    a, b, c = positions[reduced].transpose(1, 0, 2)
    face_normals = np.cross(b - a, c - a)
    order = np.argsort(mapping)
    start = np.cumsum(counts) - counts
    corners = order[start[reduced]]
    score = np.einsum("ijk,ik->ij", normals[corners], face_normals)
    for k in range(1, max(counts)):
        rows, cols = np.nonzero(counts[reduced] > k)
        alternatives = order[start[reduced[rows, cols]] + k]
        dots = np.einsum("ij,ij->i", normals[alternatives], face_normals[rows])
        keep = dots > score[rows, cols]
        corners[rows[keep], cols[keep]] = alternatives[keep]
        score[rows[keep], cols[keep]] = dots[keep]
    keep, new_faces = np.unique(corners, return_inverse=True)
    return xyz[keep], normals[keep], new_faces.reshape(-1, 3)


def stl_normals(xyz, faces):
    """Split sharp corners on STL parts which have no authored vertex normals."""

    def unit(v):
        return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-14)

    a, b, c = xyz[faces].transpose(1, 0, 2)
    flat = unit(np.cross(b - a, c - a))
    accum = np.zeros_like(xyz)
    np.add.at(accum, faces, flat[:, None, :])
    smooth = unit(accum)[faces]
    aligned = np.sum(smooth * flat[:, None, :], axis=2, keepdims=True) > 0.89
    corners = np.where(aligned, smooth, flat[:, None, :]).reshape(-1, 3)
    keys = np.column_stack((faces.ravel(), np.rint(corners * 127).astype(int)))
    _, keep, indices = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    return xyz[faces.ravel()[keep]], corners[keep], indices.reshape(-1, 3)


def link_meshes(model, *, stl=False):
    """Yield the same link-local CAD geometry for WebGL and Foxglove."""
    rotation = np.empty(9)
    for i in np.flatnonzero(model.geom_group == 2):
        mesh = model.geom_dataid[i]
        start = model.mesh_vertadr[mesh]
        n = model.mesh_vertnum[mesh]
        face_start = model.mesh_faceadr[mesh]
        faces = model.mesh_face[face_start : face_start + model.mesh_facenum[mesh]]
        mj.mju_quat2Mat(rotation, model.geom_quat[i])
        rot = rotation.reshape(3, 3)
        xyz = model.mesh_vert[start : start + n] @ rot.T + model.geom_pos[i]
        normal_start = model.mesh_normaladr[mesh]
        normals = model.mesh_normal[normal_start : normal_start + n] @ rot.T

        xyz, normals, faces = simplify(xyz, normals, faces)
        if stl:
            xyz, normals, faces = stl_normals(xyz, faces)
        yield i, xyz, normals, faces


def mesh_packet(model, *, stl=False):
    """Bake the visual geoms into link-local buffers once, including CAD normals."""
    chunks = []
    triangles = []
    base = 0
    signal = model.material("signal").id
    for i, xyz, normals, faces in link_meshes(model, stl=stl):
        n = len(xyz)
        # Stride 16. Positions in 10 μm units, signed normals, sRGB, bone and LED.
        vertices = np.zeros((n, 16), dtype=np.uint8)
        vertices[:, :6] = np.rint(xyz * 1e5).astype("<i2").view(np.uint8)
        vertices[:, 6:9] = np.rint(normals * 127).astype(np.int8).view(np.uint8)
        vertices[:, 9:12] = np.rint(model.geom_rgba[i, :3] * 255)
        vertices[:, 12] = model.geom_bodyid[i]
        name = model.geom(i).name
        if model.geom_matid[i] == signal:
            vertices[:, 13] = 1
        elif "_shell_" in name:
            vertices[:, 13] = 2
        chunks.append(vertices)
        triangles.append(faces + base)
        base += n

    data = struct.pack("<II", base, model.nbody)
    data += np.concatenate(chunks).tobytes()
    data += np.concatenate(triangles).astype("<u4").tobytes()
    return gzip.compress(data, compresslevel=2, mtime=0)


def pose_event(sim):
    # MuJoCo quaternion order is wxyz. Keep the true time for interpolation.
    data = sim.data
    payload = {
        "t": round(data.time, 4),
        "links": np.column_stack((data.xpos, data.xquat)).round(6).ravel().tolist(),
        "led": sim.controller.ring.tolist(),
        "mouth": round(float(data.joint("mouth").qpos[0]), 5),
    }
    return "data:" + json.dumps(payload, separators=(",", ":")) + "\n\n"
