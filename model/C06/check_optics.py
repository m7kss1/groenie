"""Blender-only aperture check. Run in a disposable background session."""

import math

import bpy
from mathutils import Vector

# Start inside the RGB objective. Remove only its own internal lens geometry.
for obj in list(bpy.data.objects):
    if obj.name.startswith("RGB |"):
        bpy.data.objects.remove(obj, do_unlink=True)
scene = bpy.context.scene
deps = bpy.context.evaluated_depsgraph_get()
for name, nx, ny, fov, aspect in (
    ("head_camera", 33, 19, 85, 16 / 9),
    ("tof", 19, 19, 45, 1),
    ("tof", 19, 19, 57.6, 1),
):
    frame = bpy.data.objects[name].evaluated_get(deps).matrix_world
    for j in range(ny):
        for i in range(nx):
            x = (2 * i / (nx - 1) - 1) * math.tan(math.radians(fov / 2))
            y = (1 - 2 * j / (ny - 1)) * math.tan(math.radians(fov / 2)) / aspect
            ray = frame.to_3x3() @ Vector((x, y, -1))
            hit, _, _, _, obstacle, _ = scene.ray_cast(
                deps, frame.translation, ray.normalized(), distance=0.15
            )
            assert not hit, (name, fov, i, j, obstacle.name)
    print("Clear", name, fov, nx * ny)
