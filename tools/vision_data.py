"""Generate supervised pixel labels offline in randomized MuJoCo rooms."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np

from groenie import ROOT
from groenie.lab.office import office_sim
from groenie.lab.vision import props

OUT = ROOT / "build/learning"


def batch(seed):
    rng = np.random.default_rng(seed)
    sim = office_sim(mode="neural")
    m, d = sim.model, sim.data
    m.vis.quality.offsamples = 1
    options = mj.MjvOption()
    options.geomgroup[2] = 0
    lut = np.zeros(m.ngeom + 1, np.uint8)
    toys = props("neural")
    for item in toys:
        lut[m.geom(item.name).id] = {"sphere": 1, "box": 2, "cylinder": 3}[item.shape]
    data = []
    with mj.Renderer(m, height=96, width=160) as renderer:
        for i in range(128):
            if seed >= 16:
                d.qpos[:2] = rng.uniform([-0.84, -0.81], [0.84, 0.84])
                yaw = rng.uniform(-np.pi, np.pi)
                d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
            d.qpos[sim.qaddr[11:14]] = sim.controller.target[11:14] + rng.uniform(
                [-0.14, -1.05, -0.2], [0.35, 1.05, 0.2]
            )
            mj.mj_fwdPosition(m, d)
            cam = d.camera("head_camera")
            R = cam.xmat.reshape(3, 3)
            for item in toys:
                pos = d.mocap_pos[m.body(item.name).mocapid[0]]
                z = rng.uniform(0.31, 1.45)
                pos[:] = (
                    cam.xpos
                    + R @ np.array([rng.uniform(-0.83, 0.83), rng.uniform(-0.48, 0.5), -1]) * z
                )
                pos[2] = max(item.dimensions[2] / 2, pos[2])
                if rng.random() < 0.40 or i % 11 == 0 or (seed >= 16 and i % 3 == 0):
                    pos[2] = -2
                col = rng.uniform(0.02, 1, 3)
                col[rng.integers(3)] *= 0.24
                m.geom(item.name).rgba[:3] = col / col.max() * rng.uniform(0.55, 1.0)
            mj.mj_fwdPosition(m, d)
            renderer.update_scene(d, camera="head_camera", scene_option=options)
            renderer.scene.flags[mj.mjtRndFlag.mjRND_FOG] = 0
            renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
            image = renderer.render()
            renderer.enable_segmentation_rendering()
            ids = renderer.render()[:, :, 0]
            renderer.disable_segmentation_rendering()
            data.append(np.dstack((image, lut[ids])))
    np.save(OUT / f"mask{seed:02}.npy", np.stack(data))
    return seed


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(args.workers) as pool:
        for i in pool.map(batch, range(24)):
            print("Batch", i, flush=True)
