"""Adapter for the two pinned Pollen 61-observation, 14-action walking networks."""

from hashlib import sha256
from pathlib import Path
from tempfile import NamedTemporaryFile

import httpx
import numpy as np
import onnxruntime as ort

from .. import ROOT

REVISION = "9a27b7ae49d1d1fadfaeb8e0a4a783514319d8dc"
BASE = f"https://huggingface.co/pollen-robotics/microduck-policies/resolve/{REVISION}"
WEIGHTS = {
    "velstand": "ce894d30b3343036d499bfac1102bdaa58d59a21c1b58401ecb70fb6a2f63e0a",
    "alpha_walking": "e36332d383997d51401897734cd3e79cf5038406feddb18b4d57ecfb141daa6c",
}
CACHE = ROOT / "build/lab/models"
# Pollen forward/left/up from the Groenie trunk's right-handed CAD frame.
TO_DUCK = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])


def verified(name, data):
    if sha256(data).hexdigest() != WEIGHTS[name]:
        raise ValueError(f"Unexpected digest for {name}.onnx")
    return data


def fetch():
    CACHE.mkdir(parents=True, exist_ok=True)
    for name, digest in WEIGHTS.items():
        path = CACHE / f"{name}.onnx"
        if path.exists() and sha256(path.read_bytes()).hexdigest() == digest:
            continue
        r = httpx.get(f"{BASE}/{path.name}", follow_redirects=True, timeout=30)
        r.raise_for_status()
        data = verified(name, r.content)
        with NamedTemporaryFile(dir=CACHE, delete=False) as tmp:
            tmp.write(data)
        Path(tmp.name).replace(path)
        print(f"Verified {path.name} @ {REVISION[:10]}")


def session(name):
    data = verified(name, (CACHE / f"{name}.onnx").read_bytes())
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    return ort.InferenceSession(data, sess_options=options, providers=["CPUExecutionProvider"])


class Walker:
    def __init__(self, sim, net):
        self.net = net
        self.sim = sim
        meta = net.get_modelmeta().custom_metadata_map
        self.names = meta["joint_names"].split(",")
        if (
            [(x.name, x.shape) for x in net.get_inputs()] != [("obs", [1, 61])]
            or [(x.name, x.shape) for x in net.get_outputs()] != [("actions", [1, 14])]
            or len(self.names) != 14
            or set(self.names) != set(sim.controller.names) - {"mouth"}
            or float(meta["action_scale"]) != 1
        ):
            raise ValueError("Incompatible Microduck policy contract")
        self.ix = np.array([sim.controller.names.index(n) for n in self.names])
        self.home = sim.controller.target.copy()
        nominal = np.fromstring(meta["default_joint_pos"], sep=",")
        if nominal.shape != (14,) or not np.allclose(self.home[self.ix], nominal, atol=0.00051):
            raise ValueError("Microduck HOME differs from C10")
        self.action = np.zeros(14)
        self.command = np.zeros(13)

    def infer(self, speed):
        s, ix = self.sim, self.ix
        d = s.data
        self.command[0] = speed
        # The exported networks expect ideal projected gravity. No target locations
        # or world translations enter the observation. The jaw stays at HOME.
        up = d.body("trunk").xmat.reshape(3, 3)[2]
        self.obs = np.r_[
            TO_DUCK @ d.sensor("gyro").data,
            TO_DUCK @ -up,
            d.qpos[s.qaddr[ix]] - self.home[ix],
            d.qvel[s.motors.dofs[ix]],
            self.action,
            self.command,
        ].astype(np.float32)
        if not np.isfinite(self.obs).all():
            raise ValueError("Invalid policy observation")
        action = self.net.run(["actions"], {"obs": self.obs[None]})[0]
        if action.shape != (1, 14) or not np.isfinite(action).all():
            raise ValueError("Invalid policy output")
        self.action = action[0].copy()
        target = self.home.copy()
        target[ix] += self.action
        return target


if __name__ == "__main__":
    fetch()
