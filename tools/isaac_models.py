"""Verify NVIDIA's published Isaac Lab files and cache inference tensors without pickle."""

import hashlib
import io
import urllib.request
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
import torch

CACHE = Path(__file__).resolve().parents[1] / "build" / "isaac"
BASE = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/6.2/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/"
)
MODELS = {
    "velocity": (
        "IsaacMicroDuck-Velocity-Rough-MicroDuck_backlash_newtonmjwarp_none_rsl_rl.pt",
        "56b18006c0ac0689c01835f2c57c48d8f69ce0a12071ee1d361badb1e3987e97",
    ),
    "avoid": (
        "IsaacContrib-ObstacleAvoidance-Flat-MicroDuck_backlash_newtonmjwarp_none_rsl_rl.pt",
        "148aa20cbf45375402c0dc9f46635a986c499f78f52b92624455382109208b2c",
    ),
}


def export(name, data, digest):
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"Unexpected Isaac Lab checkpoint for {name}")
    actor = torch.load(io.BytesIO(data), map_location="cpu", weights_only=True)["actor_state_dict"]
    params = {key: actor[key].numpy() for key in ("obs_normalizer._mean", "obs_normalizer._std")}
    for layer in (0, 2, 4):
        for suffix in ("weight", "bias"):
            key = f"mlp.{layer}.{suffix}"
            params[key] = actor[key].numpy()
    CACHE.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=CACHE, delete=False) as temp:
        np.savez(temp, **params)
    path = CACHE / (name + ".npz")
    Path(temp.name).replace(path)
    print(path, hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == "__main__":
    for key, (filename, expected) in MODELS.items():
        with urllib.request.urlopen(BASE + filename, timeout=60) as response:
            export(key, response.read(), expected)
