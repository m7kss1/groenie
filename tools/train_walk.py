"""Fit a recurrent Groenie head while keeping the Isaac Lab backbone frozen."""

from pathlib import Path

import numpy as np
import torch
from torch import nn


def main():
    torch.set_num_threads(3)
    torch.manual_seed(42)
    cache = Path(__file__).resolve().parents[1] / "build" / "isaac"
    data = torch.from_numpy(np.load(cache / "demos.npy"))
    fn = cache / "velocity.npz"
    w = {k: torch.from_numpy(v) for k, v in np.load(fn).items()}

    def encode(x):
        a = (x - w["obs_normalizer._mean"]) / (w["obs_normalizer._std"] + 0.01)
        for layer in [0, 2, 4]:
            key = f"mlp.{layer}."
            a = nn.functional.elu(a @ w[key + "weight"].T + w[key + "bias"])
        return a

    with torch.no_grad():
        z = torch.cat([encode(b) for b in data[:, :61].split(4096)])
        mu = z.mean(dim=0)
        sd = z.std(dim=0).clamp(min=0.1)
        z = ((z - mu) / sd).clamp(-3, 3)
    g = 0.05
    x = torch.cat([data[:, 61:68], z * g], dim=-1)
    scale = torch.tensor([0.045, 0.085, 0.20, 0.25, 0.23] * 2)
    y = torch.cat([data[:, 68:71], data[:, 71:] / scale], dim=1)
    net = nn.Sequential(
        nn.Linear(135, 128), nn.SiLU(), nn.Linear(128, 96), nn.SiLU(), nn.Linear(96, 13)
    )
    optim = torch.optim.AdamW(net.parameters(), lr=0.004, weight_decay=0.005)

    total = 10000
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optim, T_max=total, eta_min=0.00016)
    for k in range(1, 5001):
        ix = torch.randint(len(x), (768,))
        a = x[ix].clone()
        b = y[ix]
        a[:, 7:] += g * 0.27 * torch.randn_like(a[:, 7:])
        a[:, :3] += 0.003 * torch.randn_like(a[:, :3])
        noise = torch.rand(len(ix), 1)
        a[:, 7:] *= 1 - 0.33 * (noise < 0.2)
        pred = net(a)
        # Phase is undefined at rest. Supervise phase only while the teacher is moving.
        err = (pred - b).square()
        loss = err[:, 3:].mean() + 1.5 * err[:, 2].mean() + 1.5 * err[b[:, 2] > 0, :2].mean()
        optim.zero_grad(set_to_none=True)
        loss.backward()
        optim.step()
        schedule.step()

        if k % 1000 == 0:
            print(f"Step {k} loss {loss.item():.6f}", flush=True)
    np.savez(
        cache / "candidate.npz",
        mu=mu.numpy(),
        sd=sd.numpy() / g,
        scale=scale.numpy(),
        **{key: v.numpy() for key, v in net.state_dict().items()},
    )


if __name__ == "__main__":
    main()
