"""Fit a small semantic segmenter on MuJoCo RGB. Hold out the last two batches from each distribution."""

from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/learning"


def block(a, b):
    return nn.Sequential(
        nn.Conv2d(a, b, 3, stride=2, padding=1),
        nn.BatchNorm2d(b),
        nn.ReLU(),
        nn.Conv2d(b, b, 3, padding=1),
        nn.BatchNorm2d(b),
        nn.ReLU(),
    )


class MaskNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.a = block(3, 12)
        self.b = block(12, 24)
        self.c = block(24, 40)
        self.d = nn.Sequential(nn.Conv2d(64, 24, 3, padding=1), nn.BatchNorm2d(24), nn.ReLU())
        self.out = nn.Sequential(
            nn.Conv2d(36, 16, 3, padding=1), nn.BatchNorm2d(16), nn.ReLU(), nn.Conv2d(16, 4, 1)
        )

    def forward(self, x):
        a = self.a(x)
        b = self.b(a)
        c = self.d(torch.cat([b, F.interpolate(self.c(b), scale_factor=2)], dim=1))
        return self.out(torch.cat([a, F.interpolate(c, scale_factor=2)], dim=1))


def main():
    torch.set_num_threads(5)
    torch.manual_seed(75)
    data = torch.from_numpy(
        np.concatenate(
            [np.load(OUT / f"mask{i:02}.npy") for i in [*range(14), *range(16, 22), 14, 15, 22, 23]]
        )
    )
    x = data[:, :, :, :3].permute(0, 3, 1, 2).float() / 255
    y = data[:, ::2, ::2, 3].long()
    net = MaskNet().to(memory_format=torch.channels_last)
    opt = torch.optim.AdamW(net.parameters(), lr=0.004)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, 2600, eta_min=0.00012)
    criterion = nn.CrossEntropyLoss(weight=torch.tensor([0.18, 1.0, 1.0, 1.4]))
    best = 0
    for i in range(1, 2601):
        ids = torch.randint(2560, (20,))
        src = x[ids] * (0.84 + 0.3 * torch.rand(20, 1, 1, 1)) + 0.012 * torch.randn_like(x[ids])
        logits = net(src.contiguous(memory_format=torch.channels_last))
        loss = criterion(logits, y[ids])
        opt.zero_grad()
        loss.backward()
        opt.step()
        sched.step()
        if i % 200 == 0:
            with torch.no_grad():
                net.eval()
                pred = torch.cat([net(batch).argmax(1) for batch in x[2560:].split(32)])
                scores = []
                for k in range(1, 4):
                    p, t = pred == k, y[2560:] == k
                    scores.append(float((p & t).sum() / (p | t).sum()))
                print(i, np.round(scores, 4), flush=True)
                if sum(scores) > best:
                    best = sum(scores)
                    torch.onnx.export(
                        net,
                        x[:1].contiguous(),
                        str(OUT / "masks.onnx"),
                        input_names=["rgb"],
                        opset_version=17,
                        dynamo=False,
                    )
                net.train()


if __name__ == "__main__":
    main()
