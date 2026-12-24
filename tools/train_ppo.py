"""CPU PPO over parallel MuJoCo simulations. No demonstration targets in this update."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from groenie import ROOT
from groenie.lab.learn import Course
from groenie.lab.locomotion import ACTIONS, HORIZON, INPUTS, Locomotion

COMMANDS = [(0.094, 0, 0), (-0.052, 0, 0), (0, 0.036, 0), (0, -0.036, 0), (0, 0, 0.16)]


def episode(args):
    seed, actor, noise = args
    rng = np.random.default_rng(seed)
    skill = seed % 5
    cmd = np.array(COMMANDS[skill])
    if skill == 4 and seed % 2:
        cmd[2] *= -1
    bar = rng.choice([0, 3, 5]) if skill == 0 else 0
    s = Course(
        mass=rng.uniform(0.94, 1.06),
        volts=rng.uniform(4.7, 5.25),
        friction=rng.uniform(0.65, 1.1),
        delay=int(rng.choice([16, 20, 24])),
        bar_mm=bar,
        distance=rng.uniform(0.08, 0.15),
        carpet=seed % 11 == 0,
    ).build()
    m = Locomotion(s, actor)
    d = s.data
    for _ in range(30):
        s.step_targets(m.home)
    steps = []
    for segment in range(4):
        origin = d.qpos[:2].copy()
        yaw = m.heading
        costs = 0
        for t in range(HORIZON):
            m.sense(d.sensor("gyro").data, *d.sensordata[-2:])
            if t == 0:
                state = m.inputs(skill)
                action = actor @ state + noise * rng.standard_normal(ACTIONS)
            q = m.move(*cmd, sample=action)
            s.step_targets(q)
            tilt = 1 - d.body("trunk").xmat[8]
            costs += (
                tilt * 24
                + 0.10 * np.linalg.norm(d.sensor("head_gyro").data)
                + 0.0015 * np.abs(s.motors.torque * d.qvel[s.motors.dofs]).sum()
            )
            if tilt > 0.09 or m.recovering:
                break
        dx, dy = d.qpos[:2] - origin
        motion = np.array((-dy, dx, m.heading - yaw))
        error = (motion - cmd * HORIZON * 0.01) / [0.035, 0.023, 0.16]
        score = 1.5 - np.linalg.norm(error) - costs / HORIZON - 0.022 * np.square(action).sum()
        if t != HORIZON - 1 or m.recovering:
            score = -5.0
        steps.append((state, action, score))
        if score <= -5:
            break
    return steps


def main():
    import torch
    from torch import nn

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument("--updates", type=int, default=60)
    parser.add_argument("--batch", type=int, default=40)
    args = parser.parse_args()
    torch.set_num_threads(1)
    torch.manual_seed(7)
    actor = nn.Linear(INPUTS, ACTIONS, bias=False)
    nn.init.zeros_(actor.weight)
    critic = nn.Sequential(nn.Linear(INPUTS, 32), nn.Tanh(), nn.Linear(32, 1))
    optim = torch.optim.Adam(
        [{"params": actor.parameters(), "lr": 0.013}, {"params": critic.parameters(), "lr": 0.012}]
    )
    out = ROOT / "build/learning"
    out.mkdir(exist_ok=True, parents=True)
    total = 0
    with ProcessPoolExecutor(args.workers) as pool:
        for iteration in range(1, args.updates + 1):
            noise = 0.32 - 0.23 * min(1, iteration / 60)
            weights = actor.weight.detach().numpy().copy()
            paths = list(
                pool.map(
                    episode,
                    [(args.batch * iteration + i, weights, noise) for i in range(args.batch)],
                )
            )
            states, actions, rewards = zip(*(s for path in paths for s in path), strict=True)
            total += len(states)
            obs = torch.tensor(np.stack(states))
            action = torch.tensor(np.stack(actions), dtype=torch.float32)

            def logp(obs=obs, action=action, noise=noise):
                return -0.5 * ((actor(obs) - action) / noise).square().sum(1)

            with torch.no_grad():
                old = logp()
                values = critic(obs).flatten()
                advantage = torch.zeros_like(values)
                idx = len(values)
                for path in reversed(paths):
                    gae = next_value = 0.0
                    for _, _, reward in reversed(path):
                        idx -= 1
                        gae = reward + 0.95 * next_value - values[idx] + 0.95 * 0.92 * gae
                        advantage[idx] = gae
                        next_value = values[idx]
                target = advantage + values
                advantage = (advantage - advantage.mean()) / (advantage.std() + 1e-6)
            for _ in range(6):
                ratio = torch.exp(logp() - old)
                loss = -torch.minimum(ratio * advantage, ratio.clamp(0.8, 1.2) * advantage).mean()
                loss += 0.5 * (critic(obs).flatten() - target).square().mean()
                optim.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(actor.parameters(), 0.5)
                optim.step()
            if iteration % 5 == 0 or iteration == args.updates:
                print(
                    iteration,
                    round(float(np.mean(rewards)), 3),
                    actor.weight.detach().numpy()[:2, :5].round(2),
                    flush=True,
                )
                payload = {
                    "format": "groenie.ppo.1",
                    "updates": iteration,
                    "segments": total,
                    "actor": actor.weight.detach().tolist(),
                }
                (out / f"ppo{iteration:03}.json").write_text(json.dumps(payload, indent=2) + "\n")


if __name__ == "__main__":
    main()
