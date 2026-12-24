# Groenie v06

Groenie is the robot cat mascot for [GroeneAI](https://github.com/groeneai). In MuJoCo, it walks on a learned policy, explores an office and chooses objects to inspect.

[![Groenie in the interactive preview](docs/pages.png)](https://m7kss1.github.io/groenie/)

## Quick start

These commands assume Ubuntu x86-64 with [uv](https://docs.astral.sh/uv/) installed.

```bash
sudo apt-get update
sudo apt-get install -y git curl build-essential cmake libegl1 libegl-mesa0 libgl1 libgl1-mesa-dri libglfw3
git clone --branch feature/v04-autonomy https://github.com/m7kss1/groenie.git
cd groenie
make explore
```

Open [Foxglove Studio on localhost:8768](http://127.0.0.1:8768/). The first build takes a few minutes.

For Tailscale, run `make explore TAILNET=1` and open the URL printed in the terminal.

For v06 walking alone, run `make isaac-setup neural` instead of `make explore`. Switch scenarios in the top bar.

| Scenario | What Groenie does | Command |
| --- | --- | --- |
| Autonomy | Isaac Lab policies control the legs and avoid obstacles. Cosmos and Nemotron choose what to inspect. Try **Show object** | [Setup](docs/autonomy.md#nvidia-inference) then `make nvidia` |
| Discover | Compare the same visual planner with the v03 gait | `make nvidia SCENARIO=discover` |
| Explore | Walks around furniture and remembers visited areas | `make explore` |
| Approach | Walks toward the ball, watches it and resumes exploring | `make explore SCENARIO=follow` |
| Balance | Tests the learned v03 balance policy | `make office SCENARIO=v03` |
| Stride | Tests v02 steering and camera stabilisation | `make office SCENARIO=v02` |
| Patrol | Walks, brakes and turns around obstacles | `make office` |
| Follow ball | Tracks a moving orange ball | `make office SCENARIO=track` |
| Occlusion | Finds the ball again after it passes behind a screen | `make office SCENARIO=recover` |
| Pick blue | Keeps watching the blue cube as the ball passes | `make office SCENARIO=select` |

[![Groenie tracking the blue cube while a ball crosses its view](docs/office.png)](docs/office.md)

[Run with NVIDIA Cosmos and Nemotron](docs/autonomy.md) · [Walking tests](docs/autonomy.md#walking-tests)

## Other modes

- `make lab` — [Walking lab on localhost:8766](http://127.0.0.1:8766/). Compare gaits and replay trials.
- `make sim` — [Desk pet on localhost:8765](http://127.0.0.1:8765/). Offer a virtual hand or trigger task reactions.

![Local MuJoCo studio](docs/studio.png)

[3D preview](https://m7kss1.github.io/groenie/) · [Office guide](docs/office.md) · [Lab guide](docs/lab.md) · [Hardware](hardware/README.md)
