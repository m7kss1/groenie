# Groenie

Groenie is the two-legged robot cat for [GroeneAI](https://github.com/groeneai). In MuJoCo, it explores an office, remembers objects and finds its way back to the start. Rover v11 runs locally on CPU. Physical walking is still untested.

[![Groenie exploring the office in Rover](docs/rover.png)](docs/rover.md)

## Quick start

On Ubuntu x86-64 with [uv](https://docs.astral.sh/uv/) installed, run

```bash
sudo apt-get update
sudo apt-get install -y git curl build-essential cmake libegl1 libegl-mesa0 libgl1 libgl1-mesa-dri libglfw3
git clone https://github.com/m7kss1/groenie.git
cd groenie
make rover
```

Open [Rover](http://127.0.0.1:8768/). The first launch downloads the Isaac Lab motion models and the browser renderer. Add `TAILNET=1` to share a session over Tailscale.

| Scenario | What to try |
| --- | --- |
| Free roam | Show an object, inspect the map or call Groenie home. |
| Object memory | Watch the same cylinder appear twice and compare the tracking IDs. |
| Round trip | Check how far Groenie gets from the start and how close it returns. |
| More tests | Track a moving ball, follow a cube through distractions or compare controllers. |

[![Groenie following the blue cube](docs/office.png)](docs/office.md)

## Tools

- `make nvidia-setup nvidia` adds [Cosmos and Nemotron](docs/autonomy.md#nvidia-inference).
- `make office-web` installs [Foxglove Studio](docs/office.md#foxglove-studio) for live telemetry and replay. Restart Rover after installation.
- `make verify` runs the controller, physics, telemetry and browser checks.

[![Interactive 3D preview](docs/pages.png)](https://m7kss1.github.io/groenie/)

[Rover guide](docs/rover.md) · [Walking lab](docs/lab.md) · [Hardware](hardware/README.md)
