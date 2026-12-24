# Groenie

Groenie is a two-legged robot cat and the mascot of [GroeneAI](https://github.com/groeneai), a coding agent for ClickHouse. A camera behind the glowing eye tracks objects. A depth sensor behind the eye patch measures the distance to obstacles.

[![Groenie in three-quarter, front and rear views with both covers fitted](docs/assembly.jpg)](model/v01/README.md)

The [robot](model/v01/README.md) stands 33 cm tall and uses [15 servos](hardware/axes.csv). Walking is tested in MuJoCo, a physics simulator. The [first build](hardware/first-build.md) starts with one servo and a printed left leg.

## Quick start

The simulator runs on a CPU. On Ubuntu x86-64, install [uv](https://docs.astral.sh/uv/) for Python package management, then run

```sh
sudo apt-get update
sudo apt-get install -y git curl build-essential cmake libegl1 libegl-mesa0 \
  libgl1 libgl1-mesa-dri libglfw3
git clone https://github.com/m7kss1/groenie.git
cd groenie
make rover
```

`make rover` downloads the [walking and obstacle avoidance models](docs/autonomy.md#autonomy--v06) on first use and prints the URL to open in your browser. To connect from another device on your Tailscale network, use `make rover TAILNET=1`.

## Free roam

Groenie starts exploring automatically. Switch from **Room** to **Map** to compare the office layout with the map Groenie builds as it walks. Select **Go home** to send it back to the start.

In [one four-minute run](docs/free-roam.csv), Groenie covered **7.61 m** and finished **1.68 m** from the start. Turns accounted for 17% of the time. To try a different floor plan, select a layout or start with `make rover SEED=42`.

![Route across an 8 × 6 m office, with total path length in green and distance from the start in blue](docs/free-roam.svg)

## Tests

**Object memory** checks whether Groenie recognizes a cylinder after it disappears for six seconds. The tracker must assign the same ID both times and report no sightings while the cylinder is hidden.

[![The head camera detects the cylinder again. Both sightings have ID 3, with zero false detections in 60 hidden frames.](docs/rover.png)](docs/rover.md)

**Round trip** tests whether Groenie can walk at least 40 cm away, return and stop within 25 cm of its starting point.

**Follow a person** uses the camera to track bright pink leg markers. Groenie stops when the walker disappears and follows again when the markers return.

These commands run without a browser and save results in `build/office/runs/`.

```sh
make rover-record SCENARIO=memory
make rover-record SCENARIO=return
make rover-record SCENARIO=person
```

For a [firmware test](hardware/transfer.md), run `make sil`. The walking model sends each pose through the OpenRB controller and 15 virtual servos. Add `SIL=1` to any recording command above to try the same path in the office.

[Interactive model](https://m7kss1.github.io/groenie/) · [Experiments and replay](docs/office.md) · [Walking and navigation](docs/rover.md) · [NVIDIA models for vision and planning](docs/autonomy.md#nvidia-inference)
