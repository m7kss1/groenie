# Groenie

Groenie is a two-legged robot cat designed as the mascot for [GroeneAI](https://github.com/groeneai), a coding agent for ClickHouse. It explores a simulated office on its own. A camera behind the glowing eye tracks objects, and a depth sensor maps obstacles.

[![Groenie from two angles, with the head and chest covers removed on the right to show the mechanism](docs/assembly.jpg)](model/C10/README.md)

The [mechanical design](model/C10/README.md) fits [15 servos](hardware/axes.csv) into a 33 cm frame. Walking has only been tested in MuJoCo, a physics simulator. The [hardware guide](hardware/README.md) covers parts and bench tests.

## Quick start

You can run the simulation on a CPU. On Ubuntu x86-64, install [uv](https://docs.astral.sh/uv/) to manage Python dependencies.

```sh
sudo apt-get update
sudo apt-get install -y git curl build-essential cmake libegl1 libegl-mesa0 \
  libgl1 libgl1-mesa-dri libglfw3
git clone https://github.com/m7kss1/groenie.git
cd groenie
make rover
```

The first run downloads the 3D viewer and [models for walking and obstacle avoidance](docs/autonomy.md#autonomy--v06). To share the simulation over a private Tailscale network, use `make rover TAILNET=1`.

Open [the simulator](http://127.0.0.1:8768/). Groenie starts in **Free roam**. **Room** shows the full office. **Map** shows what Groenie has discovered. Select **Go home** to call it back.

## How far does it walk?

In four minutes of **Free roam**, Groenie covered **5.98 m** and finished **2.64 m** from the start. Turns took up 47% of the run. The plot shows [one run sampled once per second](docs/free-roam.csv).

![Route across an 8 × 6 m office, with total path length in green and distance from the start in blue](docs/free-roam.svg)

## Memory and navigation tests

**Object memory** hides a cylinder for six seconds, then shows it again. Here the tracker assigned ID 3 to both sightings and reported no detections during the gap.

[![The head camera detects the cylinder again. Both sightings have ID 3, with zero false detections in 60 hidden frames.](docs/rover.png)](docs/rover.md)

**Round trip** checks that Groenie travels at least 40 cm from the start and returns to within 25 cm. Groenie estimates its position from sensor readings. MuJoCo measures the final error.

These commands run without a browser and save recordings in `build/office/runs/`.

```sh
make rover-record SCENARIO=memory
make rover-record SCENARIO=return
```

[More experiments and replay](docs/office.md) · [How the controller works](docs/rover.md) · [Optional NVIDIA models for object naming and planning](docs/autonomy.md#nvidia-inference)
