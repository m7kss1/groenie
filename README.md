# Groenie v01

[![Groenie CI](https://github.com/m7kss1/groenie/actions/workflows/sim.yml/badge.svg?branch=main)](https://github.com/m7kss1/groenie/actions/workflows/sim.yml)
[![Interactive model](https://img.shields.io/badge/GitHub_Pages-3D_model-faff69?labelColor=191919)](https://m7kss1.github.io/groenie/)
[![License](https://img.shields.io/badge/License-Apache_2.0-eee?labelColor=191919)](LICENSE)

Groenie is a robot cat for [GroeneAI](https://github.com/groeneai), the coding agent for ClickHouse. A C++ controller drives a free-standing, 15-joint model in MuJoCo. The printable head has a camera eye, a depth sensor behind the patch and a servo-driven smile.

[**Rotate the 3D model**](https://m7kss1.github.io/groenie/) · [**Download the head kit**](https://m7kss1.github.io/groenie/Groenie-C09-head.zip) · [**Read the assembly guide**](model/C09/Head-NL.pdf)

[![Groenie in the interactive preview](docs/pages.png)](https://m7kss1.github.io/groenie/)

## Office simulator

Run `make office` and open [localhost:8768](http://127.0.0.1:8768/). Watch Groenie navigate a furnished office or track moving objects with its camera. Switch between four experiments, change the simulated servo delay and record a run for replay in Foxglove Studio.

[![Groenie tracking the blue cube while a ball crosses its view](docs/office.png)](docs/office.md)

[Setup and scenarios](docs/office.md) · [Test matrix](docs/office.md#verification) · [Studio layout](groenie/lab/office-layout.json)

The browser build targets Linux x86-64. The simulation runs locally and never sends motor commands to a physical robot.

## Research lab

Run `make lab` and open [localhost:8766](http://127.0.0.1:8766/). Move the ball, compare the fitted gait with Pollen's **VelStand** and **Alpha Walk** ONNX networks, or replay a recorded trial. The browser view works without a desktop client. For deeper inspection, connect Foxglove to `ws://127.0.0.1:8767` or download an MCAP.

[Experiments and setup](docs/lab.md) · [Foxglove layout](groenie/lab/layout.json) · [Pinned policy adapter](groenie/lab/policy.py)

| Command | Result |
| --- | --- |
| `make lab TAILNET=1` | Share the lab and Foxglove stream on this host's Tailscale IPv4 address |
| `make lab-record` | Save four v01 trials under `build/lab/runs/` |
| `make lab-test` | Check the observation mapping, WebSocket, recordings and replay offline |

The Pollen networks are experimental. A run can drift or lose balance. This lab performs inference in simulation only.

## Desk pet

Start the [MuJoCo studio](#quick-start) and select **I'm here**. Groenie lifts his head, smiles and settles down. Drag on the dotted pad or use the arrow keys to offer a virtual hand. **Step away** makes him watch you leave and, if nothing else happens, fall asleep in seven seconds.

**Move ball** slides the orange target in the eye camera. The [companion](groenie/desk.py) sees its bearing in RGB frames, loses interest when the ball stops and lets go of a lost target. Covering the camera in the test prevents the reaction. Person and hand cues come from the panel. No webcam, microphone, Nerve or language model is required.

The desk studio uses the earlier prototype. Run `make desk-clip` for a 35-second v01 session with the same controller, eye feed and simulated events in `build/C10/desk.mp4`. Both versions keep their feet planted. Walking remains a separate experiment until edge detection and fall protection are validated.

### Task reactions

Try **Start**, **Done** and **Failed** in the panel. To report a real local job, leave the studio running in Desk pet mode and wrap a command in another terminal.

```bash
integrations/with-groenie make test
```

The optional [shell wrapper](integrations/with-groenie) uses curl to post only `start`, `done` or `failed` to loopback. It preserves the command's output and exit status, even if the simulator is offline. Set `GROENIE_PORT` to match a custom studio port. An agent can also POST `{"kind":"done"}` as JSON to `http://127.0.0.1:8765/control/event`. There is one shared task slot. An unfinished task expires after 90 seconds of simulation time. Automatic subscription to GroeneAI jobs is outside this prototype.

The pet chooses one focus per tick. New input can interrupt a gesture. A job briefly draws attention to the screen, then waits quietly. Social contact affects how often Groenie checks in. After a result, his head slowly returns to its usual height. Simulated energy controls when he dozes off. The `pet` field of `observe()` shows the current focus and these short-term values. Reset clears them. **Manual** or an explicit MCP pose takes control until you select **Desk pet** or reset.

## Walking and bench hardware

This branch adds a [35-piece fit prototype](model/C10/README.md), [bench electronics and firmware](hardware/README.md), and a separate MuJoCo walking experiment. The v01 simulation can approach an obstacle, brake, choose a side, turn and walk again using depth and gyro readings. These commands run locally without Nerve. The public web preview and interactive standing studio still use the earlier prototype.

| Command | Result |
| --- | --- |
| `make hardware-kit` | Checked prints, assembled GLB, MuJoCo models, BOM, wiring, firmware sources and measured walk in `build/Groenie-v01.zip` |
| `make v01-clip` | Straight walk in `build/C10/film/walk.mp4` |
| `make navigate-clip` | Obstacle trial in `build/C10/avoidance.mp4` |
| `make navigate` | Same autonomous exercise without rendering |
| `make hardware-fw` | OpenRB and XIAO binaries after the [Arduino setup](hardware/README.md#firmware-and-first-power) |

The [Original gait notes](docs/walking.md) explain the optimization and step counter. Walking is **simulation only**. The first hardware experiment uses one unloaded XL330 on a supported fixture. Print fit, cable routing, power, optical alignment and actuator behavior require physical validation. All [acceptance checks](hardware/acceptance.csv) are open.

## Quick start

On Ubuntu with [uv](https://docs.astral.sh/uv/) installed, run the following in a terminal.

```bash
sudo apt-get update
sudo apt-get install -y git build-essential cmake libegl1 libegl-mesa0 libgl1 libgl1-mesa-dri libglfw3
git clone https://github.com/m7kss1/groenie.git
cd groenie
make sim
```

Open [localhost:8765](http://127.0.0.1:8765/). The first launch builds the C++17 library and installs the locked Python 3.12 environment. Set `PORT=8770` to change the port. On Linux the renderer uses EGL. Try `LIBGL_ALWAYS_SOFTWARE=1 make sim` on a machine without a GPU.

- Drag to rotate, scroll to zoom, or select **Remove shell** to inspect the linkage.
- Select **Nudge** and watch the two foot loads. In **Manual**, turn off **Idle motion** to isolate the response.
- Open **Servos** to see estimated voltage, torque and both input and winding current.
- In **Manual**, select **Find ball** to aim the camera at the orange calibration ball.

![Local MuJoCo studio](docs/studio.png)

### Tailscale

`make sim TAILNET=1` also binds the control panel to this host’s Tailscale IPv4 address. The terminal prints the URL. Anyone with network access to this port can control the shared simulation. Restrict access with your tailnet policy. MCP stays on loopback.

### Nerve and MCP

Merge [integrations/nerve.yaml](integrations/nerve.yaml) into the local [Nerve configuration](https://github.com/ClickHouse/nerve/blob/main/docs/config.md#mcp-servers). An external-mode gateway manages its own tool catalog. The streamable HTTP endpoint is `http://127.0.0.1:8765/mcp`. Its tools share the studio's robot.

| Tool | Result |
| --- | --- |
| `observe()` | Angles in radians, two IMUs, foot loads in newtons, depth in meters and simulated servo telemetry |
| `see()` | A 640 × 360 image from the eye |
| `pose(expression, yaw, pitch)` | An expression and bounded gaze in degrees. Positive yaw points to the robot’s left |
| `find_ball()` | One camera-based correction toward the orange ball |
| `reset()` | Restore the shared simulation to HOME |

## Build and verify

| Command | Output |
| --- | --- |
| `make test` | CTest, Ruff and pytest, including the browser API and MCP |
| `make check` | Ten seconds of physics without rendering |
| `make demo` / `make clip` | Camera images and telemetry in `build/demo` or a local MP4 |
| `make viewer` | Native MuJoCo window. Keys 1–9 change expression and R resets |
| `make motion` | Three ten-second traces in `build/motion.csv` |
| `make fit` / `make mass` | Hardware clearance checks or link inertia estimates |
| `make head` | Six 3MF plates, an English guide and vinyl template in `build/Groenie-C09-Head-NL.zip` |
| `make firmware` | Static controller library and the simulator's shared library |
| `make export` | Standalone positional preview in `build/groenie.mjb`. Select HOME. Use the studio for the XL330 model |
| `make site` | Standalone Pages site under `build/pages` with recorded motion and the print kit |

To preview the site, run `python3 -m http.server 8000 --bind 127.0.0.1 --directory build/pages`. For `make site-check`, install Google Chrome, set `CHROME_PATH` or run `uv run --no-project --python 3.12 --with playwright==1.66.1 playwright install --only-shell chromium`. CI checks the model, five browser widths and downloadable files before deploying the main branch.

## Source map

- [Earlier drawings and print order](model/C09/README.md) · [Blender](model/C09/GroenieC09.blend) · [STEP](model/C09/GroenieC09.step) · [BOM](model/C09/BOM.csv)
- [Design measurements and limits](docs/design.md) · [XL330 drive equations and profiles](model/servos/README.md) · [C++ controller](firmware/README.md)
- [Archived designs](model/README.md) · [Microduck](https://github.com/pollen-robotics/microduck) · [NVIDIA demonstration](https://huggingface.co/blog/nvidia/from-prompt-to-action-agentic-control-of-microduck)
- [Pages source](site/) · [Build script](tools/build_site.py) · [CI workflow](.github/workflows/sim.yml)

Groenie is an independent project. The [ClickHouse campaign](https://clickhouse.com/campaigns/clickhouse-cloud) inspired the web design. Headings request the hosted Basier Square face. Bundled [Inter](site/inter-license.txt) is the text font and fallback. See [LICENSE](LICENSE) and [BAM attribution](model/servos/README.md#attribution).
