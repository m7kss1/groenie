# Autonomous office experiments

The physical design stays at v01. The controller versions below all use the same free-standing MuJoCo body and XL330 simulation. No commands go to hardware.

## Run locally

Follow the [Ubuntu setup](../README.md#quick-start). Open [Studio](http://127.0.0.1:8768/) after starting one of these commands. Switch experiments from the top bar. **Record** saves the state, camera, contacts, joints and poses to MCAP. **Results** opens the replay.

| Command | Experiment |
| --- | --- |
| `make explore` | v04 explores the room and pauses to look around. |
| `make explore SCENARIO=follow` | v04 approaches an orange ball, stops to watch it, searches when it leaves and continues exploring. |
| `make office SCENARIO=v03` | v03 runs the trained balance corrections and ankle reflex. |
| `make office SCENARIO=v02` | v02 uses feedback control alone. |
| `make office` | v01 runs the original patrol for comparison. |

The default local path needs no model servers. Add `TAILNET=1` to share a simulation on a trusted Tailscale network. Anyone who can reach the port can control it.

## NVIDIA inference

Groenie reuses the planner and vision model from [NVIDIA's Microduck example](https://huggingface.co/blog/nvidia/from-prompt-to-action-agentic-control-of-microduck). The [upstream profile](https://github.com/NVIDIA-AI-IOT/Microduck-with-Jetson/blob/38ff56860f17774df2b0a96eb1a92da6d57a4b5c/config/models/jetson-hil.json) separates model inference from walking. This implementation keeps MuJoCo and runs both models locally on a Linux x86-64 CPU.

```sh
make nvidia-setup WORKERS=4
make nvidia
# In another terminal, with both services running
make nvidia-test
```

Setup downloads about 12 GB of model weights plus dependencies and builds llama.cpp. Allow 20 GB of storage and 24 GB of available RAM. Set `GROENIE_MODELS` to the same directory for setup and launch to override `build/nvidia`. The two servers bind to loopback. `make nvidia` starts Approach. Use `make nvidia SCENARIO=explore` for exploration. Stop the previous office server first or select a different `OFFICE_PORT`.

* [Cosmos3-Edge](https://huggingface.co/nvidia/Cosmos3-Edge/tree/09e9b1216e26fbd0e7e3e8472b0b5e5953335c81) uses the Transformers reasoning tower in FP32 on CPU. It classifies a head-camera JPEG as ball, furniture or clear. The image generation components are unused.
* [Nemotron 3.5 Bolt E2B](https://huggingface.co/nvidia/NVIDIA-Nemotron-3.5-Bolt-E2B-2GB/tree/2d9e14bfc11f514814d65fd3c1f7126ded6cc524) uses the same Q4_K_M weights as the Jetson example. It selects a skill from a short list using the scene, current tracking status, proximity and visit counts. The navigation controller can slow down, stop or veto an approach.
* [Download script](../tools/nvidia_models.sh) pins revisions and verifies weight hashes. The weights remain subject to the model cards' respective terms. No weights are redistributed here.

For existing servers, use [NVIDIA's compatible image-chat API](https://github.com/NVIDIA-AI-IOT/Microduck-with-Jetson/blob/38ff56860f17774df2b0a96eb1a92da6d57a4b5c/docs/vlm-setup.md). Set the URLs to trusted endpoints because the vision service receives simulated camera frames. For the Jetson profile use

```sh
export GROENIE_VLM_URL=http://127.0.0.1:18200/v1
export GROENIE_VLM_MODEL=cosmos3-edge-int4
export GROENIE_PLANNER_URL=http://127.0.0.1:18080/v1
export GROENIE_PLANNER_MODEL=nemotron-e2b
GROENIE_NVIDIA=1 make explore SCENARIO=follow
```

The [advisor](../groenie/lab/advisor.py) samples at most once per three simulated seconds. Server latency can change the trajectory. The 100 Hz controller never waits for a response. It rejects unknown actions and discards results five simulated seconds after the source frame. Studio shows the latest model suggestion alongside the active behaviour. With inference disabled, unavailable or stale, local depth and tracking rules keep running. Record a session to replay its actual decisions.

## What the robot measures

The v02 controller integrates the body gyro from the upright start, checks sole loads, ramps stride amplitude and uses unequal left and right strides to steer. The head counter-rotates with the gait. Sustained loss of support requests a stop. A balance limit ends the simulation. The robot cannot get back up on its own.

v03 adds a 30-weight tanh policy trained by augmented random search. Ten observations include orientation, angular velocity, sole load asymmetry, stride phase, commands and loss of support. Three bounded residuals adjust hip pitch, ankle pitch and hip roll. A separate ankle response compensates for large pitch disturbances. The Pollen ONNX policies remain available in the [lab](lab.md) for comparison.

v04 integrates stance-foot displacement from joint encoders, gyro orientation and sole contact in 30 cm cells. Its short-term map resets every 60 s. Local turns favour less visited cells. Odometry drifts with slip. In Approach, the ball follows a scripted trajectory. A 10 Hz RGB tracker steers the head and the 8×8 range sensor limits forward motion. A missing target triggers a brief search. Target colours, poses and lighting are controlled. General object recognition, long-term mapping and real-world navigation remain unverified.

## Walking tests

```sh
make balance-train WORKERS=8
make balance-test WORKERS=8
make office-test
make office-browser
```

Training starts with zero residuals and varies head mass, supply, latency, friction, contact softness, transverse strips and lateral pushes. Paired perturbations use the same environment. Reward includes progress, alternating steps, drift, heading, tilt, impact, energy, flight time and abrupt changes in commands. The camera oscillation used for training is stronger than the final deployed correction. The ankle reflex is enabled after training. The selected [checkpoint](../model/v03/balance.json) came from iteration 19 of 24 with seed 42. A new run writes `build/office/candidate.json` and leaves the deployed checkpoint untouched.

`make balance-test` compares the deployed controllers in 231 runs and writes `build/office/validation.json`. Open **Results** in Studio to compare the pass counts. Each command lasts 9.6 s plus settling. A pass requires a stable stop, over 80 cm of forward progress, under 15 cm of lateral drift and less than 15° of heading error. This catches robots that merely stop against a strip.

| Condition | v01 | v02 | v03 |
| --- | ---: | ---: | ---: |
| Level, 16 / 20 / 24 ms | 3/3 | 3/3 | 3/3 |
| Lateral push at 12 gait phases | 7/12 | 6/12 | 9/12 |
| 3 mm strip, development positions | 1/10 | 1/10 | 8/10 |
| 5 mm strip, development positions | 0/10 | 0/10 | 3/10 |
| 3 mm strip, new random configurations | 3/12 | 2/12 | 9/12 |
| 5 mm strip, new random configurations | 1/12 | 0/12 | 2/12 |
| All conditions, including changes in friction, mass, contact softness and voltage | 32/77 | 30/77 | 51/77 |

The independent configurations vary strip position, head mass, voltage, delay and friction with seed 20261223. At 20 ms on level ground, v03 travelled 1.027 m with 13.5 mm lateral drift versus 1.017 m and 5.6 mm for v01. Head tilt variation fell from 3.65° to 2.50° using the small-angle estimate from the head rotation matrix. The 5 mm strip remains unreliable. All results are simulated.
