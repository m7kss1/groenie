# Autonomous office experiments

The physical design stays at v01. The controller versions below all use the same free-standing MuJoCo body and XL330 simulation. No commands go to hardware.

The current default for `make nvidia` is [Rover v11](rover.md). Use `make nvidia SCENARIO=neural` to reproduce v06.

## Run locally

Follow the [Ubuntu setup](../README.md#quick-start). Open [the console](http://127.0.0.1:8768/) after starting one of these commands. Switch experiments from the top bar. **Record** saves the state, camera, contacts, joints and poses to MCAP. **Results** opens the replay.

| Command | Experiment |
| --- | --- |
| `make explore` | v04 explores the room and pauses to look around. |
| `make explore SCENARIO=follow` | v04 approaches an orange ball, stops to watch it, searches when it leaves and continues exploring. |
| `make office SCENARIO=v03` | v03 runs the trained balance corrections and ankle reflex. |
| `make office SCENARIO=v02` | v02 uses feedback control alone. |
| `make office` | v01 runs the original patrol for comparison. |

The commands above need no model servers. Add `TAILNET=1` to share a simulation on a trusted Tailscale network. Anyone who can reach the port can control it.

## Autonomy · v06

In **More tests**, **Autonomy** keeps exploring until the operator changes scenarios or a balance or contact limit ends the run. Studio starts another simulated run after a limit. **Record** starts a fresh 60 s trial with a stop at the end. Use **Show object** to offer the camera a new object.

* `make isaac-setup` downloads two NVIDIA Isaac Lab 6.2 MicroDuck checkpoints. [The importer](../tools/isaac_models.py) checks their SHA-256 digests and extracts the inference tensors into `build/isaac`. It uses CPU PyTorch once. [The runtime](../groenie/lab/neural.py) checks the converted weights and runs the networks with NumPy. Missing or modified weights prevent the scenario from starting.
* `make neural` uses both motion models without visual naming or target selection. For the full system use [NVIDIA inference](#nvidia-inference) below.
* `make neural-test WORKERS=8` tests turns, mirrored obstacles, a full office recording interval and the 77 walking trials. It writes `build/office/v06.json`. Results in Studio includes both this file and the earlier balance report.

### How it moves

1. **Cosmos3-Edge and Nemotron 3.5 Bolt** use the [visual memory](#discover--v05) to choose between exploring, inspecting, approaching and seeking. RGB proposals, object association, gaze and visited-cell estimates still use conventional code. Without the servers, the robot can keep exploring locally.
2. **IsaacContrib ObstacleAvoidance Flat** steers forward motion during exploration and approach. The [NVIDIA navigation policy](https://huggingface.co/blog/nvidia/microduck-obstacle-avoidance) processes 1,343 inputs at 50 Hz, including joint feedback, command history and ten samples of the 8×8 range sensor with masks and ages. The simulator updates the sensor at 10 Hz. We average the original and reflected predictions to reduce turn bias. Groenie uses the forward and yaw components. A close obstacle triggers braking and a local turn. Missing depth vetoes travel.
3. **IsaacMicroDuck Velocity Rough** supplies the frozen normalizer and first three ELU layers of the [Isaac Lab walking policy](https://huggingface.co/blog/nvidia/microduck-isaac-lab-sim-to-real). The original 14-output layer produced excessive heading drift on this body. A [Groenie recurrent head](../model/v06/walk.npz) combines the 128 features with memory, motion intent and support. It predicts three state values and ten leg joint offsets at 100 Hz. A second learned branch uses body pitch and gyro feedback. Heading feedback, a neutral rest pose, servo limits and loss-of-support checks remain active. There is no gait clock, inverse kinematics or v03 controller in the live leg path.

Autonomous runs limit speed to 0.086 m/s, yaw to 0.10 rad/s while walking and 0.16 rad/s in a pivot. The controller finishes braking before changing between walking and pivoting. The heavy camera has a narrower range in motion. Recent turning attenuates the balance branch trained on straight strips. At rest an accelerometer correction limits gyro drift. These command and sensor filters stay outside the leg networks.

In Foxglove, `/groenie/neural` samples the observation, memory, leg targets and steering output at 50 Hz. `/groenie/experiment` identifies the three weight files by digest. Compare targets against delayed positions, current and torque in `/groenie/joints`. The ground-truth path shows the last minute.

### Reproduce the controller

After `make isaac-setup`, run `make neural-train WORKERS=8`. [The teacher](../groenie/lab/demonstrations.py) uses v03 in 120 randomized MuJoCo trials, including changes in speed, turns, stops, latency, friction, contact softness, mass and supply voltage. [Training](../tools/train_walk.py) fits the recurrent head on 90,526 demonstrations for 5,000 optimizer steps. [Cross-entropy search](../groenie/lab/refine.py) then fits the six balance weights for 18 generations on level ground and raised strips. Each generation evaluates 22 candidates on four courses. Outputs stay in `build/isaac/candidate.npz` and `build/isaac/refined.npz`. The deployed model stays unchanged.

`make neural-stress WORKERS=8` exercises the autonomous command limits over nine long sequences of 48 requests each. It alternates forward motion, looking, watching, seeking and turning, with noisy steering and delays of 16, 20 and 24 ms. Each trial stops on a 0.45 rad tilt or if the trunk drops below 85 mm. The floor is flat and the requests replace vision and planning for this test.

## NVIDIA inference

Groenie reuses the planner and vision model from [NVIDIA's Microduck example](https://huggingface.co/blog/nvidia/from-prompt-to-action-agentic-control-of-microduck). The [upstream profile](https://github.com/NVIDIA-AI-IOT/Microduck-with-Jetson/blob/38ff56860f17774df2b0a96eb1a92da6d57a4b5c/config/models/jetson-hil.json) separates model inference from walking. This implementation keeps MuJoCo and runs both models locally on a Linux x86-64 CPU.

```sh
make nvidia-setup WORKERS=4
make nvidia
# In another terminal, with both services running
make nvidia-test
```

Setup downloads about 12 GB of model weights plus dependencies and builds llama.cpp. Allow 20 GB of storage and 24 GB of available RAM. Set `GROENIE_MODELS` to the same directory for setup and launch to override `build/nvidia`. The two servers bind to loopback. `make nvidia` starts Free roam on Rover v11. Use `make nvidia SCENARIO=discover` for the earlier controller. Use `make nvidia SCENARIO=follow` for the moving ball or `make nvidia SCENARIO=explore` for the v04 explorer. Stop the previous office server first or select a different `OFFICE_PORT`.

* [Cosmos3-Edge](https://huggingface.co/nvidia/Cosmos3-Edge/tree/09e9b1216e26fbd0e7e3e8472b0b5e5953335c81) uses the Transformers reasoning tower in FP32 on CPU. In Discover it names crops from the head camera. The two v04 experiments still use three scene labels. The image generation components are unused.
* [Nemotron 3.5 Bolt E2B](https://huggingface.co/nvidia/NVIDIA-Nemotron-3.5-Bolt-E2B-2GB/tree/2d9e14bfc11f514814d65fd3c1f7126ded6cc524) uses the same Q4_K_M weights as the Jetson example. In Discover it selects an action and a specific visual track from current observations and short-term memory. The navigation controller can slow down, stop or veto an approach.
* [Download script](../tools/nvidia_models.sh) pins revisions and verifies weight hashes. The weights remain subject to the model cards' respective terms. The repository includes only the locally trained Groenie parameters.

For existing servers, use [NVIDIA's compatible image-chat API](https://github.com/NVIDIA-AI-IOT/Microduck-with-Jetson/blob/38ff56860f17774df2b0a96eb1a92da6d57a4b5c/docs/vlm-setup.md). Set the URLs to trusted endpoints because the vision service receives simulated camera frames. For the Jetson profile use

```sh
export GROENIE_VLM_URL=http://127.0.0.1:18200/v1
export GROENIE_VLM_MODEL=cosmos3-edge-int4
export GROENIE_PLANNER_URL=http://127.0.0.1:18080/v1
export GROENIE_PLANNER_MODEL=nemotron-e2b
make isaac-setup
GROENIE_NVIDIA=1 make neural
```

## Discover · v05

Open **Discover** and let Groenie look around. The camera faces two objects on the floor. Pick a colour and press **Show object** to hold up a cylinder where the camera points. **Hide object** removes it. Try a second colour or show the first one again. No message about this event, its position, shape or colour reaches the controller. **Record** starts a fresh 60 s trial and keeps the controls available. The MCAP includes the model suggestions, the executed motion and the camera.

1. At 10 Hz the [tracker](../groenie/lab/discovery.py) extracts compact surfaces separated by colour edges. It associates regions across frames by appearance and bearing. The robot can pause for a new feature near the centre of its view.
2. Cosmos describes up to two unlabelled crops per request batch without a vocabulary of object names. Memory holds up to 16 tracks, including their last bearing and time spent looking at them. It resets with each trial.
3. The [planner](../groenie/lab/advisor.py) receives up to six recently seen items, familiarity, visibility, previous action and clearance. It can watch a visible object, approach one with room ahead, turn to search at a remembered bearing, or continue exploring. A brief explanation in Studio comes from Nemotron. The phase shows what the robot actually does.
4. The v03 balance controller and v04 navigation keep running at 100 Hz. Depth checks and ongoing obstacle turns take priority. Approaches need a current visual match. Labels and goals older than five simulated seconds are discarded. With the models disabled, the robot explores locally without naming or selecting objects.

Run `make nvidia-test` against both local servers. It checks the v04 distance response, then keeps the v05 image and distance fixed while swapping which item has already been studied. The test expects the preferred target to switch. Offline CI checks tracking, lost targets, invalid actions, timeouts and the presentation controls. It does not download the models.

This is short-term visual memory. Similar colours can be confused, and furniture details can produce spurious descriptions or duplicate tracks. Seeking turns toward a remembered direction. It does not plan a route back to a known world position. Inference time affects the live trajectory, so use a recorded trial for an exact replay.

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

| Condition | v01 | v02 | v03 | v06 |
| --- | ---: | ---: | ---: | ---: |
| Level, 16 / 20 / 24 ms | 3/3 | 3/3 | 3/3 | 3/3 |
| Lateral push at 12 gait phases | 7/12 | 6/12 | 9/12 | 12/12 |
| 3 mm strip, development positions | 1/10 | 1/10 | 8/10 | 8/10 |
| 5 mm strip, development positions | 0/10 | 0/10 | 3/10 | 5/10 |
| 3 mm strip, new random configurations | 3/12 | 2/12 | 9/12 | 11/12 |
| 5 mm strip, new random configurations | 1/12 | 0/12 | 2/12 | 6/12 |
| All conditions, including changes in friction, mass, contact softness and voltage | 32/77 | 30/77 | 51/77 | 63/77 |

The independent configurations vary strip position, head mass, voltage, delay and friction with seed 20261223. At 20 ms on level ground, v03 travelled 1.027 m with 13.5 mm lateral drift versus 1.017 m and 5.6 mm for v01. Head tilt variation fell from 3.65° to 2.50° using the small-angle estimate from the head rotation matrix. The 5 mm strip remains unreliable. All results are simulated.

On the straight walking benchmark at 0.106 m/s and 20 ms, v06 travelled 1.009 m with 34 mm of lateral drift, 1.4° of heading error and 4.13° of head tilt variation. Head stability is worse than v03. The v06 controller passed 63 of 77 cases, with seven falls. The 5 mm strips remain difficult at 11 passes out of 22. These are development benchmarks used to compare candidates. They do not predict physical reliability.
