# Rover · v11

Groenie explores a small office, looks at nearby objects and tries to recognize them when they reappear. The **body is v01**. Versions v07 through v11 describe the controllers, perception, mapping and bench tools. All walking here runs in MuJoCo on CPU.

## Try it

Run `make rover` with the [Ubuntu prerequisites](../README.md#quick-start) and open [the console](http://127.0.0.1:8768/). Downloaded assets stay under `build/`. The server binds to loopback unless you add `TAILNET=1`. All connected browsers control the same robot. For local Cosmos captions and Nemotron planning, follow the [NVIDIA setup](autonomy.md#nvidia-inference) and start `make nvidia`.

**Follow** tracks the body. Drag to orbit and scroll to zoom. **Room** shows the full office. **Map** shows what Groenie has estimated from its sensors. The map and visual memory reset with each run. The sidebar shows the head camera, current activity, foot loads and servo bus voltage.

- **Free roam** runs continuously. **Show object** presents a cylinder in front of the camera. Choose a color, hide the sample and show it again. The controller receives pixels and range measurements. **Go home** requests a return to the start. **Resume** releases the request.
- **Object memory** is a 30 s test. The cylinder appears at 5 s and 18 s, for 7 s each time. The evaluator requires three fresh detections on each appearance, the same track ID, at least three observations during the gap and no false detections in the gap.
- **Round trip** runs for 150 s. The controller requests home at 60 cm of estimated displacement or at 75 s, whichever comes first. The evaluator requires at least 40 cm of actual outward displacement, a reported home arrival and a final distance within 25 cm of the start. Only the evaluator uses MuJoCo positions for scoring.
- **More tests** includes [vision tests and earlier controllers](office.md#experiments).

Both guided tests require a stable stop. A fall or collision ends the run. The final result stays visible until you select another run. **Pause** freezes the simulation clock for all viewers. **Record** starts a fresh, timed trial and **Stop** saves a partial recording. Open **Results** for MCAP downloads and benchmarks. For in-browser replay, install Foxglove with `make office-web` and restart the server.

You can also run the same checks from the terminal. The commands save MCAP and JSON files under `build/office/runs/` and return a nonzero exit code for a failed guided test.

```sh
make rover-record SCENARIO=memory DELAY=20
make rover-record SCENARIO=return DELAY=20
```

## What runs where

| Version | Computation | Limits |
| --- | --- | --- |
| v07 | The [v06 Isaac Lab base](autonomy.md#autonomy--v06) supplies learned walking features and obstacle avoidance. A Groenie PPO actor selects seven residual actions from direction, attitude, support and recurrent activity. A camera stabilizer and balance branch were optimized in MuJoCo. | The original actors are frozen. The leg network runs at 100 Hz. PPO updates every 72 ticks or on a skill change. Forward travel and pivots are automatic. Reverse and side steps are separate experimental skills on the test floor. |
| v08 | An RGB segmentation network locates spheres, cubes and cylinders. Shape, chroma and angular motion associate detections. Gyro and joint angles stabilize bearings. Only ToF rays projected onto the mask estimate object range. Cosmos3-Edge can name the crops. | Simulated objects only. Similar appearances can merge and occlusion can split tracks. The 16-track memory has no biometric identifiers. A missing depth measurement vetoes approach. |
| v09 | Stance-foot odometry and gyro heading place ToF scans in an 8 cm occupancy grid. Small scan matches correct translation. Dijkstra routing uses inflated obstacles, frontier cells, home and remembered object standoffs. | A local map with drift. There is no global relocalization. Downward rays can flag missing floor and low obstacles, with blind spots near the feet. This is insufficient for real stairs. |
| v10 | Curiosity, familiarity, caution, boredom, fatigue and social attention evolve from observations and effort. They affect scanning, rests, LED colour and smile. Nemotron sees these values and can choose a grounded watch, approach, search or roam goal. | A deterministic state model. The language model has no direct servo access. Without the servers, local vision selects an unfamiliar shape to inspect. |
| v11 | [Sensor firmware and passive hardware observer](../hardware/v11.md), motor reference logging, calibration checks, fault injection and a simulated USB round trip. | No physical walking output. Board timing, sensor placement, loads and power margins require measurement. |

`make people-setup` installs the optional [MediaPipe hand recognizer](https://developers.google.com/edge/mediapipe/solutions/vision/gesture_recognizer) and EfficientDet Lite0 into a separate Python environment. Restart Studio after setup. A detected person or hand pauses travel and guides gaze. A thumbs-up prompts a nod and a raised finger directs gaze upward. The office contains no real human. To test the worker on your own images, run `build/people/env/bin/python tools/people.py photo.jpg`. Set `GROENIE_PEOPLE=0` to disable it. The simulator never opens a webcam.

## Verification

| Command | What it checks |
| --- | --- |
| `make verify` | Controller, physics, telemetry and Chromium tests for installed scenarios. |
| `make office-test` | Offline perception, occlusion, mapping, recovery, simulation and replay. No downloaded actors required. |
| `make rover-test WORKERS=8` | After Isaac setup, checks five directions at three servo delays, simulated sensor frames, 77 walking courses and nine sequences of 48 changing commands. |
| `make rover-demo` | Records two presentations of the same object. Set `GROENIE_NVIDIA=1` with running inference endpoints to include the planner. Output goes to `build/office/runs/`. |
| `make rover-endurance` | A continuous 1,800 s trial with 100 Hz control, 10 Hz ToF and a 160×90 camera every 300 ms. Local perception, no human detector. Fails on contact, a fall, or less than 18 m of accumulated travel sampled at 1 Hz. |
| `make fixture-test` | Runs the packet decoder, synthetic power checks and the learned controller for 650 ticks. |

Inspect `/groenie/ppo`, `/groenie/neural`, `/groenie/objects`, `/groenie/map`, `/groenie/eye` and `/groenie/state` in Foxglove. The experiment channel records the weight fingerprints. The validation report is `build/office/v07.json`. The endurance runner writes 30-second samples to `build/office/endurance-20.jsonl`. Use `DELAY=16` or `DELAY=24` for the other servo settings.

The robot measures displacement while it turns. When repeated pivots accumulate more than 3.7 radians within 22 cm, the planner temporarily gives up the blocked route. It picks a consistent turn direction, checks the floor and corridor again and resumes frontier planning once it has moved clear. The `detours` counter in the state stream shows how often this happens.

### Development measurements

These courses informed model selection. Passing requires a stable stop, more than 80 cm forward, less than 15 cm lateral drift and less than 15° final heading error.

| Measurement | v06 | v07 |
| --- | ---: | ---: |
| Courses passed | 63/77 | 61/77 |
| Falls | 7 | 4 |
| 5 mm strips | 11/22 | 10/22 |
| Level travel at 20 ms | 1.009 m | 1.043 m |
| Lateral drift | 34 mm | 52 mm |
| Heading error | 1.4° | 0.96° |
| Head tilt variation | 4.13° | 1.46° |

v07 passed all 12 push trials. At 20 ms, separate 5.2 s requests plus a 1.2 s stop produced 25.4 cm reverse, 19.8 cm left and 18.3 cm right. These skills use the dominant direction at a trained pace. They are unsuitable for blind travel around furniture. The office limits forward requests to 0.078 m/s and moving turns to 0.05 rad/s. With those limits, seeds 0 through 26 completed 1,296 command changes in 3,067 simulated seconds. Peak body tilt was 7.1°. These were 27 independent trials. To repeat the additional sets, use `OPENBLAS_NUM_THREADS=1 uv run --locked --extra lab python -m tools.neural_transitions --rover --first-seed 9` and the same command with seed 18.

[Recovery](../groenie/lab/recovery.py) makes one simulation-only attempt after a live fall. A cross-entropy search found a sequence for the settled positive-pitch pose. It succeeded at 16, 20 and 24 ms on a level floor. The opposite pose terminates without an attempt. Even a successful recovery ends the trial and counts as a fall. The search did not model shell damage or cable strain.

## Retrain on CPU

After Isaac setup, use `make rover-train WORKERS=8` and `make masks-train WORKERS=4`. These create a separate environment and write candidates under `build/learning`. No command overwrites deployed weights.

- PPO samples four 72-tick segments per rollout across five skills, with randomized servo delay, mass, supply, friction, carpet and floor strips. Training uses a value network, generalized advantage estimation and clipped probability ratios. The selected checkpoint was update 30 of 60 with 4,779 segments. Two cross-entropy searches fit camera and balance parameters. Outputs are `stabilized.json` and a separate `rise.json`.
- MuJoCo provides offline pixel labels for 3,072 randomized images. Training uses 2,560 images. The remaining 512 cover two camera distributions. Held-out pixel IoU at step 2,600 was 0.876 for spheres, 0.875 for cubes and 0.740 for cylinders. The output is `masks.onnx`. Real camera performance is unknown.

Keep downloaded weights in the ignored build directory. The [upstream links and model terms](autonomy.md#nvidia-inference) apply to the NVIDIA components. Only Groenie-specific weights are committed.
