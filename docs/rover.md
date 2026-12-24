# Rover · v16

Groenie explores a small office, looks at nearby objects and tries to recognize them when they reappear. The **body is v01**. The console runs the v16 controller. All walking here runs in MuJoCo on CPU.

## Try it

After [setup](../README.md#quick-start), run `make rover` and open the URL printed in the terminal. Downloaded assets stay under `build/`. The server binds to loopback unless you add `TAILNET=1`. All connected browsers control the same robot. For local Cosmos captions and Nemotron planning, follow the [NVIDIA setup](autonomy.md#nvidia-inference) and start `make nvidia`.

**Follow** tracks the body. Drag to orbit and scroll to zoom. **Room** shows the full office. **Map** shows what Groenie has estimated from its sensors. The map and visual memory reset with each run. The sidebar shows the head camera, current activity, foot loads and servo bus voltage.

- **Free roam** runs continuously. **Show object** presents a cylinder in front of the camera. Choose a color, hide the sample and show it again. The controller receives pixels and range measurements. **Go home** requests a return to the start. **Resume** releases the request.
- **Follow a person** places a simulated walker in the aisle. Groenie uses the pink leg markers in the head image and the matching depth readings. The walker disappears for three seconds. To pass, Groenie must move forward over 55 cm, follow for over two seconds on each side of the gap and command a stop for at least 2.9 seconds during the gap. This measures following and reacquisition. It does not evaluate human recognition.
- **Object memory** is a 30 s test. The cylinder appears at 5 s and 18 s, for 7 s each time. The evaluator requires three fresh detections on each appearance, the same track ID, at least three observations during the gap and no false detections in the gap.
- **Round trip** runs for 150 s. The controller requests home at 60 cm of estimated displacement or at 75 s, whichever comes first. The evaluator requires at least 40 cm of actual outward displacement, a reported home arrival and a final distance within 25 cm of the start. Only the evaluator uses MuJoCo positions for scoring.
- **More tests** includes [vision tests and earlier controllers](office.md#experiments).

All three guided tests require a stable stop. A fall or collision ends the run. The final result stays visible until you select another run. **Pause** freezes the simulation clock for all viewers. **Record** starts a fresh, timed trial and **Stop** saves a partial recording. Open **Results** for MCAP downloads and benchmarks. For in-browser replay, install Foxglove with `make office-web` and restart the server.

You can also run the same checks from the terminal. The commands save MCAP and JSON files under `build/office/runs/` and return a nonzero exit code for a failed guided test.

```sh
make rover-record SCENARIO=memory DELAY=20
make rover-record SCENARIO=return DELAY=20
make rover-record SCENARIO=person DELAY=20
```

## Repeat a route

Select **Original** or **Layout 00** through **Layout 99** in Free roam. Changing the layout restarts the simulation. The same seed, servo delay and camera settings reproduce the same starting conditions. The first run below uses the full camera. The two suites use a smaller camera for throughput.

```sh
make rover SEED=42 DELAY=16
make rover-suite WORKERS=8
make rover-suite COUNT=6 TRIAL_SECONDS=150 HOME_AT=28 WORKERS=4
make rover-suite SEED=42 COUNT=6 TRIAL_SECONDS=240 HOME_AT=60 WORKERS=4
```

The suite runs seeds 0–99 for 60 seconds each, rotating the simulated bus delay through 16, 20 and 24 ms. Use `SEED` to change the first seed. A home trial requests a return at `HOME_AT` seconds. It requires at least 40 cm of outbound travel, a stable stop and a final error within 25 cm. The runner writes one row per trial to `build/office/layouts.jsonl`. A fall, contact or missed return produces a nonzero exit. The fast camera renders 160 × 90 pixels every 300 ms. The suite disables remote planning and the optional human detector. To run with 640 × 360 images at 10 Hz, pass `--full-camera` to `python -m tools.rover_suite` in the lab environment.

**Distance** sums the straight segments between positions sampled once per second. A pivot can add some distance. **Turning time** counts the Turn, Orient and Find path states. **Surveyed** counts reachable 10 cm grid cells crossed by low depth rays. The evaluator flood-fills the floor from the start, excluding obstacles with a 12 cm clearance radius and 33 cm height. A cell can be surveyed from across the room. The controller only receives its own estimated map. Neither the layout seed nor the evaluator’s positions enter the policy.

Groenie finished [100 one-minute trials and 12 return tests](office-trials.csv) without a fall or collision. Across layouts 00–99 the median path was 2.74 m, the median farthest distance from the start was 2.08 m and the median turning time was 18.1%.

| Layouts | Return request | Peak displacement before request | Final error | Within 25 cm |
| --- | ---: | ---: | ---: | ---: |
| 00–05 | 28 s | 0.99–1.78 m | 16.9–22.6 cm | 6/6 |
| 42–47 | 60 s | 1.87–3.15 m | 12.2–24.6 cm | 6/6 |

At 20 ms, a [four-minute run](free-roam.csv) with the full camera covered 7.61 m and spent 16.9% of its time turning. During v12 development a separate 15-minute run with the fast camera and repeated object presentations covered 32.01 m, surveyed 96.6% of the reachable area and spent 25.5% of its time turning. The long run missed the 20% turning target.

## What runs where

| Version | Computation | Limits |
| --- | --- | --- |
| v07 | The [v06 Isaac Lab base](autonomy.md#autonomy--v06) supplies learned walking features and obstacle avoidance. A Groenie PPO actor selects seven residual actions from direction, attitude, support and recurrent activity. A camera stabilizer and balance branch were optimized in MuJoCo. | The original actors are frozen. The leg network runs at 100 Hz. PPO updates every 72 ticks or on a skill change. Forward travel and pivots are automatic. Reverse and side steps are separate experimental skills on the test floor. |
| v08 | An RGB segmentation network locates spheres, cubes and cylinders. Shape, chroma and angular motion associate detections. Gyro and joint angles stabilize bearings. Only ToF rays projected onto the mask estimate object range. Cosmos3-Edge can name the crops. | Simulated objects only. Similar appearances can merge and occlusion can split tracks. The 16-track memory has no biometric identifiers. A missing depth measurement vetoes approach. |
| v09 | Stance-foot odometry and gyro heading place ToF scans in an 8 cm occupancy grid. Small scan matches correct translation. Dijkstra routing uses inflated obstacles, frontier cells, home and remembered object standoffs. | A local map with drift. There is no global relocalization. Downward rays can flag missing floor and low obstacles, with blind spots near the feet. This is insufficient for real stairs. |
| v10 | Curiosity, familiarity, caution, boredom, fatigue and social attention evolve from observations and effort. They affect scanning, rests, LED colour and smile. Nemotron sees these values and can choose a grounded watch, approach, search or roam goal. | A deterministic state model. The language model has no direct servo access. Without the servers, local vision selects an unfamiliar shape to inspect. |
| v11 | [Sensor firmware and passive hardware observer](../hardware/v11.md), motor reference logging, calibration checks, fault injection and a simulated USB round trip. | No physical walking output. Board timing, sensor placement, loads and power margins require measurement. |
| v12 | The planner remembers visits and scores the boundary between mapped and unknown space. It keeps a destination across scans when the path stays open. | Turns can still dominate in narrow passages. A clear shortcut must pass the grid clearance and corner checks. |
| v13 | A seeded generator places six groups of furniture and varies the starting position. MuJoCo, the browser and Foxglove use the same geometry. | The office footprint and two starting aisles stay fixed. |
| v15 | Two distinct visual observations and matching depth readings enable following. The obstacle policy and floor veto still apply. | The guided walker uses color. The optional person detector runs separately. Neither tracks identity across a crowd. |
| v16 | At 24 ms the controller selects a CPU-fitted forward policy and balance gains. At 16 and 20 ms it retains the earlier weights. Both use the same frozen Isaac Lab actors. | The slow profile caps travel at 7.6 cm/s in the office. Recovery ends the trial. |

`make people-setup` installs the optional [MediaPipe hand recognizer](https://developers.google.com/edge/mediapipe/solutions/vision/gesture_recognizer) and EfficientDet Lite0 into a separate Python environment. Restart Studio after setup. A single person with recent depth can initiate following at 0.88–2.4 m. Groenie brakes at 0.72 m, on target loss, or when the floor is uncertain. A visible hand takes priority. An open palm requests a three-second pause, a thumbs-up prompts a nod and a raised finger directs gaze upward. The office contains no real human. To test the worker on your own images, run `build/people/env/bin/python tools/people.py photo.jpg`. Set `GROENIE_PEOPLE=0` to disable it. The simulator never opens a webcam.

## Verification

| Command | What it checks |
| --- | --- |
| `make verify` | Controller, physics, telemetry and Chromium tests for installed scenarios. |
| `make office-test` | Offline perception, occlusion, mapping, recovery, simulation and replay. No downloaded actors required. |
| `make rover-test WORKERS=8` | After Isaac setup, checks five directions at three servo delays, simulated sensor frames, 77 walking courses and nine sequences of 48 changing commands. |
| `make terrain-test WORKERS=8` | Compare v07 and v16 on 48 additional 24 ms threshold crossings with identical perturbations. |
| `make rover-demo` | Records two presentations of the same object. Set `GROENIE_NVIDIA=1` with running inference endpoints to include the planner. Output goes to `build/office/runs/`. |
| `make rover-endurance` | A continuous 1,800 s trial with 100 Hz control, 10 Hz ToF and a 160×90 camera every 300 ms. Local perception, no human detector. Fails on contact, a fall, or less than 18 m of accumulated travel sampled at 1 Hz. |
| `make fixture-test` | Runs the packet decoder, synthetic power checks and the learned controller for 650 ticks. |

Inspect `/groenie/ppo`, `/groenie/neural`, `/groenie/objects`, `/groenie/map`, `/groenie/eye` and `/groenie/state` in Foxglove. The `/groenie/experiment` channel records the scenario, layout seed (−1 for the original), gait profile and weight fingerprints. The walking reports are `build/office/v07.json`, `build/office/v16.json` and `build/office/thresholds.json`. The endurance runner writes 30-second samples to `build/office/endurance-20.jsonl`. Use `DELAY=16` or `DELAY=24` for the other servo settings.

The robot measures displacement while it turns. When repeated pivots accumulate more than 3.7 radians within 22 cm, the planner temporarily gives up the blocked route. It picks a consistent turn direction, checks the floor and corridor again and resumes frontier planning once it has moved clear. The `detours` counter in the state stream shows how often this happens.

On the way out, Groenie records a position estimate every 14 cm. On the way home it steers toward earlier points on that trail while the grid has a path. Outside the trail it follows the grid route. The slow bus profile limits return speed to 6.5 cm/s.

One failure involved a 45 mm desk leg. Successive depth rays passed on either side of the leg and marked its 80 mm map cell as free. A separate brake now remembers isolated obstacles for seven seconds after repeated hits. It checks a 20 cm wide strip in front of the hood. A post that never returned a reading can still escape detection.

Run `make office-clip SCENARIO=person` after Isaac setup to save `build/office/person.mp4`. The external view hides the desks nearest the spectator camera. The inset shows the head camera with the complete scene.

### Walking measurements

Each controller runs the same 77 MuJoCo courses on the current v01 geometry. A pass requires a stable stop, more than 80 cm forward, less than 15 cm of lateral drift and less than 15° of heading error. The flat walking test requests 10.6 cm/s for 9.6 seconds. Free roam uses lower speeds.

| Controller | Passed | Falls | 5 mm strips | Level floor at 20 ms | Lateral drift | Heading error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| v01 | 34/77 | 31 | 2/22 | 1.016 m | 10 mm | 0.41° |
| v02 | 34/77 | 26 | 1/22 | 1.016 m | 12 mm | 0.32° |
| v03 | 49/77 | 16 | 3/22 | 1.025 m | 23 mm | 0.32° |
| v06 | 60/77 | 8 | 9/22 | 1.010 m | 27 mm | 0.73° |
| v07 | 56/77 | 9 | 8/22 | 1.042 m | 45 mm | 0.18° |
| v16 | 57/77 | 9 | 9/22 | 1.042 m | 45 mm | 0.18° |

**Known failure.** At 24 ms of servo delay, v07 and v16 fall during the level test. Both finish at 16 and 20 ms. The two controllers share weights at those delays. The earlier v16 result of 64/77 used the leg geometry before the screw recesses were cut. Even a small change in inertia can affect the outcome.

Use `make balance-test` for v01–v03, `make neural-test` for v06 and `make rover-test` for v07 and v16. The last command writes both reports and returns an error on the failed level test. In the separate 48-run threshold test at 24 ms, v16 passed 31 courses with six falls. v07 passed 24 with twelve falls.

[Recovery](../groenie/lab/recovery.py) makes one simulation-only attempt after a live fall. A stationary back pose triggers a roll, then a second inertial check before the original front rise. Unsupported poses stop. Both starting poses recovered at 16, 20 and 24 ms on a level floor. Even a successful recovery ends the trial and counts as a fall. The search did not model shell damage or cable strain.

## Retrain on CPU

After Isaac setup, use `make rover-train WORKERS=8` and `make masks-train WORKERS=4`. These create a separate environment and write candidates under `build/learning`. No command overwrites deployed weights.

- `make terrain-fit WORKERS=8` runs a seeded cross-entropy search over the v07 actor’s forward column and balance gains. Each generation evaluates 24 candidates on five simulated courses. The 24 ms profile uses `build/learning/terrain/09.json` from the tenth generation. The original weights remain available for comparison.
- `OPENBLAS_NUM_THREADS=1 uv run --locked --extra lab python -m tools.train_recovery --roll --workers 4` tests 64 roll sequences. Of those that recover at all three delays, it saves the one with the lowest peak load to `build/learning/roll.json`. Candidate 32 reproduced the deployed sequence.
- PPO samples four 72-tick segments per rollout across five skills, with randomized servo delay, mass, supply, friction, carpet and floor strips. Training uses a value network, generalized advantage estimation and clipped probability ratios. The selected checkpoint was update 30 of 60 with 4,779 segments. Two cross-entropy searches fit camera and balance parameters. Outputs are `stabilized.json` and a separate `rise.json`.
- MuJoCo provides offline pixel labels for 3,072 randomized images. Training uses 2,560 images. The remaining 512 cover two camera distributions. Held-out pixel IoU at step 2,600 was 0.876 for spheres, 0.875 for cubes and 0.740 for cylinders. The output is `masks.onnx`. Real camera performance is unknown.

Keep downloaded weights in the ignored build directory. The [upstream links and model terms](autonomy.md#nvidia-inference) apply to the NVIDIA components. Only Groenie-specific weights are committed.
