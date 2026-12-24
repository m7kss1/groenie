# Groenie office simulator

Start with [Rover v16](rover.md) in the 8 × 6 m office. [Autonomy](autonomy.md) covers v02 through v06, the moving camera and NVIDIA setup. The two 3D views, head camera, force plot and live state share one simulation clock. Select **Results** to compare walking profiles or open a previous run in a separate tab.

![The robot centring the blue cube while an orange ball crosses its field of view](office.png)

## Start the lab

Use a Linux x86-64 machine with Git, curl, Bash, GNU Make, CMake, a C++ compiler, uv and EGL. Mesa software rendering works on a headless host. On Ubuntu the graphics packages are `libegl1 libegl-mesa0 libgl1 libgl1-mesa-dri`.

```sh
make rover
```

Open the URL printed by `make rover` in a browser with WebGL2 support. The first launch fetches the pinned [Three.js modules](../tools/console_assets.sh) and the Isaac Lab weights. The browser loads assets from the simulation host. The server sends link poses at 25 Hz and camera images at 5 Hz. The local renderer interpolates between poses. Foxglove consumes the same telemetry through a separate WebSocket.

| Action | Command |
| --- | --- |
| Share one simulation over Tailscale | `make rover TAILNET=1` |
| Start with a moving ball | `make office SCENARIO=track` |
| Record all installed experiments without the browser | `make office-record SCENARIO=all DELAY=20` |
| Film a run with a separate MuJoCo camera | `make office-clip SCENARIO=recover` |
| Install the optional Foxglove client | `make office-web` |

The server binds to loopback by default. Tailscale mode adds only the device's Tailnet IPv4 address. The terminal prints the URL. Anyone with access to that port can switch the shared run, start or stop recording and read the recordings. Restrict access to trusted peers with Tailnet rules. Keep this historical client off the public internet.

## Experiments

| Button | CLI value | Duration | What to watch |
| --- | --- | ---: | --- |
| Free roam | `rover` | Continuous live, 60 s recorded | Inspect the map, present objects or request home. |
| Object memory | `memory` | 30 s | Check the tracking ID before and after a 6 s absence. |
| Follow a person | `person` | 34 s | Track pink leg markers, stop for a three-second absence and resume following. |
| Round trip | `return` | 150 s | Compare actual displacement and the final distance from the start. |
| Autonomy | `neural` | Continuous live, 60 s recorded | Use `make nvidia SCENARIO=neural` for v06 or `make isaac-setup neural` for walking and obstacle avoidance alone. |
| Discover | `discover` | 60 s | Start with `make nvidia SCENARIO=discover`. Show an object of your chosen colour and watch the robot select targets from visual memory. |
| Explore | `explore` | 60 s | v04 estimates visited cells, surveys the room and chooses turns. |
| Approach | `follow` | 60 s | v04 approaches a moving ball, stops, searches and resumes exploration. |
| Balance | `v03` | 60 s | Test the trained feedback policy and ankle reflex. |
| Stride | `v02` | 60 s | Test the variable stride, IMU feedback and head stabilisation. |
| Patrol | `office` | 60 s | A slatted planter triggers braking. A trunk gyro ends the turn. Watch the feet approach chair casters. |
| Follow ball | `track` | 14 s | The orange target changes height, distance and bearing. The robot aims its head from the image. |
| Occlusion | `recover` | 14 s | A solid screen repeatedly hides the ball. The controller holds its last bearing for 350 ms, searches and reacquires it. |
| Pick blue | `select` | 14 s | The blue cube stays selected as an orange ball passes through the camera view. |

Press a scenario to restart it. Changing the delay resets the episode. **Record** starts a fresh, bounded trial. **Stop** saves a partial-length recording. Free roam restarts after a terminal event. Guided tests and recordings hold their last frame. During recording, scenario switches are blocked. Results lists the latest 30 files. Older files remain in `build/office/runs/`. Recording requires at least 1 GB of free storage.

Follow ball, Occlusion and Pick blue keep Groenie standing. The objects follow scripted trajectories as if held up by a person. Image processing at 10 Hz measures the centroid of saturated pixels of the selected colour. Head yaw and pitch corrections use the measured joint angles, camera field of view and pixel error. The controller has no access to the object's simulated position. Similar colours, lighting changes and unfamiliar shapes remain untested. Coverage counts detections across all sampled images including occlusions. Error is measured only on frames with a detection. An error of −1 means no detection. The first lock counts as an acquisition.

## Motion and instrumentation

[Office geometry](../groenie/lab/office.py) supplies both MuJoCo and the exported GLB. The room has eight desks, office chairs, a lounge, a meeting table, plants and low cutaway perimeter walls. Furniture is fixed. MuJoCo handles contacts, camera projection and 64 ideal range rays. Decorative details can be visible without adding collision volume. The 16 moving CAD links are embedded in MCAP and attached to live body transforms.

The v01 profile uses the XL330 simulation with delay, voltage and torque limits. [Patrol](../groenie/lab/patrol.py) retimes foot lift and lateral weight transfer for forward walking and retains the calibrated turning gait. The head tips down during walking to see low obstacles. A range under 35 cm initiates braking. The robot rechecks after turning. A furniture contact at any physics substep or a balance limit ends the trial. The path overlay is for evaluation. The controller does not plan from a map. The original v01 baseline and the Pollen ONNX experiments remain available in the [policy lab](lab.md).

| Data | Rate |
| --- | ---: |
| Physics and contact checks | 500 Hz |
| Joint targets | 100 Hz |
| `/groenie/state`, `/groenie/joints`, `/groenie/imu`, `/groenie/neural` (v06 and Rover) | 50 Hz |
| `/groenie/tf`, `/groenie/view` | 25 Hz |
| `/groenie/eye`, `/groenie/tof`, `/groenie/depth`, `/groenie/focus`, `/groenie/path` | 5 Hz |
| `/groenie/scene` | Once per run and on live subscription |

The 50 Hz force plot can miss short peaks. The comparison uses the maximum sole sensor sample across all 500 Hz substeps. Lift is the median of peak sole clearances over 40 half-cycles. Drift is signed sideways displacement. Tilt is the maximum trunk angle from vertical. The level-ground comparison uses the same HOME pose and 20 cycles at each delay, with the head neutral. Patrol additionally moves the head and turns.

## Verification

```sh
make test
make office-test
make office-browser
```

* `make neural-test` runs the v06 checkpoints and adds a v06 column to the walking results. Run `make isaac-setup` first.
* `make test` runs controller tests, lint, formatting and Python checks.
* `make office-test` tests all three delays in a furnished scene, forces a collision to check the stop condition, tests tracking and recovery from rendered images, validates MCAP range requests and exercises WebSocket subscriptions. It also compares the baseline and office gait. Outputs are `build/office/tests.xml` and `build/office/benchmark.json`.
* `make office-browser` uses headless Chromium and a separate loopback simulation with temporary recordings. It checks Studio panels, switching targets, recording and opening the replay.
* `make office-record SCENARIO=all` creates self-contained MCAP files, JSON summaries and `build/office/office.glb`. The real-time server can stay online during these experiments.

Run `make balance-test` for uneven surfaces, voltage, head mass, friction and lateral pushes. Moving people, cable forces and real servo tolerances need separate experiments. All profiles here are simulation-only.

## Foxglove Studio

Run `make office-web` and restart Rover. The **Foxglove** link opens the full client in another tab. Recording and downloading MCAP files work without the client.

The [build script](../tools/build_studio.sh) pins a [mirror of the open-source Foxglove Studio 1.86 code](https://github.com/min-zou/foxglove/tree/a65add813d0c1271a21a023a08fd66252dc9a054) and verifies the source archive, tooling and Git LFS objects. It ships the MPL-2.0 license, a source pointer and the adjusted default sidebar source alongside the client. This is the historical web app with local layouts and panels. Cloud accounts, hosted sharing and the commercial platform are outside this deployment.

On the simulation server, `/studio` opens the standalone client and `/replay` loads the latest patrol. Download the layout from `/layout.json` or read the run summary at `/report.json`.

The Foxglove client connects through the read-only [Foxglove WebSocket v1 protocol](https://github.com/foxglove/ws-protocol/blob/main/docs/spec.md) at `/ws`. The separate lab's SDK endpoint stays on port 8767. Each connected client receives cached topic values on subscription. Slow live clients can skip frames. Use MCAP for exact sample timing.

For a persistent Tailnet service, first prepare the robot, motion models and browser assets. The [example user unit](../integrations/groenie-office.service) assumes a checkout at `~/groenie` and uv under `~/.local/bin`.

```sh
make hardware-model rover-models console-assets
# Optional Foxglove client and baseline gait report
make office-web office-benchmark
UV_PROJECT_ENVIRONMENT=build/lab/venv uv sync --locked --extra lab
mkdir -p ~/.config/systemd/user
cp integrations/groenie-office.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now groenie-office
```

## Design references

NVIDIA's [Isaac Sim office navigation tutorial](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_multi_navigation.html) illustrates why the robot's sensor height matters for obstacle geometry. [Habitat's camera tutorial](https://aihabitat.org/docs/habitat-lab/habitat-sim-demo.html) demonstrates paired colour and depth observations. This original office uses MuJoCo for both sensor modalities. Foxglove [SceneUpdate](https://docs.foxglove.dev/docs/sdk/schemas/scene-update) carries the scene geometry.
