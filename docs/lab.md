# Groenie Lab

The C10 lab runs one free-base MuJoCo simulation. The browser, Foxglove SDK and MCAP writer observe the same clock, robot and sensor samples. The C09 desk studio and the public Pages site remain separate. The lab has no motor bus, microphone, task runner or connection to a physical robot.

## Start

Use the [Ubuntu prerequisites](../README.md#quick-start) on the `feature/walking` branch. The first launch builds C10, installs the optional lab dependencies, and downloads two small ONNX files. No GPU or ROS installation is required.

```bash
make lab
# Share with machines on the same Tailscale network instead
make lab TAILNET=1
```

Open [the dashboard](http://127.0.0.1:8766/) or use the printed Tailscale URL. Override `LAB_PORT` and `FOXGLOVE_PORT` to change the defaults. The process binds only to loopback and, when requested, the local Tailscale IPv4 address. Anyone who can reach the HTTP port can control this shared simulation and download recordings. Restrict access with your tailnet policy.

## Try a run

1. **Move ball** slides the orange target in the live desk scene. The controller measures its bearing from rendered RGB. Press **Run & record** with **Track the ball** selected to repeat the same two target movements in a 12 s trial. Person recognition and tracking arbitrary objects remain future work.
2. Select **Groenie · Fitted gait** for a baseline. This reproduces the [fitted C10 profile](../model/C10/walk.json) for 20 cycles. It has a fixed stride and no speed input.
3. Select **Microduck · Alpha Walk** or **Microduck · VelStand**, then try a forward request of 0, 0.1 or 0.2 m/s. Keep the 20 ms drive delay for the first comparison. Change it to 16 or 24 ms to measure sensitivity. The distant test card gives the eye a landmark. The walking policies receive no object coordinates or camera frames.
4. Use **Stop recording** to end a trial early. A completed trial returns to the live desk after two seconds. **Play** reads the actual MCAP, so pausing or scrubbing a replay does not rerun physics. Share the browser URL while replaying to open that recording directly on another machine with access to the lab.

The walking tests hold HOME for 300 ms, run for 9.6 s and allow 1.5 s to stop. ONNX trials keep the same network active while commanding zero speed. A tilt over 45° or a base height below 75 mm stops the run. *Settled* means the final 150 ms had both feet above 1 N, base speed under 0.01 m/s and angular speed under 0.1 rad/s. Check displacement, heading and the number of clipped control ticks as well. A stationary controller can pass the stop test while ignoring a motion request.

## Inspect in Foxglove

Choose **Open Foxglove** with the [desktop client](https://foxglove.dev/download) installed or create a Foxglove WebSocket connection to `ws://127.0.0.1:8767`. From another tailnet host use the address displayed above the recordings. The [Python SDK](https://docs.foxglove.dev/docs/sdk/guides/instrument-python) provides read-only telemetry. This uses the SDK's current WebSocket protocol. The browser dashboard works independently of the desktop app.

Use **Layout** to download the [panel configuration](../groenie/lab/layout.json) and import it through the Foxglove [layout menu](https://docs.foxglove.dev/docs/visualization/layouts). Drop a downloaded MCAP into the desktop app for offline plots. Native timestamps use a per-run epoch plus integer MuJoCo ticks. The simulation runs at 500 Hz with a 100 Hz controller. Wall-clock rendering delays do not change the recorded physics step.

| Topic under `/groenie/` | Rate | Contents |
| --- | ---: | --- |
| `eye` | 5 Hz | 640 × 360 JPEG, foxglove.CompressedImage |
| `tof`, `depth` | 5 Hz | 64 ranges in metres in row order, −1 for no return, and an 8 × 8 RGB preview |
| `tracking` | 5 Hz | In the ball scene, latest RGB detection, observation time, angles, interest and attention. Ignore angles when visible is false |
| `imu` | 50 Hz | Trunk and head accelerometers in m/s² and gyros in rad/s |
| `joints` | 50 Hz | All 15 angles, requested targets, delayed and clipped targets, torques and input currents |
| `policy` | 50 Hz during inference | 61 inputs and 14 named, unscaled joint offsets in rad |
| `tf`, `view` | 25 Hz | World-to-link transforms and a browser playback frame |
| `state` | 50 Hz | Phase, foot loads, bus voltage, displacement, heading, tilt and limit counter |
| `experiment` | 5 Hz | Trial ID, controller, model revision, weight digest and settings |

Telemetry includes simulator ground truth for evaluation. Each [Pollen policy](https://huggingface.co/pollen-robotics/microduck-policies/tree/9a27b7ae49d1d1fadfaeb8e0a4a783514319d8dc) sees angular velocity, ideal projected gravity, joint positions relative to HOME, velocities, previous actions and 13 command values. Only forward speed is varied. The [adapter](../groenie/lab/policy.py) maps joint names and rotates the IMU vectors into Pollen's coordinate convention. C10 keeps the jaw at HOME, all-plastic drive profiles, 5 V simulation and its own joint limits. Compare with [Microduck RL](https://github.com/pollen-robotics/microduck_rl) and the [Microduck runtime](https://github.com/pollen-robotics/microduck). These are isolated policy evaluations without the Pollen daemon, automatic recovery, switching or training.

## Batch recording

```bash
make lab-record
make lab-record MODE=alpha_walking SPEED=0.1 DELAY=24
make lab-test
```

Modes are `all`, `observe`, `gait`, `velstand` and `alpha_walking`. Weights are verified against pinned SHA-256 values before loading. The offline checks use a synthetic network, actual MuJoCo, an SDK socket and a decoded MCAP file. To rerun offline after setup, use `uv run --offline --locked --extra lab python -m groenie.lab record`.

The lab lists the latest 30 completed runs in `build/lab/runs/`. Each has a UTC identifier, an MCAP file and a JSON summary. A recording only becomes available after the writer closes. An interrupted write may leave a `.partial` file. No recording is deleted automatically. The live desk does not record until requested. A new recording requires 1 GB of available disk space.

## User service on Linux

The [systemd example](../integrations/groenie-lab.service) assumes a checkout at `~/groenie`, uv at `~/.local/bin/uv` and a configured Tailscale interface. It uses a separate environment and runs offline after preparation. Adjust the paths or omit `--tailnet` for local use.

```bash
make hardware-model lab-models
UV_PROJECT_ENVIRONMENT=build/lab/venv uv sync --locked --extra lab
install -Dm644 integrations/groenie-lab.service ~/.config/systemd/user/groenie-lab.service
systemctl --user daemon-reload
systemctl --user enable --now groenie-lab
systemctl --user status groenie-lab
```
