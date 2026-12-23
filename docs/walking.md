# First steps in MuJoCo

Groenie takes 40 alternating steps over 1.054 m in the default flat-floor trial. It returns to a two-foot stance. This is an open-loop gait for the C09 simulation. There is no physical walk command, feedback correction, turning or fall recovery.

```bash
make walk
make walk-clip
make walk CYCLES=40
```

The first command writes a 100 Hz [trial](../tools/walk.py) to `build/walk/trace.csv` and `report.json`. The second also renders `walk.mp4` at 25 fps. Render-only floor marks are 100 mm apart. The camera follows the trunk. The body is free in MuJoCo and advances only through motor torques and contact. The lane removes the calibration ball, stand and card. It keeps gravity, friction, masses, the two 42 mm links, the XL330 drive model, 20 ms command delay and 2 ms solver step.

## Reproduce the fit

```bash
make walk-fit WORKERS=4
uv run --locked python -m tools.walk --profile build/walk/candidate.json
uv run --locked python -m tools.walk --voltage 4.8 --delay-ms 20 --out build/walk/low
```

[Cross-entropy search](../groenie/fit_walk.py) samples 48 candidates per generation for 24 generations with seed 42. Each plays four cycles in the free-base simulator. Eight elite samples update the mean and spread of nine gait parameters. A cycle lasts 480 ms. [Leg inverse kinematics](../groenie/walking.py) mirrors the swing and stance about the hip and scales the first and last half-cycle. The head and jaw targets stay at HOME. The search rewards forward displacement and alternating landings, penalizes drift, rotation, tilt, flight time, hard landings and rapid setpoint changes, and rejects falls and unstable stops. Runs write a new candidate under `build/`. The [selected profile](../model/mujoco/walk-c09.json) stays versioned. Different numeric libraries may produce different fits.

## Measurements

Each test below uses the selected profile, with 0.30 s of settling before the first command and 0.75 s to stop. Distance is the change in free-base position along −Y from the end of settling to the end of the trial. A step needs three consecutive samples with the entire sole above 1.5 mm, forward travel over 8 mm and a landing above 1 N. Counted steps alternate. A stable stop requires at least 150 ms with both feet loaded above 1 N, base speed under 10 mm/s and angular speed under 0.1 rad/s. Loads, clearances and bus voltage are sampled at 100 Hz and can miss substep peaks.

| Supply | Delay | Command time | Steps | Forward | Lateral | Final yaw | Peak foot load |
|---|---|---|---|---|---|---|---|
| 5.0 V | 20 ms | 9.6 s | 40 | 1.054 m | +16 mm | +1.62° | 28.7 N |
| 4.8 V | 20 ms | 9.6 s | 40 | 1.062 m | +27 mm | −0.16° | 33.2 N |
| 5.2 V | 20 ms | 9.6 s | 40 | 1.048 m | +95 mm | +9.38° | 28.3 N |
| 5.0 V | 24 ms | 9.6 s | 40 | 1.054 m | +16 mm | +1.62° | 41.7 N |
| 5.0 V | 20 ms | 19.2 s | 80 | 2.146 m | +47 mm | +0.57° | 28.7 N |

Maximum nominal trunk tilt was 6.83°. Both foot loads read under 0.1 N at one of the 960 command samples. The untuned seed moved 5 mm backward in the same 20-cycle trial. The optimized gait can still skid, especially during touchdown. The C09 model uses estimated inertias, mixed gearbox profiles and idealized contact geometry. Re-weigh and recalibrate for the assembled robot before using these results to inform any hardware experiment.
