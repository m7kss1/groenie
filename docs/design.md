# Groenie C09 · Design and measurements

![C09 in Blender](GroenieC09.png)

The 155 mm wide head is a five-section loft with separate ears, a removable rim and a moving shutter behind the smile. The eye on the viewer's left holds the RGB camera. The patch on the right covers a depth sensor. The sprout fits a slot in the crown. See the [internal layout](C09-interior.png), [print and assembly guide](../model/C09/README.md) and [earlier revisions](../model/README.md).

## Motion in simulation

The [C++ controller](../firmware/controller.cpp) generates gaze, nods and weight shifts. The browser receives MuJoCo body poses. The local studio interpolates a live stream. The Pages site replays 291 samples of real simulated motion at 25 Hz without any backend. Neither requires a trained policy.

To separate physics from rendering, run `make motion`. All three experiments use identical geometry, controller and floor. After two seconds of settling, the script records ten seconds of idle behavior at 100 Hz with no speech, push or manual gaze command.

| Quantity | Legacy PD, idle motion | XL330, still | XL330, idle motion |
| --- | ---: | ---: | ---: |
| Commanded head yaw | −9.06…+26.67° | 0° | −9.06…+26.67° |
| Simulated head yaw | −9.05…+26.66° | within 0.001° of zero | −8.86…+26.42° |
| Peak yaw speed | 113.55°/s | &lt;0.01°/s | 155.85°/s |
| Vertical trunk travel | 2.63 mm | 0.03 mm | 2.39 mm |
| Minimum load on one foot | 4.47 N | 4.97 N | 3.46 N |
| Peak absolute joint torque | 0.130 N·m | 0.092 N·m | 0.302 N·m |
| Minimum bus voltage | — | 4.972 V | 4.916 V |
| Peak absolute winding current | — | 0.260 A | 0.856 A |

With the [BAM M6 drive model](../model/servos/README.md), the joint lags its target and can reach a higher peak speed during a gaze change. The controller limits the speed of the target. MuJoCo calculates actual motion. The MG input limiter did not engage at the sampled idle points. Separate tests exercise saturation in both directions. The [servo panel](servos.png) reports estimates.

Before trusting the predicted motion, weigh the complete head including wiring. Measure its center of mass. With a fixed test rig, record commanded and measured angles, current and supply voltage during reversals. Compare delay, overshoot and steady-state error with `build/motion.csv`. Compare vibration using measured IMU data and sample timing.

## Coordinates and sensors

Blender X points to the viewer's right, Y to the rear and Z upward. The robot's left leg has positive X. CAD uses millimeters and MuJoCo uses meters and radians. GLB maps to HOME as `(x, -z, y)`. Body frames are world aligned at HOME. The [source placements](../model/Source/positions.json) are lowered by 2.82 mm for floor alignment.

The [MJCF](../model/mujoco/groenie.xml) has a free base, five axes per leg, four for the neck and head, and a jaw rotating around X. Its disk center is (40, −10.0405, 233.1812) mm. Joint names and signs follow [Microduck](https://github.com/pollen-robotics/microduck_rl/blob/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck_constants.py). See Pollen's [original MJCF](https://github.com/pollen-robotics/microduck_rl/blob/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck/robot_allcollisions.xml) and [model license](https://github.com/pollen-robotics/microduck_rl/blob/develop/LICENSE-MODELS.md). Groenie supplies its own shell meshes, body frames, contact primitives, inertia, cameras and scene.

| MuJoCo group | Purpose |
| --- | --- |
| 0 | Floor |
| 1 | Striped calibration panel and orange ball |
| 2 | Visual meshes rigidly attached to the appropriate bodies |
| 3 | Contact primitives, visible on demand in the native viewer |
| 4 | Sensor sites and sole pads |

The HOME optical centers are (−23, −57.55, 246) and (23, −56.85, 254) mm. The depth sensor casts 8 × 8 rays in a 45° square up to 4 m. A miss returns −1. Both sensors exclude the robot shell. The ball tracker uses orange pixels and the camera orientation for a single gaze correction. Other orange objects can cause false detections. In Blender, 627 RGB rays at 85° and 361 depth rays each at 45° and 57.6° cleared the shell. Check real pupil position, reflections and vignetting on the bench.

## Mass and clearance

[Mass estimation](../groenie/mass.py) integrates the GLB meshes at an assumed effective 1 g/cm³, plus estimated hardware and wiring. The head, jaw, trunk and both feet have explicit inertia tensors. Leg and neck hardware is represented by primitive masses. Combined mass is about 1.026 kg with the center of mass 147 mm above the floor at HOME. Recalculate with `make mass` after weighing the prints and update the five MJCF inertial elements.

`make fit` checks 21 print instances against 15 servo envelopes and eight electronics and optical volumes, mutual hardware clearance, and jaw travel from 0 to 12° at 1° intervals. It checks six upper-body poses after 1.4 seconds of a curious gesture at yaw −40°, 0° and 40° with pitch ±12°. The hood is also checked against two neck motors over 300 samples spanning all five expressions. The numerical overlap tolerance is 0.001 mm³. These samples cannot establish continuous clearance, strength, tool access, cable routing or walking stability.

The [GroeneAI story](https://clickhouse.com/blog/meet-groeneai-our-autonomous-contributor-to-clickhouse) explains the agent behind the mascot. [Microduck](https://github.com/pollen-robotics/microduck) and the [NVIDIA demonstration](https://huggingface.co/blog/nvidia/from-prompt-to-action-agentic-control-of-microduck) inspired the simulation and controller split.
