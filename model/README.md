# Groenie v01

The [assembly guide](v01/README.md) and [first print](../hardware/first-build.md) cover the physical prototype. The controller and the simulator use the same 15 joint names and home pose.

| Command | Output under `build/` |
| --- | --- |
| `make twin` | `v01/groenie.xml` for physics, `v01/groenie-visual.xml` and `v01/rig/` for rendering, `v01/mass.csv` for estimated link masses and centers |
| `make hardware-model` | The twin plus `v01/Groenie-v01.glb`, print meshes and part counts |
| `make hardware-kit` | Checks clearance and walking, then writes `Groenie-first-build.zip` and `Groenie-v01.zip` |

## Editing the robot

- [Source](Source/) holds the original Blender sketch, CAD profiles and joint references in millimetres.
- [Shell](shell/) holds the base meshes and assembly transforms. [v01](v01/) cuts the camera openings, fits the controller tray and adds the load-bearing brackets. Use the finished parts in the kit for printing.
- [The MuJoCo template](mujoco/groenie.xml) defines joint axes, limits, sensors and contacts. [The twin builder](v01/twin.py) computes mass and inertia from the assembled geometry and hardware allowances. The [XL330 simulator](servos/README.md) applies torque and friction at 500 Hz.
- The other version directories contain controller weights for the same body. [Rover](../docs/rover.md) describes the active models and their tests.

After changing a part, run `make hardware-check` to sample poses, optical clearance and the reference walk. Weigh the physical parts and check the joint travel before relying on the estimates.

Joint pivots and signs derive from [Pollen Robotics' Microduck model](https://github.com/pollen-robotics/microduck_rl/tree/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck) under Apache 2.0.
