# Groenie controller

[controller.cpp](controller.cpp) is the same C++17 control loop for the simulator and a future hardware port. It has a [C interface](controller.h) and no heap, bus, clock or OS dependency. CMake builds a static core, a host shared library and a control test.

```bash
make firmware
ctest --test-dir build/firmware --output-on-failure
cmake -S firmware -B build/core -DGROENIE_HOST=OFF
cmake --build build/core
```

## Control loop

1. Allocate one `GroenieState` per robot. Call `groenie_reset` to initialize HOME. The Python adapter checks all 15 channel names, joint order and initial angles against the MJCF. Hardware IDs must be mapped separately.
2. Pass a `GroenieInput` every 10 ms. Gaze angles are in radians, positive left and up. Use seconds for elapsed time and packet age, rad/s for gyro readings, newtons for the left minus right foot load, and zero for the reserved speech input. Stale input returns smoothly toward HOME.
3. `groenie_tick` computes position targets and normalized ring RGB. The controller shapes height, lean and roll before solving paired legs with two 42 mm links. The yaw command is limited to 1.95 rad/s, head pitch to 1.1 and neck pitch to 0.65. The jaw target reaches 0.187 rad within a 12° design arc. The eye blinks by dimming.
4. MuJoCo performs five 2 ms steps per tick. The [drive adapter](../model/servos/README.md) delays angle targets by 20 ms, computes torque and estimates gearbox friction on each step. Read requested angles from `controller.target`. With BAM enabled, `data.ctrl` contains torques in N·m.
5. Manual idle with spontaneous motion enabled selects glances at intervals of 1.15–3.35 seconds after the first glance. A foot-load difference above 6.6 N can trigger a brief startle. These thresholds are simulation parameters.

In Desk pet mode, the [host policy](../groenie/desk.py) selects the focus. REST keeps a small breath without spontaneous glances. GREET opens the jaw and nods. SLEEPING lowers the head and dims the ring. SAD adds a brief downward tilt. These poses use the same leg solver, motion limits and foot-load reflex as the manual controls.

To add a gesture, update the expression enum, the switch in `perform`, the Python expression table, MCP input schema and studio controls. Run `make test motion` and restart the studio to load the new library. See [Microduck's idle head controller](https://github.com/pollen-robotics/microduck/blob/main/robotd/src/idle_head.rs) for background.

A hardware port still needs servo and sensor drivers, calibrated zero offsets, direction and travel limits, power and bus fault handling and independent emergency shutdown. The host library does not flash a board.
