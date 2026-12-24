# XL330 and BAM M6

The [drive adapter](../../groenie/servos.py) receives 15 angular targets from the [C++ controller](../../firmware/controller.cpp) at 100 Hz. Every 2 ms it updates torque and friction on each axis. It replaces the MJCF position actuators with torque actuators in the active model, avoiding a second position regulator. The standalone MJB exported by `make export` retains positional controls. Use the studio, demo, viewer or tests for the full drive model.

| Parameter | Simulation setting |
| --- | --- |
| Gearbox | Plastic XL330 on all 15 axes. No additional bridge current clamp in this profile |
| Bus | 5 V minus 0.10 V per N·m of summed absolute motor torque from the previous step, floored at 3.7 V |
| Delay | Ten 2 ms steps. The queue resets to HOME |
| Position gain in BAM units | 4800 for the legs, 1600 for other joints |

The optional mixed profile uses metal gears at both hip pitch joints, both knees and neck pitch with a simulated 1 A input clamp. The drive mixing and bus model derive from [Pollen Robotics](https://github.com/pollen-robotics/microduck_rl/blob/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/scripts/infer_policy.py). Hardware settings require bench measurements.

## Drive physics

Position error in radians maps to encoder units and signed PWM duty. Winding current depends on duty, bus voltage, winding resistance and back EMF. The optional clamp applies to bridge input current, which is duty times winding current. Winding current may exceed 1 A. Rotor inertia and viscous friction are applied at the joint. The solver's dry-friction budget depends on speed, motor torque, opposing load and the Stribeck effect. The previous step's solver friction is removed before estimating external load.

Open **Servos** in the local studio. MCP `observe` and HTTP `/frame` also report a `drive` object with voltage, requested and delayed positions, PWM, estimated input and winding currents, applied torque, friction limits and active clamps. Compute boards, sensors and power converter losses are outside the current estimate. Backlash, thermal limits, brownouts and flex are unmodeled. Size the physical supply and wiring using measured loads.

`make motion` writes 100 Hz samples to `build/motion.csv`. The legacy PD trace has NaN for electrical quantities. Shorter current peaks may fall between samples. After `make twin`, try the mixed profile with

```python
from groenie.servos import Drive
from groenie.sim import Simulation

sim = Simulation(visual=False, drive=Drive(voltage=5.0, delay_ms=20, plastic_only=False))
sim.advance(100)
print(sim.telemetry()["drive"])
```

[Tests](../../tests/test_servos.py) cover both current directions, voltage and speed dependence, friction, delay, reset and MuJoCo forces. During development, 500 samples per profile matched upstream torque and dry-friction bounds to an absolute tolerance of 1e-12. Physical calibration is pending.

## Attribution

[Rhoban BAM](https://github.com/Rhoban/bam/tree/7aa9bb8c2d6d926fb60972e3de121893a3d7d6ec/bam), Marc Duclusaud and Grégoire Passault, [Apache 2.0](LICENSE). [xl330.json](xl330.json) and [xl330m288t-MG.json](xl330m288t-MG.json) are unchanged copies of the corresponding `bam/params/<name>/m6.json` files. The drive equations were adapted for a NumPy batch of 15 servos. Groenie uses its own HOME zero positions and shared delay queue, so profile-specific `q_offset` and `command_delay` are not applied again.
