# Testing the walking controller before assembly

`make sil` runs the learned gait through the OpenRB firmware on the CPU. Software-in-the-loop (SIL) replaces USB, the servo bus and the physical robot with simulated devices. It never opens a serial port. Follow the [setup instructions](../README.md#quick-start) first.

| Command | Output |
| --- | --- |
| `make sil DELAY=20` | A 9.6 s walking command on level ground, plus settling. See `build/transfer/run.json` and `trace.csv`. |
| `make rover-record SCENARIO=memory SIL=1` | A camera and motion recording in `build/office/runs/`. Also supports `rover`, `person` and `return`. |
| `make stress PAIRS=1200 WORKERS=8` | Matched walks and faults in `build/transfer/trials.jsonl` and totals in `summary.json`. |
| `make sil SEED=19151 DELAY=20 REPLAY=walk` | Reproduce a fall at a 3 mm threshold. The command exits with a failed walk and saves the trace. |
| `make sil SEED=19004 DELAY=20 REPLAY=brownout` | Reproduce a voltage fault. |

Use the seed, delay and fault from a row to replay it. An empty fault maps to `walk`. Each replay replaces the single-run files. The sweep reports walking failures and exits nonzero for a missed fault or a motor left enabled.

## Results on CPU

For seeds 19000–20199, each build ran once with a 4.8 s forward command at 7.6 cm/s, then again with one injected fault. A walk passes if it travels over 70% of the requested distance, drifts less than 15 cm sideways, ends within 15° of its original heading and stands still for at least 150 ms. The [walking evaluator](../groenie/walking.py) records a fall when the trunk tilts past 25.8° or the base drops below 85 mm.

| Threshold | Passed | Falls |
| --- | ---: | ---: |
| None | 601 / 603 | 0 |
| 1 mm | 297 / 306 | 0 |
| 3 mm | 204 / 291 | 13 |
| Total | 1,102 / 1,200 | 13 |

In 16 walks the simulated current (14) or voltage (2) crossed a firmware limit. Of the 69 other unsuccessful walks without a fall, 66 missed the heading limit. On the nominal level course, Groenie travelled 76.1, 75.9 and 75.4 cm at 16, 20 and 24 ms drive delay respectively. These results describe the sampled models. Physical reliability is unknown.

All 1,200 injected faults stopped the controller before another physics step and left all virtual torque registers off. Each fault was tested 100 times. Cases cover a missing reply, damaged checksum, one disabled servo, invalid encoder, low voltage, high temperature, high current, either interlock opening, missing IMU, a slow bus and a silent host. This test assumes the stop command can still reach every motor. It ends at shutdown and does not model a powerless fall.

## What runs in the loop

- **v17** gives [the walking model](../groenie/lab/neural.py) one 100 Hz sample of joint position and velocity, trunk rotation rate, acceleration and two foot loads. The [host adapter](../groenie/body.py) converts between SI units and calibrated encoders in [servo ID order](axes.csv). The evaluator alone uses the ground-truth pose to score a walk.
- **v18** runs [the same C++ code](../firmware/body/control.cpp) in the OpenRB sketch and the host library. The [bus emulator](../groenie/dynamixel.py) implements the required subset of [DYNAMIXEL Protocol 2.0](https://emanual.robotis.com/docs/en/dxl/protocol2/) with [XL330 registers](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/). Only decoded goal registers drive MuJoCo. The camera, range sensor and ring remain simulation peripherals.
- **v19** varies head mass (±8%), centre of mass (±2 mm per axis), sole height (±0.5 mm), floor compliance, friction, thresholds, motor constants, gear play, wiring stiffness, supply voltage, delay, encoder offsets and sensor noise. The [trial generator](../groenie/lab/transfer.py) defines the distributions. These estimates need measurements from a prototype.

## Timing and limits

The board sends a 91-byte state containing the [G1 sensor packet](v11.md), 15 pairs of signed 16-bit position and velocity readings, a calibration tag and a checksum. The host replies with a 37-byte G2 command containing the matching sequence, action, 15 goals and checksum. Both messages use little-endian fields and CRC-16/CCITT-FALSE. The board checks the first hold position before enabling torque. It reads back torque and the previous goal every cycle. A fault latches and requests torque off.

At 2 Mbit/s the model charges 10 bits per byte plus a response delay and host allowance. The longest completed simulated cycle in the sweep was 8.272 ms. The host reply deadline is 9 ms. Drive delay includes communication latency. Actual USB scheduling, I²C, inference time, servo turnaround and OpenRB execution time still need to be measured.

`make hardware-fw` only compiles binaries. The body sketch ships with an empty calibration table and cannot arm. The virtual encoder offsets and ADC curves are test data. Follow the [single-axis bench procedure](README.md) and [power review](v11.md#power-review) before any powered assembly. A watchdog or software stop cannot replace an independent physical disconnect.
