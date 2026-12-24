"""Read-only fixture logging, axis calibration and simulated sensor-loop tests."""

import argparse
import csv
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from groenie.fixture import FRAME, Gate, Sample


def capture(port, count):
    import serial

    with serial.Serial(port, 115200, timeout=0.1) as link:
        link.reset_input_buffer()
        synced = False
        for _ in range(100):
            if link.read_until(b"G1", FRAME.size * 2).endswith(b"G1"):
                synced = True
                break
        if not synced:
            raise ValueError("No OpenRB sensor frames")
        previous = None
        for _ in range(count):
            data = b"G1" + link.read(FRAME.size - 2) if previous is None else link.read(FRAME.size)
            frame = Sample.decode(data)
            if previous is not None and (frame.sequence - previous) % 65536 != 1:
                raise ValueError("Missed frame")
            previous = frame.sequence
            print(json.dumps(asdict(frame)), flush=True)


def calibrate(path):
    """External angle reference in radians, positive in the CAD direction."""
    with path.open() as source:
        rows = list(csv.DictReader(source))
    values = np.array(
        [
            [
                float(r[k])
                for k in ("offset_rad", "encoder_ticks", "target_ticks", "bus_V", "current_A")
            ]
            for r in rows
        ]
    )
    if len(values) < 8 or not np.isfinite(values).all():
        raise ValueError("Insufficient calibration readings")
    if len({r["ID"] for r in rows}) != 1 or not 1 <= int(rows[0]["ID"]) <= 15:
        raise ValueError("Expected one axis")
    angle, ticks, command, voltage, current = values.T
    if not angle.min() < -0.01 or not angle.max() > 0.01 or ticks.min() < 0 or ticks.max() > 4095:
        raise ValueError("Need both directions around neutral")
    slope, zero = np.polyfit(angle, ticks, 1)
    rms = np.sqrt(np.mean((slope * angle + zero - ticks) ** 2))
    if abs(abs(slope) * np.pi / 2048 - 1) > 0.1 or rms > 3:
        raise ValueError("Check horn indexing and reference angles")
    return {
        "axis": int(rows[0]["ID"]),
        "home_estimate": round(zero),
        "sign": int(np.sign(slope)),
        "rms_ticks": round(float(rms), 3),
        "goal_register_delta_ticks": float(abs(command - ticks).max()),
        "minimum_V": float(voltage.min()),
        "peak_A": float(abs(current).max()),
    }


def simulate():
    from groenie.lab.learn import Course
    from groenie.lab.locomotion import Locomotion

    s = Course().build()
    m = Locomotion(s)
    for _ in range(30):
        s.step_targets(m.home)
    gate = Gate()
    currents = []
    for i in range(650):
        d = s.data
        adc = tuple(np.clip(np.rint(d.sensordata[-2:] * 100), 0, 4095).astype(int))
        packet = Sample(
            i, i * 10000, 7, tuple(d.sensor("gyro").data), tuple(d.sensor("accel").data), adc
        ).encode()
        amps = float(np.maximum(s.motors.current * s.motors.duty, 0).sum())
        currents.append(amps)
        f = gate.accept(packet, i / 100, s.motors.voltage, amps, 25, budget=15 * 1.47)
        m.sense(np.asarray(f.gyro), *(np.asarray(f.adc) / 100))
        s.step_targets(m.move(0.086 if i < 500 else 0, 0, 0))
    return {
        "frames": m.count,
        "peak_sampled_A": max(currents),
        "mean_A": float(np.mean(currents)),
        "forward_m": -float(s.data.qpos[1]),
        "upright": bool(s.data.body("trunk").xmat[8] > 0.98),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port")
    source.add_argument("--calibrate", type=Path)
    source.add_argument("--simulate", action="store_true")
    parser.add_argument("--samples", type=int, default=500)
    args = parser.parse_args()
    if args.port:
        capture(args.port, args.samples)
    elif args.simulate:
        print(json.dumps(simulate()))
    else:
        print(json.dumps(calibrate(args.calibrate)))


if __name__ == "__main__":
    main()
