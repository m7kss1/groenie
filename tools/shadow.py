"""Read-only hardware-in-the-loop observer. The only output is JSON on stdout."""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from groenie.fixture import FRAME, Gate
from groenie.lab.stride import Feedback


class Observer:
    def __init__(self, calibration):
        self.gate = Gate()
        self.orientation = Feedback(np.zeros(15))
        self.curves = []
        self.rotation = np.asarray(calibration["sensor_to_body"], dtype=float)
        self.bias = np.asarray(calibration["gyro_bias_rad_s"], dtype=float)
        if (
            self.rotation.shape != (3, 3)
            or self.bias.shape != (3,)
            or not np.isfinite(self.bias).all()
            or not (
                np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=0.001)
                and np.isclose(np.linalg.det(self.rotation), 1, atol=0.001)
            )
        ):
            raise ValueError("Check mount rotation and gyro offsets")
        for side in ("left", "right"):
            curve = np.asarray(calibration[side], dtype=float)
            if (
                curve.ndim != 2
                or curve.shape[1] != 2
                or len(curve) < 3
                or not np.isfinite(curve).all()
                or curve.min() < 0
                or curve[-1, 0] > 4095
                or (np.diff(curve, axis=0) <= 0).any()
                or curve[0, 1] != 0
            ):
                raise ValueError("Expected increasing ADC and newton pairs per foot")
            self.curves.append(curve)

    def update(self, packet, now):
        frame = self.gate.sensors(packet, now)
        gyro = self.rotation @ (frame.gyro - self.bias)
        accel = self.rotation @ frame.accel
        if (
            not self.orientation.rotation.any()
            and np.linalg.norm(accel - [0.0, 0.0, 9.80665]) > 0.45
        ):
            self.gate.stop("Start upright at rest")
        loads = []
        for value, curve in zip(frame.adc, self.curves, strict=True):
            if value > curve[-1, 0]:
                self.gate.stop("Foot load outside calibration")
            loads.append(float(np.interp(value, curve[:, 0], curve[:, 1])))
        f = self.orientation
        f.sense(gyro, *loads)
        return {
            "sequence": frame.sequence,
            "gyro_rad_s": gyro.tolist(),
            "accel_m_s2": accel.tolist(),
            "pitch_rad": f.pitch,
            "roll_rad": f.roll,
            "loads_N": loads,
            "support": f.support,
            "balance_warning": f.recovering,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration", required=True, type=Path)
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    observer = Observer(json.loads(args.calibration.read_text()))
    import serial

    with serial.Serial(args.port, 115200, timeout=0.035) as link:
        link.reset_input_buffer()
        if not link.read_until(b"G1", FRAME.size * 2).endswith(b"G1"):
            raise ValueError("OpenRB sensor stream missing")
        data = b"G1" + link.read(FRAME.size - 2)
        while True:
            result = observer.update(data, time.monotonic())
            if result["sequence"] % 10 == 0 or result["balance_warning"]:
                print(json.dumps(result), flush=True)
            data = link.read(FRAME.size)


if __name__ == "__main__":
    main()
