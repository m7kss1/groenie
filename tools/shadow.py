"""Read-only hardware-in-the-loop observer. The only output is JSON on stdout."""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from groenie.fixture import FRAME, Gate, Sensors
from groenie.lab.stride import Feedback


class Observer:
    def __init__(self, calibration):
        self.gate = Gate()
        self.orientation = Feedback(np.zeros(15))
        self.sensors = Sensors(calibration)

    def update(self, packet, now):
        frame = self.gate.sensors(packet, now)
        try:
            gyro, accel, loads = self.sensors.convert(frame)
        except ValueError as exc:
            self.gate.stop(str(exc))
        if (
            not self.orientation.rotation.any()
            and np.linalg.norm(accel - [0.0, 0.0, 9.80665]) > 0.45
        ):
            self.gate.stop("Start upright at rest")
        f = self.orientation
        f.sense(gyro, *loads)
        return {
            "sequence": frame.sequence,
            "gyro_rad_s": gyro.tolist(),
            "accel_m_s2": accel.tolist(),
            "pitch_rad": f.pitch,
            "roll_rad": f.roll,
            "loads_N": loads.tolist(),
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
