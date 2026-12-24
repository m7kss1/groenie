"""Sensor protocol and latched shadow controller. No physical actuator transport."""

import binascii
import csv
import struct
from dataclasses import dataclass
from math import pi

import numpy as np

from . import ROOT

FRAME = struct.Struct("<2sHIB6h3H")
SCALE = np.array([0.035 * pi / 180] * 3 + [0.000488 * 9.80665] * 3)


@dataclass(frozen=True)
class Sample:
    sequence: int
    micros: int
    flags: int
    gyro: tuple
    accel: tuple
    adc: tuple

    def encode(self):
        raw = np.rint(np.array([*self.gyro, *self.accel]) / SCALE)
        if not np.isfinite(raw).all() or np.max(abs(raw)) >= 32767:
            raise ValueError("IMU saturation")
        data = FRAME.pack(
            b"G1", self.sequence, self.micros, self.flags, *raw.astype(int), *self.adc, 0
        )[:-2]
        return data + struct.pack("<H", binascii.crc_hqx(data, 65535))

    @classmethod
    def decode(cls, data):
        if len(data) != FRAME.size:
            raise ValueError("Incomplete sensor frame")
        magic, seq, stamp, flags, *raw = FRAME.unpack(data)
        if magic != b"G1" or raw[-1] != binascii.crc_hqx(data[:-2], 65535):
            raise ValueError("Sensor CRC or version")
        if flags > 7 or max(map(abs, raw[:6])) >= 32767 or max(raw[6:8]) > 4095:
            raise ValueError("Sensor range")
        values = raw[:6] * SCALE
        return cls(seq, stamp, flags, tuple(values[:3]), tuple(values[3:]), tuple(raw[6:8]))


@dataclass
class Gate:
    last: Sample | None = None
    arrived: float | None = None
    fault: str = ""

    def stop(self, reason):
        self.fault = self.fault or reason
        raise ValueError(self.fault)

    def poll(self, now):
        if self.fault:
            self.stop(self.fault)
        if (
            not np.isfinite(now)
            or self.arrived is not None
            and not 0 <= now - self.arrived <= 0.035
        ):
            self.stop("Host watchdog")

    def sensors(self, data, now):
        self.poll(now)
        try:
            frame = Sample.decode(data)
        except ValueError as exc:
            self.stop(str(exc))
        if self.last is not None:
            elapsed = (frame.micros - self.last.micros) % 2**32
            if (frame.sequence - self.last.sequence) % 65536 != 1 or not 7500 <= elapsed <= 12500:
                self.stop("Stale or skipped sample")
        if frame.flags != 7:
            self.stop("Open interlock or missing IMU")
        self.last = frame
        self.arrived = now
        return frame

    def accept(self, data, now, volts, amps, temperature, *, budget):
        frame = self.sensors(data, now)
        if not np.isfinite([volts, amps, temperature, budget]).all() or not (
            4.6 <= volts <= 5.4 and 0 <= amps <= budget and budget > 0 and 0 <= temperature < 50
        ):
            self.stop("Bus fault")
        return frame


def project(angles, path=ROOT / "hardware/axes.csv"):
    """Read-only check of the target envelope for the 15 calibrated axes."""
    from .firmware import Controller

    controller = Controller()
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    if [r["firmware_axis"] for r in rows] != controller.names or [
        int(r["ID"]) for r in rows
    ] != list(range(1, 16)):
        raise ValueError("Unexpected servo order")
    if np.shape(angles) != (15,) or not np.isfinite(angles).all():
        raise ValueError("Invalid pose")
    result = []
    for row, angle, neutral in zip(rows, angles, controller.target, strict=True):
        if not all(
            row[k]
            for k in ("verified_home_ticks", "verified_sign", "verified_low", "verified_high")
        ):
            raise ValueError("Missing physical calibration")
        home, sign, lo, hi = (
            int(row[k])
            for k in ("verified_home_ticks", "verified_sign", "verified_low", "verified_high")
        )
        if sign not in (-1, 1) or not 0 <= lo <= home <= hi <= 4095:
            raise ValueError("Invalid calibration")
        tick = home + round(sign * (angle - neutral) * 2048 / pi)
        if not lo <= tick <= hi:
            raise ValueError("Outside calibrated travel")
        result.append(tick)
    return result
