"""Sensor packets, calibration and latched input checks."""

import binascii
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


class Sensors:
    def __init__(self, calibration):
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

    def convert(self, frame):
        gyro = self.rotation @ (frame.gyro - self.bias)
        accel = self.rotation @ frame.accel
        loads = []
        for value, curve in zip(frame.adc, self.curves, strict=True):
            if value > curve[-1, 0]:
                raise ValueError("Foot load outside calibration")
            loads.append(float(np.interp(value, curve[:, 0], curve[:, 1])))
        return gyro, accel, np.asarray(loads)


def project(angles, path=ROOT / "hardware/axes.csv"):
    """Read-only check of the target envelope for the 15 calibrated axes."""
    from .body import Calibration

    return Calibration.load(path).ticks(angles).tolist()
