"""100 Hz motion boundary. Vectors use firmware ID order, SI units and trunk axes."""

import binascii
import csv
import struct
import time
from contextlib import suppress
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from .fixture import Gate, Sensors


@dataclass(frozen=True, slots=True)
class FeedbackFrame:
    position: np.ndarray
    velocity: np.ndarray
    gyro: np.ndarray
    accel: np.ndarray
    loads: np.ndarray


class Body(Protocol):
    home: np.ndarray
    bounds: np.ndarray
    delay_ms: int

    def read(self) -> FeedbackFrame:
        """Return the same sample until the next command is committed."""
        ...

    def step_targets(self, targets: np.ndarray) -> None:
        """Commit a complete pose in radians."""
        ...


@dataclass(frozen=True)
class Calibration:
    home: np.ndarray
    zero: np.ndarray
    sign: np.ndarray
    low: np.ndarray
    high: np.ndarray

    def __post_init__(self):
        if any(np.shape(row) != (15,) for row in vars(self).values()):
            raise ValueError("Expected 15 axes")
        for name in ("zero", "sign", "low", "high"):
            if not np.issubdtype(getattr(self, name).dtype, np.integer):
                raise ValueError("Expected integer calibration")
        if not (
            np.isfinite(self.home).all()
            and np.all(abs(self.sign) == 1)
            and np.all(
                (0 <= self.low)
                & (self.low <= self.zero)
                & (self.zero <= self.high)
                & (self.high <= 4095)
                & (self.high > self.low)
            )
        ):
            raise ValueError("Invalid calibration")

    @classmethod
    def load(cls, path):
        from .firmware import Controller

        model = Controller()
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        if [r["firmware_axis"] for r in rows] != model.names or [
            int(r["ID"]) for r in rows
        ] != list(range(1, 16)):
            raise ValueError("Unexpected servo order")
        if not np.allclose([float(r["nominal_home_rad"]) for r in rows], model.target, atol=1e-5):
            raise ValueError("Unexpected HOME pose")
        keys = ("verified_home_ticks", "verified_sign", "verified_low", "verified_high")
        if not all(row[key] for row in rows for key in keys):
            raise ValueError("Missing physical calibration")
        return cls(model.target.copy(), *(np.array([int(r[key]) for r in rows]) for key in keys))

    def ticks(self, angles):
        if np.shape(angles) != (15,) or not np.isfinite(angles).all():
            raise ValueError("Invalid pose")
        ticks = self.zero + np.rint(self.sign * (angles - self.home) / RAD)
        if np.any((ticks < self.low) | (ticks > self.high)):
            raise ValueError("Outside calibrated travel")
        return ticks.astype(int)

    def angles(self, ticks):
        return self.home + self.sign * (ticks - self.zero) * RAD

    def table(self):
        return np.column_stack((self.zero, self.sign, self.low, self.high)).astype("<i2").tobytes()


RAD = np.pi / 2048
VELOCITY = 0.229 * 2 * np.pi / 60
# The v11 G1 sensor packet is followed by 15 signed position and velocity
# pairs, a calibration identifier and a checksum over the entire message.
STATE = struct.Struct("<27s30hHH")
COMMAND = struct.Struct("<2sHB15HH")
STOP, ARM, MOVE = range(3)


class Board:
    """One synchronous USB session. Constructing it never arms the robot."""

    def __init__(self, port, axes: Calibration, sensors: Sensors, delay_ms, clock=time.monotonic):
        self.port, self.axes, self.sensors = port, axes, sensors
        self.clock = clock
        self.gate = Gate()
        self.home = axes.home
        self.bounds = np.sort(
            np.column_stack((axes.angles(axes.low), axes.angles(axes.high))), axis=1
        )
        self.delay_ms = delay_ms
        self.identifier = binascii.crc_hqx(axes.table(), 65535)
        self.frame = None
        self.armed = self.closed = False
        self.sequence = 0

    def read(self):
        if self.closed:
            raise RuntimeError("Board session stopped")
        if self.frame is None:
            try:
                raw = self.port.read(STATE.size)
                if len(raw) != STATE.size:
                    raise ValueError("Incomplete board state")
                packet, *joints, identifier, crc = STATE.unpack(raw)
                if crc != binascii.crc_hqx(raw[:-2], 65535) or identifier != self.identifier:
                    raise ValueError("Board CRC or calibration mismatch")
                sample = self.gate.sensors(packet, self.clock())
                self.sequence = sample.sequence
                gyro, accel, loads = self.sensors.convert(sample)
                position, velocity = np.array(joints).reshape(15, 2).T
                if np.any((position < self.axes.low) | (position > self.axes.high)):
                    raise ValueError("Encoder outside travel")
                self.frame = FeedbackFrame(
                    self.axes.angles(position),
                    self.axes.sign * velocity * VELOCITY,
                    gyro,
                    accel,
                    loads,
                )
            except Exception:
                with suppress(OSError):
                    self.stop()
                raise
        return self.frame

    def _send(self, action, ticks):
        data = COMMAND.pack(b"G2", self.sequence, action, *ticks, 0)[:-2]
        data += struct.pack("<H", binascii.crc_hqx(data, 65535))
        if self.port.write(data) != len(data):
            raise OSError("Short board command")
        self.frame = None

    def arm(self):
        if self.armed or self.closed:
            raise RuntimeError("Board is not ready to arm")
        self._commit(ARM, self.read().position)
        self.armed = True

    def _commit(self, action, targets):
        try:
            if self.frame is None:
                raise RuntimeError("Missing fresh feedback")
            self.gate.poll(self.clock())
            self._send(action, self.axes.ticks(targets))
        except Exception:
            with suppress(OSError):
                self.stop()
            raise

    def step_targets(self, targets):
        if not self.armed or self.closed:
            raise RuntimeError("Board is disarmed")
        self._commit(MOVE, targets)

    def stop(self):
        if not self.closed:
            self.armed = False
            self.closed = True
            self._send(STOP, [0] * 15)
