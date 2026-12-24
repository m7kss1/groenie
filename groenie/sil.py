"""Software-in-the-loop adapter. USB and TTL stay entirely in memory."""

import ctypes as c
import struct

import numpy as np

from .body import ARM, COMMAND, MOVE, RAD, STATE, STOP, VELOCITY, Board, Calibration
from .dynamixel import Bus, library
from .fixture import Sample, Sensors

FAULTS = (
    "ok",
    "calibration",
    "transport",
    "status",
    "setup",
    "interlock",
    "timeout",
    "voltage",
    "encoder",
    "echo",
    "command",
    "travel",
    "stopped",
    "temperature",
    "current",
    "torque",
)


class Trip(RuntimeError):
    """The embedded controller has ended this session."""


def virtual_axes(sim):
    zero = np.full(15, 2048)
    sign = np.where(np.arange(15) % 2, -1, 1)
    ends = zero[:, None] + np.rint((sim.bounds - sim.home[:, None]) * sign[:, None] / RAD).astype(
        int
    )
    # Allow for solver compliance at hard stops. Policy actions retain the MJCF limits.
    return Calibration(sim.home.copy(), zero, sign, ends.min(1) - 16, ends.max(1) + 16)


class Port:
    """One native OpenRB controller, its USB endpoint and its simulated plant."""

    def __init__(self, sim, axes, bus):
        self.sim, self.axes, self.bus = sim, axes, bus
        self.lib = library()
        self.body = c.create_string_buffer(self.lib.body_size())
        self.us = self.tick = self.peak_us = 0
        self.flags = 7
        self.host_us = 400
        self.offset = np.zeros(15)
        self.play = 0.0
        self.output = sim.home.copy()
        self.imu_noise = np.zeros(6)
        self.load_noise = np.zeros(2)
        self.inject = None
        self.fault = "ok"
        self.check(self.lib.body_begin(self.body, axes.table(), bus.exchange))

    def check(self, code):
        if self.bus.error:
            raise self.bus.error
        self.fault = FAULTS[code]
        if code and self.fault != "stopped":
            raise Trip(self.fault)

    def clock(self):
        return (self.us + self.bus.elapsed) * 1e-6

    def watch(self, elapsed, held=True):
        self.check(self.lib.body_watch(self.body, self.us + elapsed, held))

    def read(self, size):
        if size != STATE.size:
            raise ValueError("Expected complete board state")
        self.bus.elapsed = 0
        frame = self.sim.read()
        drive = self.sim.motors
        position = self.axes.zero + np.rint(
            (frame.position - self.axes.home) * self.axes.sign / RAD + self.offset
        ).astype(int)
        velocity = np.rint(frame.velocity * self.axes.sign / VELOCITY).astype(int)
        current = np.rint(drive.current * self.axes.sign * 1000).astype(int)
        for i, row in enumerate(self.bus.rows):
            struct.pack_into("<hii", row, 126, current[i], velocity[i], position[i])
            struct.pack_into("<H", row, 144, round(drive.voltage * 10))
        if self.inject:
            self.inject(self)
        imu = np.r_[frame.gyro, frame.accel] + self.imu_noise
        adc = np.clip(np.rint(50 * (frame.loads + self.load_noise)), 0, 4095).astype(int)
        sample = Sample(
            self.tick % 65536, self.us % 2**32, self.flags, imu[:3], imu[3:], adc
        ).encode()
        out = c.create_string_buffer(size)
        self.check(self.lib.body_poll(self.body, sample, out))
        self.watch(self.bus.elapsed)
        return out.raw

    def write(self, data):
        if len(data) == COMMAND.size and data[4] == STOP and self.fault != "ok":
            return len(data)
        self.bus.elapsed += self.host_us
        self.check(
            self.lib.body_command(
                self.body, data, len(data), self.us + self.bus.elapsed, self.flags == 7
            )
        )
        if data[4] == STOP:
            return len(data)
        self.peak_us = max(self.peak_us, self.bus.elapsed)
        self.watch(self.bus.elapsed)
        if data[4] == MOVE:
            goals = np.array([struct.unpack_from("<i", row, 116)[0] for row in self.bus.rows])
            if not all(self.bus.enabled):
                raise RuntimeError("Plant stepped with torque off")
            target = self.axes.angles(goals - self.offset)
            # Gear lash approximation. Reversals first take up the free play.
            self.output = np.clip(self.output, target - self.play, target + self.play)
            self.sim.step_targets(self.output)
        elif data[4] != ARM:
            raise RuntimeError("Unknown board command")
        self.tick += 1
        self.us += 10000
        self.bus.elapsed = 0
        return len(data)


class VirtualBoard(Board):
    def __init__(self, sim, bus=None):
        axes = virtual_axes(sim)
        port = Port(sim, axes, bus or Bus())
        curve = [[0, 0], [500, 10], [4095, 81.9]]
        sensors = Sensors(
            {
                "sensor_to_body": np.eye(3),
                "gyro_bias_rad_s": np.zeros(3),
                "left": curve,
                "right": curve,
            }
        )
        super().__init__(port, axes, sensors, sim.delay_ms, clock=port.clock)
        self.bounds = sim.bounds.copy()

    def tof(self):
        return self.port.sim.tof()

    def set_ring(self, rgb):
        self.port.sim.set_ring(rgb)
