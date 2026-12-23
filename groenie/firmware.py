"""Small host ABI for the exact controller built in firmware/."""

import ctypes as c
import math
import sys
from dataclasses import dataclass

import numpy as np

from . import ROOT

EXPRESSIONS = ("idle", "curious", "working", "success", "alert", "rest", "greet", "sleeping", "sad")
AXES = 15
TICK = 0.01


@dataclass(frozen=True)
class Command:
    expression: str = "idle"
    yaw: float = 0
    pitch: float = 0

    def __post_init__(self):
        if self.expression not in EXPRESSIONS:
            raise ValueError(f"Unknown expression: {self.expression}")
        if not (-40 <= self.yaw <= 40 and -12 <= self.pitch <= 12):
            raise ValueError("Expected yaw ±40° and pitch ±12°")


class _Input(c.Structure):
    _fields_ = [
        ("yaw", c.c_float),
        ("pitch", c.c_float),
        ("elapsed", c.c_float),
        ("packet_age", c.c_float),
        ("gyro_x", c.c_float),
        ("expression", c.c_int),
        ("autonomous", c.c_int),
        ("speech", c.c_float),
        ("gyro_y", c.c_float),
        ("load_delta", c.c_float),
    ]


class _State(c.Structure):
    _fields_ = [
        ("target", c.c_float * AXES),
        ("ring_rgb", c.c_float * 3),
        ("velocity", c.c_float * AXES),
        ("posture", c.c_float * 3),
        ("posture_rate", c.c_float * 3),
        ("phase", c.c_float),
        ("gaze_deadline", c.c_float),
        ("gaze", c.c_float * 4),
        ("blink_at", c.c_float),
        ("startle_age", c.c_float),
        ("startle_side", c.c_float),
        ("random_state", c.c_uint32),
        ("blink", c.c_float),
        ("mouth", c.c_float),
    ]


class Controller:
    def __init__(self):
        ext = "dylib" if sys.platform == "darwin" else "so"
        library = ROOT / f"build/firmware/libgroenie.{ext}"
        if not library.exists():
            raise RuntimeError("Build the host controller first with 'make firmware'")
        self.lib = c.CDLL(str(library))
        if self.lib.groenie_state_size() != c.sizeof(_State):
            raise RuntimeError("C++ controller ABI mismatch. Run make firmware.")
        self.lib.groenie_axis.argtypes = [c.c_int]
        self.lib.groenie_axis.restype = c.c_char_p
        self.lib.groenie_reset.argtypes = [c.POINTER(_State)]
        self.lib.groenie_reset.restype = None
        self.lib.groenie_tick.argtypes = [c.POINTER(_State), c.POINTER(_Input), c.c_float]
        self.lib.groenie_tick.restype = None
        self.names = [self.lib.groenie_axis(i).decode() for i in range(AXES)]
        self.state = _State()
        self.target = np.ctypeslib.as_array(self.state.target)
        self.ring = np.ctypeslib.as_array(self.state.ring_rgb)
        self.reset()

    def reset(self):
        self.lib.groenie_reset(c.byref(self.state))

    def tick(
        self,
        cmd,
        elapsed,
        gyro_x,
        packet_age=0.0,
        *,
        autonomous=True,
        speech=0.0,
        gyro_y=0.0,
        load_delta=0.0,
    ):
        inputs = _Input(
            math.radians(cmd.yaw),
            math.radians(cmd.pitch),
            elapsed,
            packet_age,
            gyro_x,
            EXPRESSIONS.index(cmd.expression),
            autonomous,
            speech,
            gyro_y,
            load_delta,
        )
        self.lib.groenie_tick(c.byref(self.state), c.byref(inputs), TICK)
