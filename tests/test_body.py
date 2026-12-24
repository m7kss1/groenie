"""The production C++ loop, host protocol and virtual XL330s. No model downloads."""

import binascii
import ctypes as c
import struct
from dataclasses import replace

import numpy as np
import pytest

from groenie.body import ARM, COMMAND, MOVE, RAD, Board
from groenie.dynamixel import Bus, library, packet, unpack
from groenie.lab.transfer import FAULTS, inject, summarize
from groenie.sil import Trip, VirtualBoard
from groenie.sim import bench_sim


@pytest.fixture
def board():
    return VirtualBoard(bench_sim())


def command(action, seq, ticks):
    data = COMMAND.pack(b"G2", seq, action, *ticks, 0)[:-2]
    return data + struct.pack("<H", binascii.crc_hqx(data, 65535))


def test_protocol_vectors_and_stuffing():
    # ROBOTIS Protocol 2.0 manual, Ping and Read Present Position, ID 1.
    assert packet(1, 1).hex() == "fffffd0001030001194e"
    read = bytes.fromhex("fffffd0001070002840004001d15")
    bus = Bus()
    bus.rows[0][132:136] = data = bytes.fromhex("fffffdfd")
    reply = bus.transact(read)
    assert b"\xff\xff\xfd\xfd\xfd" in reply
    assert unpack(reply) == (1, 0x55, b"\x00" + data)
    assert unpack(bus.transact(packet(1, 1)))[2][1:3] == (1200).to_bytes(2, "little")
    assert bus.transact(packet(16, 1)) == b""
    with pytest.raises(ValueError):
        bus.transact(read[:-2] + b"xx")


def test_locked_build_never_touches_bus():
    bus = Bus()
    lib = library()
    body = c.create_string_buffer(lib.body_size())
    assert lib.body_begin(body, bytes(120), bus.exchange) == 1
    assert bus.elapsed == 0


@pytest.mark.parametrize("address", [0, 7, 8, 10, 11, 64, 70, 98])
def test_preflight_refuses_wrong_servo(address):
    bus = Bus()
    bus.rows[-1][address] = 255
    with pytest.raises(Trip, match="setup|status"):
        VirtualBoard(bench_sim(), bus)
    assert not any(bus.enabled)


def test_native_hold_then_move_in_id_order(board):
    p = board.port
    assert not any(p.bus.enabled)
    assert board.read() is board.read()
    assert p.tick == 0
    with pytest.raises(RuntimeError, match="disarmed"):
        board.step_targets(board.home)
    board.arm()
    assert all(p.bus.enabled)
    for i, r in enumerate(p.bus.rows):
        assert r[116:120] == r[132:136]
        assert r[98] == 3
        assert int.from_bytes(r[84:86], "little") == (4800 if i < 10 else 1600)
    board.read()
    pose = board.home + RAD * np.arange(1, 16)
    board.step_targets(pose)
    assert p.sim.data.time == pytest.approx(0.01)
    assert np.allclose(p.sim.controller.target, pose)
    assert p.peak_us < 10000
    with pytest.raises(RuntimeError, match="fresh feedback"):
        board.step_targets(pose)
    assert board.closed and not any(p.bus.enabled)


def test_calibration_hash_is_checked_before_arm(board):
    axes = replace(board.axes, sign=-board.axes.sign)
    other = Board(board.port, axes, board.sensors, 20)
    with pytest.raises(ValueError, match="mismatch"):
        other.arm()
    assert other.closed and not any(board.port.bus.enabled)


@pytest.mark.parametrize("fault", FAULTS)
def test_injected_fault_latches_before_another_step(board, fault):
    board.arm()
    p = board.port
    p.inject = lambda port: inject(port, fault, 8)
    with pytest.raises(Trip, match=FAULTS[fault]):
        board.read()
    assert not any(p.bus.enabled) and p.sim.data.time == 0
    with pytest.raises(RuntimeError, match="not ready"):
        board.arm()
    with pytest.raises(Trip, match=FAULTS[fault]):
        p.watch(0)


@pytest.mark.parametrize(
    "event", ["bad_crc", "stale", "short", "unarmed", "hold_jump", "slew", "limit"]
)
def test_embedded_command_checks_even_if_host_bypassed(board, event):
    p = board.port
    armed = event not in ("unarmed", "hold_jump")
    if armed:
        board.arm()
    board.read()
    targets = board.axes.zero.copy()
    targets[3] += {"hold_jump": 1, "slew": 97}.get(event, 0)
    if event == "limit":
        targets[14] = board.axes.low[14] - 1
    raw = command(
        ARM if event == "hold_jump" else MOVE, board.sequence + (event == "stale"), targets
    )
    if event == "bad_crc":
        raw = raw[:-1] + bytes([raw[-1] ^ 1])
    if event == "short":
        raw = raw[:-1]
    with pytest.raises(Trip, match="command|travel"):
        p.write(raw)
    assert not any(p.bus.enabled) and p.tick == int(armed)


def test_missed_sync_write_detected_from_goal_echo(board):
    board.arm()
    p = board.port
    p.bus.lose_goal = 3
    board.read()
    pose = board.home.copy()
    pose[2] += 10 * RAD
    board.step_targets(pose)
    assert p.sim.controller.target[2] == board.home[2]
    with pytest.raises(Trip, match="echo"):
        board.read()
    assert not any(p.bus.enabled)


def test_watchdog_and_device_timeout_are_distinct(board):
    board.arm()
    p = board.port
    board.read()
    with pytest.raises(Trip, match="timeout"):
        p.watch(9001)
    assert not any(p.bus.enabled)
    bus = Bus()
    row = bus.rows[0]
    row[64], row[98] = 1, 3
    bus.expire(60001)
    bus.transact(packet(254, 0x83, struct.pack("<HHBI", 116, 4, 1, 123)))
    assert row[98] == 255 and row[116:120] == bytes(4)


def test_fault_stops_do_not_inflate_walking_score():
    rows = [
        {
            "case": {"fault": ""},
            "build": {"course": {"bar_mm": 0}},
            "passed": False,
            "fell": True,
            "off": True,
            "trip": "",
        },
        {"case": {"fault": "hot"}, "passed": True, "injected_at": 45, "off": True, "trip": "power"},
    ]
    summary = summarize(rows)
    assert summary["detected"] == 1 and summary["passed"] == 0 and summary["falls"] == 1


def test_bad_usb_state_stops_board(board, monkeypatch):
    board.arm()
    read = board.port.read
    monkeypatch.setattr(board.port, "read", lambda n: read(n)[:-1])
    with pytest.raises(ValueError, match="Incomplete"):
        board.read()
    assert board.closed and not any(board.port.bus.enabled)


def test_native_rejects_alert_on_active_axis(board):
    board.arm()
    board.port.bus.rows[7][70] = 0x20
    with pytest.raises(Trip, match="status"):
        board.read()
    assert not any(board.port.bus.enabled)


def test_counter_and_device_time_wrap(board):
    p = board.port
    p.tick, p.us = 65535, 2**32 - 5000
    board.arm()
    board.read()
    assert board.sequence == 0
    board.step_targets(board.home)
    board.stop()
    assert not any(p.bus.enabled)
