"""XL330 register and wire model for the instructions used by firmware/body."""

import ctypes as c
import struct
from functools import lru_cache

from .firmware import Controller

HEADER = b"\xff\xff\xfd"
BROADCAST = 254
IDS = range(1, 16)
EXCHANGE = c.CFUNCTYPE(c.c_int, c.c_void_p, c.c_int, c.c_void_p, c.c_int, c.c_int)


@lru_cache
def library():
    lib = Controller().lib
    ptr, integer = c.c_void_p, c.c_int
    lib.dxl_crc.argtypes = [ptr, integer]
    lib.body_begin.argtypes = [ptr, ptr, EXCHANGE]
    lib.body_poll.argtypes = [ptr, ptr, ptr]
    lib.body_command.argtypes = [ptr, ptr, integer, c.c_uint32, integer]
    lib.body_watch.argtypes = [ptr, c.c_uint32, integer]
    return lib


def packet(device, instruction, params=b""):
    body = (bytes([instruction]) + params).replace(HEADER, HEADER + b"\xfd")
    raw = HEADER + struct.pack("<BBH", 0, device, len(body) + 2) + body
    return raw + struct.pack("<H", library().dxl_crc(raw, len(raw)))


def unpack(raw):
    if (
        len(raw) < 10
        or raw[:4] != HEADER + b"\x00"
        or int.from_bytes(raw[5:7], "little") + 7 != len(raw)
        or library().dxl_crc(raw, len(raw) - 2) != int.from_bytes(raw[-2:], "little")
    ):
        raise ValueError("Malformed DYNAMIXEL packet")
    body = raw[7:-2].replace(HEADER + b"\xfd", HEADER)
    if body.replace(HEADER, HEADER + b"\xfd") != raw[7:-2]:
        raise ValueError("Invalid byte stuffing")
    return raw[4], body[0], body[1:]


class Bus:
    """A virtual half-duplex link. Time is 8N1 wire time plus per-request delay."""

    def __init__(self):
        self.rows = [bytearray(147) for _ in range(15)]
        for device, row in zip(IDS, self.rows, strict=True):
            struct.pack_into("<H", row, 0, 1200)
            row[7:12] = bytes([device, 4, 0, 0, 3])
            row[144:147] = b"\x32\x00\x19"
        self.baud = 2_000_000
        self.delay_us = 100
        self.elapsed = 0
        self.drop = self.corrupt = self.lose_goal = None
        self.error = None
        self.exchange = EXCHANGE(self._transfer)

    @property
    def enabled(self):
        return [r[64] for r in self.rows]

    def expire(self, silence_us):
        for row in self.rows:
            if row[64] and 0 < row[98] < 128 and silence_us > row[98] * 20000:
                # A bus watchdog fault makes the goal registers read-only.
                row[98] = 255

    def transact(self, raw):
        device, op, params = unpack(raw)
        if device != BROADCAST and device not in IDS:
            return b""
        if op == 1 and not params:
            devices = IDS if device == BROADCAST else [device]
            address, width = 0, 2
        elif op in (2, 0x82, 0x83):
            if (op == 2) != (device != BROADCAST) or len(params) < 4:
                raise ValueError("Invalid group request")
            address, width = struct.unpack_from("<HH", params)
            if not width or address + width > 147:
                raise ValueError("Address outside register model")
            if op == 0x83:
                if (address, width) not in {(64, 1), (84, 2), (98, 1), (116, 4)}:
                    raise ValueError("Unexpected register write")
                entries = list(struct.iter_unpack(f"<B{width}s", params[4:]))
                for axis, value in entries:
                    if axis not in IDS:
                        continue
                    row = self.rows[axis - 1]
                    if address == 116 and (axis == self.lose_goal or row[98] == 255):
                        continue
                    if address == 64 and row[70] and value[0]:
                        continue
                    row[address : address + width] = value
                return b""
            devices = params[4:] if op == 0x82 else [device]
        else:
            raise ValueError("Unsupported instruction")
        result = bytearray()
        for axis in devices:
            if axis not in IDS or self.drop == axis:
                continue
            row = self.rows[axis - 1]
            data = bytes([0x80 if row[70] else 0]) + row[address : address + width]
            result += packet(axis, 0x55, data + (row[6:7] if op == 1 else b""))
            if self.corrupt == axis:
                result[-1] ^= 1
        return bytes(result)

    def _transfer(self, src, n, dst, capacity, count):
        try:
            raw = c.string_at(src, n)
            reply = self.transact(raw)
            self.elapsed += ((n + len(reply)) * 10_000_000 + self.baud - 1) // self.baud
            if count:
                self.elapsed += self.delay_us
            if len(reply) > capacity:
                return -1
            if reply:
                c.memmove(dst, reply, len(reply))
            return len(reply)
        except Exception as exc:  # noqa: BLE001
            self.error = exc  # ctypes callbacks cannot propagate Python exceptions.
            return -1
