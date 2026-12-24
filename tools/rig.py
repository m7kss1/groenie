"""USB-only acquisition and single-servo fixture control. Requires pyserial."""

import argparse
import csv
import io
import math
import time
from pathlib import Path

from PIL import Image


def line(port):
    data = port.read_until(b"\n", 1024)
    if not data.endswith(b"\n"):
        raise RuntimeError("No complete USB reply")
    return data.decode("ascii").strip()


def snapshot(port):
    port.write(b"J")
    header = line(port).split()
    if len(header) != 2 or header[0] != "JPEG" or not 1 <= int(header[1]) <= 512_000:
        raise RuntimeError("Invalid camera response")
    frame = port.read(int(header[1]))
    if len(frame) != int(header[1]):
        raise RuntimeError("Truncated JPEG")
    with Image.open(io.BytesIO(frame)) as image:
        if image.format != "JPEG" or image.size != (640, 480):
            raise RuntimeError("Unexpected camera format")
        image.verify()
    return frame


def depth(port):
    for _ in range(10):
        port.write(b"T")
        row = line(port)
        if row == "WAIT":
            time.sleep(0.12)
            continue
        tag, *values = row.split()
        if tag != "MM" or len(values) != 64:
            raise RuntimeError("Invalid depth response")
        return [int(value) for value in values]
    raise RuntimeError("Depth sensor timed out")


def reference(port, axis, offset, path):
    if not math.isfinite(offset) or abs(offset) > math.pi:
        raise ValueError("Invalid reference angle")
    port.write(f"T{axis:02d}\n".encode())
    data = line(port).split()
    if len(data) != 6 or data[0] != "SAMPLE":
        raise RuntimeError("Axis unavailable or torque enabled")
    ticks, target, voltage, current, temp = map(int, data[1:])
    fields = ["ID", "offset_rad", "encoder_ticks", "target_ticks", "bus_V", "current_A", "temp_C"]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", newline="") as stream:
        writer = csv.writer(stream)
        if stream.tell() == 0:
            writer.writerow(fields)
        writer.writerow([axis, offset, ticks, target, voltage / 10, current / 1000, temp])


def bench(port, axis, jog):
    port.write(f"P{axis:02d}\n".encode())
    response = line(port)
    if not response.startswith("POSITION "):
        raise RuntimeError(response)
    print(response)
    if not jog:
        return
    try:
        port.write(f"A{axis:02d}\n".encode())
        if not line(port).startswith("POSITION ") or line(port) != "HOLD":
            raise RuntimeError("Fixture did not arm")
        for action in (jog.encode(), b"0"):
            port.write(action + b"\n")
            for _ in range(5):
                time.sleep(0.08)
                if port.in_waiting:
                    raise RuntimeError(line(port))
                port.write(b".\n")
    finally:
        port.write(b"X\n")
    if line(port) != "OFF":
        raise RuntimeError("Torque off unconfirmed. Cut motor power.")


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--face", action="store_true")
    group.add_argument("--eye", type=int, choices=range(6))
    group.add_argument("--axis", type=int, choices=range(1, 16))
    parser.add_argument("--jog", choices=["+", "-"])
    parser.add_argument(
        "--reference-rad",
        type=float,
        help="Log torque-off encoder data with an externally measured CAD offset",
    )
    args = parser.parse_args()
    if args.reference_rad is not None and (not args.axis or args.jog):
        parser.error("Use --reference-rad with one torque-off axis")
    if args.jog and not args.axis:
        parser.error("Select one axis for the unloaded fixture")
    with serial.Serial(args.port, 115200, timeout=4, write_timeout=1) as port:
        time.sleep(2)
        port.reset_input_buffer()
        if args.reference_rad is not None:
            reference(
                port, args.axis, args.reference_rad, Path(f"build/fixture/axis{args.axis:02d}.csv")
            )
            return
        if args.axis:
            bench(port, args.axis, args.jog)
            return
        port.write(b"S")
        status = line(port)
        if not status.startswith("FACE 1 "):
            raise RuntimeError("Expected v01 face firmware")
        print(status)
        if args.eye is not None:
            port.write(str(args.eye).encode())
            if line(port) != "OK":
                raise RuntimeError("Eye command failed")
            return
        out = Path("build/face")
        out.mkdir(exist_ok=True, parents=True)
        (out / "camera.jpg").write_bytes(snapshot(port))
        values = depth(port)
        (out / "depth.csv").write_text(
            "".join(",".join(map(str, values[i : i + 8])) + "\n" for i in range(0, 64, 8))
        )
        print("Saved build/face/camera.jpg and depth.csv")


if __name__ == "__main__":
    main()
