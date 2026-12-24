import csv
from dataclasses import replace
from math import pi

import numpy as np
import pytest

from groenie import ROOT
from groenie.firmware import Controller
from groenie.fixture import Gate, Sample, project
from tools.fixture import calibrate

FIRST = Sample(65535, 2**32 - 5000, 7, (1.0, 0.0, -0.1), (0.0, 0.0, 9.81), (5, 3456))
NEXT = replace(FIRST, sequence=0, micros=5000)


def test_fixture_wire_format_and_counter_wrap():
    g = Gate()
    f = g.accept(FIRST.encode(), 0, 5, 0.3, 25, budget=1)
    assert np.allclose(f.accel, FIRST.accel, atol=0.003) and np.allclose(
        f.gyro, FIRST.gyro, atol=0.001
    )
    assert f.adc == FIRST.adc
    g.accept(NEXT.encode(), 0.01, 5, 0.4, 25, budget=1)
    with pytest.raises(ValueError, match="watchdog"):
        g.poll(0.055)


@pytest.mark.parametrize(
    "failure",
    [
        "short",
        "crc",
        "adc",
        "time",
        "sequence",
        "release",
        "disconnect",
        "imu",
        "temperature",
        "low",
        "nan",
        "current",
    ],
)
def test_fault_latches(failure):
    gate = Gate()
    gate.accept(FIRST.encode(), 0, 5, 0.3, 25, budget=1)
    bad = {
        "short": b"G1",
        "crc": NEXT.encode()[:-2] + b"xx",
        "adc": replace(NEXT, adc=(4096, 0)).encode(),
        "time": replace(NEXT, micros=20).encode(),
        "sequence": replace(NEXT, sequence=1).encode(),
        "release": replace(NEXT, flags=6).encode(),
        "disconnect": replace(NEXT, flags=5).encode(),
        "imu": replace(NEXT, flags=3).encode(),
    }
    with pytest.raises(ValueError):
        gate.accept(
            bad.get(failure, NEXT.encode()),
            0.01,
            4 if failure == "low" else 5,
            {"nan": np.nan, "current": 1.1}.get(failure, 0.3),
            50 if failure == "temperature" else 25,
            budget=1,
        )
    with pytest.raises(ValueError):
        gate.accept(NEXT.encode(), 0.02, 5, 0.3, 25, budget=1)


def test_calibration_and_limits(tmp_path):
    p = tmp_path / "readings.csv"
    p.write_text(
        "ID,offset_rad,encoder_ticks,target_ticks,bus_V,current_A\n"
        + "".join(f"1,{-i * pi / 2048},{2048 + i},{2048 + i},5,.13\n" for i in range(-10, 11))
    )
    result = calibrate(p)
    assert result["axis"] == 1 and result["sign"] == -1 and result["home_estimate"] == 2048
    q = Controller().target.copy()
    with pytest.raises(ValueError, match="physical"):
        project(q)
    with (ROOT / "hardware/axes.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    with p.open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        for row in rows:
            writer.writerow(
                {
                    **row,
                    "verified_home_ticks": 2048,
                    "verified_sign": -1,
                    "verified_low": 2000,
                    "verified_high": 2096,
                }
            )
    assert project(q, p) == [2048] * 15
    q[2] += 0.2
    with pytest.raises(ValueError, match="travel"):
        project(q, p)


def test_openrb_capture_fixture():
    data = bytes.fromhex("47310000102700000700000000000000000000010864002c01d2f3")
    frame = Sample.decode(data)
    assert frame.adc == (100, 300) and abs(frame.accel[2] - 9.81) < 0.02
    assert frame.encode() == data


def test_reference_command_is_read_only(tmp_path):
    from io import BytesIO

    from tools.rig import reference

    class Port(BytesIO):
        def read_until(self, delimiter, limit):
            return self.readline(limit)

        def write(self, data):
            assert data == b"T01\n"

    dest = tmp_path / "measurements.csv"
    for i in range(-10, 11):
        port = Port(f"SAMPLE {2048 + i} 2048 50 -11 24\n".encode())
        reference(port, 1, i * pi / 2048, dest)
    result = calibrate(dest)
    assert result["peak_A"] == 0.011 and result["sign"] == 1
    with pytest.raises(RuntimeError):
        reference(Port(b"REFUSED\n"), 1, 0.0, dest)


def test_shadow_transport_and_load_curves():
    from tools.shadow import Observer

    cal = {
        "sensor_to_body": np.eye(3),
        "gyro_bias_rad_s": [0, 0, 0],
        "left": [[0, 0], [100, 2], [4000, 20]],
        "right": [[0, 0], [300, 4], [4000, 25]],
    }
    o = Observer(cal)
    data = bytes.fromhex("47310000102700000700000000000000000000010864002c01d2f3")
    result = o.update(data, 0)
    assert result["loads_N"] == [2.0, 4.0] and not result["balance_warning"]
    with pytest.raises(ValueError, match="watchdog"):
        o.update(data, 0.1)
    with pytest.raises(ValueError, match="rotation"):
        Observer({**cal, "sensor_to_body": -np.eye(3)})
