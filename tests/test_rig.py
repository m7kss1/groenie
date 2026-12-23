from io import BytesIO

import pytest
from PIL import Image

from tools.rig import depth, snapshot


def test_face_frames_and_depth_are_validated(monkeypatch):
    jpeg = BytesIO()
    Image.new("RGB", (640, 480)).save(jpeg, format="JPEG")
    data = jpeg.getvalue()

    class Port(BytesIO):
        def read_until(self, delimiter, limit):
            return self.readline(limit)

        def write(self, data):
            assert data in (b"J", b"T")

    assert snapshot(Port(f"JPEG {len(data)}\n".encode() + data)) == data
    for bad in (b"JPEG 123\n", b"ERR camera\n", b"JPEG 999999\n"):
        with pytest.raises(RuntimeError):
            snapshot(Port(bad))
    monkeypatch.setattr("tools.rig.time.sleep", lambda _: None)
    assert depth(Port(b"WAIT\nMM" + b" -1" * 64 + b"\n")) == [-1] * 64
    with pytest.raises(RuntimeError):
        depth(Port(b"MM 1 2\n"))


def test_fixture_map_matches_controller():
    import csv

    from groenie import ROOT
    from groenie.firmware import Controller

    controller = Controller()
    with (ROOT / "hardware/axes.csv").open() as stream:
        axes = list(csv.DictReader(stream))
    assert [int(r["ID"]) for r in axes] == list(range(1, 16))
    assert sorted(int(r["envelope"]) for r in axes) == list(range(15))
    assert [r["firmware_axis"] for r in axes] == controller.names
    for axis, home in zip(axes, controller.target, strict=True):
        assert abs(float(axis["nominal_home_rad"]) - home) < 1e-6
