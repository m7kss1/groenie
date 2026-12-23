"""Offline checks for make lab-test. Real policy downloads are separate from CI."""

import asyncio
import base64
import itertools
import json
import struct
from types import SimpleNamespace

import httpx
import numpy as np
import pytest
from mcap.reader import make_reader
from websockets.sync.client import connect

from groenie.c10 import bench_sim
from groenie.lab.experiments import Lab
from groenie.lab.policy import Walker, verified
from groenie.lab.server import application
from groenie.lab.telemetry import Stream, replay
from groenie.lab.trial import Trial


class Network:
    """Contract fixture with a distinctive action per axis in Pollen order."""

    def __init__(self):
        self.output = np.arange(14, dtype=np.float32)[None] * 0.0001

    def get_inputs(self):
        return [SimpleNamespace(name="obs", shape=[1, 61])]

    def get_outputs(self):
        return [SimpleNamespace(name="actions", shape=[1, 14])]

    def get_modelmeta(self):
        return SimpleNamespace(
            custom_metadata_map={
                "default_joint_pos": "0,-.087,-.458,-.005,.453,.349,.349,0,0,0,.087,.458,.005,-.453",
                "action_scale": "1",
                "joint_names": "left_hip_yaw,left_hip_roll,left_hip_pitch,left_knee,left_ankle,"
                "neck_pitch,head_pitch,head_yaw,head_roll,right_hip_yaw,right_hip_roll,"
                "right_hip_pitch,right_knee,right_ankle",
            }
        )

    def run(self, names, inputs):
        assert names == ["actions"]
        assert inputs["obs"].shape == (1, 61) and inputs["obs"].dtype == np.float32
        return [self.output]


def test_mapping_timing_and_invalid_data():
    s = bench_sim()
    net = Network()
    walker = Walker(s, net)
    s.data.sensor("gyro").data[:] = [2, 3, 4]
    target = walker.infer(0.1)
    np.testing.assert_allclose(walker.obs[:6], [-3, 2, 4, 0, 0, -1])
    assert walker.obs[48] == pytest.approx(0.1)
    np.testing.assert_allclose((target - walker.home)[[5, 10, 14]], [0.0009, 0.0005, 0], atol=1e-7)
    walker.infer(0)
    np.testing.assert_array_equal(walker.obs[34:48], net.output[0])
    net.output[0, 0] = np.nan
    with pytest.raises(ValueError, match="output"):
        walker.infer(0)
    with pytest.raises(ValueError, match="digest"):
        verified("velstand", b"untrusted")
    with pytest.raises(ValueError, match="Invalid"):
        Trial("gait", {}, delay=17)


def test_one_trial_one_file_and_synced_replay(tmp_path):
    lab = Lab(tmp_path, {"velstand": Network()})
    try:
        lab.begin("velstand")
        with pytest.raises(RuntimeError):
            lab.begin("gait")
        for _ in range(81):
            lab.advance()
        lab.finish("Stopped")
        path = tmp_path / (lab.run_id + ".mcap")
        with path.open("rb") as f:
            rec = make_reader(f)
            data = list(rec.iter_messages())
        topics = {ch.topic for _, ch, _ in data}
        assert {
            "/groenie/" + k
            for k in ("imu", "joints", "state", "tf", "policy", "eye", "depth", "tof")
        } <= topics
        policy = [msg for _, ch, msg in data if ch.topic == "/groenie/policy"]
        assert len(policy) == 26
        for a, b in itertools.pairwise(policy):
            assert b.log_time - a.log_time == 20_000_000
        assert len(json.loads(policy[0].data)["observation"]) == 61
        frames = replay(path)
        assert base64.b64decode(frames[0]["eye"]).startswith(b"\xff\xd8")
        assert sum("eye" in frame for frame in frames) == 5
        assert frames[-1]["state"]["result"] == "Stopped"
        assert frames[-1]["t"] == 0.81
        assert len(frames[0]["links"]) == 17 * 7
        assert len(lab.history()) == 1
        lab.begin(live=True)
        for _ in range(32):
            lab.advance()
        assert lab.view["id"] == "live"
        assert not list(tmp_path.glob("*.partial"))
    finally:
        lab.close()


def test_server_is_read_only():
    stream = Stream()
    server = stream.serve("127.0.0.1", 0)
    try:
        stream.send("state", {"time_s": 0.0}, 1)
        with connect(
            f"ws://127.0.0.1:{server.port}", subprotocols=["foxglove.sdk.v1"], proxy=None
        ) as conn:
            info = json.loads(conn.recv(timeout=4))
            assert not info["capabilities"]
            channels = json.loads(conn.recv(timeout=4))["channels"]
            channel = next(c for c in channels if c["topic"] == "/groenie/state")
            conn.send(
                json.dumps(
                    {"op": "subscribe", "subscriptions": [{"id": 7, "channelId": channel["id"]}]}
                )
            )
            for i in range(1, 51):
                stream.send("state", {"time_s": i / 100}, i * 10_000_000)
                try:
                    packet = conn.recv(timeout=0.05)
                except TimeoutError:
                    continue
                op, slot, t = struct.unpack_from("<BIQ", packet)
                assert op == 1 and slot == 7
                assert json.loads(packet[13:])["time_s"] == t / 1e9
                break
            else:
                pytest.fail("No live sample")
    finally:
        server.stop()


def test_api_respects_host_mode_and_recording_boundary(tmp_path):
    lab = Lab(tmp_path, {})
    lab.begin(live=True)
    app = application(lab, b"", ["127.0.0.1"], 8767)

    async def verify():
        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url="http://127.0.0.1:8766"
        ) as client:
            assert (await client.get("/", headers={"host": "untrusted.invalid"})).status_code == 400
            assert (await client.get("/layout.json")).json()["layout"]["direction"] == "row"
            url = "/control/run"
            assert (
                await client.post(
                    url, json={"mode": "gait"}, headers={"Origin": "http://other.test"}
                )
            ).status_code == 403
            assert (await client.post(url, json={"mode": "unknown"})).status_code == 400
            assert (await client.post(url, json={"mode": "gait"})).status_code == 200
            assert (await client.post("/control/ball", json={})).status_code == 400
            for _ in range(25):
                lab.advance()
            await client.post("/control/stop", json={})
            rid = (await client.get("/history")).json()["runs"][0]["id"]
            assert (await client.get(f"/runs/{rid}.mcap")).content.startswith(b"\x89MCAP")
            assert (await client.get(f"/replay/{rid}")).json()[-1]["t"] == 0.25
            assert (await client.get("/runs/unknown.mcap")).status_code == 404

    try:
        asyncio.run(verify())
    finally:
        lab.close()
