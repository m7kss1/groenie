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
            assert (await client.post("/control/ball", json={})).status_code == 200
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


@pytest.mark.parametrize("delay", [16, 20, 24])
def test_office_route_stops_and_turns_on_sensor_data(delay):
    trial = Trial("office", {}, delay=delay)
    try:
        assert trial.sim.tof().shape == (8, 8)
        assert 0.85 < trial.sim.tof()[3, 3] < 0.95
        names = {trial.sim.model.geom(i).name for i in range(trial.sim.model.ngeom)}
        assert "panel" not in names and "ball" not in names
        phases = []
        while not trial.result:
            trial.step(None)
            if not phases or phases[-1] != trial.phase:
                phases.append(trial.phase)
        assert phases[:4] == ["Ready", "Walk", "Brake", "Check"]
        assert phases[4] in ("Turn left", "Turn right")
        assert phases[5:7] == ["Recheck", "Walk"]
        assert trial.result == "Settled", trial.state()
        assert trial.patrol.turns >= 1 and trial.peak < 10 and trial.tick == 6000
        assert abs(trial.state()["left_m"]) > 1
        assert not trial.sim.environment_contact
    finally:
        trial.close()


def test_office_short_contact_latches():
    trial = Trial("office", {})
    try:
        # Put the robot against the slatted planter before a physics update.
        trial.sim.data.qpos[1] = -0.92
        trial.step(None)
        assert trial.result == "Office contact"
    finally:
        trial.close()


def test_studio_open_protocol_and_embedded_assets(tmp_path):
    from starlette.testclient import TestClient
    from starlette.websockets import WebSocketDisconnect

    from groenie.lab.protocol import PROTOCOL, Hub
    from groenie.lab.studio import application as studio

    web = tmp_path / "web"
    web.mkdir()
    (web / "index.html").write_text("/*FOXGLOVE_STUDIO_DEFAULT_LAYOUT_PLACEHOLDER*/")
    lab = Lab(tmp_path / "runs", networks={})
    hub = Hub()
    lab.stream.sink = hub.publish
    try:
        lab.begin("office")
        lab.finish("Stopped")
        with TestClient(studio(lab, hub, ["testserver"], web)) as client:
            assert "Rover scenarios" in client.get("/").text
            config = client.get("/config").json()
            assert config["scenarios"]["track"]["title"] == "Follow ball"
            assert config["rig"]["signal"] == config["rig"]["head"]
            assert client.get("/link/head.glb").content.startswith(b"glTF")
            assert client.get("/link/missing.glb").status_code == 404
            assert client.get("/state").json()["model"] == "v01"
            assert (
                client.get("/studio").json()["configById"]["3D!robot"]["followTf"] == "inspection"
            )
            assert client.get("/office.glb").content.startswith(b"glTF")
            assert "remote-file" in str(client.get("/replay").url)
            assert client.get("/office.mcap", headers={"Range": "bytes=0-7"}).status_code == 206
            with (
                pytest.raises(WebSocketDisconnect),
                client.websocket_connect(
                    "/ws", subprotocols=[PROTOCOL], headers={"origin": "http://elsewhere.test"}
                ),
            ):
                pass
            with client.websocket_connect("/ws", subprotocols=[PROTOCOL]) as ws:
                assert ws.receive_json()["capabilities"] == []
                channels = {c["topic"]: c for c in ws.receive_json()["channels"]}
                scene = channels["/groenie/scene"]
                assert scene["schemaName"] == "foxglove.SceneUpdate"
                assert channels["/groenie/tf"]["schemaName"] == "foxglove.FrameTransforms"
                ws.send_json(
                    {"op": "subscribe", "subscriptions": [{"id": 91, "channelId": scene["id"]}]}
                )
                packet = ws.receive_bytes()
                assert struct.unpack_from("<BI", packet) == (1, 91)
                assert packet.count(b"glTF") >= 17
            body = {"action": "record", "delay": 20, "mode": "select"}
            assert (
                client.post(
                    "/run", json=body, headers={"origin": "http://elsewhere.test"}
                ).status_code
                == 403
            )
            assert client.post("/run", json={**body, "mode": "unknown"}).status_code == 400
            assert client.post("/run", json=body).json()["recording"]
            pause = {**body, "action": "pause"}
            assert client.post("/run", json={**pause, "sequence": 0}).status_code == 409
            assert client.post("/run", json=pause).json()["paused"]
            # Keep rendering on the same thread that owns the EGL context.
            before = lab.trial.tick
            client.portal.call(lab.advance)
            assert lab.trial.tick == before
            assert not client.post("/run", json={**pause, "action": "resume"}).json()["paused"]
            client.portal.call(lab.advance)
            assert lab.trial.tick == before + 1
            assert client.post("/run", json=body).status_code == 400
            assert not client.post("/run", json={**body, "action": "stop"}).json()["recording"]
            record = client.get("/report.json").json()["runs"][0]
            assert record["mode"] == "select" and record["result"] == "Stopped"
            assert client.get("/runs/" + record["id"] + ".mcap").content.startswith(b"\x89MCAP")
            assert client.get("/runs/invalid.mcap").status_code == 404
    finally:
        lab.close()


@pytest.mark.parametrize("mode", ["track", "recover", "select"])
def test_visual_servo_in_the_office(mode):
    trial = Trial(mode, {})
    phases = set()
    yaw = []
    try:
        while not trial.result:
            trial.step(None)
            phases.add(trial.phase)
            yaw.append(trial.sim.data.joint("head_yaw").qpos[0])
        score = trial.focus()
        assert trial.result == "Complete"
        assert trial.peak < 4 and np.ptp(yaw) > 0.7
        assert 0 < score["mean_error_deg"] < 6
        if mode == "recover":
            assert {"Holding", "Searching", "Tracking"} <= phases
            assert score["acquisitions"] >= 3 and 50 < score["coverage_pct"] < 90
        else:
            assert score["coverage_pct"] >= 95 and score["acquisitions"] == 1
    finally:
        trial.close()


def test_detector_ignores_distractor_and_needs_pixels():
    from groenie.lab.vision import detect

    image = np.zeros((360, 640, 3), np.uint8)
    assert detect(image, blue=True) is None
    image[30:51, 200:221] = [240, 52, 5]
    image[150:171, 300:321] = [36, 85, 245]
    assert detect(image, blue=True) == (310, 160)
    assert detect(image, blue=False) == (210, 40)


def test_ball_rail_steers_from_pixels_only(monkeypatch):
    trial = Trial("observe", {}, live=True)
    try:
        for _ in range(160):
            trial.step(None)
        assert trial.sim.command.yaw < -14
        with monkeypatch.context() as patch:
            patch.setattr(trial.eye, "ball_bearing", lambda: None)
            trial.ball.move()
            for _ in range(220):
                trial.step(None)
            assert trial.sim.model.geom("ball").pos[0] > 0.15
            assert trial.phase == "Lost"
            assert trial.sim.command.yaw < -14
        for _ in range(120):
            trial.step(None)
        assert trial.phase == "Tracking"
        assert trial.sim.command.yaw > 14
    finally:
        trial.close()
