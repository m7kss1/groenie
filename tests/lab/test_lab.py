"""Offline office, camera, Foxglove and MCAP checks."""

import base64
import itertools
import struct

import numpy as np
import pytest
from mcap.reader import make_reader

from groenie.lab.experiments import Lab
from groenie.lab.telemetry import replay
from groenie.lab.trial import Trial


def test_incomplete_recording_stays_out_of_history(tmp_path):
    lab = Lab(tmp_path)
    try:
        lab.begin("office")
        writer = lab.writer

        class ShortWrite:
            def close(self):
                writer.close()
                lab.partial.write_bytes(b"\x89MCAP0\r\n")

        lab.writer = ShortWrite()
        with pytest.raises(RuntimeError, match="Incomplete MCAP"):
            lab.finish("Stopped")
        assert lab.partial.exists()
        assert not list(tmp_path.glob("*.mcap"))
        assert not lab.history()
    finally:
        lab.close()


def test_one_trial_one_file_and_synced_replay(tmp_path):
    lab = Lab(tmp_path)
    try:
        lab.begin("office")
        with pytest.raises(RuntimeError):
            lab.begin("track")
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
            for k in ("imu", "joints", "state", "tf", "scene", "eye", "depth", "tof")
        } <= topics
        samples = [msg for _, ch, msg in data if ch.topic == "/groenie/joints"]
        assert len(samples) == 42
        for a, b in itertools.pairwise(samples[:-1]):
            assert b.log_time - a.log_time == 20_000_000
        assert samples[-1].log_time - samples[0].log_time == 810_000_000
        frames = replay(path)
        assert base64.b64decode(frames[0]["eye"]).startswith(b"\xff\xd8")
        assert sum("eye" in frame for frame in frames) == 5
        assert frames[-1]["state"]["result"] == "Stopped"
        assert frames[-1]["t"] == 0.81
        assert len(frames[0]["links"]) == 17 * 7
        assert len(lab.history()) == 1
        lab.begin("office", live=True)
        for _ in range(32):
            lab.advance()
        assert lab.view["id"] == "live"
        assert not list(tmp_path.glob("*.partial"))
    finally:
        lab.close()


@pytest.mark.parametrize("delay", [16, 20, 24])
def test_office_route_stops_and_turns_on_sensor_data(delay):
    trial = Trial("office", delay=delay)
    try:
        assert trial.sim.tof().shape == (8, 8)
        assert 0.85 < trial.sim.tof()[3, 3] < 0.95
        names = {trial.sim.model.geom(i).name for i in range(trial.sim.model.ngeom)}
        assert "panel" not in names and "ball" not in names
        phases = []
        while not trial.result:
            trial.step()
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
    trial = Trial("office")
    try:
        # Put the robot against the slatted planter before a physics update.
        trial.sim.data.qpos[1] = -0.92
        trial.step()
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
    lab = Lab(tmp_path / "runs")
    hub = Hub()
    lab.stream.sink = hub.publish
    try:
        lab.begin("office")
        lab.finish("Stopped")
        with TestClient(studio(lab, hub, ["testserver"], web)) as client:
            assert client.get("/", headers={"host": "untrusted.invalid"}).status_code == 400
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
    trial = Trial(mode)
    phases = set()
    yaw = []
    try:
        while not trial.result:
            trial.step()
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
