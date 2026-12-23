import asyncio
import base64
import io
import json
import struct

import httpx
import numpy as np
import pytest
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from PIL import Image

from groenie.firmware import Command
from groenie.media import Cameras
from groenie.sim import Simulation
from groenie.stream import pose_event
from groenie.studio import make_app


@pytest.fixture(scope="module")
def studio():
    sim = Simulation()
    cameras = Cameras(sim, 400)
    try:
        yield sim, cameras
    finally:
        cameras.close()


def test_render_and_aim(studio):
    sim, cameras = studio
    sim.reset()
    sim.advance(100)
    assert sim.model.nmesh > 0
    assert cameras.pixels("front").std() > 25
    assert cameras.aim_at_ball()
    sim.advance(100)
    assert sim.tof()[3, 3] < 0.38
    assert -24 < sim.command.yaw < -16
    sim.set_command(Command(yaw=40))
    sim.advance(100)
    assert not cameras.aim_at_ball()
    assert sim.command.yaw == 40


def test_browser_and_mcp_share_a_robot(studio):
    sim, cameras = studio
    sim.reset()
    app = make_app(sim, cameras)
    url = "http://127.0.0.1:8765"

    async def verify():
        async with (
            app.router.lifespan_context(app),
            httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url=url) as http,
        ):
            panel = await http.get("/")
            assert panel.status_code == 200
            for element in ("<audio", 'id="chat"', 'id="words"', "AudioContext"):
                assert element not in panel.text
            for action in ("chat", "say", "playback"):
                response = await http.post(
                    f"/control/{action}", json={"text": "Hello", "token": "old"}
                )
                assert response.status_code == 404
            assert (await http.get("/viewer.js")).status_code == 200
            packet = (await http.get("/mesh")).content
            n, links = struct.unpack_from("<II", packet)
            assert links == sim.model.nbody
            indices = np.frombuffer(packet, dtype="<u4", offset=8 + n * 16)
            assert indices.size % 3 == 0 and indices.max() < n
            assert 0 < indices.size // 3 < sim.model.nmeshface
            features = np.frombuffer(packet, dtype="u1", offset=8, count=16 * n).reshape(n, 16)[
                :, 13
            ]
            assert set(features) == {0, 1, 2}
            event = json.loads(pose_event(sim).removeprefix("data:"))
            matrices = np.asarray(event["links"]).reshape(links, 7)
            np.testing.assert_allclose(matrices[:, :3], sim.data.xpos, atol=1e-6)
            sensors = (await http.get("/frame?sensors=1")).json()
            assert "body" not in sensors and "eye" in sensors
            assert sensors["pet"] and not sensors["pet"]["present"]
            for kind in ("walk", "say", "unknown"):
                assert (await http.post("/control/event", json={"kind": kind})).status_code == 400
            for kind in ("arrive", "start", "done"):
                assert (await http.post("/control/event", json={"kind": kind})).status_code == 204
                sim.advance(10)
            assert sim.telemetry()["pet"]["attention"] == "Celebrating"
            for mode in ("manual", "pet"):
                assert (await http.post("/control/mode", json={"mode": mode})).status_code == 204
                assert sim.desk.enabled == (mode == "pet")
            assert event["mouth"] == 0
            await http.post("/control/auto", json={"enabled": False})
            assert not sim.autonomous
            await http.post("/control/reset", json={})
            assert sim.autonomous
            assert (await http.post("/control/pose", json={"yaw": 999})).status_code == 400
            async with (
                streamable_http_client(url + "/mcp", http_client=http) as (r, w, _),
                ClientSession(r, w) as client,
            ):
                await client.initialize()
                tools = {t.name for t in (await client.list_tools()).tools}
                assert tools == {"observe", "see", "pose", "reset", "find_ball"}
                assert (await client.call_tool("pose", {"pitch": 999})).isError
                assert not (await client.call_tool("pose", {"expression": "curious"})).isError
                sim.advance(100)
                frame = (await http.get("/frame")).json()
                assert frame["pet"] is None
                assert frame["command"]["expression"] == "curious"
                assert frame["joints_rad"]["head_roll"] < -0.1
                assert frame["ring_rgb"][2] > 200
                image = (await client.call_tool("see")).content[0]
                rgb = Image.open(io.BytesIO(base64.b64decode(image.data)))
                assert rgb.size == (640, 360) and np.std(rgb) > 20
                assert not (await client.call_tool("find_ball")).isError
                assert sim.command.yaw < -10
                assert not (await client.call_tool("reset")).isError
                await http.post("/control/pose", json={"yaw": 15})
                state = (await client.call_tool("observe")).structuredContent
                assert state["command"]["yaw"] == 15

    asyncio.run(verify())


def test_tailnet_keeps_mcp_local(studio):
    sim, cameras = studio
    app = make_app(sim, cameras, tailnet=["100.64.0.10"])

    async def verify():
        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url="http://100.64.0.10:8765"
        ) as client:
            assert (await client.get("/viewer.js")).status_code == 200
            assert (await client.post("/mcp", headers={"Host": "localhost"})).status_code == 404

    asyncio.run(verify())
