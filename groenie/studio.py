"""One local simulation shared by the browser and Nerve's HTTP MCP client."""

import asyncio
import base64
import socket
import subprocess
import time
from pathlib import Path
from typing import Literal

import uvicorn
from mcp.server.fastmcp import FastMCP, Image
from starlette.middleware.trustedhost import TrustedHostMiddleware
from starlette.responses import HTMLResponse, JSONResponse, Response, StreamingResponse

from .desk import Desk
from .firmware import TICK, Command
from .media import VIEWS, Cameras
from .sim import Simulation
from .stream import mesh_packet, pose_event


def make_app(sim, cameras, *, tailnet=None):
    sim.desk = Desk(cameras)
    packet = mesh_packet(sim.model)
    server = FastMCP("Groenie", stateless_http=True, json_response=True)

    @server.tool()
    async def observe() -> dict[str, object]:
        """Read simulated joint angles (rad), both IMUs (m/s², rad/s), foot loads (N)
        8×8 ToF (m, -1 if out of range, row-major from top left), and estimated
        XL330 bus (V), input and winding currents (A), torque and friction bounds (Nm)."""
        return sim.telemetry()

    @server.tool()
    async def see() -> Image:
        """See a 640×360 RGB frame from Groenie's simulated eye."""
        return Image(data=cameras.capture("head_camera"), format="png")

    @server.tool()
    async def pose(
        expression: Literal[
            "idle", "curious", "working", "success", "alert", "rest", "greet", "sleeping", "sad"
        ] = "idle",
        yaw: float = 0,
        pitch: float = 0,
    ) -> dict[str, object]:
        """Set a simulated expression and gaze in degrees. Yaw ±40 (positive left),
        pitch ±12 (positive up). Switches to manual mode until reset or Desk pet.
        Motion is rate-limited. No walking or physical I/O."""
        sim.set_command(Command(expression, yaw, pitch))
        return sim.telemetry()["command"]

    @server.tool()
    async def find_ball() -> bool:
        """Aim once at the orange calibration ball using RGB. False if not visible."""
        return cameras.aim_at_ball()

    @server.tool()
    async def reset() -> str:
        """Return the simulation to HOME and reset its clock."""
        sim.reset()
        return "HOME"

    @server.custom_route("/", methods=["GET"])
    async def index(request):
        return HTMLResponse(
            Path(__file__).with_name("studio.html").read_text(),
            headers={"Cache-Control": "no-cache"},
        )

    @server.custom_route("/viewer.js", methods=["GET"])
    async def viewer(request):
        return Response(
            Path(__file__).with_name("viewer.js").read_bytes(), media_type="text/javascript"
        )

    @server.custom_route("/mesh", methods=["GET"])
    async def mesh(request):
        return Response(
            packet,
            media_type="application/octet-stream",
            headers={"Content-Encoding": "gzip", "Cache-Control": "private, max-age=300"},
        )

    @server.custom_route("/live", methods=["GET"])
    async def live(request):
        async def poses():
            while True:
                yield pose_event(sim)
                await asyncio.sleep(0.030)

        return StreamingResponse(
            poses(), media_type="text/event-stream", headers={"Cache-Control": "no-store"}
        )

    @server.custom_route("/frame", methods=["GET"])
    async def frame(request):
        view = request.query_params.get("view", "portrait")
        if view not in VIEWS:
            return Response(status_code=400)
        payload = sim.telemetry()
        payload["eye"] = base64.b64encode(cameras.capture("head_camera", "JPEG")).decode()
        if request.query_params.get("sensors") != "1":
            payload["body"] = base64.b64encode(cameras.capture(view, "JPEG")).decode()
        return JSONResponse(payload, headers={"Cache-Control": "no-store"})

    @server.custom_route("/control/{action}", methods=["POST"])
    async def control(request):
        if request.headers.get("content-type") != "application/json":
            return Response(status_code=415)
        action = request.path_params["action"]
        try:
            values = await request.json()
            if not isinstance(values, dict):
                return Response(status_code=400)
            if action == "mode" and values.get("mode") in ("pet", "manual"):
                if values["mode"] == "manual":
                    sim.set_command(Command())
                elif not sim.desk.enabled:
                    sim.autonomous = True
                    sim.desk.reset()
            elif action == "event":
                sim.desk.event(**values)
            elif action == "auto" and isinstance(values.get("enabled"), bool):
                if sim.desk.enabled:
                    sim.set_command(Command())
                sim.autonomous = values["enabled"]
            elif action == "nudge":
                sim.nudge()
            elif action == "aim":
                sim.set_command(
                    Command(sim.command.expression, values["yaw"], values["pitch"]), restart=False
                )
            elif action == "reset":
                await reset()
            elif action == "pose":
                await pose(**values)
            elif action == "find_ball":
                if not await find_ball():
                    raise ValueError("Ball out of view. Reset the head and try again.")
            else:
                return Response(status_code=404)
        except (ValueError, KeyError, TypeError, RuntimeError) as error:
            return JSONResponse({"error": str(error)}, status_code=400)
        return Response(status_code=204)

    app = server.streamable_http_app()
    hosts = ["localhost", "127.0.0.1"]
    if tailnet:
        hosts.extend(tailnet)
        app.add_middleware(PanelOnly, address=tailnet[0])
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=hosts)
    return app


class PanelOnly:
    """On the Tailscale listener expose only the dashboard, even for a forged Host."""

    def __init__(self, app, address):
        self.app, self.address = app, address

    async def __call__(self, scope, receive, send):
        if (
            scope["type"] == "http"
            and scope["server"][0] == self.address
            and scope["path"] not in ("/", "/live", "/frame", "/mesh", "/viewer.js")
            and not scope["path"].startswith("/control/")
        ):
            return await Response(status_code=404)(scope, receive, send)
        return await self.app(scope, receive, send)


async def run(port, share=False):
    sim = Simulation()
    cameras = Cameras(sim)
    tailnet = None
    if share:
        import json

        local = json.loads(
            await asyncio.to_thread(subprocess.check_output, ["tailscale", "status", "--json"])
        )["Self"]
        address = next(ip for ip in local["TailscaleIPs"] if ":" not in ip)
        dns = local["DNSName"].rstrip(".")
        tailnet = [address, dns, dns.split(".")[0]]
    app = make_app(sim, cameras, tailnet=tailnet)
    config = uvicorn.Config(
        app, host="127.0.0.1", port=port, access_log=False, timeout_graceful_shutdown=2
    )
    server = uvicorn.Server(config)
    sockets = [config.bind_socket()]
    if tailnet:
        sockets.append(socket.create_server((tailnet[0], port)))
        print(f"Groenie · http://{tailnet[0]}:{port}/", flush=True)

    async def clock():
        last = time.monotonic()
        while True:
            await asyncio.sleep(TICK)
            ticks = int((time.monotonic() - last) / TICK)
            # Avoid replaying an entire laptop suspend. All GL and physics calls
            # stay on the same thread, including MCP and dashboard snapshots.
            sim.advance(min(ticks, 100))
            last += ticks * TICK

    try:
        async with asyncio.TaskGroup() as tasks:
            timer = tasks.create_task(clock())
            await server.serve(sockets=sockets)
            timer.cancel()
    finally:
        cameras.close()
