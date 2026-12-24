"""Tailnet-optional browser view of one shared, simulation-only Foxglove source."""

import asyncio
import base64
import json
import re
import socket
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path

import uvicorn
from starlette.applications import Starlette
from starlette.middleware.trustedhost import TrustedHostMiddleware
from starlette.responses import FileResponse, JSONResponse, Response, StreamingResponse
from starlette.routing import Route

from ..c10 import bench_sim
from ..stream import mesh_packet
from .telemetry import replay
from .trial import MODES

HERE = Path(__file__).parent


def live_feed(lab):
    """Reuse the latest pose and JPEG. A slow reader drops frames, never physics ticks."""

    async def frames():
        prev = image = status = None
        while True:
            flags = (lab.sequence, lab.paused, bool(lab.writer))
            if lab.view is not prev or flags != status:
                prev, status = lab.view, flags
                payload = dict(prev, sequence=flags[0], paused=flags[1], recording=flags[2])
                if image is not lab.stream.jpeg:
                    image = lab.stream.jpeg
                    payload["eye"] = base64.b64encode(image).decode()
                    payload["boxes"] = lab.stream.boxes
                yield "data:" + json.dumps(payload, separators=(",", ":")) + "\n\n"
            await asyncio.sleep(0.018)

    return StreamingResponse(
        frames(),
        media_type="text/event-stream",
        headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"},
    )


def application(lab, mesh, hosts, ws_port):
    async def index(request):
        return FileResponse(HERE / "index.html", headers={"Cache-Control": "no-store"})

    async def viewer(request):
        return FileResponse(HERE.parent / "viewer.js", media_type="text/javascript")

    async def layout(request):
        return FileResponse(HERE / "layout.json", filename="Groenie-v01.json")

    async def geometry(request):
        return Response(
            mesh, media_type="application/octet-stream", headers={"Content-Encoding": "gzip"}
        )

    async def control(request):
        origin = request.headers.get("origin")
        if origin and origin != "http://" + request.headers["host"]:
            return Response(status_code=403)
        if request.headers.get("content-type") != "application/json":
            return Response(status_code=415)
        try:
            data = await request.json()
            if not isinstance(data, dict):
                return JSONResponse({"error": "Expected trial settings"}, status_code=400)
            action = request.path_params["action"]
            if action == "run":
                mode = data.get("mode")
                speed, delay = data.get("speed", 0.1), data.get("delay", 20)
                if mode not in MODES or type(speed) not in (int, float) or type(delay) is not int:
                    raise ValueError("Unknown trial settings")
                lab.begin(mode, speed, delay)
            elif action == "stop" and lab.writer:
                lab.finish("Stopped")
            elif action == "ball" and lab.trial.live and lab.trial.ball:
                lab.trial.ball.move()
            else:
                raise ValueError("Action unavailable in this mode")
            return JSONResponse({"id": lab.run_id})
        except (ValueError, RuntimeError) as err:
            return JSONResponse({"error": str(err)}, status_code=400)

    async def feed(request):
        return live_feed(lab)

    async def history(request):
        return JSONResponse(
            {"runs": lab.history(), "port": ws_port}, headers={"Cache-Control": "no-store"}
        )

    async def recording(request):
        name = request.path_params["name"]
        if not re.fullmatch(r"[0-9]{8}T[0-9]{12}Z", name):
            return Response(status_code=404)
        path = lab.directory / f"{name}.mcap"
        if not path.is_file():
            return Response(status_code=404)
        if request.url.path.startswith("/replay/"):
            return JSONResponse(await asyncio.to_thread(replay, path))
        return FileResponse(
            path, filename=f"Groenie-v01-{name}.mcap", media_type="application/octet-stream"
        )

    app = Starlette(
        routes=[
            Route("/", index),
            Route("/viewer.js", viewer),
            Route("/mesh", geometry),
            Route("/layout.json", layout),
            Route("/feed", feed),
            Route("/control/{action}", control, methods=["POST"]),
            Route("/history", history),
            Route("/runs/{name}.mcap", recording),
            Route("/replay/{name}", recording),
        ]
    )
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=hosts)
    return app


async def interfaces(tailnet):
    addresses = ["127.0.0.1"]
    hosts = ["localhost"]
    if tailnet:
        device = json.loads(
            await asyncio.to_thread(subprocess.check_output, ["tailscale", "status", "--json"])
        )["Self"]
        addresses.append(next(ip for ip in device["TailscaleIPs"] if ":" not in ip))
        dns = device["DNSName"].rstrip(".")
        hosts.extend([dns, dns.split(".")[0]])
    return addresses, addresses + hosts


async def run(lab, port, ws_port, tailnet):
    addresses, hosts = await interfaces(tailnet)
    mesh = mesh_packet(bench_sim(visual=True).model, stl=True)
    app = application(lab, mesh, hosts, ws_port)
    config = uvicorn.Config(app, access_log=False, timeout_graceful_shutdown=2)
    server = uvicorn.Server(config)

    async def clock():
        last = time.monotonic()
        ended = None
        while True:
            await asyncio.sleep(0.005)
            now = time.monotonic()
            if lab.trial.result:
                if ended is None:
                    ended = now
                if now - ended > 2:
                    lab.begin(live=True)
                last = now
                continue
            ended = None
            ticks = int((now - last) * 100)
            last += ticks / 100
            for _ in range(min(ticks, 20)):
                lab.advance()

    with ExitStack() as stack:
        sockets = []
        for address in addresses:
            listener = lab.stream.serve(address, ws_port)
            stack.callback(listener.stop)
            sockets.append(stack.enter_context(socket.create_server((address, port))))
            print(
                f"Groenie Lab · http://{address}:{port}/ · Foxglove ws://{address}:{ws_port}",
                flush=True,
            )
        lab.begin(live=True)
        async with asyncio.TaskGroup() as group:
            timer = group.create_task(clock())
            try:
                await server.serve(sockets=sockets)
            finally:
                timer.cancel()
