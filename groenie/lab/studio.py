"""One isolated office world and the complete open-source Foxglove Studio client."""

import argparse
import asyncio
import json
import os
import re
import socket
import sys
import time
from contextlib import ExitStack
from urllib.parse import urlencode

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

import uvicorn
from starlette.applications import Starlette
from starlette.middleware.trustedhost import TrustedHostMiddleware
from starlette.responses import FileResponse, HTMLResponse, JSONResponse, RedirectResponse, Response
from starlette.routing import Mount, Route, WebSocketRoute
from starlette.staticfiles import StaticFiles

from .. import ROOT
from .experiments import Lab
from .neural import CACHE
from .protocol import Hub
from .scene import room_glb
from .server import HERE, interfaces
from .trial import SCENARIOS
from .vision import present

OUTPUT = ROOT / "build/office"
WEB = OUTPUT / "studio"
LAYOUT = HERE / "office-layout.json"


def application(lab, hub, hosts, web=WEB):
    html = (web / "index.html").read_text()
    marker = "/*FOXGLOVE_STUDIO_DEFAULT_LAYOUT_PLACEHOLDER*/"
    if marker not in html:
        raise RuntimeError("Studio is missing the default layout hook")
    html = html.replace(marker, LAYOUT.read_text())

    async def index(request):
        if request.url.path.startswith("/replay"):
            name = request.path_params.get("name")
            if name and not valid(name):
                return Response(status_code=404)
            target = (
                request.url_for("run_file", name=name) if name else request.url_for("recording")
            )
            query = urlencode({"ds": "remote-file", "ds.url": str(target)})
            return RedirectResponse("/?" + query)
        if request.url.path == "/" and "ds" not in request.query_params:
            return FileResponse(HERE / "office.html", headers={"Cache-Control": "no-store"})
        if request.url.path == "/studio":
            query = urlencode(
                {"ds": "foxglove-websocket", "ds.url": f"ws://{request.headers['host']}/ws"}
            )
            return RedirectResponse("/?" + query)
        return HTMLResponse(html, headers={"Cache-Control": "no-store"})

    async def layout(request):
        return FileResponse(LAYOUT, filename="Groenie-v01-Office.json")

    async def office(request):
        return Response(room_glb(), media_type="model/gltf-binary")

    async def local_map(request):
        trial = lab.trial
        return JSONResponse(
            trial.explorer.grid.packet() if trial.mode == "rover" else {},
            headers={"Cache-Control": "no-store"},
        )

    async def current(request):
        return JSONResponse(
            {**lab.trial.state(), "recording": bool(lab.writer)},
            headers={"Cache-Control": "no-store"},
        )

    async def control(request):
        origin = request.headers.get("origin")
        if origin and origin != "http://" + request.headers["host"]:
            return Response(status_code=403)
        if request.headers.get("content-type") != "application/json":
            return Response(status_code=415)
        try:
            body = await request.json()
            if not isinstance(body, dict):
                return JSONResponse({"error": "Expected a scenario"}, status_code=400)
            mode, action, delay = body.get("mode"), body.get("action"), body.get("delay")
            if mode not in SCENARIOS or type(delay) is not int or delay not in (16, 20, 24):
                raise ValueError("Invalid scenario or delay")
            if (
                action in ("show", "hide")
                and mode == lab.trial.mode
                and lab.trial.explorer
                and lab.trial.explorer.discovery
            ):
                color = body.get("color", lab.trial.sample_color)
                if not isinstance(color, str) or not re.fullmatch(r"[a-fA-F0-9]{6}", color):
                    raise ValueError("Expected an RGB colour")
                present(lab.trial.sim, action == "show", color)
                lab.trial.presented = action == "show"
                if lab.trial.presented:
                    lab.trial.sample_color = color
            elif action == "home" and mode == lab.trial.mode == "rover":
                lab.trial.explorer.go_home()
            elif action == "stop" and lab.writer:
                lab.finish("Stopped")
            elif action in ("live", "record"):
                lab.begin(mode, delay=delay, live=action == "live")
            else:
                raise ValueError("Action unavailable")
            return await current(request)
        except (ValueError, RuntimeError) as error:
            return JSONResponse({"error": str(error)}, status_code=400)

    def valid(name):
        return re.fullmatch(r"[0-9]{8}T[0-9]{12}Z", name)

    async def report(request):
        path = lab.directory.parent / "benchmark.json"
        balance = {}
        for validation in (
            path.with_name("validation.json"),
            path.with_name("v06.json"),
            path.with_name("v07.json"),
        ):
            if not validation.is_file():
                continue
            for record in json.loads(validation.read_text()):
                versions = balance.setdefault(record["test"], {})
                score = versions.setdefault(record["version"], [0, 0])
                score[0] += int(record["passed"])
                score[1] += 1
        return JSONResponse(
            {
                "gait": json.loads(path.read_text()) if path.exists() else [],
                "balance": balance,
                "runs": lab.history(),
            }
        )

    async def recording(request):
        name = request.path_params.get("name")
        if not name:
            name = next((r["id"] for r in lab.history() if r["mode"] == "office"), None)
        if not name or not valid(name):
            return Response(status_code=404)
        path = lab.directory / (name + ".mcap")
        if not path.is_file():
            return Response(status_code=404)
        return FileResponse(path, filename="Groenie-v01-" + name + ".mcap")

    app = Starlette(
        routes=[
            Route("/", index),
            Route("/studio", index),
            Route("/replay", index),
            Route("/replay/{name}", index),
            Route("/run", control, methods=["POST"]),
            Route("/report.json", report),
            Route("/runs/{name}.mcap", recording, name="run_file"),
            Route("/layout.json", layout),
            Route("/office.glb", office),
            Route("/state", current),
            Route("/map", local_map),
            Route("/office.mcap", recording),
            WebSocketRoute("/ws", hub.websocket),
            Mount("/", app=StaticFiles(directory=web)),
        ]
    )
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=hosts)
    return app


async def episodes(lab):
    """Run at wall-clock speed, retiming if the operator starts another scenario."""
    while True:
        trial = lab.trial
        start = time.monotonic()
        while trial is lab.trial and not trial.result:
            lab.advance()
            await asyncio.sleep(max(0, start + trial.tick / 100 - time.monotonic()))
        if trial is lab.trial:
            print(json.dumps(trial.state()), flush=True)
            await asyncio.sleep(1)
            if trial is lab.trial:
                lab.begin(trial.mode, delay=trial.delay, live=True)


async def serve(lab, args):
    addresses, hosts = await interfaces(args.tailnet)
    hub = Hub()
    app = application(lab, hub, hosts)
    lab.stream.sink = hub.publish
    server = uvicorn.Server(
        uvicorn.Config(app, access_log=False, ws_max_size=65536, timeout_graceful_shutdown=2)
    )
    with ExitStack() as stack:
        sockets = [stack.enter_context(socket.create_server((a, args.port))) for a in addresses]
        lab.begin(
            "office" if args.scenario == "all" else args.scenario, delay=args.delay, live=True
        )
        for host in addresses:
            print(f"Groenie · Office · http://{host}:{args.port}/", flush=True)
        async with asyncio.TaskGroup() as group:
            timer = group.create_task(episodes(lab))
            try:
                await server.serve(sockets=sockets)
            finally:
                timer.cancel()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tailnet", action="store_true")
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--scenario", choices=(*SCENARIOS, "all"), default="office")
    parser.add_argument("--port", default=8768, type=int)
    parser.add_argument("--delay", default=20, choices=(16, 20, 24), type=int)
    args = parser.parse_args()
    lab = Lab(OUTPUT / "runs", networks={})
    try:
        if args.record:
            for mode in SCENARIOS if args.scenario == "all" else [args.scenario]:
                if (
                    mode in ("neural", "rover")
                    and args.scenario == "all"
                    and not all((CACHE / f"{name}.npz").exists() for name in ("velocity", "avoid"))
                ):
                    print("Skipping Autonomy. Run make isaac-setup to include it.", file=sys.stderr)
                    continue
                lab.begin(mode, delay=args.delay)
                while lab.writer:
                    lab.advance()
                print(json.dumps(lab.trial.state()), lab.run_id, flush=True)
            (OUTPUT / "office.glb").write_bytes(room_glb())
        else:
            asyncio.run(serve(lab, args))
    finally:
        lab.close()


if __name__ == "__main__":
    main()
