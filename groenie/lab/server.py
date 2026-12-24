"""Tailnet-optional browser view of one shared, simulation-only Foxglove source."""

import asyncio
import base64
import json
import subprocess
from pathlib import Path

from starlette.responses import StreamingResponse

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
