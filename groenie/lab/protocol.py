"""Read-only Foxglove WebSocket v1 for the open-source browser client."""

import asyncio
import base64
import contextlib
import json
import struct
import uuid

from starlette.websockets import WebSocketDisconnect

from .telemetry import schema

PROTOCOL = "foxglove.websocket.v1"


def describe(name, value, number):
    channel = {"id": number, "topic": "/groenie/" + name}
    if isinstance(value, dict):
        return {
            **channel,
            "encoding": "json",
            "schemaName": "groenie." + name,
            "schemaEncoding": "jsonschema",
            "schema": json.dumps(schema(value)),
        }
    desc = value.get_schema()
    return {
        **channel,
        "encoding": "protobuf",
        "schemaName": desc.name,
        "schemaEncoding": desc.encoding,
        "schema": base64.b64encode(desc.data).decode(),
    }


class Hub:
    """One cached value per topic. Slow readers skip frames without delaying physics."""

    def __init__(self):
        self.channels = {}
        self.latest = {}
        self.readers = set()
        self.session = str(uuid.uuid4())

    def publish(self, name, value, t):
        if name not in self.channels:
            self.channels[name] = describe(name, value, len(self.channels) + 1)
        data = (
            json.dumps(value, separators=(",", ":")).encode()
            if isinstance(value, dict)
            else value.encode()
        )
        self.latest[self.channels[name]["id"]] = (t, data)
        for event in self.readers:
            event.set()

    async def websocket(self, ws):
        origin = ws.headers.get("origin")
        if (origin and origin != "http://" + ws.headers["host"]) or PROTOCOL not in ws.scope[
            "subprotocols"
        ]:
            await ws.close()
            return
        await ws.accept(subprotocol=PROTOCOL)
        await ws.send_json(
            {
                "op": "serverInfo",
                "name": "Groenie v01 · Office",
                "capabilities": [],
                "sessionId": self.session,
            }
        )
        await ws.send_json({"op": "advertise", "channels": list(self.channels.values())})
        wake = asyncio.Event()
        self.readers.add(wake)
        subscribed = {}
        sent = {}

        async def receive():
            try:
                async for raw in ws.iter_text():
                    body = json.loads(raw)
                    if body["op"] == "subscribe":
                        for sub in body["subscriptions"]:
                            cid, sid = sub["channelId"], sub["id"]
                            if type(sid) is int and 0 <= sid <= 0xFFFFFFFF and cid in self.latest:
                                subscribed[sid] = cid
                                sent.pop(sid, None)
                                if len(subscribed) > 64:
                                    return
                    elif body["op"] == "unsubscribe":
                        for sid in body["subscriptionIds"]:
                            subscribed.pop(sid, None)
                            sent.pop(sid, None)
                    wake.set()
            finally:
                wake.set()

        reader = asyncio.create_task(receive())
        try:
            while not reader.done():
                await wake.wait()
                wake.clear()
                for sid, cid in list(subscribed.items()):
                    t, payload = self.latest[cid]
                    if t != sent.get(sid):
                        await ws.send_bytes(struct.pack("<BIQ", 1, sid, t) + payload)
                        sent[sid] = t
        except WebSocketDisconnect:
            pass
        finally:
            self.readers.discard(wake)
            reader.cancel()
            with contextlib.suppress(asyncio.CancelledError, KeyError, ValueError, TypeError):
                await reader
