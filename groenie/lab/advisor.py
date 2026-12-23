"""Optional local Jetson-compatible perception and planning, outside the servo loop."""

import base64
import os
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import httpx

# One inference in flight per server, even if a user rapidly switches scenarios.
_POOL = ThreadPoolExecutor(max_workers=1, thread_name_prefix="groenie-planner")
SCENES = ("ball", "furniture", "clear")


@dataclass(frozen=True)
class Snapshot:
    tick: int
    visible: bool
    near: bool
    left_visits: int
    right_visits: int
    jpeg: bytes


def chat(url, model, content, options):
    payload = {
        "model": model,
        "messages": [{"role": "user", "content": content}],
        "max_tokens": 8,
        "temperature": 0,
        "chat_template_kwargs": {"enable_thinking": False},
    }
    with httpx.Client(timeout=12, trust_env=False) as client:
        response = client.post(url.rstrip("/") + "/chat/completions", json=payload)
        response.raise_for_status()
        value = response.json()["choices"][0]["message"]["content"]
    if not isinstance(value, str):
        raise TypeError("Invalid answer")
    answer = value.strip().lower().strip(".")
    if answer not in options:
        raise ValueError("Unknown decision")
    return answer


def decide(sample):
    image = base64.b64encode(sample.jpeg).decode("ascii")
    scene = chat(
        os.getenv("GROENIE_VLM_URL", "http://127.0.0.1:18200/v1"),
        os.getenv("GROENIE_VLM_MODEL", "cosmos3-edge"),
        [
            {
                "type": "text",
                "text": "Is an orange ball visible? Reply ball if yes. Otherwise reply furniture if furniture is ahead, or clear if there is open floor. One word only.",
            },
            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + image}},
        ],
        SCENES,
    )
    if sample.visible and scene == "ball":
        options = ("approach", "watch")
        task = (
            "An orange ball is in view. Approach a distant ball, watch a close ball. "
            f"The ball is {'close' if sample.near else 'distant'}."
        )
    else:
        options = ("left", "right", "explore")
        task = (
            f"Camera shows {scene}. Path is {'blocked' if sample.near else 'open'}. "
            "Explore ahead if open. Otherwise choose the less visited direction. "
            f"Left visits {sample.left_visits}. Right visits {sample.right_visits}."
        )
    action = chat(
        os.getenv("GROENIE_PLANNER_URL", "http://127.0.0.1:18080/v1"),
        os.getenv("GROENIE_PLANNER_MODEL", "nemotron-e2b"),
        task + " Reply with only one word from " + ", ".join(options) + ".",
        options,
    )
    return scene, action


class Advisor:
    def __init__(self):
        self.pending = None
        self.last = -1000
        self.stamp = -1000
        self.scene = self.action = ""
        self.status = "Waiting"
        self.count = 0

    def close(self):
        if self.pending is not None:
            self.pending.cancel()

    def update(self, tick, visible, near, visits, frame):
        if self.pending is not None and self.pending.done():
            try:
                scene, action = self.pending.result()
                if tick - self.last < 500:
                    self.scene, self.action = scene, action
                    self.stamp = self.last
                    self.count += 1
                    self.status = "Cosmos + Nemotron"
                else:
                    self.status = "Expired"
            except (httpx.HTTPError, ValueError, TypeError, KeyError, IndexError):
                self.status = "Local fallback"
            self.pending = None
        if tick - self.stamp >= 500:
            self.scene = self.action = ""
        if self.pending is None and tick - self.last >= 300:
            self.pending = _POOL.submit(decide, Snapshot(tick, visible, near, *visits, frame()))
            self.last = tick
