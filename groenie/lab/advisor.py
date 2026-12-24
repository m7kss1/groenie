"""Optional local Jetson-compatible perception and planning, outside the servo loop."""

import base64
import os
import re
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


def chat(url, model, content, options=None, *, tokens=8):
    payload = {
        "model": model,
        "messages": [{"role": "user", "content": content}],
        "max_tokens": tokens,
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
    if options is not None and answer not in options:
        raise ValueError("Unknown decision")
    return answer


def describe(jpeg, question, options=None):
    image = base64.b64encode(jpeg).decode("ascii")
    return chat(
        os.getenv("GROENIE_VLM_URL", "http://127.0.0.1:18200/v1"),
        os.getenv("GROENIE_VLM_MODEL", "cosmos3-edge"),
        [
            {
                "type": "text",
                "text": question,
            },
            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + image}},
        ],
        options,
    )


def plan(task, options=None, *, tokens=8):
    return chat(
        os.getenv("GROENIE_PLANNER_URL", "http://127.0.0.1:18080/v1"),
        os.getenv("GROENIE_PLANNER_MODEL", "nemotron-e2b"),
        task,
        options,
        tokens=tokens,
    )


def decide(sample):
    scene = describe(
        sample.jpeg,
        "Is an orange ball visible? Reply ball if yes. Otherwise reply furniture "
        "if furniture is ahead, or clear if there is open floor. One word only.",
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
    action = plan(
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


@dataclass(frozen=True)
class Sighting:
    key: int
    name: str
    missing_s: float
    studied_s: float


@dataclass(frozen=True)
class Goal:
    action: str
    target: int
    reason: str


def caption(crops):
    captions = {}
    for key, jpeg in crops.items():
        name = describe(
            jpeg,
            "What single object is in the center of the image? Answer with just its "
            "color and name in two or three words.",
        )
        if re.fullmatch(r"[a-z]+(?:[ -][a-z]+){0,4}", name) and len(name) <= 40:
            captions[key] = name
    return captions


def discover(items, clearance, previous, context=""):
    """Offer the planner goals grounded in the latest visual memory."""
    memory = []
    skills = {"roam": "Explore further"}
    for item in items:
        key, name = item.key, item.name
        if item.missing_s:
            visibility = f"last seen {item.missing_s:.1f}s ago"
            skills[f"seek_{key}"] = f"Turn to find object {key} again"
        else:
            visibility = "visible"
            skills[f"watch_{key}"] = f"Look at object {key} from here"
            if clearance > 0.43:
                skills[f"approach_{key}"] = f"Walk closer to object {key}"
        familiarity = "new" if item.studied_s < 0.5 else f"studied for {item.studied_s:.1f}s"
        memory.append(f"[ID {key}] {name}, {visibility}, {familiarity}.")
    menu = "\n".join(f"{key} = {value}" for key, value in skills.items())
    answer = plan(
        "Groenie is a curious exploring robot. Pick the most interesting next activity. "
        "Prefer learning about unfamiliar objects, then move on when they are familiar. "
        "Do not repeat a failed search.\n"
        f"{context}\n"
        f"What you remember: {' '.join(memory)}\nPrevious action: {previous}. "
        f"Free space ahead: {clearance:.2f} m.\nAvailable actions:\n{menu}\n"
        "Reply with an exact action name, then | then up to six words explaining your choice. "
        "Example format: roam | I want to see new things",
        tokens=24,
    )
    choice, _, reason = answer.partition("|")
    choice = choice.strip()
    if choice not in skills:
        raise ValueError("Unknown discovery action")
    action, _, target = choice.partition("_")
    return Goal(action, int(target or 0), " ".join(reason.split())[:84])
