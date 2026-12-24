"""The live Foxglove server and MCAP file share the same channels and clock."""

import base64
import json
import time
from collections import deque
from functools import lru_cache
from hashlib import sha256

import foxglove as fg
import numpy as np
from foxglove.channels import (
    CompressedImageChannel,
    FrameTransformsChannel,
    RawImageChannel,
    SceneUpdateChannel,
)
from foxglove.messages import (
    CompressedImage,
    FrameTransform,
    FrameTransforms,
    Quaternion,
    RawImage,
    Timestamp,
    Vector3,
)
from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory

from .. import ROOT
from .neural import DIGESTS
from .perception import DIGEST as MASK_DIGEST
from .policy import REVISION, WEIGHTS

EYE = "/groenie/eye"
VIEW = "/groenie/view"
STATE = "/groenie/state"


@lru_cache(maxsize=2)
def rover_hashes(terrain=False):
    from .locomotion import CHECKPOINT, TERRAIN

    return {
        **DIGESTS,
        "masks": MASK_DIGEST,
        "roll": sha256((ROOT / "model/v16/roll.json").read_bytes()).hexdigest(),
        "rise": sha256((ROOT / "model/v07/rise.json").read_bytes()).hexdigest(),
        "policy": sha256((TERRAIN if terrain else CHECKPOINT).read_bytes()).hexdigest(),
    }


def schema(value):
    if isinstance(value, dict):
        return {"type": "object", "properties": {k: schema(v) for k, v in value.items()}}
    if isinstance(value, (list, tuple)):
        return {"type": "array", "items": schema(value[0]) if value else {}}
    if isinstance(value, bool):
        return {"type": "boolean"}
    return {"type": "string" if isinstance(value, str) else "number"}


def transforms(sim, stamp, office=False, *, mobile=False):
    links = []
    for i in range(1, sim.model.nbody):
        x, y, z = sim.data.xpos[i]
        w, a, b, c = sim.data.xquat[i]
        links.append(
            FrameTransform(
                timestamp=stamp,
                parent_frame_id="world",
                child_frame_id=sim.model.body(i).name,
                translation=Vector3(x=x, y=y, z=z),
                rotation=Quaternion(w=w, x=a, y=b, z=c),
            )
        )
    if office:
        # Frame the presentation area until the robot walks away, then
        # smoothly follow the trunk. This affects the spectator camera only.
        center = sim.data.body("trunk").xpos
        wide = float(sim.model.nmocap > 0)
        if mobile:
            wide *= np.clip((0.83 - np.linalg.norm(center[:2])) / 0.36, 0.0, 1.0)
        x, y, z = center + wide * (np.array([0.34, -0.36, 0.367]) - center)
        angle = 0.41 * wide
        links.append(
            FrameTransform(
                timestamp=stamp,
                parent_frame_id="world",
                child_frame_id="inspection",
                translation=Vector3(x=x, y=y, z=z),
                rotation=Quaternion(w=np.cos(angle), z=np.sin(angle)),
            )
        )
    return FrameTransforms(transforms=links)


class Stream:
    def __init__(self):
        self.context = fg.Context()
        self.sink = None
        self.scene = self.path = None
        self.channels = {}
        self.eye = CompressedImageChannel(EYE, context=self.context)
        self.depth = RawImageChannel("/groenie/depth", context=self.context)
        self.tf = FrameTransformsChannel("/groenie/tf", context=self.context)
        self.epoch = self.last = 0

    def serve(self, host, port):
        return fg.start_server(
            host=host, port=port, name="Groenie v01", capabilities=[], context=self.context
        )

    def start(self):
        self.epoch = max(self.last + 10_000_000, time.time_ns())
        self.jpeg = b""
        self.ranges = []
        self.points = deque(maxlen=301)  # Keep a rolling minute in continuous live mode.
        self.sample_color = None
        self.boxes = []

    def clock(self, trial):
        self.last = self.epoch + trial.tick * 10_000_000
        return self.last

    def send(self, name, obj, t):
        if name not in self.channels:
            self.channels[name] = fg.Channel(
                "/groenie/" + name,
                context=self.context,
                schema={"title": "groenie." + name, **schema(obj)},
            )
        self.channels[name].log(obj, log_time=t)
        if self.sink:
            self.sink(name, obj, t)

    def message(self, name, obj, t):
        getattr(self, name).log(obj, log_time=t)
        if self.sink:
            self.sink(name, obj, t)

    def policy(self, trial):
        walker = trial.walker
        self.send(
            "policy",
            {
                "network": trial.mode,
                "observation": walker.obs.tolist(),
                "action_rad": dict(zip(walker.names, walker.action.tolist(), strict=True)),
            },
            self.clock(trial),
        )

    def publish(self, trial, run_id):
        """Emit state at 50 Hz, link transforms at 25 Hz and optical data at 5 Hz."""
        sim = trial.sim
        tick = trial.tick
        t = self.clock(trial)
        state = trial.state()
        self.send("state", state, t)
        if trial.mode == "rover" and tick % 10 == 0:
            walk = trial.explorer.motor
            mem = trial.explorer.discovery
            visible = [o for o in mem.objects.values() if o.hits >= 3 and o.last == mem.latest]
            if tick % 20 == 0:
                self.boxes = [o.box for o in visible]
            self.send(
                "objects",
                {
                    "tracks": [
                        {
                            "id": o.key,
                            "label": o.label,
                            "name": o.name,
                            "box_px": list(o.box),
                            "depth_m": o.depth if o.depth is not None else -1.0,
                            "bearing_rad": o.bearing,
                        }
                        for o in visible
                    ]
                },
                t,
            )
            self.send(
                "ppo",
                {"skill": walk.skill, "action": walk.actions.tolist(), "goal": walk.goal.tolist()},
                t,
            )
        if trial.mode == "rover" and tick % 50 == 0:
            self.send("map", trial.explorer.grid.packet(), t)
        if trial.mode in ("neural", "rover") and trial.explorer.motor.count:
            walk = trial.explorer.motor
            self.send(
                "neural",
                {
                    "update": walk.count,
                    "observation": walk.observation.tolist(),
                    "memory": walk.memory.tolist(),
                    "balance": float(walk.balance),
                    "leg_target_rad": sim.controller.target[:10].tolist(),
                    "navigation_action": trial.explorer.navigator.action.tolist(),
                    "navigation_twist": trial.explorer.navigator.command.tolist(),
                },
                t,
            )
        d = sim.data
        self.send(
            "imu",
            {k: d.sensor(k).data.tolist() for k in ("gyro", "accel", "head_gyro", "head_accel")},
            t,
        )
        motor = sim.motors
        self.send(
            "joints",
            {
                name: {
                    "angle_rad": float(d.qpos[sim.qaddr[i]]),
                    "target_rad": float(sim.controller.target[i]),
                    "delayed_rad": float(motor.target[i]),
                    "torque_Nm": float(motor.torque[i]),
                    "input_A": float(motor.current[i] * motor.duty[i]),
                }
                for i, name in enumerate(sim.controller.names)
            },
            t,
        )
        if tick % 4 and not trial.result:
            return None
        stamp = Timestamp(*divmod(t, 1_000_000_000))
        office = trial.patrol is not None or trial.tracker is not None or trial.explorer is not None
        self.message("tf", transforms(sim, stamp, office, mobile=trial.explorer is not None), t)
        if office and tick % 20 == 0:
            from .scene import scene, trail

            if self.scene is None:
                self.scene = SceneUpdateChannel("/groenie/scene", context=self.context)
                self.path = SceneUpdateChannel("/groenie/path", context=self.context)
            if tick == 0 or self.sample_color != trial.sample_color:
                self.sample_color = trial.sample_color
                self.message(
                    "scene", scene(stamp, trial.visual_mode, self.sample_color, trial.seed), t
                )
            self.send("focus", trial.focus(), t)
            self.points.append(d.qpos[:2].copy())
            self.message("path", trail(self.points, stamp), t)
        if tick % 20 == 0:
            self.jpeg = trial.eye.capture("head_camera", "JPEG")
            self.message(
                "eye",
                CompressedImage(timestamp=stamp, frame_id="head", format="jpeg", data=self.jpeg),
                t,
            )
            if trial.ball:
                detector = trial.ball
                yaw, pitch = detector.bearing or (0, 0)
                self.send(
                    "tracking",
                    {
                        "visible": detector.bearing is not None,
                        "yaw_deg": yaw,
                        "pitch_deg": pitch,
                        "observed_s": detector.observed_at,
                    },
                    t,
                )
            depth = sim.tof()
            self.ranges = depth.ravel().round(4).tolist()
            self.send("tof", {"meters": self.ranges}, t)
            # False colour preview. The exact ray ranges are in /groenie/tof.
            image = np.zeros((8, 8, 3), dtype=np.uint8)
            image[depth > 0] = [66, 122, 102]
            image[(depth > 0) & (depth < 0.7)] = [191, 232, 46]
            image[(depth > 0) & (depth < 0.3)] = [255, 115, 64]
            self.message(
                "depth",
                RawImage(
                    timestamp=stamp,
                    frame_id="head",
                    width=8,
                    height=8,
                    encoding="rgb8",
                    step=24,
                    data=image.tobytes(),
                ),
                t,
            )
            self.send(
                "experiment",
                {
                    "id": run_id,
                    "body": state["model"],
                    "controller": trial.mode,
                    "scenario": trial.scenario,
                    "floor_seed": state.get("floor_seed", -1),
                    "gait_profile": state.get("gait_profile", ""),
                    "sha256": DIGESTS["walk"]
                    if trial.mode in ("neural", "rover")
                    else WEIGHTS.get(trial.mode, ""),
                    **(
                        {
                            "weights_sha256": rover_hashes(trial.explorer.motor.terrain)
                            if trial.mode == "rover"
                            else DIGESTS
                        }
                        if trial.mode in ("neural", "rover")
                        else {}
                    ),
                    "revision": REVISION if trial.walker else "",
                    "physics_s": sim.model.opt.timestep,
                    "delay_ms": trial.delay,
                    "source_V": motor.config.voltage,
                    "requested_m_s": trial.speed,
                },
                t,
            )
        view = {
            "id": run_id,
            "state": state,
            "t": state["time_s"],
            "ranges": self.ranges,
            "led": sim.controller.ring.tolist(),
            "links": np.column_stack((d.xpos, d.xquat)).round(6).ravel().tolist(),
        }
        self.send("view", view, t)
        return view


def replay(path):
    """Read the recorded view and camera from MCAP. No second simulation or sidecar trace."""
    frames, images = [], {}
    factory = DecoderFactory()
    with path.open("rb") as f:
        reader = make_reader(f)
        for desc, channel, msg in reader.iter_messages(topics=[EYE, VIEW]):
            if channel.topic == VIEW:
                frames.append((msg.log_time, json.loads(msg.data)))
            else:
                decode = factory.decoder_for(channel.message_encoding, desc)
                jpeg = decode(msg.data).data
                images[msg.log_time] = base64.b64encode(jpeg).decode()
    for t, frame in frames:
        if t in images:
            frame["eye"] = images[t]
    return [frame for _, frame in frames]
