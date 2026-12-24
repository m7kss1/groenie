"""Articulated walking stimulus for the camera and depth sensor."""

from math import cos, sin, tau

import mujoco as mj

from .vision import Stimulus


def pedestrian():
    parts = []

    def add(name, color, size, shape="cylinder"):
        parts.append(Stimulus(name, color, size, (0, 1.3, -2), shape))

    add("coat", "355666", (0.38, 0.38, 0.59))
    add("head_person", "bf8666", (0.245,) * 3, "sphere")
    add("hair", "372d2b", (0.25, 0.25, 0.10))
    for side in ("left", "right"):
        add(side + "_sleeve", "355666", (0.10, 0.10, 0.53))
        add(side + "_hand", "bf8666", (0.10,) * 3, "sphere")
        add(side + "_trousers", "39334a", (0.145, 0.145, 0.43))
        add(side + "_marker", "ef178c", (0.135, 0.135, 0.39))
        add(side + "_sneaker", "f9f4e3", (0.142, 0.25, 0.084), "box")
    return parts


def move(sim, t):
    # A slow demonstration with two alternating swing phases. Hide the whole
    # stimulus for three seconds so a stale detection cannot pass the test.
    d = sim.data
    elapsed = min(t, 12) + max(0, t - 15)
    x, y = 0.09 * sin(0.21 * elapsed), 1.26 - 0.055 * elapsed
    z = -2 if 12 <= t < 15 else 0
    phase = tau * elapsed / 3
    d.mocap_pos[:3] = [(x, y, z + h) for h in (1.149, 1.565, 1.644)]
    for i, sign in enumerate((-1, 1)):
        j = 3 + 5 * i
        wave = sign * cos(phase)
        lift = 0.045 * max(0, sign * sin(phase)) ** 2
        arm = -0.13 * wave
        hip = 0.11 * wave
        calf = hip + lift * 5
        knee = y + 0.43 * sin(hip)
        foot = knee + 0.39 * sin(calf)
        for k, angle in ((j, arm), (j + 2, hip), (j + 3, calf)):
            d.mocap_quat[k] = [cos(angle / 2), sin(angle / 2), 0, 0]
        u = x + 0.217 * sign
        v = x + 0.091 * sign
        d.mocap_pos[j : j + 5] = [
            (u, y + 0.26 * sin(arm), z + 1.106),
            (u, y + 0.54 * sin(arm), z + 0.83),
            (v, (y + knee) / 2, z + 0.675),
            (v, (knee + foot) / 2, z + 0.266 + lift / 2),
            (v, foot - 0.045, z + 0.042 + lift),
        ]
    mj.mj_fwdPosition(sim.model, d)
