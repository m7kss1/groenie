"""Open-plan test floor. One metre-scale description for MuJoCo, RGB, ToF and glTF."""

from dataclasses import dataclass, replace
from functools import lru_cache
from math import cos, sin, tau

import mujoco as mj
import numpy as np

from ..c10 import XML
from ..servos import Drive
from ..sim import Simulation

INK = "203338"
TEAL = "286965"
MINT = "7fb6a4"
LIME = "d1f657"
OAK = "e6b683"
PAPER = "f5f0df"
SKY = "b9def0"
CORAL = "e96745"
FLOOR = "c1c6b8"


def rgb(color):
    return np.frombuffer(bytes.fromhex(color), dtype=np.uint8) / 255


@dataclass(frozen=True)
class Part:
    shape: str
    pos: tuple
    size: tuple
    color: str
    yaw: float = 0
    solid: bool = True


def validate_seed(seed):
    if seed is not None and (type(seed) is not int or not 0 <= seed <= 999999):
        raise ValueError("Floor plan must be an integer from 0 to 999999")


def spawn(seed):
    validate_seed(seed)
    if seed is None:
        return (0.0, 0.0)
    # Reserve a cross aisle between bays. Starts face along either desk aisle.
    rng = np.random.default_rng([seed, 13])
    return (
        float(rng.choice([-1.3, 1.3]) + rng.uniform(-0.12, 0.12)),
        float(rng.uniform(0.36, 1.2)),
    )


@lru_cache(maxsize=12)
def office(seed=None):
    validate_seed(seed)
    parts = []

    def box(x, y, z, w, d, h, color, yaw=0, solid=True):
        parts.append(Part("box", (x, y, z), (w / 2, d / 2, h / 2), color, yaw, solid))

    def cylinder(x, y, z, radius, h, color, solid=True):
        parts.append(Part("cylinder", (x, y, z), (radius, h / 2, 0), color, 0, solid))

    def plant(x, y, pot, scale=1):
        r = 0.18 * scale
        cylinder(x, y, r, r, 2 * r, pot)
        cylinder(x, y, r * 2, r * 1.06, 0.05, pot)
        cylinder(x, y, r * 2.14, r * 0.9, 0.01, INK)
        for i in range(13):
            a = i * 2.4
            d = r * (i + 1) / 11
            h = r * (3.4 - i / 7)
            box(
                x + cos(a) * d,
                y + sin(a) * d,
                r * 2 + h / 2,
                r * 0.42,
                r * 0.14,
                h,
                ("32796b", "64994f", "a6c34c")[i % 3],
                a,
                False,
            )

    def chair(x, y, side, color):
        cylinder(x, y, 0.25, 0.038, 0.38, INK)
        for i in range(5):
            a = i * tau / 5
            box(x + 0.13 * cos(a), y + 0.13 * sin(a), 0.085, 0.27, 0.034, 0.032, INK, a)
            cylinder(x + 0.24 * cos(a), y + 0.24 * sin(a), 0.036, 0.032, 0.072, INK)
        box(x, y, 0.447, 0.47, 0.45, 0.087, color)
        box(x, y + side * 0.213, 0.672, 0.45, 0.066, 0.42, color)
        for sign in (-1, 1):
            box(x + sign * 0.23, y, 0.546, 0.025, 0.04, 0.18, INK)
            box(x + sign * 0.23, y, 0.64, 0.049, 0.24, 0.026, INK)

    def desk(x, y, side, accent):
        box(x, y, 0.731, 1.39, 0.70, 0.042, OAK)
        for i in [-1, 1]:
            for j in [-1, 1]:
                box(x + 0.63 * i, y + 0.285 * j, 0.355, 0.045, 0.045, 0.71, INK)
        box(x + 0.438, y, 0.31, 0.315, 0.50, 0.60, PAPER)
        for h in (0.18, 0.38, 0.56):
            box(x + 0.438, y + side * 0.254, h, 0.16, 0.014, 0.012, INK)
        box(x, y - side * 0.15, 0.882, 0.05, 0.06, 0.26, INK)
        box(x, y - side * 0.15, 0.76, 0.25, 0.16, 0.016, INK)
        box(x, y - side * 0.15, 1.078, 0.618, 0.042, 0.37, INK)
        for n, length in enumerate((0.17, 0.29, 0.20, 0.34, 0.1, 0.235)):
            box(
                x - 0.236 + length / 2,
                y - side * 0.128,
                1.18 - n * 0.035,
                length,
                0.004,
                0.011,
                (MINT, LIME, CORAL, SKY)[n % 4],
                solid=False,
            )
        box(x, y + side * 0.17, 0.764, 0.386, 0.137, 0.024, INK)
        box(x - 0.28, y + side * 0.16, 0.769, 0.055, 0.09, 0.034, PAPER)
        cylinder(x + 0.43, y + side * 0.12, 0.805, 0.045, 0.106, accent)
        cylinder(x + 0.43, y + side * 0.12, 0.858, 0.037, 0.002, INK, False)
        box(x - 0.48, y - side * 0.06, 0.769, 0.18, 0.26, 0.034, accent, 0.18)
        chair(x - 0.06, y + side * 0.73, side, accent)

    # 8 x 6 m cutaway. Low perimeter curbs keep the open sides visible from outside.
    box(0, -3.04, 1.3, 8.16, 0.08, 2.6, TEAL)
    box(-4.04, 0, 1.3, 0.08, 6, 2.6, PAPER)
    for x in (-3.22, -1.61, 0, 1.61, 3.22):
        box(x, -2.99, 1.56, 1.49, 0.018, 1.74, SKY)
        box(x, -2.95, 0.685, 1.55, 0.14, 0.05, PAPER)
        box(x, -2.97, 1.56, 0.026, 0.032, 1.74, TEAL)
        box(x, -2.97, 1.9, 1.47, 0.032, 0.03, TEAL)
    box(4.04, 0, 0.22, 0.08, 6, 0.44, TEAL)
    box(0, 3.04, 0.22, 8.16, 0.08, 0.44, TEAL)
    if seed is not None:
        # Keep whole workstations together. Each module fits a 2.2 m square.
        rng = np.random.default_rng(seed)
        modules = [
            "work",
            "work",
            "meeting",
            "sofa",
            "garden",
            rng.choice(["work", "sofa", "garden"]),
        ]
        rng.shuffle(modules)
        for i, kind in enumerate(modules):
            first = len(parts)
            if kind == "work":
                desk(0, 0.35, -1, TEAL)
            elif kind == "meeting":
                cylinder(0, 0, 0.36, 0.15, 0.72, TEAL)
                cylinder(0, 0, 0.73, 0.60, 0.04, OAK)
                for side in (-1, 1):
                    chair(0, side * 0.80, side, CORAL)
            elif kind == "sofa":
                box(0, 0.54, 0.21, 1.89, 0.71, 0.42, TEAL)
                box(0, 0.82, 0.59, 1.89, 0.14, 0.40, MINT)
                for x in (-0.58, 0, 0.58):
                    box(x, 0.49, 0.45, 0.56, 0.52, 0.11, MINT)
                cylinder(0.15, -0.43, 0.2, 0.13, 0.4, INK)
                cylinder(0.15, -0.43, 0.42, 0.43, 0.04, OAK)
            else:
                plant(-0.65, 0.55, TEAL)
                plant(0.57, -0.46, PAPER)
                if rng.random() < 0.6:
                    box(0, 0, 0.19, 1.35, 0.17, 0.38, MINT)
            dx = (i % 3 - 1) * 2.6 + rng.uniform(-0.08, 0.08)
            dy = (-1 if i < 3 else 1) * 1.58 + rng.uniform(-0.1, 0.1)
            yaw = int(rng.integers(4)) * tau / 4
            for j in range(first, len(parts)):
                part = parts[j]
                x, y, z = part.pos
                pos = (dx + cos(yaw) * x - sin(yaw) * y, dy + sin(yaw) * x + cos(yaw) * y, z)
                parts[j] = replace(part, pos=pos, yaw=part.yaw + yaw)
        return tuple(parts)

    for side in (-1, 1):
        for x in (-2.82, -1.42, 1.42, 2.82):
            desk(x, 1.22 + side * 0.36, side, (TEAL if x * side < 0 else MINT))
        box(side * 2.12, 1.22, 0.96, 2.81, 0.018, 0.4, TEAL)
    # Slatted planter at the junction, facing the start of the test route.
    box(0, -1.17, 0.215, 1.26, 0.42, 0.43, TEAL)
    for i in range(17):
        box((i - 8) * 0.072, -0.951, 0.215, 0.038, 0.018, 0.41, OAK)
    for i in range(11):
        cylinder(
            (i - 5) * 0.11, -1.17, 0.51, 0.063, 0.18 + 0.11 * (i % 3), (MINT, TEAL, "8fa950")[i % 3]
        )
    # Lounge with low seating and a round coffee table.
    box(-2.51, -2.38, 0.21, 2.08, 0.75, 0.42, TEAL)
    box(-2.51, -2.70, 0.57, 2.08, 0.16, 0.51, MINT)
    for x in (-3.46, -1.56):
        box(x, -2.38, 0.48, 0.18, 0.75, 0.34, MINT)
    for i in range(3):
        box(-3.08 + i * 0.57, -2.32, 0.437, 0.56, 0.52, 0.11, MINT)
    for x, color in [(-3.14, LIME), (-1.88, CORAL)]:
        box(x, -2.55, 0.626, 0.33, 0.15, 0.33, color, 0.12)
    cylinder(-2.49, -1.31, 0.2, 0.125, 0.4, INK)
    cylinder(-2.49, -1.31, 0.415, 0.44, 0.03, OAK)
    box(-2.55, -1.25, 0.45, 0.21, 0.27, 0.04, PAPER, 0.25)
    cylinder(-2.31, -1.44, 0.48, 0.043, 0.1, CORAL)
    # Small huddle table and a pinboard.
    cylinder(2.42, -1.72, 0.36, 0.15, 0.72, TEAL)
    cylinder(2.42, -1.72, 0.73, 0.68, 0.04, OAK)
    for side in (-1, 1):
        chair(2.42, -1.72 + side * 0.96, side, CORAL)
    box(2.42, -1.72, 0.76, 0.32, 0.23, 0.02, INK, 0.1)
    box(-3.945, -1.24, 1.48, 0.085, 1.85, 1.05, INK)
    box(-3.895, -1.24, 1.48, 0.025, 1.76, 0.965, PAPER)
    for i in range(9):
        box(
            -3.875,
            -1.85 + 0.225 * (i % 6),
            1.75 - (i // 6) * 0.18,
            0.016,
            0.147,
            0.14,
            (LIME, MINT, CORAL)[i % 3],
        )
    for x, y, pot in [
        (3.5, -2.48, PAPER),
        (-0.98, -2.42, CORAL),
        (3.48, -0.41, TEAL),
        (-3.55, -0.36, INK),
    ]:
        plant(x, y, pot, 1.22)
    # Inlaid stripes have no collision volume.
    for sign in (-1, 1):
        box(0.57 * sign, 1.5, 0.00025, 0.022, 2.99, 0.0005, TEAL, solid=False)
        box(2.1 * sign, -0.61, 0.00025, 2.99, 0.018, 0.0005, TEAL, solid=False)
    return tuple(parts)


def office_sim(*, visual=False, delay=20, mode="office", seed=None):
    from .vision import add_props

    spec = mj.MjSpec.from_file(str(XML.with_name("groenie-visual.xml") if visual else XML))
    for geom in list(spec.worldbody.geoms):
        if geom.group == 1:
            spec.delete(geom)
    spec.visual.map.zfar = 55
    spec.visual.map.znear = 0.015
    spec.visual.quality.offsamples = 2
    spec.visual.headlight.ambient = [0.62, 0.62, 0.62]
    spec.material("ground").rgba = [*rgb(FLOOR), 1]
    for light in list(spec.worldbody.lights):
        spec.delete(light)
    spec.worldbody.add_light(
        pos=[-1, -2, 5],
        dir=[0.3, 0.46, -1],
        type=mj.mjtLightType.mjLIGHT_DIRECTIONAL,
        diffuse=[0.37, 0.35, 0.32],
        castshadow=False,
    )
    for i, part in enumerate(office(seed)):
        spec.worldbody.add_geom(
            name=f"office_{i}",
            group=1,
            type=mj.mjtGeom.mjGEOM_BOX if part.shape == "box" else mj.mjtGeom.mjGEOM_CYLINDER,
            pos=part.pos,
            size=part.size,
            quat=[cos(part.yaw / 2), 0, 0, sin(part.yaw / 2)],
            rgba=[*rgb(part.color), 1],
            contype=int(part.solid),
            conaffinity=0,
        )
    add_props(spec, mode, seed)
    sim = Simulation(visual=False, physics=spec, drive=Drive(delay_ms=delay, plastic_only=True))
    if seed is not None or mode == "person":
        sim.model.qpos0[:2] = spawn(seed) if seed is not None else (0, 2.4)
        sim.reset()
    return sim
