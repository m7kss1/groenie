"""Generate the static Pages bundle from C09. No network or running studio needed."""

import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/pages"


def build():
    if OUT.exists():
        shutil.rmtree(OUT)
    shutil.copytree(ROOT / "site", OUT)
    shutil.copyfile(ROOT / "groenie/viewer.js", OUT / "viewer.js")
    shutil.copyfile(ROOT / "model/C09/Head-NL.pdf", OUT / "assembly.pdf")
    shutil.copyfile(ROOT / "docs/GroenieC09.png", OUT / "groenie.png")
    subprocess.run([sys.executable, str(ROOT / "model/C09/head_kit.py")], check=True)
    shutil.copyfile(ROOT / "build/Groenie-C09-Head-NL.zip", OUT / "Groenie-C09-head.zip")
    # Use the same geometry and link poses as the live studio. Nothing in
    # the static page needs access to a user's simulator, model server or MCP.
    from groenie.firmware import Command
    from groenie.sim import Simulation
    from groenie.stream import mesh_packet, pose_event

    sim = Simulation()
    (OUT / "mesh.bin.gz").write_bytes(mesh_packet(sim.model))
    sim.autonomous = False
    sim.advance(150)
    frames = []
    for expression, yaw, pitch, count in [
        ("idle", 0, 0, 20),
        ("curious", -13, 5, 65),
        ("idle", 12, 1, 53),
        ("working", 8, 2, 71),
        ("success", 0, 3, 42),
        ("idle", 0, 0, 40),
    ]:
        sim.autonomous = (expression, yaw) != ("idle", 0)
        sim.set_command(Command(expression, yaw, pitch))
        for _ in range(count):
            sim.advance(4)
            if sim.data.qpos[2] < 0.105:
                raise RuntimeError("C09 lost its stance during the recording")
            frames.append(json.loads(pose_event(sim)[5:]))
    (OUT / "motion.json").write_text(json.dumps(frames, separators=(",", ":"), allow_nan=False))
    print(f"Recorded {len(frames)} poses at 25 Hz into {OUT}")


if __name__ == "__main__":
    build()
