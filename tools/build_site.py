"""Generate Pages with the v01 hardware kit and a recorded CPU walk."""

import gzip
import json
import shutil
from pathlib import Path

from groenie.model import OUT as BUILD
from groenie.sim import bench_sim
from groenie.stream import mesh_packet

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/pages"


def build():
    if OUT.exists():
        shutil.rmtree(OUT)
    shutil.copytree(ROOT / "site", OUT)
    shutil.copyfile(ROOT / "groenie/viewer.js", OUT / "viewer.js")
    for name in ("assembly.jpg", "free-roam.svg", "free-roam.csv", "office-trials.csv"):
        shutil.copyfile(ROOT / "docs" / name, OUT / name)
    for archive in ("Groenie-v01.zip", "Groenie-first-build.zip"):
        shutil.copyfile(ROOT / "build" / archive, OUT / archive)
    shutil.copyfile(BUILD / "Groenie-v01.glb", OUT / "Groenie-v01.glb")
    # Keep the model downloads and training dependencies out of the Pages job.
    # Run make site-motion to refresh the recorded poses with the Isaac actors.
    sim = bench_sim(visual=True)
    (OUT / "mesh.bin.gz").write_bytes(mesh_packet(sim.model))
    clip = OUT / "motion.json.gz"
    data = gzip.decompress(clip.read_bytes())
    frames = json.loads(data)
    if not frames or any(len(f["links"]) != 7 * sim.model.nbody for f in frames):
        raise ValueError("Recording does not match the v01 rig")
    if not any("_shell_" in sim.model.geom(i).name for i in range(sim.model.ngeom)):
        raise ValueError("Missing removable covers")
    (OUT / "motion.json").write_bytes(data)
    clip.unlink()
    print(f"Bundled {len(frames)} poses at 25 Hz into {OUT}")


if __name__ == "__main__":
    build()
