import argparse
import asyncio
import json
import os
import sys
import time
from pathlib import Path
from queue import SimpleQueue

from .firmware import EXPRESSIONS, TICK, Command


def viewer(sim):
    import mujoco as mj
    import mujoco.viewer

    keys = SimpleQueue()

    def keypress(code):
        key = chr(code) if 0 <= code < 128 else ""
        if key and key in "123456789":
            sim.set_command(Command(EXPRESSIONS[int(key) - 1]))
        elif key == "R":
            sim.reset()

    print("1–9:", *EXPRESSIONS, "  R: HOME")
    with mj.viewer.launch_passive(sim.model, sim.data, key_callback=keys.put) as window:
        window.cam.azimuth = 115
        window.cam.elevation = -10
        window.cam.distance = 0.47
        window.cam.lookat[:] = (0, 0, 0.155)
        window.opt.geomgroup[1] = 0
        while window.is_running():
            start = time.monotonic()
            with window.lock():
                while not keys.empty():
                    keypress(keys.get())
                sim.advance(2)
            window.sync()
            time.sleep(max(0, 2 * TICK - (time.monotonic() - start)))


def main():
    parser = argparse.ArgumentParser(description="Groenie Pirate • MuJoCo")
    parser.add_argument("mode", choices=("studio", "viewer", "demo", "check", "export"))
    parser.add_argument("--expression", choices=EXPRESSIONS, default="idle")
    parser.add_argument("--yaw", type=float, default=0, help="degrees, positive left")
    parser.add_argument("--pitch", type=float, default=0, help="degrees, positive up")
    parser.add_argument("--seconds", type=float, default=2)
    parser.add_argument("--out", type=Path, default=Path("build/demo"))
    parser.add_argument("--tailnet", action="store_true", help="Share only the panel via Tailscale")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    if args.mode in ("studio", "demo") and sys.platform == "linux":
        os.environ.setdefault("MUJOCO_GL", "egl")

    from .sim import Simulation

    if args.mode == "studio":
        from .studio import run

        try:
            asyncio.run(run(args.port, args.tailnet))
        except KeyboardInterrupt:
            pass
        return
    if args.mode == "export":
        import mujoco as mj

        from .model import build_model

        args.out.mkdir(exist_ok=True, parents=True)
        path = args.out / "groenie.mjb"
        mj.mj_saveModel(build_model(), str(path))
        print(path)
        return

    sim = Simulation(visual=args.mode != "check")
    sim.set_command(Command(args.expression, args.yaw, args.pitch))
    if args.mode == "viewer":
        viewer(sim)
        return

    sim.advance(round(args.seconds / TICK))
    state = sim.telemetry()
    if args.mode == "check":
        if min(state["feet_N"]) < 1 or sim.data.qpos[2] < 0.11:
            raise SystemExit("Failed to hold stance")
        print(json.dumps(state, indent=2))
        return

    from .media import VIEWS, Cameras

    args.out.mkdir(exist_ok=True, parents=True)
    cameras = Cameras(sim, 1024)
    try:
        for name in (*VIEWS, "head_camera"):
            (args.out / f"{name}.png").write_bytes(cameras.capture(name))
    finally:
        cameras.close()
    (args.out / "state.json").write_text(json.dumps(state, indent=2) + "\n")
    print(f"{args.out}: {state['time_s']} s, foot loads {state['feet_N']} N")


if __name__ == "__main__":
    main()
