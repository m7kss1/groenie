"""Run finite experiments offline or open the live lab on selected interfaces."""

import argparse
import asyncio
import json
import os
import sys

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

from .experiments import Lab
from .trial import MODES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["serve", "record"])
    parser.add_argument("--mode", choices=(*MODES, "all"), default="all")
    parser.add_argument("--speed", choices=[0, 0.1, 0.2], type=float, default=0.1)
    parser.add_argument("--delay", choices=[16, 20, 24], type=int, default=20)
    parser.add_argument("--tailnet", action="store_true")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--ws-port", type=int, default=8767)
    args = parser.parse_args()
    lab = Lab()
    try:
        if args.command == "serve":
            from .server import run

            asyncio.run(run(lab, args.port, args.ws_port, args.tailnet))
        else:
            for mode in MODES if args.mode == "all" else [args.mode]:
                lab.begin(mode, args.speed, args.delay)
                while lab.writer:
                    lab.advance()
                print(json.dumps(lab.view["state"]), lab.run_id, flush=True)
    finally:
        lab.close()


if __name__ == "__main__":
    main()
