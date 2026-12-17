"""Start the car-assembly simulation and its web panel.

    C:\\isim\\env\\python.exe run_sim.py --task one_wheel --seed 0

Agent page:    http://127.0.0.1:8765/
Operator page: http://127.0.0.1:8765/operator
Use --host 0.0.0.0 to open the panel from another computer (e.g. the Mac running Skydive).
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

TASKS = ["one_wheel", "upright_wheel", "flip_wheel", "wheels", "modules", "full"]
VIEWS = ["scene", "wrist", "side", "top"]


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Franka car-kit assembly in Isaac Sim with a web control panel.")
    ap.add_argument("--task", default="one_wheel", choices=TASKS)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--views", default="scene,wrist,side,top", help="views on the agent page, comma separated")
    ap.add_argument("--lang", default="en", choices=["en", "zh"])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--fps", type=float, default=10.0, help="camera frames per second on the page")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--renderer", default="RealTimePathTracing",
                    choices=["RealTimePathTracing", "RaytracedLighting", "PathTracing"],
                    help="RTX mode: RealTimePathTracing (best quality that stays interactive) or "
                         "RaytracedLighting (faster)")
    ap.add_argument("--gui", action="store_true", help="also open the Isaac Sim window")
    ap.add_argument("--time-limit", type=float, default=3600.0)
    ap.add_argument("--runs", default=str(ROOT / "runs"))
    ap.add_argument("--show-result", action="store_true")
    args = ap.parse_args(argv)
    bad = [v for v in args.views.split(",") if v not in VIEWS]
    if bad:
        ap.error(f"unknown view(s) {bad}; choose from {VIEWS}")
    return args


def main(argv=None):
    args = parse_args(argv)
    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
    from isaacsim import SimulationApp   # must come before any other Isaac import

    app = SimulationApp({"headless": not args.gui, "renderer": args.renderer,
                         "width": 1280, "height": 720, "anti_aliasing": 3})
    try:
        from assembly.isaac_backend import IsaacBackend
        from assembly.server import Shared, make_server
        from assembly.session import Session

        backend = IsaacBackend(app, resolution=(args.width, args.height))
        shared = Shared()
        session = Session(backend, shared, args.views.split(","), lang=args.lang, runs=args.runs,
                          time_limit=args.time_limit, show_result=args.show_result, fps=args.fps)
        session.reset(args.task, args.seed)
        session._publish()
        srv = make_server(shared, args.host, args.port)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        shown = "127.0.0.1" if args.host in ("0.0.0.0", "") else args.host
        print(f"\nAgent page:    http://{shown}:{args.port}/\nOperator page: http://{shown}:{args.port}/operator\n"
              "Ctrl+C to quit.")
        try:
            session.loop()
        except KeyboardInterrupt:
            print("\nshutting down")
        finally:
            session.close()
            srv.shutdown()
    finally:
        app.close()


if __name__ == "__main__":
    main()
