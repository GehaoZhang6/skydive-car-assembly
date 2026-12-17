"""Self-check in Isaac Sim: a scripted assembler presses the panel's buttons and builds the car.

    C:\\isim\\env\\python.exe tools\\isaac_selfcheck.py [--tasks one_wheel:0,modules:7,full:0] [--out previews]

Headless. For every task it saves the start and end camera views, prints which parts clicked in,
and checks that an untouched episode scores zero. No web server, nothing for Skydive.
"""
import argparse
import os
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

ap = argparse.ArgumentParser()
ap.add_argument("--tasks", default="one_wheel:0,modules:7,full:0")
ap.add_argument("--out", default=str(ROOT / "previews"))
ap.add_argument("--renderer", default="RealTimePathTracing")
args = ap.parse_args()
OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
T0 = time.time()
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": args.renderer, "width": 1280, "height": 720})

from PIL import Image  # noqa: E402

from assembly.isaac_backend import IsaacBackend  # noqa: E402
from assembly.server import Shared  # noqa: E402
from assembly.session import Session  # noqa: E402
from oracle import Oracle  # noqa: E402

VIEWS = ["scene", "wrist", "side", "top"]


def save_views(b, tag):
    for _ in range(3):
        imgs = b.render(VIEWS)
    for v, img in imgs.items():
        Image.fromarray(img).save(OUT / f"{tag}_{v}.png")


def log(msg):
    print("   ", msg, flush=True)


backend = IsaacBackend(app)
runs = tempfile.mkdtemp(prefix="selfcheck_runs_")
s = Session(backend, Shared(), VIEWS, runs=runs)
results = []
warm = False
for item in args.tasks.split(","):
    task, seed = item.split(":")
    seed = int(seed)
    t = time.time()
    s.reset(task, seed)
    if not warm:
        warm = backend.warm_up(timeout=900)
    save_views(backend, f"{task}_seed{seed}_start")
    j0 = s.judge()
    ok_zero = j0["installed"] == 0
    o = Oracle(s, log=log, snapshot=lambda tag, t=task, sd=seed: save_views(backend, f"{t}_seed{sd}_{tag}"))
    if s.setup in ("flip", "upright"):
        o.demo_misaligned = (-0.012, 0.008)      # like episode 4 of the first upright series: back and to the left
    if s.setup == "flip":
        o.stand_up()
        save_views(backend, f"{task}_seed{seed}_upright")
    j = o.assemble(stand_up=False)
    save_views(backend, f"{task}_seed{seed}_end")
    s._end("selfcheck finished", True)
    n_press = len(s.exec.history)
    bad = sum(h["status"] in ("blocked", "unreachable") for h in s.exec.history)
    results.append((task, seed, j, ok_zero, n_press, bad, backend.time(), time.time() - t))
    print(f"[selfcheck] {task} seed {seed}: {j['installed']}/{j['required']} installed, missing {j['missing']}, "
          f"{n_press} presses ({bad} blocked/unreachable), sim {backend.time():.0f}s, wall {time.time() - t:.0f}s",
          flush=True)
    for n, f in j["fits"].items():
        print("    not fitted:", n, f, flush=True)

print("\n[selfcheck] summary")
allok = True
for task, seed, j, ok_zero, n_press, bad, sim_t, wall in results:
    ok = j["passed"] and ok_zero
    allok &= ok
    print(f"  {'PASS' if ok else 'FAIL'}  {task:9s} seed {seed:2d}  {j['installed']}/{j['required']}  "
          f"start score 0: {ok_zero}  presses {n_press}  sim {sim_t:.0f}s  wall {wall:.0f}s")
print(f"[selfcheck] {'ALL PASSED' if allok else 'SOME FAILED'} in {time.time() - T0:.0f}s; images in {OUT}")
s.close()
app.close()
