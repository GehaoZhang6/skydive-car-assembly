"""Drive the simulation only through the web API the panel uses (no browser, no Skydive).

    python tools\\test_http.py                      fake backend, seconds
    C:\\isim\\env\\python.exe tools\\test_http.py --isaac   real Isaac Sim, headless

Checks: pages and camera frames are served, a button press moves the arm by the requested
amount, bad requests are refused, STOP and DONE work, and the run is logged.
"""
import argparse
import json
import os
import socket
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
ap = argparse.ArgumentParser()
ap.add_argument("--isaac", action="store_true")
args = ap.parse_args()

app = None
if args.isaac:
    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": 1280, "height": 720})
    from assembly.isaac_backend import IsaacBackend
    backend = IsaacBackend(app)
else:
    from fake_backend import FakeBackend
    backend = FakeBackend()

from assembly.server import Shared, make_server  # noqa: E402
from assembly.session import Session  # noqa: E402

with socket.socket() as s_:
    s_.bind(("127.0.0.1", 0))
    PORT = s_.getsockname()[1]
BASE = f"http://127.0.0.1:{PORT}"
runs = tempfile.mkdtemp(prefix="http_runs_")
shared = Shared()
session = Session(backend, shared, ["scene", "wrist", "side", "top"], runs=runs, fps=10)
session.reset("one_wheel", 0)
session._publish()
srv = make_server(shared, "127.0.0.1", PORT)
threading.Thread(target=srv.serve_forever, daemon=True).start()

checks = []
finished = threading.Event()


def check(name, ok, detail=""):
    checks.append((name, bool(ok), detail))
    print(f"  {'ok  ' if ok else 'FAIL'} {name} {detail}", flush=True)


def get(path):
    with urllib.request.urlopen(BASE + path, timeout=10) as r:
        return r.status, r.headers.get("Content-Type", ""), r.read()


def post(path, obj):
    req = urllib.request.Request(BASE + path, data=json.dumps(obj).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=10) as r:
        return json.loads(r.read())


def state():
    return json.loads(get("/api/state")[2])


def wait_idle(timeout=30):
    t0 = time.time()
    time.sleep(0.3)
    while time.time() - t0 < timeout:
        st = state()
        if st["status"] in ("IDLE", "FINISHED"):
            return st
        time.sleep(0.2)
    return state()


def client():
    try:
        code, ctype, body = get("/")
        check("agent page", code == 200 and b"Robot Arm Car Assembly" in body)
        code, ctype, body = get("/operator")
        check("operator page", code == 200 and b"Operator" in body)
        for v in ("scene", "wrist", "side", "top"):
            code, ctype, body = get(f"/frame/{v}.jpg")
            check(f"frame {v}", code == 200 and body[:2] == b"\xff\xd8", f"{len(body)} bytes")
        st = state()
        check("state has goal and checklist", "goal" in st and len(st["checklist"]) == 1, st["status"])
        z0 = st["gripper"]["pos_mm"][2]
        r = post("/api/command", {"action": "down", "amount": 40})
        check("command accepted", r.get("ok"), str(r))
        st = wait_idle()
        dz = st["gripper"]["pos_mm"][2] - z0
        check("down 40 mm moved the gripper", abs(dz + 40) <= 3, f"dz={dz} mm, log: {st['history'][:1]}")
        y0 = st["gripper"]["pos_mm"][1]
        post("/api/command", {"action": "left", "amount": 10})
        post("/api/command", {"action": "left", "amount": 10})
        st = wait_idle()
        check("two queued presses ran", abs(st["gripper"]["pos_mm"][1] - y0 - 20) <= 3,
              f"dy={st['gripper']['pos_mm'][1] - y0} mm")
        r = post("/api/command", {"action": "left", "amount": 500})
        check("too large a step is refused", not r.get("ok"), str(r))
        r = post("/api/command", {"action": "teleport", "amount": 1})
        check("unknown action is refused", not r.get("ok"), str(r))
        post("/api/command", {"action": "rotate_left", "amount": 90})
        time.sleep(0.4)
        r = post("/api/stop", {})
        st = wait_idle()
        check("STOP cancels a move", r.get("ok") and st["status"] == "IDLE", str(st["history"][:1]))
        r = post("/api/command", {"action": "close", "amount": 0})
        st = wait_idle()
        check("gripper closes empty", st["gripper"]["state"] == "closed, empty", st["gripper"]["state"])
        r = post("/api/done", {})
        check("DONE accepted", r.get("ok"), str(r))
        t0 = time.time()
        while time.time() - t0 < 10 and state()["status"] != "FINISHED":
            time.sleep(0.2)
        check("episode finished", state()["status"] == "FINISHED")
        r = post("/api/command", {"action": "up", "amount": 10})
        check("commands refused after DONE", not r.get("ok"), str(r))
        op = json.loads(get("/api/operator")[2])
        res = op.get("result") or {}
        check("result logged", res.get("installed") == 0 and res.get("passed") is False and res.get("commands") == 5,
              f"{ {k: res.get(k) for k in ('passed', 'installed', 'commands', 'end_reason')} }")
        run_dir = Path(op["run_dir"])
        ev = [json.loads(line) for line in (run_dir / "events.jsonl").read_text().splitlines()]
        kinds = {e.get("type") or e.get("event") or e.get("kind") for e in ev}
        check("events logged", len(ev) >= 7, f"{len(ev)} events, kinds {sorted(k for k in kinds if k)}")
        check("files written", all((run_dir / f).exists() for f in
                                   ("meta.json", "result.json", "trajectory.csv", "skydive_prompt.txt")))
    except Exception as e:  # noqa: BLE001
        check("client crashed", False, repr(e))
    finally:
        finished.set()


threading.Thread(target=client, daemon=True).start()
t0 = time.time()
while not finished.is_set() and time.time() - t0 < 300:
    session.loop(seconds=0.5)
srv.shutdown()
session.close()
bad = [c for c in checks if not c[1]]
print(f"[http] {'ALL PASSED' if not bad else f'{len(bad)} FAILED'} ({len(checks)} checks, "
      f"{'Isaac' if args.isaac else 'fake'} backend)")
if app is not None:
    app.close()
