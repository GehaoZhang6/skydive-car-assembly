"""Debug one pick in Isaac: print every press and the part's pose; save wrist/side frames at key moments.

    C:\\isim\\env\\python.exe tools\\dev\\isaac_debug_pick.py PART [task] [seed] [out_dir]
"""
import collections
import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
PART = sys.argv[1] if len(sys.argv) > 1 else "wheel_fl"
TASK = sys.argv[2] if len(sys.argv) > 2 else "one_wheel"
SEED = int(sys.argv[3]) if len(sys.argv) > 3 else 0
OUT = Path(sys.argv[4]) if len(sys.argv) > 4 else ROOT / "previews" / "debug"
OUT.mkdir(parents=True, exist_ok=True)

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": 1280, "height": 720})

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from assembly.isaac_backend import IsaacBackend  # noqa: E402
from assembly.server import Shared  # noqa: E402
from assembly.session import Session  # noqa: E402
import oracle as O  # noqa: E402

b = IsaacBackend(app)
s = Session(b, Shared(), ["scene", "wrist", "side", "top"], runs=tempfile.mkdtemp())
s.reset(TASK, SEED)
shot = [0]


def snap(tag):
    for _ in range(2):
        imgs = b.render(["wrist", "side", "scene"])
    for v, img in imgs.items():
        Image.fromarray(img).save(OUT / f"{shot[0]:02d}_{tag}_{v}.png")
    shot[0] += 1


CUR = [PART.split(',')[0]]
orig_press = O.Oracle.press


def press(self, action, amount=0, limit_s=20.0):
    b.trace = collections.deque(maxlen=4000)
    h = orig_press(self, action, amount, limit_s)
    if h["status"] == "blocked" and b.trace:
        from assembly.kinematics import Q_LOW, Q_HIGH
        tr = list(b.trace)
        qs = np.array([r[1] for r in tr]); vs = np.array([r[2] for r in tr]); qm = np.array([r[3] for r in tr])
        dq = np.abs(np.diff(qs, axis=0)).max(axis=0) if len(qs) > 1 else np.zeros(7)
        print("      trace: ticks", len(tr), " max |dq_target|/tick (mrad)", np.round(dq * 1000, 1))
        print("      max |v_target| (rad/s)", np.round(np.abs(vs).max(axis=0), 2),
              " max |q_target-q_meas| (mrad)", np.round(np.abs(qs - qm).max(axis=0) * 1000, 1))
        print("      q_target end", np.round(qs[-1], 3), " margin to limits (rad)",
              np.round(np.minimum(qs[-1] - Q_LOW, Q_HIGH - qs[-1]), 3))
        i = int(np.argmax(np.abs(np.diff(qs, axis=0)).max(axis=1))) if len(qs) > 1 else 0
        print("      biggest jump at tick", i, "of", len(tr), "t", round(tr[i][0], 3))
    b.trace = None
    p, R = b.part_pose(CUR[0])
    tcp, yaw = s.exec.tcp()
    print(f"  {action:12s} {amount:5.0f} -> {h['status']:11s} tcp {np.round(tcp * 1000).astype(int)} "
          f"fingers {b.finger_width() * 1000:5.1f} mm  grip '{s.exec.gripper_state()}'  "
          f"{CUR[0]} {np.round(p * 1000).astype(int)} up {R[2, 2]:+.2f}  exec {h['executed']} {h.get('note', '')}", flush=True)
    if action in ("close", "open"):
        snap(action)
    return h


O.Oracle.press = press
orc = O.Oracle(s, log=print)
snap("start")
CUR = [None]
for part in PART.split(","):
    CUR[0] = part
    print(f"== pick {part}", flush=True)
    orc.pick(part)
    snap(f"{part}_picked")
    print(f"== place {part}", flush=True)
    orc.place(part)
    snap(f"{part}_placed")
    print(f"fit {part}:", s.last_fit.get(part), "installed:", part in s.installed, flush=True)
s.close()
app.close()
