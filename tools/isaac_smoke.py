"""Isaac Sim smoke test through IsaacBackend: load, kinematics check, camera frames, timings.

    C:\\isim\\env\\python.exe tools\\isaac_smoke.py [out_dir]

Headless; writes PNGs and prints timings. Nothing is served or left running.
"""
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "previews"
OUT.mkdir(parents=True, exist_ok=True)

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
T0 = time.time()
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": 1280, "height": 720})
print(f"[smoke] SimulationApp up in {time.time() - T0:.0f}s", flush=True)

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from assembly.isaac_backend import IsaacBackend, quat_to_R  # noqa: E402
from assembly.kinematics import fk  # noqa: E402
from assembly.layout import start_poses  # noqa: E402
from assembly.parts import TASK_PARTS  # noqa: E402
from isaacsim.core.experimental.prims import RigidPrim  # noqa: E402

b = IsaacBackend(app)
names = TASK_PARTS["full"]
start = start_poses(0, names)
t = time.time()
b.load(start, names)
print(f"[smoke] scene loaded in {time.time() - t:.1f}s", flush=True)

t = time.time()
for _ in range(240):
    b.step()
print(f"[smoke] 2 s of physics (240 steps) in {time.time() - t:.2f}s wall", flush=True)

q = b.joints()
T = fk(q)
print("[smoke] joints:", np.round(q, 3), "fingers mm:", round(b.finger_width() * 1000, 1))
hp, hq = RigidPrim(b.hand_path).get_world_poses()
Rh = quat_to_R(hq.numpy()[0])
tcp_sim = hp.numpy()[0] + Rh @ np.array([0, 0, 0.1034])
print(f"[smoke] TCP sim {np.round(tcp_sim, 4)} ours {np.round(T[:3, 3], 4)} "
      f"err {np.linalg.norm(tcp_sim - T[:3, 3]) * 1000:.2f} mm; "
      f"finger axis sim {np.round(Rh[:, 1], 3)} ours {np.round(T[:3, 1], 3)}")
for n in names:
    p, R = b.part_pose(n)
    drift = np.linalg.norm(p - np.asarray(start[n][0])) * 1000
    print(f"[smoke] {n:10s} pos {np.round(p, 4)} drift {drift:.1f} mm  up-axis z {R[2, 2]:+.3f}")

# Arm motion: does the joint controller follow a moved target?
q0 = b.joints()
q1 = q0 + np.array([0.3, 0.2, 0, 0.2, 0, -0.2, 0.3])
b.set_arm_target(q1)
b.set_gripper(True)
t = time.time()
for _ in range(240):
    b.step()
print(f"[smoke] joint tracking err after 2 s: {np.round(b.joints() - q1, 4)}  "
      f"fingers mm {b.finger_width() * 1000:.1f} (wall {time.time() - t:.2f}s)")
b.set_arm_target(q0)
b.set_gripper(False)
for _ in range(240):
    b.step()

b.warm_up(timeout=900)
t = time.time()
for _ in range(10):
    b.step()
    imgs = b.render(list(b.annots))
dt = (time.time() - t) / 10
print(f"[smoke] steady render of {len(b.annots)} cameras: {dt * 1000:.0f} ms per frame", flush=True)
for name, img in imgs.items():
    Image.fromarray(img).save(OUT / f"isaac_{name}.png")
    print(f"[smoke] {name}: shape {img.shape} mean {img.mean():.0f}", flush=True)

b.close()
app.close()
print(f"[smoke] done in {time.time() - T0:.0f}s")
