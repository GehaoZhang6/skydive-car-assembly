"""Isolate the joint-1 problem: ramp single joints at the pose where the battery pick got stuck.

    C:\\isim\\env\\python.exe tools\\dev\\isaac_probe_joint1.py
"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": 1280, "height": 720})
import numpy as np  # noqa: E402
from assembly.isaac_backend import IsaacBackend  # noqa: E402
from assembly.kinematics import Q_HOME  # noqa: E402
from assembly.layout import start_poses  # noqa: E402

b = IsaacBackend(app)
b.load(start_poses(7, ["battery"]), ["battery"])
STUCK = np.array([0.0002, 0.017, -0.0001, -2.505, 0.0, 2.522, 0.524])


def put(q):
    full = b.arm.get_dof_positions().numpy()
    full[0, b.arm_dofs] = q
    b.arm.set_dof_positions(full)
    b.arm.set_dof_velocities(np.zeros_like(full))
    b.set_arm_target(q)
    for _ in range(120):
        b.set_arm_target(q)
        b.step()


def ramp(q0, dq, label, T=0.6):
    put(q0)
    n = int(T / b.dt)
    worst = 0.0
    for i in range(n + 60):
        s = min(1.0, (i + 1) / n)
        s = s * s * (3 - 2 * s)
        target = q0 + dq * s
        b.set_arm_target(target)
        b.step()
        err = b.joints() - target
        worst = max(worst, float(np.abs(err).max()))
        if i in (12, 24, 36, 48, 60, n - 1):
            print(f"[j1] {label:28s} i {i:3d} target-q0 {np.round((target - q0)[[0, 2, 6]], 4)} "
                  f"meas-q0 {np.round((b.joints() - q0)[[0, 2, 6]], 4)}", flush=True)
    print(f"[j1] {label:28s} worst |err| {worst * 1000:.1f} mrad")


for gc in (True,):
    b.gravity_compensation = gc
    if not gc:   # back to the asset's own gains
        k = 400.0 * 180 / np.pi
        b.arm.set_dof_gains(np.array([[k] * 7]), np.array([[80.0 * 180 / np.pi] * 7]), dof_indices=b.arm_dofs)
    tag = "gc+moderate" if gc else "asset gains"
    ramp(STUCK, np.array([-0.04, 0, 0, 0, 0, 0, 0]), f"{tag} stuck pose: q1 only")
    ramp(STUCK, np.array([0, 0, -0.04, 0, 0, 0, 0]), f"{tag} stuck pose: q3 only")
    ramp(STUCK, np.array([-0.04, 0, -0.04, 0, 0, 0, -0.08]), f"{tag} stuck pose: q1+q3+q7")
    ramp(Q_HOME, np.array([-0.04, 0, 0, 0, 0, 0, 0]), f"{tag} home: q1 only")
b.close()
app.close()
