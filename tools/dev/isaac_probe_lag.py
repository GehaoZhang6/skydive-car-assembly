"""Measure how far the simulated Franka trails a panel move, with and without velocity feed-forward.

    C:\\isim\\env\\python.exe tools\\dev\\isaac_probe_lag.py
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

from assembly.control import ArmExecutor, parse_command  # noqa: E402
from assembly.isaac_backend import IsaacBackend  # noqa: E402
from assembly.layout import start_poses  # noqa: E402

b = IsaacBackend(app)
b.load(start_poses(0, ["wheel_fl"]), ["wheel_fl"])
k, d = b.arm.get_dof_gains()
print("[probe] stiffness", np.round(k.numpy()[0], 1))
print("[probe] damping  ", np.round(d.numpy()[0], 1))
print("[probe] max effort", np.round(b.arm.get_dof_max_efforts().numpy()[0], 1))
print("[probe] max vel   ", np.round(b.arm.get_dof_max_velocities().numpy()[0], 2))
print("[probe] drive model", b.arm.get_dof_drive_types() if hasattr(b.arm, "get_dof_drive_types") else "")

SEQ = [("up", 2)] + [("down", 40)] * 5 + [("forward", 40), ("left", 40), ("left", 40), ("up", 40), ("back", 40),
                                         ("rotate_left", 90), ("rotate_right", 90), ("right", 40), ("right", 40)]
for ff in (True,):
    b.velocity_feedforward = ff
    for _ in range(120):
        b.step()
    ex = ArmExecutor(b)
    ex.sync_to_measured()
    worst = []
    for action, amount in SEQ:
        ex.submit(parse_command(action, amount))
        peak = 0.0
        while ex.busy:
            ex.tick()
            b.step()
            if ex.current is not None and ex.current.action not in ("open", "close"):
                p, _ = ex.tcp()
                peak = max(peak, float(np.linalg.norm(p - ex.p_cmd)))
        h = ex.history[-1]
        worst.append(peak)
        qm = b.joints()
        eff = b.arm.get_dof_projected_joint_forces().numpy()[0][:7] if hasattr(b.arm, "get_dof_projected_joint_forces") else None
        print("        q_cmd - q_meas (mrad):", np.round((ex.q_cmd - qm) * 1000, 1),
              " joint forces:", None if eff is None else np.round(eff, 1),
              " p_cmd mm:", np.round(ex.p_cmd * 1000, 1))
        print(f"[probe] ff={ff!s:5s} {action:12s} {amount:3d} -> {h['status']:9s} executed {h['executed']:6.1f}  "
              f"peak lag {peak * 1000:5.1f} mm  tcp {h['tcp_after_mm']}", flush=True)
    print(f"[probe] ff={ff}: worst lag {max(worst) * 1000:.1f} mm")
    # back to home for the second round
    ex.submit(parse_command("up", 2))
    while ex.busy:
        ex.tick(); b.step()
    from assembly.kinematics import Q_HOME
    b.set_arm_target(Q_HOME)
b.close()
app.close()
