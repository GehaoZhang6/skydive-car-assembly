"""Measure the Franka finger collision geometry relative to the TCP (home pose, gripper open).

    C:\\isim\\env\\python.exe tools\\dev\\isaac_probe_fingers.py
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
from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from assembly.isaac_backend import IsaacBackend  # noqa: E402
from assembly.kinematics import fk  # noqa: E402
from assembly.layout import start_poses  # noqa: E402

b = IsaacBackend(app)
b.load(start_poses(0, ["wheel_fl"]), ["wheel_fl"])
for _ in range(120):
    b.step()
T = fk(b.joints())
tcp = T[:3, 3]
print("[fingers] TCP", np.round(tcp * 1000, 1), "finger closing axis", np.round(T[:3, 1], 3),
      "width mm", round(b.finger_width() * 1000, 1))
stage = stage_utils.get_current_stage()
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                  UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
for link in ("panda_leftfinger", "panda_rightfinger", "panda_hand"):
    root = [p for p in stage.Traverse() if p.GetName() == link and str(p.GetPath()).startswith("/World/Franka")][0]
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            lo, hi = np.array(box.GetMin()), np.array(box.GetMax())
            print(f"[fingers] {link:18s} collider {str(prim.GetPath())[-50:]:50s} "
                  f"x {(lo[0]-tcp[0])*1000:6.1f}..{(hi[0]-tcp[0])*1000:6.1f}  "
                  f"y {(lo[1]-tcp[1])*1000:6.1f}..{(hi[1]-tcp[1])*1000:6.1f}  "
                  f"z {(lo[2]-tcp[2])*1000:6.1f}..{(hi[2]-tcp[2])*1000:6.1f}  (mm from TCP)")
b.close()
app.close()
