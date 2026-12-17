"""Print the Franka's joint friction, armature, drive-model and link mass properties as loaded."""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": 1280, "height": 720})
import numpy as np  # noqa: E402
from pxr import Usd  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from assembly.isaac_backend import IsaacBackend  # noqa: E402
from assembly.layout import start_poses  # noqa: E402

b = IsaacBackend(app)
b.load(start_poses(0, ["wheel_fl"]), ["wheel_fl"])
a = b.arm
np.set_printoptions(suppress=True, linewidth=200)
for name in ("get_dof_friction_properties", "get_dof_armatures", "get_dof_drive_model_properties", "get_link_masses"):
    try:
        r = getattr(a, name)()
        r = r if isinstance(r, tuple) else (r,)
        print(f"[props] {name}:", [np.round(x.numpy()[0], 4) for x in r])
    except Exception as e:  # noqa: BLE001
        print(f"[props] {name} failed: {e!r}")
stage = stage_utils.get_current_stage()
j1 = [p for p in stage.Traverse() if p.GetName() == "panda_joint1" and str(p.GetPath()).startswith("/World/Franka")][0]
print("[props] joint1 prim", j1.GetPath(), "schemas", j1.GetAppliedSchemas())
for attr in j1.GetAttributes():
    if attr.HasAuthoredValue():
        print("[props]   ", attr.GetName(), "=", attr.Get())
b.close()
app.close()
