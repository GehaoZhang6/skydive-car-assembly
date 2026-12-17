"""Replay the presses before the false BLOCKED of the battery pick (modules, seed 7), logging every tick.

    C:\\isim\\env\\python.exe tools\\dev\\isaac_probe_block.py OUT_CSV
"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
OUT = Path(sys.argv[1])
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": 1280, "height": 720})

import numpy as np  # noqa: E402

from assembly.control import ArmExecutor, parse_command  # noqa: E402
from assembly.isaac_backend import IsaacBackend  # noqa: E402
from assembly.kinematics import fk  # noqa: E402
from assembly.layout import start_poses  # noqa: E402

import assembly.kinematics as K  # noqa: E402
import assembly.isaac_backend as IB  # noqa: E402
import assembly.scene_usd as SU  # noqa: E402

if os.environ.get("STRIP_SCENE"):
    from pxr import Gf, UsdGeom, UsdPhysics as UP

    def bare_workcell(stage, textures, start, hdri=None):
        """Only the robot's world: physics scene, parts (floating high, gravity irrelevant here), cameras, lights."""
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, SU.ROOT)
        scene = UP.Scene.Define(stage, "/World/PhysicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)
        M = SU.Materials(stage, textures)
        if os.environ.get("STRIP_SCENE") != "all":
            SU.build_bench(stage, M)      # keep the table so the parts have something to rest on
        SU.build_parts(stage, M, start)
        SU.build_cameras(stage)
        SU.build_lights(stage, hdri)
        return M

    IB.build_workcell = bare_workcell
    print("[block] STRIPPED scene: bench + parts only")
if len(sys.argv) > 2:
    K.IK_WEIGHTS = np.array([float(v) for v in sys.argv[2].split(",")])
print("[block] IK weights", K.IK_WEIGHTS)
names = ["battery", "controller", "sensor"]
from pxr import PhysxSchema, PhysicsSchemaTools, Usd  # noqa: E402
from omni.physx import get_physx_simulation_interface  # noqa: E402


def contact_hook(stage):
    root = stage.GetPrimAtPath("/World/Franka")
    for prim in Usd.PrimRange(root):
        if prim.GetName().startswith("panda_") and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
            api.CreateThresholdAttr(0.0)


from pxr import UsdPhysics  # noqa: E402
b = IsaacBackend(app)
b.pre_play_hook = contact_hook
b.load(start_poses(7, names), names)


def contacts():
    headers, data = get_physx_simulation_interface().get_contact_report()
    out = {}
    for h in headers:
        a0 = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
        a1 = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
        imp = sum(np.linalg.norm(np.array(data[h.contact_data_offset + i].impulse))
                  for i in range(h.contact_data_offset - h.contact_data_offset, h.num_contact_data))
        key = (a0.replace("/World/Franka/", "F:"), a1.replace("/World/Franka/", "F:"))
        out[key] = out.get(key, 0.0) + imp
    return out
for _ in range(30):
    b.step()
ex = ArmExecutor(b)
ex.sync_to_measured()
SEQ = ([("open", 0)] + [("down", 40)] * 4 + [("down", 10)] * 3 + [("rotate_left", 15), ("forward", 10), ("forward", 10)]
       + [("forward", 2)] * 3 + [("right", 40), ("right", 40)])
rows = []
for action, amount in SEQ:
    ex.submit(parse_command(action, amount))
    k = 0
    while ex.busy:
        ex.tick()
        if ex.current is not None and action == "right" and len(ex.history) == len(SEQ) - 2 and k % 6 == 0:
            pt = b.arm.get_dof_position_targets().numpy()[0][:7]
            vt = b.arm.get_dof_velocity_targets().numpy()[0][:7]
            vm = b.arm.get_dof_velocities().numpy()[0][:7]
            print(f"[block] k {k:3d} q_cmd1 {ex.q_cmd[0]:+.4f} sim pos target1 {pt[0]:+.4f} q_meas1 {b.joints()[0]:+.4f} | "
                  f"vel target {np.round(vt, 3)} | vel meas {np.round(vm, 3)}", flush=True)
        if ex.current is not None:
            qm = b.joints()
            pm = fk(qm)[:3, 3]
            pt = fk(ex.q_cmd)[:3, 3]
            rows.append([b.time(), len(ex.history), k, *ex.p_cmd, *pt, *pm, np.linalg.norm(pm - ex.p_cmd),
                         *ex.q_cmd, *qm])
        b.step()
        k += 1
    h = ex.history[-1]
    print(f"[block] {action:12s} {amount:3d} -> {h['status']:9s} exec {h['executed']:6.1f} tcp {h['tcp_after_mm']}",
          flush=True)
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from isaacsim.core.experimental.prims import RigidPrim  # noqa: E402
stage = stage_utils.get_current_stage()
for prim in stage.Traverse():
    if str(prim.GetPath()).startswith("/World/Franka") and (prim.IsA(UsdPhysics.Joint) and not prim.IsA(UsdPhysics.RevoluteJoint)
                                                           and not prim.IsA(UsdPhysics.PrismaticJoint)):
        j = UsdPhysics.Joint(prim)
        print("[block] non-revolute joint", prim.GetPath(), prim.GetTypeName(), "body0", j.GetBody0Rel().GetTargets(),
              "body1", j.GetBody1Rel().GetTargets())
    if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        print("[block] articulation root at", prim.GetPath(), "applied", prim.GetAppliedSchemas())
        for at in prim.GetAttributes():
            if "physxArticulation" in at.GetName():
                print("[block]    ", at.GetName(), "=", at.Get())
base = [p for p in stage.Traverse() if p.GetName() == "panda_link0" and str(p.GetPath()).startswith("/World/Franka")][0]
bp, bq = RigidPrim(str(base.GetPath())).get_world_poses()
print("[block] link0 world pose", np.round(bp.numpy()[0], 4), np.round(bq.numpy()[0], 4))
hdr = ("t,cmd,k,pcx,pcy,pcz,ptx,pty,ptz,pmx,pmy,pmz,behind," + ",".join(f"qc{i}" for i in range(1, 8)) + ","
       + ",".join(f"qm{i}" for i in range(1, 8)))
np.savetxt(OUT, np.array(rows), delimiter=",", header=hdr, comments="", fmt="%.5f")
b.close()
app.close()
