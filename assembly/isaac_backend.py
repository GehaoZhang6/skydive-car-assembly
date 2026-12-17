"""Isaac Sim 6.2 backend: builds the workcell, drives the Franka, renders the cameras.

Must be imported after SimulationApp has started.
"""
from __future__ import annotations

import math

import carb
import numpy as np
import omni.replicator.core as rep
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from isaacsim.core.rendering_manager import RenderingManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.storage.native import get_assets_root_path

from .kinematics import Q_HOME
from .layout import LATCH_DEG, TOGGLE_DEG
from .scene_usd import (CAMERA_PATHS, CHASSIS_PATH, LATCH_DRIVE, PARTS_ROOT, SWING_DRIVE, build_workcell,
                        set_hinge_drive, set_pose)
from .textures import ensure_textures

FRANKA_ASSET = "/Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda"
ROBOT_PATH = "/World/Franka"
FRANKA_VARIANTS = [("Gripper", "alternatefinger"), ("Mesh", "performance")]
# Joint PD gains (N*m/rad, N*m*s/rad). The asset's drives are 400 N*m/deg = 22918 N*m/rad, which
# saturates the 87 / 12 N*m torque limits at a few mrad of error, and the saturated, coupled drives
# then move joints the wrong way. Like the real Franka, gravity is compensated by a feed-forward
# torque each step, so moderate gains are enough.
ARM_STIFFNESS = np.array([2000.0, 2000.0, 2000.0, 2000.0, 500.0, 500.0, 500.0])
ARM_DAMPING = np.array([100.0, 100.0, 100.0, 100.0, 20.0, 20.0, 20.0])
# Reflected rotor inertia (kg*m^2), as in MuJoCo Menagerie's Panda. The asset has none, and without it
# PhysX cannot drive joint 1 when joints 1 and 3 line up (joint 2 near 0): the arm stalls mid-move.
ARM_ARMATURE = np.full(7, 0.1)
FINGER_OPEN = 0.04


def quat_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    q = Gf.Matrix3d(*np.asarray(R, float).T.flatten().tolist()).ExtractRotation().GetQuat()
    return np.array([q.GetReal(), *q.GetImaginary()])


class IsaacBackend:
    dt = 1.0 / 120.0

    def __init__(self, app, resolution=(640, 480), film_iso=170.0):
        self.app = app
        self.res = resolution
        self.textures = {k: str(v) for k, v in ensure_textures().items()}
        s = carb.settings.get_settings()
        s.set("/rtx/post/tonemap/op", 4)              # ACES
        s.set("/rtx/post/tonemap/filmIso", film_iso)
        s.set("/rtx/post/tonemap/whitepoint", 6500.0)
        s.set("/rtx/post/tonemap/enabled", True)
        s.set("/rtx/post/aa/op", 3)
        s.set("/rtx/post/dlss/execMode", 2)           # DLSS "Quality": Performance mode blurs small images
        rep.orchestrator.set_capture_on_play(False)
        self.annots: dict = {}
        self.velocity_feedforward = True
        self.gravity_compensation = True
        self.armature = True
        self.pre_play_hook = None      # debugging: called with the stage just before the simulation starts
        self.trace = None              # set to a collections.deque to record (t, q_target, v_target, q_meas)
        self._q_target, self._q_target_t, self._v_target_nonzero = None, -1.0, False
        self.render_products: list = []
        self.sim_time = 0.0

    # ---- scene ------------------------------------------------------------------------------
    def load(self, start: dict, part_names: list[str], setup: str = "flat"):
        if not app_utils.is_stopped():
            app_utils.stop()
        for rp in self.render_products:
            try:
                rp.destroy()
            except Exception:  # noqa: BLE001
                pass
        self.render_products, self.annots = [], {}
        stage_utils.create_new_stage()
        stage = stage_utils.get_current_stage()
        build_workcell(stage, self.textures, start, setup=setup)
        self.setup = setup
        self._tune_physics(stage, part_names + ([] if setup == "flat" else ["__cradle__"]))
        stage_utils.add_reference_to_stage(get_assets_root_path() + FRANKA_ASSET, ROBOT_PATH,
                                           variants=FRANKA_VARIANTS)
        self._add_wrist_camera(stage)
        if self.pre_play_hook is not None:
            self.pre_play_hook(stage)
        SimulationManager.setup_simulation(dt=self.dt)
        for name, path in {**CAMERA_PATHS, "wrist": self.wrist_cam_path}.items():
            rp = rep.create.render_product(path, self.res)
            a = rep.AnnotatorRegistry.get_annotator("rgb")
            a.attach([rp])
            self.render_products.append(rp)
            self.annots[name] = a
        app_utils.play(commit=True)
        self.arm = Articulation(ROBOT_PATH)
        names = list(self.arm.dof_names)
        self.arm_dofs = [names.index(f"panda_joint{i}") for i in range(1, 8)]
        self.finger_dofs = [names.index("panda_finger_joint1"), names.index("panda_finger_joint2")]
        if self.gravity_compensation:
            self.arm.set_dof_gains(ARM_STIFFNESS.reshape(1, -1), ARM_DAMPING.reshape(1, -1), dof_indices=self.arm_dofs)
        if self.armature:
            self.arm.set_dof_armatures(ARM_ARMATURE.reshape(1, -1), dof_indices=self.arm_dofs)
        q = np.zeros(len(names))
        q[self.arm_dofs] = Q_HOME
        q[self.finger_dofs] = FINGER_OPEN
        self.arm.set_dof_positions(q.reshape(1, -1))
        self.arm.set_dof_position_targets(q.reshape(1, -1))
        self.part_names = list(part_names)
        self.parts = RigidPrim([f"{PARTS_ROOT}/{n}" for n in self.part_names])
        self.cradle = RigidPrim(CHASSIS_PATH) if setup == "flip" else None
        self.fixture = "hold" if setup == "flip" else None
        self._cradle_t = -1.0
        self.locked: set[str] = set()
        self.sim_time = 0.0
        self._q_target, self._q_target_t, self._v_target_nonzero = None, -1.0, False
        self._pose_t = -1.0
        self._q_t = -1.0
        self.warm_up(timeout=900)      # cameras deliver frames before the episode starts

    def _tune_physics(self, stage, part_names):
        scene = stage.GetPrimAtPath("/World/PhysicsScene")
        px = PhysxSchema.PhysxSceneAPI.Apply(scene)
        px.CreateSolverTypeAttr("TGS")
        px.CreateEnableCCDAttr(True)
        # Small parts: tight contact offsets, more solver iterations.
        for n in part_names:
            prim = stage.GetPrimAtPath(CHASSIS_PATH if n == "__cradle__" else f"{PARTS_ROOT}/{n}")
            rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            rb.CreateSolverPositionIterationCountAttr(24)
            rb.CreateSolverVelocityIterationCountAttr(4)
            rb.CreateMaxDepenetrationVelocityAttr(0.3)
            rb.CreateEnableCCDAttr(True)
        for prim in stage.Traverse():
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                c = PhysxSchema.PhysxCollisionAPI.Apply(prim)
                c.CreateContactOffsetAttr(0.002)
                c.CreateRestOffsetAttr(0.0)

    def _add_wrist_camera(self, stage):
        hand = None
        for prim in stage.Traverse():
            if prim.GetName() == "panda_hand" and str(prim.GetPath()).startswith(ROBOT_PATH):
                hand = prim
                break
        if hand is None:
            raise RuntimeError("panda_hand not found in the Franka asset")
        self.hand_path = str(hand.GetPath())
        self.wrist_cam_path = self.hand_path + "/wrist_cam"
        cam = UsdGeom.Camera.Define(stage, self.wrist_cam_path)
        cam.CreateFocalLengthAttr(11.0)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateVerticalApertureAttr(20.955 * 3 / 4)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 10.0))
        # Mounted on the front of the hand (hand +x is the robot's forward at home), aimed back and down
        # at a point 27 mm past the fingertips (TCP at hand z ~0.103), about 37 degrees from straight
        # down: both fingers and a held part sit whole in the lower middle, the area ahead above them.
        # Image up = forward, image left = the robot's left. Camera looks along its own -z.
        # (The old mount looked 18 degrees back and cut the fingertips and a held wheel off at the
        # bottom edge.)
        pos = np.array([0.065, 0.0, 0.045])
        look = np.array([0.0, 0.0, 0.130]) - pos
        z_cam = -look / np.linalg.norm(look)
        x_cam = np.array([0.0, 1.0, 0.0])
        y_cam = np.cross(z_cam, x_cam)
        set_pose(cam.GetPrim(), tuple(pos), np.column_stack([x_cam, y_cam, z_cam]))

    # ---- RobotIO -----------------------------------------------------------------------------
    def time(self) -> float:
        return self.sim_time

    def _q(self):
        if self._q_t != self.sim_time:
            self._qcache = self.arm.get_dof_positions().numpy()[0]
            self._q_t = self.sim_time
        return self._qcache

    def joints(self) -> np.ndarray:
        return self._q()[self.arm_dofs].copy()

    def finger_width(self) -> float:
        return float(self._q()[self.finger_dofs].sum())

    def set_arm_target(self, q):
        """Position target, plus the target's own velocity as a feed-forward term, so the joint
        dampers do not make the arm trail behind a smooth move."""
        q = np.asarray(q, float)
        self.arm.set_dof_position_targets(q.reshape(1, -1), dof_indices=self.arm_dofs)
        if self.velocity_feedforward:
            v = np.zeros(7)
            if self._q_target is not None and 0 < self.sim_time - self._q_target_t <= 2.5 * self.dt:
                v = (q - self._q_target) / (self.sim_time - self._q_target_t)
            self.arm.set_dof_velocity_targets(v.reshape(1, -1), dof_indices=self.arm_dofs)
            self._v_target_nonzero = bool(np.any(v))
        if self.trace is not None:
            self.trace.append((self.sim_time, q.copy(), v.copy() if self.velocity_feedforward else None,
                               self._q()[self.arm_dofs].copy()))
        self._q_target, self._q_target_t = q, self.sim_time

    def set_gripper(self, closed: bool):
        v = 0.0 if closed else FINGER_OPEN
        self.arm.set_dof_position_targets(np.array([[v, v]]), dof_indices=self.finger_dofs)

    # ---- simulation -----------------------------------------------------------------------------
    def step(self):
        # A target that stopped being updated must not keep its feed-forward velocity.
        if (self._v_target_nonzero and self._q_target is not None
                and self.sim_time - self._q_target_t > 1.5 * self.dt):
            self.arm.set_dof_velocity_targets(np.zeros((1, 7)), dof_indices=self.arm_dofs)
            self._v_target_nonzero = False
        if self.gravity_compensation:
            g = self.arm.get_dof_gravity_compensation_forces(dof_indices=self.arm_dofs).numpy()
            self.arm.set_dof_efforts(g, dof_indices=self.arm_dofs)
        SimulationManager.step(steps=1)
        self.sim_time += self.dt
        if self.fixture in ("hold", "swing"):
            self._update_fixture()

    # ---- turnover fixture (setup "flip") ------------------------------------------------------
    def _update_fixture(self):
        """Over-centre spring: pushed past TOGGLE_DEG, the cradle swings up; at LATCH_DEG it locks."""
        a = self.fixture_angle()
        stage = stage_utils.get_current_stage()
        if self.fixture == "hold" and a > TOGGLE_DEG:
            set_hinge_drive(stage, **SWING_DRIVE)
            self.fixture = "swing"
        elif self.fixture == "swing" and a >= LATCH_DEG:
            set_hinge_drive(stage, **LATCH_DRIVE)
            self.fixture = "latched"

    def chassis_pose(self):
        """World pose of the chassis frame (the cradle body's own frame)."""
        if self._cradle_t != self.sim_time:
            p, q = self.cradle.get_world_poses()
            self._cradle = (p.numpy()[0].copy(), quat_to_R(q.numpy()[0]))
            self._cradle_t = self.sim_time
        return self._cradle[0].copy(), self._cradle[1].copy()

    def fixture_angle(self) -> float:
        _, R = self.chassis_pose()
        return math.degrees(math.atan2(R[2, 1], R[1, 1]))

    def fixture_state(self) -> dict:
        return {"angle_deg": round(self.fixture_angle(), 1), "state": self.fixture}

    def render(self, views):
        RenderingManager.render()
        out = {}
        for v in views:
            a = self.annots.get(v)
            if a is None:
                continue
            data = np.asarray(a.get_data())
            if data.ndim == 3 and data.size:
                out[v] = np.ascontiguousarray(data[:, :, :3])
        return out

    def warm_up(self, timeout=600.0, log=print):
        """Render until every camera delivers a frame. The first run compiles shaders (minutes)."""
        import time
        t0 = time.time()
        n = 0
        while time.time() - t0 < timeout:
            imgs = self.render(list(self.annots))
            n += 1
            if len(imgs) == len(self.annots):
                log(f"[isaac] cameras ready after {n} frames, {time.time() - t0:.0f}s")
                return True
        log(f"[isaac] cameras still empty after {timeout:.0f}s")
        return False

    def _poses(self):
        if self._pose_t != self.sim_time:
            p, q = self.parts.get_world_poses()
            self._pcache, self._qcache_parts = p.numpy(), q.numpy()
            self._pose_t = self.sim_time
        return self._pcache, self._qcache_parts

    def part_pose(self, name: str):
        p, q = self._poses()
        i = self.part_names.index(name)
        return p[i].copy(), quat_to_R(q[i])

    def lock_part(self, name: str, pos, R):
        """The part clicks in: it becomes kinematic and is set exactly on its seat."""
        stage = stage_utils.get_current_stage()
        prim = stage.GetPrimAtPath(f"{PARTS_ROOT}/{name}")
        PhysxSchema.PhysxRigidBodyAPI(prim).GetEnableCCDAttr().Set(False)   # PhysX: no CCD on kinematic bodies
        UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Set(True)
        i = self.part_names.index(name)
        self.parts.set_world_poses(np.asarray(pos, float).reshape(1, 3), R_to_quat(R).reshape(1, 4), indices=[i])
        self.locked.add(name)
        self._pose_t = -1.0

    def close(self):
        try:
            app_utils.stop()
        except Exception:  # noqa: BLE001
            pass
