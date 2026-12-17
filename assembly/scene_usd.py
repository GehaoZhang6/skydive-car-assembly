"""Build the workcell as USD: room, workbench, assembly stand with the chassis, wheel rack,
parts tray, the car parts (rigid bodies), cameras and lights.

Only plain USD schemas are used here (UsdGeom, UsdShade, UsdPhysics, UsdLux), so the
stage can be built and inspected without Isaac Sim. The robot is added by the Isaac side.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

from . import meshes
from .layout import (CHASSIS_POS, FLIP_DEG, HANDLE, HINGE_POS, HINGE_YZ, MAT, MAT_TOP, POST, POST_TOP, RACK,
                     RACK_TOP, STAND_XY, TABLE, TRAY, TRAY_TOP, chassis_pose, post_spot, rack_slot)
from .parts import (AXLE_Z, BATTERY_SIZE, CONTROLLER_SIZE, HUB_R, MOTOR_CAN_L, MOTOR_CAN_R,
                    MOTOR_GEARBOX, MOTOR_X, PART_BY_NAME, PLATE_CORNER_R, PLATE_HALF, PLATE_T,
                    SENSOR_BASE, SENSOR_BOARD, SENSOR_EYE_L, SENSOR_EYE_R, SHAFT_LEN, SHAFT_Y0,
                    STAND_SIZE, WHEEL_HALF_W, WHEEL_R)

ROOT = "/World"
PARTS_ROOT = "/World/Parts"
CAMERA_PATHS = {"scene": "/World/Cameras/scene", "side": "/World/Cameras/side", "top": "/World/Cameras/top"}
CHASSIS_PATH = "/World/Kit/Chassis"
HINGE_PATH = "/World/Kit/hinge"
# Turnover fixture: mass of the cradle with the chassis on it, and the hinge's spring drives
# (USD angular drive units: N*m per degree, N*m*s per degree).
CRADLE_MASS = 0.45
HOLD_DRIVE = dict(target=0.0, stiffness=0.004, damping=0.0005)      # light detent at the start
SWING_DRIVE = dict(target=FLIP_DEG + 5.0, stiffness=0.03, damping=0.03)    # over-centre spring
LATCH_DRIVE = dict(target=FLIP_DEG + 5.0, stiffness=0.3, damping=0.05)     # latched at the upper stop


# ---- small helpers ----------------------------------------------------------------------
def _v3(v):
    return Gf.Vec3d(float(v[0]), float(v[1]), float(v[2]))


def set_pose(prim, pos=(0, 0, 0), R=None, scale=None):
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(_v3(pos))
    if R is not None:
        m = Gf.Matrix3d(*np.asarray(R, float).T.flatten().tolist())  # USD stores row vectors
        x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(m.ExtractRotation().GetQuat())
    if scale is not None:
        x.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(_v3(scale))


def rotz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def roty(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotx(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


class Materials:
    """UsdPreviewSurface materials, created once and reused."""

    def __init__(self, stage, textures: dict):
        self.stage, self.tex, self.cache = stage, textures, {}
        UsdGeom.Scope.Define(stage, "/World/Looks")

    def get(self, name, color=(0.5, 0.5, 0.5), rough=0.5, metal=0.0, opacity=1.0, texture=None,
            emissive=None, clearcoat=0.0):
        if name in self.cache:
            return self.cache[name]
        path = f"/World/Looks/{name}"
        mat = UsdShade.Material.Define(self.stage, path)
        sh = UsdShade.Shader.Define(self.stage, path + "/Surface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
        sh.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(float(clearcoat))
        if opacity < 1.0:
            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
        if emissive is not None:
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
        if texture is not None:
            st = UsdShade.Shader.Define(self.stage, path + "/st")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            img = UsdShade.Shader.Define(self.stage, path + "/tex")
            img.CreateIdAttr("UsdUVTexture")
            img.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(Path(self.tex[texture]).as_posix()))
            img.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            img.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            img.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            img.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
            img.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(img.ConnectableAPI(), "rgb")
        else:
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        self.cache[name] = mat
        return mat


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def physics_material(stage, name, static_f, dynamic_f, restitution=0.0):
    path = f"/World/PhysicsMaterials/{name}"
    m = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(restitution)
    return m


def bind_physics(prim, pmat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(pmat, UsdShade.Tokens.weakerThanDescendants, "physics")


def cube(stage, path, size, pos=(0, 0, 0), R=None, mat=None, collide=False, visual=True):
    """A box. Colliders get a parent Xform for the pose and a scaled child Cube,
    because PhysX mis-sizes a Cube collider whose translate and scale sit on one prim."""
    if collide:
        x = UsdGeom.Xform.Define(stage, path)
        set_pose(x.GetPrim(), pos, R)
        c = UsdGeom.Cube.Define(stage, path + "/shape")
        c.CreateSizeAttr(1.0)
        UsdGeom.Xformable(c.GetPrim()).AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(_v3(size))
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    else:
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr(1.0)
        set_pose(c.GetPrim(), pos, R, size)
    if mat is not None:
        bind(c.GetPrim(), mat)
    if not visual:
        c.CreatePurposeAttr("guide")
    return c


def cylinder(stage, path, r, h, axis="Z", pos=(0, 0, 0), R=None, mat=None, collide=False, visual=True):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(float(r))
    c.CreateHeightAttr(float(h))
    c.CreateAxisAttr(axis)
    set_pose(c.GetPrim(), pos, R)
    if mat is not None:
        bind(c.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    if not visual:
        c.CreatePurposeAttr("guide")
    return c


def mesh(stage, path, pts, tris, mat=None, pos=(0, 0, 0), R=None, uvs=None):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in pts]))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(tris)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray([int(i) for i in np.asarray(tris).flatten()]))
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDoubleSidedAttr(True)
    if uvs is not None:
        pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                  UsdGeom.Tokens.vertex)
        pv.Set(Vt.Vec2fArray([Gf.Vec2f(float(u), float(v)) for u, v in uvs]))
    set_pose(m.GetPrim(), pos, R)
    if mat is not None:
        bind(m.GetPrim(), mat)
    return m


def textured_box(stage, path, size, pos, mat, uv_per_m=1.0, top_only_uv=False):
    """Box as a mesh with planar UVs (so a texture can be tiled in metres)."""
    sx, sy, sz = (s / 2 for s in size)
    faces = [  # (normal axis, sign) -> 4 corners
        [(-sx, -sy, sz), (sx, -sy, sz), (sx, sy, sz), (-sx, sy, sz)],      # top
        [(-sx, sy, -sz), (sx, sy, -sz), (sx, -sy, -sz), (-sx, -sy, -sz)],  # bottom
        [(sx, -sy, -sz), (sx, sy, -sz), (sx, sy, sz), (sx, -sy, sz)],      # +x
        [(-sx, sy, -sz), (-sx, -sy, -sz), (-sx, -sy, sz), (-sx, sy, sz)],  # -x
        [(sx, sy, -sz), (-sx, sy, -sz), (-sx, sy, sz), (sx, sy, sz)],      # +y
        [(-sx, -sy, -sz), (sx, -sy, -sz), (sx, -sy, sz), (-sx, -sy, sz)],  # -y
    ]
    pts, tris, uvs = [], [], []
    for f, quad in enumerate(faces):
        base = len(pts)
        for (x, y, z) in quad:
            pts.append((x, y, z))
            if f < 2:
                uvs.append((x * uv_per_m, y * uv_per_m))
            elif f < 4:
                uvs.append((y * uv_per_m, z * uv_per_m))
            else:
                uvs.append((x * uv_per_m, z * uv_per_m))
        tris += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
    return mesh(stage, path, np.array(pts), np.array(tris), mat, pos, uvs=uvs)


def look_at(eye, target, up=(0, 0, 1)):
    eye, target, up = (np.asarray(v, float) for v in (eye, target, up))
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    z = -fwd
    x = np.cross(up, z)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([0.0, -1.0, 0.0]) if fwd[2] < 0 else np.array([0.0, 1.0, 0.0])
        x = np.cross(np.array([1.0, 0, 0]), z) if abs(z[0]) < 0.9 else x
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def camera(stage, path, eye, target, focal_mm=18.0, up=(0, 0, 1)):
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(float(focal_mm))
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * 3 / 4)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.005, 50.0))
    set_pose(cam.GetPrim(), eye, look_at(eye, target, up))
    return cam


# ---- the workcell ---------------------------------------------------------------------------------
def build_room(stage, M):
    UsdGeom.Xform.Define(stage, "/World/Room")
    floor_z = TABLE["top"] - TABLE["height"]
    textured_box(stage, "/World/Room/floor", (10, 10, 0.02), (0.3, 0, floor_z - 0.01),
                 M.get("concrete", texture="concrete", rough=0.8), uv_per_m=0.35)
    wall = M.get("wall", color=(0.80, 0.80, 0.78), rough=0.9)
    cube(stage, "/World/Room/wall_back", (0.1, 8, 3.2), (-2.2, 0, floor_z + 1.6), mat=wall)
    cube(stage, "/World/Room/wall_left", (8, 0.1, 3.2), (0.5, 3.0, floor_z + 1.6), mat=wall)
    cube(stage, "/World/Room/wall_right", (8, 0.1, 3.2), (0.5, -3.0, floor_z + 1.6), mat=wall)
    cube(stage, "/World/Room/wall_front", (0.1, 8, 3.2), (3.6, 0, floor_z + 1.6), mat=wall)
    # A pegboard behind the bench and a shelf, so the background is not empty.
    peg = M.get("pegboard", color=(0.62, 0.53, 0.40), rough=0.85)
    cube(stage, "/World/Room/pegboard", (0.02, 1.6, 0.8), (-2.14, 0.4, TABLE["top"] + 0.65), mat=peg)
    metal = M.get("steel_dark", color=(0.18, 0.19, 0.2), rough=0.45, metal=0.6)
    for i, (y, z, w, h) in enumerate([(0.0, 0.55, 0.30, 0.02), (0.6, 0.75, 0.18, 0.12), (0.9, 0.45, 0.25, 0.04)]):
        cube(stage, f"/World/Room/tool_{i}", (0.03, w, h), (-2.11, y, TABLE["top"] + z), mat=metal)


def build_bench(stage, M):
    UsdGeom.Xform.Define(stage, "/World/Bench")
    t = TABLE
    size = (t["x1"] - t["x0"], t["y1"] - t["y0"], t["thick"])
    centre = ((t["x0"] + t["x1"]) / 2, (t["y0"] + t["y1"]) / 2, t["top"] - t["thick"] / 2)
    top = textured_box(stage, "/World/Bench/top", size, centre, M.get("oak", texture="wood", rough=0.55),
                       uv_per_m=0.8)
    UsdPhysics.CollisionAPI.Apply(top.GetPrim())
    alu = M.get("aluminium", color=(0.72, 0.73, 0.75), rough=0.35, metal=0.9)
    leg_h = t["height"] - t["thick"]
    for i, (x, y) in enumerate([(t["x0"] + 0.05, t["y0"] + 0.05), (t["x1"] - 0.05, t["y0"] + 0.05),
                                (t["x0"] + 0.05, t["y1"] - 0.05), (t["x1"] - 0.05, t["y1"] - 0.05)]):
        cube(stage, f"/World/Bench/leg_{i}", (0.045, 0.045, leg_h), (x, y, t["top"] - t["thick"] - leg_h / 2), mat=alu)
    for i, y in enumerate([t["y0"] + 0.05, t["y1"] - 0.05]):
        cube(stage, f"/World/Bench/rail_{i}", (size[0] - 0.1, 0.03, 0.045),
             (centre[0], y, t["top"] - t["thick"] - 0.0225), mat=alu)
    mat = textured_box(stage, "/World/Bench/esd_mat", (2 * MAT["hx"], 2 * MAT["hy"], MAT["t"]),
                       (MAT["cx"], MAT["cy"], MAT["t"] / 2), M.get("esd", texture="esd", rough=0.75), uv_per_m=1.5)
    UsdPhysics.CollisionAPI.Apply(mat.GetPrim())


def set_hinge_drive(stage, target, stiffness, damping):
    drive = UsdPhysics.DriveAPI.Apply(stage.GetPrimAtPath(HINGE_PATH), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateTargetPositionAttr().Set(float(target))
    drive.CreateStiffnessAttr().Set(float(stiffness))
    drive.CreateDampingAttr().Set(float(damping))
    drive.CreateMaxForceAttr().Set(50.0)


def build_flip_fixture(stage, M, base, movable=True):
    """Cradle (rigid body = the chassis prim) under the plate, its foot to the hinge on the right,
    the lever on the hinge, the static hinge knuckles on the mat, and the revolute joint.
    movable=False (setup "upright"): the same holder, already turned up and fixed, without the lever."""
    blue = M.get("anodised_blue", color=(0.12, 0.25, 0.55), rough=0.35, metal=0.7)
    orange = M.get("handle_orange", color=(0.95, 0.38, 0.05), rough=0.4)
    steel = M.get("steel", color=(0.72, 0.73, 0.75), rough=0.3, metal=1.0)
    prim = stage.GetPrimAtPath(base)
    if movable:
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(CRADLE_MASS)
    sx, sy, sz = STAND_SIZE
    z_floor = -PLATE_T - sz                            # chassis-frame z of the mat under the cradle
    cube(stage, base + "/cradle_riser", (sx, sy, sz), (0, 0, -PLATE_T - sz / 2), mat=blue, collide=True)
    hy, hz = HINGE_YZ
    foot_y0, foot_y1 = hy - 0.004, -sy / 2
    foot_z0, foot_z1 = z_floor + 0.003, hz + 0.008
    cube(stage, base + "/cradle_foot", (sx, foot_y1 - foot_y0, foot_z1 - foot_z0),
         (0, (foot_y0 + foot_y1) / 2, (foot_z0 + foot_z1) / 2), mat=blue, collide=True)
    # Static hinge knuckles on the mat, either side of the cradle foot, and the pin.
    hx, hy_w, hz_w = HINGE_POS
    for s_ in (1, -1):
        h = hz_w + 0.007 - MAT_TOP
        cube(stage, f"/World/Kit/hinge_knuckle_{'p' if s_ > 0 else 'n'}", (0.016, 0.018, h),
             (hx + s_ * (sx / 2 + 0.012), hy_w, MAT_TOP + h / 2), mat=steel, collide=True)
    cylinder(stage, "/World/Kit/hinge_pin", 0.003, sx + 0.044, "X", (hx, hy_w, hz_w), mat=steel)
    if not movable:
        return
    # Lever: a bar standing on the foot right above the hinge, with a knob on top.
    a, ytop = HANDLE["half"], HANDLE["top"]
    bar_z0 = foot_z1
    cube(stage, base + "/handle_bar", (2 * a, 2 * a, ytop - bar_z0), (0, HANDLE["y"], (bar_z0 + ytop) / 2),
         mat=orange, collide=True)
    knob = UsdGeom.Sphere.Define(stage, base + "/handle_knob")
    knob.CreateRadiusAttr(HANDLE["knob_r"])
    set_pose(knob.GetPrim(), (0, HANDLE["y"], ytop))
    bind(knob.GetPrim(), orange)
    UsdPhysics.CollisionAPI.Apply(knob.GetPrim())
    j = UsdPhysics.RevoluteJoint.Define(stage, HINGE_PATH)
    j.CreateBody1Rel().SetTargets([Sdf.Path(base)])
    j.CreateAxisAttr("X")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, HINGE_POS)))
    j.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, float(hy), float(hz)))
    j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateLowerLimitAttr(-1.0)
    j.CreateUpperLimitAttr(FLIP_DEG)
    set_hinge_drive(stage, **HOLD_DRIVE)


def build_stand_and_chassis(stage, M, setup="flat"):
    UsdGeom.Xform.Define(stage, "/World/Kit")
    sx, sy, sz = STAND_SIZE
    if setup == "flat":
        cube(stage, "/World/Kit/stand", (sx, sy, sz), (STAND_XY[0], STAND_XY[1], MAT_TOP + sz / 2),
             mat=M.get("anodised_blue", color=(0.12, 0.25, 0.55), rough=0.35, metal=0.7), collide=True)
    ch = UsdGeom.Xform.Define(stage, CHASSIS_PATH)
    if setup == "upright":
        set_pose(ch.GetPrim(), *chassis_pose(FLIP_DEG))
    else:
        set_pose(ch.GetPrim(), CHASSIS_POS)
    base = CHASSIS_PATH
    pts, tris = meshes.rounded_rect(PLATE_HALF[0], PLATE_HALF[1], PLATE_CORNER_R, -PLATE_T, 0.0)
    mesh(stage, base + "/plate", pts, tris, M.get("acrylic_black", color=(0.02, 0.02, 0.025), rough=0.18,
                                                  clearcoat=0.6))
    cube(stage, base + "/plate_collision", (2 * PLATE_HALF[0], 2 * PLATE_HALF[1], PLATE_T), (0, 0, -PLATE_T / 2),
         collide=True, visual=False)
    yellow = M.get("tt_yellow", color=(0.95, 0.72, 0.05), rough=0.45)
    can = M.get("motor_can", color=(0.78, 0.78, 0.8), rough=0.25, metal=1.0)
    white = M.get("shaft_white", color=(0.93, 0.93, 0.9), rough=0.4)
    brass = M.get("brass", color=(0.85, 0.66, 0.32), rough=0.3, metal=1.0)
    gx, gy, gz = MOTOR_GEARBOX
    for sxn in (1, -1):
        for syn in (1, -1):
            tag = ("f" if sxn > 0 else "r") + ("l" if syn > 0 else "r")
            cy = syn * (SHAFT_Y0 - gy / 2)
            cz = -PLATE_T - gz / 2
            cube(stage, f"{base}/motor_{tag}", (gx, gy, gz), (sxn * MOTOR_X, cy, cz), mat=yellow, collide=True)
            # Motor can points towards the middle of the car.
            cx_can = sxn * (MOTOR_X - gx / 2 - MOTOR_CAN_L / 2)
            cylinder(stage, f"{base}/can_{tag}", MOTOR_CAN_R, MOTOR_CAN_L, "X", (cx_can, cy, AXLE_Z), mat=can)
            for k, dz in enumerate((0.004, -0.004)):
                cube(stage, f"{base}/term_{tag}_{k}", (0.002, 0.003, 0.004),
                     (sxn * (MOTOR_X - gx / 2 - MOTOR_CAN_L - 0.001), cy, AXLE_Z + dz), mat=brass)
            # White D-shaft, visual only so a wheel can slide onto it.
            cylinder(stage, f"{base}/shaft_{tag}", 0.0027, SHAFT_LEN + 0.004, "Y",
                     (sxn * MOTOR_X, syn * (SHAFT_Y0 + SHAFT_LEN / 2 - 0.002), AXLE_Z), mat=white)
            cylinder(stage, f"{base}/shaft_boss_{tag}", 0.0045, 0.003, "Y",
                     (sxn * MOTOR_X, syn * (SHAFT_Y0 + 0.0015), AXLE_Z), mat=yellow)
            if setup in ("flip", "upright"):
                # Alignment marks for fitting a wheel from above: a red line through the shaft's centre on
                # the gearbox's outer end face and on its underside (the two faces the close-ups see once
                # the car is on its side), and a red ring round the shaft on the face the wheel sits on.
                red = M.get("mark_red", color=(0.86, 0.06, 0.05), rough=0.5)
                t_, w_ = 0.0006, 0.0025
                cube(stage, f"{base}/mark_end_{tag}", (t_, gy, w_),
                     (sxn * (MOTOR_X + gx / 2 + t_ / 2), cy, AXLE_Z), mat=red)
                cube(stage, f"{base}/mark_under_{tag}", (w_, gy, t_),
                     (sxn * MOTOR_X, cy, -PLATE_T - gz - t_ / 2), mat=red)
                cylinder(stage, f"{base}/mark_ring_{tag}", 0.0075, 0.0006, "Y",
                         (sxn * MOTOR_X, syn * (SHAFT_Y0 + 0.0003), AXLE_Z), mat=red)
    # Brass standoffs at the controller corners, and silkscreen outlines.
    ctl = PART_BY_NAME["controller"].target_xyz
    for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        cylinder(stage, f"{base}/standoff_{i}", 0.0025, 0.002, "Z",
                 (ctl[0] + dx * (CONTROLLER_SIZE[0] / 2 + 0.004), dy * (CONTROLLER_SIZE[1] / 2 + 0.004), 0.001), mat=brass)
    silk = M.get("silkscreen", color=(0.95, 0.95, 0.93), rough=0.6)
    for name, size, margin in [("battery", BATTERY_SIZE, 0.004), ("controller", CONTROLLER_SIZE, 0.003),
                               ("sensor", SENSOR_BASE, 0.003)]:
        tx, ty, _ = PART_BY_NAME[name].target_xyz
        hx, hy = size[0] / 2 + margin, size[1] / 2 + margin
        w, h = 0.0015, 0.0004
        for k, (px, py, lx, ly) in enumerate([(tx, ty + hy, 2 * hx, w), (tx, ty - hy, 2 * hx, w),
                                              (tx + hx, ty, w, 2 * hy), (tx - hx, ty, w, 2 * hy)]):
            cube(stage, f"{base}/silk_{name}_{k}", (lx, ly, h), (px, py, h / 2), mat=silk)
        if name in ("controller", "sensor"):   # arrow towards the front
            ax = tx + (0.0 if name == "controller" else -0.004)
            cube(stage, f"{base}/silk_{name}_arrow", (0.016 if name == "controller" else 0.010, 0.0015, h),
                 (ax, ty, h / 2), mat=silk)
            for s in (1, -1):
                cube(stage, f"{base}/silk_{name}_head{'p' if s > 0 else 'n'}", (0.007, 0.0015, h),
                     (ax + 0.006, ty + s * 0.0022, h / 2), rotz(-s * math.radians(40)), mat=silk)
    # A big front arrow on the plate so the car's front is obvious from any camera.
    cube(stage, f"{base}/silk_front", (0.028, 0.002, 0.0004), (-0.004 + 0.0, 0.040, 0.0002), mat=silk)
    for s in (1, -1):
        cube(stage, f"{base}/silk_front_head{'p' if s > 0 else 'n'}", (0.010, 0.002, 0.0004), (0.0060, 0.040 + s * 0.0032, 0.0002),
             rotz(-s * math.radians(40)), mat=silk)
    if setup in ("flip", "upright"):
        build_flip_fixture(stage, M, base, movable=setup == "flip")


def build_posts(stage, M):
    """Posts the flat wheels lie on (setup "flip")."""
    UsdGeom.Xform.Define(stage, "/World/Posts")
    grey = M.get("rack_grey", color=(0.25, 0.26, 0.28), rough=0.5, metal=0.3)
    for i in range(4):
        c = post_spot(i)
        cylinder(stage, f"/World/Posts/post_{i}", POST["r"], POST["h"], "Z", (c[0], c[1], MAT_TOP + POST["h"] / 2),
                 mat=grey, collide=True)


def build_rack(stage, M):
    UsdGeom.Xform.Define(stage, "/World/Rack")
    grey = M.get("rack_grey", color=(0.25, 0.26, 0.28), rough=0.5, metal=0.3)
    length = RACK["pitch"] * 4
    cx = RACK["x0"] + 1.5 * RACK["pitch"]
    cube(stage, "/World/Rack/base", (length + 0.02, 0.07, RACK["base_t"]), (cx, RACK["y"], MAT_TOP + RACK["base_t"] / 2),
         mat=grey, collide=True)
    for s in (1, -1):  # low side rails keep the wheels upright
        cube(stage, f"/World/Rack/rail_{'p' if s > 0 else 'n'}", (length + 0.02, 0.004, 0.014),
             (cx, RACK["y"] + s * (WHEEL_HALF_W + 0.0035 + 0.002), RACK_TOP + 0.007), mat=grey, collide=True)
    for i in range(4):
        x = RACK["x0"] + i * RACK["pitch"]
        for s in (1, -1):  # chocks stop the wheel rolling
            cube(stage, f"/World/Rack/chock_{i}_{'p' if s > 0 else 'n'}", (0.008, 0.03, 0.012), (x + s * 0.031, RACK["y"], RACK_TOP + 0.006),
                 mat=grey, collide=True)


def build_tray(stage, M):
    UsdGeom.Xform.Define(stage, "/World/Tray")
    blue = M.get("tray_blue", color=(0.10, 0.32, 0.62), rough=0.55)
    t = TRAY
    cube(stage, "/World/Tray/base", (2 * t["hx"], 2 * t["hy"], t["base_t"]), (t["cx"], t["cy"], MAT_TOP + t["base_t"] / 2),
         mat=blue, collide=True)
    zc = TRAY_TOP + t["wall_h"] / 2
    for k, (x, y, sx, sy) in enumerate([(t["cx"], t["cy"] + t["hy"], 2 * t["hx"], t["wall_t"]),
                                        (t["cx"], t["cy"] - t["hy"], 2 * t["hx"], t["wall_t"]),
                                        (t["cx"] + t["hx"], t["cy"], t["wall_t"], 2 * t["hy"]),
                                        (t["cx"] - t["hx"], t["cy"], t["wall_t"], 2 * t["hy"])]):
        cube(stage, f"/World/Tray/wall_{k}", (sx, sy, t["wall_h"]), (x, y, zc), mat=blue, collide=True)


# ---- parts (rigid bodies) --------------------------------------------------------------------------
def _rigid(stage, path, pos, R, mass):
    x = UsdGeom.Xform.Define(stage, path)
    set_pose(x.GetPrim(), pos, R)
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    UsdPhysics.MassAPI.Apply(x.GetPrim()).CreateMassAttr(float(mass))
    return path


def build_wheel(stage, M, name, pos, R, pm):
    p = _rigid(stage, f"{PARTS_ROOT}/{name}", pos, R, 0.030)
    col = cylinder(stage, p + "/collision", WHEEL_R, 2 * WHEEL_HALF_W, "Y", collide=True, visual=False)
    bind_physics(col.GetPrim(), pm["rubber"])
    pts, tris = meshes.tyre(WHEEL_R, WHEEL_HALF_W, HUB_R + 0.0005)
    mesh(stage, p + "/tyre", pts, tris, M.get("rubber", color=(0.035, 0.035, 0.04), rough=0.85))
    pts, tris = meshes.hub(HUB_R + 0.001, WHEEL_HALF_W * 0.92)
    mesh(stage, p + "/hub", pts, tris, M.get("hub_yellow", color=(0.96, 0.78, 0.08), rough=0.4))


def build_battery(stage, M, pos, R, pm):
    p = _rigid(stage, f"{PARTS_ROOT}/battery", pos, R, 0.10)
    bx, by, bz = BATTERY_SIZE
    col = cube(stage, p + "/collision", BATTERY_SIZE, collide=True, visual=False)
    bind_physics(col.GetPrim(), pm["plastic"])
    black = M.get("holder_black", color=(0.04, 0.04, 0.045), rough=0.6)
    cube(stage, p + "/floor", (bx, by, 0.003), (0, 0, -bz / 2 + 0.0015), mat=black)
    for s in (1, -1):
        cube(stage, p + f"/side_{'p' if s > 0 else 'n'}", (bx, 0.002, bz * 0.62), (0, s * (by / 2 - 0.001), -bz / 2 + bz * 0.31), mat=black)
        cube(stage, p + f"/end_{'p' if s > 0 else 'n'}", (0.003, by, bz * 0.85), (s * (bx / 2 - 0.0015), 0, -bz / 2 + bz * 0.425), mat=black)
    for i, (y, wrap) in enumerate([(0.0095, (0.10, 0.35, 0.75)), (-0.0095, (0.10, 0.55, 0.30))]):
        cylinder(stage, p + f"/cell_{i}", 0.009, 0.065, "X", (0, y, -bz / 2 + 0.003 + 0.009),
                 mat=M.get(f"cell_wrap_{i}", color=wrap, rough=0.3, clearcoat=0.5))
        cylinder(stage, p + f"/cell_cap_{i}", 0.004, 0.002, "X", (0.0335, y, -bz / 2 + 0.012),
                 mat=M.get("nickel", color=(0.8, 0.8, 0.82), rough=0.2, metal=1.0))
    for i, (y, c) in enumerate([(0.006, (0.8, 0.05, 0.05)), (-0.006, (0.05, 0.05, 0.05))]):
        cylinder(stage, p + f"/wire_{i}", 0.0012, 0.03, "X", (-bx / 2 - 0.012, y, -bz / 2 + 0.006),
                 mat=M.get(f"wire_{i}", color=c, rough=0.4))


def build_controller(stage, M, pos, R, pm):
    p = _rigid(stage, f"{PARTS_ROOT}/controller", pos, R, 0.045)
    cx, cy, cz = CONTROLLER_SIZE
    col = cube(stage, p + "/collision", CONTROLLER_SIZE, collide=True, visual=False)
    bind_physics(col.GetPrim(), pm["plastic"])
    z0 = -cz / 2
    cube(stage, p + "/base", (cx, cy, 0.003), (0, 0, z0 + 0.0015),
         mat=M.get("acrylic_smoke", color=(0.08, 0.08, 0.09), rough=0.2, clearcoat=0.5))
    brass = M.get("brass", color=(0.85, 0.66, 0.32), rough=0.3, metal=1.0)
    for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        cylinder(stage, p + f"/post_{i}", 0.0022, 0.008, "Z", (dx * (cx / 2 - 0.005), dy * (cy / 2 - 0.005), z0 + 0.007),
                 mat=brass)
    zb = z0 + 0.0115
    pcb_pts = np.array([(-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0)], float) * [0.0343, 0.0267, 0]
    mesh(stage, p + "/pcb_top", pcb_pts + [0, 0, zb + 0.0016], np.array([(0, 1, 2), (0, 2, 3)]),
         M.get("pcb_green", texture="pcb_green", rough=0.45), uvs=[(0, 0), (1, 0), (1, 1), (0, 1)])
    cube(stage, p + "/pcb", (0.0686, 0.0534, 0.0016), (0, 0, zb + 0.0008),
         mat=M.get("pcb_edge", color=(0.07, 0.3, 0.16), rough=0.5))
    dark = M.get("ic_black", color=(0.03, 0.03, 0.035), rough=0.4)
    cube(stage, p + "/mcu", (0.012, 0.012, 0.0015), (0.006, 0.002, zb + 0.0024), rotz(math.radians(45)), mat=dark)
    cube(stage, p + "/driver", (0.015, 0.009, 0.003), (0.018, -0.014, zb + 0.003), mat=dark)
    cube(stage, p + "/usb", (0.016, 0.012, 0.011), (-0.0343 + 0.006, 0.012, zb + 0.0016 + 0.0055),
         mat=M.get("nickel", color=(0.8, 0.8, 0.82), rough=0.2, metal=1.0))
    cube(stage, p + "/dc_jack", (0.014, 0.009, 0.011), (-0.0343 + 0.006, -0.016, zb + 0.0016 + 0.0055), mat=dark)
    for s in (1, -1):
        cube(stage, p + f"/header_{'p' if s > 0 else 'n'}", (0.050, 0.0025, 0.0085), (0.004, s * 0.0245, zb + 0.0016 + 0.00425), mat=dark)
    cube(stage, p + "/terminal", (0.010, 0.015, 0.009), (0.027, 0.012, zb + 0.0016 + 0.0045),
         mat=M.get("terminal_blue", color=(0.1, 0.35, 0.85), rough=0.4))
    cube(stage, p + "/led", (0.002, 0.0012, 0.0008), (-0.010, -0.004, zb + 0.002),
         mat=M.get("led_green", color=(0.1, 0.9, 0.2), rough=0.3, emissive=(0.0, 0.0, 0.0)))


def build_sensor(stage, M, pos, R, pm):
    p = _rigid(stage, f"{PARTS_ROOT}/sensor", pos, R, 0.018)
    bx, by, bz = SENSOR_BASE
    black = M.get("bracket_black", color=(0.04, 0.04, 0.045), rough=0.55)
    c1 = cube(stage, p + "/collision_base", SENSOR_BASE, collide=True, visual=False)
    board_x = -bx / 2 + 0.006
    c2 = cube(stage, p + "/collision_board", (0.004, SENSOR_BOARD[1], SENSOR_BOARD[2]),
              (board_x, 0, bz / 2 + SENSOR_BOARD[2] / 2), collide=True, visual=False)
    for c in (c1, c2):
        bind_physics(c.GetPrim(), pm["plastic"])
    cube(stage, p + "/base", SENSOR_BASE, mat=black)
    cube(stage, p + "/upright", (0.003, 0.03, 0.016), (board_x - 0.0035, 0, bz / 2 + 0.008), mat=black)
    pts = np.array([(0, -1, -1), (0, 1, -1), (0, 1, 1), (0, -1, 1)], float) * [0, 0.0225, 0.010]
    mesh(stage, p + "/board_face", pts + [board_x + 0.0009, 0, bz / 2 + 0.010], np.array([(0, 1, 2), (0, 2, 3)]),
         M.get("pcb_blue", texture="pcb_blue", rough=0.45), uvs=[(0, 0), (1, 0), (1, 1), (0, 1)])
    cube(stage, p + "/board", SENSOR_BOARD, (board_x, 0, bz / 2 + SENSOR_BOARD[2] / 2),
         mat=M.get("pcb_blue_edge", color=(0.08, 0.25, 0.6), rough=0.5))
    silver = M.get("transducer", color=(0.82, 0.82, 0.84), rough=0.35, metal=1.0)
    mesh_mat = M.get("transducer_mesh", color=(0.2, 0.2, 0.22), rough=0.8)
    for s in (1, -1):
        y = s * 0.013
        cylinder(stage, p + f"/eye_{'p' if s > 0 else 'n'}", SENSOR_EYE_R, SENSOR_EYE_L, "X",
                 (board_x + 0.0008 + SENSOR_EYE_L / 2, y, bz / 2 + 0.010), mat=silver)
        cylinder(stage, p + f"/eye_mesh_{'p' if s > 0 else 'n'}", SENSOR_EYE_R * 0.85, 0.0006, "X",
                 (board_x + 0.0008 + SENSOR_EYE_L + 0.0003, y, bz / 2 + 0.010), mat=mesh_mat)
    cube(stage, p + "/crystal", (0.003, 0.008, 0.003), (board_x + 0.002, 0, bz / 2 + 0.0185), mat=silver)


def build_parts(stage, M, start: dict):
    UsdGeom.Scope.Define(stage, PARTS_ROOT)
    UsdGeom.Scope.Define(stage, "/World/PhysicsMaterials")
    pm = {"rubber": physics_material(stage, "rubber", 1.1, 1.0),
          "plastic": physics_material(stage, "plastic", 0.8, 0.7)}
    for name, (pos, R) in start.items():
        if name.startswith("wheel"):
            build_wheel(stage, M, name, pos, R, pm)
        elif name == "battery":
            build_battery(stage, M, pos, R, pm)
        elif name == "controller":
            build_controller(stage, M, pos, R, pm)
        elif name == "sensor":
            build_sensor(stage, M, pos, R, pm)
    return pm


# Setups "flip" / "upright": two close-ups of the front-left shaft, level with the motor and at right
# angles to each other, so that a wheel being lowered onto the shaft can be lined up in both directions.
# They sit low and near, which keeps the hand (above the wheel) out of the picture: from above, the
# wheel itself hides the shaft, and the arm hides the car.
SEAT_CAM = dict(dist=0.17, rise=0.062, focal_mm=24.0)    # about 20 degrees down: the motor's top face shows


def seat_target():
    """World point the close-ups look at: just above the front-left motor of the upright car."""
    p, R = chassis_pose(FLIP_DEG)
    return p + R @ np.array([PART_BY_NAME["wheel_fl"].target_xyz[0], SHAFT_Y0 + 0.006, AXLE_Z])


def build_cameras(stage, setup="flat"):
    UsdGeom.Xform.Define(stage, "/World/Cameras")
    # Over the robot's right shoulder: image left is the robot's left, and the arm does not hide the chassis.
    camera(stage, CAMERA_PATHS["scene"], (-0.30, -0.70, 0.80), (CHASSIS_POS[0], 0.0, 0.05), focal_mm=18.0)
    if setup in ("flip", "upright"):
        t = seat_target()
        d, up = SEAT_CAM["dist"], SEAT_CAM["rise"]
        # FRONT: from in front of the car, looking back along -x (image right = the robot's left).
        camera(stage, CAMERA_PATHS["side"], t + np.array([d, 0.0, up]), t, focal_mm=SEAT_CAM["focal_mm"])
        # LEFT: from the robot's left, looking along -y (image left = forward). Replaces TOP, which the
        # arm covers while it works on the upright car.
        camera(stage, CAMERA_PATHS["top"], t + np.array([0.0, d, up]), t, focal_mm=SEAT_CAM["focal_mm"])
    else:
        # Front-left, low: the left wheels, shafts and plate edge, clear of the wheel rack.
        camera(stage, CAMERA_PATHS["side"], (0.92, 0.50, 0.17), (CHASSIS_POS[0], 0.02, 0.06), focal_mm=22.0)
        camera(stage, CAMERA_PATHS["top"], (0.47, 0.0, 1.15), (0.47, 0.0, 0.0), focal_mm=13.0, up=(1, 0, 0))


def build_lights(stage, hdri: str | None = None):
    UsdGeom.Xform.Define(stage, "/World/Lights")
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/dome")
    dome.CreateIntensityAttr(700.0)
    if hdri:
        dome.CreateTextureFileAttr(hdri)
        dome.CreateTextureFormatAttr("latlong")
    else:
        dome.CreateColorAttr(Gf.Vec3f(0.92, 0.94, 1.0))
    soft = UsdLux.RectLight.Define(stage, "/World/Lights/softbox")
    soft.CreateWidthAttr(1.4)
    soft.CreateHeightAttr(0.9)
    soft.CreateIntensityAttr(9000.0)
    soft.CreateColorAttr(Gf.Vec3f(1.0, 0.97, 0.92))
    set_pose(soft.GetPrim(), (0.45, 0.0, 1.7))         # RectLight emits along -z: pointing down
    key = UsdLux.DistantLight.Define(stage, "/World/Lights/key")
    key.CreateIntensityAttr(1800.0)
    key.CreateAngleAttr(2.5)
    set_pose(key.GetPrim(), (0, 0, 3), rotz(math.radians(-35)) @ rotx(math.radians(40)))


def build_workcell(stage, textures: dict, start: dict, hdri: str | None = None, setup: str = "flat"):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, ROOT)
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    M = Materials(stage, textures)
    build_room(stage, M)
    build_bench(stage, M)
    build_stand_and_chassis(stage, M, setup)
    if setup in ("flip", "upright"):
        build_posts(stage, M)
    else:
        build_rack(stage, M)
    if setup == "flat":       # with the car on its side the tray is not needed (and would be under the lever)
        build_tray(stage, M)
    build_parts(stage, M, start)
    build_cameras(stage, setup)
    build_lights(stage, hdri)
    return M
