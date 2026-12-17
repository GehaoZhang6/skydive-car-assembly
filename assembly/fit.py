"""Does a part sit where it belongs on the chassis? Pure pose math, no simulator."""
from __future__ import annotations

import math

import numpy as np

from .parts import PartSpec


def rotz(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def check_fit(spec: PartSpec, part_pos, part_R, chassis_pos, chassis_R) -> dict:
    """Pose errors of a part against its target, in the chassis frame.

    Returns {"ok": bool, "dx","dy","dz" (m), "angle_deg"}; angle is the axis error for
    wheels (spin about the axle is free) and the yaw error for the other parts.
    """
    p = chassis_R.T @ (np.asarray(part_pos, float) - np.asarray(chassis_pos, float))
    R = chassis_R.T @ np.asarray(part_R, float)
    d = p - np.asarray(spec.target_xyz, float)
    if spec.kind == "wheel":
        axle = R[:, 1]                       # wheel frame: axle along local y
        angle = math.degrees(math.acos(min(1.0, abs(float(axle[1])))))
        tilt = 0.0
    else:
        up = R[:, 2]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(up[2])))))
        yaw = math.atan2(R[1, 0], R[0, 0]) - math.radians(spec.target_yaw_deg)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        if spec.flip_ok:
            yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
        angle = abs(math.degrees(yaw))
    ok = (max(abs(d[0]), abs(d[1]), abs(d[2])) <= spec.pos_tol
          and angle <= spec.yaw_tol_deg and tilt <= 12.0)
    return {"ok": bool(ok), "dx": round(float(d[0]), 4), "dy": round(float(d[1]), 4),
            "dz": round(float(d[2]), 4), "angle_deg": round(angle, 1), "tilt_deg": round(tilt, 1)}


def snapped_pose(spec: PartSpec, part_R, chassis_pos, chassis_R):
    """The exact world pose a part takes when it clicks in.

    Wheels keep their spin about the axle; other parts are squared to the target yaw
    (or the flipped yaw, whichever is closer).
    """
    t = np.asarray(chassis_pos, float) + chassis_R @ np.asarray(spec.target_xyz, float)
    R_local = chassis_R.T @ np.asarray(part_R, float)
    if spec.kind == "wheel":
        axle = R_local[:, 1]
        sign = 1.0 if axle[1] >= 0 else -1.0
        # Spin angle about the axle, read from the part's local x axis.
        x = R_local[:, 0]
        spin = math.atan2(-x[2], x[0]) if sign > 0 else math.atan2(x[2], -x[0])
        c, s = math.cos(spin), math.sin(spin)
        Ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        R_t = Ry if sign > 0 else rotz(math.pi) @ Ry
    else:
        yaw = math.atan2(R_local[1, 0], R_local[0, 0])
        target = math.radians(spec.target_yaw_deg)
        options = [target, target + math.pi] if spec.flip_ok else [target]
        best = min(options, key=lambda o: abs(math.atan2(math.sin(yaw - o), math.cos(yaw - o))))
        R_t = rotz(best)
    return t, chassis_R @ R_t
