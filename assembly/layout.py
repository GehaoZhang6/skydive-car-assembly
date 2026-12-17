"""Where things are on the workbench (robot base frame = world frame, table top at z = 0)."""
from __future__ import annotations

import math

import numpy as np

from .parts import (BATTERY_SIZE, CONTROLLER_SIZE, PLATE_T, SENSOR_BASE, STAND_SIZE, WHEEL_HALF_W,
                    WHEEL_R)

TABLE = dict(x0=-0.40, x1=1.10, y0=-0.70, y1=0.70, top=0.0, thick=0.04, height=0.76)
MAT = dict(cx=0.50, cy=0.0, hx=0.33, hy=0.56, t=0.002)       # ESD mat on the bench
MAT_TOP = MAT["t"]

STAND_XY = (0.50, 0.0)
CHASSIS_POS = np.array([STAND_XY[0], STAND_XY[1], MAT_TOP + STAND_SIZE[2] + PLATE_T])
CHASSIS_YAW = 0.0

# Wheel rack on the robot's left (+y): wheels upright, axle along y, in a row along x.
RACK = dict(x0=0.33, pitch=0.085, y=0.30, base_t=0.006)
RACK_TOP = MAT_TOP + RACK["base_t"]

# Parts tray on the robot's right (-y).
# The Franka's fingers are ~29 mm thick and open to 80 mm, so each part keeps ~75 mm clear on both
# sides of its grasp line: the modules sit in one row along the tray's centre line.
TRAY = dict(cx=0.47, cy=-0.30, hx=0.17, hy=0.105, base_t=0.004, wall_h=0.014, wall_t=0.004)
TRAY_TOP = MAT_TOP + TRAY["base_t"]


# ---- turnover fixture (task flip_wheel) --------------------------------------------------------
# The chassis is clamped on a cradle (the stand block plus a foot) that turns about a hinge along x
# beside the car's right side. An orange lever stands straight up from the hinge; pushing it to the
# right turns the cradle; past TOGGLE_DEG an over-centre spring swings it on to 90 degrees, where it
# latches: the car then stands on its right side with its left side, and the left motor shafts,
# facing up, and the lever lies on the bench to the right.
# The lever sits right above the hinge so that, as it turns, its top moves sideways and slightly
# down: a lever beside the car's far side rises as fast as it moves and jams under the gripper's hand.
HINGE_YZ = (-0.090, -(STAND_SIZE[2] + PLATE_T) + 0.012)   # hinge axis in the chassis frame (y, z)
HINGE_POS = CHASSIS_POS + np.array([0.0, HINGE_YZ[0], HINGE_YZ[1]])   # world, 12 mm above the mat
FLIP_DEG = 90.0
TOGGLE_DEG = 20.0
LATCH_DEG = 88.0
# Lever on the cradle (chassis frame): a square bar at x = 0 standing on the hinge, `length` long
# measured from the hinge axis, with a knob on top.
HANDLE = dict(y=HINGE_YZ[0], half=0.005, length=0.19, knob_r=0.009)
HANDLE["top"] = HINGE_YZ[1] + HANDLE["length"]
# Flat wheels lie on posts on the robot's left.
POST = dict(x0=0.38, pitch=0.085, y=0.25, r=0.020, h=0.030)
POST_TOP = MAT_TOP + POST["h"]


def rotx(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rotz(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def chassis_pose(angle_deg: float = 0.0):
    """World pose (pos, R) of the chassis frame with the cradle turned by angle_deg about the hinge."""
    R = rotx(math.radians(angle_deg)) @ rotz(CHASSIS_YAW)
    return HINGE_POS + R @ (CHASSIS_POS - HINGE_POS), R


def post_spot(i: int):
    """Centre of a flat wheel lying on post i (0..3)."""
    return np.array([POST["x0"] + i * POST["pitch"], POST["y"], POST_TOP + WHEEL_HALF_W + 0.0005])


def rack_slot(i: int):
    """Centre of wheel slot i (0..3)."""
    return np.array([RACK["x0"] + i * RACK["pitch"], RACK["y"], RACK_TOP + WHEEL_R + 0.0005])


def start_poses(seed: int, part_names: list[str], setup: str = "flat") -> dict:
    """Initial (position, rotation matrix) of each part. Wheels stand in rack slots (setup "flat")
    or lie on posts with the axle vertical (setups "flip", "upright"); modules go in the tray."""
    rng = np.random.default_rng(seed)
    out = {}
    wheels = [p for p in part_names if p.startswith("wheel")]
    slots = rng.permutation(4)
    for k, name in enumerate(wheels):
        if setup in ("flip", "upright"):   # wheel frame: axle along local y, here turned to point up
            out[name] = (post_spot(int(slots[k])), rotz(float(rng.uniform(-math.pi, math.pi))) @ rotx(math.pi / 2))
        else:
            out[name] = (rack_slot(int(slots[k])), rotz(0.0))
    tray_spots = {"a": (-0.105, 0.0), "b": (0.0, 0.0), "c": (0.105, 0.0)}
    heights = {"battery": BATTERY_SIZE[2] / 2, "controller": CONTROLLER_SIZE[2] / 2,
               "sensor": SENSOR_BASE[2] / 2}
    names = [p for p in part_names if not p.startswith("wheel")]
    order = list(rng.permutation(list(tray_spots)))
    for name, spot_key in zip(sorted(names), order):
        sx, sy = tray_spots[spot_key]
        jitter = rng.uniform(-0.008, 0.008, 2)
        yaw = math.radians(float(rng.uniform(-20, 20)))
        pos = np.array([TRAY["cx"] + sx + jitter[0], TRAY["cy"] + sy + jitter[1], TRAY_TOP + heights[name] + 0.0005])
        out[name] = (pos, rotz(yaw))
    return out
