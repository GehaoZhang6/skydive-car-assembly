"""The car kit: part sizes, where each part goes on the chassis, and how close is close enough.

Modelled on a common 4WD "TT motor" smart-car kit:
  chassis plate with four yellow TT gear motors already mounted underneath,
  four 65 mm wheels, a 2x18650 battery holder, a controller board on a base,
  and an HC-SR04 ultrasonic sensor on a front bracket.

Frames
  Chassis frame: origin at the centre of the plate's top surface,
  +x towards the front of the car, +y to the car's left, +z up.
  A part's target is the pose of the part's own frame in the chassis frame.
Units: metres, degrees where the name says deg.
"""
from __future__ import annotations

from dataclasses import dataclass

# ---- chassis --------------------------------------------------------------------------
PLATE_HALF = (0.110, 0.058)        # half length (x), half width (y)
PLATE_T = 0.003                    # acrylic thickness
PLATE_CORNER_R = 0.014

MOTOR_GEARBOX = (0.037, 0.0188, 0.0225)   # x, y, z size of the yellow gearbox
MOTOR_CAN_R, MOTOR_CAN_L = 0.0102, 0.026  # silver motor can, sticks out towards the centre
MOTOR_X = 0.072                    # gearbox centre, +- x
SHAFT_Y0 = 0.0625                  # gearbox outer face, +- y
SHAFT_LEN = 0.009                  # white D-shaft sticking out of the gearbox
AXLE_Z = -PLATE_T - 0.0112         # shaft height below the plate top

STAND_SIZE = (0.06, 0.09, 0.075)   # assembly stand under the plate (x, y, z)

# ---- wheels ----------------------------------------------------------------------------
WHEEL_R = 0.0325                   # 65 mm diameter
WHEEL_HALF_W = 0.013               # 26 mm wide
HUB_R = 0.021
WHEEL_GAP = 0.0012                 # wheel inner face to gearbox face when fitted
WHEEL_Y = SHAFT_Y0 + WHEEL_GAP + WHEEL_HALF_W

# ---- modules on the top deck ----------------------------------------------------------------
BATTERY_SIZE = (0.077, 0.041, 0.021)       # 2 x 18650 holder
CONTROLLER_SIZE = (0.070, 0.055, 0.019)    # base plate + standoffs + board, as one block
SENSOR_BASE = (0.024, 0.046, 0.006)        # bracket foot
SENSOR_BOARD = (0.0016, 0.045, 0.020)      # HC-SR04 board, standing up, facing +x
SENSOR_EYE_R, SENSOR_EYE_L = 0.008, 0.012


@dataclass(frozen=True)
class PartSpec:
    name: str
    label: str              # what the panel and the prompt call it
    kind: str               # wheel | battery | controller | sensor
    target_xyz: tuple       # in the chassis frame
    target_yaw_deg: float   # rotation about z in the chassis frame
    pos_tol: float          # metres, per axis
    yaw_tol_deg: float
    flip_ok: bool           # True if the part may also go in turned 180 degrees about z


def _wheel(name, label, sx, sy):
    return PartSpec(name, label, "wheel", (sx * MOTOR_X, sy * WHEEL_Y, AXLE_Z), 0.0,
                    pos_tol=0.006, yaw_tol_deg=10.0, flip_ok=True)


PARTS = [
    _wheel("wheel_fl", "front-left wheel", 1, 1),
    _wheel("wheel_fr", "front-right wheel", 1, -1),
    _wheel("wheel_rl", "rear-left wheel", -1, 1),
    _wheel("wheel_rr", "rear-right wheel", -1, -1),
    PartSpec("battery", "battery pack", "battery", (-0.058, 0.0, BATTERY_SIZE[2] / 2), 0.0,
             pos_tol=0.010, yaw_tol_deg=12.0, flip_ok=True),
    PartSpec("controller", "controller board", "controller", (0.026, 0.0, CONTROLLER_SIZE[2] / 2), 0.0,
             pos_tol=0.010, yaw_tol_deg=12.0, flip_ok=False),
    PartSpec("sensor", "ultrasonic sensor", "sensor", (0.093, 0.0, SENSOR_BASE[2] / 2), 0.0,
             pos_tol=0.008, yaw_tol_deg=12.0, flip_ok=False),
]
PART_BY_NAME = {p.name: p for p in PARTS}

# Which parts a task asks for.
TASK_PARTS = {
    "full": [p.name for p in PARTS],
    "wheels": ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"],
    "modules": ["battery", "controller", "sensor"],
    "one_wheel": ["wheel_fl"],
    "flip_wheel": ["wheel_fl"],
    "upright_wheel": ["wheel_fl"],
}
# How the chassis starts. "flat": fixed on the stand, top up. "flip": clamped in the turnover
# fixture, top up; the agent first turns it onto its right side, then fits the wheels from above.
# "upright": already on its right side in the same holder (no lever), left shafts up.
TASK_SETUP = {"flip_wheel": "flip", "upright_wheel": "upright"}


def task_setup(task: str) -> str:
    return TASK_SETUP.get(task, "flat")
