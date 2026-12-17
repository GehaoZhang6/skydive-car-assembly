"""A stand-in simulator for testing the session logic without Isaac Sim.

Joints follow their targets with a lag. A closed gripper picks up the nearest part
within 3 cm of the fingertips, and the part then moves rigidly with the gripper.
No gravity, no collisions. Images are flat grey.
Turnover fixture (setup "flip"): fingertips pressing on the handle's left face from the left turn
the cradle just far enough to stay on that face; past TOGGLE_DEG it swings to 90 degrees and latches.
"""
from __future__ import annotations

import math

import numpy as np

from assembly.kinematics import Q_HOME, fk
from assembly.layout import FLIP_DEG, HANDLE, LATCH_DEG, TOGGLE_DEG, chassis_pose
from assembly.parts import STAND_SIZE, PLATE_T, WHEEL_HALF_W

FINGER_HALF = 0.009       # half thickness of the closed fingers, along the push


def rotz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class FakeBackend:
    dt = 1 / 120

    def __init__(self):
        self.t = 0.0

    def load(self, start, part_names, setup="flat"):
        self.t = 0.0
        self.setup = setup
        self.angle = 0.0
        self.fixture = "hold" if setup == "flip" else None
        self.q = Q_HOME.copy()
        self.qt = Q_HOME.copy()
        self.w = 0.08
        self.closed = False
        self.parts = {n: [np.array(p, float), np.array(R, float)] for n, (p, R) in start.items()}
        self.locked = set()
        self.grasped = None
        self.grasp_rel = None

    # RobotIO
    def time(self):
        return self.t

    def joints(self):
        return self.q.copy()

    def finger_width(self):
        return self.w

    def set_arm_target(self, q):
        self.qt = np.array(q, float)

    def set_gripper(self, closed):
        self.closed = closed
        if not closed and self.grasped:
            self.grasped = None

    def step(self):
        self.t += self.dt
        self.q += (self.qt - self.q) * min(1.0, self.dt * 20)
        T = fk(self.q)
        if self.closed and self.grasped is None:
            best = None
            for n, (p, R) in self.parts.items():
                if n in self.locked:
                    continue
                d = np.linalg.norm(p - T[:3, 3])
                if d < 0.03 and (best is None or d < best[0]):
                    best = (d, n)
            if best:
                self.grasped = best[1]
                p, R = self.parts[best[1]]
                Tinv = np.linalg.inv(T)
                self.grasp_rel = (Tinv[:3, :3] @ p + Tinv[:3, 3], T[:3, :3].T @ R)
        target_w = 0.08 if not self.closed else (2 * WHEEL_HALF_W if self.grasped else 0.0)
        self.w += (target_w - self.w) * min(1.0, self.dt * 15)
        if self.grasped:
            rp, rR = self.grasp_rel
            self.parts[self.grasped] = [T[:3, :3] @ rp + T[:3, 3], T[:3, :3] @ rR]
        if self.fixture in ("hold", "swing"):
            self._fixture_step(T[:3, 3])

    def _fixture_step(self, tcp):
        if self.fixture == "swing":
            self.angle = min(FLIP_DEG, self.angle + 60.0 * self.dt)
            if self.angle >= LATCH_DEG:
                self.angle, self.fixture = FLIP_DEG, "latched"
            return
        face = HANDLE["y"] + HANDLE["half"] + FINGER_HALF   # where the fingertips sit against the handle
        z0 = -STAND_SIZE[2] - PLATE_T
        for _ in range(400):
            p, R = chassis_pose(self.angle)
            c = R.T @ (tcp - p)                     # fingertips in the cradle frame
            touching = abs(c[0]) < 0.02 and z0 < c[2] < HANDLE["top"] + HANDLE["knob_r"] and face - 0.02 < c[1] < face
            if not touching or self.angle >= FLIP_DEG:
                break
            self.angle += 0.1
        if self.angle > TOGGLE_DEG:
            self.fixture = "swing"

    def chassis_pose(self):
        return chassis_pose(self.angle)

    def fixture_state(self):
        return {"angle_deg": round(self.angle, 1), "state": self.fixture}

    def render(self, views):
        return {v: np.full((240, 320, 3), 128, np.uint8) for v in views}

    def part_pose(self, name):
        p, R = self.parts[name]
        return p.copy(), R.copy()

    def lock_part(self, name, pos, R):
        self.parts[name] = [np.array(pos, float), np.array(R, float)]
        self.locked.add(name)
        if self.grasped == name:
            self.grasped = None

    def close(self):
        pass
