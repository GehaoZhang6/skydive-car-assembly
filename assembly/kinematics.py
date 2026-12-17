"""Franka Panda forward kinematics and a damped-least-squares IK, in plain NumPy.

Standard Panda parameters (modified DH, Franka's published values). The tool
centre point (TCP) is the point between the fingertips, 0.1034 m past the
flange along the flange z axis; the hand is turned -45 deg about that axis.

With the gripper pointing straight down, "yaw" is the rotation of the finger
closing direction about world z; yaw 0 means the fingers close along world y.
"""
from __future__ import annotations

import math

import numpy as np

# (a, d, alpha) for joints 1..7, then the flange
DH = [
    (0.0, 0.333, 0.0),
    (0.0, 0.0, -math.pi / 2),
    (0.0, 0.316, math.pi / 2),
    (0.0825, 0.0, math.pi / 2),
    (-0.0825, 0.384, -math.pi / 2),
    (0.0, 0.0, math.pi / 2),
    (0.088, 0.0, math.pi / 2),
]
FLANGE_D = 0.107
TCP_OFFSET = 0.1034
HAND_YAW = -math.pi / 4

Q_LOW = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
Q_HIGH = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])
# Comfortable posture with the gripper pointing down over the table.
Q_HOME = np.array([0.0, -0.35, 0.0, -2.35, 0.0, 2.0, math.pi / 4])


def _mdh(a, d, alpha, theta):
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0, a],
                     [st * ca, ct * ca, -sa, -d * sa],
                     [st * sa, ct * sa, ca, d * ca],
                     [0, 0, 0, 1.0]])


def _rotz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def _trans(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


TCP_FROM_FLANGE = _trans(0, 0, FLANGE_D) @ _rotz(HAND_YAW) @ _trans(0, 0, TCP_OFFSET)


def fk(q) -> np.ndarray:
    """4x4 pose of the TCP in the robot base frame."""
    T = np.eye(4)
    for (a, d, al), th in zip(DH, q):
        T = T @ _mdh(a, d, al, th)
    return T @ TCP_FROM_FLANGE


def down_rotation(yaw: float) -> np.ndarray:
    """TCP orientation pointing straight down; fingers close along (−sin yaw, cos yaw, 0)."""
    # TCP frame: z points down, y is the finger closing direction.
    c, s = math.cos(yaw), math.sin(yaw)
    y = np.array([-s, c, 0.0])
    z = np.array([0.0, 0.0, -1.0])
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def yaw_of(R: np.ndarray) -> float:
    """Yaw of a (roughly) downward TCP orientation: angle of the finger axis from world y."""
    y = R[:, 1]
    return math.atan2(-y[0], y[1])


def _rot_err(R_target, R):
    Re = R_target @ R.T
    angle = math.acos(max(-1.0, min(1.0, (np.trace(Re) - 1) / 2)))
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    n = np.linalg.norm(axis)
    if n < 1e-9:  # angle ~ pi
        w, V = np.linalg.eigh(Re + Re.T)
        axis = V[:, np.argmax(w)]
        return axis * angle
    return axis / n * angle


def jacobian(q, eps=1e-6):
    T0 = fk(q)
    J = np.zeros((6, 7))
    for i in range(7):
        dq = np.array(q, dtype=float)
        dq[i] += eps
        T = fk(dq)
        J[:3, i] = (T[:3, 3] - T0[:3, 3]) / eps
        J[3:, i] = _rot_err(T[:3, :3], T0[:3, :3]) / eps
    return J


# Joint weights for the IK: a larger weight makes that joint move less.
IK_WEIGHTS = np.ones(7)


def ik(p_target, R_target, q0, iters=60, tol_p=2e-4, tol_r=2e-3, damping=0.03, null_gain=0.05):
    """Solve for joints putting the TCP at (p_target, R_target), starting from q0.

    Returns (q, ok, pos_err, rot_err). Joint limits are respected by clipping.
    """
    q = np.array(q0, dtype=float)
    for _ in range(iters):
        T = fk(q)
        e = np.concatenate([p_target - T[:3, 3], _rot_err(R_target, T[:3, :3])])
        if np.linalg.norm(e[:3]) < tol_p and np.linalg.norm(e[3:]) < tol_r:
            break
        J = jacobian(q)
        Winv = np.diag(1.0 / IK_WEIGHTS)
        JJt = J @ Winv @ J.T + (damping ** 2) * np.eye(6)
        dq = Winv @ J.T @ np.linalg.solve(JJt, e)
        # Pull towards the home posture in the null space (keeps the elbow sensible).
        N = np.eye(7) - Winv @ J.T @ np.linalg.solve(JJt, J)
        dq += N @ (null_gain * (Q_HOME - q) * np.array([1, 1, 1, 1, 1, 1, 0]))
        step = np.linalg.norm(dq)
        if step > 0.2:
            dq *= 0.2 / step
        q = np.clip(q + dq, Q_LOW + 1e-3, Q_HIGH - 1e-3)
    T = fk(q)
    pe = float(np.linalg.norm(p_target - T[:3, 3]))
    re = float(np.linalg.norm(_rot_err(R_target, T[:3, :3])))
    return q, (pe < 2e-3 and re < 0.02), pe, re


def wrap_half_turn(yaw: float) -> float:
    """A parallel gripper looks the same turned by 180 deg: map yaw into [-90, 90) deg."""
    return (yaw + math.pi / 2) % math.pi - math.pi / 2


def ik_down(p_target, yaw: float, q0, **kw):
    """IK for a downward gripper at this yaw, trying yaw and yaw+180 deg; keeps the smaller wrist move."""
    best = None
    q0 = np.asarray(q0, float)
    first = ik(np.asarray(p_target, float), down_rotation(yaw), q0, **kw)
    if first[1] and abs(first[0][6] - q0[6]) < 0.6:   # same wrist branch: good enough
        return first
    for y in (yaw, yaw + math.pi):
        q, ok, pe, re = ik(np.asarray(p_target, float), down_rotation(y), q0, **kw)
        cost = (0 if ok else 10) + float(np.abs(q - np.asarray(q0)).sum())
        if best is None or cost < best[0]:
            best = (cost, q, ok, pe, re)
    return best[1], best[2], best[3], best[4]
