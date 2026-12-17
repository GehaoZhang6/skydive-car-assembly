"""Panel commands -> smooth gripper motions -> joint targets.

Plays the part of the robot's controller. Each click becomes a short straight
line (or a wrist turn) of the gripper. The line is followed with IK, step by
step. If the real arm falls behind the commanded pose (it hit something) the
move ends as BLOCKED and the arm holds where it is. Targets the arm cannot
reach are refused before moving (OUT OF REACH).

The simulator side is hidden behind RobotIO so this file runs without Isaac Sim.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .kinematics import Q_HOME, down_rotation, fk, ik, yaw_of

YAW_HOME = yaw_of(fk(Q_HOME)[:3, :3])


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def ik_exact(p, yaw, q0, **kw):
    """IK for a downward gripper at exactly this yaw (no 180-degree shortcut: a held part turns with it)."""
    return ik(np.asarray(p, float), down_rotation(yaw), q0, **kw)

MOVES = {  # direction in the robot base frame (x forward, y left, z up)
    "forward": (1, 0, 0), "back": (-1, 0, 0), "left": (0, 1, 0),
    "right": (0, -1, 0), "up": (0, 0, 1), "down": (0, 0, -1),
}
ROTATES = {"rotate_left": 1, "rotate_right": -1}
GRIPS = ("open", "close")
MAX_MOVE_MM = 100
MAX_TURN_DEG = 180

# Where the gripper may go (robot base frame, metres). Keeps it off the robot's own base.
Z_MIN, Z_MAX = -0.005, 0.55
R_MIN = 0.25


class RobotIO:
    """What the controller needs from the simulator."""

    def time(self) -> float: ...
    def joints(self) -> np.ndarray: ...            # 7 arm joints, measured
    def finger_width(self) -> float: ...           # metres between the fingers
    def set_arm_target(self, q: np.ndarray): ...   # 7 joint position targets
    def set_gripper(self, closed: bool): ...


@dataclass
class Command:
    action: str
    amount: float = 0.0
    id: int = 0

    @property
    def label(self) -> str:
        if self.action in MOVES:
            return f"{self.action} {self.amount:g} mm"
        if self.action in ROTATES:
            return f"{self.action.replace('_', ' ')} {self.amount:g}°"
        return f"{self.action} gripper"


def parse_command(action, amount) -> Command:
    action = str(action).lower().strip()
    if action in GRIPS:
        return Command(action, 0.0)
    try:
        amount = float(amount)
    except (TypeError, ValueError):
        raise ValueError("amount must be a number")
    if not math.isfinite(amount) or amount <= 0:
        raise ValueError("amount must be positive")
    if action in MOVES:
        if amount > MAX_MOVE_MM:
            raise ValueError(f"at most {MAX_MOVE_MM} mm per command")
    elif action in ROTATES:
        if amount > MAX_TURN_DEG:
            raise ValueError(f"at most {MAX_TURN_DEG} degrees per command")
    else:
        raise ValueError(f"unknown action {action!r}")
    return Command(action, amount)


def _smooth(s: float) -> float:
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


class ArmExecutor:
    SPEED = 0.06            # m/s along a straight move
    TURN_SPEED = math.radians(60)
    MIN_TIME = 0.25         # s, shortest move
    SETTLE_TOL = 0.0015     # m
    SETTLE_YAW = math.radians(1.0)
    SETTLE_MAX = 1.2        # s
    BLOCK_ERR = 0.012       # m behind the commanded point...
    BLOCK_TIME = 0.3        # ...for this long => blocked
    GRIP_TIME = 1.5
    HOLD_MIN_WIDTH = 0.003  # closed but wider than this => something is between the fingers
    QUEUE_MAX = 6

    def __init__(self, io: RobotIO):
        self.io = io
        self.queue: deque[Command] = deque()
        self.current: Command | None = None
        self.history: list[dict] = []
        self._next_id = 1
        self.gripper_closed = False
        self.sync_to_measured()

    # ---- state ------------------------------------------------------------------
    def sync_to_measured(self):
        """Make the commanded pose equal to where the arm really is."""
        self.q_cmd = np.array(self.io.joints(), dtype=float)
        T = fk(self.q_cmd)
        self.p_cmd = T[:3, 3].copy()
        self.yaw_cmd = yaw_of(T[:3, :3])
        self.io.set_arm_target(self.q_cmd)

    def tcp(self):
        """Measured gripper position and yaw (radians, true yaw of the hand)."""
        T = fk(self.io.joints())
        return T[:3, 3], yaw_of(T[:3, :3])

    def rot_display(self) -> float:
        """Gripper rotation shown on the page: degrees from the start posture, in (-180, 180]."""
        return math.degrees(wrap(self.tcp()[1] - YAW_HOME))

    def gripper_state(self) -> str:
        w = self.io.finger_width()
        if not self.gripper_closed:
            return "open"
        return "closed on an object" if w > self.HOLD_MIN_WIDTH else "closed, empty"

    @property
    def busy(self) -> bool:
        return self.current is not None or bool(self.queue)

    def describe_current(self):
        return self.current.label if self.current else None

    # ---- commands -------------------------------------------------------------------
    def submit(self, cmd: Command) -> Command:
        if len(self.queue) >= self.QUEUE_MAX:
            raise ValueError("too many queued commands; wait for the arm")
        cmd.id = self._next_id
        self._next_id += 1
        self.queue.append(cmd)
        return cmd

    def stop(self, reason="stopped") -> int:
        n = len(self.queue)
        for c in self.queue:
            self._record(c, "cancelled", 0.0, 0.0)
        self.queue.clear()
        if self.current is not None:
            self._finish(reason)
        self.sync_to_measured()
        return n

    def tick(self):
        if self.current is None:
            if not self.queue:
                return
            self._start(self.queue.popleft())
            if self.current is None:      # refused at start (out of reach)
                return
        a = self.current.action
        if a in MOVES or a in ROTATES:
            self._tick_motion()
        else:
            self._tick_grip()

    # ---- internals ----------------------------------------------------------------------
    def _start(self, cmd: Command):
        self.current = cmd
        self._t0 = self.io.time()
        self._p_meas0, self._yaw_meas0 = self.tcp()
        self._p0, self._yaw0 = self.p_cmd.copy(), self.yaw_cmd
        self._behind_since = None
        self._settle_t = None
        self._target_frozen = False
        if cmd.action in GRIPS:
            self.gripper_closed = cmd.action == "close"
            self.io.set_gripper(self.gripper_closed)
            self._w_last, self._w_t = self.io.finger_width(), self._t0
            return
        if cmd.action in MOVES:
            d = np.array(MOVES[cmd.action], float) * cmd.amount / 1000.0
            self._p1, self._yaw1 = self._p0 + d, self._yaw0
            self._T = max(self.MIN_TIME, np.linalg.norm(d) / self.SPEED)
        else:
            dy = math.radians(cmd.amount) * ROTATES[cmd.action]
            self._p1, self._yaw1 = self._p0.copy(), self._yaw0 + dy
            self._T = max(self.MIN_TIME, abs(dy) / self.TURN_SPEED)
        why = self._reachable(self._p1, self._yaw1)
        if why:
            self._record(cmd, "unreachable", 0.0, 0.0, note=why)
            self.current = None

    def _reachable(self, p, yaw):
        if not (Z_MIN <= p[2] <= Z_MAX) or math.hypot(p[0], p[1]) < R_MIN:
            return "outside the arm's work area"
        q, ok, pe, re = ik_exact(p, yaw, self.q_cmd)
        if not ok:
            return "the arm cannot reach that pose (joint limit)"
        return None

    def _tick_motion(self):
        t = self.io.time() - self._t0
        s = _smooth(t / self._T)
        p = self._p0 + (self._p1 - self._p0) * s
        yaw = self._yaw0 + (self._yaw1 - self._yaw0) * s
        if not self._target_frozen:
            # Along the way a few IK iterations per tick; at the end one careful solve, then the joint
            # target stays fixed (re-solving every tick lets the redundant joint drift in null space).
            final = t >= self._T
            q, ok, _, _ = ik_exact(p, yaw, self.q_cmd, iters=40 if final else 8,
                                   null_gain=0.0 if final else 0.05)
            if ok:
                self.q_cmd = q
                self.p_cmd, self.yaw_cmd = p, yaw
            if final:
                self._target_frozen = True
        self.io.set_arm_target(self.q_cmd)
        p_meas, yaw_meas = self.tcp()
        behind = np.linalg.norm(p_meas - self.p_cmd)
        yaw_err = abs(wrap(yaw_meas - self.yaw_cmd))
        now = self.io.time()
        if behind > self.BLOCK_ERR:
            self._behind_since = self._behind_since if self._behind_since is not None else now
            if now - self._behind_since > self.BLOCK_TIME:
                self._finish("blocked")
                self.sync_to_measured()
                return
        else:
            self._behind_since = None
        if t >= self._T:
            self._settle_t = self._settle_t if self._settle_t is not None else now
            settled = behind < self.SETTLE_TOL and yaw_err < self.SETTLE_YAW
            if settled or now - self._settle_t > self.SETTLE_MAX:
                self._finish("done")

    def _tick_grip(self):
        now = self.io.time()
        w = self.io.finger_width()
        if abs(w - self._w_last) > 0.0002:
            self._w_last, self._w_t = w, now
        if (now - self._w_t > 0.25 and now - self._t0 > 0.3) or now - self._t0 > self.GRIP_TIME:
            self._finish("done")

    def _finish(self, status: str):
        cmd = self.current
        p, yaw = self.tcp()
        if cmd.action in MOVES:
            executed = float(np.dot(p - self._p_meas0, np.array(MOVES[cmd.action], float)) * 1000.0)
        elif cmd.action in ROTATES:
            dy = math.degrees(wrap(yaw - self._yaw_meas0))
            executed = dy * ROTATES[cmd.action]
        else:
            executed = self.io.finger_width() * 1000.0
        self._record(cmd, status, executed, self.io.time() - self._t0)
        self.current = None

    def _record(self, cmd, status, executed, duration, note=None):
        p, yaw = self.tcp()
        rec = {"id": cmd.id, "action": cmd.action, "requested": cmd.amount, "status": status,
               "executed": round(executed, 1), "duration_s": round(duration, 2),
               "sim_time": round(self.io.time(), 3),
               "tcp_after_mm": [round(v * 1000, 1) for v in p], "yaw_after_deg": round(math.degrees(yaw), 1),
               "gripper": self.gripper_state()}
        if note:
            rec["note"] = note
        self.history.append(rec)


def format_result(h: dict) -> str:
    a = h["action"]
    if a in MOVES:
        req = f"#{h['id']} {a} {h['requested']:g} mm"
        amount = f"moved {h['executed']:.1f} mm"
    elif a in ROTATES:
        req = f"#{h['id']} {a.replace('_', ' ')} {h['requested']:g}°"
        amount = f"turned {h['executed']:.1f}°"
    else:
        req = f"#{h['id']} {a} gripper"
        amount = h["gripper"] + f" ({h['executed']:.0f} mm apart)"
    st = h["status"]
    if st == "done":
        return f"{req} → {amount}"
    if st == "blocked":
        return f"{req} → BLOCKED after {amount.split(' ', 1)[1]} (hit something)"
    if st == "unreachable":
        return f"{req} → OUT OF REACH, not moved ({h.get('note', '')})"
    if st == "cancelled":
        return f"{req} → cancelled before it started"
    return f"{req} → {st.upper()} ({amount})"
