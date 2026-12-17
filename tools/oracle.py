"""A scripted assembler that knows where every part is, but presses only panel buttons.

Used by the self-check to show each task can be completed with the panel's step sizes,
and that the snapping and scoring work. It is not part of the app.
"""
from __future__ import annotations

import math

import numpy as np

from assembly.control import YAW_HOME, wrap
from assembly.layout import CHASSIS_POS, HANDLE
from assembly.parts import PART_BY_NAME, PLATE_T, WHEEL_R

STEPS_MM = (40, 10, 2)
STEPS_DEG = (90, 15, 5)
SAFE_Z = 0.17
# TCP above the wheel centre when holding a wheel. The Franka fingertips reach 9 mm below the TCP;
# at 27 mm they clear the chassis plate (top 14 mm above the axle) by ~4 mm while pushing the wheel on.
WHEEL_GRIP_DZ = 0.027
MODULE_GRIP_DZ = {"battery": 0.004, "controller": 0.005, "sensor": 0.012}
# Turnover fixture (setup "flip").
HIGH_Z = 0.26            # clear of the upright car (shaft tips at 175 mm) with a wheel in hand
PUSH_Z_BELOW_TOP = 0.016 # TCP this far below the lever's top: fingertips 25 mm under it, hand 30 mm over it
FLAT_GRIP_DZ = 0.002     # TCP above the centre of a flat wheel
SEAT_DZ = 0.002          # release the wheel this far above its seat


class Oracle:
    def __init__(self, session, log=print, snapshot=None):
        self.s = session
        self.say = log
        self.snapshot = snapshot or (lambda tag: None)   # called with a tag at moments worth a picture
        self.demo_misaligned = None                     # (dx, dy) m: first hover off-centre, for a picture

    # ---- button presses ----------------------------------------------------------------------
    def press(self, action, amount=0, limit_s=20.0):
        from assembly.control import parse_command
        ex = self.s.exec
        ex.submit(parse_command(action, amount))
        t0 = self.s.b.time()
        while ex.busy and self.s.b.time() - t0 < limit_s:
            self.s.tick_physics(4)
        return ex.history[-1]

    def move_to(self, target, order="xyz"):
        """Reach a point with 40/10/2 mm presses, one axis at a time."""
        names = {"x": ("forward", "back"), "y": ("left", "right"), "z": ("up", "down")}
        for _ in range(3):
            for ax in order:
                i = "xyz".index(ax)
                tcp, _ = self.s.exec.tcp()
                d = (target[i] - tcp[i]) * 1000.0
                for step in STEPS_MM:
                    while abs(d) >= step - 0.6:          # never overshoot by more than 0.6 mm
                        h = self.press(names[ax][0] if d > 0 else names[ax][1], step)
                        if h["status"] in ("blocked", "unreachable"):
                            return h
                        tcp, _ = self.s.exec.tcp()
                        d = (target[i] - tcp[i]) * 1000.0
            tcp, _ = self.s.exec.tcp()
            if np.max(np.abs(np.asarray(target) - tcp)) < 0.0015:
                break
        return None

    def rotate_to(self, yaw_target, allow_flip=True):
        """Turn the gripper to yaw_target (radians, true hand yaw). For an empty gripper the
        180-degree twin is just as good, so take the shorter turn."""
        _, yaw = self.s.exec.tcp()
        remaining = math.degrees(wrap(yaw_target - yaw))
        if allow_flip and abs(remaining) > 90:
            remaining -= math.copysign(180, remaining)
        tries = 0
        for step in STEPS_DEG:
            while abs(remaining) >= step * 0.75 and tries < 40:
                tries += 1
                _, y0 = self.s.exec.tcp()
                h = self.press("rotate_left" if remaining > 0 else "rotate_right", step)
                if h["status"] == "unreachable":      # wrist limit: go the other way round
                    remaining -= math.copysign(360, remaining)
                    continue
                _, y1 = self.s.exec.tcp()
                remaining -= math.degrees(wrap(y1 - y0))
        return None

    def lift(self, z=SAFE_Z):
        tcp, _ = self.s.exec.tcp()
        return self.move_to([tcp[0], tcp[1], z], order="z")

    # ---- tasks --------------------------------------------------------------------------------------
    def part_yaw(self, name):
        _, R = self.s.b.part_pose(name)
        return math.atan2(R[1, 0], R[0, 0])

    def gripper_yaw_for(self, part_yaw):
        """Hand yaw that makes the fingers close along the part's local y axis."""
        return YAW_HOME + part_yaw

    def pick(self, name):
        p, _ = self.s.b.part_pose(name)
        spec = PART_BY_NAME[name]
        self.press("open")
        self.lift()
        if spec.kind == "wheel":
            dz = WHEEL_GRIP_DZ
            self.rotate_to(YAW_HOME)
        else:
            dz = MODULE_GRIP_DZ[spec.kind]
            # Pick the grasp (hand yaw, or its 180-degree twin) that leaves room in the wrist
            # for the turn the part still needs at the chassis.
            part_yaw = self.part_yaw(name)
            want = math.radians(spec.target_yaw_deg)
            opts = [want, want + math.pi] if spec.flip_ok else [want]
            turn = min((wrap(o - part_yaw) for o in opts), key=abs)
            g1 = self.gripper_yaw_for(part_yaw)
            best = min((g1, g1 + math.pi),
                       key=lambda g: max(abs(wrap(g - YAW_HOME)), abs(wrap(g + turn - YAW_HOME) if abs(turn) < 3 else 9)))
            self.rotate_to(best, allow_flip=False)
        self.move_to([p[0], p[1], SAFE_Z], order="xy")
        self.move_to([p[0], p[1], p[2] + dz], order="z")
        h = self.press("close")
        self.lift()
        return h

    def place(self, name):
        spec = PART_BY_NAME[name]
        t = CHASSIS_POS + np.array(spec.target_xyz)
        if spec.kind == "wheel":
            side = 1.0 if t[1] > 0 else -1.0
            approach = t + np.array([0, side * 0.035, WHEEL_GRIP_DZ])
            self.move_to([approach[0], approach[1], SAFE_Z], order="xy")
            self.move_to(approach, order="z")
            self.move_to(t + np.array([0, 0, WHEEL_GRIP_DZ]), order="y")
        else:
            # Turn the part (held) so it matches its outline; the hand turns with it.
            _, yaw_hand = self.s.exec.tcp()
            part_yaw = self.part_yaw(name)
            want = math.radians(spec.target_yaw_deg)
            options = [want, want + math.pi] if spec.flip_ok else [want]
            turn = min((wrap(o - part_yaw) for o in options), key=abs)
            self.rotate_to(yaw_hand + turn, allow_flip=False)
            p, _ = self.s.b.part_pose(name)
            tcp, _ = self.s.exec.tcp()
            off = p[:2] - tcp[:2]                      # part centre relative to the fingers
            goal_xy = t[:2] - off
            self.move_to([goal_xy[0], goal_xy[1], SAFE_Z], order="xy")
            z_drop = t[2] + MODULE_GRIP_DZ[spec.kind] + 0.003
            self.move_to([goal_xy[0], goal_xy[1], z_drop], order="z")
        self.press("open")
        if spec.kind == "wheel":
            tcp, _ = self.s.exec.tcp()
            side = 1.0 if t[1] > 0 else -1.0
            self.move_to([tcp[0], tcp[1] + side * 0.03, tcp[2]], order="y")
        self.lift()

    # ---- turnover fixture ---------------------------------------------------------------------------
    def stand_up(self, max_pushes=12):
        """Closed fingertips just left of the handle, below the knob; push right until the spring takes over."""
        b = self.s.b
        p0, R0 = b.chassis_pose()
        bar = p0 + R0 @ np.array([0.0, HANDLE["y"], HANDLE["top"]])
        self.press("close")
        self.rotate_to(YAW_HOME)
        start = [bar[0], bar[1] + 0.026, bar[2] - PUSH_Z_BELOW_TOP]
        self.move_to([start[0], start[1], max(SAFE_Z, bar[2] + 0.06)], order="z")
        self.move_to([start[0], start[1], max(SAFE_Z, bar[2] + 0.06)], order="xy")
        self.move_to(start, order="z")
        for _ in range(max_pushes):
            if b.fixture_state()["state"] != "hold":
                break
            h = self.press("right", 10)
            self.say(f"   push: {h['status']} {h['executed']} mm, fixture {b.fixture_state()}")
        self.press("up", 40)                           # out of the way while it swings
        t0 = b.time()
        while b.fixture_state()["state"] != "latched" and b.time() - t0 < 6.0:
            self.s.tick_physics(4)
        self.s.tick_physics(4)
        self.say(f"   fixture after the push: {b.fixture_state()}, upright={self.s.upright}")
        self.lift(HIGH_Z)

    def pick_flat_wheel(self, name):
        p, _ = self.s.b.part_pose(name)
        self.press("open")
        self.lift(HIGH_Z)
        self.rotate_to(YAW_HOME)
        self.move_to([p[0], p[1], HIGH_Z], order="xy")
        self.move_to([p[0], p[1], p[2] + FLAT_GRIP_DZ], order="z")
        h = self.press("close")
        self.lift(HIGH_Z)
        return h

    def place_from_above(self, name):
        spec = PART_BY_NAME[name]
        cp, cR = self.s.chassis()
        t = cp + cR @ np.array(spec.target_xyz)
        p, _ = self.s.b.part_pose(name)
        tcp, _ = self.s.exec.tcp()
        off = p - tcp                                   # wheel centre relative to the fingers
        goal = t - off
        self.move_to([goal[0], goal[1], HIGH_Z], order="xy")
        if self.demo_misaligned is not None:
            ox, oy = self.demo_misaligned
            self.move_to([goal[0] + ox, goal[1] + oy, goal[2] + 0.012], order="xyz")
            self.snapshot("misaligned")
            self.move_to([goal[0] + ox, goal[1] + oy, goal[2] + 0.025], order="z")
        self.move_to([goal[0], goal[1], goal[2] + 0.025], order="xy")
        self.move_to([goal[0], goal[1], goal[2] + 0.025], order="z")
        self.snapshot("hover")                          # wheel 25 mm above its seat
        self.move_to([goal[0], goal[1], goal[2] + SEAT_DZ], order="z")
        self.snapshot("seated")                         # resting on the motor, still held
        self.press("open")
        self.lift(HIGH_Z)

    def assemble(self, names=None, stand_up=True):
        names = names or list(self.s.parts)
        setup = getattr(self.s, "setup", "flat")
        if setup == "flip" and stand_up:
            self.stand_up()
        for n in names:
            if setup in ("flip", "upright"):
                self.pick_flat_wheel(n)
                self.place_from_above(n)
            else:
                self.pick(n)
                self.place(n)
            fit = self.s.last_fit.get(n)
            self.say(f"   {n}: {'installed' if n in self.s.installed else 'NOT installed'}  fit={fit}")
        return self.s.judge()
