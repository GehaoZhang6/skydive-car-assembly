"""One assembly episode: commands from the page, snapping parts, scoring, logging, page state.

The simulator is a Backend (Isaac Sim in practice, a fake one in tests). Everything
here runs on the main thread; the web server only passes messages in and out.
"""
from __future__ import annotations

import io
import math
import time
from pathlib import Path

import numpy as np
from PIL import Image

from .control import ArmExecutor, RobotIO, format_result, parse_command
from .fit import check_fit, snapped_pose
from .layout import CHASSIS_POS, CHASSIS_YAW, FLIP_DEG, MAT_TOP, chassis_pose, start_poses
from .parts import PART_BY_NAME, TASK_PARTS, WHEEL_HALF_W, WHEEL_R, task_setup
from .prompts import UPRIGHT_LABEL, goal_text, skydive_prompt
from .runlog import RunLog
from .server import Shared

VIEW_TITLES = {"scene": "SCENE", "wrist": "WRIST CAMERA", "side": "SIDE (front-left)", "top": "TOP"}
VIEW_TITLES_FLIP = {**VIEW_TITLES, "side": "CLOSE-UP FRONT (front-left shaft)",
                    "top": "CLOSE-UP LEFT (front-left shaft)"}
RELEASE_GRACE = 0.3  # s: lined up this recently while still held counts at release
HOLD_RADIUS = 0.05   # a part this close to the fingertips while the gripper holds something is "in hand"
# A wheel that is not in hand and not installed, whose lowest point is this close to the mat (or
# lower: the bench, the floor), has fallen: the episode ends as a failure. The rack base is 6 mm and
# the wheel posts 30 mm above the mat, so wheels waiting there are not caught.
DROP_CLEARANCE = 0.0025


class Backend(RobotIO):
    """What a simulator must provide (besides RobotIO)."""

    def load(self, start: dict, part_names: list[str], setup: str = "flat"): ...
    def step(self): ...                                   # one physics step (dt = self.dt)
    dt: float = 1 / 120
    def render(self, views: list[str]) -> dict: ...       # view -> HxWx3 uint8
    def part_pose(self, name: str): ...                   # (pos (3,), R (3,3))
    def lock_part(self, name: str, pos, R): ...           # make it static at this pose
    def close(self): ...
    # setup "flip" only:
    def chassis_pose(self): ...                           # (pos (3,), R (3,3)) of the chassis frame
    def fixture_state(self) -> dict: ...                  # {"angle_deg", "state": hold | swing | latched}


def rotz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class Session:
    def __init__(self, backend: Backend, shared: Shared, views: list[str], lang="en", runs="runs",
                 time_limit=1800.0, show_result=False, fps=12.0):
        self.b, self.shared = backend, shared
        self.views, self.lang, self.runs = views, lang, Path(runs)
        self.time_limit, self.show_result, self.fps = time_limit, show_result, fps
        self.log: RunLog | None = None
        self.chassis_R = rotz(CHASSIS_YAW)

    # ---- episode ----------------------------------------------------------------------
    def reset(self, task: str, seed: int):
        if self.log is not None and self.log.result is None:
            self._end("reset by operator", False)
        self.task, self.seed = task, seed
        self.parts = TASK_PARTS[task]
        self.setup = task_setup(task)
        start = start_poses(seed, self.parts, self.setup)
        self.b.load(start, self.parts, setup=self.setup)
        self.upright_at = None                      # sim time the turnover fixture latched (setup "flip")
        self._fixture_last = None
        self.exec = ArmExecutor(self.b)
        self.installed: dict[str, float] = {}       # part -> sim time it clicked in
        self.last_fit: dict[str, dict] = {}
        self._ok_while_held: dict[str, float] = {}
        self.finishing_until = None
        self.finish_reason = ""
        self.goal = goal_text(self.parts, self.lang, self.setup)
        self.prompt = skydive_prompt(self.parts, self.views, self.lang, self.setup)
        meta = {"task": task, "seed": seed, "setup": self.setup, "parts": self.parts, "views": self.views,
                "lang": self.lang,
                "start": {k: {"pos": [round(float(v), 4) for v in p],
                              "R": [[round(float(v), 4) for v in row] for row in np.asarray(R)]}
                          for k, (p, R) in start.items()},
                "goal": self.goal}
        self.log = RunLog(self.runs, meta, self.parts)
        (self.log.dir / "skydive_prompt.txt").write_text(self.prompt, encoding="utf-8")
        self._wall0, self._sim0 = time.perf_counter(), self.b.time()
        for _ in range(30):            # let parts settle
            self.b.step()
        self.exec.sync_to_measured()
        self._render()
        if "scene" in self.frames:
            self.log.save_bytes("start_scene.jpg", self.frames["scene"])
        print(f"\n[reset] task={task} seed={seed} -> {self.log.dir}")
        print("------ prompt for Skydive ------\n" + self.prompt + "\n--------------------------------")

    def _end(self, reason: str, finished_by_agent: bool):
        self.exec.stop("episode over")
        judge = self.judge()
        res = self.log.finish(reason, finished_by_agent, judge, self.exec.history)
        self._render()
        if "scene" in self.frames:
            self.log.save_bytes("end_scene.jpg", self.frames["scene"])
        print(f"[end] {'PASS' if res['passed'] else 'FAIL'} {res['installed']}/{res['required']} "
              f"reason={reason} commands={res['commands']} time={res['seconds_from_first_command']}s")

    @property
    def over(self) -> bool:
        return (self.log is not None and self.log.result is not None) or self.finishing_until is not None

    # ---- assembly ---------------------------------------------------------------------------
    def _held(self, name: str) -> bool:
        """The gripper is commanded closed and the part is at the fingertips. Finger width is not
        used: a part slipping in the fingers must not count as released."""
        if not self.exec.gripper_closed:
            return False
        p, _ = self.b.part_pose(name)
        tcp, _ = self.exec.tcp()
        return float(np.linalg.norm(np.asarray(p) - tcp)) < HOLD_RADIUS

    def chassis(self):
        """World pose of the chassis frame: fixed on the stand, or wherever the turnover fixture has it."""
        if self.setup == "flip":
            return self.b.chassis_pose()
        if self.setup == "upright":
            return chassis_pose(FLIP_DEG)
        return CHASSIS_POS, self.chassis_R

    @property
    def upright(self) -> bool:
        return self.upright_at is not None

    def _update_fixture(self, now):
        st = self.b.fixture_state()
        if st["state"] != self._fixture_last:
            self._fixture_last = st["state"]
            self.log.event("fixture", now, **st)
            print(f"[fixture] {st['state']} at {st['angle_deg']} deg, t={now:.1f}s")
        if st["state"] == "latched" and self.upright_at is None:
            self.upright_at = now

    def update_assembly(self):
        """A part clicks in when it is released (gripper opened, or moved away) while lined up.
        Lined up up to RELEASE_GRACE seconds before the release counts too: a part starts to drop
        the moment the fingers open. With the turnover fixture, nothing clicks in before the car
        stands up."""
        now = self.b.time()
        if self.setup == "flip":
            self._update_fixture(now)
        ch_pos, ch_R = self.chassis()
        can_install = self.setup != "flip" or self.upright
        for name in self.parts:
            if name in self.installed:
                continue
            spec = PART_BY_NAME[name]
            pos, R = self.b.part_pose(name)
            fit = check_fit(spec, pos, R, ch_pos, ch_R)
            if not can_install:
                fit["ok"] = False
                fit["note"] = "car not stood up yet"
            held = self._held(name)
            fit["held"] = held
            self.last_fit[name] = fit
            if held:
                if fit["ok"]:
                    self._ok_while_held[name] = now
                continue
            recent = now - self._ok_while_held.get(name, -1e9) <= RELEASE_GRACE
            if fit["ok"] or recent:
                tp, tR = snapped_pose(spec, R, ch_pos, ch_R)
                self.b.lock_part(name, tp, tR)
                self.installed[name] = now
                self.log.event("installed", now, part=name, fit=fit, lined_up_at_release=not fit["ok"])
                print(f"[installed] {name} at t={now:.1f}s")
            elif spec.kind == "wheel" and self._on_ground(pos, R):
                self.log.event("dropped", now, part=name, fit=fit,
                               pos=[round(float(v), 4) for v in pos])
                print(f"[dropped] {name} at t={now:.1f}s")
                self._end(f"{spec.label} fell onto the bench", False)
                return

    @staticmethod
    def _on_ground(pos, R) -> bool:
        """Lowest point of the wheel (a cylinder whose axle is its local Y axis) is at the mat."""
        az = min(1.0, abs(float(np.asarray(R)[2, 1])))
        lowest = float(pos[2]) - (WHEEL_R * math.sqrt(max(0.0, 1.0 - az * az)) + WHEEL_HALF_W * az)
        return lowest < MAT_TOP + DROP_CLEARANCE

    def judge(self) -> dict:
        """Score = steps done / steps required; with the turnover fixture, standing the car up is a step."""
        flip = self.setup == "flip"
        n = len(self.installed) + (1 if flip and self.upright else 0)
        req = len(self.parts) + (1 if flip else 0)
        out = {"passed": n == req, "installed": n, "required": req, "score": round(n / req, 3),
               "installed_parts": sorted(self.installed),
               "missing": ([] if not flip or self.upright else ["car_upright"])
                          + [p for p in self.parts if p not in self.installed],
               "fits": {k: v for k, v in self.last_fit.items() if k not in self.installed}}
        if flip:
            out["upright"] = self.upright
            out["fixture"] = self.b.fixture_state()
        return out

    # ---- requests from the pages -------------------------------------------------------------
    def handle(self, req):
        k, p = req.kind, req.payload
        try:
            if k == "command":
                if self.over:
                    return req.respond({"ok": False, "error": "episode is over"})
                cmd = parse_command(p.get("action"), p.get("amount", 0))
                self.exec.submit(cmd)
                self.log.event("command", self.b.time(), id=cmd.id, action=cmd.action, amount=cmd.amount)
                return req.respond({"ok": True, "id": cmd.id})
            if k == "stop":
                n = self.exec.stop("stopped")
                self.log.event("stop", self.b.time(), cancelled=n)
                return req.respond({"ok": True})
            if k == "done":
                if self.over:
                    return req.respond({"ok": False, "error": "episode is over"})
                self.exec.stop("stopped")
                self.log.event("done", self.b.time())
                self.finishing_until = time.perf_counter() + 1.0
                self.finish_reason = "agent clicked DONE"
                return req.respond({"ok": True})
            if k == "reset":
                task = p.get("task") or self.task
                if task not in TASK_PARTS:
                    return req.respond({"ok": False, "error": f"unknown task {task}"})
                self.reset(task, int(p.get("seed", self.seed)))
                return req.respond({"ok": True})
            req.respond({"ok": False, "error": "unknown request"})
        except ValueError as e:
            req.respond({"ok": False, "error": str(e)})

    # ---- main loop ----------------------------------------------------------------------------
    def tick_physics(self, n_steps: int):
        for _ in range(n_steps):
            self.exec.tick()
            self.b.step()
        if self.log.result is None:
            self.update_assembly()

    def loop(self, seconds: float | None = None, realtime=True):
        frame_dt = 1.0 / self.fps
        next_frame = time.perf_counter()
        stop_at = None if seconds is None else time.perf_counter() + seconds
        while stop_at is None or time.perf_counter() < stop_at:
            while not self.shared.inbox.empty():
                self.handle(self.shared.inbox.get_nowait())
            if realtime:
                behind = (time.perf_counter() - self._wall0) - (self.b.time() - self._sim0)
                n = int(min(max(behind / self.b.dt, 0), 12))
                if behind > 0.5:            # cannot keep up: run as fast as we can, do not try to catch up
                    self._wall0 = time.perf_counter() - (self.b.time() - self._sim0)
            else:
                n = 4
            if n:
                self.tick_physics(n)
            now = time.perf_counter()
            if self.finishing_until is not None and self.log.result is None and now >= self.finishing_until:
                self.finishing_until = None
                self._end(self.finish_reason, True)
            elif (self.log.result is None and self.log.first_cmd_wall is not None
                  and time.time() - self.log.first_cmd_wall > self.time_limit):
                self._end(f"time limit {self.time_limit:.0f}s", False)
            if now >= next_frame:
                next_frame = now + frame_dt
                self._render()
                self._sample()
                self._publish()
            if not n:
                time.sleep(0.001)

    # ---- outputs -----------------------------------------------------------------------------------
    def _render(self):
        want = list(dict.fromkeys(self.views + ["scene", "top", "side", "wrist"]))
        imgs = self.b.render(want)
        frames = {}
        for v, arr in imgs.items():
            buf = io.BytesIO()
            Image.fromarray(arr).save(buf, format="JPEG", quality=85)
            frames[v] = buf.getvalue()
        self.frames = frames
        with self.shared.lock:
            self.shared.frames = frames

    def _sample(self):
        if self.log.result is not None:
            return
        tcp, yaw = self.exec.tcp()
        parts = {n: self.b.part_pose(n)[0] for n in self.parts}
        self.log.sample(self.b.time(), tuple(tcp), math.degrees(yaw), self.b.finger_width(), parts)

    def _publish(self):
        ex = self.exec
        if self.log.result is not None:
            status = "FINISHED"
        elif self.finishing_until is not None:
            status = "FINISHING"
        elif ex.current is not None:
            status = "MOVING"
        else:
            status = "IDLE"
        tcp, yaw = ex.tcp()
        agent = {
            "goal": self.goal, "status": status, "current": ex.describe_current(), "queued": len(ex.queue),
            "history": [format_result(h) for h in ex.history][-10:][::-1],
            "views": [{"id": v, "title": (VIEW_TITLES if self.setup == "flat" else VIEW_TITLES_FLIP)[v]}
                      for v in self.views],
            "gripper": {"pos_mm": [round(float(v) * 1000) for v in tcp], "yaw_deg": round(ex.rot_display()),
                        "state": ex.gripper_state(), "width_mm": round(self.b.finger_width() * 1000)},
            "checklist": ([{"label": UPRIGHT_LABEL, "done": self.upright}] if self.setup == "flip" else [])
                         + [{"label": PART_BY_NAME[p].label, "done": p in self.installed} for p in self.parts],
            "over": self.over,
        }
        if self.show_result and self.log.result is not None:
            agent["result"] = f"{self.log.result['installed']}/{self.log.result['required']} installed"
        operator = {**agent, "task": self.task, "seed": self.seed, "tasks": list(TASK_PARTS),
                    "sim_time": round(self.b.time(), 1), "judge_live": self.judge(), "result": self.log.result,
                    "run_dir": str(self.log.dir), "prompt": self.prompt,
                    "all_views": list(self.frames)}
        with self.shared.lock:
            self.shared.agent_state = agent
            self.shared.operator_state = operator

    def close(self):
        if self.log is not None and self.log.result is None:
            self._end("simulator closed", False)
        self.b.close()
