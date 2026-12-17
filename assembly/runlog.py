"""One folder per episode under runs/: what was asked, every command, the arm and part poses, the result."""
from __future__ import annotations

import json
import time
from pathlib import Path


class RunLog:
    def __init__(self, root: Path, meta: dict, part_names: list[str]):
        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.dir = Path(root) / f"{stamp}_{meta['task']}_seed{meta['seed']}"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.created_wall = time.time()
        self.first_cmd_wall: float | None = None
        self.result: dict | None = None
        self.part_names = part_names
        (self.dir / "meta.json").write_text(json.dumps({**meta, "created": time.strftime("%Y-%m-%d %H:%M:%S")},
                                                       indent=2, ensure_ascii=False), encoding="utf-8")
        self._events = open(self.dir / "events.jsonl", "w", encoding="utf-8")
        self._traj = open(self.dir / "trajectory.csv", "w", encoding="utf-8")
        cols = ["sim_time", "ee_x", "ee_y", "ee_z", "ee_yaw_deg", "finger_width"]
        for p in part_names:
            cols += [f"{p}_x", f"{p}_y", f"{p}_z"]
        self._traj.write(",".join(cols) + "\n")

    def event(self, kind: str, sim_time: float, **fields):
        rec = {"wall": round(time.time() - self.created_wall, 3), "sim_time": round(sim_time, 3),
               "event": kind, **fields}
        self._events.write(json.dumps(rec, ensure_ascii=False) + "\n")
        self._events.flush()
        if kind == "command" and self.first_cmd_wall is None:
            self.first_cmd_wall = time.time()

    def sample(self, sim_time: float, ee: tuple, yaw_deg: float, width: float, parts: dict):
        row = [sim_time, *ee, yaw_deg, width]
        for p in self.part_names:
            row += list(parts[p])
        self._traj.write(",".join(f"{v:.4f}" for v in row) + "\n")

    def save_bytes(self, name: str, data: bytes):
        (self.dir / name).write_bytes(data)

    def finish(self, reason: str, finished_by_agent: bool, judge: dict, history: list) -> dict:
        now = time.time()
        issued = [h for h in history if h["status"] != "cancelled"]
        self.result = {
            "passed": judge["passed"],
            "score": judge["score"],
            "installed": judge["installed"],
            "required": judge["required"],
            "finished_by_agent": finished_by_agent,
            "end_reason": reason,
            "seconds_from_first_command": round(now - self.first_cmd_wall, 1) if self.first_cmd_wall else None,
            "seconds_since_launch": round(now - self.created_wall, 1),
            "commands": len(issued),
            "blocked_or_unreachable": sum(h["status"] in ("blocked", "unreachable") for h in issued),
            "judge": judge,
        }
        (self.dir / "result.json").write_text(json.dumps(self.result, indent=2, ensure_ascii=False),
                                              encoding="utf-8")
        self.close()
        return self.result

    def close(self):
        for f in (self._events, self._traj):
            if not f.closed:
                f.close()
