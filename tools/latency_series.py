"""Latency of a Skydive series, from the logs already written (no extra run needed).

    python tools/latency_series.py series_20261216_upright_wheel_x20 [episodes, e.g. 2 or 2,12]

Skydive side (freefall trace, client clock):
  frame_to_action  video frame captured on this machine -> Skydive's command arrives here.
                   Uses input_video_capture_ntp_ms that Skydive attaches to a command: the
                   capture time of the frame it acted on. This is perception + decision + both
                   network legs.
  execute          command arrives -> the click is done on the virtual screen.
  click_interval   one click batch -> the next.
Robot side (panel log + trajectory, panel clock):
  motion           panel command -> the gripper stops moving (moves only), in wall seconds.
  reaction         gripper stops -> next panel command: what Skydive adds on top of the robot.
"""
import csv
import json
import statistics as st
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
NTP_UNIX_OFFSET_S = 2208988800
MOVES = {"forward", "back", "left", "right", "up", "down"}

series = ROOT / "runs" / sys.argv[1]
rows = list(csv.DictReader(open(series / "summary.csv")))
ONLY = {int(x) for x in sys.argv[2].split(",")} if len(sys.argv) > 2 else None
if ONLY:
    rows = [r for r in rows if int(r["episode"]) in ONLY]
agg = {k: [] for k in ("frame_to_action", "execute", "click_interval", "motion", "reaction")}
motion_by_size = {}
per_ep = []
for r in rows:
    d = ROOT / "runs" / r["run_dir"]
    f2a, exe, ivl = [], [], []
    for f in sorted(d.glob("freefall_trace_*.jsonl")):
        sent = {}
        last_click = None
        for line in open(f):
            e = json.loads(line)
            ev = e.get("event")
            if not isinstance(ev, dict):
                continue
            if e.get("dir") == "in" and ev.get("type") == "computer.commands":
                ups = ev.get("updates", [])
                caps = [u.get("input_video_capture_ntp_ms", 0) for u in ups if u.get("input_video_capture_ntp_ms")]
                if caps:
                    f2a.append(e["ts"] - (max(caps) / 1000.0 - NTP_UNIX_OFFSET_S))
                for u in ups:
                    sent[u["command_id"]] = e["ts"]
                if any(u.get("command", {}).get("type") == "computer.click" for u in ups):
                    if last_click is not None:
                        ivl.append(e["ts"] - last_click)
                    last_click = e["ts"]
            elif e.get("dir") == "out" and ev.get("type") == "computer.command.results":
                for res in ev.get("results", []):
                    t0 = sent.pop(res["command_id"], None)
                    if t0 is not None:
                        exe.append(e["ts"] - t0)
    ev = [json.loads(l) for l in open(d / "events.jsonl")]
    cmds = [e for e in ev if e["event"] == "command"]
    tr = np.genfromtxt(d / "trajectory.csv", delimiter=",", names=True)
    ts = tr["sim_time"]
    ee = np.column_stack([tr["ee_x"], tr["ee_y"], tr["ee_z"]])
    step = np.r_[0.0, np.linalg.norm(np.diff(ee, axis=0), axis=1)]
    mot, rea = [], []
    for i, c in enumerate(cmds):
        if c["action"] not in MOVES or i + 1 >= len(cmds):
            continue
        nxt = cmds[i + 1]
        rate = (nxt["sim_time"] - c["sim_time"]) / max(nxt["wall"] - c["wall"], 1e-6)   # sim s per wall s here
        j = np.searchsorted(ts, c["sim_time"])
        k_end = np.searchsorted(ts, nxt["sim_time"])
        moved = np.cumsum(step[j:k_end])
        if len(moved) < 3 or moved[-1] < 0.001:
            continue                                   # blocked, or no samples
        still = np.nonzero((step[j + 1:k_end] < 0.0002) & (moved[1:] > 0.7 * moved[-1]))[0]
        if not len(still):
            continue
        t_stop = ts[j + 1 + still[0]]
        m = (t_stop - c["sim_time"]) / rate
        mot.append(m)
        rea.append(nxt["wall"] - c["wall"] - m)
        motion_by_size.setdefault(c["amount"], []).append(m)
    for k, v in (("frame_to_action", f2a), ("execute", exe), ("click_interval", ivl), ("motion", mot),
                 ("reaction", rea)):
        agg[k] += v
    per_ep.append((int(r["episode"]), st.median(f2a) if f2a else None, st.median(mot) if mot else None,
                   st.median(rea) if rea else None, len(f2a)))


def line(name, v, unit="s"):
    v = np.asarray(v)
    print(f"{name:16s} n={len(v):5d}  p5 {np.percentile(v, 5):.3f}  median {np.median(v):.3f}  "
          f"mean {v.mean():.3f}  p95 {np.percentile(v, 95):.3f}  max {v.max():.3f} {unit}")


print(f"series {series.name}: {len(rows)} episodes")
for k, v in agg.items():
    if v:
        line(k, v)
for size in sorted(motion_by_size):
    line(f"motion {size:.0f} mm", motion_by_size[size])
print("per episode (ep, median frame_to_action, median motion, median reaction, n frames-tagged):")
for p in per_ep:
    print("  ", p[0], *(f"{x:.3f}" if isinstance(x, float) else x for x in p[1:]))
if not ONLY:
    json.dump({k: [round(x, 4) for x in v] for k, v in agg.items()}, open(series / "latency.json", "w"))
