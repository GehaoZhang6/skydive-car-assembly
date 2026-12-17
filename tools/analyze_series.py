"""Numbers for one Skydive series of `upright_wheel` (or `flip_wheel`): phases, step sizes, precision.

    python tools/analyze_series.py series_20261216_upright_wheel_x20

Reads runs/<series>/summary.csv and each run's events.jsonl and trajectory.csv; writes
runs/<series>/analysis.json and prints a summary. No simulator needed (numpy only).

Phases of a run (wall seconds, from the first panel command):
  to_grasp   until the 'close' that picked the wheel up (the last close before it rose 10 mm)
  transport  until the wheel is within 10 mm of the front-left shaft, seen from above
  fine       until the gripper is opened over the shaft
  after      until DONE
Precision is the fit logged when the wheel clicked in, in the car's frame: the shaft runs along
the car's y axis, so dx and dz are the in-plane errors and dy is how far the wheel sits along it.
"""
import csv
import json
import math
import statistics as st
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from assembly.layout import FLIP_DEG, chassis_pose  # noqa: E402
from assembly.parts import PART_BY_NAME  # noqa: E402

MOVES = ("forward", "back", "left", "right", "up", "down")


def target():
    cp, cR = chassis_pose(FLIP_DEG)
    return cp + cR @ np.array(PART_BY_NAME["wheel_fl"].target_xyz)


def analyse_run(d: Path, tgt) -> dict:
    ev = [json.loads(l) for l in open(d / "events.jsonl")]
    cmds = [e for e in ev if e["event"] == "command"]
    sim2wall = np.array([(e["sim_time"], e["wall"]) for e in ev])

    def wall(t):
        return float(np.interp(t, sim2wall[:, 0], sim2wall[:, 1]))

    tr = np.genfromtxt(d / "trajectory.csv", delimiter=",", names=True)
    t = tr["sim_time"]
    w = np.column_stack([tr["wheel_fl_x"], tr["wheel_fl_y"], tr["wheel_fl_z"]])
    ee = np.column_stack([tr["ee_x"], tr["ee_y"], tr["ee_z"]])
    lifted = np.nonzero(w[:, 2] > w[0, 2] + 0.01)[0]
    i_lift = int(lifted[0]) if len(lifted) else None
    inst = next((e for e in ev if e["event"] == "installed"), None)
    done = next((e for e in ev if e["event"] == "done"), None)
    closes = [e for e in cmds if e["action"] == "close" and (i_lift is None or e["sim_time"] <= t[i_lift])]
    grasp = closes[-1] if closes and i_lift is not None else None
    xy_err = np.linalg.norm(w[:, :2] - tgt[:2], axis=1)
    near = np.nonzero((xy_err < 0.010) & (np.arange(len(t)) >= (i_lift or 0)))[0] if i_lift is not None else []
    t_near = float(t[near[0]]) if len(near) else None
    release = next((e for e in cmds if e["action"] == "open" and grasp and e["sim_time"] > grasp["sim_time"]), None)
    first = cmds[0]["wall"] if cmds else 0.0
    moves = [e for e in cmds if e["action"] in MOVES]
    fine = [e for e in cmds if t_near is not None and release and t_near <= e["sim_time"] < release["sim_time"]]
    off = (w[min(i_lift + 5, len(w) - 1)] - ee[min(i_lift + 5, len(w) - 1)]) if i_lift is not None else None
    fit = inst["fit"] if inst else None
    return dict(
        total=done["wall"] - first if done else None,
        to_grasp=wall(grasp["sim_time"]) - first if grasp else None,
        transport=wall(t_near) - wall(grasp["sim_time"]) if grasp and t_near is not None else None,
        fine=wall(release["sim_time"]) - wall(t_near) if t_near is not None and release else None,
        after=done["wall"] - wall(release["sim_time"]) if done and release else None,
        n_cmd=len(cmds),
        sizes={str(k): v for k, v in Counter(e["amount"] for e in moves).items()},
        acts=dict(Counter(e["action"] for e in cmds)),
        n_fine=len(fine),
        fit=fit,
        in_plane_mm=round(math.hypot(fit["dx"], fit["dz"]) * 1000, 2) if fit else None,
        grasp_off_mm=(off * 1000).round(1).tolist() if off is not None else None,
        sec_per_cmd=(done["wall"] - first) / len(cmds) if done and cmds else None,
    )


def main():
    series = ROOT / "runs" / sys.argv[1]
    tgt = target()
    rows = list(csv.DictReader(open(series / "summary.csv")))
    out = []
    for r in rows:
        res = analyse_run(ROOT / "runs" / r["run_dir"], tgt)
        res.update(ep=int(r["episode"]), outcome=r["outcome"], reason=r["reason"])
        out.append(res)
    json.dump(out, open(series / "analysis.json", "w"), indent=1)

    def stats(key):
        v = [o[key] for o in out if o.get(key) is not None]
        if not v:
            return "-"
        return f"min {min(v):.1f}  median {st.median(v):.1f}  max {max(v):.1f}"

    print(f"{series.name}: {len(out)} episodes, {sum(o['outcome'] == 'PASS' for o in out)} passed")
    for k in ("total", "to_grasp", "transport", "fine", "after", "n_cmd", "n_fine", "sec_per_cmd", "in_plane_mm"):
        print(f"  {k:12s} {stats(k)}")
    sizes = Counter()
    for o in out:
        sizes.update(o["sizes"])
    n = sum(sizes.values()) or 1
    print("  move steps   " + ", ".join(f"{k} mm: {v} ({100 * v / n:.0f}%)" for k, v in sorted(sizes.items(), key=lambda kv: float(kv[0]))))
    print("  per episode:")
    for o in out:
        f = o["fit"]
        fit = f"in-plane {o['in_plane_mm']:.2f} mm (dx {f['dx'] * 1000:.1f}, dz {f['dz'] * 1000:.1f})" if f else "-"
        tot = f"{o['total']:.0f} s" if o["total"] is not None else "-"
        print(f"    {o['ep']:2d} {o['outcome']:4s} {tot:>6s} {o['n_cmd']:3d} cmds  {fit}  {o['reason']}")


if __name__ == "__main__":
    main()
