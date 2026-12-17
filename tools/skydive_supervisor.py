"""Run Skydive (freefall --mode linux --interactive) against the panel on the invisible display,
for one episode or a series of episodes.

Runs inside WSL with python3, after tools/wsl_display.sh and tools/tunnel_win.py are up.

Per episode:
- The panel is reset (POST /api/reset) and the episode's prompt and run folder are read from
  /api/operator. The episode ends when the panel says it is over (DONE clicked, a wheel fell, or
  the panel's own time limit), when the per-episode time cap is reached, or on STOP.
- The whole episode is recorded with ffmpeg (pointer included) to <run>/screen_recording.mp4; a
  JPEG of the display is saved every SHOT_EVERY seconds into <run>/screens.

Why several connections per episode: in the first live run the service stopped accepting
actions after about 180 commands in one connection ("Too many desktop commands are awaiting
results"), although freefall had returned a result for every command. So each connection is
handed over to a fresh one before it reaches that count: once ROTATE_AT commands have run, the
supervisor waits for a quiet moment (no new command for QUIET_S and the arm idle), disconnects,
and reconnects with the same prompt plus a note that the task is being resumed. The simulation
is not reset between connections of one episode. If the error appears anyway, it reconnects at
once. If Skydive sends nothing for IDLE_S while the arm is idle, it gets one typed nudge; still
nothing after NUDGE_WAIT_S, a new connection.

Series results go to <series_dir>/summary.csv (one row per episode). A file named STOP in the
series folder ends the series cleanly after saving the current recording.

Usage:
  python3 skydive_supervisor.py series <series_dir> <task> <seed> <episodes> <cap_s>
"""
import csv
import json
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request

FF = os.environ.get("FREEFALL_BIN") or os.path.expanduser("~/freefall/freefall-v0.8.1-linux-x86_64/freefall")
API = "http://127.0.0.1:" + os.environ.get("PANEL_PORT_WSL", "8766")
SHOT_EVERY = 10
MAX_SESSIONS = 20
ROTATE_AT = 140          # commands per connection before handing over (limit seen at ~180)
HARD_ROTATE_AT = 165     # hand over even without a quiet moment
QUIET_S = 2.5
IDLE_S = 30              # no command for this long, arm idle, task not done -> typed nudge
NUDGE_WAIT_S = 30        # still nothing this long after a nudge -> new connection
HEARTBEAT_S = 120
NUDGE = "The task is not finished yet. Look at the page again and continue from where things are now."
RESUME_NOTE = ("\n\nResumed connection: nothing was reset. Check the page for the current state, "
               "then continue.")
# The service refuses a prompt longer than 2048 characters ("Invalid value for
# session.input[0].content[0].text"): 2037 was accepted, 2113 refused.
PROMPT_MAX = 2048


def with_resume_note(base):
    """The prompt for a later connection of the same episode, never over PROMPT_MAX."""
    room = PROMPT_MAX - len(base)
    if room >= len(RESUME_NOTE):
        return base + RESUME_NOTE
    short = "\n\nResumed: nothing was reset; continue."
    return base + short if room >= len(short) else base

ENV = dict(os.environ, DISPLAY=":99", XDG_SESSION_TYPE="x11")
ENV.pop("WAYLAND_DISPLAY", None)
LOGS = []


def log(msg):
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True)
    for f in LOGS:
        f.write(line + "\n")
        f.flush()


def get(path):
    try:
        return json.load(urllib.request.urlopen(API + path, timeout=5))
    except Exception:  # noqa: BLE001
        return None


def post(path, payload):
    req = urllib.request.Request(API + path, data=json.dumps(payload).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        return json.load(urllib.request.urlopen(req, timeout=30))
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "error": str(e)}


def to_wsl(path):
    p = path.replace("\\", "/")
    if len(p) > 1 and p[1] == ":":
        p = f"/mnt/{p[0].lower()}{p[2:]}"
    return p


def shooter(run, stop):
    os.makedirs(os.path.join(run, "screens"), exist_ok=True)
    i = 0
    while not stop.is_set():
        out = os.path.join(run, "screens", f"{i:04d}_{time.strftime('%H%M%S')}.jpg")
        subprocess.run(f"xwd -root -silent | convert xwd:- -quality 80 '{out}'", shell=True, env=ENV,
                       stderr=subprocess.DEVNULL)
        i += 1
        stop.wait(SHOT_EVERY)


def start_recording(run):
    mkv = os.path.join(run, "screen_recording.mkv")
    rec = subprocess.Popen(
        ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "x11grab", "-draw_mouse", "1",
         "-framerate", "10", "-video_size", "2048x1280", "-i", ":99", "-c:v", "libx264", "-preset", "veryfast",
         "-crf", "26", "-pix_fmt", "yuv420p", "-g", "20", mkv],
        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
        stderr=open(os.path.join(run, "screen_recording.log"), "w"), env=ENV)
    return rec, mkv


def stop_recording(rec, mkv):
    rec.send_signal(signal.SIGINT)
    try:
        rec.wait(timeout=20)
    except subprocess.TimeoutExpired:
        rec.kill()
    mp4 = mkv[:-4] + ".mp4"
    r = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", mkv, "-c", "copy",
                        "-movflags", "+faststart", mp4])
    if r.returncode == 0 and os.path.getsize(mp4) > 0:
        os.remove(mkv)
        return mp4
    return mkv


def heartbeat(tag, st, o):
    j = (o or {}).get("judge_live") or {}
    fit = next(iter((j.get("fits") or {}).values()), {})
    hist = (o or {}).get("history") or []
    log(f"{tag} heartbeat: {st['ready']} commands this connection, panel {str(hist[0])[:40] if hist else '-'}, "
        f"installed {j.get('installed')}/{j.get('required')}, "
        f"offset mm dx={1000 * fit.get('dx', 0):.0f} dy={1000 * fit.get('dy', 0):.0f} dz={1000 * fit.get('dz', 0):.0f}")


def run_session(run, tag, prompt, deadline, stop_files):
    """One freefall connection. Returns (result, commands, seconds); result is one of
    'over', 'rotate', 'limit', 'idle', 'ended', 'budget', 'stopped'."""
    timeout_s = max(30, deadline - time.time())
    out = open(os.path.join(run, f"freefall_stdout_{tag}.txt"), "w", encoding="utf-8")
    err = open(os.path.join(run, f"freefall_stderr_{tag}.txt"), "w", encoding="utf-8")
    cmd = [FF, "--mode", "linux", "--monitors", "primary", "--no-mic", "--no-overlay", "--no-planner",
           "--interactive", "--timeout", str(int(timeout_s)),
           "--trace", os.path.join(run, f"freefall_trace_{tag}.jsonl"), "--prompt", prompt]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, env=ENV,
                         text=True, bufsize=1)
    st = {"ready": 0, "last_cmd": time.time(), "limit": False, "disconnected": False}

    def reader():
        for line in p.stdout:
            out.write(line)
            out.flush()
            k = line.count('"op":"ready"')
            if k:
                st["ready"] += k
                st["last_cmd"] = time.time()
            if '"limit_exceeded"' in line:
                st["limit"] = True
            if "[DISCONNECTED]" in line:
                st["disconnected"] = True
            if "[SKYDIVE TEXT]" in line:
                log(f"{tag} Skydive says: {line.split('[SKYDIVE TEXT]', 1)[1].strip()[:300]}")

    threading.Thread(target=reader, daemon=True).start()
    log(f"{tag} started, {int(timeout_s)} s left")
    t_start = time.time()
    next_beat = t_start + HEARTBEAT_S
    nudged_at = None
    nudges = 0
    while True:
        now = time.time()
        if p.poll() is not None:
            result = "ended"
            break
        if now >= deadline:
            result = "budget"
            break
        if any(os.path.exists(f) for f in stop_files):
            result = "stopped"
            break
        o = get("/api/operator")
        if o and o.get("over"):
            result = "over"
            break
        if now >= next_beat:
            heartbeat(tag, st, o)
            next_beat = now + HEARTBEAT_S
        if st["limit"]:
            log(f"{tag} limit_exceeded after {st['ready']} commands -> reconnecting")
            result = "limit"
            break
        if st["disconnected"]:
            result = "ended"
            break
        arm_idle = (o or {}).get("status") == "IDLE"
        if nudged_at is not None and st["last_cmd"] > nudged_at:
            nudged_at = None                      # Skydive picked up again
        if nudged_at is None and arm_idle and now - st["last_cmd"] >= IDLE_S:
            if nudges >= 2:
                log(f"{tag} idle again after {nudges} nudges -> new connection")
                result = "idle"
                break
            log(f"{tag} no action for {now - st['last_cmd']:.0f} s -> nudge")
            try:
                p.stdin.write(NUDGE + "\n")
                p.stdin.flush()
            except OSError:
                pass
            nudged_at = now
            nudges += 1
        elif nudged_at is not None and now - nudged_at >= NUDGE_WAIT_S:
            log(f"{tag} no action {NUDGE_WAIT_S} s after the nudge -> new connection")
            result = "idle"
            break
        if st["ready"] >= ROTATE_AT:
            quiet = now - st["last_cmd"] >= QUIET_S and arm_idle
            if quiet or st["ready"] >= HARD_ROTATE_AT:
                log(f"{tag} handing over after {st['ready']} commands")
                result = "rotate"
                break
        time.sleep(0.5)
    if p.poll() is None:
        try:
            p.stdin.write("/quit\n")
            p.stdin.flush()
        except OSError:
            pass
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(timeout=10)
    secs = time.time() - t_start
    log(f"{tag} finished: {result} after {secs:.0f} s, {st['ready']} commands")
    out.close()
    err.close()
    return result, st["ready"], secs


def run_episode(ep, task, seed, cap_s, stop_files):
    """Reset the panel, run one episode, return a summary row."""
    prev = (get("/api/operator") or {}).get("run_dir")
    post("/api/reset", {"task": task, "seed": seed})
    o = None
    for _ in range(60):                       # reset can take longer than the API's 3 s answer
        time.sleep(1)
        o = get("/api/operator")
        if o and o.get("run_dir") != prev and not o.get("over") and o.get("status") == "IDLE":
            break
    else:
        return {"episode": ep, "outcome": "reset failed"}
    run = to_wsl(o["run_dir"])
    base = o["prompt"].replace("\r", "").strip()
    if len(base) > PROMPT_MAX:
        log(f"episode {ep}: the panel's prompt has {len(base)} characters; Skydive refuses more than {PROMPT_MAX}")
    elog = open(os.path.join(run, "supervisor_log.txt"), "a", encoding="utf-8")
    LOGS.append(elog)
    log(f"episode {ep}: {task} seed {seed} -> {os.path.basename(run)}")
    stop = threading.Event()
    rec, mkv = start_recording(run)
    threading.Thread(target=shooter, args=(run, stop), daemon=True).start()
    t0 = time.time()
    deadline = t0 + cap_s
    sessions, commands, quick_fail, end = 0, 0, 0, "cap"
    try:
        while sessions < MAX_SESSIONS:
            if deadline - time.time() < 20:
                end = "cap"
                break
            o = get("/api/operator")
            if o and o.get("over"):
                end = "panel"
                break
            sessions += 1
            res, n, secs = run_session(run, f"e{ep}s{sessions}", base if sessions == 1 else with_resume_note(base),
                                       deadline, stop_files)
            commands += n
            if res == "over":
                end = "panel"
                break
            if res in ("budget", "stopped"):
                end = "cap" if res == "budget" else "stopped"
                break
            quick_fail = quick_fail + 1 if (n == 0 and secs < 20) else 0
            if quick_fail >= 2:
                end = "connect failed"
                log(f"episode {ep}: two connections failed in a row, see freefall_stderr_*.txt")
                break
            time.sleep(1)
    finally:
        time.sleep(2)
        o = get("/api/operator") or {}
        stop.set()
        subprocess.run(f"xwd -root -silent | convert xwd:- -quality 90 '{run}/screens/final.jpg'", shell=True,
                       env=ENV, stderr=subprocess.DEVNULL)
        video = stop_recording(rec, mkv)
    res = o.get("result") or {}
    judge = o.get("judge_live") or res.get("judge") or {}
    if end == "panel":
        outcome = "PASS" if res.get("passed") else "FAIL"
        reason = res.get("end_reason", "")
    else:
        outcome = "PASS" if judge.get("passed") else ("INSTALLED, no DONE" if judge.get("installed") else "FAIL")
        reason = {"cap": f"per-episode cap {cap_s:.0f}s", "stopped": "stopped by operator",
                  "connect failed": "Skydive connection failed"}[end]
    row = {"episode": ep, "outcome": outcome, "reason": reason, "installed": judge.get("installed"),
           "seconds": round(time.time() - t0), "connections": sessions, "skydive_commands": commands,
           "panel_commands": res.get("commands", ""), "run_dir": os.path.basename(run),
           "video": os.path.basename(video)}
    log(f"episode {ep} result: {outcome} ({reason}), {row['seconds']} s, {sessions} connections")
    LOGS.remove(elog)
    elog.close()
    return row, end


def series(series_dir, task, seed, episodes, cap_s):
    os.makedirs(series_dir, exist_ok=True)
    slog = open(os.path.join(series_dir, "series_log.txt"), "a", encoding="utf-8")
    LOGS.append(slog)
    summary = os.path.join(series_dir, "summary.csv")
    fields = ["episode", "outcome", "reason", "installed", "seconds", "connections", "skydive_commands",
              "panel_commands", "run_dir", "video"]
    new = not os.path.exists(summary)
    stop_file = os.path.join(series_dir, "STOP")
    log(f"series start: {episodes} episodes of {task} seed {seed}, cap {cap_s:.0f} s each")
    passes = 0
    for ep in range(1, episodes + 1):
        if os.path.exists(stop_file):
            log("series stopped by operator")
            break
        out = run_episode(ep, task, seed, cap_s, [stop_file])
        if isinstance(out, dict):           # reset failed
            log(f"episode {ep}: panel reset failed, ending series")
            break
        row, end = out
        with open(summary, "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            if new:
                w.writeheader()
                new = False
            w.writerow(row)
        passes += row["outcome"] == "PASS"
        log(f"series so far: {passes}/{ep} passed")
        if end in ("stopped", "connect failed"):
            log(f"series ended early: {end}")
            break
        time.sleep(3)
    log(f"series end: {passes} passed")


if __name__ == "__main__":
    if len(sys.argv) == 7 and sys.argv[1] == "series":
        series(sys.argv[2], sys.argv[3], int(sys.argv[4]), int(sys.argv[5]), float(sys.argv[6]))
    else:
        sys.exit(__doc__)
