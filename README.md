# skydive-car-assembly

A simulated workbench for testing OpenAI Skydive (or any computer-use agent) on a precise manipulation task. A Franka Panda in Isaac Sim 6.2 assembles a small toy car. The arm can only be driven through buttons on a web panel, so the agent watches the camera views in a browser and clicks to move the gripper.

![The panel the agent sees](docs/images/panel.jpg)

**Result:** in `upright_wheel` the agent picks up a wheel and puts it on an upright motor shaft. Skydive passed 20 of 20 episodes. Each episode took a median of 118 s and 56 clicks. The wheel's centre ended a median of 0.2 mm from the shaft axis.

## Requirements

- Windows with an NVIDIA GPU. Tested on an RTX 5070 Ti Laptop GPU (12 GB).
- Isaac Sim 6.2. `run_sim.bat` uses `C:\isim\env\python.exe` by default; set `ISAAC_PY` to use a different Python.
- An internet connection, because the Franka model loads from NVIDIA's asset server.
- The first launch compiles shaders, which takes 2–3 min.

`run_sim.bat` sets `OMNI_KIT_ACCEPT_EULA=YES`. Running it means you accept the NVIDIA Omniverse EULA.

## Run the simulator

```
run_sim.bat --task upright_wheel --seed 0
```

- **Panel for the agent:** http://127.0.0.1:8765/
- **Operator page** (live score, prompt to copy, reset, change task): http://127.0.0.1:8765/operator. Don't show this page to the agent.
- The agent prompt is printed in the terminal and can be copied from the operator page.

| Task | What the agent has to do |
|---|---|
| `upright_wheel` | Put the front-left wheel on an upright shaft. The car is already standing on its side. |
| `one_wheel` | Put one wheel on a car that sits flat. |
| `flip_wheel` | Push a lever to stand the car up, then fit the wheel. |
| `wheels` / `modules` / `full` | Fit 4 wheels / the battery, controller and sensor / all 7 parts. |

Options:

| Option | Effect |
|---|---|
| `--seed N` | Changes where the parts start. |
| `--lang zh` | Writes the prompt in Chinese. |
| `--host 0.0.0.0` | Opens the panel to the LAN, for example to a Mac running Skydive in the ChatGPT app. |
| `--time-limit S` | Episode time limit in seconds. |
| `--gui` | Also opens the Isaac Sim window. |

## Run Skydive headless in WSL

[freefall](https://github.com/colonelpanic8/freefall) is an unofficial Skydive client. It runs here against an invisible Xvfb display inside WSL, so the agent only ever sees the panel and never touches your desktop. You need a ChatGPT account with Skydive access; other accounts get `HTTP 403`.

1. Start the simulator with `run_sim.bat --task upright_wheel`.
2. On Windows, start the port relay: `python tools\tunnel_win.py`. WSL cannot reach Windows' 127.0.0.1, so this relay connects to WSL from the Windows side.
3. In WSL, start the invisible display: `bash tools/wsl_display.sh`. This starts Xvfb `:99` at 2048×1280 with the panel full screen in Chrome.
4. Log in to freefall:
   1. On Windows, run `freefall.exe --login`.
   2. Copy `%LOCALAPPDATA%\freefall\auth.json` to `~/.local/state/freefall/auth.json` in WSL.
   3. Put the Linux binary at `~/freefall/freefall-v0.8.1-linux-x86_64/freefall`, or set `FREEFALL_BIN` to wherever it is.
5. Run a series in WSL from the repo folder: `python3 tools/skydive_supervisor.py series runs/my_series upright_wheel 0 20 900`. The arguments are task, seed, episodes and per-episode cap in seconds.
   - Each episode is reset through the panel and recorded.
   - Results go to `runs/my_series/summary.csv`.
   - To stop cleanly, create a file named `STOP` in `runs/my_series/`.
6. Optional live view: run `bash tools/wsl_live_view.sh` in WSL, then open http://localhost:6080/vnc.html?autoconnect=1&view_only=1&resize=scale.

WSL packages: `xvfb x11-utils imagemagick ffmpeg x11vnc novnc python3-websockify libpipewire-0.3-0 libopus0 google-chrome-stable`.

Each episode writes a folder `runs/<time>_<task>_seed<N>/` containing:

- `screen_recording.mp4`
- `events.jsonl` (every click and its result)
- `trajectory.csv`
- `result.json`
- the freefall traces

To get the statistics, run `python tools/analyze_series.py my_series` for phases, step sizes and precision, and `python tools/latency_series.py my_series` for latency. Both need only numpy.

## Tests

- `python tools\test_fake.py` tests the logic without Isaac. It needs numpy and pillow.
- `%ISAAC_PY% tools\isaac_selfcheck.py --tasks upright_wheel:0` runs a scripted assembler that uses only the panel buttons, in Isaac, headless. Set `OMNI_KIT_ACCEPT_EULA=YES` first. It saves camera images to `previews/`.

## What is physics and what is assisted

- **Physics (PhysX):** the arm and its joint drives, the friction grasp and collisions. Parts can slip out of the gripper and fall.
- **Snap fit:** when a part is released within tolerance, it locks into its mounted pose. The tolerance for a wheel is 6 mm and 10°. This tests seeing and aligning, not force-controlled insertion.
- **Visual-only shaft:** the motor shaft has no collision shape.
- **Dropped wheel:** if a wheel lands on the bench, the episode ends as a fail.

## Layout

| Path | What's there |
|---|---|
| `run_sim.py` | Entry point: runs the simulator and the web server |
| `assembly/` | Scene, parts, IK and button control, fit checking and scoring, prompts, Isaac backend |
| `web/` | Agent panel (`index.html`) and operator page (`operator.html`) |
| `tools/` | Self-check, tests, WSL/freefall scripts, analysis scripts |
| `tools/dev/` | One-off debugging scripts |
