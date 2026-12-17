"""Run the scripted assembler against the fake backend (no Isaac Sim)."""
import sys, time, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from assembly.server import Shared
from assembly.session import Session
from fake_backend import FakeBackend
from oracle import Oracle

for task, seed in [("full", 0), ("full", 3), ("full", 11), ("modules", 7), ("wheels", 5),
                   ("flip_wheel", 0), ("flip_wheel", 2), ("upright_wheel", 0), ("upright_wheel", 3)]:
    s = Session(FakeBackend(), Shared(), ["scene", "wrist", "side", "top"], runs=tempfile.mkdtemp())
    s.reset(task, seed)
    t = time.time()
    j = Oracle(s, log=lambda m: None).assemble()
    print(f"{task} seed {seed}: {j['installed']}/{j['required']} installed, missing {j['missing']}, "
          f"{len(s.exec.history)} presses, sim {s.b.time():.0f}s, wall {time.time()-t:.1f}s")
    for n, f in j["fits"].items(): print("   ", n, f)
