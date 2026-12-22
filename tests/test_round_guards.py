"""The build's CPU guard (memguard.Budget: CPU seconds of the job's process tree, scaled with the design's parts and
poses, not the wall clock) and the viewer's idle exit / no browser tab for an unattended run."""
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(BACKEND), str(BACKEND / "occ_services")]

import memguard  # noqa: E402
from cad_bench import studio_view as sv  # noqa: E402


def test_design_scale_grows_with_parts_and_poses():
    assert memguard.design_scale(10, 5) == 1.0
    assert memguard.design_scale(160, 12) == 2.0
    assert memguard.design_scale(80, 48) == 2.0
    assert memguard.design_scale(10_000, 10_000) == memguard.MAX_SCALE


def test_budget_counts_cpu_not_wall(tmp_path):
    """a sleeping job is never stopped by the CPU limit; a spinning one is, once its CPU seconds pass it; the design's
    scale (the runner's "program" event) raises the limit"""
    sleeper = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
    b = memguard.Budget(lambda: sleeper.pid, sleeper.kill, cpu_s=1.0, poll_s=0.2, wall_factor=100)
    time.sleep(2.5)
    assert b.tripped is None and sleeper.poll() is None
    b.stop()
    sleeper.kill()
    ev = tmp_path / "ev.jsonl"
    ev.write_text(json.dumps({"event": "program", "n_parts": 300, "scale": 3.0}) + "\n")
    spin = subprocess.Popen([sys.executable, "-c", "while True: pass"])
    b = memguard.Budget(lambda: spin.pid, spin.kill, cpu_s=1.0, events_path=str(ev), poll_s=0.2, wall_factor=100)
    t0 = time.time()
    spin.wait(timeout=60)
    assert b.tripped and "CPU" in b.tripped and b.scale == 3.0
    assert time.time() - t0 >= 2.5                       # (3 x 1 s of CPU, not 1 s)


def test_unattended_runs_open_no_browser(monkeypatch):
    monkeypatch.delenv("PROMETHEUS_OPEN_BROWSER", raising=False)
    monkeypatch.setenv("PROMETHEUS_NO_VIEW", "1")
    assert sv.unattended()
    monkeypatch.delenv("PROMETHEUS_NO_VIEW")
    r = subprocess.run([sys.executable, "-c", "from cad_bench import studio_view as sv; print(sv.unattended())"],
                       cwd=BACKEND, capture_output=True, text=True, stdin=subprocess.DEVNULL,
                       env={k: v for k, v in os.environ.items() if k != "PROMETHEUS_NO_VIEW"})
    assert r.stdout.strip() == "True"                    # (no terminal on stdin, stdout or stderr: an agent's command)
    monkeypatch.setenv("PROMETHEUS_OPEN_BROWSER", "1")
    assert not sv.unattended()


def test_viewer_exits_when_idle(tmp_path, monkeypatch):
    """no page connected and no build: the viewer stops after STUDIO_VIEW_IDLE_MIN and clears its address"""
    monkeypatch.setenv("STUDIO_VIEW_IDLE_MIN", "0.03")   # (1.8 s)
    prog = tmp_path / "p.py"
    prog.write_text("from build123d import Box\nparts = {'a': Box(1, 1, 1)}\n")
    out = tmp_path / "out"
    done = threading.Event()

    def run():
        sv.serve(str(prog), str(out), open_browser=False, block=True, watch=False, checks=False, renders=False,
                 build_first=False)
        done.set()
    threading.Thread(target=run, daemon=True).start()
    t0 = time.time()
    while not (out / "viewer.json").exists() and time.time() - t0 < 10:
        time.sleep(0.05)
    assert (out / "viewer.json").exists()
    assert done.wait(30), "the idle viewer did not exit"
    assert time.time() - t0 >= 1.5 and not (out / "viewer.json").exists()


def test_scdesign_saves_again_until_the_model_cache_is_kept(tmp_path, monkeypatch):
    """SolidCraft leaves its model cache out of a save made while it still checks an imported part (then every open
    rebuilds the whole timeline: the actuator 65 s an open, 0.3 s with it): Design.save saves again once it is done"""
    import scdesign
    monkeypatch.setenv("SCDESIGN_CACHE_WAIT_S", "10")

    class Fake:
        def __init__(self):
            self.n = 0

        def call(self, tool, **kw):                     # (save lists the bodies: the paint, the made-parts guard)
            return {"bodies": []}

        def batch(self, commands, **kw):                # (the paint's appearance batch: nothing to paint)
            return [{} for _ in commands]

        def save(self, path, overwrite=True):
            self.n += 1
            if self.n < 3:
                why = "Model cache not saved: an imported file's parts were still being checked (a save once the check ends keeps it)"
                return {"path": path, "cache_not_saved": why, "warnings": [why]}
            return {"path": path, "bytes": 10}

    f = Fake()
    d = scdesign.Design(session=f)
    got = d.save(tmp_path / "x.sc")
    assert f.n == 3 and "cache_not_saved" not in got and not d.notes

    class Never(Fake):                                   # another reason (a failing feature): saved once, noted
        def save(self, path, overwrite=True):
            self.n += 1
            return {"path": path, "cache_not_saved": "Model cache not saved: feature F has an error"}
    g = Never()
    d = scdesign.Design(session=g)
    d.save(tmp_path / "y.sc")
    assert g.n == 1 and d.notes and "feature F" in d.notes[0]["cache_not_saved"]
