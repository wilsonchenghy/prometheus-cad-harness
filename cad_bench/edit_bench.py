"""
Edit benchmark: how long the interactive loop takes from a saved edit to the new model on screen and to the checks.

    python -m cad_bench.edit_bench prog.py --set FOOT_R=12.5 [--tier quick|look|full] [--no-render] [--out=dir]
           [--cold]    (--cold: STUDIO_WARM=0 PROMETHEUS_INCR=0, the old path, for the before number)

It copies the program next to itself (hidden name, removed after), runs the watch mode's first round on it (the
"before" state: a warm cache when it has been built before), then applies the edit (each NAME=VALUE replaces the
top-level assignment ``NAME = ...``) and times the second round: save -> geometry event (the model can be shown),
-> checked (every check done), -> done (renders too). Prints one JSON line per round.
"""
from __future__ import annotations

import json
import os
import re
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))


def apply_edits(text: str, edits) -> str:
    for k, v in edits:
        pat = re.compile(rf"^({re.escape(k)}\s*=\s*)([^#\n]*?)(\s*(#.*)?)$", re.M)
        if not pat.search(text):
            raise SystemExit(f"edit_bench: no top-level '{k} = ...' in the program")
        text = pat.sub(lambda m: m.group(1) + v + m.group(3), text, count=1)
    return text


def main(argv) -> int:
    args = [a for a in argv if not a.startswith("--")]
    opt = lambda k, d=None: next((a.split("=", 1)[1] for a in argv if a.startswith(f"--{k}=")), d)
    edits = [tuple(a.split("=", 2)[1:]) for a in argv if a.startswith("--set=")]
    edits += [tuple(argv[i + 1].split("=", 1)) for i, a in enumerate(argv) if a == "--set"]
    args = [a for a in args if not any(a == f"{k}={v}" for k, v in edits)]
    if "--cold" in argv:
        os.environ["STUDIO_WARM"] = "0"
        os.environ["PROMETHEUS_INCR"] = "0"
    from cad_bench.watch import Watcher
    prog = Path(args[0]).resolve()
    copy = prog.with_name(f".{prog.stem}_editbench_{os.getpid()}.py")
    copy.write_text(prog.read_text())
    import signal
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))     # (a timeout's kill still removes the copy)
    out = Path(opt("out") or tempfile.mkdtemp(prefix="editbench_"))
    marks = {}

    def on_event(r):
        marks.setdefault((r["round"], r["event"]), time.time())
        if r["event"] == "done":
            marks[(r["round"], "timings")] = r.get("timings")
            marks[(r["round"], "n_feedback")] = len(r.get("feedback") or [])
    w = Watcher(str(copy), str(out), tier=opt("tier", "quick"), render="--no-render" not in argv, on_event=on_event)
    rows = []
    try:
        th = threading.Thread(target=w.run, daemon=True)
        t_start = time.time()
        th.start()
        n0 = w.n + 1

        def wait(n, ev, limit=3600):
            t = time.time()
            while (n, ev) not in marks and (n, "cancelled") not in marks and (n, "error") not in marks:
                if time.time() - t > limit:
                    raise SystemExit(f"edit_bench: no {ev} for round {n}")
                time.sleep(0.05)

        def row(n, t_save, label):
            r = {"round": label, "program": prog.name, "tier": w.tier,
                 "warm": os.environ.get("STUDIO_WARM", "1") != "0", "incr": os.environ.get("PROMETHEUS_INCR", "1") != "0"}
            for ev in ("program", "geometry", "look", "checked", "done"):
                if (n, ev) in marks:
                    r[f"to_{ev}_s"] = round(marks[(n, ev)] - t_save, 2)
            r["n_feedback"] = marks.get((n, "n_feedback"))
            r["timings"] = marks.get((n, "timings"))
            print(json.dumps(r), flush=True)
            return r
        wait(n0, "done")
        rows.append(row(n0, t_start, "first"))
        if edits:
            time.sleep(0.5)
            t_save = time.time()
            copy.write_text(apply_edits(copy.read_text(), edits))
            wait(n0 + 1, "done")
            rows.append(row(n0 + 1, t_save, "edit " + ",".join(f"{k}={v}" for k, v in edits)))
    finally:
        w.cancel()
        try:
            copy.unlink()
        except OSError:
            pass
    if opt("json"):
        Path(opt("json")).write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
