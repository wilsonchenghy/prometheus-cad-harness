"""
Build-speed benchmark: build each program through the Studio runner (the same path as an agent's build) and report
wall time and the runner's per-phase timings, so a speed change is measured, not guessed.

    python -m cad_bench.speed_bench [program.py ...] [--repeat=2] [--out=speed.json]

Defaults to the multi-part projects in cad_bench/projects. The first repeat is cold for this process (the disk blend
cache may still be warm; set PROMETHEUS_CAD_CACHE to an empty directory for a fully cold run).
"""

from __future__ import annotations

import asyncio
import json
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from occ_services import studio  # noqa: E402


def bench(programs, repeat: int = 2):
    rows = []
    for prog in programs:
        code = Path(prog).read_text()
        for k in range(repeat):
            with tempfile.TemporaryDirectory() as d:
                t = time.time()
                res = asyncio.run(studio.build(code, Path(d)))
                rows.append({"program": Path(prog).name, "run": k + 1, "ok": bool(res.get("ok")),
                             "wall_s": round(time.time() - t, 1), "phases": res.get("timings") or {},
                             "feedback": len(studio.check_feedback(res)) if res.get("ok") else None})
                print(json.dumps(rows[-1]), flush=True)
    return rows


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    opts = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--"))
    progs = args or sorted(str(p) for p in (Path(__file__).parent / "projects").glob("*.py"))
    rows = bench(progs, int(opts.get("repeat", 2)))
    if "out" in opts:
        Path(opts["out"]).write_text(json.dumps(rows, indent=1))
