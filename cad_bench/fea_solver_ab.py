"""
STRUCTURE's FEA under two solvers, value by value: every design is built at the full tier once with the multigrid
(STRUCTURE_SOLVER=amg) and once with the default (PARDISO first when pypardiso is installed), and every reported
number of every load case is compared (stress, margin, deflection, cells, pitch, layers).

    python -m cad_bench.fea_solver_ab OUT.json [prog.py ...]      (default: the projects that declare STRUCTURE)
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
DEFAULT = ["cad_bench/projects/humanoid_arm_7dof.py", "cad_bench/projects/quadruped_sts.py",
           "cad_bench/projects/chair.py", "cad_bench/projects/hexa_racer.py"]
VALUES = ("part", "material", "pitch_mm", "cells", "vm_peak_MPa", "vm_p99_MPa", "at", "margin", "deflection_mm",
          "max_disp_mm", "across_layers_MPa", "layer_strength_MPa", "problems", "error")

CHILD = r'''
import asyncio, json, sys
sys.path.insert(0, ".")
from pathlib import Path
from occ_services import studio
code = Path(sys.argv[1]).read_text()
res = asyncio.run(studio.build(code, Path(sys.argv[2])))
print("@@" + json.dumps({"ok": res.get("ok"), "error": res.get("error"), "structure": res.get("structure"),
                         "timings": res.get("timings"), "build_s": res.get("build_s")}))
'''


def _build(prog: str, solver: str) -> dict:
    out = tempfile.mkdtemp(prefix="fea_ab_")
    env = {**os.environ, "STRUCTURE_SOLVER": solver, "PROMETHEUS_CHECK_STORE": "0",
           "STUDIO_BUILD_TIMEOUT": os.getenv("STUDIO_BUILD_TIMEOUT", "900"), "STUDIO_WARM": "0"}
    t = time.time()
    p = subprocess.run([sys.executable, "-c", CHILD, prog, out], cwd=BACKEND, env=env, capture_output=True, text=True)
    line = next((ln for ln in p.stdout.splitlines()[::-1] if ln.startswith("@@")), None)
    r = json.loads(line[2:]) if line else {"ok": False, "error": p.stderr[-400:]}
    r["wall_s"] = round(time.time() - t, 1)
    return r


def main(out: Path, progs) -> None:
    rows = []
    for prog in progs:
        a, b = _build(prog, "amg"), _build(prog, "auto")
        cases = []
        for ca, cb in zip(a.get("structure") or [], b.get("structure") or []):
            diff = {k: (ca.get(k), cb.get(k)) for k in VALUES if ca.get(k) != cb.get(k)}
            cases.append({"part": ca.get("part"), "solver": [ca.get("solver"), cb.get("solver")],
                          "solve_s": [ca.get("solve_s"), cb.get("solve_s")], "differs": diff})
        st = lambda r: (r.get("timings") or {}).get("structure")
        row = {"prog": prog, "ok": [a.get("ok"), b.get("ok")], "n_cases": [len(a.get("structure") or []),
                                                                            len(b.get("structure") or [])],
               "wall_s": [a["wall_s"], b["wall_s"]], "structure_s": [st(a), st(b)], "cases": cases}
        rows.append(row)
        print(json.dumps({k: row[k] for k in ("prog", "ok", "n_cases", "wall_s", "structure_s")}), flush=True)
        for c in cases:
            print("   ", json.dumps(c), flush=True)
        out.write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2:] or DEFAULT)
