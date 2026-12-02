"""
Check and time the reactive re-execution (occ_services/reactive.py) on a design program, in one process:

    python -m cad_bench.reactive_bench prog.py [NAME=V ...] [--auto=N] [--json=out.json]

Runs the program reactively, again unchanged, then each edit (NAME=V replaces the top-level ``NAME = ...``;
``--auto=N``: N numeric parameters picked across the file, each raised 5 %), and after every reactive run a plain full
run of the same code in a fresh namespace. Each part is compared by its geometry fingerprint (incr_cache.strong_key:
every vertex, face samples and placement), volume and face count, and the fillet report must match. A part whose
fingerprint differs with the same volume and face count and every vertex within 1e-6 mm of the full run's is reported
as within tolerance, not a difference (some program steps are not bit-stable run to run, e.g. a cable sweep: two plain
full runs differ the same way); one that plain full runs of the same code do not agree on either (same volume and
faces) is reported as such. Prints one JSON
line per run; exit 1 if any run differs.
"""
from __future__ import annotations

import ast
import contextlib
import io
import json
import os
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))


def auto_edits(code: str, n: int):
    tree = ast.parse(code)
    cand = []
    for st in tree.body:
        if isinstance(st, ast.Assign) and len(st.targets) == 1 and isinstance(st.targets[0], ast.Name) \
                and isinstance(st.value, ast.Constant) and isinstance(st.value.value, (int, float)) \
                and not isinstance(st.value.value, bool) and st.value.value != 0:
            cand.append((st.targets[0].id, st.value.value))
    if not cand:
        return []
    pick = [cand[round(i * (len(cand) - 1) / max(1, n - 1))] for i in range(min(n, len(cand)))]
    out = []
    for k, v in dict(pick).items():
        nv = v * 1.05 if isinstance(v, float) else (v + 1 if abs(v) < 20 else round(v * 1.05))
        out.append((k, repr(round(nv, 4)) if isinstance(nv, float) else str(nv)))
    return out


def apply(code: str, k: str, v: str) -> str:
    pat = re.compile(rf"^({re.escape(k)}\s*=\s*)([^#\n]*?)(\s*(#.*)?)$", re.M)
    return pat.sub(lambda m: m.group(1) + v + m.group(3), code, count=1)


def fingerprint(ns):
    import incr_cache
    import occ_runner
    _, parts = occ_runner._collect_shapes(ns)
    out = {}
    for n, s in parts:
        try:
            out[n] = (incr_cache.strong_key(s), round(s.volume, 4), len(s.faces()))
        except Exception as e:                           # noqa: BLE001
            out[n] = ("err", type(e).__name__)
    return out


def _part(ns, name):
    import occ_runner
    return dict(occ_runner._collect_shapes(ns)[1]).get(name)


def _max_vertex_gap(a, b):
    """the largest distance between matching vertices of two shapes (both sorted), None if their counts differ"""
    import numpy as np
    if a is None or b is None:
        return None
    try:
        pa = np.array(sorted((v.X, v.Y, v.Z) for v in a.vertices()))
        pb = np.array(sorted((v.X, v.Y, v.Z) for v in b.vertices()))
    except Exception:                                    # noqa: BLE001
        return None
    if pa.shape != pb.shape:
        return None
    return float(np.abs(pa - pb).max()) if len(pa) else 0.0


def main(argv) -> int:
    import occ_runner
    import reactive
    import pcad
    prog = Path([a for a in argv if not a.startswith("--")][0]).resolve()
    code0 = prog.read_text()
    edits = [tuple(a.split("=", 1)) for a in argv[1:] if "=" in a and not a.startswith("--")]
    auto = next((int(a.split("=")[1]) for a in argv if a.startswith("--auto=")), 0)
    if auto:
        edits += auto_edits(code0, auto)
    occ_runner._fix_compound_volume()
    R = reactive.Reactive()
    init = {"__name__": occ_runner.RUNNER_NAMESPACE}
    rows, bad = [], 0

    def full(code):
        g = dict(init)
        pcad.FILLET_LOG.clear()
        t = time.time()
        with contextlib.redirect_stdout(io.StringIO()):
            exec(compile(code, "<generated_model>", "exec"), g, g)
        return g, time.time() - t, list(pcad.FILLET_LOG)

    def react(code, label):
        nonlocal bad
        pcad.FILLET_LOG.clear()
        ns = R.namespace(init)
        t = time.time()
        with contextlib.redirect_stdout(io.StringIO()):
            st = R.run(code, ns)
        t_r = time.time() - t
        fr, lr = fingerprint(ns), list(pcad.FILLET_LOG)
        g, t_f, lf = full(code)
        ff = fingerprint(g)
        diff = sorted(n for n in set(fr) | set(ff) if fr.get(n) != ff.get(n))
        noisy = {}
        for n in list(diff):                             # the program's own run-to-run noise? (a sweep that is not
            d = _max_vertex_gap(_part(ns, n), _part(g, n))   # bit-stable at the fingerprint's 1e-7): the same
            if d is not None and d < 1e-6 and fr.get(n) and ff.get(n) and fr[n][1:] == ff[n][1:]:   # topology,
                noisy[n] = d                             # every vertex within 1e-6 mm
                diff.remove(n)
        unstable = []
        if diff:                                         # what plain full runs of this code do not agree on either
            others = [fingerprint(full(code)[0]) for _ in range(3)]     # (the dog's cable sweeps: the seam vertex
            unstable = [n for n in diff if any(o.get(n) != ff.get(n) for o in others)    # lands 2.75 mm apart)
                        and fr.get(n) and ff.get(n) and fr[n][1:] == ff[n][1:]]
            diff = [n for n in diff if n not in unstable]
        same = not diff and [sorted(d.items()) for d in lr] == [sorted(d.items()) for d in lf]
        bad += not same
        r = {"program": prog.name, "run": label, "reactive_s": round(t_r, 2), "full_s": round(t_f, 2),
             "ran": st.get("ran"), "statements": st.get("statements"), "fallback": st.get("fallback"),
             "parts": len(ff), "identical": same, "differ": diff[:8],
             **({"within_1e-6_mm": {k: f"{v:.1e}" for k, v in list(noisy.items())[:8]}} if noisy else {}),
             **({"differ_between_plain_runs_too": unstable[:8]} if unstable else {})}
        if not same and not diff:
            r["fillet_log"] = {"reactive": lr[:3], "full": lf[:3]}
        print(json.dumps(r), flush=True)
        rows.append(r)
    react(code0, "first")
    react(code0, "unchanged")
    for k, v in edits:
        react(apply(code0, k, v), f"{k}={v}")
        react(code0, f"back from {k}")
    j = next((a.split("=", 1)[1] for a in argv if a.startswith("--json=")), None)
    if j:
        Path(j).write_text(json.dumps(rows, indent=1))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
