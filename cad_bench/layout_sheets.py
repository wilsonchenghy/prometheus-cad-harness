"""
2D layout sheets for any program with JOINTS (occ_services/layout2d.py), for a designer (person or agent) to draw a
part's profile in the free space before building it.

    python -m cad_bench.layout_sheets program.py out_dir [--joint NAME] [--normal x,y,z --u x,y,z]
                                      [--slab d0,d1] [--origin x,y,z] [--outline "x,y x,y ..."] [--exclude a,b]

For each joint (or the one named): a sheet whose normal is the joint axis (the sweep is then exact, in 2D), through
the whole model depth unless --slab limits it (distance along the normal from --origin, default the axis point). The
parts the joint moves are drawn swept over its range, the rest fixed. With --outline, that closed polygon (sheet
coordinates, mm) is checked against the keep-outs; --exclude leaves parts off (the part being redesigned, so its
current shape is not a keep-out). The JSON gives the sheet's u and v axes in world coordinates: a point (u, v) on the
sheet is origin + u * U + v * V. Writes sheet_<joint>.png/.svg and a JSON report on stdout:
{joint: {"normal", "u", "v", "origin", "free_bounds", "check"}}.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))


def _vec(s):
    return [float(x) for x in s.split(",")] if s else None


def _program(prog: str) -> dict:
    ns: dict = {"__name__": "program"}
    with contextlib.redirect_stdout(sys.stderr):
        exec(compile(Path(prog).read_text(), prog, "exec"), ns)
    return ns


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--joint")
    ap.add_argument("--normal")
    ap.add_argument("--u")
    ap.add_argument("--slab")
    ap.add_argument("--origin")
    ap.add_argument("--outline")
    ap.add_argument("--exclude", default="", help="comma-separated parts left off the sheet (the one being redesigned)")
    ap.add_argument("--step", type=float, default=3.0)
    a = ap.parse_args(argv)
    import numpy as np
    from layout2d import Sheet
    ns = _program(a.program)
    parts = dict(ns.get("parts") or {})
    for x in [x for x in a.exclude.split(",") if x]:
        parts.pop(x, None)
    joints = list(ns.get("JOINTS") or [])
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    report = {}
    for j in joints:
        name = j["part"] if isinstance(j["part"], str) else j["part"][0]
        if a.joint and name != a.joint:
            continue
        if j.get("type", "revolute") != "revolute" or "axis" not in j:
            report[name] = {"error": "only revolute joints with an 'axis' get a sheet"}
            continue
        p, d = np.asarray(j["axis"][0], float), np.asarray(j["axis"][1], float)
        n = np.asarray(_vec(a.normal) or d, float)
        u = _vec(a.u)
        if u is None:
            u = np.cross(n, [0, 0, 1.0]) if abs(n[2]) < 0.9 else np.cross(n, [0, 1.0, 0])
        origin = np.asarray(_vec(a.origin) or p, float)
        depth = tuple(_vec(a.slab) or (-1e4, 1e4))
        sh = Sheet(f"{name}: {a.slab or 'whole depth'}", origin=origin, normal=n, u=u, depth=depth)
        moving = [m for m in (j["part"] if isinstance(j["part"], list) else [j["part"]]) + list(j.get("carry") or []) if m in parts]
        for m in moving:
            sh.moving(m, parts[m], axis=(p, d), rng=tuple(j.get("range", (0, 90))), step=a.step)
        for m, s in parts.items():
            if m not in moving:
                sh.fixed(m, s)
        ol = {}
        rep = {"normal": [round(float(x), 4) for x in sh.n], "u": [round(float(x), 4) for x in sh.u],
               "v": [round(float(x), 4) for x in sh.v], "origin": [round(float(x), 3) for x in sh.o],
               "moving": moving}
        if a.outline:
            pts = [tuple(float(c) for c in q.split(",")) for q in a.outline.split()]
            ol["outline"] = pts
            rep["check"] = sh.check(pts, clearance=1.5)
        ko = sh.keepout()
        if not ko.is_empty:
            rep["keepout_bounds"] = [round(float(x), 1) for x in ko.bounds]
        fn = out / f"sheet_{name}.png"
        sh.render(fn, ol)
        rep["png"] = str(fn)
        report[name] = rep
    print(json.dumps(report, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
