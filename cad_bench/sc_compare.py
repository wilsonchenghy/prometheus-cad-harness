"""Does a SolidCraft design build the same parts as a harness program? Part by part, at chosen parameter values.

    python -m cad_bench.sc_compare PROGRAM.py DESIGN.sc [--set '{"NOTCH": 0}' --set '{"NOTCH": 3}' ...]
           [--units ORIENT=deg] [--json out.json] [--tol 1e-3]

For each set the program runs with those values (as MOTION re-runs it: the assignment lines rewritten) and the design
is built with the same values as SolidCraft parameters (``--units NAME=deg`` gives a bare number that unit). Each part
is compared with the body of the same name: volume, area, centre of mass, bounding box, and the volume of the boolean
difference both ways (``xor``: shapes that differ anywhere show it, even when the volumes agree). A part passes when
its xor is under ``--tol`` x its volume (default 1e-6) or 1e-3 mm3, and its centre of mass agrees to 1e-3 mm. A
part whose exact boolean difference fails or runs past its time limit (two near-coincident helical sweeps) is
compared on fine meshes instead, within the chord (0.01 mm) times its curved area, and its volume within ``--ftol``
(default 0.2 %: two kernels approximate such a surface differently). Exit 1 when any part fails or is missing on either side.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OCC = os.path.join(HERE, "..", "occ_services")
if OCC not in sys.path:
    sys.path.insert(0, OCC)


def run_program(path: str, values: dict) -> dict:
    src = open(path).read()
    for k, v in values.items():
        src, n = re.subn(rf"^{re.escape(k)}\s*=\s*[^#\n]*", f"{k} = {v!r}  ", src, count=1, flags=re.M)
        if not n:                                   # in a tuple line (`FOOT_H, BASE_T = 3.0, 12.0`): set it after
            m = re.search(rf"^(?:[A-Za-z_][\w]*\s*,\s*)*{re.escape(k)}\s*(?:,\s*[A-Za-z_][\w]*\s*)*=.*$", src, flags=re.M)
            if not m:
                raise SystemExit(f"{path}: no top-level assignment of `{k}` to set")
            src = src[:m.end()] + f"\n{k} = {v!r}" + src[m.end():]
    ns = {"__name__": "__prometheus_occ__", "__file__": os.path.abspath(path)}
    exec(compile(src, path, "exec"), ns, ns)
    return ns


def props(shape) -> dict:
    from build123d import CenterOf
    bb = shape.bounding_box()
    c = shape.center(CenterOf.MASS)
    return {"volume": shape.volume, "area": shape.area, "com": [c.X, c.Y, c.Z],
            "bbox": [[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]]}


def _cut_volume(a, b, fuzzy: float) -> float:
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    op = BRepAlgoAPI_Cut()
    if fuzzy:
        op.SetFuzzyValue(fuzzy)
    return a._bool_op((a,), (b,), op).volume       # (build123d's own boolean call, with the fuzzy value set)


def _freeform(shape) -> bool:
    from build123d import GeomType
    try:
        return any(f.geom_type in (GeomType.BSPLINE, GeomType.BEZIER, GeomType.OFFSET, GeomType.EXTRUSION,
                                   GeomType.REVOLUTION) for f in shape.faces())
    except Exception:
        return True


def mesh_xor(a, b, tol: float = 0.01) -> tuple:
    """(volume of a - b, volume of b - a) on fine meshes (manifold3d): for freeform parts, where an exact boolean of
    two near-coincident B-spline shapes can run for many minutes. Exact to the mesh's chord (``tol`` mm): two
    tessellations of the same shape still differ by about area x tol / 2, so read it against that."""
    from kinematics import _manifold_uncached
    ma, mb = _manifold_uncached(a, tol), _manifold_uncached(b, tol)
    if ma is None or mb is None:
        return float("nan"), float("nan")
    return float((ma - mb).volume()), float((mb - ma).volume())


def curved_area(shape) -> float:
    from build123d import GeomType
    try:
        return sum(f.area for f in shape.faces() if f.geom_type != GeomType.PLANE)
    except Exception:
        return 0.0


def xor_limited(a, b, timeout: float = 120.0) -> tuple:
    """xor() in a child process (BREP in, JSON out) that is stopped after ``timeout`` s: (nan, nan) when it ran out
    or failed"""
    import subprocess
    import tempfile
    from build123d import export_brep
    with tempfile.TemporaryDirectory(prefix="xor_") as td:
        fa, fb = os.path.join(td, "a.brep"), os.path.join(td, "b.brep")
        export_brep(a, fa)
        export_brep(b, fb)
        code = ("import sys, json; sys.path.insert(0, sys.argv[1]); sys.path.insert(0, sys.argv[2]);"
                "from build123d import import_brep; from cad_bench.sc_compare import xor;"
                "print(json.dumps(xor(import_brep(sys.argv[3]), import_brep(sys.argv[4]))))")
        try:
            r = subprocess.run([sys.executable, "-c", code, OCC, os.path.join(HERE, ".."), fa, fb],
                               capture_output=True, text=True, timeout=timeout)
            v = json.loads(r.stdout.strip().splitlines()[-1])
            return float(v[0]), float(v[1])
        except Exception:
            return float("nan"), float("nan")


def xor(a, b) -> tuple:
    """(volume of a - b, volume of b - a). OCCT's boolean between two nearly coincident shapes (the same part from
    two kernels) can fail and hand back the whole operand: then it is repeated with a fuzzy tolerance (1e-5, then
    1e-4 mm), which treats faces that close as one, the standard OCCT remedy."""
    out = []
    for x, y in ((a, b), (b, a)):
        v = float("nan")
        for fz in (0.0, 1e-5, 1e-4):
            try:
                v = _cut_volume(x, y, fz)
            except Exception:
                continue
            if v < 0.5 * x.volume:              # a real difference is a sliver, not the whole part
                break
        out.append(v)
    return tuple(out)


def compare(program: str, design: str, sets: list, units: dict, tol: float = 1e-6, names=None, rename=None,
            ftol: float = 2e-3, common: bool = False, xor_timeout: float = 30.0) -> dict:
    import scraft
    out = {"program": program, "design": design, "cases": [], "ok": True}
    for values in sets:
        t0 = time.time()
        try:
            import pcad
            n_log = len(pcad.FILLET_LOG)
        except Exception:
            pcad, n_log = None, 0
        ns = run_program(program, values)
        t1 = time.time()
        occt_fallbacks = [dict(e) for e in pcad.FILLET_LOG[n_log:]] if pcad is not None else []
        ref = ns["parts"]
        scp = {k: (f"{v} {units[k]}" if k in units and isinstance(v, (int, float)) else v) for k, v in values.items()}
        got = scraft.parts(design, rename=rename, **scp)
        t2 = time.time()
        rows, fails = {}, []
        only_prog = sorted(set(ref) - set(got)) if common else []
        for n in sorted(set(ref) | set(got)):
            if names and n not in names:
                continue
            if common and n in only_prog:            # (parts the program makes itself, on top of the design's)
                continue
            if n not in ref or n not in got:
                rows[n] = {"missing_in": "design" if n not in got else "program"}
                fails.append(n)
                continue
            a, b = props(ref[n]), props(got[n])
            # the exact boolean difference first, in a child process with a time limit (two near-coincident
            # helical sweeps once ran for 16 CPU-minutes); only when it fails or runs out, fine meshes, whose
            # noise is bounded by the chord over the curved area alone (the old bound, 1 % of the whole area,
            # passed a chassis 682 mm3 off: its four slots 10.5 mm too low)
            whole = lambda v, x: v == v and v > 0.5 * x["volume"]       # a boolean that gave back a whole operand
            mesh_noise = 0.01 * max(curved_area(ref[n]), curved_area(got[n]))
            if _freeform(ref[n]):                   # B-spline faces, where an exact boolean can run for minutes: the
                d1, d2 = mesh_xor(ref[n], got[n])   # fast mesh difference first; the exact one (time-limited) only to
                freeform = True                     # confirm a part the meshes say differs
                if not (d1 == d1 and d2 == d2 and d1 <= max(1e-3, mesh_noise) and d2 <= max(1e-3, mesh_noise)):
                    e1, e2 = xor_limited(ref[n], got[n], xor_timeout)
                    if e1 == e1 and e2 == e2 and not whole(e1, a) and not whole(e2, b):
                        d1, d2, freeform = e1, e2, False
            else:
                d1, d2 = xor(ref[n], got[n])
                freeform = not (d1 == d1 and d2 == d2) or whole(d1, a) or whole(d2, b)
                if freeform:
                    d1, d2 = mesh_xor(ref[n], got[n])
            if not freeform:
                mesh_noise = 0.0
            dcom = max(abs(x - y) for x, y in zip(a["com"], b["com"]))
            dbb = max(abs(x - y) for p, q in zip(a["bbox"], b["bbox"]) for x, y in zip(p, q))
            lim = max(1e-3, tol * a["volume"])
            if freeform:                            # a sweep along a helix: two kernels' approximations of the same
                lim = max(lim, mesh_noise)          # surface, compared on meshes within their chord
                ok = (d1 == d1 and d2 == d2 and d1 <= lim and d2 <= lim
                      and abs(a["volume"] - b["volume"]) <= max(lim, ftol * a["volume"]) and dcom <= 0.05)
            else:
                ok = (d1 == d1 and d2 == d2 and d1 <= lim and d2 <= lim and dcom <= 1e-3
                      and abs(a["volume"] - b["volume"]) <= lim)
            rows[n] = {"ok": ok, "volume": [a["volume"], b["volume"]], "area": [a["area"], b["area"]],
                       "d_com": dcom, "d_bbox": dbb, "xor": [d1, d2], "xor_kind": "mesh" if freeform else "exact",
                       "limit": lim}
            if not ok:
                fails.append(n)
        out["cases"].append({"values": values, "parts": rows, "failed": fails, "program_only": only_prog,
                             "program_s": round(t1 - t0, 2),
                             "solidcraft_s": round(t2 - t1, 2), "occt_fillet_fallbacks": occt_fallbacks})
        out["ok"] = out["ok"] and not fails
    return out


def report(res: dict) -> str:
    lines = []
    for c in res["cases"]:
        n = len(c["parts"])
        lines.append(f"{json.dumps(c['values'])}: {n - len(c['failed'])}/{n} parts match "
                     f"(program {c['program_s']} s, SolidCraft {c['solidcraft_s']} s)")
        for name, r in c["parts"].items():
            if "missing_in" in r:
                lines.append(f"  {name:22s} MISSING in the {r['missing_in']}")
                continue
            v0, v1 = r["volume"]
            lines.append(f"  {name:22s} {'ok  ' if r['ok'] else 'FAIL'} vol {v0:12.3f} / {v1:12.3f}  "
                         f"area {r['area'][0]:11.3f} / {r['area'][1]:11.3f}  com {r['d_com']:.1e}  "
                         f"xor {r['xor'][0]:.2e} {r['xor'][1]:.2e}" + (" (mesh)" if r.get("xor_kind") == "mesh" else ""))
        if c.get("program_only"):
            lines.append(f"  (not in the design, made by the program itself: {', '.join(c['program_only'][:12])}"
                         f"{' ...' if len(c['program_only']) > 12 else ''})")
        for e in c.get("occt_fillet_fallbacks") or []:
            lines.append(f"  note: the program's OCCT round fell back (asked {e.get('asked')} mm, got {e.get('got')} on "
                         f"{e.get('applied')}/{e.get('edges')} edges): a part with rounds can differ there")
    lines.append("ALL MATCH" if res["ok"] else "DIFFERENCES FOUND")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("program")
    ap.add_argument("design")
    ap.add_argument("--set", action="append", default=[], help="JSON object of parameter values (repeat)")
    ap.add_argument("--units", action="append", default=[], help="NAME=unit for bare numbers (repeat)")
    ap.add_argument("--json", help="write the full result here")
    ap.add_argument("--common", action="store_true", help="compare only the parts both have (the program may add "
                    "parts of its own, such as cables routed from the pose)")
    ap.add_argument("--tol", type=float, default=1e-6)
    ap.add_argument("--ftol", type=float, default=2e-3, help="freeform parts (B-spline faces: sweeps, lofts): the "
                    "share of the volume two kernels' approximations may differ by (default 0.2 %%)")
    a = ap.parse_args(argv)
    sets = [json.loads(s) for s in a.set] or [{}]
    units = dict(u.split("=", 1) for u in a.units)
    res = compare(a.program, a.design, sets, units, a.tol, ftol=a.ftol, common=a.common)
    print(report(res))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
