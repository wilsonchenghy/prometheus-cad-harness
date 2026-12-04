"""OpenCASCADE (build123d) against SolidCraft's kernel (SolidCore, a Rust port of SMLib) on the harness's own parts.

    python -m cad_bench.sc_kernel_bench PROG.py [PROG.py ...] --out bench.json [--max-parts 12] [--radius 0.5]

Each designed part (not PURCHASED) of each program, as the program builds it, goes to both kernels as the same exact
B-rep (the part's STEP), and each kernel does the same three operations on it:
  fillet  every sharp outer edge the harness's edge rule finds (form_check.outer_edges) at ``--radius``, in ONE
          operation (no fallback: does the kernel take the whole set);
  holes   a 3 x 3 grid of through cylinders (each 1/12 of the part's smallest box side) down Z through its middle,
          cut in one boolean;
  fuse    the part joined with a copy of itself moved 37 % of its length along X (overlapping, coplanar faces).
Per operation and kernel: did it give a valid closed solid, its volume, the wall time; and whether the two kernels'
volumes agree (1e-5 relative). A summary table is printed; ``--out`` keeps every row.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OCC = os.path.join(HERE, "..", "occ_services")
if OCC not in sys.path:
    sys.path.insert(0, OCC)


def designed_parts(prog: str, max_parts: int):
    from cad_bench.sc_compare import run_program
    ns = run_program(prog, {})
    bought = set(map(str, ns.get("PURCHASED") or []))
    out = []
    for n, p in (ns.get("parts") or {}).items():
        if n in bought or not hasattr(p, "solids"):
            continue
        try:
            if p.volume <= 1.0 or len(p.solids()) != 1:
                continue
        except Exception:
            continue
        out.append((n, p))
    out.sort(key=lambda t: -len(t[1].faces()))           # the most complex parts first
    return out[:max_parts]


def _solid(shape):
    from build123d import Solid
    s = shape.solids()
    return Solid(s[0].wrapped) if len(s) == 1 else None


def occ_ops(part, edges, radius):
    from build123d import Pos, Cylinder, Compound
    res = {}
    t = time.time()
    try:
        if not edges:
            res["fillet"] = {"ok": True, "volume": part.volume, "s": 0.0, "edges": 0}
            raise StopIteration
        out = part.fillet(radius, edges)
        ok = out is not None and out.is_valid
        res["fillet"] = {"ok": ok, "volume": out.volume if ok else None, "s": time.time() - t, "edges": len(edges)}
    except StopIteration:
        pass
    except Exception as e:
        res["fillet"] = {"ok": False, "error": str(e)[:200], "s": time.time() - t, "edges": len(edges)}
    bb = part.bounding_box()
    r = min(bb.size.X, bb.size.Y, bb.size.Z) / 24.0
    cx, cy, h = bb.center().X, bb.center().Y, bb.size.Z + 2.0
    pitch_x, pitch_y = bb.size.X / 4.0, bb.size.Y / 4.0
    tools = [Pos(cx + i * pitch_x, cy + j * pitch_y, bb.center().Z) * Cylinder(r, h) for i in (-1, 0, 1) for j in (-1, 0, 1)]
    t = time.time()
    try:
        out = part - tools
        ok = out.is_valid and out.volume > 0
        res["holes"] = {"ok": ok, "volume": out.volume if ok else None, "s": time.time() - t}
    except Exception as e:
        res["holes"] = {"ok": False, "error": str(e)[:200], "s": time.time() - t}
    t = time.time()
    try:
        out = part + Pos(0.37 * bb.size.X, 0, 0) * part
        ok = out.is_valid and out.volume > 0
        res["fuse"] = {"ok": ok, "volume": out.volume if ok else None, "s": time.time() - t}
    except Exception as e:
        res["fuse"] = {"ok": False, "error": str(e)[:200], "s": time.time() - t}
    geo = {"r": r, "cx": cx, "cy": cy, "z0": bb.min.Z - 1.0, "h": h, "px": pitch_x, "py": pitch_y, "dx": 0.37 * bb.size.X}
    return res, geo


def sc_ops(d, step_path, mids, radius, geo, tag):
    """the same three operations in a SolidCraft session, each on a fresh copy of the inserted part. Time: the
    features' own compute time as SolidCraft reports it (``ms``), not the round trips; ``wall_s`` has those."""
    import scraft
    res = {}
    body = d.insert_step(step_path, f"P{tag}")[0]

    def timed(op, fn):
        q = d.copy(body, f"Q{tag}_{op}")
        t, k0 = time.time(), d.kernel_ms
        try:
            fn(q)
            dt = (d.kernel_ms - k0) / 1000.0
            m = d.measure(q).get(q)
            ok = bool(m and m.get("closed", True) and m.get("volume_mm3", 0) > 0)
            res[op] = {"ok": ok, "volume": m.get("volume_mm3") if m else None, "s": dt, "wall_s": time.time() - t}
        except scraft.SolidCraftError as e:
            res[op] = {"ok": False, "error": str(e)[-300:], "s": (d.kernel_ms - k0) / 1000.0, "wall_s": time.time() - t}
        for b in d.bodies():
            if b.startswith(("Q_", "_")):
                try:
                    d.remove(b)
                except scraft.SolidCraftError:
                    pass

    timed("fillet", lambda q: d.fillet(q, mids, radius) if mids else None)
    res["fillet"]["edges"] = len(mids)

    def holes(q):
        ts = [d.cylinder(None, geo["r"], geo["h"], (geo["cx"] + i * geo["px"], geo["cy"] + j * geo["py"], geo["z0"]))
              for i in (-1, 0, 1) for j in (-1, 0, 1)]
        d.run("solid.combine", target=q, tools=ts, operation="cut")
    timed("holes", holes)

    def fuse(q):
        c = d.copy(q, f"_c{tag}")
        d.move(c, translate=(geo["dx"], 0, 0))
        d.run("solid.combine", target=q, tools=[c], operation="join", touching="one_body")
    timed("fuse", fuse)
    d.remove(body)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("programs", nargs="+")
    ap.add_argument("--out")
    ap.add_argument("--max-parts", type=int, default=12)
    ap.add_argument("--radius", type=float, default=0.5)
    ap.add_argument("--validation", default="each_feature", help="SolidCraft's own check after each feature: "
                    "each_feature (its default), each_step or off")
    a = ap.parse_args(argv)
    from build123d import export_step
    from form_check import outer_edges
    from scdesign import Design
    rows = []
    with Design() as d, tempfile.TemporaryDirectory(prefix="kbench_") as td:
        d.s.execute("diagnostics.validation", mode=a.validation)
        for prog in a.programs:
            try:
                parts = designed_parts(prog, a.max_parts)
            except Exception as e:
                print(f"{prog}: does not build here ({e.__class__.__name__}: {str(e)[:120]})")
                continue
            for n, p in parts:
                p = _solid(p)
                if p is None:
                    continue
                es = [r["edge"] for r in (outer_edges(p) or []) if r["sharp"]]
                mids = [tuple(e.position_at(0.5)) for e in es]
                occ, geo = occ_ops(p, es, a.radius)
                f = os.path.join(td, f"{len(rows):03d}.step")
                export_step(p, f)
                try:
                    sc = sc_ops(d, f, mids, a.radius, geo, len(rows))
                except Exception as e:
                    sc = {op: {"ok": False, "s": 0.0, "error": f"session: {str(e)[-300:]}"} for op in ("fillet", "holes", "fuse")}
                    print("  session error:", str(e)[-300:])
                row = {"program": os.path.basename(prog), "part": n, "faces": len(p.faces()), "volume": p.volume,
                       "occt": occ, "solidcraft": sc}
                for op in ("fillet", "holes", "fuse"):
                    vo, vs = occ[op].get("volume"), sc[op].get("volume")
                    row.setdefault("agree", {})[op] = (vo is not None and vs is not None
                                                       and abs(vo - vs) <= 1e-5 * max(1.0, abs(vo)))
                rows.append(row)
                print(f"{row['program']:28s} {n:22s} {row['faces']:4d} faces  " + "  ".join(
                    f"{op}: {'Y' if occ[op]['ok'] else 'n'}/{'Y' if sc[op]['ok'] else 'n'}"
                    f"{'=' if row['agree'][op] else ('~' if occ[op]['ok'] and sc[op]['ok'] else ' ')}"
                    f" {occ[op]['s']:5.2f}/{sc[op]['s']:5.2f}s" for op in ("fillet", "holes", "fuse")), flush=True)
                if a.out:
                    json.dump(rows, open(a.out, "w"), indent=1)
    print("\nper operation: OCCT ok / SolidCraft ok / both ok and equal volume / total s OCCT / SolidCraft")
    for op in ("fillet", "holes", "fuse"):
        R = [r for r in rows if r["occt"][op].get("edges", 1) != 0]
        print(f"  {op:7s} {sum(r['occt'][op]['ok'] for r in R):3d} / {sum(r['solidcraft'][op]['ok'] for r in R):3d} / "
              f"{sum(r['agree'][op] for r in R):3d} of {len(R):3d}   "
              f"{sum(r['occt'][op]['s'] for r in R):7.1f} / {sum(r['solidcraft'][op].get('s', 0) for r in R):7.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
