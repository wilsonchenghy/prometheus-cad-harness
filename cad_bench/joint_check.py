"""the per-round collision check: each named joint swept through its limits, its moving side against its parent and
the parent's parent - the parts a joint can actually hit. Why it exists: a full interference scan of an assembly
took minutes (every pair of ~550 bodies, each maker motor model 1 s of exact geometry), so it ran once at the end and
a round's own change went unchecked; the bimanual's elbow was buried in its upper arm for a day. Screws and probes
are left out; a motor counts as its largest body (its housing), which is what another part can touch.

    python -m cad_bench.joint_check DESIGN.sc LJ3 LJ4 [--steps 5] [--tol 20] [--all]

--all: against every other part, not only the parent's family - for a small assembly where a part hung off the
ground reaches a moving one (a rocket's pushrods from the airframe to the gimbal's forks; Dec 11)

exit 1 when a joint's sweep overlaps more than --tol mm3 anywhere."""
import argparse
import sys
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("joints", nargs="+")
    ap.add_argument("--steps", type=int, default=3)   # (both limits and the middle: ~10 s a pose on an elbow)
    ap.add_argument("--tol", type=float, default=20.0)
    ap.add_argument("--all", action="store_true", help="against every other part (small assemblies)")
    ap.add_argument("--skip", default="", help="parts left out: a pushrod on ball links swivels at both ends, which a "
                    "rigid part cannot follow - check it at rest instead")
    a = ap.parse_args()
    sys.path[:0] = [str(Path(__file__).resolve().parent.parent / "occ_services")]
    import scraft
    s = scraft.Session(design=Path(a.design))
    bad = []
    try:
        cl = s.execute("component.list")
        cl = cl.get("components", cl) if isinstance(cl, dict) else cl
        bodies_of, occ = {}, {}
        for c in cl or []:
            bs = [b for b in (c.get("bodies") or []) if not b.startswith("screw") and "#probe" not in b]
            if "motor" in (c.get("name") or "") and bs:
                bs = sorted(bs, key=lambda b: len(b))[:1]      # (the housing: the body named without "#k")
            if c.get("name") not in {x for x in a.skip.split(",") if x}:
                bodies_of[c.get("name")] = bs
            for oc in c.get("occurrences") or []:
                occ[oc.get("id")] = c.get("name")
        js = s.execute("joint.list").get("joints") or []
        parent_of = {occ.get(j.get("b")): occ.get(j.get("a")) for j in js}
        kids = {}
        for ch, pa in parent_of.items():
            kids.setdefault(pa, []).append(ch)

        def subtree(c):
            out = [c]
            for k in kids.get(c, []):
                out += subtree(k)
            return out
        params = {p["name"]: p.get("expression") for p in s.execute("parameters.list").get("parameters") or []}
        for name in a.joints:
            j = next((x for x in js if x.get("name") == name), None)
            if j is None:
                print(f"{name}: no such joint")
                continue
            lo, hi = (j.get("values") or [{}])[0].get("limits") or (-90, 90)
            child, parent = occ.get(j.get("b")), occ.get(j.get("a"))
            moving = [b for c in subtree(child) for b in bodies_of.get(c, [])]
            fixed_c = [parent, parent_of.get(parent)] + [k for k in kids.get(parent, []) if k != child]
            fixed = [b for c in fixed_c if c for b in bodies_of.get(c, [])]
            if a.all:
                fixed = [b for c, bs in bodies_of.items() if c not in subtree(child) for b in bs]
            worst = []
            for v in np.linspace(lo, hi, a.steps):
                s.execute("parameters.change", name=name, expression=f"{v:.1f} deg")
                r = s.execute("inspect.interference", bodies=moving, against=fixed, ignore_thread_engagement=True,
                              budget_s=30)
                hits = [(round(i.get("volume_mm3") or 0, 1), i.get("a"), i.get("b")) for i in r.get("interferences") or []
                        if (i.get("volume_mm3") or 0) > a.tol]
                if hits:
                    worst.append((round(float(v), 1), max(hits)))
            s.execute("parameters.change", name=name, expression=params.get(name, "0 deg"))
            print(f"{name}: {'clear' if not worst else worst}")
            bad += worst
    finally:
        s.close()
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
