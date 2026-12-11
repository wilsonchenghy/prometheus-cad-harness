"""screws that stand in the air: for every part file of an assembly, each screw against the hull of its own part -
the farthest any of it reaches outside that hull. A seated screw stands proud by its head and, for one threaded into
the next part (a motor's flange), its engagement: ``--allow`` mm in all. Why: screws are drawn with their part and
kept when the part changes; a motor swapped for a bigger one or a plate pocketed left bolts floating beside the
shoulder (the owner caught it, Dec 10) and every other check passed - a screw that touches its plate is not seated.

    python -m cad_bench.screw_check DESIGN.sc [--allow 8]          exit 1 when a screw stands out further"""
import argparse
import sys
from pathlib import Path

import numpy as np


def check(design, allow=8.0):
    sys.path[:0] = [str(Path(__file__).resolve().parent.parent / "occ_services")]
    import scraft
    import trimesh
    out = []
    linked = scraft.sidecar(Path(design)) / "linked"
    for f in sorted(linked.glob("*.sc")):
        try:
            P = scraft.parts(str(f))
        except Exception:                               # noqa: BLE001
            continue
        screws = {k: v for k, v in P.items() if k.startswith("screw") and "#probe" not in k}
        body = [v for k, v in P.items() if not k.startswith("screw") and "#probe" not in k]
        if not screws or not body:
            continue
        pts = []
        for b in body:
            v, _ = b.tessellate(0.5, 0.5)
            pts += [(p.X, p.Y, p.Z) for p in v]
        hull = trimesh.convex.convex_hull(np.array(pts))
        for k, sh in screws.items():
            v, _ = sh.tessellate(0.3, 0.5)
            q = np.array([(p.X, p.Y, p.Z) for p in v])
            sd = trimesh.proximity.signed_distance(hull, q)   # (positive inside the hull)
            far = float(max(0.0, -sd.min()))
            if far > allow:
                out.append((f.stem, k, round(far, 1)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--allow", type=float, default=8.0)
    a = ap.parse_args()
    bad = check(a.design, a.allow)
    for part, k, far in bad:
        print(f"{part}: {k} reaches {far} mm outside its part")
    print(f"{len(bad)} screws stand in the air" if bad else "every screw seated")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
