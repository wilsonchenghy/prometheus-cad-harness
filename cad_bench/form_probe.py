"""Narrow form probes, on demand: `python -m cad_bench.form_probe DESIGN.sc [PART ...] [--process fdm]`.

Call one when a view round shows something - a part that looks thick, a corner that looks unfinished - to measure it:
  sharp  the sharp-edge score (sharp edge length over the root of the area; ~0-1 finished, 2-5 blocks / unbroken
         edges) and the longest sharp edges;
  bulk   the share of the surface backed by solid thicker than the process's limit, and the thickest section.
They are not gates every round: as gates they flagged gear teeth and an 18 mm plate (Dec 10, the owner: narrow checks
should exist as tools to call once the view round flags something)."""
import glob
import os
import sys
from pathlib import Path


def main(argv) -> int:
    sys.path[:0] = [str(Path(__file__).resolve().parent.parent / "occ_services"), str(Path(__file__).resolve().parent.parent)]
    import trimesh
    import scraft
    from cad_bench.agent_build import BULK_MAX, bulk, sharp_edges
    proc = "fdm"
    if "--process" in argv:
        proc = argv[argv.index("--process") + 1]
        argv = [a for a in argv if a not in ("--process", proc)]
    design, want = argv[0], set(argv[1:])
    files = sorted(glob.glob(str(scraft.sidecar(os.path.abspath(design)) / "linked" / "*.sc"))) or [design]
    #   (a linked-parts design: each part from its own file, once)
    for f in files:
        try:
            parts = scraft.parts(f)
        except Exception:                                # noqa: BLE001
            continue
        for n, s in parts.items():
            if s is None or (want and n not in want) or n.startswith(("screw", "motor", "flange", "brg")):
                continue
            sc, worst = sharp_edges(s)
            v, fc = s.tessellate(0.2, 0.3)
            sh, tk = bulk(trimesh.Trimesh([(p.X, p.Y, p.Z) for p in v], fc), BULK_MAX.get(proc, 12.0))
            print(f"{n:16s} sharp {sc:4.1f}  bulk {sh:4.0%} over {BULK_MAX.get(proc, 12.0):g} mm (thickest {tk:.0f})"
                  f"  longest sharp: {worst[:2]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
