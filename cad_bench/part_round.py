"""One part of a linked-parts design, built and looked at alone: the way an engineer polishes a design part by part.

    python -m cad_bench.part_round BUILD.py GROUP DESIGN.sc OUT.png [--urdf ROBOT.urdf --link LINK --q j2=90,j3=90]
                                   [--colors PROG.py]

Rebuilds GROUP's part file (build_part((GROUP, <DESIGN>.parts/linked/GROUP.sc, False)): its journal replays what did
not change) and renders it in colour, iso / front / right, beside the reference robot's own mesh of that link posed
the same way when a URDF is given. Seconds a round (the YAM's turret: one part, not the arm's 11 groups and checks).
"""
import argparse
import importlib.util
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", "occ_services")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("build"), ap.add_argument("group"), ap.add_argument("design"), ap.add_argument("out")
    ap.add_argument("--urdf"), ap.add_argument("--link"), ap.add_argument("--q", default="")
    ap.add_argument("--colors", default="#f2f3f0")
    a = ap.parse_args()
    import scraft
    from PIL import Image
    from occ_services.render_mesh import color_render, render_view
    t0 = time.time()
    spec = importlib.util.spec_from_file_location("_part_build", a.build)
    B = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(os.path.abspath(a.build)))
    spec.loader.exec_module(B)
    sc = scraft.sidecar(os.path.abspath(a.design)) / "linked" / f"{a.group}.sc"
    B.build_part((a.group, str(sc), False))
    t_build = time.time() - t0
    parts = scraft.parts(str(sc))
    import trimesh
    pm = []
    from scdesign import BOUGHT_PREFIXES
    for n, shp in parts.items():
        try:                                             # (the part being designed meshed fine; a bought part - a
            tol = (0.6, 0.5) if n.split("#")[0].startswith(BOUGHT_PREFIXES) else (0.05, 0.08)   # maker's 10 MB
            v, f = shp.tessellate(*tol)                  #  motor model - coarse: at 0.05 mm one took 6 min, Dec 9)
            pm.append((n, trimesh.Trimesh([(p.X, p.Y, p.Z) for p in v], f)))
        except Exception:                                # noqa: BLE001
            pass
    rgb = lambda c: tuple(int(c[i:i + 2], 16) for i in (1, 3, 5))
    cols = {n: rgb("#2b2e33" if n.startswith(("screw", "motor", "flange")) else a.colors) for n, _ in pm}
    views = ("iso", "front", "right")
    sheet = Image.new("RGB", (3 * 520, 1040 if a.urdf else 520), "white")
    dirs = {"iso": (1.0, -1.2, 0.8), "front": (0.0, -1.0, 0.0), "right": (1.0, 0.0, 0.0)}   # (true orthographic: a
    #   0.05 tilt showed every flat top edge-on as a dark strip that read as a ledge - Dec 9, the owner)
    for i, v in enumerate(views):
        sheet.paste(color_render(pm, size=510, colors=cols, direction=dirs[v]), (i * 520, 0))
    if a.urdf:                                           # (the benchmark beside it, same views: a part passes only
        from cad_bench.urdf_compare import posed_mesh    #  when it is comparable to this, not when nothing is broken)
        q = {k: float(x) for k, x in (p.split("=") for p in a.q.split(",") if p)}
        ref = posed_mesh(a.urdf, q, links=(a.link or a.group).split(","))
        for i, v in enumerate(views):
            sheet.paste(render_view(ref, v, 510, label=f"reference {a.link or a.group} {v}"), (i * 520, 525))
    sheet.save(a.out)
    main = a.group if a.group in parts else max(parts, key=lambda n: parts[n].volume)   # (the part being designed)
    try:                                                 # its engineering drawing: proportions, walls and holes
        from occ_services.render_mesh import render_drawing   # read as a person checks them on paper
        m = dict(pm).get(main)
        if m is not None:
            render_drawing(m, size=1100, title=main).save(a.out[:-4] + "_drawing.png")
    except Exception as e:                               # noqa: BLE001
        print(f"drawing: {e}")
    print(f"{a.group}: built {t_build:.1f} s, round {time.time() - t0:.1f} s, {len(pm)} parts -> {a.out}")
    try:                                                 # (how the part was built: separate bodies fused is a
        import json as _json                             #  code-CAD habit, not a designer's feature tree)
        for n_ in _json.loads((scraft.sidecar(str(sc)) / "notes.json").read_text()):
            if isinstance(n_, dict) and n_.get("union_of_bodies"):
                print("BUILD HABIT:", n_["how"])
    except (OSError, ValueError):
        pass


if __name__ == "__main__":
    main()
