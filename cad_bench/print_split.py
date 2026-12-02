"""Print files for a program's parts: each printed part exported as STL, and a part bigger than the printer's bed cut
into pieces that fit (Oct 17: the chest's spine, waist, lower back, flank, blade and armpit plates are 275-360 mm long
against a 256 mm bed). The pieces are glued edge to edge with a backing strip of the liner's material across the seam
inside: the plates are 2-2.6 mm thick, too thin for dowels (a first version's dowel holes found no wall to sit in).

    python -m cad_bench.print_split prog.py out_dir [--bed=256,256,256] [--only=prefix,...] [--set NAME=v]

A cut is a plane square to the part's longest box axis through its middle (on a part centred on the body's mid-plane
that is the centre line, where a seam reads as designed), repeated on each piece until every piece fits. Bought parts are not
exported.
"""
import argparse
import os
import sys

import numpy as np

from cad_bench.part_audit import BOUGHT


def fits(shape, bed):
    bb = shape.bounding_box()
    ext = np.sort([bb.size.X, bb.size.Y, bb.size.Z])[::-1]
    return bool(np.all(ext <= np.sort(bed)[::-1]))


def split(shape, bed, depth_max=6):
    """[pieces] of ``shape`` each fitting ``bed``: halved square to the box's longest axis, recursively"""
    from build123d import Keep, Plane
    if fits(shape, bed) or depth_max == 0:
        return [shape]
    bb = shape.bounding_box()
    sz = np.array([bb.size.X, bb.size.Y, bb.size.Z])
    ax = int(np.argmax(sz))
    c = bb.center()
    origin = (c.X, c.Y, c.Z)
    normal = [(1, 0, 0), (0, 1, 0), (0, 0, 1)][ax]
    pl = Plane(origin=origin, z_dir=normal)
    a = shape.split(pl, keep=Keep.TOP)
    b = shape.split(pl, keep=Keep.BOTTOM)
    out = []
    for piece in (a, b):
        items = piece if isinstance(piece, list) else [piece]          # (a split can hand back a list)
        sols = [x for it in items for x in (it.solids() if hasattr(it, "solids") else [it])]
        for s_ in sols:
            if s_.volume > 1.0:
                out += split(s_, bed, depth_max - 1)
    return out


def _closed_mesh(shape):
    """a closed triangle mesh of a solid: its STL tessellation (one shell, shared edges), else the harness's per-face
    mesh welded at 0.01 mm and its holes filled"""
    import tempfile
    import trimesh
    from build123d import export_stl
    from cad_bench import wearfit
    with tempfile.TemporaryDirectory() as td:
        fn = os.path.join(td, "p.stl")
        for tol, ang in ((0.05, 0.2), (0.01, 0.05), (0.1, 0.3)):      # (a sliver face can mesh open at one tolerance
            try:                                                        #  and closed at another: the ear disc)
                export_stl(shape, fn, tolerance=tol, angular_tolerance=ang)
                m = trimesh.load(fn, force="mesh")
                m.merge_vertices()
                trimesh.repair.fill_holes(m)
                if m.is_volume:
                    return m
            except Exception:                                   # noqa: BLE001
                pass
    try:                                                        # (healed: the helmet's ear disc meshed open)
        from OCP.ShapeFix import ShapeFix_Shape
        from build123d import Shape
        fx = ShapeFix_Shape(shape.wrapped)
        fx.Perform()
        with tempfile.TemporaryDirectory() as td:
            fn = os.path.join(td, "p.stl")
            export_stl(Shape.cast(fx.Shape()), fn, tolerance=0.05, angular_tolerance=0.2)
            m = trimesh.load(fn, force="mesh")
            m.merge_vertices(digits_vertex=3)
            trimesh.repair.fill_holes(m)
            if m.is_volume:
                return m
    except Exception:                                           # noqa: BLE001
        pass
    m = wearfit._mesh(shape).copy()
    m.merge_vertices(digits_vertex=2)
    trimesh.repair.fill_holes(m)
    trimesh.repair.fix_normals(m)
    return m


def _mesh_fits(m, bed):
    return bool(np.all(np.sort(m.extents)[::-1] <= np.sort(bed)[::-1]))


def _mesh_split(m, bed, depth_max=6):
    """a mesh halved (capped) square to its longest box axis until each piece fits the bed"""
    if _mesh_fits(m, bed) or depth_max == 0:
        return [m]
    ax = int(np.argmax(m.extents))
    n = np.eye(3)[ax]
    c = m.bounds.mean(axis=0)
    out = []
    for sgn in (1.0, -1.0):
        h = m.slice_plane(c, sgn * n, cap=True)
        if h is not None and len(h.faces):
            out += _mesh_split(h, bed, depth_max - 1)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("prog")
    ap.add_argument("out")
    ap.add_argument("--bed", default="256,256,256")
    ap.add_argument("--only", default="")
    ap.add_argument("--skip", default="wearer")
    ap.add_argument("--set", action="append", default=[])
    a = ap.parse_args(argv)
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path[:0] = [os.path.join(here, "..", "occ_services"), os.path.join(here, "..")]
    from build123d import export_stl
    from cad_bench import wearfit
    os.makedirs(a.out, exist_ok=True)
    ns = wearfit.load(a.prog)
    P = ns["parts"]
    bed = [float(x) for x in a.bed.split(",")]
    only = tuple(x for x in a.only.split(",") if x)
    skip = tuple(x for x in a.skip.split(",") if x)
    # (PRINT_AS_ONE [[name, ...], ...]: fixed parts printed as one piece, their meshes unioned - Oct 17, the owner on the
    #  seams round the helmet's ear: "can these gaps mesh together too". An OCC fuse of these lofted plates fails or
    #  runs half an hour; the printer gets a mesh anyway, and manifold's union of closed meshes is exact and quick)
    import trimesh
    for grp in ns.get("PRINT_AS_ONE", []):
        grp = [n for n in grp if n in P]
        if len(grp) < 2:
            continue
        if only and not any(n.startswith(only) for n in grp):
            continue
        ms = []
        for n in grp:
            m = _closed_mesh(P[n])
            if not m.is_volume:
                print(f"print_split: {n}'s mesh is not closed - {grp} left as separate parts", flush=True)
                ms = None
                break
            ms.append(m)
        if ms is None:
            continue
        u = trimesh.boolean.union(ms, engine="manifold")
        bodies = [q for q in u.split(only_watertight=False) if abs(q.volume) > 1.0]   # (the union's zero-volume specks)
        u = trimesh.util.concatenate(bodies) if len(bodies) > 1 else bodies[0]
        name = "+".join(grp[:2]) + (f"+{len(grp) - 2}" if len(grp) > 2 else "")
        pieces = [u] if _mesh_fits(u, bed) else _mesh_split(u, bed)
        for i, q in enumerate(pieces):
            q.export(os.path.join(a.out, f"{name}.stl" if len(pieces) == 1 else f"{name}_part{i + 1}.stl"))
        print(f"{name:24s} one piece of {len(grp)} parts: {len(bodies)} body(ies), "
              f"{len(pieces)} print piece(s)", flush=True)
        for n in grp:
            del P[n]
    for n, p in P.items():
        if n.startswith(BOUGHT) or n.startswith(skip) or (only and not n.startswith(only)):
            continue
        pieces = split(p, bed)
        for i, q in enumerate(pieces):
            fn = os.path.join(a.out, f"{n}.stl" if len(pieces) == 1 else f"{n}_part{i + 1}.stl")
            export_stl(q, fn, tolerance=0.05, angular_tolerance=0.2)
        bbs = [np.round(sorted([q.bounding_box().size.X, q.bounding_box().size.Y, q.bounding_box().size.Z], reverse=True), 0).tolist() for q in pieces]
        print(f"{n:24s} {len(pieces)} piece(s) {bbs if len(pieces) > 1 else ''}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
