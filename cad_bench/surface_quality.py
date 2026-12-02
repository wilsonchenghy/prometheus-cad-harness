"""How fair is a surface, with nothing to compare it to.

    python -m cad_bench.surface_quality shape.step|prog.py [--part name] [--slices 7]

What a designer checks on a styled shell (a head, a cover), as numbers:

  1. joins. Every edge between two faces, by what meets there:
       sharp      the faces' normals differ by over 20 deg: a meant edge (a visor line, a panel gap);
       crease     1 to 20 deg: the bad kind. Not an edge and not smooth: it shows as a kink in every highlight;
       tangent    under 1 deg but the curvature across the edge jumps (a sphere into a tighter roll, a fillet into a
                  flat): smooth to the hand, a highlight still breaks direction on it. Often accepted, worth knowing;
       curvature  tangent and the curvature carries across: nothing shows.
  2. tight spots: the smallest radius of curvature on each face (a pinch, a fillet at the kernel's limit).
  4. fairness (fairness()): how evenly each face's curvature changes, what zebra stripes show (cad_bench.zebra draws
     them): a surface fitted through an STL's facets or built from creased formulas wobbles; a fair one does not.
  3. outlines. The shape cut by planes across and along it: how much of each outline is hollow (concave), and how
     many times it changes between bulging and hollow. A clean helmet outline is convex all round, or hollow once
     where it is meant (a neck scoop); several changes on one outline is a lumpy surface.

None of this says a shape is good-looking. It says where a surface is not as smooth as it seems in a render, which
is what a render at one light does not show. Not physics, not printability.
"""
import math
import os
import runpy
import sys

import numpy as np

SHARP, CREASE = 20.0, 1.0            # deg between the two faces' normals along an edge
G2_REL, G2_ABS = 0.10, 2e-4          # curvature across the edge: the two sides within 10 %, or both under 1 / 5 m


def _props(face_adaptor, u, v):
    from OCP.BRepLProp import BRepLProp_SLProps
    p = BRepLProp_SLProps(face_adaptor, u, v, 2, 1e-7)
    return p if p.IsNormalDefined() else None


def _across(p, d):
    """the normal curvature of the surface at p in the direction d (1 / mm)"""
    from OCP.gp import gp_Dir
    if not p.IsCurvatureDefined():
        return None
    k1, k2 = p.MaxCurvature(), p.MinCurvature()
    if p.IsUmbilic():
        return k1
    d1 = gp_Dir()
    d2 = gp_Dir()
    p.CurvatureDirections(d1, d2)
    c = float(np.dot(d, (d1.X(), d1.Y(), d1.Z())))
    return k1 * c * c + k2 * (1 - c * c)


def joins(shape, samples=7):
    """[{kind, length, angle (deg, the worst along it), radii (the two sides, across the edge), at}] per shared edge"""
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
    from OCP.GCPnts import GCPnts_AbscissaPoint
    from OCP.gp import gp_Pnt, gp_Vec
    shared = {}                                               # an edge (whichever way round) -> the faces it bounds
    for f in shape.faces():
        for e in f.edges():
            shared.setdefault(hash(e.wrapped), (e.wrapped, []))[1].append(f.wrapped)
    out = []
    for edge, fs in shared.values():
        if len(fs) != 2 or fs[0].IsSame(fs[1]) or BRep_Tool.Degenerated_s(edge):
            continue
        cv = BRepAdaptor_Curve(edge)
        length = GCPnts_AbscissaPoint.Length_s(cv)
        if length < 0.05:
            continue
        worst, radii, at = 0.0, None, None
        g2 = True
        for t in np.linspace(cv.FirstParameter(), cv.LastParameter(), samples + 2)[1:-1]:
            pt, tan = gp_Pnt(), gp_Vec()
            cv.D1(float(t), pt, tan)
            if tan.Magnitude() < 1e-9:
                continue
            tv = np.array([tan.X(), tan.Y(), tan.Z()]) / tan.Magnitude()
            ns, ks = [], []
            for f in fs:
                try:
                    pc = BRep_Tool.CurveOnSurface_s(edge, f, 0.0, 0.0)
                    uv = pc.Value(float(t))
                    p = _props(BRepAdaptor_Surface(f), uv.X(), uv.Y())
                except Exception:
                    p = None
                if p is None:
                    break
                n = np.array([p.Normal().X(), p.Normal().Y(), p.Normal().Z()])
                d = np.cross(n, tv)
                ns.append(n)
                ks.append(_across(p, d / (np.linalg.norm(d) + 1e-12)))
            if len(ns) < 2:
                continue
            ang = math.degrees(math.acos(min(1.0, abs(float(ns[0] @ ns[1])))))
            if ang >= worst:
                worst, at = ang, (round(pt.X(), 1), round(pt.Y(), 1), round(pt.Z(), 1))
            if None not in ks:
                a, b = abs(ks[0]), abs(ks[1])
                if abs(a - b) > max(G2_ABS, G2_REL * max(a, b)):
                    g2 = False
                    radii = tuple(round(1 / k, 1) if k > 1e-6 else float("inf") for k in (a, b))
        if at is None:
            continue
        kind = "sharp" if worst > SHARP else "crease" if worst > CREASE else "curvature" if g2 else "tangent"
        out.append({"kind": kind, "length": round(float(length), 1), "angle": round(worst, 2), "radii": radii, "at": at})
    return out


def tight(shape, n=6):
    """the smallest radius of curvature found on each face (mm), tightest first: [(radius, face kind, area, at)]"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepTools import BRepTools
    out = []
    for f in shape.faces():
        u0, u1, v0, v1 = BRepTools.UVBounds_s(f.wrapped)
        ad, best = BRepAdaptor_Surface(f.wrapped), None
        for u in np.linspace(u0, u1, n + 2)[1:-1]:
            for v in np.linspace(v0, v1, n + 2)[1:-1]:
                p = _props(ad, float(u), float(v))
                if p is None or not p.IsCurvatureDefined():
                    continue
                k = max(abs(p.MaxCurvature()), abs(p.MinCurvature()))
                if k > 1e-9 and (best is None or 1 / k < best[0]):
                    q = p.Value()
                    best = (round(1 / k, 2), str(f.geom_type).split(".")[-1], round(f.area), (round(q.X(), 1), round(q.Y(), 1), round(q.Z(), 1)))
        if best:
            out.append(best)
    return sorted(out)


def outlines(shape, slices=7, step=2.0):
    """the shape's outer outline on planes across each axis: [{axis, at, length, hollow (share of it that is concave),
    changes (bulging <-> hollow)}]. Hollow is judged from the material's side: the outline bends away from it"""
    import build123d as bd
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.GeomLProp import GeomLProp_CLProps
    from OCP.gp import gp_Dir, gp_Pnt
    bb = shape.bounding_box()
    lo, hi = np.array(tuple(bb.min)), np.array(tuple(bb.max))
    solids = list(shape.solids())          # (a point-in-solid test per sample: a distance to the shape took 9 minutes
    out = []                               #  on a lofted car body, this takes seconds)
    for ax in range(3):
        nrm = np.eye(3)[ax]
        for s in np.linspace(lo[ax], hi[ax], slices + 2)[1:-1]:
            try:
                sec = shape & bd.Plane(origin=tuple(nrm * s), z_dir=tuple(nrm))
                wires = sorted(bd.Wire.combine(sec.edges()) if sec is not None else [], key=lambda w: -w.bounding_box().diagonal)
            except Exception:
                wires = []
            if not wires:
                continue
            signs, total = [], 0.0
            for e in wires[0].edges():                        # the outer loop: the largest
                cv = BRepAdaptor_Curve(e.wrapped)
                k = max(3, int(e.length / step))
                for t in np.linspace(cv.FirstParameter(), cv.LastParameter(), k + 2)[1:-1]:
                    pr = GeomLProp_CLProps(cv.Curve().Curve(), float(t), 2, 1e-7)
                    total += e.length / k
                    if not pr.IsTangentDefined() or abs(pr.Curvature()) < 1e-4:      # straight (under 1 / 10 m)
                        signs.append((0, e.length / k))
                        continue
                    nd = gp_Dir()
                    pr.Normal(nd)
                    p = pr.Value()
                    probe = (p.X() + 0.4 * nd.X(), p.Y() + 0.4 * nd.Y(), p.Z() + 0.4 * nd.Z())
                    inside = any(so.is_inside(probe) for so in solids)   # the outline bends toward the material: bulging
                    signs.append((1 if inside else -1, e.length / k))
            seq = [sg for sg, _ in signs if sg]
            changes = sum(1 for a, b in zip(seq, seq[1:] + seq[:1]) if a != b)
            out.append({"axis": "xyz"[ax], "at": round(float(s), 1), "length": round(total, 1),
                        "hollow": round(sum(w for sg, w in signs if sg < 0) / max(total, 1e-9), 3), "changes": changes})
    return out


def fairness(shape, n=64, min_area=200.0):
    """how evenly each face's curvature changes (what zebra stripes show), per curved face over ``min_area`` mm2:
    the mean curvature H sampled on an n x n grid of the face's parameters (points inside its trim only), and
      jitter       H's departure from itself smoothed over ~2 samples (RMS), over H's spread on the face: small
                   where curvature changes steadily (a fair surface), large where it jumps from sample to sample (a
                   surface through an STL's facets, a formula's creases): what breaks zebra stripes into steps;
      inflections  sign changes of H along the rows and columns, per row (bulging and hollowing by turns: waves).
    Returns [{face, area, jitter, inflections, at}] worst first"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepClass import BRepClass_FaceClassifier
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_IN
    from OCP.gp import gp_Pnt2d
    out = []
    for i, f in enumerate(shape.faces()):
        if f.area < min_area or str(f.geom_type).endswith("PLANE"):
            continue
        u0, u1, v0, v1 = BRepTools.UVBounds_s(f.wrapped)
        ad = BRepAdaptor_Surface(f.wrapped)
        cls = BRepClass_FaceClassifier()
        H = np.full((n, n), np.nan)
        us, vs = np.linspace(u0, u1, n + 2)[1:-1], np.linspace(v0, v1, n + 2)[1:-1]
        for a_, u in enumerate(us):
            for b_, v in enumerate(vs):
                cls.Perform(f.wrapped, gp_Pnt2d(float(u), float(v)), 1e-7)
                if cls.State() != TopAbs_IN:
                    continue
                p = _props(ad, float(u), float(v))
                if p is not None and p.IsCurvatureDefined():
                    H[a_, b_] = p.MeanCurvature()
        if np.isfinite(H).sum() < 50:
            continue
        from scipy.ndimage import gaussian_filter
        m = np.isfinite(H)
        num = gaussian_filter(np.where(m, H, 0.0), 2.0)
        den = gaussian_filter(m.astype(float), 2.0)
        sm = np.where(den > 0.3, num / np.maximum(den, 1e-9), np.nan)
        res = (H - sm)[m & np.isfinite(sm)]
        spread = float(np.nanstd(H)) or 1e-15
        sg = np.sign(np.where(np.abs(H) < 1e-5, 0, H))
        flips = np.nansum(np.abs(np.diff(sg, axis=0)) > 1) + np.nansum(np.abs(np.diff(sg, axis=1)) > 1)
        c = f.center()
        out.append({"face": i, "area": round(f.area), "jitter": round(float(np.sqrt(np.mean(res ** 2))) / spread, 3),
                    "inflections": round(float(flips) / (2 * n), 2), "at": (round(c.X, 1), round(c.Y, 1), round(c.Z, 1))})
    return sorted(out, key=lambda r: -r["jitter"])


def report(shape, slices=7):
    js = joins(shape)
    by = {k: round(sum(j["length"] for j in js if j["kind"] == k), 1) for k in ("sharp", "crease", "tangent", "curvature")}
    return {"join_length": by,
            "creases": sorted([j for j in js if j["kind"] == "crease"], key=lambda j: -j["length"])[:8],
            "tangent_only": sorted([j for j in js if j["kind"] == "tangent"], key=lambda j: -j["length"])[:8],
            "tight": tight(shape)[:5], "outlines": outlines(shape, slices), "fairness": fairness(shape)}


def load(path, part=None):
    import build123d as bd
    if path.endswith(".py"):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "occ_services"))
        ns = runpy.run_path(path)
        return ns["parts"][part] if part else ns["result"]
    return bd.import_step(path)


if __name__ == "__main__":
    a = sys.argv[1:]
    if not a or a[0] in ("-h", "--help"):            # (--help was read as a file name)
        print(__doc__)
        sys.exit(0 if a else 2)
    opt = lambda k, d: type(d)(a[a.index(k) + 1]) if k in a else d
    r = report(load(a[0], opt("--part", "") or None), opt("--slices", 7))
    print("joins (mm of edge):", r["join_length"])
    for label, key in (("creases (1-20 deg: a kink in every highlight)", "creases"), ("tangent only (curvature jumps)", "tangent_only")):
        if r[key]:
            print(label + ":")
            for j in r[key]:
                print(f"   {j['length']:7.1f} mm at {j['at']}: {j['angle']:.1f} deg" + (f", radius {j['radii'][0]} | {j['radii'][1]} mm across" if j["radii"] else ""))
    print("tightest radii:", [(t[0], t[1], t[3]) for t in r["tight"]])
    fr = r["fairness"]
    if fr:
        w = sum(x["area"] for x in fr)
        print(f"fairness (area-weighted): {sum(x['inflections'] * x['area'] for x in fr) / w:.1f} curvature sign changes per "
              f"row (waves; a fair panel ~2-5, one fitted through an STL's facets ~15), curvature noise "
              f"{sum(x['jitter'] * x['area'] for x in fr) / w:.2f}; worst faces: "
              + ", ".join(f"{x['inflections']} / {x['jitter']} ({x['area']} mm2 at {x['at']})"
                          for x in sorted(fr, key=lambda x: -x['inflections'])[:4]) + "  (python -m cad_bench.zebra shows it)")
    lumpy = [o for o in r["outlines"] if o["changes"] > 2]
    print(f"outlines: {len(r['outlines'])} cut, {sum(1 for o in r['outlines'] if o['hollow'] > 0.02)} with a hollow, "
          f"{len(lumpy)} that change between bulging and hollow more than twice")
    for o in lumpy:
        print(f"   {o['axis']} = {o['at']}: {o['changes']} changes, {100 * o['hollow']:.0f}% hollow")
