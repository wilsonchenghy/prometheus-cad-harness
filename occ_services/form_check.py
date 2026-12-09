"""
Form check for printed parts: the measurable signs of a part that reads as primitives glued together rather than one
designed body (see "ONE BODY" in the generation prompt and docs/research/so101_reference.md).

    from occ_services.form_check import form_report
    form_report(solid) -> {"ledges": [...], "radii": [...], "radius_families": n, "notes": [...]}

- ledges: two parallel planar faces facing the same way, 0.05-1.2 mm apart, whose outlines overlap side by side. That
  is a step where two widths nearly match (a 30 mm beam on a 31.2 mm holder leaves 0.6 mm ledges). Real steps are
  either flush (0) or deliberate (>= 1.2 mm, e.g. a 1.5 mm locating tongue).
- seams: edges between two faces of one surface (split coplanar faces): extra lines on the drawing.
- radii: the distinct fillet/round radii (cylindrical and toroidal faces that are not full holes/bosses). Many
  unrelated radii on one part look accidental; product parts use a small family (e.g. R5 outer, R2 rims). Edge
  breaks up to 2 mm count as one family.
- edge_breaks: the share of a part's exposed outer edges (both faces look out into free space: not a pocket rim, not
  a hole's rim) that are raw and sharp (the faces turn >= 60 deg and no fillet / chamfer between them). A raw box is
  100 %, the same box with R1 rounds or 0.5 x 45 chamfers 0 %. The owner's leader arm is ~26 %, a saw-cut chair 100 %.
  A part that reads as made by a professional has its outside edges broken; inside pockets and seats may stay sharp.
- bare_box: a part that is exactly a rectangular block (6 planar faces): on a bought part it is a stand-in, not the
  real model; on a designed part a raw box.
"""

from __future__ import annotations

from typing import Dict, List

import build123d as bd

LEDGE_MIN, LEDGE_MAX = 0.05, 1.2


def _planes(shape):
    out = []
    for f in shape.faces():
        if f.geom_type != bd.GeomType.PLANE or f.area < 4.0:
            continue
        n = f.normal_at()
        c = f.center()
        out.append((f, n, n.dot(c), f.bounding_box()))
    return out


def _hull_depth(shape):
    """Function (p, n) -> depth of p inside the part's convex hull (0 on its surface), or infinity when the face normal
    n points inward relative to the nearest hull face (an inside face near a thin wall is not skin)."""
    import numpy as np
    from scipy.spatial import ConvexHull
    from pcad import tessellate_np
    eq = ConvexHull(tessellate_np(shape, 0.2)[0]).equations     # n.x + d <= 0 inside

    def depth(p, n):
        d = -(eq[:, :3] @ np.array([p.X, p.Y, p.Z]) + eq[:, 3])
        k = int(np.argmin(d))
        return float(d[k]) if float(eq[k, :3] @ np.array([n.X, n.Y, n.Z])) > 0.5 else float("inf")
    return depth


def _pocket_floor(outer, inner, ax: int, tol: float = 0.05) -> bool:
    """True when face ``inner`` (the deeper of two same-facing planes) lies inside a hole of face ``outer``, seen along
    axis ``ax``: the floor of a counterbore or a recess, which is a seat, not a near-flush step."""
    bi = inner.bounding_box()
    lo_i, hi_i = (bi.min.X, bi.min.Y, bi.min.Z), (bi.max.X, bi.max.Y, bi.max.Z)
    try:
        holes = outer.inner_wires()
    except Exception:
        return False
    for w in holes:
        bw = w.bounding_box()
        lo_w, hi_w = (bw.min.X, bw.min.Y, bw.min.Z), (bw.max.X, bw.max.Y, bw.max.Z)
        if all(lo_w[k] - tol <= lo_i[k] and hi_i[k] <= hi_w[k] + tol for k in range(3) if k != ax):
            return True
    return False


def skin_breaks(shape, small: float = 20.0, big: float = 300.0, turn_deg: float = 20.0) -> List[Dict]:
    """Small faces (< ``small`` mm2) on the outer skin of a styled part (one with a freeform face > ``big`` mm2) that
    meet that freeform face across a sharp edge (>= ``turn_deg``): an inside feature (a standoff, a boss, a screw's
    hole) breaking through the shell as a crescent or a sliver. A fillet strip is tangent to its neighbours and is not
    counted. [{"at", "mm2"}] per break (nearby faces grouped). Dec 8: board standoffs sized from an old formula broke
    through the Microduck's crown, two crescents found by eye an hour later."""
    free = [f for f in shape.faces() if f.area > big]   # (any skin face, flat or curved: a boss 0.5 mm proud of a
    #   flat wall is the same mistake as a standoff through a curved crown, Dec 9)
    if not free:
        return []
    fe = {}
    for f in free:
        for e in f.edges():
            fe[hash(e)] = (f, e)
    depth = _hull_depth(shape)
    hits = []
    for f in shape.faces():
        if f.area >= small:
            continue
        c = f.bounding_box().center()                    # (where it is, the same from either kernel: a face's centre
        for e in f.edges():                              #  of mass moved 2 mm with its parametrisation)
            got = fe.get(hash(e))
            if got is None or not got[1].wrapped.IsSame(e.wrapped):
                continue
            p = e.position_at(0.5)
            try:                                         # (on the outer skin: judged by the freeform face's own
                nf = got[0].normal_at(p)                 #  outward normal - the inner skin reads as inside)
                if ((c - p).dot(nf) > 0.05                # (standing out past the skin: a recess cut into it - a
                        and depth(p, nf) <= 1.0           #  screw's spot face - is meant)
                        and f.normal_at(p).get_angle(nf) >= turn_deg):
                    hits.append((c, f.area))
                    break
            except Exception:
                continue
    out: List[Dict] = []
    for c, a in hits:                                    # (a crescent is a few faces: one break each)
        for o in out:
            if (c - bd.Vector(*o["at"])).length < 4.0:
                o["mm2"] = round(o["mm2"] + a, 1)
                break
        else:
            out.append({"at": [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)], "mm2": round(a, 1)})
    return out


def ledges(shape, skin: float = 1.5) -> List[Dict]:
    """Near-flush steps on the outer skin: parallel same-facing planar faces 0.05-1.2 mm apart whose outlines meet or
    overlap (seen along the normal) and which both lie on the outside (within `skin` of the convex hull), i.e. two
    visible surfaces that were meant to be one. Steps inside pockets and seats are functional and not counted."""
    depth = _hull_depth(shape)
    ps = [p for p in _planes(shape) if depth(p[0].center(), p[1]) <= skin + LEDGE_MAX]
    found = []
    for i in range(len(ps)):
        fi, ni, di, bi = ps[i]
        for j in range(i + 1, len(ps)):
            fj, nj, dj, bj = ps[j]
            if ni.dot(nj) < 0.9999:
                continue
            gap = abs(di - dj)
            if not (LEDGE_MIN < gap < LEDGE_MAX - 0.02):     # a step printed as 1.2 is deliberate, not near-flush
                continue
            # outlines must touch or overlap, seen along the normal: compare the boxes in the two in-plane axes
            ax = max(range(3), key=lambda k: abs((ni.X, ni.Y, ni.Z)[k]))
            ok = True
            for k in range(3):
                if k == ax:
                    continue
                lo_i, hi_i = (bi.min.X, bi.min.Y, bi.min.Z)[k], (bi.max.X, bi.max.Y, bi.max.Z)[k]
                lo_j, hi_j = (bj.min.X, bj.min.Y, bj.min.Z)[k], (bj.max.X, bj.max.Y, bj.max.Z)[k]
                if lo_i > hi_j + 0.5 or lo_j > hi_i + 0.5:
                    ok = False
                    break
            if not ok:
                continue
            # adjacent: the two faces are joined by a short connecting face (the step itself) -> share a nearby edge
            if fi.distance_to(fj) > gap + 0.05:
                continue
            if _pocket_floor(*((fi, fj) if di > dj else (fj, fi)), ax):
                continue                                     # a counterbore / recess floor: a seat, not a step
            c = (fi.center() + fj.center()) * 0.5
            found.append({"gap": round(gap, 2), "normal": [round(ni.X, 3), round(ni.Y, 3), round(ni.Z, 3)],
                          "at": [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)], "areas": [round(fi.area), round(fj.area)]})
    return found


def radii(shape) -> List[float]:
    """Distinct round radii: toroidal faces (rolled edges) and cylindrical faces spanning less than a full turn."""
    import math
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Torus
    rs = set()
    for f in shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        t = ad.GetType()
        if t == GeomAbs_Torus:
            rs.add(round(ad.Torus().MinorRadius(), 1))
        elif t == GeomAbs_Cylinder:
            span = ad.LastUParameter() - ad.FirstUParameter()
            if span < math.pi * 0.99:                        # a round, not a hole or boss
                rs.add(round(ad.Cylinder().Radius(), 1))
    return sorted(r for r in rs if r >= 0.5)


EDGE_BREAK = 2.0


def families(rs: List[float], tol: float = 0.25) -> int:
    """Radii within 25% of each other count as one family. Edge breaks (<= 2 mm) are one family: at that size R1.2 and
    R2 are indistinguishable on a printed part, and drawings specify them as one class ("break edges")."""
    small = [r for r in rs if r <= EDGE_BREAK]
    n, last = (1 if small else 0), None
    for r in sorted(r for r in rs if r > EDGE_BREAK):
        if last is None or r > last * (1 + tol):
            n += 1
            last = r
    return n


def seam_lines(shape, min_len: float = 1.0) -> List[Dict]:
    """Edges between two faces of one surface (coplanar planes, or coaxial cylinders of one radius): a union left
    them split, so the drawing shows a line where the part has no edge. Shorter ones than min_len are not listed."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
    emap: Dict[int, list] = {}
    for f in shape.faces():
        for e in f.edges():
            emap.setdefault(hash(e), []).append((e, f))
    out = []
    for lst in emap.values():
        fs = []
        for e, f in lst:
            if not any(f.wrapped.IsSame(g.wrapped) for _, g in fs):
                fs.append((e, f))
        if len(fs) != 2:
            continue
        (e, f1), (_, f2) = fs
        if e.length < min_len:
            continue
        a1, a2 = BRepAdaptor_Surface(f1.wrapped), BRepAdaptor_Surface(f2.wrapped)
        t = a1.GetType()
        if t != a2.GetType():
            continue
        same = False
        if t == GeomAbs_Plane:
            p1, p2 = a1.Plane(), a2.Plane()
            same = abs(abs(p1.Axis().Direction().Dot(p2.Axis().Direction())) - 1) < 1e-7 and abs(p1.Distance(p2.Location())) < 1e-4
        elif t == GeomAbs_Cylinder:
            c1, c2 = a1.Cylinder(), a2.Cylinder()
            same = abs(c1.Radius() - c2.Radius()) < 1e-5 and c1.Axis().IsCoaxial(c2.Axis(), 1e-6, 1e-4)
            if same and _on_periodic_seam(e, f1, f2):
                same = False                     # the cylinder's own parametric seam (u = 0 / 2 pi on both faces):
                #   every cylinder has that edge (inside one face in OCCT's own solids); a STEP writer that labels its
                #   two sides as two faces (SolidCraft's export of one logical face) puts no line on the part
        if same:
            c = e.center()
            out.append({"length": round(e.length, 1), "at": [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)]})
    return out


def _on_periodic_seam(e, f1, f2, tol: float = 1e-6) -> bool:
    """the edge lies on the u-seam (u = 0 = 2 pi) of both faces' periodic surfaces"""
    import math
    try:
        from OCP.BRep import BRep_Tool
        from OCP.ShapeAnalysis import ShapeAnalysis_Surface
        p = e.position_at(0.5)
        from OCP.gp import gp_Pnt
        q = gp_Pnt(p.X, p.Y, p.Z)
        for f in (f1, f2):
            srf = BRep_Tool.Surface_s(f.wrapped)
            if not srf.IsUPeriodic():
                return False
            u = ShapeAnalysis_Surface(srf).ValueOfUV(q, 1e-6).X() % (2 * math.pi)
            if min(u, 2 * math.pi - u) > tol * 100:
                return False
        return True
    except Exception:                                    # noqa: BLE001
        return False


ROUND_MAX = 6.0              # edge rounds on printed parts; larger arcs are the outline (windows, link ends)


def hole_scoops(shape, max_r: float = 8.0) -> List[Dict]:
    """Holes and counterbores that break into a round: a concave cylindrical face (r <= max_r) sharing an edge with a
    fillet (a torus, or a partial cylinder) whose axis is not the hole's. The round is cut into a visible scoop and
    the hole's rim is left ragged: move the hole clear of the round (by its radius plus 1 mm) or make the round
    smaller there."""
    import math
    import numpy as np
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Torus
    faces = list(shape.faces())
    emap: Dict[int, list] = {}
    for i, f in enumerate(faces):
        for e in f.edges():
            emap.setdefault(hash(e), []).append(i)
    info = {}
    for i, f in enumerate(faces):
        ad = BRepAdaptor_Surface(f.wrapped)
        t = ad.GetType()
        if t == GeomAbs_Cylinder:
            ax = ad.Cylinder().Axis()
            info[i] = ("cyl", ad.Cylinder().Radius(), ax, ad.LastUParameter() - ad.FirstUParameter())
        elif t == GeomAbs_Torus:
            info[i] = ("torus", ad.Torus().MinorRadius(), ad.Torus().Axis(), None)
    out, seen = [], set()
    for i, (kind, r, ax, span) in info.items():
        if kind != "cyl" or r > max_r or span < math.pi * 0.99:
            continue                                    # a hole face spans at least half a turn; less is a round
        f = faces[i]
        c = f.center()
        n = f.normal_at(c)
        o, d = ax.Location(), ax.Direction()
        v = np.array([c.X - o.X(), c.Y - o.Y(), c.Z - o.Z()])
        dd = np.array([d.X(), d.Y(), d.Z()])
        radial = v - np.dot(v, dd) * dd
        if np.dot(radial, [n.X, n.Y, n.Z]) >= 0:        # normal points away from the axis: a boss, not a hole
            continue
        for e in f.edges():
            for j in emap.get(hash(e), []):
                if j == i or j not in info:
                    continue
                k2, r2, ax2, span2 = info[j]
                if r2 > ROUND_MAX or abs(r2 - r) < 0.05:
                    continue                            # a window's arc or a slot end, not an edge round
                if k2 == "cyl" and (span2 is None or span2 > math.pi / 2 + 0.05):
                    continue                            # a fillet is at most a quarter turn; more is a bore or boss
                if ax.IsCoaxial(ax2, 1e-3, 1e-3):
                    continue                            # a round around the hole itself (a chamfer-like edge break)
                row = {"d": round(2 * r, 2), "round_r": round(r2, 2), "at": [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)]}
                key = (row["d"], row["round_r"], tuple(row["at"]))
                if key in seen:
                    continue
                seen.add(key)
                out.append(row)
    return out


SHARP_TURN = 60.0            # faces turning at least this much at an edge with nothing between them: a sharp edge
SHARP_SHARE = 0.5            # flag a part whose exposed outer edges are at least this share sharp ...
SHARP_MIN_MM = 60.0          # ... over at least this length (a small pin or a spacer is not a looks problem)


def _ray_mesh(shape, tol: float = 0.3):
    """A triangle mesh of the shape for ray tests; a face that will not mesh with the rest is meshed alone (or left
    out: a ray then escapes through it, which only counts an edge as outer that might not be)."""
    import numpy as np
    import trimesh
    from OCP.BRepTools import BRepTools
    try:
        try:
            vs, ts = shape.tessellate(tol, 0.5)
            return trimesh.Trimesh(np.array([(v.X, v.Y, v.Z) for v in vs]), np.array(ts), process=False)
        except Exception:
            V, T = [], []
            for f in shape.faces():
                try:
                    vs, ts = f.tessellate(tol, 0.5)
                except Exception:
                    continue
                T += [(a + len(V), b + len(V), c + len(V)) for a, b, c in ts]
                V += [(v.X, v.Y, v.Z) for v in vs]
            return trimesh.Trimesh(np.array(V), np.array(T), process=False)
    finally:
        # OCC keeps a triangulation on the faces it meshed, and a later mesh of the part (or of a part that shares
        # faces with it: edge_break's result) reuses it: this coarse one broke the QDD camera mount's collision mesh
        try:
            BRepTools.Clean_s(shape.wrapped)
        except Exception:
            pass


def outer_edges(shape, min_turn: float = SHARP_TURN, min_len: float = 1.0, max_edges: int = 6000):
    """The exposed outer edges of a part: [{"edge", "length", "at", "turn", "sharp"}], or None when the part has more
    than ``max_edges`` edges (not measured).

    An edge is counted when it is longer than ``min_len``, is not the rim of a hole (a concave cylinder or cone) and
    both its faces look out into free space (a short ray off each face, just beside the edge, leaves the part: a
    pocket's rim fails this on the pocket wall). It is sharp when it is convex and its faces turn >= ``min_turn``
    (a 45 deg chamfer's two edges turn 45 deg each: broken; a fillet's are tangent: broken).
    (edge_breaks() sums them; pcad.edge_break() rounds the sharp ones.)"""
    import math
    import numpy as np
    import trimesh
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepOffset import BRepOffset_Analyse
    from OCP.ChFiDS import ChFiDS_Convex
    from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder
    emap: Dict[int, list] = {}
    for f in shape.faces():
        for e in f.edges():
            lst = emap.setdefault(hash(e), [])
            if not any(f.wrapped.IsSame(g.wrapped) for _, g in lst):
                lst.append((e, f))
    if len(emap) > max_edges:
        return None
    ana = BRepOffset_Analyse(shape.wrapped, math.radians(5))
    cand, centers = [], {}
    for lst in emap.values():
        if len(lst) != 2:
            continue
        e = lst[0][0]
        L = e.length
        if L < min_len:
            continue
        p = e.position_at(0.5)
        hole = False
        for _, f in lst:
            ad = BRepAdaptor_Surface(f.wrapped)
            t = ad.GetType()
            if t in (GeomAbs_Cylinder, GeomAbs_Cone):
                ax = (ad.Cylinder() if t == GeomAbs_Cylinder else ad.Cone()).Axis()
                o = bd.Vector(ax.Location().X(), ax.Location().Y(), ax.Location().Z())
                d = bd.Vector(ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z())
                r = (p - o) - d * (p - o).dot(d)
                if f.normal_at(p).dot(r) < 0:                    # the material is outside it: a hole's wall
                    hole = True
        if hole:
            continue
        n1, n2 = lst[0][1].normal_at(p), lst[1][1].normal_at(p)
        turn = n1.get_angle(n2)
        typ = ana.Type(e.wrapped)
        convex = typ.Size() > 0 and typ.First().Type() == ChFiDS_Convex
        ins = []
        if 5.0 <= turn <= 175.0:                             # into face a: away from b's normal at a convex edge
            for na, nb in ((n1, n2), (n2, n1)):
                v = nb - na * nb.dot(na)
                ins.append((-v if convex else v).normalized())
        else:                                                # tangent (or a knife edge): towards the face's centre
            tg = e.tangent_at(0.5)
            for (_, f), n in zip(lst, (n1, n2)):
                v = n.cross(tg)
                if v.length < 1e-9:
                    break
                v = v.normalized()
                c = centers.get(id(f))
                if c is None:
                    c = centers[id(f)] = f.center()
                ins.append(v if v.dot(c - p) >= 0 else -v)
        if len(ins) == 2:
            cand.append((e, L, p, (n1, ins[0]), (n2, ins[1]), turn, convex))
    if not cand:
        return []
    mesh = _ray_mesh(shape)
    O, D = [], []
    for e, L, p, fa, fb, turn, convex in cand:
        for n, v in (fa, fb):                                # just beside the edge on each face, a ray off the face
            o = p + v * 0.6 + n * 0.15
            O.append((o.X, o.Y, o.Z))
            D.append((n.X, n.Y, n.Z))
    hit = mesh.ray.intersects_any(np.array(O), np.array(D))
    return [{"edge": e, "length": L, "at": p, "turn": turn, "sharp": bool(convex and turn >= min_turn)}
            for k, (e, L, p, fa, fb, turn, convex) in enumerate(cand) if not (hit[2 * k] or hit[2 * k + 1])]


def edge_breaks(shape, min_turn: float = SHARP_TURN, min_len: float = 1.0, max_edges: int = 6000,
                neighbours=()) -> Dict:
    """How much of the exposed outer edge length of a part is raw and sharp (see the module notes and outer_edges()).
    ``neighbours``: the parts it touches; an edge lying on one of them (a seat's border, a tab in a slot) is a mating
    edge, sharp on purpose and not seen: it is not counted.
    Returns {"sharp_mm", "outer_mm", "share", "worst": [{"length", "at", "turn"}, ...]} (share None: no outer edges)."""
    oe = outer_edges(shape, min_turn, min_len, max_edges)
    if oe is None:
        return {"sharp_mm": None, "outer_mm": None, "share": None, "worst": [], "skipped": "too many edges"}
    if neighbours:
        nb = []
        for n_ in neighbours:
            if n_ is None:
                continue
            try:
                b = n_.bounding_box(optimal=False)
                nb.append((n_, (b.min.X - 0.3, b.min.Y - 0.3, b.min.Z - 0.3, b.max.X + 0.3, b.max.Y + 0.3, b.max.Z + 0.3)))
            except Exception:
                continue

        def mating(p):                               # exact distance only to the neighbours whose box holds the point
            for n_, (x0, y0, z0, x1, y1, z1) in nb:
                if x0 <= p.X <= x1 and y0 <= p.Y <= y1 and z0 <= p.Z <= z1 and n_.distance_to(p) < 0.3:
                    return True
            return False
        oe = [r for r in oe if not (r["sharp"] and mating(r["at"]))]
    outer = sum(r["length"] for r in oe)
    sh = [r for r in oe if r["sharp"]]
    sharp = sum(r["length"] for r in sh)
    worst = [{"length": round(r["length"], 1), "at": [round(r["at"].X, 1), round(r["at"].Y, 1), round(r["at"].Z, 1)],
              "turn": round(r["turn"])} for r in sorted(sh, key=lambda r: -r["length"])[:4]]
    return {"sharp_mm": round(sharp, 1), "outer_mm": round(outer, 1),
            "share": round(sharp / outer, 3) if outer > 0 else None, "worst": worst}


def bare_box(shape, min_dim: float = 12.0) -> bool:
    """True when the part is one rectangular block (6 planar faces, 12 edges) at least ``min_dim`` on its longest
    side and not a thin sheet (a nickel strip, a label): on a bought part a stand-in for the real model, on a designed
    one a raw box."""
    try:
        fs = shape.faces()
        if len(fs) != 6 or len(shape.edges()) != 12 or any(f.geom_type != bd.GeomType.PLANE for f in fs):
            return False
        b = shape.bounding_box()
        dims = sorted((b.size.X, b.size.Y, b.size.Z))
        if dims[0] < max(1.0, 0.08 * dims[2]):          # a strip, a sheet, a label: really rectangular, not a stand-in
            return False
        return dims[2] >= min_dim
    except Exception:
        return False


def primitive_stand_in(shape, min_dim: float = 15.0) -> bool:
    """True when a bought part is a few boxes and cylinders (an SG90 drawn as case + tabs + boss): planes and
    cylinders only, under 40 faces, at least 6 of them flat, and not thin (a screw, a standoff, a tube is fine)"""
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
        fs = shape.faces()
        if not 6 <= len(fs) < 40:
            return False
        ts = [BRepAdaptor_Surface(f.wrapped).GetType() for f in fs]
        if any(t not in (GeomAbs_Plane, GeomAbs_Cylinder) for t in ts) or ts.count(GeomAbs_Plane) < 6:
            return False
        b = shape.bounding_box()
        dims = sorted((b.size.X, b.size.Y, b.size.Z))
        return dims[2] >= min_dim and dims[1] >= 10.0 and not radii(shape)   # (a round anywhere: modelled, not blocked out)
    except Exception:
        return False


HAND_SIZED_MM = 50.0         # a part this long or longer whose biggest round is under SMALL_ROUND_MM: its corners read
SMALL_ROUND_MM = 1.0         # square from arm's length (R2-3 on hand-sized bodies)
SEAM_MIN_MM = 3.0            # a seam line this long or longer shows on a drawing / an edge overlay
FAMILIES_MAX = 4             # more unrelated radius families on one part than this reads accidental (form_report)
LOOKS_SKIP_PROCESS = ("sheet", "laser", "waterjet", "plasma", "cnc2", "pcb", "film", "fabric", "cable")   # edges
# sharp by nature, deburred by hand: not judged (a chamfer on a routed carbon plate only made the CNC check flag every
# concave corner; wood stays judged: plywood edges are rounded over)
# toothed parts: a gear's tooth edges are its working profile, left as cut (edge_break cannot round involute teeth
# and a failed rounding blocks the round: the RC basher's spur and idler, Nov 20)
LOOKS_SKIP_WORDS = ("gear", "pinion", "spur", "idler", "planet", "sprocket")


def _geom_key(s):
    """Parts that are placed copies of one another (four legs, mirrored brackets) get one measurement."""
    try:
        b = s.bounding_box()
        dims = tuple(sorted(round(v, 1) for v in (b.size.X, b.size.Y, b.size.Z)))
        return (round(s.volume, 0), round(s.area, 0), len(s.faces()), len(s.edges())) + dims
    except Exception:
        return id(s)


def _touching_parts(name, shape, parts, pad: float = 0.5, boxes=None):
    """the other parts whose bounding boxes meet this one's (candidates for a mating edge). ``boxes``: {name: box}
    computed once by the caller (each part's box against every other part's is the cost otherwise)"""
    def box(n, o):
        if boxes is not None and n in boxes:
            return boxes[n]
        b_ = o.bounding_box(optimal=False)
        if boxes is not None:
            boxes[n] = b_
        return b_
    try:
        b = box(name, shape)
    except Exception:
        return []
    out = []
    for m, o in parts:
        if m == name or o is None:
            continue
        try:
            c = box(m, o)
        except Exception:
            continue
        if (b.min.X <= c.max.X + pad and c.min.X <= b.max.X + pad and b.min.Y <= c.max.Y + pad and
                c.min.Y <= b.max.Y + pad and b.min.Z <= c.max.Z + pad and c.min.Z <= b.max.Z + pad):
            out.append(o)
    return out

COAXIAL_GAP = (0.1, 1.0)     # mm between two axes that were meant to be one: a hole and its mate, a pin in its bore


def _cylinders(shape):
    """full-ish cylinder faces (>= ~170 deg of arc: bores, pins, holes; not fillets) with their axes and axial extents"""
    import numpy as np
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    out = []
    for f in shape.faces():
        a = BRepAdaptor_Surface(f.wrapped)
        if a.GetType() != GeomAbs_Cylinder or (a.LastUParameter() - a.FirstUParameter()) < 3.0:
            continue
        c = a.Cylinder()
        ax = c.Axis()
        o, d = ax.Location(), ax.Direction()
        o = np.array([o.X(), o.Y(), o.Z()])
        d = np.array([d.X(), d.Y(), d.Z()])
        d = d / np.linalg.norm(d)
        v0, v1 = a.FirstVParameter(), a.LastVParameter()
        out.append({"r": c.Radius(), "o": o, "d": d, "a0": min(v0, v1), "a1": max(v0, v1),
                    "p0": o + d * v0, "p1": o + d * v1})
    return out


def _axis_gap(c1, c2):
    import numpy as np
    if abs(abs(float(np.dot(c1["d"], c2["d"]))) - 1.0) > 1 - np.cos(np.radians(0.5)):
        return None
    w = c2["o"] - c1["o"]
    s0, s1 = sorted([float(np.dot(c2["p0"] - c1["o"], c1["d"])), float(np.dot(c2["p1"] - c1["o"], c1["d"]))])
    if s1 < c1["a0"] - 2.0 or s0 > c1["a1"] + 2.0:                # the two faces do not overlap along the axis
        return None
    return float(np.linalg.norm(w - np.dot(w, c1["d"]) * c1["d"]))


def near_coaxial(parts, bought=(), boxes=None) -> List[Dict]:
    """Holes, bores and pins in two touching parts whose axes are COAXIAL_GAP apart: meant to be one axis and not
    (a screw hole and its mate, a pin in its bore): a part that assembles under load, or a bolt bent sideways, and it
    reads as a mistake. Exact B-rep (cylinder axes), no meshing. (From the research session's coaxial audit: it found
    every STS3215 robot 0.05 mm off its horn holes, below the floor here.) Pairs of two bought parts are skipped."""
    import itertools
    bought = set(str(x) for x in bought)
    boxes = boxes if boxes is not None else {}
    cyl: Dict = {}
    found = []
    for (na, a), (nb, b) in itertools.combinations(parts, 2):
        if na in bought and nb in bought:
            continue
        A = boxes.get(na) or boxes.setdefault(na, a.bounding_box(optimal=False))
        B = boxes.get(nb) or boxes.setdefault(nb, b.bounding_box(optimal=False))
        if (A.max.X + 1 < B.min.X or B.max.X + 1 < A.min.X or A.max.Y + 1 < B.min.Y or B.max.Y + 1 < A.min.Y
                or A.max.Z + 1 < B.min.Z or B.max.Z + 1 < A.min.Z):
            continue
        ca = cyl.get(na)
        if ca is None:
            ca = cyl[na] = _cylinders(a)
        cb = cyl.get(nb)
        if cb is None:
            cb = cyl[nb] = _cylinders(b)
        best = None
        for c1 in ca:
            for c2 in cb:
                big, small = max(c1["r"], c2["r"]), min(c1["r"], c2["r"])
                if small < 0.5 or big > 30 or (big - small) > max(0.3 * big, 1.5):
                    continue
                g = _axis_gap(c1, c2)
                if g is not None and COAXIAL_GAP[0] <= g <= COAXIAL_GAP[1] and (best is None or g < best[0]):
                    best = (g, c1, c2)
        if best:
            g, c1, c2 = best
            m = (c1["p0"] + c1["p1"]) / 2
            found.append({"a": na, "b": nb, "gap": round(g, 2), "d_a": round(2 * c1["r"], 2),
                          "d_b": round(2 * c2["r"], 2), "at": [round(float(x), 1) for x in m]})
    return sorted(found, key=lambda r: -r["gap"])


SEE_MM2 = 50.0               # mm2 of an inside part (PCB, board, cable) seen through a gap from one view: flagged (the
#                              annulus round a game pad's stick shows ~48 of its PCB, a USB-C mouth ~30: fine)


def _view_name(v) -> str:
    """'front-left', 'top-rear-right', ... for a viewer at unit vector v (front = -Y, right = +X, top = +Z)"""
    w = [("top" if v[2] > 0 else "below") if abs(v[2]) > 0.35 else "",
         ("rear" if v[1] > 0 else "front") if abs(v[1]) > 0.35 else "",
         ("right" if v[0] > 0 else "left") if abs(v[0]) > 0.35 else ""]
    return "-".join(x for x in w if x) or "front"


def see_through(parts, inside, hidden_ok=(), from_below: bool = True, min_mm2: float = SEE_MM2) -> List[Dict]:
    """Inside parts (``inside``: PCB, boards, cables) seen from outside through a gap in the shell: an orthographic
    depth buffer of every part from 25 (above only) / 42 directions, the first part per cell. [{"part", "mm2" (the
    most seen from one view), "at" (a point of it seen), "view"}], the parts over ``min_mm2``."""
    import fnmatch
    import numpy as np
    from kinematics import _manifold
    inside = set(inside)
    meshes, ids, names = [], [], []
    for n, s in parts:
        try:
            mf = _manifold(s)
            if mf is not None:
                m = mf.to_mesh()
                V, T = np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts)
            else:
                tm = _ray_mesh(s)
                V, T = np.asarray(tm.vertices), np.asarray(tm.faces)
        except Exception:
            continue
        if len(T):
            meshes.append((V, T))
            ids.append(np.full(len(T), len(names)))
            names.append(n)
    want = [i for i, n in enumerate(names) if n in inside and not any(fnmatch.fnmatch(n, p) for p in hidden_ok)]
    if not want:
        return []
    tri = np.concatenate([V[T] for V, T in meshes]).astype(float)
    tid = np.concatenate(ids)
    c0 = tri.reshape(-1, 3).mean(0)
    h = max(0.4, float(np.ptp(tri.reshape(-1, 3), 0).max()) / 200.0)   # cell size: ~200 cells across the model
    els = (-60, -30, 0, 30, 60) if from_below else (0, 30, 60)
    dirs = [(0.0, 0.0, 1.0)] + ([(0.0, 0.0, -1.0)] if from_below else []) + \
        [(np.cos(np.radians(e)) * np.cos(np.radians(a)), np.cos(np.radians(e)) * np.sin(np.radians(a)), np.sin(np.radians(e)))
         for e in els for a in range(0, 360, 45)]
    best: Dict[int, Dict] = {}
    for v in dirs:
        v = np.array(v)
        u = np.cross(v, (0, 0, 1.0) if abs(v[2]) < 0.9 else (1.0, 0, 0))
        u /= np.linalg.norm(u)
        w = np.cross(v, u)
        P = tri - c0
        x, y, d = P @ u / h, P @ w / h, -(P @ v)     # d: depth from the viewer (smaller = nearer)
        dx, dy, dd = x[:, 1:] - x[:, :1], y[:, 1:] - y[:, :1], d[:, 1:] - d[:, :1]
        A = dx[:, 0] * dy[:, 1] - dx[:, 1] * dy[:, 0]
        k = np.nonzero(np.abs(A) > 1e-9)[0]          # (edge-on triangles cover nothing)
        gx = (dd[k, 0] * dy[k, 1] - dd[k, 1] * dy[k, 0]) / A[k]     # depth = d0 + gx (x - x0) + gy (y - y0)
        gy = (dd[k, 1] * dx[k, 0] - dd[k, 0] * dx[k, 1]) / A[k]
        r0 = np.ceil(y[k].min(1) - 0.5).astype(np.int64)            # scanlines: the rows whose centre it spans
        nr = np.maximum(np.floor(y[k].max(1) - 0.5).astype(np.int64) - r0 + 1, 0)
        q = np.repeat(np.arange(len(k)), nr)
        yc = (r0[q] + np.arange(len(q)) - np.repeat(np.cumsum(nr) - nr, nr)) + 0.5
        X, Y = x[k][q], y[k][q]
        Xb, Yb = X[:, [1, 2, 0]], Y[:, [1, 2, 0]]
        with np.errstate(divide="ignore", invalid="ignore"):
            xs = X + (yc[:, None] - Y) * (Xb - X) / (Yb - Y)
        on = ((Y - yc[:, None]) * (Yb - yc[:, None]) <= 0) & (Y != Yb)
        lo = np.ceil(np.where(on, xs, np.inf).min(1) - 0.5).astype(np.int64)
        hi = np.floor(np.where(on, xs, -np.inf).max(1) - 0.5).astype(np.int64)
        nc = np.maximum(hi - lo + 1, 0)
        s = np.repeat(np.arange(len(q)), nc)
        xc = (lo[s] + np.arange(len(s)) - np.repeat(np.cumsum(nc) - nc, nc)) + 0.5
        yc, t = yc[s], q[s]
        dep = d[k[t], 0] + gx[t] * (xc - x[k[t], 0]) + gy[t] * (yc - y[k[t], 0])
        cell = (np.floor(xc).astype(np.int64) + 4096) * 8192 + np.floor(yc).astype(np.int64) + 4096
        o = np.argsort((cell << 32) + ((dep - dep.min(initial=0.0)) * 1000).astype(np.int64))   # by cell, then depth (um)
        first = o[np.r_[True, cell[o][1:] != cell[o][:-1]]] if len(o) else o
        seen = tid[k[t[first]]]
        for i in want:
            hit = first[seen == i]
            if not len(hit) or len(hit) * h * h <= best.get(i, {}).get("mm2", 0.0):
                continue
            pts = c0 + np.outer(xc[hit] * h, u) + np.outer(yc[hit] * h, w) - np.outer(dep[hit], v)
            at = pts[np.argmin(((pts - pts.mean(0)) ** 2).sum(1))]
            best[i] = {"part": names[i], "mm2": round(len(hit) * h * h, 1), "at": [round(float(c), 1) for c in at],
                       "view": _view_name(v)}
    return sorted((r for r in best.values() if r["mm2"] >= min_mm2), key=lambda r: -r["mm2"])


def looks_report(parts, bought=(), process=None, with_ledges: bool = True, placeholders=(), inside=None, hidden_ok=(),
                 from_below: bool = True) -> Dict:
    """The assembly's looks measures: {"edge_breaks": [designed parts mostly sharp], "stand_ins": [bought parts that
    are bare boxes], "raw_boxes": [designed parts that are bare boxes], "ledges", "seams" (split faces of one surface),
    "radius_families" (parts with > FAMILIES_MAX unrelated radii), "share": the length-weighted sharp share}.
    ``parts`` = [(name, shape)]; ``process`` the program's PROCESS (str or {part: process}); ``inside`` (the PCB,
    boards, cables) gives "see_through": those seen through a gap in the shell (see_through())."""
    bought = set(str(x) for x in bought)
    proc = process or {}
    sharp_mm = outer_mm = 0.0
    flagged, raw_boxes, stand_ins, memo, steps, small = [], [], [], {}, [], []
    seams, fams = [], []
    boxes: Dict = {}
    for n, s in parts:
        if n in bought:
            if n not in placeholders and (bare_box(s, min_dim=15.0) or primitive_stand_in(s)):   # (a declared placeholder is already listed)
                b = s.bounding_box()
                stand_ins.append({"part": n, "size": [round(b.size.X, 1), round(b.size.Y, 1), round(b.size.Z, 1)]})
            continue
        pr = str(proc.get(n, "print") if isinstance(proc, dict) else proc)
        if pr.startswith(LOOKS_SKIP_PROCESS) or any(w in str(n).lower() for w in LOOKS_SKIP_WORDS):
            continue
        if bare_box(s, min_dim=15.0):
            raw_boxes.append(n)
        nb = _touching_parts(n, s, parts, boxes=boxes)
        k = (_geom_key(s), tuple(sorted(_geom_key(x) for x in nb)))
        first = k not in memo
        if first:
            memo[k] = edge_breaks(s, neighbours=nb)
            if with_ledges and len(s.faces()) <= 800:
                try:
                    lg = ledges(s)
                except Exception:
                    lg = []
                same = max((sum(1 for y in lg if abs(y["gap"] - x["gap"]) < 0.05) for x in lg), default=0)
                if lg and same < 8:                  # eight or more steps of one depth are a texture (a pad's grip
                    steps.append({"part": n, "n": len(lg), "gap": lg[0]["gap"], "at": lg[0]["at"]})   # grooves read as
                                                     # 22 near-flush steps), not two widths that nearly match
                try:                                 # split faces of one surface; unrelated radius families
                    sl = [x for x in seam_lines(s) if x["length"] >= SEAM_MIN_MM]
                    if sl:
                        seams.append({"part": n, "n": len(sl), "length": sl[0]["length"], "at": sl[0]["at"]})
                    rs = radii(s)
                    nf = families(rs)
                    if nf > FAMILIES_MAX:
                        fams.append({"part": n, "n": nf, "radii": rs[:8]})
                except Exception:
                    pass
        eb = memo[k]
        if eb.get("share") is None:
            continue
        if eb["share"] < SHARP_SHARE and max(tuple(s.bounding_box().size)) >= HAND_SIZED_MM:
            try:
                if max(radii(s), default=0.0) < SMALL_ROUND_MM:
                    small.append(n)
            except Exception:
                pass
        sharp_mm += eb["sharp_mm"]
        outer_mm += eb["outer_mm"]
        if eb["share"] >= SHARP_SHARE and eb["sharp_mm"] >= SHARP_MIN_MM:
            flagged.append({"part": n, "share": eb["share"], "sharp_mm": eb["sharp_mm"],
                            "worst": eb["worst"][:2] if first else []})
    flagged.sort(key=lambda r: -r["sharp_mm"])
    try:
        coax = near_coaxial(parts, bought, boxes)
    except Exception:
        coax = []
    try:
        seen = see_through(parts, inside, hidden_ok, from_below) if inside else []
    except Exception:
        seen = []
    return {"edge_breaks": flagged, "see_through": seen, "raw_boxes": raw_boxes, "small_rounds": small, "stand_ins": stand_ins, "ledges": steps,
            "seams": seams, "radius_families": fams, "near_coaxial": coax,
            "share": round(sharp_mm / outer_mm, 3) if outer_mm else None}


def form_report(shape) -> Dict:
    lg = ledges(shape)
    rs = radii(shape)
    fam = families(rs)
    sl = seam_lines(shape)
    sc = hole_scoops(shape)
    notes = []
    if sc:
        notes.append(f"{len(sc)} hole(s) break into a round (" + "; ".join(f"Ø{x['d']:g} at {tuple(x['at'])} into R{x['round_r']:g}"
                                                                     for x in sc[:4])
                     + "): the round is cut into a visible scoop; move the hole clear of the round or shrink the round there")
    if sl:
        notes.append(f"{len(sl)} seam line(s) where two faces of one surface meet ({', '.join(str(x['length']) for x in sl[:4])} mm): "
                     f"a union left them split, so the drawing shows a line with no edge; merge with pcad.unify(part), or, if a "
                     f"hole or cut ends exactly on that face, move it 0.2 mm clear of it")
    if lg:
        notes.append(f"{len(lg)} near-flush step(s) ("
                     + "; ".join(f"{l['gap']} mm at {tuple(l['at'])}, faces facing {tuple(l['normal'])}" for l in lg[:4])
                     + "): make the faces flush or a deliberate step >= 1.2 mm")
    if fam > 4:
        notes.append(f"{fam} unrelated radius families ({', '.join(f'R{r:g}' for r in rs[:8])}): use one family")
    return {"ledges": lg, "radii": rs, "radius_families": fam, "seams": sl, "scoops": sc, "notes": notes}


def stacked_faces(parts, skip=(), gap=(0.5, 3.0), min_area: float = 100.0, min_frac: float = 0.4,
                  budget_s: float = 20.0, skin: float = 3.0) -> List[Dict]:
    """Pairs of designed parts whose flat faces face each other a hairline apart over a large shared area: two plates
    stacked 2 mm apart read as one doubled plate, or as parts overlapping, in every render, even though they do not
    intersect. (Touching faces and fit clearances under 0.5 mm are mates or split lines; a >= 3 mm reveal reads as
    deliberate.) Only a gap that reaches within ``skin`` of the whole assembly's convex hull counts: one inside the
    assembly (a planet above a gearbox floor) is a clearance nobody sees. Returns
    [{"a", "b", "gap_mm", "area_mm2", "at"}]."""
    import time

    import numpy as np
    from shapely.geometry import Polygon as SPoly
    t0 = time.process_time()     # (CPU seconds: the same work is done however busy the machine is)
    names = [n for n, _ in parts if n not in set(skip)]
    shapes = dict(parts)
    planes = {n: [(f, np.array([nv.X, nv.Y, nv.Z]), d, bb) for f, nv, d, bb in _planes(shapes[n]) if f.area >= min_area]
              for n in names}
    boxes = {n: shapes[n].bounding_box() for n in names}

    def outline(face, u, v):
        pts = []
        for e in face.outer_wire().edges():
            for t in np.linspace(0, 1, 12):
                p = e @ t
                q = np.array([p.X, p.Y, p.Z])
                pts.append((q @ u, q @ v))
        poly = SPoly(pts)
        return poly if poly.is_valid else poly.buffer(0)

    try:                                                   # the whole assembly's envelope (bought parts included)
        from scipy.spatial import ConvexHull
        from pcad import tessellate_np                     # (the same points as tessellate(), as arrays)
        env = ConvexHull(np.vstack([tessellate_np(sh, 1.0)[0] for _, sh in parts])).equations
    except Exception:
        env = None
    out = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if time.process_time() - t0 > budget_s:
                return out
            ba, bb_ = boxes[a], boxes[b]
            amin, amax = (ba.min.X, ba.min.Y, ba.min.Z), (ba.max.X, ba.max.Y, ba.max.Z)
            bmin, bmax = (bb_.min.X, bb_.min.Y, bb_.min.Z), (bb_.max.X, bb_.max.Y, bb_.max.Z)
            if any(amin[k] > bmax[k] + gap[1] or bmin[k] > amax[k] + gap[1] for k in range(3)):
                continue
            best = None
            for fa, na, da, _ in planes[a]:
                for fb, nb, db, _ in planes[b]:
                    if na @ nb > -0.999:                    # facing each other: opposite normals
                        continue
                    # b's plane seen from a, along a's outward normal (nb = -na): positive = the faces look at each
                    # other across air; negative = back to back with both parts' material between them (a pad
                    # seated under a roof: its underside and the roof's top are not a gap). abs() took both.
                    g = -(da + db)
                    if not (gap[0] + 1e-6 < g < gap[1] - 1e-6):   # (a reveal of exactly gap[1] is deliberate; a gap of
                        #   exactly gap[0] is a fit: the glass bottle's 0.5 mm liner seat read 0.5 - 1e-15 from build123d
                        #   and 0.5 + 1e-15 from SolidCraft's export, one judged a fit and the other a doubled plate)
                        continue
                    # both faces project onto the plane of fa; their overlap is the shared area
                    u = np.cross(na, [1.0, 0, 0] if abs(na[0]) < 0.9 else [0, 1.0, 0])
                    u /= np.linalg.norm(u)
                    v = np.cross(na, u)
                    try:
                        pa, pb = outline(fa, u, v), outline(fb, u, v)
                        ov = pa.intersection(pb).area
                    except Exception:
                        continue
                    if ov >= min_area and ov >= min_frac * min(fa.area, fb.area) and (best is None or ov > best[1]):
                        # seen from outside? some of the gap must reach the assembly's envelope (a planet 2 mm above a
                        # housing floor inside a gearbox is a clearance nobody sees)
                        try:
                            reg = pa.intersection(pb)
                            geoms = getattr(reg, "geoms", [reg])
                            pts2 = [q for gm in geoms if hasattr(gm, "exterior") for q in gm.exterior.coords]
                            h = (da - db) / 2
                            pts3 = np.array([u * x + v * y + na * h for x, y in pts2])
                            if env is not None and len(pts3) and float(np.min((-(pts3 @ env[:, :3].T + env[:, 3])).min(axis=1))) > skin:
                                continue
                        except Exception:
                            pass
                        c = fa.center()
                        best = (g, ov, [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)])
            if best:
                out.append({"a": a, "b": b, "gap_mm": round(best[0], 2), "area_mm2": round(best[1]), "at": best[2]})
    return out


def _boxes_touch(A, B, pad=0.0):
    return (A.min.X - pad <= B.max.X and B.min.X - pad <= A.max.X and A.min.Y - pad <= B.max.Y
            and B.min.Y - pad <= A.max.Y and A.min.Z - pad <= B.max.Z and B.min.Z - pad <= A.max.Z)


def _common(a, b):
    """a & b as one Compound (intersect returns a ShapeList on some inputs)."""
    r = a.intersect(b)
    if r is None:
        return bd.Compound([])
    return bd.Compound(list(r)) if isinstance(r, (list, bd.ShapeList)) else r


FASTENER_NAME = ("screw", "bolt", "nut", "washer", "insert", "rivet", "dowel", "pin_")

MESH_DEFL = 0.05             # mm: kinematics._manifold's chordal tolerance (each mesh is this close to its B-rep)
MESH_SLACK = 4 * MESH_DEFL   # how far a mesh answer is trusted from the exact one: an overlap's volume by its area
#                              times this, a box or a centre by this; closer to a threshold, the exact B-rep decides
MESH_STATS = {"mesh": 0, "exact": 0}


def _mesh_of(shape, cached: bool = True):
    """the part's manifold mesh when it is a faithful one (its volume within 0.3 % of the B-rep's), else None"""
    try:
        from kinematics import _manifold
        mf = _manifold(shape) if cached else _probe_mesh(shape)
        if mf is None:
            return None
        v = float(shape.volume)                     # (off by no more than its chords' sag: a small bore's prism is
        return mf if v > 0 and abs(mf.volume() - v) <= max(0.003 * v, 1.5 * MESH_DEFL * mf.surface_area()) else None
    #                                                 1 % short at 0.05 mm, and right; a dropped face is far more)
    except Exception:
        return None


def _probe_mesh(shape):
    """the manifold of a simple probe solid (a hole's prism, a ring): kinematics._manifold refuses a prism extruded
    against its face's normal (its triangles come out wound inside out), so this one turns such a mesh the right way"""
    import manifold3d
    import numpy as np
    import trimesh
    from pcad import tessellate_np
    V, T = tessellate_np(shape, MESH_DEFL, 0.3)
    m = trimesh.Trimesh(V, T, process=True)
    m.merge_vertices(digits_vertex=6)
    m.update_faces(m.nondegenerate_faces())
    if not m.is_watertight:
        return None
    if m.volume < 0:
        m.invert()
    mf = manifold3d.Manifold(manifold3d.Mesh(vert_properties=np.asarray(m.vertices, dtype=np.float32),
                                             tri_verts=np.asarray(m.faces, dtype=np.uint32)))
    return mf if mf.status() == manifold3d.Error.NoError and not mf.is_empty() else None


def _vs_threshold(ma, b, thr: float):
    """Is the exact common volume of a part (``ma``, its _mesh_of) and the simple solid ``b`` above ``thr``?
    "above" / "below" when the meshes say so beyond MESH_SLACK, None when only the exact B-rep can tell."""
    mb = _mesh_of(b, cached=False) if ma is not None else None
    if mb is None:
        return None, None
    c = ma ^ mb
    v = c.volume()
    if v <= 1e-9:                                   # apart: by more than both meshes' error, the B-rep's are too
        return ("below" if ma.min_gap(mb, 1.0) > 2 * MESH_SLACK else None), c
    err = c.surface_area() * MESH_SLACK + 1e-3
    return ("below" if v + err < thr else "above" if v - err > thr else None), c


def _hull_of(d, hulls, shapes):
    if d not in hulls:
        try:
            import numpy as np  # noqa: F401
            from scipy.spatial import ConvexHull
            from pcad import tessellate_np
            hulls[d] = ConvexHull(tessellate_np(shapes[d], 0.5)[0]).equations
        except Exception:
            hulls[d] = None
    return hulls[d]


def _mesh_skips(ma, p3, b, d, nv, plane, hulls, shapes, bbox_all, min_depth) -> bool:
    """pass_through's last tests on the meshed fragment of bought part ``b`` beyond the opening (``p3``): True when the
    meshes show beyond doubt that the exact tests would skip it (too small, touching another part, inside the part's
    own hull, too shallow); False when the exact fragment must be made (it is reported, or a test is too close)."""
    import numpy as np
    r, cm = _vs_threshold(ma, p3, 1.0)
    if r == "below":
        return True                                    # frag.volume < 1.0
    if r is None or cm is None or cm.is_empty():
        return False
    lo, hi = np.array(cm.bounding_box()[:3]), np.array(cm.bounding_box()[3:])
    s_ = MESH_SLACK

    def touch(a0, a1, B, pad=0.5):
        return bool(np.all(a0 - pad <= np.array([B.max.X, B.max.Y, B.max.Z]))
                    and np.all(np.array([B.min.X, B.min.Y, B.min.Z]) - pad <= a1))
    inner, outer = (lo + s_, hi - s_), (lo - s_, hi + s_)       # the exact box lies between these two
    others = [o for o in bbox_all if o not in (b, d)]
    if np.all(inner[0] <= inner[1]) and any(touch(*inner, bbox_all[o]) for o in others):
        return True                                    # touches another part even shrunk by the slack: a drive
    if any(touch(*outer, bbox_all[o]) for o in others):
        return False                                   # might touch: the exact box decides
    eq = _hull_of(d, hulls, shapes)
    m_ = s_ * np.sqrt(3)                               # how far the exact box's centre or corner can be
    if eq is not None:
        dist = eq[:, :3] @ ((lo + hi) / 2) + eq[:, 3]
        if np.all(dist + m_ < -0.2):
            return True                                # inside the part's own envelope, whatever the slack
        if not np.any(dist - m_ >= -0.2):
            return False                               # too close to the hull to say
    cs = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    depth = float((cs @ nv - plane).max())
    if depth + m_ < min_depth:
        return True                                    # shallower than min_depth whatever the slack
    return False                                       # it may be reported: the exact fragment says


def pass_through(parts, bought=(), allowed=(), min_depth: float = 0.5, reach: float = 40.0,
                 budget_s: float = 15.0) -> List[Dict]:
    """Bought parts that pass through an opening in a designed part and stick out past its outer face: a connector
    through a floor slot, a shaft or boss poking out of a bore. No solid overlaps (the opening clears it), so the
    collision checks pass, yet it is an exposed lump, an unguarded connector with no cable route, or a shaft end
    nobody meant to show. A protrusion that touches another part (a servo spline in its horn, a rod in its clevis, a
    hip output in the leg) is taken as a drive, one inside the part's own convex hull (into a hollow foot) as
    enclosed, and one wider than the opening right at the face (a screw head, a flange) as seated; none is flagged. Fasteners are skipped; ``allowed`` = [(bought, designed), ...] pairs declared as meant
    (PASS_THROUGH). The side where the bought part reaches less far is the protrusion (a stator standing on a floor
    reaches 60 mm up and its connector 2 mm below: the connector is flagged, not the stator). Returns
    [{"bought", "part", "depth_mm", "at", "normal"}]."""
    import time

    import numpy as np
    t0 = time.process_time()     # (CPU seconds: the same work is done however busy the machine is)
    shapes = dict(parts)
    bought = [n for n in bought if n in shapes and not any(k in n.lower() for k in FASTENER_NAME)]
    ok = {(str(a), str(b)) for a, b, *_ in allowed}
    designed = [n for n, _ in parts if n not in set(bought) and not any(k in n.lower() for k in FASTENER_NAME)]
    from pcad import cached_bbox
    bbox = {n: cached_bbox(shapes[n]) for n in bought + designed}
    bbox_all = {n: cached_bbox(shapes[n]) for n, _ in parts}

    def near(a, b, pad=1.0):
        A, B = bbox[a], bbox[b]
        return (A.min.X - pad <= B.max.X and B.min.X - pad <= A.max.X and A.min.Y - pad <= B.max.Y
                and B.min.Y - pad <= A.max.Y and A.min.Z - pad <= B.max.Z and B.min.Z - pad <= A.max.Z)

    def corners(bb):
        return np.array([[x, y, z] for x in (bb.min.X, bb.max.X) for y in (bb.min.Y, bb.max.Y) for z in (bb.min.Z, bb.max.Z)])

    out, seen, hulls, meshes = [], set(), {}, {}
    for d in designed:
        peers = [b for b in bought if (b, d) not in ok and near(b, d)]
        if not peers:
            continue
        for f in shapes[d].faces():
            if time.process_time() - t0 > budget_s:
                return out
            if f.geom_type != bd.GeomType.PLANE or not f.inner_wires():
                continue
            n = f.normal_at()
            nv = np.array([n.X, n.Y, n.Z])
            try:                                   # outward: a point just off the face material is outside the part
                vs, tris = f.tessellate(0.2)
                p = sum((vs[i] for i in tris[0]), bd.Vector()) * (1 / 3)
                if shapes[d].is_inside(p + n * 0.3):
                    nv, n = -nv, -n
            except Exception:
                continue
            plane = float(nv @ np.array([f.center().X, f.center().Y, f.center().Z]))
            for w in f.inner_wires():
                try:
                    h = bd.Face(w)
                except Exception:
                    continue
                hb = h.bounding_box()
                for b in peers:
                    B = bbox[b]
                    if (B.max.X < hb.min.X - 0.1 or B.min.X > hb.max.X + 0.1 or B.max.Y < hb.min.Y - 0.1
                            or B.min.Y > hb.max.Y + 0.1 or B.max.Z < hb.min.Z - 0.1 or B.min.Z > hb.max.Z + 0.1):
                        continue
                    c = corners(B) @ nv - plane
                    if not (0 < c.max() < -c.min()):  # the part must reach out a little and mostly sit on the inside
                        continue
                    # each test below is asked of the meshes first (manifold3d, milliseconds) and of the exact B-rep
                    # only when the mesh answer is within MESH_SLACK of the threshold, or the part would be reported:
                    # 16 exact booleans on the cycloidal drive's bearings took 46 s and 2.8 GB (Nov 16)
                    ma = meshes[b] if b in meshes else meshes.setdefault(b, _mesh_of(shapes[b]))
                    try:
                        sh = shapes[b]
                        p1 = bd.extrude(h, 1.0, dir=-n)
                        r1, _ = _vs_threshold(ma, p1, 0.05)
                        MESH_STATS["mesh" if r1 else "exact"] += 1
                        if r1 == "below" or (r1 is None and _common(sh, p1).volume < 0.05):     # not in the opening
                            continue
                        try:                               # wider than the opening right on the face: a screw head
                            ring = bd.extrude(bd.offset(h, 0.8), 0.3, dir=n) - bd.extrude(h, 0.4, dir=n)
                            p2 = bd.Pos(*(n * 0.02)) * ring
                            r2, _ = _vs_threshold(ma, p2, 0.05)
                            MESH_STATS["mesh" if r2 else "exact"] += 1
                            if r2 == "above" or (r2 is None and _common(sh, p2).volume > 0.05):  # or flange seated on
                                continue                                                          # it, clamping
                        except Exception:
                            pass
                        p3 = bd.extrude(h, max(reach, float(c.max()) + 1.0), dir=n)                # to its far end
                        if _mesh_skips(ma, p3, b, d, nv, plane, hulls, shapes, bbox_all, min_depth):
                            MESH_STATS["mesh"] += 1
                            continue
                        MESH_STATS["exact"] += 1
                        frag = _common(sh, p3)
                        if frag.volume < 1.0:
                            continue
                        fb = frag.bounding_box()
                        depth = float((corners(fb) @ nv - plane).max())
                    except Exception:
                        continue
                    if any(o not in (b, d) and _boxes_touch(fb, bbox_all[o], 0.5) for o in bbox_all):
                        continue                   # it drives or carries something out there (a horn, a rod end, a leg)
                    _hull_of(d, hulls, shapes)
                    fc = fb.center()
                    if hulls[d] is not None and np.all(hulls[d][:, :3] @ np.array([fc.X, fc.Y, fc.Z]) + hulls[d][:, 3] < -0.2):
                        continue                   # inside the part's own envelope (a hollow foot, a closed box): not exposed
                    ctr = h.center()
                    key = (b, d, round(ctr.X), round(ctr.Y), round(ctr.Z))
                    if depth < min_depth or key in seen:
                        continue
                    seen.add(key)
                    out.append({"bought": b, "part": d, "depth_mm": round(depth, 1),
                                "at": [round(ctr.X, 1), round(ctr.Y, 1), round(ctr.Z, 1)],
                                "normal": [round(float(x), 2) for x in nv]})
    return out


def connector_clearance(parts, connectors, min_mm3: float = 0.5) -> List[Dict]:
    """CONNECTORS = [{"part", "at", "dir", "d", "length", "name"?}]: the plug and the first bend of its cable need a
    free path. The envelope is a cylinder of diameter d from ``at`` (the connector's mating face) along ``dir`` for
    ``length`` mm (plug body + cable bend). Returns one entry per connector: {"name", "part", "blocked_by": [...]}."""
    shapes = dict(parts)
    out = []
    for k, c in enumerate(connectors or []):
        try:
            at, dv = bd.Vector(*c["at"]), bd.Vector(*c["dir"]).normalized()
            env = bd.Solid.make_cylinder(float(c["d"]) / 2, float(c["length"]), bd.Plane(origin=at + dv * 0.05, z_dir=dv))
            eb = env.bounding_box()
            hit = []
            for n, sh in parts:
                if n == c.get("part"):
                    continue
                b = sh.bounding_box()
                if (b.max.X < eb.min.X or b.min.X > eb.max.X or b.max.Y < eb.min.Y or b.min.Y > eb.max.Y
                        or b.max.Z < eb.min.Z or b.min.Z > eb.max.Z):
                    continue
                v = _common(sh, env).volume
                if v > min_mm3:
                    hit.append({"part": n, "volume": round(v, 1)})
            out.append({"name": str(c.get("name") or f"connector {k + 1}"), "part": c.get("part"), "blocked_by": hit})
        except Exception as e:
            out.append({"name": str(c.get("name") or f"connector {k + 1}"), "part": c.get("part"), "error": str(e)})
    return out


def outline_kinks(shape, min_face: float = 200.0, min_edge: float = 2.0, turn_deg: float = 15.0) -> list:
    """Where a flat face's outline turns sharply at a curve: an arc (or spline) meeting a line or another arc at an
    angle instead of tangent - the "boot" a designer never draws (Dec 9: a yoke plate made of a disk and a slanted
    polygon; the owner caught it, the harness had not). Outer outlines of faces over ``min_face`` mm2; corners where
    both edges are straight are left alone (a box's corner is a corner). Returns [{"at": (x, y, z), "turn": deg}]."""
    import math
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    out = []
    try:
        faces = shape.faces()
    except Exception:                                  # noqa: BLE001
        return out
    for f in faces:
        try:
            if f.geom_type.name != "PLANE" or f.area < min_face:
                continue
            edges = [e for e in f.outer_wire().order_edges() if e.length >= min_edge]
        except Exception:                              # noqa: BLE001
            continue
        if len(edges) < 2:
            continue
        for i in range(len(edges)):
            a, b = edges[i - 1], edges[i]
            if a.geom_type.name == "LINE" and b.geom_type.name == "LINE":
                continue
            try:
                pa, pb = a.position_at(1.0), b.position_at(0.0)
                if (pa - pb).length > 0.05:
                    continue
                ta, tb = a.tangent_at(1.0), b.tangent_at(0.0)
            except Exception:                          # noqa: BLE001
                continue
            c = max(-1.0, min(1.0, ta.dot(tb)))
            turn = math.degrees(math.acos(c))
            if turn_deg < turn < 175.0:
                out.append({"at": (round(pb.X, 1), round(pb.Y, 1), round(pb.Z, 1)), "turn": round(turn, 1)})
    return out


def concave_edges(shape, min_len: float = 3.0) -> list:
    """The inside corners of a solid: edges whose two faces meet at more than 180 deg inside (where a boss stands on
    a plate, a beam enters a housing). Returns [{"mid": (x, y, z), "length": mm}]. A professional part rounds them
    (looks and stress); scdesign.edge_break rounds only the outside ones."""
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.TopAbs import TopAbs_IN
    from OCP.gp import gp_Pnt
    out = []
    try:
        solid = shape.solids()[0] if shape.solids() else shape
    except Exception:                                  # noqa: BLE001
        return out
    owners: dict = {}                                  # edge -> the faces that share it
    for f in solid.faces():
        for e in f.edges():
            owners.setdefault(e, []).append(f)
    for e, faces in owners.items():
        try:
            if e.length < min_len or len(faces) != 2:
                continue
            pm = e.position_at(0.5)
            n1, n2 = faces[0].normal_at(pm), faces[1].normal_at(pm)
            if abs(n1.dot(n2)) > 0.995:                # (tangent faces: a seam, not a corner)
                continue
            t1 = e.tangent_at(0.5).cross(n1).normalized()   # (across the edge, in face 1: towards it or away)
            if faces[0].distance_to(pm + t1 * 0.2) > faces[0].distance_to(pm - t1 * 0.2):
                t1 = -t1                                     # (now pointing away from the edge, into face 1)
            if n2.dot(t1) > 0.05:                            # (face 2 faces the way face 1 runs on: an inside corner)
                out.append({"mid": (pm.X, pm.Y, pm.Z), "length": e.length})
        except Exception:                              # noqa: BLE001
            continue
    return out
