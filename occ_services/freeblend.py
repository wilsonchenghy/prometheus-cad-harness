"""A blend between two freeform bodies, built as its own body (Oct 11).

    out, log = blend(a, b, reach=300)          # a + b with the seam between them filled by a tangent blend

Why: the kernel's fillet does not build on the seam of two lofted bodies (a wing into a fuselage, a pod into a car's
body: it failed at every radius from 400 to 40 mm), and pcad.blend_union, which uses it, returns the plain union.

How: no fillet is asked of the kernel. Along the seam (where the two skins cross), in the plane across it at each
sample:
  - walk ``reach`` along each skin away from the other body: two rail points, one on a, one on b;
  - draw a cubic from one to the other that leaves each skin along that skin (so it is tangent to both), started a
    hair (EPS) under each skin so the union cuts cleanly instead of along a tangency;
  - close it through a point inside both bodies: a flat section of the blend.
The sections of a stretch are lofted as ONE body and united with a and b; if the kernel will not take it whole it
is cut at a section's plane and united in halves. Where the seam doubles back close to itself (round a wing's
trailing edge) the reach is cut to the room there, and a run stops where no room is left.

It is a look and a surface, not a rolling-ball fillet: the cross-section is a cubic, not an arc, and its size is the
reach along the skins, not a radius. Check the result with cad_bench.surface_quality: the seam's crease should be gone.
"""
import math
import os

import build123d as bd
import numpy as np

EPS = 0.001         # mm: how far under each skin the blend starts (0.05 left a 4 deg crease along each rail; 0 loses runs)
THIN = 0.03          # a blend narrower than this share of the reach is not made
KERF = 0.15          # mm: half the width of the cut that severs a skin along a blend's edge (united())
FADE = 4             # sections over which a blend's reach grows from its end
SHALLOW = 20.0       # deg: under this angle between the two skins there is no blend to make
FULL = 0.62          # the cubic's handles, as a share of the reach (0.55 is near a circular arc for a square corner)


class _Skin:
    """a body's faces, with the nearest point, its outward normal"""

    def __init__(self, solid):
        self.solid = solid
        self.faces = list(solid.faces())
        self.solids = list(solid.solids())
        self.sign = {}
        self._seed = None if os.environ.get("FREEBLEND_EXACT") == "1" else False   # built on first use

    def _seeds(self):
        """a KD-tree over points sampled inside each face, with their (face, u, v): the start for a local projection.
        (The kernel's exact distance to every face took 40 ms a call on a lofted body: a 140 mm seam took 15 min)"""
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.IntTools import IntTools_FClass2d
        from OCP.BRepTools import BRepTools
        from OCP.TopAbs import TopAbs_IN, TopAbs_ON
        from OCP.gp import gp_Pnt2d
        from scipy.spatial import cKDTree
        pts, ref = [], []
        self._ad, self._cls, self._bounds = [], [], []
        for k, f in enumerate(self.faces):
            ad = BRepAdaptor_Surface(f.wrapped)
            cls = IntTools_FClass2d(f.wrapped, 1e-7)
            u0, u1, v0, v1 = BRepTools.UVBounds_s(f.wrapped)
            self._ad.append(ad)
            self._cls.append(cls)
            self._bounds.append((u0, u1, v0, v1))
            # samples about every 1/150 of the face's extent each way (48 a side left 350 mm between samples on an
            # airliner's wing, and a projection seeded on the wrong skin of the thin wing stopped on that skin)
            path = lambda q: float(np.linalg.norm(np.diff(np.array(q), axis=0), axis=1).sum())
            val = lambda u, v: (lambda q: (q.X(), q.Y(), q.Z()))(ad.Value(u, v))
            lu = max(path([val(u, v) for u in np.linspace(u0, u1, 17)]) for v in (v0, 0.5 * (v0 + v1), v1))
            lv = max(path([val(u, v) for v in np.linspace(v0, v1, 17)]) for u in (u0, 0.5 * (u0 + u1), u1))
            span = max(lu, lv, 1e-6)
            nu_ = int(min(400, max(24, 150 * lu / span)))
            nv_ = int(min(400, max(24, 150 * lv / span)))
            for u in np.linspace(u0, u1, nu_):
                for v in np.linspace(v0, v1, nv_):
                    if cls.Perform(gp_Pnt2d(u, v)) in (TopAbs_IN, TopAbs_ON):
                        q = ad.Value(u, v)
                        pts.append((q.X(), q.Y(), q.Z()))
                        ref.append((k, u, v))
        self._tree, self._ref = cKDTree(np.array(pts)), ref
        from OCP.BRepExtrema import BRepExtrema_ExtPF
        from OCP.Extrema import Extrema_ExtAlgo_Tree, Extrema_ExtFlag_MIN
        self._pf = []
        for f in self.faces:                       # the kernel's own point-face search, its tree built once
            ext = BRepExtrema_ExtPF()
            ext.Initialize(f.wrapped, Extrema_ExtFlag_MIN, Extrema_ExtAlgo_Tree)
            self._pf.append(ext)
        self._edges = []
        for e in self.solid.edges():
            bb = e.bounding_box()
            self._edges.append((e, np.array([bb.min.X, bb.min.Y, bb.min.Z]), np.array([bb.max.X, bb.max.Y, bb.max.Z])))

    def _fast(self, p):
        """(distance, point, face) by a Newton projection from the nearest samples, or None where it is not sure
        (the foot point leaves its face: an edge or a corner is nearest; the exact search answers those)"""
        from OCP.Extrema import Extrema_GenLocateExtPS
        from OCP.TopAbs import TopAbs_IN, TopAbs_ON
        from OCP.gp import gp_Pnt, gp_Pnt2d
        if self._seed is False:
            self._seeds()
            self._seed = True
        _, idx = self._tree.query(p, k=8)
        best, tried = None, set()
        P = gp_Pnt(*map(float, p))
        for i in np.atleast_1d(idx):
            k, u, v = self._ref[int(i)]
            if (k, round(u, 9), round(v, 9)) in tried:
                continue
            tried.add((k, round(u, 9), round(v, 9)))
            ext = Extrema_GenLocateExtPS(self._ad[k], 1e-9, 1e-9)
            try:
                ext.Perform(P, u, v, False)
            except Exception:
                return None
            if not ext.IsDone():
                return None
            uu, vv = ext.Point().Parameter()
            u0, u1, v0, v1 = self._bounds[k]
            if not (u0 - 1e-9 <= uu <= u1 + 1e-9 and v0 - 1e-9 <= vv <= v1 + 1e-9) or \
                    self._cls[k].Perform(gp_Pnt2d(uu, vv)) not in (TopAbs_IN, TopAbs_ON):
                return None
            q = ext.Point().Value()
            d = q.Distance(P)
            if best is None or d < best[0]:
                best = (d, np.array([q.X(), q.Y(), q.Z()]), self.faces[k], (uu, vv))
        # and the kernel's own tree search on every face: the nearer of the two answers (each misses some the other finds)
        v0 = bd.Vertex(*map(float, p))
        for k, (f, ext) in enumerate(zip(self.faces, self._pf)):
            ext.Perform(v0.wrapped, f.wrapped)
            if ext.IsDone():
                for i in range(1, ext.NbExt() + 1):
                    d = ext.SquareDistance(i) ** 0.5
                    if best is None or d < best[0] - 1e-9:
                        q = ext.Point(i)
                        best = (d, np.array([q.X(), q.Y(), q.Z()]), f, ext.Parameter(i))
        # the nearest sample's face must agree with the exact answer's: a projection found on a face that is not the
        # nearest one would be a local minimum. Trust it only when no sample is much nearer than the foot point
        if best is None or float(np.min(np.linalg.norm(self._tree.data[np.atleast_1d(idx)] - p, axis=1))) < best[0] - 1e-6:
            return None
        # a face's edge nearer than the foot point: the nearest point may be across it (the other skin of a thin wing at
        # its sharp trailing edge, where 13 of 2579 projections stopped on the wrong skin). The exact search answers
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
        v = None
        for e, lo, hi in self._edges:
            if float(np.linalg.norm(np.maximum(0.0, np.maximum(lo - p, p - hi)))) >= best[0] - 1e-6:
                continue
            v = v or bd.Vertex(*map(float, p))
            ex = BRepExtrema_DistShapeShape(v.wrapped, e.wrapped)
            if ex.IsDone() and ex.NbSolution() and ex.Value() < best[0] - 1e-6:
                return None
        return best

    def near(self, p):
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
        best = self._fast(np.asarray(p, float)) if self._seed is not None else None
        if best is None:
            v = bd.Vertex(*p)
            for f in self.faces:
                ex = BRepExtrema_DistShapeShape(v.wrapped, f.wrapped)
                if ex.IsDone() and ex.NbSolution() and (best is None or ex.Value() < best[0]):
                    q = ex.PointOnShape2(1)
                    best = (ex.Value(), np.array([q.X(), q.Y(), q.Z()]), f)
        q, f = best[1], best[2]
        if len(best) > 3:                                        # the foot point's own parameters: no second projection
            from OCP.BRepGProp import BRepGProp_Face
            from OCP.gp import gp_Pnt, gp_Vec
            nv = gp_Vec()
            BRepGProp_Face(f.wrapped).Normal(best[3][0], best[3][1], gp_Pnt(), nv)
            n = _unit(np.array([nv.X(), nv.Y(), nv.Z()]))
        else:
            n = f.normal_at(bd.Vector(*q))
            n = np.array([n.X, n.Y, n.Z])
        # outward, checked once a face: a lofted body's faces can come with their normals pointing in, and then the
        # blend starts ABOVE that skin instead of under it (a raised lip along the wing, with its own shadow)
        k = hash(f.wrapped)
        if k not in self.sign:
            probe = q + 0.5 * n
            self.sign[k] = -1.0 if any(so.is_inside(tuple(probe)) for so in self.solids) else 1.0
        return q, self.sign[k] * n


def _unit(v):
    return v / (np.linalg.norm(v) + 1e-12)


def seam(a, b, u=None):
    """the edges of a + b that lie on both skins"""
    u = a + b if u is None else u
    sa, sb = bd.Compound(children=list(a.faces())), bd.Compound(children=list(b.faces()))
    out = []
    for e in u.edges():
        if e.length < 0.5:
            continue
        pts = [bd.Vertex(*tuple(e.position_at(t))) for t in (0.25, 0.5, 0.75)]
        if all(sa.distance_to(v) < 0.02 and sb.distance_to(v) < 0.02 for v in pts):
            out.append(e)
    return u, out


def _sections(a, b, edge, reach, step, log, under=None, limit=True, adapt=False):
    """[(wire or None)] along a seam edge: the blend's flat cross-sections, None where there is no room"""
    A, B = _Skin(a), _Skin(b)
    n = max(12, int(edge.length / step))
    ts = np.linspace(0, 1, n, endpoint=False) if edge.is_closed else np.linspace(0, 1, n)
    if adapt:                                                    # more sections where the seam turns (a wing's nose):
        for _ in range(3):                                       # 60 mm apart there, the blend's edge left the wing's
            tn = [_unit(np.array(tuple(edge.tangent_at(t)))) for t in ts]      # outline by 6 mm between sections
            nxt = list(range(1, len(ts))) + ([0] if edge.is_closed else [])
            add = [(ts[i] + 0.5 * ((ts[j] - ts[i]) % 1.0 if edge.is_closed else ts[j] - ts[i])) % (1.0 if edge.is_closed else 2.0)
                   for i, j in enumerate(nxt) if float(tn[i] @ tn[j]) < math.cos(0.12)]
            if not add or len(ts) + len(add) > 3 * n:
                break
            ts = np.sort(np.concatenate([ts, add]))
        n = len(ts)
    P = np.array([tuple(edge.position_at(t)) for t in ts])
    T = np.array([tuple(edge.tangent_at(t)) for t in ts])
    if adapt:
        # a CORNER of the seam (a wing's sharp trailing edge) gets a fan of sections turning round it. Without one the
        # blend's edge on the other skin jumped from above the wing to below in one 800 mm chord, 40 mm off the skin
        Pn, Tl = [], []
        for i in range(n):
            Pn.append(P[i])
            Tl.append(T[i])
            j = i + 1 if i + 1 < n else (0 if edge.is_closed else None)
            if j is None:
                continue
            ti, tj = _unit(T[i]), _unit(T[j])
            turn = math.acos(max(-1.0, min(1.0, float(ti @ tj))))
            if turn > 0.3:
                across = P[j] - P[i]
                mid = _unit(across) if np.linalg.norm(across) > 1e-6 else _unit(ti + tj)
                for f in np.linspace(0, 1, int(math.ceil(turn / 0.12)) + 2)[1:-1]:
                    Pn.append(0.5 * (P[i] + P[j]))
                    Tl.append(_unit((1 - 2 * f) * ti + 2 * f * mid) if f < 0.5 else _unit((2 - 2 * f) * mid + (2 * f - 1) * tj))
        P, T, n = np.array(Pn), np.array(Tl), len(Pn)
    # the room at each sample: how near the seam comes back to itself (a wing's trailing edge, a thin fin)
    far = np.abs(np.subtract.outer(np.arange(n), np.arange(n)))
    far = np.minimum(far, n - far) if edge.is_closed else far
    D = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=2)
    D[far < max(3, n // 10)] = 1e9
    room = D.min(axis=1)
    # ... and how tightly the seam itself turns (round a leading or trailing edge): a blend cannot be wider than that
    Tn = T / (np.linalg.norm(T, axis=1)[:, None] + 1e-12)
    for i in range(n):
        j, k = (i - 1) % n if edge.is_closed else max(i - 1, 0), (i + 1) % n if edge.is_closed else min(i + 1, n - 1)
        turn = math.acos(max(-1.0, min(1.0, float(Tn[j] @ Tn[k]))))
        arc = np.linalg.norm(P[k] - P[i]) + np.linalg.norm(P[i] - P[j])
        if turn > 1e-6:
            room[i] = min(room[i], 1.2 * arc / turn)             # (0.40 of this is taken below: half the turn's radius)
    out, shallow, frames = [None] * n, 0, []
    # first what each sample can have: the two skins' normals there and the reach the room allows (None: no blend)
    can = []
    for i in range(n):
        p, t = P[i], _unit(T[i])
        frames.append((p, t))
        # (limit=False: the full reach everywhere. For united(), where b's end of each section is put on a plane: cut
        #  down round a wing's nose, the sections there were short at a's end and long at b's, and the surface folded)
        r = min(reach, 0.40 * room[i]) if limit else reach
        if r < THIN * reach:                                      # (0.12 stopped a wing's blend short of its leading
            can.append(None)                                      #  edge: a gap showed there. A thin blend wraps it)
            continue
        _, na = A.near(p)
        _, nb = B.near(p)
        open_ = math.degrees(math.acos(max(-1.0, min(1.0, float(na @ nb)))))
        if not SHALLOW < open_ < 179.0:                           # the skins run on smoothly into each other here:
            can.append(None)                                      # nothing to blend. (Near 180 is a GROOVE between two
                                                                  # skins lying back to back, a pod on a body: blended)
            shallow += 1
            continue
        can.append((r, na, nb))
    # a stretch fades in and out over its first and last few sections, so a blend ends in a point, not a blunt step
    def fade(i):
        k = 1
        while k <= FADE:
            j0, j1 = i - k, i + k
            if edge.is_closed:
                j0, j1 = j0 % n, j1 % n
            if j0 < 0 or j1 >= n or can[j0] is None or can[j1] is None:
                break
            k += 1
        x = min(1.0, k / (FADE + 1.0))
        return 0.10 + 0.90 * x * x * (3 - 2 * x)
    worst = 0.0
    for i in range(n):
        if can[i] is None:
            continue
        p, t = frames[i]
        r, na, nb = can[i]
        r *= fade(i) if limit else 1.0
        if r < 0.8 * THIN * reach:                               # a thin stretch's faded end: a section under a
            continue                                              # millimetre makes the loft invalid
        rails, dirs = [], []
        for skin, n_own, n_other in ((A, na, nb), (B, nb, na)):
            d = _unit(np.cross(n_own, t))                         # along this skin, out of the other body: by the
            other = B if skin is A else A                         # other skin's normal, or (a groove: the normals are
            if abs(d @ n_other) > 0.25:                           # opposite, that says nothing) by trying a step
                if d @ n_other < 0:
                    d = -d
            elif any(so.is_inside(tuple(p + 0.02 * r * d)) for so in other.solids):
                d = -d
            dirs.append(d)
            q = p + r * d
            for _ in range(14):                                  # onto the skin, back into the section's plane, until
                q, nq = skin.near(q)                             # the skin's point IS in the plane (a rail off its skin
                off = (q - p) @ t                                # by a millimetre shows as a lip along the blend)
                if abs(off) < 1e-3:
                    break
                q = q - off * t
            q, nq = skin.near(q)
            worst = max(worst, abs(float((q - p) @ t)))
            q = q - ((q - p) @ t) * t
            back = _unit(np.cross(nq, t))                        # along the skin, in the plane, toward the seam
            if back @ (p - q) < 0:
                back = -back
            nq_in = _unit(nq - (nq @ t) * t)
            rails.append((q - (EPS if under is None else under) * nq_in, back))
        (pa, ta), (pb, tb) = rails
        m = dirs[0] + dirs[1]                                    # both rails lead out of the corner: behind the seam,
        inside = p - 0.5 * r * _unit(m - (m @ t) * t)            # the other way, is inside both (in the section's plane)
        try:
            curve = bd.Bezier(tuple(pa), tuple(pa + FULL * r * ta), tuple(pb + FULL * r * tb), tuple(pb))
            out[i] = bd.Wire([curve, bd.Line(tuple(pb), tuple(inside)), bd.Line(tuple(inside), tuple(pa))])
        except Exception as ex:
            log.append(f"section {i} not built: {str(ex)[:40]}")
    log.append(f"rails within {worst:.4f} mm of their section planes before being put in them")
    # every section must wind the same way round the seam: one that does not (the tiny ones at a stretch's very end
    # did, on a thin wing through a nacelle) twists the loft, which then comes out invalid along its whole length
    def wind(i):
        pts = np.array([tuple(out[i].position_at(s_)) for s_ in np.linspace(0, 1, 24, endpoint=False)]) - frames[i][0]
        return float(sum(np.cross(pts[k], pts[(k + 1) % len(pts)]) @ frames[i][1] for k in range(len(pts))))
    signs = {i: wind(i) for i in range(n) if out[i] is not None}
    if signs:
        major = 1.0 if sum(1 for v in signs.values() if v > 0) >= len(signs) / 2 else -1.0
        odd = [i for i, v in signs.items() if v * major <= 0]
        for i in odd:
            out[i] = None
        if odd:
            log.append(f"{len(odd)} sections wound the other way round and were dropped")
    if shallow:
        log.append(f"{shallow} of {n} sections skipped: the skins meet at under {SHALLOW:g} deg there")
    return out, frames, edge.is_closed


def _halves(piece, p, t):
    """the piece cut in two by the plane through p across t (a section's own plane)"""
    box = bd.Plane(origin=tuple(p), z_dir=tuple(t)) * bd.Box(1e5, 1e5, 1e5, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return piece - box, piece & box


def _unite(out, piece, idx, frames, log, depth=0):
    """out + piece; if the kernel will not unite it whole, the piece cut at its middle section and each half tried
    (the halves are parts of ONE lofted surface, so the blend stays smooth across the cut). (out, pieces united)"""
    try:
        got = out + piece
    except Exception:
        got = None
    # (not "the volume grew": on a 390 m3 lofted fuselage the kernel's volume moves by 0.5 % when a face is merely
    #  split, more than a blend adds. A union gone wrong loses most of the body, or comes back in pieces)
    if (got is not None and got.is_valid and len(got.solids()) == 1
            and abs(got.volume - out.volume) < 0.02 * abs(out.volume) + 2.0 * abs(piece.volume)):
        return got, 1
    if len(idx) < 5 or depth > 4:
        why = ("no result" if got is None else "invalid" if not got.is_valid else f"{len(got.solids())} solids"
               if len(got.solids()) != 1 else "the volume jumped")
        log.append(f"a stretch of {len(idx)} sections would not unite ({why}): left out")
        return out, 0
    mid = len(idx) // 2
    try:
        lo, hi = _halves(piece, *frames[idx[mid]])
        lo, hi = lo.solids()[0], hi.solids()[0]
    except Exception:
        log.append(f"a stretch of {len(idx)} sections would not unite and could not be cut: left out")
        return out, 0
    out, n1 = _unite(out, lo, idx[:mid + 1], frames, log, depth + 1)
    out, n2 = _unite(out, hi, idx[mid:], frames, log, depth + 1)
    return out, n1 + n2


def blend(a, b, reach, step=None, log=None):
    """(a + b + the blend, log). ``reach``: how far along each skin the blend runs from the seam (mm); ``step``: the
    spacing of its sections along the seam (reach / 2.5)"""
    log = [] if log is None else log
    u, edges = seam(a, b)
    if not edges:
        log.append("no seam: the bodies do not cross")
        return u, log
    out, built, gaps = u, 0, 0
    for e in edges:
        secs, frames, closed = _sections(a, b, e, reach, step or reach / 2.5, log)
        n = len(secs)
        gaps += sum(s is None for s in secs)
        # stretches of consecutive sections, each ONE loft (smooth along the seam); a closed seam wraps round
        order = list(range(n))
        if closed and None in secs:                              # start a closed seam just after a gap
            k = secs.index(None)
            order = order[k:] + order[:k]
        stretches, cur = [], []
        for i in order + ([order[0]] if closed and None not in secs else []):
            if secs[i] is None:
                if len(cur) > 1:
                    stretches.append(cur)
                cur = []
            else:
                cur.append(i)
        if len(cur) > 1:
            stretches.append(cur)
        for st in stretches:
            try:
                piece = bd.Solid.make_loft([secs[i] for i in st])
                if piece.volume < 0:
                    piece = bd.Solid(piece.wrapped.Reversed())
            except Exception as ex:
                log.append(f"a stretch of {len(st)} sections did not loft: {str(ex)[:50]}")
                continue
            out, k = _unite(out, piece, st, frames, log)
            built += k
    log.append(f"{len(edges)} seam edge(s), {built} pieces united, {gaps} sections skipped for want of room")
    return out, log


def fairing(a, b, reach, step=None, under=0.5, log=None):
    """([blend bodies], log): the blend between a and b as bodies of its own, NOT united with them. For a model whose
    parts overlap anyway (a wing set into a fuselage): each body starts ``under`` mm below both skins and comes out
    tangent to them, so beside a and b it shows as one flowing surface. No union is asked of the kernel, which is
    the step that fails on lofted bodies. One body a stretch of the seam (a stretch stops where the skins are nearly
    tangent, or the seam turns tighter than the blend is wide: round a wing's leading and trailing edge)"""
    log = [] if log is None else log
    _, edges = seam(a, b)
    out = []
    for e in edges:
        secs, frames, closed = _sections(a, b, e, reach, step or reach / 2.5, log, under=under)
        n = len(secs)
        order = list(range(n))
        if closed and None in secs:
            k = secs.index(None)
            order = order[k:] + order[:k]
        stretches, cur = [], []
        for i in order + ([order[0]] if closed and None not in secs else []):
            if secs[i] is None:
                if len(cur) > 2:
                    stretches.append(cur)
                cur = []
            else:
                cur.append(i)
        if len(cur) > 2:
            stretches.append(cur)
        for st in stretches:
            def loft(idx):
                piece = bd.Solid.make_loft([secs[i] for i in idx])
                return bd.Solid(piece.wrapped.Reversed()) if piece.volume < 0 else piece
            try:
                piece = loft(st)
                if piece.is_valid:
                    out.append(piece)
                    continue
            except Exception:
                pass
            # the whole stretch did not loft cleanly: in lengths of 8 that share their end sections (a faint line may
            # show where two meet: they are not tangent to each other there)
            made = 0
            for k in range(0, len(st) - 1, 7):
                try:
                    piece = loft(st[k:k + 8])
                    if piece.is_valid:
                        out.append(piece)
                        made += 1
                except Exception:
                    pass
            log.append(f"a stretch of {len(st)} sections lofted in {made} lengths, not as one")
    log.append(f"{len(edges)} seam edge(s), {len(out)} blend bodies")
    return out, log


def _rounds(surf, face):
    """for u, then v: (does the surface close on itself that way, the length of one turn in that parameter). A lofted
    skin through closed sections is CLOSED without being flagged periodic: its turn is the face's own range"""
    from OCP.BRepTools import BRepTools
    u0, u1, v0, v1 = BRepTools.UVBounds_s(face.wrapped)
    return ((surf.IsUPeriodic() or surf.IsUClosed(), surf.UPeriod() if surf.IsUPeriodic() else u1 - u0),
            (surf.IsVPeriodic() or surf.IsVClosed(), surf.VPeriod() if surf.IsVPeriodic() else v1 - v0))


def _goes_round(face, pts):
    """does the loop through the points go once round a surface that closes on itself (round a wing, a cylinder)?"""
    from OCP.BRep import BRep_Tool
    from OCP.GeomAPI import GeomAPI_ProjectPointOnSurf
    from OCP.gp import gp_Pnt
    surf = BRep_Tool.Surface_s(face.wrapped)
    uv = np.array([GeomAPI_ProjectPointOnSurf(gp_Pnt(*[float(v) for v in p]), surf).LowerDistanceParameters() for p in pts])
    uv = np.vstack([uv, uv[:1]])
    for k, (closes, period) in enumerate(_rounds(surf, face)):
        if closes:
            d = np.diff(uv[:, k])
            if abs((d - period * np.round(d / period)).sum()) > 0.5 * period:
                return True
    return False


def _wire_on_face(face, pts):
    """a closed wire lying ON the face through the points (a loop): drawn in the surface's own parameters, so it is
    on the surface exactly and the face can be split along it. (The kernel's projection of a 3D edge onto a lofted
    skin came back as no single wire.) A loop that goes once round a closed surface (round a wing) is closed on the
    surface though not in its parameters: it ends one period on"""
    from OCP.BRep import BRep_Tool
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
    from OCP.BRepLib import BRepLib
    from OCP.Geom2d import Geom2d_Line
    from OCP.GeomAPI import GeomAPI_ProjectPointOnSurf
    from OCP.gp import gp_Dir2d, gp_Pnt, gp_Pnt2d
    surf = BRep_Tool.Surface_s(face.wrapped)
    uv = []
    for p in pts:
        pr = GeomAPI_ProjectPointOnSurf(gp_Pnt(*p), surf)
        uv.append(pr.LowerDistanceParameters())
    uv = np.array(uv + uv[:1], float)
    for k, (periodic, period) in enumerate(_rounds(surf, face)):
        if periodic:                                           # no jumps along the loop: each step the short way
            d = np.diff(uv[:, k])
            uv[1:, k] = uv[0, k] + np.cumsum(d - period * np.round(d / period))
    # a loop that goes once ROUND a closed surface (round a wing) spans a whole period in that parameter. Drawn so,
    # its two ends are one point in space and two in the parameters, and the face is not cut through (a 0.3 m2 sliver
    # came off a wing instead of its root). It has to start and end ON the surface's own seam: turned to start where
    # it crosses the seam, and brought into the face's own range
    from OCP.BRepTools import BRepTools
    b0 = BRepTools.UVBounds_s(face.wrapped)
    for k, (periodic, period) in enumerate(_rounds(surf, face)):
        if not periodic or abs(abs(uv[-1, k] - uv[0, k]) - period) > 1e-6 * period:
            continue
        lo = b0[2 * k]
        cell = np.floor((uv[:, k] - lo) / period)
        i = next(j_ for j_ in range(len(uv) - 1) if cell[j_] != cell[j_ + 1])
        edge_val = lo + period * max(cell[i], cell[i + 1])
        f_ = (edge_val - uv[i, k]) / (uv[i + 1, k] - uv[i, k])
        cross = uv[i] + f_ * (uv[i + 1] - uv[i])
        turn = uv[-1] - uv[0]                                    # one period on, in this parameter
        uv = np.vstack([cross, uv[i + 1:-1], uv[:i + 1] + turn, cross + turn])
        uv[:, k] -= period * math.floor((0.5 * (uv[0, k] + uv[-1, k]) - lo) / period)
        break
    mw = BRepBuilderAPI_MakeWire()                             # (straight in the parameters from point to point: this
    for (u0, v0), (u1, v1) in zip(uv[:-1], uv[1:]):            #  kernel binding has no 2D point arrays to fit a spline to)
        du, dv = float(u1 - u0), float(v1 - v0)
        ln = math.hypot(du, dv)
        if ln < 1e-12:
            continue
        edge = BRepBuilderAPI_MakeEdge(Geom2d_Line(gp_Pnt2d(float(u0), float(v0)), gp_Dir2d(du, dv)), surf, 0.0, ln).Edge()
        BRepLib.BuildCurves3d_s(edge)
        mw.Add(edge)
    if not mw.IsDone():
        raise ValueError("the loop's pieces did not join into one wire")
    return mw.Wire()


def united(a, b, reach, step=None, log=None, tol=0.5):
    """(one solid or None, log): a, b and the blend as ONE solid, made without a boolean. For a seam that is one closed
    loop blended all the way round (a wing run into a fuselage, a boss on a shell).

    The kernel's union of a blend body with lofted bodies fails or comes back invalid (the blend meets each skin along
    a tangency, the worst case for a boolean), so none is asked. The skins are CUT along the blend's two edges (each
    edge projected onto its skin, the face split along it), the strips between those cuts and the seam are thrown
    away with whatever of each body lay inside the other, and what is left is sewn to the blend's surface: the way a
    fillet is built, not the way two solids are added. Returns None (and says why) if a step does not come out;
    fairing() still gives the blend as a part of its own."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid, BRepBuilderAPI_MakeWire, BRepBuilderAPI_Sewing
    from OCP.BRepFeat import BRepFeat_SplitShape
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    from OCP.ShapeFix import ShapeFix_Solid
    log = [] if log is None else log
    a, b = a.solids()[0], b.solids()[0]
    _, edges = seam(a, b)
    if len(edges) > 1:
        # one closed loop that the kernel split where it crosses a lofted skin's own seam line (a periodic face's
        # parameter seam): chained into one wire, which walks the same way an edge does
        try:
            w = bd.Wire(edges, sequenced=True)
            if w.is_closed:
                edges = [w]
                log.append(f"the seam's {len(w.edges())} edges chained into one loop")
        except Exception:
            pass
    closed = [e for e in edges if e.is_closed]
    if len(edges) != 1 or not closed:
        log.append(f"united() wants a seam that is one closed loop; this one is {len(edges)} edge(s)")
        return None, log
    e = edges[0]
    secs, frames, _ = _sections(a, b, e, reach, step or reach / 5.0, log, under=0.0, limit=False, adapt=True)
    gone = sum(s is None for s in secs)
    if gone > 0.05 * len(secs):
        log.append(f"the blend does not run all the way round ({gone} of {len(secs)} sections missing)")
        return None, log
    used = [i for i, s_ in enumerate(secs) if s_ is not None]  # (a stray section or two missing: the loft runs past them)
    secs = [secs[i] for i in used]
    # the blend's surface: a loft through the sections' curves alone (their first edge), closed on the first
    loft = BRepOffsetAPI_ThruSections(False, False)
    # (centripetal: with the default the surface's edge made a 9 mm loop between two sections of a corner's fan, where
    #  the spacing goes from 7 mm to 85, and 98 mm of the join would not sew)
    from OCP.Approx import Approx_Centripetal
    loft.SetParType(Approx_Centripetal)
    curves = [s.edges()[0] for s in secs]
    # where the blend's edge goes ROUND b (b runs through a's skin: a wing, a boss), that edge is put in a PLANE and b
    # is cut there by the plane: the one cut that does not fail. (Drawn on b's closed skin the cut did not split it; a
    # kerf through it severed it only part of the way round.) Each section's curve is redrawn to end where b's skin,
    # the section's own plane and that plane meet
    plane_b = None
    ends = np.array([tuple(c.position_at(1)) for c in curves])
    face_b = min(b.faces(), key=lambda f_: f_.distance_to(bd.Vertex(*ends[len(ends) // 3])))
    if _goes_round(face_b, ends):
        cen = ends.mean(axis=0)
        m = np.linalg.svd(ends - cen)[2][2]
        if m @ (cen - np.mean([frames[i][0] for i in used], axis=0)) < 0:      # pointing away from a, along b
            m = -m
        sk_b, redrawn, off_skin, found = _Skin(b), [], [], []
        for c, i in zip(curves, used):
            p0, t = frames[i]
            dl = _unit(np.cross(m, t))                           # the line where the two planes meet
            x0 = np.linalg.lstsq(np.array([m, t, dl]), np.array([m @ cen, t @ p0, 0.0]), rcond=None)[0]
            # where that line goes through b's skin, nearest the section's old end: the signed height of a point of
            # the line over the skin, looked at every 4 % of the reach either side, then halved down. (Going to and fro between
            # skin and line did not settle at 4 sections of 79, by up to 16 mm: enough to leave the whole edge unsewn)
            def height(s_):
                x = x0 + s_ * dl
                qn, nn = sk_b.near(x)
                return float((x - qn) @ nn)
            s0 = float((np.array(tuple(c.position_at(1))) - x0) @ dl)
            # walked outward from the old end, both ways at once, up to 1.6 x the reach: the first sign change is the
            # crossing nearest it (the full grid of 81 probes, each a distance to every face of b, was most of the
            # minutes a blend took)
            d_ = 0.04 * reach
            vals = {s0: height(s0)}
            pairs = []
            for k_ in range(1, 41):
                for g_, prev in ((s0 + k_ * d_, s0 + (k_ - 1) * d_), (s0 - k_ * d_, s0 - (k_ - 1) * d_)):
                    vals[g_] = height(g_)
                    if vals[g_] * vals[prev] <= 0:
                        pairs.append((min(g_, prev), max(g_, prev)))
                if pairs:
                    break
            if not pairs:
                found.append(None)
                continue
            lo_, hi_ = min(pairs, key=lambda pr: abs(0.5 * (pr[0] + pr[1]) - s0))
            flo = vals[lo_]
            for _ in range(30):
                mid_ = 0.5 * (lo_ + hi_)
                fm = height(mid_)
                if fm * flo <= 0:
                    hi_ = mid_
                else:
                    lo_, flo = mid_, fm
            found.append(x0 + 0.5 * (lo_ + hi_) * dl)
        # the ends must run ONE way round b's outline in the plane. A section whose line misses b (the fan turning
        # round a wing's sharp trailing edge: its line only grazes the edge), or whose end fell out of order (on the
        # thin wedge there the search took the far skin: the edge zigzagged 60 mm off the wing), is put on the outline
        # itself, evenly between its neighbours that are in order
        nf = len(found)
        if sum(q is not None for q in found) < 0.6 * nf:
            log.append(f"the plane misses b's skin at {sum(q is None for q in found)} of {nf} sections")
            return None, log
        try:
            cutb = b & bd.Plane(origin=tuple(cen), z_dir=tuple(m))
            outline = max(bd.Wire.combine(cutb.edges()), key=lambda w_: w_.length)
            O = np.array([tuple(outline.position_at(u_)) for u_ in np.linspace(0, 1, 6000, endpoint=False)])
        except Exception as ex:
            log.append(f"b's outline in the plane: {str(ex)[:60]}")
            return None, log
        NO = len(O)
        idx = [None if q is None else int(np.linalg.norm(O - q, axis=1).argmin()) for q in found]
        wrap = lambda d_: (d_ + NO // 2) % NO - NO // 2
        ok_ = [k_ for k_ in range(nf) if idx[k_] is not None]
        way = 1 if np.median([wrap(idx[v_] - idx[u_]) for u_, v_ in zip(ok_, ok_[1:] + ok_[:1])]) >= 0 else -1
        # in order: the longest run of ends that only ever goes forward round the outline (starting inside the
        # longest clean stretch; dropping each end that steps back dropped the wrong one of a pair, and the fill
        # then went the whole way round the outline)
        steps = [way * wrap(idx[v_] - idx[u_]) > 0 for u_, v_ in zip(ok_, ok_[1:] + ok_[:1])]
        best_, run_, start_ = 0, 0, 0
        for k_ in range(2 * len(ok_)):
            run_ = run_ + 1 if steps[k_ % len(ok_)] else 0
            if run_ > best_:
                best_, start_ = run_, (k_ - run_ + 1) % len(ok_)
        seq = ok_[start_:] + ok_[:start_]
        val = [0.0]
        for u_, v_ in zip(seq, seq[1:]):
            val.append(val[-1] + way * wrap(idx[v_] - idx[u_]))
        ln_, prev_ = [1] * len(seq), [-1] * len(seq)
        for v_ in range(len(seq)):
            for u_ in range(v_):
                if val[u_] < val[v_] < val[0] + NO and ln_[u_] + 1 > ln_[v_]:
                    ln_[v_], prev_[v_] = ln_[u_] + 1, u_
        k_ = int(np.argmax(ln_))
        ok_ = []
        while k_ >= 0:
            ok_.append(seq[k_])
            k_ = prev_[k_]
        if len(ok_) < 0.6 * nf:
            log.append(f"the sections' ends on b are in order at only {len(ok_)} of {nf}")
            return None, log
        good = set(ok_)
        if os.environ.get("FREEBLEND_DUMP"):
            np.savez(os.path.join(os.environ["FREEBLEND_DUMP"], "dump_ends.npz"), O=O, idx=np.array([-1 if v_ is None else v_ for v_ in idx]),
                     found=np.array([np.full(3, np.nan) if q is None else q for q in found]), ok=np.array(sorted(good)), way=way,
                     seam=np.array([frames[i_][0] for i_ in used]))
        for k_ in range(nf):
            if k_ not in good:
                lo_ = next((k_ - d_) % nf for d_ in range(1, nf) if (k_ - d_) % nf in good)
                hi_ = next((k_ + d_) % nf for d_ in range(1, nf) if (k_ + d_) % nf in good)
                f_ = ((k_ - lo_) % nf) / max(1, (hi_ - lo_) % nf)
                found[k_] = O[int(round(idx[lo_] + way * f_ * ((way * (idx[hi_] - idx[lo_])) % NO))) % NO]
        for k_, ((c, i), q) in enumerate(zip(zip(curves, used), found)):
            p0, t = frames[i]
            qs, nq = sk_b.near(q)
            off_skin.append(float(np.linalg.norm(q - qs)))
            back = np.cross(nq, t)
            # (a fan's section stands nearly square to the skin there, and "along the skin in the section's plane"
            #  is no direction at all: the blend met the wing at up to 34 deg. Those leave straight toward the seam)
            if k_ not in good or np.linalg.norm(back) < 0.5:
                back = (p0 - q) - ((p0 - q) @ nq) * nq
            back = _unit(back)
            if back @ (p0 - q) < 0:
                back = -back
            pa_ = np.array(tuple(c.position_at(0)))
            ta = _unit(np.array(tuple(c.tangent_at(0))))
            redrawn.append(bd.Bezier(tuple(pa_), tuple(pa_ + FULL * np.linalg.norm(pa_ - p0) * ta),
                                     tuple(q + FULL * np.linalg.norm(q - p0) * back), tuple(q)))
        curves, plane_b = redrawn, (cen, m)
        log.append(f"the blend's edge on b put in a plane (its points off b's skin by up to {max(off_skin):.3f} mm, "
                   f"{sum(1 for v in off_skin if v > 0.05)} of {len(off_skin)} over 0.05); b is cut by that plane")
        if len(good) < nf:
            log.append(f"{nf - len(good)} sections' ends on b put on its outline between their neighbours' (missed b, or out of order)")
    # the blend's edge on a must not double back: where the sections go over to a corner's fan one stood 9 mm out of
    # line, a hook in the edge that the cut did not follow (the last 98 mm that would not sew). Those sections go
    hooked = 0
    for _ in range(4):
        ep = np.array([tuple(c.position_at(0)) for c in curves])
        d_ = np.roll(ep, -1, axis=0) - ep
        bad = [k_ for k_ in range(len(ep)) if float(d_[k_ - 1] @ d_[k_]) < 0]
        if not bad or hooked + len(bad) > 0.05 * len(frames):
            break
        hooked += len(bad)
        curves = [c for k_, c in enumerate(curves) if k_ not in bad]
        used = [u_ for k_, u_ in enumerate(used) if k_ not in bad]
    if hooked:
        log.append(f"{hooked} sections dropped where the blend's edge on a doubled back")
    for nm, e_ in (("a", 0), ("b", 1)):                          # (a long stretch between sections is where an edge strays)
        ep = np.array([tuple(c.position_at(e_)) for c in curves])
        gap = np.linalg.norm(np.roll(ep, -1, axis=0) - ep, axis=1)
        k_ = int(gap.argmax())
        log.append(f"{len(curves)} sections of {len(frames)}; on {nm} the blend's edge points are up to {gap.max():.0f} mm apart, at "
                   f"({ep[k_][0]:.0f}, {ep[k_][1]:.0f}, {ep[k_][2]:.0f})")
    for c in curves + curves[:1]:
        loft.AddWire(BRepBuilderAPI_MakeWire(c.wrapped).Wire())
    loft.Build()
    skin = bd.Shape.cast(loft.Shape())
    # each skin is severed along the blend's edge by a KERF: a ring 2 * KERF mm thick standing square through the
    # skin all the way round (a loft of small rectangles, one a section), taken out of the body with a boolean. That
    # boolean is the easy kind (the ring crosses the skin at right angles everywhere), where the union of the blend
    # itself is the worst kind, and it works the same on a skin the cut goes round (a wing) as on one it is a patch of
    # (a fuselage): splitting the face along a curve drawn on it did not, for the wing
    keep = []
    for body, other, end in ((a, b, 0.0), (b, a, 1.0)):
        if body is b and plane_b is not None:
            cen, m = plane_b
            big = 20.0 * max(body.bounding_box().size)
            cut = body & (bd.Plane(origin=tuple(cen), z_dir=tuple(m)) * bd.Box(big, big, big, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
            if cut is None or not cut.faces():
                log.append("b could not be cut by the plane")
                return None, log
            on_plane = lambda f_: all(abs((np.array(tuple(v_)) - cen) @ m) < 0.01 for v_ in f_.vertices()) and str(f_.geom_type).endswith("PLANE") \
                and abs(abs(np.array(tuple(f_.normal_at(f_.center()))) @ m) - 1.0) < 1e-6
            kept = [f_ for f_ in cut.faces() if not on_plane(f_)]
            log.append(f"b cut by the plane: {len(cut.faces())} faces, {len(kept)} kept ({sum(f_.area for f_ in kept) / 1e6:.2f} m2 of {body.area / 1e6:.2f})")
            keep += kept
            continue
        sk = _Skin(body)
        rects, rail = [], []
        h = max(3.0, 0.02 * reach)                               # the kerf stands this far each side of the skin: enough
        for c, i in zip(curves, used):                           # to go through it, little enough to turn a wing's nose
            q = np.array(tuple(c.position_at(end)))
            t = frames[i][1]
            _, n = sk.near(q)
            n = _unit(n - (n @ t) * t)
            w = _unit(np.cross(n, t))
            cs = [q + sx * KERF * w + sy * h * n for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            rects.append(bd.Wire([bd.Line(tuple(cs[k]), tuple(cs[(k + 1) % 4])) for k in range(4)]))
            rail.append(q)
        rail = np.array(rail + rail[:1])
        # a cut that is a PATCH on its skin (a wing's root on a fuselage's side) is drawn on the face and the face
        # split along it: the kerf's boolean leaves a lofted fuselage uncut. A cut that goes ROUND its body (round the
        # wing) is made with the kerf: drawn on the face it does not split it
        face = min(body.faces(), key=lambda f_: f_.distance_to(bd.Vertex(*rail[len(rail) // 3])))
        if not _goes_round(face, rail[:-1]):
            try:
                # along the blend surface's OWN edge on this side (its closed edge nearest the rail), sampled in order:
                # a spline of mine through the same points left it by 124 mm where sections were missing (a wing's
                # trailing edge) and 19 mm ahead of the nose. (An earlier try at this sorted points of several edges
                # along the rail and zigzagged: 40 m open.)
                own = [e_ for e_ in skin.edges() if e_.is_closed]
                dense = min(own, key=lambda e_: max(e_.distance_to(bd.Vertex(*x)) for x in rail[:: max(1, len(rail) // 6)])) if own \
                    else bd.Spline(*[tuple(x) for x in rail[:-1]], periodic=True)
                wire = _wire_on_face(face, [tuple(dense.position_at(t_)) for t_ in np.linspace(0, 1, 5 * len(rail), endpoint=False)])
                sp = BRepFeat_SplitShape(face.wrapped)
                sp.Add(wire, face.wrapped)
                sp.Build()
                pieces = list(bd.Shape.cast(sp.Shape()).faces())
            except Exception as ex:
                pieces = []
                log.append(f"the cut on a skin: {str(ex)[:60]}")
            if len(pieces) < 2:
                log.append("a skin was not split along the blend's edge")
                return None, log
            far = [f_ for f_ in pieces if f_.distance_to(e) > 0.2 * reach]
            kept = far if far and len(far) < len(pieces) else [max(pieces, key=lambda f_: f_.area)]
            kept += [f_ for f_ in body.faces() if not f_.is_same(face) and not other.is_inside(tuple(f_.center()))]
            log.append(f"a skin of {face.area / 1e6:.2f} m2 split on the face into {[round(f_.area / 1e6, 2) for f_ in pieces]} m2, {len(kept)} faces kept")
            keep += kept
            continue
        try:
            ring = bd.Solid.make_loft(rects + rects[:1])
            ring = bd.Solid(ring.wrapped.Reversed()) if ring.volume < 0 else ring
            cut = body - ring
        except Exception as ex:
            cut = None
            log.append(f"the kerf: {str(ex)[:60]}")
        # (the cut body may fail the kernel's validity check and still have sound faces: only its faces are used, and
        #  the solid sewn from them is checked at the end)
        if cut is None or not cut.faces():
            why = "no result" if cut is None else "no faces"
            log.append(f"a skin could not be severed along the blend's edge ({'a' if body is a else 'b'}: {why}; the kerf ring "
                       f"valid {ring.is_valid}, {ring.volume / 1000:.1f} cm3)")
            return None, log

        def to_rail(x):                                          # a point's distance to the rail (a closed polyline)
            u_, w_ = rail[:-1], rail[1:]
            f_ = np.clip(((x - u_) * (w_ - u_)).sum(axis=1) / ((w_ - u_) ** 2).sum(axis=1), 0, 1)
            return float(np.linalg.norm(x - (u_ + f_[:, None] * (w_ - u_)), axis=1).min())
        kept = []
        for f in cut.faces():
            try:
                v, tr = f.tessellate(max(1.0, reach / 8.0), 0.3)
            except AttributeError:                               # a face the mesher gives no triangles (a sliver)
                log.append(f"a face of {f.area:.2f} mm2 would not mesh: dropped")
                continue
            v = np.array([tuple(x) for x in v])
            cen = v[np.array(tr)].mean(axis=1) if len(tr) else v
            d_rail = max(to_rail(x) for x in cen)
            d_seam = min(e.distance_to(bd.Vertex(*x)) for x in cen[:: max(1, len(cen) // 40)])
            inside = other.is_inside(tuple(cen[len(cen) // 2]))
            if os.environ.get("FREEBLEND_DEBUG"):
                log.append(f"  face {str(f.geom_type).split('.')[-1]} {f.area:.0f} mm2: at most {d_rail:.1f} from the rail, {d_seam:.1f} from the seam, inside the other {inside}")
            if d_rail < 4.0 * h + reach / 8.0:
                continue                                         # a wall of the kerf (it never leaves the rail)
            if d_seam < 0.5 * reach:
                continue                                         # the strip between the kerf and the seam
            if inside:
                continue                                         # the part of this body inside the other
            kept.append(f)
        log.append(f"a body severed: {len(cut.faces())} faces, {len(kept)} kept ({sum(f.area for f in kept) / 1e6:.2f} m2 of {body.area / 1e6:.2f})")
        if not kept:
            log.append("nothing of a body was left outside the blend")
            return None, log
        keep += kept
    tol = max(tol, 3.0 * KERF)
    sew = BRepBuilderAPI_Sewing(tol)
    for f in keep + list(skin.faces()):
        sew.Add(f.wrapped)
    sew.Perform()
    shells = bd.Shape.cast(sew.SewedShape()).shells()
    if os.environ.get("FREEBLEND_DUMP"):                       # the pieces, to look at: blend surface, kept faces, open edges
        d_ = os.environ["FREEBLEND_DUMP"]
        bd.export_step(bd.Compound(children=list(skin.faces())), os.path.join(d_, "dump_blend.step"))
        bd.export_step(bd.Compound(children=list(keep)), os.path.join(d_, "dump_kept.step"))
        np.save(os.path.join(d_, "dump_free.npy"), np.array([[tuple(bd.Edge(sew.FreeEdge(i)).position_at(t_)) for t_ in np.linspace(0, 1, 12)]
                                                             for i in range(1, sew.NbFreeEdges() + 1)]))
    if sew.NbFreeEdges():                                      # where it is not closed, and by how much
        fe = sorted((bd.Edge(sew.FreeEdge(i)) for i in range(1, sew.NbFreeEdges() + 1)), key=lambda x: -x.length)
        log.append(f"free edges: {sum(x.length for x in fe):.0f} mm in all, the longest " + ", ".join(
            f"{x.length:.0f} mm at ({x.center().X:.0f}, {x.center().Y:.0f}, {x.center().Z:.0f})" for x in fe[:5]))
    if len(shells) != 1:
        sw = bd.Shape.cast(sew.SewedShape())
        log.append(f"the faces sewed into {len(shells)} shells, not one (free edges: {sew.NbFreeEdges()}, a "
                   f"{type(sw).__name__} of {len(sw.faces())} faces from {len(keep)} kept + {len(skin.faces())} of the blend; "
                   f"the kept faces' areas m2: {[round(f.area / 1e6, 1) for f in keep]})")
        return None, log
    fix = ShapeFix_Solid(BRepBuilderAPI_MakeSolid(shells[0].wrapped).Solid())
    fix.Perform()
    out = bd.Solid(fix.Solid())
    if out.volume < 0:
        out = bd.Solid(out.wrapped.Reversed())
    if not out.is_valid and not sew.NbFreeEdges():
        # closed but failing the kernel's check (Oct 12, a controller's grip: a seam-crossing edge's tolerance): what
        # it objects to, then the general shape fixer, which reworks tolerances and edge orientation
        from OCP.BRepCheck import BRepCheck_Analyzer
        from OCP.ShapeFix import ShapeFix_Shape
        bad = BRepCheck_Analyzer(out.wrapped)
        nbad = sum(not BRepCheck_Analyzer(f.wrapped).IsValid() for f in out.faces())
        sf = ShapeFix_Shape(out.wrapped)
        sf.SetPrecision(1e-4)
        sf.SetMaxTolerance(max(tol, 0.05))
        sf.Perform()
        fixed = bd.Shape.cast(sf.Shape())
        fixed = fixed.solids()[0] if fixed.solids() else None
        log.append(f"sewn closed but invalid ({nbad} faces fail the check); ShapeFix_Shape: "
                   f"{'valid' if fixed is not None and fixed.is_valid else 'still invalid'}")
        if fixed is not None and fixed.is_valid:
            out = fixed
    log.append(f"sewn from {len(keep)} kept faces and the blend: valid {out.is_valid}, free edges {sew.NbFreeEdges()}")
    if sew.NbFreeEdges():                                      # where it is not closed, and by how much
        fe = [bd.Edge(sew.FreeEdge(i)) for i in range(1, sew.NbFreeEdges() + 1)]
        tot = sum(x.length for x in fe)
        big = sorted(fe, key=lambda x: -x.length)[:6]
        log.append(f"free edges: {tot:.0f} mm in all; the longest at " + "; ".join(
            f"({x.center().X:.0f}, {x.center().Y:.0f}, {x.center().Z:.0f}) {x.length:.0f} mm" for x in big))
    return (out if out.is_valid and sew.NbFreeEdges() == 0 else None), log
