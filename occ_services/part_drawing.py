"""
Engineering drawing of one part from its exact B-rep (not the mesh): third-angle FRONT / TOP / RIGHT by hidden-line
removal, exact Ø / R callouts from the projected circles and arcs, ordinate dimensions for hole positions from a datum
corner, overall sizes, a standard scale, and a title block. Output is SVG, a vector A3 PDF, and a PNG (for review).

    from occ_services.part_drawing import part_drawing
    info = part_drawing(solid, "rail_plate", out_dir / "rail_plate")   # writes rail_plate.svg / .pdf / .png, returns a dict

The part is first put in its own frame: its largest flat face faces the viewer in FRONT (that face's outline is the
part's main profile), the longest straight edge of that face runs along X, and the datum (0, 0, 0) is the lower-left
corner of the bounding box, so every number on the sheet is measured the way a machinist would measure it.
"""

from __future__ import annotations

import math
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import build123d as bd

SHEET_W, SHEET_H = 420.0, 297.0          # A3 landscape, mm
MARGIN = 10.0
TB_W = 110.0                             # title block column
SCALES = [(5, 1), (4, 1), (2, 1), (1, 1), (1, 2), (1, 4), (1, 5), (1, 10)]
TXT = 3.5                                # dimension text height, mm on the sheet
INK, THIN, DIM, HID = "#111", 0.25, "#0b4fa8", "#777"


# what a printed hole of this size is usually for (printed holes are drawn at the nominal model size)
FASTENER_HINTS = [(1.5, 1.7, "M2 tap / self-tap"), (2.1, 2.5, "M2 clearance"), (2.5, 2.8, "M3 tap"),
                  (3.1, 3.5, "M3 clearance"), (3.9, 4.3, "M3 heat insert"), (4.4, 4.7, "M4 clearance"),
                  (5.4, 5.8, "M5 clearance"), (6.0, 6.5, "driver access / pass-through")]


BOSS_MAX_D = 25.0


def fastener_hint(d: float) -> str:
    return next((t for lo, hi, t in FASTENER_HINTS if lo <= d <= hi), "")


def _fmt(x: float) -> str:
    s = f"{x:.1f}"
    return s[:-2] if s.endswith(".0") else s


# ---------------------------------------------------------------------------------------------------------------
# part frame
# ---------------------------------------------------------------------------------------------------------------

def _part_frame(shape) -> Tuple[bd.Shape, Dict]:
    """Datum at the bounding-box min corner. A part whose largest flat face sits at an angle is turned so that face looks
    at FRONT with its longest straight edge along X; an axis-aligned part keeps the model's axes (the busiest view carries
    the hole dimensions).
    Also returns the frame: the model-space direction of each drawing axis and the model-space point of the datum, so a
    number read off the drawing can be mapped back into the program (model = datum + X*ex + Y*ey + Z*ez)."""
    ex, ey, ez = bd.Vector(1, 0, 0), bd.Vector(0, 1, 0), bd.Vector(0, 0, 1)
    faces = [f for f in shape.faces() if f.geom_type == bd.GeomType.PLANE]
    n = max(faces, key=lambda f: f.area).normal_at() if faces else None
    if n is not None and max(abs(n.X), abs(n.Y), abs(n.Z)) < 0.999:   # axis-aligned parts keep the model's own axes
        f = max(faces, key=lambda f: f.area)
        lines = [e for e in f.edges() if e.geom_type == bd.GeomType.LINE]
        if lines:
            e = max(lines, key=lambda e: e.length)
            x = ((e @ 1) - (e @ 0)).normalized()
        else:
            x = (n.cross(bd.Vector(0, 0, 1)) if abs(n.Z) < 0.9 else n.cross(bd.Vector(0, 1, 0))).normalized()
        z = x.cross(n).normalized()
        if z.Z < -1e-6 or (abs(z.Z) < 1e-6 and z.Y < 0):
            z, x = -z, -x                                   # keep "up" up when the part is already upright
        if max((x.X, x.Y, x.Z), key=abs) < 0:
            x = -x                                          # X along the model's positive axis (views the other face)
        pl = bd.Plane(origin=(0, 0, 0), x_dir=x, z_dir=z)   # local x = x, local y = z cross x (the face normal), z = z
        shape = pl.to_local_coords(shape)
        ex, ey, ez = pl.x_dir, pl.y_dir, pl.z_dir
    bb = shape.bounding_box()
    m = bb.min
    datum = ex * m.X + ey * m.Y + ez * m.Z
    r = lambda v: [round(v.X, 4) + 0.0, round(v.Y, 4) + 0.0, round(v.Z, 4) + 0.0]
    frame = {"X": r(ex), "Y": r(ey), "Z": r(ez), "datum": [round(datum.X, 3), round(datum.Y, 3), round(datum.Z, 3)]}
    return shape.moved(bd.Location((-m.X, -m.Y, -m.Z))), frame


# ---------------------------------------------------------------------------------------------------------------
# views
# ---------------------------------------------------------------------------------------------------------------

VIEWS = {  # name: (camera direction from centre, up, map screen (u, v) -> part axes)
    "front": ((0, -1, 0), (0, 0, 1)),
    "top": ((0, 0, 1), (0, 1, 0)),
    "right": ((1, 0, 0), (0, 0, 1)),
}


def _project(shape, view: str):
    bb = shape.bounding_box(optimal=False)          # only places the camera: a loose box is fine (and 20x cheaper)
    c = bb.center()
    d, up = VIEWS[view]
    R = 10 * (bb.diagonal + 10)
    cam = (c.X + d[0] * R, c.Y + d[1] * R, c.Z + d[2] * R)
    vis, hid = shape.project_to_viewport(cam, up, (c.X, c.Y, c.Z))
    # screen coords are centred on look_at (screen right: +X front / +X top / +Y right, i.e. third angle); `off` puts
    # them back in part coordinates of the view's two in-plane axes
    off = {"front": (c.X, c.Z), "top": (c.X, c.Y), "right": (c.Y, c.Z)}[view]
    return vis, hid, off


SMOOTH_DEG = 15.0          # a straight edge between faces meeting within this angle is a facet line, not an edge


def _smooth_lines(shape) -> List[Tuple[Tuple[float, ...], Tuple[float, ...], Tuple[float, ...], Tuple[float, ...]]]:
    """Straight edges between two faces that meet almost flat (a faceted surface: polyline gear teeth, tessellated
    lofts): (end a, end b, normal 1, normal 2). Drafting hides these tangent/facet lines; drawn, a gear's side view
    becomes a solid block of hatching."""
    import math
    cos_max = math.cos(math.radians(SMOOTH_DEG))
    emap: Dict[int, list] = {}
    for f in shape.faces():
        for e in f.edges():
            if e.geom_type == bd.GeomType.LINE:
                lst = emap.setdefault(hash(e), [])
                if not any(g.wrapped.IsSame(f.wrapped) for _, g in lst):
                    lst.append((e, f))
    out = []
    for lst in emap.values():
        if len(lst) != 2:
            continue
        e = lst[0][0]
        try:
            m = e @ 0.5
            ns = [f.normal_at(m) for _, f in lst]
        except Exception:
            continue
        if ns[0].dot(ns[1]) < cos_max:
            continue
        a, b = e @ 0, e @ 1
        out.append(((a.X, a.Y, a.Z), (b.X, b.Y, b.Z), (ns[0].X, ns[0].Y, ns[0].Z), (ns[1].X, ns[1].Y, ns[1].Z)))
    return out


def _viewport_proj(cam, up, look_at):
    """3D -> screen coordinates of shape.project_to_viewport(cam, up, look_at) (its gp_Ax2 camera frame), and the unit
    vector toward the camera."""
    import numpy as np
    from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt
    o = np.asarray(cam, float)
    d = np.asarray(look_at, float) - o
    d = d / np.linalg.norm(d)
    ax = gp_Ax2()
    ax.SetAxis(gp_Ax1(gp_Pnt(*o), gp_Dir(*(-d))))
    ax.SetYDirection(gp_Dir(*up))
    X = np.array([ax.XDirection().X(), ax.XDirection().Y(), ax.XDirection().Z()])
    Y = np.array([ax.YDirection().X(), ax.YDirection().Y(), ax.YDirection().Z()])
    return (lambda p: (float((np.asarray(p) - o) @ X), float((np.asarray(p) - o) @ Y))), tuple(-d)


def _drop_smooth(edges, smooth, view, off, visible: bool):
    """The projected edges without the facet lines: a smooth line is dropped when both of its faces look toward the
    viewer (it is inside the surface as seen) or, for hidden lines, always; one face turned away makes it part of the
    silhouette, which stays."""
    if not smooth:
        return edges
    if isinstance(view, str):
        d = VIEWS[view][0]
        ax = {"front": (0, 2), "top": (0, 1), "right": (1, 2)}[view]
        proj = lambda p: (p[ax[0]] - off[0], p[ax[1]] - off[1])
    else:                                                # (projection function, direction toward the camera)
        proj, d = view
    segs = []
    for a, b, n1, n2 in smooth:
        f1 = sum(n1[k] * d[k] for k in range(3))
        f2 = sum(n2[k] * d[k] for k in range(3))
        if visible and not (f1 > 1e-3 and f2 > 1e-3):
            continue
        segs.append((proj(a), proj(b)))

    def on_seg(p, s_, tol=0.02):
        (x0, y0), (x1, y1) = s_
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        if L2 < 1e-12:
            return abs(p[0] - x0) < tol and abs(p[1] - y0) < tol
        t = ((p[0] - x0) * dx + (p[1] - y0) * dy) / L2
        if t < -1e-3 or t > 1 + 1e-3:
            return False
        return abs((p[0] - x0) * dy - (p[1] - y0) * dx) / L2 ** 0.5 < tol

    out = []
    for e in edges:
        if segs and e.geom_type == bd.GeomType.LINE:
            try:
                p0, p1 = (e @ 0), (e @ 1)
                q0, q1 = (p0.X, p0.Y), (p1.X, p1.Y)
                if any(on_seg(q0, sg) and on_seg(q1, sg) for sg in segs):
                    continue                             # a piece of a facet line
            except Exception:
                pass
        out.append(e)
    return out


def _poly(e: bd.Edge, n: Optional[int] = None) -> List[Tuple[float, float]]:
    """Edge as a 2D polyline; [] for a degenerate edge (HLR can emit zero-length curves OCC cannot parametrise)."""
    try:
        if e.geom_type == bd.GeomType.LINE:
            return [((e @ 0).X, (e @ 0).Y), ((e @ 1).X, (e @ 1).Y)]
        n = n or max(8, min(64, int(e.length / 0.6)))
        return [((p.X), (p.Y)) for p in (e @ (i / n) for i in range(n + 1))]
    except Exception:
        try:
            a, b = e.start_point(), e.end_point()
            return [(a.X, a.Y), (b.X, b.Y)]
        except Exception:
            return []


def _cylinders(shape) -> List[Tuple[bd.Vector, bd.Vector, float, str]]:
    """Every cylindrical face as (axis point, axis direction, radius, "hole" | "recess" | "boss" | "outer"): a hole has material
    just outside its surface (probed in four radial directions, majority vote), a boss has air there. A hole with
    material just past one of its ends (probed at 0.7 r off the axis, so a floor or a counterbore shoulder) is a
    recess: it does not pass through, so it is not a driver or clearance path."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.GeomAbs import GeomAbs_Cylinder
    out = []
    clf = BRepClass3d_SolidClassifier(shape.wrapped)   # one classifier for all probes (is_inside builds one per call)
    for f in shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        if ad.GetType() != GeomAbs_Cylinder:
            continue
        cy = ad.Cylinder()
        o, d, r = cy.Axis().Location(), cy.Axis().Direction(), cy.Radius()
        O, D = bd.Vector(o.X(), o.Y(), o.Z()), bd.Vector(d.X(), d.Y(), d.Z())
        P = O + D * (f.center() - O).dot(D)
        u = (D.cross(bd.Vector(1, 0, 0)) if abs(D.X) < 0.9 else D.cross(bd.Vector(0, 1, 0))).normalized()
        w = D.cross(u).normalized()
        inside = sum(_inside(clf, P + v * (r + 0.3)) for v in (u, -u, w, -w))
        kind = "hole" if inside >= 2 else "boss"
        if kind == "hole":
            v0, v1 = ad.FirstVParameter(), ad.LastVParameter()
            if abs(v1 - v0) < 1e6:
                ends = [O + D * (v0 - 0.3), O + D * (v1 + 0.3)]
                if any(_inside(clf, e + q * (0.7 * r)) for e in ends for q in (u, -u, w, -w)):
                    kind = "recess"
        if kind == "boss" and 2 * r > BOSS_MAX_D:          # a Ø56 neck or hub is the part's outer form, not a boss
            kind = "outer"
        out.append((P, D, r, kind))
    return out


def _inside(clf, p, tol: float = 1e-4) -> bool:
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN, TopAbs_ON
    clf.Perform(gp_Pnt(p.X, p.Y, p.Z), tol)
    return clf.State() in (TopAbs_IN, TopAbs_ON)


def _circles(edges) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float, float]]]:
    """(full circles [(cx, cy, r)], corner arcs [(cx, cy, r, mid_angle)]) from projected circle edges."""
    groups = defaultdict(float)
    arcs = []
    for e in edges:
        if e.geom_type != bd.GeomType.CIRCLE:
            continue
        c, r = e.arc_center, e.radius
        span = e.length / r
        key = (round(c.X, 2), round(c.Y, 2), round(r, 2))
        groups[key] += span
        if span < math.pi * 0.999:
            m = e @ 0.5
            arcs.append((c.X, c.Y, r, math.atan2(m.Y - c.Y, m.X - c.X)))
    full = [(k[0], k[1], k[2]) for k, s in groups.items() if s >= 2 * math.pi * 0.97]
    fullset = {(round(a, 2), round(b, 2), round(r, 2)) for a, b, r in full}
    arcs = [a for a in arcs if (round(a[0], 2), round(a[1], 2), round(a[2], 2)) not in fullset]
    return full, arcs


# ---------------------------------------------------------------------------------------------------------------
# svg helpers
# ---------------------------------------------------------------------------------------------------------------

class _Svg:
    def __init__(self):
        self.out: List[str] = []
        self.used: List[Tuple[float, float, float, float]] = []      # occupied sheet rects, for label placement

    @staticmethod
    def text_rect(p, s, size=TXT, anchor="middle", rot=0.0):
        w, h = 0.6 * size * len(s), size
        x0 = p[0] - (w / 2 if anchor == "middle" else (w if anchor == "end" else 0))
        r = (x0, p[1] - h, x0 + w, p[1] + 0.3)
        if abs(abs(rot) - 90) < 1:                                   # vertical text grows down (rot 90) from p
            r = (p[0] - h, p[1], p[0] + 0.3, p[1] + w) if rot > 0 else (p[0] - h, p[1] - w, p[0] + 0.3, p[1])
        return r

    def free(self, r, pad=0.8) -> bool:
        return all(r[2] + pad < u[0] or u[2] + pad < r[0] or r[3] + pad < u[1] or u[3] + pad < r[1] for u in self.used)

    def line(self, a, b, color=INK, w=0.5, dash=None):
        da = f' stroke-dasharray="{dash}"' if dash else ""
        self.out.append(f'<line x1="{a[0]:.3f}" y1="{a[1]:.3f}" x2="{b[0]:.3f}" y2="{b[1]:.3f}" stroke="{color}" '
                        f'stroke-width="{w}"{da} stroke-linecap="round"/>')

    def pline(self, pts, color=INK, w=0.5, dash=None):
        if len(pts) < 2:
            return
        da = f' stroke-dasharray="{dash}"' if dash else ""
        d = " ".join(f"{x:.3f},{y:.3f}" for x, y in pts)
        self.out.append(f'<polyline points="{d}" fill="none" stroke="{color}" stroke-width="{w}"{da} '
                        f'stroke-linejoin="round" stroke-linecap="round"/>')

    def text(self, p, s, size=TXT, color=INK, anchor="middle", rot=0.0, weight="normal"):
        tr = f' transform="rotate({rot:.1f} {p[0]:.3f} {p[1]:.3f})"' if rot else ""
        self.used.append(self.text_rect(p, s, size, anchor, rot))
        s = s.replace("&", "&amp;").replace("<", "&lt;")
        self.out.append(f'<text x="{p[0]:.3f}" y="{p[1]:.3f}" font-size="{size}" fill="{color}" text-anchor="{anchor}" '
                        f'font-family="DejaVu Sans, Arial, sans-serif" font-weight="{weight}"{tr}>{s}</text>')

    def arrow(self, tip, frm, color=DIM, L=2.2, W=0.7):
        dx, dy = tip[0] - frm[0], tip[1] - frm[1]
        n = math.hypot(dx, dy) or 1.0
        ux, uy = dx / n, dy / n
        b = (tip[0] - ux * L, tip[1] - uy * L)
        pts = [tip, (b[0] - uy * W, b[1] + ux * W), (b[0] + uy * W, b[1] - ux * W)]
        self.out.append('<polygon points="' + " ".join(f"{x:.3f},{y:.3f}" for x, y in pts) + f'" fill="{color}"/>')

    def rect(self, x, y, w, h, color=INK, sw=0.5, fill="none"):
        self.out.append(f'<rect x="{x:.3f}" y="{y:.3f}" width="{w:.3f}" height="{h:.3f}" fill="{fill}" stroke="{color}" '
                        f'stroke-width="{sw}"/>')

    def dim(self, a, b, off, text, color=DIM):
        """Linear dimension between sheet points a and b, dimension line offset by `off` (sheet mm, perpendicular)."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy) or 1.0
        px, py = -dy / n * off, dx / n * off
        A, B = (a[0] + px, a[1] + py), (b[0] + px, b[1] + py)
        s = 1.0 if off >= 0 else -1.0
        ext = (-dy / n * s, dx / n * s)
        for p, q in ((a, A), (b, B)):
            self.line((p[0] + ext[0] * 1.0, p[1] + ext[1] * 1.0), (q[0] + ext[0] * 1.5, q[1] + ext[1] * 1.5), color, 0.18)
        self.line(A, B, color, 0.18)
        self.arrow(A, B, color)
        self.arrow(B, A, color)
        ang = math.degrees(math.atan2(dy, dx))
        if ang > 90 or ang <= -90:
            ang += 180
        mid = ((A[0] + B[0]) / 2 + ext[0] * 1.0, (A[1] + B[1]) / 2 + ext[1] * 1.0)
        self.text(mid, text, color=color, rot=ang)

    def leader(self, tip, elbow, text, color=DIM, anchor="start"):
        self.line(tip, elbow, color, 0.18)
        end = (elbow[0] + (6 if anchor == "start" else -6), elbow[1])
        self.line(elbow, end, color, 0.18)
        self.arrow(tip, elbow, color)
        self.text((end[0] + (0.8 if anchor == "start" else -0.8), end[1] + 1.2), text, color=color, anchor=anchor)

    def auto_leader(self, tip, elbows, text, color=DIM) -> bool:
        """Leader to the first candidate elbow whose label lands on free paper (text side follows the elbow side)."""
        for el in elbows:
            anchor = "start" if el[0] >= tip[0] else "end"
            end = (el[0] + (6.8 if anchor == "start" else -6.8), el[1] + 1.2)
            if self.free(self.text_rect(end, text, TXT, anchor)):
                self.leader(tip, el, text, color, anchor)
                return True
        return False

    def region(self, loops, fill="url(#hatch)", color=INK, w=0.5):
        """Filled region (outer loop + holes, even-odd) with an outline: a cut face in a section view."""
        d = " ".join("M " + " L ".join(f"{x:.3f},{y:.3f}" for x, y in loop) + " Z" for loop in loops if len(loop) > 2)
        self.out.append(f'<path d="{d}" fill="{fill}" fill-rule="evenodd" stroke="{color}" stroke-width="{w}" '
                        f'stroke-linejoin="round"/>')

    def svg(self) -> str:
        return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{SHEET_W}mm" height="{SHEET_H}mm" '
                f'viewBox="0 0 {SHEET_W} {SHEET_H}"><defs><pattern id="hatch" patternUnits="userSpaceOnUse" '
                f'width="1.6" height="1.6" patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="1.6" '
                f'stroke="{INK}" stroke-width="0.26"/></pattern></defs>'
                f'<rect width="{SHEET_W}" height="{SHEET_H}" fill="#fff"/>'
                + "".join(self.out) + "</svg>")


# ---------------------------------------------------------------------------------------------------------------
# the sheet
# ---------------------------------------------------------------------------------------------------------------

def _pick_scale(W, D, H, area_w, area_h, gap=28.0) -> Tuple[int, int]:
    for a, b in SCALES:
        k = a / b
        if (W + D) * k + 3 * gap <= area_w and (D + H) * k + 3 * gap <= area_h:
            return a, b
    return SCALES[-1]


def part_drawing(shape, name: str, out_stem, material: str = "PETG / PLA, 100% walls 4",
                 part_no: str = "", date: str = "", note: str = "", pdf: bool = True) -> Dict:
    """One dimensioned A3 sheet for a part (SVG + PNG, and PDF unless pdf=False: a reviewer only needs the PNG)."""
    shape, frame = _part_frame(shape)
    bb = shape.bounding_box()
    W, D, H = bb.size.X, bb.size.Y, bb.size.Z
    area_w, area_h = SHEET_W - 2 * MARGIN - TB_W, SHEET_H - 2 * MARGIN
    sa, sb = _pick_scale(W, D, H, area_w, area_h)
    k = sa / sb
    data = {}
    try:
        smooth = _smooth_lines(shape)
    except Exception:
        smooth = []
    for view in ("front", "top", "right"):
        vis, hid, off = _project(shape, view)
        vis = _drop_smooth(vis, smooth, view, off, True)
        hid = _drop_smooth(hid, smooth, view, off, False)
        full, arcs = _circles(vis)
        data[view] = (vis, hid, [(x + off[0], y + off[1], r) for x, y, r in full],
                      [(x + off[0], y + off[1], r, a) for x, y, r, a in arcs], off)
    # a section beside RIGHT when the part hides walls or bores and a third column fits at this scale
    want_sec = bool(data["front"][1] or data["right"][1]) and (W + 2 * D) * k + 4 * 22 <= area_w
    gap = max(22.0 if want_sec else 26.0, (area_w - (W + D + D * want_sec) * k) / (4.2 if want_sec else 3.2))
    gap_v = max(26.0, (area_h - (D + H) * k) / 3.2)
    x0 = MARGIN + gap                                        # FRONT lower-left on the sheet
    y_front_bottom = MARGIN + gap_v + D * k + gap_v + H * k
    origins = {
        "front": (x0, y_front_bottom),                      # sheet = (x0 + u*k, y0 - v*k)
        "top": (x0, MARGIN + gap_v + D * k),
        "right": (x0 + W * k + gap, y_front_bottom),
    }
    svg = _Svg()
    svg.rect(MARGIN / 2, MARGIN / 2, SHEET_W - MARGIN, SHEET_H - MARGIN, sw=0.7)
    info: Dict = {"name": name, "size": [round(W, 2), round(D, 2), round(H, 2)], "scale": f"{sa}:{sb}", "holes": [],
                  "radii": [], "frame": frame}

    AXN = {"front": ("X", "Z"), "top": ("X", "Y"), "right": ("Y", "Z")}
    cyls = _cylinders(shape)
    view_axis = {"front": 1, "top": 2, "right": 0}

    def kind_of(view, x, y, r):
        """hole / boss for a projected full circle, from the matching cylinder along the view direction."""
        ax = view_axis[view]
        for P, D, rr, kind in cyls:
            if abs(abs((D.X, D.Y, D.Z)[ax]) - 1) > 1e-3 or abs(rr - r) > 0.02:
                continue
            q = {"front": (P.X, P.Z), "top": (P.X, P.Y), "right": (P.Y, P.Z)}[view]
            if abs(q[0] - x) < 0.05 and abs(q[1] - y) < 0.05:
                return kind
        return "hole"
    # ordinates go on the view that shows the most holes (the part's "hole face"); FRONT wins ties
    main = max(("front", "top", "right"), key=lambda v: (len(data[v][2]), v == "front"))
    info["hole_view"] = main
    called_d, called_r = set(), set()
    for view in sorted(("front", "top", "right"), key=lambda v: v != main):      # main first: it gets the callouts
        vis, hid, full, arcs, off = data[view]
        ox, oy = origins[view]
        vw, vh = {"front": (W, H), "top": (W, D), "right": (D, H)}[view]

        def S(p, ox=ox, oy=oy):                             # part coordinates of this view -> sheet
            return (ox + p[0] * k, oy - p[1] * k)

        def G(p, off=off):                                  # projected (centred) coordinates -> sheet
            return S((p[0] + off[0], p[1] + off[1]))
        for e in hid:
            svg.pline([G(p) for p in _poly(e)], HID, 0.18, "1.6,1.0")
        for e in vis:
            svg.pline([G(p) for p in _poly(e)], INK, 0.5)
        for x, y, r in full:                                # centre marks: thin cross past the circle
            c_ = S((x, y))
            L = r * k + 1.5
            svg.line((c_[0] - L, c_[1]), (c_[0] + L, c_[1]), "#555", 0.13, "3,0.8,0.6,0.8")
            svg.line((c_[0], c_[1] - L), (c_[0], c_[1] + L), "#555", 0.13, "3,0.8,0.6,0.8")
        svg.text((ox + vw * k / 2, oy - vh * k - 7.5), view.upper(), size=3.2, color="#555")
        svg.used.append((S((0, vh))[0], S((0, vh))[1], S((vw, 0))[0], S((vw, 0))[1]))   # the view itself
        ords = view == main and bool(full)
        # overall sizes: width below, height on the left (FRONT); TOP / RIGHT carry the depth
        if view == "front":
            svg.dim(S((0, 0)), S((vw, 0)), 9.0 + 7.0 * ords, _fmt(vw))
            svg.dim(S((0, vh)), S((0, 0)), 9.0 + 7.0 * ords, _fmt(vh))
        elif view == "top":
            svg.dim(S((vw, 0)), S((vw, vh)), 9.0, _fmt(vh))
        else:
            svg.dim(S((0, 0)), S((vw, 0)), 9.0 + 7.0 * ords, _fmt(vw))

        byd = defaultdict(list)                             # (diameter, "hole" | "boss") -> centres
        for x, y, r in full:
            byd[(round(2 * r, 1), kind_of(view, x, y, r))].append((x, y))
        if ords:                                            # hole positions as ordinates from the datum
            xs = sorted({round(p[0], 1) for pts in byd.values() for p in pts})
            ys = sorted({round(p[1], 1) for pts in byd.values() for p in pts})
            base_y = S((0, 0))[1] + 7.0
            last = -1e9
            for x in [0.0] + xs:
                sx = S((x, 0))[0]
                svg.line((sx, S((x, 0))[1] + 1.0), (sx, base_y), DIM, 0.18)
                lx = max(sx, last + TXT * 1.05)
                svg.text((lx + 1.0, base_y + 0.8), _fmt(x), size=2.8, color=DIM, rot=90, anchor="start")
                last = lx
            base_x = S((0, 0))[0] - 7.0
            last = 1e9
            for y in [0.0] + ys:
                sy = S((0, y))[1]
                svg.line((S((0, y))[0] - 1.0, sy), (base_x, sy), DIM, 0.18)
                ly = min(sy, last - TXT * 1.05)
                svg.text((base_x - 0.8, ly + 1.0), _fmt(y), size=2.8, color=DIM, anchor="end")
                last = ly
            for (dia, kind), pts in byd.items():
                info["holes"].append({"d": dia, "kind": kind, "n": len(pts), "view": view, "axes": AXN[view],
                                      "at": [[round(a, 2), round(b, 2)] for a, b in pts]})
        # Ø callouts above the view, left to right so leaders don't cross; one leader per diameter not yet called out
        top = S((0, vh))[1]
        groups = [(dia, pts, max(pts, key=lambda p: (p[1], -p[0]))) for dia, pts in byd.items() if dia not in called_d]
        for key, pts, (x, y) in sorted(groups, key=lambda g: g[2][0]):
            dia, kind = key
            tip = S((x + dia / 2 * 0.7071, y + dia / 2 * 0.7071))
            txt = (f"{len(pts)}× " if len(pts) > 1 else "") + f"Ø{_fmt(dia)}" + {"boss": " boss", "recess": " recess"}.get(kind, "")
            if svg.auto_leader(tip, [(tip[0] + dx, top - 5 - 5.5 * j) for j in range(10) for dx in (4, -4, 12, -12)], txt):
                called_d.add(key)
        # corner / blend radii: one callout per distinct radius, pushed radially out until the label is on free paper
        for x, y, r, a in sorted(arcs, key=lambda t: -t[2]):
            key = round(r, 1)
            if key in called_r or r < 0.5 or len(called_r) >= 8:
                continue
            tip = S((x + r * math.cos(a), y + r * math.sin(a)))
            if svg.auto_leader(tip, [(tip[0] + d * math.cos(a + t), tip[1] - d * math.sin(a + t))
                                     for d in (7, 11, 15, 20, 26, 32) for t in (0, 0.35, -0.35, 0.7, -0.7)], "R" + _fmt(r)):
                called_r.add(key)
                info["radii"].append(key)

    # SECTION A-A: cut at mid-X, seen like RIGHT (screen right = +Y), placed beside RIGHT at the same scale, when the
    # part has hidden internals (walls, bores) and the sheet has room; the cutting line is marked on FRONT
    sx0 = origins["right"][0] + D * k + gap
    if want_sec:
        try:
            xc = W / 2
            cut = shape & (bd.Plane(origin=(xc, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * bd.Rectangle(4 * (D + H + 10), 4 * (D + H + 10)))
            faces = cut.faces() if cut is not None else []
        except Exception:
            faces = []
        if faces:
            oy = origins["right"][1]
            T = lambda q: (sx0 + q.Y * k, oy - q.Z * k)

            def loop(wire):
                n = max(24, min(400, int(wire.length / 0.4)))
                return [T(wire @ (i / n)) for i in range(n)]
            for f in faces:
                try:
                    svg.region([loop(f.outer_wire())] + [loop(w) for w in f.inner_wires()])
                except IndexError:                      # (a degenerate face of the cut: an outline with no edges)
                    pass
            svg.text((sx0 + D * k / 2, oy - H * k - 7.5), "SECTION A-A", size=3.2, color="#555")
            svg.used.append((sx0, oy - H * k, sx0 + D * k, oy))
            svg.dim((sx0, oy), (sx0 + D * k, oy), 9.0, _fmt(D))
            fx, fy = origins["front"]
            cx_ = fx + xc * k
            svg.line((cx_, fy + 4), (cx_, fy - H * k - 4), "#555", 0.25, "6,1.2,1,1.2")
            for yy in (fy + 7.5, fy - H * k - 5):
                svg.text((cx_ + 2.5, yy), "A", size=3.5, color="#555", weight="bold")
            info["section"] = {"at": "X", "value": round(xc, 2), "faces": len(faces)}

    # iso pictorial (hidden lines removed), lower right of the drawing area
    iso_box = (x0 + W * k + gap, MARGIN + 6)
    _cam = (W / 2 + 3 * (W + D + H), D / 2 - 3 * (W + D + H), H / 2 + 2.4 * (W + D + H))
    vis, _ = shape.project_to_viewport(_cam, (0, 0, 1), (W / 2, D / 2, H / 2))
    try:
        vis = _drop_smooth(vis, smooth, _viewport_proj(_cam, (0, 0, 1), (W / 2, D / 2, H / 2)), None, True)
    except Exception:
        pass
    ib = bd.Compound(vis).bounding_box() if vis else None
    if ib:
        room_w = SHEET_W - MARGIN - TB_W - iso_box[0] - 6
        room_h = origins["right"][1] - H * k - 16 - iso_box[1]
        ki = min(room_w / max(ib.size.X, 1e-3), room_h / max(ib.size.Y, 1e-3), k)
        if ki > 0:
            for e in vis:
                svg.pline([(iso_box[0] + (p[0] - ib.min.X) * ki, iso_box[1] + (ib.max.Y - p[1]) * ki) for p in _poly(e)],
                          INK, 0.3)

    # title block
    tx, ty = SHEET_W - MARGIN / 2 - TB_W, MARGIN / 2
    rows = [("PART", name), ("PART NO.", part_no or "-"), ("MATERIAL", material), ("UNITS", "mm"),
            ("SCALE", f"{sa}:{sb}  (A3)"), ("PROJECTION", "third angle"),
            ("ENVELOPE", f"{_fmt(W)} × {_fmt(D)} × {_fmt(H)}"), ("TOLERANCE", "ISO 2768-m (±0.1) unless noted"
                                     if any(k in str(material).lower() for k in ("alumin", "6061", "7075", "steel", "brass"))
                                     else "±0.2 unless noted; holes print +0.2"),
            ("DATUM", "lower-left-front corner = 0,0,0"), ("DATE", date or "-")]
    svg.rect(tx, ty, TB_W, SHEET_H - MARGIN, sw=0.7)
    svg.text((tx + 4, ty + 10), "PROMETHEUS", size=6, anchor="start", weight="bold")
    y = ty + 16
    for lab, val in rows:
        svg.line((tx, y), (tx + TB_W, y), INK, 0.3)
        svg.text((tx + 3, y + 4), lab, size=2.4, color="#666", anchor="start")
        svg.text((tx + 3, y + 10), val[:44], size=3.8, anchor="start")
        y += 13
    svg.line((tx, y), (tx + TB_W, y), INK, 0.3)
    notes = ["Ordinate dimensions (blue ticks) are hole centres from the datum.", "Ø = hole or boss diameter; R = corner/blend radius.",
             "Hidden edges dashed.", "Break sharp edges 0.3."] + (([note] if note else []) if isinstance(note, str)
                                                                    else [str(n) for n in note if n])
    try:                                                     # one-body form check (occ_services/form_check.py)
        from .form_check import form_report
        info["form"] = form_report(shape)
        notes += [f"FORM: {n}" for n in info["form"]["notes"]]
    except Exception as ex:
        info["form"] = {"error": str(ex)[:120]}
    svg.text((tx + 3, y + 7), "NOTES", size=3.2, anchor="start", weight="bold")
    import textwrap
    ny = y + 13
    for i, n in enumerate(notes):
        for k, ln in enumerate(textwrap.wrap(f"{i + 1}. {n}", 66)):
            svg.text((tx + 3 + (3 if k else 0), ny), ln, size=2.6, anchor="start",
                     color="#b3261e" if n.startswith("FORM") else INK)
            ny += 4.4
        ny += 1.1
    # hole table (the exact numbers behind the callouts)
    hy = ny + 6
    if info["holes"]:
        u_, v_ = AXN[main]
        svg.text((tx + 3, hy), f"HOLES / BOSSES ({main.upper()} view, from datum)", size=3.0, anchor="start", weight="bold")
        hy += 5
        for h in info["holes"]:
            for (a, b) in h["at"]:
                if hy > SHEET_H - MARGIN - 4:
                    break
                svg.text((tx + 3, hy), f"Ø{_fmt(h['d'])}", size=2.6, anchor="start")
                svg.text((tx + 17, hy), {"boss": "boss", "outer": "", "recess": "recess / counterbore"}.get(h.get("kind"), fastener_hint(h["d"])), size=2.3, color="#666", anchor="start")
                svg.text((tx + 52, hy), f"{u_} {_fmt(a)}", size=2.6, anchor="start")
                svg.text((tx + 78, hy), f"{v_} {_fmt(b)}", size=2.6, anchor="start")
                hy += 4.2

    out_stem = Path(out_stem)
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    text = svg.svg()
    out_stem.with_suffix(".svg").write_text(text)
    try:
        from .svg_raster import svg_to_pdf, svg_to_png            # cairosvg if installed, else headless Chromium
        svg_to_png(text, out_stem.with_suffix(".png"), width=2339)
        info["png"] = str(out_stem.with_suffix(".png"))
        if pdf:
            svg_to_pdf(text, out_stem.with_suffix(".pdf"))
            info["pdf"] = str(out_stem.with_suffix(".pdf"))
    except Exception as ex:                                    # SVG is still there
        info["png_error"] = str(ex)
    info["svg"] = str(out_stem.with_suffix(".svg"))
    return info


# ---------------------------------------------------------------------------------------------------------------
# assembly sheet: views of all parts together, numbered balloons, parts list
# ---------------------------------------------------------------------------------------------------------------

def _front_item_pixels(items: List[Dict], mv, W: float, H: float, res: float = 0.5) -> Dict[int, list]:
    """Points (x, z) of the FRONT view where each item is the visible (nearest) surface: a z-buffer of the assembly
    with item ids, so a balloon anchors on what the reader actually sees, not on a part hidden behind another."""
    import numpy as np
    try:
        try:
            from render_mesh import _Raster
        except ImportError:
            from occ_services.render_mesh import _Raster
        wpx, hpx = int(W / res) + 3, int(H / res) + 3
        ras = _Raster(wpx, hpx)
        owner, base = [], 0
        P, D, T = [], [], []
        for i, it in enumerate(items):
            for sh in it["shapes"]:
                v, t = sh.moved(mv).tessellate(0.2, 0.3)
                if not t:
                    continue
                v = np.array([(q.X, q.Y, q.Z) for q in v])
                P.append(np.stack([v[:, 0] / res + 1, v[:, 2] / res + 1], axis=1))
                D.append(v[:, 1])
                T.append(np.asarray(t, dtype=np.int64) + base)
                owner += [i] * len(t)
                base += len(v)
        if not T:
            return {}
        ras.draw_triangles(np.concatenate(P), np.concatenate(D), np.concatenate(T))
        owner = np.asarray(owner)
        ys, xs = np.nonzero(ras.face >= 0)
        who = owner[ras.face[ys, xs]]
        out: Dict[int, list] = {}
        for i in np.unique(who):
            sel = who == i
            out[int(i)] = list(zip((xs[sel] + 0.5 - 1) * res, (ys[sel] + 0.5 - 1) * res))
        return out
    except Exception:
        return {}


def assembly_drawing(items: List[Dict], name: str, out_stem, date: str = "", note: str = "") -> Dict:
    """Assembly sheet (A3, third angle, hidden lines left out as usual for assemblies): FRONT and RIGHT views and an
    iso of every part in its assembled position, a numbered balloon per item (leader to that part's own outline) and
    a parts list. ``items``: [{"item": n, "name": str, "shapes": [solids placed in model coordinates], "qty": int,
    "source": "PETG" | "bought" | ...}], in parts-list order. Model coordinates are kept (datum = assembly min corner)."""
    shapes = [s for it in items for s in it["shapes"]]
    comp = bd.Compound(shapes)
    bb0 = comp.bounding_box()
    mv = bd.Location((-bb0.min.X, -bb0.min.Y, -bb0.min.Z))
    comp = comp.moved(mv)
    W, D, H = bb0.size.X, bb0.size.Y, bb0.size.Z
    area_w, area_h = SHEET_W - 2 * MARGIN - TB_W, SHEET_H - 2 * MARGIN
    for a_, b_ in SCALES:                                      # FRONT + RIGHT side by side, balloon columns around
        k = a_ / b_
        if (W + D) * k + 4 * 26 <= area_w and H * k + 2 * 22 <= area_h:
            break
    gap = max(26.0, (area_w - (W + D) * k) / 3.4)
    x0 = MARGIN + gap
    yb = SHEET_H - MARGIN - max(18.0, (area_h - H * k) / 2)
    origins = {"front": (x0, yb), "right": (x0 + W * k + gap, yb)}
    svg = _Svg()
    svg.rect(MARGIN / 2, MARGIN / 2, SHEET_W - MARGIN, SHEET_H - MARGIN, sw=0.7)
    for view in ("front", "right"):
        vis, _, off = _project(comp, view)
        ox, oy = origins[view]
        for e in vis:
            svg.pline([(ox + (p[0] + off[0]) * k, oy - (p[1] + off[1]) * k) for p in _poly(e)], INK, 0.35)
        vw = W if view == "front" else D
        svg.text((ox + vw * k / 2, oy - H * k - 6), view.upper(), size=3.2, color="#555")
        svg.used.append((ox, oy - H * k, ox + vw * k, oy))
    svg.dim((x0, yb), (x0 + W * k, yb), 9.0, _fmt(W))
    svg.dim((x0, yb - H * k), (x0, yb), 9.0, _fmt(H))
    # balloons: anchor on each item's own FRONT outline (the visible point nearest its centre), labels in two columns
    anchors = []
    vis_px = _front_item_pixels(items, mv, W, H)          # which item is seen at each point of the FRONT view
    for i, it in enumerate(items):
        s = bd.Compound(it["shapes"]).moved(mv)
        c = s.bounding_box(optimal=False).center()
        pts = vis_px.get(i)
        if pts is None or not len(pts):                  # hidden everywhere: the nearest point of its own edges
            pts = [(q.X, q.Z) for e in s.edges() for q in (e @ 0.0, e @ 0.5, e @ 1.0)]
        if not len(pts):
            continue
        ax, az = min(pts, key=lambda q: (q[0] - c.X) ** 2 + (q[1] - c.Z) ** 2)
        anchors.append((it["item"], x0 + ax * k, yb - az * k))
    # two label columns beside FRONT; each label sits level with its anchor (pushed down only to keep 7 mm apart,
    # then the column is shifted up if it runs off the view), so leaders run nearly horizontal and do not cross
    for side, col_x in ((-1, x0 - 22.0), (1, x0 + W * k + 14.0)):
        mine = sorted([a for a in anchors if (a[1] < x0 + W * k / 2) == (side < 0)], key=lambda a: a[2])
        if not mine:
            continue
        step = 7.5
        ys, y = [], -1e9
        for _, _, py in mine:
            y = max(py, y + step)
            ys.append(y)
        over = ys[-1] - (SHEET_H - MARGIN - 6)
        if over > 0:
            ys = [v - over for v in ys]
            for i in range(len(ys) - 2, -1, -1):
                ys[i] = min(ys[i], ys[i + 1] - step)
        for (n, px, py), y in zip(mine, ys):
            end = (col_x + (3.2 if side < 0 else -3.2), y)
            svg.line((px, py), end, DIM, 0.2)
            svg.out.append(f'<circle cx="{px:.2f}" cy="{py:.2f}" r="0.6" fill="{DIM}"/>')
            svg.out.append(f'<circle cx="{col_x:.2f}" cy="{y:.2f}" r="3.2" fill="#fff" stroke="{DIM}" stroke-width="0.3"/>')
            svg.text((col_x, y + 1.2), str(n), size=3.2, color=DIM, weight="bold")
    # iso pictorial, top right of the drawing area
    vis, _ = comp.project_to_viewport((W / 2 + 3 * (W + D + H), D / 2 - 3 * (W + D + H), H / 2 + 2.4 * (W + D + H)),
                                      (0, 0, 1), (W / 2, D / 2, H / 2))
    ib = bd.Compound(vis).bounding_box() if vis else None
    if ib:
        bx0 = origins["right"][0] + D * k + 14
        room_w = SHEET_W - MARGIN - TB_W - bx0 - 6
        room_h = area_h - 10
        ki = min(room_w / max(ib.size.X, 1e-3), room_h / max(ib.size.Y, 1e-3))
        if ki > 0 and room_w > 40:
            for e in vis:
                svg.pline([(bx0 + (p[0] - ib.min.X) * ki, MARGIN + 6 + (ib.max.Y - p[1]) * ki) for p in _poly(e, 8)], INK, 0.2)
    # title block + parts list
    tx, ty = SHEET_W - MARGIN / 2 - TB_W, MARGIN / 2
    svg.rect(tx, ty, TB_W, SHEET_H - MARGIN, sw=0.7)
    svg.text((tx + 4, ty + 10), "PROMETHEUS", size=6, anchor="start", weight="bold")
    y = ty + 16
    for lab, val in [("ASSEMBLY", name), ("SCALE", f"{int(k) if k >= 1 else 1}:{int(round(1 / k)) if k < 1 else 1}  (A3)"),
                     ("ENVELOPE", f"{_fmt(W)} × {_fmt(D)} × {_fmt(H)}"), ("PROJECTION", "third angle"),
                     ("DATE", date or "-")]:
        svg.line((tx, y), (tx + TB_W, y), INK, 0.3)
        svg.text((tx + 3, y + 4), lab, size=2.4, color="#666", anchor="start")
        svg.text((tx + 3, y + 10), val[:44], size=3.8, anchor="start")
        y += 13
    svg.line((tx, y), (tx + TB_W, y), INK, 0.3)
    svg.text((tx + 3, y + 7), "PARTS LIST", size=3.2, anchor="start", weight="bold")
    y += 12
    for lab, xx in (("ITEM", 3), ("NAME", 13), ("QTY", 72), ("SOURCE", 82)):
        svg.text((tx + xx, y), lab, size=2.3, color="#666", anchor="start")
    y += 4.4
    rows = len(items)
    rh = min(4.4, (SHEET_H - MARGIN - y - (8 if note else 2)) / max(rows, 1))
    fs = min(2.6, rh * 0.62)
    for it in items:
        svg.text((tx + 3, y), str(it["item"]), size=fs, anchor="start", weight="bold")
        svg.text((tx + 13, y), it["name"][:30], size=fs, anchor="start")
        svg.text((tx + 72, y), str(it["qty"]), size=fs, anchor="start")
        svg.text((tx + 82, y), str(it.get("source", ""))[:18], size=fs * 0.9, anchor="start",
                 color="#666" if it.get("source") == "bought" else INK)
        y += rh
    if note:
        svg.text((tx + 3, SHEET_H - MARGIN - 2), note[:70], size=2.4, anchor="start", color="#555")
    out_stem = Path(out_stem)
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    text = svg.svg()
    out_stem.with_suffix(".svg").write_text(text)
    info = {"name": name, "size": [round(W, 2), round(D, 2), round(H, 2)], "items": len(items), "svg": str(out_stem.with_suffix(".svg"))}
    try:
        from .svg_raster import svg_to_pdf, svg_to_png
        svg_to_png(text, out_stem.with_suffix(".png"), width=2339)
        svg_to_pdf(text, out_stem.with_suffix(".pdf"))
        info["png"], info["pdf"] = str(out_stem.with_suffix(".png")), str(out_stem.with_suffix(".pdf"))
    except Exception as ex:
        info["png_error"] = str(ex)
    return info
