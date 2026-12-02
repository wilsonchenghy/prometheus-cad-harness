"""
2D layout sheets: design a part in a plane before building it in 3D.

A sheet is a plane (origin, normal pointing into the page, in-plane u axis to the right; up is v = u x normal) and a slab of depth along the normal. Parts that sit in the slab
are projected onto it as filled regions; parts that turn about a joint are projected at every sampled angle, so the
sheet shows exactly the area they sweep. What is left is the free space a new part's outline may use. The designer
(a person or an agent) draws the outline in 2D, `check` measures it against the keep-outs with a clearance, and
`face` turns it into a build123d face on the sheet's plane, ready to extrude through the slab.

    sh = Sheet("shoulder side", origin=(0, 0, 0), normal=(0, 1, 0), u=(1, 0, 0), depth=(5, 9))
    sh.fixed("servo 1", servo1)
    sh.moving("J1 yoke", yoke, axis=((0, 0, 0), (0, 1, 0)), rng=(-115, 115))
    rep = sh.check(outline_pts, clearance=1.5)      # {"ok": bool, "hits": [...], "min_gap": {...}}
    sh.render("sheet.png", outlines={"web": outline_pts})
    prof = sh.face(outline_pts)                     # build123d Face in 3D, extrude along sh.n

This is the drafting-board step professional parts come from (profiles sketched against the envelope, then extruded
and blended), instead of placing boxes by reasoning about 3D coordinates.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

Pt = Tuple[float, float]


def _unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def _rot(p, d, deg) -> np.ndarray:
    d = _unit(d)
    a = math.radians(deg)
    K = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
    R = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = np.asarray(p, float) - R @ np.asarray(p, float)
    return M


def _loops_to_geom(loops):
    """Even-odd set of closed loops (manifold3d CrossSection polygons) -> shapely geometry."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    pos, neg = [], []
    for lp in loops:
        if len(lp) < 3:
            continue
        pg = Polygon(lp)
        if not pg.is_valid:
            pg = pg.buffer(0)
        a = float(np.sum(lp[:, 0] * np.roll(lp[:, 1], -1) - np.roll(lp[:, 0], -1) * lp[:, 1])) / 2
        (pos if a > 0 else neg).append(pg)
    g = unary_union(pos) if pos else Polygon()
    return g.difference(unary_union(neg)) if neg else g


class Sheet:
    def __init__(self, name: str, origin, normal, u, depth: Tuple[float, float]):
        self.name = name
        self.o = np.asarray(origin, float)
        self.n = _unit(normal)
        u = np.asarray(u, float)
        self.u = _unit(u - np.dot(u, self.n) * self.n)
        self.v = np.cross(self.u, self.n)             # viewer looks along n: u right, v up
        self.depth = (float(depth[0]), float(depth[1]))
        self.items: List[Dict] = []           # {"label", "kind": fixed|moving, "geom", "base"}
        self.axes: List[Tuple[str, Pt]] = []

    # ---- projection -------------------------------------------------------------------------------------------
    def to2d(self, p) -> Pt:
        d = np.asarray(p, float) - self.o
        return float(d @ self.u), float(d @ self.v)

    def to3d(self, q: Pt, w: float = 0.0) -> np.ndarray:
        return self.o + q[0] * self.u + q[1] * self.v + w * self.n

    def _sheet_matrix(self) -> np.ndarray:
        M = np.eye(4)
        M[0, :3], M[1, :3], M[2, :3] = self.u, self.v, self.n     # left-handed when n is into the page: fine for
        M[:3, 3] = -M[:3, :3] @ self.o                             # a projection, but mirror the mesh orientation
        if np.linalg.det(M[:3, :3]) < 0:
            M[2, :3] = -self.n
            M[2, 3] = float(self.n @ self.o)
            self._flip = True
        else:
            self._flip = False
        return M

    def _project(self, shape, M3: Optional[np.ndarray] = None):
        """Region of `shape` (optionally moved by a 4x4 world transform) inside the slab, projected on the sheet."""
        from kinematics import _manifold
        from shapely.geometry import Polygon
        mf = _manifold(shape)
        if mf is None:
            return Polygon()
        M = self._sheet_matrix() if M3 is None else self._sheet_matrix() @ M3
        mf = mf.transform(M[:3, :].astype(float))
        d0, d1 = (-self.depth[1], -self.depth[0]) if self._flip else self.depth
        mf = mf.trim_by_plane((0, 0, 1), d0).trim_by_plane((0, 0, -1), -d1)
        if mf.is_empty():
            return Polygon()
        loops = [np.asarray(lp, float) for lp in mf.project().to_polygons()]
        return _loops_to_geom(loops)

    # ---- content ----------------------------------------------------------------------------------------------
    def fixed(self, label: str, shape):
        self.items.append({"label": label, "kind": "fixed", "geom": self._project(shape)})

    def moving(self, label: str, shape, axis, rng: Tuple[float, float], step: float = 3.0):
        """Area swept in the slab by `shape` turning about axis=(point, dir) over rng (deg). An axis along the
        sheet normal is swept in 2D (exact and fast); any other axis re-projects each sampled pose."""
        from shapely import affinity
        from shapely.ops import unary_union
        p, d = np.asarray(axis[0], float), _unit(axis[1])
        n_steps = max(2, int(math.ceil((rng[1] - rng[0]) / step)) + 1)
        angles = np.linspace(rng[0], rng[1], n_steps)
        if abs(abs(float(d @ self.n)) - 1) < 1e-6:
            base = self._project(shape)
            c = self.to2d(p)
            sgn = -1.0 if float(d @ self.n) > 0 else 1.0     # n into the page: +deg about n turns clockwise here
            geoms = [affinity.rotate(base, sgn * a, origin=c) for a in angles]
            self.axes.append((label, c))
        else:
            base = self._project(shape)
            geoms = [self._project(shape, _rot(p, d, a)) for a in angles]
        self.items.append({"label": label, "kind": "moving", "geom": unary_union(geoms).buffer(0), "base": base,
                           "range": tuple(rng)})

    def ref(self, label: str, shape, depth: Optional[Tuple[float, float]] = None):
        """A part outside the slab drawn as a dashed outline for orientation (not a keep-out)."""
        keep = self.depth
        if depth:
            self.depth = depth
        else:
            self.depth = (-1e4, 1e4)
        try:
            g = self._project(shape)
        finally:
            self.depth = keep
        self.items.append({"label": label, "kind": "ref", "geom": g})

    def axis(self, label: str, point):
        self.axes.append((label, self.to2d(point)))

    def keepout(self, kinds=("fixed", "moving")):
        from shapely.ops import unary_union
        return unary_union([it["geom"] for it in self.items if it["kind"] in kinds])

    def fit(self, envelope, seed: Pt, clearance: float = 1.5, r: float = 4.0, r_in: Optional[float] = None,
            may_touch: Sequence[str] = ()):
        """Largest profile inside `envelope` (points or shapely geometry) that keeps `clearance` from every keep-out
        (except may_touch), taken as the piece containing `seed`, corners rounded (R r outside, R r_in inside)."""
        from shapely.geometry import Point
        from shapely.ops import unary_union
        ko = unary_union([it["geom"] for it in self.items if it["kind"] in ("fixed", "moving")
                          and it["label"] not in may_touch])
        g = self.polygon(envelope).difference(ko.buffer(clearance, join_style=1))
        pieces = [g] if g.geom_type == "Polygon" else list(getattr(g, "geoms", []))
        pieces = [q for q in pieces if q.geom_type == "Polygon" and not q.is_empty]
        if not pieces:
            return None
        pick = [q for q in pieces if q.buffer(1e-6).contains(Point(seed))] or [max(pieces, key=lambda q: q.area)]
        g = rounded(pick[0], r, r_in).difference(ko.buffer(clearance, join_style=1))   # concave rounds stay clear
        return g if g.geom_type == "Polygon" else max(g.geoms, key=lambda q: q.area)

    # ---- the designer's outline ---------------------------------------------------------------------------------
    @staticmethod
    def polygon(outline):
        from shapely.geometry import Polygon
        if hasattr(outline, "area"):
            return outline
        pg = Polygon(outline)
        return pg if pg.is_valid else pg.buffer(0)

    def check(self, outline, clearance: float = 1.0, may_touch: Sequence[str] = ()) -> Dict:
        """Clash report for an outline against every keep-out except the ones it is meant to join (may_touch):
        overlap area and the smallest gap per item. ok when nothing is within `clearance`."""
        pg = self.polygon(outline)
        hits, gaps = [], {}
        for it in self.items:
            if it["label"] in may_touch or it["kind"] == "ref" or it["geom"].is_empty:
                continue
            gap = float(pg.distance(it["geom"]))
            gaps[it["label"]] = round(gap, 2)
            inter = pg.intersection(it["geom"]).area
            if inter > 1e-3 or gap < clearance:
                hits.append({"item": it["label"], "kind": it["kind"], "overlap_mm2": round(float(inter), 2),
                             "gap": round(gap, 2)})
        return {"ok": not hits, "hits": hits, "min_gap": gaps, "area_mm2": round(float(pg.area), 1)}

    def free(self, bounds: Tuple[float, float, float, float], clearance: float = 1.0):
        """Free region inside bounds (u0, v0, u1, v1): where an outline may go."""
        from shapely.geometry import box
        return box(*bounds).difference(self.keepout().buffer(clearance))

    def face(self, outline):
        """The outline as a build123d Face on the sheet's plane at depth[0] (extrude it by depth span along n)."""
        import build123d as bd
        pg = self.polygon(outline)
        pl = bd.Plane(origin=tuple(self.to3d((0, 0), self.depth[0])), x_dir=tuple(self.u), z_dir=tuple(-self.n))
        outer = bd.Wire.make_polygon([pl.from_local_coords((x, y)) for x, y in list(pg.exterior.coords)[:-1]], close=True)
        f = bd.Face(outer)
        for ring in pg.interiors:
            f -= bd.Face(bd.Wire.make_polygon([pl.from_local_coords((x, y)) for x, y in list(ring.coords)[:-1]], close=True))
        return f

    def solid(self, outline, depth: Optional[Tuple[float, float]] = None):
        """The outline extruded through the slab (or through `depth` along n)."""
        import build123d as bd
        d0, d1 = depth or self.depth
        f = self.face(outline)
        return bd.Pos(*(self.n * (d0 - self.depth[0]))) * bd.extrude(f, d1 - d0, dir=tuple(self.n))

    # ---- drawing ----------------------------------------------------------------------------------------------
    def svg(self, outlines: Optional[Dict[str, object]] = None, px_per_mm: float = 4.0, pad: float = 12.0,
            notes: Sequence[str] = ()) -> str:
        from shapely.ops import unary_union
        outlines = {k: self.polygon(v) for k, v in (outlines or {}).items()}
        allg = unary_union([it["geom"] for it in self.items if it["kind"] != "ref"] + list(outlines.values()))
        if allg.is_empty:
            return "<svg xmlns='http://www.w3.org/2000/svg'/>"
        x0, y0, x1, y1 = allg.bounds
        x0, y0, x1, y1 = x0 - pad, y0 - pad, x1 + pad, y1 + pad
        k = px_per_mm
        W, H = (x1 - x0) * k, (y1 - y0) * k + 60 + 18 * (len(self.items) + len(outlines) + len(notes))
        X = lambda x: (x - x0) * k
        Y = lambda y: (y1 - y) * k + 40                      # v up
        out = [f"<svg xmlns='http://www.w3.org/2000/svg' width='{W:.0f}' height='{H:.0f}' viewBox='0 0 {W:.0f} {H:.0f}' "
               "font-family='DejaVu Sans, Arial' font-size='12'>",
               "<defs><pattern id='sw' width='8' height='8' patternUnits='userSpaceOnUse' patternTransform='rotate(45)'>"
               "<rect width='8' height='8' fill='#fde8e4'/><line x1='0' y1='0' x2='0' y2='8' stroke='#e7907f' "
               "stroke-width='1.6'/></pattern></defs>",
               f"<rect width='100%' height='100%' fill='white'/>",
               f"<text x='10' y='22' font-size='16' font-weight='bold'>{self.name}</text>",
               f"<text x='10' y='37' fill='#555'>u = ({self.u[0]:.0f},{self.u[1]:.0f},{self.u[2]:.0f})  "
               f"v = ({self.v[0]:.0f},{self.v[1]:.0f},{self.v[2]:.0f})  slab {self.depth[0]:.1f}..{self.depth[1]:.1f} "
               "mm along the normal; grid 10 mm</text>"]
        for gx in range(int(math.floor(x0 / 10)) * 10, int(x1) + 1, 10):
            out.append(f"<line x1='{X(gx):.1f}' y1='{Y(y1):.1f}' x2='{X(gx):.1f}' y2='{Y(y0):.1f}' stroke='#eef0f4' "
                       f"stroke-width='{1.2 if gx == 0 else 0.6}'/>")
        for gy in range(int(math.floor(y0 / 10)) * 10, int(y1) + 1, 10):
            out.append(f"<line x1='{X(x0):.1f}' y1='{Y(gy):.1f}' x2='{X(x1):.1f}' y2='{Y(gy):.1f}' stroke='#eef0f4' "
                       f"stroke-width='{1.2 if gy == 0 else 0.6}'/>")

        def path(g):
            polys = [g] if g.geom_type == "Polygon" else list(getattr(g, "geoms", []))
            d = []
            for pg in polys:
                if pg.geom_type != "Polygon" or pg.is_empty:
                    continue
                for ring in [pg.exterior] + list(pg.interiors):
                    c = list(ring.coords)
                    d.append("M" + " L".join(f"{X(a):.1f},{Y(b):.1f}" for a, b in c) + " Z")
            return " ".join(d)

        hues = ["#d0604c", "#d89a2b", "#9b59b6", "#2f9e9e", "#c0397a", "#7d8b2a"]
        mov = [it for it in self.items if it["kind"] == "moving"]
        for i, it in enumerate(mov):
            it["_c"] = hues[i % len(hues)]
            out.append(f"<path d='{path(it['geom'])}' fill='{it['_c']}' fill-opacity='0.16' fill-rule='evenodd' "
                       f"stroke='{it['_c']}' stroke-width='0.9'/>")
        for it in mov:
            if not it["base"].is_empty:
                out.append(f"<path d='{path(it['base'])}' fill='none' stroke='{it['_c']}' stroke-width='1' "
                           "stroke-dasharray='4 3'/>")
        for it in self.items:
            if it["kind"] == "ref":
                out.append(f"<path d='{path(it['geom'])}' fill='none' stroke='#8a93a6' stroke-width='0.8' "
                           "stroke-dasharray='2 3'/>")
        for it in self.items:
            if it["kind"] == "fixed":
                out.append(f"<path d='{path(it['geom'])}' fill='#c9ced8' fill-rule='evenodd' stroke='#5b6475' "
                           "stroke-width='0.8'/>")
        colors = ["#1f5fd6", "#138a52", "#8a3fd1", "#c27c0e"]
        for i, (lab, pg) in enumerate(outlines.items()):
            c = colors[i % len(colors)]
            out.append(f"<path d='{path(pg)}' fill='{c}' fill-opacity='0.18' fill-rule='evenodd' stroke='{c}' "
                       "stroke-width='2'/>")
        for lab, (a, b) in self.axes:
            out.append(f"<circle cx='{X(a):.1f}' cy='{Y(b):.1f}' r='4' fill='none' stroke='black'/>"
                       f"<line x1='{X(a) - 8:.1f}' y1='{Y(b):.1f}' x2='{X(a) + 8:.1f}' y2='{Y(b):.1f}' stroke='black'/>"
                       f"<line x1='{X(a):.1f}' y1='{Y(b) - 8:.1f}' x2='{X(a):.1f}' y2='{Y(b) + 8:.1f}' stroke='black'/>")
        ly = (y1 - y0) * k + 62
        for it in self.items:
            sw = {"moving": it.get("_c", "#d0604c"), "fixed": "#c9ced8", "ref": "none"}[it["kind"]]
            op = "0.35" if it["kind"] == "moving" else "1"
            rng = {"moving": f"  swept {it.get('range', (0, 0))[0]:.0f}..{it.get('range', (0, 0))[1]:.0f} deg (dashed: home pose)",
                   "fixed": "", "ref": "  (outside the slab, for reference)"}[it["kind"]]
            out.append(f"<rect x='10' y='{ly - 10}' width='14' height='12' fill='{sw}' fill-opacity='{op}' stroke='#777'/>"
                       f"<text x='30' y='{ly}'>{it['label']}{rng}</text>")
            ly += 18
        for i, (lab, pg) in enumerate(outlines.items()):
            c = colors[i % len(colors)]
            out.append(f"<rect x='10' y='{ly - 10}' width='14' height='12' fill='{c}' fill-opacity='0.3' stroke='{c}'/>"
                       f"<text x='30' y='{ly}'>{lab} (outline, {pg.area:.0f} mm2)</text>")
            ly += 18
        for nt in notes:
            out.append(f"<text x='10' y='{ly}' fill='#333'>{nt}</text>")
            ly += 18
        out.append("</svg>")
        return "\n".join(out)

    def render(self, path, outlines: Optional[Dict[str, object]] = None, **kw) -> str:
        path = Path(path)
        svg = self.svg(outlines, **kw)
        sp = path.with_suffix(".svg")
        sp.write_text(svg)
        if path.suffix.lower() == ".png":
            import sys
            sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
            from cad_bench.svgshot import svg_to_png
            svg_to_png(str(sp), str(path), int(float(svg.split("width='")[1].split("'")[0])))
        return str(path)


def rounded(outline, r: float, r_in: Optional[float] = None):
    """Outline with convex corners rounded R r and concave corners R r_in (default r): the one-radius-family
    finish, done in 2D where it cannot fail."""
    from shapely.geometry import Polygon
    pg = Sheet.polygon(outline)
    r_in = r if r_in is None else r_in
    g = pg.buffer(-r, join_style=1).buffer(r, join_style=1) if r > 0 else pg          # opening: rounds convex corners
    g = g.buffer(r_in, join_style=1).buffer(-r_in, join_style=1) if r_in > 0 else g   # closing: rounds concave corners
    return g if g.geom_type == "Polygon" else max(g.geoms, key=lambda q: q.area) if hasattr(g, "geoms") else Polygon()
