"""Write SolidCraft designs from Python, the way a harness program writes build123d: primitives, booleans, placements,
rounded profiles, and the harness's own ``edge_break`` rule, each as a SolidCraft timeline feature. The result is a
``.sc`` file a person opens in SolidCraft and edits with its history (every dimension that names a parameter follows
it), and that ``scraft.parts`` turns back into harness parts.

    from scdesign import Design
    d = Design()
    d.param("T", 12)                                      # mm
    base = d.profile("base", [(-142, -48), (14, -48), (14, 48), (-142, 48)], 12, height="T", z0=3)
    d.cut(base, d.cyl_y("bore", 2, -40, 40, z=21))
    d.edge_break(base, 2.0, keep=lambda e: e["mid"][2] < 3.05)
    d.save("stand.sc")

Every call runs at once in a headless SolidCraft session (``scraft.Session``; ``Design(connect=True)`` builds in the
app a person has open, step by step in front of them). A failed step raises with SolidCraft's own message and leaves
the design as it was. Names: every body is named by the caller, temporary tool bodies get ``_t<N>`` names and are used
up by the boolean that takes them.

Numbers are mm and degrees. Any number may instead be a SolidCraft expression string naming parameters (``"T + 9"``,
``"55 deg + NOTCH * 8 deg"``): that dimension then follows the parameter, in the app and in ``scraft.parts(...,
NAME=value)``. Edge and face picks are plain numbers (SolidCraft resolves a pick once, then follows its edge).
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import sys
import re
import sys
import time
import tempfile
import time
from pathlib import Path
from typing import Any, Callable, Iterable, Optional, Sequence

import scraft
from sclib import Library

Num = Any                                   # a number or an expression string


def _v(x: Num):
    if isinstance(x, (int, float)) and not isinstance(x, bool):
        return float(x)
    return str(x)


def _p3(p: Sequence[Num]):
    return [_v(c) for c in p]


def _pt2(x: Num, y: Num) -> list:
    """a sketch point: both coordinates numbers (fixed after the line is drawn) or both expressions (each driven by
    its own). One of each left the number's coordinate loose: SolidCraft fixes a point only as a whole, and a
    profile mixing (20, "FH") corners came out with free degrees of freedom (Dec 5). The number becomes an
    expression of its own, "20.0 mm", which drives that coordinate just as a parameter would."""
    vx, vy = _v(x), _v(y)
    if isinstance(vx, str) != isinstance(vy, str):
        if not isinstance(vx, str):
            vx = f"{vx!r} mm"
        else:
            vy = f"{vy!r} mm"
    return [vx, vy]


_TARGET: list = [None]                      # the design a build is writing (from_script / build_once set it), so a
#   plain Design() inside a build script lands on that design's warm server and journal


_KEEPS_SHAPE = {"solid.move", "body.rename", "file.insert_step", "parameters.add", "parameters.comment",
                "parameters.change", "sketch.create", "sketch.line", "sketch.fillet", "sketch.finish",
                "sketch.constraint.fix", "appearance.assign"}   # (commands that leave every body's shape as it was)


class Design(Library):
    """A SolidCraft design under construction. The modelling helpers pcad has (gears, pulleys, bosses, enclosures,
    holes, threads, text ...) are the ``Library`` methods (``sclib.py``)."""

    def __init__(self, connect=False, session: Optional[scraft.Session] = None, log: bool = False,
                 target=None, journal: Optional[bool] = None):
        """``target``: the .sc this design will be saved as (``save`` may still name it): with SolidCraft's warm
        server for it (scraft.daemon) the design is built on a session that outlives this process, and a journal
        of the build's commands and replies lets the next build of the same target replay every step up to the
        first one that changed from the journal (no kernel work), undo the engine back to there, and run only the
        rest for real (``journal=False`` turns that off). Without a target, or with ``connect`` / ``session``, a
        session of this process's own, as before."""
        self._t_start = time.time()                   # (its build time: saved beside it - the round report)
        target = target if target is not None else _TARGET[0]
        self.target = Path(target).resolve() if target else None
        self.j: Optional[_Journal] = None
        self.s = session
        if self.s is None and not connect and self.target is not None and journal is not False and scraft.DAEMON:
            sess = scraft.daemon(key=scraft.daemon_key(self.target))
            if sess is not None:
                self.s = sess
                self.j = _Journal(self, self.target)
        if self.s is None:
            self.s = scraft.Session(connect=connect)
        self._n = 0
        self.log = log
        self.steps: list = []                       # every command sent, in order (the design's recipe)
        self._placed = False                        # linked parts placed in it (an assembly)
        self._eb_pending: list = []                 # edge_break calls not made yet (made in parallel: edge_break)
        self._eb_searched: set = set()             # queued bodies whose search already ran (their rounds remembered)
        self.notes: list = []                       # what did not come out as asked (edge_break fallbacks)
        self.kernel_ms = 0.0                        # sum of the features' own times (SolidCraft's "ms")
        self.exact: dict = {}                       # bought parts written beside the design as BREP on save
        self.keep_exact = False                     # every shape() kept as BREP too (sc_import: the program's
        #   parts exactly as it made them; the STEP SolidCraft keeps of the game controller's bottom shell read
        #   back 0.03 % small, and its export of it was empty)
        self.meta: dict = {}                        # inserted parts' labels / colours, beside the design on save
        self.own: dict = {}                         # placed inserted parts in their own frame (BREP on save)
        self.verify = os.environ.get("SCDESIGN_VERIFY_BOOLEANS", "") not in ("", "0")   # every boolean replayed in
        #   OCCT on the same bodies and the volumes compared ("strict": a disagreement raises); SolidCraft 0.52 cut a
        #   freeform body silently wrong once (sc_freeform_bench envelope_cuts: 24 000 mm3 removed for 12 525)
        self.verified: list = []                    # each verified boolean: target, op, volumes, ok
        self._moves: dict = {}                      # body -> the moves it has had since it was made (see shape())
        self._inserted: list = []                   # shape() inserts: (name, vertices, volume, area, shape, probe)

    # ---- plumbing ----------------------------------------------------------------------------------------------
    def run(self, command: str, **params):
        params = {k: v for k, v in params.items() if v is not None}
        if self._eb_pending:
            self._need(params)
        if self.log:
            print("sc>", command, {k: v for k, v in params.items() if k != "points"})
        t0 = time.time()
        got = self._io({"c": command, "p": params},
                       lambda: self.s.batch([{"command": command, "params": params}], verbose=True), mutating=True)
        if os.environ.get("SC_TIMES"):                 # (and the time per command type: a hundred small commands of
            _CMD_T.setdefault(command, [0, 0.0])        #  0.3 s - an assembly's placements and joints - never showed as
            _CMD_T[command][0] += 1                     #  "slow" one by one; printed at exit)
            _CMD_T[command][1] += time.time() - t0
        if os.environ.get("SC_TIMES") and time.time() - t0 > 0.5:   # (SC_TIMES=1: the slow features, for profiling)
            print(f"SC_TIMES {time.time() - t0:6.1f} s  {command} "
                  f"{ {k: v for k, v in params.items() if k in ('body_name', 'target', 'tools', 'bodies', 'name')} }",
                  file=sys.stderr)
        self.steps.append({"command": command, "params": params})
        if self._inserted and command not in _KEEPS_SHAPE:
            # a body a feature has reshaped (joined into, cut, filleted ...) is no longer the geometry shape() inserted:
            # a later twin of that geometry must not be copied from it. The desk arm's second link copied its fork
            # from the first link's fork, renamed to "upper_arm" and by then joined and filleted: the whole link
            # came in as the fork and the joins after it failed (Dec 5)
            hit = {str(params.get(k)) for k in ("target", "body") if params.get(k)}
            hit |= {str(b) for b in (params.get("bodies") or []) if isinstance(b, str)}
            if hit:
                self._inserted = [r for r in self._inserted if r[0] not in hit]
        res = (got.get("results") or [None])[-1] if isinstance(got, dict) else got
        if isinstance(res, dict) and isinstance(res.get("ms"), (int, float)):
            self.kernel_ms += float(res["ms"])           # the feature's own compute time, as SolidCraft reports it
        if isinstance(res, dict):
            w = res.get("param_warnings")
            if w:
                raise scraft.SolidCraftError(f"{command}: {w}")
        return res

    def _io(self, q: dict, do: Callable, mutating: bool = False):
        """every exchange with the engine: through the journal when there is one (a step the last build made is
        answered from it while the build follows the journal; the first that differs puts the engine back to that
        point and the rest runs for real), else ``do()``"""
        if self.j is not None:
            return self.j.io(q, do, mutating)
        return do()

    def tmp(self, stem: str = "t") -> str:
        self._n += 1                                    # (a stem ending in a digit gets a "_": "_sk3" + 6 was
        return f"_{stem}{'_' if stem[-1:].isdigit() else ''}{self._n}"   #  "_sk36", "_sk" + 36's name)

    def param(self, name: str, value: Num, unit: Optional[str] = None, comment: Optional[str] = None):
        """A user parameter. A bare number is mm (or unitless with unit=""); a string is an expression."""
        expr = value if isinstance(value, str) else (f"{float(value)!r} mm" if unit is None else
                                                    f"{float(value)!r}{(' ' + unit) if unit else ''}")
        r = self.run("parameters.add", name=name, expression=expr, unit=unit if unit is not None else None)
        self.__dict__.setdefault("param_names", []).append(name)
        if comment:
            self.run("parameters.comment", name=name, comment=comment)
        return r

    def set(self, name: str, expr: Num):
        return self.run("parameters.change", name=name, expression=str(expr) if not isinstance(expr, str) else expr)

    # ---- primitives (each a new body) ---------------------------------------------------------------------------
    def box(self, name: Optional[str], size: Sequence[Num], center: Sequence[Num] = (0, 0, 0), feature=None) -> str:
        name = name or self.tmp("box")
        self.run("solid.box", length=_v(size[0]), width=_v(size[1]), height=_v(size[2]), center=_p3(center),
                 body_name=name, name=feature)
        return name

    def box_corner(self, name: Optional[str], size: Sequence[Num], corner: Sequence[Num], feature=None,
                   into: Optional[str] = None, op: str = "join") -> str:
        """``into``: a feature of that body (``op`` join / cut), as ``profile``'s"""
        if into is not None:
            n0_ = self._shells(into) if op == "join" else 0
            self.run("solid.box", length=_v(size[0]), width=_v(size[1]), height=_v(size[2]), corner=_p3(corner),
                     name=feature, operation=op, targets=[into])
            self._no_float(into, n0_, op, ["solid.box"])
            return into
        name = name or self.tmp("box")
        self.run("solid.box", length=_v(size[0]), width=_v(size[1]), height=_v(size[2]), corner=_p3(corner),
                 body_name=name, name=feature)
        self.__dict__.setdefault("_prims", set()).add(name)
        return name

    def cylinder(self, name: Optional[str], r: Num, h: Num, base: Sequence[Num] = (0, 0, 0), axis="Z",
                 feature=None, into: Optional[str] = None, op: str = "join") -> str:
        """A cylinder from the centre of its bottom face ``base`` along ``axis`` (X / Y / Z or [x, y, z]).
        ``into``: a feature of that body (``op`` join: a boss / seat; cut: a bore, pocket, seat), as ``profile``'s."""
        ax = axis if isinstance(axis, str) else [_v(a) for a in axis]
        if into is not None:
            n0_ = self._shells(into) if op == "join" else 0
            self.run("solid.cylinder", radius=_v(r), height=_v(h), base=_p3(base), axis=ax, name=feature,
                     operation=op, targets=[into])
            self._no_float(into, n0_, op, ["solid.cylinder"])
            return into
        name = name or self.tmp("cyl")
        self.run("solid.cylinder", radius=_v(r), height=_v(h), base=_p3(base), axis=ax, body_name=name, name=feature)
        self.__dict__.setdefault("_prims", set()).add(name)
        return name

    def cyl_y(self, name: Optional[str], r: Num, y0: float, y1: float, x: Num = 0.0, z: Num = 0.0) -> str:
        """pcad's ``along_y``: a cylinder of radius r along Y from y0 to y1 through (x, z)."""
        return self.cylinder(name, r, float(y1) - float(y0), (x, float(y0), z), "Y")

    def faired_loft(self, name: str, z: Sequence[float], width: Sequence[float], front: Sequence[float],
                    back: Sequence[float], z0: float = 0.0, n: float = 3.2, sections: int = 10, points: int = 64,
                    grow: float = 0.0) -> str:
        """a body surfaced from FAIRED CURVES, as a styled shell is (the helmet): its half width, front and back depths
        given at heights ``z`` (control values, smoothed through by a natural cubic spline), sampled into ``sections``
        soft sections (a superellipse ``n``, ``points`` each, the front and the back their own depths) and lofted -
        no facets, a real side profile. Why: a torso lofted through five blunt squared sections read "polygonal...
        flat from the side" against the helmet's curated curves (the owner, Dec 11). ``grow``: every depth + this (a
        skin over the body). Sections in XY at z0 + z, x forward, y across. -> the body's name"""
        import math as _m
        import numpy as _np
        from scipy.interpolate import CubicSpline
        fW, fF, fB = (CubicSpline(list(z), list(v), bc_type="natural") for v in (width, front, back))

        def sec(zr):
            w_, f_, b_ = float(fW(zr)) + grow, float(fF(zr)) + grow, float(fB(zr)) + grow
            pts = []
            for q in range(points):
                t = 2 * _m.pi * q / points
                c_, s_ = _m.cos(t), _m.sin(t)
                pts.append(((f_ if c_ >= 0 else b_) * _m.copysign(abs(c_) ** (2 / n), c_),
                            w_ * _m.copysign(abs(s_) ** (2 / n), s_)))
            return ("spline", pts)
        return self.loft(name, [(z0 + float(zr), sec(zr)) for zr in _np.linspace(z[0], z[-1], sections)])

    def faired_panel(self, name: str, z: Sequence[float], width: Sequence[float], front: Sequence[float],
                     back: Sequence[float], t: float, region: str, z0: float = 0.0, edge: float = 1.0, **kw) -> str:
        """one PANEL of a layered shell: a skin ``t`` thick over the faired body (faired_loft grown t, less the body)
        cut to ``region`` (a body: a prism of the panel's outline, a box; consumed). Several panels over one dark
        core with reveals between them give the layers and depth a styled product has - a torso as one smooth mesh
        read "a plain morph shape" beside the helmet's pieces (the owner, Dec 11). -> the panel's name"""
        key = repr((list(z), list(width), list(front), list(back), float(t), float(z0), sorted(kw.items())))
        skins = self.__dict__.setdefault("_skins", {})
        if key not in skins:                           # (the skin lofted once, copied for each panel: three panels
            sk0 = self.faired_loft(f"_skin{len(skins)}", z, width, front, back, z0=z0, grow=t, **kw)   # lofted it
            self.cut(sk0, self.faired_loft(None, z, width, front, back, z0=z0, **kw))   # six times - 61 s a part)
            skins[key] = sk0
        sk = self.copy(skins[key], name)
        self.intersect(sk, region)
        if edge > 0:
            self.edge_break(sk, edge)
        return sk

    def wrap(self, name: str, body: str, r: float, x0: float, x1: float, center: Sequence[float], axis: str = "X",
             gap: float = 0.4, edge: float = 3.0) -> str:
        """a round cover ``name`` (radius ``r``) over ``body`` from ``x0`` to ``x1`` along ``axis`` (X / Y / Z; the
        other two coordinates from ``center``), and ``body`` trimmed to ``r - gap`` inside it over that span: a shell
        drawn round a square beam left the beam's corners poking through it (the bimanual's forearm, Dec 11: "what is
        this monstrosity"). The cover is its own body in the part (a shell fused to a rounded beam failed SolidCraft's
        booleans). -> the cover's name"""
        ax = axis.upper()
        k = "XYZ".index(ax)

        def at(v):
            p_ = [float(c) for c in center]
            p_[k] = float(v)
            return tuple(p_)
        cov = self.cylinder(name, r, x1 - x0, at(x0), ax)
        ring = self.cylinder(None, 4.0 * r, x1 - x0, at(x0), ax)
        self.cylinder(None, r - gap, x1 - x0, at(x0), ax, into=ring, op="cut")
        self.cut(body, ring)
        if edge > 0:
            self.edge_break(cov, edge)
        return cov

    def tube(self, name: Optional[str], od: Num, id_: Num, h: Num, base: Sequence[Num] = (0, 0, 0),
             centered: bool = False) -> str:
        """pcad's ``tube``: a hollow cylinder along Z from ``base`` (``centered``: base is its middle)."""
        bx, by, bz = base
        z0 = (f"({bz}) - ({h}) / 2" if not isinstance(bz, (int, float)) or not isinstance(h, (int, float))
              else bz - h / 2) if centered else bz
        t = self.cylinder(name, f"({od}) / 2" if isinstance(od, str) else od / 2, h, (bx, by, z0))
        if (isinstance(id_, str) or id_ > 0):
            z1 = f"({z0}) - 1 mm" if isinstance(z0, str) else z0 - 1.0
            hh = f"({h}) + 2 mm" if isinstance(h, str) else h + 2.0
            self.cut(t, self.cylinder(None, f"({id_}) / 2" if isinstance(id_, str) else id_ / 2, hh, (bx, by, z1)))
        return t

    def sphere(self, name: Optional[str], r: Num, center: Sequence[Num] = (0, 0, 0)) -> str:
        name = name or self.tmp("sph")
        self.run("solid.sphere", radius=_v(r), center=_p3(center), body_name=name)
        return name

    def profile(self, name: Optional[str], points: Sequence[Sequence[float]], radii=0.0, height: Num = 1.0,
                z0: Num = 0.0, plane: Optional[dict] = None, feature=None, direction: str = "positive",
                into: Optional[str] = None, op: str = "join", taper: Optional[Num] = None) -> str:
        """pcad's ``rounded_profile``: a closed polygon (sketch x, y) with each corner rounded (one radius or one per
        corner, 0 = sharp), extruded ``height`` along the sketch normal. Default plane: XY at z = ``z0``.
        ``into``: a feature of that body, as a CAD designer builds a part - the sketch extruded straight into it
        (``op`` "join" adds, "cut" removes), no second body fused on after (Dec 9: unions of separate bodies left
        coincident-face failures, the 0.5 mm offsets that dodged them, and creases); returns ``into``. ``taper``:
        the walls' draft angle in degrees (positive: the far end larger) - a cast part's look.
        ``plane``: {origin, x_dir, y_dir} (numbers) for any other."""
        name = name or self.tmp("prof")
        pts = [_pt2(x, y) for x, y in points]              # expressions: the point follows its parameters
        n = len(pts)
        rr = list(radii) if isinstance(radii, (list, tuple)) else [radii] * n
        # two corner rounds that would use up the whole edge between them (a full round end: a 44 mm wide cheek with
        # R22 top corners) leave SolidCraft's sketch with a zero-length line and free degrees of freedom: pull them
        # back by 0.05 mm each, as close to the full round as the solver takes (noted)
        def tan_len(k):                                    # (how much of each edge the round at corner k uses:
            try:                                            #  r tan(turn / 2) - r only at a right angle; a hull's
                (x0, y0), (x1, y1), (x2, y2) = points[k - 1], points[k], points[(k + 1) % n]   # split arc turns
                a1, a2 = math.atan2(y1 - y0, x1 - x0), math.atan2(y2 - y1, x2 - x1)          # 45 deg a corner,
                turn = abs((a2 - a1 + math.pi) % (2 * math.pi) - math.pi)                    # and was shrunk to
                return math.tan(turn / 2)                                                    # 60 % - a chevron)
            except (TypeError, ValueError):
                return 1.0
        for i in range(n):
            j = (i + 1) % n
            (xa, ya), (xb, yb) = points[i], points[j]
            if not all(isinstance(c, (int, float)) for c in (xa, ya, xb, yb)):
                continue
            ra, rb = rr[i], rr[j]
            if isinstance(ra, str) or isinstance(rb, str):
                continue
            L = math.hypot(xb - xa, yb - ya)
            ta, tb = ra * tan_len(i), rb * tan_len(j)
            gap = min(1.0, 0.25 * L)                   # (1 mm of line left between two rounds: 0.1-0.2 built once,
            if ta + tb > L - gap and ta + tb > 0:      #  then failed on every reload - a linked part came in empty and
                f = (L - gap) / (ta + tb)              #  checks passed without it; the bimanual's shoulders, Dec 10)
                rr[i], rr[j] = ra * f, rb * f
                self.notes.append(f"profile {name}: corner rounds {ra:g} + {rb:g} fill the {L:g} mm edge between them; "
                                  f"drawn as {rr[i]:.2f} + {rr[j]:.2f} (SolidCraft's sketch needs a line left between)")
        if plane is None:
            if isinstance(z0, (int, float)):
                pl: Any = {"origin": [0.0, 0.0, float(z0)], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
                off = None
            else:
                pl, off = "XY", str(z0)
        else:
            pl, off = plane, None
        sk = self.tmp("sk")
        self.run("sketch.create", plane=pl, offset=off, name=sk)
        made = self.run("sketch.line", points=pts, closed=True)
        # a corner given as plain numbers is not held by them (SolidCraft: only an expression naming a parameter fixes
        # a point): fix those, or a later parameter change lets the solver move them (the profile goes skew)
        self._fix_loose(made)
        # corner i is where line i-1 (l{i}) meets line i (l{i+1}); sketch.line numbers lines l1..ln from point 0
        groups: dict = {}
        for i in range(n):
            r = rr[i]
            if isinstance(r, str) or (r and float(r) > 0):
                a, b = f"l{i if i else n}", f"l{i + 1}"
                groups.setdefault(_v(r), []).append({"a": a, "b": b})
        for r, corners in groups.items():
            self.run("sketch.fillet", points=corners, radius=r)
        st = self._io({"x": "sketch.solve"}, lambda: self.s.execute("sketch.solve"))
        dof = (st or {}).get("dof") if isinstance(st, dict) else None
        if dof not in (0, None):
            raise scraft.SolidCraftError(f"profile {name}: the sketch is left with {dof} degrees of freedom: it would "
                                         f"move when a parameter changes")
        self.run("sketch.finish")
        kw = {"taper": _v(taper)} if taper is not None else {}
        if into is not None:
            n0_ = self._shells(into) if op == "join" else 0
            self.run("solid.extrude", distance=_v(height), name=feature, direction=direction, sketch=sk,
                     operation=op, targets=[into], **kw)
            self._no_float(into, n0_, op, ["solid.extrude"])
            return into
        self.run("solid.extrude", distance=_v(height), body_name=name, name=feature, direction=direction,
                 sketch=sk, **kw)
        self.__dict__.setdefault("_prims", set()).add(name)
        return name

    def _fix_loose(self, made) -> list:
        """Fix every point the polyline just drawn left free. SolidCraft lists a polyline's points with the
        expression-driven ones (already fixed, following their parameters) first and the plain-number ones after,
        not in the order given, so a profile mixing (20, "FH") corners with numbers had its fixes land on the wrong
        points and kept free degrees of freedom (Dec 5): the sketch itself says which points are still loose."""
        ids = set(((made or {}).get("created") or {}).get("points") or [])
        if not ids:
            return []
        insp = self._io({"x": "sketch.inspect"}, lambda: self.s.execute("sketch.inspect"))
        loose = [p["id"] for p in ((insp or {}).get("points") or []) if p.get("id") in ids and not p.get("fixed")]
        if loose:
            self.run("sketch.constraint.fix", entities=loose, fixed=True)
        return loose

    def _closed_sketch(self, plane, pts, offset=None) -> str:
        """a closed polyline sketch, every plain-number corner fixed; returns the sketch's name"""
        sk = self.tmp("sk")
        self.run("sketch.create", plane=plane, offset=offset, name=sk)
        made = self.run("sketch.line", points=[_pt2(x, y) for x, y in pts], closed=True)
        self._fix_loose(made)
        return sk

    def revolve(self, name: Optional[str], rz_points: Sequence[Sequence[float]], angle: Num = 360.0,
                feature=None, to_axis: bool = False) -> str:
        """pcad's ``revolve_profile``: a closed (r, z) polyline turned about world Z, closed from its last point
        straight back to its first. ``to_axis``: first back to the axis at the last z (a lathe() as the glass
        bottle program writes it)."""
        name = name or self.tmp("rev")
        pts = [(float(r), float(z)) for r, z in rz_points]
        if to_axis and pts[-1][0] != 0.0:
            pts.append((0.0, pts[-1][1]))
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        sk = self._closed_sketch({"origin": [0.0, 0.0, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}, pts)
        self.run("sketch.finish")
        self.run("solid.revolve", sketch=sk, axis="Z", angle=(f"{float(angle)!r} deg" if isinstance(angle, (int, float))
                                                            else angle), body_name=name, name=feature)
        return name

    def helical_ridge(self, name: Optional[str], section: Sequence[Sequence[float]], r: float, z0: float,
                      turns: float, pitch: Num, left: bool = False, feature=None) -> str:
        """A thread ridge: the closed ``section`` (sketch x radial out, y down the axis, as build123d's
        Plane(origin=(r, 0, z0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)) sketches it) swept along a helix of radius r
        from z0, ``turns`` turns of ``pitch`` (right hand unless ``left``): build123d's sweep along Helix, as
        SolidCraft's Coil feature."""
        name = name or self.tmp("thr")
        sk = self._closed_sketch({"origin": [float(r), 0.0, float(z0)], "x_dir": [1.0, 0.0, 0.0],
                                  "y_dir": [0.0, 0.0, -1.0]}, section)
        self.run("sketch.finish")
        self.run("solid.coil", revolutions=float(turns), pitch=_v(pitch), sketch=sk, clockwise=bool(left),
                 base=[0.0, 0.0, float(z0)], axis="Z", body_name=name, name=feature)
        return name

    # ---- loft, sweep, shell, pattern (build123d's loft / sweep / offset(openings=) / PolarLocations) ---------------
    def _section_sketch(self, plane, sec) -> str:
        """a closed section on ``plane``: a polygon [(x, y) ...] or a circle given as its radius (centred) or
        ("circle", cx, cy, r); every plain number held (SolidCraft keeps only expression points), the sketch left
        finished. Returns the sketch's name."""
        if isinstance(sec, (tuple, list)) and sec and sec[0] == "airfoil":    # ("airfoil", "2412", chord[, pivot])
            sk = self.tmp("sk")                                                #  a NACA 4-digit section, leading edge at
            self.run("sketch.create", plane=plane, name=sk)                   #  the origin (or its pivot share there)
            made = self.run("sketch.insert_airfoil", text=naca4_dat(str(sec[1])), chord=float(sec[2]),
                            pivot=float(sec[3]) if len(sec) > 3 else 0.0)
            cr = (made or {}).get("created") or {}
            if cr.get("points"):
                self.run("sketch.constraint.fix", entities=cr["points"], fixed=True)
            st = self._io({"x": "sketch.solve"}, lambda: self.s.execute("sketch.solve"))
            dof = (st or {}).get("dof") if isinstance(st, dict) else None
            if dof not in (0, None):
                raise scraft.SolidCraftError(f"airfoil section {sk}: {dof} degrees of freedom left")
            self.run("sketch.finish")
            return sk
        if isinstance(sec, (tuple, list)) and sec and sec[0] == "ellipse":    # ("ellipse", a, b): centred, a along x
            sk = self.tmp("sk")
            self.run("sketch.create", plane=plane, name=sk)
            made = self.run("sketch.ellipse", center=[0.0, 0.0], major=[_v(sec[1]), 0.0], minor_radius=_v(sec[2]))
            cr = (made or {}).get("created") or {}
            if cr.get("points"):
                self.run("sketch.constraint.fix", entities=cr["points"], fixed=True)
            st = self._io({"x": "sketch.solve"}, lambda: self.s.execute("sketch.solve"))
            dof = (st or {}).get("dof") if isinstance(st, dict) else None
            if dof not in (0, None):
                raise scraft.SolidCraftError(f"ellipse section {sk}: {dof} degrees of freedom left")
            self.run("sketch.finish")
            return sk
        if isinstance(sec, (tuple, list)) and sec and sec[0] == "spline":     # a smooth closed curve through points
            sk = self.tmp("sk")
            self.run("sketch.create", plane=plane, name=sk)
            made = self.run("sketch.spline.fit_point", points=[[_v(x), _v(y)] for x, y in sec[1]], periodic=True)
            cr = (made or {}).get("created") or {}
            if cr.get("points"):                                      # held: the fit points and their handles
                self.run("sketch.constraint.fix", entities=cr["points"], fixed=True)
            st = self._io({"x": "sketch.solve"}, lambda: self.s.execute("sketch.solve"))
            dof = (st or {}).get("dof") if isinstance(st, dict) else None
            if dof not in (0, None):
                raise scraft.SolidCraftError(f"spline section {sk}: {dof} degrees of freedom left")
            self.run("sketch.finish")
            return sk
        if isinstance(sec, (int, float, str)) or (isinstance(sec, (tuple, list)) and sec and sec[0] == "circle"):
            cx, cy, r = (0.0, 0.0, sec) if not isinstance(sec, (tuple, list)) else sec[1:]
            sk = self.tmp("sk")
            self.run("sketch.create", plane=plane, name=sk)
            made = self.run("sketch.circle.center", center=[_v(cx), _v(cy)], radius=_v(r))
            cr = (made or {}).get("created") or {}
            pts = cr.get("points") or []
            if pts and isinstance(cx, (int, float)) and isinstance(cy, (int, float)):
                self.run("sketch.constraint.fix", entities=pts, fixed=True)
            if isinstance(r, (int, float)) and not cr.get("dimensions") and cr.get("curves"):
                dim = self.run("sketch.dimension", entities=cr["curves"][:1], value=2.0 * float(r))
                if (dim or {}).get("type") != "DiameterDimension":      # (a circle's dimension is its diameter)
                    raise scraft.SolidCraftError(f"section circle: expected a diameter dimension, got {dim}")
        else:
            sk = self._closed_sketch(plane, sec)
        st = self._io({"x": "sketch.solve"}, lambda: self.s.execute("sketch.solve"))
        dof = (st or {}).get("dof") if isinstance(st, dict) else None
        if dof not in (0, None):
            raise scraft.SolidCraftError(f"section sketch {sk}: {dof} degrees of freedom left: it would move when a "
                                         f"parameter changes")
        self.run("sketch.finish")
        return sk

    @staticmethod
    def _plane(origin, z_dir, x_dir=None) -> dict:
        """{origin, x_dir, y_dir} of the plane through ``origin`` square to ``z_dir`` (x_dir as build123d's Plane
        picks it when not given)"""
        import numpy as np
        z = np.asarray(z_dir, float)
        z /= np.linalg.norm(z)
        if x_dir is None:
            ref = np.array([0.0, 0.0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
            x = np.cross(ref, z) if abs(z[2]) < 0.9 else ref - z * (ref @ z)
        else:
            x = np.asarray(x_dir, float) - z * (np.asarray(x_dir, float) @ z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return {"origin": [float(c) for c in origin], "x_dir": [float(c) for c in x], "y_dir": [float(c) for c in y]}

    # ---- freeform: 3D curves, rails, surfaces (Nov 29) ---------------------------------------------------------------
    def curve3d(self, points: Sequence[Sequence[float]], sketch: Optional[str] = None, closed: bool = False) -> tuple:
        """a smooth 3D curve through world ``points`` in a 3D sketch (a new one unless ``sketch``), its fit points
        held; ``closed``: back through the first point. Returns (sketch, [curve ids]); the sketch is left finished."""
        pts = [list(map(float, q)) for q in points]
        if closed and pts[0] != pts[-1]:
            pts.append(pts[0])
        if sketch is None:
            sketch = self.tmp("sk3")
            self.run("sketch.create3d", name=sketch)
        else:
            self.run("sketch.edit", sketch=sketch)
        made = self.run("sketch.spline3d", points=pts)
        cr = (made or {}).get("created") or {}
        if cr.get("points"):
            self.run("sketch.constraint.fix", entities=cr["points"], fixed=True)
        self.run("sketch.finish")                     # (a 3D spline is a wire, "w1": its points are its own)
        return sketch, list(cr.get("curves") or cr.get("wires") or (made or {}).get("curves") or [])

    def pipe3d(self, name: Optional[str], points: Sequence[Sequence[float]], diameter: Num, feature=None) -> str:
        """a round tube along a smooth 3D curve through ``points`` (``sweep`` needs a flat path; a bike saddle's
        rails, a cable, a handlebar bend in 3D)"""
        name = name or self.tmp("pipe")
        sk, cv = self.curve3d(points)
        self.run("solid.pipe", path_sketch=sk, path=cv, diameter=_v(diameter), body_name=name, name=feature)
        return name

    def limb(self, name: Optional[str], points: Sequence[Sequence[float]], r0: float, r1: float, n: int = 6,
             aspect: float = 1.0, feature=None) -> str:
        """A tapering tube along a smooth 3D curve (a Catmull-Rom curve through ``points``): a loft of ``n`` ellipses
        on planes square to the curve, radius ``r0`` -> ``r1`` (the second half axis ``aspect`` times it). For
        branches, limbs, horns, tails: ``pipe3d`` keeps one diameter and ``sweep`` needs a planar path."""
        path = catmull_rom(points, 8)
        idx = [round(i * (len(path) - 1) / (n - 1)) for i in range(n)]
        for k in range(1, n - 1):                      # the loft bending tighter (through its sections' centres) than
            a_, b_, c_ = path[idx[k - 1]], path[idx[k]], path[idx[k + 1]]   # the tube is thick folds through itself
            ab, bc, ac = math.dist(a_, b_), math.dist(b_, c_), math.dist(a_, c_)   # (SolidCraft then refuses a later
            cr = [(b_[1] - a_[1]) * (c_[2] - a_[2]) - (b_[2] - a_[2]) * (c_[1] - a_[1]),   # boolean: "Bad Infinite
                  (b_[2] - a_[2]) * (c_[0] - a_[0]) - (b_[0] - a_[0]) * (c_[2] - a_[2]),   #  Region")
                  (b_[0] - a_[0]) * (c_[1] - a_[1]) - (b_[1] - a_[1]) * (c_[0] - a_[0])]
            area2 = math.sqrt(sum(v * v for v in cr))
            if area2 > 1e-9:
                rc = ab * bc * ac / (2 * area2)        # the circle through three sections' centres
                r_here = (r0 + (r1 - r0) * k / (n - 1)) * max(1.0, aspect)
                # (measured: the loft folded at 0.98 x the tube's radius - the sea serpent's first wave; built designs
                #  sit at 1.7 x and up)
                if 1.2 * r_here <= rc < 1.6 * r_here:
                    self.notes.append({"limb": name, "bend_radius": round(rc, 1), "tube_radius": round(r_here, 1),
                                       "at": [round(v, 1) for v in b_]})
                elif rc < 1.2 * r_here:
                    raise scraft.SolidCraftError(
                        f"limb {name or ''}: the curve bends with a {rc:.1f} mm radius near {tuple(round(v, 1) for v in b_)}, "
                        f"under 1.2 x the tube's {r_here:.1f} mm: the loft would fold through itself - spread the "
                        f"points or thin the tube there")
        secs = []
        for k, i in enumerate(idx):
            p = path[i]
            q, o = path[min(i + 1, len(path) - 1)], path[max(i - 1, 0)]
            t = [q[j] - o[j] for j in range(3)]
            m = math.sqrt(sum(c * c for c in t)) or 1.0
            t = [c / m for c in t]
            a = [0.0, 0.0, 1.0] if abs(t[2]) < 0.9 else [1.0, 0.0, 0.0]
            x = [a[1] * t[2] - a[2] * t[1], a[2] * t[0] - a[0] * t[2], a[0] * t[1] - a[1] * t[0]]
            mx = math.sqrt(sum(c * c for c in x))
            x = [c / mx for c in x]
            y = [t[1] * x[2] - t[2] * x[1], t[2] * x[0] - t[0] * x[2], t[0] * x[1] - t[1] * x[0]]
            r = r0 + (r1 - r0) * k / (n - 1)
            secs.append(({"origin": [float(c) for c in p], "x_dir": x, "y_dir": y}, ("ellipse", r, r * aspect)))
        return self.loft(name, secs, feature=feature)

    def polyline3d(self, points: Sequence[Sequence[float]], sketch: Optional[str] = None) -> tuple:
        """straight 3D lines through world ``points`` (a 3D sketch), held. Returns (sketch, [curve ids])."""
        if sketch is None:
            sketch = self.tmp("sk3")
            self.run("sketch.create3d", name=sketch)
        else:
            self.run("sketch.edit", sketch=sketch)
        made = self.run("sketch.line3d", points=[list(map(float, q)) for q in points])
        cr = (made or {}).get("created") or {}
        if cr.get("points"):
            self.run("sketch.constraint.fix", entities=cr["points"], fixed=True)
        self.run("sketch.finish")
        return sketch, list(cr.get("curves") or [])

    def surface_loft(self, name: Optional[str], sections: Sequence, continuity=("g0", "g0"), crown=(0.0, 0.0),
                     closed: bool = True, feature=None) -> str:
        """an open surface (no caps) through sections in order: each (z | plane, section) as ``loft``'s, or a 3D
        point list (a smooth curve through them; ``closed`` ones closed)"""
        name = name or self.tmp("srf")
        secs = []
        for sec in sections:
            if isinstance(sec, (list, tuple)) and sec and isinstance(sec[0], (list, tuple)) and len(sec[0]) == 3:
                sk, cv = self.curve3d(sec, closed=closed)
                secs.append({"sketch": sk, "curves": cv})
            else:
                where, sc = sec
                pl = (where if isinstance(where, dict) else
                      {"origin": [0.0, 0.0, float(where)], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]})
                secs.append({"sketch": self._section_sketch(pl, sc)})
        self.run("surface.loft", sections=secs, continuity=list(continuity), crown=[float(c) for c in crown],
                 body_name=name, name=feature)
        return name

    def network(self, name: Optional[str], u: Sequence, v: Sequence = (), feature=None) -> str:
        """a surface through a curve network (Coons / Gordon): ``u`` curves one way, ``v`` across them, each a list
        of 3D points (a smooth curve through them) or a {"point": [x, y, z]} (a side collapsed to a point)"""
        name = name or self.tmp("net")
        def one(c):
            if isinstance(c, dict):
                return c
            sk, cv = self.curve3d(c)
            return {"sketch": sk, "curves": cv}
        self.run("surface.boundary", u=[one(c) for c in u], **({"v": [one(c) for c in v]} if v else {}),
                 body_name=name, name=feature)
        return name

    def edge_points(self, body: str, keep: Callable[[dict], bool]) -> list:
        """the mid point of each of ``body``'s edges that ``keep`` takes (an edge: {start, mid, end, length, name}):
        picks for patch / blend / fillet on a loop a loft split into several edges"""
        return [list(map(float, e["mid"])) for e in self.edges(body) if keep(e)]

    def patch(self, name: Optional[str], body: str, edges: Sequence[Sequence[float]], continuity="g1",
              points: Sequence = (), crown: float = 0.0, feature=None) -> str:
        """a smooth face filling a closed loop of ``body``'s edges (points on them), meeting the faces beside it
        with ``continuity``; ``points`` it passes through, ``crown`` how full"""
        name = name or self.tmp("pch")
        kw = {"points": [list(map(float, q)) for q in points]} if points else {}
        if crown:
            kw["crown"] = float(crown)
        self.run("surface.patch", body=body, edges=[list(map(float, q)) for q in edges], continuity=continuity,
                 body_name=name, name=feature, **kw)
        return name

    def blend(self, name: Optional[str], a: tuple, b: tuple, continuity=("g1", "g1"), bulge=(0.0, 0.0),
              stitch: bool = False, feature=None) -> str:
        """a blend surface from edge chain a = (body, [points on its edges]) to b, G1 / G2 to the faces there"""
        name = name or self.tmp("bln")
        self.run("surface.blend", **{"from": {"body": a[0], "edges": [list(map(float, q)) for q in a[1]]},
                                     "to": {"body": b[0], "edges": [list(map(float, q)) for q in b[1]]}},
                 continuity=list(continuity), bulge=[float(x) for x in bulge], stitch=bool(stitch),
                 body_name=name, name=feature)
        return name

    def stitch(self, bodies: Sequence[str], tolerance: Num = None, feature=None) -> str:
        """sew surface bodies into the first (a solid when they close); returns the first's name"""
        kw = {"tolerance": _v(tolerance)} if tolerance is not None else {}
        self.run("surface.stitch", bodies=list(bodies), name=feature, **kw)
        return bodies[0]

    def thicken(self, name: Optional[str], bodies, thickness: Num, symmetric: bool = False, feature=None) -> str:
        """surface bodies made solid ``thickness`` thick along their normals (negative: against them)"""
        name = name or self.tmp("thk")
        self.run("surface.thicken", bodies=[bodies] if isinstance(bodies, str) else list(bodies),
                 thickness=_v(thickness), symmetric=bool(symmetric), body_name=name, name=feature)
        return name

    def hollow_loft(self, name: Optional[str], sections: Sequence, wall: float, open_end: Optional[str] = "top",
                    feature=None, axis: str = "z") -> str:
        """a freeform vessel: a loft through horizontal closed spline sections [(z, [(x, y) ...]) ...] (bottom up),
        hollowed by a cavity lofted through the same sections offset ``wall`` inward (each outline moved along its
        own normals) - SolidCraft's Shell cannot offset most spline lofts (Nov 29) and refuses a thickened stitched
        surface. ``open_end``: "top" or "bottom" (the cavity runs out through that end) or None (closed: the cavity
        stops a wall short of both ends). Returns the body's name."""
        name = name or self.tmp("vessel")
        pz = (lambda z: {"origin": [0.0, 0.0, float(z)], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}) \
            if axis == "z" else \
            (lambda x: {"origin": [float(x), 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]})
        #   (axis "x": the sections lie in YZ planes at x (their points (y, z)), lofted along X; "top" is the far end)
        secs = [(float(z), [tuple(map(float, q)) for q in pts]) for z, pts in sections]
        self.loft(name, [(pz(z), ("spline", pts)) for z, pts in secs])
        z0, z1 = secs[0][0], secs[-1][0]
        inner = []
        for z, pts in secs:
            zc = z
            if z == z0 and open_end != "bottom":
                zc = z0 + wall                     # a floor a wall thick
            if z == z1 and open_end != "top":
                zc = z1 - wall                     # a roof a wall thick
            inner.append((zc, offset_outline(pts, wall)))
        inner = [q for i, q in enumerate(inner) if i == 0 or q[0] > inner[i - 1][0] + 1e-6]
        cav = self.loft(None, [(pz(z), ("spline", pts)) for z, pts in inner])
        #   the open end: a short prism of the end's inner outline through it, fused on (an extra loft section past
        #   the end bends the whole smooth loft: the robot head's cavity bulged out through its wall 30 mm up, Nov 29)
        if open_end in ("top", "bottom"):
            ze, pe = (z1, inner[-1][1]) if open_end == "top" else (z0, inner[0][1])
            plug = self.loft(None, [(pz(ze - wall), ("spline", pe)), (pz(ze + wall), ("spline", pe))])
            self.fuse(cav, plug)
        self.cut(name, cav, feature=feature)
        return name

    def loft(self, name: Optional[str], sections: Sequence, ruled: bool = False, feature=None,
             rails: Sequence = (), rail_fit: Optional[str] = None) -> str:
        """build123d's loft through closed sections, in order: each ``(z, section)`` (on the XY plane at height z)
        or ``(plane, section)`` with plane {origin, x_dir, y_dir}; a section is a polygon [(x, y) ...], a radius
        (a centred circle), ("circle", cx, cy, r) or ("spline", [(x, y) ...]) (a smooth closed curve through the
        points). ``rails``: guide curves (3D point lists) from the first section to the last, through every
        section's outline, which the loft follows between the sections. Smooth through the sections (``ruled`` is not offered by
        SolidCraft's Loft: refused rather than built differently)."""
        if ruled:
            raise scraft.SolidCraftError("loft(ruled=True): SolidCraft's Loft is smooth only; loft pairs of sections")
        name = name or self.tmp("loft")
        sks = []
        for where, sec in sections:
            pl = (where if isinstance(where, dict) else
                  {"origin": [0.0, 0.0, float(where)], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]})
            if isinstance(sec, (tuple, list)) and sec and sec[0] == "point":   # ("point", x, y[, "tangent"]): the
                sk = self.tmp("sk")                    # loft closes there - "tangent" a dome meeting the point square
                self.run("sketch.create", plane=pl, name=sk)   # to the section planes (a crown, a nose), "pointed" an
                made = self.run("sketch.point", point=[float(sec[1]), float(sec[2])])   # apex. Why: a loft ending on
                pid = ((made or {}).get("created") or {}).get("points", [None])[0] or (made or {}).get("id")   # a section
                self.run("sketch.constraint.fix", entities=[pid], fixed=True)   # caps it flat - the helmet's crown
                self.run("sketch.finish")                                       # showed a ring, Dec 10
                sks.append({"sketch": sk, "point": pid, "tip": sec[3] if len(sec) > 3 else "tangent"})
                continue
            sks.append(self._section_sketch(pl, sec))
        kw = {}
        if rails:                                      # guide rails: 3D point lists, smooth curves through them
            kw["rails"] = [dict(zip(("sketch", "curves"), self.curve3d(r))) for r in rails]
            if rail_fit:
                kw["rail_fit"] = rail_fit
        self.run("solid.loft", sections=[s_ if isinstance(s_, dict) else {"sketch": s_} for s_ in sks], body_name=name,
                 name=feature, **kw)
        got = (self.measure(name) or {}).get(name) or {}
        if "nonpositive" in str(got.get("error") or "") or float(got.get("volume_mm3") or 1.0) <= 0:
            raise scraft.SolidCraftError(          # an inside-out loft passes silently and a cut with it leaves the
                f"loft {name!r}: the solid is inside out (its volume is not positive): two sections too close for "
                "the change in size between them fold it; space them further apart or make the change gentler")
        return name                                #  body's inside instead of the body (a head, Dec 8)

    def sweep(self, name: Optional[str], section, path: Sequence[Sequence[float]], smooth: bool = False,
              twist: Num = None, scale: Num = None, feature=None) -> str:
        """build123d's sweep of a closed ``section`` (a polygon in the plane square to the path at its start, x
        across the path's plane, or a radius: a round wire) along a planar ``path`` of 3D points: straight lines
        (mitred at the corners, build123d's Transition.RIGHT) or, ``smooth``, build123d's ``Spline`` through them
        (the same B-spline: its poles and knots)."""
        import numpy as np
        name = name or self.tmp("swp")
        P = np.asarray(path, float)
        if len(P) < 2:
            raise ValueError("sweep: a path needs two points")
        t0 = P[1] - P[0]
        n = None                                       # the path's plane normal (any for a straight path)
        for k in range(2, len(P)):
            c = np.cross(P[1] - P[0], P[k] - P[0])
            if np.linalg.norm(c) > 1e-9 * max(1.0, np.linalg.norm(t0) ** 2):
                n = c / np.linalg.norm(c)
                break
        if n is None:
            n = np.cross(t0, [0.0, 0.0, 1.0] if abs(t0[2]) < 0.9 * np.linalg.norm(t0) else [1.0, 0.0, 0.0])
            n /= np.linalg.norm(n)
        off = [float(np.dot(p - P[0], n)) for p in P]
        if max(abs(o) for o in off) > 1e-6:
            raise ValueError("sweep: the path must lie in one plane (SolidCraft's path is a 2D sketch here)")
        ppl = self._plane(P[0], n, x_dir=t0)
        X, Y = np.asarray(ppl["x_dir"]), np.asarray(ppl["y_dir"])
        uv = [[float((p - P[0]) @ X), float((p - P[0]) @ Y)] for p in P]
        psk = self.tmp("path")
        self.run("sketch.create", plane=ppl, name=psk)
        if smooth:                                     # build123d's own Spline through the points, given to SolidCraft
            made = self.run("sketch.spline.control_knots", **_bspline_uv(P, P[0], X, Y))   # as its exact B-spline
        else:
            made = self.run("sketch.line", points=uv, closed=False)
        cr = (made or {}).get("created") or {}
        if cr.get("points"):
            self.run("sketch.constraint.fix", entities=cr["points"], fixed=True)
        curves = cr.get("curves") or []
        self.run("sketch.finish")
        if smooth:                                     # square to the spline where it starts (not to the first chord:
            from build123d import Spline               #  the sweep keeps the section's tilt all along: 5-13 % short)
            tv = Spline(*[tuple(map(float, p)) for p in P]).tangent_at(0)
            t0 = np.array([tv.X, tv.Y, tv.Z])
        sk = self._section_sketch(self._plane(P[0], t0, x_dir=n), section)
        self.run("solid.sweep", sketch=sk, path_sketch=psk, path=curves, body_name=name, name=feature,
                 twist=(f"{float(twist)!r} deg" if isinstance(twist, (int, float)) else twist),
                 scale=_v(scale) if scale is not None else None)
        return name

    def shell(self, body: str, open_faces: Sequence[Sequence[float]] = (), thickness: Num = 1.0,
              direction: str = "inside", feature=None):
        """build123d's offset(openings=...) / Shell: the body hollowed to walls ``thickness`` thick, the faces through
        the points ``open_faces`` removed (none: closed inside)."""
        return self.run("solid.shell", body=body, faces=[[float(c) for c in p] for p in open_faces],
                        thickness=_v(thickness), direction=direction, name=feature)

    def pattern_circular(self, bodies, count: int, axis: Sequence[Sequence[float]] = ((0, 0, 0), (0, 0, 1)),
                         angle: Num = 360.0, join: bool = False, feature=None) -> list:
        """PolarLocations: ``count`` copies of ``bodies`` about the axis (origin, direction) over ``angle`` (360:
        evenly round, the original one of them). Returns the copies' body names."""
        bodies = [bodies] if isinstance(bodies, str) else list(bodies)
        before = set(self.bodies())
        self.run("solid.pattern.circular", bodies=bodies, count=int(count),
                 axis={"origin": [float(c) for c in axis[0]], "dir": [float(c) for c in axis[1]]},
                 angle=(f"{float(angle)!r} deg" if isinstance(angle, (int, float)) else angle), join=join or None,
                 name=feature)
        return [b for b in self.bodies() if b not in before]

    def rounded_rect(self, name: Optional[str], L: Num, W: Num, r: Num, height: Num, center=(0.0, 0.0),
                     z0: Num = 0.0, plane=None) -> str:
        """A centred rounded rectangle extruded; L, W (and the centre) may be expressions."""
        cx, cy = center
        if all(isinstance(v, (int, float)) for v in (L, W, cx, cy)):
            pts = [(cx - L / 2, cy - W / 2), (cx + L / 2, cy - W / 2), (cx + L / 2, cy + W / 2), (cx - L / 2, cy + W / 2)]
        else:
            X = lambda sg, v: f"({cx}) {sg} ({v}) / 2" if not isinstance(cx, (int, float)) or cx else f"{sg}({v}) / 2"
            Y = lambda sg, v: f"({cy}) {sg} ({v}) / 2" if not isinstance(cy, (int, float)) or cy else f"{sg}({v}) / 2"
            pts = [(X("-", L), Y("-", W)), (X("+", L), Y("-", W)), (X("+", L), Y("+", W)), (X("-", L), Y("+", W))]
        return self.profile(name, pts, r, height, z0=z0, plane=plane)

    def insert_step(self, path, name: Optional[str] = None) -> list:
        """A STEP file's solids as bodies (a bought part: a screw, a motor). Returns the new body names; a single
        solid is renamed ``name``."""
        before = set(self.bodies())
        self.run("file.insert_step", path=str(Path(path).resolve()), flatten=True, name=name, link=False)
        #   (link=False: an embedded copy - a link to a STEP in another folder made SolidCraft ask "Linked files in
        #   other folders" on opening, and showed each import red until loaded, Dec 8)
        new = [b for b in self.bodies() if b not in before]
        if name and len(new) == 1:
            self.rename(new[0], name)
            new = [name]
        return new

    def shape(self, name: str, shape, probe: bool = True, edge_break: float = 0.0, made: bool = False) -> str:
        """A build123d shape as a body (through STEP): for bought parts drawn by pcad (screws, nuts, bearings, servos).
        A shape of several solids becomes bodies ``name#0``, ``name#1`` ... (one part again in ``scraft.parts``).

        ``probe``: also a tiny asymmetric tetrahedron ``name#probe`` that every move of ``name`` carries
        (``move`` moves a name's ``#`` companions with it). ``scraft.parts`` reads the part's rigid placement off it and
        places the exact shape stored in the design (the Import feature's STEP), not SolidCraft's re-export of it:
        exact, and immune to SolidCraft's STEP writer (which gives OCCT an unsound ball bearing).

        ``edge_break`` > 0: a library piece that will be joined into a designed part (an STS3215 fork or holder, a hub)
        comes in with its outside edges already broken by ``pcad.edge_break`` (OCCT, cached): SolidCraft's fillet
        refuses many of those edges once the piece is part of a body (faces narrowing to a point, contact lines
        leaving a face), so the body's own ``edge_break`` left them sharp where plain Prometheus rounds them. Break the
        body's edges afterwards as usual: only the seams and the native features' edges are left for SolidCraft.

        ``made``: one of OUR parts, drawn in build123d and worked on here after (holes, pivot seats): mirrored with the
        rest at save. A bought piece is mirrored as it comes in, and every hole cut in it afterwards then landed on
        the wrong side - the bimanual's right arm had its screws buried in solid plastic (fit_audit, Dec 22)."""
        if not made:
            self.__dict__.setdefault("bought", set()).add(name)   # (not a made part: _refuse_monolithic)
        from build123d import export_step, Compound, Solid
        if not made and (getattr(self, "mirror_xz", False) or os.environ.get("SC_MIRROR_XZ") == "1"):
            from build123d import Plane                # (a mirrored part's bought pieces mirrored here, in OCCT: in
            shape = shape.mirror(Plane.XZ)             #  SolidCraft an imported screw took ~10 s to mirror)
        if edge_break and edge_break > 0:
            try:
                from pcad import edge_break as _eb
            except ImportError:
                from .pcad import edge_break as _eb
            shape = _eb(shape, float(edge_break))
        name = name or self.tmp("lib")
        twin = self._same_as_inserted(shape)
        if twin is not None:                          # the same geometry again (a screw, a nut, a prop turned):
            return self._copy_inserted(name, shape, probe, *twin)   # copied in SolidCraft (ms), not imported (a
        skey = _shape_key(shape)
        known = _STEPS / f"scd_{skey[:24]}.step" if skey else None
        fd, path = tempfile.mkstemp(suffix=".step", prefix="scd_")   # 5 inch prop's STEP took its reader 3 s)
        os.close(fd)
        try:
            if known is not None and known.exists():  # (written before: not again - a maker's 2800-face actuator
                os.unlink(path)                       #  took seconds a part process, every round; Dec 9)
                path = str(known)
            else:
                try:                                  # (a part still in an assembly fails to write as it is)
                    export_step(scraft._detached(shape), path)
                except RuntimeError:
                    export_step(Compound(children=[Solid(s.wrapped) for s in shape.solids()]), path)
                path = _stable_step(path, skey)       # named by its geometry: the same part, the same command
            try:
                got = self.insert_step(path, name)
            except scraft.SolidCraftError as e:
                if not probe or "STEP import" not in str(e):
                    raise
                got, why = None, str(e)[-120:]        # SolidCraft cannot read it (a solid its STEP reader does not
        finally:                                      # support yet: "SMLib renumbered the solid's faces", one part
            if os.path.exists(path) and not str(path).startswith(str(_STEPS)):
                os.unlink(path)                       # of the QDD quadruped, Nov 28)
        if got is None:                               # a stand-in: its bounding box as a body, the exact shape
            bb = shape.bounding_box()                 # kept beside the design and placed by the probe (scraft.parts
            got = [self.box_corner(name, [max(bb.max.X - bb.min.X, 1e-3), max(bb.max.Y - bb.min.Y, 1e-3),
                                          max(bb.max.Z - bb.min.Z, 1e-3)], [bb.min.X, bb.min.Y, bb.min.Z])]
            self.exact[name] = shape                  # trusts it where the stand-in's box is the shape's)
            self.notes.append(f"{name}: SolidCraft could not import it ({why}); a box stands in for it in "
                              "the app, the exact shape is kept beside the design")
        if len(got) > 1:                              # several solids: one body each, "name#k", which scraft.parts
            for k, b in enumerate(got):               # gathers back into one part
                self.rename(b, f"{name}#{k}")
        meta = {}                                     # what the harness reads off a library part besides its shape
        lab = getattr(shape, "label", None)           # (a board's "board:esp32_devkit:...": the board checks find
        if lab:                                       #  it by that; a cable's "curve:..."), kept beside the design
            meta["label"] = str(lab)
        col = getattr(shape, "color", None)
        if col is not None:
            try:
                meta["color"] = [float(c) for c in col.to_tuple()]
            except Exception:
                pass
        sc = _solid_colors(shape)                     # a bought part drawn in colours (pcad's QDD actuators, NEMA 17,
        if sc:                                        #  FPV motors ...): each solid's colour, in solids() order, which
            meta["solid_colors"] = sc                 #  is the STEP's and so the bodies' (name#k) order
            if len(got) == len(sc):
                by_col: dict = {}
                for k, c in enumerate(sc):           # (the bodies are name#k by now; a single one is name)
                    if c:
                        by_col.setdefault(c, []).append(f"{name}#{k}" if len(got) > 1 else got[0])
                for c, bodies in by_col.items():
                    try:
                        self.run("appearance.assign", bodies=bodies, **look(c))   # (journaled: a change)
                    except Exception:                 # (an older SolidCraft: scraft.paint colours them on save)
                        pass
        try:                                          # its placement as a Location (Pos(...) * board(...)): a board's
            T = shape.location.wrapped.Transformation()   # checks read the placement there, not off the geometry
            m34 = [[T.Value(i, j) for j in range(1, 5)] for i in range(1, 4)]
            if any(abs(m34[i][j] - (1.0 if i == j else 0.0)) > 1e-12 for i in range(3) for j in range(4)):
                from build123d import Location as _Loc
                meta["location"] = m34                # and its shape in its own frame (<name>.own.brep), which
                self.own[name] = scraft._detached(shape).located(_Loc())   # scraft places at probe move x this
                #   location (detached first: located() on a part still in an assembly deep-copies the whole
                #   assembly, 14 s and 0.7 GB a part: the 5-inch quad's import ran out of memory, Nov 28)
        except Exception:
            pass
        if meta:
            self.meta[name] = meta
        if probe:
            self._probe(name)
            if self.keep_exact or not _step_round_trips(shape, path):   # OCCT cannot read it back from STEP (pcad's ball
                self.exact[name] = shape              # bearings: invalid, 5-10 % too big): kept as BREP beside the
        try:                                          # design on save (<design>.parts/<name>.brep)
            self._inserted.append((name, scraft._vertices(shape), None, None, shape, probe))   # (volume / area when a
            #   twin with the same vertex count asks: exact mass properties of a 270-solid maker module took 21 s of its
            #   36 s part build, every build, with nothing to compare against - Dec 11)
        except Exception:                             # noqa: BLE001
            pass
        return name

    def _same_as_inserted(self, shape):
        """an earlier shape() insert of this very geometry, up to a rigid move: (its name, R, t) with shape = R x it
        + t, or None. Matched on vertex count, volume and area, then scraft's vertex-order rigid fit."""
        try:
            V = scraft._vertices(shape)
        except Exception:                             # noqa: BLE001
            return None
        alive, va = None, None
        for k in range(len(self._inserted) - 1, -1, -1):
            name, V0, vol0, area0, _shp, _pr = self._inserted[k]
            if V0.shape != V.shape:                   # (the cheap test first: mass properties only for a candidate)
                continue
            try:
                if va is None:
                    va = (float(shape.volume), float(shape.area))
                if vol0 is None:
                    vol0, area0 = float(_shp.volume), float(_shp.area)
                    self._inserted[k] = (name, V0, vol0, area0, _shp, _pr)
            except Exception:                         # noqa: BLE001
                continue
            vol, area = va
            if abs(vol - vol0) > 1e-6 * max(1.0, abs(vol0)) or abs(area - area0) > 1e-6 * max(1.0, area0):
                continue
            m = scraft._rigid(V0, V)
            if m is None:
                continue
            if alive is None:
                alive = set(self.bodies())
            if name not in alive or name not in self._moves and False:
                continue
            return name, m[0], m[1]
        return None

    @staticmethod
    def _neg(v):
        return -float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else f"-({v})"

    def _copy_inserted(self, name: str, shape, probe: bool, src: str, R, t) -> str:
        """``name`` as a copy of the inserted body ``src`` (and its companions: its solids, its probe), moved back
        to where ``src`` was inserted by the inverse of the moves ``src`` has had (parametric: the copy follows the
        same parameters), then by the rigid move (R, t) to where ``shape`` is. The harness reads the copy as the
        exact ``src`` geometry placed by its probe, as it reads ``src``."""
        import numpy as np
        from build123d import Location as _Loc
        allb = self.bodies()
        comps = [b for b in allb if b == src or b.startswith(src + "#")]
        made = []
        for b in comps:
            if b.endswith("#probe"):
                if not probe:
                    continue
                nb = f"{name}#probe"
            else:
                nb = name if b == src else name + b[len(src):]
            self.copy(b, nb)
            made.append(nb)
        for mv in reversed(self._moves.get(src, [])):   # back to the insert pose
            if mv[0] == "move":
                _, translate, axis, angle, origin = mv
                if translate is not None:
                    self.run("solid.move", bodies=made, translate=[self._neg(c) for c in translate])
                if angle is not None:
                    self.run("solid.move", bodies=made, axis=[float(a) for a in axis], angle=self._neg(angle),
                             origin=_p3(origin) if origin is not None else None)
            else:
                M = np.eye(4)
                M[:3, :] = np.array(mv[1], dtype=float).reshape(3, 4)
                Mi = np.linalg.inv(M)
                self.run("solid.move", bodies=made, matrix=[float(x) for x in Mi[:3, :].ravel()])
        if not (np.allclose(R, np.eye(3), atol=1e-12) and np.allclose(t, 0.0, atol=1e-9)):
            M = np.eye(4)
            M[:3, :3], M[:3, 3] = R, t
            self.run("solid.move", bodies=made, matrix=[float(x) for x in M[:3, :].ravel()])
        src_shape = next((row[4] for row in self._inserted if row[0] == src), None)
        if probe and f"{name}#probe" not in made:         # the source had none: one at the insert pose, moved along
            self._probe(name)
            if not (np.allclose(R, np.eye(3), atol=1e-12) and np.allclose(t, 0.0, atol=1e-9)):
                M = np.eye(4)
                M[:3, :3], M[:3, 3] = R, t
                self.run("solid.move", bodies=[f"{name}#probe"], matrix=[float(x) for x in M[:3, :].ravel()])
        self.meta[name] = {**self.meta.get(src, {}), "copy_of": src}   # (scraft finds its exact shape by the source's)
        if src in self.own:
            self.own[name] = self.own[src]
        if probe and src_shape is not None:             # the exact geometry the probe places: the source's, as inserted
            self.exact[name] = self.exact.get(src, src_shape)
        self._moves[name] = []
        return name

    def _probe(self, name: str):
        from build123d import export_step
        fd, path = tempfile.mkstemp(suffix=".step", prefix="scd_probe_")
        os.close(fd)
        try:
            export_step(scraft.probe_solid(), path)
            path = _stable_step(path)
            got = self.insert_step(path, f"{name}#probe")
        finally:
            if os.path.exists(path) and not str(path).startswith(str(_STEPS)):
                os.unlink(path)
        if len(got) == 1 and got[0] != f"{name}#probe":
            self.rename(got[0], f"{name}#probe")

    # ---- booleans, placement ------------------------------------------------------------------------------------
    def _shells(self, body):
        try:
            return int(((self.measure(body).get(body) or {}).get("kernel") or {}).get("shells") or 0)
        except Exception:
            return 0

    def _no_float(self, body, n0, op, what):
        """a join that added a SHELL to the body touched nothing of it: the piece floats inside the part (SolidCraft keeps
        it as one body; the export then splits it off). Dec 20: a shell's mount boss shortened 2 mm stood clear of its
        wall - no error, the exact check found a 1.5 cm3 "head" """
        if op == "join" and n0 and self._shells(body) > n0:
            raise scraft.SolidCraftError(f"join: {list(what)} touches nothing of {body} (a floating piece inside it)")

    def _combine(self, target, tools, op, feature=None, keep_tools=False):
        """One Combine feature; when SolidCraft's boolean refuses the set (a tool that only touches another along
        a line or a point), the tools one at a time, then (a join) the tools joined to each other first. Each
        fallback is noted in ``self.notes``."""
        kw = {"keep_tools": keep_tools} if keep_tools else {}
        if op == "join":                           # build123d's fuse keeps touching pieces in one shape
            kw["touching"] = "one_body"
        before = set(self.bodies())

        def strays():                              # a join that left a piece apart: "<target> (1)" ...
            return [b for b in self.bodies() if b not in before and b.startswith(target + " (")]

        def go(tgt, tls, **k):
            n0 = self._shells(tgt) if op == "join" else 0
            self.run("solid.combine", target=tgt, tools=list(tls), operation=op, **k)
            s = strays()
            if s and op == "join":
                raise scraft.SolidCraftError(f"join left {s} apart from {target}")
            self._no_float(tgt, n0, op, tls)

        try:
            go(target, tools, name=feature, **kw)
            if op != "join":                       # a cut that splits the target: its pieces are one part, as
                self._gather(target, strays())      # build123d keeps them ("target#k", gathered by scraft.parts)
            return
        except scraft.SolidCraftError as e:
            first = str(e)
            self._undo_to(before)
        if op == "join" and len(tools) >= 2:       # the tools joined to each other first (they usually overlap)
            try:
                self.run("solid.combine", target=tools[0], tools=list(tools[1:]), operation="join",
                         touching="one_body")
                go(target, [tools[0]], **kw)
                self.notes.append({"combine": target, "op": op, "fallback": "tools joined first", "why": first[:300]})
                return
            except scraft.SolidCraftError:
                self._undo_to(before)
        if len(tools) >= 2:                        # one at a time
            try:
                for t in tools:
                    go(target, [t], **kw)
                if op != "join":
                    self._gather(target, strays())
                self.notes.append({"combine": target, "op": op, "fallback": "one tool at a time", "why": first[:300]})
                return
            except scraft.SolidCraftError:
                self._undo_to(before)
        raise scraft.SolidCraftError(first)

    def _gather(self, target: str, pieces: list):
        have = {b for b in self.bodies() if b.startswith(target + "#")}
        k = 1
        for p in pieces:
            while f"{target}#{k}" in have:
                k += 1
            self.rename(p, f"{target}#{k}")
            have.add(f"{target}#{k}")

    def _undo_to(self, bodies_before: set):
        """Undo whole steps until the bodies are those of ``bodies_before`` again (a fallback's partial work)."""
        for _ in range(12):
            if set(self.bodies()) == bodies_before:
                return
            self._io({"c": "edit.undo", "p": {}}, lambda: self.s.execute("edit.undo"), mutating=True)
            if self.steps:
                self.steps.pop()

    def _paint(self) -> None:
        """each body's colour set in the design (SolidCraft's appearance.assign), as the renders show it: ``colors``
        ({body: "#rrggbb"}) first, then bought parts (inserted shapes, BOUGHT_PREFIXES) graphite, the rest
        BODY_COLOR - one call per colour. A design opened in SolidCraft looks as it renders."""
        if getattr(self, "_placed", None) and not getattr(self, "colors", None):
            return                                    # (an assembly shows its linked parts in their own colours: its
            #   save painted every occurrence the default white over them - Dec 9, the brackets white in SolidCraft)
        try:
            names = [b_ for b_ in self.bodies() if not str(b_).startswith("_")]
        except scraft.SolidCraftError:
            return
        own = dict(getattr(self, "colors", None) or {})
        bought = {r[0] for r in (getattr(self, "_inserted", None) or [])}
        groups = {}
        placed = bool(getattr(self, "_placed", None))
        for n in names:
            base = str(n).split("#")[0]
            c = own.get(n) or own.get(base)
            if c is None and placed:                  # (an assembly paints only what it names: the rest keep their
                continue                              #  linked part's own colours - a body it had no key for, a
                #   one-body part's renamed body, was painted the default white over its graphite, Dec 11)
            c = c or (BOUGHT_COLOR if base in bought or base.startswith(BOUGHT_PREFIXES) else BODY_COLOR)
            groups.setdefault(c, []).append(n)
        for c, bs in groups.items():
            try:
                self.run("appearance.assign", bodies=bs, **look(c))
            except scraft.SolidCraftError as e:      # (colour is no reason to lose a build: noted)
                self.notes.append({"paint": c, "error": str(e)[:160]})
        try:                                          # the harness's own helpers out of sight: each bought part's
            probes = [b_ for b_ in self.bodies() if "#probe" in str(b_)]   # placement tetrahedron (98 on
            if probes:                                #  the YAM arm: dots floating in the model, Dec 9) and the
                self.run("browser.visibility", visible=False, items=probes)   # sketches the features were drawn on
            self.run("browser.visibility", visible=False, folder="sketches")
        except scraft.SolidCraftError as e:
            self.notes.append({"hide": "probes / sketches", "error": str(e)[:160]})

    def fuse(self, target: str, *tools: str, feature=None) -> str:
        tools = [t for t in tools if t]
        bought = {r[0] for r in (getattr(self, "_inserted", None) or [])}
        fu = self.__dict__.setdefault("_fused", {})      # (made bodies fused into each part: a CAD designer adds
        fu[target] = fu.get(target, 0) + sum(1 for t in tools if t not in bought
                                             and t in self.__dict__.get("_prims", ()))   # (drawn primitives only: a
        #   loft or shell fused in is no habit - it cannot be a feature)
        if tools:
            self._verified(target, tools, "join", lambda: self._combine(target, tools, "join", feature))
        return target

    def pieces(self, target: str) -> list:
        """the target and the pieces an earlier cut split off it ("target#1", ...; not its "#probe")"""
        pat = re.compile(re.escape(target) + r"(#\d+)*$")
        return [b for b in self.bodies() if pat.match(b)] or [target]

    def cut(self, target: str, *tools: str, keep_tools: bool = False, feature=None) -> str:
        """A cut of the target and of every piece an earlier cut split off it (they are one part): before, a later
        cut reached only the first piece (found Nov 29: a band split in two by its third cut kept its second
        piece uncut by the next six)."""
        tools = [t for t in tools if t]
        if tools:
            ps = self.pieces(target)
            if len(ps) > 1:
                self.notes.append({"cut": target, "pieces": ps})
            for k, p in enumerate(ps):
                last = k == len(ps) - 1
                self._verified(p, tools, "cut", lambda p=p, last=last: self._combine(
                    p, tools, "cut", feature if last else None, keep_tools=keep_tools or not last))
        return target

    def intersect(self, target: str, *tools: str, feature=None) -> str:
        ps = self.pieces(target)
        if len(ps) > 1:
            self.notes.append({"intersect": target, "pieces": ps})
        for k, p in enumerate(ps):
            last = k == len(ps) - 1
            kw = {} if last else {"keep_tools": True}
            try:
                self._verified(p, tools, "intersect", lambda p=p, kw=kw: self.run(
                    "solid.combine", target=p, tools=list(tools), operation="intersect", name=feature if last else None,
                    **kw))
            except scraft.SolidCraftError as e:
                if len(ps) == 1:
                    raise
                self.remove(p)                     # (a piece the tools do not reach: nothing of it is left)
                self.notes.append({"intersect": target, "piece_removed": p, "why": str(e)[-160:]})
        return target

    def _verified(self, target: str, tools, op: str, do):
        """``do()`` (a boolean on ``target``); with ``self.verify``, the same boolean in OCCT on the bodies as
        SolidCraft had them, and SolidCraft's result's volume (OCCT measuring both) against OCCT's."""
        if not self.verify:
            return do()
        try:
            a = self.body_shape(target)
            ts = [self.body_shape(t) for t in tools]
        except Exception as e:                      # (a body STEP cannot carry: unverified, said so)
            self.verified.append({"target": target, "op": op, "ok": None, "why": f"export: {str(e)[:120]}"})
            return do()
        before = set(self.bodies())
        out = do()
        try:
            mine = [target] + [b for b in self.bodies() if b not in before and b.startswith(target + "#")]
            v_sc = sum(self.body_shape(b).volume for b in mine if b in self.bodies())
            ref = {"join": lambda: a.fuse(*ts), "cut": lambda: a.cut(*ts), "intersect": lambda: a.intersect(*ts)}[op]()
            v_oc = sum(x.volume for x in ref) if isinstance(ref, (list, tuple)) else ref.volume
            v_a = a.volume
        except Exception as e:
            self.verified.append({"target": target, "op": op, "ok": None, "why": f"OCCT: {str(e)[:120]}"})
            return out
        tol = max(1.0, 1e-3 * max(abs(v_a), abs(v_oc)))
        rec = {"target": target, "op": op, "tools": list(tools), "before_mm3": round(v_a, 2),
               "solidcraft_mm3": round(v_sc, 2), "occt_mm3": round(v_oc, 2), "ok": abs(v_sc - v_oc) <= tol}
        self.verified.append(rec)
        if not rec["ok"]:
            msg = (f"{op} on {target} by {list(tools)}: SolidCraft's result is {v_sc:.1f} mm3, OCCT's {v_oc:.1f} mm3 "
                   f"(from {v_a:.1f}): the kernels disagree past {tol:.1f} mm3")
            self.notes.append({"boolean_check": msg})
            if os.environ.get("SCDESIGN_VERIFY_BOOLEANS") == "strict":
                raise scraft.SolidCraftError(msg)
        return out

    def _expand(self, bodies) -> list:
        """names -> bodies, a part's "#" companions (its solids, its probe) included"""
        bodies = [bodies] if isinstance(bodies, str) else list(bodies)
        allb = self.bodies()
        out = []
        for n in bodies:
            out += [n] if n in allb and not any(b.startswith(n + "#") for b in allb) else \
                [b for b in allb if b == n or b.startswith(n + "#")]
        return list(dict.fromkeys(out)) or bodies

    def move(self, bodies, translate: Sequence[Num] = None, axis: Sequence[float] = None, angle: Num = None,
             origin: Sequence[Num] = None, copy: bool = False, body_name: Optional[str] = None, feature=None):
        """A Move feature. One driven by a pose parameter (a MOTION angle, a jaw's travel) belongs at the END of the
        timeline, after every bought part and every finished body: a parameter change recomputes each feature from
        the first one it touches to the last, so a pose move placed before the bought parts' imports and fillets
        had SolidCraft recompute 47 features (5.5 s) a pose where the four moves alone take well under a second."""
        bodies = self._expand(bodies) if not copy else ([bodies] if isinstance(bodies, str) else list(bodies))
        ang = (f"{float(angle)!r} deg" if isinstance(angle, (int, float)) else angle)
        r = self.run("solid.move", bodies=bodies, translate=_p3(translate) if translate is not None else None,
                     axis=[float(a) for a in axis] if axis is not None else None, angle=ang,
                     origin=_p3(origin) if origin is not None else None, copy=copy or None,
                     body_name=body_name, name=feature)
        if not copy:                                  # (what a copy of the body must undo: shape() twins)
            for b in bodies:
                self._moves.setdefault(b, []).append(("move", _p3(translate) if translate is not None else None,
                                                      axis, ang, origin))
        return r

    def transform(self, bodies, matrix: Sequence[Sequence[float]], copy: bool = False, body_name=None, feature=None):
        """A rigid 3x4 / 4x4 row-major matrix (numbers)."""
        bodies = self._expand(bodies) if not copy else ([bodies] if isinstance(bodies, str) else list(bodies))
        flat = [float(x) for row in matrix for x in row][:12]
        r = self.run("solid.move", bodies=bodies, matrix=flat, copy=copy or None, body_name=body_name, name=feature)
        if not copy:
            for b in bodies:
                self._moves.setdefault(b, []).append(("matrix", flat))
        return r

    def locate(self, bodies, origin: Sequence[float], x_dir: Sequence[float], z_dir: Sequence[float], copy=False,
               body_name=None):
        """Place bodies built in their own frame on a build123d-style Plane(origin, x_dir, z_dir) (numbers)."""
        x = _unit(x_dir)
        z = _unit(z_dir)
        y = _cross(z, x)
        m = [[x[0], y[0], z[0], float(origin[0])], [x[1], y[1], z[1], float(origin[1])],
             [x[2], y[2], z[2], float(origin[2])]]
        return self.transform(bodies, m, copy=copy, body_name=body_name)

    def group(self, name: str) -> list:
        """the bodies of a part: ``name`` itself, or the ``name#k`` bodies ``shape()`` made of a multi-solid part"""
        bs = self.bodies()
        return [b for b in bs if b == name or b.startswith(name + "#")]

    def copy(self, body: str, name: str) -> str:
        self.run("solid.move", bodies=[body], translate=[0.0, 0.0, 0.0], copy=True, body_name=name)
        return name

    def rename(self, body: str, name: str) -> str:
        """Features refer to bodies by name and look the names up again on every recompute: a body renamed to the
        name of a tool an earlier Combine used up makes that Combine join the body to itself ("a body cannot be
        combined with itself") when the design is opened. Such a name is refused."""
        for st in self.steps:
            if st["command"] == "solid.combine" and name in (st["params"].get("tools") or []):
                raise scraft.SolidCraftError(f"rename {body!r} -> {name!r}: an earlier Combine used up a body of that "
                                             f"name; features would find this one instead. Pick another name.")
        self.run("body.rename", body=body, name=name)
        if body in self._moves:
            self._moves[name] = self._moves.pop(body)
        self._inserted = [(name if r[0] == body else r[0], *r[1:]) for r in self._inserted]
        return name

    def remove(self, *bodies: str):
        self.run("solid.remove", bodies=list(bodies))
        self._inserted = [r for r in self._inserted if r[0] not in bodies]

    def mirror(self, bodies, plane, name: Optional[str] = None, combine: bool = False):
        bodies = [bodies] if isinstance(bodies, str) else list(bodies)
        r = self.run("solid.mirror", bodies=bodies, plane=plane, combine=combine or None)
        if combine:                                   # (a body that is no longer what shape() inserted)
            self._inserted = [x for x in self._inserted if x[0] not in bodies]
        made = (r or {}).get("created_bodies") or []
        if name and len(made) == 1:
            self.rename(made[0], name)
            return name
        return made

    def fillet(self, body: str, edges: Sequence[Sequence[float]], r: Num, tangent_chain: bool = True, feature=None):
        lim = getattr(self, "_eb_limit", None)         # (an edge search's attempt: SolidCraft has hung on one -
        if not lim or self.s is None or not hasattr(self.s, "time_limit"):   #  a whole round waited, Dec 9)
            return self.run("solid.fillet", body=body, edges=[[float(c) for c in e] for e in edges], radius=_v(r),
                            tangent_chain=tangent_chain, name=feature)
        try:
            with self.s.time_limit(lim):
                return self.run("solid.fillet", body=body, edges=[[float(c) for c in e] for e in edges],
                                radius=_v(r), tangent_chain=tangent_chain, name=feature)
        except scraft.SolidCraftError as e:
            if "not answering" not in str(e):
                raise
            scraft.stop_session(self.s)                # (it is still on that fillet: the next build starts afresh)
            raise SolidCraftHung(f"SolidCraft hung rounding {body!r} at r={r} on the edges near "
                                 f"{[tuple(round(c, 1) for c in e) for e in list(edges)[:3]]} (stopped after "
                                 f"{lim:g} s): leave those edges out of its edge_break (keep=...), or round them in a "
                                 f"smaller group") from None

    def safe_fillet(self, body: str, edges: Sequence[Sequence[float]], r: float, min_radius_ratio: float = 0.25,
                    tangent_chain: bool = True) -> dict:
        """pcad's ``safe_fillet`` on a SolidCraft body: a fillet that never kills the build. Tries ``r`` on every
        edge at once; an edge SolidCraft calls smooth (tangent to its neighbours: nothing to round) is dropped; an
        edge whose faces cannot take ``r`` (SolidCraft names it) goes to a second group, which gets 0.75 r, 0.5 r,
        0.25 r, then one edge at a time at the smallest radius: the edges that take the full radius keep it. A
        reduced or skipped round is recorded in ``notes`` (as pcad's FILLET_LOG), so a design does not come out boxy
        in silence. Returns {"asked", "got" (the smallest radius applied), "edges", "applied"}."""
        edges = [tuple(float(c) for c in e) for e in edges]
        if not edges or r <= 0:
            return {"asked": r, "got": 0.0, "edges": 0, "applied": 0}

        def named_edge(msg: str, what: str):
            m = re.search(what + r" at \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)", msg)
            return tuple(float(x) for x in m.groups()) if m else None

        def same(a, b):
            return max(abs(x - y) for x, y in zip(a, b)) <= 1e-3

        def attempt(es, rr, smaller):
            """the edges of ``es`` rounded at rr (smooth ones dropped, ones the faces refuse moved to ``smaller``)"""
            es = list(es)
            for _ in range(len(es) + 1):
                if not es:
                    return []
                try:
                    self.fillet(body, es, rr, tangent_chain=tangent_chain)
                    return es
                except scraft.SolidCraftError as e:
                    msg = str(e)
                    sm = named_edge(msg, "the edge") if "is smooth" in msg else None
                    if sm is not None:
                        es = [e_ for e_ in es if not same(e_, sm)]
                        continue
                    big = named_edge(msg, "at the edge") if "larger than the faces" in msg else None
                    if big is not None and any(same(e_, big) for e_ in es):
                        smaller += [e_ for e_ in es if same(e_, big)]
                        es = [e_ for e_ in es if not same(e_, big)]
                        continue
                    return []
            return []

        smaller: list = []
        done = attempt(edges, float(r), smaller)
        applied, got = len(done), float(r) if done else 0.0
        left = smaller if done else list(edges)
        rr = float(r)
        while left and rr > r * min_radius_ratio + 1e-9:
            rr *= 0.75 if rr > r * 0.5 else 0.66
            rr = max(rr, r * min_radius_ratio)
            more: list = []
            d2 = attempt(left, rr, more)
            if d2:
                applied += len(d2)
                got = rr
                left = more
        for e in left:                                    # last resort: one at a time at the smallest radius
            if attempt([e], r * min_radius_ratio, []):
                applied += 1
                got = r * min_radius_ratio
        rec = {"asked": r, "got": got, "edges": len(edges), "applied": applied}
        if applied < len(edges) or got < r - 1e-9:
            self.notes.append({"body": body, **rec})
        return rec

    def chamfer(self, body: str, edges, d: Num, feature=None):
        return self.run("solid.chamfer", body=body, edges=[[float(c) for c in e] for e in edges], distance=_v(d),
                        name=feature)

    # ---- the harness's finishing rule ---------------------------------------------------------------------------
    def blend_inside(self, body: str, r: float, min_len: float = 3.0) -> dict:
        """Round ``body``'s inside corners (form_check.concave_edges: where a boss stands on a plate, a beam enters a
        housing) at ``r``: all at once, else edge by edge, keeping those SolidCraft makes. Call before edge_break.
        Returns {"edges", "made"}. Dec 9: every link of the YAM copy had sharp inside corners; the outline check
        flagged them as kinks."""
        try:
            from form_check import concave_edges
        except ImportError:
            from .form_check import concave_edges
        rows = concave_edges(self.body_shape(body), min_len)
        picks = [list(r_["mid"]) for r_ in rows]
        if not picks:
            return {"edges": 0, "made": 0}
        try:
            self.fillet(body, picks, r)
            return {"edges": len(picks), "made": len(picks)}
        except scraft.SolidCraftError:
            made = 0
            for p_ in picks:
                try:
                    self.fillet(body, [p_], r)
                    made += 1
                except scraft.SolidCraftError:
                    pass
            if made < len(picks):
                self.notes.append({"body": body, "blend_inside": r, "edges": len(picks), "made": made})
            return {"edges": len(picks), "made": made}

    def heal_slivers(self, body: str, width: float = 0.3) -> int:
        """the faces under ``width`` mm wide that two near-coincident cuts leave (a 0.06 mm step along a channel's
        edge reads as a hairline across the part in every render): each deleted and its gap healed (SolidCraft's
        Delete Face), one at a time so a refusal keeps the rest. -> how many went."""
        pts = []
        for f in self.body_shape(body).faces():
            bb = f.bounding_box()
            span = max(bb.size.X, bb.size.Y, bb.size.Z)
            if (span > 2 * width and f.area / span < width) or f.area < 0.5:   # (or tiny: a 0.2 mm2 face OCCT cannot mesh)
                c = f.center()
                pts.append([c.X, c.Y, c.Z])
        done = 0
        for p in pts:
            try:
                self.run("face.delete", faces=[p], body=body)
                done += 1
            except scraft.SolidCraftError:
                pass
        return done

    def edge_break(self, body: str, size: float, keep: Optional[Callable[[dict], bool]] = None,
                   chamfer: bool = False, max_len: float = 0.0, budget_s: float = 30.0) -> dict:
        """``_edge_break_search``, remembered: the search is the slow part of a build (each fillet SolidCraft
        refuses costs it 1-20 s: 110 of a desk lamp's 150 s). The rounds it made (fillets and chamfers, their picks
        and sizes, in order) are kept on disk per body geometry, the edges asked for, the size, the kind and
        SolidCraft's version, so building the same body again replays them in one call each. A replay SolidCraft
        refuses (a picked edge no longer there) falls back to the search. In a journal replay of a body no edit
        reached, the whole call is replayed without reading the body (its edges' mesh and key: most of a late edit's
        rebuild).

        The call is queued and made when the body is next used (or the design saved): the searches of every queued
        body that is not remembered run at once, each in a SolidCraft process of its own (all the cores: a cold
        build's searches were 125 of its 143 s, one body after another), and their rounds are then replayed here in
        order (``SC_EB_PARALLEL=1``: not yet the default, see _flush_eb)."""
        self._eb_pending.append((body, size, keep, chamfer, max_len, budget_s))
        return {"body": body, "queued": True}

    def _edge_break_now(self, body, size, keep, chamfer, max_len, budget_s) -> dict:
        if self.j is not None:
            q = {"g": "edge_break", "v": EB_VERSION, "body": body, "size": float(size), "chamfer": bool(chamfer),
                 "max_len": float(max_len), "budget_s": float(budget_s), "keep": _code_sig(keep)}
            note = self.j.group(q, lambda: self._edge_break_memo(body, size, keep, chamfer, max_len, budget_s))
            if self.j.replayed_group and isinstance(note, dict) and note.get("left_sharp"):
                self.notes.append(note)
            return note
        return self._edge_break_memo(body, size, keep, chamfer, max_len, budget_s)

    def _need(self, params: dict):
        """make the queued edge_breaks of the bodies ``params`` name (all queued searches start then: the rest stay
        queued with their rounds already found)"""
        names = set()
        for v in params.values():
            for x in (v if isinstance(v, (list, tuple)) else [v]):
                if isinstance(x, str):
                    names.add(x)
        if names & {p[0] for p in self._eb_pending}:
            self._flush_eb(only=names)

    def _flush_eb(self, only=None):
        """make the queued edge_breaks (those of the bodies in ``only``, else all), after searching every queued
        body the memory does not hold at once"""
        if not self._eb_pending:
            return
        todo = [p for p in self._eb_pending if p[0] not in self._eb_searched]
        if len(todo) > 1 and os.environ.get("SC_EB_PARALLEL", "0") == "1":   # (off: a body brought into a worker's
            #   engine by STEP rounds worse there than in the design - the Microduck's head 0 of 19 edges, its thigh
            #   16 left sharp for 3 - and that was remembered; the worker needs the design's own body first)
            try:
                self._eb_prefetch(todo)
            except Exception as e:                  # noqa: BLE001  (the searches then run here, one by one)
                if os.environ.get("SCDESIGN_DEBUG"):
                    print(f"edge_break prefetch: {type(e).__name__}: {e}", file=sys.stderr)
            self._eb_searched |= {p[0] for p in todo}
        now = [p for p in self._eb_pending if only is None or p[0] in only]
        self._eb_pending = [p for p in self._eb_pending if not (only is None or p[0] in only)]
        for args in now:
            self._eb_searched.discard(args[0])
            t1 = time.time()
            self._edge_break_now(*args)
            if os.environ.get("SCDESIGN_DEBUG"):
                print(f"edge_break made {args[0]}: {time.time() - t1:.1f} s", file=sys.stderr)

    def _eb_prefetch(self, pend):
        """the searches of the queued bodies the memory does not hold, at once in worker processes; their rounds
        stored in the memory (so the calls made next replay them). Only on an engine that holds the design as built
        so far (no journal, or one running for real): a replay's engine still holds the last build's design."""
        if self.j is not None and not self.j.live:
            return
        try:
            from form_check import outer_edges
        except ImportError:
            from .form_check import outer_edges
        jobs = []
        for body, size, keep, chamfer, max_len, budget_s in pend:
            fd, path = tempfile.mkstemp(suffix=".step", prefix="scd_eb_")
            os.close(fd)
            self.s.export(path, format="step", bodies=[body])
            solid0 = scraft._load_step(path)
            rows0, skip = [], []
            for r in (outer_edges(solid0) or []):
                if not r["sharp"] or (max_len > 0 and r["length"] > max_len):
                    continue
                e = r["edge"]
                p0, p1, pm = e.position_at(0), e.position_at(1), e.position_at(0.5)
                row = {"edge": e, "length": r["length"], "mid": (pm.X, pm.Y, pm.Z), "start": (p0.X, p0.Y, p0.Z),
                       "end": (p1.X, p1.Y, p1.Z)}
                if keep is not None and keep(row):
                    skip.append(row["mid"])
                else:
                    rows0.append(r)
            off = _corner(solid0)
            key = _edge_break_key(solid0, rows0, size, chamfer, (max_len, "rel"), off)
            if not key or _EB_MEMO.get(key):
                os.unlink(path)
                continue
            jobs.append((key, (path, body, float(size), bool(chamfer), float(max_len), float(budget_s), skip, off)))
        if os.environ.get("SCDESIGN_DEBUG"):
            print(f"edge_break prefetch: {len(pend)} queued, {len(jobs)} not remembered", file=sys.stderr)
        if len(jobs) < 2:                            # (one search: here, as before)
            for _, a in jobs:
                os.unlink(a[0])
            return
        import multiprocessing as mp
        from concurrent.futures import ProcessPoolExecutor
        n = min(len(jobs), int(os.environ.get("SC_JOBS", "0")) or (os.cpu_count() or 2))
        t0 = time.time()
        try:
            with ProcessPoolExecutor(max_workers=n, mp_context=mp.get_context("spawn")) as ex:
                for (key, _), got in zip(jobs, ex.map(_eb_search_job, [a for _, a in jobs])):
                    if got:
                        _EB_MEMO.put(key, got)
            if os.environ.get("SCDESIGN_DEBUG"):
                print(f"edge_break prefetch: {len(jobs)} searches on {n} processes: {time.time() - t0:.1f} s "
                      f"({sum(1 for k, _ in jobs if _EB_MEMO.get(k))} found)", file=sys.stderr)
        finally:
            for _, a in jobs:
                try:
                    os.unlink(a[0])
                except OSError:
                    pass

    def _edge_break_memo(self, body, size, keep, chamfer, max_len, budget_s) -> dict:
        try:
            from form_check import outer_edges
        except ImportError:
            from .form_check import outer_edges
        key = None
        try:
            solid0 = self.body_shape(body)
            rows0 = []
            for r in (outer_edges(solid0) or []):     # the edges the search will be asked to round (keep, max_len)
                if not r["sharp"] or (max_len > 0 and r["length"] > max_len):
                    continue
                e = r["edge"]
                p0, p1, pm = e.position_at(0), e.position_at(1), e.position_at(0.5)
                row = {"edge": e, "length": r["length"], "mid": (pm.X, pm.Y, pm.Z), "start": (p0.X, p0.Y, p0.Z),
                       "end": (p1.X, p1.Y, p1.Z)}
                if keep is None or not keep(row):
                    rows0.append(r)
            off = _corner(solid0)                       # (where the body sits: the memory is kept relative to it, so a
            key = _edge_break_key(solid0, rows0, size, chamfer, (max_len, "rel"), off)   # body moved by a layout
        except Exception:                              # noqa: BLE001      edit gets the same rounds, moved)
            key, off = None, (0.0, 0.0, 0.0)
        near_key = None
        if key and os.environ.get("SC_EB_NEAR", "1") != "0":
            near_key = "near:" + hashlib.sha256(json.dumps(
                [str(self.target), body, size, chamfer, max_len]).encode()).hexdigest()[:24]
        memo = _EB_MEMO.get(key) if key and not os.environ.get("SC_EB_COLD") else None   # (SC_EB_COLD=1: search
        if memo:                                       #  afresh - to time the search itself; a build never sets it)
            n0 = len(self.steps)
            try:
                for kind, picks, r, *kw in memo["calls"]:   # (kw: the call's options, tangent_chain=False...)
                    getattr(self, kind)(body, [tuple(c + o for c, o in zip(p, off)) for p in picks], r,
                                        **(kw[0] if kw else {}))
                note = dict(memo["note"])
                if note.get("left_sharp"):
                    self.notes.append(note)
                if near_key and _EB_MEMO.get(near_key) != memo:   # (the last shape this body had: what the near memo maps from)
                    _EB_MEMO.put(near_key, memo)
                return note
            except (scraft.SolidCraftError, KeyError, TypeError, ValueError):
                if len(self.steps) > n0:               # (rounds already made stay; the search finds the rest)
                    pass
        calls: list = []
        f0, c0 = self.fillet, self.chamfer
        # the near memo: the same body of the same design rounded last time on a slightly different shape (a
        # dimension edited): its rounds replayed with each remembered edge moved to the nearest edge of this shape;
        # the search below then finds only what is still sharp (a bill's tip moved 1 mm searched 25 SolidCraft
        # fillets, 24 s; Dec 8)
        if near_key:
            near = _EB_MEMO.get(near_key)
            if near:
                for kind, picks, r, *kw in near["calls"]:
                    moved = []
                    for p in picks:
                        q = tuple(c + o for c, o in zip(p, off))
                        best = min(rows0, key=lambda rw: rw["edge"].distance_to(q), default=None) if rows0 else None
                        if best is None or best["edge"].distance_to(q) > 2.0:
                            break
                        m = best["edge"].position_at(0.5)
                        moved.append((m.X, m.Y, m.Z))
                    if len(moved) != len(picks):
                        continue
                    try:
                        getattr(self, kind)(body, moved, r, **(kw[0] if kw else {}))
                    except scraft.SolidCraftError:
                        continue                        # (that group did not take here: the search tries it)
                    calls.append((kind, [[float(c) - o for c, o in zip(p, off)] for p in moved], r,
                                  kw[0] if kw else {}))
                prev = near.get("note") or {}
                if calls and prev:                      # (as many left sharp as last time: those are the edges the
                    try:                                #  search could not round then - not searched again)
                        sharp = 0
                        for rw in (outer_edges(self.body_shape(body)) or []):
                            if not rw["sharp"] or (max_len > 0 and rw["length"] > max_len):
                                continue
                            e = rw["edge"]
                            p0, p1, pm = e.position_at(0), e.position_at(1), e.position_at(0.5)
                            row = {"edge": e, "length": rw["length"], "mid": (pm.X, pm.Y, pm.Z),
                                   "start": (p0.X, p0.Y, p0.Z), "end": (p1.X, p1.Y, p1.Z)}
                            sharp += keep is None or not keep(row)
                        if sharp <= int(prev.get("left_sharp", 0)):
                            note = dict(prev, edges=len(rows0), applied=len(rows0) - sharp, left_sharp=sharp)
                            if sharp:
                                self.notes.append(note)
                            _EB_MEMO.put(key, {"calls": calls, "note": note})
                            return note
                    except Exception:                   # noqa: BLE001  (count failed: search as before)
                        pass

        def rec(kind, fn):
            def call(b, edges, r, *a, **k):
                out = fn(b, edges, r, *a, **k)
                if b == body:                          # (with its options: a tangent_chain=False round replayed
                    calls.append((kind, [[float(c) - o for c, o in zip(p, off)] for p in edges], r, dict(k)))
                    #   as a chained one was refused, and every rebuild searched that body again: 30 s each, Dec 7)
                return out
            return call
        self.fillet, self.chamfer = rec("fillet", f0), rec("chamfer", c0)
        try:
            self._eb_limit = float(os.environ.get("SC_EB_CALL_S", "120"))   # (a hang ran 28 min; a busy machine
            #   doing an ordinary fillet took over 25 s)
            try:
                note = self._edge_break_search(body, size, keep, chamfer, max_len, budget_s)
            finally:
                self._eb_limit = None
        finally:
            del self.fillet, self.chamfer               # (the instance attributes go: the class methods again)
        if near_key:
            _EB_MEMO.put(near_key, {"calls": calls, "note": note})
        if key:                                        # (a search its time budget cut short is remembered too: the
            _EB_MEMO.put(key, {"calls": calls, "note": note})   # same body then gets the same rounds on every rebuild,
        #                                                   in seconds, however busy the machine is the next time)
        return note

    def _edge_break_search(self, body: str, size: float, keep: Optional[Callable[[dict], bool]] = None,
                           chamfer: bool = False, max_len: float = 0.0, budget_s: float = 30.0) -> dict:
        """pcad.edge_break on a SolidCraft body: the same edges (the exposed convex outer edges whose faces turn
        >= 60 deg, found by the harness's ``form_check.outer_edges`` on the body as SolidCraft built it), rounded
        in SolidCraft as one Fillet feature (editable: its radius, its edges). ``keep(edge)`` -> True leaves an edge
        sharp; ``edge`` is {"mid", "start", "end", "length", "edge" (build123d)}. When the whole set will not take
        the size at once, chains that will are found by halving, then the rest at half the size, as pcad does."""
        if self.j is not None:                        # (one journal entry: a replay skips the edge search and the
            q = {"eb": body, "v": EB_VERSION, "size": float(size), "chamfer": bool(chamfer), "max_len": float(max_len),
                 "budget_s": float(budget_s), "keep": _code_sig(keep)}   #  fillet calls it made, when the body and
            return self.j.span(q, lambda: self._edge_break(body, size, keep, chamfer, max_len, budget_s))  # the rule
        return self._edge_break(body, size, keep, chamfer, max_len, budget_s)                          # are as before)

    def _edge_break(self, body, size, keep, chamfer, max_len, budget_s) -> dict:
        try:
            from form_check import outer_edges
        except ImportError:
            from .form_check import outer_edges

        def candidates(solid):
            """the body's sharp outer edges that ``keep`` and ``max_len`` leave to round, as it is now, each with
            ``picks``: the mid points of SolidCraft's own edges that lie on it. SolidCraft resolves a pick to the
            nearest of ITS edges, and its body is not split as the OCCT copy is (a face left in two along a seam):
            a pick at the OCCT edge's mid point landed on a neighbouring smooth seam ("the edge is smooth"), and
            13 of a gripper jaw's 37 edges stayed raw (Dec 5)."""
            from build123d import Vector as _V
            try:
                sc_edges = self.edges(body) or []
            except scraft.SolidCraftError:
                sc_edges = []
            out = []
            for r in (outer_edges(solid) or []):
                if not r["sharp"] or (max_len > 0 and r["length"] > max_len):
                    continue
                e = r["edge"]
                p0, p1, pm = e.position_at(0), e.position_at(1), e.position_at(0.5)
                row = {"edge": e, "length": r["length"], "mid": (pm.X, pm.Y, pm.Z), "start": (p0.X, p0.Y, p0.Z),
                       "end": (p1.X, p1.Y, p1.Z)}
                if keep is not None and keep(row):
                    continue
                picks = []
                for se in sc_edges:                # SolidCraft's edges on this one (all of it, or its pieces)
                    m = se.get("mid")
                    if m and float(se.get("length") or 0) <= r["length"] + 0.05:
                        try:
                            if e.distance_to(_V(*m)) < 0.02:
                                picks.append(tuple(map(float, m)))
                        except Exception:
                            pass
                row["picks"] = picks or [row["mid"]]
                out.append(row)
            return out

        solid = self.body_shape(body)
        rows = candidates(solid)
        if not rows or size <= 0:
            return {"edges": 0, "applied": 0}
        do = self.chamfer if chamfer else self.fillet
        t0 = time.time()                           # ``budget_s``: a SolidCraft fillet that fails takes 5-20 s to
        #   say so (SMLib tries hard), and a body it will not round at all ran 82 s of refusals (Dec 5): past the
        #   budget the rest is left sharp and noted

        err = [None]

        def attempt(es, r, chain=True):
            if time.time() - t0 > budget_s:
                return False
            try:
                pts = [p for e in es for p in e.get("picks") or [e["mid"]]]
                if chamfer or chain:
                    do(body, pts, r)
                else:                              # (SolidCraft refuses a tangent chain that runs into a wall, a
                    do(body, pts, r, tangent_chain=False)   # beam's rim ending on a fork's arm: the edge alone rounds)
                return True
            except scraft.SolidCraftError as e:
                err[0] = str(e)
                if chain and not chamfer and "tangent_chain" in err[0] and time.time() - t0 <= budget_s:
                    try:                               # (SolidCraft's refusal names its own remedy - the tangent chain
                        do(body, pts, r, tangent_chain=False)   # ran into a wall: retry this set at once with it off,
                        return True                    #  where the search moved on and spent 6-10 s a refusal; a wrist
                    except scraft.SolidCraftError as e2:   #  bracket rounded 4 of 18 edges in 37 s - Dec 10)
                        err[0] = str(e2)
                return False

        # OCCT first (milliseconds): when it will not round the whole set, SolidCraft is not asked for it either -
        # each refusal costs SolidCraft 5-20 s, 96 % of a leg's rounding time (Dec 7); the groups OCCT takes are
        # found by halving below and asked of SolidCraft one by one
        def occt_all(es, rr):
            def probe():
                o = (solid.chamfer if chamfer else solid.fillet)(rr, [e["edge"] for e in es])
                return o is not None and o.is_valid
            return _survives(probe)
        whole_ok = os.environ.get("SC_EB_OCCT_FIRST", "1") == "0" or occt_all(rows, size)
        if whole_ok and attempt(rows, size):
            return {"edges": len(rows), "applied": len(rows), "size": size}
        if whole_ok:                                   # (OCCT rounds it all, SolidCraft would not: the whole set at
            for f_ in (0.5, 0.25):                      #  a smaller size first - every edge the same smaller round
                if size * f_ >= 0.75 and attempt(rows, size * f_):   # reads finished; some rounded and some
                    self.notes.append({"body": body, "asked": size, "edge_break_all_at": size * f_,   # sharp leaves
                                       "edges": len(rows)})                                            # half-rounded
                    return {"edges": len(rows), "applied": len(rows), "size": size * f_}               # corners)
        if not whole_ok and os.environ.get("SC_EB_GREEDY", "1") != "0":
            # the largest set OCCT rounds at this size (milliseconds a probe, longest edges first), asked of
            # SolidCraft in one call; what is left at half the size, then a quarter - every edge rounded at the most
            # it takes, none left sharp because SolidCraft's 5-20 s refusals ran out the budget (Dec 9: the YAM
            # wrist 19 of 23 edges sharp, link3 11 of 12 - half-rounded corners, a round stopping dead)
            good = []
            for e in sorted(rows, key=lambda e_: -e_["length"]):
                if time.time() - t0 > budget_s / 2:  # (bounded: one OCCT probe an edge ran past 5 min on a
                    break                             #  many-edged body - Dec 10)
                if occt_all(good + [e], size):
                    good.append(e)
            if good and attempt(good, size):
                note = {"edges": len(rows), "applied": len(good), "size": size}
                if len(good) < len(rows) and size / 2 >= 0.75:
                    sub = self._edge_break(body, size / 2, keep, chamfer, max_len, budget_s)
                    note["applied"] += int(sub.get("applied") or 0)
                    note["then"] = sub
                left = len(rows) - note["applied"]
                if left > 0:
                    note.update({"left_sharp": left, "body": body, "asked": size})
                    self.notes.append(dict(note))
                return note

        def halve(es, r, ok, budget):
            """the largest groups of ``es`` that take ``r`` under ``ok``, by halving; the rest"""
            groups, rest, stack = [], [], [es]
            while stack and budget > 0:
                g = stack.pop()
                budget -= 1
                if ok(g, r):
                    groups.append(g)
                elif len(g) > 1:
                    stack += [g[len(g) // 2:], g[:len(g) // 2]]
                else:
                    rest += g
            return groups, rest + [e for g in stack for e in g]

        # The whole set refused: edge by edge, each picked again from the body AS IT IS NOW (a fillet trims the
        # edges beside it, and a pick at a stale mid point lands on the new fillet's own smooth edge: "the edge is
        # smooth" refusals, Dec 5), each first tried on the OCCT copy (milliseconds) so SolidCraft is only asked for
        # rounds that can exist. A refused single costs SolidCraft about 2 s, a refused group of 18 edges 22 s: the
        # old halving spent 100 s of a 113 s design build refusing groups on one gripper jaw.
        n0, applied = len(rows), 0
        # First, one call per bad edge: SolidCraft's refusal names where it failed ("... narrows to a point at
        # (x, y, z) ..."): drop the edge nearest that point and ask for the rest again. A desk lamp's head yoke
        # (30 edges, 4 that will not round) took 5 calls this way; edge by edge it ran out of its budget at 9.
        group = list(rows)
        for _ in range(min(24, len(rows))):
            if len(group) < 2 or time.time() - t0 > budget_s:
                break
            t1 = time.time()
            try:                                   # (each edge by its mid point: the place SolidCraft names is
                do(body, [e["mid"] for e in group], size)   # then on an edge asked for; the per-edge passes below
                applied += len(group)              #  pick SolidCraft's own edges)
                break
            except scraft.SolidCraftError as ex:
                if not whole_ok and time.time() - t1 > 3.0:
                    break                          # (a set OCCT will not round either, and SolidCraft slow to say
                    #                                no: 10 s a refusal on the QDD-like thigh; the halving below)
                m = re.search(r"at \((-?[\d.]+),\s*(-?[\d.]+),\s*(-?[\d.]+)\)", str(ex))
                if not m:
                    if os.environ.get("SCDESIGN_DEBUG"):
                        print(f"edge_break {body}: no place named: {str(ex)[:400]}", file=sys.stderr)
                    break                          # (no place named: the searches below)
                at = tuple(float(v) for v in m.groups())
                def near(e):                       # the row's own points and SolidCraft's edges on it (its picks:
                    pts = [e["mid"], e["start"], e["end"], *(e.get("picks") or [])]   # the place named is one)
                    return min(math.dist(at, q) for q in pts)
                worst = min(group, key=near)
                if near(worst) > 1.0:
                    break                          # (the place is on no edge asked for: the searches below)
                if os.environ.get("SCDESIGN_DEBUG"):
                    print(f"edge_break {body}: {len(group)} refused at {at}: drop {tuple(round(c, 1) for c in worst['mid'])}",
                          file=sys.stderr)
                group = [e for e in group if e is not worst]
        refused: list = []                         # (size, mid) of edges not to ask again at that size
        for r in (size, size * 0.5):
            # what neither kernel rounds alone often rounds together (a face's whole border loop, a chain of
            # tangent edges, a rim that needs both its sides): the groups OCCT takes, found by halving on the OCCT
            # copy, each then asked of SolidCraft once (a jaw's inner-face loop, Dec 5)
            if time.time() - t0 < budget_s:
                solid = self.body_shape(body)
                rest = candidates(solid)

                def occt_ok(es, rr, sol=solid):
                    def probe():
                        o = (sol.chamfer if chamfer else sol.fillet)(rr, [e["edge"] for e in es])
                        return o is not None and o.is_valid
                    return _survives(probe)

                for grp in (_loops(rest) + [rest] if len(rest) > 1 else []):
                    if time.time() - t0 >= budget_s:
                        break
                    groups, _ = halve(grp, r, occt_ok, 32)
                    for g in groups:
                        if len(g) > 1 and attempt(g, r):
                            applied += len(g)
            progress = True
            while progress and time.time() - t0 < budget_s:
                progress = False
                solid = self.body_shape(body)
                for e in candidates(solid):
                    if any(fr == r and math.dist(e["mid"], fm) < 0.5 for fr, fm in refused):
                        continue
                    def probe(e=e, solid=solid):
                        o = (solid.chamfer if chamfer else solid.fillet)(r, [e["edge"]])
                        return o is not None and o.is_valid
                    occt = _survives(probe)
                    if occt and (attempt([e], r) or (not chamfer and attempt([e], r, chain=False))):
                        applied += 1
                        progress = True
                        break                      # the body changed: pick again from it
                    refused.append((r, e["mid"]))
        chamfered = 0
        if not chamfer:                            # SolidCraft's fillet (SMLib) refuses some edges OCCT rounds
            refused_c: list = []                   # (a rim beside a pocket, the end of a sketch arc): a 45 deg
            progress = True                        # break of the same size there, edge by edge, not left raw
            while progress and time.time() - t0 < budget_s:
                progress = False
                sol_c = self.body_shape(body)
                for e in candidates(sol_c):
                    if any(math.dist(e["mid"], fm) < 0.5 for fm in refused_c):
                        continue
                    if os.environ.get("SC_EB_OCCT_FIRST", "1") != "0":
                        def probe(e=e, sol_c=sol_c):          # (OCCT first, as above)
                            oc = sol_c.chamfer(size * 0.5, [e["edge"]])
                            return oc is not None and oc.is_valid
                        oc_ok = _survives(probe)
                        if not oc_ok:
                            refused_c.append(e["mid"])
                            continue
                    try:
                        self.chamfer(body, e["picks"], size * 0.5)
                    except scraft.SolidCraftError:
                        refused_c.append(e["mid"])
                        continue
                    if not _meshes_closed(self.body_shape(body)):   # a break that leaves the body unmeshable (a
                        #                                              sliver where it meets a rounded rim) costs
                        self._io({"c": "edit.undo", "p": {}}, lambda: self.s.execute("edit.undo"), mutating=True)
                        if self.steps:                               # every collision check its fast path: the
                            self.steps.pop()                         # desk arm's turret, Dec 5. The edge stays
                        refused_c.append(e["mid"])                   # sharp instead, and is noted
                        continue
                    chamfered += 1
                    progress = True
                    break
        left = candidates(self.body_shape(body))
        note = {"body": body, "asked": size, "edges": n0, "applied": applied, "left_sharp": len(left)}
        if chamfered:
            note["chamfered"] = chamfered
        if time.time() - t0 > budget_s:
            note["note"] = f"stopped after {budget_s:g} s of refused fillets; the rest is left sharp"
        if left:
            self.notes.append(note)
        return note

    # ---- reading back -------------------------------------------------------------------------------------------
    def _refuse_monolithic(self, path):
        """A design holding more than MONOLITHIC_MAX made parts (bought ones aside) must be an assembly of linked
        parts (``scdesign.assembly`` / ``linked`` + ``place``): one design rebuilds every part on any edit (Dec 9: the
        YAM arm, 13 made parts, 22-74 s a round, after the instructions had said "assembly" three times - so it is
        refused here, not asked for). ``SC_MONOLITHIC=1`` lets a test or a one-off through."""
        if self._placed or os.environ.get("SC_MONOLITHIC") == "1" or getattr(self, "allow_monolithic", None):
            return
        made = sorted({n.split("#")[0] for n in self.bodies() if not n.startswith("_")} - set(self.exact)
                      - self.__dict__.get("bought", set()))
        if len(made) > self.MONOLITHIC_MAX:
            raise ValueError(
                f"{Path(path).name}: {len(made)} made parts in one design ({', '.join(made[:8])}"
                f"{' ...' if len(made) > 8 else ''}). Build it as linked parts: scdesign.assembly(out_path, build_part, "
                f"names) - each part its own design, built in parallel, an edit rebuilding only its part (a round in "
                f"seconds, not a whole rebuild). One design may hold at most {self.MONOLITHIC_MAX} made parts.")

    def bodies(self) -> list:
        return list(self._io({"b": 1}, lambda: [b["name"] for b in (
            self.s.call("inspect_design", measure=False, sketches=False).get("bodies") or [])]))

    def measure(self, body: Optional[str] = None) -> dict:
        if self._eb_pending:                           # (one body measured: only its own queued rounds - a loft's
            self._flush_eb(only=[body] if body else None)   # check ran every other body's, early, Dec 8)
        m = self._io({"m": body}, lambda: self.s.measure(summary=False) if body is None else self.s.measure(body=body))
        return {b["name"]: b for b in (m.get("bodies") or [])}

    def edges(self, body: str) -> list:
        if self._eb_pending:
            self._need({"body": body})
        got = self._io({"e": body}, lambda: self.s.execute("model.edges", body=body))
        return got.get("edges", []) if isinstance(got, dict) else got

    def body_shape(self, body: str):
        """The body as SolidCraft has it now, as a build123d Solid (through STEP)."""
        if self._eb_pending:
            self._need({"body": body})
        if self.j is not None:                        # (the STEP kept in the journal: a replay reads it back)
            path = self._io({"s": body}, lambda: self.j.export_step(body))
            return scraft._load_step(path)
        fd, path = tempfile.mkstemp(suffix=".step", prefix="scd_")
        os.close(fd)
        try:
            self.s.export(path, format="step", bodies=[body])
            return scraft._load_step(path)
        finally:
            os.unlink(path)

    # ---- linked parts: a part in a design file of its own, placed in this one (an assembly) ---------------------------
    def linked(self, name: str, build: Callable, **kw) -> str:
        """A part built in a design of its own (``build(sub_design, **kw)``), saved beside this design
        (``<design>.sc.parts/linked/<name>.sc``) and returned as its path, for ``place``. It has its own warm server
        and journal: an edit to one part's build re-runs that part's steps only, never the rest of the robot's (one
        design's history re-runs everything after the step edited: a foot edit re-ran the QDD's other legs). An
        unchanged part is replayed and not saved again."""
        base = self.target or Path(tempfile.mkdtemp(prefix="scd_link_")) / "design.sc"
        path = scraft.sidecar(base) / "linked" / f"{name}.sc"
        path.parent.mkdir(parents=True, exist_ok=True)
        with Design(target=path, log=self.log) as sub:
            build(sub, **kw)
            sub.save(path)
            self.notes += [n for n in sub.notes if n not in self.notes]
            self.meta.update(sub.meta)                # (bought parts' labels, colours: kept beside the assembly,
            self.exact.update(sub.exact)              #  where scraft.parts reads them)
            self.own.update(sub.own)
        return str(path)

    SCREW_LENGTHS = (4, 5, 6, 8, 10, 12, 16, 20, 25, 30)

    def bolt_circle(self, body: str, face: Sequence[float], axis: str, pcd_r: float, count: int, size: str = "M2.5",
                    grip: float = 6.0, phase_deg: float = 0.0, engage: float = 4.0, flush: bool = False,
                    name: Optional[str] = None) -> list:
        """``bolts`` at ``count`` points of a circle of radius ``pcd_r`` about the axis through ``face``"""
        import numpy as np
        i = "xyz".index(axis[-1].lower())
        u, v = np.roll(np.eye(3), 1, 0)[i], np.roll(np.eye(3), 2, 0)[i]
        pts = [tuple(np.array(face, float) + pcd_r * (math.cos(math.radians(phase_deg + 360.0 * k / count)) * u
                                                       + math.sin(math.radians(phase_deg + 360.0 * k / count)) * v))
               for k in range(count)]
        return self.bolts(body, pts, axis, size, grip, engage, flush, name)

    def bolts(self, body: str, points: Sequence[Sequence[float]], axis: str, size: str = "M2.5", grip: float = 6.0,
              engage: float = 4.0, flush: bool = False, name: Optional[str] = None) -> list:
        """Screws through ``body`` into the part behind ``face`` (a motor's output flange or its back face: tapped):
        ``count`` x ``size`` on a circle of radius ``pcd_r`` about the axis through ``face``; ``axis`` ("+x", "-y" ...)
        points from the tapped part out through ``body``, whose outer face is ``grip`` away. A stock length engaging
        ``engage``; the head on the outer face, or counterbored into ``body`` when it is thicker than a stock screw
        reaches or ``flush`` (a head under another part). Cuts the clearance holes and counterbores, draws the screws
        (pcad's, bought) and returns their names. Dec 9: every join of two arms said "screws (not modelled)" - the
        screws a person looks for to believe a design is real were missing."""
        from pcad import socket_head_screw, clearance_hole_d
        import numpy as np
        from build123d import Location
        sign = -1.0 if axis[0] == "-" else 1.0
        i = "xyz".index(axis[-1].lower())
        n = np.zeros(3)
        n[i] = sign
        d_nom = float(size[1:])
        head_h, head_d = d_nom, 1.5 * d_nom + 0.5
        want = grip + engage
        if flush or want > max(self.SCREW_LENGTHS):
            L = next((x for x in self.SCREW_LENGTHS if x >= engage + head_h + 2.0), 8) if flush else 12
            seat = L - engage                         # (the head's seat, from the face: counterbored to it)
        else:
            L = next(x for x in self.SCREW_LENGTHS if x >= want)
            seat = grip
        if flush:                                     # (a head under another part: sunk below the face)
            if seat > grip - head_h - 0.3:            # (sunk deeper than its length was picked for: the shortest that
                seat = grip - head_h - 0.3             #  still engages - an 8 ran 4.8 into a 3 mm flange, Dec 22)
                L = next((x for x in self.SCREW_LENGTHS if x >= seat + engage - 1e-6), L)
        name = name or f"screw_{body}"
        ax_l = axis[-1].upper()
        names, tools = [], []
        z = np.array([0.0, 0.0, 1.0])
        rax = np.cross(z, n)
        ang = float(np.degrees(np.arctan2(np.linalg.norm(rax), np.dot(z, n))))
        rot = Location((0, 0, 0), tuple(rax) if np.linalg.norm(rax) > 1e-9 else (1, 0, 0), ang)
        screw = socket_head_screw(size, L, thread="cosmetic")
        for k, p_ in enumerate(points):
            c = np.array(p_, float)
            b0 = c - n * 0.5 if sign > 0 else c + n * (grip + 1.0)   # (d.cylinder runs +axis from its base)
            tools.append(self.cylinder(None, clearance_hole_d(size) / 2, grip + 1.5, tuple(b0), ax_l))
            if seat < grip - 1e-6:
                cb = c + n * seat
                cb0 = cb if sign > 0 else cb - n * (grip - seat + 1.0)
                tools.append(self.cylinder(None, head_d / 2 + 0.3, grip - seat + 1.0, tuple(cb0), ax_l))
            nm = f"{name}_{k}"
            self.shape(nm, Location(tuple(c + n * seat)) * rot * screw)
            names.append(nm)
        self.cut(body, *tools)
        return names

    def pivot_pin(self, name: str, face: Sequence[float], axis: str, tine0: float, tine_t: float, tine: str = None,
                  link: str = None, lip: float = 1.5, sunk: float = 3.0, thread: float = 10.0) -> Optional[str]:
        """The far side of a joint held both sides, as it can be ASSEMBLED: a 6800 bearing dropped into the bracket's
        tine from OUTSIDE (against a lip) on a shoulder pin that threads M6 into the link, its head flush over the
        bearing. ``face``: the link's face on the joint's axis; ``axis`` ("+y") outward; the tine from ``tine0`` to
        ``tine0 + tine_t`` past the face. In the tine's part give ``tine`` (its seat cut, the bearing and the pin
        drawn), in the link's part ``link`` (the pin's seat and thread). Why: a stub shaft made in one piece with the
        link sat inside a one-piece bracket - every joint of the bimanual, signed, none could be put together
        (Dec 22) - and its bearing and shaft end showed bare."""
        from pcad import ball_bearing
        from build123d import Cylinder, RegularPolygon, extrude, Pos, Location, Align
        import numpy as np
        sign = -1.0 if axis[0] == "-" else 1.0
        i = "xyz".index(axis[-1].lower())
        n = np.zeros(3)
        n[i] = sign
        ax_l = axis[-1].upper()

        def cyl(r, a, b, body):
            p = np.array(face, float) + n * (a if sign > 0 else b)
            self.cylinder(None, r, b - a, tuple(p), ax_l, into=body, op="cut")
        if link:
            cyl(5.05, -sunk, 1.0, link)
            cyl(2.55, -sunk - thread, 0.0, link)
        if not tine:
            return None
        b0 = tine0 + lip
        h0, h1 = b0 + 5.2, tine0 + tine_t - 0.2
        if h1 - h0 < 1.5:
            raise ValueError(f"pivot_pin {name}: the tine ({tine_t}) leaves {h1 - h0:.1f} for the pin's head - "
                             "lip + 5 (6800) + 0.4 + 1.5 at least")
        cyl(7.6, tine0 - 1.0, tine0 + tine_t, tine)
        cyl(9.5, b0, tine0 + tine_t + 1.0, tine)
        z = np.array([0.0, 0.0, 1.0])
        rax = np.cross(z, n)
        ang = float(np.degrees(np.arctan2(np.linalg.norm(rax), np.dot(z, n))))
        loc = Location(tuple(float(v) for v in face), tuple(rax) if np.linalg.norm(rax) > 1e-9 else (1, 0, 0), ang)
        up = (Align.CENTER, Align.CENTER, Align.MIN)

        def c(r, a, b):
            return Pos(0, 0, a) * Cylinder(r, b - a, align=up)
        pin = c(2.5, -sunk - thread + 1.0, -sunk + 0.5) + c(5.0, -sunk, h0 + 0.5) + c(6.6, 0.0, b0) + c(9.3, h0, h1)
        dp = min(3.0, h1 - h0 - 0.6)
        pin -= Pos(0, 0, h1 - dp) * extrude(RegularPolygon(2.5, 6, major_radius=False), dp + 1.0)   # (a 5 mm hex)
        self.shape(f"brg_{name}", loc * Pos(0, 0, b0) * ball_bearing("6800"))
        return self.shape(f"pin_{name}", loc * pin, probe=False)

    def place(self, path, name: str, translate: Sequence = (0.0, 0.0, 0.0), axis: Optional[Sequence] = None,
              angle: Num = 0.0, origin: Optional[Sequence] = None, parameters: Optional[dict] = None,
              keep_names: bool = False) -> str:
        """A linked part (``linked``'s path, or any saved .sc) placed here as the component ``name``, moved by
        ``translate`` and turned ``angle`` about ``axis`` through ``origin``. Its bodies are named ``name`` (one body)
        or ``<body>_<name>``; ``keep_names``: as the part file names them (placed once, names already unique). A part file that changed since the last
        build is read again at ``save`` (component.update_links: milliseconds), not placed again."""
        path = str(Path(path).resolve())
        p = {"path": path, "name": name, "translate": [_v(c) for c in translate]}
        if parameters:
            p["parameters"] = {k: str(v) for k, v in parameters.items()}
        got = self.run("component.insert_design", **p)
        self._placed = True
        made = list((got or {}).get("created_bodies") or []) if isinstance(got, dict) else []
        parts_in = {re.sub(r" \(\d+\)$", "", b).split("#")[0] for b in made}
        bought = len(parts_in) == 1 and len(made) > 1   # (one part of several solids - a maker's motor model: its bodies
        #   keep the file's names "motor#k"; which part a body belongs to is SolidCraft's component list, and renaming
        #   16 motors' bodies one by one was most of a 46 s assembly - Dec 10)
        for b in ([] if keep_names or bought else made):        # (the harness's names: a one-body part takes the placement's
            base = re.sub(r" \(\d+\)$", "", b)        #  name, a part file of several bodies names each
            if len(parts_in) == 1:                    #  <body>_<name>; one part of several solids "p#k" (a bought
                new = name + (base[base.index("#"):] if "#" in base else "")   # motor) becomes "<name>#k": one
            else:                                     # part again in scraft.parts, not every copy merged into "p")
                new = f"{base.split('#')[0]}_{name}" + (base[base.index("#"):] if "#" in base else "")
            if base.startswith("screw_") or "#" in base:   # (screws, probes and every "part#k" solid of a bought shape
                continue                               #  keep their part file's name: each rename makes SolidCraft
            #   update every feature using the body - 888 renames were 297 of a 331 s assembly, most of them the
            #   swerve modules' hundreds of solids, Dec 11; which part a solid belongs to is the component list) -
            #   so 554 of them cost 50 s of the bimanual's 60 s assembly; nothing finds a screw by its placement name)
            self.run("body.rename", body=b, name=new)
        if not keep_names and len(parts_in) == 1:    # (its exact shape is the part file's own: scraft reads that, not
            rel = os.path.relpath(path, self.target.parent) if self.target else path   # (relative: a clone works)
            self.meta.setdefault(name, {})["instance_of"] = [rel, next(iter(parts_in))]   # SolidCraft's re-export
            #   of an imported maker's model - 305 MB for one 10 MB actuator; Dec 9)
        if axis is not None and angle:
            ang = f"{float(angle)!r} deg" if isinstance(angle, (int, float)) else angle   # (a bare number was read
            mv = {"occurrence": f"{name}:1", "axis": [float(c) for c in axis], "angle": ang,   # as radians: 90 ->
            #   117 deg, every turned placement tilted; Dec 9)
                  "space": "world"}                   # (the default, local, turned it about its own frame: the
            #   YAM's real motors came out tilted and one floating beside the arm; Dec 9)
            if origin is not None:
                mv["origin"] = [_v(c) for c in origin]
            self.run("occurrence.ground", occurrence=f"{name}:1", grounded=False)   # (inserted grounded: SolidCraft
            self.run("occurrence.move", **mv)                                       #  will not turn it so, Dec 9)
            self.run("occurrence.ground", occurrence=f"{name}:1", grounded=True)
        if self.j is not None:
            self.j.link(name, path)
        return name

    MONOLITHIC_MAX = 4                              # made parts one design may hold before it must be an assembly

    def _mirror_all(self, plane="XZ"):
        """every body mirrored across ``plane`` in place, names kept: the other hand of the part, made in its own
        build's session (``mirror_xz`` / SC_MIRROR_XZ=1 at save; a reopened file took ~5 min for 34 bodies). Place it
        with ``mirrored_placement``. Why: the bimanual's right arm was the left turned 180 deg (the owner, Dec 11)"""
        bought = self.__dict__.get("bought", set())   # (bought pieces came in mirrored: shape())
        names = [b_ for b_ in self.bodies() if not str(b_).startswith("_") and str(b_).split("#")[0] not in bought]
        if not names:
            return
        if self.j is not None:                         # (the journal's live session: the batches below go to it)
            self.j._go_live()
        rs = self.s.batch([{"command": "body.rename", "params": {"body": n, "name": n + "__l"}} for n in names] +
                          [{"command": "solid.mirror", "params": {"bodies": [n + "__l" for n in names], "plane": plane}}],
                          verbose=True)                # (two batches, not ~70 commands: each one regenerated the part -
        res = (rs or {}).get("results") or []          #  268 s for link3; the originals renamed first because a
        made = ((res[-1] or {}).get("created_bodies") if res else None) or []   # removed body keeps its name)
        self.s.batch([{"command": "solid.remove", "params": {"bodies": [n + "__l" for n in names]}}] +
                     [{"command": "body.rename", "params": {"body": new, "name": old}} for old, new in zip(names, made)])

    def save(self, path, overwrite: bool = True):
        self._flush_eb()
        for sk_ in (self.__dict__.pop("_skins", None) or {}).values():   # (faired_panel's stock skins: not parts)
            self.remove(sk_)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        side = scraft.sidecar(path)                   # (its parameters' names: an assembly placing this part pushes
        side.mkdir(parents=True, exist_ok=True)       #  its own parameters of the same names into it - links.json)
        (side / "params.json").write_text(json.dumps(sorted(self.__dict__.get("param_names", []))))
        (side / "build_time.txt").write_text(f"{time.time() - getattr(self, '_t_start', time.time()):.1f}")
        if self.j is not None:
            if not self.j._apply_patches():           # (features the script changed: edited in place; else for real)
                self.j._go_live()
            self.j._apply_params()                    # (parameters the script changed: set on the finished design)
            self.j._update_links()                    # (linked part files that changed: read again)
            side_ok = not (self.exact or self.own or self.meta) or scraft.sidecar(path).exists()
            if self.j.unchanged() and Path(path).exists() and side_ok:
                return {"unchanged": True}
        if self.j is not None:                        # (where the build's own steps end: the save's own - the mirror,
            self.j.pre_save = len(self.j.new)         #  the paint, the probes hidden - follow, and a replay that
        #   reaches here again is unchanged; compared with the whole journal it never was, and every painted part
        #   saved again each build - 3 s on the swerve - Dec 11)
        if getattr(self, "mirror_xz", False) or os.environ.get("SC_MIRROR_XZ") == "1":
            self._mirror_all()
        self._refuse_monolithic(path)
        self._paint()
        for t_, n_ in (getattr(self, "_fused", None) or {}).items():
            if n_ >= UNION_WARN and not os.environ.get("SC_UNIONS") and not getattr(self, "allow_unions", False):
                raise scraft.SolidCraftError(              # (mandatory, Dec 9 the owner: model as a CAD engineer)
                    f"{t_}: {n_} separately drawn bodies fused into it - model it as a feature tree: one sketch "
                    f"extruded, then each feature drawn INTO it (profile / cylinder / box_corner with into={t_!r}, "
                    f"op='join'|'cut'), or view_solid. A special case: Design.allow_unions = True (or SC_UNIONS=1) "
                    f"with the reason in a comment")                 # (after the unchanged return: it asks the server its bodies)            # (and its sidecar: the bought parts' shapes, as written)            # (replayed whole, nothing edited: the file holds it already)
        kw = {"linked_bodies": False} if self._placed else {}   # (an assembly keeps its links, not its parts' bodies:
        got = self.s.save(str(Path(path).resolve()), overwrite=overwrite, **kw)   # its parts' files hold them)
        # SolidCraft leaves its model cache (every feature's result: an open then reads the bodies instead of
        # evaluating the whole timeline) out of a save made while a background check still runs (an imported bought
        # part's STEP being checked): the file still opens, but each open - every round's scraft.parts, every MOTION
        # pose's worker - rebuilds the model (the actuator: 65 s an open, 15 s with the cache). Saved again once the
        # check ends, as SolidCraft's own message asks.
        t0 = time.time()
        wait_s = float(os.environ.get("SCDESIGN_CACHE_WAIT_S", "300"))
        while isinstance(got, dict) and _cache_pending(got) and time.time() - t0 < wait_s:
            time.sleep(0.5)
            got = self.s.save(str(Path(path).resolve()), overwrite=True, **kw)
        if isinstance(got, dict) and got.get("cache_not_saved"):
            self.notes.append({"save": str(path), "cache_not_saved": got["cache_not_saved"]})
        if self.j is not None:
            self.j.saved(Path(path).resolve())
        if self.exact or self.meta or self.own or self.notes:   # the bought parts OCCT cannot read back from STEP,
            import json as _json                    # exact; the placed ones in their own frame; labels, colours,
            import zipfile                          # placements; and what did not come out as asked
            from build123d import export_brep
            side = scraft.sidecar(path)
            side.mkdir(parents=True, exist_ok=True)
            for n, shp in self.exact.items():
                export_brep(shp, str(side / f"{n}.brep"))
            for n, shp in self.own.items():
                export_brep(shp, str(side / f"{n}.own.brep"))
            for f in side.glob("*.brep"):             # (parts this build no longer makes: their old shapes went on
                own = f.name.endswith(".own.brep")    #  being read as exact - a motor moved to its own part file
                n = f.name[:-9] if own else f.name[:-5]   #  came back from a stale, broken BREP; Dec 9)
                if n not in (self.own if own else self.exact):
                    f.unlink()
            if self.meta:
                (side / "meta.json").write_text(_json.dumps(self.meta, indent=1, sort_keys=True))
            elif (side / "meta.json").exists():
                (side / "meta.json").unlink()
            for t_, n_ in (getattr(self, "_fused", None) or {}).items():
                if n_ >= UNION_WARN and not any(isinstance(x, dict) and x.get("union_of_bodies") == t_
                                                for x in self.notes):
                    self.notes.append({"union_of_bodies": t_, "fused": n_, "how": (
                        f"{t_} is {n_ + 1} separate bodies fused: build it as a CAD designer does - one sketch "
                        f"extruded, then features into it (profile(..., into={t_!r}, op='join'|'cut')), or "
                        f"view_solid - unions leave slivers, offsets and creases")})
            notes = side / "notes.json"             # (edge_break fallbacks: the build's "rounding" check reads them,
            if self.notes:                          #  as it reads pcad's FILLET_LOG for a build123d program)
                notes.write_text(_json.dumps(self.notes, indent=1, default=str))
            elif notes.exists():
                notes.unlink()
            # the design carries them too (prometheus/parts/ inside the .sc, which SolidCraft leaves alone): the
            # sidecar is a cache a fresh clone does not have, and a bearing read back from the Import's STEP is
            # unsound (Dec 5: a pan-tilt head's checks ran out of memory on its tessellated stand-in). The
            # own-frame shapes are derived from the placement when missing (scraft._derive_own): not carried.
            try:
                with zipfile.ZipFile(str(Path(path).resolve()), "a", compression=zipfile.ZIP_DEFLATED) as z:
                    for n in self.exact:
                        z.write(str(side / f"{n}.brep"), f"{scraft.IN_DESIGN}/{n}.brep")
                    if self.meta:
                        z.write(str(side / "meta.json"), f"{scraft.IN_DESIGN}/meta.json")
                    if self.notes:                  # (the build's rounding check reads them in a clone too)
                        z.writestr(f"{scraft.IN_DESIGN}/notes.json", _json.dumps(self.notes, indent=1, default=str))
            except Exception as e:                  # noqa: BLE001  (the sidecar still holds them)
                self.notes.append(f"exact parts not written into the design: {e}")
        if self.j is not None and self.target is not None and Path(path).resolve() == self.target:
            try:                                    # the warm server holds this very file now: a read of its parts
                key = scraft.daemon_key(self.target)   # (scraft.parts) exports from it instead of opening the file
                scraft._daemon_state(key, design=str(self.target), mtime_ns=self.target.stat().st_mtime_ns,
                                     params={})     # again, which replaced the build's document and the next build
            except OSError:                         # replayed nothing: 38 s instead of 3, every round (Dec 7)
                pass
        return got

    def adopt(self, path):
        """take a linked design's bought parts (exact and in their own frame), labels and notes from its sidecar (what
        its save wrote), for one built in another process (in_processes: shapes do not pickle)"""
        import json as _json
        from build123d import import_brep
        side = scraft.sidecar(path)
        if (side / "meta.json").exists():
            self.meta.update(_json.loads((side / "meta.json").read_text()))
        if (side / "notes.json").exists():
            self.notes += [n for n in _json.loads((side / "notes.json").read_text()) if n not in self.notes]
        for f in side.glob("*.brep"):
            if f.name.endswith(".own.brep"):
                self.own[f.name[:-9]] = import_brep(str(f))
            else:
                self.exact[f.name[:-5]] = import_brep(str(f))

    def close(self):
        try:
            self._flush_eb()
        except Exception:                           # noqa: BLE001  (closing: the engine goes either way)
            pass
        if self.j is not None:
            self.j.close()
        self.s.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


def _cache_pending(reply: dict) -> bool:
    """a save whose model cache was left out only because a background check had not ended yet"""
    why = str(reply.get("cache_not_saved") or "")
    return "still being checked" in why or "was still running" in why


def _meshes_closed(solid) -> bool:
    """the body tessellates to a closed mesh, as the build's collision checks need (kinematics._manifold's test)"""
    try:
        try:
            from kinematics import _manifold_uncached
        except ImportError:
            from .kinematics import _manifold_uncached
        return bool(solid.is_valid) and _manifold_uncached(solid) is not None
    except Exception:                                # noqa: BLE001  (no mesher here: do not block the round)
        return True


def _loops(rows) -> list:
    """edge rows (start / end points) grouped into connected chains, largest first"""
    n = len(rows)
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for i in range(n):
        for j in range(i + 1, n):
            if any(math.dist(p, q) < 1e-3 for p in (rows[i]["start"], rows[i]["end"])
                   for q in (rows[j]["start"], rows[j]["end"])):
                parent[find(i)] = find(j)
    groups: dict = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(rows[i])
    return sorted([g for g in groups.values() if len(g) > 1], key=len, reverse=True)


class _DiskMemo:
    """a small JSON-lines memo under scraft's cache: key -> value, appended, read once per process"""

    def __init__(self, name: str):
        self.path = scraft.CACHE / name
        self._d: Optional[dict] = None

    def _load(self) -> dict:
        if self._d is None:
            self._d = {}
            try:
                import json
                for line in self.path.read_text().splitlines():
                    try:
                        k, v = json.loads(line)
                        self._d[k] = v
                    except ValueError:
                        continue
            except OSError:
                pass
        return self._d

    def get(self, key: str):
        return self._load().get(key)

    def put(self, key: str, value) -> None:
        import json
        self._load()[key] = value
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.path, "a") as f:
                f.write(json.dumps([key, value]) + "\n")
        except OSError:
            pass


EB_VERSION = 4                                         # (the edge-break search's version: in its memo and journal
#   keys, so a better search re-runs instead of replaying the old one's answers)
_EB_MEMO = _DiskMemo(f"edge_break_memo{EB_VERSION}.jsonl")   # (the search's version: 3 = OCCT-greedy, Dec 9 - a better
#   search must not replay the old one's answers)


def _corner(solid) -> tuple:
    """a body's bounding-box corner, rounded: where it sits (the edge-rounding memory is kept relative to it)"""
    b = solid.bounding_box()
    return tuple(round(float(v), 4) for v in (b.min.X, b.min.Y, b.min.Z))


def _edge_break_key(solid, rows, size, chamfer, extra=(), off=None) -> Optional[str]:
    """the body's geometry (pcad.geom_key), its sharp outer edges, the size, the kind, ``extra`` and SolidCraft's
    version: the same body asked the same again gets the same answer. ``off``: the body's geometry and edges taken
    relative to that point (a body moved, not changed, gets the same key)"""
    try:
        import hashlib
        try:
            from pcad import geom_key
        except ImportError:
            from .pcad import geom_key
        o = off or (0.0, 0.0, 0.0)
        if off is not None:
            from build123d import Location
            solid = solid.moved(Location(tuple(-v for v in o)))
        mids = sorted(tuple(round(c - oo, 4) for c, oo in zip(tuple(r["edge"].position_at(0.5)), o)) for r in rows)
        raw = repr((geom_key(solid), mids, round(float(size), 6), bool(chamfer), extra, scraft.version()))
        return hashlib.sha1(raw.encode()).hexdigest()
    except Exception:                                  # noqa: BLE001
        return None


_PROBE_STEP: list = []                               # the probe's STEP file, written once per process


def _probe_step() -> str:
    """the probe tetrahedron as a STEP file (the same for every part: written once, not once per bought part)"""
    if not _PROBE_STEP or not os.path.exists(_PROBE_STEP[0]):
        from build123d import export_step
        fd, path = tempfile.mkstemp(suffix=".step", prefix="scd_probe_")
        os.close(fd)
        export_step(scraft.probe_solid(), path)
        import atexit
        atexit.register(lambda p=path: os.path.exists(p) and os.unlink(p))
        _PROBE_STEP[:] = [path]
    return _PROBE_STEP[0]


_ROUND_TRIPS: dict = {}                              # unplaced geometry -> _step_round_trips' answer


def _step_round_trips(shape) -> bool:
    """does OCCT read ``shape`` back from its own STEP as the same solid? Answered once per geometry: a placement does
    not change it, so the six screws of one size and length are read back once, not six times (0.04 s each)"""
    try:
        from build123d import Location
        from pcad import geom_key
        k = geom_key(shape.located(Location()))
    except Exception:
        k = None
    if k is not None and k in _ROUND_TRIPS:
        return _ROUND_TRIPS[k]
    ok = _step_round_trips_uncached(shape)
    if k is not None:
        _ROUND_TRIPS[k] = ok
    return ok


def _step_round_trips_uncached(shape) -> bool:
    from build123d import export_step, import_step
    fd, path = tempfile.mkstemp(suffix=".step", prefix="scd_rt_")
    os.close(fd)


_STEPS = scraft.CACHE / "steps"


def _shape_key(shape) -> Optional[str]:
    """a shape's identity for naming its STEP: its exact geometry and placement (incr_cache.strong_key), label and
    colour. OCCT's STEP writer is not byte-stable for the same shape (a cosmetic-thread screw came out different
    in the same process), so the bytes alone would make an unchanged part a changed command."""
    try:
        import incr_cache
        k = incr_cache.strong_key(shape)
    except Exception:
        return None
    col = getattr(shape, "color", None)
    try:
        col = tuple(round(float(c), 6) for c in col.to_tuple()) if col is not None else None
    except Exception:
        col = None
    return hashlib.sha1(f"{k}|{getattr(shape, 'label', '')}|{col}".encode()).hexdigest()


def _stable_step(path, key: Optional[str] = None) -> str:
    """a STEP file moved to the cache under the name of its content (the DATA section: the header carries the time
    it was written): the same shape exported twice is the same file, so the command that inserts it is the same
    command to the journal. Returns the new path (the old one is gone)."""
    try:
        if key:
            h = key[:24]
        else:
            data = Path(path).read_bytes()
            i = data.find(b"DATA;")
            h = hashlib.sha1(data[i:] if i >= 0 else data).hexdigest()[:24]
        _STEPS.mkdir(parents=True, exist_ok=True)
        dst = _STEPS / f"scd_{h}.step"             # ("scd_": scraft.off_library knows the harness's own imports by it)
        if not dst.exists():
            os.replace(path, dst)
        else:
            os.unlink(path)
        return str(dst)
    except OSError:
        return str(path)


def _code_sig(fn) -> Optional[str]:
    """a callable's identity for the journal: its code and constants (a ``keep`` lambda), hashed"""
    if fn is None:
        return None
    import types
    co = getattr(fn, "__code__", None)
    if co is None:
        return repr(fn)

    def sig(c):
        return (c.co_code, tuple(sig(k) if isinstance(k, types.CodeType) else repr(k) for k in c.co_consts))
    h = hashlib.sha1(repr(sig(co)).encode())
    for c in (getattr(fn, "__closure__", None) or ()):
        try:
            h.update(repr(c.cell_contents).encode())
        except Exception:
            h.update(b"?")
    return h.hexdigest()[:16]


_FEATURE_FIELDS = {                                 # command -> {its parameter: the feature's field}, for the
    "solid.box": {"length": "length", "width": "width", "height": "height", "center": "corner", "corner": "corner"},
    "solid.cylinder": {"radius": "radius", "height": "height", "base": "base"},   # values timeline.edit can change
    "solid.sphere": {"radius": "radius", "center": "center"},
    "solid.move": {"translate": "translate", "angle": "angle", "origin": "origin"},
    "solid.fillet": {"radius": "radius", "edges": "edges"},   # (edges by points: picked again on a moved body)
    "solid.chamfer": {"distance": "distance", "edges": "edges"},
    "solid.extrude": {"distance": "distance"},
}


def _geometry_read(q: dict) -> bool:
    """a request whose reply depends on the bodies' geometry (not their names): an edge list, a measurement, a
    body's shape"""
    return any(k in q for k in ("e", "m", "s"))


_NO = object()                                      # (_Journal._read_here: not made here)


def _move_fields(m) -> dict:
    """a 3x4 row-major placement as a move feature's fields (SolidCraft keeps a matrix move so: the translation, and
    the rotation as an angle about an axis through the origin)"""
    import numpy as np
    M = np.asarray(m, float).reshape(3, 4)
    R, tr = M[:, :3], M[:, 3]
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    ang = float(np.arccos(c))
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if ang < 1e-12:
        axis = np.array([0.0, 0.0, 1.0])
    elif np.pi - ang < 1e-6:                        # (a half turn: the axis from the diagonal)
        k = int(np.argmax(np.diag(R)))
        axis = (R[:, k] + np.eye(3)[k]) / np.sqrt(2 * (1 + R[k, k]))
    else:
        axis = v / (2 * np.sin(ang))
    axis = axis / np.linalg.norm(axis)
    return {"translate": [f"{float(x)!r} mm" for x in tr], "angle": f"{ang!r} rad",
            "rotate_axis": [float(x) for x in axis], "origin": ["0 mm", "0 mm", "0 mm"]}


def _names(x) -> set:
    """every string in a request (body names among them): what a pending feature edit may change"""
    if isinstance(x, str):
        return {x}
    if isinstance(x, dict):
        return set().union(*(_names(v) for v in x.values())) if x else set()
    if isinstance(x, (list, tuple)):
        return set().union(*(_names(v) for v in x)) if x else set()
    return set()


def _plain(q):
    """a request as JSON reads it back (lists for tuples, floats as floats): what the journal compares"""
    return json.loads(json.dumps(q, sort_keys=True, default=str))


class _Journal:
    """The build of one design, step by step, on its warm server (scraft.daemon): every exchange with the engine
    (q: the request, r: the reply, or err: what it raised; u: the undo depth after a change) in order. The next
    build of the same design starts with the engine's design exactly as this build left it (the checkpoint taken
    at save, restored: a MOTION pose's parameter changes undone with it) and follows the journal: a request that
    matches the next entry is answered from it, with no kernel work; at the first one that does not, the engine goes
    back to the last checkpoint before it (one every few changes), runs the matched changes after that again, and
    everything after runs for real. A design whose journal cannot be followed (the server
    restarted, the undo history gone) is built from an empty design, every step for real, as before.

    Replayed: the gallery's phone stand (~470 steps) in well under a second against ~20 s; an edit near the end of
    the script costs the steps after it."""

    def __init__(self, d: "Design", target: Path):
        self.d = d
        self.s = d.s
        self.target = target
        self.dir = scraft._mk(scraft.CACHE / "journals" / scraft.daemon_key(target))
        self.file = self.dir / "journal.json"
        self.prev: list = []
        self.new: list = []
        self.i = 0                                  # the next journal entry to match
        self.tainted: set = set()                   # names in the pending feature edits and the steps built on them
        self.live = False                           # following the journal until the first step that differs
        self.replayed_group = False                 # the last group() was replayed whole
        self.links: dict = {}                       # placed linked part -> its file's content hash
        self.prev_links: dict = {}
        self.stats = {"replayed": 0, "ran": 0, "cold": False}
        self.lock = scraft._daemon_lock(self.dir.name)
        self.lock.acquire()
        prev = None
        try:
            prev = json.loads(self.file.read_text())
        except (OSError, ValueError):
            pass
        st = scraft._daemon_state(scraft.daemon_key(target))
        ok = False
        if prev and prev.get("server") == st.get("started") and prev.get("cli") == scraft.version():
            try:                                    # the engine's design as the journal left it (or back to it)
                ins = self._inspect()
                if ins.get("revision") != prev.get("revision") and prev.get("checkpoint") is not None:
                    self.s.execute("edit.restore_checkpoint", checkpoint=prev["checkpoint"])
                    ins = self._inspect()
                ok = ins.get("revision") == prev.get("revision")
            except scraft.SolidCraftError:
                ok = False
        self.base: dict = {}                        # parameter -> the expression its parameters.add step holds
        self.now: dict = {}                         # parameter -> the expression the engine's design holds now
        self.script: dict = {}                      # parameter -> the expression this build asked (in order)
        self.bodies: set = set()                    # every body name the last build listed (what taints spread by)
        if ok:
            self.prev = list(prev.get("entries") or [])
            self.prev_pre_save = int(prev.get("pre_save", len(self.prev)))
            for e in self.prev:
                if e.get("q") == {"b": 1} and isinstance(e.get("r"), list):
                    self.bodies.update(x for x in e["r"] if isinstance(x, str))
            self.base = dict(prev.get("base") or {})
            self.prev_links = dict(prev.get("links") or {})
            self.now = dict(prev.get("now") or {})
            scraft._daemon_state(scraft.daemon_key(target), params={})   # (a pose's parameters: restored away)
        else:                                       # from nothing: an empty design, every step for real
            self.live = True
            self.stats["cold"] = True
        self.changes = 0                            # changes run for real in this build (checkpoint spacing)
        self.patches: list = []                     # (entry index, {"feature", "set"}): feature edits pending
        self.applied: list = []                     # edits already made in the engine (a read of an edited body)
        self.marker: Optional[int] = None           # the history rolled back to here (features kept), else at its end
        self.last_ref = None                        # the feature the latest step made: its id, or ("name", n) (an import)
        self.before_names: Optional[list] = None    # the design's bodies before the first edit was made
        if not ok:
            self._start()
        elif self.prev and "start" in (self.prev[0].get("q") or {}):
            self.new.append(dict(self.prev[0]))
            self.i = 1
        n_prev = sum(1 for e in self.prev if "c" in (e.get("q") or {}))
        self.cp_every = max(8, -(-n_prev // 12)) if n_prev else 24   # (<= 12 a build: the engine keeps 16)

    def _inspect(self) -> dict:
        got = self.s.call("inspect_design", measure=False, sketches=False)
        return got if isinstance(got, dict) else {}

    # -- the gate --
    def io(self, q: dict, do: Callable, mutating: bool):
        q = _plain(q)
        self._note_param(q)
        if not self.live and (self.patches or self.applied) and _geometry_read(q) and _names(q) & self.tainted:
            r = self._read_here(q, do)              # (a read of geometry an edit changes: made for real with the
            if r is not _NO:                        #  history rolled to this step; another body's reads stand,
                return r                            #  their replies unchanged)
            self._go_live()
        if not self.live:
            fp = self._feature_patch(q) if self.i < len(self.prev) and self.prev[self.i].get("q") != q else None
            if self.i < len(self.prev) and (self.prev[self.i].get("q") == q or self._patchable(q) or fp):
                e = {k: v for k, v in self.prev[self.i].items()}
                e["q"] = q                          # (a parameter's new expression: the step is kept, the value
                self.i += 1                         #  is set on the finished design: parametric, as in the app;
                if fp:                              #  a feature's new values: edited in place at save)
                    self.patches.append((len(self.new), fp))
                    self.tainted |= _names(q.get("p")) & self.bodies
                elif self.patches and mutating and _names(q.get("p")) & self.tainted:
                    self.tainted |= _names(q.get("p")) & self.bodies   # (built from an edited body: changed too)
                self.new.append(e)
                self._track(e)
                self.stats["replayed"] += 1
                if "err" in e:
                    raise scraft.SolidCraftError(e["err"])
                return e.get("r")
            self._go_live()
        e: dict = {"q": q}
        try:
            r = do()
        except scraft.SolidCraftError as ex:
            e["err"] = str(ex)
            self.new.append(e)
            raise
        e["r"] = r
        self.new.append(e)
        self._track(e)
        self.stats["ran"] += 1
        if mutating:
            self._after_change(e)
        return r

    def _note_param(self, q: dict) -> None:
        if q.get("c") == "parameters.add" and isinstance(q.get("p"), dict) and q["p"].get("name"):
            self.script[q["p"]["name"]] = q["p"].get("expression")

    def _patchable(self, q: dict) -> bool:
        """the next journal entry is this parameter's add step with another expression (the same name and unit):
        a design edit a parameter change on the built design makes, no step re-run"""
        pq = self.prev[self.i].get("q") or {}
        if q.get("c") != "parameters.add" or pq.get("c") != "parameters.add":
            return False
        a, b = q.get("p") or {}, pq.get("p") or {}
        return bool(a.get("name")) and a.get("name") == b.get("name") and a.get("unit") == b.get("unit") \
            and a.get("expression") != b.get("expression") and "err" not in self.prev[self.i]

    def _apply_params(self, only_existing: bool = False) -> int:
        """the engine's parameters set to what the script asked, where they differ (one coalesced batch; a
        parameter not added yet is left for its own step): how many were set"""
        todo = [(n, x) for n, x in self.script.items() if self.now.get(n) != x and (not only_existing or n in self.now)]
        if not todo:
            return 0
        cmds = [{"command": "parameters.change", "params": {"name": n, "expression": x}} for n, x in todo]
        self.s.batch(cmds, verbose=False, coalesce_parameters=True)
        for n, x in todo:
            self.now[n] = x
        self.stats["params_set"] = self.stats.get("params_set", 0) + len(todo)
        return len(todo)

    def _after_change(self, e: dict) -> None:
        """a change that ran for real: the parameters it added, and every CP_EVERY changes a checkpoint of the
        engine (where a later build that differs from here on goes back to: SolidCraft's undo history keeps only
        its last 200 steps, so a long build cannot be undone step by step)"""
        q = e["q"]
        if q.get("c") == "parameters.add":          # run for real: the history holds this expression
            self.base[q["p"]["name"]] = q["p"].get("expression")
            self.now[q["p"]["name"]] = q["p"].get("expression")
        self.changes += 1
        if self.changes % self.cp_every == 0:
            self._checkpoint(e)

    def _checkpoint(self, e: dict) -> None:
        try:
            got = self.s.execute("edit.checkpoint")
            cp = got.get("checkpoint") if isinstance(got, dict) else None
        except scraft.SolidCraftError:
            cp = None
        if cp is not None:
            e["cp"], e["now"], e["base"] = cp, dict(self.now), dict(self.base)

    def span(self, q: dict, do: Callable):
        """a group of exchanges as one entry (edge_break): replayed as a whole (its inner entries skipped) when
        ``q`` matches, else run for real with its inner entries journaled inside it"""
        q = _plain(q)
        if not self.live and (self.patches or self.applied) and _names(q) & self.tainted:
            self._go_live()                         # (an edited body's group: for real; another body's stands)
        if not self.live and self.i < len(self.prev) and self.prev[self.i].get("q") == q:
            n = int(self.prev[self.i].get("n") or 0)
            self.new.extend(dict(e) for e in self.prev[self.i:self.i + 1 + n])
            for e in self.prev[self.i:self.i + 1 + n]:
                self._track(e)
            e = self.prev[self.i]
            self.i += 1 + n
            self.stats["replayed"] += 1 + n
            if "err" in e:
                raise scraft.SolidCraftError(e["err"])
            return e.get("r")
        if not self.live:
            self._go_live()
        at = len(self.new)
        self.new.append({"q": q})
        try:
            r = do()
        except scraft.SolidCraftError as ex:
            self.new[at]["err"] = str(ex)
            self.new[at]["n"] = len(self.new) - at - 1
            raise
        self.new[at]["r"] = r
        self.new[at]["n"] = len(self.new) - at - 1
        self.stats["ran"] += 1
        return r

    def group(self, q: dict, do: Callable):
        """a group of steps under one marker entry (edge_break): replayed as a whole when ``q`` matches and no edit
        reached its bodies; else its steps run one by one through the gate (replayed, edited in place or for real,
        as any step), the marker recorded around them"""
        q = _plain(q)
        self.replayed_group = False
        pq = (self.prev[self.i].get("q") or {}) if self.i < len(self.prev) else {}
        if not self.live and pq == q and not ((self.patches or self.applied) and _names(q) & self.tainted):
            n = int(self.prev[self.i].get("n") or 0)
            for e in self.prev[self.i:self.i + 1 + n]:
                self.new.append(dict(e))
                self._track(e)
            e = self.prev[self.i]
            self.i += 1 + n
            self.stats["replayed"] += 1 + n
            self.replayed_group = True
            if "err" in e:
                raise scraft.SolidCraftError(e["err"])
            return e.get("r")
        self.stats["replayed" if not self.live and pq == q else "ran"] += 1
        if not self.live and "g" in pq:
            self.i += 1                             # (the old marker: its steps follow, matched one by one)
        at = len(self.new)
        self.new.append({"q": q})
        try:
            r = do()
        except scraft.SolidCraftError as ex:
            self.new[at]["err"] = str(ex)
            self.new[at]["n"] = len(self.new) - at - 1
            raise
        self.new[at]["r"] = r
        self.new[at]["n"] = len(self.new) - at - 1
        return r

    def _start(self) -> None:
        """an empty design, with a checkpoint of it as the journal's first entry (a build that differs before its
        first checkpoint goes back to it)"""
        self.s.call("new_design")
        self.base, self.now = {}, {}
        e = {"q": {"start": 1}}
        self._checkpoint(e)
        self.new.append(e)

    def _feature_patch(self, q: dict) -> Optional[dict]:
        """the next journal entry is the same feature command with other values in fields its feature keeps (a box's
        length, a cylinder's radius, a move's angle, a fillet's radius): {"feature": id, "set": {field: value}} to
        edit it in place, or None"""
        pe = self.prev[self.i]
        pq = pe.get("q") or {}
        c = q.get("c")
        if c == "file.insert_step" and pq.get("c") == c and "err" not in pe:     # the same part, new geometry (a
            a, b = dict(q.get("p") or {}), dict(pq.get("p") or {})             #  d.shape whose solid changed): its
            if a.pop("path", None) and b.pop("path", None) and a == b and a.get("name"):   # STEP swapped in place,
                try:                                                          #  not every step after it re-run
                    return {"feature": a["name"], "set": {"step": Path(q["p"]["path"]).read_text()}}
                except OSError:
                    return None
        if c == "solid.move" and pq.get("c") == c and "err" not in pe and isinstance(pe.get("r"), dict):
            a, b = dict(q.get("p") or {}), dict(pq.get("p") or {})
            m = a.pop("matrix", None)
            if m is not None and b.pop("matrix", None) is not None and a == b:   # a placement moved: the feature
                res = (pe["r"].get("results") or [None])[-1] if "results" in pe["r"] else pe["r"]   # keeps it as
                fid = res.get("feature") if isinstance(res, dict) else None                       # axis-angle
                return {"feature": fid, "set": _move_fields(m)} if isinstance(fid, int) else None
        if c not in _FEATURE_FIELDS or pq.get("c") != c or "err" in pe or not isinstance(pe.get("r"), dict):
            return None
        res = (pe["r"].get("results") or [None])[-1] if "results" in pe["r"] else pe["r"]   # (a batch's reply)
        fid = res.get("feature") if isinstance(res, dict) else None
        a, b = q.get("p") or {}, pq.get("p") or {}
        if not isinstance(fid, int) or set(a) != set(b):
            return None
        allowed = _FEATURE_FIELDS[c]
        out = {}
        for k in a:
            if a[k] == b[k]:
                continue
            if k not in allowed:
                return None
            out[allowed[k]] = a[k]
        return {"feature": fid, "set": out} if out else None

    def _apply_patches(self) -> bool:
        """the pending feature edits made in the engine (timeline.edit: each feature and what depends on it rebuilt,
        nothing else), checked: no feature newly failing and the same bodies as before. False: not applied (the
        caller goes back to before the first one and runs the rest for real)"""
        if not self.patches and not self.applied:
            return True
        try:
            ins = self._inspect()
            before = self.before_names if self.before_names is not None else \
                sorted(b["name"] for b in (ins.get("bodies") or []))
            tl = ins.get("timeline") or []
            edits = self._resolve(tl, self.patches)
            order = {f.get("id"): k for k, f in enumerate(tl)}
            rolled = self.marker is not None or (len(edits) > 1 and all(f in order for f, _ in edits))
            if rolled and self.marker is None:          # several edits: the history rolled back to before the first,
                self.s.execute("timeline.rollback", position=min(order[f] for f, _ in edits))   # so what follows
            try:                                                                                # rebuilds once
                for fid, fp in edits:
                    got = self.s.execute("timeline.edit", feature=fid, set=fp["set"])
                    if isinstance(got, dict) and got.get("failing"):
                        raise scraft.SolidCraftError(f"timeline.edit {fp}: {got['failing']}")
            finally:
                if rolled:
                    got = self.s.execute("timeline.roll_to_end")
                    self.marker = None
            if rolled and isinstance(got, dict) and got.get("failing"):
                raise scraft.SolidCraftError(f"rebuild after the edits: {got['failing']}")
        except scraft.SolidCraftError:
            return False
        after = sorted(b["name"] for b in (self._inspect().get("bodies") or []))
        if after != before:
            return False
        first = min(k for k, _ in self.applied[:1] + self.patches[:1])
        for e in self.new[first:]:                  # (checkpoints after the first edit hold the old geometry)
            e.pop("cp", None)
        self.stats["features_edited"] = len(self.patches) + len(self.applied)
        self.patches, self.tainted, self.applied, self.before_names = [], set(), [], None
        return True

    def _resolve(self, tl: list, patches: list) -> list:
        """(feature id, edit) for each pending edit: an imported part's feature found by its name"""
        byname = {f.get("name"): f.get("id") for f in tl}
        out = []
        for _, fp in patches:
            fid = fp["feature"]
            if isinstance(fid, str):                    # (an import's reply names its component, not its feature)
                fid = byname.get(fid)
                if not isinstance(fid, int):
                    raise scraft.SolidCraftError(f"no feature named {fp['feature']!r}")
            out.append((fid, fp))
        return out

    def _track(self, e: dict) -> None:
        """the feature the latest step made (where a read of an edited body rolls the history to)"""
        q, r = e.get("q") or {}, e.get("r")
        if q.get("c") == "file.insert_step" and (q.get("p") or {}).get("name"):
            self.last_ref = ("name", q["p"]["name"])
            return
        res = (r.get("results") or [None])[-1] if isinstance(r, dict) and "results" in r else r
        if isinstance(res, dict) and isinstance(res.get("feature"), int):
            self.last_ref = res["feature"]

    def _read_here(self, q: dict, do: Callable):
        """a read of a body an edit changed, made for real: the pending edits made in the engine with the history
        rolled back to this step (what follows is not rebuilt; a later such read rolls it on, the save rolls it to
        the end), the read answered by the engine as it is here. The steps after it still replay. _NO if the step's
        place in the history is not known or an edit fails (the caller runs the rest for real)."""
        try:
            ins = self._inspect()
            tl = ins.get("timeline") or []
            ref = self.last_ref
            if isinstance(ref, tuple):
                ids = [f.get("id") for f in tl if f.get("name") == ref[1]]
                ref = ids[-1] if ids else None
            pos = next((k + 1 for k, f in enumerate(tl) if f.get("id") == ref), None)
            if pos is None:
                return _NO
            if self.before_names is None:
                self.before_names = sorted(b["name"] for b in (ins.get("bodies") or []))
            edits = self._resolve(tl, self.patches)
            if self.marker is None:
                self.s.execute("timeline.rollback", position=pos)
                self.marker = pos
            for fid, fp in edits:
                got = self.s.execute("timeline.edit", feature=fid, set=fp["set"])
                if isinstance(got, dict) and got.get("failing"):
                    return _NO
            if pos != self.marker:
                self.s.execute("timeline.rollback", position=pos)
                self.marker = pos
        except scraft.SolidCraftError:
            return _NO
        self.applied += self.patches
        self.patches = []
        e = {k: v for k, v in self.prev[self.i].items()}
        e["q"] = q
        self.i += 1
        try:
            e["r"] = do()
        except scraft.SolidCraftError as ex:
            e.pop("r", None)
            e["err"] = str(ex)
            self.new.append(e)
            raise
        e.pop("err", None)
        self.new.append(e)
        self.stats["read_here"] = self.stats.get("read_here", 0) + 1
        return e["r"]

    def _go_live(self):
        """the first step that differs from the journal: the engine back to the state after the matched steps (the
        last checkpoint among them restored, the matched changes after it run again), then on for real. With
        feature edits pending, from the last checkpoint before the first of them (they run as steps instead)."""
        self.live = True
        firsts = [k for k, _ in self.applied[:1] + self.patches[:1]]
        lim = min(firsts) if firsts else len(self.new)
        self.patches, self.tainted, self.applied, self.marker = [], set(), [], None
        c = next((k for k in range(min(lim, len(self.new)) - 1, -1, -1) if "cp" in self.new[k]), None)
        if c is None:
            return self._cold()
        cpe = self.new[c]
        try:
            self.s.execute("edit.restore_checkpoint", checkpoint=cpe["cp"])
        except scraft.SolidCraftError:               # (dropped: more than the engine's 16 were taken since)
            return self._cold()
        self.now, self.base = dict(cpe.get("now") or {}), dict(cpe.get("base") or {})
        del cpe["cp"]
        self._checkpoint(cpe)                       # (restoring used it up: the same state, kept again)
        tail, self.new = self.new[c + 1:], self.new[:c + 1]
        self.stats["restored_at"] = c
        self._rerun(tail)

    def _rerun(self, entries: list) -> None:
        """the changes among ``entries`` run again for real, in order (reads need no re-run: their replies were
        this same state's); a step that failed then is tried again and fails the same way"""
        for e in entries:
            q = e["q"]
            if "c" not in q:
                self.new.append(e)
                continue
            try:
                r = self.s.batch([{"command": q["c"], "params": q["p"]}], verbose=True) if q["c"] != "edit.undo" \
                    else self.s.execute("edit.undo")
            except scraft.SolidCraftError as ex:
                self.new.append({"q": q, "err": str(ex)})
                continue
            ne = {"q": q, "r": r}
            self.new.append(ne)
            self.stats["rerun"] = self.stats.get("rerun", 0) + 1
            self._after_change(ne)
        self._apply_params(only_existing=True)

    def _cold(self):
        self.stats["cold"] = True
        redo, self.new = [e for e in self.new if "start" not in e["q"]], []
        self._start()
        self._rerun(redo)

    def export_step(self, body: str) -> str:
        """body_shape's STEP, kept in the journal folder (a replay reads it back)"""
        path = self.dir / f"shape_{len(self.new):05d}.step"
        self.s.export(str(path), format="step", bodies=[body])
        return str(path)

    def saved(self, path: Path):
        """the design was saved: a checkpoint of the engine (the next build starts from it) and the journal written"""
        cp = None
        try:
            got = self.s.execute("edit.checkpoint")
            cp = (got or {}).get("checkpoint") if isinstance(got, dict) else None
        except scraft.SolidCraftError:
            cp = None
        ins = self._inspect()
        key = scraft.daemon_key(self.target)
        st = scraft._daemon_state(key)
        rec = {"entries": self.new, "revision": ins.get("revision"), "undo": ins.get("undo"), "checkpoint": cp,
               "server": st.get("started"), "cli": scraft.version(), "saved": str(path), "stats": self.stats,
               "base": self.base, "now": self.now, "links": self.links,
               "pre_save": getattr(self, "pre_save", len(self.new))}
        tmp = self.file.with_suffix(".tmp%d" % os.getpid())
        tmp.write_text(json.dumps(rec))
        tmp.replace(self.file)
        try:                                        # the server holds this file now: scraft.parts exports from it
            scraft._daemon_state(key, design=str(path), mtime_ns=path.stat().st_mtime_ns, params={})
        except OSError:
            pass
        keep = {f"shape_{k:05d}.step" for k, e in enumerate(self.new) if "s" in (e.get("q") or {})}
        for f in self.dir.glob("shape_*.step"):
            if f.name not in keep:
                try:
                    f.unlink()
                except OSError:
                    pass

    def link(self, name: str, path: str) -> None:
        h = hashlib.sha1()
        try:
            with open(path, "rb") as f:
                for chunk in iter(lambda: f.read(1 << 20), b""):
                    h.update(chunk)
        except OSError:
            pass
        self.links[name] = h.hexdigest()

    def _update_links(self) -> None:
        """the placed part files that changed since the journal's build, read again (a part placed for real in this
        build read its file then)"""
        stale = [n for n, h in self.links.items() if n in self.prev_links and self.prev_links[n] != h]
        if stale and not self.stats.get("cold"):
            got = self.s.execute("component.update_links", components=stale)
            bad = (got or {}).get("failed") if isinstance(got, dict) else None
            if bad:
                raise scraft.SolidCraftError(f"component.update_links: {bad}")
            self.stats["links_updated"] = len(stale)

    def unchanged(self) -> bool:
        """replayed whole: no step for real, no feature or parameter edited, no part file read again"""
        st = self.stats
        return not st.get("cold") and not st.get("ran") and not st.get("features_edited") \
            and not st.get("params_set") and not st.get("links_updated") \
            and self.i in (len(self.prev), getattr(self, "prev_pre_save", len(self.prev)))

    def close(self):
        try:
            self.lock.release()
        except Exception:
            pass


def _step_round_trips(shape, step_path=None) -> bool:
    """does OCCT read ``shape`` back from its own STEP as the same solid? ``step_path``: the STEP shape() just wrote
    of it (read back, not written again); the verdict is kept beside a stable STEP (<hash>.step.rt), so a part
    inserted again costs nothing here."""
    from build123d import export_step, import_step
    memo = None
    if step_path and str(step_path).startswith(str(_STEPS)) and os.path.exists(step_path):
        memo = Path(str(step_path) + ".rt")
        try:
            return memo.read_text().strip() == "1"
        except OSError:
            pass
    path = str(step_path) if step_path and os.path.exists(step_path) else None
    own = path is None
    if own:
        fd, path = tempfile.mkstemp(suffix=".step", prefix="scd_rt_")
        os.close(fd)
    try:
        if own:
            try:
                export_step(shape, path)
            except RuntimeError:                         # (a part still parented to a program's result: its solids,
                from build123d import Compound, Solid    #  as shape() exports it)
                export_step(Compound(children=[Solid(x.wrapped) for x in shape.solids()]), path)
        back = import_step(path)
        ok = bool(back.is_valid and abs(back.volume - shape.volume) <= 1e-6 * max(1.0, abs(shape.volume)))
    except Exception:
        ok = False
    finally:
        if own:
            os.unlink(path)
    if memo is not None:
        try:
            memo.write_text("1" if ok else "0")
        except OSError:
            pass
    return ok


def naca4_dat(code: str, n: int = 40) -> str:
    """a NACA 4-digit section (``"2412"``) as Selig .dat text: unit chord, cosine-spaced, a closed trailing edge"""
    m, p, t = int(code[0]) / 100.0, int(code[1]) / 10.0, int(code[2:]) / 100.0
    up, lo = [], []
    for i in range(n + 1):
        x = 0.5 * (1 - math.cos(math.pi * i / n))
        yt = 5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1036 * x ** 4)
        if p and x < p:
            yc, dy = m / p ** 2 * (2 * p * x - x * x), 2 * m / p ** 2 * (p - x)
        elif p:
            yc, dy = m / (1 - p) ** 2 * (1 - 2 * p + 2 * p * x - x * x), 2 * m / (1 - p) ** 2 * (p - x)
        else:
            yc, dy = 0.0, 0.0
        th = math.atan(dy)
        up.append((x - yt * math.sin(th), yc + yt * math.cos(th)))
        lo.append((x + yt * math.sin(th), yc - yt * math.cos(th)))
    pts = list(reversed(up)) + lo[1:]
    pts[0] = pts[-1] = (1.0, (pts[0][1] + pts[-1][1]) / 2)          # the trailing edge closed
    return f"NACA {code}\n" + "\n".join(f"{x:.6f} {y:.6f}" for x, y in pts) + "\n"


def catmull_rom(pts, n: int = 8) -> list:
    """points along the Catmull-Rom curve through ``pts`` (n per span, the end points repeated)"""
    P = [tuple(pts[0])] + [tuple(p) for p in pts] + [tuple(pts[-1])]
    out = []
    for i in range(1, len(P) - 2):
        for k in range(n):
            t = k / n
            out.append(tuple(0.5 * ((2 * P[i][j]) + (-P[i - 1][j] + P[i + 1][j]) * t +
                                   (2 * P[i - 1][j] - 5 * P[i][j] + 4 * P[i + 1][j] - P[i + 2][j]) * t * t +
                                   (-P[i - 1][j] + 3 * P[i][j] - 3 * P[i + 1][j] + P[i + 2][j]) * t ** 3)
                             for j in range(len(P[i]))))
    out.append(tuple(pts[-1]))
    return out


def offset_outline(pts, d: float) -> list:
    """a closed outline [(x, y) ...] moved ``d`` inward along its own normals (either winding; the normals from the
    neighbouring points): the section of a wall ``d`` thick inside it"""
    n = len(pts)
    area = 0.5 * sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))
    sgn = 1.0 if area > 0 else -1.0                # counter-clockwise: inward is the left normal
    out = []
    for i in range(n):
        (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[(i + 1) % n]
        tx, ty = x2 - x0, y2 - y0
        m = math.hypot(tx, ty) or 1.0
        out.append((x1 - sgn * ty / m * d, y1 + sgn * tx / m * d))
    return out


def _unit(v):
    n = math.sqrt(sum(float(c) ** 2 for c in v))
    return [float(c) / n for c in v]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


# ---- a design written inside a harness program ------------------------------------------------------------------

def _fn_key(fn, kw) -> str:
    """a function's identity for build_once: its code (nested code too), the simple values of the globals and
    closure cells it reads, and the keyword arguments"""
    import hashlib
    import types

    def code_sig(co):
        return (co.co_code, tuple(code_sig(c) if isinstance(c, types.CodeType) else repr(c) for c in co.co_consts))

    def val(v, depth=0):
        if isinstance(v, (int, float, str, bool, type(None))):
            return repr(v)
        if isinstance(v, (list, tuple)) and depth < 3:
            return "(" + ",".join(val(x, depth + 1) for x in v) + ")"
        if isinstance(v, dict) and depth < 3:
            return "{" + ",".join(f"{k!r}:{val(x, depth + 1)}" for k, x in sorted(v.items(), key=lambda t: str(t[0]))) + "}"
        if callable(v) and hasattr(v, "__code__") and depth < 2:
            return repr(code_sig(v.__code__))
        return type(v).__name__

    def names(co):
        out = set(co.co_names)
        for c in co.co_consts:
            if isinstance(c, types.CodeType):
                out |= names(c)
        return out
    g = fn.__globals__
    h = hashlib.sha256()
    h.update(repr(code_sig(fn.__code__)).encode())
    for n in sorted(names(fn.__code__)):
        if n in g and not isinstance(g[n], types.ModuleType):
            h.update(f"{n}={val(g[n])}".encode())
    for c in (fn.__closure__ or ()):
        h.update(val(c.cell_contents).encode())
    h.update(repr(sorted((k, val(v)) for k, v in kw.items())).encode())
    h.update(scraft.version().encode())
    h.update(_helpers_key().encode())               # (a fix in these helpers rebuilds the designs: the robot head's
    return h.hexdigest()[:20]                       #  hollow_loft fix was hidden behind its cached .sc, Nov 29)


def _helpers_key() -> str:
    """this module's own source, hashed: the helpers a design's build calls are part of what it builds"""
    import hashlib
    from pathlib import Path as _P
    try:
        return hashlib.sha256(_P(__file__).read_bytes()).hexdigest()[:12]
    except OSError:
        return ""


def _bspline_uv(P, origin, X, Y) -> dict:
    """build123d's Spline through the 3D points P as the B-spline SolidCraft's sketch.spline.control_knots draws: its
    poles in the sketch's (u, v) (origin, x X, y Y), degree and the clamped (flat) knot vector"""
    import numpy as np
    from build123d import Spline
    from OCP.BRep import BRep_Tool
    e = Spline(*[tuple(map(float, p)) for p in P])
    from OCP.GeomAdaptor import GeomAdaptor_Curve
    bs = GeomAdaptor_Curve(BRep_Tool.Curve_s(e.wrapped, 0.0, 1.0)).BSpline()
    poles = [bs.Pole(i) for i in range(1, bs.NbPoles() + 1)]
    uv = [[float((np.array([q.X(), q.Y(), q.Z()]) - origin) @ X), float((np.array([q.X(), q.Y(), q.Z()]) - origin) @ Y)]
          for q in poles]
    knots = []
    for i in range(1, bs.NbKnots() + 1):
        knots += [float(bs.Knot(i))] * bs.Multiplicity(i)
    if bs.IsRational():
        raise ValueError("sweep(smooth=True): a rational spline (not what Spline makes)")
    return {"points": uv, "degree": int(bs.Degree()), "knots": knots}


def build_once(fn, out: Optional[str] = None, **kw) -> str:
    """A SolidCraft design written inside a harness program: ``fn(d, **kw)`` builds it on a ``Design`` ``d``; the
    .sc is built once and reused while the function's code and the values it reads are unchanged (MOTION's poses
    re-run the program: the pose is a SolidCraft parameter, so the design is not rebuilt). Returns the design's
    path (``out``, or the cache), which ``scraft.parts(path, NAME=value)`` reads and a person opens in SolidCraft.

        def design(d):
            d.param("NOTCH", 0, unit="")
            ...
        SC = scdesign.build_once(design)
        parts = scraft.parts(SC, NOTCH=NOTCH)
    """
    key = _fn_key(fn, kw)
    path = Path(out) if out else scraft.CACHE / "designs" / f"{getattr(fn, '__name__', 'design')}_{key}.sc"
    stamp = path.with_name(path.name + ".key")
    if path.exists() and stamp.exists() and stamp.read_text() == key:
        return str(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.sc")
    with Design(target=path) as d:                   # (the design's warm server and journal: an edit to the
        fn(d, **kw)                                  #  function re-runs only the steps after it)
        d.save(str(tmp))
        notes = list(d.notes)
    os.replace(tmp, path)
    try:                                             # the server holds the saved design: parts() exports from it
        scraft._daemon_state(scraft.daemon_key(path), design=str(path), mtime_ns=path.stat().st_mtime_ns)
    except OSError:
        pass
    side = scraft.sidecar(tmp)
    if side.exists():                                # (bought parts kept as BREP move with the design)
        dst = scraft.sidecar(path)
        import shutil
        shutil.rmtree(dst, ignore_errors=True)
        os.replace(side, dst)
    stamp.write_text(key)
    BUILD_NOTES[str(path)] = notes
    return str(path)


BUILD_NOTES: dict = {}                               # build_once: each design's Design.notes (fallbacks taken)


def build_script(script, out: Optional[str] = None) -> str:
    """The SolidCraft + Prometheus recipe's ``NAME_build.py`` (a ``build(out_path)`` that writes ``NAME.sc``), run by the
    harness program itself: ``SC_DESIGN = scdesign.build_script(BUILD)`` in ``NAME_sc.py`` rebuilds the design in the
    round's own (warm) process when the build script, these helpers, the catalogue (boards.py) or pcad changed since
    the .sc was written, and otherwise returns the .sc as it is. One command per iteration, as in plain Prometheus:
    edit the build script, run ``agent_build NAME_sc.py out/`` (``--look`` for the look). Before, each iteration ran
    the build script in a process of its own first (imports, a new SolidCraft session: +4 s), and an agent that forgot
    it checked a stale design. ``out``: the design's path (default: NAME.sc beside the script, NAME the script's name
    without "_build"). Returns the path."""
    import hashlib
    script = Path(script).resolve()
    if out is None:
        stem = script.stem[:-len("_build")] if script.stem.endswith("_build") else script.stem
        out = str(script.with_name(stem + ".sc"))
    path = Path(out).resolve()
    try:
        import reactive                                  # (the warm worker re-runs the statement when the script changes)
        reactive.watch_file(script)
    except Exception:
        pass
    h = hashlib.sha256(script.read_bytes())
    here = Path(__file__).resolve().parent
    for dep in ("boards.py", "pcad.py"):                 # the bought parts' models and the helpers a build draws with
        try:
            h.update((here / dep).read_bytes())
        except OSError:
            pass
    h.update(_helpers_key().encode())
    h.update(scraft.version().encode())
    key = h.hexdigest()[:20]
    stamp = path.with_name(path.name + ".key")
    if path.exists() and stamp.exists() and stamp.read_text().strip() == key:
        return str(path)
    import types
    mod = types.ModuleType(f"_sc_build_{key}")         # (run from its source, never a cached .pyc: an edit that keeps
    mod.__file__ = str(script)                         #  the file's size within one second read as unchanged there)
    exec(compile(script.read_bytes(), str(script), "exec"), mod.__dict__)
    if not callable(getattr(mod, "build", None)):
        raise scraft.SolidCraftError(f"{script.name}: no build(out_path) to call")
    got = mod.build(str(path))
    notes = got[0] if isinstance(got, tuple) else got
    BUILD_NOTES[str(path)] = list(notes or [])
    stamp.write_text(key)
    return str(path)


def _solid_colors(shape):
    """['#rrggbb' or None per solid, in shape.solids() order] of a part that carries its own colours, else None"""
    try:
        import pcad
        sc = pcad.solid_colors(shape)
    except Exception:                                 # noqa: BLE001
        return None
    if not sc:
        return None
    return [None if c is None else "#%02x%02x%02x" % tuple(int(round(255 * v)) for v in c) for _, c in sc]


def from_script(build_py, out=None, inputs: Iterable = (), **kw) -> str:
    """The design a build script writes (``NAME_build.py`` with ``build(out_path, **kw)``, as the gallery's
    SolidCraft designs: ``cad_bench/projects/solidcraft/phone_stand_build.py``), built again when the script, one
    of its ``inputs`` (files it reads: the plain program it takes its numbers from), these helpers or SolidCraft
    changed, else left as it is. Returns the design's path (``out``, default ``NAME.sc`` beside the script). A
    harness program calls it in place of a fixed .sc path:

        SC_DESIGN = scdesign.from_script(os.path.join(HERE, "phone_stand_build.py"))
        parts = scraft.parts(SC_DESIGN, NOTCH=NOTCH)

    so one round (``agent_build NAME_sc.py out/``) takes an edit to the build script through SolidCraft and the
    checks. The build runs on the design's warm server with its journal (Design): only the steps after the edit
    are computed."""
    build_py = Path(build_py).resolve()
    stem = build_py.name[:-len("_build.py")] if build_py.name.endswith("_build.py") else build_py.stem
    path = Path(out).resolve() if out else build_py.with_name(stem + ".sc")
    files = [build_py] + [Path(f).resolve() for f in inputs]
    try:                                             # each file is an input of the program (reactive re-runs)
        import reactive
        for f in files:
            reactive.watch_file(f)
    except Exception:
        pass
    h = hashlib.sha256()
    for f in files:
        try:
            h.update(f.read_bytes())
        except OSError:
            h.update(b"missing")
    h.update(json.dumps(sorted((k, repr(v)) for k, v in kw.items())).encode())
    h.update(scraft.version().split(" ")[1].encode() if len(scraft.version().split(" ")) > 1 else b"")   # (its
    h.update(_helpers_key().encode())               # release, not this binary's size: a checkout's design is current)
    key = h.hexdigest()[:24]
    stamp = scraft.sidecar(path) / "build.key"      # beside the design (committed with it): a fresh clone does not
    if path.exists() and stamp.exists() and stamp.read_text().strip() == key:     # rebuild a design that is current
        return str(path)
    failed = scraft._mk(scraft.CACHE / "designs") / f"failed_{scraft.daemon_key(path)}.key"
    legacy = path.exists() and not stamp.exists()   # (a design saved before build stamps: kept if its script fails)
    if legacy and failed.exists() and failed.read_text().strip() == key:
        BUILD_NOTES[str(path)] = [f"{build_py.name} does not build with this SolidCraft: the saved {path.name} is used"]
        return str(path)
    import types
    mod = types.ModuleType(f"_scbuild_{stem}")       # the source as it is now (never a stale .pyc: an edit that
    mod.__file__ = str(build_py)                     # keeps the file's size within the same second would be missed)
    sys.path.insert(0, str(build_py.parent))
    try:
        exec(compile(build_py.read_text(), str(build_py), "exec"), mod.__dict__)
    finally:
        try:
            sys.path.remove(str(build_py.parent))
        except ValueError:
            pass
    build = getattr(mod, "build", None)
    if build is None:
        raise scraft.SolidCraftError(f"{build_py.name}: no build(out_path) function")
    t0 = time.time()
    _TARGET[0] = path
    try:
        notes = build(str(path), **kw)
    except scraft.SolidCraftError as e:
        if not legacy:                              # (the person's or the agent's edit broke the build: say so)
            raise
        failed.write_text(key + "\n")             # (tried once for this script; the saved design stays)
        msg = f"{build_py.name} does not build with this SolidCraft ({str(e)[-160:]}): the saved {path.name} is used"
        print(f"[scdesign] {msg}", file=sys.stderr)
        BUILD_NOTES[str(path)] = [msg]
        return str(path)
    finally:
        _TARGET[0] = None
    stamp.parent.mkdir(parents=True, exist_ok=True)
    stamp.write_text(key + "\n")
    BUILD_NOTES[str(path)] = list(notes or []) if isinstance(notes, (list, tuple)) else []
    BUILD_SECONDS[str(path)] = round(time.time() - t0, 2)
    try:                                             # open in the person's SolidCraft tab: shown there now
        scraft.show_built(path)
    except Exception:
        pass
    return str(path)


def _eb_search_job(job):
    """a worker process's edge search (Design._eb_prefetch): the body as STEP into an engine of its own, searched as
    edge_break searches, its rounds returned as the memory holds them ({"calls", "note"}), relative to the body's
    corner ``off``; None when it failed"""
    path, body, size, chamfer, max_len, budget_s, skip, off = job
    try:
        shape = scraft._load_step(path)
        with Design() as d:
            d.shape(body, shape, probe=False)
            calls: list = []
            f0, c0 = d.fillet, d.chamfer

            def rec(kind, fn):
                def call(b, edges, r, *a, **k):
                    out = fn(b, edges, r, *a, **k)
                    calls.append((kind, [[float(c) - o for c, o in zip(p, off)] for p in edges], r, dict(k)))
                    return out
                return call
            d.fillet, d.chamfer = rec("fillet", f0), rec("chamfer", c0)
            keep = (lambda row: any(math.dist(row["mid"], m) < 1e-3 for m in skip)) if skip else None
            t0 = time.time()
            note = d._edge_break_search(body, size, keep, chamfer, max_len, budget_s)
            if os.environ.get("SCDESIGN_DEBUG"):
                print(f"edge_break worker {body}: {time.time() - t0:.1f} s, {len(calls)} rounds, {note}", file=sys.stderr)
            if isinstance(note, dict):
                note = {**note, "body": body} if "body" in note else note
            return {"calls": calls, "note": note}
    except Exception:                               # noqa: BLE001  (the caller searches it itself)
        return None

class SolidCraftHung(RuntimeError):
    """SolidCraft did not answer one call in its time: not a refusal the edge search can route round (its session
    is stopped, so the next build starts afresh)"""


def _survives(probe) -> bool:
    """``probe()`` run in a forked child: True only if it returns truthy. OCCT's fillet segfaults on some shapes
    (Dec 8: the Microduck's hollowed beak band), which took the whole build down with it; a crash here is a no."""
    if not hasattr(os, "fork"):
        try:
            return bool(probe())
        except Exception:
            return False
    pid = os.fork()
    if pid == 0:
        try:
            ok = bool(probe())
        except BaseException:
            ok = False
        os._exit(0 if ok else 1)
    _, st = os.waitpid(pid, 0)
    return os.WIFEXITED(st) and os.WEXITSTATUS(st) == 0


def planetary(zs: int, zp: int, zr: int, n: int, m: float = 1.0, clearance: float = 0.5) -> dict:
    """a single-stage planetary's layout, refused before any geometry if it cannot exist: the ring must be
    zs + 2 zp, (zs + zr) / n whole (equal spacing assembles), neighbouring planets' tips >= ``clearance`` apart
    (Dec 9: four 24-tooth planets on a 12 sun need 26 mm between centres and have 25.5). Returns {a: the centre
    distance, ratio (sun in, carrier out, ring fixed), planets: [{angle, x, y, phase_deg}] (each planet's tooth
    phase so it meshes the sun and the ring at once, the sun with a tooth on +x), ring_phase_deg}.
    Build the gears with ``Design.spur_gear`` / ``ring_gear`` (a tooth on +x), each planet turned by its phase_deg
    about its own axis"""
    if zr != zs + 2 * zp:
        raise ValueError(f"planetary: the ring must have zs + 2 zp = {zs + 2 * zp} teeth, not {zr}")
    if (zs + zr) % n:
        raise ValueError(f"planetary: (zs + zr) / n = {(zs + zr) / n:g} is not whole: {n} planets cannot be spaced "
                         f"equally and mesh; try n in {[k for k in range(2, 9) if (zs + zr) % k == 0]}")
    a = m * (zs + zp) / 2
    gap = 2 * a * math.sin(math.pi / n) - m * (zp + 2)
    if gap < clearance:
        raise ValueError(f"planetary: neighbouring planets' tips are {gap:.2f} mm apart (need >= {clearance}): "
                         f"fewer planets, or smaller ones")
    planets = []
    for k in range(n):
        th = 360.0 * k / n
        planets.append({"angle": th, "x": a * math.cos(math.radians(th)), "y": a * math.sin(math.radians(th)),
                        "phase_deg": 180.0 / zp + th * (1 + zs / zp)})
    return {"a": a, "ratio": 1 + zr / zs, "planets": planets, "ring_phase_deg": 180.0 / zr, "gap_mm": round(gap, 2)}


def superellipse_section(a: float, zb: float, h: float, n_top: float = 2.5, n_bottom: float = 3.5,
                         k: int = 32, y0: float = 0.0, split: float = 0.4) -> list:
    """a closed shell section in (y, z): half width ``a``, from ``zb`` up ``h``; its lower ``split`` of the height a
    superellipse of exponent ``n_bottom`` (flatter, higher n), the rest of ``n_top`` (rounder, lower n; 2 is an
    ellipse). Exponents under ~2.5 / 3.5 keep corners a 2 mm wall can be offset from."""
    import math
    zc, lo, hi = zb + split * h, split * h, (1 - split) * h
    pts = []
    for i in range(k):
        th = 2 * math.pi * i / k
        c, s_ = math.cos(th), math.sin(th)
        e = n_top if s_ >= 0 else n_bottom
        pts.append((round(y0 + a * math.copysign(abs(c) ** (2 / e), c), 4),
                    round(zc + (hi if s_ >= 0 else lo) * math.copysign(abs(s_) ** (2 / e), s_), 4)))
    return pts


def silhouette_loft(d: "Design", name: Optional[str], x0: float, x1: float, half_width, bottom, top,
                    n_top=2.5, n_bottom=3.5, stations: int = 8, inset: float = 0.0, extend: float = 0.0) -> str:
    """A styled shell drawn as a designer draws one: its plan (``half_width(u)``), its side profile (``bottom(u)``,
    ``top(u)``) and its sections' roundness (``n_top`` / ``n_bottom``: numbers or functions of u), each a function
    of u, 0 at x0 to 1 at x1; lofted along x through ``stations`` sections spaced so neighbours never differ enough to
    fold the loft inside out. ``inset`` > 0: the same shell shrunk by that wall all round (its inside, for hollowing:
    ``d.cut(shell, silhouette_loft(..., inset=2))``); ``extend``: the last section repeated that far past x1 (an
    opening cut through it). A fixed section stretched along a tube cannot draw a head whose top falls away and sides
    bulge (Dec 8: the Microduck's)."""
    f = lambda v, u: v(u) if callable(v) else v
    secs = []
    for i in range(stations):
        u = i / (stations - 1)
        x = x0 + (x1 - x0) * u + (inset if i == 0 else 0.0)
        a, zb, zt = f(half_width, u) - inset, f(bottom, u) + inset, f(top, u) - inset
        secs.append(({"origin": [float(x), 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]},
                     ("spline", superellipse_section(a, zb, zt - zb, f(n_top, u), f(n_bottom, u)))))
    if extend > 0:
        secs.append(({"origin": [float(x1 + extend + inset), 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0],
                      "y_dir": [0.0, 0.0, 1.0]}, secs[-1][1]))
    return d.loft(name, secs)


def hull_outline(circles, step_deg: float = 6.0) -> list:
    """A plate's outline as an engineer draws one: the convex hull of circles (centre (u, v), radius; a radius of 0 is
    a sharp corner), straight lines tangent to each pair, arcs round each circle between them - no kink where an arc
    meets a line. For ``Design.profile(name, hull_outline(...), 0.0, t, plane=...)``: a yoke plate round a joint, a
    bracket between two bosses. Dec 9: a polygon with a large corner radius stood in for a round end and left a
    boot-shaped bulge where its slanted edge met the arc."""
    import numpy as np
    from shapely.geometry import MultiPoint, Point
    pts = []
    for (u, v), r in circles:
        if r <= 0:
            pts.append((u, v))
        else:
            n = max(12, int(360 / step_deg))
            pts += [(u + r * math.cos(2 * math.pi * k / n), v + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    hull = MultiPoint(pts).convex_hull
    out = [(round(x, 4), round(y, 4)) for x, y in list(hull.exterior.coords)[:-1]]
    keep = []                                       # (no three in a row on one line: SolidCraft refuses those)
    for i, p in enumerate(out):
        a, c = out[i - 1], out[(i + 1) % len(out)]
        if abs((p[0] - a[0]) * (c[1] - a[1]) - (p[1] - a[1]) * (c[0] - a[0])) > 1e-6:
            keep.append(p)
    return keep


def hull_profile(circles) -> tuple:
    """``hull_outline`` with true arcs: the polygon of the hull's tangent lines (each vertex where two meet) and each
    vertex's corner radius - its circle's - for ``Design.profile(name, pts, radii, t)``: a fillet tangent to both
    lines at that radius has the circle's centre, so the outline is the exact hull. Circles inside the hull drop
    out. (The polyline hull's 6 deg facets read as cut corners on a render; Dec 9.)"""
    import numpy as np
    from shapely.geometry import MultiPoint
    samples, owner = [], []
    for k, ((u, v), r) in enumerate(circles):
        n = 72
        for j in range(n):
            t = 2 * math.pi * j / n
            samples.append((u + max(r, 1e-6) * math.cos(t), v + max(r, 1e-6) * math.sin(t)))
            owner.append(k)
    hull = list(MultiPoint(samples).convex_hull.exterior.coords)[:-1]
    idx = {p: owner[i] for i, p in enumerate(samples)}
    order = []                                          # (the circles on the hull, counter-clockwise)
    for p in hull:
        k = idx.get(p)
        if k is not None and (not order or order[-1] != k):
            order.append(k)
    if len(order) > 1 and order[0] == order[-1]:
        order.pop()
    if np.cross(np.subtract(hull[1], hull[0]), np.subtract(hull[2], hull[1])) < 0:
        order = order[::-1]                             # (shapely may run clockwise)
    lines = []                                          # (the outer tangent of each consecutive pair)
    for i in range(len(order)):
        (c1, r1), (c2, r2) = circles[order[i]], circles[order[(i + 1) % len(order)]]
        c1, c2 = np.array(c1, float), np.array(c2, float)
        dvec = c2 - c1
        L = np.linalg.norm(dvec)
        e = dvec / L
        nrm = np.array([e[1], -e[0]])                   # (outward for a counter-clockwise hull)
        a = (r1 - r2) / L                               # (the normal tilts by the radius difference)
        nn = a * e + math.sqrt(max(0.0, 1 - a * a)) * nrm
        lines.append((c1 + r1 * nn, c2 + r2 * nn, nn))
    seq = []                                            # (tangent lines in order, with the circle each one leaves)
    for i in range(len(order)):                         # (an arc wider than 90 deg gets tangents at its inner
        n_in, n_out = lines[i - 1][2], lines[i][2]      #  normals: one corner radius per <= 90 deg of arc)
        c, r = circles[order[i]]
        a_in, a_out = math.atan2(n_in[1], n_in[0]), math.atan2(n_out[1], n_out[0])
        span = (a_out - a_in) % (2 * math.pi)
        m = 1 if r <= 0 else max(1, math.ceil(span / (math.pi / 2) - 1e-9))   # (a sharp corner: never split)
        for j in range(1, m):
            ph = a_in + span * j / m
            nj = np.array([math.cos(ph), math.sin(ph)])
            p0 = np.array(c, float) + r * nj
            seq.append((p0, p0 + np.array([-nj[1], nj[0]]), order[i]))
        seq.append((lines[i][0], lines[i][1], None))
    pts = []
    for i in range(len(seq)):                           # (vertex i: where line i-1 meets line i)
        (p1, p2, _), (q1, q2, _) = seq[i - 1], seq[i]
        dp, dq = p2 - p1, q2 - q1
        den = dp[0] * dq[1] - dp[1] * dq[0]
        t = ((q1[0] - p1[0]) * dq[1] - (q1[1] - p1[1]) * dq[0]) / den
        x = p1 + t * dp
        pts.append((round(float(x[0]), 4), round(float(x[1]), 4)))
    res_r = []                                          # (each circle: its split lines' vertices, then the corner
    for k in order:                                     #  where its leaving line starts - all at its radius)
        res_r += [float(circles[k][1])] * (sum(1 for x in seq if x[2] == k) + 1)
    return pts, res_r


def isogrid_cells(outline, cell: float = 24.0, rib: float = 3.0, margin: float = 5.0, keep_out=(),
                   corner: float = 2.0) -> list:
    """the triangles of an isogrid that fit inside ``outline`` (2D points) less ``margin``, away from each
    ``keep_out`` ((x, y), r) circle (bosses, bores) by ``margin``: each cell an equilateral triangle of side ``cell``
    shrunk by half the ``rib`` - the pockets a designer cuts to take weight out of a plate and keep it stiff"""
    import math
    from shapely.geometry import Polygon, Point
    area = Polygon(outline).buffer(-margin)
    for (cx, cy), r in keep_out:
        area = area.difference(Point(cx, cy).buffer(r + margin))
    if area.is_empty:
        return []
    x0, y0, x1, y1 = area.bounds
    h = cell * math.sqrt(3) / 2

    def grid(dx, dy):
        out = []
        j = 0
        y = y0 - h + dy
        while y < y1:
            x = x0 - cell + dx + (cell / 2) * (j % 2)
            while x < x1:
                for tri in (((x, y), (x + cell, y), (x + cell / 2, y + h)),
                            ((x + cell / 2, y + h), (x + cell, y), (x + 1.5 * cell, y + h))):
                    t = Polygon(tri).buffer(-rib / 2, join_style=2)
                    if not t.is_empty and t.area > 0.1 * cell * cell and area.contains(t):
                        out.append([tuple(map(float, q)) for q in list(t.exterior.coords)[:-1]])
                x += cell
            y += h
            j += 1
        return out
    # (the grid placed as a designer lays it out: the offset that fills the region with the most whole cells)
    return max((grid(cell * i / 6, h * k / 4) for i in range(6) for k in range(4)), key=len)


def isogrid_nodes(cells, outline, rib: float, node_r: float, margin: float, keep_out=()) -> list:
    """the grid's nodes (where the cells' corners meet) that a relief hole of ``node_r`` fits at: inside the outline
    less the margin, clear of the cells by half a rib and of the keep-outs - as a perforated plate is drawn"""
    from shapely.geometry import Point, Polygon
    area = Polygon(outline).buffer(-margin)
    for (cx, cy), r in keep_out:
        area = area.difference(Point(cx, cy).buffer(r + margin))
    tris = [Polygon(c) for c in cells]
    corners = [(x, y) for c in cells for x, y in c]
    groups = []                                      # (a node: the corners of neighbouring cells around it)
    for x, y in corners:
        for g in groups:
            if (g[0][0] - x) ** 2 + (g[0][1] - y) ** 2 < (2.2 * rib) ** 2:   # (corners around a node stand a
                #   rib back from it each, ~1.7 ribs apart)
                g.append((x, y))
                break
        else:
            groups.append([(x, y)])
    out = []
    for vs in groups:
        cx, cy = sum(v[0] for v in vs) / len(vs), sum(v[1] for v in vs) / len(vs)
        hole = Point(cx, cy).buffer(node_r)
        if len(vs) >= 2 and area.contains(hole) and all(t.distance(hole) >= max(0.8, rib * 0.2) for t in tris):
            out.append((cx, cy))
    return out


def lighten(d: "Design", body: str, outline, plane: dict, depth: float, cell: float = 24.0, rib: float = 3.0,
            margin: float = 5.0, keep_out=(), corner: float = 2.0, node_r: float = 0.0) -> int:
    """cut an isogrid of rounded triangular pockets ``depth`` deep into ``body`` inside ``outline`` (sketch
    coordinates of ``plane``, whose normal points INTO the part), each a feature cut - weight out, stiffness kept,
    the look of an engineered part (Dec 9, the owner: 'people put patterns on parts to reduce weight, like
    triangular patterns'). Returns the number of pockets."""
    cells = isogrid_cells(outline, cell, rib, margin, keep_out, corner)
    for c in cells:
        d.profile(None, c, [corner] * len(c), depth, plane=plane, into=body, op="cut")
    if node_r > 0:                                   # (relief holes at the nodes, as a perforated plate has: the web's
        for x, y in isogrid_nodes(cells, outline, rib, node_r, margin, keep_out):   # junctions lightened, no
            d.profile(None, [(x - node_r, y - node_r), (x + node_r, y - node_r), (x + node_r, y + node_r),  # stress
                             (x - node_r, y + node_r)], [node_r * 0.999] * 4, depth, plane=plane, into=body,  # knot)
                      op="cut")
    return len(cells)


def look(c) -> dict:
    """appearance.assign's look for a colour: "#rrggbb", or "#rrggbbaa" for a see-through body (a smoked visor: the
    printed head's is clear, Dec 19) - the alpha as SolidCraft's opacity, carried into its GLB and the studio render"""
    c = str(c)
    if c.startswith("#") and len(c) == 9:
        return {"color": c[:7], "opacity": round(int(c[7:], 16) / 255.0, 3)}
    return {"color": c}


STUDIO = {"shell": "#eeece8", "bracket": "#5d6168", "bought": "#1b1c1f", "steel": "#a9adb2", "dark": "#2c2f33"}
#   (the default palette, by what a part is made of - covers and shells a calm warm white, machined brackets gunmetal,
#    motors and fasteners near-black, rails and gears steel; an accent only on something small, if at all. Dec 9:
#    saturated colour on whole parts read as a toy - the owner: "think more")
BODY_COLOR, BOUGHT_COLOR = STUDIO["shell"], STUDIO["bought"]          # (every design coloured in SolidCraft itself: made parts
BOUGHT_PREFIXES = ("motor", "flange", "screw", "brg", "rail", "carriage", "bearing", "nut", "washer")   # warm
#   white, bought parts graphite - Dec 9, the owner: "SolidCraft also not coloured")


UNION_WARN = 3                                         # (a made part fused from this many separate bodies: noted)


def view_solid(d: "Design", name: Optional[str], side=None, plan=None, front=None, pad: float = 2.0) -> str:
    """A part as an engineer drafts it: its outlines in up to three views, each ``(points, radii)`` with every
    corner's radius (inside corners too: the bend of a bracket, the root of an arm) - ``side`` in (x, z), ``plan``
    in (x, y), ``front`` in (y, z) - each extruded through the part and intersected: one solid whose transitions are
    drawn, not a union of blocks. A design arc goes in ONE view (a round end in plan, a root in side); the edges'
    rounding is ``edge_break`` after - the same round drawn in two views meets itself in a diagonal mitre (the YAM
    wrist's R14 in side and front, Dec 9). Cut pockets and holes after.
    Dec 9: the YAM copy's yoke as two views built in 4.6 s with every edge a designed round, where lofted shells
    unioned left creases SolidCraft could not fillet (1 of 5)."""
    import numpy as np
    views = {k: v for k, v in (("side", side), ("plan", plan), ("front", front)) if v is not None}
    if len(views) < 2:
        raise ValueError("view_solid: two views at least")
    ext = {"x": [], "y": [], "z": []}
    for k, (pts, _r) in views.items():
        a = np.asarray(pts, float)
        u, v = {"side": ("x", "z"), "plan": ("x", "y"), "front": ("y", "z")}[k]
        ext[u] += [a[:, 0].min(), a[:, 0].max()]
        ext[v] += [a[:, 1].min(), a[:, 1].max()]
    lo = {k: min(v) - pad for k, v in ext.items() if v}
    hi = {k: max(v) + pad for k, v in ext.items() if v}
    bodies = []
    for k, (pts, radii) in views.items():
        if k == "side":
            pl = {"origin": [0.0, hi["y"], 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}  # (toward -y)
            t = hi["y"] - lo["y"]
        elif k == "plan":
            pl = {"origin": [0.0, 0.0, lo["z"]], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}  # (toward +z)
            t = hi["z"] - lo["z"]
        else:
            pl = {"origin": [lo["x"], 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}  # (toward +x)
            t = hi["x"] - lo["x"]
        bodies.append(d.profile(None, pts, radii, t, plane=pl))
    out = bodies[0]
    for b_ in bodies[1:]:                               # (one at a time: intersect with several tools takes their union)
        out = d.intersect(out, b_)
    return d.rename(out, name) if name else out


def link_curves(stations):
    """the outlines of a link drawn as an engineer sketches one: ``stations`` [{"x", "yc", "hw", "zb", "zt"}] along the
    link (its centreline's y, half width, bottom and top), joined by shape-preserving curves (PCHIP: smooth, no
    overshoot past a station). Returns (x0, x1, f) with f(x) -> (yc, hw, zb, zt)."""
    import numpy as np
    from scipy.interpolate import PchipInterpolator
    st = sorted(stations, key=lambda s_: s_["x"])
    xs = np.array([s_["x"] for s_ in st], float)
    fs = {k: PchipInterpolator(xs, [float(s_[k]) for s_ in st]) for k in ("yc", "hw", "zb", "zt")}
    return float(xs[0]), float(xs[-1]), (lambda x: tuple(float(fs[k](x)) for k in ("yc", "hw", "zb", "zt")))


def link_sketch(stations, path, title: str = "link") -> str:
    """the 2D design of a link before any 3D: its side (top / bottom) and plan (width about its centreline) outlines
    from the same curves ``link_shell`` lofts, drawn as a sketch with the stations marked - judge the proportions
    here, as a designer does on paper (Dec 9, the owner: draw it in 2D first)"""
    import numpy as np
    from PIL import Image, ImageDraw
    x0, x1, f = link_curves(stations)
    xs = np.linspace(x0, x1, 200)
    v = np.array([f(x) for x in xs])
    W, H, m = 1400, 900, 60
    sx = (W - 2 * m) / (x1 - x0)
    zmin, zmax = float(v[:, 2].min()), float(v[:, 3].max())
    ymin, ymax = float((v[:, 0] - v[:, 1]).min()), float((v[:, 0] + v[:, 1]).max())
    sc = min(sx, (H / 2 - 2 * m) / max(zmax - zmin, 1), (H / 2 - 2 * m) / max(ymax - ymin, 1))
    im = Image.new("RGB", (W, H), "white")
    dr = ImageDraw.Draw(im)
    X = lambda x: m + (x - x0) * sc
    side = lambda z: H / 2 - m - (z - zmin) * sc
    plan = lambda y: H - m - (y - ymin) * sc
    for (a, b), col in (((2, 3), (30, 30, 40)),):
        dr.line([(X(x), side(z)) for x, z in zip(xs, v[:, a])], fill=col, width=2)
        dr.line([(X(x), side(z)) for x, z in zip(xs, v[:, b])], fill=col, width=2)
    dr.line([(X(x), plan(y)) for x, y in zip(xs, v[:, 0] - v[:, 1])], fill=(30, 30, 40), width=2)
    dr.line([(X(x), plan(y)) for x, y in zip(xs, v[:, 0] + v[:, 1])], fill=(30, 30, 40), width=2)
    dr.line([(X(x), plan(y)) for x, y in zip(xs, v[:, 0])], fill=(160, 160, 170), width=1)
    for s_ in stations:
        dr.line([(X(s_["x"]), side(s_["zt"])), (X(s_["x"]), side(s_["zb"]))], fill=(200, 90, 40), width=1)
        dr.line([(X(s_["x"]), plan(s_["yc"] + s_["hw"])), (X(s_["x"]), plan(s_["yc"] - s_["hw"]))],
                fill=(200, 90, 40), width=1)
    dr.text((10, 10), f"{title}: side (top / bottom)", fill=(60, 60, 60))
    dr.text((10, H / 2 + 10), f"{title}: plan (width about the centreline)", fill=(60, 60, 60))
    im.save(path)
    return str(path)


def link_shell(d: "Design", name: Optional[str], stations, n: float = 2.8, sections: Optional[int] = None, k: int = 32,
               rails: bool = False, axis: str = "x") -> str:
    """A link as one continuous sculpted shell lofted from its 2D design (``link_curves``: side, plan and centreline
    outlines through ``stations``) - housings, waist and the flare between them one surface, not blocks unioned
    (Dec 9: the YAM copy's links read as boxes; the owner: "the worst cad"). Sections are superellipses of
    roundness ``n`` (2 = ellipse, 4+ = boxy), spaced closer where the outlines change fast. Cut the motor pockets and
    bolt holes after; see ``link_sketch`` to judge the design in 2D first. ``axis`` "y": lofted along world y (the
    stations' "x" a position in y, "yc" / "hw" across world x) - a clevis's bridge and far tine; "z": an upright
    (its "x" a height, "yc" / "hw" across world x, "zb" / "zt" its extent in world y)."""
    import numpy as np
    x0, x1, f = link_curves(stations)
    xs = np.linspace(x0, x1, 400)
    v = np.array([f(x) for x in xs])
    change = np.abs(np.gradient(v, xs, axis=0)).sum(1) + 0.02     # (stations denser where the outlines turn)
    cdf = np.concatenate([[0], np.cumsum((change[1:] + change[:-1]) / 2 * np.diff(xs))])
    if sections:
        at = np.interp(np.linspace(0, cdf[-1], sections), cdf, xs)
    else:                                                  # (None: a section on every station and between each
        sx = sorted(s_["x"] for s_ in stations)            #  pair - the shell hits the drawn outlines there)
        at = np.array(sorted(set(sx) | {(a_ + b_) / 2 for a_, b_ in zip(sx, sx[1:])}))
    secs = []
    for x in at:
        yc, hw, zb, zt = f(x)
        secs.append(({"origin": [float(x), 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
                     if axis == "x" else       # (axis "y": the stations' x runs along world y, yc / hw across x -
                     {"origin": [0.0, float(x), 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}  # a bridge;
                     if axis == "y" else       #  axis "z": along world z, yc / hw across x, zb / zt across y)
                     {"origin": [0.0, 0.0, float(x)], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]},
                     ("spline", superellipse_section(max(hw, 0.5), zb, max(zt - zb, 1.0), n, n, k=k, y0=yc,
                                                     split=0.5))))
    if not rails:
        return d.loft(name, secs)
    # the drawn outlines as guide rails (top, bottom, both sides: each section passes through them). Off by default:
    # SolidCraft 0.55's railed loft ran past 150 s on a forearm; a section on every station and midpoint (32-point
    # splines: 72-point ones failed its surface check past 7 sections) hits the outlines in ~2 s instead
    xr = np.unique(np.round(np.concatenate([np.linspace(x0, x1, 25), at]), 6))   # (through every section)
    xr = xr[np.concatenate([[True], np.diff(xr) > 2.0]) | np.isin(xr, np.round(at, 6))]
    sp = [superellipse_section(max(hw, 0.5), zb, max(zt - zb, 1.0), n, n, k=72, y0=yc, split=0.5)
          for yc, hw, zb, zt in (f(x) for x in xr)]          # (the sections' own points, to the bit)
    rl = [[(float(x), *pts[i]) for x, pts in zip(xr, sp)] for i in (18, 54, 0, 36)]   # (top, bottom, sides)
    return d.loft(name, secs, rails=rl)


def link_beam(d: "Design", name: Optional[str], p0, p1, size0, size1=None, waist: float = 0.78, n: float = 2.6,
              up=(0.0, 0.0, 1.0), stations: int = 5) -> str:
    """A robot link's beam as a product's, not a bar: a rounded (superellipse, ``n``) section lofted straight from p0
    to p1, ``size`` = (width, height) at each end (height along ``up``), narrowed to ``waist`` of that in the middle -
    the section of I2RT's YAM and OpenArm links (Dec 9: our copies were 6 mm plates and boxes beside them). Fuse it
    with a cap coaxial with each motor housing (they turn about their own axis, so their gaps never close) and cut
    each housing's pocket; ``edge_break`` last."""
    import numpy as np
    p0, p1 = np.array(p0, float), np.array(p1, float)
    t = (p1 - p0) / np.linalg.norm(p1 - p0)
    yv = np.array(up, float) - np.dot(up, t) * t
    if np.linalg.norm(yv) < 1e-6:
        raise ValueError("link_beam: 'up' must not lie along the beam")
    yv /= np.linalg.norm(yv)
    xv = np.cross(yv, t)
    size1 = size1 or size0
    secs = []
    for i in range(stations):
        u = i / (stations - 1)
        k = 1.0 - (1.0 - waist) * math.sin(math.pi * u)
        w, h = ((1 - u) * size0[0] + u * size1[0]) * k, ((1 - u) * size0[1] + u * size1[1]) * k
        o = p0 + (p1 - p0) * u
        secs.append(({"origin": [float(c) for c in o], "x_dir": [float(c) for c in xv], "y_dir": [float(c) for c in yv]},
                     ("spline", superellipse_section(w / 2, -h / 2, h, n, n, k=72, split=0.5))))
    return d.loft(name, secs)


_ASSEMBLED: set = set()                              # assemblies built in this process (assembly)


def mirror_file(path, plane="XZ") -> list:
    """a saved part file mirrored in place: every body mirrored across ``plane`` (its own frame), the originals removed,
    the mirrors given their names - the other hand of a part (a right arm's links from the left's). Place it with
    ``mirrored_placement``. Why: the bimanual's right arm was the left turned 180 deg - its yoke's motor back faced
    forward where the left's faced back, its elbow motor inboard (the owner, Dec 11). Returns the bodies' names"""
    s = scraft.Session(design=Path(path))
    try:
        cl = s.execute("component.list")
        names = [b for c in (cl.get("components", cl) if isinstance(cl, dict) else cl) for b in (c.get("bodies") or [])]
        if not names:
            names = list((s.execute("body.list") or {}).get("bodies") or [])
        names = [n["name"] if isinstance(n, dict) else n for n in names]
        for n in names:                                # (the originals renamed first: a removed body keeps its name
            s.execute("body.rename", body=n, name=n + "__l")   # reserved, so the mirror could not take it)
        r = s.execute("solid.mirror", bodies=[n + "__l" for n in names], plane=plane)
        made = (r or {}).get("created_bodies") or []
        s.execute("solid.remove", bodies=[n + "__l" for n in names])
        for old, new in zip(names, made):
            s.execute("body.rename", body=new, name=old)
        s.save(Path(path))
    finally:
        s.close()
    return names


def mirrored_placement(M):
    """the placement of a mirrored part (mirror_file) that mirrors the left one placed by ``M`` across the world's XZ
    plane: Mw . M . Md - a proper rotation (both mirrors cancel), so SolidCraft can place it; a part symmetric about its
    own XZ plane (a motor about its axis) needs no mirrored file"""
    import numpy as _np
    Mw = _np.diag([1.0, -1.0, 1.0, 1.0])
    return Mw @ _np.asarray(M, float) @ Mw


def assembly(out_path, build_part, names: Sequence[str], params: Optional[dict] = None, connect: bool = False,
             log: bool = False, instances: Optional[dict] = None, colors: Optional[dict] = None,
             joints: Optional[list] = None, ground: Optional[str] = None) -> list:
    """The default shape of a SolidCraft build (the fast one): the design as linked parts. ``build_part((name, target,
    log))``, a top-level function of the build script, draws the part ``name`` into ``Design(target=target)`` and
    saves it there; every part is built in a process of its own at once (all the cores), each with its own warm
    server and journal, so an edit rebuilds only the parts it touches. The parts are then placed, as drawn, into the
    design at ``out_path`` (grounded, their bodies keeping their names) with ``params`` declared on it. Returns the
    notes. The Microduck as one 730-feature design took 216 s cold and replayed most of it on an early edit (Dec 8).

        def build(out_path, connect=False, log=False):
            return scdesign.assembly(out_path, build_part, ["body", "leg_left", "leg_right", "head"], STAND_PARAMS)"""
    out_path = Path(out_path).resolve()
    side = scraft.sidecar(out_path) / "linked"
    side.mkdir(parents=True, exist_ok=True)
    notes = []
    jobs = [(nm, str(side / f"{nm}.sc"), log) for nm in names]
    t_asm = time.time()
    warm = str(out_path) in _ASSEMBLED                 # (no switch back to the slow path: the owner, Dec 10)
    if warm:
        got_all = []
        for j in jobs:
            t_j = time.time()
            got_all.append(build_part(j))           # (a process that built it before - the warm worker, --watch, the
            if os.environ.get("SCDESIGN_DEBUG"):
                print(f"[assembly] {j[0]}: {time.time() - t_j:.2f} s", file=sys.stderr)
    else:                                            #  viewer - keeps each part's server connected: an unchanged part
        got_all = in_processes(build_part, jobs)     #  0.04 s here against ~1.2 s in a fresh process; Dec 9)
    _ASSEMBLED.add(str(out_path))
    if os.environ.get("SCDESIGN_DEBUG"):
        print(f"[assembly] parts {'in this process' if warm else 'in processes'}: {time.time() - t_asm:.2f} s",
              file=sys.stderr)
    for got in got_all:
        notes += [n for n in (got or []) if n not in notes]
    t_parts = time.time() - t_asm
    _ROUND_PARTS.clear()
    for nm, tgt, _l in jobs:
        f_ = scraft.sidecar(Path(tgt)) / "build_time.txt"
        try:
            _ROUND_PARTS[nm] = float(f_.read_text()) if f_.exists() and f_.stat().st_mtime >= t_asm - 1 else 0.0
        except ValueError:
            pass
    # the assembly itself (placements, joints, parameters) is made again only when what defines it changed: unchanged,
    # the saved design refreshes its links to the rebuilt parts and is saved - seconds, where making ~50 placements and
    # ~50 joints again took ~60 s every round however small the edit (Dec 10, the owner: "what would even be the
    # motivation for a non fast path ... remove any non fast path")
    key = hashlib.sha1(json.dumps([list(names), params, instances, joints, ground], sort_keys=True,
                                  default=str).encode()).hexdigest()   # (colours not in it: a colour change is
    #   re-painted on the fast path in seconds - in the key it made the whole assembly again, ~100 s, Dec 11)
    kf = scraft.sidecar(out_path) / "assembly_key.txt"
    src = {inst[0]: side / f"{nm}.sc" for nm in (instances or {}) for inst in instances[nm]}   # (occurrence -> its file)
    src.update({nm: side / f"{nm}.sc" for nm in names if nm not in (instances or {})})

    def _relink_empty(s):
        """a linked part SolidCraft left without bodies (update_links called it 'unchanged'; the bimanual's shoulders
        and v2's wrist bracket came in empty and every check passed without them) relinked from its file -> the names
        still empty after that"""
        cl = s.execute("component.list")
        cl = cl.get("components", cl) if isinstance(cl, dict) else cl
        empty = [c.get("name") for c in cl or [] if isinstance(c, dict) and c.get("occurrences") and
                 c.get("features") and not c.get("bodies") and not c.get("children")]
        still = []
        for nm in empty:
            if nm in src:
                s.execute("component.relink", component=nm, path=str(src[nm]))
                if not s.execute("component.properties", component=nm).get("body_count"):
                    still.append(nm)
            else:
                still.append(nm)
        return still
    if not connect and Path(out_path).exists() and kf.exists() and kf.read_text() == key:
        t0 = time.time()
        s = scraft.Session(design=Path(out_path))
        try:                                           # (a refresh that left a part empty or failed is no fast path:
            r = s.execute("component.update_links")    #  the shoulder's link came back empty and every check passed
            empty = _relink_empty(s)                   #  without it - relinked, else the assembly made again)
            ok = not (r or {}).get("failed") and not empty
            if ok and colors:                          # (the palette re-applied to the occurrences' bodies there)
                have = set()
                for c_ in (s.execute("component.list") or {}).get("components", []):
                    have.update(c_.get("bodies") or [])
                by = {}
                for b_, c_ in colors.items():
                    if b_ in have:
                        by.setdefault(c_, []).append(b_)
                for c_, bs in by.items():
                    s.execute("appearance.assign", bodies=bs, **look(c_))
            if ok:                                     # (the parts' placement probes out of sight here too: the refresh
                pr_ = set()                            #  showed the upper arm's screw probes as a dot in the air, Dec 19)
                for c_ in (s.execute("component.list") or {}).get("components", []):
                    pr_.update(b_ for b_ in (c_.get("bodies") or []) if "#probe" in str(b_))
                if pr_:
                    try:
                        s.execute("browser.visibility", visible=False, items=sorted(pr_))
                    except Exception:
                        pass
                s.save(out_path)
        finally:
            s.close()
        if ok:
            _round_time(t_parts, time.time() - t0, reused=True)
            return notes
        print(f"[assembly] link refresh left {empty or (r or {}).get('failed')}: made again", file=sys.stderr)
    t0 = time.time()
    d = Design(target=out_path, connect=connect, log=log)
    if colors:                                         # (the parts' palette on the assembly's occurrences too: one
        d.colors = dict(colors)                        #  palette, the file opening as the parts are painted)
    for k, v in (params or {}).items():             # (a value, or (value, unit): NOTCH 0 unitless is (0, ""))
        d.param(k, *v) if isinstance(v, tuple) else d.param(k, v)
    links = {}
    instances = instances or {}                     # {group: [(name, translate, axis, angle)]}: a group built once
    for nm in [n for n in names if n in instances]:  #  and placed as each name (a bought motor at every joint: one
        for inst, tr, axis, ang in instances[nm]:    #  import in SolidCraft however many joints use it); first, so
            d.place(side / f"{nm}.sc", inst, translate=tr, axis=axis, angle=ang, origin=tr)   # a group's stale
            d.run("occurrence.ground", occurrence=f"{inst}:1", grounded=not joints)          # bodies never clash
    inst_meta = {i[0]: dict(d.meta.get(i[0]) or {}) for nm in instances for i in instances[nm]}
    for nm in [n for n in names if n not in instances]:
        d.adopt(side / f"{nm}.sc")
        d.place(side / f"{nm}.sc", nm, keep_names=True)
        d.run("occurrence.ground", occurrence=f"{nm}:1", grounded=not joints or nm == ground)
        pf = scraft.sidecar(side / f"{nm}.sc") / "params.json"
        own = set(json.loads(pf.read_text())) if pf.exists() else set()
        if own & set(params or {}):
            links[nm] = sorted(own & set(params or {}))
    gears = [j for j in (joints or []) if j.get("type") == "gear"]   # (couplings: made after the joints they tie)
    js_ = [j for j in (joints or []) if j.get("type") != "gear"]   # (rigid first, then the revolutes from the tip back to the base:
    depth = {ground: 0} if ground else {}             # (each part's depth from the ground, by the joints' tree: the
    for _ in range(len(js_) + 1):                      #  moving joints made deepest first - the order the list gave was
        for j in js_:                                  #  trusted before, and a lift's sliders appended last were made
            if j["parent"] in depth and j["child"] not in depth:   # first, carrying the torso up before the arms'
                depth[j["child"]] = depth[j["parent"]] + 1         # joints were made, Dec 11)
    moving = [j for j in js_ if j.get("type") != "rigid"]
    moving = sorted(moving[::-1], key=lambda j: -depth.get(j["child"], 0))   # (stable: ties keep tip -> base)
    js_ = ([j for j in js_ if j.get("type") == "rigid"] +   # each made while its two parts are still where they were
           moving)                                     # drawn - a frame is given in world, and a joint made
    #   base-first swung the next part away from it before its own joint was made; joints list base -> tip)
    for j in js_:                                    # the parts joined as a CAD engineer joins them (Fusion-style):
        zz = [float(c) for c in j["axis"]]           # each part drawn once
        xx = [1.0, 0.0, 0.0] if abs(zz[0]) < 0.9 * (sum(c * c for c in zz) ** 0.5) else [0.0, 1.0, 0.0]
        fr = {"origin": [float(c) for c in j["origin"]], "z": zz, "x": [float(c) for c in j.get("x", xx)]}
        #   (the frame's x given, the same both sides: left out, SolidCraft picked each side's own and a rigid joint
        #    turned a motor 90 deg off its link - Dec 10)
        kw = {}                                      #  at the zero pose; a revolute joint at each axis, its angle the
        if j.get("type", "revolute") == "revolute" and j.get("value", "0 deg") is not None:  #  parameter's expression -
            kw["value"] = j.get("value", "0 deg")    #  a pose is the parameters, SolidCraft places the parts (parts posing themselves by
            if j.get("limits"):                      #  parameters came apart in a new pose; the owner: "use proper
                kw["limits"] = [[f"{j['limits'][0]} deg", f"{j['limits'][1]} deg"]]   # joints like Fusion 360")
        if j.get("type") == "slider" and j.get("value") is not None:   # (a slider: its distance the parameter's
            kw["value"] = j["value"]                 #  expression - a lift's stages, mm; limits in mm)
            if j.get("limits"):
                kw["limits"] = [[f"{j['limits'][0]} mm", f"{j['limits'][1]} mm"]]
        if j.get("type", "revolute") == "revolute":
            kw["angle"] = 0                          # (SolidCraft's default is "a half turn where that turns b less": the
            #   bimanual's elbow came out 180 deg off its drawn pose, every pose bending the forearm into the upper arm -
            #   the owner caught it, Dec 10. At 0 the child is where it was drawn.)
        kw["flip"] = bool(j.get("flip", True))     # (one frame given both sides, where the parts are: flip keeps the
        #   child in place - unflipped, SolidCraft mates the frames face to face and turns the child over the joint)
        d.run("joint.create", type=j.get("type", "revolute"), name=j.get("name"),
              a={"occurrence": f"{j['parent']}:1", "frame": fr}, b={"occurrence": f"{j['child']}:1", "frame": fr}, **kw)
    for g_ in gears:                                 # a gear pair: joint b driven by joint a (opposite turn unless
        d.run("joint.gear", a=g_["a"], b=g_["b"], ra=g_.get("ra", 1.0), rb=g_.get("rb", 1.0),   # internal) - meshed
              internal=bool(g_.get("internal", False)))   # fingers, a gear train: one parameter drives both
    for k, v in inst_meta.items():                   # (after the groups' meta: a group's stale entry for a part it
        d.meta[k] = v                                #  no longer holds hid an instance's record; Dec 9)
    d.save(out_path)
    # each assembly parameter a part also declares is pushed into it when it changes (scraft: SolidCraft's link
    # overrides take values, not the assembly's expressions: component.set_link_parameters, 0.02 s a part)
    (scraft.sidecar(out_path) / "links.json").write_text(json.dumps(links, indent=1, sort_keys=True))
    notes += [n for n in d.notes if n not in notes]
    d.close()
    s = scraft.Session(design=Path(out_path))          # (made, then the same check: an empty part relinked and saved)
    try:
        still = _relink_empty(s)
        s.save(out_path)
    finally:
        s.close()
    if still:
        raise RuntimeError(f"assembly: these parts came in empty and would not relink: {still}")
    kf.write_text(key)
    _round_time(t_parts, time.time() - t0, reused=False)
    return notes


_CMD_T: dict = {}


def _print_cmd_times():
    if _CMD_T:
        top = sorted(_CMD_T.items(), key=lambda kv: -kv[1][1])[:10]
        print("SC_TIMES by command: " + ", ".join(f"{k} {n}x {t:.1f} s" for k, (n, t) in top), file=sys.stderr)


import atexit as _atexit                              # noqa: E402
_atexit.register(_print_cmd_times)

ROUND_LIMIT_S = 30.0                                   # (the owner's round: ~30 s, a requirement, not a target)


_ROUND_PARTS = {}                                      # this round's part build times (their build_time.txt)


def _round_time(t_parts: float, t_asm: float, reused: bool) -> None:
    """every assembly build says where its time went, and says so loudly past the owner's 30 s round - a slow path
    nobody notices is how rounds drifted to 95 s"""
    tot = t_parts + t_asm
    msg = (f"[assembly] parts {t_parts:.1f} s, assembly {'links refreshed' if reused else 'made'} {t_asm:.1f} s, "
           f"total {tot:.1f} s")
    if tot > ROUND_LIMIT_S:
        slow = "parts" if t_parts >= t_asm else ("assembly (placements / joints changed)" if not reused else "links")
        msg += f"  OVER THE {ROUND_LIMIT_S:.0f} s ROUND - slowest: {slow}"
        if _ROUND_PARTS:                               # (named, with times: the fix is the next task, before any design
            top = sorted(_ROUND_PARTS.items(), key=lambda kv: -kv[1])[:5]   # work - the owner, Dec 11: rounds drifted
            msg += ("\n[assembly] SPEED IS THE NEXT TASK" if tot > 5 * ROUND_LIMIT_S else   # to 440 s while the line
                    "\n[assembly] a little over - when convenient") + " - slowest parts: " + ", ".join(   # (~30 s
                f"{k} {v:.0f} s" for k, v in top) + (   # is the aim, not a hard line: past 60 it is the next task)
                "; assembly remade: placements / joints changed (every occurrence and joint made again)"
                if not reused and t_asm > ROUND_LIMIT_S / 2 else "")
    print(msg, file=sys.stderr)


def in_processes(fn, jobs, workers: int | None = None) -> list:
    """``[fn(j) for j in jobs]``, each in a process of its own (all the cores: the edge search is Python geometry
    work, which threads run one at a time). ``fn`` is a top-level function of a build script (from_script loads
    the script under no importable name, so each process loads it again by its path); every job and result is
    pickled. A build script builds each leg's linked designs this way:

        done = scdesign.in_processes(build_leg, legs)"""
    jobs = list(jobs)
    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor
    n = workers or int(os.environ.get("SC_JOBS", "0")) or min(len(jobs), os.cpu_count() or 1)
    with ProcessPoolExecutor(max_workers=n, mp_context=mp.get_context("spawn"), initializer=_worker_init,
                             initargs=(os.getpid(),)) as ex:
        return list(ex.map(_call_in_script, [(fn.__globals__["__file__"], fn.__name__, j) for j in jobs]))


def _worker_init(parent: int) -> None:
    """a build's worker exits with its build: a killed build's orphaned workers kept their parts' server locks and
    every later build waited on them forever at 0 % CPU (Dec 10: 16 orphans, a bimanual build hung)"""
    import threading

    def watch():
        while True:
            if os.getppid() != parent:
                os._exit(1)
            time.sleep(0.5)
    threading.Thread(target=watch, daemon=True).start()


def _call_in_script(job):
    path, name, arg = job
    import types
    mod = types.ModuleType(f"_scjob_{Path(path).stem}")
    mod.__file__ = path
    sys.path.insert(0, str(Path(path).parent))
    exec(compile(Path(path).read_text(), path, "exec"), mod.__dict__)
    return getattr(mod, name)(arg)


BUILD_SECONDS: dict = {}                             # from_script: how long each design's last build took


_PROGRAMS: dict = {}                                 # program file -> (its content's hash, its namespace)


def program(path, name: str = "__prometheus_occ__"):
    """A harness program run once for its numbers, profiles and part shapes (a build script that draws a plain
    build123d program's parts in SolidCraft: ``g = scdesign.program(".../cycloidal_actuator.py")``, then
    ``g.HOUSING_R``, ``g.parts["stator"]``). Kept for as long as this process lives, while the file is unchanged: in
    a warm session (agent_build's next rounds) an edit to the build script does not run the program again (the
    cycloidal actuator's: 20 s of its 23 s rebuild). The namespace comes back as an object with its names as
    attributes."""
    path = Path(path).resolve()
    src = path.read_text()
    h = hashlib.sha256(src.encode()).hexdigest()
    got = _PROGRAMS.get(str(path))
    if got is not None and got[0] == h:
        return got[1]
    ns = {"__name__": name, "__file__": str(path)}
    exec(compile(src, path.name, "exec"), ns, ns)
    g = type("P", (), ns)
    _PROGRAMS[str(path)] = (h, g)
    return g
