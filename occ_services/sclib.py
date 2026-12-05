"""The harness's modelling helpers (``pcad``) in SolidCraft: everything a plain Prometheus program draws, as
``scdesign.Design`` methods. Each is a SolidCraft feature with history where SolidCraft can express it (a sketch and
an extrude, a revolve, a Hole, a Thread, a Gear, a Coil, a pattern), so the person edits its dimensions in the app
and ``scraft.parts(..., NAME=value)`` follows a parameter; where SolidCraft has no feature for a shape (a spoked
ring's rounded windows, a helmet shell, a freeform blend), ``pcad_part`` inserts pcad's own body in place, exact.

Every helper takes pcad's arguments and draws pcad's geometry (the same frame: axis Z, standing on z = 0, centred in
XY unless pcad says otherwise), so a SolidCraft program and a build123d program of the same design agree part for
part (tests/test_solidcraft_helpers.py: each helper against pcad by volume and bounding box). The helpers that
return a body name take ``name`` first, as the other ``Design`` methods do; the ones that change a body (holes,
threads, text, a D-bore) take the body first and return it.

The ones SolidCraft draws differently are said so in their docstrings: a gear's teeth are SolidCraft's own involute
(``gear.insert``: a tooth centred on +X as pcad's), a thread is SolidCraft's thread service's (pcad's is a stand-in
V), text is SolidCraft's font. They are the better model each time; the volumes agree within a few percent.
"""

from __future__ import annotations

import math
from typing import Any, Callable, Optional, Sequence

Num = Any                                   # a number or a SolidCraft expression string

XY = {"origin": [0.0, 0.0, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}


def _v(x: Num):
    if isinstance(x, (int, float)) and not isinstance(x, bool):
        return float(x)
    return str(x)


def _p3(p: Sequence[Num]):
    return [_v(c) for c in p]


def _num(x) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _xy_plane(z0: Num, center=(0.0, 0.0)) -> dict:
    """the XY plane at height z0, its origin at (cx, cy): numbers only"""
    return {"origin": [float(center[0]), float(center[1]), float(z0)], "x_dir": [1.0, 0.0, 0.0],
            "y_dir": [0.0, 1.0, 0.0]}


def _xz_plane(at=(0.0, 0.0, 0.0)) -> dict:
    """build123d's Plane.XZ through ``at``: sketch x = world X, sketch y = world Z (its normal -Y)"""
    return {"origin": [float(c) for c in at], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}


def _deg(a: Num):
    return f"{float(a)!r} deg" if _num(a) else a


class Library:
    """Mixed into ``scdesign.Design``: pcad's helpers as SolidCraft features. Uses Design's primitives, booleans,
    ``profile`` / ``revolve``, ``fillet``, ``move``, ``pattern_circular``, ``shape`` and ``body_shape``."""

    # ---- sketch plumbing -----------------------------------------------------------------------------------------
    def _hold(self, made, fix_all: bool = True):
        """fix the points a drawing command made (SolidCraft keeps only expression points), then solve and refuse a
        sketch left free (it would move when a parameter changes)"""
        cr = (made or {}).get("created") or {}
        pts = cr.get("points") or []
        if pts and fix_all:
            self.run("sketch.constraint.fix", entities=pts, fixed=True)
        st = self._io({"x": "sketch.solve"}, lambda: self.s.execute("sketch.solve"))
        dof = (st or {}).get("dof") if isinstance(st, dict) else None
        if dof not in (0, None):
            import scraft
            raise scraft.SolidCraftError(f"sketch left with {dof} degrees of freedom: it would move when a parameter "
                                         f"changes")
        return cr

    def _extrude(self, sk: str, name: Optional[str], distance: Num, direction: str = "positive",
                 operation: Optional[str] = None, targets: Optional[Sequence[str]] = None, feature=None,
                 through_all: bool = False) -> Optional[str]:
        """extrude a finished sketch: a new body (returns its name), or a join / cut into ``targets``"""
        kw = {}
        if operation:
            kw["operation"] = operation
            kw["targets"] = list(targets or [])
        if through_all:
            kw["through_all"] = True
        else:
            kw["distance"] = _v(distance)
        if operation is None:
            name = name or self.tmp("ext")
            kw["body_name"] = name
        self.run("solid.extrude", sketch=sk, direction=direction, name=feature, **kw)
        return name if operation is None else None

    def _edge_mids(self, body: str, keep: Callable, shape=None) -> list:
        """midpoints of the body's edges ``keep(edge)`` picks (build123d edges of the body as SolidCraft has it)"""
        solid = shape if shape is not None else self.body_shape(body)
        out = []
        for e in solid.edges():
            if keep(e):
                m = e.position_at(0.5)
                out.append((m.X, m.Y, m.Z))
        return out

    # ---- primitives pcad has and Design lacked ---------------------------------------------------------------------
    def torus(self, name: Optional[str], major: Num, minor: Num, center: Sequence[Num] = (0, 0, 0), feature=None) -> str:
        """build123d's Torus about Z: ``major`` to the ring's middle, ``minor`` the ring's section radius."""
        name = name or self.tmp("tor")
        self.run("solid.torus", major=_v(major), minor=_v(minor), center=_p3(center), body_name=name, name=feature)
        return name

    def cone(self, name: Optional[str], r: Num, h: Num, top_r: Num = 0.0, base: Sequence[Num] = (0, 0, 0),
             axis="Z", feature=None) -> str:
        """build123d's Cone: base radius ``r`` at ``base``, radius ``top_r`` (0: a point) ``h`` along ``axis``."""
        name = name or self.tmp("cone")
        ax = axis if isinstance(axis, str) else [_v(a) for a in axis]
        self.run("solid.cone", radius=_v(r), top_radius=_v(top_r), height=_v(h), base=_p3(base), axis=ax,
                 body_name=name, name=feature)
        return name

    def polygon_prism(self, name: Optional[str], sides: int, r: Num, height: Num, center=(0.0, 0.0), z0: Num = 0.0,
                      angle: float = 0.0, inscribed: bool = True, plane: Optional[dict] = None,
                      direction: str = "positive", feature=None) -> str:
        """build123d's ``extrude(RegularPolygon(r, sides), height)``: a regular polygon of ``sides`` with its vertices
        on radius ``r`` (``inscribed``; else ``r`` to the edges' midpoints), a vertex on +x at ``angle`` 0 as
        build123d puts it, extruded along the plane normal (default XY at ``z0``)."""
        name = name or self.tmp("poly")
        pl = plane or _xy_plane(z0)
        sk = self.tmp("sk")
        self.run("sketch.create", plane=pl, name=sk)
        made = self.run("sketch.polygon.inscribed" if inscribed else "sketch.polygon.circumscribed",
                        center=[_v(center[0]), _v(center[1])], radius=_v(r), sides=int(sides), angle=float(angle))
        self._hold(made, fix_all=all(_num(c) for c in (center[0], center[1], r)))
        self.run("sketch.finish")
        return self._extrude(sk, name, height, direction=direction, feature=feature)

    def slot(self, name: Optional[str], length: Num, width: Num, depth: Num, center=(0.0, 0.0), z0: Num = 0.0,
             angle: float = 0.0, plane: Optional[dict] = None, direction: str = "negative", feature=None) -> str:
        """pcad's ``slot_cut``: an obround (stadium) ``length`` end to end along x (turned ``angle`` deg) and
        ``width`` wide, centred at ``center`` on the XY plane at ``z0``, extruded ``depth`` DOWN (z0 - depth .. z0,
        ``direction`` "negative"; "positive" grows up): a tool to cut, or a key."""
        name = name or self.tmp("slot")
        pl = plane or _xy_plane(z0)
        cx, cy = float(center[0]), float(center[1])
        L = float(length)
        ca, sa = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        sk = self.tmp("sk")
        self.run("sketch.create", plane=pl, name=sk)
        made = self.run("sketch.slot.overall", p0=[cx - L / 2 * ca, cy - L / 2 * sa], p1=[cx + L / 2 * ca, cy + L / 2 * sa],
                        width=_v(width))
        self._hold(made)
        self.run("sketch.finish")
        return self._extrude(sk, name, depth, direction=direction, feature=feature)

    def rounded_box(self, name: Optional[str], length: Num, width: Num, height: Num, radius: float = 0.0,
                    vertical_only: bool = True, center=(0.0, 0.0), z0: Num = 0.0, feature=None) -> str:
        """pcad's ``rounded_box``: ``length`` x ``width`` x ``height`` centred in XY on z = ``z0``, its vertical edges
        rounded ``radius`` in the sketch (all its edges with ``vertical_only=False``: the top and bottom rims as a
        Fillet feature)."""
        name = name or self.tmp("rbox")
        if radius <= 0:
            cx, cy = center
            c = [cx, cy, f"({z0}) + ({height}) / 2" if not (_num(z0) and _num(height)) else z0 + height / 2]
            return self.box(name, (length, width, height), c, feature=feature)
        self.rounded_rect(name, length, width, radius, height, center=center, z0=z0)
        if not vertical_only:
            z_lo, z_hi = float(z0), float(z0) + float(height)
            mids = self._edge_mids(name, lambda e: min(abs(e.position_at(0.5).Z - z_lo), abs(e.position_at(0.5).Z - z_hi)) < 1e-4)
            self.fillet(name, mids, radius, feature=feature)
        return name

    def hollow_box(self, name: Optional[str], length: float, width: float, height: float, wall: float,
                   open_top: bool = True, corner_radius: float = 0.0, floor: Optional[float] = None,
                   open_bottom: bool = False, center=(0.0, 0.0), z0: float = 0.0) -> str:
        """pcad's ``hollow_box``: a tray (``open_top``) or a closed box, outer L x W x H on z = ``z0`` with a
        uniform ``wall`` (``floor`` for another bottom thickness), the vertical corners rounded ``corner_radius``;
        ``open_bottom``: a lid, closed on top and open underneath, still from z0 to z0 + H."""
        name = name or self.tmp("hbox")
        cx, cy = center
        if open_bottom:
            self.hollow_box(name, length, width, height, wall, True, corner_radius, floor, center=center, z0=z0)
            self.move(name, axis=(1, 0, 0), angle=180.0, origin=(cx, cy, z0))       # pcad: Rot(180, 0, 0) about its
            self.move(name, translate=(0.0, 0.0, height))                           # own centre, then up by H
            return name
        floor = wall if floor is None else floor
        self.rounded_box(name, length, width, height, corner_radius, center=center, z0=z0)
        inner_h = height - floor + (0.01 if open_top else -wall)
        if inner_h <= 0:
            return name
        inner = self.rounded_box(None, length - 2 * wall, width - 2 * wall, inner_h, max(corner_radius - wall, 0.0),
                                 center=center, z0=z0 + floor)
        self.cut(name, inner)
        return name

    # ---- plastic parts: bosses, snaps, enclosures, vents -------------------------------------------------------------
    def screw_boss(self, name: Optional[str], height: float, size: str = "M3", insert: bool = True, od: float = 0.0,
                   fillet_r: float = 1.0, at=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``screw_boss``: a round boss standing on ``at`` with its top rim rounded and a heat-set insert
        pocket (pcad's INSERTS sizes) or a tap-drill hole down from the top, as a Hole feature."""
        from pcad import INSERTS, tap_drill_d
        name = name or self.tmp("boss")
        hole_d, depth, boss_od = INSERTS[size.upper()]
        od = od or boss_od
        x, y, z = (float(c) for c in at)
        self.cylinder(name, od / 2, height, (x, y, z))
        if fillet_r > 0:
            self.fillet(name, [(x + od / 2, y, z + height)], fillet_r * 0.5)
        if insert:                                           # (a pocket as deep as the boss: through)
            pocket = min(depth + 1, height)
            self.hole(name, (x, y, z + height), hole_d, depth=None if pocket >= height - 1e-6 else pocket)
        else:
            self.hole(name, (x, y, z + height), tap_drill_d(size))
        return name

    def boss(self, body: str, at: Sequence[float], diameter: Num, height: Num, hole_d: Num = None, hole_depth: Num = None,
             draft: Num = None, fillet: Num = None, ribs: int = 0, feature=None) -> str:
        """SolidCraft's own Boss feature (``plastic.boss``) standing on the face of ``body`` at ``at``, joined to it:
        a post with an optional hole, draft, root round and bracing ribs. Beyond pcad (which has ``screw_boss``)."""
        self.run("plastic.boss", position=[float(c) for c in at], diameter=_v(diameter), height=_v(height),
                 hole_diameter=_v(hole_d) if hole_d is not None else None,
                 hole_depth=_v(hole_depth) if hole_depth is not None else None,
                 draft=_deg(draft) if draft is not None else None, fillet=_v(fillet) if fillet is not None else None,
                 ribs=int(ribs) or None, body=body, name=feature)
        return body

    def snap_hook(self, name: Optional[str], length: float = 12.0, width: float = 6.0, thickness: float = 1.6,
                  hook: float = 1.2, at=(0.0, 0.0, 0.0), feature=None) -> str:
        """pcad's ``snap_hook``: a cantilever arm standing on ``at`` along +Z (``thickness`` along X from the origin,
        ``width`` centred on Y) with a catch pointing +X at its tip: one profile (XZ) extruded both ways."""
        name = name or self.tmp("snap")
        t, L, h = float(thickness), float(length), float(hook)
        pts = [(0.0, 0.0), (t, 0.0), (t, L - 2.5 * h), (t + h, L - h), (t, L), (0.0, L)]
        return self.profile(name, pts, 0.0, width, plane=_xz_plane(at), feature=feature, direction="symmetric")

    def snap_fit(self, body: str, at: Sequence[float], hook: Sequence[float], length: Num, thickness: Num, width: Num,
                 catch_depth: Num, catch_length: Num, new_body: bool = False, feature=None):
        """SolidCraft's own Snap Fit feature (``plastic.snap_fit``) on the face of ``body`` at ``at``, its catch
        pointing ``hook``. Beyond pcad's ``snap_hook`` (a free-standing arm)."""
        return self.run("plastic.snap_fit", position=[float(c) for c in at], hook=[float(c) for c in hook],
                        length=_v(length), thickness=_v(thickness), width=_v(width), catch_depth=_v(catch_depth),
                        catch_length=_v(catch_length), new_body=new_body or None, body=body, name=feature)

    def enclosure(self, base: str, lid: str, length: float, width: float, height: float, wall: float = 2.0,
                  corner_r: float = 3.0, lid_height: float = 0.0, lip: float = 1.5, boss_size: str = "M3",
                  boss_inset: float = 0.0, center=(0.0, 0.0)) -> tuple:
        """pcad's ``enclosure``: a printable two-part box, the base on z = 0 with a locating lip and four screw
        bosses (insert pockets) in its corners, the lid on top with matching counterbored holes (Hole features).
        Returns (base, lid)."""
        from pcad import INSERTS
        cx, cy = center
        lid_height = lid_height or round(height * 0.25, 2)
        base_h = height - lid_height
        self.hollow_box(base, length, width, base_h, wall, open_top=True, corner_radius=corner_r, center=center)
        self.hollow_box(lid, length, width, lid_height, wall, open_top=True, corner_radius=corner_r, center=center,
                        open_bottom=True, z0=base_h)
        ring = self.rounded_box(None, length - 2 * wall - 0.4, width - 2 * wall - 0.4, lip, max(corner_r - wall, 0.0),
                                center=center, z0=base_h)
        self.cut(ring, self.rounded_box(None, length - 4 * wall, width - 4 * wall, lip, max(corner_r - 2 * wall, 0.0),
                                        center=center, z0=base_h))
        self.fuse(base, ring)
        _, _, boss_od = INSERTS[boss_size.upper()]
        inset = boss_inset or (wall + boss_od / 2)
        bosses = []
        for sx in (-1, 1):
            for sy in (-1, 1):
                x, y = cx + sx * (length / 2 - inset), cy + sy * (width / 2 - inset)
                bosses.append(self.screw_boss(None, base_h - wall, boss_size, at=(x, y, wall)))
                self.counterbore(lid, (x, y, height), boss_size)
        self.fuse(base, *bosses)
        return base, lid

    def vent_slots(self, name: Optional[str], count: int, slot_len: float, slot_w: float, pitch: float, depth: float,
                   at=(0.0, 0.0, 0.0), body: Optional[str] = None, feature=None) -> Optional[str]:
        """pcad's ``vent_slots``: a row of ``count`` obround slots along X, ``pitch`` apart along Y, centred on
        ``at``, cutting ``depth`` DOWN from z = at[2]. One sketch, one extrude: with ``body`` a Cut into it (returns
        None), else a tool body ``name`` to cut with."""
        x, y, z = (float(c) for c in at)
        sk = self.tmp("sk")
        self.run("sketch.create", plane=_xy_plane(z), name=sk)
        for i in range(int(count)):
            yi = y + (i - (count - 1) / 2) * pitch
            self._hold(self.run("sketch.slot.overall", p0=[x - slot_len / 2, yi], p1=[x + slot_len / 2, yi],
                                width=float(slot_w)))
        self.run("sketch.finish")
        if body:
            self._extrude(sk, None, depth, direction="negative", operation="cut", targets=[body], feature=feature)
            return None
        name = name or self.tmp("vents")
        before = set(self.bodies())
        self._extrude(sk, name, depth, direction="negative", feature=feature)
        self._gather(name, sorted(b for b in self.bodies() if b not in before and b != name))   # (one body a slot:
        return name                                                                            #  one part again)

    # ---- text -----------------------------------------------------------------------------------------------------
    def _text_sketch(self, txt: str, size: float, at, font: Optional[str], angle: float = 0.0) -> str:
        """a Text in a sketch on the XY plane at z = at[2], centred on (at[0], at[1]) as build123d's Text is"""
        x, y, z = (float(c) for c in at)
        sk = self.tmp("sk")
        self.run("sketch.create", plane=_xy_plane(z), name=sk)
        made = self.run("sketch.text", text=str(txt), at=[0.0, 0.0], height=float(size), angle=float(angle), font=font)
        cr = (made or {}).get("created") or {}
        bb = self._text_bounds(sk) if cr.get("curves") else None
        if bb:                                              # re-place the text so its box is centred on (x, y)
            (x0, y0), (x1, y1) = bb
            self.run("sketch.edit_text", link=cr["link"] if cr.get("link") else None,
                     entity=None if cr.get("link") else cr["curves"][0], at=[x - (x0 + x1) / 2, y - (y0 + y1) / 2])
        self._io({"x": "sketch.solve"}, lambda: self.s.execute("sketch.solve"))
        self.run("sketch.finish")
        return sk

    def _text_bounds(self, sk: str):
        """the sketch's curve bounds [(xmin, ymin), (xmax, ymax)] from sketch.inspect, or None"""
        try:
            info = self._io({"x": "sketch.inspect", "sk": sk}, lambda: self.s.execute("sketch.inspect", sketch=sk))
        except Exception:
            return None
        b = (info or {}).get("bounds") if isinstance(info, dict) else None
        if isinstance(b, dict) and "min" in b and "max" in b:
            return (tuple(b["min"][:2]), tuple(b["max"][:2]))
        if isinstance(b, (list, tuple)) and len(b) == 4:
            return ((b[0], b[1]), (b[2], b[3]))
        return None

    def text_emboss(self, body: str, txt: str, size: float, height: float, at=(0.0, 0.0, 0.0),
                    font: Optional[str] = None, angle: float = 0.0, feature=None) -> str:
        """pcad's ``text_emboss``: raised text ``height`` tall standing on the plane z = at[2] (a top face), centred
        on (at[0], at[1]), joined to ``body``: a Text sketch and an extrude. SolidCraft's font (Liberation Sans, or
        ``font``); ``size`` is the capital height."""
        sk = self._text_sketch(txt, size, at, font, angle)
        self._extrude(sk, None, height, operation="join", targets=[body], feature=feature)
        return body

    def text_engrave(self, body: str, txt: str, size: float, depth: float, at=(0.0, 0.0, 0.0),
                     font: Optional[str] = None, angle: float = 0.0, feature=None) -> str:
        """pcad's ``text_engrave``: text cut ``depth`` DOWN into the face at z = at[2], centred on (at[0], at[1])."""
        sk = self._text_sketch(txt, size, at, font, angle)
        self._extrude(sk, None, depth, direction="negative", operation="cut", targets=[body], feature=feature)
        return body

    # ---- holes, threads --------------------------------------------------------------------------------------------
    def hole(self, body: str, at: Sequence[Num], d: Num = None, depth: Num = None, cbore: Optional[tuple] = None,
             csk: Optional[tuple] = None, thread: Optional[str] = None, direction: Optional[Sequence[float]] = None,
             clearance: Optional[str] = None, fit: Optional[str] = None, feature=None) -> str:
        """SolidCraft's Hole feature into ``body`` from the point ``at`` on one of its faces (into the face; or along
        ``direction``), diameter ``d`` and ``depth`` (None: through all). ``cbore=(diameter, depth)`` a counterbore,
        ``csk=(diameter, angle)`` a countersink, ``thread="M3"`` a tapped hole drilled to the thread's drill,
        ``clearance="M3"`` (``fit`` close | normal | loose) an ISO 273 clearance hole. pcad's ``hole_cut`` and its
        kin as one editable feature."""
        kw: dict = {"position": _p3(at), "targets": [body]}
        if d is not None:
            kw["diameter"] = _v(d)
        if thread:
            kw["thread"] = thread
        if clearance:
            kw["clearance"] = clearance
            if fit:
                kw["fit"] = fit
        if depth is not None:
            kw["depth"] = _v(depth)
        if direction is not None:
            kw["direction"] = [float(c) for c in direction]
        if cbore:
            kw.update(type="counterbore", cb_diameter=_v(cbore[0]), cb_depth=_v(cbore[1]))
        elif csk:
            kw.update(type="countersink", cs_diameter=_v(csk[0]), cs_angle=_deg(csk[1] if len(csk) > 1 else 90.0))
        self.run("solid.hole", name=feature, **kw)
        return body

    def counterbore(self, body: str, at: Sequence[float], size: str = "M3", depth: Num = None, cbore_d: float = 0.0,
                    cbore_depth: float = 0.0, feature=None) -> str:
        """pcad's ``counterbore_cut`` as a Hole: an ISO socket head screw's clearance hole with its counterbore
        (pcad's METRIC sizes) going DOWN from ``at`` on the top face; ``depth`` None: through."""
        from pcad import _m
        p = _m(size)
        return self.hole(body, at, p[1], depth, cbore=(cbore_d or p[10], cbore_depth or p[11]), feature=feature)

    def countersink(self, body: str, at: Sequence[float], size: str = "M3", depth: Num = None, angle: float = 90.0,
                    feature=None) -> str:
        """pcad's ``countersink_cut`` as a Hole: a flat head screw's clearance hole with its countersink."""
        from pcad import _m
        p = _m(size)
        return self.hole(body, at, p[1], depth, csk=(p[12], angle), feature=feature)

    def heat_set_pocket(self, body: str, at: Sequence[float], size: str = "M3", extra_depth: float = 1.0,
                        feature=None) -> str:
        """pcad's ``heat_set_insert_hole``: the pocket a heat-set insert of ``size`` melts into, DOWN from ``at``."""
        from pcad import INSERTS
        hole_d, depth, _ = INSERTS[size.upper()]
        return self.hole(body, at, hole_d, depth + extra_depth, feature=feature)

    def thread(self, body: str, face: Sequence[float], designation: Optional[str] = None, length: Num = None,
               modeled: bool = True, hand: str = "right", starts: Optional[int] = None, series: Optional[str] = None,
               offset: Num = None, tip: Optional[str] = None, feature=None) -> str:
        """SolidCraft's Thread feature on the cylindrical face of ``body`` through the point ``face`` (a shaft or a
        hole): ``designation`` "M6", "M8x1", "1/4-20 UNC", "Tr20x4", "Custom 10x1.5x60" (default: the ISO size
        that fits the face), ``modeled`` cut into the body (else cosmetic, for drawings), over ``length`` from the
        free end (default: the whole face), ``tip`` "start" | "both" chamfers the ends."""
        self.run("solid.thread", face=[float(c) for c in face], designation=designation, length=_v(length) if length is not None else None,
                 modeled=bool(modeled), hand=hand if hand != "right" else None, starts=starts, series=series,
                 offset=_v(offset) if offset is not None else None, tip=tip, name=feature)
        return body

    def threaded_rod(self, name: Optional[str], d: float, length: float, pitch: float, base=(0.0, 0.0, 0.0),
                     modeled: bool = True) -> str:
        """pcad's ``threaded_rod``: a rod of major diameter ``d`` along Z from ``base``, threaded its whole length
        with a 60 deg V of ``pitch``: a Cylinder and a Thread feature (SolidCraft's thread service cuts the ISO
        form; pcad sweeps a stand-in trapezoid)."""
        name = name or self.tmp("rod")
        x, y, z = (float(c) for c in base)
        self.cylinder(name, d / 2, length, (x, y, z))
        self.thread(name, (x + d / 2, y, z + length / 2), f"Custom {d:g}x{pitch:g}x60", modeled=modeled)
        return name

    # ---- gears, racks, worms -----------------------------------------------------------------------------------
    def _inserted_component_body(self, before: set, name: str) -> str:
        """the one body a gear / pulley insert made, renamed ``name``; refused when the insert made none"""
        import scraft
        new = [b for b in self.bodies() if b not in before]
        if len(new) != 1:
            raise scraft.SolidCraftError(f"insert made {len(new)} bodies ({new[:4]}), expected one")
        if new[0] != name:
            self.rename(new[0], name)
        return name

    def spur_gear(self, name: Optional[str], module: float, teeth: int, thickness: float, bore: float = 0.0,
                  pressure_angle: float = 20.0, hub_d: float = 0.0, hub_length: float = 0.0, backlash: float = 0.0,
                  keyway_w: float = 0.0, keyway_depth: float = 0.0, profile_shift: float = 0.0, addendum: float = 1.0,
                  tip_clearance: float = 0.25, at=(0.0, 0.0, 0.0), helix_angle: float = 0.0) -> str:
        """pcad's ``spur_gear``: an involute gear, axis Z, bottom on z = at[2], a tooth centred on +X, as
        SolidCraft's Gear (``gear.insert``: module, teeth, pressure angle, profile shift, backlash, clearance,
        helix angle, all editable), then pcad's hub (a cylinder on top), bore and keyway as features. ``backlash``:
        each gear's teeth thinned by backlash / 2, as pcad. A non-standard ``addendum`` (SolidCraft's Gear has none)
        falls back to pcad's own gear inserted as a body."""
        from pcad import spur_gear
        name = name or self.tmp("gear")
        x, y, z = (float(c) for c in at)
        if not self._has_command("gear.insert"):
            return self._pcad_gear(name, spur_gear(module, teeth, thickness, bore, pressure_angle, hub_d, hub_length,
                                                   backlash, keyway_w, keyway_depth, profile_shift, addendum,
                                                   tip_clearance), at, "this SolidCraft has no Gear feature")
        if abs(addendum - 1.0) > 1e-9:
            self.shape(name, spur_gear(module, teeth, thickness, bore, pressure_angle, hub_d, hub_length, backlash,
                                       keyway_w, keyway_depth, profile_shift, addendum, tip_clearance), probe=False)
            if (x, y, z) != (0.0, 0.0, 0.0):
                self.move(name, translate=(x, y, z))
            self.notes.append(f"{name}: addendum {addendum} is not SolidCraft's Gear's; pcad's gear inserted")
            return name
        before = set(self.bodies())
        self.run("gear.insert", module=float(module), teeth=int(teeth), pressure_angle=float(pressure_angle),
                 face_width=float(thickness), profile_shift=float(profile_shift) or None,
                 backlash=float(backlash) or None, clearance=float(tip_clearance),
                 helix_angle=float(helix_angle) or None, name=name)
        self._inserted_component_body(before, name)
        if (x, y, z) != (0.0, 0.0, 0.0):
            self.move(name, translate=(x, y, z))
        total = thickness
        if hub_d > 0 and hub_length > 0:
            self.fuse(name, self.cylinder(None, hub_d / 2, hub_length, (x, y, z + thickness)))
            total += hub_length
        if bore > 0:
            self.cut(name, self.cylinder(None, bore / 2, total + 2, (x, y, z - 1)))
            if keyway_w > 0 and keyway_depth > 0:
                self.cut(name, self.box(None, (2 * keyway_depth, keyway_w, total + 2), (x + bore / 2, y, z + total / 2)))
        return name

    def _has_command(self, command: str) -> bool:
        """whether this SolidCraft has ``command`` (the Gear feature is newer than the 0.55 release: there pcad's
        own gear goes in as a body, exact)"""
        cache = self.__dict__.setdefault("_commands_seen", {})
        if command not in cache:
            try:
                got = self._io({"x": "find_commands", "q": command}, lambda: self.s.call("find_commands", query=command))
                cache[command] = any(m.get("id") == command for m in (got or {}).get("matches") or [])
            except Exception:
                cache[command] = False
        return cache[command]

    def _pcad_gear(self, name: str, shape, at, why: str) -> str:
        x, y, z = (float(c) for c in at)
        self.shape(name, shape, probe=False)
        if (x, y, z) != (0.0, 0.0, 0.0):
            self.move(name, translate=(x, y, z))
        self.notes.append(f"{name}: {why}; pcad's gear inserted")
        return name

    def helical_gear(self, name: Optional[str], module: float, teeth: int, thickness: float, helix_angle: float = 20.0,
                     bore: float = 0.0, pressure_angle: float = 20.0, at=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``helical_gear`` (normal ``module``; SolidCraft's Gear takes the transverse one, module / cos of the
        helix angle), its bore as a feature."""
        if not self._has_command("gear.insert"):
            from pcad import helical_gear
            return self._pcad_gear(name or self.tmp("gear"), helical_gear(module, teeth, thickness, helix_angle, bore,
                                                                          pressure_angle), at,
                                   "this SolidCraft has no Gear feature")
        mt = module / math.cos(math.radians(helix_angle))
        return self.spur_gear(name, mt, teeth, thickness, bore, pressure_angle, at=at, helix_angle=helix_angle)

    def ring_gear(self, name: Optional[str], module: float, teeth: int, thickness: float, rim_width: float = 0.0,
                  pressure_angle: float = 20.0, backlash: float = 0.0, tip_clearance: float = 0.25,
                  at=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``ring_gear``: an internal gear, axis Z, bottom on z = at[2], a tooth space centred on +X, as
        SolidCraft's internal Gear with a rim ``rim_width`` (default 3 modules) outside the roots."""
        name = name or self.tmp("ring")
        rim_width = rim_width or 3 * module
        if not self._has_command("gear.insert"):
            from pcad import ring_gear
            return self._pcad_gear(name, ring_gear(module, teeth, thickness, rim_width, pressure_angle, backlash,
                                                   tip_clearance), at, "this SolidCraft has no Gear feature")
        before = set(self.bodies())
        self.run("gear.insert", module=float(module), teeth=int(teeth), pressure_angle=float(pressure_angle),
                 face_width=float(thickness), backlash=float(backlash) or None, clearance=float(tip_clearance),
                 internal=True, rim_thickness=float(rim_width), name=name)
        self._inserted_component_body(before, name)
        x, y, z = (float(c) for c in at)
        if (x, y, z) != (0.0, 0.0, 0.0):
            self.move(name, translate=(x, y, z))
        return name

    def rack(self, name: Optional[str], module: float, length: float, width: float, height: float,
             pressure_angle: float = 20.0, backlash: float = 0.0, at=(0.0, 0.0, 0.0), feature=None) -> str:
        """pcad's ``rack``: a straight rack along X from x = at[0] (teeth on +Z, tips at z = height, ``width``
        centred on Y): pcad's tooth outline as one profile, extruded both ways."""
        from pcad import rack_outline
        name = name or self.tmp("rack")
        pts = rack_outline(module, length, height, pressure_angle, backlash)
        return self.profile(name, pts, 0.0, width, plane=_xz_plane(at), feature=feature, direction="symmetric")

    def worm(self, name: Optional[str], module: float, pitch_d: float, length: float, starts: int = 1, bore: float = 0.0,
             pressure_angle: float = 20.0, d_flat: bool = True, at=(0.0, 0.0, 0.0), feature=None) -> str:
        """pcad's ``worm``: its stack of trapezoid thread rings (the axial section, exact in envelope and in the
        mesh check) as one revolve, with pcad's D-bore. (A worm with the real helix: ``helical_ridge`` on a core
        cylinder.)"""
        name = name or self.tmp("worm")
        p = math.pi * module
        r = pitch_d / 2
        ha, hf = module, 1.25 * module
        t = math.tan(math.radians(pressure_angle))
        rc = r - hf
        hr, ht = p / 4 + hf * t, p / 4 - ha * t
        n = int((length - p / 2) / p)
        prof = [(0.0, 0.0), (rc, 0.0)]
        for k in range(n):
            z0 = p / 2 + (length - n * p) / 2 + k * p - hr
            prof += [(rc, z0), (r + ha, z0 + hr - ht), (r + ha, z0 + hr + ht), (rc, z0 + 2 * hr)]
        prof += [(rc, length), (0.0, length)]
        self.revolve(name, prof, feature=feature)
        x, y, z = (float(c) for c in at)
        if bore > 0:
            self.cut(name, self.d_shaft(None, bore, length * 3, 0.25 if d_flat else 0.0, base=(0.0, 0.0, -length)))
        if (x, y, z) != (0.0, 0.0, 0.0):
            self.move(name, translate=(x, y, z))
        return name

    # ---- pulleys, sprockets, discs -------------------------------------------------------------------------------
    def pulley(self, name: Optional[str], pitch_d: float, width: float, bore: float = 0.0, groove_angle: float = 38.0,
               groove_depth: float = 0.0, flange: float = 0.0, flange_t: Optional[float] = None,
               at=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``pulley``: a V-belt pulley (one groove, a revolve) or a flat pulley with flanges (cylinders),
        axis Z, bottom on z = at[2]."""
        name = name or self.tmp("pulley")
        x, y, z = (float(c) for c in at)
        r = pitch_d / 2
        if groove_depth > 0:
            half = math.radians(groove_angle / 2)
            top_half_w = min(width * 0.4, groove_depth * math.tan(half) + width * 0.15)
            bot_half_w = max(top_half_w - groove_depth * math.tan(half), 0.3)
            rb = 0.0 if bore <= 0 else bore / 2
            prof = [(rb, 0), (r + flange, 0), (r + flange, width / 2 - top_half_w), (r - groove_depth, width / 2 - bot_half_w),
                    (r - groove_depth, width / 2 + bot_half_w), (r + flange, width / 2 + top_half_w), (r + flange, width),
                    (rb, width)]
            self.revolve(name, prof)
            if (x, y, z) != (0.0, 0.0, 0.0):
                self.move(name, translate=(x, y, z))
            return name
        self.cylinder(name, r, width, (x, y, z))
        if flange > 0:
            ft = width * 0.1 if flange_t is None else flange_t
            self.fuse(name, self.cylinder(None, r + flange, ft, (x, y, z)),
                      self.cylinder(None, r + flange, ft, (x, y, z + width - ft)))
        if bore > 0:
            self.cut(name, self.cylinder(None, bore / 2, width * 3, (x, y, z - width)))
        return name

    def sprocket(self, name: Optional[str], teeth: int, pitch: float = 12.7, roller_d: float = 7.95, thickness: float = 7.0,
                 bore: float = 0.0, at=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``sprocket``: a roller-chain sprocket, axis Z, bottom on z = at[2]: a disc, the roller seats and
        the gaps between them each one cylinder patterned round (editable count), cut."""
        name = name or self.tmp("sprk")
        x, y, z = (float(c) for c in at)
        pd = pitch / math.sin(math.pi / teeth)
        od = pitch * (0.6 + 1 / math.tan(math.pi / teeth))
        seat = roller_d * 1.005 / 2
        self.cylinder(name, od / 2, thickness, (x, y, z))
        for rad, rr in ((pd / 2, seat), (pd / 2 + seat, seat * 1.2)):
            tool = self.cylinder(None, rr, thickness * 3, (x + rad, y, z - thickness))
            copies = self.pattern_circular(tool, teeth, axis=((x, y, z), (0, 0, 1)))
            self.cut(name, tool, *copies)
        if bore > 0:
            self.cut(name, self.cylinder(None, bore / 2, thickness * 3, (x, y, z - thickness)))
        return name

    def timing_pulley(self, name: Optional[str], teeth: int, belt: str = "GT2", belt_width: float = 6.0, bore: float = 5.0,
                      flange_d: float = 0.0, flange_t: float = 1.0, hub_d: float = 0.0, hub_l: float = 0.0,
                      setscrew_d: float = 0.0, at=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``timing_pulley``: hub, flange, the toothed section (belt_width + 1), flange, axis Z from z = at[2];
        pcad's groove (a round and a square) patterned round the toothed section (editable count) and cut; the bore
        and the set-screw hole as cuts. (SolidCraft's own GT2 / HTD pulley with the real tooth form:
        ``pulley.insert``.)"""
        from pcad import BELTS
        name = name or self.tmp("tp")
        x, y, z0 = (float(c) for c in at)
        pitch, depth, rb, plo = BELTS[belt.upper()]
        pd = teeth * pitch / math.pi
        od = pd - 2 * plo
        tw = belt_width + 1.0
        z = z0
        parts = []
        if hub_l > 0 and hub_d > 0:
            parts.append(self.cylinder(None, hub_d / 2, hub_l, (x, y, z)))
            z += hub_l
        if flange_d > 0:
            parts.append(self.cylinder(None, flange_d / 2, flange_t, (x, y, z)))
            z += flange_t
        toothed = self.cylinder(name, od / 2, tw, (x, y, z))
        if teeth > 0:
            gc = od / 2 - depth + rb
            tool = self.cylinder(None, rb, tw + 0.2, (x + gc, y, z - 0.1))
            self.fuse(tool, self.box(None, (2 * depth, 2 * rb, tw + 0.2), (x + gc + depth, y, z - 0.1 + (tw + 0.2) / 2)))
            copies = self.pattern_circular(tool, teeth, axis=((x, y, z), (0, 0, 1)))
            self.cut(toothed, tool, *copies)
        z += tw
        if flange_d > 0:
            parts.append(self.cylinder(None, flange_d / 2, flange_t, (x, y, z)))
            z += flange_t
        if parts:
            self.fuse(name, *parts)
        if bore > 0:
            self.cut(name, self.cylinder(None, bore / 2, (z - z0) + 2, (x, y, z0 - 1)))
        if setscrew_d > 0 and hub_l > 0:
            self.cut(name, self.cylinder(None, setscrew_d / 2, hub_d, (x, y, z0 + hub_l / 2), axis="X"))
        return name

    def cycloid_disc(self, name: Optional[str], n_pins: int, pin_circle_r: float, pin_r: float, ecc: float, thickness: float,
                     bore: float = 0.0, holes: Optional[tuple] = None, clearance: float = 0.1, pts_per_lobe: int = 40,
                     at=(0.0, 0.0, 0.0), feature=None) -> str:
        """pcad's ``cycloid_disc``: the reducer disc of n_pins - 1 lobes, centred on at, axis Z, bottom on z = at[2]:
        pcad's dense outline as one profile, the bore and the output-pin holes (one hole patterned round) as cuts."""
        from pcad import cycloid_outline
        name = name or self.tmp("cyc")
        x, y, z = (float(c) for c in at)
        pts = [(x + px, y + py) for px, py in cycloid_outline(n_pins, pin_circle_r, pin_r, ecc, clearance, pts_per_lobe)]
        self.profile(name, pts, 0.0, thickness, z0=z, feature=feature)
        if bore > 0:
            self.cut(name, self.cylinder(None, bore / 2, thickness + 2, (x, y, z - 1)))
        if holes and int(holes[0]) > 0:
            cnt, cr, d = holes
            tool = self.cylinder(None, d / 2, thickness + 2, (x + cr, y, z - 1))
            copies = self.pattern_circular(tool, int(cnt), axis=((x, y, z), (0, 0, 1))) if int(cnt) > 1 else []
            self.cut(name, tool, *copies)
        return name

    # ---- hinges, shafts, hubs, links ------------------------------------------------------------------------------
    def _pieces(self, name: str, bodies: list) -> list:
        """the pieces of one part: one body keeps ``name``, several become ``name#0``, ``name#1`` ... (one part
        again in scraft.parts), as ``shape`` names a multi-solid part"""
        if len(bodies) == 1:
            if bodies[0] != name:
                self.rename(bodies[0], name)
            return [name]
        out = []
        for k, b in enumerate(bodies):
            out.append(self.rename(b, f"{name}#{k}"))
        return out

    def hinge_knuckles(self, a: str, b: str, pin: str, length: float, count: int = 3, od: float = 8.0, pin_d: float = 3.0,
                       gap: float = 0.3, pin_clearance: float = 0.0, clearance_b: Optional[float] = None,
                       at=(0.0, 0.0, 0.0)) -> tuple:
        """pcad's ``hinge_knuckles``: a knuckle barrel along X centred on ``at``: knuckles 0, 2, 4 ... are part ``a``
        (bodies ``a#0``, ``a#1`` ...: one part in scraft.parts), 1, 3 ... part ``b``, the ``pin`` the full length;
        each knuckle a tube bored for the pin (line to line unless ``pin_clearance``; ``clearance_b`` for b's).
        Returns (a's bodies, b's bodies, pin)."""
        x, y, z = (float(c) for c in at)
        k = (length - gap * (count - 1)) / count
        A, B = [], []
        for i in range(count):
            x0 = x - length / 2 + i * (k + gap)
            clr = pin_clearance if (i % 2 == 0 or clearance_b is None) else clearance_b
            kn = self.cylinder(None, od / 2, k, (x0, y, z), axis="X")
            self.cut(kn, self.cylinder(None, (pin_d + clr) / 2, k + 2, (x0 - 1, y, z), axis="X"))
            (A if i % 2 == 0 else B).append(kn)
        p = self.cylinder(pin, pin_d / 2, length, (x - length / 2, y, z), axis="X")
        return self._pieces(a, A), (self._pieces(b, B) if B else []), p

    def d_shaft(self, name: Optional[str], d: float, length: float, flat_depth: float = 0.5, flat_from: float = 0.0,
                flat_to: Optional[float] = None, base=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``d_shaft``: a round shaft along Z from ``base`` with a D-flat on +X between ``flat_from`` and
        ``flat_to`` (a cut). Also the tool of ``d_bore``."""
        name = name or self.tmp("dsh")
        x, y, z = (float(c) for c in base)
        self.cylinder(name, d / 2, length, (x, y, z))
        t = length if flat_to is None else flat_to
        if flat_depth > 0 and t > flat_from:
            self.cut(name, self.box_corner(None, (d, d + 2, t - flat_from), (x + d / 2 - flat_depth, y - d / 2 - 1, z + flat_from)))
        return name

    def d_bore(self, body: str, d: float, length: float, flat_depth: float = 0.5, base=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``d_bore_cut``: the D-shaped hole matching ``d_shaft``, cut into ``body`` along Z from ``base``."""
        self.cut(body, self.d_shaft(None, d, length, flat_depth, base=base))
        return body

    def hex_hub(self, name: Optional[str], af: float = 12.0, length: float = 6.0, bore: float = 6.0, pin_d: float = 2.0,
                base=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``hex_hub``: an RC wheel hex (across flats ``af``) along Z from ``base``, bored through, a slot
        across its bottom face along X for the axle's cross pin."""
        name = name or self.tmp("hex")
        x, y, z = (float(c) for c in base)
        self.polygon_prism(name, 6, af / math.sqrt(3), length, center=(x, y), z0=z)
        self.cut(name, self.cylinder(None, bore / 2, length + 2, (x, y, z - 1)))
        self.cut(name, self.box(None, (af * 1.3, pin_d, pin_d), (x, y, z + pin_d / 2)))
        return name

    def spline_cut(self, name: Optional[str], d: float, teeth: int, length: float, base=(0.0, 0.0, 0.0)) -> str:
        """pcad's ``spline_cut``: a serrated spline as a polygon of ``teeth`` flats on diameter ``d``, along Z from
        ``base`` (a horn's bore tool, or the shaft itself). (SolidCraft's involute / serration spline on a picked
        shaft or bore: ``shaft_spline.insert``.)"""
        return self.polygon_prism(name or self.tmp("spl"), teeth, d / 2, length, center=base[:2], z0=base[2])

    def tapered_link(self, name: Optional[str], p1, r1: float, p2, r2: float, thickness: float, z0: float = 0.0) -> str:
        """pcad's ``tapered_link``: the convex hull of two circles (``p1`` radius ``r1``, ``p2`` radius ``r2``) in XY,
        extruded ``thickness`` from ``z0``: two cylinders and the tangent quad, joined."""
        name = name or self.tmp("link")
        (x1, y1), (x2, y2) = (float(p1[0]), float(p1[1])), (float(p2[0]), float(p2[1]))
        dx, dy = x2 - x1, y2 - y1
        dist = math.hypot(dx, dy)
        self.cylinder(name, r1, thickness, (x1, y1, z0))
        tools = [self.cylinder(None, r2, thickness, (x2, y2, z0))]
        if dist > abs(r1 - r2) + 1e-6:
            a = math.acos((r1 - r2) / dist)
            base = math.atan2(dy, dx)
            pts = []
            for sgn in (1, -1):
                t = base + sgn * a
                pts.append((x1 + r1 * math.cos(t), y1 + r1 * math.sin(t)))
                pts.append((x2 + r2 * math.cos(t), y2 + r2 * math.sin(t)))
            tools.append(self.profile(None, [pts[0], pts[1], pts[3], pts[2]], 0.0, thickness, z0=z0))
        self.fuse(name, *tools)
        return name

    def rounded_plate(self, name: Optional[str], points: Sequence[Sequence[float]], thickness: float, corner_r: float = 5.0,
                      edge_r: float = 1.5, plane: Optional[dict] = None, feature=None) -> str:
        """pcad's ``rounded_plate``: the polygon with every corner rounded ``corner_r`` in the sketch, extruded
        ``thickness`` along the plane normal (default XY), its top and bottom rims rounded ``edge_r`` (capped at
        0.45 x thickness) as one Fillet."""
        name = name or self.tmp("plate")
        self.profile(name, points, corner_r, thickness, plane=plane)
        if edge_r > 0:
            pl = plane or XY
            o, n = pl["origin"], _cross(pl["x_dir"], pl["y_dir"])
            nn = math.sqrt(sum(c * c for c in n))
            n = [c / nn for c in n]

            def rim(e):
                m = e.position_at(0.5)
                h = (m.X - o[0]) * n[0] + (m.Y - o[1]) * n[1] + (m.Z - o[2]) * n[2]
                return abs(h) < 1e-4 or abs(h - thickness) < 1e-4
            self.fillet(name, self._edge_mids(name, rim), min(edge_r, 0.45 * thickness), feature=feature)
        return name

    def rib(self, name: Optional[str], points: Sequence[Sequence[float]], thickness: float, plane: Optional[dict] = None,
            feature=None) -> str:
        """pcad's ``rib``: a gusset, the closed polygon in ``plane`` (default XZ: sketch x = X, y = Z) extruded
        ``thickness`` symmetrically about it."""
        return self.profile(name or self.tmp("rib"), points, 0.0, thickness, plane=plane or _xz_plane(),
                            feature=feature, direction="symmetric")

    def compression_spring(self, name: Optional[str], wire_d: float, mean_d: float, free_length: float, turns: float = 0.0,
                           base=(0.0, 0.0, 0.0), feature=None) -> str:
        """pcad's ``compression_spring``: a helical spring of round wire, axis Z from ``base`` to base + free_length,
        as SolidCraft's Coil (its wire, diameter, pitch and turns editable)."""
        name = name or self.tmp("spring")
        x, y, z = (float(c) for c in base)
        turns = turns or max(free_length / (wire_d * 2.5), 2)
        pitch = free_length / turns
        self.run("solid.coil", diameter=float(mean_d), pitch=float(pitch), height=float(free_length - wire_d),
                 height_measure="center_line", section="circular", section_size=float(wire_d), section_position="center",
                 base=[x, y, z + wire_d / 2], axis="Z", body_name=name, name=feature)
        return name

    # ---- patterns, cables ------------------------------------------------------------------------------------------
    def pattern_rectangular(self, bodies, count1: int, spacing1: Num, dir1: Sequence[float] = (1, 0, 0),
                            count2: Optional[int] = None, spacing2: Num = None, dir2: Sequence[float] = (0, 1, 0),
                            join: bool = False, feature=None) -> list:
        """build123d's GridLocations: ``count1`` copies of ``bodies`` ``spacing1`` apart along ``dir1`` (the original
        one of them), by ``count2`` along ``dir2`` for a grid. Returns the copies' body names."""
        bodies = [bodies] if isinstance(bodies, str) else list(bodies)
        before = set(self.bodies())
        kw = {}
        if count2:
            kw.update(dir2=[float(c) for c in dir2], count2=int(count2), spacing2=_v(spacing2))
        self.run("solid.pattern.rectangular", bodies=bodies, dir1=[float(c) for c in dir1], count1=int(count1),
                 spacing1=_v(spacing1), join=join or None, name=feature, **kw)
        return [b for b in self.bodies() if b not in before]

    def cable(self, name: Optional[str], route: Sequence[Sequence[float]], od: float = 3.0, bend_r: Optional[float] = None,
              smooth: bool = False, feature=None) -> str:
        """pcad's ``cable``: a round wire of ``od`` along ``route`` with every corner bent to ``bend_r`` (default
        2 x od), as a Pipe along a 3D curve through pcad's own centre line (sampled: a smooth curve, not the exact
        arcs and lines). In SolidCraft mode cables are usually routed in the harness program from the pose
        (``pcad.cable`` there); this draws one into the design."""
        from pcad import cable as _cable, fillet_polyline
        name = name or self.tmp("cable")
        pts = [tuple(map(float, p)) for p in route]
        wire = None
        if not smooth and len(pts) > 2:                   # the centre line pcad sweeps (its wire), sampled along
            wire = fillet_polyline(*pts, radius=2.0 * od if bend_r is None else bend_r)
        if wire is None:                                   # (a smooth route or a straight run: pcad's body, exact)
            return self.shape(name, _cable(route, od, bend_r, smooth), probe=False)
        n = max(12, 6 * len(wire.edges()))
        samples = []
        for i in range(n + 1):
            p = wire.position_at(i / n)
            samples.append((p.X, p.Y, p.Z))
        return self.pipe3d(name, samples, od, feature=feature)

    # ---- joins pcad fairs: blend_union / blend_join -----------------------------------------------------------------
    def blend_join(self, a: str, b: str, radius: float = 3.0, feature=None) -> str:
        """pcad's ``blend_union`` / ``blend_join``: ``b`` joined to ``a`` and the seam between them rounded
        ``radius`` (a Combine and a Fillet of the edges where the two met). When SolidCraft refuses the fillet,
        the join stands and the refusal is noted (``notes``); pcad's own fairing: ``pcad_part``."""
        import scraft
        sa, sb = self.body_shape(a), self.body_shape(b)
        self.fuse(a, b)
        try:
            fused = self.body_shape(a)
        except Exception:
            return a
        tol = 1e-3

        def on_both(e):
            m = e.position_at(0.5)
            return sa.distance_to(m) < tol and sb.distance_to(m) < tol
        seam = self._edge_mids(a, on_both, shape=fused)
        if not seam:
            self.notes.append({"blend_join": a, "with": b, "why": "no seam edges found"})
            return a
        try:
            self.fillet(a, seam, radius, feature=feature)
        except scraft.SolidCraftError as e:
            try:
                self.fillet(a, seam, radius * 0.5, feature=feature)
                self.notes.append({"blend_join": a, "with": b, "asked": radius, "got": radius * 0.5})
            except scraft.SolidCraftError:
                self.notes.append({"blend_join": a, "with": b, "asked": radius, "got": 0.0, "why": str(e)[-160:]})
        return a

    # ---- pcad's bodies SolidCraft has no feature for -----------------------------------------------------------------
    def pcad_part(self, name: str, fn: Callable, *args, probe: bool = False, **kw) -> str:
        """pcad's helper ``fn(*args, **kw)`` inserted as the body ``name``, exact (through STEP, a BREP kept beside the
        design when STEP cannot carry it): for what SolidCraft has no feature for: ``spoked_ring``, ``helmet_shell``,
        ``blend_union`` fairings, ``curved_blades``, ``fin_ray_finger``, ``propeller``, ``topopt_plate``,
        ``zip_tie``, ``ribbon``, and every bought part (``ball_bearing``, ``sg90``, ``nema17``, a ``board``).
        ``probe=True`` for a part the design moves (its placement read off the probe)."""
        return self.shape(name, fn(*args, **kw), probe=probe)


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
