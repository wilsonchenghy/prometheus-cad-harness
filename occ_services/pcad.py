"""
pcad — Prometheus CAD helper library for generated build123d code.

Generated models import it with ``from pcad import *``. It exists because the
same few things break LLM-written CAD over and over: hand-rolled involute
gears, fasteners with wrong standard dimensions, fillets that crash the
OpenCASCADE kernel, and turned parts built from stacked cylinders. Each helper
here returns a positioned-at-origin build123d ``Part`` (algebra API) so it
composes with ``+``, ``-``, ``&``, ``Pos()``, ``Rot()``.

Conventions: millimetres, Z is up, parts sit on or are centred about the XY
plane as documented per helper.
"""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from build123d import (
    Align, Axis, Box, BuildLine, BuildPart, BuildSketch, Circle, Compound,
    Cylinder, Edge, Face, Helix, Location, Locations, Mode, Part, Plane,
    PolarLocations, Polygon, Polyline, Pos, Rectangle, RegularPolygon, Rot, Sketch, Solid, Spline,
    Torus, Vector, Wire, chamfer, extrude, fillet, make_face, revolve, sweep, FilletPolyline, Transition,
)

# harness utilities, deliberately not exported (tests/test_cad_pipeline.py: every other public name is)
_INTERNAL = {"CABLE_CURVES", "tessellate_np", "cached_bbox", "geom_key"}
__all__ = [
    "worm", "worm_lead_angle", "worm_efficiency", "N20", "n20_gearmotor", "PRINT_CLEARANCE", "ROD_ENDS", "BELTS", "fillet_polyline", "CAP_SCREW_Z", "helmet_shell", "blend_fairing", "blend_join",
    "tile_surface", "untile", "common_and_cut",                 # booleans on a big loft face, in patches
    # geometry builders
    "include", "profile_extrude", "rounded_profile", "spoked_ring", "revolve_profile", "rounded_box", "hollow_box", "tube",
    "slot_cut", "rib", "loft_sections",
    # robust ops
    "safe_fillet", "safe_chamfer", "edge_break", "touching", "finish", "xt_pair", "plug", "fillet_vertical_edges", "blend_union", "unify", "rounded_plate", "solids_of", "cut_each",
    # structure
    "topopt_plate",
    # power transmission
    "spur_gear", "ring_gear", "rack", "rack_outline", "helical_gear", "pulley", "sprocket",
    "gear_center_distance", "planet_angle", "gear_bending_stress", "cantilever_snap",
    # fasteners / standard parts
    "METRIC", "clearance_hole_d", "tap_drill_d", "hex_nut", "hex_bolt",
    "socket_head_screw", "button_head_screw", "heat_set_insert", "BUTTON_HEAD", "washer", "ball_bearing", "BEARINGS", "threaded_rod", "cable", "auto_route", "ribbon", "cable_length",
    "offset_route", "bundle_routes",
    "counterbore_cut", "countersink_cut", "hole_cut",
    # misc
    "compression_spring", "extension_spring", "check_spec", "measure", "polar_points", "grid_points",
    "C_MIN", "C_CEN", "safe_loft", "fix_orientation",
    # prototyping / 3D printing
    "screw_boss", "heat_set_insert_hole", "INSERTS", "snap_hook", "enclosure", "vent_slots",
    "text_emboss", "text_engrave", "nema17_pattern", "rc_wheel", "fpv_motor", "propeller", "FPV_MOTORS", "hex_hub", "d_shaft", "d_bore_cut", "ball_stud", "ball_stud_height", "rod_end", "rod_end_reach", "turnbuckle",
    "ROD_END", "extrusion_2020", "print_fit",
    # orientation + mechanisms
    "along", "timing_pulley", "hinge_knuckles", "curved_blades",
    "sts3215", "STS3215", "xl330", "xl330_horn", "XL330", "sg90", "sg90_horn", "SG90", "sg90_holder", "sg90_u_bracket", "SG90_ARM_T", "SG90_HOLDER_WALL", "SG90_HOLDER_FACE", "SG90_HOLDER_Z0", "SG90_IDLER_Z1", "SG90_HORN_Z", "SG90_MID_Z", "microswitch", "MICROSWITCH", "header_socket", "IMPERIAL_D", "std_servo", "STD_SERVO", "spline_cut", "joint_frame", "nema17", "nema17_shaft", "fin_ray_finger", "cycloid_disc", "cycloid_outline", "tapered_link", "sts3215_fork", "sts3215_holder", "sts3215_seat", "sts3215_holder_cap", "holder_cap_pilots", "AK60_6", "ak60_6", "ak60_holes", "GL30", "gl30", "gl30_holes",
    "QDD", "QDD_LOOK", "solid_colors", "C_STEEL", "C_ALU", "C_BLACK", "C_BRASS", "C_COPPER", "C_XT30", "C_JST", "C_LABEL", "C_TERMINAL",
    "qdd_actuator", "qdd_holes", "qdd_mount_face", "AK70_10", "ak70_10", "AK80_9", "ak80_9", "AK10_9", "ak10_9",
    "GO_M8010_6", "go_m8010_6", "RMD_X8", "rmd_x8", "RMD_X6", "rmd_x6", "GIM8108_8", "gim8108_8", "zip_tie", "strap", "MGN", "mgn_rail", "mgn_carriage",
]

C_MIN = (Align.CENTER, Align.CENTER, Align.MIN)
C_CEN = (Align.CENTER, Align.CENTER, Align.CENTER)


# ---------------------------------------------------------------------------
# Generic builders
# ---------------------------------------------------------------------------

def include(path: str, **params) -> Dict:
    """Run another program (a sub-assembly: a gimbal module, a gripper) and return its namespace, with top-level
    `NAME = <number>` parameters overridden: ``sub = include("projects/<unit>.py", PITCH=PITCH, YAW=YAW)``, then
    ``sub["parts"]``. Pass the parent's own parameters through, so a MOTION on the parent (which rewrites the parent's
    literals) drives the module too. Relative paths resolve against cad_bench/ and cad_bench/projects/."""
    import os
    import re
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [path, os.path.join(here, "..", "cad_bench", path), os.path.join(here, "..", "cad_bench", "projects", path)]
    fn = next((c for c in cands if os.path.isfile(c)), None)
    if fn is None:
        raise FileNotFoundError(f"include: {path} not found (tried {', '.join(cands)})")
    code = open(fn).read()
    for k, v in params.items():
        pat = re.compile(rf"^({re.escape(k)}\s*=\s*)[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?", re.M)
        if not pat.search(code):
            raise ValueError(f"include: {k} is not a top-level numeric parameter of {path}")
        code = pat.sub(lambda m: f"{m.group(1)}{float(v)!r}", code, count=1)
    ns: Dict = {"__name__": "include"}
    exec(compile(code, fn, "exec"), ns)
    return ns


def profile_extrude(points: Sequence[Tuple[float, float]], height: float,
                    plane: Plane = Plane.XY, both: bool = False) -> Part:
    """Extrude a closed polygon (list of (x, y) in ``plane``) by ``height``.

    Great for L/T/U brackets, cams, arbitrary plates. ``both=True`` extrudes
    symmetrically about the plane.
    """
    pts = [tuple(p) for p in points]
    if pts[0] == pts[-1]:
        pts = pts[:-1]
    with BuildPart() as bp:
        with BuildSketch(plane):
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        extrude(amount=height, both=both)
    return bp.part


def rounded_profile(points: Sequence[Tuple[float, float]], radii, height: float,
                    plane: Plane = Plane.XY, both: bool = False) -> Part:
    """Extrude a closed polygon whose corners are rounded with true arcs, one radius per corner.

    ``radii`` is one number for every corner or a list matching ``points`` (0 = sharp). Convex and concave corners
    both work. A corner whose radius does not fit is retried at 0.75x, 0.5x, 0.25x, and logged like safe_fillet when
    it comes out smaller. The solid always grows along the plane's +normal (both ways with ``both``), whichever way
    the points wind. This is the sketch-then-extrude step: draw the profile in 2D (e.g. fitted to the free space
    on a layout2d sheet), round it there, where the fillet cannot fail on neighbouring 3D features, then extrude.
    """
    pts = [tuple(map(float, p)) for p in points]
    if pts[0] == pts[-1]:
        pts = pts[:-1]
    rs = [float(radii)] * len(pts) if isinstance(radii, (int, float)) else [float(r) for r in radii]
    sk = Sketch() + Polygon(*pts, align=None)
    for (x, y), r in zip(pts, rs):
        if r <= 0:
            continue
        got = 0.0
        for k in (1.0, 0.75, 0.5, 0.25):
            v = [w for w in sk.vertices() if abs(w.X - x) < 1e-4 and abs(w.Y - y) < 1e-4]
            if not v:
                break
            try:
                cand = fillet(v, radius=r * k)
                if cand.area > 0:
                    sk, got = cand, r * k
                    break
            except Exception:
                continue
        if got < r - 1e-9:
            FILLET_LOG.append({"asked": round(r, 2), "got": round(got, 2), "edges": 1, "applied": int(got > 0)})
    return extrude(plane * sk, amount=height, dir=plane.z_dir, both=both)


def spoked_ring(r_in: float, r_out: float, height: float, spokes: Sequence[float], spoke_w: float = 8.0,
                band: float = 3.0, hub: float = 4.0, corner_r: float = 3.0, z0: float = 0.0,
                extra: Sequence = ()) -> Part:
    """A wheel-like ring (bulkhead / centering ring / mount ring): an outer band ``band`` thick, an inner hub ``hub``
    thick, joined by radial spokes at the given angles (deg, spoke_w wide), with rounded windows between them (one
    radius family, true arcs). ``extra`` = more 2D faces (XY, in place) that stay solid, e.g. where a plate lands.
    The load path is explicit: put spokes where the loads enter (pins, bolts)."""
    ann = Circle(r_out) - Circle(r_in)
    keep = Circle(r_out) - Circle(r_out - band)
    if hub > 0:
        keep += Circle(r_in + hub) - Circle(r_in)
    for a in spokes:
        mid = (r_in + r_out) / 2
        keep += Rot(0, 0, a) * Pos(mid, 0) * Rectangle(r_out - r_in, spoke_w)
    for f in extra:
        keep += f
    import build123d as _bd
    windows = []
    def _faces(x):                                       # offset may hand back a face, a sketch or a ShapeList
        if x is None:
            return []
        if hasattr(x, "faces"):
            return list(x.faces())
        return [f for y in x for f in _faces(y)]

    for w in (ann - keep).faces():
        err = None
        for r in (corner_r, 0.6 * corner_r, 0.35 * corner_r):  # an acute corner (a foot meeting the band) may need less
            try:
                got = []
                for g in _faces(_bd.offset(w, amount=-r, kind=_bd.Kind.ARC)):   # a narrow neck splits the window
                    got += _faces(_bd.offset(g, amount=r, kind=_bd.Kind.ARC))
                windows += got
                if r < corner_r:
                    FILLET_LOG.append({"asked": corner_r, "got": r, "edges": 1, "applied": 1,
                                       "note": "spoked_ring window: an acute corner took a smaller radius"})
                err = None
                break
            except Exception as e:
                err = e
        if err is not None:                              # a window that cannot be rounded stays solid: say so
            FILLET_LOG.append({"asked": corner_r, "got": 0.0, "edges": 1, "applied": 0, "note": f"spoked_ring window: {err}"})
    ring = Pos(0, 0, z0) * (Cylinder(r_out, height, align=C_MIN) - Cylinder(r_in, height, align=C_MIN))
    if windows:                                          # (one cut of every window: a chain re-cuts the whole ring each time)
        ring -= [Pos(0, 0, z0 - 0.5) * extrude(w, height + 1.0, dir=(0, 0, 1)) for w in windows]   # (a face's own normal may be -Z)
    return ring


def revolve_profile(rz_points: Sequence[Tuple[float, float]], angle: float = 360) -> Part:
    """Lathe a closed (radius, z) profile around the Z axis.

    Use for shafts, flanges, knobs, bottles, pulleys, nozzles — anything turned.
    Points are (r, z) with r >= 0; the profile is closed automatically. Include
    points on the axis (r = 0) for solid parts, keep r > 0 for bored parts.
    """
    pts = [(float(r), float(z)) for r, z in rz_points]
    if pts[0] == pts[-1]:
        pts = pts[:-1]
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        revolve(axis=Axis.Z, revolution_arc=angle)
    return bp.part


def rounded_box(length: float, width: float, height: float, radius: float = 0,
                vertical_only: bool = True, align=C_MIN) -> Part:
    """Box with rounded vertical edges (or all edges with vertical_only=False)."""
    b = Box(length, width, height, align=align)
    if radius <= 0:
        return b
    edges = b.edges().filter_by(Axis.Z) if vertical_only else b.edges()
    return safe_fillet(b, edges, radius)


def hollow_box(length: float, width: float, height: float, wall: float,
               open_top: bool = True, corner_radius: float = 0, floor: Optional[float] = None,
               open_bottom: bool = False) -> Part:
    """Enclosure / tray: outer size L x W x H sitting on z=0, uniform wall.

    ``open_top`` leaves the top face open (a tray/box body). ``floor`` sets a
    different bottom thickness (defaults to ``wall``). ``open_bottom=True`` gives
    a lid / cover: closed on top, open underneath, still occupying z 0..H.
    """
    if open_bottom:
        shell = hollow_box(length, width, height, wall, True, corner_radius, floor)
        return Pos(0, 0, height) * (Rot(180, 0, 0) * shell)
    floor = wall if floor is None else floor
    outer = rounded_box(length, width, height, corner_radius)
    inner_r = max(corner_radius - wall, 0)
    inner_h = height - floor + (0.01 if open_top else -wall)
    if inner_h <= 0:
        return outer
    inner = rounded_box(length - 2 * wall, width - 2 * wall, inner_h, inner_r)
    return outer - Pos(0, 0, floor) * inner


def tube(outer_d: float, inner_d: float, length: float, align=C_MIN) -> Part:
    """Hollow cylinder along Z."""
    t = Cylinder(outer_d / 2, length, align=align)
    if inner_d > 0:
        t = t - Cylinder(inner_d / 2, length + 2, align=align).moved(
            Location((0, 0, -1 if align[2] == Align.MIN else 0)))
    return t


def slot_cut(length: float, width: float, depth: float) -> Part:
    """Obround (stadium) tool body centred at origin along X, from z=0 down by depth... use with '-'.

    ``length`` is the overall slot length (end to end). Returned solid spans
    z in [-depth, 0] — position it at the top face then subtract.
    """
    from build123d import SlotOverall
    with BuildPart() as bp:
        with BuildSketch():
            SlotOverall(length, width)
        extrude(amount=-depth)
    return bp.part


def rib(points: Sequence[Tuple[float, float]], thickness: float, plane: Plane = Plane.XZ) -> Part:
    """Gusset / rib: closed polygon in ``plane`` extruded symmetrically by ``thickness``."""
    return profile_extrude(points, thickness / 2, plane=plane, both=True)


def fix_orientation(solid):
    """Return the solid with outward normals. Lofts/sweeps sometimes come out inside-out
    (negative volume), which silently breaks every later boolean (fused parts vanish)."""
    try:
        if solid.volume < 0:
            from build123d import Solid as _Solid
            return _Solid(solid.wrapped.Reversed())
    except Exception:
        pass
    return solid


def safe_loft(sections, ruled: bool = False):
    """loft() that always returns a correctly oriented solid (see fix_orientation)."""
    from build123d import loft
    return fix_orientation(loft(list(sections), ruled=ruled))


def loft_sections(sections: Sequence[Tuple[float, Sketch]]) -> Part:
    """Loft through (z, sketch) pairs, e.g. [(0, Circle(20)), (50, Rectangle(10, 10))]."""
    faces = [Pos(0, 0, z) * s for z, s in sections]
    return safe_loft(faces)


# ---------------------------------------------------------------------------
# Robust edge treatments
# ---------------------------------------------------------------------------

class _FilletLog(list):
    """safe_fillet / blend_union calls that did not get what was asked (reported back by the runner). Each entry
    records the line of the design program it came from, so the feedback can say where."""

    def append(self, e):
        if isinstance(e, dict) and "line" not in e:
            import inspect
            for fr in inspect.stack(context=0)[1:]:
                if fr.filename == "<generated_model>":
                    e["line"] = fr.lineno
                    break
            for fr in inspect.stack(context=0)[1:]:
                if fr.function in ("blend_union", "safe_fillet"):
                    e.setdefault("call", fr.function)
        super().append(e)


FILLET_LOG: List[Dict] = _FilletLog()


def safe_fillet(part, edges, radius: float, min_radius_ratio: float = 0.25):
    """Fillet that never kills the build: retries smaller radii, then skips.

    OpenCASCADE throws on radii that consume a whole face; LLMs guess radii.
    Tries radius, then 0.75r, 0.5r, 0.25r; then edge by edge at 0.25r; returns the part unchanged if all fail.
    Every reduced or skipped fillet is recorded in FILLET_LOG, and the build feedback reports it, so a model
    can tell that its rounds came out smaller than asked (or not at all) instead of silently getting a boxy part.
    """
    edges = list(edges)
    if not edges or radius <= 0:
        return part
    r = radius
    while r >= radius * min_radius_ratio - 1e-9:
        try:
            out = fillet(edges, r) if not hasattr(part, "fillet") else part.fillet(r, edges)
            if out is not None and out.is_valid:
                if r < radius - 1e-9:
                    FILLET_LOG.append({"asked": round(radius, 2), "got": round(r, 2), "edges": len(edges), "applied": len(edges)})
                return out
        except Exception:
            pass
        r *= 0.75 if r > radius * 0.5 else 0.66
    # last resort: edge-by-edge
    out = part
    applied = 0
    for e in edges:
        try:
            cand = out.fillet(radius * min_radius_ratio, [e])
            if cand.is_valid:
                out = cand
                applied += 1
        except Exception:
            continue
    FILLET_LOG.append({"asked": round(radius, 2), "got": round(radius * min_radius_ratio, 2) if applied else 0.0,
                       "edges": len(edges), "applied": applied})
    return out


def safe_chamfer(part, edges, length: float):
    edges = list(edges)
    if not edges or length <= 0:
        return part
    for L in (length, length * 0.75, length * 0.5, length * 0.25):
        try:
            out = part.chamfer(L, None, edges)
            if out is not None and out.is_valid:
                return out
        except Exception:
            continue
    return part


def xt_pair(length: float, width: float, height: float, wires: float = 0.0):
    """A mated AMASS XT pair (XT30 / XT60 / XT90 / AS150 class) inside the envelope length (along X) x width x height,
    centred like Box(length, width, height): two D-profile nylon housings (the top corners chamfered, the polarising
    shape), the split line between them, the contact bores' ends showing, rounded small edges. It fills the same
    space a Box stand-in did, so a design's checks do not change; it renders as the connector, not a block.
    ``wires`` > 0: the solder-cup ends get a round boss of that diameter for each wire (cable along X).
    Sizes: XT30 ~10 x 5 x 32 mated, XT60 ~16 x 8 x 40, XT90 ~21 x 10 x 50 (width x height x mated length)."""
    L, W, H = float(length), float(width), float(height)
    c = min(0.28 * H, 0.2 * W)

    def half(x0, x1):
        b = Pos((x0 + x1) / 2, 0, 0) * Box(abs(x1 - x0), W, H)
        top = [e for e in b.edges().filter_by(Axis.X) if e.center().Z > 0]
        b = safe_chamfer(b, top, c)                                     # the D profile: top corners cut
        return safe_fillet(b, b.edges().filter_by(Axis.Y) + b.edges().filter_by(Axis.Z), min(0.6, 0.1 * H))
    gap = min(0.6, 0.03 * L)
    out = half(-L / 2, -gap / 2) + half(gap / 2, L / 2)
    out += Box(gap + 0.02, W - 2 * c, H - 2 * c)                        # the mating faces seen through the split
    pitch = 0.5 * W
    for sx in (-1, 1):                                                  # contact / wire bores in each end face
        for dy in (-pitch / 2, pitch / 2):
            out -= Pos(sx * (L / 2 - 1.0), dy, -0.05 * H) * Rot(0, 90, 0) * Cylinder(min(0.2 * W, 0.3 * H), 2.2)
    return out


def plug(lo, hi, cable=(1, 0, 0), pins: int = 2, up=(0, 0, 1)):
    """A wire-to-board plug's housing (JST XH / PH / GH, Molex, MR30, Dupont class) drawn inside the box lo..hi that a
    stand-in reserved, so a design's checks do not change; it renders as a plug, not a block. ``cable``: the axis the
    wires leave along (from the mating face to the cable end); ``up``: the housing's top (the latch side); ``pins``:
    the wire entries in a row across the cable end. The mating face stays full and crisp (it seats on the header);
    the edges along the cable are rounded, the cable end is broken and shows one bore per wire, and a shallow line
    across the top marks the latch. Only material inside the envelope is removed."""
    lo, hi = [float(v) for v in lo], [float(v) for v in hi]
    cx = Vector(*cable).normalized()
    cz = Vector(*up).normalized()
    cy = cz.cross(cx)
    ext = [hi[i] - lo[i] for i in range(3)]
    dims = lambda d: abs(d.X) * ext[0] + abs(d.Y) * ext[1] + abs(d.Z) * ext[2]
    L, W, H = dims(cx), dims(cy), dims(cz)
    b = Box(L, W, H)
    r = min(0.8, 0.15 * min(W, H))
    b = safe_fillet(b, b.edges().filter_by(Axis.X), r)
    b = safe_fillet(b, [e for e in b.edges() if e.center().X > L / 2 - 1e-3], min(0.5, 0.6 * r))
    n = max(1, int(pins))
    pitch = W / n
    d = min(0.45 * pitch, 0.35 * H)
    for i in range(n):
        y = -W / 2 + pitch * (i + 0.5)
        b -= Pos(L / 2 - 1.0, y, -0.1 * H) * Rot(0, 90, 0) * Cylinder(d / 2, 2.4)
    groove = min(1.0, 0.1 * L)
    b -= Pos(-L / 2 + 0.35 * L, 0, H / 2) * Box(groove, W - 2 * r - 0.4, min(0.5, 0.08 * H) * 2)
    loc = Location(Plane(origin=tuple((lo[i] + hi[i]) / 2 for i in range(3)), x_dir=cx, z_dir=cz))
    return loc * b


def finish(parts: dict, purchased=(), process=None, sizes=None, skip=(), mating: bool = True) -> dict:
    """Break the outside edges of every designed part in ``parts`` ({name: shape}) in one call, the last line of a
    program, sized by how each part is made: printed / moulded R0.8, machined (cnc*, turned) 0.5 x 45 chamfers, wood
    R2.5; sheet, laser, pcb, film, fabric and cable parts and everything in ``purchased`` / ``skip`` are left alone.
    ``sizes`` = {part: size} overrides; a part's size is capped at 15 % of its thinnest side. With ``mating`` the edges
    that lie on a neighbouring part (a seat, a tab in a slot, a rail's shoulder) stay crisp (pcad.touching).
    Returns a new dict. A part that moves with a MOTION parameter is better broken in its own frame before it is
    placed (edge_break is cached by geometry, so the same shape at every pose costs nothing)."""
    bought = set(str(n) for n in purchased) | set(skip)
    proc = process or {}
    sizes = sizes or {}
    out = dict(parts)
    boxes = {n: s_.bounding_box(optimal=False) for n, s_ in parts.items() if s_ is not None and hasattr(s_, "bounding_box")}

    def near(n):
        b = boxes.get(n)
        if b is None:
            return []
        res = []
        for m, c in boxes.items():
            if m == n or c is None:
                continue
            if (b.min.X <= c.max.X + 0.5 and c.min.X <= b.max.X + 0.5 and b.min.Y <= c.max.Y + 0.5 and
                    c.min.Y <= b.max.Y + 0.5 and b.min.Z <= c.max.Z + 0.5 and c.min.Z <= b.max.Z + 0.5):
                res.append(parts[m])
        return res
    for n, s_ in parts.items():
        if s_ is None or n in bought or not hasattr(s_, "faces"):
            continue
        pr = str(proc.get(n, "print") if isinstance(proc, dict) else (proc or "print")).lower()
        if pr.startswith(("sheet", "laser", "pcb", "film", "fabric", "cable")):
            continue
        machined = pr.startswith(("cnc", "turn", "mill", "lathe"))
        size = sizes.get(n, 2.5 if pr.startswith("wood") else 0.5 if machined else 0.8)
        b = boxes[n]
        size = min(size, 0.15 * min(b.size.X, b.size.Y, b.size.Z))
        if size < 0.2:
            continue
        out[n] = edge_break(s_, size, chamfer=machined, keep=touching(*near(n)) if mating else None)
    return out


def touching(*shapes, tol: float = 0.3):
    """A ``keep`` for edge_break: True for an edge whose midpoint lies on (within ``tol`` of) any of ``shapes`` - the
    shoulder line where a rail meets a leg, a tab that sits in another plate's slot: mating edges stay crisp."""
    shapes = [s_ for s_ in shapes if s_ is not None]

    def keep(e):
        c = e.center()
        return any(s_.distance_to(c) < tol for s_ in shapes)
    return keep


class _EdgeBreakNoCache(Exception):
    """a result edge_break returns but must not cache (OCC crashed or hung this time)"""

    def __init__(self, out, logs):
        super().__init__("not cached")
        self.out, self.logs = out, logs


def edge_break(part, size: float = 0.8, chamfer: bool = False, keep=None, max_len: float = 0.0, budget_s: float = 8.0,
               openings: bool = True):
    """Break the raw sharp OUTSIDE edges of a finished part, as a professional drawing's "break all edges" note does:
    the exposed convex edges (both faces look out into free space; not hole rims, not pocket rims: those stay
    sharp, they are seats and mating edges) whose faces turn >= 60 deg get an R``size`` round (or a ``size`` x 45
    chamfer with ``chamfer=True``: machined parts, and print-bed edges, which a round would overhang).

    ``openings=False`` leaves the edges of through-openings sharp (a window's or slot's inner contour in a plate:
    deburred, not chamfered, on most machined plate drawings).
    ``budget_s``: a guard against an OCC fillet that hangs (one ran 118 s): the fallback (when not every edge takes the
    size at once) is stopped after max(180 s, 10 x this), keeping its last finished round (generous on purpose: a busy
    machine must not change the geometry). The fallback itself is bounded by a
    count of attempts, not by time, so the result does not depend on how busy the machine is.
    ``keep``: a function edge -> True for edges to leave sharp (a mating face's border: ``lambda e: e.center().Z <
    0.1``); ``max_len`` > 0 skips edges longer than that. Do it LAST, after every cut and hole: a round made before
    a later cut is cut into a scoop. Never fails the build: a round that will not build comes out smaller or not at
    all (FILLET_LOG reports it). Sizes that read right: 0.5-1 on small printed or machined parts, 1.5-3 on hand-sized
    bodies (a lamp base, an enclosure), 2-4 on furniture arrises; one size per part (one radius family).
    The build's "Looks:" feedback (form_check.edge_breaks) names the parts that need it."""
    if keep is None:                                 # posed by a Location (a MOTION pose): round the part in its own
        try:                                         # frame, so every pose is the same geometry and hits the cache (the
            loc = part.location                      # desk arm's posed links re-rounded each pose: 15 s -> 467 s a round)
            if loc is not None and any(abs(x) > 1e-9 for t in loc.to_tuple() for x in t):
                return edge_break(part.located(Location()), size, chamfer, None, max_len, budget_s,
                                  openings).located(loc)
        except Exception:
            pass
    try:
        from form_check import outer_edges
    except ImportError:
        from .form_check import outer_edges
    if not openings:
        inner = set()
        for f in part.faces():
            for w in f.inner_wires():
                inner.update(hash(e) for e in w.edges())
        keep0 = keep
        keep = (lambda e: hash(e) in inner or bool(keep0 and keep0(e)))
    ck_ = None
    if not _os.environ.get("PROMETHEUS_NO_BUILD_CACHE"):  # MOTION re-runs the program per pose: same part, same answer
        try:
            def _sig(v, depth=0):                  # closure values: shapes by their geometry, not their address
                if getattr(v, "wrapped", None) is not None:
                    return geom_key(v)
                if callable(v) and hasattr(v, "__code__") and depth < 3:
                    return (v.__code__.co_code, _consts(v.__code__),
                            tuple(_sig(c.cell_contents, depth + 1) for c in (v.__closure__ or ())))
                if isinstance(v, (list, tuple)) and depth < 3:
                    return tuple(_sig(x, depth + 1) for x in v)
                if isinstance(v, (set, frozenset)):
                    return tuple(sorted(map(repr, v)))
                return repr(v)
            def _globals(f):                       # the module-level names it reads (the chair's _legs_now)
                g = getattr(f, "__globals__", {}) or {}
                return tuple((nm, _sig(g[nm])) for nm in f.__code__.co_names
                             if nm in g and not isinstance(g[nm], type(_os)))
            def _consts(co):                       # nested code objects by their bytes (their repr holds an address)
                return tuple((c.co_code, _consts(c)) if hasattr(c, "co_code") else repr(c) for c in co.co_consts)
            kk = None if keep is None else (keep.__code__.co_code, _consts(keep.__code__),
                                            tuple(_sig(c.cell_contents) for c in (keep.__closure__ or ())),
                                            _globals(keep))
            ck_ = ("edge_break", geom_key(part), float(size), bool(chamfer), float(max_len), kk)
            hit = _BUILD_CACHE.get(ck_)
            if hit is not None:
                FILLET_LOG.extend(hit[1])
                return _fresh_build(hit[0])
        except Exception:
            ck_ = None
    n_log = len(FILLET_LOG)
    out = None
    if ck_ is not None and not _os.environ.get("PROMETHEUS_NO_DISK_CACHE"):
        # across builds (a round of the design loop rebuilds the same parts): keyed by the geometry, the arguments
        # and everything keep reads (its code, its closure, the module names it uses; shapes by their geometry)
        try:
            try:
                from step_assembly import memo
            except ImportError:
                from .step_assembly import memo
            dk = ("edge_break", 10, ck_, bool(openings))  # geometry + arguments + what keep reads (closure, globals); 10: no triangulation stored

            def build():
                n_ = len(FILLET_LOG)
                o_ = _edge_break(part, size, chamfer, keep, max_len, outer_edges, budget_s)
                try:
                    from OCP.BRepTools import BRepTools as _BT
                    _BT.Clean_s(o_.wrapped)                  # stored without a triangulation
                except Exception:
                    pass
                logs = [{k: v for k, v in e.items()} for e in FILLET_LOG[n_:]]
                del FILLET_LOG[n_:]
                if any(("crashed" in str(e.get("note"))) or ("stopped" in str(e.get("note"))) for e in logs):
                    raise _EdgeBreakNoCache(o_, logs)        # an accident of this run: never kept for the next
                return (o_, logs)
            try:
                o_, logs = memo(dk, build, disk=True)
            except _EdgeBreakNoCache as nc:
                o_, logs = nc.out, nc.logs
            if o_ is not None:
                FILLET_LOG.extend(logs or [])
                out = o_
        except Exception:
            out = None
    if out is None:
        out = _edge_break(part, size, chamfer, keep, max_len, outer_edges, budget_s)
    try:
        bad = out is not part and not out.is_valid
    except Exception:
        bad = True
    if bad:                                          # never hand back a broken solid: the part as it was, reported
        FILLET_LOG.append({"asked": round(size, 2), "got": 0.0, "edges": 1, "applied": 0, "done_frac": 0.0,
                           "note": "edge_break: the rounded part came out invalid; left as it was"})
        out = part
    try:                                             # no triangulation left on it (the ray tests' coarse mesh, or one
        from OCP.BRepTools import BRepTools as _BT   # read back from the cache): the next mesher would reuse it
        _BT.Clean_s(out.wrapped)
    except Exception:
        pass
    if ck_ is not None:
        if len(_BUILD_CACHE) > 2000:
            _BUILD_CACHE.clear()
        _BUILD_CACHE[ck_] = (out, [dict(e) for e in FILLET_LOG[n_log:]])
        return _fresh_build(out)
    return out


def _edge_break(part, size, chamfer, keep, max_len, outer_edges, budget_s, isolated=True, on_progress=None):
    import copy as _copy
    _deep = _copy.deepcopy                           # BRepBuilderAPI_Copy: a shape that shares nothing
    try:
        from kinematics import _manifold_uncached as _closed_mesh
    except ImportError:
        try:
            from .kinematics import _manifold_uncached as _closed_mesh
        except ImportError:
            _closed_mesh = None
    def sharp_now(p):
        oe = outer_edges(p) or []
        return [r["edge"] for r in oe if r["sharp"] and (not keep or not keep(r["edge"]))
                and (max_len <= 0 or r["length"] <= max_len)]

    def op(p, es, r):
        try:
            out_ = p.chamfer(r, None, es) if chamfer else p.fillet(r, es)
            if out_ is None or not out_.is_valid:
                return None
            if _scoops is not None and len(_scoops(out_)) > scoops0:   # a hole now breaks into the new round: a scoop,
                return None                                              # worse than the sharp edge it replaced
            t_ = _deep(out_)                         # it must survive meshing too: some fillets pass BRepCheck and
            if _closed_mesh is not None:             # break once BRepMesh runs. The test the build's mesh check uses
                return out_ if _closed_mesh(t_) is not None and t_.is_valid else None   # (kinematics._manifold)
            t_.tessellate(0.3, 0.5)
            return out_ if t_.is_valid else None
        except Exception:
            return None
    edges = sharp_now(part)
    if not edges or size <= 0:
        return part
    try:
        from form_check import hole_scoops as _scoops
    except ImportError:
        try:
            from .form_check import hole_scoops as _scoops
        except ImportError:
            _scoops = None
    scoops0 = len(_scoops(part)) if _scoops is not None else 0
    out = op(part, edges, size)
    if out is not None:
        return out
    if isolated and not _os.environ.get("PROMETHEUS_EDGE_BREAK_INPROC"):
        # the fallback fillets many subsets, and OpenCASCADE can SEGFAULT on one (an RC car's bumper plate did): run
        # it in a child process, so a crash costs this part its edge breaks, never the build
        # (not os.fork(): OCC's own thread pools deadlock a forked child; every one timed out)
        allowed = {hash(e) for e in edges}
        kept = [r["edge"] for r in (outer_edges(part) or []) if r["sharp"] and hash(r["edge"]) not in allowed]
        return _edge_break_isolated(part, kept, size, chamfer, max_len, budget_s)
    import time as _time
    ops_left = [48]                                  # attempts in the fallback: deterministic, unlike a clock
    L0 = sum(e.length for e in edges) or 1.0
    frac = lambda left__: round(1.0 - sum(e.length for e in left__) / L0, 3)   # share of the sharp length broken
    short = [e for e in edges if e.length < max(4.0 * size, 2.0)]   # a sheet's thickness edges at sharp plan corners:
    if short and len(short) < len(edges):                              # three sharp edges at one vertex refuse to
        rest = [e for e in edges if e.length >= max(4.0 * size, 2.0)]  # round together; round the rest, then retry them
        out = op(part, rest, size)
        if out is not None:
            out = _deep(out)
            if on_progress:
                on_progress(out)
            left_ = sharp_now(out)
            out2 = op(_deep(out), left_, size) if left_ else None
            out = out2 if out2 is not None else out
            left_ = sharp_now(out)
            if left_:
                FILLET_LOG.append({"asked": round(size, 2), "got": round(size, 2), "edges": len(edges),
                                   "applied": len(edges) - len(left_), "done_frac": frac(left_), "note": "edge_break"})
            return out
    # all at once failed (a corner, an edge near a hole or a thin wall): find the chains that can take the size by
    # divide and conquer (try half the chains together; split only a half that fails), round those together, then
    # retry what is left at 0.5 and 0.3 of the size; an arris split at a taper's kink is one chain. Whatever stays
    # sharp is reported in FILLET_LOG (and measured again by the build's edge_breaks check).
    n0, out, sizes = len(edges), part, []
    vk = lambda v: (round(v.X, 3), round(v.Y, 3), round(v.Z, 3))

    def chains(es):
        ends = []
        for e in es:
            d = {}
            for t_, sgn in ((0.0, -1.0), (1.0, 1.0)):
                try:
                    d[vk(e.position_at(t_))] = e.tangent_at(t_) * sgn
                except Exception:
                    pass
            ends.append(d)
        groups, seen = [], set()
        for i in range(len(es)):
            if i in seen:
                continue
            comp, todo = [], [i]
            seen.add(i)
            while todo:
                j = todo.pop()
                comp.append(j)
                for k in range(len(es)):
                    if k not in seen and any(ends[k].get(v) is not None and -tj.dot(ends[k][v]) > math.cos(math.radians(35))
                                             for v, tj in ends[j].items()):
                        seen.add(k)
                        todo.append(k)
            groups.append([es[j] for j in comp])
        return sorted(groups, key=lambda g: -sum(e.length for e in g))

    def accept(base_, r, acc, groups):              # -> (accepted edges, the part rounded with them or None)
        best = None
        stack = [groups]
        while stack:
            gs = stack.pop()
            trial = acc + [e for g in gs for e in g]
            if ops_left[0] <= 0:                     # out of attempts: what is left stays sharp (reported)
                break
            ops_left[0] -= 1
            res = op(base_, trial, r)
            if res is not None:                      # a snapshot: a later failed attempt on a shape can damage
                acc, best = trial, _deep(res)        # the shapes it shares sub-shapes with (OCC tolerances)
            elif len(gs) > 1:
                stack += [gs[len(gs) // 2:], gs[:len(gs) // 2]]
        return acc, best
    cur = edges
    for r in (size, size * 0.5):                     # (a third, smaller pass hung OCC and reads as sharp anyway)
        if not cur:
            break
        acc, res = accept(out, r, [], chains(cur))
        if res is not None:
            out = res
            sizes.append(r)
            cur = sharp_now(out)
            if on_progress:
                on_progress(out)
    left = len(cur)
    small = min(sizes) if sizes else 0.0
    if left or small < size - 1e-9:
        FILLET_LOG.append({"asked": round(size, 2), "got": round(small, 2), "edges": n0, "applied": max(0, n0 - left),
                           "done_frac": frac(cur), "note": "edge_break"})
    return out


_EB_POOL = None
_EB_FORKED = False                                   # this process is a fork (a MOTION pose of the build)


def _eb_mark_fork():
    global _EB_FORKED, _EB_POOL
    _EB_FORKED = True
    _EB_POOL = None                                  # (the parent's: its manager thread did not come along)


try:
    import os as _os_fork
    _os_fork.register_at_fork(after_in_child=_eb_mark_fork)
except AttributeError:                               # (no fork on this platform)
    pass


def _eb_pool():
    """one spawned worker for edge_break's fallbacks, reused across parts and MOTION re-runs (spawn, not fork: OCC's
    thread pools deadlock a forked child). Not in a forked process: a MOTION pose forked from the build inherited the
    parent's pool, whose manager thread lives only in the parent, so a submit waited out the 180 s limit and kept a
    partial round (the phone stand's cradle came out 70069.7 mm3 in the poses and 69848.5 in the build, a false
    "changes shape", found by the SolidCraft port, Nov 27), and a new spawn pool made in the fork hung outright.
    There the caller runs the fallback as a plain child process instead (_edge_break_isolated)."""
    global _EB_POOL
    if _EB_FORKED:
        raise RuntimeError("edge_break: no worker pool in a forked process")
    if _EB_POOL is None:
        import concurrent.futures as _cf
        import multiprocessing as _mp
        _os.environ["PROMETHEUS_EDGE_BREAK_INPROC"] = _os.environ.get("PROMETHEUS_EDGE_BREAK_INPROC", "")
        _EB_POOL = _cf.ProcessPoolExecutor(max_workers=1, mp_context=_mp.get_context("spawn"),
                                           initializer=_eb_worker_init)
    return _EB_POOL


def _eb_worker_init():
    _os.environ["PROMETHEUS_EDGE_BREAK_INPROC"] = "1"          # the worker does the work itself


def _eb_pool_reset(kill: bool = False):
    global _EB_POOL
    pool, _EB_POOL = _EB_POOL, None
    if pool is None:
        return
    if kill:
        for pr in list(getattr(pool, "_processes", {}).values()):
            try:
                pr.kill()
            except Exception:
                pass
    try:
        pool.shutdown(wait=False, cancel_futures=True)
    except Exception:
        pass


def _edge_break_isolated(part, kept, size, chamfer, max_len, budget_s):
    """_edge_break's fallback in a child process (BREP in, BREP out). The edges ``keep`` held back go along as a
    compound: the child keeps any edge lying on one of them (a split piece of a kept edge stays kept)."""
    import json as _json
    import subprocess
    import sys as _sys
    import tempfile
    from build123d import Compound, import_brep, export_brep
    d = tempfile.mkdtemp(prefix="edge_break_")
    fi, fk, fo, fl = (_os.path.join(d, n) for n in ("in.brep", "kept.brep", "out.brep", "log.json"))
    export_brep(part, fi)
    if kept:
        export_brep(Compound(children=list(kept)), fk)
    code = ("import sys; sys.path.insert(0, sys.argv[1]); import pcad; pcad._edge_break_main(sys.argv[2:])")
    here = _os.path.dirname(_os.path.abspath(__file__))
    env = {**_os.environ, "PROMETHEUS_EDGE_BREAK_INPROC": "1"}
    partial = False
    argv = [fi, fk if kept else "-", fo, fl, repr(float(size)), "1" if chamfer else "0", repr(float(max_len)),
            repr(float(budget_s))]
    limit = max(180.0, 10.0 * budget_s)               # only for a true hang (one OCC fillet ran 118 s): never load
    ok = None
    try:                                             # a worker process kept for the whole build (no start-up per part)
        import concurrent.futures as _cf
        fut = _eb_pool().submit(_edge_break_main, argv)
        try:
            fut.result(timeout=limit)
            ok = _os.path.exists(fo)
        except _cf.TimeoutError:
            _eb_pool_reset(kill=True)
            ok = False
        except Exception:                            # the worker died (a segfault): a fresh one for the next part
            _eb_pool_reset(kill=True)
            ok = False
        partial = not ok and _os.path.exists(fo)     # the worker saves its best result after every round
    except Exception:
        ok = None
    if ok is None:                                   # no pool: a plain child process
        try:
            r = subprocess.run([_sys.executable, "-c", code, here] + argv, env=env, capture_output=True, timeout=limit)
            ok = r.returncode == 0 and _os.path.exists(fo)
            partial = not ok and _os.path.exists(fo)
        except subprocess.TimeoutExpired:
            partial = _os.path.exists(fo)
            ok = False
        except Exception:
            ok = False
    try:
        if partial:
            out = import_brep(fo)
            sol = out.solids()
            out = sol[0] if len(sol) == 1 else out
            try:
                from form_check import edge_breaks as _eb
            except ImportError:
                from .form_check import edge_breaks as _eb
            e0, e1 = _eb(part), _eb(out)
            frac = 1.0 - (e1["sharp_mm"] or 0.0) / e0["sharp_mm"] if e0.get("sharp_mm") else 0.0
            FILLET_LOG.append({"asked": round(size, 2), "got": round(size, 2), "edges": 1, "applied": 0,
                               "done_frac": round(frac, 3), "note": "edge_break (stopped at its time limit)"})
            return out
        if ok:
            out = import_brep(fo)
            sol = out.solids()
            out = sol[0] if len(sol) == 1 else out
            for e_ in (_json.loads(open(fl).read()) if _os.path.exists(fl) else []):
                FILLET_LOG.append(e_)                # (append: it records the program line)
            return out
        FILLET_LOG.append({"asked": round(size, 2), "got": 0.0, "edges": 1, "applied": 0, "done_frac": 0.0,
                           "note": "edge_break: OpenCASCADE crashed on this part's rounds; left as it was"})
        return part
    finally:
        import shutil
        shutil.rmtree(d, ignore_errors=True)


def _edge_break_main(argv):
    """the child side of _edge_break_isolated"""
    import json as _json
    from build123d import import_brep, export_brep
    try:
        from form_check import outer_edges
    except ImportError:
        from .form_check import outer_edges
    fi, fk, fo, fl, size, chamfer, max_len, budget_s = argv
    part = import_brep(fi)
    sol = part.solids()
    part = sol[0] if len(sol) == 1 else part
    kept = import_brep(fk) if fk != "-" else None
    keep = (lambda e: kept.distance_to(e.center()) < 0.05) if kept is not None else None
    n0 = len(FILLET_LOG)

    def save(o):                                     # a checkpoint the parent takes if this process is stopped
        export_brep(o, fo + ".tmp")
        _os.replace(fo + ".tmp", fo)
    out = _edge_break(part, float(size), chamfer == "1", keep, float(max_len), outer_edges, float(budget_s), isolated=False,
                      on_progress=save)
    export_brep(out, fo)
    open(fl, "w").write(_json.dumps([{k: v for k, v in e.items()} for e in FILLET_LOG[n0:]]))


def fillet_vertical_edges(part, radius: float):
    """Round every edge parallel to Z (typical plate/bracket corner rounding)."""
    return safe_fillet(part, part.edges().filter_by(Axis.Z), radius)


# ---------------------------------------------------------------------------
# Gears
# ---------------------------------------------------------------------------

def _involute_tooth_profile(module: float, teeth: int, pressure_angle: float,
                            clearance: float, backlash: float, pts_per_flank: int = 10,
                            profile_shift: float = 0.0, addendum: float = 1.0):
    """Return closed polygon points of a full external involute gear outline."""
    m, z = module, teeth
    alpha = math.radians(pressure_angle)
    rp = m * z / 2
    rb = rp * math.cos(alpha)
    ra = rp + m * (addendum + profile_shift)
    rf = max(rp - m * (1.25 + clearance - 0.25 - profile_shift), 0.1 * rp)
    # tooth half-thickness angle at pitch circle
    s = math.pi * m / 2 - backlash / 2 + 2 * profile_shift * m * math.tan(alpha)
    half_ang_pitch = s / (2 * rp)
    inv = lambda a: math.tan(a) - a
    inv_alpha = inv(alpha)

    def flank(sign):
        pts = []
        r_start = max(rb, rf)
        for i in range(pts_per_flank + 1):
            r = r_start + (ra - r_start) * i / pts_per_flank
            a_r = math.acos(min(1.0, rb / r))
            theta = half_ang_pitch + inv_alpha - inv(a_r)
            pts.append((r, sign * theta))
        return pts

    right = flank(-1)  # angle measured from tooth centerline
    left = flank(1)
    pitch_ang = 2 * math.pi / z
    outline = []
    for k in range(z):
        c = k * pitch_ang
        tooth = []
        # root point before tooth
        th_root0 = right[0][1]
        tooth.append((rf, c + th_root0 - 0.0))
        tooth += [(r, c + th) for r, th in right]
        tooth += [(r, c + th) for r, th in reversed(left)]
        tooth.append((rf, c + left[0][1]))
        outline += tooth
    pts = [(r * math.cos(t), r * math.sin(t)) for r, t in outline]
    # dedupe consecutive duplicates
    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-6:
            clean.append(p)
    return clean


def spur_gear(module: float, teeth: int, thickness: float, bore: float = 0,
              pressure_angle: float = 20, hub_d: float = 0, hub_length: float = 0,
              backlash: float = 0.0, keyway_w: float = 0, keyway_depth: float = 0,
              profile_shift: float = 0.0, addendum: float = 1.0, tip_clearance: float = 0.25) -> Part:
    """True involute spur gear, axis Z, bottom face on z=0. A TOOTH is centred on +X.

    pitch diameter = module * teeth; outside diameter = module * (teeth + 2 * addendum).
    Optional hub (cylinder on top), bore and keyway.
    backlash: each gear's teeth are thinned by backlash/2, so give BOTH gears of a
    mesh the same value b to get circular backlash b (e.g. 0.1 for printed gears).
    Printed gears: tip_clearance 0.35 (in modules; root depth = 1 + tip_clearance) and/or addendum 0.9 leave room
    for FDM tolerance and elephant's foot at the root (standard: 1.0 / 0.25).
    """
    pts = _involute_tooth_profile(module, teeth, pressure_angle, tip_clearance, backlash,
                                  profile_shift=profile_shift, addendum=addendum)
    g = profile_extrude(pts, thickness)
    if hub_d > 0 and hub_length > 0:
        g = g + Pos(0, 0, thickness) * Cylinder(hub_d / 2, hub_length, align=C_MIN)
    total = thickness + (hub_length if hub_d > 0 else 0)
    if bore > 0:
        g = g - Cylinder(bore / 2, total * 3, align=C_CEN)
        if keyway_w > 0 and keyway_depth > 0:
            g = g - Pos(bore / 2, 0, total / 2) * Box(2 * keyway_depth, keyway_w, total * 3)
    return g


def helical_gear(module: float, teeth: int, thickness: float, helix_angle: float = 20,
                 bore: float = 0, pressure_angle: float = 20) -> Part:
    """Helical gear (normal module), axis Z, bottom on z=0, built by twisted loft."""
    from build123d import loft
    mt = module / math.cos(math.radians(helix_angle))
    pts = _involute_tooth_profile(mt, teeth, pressure_angle, 0.25, 0.0)
    rp = mt * teeth / 2
    twist = math.degrees(thickness * math.tan(math.radians(helix_angle)) / rp)
    n = max(6, int(abs(twist) / 4) + 1)
    faces = []
    for i in range(n + 1):
        z = thickness * i / n
        f = make_face(Polyline(*pts, close=True))
        faces.append(Pos(0, 0, z) * Rot(0, 0, twist * i / n) * f)
    g = loft(faces, ruled=True)
    if bore > 0:
        g = g - Cylinder(bore / 2, thickness * 3, align=C_CEN)
    return g


def ring_gear(module: float, teeth: int, thickness: float, rim_width: float = 0,
              pressure_angle: float = 20, backlash: float = 0.0, tip_clearance: float = 0.25) -> Part:
    """Internal (ring) gear, axis Z, bottom on z=0. A tooth SPACE is centred on +X.

    Standard proportions: tip (inner) radius rp - m, root radius rp + 1.25 m, so a
    mating spur gear's tips clear the root by 0.25 m. ``backlash`` widens the
    spaces by backlash/2, matching spur_gear(): give planet and ring the same b.
    Planetary phasing: for N equally spaced planets need (sun + ring) % N == 0.
    """
    rim_width = rim_width or 3 * module
    outer_r = module * teeth / 2 + (1.0 + tip_clearance) * module + rim_width
    # the cutter is an external gear whose teeth are the ring's spaces
    cutter_pts = _involute_tooth_profile(module, teeth, pressure_angle, 0.0, -backlash, addendum=1.0 + tip_clearance)
    cutter = profile_extrude(cutter_pts, thickness + 2)
    return Cylinder(outer_r, thickness, align=C_MIN) - Pos(0, 0, -1) * cutter


def rack_outline(module: float, length: float, height: float, pressure_angle: float = 20, backlash: float = 0.0):
    """The closed (x, z) outline of ``rack``: bottom at z = 0 from x = 0 to ``length``, teeth on top."""
    p = math.pi * module
    ha, hf = module, 1.25 * module
    t = math.tan(math.radians(pressure_angle))
    pitch_z = height - ha
    root_z = pitch_z - hf
    if root_z <= 0:
        raise ValueError(f"rack height must exceed 2.25*module ({2.25 * module:g})")
    pts = [(0, 0), (0, root_z)]
    n = int(length / p + 1e-6)          # tolerate lengths computed as n * pi * m
    for i in range(n):
        c = i * p + p / 2
        half = p / 4 - backlash / 4
        half_top = half - ha * t
        half_root = half + hf * t
        pts += [(c - half_root, root_z), (c - half_top, height), (c + half_top, height), (c + half_root, root_z)]
    pts += [(length, root_z), (length, 0)]
    clean = [pts[0]]
    for q in pts[1:]:
        if math.hypot(q[0] - clean[-1][0], q[1] - clean[-1][1]) > 1e-6:
            clean.append(q)
    return clean


def rack(module: float, length: float, width: float, height: float,
         pressure_angle: float = 20, backlash: float = 0.0) -> Part:
    """Straight rack along X (teeth on +Z side), bottom on z=0, starts at x=0.
    Tooth tips at z = height, pitch line at height - module, roots at
    height - 2.25*module (standard addendum m, dedendum 1.25 m). Tooth k is centred
    at x = (k + 0.5) * pi * module on the pitch line. ``backlash`` thins each tooth by
    backlash/2 (pair with spur_gear(..., backlash=b)).
    """
    return profile_extrude(rack_outline(module, length, height, pressure_angle, backlash), width / 2,
                           plane=Plane.XZ, both=True)


def cantilever_snap(t: float, w: float, L: float, y: float, E: float = 1800.0, lead_deg: float = 30.0,
                    return_deg: float = 45.0, mu: float = 0.3, allow_strain: float = 0.04) -> Dict[str, float]:
    """Constant-section cantilever snap hook (thickness t along the bend, width w, length L root to lip, lip
    undercut y, mm; E MPa printed, ~1800 PETG / 3000 PLA): strain 1.5 t y / L^2 (keep under allow_strain: PETG ~4 %,
    PLA ~2.5 % for a snap opened again; printed across layers, about half), deflection force P = w t^3 E y / (4 L^3),
    and the push to fit / pull to open one hook over its lead / return faces (snap-fit design guide convention: lead
    ~30 deg, return 45 deg to open again, 90 = permanent): W = P (mu + tan a) / (1 - mu tan a)."""
    eps = 1.5 * t * y / L ** 2
    P = w * t ** 3 * E * y / (4 * L ** 3)

    def push(a_deg):
        a = math.radians(a_deg)
        den = 1 - mu * math.tan(a)
        return float("inf") if den <= 0 else P * (mu + math.tan(a)) / den
    return {"strain": eps, "safety": allow_strain / eps if eps > 0 else float("inf"), "P_N": P,
            "insert_N": push(lead_deg), "remove_N": push(return_deg)}


def planet_angle(sun_teeth: int, planet_teeth: int, psi: float, sun_angle: float = 0.0) -> float:
    """Rotation (deg, about its own axis) for a spur_gear planet at orbit angle ``psi`` (deg) that meshes with a
    spur_gear sun turned ``sun_angle`` (deg) about the centre (both built by spur_gear, a tooth on +X). With
    (sun + ring) % n_planets == 0 the same planets also mesh a ring_gear (a space on +X) when the planet has an ODD
    tooth count; with an even one turn the ring by half a ring tooth, 180 / ring_teeth deg (a 12 / 18 / 48 stage
    jammed 25 mm3 a planet without it). Check with GEAR_PAIRS."""
    sun_phase = (psi - sun_angle) * sun_teeth / 360.0
    return psi + 180.0 - 360.0 / planet_teeth * (0.5 - sun_phase)


def gear_bending_stress(module: float, teeth: int, face_width: float, torque_Nm: float, meshes: int = 1,
                        Kv: float = 1.0, K: float = 1.0) -> float:
    """Lewis tooth-root bending stress (MPa) of a 20 deg full-depth spur gear carrying ``torque_Nm`` shared over
    ``meshes`` meshes (a sun with 3 planets: 3): sigma = Kv * K * Ft / (b * m * Y), Ft = 2 T / (m z) / meshes,
    Y = pi * (0.154 - 0.912 / z). Printed PLA/PETG: allow ~25 MPa static, ~15 MPa for long life.
    A planet: give it its own torque and teeth, T_planet = T_sun / n_planets * z_planet / z_sun, meshes=1 (the same
    tooth force as the sun's, at the planet's radius); the sun's torque with the planet's teeth over-states a planet's
    stress by z_sun / z_planet x n_planets (a gearbox read safety 0.85 where it had 2.5). The ring: its own teeth, the
    same tooth force (its root is the strongest; the planet is usually the weakest)."""
    Y = math.pi * (0.154 - 0.912 / teeth)
    ft = 2.0 * torque_Nm * 1000.0 / (module * teeth) / max(1, meshes)
    return Kv * K * ft / (face_width * module * Y)


def gear_center_distance(module: float, teeth_a: int, teeth_b: int) -> float:
    return module * (teeth_a + teeth_b) / 2


def worm(module: float, pitch_d: float, length: float, starts: int = 1, bore: float = 0.0,
         pressure_angle: float = 20.0, d_flat: bool = True) -> Part:
    """Worm (a screw thread of axial pitch pi * module * starts), axis Z, bottom on z=0. Its thread is a stack of
    trapezoid rings (the axial section of the tooth, the helix lead left out): exact in envelope and in the mesh
    check against a worm_wheel, which is all a fit check needs; a printed worm takes the real helix from the slicer's
    STL of a thread generator. ``bore`` with ``d_flat`` (a D-shaft: an N20's 3 mm shaft, flat 0.5 deep).
    Mates a spur_gear / worm_wheel of the same module at centre distance (pitch_d + module * teeth) / 2.
    A single-start worm with a lead angle under ~5 deg (atan(module * starts / pitch_d)) is self-locking: the load
    cannot drive it back, so a faceplate stays where it was put with the motor off."""
    p = math.pi * module                                # axial pitch between neighbouring threads (lead = starts p)
    r = pitch_d / 2
    ha, hf = module, 1.25 * module
    t = math.tan(math.radians(pressure_angle))
    part = Cylinder(r - hf, length, align=C_MIN)
    half_root, half_tip = p / 4 + hf * t, p / 4 - ha * t        # a thread's half width at the root / tip
    n = int((length - p / 2) / p)
    for k in range(n):
        z0 = p / 2 + (length - n * p) / 2 + k * p - half_root
        part += Pos(0, 0, z0) * revolve_profile([(r - hf - 0.2, 0.0), (r - hf, 0.0), (r + ha, half_root - half_tip),
                                                 (r + ha, half_root + half_tip), (r - hf, 2 * half_root),
                                                 (r - hf - 0.2, 2 * half_root)])
    if bore > 0:
        hole = Cylinder(bore / 2, length * 3, align=C_CEN)
        if d_flat:
            hole -= Pos(bore / 2 - 0.25 + bore, 0, 0) * Box(2 * bore, 2 * bore, length * 4)
        part -= hole
    return part


def worm_lead_angle(module: float, pitch_d: float, starts: int = 1) -> float:
    """deg: under ~5 a worm drive is self-locking (steel on PETG / brass, mu ~0.1-0.2: tan(lead) < mu)"""
    return math.degrees(math.atan(module * starts / pitch_d))


def worm_efficiency(module: float, pitch_d: float, starts: int = 1, mu: float = 0.15, pressure_angle: float = 20.0) -> float:
    """forward efficiency of a worm driving its wheel: (cos pn - mu tan l) / (cos pn + mu / tan l)"""
    lam = math.atan(module * starts / pitch_d)
    pn = math.radians(pressure_angle)
    return (math.cos(pn) - mu * math.tan(lam)) / (math.cos(pn) + mu / math.tan(lam))


N20 = {
    # N20 / "GA12-N20" micro metal gearmotor (Pololu micro metal gearmotor HP 6V, catalogue dims, mm): in its own
    # frame the output shaft along +Z from the gearbox's face at z = 0, the motor can toward -Z. ASSUMED: dims and
    # performance from the Pololu catalogue page as remembered (HP 6 V, 100:1); measure the part before printing.
    "w": 12.0, "h": 10.0,          # gearbox / can cross-section (y 12 wide with the flats, x 10 between them)
    "gearbox_l": 9.0,              # the gearbox block, z -9..0
    "can_l": 15.0,                 # the motor can, z -24..-9 (round, 12 across, flats 10 apart)
    "endcap_l": 2.0,               # the brush end cap, z -26..-24, with its two solder tabs
    "shaft_d": 3.0, "shaft_l": 10.0, "shaft_flat": 0.5,   # a 3 mm D-shaft, 10 long
    "boss_d": 4.0, "boss_l": 0.8,  # the bushing boss on the gearbox face
    "holes": (-4.5, 4.5), "hole_thread": "M1.6",          # two tapped holes in the gearbox face, 9 apart
    # 100:1 HP 6 V: no-load ~320 rpm, stall ~2.2 kgf cm (0.22 N m), stall current 1.6 A, ~9.5 g
    "stall_Nm": 0.22, "noload_rpm": 320.0, "stall_A": 1.6, "mass_g": 9.5,
}


def _n20_pieces(shaft: bool):
    """[(shape, colour)] of an N20: the gearbox's two steel plates with the brass gear train between them on four
    posts, the steel can with its flats, the black brush end cap, the brass solder tabs, the brass bushing, the shaft"""
    d = N20
    w, h, gl = d["w"], d["h"], d["gearbox_l"]
    cz = (Align.CENTER, Align.CENTER, Align.MIN)
    plates = Pos(0, 0, -1.0) * Box(h, w, 1.0, align=cz) + Pos(0, 0, -gl) * Box(h, w, 1.0, align=cz)
    plates += [Pos(sx * (h / 2 - 0.7), sy * (w / 2 - 0.7), -gl + 1.0) * Cylinder(0.55, gl - 2.0, align=C_MIN)
               for sx in (-1, 1) for sy in (-1, 1)]
    gears = Pos(0, 0, -gl + 1.0) * Box(h - 1.4, w - 3.2, gl - 2.0, align=cz)
    gears -= [Pos(0, 0, -gl + 1.0 + (gl - 2.0) * f) * Box(h + 1, w + 1, 0.35) - Box(h - 2.2, w - 4.0, 9.0)
              for f in (0.33, 0.66)]                                       # the gear layers' gaps
    can = Pos(0, 0, -gl - d["can_l"]) * Cylinder(w / 2, d["can_l"] + 0.01, align=C_MIN) & \
        Pos(0, 0, -gl - d["can_l"] / 2) * Box(h, w + 1, d["can_l"] + 1)
    z0 = -gl - d["can_l"] - d["endcap_l"]
    cap = Pos(0, 0, z0) * Box(h - 1.0, w - 1.0, d["endcap_l"] + 0.01, align=cz)
    cap = safe_fillet(cap, cap.edges().filter_by(Axis.Z), 0.8)
    tabs = [Pos(0, sy, z0 - 1.5) * Box(0.4, 2.0, 3.0) - Pos(0, sy, z0 - 2.0) * Rot(0, 90, 0) * Cylinder(0.4, 1.0)
            for sy in (-3.0, 3.0)]
    boss = Cylinder(d["boss_d"] / 2, d["boss_l"], align=C_MIN) - Cylinder(d["shaft_d"] / 2, 3.0, align=C_CEN)
    out = [(plates, C_STEEL), (gears, C_BRASS), (can, C_STEEL), (cap, "#1c1d1f"), (Compound(children=tabs), C_BRASS),
           (boss, C_BRASS)]
    if shaft:
        s_ = Cylinder(d["shaft_d"] / 2, d["shaft_l"], align=C_MIN)
        s_ -= Pos(d["shaft_d"] - d["shaft_flat"], 0, d["shaft_l"] / 2) * Box(d["shaft_d"], d["shaft_d"] * 2, d["shaft_l"] * 2)
        out.append((s_, C_STEEL))
    return out


def n20_gearmotor(clearance: float = 0.0, shaft: bool = True):
    """N20 micro metal gearmotor in its frame (see N20): gearbox (steel plates, the brass gear train between them),
    can with its two flats, black end cap with brass solder tabs, the bushing boss and a D-shaft along +Z; a Compound
    of coloured solids. ``clearance`` > 0 grows the body for cutting a clamp's pocket (one plain solid, the shaft
    left off)."""
    d, c = N20, clearance
    if c > 0:
        w, h = d["w"] + 2 * c, d["h"] + 2 * c
        body = Pos(0, 0, -d["gearbox_l"] / 2) * Box(h, w, d["gearbox_l"] + 2 * c)
        can = Pos(0, 0, -d["gearbox_l"] - d["can_l"]) * Cylinder(w / 2, d["can_l"] + 0.01, align=C_MIN) & \
            Pos(0, 0, -d["gearbox_l"] - d["can_l"] / 2) * Box(h, w + 1, d["can_l"] + 1)
        cap = Pos(0, 0, -d["gearbox_l"] - d["can_l"] - d["endcap_l"]) * Box(
            h - 1.0, w - 1.0, d["endcap_l"] + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN))
        return body + can + cap
    return _assembled(_bought_pieces(("n20", bool(shaft), repr(N20)), lambda: _n20_pieces(shaft)))


def pulley(pitch_d: float, width: float, bore: float = 0, groove_angle: float = 38,
           groove_depth: float = 0, flange: float = 0, flange_t: Optional[float] = None) -> Part:
    """V-belt pulley (single groove) or flat pulley (groove_depth=0), axis Z, bottom z=0.

    Flat pulley flanges stick out ``flange`` radially and are ``flange_t`` thick
    (default 10% of width), inside the overall ``width``. Timing belts: timing_pulley().
    """
    r = pitch_d / 2
    if groove_depth > 0:
        half = math.radians(groove_angle / 2)
        top_half_w = min(width * 0.4, groove_depth * math.tan(half) + width * 0.15)
        bot_half_w = max(top_half_w - groove_depth * math.tan(half), 0.3)
        prof = [(0.0 if bore <= 0 else bore / 2, 0), (r + flange, 0),
                (r + flange, width / 2 - top_half_w), (r - groove_depth, width / 2 - bot_half_w),
                (r - groove_depth, width / 2 + bot_half_w), (r + flange, width / 2 + top_half_w),
                (r + flange, width), (0.0 if bore <= 0 else bore / 2, width)]
        return revolve_profile(prof)
    body = Cylinder(r, width, align=C_MIN)
    if flange > 0:
        ft = width * 0.1 if flange_t is None else flange_t
        body = body + Cylinder(r + flange, ft, align=C_MIN) + \
            Pos(0, 0, width - ft) * Cylinder(r + flange, ft, align=C_MIN)
    if bore > 0:
        body = body - Cylinder(bore / 2, width * 3, align=C_CEN)
    return body


def sprocket(teeth: int, pitch: float = 12.7, roller_d: float = 7.95, thickness: float = 7,
             bore: float = 0) -> Part:
    """Roller-chain sprocket (ANSI-ish tooth form), axis Z, bottom z=0."""
    pd = pitch / math.sin(math.pi / teeth)
    od = pitch * (0.6 + 1 / math.tan(math.pi / teeth))
    body = Cylinder(od / 2, thickness, align=C_MIN)
    seat = roller_d * 1.005 / 2
    for loc in PolarLocations(pd / 2, teeth):
        body = body - loc * Cylinder(seat, thickness * 3, align=C_CEN)
    # widen the gaps between seats so teeth are pointed
    for loc in PolarLocations(pd / 2 + seat, teeth):
        body = body - loc * Cylinder(seat * 1.2, thickness * 3, align=C_CEN)
    if bore > 0:
        body = body - Cylinder(bore / 2, thickness * 3, align=C_CEN)
    return body


# ---------------------------------------------------------------------------
# Fasteners & standard parts (ISO metric)
# ---------------------------------------------------------------------------

# size: (pitch, clearance_normal, tap_drill, nut_af, nut_h, shcs_head_d, shcs_head_h, hex_head_h, washer_od, washer_t, cbore_d, cbore_depth, csk_d)
METRIC: Dict[str, Tuple[float, ...]] = {
    "M1.6": (0.35, 1.8, 1.25, 3.2, 1.3, 3.0, 1.6, 1.1, 4.0, 0.3, 3.5, 1.8, 3.4),   # (an Arduino Nano's holes)
    "M2":  (0.4, 2.4, 1.6, 4.0, 1.6, 3.8, 2.0, 1.4, 5.0, 0.3, 4.4, 2.2, 4.4),
    "M2.5": (0.45, 2.9, 2.05, 5.0, 2.0, 4.5, 2.5, 1.7, 6.0, 0.5, 5.4, 2.7, 5.5),
    "M3":  (0.5, 3.4, 2.5, 5.5, 2.4, 5.5, 3.0, 2.0, 7.0, 0.5, 6.5, 3.3, 6.3),
    "M4":  (0.7, 4.5, 3.3, 7.0, 3.2, 7.0, 4.0, 2.8, 9.0, 0.8, 8.0, 4.4, 8.4),
    "M5":  (0.8, 5.5, 4.2, 8.0, 4.7, 8.5, 5.0, 3.5, 10.0, 1.0, 10.0, 5.4, 10.4),
    "M6":  (1.0, 6.6, 5.0, 10.0, 5.2, 10.0, 6.0, 4.0, 12.0, 1.6, 11.0, 6.5, 12.6),
    "M8":  (1.25, 9.0, 6.8, 13.0, 6.8, 13.0, 8.0, 5.3, 16.0, 1.6, 15.0, 8.6, 16.6),
    "M10": (1.5, 11.0, 8.5, 16.0, 8.4, 16.0, 10.0, 6.4, 20.0, 2.0, 18.0, 10.8, 20.0),
    "M12": (1.75, 13.5, 10.2, 18.0, 10.8, 18.0, 12.0, 7.5, 24.0, 2.5, 20.0, 13.0, 24.0),
    "M16": (2.0, 17.5, 14.0, 24.0, 14.8, 24.0, 16.0, 10.0, 30.0, 3.0, 26.0, 17.5, 32.0),
    "M20": (2.5, 22.0, 17.5, 30.0, 18.0, 30.0, 20.0, 12.5, 37.0, 3.0, 33.0, 21.5, 40.0),
    # the camera / tripod thread (UNC, in mm): every camera plate and slider needs it
    "1/4-20": (1.27, 6.6, 5.1, 11.1, 5.6, 9.5, 6.35, 4.0, 15.9, 1.6, 10.5, 6.8, 12.7),
}
IMPERIAL_D = {"1/4-20": 6.35}


def _m(size: str) -> Tuple[float, ...]:
    key = size.upper().replace(" ", "")
    if key not in METRIC:
        raise ValueError(f"unknown metric size {size}; known: {', '.join(METRIC)}")
    return METRIC[key]


def _nominal(size: str) -> float:
    key = size.upper().replace(" ", "")
    return IMPERIAL_D[key] if key in IMPERIAL_D else float(key.lstrip("M"))


def clearance_hole_d(size: str) -> float:
    return _m(size)[1]


def tap_drill_d(size: str) -> float:
    return _m(size)[2]


def hex_nut(size: str = "M6") -> Part:
    """ISO 4032 hex nut, axis Z, bottom on z=0, with chamfered corners."""
    d = _nominal(size)
    p = _m(size)
    af, h = p[3], p[4]
    body = extrude(RegularPolygon(af / 2, 6, major_radius=False), h)
    # 30° corner chamfer via intersection with a double cone
    across_corners = af / math.cos(math.radians(30))
    cone_h = (across_corners - af * 0.95) / 2 * math.tan(math.radians(30))
    prof = [(0, 0), (af * 0.95 / 2, 0), (across_corners / 2 + 0.01, cone_h + 0.01),
            (across_corners / 2 + 0.01, h - cone_h - 0.01), (af * 0.95 / 2, h), (0, h)]
    body = body & revolve_profile(prof)
    return body - Cylinder(d / 2, h * 3, align=C_CEN)


def washer(size: str = "M6") -> Part:
    p = _m(size)
    return tube(p[8], p[1], p[9])


def hex_bolt(size: str = "M6", length: float = 20, thread: str = "cosmetic") -> Part:
    """ISO 4017 hex bolt. Head bottom (bearing face) at z=0, head above, shank down to z=-length.

    thread: "cosmetic" (plain shank at nominal d), "modeled" (real helical thread), or
    "pilot" (shank at the tap-drill diameter, so in an assembly it sits line-to-line in a
    tapped/pilot hole instead of overlapping the boss).
    """
    d = _nominal(size)
    p = _m(size)
    af, hh = p[3], p[7]
    head = extrude(RegularPolygon(af / 2, 6, major_radius=False), hh)
    across = af / math.cos(math.radians(30))
    cone_h = (across - af * 0.95) / 2 * math.tan(math.radians(30))
    head = head & revolve_profile([(0, 0), (across / 2 + .01, 0), (across / 2 + .01, hh - cone_h),
                                   (af * 0.95 / 2, hh), (0, hh)])
    shank = _shank(d, p[0], length, thread)
    return head + shank


def socket_head_screw(size: str = "M5", length: float = 16, thread: str = "cosmetic") -> Part:
    """ISO 4762 socket head cap screw. Head bearing face at z=0, head up, shank down.

    thread="pilot" models the shank at the tap-drill diameter: use it for screws
    driven into tapped holes / printed pilot holes in assemblies (no false interference).
    """
    d = _nominal(size)
    p = _m(size)
    hd, hh = p[5], p[6]
    head = revolve_profile([(0, 0), (hd / 2, 0), (hd / 2, hh - 0.1 * d), (hd / 2 - 0.1 * d, hh), (0, hh)])
    socket_af = {2: 1.5, 2.5: 2, 3: 2.5, 4: 3, 5: 4, 6: 5, 8: 6, 10: 8, 12: 10, 16: 14, 20: 17}.get(d, d * 0.8)
    head = head - Pos(0, 0, hh) * extrude(RegularPolygon(socket_af / 2, 6, major_radius=False), -0.6 * hh)
    return head + _shank(d, p[0], length, thread)


# ISO 7380 button head (dk, k): low heads for outside faces and anything a part rests on
BUTTON_HEAD = {"M2": (3.5, 1.3), "M2.5": (4.7, 1.5), "M3": (5.7, 1.65), "M4": (7.6, 2.2), "M5": (9.5, 2.75),
               "M6": (10.5, 3.3)}


def button_head_screw(size: str = "M3", length: float = 8, thread: str = "pilot") -> Part:
    """ISO 7380 button head hex socket screw. Head bearing face at z=0, dome up, shank down (as socket_head_screw).
    thread="pilot" (the default here): the shank at the tap drill, for screws into tapped holes or heat-set inserts."""
    d = _nominal(size)
    p = _m(size)
    dk, k = BUTTON_HEAD[size.upper()]
    head = revolve_profile([(0, 0), (dk / 2, 0), (dk / 2, 0.25 * k), (0.62 * dk / 2, k), (0, k)])
    socket_af = {2: 1.3, 2.5: 1.5, 3: 2.0, 4: 2.5, 5: 3.0, 6: 4.0}.get(d, d * 0.6)
    head = head - Pos(0, 0, k) * extrude(RegularPolygon(socket_af / 2, 6, major_radius=False), -0.55 * k)
    return head + _shank(d, p[0], length, thread)


def heat_set_insert(size: str = "M3", length: Optional[float] = None) -> Part:
    """A brass heat-set insert as a part, axis Z, top (the screw's entry) at z=0, body going down: OD = the INSERTS
    hole (as melted in: no false overlap with its hole), bore = the tap drill (a pilot-threaded screw fits it).
    ``length`` defaults to the INSERTS length (short M3 x 4 inserts exist: pass 4.0)."""
    hole_d, depth, _ = INSERTS[size.upper()]
    L = depth if length is None else length
    return Pos(0, 0, -L) * tube(hole_d, tap_drill_d(size), L)


def _shank(d, pitch, length, thread):
    if thread == "pilot":
        d = round(d - pitch, 2)       # = tap_drill_d for coarse metric threads
    if thread == "modeled":
        rod = threaded_rod(d, length, pitch)
        return Pos(0, 0, -length) * rod
    shank = Pos(0, 0, -length) * Cylinder(d / 2, length, align=C_MIN)
    return safe_chamfer(shank, shank.edges().sort_by(Axis.Z)[:1], pitch * 0.6)


def threaded_rod(d: float, length: float, pitch: float) -> Part:
    """Rod with a real 60° helical V thread, axis Z from z=0 to z=length.

    Built by sweeping a triangular thread profile along a helix and fusing it
    to the minor-diameter core. Slow-ish (~1 s); use cosmetic threads for
    big assemblies.
    """
    h = 0.866 * pitch
    r_minor = d / 2 - 0.625 * h
    core = Cylinder(r_minor + 0.01, length, align=C_MIN)
    turns_len = length - pitch
    if turns_len <= pitch:
        return Cylinder(d / 2, length, align=C_MIN)
    helix = Helix(pitch, turns_len, r_minor, center=(0, 0, pitch / 2))
    # thread tooth profile in the XZ plane at the helix start
    half = pitch * 0.42
    prof_pts = [(r_minor - 0.01, -half), (d / 2 - 0.02, -pitch * 0.06),
                (d / 2 - 0.02, pitch * 0.06), (r_minor - 0.01, half)]
    with BuildSketch(Plane.XZ.offset(0)) as sk:
        with BuildLine():
            Polyline(*[(x, z + pitch / 2) for x, z in prof_pts], close=True)
        make_face()
    try:
        thread_solid = sweep(sk.sketch.faces()[0], path=helix, is_frenet=True)
        rod = core + thread_solid
        rod = rod & Cylinder(d / 2, length, align=C_MIN)
        if rod.is_valid:
            return rod
    except Exception:
        pass
    return Cylinder(d / 2, length, align=C_MIN)


def hole_cut(d: float, depth: float) -> Part:
    """Cylinder tool for a hole going DOWN from z=0 by depth (place at a top face, then subtract)."""
    return Cylinder(d / 2, depth, align=(Align.CENTER, Align.CENTER, Align.MAX))


def counterbore_cut(size: str, depth: float, cbore_d: float = 0, cbore_depth: float = 0) -> Part:
    """Counterbored clearance hole tool for an ISO socket head screw, going DOWN from z=0."""
    p = _m(size)
    cd = cbore_d or p[10]
    cdep = cbore_depth or p[11]
    return hole_cut(p[1], depth) + hole_cut(cd, cdep)


def countersink_cut(size: str, depth: float, angle: float = 90) -> Part:
    """Countersunk clearance hole tool (flat head screw), going DOWN from z=0."""
    p = _m(size)
    csk_r = p[12] / 2
    hole_r = p[1] / 2
    cone_h = (csk_r - hole_r) / math.tan(math.radians(angle / 2))
    cone = revolve_profile([(0, 0), (csk_r, 0), (hole_r, -cone_h), (0, -cone_h)])
    return hole_cut(p[1], depth) + cone


# 6xx/60xx deep-groove ball bearings: name -> (bore, OD, width)
BEARINGS: Dict[str, Tuple[float, float, float]] = {
    "623": (3, 10, 4), "624": (4, 13, 5), "625": (5, 16, 5), "626": (6, 19, 6),
    "608": (8, 22, 7), "609": (9, 24, 7), "6000": (10, 26, 8), "6001": (12, 28, 8),
    "6002": (15, 32, 9), "6003": (17, 35, 10), "6004": (20, 42, 12), "6005": (25, 47, 12),
    "6200": (10, 30, 9), "6201": (12, 32, 10), "6202": (15, 35, 11), "6203": (17, 40, 12),
    "6204": (20, 47, 14), "6205": (25, 52, 15), "6206": (30, 62, 16), "6305": (25, 62, 17),
    "688": (8, 16, 5), "6800": (10, 19, 5), "6900": (10, 22, 6),
    # miniature / flanged-size deep groove
    "683": (3, 7, 3), "684": (4, 9, 4), "685": (5, 11, 5), "686": (6, 13, 5), "687": (7, 14, 5),
    "695": (5, 13, 4), "696": (6, 15, 5), "605": (5, 14, 5), "606": (6, 17, 6), "607": (7, 19, 6),
    "627": (7, 22, 7), "629": (9, 26, 8),
    # thin-section 68xx / 69xx (robot joints, cycloidal and harmonic drives)
    "6801": (12, 21, 5), "6802": (15, 24, 5), "6803": (17, 26, 5), "6804": (20, 32, 7), "6805": (25, 37, 7),
    "6806": (30, 42, 7), "6807": (35, 47, 7), "6808": (40, 52, 7), "6809": (45, 58, 7), "6810": (50, 65, 7),
    "6901": (12, 24, 6), "6902": (15, 28, 7), "6903": (17, 30, 7), "6904": (20, 37, 9), "6905": (25, 42, 9),
}


def ball_bearing(name: str = "608", detailed: bool = True) -> Part:
    """Deep groove ball bearing, axis Z, bottom on z=0. Rings + visible balls."""
    bore, od, w = BEARINGS[name]
    ring_t = (od - bore) / 2
    ball_d = ring_t * 0.55
    pitch_r = (od + bore) / 4
    inner = tube(bore + ring_t * 0.5, bore, w)
    outer = tube(od, od - ring_t * 0.5, w)
    if not detailed:
        return tube(od, bore, w)
    from build123d import Sphere
    part = inner + outer
    n = max(6, int(2 * math.pi * pitch_r / (ball_d * 1.35)))
    for loc in PolarLocations(pitch_r, n):
        part = part + Pos(0, 0, w / 2) * loc * Sphere(ball_d / 2)
    return part


# ---------------------------------------------------------------------------
# Springs
# ---------------------------------------------------------------------------

def extension_spring(wire_d: float, od: float, length: float, hooks: bool = True, free_length: float = 0.0) -> Part:
    """An extension spring (a bought part: give its rate, initial tension and free length in DRAWING_NOTES) drawn at
    ``length`` hook-tip to hook-tip along +Z from z = 0: a close-wound coil whose turns open out as it stretches, a
    full hook loop at each end. Each turn is a torus (one revolve surface), not a swept helix: the same silhouette
    and the same fit in a bore, meshed at ~4 % of a helical sweep's triangles and exact to OCCT's booleans and
    distances; a 40-turn helical sweep meshed to 1.3 million triangles and ran the motion check out of time.
    ``free_length``: the spring's free length hook to hook (its catalogue value), which fixes the number of turns."""
    mean_d = od - wire_d
    hook_r = mean_d / 2
    hook_len = (2 * hook_r + wire_d) if hooks else 0.0          # a loop standing on the coil's end, in the XZ plane
    coil_len = max(length - 2 * hook_len, 2 * wire_d)
    rest = max((free_length or length) - 2 * hook_len, 2 * wire_d)   # the coil at rest, close-wound: its turns touch.
    turns = max(2, int(round(rest / (wire_d * 1.02))))            # Stretched, the same turns open out (free_length:
    #                                                                the spring's own; without it, drawn at rest)
    pitch = coil_len / turns
    turn = Torus(mean_d / 2, wire_d / 2)
    coil = Compound(children=[turn.moved(Location((0, 0, hook_len + wire_d / 2 + pitch * k))) for k in range(turns)])
    coil = Part(coil.wrapped) if not isinstance(coil, Part) else coil
    pieces = [coil]
    if hooks:
        loop = Rot(90, 0, 0) * Torus(hook_r, wire_d / 2)          # a loop in the XZ plane
        pieces.append(Pos(0, 0, hook_len - hook_r - wire_d / 2 + 0.2) * loop)
        pieces.append(Pos(0, 0, length - hook_len + hook_r + wire_d / 2 - 0.2) * loop)
    out = Compound(children=[s for pc in pieces for s in pc.solids()])
    return Part(out.wrapped)


def compression_spring(wire_d: float, mean_d: float, free_length: float, turns: float = 0) -> Part:
    """Helical compression spring, axis Z from z=0 to free_length."""
    turns = turns or max(free_length / (wire_d * 2.5), 2)
    pitch = free_length / turns
    path = Helix(pitch, free_length - wire_d, mean_d / 2, center=(0, 0, wire_d / 2))
    start = path @ 0
    tangent = path % 0
    prof = Plane(origin=start, z_dir=tangent) * Circle(wire_d / 2)
    return sweep(prof, path=path, is_frenet=True)


# ---------------------------------------------------------------------------
# Point patterns
# ---------------------------------------------------------------------------

def polar_points(radius: float, count: int, start_angle: float = 0) -> List[Tuple[float, float]]:
    return [(radius * math.cos(math.radians(start_angle + 360 * i / count)),
             radius * math.sin(math.radians(start_angle + 360 * i / count))) for i in range(count)]


def grid_points(x_spacing: float, y_spacing: float, nx: int, ny: int) -> List[Tuple[float, float]]:
    return [((i - (nx - 1) / 2) * x_spacing, (j - (ny - 1) / 2) * y_spacing)
            for i in range(nx) for j in range(ny)]


# ---------------------------------------------------------------------------
# Self-verification
# ---------------------------------------------------------------------------

def _sig(x: float, digits: int = 6) -> float:
    """Round to significant digits (fixed decimals erase tiny unit-scale parts)."""
    return float(f"{x:.{digits}g}")


def measure(shape) -> dict:
    """Facts about a shape for self-checking: size, bbox, volume, solids, holes."""
    bb = shape.bounding_box()
    out = {
        "size": [_sig(bb.size.X), _sig(bb.size.Y), _sig(bb.size.Z)],
        "min": [_sig(bb.min.X), _sig(bb.min.Y), _sig(bb.min.Z)],
        "max": [_sig(bb.max.X), _sig(bb.max.Y), _sig(bb.max.Z)],
    }
    try:
        sol = shape.solids()
        out["solids"] = len(sol)
        out["volume"] = _sig(sum(s.volume for s in sol))
    except Exception:
        pass
    try:
        from build123d import GeomType
        cyl = [f for f in shape.faces() if f.geom_type == GeomType.CYLINDER]
        radii = {}
        for f in cyl:
            try:
                r = round(f.radius, 3)
            except Exception:
                continue
            radii[r] = radii.get(r, 0) + 1
        out["cylindrical_face_radii"] = {str(k): v for k, v in sorted(radii.items())}
    except Exception:
        pass
    try:
        out["genus_estimate"] = _genus(shape)
    except Exception:
        pass
    return out


def _genus(shape) -> int:
    """Euler characteristic based hole (handle) count for a single closed shell."""
    v = len(shape.vertices())
    e = len(shape.edges())
    f = len(shape.faces())
    chi = v - e + f
    # chi = 2 - 2g for one closed orientable surface (B-rep seams make this approximate)
    return max(0, round((2 - chi) / 2))


def check_spec(shape, spec: dict) -> dict:
    """Compare a built shape to the SPEC dict the generated code declares.

    Supported keys (all optional):
      size: [x, y, z] expected overall bounding-box size (any order if
            ``size_any_order`` is true); None for an axis that is free
      tol: relative tolerance for size/volume (default 0.02)
      volume: expected volume
      solids: expected number of separate solids
      min_z: expected minimum z (e.g. 0 when the part sits on the ground)
    Returns {"passed": bool, "failures": [...], "measured": {...}}.
    """
    m = measure(shape)
    tol = float(spec.get("tol", 0.02))
    failures = []
    if "size" in spec:
        # None = that axis is free (a stand whose height follows its notch): not checked. Until Nov 11 a None made
        # the whole check crash, and the crash was swallowed: the phone stand's 140 x 96 footprint was never checked
        exp = [None if x is None else float(x) for x in spec["size"]]
        got = m["size"]
        if spec.get("size_any_order"):
            if None in exp:
                raise ValueError("SPEC size_any_order needs all three sizes")
            exp_s, got_s = sorted(exp), sorted(got)
        else:
            exp_s, got_s = exp, got
        floor = 1e-4 * max([abs(x) for x in exp if x is not None] + [1e-9])   # scale-relative: 0.0024 mm plates too
        for i, (e, g) in enumerate(zip(exp_s, got_s)):
            if e is not None and abs(g - e) > max(tol * abs(e), floor):
                axis = "XYZ"[i] if not spec.get("size_any_order") else f"#{i}"
                failures.append(f"bbox size {axis}: expected {e:g}, got {g:g}")
    if "volume" in spec and "volume" in m:
        e = float(spec["volume"])
        if abs(m["volume"] - e) > tol * 2.5 * abs(e):
            failures.append(f"volume: expected ~{e:g}, got {m['volume']:g}")
    if "solids" in spec and "solids" in m and int(spec["solids"]) != m["solids"]:
        failures.append(f"solid count: expected {spec['solids']}, got {m['solids']} (disconnected pieces?)")
    if "min_z" in spec:
        if abs(m["min"][2] - float(spec["min_z"])) > 1e-3 + tol * max(m["size"]):
            failures.append(f"min z: expected {spec['min_z']}, got {m['min'][2]}")
    return {"passed": not failures, "failures": failures, "measured": m}


# ---------------------------------------------------------------------------
# Prototyping / 3D printing
# ---------------------------------------------------------------------------

# Clearance to add to a printed hole/slot so a part fits (FDM, 0.4 mm nozzle).
PRINT_CLEARANCE = {"press": 0.0, "snug": 0.15, "slip": 0.3, "loose": 0.5}


def print_fit(nominal: float, fit: str = "slip") -> float:
    """Diameter/width to model for a printed hole that must accept `nominal` (e.g. a 608 bearing, a shaft)."""
    return nominal + 2 * PRINT_CLEARANCE[fit] if fit != "press" else nominal - 0.05


# Heat-set threaded inserts (common Ruthex/CNC Kitchen sizes): size -> (hole_d, depth, boss_od)
INSERTS: Dict[str, Tuple[float, float, float]] = {
    "M2": (3.2, 4.0, 6.0), "M2.5": (3.6, 5.0, 7.0), "M3": (4.0, 5.7, 8.0),
    "M4": (5.6, 8.1, 10.0), "M5": (6.4, 9.5, 11.5),
}


def heat_set_insert_hole(size: str = "M3", extra_depth: float = 1.0) -> Part:
    """Tool body for a heat-set insert pocket going DOWN from z=0 (subtract it at a boss top)."""
    hole_d, depth, _ = INSERTS[size.upper()]
    return hole_cut(hole_d, depth + extra_depth)


def screw_boss(height: float, size: str = "M3", insert: bool = True, od: float = 0, fillet_r: float = 1.0) -> Part:
    """Cylindrical screw boss standing on z=0 with an insert pocket (or tap-drill hole) from the top."""
    hole_d, depth, boss_od = INSERTS[size.upper()]
    od = od or boss_od
    boss = Cylinder(od / 2, height, align=C_MIN)
    if fillet_r > 0:
        boss = safe_fillet(boss, boss.edges().group_by(Axis.Z)[-1], fillet_r * 0.5)
    tool = hole_cut(hole_d, min(depth + 1, height)) if insert else hole_cut(tap_drill_d(size), height)
    return boss - Pos(0, 0, height) * tool


def snap_hook(length: float = 12, width: float = 6, thickness: float = 1.6, hook: float = 1.2) -> Part:
    """Cantilever snap-fit hook standing on z=0 (arm along +Z, catch pointing +X)."""
    arm = Box(thickness, width, length, align=(Align.MIN, Align.CENTER, Align.MIN))
    catch = profile_extrude([(thickness, length - 2.5 * hook), (thickness + hook, length - hook),
                             (thickness, length)], width / 2, plane=Plane.XZ, both=True)
    return arm + catch


def enclosure(length: float, width: float, height: float, wall: float = 2.0, corner_r: float = 3.0,
              lid_height: float = 0.0, lip: float = 1.5, boss_size: str = "M3", boss_inset: float = 0.0):
    """Printable two-part box: returns (base, lid) as separate Parts, base on z=0.

    The lid (``lid_height`` tall, default 25% of height) sits on the base via an
    inner lip; four screw bosses with insert pockets are placed in the base
    corners and matching counterbored holes in the lid.
    """
    lid_height = lid_height or round(height * 0.25, 2)
    base_h = height - lid_height
    base = hollow_box(length, width, base_h, wall, open_top=True, corner_radius=corner_r)
    # lid: an open box flipped so its open side faces down, sitting on top of the base
    lid = Pos(0, 0, height) * Rot(180, 0, 0) * hollow_box(length, width, lid_height, wall, open_top=True, corner_radius=corner_r)
    # locating lip on the base (inside the lid wall)
    lip_ring = Pos(0, 0, base_h) * (rounded_box(length - 2 * wall - 0.4, width - 2 * wall - 0.4, lip, max(corner_r - wall, 0))
                                    - rounded_box(length - 4 * wall, width - 4 * wall, lip, max(corner_r - 2 * wall, 0)))
    base = base + lip_ring
    _, _, boss_od = INSERTS[boss_size.upper()]
    inset = boss_inset or (wall + boss_od / 2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (sx * (length / 2 - inset), sy * (width / 2 - inset))
            base += Pos(p[0], p[1], wall) * screw_boss(base_h - wall, boss_size)
            lid -= Pos(p[0], p[1], height) * counterbore_cut(boss_size, lid_height + 1)
    return base, lid


def vent_slots(count: int, slot_len: float, slot_w: float, pitch: float, depth: float) -> Part:
    """Row of obround vent slots (tool), centred on the origin along Y, cutting DOWN from z=0."""
    tool = None
    for i in range(count):
        s_ = Pos(0, (i - (count - 1) / 2) * pitch, 0) * slot_cut(slot_len, slot_w, depth)
        tool = s_ if tool is None else tool + s_
    return tool


def _text(txt: str, size: float, height: float, font: str = "Arial"):
    from build123d import Text
    with BuildPart() as bp:
        with BuildSketch():
            Text(txt, font_size=size, font=font)
        extrude(amount=height)
    return bp.part


def text_emboss(part, txt: str, size: float, height: float, at=(0, 0, 0)) -> Part:
    """Raised text standing on the plane z=at[2] (e.g. a top face), centred at (at[0], at[1])."""
    return part + Pos(*at) * _text(txt, size, height)


def text_engrave(part, txt: str, size: float, depth: float, at=(0, 0, 0)) -> Part:
    """Text cut DOWN into the face at z=at[2]."""
    return part - Pos(at[0], at[1], at[2] - depth) * _text(txt, size, depth + 0.01)


# ---------------------------------------------------------------------------
# Wheels and shaft drives (things that must grip and pass torque)
# ---------------------------------------------------------------------------

def d_shaft(d: float, length: float, flat_depth: float = 0.5, flat_from: float = 0.0, flat_to: float = None) -> Part:
    """round shaft, axis Z from z=0, with a D-flat (on +X) between flat_from and flat_to: a hub with a matching D bore
    or a set screw on the flat passes torque; a round bore on a round shaft slips"""
    sh = Cylinder(d / 2, length, align=C_MIN)
    t = length if flat_to is None else flat_to
    if flat_depth > 0 and t > flat_from:
        sh -= Pos(d / 2 - flat_depth + d / 2, 0, (flat_from + t) / 2) * Box(d, d + 2, t - flat_from)
    return sh


def d_bore_cut(d: float, length: float, flat_depth: float = 0.5) -> Part:
    """the D-shaped hole matching d_shaft (subtract it, axis Z from z=0)"""
    return d_shaft(d, length, flat_depth)


def hex_hub(af: float = 12.0, length: float = 6.0, bore: float = 6.0, pin_d: float = 2.0) -> Part:
    """RC-style wheel hex: a hex prism (across flats af), axis Z from z=0, bore through, a slot across its z=0 face
    (along X, pin_d wide and deep) for the cross pin through the axle: axle -> pin -> hub -> the rim's hex socket"""
    from build123d import RegularPolygon, extrude
    h = extrude(RegularPolygon(af / math.sqrt(3), 6), length)
    h -= Cylinder(bore / 2, length, align=C_MIN)
    h -= Pos(0, 0, pin_d / 2) * Box(af * 1.3, pin_d, pin_d)
    return h


ROD_ENDS = {
    # 1/10 car size: 4.8 mm ball, M3
    "M3": {"ball_d": 4.8, "neck_d": 3.0, "neck_l": 3.0, "flange_af": 5.5, "flange_h": 2.0, "thread": "M3",
           "stud_thread_l": 4.0, "body_d": 8.5, "shank_d": 6.0, "shank_l": 7.0, "engage": 6.0, "cone_deg": 35.0,
           "hex_af": 4.0, "hex_l": 6.0},
    # micro size for 9 g servos (RC helicopter 450 class: 4.75 mm ball, M2 stud and rod; the stud goes through a
    # horn hole drilled to 2 mm with an M2 nut behind, or screws into a printed lever). Outline ASSUMED from that
    # class (Align H45046 / Du-Bro 2-56 swivel links are the same family): no maker publishes a full drawing
    "M2": {"ball_d": 4.75, "neck_d": 2.2, "neck_l": 1.0, "flange_af": 4.0, "flange_h": 1.2, "thread": "M2",
           "stud_thread_l": 5.0, "body_d": 6.8, "shank_d": 4.2, "shank_l": 5.0, "engage": 4.5, "cone_deg": 30.0,
           "hex_af": 3.0, "hex_l": 4.0},
}
ROD_END = ROD_ENDS["M3"]
# RC ball link: ball_stud screws into the horn / arm, rod_end snaps over the ball (its socket cups well past the
# ball's equator), a turnbuckle threads into two rod ends and sets the link length. size "M3" (1/10 car) or "M2"
# (9 g servos)


def ball_stud(ball_d: float = None, size: str = "M3") -> Part:
    """ball stud, axis Z: flange (hex) bottom face at z=0 on the host's top, thread down (pilot diameter, so it
    touches its tapped hole), neck, ball centre at z = ball_stud_height()"""
    from build123d import RegularPolygon, Sphere, extrude
    d = ROD_ENDS[size]
    ball_d = ball_d or d["ball_d"]
    st = extrude(RegularPolygon(d["flange_af"] / math.sqrt(3), 6), d["flange_h"])
    st += Pos(0, 0, d["flange_h"] - 0.1) * Cylinder(d["neck_d"] / 2, d["neck_l"] + 0.2, align=C_MIN)
    st += Pos(0, 0, d["flange_h"] + d["neck_l"] + ball_d / 2) * Sphere(ball_d / 2)
    st += Pos(0, 0, -d["stud_thread_l"]) * Cylinder(tap_drill_d(d["thread"]) / 2, d["stud_thread_l"] + 0.1, align=C_MIN)
    return st


def ball_stud_height(ball_d: float = None, size: str = "M3") -> float:
    d = ROD_ENDS[size]
    return d["flange_h"] + d["neck_l"] + (ball_d or d["ball_d"]) / 2


def rod_end(ball_d: float = None, size: str = "M3") -> Part:
    """plastic rod end, socket centre at the origin, shank along +X, the stud leaves through a cone opening down (-Z,
    half angle cone_deg: the link can swing that far on the stud). The socket wraps the ball past its equator; the
    shank has the tapped hole the turnbuckle threads into."""
    from build123d import Cone, Sphere
    d = ROD_ENDS[size]
    ball_d = ball_d or d["ball_d"]
    r_b = d["body_d"] / 2
    body = Sphere(r_b) + Pos(0, 0, 0) * Rot(0, 90, 0) * Cylinder(d["shank_d"] / 2, r_b + d["shank_l"], align=C_MIN)
    body -= Sphere(ball_d / 2)
    h = r_b + 1.0
    body -= Rot(180, 0, 0) * Cone(d["neck_d"] / 2 + 0.3, d["neck_d"] / 2 + 0.3 + h * math.tan(math.radians(d["cone_deg"])),
                                  h, align=C_MIN)
    body -= Pos(r_b + d["shank_l"] - d["engage"], 0, 0) * Rot(0, 90, 0) * Cylinder(tap_drill_d(d["thread"]) / 2, d["engage"] + 0.1, align=C_MIN)
    return body


def rod_end_reach(size: str = "M3") -> float:
    """from a rod end's socket centre to where the turnbuckle starts (the bottom of its tapped hole)"""
    d = ROD_ENDS[size]
    return d["body_d"] / 2 + d["shank_l"] - d["engage"]


def turnbuckle(length: float, size: str = "M3") -> Part:
    """turnbuckle along +X from x=0 (pilot diameter where it threads into the rod ends), a hex in the middle to turn
    it (left / right hand threads: turning it sets the link length)"""
    from build123d import RegularPolygon, extrude
    d = ROD_ENDS[size]
    t = Rot(0, 90, 0) * Cylinder(tap_drill_d(d["thread"]) / 2, length, align=C_MIN)
    t += Pos(length / 2 - d["hex_l"] / 2, 0, 0) * Rot(0, 90, 0) * extrude(RegularPolygon(d["hex_af"] / math.sqrt(3), 6), d["hex_l"])
    return t


# FPV / multirotor motors (unverified: typical makers' outlines; measure yours): bell OD, overall height above the mount
# face, base flange OD, the mount's square bolt spacing and screw, shaft OD and its length above the bell
FPV_MOTORS = {
    "1103": {"bell_d": 14.0, "h": 12.5, "base_d": 12.0, "mount": 9.0, "screw": "M2", "shaft_d": 1.5, "shaft_l": 4.0},
    "1404": {"bell_d": 18.0, "h": 14.0, "base_d": 16.0, "mount": 9.0, "screw": "M2", "shaft_d": 1.5, "shaft_l": 5.0},
    "2004": {"bell_d": 24.5, "h": 15.0, "base_d": 22.0, "mount": 12.0, "screw": "M2", "shaft_d": 5.0, "shaft_l": 9.0},
    "2207": {"bell_d": 27.9, "h": 19.0, "base_d": 27.0, "mount": 16.0, "screw": "M3", "shaft_d": 5.0, "shaft_l": 12.0},
}


def _fpv_pieces(size: str):
    m = FPV_MOTORS[size]
    h, rb, rf = m["h"], m["bell_d"] / 2, m["base_d"] / 2
    base_t = max(1.5, 0.15 * h)
    e = 0.3
    base = revolve_profile([(0, 0), (rf - e, 0), (rf, e), (rf, base_t - e), (rf - e, base_t), (0, base_t)])
    tap = {"M2": 1.6, "M2.5": 2.05, "M3": 2.5}[m["screw"]]
    a = m["mount"] / 2
    base -= [Pos(x, y, 0) * Cylinder(tap / 2, 2 * base_t, align=C_CEN) for x, y in ((a, a), (a, -a), (-a, a), (-a, -a))]
    zb, wall, top_t = base_t + 0.3, (0.8 if rb < 10 else 1.0), 1.0             # the bell: a can on the stator
    zm = (zb + h) / 2
    bell = revolve_profile([(rb - wall, zb), (rb - 0.3, zb), (rb, zb + 0.3), (rb, zm - 0.3), (rb - 0.25, zm - 0.3),
                            (rb - 0.25, zm + 0.3), (rb, zm + 0.3), (rb, h - 0.7), (rb - 0.7, h), (0, h),
                            (0, h - top_t), (rb - wall, h - top_t)])
    win = Pos(0, 0, h - top_t - 0.1) * (Cylinder(rb * 0.62, top_t + 0.2, align=C_MIN) -
                                        Cylinder(rb * 0.32, top_t + 0.2, align=C_MIN))
    win -= [Pos(0, 0, h) * Rot(0, 0, 120 * k) * Pos(rb * 0.45, 0, 0) * Box(rb * 0.9, 1.6, 3) for k in range(3)]
    bell -= win                                                            # three windows: the windings show
    rs = rb - wall - 0.4
    stator = Pos(0, 0, base_t) * Cylinder(rs, h - top_t - 0.4 - base_t, align=C_MIN)
    zt = h - top_t - 0.4
    stator -= [Rot(0, 0, 360.0 * k / 12) * Pos(rs * 0.62, 0, zt) * Box(rs * 0.8, 0.5, 1.0) for k in range(12)]
    shaft = Pos(0, 0, h) * Cylinder(m["shaft_d"] / 2, m["shaft_l"], align=C_MIN)
    return [(bell, C_BLACK), (base, C_ALU), (stator, C_COPPER), (shaft, C_STEEL)]


def fpv_motor(size: str = "1404") -> Compound:
    """an outrunner brushless motor, axis Z, its mount face on z = 0 (the arm's top): the aluminium base with the square
    bolt pattern tapped from below, the black bell (its top's three windows show the copper windings), the steel
    shaft above it (the prop's hub sits on the bell); a Compound of coloured solids. Sizes in FPV_MOTORS (ASSUMED,
    typical outlines: check the maker's drawing). Pair it with propeller()."""
    return _assembled(_bought_pieces(("fpv", size, repr(FPV_MOTORS[size])), lambda: _fpv_pieces(size)))


def propeller(diameter_in: float = 3.0, pitch_in: float = 3.0, blades: int = 3, spin: int = 1, hub_d: float = 7.0,
              hub_h: float = 5.0, bore: float = 1.6) -> Part:
    """a propeller, axis Z, the hub's underside on z = 0 (it sits on the motor's bell): ``blades`` blades lofted from
    elliptical sections whose angle follows the pitch (atan(pitch / (2 pi r)) at each radius), widest at 40 % of the
    radius, thin at the tip; ``bore`` a slip fit on the motor's shaft; ``spin`` +1 turns counter-clockwise seen from above (props-in / props-out pairs: give each
    motor its own). The real shape, not its swept disc: for clearance take diameter_in * 25.4 / 2 as the tip radius."""
    from build123d import Ellipse, Plane, mirror
    if spin < 0:                                   # a clockwise prop is the counter-clockwise one's mirror image (built
        return mirror(propeller(diameter_in, pitch_in, blades, 1, hub_d, hub_h, bore),   # directly, its mirrored
                      about=Plane.XZ)                                                    # sections came out inside-out)
    R, P = diameter_in * 25.4 / 2, pitch_in * 25.4
    r0, zc = hub_d / 2 - 0.3, hub_h * 0.5
    secs = []
    for f in (0.0, 0.1, 0.22, 0.35, 0.5, 0.65, 0.8, 0.92, 1.0):
        r = r0 + (R - r0) * f
        chord = R * (0.13 + 0.17 * math.sin(math.pi * min(1.0, f / 0.8)) ** 0.8) * (1.0 - 0.3 * max(0.0, f - 0.8) / 0.2)
        thick = max(0.6, 1.6 * (1 - f) + 0.6 * f)
        b = math.atan2(P, 2 * math.pi * max(r, 1.0))
        chord = min(chord, (hub_h - 0.8) / max(math.sin(b), 1e-3))   # a steep root stays within the hub's height (it
                                                                     # dipped below the hub into the motor's bell)
        xd = (0.0, math.cos(b), math.sin(b))                                   # the chord: tangential, turned up by the
        pl = Plane(origin=(r, 0.0, zc), x_dir=xd, z_dir=(1.0, 0.0, 0.0))      # blade angle (leading edge leads the spin)
        secs.append(pl * Ellipse(chord / 2, thick / 2))
    try:                                           # (ruled: a smooth loft fused to the hub would not mesh closed, and nine
        blade = safe_loft(secs, ruled=True)        #  stations leave no facet you can see)
    except Exception:                              # one loft through every station fails on some sizes (a 5 x 3 on a
        pieces = [safe_loft(secs[i:i + 2], ruled=True) for i in range(len(secs) - 1)]   # 13 mm hub) while each pair
        blade = pieces[0]                          # of neighbouring stations lofts: the same ruled surfaces, piecewise
        for piece in pieces[1:]:
            blade = blade + piece
    out = Cylinder(hub_d / 2, hub_h, align=C_MIN)
    for k in range(blades):
        out += Rot(0, 0, 360.0 * k / blades) * blade
    return out - Cylinder(bore / 2, 3 * hub_h, align=C_CEN)


def _rc_wheel_pieces(od, width, rim_d, drive, hex_af, hex_depth, axle_d, bearing, spokes, tread_n, groove_w, groove_d,
                     shoulder_r):
    """[(rim, colour), (tire, colour)] of rc_wheel (its arguments, in order)"""
    from build123d import PolarLocations, RegularPolygon, extrude
    bd_, bod, bw = BEARINGS[bearing]
    r_rim, t_barrel, t_dish = rim_d / 2, 2.5, 3.0
    hub_d = max(hex_af / math.cos(math.radians(30)) + 5.0, bod + 5.0)
    rim = Cylinder(r_rim, width, align=C_MIN) - Cylinder(r_rim - t_barrel, width - t_dish, align=C_MIN)
    rim += Cylinder(hub_d / 2, width, align=C_MIN)
    win_r = (r_rim - t_barrel + hub_d / 2) / 2
    win = min(2 * math.pi * win_r / spokes * 0.55, (r_rim - t_barrel - hub_d / 2) * 0.8)
    rim -= [Pos(0, 0, width - t_dish / 2) * loc * Cylinder(win / 2, t_dish + 1) for loc in PolarLocations(win_r, spokes)]
    if drive == "hex":
        rim -= extrude(RegularPolygon(hex_af / math.sqrt(3), 6), hex_depth)
        rim -= Cylinder(axle_d / 2 + 0.1, width, align=C_MIN)
    else:
        rim -= Cylinder(bod / 2, bw, align=C_MIN)
        rim -= Pos(0, 0, width - bw) * Cylinder(bod / 2, bw, align=C_MIN)
        rim -= Cylinder(bd_ / 2 + 1.0, width, align=C_MIN)
    from build123d import Axis, BuildPart, BuildSketch, GeomType, Locations, Plane, PolarLocations, RegularPolygon, \
        Rectangle, extrude, fillet, revolve
    R = od / 2
    with BuildPart() as tp:
        with BuildSketch(Plane.XZ):
            with Locations(((r_rim + R) / 2, width / 2)):
                Rectangle(R - r_rim, width)
        revolve(axis=Axis.Z)
        outer = tp.edges().filter_by(GeomType.CIRCLE).filter_by(lambda e: e.radius > R - 0.01)
        fillet(outer, shoulder_r)
    tire = tp.part
    if tread_n > 0:                                      # (every groove in one cut)
        tire -= [Rot(0, 0, 360.0 * k / tread_n) * Pos(R - groove_d / 2 + 0.5, 0, width / 2) *
                 Box(groove_d + 1.0, groove_w, width + 2) for k in range(tread_n)]
    if win_r - win / 2 > hub_d / 2 + 2.4:                # a ring line round the hub on the outer face
        rim -= Pos(0, 0, width - 0.5) * (Cylinder(hub_d / 2 + 1.7, 0.6, align=C_MIN) -
                                         Cylinder(hub_d / 2 + 1.0, 0.6, align=C_MIN))
    rim = safe_chamfer(rim, [e for e in rim.edges().filter_by(GeomType.CIRCLE)
                             if abs(e.radius - r_rim) < 1e-6 and abs(e.center().Z - width) < 1e-6], 0.6)
    rm, sw = (r_rim + R - shoulder_r) / 2, 0.8                   # a ring line on each sidewall
    if R - shoulder_r - r_rim > 3.0:
        ring = Cylinder(rm + sw / 2, 0.41, align=C_MIN) - Cylinder(rm - sw / 2, 0.41, align=C_MIN)
        tire -= [Pos(0, 0, -0.01) * ring, Pos(0, 0, width - 0.4) * ring]
    return [(rim, "#d9dadc"), (tire, "#1d1e21")]


def rc_wheel(od: float = 65.0, width: float = 26.0, rim_d: float = 52.0, drive: str = "hex", hex_af: float = 12.0,
             hex_depth: float = 6.0, axle_d: float = 6.0, bearing: str = "686", spokes: int = 6,
             tread_n: int = 24, groove_w: float = 2.5, groove_d: float = 1.5, shoulder_r: float = 3.0) -> Dict:
    """an RC wheel as two parts, axis Z, inner face (the car side) at z=0: {"rim", "tire"}, each in its colour (a light
    grey rim, a black tyre).
    rim: barrel, outer dish with spoke windows, hub boss with a ring line round it, the outer lip chamfered;
    drive="hex": a hex socket (hex_depth) from the inner face for a hex_hub and an axle clearance bore;
    drive="bearing": a bearing pocket at each end (BEARINGS[bearing]) for a free wheel on a stub axle. tire: rubber
    band on the rim, rounded shoulders, tread_n transverse grooves, a ring line on each sidewall. Cached (memory and
    disk)."""
    args = (od, width, rim_d, drive, hex_af, hex_depth, axle_d, bearing, spokes, tread_n, groove_w, groove_d, shoulder_r)
    rim, tire = _bought_pieces(("rc_wheel",) + tuple(args), lambda: _rc_wheel_pieces(*args))
    return {"rim": _fresh(rim), "tire": _fresh(tire)}


def nema17_pattern() -> Tuple[List[Tuple[float, float]], float, float]:
    """NEMA 17 mounting: (4 hole centres on a 31 mm square, M3 clearance 3.4, pilot boss 22 mm -> cut 22.5)."""
    return [(sx * 15.5, sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)], 3.4, 22.5


def fin_ray_finger(length: float = 70.0, base_w: float = 18.0, depth: float = 16.0, wall: float = 1.6,
                   rib: float = 1.2, n_ribs: int = 6, rib_angle: float = 12.0, base_t: float = 7.0,
                   tip_w: float = 3.0, screw_d: float = 3.4, nut_traps: bool = True, side_bolt: bool = False) -> Part:
    """Fin-ray compliant finger (UMI / Festo style, print in TPU 95A): a tapered hollow wedge whose contact
    flank wraps around the object because thin cross ribs couple it to the back flank.
    Frame: contact flank on the plane x = 0 facing -X, finger hangs from its mounting face at z = 0 down to
    z = -length, body at x >= 0 (base_w wide at the top, tip_w at the blunt tip), centred on y (``depth``
    along Y). A solid base block (z -base_t..0) carries 2 screw holes (``screw_d``, along Z) for bolting
    under a jaw. ``side_bolt=True``: the holes run across the base block along Y instead (no nut traps), for a jaw
    that clamps the block between two cheeks with screws and nuts (when the jaw's back is not reachable).
    Mirror it (x -> -x) for the other jaw."""
    L, B, T = float(length), float(base_w), float(tip_w)
    outer = extrude(Plane.XZ * Polygon((0, 0), (B, 0), (T, -L), (0, -L), align=None), depth / 2, both=True)
    k = math.hypot(B - T, L)

    def back_x(z):                       # x of the inner face of the back flank at height z
        return T + (B - T) * (1 + z / L) - wall * k / L

    z_top, z_bot = -base_t, -L + wall * 2.5
    inner = Polygon((wall, z_top), (back_x(z_top), z_top), (back_x(z_bot), z_bot), (wall, z_bot), align=None)
    body = outer - extrude(Plane.XZ * inner, depth / 2 + 1, both=True)
    t = math.tan(math.radians(rib_angle))
    for i in range(n_ribs):              # cross ribs sloping down toward the contact flank
        z = z_top + (z_bot - z_top) * (i + 1) / (n_ribs + 1)
        xb = back_x(z) + 0.5
        pts = [(wall - 0.3, z - t * xb), (xb, z), (xb, z + rib), (wall - 0.3, z - t * xb + rib)]
        body += extrude(Plane.XZ * Polygon(*pts, align=None), depth / 2, both=True) & outer
    for sx in (0.3, 0.7):
        if side_bolt:
            body -= Pos(B * sx, 0, -base_t / 2) * Rot(90, 0, 0) * Cylinder(screw_d / 2, depth + 2)
            continue
        body -= Pos(B * sx, 0, -base_t - 0.1) * Cylinder(screw_d / 2, base_t + 0.2, align=C_MIN)
        if nut_traps:     # M3 hex nut slides in from the +Y face; the screw comes down through the jaw from above
            body -= Pos(B * sx, -2.9, -base_t / 2 - 1.3) * Box(5.7, depth / 2 + 3.9, 2.6, align=(Align.CENTER, Align.MIN, Align.MIN))
    tip = [e for e in body.edges().filter_by(Axis.Y) if abs(e.center().Z + L) < 1e-3]
    return safe_fillet(body, tip, min(1.2, T / 2.5))


def cycloid_outline(n_pins: int, pin_circle_r: float, pin_r: float, ecc: float, clearance: float = 0.1,
                    pts_per_lobe: int = 40) -> List[Tuple[float, float]]:
    """The closed (x, y) outline of ``cycloid_disc`` (its arguments), a dense polyline centred on the origin."""
    N, R, Rr, E = int(n_pins), float(pin_circle_r), float(pin_r) + clearance, float(ecc)
    pts = []
    n = pts_per_lobe * (N - 1)
    for k in range(n):
        t = 2 * math.pi * k / n
        psi = math.atan2(math.sin((1 - N) * t), R / (E * N) - math.cos((1 - N) * t))
        x = R * math.cos(t) - Rr * math.cos(t + psi) - E * math.cos(N * t)
        y = -R * math.sin(t) + Rr * math.sin(t + psi) + E * math.sin(N * t)
        pts.append((x, y))
    return pts


def cycloid_disc(n_pins: int, pin_circle_r: float, pin_r: float, ecc: float, thickness: float,
                 bore: float = 0.0, holes: Optional[Tuple[int, float, float]] = None,
                 clearance: float = 0.1, pts_per_lobe: int = 40) -> Part:
    """Cycloidal reducer disc with n_pins - 1 lobes (ratio n_pins - 1 : 1), centred on the origin, axis Z,
    bottom on z=0. It meshes with n_pins ring pins of radius ``pin_r`` on a circle of radius ``pin_circle_r``
    centred at (-ecc, 0) in the disc frame when the eccentric is at angle 0; i.e. place the disc at (+ecc, 0)
    relative to the ring. ``clearance`` offsets the profile inward (backlash). Built from a dense polyline
    (robust booleans, exact enough for printing). ``bore``: eccentric bearing seat; ``holes`` = (count,
    circle radius, diameter) for the output pins (diameter should be output pin d + 2 * ecc)."""
    pts = cycloid_outline(n_pins, pin_circle_r, pin_r, ecc, clearance, pts_per_lobe)
    disc = extrude(Polygon(*pts, align=None), thickness, dir=(0, 0, 1))
    if bore > 0:
        disc -= Pos(0, 0, -1) * Cylinder(bore / 2, thickness + 2, align=C_MIN)
    if holes:
        cnt, cr, d = holes
        if int(cnt) > 0:                                 # (every hole in one cut)
            disc -= [Pos(cr * math.cos(2 * math.pi * i / cnt), cr * math.sin(2 * math.pi * i / cnt), -1) *
                     Cylinder(d / 2, thickness + 2, align=C_MIN) for i in range(int(cnt))]
    return disc


def nema17_shaft(shaft_len: float = 24.0, shaft_d: float = 5.0) -> Part:
    """The NEMA 17 D-flat shaft alone (z 2 .. shaft_len), steel, its end chamfered: a separate part so it can turn with
    what it drives (nema17(shaft=False) for the body)."""
    from build123d import GeomType
    shaft = Pos(0, 0, 2.0) * Cylinder(shaft_d / 2, shaft_len - 2.0, align=C_MIN)
    shaft = safe_chamfer(shaft, shaft.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1], 0.3)
    shaft -= Pos(shaft_d / 2 - 0.5, 0, 2.0 + (shaft_len - 2.0) - 15.0) * Box(
        2.0, shaft_d + 1, 15.0 + 0.01, align=(Align.MIN, Align.CENTER, Align.MIN))
    shaft.color = _bd_color(C_STEEL)
    return shaft


def _nema17_pieces(length: float, pitch: float):
    """[(shape, colour)] of a NEMA 17 body: the black front cap with its pilot boss and M3 holes, the laminated stack
    (its lamination lines, a little inside the caps) with the maker's label, the black rear cap and its white 6-pin
    JST-PH socket in the side"""
    w, cap = 42.3, min(8.0, length / 4)
    slab = lambda z0, h, ww, c: chamfer((Pos(0, 0, z0) * Box(ww, ww, h, align=C_MIN)).edges().filter_by(Axis.Z), c)
    fc, rc = slab(-cap, cap, w, 4.0), slab(-length, cap, w, 4.0)
    front = safe_fillet(fc, fc.faces().sort_by(Axis.Z)[-1].edges(), 0.6)
    front += revolve_profile([(0, 0), (11.0, 0), (11.0, 1.6), (10.6, 2.0), (0, 2.0)])    # the 22 x 2 pilot boss
    front -= [Pos(sx * pitch / 2, sy * pitch / 2, -4.5) * Cylinder(1.25, 4.51, align=C_MIN)
              for sx in (-1, 1) for sy in (-1, 1)]
    rear = safe_fillet(rc, rc.faces().sort_by(Axis.Z)[0].edges(), 0.6)
    hs = min(6.0, cap - 1.5)                                                   # the socket in the rear cap's -Y side
    rear -= Pos(-8.0, -w / 2 - 0.1, -length + 1.0) * Box(16.0, 5.3, hs + 0.6, align=C_MIN)
    plug = Pos(-7.5, -w / 2 + 0.3, -length + 1.3) * Box(15.0, 4.0, hs, align=C_MIN)
    plug -= [Pos(-5.0 + 2.0 * i, -w / 2 + 0.3, -length + 1.3 + hs / 2) * Box(1.1, 3.0, 1.6) for i in range(6)]
    sz0, sh = -length + cap, length - 2 * cap
    stack = slab(sz0, sh, w - 0.8, 4.3)
    n = max(1, int(sh // 1.6))
    frame = Box(w + 2, w + 2, 0.5) - Box(w - 1.3, w - 1.3, 0.6)
    stack -= [Pos(0, 0, sz0 + (i + 0.5) * sh / n) * frame for i in range(n)]
    out = [(front, C_BLACK), (stack, "#6f7378"), (rear, C_BLACK), (plug, C_JST)]
    if sh > 6.0:                                                               # the label on the +X side
        out.append((Pos((w - 0.8) / 2, 0, sz0 + 1.2) * Box(0.3, 26.0, sh - 2.4, align=(Align.MIN, Align.CENTER, Align.MIN)),
                    C_LABEL))
    return out


def nema17(length: float = 40.0, shaft_len: float = 24.0, shaft_d: float = 5.0, pitch: float = 31.0,
           shaft: bool = True) -> Compound:
    """NEMA 17 stepper (a purchased part): mounting face at z=0, body toward -Z, shaft along +Z on the origin.
    42.3 mm square with chamfered corners, 22 mm x 2 mm pilot boss, D-flat shaft, 4 x M3 holes (4.5 deep) on a
    ``pitch`` square; a Compound of coloured solids (black caps, the laminated stack and its label, the white 6-pin
    socket, the steel shaft). Bolt the bracket to z=0 and cut nema17_pattern() holes in it.
    ``shaft=False`` leaves the shaft off: add nema17_shaft() as its own part when it must turn (MOTION)."""
    kids = _bought_pieces(("nema17", float(length), float(pitch)), lambda: _nema17_pieces(length, pitch))
    out = _assembled(kids)
    if shaft:
        out = Compound(children=list(out.children) + [nema17_shaft(shaft_len, shaft_d)])
    return out




def extrusion_2020(length: float) -> Part:
    """20x20 T-slot aluminium extrusion (B-type slot, simplified), axis Z from 0 to length."""
    s = 20.0
    with BuildPart() as bp:
        with BuildSketch():
            Rectangle(s, s)
            for rot in (0, 90, 180, 270):
                with Locations(Location((0, 0), rot)):
                    with Locations((s / 2 - 1.8 / 2, 0)):
                        Rectangle(1.8 + 0.01, 6.2, mode=Mode.SUBTRACT)   # slot opening
                    with Locations((s / 2 - 1.8 - 2.9 / 2, 0)):
                        Rectangle(2.9, 8.5, mode=Mode.SUBTRACT)           # slot undercut (narrow enough to keep the corner webs)
            Circle(2.1, mode=Mode.SUBTRACT)                                # centre bore (M5 tap)
        extrude(amount=length)
    return bp.part



# ---------------------------------------------------------------------------
# Orientation + common mechanisms
# ---------------------------------------------------------------------------

_ALONG = {"+Z": (0, 0, 0), "Z": (0, 0, 0), "-Z": (180, 0, 0), "+X": (0, 90, 0), "X": (0, 90, 0),
          "-X": (0, -90, 0), "+Y": (-90, 0, 0), "Y": (-90, 0, 0), "-Y": (90, 0, 0)}


def along(part, axis: str = "+X", start=(0, 0, 0)):
    """Re-orient a part built along +Z (bottom on z=0, e.g. Cylinder(..., align=C_MIN),
    revolve_profile, spur_gear, pulley) so it runs along ``axis`` ("+X", "-Y", ...)
    starting at ``start``. Avoids the classic Rot(0, 90, 0) sign mistakes.

        shaft = along(Cylinder(10, 90, align=C_MIN), "+X")        # x 0..90 on the X axis
        pin   = along(Cylinder(1.5, 30, align=C_MIN), "-Y", (0, 15, 40))
    """
    rx, ry, rz = _ALONG[axis.upper()]
    return Pos(*start) * (Rot(rx, ry, rz) * part)


# (pitch, tooth depth, groove bottom radius, pitch-line offset) per belt profile
BELTS = {"GT2": (2.0, 0.75, 0.555, 0.254), "GT3": (3.0, 1.14, 0.85, 0.381),
         "HTD3M": (3.0, 1.17, 0.86, 0.381), "HTD5M": (5.0, 2.06, 1.49, 0.5715), "T5": (5.0, 1.2, 0.6, 0.0)}


def timing_pulley(teeth: int, belt: str = "GT2", belt_width: float = 6, bore: float = 5,
                  flange_d: float = 0, flange_t: float = 1.0, hub_d: float = 0, hub_l: float = 0,
                  setscrew_d: float = 0) -> Part:
    """Toothed timing pulley, axis Z, bottom z=0. Stack: hub (0..hub_l), flange,
    toothed section (belt_width + 1 mm), flange. Pitch d = teeth*pitch/pi,
    OD = pitch d - 2*pitch-line offset. ``setscrew_d`` drills one radial hole
    (along +X) through the hub wall at mid-hub height.
    """
    pitch, depth, rb, plo = BELTS[belt.upper()]
    pd = teeth * pitch / math.pi
    od = pd - 2 * plo
    tw = belt_width + 1.0
    z = 0.0
    body = None
    if hub_l > 0 and hub_d > 0:
        body = Cylinder(hub_d / 2, hub_l, align=C_MIN)
        z = hub_l
    if flange_d > 0:
        f = Pos(0, 0, z) * Cylinder(flange_d / 2, flange_t, align=C_MIN)
        body = f if body is None else body + f
        z += flange_t
    toothed = Pos(0, 0, z) * Cylinder(od / 2, tw, align=C_MIN)
    groove_c = od / 2 - depth + rb
    cut = Pos(groove_c, 0, z - 0.1) * Cylinder(rb, tw + 0.2, align=C_MIN) + \
        Pos(groove_c + depth, 0, z - 0.1) * Box(2 * depth, 2 * rb, tw + 0.2, align=C_MIN)
    if teeth > 0:                                        # (one groove shape, every groove in one cut)
        toothed = toothed - [Rot(0, 0, 360.0 * k / teeth) * cut for k in range(teeth)]
    body = toothed if body is None else body + toothed
    z += tw
    if flange_d > 0:
        body = body + Pos(0, 0, z) * Cylinder(flange_d / 2, flange_t, align=C_MIN)
        z += flange_t
    if bore > 0:
        body = body - Pos(0, 0, -1) * Cylinder(bore / 2, z + 2, align=C_MIN)
    if setscrew_d > 0 and hub_l > 0:
        body = body - along(Cylinder(setscrew_d / 2, hub_d, align=C_MIN), "+X", (0, 0, hub_l / 2))
    return body


def _simplify(pts, tol):
    """Douglas-Peucker: drop the points within ``tol`` of the line through their neighbours (a wrap split into fixed
    steps leaves 0.06 mm legs at a small joint angle, too short for any fillet), keep the ends and the real corners"""
    import numpy as np
    P = np.asarray(pts, float)
    keep = np.zeros(len(P), bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(P) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = P[i], P[j]
        ab = b - a
        L = np.linalg.norm(ab)
        seg = P[i + 1:j] - a
        if L < 1e-12:
            d = np.linalg.norm(seg, axis=1)
        else:
            t = np.clip(seg @ ab / L ** 2, 0.0, 1.0)
            d = np.linalg.norm(seg - np.outer(t, ab), axis=1)
        k = int(np.argmax(d))
        if d[k] > tol:
            m = i + 1 + k
            keep[m] = True
            stack += [(i, m), (m, j)]
    return [tuple(p) for p, k_ in zip(pts, keep) if k_]


def _fillet_points(pts, r: float, step_deg: float = 6.0):
    """the route with every corner rounded to ``r`` (as FilletPolyline rounds it), as points: straight runs by their
    ends, arcs every ``step_deg``"""
    out = [tuple(pts[0])]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        u = [a[i] - b[i] for i in range(3)]
        v = [c[i] - b[i] for i in range(3)]
        lu, lv = math.sqrt(sum(x * x for x in u)), math.sqrt(sum(x * x for x in v))
        if lu < 1e-9 or lv < 1e-9:
            continue
        u, v = [x / lu for x in u], [x / lv for x in v]
        ang = math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(u, v)))))     # the angle at the corner
        if ang > math.radians(179.0) or ang < 1e-6:
            out.append(tuple(b))
            continue
        t = min(r / math.tan(ang / 2), 0.5 * lu, 0.5 * lv)           # the tangent length (never past a half run)
        rr = t * math.tan(ang / 2)
        bis = [x + y for x, y in zip(u, v)]
        lb = math.sqrt(sum(x * x for x in bis))
        cen = [b[i] + bis[i] / lb * rr / math.sin(ang / 2) for i in range(3)]
        w1 = [b[i] + u[i] * t - cen[i] for i in range(3)]
        w2 = [b[i] + v[i] * t - cen[i] for i in range(3)]
        th = math.pi - ang                                           # the arc turns through this
        n = max(1, int(math.ceil(math.degrees(th) / step_deg)))
        for k in range(n + 1):
            s0, s1 = math.sin((1 - k / n) * th) / math.sin(th), math.sin(k / n * th) / math.sin(th)
            out.append(tuple(cen[i] + s0 * w1[i] + s1 * w2[i] for i in range(3)))
    out.append(tuple(pts[-1]))
    return out


def fillet_polyline(*pts, radius: float) -> Wire:
    """build123d's ``FilletPolyline(*pts, radius=radius)`` (an open route, one radius), the same wire every run.
    build123d's closes the triangle each corner is filleted in with ``Edge.make_line(*{its two other vertices})``: a
    set of Vertex objects, which hash by their OCC shape's address, so that edge's direction (and with it the fillet
    arc to ~1e-13 mm, and then the cable's sweep and every mesh of it) changed from run to run, and content caches
    missed on every cable. Here the two vertices come in route order (the previous point, then the next); otherwise
    the steps are build123d's."""
    from build123d import Edge, Face, GeomType
    P = [Vector(*p) if not isinstance(p, Vector) else p for p in pts]
    if len(P) < 3:
        return Wire([Edge.make_line(P[0], P[1])])
    lines = Wire([Edge.make_line(P[i], P[i + 1]) for i in range(len(P) - 1)])
    verts = lines.vertices()
    ordered = [min(verts, key=lambda v, p=p: (p - Vector(*v)).length) for p in P]
    w_edges = lines.edges()
    fillets = []
    for vertex in ordered[1:-1]:
        edges = [e for e in w_edges if vertex in e.vertices()]
        if len(edges) != 2:
            continue
        other = []
        for e in edges:                                    # edge order along the wire: the previous point first
            for ve in e.vertices():
                if ve != vertex and ve not in other:
                    other.append(ve)
        if radius == 0:
            fillets.append(None)
            continue
        third = Edge.make_line(*other)
        face = Face(Wire(edges + [third])).fillet_2d(radius, [vertex])
        fillets.append(face.edges().filter_by(GeomType.CIRCLE)[0])
    interior = []
    for i in range(len(fillets) - 1):
        a, b = fillets[i], fillets[i + 1]
        interior.append(Edge.make_line(ordered[i + 1] if a is None else a @ 1, ordered[i + 2] if b is None else b @ 0))
    start = Edge.make_line(lines @ 0, ordered[1] if fillets[0] is None else fillets[0] @ 0)
    end = Edge.make_line(ordered[-2] if fillets[-1] is None else fillets[-1] @ 1, lines @ 1)
    return Wire([start, end] + interior + [f for f in fillets if f is not None])


CABLE_CURVES = False       # pbr_render --curves sets it: cable() gives a stand-in labelled "curve:<od>" that carries the centre line


def cable(route: Sequence[Tuple[float, float, float]], od: float = 3.0, bend_r: Optional[float] = None,
          smooth: bool = False) -> Part:
    """A wire or cable as a part: a round section of outer diameter ``od`` swept along ``route`` (points in mm, in
    the assembly frame), every corner rounded to ``bend_r`` (default 2 x od, about the tightest a stranded silicone
    cable takes without kinking). Build it from the same points as the ELECTRICAL wire's "route" and name the part in
    the wire's "cable". Pose-dependent routes (a service loop across a joint) are rebuilt each MOTION pose from the
    moved end points; list the part in FLEX. Use cable_length(route, bend_r) for the wire's "length_mm".
    ``smooth=True``: the route's inner points are guides the wire passes near, not corners: it lies in one easy curve
    (corner cutting, so it never bulges past the route), its ends exactly at the first and last point, leaving along
    the first and last legs. Real leads are never rectangular: use it for loose wires, and give the route only the
    few points the wire must pass (out of a pad, through a slot, into a cup). Through a hole or grommet, give a point
    just before and just after it on the hole's axis: the curve cuts corners, and with one point it clips the rim."""
    if getattr(route, "deferred", False):             # a route a draft round deferred (DeferredRoute): a bead at its
        from build123d import Pos, Sphere            # first end, the cable's name kept in every declaration; nothing
        out = Pos(*route[0]) * Sphere(od / 2)         # of a straight stand-in reaches the checks
        out.deferred = True
        return out
    pts = [tuple(map(float, p)) for p in route]
    merged = [pts[0]]                                     # near-coincident points (a few microns apart from a
    for i, p in enumerate(pts[1:], 1):                    # posed route) leave a leg no fillet fits: merge them
        if math.dist(p, merged[-1]) > 0.1:
            merged.append(p)
        elif i == len(pts) - 1 and len(merged) > 1:       # keep the true end point
            merged[-1] = p
    pts = merged
    if len(pts) < 2:
        raise ValueError("cable(): a route needs at least two distinct points")
    for a, b, c in zip(pts, pts[1:], pts[2:]):            # a route that turns straight back on itself: OCCT's sweep
        u, v = [b[k] - a[k] for k in range(3)], [c[k] - b[k] for k in range(3)]   # through it segfaults and takes
        cos_ = sum(x * y for x, y in zip(u, v)) / (math.hypot(*u) * math.hypot(*v))   # the whole check run down
        if cos_ < -0.94:                                  # (> ~160 deg; a servo bus between two sockets that face
            raise ValueError(                             #  apart, Dec 7): an error to fix instead
                f"cable(): the route turns back on itself at {tuple(round(x, 1) for x in b)} "
                f"({math.degrees(math.acos(max(-1.0, cos_))):.0f} deg); route it around (a point to one side)")
    def _tight(a, b, c):                                  # a sharp turn (> ~115 deg) next to a leg shorter than
        u, v = [b[k] - a[k] for k in range(3)], [c[k] - b[k] for k in range(3)]   # two diameters: the spline loops
        lu, lv = math.hypot(*u), math.hypot(*v)               # there and OCCT's sweep of it segfaults (Dec 8, a lead
        return sum(x * y for x, y in zip(u, v)) / (lu * lv) < -0.42 and min(lu, lv) < 2.0 * od   # into pins)
    if smooth and len(pts) > 2 and any(_tight(*t) for t in zip(pts, pts[1:], pts[2:])):
        smooth = False                                    # (the filleted polyline below builds it)
    if smooth and len(pts) > 2:                           # corner cutting (Chaikin): stays inside the route's corners
        q = pts
        for _ in range(4):
            n_ = [q[0]]
            for a, b in zip(q, q[1:]):
                n_ += [tuple(a[k] * 0.75 + b[k] * 0.25 for k in range(3)), tuple(a[k] * 0.25 + b[k] * 0.75 for k in range(3))]
            n_.append(q[-1])
            q = n_
        try:
            from build123d import Spline
            path = Spline(*q, tangents=((Vector(*pts[1]) - Vector(*pts[0])).normalized(),
                                        (Vector(*pts[-1]) - Vector(*pts[-2])).normalized()))
            wire = Wire(path.edges())
            prof = Plane(origin=pts[0], z_dir=(Vector(*pts[1]) - Vector(*pts[0])).normalized()) * Circle(od / 2)
            out = sweep(prof, path=wire, transition=Transition.ROUND)
            if out.is_valid and out.volume > 0:
                return out
        except Exception:
            pass                                          # (the polyline below always builds)
    pts = _simplify(pts, 0.02 * od)                       # straight-through points and the micro-corners of a
    r = float(bend_r if bend_r is not None else 2.0 * od)  # finely split arc at a small angle are not corners
    # a corner cannot take a bend longer than half of either of its segments: limit the radius per route
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        u = Vector(*a) - Vector(*b)
        v = Vector(*c) - Vector(*b)
        if u.length < 1e-6 or v.length < 1e-6:
            continue
        ang = u.get_angle(v)
        if ang < 179.0:
            r = min(r, 0.45 * min(u.length, v.length) * math.tan(math.radians(ang) / 2))   # two corners never eat a whole segment
    if CABLE_CURVES:                                      # a render that draws cables as curves on the GPU: no fillet,
        from build123d import Edge                        # no sweep, no mesh (a posed tendon cost 0.3 s of them)
        line = Edge.make_line(pts[0], pts[-1] if math.dist(pts[0], pts[-1]) > 1e-6 else pts[1])   # a stand-in shape
        line.label = f"curve:{float(od)}"
        line.curve_pts = _fillet_points(pts, max(r, 0.2))   # the centre line itself, in the stand-in's frame
        return line
    try:
        path = fillet_polyline(*pts, radius=max(r, 0.2)) if len(pts) > 2 else Polyline(*pts)
        wire = path if isinstance(path, Wire) else Wire(path.edges())
        d0 = (Vector(*pts[1]) - Vector(*pts[0])).normalized()
        prof = Plane(origin=pts[0], z_dir=d0) * Circle(od / 2)
        return sweep(prof, path=wire, transition=Transition.ROUND)
    except Exception:
        # a route folding back on itself (a posed tendon at a joint's limits) defeats the fillet or the pipe: build
        # it as straight runs with a ball at each corner, fused - cruder at the bends, but it always builds
        from build123d import Solid, Sphere, Pos
        out = None
        for a, b in zip(pts, pts[1:]):
            A, B = Vector(*a), Vector(*b)
            seg = Solid.make_cylinder(od / 2, (B - A).length, Plane(origin=A, z_dir=(B - A).normalized()))
            out = seg if out is None else out + seg
        for c in pts[1:-1]:
            out = out + Pos(*c) * Sphere(od / 2)
        return out


def ribbon(route: Sequence[Tuple[float, float, float]], width: float = 11.0, thickness: float = 0.3,
           bend_r: float = 3.0, flat_dir: Tuple[float, float, float] = (0.0, 0.0, 1.0)) -> Part:
    """A flat flex cable (FFC: a camera's MIPI ribbon, a display's) as a part: a ``width`` x ``thickness`` strip swept
    along ``route`` like cable(), its corners bent to ``bend_r``. It starts with its flat face toward ``flat_dir``
    (lying on a deck: up) and keeps its twist minimal along the bends; route it with straight runs and folds, as a
    ribbon is laid. A 22-pin 0.5 mm-pitch "mini" FPC (Raspberry Pi 5) is 11.0 x 0.3 mm; the 15-pin 1 mm one 16 mm."""
    pts = [tuple(map(float, p)) for p in route]
    pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 1e-6]
    if len(pts) < 2:
        raise ValueError("ribbon(): a route needs at least two distinct points")
    # a strip bent across its width (a sideways turn in its own plane) needs a radius past half its width or the sweep
    # folds through itself; a real ribbon is creased there instead, so the model takes the gentle bend everywhere
    r = max(float(bend_r), 0.6 * width)
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        u, v = Vector(*a) - Vector(*b), Vector(*c) - Vector(*b)
        if u.length > 1e-6 and v.length > 1e-6 and u.get_angle(v) < 179.0:
            r = min(r, 0.45 * min(u.length, v.length) * math.tan(math.radians(u.get_angle(v)) / 2))
    path = fillet_polyline(*pts, radius=max(r, 0.2)) if len(pts) > 2 else Polyline(*pts)
    wire = path if isinstance(path, Wire) else Wire(path.edges())
    d0 = (Vector(*pts[1]) - Vector(*pts[0])).normalized()
    n = Vector(*flat_dir)
    w0 = d0.cross(n)
    if w0.length < 1e-6:                                  # starting along flat_dir: any width axis across it
        w0 = d0.cross(Vector(1, 0, 0)) if abs(d0.X) < 0.9 else d0.cross(Vector(0, 1, 0))
    prof = Plane(origin=pts[0], z_dir=d0, x_dir=w0.normalized()) * Rectangle(width, thickness)
    return sweep(prof, path=wire, transition=Transition.ROUND)


_ROUTE_VOX: dict = {}
_DEFER_ROUTES = False                                 # set by the runner on a draft (quick) round: see auto_route


def _os_env(k):
    import os as _os
    return _os.environ.get(k, "")


class DeferredRoute(list):
    """a route not computed yet (a draft round): the ends and their leads only; the cable built on it is a stand-in
    the checks leave out (occ_runner), routed for real on the next full round"""
    deferred = True


def auto_route(start, end, obstacles, od: float = 3.0, start_dir=None, end_dir=None, pitch: float = 2.0,
               margin: float = 25.0, clearance: float = 0.6, lead: float = 6.0, slack: float = 0.0) -> list:
    """A route for a cable from ``start`` to ``end`` (points in mm) that keeps ``od / 2 + clearance`` from every shape
    in ``obstacles`` (shapes, or a {name: shape} dict): the shortest path on a ``pitch`` grid round them (A*), cut to
    its few corners (each kept corner sees the next with the clearance to spare). ``start_dir`` / ``end_dir``: the
    directions the cable leaves the start and enters the end (a plug's axis, pointing out of the socket): it runs
    ``lead`` mm straight there first. Give the result to cable(route, od, smooth=True) and to the wire's "route".
    Searches a box round the ends grown by ``margin``; ValueError when no way exists in it (open a channel, or grow the
    margin). The parts the cable plugs into belong in ``obstacles`` too: the leads take it clear of them.
    ``slack`` > 0: a cable across a joint - the route made that many mm longer than the shortest one, through a point
    pushed out to one side of its middle (a service loop, as a builder leaves one): the shortest route is taut when the
    joint turns (electrical.flex_slack checks it over every JOINT's range). The shortest route where no side is free."""
    import heapq
    import numpy as np
    from scipy import ndimage
    shapes = list(obstacles.values()) if isinstance(obstacles, dict) else list(obstacles)
    a, b = np.asarray(start, float), np.asarray(end, float)
    pa = a + lead * np.asarray(start_dir, float) / np.linalg.norm(start_dir) if start_dir is not None else a
    pb = b + lead * np.asarray(end_dir, float) / np.linalg.norm(end_dir) if end_dir is not None else b
    lo = np.minimum(pa, pb) - margin
    hi = np.maximum(pa, pb) + margin
    near_ = []                                       # (the shapes in the search box: with the ends and settings,
    for sh in shapes:                                #  the route's key in the disk memory - an unchanged route
        try:                                         #  costs nothing on the next run, or the next MOTION pose)
            bb = cached_bbox(sh)
        except Exception:
            continue
        if not (bb.max.X < lo[0] or bb.min.X > hi[0] or bb.max.Y < lo[1] or bb.min.Y > hi[1]
                or bb.max.Z < lo[2] or bb.min.Z > hi[2]):
            near_.append(sh)
    try:
        import hashlib
        import json as _json
        rkey = hashlib.sha1(_json.dumps([[round(float(v), 3) for v in x] for x in (a, b, pa, pb)]
                                       + [od, pitch, margin, clearance, lead, float(slack), "v8"]
                                       + sorted(repr(geom_key(sh)) for sh in near_)).encode()).hexdigest()
    except Exception:
        rkey = None
    hit = _route_memo_get(rkey) if rkey else None
    if hit is not None:
        return [tuple(p_) for p_ in hit]
    if _DEFER_ROUTES or _os_env("PROMETHEUS_DEFER_ROUTES") == "1":   # a draft round (the quick tier): the parts round it still move,
        return DeferredRoute(p_ for i_, p_ in enumerate(  # so its routing waits for a full round; a straight stand-in
            map(tuple, (a, pa, pb, b))) if i_ in (0, 3) or (start_dir, end_dir)[i_ - 1] is not None)
    if slack > 0:
        import numpy as np
        kw = dict(od=od, pitch=pitch, margin=margin, clearance=clearance, lead=lead)
        base = auto_route(start, end, obstacles, start_dir=start_dir, end_dir=end_dir, **kw)
        P = np.asarray(base, float)
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        L0, cum = float(seg.sum()), np.concatenate([[0.0], np.cumsum(seg)])
        i = int(np.searchsorted(cum, L0 / 2)) - 1
        i = min(max(i, 0), len(seg) - 1)
        mid = P[i] + (P[i + 1] - P[i]) * ((L0 / 2 - cum[i]) / max(seg[i], 1e-9))
        t = (P[-1] - P[0]) / max(np.linalg.norm(P[-1] - P[0]), 1e-9)
        n0 = np.cross(t, (0.0, 0.0, 1.0) if abs(t[2]) < 0.9 else (1.0, 0.0, 0.0))
        n0 /= np.linalg.norm(n0)
        n1 = np.cross(t, n0)
        h = float(np.sqrt((L0 / 2 + slack / 2) ** 2 - (L0 / 2) ** 2))
        shapes_ = list(obstacles.values()) if isinstance(obstacles, dict) else list(obstacles)
        cs = []
        for sh in shapes_:                            # the loop toward the parts round it, not out into the open (a
            try:                                      # loop thrown sideways off a leg read as a loose wire, Dec 8)
                bb = cached_bbox(sh)
                if bb.size.X * bb.size.Y * bb.size.Z > 0:
                    cs.append(((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2))
            except Exception:
                pass
        hub = np.mean(np.asarray(cs, float), axis=0) if cs else mid
        dirs = sorted((n0, -n0, n1, -n1, (n0 + n1) / 2 ** 0.5, -(n0 + n1) / 2 ** 0.5),
                      key=lambda n: float(np.linalg.norm(mid + n * h - hub)))
        for f in (1.0, 1.5):
            for n in dirs:
                via = tuple(mid + n * h * f)
                try:
                    r1 = auto_route(start, via, obstacles, start_dir=start_dir, **kw)
                    r2 = auto_route(via, end, obstacles, end_dir=end_dir, **kw)
                except ValueError:
                    continue
                u, v = np.subtract(r1[-1], r1[-2]), np.subtract(r2[1], r2[0])
                if float(u @ v) / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-12) < -0.5:
                    continue                          # (a turn back at the loop's point: the sweep refuses it)
                route = list(r1) + list(r2[1:])
                if float(np.linalg.norm(np.diff(np.asarray(route, float), axis=0), axis=1).sum()) >= L0 + 0.7 * slack:
                    if rkey:
                        _route_memo_put(rkey, route)
                    return route
        return base
    shapes = near_
    n = np.maximum(np.ceil((hi - lo) / pitch).astype(int) + 1, 2)
    occ = np.zeros(n, bool)
    try:
        import trimesh
    except ImportError as e:
        raise ValueError(f"auto_route(): needs trimesh: {e}")
    for sh in shapes:
        try:
            bb = cached_bbox(sh)
        except Exception:
            continue
        if (bb.max.X < lo[0] or bb.min.X > hi[0] or bb.max.Y < lo[1] or bb.min.Y > hi[1]
                or bb.max.Z < lo[2] or bb.min.Z > hi[2]):
            continue
        key = (id(sh.wrapped) if hasattr(sh, "wrapped") else id(sh), pitch)
        hit = _ROUTE_VOX.get(key)
        if hit is not None and hit[0] is sh:
            pts = hit[1]
        else:
            pts = _route_vox_disk(sh, pitch)         # (a part unchanged since an earlier round: its cells from disk)
            if pts is None:
                try:                                 # (each part's cells once a run: a robot's 16 routes share them)
                    v, f = sh.tessellate(0.3, 0.5)
                    pts = _surface_cells(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(f), pitch)   # (its
                    #   skin: a cable reaches no inside without crossing it,
                    #                                   and fill() flooded a hollow part's open side - a slot closed)
                except Exception:
                    continue
                _route_vox_disk(sh, pitch, pts)
            _ROUTE_VOX[key] = (sh, pts)
        idx = np.round((pts - lo) / pitch).astype(int)
        ok = np.all((idx >= 0) & (idx < n), axis=1)
        occ[tuple(idx[ok].T)] = True
    r = int(math.ceil((od / 2 + clearance) / pitch))
    if r > 0:
        # (every cell within r cells of a part's: the same ball as a binary dilation, in one linear pass - the
        #   dilation took 9 s of a 0.5 mm grid round the Microduck's head, Dec 8)
        occ = ndimage.distance_transform_edt(~occ) <= r if occ.any() else occ
    cell = lambda p: tuple(np.clip(np.round((np.asarray(p) - lo) / pitch).astype(int), 0, n - 1))
    s0, s1 = cell(pa), cell(pb)
    for e, pe in ((a, pa), (b, pb)):                 # the ends sit at the parts they plug into: the plug's own way
        d_ = pe - e                                   # (socket to lead point, and two cells on) kept open
        L = float(np.linalg.norm(d_))
        u = d_ / L if L > 1e-9 else np.zeros(3)
        for t in np.arange(0.0, L + (r + 2.0) * pitch + 1e-9, pitch / 2.0):   # (past the clearance's reach)
            occ[cell(e + u * t)] = False
    from skimage.graph import MCP_Geometric           # (the shortest way on the grid in compiled code: the Python
    mcp = MCP_Geometric(np.where(occ, np.inf, 1.0), fully_connected=True)   # A* it replaces took most of a 127 s
    cum, _tb = mcp.find_costs([s0], [s1])              # full round's routing, Dec 8)
    if not np.isfinite(cum[s1]):
        seen = np.argwhere(np.isfinite(cum))
        k_ = int(np.argmin(np.linalg.norm(seen - np.asarray(s1), axis=1))) if len(seen) else 0
        near = (float(np.linalg.norm(seen[k_] - np.asarray(s1))) if len(seen) else 0.0,
                tuple(seen[k_]) if len(seen) else s0)
        raise ValueError(f"auto_route(): no way from {tuple(round(float(x), 1) for x in a)} to "
                         f"{tuple(round(float(x), 1) for x in b)} keeping "
                         f"{od / 2 + clearance:g} mm from the parts: it gets to "
                         f"{tuple(round(float(v), 1) for v in lo + np.asarray(near[1]) * pitch)}, "
                         f"{near[0] * pitch:.0f} mm short, {len(seen)} cells reached (open a channel there, or a "
                         f"larger margin)")
    path = [tuple(int(v) for v in c_) for c_ in mcp.traceback(s1)]

    def free(c0, c1):                                # the straight leg between two cells stays in free space
        k = max(abs(c1[i] - c0[i]) for i in range(3)) * 2 + 1
        for t in np.linspace(0.0, 1.0, k):
            c = tuple(int(round(c0[i] + (c1[i] - c0[i]) * t)) for i in range(3))
            if occ[c]:
                return False
        return True
    keep, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not free(path[i], path[j]):
            j -= 1
        keep.append(path[j])
        i = j
    mid = [tuple(float(v) for v in lo + np.asarray(c) * pitch) for c in keep[1:-1]]
    route = [tuple(map(float, a))] + ([tuple(map(float, pa))] if start_dir is not None else []) + mid \
        + ([tuple(map(float, pb))] if end_dir is not None else []) + [tuple(map(float, b))]
    out = [route[0]]
    for p_ in route[1:]:
        if math.dist(p_, out[-1]) > 0.5:
            out.append(p_)
    cell = lambda q: tuple(int(round(v)) for v in (np.asarray(q) - lo) / pitch)
    fixed = {0, len(out) - 1}
    k = 1
    while k < len(out) - 1:                          # a turn straight back (a cell centre a little behind a lead
        u = np.subtract(out[k], out[k - 1])          # point): cable() refuses it, so drop the point behind and go
        v = np.subtract(out[k + 1], out[k])          # straight on where that leg is free (Dec 8, a regulator's pins)
        if float(u @ v) / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-12) < -0.9:
            done = False
            for drop in (k - 1, k + 1, k):            # the point behind first, then the lead point itself
                if 0 < drop < len(out) - 1 and free(cell(out[drop - 1]), cell(out[drop + 1])):
                    del out[drop]
                    k, done = max(1, k - 1), True
                    break
            if not done:                              # else a step to one side: two square turns, not one U
                n0 = np.cross(u, (1.0, 0.0, 0.0) if abs(u[0]) < 0.9 * np.linalg.norm(u) else (0.0, 0.0, 1.0))
                n1 = np.cross(u, n0)
                for n in (n0, -n0, n1, -n1):         # (wide enough for two bends of the cable's own radius)
                    q = tuple(np.asarray(out[k]) + n / np.linalg.norm(n) * max(4.0 * od, 3.0 * pitch))
                    if free(cell(out[k]), cell(q)) and free(cell(q), cell(out[k + 1])):
                        out.insert(k + 1, q)
                        done = True
                        break
            if done:
                continue
        k += 1
    if rkey:
        _route_memo_put(rkey, out)
    return out


def _surface_cells(V, F, pitch):
    """the centres of the grid cells (multiples of ``pitch``) a triangle mesh's surface passes through, as
    trimesh's ``voxelized(pitch).points``: each triangle sampled on a barycentric grid at half a cell (trimesh
    subdivided and merged the mesh, 27 s of a Microduck round, Dec 8)"""
    import numpy as np
    T = np.asarray(V, float)[np.asarray(F, int)]
    if not len(T):
        return np.zeros((0, 3))
    L = np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2).max(axis=1)
    K = np.maximum(np.ceil(L / (0.5 * pitch)).astype(int), 1)
    cells = []
    for k in np.unique(K):
        t = T[K == k]
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing="ij")
        keep = (i + j) <= k
        u, w = (i[keep] / k)[None, :, None], (j[keep] / k)[None, :, None]
        P = t[:, None, 0] + u * (t[:, None, 1] - t[:, None, 0]) + w * (t[:, None, 2] - t[:, None, 0])
        cells.append(np.round(P.reshape(-1, 3) / pitch).astype(np.int64))
    return np.unique(np.concatenate(cells), axis=0) * pitch


def _route_vox_disk(sh, pitch, pts=None):
    """a part's surface cells at ``pitch`` kept on disk by its geometry (read, or written when ``pts`` is given):
    re-voxelizing every part each round was 24 s of the Microduck's routing (Dec 8)"""
    import hashlib as _h
    import os as _os
    from pathlib import Path as _P
    import numpy as _np
    try:
        k = _h.sha1(repr((geom_key(sh), round(float(pitch), 4))).encode()).hexdigest()
    except Exception:
        return None
    f = _P(_os.environ.get("PROMETHEUS_CACHE", _P.home() / ".cache" / "prometheus")) / "route_vox" / f"{k}.npy"
    if pts is None:
        try:
            return _np.load(f)
        except Exception:
            return None
    try:
        f.parent.mkdir(parents=True, exist_ok=True)
        tmp = f.with_name(f"{f.stem}.{_os.getpid()}.npy")
        _np.save(tmp, _np.asarray(pts, float))
        _os.replace(tmp, f)
    except Exception:
        pass
    return None


def _route_memo_path():
    import os as _os
    from pathlib import Path as _P
    return _P(_os.environ.get("PROMETHEUS_CACHE", _P.home() / ".cache" / "prometheus")) / "auto_route_memo.jsonl"


_ROUTE_MEMO: dict = {}


def _route_memo_get(key):
    if not _ROUTE_MEMO:
        try:
            import json as _json
            for line in _route_memo_path().read_text().splitlines():
                k, v = _json.loads(line)
                _ROUTE_MEMO[k] = v
        except Exception:
            _ROUTE_MEMO["_"] = None
    return _ROUTE_MEMO.get(key)


def _route_memo_put(key, route):
    _ROUTE_MEMO[key] = route
    try:
        import json as _json
        p_ = _route_memo_path()
        p_.parent.mkdir(parents=True, exist_ok=True)
        with open(p_, "a") as f:
            f.write(_json.dumps([key, [list(map(float, q)) for q in route]]) + "\n")
    except Exception:
        pass


def cable_length(route: Sequence[Tuple[float, float, float]], extra: float = 15.0) -> float:
    """length to cut for a routed wire: the polyline plus ``extra`` (strip, crimp and slack), mm, rounded up to 5"""
    L = sum(math.dist(a, b) for a, b in zip(route, route[1:])) + extra
    return float(math.ceil(L / 5.0) * 5)


def offset_route(route: Sequence[Tuple[float, float, float]], dl: float) -> List[Tuple[float, float, float]]:
    """``route`` offset ``dl`` mm to its left in plan (z kept), mitred at every corner, so the offset runs exactly
    parallel to it: build a bundle of cables from one centre line with this, not by fanning separate routes (cables
    whose points are spread along the direction of travel converge and overlap). Bent with the same bend_r, mitred
    offsets never come closer than ``dl`` anywhere along the bend."""
    pts = [tuple(map(float, p)) for p in route]
    out = []
    for i, p in enumerate(pts):
        segs = ([(pts[i - 1], p)] if i > 0 else []) + ([(p, pts[i + 1])] if i + 1 < len(pts) else [])
        ns = []
        for a_, b_ in segs:
            dx, dy = b_[0] - a_[0], b_[1] - a_[1]
            L = math.hypot(dx, dy) or 1.0
            ns.append((-dy / L, dx / L))
        mx, my = sum(n[0] for n in ns), sum(n[1] for n in ns)
        L = math.hypot(mx, my) or 1.0
        mx, my = mx / L, my / L
        k = dl / max(1e-6, mx * ns[-1][0] + my * ns[-1][1])
        out.append((p[0] + mx * k, p[1] + my * k, p[2]))
    return out


def bundle_routes(route: Sequence[Tuple[float, float, float]], n: int, pitch: float) -> List[List[Tuple[float, float, float]]]:
    """``n`` cables abreast along one centre line, ``pitch`` mm apart (od + a little), left to right: e.g. a
    motor's three phase leads along an arm, each then peeling off to its pad (give the pad nearest the turn the
    lane on that side, so none cross). Tie the bundle with zip_tie circles at ((i - (n - 1) / 2) * pitch, ...)."""
    return [offset_route(route, ((n - 1) / 2 - i) * pitch) for i in range(n)]


def hinge_knuckles(length: float, count: int = 3, od: float = 8, pin_d: float = 3, gap: float = 0.3,
                   pin_clearance: float = 0.0, clearance_b: Optional[float] = None):
    """Knuckle-hinge barrel along X, centred on the origin (axis = X axis).

    Returns (knuckles_a, knuckles_b, pin): a gets knuckles 0, 2, 4, ... (the
    outer ones), b gets 1, 3, ...; the pin runs the full length. Fuse each set
    to its leaf/body with a web; the knuckles are bored for the pin
    (line-to-line unless ``pin_clearance``; ``clearance_b`` sets set b's bore
    separately, e.g. 0 for a fixed leaf / 0.6 for the swinging one). Keep the
    swinging leaf's web on the side it opens away from.
    """
    k = (length - gap * (count - 1)) / count
    a, b = [], []
    for i in range(count):
        x0 = -length / 2 + i * (k + gap)
        clr = pin_clearance if (i % 2 == 0 or clearance_b is None) else clearance_b
        kn = along(tube(od, pin_d + clr, k), "+X", (x0, 0, 0))
        (a if i % 2 == 0 else b).append(kn)
    ka = a[0]
    for s in a[1:]:
        ka = ka + s
    kb = b[0] if b else None
    for s in b[1:]:
        kb = kb + s
    pin = along(Cylinder(pin_d / 2, length, align=C_MIN), "+X", (-length / 2, 0, 0))
    return ka, kb, pin


def curved_blades(count: int, r_in: float, r_out: float, sweep_deg: float, thickness: float,
                  height: float, z0: float = 0.0, samples: int = 24) -> Part:
    """``count`` curved (backward-swept) vanes for impellers/fans, standing on z=z0.

    Each blade's centre line is an arc of angle from r_in to r_out, turning by
    ``sweep_deg`` (sign sets the direction), offset +/- thickness/2 along its
    normal, extruded ``height``. Fuse to a back plate / hub.
    """
    pts = []
    for i in range(samples + 1):
        t = i / samples
        r = r_in + (r_out - r_in) * t
        a = math.radians(sweep_deg) * t
        pts.append((r * math.cos(a), r * math.sin(a)))
    left, right = [], []
    for i, (x, y) in enumerate(pts):
        x0, y0 = pts[max(i - 1, 0)]
        x1, y1 = pts[min(i + 1, samples)]
        dx, dy = x1 - x0, y1 - y0
        n = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / n * thickness / 2, dx / n * thickness / 2
        left.append((x + nx, y + ny))
        right.append((x - nx, y - ny))
    outline = left + right[::-1]
    blade = profile_extrude(outline, height)
    out = None
    for k in range(count):
        b = Pos(0, 0, z0) * (Rot(0, 0, 360.0 * k / count) * blade)
        out = b if out is None else out + b
    # trim to the annulus so tips don't poke outside r_out
    ring = Pos(0, 0, z0 - 0.01) * (Cylinder(r_out, height + 0.02, align=C_MIN) - Cylinder(r_in, height + 0.02, align=C_MIN))
    return out & ring



# Feetech STS3215 bus servo (SO-100 / SO-101 / LeRobot arms). Envelope measured from the
# STS3215_03a STEP in TheRobotStudio/SO-ARM100 (Apache-2.0); 99.9% of the real part's surface
# lies inside this envelope. Local frame: output axis = +Z through the origin, the horn's face
# at z = 0 (links mount at z = mount_z), the body below it and extending to -X.
STS3215 = {
    "body": (45.4, 24.8),          # x, y footprint of the case
    "axis_from_body_centre": 12.5,  # output axis offset along +X from the case centre
    "horn_d": 20.0, "horn_t": 2.5,  # driven horn disc (z -2.5..0)
    "hub_d": 5.0, "hub_h": 1.5,     # spline hub / screw head above the horn face
    "mount_z": 1.2,                # links bolt on at this plane (raised horn features reach 1.1)
    "horn_holes": [(4.95, 4.95), (-4.95, 4.95), (-4.95, -4.95), (4.95, -4.95)], "horn_hole_d": 2.5,   # 7 mm radius (vendor STEP)
    "case_top": -2.5, "case_bottom": -33.9,     # main case box, z range
    "passive_face": -36.4,         # underside face of the passive (idler) horn, coaxial
    "length_along_axis": 36.4 + 1.5,
    # clearance-critical details: connector pins reach z=-38.1 at x=-14.1 (13.1-15.1 mm from the axis);
    # the passive horn face is flush with the lower case boss at z=-36.4; the case-top strip rises to z=-1.7
    # anchors of the default sts3215_holder() / sts3215_fork() (joint frame):
    "cover_screws": [(-8.3, 10.25), (-8.3, -10.25), (-32.8, 10.25), (-32.8, -10.25)],   # bottom cover (z -34.6), M2
    "end_bosses": [(-29.0, 10.25), (-29.0, -10.25)],    # the horn end's two 1.5 mm pilot bosses (vendor STEP)
    "holder_back_x": -38.4,        # holder back face: attach the proximal link here (default clearance 0.2)
    "holder_half_y": 15.6,         # holder outer half width
    "holder_z": (-34.6, -2.5),     # holder side walls' z span (fuse other features to the walls within it)
    "holder_lip_top": -0.7,        # the retaining lips rise above the walls to here (inside only, |y| 11..12.6)
    "fork_z": (-42.6, 5.2),        # fork extent along the axis for arm_t=4 (idler arm bottom .. horn arm top)
    # fork outer face (attach the distal link) at x = reach + bridge_t / 2 (33 for the defaults)
}


SG90 = {
    # TowerPro SG90 / MG90S micro servo (datasheet dims, mm), in a joint frame like STS3215: output axis +Z, the top
    # of the splined shaft at z = 3.2, the case toward -X
    "body_x": (-16.8, 6.0),        # case length 22.8: the shaft sits 6 mm from the case's +X end
    "body_half_y": 6.1,            # case width 12.2
    "body_z": (-26.7, -4.0),       # case height 22.7 below the gear-boss plate
    "boss_d": 11.8,                # gear boss under the horn, z -4..0
    "shaft_d": 4.8, "shaft_top": 3.2,
    "tab_x": (-21.5, 11.1),        # mounting tabs, 32.4 across (the STEP: -21.3..11.1), 2.5 thick
    "tab_z": (-10.8, -8.3),
    "tab_holes_x": (-18.7, 8.0), "tab_hole_d": 2.0,   # 26.7 apart (measured on the STEP): M2 / #2 self-tappers
    "horn_z": (1.7, 3.2),          # single-arm horn plate
    "horn_r": 14.0,                # outermost horn hole radius
    "horn_hole_r": (8.0, 10.0, 12.0, 14.0), "horn_hole_d": 1.1,
    "cable_x": -16.8,              # the lead leaves the -X end low down
    # performance (TowerPro datasheet, 4.8 V): 1.8 kgf cm stall, 0.1 s / 60 deg, 180 deg travel (+-90 about centre)
    "stall_Nm": 0.176, "speed_dps": 600.0, "travel_deg": 180.0,
}


STD_SERVO = {
    # standard-size RC servo (Futaba S3003 case, measured from the FreeCAD-library STEP, CC-BY 3.0; Hitec / Savox
    # standard servos share it), joint frame: output axis +Z, top of the spline at z = 0, the case toward -X
    "body_x": (-29.6, 10.7),       # case 40.3 long: the output sits 9.45 off its centre, toward +X
    "body_half_y": 10.0,           # case 20 wide
    "body_z": (-41.74, -6.74),     # case 35 tall
    "top_x": (-24.3, 9.6), "top_z": (-6.74, -5.74),    # raised top plate
    "boss_d": 12.2, "boss_z": (-5.74, -4.24),
    "spline_d": 6.0, "spline_teeth": 25,               # 25 T spline, modelled as 25 flats (the horn grips them)
    "ear_x": (-37.2, 18.3), "ear_z": (-16.24, -13.74), # ears 55.5 across, 2.5 thick
    "ear_holes_x": (-33.45, 14.55), "ear_holes_y": (-5.0, 5.0), "ear_hole_d": 4.2,
    "horn_screw": "M3", "horn_screw_depth": 4.0,
    "cable_x": 10.7,               # the lead leaves the +X end, low
    # Futaba S3003 datasheet: 4.8 V: 3.2 kgf cm, 0.23 s / 60 deg; 6 V: 4.1 kgf cm, 0.19 s / 60 deg
    "stall_Nm": 0.314, "speed_dps": 261.0, "stall_Nm_6V": 0.402, "speed_dps_6V": 316.0, "travel_deg": 120.0,
}


def spline_cut(d: float, teeth: int, length: float) -> Part:
    """a serrated output spline as a polygon of `teeth` flats, axis Z from z=0 (a horn's bore, or the shaft itself)"""
    from build123d import RegularPolygon, extrude
    return extrude(RegularPolygon(d / 2, teeth), length)


def std_servo(output_deg: float = 0.0) -> Part:
    """standard-size RC servo case in its joint frame (see STD_SERVO): case, top plate, boss, splined output (25
    flats, turned to output_deg with the horn it drives) with a tapped hole for the horn screw, ears with four holes"""
    d = STD_SERVO
    x0, x1 = d["body_x"]
    z0, z1 = d["body_z"]
    part = Pos((x0 + x1) / 2, 0, (z0 + z1) / 2) * Box(x1 - x0, 2 * d["body_half_y"], z1 - z0)
    tx0, tx1 = d["top_x"]
    part += Pos((tx0 + tx1) / 2, 0, sum(d["top_z"]) / 2) * Box(tx1 - tx0, 2 * d["body_half_y"] - 2, d["top_z"][1] - d["top_z"][0])
    part += Pos(0, 0, d["boss_z"][0]) * Cylinder(d["boss_d"] / 2, d["boss_z"][1] - d["boss_z"][0], align=C_MIN)
    part += Pos(0, 0, d["boss_z"][1]) * Rot(0, 0, output_deg) * spline_cut(d["spline_d"], d["spline_teeth"], -d["boss_z"][1])
    part -= Pos(0, 0, -d["horn_screw_depth"]) * Cylinder(tap_drill_d(d["horn_screw"]) / 2, d["horn_screw_depth"] + 0.1, align=C_MIN)
    ex0, ex1 = d["ear_x"]
    ez0, ez1 = d["ear_z"]
    ears = Pos((ex0 + ex1) / 2, 0, (ez0 + ez1) / 2) * Box(ex1 - ex0, 2 * d["body_half_y"], ez1 - ez0)
    for hx in d["ear_holes_x"]:
        for hy in d["ear_holes_y"]:
            ears -= Pos(hx, hy, ez0 - 1) * Cylinder(d["ear_hole_d"] / 2, ez1 - ez0 + 2, align=C_MIN)
    part += ears
    part += Pos(x1 + 2.0, 0, z0 + 2.5) * Box(4.0, 4.0, 2.0)              # lead strain relief at the output end
    return part


# a lever micro switch, the hobby end stop (Omron SS-5GL / KW11 class; typical outline, unverified: measure yours):
# body length x height x thickness, the two mounting holes (diameter, spacing, centred on the body), the lever's pivot
# (from the body's -x end, above its top) and length, how far the button stands proud, the lever's travel to trip
MICROSWITCH = {"body": (19.8, 10.2, 6.4), "hole_d": 2.35, "hole_pitch": 9.5, "hole_z": 2.9, "pivot_x": 1.6,
               "lever_l": 16.3, "lever_w": 4.0, "lever_t": 0.4, "free_angle": 12.0, "trip_angle": 4.0, "tab_l": 3.6}


def microswitch(pressed: bool = False, lever: bool = True) -> Part:
    """a lever micro switch (MICROSWITCH, typical SS-5GL / KW11 outline, unverified): the body lies on its broad face
    on z = 0 (body x 0..L, y -t/2..t/2 ... z 0..H with its holes through along Y), the actuator lever hinged at the
    body's -x top corner reaching along +x, free at ``free_angle`` above the body, down at ``trip_angle`` when
    ``pressed`` (the switch has tripped); three solder tabs out of the bottom (COM, NC, NO). Mount it by its two holes
    (M2 or #2 screws through the body), and place it so the moving part presses the lever's tip past the trip angle
    before it can hit the body."""
    m = MICROSWITCH
    L, H, T = m["body"]
    out = Pos(L / 2, 0, H / 2) * Box(L, T, H)
    for sx in (-1, 1):
        out -= Pos(L / 2 + sx * m["hole_pitch"] / 2, 0, m["hole_z"]) * Rot(90, 0, 0) * Cylinder(m["hole_d"] / 2, T + 2)
    out += Pos(L * 0.55, 0, H) * Box(2.4, 1.6, 0.8, align=(Align.CENTER, Align.CENTER, Align.MIN))   # the plunger
    for x in (2.0, L / 2, L - 2.0):                                                                 # COM, NC, NO
        out += Pos(x, 0, -m["tab_l"] / 2) * Box(3.2, 0.5, m["tab_l"])
    if lever:
        a = m["trip_angle"] if pressed else m["free_angle"]
        arm = Pos(m["lever_l"] / 2, 0, m["lever_t"] / 2) * Box(m["lever_l"], m["lever_w"], m["lever_t"])
        arm += Pos(m["lever_l"] - 1.0, 0, 0) * Rot(90, 0, 0) * Cylinder(1.0, m["lever_w"])     # the rolled tip
        out += Pos(m["pivot_x"], 0, H + 0.2) * Rot(0, -a, 0) * arm
    return out


def header_socket(pins: int, rows: int = 1, height: float = 8.5, pitch: float = 2.54, tail: float = 3.0) -> Part:
    """a female pin-header socket strip (the 2.54 mm kind a board's male pins plug into), its underside on z = 0 and
    pin 1's centre at the origin, the pins along +X and the rows along +Y: an insulator ``height`` tall with a square
    opening over each pin, and the solder tails below. A board on header pins stands on the socket's top (pins length
    above it): the alternative to an invented cradle (an ESP32's pins otherwise 'touch nothing')."""
    L, W = pins * pitch, rows * pitch
    out = Pos((pins - 1) * pitch / 2, (rows - 1) * pitch / 2, height / 2) * Box(L, W, height)
    for i in range(pins):
        for j in range(rows):
            out -= Pos(i * pitch, j * pitch, height) * Box(1.0, 1.0, 5.0)              # the pin openings
            out += Pos(i * pitch, j * pitch, -tail / 2) * Box(0.6, 0.6, tail)          # solder tails
    return out


def _official_sg90():
    """The FreeCAD-library SG90 STEP (Electrical Parts/Servos/SG-90/Servo-sg90.step: case, slotted tabs, gear boss and
    the second small boss, splined shaft) moved into the SG90 joint frame: in the file the case stands on z = 0 along
    +Y, the shaft at (0, 16.6) with its top at z = 29.9. None when the library cannot be fetched (offline)."""
    if "sg90" not in _OFFICIAL_CACHE:
        try:
            from .vendor_parts import vendor_step
        except ImportError:
            from vendor_parts import vendor_step
        try:
            solid = vendor_step("Electrical Parts/Servos/SG-90/Servo-sg90.step").solids()[0]
            solid = Pos(-16.6, 0, SG90["shaft_top"] - 29.9) * Rot(0, 0, -90) * solid
            tz0, tz1 = SG90["tab_z"]
            for hx in SG90["tab_holes_x"]:                           # the tab holes opened to an M2 clearance
                solid -= Pos(hx, 0, tz0 - 1) * Cylinder(1.15, tz1 - tz0 + 2, align=C_MIN)
            _OFFICIAL_CACHE["sg90"] = solid
        except Exception as e:                                      # offline: the drawn box stands in
            print(f"[pcad] SG90 STEP unavailable ({e}); drawn box used")
            _OFFICIAL_CACHE["sg90"] = None
    return _OFFICIAL_CACHE["sg90"]


XL330 = {
    # ROBOTIS Dynamixel XL330-M288-T / -M077-T: 20 x 34 x 26 mm, 18 g (e-Manual). In a joint frame like STS3215:
    # output axis +Z, horn face z = 0, the case toward -X. The horn's place on the 20 x 34 face and its screw circle
    # follow the X series' layout (the drawing is an image only): check against ROBOTIS's drawing before cutting.
    "case_x": (-24.0, 10.0),        # case length 34: the axis 10 mm from one end
    "half_y": 10.0,                 # case width 20
    "case_z": (-27.8, -1.8),        # case depth 26 under the horn
    "horn_r": 8.0, "horn_t": 1.8,   # plastic horn, z -1.8..0
    "horn_holes": [(3.5, 3.5), (-3.5, 3.5), (-3.5, -3.5), (3.5, -3.5)],   # M2
    "idler_r": 4.0, "idler_t": 1.0,  # rear idler boss, z -28.8..-27.8
    "case_holes": [(-20.0, -5.0), (-20.0, 5.0)],   # M2 tapped, on the horn face's far end (frame screws)
    "mass_g": 18.0, "stall_Nm": 0.52, "speed_rpm": 103,   # M288 at 5 V
}


def xl330(clearance: float = 0.0, horn: bool = True) -> Part:
    """Dynamixel XL330 in its joint frame (see XL330); ``clearance`` > 0 grows it for cutting pockets; ``horn=False``
    leaves the horn off (xl330_horn(): it turns with the link screwed to it)"""
    c = clearance
    x0, x1 = XL330["case_x"]
    z0, z1 = XL330["case_z"]
    case = Pos((x0 + x1) / 2, 0, (z0 + z1) / 2) * Box(x1 - x0 + 2 * c, 2 * XL330["half_y"] + 2 * c, z1 - z0 + 2 * c)
    idler = Pos(0, 0, z0 - XL330["idler_t"] / 2) * Cylinder(XL330["idler_r"] + c, XL330["idler_t"] + 0.02 + c)
    if c == 0:
        case = safe_fillet(case, case.edges().filter_by(Axis.Z), 1.5)
        for y in (-5.0, 5.0):                                         # the two JST EH bus sockets on the far end
            case = case - Pos(x0 + 2.0, y, (z0 + z1) / 2) * Box(4.02, 7.6, 4.6)
        case = case + idler
        for x, y in XL330["case_holes"]:                              # the frame screws' tapped holes
            case = case - Pos(x, y, z1 - 2.0) * Cylinder(0.8, 4.02)
        case = case - Pos(0, 0, z0 - 0.5) * Cylinder(0.8, 3.02)        # the idler's screw
    else:
        case = case + idler
    return case + xl330_horn(c) if horn else case


def xl330_horn(clearance: float = 0.0) -> Part:
    """the XL330's horn alone (z -1.8..0, four M2 holes and the centre one), in the joint frame"""
    c = clearance
    h = Pos(0, 0, -XL330["horn_t"] / 2) * Cylinder(XL330["horn_r"] + c, XL330["horn_t"] + c)
    if c == 0:
        h = h - Pos(0, 0, -XL330["horn_t"] / 2) * Cylinder(1.1, XL330["horn_t"] + 0.02)
        for hx, hy in XL330["horn_holes"]:
            h = h - Pos(hx, hy, -XL330["horn_t"] / 2) * Cylinder(0.8, XL330["horn_t"] + 0.02)
    return h


def sg90(horn: bool = True, clearance: float = 0.0, horn_angle: float = 0.0, official: bool = True) -> Part:
    """SG90 / MG90S micro servo in its joint frame (see SG90): case, tabs, gear boss, shaft and (``horn``) a
    single-arm horn pointing along +X rotated by ``horn_angle`` deg about the output axis. By default the case is the
    real model (the FreeCAD-library STEP, _official_sg90); ``official=False`` draws it as boxes. ``clearance`` > 0
    grows the drawn case and tabs for cutting a pocket (the horn is then left off); it contains the real model."""
    d = SG90
    c = clearance
    real = _official_sg90() if official and c <= 0 else None
    if real is not None:
        part = Pos(0, 0, 0) * real
        return part + sg90_horn(horn_angle) if horn else part
    x0, x1 = d["body_x"]
    z0, z1 = d["body_z"]
    body = Pos((x0 + x1) / 2, 0, (z0 + z1) / 2) * Box(x1 - x0 + 2 * c, 2 * d["body_half_y"] + 2 * c, z1 - z0 + 2 * c)
    tx0, tx1 = d["tab_x"]
    tz0, tz1 = d["tab_z"]
    tabs = Pos((tx0 + tx1) / 2, 0, (tz0 + tz1) / 2) * Box(tx1 - tx0 + 2 * c, 2 * d["body_half_y"] + 2 * c, tz1 - tz0 + 2 * c)
    part = body + tabs + Pos(0, 0, z1 - 0.01) * Cylinder(d["boss_d"] / 2 + c, -z1 + 0.01, align=C_MIN)
    if c > 0:
        return part
    for hx in d["tab_holes_x"]:
        part -= Pos(hx, 0, tz0 - 1) * Cylinder(d["tab_hole_d"] / 2, tz1 - tz0 + 2, align=C_MIN)
    part += Pos(0, 0, -0.01) * Cylinder(d["shaft_d"] / 2, d["shaft_top"] + 0.01, align=C_MIN)
    part += Pos(x0 + 2.0, 0, z0 + 3.0) * Box(4.0, 3.0, 1.5)            # lead strain relief
    if horn:
        part += sg90_horn(horn_angle)
    return part


def sg90_horn(horn_angle: float = 0.0) -> Part:
    """the SG90 / MG90S single-arm horn alone, in the servo's joint frame (its hub on the shaft): the part that turns
    with a joint. Use sg90(horn=False) for the case, which stays still: one part for both made the case 'deform'
    between MOTION poses (an 18-servo hexapod built it as sg90(horn=True) - sg90(horn=False))."""
    d = SG90
    hz0, hz1 = d["horn_z"]
    r = d["horn_r"] + 2.5
    arm = tapered_link((0, 0), 3.6, (r - 2.2, 0), 2.2, hz1 - hz0, z0=hz0)
    for hr in d["horn_hole_r"]:
        arm -= Pos(hr, 0, hz0 - 1) * Cylinder(d["horn_hole_d"] / 2, hz1 - hz0 + 2, align=C_MIN)
    arm += Pos(0, 0, 0.0) * Cylinder(3.5, hz1, align=C_MIN)
    arm -= Pos(0, 0, -0.01) * Cylinder(d["shaft_d"] / 2, d["shaft_top"] + 0.02, align=C_MIN)   # its splined bore (the shaft)
    return Rot(0, 0, horn_angle) * arm


# the micro-servo bracket pair (the "multi-function bracket" + "U bracket" of the MG90S / SG90 robot kits), in the
# servo's joint frame: the holder's mounting face is its -X end (x = SG90_HOLDER_FACE), centred on SG90_MID_Z, the
# plane halfway between the U bracket's arms; its idler pivot is an M3 screw up into the holder's bottom on the axis
SG90_ARM_T, SG90_HOLDER_WALL = 2.5, 2.0
SG90_HOLDER_FACE = SG90["tab_x"][0] - 0.3 - SG90_HOLDER_WALL                     # -23.8
SG90_HOLDER_Z0 = SG90["body_z"][0] - 0.3 - 2.5                                   # bottom plate underside, -29.5
SG90_IDLER_Z1 = SG90_HOLDER_Z0 - 0.5                                             # idler arm top (on the boss), -30.0
SG90_HORN_Z = SG90["shaft_top"]                                                  # horn arm underside on the horn, 3.2
SG90_MID_Z = (SG90_HORN_Z + SG90_ARM_T + SG90_IDLER_Z1 - SG90_ARM_T) / 2         # -13.4


def sg90_holder(lead_side: int = 0, face_holes: bool = True) -> Part:
    """the box an SG90 / MG90S drops into (horn up, tabs on its two tab plates, 2 x M2 self-tappers), in the servo's
    joint frame: side walls, a bottom plate under the case with a 0.5 mm thrust boss and an M3 pilot on the output
    axis (the U bracket's idler pivot: sg90_u_bracket), an end wall at the -X end rising to SG90_MID_Z's mirror so
    its outer face (x = SG90_HOLDER_FACE) is centred on SG90_MID_Z: fuse that face to the previous link (a U
    bracket's bight) or a body. Open at +X and on top. ``lead_side`` +1 / -1 cuts a slot for the servo's lead in that
    side wall (+Y / -Y) at the case's -X end, where the lead leaves. Swept radius on the +X side: 15.2 mm."""
    d, w, c = SG90, SG90_HOLDER_WALL, 0.3
    hy = d["body_half_y"] + c
    xf, z0 = SG90_HOLDER_FACE, SG90_HOLDER_Z0
    x1 = d["tab_x"][1] + c + w                                                     # +X end of the tab plates, 12.7
    zt0 = d["tab_z"][0]                                                             # tab underside, -10.8
    out = Pos((xf + x1) / 2, 0, (z0 + d["body_z"][0] - c) / 2) * Box(x1 - xf, 2 * (hy + w), d["body_z"][0] - c - z0)
    for s in (1, -1):                                                              # side walls up to the tabs
        out += Pos((xf + x1) / 2, s * (hy + w / 2), (z0 + zt0) / 2) * Box(x1 - xf, w, zt0 - z0)
    out += Pos((xf + d["body_x"][0] - c) / 2, 0, (z0 + zt0) / 2) * Box(d["body_x"][0] - c - xf, 2 * (hy + w), zt0 - z0)
    out += Pos((d["body_x"][1] + c + x1) / 2, 0, (z0 + zt0) / 2) * Box(x1 - d["body_x"][1] - c, 2 * (hy + w), zt0 - z0)
    zw1 = 2 * SG90_MID_Z - z0                                                      # end wall top: face centred on MID
    out += Pos(xf + w / 2, 0, (z0 + zw1) / 2) * Box(w, 2 * (hy + w), zw1 - z0)
    out -= sg90(clearance=c)
    out -= Pos(0, 0, d["tab_z"][0]) * Box(2 * (x1 + 30), 2 * hy, 40, align=(Align.CENTER, Align.CENTER, Align.MIN)) \
        - Pos(xf - 50, 0, 0) * Box(100 + w, 100, 100)                              # open above the tabs (not the end wall)
    for hx in d["tab_holes_x"]:                                                    # M2 pilots under the tab holes
        out -= Pos(hx, 0, zt0 - 6) * Cylinder(0.8, 6.5, align=C_MIN)
    out += Pos(0, 0, SG90_IDLER_Z1) * Cylinder(4.0, z0 - SG90_IDLER_Z1 + 0.01, align=C_MIN)   # thrust boss
    out -= Pos(0, 0, SG90_IDLER_Z1 - 1) * Cylinder(1.25, 7.0, align=C_MIN)         # M3 pilot (the pivot screw)
    if lead_side:                                     # from the case's -X end (where the lead leaves) out through the side
        out -= Pos(d["body_x"][0] - c - 2.3, lead_side * (hy + w + 1) / 2, d["body_z"][0] + 4.0) * Box(4.6, hy + w + 1, 7.0)
    return out


def sg90_u_bracket(reach: float = 17.5, width: float = 16.0) -> Part:
    """the U bracket that grips an SG90 / MG90S in sg90_holder() on both sides, in the servo's joint frame: a horn
    arm on the horn (z SG90_HORN_Z up, 2 x M2 self-tappers into the horn's 8 and 12 mm holes, a hole over the horn
    screw) and an idler arm under the holder turning on an M3 pivot screw (z up to SG90_IDLER_Z1), joined by a bight
    whose outer face is flat at x = reach + SG90_ARM_T, centred on SG90_MID_Z: fuse the next holder's face there, or a
    link. Keep ``reach`` beyond what the bracket swings past (the holder: 15.2 mm, plus clearance). It slides on
    sideways (the arms pass over the horn and under the boss), then the pivot screw goes in from below."""
    t, r = SG90_ARM_T, width / 2
    horn = tapered_link((0, 0), r, (reach, 0), r, t, z0=SG90_HORN_Z)
    horn -= Pos(0, 0, SG90_HORN_Z - 1) * Cylinder(2.6, t + 2, align=C_MIN)         # over the horn screw
    for hr in (8.0, 12.0):
        horn -= Pos(hr, 0, SG90_HORN_Z - 1) * Cylinder(0.8, t + 2, align=C_MIN)
    idler = tapered_link((0, 0), r, (reach, 0), r, t, z0=SG90_IDLER_Z1 - t)
    idler -= Pos(0, 0, SG90_IDLER_Z1 - t - 1) * Cylinder(1.65, t + 2, align=C_MIN)  # M3 clearance: turns on the shank
    z0, z1 = SG90_IDLER_Z1 - t, SG90_HORN_Z + t
    bight = Pos(reach + t / 2, 0, (z0 + z1) / 2) * Box(t, width, z1 - z0)
    u = (horn + idler + bight) & Pos(reach + t - 500, 0, 0) * Box(1000, 1000, 1000)
    return u


def joint_frame(origin, axis, body_dir) -> Location:
    """Placement for a servo (or any part built in a joint frame: output axis +Z, body toward -X):
    ``joint_frame((x, y, z), axis=(0, 1, 0), body_dir=(0, 0, 1)) * sts3215()`` puts the output axis along
    ``axis`` through ``origin`` with the case extending toward ``body_dir`` (perpendicular to the axis)."""
    return Location(Plane(origin=tuple(origin), x_dir=tuple(-float(c) for c in body_dir), z_dir=tuple(axis)))


_OFFICIAL_CACHE: Dict[str, object] = {}


def _official_sts3215():
    """The upstream STS3215 STEP (TheRobotStudio SO-ARM100, Apache-2.0) moved into the joint frame."""
    if "sts3215" not in _OFFICIAL_CACHE:
        import os
        from build123d import import_step
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vendor", "STS3215_03a.step")
        shape = import_step(path)
        solid = shape.solids()[0] if hasattr(shape, "solids") and shape.solids() else shape
        _OFFICIAL_CACHE["sts3215"] = Pos(-12.5, 0, -18.7) * solid     # axis at STEP x=12.5, horn face at z=18.7
    return _OFFICIAL_CACHE["sts3215"]


def sts3215(horn: bool = True, passive_horn: bool = True, clearance: float = 0.0, plug: bool = False,
            official: bool = True) -> Part:
    """STS3215 servo in its joint frame (see STS3215). By default the part itself is the official upstream model
    (TheRobotStudio STEP, with horn and passive horn; ``horn=False`` cuts the driven horn off it); ``clearance`` > 0,
    ``official=False`` or ``passive_horn=False`` give the simplified envelope instead, which contains the official
    model: use it to cut pockets
    (part - sts3215(clearance=0.3)). ``plug=True`` adds the mated 3-pin
    bus plug and cable bend below the connector (x -17.6..-10.6, |y| <= 9.5, z -45..-38.1) as a keep-out, so
    joint sweeps catch forks and links that would crush the cable."""
    if official and clearance == 0 and passive_horn:
        body = _official_sts3215()
        body = Pos(0, 0, 0) * body                                      # a fresh copy each call
        if not horn:                                                    # the real case, its horn left off (a pinion
            body = body - Pos(0, 0, STS3215["case_top"] - 0.02) * Cylinder(    # or a gear goes on the spline instead;
                STS3215["horn_d"] / 2 + 0.6, 12.0, align=C_MIN)                  # a horn drawn on the case top sits flush)
        if plug:
            body = body + Pos(-14.1, 0, -45.0) * Box(7.0, 19.0, 45.0 - 38.1 + 0.01, align=C_MIN)
        return body
    c = clearance
    L, W = STS3215["body"]
    cx = -STS3215["axis_from_body_centre"]
    top, bot = STS3215["case_top"], STS3215["case_bottom"]
    body = Pos(cx, 0, bot - c) * Box(L + 2 * c, W + 2 * c, top - bot + 2 * c, align=C_MIN)
    # lower boss around the passive horn bearing (x from -29.9 to 10 in the joint frame)
    body = body + Pos(-9.95, 0, bot - 2.5 - c) * Box(39.9 + 2 * c, 20 + 2 * c, 2.5 + 0.01, align=C_MIN)
    # deeper case floor on the connector end, raised strip on the top cover, connector pins, lower hub
    body = body + Pos(-20.15, 0, -34.6 - c) * Box(29.7 + 2 * c, W + 2 * c, 0.71, align=C_MIN)
    body = body + Pos(-21.65, 0, top - 0.01) * Box(26.1 + 2 * c, 14 + 2 * c, 0.81 + c, align=C_MIN)
    body = body + Pos(-14.1, 0, -38.1 - c) * Box(2 + 2 * c, 17.2 + 2 * c, 1.71, align=C_MIN)
    if horn:
        body = body + Pos(0, 0, -STS3215["horn_t"] - c) * Cylinder(STS3215["horn_d"] / 2 + c, STS3215["horn_t"] + c, align=C_MIN)
        body = body + Cylinder(STS3215["horn_d"] / 2 + c, STS3215["mount_z"] + c, align=C_MIN)
        body = body + Cylinder(STS3215["hub_d"] / 2 + c, STS3215["hub_h"] + c, align=C_MIN)
    if passive_horn:
        body = body + Pos(0, 0, STS3215["passive_face"] - c) * Cylinder(STS3215["horn_d"] / 2 + c, 2.1 + c, align=C_MIN)
        body = body + Pos(0, 0, -37.0 - c) * Cylinder(3 + c, 0.61 + c, align=C_MIN)
    if plug:
        body = body + Pos(-14.1, 0, -45.0 - c) * Box(7.0 + 2 * c, 19.0 + 2 * c, 45.0 - 38.1 + 0.01, align=C_MIN)
    return body



# CubeMars AK60-6 V1.1 KV80 quasi-direct-drive actuator (BLDC + 6:1 planetary + CAN FOC driver). Ratings from the
# CubeMars datasheet https://www.cubemars.com/goods-1142-AK60-6+V11.html (read 2026-12-05; 24 V): 3 N m rated, 9 N m
# peak, 320 rpm no load, 368 g; the page says 6.5 A rated / 22.7 A peak, the Jan-2025 catalogue 3.8 A / 13.1 A (the
# catalogue's Kt 0.135 N m/A x 6 agrees with 3 N m at ~3.8 A: the catalogue's are kept). Geometry measured from the
# vendor's STEP: 76 dia x 38 (the 2D drawing, ak60-6-v1-1-robotic-actuator-2d-drawing.pdf: 79 x 39.5 overall, the
# STEP leaves out the cable gland and label ring; d49 x 0.5 + d25 x 1.5 output steps, 6-M3 x 6 on PCD 20 with
# 2 x d3 dowels and a d9 H7 centre hole; housing 6-M3 on PCD 68, 6 deep on the front face, 3 deep on the rear).
# Joint frame (as servos): output axis +Z, the output boss face at z = 0.
AK60_6 = {
    "code": "AK60-6", "maker": "CubeMars", "od": 79.0, "length": 39.5,
    "stall_Nm": 9.0, "rated_Nm": 3.0, "speed_dps": 320 * 6.0, "noload_rpm": 320.0, "rated_rpm": 233.0,
    "mass_g": 368.0, "ratio": 6.0, "v_rated": 24.0, "A_rated": 3.8, "A_peak": 13.1, "kt": 0.135 * 6.0,
    "boss_r": 13.5, "boss_face": 0.0,              # turning output boss (R13.5, z -1.5..0)
    "rotor_ring_r": 20.5,                          # turning ring flush with the housing face (z -1.5..-1.0)
    "out_pcd": 20.0, "out_n": 6, "out_ang0": 0.0, "out_depth": 6.0, "out_d": 2.5,   # 6 x M3 x 6 into the boss
    "bore": (9.0, 6.0),                            # d9 H7 centre hole (depth ASSUMED: the drawing shows it, no depth)
    "dowel": (0.0, 10.0, 3.0, 3.0),                # locating hole: x, y, dia, depth (on the output PCD at 90 deg)
    "front_face": -1.5, "can_r": 38.0, "can_rear": -27.5,              # housing can R38, z -27.5..-1.5
    "driver_r": 28.5, "rear": -38.0,                                   # rear driver section R28.5, z -38..-27.5
    "housing_pcd": 68.0, "housing_n": 6, "housing_ang0": 30.0, "housing_d": 2.5,     # 6 x M3, front AND rear faces
    "housing_faces": ("front", "rear"), "housing_depth": (6.0, 3.0),
    "lead": (-33.0, 7.0, 26.0, 37.0),              # ASSUMED cable gland: radial out of the driver section at +X
                                                   # (the drawing's rear view shows the connector window at the
                                                   # bottom of the rear recess): z, dia, from r .. to r
}


def _ak60_drawn() -> dict:
    """the AK60-6 in QDD-spec form (the same numbers as AK60_6), for the drawing when the vendor STEP is absent"""
    a = AK60_6
    z, d, r0, r1 = a["lead"]
    return {"code": "AK60-6", "od": 2 * a["can_r"], "length": -a["rear"],
            "steps": [(a["rotor_ring_r"], -1.0 - a["front_face"]), (a["boss_r"], 1.0)],
            "rear_r": a["driver_r"], "rear_len": a["can_rear"] - a["rear"], "bore": a["bore"],
            "out_n": a["out_n"], "out_pcd": a["out_pcd"], "out_ang0": a["out_ang0"], "out_d": a["out_d"],
            "out_depth": a["out_depth"], "out_into_housing": True,
            "housing_n": a["housing_n"], "housing_pcd": a["housing_pcd"], "housing_ang0": a["housing_ang0"],
            "housing_d": a["housing_d"], "housing_faces": a["housing_faces"], "housing_depth": a["housing_depth"],
            "lead": ("radial", z, d, 0.0, r0, r1),
            "colors": {"housing": "#2b2d30", "flange": "#b9bec5", "lead": "#1d1e21"}}


def ak60_6(lead: bool = True):
    """CubeMars AK60-6 V1.1 in its joint frame (see AK60_6): the vendor STEP (one solid: housing and output boss)
    where the clone has it, else drawn from the same numbers as the other QDD actuators (a Compound of coloured
    solids: the finned black can, the silver output boss, cover screws, label); plus (``lead``) the ASSUMED cable
    gland, radial out of the driver section toward +X, where the power (XT30) and CAN leads leave."""
    import os
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad_bench", "briefs", "wato_lower_arm",
                        "kit", "HUM-ARM-FOREARM_AK60.step")
    if not os.path.exists(path):
        kids = _bought_pieces(("ak60", bool(lead)), lambda: _qdd_pieces(_ak60_drawn(), lead, QDD_LOOK["AK60-6"]))
        return _assembled(kids, "qdd:AK60-6")
    if "ak60" not in _OFFICIAL_CACHE:
        from build123d import import_step
        shape = import_step(path)
        solid = shape.solids()[0] if hasattr(shape, "solids") and shape.solids() else shape
        _OFFICIAL_CACHE["ak60"] = Pos(0, 0, -14.5) * solid           # boss face at STEP z = 14.5
    body = Pos(0, 0, 0) * _OFFICIAL_CACHE["ak60"]
    if lead:
        z, d, r0, r1 = AK60_6["lead"]
        body = body + Pos((r0 + r1) / 2, 0, z) * Rot(0, 90, 0) * Cylinder(d / 2, r1 - r0)
    body.color = _bd_color("#2b2d30")
    return body


def ak60_holes(which: str = "housing"):
    """(x, y) of the AK60-6's M3 holes in its joint frame: "housing" (PCD 68, front and rear faces) or "output"
    (PCD 20 on the boss)"""
    pcd, n, a0 = ((AK60_6["housing_pcd"], AK60_6["housing_n"], AK60_6["housing_ang0"]) if which == "housing" else
                  (AK60_6["out_pcd"], AK60_6["out_n"], AK60_6["out_ang0"]))
    return [(pcd / 2 * math.cos(math.radians(a0 + 360.0 * k / n)), pcd / 2 * math.sin(math.radians(a0 + 360.0 * k / n)))
            for k in range(n)]


# CubeMars GL30 KV290 gimbal motor (outer-rotor BLDC, no driver) with the optional magnetic encoder. Ratings from the
# CubeMars product page (12 V): 0.08 N m rated, 0.28 N m peak, Kt 0.038 N m/A, 2.13 A rated, 7.4 A peak, 1.53 Ohm,
# 3060 rpm no load, 1990 rpm rated, 7 pole pairs, rotor inertia 24.2 g cm2, 41 g (without encoder). Geometry from the
# CubeMars 2D drawing "GL30 with encoder": 34.5 dia x 28.2; rotor face 4 x M3 x 2.5 deep on PCD 20 and a 6 mm through
# bore; base (encoder) face 3 x M3 x 3.5 deep on PCD 20 and the lead exit near the rim. ASSUMED: the rotor can's
# length (12.9: the drawing's split line 15.3 from the base), the hole angles read off the drawing, the lead exit's
# size and position, and the mass with the encoder (50 g).
# Joint frame: axis +Z, rotor face at z = 0, body toward -Z, base face at z = -28.2.
GL30 = {
    "rated_Nm": 0.08, "stall_Nm": 0.28, "kt": 0.038, "A_rated": 2.13, "A_peak": 7.4, "ohm": 1.53, "v_rated": 12.0,
    "noload_rpm": 3060.0, "rated_rpm": 1990.0, "speed_dps": 1990.0 * 6.0, "mass_g": 50.0, "rotor_gcm2": 24.2,
    "od": 34.5, "length": 28.2, "rotor_len": 12.9, "bore": 6.0, "chamfer": 0.8,
    "rotor_pcd": 20.0, "rotor_n": 4, "rotor_ang0": 0.0, "rotor_depth": 2.5,
    "base_pcd": 20.0, "base_n": 3, "base_ang0": 100.0, "base_depth": 3.5,
    "lead": (0.0, -14.5, 7.0, 3.0),     # ASSUMED lead exit on the base face: x, y, along x, along y (leads go -Z)
}


def _gl30_pieces(part: str, lead: bool):
    g = GL30
    r, br = g["od"] / 2, g["bore"] / 2
    if part == "rotor":
        L, ch = g["rotor_len"], g["chamfer"]
        zm = -L / 2
        body = revolve_profile([(br, -L), (r - 0.5, -L), (r, -L + 0.5), (r, zm - 0.3), (r - 0.25, zm - 0.3),
                                (r - 0.25, zm + 0.3), (r, zm + 0.3), (r, -ch), (r - ch, 0), (13.2, 0), (13.2, -0.3),
                                (12.5, -0.3), (12.5, 0), (br + 0.4, 0), (br, -0.4)])
        body -= [Pos(g["rotor_pcd"] / 2 * math.cos(a), g["rotor_pcd"] / 2 * math.sin(a), -g["rotor_depth"]) *
                 Cylinder(1.25, g["rotor_depth"] + 0.1, align=C_MIN)                   # M3 tap drill 2.5
                 for a in (math.radians(g["rotor_ang0"] + 360.0 * k / g["rotor_n"]) for k in range(g["rotor_n"]))]
        return [(body, C_BLACK)]
    L = g["length"] - g["rotor_len"] - 0.3
    rs, zb, zt, ch = r - 0.3, -g["length"], -g["length"] + L, g["chamfer"]   # (the base's chamfer as the can's)
    zm = (zb + zt) / 2
    body = revolve_profile([(br, zb), (5.5, zb), (5.5, zb + 0.3), (6.1, zb + 0.3), (6.1, zb), (rs - ch, zb),
                            (rs, zb + ch), (rs, zm - 0.3), (rs - 0.25, zm - 0.3), (rs - 0.25, zm + 0.3), (rs, zm + 0.3),
                            (rs, zt - 0.3), (rs - 0.3, zt), (br, zt)])
    body -= [Pos(g["base_pcd"] / 2 * math.cos(a), g["base_pcd"] / 2 * math.sin(a), zb - 0.1) *
             Cylinder(1.25, g["base_depth"] + 0.1, align=C_MIN)
             for a in (math.radians(g["base_ang0"] + 360.0 * k / g["base_n"]) for k in range(g["base_n"]))]
    out = [(body, C_ALU)]
    if lead:                                                                   # the encoder's JST-SH lead socket
        x, y, lx, ly = g["lead"]
        plug = Pos(x, y + ly / 2 - 0.5, zb - 4.0) * Box(lx, ly, 4.2, align=C_MIN)
        plug -= [Pos(x + lx * f, y + ly / 2 + 1.0, zb - 4.1) * Box(1.0, 1.2, 2.0, align=C_MIN) for f in (0.2, 0.45, 0.7)]
        out.append((plug, C_JST))
    return out


def gl30(part: str = "stator", lead: bool = True) -> Compound:
    """CubeMars GL30 with encoder in its joint frame (see GL30). ``part``: "stator" (base, encoder and the fixed
    core: bolt it down by the 3 base holes; aluminium, the encoder's white lead socket) or "rotor" (the black turning
    can with its 4 tapped holes and the 6 mm bore: what it drives bolts to the rotor face at z = 0). The two never
    touch (0.3 mm air gap at the split). A Compound of coloured solids."""
    return _assembled(_bought_pieces(("gl30", part, bool(lead) and part != "rotor"), lambda: _gl30_pieces(part, lead)))


def gl30_holes(which: str = "base"):
    """(x, y) of the GL30's M3 holes in its joint frame: "base" (3 on PCD 20, the stator mount) or "rotor" (4 on PCD 20)"""
    g = GL30
    pcd, n, a0 = ((g["base_pcd"], g["base_n"], g["base_ang0"]) if which == "base" else
                  (g["rotor_pcd"], g["rotor_n"], g["rotor_ang0"]))
    return [(pcd / 2 * math.cos(math.radians(a0 + 360.0 * k / n)), pcd / 2 * math.sin(math.radians(a0 + 360.0 * k / n)))
            for k in range(n)]


# ---- quasi-direct-drive actuators (BLDC + planetary + FOC driver in one can) -----------------------------------------
# Drawn from the makers' datasheets and 2D drawings (no vendor STEP in the repo). One spec dict per model, all in QDD
# by the maker's code; qdd_actuator(spec) draws it, qdd_holes(spec, which) gives its hole positions. Joint frame as
# the AK60 and the servos: output axis +Z, the output flange face at z = 0, the body toward -Z.
# Ratings (what ACTUATORS sizes a joint with): "stall_Nm" is the maker's PEAK torque (checked against load x safety),
# "rated_Nm" the continuous torque, "speed_dps" the no-load output speed at the rated voltage, "rated_rpm" the speed
# at rated torque, "mass_g", "v_rated", "A_rated", "A_peak", "kt" (output, N m/A, after the gear), "ratio".
# Geometry (mm): "od" and "length" (flange face to rear); "steps" [(r, h), ...] the turning output flange from the
# housing front face up to z = 0 (the first the widest); "bore" a centre hole in the output (dia, depth; 0 = none);
# "out_*" its bolt circle (n holes, PCD, first hole angle, drill dia, depth); "housing_*" the mounting holes
# ("housing_faces": which faces carry them, "housing_depth": (front, rear); "housing_rear": (PCD, n, angle, drill,
# depth) where the rear face's circle differs); "front_r" / "front_len" a narrower front section under the flange,
# "rear_r" / "rear_len" a narrower rear (driver) section: the holes of a circle outside either sit on the can's
# own face (qdd_mount_face); "lead": ("radial", z, dia, angle_deg) a gland out of the side at that height and angle, or
# ("rear", x, y, w, h) a connector block on the rear face; "colors": {"housing", "flange", "lead"} as "#rrggbb".
# Every number marked ASSUMED in a spec's comment is not on the drawing (the exit position, the colour, a depth).
# Each child solid of the Compound carries its colour (pbr_render and the SolidCraft catalogue read it).

AK70_10 = {   # CubeMars AK70-10 KV100. Datasheet https://www.cubemars.com/goods-1031-AK70-10.html and the 2D drawing
    # https://www.cubemars.com/data/cms/202602/ak70-10-robotic-actuator-2d-drawing.pdf (read 2026-12-05).
    # Mass: 621 g on the product page, 521 g in the Jan-2025 catalogue; the heavier is kept. Speeds at 48 V.
    "code": "AK70-10", "maker": "CubeMars", "ratio": 10.0, "v_rated": 48.0,
    "stall_Nm": 24.8, "rated_Nm": 8.3, "speed_dps": 480 * 6.0, "rated_rpm": 310.0, "noload_rpm": 480.0,
    "A_rated": 7.2, "A_peak": 23.2, "kt": 0.123 * 10.0, "mass_g": 621.0,
    "od": 89.0, "length": 50.25, "steps": [(38.5, 0.5), (15.0, 5.5)],          # d77 x 0.5 lip, d30 boss 6 proud
    "bore": (20.0, 2.0),                                                       # d20 H7 recess 2 deep
    "out_n": 6, "out_pcd": 25.0, "out_ang0": 0.0, "out_d": 2.5, "out_depth": 7.0,      # 6-M3 x 7 (+ 2 x d3 dowels)
    "housing_n": 8, "housing_pcd": 83.0, "housing_ang0": 22.5, "housing_d": 2.5,       # 8-M3: front x 10, rear x 3.5
    "housing_faces": ("front", "rear"), "housing_depth": (10.0, 3.5),
    "rear_r": 35.5, "rear_len": 11.2,                                          # d71 driver section
    "lead": ("rear", 0.0, -24.0, 14.0, 4.0),       # ASSUMED: the connector window the drawing shows in the rear
    "colors": {"housing": "#2b2d30", "flange": "#b9bec5", "lead": "#1d1e21"},   # section's edge; colour from photos
}

AK80_9 = {    # CubeMars AK80-9 V3.0 KV100. Datasheet https://www.cubemars.com/goods-1195-AK80-9+V30.html and the 2D
    # drawing https://www.cubemars.com/data/cms/202602/ak80-9-v3-0-robotic-actuator-2d-drawing.pdf (read 2026-12-05;
    # the V2 catalogue drawing has the same dimensions). 48 V. Hole depths are not on the drawing: ASSUMED.
    "code": "AK80-9", "maker": "CubeMars", "ratio": 9.0, "v_rated": 48.0,
    "stall_Nm": 22.0, "rated_Nm": 9.0, "speed_dps": 570 * 6.0, "rated_rpm": 390.0, "noload_rpm": 570.0,
    "A_rated": 12.0, "A_peak": 28.0, "kt": 0.095 * 9.0, "mass_g": 490.0,
    "od": 98.0, "length": 38.5, "steps": [(24.0, 3.0), (18.5, 1.3)],           # d48 x 3, d37 x 1.3 proud
    "bore": (16.0, 4.3),                                                       # ASSUMED dia (shown, not dimensioned)
    "out_n": 6, "out_pcd": 28.0, "out_ang0": 30.0, "out_d": 3.3, "out_depth": 6.0,      # 6-M4 (+ d3 x 3 dowel)
    "housing_n": 8, "housing_pcd": 85.0, "housing_ang0": 22.5, "housing_d": 2.5,       # 8-M3 front and rear
    "housing_faces": ("front", "rear"), "housing_depth": (6.0, 3.5),
    "rear_r": 35.5, "rear_len": 11.0,                                          # d71 driver section
    "lead": ("rear", 0.0, -24.0, 14.0, 4.0),       # ASSUMED: XT30 2+2 (power + CAN FD) and the UART CJT in the
    "colors": {"housing": "#2b2d30", "flange": "#b9bec5", "lead": "#1d1e21"},   # rear window at the bottom
}

AK10_9 = {    # CubeMars AK10-9 V2.0 KV60. Datasheet https://www.cubemars.com/goods-1141-AK10-9+V20.html and the 2D
    # drawing https://www.cubemars.com/data/cms/202602/ak10-9-v2-0-robotic-actuator-2d-drawing.pdf (read 2026-12-05).
    # 48 V (24 V: 160 rpm no load, 109 rpm rated). Output encoder 15-bit + rotor 14-bit.
    "code": "AK10-9", "maker": "CubeMars", "ratio": 9.0, "v_rated": 48.0,
    "stall_Nm": 48.0, "rated_Nm": 18.0, "speed_dps": 320 * 6.0, "rated_rpm": 228.0, "noload_rpm": 320.0,
    "A_rated": 10.6, "A_peak": 29.8, "kt": 0.198 * 9.0, "mass_g": 960.0,
    "od": 98.0, "length": 61.7, "front_r": 41.0, "front_len": 4.0,            # d82 front section (10.2 - 4.2 - 2)
    "steps": [(27.5, 4.2), (15.0, 2.0)],                                       # d55 x 4.2, d30 x 2 proud
    "bore": (18.0, 5.0),                                                       # d18 H7 recess 5 deep
    "out_n": 6, "out_pcd": 24.0, "out_ang0": 30.0, "out_d": 3.3, "out_depth": 7.0,      # 6-M4 x 7 (+ 2 x d3 dowels)
    "housing_n": 6, "housing_pcd": 90.0, "housing_ang0": 45.0, "housing_d": 3.3,       # 6-M4: front x 7, rear x 4
    "housing_faces": ("front", "rear"), "housing_depth": (7.0, 4.0),
    "rear_r": 35.5, "rear_len": 11.2,                                          # d71 driver section, finned rear
    "lead": ("radial", -61.7 + 5.6, 7.0, -15.0),   # the three connectors on the driver section's side, 15 deg below
    "colors": {"housing": "#2b2d30", "flange": "#b9bec5", "lead": "#1d1e21"},   # the bolt axis (the drawing's rear view)
}

GO_M8010_6 = {   # Unitree GO-M8010-6. Spec table https://unitree.com/go1/motor and the installation drawing
    # GO-M8010-6_instalation_drawing.PDF (Unitree, 2022-04-20, hosted by the reseller
    # https://aifitlab.com/products/unitree-go-m8010-6-motor; read 2026-12-05). The maker gives one torque (23.7 N m
    # "maximum", at 40 A) and one speed (30 rad/s at 24 V): the continuous torque is ASSUMED at a third of it. 6.33:1
    # planetary, 15-bit rotor encoder, RS-485, XT30 2+2 on the rear face.
    "code": "GO-M8010-6", "maker": "Unitree", "ratio": 6.33, "v_rated": 24.0,
    "stall_Nm": 23.7, "rated_Nm": 8.0, "speed_dps": 286 * 6.0, "rated_rpm": 286.0, "noload_rpm": 286.0,
    "A_rated": 13.0, "A_peak": 40.0, "kt": 0.639, "mass_g": 530.0,         # A_rated ASSUMED (rated_Nm / kt)
    "od": 96.5, "length": 42.3, "steps": [(29.5, 5.0), (17.25, 1.6)],       # ASSUMED round at the ears' d96.5
    "bore": (0.0, 0.0),                                                     # (92.5 across the flats); d59 flange
    "out_n": 6, "out_pcd": 24.0, "out_ang0": 0.0, "out_d": 3.3, "out_depth": 6.0,    # 6.6 proud, d34.5 inner boss
    "housing_n": 8, "housing_pcd": 89.0, "housing_ang0": 0.0, "housing_d": 2.9,     # 6-M4 (PCD and depth ASSUMED)
    "housing_faces": ("front", "rear"), "housing_depth": (6.0, 6.0),       # 8 x M3.5 ears: R44.5 front, R42.5
    "housing_rear": (85.0, 8, 0.0, 2.9, 6.0),                               # rear (depths ASSUMED)
    "lead": ("rear", 0.0, -36.0, 16.0, 3.0),       # ASSUMED: the XT30 2+2 pocket at the rear rim
    "colors": {"housing": "#b9bec5", "flange": "#c4c8ce", "lead": "#1d1e21"},   # natural aluminium (maker photos)
}

RMD_X8 = {    # MyActuator RMD-X8 Pro 1:9 V2 (now "X8-25", RMD-X8-P9-25). Parameter sheet and drawing RMD-X8pro-P9 V2
    # (2023-12-27) in https://www.myactuator.com/_files/archives/cab28a_85824a1893de4b058080c363664a1c9f.zip from
    # https://www.myactuator.com/x8-25-details (read 2026-12-05). 48 V, CAN / RS485, 16-bit encoder.
    "code": "RMD-X8", "maker": "MyActuator", "ratio": 9.0, "v_rated": 48.0,
    "stall_Nm": 25.0, "rated_Nm": 10.0, "speed_dps": 254 * 6.0, "rated_rpm": 110.0, "noload_rpm": 254.0,
    "A_rated": 3.2, "A_peak": 8.0, "mass_g": 710.0,
    "od": 98.0, "length": 51.0, "steps": [(30.0, 12.0)],                    # d60 output boss 12 proud
    "bore": (0.0, 0.0),                                                     # (a d42 x 3 recess in the REAR ring)
    "out_n": 3, "out_pcd": 31.0, "out_ang0": 90.0, "out_d": 3.3, "out_depth": 4.0,   # 3 x M4 x 4 (+ 3 x d4 pins on
    "housing_n": 10, "housing_pcd": 84.0, "housing_ang0": 0.0, "housing_d": 3.3,    # PCD 27, M5 x 7 on PCD 28);
    "housing_faces": ("front", "rear"), "housing_depth": (4.0, 5.0),       # 10 x M4: front x 4, rear x 5
    "rear_r": 30.0, "rear_len": 5.0,                                        # d60 rear ring (2.5 + the connector)
    "lead": ("rear", 0.0, -22.0, 12.0, 3.0),       # ASSUMED: the connector pocket in the rear ring; out_ang0 ASSUMED
    "colors": {"housing": "#1f2124", "flange": "#b9bec5", "lead": "#1d1e21"},
}

RMD_X6 = {    # MyActuator RMD-X6 1:8 V3 (now "X6-8", RMD-X6-P8-8). Parameter sheet and drawing X6-8 (2024-03-25) in
    # https://www.myactuator.com/_files/archives/cab28a_dea91bce3ce54bb79854e78cc7f79afc.zip from
    # https://www.myactuator.com/x6-8-details (read 2026-12-05). 48 V, CAN / RS485, 16-bit rotor + 14-bit output
    # encoders, screw-terminal block on the rear face.
    "code": "RMD-X6", "maker": "MyActuator", "ratio": 8.0, "v_rated": 48.0,
    "stall_Nm": 8.0, "rated_Nm": 4.5, "speed_dps": 368 * 6.0, "rated_rpm": 310.0, "noload_rpm": 368.0,
    "A_rated": 3.6, "A_peak": 7.2, "mass_g": 490.0,
    "od": 79.0, "length": 42.5, "steps": [(30.0, 12.0)],                    # d60 output boss 12 proud; 30 can;
    "bore": (0.0, 0.0),                                                     # d56 x 0.5 rear ring + 2 of terminals
    "out_n": 6, "out_pcd": 23.0, "out_ang0": 30.0, "out_d": 3.3, "out_depth": 8.0,   # 6 x M4 x 8 (+ 2 x d3 H7 pins)
    "housing_n": 6, "housing_pcd": 66.0, "housing_ang0": 30.0, "housing_d": 3.3,    # front 6 x M4 x 4
    "housing_faces": ("front", "rear"), "housing_depth": (4.0, 4.0),
    "housing_rear": (72.0, 6, 30.0, 2.5, 4.0),                              # rear 6 x M3 x 4 on PCD 72
    "rear_r": 28.0, "rear_len": 0.5,
    "lead": ("rear", 22.0, 0.0, 10.0, 2.0),        # the terminal block at the rear rim (+X in the drawing's rear view)
    "colors": {"housing": "#1f2124", "flange": "#b9bec5", "lead": "#1d1e21"},
}

GIM8108_8 = {   # Steadywin GIM8108-8 with the GDS68 48 V driver. Spec table https://www.steadywin.cn/en/h-pd-133.html
    # and the drawing "GIM8108-8 installation dimensions V1.0 2025.7.18" linked there (read 2026-12-05). 8:1
    # planetary, 16-bit encoder + output encoder, CAN, 396 g with the driver. Speeds: 110 rpm nominal, 320 max.
    "code": "GIM8108-8", "maker": "Steadywin", "ratio": 8.0, "v_rated": 48.0,
    "stall_Nm": 22.0, "rated_Nm": 7.5, "speed_dps": 320 * 6.0, "rated_rpm": 110.0, "noload_rpm": 320.0,
    "A_rated": 7.0, "A_peak": 22.0, "kt": 1.0, "mass_g": 396.0,
    "od": 97.0, "length": 40.5, "steps": [(30.0, 2.8), (25.0, 2.0)],       # ASSUMED round at the ears' d97 (the can
    "bore": (0.0, 0.0),                                                     # is d92); d60 face + d50 spigot 2 proud
    "out_n": 6, "out_pcd": 25.0, "out_ang0": 30.0, "out_d": 2.5, "out_depth": 5.0,   # 6 x M3 x 5 (+ 3 x d4 pins
    "housing_n": 8, "housing_pcd": 92.0, "housing_ang0": 22.5, "housing_d": 2.5,    # on PCD 20.4); 8 x M3 x 6 on
    "housing_faces": ("front", "rear"), "housing_depth": (6.0, 6.0),       # PCD 92, front and rear (the ears)
    "rear_r": 28.5, "rear_len": 11.0,                                       # d57 driver cap
    "lead": ("radial", -40.5 + 5.5, 6.0, 0.0),     # ASSUMED angle: the three leads leave the driver cap's side
    "colors": {"housing": "#1f2124", "flange": "#b9bec5", "lead": "#1d1e21"},
}

QDD = {s["code"]: s for s in (AK60_6, AK70_10, AK80_9, AK10_9, GO_M8010_6, RMD_X8, RMD_X6, GIM8108_8)}


# ---- drawn bought parts as the product ------------------------------------------------------------------------------
# A bought part in a professional render reads as the maker's product: the can's machined grooves or cooling fins, the
# output flange's chamfers and centre boss, the driver section's rear cap with its cover screws, the connector housings
# (XT30, JST, screw terminals), the label, every edge broken, and each solid in its real colour (black anodised can,
# silver flange, yellow XT30, copper windings). The catalogue numbers (envelope, holes, frames) stay the drawing's:
# these features all lie inside that envelope. The colours and cosmetic features come from the makers' product photos
# and are ASSUMED where no drawing gives them. A part's coloured solids are drawn once per process and kept on disk
# (incr_cache "bought", keyed on pcad.py's source), so a part costs milliseconds after its first build.

_LOOK_V = 1
C_STEEL, C_ALU, C_BLACK, C_BRASS, C_COPPER = "#c9ccd0", "#b9bec5", "#232427", "#b8913f", "#b87333"
C_XT30, C_JST, C_LABEL, C_TERMINAL = "#e3ad1e", "#efede4", "#d7d8d4", "#2f8a52"


def _paint(shape, colour):
    """one child of a coloured bought part: the shape's solids as a Solid (or a Compound of them) in ``colour``"""
    sol = shape.solids()
    out = Solid(sol[0].wrapped) if len(sol) == 1 else Compound(children=[Solid(q.wrapped) for q in sol])
    out.color = _bd_color(colour)
    return out


def _bought_pieces(key, build):
    """the coloured children of a drawn bought part: ``build()`` -> [(shape, "#rrggbb"), ...], drawn once per process
    (pcad's _OFFICIAL_CACHE) and kept in the incremental disk cache, so a fresh process reads them in milliseconds"""
    k = ("bought", _LOOK_V) + tuple(key)
    got = _OFFICIAL_CACHE.get(k)
    if got is not None:
        return got
    ic, dk = None, None
    try:
        import incr_cache as ic
        if ic.enabled():
            dk = ic.digest("bought", repr(k))
            cols = ic.get_json("bought", dk)
            if cols:
                from OCP.TopAbs import TopAbs_SOLID
                kids = []
                for i, col in enumerate(cols):
                    w = ic.get_shape("bought", f"{dk}{i:02d}")
                    if w is None:
                        kids = None
                        break
                    s_ = Solid(w) if w.ShapeType() == TopAbs_SOLID else Compound(w)
                    s_.color = _bd_color(col)
                    kids.append(s_)
                if kids:
                    _OFFICIAL_CACHE[k] = kids
                    return kids
    except Exception:                                    # noqa: BLE001  (no disk cache: drawn here)
        dk = None
    kids = [_paint(s_, c) for s_, c in build() if s_ is not None]
    _OFFICIAL_CACHE[k] = kids
    if dk is not None:
        try:
            for i, kid in enumerate(kids):
                ic.put_shape("bought", f"{dk}{i:02d}", kid.wrapped, type(kid).__name__)
            ic.put_json("bought", dk, ["#%02x%02x%02x" % tuple(int(round(255 * v)) for v in tuple(kid.color)[:3])
                                       for kid in kids])
        except Exception:                                # noqa: BLE001
            pass
    return kids


def _assembled(kids, label=None) -> Compound:
    """a coloured bought part handed out: fresh wrappers round the cached children (colours kept)"""
    out = Compound(children=[_fresh(k) for k in kids])
    if label:
        out.label = label
    return out


def solid_colors(shape):
    """[(placed solid, (r, g, b) 0..1 or None), ...] of a part, in ``shape.solids()`` order, when the part carries its
    own colours (a drawn bought part: pcad's QDD actuators, NEMA 17, FPV motors ...; a catalogue board's model), else
    None. Each solid takes the colour of the innermost coloured node above it (a child's colour wins over its
    parent's). A Compound's solids come in its children's depth-first order, which a placement (a deep copy) keeps:
    they are paired by that order, else matched by geometry (TShape)."""
    leaves = []                                          # [(leaf shape, rgb or None)], depth first

    def walk(node, inherited, depth=0):
        c = getattr(node, "color", None)
        rgb = tuple(float(v) for v in tuple(c)[:3]) if c is not None else inherited
        kids = list(getattr(node, "children", ()) or ())
        if kids and depth < 8:
            for ch in kids:
                walk(ch, rgb, depth + 1)
        else:
            leaves.append((node, rgb))

    try:
        walk(shape, None)
        if not any(c is not None for _, c in leaves):
            return None
        solids = shape.solids()
        per = [(so, c) for leaf, c in leaves for so in leaf.solids()]
        if len(per) == len(solids):
            out = [(so, c) for so, (_, c) in zip(solids, per)]
        else:
            out = [(so, next((c for w, c in per if c is not None and w.wrapped.IsPartner(so.wrapped)), None))
                   for so in solids]
    except Exception:                                    # noqa: BLE001
        return None
    return out if any(c is not None for _, c in out) else None


def _sector(r0, r1, z0, z1, at_deg, span_deg) -> Part:
    """an annular sector (r0..r1, z0..z1) centred on the angle ``at_deg``: a label's recess on a round can"""
    return Rot(0, 0, at_deg - span_deg / 2) * revolve_profile([(r0, z0), (r1, z0), (r1, z1), (r0, z1)], span_deg)


def _socket_screws(spots, z_face, d_head=3.4, h_head=1.15):
    """socket-head cover screws sunk flush in counterbores of a face at z_face that looks toward -Z (a rear cap):
    one Compound, the heads 0.15 inside the face, a hex socket in each"""
    if not spots:
        return None
    head = Cylinder(d_head / 2, h_head, align=C_MIN) - Pos(0, 0, -0.05) * extrude(RegularPolygon(d_head * 0.26, 6),
                                                                                 h_head * 0.7)
    return Compound(children=[Pos(x, y, z_face + 0.15) * head for x, y in spots])


QDD_LOOK = {   # per model, from the makers' product photos (ASSUMED: no drawing dimensions these): the can's side
    # grooves ("groove", at) and cooling fins ("fins", from, to, pitch, depth, width) as fractions of the can's side
    # from the rear, the label's band (from, to) on the +Y side, the rear connector ("xt30_jst": an XT30 2+2 for power
    # and CAN with a JST-GH beside it; "xt30"; "terminal": a screw-terminal block), flats between the ears (AF, n, deg)
    "AK60-6": {"side": [("fins", 0.0, 0.55, 2.0, 1.0, 1.0)], "label": (0.64, 0.92)},
    "AK70-10": {"side": [("groove", 0.12), ("groove", 0.88)], "label": (0.25, 0.75), "plug": "xt30_jst"},
    "AK80-9": {"side": [("groove", 0.14), ("groove", 0.86)], "label": (0.28, 0.72), "plug": "xt30_jst"},
    "AK10-9": {"side": [("fins", 0.0, 0.5, 2.0, 1.0, 1.0), ("groove", 0.9)], "label": (0.56, 0.82)},
    "GO-M8010-6": {"side": [("groove", 0.2), ("groove", 0.8)], "plug": "xt30", "flats": (92.5, 8, 22.5)},
    "RMD-X8": {"side": [("fins", 0.06, 0.6, 2.2, 0.9, 1.1), ("groove", 0.9)], "label": (0.65, 0.85),
               "plug": "xt30_jst"},
    "RMD-X6": {"side": [("fins", 0.06, 0.55, 2.2, 0.8, 1.1), ("groove", 0.9)], "label": (0.62, 0.86),
               "plug": "terminal"},
    "GIM8108-8": {"side": [("groove", 0.14), ("groove", 0.86)], "label": (0.28, 0.72)},
}


def _qdd_pieces(s: dict, lead: bool, look: dict):
    """[(shape, colour)] of a QDD actuator from its spec (see QDD): the housing (black anodised can, side grooves or
    fins, a label recess, the front face's ring line, the rear cap's cover ring and screws), the output flange
    (chamfered steps, centre boss or bore, bolt circle), the label, the cover screws and the connector(s)"""
    r, L = s["od"] / 2, s["length"]
    top = -sum(h for _, h in s["steps"])                                   # the housing's front face
    front_r, front_len = s.get("front_r", 0.0), s.get("front_len", 0.0)
    rear_r, rear_len = s.get("rear_r", 0.0), s.get("rear_len", 0.0)
    can_front, can_rear = top - front_len, -L + rear_len
    ch = 0.8                                                               # the can's edge chamfer
    rc = 0.32 * (rear_r or r)                                              # the rear cap's cover ring line
    prof = [(0, -L), (rc, -L), (rc, -L + 0.4), (rc + 0.7, -L + 0.4), (rc + 0.7, -L)]
    if rear_r:
        e = min(0.6, rear_len * 0.4)
        prof += [(rear_r - e, -L), (rear_r, -L + e), (rear_r, can_rear), (r - ch, can_rear), (r, can_rear + ch)]
    else:
        prof += [(r - ch, -L), (r, -L + ch)]
    z0, z1 = can_rear + ch + 0.3, can_front - ch - 0.3                     # the can's side between its chamfers
    cuts = []
    for it in look.get("side", ()):
        if it[0] == "groove":
            zc = z0 + (z1 - z0) * it[1]
            cuts.append((zc - 0.35, zc + 0.35, 0.4))
        else:
            _, f0, f1, pitch, depth, width = it
            a, b = z0 + (z1 - z0) * f0, z0 + (z1 - z0) * f1
            n = int((b - a) // pitch)
            off = a + ((b - a) - n * pitch) / 2
            cuts += [(off + (i + 0.5) * pitch - width / 2, off + (i + 0.5) * pitch + width / 2, depth) for i in range(n)]
    for a, b, d in sorted(cuts):
        prof += [(r, a), (r - d, a), (r - d, b), (r, b)]
    prof += [(r, can_front - ch), (r - ch, can_front)]
    if front_r:
        e = min(0.5, front_len * 0.4)
        prof += [(front_r, can_front), (front_r, top - e), (front_r - e, top)]
        face_out = front_r - e
    else:
        face_out = r - ch
    hr, hd = s["housing_pcd"] / 2, s["housing_d"] / 2                      # a ring line on the front face, between
    lo = s["steps"][0][0] + 0.6                                            # the flange and the bolt circle
    hi = (hr - hd - 0.6) if hr < face_out else face_out - 0.6
    if hi - lo >= 1.4:
        g = (lo + hi) / 2
        prof += [(g + 0.35, top), (g + 0.35, top - 0.35), (g - 0.35, top - 0.35), (g - 0.35, top)]
    prof += [(0, top)]
    housing = revolve_profile(prof)
    cut = []
    if look.get("flats"):                                                  # flats between the mounting ears
        af, n, a0 = look["flats"]
        cut += [Rot(0, 0, a0 + 360.0 * k / n) * Pos(af / 2 + 10.0, 0, -L / 2) * Box(20.0, 4 * r, 3 * L)
                for k in range(n)]
    bd_, bdep = s.get("bore") or (0.0, 0.0)
    if bd_ and bdep > -top:
        cut.append(Pos(0, 0, -bdep) * Cylinder(bd_ / 2, bdep + top + 0.1, align=C_MIN))
    if s.get("out_into_housing") and s["out_depth"] > -top:
        cut += [Pos(x, y, -s["out_depth"]) * Cylinder(s["out_d"] / 2, s["out_depth"] + top, align=C_MIN)
                for x, y in qdd_holes(s, "output")]
    depths = s["housing_depth"] if isinstance(s["housing_depth"], (tuple, list)) else (s["housing_depth"],) * 2
    rear_holes = []
    for face, depth in zip(("front", "rear"), depths):
        if face not in s.get("housing_faces", ("front",)):
            continue
        d = s["housing_d"]
        if face == "rear" and s.get("housing_rear"):
            d, depth = s["housing_rear"][3:]
        z_ = (qdd_mount_face(s, "front") - depth) if face == "front" else (qdd_mount_face(s, "rear") - 0.1)
        for x, y in qdd_holes(s, face):
            cut.append(Pos(x, y, z_) * Cylinder(d / 2, depth + 0.1, align=C_MIN))
            if face == "rear":
                rear_holes.append((x, y))
    ld = s.get("lead")                                                     # the rear cap's cover screws, clear of
    rs, spots = (0.72 * rear_r if rear_r else 0.6 * r), []                 # the connector and the mounting holes
    for k in range(4):
        x, y = rs * math.cos(math.radians(45 + 90 * k)), rs * math.sin(math.radians(45 + 90 * k))
        if ld and ld[0] == "rear" and abs(x - ld[1]) < ld[3] / 2 + 3 and abs(y - ld[2]) < ld[3] / 4 + 3:
            continue
        if any(math.hypot(x - hx, y - hy) < 4.5 for hx, hy in rear_holes):
            continue
        spots.append((x, y))
    cut += [Pos(x, y, -L - 0.1) * Cylinder(2.0, 1.4, align=C_MIN) for x, y in spots]
    label = None
    if look.get("label"):                                                  # the label, in a 0.4 recess on +Y
        f0, f1 = look["label"]
        za, zb = z0 + (z1 - z0) * f0, z0 + (z1 - z0) * f1
        span = min(40.0, math.degrees(26.0 / r))
        cut.append(_sector(r - 0.4, r + 1.0, za, zb, 90.0, span))
        label = _sector(r - 0.4, r - 0.1, za + 0.3, zb - 0.3, 90.0, span - math.degrees(0.6 / r))
    housing -= cut
    fprof, z = [], top                                                     # the output flange: chamfered steps
    for sr, sh in s["steps"]:
        c = min(0.5, sh * 0.35)
        fprof += [(sr, z), (sr, z + sh - c), (sr - c, z + sh)]
        z += sh
    last = s["steps"][-1][0]
    if bd_ and bdep >= -top - 1e-9:                                        # bored through the flange: an annulus
        ri = bd_ / 2
        fprof = [(ri, top)] + fprof + [(ri + 0.4, 0.0), (ri, -0.4)]
    elif bd_:                                                              # a bore recess, its edge chamfered
        fprof = [(0, top)] + fprof + [(bd_ / 2 + 0.4, 0.0), (bd_ / 2, -0.4), (bd_ / 2, -bdep), (0, -bdep)]
    else:                                                                  # a centre boss: a ring line round it
        rb = s["out_pcd"] / 2 - s["out_d"] / 2 - 2.0
        fprof = [(0, top)] + fprof
        if rb >= 4.0 and rb + 0.6 < last - 0.6:
            fprof += [(rb + 0.6, 0.0), (rb + 0.6, -0.5), (rb, -0.5), (rb, 0.0)]
        fprof += [(0, 0.0)]
    flange = revolve_profile(fprof)
    flange -= [Pos(x, y, -s["out_depth"]) * Cylinder(s["out_d"] / 2, s["out_depth"] + 0.1, align=C_MIN)
               for x, y in qdd_holes(s, "output")]
    col = s["colors"]
    pieces = [(housing, col["housing"]), (flange, col["flange"]), (_socket_screws(spots, -L), C_STEEL)]
    if label is not None:
        pieces.append((label, C_LABEL))
    if lead and ld:
        pieces += _qdd_lead(ld, r, rear_r, can_rear, L, col.get("lead", "#1d1e21"), look)
    return pieces


def _qdd_lead(ld, r, rear_r, can_rear, L, colour, look):
    """[(shape, colour)] of a QDD actuator's connector: ("radial", z, dia, deg[, r0, r1]) a cable gland out of the side
    (hex nut, then the rounded strain relief), ("rear", x, y, w, h) the connector(s) in a w x w/2 x h block on the rear
    face, by QDD_LOOK's "plug": an XT30 2+2 (D-shaped nylon, two power sockets, two signal pins) with a JST-GH beside
    it, or a screw-terminal block (three screws, the wire entries)"""
    if ld[0] == "radial":
        lz, d, ang = ld[1], ld[2], ld[3]
        if len(ld) > 4:
            r0, r1 = ld[4], ld[5]
        else:
            r_at = rear_r if (rear_r and lz < can_rear) else r
            r0, r1 = r_at - 1.0, r_at - 1.0 + 0.75 * d + 1.0
        n = (r1 - r0) * 0.45
        nut = Rot(0, 90, 0) * extrude(RegularPolygon(d / math.sqrt(3), 6), n)
        rr = 0.36 * d
        tail = Pos(0, 0, n) * revolve_profile([(0, 0), (rr, 0), (rr, r1 - r0 - n - 0.6), (rr - 0.6, r1 - r0 - n),
                                               (0, r1 - r0 - n)])
        gland = nut + Rot(0, 90, 0) * tail
        return [(Rot(0, 0, ang) * Pos(r0, 0, lz) * gland, colour)]
    _, x, y, w, h = ld
    kind, zt, dy = look.get("plug", "xt30_jst"), -L, w / 2
    if kind == "terminal":
        blk = Pos(x, y, zt - h / 2) * Box(w, dy, h)
        p = w / 3
        blk -= [Pos(x - w / 2 + p * (i + 0.5), y, zt - h - 0.1) * Cylinder(min(p, dy) * 0.3, h * 0.6 + 0.1, align=C_MIN)
                for i in range(3)]
        blk -= [Pos(x - w / 2 + p * (i + 0.5), y + dy / 2, zt - h * 0.45) * Box(p * 0.5, dy * 0.5, h * 0.35)
                for i in range(3)]
        return [(blk, C_TERMINAL)]
    wx = w * (0.66 if kind == "xt30_jst" else 1.0)
    x0, c = x - w / 2, dy * 0.3
    xt = Pos(x0, y - dy / 2, zt - h) * extrude(Polygon((0, 0), (wx, 0), (wx, dy - c), (wx - c, dy), (c, dy),
                                                       (0, dy - c), align=None), h)
    pr = min(dy * 0.17, wx * 0.1)
    xt -= [Pos(x0 + wx * f, y - dy * 0.05, zt - h - 0.1) * Cylinder(pr, h * 0.6 + 0.1, align=C_MIN) for f in (0.22, 0.48)]
    xt -= [Pos(x0 + wx * f, y - dy * 0.05, zt - h - 0.1) * Box(dy * 0.16, dy * 0.16, h * 0.5 + 0.1, align=C_MIN)
           for f in (0.7, 0.85)]
    out = [(xt, look.get("xt30", C_XT30))]
    if kind == "xt30_jst":
        jx0 = x0 + wx + w * 0.04
        jw = x + w / 2 - jx0
        jst = Pos(jx0 + jw / 2, y, zt - h / 2) * Box(jw, dy * 0.7, h)
        jst -= Pos(jx0 + jw / 2, y, zt - h * 0.75 - 0.05) * Box(jw * 0.7, dy * 0.42, h * 0.5 + 0.1)
        out.append((jst, C_JST))
    return out


def qdd_actuator(spec: dict, lead: bool = True) -> Compound:
    """A QDD actuator from its spec dict (one of QDD, by the maker's code) in its joint frame: a Compound of coloured
    solids, housing and output flange first, then the cover screws, the label and the connector(s) (QDD_LOOK holds
    each model's grooves, fins, label and connector kind). Drawn once per spec and cached (memory and disk)."""
    if spec is AK60_6:                                                         # (its own drawing, from the vendor STEP)
        return ak60_6(lead)
    look = QDD_LOOK.get(spec["code"], {})
    kids = _bought_pieces(("qdd", spec["code"], bool(lead), repr(sorted(spec.items())), repr(look)),
                          lambda: _qdd_pieces(spec, lead, look))
    return _assembled(kids, f"qdd:{spec['code']}")


def _bd_color(c):
    from build123d import Color
    if isinstance(c, str):
        h = c.lstrip("#")
        return Color(*(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)))
    return Color(*c)


def qdd_holes(spec: dict, which: str = "housing"):
    """(x, y) of a QDD actuator's holes in its joint frame: "housing" (the mounting bolt circle on the front face),
    "rear" (the rear face's, where it differs) or "output" (the flange's bolt circle)"""
    if spec is AK60_6:
        return ak60_holes("housing" if which == "rear" else which)
    p = "out" if which == "output" else "housing"
    pcd, n, a0 = spec[f"{p}_pcd"], spec[f"{p}_n"], spec.get(f"{p}_ang0", 0.0)
    if which == "rear" and spec.get("housing_rear"):
        pcd, n, a0 = spec["housing_rear"][:3]
    return [(pcd / 2 * math.cos(math.radians(a0 + 360.0 * k / n)), pcd / 2 * math.sin(math.radians(a0 + 360.0 * k / n)))
            for k in range(n)]


def qdd_mount_face(spec: dict, face: str = "front") -> float:
    """z of the face the "front" / "rear" mounting holes are in: the housing's front face under the output flange
    (the can's own front face when the bolt circle lies outside a narrower front section), or the rear (the can's
    rear face when the circle lies outside a narrower driver section). What a bracket's face sits on."""
    if spec is AK60_6:
        return AK60_6["front_face"] if face == "front" else AK60_6["can_rear"]
    if face == "front":
        top = -sum(h for _, h in spec["steps"])
        narrow = spec.get("front_r", 0.0) and spec["housing_pcd"] / 2 > spec["front_r"]
        return top - (spec.get("front_len", 0.0) if narrow else 0.0)
    pcd = (spec.get("housing_rear") or (spec["housing_pcd"],))[0]
    narrow = spec.get("rear_r", 0.0) and pcd / 2 > spec["rear_r"]
    return -spec["length"] + (spec.get("rear_len", 0.0) if narrow else 0.0)


def ak70_10(lead: bool = True) -> Compound:
    """CubeMars AK70-10 in its joint frame (AK70_10 holds its numbers)"""
    return qdd_actuator(AK70_10, lead)


def ak80_9(lead: bool = True) -> Compound:
    """CubeMars AK80-9 V3.0 in its joint frame (AK80_9)"""
    return qdd_actuator(AK80_9, lead)


def ak10_9(lead: bool = True) -> Compound:
    """CubeMars AK10-9 V2.0 in its joint frame (AK10_9)"""
    return qdd_actuator(AK10_9, lead)


def go_m8010_6(lead: bool = True) -> Compound:
    """Unitree GO-M8010-6 in its joint frame (GO_M8010_6)"""
    return qdd_actuator(GO_M8010_6, lead)


def rmd_x8(lead: bool = True) -> Compound:
    """MyActuator RMD-X8 in its joint frame (RMD_X8)"""
    return qdd_actuator(RMD_X8, lead)


def rmd_x6(lead: bool = True) -> Compound:
    """MyActuator RMD-X6 in its joint frame (RMD_X6)"""
    return qdd_actuator(RMD_X6, lead)


def gim8108_8(lead: bool = True) -> Compound:
    """Steadywin GIM8108-8 in its joint frame (GIM8108_8)"""
    return qdd_actuator(GIM8108_8, lead)

def strap(across: float, up: float, width: float = 15.0, thickness: float = 1.5, r: float = 4.0) -> Part:
    """A hook-and-loop (or elastic) strap drawn tight round what it holds: one closed band in the YZ plane, its inside
    ``across`` (along Y) by ``up`` (along Z) and centred on the origin, ``thickness`` thick outward with its outside
    corners rounded R``r`` as a tensioned band lies, ``width`` wide along X (centred). Place it with Pos / Rot so the
    inside wraps the battery and the deck (a slot each side of the pack: the band passes down through them). Name
    the part *_strap: the assembly check knows it goes on threaded, not by a straight move, and MATERIALS says
    "nylon hook-and-loop". A strap drawn as boxes is a stand-in (the build flags it as a bare box)."""
    from build123d import Plane, Rectangle, RectangleRounded, extrude
    r_out = min(r, (min(across, up) + 2 * thickness) / 2 - 0.01)
    band = Plane.YZ * (RectangleRounded(across + 2 * thickness, up + 2 * thickness, r_out) - Rectangle(across, up))
    return Pos(-width / 2, 0, 0) * extrude(band, width)


def zip_tie(plane, around, width: float = 2.5, thickness: float = 1.0, head=(4.6, 5.6, 4.0), head_at=None) -> Part:
    """A nylon cable tie (2.5 x 100 class by default), drawn tight round a bundle, for wire management.

    ``plane``: a Plane / Location whose local XY plane is the tie's plane (local Z = along the cables).
    ``around``: what the tie encloses, in that plane's (u, v): ("circle", (u, v), r) for each cable or round bar,
    ("rect", (u0, v0), (u1, v1)) for a bar, a tab or the web between two slots (the tie threads through them).
    The band is the convex hull of all of them, ``thickness`` thick outward, ``width`` wide (centred on z = 0);
    its locking head (``head`` = along the band, out, across) sits on the band where it is farthest from the anchors,
    or at ``head_at`` (u, v). Name the part tie_* / ziptie_*: the fastening check counts it as a fastener, so a cable
    it holds to a part is held. Real practice: anchor through a slot pair, a tie mount or round a bar, never round a
    lone cable in mid air."""
    from build123d import Polygon, extrude, offset as _offset, Kind
    pts = []
    for it in around:
        if it[0] == "circle":
            (u, v), r = it[1], it[2] / math.cos(math.pi / 48)          # circumscribed: the band never cuts in
            pts += [(u + r * math.cos(2 * math.pi * k / 48), v + r * math.sin(2 * math.pi * k / 48)) for k in range(48)]
        else:
            (u0, v0), (u1, v1) = it[1], it[2]
            pts += [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    pts = sorted(set((round(a, 6), round(b, 6)) for a, b in pts))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for q in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], q) <= 0:
            hi.pop()
        hi.append(q)
    hull = lo[:-1] + hi[:-1]
    inner = Polygon(*hull, align=None)
    outer = _offset(inner, thickness, kind=Kind.ARC)
    band = Pos(0, 0, -width / 2) * (extrude(outer, width) - Pos(0, 0, -0.1) * extrude(inner, width + 0.2))
    cu = sum(p_[0] for p_ in hull) / len(hull)
    cv = sum(p_[1] for p_ in hull) / len(hull)
    if head_at is None:                                    # opposite the anchors: beside the first cable listed
        c0 = next((it for it in around if it[0] == "circle"), around[0])
        tu, tv = (c0[1] if c0[0] == "circle" else ((c0[1][0] + c0[2][0]) / 2, (c0[1][1] + c0[2][1]) / 2))
    else:
        tu, tv = head_at
    du, dv = tu - cu, tv - cv
    n = math.hypot(du, dv) or 1.0
    du, dv = du / n, dv / n
    far = max(hull, key=lambda q: (q[0] - cu) * du + (q[1] - cv) * dv)       # the band's outermost point that way
    reach = (far[0] - cu) * du + (far[1] - cv) * dv + thickness
    hl, hh, hw = head
    hd = Pos(cu + du * (reach + hh / 2 - 0.05), cv + dv * (reach + hh / 2 - 0.05), 0) * \
        Rot(0, 0, math.degrees(math.atan2(dv, du))) * Box(hh, hl, hw)
    return (plane if isinstance(plane, Location) else Location(plane)) * (band + hd)


def tapered_link(p1, r1: float, p2, r2: float, thickness: float, z0: float = 0.0) -> Part:
    """Link plate: the convex hull of two circles (centre p1 radius r1, centre p2 radius r2) in the XY
    plane, extruded from z0 by ``thickness``. The classic printed-arm link / fork-arm outline."""
    (x1, y1), (x2, y2) = p1, p2
    dx, dy = x2 - x1, y2 - y1
    d = math.hypot(dx, dy)
    body = Pos(x1, y1, z0) * Cylinder(r1, thickness, align=C_MIN) + Pos(x2, y2, z0) * Cylinder(r2, thickness, align=C_MIN)
    if d > abs(r1 - r2) + 1e-6:
        ux, uy = dx / d, dy / d
        a = math.acos((r1 - r2) / d)                      # external tangent angle from the centre line
        base = math.atan2(uy, ux)
        pts = []
        for sgn in (1, -1):
            t = base + sgn * a
            pts.append((x1 + r1 * math.cos(t), y1 + r1 * math.sin(t)))
            pts.append((x2 + r2 * math.cos(t), y2 + r2 * math.sin(t)))
        quad = [pts[0], pts[1], pts[3], pts[2]]
        body = body + Pos(0, 0, z0) * extrude(make_face(Polyline(*quad, close=True)), thickness)
    return body


def sts3215_fork(reach: float = 30.0, arm_t: float = 4.0, pad_r: float = 12.5, bridge_w: float = 14.0,
                 bridge_t: float = 6.0, screw_d: float = 3.2) -> Part:
    """Fork that grips an STS3215 on both sides, in the servo's joint frame (see sts3215()):
    a horn pad (4 x M3 on the horn pattern, self-tapping into the horn's 2.5 mm holes as on the SO-101; hub
    clearance) on the output side and an idler pad screwed to the passive horn (4 x M3 on the same pattern, 0.2 mm
    clamp gap), joined by a bridge post at ``reach`` along +X whose outer face is flat at x = reach + bridge_t / 2. The arms clear the connector pins (r >= 13.1 at
    z -38.1) and the case, so the fork can swing about the axis; keep ``reach`` beyond the swept radius of
    whatever holds the servo (about 26 mm for sts3215_holder()). Fuse the bridge side to the next link.
    Range: about +-95 deg from the bridge pointing straight out of the holder; past that the idler arm meets the bus
    plug (found on a 4-DOF desk arm, Nov 20): give the JOINT that range, or route the plug the other way."""
    MZ = STS3215["mount_z"]
    pf = STS3215["passive_face"]
    horn_z0, idl_top = MZ, pf - 0.2            # horn pad on the mounting plane; idler pad 0.2 below the passive horn so its screws clamp
    idl_arm_top = -38.1 - 0.5                  # arm stays below the connector pins
    pad_t = idl_top - (idl_arm_top - arm_t)    # idler pad reaches down flush with its arm's outer face: no double step
    horn = tapered_link((0, 0), pad_r, (reach, 0), bridge_w / 2, arm_t, z0=horn_z0)
    horn -= Pos(0, 0, horn_z0 - 1) * Cylinder(STS3215["hub_d"] / 2 + 0.6, arm_t + 2, align=C_MIN)
    for x, y in STS3215["horn_holes"]:
        horn -= Pos(x, y, horn_z0 - 1) * Cylinder(screw_d / 2, arm_t + 2, align=C_MIN)
    outer_rim = [e for e in horn.edges() if abs(e.center().Z - (horn_z0 + arm_t)) < 1e-3 and e.length > 22]
    horn = safe_fillet(horn, outer_rim, 1.2)                                  # rounded outer face (not the holes)
    idler = Pos(0, 0, idl_top - pad_t) * Cylinder(min(pad_r, 10.4), pad_t, align=C_MIN)   # passive horn is r 10
    idler += tapered_link((0, 0), min(pad_r, 10.4), (reach, 0), bridge_w / 2, arm_t, z0=idl_arm_top - arm_t)   # clears the bus plug
    idler -= Pos(0, 0, idl_top - 0.8) * Cylinder(3.5, 1.0, align=C_MIN)         # passive-horn hub clearance
    for x, y in STS3215["horn_holes"]:                                            # 4 x M3 into the passive horn too
        idler -= Pos(x, y, idl_arm_top - arm_t - 1) * Cylinder(screw_d / 2, idl_top - idl_arm_top + arm_t + 2, align=C_MIN)
    z0, z1 = idl_arm_top - arm_t, horn_z0 + arm_t
    bridge = Pos(reach, 0, z0) * Cylinder(bridge_w / 2, z1 - z0, align=C_MIN)     # round post matching the arm ends
    fork = horn + idler + bridge
    # flat outer face at reach + bridge_t / 2 (fuse the next link there); nothing sticks out beyond it
    return fork & Pos(reach + bridge_t / 2 - 500, 0, 0) * Box(1000, 1000, 1000)


def sts3215_holder(wall: float = 3.0, clearance: float = 0.2, back: float = 3.0, screw_plate: bool = False,
                   lips: bool = True, horn_tab: bool = False, edge_r: float = 0.0, cable_exit: bool = False) -> Part:
    """U-channel that holds an STS3215 body, in the servo's joint frame: side walls on +-Y and a back wall at
    the -X end, spanning only the case height (z -34.6..-2.5) so an sts3215_fork() can swing over both ends.
    Open at +X: the servo slides in along -X. Attach the link to the back face at x = -35.2 - clearance - back.
    Swept radius of the holder about the joint axis is about 25 mm on the +X side. ``lips`` (default) are 1.8 mm
    ledges over the case top at |y| >= 11 (outside the horn disc) so the servo cannot lift out; close the open end
    with sts3215_holder_cap() (2 x M2) so it cannot slide out either.
    ``screw_plate=True`` adds a 1.6 mm plate under the case's bottom cover (z -36.2..-34.6) that wraps around the
    lower boss and bolts the case with 2 x M2 through the cover screw holes beyond the boss
    (STS3215["cover_screws"], x = -32.8), so the servo cannot slide out; it still clears a swinging fork
    (idler arm below z -38.6: use low-head screws).
    ``cable_exit=True`` cuts a 12 x 6 notch low in the back wall for a cable leaving the case's back end. Off by
    default: the STS3215's bus plug leaves under the case (see sts3215(plug=True)), so the notch served nothing in
    every design the feature audit checked.
    ``edge_r`` rounds the channel's four long outer edges (done on the plain block, so the thin screw plate and lips
    do not limit it; R2 suits the 3 mm walls).
    ``horn_tab=True`` bridges the lips over the case's far (-X) end at the horn side (z -1.5..0.8, x up to -25) and
    screws it to the two horn-end bosses (x -29.0, y +-10.25, 1.5 mm pilots) with 2 x M2 x 6 tapping screws, so the
    case is bolted at both ends with 4 screws, as on the SO-101. The servo still slides in under the tab; a fork
    swinging +-90 deg about +X never passes over the -X end."""
    c = clearance
    x0, x1 = -35.2 - c - back, 10.2 + c
    yw = 12.4 + c + wall
    z0, z1 = -34.6, -2.5
    outer = Pos((x0 + x1) / 2, 0, z0) * Box(x1 - x0, 2 * yw, z1 - z0, align=C_MIN)
    if edge_r > 0:      # round the channel's four long outer edges on the plain block, before pockets / lips / plate
        outer = safe_fillet(outer, outer.edges().filter_by(Axis.X), edge_r)
    h = outer - sts3215(clearance=c)
    h -= Pos((x0 + x1) / 2 + back / 2 + 1, 0, z0 - 1) * Box(x1 - x0 - back + 2, 2 * (12.4 + c), z1 - z0 + 2, align=C_MIN)
    if cable_exit:
        h -= Pos(x0 - 1, 0, z0 + 2) * Box(back + 2, 12, 6, align=(Align.MIN, Align.CENTER, Align.MIN))   # cable exit
    # round the two outer back corners (the edges along the servo axis at x0, +-yw)
    corners = [e for e in h.edges().filter_by(Axis.Z) if abs(abs(e.center().Y) - yw) < 1e-3 and
               (abs(e.center().X - x0) < 1e-3 or abs(e.center().X - x1) < 1e-3)]
    h = safe_fillet(h, corners, min(back, wall) * 0.9)                       # all four outer corners rounded
    if lips:
        for sy in (-1, 1):
            h += Pos(x0 + back - 0.01, sy * (11.0 + (12.4 + c + 0.01 - 11.0) / 2), z1 + c) * Box(
                x1 - x0 - back + 0.01, 12.4 + c + 0.01 - 11.0, 1.8 - c, align=(Align.MIN, Align.CENTER, Align.MIN))
            h += Pos(x0 + back - 0.01, sy * (12.4 + c + 0.5), z1 - 0.01) * Box(       # lip root on the wall
                x1 - x0 - back + 0.01, 1.0, 1.8 + 0.01, align=(Align.MIN, Align.CENTER, Align.MIN))
    if horn_tab:
        tab = Pos(x0 + 0.5, -yw, -1.5) * Box(-25.0 - x0 - 0.5, 2 * yw, 2.3, align=(Align.MIN, Align.MIN, Align.MIN))
        tab = safe_fillet(tab, tab.edges().filter_by(Axis.Z).group_by(Axis.X)[-1], 2.0)
        for sy in (-1, 1):
            tab -= Pos(-29.0, sy * STS3215["end_bosses"][0][1], -2.0) * Cylinder(1.1, 4.0, align=C_MIN)   # M2 clearance
        h = h + tab
    if screw_plate:
        pz0 = STS3215["passive_face"] + 0.2
        plate = Pos(x0, -yw, pz0) * Box(x1 - x0 - 0.01, 2 * yw, z0 - c - pz0, align=(Align.MIN, Align.MIN, Align.MIN))
        plate += Pos(x0, -yw, pz0) * Box(x1 - x0 - 0.01, wall, z0 - pz0 + 0.01, align=(Align.MIN, Align.MIN, Align.MIN))
        plate += Pos(x0, yw - wall, pz0) * Box(x1 - x0 - 0.01, wall, z0 - pz0 + 0.01, align=(Align.MIN, Align.MIN, Align.MIN))
        # the case's lower boss (x -29.9..10, |y| <= 10, down to the passive face) and the connector pins
        # stick out below the cover: the plate wraps around them
        plate -= Pos(-29.9 - c, -10 - c, pz0 - 1) * Box(40 + 2 * c + 5, 20 + 2 * c, 5, align=(Align.MIN, Align.MIN, Align.MIN))
        for x, y in STS3215["cover_screws"]:
            if x < -29.9 - c - 1.5:                        # the two screws beyond the boss are reachable
                plate -= Pos(x, y, pz0 - 1) * Cylinder(1.1, 5, align=C_MIN)
        h = h + plate
    return h


def sts3215_seat(body, frame=None, clearance: float = 0.2, screw_plate: bool = True, horn_tab: bool = True,
                 lips: bool = True):
    """Seat an STS3215 in ANY outer shape: carve the servo envelope and the holder's interior out of ``body`` and put
    back exactly the holder's internal features (retaining lips, horn tab with its 2 x M2 holes, screw plate with its
    cut-outs); the bus plug's keep-out is carved too, so a sculpted one-body part holds the servo like sts3215_holder() does. ``frame`` places the servo's
    joint frame in the world (a Location, e.g. joint_frame(...)); the body's outer form is left untouched, unlike
    "envelope minus holder", which also strips the holder's outer corner rounds. The body must enclose the holder's
    walls (|y| up to 15.6, x down to -38.4, z -36.2..-0.7 in the servo frame) where it is meant to grip."""
    c = clearance
    loc = frame if frame is not None else Location()
    h = sts3215_holder(clearance=c, screw_plate=screw_plate, lips=lips, horn_tab=horn_tab)
    pz0 = STS3215["passive_face"] + 0.2 if screw_plate else -34.6
    carve = sts3215(clearance=c) + sts3215(plug=True) + Pos(-35.2 - c, -(12.4 + c), pz0 - 0.01) * Box(
        10.2 + c + 30.0 + 35.2 + c, 2 * (12.4 + c), -0.7 - pz0 + 0.02, align=(Align.MIN, Align.MIN, Align.MIN))
    keep = h & carve
    out = body - loc * carve
    return out + loc * keep if keep is not None and keep.volume > 1e-6 else out


CAP_SCREW_Z = (-8.0, -29.0)        # 4 x M2 (2 per side wall) hold the end cap


def sts3215_holder_cap(wall: float = 3.0, clearance: float = 0.2, t: float = 3.0, screw_d: float = 2.2) -> Part:
    """End cap that closes sts3215_holder()'s open output end (x = 10.2 + clearance .. + t), in the joint frame,
    with 4 x M2 into the holder's side-wall ends (subtract holder_cap_pilots() from the holder).
    Stays inside a fork bridge's swept radius (corner r ~ 20.7 < reach - bridge_w/2)."""
    c = clearance
    x1 = 10.2 + c
    yw = 12.4 + c + wall
    cap = Pos(x1, -yw, -34.6) * Box(t, 2 * yw, -2.6 + 34.6, align=(Align.MIN, Align.MIN, Align.MIN))
    for sy in (-1, 1):
        for z in CAP_SCREW_Z:
            cap -= Pos(x1 - 1, sy * (yw - wall / 2), z) * (Rot(0, 90, 0) * Cylinder(screw_d / 2, t + 2, align=C_MIN))
    return safe_fillet(cap, cap.edges().filter_by(Axis.X), 1.0)


def holder_cap_pilots(wall: float = 3.0, clearance: float = 0.2, depth: float = 8.0) -> Part:
    """Pilot holes (1.6 mm) for sts3215_holder_cap()'s screws: subtract from the holder side-wall ends."""
    c = clearance
    x1 = 10.2 + c
    yw = 12.4 + c + wall
    out = None
    for sy in (-1, 1):
        for z in CAP_SCREW_Z:
            h = Pos(x1 + 0.01, sy * (yw - wall / 2), z) * (Rot(0, -90, 0) * Cylinder(0.8, depth, align=C_MIN))
            out = h if out is None else out + h
    return out


# miniature linear guides: rail W x H, carriage W x L x total height H (from rail bottom), mounting holes B x C
MGN = {
    "MGN7":  {"rail_w": 7.0, "rail_h": 4.8, "car_w": 17.0, "car_l": 22.5, "h": 8.0, "h1": 1.5, "b": 12.0, "c": 8.0, "screw": "M2"},
    "MGN9":  {"rail_w": 9.0, "rail_h": 6.5, "car_w": 20.0, "car_l": 28.9, "h": 10.0, "h1": 2.0, "b": 15.0, "c": 10.0, "screw": "M3"},
    "MGN12": {"rail_w": 12.0, "rail_h": 8.0, "car_w": 27.0, "car_l": 34.7, "h": 13.0, "h1": 3.0, "b": 20.0, "c": 15.0, "screw": "M3"},
}


def mgn_rail(length: float, size: str = "MGN7", pitch: float = 15.0) -> Part:
    """Miniature linear rail (purchased): along X centred on the origin, bottom on z=0, width along Y, with
    counterbored mounting holes every ``pitch``."""
    g = MGN[size]
    rail = Box(length, g["rail_w"], g["rail_h"], align=C_MIN)
    for sy in (-1, 1):   # ball grooves
        rail -= Pos(0, sy * g["rail_w"] / 2, g["rail_h"] * 0.6) * (Rot(0, 90, 0) * Cylinder(0.6, length + 2))
    n = int(length // pitch)
    for i in range(n):
        x = -((n - 1) * pitch) / 2 + i * pitch
        rail -= Pos(x, 0, -0.1) * Cylinder(1.2 if size == "MGN7" else 1.75, g["rail_h"] + 0.2, align=C_MIN)
    return rail


def mgn_carriage(size: str = "MGN7") -> Part:
    """Carriage for mgn_rail() (purchased), riding a rail whose bottom is on z=0, centred on the origin:
    body from z = h1 to h (top mounting face), straddling the rail with running clearance, 4 mounting holes
    on a b x c pattern in the top face."""
    g = MGN[size]
    cap, H = 0.11 * g["car_l"], g["h"] - g["h1"]               # the plastic end caps (seals), each ~11 % of the length
    blk = Pos(0, 0, g["h1"]) * Box(g["car_l"] - 2 * cap, g["car_w"], H, align=C_MIN)
    blk = safe_fillet(blk, [e for e in blk.edges().filter_by(Axis.X) if e.center().Z > g["h1"] + H / 2], 0.5)
    car = blk
    for sx in (-1, 1):                                          # the caps: a little inside the steel block's section
        c = Pos(sx * (g["car_l"] - cap) / 2, 0, g["h1"] + 0.1) * Box(cap, g["car_w"] - 0.6, H - 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
        c = safe_fillet(c, c.edges().filter_by(Axis.Z), 0.6)
        car += c
    car -= Pos(g["car_l"] / 2 - 0.4, 0, g["h1"] + H / 2) * Rot(0, 90, 0) * Cylinder(0.6, 1.0)   # the lube port
    car -= Pos(0, 0, -0.1) * Box(g["car_l"] + 1, g["rail_w"] + 0.1, g["rail_h"] + 0.15, align=C_MIN)
    d = 1.6 if g["screw"] == "M2" else 2.5
    for sx in (-1, 1):
        for sy in (-1, 1):
            car -= Pos(sx * g["c"] / 2, sy * g["b"] / 2, g["h"] - 3.0) * Cylinder(d / 2, 3.1, align=C_MIN)
    return car


def topopt_plate(width: float = None, height: float = None, thickness: float = 5.0, supports=(), loads=(), holes=(),
                 keep=(), outline=None, volfrac: float = 0.4, nelx: int = 100, iters: int = 50, edge_r: float = 0.8,
                 **kw) -> Part:
    """Topology-optimised plate (2.5D minimum-compliance SIMP, traced and extruded along +Z from z = 0) with its
    vertical edges rounded. supports (x, y, r) are fixed (bolts), loads (x, y, fx, fy, r) in N, holes (x, y, r) stay
    empty, keep (x, y, r) stays solid. See occ_services/topopt.py."""
    from topopt import topopt_plate as _tp
    key = repr((width, height, thickness, tuple(map(tuple, supports)), tuple(map(tuple, loads)), tuple(map(tuple, holes)),
                tuple(map(tuple, keep)), tuple(map(tuple, outline)) if outline else None, volfrac, nelx, iters, edge_r,
                sorted(kw.items())))
    if key not in _TOPOPT_CACHE:          # deterministic: re-runs of the same program (MOTION sweeps) reuse the result
        part, _ = _tp(width, height, thickness, supports=supports, loads=loads, holes=holes, keep=keep, outline=outline,
                      volfrac=volfrac, nelx=nelx, iters=iters, **kw)
        if edge_r and part is not None and kw.get("curve") == "spline":   # smooth outlines: round the rims
            rim = [e for e in part.edges() if abs(e.center().Z) < 1e-6 or abs(e.center().Z - thickness) < 1e-6]
            part = safe_fillet(part, rim, min(edge_r, 0.45 * thickness))
        _TOPOPT_CACHE[key] = part                   # (the traced outline is already smooth; no edge rounding)
    return _TOPOPT_CACHE[key]


_TOPOPT_CACHE: Dict[str, object] = {}


_BOXES: dict = {}


def tessellate_np(shape, tolerance: float, angular_tolerance: float = 0.1):
    """shape.tessellate(tolerance, angular_tolerance) as numpy arrays (vertices (n, 3) float64, triangles (m, 3)
    int64), the same numbers in the same order: fastmesh.tessellate, the one tessellation helper (kept under this name
    for the form checks)."""
    try:
        from fastmesh import tessellate as _tess
    except ImportError:
        from .fastmesh import tessellate as _tess
    return _tess(shape, tolerance, angular_tolerance)


def cached_bbox(shape):
    """shape.bounding_box(), the same exact box, computed once per shape object. The board, wire-route and
    pass-through checks box every part against every envelope / wire: on the robot dog that was 19 % of a round
    spent on the same few dozen boxes again (Nov 11 profile). Kept alive by the cache, so an id is never reused."""
    w = shape.wrapped if hasattr(shape, "wrapped") else None
    if w is None:
        return shape.bounding_box()
    hit = _BOXES.get(id(w))
    if hit is not None and hit[0] is w:
        return hit[1]
    bb = shape.bounding_box()
    if len(_BOXES) > 8192:
        _BOXES.clear()
    _BOXES[id(w)] = (w, bb)
    return bb


def geom_key(shape) -> tuple:
    """Content fingerprint of a shape: a hash of its sorted vertex coordinates (world, rounded to 0.1 um). Equal for
    the same geometry built again (a re-run of the program), different for any move or rotation that changes any
    vertex (vertex sums alone collide for symmetric parts turned about their axis). ~20x cheaper than volume + area;
    keys the blend and mesh caches across re-executions."""
    import hashlib

    import numpy as np
    from OCP.BRep import BRep_Tool
    from OCP.TopAbs import TopAbs_VERTEX
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    w = shape.wrapped if hasattr(shape, "wrapped") else shape
    hit = _GEOM_KEYS.get(id(w))
    if hit is not None and hit[0] is w:                  # same object again (it is held here, so its id is unique)
        return hit[1]
    try:                                                 # another wrapper of the same located TShape (a MOTION re-run
        hw = hash(w)                                     # hands the memo's shapes back in fresh wrappers): the same
        for w2, k2 in _GEOM_SAME.get(hw, ()):            # vertices and faces, so the same key (4 M vertex visits of the
            if w2.IsSame(w):                             # dog's sequential sweep, Nov 16)
                _GEOM_KEYS[id(w)] = (w, k2)
                return k2
    except Exception:
        hw = None
    ex = TopExp_Explorer(w, TopAbs_VERTEX)
    pts = []
    while ex.More():
        p = BRep_Tool.Pnt_s(TopoDS.Vertex(ex.Current()))
        pts.append((p.X(), p.Y(), p.Z()))
        ex.Next()
    a = np.round(np.asarray(pts, dtype=float).reshape(-1, 3), 4)
    a = a[np.lexsort(a.T[::-1])] if len(a) else a
    # faces too: two surfaces through the same vertices (a smooth vs a ruled loft between the same sections) must not
    # share a key. Each face adds its surface type and the point at the middle of its parameter range.
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.TopAbs import TopAbs_FACE
    fx = TopExp_Explorer(w, TopAbs_FACE)
    fs = []
    while fx.More():
        try:
            ad = BRepAdaptor_Surface(TopoDS.Face(fx.Current()))
            q = ad.Value((ad.FirstUParameter() + ad.LastUParameter()) / 2, (ad.FirstVParameter() + ad.LastVParameter()) / 2)
            fs.append((float(int(ad.GetType())), q.X(), q.Y(), q.Z()))
        except Exception:
            fs.append((-1.0, 0.0, 0.0, 0.0))
        fx.Next()
    f = np.round(np.asarray(fs, dtype=float).reshape(-1, 4), 3)
    f = f[np.lexsort(f.T[::-1])] if len(f) else f
    h = hashlib.sha1(np.ascontiguousarray(a).tobytes())
    h.update(np.ascontiguousarray(f).tobytes())
    key = (len(a), len(f), h.hexdigest())
    if len(_GEOM_KEYS) > 4096:
        _GEOM_KEYS.clear()
    _GEOM_KEYS[id(w)] = (w, key)
    if hw is not None:
        if len(_GEOM_SAME) > 4096:
            _GEOM_SAME.clear()
        _GEOM_SAME.setdefault(hw, []).append((w, key))
    return key


_GEOM_KEYS: Dict[int, tuple] = {}
_GEOM_SAME: Dict[int, list] = {}


def _fresh(obj):
    """A new Python wrapper around a cached shape's (immutable) OCC shape. Handing out the cached object itself lets
    one run's Compound(children=...) re-parent it, silently taking it out of another run's assembly."""
    new = None
    try:
        new = type(obj)(obj.wrapped)
        if getattr(new, "wrapped", None) is None or not new.wrapped.IsSame(obj.wrapped):
            new = None
    except Exception:
        new = None
    if new is None:
        # Box, Cylinder, ... take dimensions, not a shape: cast to the matching topology type (Solid, Compound)
        # instead of handing back the shared cached object (round 6: SPEC and the exported model lost parts)
        try:
            import build123d as _bd
            from OCP.TopAbs import TopAbs_ShapeEnum as _T
            _cls = {_T.TopAbs_SOLID: _bd.Solid, _T.TopAbs_COMPOUND: _bd.Compound, _T.TopAbs_COMPSOLID: _bd.Compound,
                    _T.TopAbs_SHELL: _bd.Shell, _T.TopAbs_FACE: _bd.Face, _T.TopAbs_WIRE: _bd.Wire,
                    _T.TopAbs_EDGE: _bd.Edge, _T.TopAbs_VERTEX: _bd.Vertex}
            new = _cls[obj.wrapped.ShapeType()](obj.wrapped)     # (Shape.cast returns None in this build123d)
        except Exception:
            return obj
    for a in ("label", "color"):
        if hasattr(obj, a):
            try:
                setattr(new, a, getattr(obj, a))
            except Exception:
                pass
    return new


def unify(shape, tol: float = 1e-5):
    """Merge faces that lie on one surface but were left split by unions (a seam line on the drawing with no edge
    on the part), with a slightly looser tolerance than the automatic clean. Returns the original shape if the merged
    one is not valid or changes the volume. Parts without seams are returned at once, and results are cached by
    geometry fingerprint (MOTION re-runs the program)."""
    try:
        k = (geom_key(shape), tol)
        if k in _UNIFY_CACHE:
            return _fresh(_UNIFY_CACHE[k]) if _UNIFY_CACHE[k] is not None else shape
    except Exception:
        k = None
    try:                                         # an earlier build's answer (incr_cache: the same geometry)
        try:
            import incr_cache as _ic
        except ImportError:
            from . import incr_cache as _ic
        out = _ic.memo_shape("unify", lambda: _unify_seams(shape, tol), shape, float(tol))
    except ImportError:
        out = _unify_seams(shape, tol)
    if k is not None:
        _UNIFY_CACHE[k] = out if out is not shape else None
    return out


def _unify_seams(shape, tol):
    try:
        try:
            from form_check import seam_lines
        except ImportError:
            from .form_check import seam_lines
        if not seam_lines(shape, min_len=0.0):
            return shape
    except Exception:
        pass
    return _unify(shape, tol)


_UNIFY_CACHE: Dict[tuple, object] = {}


def _unify(shape, tol: float):
    try:
        from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
        u = ShapeUpgrade_UnifySameDomain(shape.wrapped, True, True, True)
        u.SetLinearTolerance(tol)
        u.SetAngularTolerance(1e-6)
        u.AllowInternalEdges(False)
        u.Build()
        res = u.Shape()
        wrap = (lambda x: Compound(x)) if isinstance(shape, Compound) else (lambda x: type(shape)(x))
        out = wrap(res)
        if not out.is_valid:                              # merging can leave tolerances inconsistent: repair once
            from OCP.ShapeFix import ShapeFix_Shape
            fx = ShapeFix_Shape(res)
            fx.Perform()
            out = wrap(fx.Shape())
        if out.is_valid and abs(out.volume - shape.volume) <= 1e-4 * max(shape.volume, 1.0) and _meshes_clean(out):
            return out
    except Exception:
        pass
    return shape


def _meshes_clean(shape, tol: float = 0.05) -> bool:
    """Does the shape tessellate to a closed manifold mesh (what the interference / joint checks need)?"""
    try:
        import manifold3d
        import numpy as np
        import trimesh
        try:                                              # (build123d's triangles as arrays, ~4x faster to read)
            from fastmesh import tessellate as _tess
        except ImportError:
            from .fastmesh import tessellate as _tess
        v, t = _tess(shape, tol, 0.3)
        m = trimesh.Trimesh(v, t, process=True)
        m.merge_vertices(digits_vertex=6)
        m.update_faces(m.nondegenerate_faces())
        mf = manifold3d.Manifold(manifold3d.Mesh(vert_properties=np.asarray(m.vertices, dtype=np.float32),
                                                 tri_verts=np.asarray(m.faces, dtype=np.uint32)))
        return mf.status() == manifold3d.Error.NoError and not mf.is_empty()
    except Exception:
        return False


def blend_union(a, b, radius: float = 3.0, tol: float = 1e-3):
    """Fuse two solids and round the seam where they meet (the new edges lying on both inputs' surfaces), so a
    boss, rib or fork flows into the body like a moulded / sculpted part instead of looking stuck on. Falls back to
    smaller radii (0.6x, 0.3x) and finally to the plain union if OCC cannot fillet the seam."""
    ck = (geom_key(a), geom_key(b), radius, tol)
    if ck in _BLEND_CACHE:                     # re-runs of the same program (MOTION sweeps) reuse the result
        out, logs = _BLEND_CACHE[ck]
        for e in logs:                         # re-logged here: the program's line numbers may have moved
            FILLET_LOG.append({k: v for k, v in e.items() if k not in ("line", "call")})
        return _fresh(out)
    disk = _blend_disk_get(ck)                 # an earlier build of the same program (an agent's edit loop)
    if disk is not None:
        _BLEND_CACHE[ck] = disk
        for e in disk[1]:
            FILLET_LOG.append({k: v for k, v in e.items() if k not in ("line", "call")})
        return _fresh(disk[0])
    n0 = len(FILLET_LOG)
    out = _blend_union(a, b, radius, tol)
    if not _meshes_clean(out):                  # valid B-rep but no closed mesh: the checks could not use the part
        for r in (radius * 0.6, radius * 0.3):
            alt = _blend_union(a, b, r, tol)
            if _meshes_clean(alt):
                out = alt
                FILLET_LOG.append({"asked": round(radius, 2), "got": round(r, 2), "edges": 0, "applied": 0,
                                   "note": "blend reduced: the larger one did not mesh"})
                break
        else:
            plain = (a + b).clean()
            if _meshes_clean(plain):
                out = plain
                FILLET_LOG.append({"asked": round(radius, 2), "got": 0.0, "edges": 0, "applied": 0,
                                   "note": "blend skipped: it did not mesh at any radius"})
    logs = list(FILLET_LOG[n0:])
    _BLEND_CACHE[ck] = (out, logs)
    _blend_disk_put(ck, out, logs)
    return out


_BLEND_CACHE: Dict[tuple, object] = {}
_BLEND_VERSION = 5                             # bump when _blend_union's behaviour changes: invalidates the disk cache


def _blend_disk_path(ck):
    import hashlib
    import os
    root = os.environ.get("PROMETHEUS_CAD_CACHE", os.path.join(os.path.expanduser("~"), ".cache", "prometheus", "blend"))
    h = hashlib.sha1(repr((_BLEND_VERSION, ck)).encode()).hexdigest()
    return os.path.join(root, h[:2], h)


def _blend_seed(p: str) -> bool:
    """a blend the user's cache lacks, from the seed shipped with the harness (cad_bench/cache_seed: the example
    designs' blends, built by ``python -m cad_bench.cache_seed build`` with these library versions): copied into the
    user's cache, so it is then read exactly as their own entry would be. A new user's first build of an example
    design skips its blends (the leader arm: ~27 s of ~35 s)."""
    import gzip
    import json
    import os
    import shutil
    seed = os.environ.get("PROMETHEUS_CAD_SEED", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(
        __file__))), "cad_bench", "cache_seed", "blend"))
    h = os.path.basename(p)
    src = os.path.join(seed, h + ".brep.gz")
    if not os.path.exists(src):
        return False
    try:
        man = json.load(open(os.path.join(seed, "manifest.json")))
        import build123d
        import OCP
        if man.get("versions") != [getattr(build123d, "__version__", ""), getattr(OCP, "__version__", "")]:
            return False                         # (other library versions: they would compute their own)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        tmp = p + f".{os.getpid()}.seed"
        with gzip.open(src, "rb") as fi, open(tmp, "wb") as fo:
            shutil.copyfileobj(fi, fo)
        if os.path.exists(os.path.join(seed, h + ".json")):
            shutil.copyfile(os.path.join(seed, h + ".json"), p + ".json")
        os.replace(tmp, p + ".brep")
        return True
    except Exception:
        return False


def _blend_disk_get(ck):
    import json
    import os
    try:
        p = _blend_disk_path(ck)
        if not os.path.exists(p + ".brep") and not _blend_seed(p):
            return None
        from build123d import import_brep
        shp = import_brep(p + ".brep")
        sol = shp.solids()
        if len(sol) == 1:
            shp = sol[0]
        logs = json.load(open(p + ".json")) if os.path.exists(p + ".json") else []
        return shp, logs
    except Exception:
        return None


def _write_brep_bare(shape, path):
    """a BREP file without the faces' triangulation (written by default): OCC keeps the mesh a face was last given
    and later meshing reuses it, so a stored one replayed into another build would change its meshes"""
    from OCP.BRepTools import BRepTools
    from OCP.TopTools import TopTools_FormatVersion
    w = shape.wrapped if hasattr(shape, "wrapped") else shape
    if not BRepTools.Write_s(w, str(path), False, False, TopTools_FormatVersion.TopTools_FormatVersion_CURRENT):
        raise OSError(f"could not write {path}")


def _blend_disk_put(ck, out, logs):
    import json
    import os
    try:
        p = _blend_disk_path(ck)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        tmp = p + f".{os.getpid()}.tmp"
        _write_brep_bare(out, tmp)
        json.dump(logs, open(p + ".json", "w"))
        os.replace(tmp, p + ".brep")            # atomic: a concurrent build never reads half a file
    except Exception:
        pass


def _blend_union(a, b, radius: float, tol: float):
    fused = (a + b).clean()
    ba, bb_ = a.bounding_box(), b.bounding_box()           # a seam can only lie where the two boxes overlap
    lo = (max(ba.min.X, bb_.min.X) - tol, max(ba.min.Y, bb_.min.Y) - tol, max(ba.min.Z, bb_.min.Z) - tol)
    hi = (min(ba.max.X, bb_.max.X) + tol, min(ba.max.Y, bb_.max.Y) + tol, min(ba.max.Z, bb_.max.Z) + tol)
    cands = [e for e in fused.edges() if e.length > 1.0 and
             all(lo[i] <= c <= hi[i] for i, c in enumerate(tuple(e.center())))]
    fa = [(f, f.bounding_box()) for f in a.faces()]
    fb = [(f, f.bounding_box()) for f in b.faces()]

    def on(faces, p):                          # bounding-box prefilter, then the exact distance
        return any(bb.min.X - tol <= p.X <= bb.max.X + tol and bb.min.Y - tol <= p.Y <= bb.max.Y + tol and
                   bb.min.Z - tol <= p.Z <= bb.max.Z + tol and f.distance_to(p) < tol for f, bb in faces)
    seam = [e for e in cands if on(fa, e.center()) and on(fb, e.center())]
    if not seam:
        return fused
    for r in (radius, 0.6 * radius):           # the whole seam at once
        try:
            out = fused.fillet(r, seam)
            if out.is_valid and abs(out.volume) > 0.5 * abs(fused.volume):
                return out
        except Exception:
            continue
    out, done = fused, 0                       # edge by edge: round what can be rounded (a complex seam rarely all can)
    for e in seam:
        cur = [x for x in out.edges() if (x.center() - e.center()).length < 1e-3]
        if not cur:
            continue
        for r in (radius, 0.5 * radius):
            try:
                o = out.fillet(r, [cur[0]])
                if o.is_valid and len(o.solids()) == len(out.solids()):
                    out, done = o, done + 1
                    break
            except Exception:
                continue
    if done == 0:
        FILLET_LOG.append({"asked": round(radius, 2), "got": 0.0, "edges": len(seam), "applied": 0,
                           "note": _seam_diagnosis(fused, seam, radius)})
    return out


def _seam_diagnosis(fused, seam, radius: float) -> str:
    """Why a seam blend failed, in terms a designer can act on: where the seam is, and the narrowest face along it
    (a blend of radius R needs about R of face on both sides of the edge)."""
    try:
        xs = [e.center() for e in seam]
        c = tuple(round(sum(getattr(p, k) for p in xs) / len(xs), 1) for k in ("X", "Y", "Z"))
        narrow = None
        for e in seam[:6]:
            for f in fused.faces():
                if not any((x.center() - e.center()).length < 1e-3 for x in f.edges()):
                    continue
                bb = f.bounding_box(optimal=False)
                dims = sorted([bb.size.X, bb.size.Y, bb.size.Z])
                w = dims[1] if dims[0] < 1e-3 else dims[0]            # a planar face's thickness is 0: use its width
                if narrow is None or w < narrow[0]:
                    narrow = (w, f.geom_type.name.lower())
        why = (f"; the narrowest face along it is ~{narrow[0]:.1f} mm ({narrow[1]})" if narrow else "")
        hint = (" - lower the radius below that, or make that face wider" if narrow and narrow[0] < 2 * radius else
                " - a face along the seam may be tangent to another (a rounded rim or holder edge meeting the seam): "
                "blend before rounding the rim, or overlap the bodies by 0.2 mm instead of touching")
        return f"seam of {len(seam)} edge(s) around {c}{why}{hint}"
    except Exception:
        return ""


def rounded_plate(points, thickness: float, corner_r: float = 5.0, edge_r: float = 1.5, plane=None):
    """A sculpted plate: the polygon ``points`` (x, y) with every corner rounded in 2D (corner_r, reduced per corner
    by OCC when a side is too short), extruded by ``thickness`` along the plane normal, with all top and bottom
    edges rounded (edge_r, capped below thickness / 2). This is the building block of moulded / SO-101-style
    links: side plates, webs, brackets. Combine plates with blend_union so they flow into each other."""
    from build123d import BuildSketch, Plane as _Plane, fillet as _fillet
    with BuildSketch(plane or _Plane.XY) as sk:
        Polygon(*points, align=None)
        if corner_r > 0:
            try:
                _fillet(sk.vertices(), radius=corner_r)
            except Exception:
                try:
                    _fillet(sk.vertices(), radius=0.5 * corner_r)
                except Exception:
                    pass
    body = extrude(sk.sketch, thickness)
    if edge_r > 0:
        pl = plane or _Plane.XY
        n = pl.z_dir
        o = pl.origin
        rim = [e for e in body.edges()
               if abs((e.center() - o).dot(n)) < 1e-6 or abs((e.center() - o).dot(n) - thickness) < 1e-6]
        body = safe_fillet(body, rim, min(edge_r, 0.45 * thickness))
    return body


# ---------------------------------------------------------------------------
# Build cache: MOTION re-runs the whole program once per pose, and bought parts (wheels, gears, screws, springs at an
# unchanged length) come out the same every time. Each call with the same arguments returns a fresh wrapper around the
# first result's (immutable) OCC shape, so a caller that labels or colours its copy leaves the cache untouched.
# PROMETHEUS_NO_BUILD_CACHE=1 turns it off.
# ---------------------------------------------------------------------------
import functools as _functools
import os as _os

_BUILD_CACHE: Dict = {}


def _fresh_build(x):
    if isinstance(x, dict):
        return {k: _fresh_build(v) for k, v in x.items()}
    return _fresh(x) if getattr(x, "wrapped", None) is not None else x


def _cached(fn):
    @_functools.wraps(fn)
    def wrapper(*a, **kw):
        if _os.environ.get("PROMETHEUS_NO_BUILD_CACHE"):
            return fn(*a, **kw)
        try:
            key = (fn.__name__, a, tuple(sorted(kw.items())))
            hash(key)
        except TypeError:
            return fn(*a, **kw)
        if key not in _BUILD_CACHE:
            if len(_BUILD_CACHE) > 2000:
                _BUILD_CACHE.clear()
            _BUILD_CACHE[key] = fn(*a, **kw)
        return _fresh_build(_BUILD_CACHE[key])
    return wrapper


for _n in ("rc_wheel", "spur_gear", "helical_gear", "socket_head_screw", "button_head_screw", "heat_set_insert", "hex_nut", "hex_bolt", "washer", "ball_bearing",
           "compression_spring", "extension_spring", "rod_end", "ball_stud", "turnbuckle", "hex_hub", "d_shaft", "d_bore_cut",
           "std_servo", "spline_cut", "timing_pulley"):   # (nema17, gl30 and the other drawn bought parts cache their
    #                                                   coloured solids themselves: _bought_pieces)
    if _n in globals():
        globals()[_n] = _cached(globals()[_n])


def helmet_shell(**kw):
    """(shell, visor): a styled helmet / robot head from a few radii (crown_r, roll_r, half_width, front_lean_r,
    side_lean_r, face_drop, chin_r, wall, visor=(z_top, turn_r, y_bottom) ...). Its own frame: y up, z forward (the
    face), the equator at y = 0; turn it with Rot(90, 0, 0) for z up. What each number does to the look, and the
    owner's head as the default: occ_services/helmet.py"""
    import helmet
    shell, visor, _ = helmet.helmet(**kw)
    return shell, visor


def blend_fairing(a, b, reach: float, under: float = None):
    """A blend between two bodies as a body of its own (a Compound, or None if there is nothing to blend): where a
    wing runs into a fuselage, a pod lies on a body, a fin stands on a nacelle. It starts ``under`` mm below both
    skins (default: 0.8 % of the reach, 2 mm at most) and comes out tangent to them, running ``reach`` mm along each from the seam; add it as its own part beside
    a and b. For freeform (lofted, revolved) bodies, where blend_union's fillet does not build. b must go well INTO a:
    a part that stops at the other's skin leaves a gap. Not united with a and b: for one printable solid use
    blend_union. How it is made and what it cannot do: occ_services/freeblend.py"""
    import freeblend
    if under is None:                    # (2 mm under the skins is nothing to a 400 mm blend and most of a 25 mm one)
        under = min(2.0, 0.008 * reach)
    pieces, log = freeblend.fairing(a, b, reach, under=under)
    FILLET_LOG.append({"call": "blend_fairing", "asked": round(reach, 2), "bodies": len(pieces), "note": "; ".join(
        l for l in log if "rails within" not in l)[:300]})
    return Compound(children=pieces) if pieces else None


def blend_join(a, b, reach: float, step: float = None, tol: float = 0.3):
    """a and b as ONE solid with a tangent blend between them (freeblend.united): a grip run into a controller's body,
    a wing into a fuselage, a boss into a shell, where blend_union's fillet does not build on two lofted bodies.
    The seam where they cross must be one closed loop (b runs into a and out of it, nowhere else) and should not
    cross a's own parameter seam (put a lofted section's start point where nothing joins). Several minutes for a
    loop of ~100 sections, so it is cached like blend_union (memory, then ~/.cache/prometheus/blend). Falls back to
    a plain union, logged in FILLET_LOG, if the blend does not sew."""
    import freeblend
    ck = ("blend_join", geom_key(a), geom_key(b), reach, step, tol)
    if ck in _BLEND_CACHE:
        out, logs = _BLEND_CACHE[ck]
        FILLET_LOG.extend(dict(e) for e in logs)
        return _fresh(out)
    disk = _blend_disk_get(ck)
    if disk is not None:
        _BLEND_CACHE[ck] = disk
        FILLET_LOG.extend(dict(e) for e in disk[1])
        return _fresh(disk[0])
    out, log = freeblend.united(a, b, reach, step=step or reach / 4.0, tol=tol)
    note = "; ".join(l for l in log if "rails within" not in l)[-300:]
    if out is None or not out.is_valid:
        out = a.fuse(b).clean()
        logs = [{"call": "blend_join", "asked": round(reach, 2), "got": 0, "note": "plain union: " + note}]
    else:
        logs = [{"call": "blend_join", "asked": round(reach, 2), "got": round(reach, 2), "note": note}]
    FILLET_LOG.extend(dict(e) for e in logs)
    _BLEND_CACHE[ck] = (out, logs)
    if logs[0]["got"]:                     # (a fallback is not kept on disk: a fixed freeblend should get its chance)
        _blend_disk_put(ck, out, logs)
    return _fresh(out)


def solids_of(shape, min_volume: float = 0.5):
    """The solids of a boolean's result only: a cut along a tangency can leave stray faces or slivers in the
    compound. One solid comes back as a Solid, several as a Compound of them."""
    sol = [s for s in shape.solids() if s.volume > min_volume]
    return sol[0] if len(sol) == 1 else Compound(children=sol)


def cut_each(a, tools):
    """a minus each tool in turn, each cut checked: it must take away what the tool overlaps. One cut by many tools
    at once can come back with some of them silently not cut (the game controller's right bumper pocket and right
    trigger slot). A cut that does not take is retried with the tool moved 0.01 mm, then with the kernel's fuzzy
    tolerance; one that still does not raises, naming where the tool is."""
    for t in tools:
        if len(t.solids()) > 1:                                   # overlapping pieces: one solid first
            sol = t.solids()
            t = solids_of(sol[0].fuse(*sol[1:]).clean())
        common = a & t
        want = common.volume if common else 0.0
        if want < 1e-3:
            continue
        before = a.volume
        for attempt in range(3):
            if attempt == 0:
                r = solids_of(a.cut(t))
            elif attempt == 1:
                r = solids_of(a.cut(Pos(0.01, 0.01, 0.01) * t))
            else:
                from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
                from build123d.topology import Shape
                op = BRepAlgoAPI_Cut(a.wrapped, t.wrapped)
                op.SetFuzzyValue(1e-3)
                op.Build()
                r = solids_of(Shape.cast(op.Shape()))
            if not r.solids():                                    # the kernel gave nothing back: try the next way
                continue
            left = r & t
            if (left.volume if left else 0.0) < 0.5 and before - r.volume > 0.5 * want:
                break                                             # nothing of the tool's room is left
        else:
            bb = t.bounding_box()
            raise RuntimeError(f"a cut did not take ({want:.1f} mm3 asked, {before - r.volume:.1f} taken) by a tool at "
                               f"({bb.center().X:.1f}, {bb.center().Y:.1f}, {bb.center().Z:.1f}) size {tuple(round(v, 1) for v in bb.size)}")
        a = r
    return a


# ---- booleans on a big B-spline face, fast (Nov 25, from the astronaut torso): a loft's side is often ONE spline face
# with hundreds of knots, and a boolean tests every face of the other operand against all of it. tile_surface remakes
# the solid with that face as nu x nv patches of the same surface split at its knots (the same points at the same u-v,
# sewn), so each patch is tested only against the faces near it; untile puts the original surface back on a finished
# result's patches and merges them, so the result comes out as the untiled boolean's would (the column at u's last
# span on a surface of its own: one face may not run across a closed surface's seam). Measured: the torso's skins'
# three booleans 40 -> 8 s. Use:
#     t, tiles = tile_surface(loft)                  # t: the same solid; tiles: what untile needs
#     part = untile((t + cap - cut) & box, tiles)    # (tiles of several tiled solids: add the lists)
def tile_surface(shape, nu: int = 16, nv: int = 6, face=None):
    """(the solid with its largest face, or ``face``, split into nu x nv knot patches; the tiles record for untile).
    A solid whose face is not a B-spline comes back as it is, with no tiles."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
    from OCP.BRepLib import BRepLib
    from OCP.BRepTools import BRepTools
    from OCP.Geom import Geom_BSplineSurface
    from OCP.GeomConvert import GeomConvert
    from OCP.TopoDS import TopoDS
    from build123d import Solid
    import numpy as _np
    side = face if face is not None else max(shape.faces(), key=lambda f: f.area)
    srf = BRep_Tool.Surface_s(side.wrapped)
    if not isinstance(srf, Geom_BSplineSurface) or len(side.wires()) != 1 or \
            max(abs(a - b) for a, b in zip(BRepTools.UVBounds_s(side.wrapped), srf.Bounds())) > 1e-9:
        return shape, []                            # (only a face on its whole surface: the patches replace it)
    ku = sorted(set(_np.linspace(srf.FirstUKnotIndex(), srf.LastUKnotIndex(), nu + 1).round().astype(int).tolist()))
    kv = sorted(set(_np.linspace(srf.FirstVKnotIndex(), srf.LastVKnotIndex(), nv + 1).round().astype(int).tolist()))
    if len(ku) < 3 or len(kv) < 2:                  # (two columns at least: no patch may wrap round a seam)
        return shape, []
    tiles = [(srf, GeomConvert.SplitBSplineSurface_s(srf, ku[-2], ku[-1], kv[0], kv[-1]), srf.UKnot(ku[-2]))]
    sew = BRepBuilderAPI_Sewing(1e-7)
    for a, b in zip(ku[:-1], ku[1:]):
        for c, d in zip(kv[:-1], kv[1:]):
            sew.Add(BRepBuilderAPI_MakeFace(GeomConvert.SplitBSplineSurface_s(srf, a, b, c, d), 1e-7).Face())
    for f in shape.faces():
        if not f.wrapped.IsSame(side.wrapped):
            sew.Add(f.wrapped)
    sew.Perform()
    sol = BRepBuilderAPI_MakeSolid(TopoDS.Shell(sew.SewedShape())).Solid()     # (one shell: a solid with no void)
    BRepLib.OrientClosedSolid_s(sol)
    return Solid(sol), tiles


def untile(part, tiles):
    """``part`` (a result of booleans on tile_surface's solids) with each patch back on its original surface and the
    patches merged (ShapeUpgrade_UnifySameDomain): its faces as the boolean on the untiled solid gives them"""
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
    from OCP.BRepTools import BRepTools
    from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
    from OCP.TopAbs import TopAbs_COMPOUND, TopAbs_EDGE, TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS, TopoDS_Iterator
    from build123d import Shape
    if not tiles or part is None:
        return part
    cp = BRepBuilderAPI_Copy(part.wrapped, False, False).Shape()     # (new topology, the same curves and surfaces)
    found, pcs = [], []                             # (a patch's face, the surface it goes on); its edges' p-curves
    ex = TopExp_Explorer(cp, TopAbs_FACE)
    while ex.More():
        fw = TopoDS.Face(ex.Current())
        ex.Next()
        srf = BRep_Tool.Surface_s(fw)
        u0, u1, v0, v1 = BRepTools.UVBounds_s(fw)
        for orig, col, us in tiles:
            if fw.Location().IsIdentity() and all(orig.Value(u, v).Distance(srf.Value(u, v)) < 1e-9
                                                  for u, v in ((u0, v0), (u1, v1), ((u0 + u1) / 2, (v0 + v1) / 2))):
                to = col if u0 > us - 1e-9 else orig
                found.append((fw, to))
                ee = TopExp_Explorer(fw, TopAbs_EDGE)
                while ee.More():
                    e = TopoDS.Edge(ee.Current())
                    ee.Next()
                    pcs.append((e, to, BRep_Tool.CurveOnSurface_s(e, fw, 0.0, 0.0), BRep_Tool.Range_s(e, fw)))
                break
    bld, loc = BRep_Builder(), TopLoc_Location()
    for fw, to in found:
        bld.UpdateFace(fw, to, loc, BRep_Tool.Tolerance_s(fw))
    for e, to, c, (a, b) in pcs:
        bld.UpdateEdge(e, c, to, loc, BRep_Tool.Tolerance_s(e))
        bld.Range(e, to, loc, a, b)
    usd = ShapeUpgrade_UnifySameDomain(cp, True, True, True)
    usd.AllowInternalEdges(False)
    usd.Build()
    r = usd.Shape()
    if r.ShapeType() == TopAbs_COMPOUND and r.NbChildren() == 1:      # (a lone solid, as a boolean hands it back)
        r = TopoDS_Iterator(r).Value()
    return Shape.cast(r)


def common_and_cut(a, b):
    """(a & b, a - b) from ONE intersection of the two (the pave filler, a boolean's costly part, shared), each as
    the kernel gives it: not merged (build123d's booleans merge same-domain faces after each one: do it once at the
    end, e.g. with untile). For a part split into regions (glass, lamps cut out of a shell), half the work."""
    from OCP.BOPAlgo import BOPAlgo_PaveFiller
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
    from OCP.TopAbs import TopAbs_COMPOUND
    from OCP.TopoDS import TopoDS_Iterator
    from OCP.collections import List_TopoDS_Shape
    from build123d import Shape
    args = List_TopoDS_Shape()
    args.Append(a.wrapped)
    args.Append(b.wrapped)
    pf = BOPAlgo_PaveFiller()
    pf.SetArguments(args)
    pf.SetRunParallel(True)
    pf.Perform()
    out = []
    for op in (BRepAlgoAPI_Common, BRepAlgoAPI_Cut):
        o = op(a.wrapped, b.wrapped, pf)
        r = o.Shape()
        if r.ShapeType() == TopAbs_COMPOUND and r.NbChildren() == 1:
            r = TopoDS_Iterator(r).Value()
        out.append(Shape.cast(r))
    return tuple(out)
