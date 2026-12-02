# DESIGN SPEC: TEAPOT - a 1.5 L porcelain teapot: a surface-first object (Oct 12), one slip-cast body whose spout and
# handle flow into it, and a lid that locks for pouring.
# World: z up, the foot on z = 0, the spout toward +x, the handle toward -x.
#   body   : a surface of revolution (a spline profile: foot ring, belly, shoulder, neck), its revolve seam turned to
#            +y, away from the spout and the handle. 4 mm wall (slip-cast porcelain); a recessed foot ring.
#   spout  : one loft along an S path, sections easing from 17 mm to 7 mm; made one solid with the body by
#            occ_services/freeblend.united (a tangent blend, reach 12, no fillet asked of the kernel). Its bore stops
#            short of the body: the tea reaches it through a strainer of 1.4 mm holes in the body wall.
#   handle : an oval-section loop swept along a C; both ends run into the body and freeblend.blend fairs each seam.
#   lid    : a domed lid on a gallery ledge, a knob, a steam hole; two bayonet tabs on its skirt go down through two
#            gaps in the neck's lugs and turn 40 deg under them, so the lid stays on when the pot is tipped to pour.
#   checked: capacity to the gallery, the spout's lip above the fill line (it must not spill before the lid does),
#            the lid locked at 40 deg and free at 0 (MOTION LID_TURN), finger room in the handle, the pot standing on
#            its foot ring empty and full (SUPPORT), no part through another in any lid pose.
import math
import os
import sys

from build123d import *
from pcad import *

import numpy as np
import step_assembly as _sa
from scipy.interpolate import PchipInterpolator

sys.path.insert(0, os.path.dirname(os.path.abspath(__import__("pcad").__file__)))
import freeblend  # noqa: E402

C = (Align.CENTER, Align.CENTER, Align.MIN)
LID_TURN = 0.0                 # deg the lid is turned from where its tabs drop through the lugs' gaps (MOTION 0 .. 40)
WALL = 4.0                     # porcelain wall
# body profile (z, outer radius): foot, belly, shoulder, neck
PROFILE = [(0.0, 47.0), (3.0, 51.0), (14.0, 64.0), (32.0, 76.0), (55.0, 81.0), (78.0, 77.0), (96.0, 66.0),
           (108.0, 52.0), (113.0, 46.0)]
Z_RIM, R_OPEN = 113.0, 40.0    # rim height, the lid opening (the gallery's outer radius)
Z_LEDGE, R_NECK = 106.0, 36.0  # gallery ledge the lid rests on; the neck's bore below it
LUG = (101.0, 104.0, 2.4, 50.0)   # the bayonet lugs: z from, z to, how far in from the neck bore, angular width (deg)
SPOUT_REACH, HANDLE_REACH = 12.0, 8.0
STRAINER_D = 1.4               # strainer holes (fine enough to hold back leaves; 3.5 let them through)
STRAINER = [(u, v) for v in (-12.0, -8.0, -4.0, 0.0, 4.0, 8.0, 12.0) for u in (-6.0, -2.0, 2.0, 6.0) if u * u + v * v < 150.0]


def section(o, ex, ey, a, ut, ub, uc, nu, nd, n=40):
    """a closed superellipse section (as in cordless_drill/shell.py)"""
    o, ex, ey = map(np.asarray, (o, ex, ey))
    pts = []
    for t in np.linspace(0, 2 * math.pi, n, endpoint=False):
        c, s = math.cos(t), math.sin(t)
        x = a * math.copysign(abs(c) ** (2 / (nu if s >= 0 else nd)), c)
        y = uc + (ut - uc) * abs(s) ** (2 / nu) if s >= 0 else uc - (uc - ub) * abs(s) ** (2 / nd)
        pts.append(tuple(map(float, o + x * ex + y * ey)))
    return Wire([Spline(*pts, periodic=True)])


def loft_along(stations, frame, n=14, s_range=None):
    st = np.array(sorted(stations, key=lambda r: r[0]))
    f = [PchipInterpolator(st[:, 0], st[:, k]) for k in range(1, st.shape[1])]
    s0, s1 = s_range or (st[0, 0], st[-1, 0])
    so = Solid.make_loft([section(*frame(float(s)), *[float(g(min(max(s, st[0, 0]), st[-1, 0]))) for g in f])
                          for s in np.linspace(s0, s1, n)])
    return Solid(so.wrapped.Reversed()) if so.volume < 0 else so


def on_path(path):
    """frame(s) along a path in the xz plane, s = 0 .. 100: sections square to it, 'up' in the xz plane"""
    def f(s):
        t = min(max(s / 100.0, 0.0), 1.0)
        tg = (path % t).normalized()
        return (tuple(path @ t), (0.0, 1.0, 0.0), tuple(Vector(0, 1, 0).cross(tg).normalized()))
    return f


SPOUT_PATH = Spline((42, 0, 36), (82, 0, 46),   # (starting at z 30, 0.2 m of the blend's edge would not sew)
                     (110, 0, 66), (128, 0, 100), (142, 0, 120),
                    tangents=((1, 0, 0.12), (0.62, 0, 0.78)))
#        s    half width, up, down, 0, exponents
SPOUT = [(0.0, 17.0, 19.0, -19.0, 0.0, 2.0, 2.0), (30.0, 14.0, 15.0, -15.0, 0.0, 2.0, 2.0),
         (60.0, 10.5, 11.0, -11.0, 0.0, 2.0, 2.0), (85.0, 8.4, 8.6, -8.6, 0.0, 2.0, 2.0),
         (100.0, 7.4, 7.6, -7.6, 0.0, 2.0, 2.0)]
BORE = [(s, a - 3.0, ut - 3.0, ub + 3.0, uc, nu, nd) for s, a, ut, ub, uc, nu, nd in SPOUT]
HANDLE_PATH = Spline((-58, 0, 92), (-96, 0, 106), (-130, 0, 86), (-126, 0, 48), (-96, 0, 26), (-62, 0, 24))
HANDLE = [(0.0, 7.5, 11.5, -11.5, 0.0, 2.3, 2.3), (50.0, 6.5, 10.0, -10.0, 0.0, 2.3, 2.3), (100.0, 8.0, 11.5, -11.5, 0.0, 2.3, 2.3)]


def revolved(prof, seam_deg=90.0):
    pts = [(r, z) for z, r in prof]
    w = Wire([Line((0, 0, pts[0][1]), (pts[0][0], 0, pts[0][1])), Spline(*[(r, 0, z) for r, z in pts]),
              Line((pts[-1][0], 0, pts[-1][1]), (0, 0, pts[-1][1])), Line((0, 0, pts[-1][1]), (0, 0, pts[0][1]))])
    return (Rot(0, 0, seam_deg) * revolve(make_face(w), Axis.Z, 360)).solids()[0]


def crossing(solid, frame, lo=0.0, hi=100.0, inside_at_lo=True):
    """the station where the path leaves the solid (bisection on is_inside)"""
    for _ in range(40):
        m = 0.5 * (lo + hi)
        if solid.is_inside(frame(m)[0]) == inside_at_lo:
            lo = m
        else:
            hi = m
    return lo


def _pot():
    body = revolved(PROFILE)
    spout = loft_along(SPOUT, on_path(SPOUT_PATH))
    handle = loft_along(HANDLE, on_path(HANDLE_PATH), n=16)
    pot, log = freeblend.united(body, spout, SPOUT_REACH, log=[], tol=1.5)
    if pot is None:
        raise RuntimeError("spout: " + " | ".join(log[-3:]))
    pot, log = freeblend.blend(pot, handle, HANDLE_REACH, log=[])
    pot = pot.solids()[0]
    # hollow: the inside of revolution (the wall, the gallery, the neck), the foot ring recessed underneath
    inner = [(WALL, 47.0 - WALL), (14.0, 64.0 - WALL), (32.0, 76.0 - WALL), (55.0, 81.0 - WALL), (78.0, 77.0 - WALL),
             (96.0, 66.0 - WALL), (Z_LEDGE - 4.0, R_NECK + 4.0), (Z_LEDGE, R_NECK)]
    cav = revolved(inner) + Pos(0, 0, Z_LEDGE - 0.5) * Cylinder(R_NECK, 1.0, align=C)
    cav += Pos(0, 0, Z_LEDGE) * Cylinder(R_OPEN, 20.0, align=C)               # the gallery
    pot = pot - cav
    pot -= Pos(0, 0, -0.1) * Cylinder(39.0, 2.0 + 0.1, align=C)               # foot ring: the base recessed 2 mm
    # bayonet lugs inside the neck, under the ledge: two arcs with gaps between them
    for a0 in (0.0, 180.0):
        lug = Pos(0, 0, LUG[0]) * (Cylinder(R_NECK + 6.0, LUG[1] - LUG[0], align=C) - Cylinder(R_NECK - LUG[2], LUG[1] - LUG[0], align=C))
        lug &= Rot(0, 0, a0 + 45.0) * Pos(0, 0, LUG[0] - 1) * extrude(make_face(Wire([Line((0, 0), (60, 0)),
                    ThreePointArc((60, 0), (60 * math.cos(math.radians(LUG[3] / 2)), 60 * math.sin(math.radians(LUG[3] / 2))),
                                  (60 * math.cos(math.radians(LUG[3])), 60 * math.sin(math.radians(LUG[3])))),
                    Line((60 * math.cos(math.radians(LUG[3])), 60 * math.sin(math.radians(LUG[3]))), (0, 0))])), LUG[1] - LUG[0] + 2)
        pot += lug
    # the spout's bore, from just outside the body's wall to the tip, cut square at the lip; the strainer through
    # the wall between the bore and the pot
    frame = on_path(SPOUT_PATH)
    s_out = crossing(revolved(PROFILE), frame)                               # where the path leaves the body
    pot -= loft_along(BORE, frame, s_range=(s_out - 1.0, 100.0 + 2.0))          # into the wall: the strainer is what is left
    o, ex, ey = (np.array(v) for v in frame(s_out))
    t = np.cross(ex, ey)
    t /= np.linalg.norm(t)
    for (u, v) in STRAINER:
        c = o + u * ex + v * ey - 8.0 * t
        pot -= Plane(origin=tuple(c), z_dir=tuple(t)) * Cylinder(STRAINER_D / 2, 9.0, align=C)
    return pot


def strainer_points():
    """the strainer holes' centres on the body's skin (for FEATURE_PURPOSE)"""
    frame = on_path(SPOUT_PATH)
    o, ex, ey = (np.array(v) for v in frame(crossing(revolved(PROFILE), frame)))
    return [[round(float(x), 1) for x in o + u * ex + v * ey] for u, v in STRAINER]


POT_KEY = ("teapot_pot", 8, STRAINER_D, repr(STRAINER), repr(PROFILE), repr(SPOUT), repr(HANDLE), Z_LEDGE, R_NECK, R_OPEN, LUG, WALL,
           SPOUT_REACH, HANDLE_REACH)
pot = _sa.memo(POT_KEY, _pot, disk=True)

# ---- lid (own frame: axis z, resting on the ledge) ---------------------------------------------------------------
LID_GAP = 0.6
TAB = (98.0, 100.4, 2.2, 30.0)  # bayonet tabs: z from, z to, how far out from the skirt, angular width (deg)
lid = revolve(make_face(Wire([Line((0, 0, Z_LEDGE), (R_OPEN - LID_GAP, 0, Z_LEDGE)),
                              Line((R_OPEN - LID_GAP, 0, Z_LEDGE), (R_OPEN - LID_GAP, 0, Z_RIM + 0.5)),
                              Spline((R_OPEN - LID_GAP, 0, Z_RIM + 0.5), (26.0, 0, Z_RIM + 7.5), (10.0, 0, Z_RIM + 10.5),
                                     (0.0, 0, Z_RIM + 11.0), tangents=((-1, 0, 0.35), (-1, 0, 0))),
                              Line((0, 0, Z_RIM + 11.0), (0, 0, Z_LEDGE))])), Axis.Z, 360)
skirt = Pos(0, 0, TAB[0] - 1.0) * (Cylinder(R_NECK - LUG[2] - LID_GAP, Z_LEDGE - TAB[0] + 1.0, align=C)
                                   - Cylinder(R_NECK - LUG[2] - LID_GAP - 3.0, Z_LEDGE - TAB[0] + 1.0, align=C))
lid = lid + skirt
lid -= Pos(0, 0, TAB[0] - 2.0) * Cylinder(R_NECK - LUG[2] - LID_GAP - 3.0, Z_LEDGE - TAB[0] + 2.0 + 6.0, align=C)   # hollow underneath
knob = revolve(make_face(Wire([Line((0, 0, Z_RIM + 9.0), (7.0, 0, Z_RIM + 9.0)),
                               Spline((7.0, 0, Z_RIM + 9.0), (5.0, 0, Z_RIM + 14.0), (9.0, 0, Z_RIM + 20.0), (0.0, 0, Z_RIM + 23.0),
                                      tangents=((0, 0, 1), (-1, 0, 0))),
                               Line((0, 0, Z_RIM + 23.0), (0, 0, Z_RIM + 9.0))])), Axis.Z, 360)
lid = lid + knob
lid -= Pos(22.0, 0, Z_RIM - 2.0) * Cylinder(1.5, 15.0, align=C)               # steam hole: it pours without glugging
for a0 in (0.0, 180.0):                                                         # the bayonet tabs (in the lugs' gaps at 0)
    r_in = R_NECK - LUG[2] - LID_GAP - 0.5
    tab = Pos(0, 0, TAB[0]) * (Cylinder(R_NECK - 0.5, TAB[1] - TAB[0], align=C) - Cylinder(r_in, TAB[1] - TAB[0], align=C))
    w = math.radians(TAB[3])
    tab &= Rot(0, 0, a0 + 45.0 + LUG[3] + 10.0) * Pos(0, 0, TAB[0] - 1) * extrude(make_face(Wire([Line((0, 0), (60, 0)),
           ThreePointArc((60, 0), (60 * math.cos(w / 2), 60 * math.sin(w / 2)), (60 * math.cos(w), 60 * math.sin(w))),
           Line((60 * math.cos(w), 60 * math.sin(w)), (0, 0))])), TAB[1] - TAB[0] + 2)
    lid += tab
lid = edge_break(lid, 1.0, keep=touching(pot))      # the rim a potter rounds; its seat on the gallery stays true
lid = Rot(0, 0, -LID_TURN) * lid                                                # turned clockwise, as one closes a lid

parts = {"pot": pot, "lid": lid}
if os.environ.get("TEAPOT_SECTION") == "1":           # a section for renders: the near half (y < 0) cut away
    parts = {n: p_ & Pos(0, 100.0, 0) * Box(600.0, 200.0, 600.0) for n, p_ in parts.items()}


def RENDER_POSE(pose):
    """For pbr_render --numeric: the lid turned to pose["LID_TURN"] about the pot's axis"""
    a = math.radians(-(float(pose.get("LID_TURN", LID_TURN)) - LID_TURN))
    return {"moves": {"lid": [[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]}}

# ---- function -----------------------------------------------------------------------------------------------------
# capacity: the cavity below the gallery ledge (what it holds filled to the ledge)
_cav_full = revolved([(WALL, 47.0 - WALL), (14.0, 64.0 - WALL), (32.0, 76.0 - WALL), (55.0, 81.0 - WALL),
                      (78.0, 77.0 - WALL), (96.0, 66.0 - WALL), (Z_LEDGE - 4.0, R_NECK + 4.0), (Z_LEDGE, R_NECK)])
CAPACITY_ML = round(_cav_full.volume / 1000.0)
SPOUT_LIP_Z = round(float((SPOUT_PATH @ 1.0).Z) - 7.6, 1)                    # the lip's lowest point, near enough
# lid lock: the angular overlap of each tab with the lug it turns under (deg)
_tab0 = (45.0 + LUG[3] + 10.0 - LID_TURN) % 360.0                            # the tab's start angle, turned
_lug_spans = [(45.0, 45.0 + LUG[3]), (225.0, 225.0 + LUG[3])]
LOCK_DEG = round(max(max(0.0, min(_tab0 + TAB[3], b) - max(_tab0, a)) for a, b in _lug_spans), 1)
OUTPUTS = {"capacity_ml": CAPACITY_ML, "spout_lip_above_fill_mm": round(SPOUT_LIP_Z - Z_LEDGE, 1), "lid_lock_deg": LOCK_DEG,
           "lid_turn_deg": LID_TURN}
REQUIRE = [{"output": "capacity_ml", "min": 900, "why": "four to five cups"},
           {"output": "spout_lip_above_fill_mm", "min": 5.0, "why": "filled to the gallery it does not run out of the spout"},
           {"output": "lid_lock_deg", "min": 15.0, "when": {"LID_TURN": 40.0}, "why": "turned home, both tabs are under their lugs: it stays on when tipped"},
           {"output": "lid_lock_deg", "max": 0.0, "when": {"LID_TURN": 0.0}, "why": "lined up, it lifts straight out"}]
MOTION = [{"param": "LID_TURN", "range": [0.0, 40.0], "steps": 4, "unit": "deg"}]
JOINS = [["lid", "pot", "snap-fit (bayonet: two tabs under two lugs)"]]
SUPPORT = {"feet": ["pot"], "margin": 10}
MATERIALS = {"pot": "porcelain, glazed", "lid": "porcelain, glazed"}
PROCESS = {"pot": "cast", "lid": "cast"}
DENSITY = {"pot": 2.4, "lid": 2.4}
COLORS = {"pot": "#7fae9c", "lid": "#7fae9c"}
FEATURE_PURPOSE = {"lid": [{"d": 3.0, "for": "steam hole: air in as tea pours out"}],
                   "pot": [{"at": p_, "for": "strainer hole between the pot and the spout's bore"} for p_ in strainer_points()]
                          + [{"at": [round(v, 1) for v in tuple(SPOUT_PATH @ 1.0)], "for": "the spout's mouth: the tea pours out here"}]}
print("capacity ml", CAPACITY_ML, "| spout lip above the fill line mm", round(SPOUT_LIP_Z - Z_LEDGE, 1), "| lock deg", LOCK_DEG)
result = Compound(children=list(parts.values()))
