# DESIGN SPEC: SPORTS_BOTTLE - a 750 ml Tritan sports bottle: screw lid with a silicone gasket, a drinking spout and a
# hinged flip hood that seals the spout and snaps shut.
# World: Z up, the bottle axis = Z, the base at z = 0, the spout and the latch at the front (+Y), the hinge at the back.
#   body   : 74 mm OD Tritan, 2.2 mm wall, a gentle grip waist, R6 heel, short shoulder into a 54 mm wide-mouth finish
#            (1.25-turn, 4 mm pitch thread, 49 mm bore: wide enough for ice cubes and a bottle brush).
#   lid    : polypropylene, 63 mm OD ribbed skirt, internal thread on the bottle's helix half a pitch up; a 1.6 mm
#            silicone gasket in the lid is squeezed onto the lip when tight (REQUIRE: seals tight, vents a quarter turn
#            open). Unscrewing is a MOTION along the thread (LID_TURN 0 .. 360).
#            A plug ring under the top holds the gasket and centres the lid; a carry loop is moulded on the side.
#   spout  : 15 mm OD, 10 mm bore, 13 mm tall, offset 10 mm to the front so you drink over the rim.
#   hood   : polypropylene flip hood on a 3-knuckle hinge with a 3 mm stainless pin; a silicone pad in its roof presses on
#            the spout's lip when shut (REQUIRE: seals shut, clear open). A cantilever catch post on the lid snaps a nub
#            into a groove in the hood's front wall (sized with cantilever_snap); a thumb tab at the front lifts it.
#            Opening is a MOTION about the hinge (FLIP 0 .. 135).
#   ASSUMED: wall thicknesses, thread form, gasket and pad free thicknesses (typical moulded-bottle values, no
#            reference product measured).

import math
from build123d import *
from pcad import *

# ---- body --------------------------------------------------------------------------------------------------------
R_BODY, R_WAIST, Z_WAIST = 37.0, 35.6, 95.0     # grip waist: 1.4 mm in at mid height
R_HEEL, WALL, BASE_T = 6.0, 2.2, 2.6
Z_SH, Z_NECK = 186.0, 205.0                     # shoulder: body radius -> neck
R_F = 27.0                                       # finish (thread root) radius
Z_LIP = 222.0
R_BORE = R_F - 2.5                               # mouth bore radius (49 mm)
THREAD_H, THREAD_P, THREAD_Z0, THREAD_TURNS = 1.2, 4.0, 209.0, 1.25

# ---- lid ---------------------------------------------------------------------------------------------------------
LID_R, LID_BORE = 31.5, R_F + THREAD_H + 0.3    # skirt OD, bore clears the bottle's thread crests
GASKET_T = 1.2                                   # modelled (squeezed) thickness: lip to lid underside when tight
GASKET_FREE = 1.6                                # ASSUMED free thickness of the silicone gasket
LID_TOP_T = 3.0
Z_U = Z_LIP + GASKET_T                           # lid underside
Z_T = Z_U + LID_TOP_T                            # lid top face
Z_SKIRT = 206.5                                  # skirt bottom (clears the shoulder)
N_RIBS = 36
PLUG_R, PLUG_H = R_BORE - 0.3, 3.0               # plug ring: 0.3 inside the mouth bore, 3 mm into the mouth
LOOP_L = 17.0                                    # carry loop reach beyond the skirt

# ---- spout -------------------------------------------------------------------------------------------------------
SP_Y, SP_R, SP_RI, SP_H = 10.0, 7.5, 5.0, 13.0
Z_SP = Z_T + SP_H                                # spout lip

# ---- hood + hinge ------------------------------------------------------------------------------------------------
PAD_T, PAD_FREE = 1.0, 1.4                       # silicone pad: modelled / ASSUMED free thickness
HOOD_WALL, HOOD_W = 2.0, 22.0                    # hood wall, outer width (x)
HOOD_Y0, HOOD_Y1 = -9.0, 21.0                    # hood outer extent (y): rear wall, front wall
ROOF_Y0 = -1.0                                   # where the roof starts sloping down to the hinge
HOOD_Z0 = Z_T + 0.3                              # hood rim, 0.3 above the lid top
HOOD_ROOF = Z_SP + PAD_T                         # hood ceiling
HOOD_TOP = HOOD_ROOF + 2.0
HINGE_OD, HINGE_PIN, HINGE_L = 7.0, 3.0, 22.0
HINGE_Y = HOOD_Y0 - HINGE_OD / 2 - 0.6            # hinge axis just behind the hood's rear wall
HINGE_Z = Z_T + HINGE_OD / 2
FLIP = 0.0                                       # deg the hood is open (MOTION 0 .. 135)
LID_TURN = 0.0                                   # deg the lid is unscrewed from tight (MOTION 0 .. 360)

# ---- latch (cantilever catch post on the lid, nub into a groove in the hood's front wall) -------------------------
POST_Y, POST_T, POST_W, POST_H = HOOD_Y1 + 0.3, 1.3, 8.0, 8.0
NUB_REACH, NUB_Z = 0.5, Z_T + POST_H - 1.0     # nub tip 0.5 into the hood wall's line, at the post's free end
SNAP = cantilever_snap(t=POST_T, w=POST_W, L=POST_H - 1.0, y=NUB_REACH, E=1300.0, allow_strain=0.06)   # PP


def _profile(r_side, r_heel, z_base, r_neck, z_neck, tail):
    """a bottle wall as (r, z) segments: base line, heel arc, cosine grip waist (spline), shoulder (spline), finish"""
    dip = R_BODY - R_WAIST
    waist = [(r_side - dip * 0.5 * (1 - math.cos(2 * math.pi * k / 12)), 20.0 + 150.0 * k / 12) for k in range(13)]
    shoulder = [(r_neck + (r_side - r_neck) * (0.5 + 0.5 * math.cos(math.pi * k / 8)), Z_SH + (z_neck - Z_SH) * k / 8)
                for k in range(9)]
    c = (r_side - r_heel, z_base + r_heel)
    s45 = math.sqrt(0.5)
    return [("line", [(0.0, z_base), (c[0], z_base)]),
            ("arc", [(c[0], z_base), (c[0] + r_heel * s45, c[1] - r_heel * s45), (r_side, c[1])]),
            ("line", [(r_side, c[1]), waist[0]]),
            ("spline", waist),
            ("line", [waist[-1], shoulder[0]]),
            ("spline", shoulder),
            ("line", [shoulder[-1]] + tail)]


def body_outer():
    return _profile(R_BODY, R_HEEL, 0.0, R_F, Z_NECK, [(R_F, Z_LIP - 0.8), (R_F - 0.8, Z_LIP), (R_BORE, Z_LIP)])


def body_inner():
    return _profile(R_BODY - WALL, 3.0, BASE_T, R_BORE, Z_NECK + 1.0, [(R_BORE, Z_LIP + 1.0)])


def lathe(segs):
    end = segs[-1][1][-1]
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                for kind, pts in segs:
                    if kind == "line":
                        Polyline(*pts)
                    elif kind == "arc":
                        ThreePointArc(*pts)
                    else:                                  # vertical at both ends: flows into the straight runs
                        Spline(*pts, tangents=[(0, 1), (0, 1)])
                Polyline(end, (0.0, end[1]), segs[0][1][0])
            make_face()
        revolve(axis=Axis.Z)
    return bp.part


def thread(r_root, z0, turns, h, pitch, inward=False):
    """helical ridge: a trapezoid swept along a helix at the root radius, outward (bottle) or inward (lid)"""
    helix = Helix(pitch, turns * pitch, r_root, center=(0, 0, z0))
    s = -1.0 if inward else 1.0
    prof = Plane(origin=(r_root, 0, z0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    with BuildSketch(prof) as sk:
        Polygon((-0.2 * s, -0.9), (s * h, -0.35), (s * h, 0.35), (-0.2 * s, 0.9), align=None)
    return sweep(sk.sketch, path=helix, is_frenet=True)


# ---- body ----
body = lathe(body_outer()) - lathe(body_inner())
body += thread(R_F - 0.1, THREAD_Z0, THREAD_TURNS, THREAD_H + 0.1, THREAD_P)
body = unify(body)

# ---- lid ----
lid = Pos(0, 0, Z_SKIRT) * Cylinder(LID_R, Z_T - Z_SKIRT, align=(Align.CENTER, Align.CENTER, Align.MIN))
lid -= Pos(0, 0, Z_SKIRT - 0.1) * Cylinder(LID_BORE, Z_U - Z_SKIRT + 0.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
lid = safe_fillet(lid, lid.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1], 2.0)          # top outer edge
lid = safe_fillet(lid, lid.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[0]
                  .filter_by(lambda e: e.radius > LID_R - 0.1), 0.8)                              # skirt bottom
rib = Box(1.0, 1.4, Z_T - Z_SKIRT - 6.0, align=(Align.MIN, Align.CENTER, Align.MIN))
rib = safe_fillet(rib, rib.edges().filter_by(Axis.Z).group_by(Axis.X)[-1], 0.45)
lid = lid.fuse(*[Pos(0, 0, Z_SKIRT + 2.0) * Rot(0, 0, 360.0 * k / N_RIBS) * Pos(LID_R - 0.2, 0, 0) * rib
                 for k in range(N_RIBS)])                                                         # grip ribs
lid += thread(LID_BORE + 0.1, THREAD_Z0 + THREAD_P / 2, THREAD_TURNS, LID_BORE - (R_F + 0.45), THREAD_P, inward=True)
# spout: a tube up from the top, bored through the top plate, lip rounded
spout = Pos(0, SP_Y, Z_T - 0.5) * Cylinder(SP_R, SP_H + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
spout = safe_fillet(spout, spout.edges().group_by(Axis.Z)[-1], 1.5)
lid = blend_union(lid, spout, 1.5)
lid -= Pos(0, SP_Y, Z_U - 1.0) * Cylinder(SP_RI, Z_SP - Z_U + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
# hinge: the lid carries the two outer knuckles on a web down to the top plate
kn_lid, kn_hood, pin = hinge_knuckles(HINGE_L, 3, HINGE_OD, HINGE_PIN, gap=0.4, clearance_b=0.3)
HINGE = Pos(0, HINGE_Y, HINGE_Z)
k = (HINGE_L - 0.4 * 2) / 3
for sx in (-1, 1):
    web = Pos(sx * (HINGE_L / 2 - k / 2), HINGE_Y, Z_T - 0.5) * Box(k, HINGE_OD - 1.0, HINGE_OD / 2 + 0.5,
                                                                      align=(Align.CENTER, Align.CENTER, Align.MIN))
    lid += web
lid += HINGE * kn_lid
lid -= HINGE * along(Cylinder(HINGE_PIN / 2, HINGE_L + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)), "+X",
                     (-HINGE_L / 2 - 1.0, 0, 0))                                               # pin bore through the webs
# latch post: a cantilever at the front with a nub pointing back at the hood
post = Pos(0, POST_Y + POST_T / 2, Z_T - 0.5) * Box(POST_W, POST_T, POST_H + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
post = safe_fillet(post, post.edges().group_by(Axis.Z)[-1].filter_by(Axis.X), 0.6)
nub = Pos(0, POST_Y, NUB_Z) * Rot(0, 90, 0) * Cylinder(NUB_REACH + 0.3, POST_W - 1.0)
nub = nub & (Pos(0, POST_Y - 2.0, NUB_Z) * Box(POST_W, 2.0, 4.0, align=(Align.CENTER, Align.MIN, Align.CENTER)))
lid = blend_union(lid, post + nub, 0.8)
# plug ring under the top: the gasket is stretched over it, and it centres the lid in the mouth
lid += Pos(0, 0, Z_U - PLUG_H) * (Cylinder(PLUG_R, PLUG_H + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
                                  - Cylinder(PLUG_R - 1.2, PLUG_H + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)))
# carry loop on the side (+X), clear of the hood's swing: a moulded strap with a finger / carabiner hole
LOOP_OUT, LOOP_W = [(LID_R - 2.0, Z_SKIRT + 1.5), (LID_R + LOOP_L, Z_SKIRT + 1.5), (LID_R + LOOP_L, Z_T - 2.5),
                    (LID_R - 2.0, Z_T - 2.5)], 6.0
loop = rounded_profile(LOOP_OUT, [0, 6.0, 6.0, 0], LOOP_W / 2, plane=Plane.XZ, both=True)
loop -= rounded_profile([(LID_R + 0.5, Z_SKIRT + 4.5), (LID_R + LOOP_L - 3.0, Z_SKIRT + 4.5),
                         (LID_R + LOOP_L - 3.0, Z_T - 5.5), (LID_R + 0.5, Z_T - 5.5)], [1.0, 3.5, 3.5, 1.0],
                        LOOP_W, plane=Plane.XZ, both=True)
loop = safe_fillet(loop, loop.edges().filter_by(Axis.Y, reverse=True), 1.2)
lid = blend_union(lid, loop, 1.0)
lid = unify(lid)

# ---- hood ----
# the cavity: side profile (y, z) flat over the spout pad and sloping down to the hinge at the back, intersected with
# the rounded plan outline; the shell is the cavity offset outward by the wall (every outside edge comes out rounded
# by the wall + the cavity's radius), trimmed flat at the rim
hx, y0, y1, w = HOOD_W / 2, HOOD_Y0, HOOD_Y1, HOOD_WALL
SIDE_IN = [(y0 + w, HOOD_Z0 - 0.1), (y1 - w, HOOD_Z0 - 0.1), (y1 - w, HOOD_ROOF), (ROOF_Y0 - 0.5, HOOD_ROOF),
           (y0 + w, HINGE_Z + 1.0)]
side_in = rounded_profile(SIDE_IN, [0, 0, 1.0, 4.0, 1.0], 2 * hx - 2 * w, plane=Plane.YZ.offset(-hx + w))
plan_in = rounded_profile([(-hx + w, y0 + w), (hx - w, y0 + w), (hx - w, y1 - w), (-hx + w, y1 - w)],
                          [1.0, 1.0, 6.0, 6.0], HOOD_TOP - HOOD_Z0 + 2.0, plane=Plane.XY.offset(HOOD_Z0 - 1.0))
cavity = side_in & plan_in
shell = offset(cavity, amount=w, kind=Kind.ARC)
hood = (shell & Pos(0, 0, HOOD_Z0) * Box(4 * hx, 4 * (y1 - y0), 40.0, align=(Align.CENTER, Align.CENTER, Align.MIN))) - cavity
# hinge knuckle + web to the rear wall (only between the lid's knuckles)
hood += HINGE * kn_hood
hood += Pos(0, (HINGE_Y + y0 + 1.0) / 2, HINGE_Z) * Box(k - 0.2, y0 + 1.0 - HINGE_Y, HINGE_OD - 1.4)
# thumb tab at the front, under the nose
tab = rounded_profile([(-7.0, y1 - 2.0), (7.0, y1 - 2.0), (7.0, y1 + 4.5), (-7.0, y1 + 4.5)], [0, 0, 3.0, 3.0], 1.8,
                      plane=Plane.XY.offset(HOOD_TOP - 5.0))
hood = blend_union(hood, tab, 1.0)
# latch groove in the front wall, where the post's nub sits when shut
hood -= Pos(0, y1, NUB_Z) * Box(POST_W + 0.6, 2 * (NUB_REACH + 0.25), 2 * (NUB_REACH + 0.3) + 0.6)
hood -= HINGE * along(Cylinder(HINGE_PIN / 2 + 0.15, HINGE_L, align=(Align.CENTER, Align.CENTER, Align.MIN)), "+X",
                      (-HINGE_L / 2, 0, 0))                                                    # running fit on the pin
hood = unify(hood)
pad = Pos(0, SP_Y, Z_SP) * Cylinder(SP_R + 0.5, PAD_T, align=(Align.CENTER, Align.CENTER, Align.MIN))
pad_retainer = Pos(0, SP_Y, Z_SP + PAD_T * 0.3) * Cylinder(SP_R + 1.7, HOOD_ROOF - Z_SP - PAD_T * 0.3,
                                                           align=(Align.CENTER, Align.CENTER, Align.MIN))
pad_retainer -= Pos(0, SP_Y, Z_SP) * Cylinder(SP_R + 0.5, PAD_T + 0.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
hood = unify(hood + pad_retainer)

gasket = Pos(0, 0, Z_LIP) * Cylinder(LID_BORE - 0.05, GASKET_T, align=(Align.CENTER, Align.CENTER, Align.MIN))
gasket -= Pos(0, 0, Z_LIP - 0.1) * Cylinder(PLUG_R, GASKET_T + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))

# ---- poses ----
FLIP_POSE = HINGE * Rot(FLIP, 0, 0) * Pos(0, -HINGE_Y, -HINGE_Z)       # front of the hood swings up and back
LIFT = LID_TURN / 360.0 * THREAD_P                                      # the lid rides the right-hand thread
LID_POSE = Pos(0, 0, LIFT) * Rot(0, 0, LID_TURN)                         # unscrewing = anticlockwise from above (+Z)
parts = {"body": body,
         "lid": LID_POSE * lid,
         "gasket": LID_POSE * gasket,
         "hood": LID_POSE * FLIP_POSE * hood,
         "pad": LID_POSE * FLIP_POSE * pad,
         "pin_hinge": LID_POSE * HINGE * pin}

# ---- function ----
# pad squeeze on the spout lip: the pad moves off the lip by the chord of its arc about the hinge
pad_lift = 2.0 * math.hypot(SP_Y - HINGE_Y, Z_SP - HINGE_Z) * math.sin(math.radians(FLIP) / 2)
OUTPUTS = {"gasket_squeeze_mm": round(GASKET_FREE - (GASKET_T + LIFT), 3),
           "spout_pad_squeeze_mm": round(PAD_FREE - (PAD_T + pad_lift), 3),
           "thread_overlap_mm": round((R_F + THREAD_H) - (R_F + 0.45), 3),
           "spout_clear_mm": round(SP_Y - SP_R - (FLIP_POSE * hood).bounding_box(optimal=True).max.Y, 2)}   # hood behind the spout
REQUIRE = [{"output": "gasket_squeeze_mm", "min": 0.3, "when": {"LID_TURN": 0}, "why": "tight, the gasket seals the lip"},
           {"output": "gasket_squeeze_mm", "max": 0.0, "when": {"LID_TURN": 90}, "why": "a quarter turn open, it vents"},
           {"output": "thread_overlap_mm", "min": 0.6, "why": "the lid cannot be pulled off the thread"},
           {"output": "spout_pad_squeeze_mm", "min": 0.3, "when": {"FLIP": 0}, "why": "shut, the pad seals the spout"},
           {"output": "spout_clear_mm", "min": 10.0, "when": {"FLIP": 135}, "why": "open, the hood is out of the way of the mouth"}]
MOTION = [{"param": "FLIP", "range": [0.0, 135.0], "steps": 5, "unit": "deg"},
          {"param": "LID_TURN", "range": [0.0, 360.0], "steps": 4, "unit": "deg"}]
SNAP_PAIRS = [("hood", "lid")]
JOINTS = [{"part": "hood", "axis": [[0, HINGE_Y, HINGE_Z], [1, 0, 0]], "range": [0, 135], "carry": ["pad"]}]
JOINS = [["gasket", "lid", "press fit (gasket stretched over the lid's plug ring)"],
         ["pad", "hood", "press fit (pad held under the retainer ring)"],
         ["lid", "body", "press fit (screw thread)"]]
PURCHASED = ["pin_hinge"]
PROCESS = {"body": "molded", "lid": "molded", "hood": "molded", "gasket": "molded", "pad": "molded"}
MATERIALS = {"body": "Tritan copolyester", "lid": "polypropylene", "hood": "polypropylene",
             "gasket": "silicone 50A", "pad": "silicone 50A", "pin_hinge": "stainless 304"}
DENSITY = {"body": 1.18, "lid": 0.91, "hood": 0.91, "gasket": 1.15, "pad": 1.15, "pin_hinge": 7.9}
COLORS = {"body": "#bfe3ee", "lid": "#2b3440", "hood": "#ff6a3d", "gasket": "#e8e8e2", "pad": "#e8e8e2",
          "pin_hinge": "#b8bcc2"}
SPEC = {"size": [R_BODY + LID_R + LOOP_L, 2 * R_BODY, HOOD_TOP]}           # the carry loop sticks out on +X
FEATURE_PURPOSE = {"lid": [{"d": 2 * SP_RI, "for": "drinking spout bore (you drink through it; the hood pad seals its lip)"},
                           {"at": [0.0, POST_Y, NUB_Z], "for": "latch catch post holding the hood shut"}],
                   "hood": [{"at": [0.0, HOOD_Y1 + 3.0, HOOD_TOP - 2.5], "for": "thumb tab to flip the hood open"}]}
DRAWING_NOTES = {"lid": ["THREAD 1.25 TURNS, PITCH 4, RH, ON THE BOTTLE'S HELIX", "PP, 36 GRIP RIBS"],
                 "hood": [f"LATCH: CANTILEVER NUB 0.5, STRAIN {SNAP['strain'] * 100:.1f} %, OPEN {SNAP['remove_N']:.1f} N"]}
VOLUME_ML = round(lathe(body_inner()).volume / 1000.0)
print("capacity to the brim (ml):", VOLUME_ML, "| latch:", {k_: round(v, 3) for k_, v in SNAP.items()})
result = Compound(children=list(parts.values()))
