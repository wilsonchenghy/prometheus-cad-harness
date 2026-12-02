# DESIGN SPEC: GLASS_BOTTLE - a 0.5 L glass water bottle with a green screw cap, modelled from a product photo.
# World: Z up, the bottle axis = Z, the base at z = 0.
# Dimensions are ASSUMED from the photo's proportions (the photo has no scale): body 72 mm across sets the scale
# (0.32 mm per pixel), which gives ~216 mm overall with the cap and ~0.5 L to the brim.
#   body     : straight, 72 mm OD, rounded heel (R8) into a flat base; 3 mm soda-lime glass wall, 6 mm base.
#   shoulder : the long milk-bottle S shoulder, a smooth blend from the body (z 125) into the neck (z 180).
#   finish   : wide mouth: neck ring 45 mm (the band visible under the cap), a 42 mm threaded finish (1.5 turns,
#              4 mm pitch), 36 mm bore.
#   cap      : 48.8 x 29 mm polypropylene, smooth skirt, 2.5 mm top with a moulding gate dimple; internal thread on the
#              same helix as the bottle's, half a pitch up, clearing it radially and axially.
#   function : the cap screws on along the thread (MOTION CAP_TURN 540 -> 0 deg, clear at every angle); tight, the lip
#              squeezes a 0.7 mm LDPE liner by 0.2 mm (seals); a quarter turn open it vents (REQUIRE checks all three).
#   not modelled: the embossed lettering on the base.

import math
from build123d import *
from pcad import *

H_TOTAL = 216.0
R_BODY, Z_HEEL, R_HEEL = 36.0, 0.0, 8.0
Z_SHOULDER, Z_NECK = 125.0, 180.0      # the long S shoulder (58 % .. 84 % of the height)
R_NECK = 21.0                       # wide-mouth neck (0.59 x the body in the photo)
R_RING, Z_RING = 22.6, (180.0, 186.0)
R_FINISH, Z_LIP = 21.0, 213.0       # threaded finish root radius, glass lip
THREAD_H, THREAD_P, THREAD_Z0, THREAD_TURNS = 1.0, 4.0, 193.0, 1.5
WALL, BASE_T, R_BORE = 3.0, 6.0, 18.0
N_SH = 40                           # shoulder segments (fine enough not to read as bands)
CAP_R, CAP_H, CAP_TOP = 24.4, 29.0, 2.5   # 0.68 x the body across, as photographed
CAP_Z0 = H_TOTAL - CAP_H            # cap skirt bottom
CAP_TURN = 0.0                      # deg the cap is unscrewed from tight (MOTION: 0 .. 540, 1.5 turns, onto the thread)
LINER_FREE = 0.7                    # LDPE liner thickness before it is squeezed (ASSUMED typical)
CAP_BORE = R_FINISH + THREAD_H + 0.3   # clears the bottle's thread crests


def outer_profile():
    """(r, z) points of the glass outside, base centre to lip, smooth through the shoulder"""
    pts = [(0.0, 0.0), (R_BODY - R_HEEL, 0.0)]
    for k in range(1, 16):                                      # heel arc
        a = math.radians(90.0 * k / 16)
        pts.append((R_BODY - R_HEEL + R_HEEL * math.sin(a), R_HEEL - R_HEEL * math.cos(a)))
    pts.append((R_BODY, R_HEEL))
    pts.append((R_BODY, Z_SHOULDER))
    for k in range(1, N_SH):                                    # shoulder: smooth cosine blend body -> neck
        t = k / N_SH
        r = R_NECK + (R_BODY - R_NECK) * (0.5 + 0.5 * math.cos(math.pi * t))
        pts.append((r, Z_SHOULDER + (Z_NECK - Z_SHOULDER) * t))
    pts += [(R_NECK, Z_NECK), (R_RING, Z_RING[0] + 1.0), (R_RING, Z_RING[1] - 1.0), (R_FINISH, Z_RING[1] + 1.0),
            (R_FINISH, Z_LIP - 1.0), (R_FINISH - 1.0, Z_LIP)]
    return pts


def inner_profile():
    pts = [(0.0, BASE_T), (R_BODY - WALL - R_HEEL / 2, BASE_T)]
    for k in range(1, 6):
        a = math.radians(90.0 * k / 6)
        pts.append((R_BODY - WALL - R_HEEL / 2 + R_HEEL / 2 * math.sin(a), BASE_T + R_HEEL / 2 - R_HEEL / 2 * math.cos(a)))
    pts.append((R_BODY - WALL, Z_SHOULDER))
    for k in range(1, N_SH):
        t = k / N_SH
        r = R_BORE + (R_BODY - WALL - R_BORE) * (0.5 + 0.5 * math.cos(math.pi * t))
        pts.append((r, Z_SHOULDER + (Z_NECK - Z_SHOULDER) * t))
    pts += [(R_BORE, Z_NECK), (R_BORE, Z_LIP + 1.0), (0.0, Z_LIP + 1.0)]
    return pts


def lathe(pts):
    """revolve a smooth (r, z) profile: a spline through the curved run, lines on the axis and the flats"""
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(*(pts + ([] if pts[-1][0] == 0.0 else [(0.0, pts[-1][1])])), close=True)
            make_face()
        revolve(axis=Axis.Z)
    return bp.part


def thread(r_root, z0, turns, h, pitch, inward=False):
    """helical thread ridge: a trapezoid swept along a helix at the root radius (outward), or a ridge on a bore
    (inward)"""
    height = turns * pitch
    helix = Helix(pitch, height, r_root, center=(0, 0, z0))
    s = -1.0 if inward else 1.0
    prof = Plane(origin=(r_root, 0, z0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    with BuildSketch(prof) as sk:
        Polygon((-0.2 * s, -0.9), (s * h, -0.35), (s * h, 0.35), (-0.2 * s, 0.9), align=None)
    return sweep(sk.sketch, path=helix, is_frenet=True)


glass = lathe(outer_profile()) - lathe(inner_profile())
glass += thread(R_FINISH - 0.1, THREAD_Z0, THREAD_TURNS, THREAD_H + 0.1, THREAD_P)
bottle = unify(glass)

cap = Pos(0, 0, CAP_Z0) * Cylinder(CAP_R, CAP_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
cap -= Pos(0, 0, CAP_Z0 - 0.1) * Cylinder(CAP_BORE, CAP_H - CAP_TOP + 0.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
cap = safe_fillet(cap, cap.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1], 1.5)       # top outer edge
cap += thread(CAP_BORE + 0.1, THREAD_Z0 + THREAD_P / 2, THREAD_TURNS, CAP_BORE - (R_FINISH + 0.35), THREAD_P, inward=True)
cap -= Pos(0, 0, H_TOTAL - 0.4) * Sphere(1.2)                                                   # moulding gate dimple

# the seal: a 0.5 mm LDPE liner in the cap, pressed onto the glass lip when the cap is tight (the lip stops 0.5 under the
# cap's top: without the liner nothing seals)
liner = Pos(0, 0, Z_LIP) * (Cylinder(CAP_BORE - 0.05, H_TOTAL - CAP_TOP - Z_LIP, align=(Align.CENTER, Align.CENTER, Align.MIN)))
# the cap screws along the thread's own helix (right hand): turned CAP_TURN deg open, it has risen CAP_TURN / 360 pitches
LIFT = CAP_TURN / 360.0 * THREAD_P
CAP_POSE = Pos(0, 0, LIFT) * Rot(0, 0, CAP_TURN)
parts = {"bottle": bottle, "cap": CAP_POSE * unify(cap), "liner": CAP_POSE * liner}
GAP0 = H_TOTAL - CAP_TOP - Z_LIP                                  # lip to the cap's underside when tight (0.5)
CREST_R, RIDGE_R = R_FINISH + THREAD_H, R_FINISH + 0.45           # bottle thread crest, cap thread ridge tip
OUTPUTS = {"liner_squeeze_mm": round(LINER_FREE - (GAP0 + LIFT), 3),          # > 0: the lip presses into the liner
           "thread_overlap_mm": round(CREST_R - RIDGE_R, 3),                   # radial bite of the cap on the thread
           "cap_lift_mm": round(LIFT, 3)}
REQUIRE = [{"output": "liner_squeeze_mm", "min": 0.1, "when": {"CAP_TURN": 0}, "why": "tight, the liner seals the lip"},
           {"output": "liner_squeeze_mm", "max": 0.0, "when": {"CAP_TURN": 90}, "why": "a quarter turn open, it vents"},
           {"output": "thread_overlap_mm", "min": 0.5, "why": "the cap cannot be pulled off the thread"}]
MOTION = {"param": "CAP_TURN", "range": [0.0, 540.0], "steps": 6, "unit": "deg"}
PURCHASED = ["liner"]
JOINS = [["cap", "bottle", "screw thread (continuous, 1.5 turns)"],
         ["liner", "cap", "press fit (the liner disc in the cap bore, 0.05 mm radial)"]]
VOLUME_ML = round(lathe(inner_profile()).volume / 1000.0)          # to the brim (printed with the build)
MATERIALS = {"bottle": "soda-lime glass", "cap": "polypropylene", "liner": "LDPE"}
DENSITY = {"bottle": 2.5, "cap": 0.91, "liner": 0.92}
COLORS = {"bottle": "#d9ece6", "cap": "#1f8f55", "liner": "#f2f2ee"}
SPEC = {"size": [2 * R_BODY, 2 * R_BODY, H_TOTAL]}
FEATURE_PURPOSE = {"cap": [{"at": [0.0, 0.0, H_TOTAL], "for": "moulding gate mark (as on the product)"}],
                   "bottle": [{"d": 2 * R_BORE, "for": "the bottle's mouth (you fill and drink through it)"}]}
print("capacity to the brim (ml):", VOLUME_ML)
result = Compound(children=list(parts.values()))
