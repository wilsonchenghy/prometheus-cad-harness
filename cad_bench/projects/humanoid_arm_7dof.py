# DESIGN SPEC: humanoid 7-DOF leader arm (right arm), Feetech STS3215 servos as joint encoders.
# Kinematics (rest pose: arm hanging straight down; world X forward, Y outward from the torso, Z up):
#   J1 shoulder pitch   (flexion/extension) : axis Y, servo inside the chest (torso mount)
#   J2 shoulder roll    (abduction)         : axis X, through J1 (spherical shoulder: J1, J2, J3 meet at one point)
#   J3 upper-arm yaw    (humeral rotation)  : axis Z (along the upper arm), through the same point
#   J4 elbow pitch                          : axis Y, UPPER_ARM below J2
#   J5 forearm roll                         : axis Z (along the forearm), intersects J4's plane
#   J6 wrist pitch                          : axis Y, FOREARM below J4
#   J7 gripper                              : crank on servo 7 drives two links; the jaws slide on an MGN7 rail;
#                                             the operator drives them through finger rings (squeeze / spread)
# Construction (SO-101 style): every joint is a printed fork (sts3215_fork) that grips its servo on both sides,
# on the horn and on the passive idler horn. The servo body sits in a U-channel holder (sts3215_holder) on the
# previous link, and each servo is oriented so its output axis IS the joint axis.
import math
import numpy as np
from build123d import *
from pcad import *

# ---- independent parameters ----
UPPER_ARM = 180.0          # J2 -> J4
FOREARM = 160.0            # J4 -> J6
FORK_REACH = 30.0          # fork bridge distance from its joint axis
FORK_T = 4.0               # fork arm thickness
BRIDGE_W = 14.0
BRIDGE_T = 6.0
BEAM_T = 10.0              # L-bracket web / leg thickness
BEAM_W = 31.2              # band width = holder width: the band runs flush into the holder sides (no 0.6 mm ledge)
BAND_T, BAND_R1, BAND_R2, BAND_RIM = 10.0, 11.0, 11.0, 2.0   # shoulder-roll / elbow band: thickness (10: the pitch servo's end cap swings
                                                             # just above it and the roll fork just below), centreline bend radii, rim round
TUBE_W, TUBE_WALL = 31.2, 4.0   # = holder width (no ledge where they meet); upper arm / forearm: closed box beam (cable conduit); 4 mm walls as on the SO-101
COLLAR_H = 14.0           # roll hub collar: the beam's spigot sits in it, 4 x M3 radial screws
SEAM_R = 3.0               # rounding where brackets, holders and forks meet (one sculpted piece, v10 #1)
CLEAR = 2.0                # clearance between parts that move relative to each other
TORSO_T = 8.0              # torso mounting plate
TORSO_GAP = 5.0            # J1 fork idler arm -> torso plate
TORSO_W, TORSO_H = 90.0, 110.0
SPACER = 6.0               # J1 yoke's outer arm -> servo-2 holder side (the J2 fork's arms swing past the yoke)
RAIL = "MGN7"              # gripper linear guide (pcad.MGN)
CRANK_R = 12.0             # gripper crank pin radius (R12 + L24: 35 mm opening, 85 mm rail = the torso plate width)
LINK_L = 24.0              # gripper link length (pin to pin); L/R = 2 as before, so the feel is the same
GRIP_OPEN = 25.0           # crank angle when fully open (deg): kept well away from toggle so the operator can
GRIP_CLOSE = 100.0         #   backdrive it evenly (jaw travel per crank degree varies only ~1.5x over the stroke)
GRIP_ANGLE = 25.0          # modelled crank angle; MOTION sweeps GRIP_OPEN..GRIP_CLOSE
JAW_T = 5.0                # jaw plate: 5 mm so the 4 mm pin insert is not backed by the carriage
PLATE_T = 4.0              # rail plate / top bridge
FINGER_W, FINGER_L = 18.0, 65.0   # fin-ray fingers (TPU)
RING_R_IN, RING_R_OUT = 12.0, 16.0   # operator finger rings: Ø24 hole (fits adult thumbs and fingers, owner's choice), 4 mm wall; squeeze to close, spread to open
MIN_JAW_GAP = 4.0

# ---- derived ----
MZ = STS3215["mount_z"]
PF = STS3215["passive_face"]
FORK_Z0, FORK_Z1 = -38.6 - FORK_T, MZ + FORK_T         # fork extent along its axis (STS3215["fork_z"] for FORK_T = 4)
FORK_MID = (FORK_Z0 + FORK_Z1) / 2                   # its centre in the joint frame (local z)
HOLDER_BACK = -STS3215["holder_back_x"]              # sts3215_holder back face distance from the axis
HOLDER_HALF = STS3215["holder_half_y"]               # holder half width
FORK_OUT = FORK_REACH + BRIDGE_T / 2                 # the fork's flat outer face (sts3215_fork)
PLUG_Z = 45.0                                        # bus plug + cable bend reach below the servo (sts3215(plug=True))
ROLL_DROP = FORK_OUT + CLEAR + max(-FORK_Z0, PLUG_Z) + 0.5   # pitch axis -> roll servo horn face: roll fork and plug clear the pitch link
# spherical shoulder (owner-approved concept docs/sketches/shoulder_spherical_concept.png): servo 1 lies inboard,
# inside the chest, with only its yoke coming out; servo 2 sits on the yoke's outer face with its axis through the
# shoulder centre; servo 3 hangs below on the same point. Everything that swings about J1 is then outboard of every
# static part, so each joint's limit is its own fork meeting its own servo (sweeps: J1 +-115, J2 -30..115, J3 +-110;
# J2 adduction stops where the J2 fork meets servo 1's holder corner, layout sheet E)
Y1 = TORSO_GAP - FORK_Z0                            # servo 1 horn plane (the yoke's idler arm clears the torso plate)
Y_YOKE = Y1 + FORK_Z1                               # the yoke's outer arm face
Y_C = Y_YOKE + SPACER + HOLDER_HALF                 # arm centre plane (y) through the shoulder centre

def convex_hull_2d(pts):
    """Monotone-chain convex hull of 2D points, counter-clockwise."""
    P = sorted(set((round(x, 4), round(y, 4)) for x, y in pts))
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in P:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]

def frame(origin, z_dir, x_dir):
    return Location(Plane(origin=origin, x_dir=x_dir, z_dir=z_dir))

# servo frames: local z = output axis (horn side), local -x = where the body goes
def pitch_frame(z):    # axis +Y (horn outward), body up, fork hangs down; fork centred on y = Y_C
    return frame((0, Y_C - FORK_MID, z), (0, 1, 0), (0, 0, -1))

def roll_frame(z):     # axis -Z (horn down), body toward -X; horn face at z
    return frame((0, Y_C, z), (0, 0, -1), (1, 0, 0))

Z1 = 0.0
Z2 = Z1                                             # spherical shoulder: J2 through J1
Z3 = Z2 - ROLL_DROP                                 # J3 horn face
Z4 = Z2 - UPPER_ARM
Z5 = Z4 - ROLL_DROP
Z6 = Z4 - FOREARM
Z7 = Z6 - (FORK_OUT + HOLDER_BACK) + 0.1

L1 = frame((0, Y1, Z1), (0, 1, 0), (1, 0, 0))      # J1: axis +Y, body lying toward -X, yoke reaching +X
L2 = frame((-FORK_MID, Y_C, Z2), (1, 0, 0), (0, 0, -1))  # J2: axis +X, body up; its fork centred on x = 0
L3 = roll_frame(Z3)
L4 = pitch_frame(Z4)
L5 = roll_frame(Z5)
L6 = pitch_frame(Z6)
L7 = frame((0, Y_C + 7.0, Z7), (0, -1, 0), (0, 0, -1))           # gripper servo: axis -Y, body up

fork = sts3215_fork(reach=FORK_REACH, arm_t=FORK_T, bridge_w=BRIDGE_W, bridge_t=BRIDGE_T)
# servos: 4 M2 case screws (2 per end: screw plate + horn tab), held down by the holder lips, as on the SO-101. No
# end caps: the screws alone locate the servo (critic r5 #1: the cap's screw holes left 0.4 mm ligaments)
# the holder's four long outer edges are rounded R2 (on its plain block, before the pocket and screw plate); a beam's
# corners loft from R5 at the collar down to this R2, so they run into the holder flush (one body: critic r5 #10)
HOLDER_EDGE_R = 2.0
holder = sts3215_holder(screw_plate=True, horn_tab=True, edge_r=HOLDER_EDGE_R)   # no back-wall notch: plug is under
# driver access to the holder screws (heads under the screw plate): subtract from whatever link owns the holder
DRIVER = None
for _x, _y in STS3215["cover_screws"]:
    if _x < -31:
        _d = Pos(_x, _y, PF + 0.2 - 0.02 - 45.0) * Cylinder(3.0, 45.0, align=C_MIN)
        DRIVER = _d if DRIVER is None else DRIVER + _d

def fork_bridge_bottom(L):
    """World z of the bottom of a fork whose bridge hangs below its (horizontal) axis."""
    return L.position.Z - FORK_OUT

# ---- torso mount (fixed): plate on the torso side + holder for servo 1 (lying flat, inside the chest), carried by a
# spine: one profile, sketched on the side-view layout sheets (cad_bench/projects/concepts/shoulder_layout.py) in the
# free space the J1 yoke leaves behind servo 1 (2 mm clear of its +-115 deg sweep), extruded from the plate to the
# holder's far end. Its C wraps the back half of the holder; the holder's pocket is then cut back exactly ----
h1 = L1 * holder
_hb1 = h1.bounding_box()
TORSO_X = (_hb1.min.X + _hb1.max.X) / 2 - 4.0        # plate centred behind servo 1 and its web
torso = Pos(TORSO_X, -TORSO_T / 2, Z1) * Box(TORSO_W, TORSO_T, TORSO_H)
torso = safe_fillet(torso, torso.edges().filter_by(Axis.Y), 8.0)          # clean plate: one R8 corner radius
for sx in (-1, 1):
    for sz in (-1, 1):
        torso -= Pos(TORSO_X + sx * (TORSO_W / 2 - 10), 0, Z1 + sz * (TORSO_H / 2 - 10)) * (Rot(90, 0, 0) * Cylinder(2.25, 20))
# J1's bus plug sits at the servo's inboard end, just off the plate: a rounded 20 x 8 slot through the plate behind it
# takes the cable into the torso
_plug = L1 * (Pos(-14.1, 0, -41.55) * Box(7.0, 19.0, 6.9))          # sts3215(plug=True)'s keep-out, in the world
_px, _pz = _plug.bounding_box().center().X, _plug.bounding_box().center().Z
torso -= Pos(_px, 1.0, _pz) * extrude(Plane.XZ * SlotOverall(20.0, 8.0), TORSO_T + 2.0)
SPINE_XZ = [(-HOLDER_BACK - 10.0, HOLDER_HALF + 4.0), (-20.0, HOLDER_HALF + 4.0), (-17.9, 11.3), (-36.5, 11.3),
            (-36.5, -11.3), (-17.9, -11.3), (-20.0, -HOLDER_HALF - 4.0), (-HOLDER_BACK - 10.0, -HOLDER_HALF - 4.0)]
# Plane.XZ extrudes toward -Y: the spine spans y = -0.2 .. the holder's back face
spine = Pos(0, _hb1.max.Y, Z1) * rounded_profile(SPINE_XZ, [5, 2, 1.5, 2, 2, 1.5, 2, 5], _hb1.max.Y + 0.2, plane=Plane.XZ)
# rear view (layout sheet E): the hanging arm swings in under the chest when J2 adducts; the spine's lower lip is
# chamfered at its outboard end so it does not cut J2's range
_ch = Plane.YZ * Polygon((38.0, -HOLDER_HALF - 5.0), (_hb1.max.Y + 1.0, -HOLDER_HALF - 5.0), (_hb1.max.Y + 1.0, -HOLDER_HALF + 0.3),
                         (_hb1.max.Y - 0.2, -HOLDER_HALF + 0.3), align=None)
spine -= Pos(0, 0, Z1) * extrude(_ch, 60.0, both=True)
spine -= Pos(_hb1.center()) * Box(_hb1.size.X - 0.6, _hb1.size.Y + 1.0, _hb1.size.Z - 0.6)   # 0.3 mm into the holder skin
# the holder's back wall has a relief at its horn end (open to the outside on a bare holder); the spine closes it
# off, so fill it (feature audit: the closed pocket served nothing)
spine += Pos(-HOLDER_BACK + 0.4, _hb1.max.Y - 2.85, Z1) * Box(4.8, 5.7, 2 * HOLDER_HALF + 4.0)
torso_mount = (blend_union(torso, spine, SEAM_R) + h1) - L1 * DRIVER

# ---- link 1 (shoulder bracket): J1 yoke (fork round servo 1) + a cheek plate from the yoke's outer arm to servo 2's
# holder side. The cheek's profile is the hull of the yoke arm and the holder side, trimmed 2 mm clear of the J2
# sweep (layout sheet D), so it is flush with the holder on three sides and runs out to the yoke's bridge ----
h2 = L2 * holder
_hb2 = h2.bounding_box()
CHEEK_XZ = [(_hb2.min.X, _hb2.max.Z), (_hb2.max.X, _hb2.max.Z), (FORK_OUT, 6.3), (FORK_OUT, 0.3), (17.4, 0.3),
            (17.4, _hb2.min.Z), (_hb2.min.X, _hb2.min.Z)]
cheek = Pos(0, _hb2.min.Y + 0.2, Z2) * rounded_profile(CHEEK_XZ, [HOLDER_EDGE_R, 4, 4, 2, 2, 2, HOLDER_EDGE_R],
                                                   _hb2.min.Y - Y_YOKE + 0.4, plane=Plane.XZ)
link1 = blend_union(L1 * fork, cheek + h2, SEAM_R)
# the cheek and servo 2's holder wall cover the yoke's 4 horn screws: driver bores through both, driven from inside the
# empty holder before servo 2 goes in (ASSEMBLY: yoke onto servo 1 on the bench first); they start 0.2 mm into the
# arm (the cheek's fusing overlap), a spot face for the screw heads. The seam blend also rounded the holes' exits into
# the cheek, so the M3 clearance holes are drilled again after it
for _hx, _hz in STS3215["horn_holes"]:
    link1 -= Pos(_hx, Y_YOKE - 0.2, Z1 + _hz) * (Rot(-90, 0, 0) * Cylinder(3.0, Y_C - HOLDER_HALF + 4.7 - Y_YOKE, align=C_MIN))
    link1 -= Pos(_hx, Y_YOKE - FORK_T - 0.1, Z1 + _hz) * (Rot(-90, 0, 0) * Cylinder(1.6, FORK_T + 0.2, align=C_MIN))

def pitch_to_roll(Lp, z_roll):
    """Link from a pitch-type joint (fork around its servo, bridge post below the axis) to the next roll servo's
    holder, drawn first in 2D (docs/sketches/elbow_clean.png): ONE constant-width band (BAND_T thick, BEAM_W wide)
    flows from the fork post, round the back of the roll servo's holder (flush with its back face) and into a lip
    under it that stops clear of the roll hub's sweep. Radii come from one family (the band's centreline bends are
    BAND_R1 / BAND_R2; the offset gives the inner and outer radii); rims rounded, seams blended into fork and
    holder. The band replaces the L strip and its side plates: its section alone is stiff enough."""
    link = Lp * fork
    zb = fork_bridge_bottom(Lp)
    link += roll_frame(z_roll) * holder
    h = BAND_T / 2
    x_leg = -(HOLDER_BACK - 0.01) - h                     # band centreline behind the holder (inner face flush with it)
    z_top = zb + h                                        # top run starts at the fork bridge bottom and rises into it
    z_lip = z_roll - 0.5 - h                              # lip under the servo case, 0.5 mm below it
    x_end = -(24.0 + h)                                   # lip ends (round) clear of the roll hub's 21.2 mm sweep
    x_nose = BRIDGE_W / 2 - h                            # the band's round nose ends flush with the Ø14 fork post
    path = Wire.make_polygon([(x_nose, 0, z_top), (x_leg, 0, z_top), (x_leg, 0, z_lip), (x_end, 0, z_lip)], close=False)
    v = path.vertices()
    path = path.fillet_2d(BAND_R1, [v[1]]).fillet_2d(BAND_R2, [path.fillet_2d(BAND_R1, [v[1]]).vertices()[-2]])
    band = extrude(make_face(offset(path, h, kind=Kind.ARC)), BEAM_W, dir=(0, -1, 0))
    band = Pos(0, Y_C + BEAM_W / 2, 0) * band
    rims = [e for e in band.edges() if abs(abs(e.center().Y - Y_C) - BEAM_W / 2) < 1e-3]
    band = safe_fillet(band, rims, BAND_RIM)
    # driver access through the lip to the two horn-end case screws (x -29, y +-10.2 in the servo frame)
    for sy in (-1, 1):
        band -= roll_frame(z_roll) * Pos(-29.0, sy * 10.2, -10.0) * Cylinder(3.0, 30.0, align=C_MIN)
    return blend_union(link, band, SEAM_R) - roll_frame(z_roll) * DRIVER      # one piece: the seams are rounded

def _sq_ring(z0, h, outer, inner, r_out, r_in):
    ring = Pos(0, Y_C, z0) * Box(outer, outer, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ring = safe_fillet(ring, ring.edges().filter_by(Axis.Z), r_out)
    if inner > 0:
        hole = Pos(0, Y_C, z0 - 1.0) * Box(inner, inner, h + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        ring -= safe_fillet(hole, hole.edges().filter_by(Axis.Z), r_in)
    return ring

def roll_to_pitch(Lr, Lp):
    """Link from a roll joint down to the next pitch servo's holder, in two printed parts joined SO-101 style with
    M3 screws (returns hub, beam):
      hub  = the roll fork + a square flange under the horn pad + a collar hanging below it. It is screwed to the
             horn first, with a straight driver path to the 4 horn screws down the open collar.
      beam = a closed box beam (4 mm walls, R5 corners) lofted from the collar's 31.2 mm square to the pitch
             holder's footprint, flush with both (one body, no steps). Its top spigot
             slides into the collar and takes 4 x M3 radial screws (clearance holes in the collar, heat-set inserts
             in the spigot); the collar's bottom face bears on the beam's shoulder.
    This replaces the thin tube whose driver windows left only corner posts under the pad."""
    z_top = Lr.position.Z - MZ - FORK_T               # underside of the horn pad
    z_hold = Lp.position.Z + HOLDER_BACK
    z_col = z_top - COLLAR_H                          # collar bottom = beam shoulder
    inner = TUBE_W - 2 * TUBE_WALL
    hub = Lr * fork + _sq_ring(z_top - 0.01, FORK_T + 0.01, TUBE_W, 0, 5.0, 0)          # flange under the pad
    hub = hub - Pos(0, Y_C, z_top - 1) * Cylinder(STS3215["hub_d"] / 2 + 1.2, FORK_T + 2, align=C_MIN)   # horn hub clearance
    hub += _sq_ring(z_col, COLLAR_H + 0.02, TUBE_W, inner, 5.0, 1.0)
    spig_o = inner - 0.2
    spig_i = spig_o - 2 * 5.0                           # 5 mm spigot walls take the inserts
    # one body: the beam is a loft from the collar's square (it turns with the roll joint) down to exactly the holder's
    # footprint, so collar, beam and holder are flush all round (a ~3 deg flare instead of 2 mm steps)
    hs = (Lp * holder) & Pos(0, 0, z_hold - 25.0) * Box(400, 400, 0.5)          # the walls' footprint (not the horn tab)
    hb = hs.bounding_box()
    hx, hy, hw, hd = (hb.min.X + hb.max.X) / 2, (hb.min.Y + hb.max.Y) / 2, hb.max.X - hb.min.X, hb.max.Y - hb.min.Y

    def rr(z, cx, cy, w, d, r):
        return (Pos(cx, cy, z) * RectangleRounded(w, d, r)).faces()[0]
    # ruled lofts (flat sides, conical corners): smooth B-spline lofts intersect badly when one is cut from the other
    beam = loft([rr(z_hold, hx, hy, hw, hd, HOLDER_EDGE_R), rr(z_col, 0, Y_C, TUBE_W, TUBE_W, 5.0)], ruled=True)   # sits on the holder top
    # the bore is a ruled loft of plain rectangles (hidden inside the closed beam; rounded ones twist when lofted)
    bot = (Pos(hx, hy, z_hold) * Rectangle(hw - 2 * TUBE_WALL, hd - 2 * TUBE_WALL)).faces()[0]
    top = (Pos(0, Y_C, z_col) * Rectangle(inner, inner)).faces()[0]
    beam -= loft([bot, top], ruled=True) + extrude(bot, 1.0, dir=(0, 0, -1)) + extrude(top, 1.0)
    beam += _sq_ring(z_col - 4.0, 4.0, TUBE_W, spig_i, 5.0, 1.0)                     # shoulder the collar bears on
    beam += _sq_ring(z_col - 0.01, COLLAR_H - 0.3 + 0.01, spig_o, spig_i, 1.0, 1.0)
    z_s = z_col + 0.35 * COLLAR_H                     # radial screws low in the collar, below the cable window
    for rz in (0, 90, 180, 270):
        rot = Pos(0, Y_C, z_s) * Rot(0, 0, rz)
        hub -= rot * Pos(inner / 2 - 1.0, 0, 0) * (Rot(0, 90, 0) * Cylinder(1.7, TUBE_WALL + 2.0, align=C_MIN))     # M3 clearance
        beam -= rot * Pos(spig_i / 2 - 0.5, 0, 0) * (Rot(0, 90, 0) * Cylinder(2.0, 5.6, align=C_MIN))              # M3 heat-set insert
    # bus cable path (critic r4 #6): in through a window in the collar just under the flange (the servo's plug sits
    # on the proximal side, so the cable crosses the roll joint in a service loop), down the box beam, and out
    # through a window at the beam's foot beside the holder
    hub -= Pos(0, Y_C - TUBE_W / 2 - 1.0, z_top - 6.0) * Box(10.0, TUBE_WALL + 2.0, 6.01, align=(Align.CENTER, Align.MIN, Align.MIN))
    beam -= Pos(0, hb.min.Y - 1.0, z_hold) * Box(10.0, TUBE_WALL + 2.0, 8.5, align=(Align.CENTER, Align.MIN, Align.MIN))   # sill = holder top
    return hub, (beam + Lp * holder) - Lp * DRIVER        # flush all round: nothing to blend

link2 = pitch_to_roll(L2, Z3)       # shoulder roll -> holds J3
hub3, link3 = roll_to_pitch(L3, L4)   # upper arm -> holds J4
link4 = pitch_to_roll(L4, Z5)       # elbow -> holds J5
hub5, link5 = roll_to_pitch(L5, L6)   # forearm -> holds J6

def finger_ring(cx, cz, v0, v1, y_face, z7, r_in=10.0, wall=4.0, neck=None):
    """Scissors-style finger loop in the plane of the motion (world XZ), finger entering along Y: one sketched outline
    (the ring plus an optional neck rectangle (x0, x1, z0, z1) that joins it to its part, R3 blends), a Ø2*r_in hole,
    extruded over v0..v1 (v = distance from the horn plane along world -Y). Squeeze and spread both work, so the
    mechanism needs no return spring."""
    r_out = r_in + wall
    with BuildSketch(Plane.XZ) as sk:
        with Locations((cx, z7 + cz)):
            Circle(r_out)
        if neck:
            x0, x1, z0, z1 = neck
            with Locations(((x0 + x1) / 2, z7 + (z0 + z1) / 2)):
                Rectangle(abs(x1 - x0), abs(z1 - z0))
            for vx in list(sk.vertices()):                  # R3 where it fits, R1.5 at a tight corner
                for r_ in (3.0, 1.5):
                    near = [w for w in sk.vertices() if (Vector(w) - Vector(vx)).length < 1e-4]
                    if not near:
                        break
                    try:
                        fillet(near, radius=r_)
                        break
                    except Exception:
                        pass
        with Locations((cx, z7 + cz)):
            Circle(r_in, mode=Mode.SUBTRACT)
    ring = Pos(0, y_face - v0, 0) * extrude(sk.sketch, v1 - v0)
    rims = [e for e in ring.edges() if abs(e.center().Y - (y_face - v0)) < 1e-3 or abs(e.center().Y - (y_face - v1)) < 1e-3]
    # fully rounded (bullnose) rims: the finger pulls on this edge to open the jaws, so no sharp edge where skin
    # presses (requirement: comfort over long teleop sessions); R just under half the wall
    return safe_fillet(ring, rims, wall / 2 - 0.1)


# ---- link 6 (hand): J6 fork + holder for the gripper servo + rack-and-pinion jaws ----
link6 = blend_union(L6 * fork, L7 * holder, SEAM_R)

# ---- gripper: crank-and-link parallel gripper on a linear rail (UMI style). A crank on the servo-7 horn drives two
# links; each link pushes a jaw bolted to an MGN7 carriage on one rail, so both fingers stay parallel and move
# symmetrically (the link pins sit at the crank-axis height). The operator's thumb and index finger sit in rings on
# the jaws (not on the soft fingers): squeeze to close, spread to open, so nothing has to spring it back.
# Coordinates: v = distance from the horn plane along servo 7's output axis (world -Y),
# heights relative to that axis. Modelled at GRIP_ANGLE (crank angle; 90 deg = closed).
z7 = L7.position.Z
y_face = L7.position.Y - MZ                          # horn plane (v = 0)
G = MGN[RAIL]
CRANK_T, LINK_T = 4.0, 4.6                     # stack: crank 4 | 0.3 | link 4.6 | 0.3 | jaw; Ø4 x 5.0 shoulder screws -> 0.1 play
V_LINK = CRANK_T + 0.3                               # link layer in front of the crank
V_JAW = V_LINK + LINK_T + 0.3                        # jaw plates in front of the links
V_CAR = V_JAW + JAW_T                                # carriage top faces
V_PLATE = V_CAR + G["h"]                             # rail plate inner face (rail bottom)

def slider_x(theta):                                 # jaw pin position for crank angle theta
    t = math.radians(theta)
    return CRANK_R * math.cos(t) + math.sqrt(LINK_L ** 2 - (CRANK_R * math.sin(t)) ** 2)

X_OPEN, X_CLOSED = slider_x(GRIP_OPEN), slider_x(GRIP_CLOSE)
X_PIN = slider_x(GRIP_ANGLE)
PAD_IN = X_CLOSED - MIN_JAW_GAP / 2                  # jaw pin -> finger contact face
CAR_IN = 6.0                                         # carriage centre sits this far inboard of the jaw pin
RAIL_L = 2 * (X_OPEN - CAR_IN + G["car_l"] / 2 + 3.0)
Z_FOOT = -(G["car_w"] / 2 + 5.5)                     # jaw feet run under the rail plate
PLATE_Z0 = -(G["car_w"] / 2 + 0.5)                   # rail plate bottom
Z_BRIDGE = CRANK_R + 5.0 + 3.0                       # top bridge clears the crank's swept circle

def vbox(x0, x1, v0, v1, z0, z1):
    return Pos(x0, y_face - v1, z7 + z0) * Box(x1 - x0, v1 - v0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))

# the crank (on the horn) and links are built in servo 7's joint frame: local (lx, ly) = world (-z, x)
t = math.radians(GRIP_ANGLE)
p1 = (-CRANK_R * math.sin(t), CRANK_R * math.cos(t))
crank = tapered_link((0, 0), 9.0, p1, 5.0, CRANK_T, z0=MZ) + tapered_link((0, 0), 9.0, (-p1[0], -p1[1]), 5.0, CRANK_T, z0=MZ)
crank -= Pos(0, 0, MZ - 1) * Cylinder(STS3215["hub_d"] / 2 + 0.6, CRANK_T + 2, align=C_MIN)
for hx, hy in STS3215["horn_holes"]:
    crank -= Pos(hx, hy, MZ - 1) * Cylinder(1.6, CRANK_T + 2, align=C_MIN)          # M3 into the horn
for q in (p1, (-p1[0], -p1[1])):
    crank -= Pos(q[0], q[1], MZ - 1) * Cylinder(2.0, CRANK_T + 2, align=C_MIN)      # M3 heat-set insert for the pin
crank = L7 * crank

def link_part(q, xpin):
    lk = tapered_link(q, 5.5, (0, xpin), 5.5, LINK_T, z0=MZ + V_LINK)
    for c in (q, (0, xpin)):
        lk -= Pos(c[0], c[1], MZ + V_LINK - 1) * Cylinder(2.05, LINK_T + 2, align=C_MIN)     # 4 mm shoulder of an M3 shoulder screw
    lk = safe_fillet(lk, [e for e in lk.edges() if e.length > 20], 0.8)
    return L7 * lk

link_right = link_part(p1, X_PIN)
link_left = link_part((-p1[0], -p1[1]), -X_PIN)

def pin_screw(c, v_seat, up):
    """ISO 7379 shoulder screw, Ø4 x 5 shoulder, M3 x 4 thread, Ø7 x 3 head, in servo 7's frame. The shoulder
    seats on the insert face at v_seat; up = +1 puts the head toward +v (driven from the jaw side)."""
    z = MZ + v_seat
    sc = Pos(c[0], c[1], z - up * 4.0 if up > 0 else z) * Cylinder(1.5, 4.0, align=C_MIN)                  # thread
    sh = Pos(c[0], c[1], z if up > 0 else z - 5.0) * Cylinder(2.0, 5.0, align=C_MIN)                      # shoulder
    hd = Pos(c[0], c[1], z + 5.0 if up > 0 else z - 8.0) * Cylinder(3.5, 3.0, align=C_MIN)               # head
    return L7 * (sc + sh + hd)

pins = {"pin_screw_crank_right": pin_screw(p1, CRANK_T, +1), "pin_screw_crank_left": pin_screw((-p1[0], -p1[1]), CRANK_T, +1),
        "pin_screw_jaw_right": pin_screw((0, X_PIN), V_JAW, -1), "pin_screw_jaw_left": pin_screw((0, -X_PIN), V_JAW, -1)}

# rail plate: a separate part that hangs under a bridge over the crank (the bridge is part of the hand, carried by
# ears fused into the servo holder walls) and is bolted to it with 2 x M3 into heat-set inserts in its top boss
rail_loc = Location(Plane(origin=(0, y_face - V_PLATE, z7), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
BRIDGE7_T = 6.0
V_BOSS = V_PLATE - 4.5                               # insert / screw line (v) in the plate's top boss (>= 2.2 mm walls round the knurl)
X_BOLT = HOLDER_HALF - 4.5
BOSS_D = 9.0                                         # boss depth (v); stops 1 mm short of the crank-pin screw heads
bridge = vbox(-HOLDER_HALF, HOLDER_HALF, -2.5, V_PLATE + PLATE_T, Z_BRIDGE, Z_BRIDGE + BRIDGE7_T)
# (the old ears that tied the bridge to the holder walls are gone: the wrist body below encloses both)
bridge = safe_fillet(bridge, bridge.edges().filter_by(Axis.Y), 1.2)        # the 2.9 mm ears limit it
for sx in (-1, 1):
    bridge -= Pos(sx * X_BOLT, y_face - V_BOSS, z7 + Z_BRIDGE - 1) * Cylinder(1.7, BRIDGE7_T + 2, align=C_MIN)
bridge -= vbox(-X_BOLT + 3.0 - 0.15, X_BOLT - 3.0 + 0.15, V_BOSS - 1.65, V_BOSS + 1.65, Z_BRIDGE - 0.1, Z_BRIDGE + 1.7)   # tongue slot
# (the old R6 shoulders into the plate top are gone: they belonged to the old narrow bridge)
# ---- one wrist body (owner-approved sketch docs/sketches/hand_shell.png): instead of the fork's round bar, a thin
# bridge plate 17 mm below it and a separate open box round servo 7, one body. A deck runs the full depth from the
# fork's idler-arm face to the back of the servo-7 housing: its top is flush with the top of the fork's bar, and
# over the linkage it comes down to the bridge. The housing drops from the deck's back. Side profile R8 outside,
# R6 in the inside corner. The servo-7 pocket (seat, lips, screw plate, openings) is cut back exactly as the
# holder has it.
hb7 = (L7 * holder).bounding_box()
y_front = (L6 * fork).bounding_box().min.Y                       # the fork's idler-arm outer face
z_deck = L6.position.Z - (FORK_REACH - BRIDGE_W / 2)              # top of the fork's round bar
z_floor = z7 + Z_BRIDGE                                          # the bridge's underside: the bridge is inside the deck
z_seat = z7 + Z_BRIDGE + BRIDGE7_T                                # screw-head seat (the old bridge top)
xw = HOLDER_HALF
wbody = (Pos(0, (y_front + hb7.min.Y) / 2, (z_floor + z_deck) / 2) * Box(2 * xw, hb7.min.Y - y_front, z_deck - z_floor)
         + Pos(0, (y_front + hb7.max.Y) / 2, (hb7.max.Z + z_deck) / 2 - 0.005) * Box(2 * xw, hb7.max.Y - y_front, z_deck - hb7.max.Z + 0.01)
         + Pos(0, (hb7.min.Y + hb7.max.Y) / 2, (hb7.min.Z + hb7.max.Z) / 2) * Box(2 * xw, hb7.max.Y - hb7.min.Y, hb7.max.Z - hb7.min.Z))
ex = wbody.edges().filter_by(Axis.X)
outer = [e for e in ex if (abs(e.center().Y - y_front) < 1e-3 and abs(e.center().Z - z_deck) < 1e-3)
         or (abs(e.center().Y - hb7.max.Y) < 1e-3 and abs(e.center().Z - z_deck) < 1e-3)
         or (abs(e.center().Y - hb7.max.Y) < 1e-3 and abs(e.center().Z - hb7.min.Z) < 1e-3)
         or (abs(e.center().Y - y_front) < 1e-3 and abs(e.center().Z - z_floor) < 1e-3)]
wbody = safe_fillet(wbody, outer, 8.0)
inner = [e for e in wbody.edges().filter_by(Axis.X) if abs(e.center().Y - hb7.min.Y) < 1e-3 and abs(e.center().Z - z_floor) < 1e-3]
wbody = safe_fillet(wbody, inner, 6.0)
envelope = Pos(0, (hb7.min.Y + hb7.max.Y) / 2, (hb7.min.Z + hb7.max.Z) / 2) * Box(2 * xw + 2, hb7.max.Y - hb7.min.Y + 0.02, hb7.max.Z - hb7.min.Z + 0.02)
wbody -= envelope - L7 * holder                                    # the holder's pocket, seat and openings, exactly
for sx in (-1, 1):                                                 # driver bores to the two bridge screws (M3 x 12)
    wbody -= Pos(sx * X_BOLT, y_face - V_BOSS, z_seat) * Cylinder(3.25, z_deck - z_seat + 1, align=C_MIN)
    wbody -= Pos(sx * X_BOLT, y_face - V_BOSS, z_floor - 1) * Cylinder(1.7, BRIDGE7_T + 2, align=C_MIN)   # M3 clearance
for sy in (-1, 1):                                                 # driver bores to servo 7's horn-end case screws
    sp = (L7 * Pos(-29.0, sy * 10.2, 0)).position                  # (holder horn tab), driven from the front
    wbody -= Pos(sp.X, y_front - 1.0, sp.Z) * (Rot(-90, 0, 0) * Cylinder(3.0, hb7.min.Y - y_front + 1.0, align=C_MIN))
wbody -= vbox(-X_BOLT + 3.0 - 0.15, X_BOLT - 3.0 + 0.15, V_BOSS - 1.65, V_BOSS + 1.65, Z_BRIDGE - 0.1, Z_BRIDGE + 1.7)   # tongue slot
link6 = blend_union(L6 * fork, wbody + bridge, SEAM_R)

# rail plate: one clean plate (R6 corners) with the top boss blended into it rather than stuck on. No window: the
# crank is screwed to servo 7's horn before the plate goes on (GRIP_ASSEMBLY), and the steel rail runs across the
# horn axis anyway, so a hole there could not give driver access (an earlier version had a Ø19 window and a chin)
# Tab (owner-approved sketch docs/sketches/plate_tab.png): the plate grows a tab exactly the wrist body's width up the
# body's front, its face flush with the body's front and seated in a pocket, so body and plate read as one front
# surface with one split line. The tab also covers servo 7's two front case-screw access holes (those screws go in
# before the plate) and locates the plate in X and Z. TAB_TOP: the holes' top (29 + 3 mm above the servo-7 axis)
# plus 6.5 mm cover.
TAB_TOP = Z_BRIDGE + 18.5
with BuildSketch(Plane.XY) as _sk:
    with Locations((0, (Z_BRIDGE + PLATE_Z0) / 2)):
        Rectangle(RAIL_L, Z_BRIDGE - PLATE_Z0)
    with Locations((0, (Z_BRIDGE - 0.01 + TAB_TOP) / 2)):
        Rectangle(2 * HOLDER_HALF, TAB_TOP - Z_BRIDGE + 0.01)
    fillet([v for v in _sk.vertices() if abs(abs(v.X) - RAIL_L / 2) < 1e-6], radius=6.0)
    fillet([v for v in _sk.vertices() if abs(v.Y - TAB_TOP) < 1e-6], radius=6.0)          # tab top corners
    fillet([v for v in _sk.vertices() if abs(v.Y - Z_BRIDGE) < 0.02 and abs(abs(v.X) - HOLDER_HALF) < 0.02], radius=6.0)   # tab roots
rail_plate = Location(Plane(origin=(0, y_face - V_PLATE, z7), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) * extrude(_sk.sketch, PLATE_T)
# the tab's front pad brings its face forward to the body's front face (flush)
_pad_t = (y_face - V_PLATE - PLATE_T) - y_front
with BuildSketch(Plane.XY) as _pk:
    with Locations((0, (Z_BRIDGE + TAB_TOP) / 2)):
        Rectangle(2 * HOLDER_HALF, TAB_TOP - Z_BRIDGE)
    fillet([v for v in _pk.vertices() if abs(v.Y - TAB_TOP) < 1e-6], radius=6.0)
_pad = Location(Plane(origin=(0, y_face - V_PLATE - PLATE_T + 0.01, z7), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) * extrude(_pk.sketch, _pad_t + 0.01)
_pad = safe_fillet(_pad, [e for e in _pad.edges() if abs(e.center().Z - (z7 + Z_BRIDGE)) < 1e-3 and abs(e.center().Y - y_front) < 1e-3], 3.0)
rail_plate = blend_union(rail_plate, _pad, 3.0)        # the pad's step into the plate face: a smooth S, not a ledge
boss = vbox(-HOLDER_HALF, HOLDER_HALF, V_PLATE - BOSS_D, V_PLATE + 0.01, Z_BRIDGE - 8.0, Z_BRIDGE)
boss = safe_fillet(boss, boss.edges().filter_by(Axis.Y), 3.0)
rail_plate = blend_union(rail_plate, boss, 2.0)
# locating tongue on the boss top into a slot in the bridge: the rail is located, not only clamped (critic r4 #7)
rail_plate += vbox(-X_BOLT + 3.0, X_BOLT - 3.0, V_BOSS - 1.5, V_BOSS + 1.5, Z_BRIDGE - 0.01, Z_BRIDGE + 1.5)
for sx in (-1, 1):
    rail_plate -= Pos(sx * X_BOLT, y_face - V_BOSS, z7 + Z_BRIDGE - 6.0) * Cylinder(2.0, 6.01, align=C_MIN)  # M3 inserts
for k in range(int(RAIL_L // 15)):                   # M2 self-tapping screws hold the rail, driven from the rail side:
    x = -((int(RAIL_L // 15) - 1) * 15) / 2 + k * 15   # blind pilots 3.2 deep (M2 x 6), the front face stays whole
    rail_plate -= Pos(x, y_face - V_PLATE + 0.01, z7) * (Rot(90, 0, 0) * Cylinder(0.8, 3.2 + 0.01, align=C_MIN))
rail = rail_loc * mgn_rail(RAIL_L, RAIL)
# pocket in the wrist body for the tab: the body's front below TAB_TOP gives way to the tab (0.2 mm clearance)
link6 -= Pos(0, (y_front - 1.0 + y_face - V_PLATE + 0.2) / 2, z7 + (Z_BRIDGE - 0.5 + TAB_TOP + 0.2) / 2) * Box(
    2 * HOLDER_HALF + 2.0, (y_face - V_PLATE + 0.2) - (y_front - 1.0), (TAB_TOP + 0.2) - (Z_BRIDGE - 0.5))
# relief for the R2 blend in the plate's hidden inner corner (tab back face into boss top), so the two parts seat
link6 -= vbox(-HOLDER_HALF - 1.0, HOLDER_HALF + 1.0, V_PLATE - 2.4, V_PLATE + 0.1, Z_BRIDGE - 0.5, Z_BRIDGE + 2.4)
# the crank's round ends (R5 at R12) sweep past the holder's horn-end wall mid-stroke (the MOTION near-miss check
# found 0 mm at 70 deg): clear their swept path over the working range, 0.5 mm all round, out of the hand


def _crank_path(t0, t1, r_in, r_out, n=24):
    pts = []
    for sgn in (1, -1):                                   # both crank ends, half a turn apart
        a = [math.radians(t0 + (t1 - t0) * i / n) for i in range(n + 1)]
        outer = [(-r_out * math.sin(x) * sgn, r_out * math.cos(x) * sgn) for x in a]
        inner = [(-r_in * math.sin(x) * sgn, r_in * math.cos(x) * sgn) for x in reversed(a)]
        pts.append(outer + inner)
    return pts


_pad = math.degrees(math.asin(5.5 / CRANK_R))              # the end circle's half-width as an angle at R12
for _poly in _crank_path(GRIP_OPEN - _pad - 2.0, GRIP_CLOSE + _pad + 2.0, CRANK_R - 5.5, CRANK_R + 5.5):
    link6 -= L7 * (Pos(0, 0, MZ - 0.5) * extrude(Polygon(*_poly, align=None), CRANK_T + 1.0))

FINGER = fin_ray_finger(length=FINGER_L, base_w=FINGER_W, depth=V_PLATE + PLATE_T - V_JAW)

X_REF = slider_x(25.0)     # jaws are built at this reference pin position, then moved to the modelled pose (X_PIN):
                           # their geometry does not depend on GRIP_ANGLE, so MOTION re-runs reuse the cached blends


def jaw(sx):
    """Jaw on the carriage of side sx (+1 / -1): pin boss, plate on the carriage, foot under the rail plate,
    fin-ray finger. Returns (jaw, carriage, finger)."""
    xpin = sx * X_REF
    xcar = sx * (X_REF - CAR_IN)
    car = rail_loc * (Pos(xcar, 0, 0) * mgn_carriage(RAIL))
    xp = sx * (X_REF - PAD_IN)                                                   # finger contact face
    xa, xb = sorted((xp, xcar + sx * (G["car_l"] / 2)))
    xa, xb = min(xa, xpin - 5.0), max(xb, xpin + 5.0)
    j = vbox(xa, xb, V_JAW, V_CAR, Z_FOOT, G["car_w"] / 2)                      # plate on the carriage top
    j = safe_fillet(j, j.edges().filter_by(Axis.Y), 2.0)
    fa, fb = sorted((xp, xp + sx * (FINGER_W + 2.0)))
    foot = vbox(fa, fb, V_JAW, V_PLATE + PLATE_T, Z_FOOT - JAW_T, Z_FOOT + 0.01)  # foot under the rail plate
    j = blend_union(j, safe_fillet(foot, foot.edges().filter_by(Axis.Z), 2.0), 1.5)   # foot grows out of the plate
    j -= Pos(xpin, y_face - V_JAW + 1, z7) * (Rot(90, 0, 0) * Cylinder(2.0, 1.0 + 4.0, align=C_MIN))   # M3 insert (4 mm long), blind: backed by 1 mm of jaw
    # relief for the crank-pin screw heads (3 mm proud of the links): their path relative to this jaw over the
    # whole stroke, from the linkage kinematics, 0.5 mm clearance
    head_top = V_LINK + LINK_T + 0.1 + 3.0 + 0.5
    reliefs = []                                                                # also cut from the finger (moves with the jaw)
    for sp in (1, -1):                                                          # both crank pins
        pts = []
        for k in range(int((GRIP_CLOSE - GRIP_OPEN) / 2.5) + 1):
            th = math.radians(GRIP_OPEN + 2.5 * k)
            dx = sx * (slider_x(GRIP_OPEN + 2.5 * k) - X_REF)                  # this jaw's shift from the reference pose
            cx_, cz_ = sp * CRANK_R * math.cos(th) - dx, sp * CRANK_R * math.sin(th)   # world x = local y, z = -local x
            pts += [(cx_ + 4.0 * math.cos(a_), cz_ + 4.0 * math.sin(a_)) for a_ in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
        hull = convex_hull_2d(pts)
        face = Plane.XZ * Polygon(*hull, align=None)                                  # local (x, y) = world (x, z)
        rel = Pos(0, y_face - V_JAW + 0.1, z7) * extrude(face, head_top - V_JAW + 0.1)
        j -= rel
        reliefs.append(rel)
    for cx in (-1, 1):
        for cz in (-1, 1):                                                        # 4 x M2 into the carriage
            j -= Pos(xcar + cx * G["c"] / 2, y_face - V_JAW + 1, z7 + cz * G["b"] / 2) * (Rot(90, 0, 0) * Cylinder(1.1, JAW_T + 2, align=C_MIN))
            j -= Pos(xcar + cx * G["c"] / 2, y_face - V_JAW + 0.01, z7 + cz * G["b"] / 2) * (Rot(90, 0, 0) * Cylinder(2.1, 2.2, align=C_MIN))   # head counterbore
    finger = FINGER if sx > 0 else FINGER.mirror(Plane.YZ)
    vf = (V_JAW + V_PLATE + PLATE_T) / 2
    finger = Pos(xp, y_face - vf, z7 + Z_FOOT - JAW_T) * finger
    for rel in reliefs:
        finger -= rel
    for fx in (0.3, 0.7):
        j -= Pos(xp + sx * FINGER_W * fx, y_face - vf, z7 + Z_FOOT - JAW_T - 1) * Cylinder(1.7, JAW_T + 2, align=C_MIN)
    # operator ring (thumb on one jaw, index finger on the other) outboard of the finger, hanging below the jaw
    # foot where the pad was: its neck is the old pad's top, so the ring and jaw read as one piece
    # The neck runs down to the ring's centre line and the ring's top is level with the foot, so both neck edges are
    # tangent to the ring: one D-shaped loop, no notch (drawing review of the jaw)
    x_in = xp + sx * (FINGER_W + 2.0)
    cz_ring = Z_FOOT - RING_R_OUT                     # ring top level with the foot top: the neck meets it tangent too
    ring = finger_ring(x_in + sx * RING_R_OUT, cz_ring, V_JAW, V_PLATE + PLATE_T, y_face, z7,
                       r_in=RING_R_IN, wall=RING_R_OUT - RING_R_IN,
                       neck=(x_in, x_in + sx * RING_R_OUT, cz_ring, Z_FOOT + 0.01))
    j = j + ring                                     # the neck meets the foot flush: nothing to blend
    move = Pos(sx * (X_PIN - X_REF), 0, 0)
    return move * j, move * car, move * finger

jaw_right, carriage_right, finger_right = jaw(1)
jaw_left, carriage_left, finger_left = jaw(-1)
GRIP_PARTS = {"crank": crank, "rail_plate": rail_plate, "link_left": link_left, "link_right": link_right, "rail": rail,
              "carriage_left": carriage_left, "carriage_right": carriage_right, "jaw_left": jaw_left, "jaw_right": jaw_right,
              "finger_left": finger_left, "finger_right": finger_right, **pins}
# build order (critic r5 #3): crank on the horn and both links on the crank (the crank-end screws are driven
# freely, so the rail plate needs no hex-key bores); the rail plate, rail, carriages, jaws and fingers are built on
# the bench as one sub-assembly and bolted under the bridge; last the jaw-end screws through the links
GRIP_ASSEMBLY = ["crank", "link_left", "link_right", "pin_screw_crank_left", "pin_screw_crank_right",
                 # bench unit, in the real order: rail screwed to the plate (from the rail side, blind pilots), carriages
                 # slid on, then each jaw with its finger already bolted on (the carriage sits over those bolts)
                 ["rail_plate", "rail", "carriage_left", "carriage_right", ["jaw_left", "finger_left"],
                  ["jaw_right", "finger_right"]],
                 "pin_screw_jaw_left", "pin_screw_jaw_right"]
GRIP_BOUGHT = ["rail", "carriage_left", "carriage_right"] + list(pins)
# the gripper is a closed linkage (crank, links, carriages): its motion is one parameter, swept by rebuilding
MOTION = {"param": "GRIP_ANGLE", "range": [GRIP_OPEN, GRIP_CLOSE], "steps": 5}


parts = {
    "torso_mount": torso_mount, "shoulder_bracket": link1, "shoulder_roll": link2, "upper_arm_hub": hub3, "upper_arm": link3,
    "elbow": link4, "forearm_hub": hub5, "forearm": link5, "hand": link6, **GRIP_PARTS,
}
for i, L in enumerate((L1, L2, L3, L4, L5, L6, L7), start=1):
    parts[f"servo_{i}"] = L * sts3215(plug=True)          # with the bus plug + cable bend as a keep-out
# Build sequence (also what the screw-access check assumes): each fork is screwed to its servo on the bench, then
# the servo (with everything distal already on it) slides into the holder of the next link toward the torso.
ASSEMBLY = ["servo_6", "servo_7", "hand"] + GRIP_ASSEMBLY + [
            "servo_5", "forearm_hub", "forearm", "servo_4", "elbow", "servo_3", "upper_arm_hub", "upper_arm",
            "servo_2", "shoulder_roll", ["servo_1", "shoulder_bracket"], "torso_mount"]
# (the yoke is screwed to servo 1's horn on the bench, through the bores in the empty servo-2 holder; then the
# servo-2 unit with the whole arm slides into that holder, and servo 1 into the torso mount)
PURCHASED = [f"servo_{i}" for i in range(1, 8)] + GRIP_BOUGHT
# printed parts: merge faces a union left split on one surface (no seam lines on the drawings; unify keeps the
# original if the merge is not clean)
_BROKEN = ("torso_mount", "upper_arm_hub", "forearm_hub", "crank")   # (not the fin-ray fingers or the rail plate: their fillets take minutes)
parts = {n: (s if n in PURCHASED else (edge_break(unify(s), 0.8) if n in _BROKEN else unify(s)))   # the printed parts'
         for n, s in parts.items()}                                                               # outside edges broken R0.8
MATERIALS = {"finger_left": "TPU 95A", "finger_right": "TPU 95A"}
# product colour scheme (renders): warm-white links, graphite torso plate and gripper, orange TPU fingers; bought
# parts stay the renderer's dark grey
_WHITE, _GRAPHITE, _ORANGE = "#ECEAE4", "#3E4248", "#F06E1E"
COLORS = {**{n: _WHITE for n in ("shoulder_bracket", "shoulder_roll", "upper_arm_hub", "upper_arm", "elbow",
                                 "forearm_hub", "forearm", "hand")},
          **{n: _GRAPHITE for n in ("torso_mount", "crank", "rail_plate", "link_left", "link_right", "jaw_left",
                                    "jaw_right")},
          "finger_left": _ORANGE, "finger_right": _ORANGE}
# bought-part masses (g) for the mass / CG / joint-torque report: STS3215 55 g, MGN7 rail ~0.3 g/mm, carriage 9 g
MASSES = {**{f"servo_{i}": 55.0 for i in range(1, 8)}, "rail": 0.3 * RAIL_L, "carriage_left": 9.0, "carriage_right": 9.0,
          **{n: 1.2 for n in pins}}
# extra assembly drawings (cad_bench.drawing_set): the hand with its gripper, and the elbow module
# holes that serve something outside the model (checked by occ_services/feature_audit.py, matched by diameter)
FEATURE_PURPOSE = {
    "torso_mount": [{"d": 4.5, "for": "4 x M4 bolts into the robot torso / test stand"},
                    {"at": [_px, -TORSO_T, _pz], "for": "servo 1's bus cable into the torso (slot, torso side)"},
                    {"at": [_px, 0.0, _pz], "for": "servo 1's bus cable into the torso (slot, arm side)"}],
    # the box beams are the bus-cable conduit (the cable is not modelled): their openings are its ends and windows
    "upper_arm": [{"cuts": "all", "for": "cable conduit: spigot bore, beam bore, cable window at the foot"}],
    "forearm": [{"cuts": "all", "for": "cable conduit: spigot bore, beam bore, cable window at the foot"}],
    "finger_left": [{"cuts": "all", "for": "fin-ray cells: the finger's compliance"}],
    "finger_right": [{"cuts": "all", "for": "fin-ray cells: the finger's compliance"}],
    "jaw_left": [{"d": 24.0, "for": "the operator's finger ring"}],
    "jaw_right": [{"d": 24.0, "for": "the operator's finger ring"}],
}
ASSEMBLY_SHEETS = {"hand + gripper": ["hand", "servo_6", "servo_7"] + list(GRIP_PARTS),
                   "elbow module": ["elbow", "servo_4", "servo_5", "forearm_hub"]}
result = Compound(children=list(parts.values()))

def axis_of(L):
    o = L.position
    z = (L * Pos(0, 0, 1)).position - o                   # the frame's local z (output axis) in world coordinates
    return [[o.X, o.Y, o.Z], [z.X, z.Y, z.Z]]

GRIPPER = list(GRIP_PARTS)
chain = [("shoulder_bracket", L1), ("shoulder_roll", L2), ("upper_arm", L3), ("elbow", L4), ("forearm", L5), ("hand", L6)]
names = [c[0] for c in chain]
servos_after = {n: [f"{kind}_{k}" for k in range(i + 2, 8) for kind in ("servo",)] for i, n in enumerate(names)}
JOINTS = []
# signs follow the right-hand rule about each axis: elbow flexion (forearm forward, +X) is negative about +Y,
# shoulder abduction (arm outward, +Y) is positive about +X
RANGES = {"shoulder_bracket": [-115, 115], "shoulder_roll": [-30, 115], "upper_arm": [-110, 110], "elbow": [-110, 0],
          "forearm": [-90, 90], "hand": [-90, 90]}
HUBS = {"upper_arm": "upper_arm_hub", "forearm": "forearm_hub"}   # printed separately, rigid with their link
for i, (n, L) in enumerate(chain):
    carry = names[i + 1:] + [HUBS[m] for m in names[i:] if m in HUBS] + servos_after[n] + GRIPPER
    JOINTS.append({"part": n, "axis": axis_of(L), "range": RANGES[n], "carry": [c for c in carry if c != n]})
# how the gripper parts are held where the fastener is not modelled (the fastening check reads this)
# ---- declarations added Nov 11 (the check matrix found these checks never ran on the leader arm) ----
# A leader arm is moved by hand: its servos are read as encoders, so nothing here is an actuator load or a drive path.
CHECKS = {"actuators": "off: the servos are encoders moved by the operator's hand, not actuators driving a load",
          "drive": "off: no motor drives any link; the operator moves each one"}
# If torque is switched on to hold the pose (gravity hold / haptics), each servo must hold its joint's gravity torque:
# STS3215 stall 2.94 N m (12 V datasheet; ASSUMED lower at the 7.4 V many leader arms run) / safety 2
TORQUE_LIMIT = {n: 1.47 for n in ("shoulder_bracket", "shoulder_roll", "upper_arm", "elbow", "forearm", "hand")}
# The operator's push: 20 N sideways at the hand (ASSUMED, a firm push). The elbow turns freely, so the upper arm's
# box beam carries it as a force at the elbow holder (no moment through the joint) and bends at the collar spigot.
_Z_COL = Z3 - MZ - FORK_T - COLLAR_H                  # the beam's top shoulder under the J3 collar (roll_to_pitch)
STRUCTURE = [{"part": "upper_arm", "material": "PLA",   # ASSUMED: MATERIALS names only the TPU fingers
              "fixed": [{"at": [0.0, Y_C, _Z_COL - 4.0], "r": 16}],
              "loads": [{"at": [0.0, Y_C, Z4 + 15.0], "r": 18, "force": [20.0, 0.0, 0.0]}],
              "safety": 2, "max_deflection_mm": 1.0}]  # 1 mm at the elbow: ASSUMED, the operator feels more as slop
JOINS = [["crank", "servo_7", "on the servo's horn (the horn and its screws not modelled)"],
         ["rail", "rail_plate", "M2 screws (not modelled)"], ["rail_plate", "hand", "M2 screws (not modelled)"]] + \
    [[f"carriage_{s}", "rail", "MGN guide: the carriage is captured on its rail"] for s in ("left", "right")] + \
    [[f"jaw_{s}", f"carriage_{s}", "M2 screws (not modelled)"] for s in ("left", "right")] + \
    [[f"finger_{s}", f"jaw_{s}", "TPU finger pressed onto the jaw"] for s in ("left", "right")]

# ---- system requirements -> parts (CHOICES) ----
CHOICES = {"joint servos": {"needs": "a leader arm: read every joint's angle to ~0.1 deg, back-drivable by hand, one bus",
                            "pick": "Feetech STS3215 serial-bus servos (12-bit magnetic encoder, torque off to read)",
                            "over": "potentiometers: cheaper but noisy and need a wire each; hobby PWM servos: no position read-back"}}
