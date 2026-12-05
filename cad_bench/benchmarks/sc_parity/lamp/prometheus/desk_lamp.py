# DESIGN SPEC: DESK_LAMP - a USB-C powered LED desk lamp: a two-link spring-balanced arm that holds any pose, an LED
# head on a finned aluminium heatsink, a weighted round base, a professional consumer-product look.
#
# REQUIREMENTS (no person to ask: written for a small-batch maker, say so if they differ)
#   makes with : a 3D printer (PETG, 256 mm bed), aluminium tube stock cut to length and drilled on a drill press, one
#                CNC-milled aluminium part ordered from an online shop (the head), a laser-cut steel disc ordered cut.
#   for        : a reading / work light on a home desk, sold as a small-batch product; adults, indoors.
#   budget     : about 45 GBP of bought parts a lamp (LED 6, USB-C + driver board 8, springs 4, steel disc 9, tube 5,
#                fasteners / washers / cable 6, foot ring 3, knob + encoder 4).
#   owned      : nothing; every part bought or made.
#
# World: Z up, desk z = 0, the arm reaches toward +X, every joint axis runs along Y. The shoulder is at the back of
# the base; the lower arm rises forward, the upper arm reaches on, the head hangs on a friction pivot at its end.
#   base     : PETG shell (dome top, upright shoulder post with two cheek plates, all one print) over a laser-cut 6 mm
#              steel disc (the ballast, ~1 kg) held by 4 x M3 countersunk-from-below screws, on a silicone foot ring.
#              Inside: one driver board (FR4) screwed to two bosses under the top: the GCT USB4105 USB-C receptacle at
#              the back wall (5 V, 3 A adapter), a boost LED driver (constant current 400 mA at 8.5-9.5 V, PWM dimmed
#              by a small MCU) and the Alps EC11E encoder with push switch at the front, through the top on its M7
#              nut, an aluminium knob on its D-shaft: press for on / off, turn to dim.
#   arms     : two 16 x 1 mm 6063 aluminium tubes. Each tube is pressed into a printed hub at its joint end (vertical
#              dowel pin through hub and tube) and a printed fork fitting at its far end (vertical pin too). The joint:
#              the hub between the previous part's cheek plates on an M6 bolt + nyloc nut with a fibre friction washer
#              each side: the preload sets a friction torque (FRICTION) that holds whatever the springs leave.
#   balance  : Artemide Tolomeo's scheme: an extension spring inside each tube, anchored to the far pin, pulls a steel
#              cable that leaves the hub over a saddle pin and ties to a crank pin on the PREVIOUS link, above the
#              joint axis. With the anchor L_a along the arm and the crank pin r above the joint, the spring moment is
#              ~ k L_a r cos(elevation): the shape of the gravity moment, so the arm floats; the friction washers hold
#              the residual (a real spring has initial tension, and the elbow's pin is fixed on the lower arm).
#   head     : a 6061 heatsink milled from a 70 mm disc: 5 mm plate, 10 mm fins on top, a pivot lug in the middle;
#              the Cree CXB1304 COB on its underside under a printed clamp ring (2 x M2), a printed bezel (3 x M3)
#              carrying an opal acrylic diffuser; it tilts on an M4 bolt + nyloc between the yoke's cheeks.
#   wiring   : one 2-core 24 AWG silicone cable (OD 2.6) from the driver board up a channel in the post, a service loop
#              into the lower hub's underside, along the tube beside the spring, out of the elbow fork, a loop into
#              the upper hub, along the upper tube, out of the yoke, a loop into the heatsink and down to the COB's
#              pad: modelled (pcad.cable), routed in ELECTRICAL, rebuilt in every pose (FLEX).
#   checked  : every pose (MOTION: shoulder, elbow, head) for collisions, the springs against gravity (LOADS, the
#              residual vs FRICTION), tip-over at every pose (SUPPORT), the USB-C plug's room and the knob's finger
#              room (boards), the power budget and wire ratings (ELECTRICAL), the base's air (THERMAL), the LED's
#              case temperature and the head's rise (REQUIRE), print bed, CNC access on the head and knob.
#   ASSUMED  : spring rates and initial tensions (catalogue-style music-wire springs, stated per spring), the fibre
#              washers' friction (mu 0.25 on aluminium, typical), the driver's efficiency (88 %).

import math
import os
import sys
from build123d import *
from pcad import *
from boards import board, elec, info as binfo

C = (Align.CENTER, Align.CENTER, Align.MIN)
CC = (Align.CENTER, Align.CENTER, Align.CENTER)

# ---- the pose (MOTION) ----------------------------------------------------------------------------------------------
SHOULDER = 55.0                 # deg, lower arm elevation from horizontal (range 15 .. 55)
ELBOW = -15.0                   # deg, upper arm elevation from horizontal (range -40 .. 25; keep ELBOW <= SHOULDER)
HEAD = 0.0                      # deg, head tilt from plumb, nose (front) up positive (range -30 .. 30)
SHOULDER_RANGE, ELBOW_RANGE, HEAD_RANGE = (15.0, 55.0), (-40.0, 25.0), (-30.0, 30.0)
SHOULDER_NOM = 55.0             # the elbow's crank pin is set for this lower-arm elevation (exact balance there)

# ---- base -----------------------------------------------------------------------------------------------------------
BASE_R = 85.0                   # shell outer radius
SHELL_T = 2.4
Z_FOOT = 3.0                    # silicone foot ring z 0..3
DISC_T, DISC_R = 8.0, 81.0      # steel disc z 3..9
Z_DISC0 = Z_FOOT
Z_DISC1 = Z_DISC0 + DISC_T
Z_TOP = 34.0                    # shell top face
TOP_R = 6.0                     # shell top edge round
Z_TI = Z_TOP - SHELL_T          # top's underside
DISC_SCREWS = [(42.0, 42.0), (-42.0, 42.0), (-42.0, -42.0), (42.0, -42.0)]   # M3 x 10 up into shell bosses (inside the foot ring)
XS = -45.0                      # shoulder post axis
ZS = 92.0                       # shoulder joint axis height
POST_EXIT_Z = 60.0              # the LED wire leaves the post's front face here, below the cheeks
PCB_L, PCB_W, PCB_T = 120.0, 24.0, 1.6
PCB_TOP = 25.1                  # board top: the encoder body (6.5) seats on the shell top's underside
PCB_X0 = -(BASE_R - SHELL_T - 0.6)   # board back edge just inside the wall (the USB-C mouth sits on it)
PCB_Y0 = -PCB_W / 2
PCB_SCREWS = [(PCB_X0 + 14.0, 0.0), (PCB_X0 + PCB_L - 8.0, 0.0)]   # M2.5 x 6 from below into bosses under the top
USB_X = PCB_X0                  # receptacle mouth x (facing -X, out of the back)
ENC_X = PCB_X0 + PCB_L - 24.0   # encoder axis x
KNOB_D, KNOB_H = 24.0, 14.0

# ---- arms -----------------------------------------------------------------------------------------------------------
L1, L2 = 310.0, 290.0           # shoulder -> elbow, elbow -> head pivot
# each link: its tube, the hub at its joint end (dome + body along the arm, the tube socket, the cable slot with its
# saddle pin, a vertical dowel through hub and tube) and the lanes inside the tube (the spring on lane_y, the wire)
LOWER = {"tube_od": 20.0, "tube_id": 18.0, "hub_r": 13.0, "hub_w": 24.0, "hub_l": 56.0, "bore_x0": 10.0, "tube_x0": 38.0,
         "slot": (6.0, 38.0, -2.5, 2.5), "saddle": (30.0, 9.0), "pin_x": 48.0, "pin_y": -3.5, "q_x": 54.0,
         "lane_y": 0.0, "wire": (-7.55, 0.0), "spring_od": 12.0, "spring_wire": 1.4}
UPPER = {"tube_od": 16.0, "tube_id": 14.0, "hub_r": 11.0, "hub_w": 20.0, "hub_l": 50.0, "bore_x0": 10.0, "tube_x0": 32.0,
         "slot": (6.0, 32.0, -0.5, 4.5), "saddle": (24.0, 7.0), "pin_x": 42.0, "pin_y": -1.0, "q_x": 48.0,
         "lane_y": 2.0, "wire": (-5.0, 0.0), "spring_od": 8.0, "spring_wire": 0.9}
SADDLE_D = 2.0                  # saddle pin across the slot (the cable rides over it)
PIN_D = 2.5                     # vertical dowels through hub / fitting and tube
WASHER_T = 1.0                  # fibre friction washers (OD 16, ID 6.4)
WIRE_OD = 2.6                   # the LED wire (2 x 24 AWG silicone)
WIRE_HOLE_R = 2.8               # its holes in and out of the fittings (room for the bend)
R_CRANK = 34.0                  # crank pin above each joint axis (on the previous link)
CRANK_D = 4.0                   # dowel pins
FORK_SOCK_X0, FORK_SOCK_X1 = -50.0, -14.0   # fitting socket along the arm (tube inside from -50 to -32)
ANCHOR_X = -42.0                # spring anchor pin (vertical) through the fitting's socket and the tube: it retains the tube
FORK_SOCK_X1_TUBE = -32.0       # the tube's end inside the fitting's socket (18 mm in)
ANCHOR_D = 3.0
CHEEK_GAP, CHEEK_T = LOWER["hub_w"] / 2 + WASHER_T, 5.0      # shoulder cheeks round the lower hub + washers
FORK_Y_IN, FORK_T = UPPER["hub_w"] / 2 + WASHER_T, 5.0        # elbow cheeks round the upper hub + washers
YOKE_Y_IN, YOKE_T = 7.0, 4.0    # head yoke cheeks round the head's 12 mm lug + washers
YOKE_SOCK_X1 = -18.0            # the yoke's socket stops short of the lug's sweep (the head tilts +-45 deg on it)
POST_W = 2 * (CHEEK_GAP + CHEEK_T)

# ---- head -----------------------------------------------------------------------------------------------------------
HS_R, HS_PLATE, FIN_H, FIN_T, FIN_PITCH = 33.0, 4.0, 9.0, 2.0, 7.0
LUG_W, LUG_T, LUG_H = 16.0, 12.0, 40.0   # pivot lug: 16 along x, 12 across y, the pivot 40 above the plate's top
BEZEL_H, BEZEL_T = 15.0, 2.4
DIFF_T = 2.0
BEZEL_SCREWS_R = 25.5            # ears joined to the wall, their counterbores clear of the rim's round
BEZEL_CB = 3.0                  # counterbore depth: the M3 head flush with the floor
LIGHT_R = 18.0                  # the light's opening (115 deg beam: clear to ~56 deg off axis)
EAR_R = 5.2                     # screw ears: merge with the bezel's wall
DIFF_R = BEZEL_SCREWS_R - EAR_R - 0.4   # opal disc on the floor, inside the screw ears
CLAMP_SCREWS_X = 9.0
HS_WIRE = (-14.0, -10.5)        # the LED wire's hole through the heatsink plate (in a fin slot, beside the lug)

# ---- electrical ------------------------------------------------------------------------------------------------------
LED_V, LED_A = 8.8, 0.4         # CXB1304 9 V class at 400 mA (3.5 W in, ~1.3 W light)
DRIVER_EFF = 0.88
LED_LIGHT = 0.36                # radiant fraction of the input at 400 mA (warm white, 80 CRI)


def frame(origin, elev_deg):
    """an arm frame: local x along the link (elevation elev from +X in the XZ plane), y = world Y, z 'up' across it"""
    t = math.radians(elev_deg)
    return Location(Plane(origin=tuple(origin), x_dir=(math.cos(t), 0, math.sin(t)), z_dir=(-math.sin(t), 0, math.cos(t))))


def at(loc, p):
    """a local point through a Location"""
    return (loc * Pos(*p)).position


def cyl_x(r, x0, x1, y=0.0, z=0.0):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0, align=C)


def cyl_y(r, y0, y1, x=0.0, z=0.0):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=C)


def plate_xz(points, radii, y0, y1):
    """a rounded plate in the XZ plane between y0 and y1 (local x -> X, local y -> Z)"""
    return rounded_profile(points, radii, y1 - y0, plane=Plane(origin=(0, y1, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))


# ======================================== base: shell + post + cheeks (one print) =======================================
def base_shell():
    sh = Pos(0, 0, Z_FOOT) * Cylinder(BASE_R, Z_TOP - Z_FOOT, align=C)
    sh = safe_fillet(sh, sh.edges().group_by(Axis.Z)[-1], TOP_R)
    sh -= Pos(0, 0, Z_FOOT - 0.1) * Cylinder(BASE_R - SHELL_T, Z_TI - Z_FOOT + 0.1, align=C)
    # the shoulder post: a rounded column from the top up to the cheeks
    post = rounded_profile([(XS - 24, -POST_W / 2), (XS + 24, -POST_W / 2), (XS + 24, POST_W / 2), (XS - 24, POST_W / 2)],
                           10.0, 72.0 - Z_TI + 1.0, plane=Plane.XY.offset(Z_TI - 1.0))
    sh += post
    for s in (1, -1):                                       # cheek plates round the shoulder joint, up past the crank pin
        y1 = s * POST_W / 2 if s > 0 else -CHEEK_GAP
        sh += plate_xz([(XS - 22, 66.0), (XS + 22, 66.0), (XS + 22, ZS + 38.0), (XS - 22, ZS + 38.0)],
                       [0, 0, 22.0, 22.0], y1 - CHEEK_T, y1)
    sh = unify(sh)
    sh -= cyl_y(3.2, -30, 30, XS, ZS)                       # M6 shoulder bolt
    sh -= cyl_y(CRANK_D / 2, -30, 30, XS, ZS + R_CRANK)      # crank pin
    sh -= Pos(XS - 8, -6.0, Z_TI - 1.0) * Cylinder(2.6, POST_EXIT_Z + 2.6 - Z_TI + 1.0, align=C)   # LED wire channel up
    sh -= cyl_x(2.2, XS - 8, XS + 26, -6.0, POST_EXIT_Z)                                        # ... and out the front
    for (x, y) in DISC_SCREWS:                              # bosses down to the disc, pilot holes for M3
        sh += Pos(x, y, Z_DISC1) * Cylinder(4.0, Z_TI - Z_DISC1 + 0.5, align=C)
        sh -= Pos(x, y, Z_DISC1 - 0.1) * Cylinder(tap_drill_d("M3") / 2, 8.0, align=C)
    for (x, y) in PCB_SCREWS:                               # bosses under the top for the driver board
        sh += Pos(x, y, PCB_TOP) * Cylinder(3.0, Z_TI - PCB_TOP + 0.5, align=C)
        sh -= Pos(x, y, PCB_TOP - 0.1) * Cylinder(tap_drill_d("M2.5") / 2, 5.0, align=C)
    sh -= Pos(ENC_X, 0, Z_TI - 0.5) * Cylinder(3.6, SHELL_T + 1.0, align=C)        # encoder bushing (M7)
    usb_zc = PCB_TOP + (0.37 + 2.93) / 2                    # the plug shell's centre
    sh -= Pos(-BASE_R + SHELL_T / 2, 0, usb_zc) * Box(SHELL_T + 2.0, 10.0, 4.2, align=CC)   # USB-C opening
    return edge_break(sh, 1.2, keep=lambda e: e.center().Z < Z_FOOT + 0.05 or abs(abs(e.center().Y) - CHEEK_GAP) < 0.05)


shell = base_shell()
disc = Pos(0, 0, Z_DISC0) * Cylinder(DISC_R, DISC_T, align=C)
for (x, y) in DISC_SCREWS:
    disc -= Pos(x, y, Z_DISC0 - 0.1) * Cylinder(clearance_hole_d("M3") / 2, DISC_T + 0.2, align=C)
    disc -= Pos(x, y, Z_DISC0 - 0.1) * Cylinder(3.0, 3.3, align=C)          # counterbore: the head sits flush
disc -= Pos(0, 0, Z_DISC0 - 0.1) * Cylinder(20.0, DISC_T + 0.2, align=C)     # a window under the board (its pins)
disc = edge_break(disc, 0.5)
foot_ring = Pos(0, 0, 0) * (Cylinder(80.0, Z_FOOT, align=C) - Cylinder(68.0, Z_FOOT, align=C))
screws_disc = {f"screw_disc_{k}": Pos(x, y, Z_DISC0 + 3.2) * Rot(180, 0, 0) * socket_head_screw("M3", 10, thread="pilot")
               for k, (x, y) in enumerate(DISC_SCREWS)}

# ---- driver board, USB-C, encoder, knob -------------------------------------------------------------------------------
usb_c = Pos(USB_X, 0, PCB_TOP) * Rot(0, 0, -90) * Pos(-8.94 / 2, 0, 0) * board("usb_c_gct_usb4105")
encoder = Pos(ENC_X - 6.0, -6.25, PCB_TOP) * board("encoder_alps_ec11e_sw")   # its axis at (6.0, 6.25)
pcb = Pos(PCB_X0, PCB_Y0, PCB_TOP - PCB_T) * Box(PCB_L, PCB_W, PCB_T, align=(Align.MIN, Align.MIN, Align.MIN))
pcb = fillet(pcb.edges().filter_by(Axis.Z), 2.0)
for (x, y) in PCB_SCREWS:
    pcb -= Pos(x, y, PCB_TOP - PCB_T - 0.1) * Cylinder(clearance_hole_d("M2.5") / 2, PCB_T + 0.2, align=C)
for s_ in usb_c.solids():                                   # the receptacle's shield pegs' plated slots
    bb = s_.bounding_box()
    if bb.min.Z < PCB_TOP - 0.05 and bb.size.X < 12 and bb.size.Y < 12:
        pcb -= Pos(bb.center().X, bb.center().Y, PCB_TOP - PCB_T - 0.5) * Box(bb.size.X + 0.3, bb.size.Y + 0.3, PCB_T + 1.0, align=C)
screws_pcb = {f"screw_pcb_{k}": Pos(x, y, PCB_TOP - PCB_T) * Rot(180, 0, 0) * socket_head_screw("M2.5", 6, thread="pilot")
              for k, (x, y) in enumerate(PCB_SCREWS)}
nut_encoder = Pos(ENC_X, 0, Z_TOP) * (extrude(RegularPolygon(10.0 / math.sqrt(3), 6), 2.0) - Cylinder(3.5, 2.0, align=C))   # M7 x 0.75 panel nut, 10 AF (ASSUMED)
knob = Pos(ENC_X, 0, Z_TOP + 2.5) * Cylinder(KNOB_D / 2, KNOB_H, align=C)
knob = safe_fillet(knob, knob.edges().group_by(Axis.Z)[-1], 2.0)
knob -= Pos(ENC_X, 0, Z_TOP + 2.5 - 0.1) * Cylinder(4.5, 4.0, align=C)                 # clears the nut and bushing
_shaft_top = PCB_TOP + binfo("encoder_alps_ec11e_sw")["shaft_top"]                                                          # the encoder's shaft end
knob -= Pos(ENC_X, 0, Z_TOP + 2.5 + 3.8) * (Cylinder(3.05, _shaft_top + 0.6 - (Z_TOP + 2.5 + 3.8), align=C)
                                           - Pos(0, 1.5 + 2.0, 0) * Box(8, 4, 40))   # D-bore past the shaft's end
knob = edge_break(knob, 0.4, keep=lambda e: e.center().Z > Z_TOP + 2.5 + KNOB_H - 3)


# ======================================== the arm's printed fittings ====================================================
def arm_hub(k):
    """the hub at a link's joint end, in the link's frame: dome about the joint axis, body along +x, the tube
    socket, the cable slot and saddle pin, the vertical dowel, the LED wire hole from below"""
    R, L = k["hub_r"], k["hub_l"]
    h = cyl_x(R, 0, L) + Sphere(R)
    h &= Box(300, k["hub_w"], 300)                                         # flat faces for the washers
    h -= cyl_y(3.2, -20, 20)                                               # M6 bolt
    h -= cyl_x(k["tube_id"] / 2, k["bore_x0"], L + 1)                       # cavity
    h -= cyl_x(k["tube_od"] / 2 + 0.1, k["tube_x0"], L + 1)                  # tube socket
    x0, x1, y0, y1 = k["slot"]
    h -= Pos((x0 + x1) / 2, (y0 + y1) / 2, R / 2 + 1) * Box(x1 - x0, y1 - y0, R + 2, align=CC)   # cable slot
    sx, sz = k["saddle"]
    h -= cyl_y(SADDLE_D / 2 + 0.05, -8, 8, sx, sz)                         # saddle pin
    h -= Pos(k["pin_x"], k["pin_y"], 0) * Cylinder(PIN_D / 2 + 0.05, 40, align=CC)   # vertical dowel
    wy, wz = k["wire"]
    h -= Pos(18.0, wy, -(R + 5) / 2) * Cylinder(WIRE_HOLE_R, R + 5, align=CC)   # LED wire in from below, into the cavity
    return edge_break(h, 1.0, keep=lambda e: abs(abs(e.center().Y) - k["hub_w"] / 2) < 0.05)


def fork_fitting(k, cheeks, cheek_y_in, cheek_t, wire_exit="top", sock_x1=FORK_SOCK_X1):
    """a link's far-end fitting in the link's frame (origin on the next joint's axis, the tube from -x): a socket on
    the tube, a bridge block, two cheek plates (a rounded outline in x, z), the spring anchor and tube dowel pins"""
    R = k["hub_r"]
    f = cyl_x(R, FORK_SOCK_X0, sock_x1)
    yo = cheek_y_in + cheek_t
    f += Pos(sock_x1 - 9.0, 0, 0) * Box(14.0, 2 * yo, 20.0, align=CC)
    for s in (1, -1):
        y1 = yo if s > 0 else -cheek_y_in
        f += plate_xz(cheeks[0], cheeks[1], y1 - cheek_t, y1)
    f = unify(f)
    f -= cyl_x(k["tube_id"] / 2, FORK_SOCK_X0 - 1, min(-18.0, sock_x1 - 4.0))   # cavity (the spring, the wire)
    f -= cyl_x(k["tube_od"] / 2 + 0.1, FORK_SOCK_X0 - 1, -32.0)              # tube socket
    f -= Pos(ANCHOR_X, k["lane_y"], 0) * Cylinder(ANCHOR_D / 2 + 0.05, 40, align=CC)   # spring anchor pin (vertical)
    zs = 1 if wire_exit == "top" else -1
    f -= Pos(-22.0, k["wire"][0], zs * (R - 6)) * Cylinder(WIRE_HOLE_R, 14.0, align=CC)   # LED wire out of the cavity
    return f


def elbow_fork():
    f = fork_fitting(LOWER, ([(-30.0, -22.0), (36.0, -22.0), (36.0, 28.0), (-30.0, 28.0)], [12.0, 12.0, 12.0, 12.0]),
                     FORK_Y_IN, FORK_T, "bottom")
    f -= cyl_y(3.2, -20, 20)                                               # M6 elbow bolt
    f -= cyl_y(CRANK_D / 2 + 0.05, -20, 20, *P2_LOCAL)                     # crank pin for the upper arm's spring
    return edge_break(f, 1.0, keep=lambda e: abs(abs(e.center().Y) - FORK_Y_IN) < 0.05)


def head_yoke():
    f = fork_fitting(UPPER, ([(-20.0, -14.0), (14.0, -14.0), (14.0, 12.0), (-20.0, 12.0)], [8.0, 8.0, 8.0, 8.0]),
                     YOKE_Y_IN, YOKE_T, "bottom", sock_x1=YOKE_SOCK_X1)
    f -= cyl_y(2.2, -20, 20)                                               # M4 head bolt
    return edge_break(f, 1.0, keep=lambda e: abs(abs(e.center().Y) - YOKE_Y_IN) < 0.05)


# the elbow's crank pin: 'up' in world at SHOULDER_NOM, written in the lower arm's frame
_tn = math.radians(SHOULDER_NOM)
P2_LOCAL = (R_CRANK * math.sin(_tn), R_CRANK * math.cos(_tn))               # (x, z) in the lower arm frame at the elbow

HUB_LOWER, HUB_UPPER = arm_hub(LOWER), arm_hub(UPPER)
ELBOW_FORK = elbow_fork()
YOKE = head_yoke()


def tube(k, length):
    t = cyl_x(k["tube_od"] / 2, 0, length) - cyl_x(k["tube_id"] / 2, -1, length + 1)
    t -= Pos(k["pin_x"] - k["tube_x0"], k["pin_y"], 0) * Cylinder(PIN_D / 2 + 0.05, 30, align=CC)       # hub dowel
    t -= Pos(length + ANCHOR_X - FORK_SOCK_X1_TUBE, k["lane_y"], 0) * Cylinder(ANCHOR_D / 2 + 0.05, 30, align=CC)   # anchor pin (retains it)
    return edge_break(t, 0.3)


TUBE1_L = (L1 + FORK_SOCK_X1_TUBE) - LOWER["tube_x0"]      # from the hub's socket to the fork socket's bottom
TUBE2_L = (L2 + FORK_SOCK_X1_TUBE) - UPPER["tube_x0"]
TUBE1, TUBE2 = tube(LOWER, TUBE1_L), tube(UPPER, TUBE2_L)


# ======================================== the head ======================================================================
def heatsink():
    """milled from a 70 mm 6061 disc: plate, fins along x on top, the pivot lug in the middle (head frame: the pivot
    axis along y through the origin, the plate LUG_H below)"""
    z_top = -LUG_H                                                          # plate top face
    hs = Pos(0, 0, z_top - HS_PLATE) * Cylinder(HS_R, HS_PLATE + FIN_H, align=C)
    n = int(HS_R * 2 // FIN_PITCH)
    for k in range(-n // 2 - 1, n // 2 + 2):
        yc = k * FIN_PITCH + FIN_PITCH / 2
        if abs(yc) < LUG_T / 2 + FIN_T / 2:                                  # the lug's block keeps its fins
            continue
        hs -= Pos(0, yc, z_top + FIN_H / 2 + 1) * Box(2 * HS_R + 2, FIN_PITCH - FIN_T, FIN_H + 2, align=CC)
    lug = plate_xz([(-LUG_W / 2, z_top - 1), (LUG_W / 2, z_top - 1), (LUG_W / 2, 0), (-LUG_W / 2, 0)],
                   [0, 0, LUG_W / 2, LUG_W / 2], -LUG_T / 2, LUG_T / 2)
    hs += lug
    hs = unify(hs)
    hs -= cyl_y(2.2, -10, 10)                                               # M4 pivot bolt
    hs -= Pos(*HS_WIRE, z_top - HS_PLATE - 1) * Cylinder(2.0, HS_PLATE + 2, align=C)   # LED wire down to the COB
    for s in (1, -1):                                                        # COB clamp: 2 x M2 tapped
        hs -= Pos(s * CLAMP_SCREWS_X, 0, z_top - HS_PLATE - 0.1) * Cylinder(tap_drill_d("M2") / 2, 4.0, align=C)
    for k in range(3):                                                       # bezel: 3 x M3 tapped
        a = math.radians(90 + 120 * k)
        hs -= Pos(BEZEL_SCREWS_R * math.cos(a), BEZEL_SCREWS_R * math.sin(a), z_top - HS_PLATE - 0.1) * Cylinder(tap_drill_d("M3") / 2, 4.5, align=C)
    return edge_break(hs, 0.5, chamfer=True, keep=lambda e: abs(abs(e.center().Y) - LUG_T / 2) < 0.05 and e.center().Z > z_top)


def bezel():
    z1 = -LUG_H - HS_PLATE                                                   # heatsink underside
    b = Pos(0, 0, z1 - BEZEL_H) * Cylinder(HS_R, BEZEL_H, align=C)
    b = safe_fillet(b, b.edges().group_by(Axis.Z)[0], 3.0)
    b -= Pos(0, 0, z1 - BEZEL_H + 2.0) * Cylinder(HS_R - BEZEL_T, BEZEL_H, align=C)      # open to the heatsink
    b -= Pos(0, 0, z1 - BEZEL_H - 1) * Cylinder(LIGHT_R, 4.0, align=C)                    # the light's opening
    for k in range(3):                                                       # screw ears inside the rim
        a = math.radians(90 + 120 * k)
        x, y = BEZEL_SCREWS_R * math.cos(a), BEZEL_SCREWS_R * math.sin(a)
        b += Pos(x, y, z1 - BEZEL_H + 2.0) * Cylinder(EAR_R, BEZEL_H - 2.0, align=C)
        b -= Pos(x, y, z1 - BEZEL_H - 0.1) * Cylinder(clearance_hole_d("M3") / 2, BEZEL_H + 0.2, align=C)
        b -= Pos(x, y, z1 - BEZEL_H - 0.1) * Cylinder(3.0, BEZEL_CB + 0.1, align=C)   # counterbore: driven from below
    return edge_break(b, 0.8, keep=lambda e: e.center().Z > z1 - 0.05)


def cob_clamp():
    z1 = -LUG_H - HS_PLATE
    c = Pos(0, 0, z1 - 1.15 - 1.5) * Cylinder(11.0, 1.5, align=C)
    for s in (1, -1):
        c += Pos(s * CLAMP_SCREWS_X, 0, z1 - 1.15 - 1.5) * Cylinder(3.2, 1.5, align=C)
        c -= Pos(s * CLAMP_SCREWS_X, 0, z1 - 1.15 - 1.6) * Cylinder(clearance_hole_d("M2") / 2, 2.0, align=C)
    c = unify(c)
    c -= Pos(0, 0, z1 - 1.15 - 1.6) * Cylinder(4.2, 2.0, align=C)            # over the LES
    c -= Pos(0, 0, z1 - 1.15 - 0.6) * Box(13.35 + 0.4, 13.35 + 0.4, 1.2, align=CC)   # the COB's pocket (0.6 deep)
    c -= Pos(-8.0, -8.0, z1 - 1.15 - 0.75) * Rot(0, 0, 45) * Box(12.0, 3.4, 1.7, align=CC)   # notch: the wire to the + pad
    return edge_break(c, 0.3)


HEATSINK, BEZEL, CLAMP = heatsink(), bezel(), cob_clamp()
_z1 = -LUG_H - HS_PLATE
DIFFUSER = Pos(0, 0, _z1 - BEZEL_H + 2.0) * Cylinder(DIFF_R, DIFF_T, align=C)     # on the floor, inside the ears
COB = Pos(-13.35 / 2, 13.35 / 2, _z1) * Rot(180, 0, 0) * board("cxb1304", cooling="heatsink")   # LES down


# ======================================== springs (the balance) ========================================================
# an extension spring inside each tube between the far anchor pin (A) and a steel cable that leaves the hub over the
# saddle pin to the crank pin (P) on the previous link. Tension T = F0 + k (L - L0) along the cable path P-S-Q-A.
SPRING1 = {"k": 0.80, "F0": 8.0, "L0": 72.0, "wire": LOWER["spring_wire"], "od": LOWER["spring_od"],
           "spec": "music wire extension spring, OD 12, wire 1.4, 72 free (40 coils + hooks), k 0.80 N/mm, initial tension 8 N, 70 N max"}
SPRING2 = {"k": 0.30, "F0": 3.0, "L0": 60.0, "wire": UPPER["spring_wire"], "od": UPPER["spring_od"],
           "spec": "music wire extension spring, OD 8, wire 0.9, 60 free, k 0.30 N/mm, initial tension 3 N, 25 N max"}


def spring_path(k, fr, link_len, p_world):
    """the cable + spring path for a link in frame fr: P (crank pin, world) -> over the saddle pin -> Q (on the
    spring's lane) -> anchor A (world)"""
    sx, sz = k["saddle"]
    saddle = (sx, k["lane_y"], sz + SADDLE_D / 2 + 0.75)                      # the cable's centre over the pin
    a = at(fr, (link_len + ANCHOR_X, k["lane_y"], 0))
    return [p_world, at(fr, saddle), at(fr, (k["q_x"], k["lane_y"], 0.0)), a]


def path_len(pts):
    return sum((Vector(*pts[i + 1]) - Vector(*pts[i])).length for i in range(len(pts) - 1))


def spring_between(wire_d, od, axis_from, axis_to, pin_axis, free_length):
    """pcad.extension_spring drawn hook to hook between two points, its hook loops square to ``pin_axis`` (the loop
    at axis_to wraps the anchor pin)"""
    d = Vector(*axis_to) - Vector(*axis_from)
    x = Vector(*pin_axis).cross(d.normalized())
    return Location(Plane(origin=tuple(axis_from), x_dir=tuple(x.normalized()), z_dir=tuple(d.normalized()))) * \
        extension_spring(wire_d, od, d.length, free_length=free_length)


# ======================================== poses ==========================================================================
O1 = Vector(XS, 0, ZS)
F1 = frame(O1, SHOULDER)
O2 = at(F1, (L1, 0, 0))
F2 = frame(O2, ELBOW)
O3 = at(F2, (L2, 0, 0))
# the head's frame: built hanging straight down from the pivot, tilted HEAD about the pivot's y axis
FH = Location(Plane(origin=tuple(O3), x_dir=(math.cos(math.radians(HEAD)), 0, -math.sin(math.radians(HEAD))),
                    z_dir=(math.sin(math.radians(HEAD)), 0, math.cos(math.radians(HEAD)))))
P1 = Vector(XS, 0, ZS + R_CRANK)                                              # shoulder crank pin (on the base)
P2 = at(F1, (L1 + P2_LOCAL[0], 0, P2_LOCAL[1]))                               # elbow crank pin (on the lower arm)

# the cable lengths: set so the spring's tension balances gravity at the middle of each range (computed below from
# the parts' masses: see balance())
PATH1 = spring_path(LOWER, F1, L1, P1)
PATH2 = spring_path(UPPER, F2, L2, P2)

# ---- the joints' bought parts ------------------------------------------------------------------------------------------
def washer_pair(fr, r_out, y_in, t):
    return {"+": fr * Pos(0, y_in, 0) * Rot(-90, 0, 0) * (Cylinder(r_out, t, align=C) - Cylinder(3.2, t, align=C)),
            "-": fr * Pos(0, -y_in - t, 0) * Rot(-90, 0, 0) * (Cylinder(r_out, t, align=C) - Cylinder(3.2, t, align=C))}


def joint_bolt(fr, size, length, y_head):
    """a bolt along -y from its head's bearing face at +y_head, with its nyloc nut at -y_head"""
    bolt = fr * Pos(0, y_head, 0) * Rot(-90, 0, 0) * socket_head_screw(size, length, thread="cosmetic")
    nut = fr * Pos(0, -y_head, 0) * Rot(90, 0, 0) * hex_nut(size)
    return bolt, nut


W1 = washer_pair(frame(O1, 0), 8.0, LOWER["hub_w"] / 2, WASHER_T)
W2 = washer_pair(frame(O2, 0), 8.0, UPPER["hub_w"] / 2, WASHER_T)
W3 = washer_pair(frame(O3, 0), 6.0, LUG_T / 2, WASHER_T)
BOLT1, NUT1 = joint_bolt(frame(O1, 0), "M6", 45, CHEEK_GAP + CHEEK_T)
BOLT2, NUT2 = joint_bolt(frame(O2, 0), "M6", 40, FORK_Y_IN + FORK_T)
BOLT3, NUT3 = joint_bolt(frame(O3, 0), "M4", 25, YOKE_Y_IN + YOKE_T)
CRANK1 = Pos(XS, 0, ZS + R_CRANK) * Rot(90, 0, 0) * Cylinder(CRANK_D / 2, 2 * (CHEEK_GAP + CHEEK_T), align=CC)
CRANK2 = F1 * Pos(L1 + P2_LOCAL[0], 0, P2_LOCAL[1]) * Rot(90, 0, 0) * Cylinder(CRANK_D / 2, 2 * (FORK_Y_IN + FORK_T), align=CC)


def dowel(d, length):
    p = Cylinder(d / 2, length, align=CC)
    return chamfer(p.edges(), 0.3)


DOWELS = {}
for nm, k, fr, x in (("pin_hub_lower", LOWER, F1, LOWER["pin_x"]), ("pin_hub_upper", UPPER, F2, UPPER["pin_x"])):
    DOWELS[nm] = fr * Pos(x, k["pin_y"], 0) * dowel(PIN_D, 2 * k["hub_r"])
for nm, k, fr, x in (("pin_anchor_lower", LOWER, F1, L1 + ANCHOR_X), ("pin_anchor_upper", UPPER, F2, L2 + ANCHOR_X)):
    DOWELS[nm] = fr * Pos(x, k["lane_y"], 0) * dowel(ANCHOR_D, 2 * k["hub_r"])
SADDLES = {"pin_saddle_lower": F1 * Pos(LOWER["saddle"][0], 0, LOWER["saddle"][1]) * Rot(90, 0, 0) * dowel(SADDLE_D, 16.0),
           "pin_saddle_upper": F2 * Pos(UPPER["saddle"][0], 0, UPPER["saddle"][1]) * Rot(90, 0, 0) * dowel(SADDLE_D, 16.0)}

# ---- screws of the head ---------------------------------------------------------------------------------------------
screws_head = {}
for k in range(3):
    a = math.radians(90 + 120 * k)
    x, y = BEZEL_SCREWS_R * math.cos(a), BEZEL_SCREWS_R * math.sin(a)
    screws_head[f"screw_bezel_{k}"] = FH * Pos(x, y, _z1 - BEZEL_H + BEZEL_CB) * Rot(180, 0, 0) * socket_head_screw("M3", 16, thread="pilot")
for k, s in enumerate((1, -1)):
    screws_head[f"screw_clamp_{k}"] = FH * Pos(s * CLAMP_SCREWS_X, 0, _z1 - 1.15 - 1.5) * Rot(180, 0, 0) * socket_head_screw("M2", 5, thread="pilot")

# ======================================== parts ==========================================================================
parts = {"base_shell": shell, "base_disc": disc, "foot_ring": foot_ring, **screws_disc,
         "driver_pcb": pcb, "usb_c": usb_c, "encoder": encoder, "nut_encoder": nut_encoder, "knob": knob, **screws_pcb,
         "hub_lower": F1 * HUB_LOWER, "tube_lower": F1 * Pos(LOWER["tube_x0"], 0, 0) * TUBE1, "elbow_fork": F1 * Pos(L1, 0, 0) * ELBOW_FORK,
         "hub_upper": F2 * HUB_UPPER, "tube_upper": F2 * Pos(UPPER["tube_x0"], 0, 0) * TUBE2, "head_yoke": F2 * Pos(L2, 0, 0) * YOKE,
         "heatsink": FH * HEATSINK, "bezel": FH * BEZEL, "diffuser": FH * DIFFUSER, "cob": FH * COB, "cob_clamp": FH * CLAMP,
         **screws_head,
         "washer_shoulder_l": W1["+"], "washer_shoulder_r": W1["-"], "bolt_shoulder": BOLT1, "nut_shoulder": NUT1,
         "washer_elbow_l": W2["+"], "washer_elbow_r": W2["-"], "bolt_elbow": BOLT2, "nut_elbow": NUT2,
         "washer_head_l": W3["+"], "washer_head_r": W3["-"], "bolt_head": BOLT3, "nut_head": NUT3,
         "pin_crank_shoulder": CRANK1, "pin_crank_elbow": CRANK2, **DOWELS, **SADDLES}

# ---- masses (for the balance and the stability), before the springs and the cable -----------------------------------
DENSITY = {"base_shell": 1.27, "base_disc": 7.85, "foot_ring": 1.2, "driver_pcb": 1.9, "nut_encoder": 8.4, "knob": 2.7,
           "hub_lower": 1.27, "hub_upper": 1.27, "elbow_fork": 1.27, "head_yoke": 1.27, "tube_lower": 2.7, "tube_upper": 2.7,
           "heatsink": 2.7, "bezel": 1.27, "diffuser": 1.19, "cob_clamp": 1.27,
           **{n: 1.4 for n in parts if n.startswith("washer_")}, **{n: 7.85 for n in parts if n.startswith(("pin_", "bolt_", "nut_", "screw_"))}}
MASSES = {"spring_lower": 9.0, "spring_upper": 7.0, "cable_lower": 1.0, "cable_upper": 1.0, "wire_led": 8.0}


def _mass_g(n):
    return parts[n].volume / 1000.0 * DENSITY.get(n, 1.27)


def moment_about(names, origin):
    """the gravity moment (N m, about +Y: positive lifts the link toward +x) of parts about a joint, plus (mass kg)"""
    m, mx = 0.0, 0.0
    for n in names:
        g = _mass_g(n)
        c = parts[n].center(CenterOf.MASS)
        m += g
        mx += g * (c.X - origin.X)
    return mx * 9.81e-6, m / 1000.0


UPPER_SET = ["hub_upper", "tube_upper", "head_yoke", "heatsink", "bezel", "diffuser", "cob", "cob_clamp", *screws_head,
             "washer_head_l", "washer_head_r", "bolt_head", "nut_head", "pin_hub_upper", "pin_anchor_upper",
             "pin_saddle_upper"]
LOWER_SET = ["hub_lower", "tube_lower", "elbow_fork", "washer_elbow_l", "washer_elbow_r", "bolt_elbow", "nut_elbow",
             "pin_crank_elbow", "pin_hub_lower", "pin_anchor_lower", "pin_saddle_lower"]
MG2, M_UPPER = moment_about(UPPER_SET, O2)          # about the elbow, in this pose
MG1, M_LOWER = moment_about(LOWER_SET + UPPER_SET, O1)
# the extras not in parts yet (springs, cables, wire): add them at their links' mid points
MG2 += (MASSES["spring_upper"] + MASSES["cable_upper"] + 3.0) * 1e-3 * 9.81 * (at(F2, (L2 * 0.55, 0, 0)).X - O2.X) * 1e-3
MG1 += ((MASSES["spring_lower"] + MASSES["cable_lower"] + 3.0) * 1e-3 * 9.81 * (at(F1, (L1 * 0.5, 0, 0)).X - O1.X) * 1e-3
        + (MASSES["spring_upper"] + MASSES["cable_upper"] + 3.0) * 1e-3 * 9.81 * (at(F2, (L2 * 0.55, 0, 0)).X - O1.X) * 1e-3)


def balance(k, spring, link_len, r_pin_world_fn, elev_lo, elev_hi, elev_mid, origin, mg_at_pose, pose_elev, frame_fn):
    """pick the cable length so the spring's moment equals gravity's at elev_mid, then the worst residual over the
    range: the gravity moment of the link set scales as cos(elev) (its parts are rigid along the link)"""
    mg0 = -mg_at_pose / math.cos(math.radians(pose_elev))      # the moment at horizontal (gravity pulls down: < 0)

    def spring_moment(elev, cable_len):
        fr = frame_fn(elev)
        pts = spring_path(k, fr, link_len, r_pin_world_fn(elev))
        Lp = path_len(pts)
        x = Lp - cable_len - spring["L0"]
        T = max(0.0, spring["F0"] + spring["k"] * x) if x > 0 else 0.0
        # the cable's pull on the link acts at the saddle (toward P) and the spring's anchor is on the link
        s, p = Vector(*pts[1]), Vector(*pts[0])
        u = (p - s).normalized()
        r = s - origin
        return (r.X * u.Z - r.Z * u.X) * T * 1e-3, T, x                      # N m about +Y (lifts when > 0)

    # cable length so that the spring balances at elev_mid
    target = -mg0 * math.cos(math.radians(elev_mid))
    lo, hi = 50.0, 400.0
    for _ in range(50):
        mid = (lo + hi) / 2
        if spring_moment(elev_mid, mid)[0] > target:
            lo = mid
        else:
            hi = mid
    cable_len = (lo + hi) / 2
    worst, rows = 0.0, []
    for i in range(21):
        e = elev_lo + (elev_hi - elev_lo) * i / 20
        ms, T, x = spring_moment(e, cable_len)
        net = ms + mg0 * math.cos(math.radians(e))
        rows.append((e, ms, T, x))
        worst = max(worst, abs(net))
    return cable_len, worst, rows


CABLE1_L, RESID1, ROWS1 = balance(LOWER, SPRING1, L1, lambda e: P1, *SHOULDER_RANGE, 38.0, O1, MG1, SHOULDER, lambda e: frame(O1, e))
CABLE2_L, RESID2, ROWS2 = balance(UPPER, SPRING2, L2, lambda e: P2, *ELBOW_RANGE, -10.0, O2, MG2, ELBOW, lambda e: frame(O2, e))
SPRING1_L0_TOTAL, SPRING2_L0_TOTAL = CABLE1_L + SPRING1["L0"], CABLE2_L + SPRING2["L0"]
TENSION1 = max(0.0, SPRING1["F0"] + SPRING1["k"] * (path_len(PATH1) - SPRING1_L0_TOTAL))
TENSION2 = max(0.0, SPRING2["F0"] + SPRING2["k"] * (path_len(PATH2) - SPRING2_L0_TOTAL))

# ---- the springs and cables in this pose (FLEX: rebuilt every pose) --------------------------------------------------
def spring_and_cable(fr, path, spring, cable_len, name):
    """the cable from P over the saddle to Q and on along the lane to the spring's hook; the spring from there to A"""
    p, s, q, a = (Vector(*x) for x in path)
    used = (s - p).length + (q - s).length
    u = (a - q).normalized()
    hook = q + u * max(0.0, cable_len - used)                                  # the spring's near hook
    # the far hook loop wraps the anchor pin, its inside bearing on the pin's near side (the spring pulls toward q)
    hook_r = (spring["od"] - spring["wire"]) / 2
    end = a + u * (2 * hook_r - ANCHOR_D / 2 - 0.2)
    # the cable's loop round the crank pin: drawn from the pin's surface (the crimped loop wraps it)
    p0 = p + (s - p).normalized() * (CRANK_D / 2 - 0.02)
    cab = cable([tuple(p0), tuple(s), tuple(q), tuple(hook)], 1.5, bend_r=2.0)
    n = fr * Pos(0, 0, 1)
    pin_axis = tuple((n.position - fr.position))
    spr = spring_between(spring["wire"], spring["od"], tuple(hook), tuple(end), pin_axis, spring["L0"])
    return {f"cable_{name}": cab, f"spring_{name}": spr}


parts.update(spring_and_cable(F1, PATH1, SPRING1, CABLE1_L, "lower"))
parts.update(spring_and_cable(F2, PATH2, SPRING2, CABLE2_L, "upper"))

# ---- the LED wire (one 2-core cable from the board to the COB) --------------------------------------------------------
WY1, WY2 = LOWER["wire"][0], UPPER["wire"][0]
ROUTE = [(PCB_X0 + 60.0, -6.0, PCB_TOP + 1.35), (XS - 8, -6.0, PCB_TOP + 1.35),                    # along the board
         (XS - 8, -6.0, POST_EXIT_Z), (XS + 30.0, -6.0, POST_EXIT_Z),                               # up the post, out the front
         at(F1, (18.0, WY1, -LOWER["hub_r"] - 6.0)), at(F1, (18.0, WY1, -LOWER["hub_r"] + 2)), at(F1, (18.0, WY1, 0.0)),   # into the hub
         at(F1, (34.0, WY1, 0.0)), at(F1, (L1 - 26.0, WY1, 0.0)),                                             # along the tube
         at(F1, (L1 - 22.0, WY1, -(LOWER["hub_r"] - 6))), at(F1, (L1 - 22.0, WY1, -LOWER["hub_r"] - 6.0)),     # out of the fork's underside
         at(F2, (18.0, WY2, -UPPER["hub_r"] - 6.0)), at(F2, (18.0, WY2, -UPPER["hub_r"] + 2)), at(F2, (18.0, WY2, 0.0)),   # the upper hub
         at(F2, (34.0, WY2, 0.0)), at(F2, (L2 - 26.0, WY2, 0.0)),
         at(F2, (L2 - 22.0, WY2, -(UPPER["hub_r"] - 6))), at(F2, (L2 - 22.0, WY2, -UPPER["hub_r"] - 6.0)),      # out of the yoke's underside
         at(FH, (HS_WIRE[0], HS_WIRE[1], -LUG_H + FIN_H + 9.0)),                                             # over its fin slot
         at(FH, (HS_WIRE[0], HS_WIRE[1], -LUG_H + FIN_H + 3.0)), at(FH, (HS_WIRE[0], HS_WIRE[1], _z1 - 2.5)),  # down the slot, through the plate
         at(FH, (-4.9, -4.9, _z1 - 2.5))]                                                                     # to the + pad
parts["wire_led"] = cable(ROUTE, WIRE_OD, bend_r=4.0, smooth=False)

# ======================================== function ========================================================================
MU, PRELOAD_M6, R_MEAN_M6 = 0.25, 600.0, 5.5e-3            # fibre washer on aluminium, M6 nyloc set to ~600 N
FRICTION_SHOULDER = 2 * MU * PRELOAD_M6 * R_MEAN_M6         # two washer faces: 1.65 N m
FRICTION_ELBOW = 2 * MU * 450.0 * R_MEAN_M6                 # 1.24 N m
FRICTION_HEAD = 2 * MU * 150.0 * 4.0e-3                      # 0.3 N m
HEAD_SET = ["heatsink", "bezel", "diffuser", "cob", "cob_clamp", *screws_head]
MG_HEAD = sum(_mass_g(n) * 9.81e-3 * (parts[n].center(CenterOf.MASS).X - O3.X) * 1e-3 for n in HEAD_SET)

HEAT_W = LED_V * LED_A * (1 - LED_LIGHT)                    # heat the heatsink must shed (2.25 W)
H_CONV = 9.0                                                # W/m2K natural convection + radiation, black anodised
head_rise = HEAT_W / (H_CONV * parts["heatsink"].area * 1e-6 * 0.75)
TC_C = 35.0 + head_rise + HEAT_W * 1.0                      # LED case: ambient + sink rise + 1 K/W interface
RESID_SHOULDER_X = abs(MG2) * (1 - math.cos(math.radians(SHOULDER_RANGE[1] - SHOULDER_RANGE[0])))   # the elbow pin's tilt
TOTAL_MASS = sum(_mass_g(n) for n in parts if n in DENSITY) + sum(MASSES.values())

OUTPUTS = {"shoulder_residual_Nm": round(RESID1 + 0.0, 3), "elbow_residual_Nm": round(RESID2, 3),
           "shoulder_hold_margin": round(FRICTION_SHOULDER / max(1e-6, RESID1 + abs(MG2) * 0.4), 2),
           "elbow_hold_margin": round(FRICTION_ELBOW / max(1e-6, RESID2 + abs(MG2) * 0.35), 2),
           "head_hold_margin": round(FRICTION_HEAD / max(1e-6, abs(MG_HEAD) + 0.02), 2),
           "spring_lower_tension_N": round(TENSION1, 1), "spring_upper_tension_N": round(TENSION2, 1),
           "cable_lower_mm": round(CABLE1_L, 1), "cable_upper_mm": round(CABLE2_L, 1),
           "head_rise_K": round(head_rise, 1), "led_case_C": round(TC_C, 1),
           "led_w": round(LED_V * LED_A, 2), "head_height_mm": round(O3.Z, 0), "reach_mm": round(O3.X, 0),
           "wire_mm": cable_length(ROUTE), "mass_kg": round(TOTAL_MASS / 1000.0, 2)}
REQUIRE = [{"output": "shoulder_hold_margin", "min": 1.5, "why": "the shoulder stays put at any pose: friction over the spring residual and the elbow's tilt"},
           {"output": "elbow_hold_margin", "min": 1.5, "why": "the elbow stays put at any pose"},
           {"output": "head_hold_margin", "min": 1.5, "why": "the head holds its tilt"},
           {"output": "spring_lower_tension_N", "max": 60.0, "why": "within a 0.9 mm music-wire spring's rating"},
           {"output": "spring_upper_tension_N", "max": 45.0, "why": "within its rating"},
           {"output": "led_case_C", "max": 85.0, "why": "CXB1304 case well under 105 C at 35 C ambient (lumen maintenance)"},
           {"output": "head_height_mm", "min": 250.0, "any": True, "why": "the head reaches a reading height"},
           {"output": "reach_mm", "min": 350.0, "any": True, "why": "the head reaches over a desk"}]
MOTION = [{"param": "SHOULDER", "range": list(SHOULDER_RANGE), "steps": 3, "unit": "deg"},
          {"param": "ELBOW", "range": list(ELBOW_RANGE), "steps": 3, "unit": "deg"},
          {"param": "HEAD", "range": list(HEAD_RANGE), "steps": 2, "unit": "deg"}]
LOADS = {"springs": [{"path": [tuple(p) for p in PATH1], "between": [tuple(PATH1[0]), tuple(PATH1[-1])], "k": SPRING1["k"],
                      "L0": SPRING1_L0_TOTAL, "F0": SPRING1["F0"], "type": "extension"},
                     {"path": [tuple(p) for p in PATH2], "between": [tuple(PATH2[0]), tuple(PATH2[-1])], "k": SPRING2["k"],
                      "L0": SPRING2_L0_TOTAL, "F0": SPRING2["F0"], "type": "extension"}],
         "friction": {"SHOULDER": round(FRICTION_SHOULDER, 3), "ELBOW": round(FRICTION_ELBOW, 3), "HEAD": round(FRICTION_HEAD, 3)}}
FLEX = ["spring_lower", "spring_upper", "cable_lower", "cable_upper", "wire_led"]
SUPPORT = {"feet": ["foot_ring"], "margin": 10}
ROOT = "base_shell"
ASSEMBLY = ["base_shell", "driver_pcb", "usb_c", "encoder", *screws_pcb, "nut_encoder", "knob", "base_disc", *screws_disc,
            "foot_ring",
            ["tube_lower", "hub_lower", "pin_hub_lower", "pin_saddle_lower", "spring_lower", "cable_lower", "elbow_fork",
             "pin_anchor_lower"],
            "washer_shoulder_l", "washer_shoulder_r", "bolt_shoulder", "nut_shoulder", "pin_crank_shoulder",
            ["tube_upper", "hub_upper", "pin_hub_upper", "pin_saddle_upper", "spring_upper", "cable_upper", "head_yoke",
             "pin_anchor_upper"],
            "washer_elbow_l", "washer_elbow_r", "bolt_elbow", "nut_elbow", "pin_crank_elbow",
            ["heatsink", "cob", "cob_clamp", "screw_clamp_0", "screw_clamp_1", "diffuser", "bezel", "screw_bezel_0", "screw_bezel_1", "screw_bezel_2"],
            "washer_head_l", "washer_head_r", "bolt_head", "nut_head", "wire_led"]
JOINS = [["tube_lower", "hub_lower", "press fit + dowel pin"], ["tube_lower", "elbow_fork", "press fit + the anchor pin"],
         ["tube_upper", "hub_upper", "press fit + dowel pin"], ["tube_upper", "head_yoke", "press fit + the anchor pin"],
         ["foot_ring", "base_disc", "glue (adhesive-backed silicone)"],
         ["usb_c", "driver_pcb", "weld (soldered)"], ["encoder", "driver_pcb", "weld (soldered)"],
         ["nut_encoder", "encoder", "threaded (M7 x 0.75 panel nut)"], ["knob", "encoder", "press fit (D-shaft)"],
         ["cob", "heatsink", "clamp (cob_clamp, thermal paste under it)"], ["diffuser", "bezel", "glue (three dots on the lip)"],
         ["cable_lower", "pin_crank_shoulder", "crimped loop over the pin"], ["cable_lower", "spring_lower", "hooked"],
         ["spring_lower", "pin_anchor_lower", "hooked"],
         ["cable_upper", "pin_crank_elbow", "crimped loop over the pin"], ["cable_upper", "spring_upper", "hooked"],
         ["spring_upper", "pin_anchor_upper", "hooked"],
         ["wire_led", "driver_pcb", "weld (soldered to the LED pads)"], ["wire_led", "cob", "weld (soldered to the pads)"],
         ["pin_saddle_lower", "hub_lower", "press fit"], ["pin_saddle_upper", "hub_upper", "press fit"],
         ["pin_crank_shoulder", "base_shell", "press fit"], ["pin_crank_elbow", "elbow_fork", "press fit"],
         ["pin_hub_lower", "hub_lower", "press fit"], ["pin_hub_upper", "hub_upper", "press fit"],
         ["elbow_fork", "press fit"], ["head_yoke", "press fit"],
         ["pin_anchor_lower", "elbow_fork", "press fit"], ["pin_anchor_upper", "head_yoke", "press fit"]]
SUPPLY_W = LED_V * LED_A / DRIVER_EFF
ELECTRICAL = {
    "components": {
        "adapter": {"kind": "supply", "part": "usb_c", "v_out": 5.0, "max_A": 3.0},   # a 5 V 3 A USB-C adapter, plugged in
        "usb_c": elec("usb_c_gct_usb4105", part="usb_c"),
        "driver": {"kind": "regulator", "part": "driver_pcb", "v_in": [4.5, 5.5], "v_out": LED_V, "max_A": 0.5, "eff": DRIVER_EFF},
        "led": elec("cxb1304", part="cob"),
        "encoder": {"kind": "load", "part": "encoder", "v_in": [2.5, 5.5], "A": 0.0003},
    },
    "wires": [{"from": "adapter", "to": "usb_c", "gauge": "20AWG", "length_mm": 10, "kind": "power"},   # the plug's contacts
              {"from": "usb_c", "to": "driver", "kind": "trace", "gauge": "18AWG", "length_mm": 10},
              {"from": "driver", "to": "led", "gauge": "24AWG", "length_mm": cable_length(ROUTE), "route": ROUTE,
               "cable": "wire_led", "od_mm": WIRE_OD, "through": ["base_shell", "hub_lower", "tube_lower", "elbow_fork",
                                                                  "hub_upper", "tube_upper", "head_yoke", "heatsink"]},
              {"from": "usb_c", "to": "encoder", "kind": "trace", "gauge": "28AWG", "length_mm": 60},   # the MCU's 5 V rail
              {"from": "encoder", "to": "driver", "kind": "signal", "length_mm": 20}],
}
BOARDS = {"encoder": {"allow": {"knob reach": ["knob", "nut_encoder"]}}, "usb_c": {}, "cob": {"heat_w": HEAT_W}}
THERMAL = {"ambient_c": 35, "zones": [{"name": "base", "walls": ["base_shell", "base_disc"], "vent_mm2": 0}],
           "heat_w": {"driver_pcb": SUPPLY_W - LED_V * LED_A}}
PURCHASED = ["base_disc", "foot_ring", "driver_pcb", "usb_c", "encoder", "nut_encoder", "tube_lower", "tube_upper",
             "diffuser", "cob", "wire_led", "spring_lower", "spring_upper", "cable_lower", "cable_upper",
             *[n for n in parts if n.startswith(("screw_", "bolt_", "nut_", "washer_", "pin_"))]]
PROCESS = {"base_disc": "laser", "heatsink": "cnc3", "knob": "turned", "tube_lower": "turned", "tube_upper": "turned",
           "diffuser": "laser", "driver_pcb": "pcb"}
MATERIALS = {"base_shell": "PETG", "hub_lower": "PETG", "hub_upper": "PETG", "elbow_fork": "PETG", "head_yoke": "PETG",
             "bezel": "PETG", "cob_clamp": "PETG", "base_disc": "steel (laser cut, zinc plated)", "foot_ring": "silicone",
             "tube_lower": "aluminium 6063 T6 tube 16 x 1", "tube_upper": "aluminium 6063 T6 tube 16 x 1",
             "heatsink": "aluminium 6061 (black anodised)", "knob": "aluminium 6061 (anodised)", "diffuser": "opal acrylic 2 mm",
             "driver_pcb": "FR4", "wire_led": "2 x 24 AWG silicone", "cable_lower": "1.5 mm 7x7 steel cable",
             "cable_upper": "1.5 mm 7x7 steel cable", "spring_lower": "music wire", "spring_upper": "music wire",
             **{n: "steel" for n in parts if n.startswith(("screw_", "bolt_", "nut_", "pin_"))},
             **{n: "fibre (friction washer)" for n in parts if n.startswith("washer_")}}
COLORS = {"base_shell": "#ebe8e1", "hub_lower": "#2b2d31", "hub_upper": "#2b2d31", "elbow_fork": "#2b2d31", "head_yoke": "#2b2d31",
          "bezel": "#2b2d31", "cob_clamp": "#2b2d31", "base_disc": "#8d9094", "foot_ring": "#1f2022",
          "tube_lower": "#c9ccd0", "tube_upper": "#c9ccd0", "heatsink": "#3a3c40", "knob": "#d0742f", "nut_encoder": "#b8bcc2",
          "diffuser": "#fbfbf4", "driver_pcb": "#1d6b3a", "wire_led": "#c62828", "cable_lower": "#9aa0a6", "cable_upper": "#9aa0a6",
          **{n: "#2d2f33" for n in parts if n.startswith(("bolt_", "screw_"))}, **{n: "#8a6a3a" for n in parts if n.startswith("washer_")}}
DENSITY.update({"spring_lower": 7.85, "spring_upper": 7.85, "cable_lower": 7.85, "cable_upper": 7.85, "wire_led": 3.0, "cob": 3.6})
MASSES = {}
CHOICES = {
    "balance": {"needs": "hold any pose from 15 to 55 deg (lower) and -40 to 25 deg (upper) with no knob to tighten; "
                         f"gravity moments {abs(MG1):.2f} N m at the shoulder, {abs(MG2):.2f} N m at the elbow in this pose",
                "pick": "an extension spring in each tube on a cable over a saddle to a crank pin on the previous link "
                        "(Tolomeo): spring moment ~ cos(elevation) like gravity; fibre friction washers hold the rest",
                "over": "a gas spring per link: fatter arms, 2 x the cost, and its force is nearly constant over the "
                        "stroke, so it only balances one pose; a parallelogram (Anglepoise): exact, but four links and "
                        "visible springs"},
    "led": {"needs": f"300-500 lm warm white, high CRI, one source behind a diffuser, under 4 W from a 5 V 3 A USB-C adapter",
            "pick": "Cree CXB1304 9 V COB at 400 mA (3.5 W, ~460 lm at 80 CRI) on a milled 70 mm 6061 heatsink",
            "over": "a strip of 5050 LEDs (uneven light through the diffuser, no heatsink path); a 36 V COB (needs a "
                    "bigger boost from 5 V)"},
    "power": {"needs": "USB-C in, 5 V 3 A adapter (the brief), 4.0 W drawn at full brightness",
              "pick": "GCT USB4105 receptacle, a TPS61165-class boost LED driver (constant current 400 mA, PWM dimmed)",
              "over": "USB-PD 12 V with a trigger board and a buck driver: a second board and a PD adapter the user "
                      "must own"},
    "control": {"needs": "on / off and dimming on the base, one hand",
                "pick": "Alps EC11E encoder with push switch, panel-mounted on its M7 nut, aluminium knob: press for "
                        "on / off, turn to dim",
                "over": "a touch sensor: cheaper, but no feel and false triggers with a wet hand"},
    "ballast": {"needs": f"no tip-over with the head at full reach ({O3.X:.0f} mm forward) with a 10 mm margin",
                "pick": "a 162 mm laser-cut 6 mm steel disc (1.0 kg) inside the base",
                "over": "a solid cast base: the look of the Tolomeo, but a casting is not a small-batch part"},
}
REFERENCES = {"hub_lower": {"like": "Artemide Tolomeo (Michele De Lucchi, 1987): springs in the arm tubes, steel cables to the previous joint"},
              "heatsink": {"like": "BenQ e-Reading lamp head: an open finned aluminium heatsink as the head's top"}}
FEATURE_PURPOSE = {"base_shell": [{"at": [-BASE_R, 0.0, PCB_TOP + 1.65], "for": "USB-C plug opening"},
                                  {"d": 7.2, "for": "encoder bushing (M7 panel mount)"}],
                   "base_disc": [{"d": 40.0, "for": "window under the driver board's pins"}],
                   "hub_lower": [{"cuts": "all", "for": "cable slot, saddle pin, tube socket, dowel, wire hole"}],
                   "hub_upper": [{"cuts": "all", "for": "cable slot, saddle pin, tube socket, dowel, wire hole"}],
                   "knob": [{"d": 9.0, "for": "clears the panel nut and bushing"}, {"d": 6.1, "for": "D-bore on the encoder shaft"}],
                   "bezel": [{"d": 2 * LIGHT_R, "for": "the light's opening (under the opal diffuser)"}],
                   "cob_clamp": [{"d": 8.4, "for": "the LED's light-emitting surface shines through it"}]}
HIDDEN_OK = ["wire_led", "cable_lower", "cable_upper"]   # the service loops across the joints and the balance cables
#   to their crank pins show, as on the Tolomeo: they move with the arm (a cover would have to follow every pose)
DRAWING_NOTES = {"knob": ["D-BORE 6.1 / 4.6 ACROSS FLAT, 7 DEEP", "PRESS TO SWITCH, 0.5 TRAVEL"],
                 "spring_lower": [SPRING1["spec"]], "spring_upper": [SPRING2["spec"]],
                 "cable_lower": [f"1.5 mm 7x7 STEEL CABLE, {CABLE1_L:.0f} mm LOOP TO LOOP, CRIMPED LOOPS"],
                 "cable_upper": [f"1.5 mm 7x7 STEEL CABLE, {CABLE2_L:.0f} mm LOOP TO LOOP, CRIMPED LOOPS"],
                 "tube_lower": [f"6063 TUBE 16 x 1, CUT {TUBE1_L:g} mm, DRILL AS SHOWN"],
                 "tube_upper": [f"6063 TUBE 16 x 1, CUT {TUBE2_L:g} mm, DRILL AS SHOWN"]}
BOM = {"base_disc": "steel disc 162 x 6, laser cut, 4 countersunk M3", "foot_ring": "silicone ring 160 / 136 x 3, adhesive",
       "spring_*": "extension spring per DRAWING_NOTES", "cable_*": "1.5 mm steel cable with crimped loops",
       "tube_*": "6063 T6 tube 16 x 1 mm", "cob": "Cree CXB1304-0000-000C0HB230E", "usb_c": "GCT USB4105-GF-A",
       "encoder": "Alps EC11E15244G1", "nut_encoder": "M7 x 0.75 panel nut", "washer_*": "fibre washer 16 / 6.4 x 1",
       "pin_*": "steel dowel pins", "bolt_*": "socket head bolt + nyloc nut", "screw_*": "socket head screws",
       "diffuser": "opal acrylic 2 mm disc, laser cut", "wire_led": "2 x 24 AWG silicone wire"}
IMPROVE = ["the driver board is drawn as a bare FR4 plate with its connectors: design it (occ_services/pcb.py) with the boost driver, "
           "inductor, MCU and the encoder on real footprints",
           "the elbow's crank pin is fixed on the lower arm, so the upper arm's balance is exact only near SHOULDER 55; "
           "a parallelogram lower link would carry 'up' to the elbow",
           "no cable clip holds the LED wire in the service loops at the joints; a wrap or a sleeve would tidy them"]
_xs = [-BASE_R, at(F1, (L1 + 36, 0, 28)).X, at(F2, (L2 + 14, 0, 12)).X, at(FH, (HS_R, 0, _z1 - BEZEL_H)).X, at(FH, (HS_R, 0, -LUG_H)).X]
_zs = [0.0, ZS + 38.0, at(F1, (L1 + 36, 0, 28)).Z, at(F1, (L1 - 30, 0, 28)).Z, at(F2, (L2, 0, 12)).Z, at(FH, (-HS_R, 0, _z1 - BEZEL_H)).Z,
       at(FH, (HS_R, 0, _z1 - BEZEL_H)).Z]
SPEC = {"size": [round(max(_xs) - min(_xs), 1), round(2 * BASE_R, 1), round(max(_zs) - min(_zs), 1)]}
INTENT = "mechanism"
print(f"balance: shoulder cable {CABLE1_L:.1f} mm, residual {RESID1:.3f} N m (friction {FRICTION_SHOULDER:.2f}); "
      f"elbow cable {CABLE2_L:.1f} mm, residual {RESID2:.3f} N m (friction {FRICTION_ELBOW:.2f}); "
      f"MG1 {MG1:.3f} MG2 {MG2:.3f} N m; head rise {head_rise:.1f} K; mass {TOTAL_MASS / 1000:.2f} kg")
result = Compound(children=list(parts.values()))
