# DESIGN SPEC: LED_TASK_LAMP - a cordless, rechargeable LED task lamp: weighted round base, aluminium stem, a friction
# elbow, a die-cast arm and a tilting heatsink head with a 6 W LED bar behind an opal diffuser.
# World: Z up, base on z = 0, the stem at the back of the base (x = XS), the arm reaching forward along +X.
#   power  : cordless. 2 x 18650 cells (1S2P, 7.0 Ah) in two Keystone 1042 holders soldered to the main board; the
#            board's charger IC charges them from a GCT USB4105 USB-C receptacle at the board edge, behind an opening in
#            the shell's side; its boost driver runs the LED string (2 in series, 6 V, 1 A) from the cells.
#   control: an Alps EC11E encoder with push switch on a daughter board under the top, panel-mounted by its M7 nut
#            through the shell, an aluminium knob on its D-shaft: press for on / off, turn to dim (MCU on the main
#            board, PWM on the driver). The daughter board joins the main board on a 5-pin 2.54 mm header.
#   wiring : one 2-core 24 AWG cable (OD 2.8) from a JST-XH connector on the main board, through a grommeted window
#            into the stem, up the tube, out of the cap into the elbow slot, a service loop across the elbow into a
#            grommet under the arm, along the arm, out of a grommet near the fork, a service loop across the head joint
#            and down through the heatsink plate onto the LED board's pads. It is modelled (pcad.cable) along the same
#            route ELECTRICAL checks, and rebuilt in every arm / head pose (FLEX).
#   base   : 140 mm PC/ABS shell over a 5 mm laser-cut steel disc (the ballast) held by 4 x M3 screws into shell
#            bosses (counterbored, driven from below inside a rubber foot ring). The main board is held on 4 heat-staked
#            posts from the shell top.
#   stem   : 16 x 1.5 aluminium tube pressed and bonded into a boss in the shell, a glass-filled nylon cap with a fork.
#   elbow  : the arm's hub between the cap's cheeks on an M6 bolt + nylock, two PTFE-faced fibre washers: the bolt
#            preload sets a friction torque that must hold the arm + head at any angle (FRICTION vs motion_load).
#   arm    : die-cast aluminium, 14 mm tube section (the cable runs inside), hub at the back, fork at the front.
#   head   : 240 mm aluminium extrusion: fins on top, LED board (12 x 3030 LEDs) bonded under the plate, opal PC
#            diffuser slid into the channel, moulded end caps; it tilts on an M4 bolt + nylock in the arm's fork.
#   checked: stability over the foot ring at every arm / head pose (SUPPORT), the joints hold (FRICTION), nothing hits
#            (the cable included, in every pose), power budget, ratings, voltage drop and the cable's route
#            (ELECTRICAL), run time >= 2.5 h at full output, head temperature (REQUIRE), base air temperature
#            (THERMAL), the USB-C plug reaches its receptacle, room round the knob, connector cable exits (boards).
#   ASSUMED: the encoder's dimensions (datasheet values, no STEP checked), the cell's (IEC size), the board ICs'
#            footprints, washer friction and bolt preload (typical values).

import math
from build123d import *
from pcad import *
from boards import board, elec

C = (Align.CENTER, Align.CENTER, Align.MIN)

# ---- base ---------------------------------------------------------------------------------------------------------
R_BASE, SHELL_T = 70.0, 2.0                       # shell outer radius, wall
Z_PLATE, PLATE_T = 2.0, 5.0                        # steel disc z 2 .. 7, inside the shell's skirt
Z_TI = 32.0                                        # shell top, inside: clears the cells' tops (31.35)
Z_TOP = Z_TI + SHELL_T                             # base top face (34)
BASE_H = Z_TOP - Z_PLATE
RING_R = (62.0, 67.0)                              # rubber foot ring under the disc (z 0 .. 2)
XS = -45.0                                         # stem axis
SCREWS = [(40.0, 42.0), (-40.0, 42.0), (-40.0, -42.0), (40.0, -42.0)]
POSTS = [(-22.0, 38.0), (48.0, 30.0), (-22.0, -40.0), (48.0, -30.0)]  # heat-stake posts on the main board
PCB_Z, PCB_T, R_PCB = 11.0, 1.6, 64.0              # main board: z 11 .. 12.6 (holder pins clear the disc by 0.5)
PCB_TOP = PCB_Z + PCB_T
HX, HY = 13.0, (11.5, -11.5)                       # cell holders: centre x, centre y of each
UX, UY = -14.0, 63.3                               # USB-C: centre x, mouth y (0.8 past the board edge: the plug body
                                                   # must clear the shell's curve, within the plug's 6.65 mm reach)
JX, JY = -32.0, -30.0                              # LED connector centre
EX, EY = 22.0, 44.0                                # encoder axis
Z_S = Z_TI - 6.5                                   # encoder seating plane: its body meets the shell top's underside
WIN_Z = 27.0                                       # cable window into the stem

# ---- stem, elbow, arm, head ---------------------------------------------------------------------------------------
STEM_OD, STEM_ID, STEM_Z0 = 16.0, 13.0, 11.0
Z_E = 380.0                                        # elbow axis height
L_ARM = 300.0                                      # elbow axis -> head axis
ARM = 0.0                                          # deg, arm raised from horizontal (MOTION -20 .. 40)
HEAD = 0.0                                         # deg, head tilted nose-up relative to the arm (MOTION -30 .. 45)
HEAD_L, HEAD_W = 240.0, 36.0                       # head length (along Y), width (along X)
TONGUE_T, WASHER_T, CHEEK_T = 8.0, 1.0, 4.0        # hub between the washers; washers; cheeks
HUB_R, WEB_T = 6.2, 2.5                            # elbow hub radius (= the M6 washer), the web beyond it
LUG_T, LUG_HUB_R, LUG_HUB_T = 3.0, 5.0, 9.2        # head lug web, hub (seats on the fork cheeks)
WIRE_HOLE_R = 3.0                                  # grommeted cable holes
CABLE_OD = 2.8                                     # 2 x 24 AWG, round silicone jacket
CY = 3.25                                          # the cable's lane beside the elbow web (web 1.25, cheek 5.0)

# friction: two washer faces at the bolt preload (M6 nylock set to ~550 N, fibre on aluminium mu 0.25)
MU, PRELOAD, R_MEAN = 0.25, 550.0, 5.0e-3           # ~2.5 x the worst gravity load (0.56 N m)
FRICTION_ARM = 2 * MU * PRELOAD * R_MEAN          # N m
MU_H, PRELOAD_H, R_MEAN_H = 0.25, 150.0, 3.5e-3
FRICTION_HEAD = 2 * MU_H * PRELOAD_H * R_MEAN_H

# ---- electrical ----------------------------------------------------------------------------------------------------
LED_W, LED_V, DRIVER_EFF, LED_EFFICACY = 6.0, 6.0, 0.90, 0.35   # LED W, string V (2 in series), boost eff, light fraction
CAP_AH = 7.0                                                     # 2 x 3.5 Ah in parallel (35E / MJ1 class)
USABLE = 0.8                                                     # depth of discharge the protection allows


def through_holes(pcb, top, bought):
    """drill the board wherever a bought part's pins or pegs go into it (solids entering through its top face: the
    USB-C's shield pegs stop 0.95 mm in; their plated slots go through)"""
    bottom = top - PCB_T
    for b in bought:
        for s_ in b.solids():
            bb = s_.bounding_box()
            if bb.min.Z < top - 0.05 and bb.max.Z > top - 0.01 and bb.size.X < 15 and bb.size.Y < 15:
                pcb -= Pos(bb.center().X, bb.center().Y, bottom - 0.5) * Box(bb.size.X + 0.3, bb.size.Y + 0.3,
                                                                           PCB_T + 1.0, align=C)
    return pcb


# ======================================== base: shell, disc, foot ring ==============================================
shell = Pos(0, 0, Z_PLATE) * Cylinder(R_BASE, BASE_H, align=C)
shell = safe_fillet(shell, shell.edges().group_by(Axis.Z)[-1], 6.0)
shell -= Pos(0, 0, Z_PLATE - 0.1) * Cylinder(R_BASE - SHELL_T, BASE_H - SHELL_T + 0.1, align=C)
boss = Pos(XS, 0, STEM_Z0 - 1.0) * Cylinder(11.5, Z_TOP + 14.0 - STEM_Z0 + 1.0, align=C)        # stem boss + collar
boss = safe_fillet(boss, boss.edges().group_by(Axis.Z)[-1], 2.0)
shell = blend_union(shell, boss, 3.0)
for (x, y) in SCREWS:                                                                           # screw bosses
    shell += Pos(x, y, Z_PLATE + PLATE_T) * Cylinder(4.0, Z_TI - Z_PLATE - PLATE_T + 0.5, align=C)
for (x, y) in POSTS:                                                                            # board posts
    shell += Pos(x, y, PCB_TOP) * Cylinder(2.5, Z_TI - PCB_TOP + 0.5, align=C)
shell -= Pos(XS, 0, STEM_Z0) * Cylinder(STEM_OD / 2, 80.0, align=C)                              # stem bore
for (x, y) in SCREWS:
    shell -= Pos(x, y, Z_PLATE + PLATE_T) * Cylinder(1.25, 10.0, align=C)                       # M3 pilot holes
shell -= Pos(EX, EY, Z_TI - 0.5) * Cylinder(3.6, SHELL_T + 1.0, align=C)                         # encoder bushing (M7)
wdir = Vector(JX - XS, JY, 0).normalized()
WINDOW = Plane(origin=(XS, 0, WIN_Z), z_dir=wdir) * Cylinder(WIRE_HOLE_R + 0.5, 16.0, align=C)  # cable into the stem
shell -= WINDOW
usb_zc = PCB_TOP + (0.37 + 2.93) / 2                                                            # the plug shell's centre
shell -= rounded_profile([(-4.7, -1.9), (4.7, -1.9), (4.7, 1.9), (-4.7, 1.9)], 1.6, 10.0,
                         plane=Plane(origin=(UX, R_BASE - 7.0, usb_zc), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))  # USB-C
shell = unify(shell)

plate = Pos(0, 0, Z_PLATE) * Cylinder(R_BASE - SHELL_T - 0.4, PLATE_T, align=C)
for (x, y) in SCREWS:
    plate -= Pos(x, y, Z_PLATE - 0.1) * Cylinder(1.7, PLATE_T + 0.2, align=C)
    plate -= Pos(x, y, Z_PLATE - 0.1) * Cylinder(3.1, 3.4, align=C)                             # counterbore
foot_ring = Cylinder(RING_R[1], Z_PLATE, align=C) - Cylinder(RING_R[0], Z_PLATE, align=C)
screws = {f"screw_base_{i + 1}": along(socket_head_screw("M3", 8, thread="pilot"), "-Z", (x, y, Z_PLATE + 3.3))
          for i, (x, y) in enumerate(SCREWS)}

# ======================================== base: electronics =========================================================
holders = {f"holder_{i + 1}": Pos(HX - 43.2, hy - 10.33, PCB_TOP) * board("holder_18650_keystone1042")
           for i, hy in enumerate(HY)}
cells = {f"cell_{i + 1}": Pos(HX - 32.6, hy - 9.2, PCB_TOP + 9.55 + 9.2) * Rot(0, 90, 0) * board("cell_18650")
         for i, hy in enumerate(HY)}                                                            # axis in the cradle
usb_c = Pos(UX + 4.47, UY, PCB_TOP) * Rot(0, 0, 180) * board("usb_c_gct_usb4105")                # mouth faces +Y
jst_led = Pos(JX - 3.7, JY - 2.875, PCB_TOP) * board("jst_xh_2p_vertical")
encoder = Pos(EX - 6.0, EY - 6.25, Z_S) * board("encoder_alps_ec11e_sw")
# 1 x 5 header, 2.54 pitch, joining the daughter board to the main board (plastic on the main board, pins through both)
HDR_Y = EY - 9.5
header_enc = edge_break(Pos(EX, HDR_Y, PCB_TOP) * Box(12.7, 2.54, 2.5, align=C), 0.3)   # the moulded body's rounds
for _i in range(5):                                                                        # 5 square pins through both
    header_enc += Pos(EX - 2 * 2.54 + _i * 2.54, HDR_Y, PCB_Z - 1.5) * Box(0.64, 0.64, Z_S - (PCB_Z - 1.5) + 0.5, align=C)
# main board: cut to the shell, notched round the stem boss and the screw bosses; the ICs on it (boost converter +
# inductor, charger, MCU) are part of the assembly
main_pcb = Pos(0, 0, PCB_Z) * Cylinder(R_PCB, PCB_T, align=C)
main_pcb -= Pos(XS, 0, PCB_Z - 0.1) * Cylinder(13.5, PCB_T + 0.2, align=C)
for (x, y) in SCREWS:
    main_pcb -= Pos(x, y, PCB_Z - 0.1) * Cylinder(5.5, PCB_T + 0.2, align=C)
ICS = [((0.0, -40.0), (5.0, 5.0, 4.0)), ((8.0, -40.0), (3.0, 3.0, 1.0)), ((-10.0, -40.0), (3.0, 3.0, 1.0)),
       ((20.0, -40.0), (4.0, 4.0, 0.9))]                                  # inductor, boost IC, charger IC, MCU
main_pcb = main_pcb.fuse(*[Pos(x, y, PCB_TOP) * Box(*sz, align=C) for (x, y), sz in ICS])
main_pcb = through_holes(main_pcb, PCB_TOP, [*holders.values(), usb_c, jst_led, header_enc])
enc_pcb = Pos(EX, EY, Z_S - PCB_T) * extrude(RectangleRounded(22.0, 22.0, 1.5), PCB_T)   # routed outline, R1.5 corners
enc_pcb = through_holes(enc_pcb, Z_S, [encoder, header_enc])
nut_encoder = Pos(EX, EY, Z_TOP) * (extrude(RegularPolygon(5.77, 6), 2.0) - Cylinder(3.5, 2.0, align=C))   # M7 panel nut, 10 AF
# knob: aluminium, knurled, counterbored over the bushing, D-bored onto the shaft (4.5 across the flat)
KNOB_Z = Z_TOP + 2.0 + 0.8                                                # 0.8 over the nut: the 0.5 push travel
SHAFT_TOP = Z_S + 20.0
knob = Pos(EX, EY, KNOB_Z) * Cylinder(11.0, 11.0, align=C)
knob = safe_fillet(knob, knob.edges().group_by(Axis.Z)[-1], 2.5)
knob -= Pos(EX, EY, KNOB_Z - 0.1) * Cylinder(4.0, Z_S + 13.5 + 0.4 - KNOB_Z + 0.1, align=C)       # over the bushing
dbore = Pos(EX, EY, Z_S + 13.5) * Cylinder(3.0, SHAFT_TOP + 0.5 - (Z_S + 13.5), align=C)
dbore &= Pos(EX, EY - 3.0, Z_S + 13.5) * Box(6.0, 4.5, 20.0, align=(Align.CENTER, Align.MIN, Align.MIN))
knob -= dbore
knob = knob.fuse(*[Pos(EX, EY, KNOB_Z + 1.5) * Rot(0, 0, 360.0 * k / 30) * Pos(10.8, 0, 0) *
                   Box(0.9, 1.0, 6.0, align=(Align.MIN, Align.CENTER, Align.MIN)) for k in range(30)])  # knurl ridges

# ======================================== stem + elbow ===============================================================
stem = Pos(XS, 0, STEM_Z0) * (Cylinder(STEM_OD / 2, Z_E - 22.0 - STEM_Z0, align=C)
                              - Cylinder(STEM_ID / 2, Z_E - 22.0 - STEM_Z0, align=C))
stem -= WINDOW                                                                                   # grommeted hole
cap = Pos(XS, 0, Z_E - 37.0) * Cylinder(10.0, 25.0, align=C)
cap = safe_fillet(cap, cap.edges().group_by(Axis.Z)[0], 2.0)
cy = TONGUE_T / 2 + WASHER_T                                                                    # cheek inner face
for s in (1, -1):
    cheek = Pos(XS, s * (cy + CHEEK_T / 2), Z_E) * (Rot(90, 0, 0) * Cylinder(10.0, CHEEK_T)
                                                    + Pos(0, 0, -7.0) * Box(14.0, CHEEK_T, 14.0))   # narrow below: the arm tube swings past
    cap = blend_union(cap, cheek, 1.5)
cap -= Pos(XS, 0, Z_E - 38.0) * Cylinder(STEM_OD / 2, 16.0, align=C)                            # tube socket
cap -= Pos(XS, 0, Z_E - 22.0) * Cylinder(5.0, 30.0, align=C)                                    # cable passage
cap -= Pos(XS, 0, Z_E) * Rot(90, 0, 0) * Cylinder(3.2, 40.0)                                    # bolt hole
cap -= Pos(XS, 0, Z_E - 6.0) * Box(30.0, 2 * cy, 28.0)           # slot between the cheeks, down to 20 below the axis
cap = edge_break(unify(cap), 1.0)
washers = {f"washer_elbow_{'l' if s > 0 else 'r'}": Pos(XS, s * (TONGUE_T / 2 + WASHER_T / 2), Z_E) *
           Rot(90, 0, 0) * (Cylinder(HUB_R, WASHER_T) - Cylinder(3.2, WASHER_T)) for s in (1, -1)}
bolt_elbow = along(socket_head_screw("M6", 25), "+Y", (XS, cy + CHEEK_T, Z_E))
nut_elbow = along(hex_nut("M6"), "-Y", (XS, -(cy + CHEEK_T), Z_E))

# ======================================== arm (in its own frame: elbow axis at the origin, along +X) =================
ax = L_ARM
A_IN, A_OUT = (18.0, CY - 0.25), (ax - 18.0, 0.0)                    # cable grommet holes under the arm (x, y)
arm = Rot(90, 0, 0) * Cylinder(HUB_R, TONGUE_T) + Pos(8.0, 0, 0) * Box(16.0, WEB_T, 14.0)         # hub + web
tube = along(Cylinder(7.0, ax - 9.0 - 11.0, align=C), "+X", (11.0, 0, 0))
arm = blend_union(arm, tube, 2.0)
fork = Pos(ax - 11.0, 0, 0) * Box(6.0, LUG_HUB_T + 6.0, 16.0)        # flush with the 16 mm cheeks (was 14: 1 mm steps)
for s in (1, -1):
    fork += Pos(ax, s * (LUG_HUB_T / 2 + 1.5), 0) * (Rot(90, 0, 0) * Cylinder(8.0, 3.0)
                                                    + Pos(-6.0, 0, 0) * Box(12.0, 3.0, 16.0))
arm = arm + fork
arm -= along(Cylinder(6.0, ax - 9.0 - 14.0, align=C), "+X", (13.0, 0, 0))                       # cable channel
arm -= Pos(ax, 0, 0) * Box(20.0, LUG_HUB_T, 20.0)                                                # slot for the head lug
for hx_, hy_ in (A_IN, A_OUT):
    arm -= Pos(hx_, hy_, -8.0) * Cylinder(WIRE_HOLE_R, 8.0, align=C)                            # grommet holes
arm -= Rot(90, 0, 0) * Cylinder(3.2, 20.0)                                                      # elbow bolt hole
arm -= Pos(ax, 0, 0) * Rot(90, 0, 0) * Cylinder(2.2, 30.0)                                      # head bolt hole
arm = edge_break(unify(arm), 1.0, keep=lambda e: e.center().X < 12.0)   # the hub between the cheeks stays crisp
fy = LUG_HUB_T / 2 + 3.0                                                                        # fork outer face
bolt_head = along(socket_head_screw("M4", 20), "+Y", (ax, fy, 0))
nut_head = along(hex_nut("M4"), "-Y", (ax, -fy, 0))

# ======================================== head (own frame: head axis at the origin) ==================================
FIN_TOP, PLATE_TOP, PLATE_BOT, WALL_BOT = -12.0, -19.0, -22.0, -30.0
H_HOLE = (-7.0, 6.0)                                                   # cable hole through the plate onto the pads
hw = HEAD_W / 2
prof = [(-hw, WALL_BOT), (-hw + 2.0, WALL_BOT), (-hw + 2.0, PLATE_BOT), (hw - 2.0, PLATE_BOT), (hw - 2.0, WALL_BOT),
        (hw, WALL_BOT), (hw, PLATE_TOP), (-hw, PLATE_TOP)]
body = rounded_profile(prof, [0.8, 0, 0, 0, 0, 0.8, 2.0, 2.0], HEAD_L / 2, plane=Plane.XZ, both=True)
fins = []
for xf in (-14.0, -7.0, 0.0, 7.0, 14.0):
    for s in (1, -1):                                                  # fins stop short of the lug (the fork swings there)
        y0 = s * 13.0
        fins.append(Pos(xf, (y0 + s * HEAD_L / 2) / 2, PLATE_TOP - 0.5) * Box(1.6, HEAD_L / 2 - 13.0, FIN_TOP - PLATE_TOP + 0.5,
                                                                             align=C))
head = body.fuse(*fins)
lug = Rot(90, 0, 0) * Cylinder(LUG_HUB_R, LUG_HUB_T) + Pos(0, 0, (PLATE_TOP - 0.5) / 2) * Box(10.0, LUG_T, -(PLATE_TOP - 0.5))
head = blend_union(head, lug, 2.0)
head -= Rot(90, 0, 0) * Cylinder(2.2, 20.0)
head -= Pos(*H_HOLE, PLATE_BOT - 0.1) * Cylinder(WIRE_HOLE_R, PLATE_TOP - PLATE_BOT + 0.2, align=C)
head = unify(head)
# LED board: aluminium-core PCB, 12 x 3030 LEDs (2 in series x 6 in parallel) facing the diffuser
led_pcb = Pos(0, 0, PLATE_BOT - 1.6) * Box(20.0, HEAD_L - 10.0, 1.6, align=C)
led_pcb = led_pcb.fuse(*[Pos(0, -HEAD_L / 2 + 15.0 + k * (HEAD_L - 30.0) / 11, PLATE_BOT - 1.6) *
                         Box(3.0, 3.0, 0.65, align=(Align.CENTER, Align.CENTER, Align.MAX)) for k in range(12)])
diffuser = Pos(0, 0, WALL_BOT) * Box(HEAD_W - 4.0, HEAD_L - 4.0, 2.0, align=C)
diffuser = safe_fillet(diffuser, diffuser.edges().group_by(Axis.Z)[0].filter_by(Axis.Y), 0.8)
caps = {}
for s, n in ((1, "end_cap_l"), (-1, "end_cap_r")):
    ec = Pos(0, s * (HEAD_L / 2 + 1.0), (WALL_BOT + FIN_TOP) / 2) * Box(HEAD_W, 2.0, FIN_TOP - WALL_BOT)
    caps[n] = edge_break(safe_fillet(ec, ec.edges().filter_by(Axis.Y), 1.5), 0.8, keep=touching(head))   # its seat on the head crisp

# ======================================== poses =====================================================================
ARM_POSE = Pos(XS, 0, Z_E) * Rot(0, -ARM, 0)                         # +ARM raises the front (about -Y)
HEAD_POSE = ARM_POSE * Pos(L_ARM, 0, 0) * Rot(0, -HEAD, 0)


def at(loc, p):
    """a point given in a moving part's frame, in the world"""
    q = (loc * Location(p)).position
    return (q.X, q.Y, q.Z)


# the LED cable, plug to pads: the base and stem points are fixed, the arm and head points move with their joints
plug_top = (JX, JY, PCB_TOP + 10.2)
ROUTE = [plug_top, (JX, JY, WIN_Z),                                                          # up out of the plug
         (XS + 14.0 * wdir.X, 14.0 * wdir.Y, WIN_Z), (XS + 3.0 * wdir.X, 3.0 * wdir.Y, WIN_Z),  # level through the window
         (XS, 0.0, WIN_Z + 9.0),                                                              # turn up the stem
         (XS, 0.0, Z_E - 30.0), (XS, 0.0, Z_E - 19.5), (XS + 4.0, CY, Z_E - 17.5),             # up the tube, into the slot
         at(ARM_POSE, (A_IN[0], A_IN[1], -11.0)), at(ARM_POSE, (A_IN[0], A_IN[1], -3.0)),      # elbow loop, in the arm
         at(ARM_POSE, (32.0, 0.0, 0.0)), at(ARM_POSE, (ax - 32.0, 0.0, 0.0)),                  # along the arm
         at(ARM_POSE, (A_OUT[0], A_OUT[1], -3.0)), at(ARM_POSE, (A_OUT[0], A_OUT[1], -9.0)),   # out under the fork
         at(HEAD_POSE, (H_HOLE[0], H_HOLE[1], PLATE_TOP + 3.0)),                               # head loop
         at(HEAD_POSE, (H_HOLE[0], H_HOLE[1], PLATE_BOT))]                                     # onto the pads
cable_led = cable(ROUTE, CABLE_OD)

parts = {"base_shell": shell, "base_plate": plate, "foot_ring": foot_ring, **screws, "main_pcb": main_pcb,
         **holders, **cells, "usb_c": usb_c, "jst_led": jst_led, "header_enc": header_enc, "enc_pcb": enc_pcb,
         "encoder": encoder, "nut_encoder": nut_encoder, "knob": knob,
         "stem": stem, "stem_cap": cap, **washers, "bolt_elbow": bolt_elbow, "nut_elbow": nut_elbow,
         "arm": ARM_POSE * arm, "bolt_head": ARM_POSE * bolt_head, "nut_head": ARM_POSE * nut_head,
         "head": HEAD_POSE * head, "led_pcb": HEAD_POSE * led_pcb, "diffuser": HEAD_POSE * diffuser,
         **{n: HEAD_POSE * c_ for n, c_ in caps.items()}, "cable_led": cable_led}

# ======================================== function ==================================================================
HEAD_PARTS = ["head", "led_pcb", "diffuser", "end_cap_l", "end_cap_r"]
HEAT_W = LED_W * (1 - LED_EFFICACY)                                   # heat the head must shed
H_CONV = 9.0                                                          # W/m2K natural convection + radiation (anodised)
head_rise = HEAT_W / (H_CONV * head.area * 1e-6 * 0.7)                # 30 % of the fin area shades itself
runtime_h = CAP_AH * USABLE * 3.6 * DRIVER_EFF / LED_W                 # at nominal 3.6 V
OUTPUTS = {"runtime_h": round(runtime_h, 2), "head_rise_K": round(head_rise, 1),
           "elbow_friction_Nm": round(FRICTION_ARM, 3), "head_friction_Nm": round(FRICTION_HEAD, 3),
           "cable_mm": cable_length(ROUTE)}
REQUIRE = [{"output": "runtime_h", "min": 2.5, "why": "an evening of work at full brightness on one charge (~5 h at half)"},
           {"output": "head_rise_K", "max": 25.0, "why": "LED board under ~60 C at 35 C ambient (lumen maintenance)"}]
MOTION = [{"param": "ARM", "range": [-20.0, 40.0], "steps": 4, "unit": "deg"},
          {"param": "HEAD", "range": [-30.0, 45.0], "steps": 5, "unit": "deg"}]
FRICTION = {"ARM": round(FRICTION_ARM, 3), "HEAD": round(FRICTION_HEAD, 3)}
FLEX = ["cable_led"]                                                  # it bends across both joints
SUPPORT = {"feet": ["foot_ring"], "margin": 10}
# no JOINTS: the cable bends across both joints, so the arm and head are checked by MOTION, which rebuilds it per pose
JOINS = [["stem", "base_shell", "press fit + bonded"], ["stem", "stem_cap", "press fit + bonded"],
         ["main_pcb", "base_shell", "snap-fit (heat-staked posts)"],
         ["holder_1", "main_pcb", "weld (soldered pins)"], ["holder_2", "main_pcb", "weld (soldered pins)"],
         ["cell_1", "holder_1", "snap-fit (holder spring contacts)"], ["cell_2", "holder_2", "snap-fit (holder spring contacts)"],
         ["usb_c", "main_pcb", "weld (soldered)"], ["jst_led", "main_pcb", "weld (soldered)"],
         ["header_enc", "main_pcb", "weld (soldered)"], ["header_enc", "enc_pcb", "weld (soldered)"],
         ["encoder", "enc_pcb", "weld (soldered)"], ["knob", "encoder", "press fit (D-shaft)"],
         ["foot_ring", "base_plate", "glue (adhesive-backed)"],
         ["cable_led", "jst_led", "press fit (crimped XH contacts in the plug)"],
         ["cable_led", "led_pcb", "weld (soldered to the pads)"],
         ["led_pcb", "head", "glue (thermal adhesive)"], ["diffuser", "head", "press fit (slides in the channel)"],
         ["end_cap_l", "head", "snap-fit"], ["end_cap_r", "head", "snap-fit"]]
ELECTRICAL = {
    "components": {
        "battery": {"kind": "battery", "part": "cell_1", "cells": 1, "chem": "liion", "capacity_mAh": CAP_AH * 1000,
                    "c_cont": 1.0, "c_burst": 2.0},
        "driver": {"kind": "regulator", "part": "main_pcb", "v_in": [2.9, 4.3], "v_out": LED_V, "max_A": 1.2,
                   "eff": DRIVER_EFF},
        "jst_led": elec("jst_xh_2p_vertical", part="jst_led"),
        "led": {"kind": "load", "part": "led_pcb", "v_in": [5.6, 6.4], "A": LED_W / LED_V},
        "encoder": {"kind": "load", "part": "encoder", "v_in": [2.5, 5.5], "A": 0.0003},
    },
    "wires": [{"from": "battery", "to": "driver", "gauge": "18AWG", "length_mm": 20},       # holder tabs + board copper
              {"from": "driver", "to": "jst_led", "gauge": "22AWG", "length_mm": 10},
              {"from": "jst_led", "to": "led", "gauge": "24AWG", "length_mm": cable_length(ROUTE), "route": ROUTE,
               "cable": "cable_led", "od_mm": CABLE_OD, "through": ["base_shell", "stem", "stem_cap", "arm", "head"]},
              {"from": "battery", "to": "encoder", "gauge": "28AWG", "length_mm": 15},      # via the header
              {"from": "encoder", "to": "driver", "kind": "signal", "length_mm": 15}],
}
CHOICES = {"power": {"needs": ">= 2.5 h at the full 6 W, charged in place from USB-C, no mains lead on the desk",
                     "pick": "2 x 18650 Li-ion (1S2P, 7.0 Ah) in Keystone 1042 holders, a 1-cell charger IC on the main board",
                     "over": "a LiPo pouch (needs a protected pack and a cradle in the shell) or a mains adapter (a lead)"},
           "light": {"needs": "6 W of warm white, even along a 240 mm bar, dimmable, cool enough to touch",
                     "pick": "12 x 3030 LEDs in two strings on an aluminium-core board bonded to the finned extrusion",
                     "over": "a COB strip (hot spot under the diffuser) or 5 mm LEDs (dim, uneven)"},
           "control": {"needs": "one control for on / off and dimming, no exposed PCB, a knob that feels like a lamp's",
                       "pick": "Alps EC11E encoder with push switch, panel-nutted, MCU PWM to the boost driver",
                       "over": "a touch sensor (no feel, false triggers) or a potentiometer (no on / off without a switch)"}}
HIDDEN_OK = ["cable_led"]                      # the service loop across the elbow shows, as on every articulated lamp
BOARDS = {"encoder": {"allow": {"knob reach": ["knob", "nut_encoder"]}},
          "jst_led": {"allow": {"cable exit": ["cable_led"]}}}
THERMAL = {"ambient_c": 35, "zones": [{"name": "base", "walls": ["base_shell", "base_plate"], "vent_mm2": 0}],
           "heat_w": {"main_pcb": LED_W / DRIVER_EFF - LED_W}}
PURCHASED = ["foot_ring", *screws, "main_pcb", "enc_pcb", "header_enc", "nut_encoder", "stem", *washers,
             "bolt_elbow", "nut_elbow", "bolt_head", "nut_head", "led_pcb", "cable_led"]
PROCESS = {"base_shell": "molded", "base_plate": "sheet", "knob": "cnc3", "stem_cap": "molded", "arm": "cast",
           "head": "cnc3", "diffuser": "molded", "end_cap_l": "molded", "end_cap_r": "molded"}
MATERIALS = {"base_shell": "PC/ABS", "base_plate": "steel", "foot_ring": "silicone rubber", "knob": "aluminium 6061",
             "stem": "aluminium 6063", "stem_cap": "PA6-GF30 nylon", "arm": "aluminium A380", "head": "aluminium 6063",
             "diffuser": "opal PC", "end_cap_l": "ABS", "end_cap_r": "ABS", "main_pcb": "FR4", "enc_pcb": "FR4",
             "led_pcb": "aluminium MCPCB", "cable_led": "silicone-jacketed copper"}
DENSITY = {"base_shell": 1.15, "base_plate": 7.85, "foot_ring": 1.2, "main_pcb": 1.9, "enc_pcb": 1.9,
           "header_enc": 2.5, "nut_encoder": 8.4, "knob": 2.7, "stem": 2.7, "stem_cap": 1.36, "washer_elbow_l": 1.4,
           "washer_elbow_r": 1.4, "bolt_elbow": 7.9, "nut_elbow": 7.9, "arm": 2.7, "bolt_head": 7.9, "nut_head": 7.9,
           "head": 2.7, "led_pcb": 2.7, "diffuser": 1.2, "end_cap_l": 1.05, "end_cap_r": 1.05, "cable_led": 3.0,
           **{n: 7.9 for n in screws}}
COLORS = {"base_shell": "#f2efe9", "base_plate": "#55585c", "foot_ring": "#2a2a2a", "knob": "#c8692f",
          "stem": "#c9ccd0", "stem_cap": "#2d2f33", "arm": "#c9ccd0", "head": "#c9ccd0", "diffuser": "#fbfbf6",
          "end_cap_l": "#2d2f33", "end_cap_r": "#2d2f33", "bolt_elbow": "#2d2f33", "bolt_head": "#2d2f33",
          "main_pcb": "#1d6b3a", "enc_pcb": "#1d6b3a", "led_pcb": "#e8e8e8", "cable_led": "#c62828",
          "washer_elbow_l": "#8a6a3a", "washer_elbow_r": "#8a6a3a", "nut_encoder": "#b8bcc2", "header_enc": "#222"}
FEATURE_PURPOSE = {"base_shell": [{"d": 7.2, "for": "encoder bushing (M7 panel mount)"},
                                  {"at": [UX, R_BASE - 1.0, usb_zc], "for": "USB-C charge port opening"},
                                  {"d": 2 * WIRE_HOLE_R + 1.0, "for": "LED cable window into the stem"}],
                   "stem": [{"d": 2 * WIRE_HOLE_R + 1.0, "for": "LED cable grommet hole"}],
                   "stem_cap": [{"d": 10.0, "for": "LED cable from the stem into the elbow"}],
                   "arm": [{"d": 12.0, "for": "the LED cable runs inside the arm"},
                           {"d": 2 * WIRE_HOLE_R, "for": "LED cable grommet holes (in at the elbow, out at the fork)"}],
                   "head": [{"d": 2 * WIRE_HOLE_R, "for": "LED cable down onto the LED board's pads"}],
                   "knob": [{"d": 8.0, "for": "clears the encoder's bushing and panel nut"},
                            {"d": 6.0, "for": "D-bore onto the encoder shaft"}],
                   "main_pcb": [{"d": 27.0, "for": "clears the stem boss"}, {"d": 11.0, "for": "clears a screw boss"}]}
DRAWING_NOTES = {"knob": ["D-BORE 6.0 / 4.5 ACROSS FLAT, 6 DEEP", "KNURL 30 RIDGES", "PRESS TO SWITCH, 0.5 TRAVEL"],
                 "cable_led": [f"2 x 24 AWG SILICONE, OD {CABLE_OD}, CUT {cable_length(ROUTE):g} mm",
                               "JST XHP-2 AT THE BASE END, SOLDERED TO THE LED BOARD"]}
print("runtime h:", round(runtime_h, 2), "| head rise K:", round(head_rise, 1), "| cable mm:", cable_length(ROUTE),
      "| friction elbow / head N m:", round(FRICTION_ARM, 3), round(FRICTION_HEAD, 3))
result = Compound(children=list(parts.values()))
