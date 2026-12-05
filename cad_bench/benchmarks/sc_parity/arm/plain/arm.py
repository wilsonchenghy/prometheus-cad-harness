# DESIGN SPEC: DESK_ARM_4DOF - a 4-DOF desktop robot arm on four Feetech STS3215 (12 V) serial-bus servos.
# Brief: 350 mm reach, 300 g payload, every joint held on both sides of its servo, cables routed inside the links,
#   a base with an ESP32 controller board, PLA / PETG printed parts, M3 hardware.
# Requirements (no person to ask: the usual hobby build, correct these at the top of the file):
#   - made on a 220 mm FDM printer in PETG (links, turret, base) with M3 socket screws and M2 servo screws;
#   - for a desk: teaching / pick-and-place of light objects (up to 300 g at full reach), indoors, mains powered by
#     a 12 V 5 A wall adapter through a barrel jack (no battery: it never leaves the desk);
#   - budget: four STS3215 (~15 USD each), an ESP32 DevKit, a 5 V buck, a jack: the SO-101 price class;
#   - owned parts: none assumed.
# Kinematics (world: X forward, Y left, Z up, desk z = 0; the zero pose stands the arm straight up):
#   J1 YAW      : axis Z through the base centre; servo 1 upright in the base, horn up; the turret is a fork round
#                 it (horn pad above, idler pad below the servo, post beside it): held on both sides.
#   J2 SHOULDER : axis Y at Z2 = 100; servo 2 lies in a U-holder on the turret, horn to +Y; the upper arm is its fork.
#   J3 ELBOW    : axis Y at Z3 = Z2 + 160; servo 3 in a holder at the top of the upper arm; the forearm is its fork.
#   J4 WRIST    : axis Y at Z4 = Z3 + 140; servo 4 in a holder at the top of the forearm; the wrist is its fork
#                 carrying a round tool flange (4 x M3) whose face is 50 mm past the wrist axis: 160 + 140 + 50 = 350.
#   + angles tilt the link toward +X (forward); every link is built at the zero pose and placed by its joint chain.
# Structure: SO-101 style. Each joint: sts3215_holder (U-channel, 2 x M2 screw plate + 2 x M2 horn tab) on the
#   proximal link, sts3215_fork (4 x M3 into the horn, 4 x M3 into the idler horn) on the distal link. The upper arm
#   and forearm are closed box beams (3 mm walls) lofted from the fork's 31 x 48 end to the holder's 31 x 37 footprint:
#   the bus cable runs inside them, in through a window at the foot, out through a window below the next servo's plug.
# Electronics in the base: ESP32 DevKit V1 in a cradle (its micro-USB reaches a window in the left wall), a Pollu
#   D24V10F5 5 V buck off the 12 V, a 5.5 x 2.1 barrel jack in the back wall; one 3-wire bus daisy-chains the servos
#   (12 V + half-duplex TTL data from one ESP32 UART pin in open-drain mode, as the Feetech SCServo ESP32 examples do).
# Actuators: STS3215 12 V, 2.94 N m stall (30 kg cm, Feetech datasheet), 0.222 s / 60 deg. Worst static load is the
#   shoulder with the arm horizontal and 300 g on the flange: computed below (OUTPUTS) and held under stall / 1.5.
import math
from build123d import *
from pcad import *
from boards import board, elec

# ---- pose (MOTION parameters, deg) ---------------------------------------------------------------------------------
YAW = 0.0                   # base turn, + = toward +Y (left)
SHOULDER = 35.0             # upper arm from vertical, + = forward
ELBOW = 55.0                # forearm from the upper arm's line, + = forward (down)
WRIST = -30.0               # tool from the forearm's line

# ---- independent dimensions ----------------------------------------------------------------------------------------
L1, L2, L3 = 160.0, 140.0, 50.0        # shoulder -> elbow, elbow -> wrist, wrist -> tool face: 350 mm reach
REACH = 30.0                           # fork post distance from its axis (sts3215_fork reach)
FORK_T, BRIDGE_T = 4.0, 6.0
WALL = 3.0                             # printed walls: base, beams
PLATE_T = 4.0                          # turret plate
PLATE_R = 45.0                         # turret plate radius: covers the deck opening with 3 mm to spare
DECK_T = 3.0
BASE_X0, BASE_X1, BASE_Y = -78.0, 48.0, 56.0    # base plan (x from .. to, |y|), R12 corners
FLOOR_T = 3.0
PAYLOAD_G = 300.0
TOOL_R = 20.0                          # tool flange radius (4 x M3 on a 24 mm PCD)
TOOL_T = 6.0
STALL_NM, SPEED_DPS = 2.94, 270.0      # STS3215 at 12 V (Feetech datasheet)
SAFETY = 1.5                           # static hold at the worst pose, a third of stall is kept for motion

# ---- derived ----------------------------------------------------------------------------------------------------------
FZ0, FZ1 = STS3215["fork_z"]           # -42.6 .. 5.2: fork extent along its axis
FORK_OUT = REACH + BRIDGE_T / 2        # 33: the fork's flat outer face
HB = -STS3215["holder_back_x"]         # 38.4: holder back face from the axis
HOLD_Z0, HOLD_Z1 = STS3215["passive_face"] + 0.2, STS3215["holder_lip_top"]   # holder span along the servo axis
HOLD_HALF = STS3215["holder_half_y"]   # 15.6
Y2 = -(FZ0 + FZ1) / 2                  # 18.7: horn plane y so every fork is centred on the arm's plane y = 0
Z1 = 52.4                              # servo 1 horn face: the turret plate's top carries the shoulder holder
Z2 = Z1 + FZ1 + PLATE_T + HB           # 100: shoulder axis
Z3 = Z2 + L1
Z4 = Z3 + L2
Z_TCP = Z4 + L3
DECK_Z1 = Z1 + FZ1 - 0.4               # deck top 0.4 under the turret plate (a running gap, not a doubled plate)
DECK_Z0 = DECK_Z1 - DECK_T
DECK_HOLE_R = PLATE_R - 3.0            # 42: servo 1's holder (r 41.4 at its back corners) is inside the opening,
                                       # so nothing of the base lies a hairline under the deck; the post sweeps r 37
GROMMET = (25.0 * math.cos(math.radians(-45)), 25.0 * math.sin(math.radians(-45)))   # the shoulder cable's hole in
#   the plate: r 25 at -45 deg from the post, so over YAW +-90 it never passes over servo 1's body or holder
BEAM_W = 2 * HOLD_HALF                 # 31.2: beam = holder width (flush)
BEAM_D0 = FZ1 - FZ0                    # 47.8: beam depth at the fork end = the post's length
BEAM_D1 = HOLD_Z1 - HOLD_Z0            # 36.9: holder depth at the other end
BEAM_YC1 = Y2 + (HOLD_Z0 + HOLD_Z1) / 2   # the holder footprint's centre y
BEAM_Z0 = REACH - 4.0                  # the beam starts 4 mm below the post centre (the post's top is buried in it)
PLUG_Y = Y2 - 45.0                     # a servo's bus plug: its cable leaves at this y (local z -45) on the -Y side
PLUG_X = -14.1                         # the plug's distance from the axis along the body (local x)


def frame(origin, axis, body_dir):
    return joint_frame(origin, axis, body_dir)


def about_y(z, deg):
    """rotation by deg about the Y axis through (0, 0, z)"""
    return Pos(0, 0, z) * Rot(0, deg, 0) * Pos(0, 0, -z)


F1 = frame((0, 0, Z1), (0, 0, 1), (-1, 0, 0))            # servo 1: upright, body toward -X, horn up
R1 = Rot(0, 0, YAW)                                        # the turret and everything above turn with it
F2 = frame((0, Y2, Z2), (0, 1, 0), (0, 0, -1))           # servo 2: axis Y, horn +Y, body down (in the turret)
A2 = about_y(Z2, SHOULDER)
F3 = frame((0, Y2, Z3), (0, 1, 0), (0, 0, -1))           # servo 3 at the top of the upper arm, body down the beam
A3 = about_y(Z3, ELBOW)
F4 = frame((0, Y2, Z4), (0, 1, 0), (0, 0, -1))
A4 = about_y(Z4, WRIST)
L_TURRET = R1
L_UPPER = R1 * A2
L_FORE = R1 * A2 * A3
L_WRIST = R1 * A2 * A3 * A4

fork = sts3215_fork(reach=REACH, arm_t=FORK_T, bridge_t=BRIDGE_T)
holder = sts3215_holder(screw_plate=True, horn_tab=True, edge_r=2.0)   # 4 x M2 hold the case: no end cap needed
# servo 1 stands upright inside the base: it goes in from above (no lips, no horn tab over it), held by the screw
# plate's 2 x M2 from below and clamped by the turret's fork on its horn and idler horn
holder_up = sts3215_holder(screw_plate=True, lips=False, edge_r=2.0)
servo = sts3215(plug=True)                                                # the bus plug + cable bend as a keep-out
def rr(z, cx, cy, w, d, r):
    return (Pos(cx, cy, z) * RectangleRounded(w, d, r)).faces()[0]


def link_beam(z_axis, length):
    """The closed box beam of a link in its zero pose: from 4 mm under its fork's post (z_axis + REACH - 4) to the back
    face of the next holder (z_axis + length - HB), lofted (ruled: flat sides) from the fork's 31.2 x 47.8 end to the
    holder's 31.2 x 36.9 footprint, 3 mm walls, a cable window low on the -Y face and one high up under the next
    servo's plug. The bore starts 10 mm above the foot (solid round the post) and ends at the holder's back wall."""
    z0, z1 = z_axis + BEAM_Z0, z_axis + length - HB
    outer = loft([rr(z0, 0, 0, BEAM_W, BEAM_D0, 7.0), rr(z1 + 0.5, 0, BEAM_YC1, BEAM_W, BEAM_D1, 2.0)], ruled=True)
    zb0 = z0 + 14.0
    bore = loft([rr(zb0, 0, 0, BEAM_W - 2 * WALL, BEAM_D0 - 2 * WALL, 4.0),
                 rr(z1 + 0.01, 0, BEAM_YC1, BEAM_W - 2 * WALL, BEAM_D1 - 2 * WALL, 1.0)], ruled=True)
    beam = outer - bore
    # cable windows (10 wide, rounded) through the -Y wall: at the foot and at the head
    for zc in (zb0 + 7.0, z1 - 9.0):
        beam -= Pos(0, -BEAM_D0 / 2 - 1.0, zc) * Rot(90, 0, 0) * extrude(SlotOverall(14.0, 7.0), WALL + 12.0, dir=(0, 0, -1))
    return beam


# ---- base: floor + walls, the servo-1 holder on a pedestal, the ESP32 cradle, the jack panel, deck bosses -------------
BASE_PTS = [(BASE_X0, -BASE_Y), (BASE_X1, -BASE_Y), (BASE_X1, BASE_Y), (BASE_X0, BASE_Y)]
BOSS_XY = [(BASE_X0 + WALL + 4.0, -BASE_Y + WALL + 4.0), (BASE_X1 - WALL - 4.0, -BASE_Y + WALL + 4.0),
           (BASE_X1 - WALL - 4.0, BASE_Y - WALL - 4.0), (BASE_X0 + WALL + 4.0, BASE_Y - WALL - 4.0)]
BOSS_H = 14.0                                              # deck bosses hang from the wall corners (the USB plug and the
                                                           # jack need the floor below them)
H_WALL = DECK_Z0                                           # walls up to the deck's underside
base = rounded_profile(BASE_PTS, 12.0, H_WALL)
base -= Pos(0, 0, FLOOR_T) * rounded_profile([(BASE_X0 + WALL, -BASE_Y + WALL), (BASE_X1 - WALL, -BASE_Y + WALL),
                                              (BASE_X1 - WALL, BASE_Y - WALL), (BASE_X0 + WALL, BASE_Y - WALL)], 9.0, H_WALL)
for x, y in BOSS_XY:                                        # deck screw bosses, M3 pilots
    base += Pos(x, y, H_WALL - BOSS_H) * Cylinder(4.5, BOSS_H, align=C_MIN)
    base -= Pos(x, y, H_WALL - 10.5) * Cylinder(tap_drill_d("M3") / 2, 10.6, align=C_MIN)
# servo 1's holder, hung on a pedestal under its back half (x -38.4 .. -20: clear of the fork's idler arm, which only
# sweeps the half-disc x > -10.4, and of the bus plug at x -17.6 .. -10.6); the case's lower boss (x > -29.9, |y| < 10)
# is relieved
PED_Z1 = Z1 + HOLD_Z0                                       # the screw plate's underside
ped = Pos(-HB, -HOLD_HALF, FLOOR_T - 0.01) * Box(HB - 20.0, 2 * HOLD_HALF, PED_Z1 - FLOOR_T + 0.02, align=(Align.MIN, Align.MIN, Align.MIN))
ped -= Pos(-30.1, -10.4, PED_Z1 - 3.0) * Box(30.0, 20.8, 3.1, align=(Align.MIN, Align.MIN, Align.MIN))
for _sy in (-20.0, 13.0):                                   # the pedestal stops at |y| 13 below the screw plate: a cable
    ped -= Pos(-HB - 1.0, _sy, FLOOR_T - 1.0) * Box(HB + 2.0, 7.0, PED_Z1 - 3.0 - FLOOR_T + 1.0, align=(Align.MIN, Align.MIN, Align.MIN))   # corridor at |y| 13 .. 19
base += ped + F1 * holder_up
for _x, _y in STS3215["cover_screws"]:                      # driver bores from under the floor to the screw-plate M2 heads
    if _x < -31:
        base -= Pos(_x, _y, -1.0) * Cylinder(2.2, PED_Z1 + 2.0, align=C_MIN)
for _x, _y in STS3215["horn_holes"]:                        # driver access to the turret's 4 idler screws (from below)
    base -= Pos(_x, _y, -1.0) * Cylinder(3.0, FLOOR_T + 2.0, align=C_MIN)
# ESP32 cradle: the board lies across the back-left bay, pins down, its micro-USB toward the left wall (-Y); rails
# under its two short edges (the pin rows run along the long edges), the USB-end rail in two stubs clear of the plug
ESP_X0, ESP_Y0 = -46.2, -25.75                              # board frame origin: local x -> world +Y, local y -> world -X
ESP_Z = FLOOR_T + 8.5 + 1.0                                 # PCB underside: the pins stop 1 mm over the floor
L_ESP = Pos(ESP_X0, ESP_Y0, ESP_Z) * Rot(0, 0, 90)
RAIL_T, RAIL_W = ESP_Z - FLOOR_T, 2.5
USB_X = ESP_X0 - 14.15                                      # the micro-USB port's centre (local y 14.15)
USB_Z = ESP_Z + 1.6 + 3.0


def rail(x0, x1, yc, lip=True):
    """a rail outside the PCB's edge, the board's underside on its shoulder, a 1 mm lip over its top (``lip``; none at
    the antenna end, where the WROOM module overhangs the PCB)"""
    side = 1 if yc > 0 else -1
    r_ = Pos(x0, yc, FLOOR_T - 0.01) * Box(x1 - x0, RAIL_W, RAIL_T + 0.01, align=(Align.MIN, Align.CENTER, Align.MIN))
    if lip:
        r_ += Pos(x0, yc, ESP_Z - 0.01) * Box(x1 - x0, RAIL_W, 1.6 + 1.2 + 0.01, align=(Align.MIN, Align.CENTER, Align.MIN))
        r_ += Pos(x0, yc - side * (RAIL_W / 2 + 0.5), ESP_Z + 1.6) * Box(x1 - x0, 1.02, 1.2, align=(Align.MIN, Align.CENTER, Align.MIN))
    return r_


_xa, _xb = ESP_X0 - 28.3 - 0.01, ESP_X0 + 0.01
base += rail(_xa, _xb, ESP_Y0 + 51.5 + RAIL_W / 2 + 0.01, lip=False)           # the antenna end: one rail
base += rail(_xa, USB_X - 8.0, ESP_Y0 - RAIL_W / 2 - 0.01) + rail(USB_X + 8.0, _xb, ESP_Y0 - RAIL_W / 2 - 0.01)   # USB end: stubs
base -= Pos(USB_X, -BASE_Y - 1.0, USB_Z) * Rot(-90, 0, 0) * Cylinder(8.0, WALL + 2.0, align=C_MIN)   # USB window (d 16)
# barrel jack in the back wall: a 2 mm panel (recess inside) with the 8 mm hole
JACK_Y, JACK_Z = -32.0, 40.0
base -= Pos(BASE_X0 + WALL - 1.0, JACK_Y, JACK_Z) * Rot(0, 90, 0) * Cylinder(7.5, 2.0, align=C_MIN)
base -= Pos(BASE_X0 - 1.0, JACK_Y, JACK_Z) * Rot(0, 90, 0) * Cylinder(4.0, WALL + 2.0, align=C_MIN)
# cable tie bridge on the floor at the left wall: the shoulder cable's service loop is tied here (a zip tie round the
# bar), the cable running through the tunnel under it
BRIDGE = (-4.0, -50.0)
base += Pos(BRIDGE[0], BRIDGE[1], FLOOR_T - 0.01) * Box(4.0, 10.0, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN)) - \
    Pos(BRIDGE[0], BRIDGE[1], FLOOR_T - 0.02) * Box(6.0, 6.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
base = edge_break(base, 1.5, keep=lambda e: e.center().Z < 0.05 or e.center().Z > H_WALL - 0.05)

# ---- deck: the ring the turret turns over, 4 x M3 into the bosses ----------------------------------------------------
deck = Pos(0, 0, DECK_Z0) * rounded_profile(BASE_PTS, 12.0, DECK_T)
deck -= Pos(0, 0, DECK_Z0 - 1.0) * Cylinder(DECK_HOLE_R, DECK_T + 2.0, align=C_MIN)
for x, y in BOSS_XY:
    deck -= Pos(x, y, DECK_Z0 - 1.0) * Cylinder(clearance_hole_d("M3") / 2, DECK_T + 2.0, align=C_MIN)
    deck -= Pos(x, y, DECK_Z1 - 1.8) * Cylinder(3.1, 2.0, align=C_MIN)       # counterbore for the M3 head
deck = edge_break(deck, 1.5, keep=lambda e: abs(e.center().Z - DECK_Z0) < 0.05)

# ---- turret: fork round servo 1 + plate + the shoulder holder, built at YAW = 0 ------------------------------------
plate = Pos(0, 0, Z1 + FZ1 - 0.01) * Cylinder(PLATE_R, PLATE_T + 0.01, align=C_MIN)
turret = F1 * fork + plate + F2 * holder
for _x, _y in STS3215["horn_holes"]:                        # the 4 horn screws: driven from above through the plate
    turret -= Pos(_x, _y, Z1 + FZ1 - 0.5) * Cylinder(3.0, PLATE_T + HB + 2.0, align=C_MIN)   # and the holder's back wall
turret -= Pos(GROMMET[0], GROMMET[1], Z1 + FZ1 - 1.0) * Cylinder(4.0, PLATE_T + 2.0, align=C_MIN)   # grommet hole: the shoulder bus cable
turret = edge_break(turret, 1.0)

# ---- links -----------------------------------------------------------------------------------------------------------
upper_arm = F2 * fork + link_beam(Z2, L1) + F3 * holder
upper_arm = edge_break(upper_arm, 1.0)
forearm = F3 * fork + link_beam(Z3, L2) + F4 * holder
forearm = edge_break(forearm, 1.0)
# wrist: the fork + a stem to a round tool flange (4 x M3 heat-set inserts, face at Z_TCP)
TOOL_CR = 14.0                                            # the flange is a rounded square (no degenerate loft corners)
stem = loft([rr(Z4 + BEAM_Z0, 0, 0, BEAM_W, BEAM_D0, 7.0), rr(Z_TCP - TOOL_T, 0, 0, 2 * TOOL_R, 2 * TOOL_R, TOOL_CR),
             rr(Z_TCP, 0, 0, 2 * TOOL_R, 2 * TOOL_R, TOOL_CR)], ruled=True)      # the flange is the loft's last stretch
wrist = F4 * fork + stem
for k in range(4):
    a = math.radians(45 + 90 * k)
    wrist -= Pos(12.0 * math.cos(a), 12.0 * math.sin(a), Z_TCP + 0.01) * heat_set_insert_hole("M3")
wrist = edge_break(wrist, 1.0)

# ---- parts, posed -----------------------------------------------------------------------------------------------------
parts = {"base": base, "deck": deck}
for i, (x, y) in enumerate(BOSS_XY):
    parts[f"screw_deck_{i + 1}"] = Pos(x, y, DECK_Z1 - 1.8) * socket_head_screw("M3", 10, thread="pilot")
parts["servo_1"] = F1 * servo
parts["turret"] = L_TURRET * turret
parts["servo_2"] = L_TURRET * F2 * servo
parts["upper_arm"] = L_UPPER * upper_arm
parts["servo_3"] = L_UPPER * F3 * servo
parts["forearm"] = L_FORE * forearm
parts["servo_4"] = L_FORE * F4 * servo
parts["wrist"] = L_WRIST * wrist
# electronics
parts["esp32"] = L_ESP * board("esp32_devkit")
BUCK_AT = (-62.0, -BASE_Y + WALL + 0.5, FLOOR_T + 2.5)            # its header spacer stands on the floor, foam-taped
parts["buck_5v"] = Pos(*BUCK_AT) * board("pololu_d24v10f5")
L_JACK = Pos(BASE_X0, JACK_Y - 5.15, JACK_Z - 5.15) * Rot(0, -90, 0)   # local +z (the plug's way out) -> world -X
parts["jack_12v"] = L_JACK * board("dc_jack_022b")

# ---- bus cables: jack -> servo 1 -> 2 -> 3 -> 4, each rebuilt from the pose (FLEX) ------------------------------------
BUS_OD = 3.0


def at(loc, p):
    q = (loc * Location(p)).position
    return (q.X, q.Y, q.Z)


def plug_ports(L):
    """the two cable ends of a servo's bus plug in the world (local (-14.1, +-3, -45)) and a point 6 mm out along the
    plug's axis from each: (port_a, out_a, port_b, out_b)"""
    return (at(L, (PLUG_X, 3.0, -45.0)), at(L, (PLUG_X, 3.0, -51.0)), at(L, (PLUG_X, -3.0, -45.0)), at(L, (PLUG_X, -3.0, -51.0)))


p1a, o1a, p1b, o1b = plug_ports(F1)
p2a, o2a, p2b, o2b = plug_ports(L_TURRET * F2)
p3a, o3a, p3b, o3b = plug_ports(L_UPPER * F3)
p4a, o4a, p4b, o4b = plug_ports(L_FORE * F4)
JACK_LUG = (BASE_X0 + 17.0 + 1.0, JACK_Y, JACK_Z)
# jack -> servo 1 port A: down behind the ESP32's end (between its pin row and the pedestal), along the floor on the +Y
# side, in from above the plug's port
LANE_X = -42.0                                            # the lane between the ESP32's pin row (x -46.7) and the pedestal
ROUTES = {"bus_1": [JACK_LUG, (JACK_LUG[0] + 8.0, JACK_Y - 5.0, JACK_Z - 10.0), (LANE_X, JACK_Y - 12.0, 8.0),
                    (LANE_X, JACK_Y - 12.0, FLOOR_T + 2.0), (LANE_X, 16.0, FLOOR_T + 2.0), (p1a[0], 16.0, FLOOR_T + 2.0),
                    (p1a[0], p1a[1], FLOOR_T + 2.0), p1a]}   # y 16: between the pedestal (|y| < 13) and the antenna keep-out (y > 19)
# servo 1 port B -> along the floor on the -Y side -> through the tie bridge -> a loop on the floor (slack for YAW +-90)
# -> up the base beside the turret's post -> through the plate's grommet -> servo 2's plug. The hanging run and what is
# above the plate turn with the turret
G_LO = at(L_TURRET, (GROMMET[0], GROMMET[1], FLOOR_T + 3.0))      # the foot of the hanging run
LOOP = [(BRIDGE[0] + 6.0, BRIDGE[1], FLOOR_T + 2.0), (32.0, BRIDGE[1], FLOOR_T + 2.0), (32.0, -24.0, FLOOR_T + 2.0), G_LO]
ROUTES["bus_2"] = [p1b, (p1b[0], p1b[1], FLOOR_T + 2.0), (p1b[0], BRIDGE[1], FLOOR_T + 2.0), (BRIDGE[0] - 6.0, BRIDGE[1], FLOOR_T + 2.0)] + LOOP + \
    [at(L_TURRET, (GROMMET[0], GROMMET[1], Z1 + FZ1 - 2.0)), at(L_TURRET, (GROMMET[0], GROMMET[1], Z1 + FZ1 + PLATE_T + 4.0)),
     at(L_TURRET, (-3.0, PLUG_Y - 5.0, Z1 + FZ1 + PLATE_T + 9.0)), o2b, p2b]
# the loop must still reach the grommet's foot where it is farthest from the bridge (YAW = +-90)
_need = max(math.dist(LOOP[0], at(Rot(0, 0, a), (GROMMET[0], GROMMET[1], FLOOR_T + 3.0))) for a in (-90.0, 90.0))
_slack = cable_length(LOOP, extra=0.0) - _need


def link_cable(L_prox, L_dist, z_axis, length, p_from, o_from, p_to, o_to):
    """servo k's port A (on the proximal link) -> a loop round the joint -> in the window at the beam's foot -> up the
    bore's middle -> out the head window -> servo k+1's port B. Points on the distal link are moved by its pose."""
    z0 = z_axis + BEAM_Z0 + 14.0 + 7.0                          # foot window centre
    z1 = z_axis + length - HB - 9.0                             # head window centre
    yo0, yo1 = -BEAM_D0 / 2, BEAM_YC1 - BEAM_D1 / 2             # the -Y wall's outer face at the foot / the head
    d = lambda p: at(L_dist, p)
    return [p_from, o_from, at(L_prox, (0, yo0 - 8.0, z_axis - 2.0)),
            d((0, yo0 - 6.0, z0)), d((0, yo0 + WALL + 5.0, z0)), d((0, 0.5, z0 + 14.0)), d((0, 0.5, z1 - 14.0)),
            d((0, yo1 + WALL + 5.0, z1)), d((0, yo1 - 6.0, z1)), o_to, p_to]


ROUTES["bus_3"] = link_cable(L_TURRET, L_UPPER, Z2, L1, p2a, o2a, p3b, o3b)
ROUTES["bus_4"] = link_cable(L_UPPER, L_FORE, Z3, L2, p3a, o3a, p4b, o4b)
for n, r in ROUTES.items():
    parts[n] = cable(r, BUS_OD)
# the buck's leads: jack -> buck (short), buck -> esp32 (short)
ROUTES["lead_buck"] = [(JACK_LUG[0], JACK_Y - 3.0, JACK_Z - 2.0), (JACK_LUG[0] + 5.0, JACK_Y - 7.0, JACK_Z - 8.0),
                       (BUCK_AT[0] + 8.89, BUCK_AT[1] + 1.27, BUCK_AT[2] + 1.0 + 8.0), (BUCK_AT[0] + 8.89, BUCK_AT[1] + 1.27, BUCK_AT[2] + 1.0 + 0.5)]
parts["lead_buck"] = cable(ROUTES["lead_buck"], 2.4, smooth=True)

# ---- function: the shoulder torque with the arm straight out and 300 g on the flange ------------------------------------
_dens = 0.62                                         # printed PETG as the harness takes it (4 walls, ~40 % infill)
_zero = {"upper_arm": upper_arm, "forearm": forearm, "wrist": wrist}
_m = {n: p.volume / 1000.0 * _dens for n, p in _zero.items()}
_m.update({"servo_3": 55.0, "servo_4": 55.0})
_lever = {"upper_arm": upper_arm.center(CenterOf.MASS).Z - Z2, "forearm": forearm.center(CenterOf.MASS).Z - Z2,
          "wrist": wrist.center(CenterOf.MASS).Z - Z2, "servo_3": Z3 - 12.5 - Z2, "servo_4": Z4 - 12.5 - Z2}
SHOULDER_NM = sum(_m[n] * _lever[n] for n in _m) * 9.81e-6 + PAYLOAD_G * 9.81e-3 * (Z_TCP - Z2) / 1000.0
ELBOW_NM = (sum(_m[n] * (_lever[n] - L1) for n in ("forearm", "wrist", "servo_4")) * 9.81e-6
            + PAYLOAD_G * 9.81e-3 * (Z_TCP - Z3) / 1000.0)
WRIST_NM = _m["wrist"] * (_lever["wrist"] - L1 - L2) * 9.81e-6 + PAYLOAD_G * 9.81e-3 * L3 / 1000.0
TCP = at(L_WRIST, (0, 0, Z_TCP))
OUTPUTS = {"yaw_deg": YAW, "shoulder_deg": SHOULDER, "elbow_deg": ELBOW, "wrist_deg": WRIST,
           "reach_mm": Z_TCP - Z2, "shoulder_hold_Nm": round(SHOULDER_NM, 3), "elbow_hold_Nm": round(ELBOW_NM, 3),
           "wrist_hold_Nm": round(WRIST_NM, 3), "shoulder_margin": round(STALL_NM / SAFETY / SHOULDER_NM, 2),
           "yaw_cable_slack_mm": round(_slack, 1)}
REQUIRE = [{"output": "reach_mm", "min": 350.0, "why": "the brief: 350 mm from the shoulder axis to the tool face"},
           {"output": "shoulder_margin", "min": 1.0, "why": "the shoulder holds 300 g at full horizontal reach under stall / 1.5"},
           {"output": "yaw_cable_slack_mm", "min": 0.0, "why": "the shoulder bus cable's loop reaches the grommet at YAW +-90"}]
MOTION = [{"param": "YAW", "range": [-90.0, 90.0], "steps": 4, "unit": "deg"},
          {"param": "SHOULDER", "range": [-20.0, 95.0], "steps": 5, "unit": "deg"},
          {"param": "ELBOW", "range": [-95.0, 95.0], "steps": 5, "unit": "deg"},
          {"param": "WRIST", "range": [-95.0, 95.0], "steps": 5, "unit": "deg"}]
_pt = lambda loc, p: [round(v, 3) for v in at(loc, p)]
JOINTS = [{"name": "yaw", "part": "turret", "axis": [[0, 0, Z1], [0, 0, 1]], "range": [-90 - YAW, 90 - YAW],
           "carry": ["servo_2", "upper_arm", "servo_3", "forearm", "servo_4", "wrist"]},
          {"name": "shoulder", "part": "upper_arm", "axis": [_pt(L_TURRET, (0, 0, Z2)), _pt(R1, (0, 1, 0))],
           "range": [-20 - SHOULDER, 95 - SHOULDER], "carry": ["servo_3", "forearm", "servo_4", "wrist"]},
          {"name": "elbow", "part": "forearm", "axis": [_pt(L_UPPER, (0, 0, Z3)), _pt(R1, (0, 1, 0))],
           "range": [-95 - ELBOW, 95 - ELBOW], "carry": ["servo_4", "wrist"]},
          {"name": "wrist", "part": "wrist", "axis": [_pt(L_FORE, (0, 0, Z4)), _pt(R1, (0, 1, 0))],
           "range": [-95 - WRIST, 95 - WRIST], "carry": []}]
LOADS = {"external": [{"part": "wrist", "at": list(TCP), "force": [0.0, 0.0, -PAYLOAD_G * 9.81e-3]}]}
_act = lambda out, load: {"output": out, "model": "STS3215 12 V", "stall_Nm": STALL_NM, "speed_dps": SPEED_DPS,
                          "travel": [-150, 150], "load_Nm": round(load, 3), "rate_dps": 90, "safety": SAFETY}
ACTUATORS = {"YAW": _act("yaw_deg", 0.15), "SHOULDER": _act("shoulder_deg", SHOULDER_NM),
             "ELBOW": _act("elbow_deg", ELBOW_NM), "WRIST": _act("wrist_deg", WRIST_NM)}
TORQUE_LIMIT = {j: round(STALL_NM / SAFETY, 3) for j in ("yaw", "shoulder", "elbow", "wrist")}   # each joint's gravity torque
DRIVE = [{"name": "shoulder", "path": ["servo_2", "upper_arm"], "torque_Nm": STALL_NM},
         {"name": "elbow", "path": ["servo_3", "forearm"], "torque_Nm": STALL_NM},
         {"name": "wrist", "path": ["servo_4", "wrist"], "torque_Nm": STALL_NM},
         {"name": "yaw", "path": ["servo_1", "turret"], "torque_Nm": STALL_NM}]
# the upper arm (PETG) with the arm straight out: the weight beyond the elbow and the elbow's holding moment enter at
# the elbow holder; the shoulder fork's pads are fixed
_F_ELBOW = (sum(_m[n] for n in ("forearm", "wrist", "servo_4")) + 55.0 + PAYLOAD_G) * 9.81e-3


def _vec(loc, v):
    """a direction given in a link's zero-pose frame, in the modelled pose"""
    a, b = at(loc, v), at(loc, (0, 0, 0))
    return [round(a[k] - b[k], 4) for k in range(3)]


# (points and directions in the modelled pose: with the arm straight out, gravity is along the link's own +x)
STRUCTURE = [{"part": "upper_arm", "material": "PETG", "build_dir": _vec(L_UPPER, (0, 0, 1)),
              "fixed": [{"at": _pt(L_UPPER * F2, (0, 0, 3.0)), "r": 10}, {"at": _pt(L_UPPER * F2, (0, 0, -40.0)), "r": 10}],
              "loads": [{"at": _pt(L_UPPER, (0, Y2 - 18.0, Z3 - 30.0)), "r": 16, "force": _vec(L_UPPER, (_F_ELBOW, 0, 0)),
                         "moment": _vec(L_UPPER, (0, ELBOW_NM, 0))}],
              "safety": 2, "max_deflection_mm": 1.0}]
# ---- what, how held, what it is -----------------------------------------------------------------------------------------
PRINTED = ["base", "deck", "turret", "upper_arm", "forearm", "wrist"]
PURCHASED = [n for n in parts if n.startswith(("servo_", "screw_", "bus_", "lead_"))] + ["esp32", "buck_5v", "jack_12v"]
MATERIALS = {**{n: "PETG" for n in PRINTED}, **{n: "silicone-jacketed copper" for n in parts if n.startswith(("bus_", "lead_"))}}
MASSES = {n: 55.0 for n in parts if n.startswith("servo_")}
DENSITY = {n: 1.7 for n in parts if n.startswith(("bus_", "lead_"))}
COLORS = {"base": "#2b2e33", "deck": "#2b2e33", "turret": "#ececea", "upper_arm": "#ececea", "forearm": "#ececea",
          "wrist": "#2b2e33", **{n: "#3d4147" for n in parts if n.startswith("servo_")},
          **{n: "#1f1f1f" for n in parts if n.startswith("bus_")}, "lead_buck": "#c62828"}
ROOT = "base"
JOINS = [["servo_1", "base", "screwed (2 x M2 through the screw plate)"],
         ["turret", "servo_1", "screwed (4 x M3 into the horn + 4 into the idler horn; the idler horn is press fit on its hub through the fork)"],
         ["servo_2", "turret", "screwed (4 x M2: screw plate + horn tab)"],
         ["upper_arm", "servo_2", "screwed (4 x M3 into the horn + 4 into the idler horn; the idler horn is press fit on its hub through the fork)"],
         ["servo_3", "upper_arm", "screwed (4 x M2: screw plate + horn tab)"],
         ["forearm", "servo_3", "screwed (4 x M3 into the horn + 4 into the idler horn; the idler horn is press fit on its hub through the fork)"],
         ["servo_4", "forearm", "screwed (4 x M2: screw plate + horn tab)"],
         ["wrist", "servo_4", "screwed (4 x M3 into the horn + 4 into the idler horn; the idler horn is press fit on its hub through the fork)"],
         ["esp32", "base", "snap-fit (cradle rails over the board's ends)"],
         ["buck_5v", "base", "glue (foam tape under the board)"],
         ["jack_12v", "base", "panel nut (M8 x 0.75)"],
         ["bus_1", "jack_12v", "weld (soldered to the lugs)"], ["bus_1", "servo_1", "press fit (bus plug)"],
         ["bus_2", "servo_1", "press fit (bus plug)"], ["bus_2", "servo_2", "press fit (bus plug)"],
         ["bus_2", "base", "zip tie round the floor bridge"],
         ["bus_3", "servo_2", "press fit (bus plug)"], ["bus_3", "servo_3", "press fit (bus plug)"],
         ["bus_4", "servo_3", "press fit (bus plug)"], ["bus_4", "servo_4", "press fit (bus plug)"],
         ["lead_buck", "jack_12v", "weld (soldered to the lugs)"], ["lead_buck", "buck_5v", "weld (soldered to VIN / GND)"]]
FLEX = ["bus_2", "bus_3", "bus_4"]
ASSEMBLY = ["base", "servo_1", "jack_12v", "buck_5v", "esp32", "lead_buck", "bus_1",
            ["turret", "servo_2", "bus_2"],
            ["upper_arm", "servo_3", "bus_3"], ["forearm", "servo_4", "bus_4"], "wrist",
            "deck", "screw_deck_1", "screw_deck_2", "screw_deck_3", "screw_deck_4"]
FEATURE_PURPOSE = {
    "base": [{"d": 6.0, "for": "driver access from below to the turret's 4 idler-horn screws (M3)"},
             {"d": 4.4, "for": "driver access from below to servo 1's two screw-plate screws (M2)"},
             {"at": [BASE_X0, JACK_Y, JACK_Z], "for": "barrel jack: 8 mm panel hole in a 2 mm panel"},
             {"at": [USB_X, -BASE_Y, USB_Z], "for": "ESP32 micro-USB window (programming)"},
             {"at": [BRIDGE[0], BRIDGE[1], FLOOR_T + 2.0], "for": "the shoulder cable runs under the tie bridge"}],
    "deck": [{"d": DECK_HOLE_R * 2, "for": "the turret's fork post turns through the deck"}],
    "turret": [{"d": 6.0, "for": "driver access to the 4 horn screws, from inside the empty shoulder holder"},
               {"d": 8.0, "for": "grommet: the shoulder servo's bus cable drops into the base"},
               {"d": 4.4, "for": "driver access to the shoulder servo's screw-plate screws"}],
    "upper_arm": [{"cuts": "all", "for": "cable conduit: bore and the two windows; driver bores to the elbow holder's M2 screws"}],
    "forearm": [{"cuts": "all", "for": "cable conduit: bore and the two windows; driver bores to the wrist holder's M2 screws"}],
    "wrist": [{"d": 4.0, "for": "4 x M3 heat-set inserts: the tool mounts here"}]}
PASS_THROUGH = [["jack_12v", "base", "the barrel jack's flange sits on the back panel"]]
CONNECTORS = [{"part": "wrist", "at": list(TCP), "dir": [round(v, 4) for v in (Vector(TCP) - Vector(at(L_WRIST, (0, 0, Z_TCP - 1.0)))).normalized()],
               "d": 2 * TOOL_R, "length": 40, "name": "tool (a gripper or a pen holder bolts here)"}]
BOARDS = {"esp32": {"use": ["micro-usb"]}}
HIDDEN_OK = ["jack_12v", "esp32"]        # the jack's flange on the back panel; the USB port in its window: meant to show
# ---- electrical: 12 V adapter -> jack -> (buck -> ESP32) and the servo bus; data from one ESP32 UART pin ------------------
SERVO_A, SERVO_MAX_A = 0.35, 1.2
_comps = {"adapter": {"kind": "supply", "v_out": 12.0, "max_A": 5.0},   # 12 V 5 A wall adapter, its own 18 AWG cord
          "jack_12v": {**elec("dc_jack_022b"), "part": "jack_12v"},
          "buck_5v": {**elec("pololu_d24v10f5"), "part": "buck_5v"},
          "esp32": {**elec("esp32_devkit"), "part": "esp32"}}
_wires = [{"from": "adapter", "to": "jack_12v", "gauge": "18AWG", "length_mm": 20},   # the adapter is rated at its plug
          {"from": "jack_12v", "to": "buck_5v", "gauge": "22AWG", "length_mm": cable_length(ROUTES["lead_buck"]),
           "route": ROUTES["lead_buck"], "cable": "lead_buck", "od_mm": 2.4, "through": ["base"]},
          {"from": "buck_5v", "to": "esp32", "gauge": "24AWG", "length_mm": 30}]
prev = "jack_12v"
for k in range(1, 5):
    n = f"servo_{k}"
    _comps[n] = {"kind": "load", "part": n, "v_in": [6.0, 12.6], "A": SERVO_A, "max_A": SERVO_MAX_A, "actuator": True}
    _wires.append({"from": prev, "to": n, "gauge": "22AWG", "length_mm": cable_length(ROUTES[f"bus_{k}"]) + (_slack if k == 2 else 0.0),
                   "route": ROUTES[f"bus_{k}"], "cable": f"bus_{k}", "od_mm": BUS_OD,
                   "through": ["base", "turret", "upper_arm", "forearm"]})
    _wires.append({"from": "esp32", "to": n, "kind": "signal"})
    prev = n
ELECTRICAL = {"components": _comps, "wires": _wires}
CHOICES = {"joint actuators": {"needs": "hold 300 g at 350 mm with the arm straight out: 1.5 N m at the shoulder plus the "
                                        "links' own weight, position feedback, one bus for four joints, under 20 USD a joint",
                               "pick": "Feetech STS3215 12 V serial-bus servos (2.94 N m stall, 12-bit encoder, daisy-chained), "
                                       f"the shoulder at {SHOULDER_NM / STALL_NM * 100:.0f} % of stall in the worst static pose",
                               "over": "MG996R PWM servos: no feedback and 1.1 N m; Dynamixel XL430: 1.4 N m for 3x the price; "
                                       "a second shoulder servo: the usual upgrade (IMPROVE)"},
           "power": {"needs": "12 V at the servos (2.7 A stall each, ~1.5 A average for four), 5 V for the ESP32, a desk product",
                     "pick": "12 V 5 A wall adapter into a 5.5 x 2.1 barrel jack, a Pololu D24V10F5 for the 5 V",
                     "over": "a 3S LiPo: a desk arm never leaves the mains; USB-C PD at 12 V: 3 A caps on most supplies"},
           "controller": {"needs": "one half-duplex TTL UART for the bus, Wi-Fi / USB to the host, fits the base",
                          "pick": "ESP32 DevKit V1 (two UARTs, open-drain capable, 51 x 28 mm)",
                          "over": "a Waveshare bus servo adapter + Pi: twice the boards for a 4-joint arm"}}
REFERENCES = {"upper_arm": {"like": "SO-101 (TheRobotStudio): printed fork round the STS3215 on the horn and the idler horn"},
              "turret": {"like": "SO-101 base: the shoulder servo lies in a channel on a turntable over the base servo"}}
IMPROVE = [{"what": "A second STS3215 on the shoulder (horn on each side), as the Koch v1.1 does",
            "why": f"the single shoulder servo holds the worst pose at {SHOULDER_NM / STALL_NM * 100:.0f} % of stall", "parts": ["servo_2", "upper_arm"]},
           {"what": "A parallel gripper on the tool flange", "why": "the flange takes a tool; none is designed yet", "parts": ["wrist"]},
           {"what": "A power switch and a status LED on the base", "why": "the adapter plug is the only switch", "parts": ["base"]}]
INTENT = "mechanism"
result = Compound(children=list(parts.values()))
