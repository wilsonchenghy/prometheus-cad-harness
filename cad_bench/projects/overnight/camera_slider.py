# DESIGN SPEC: CAMERA_SLIDER - a motorised camera slider for a 1.5 kg mirrorless camera, 600 mm of travel, for
# timelapse and slow video moves (overnight benchmark, design 10/16; the owner was asleep: common hobby assumptions).
# Requirements first (REQUIRE below): 600 mm travel between the end stops; the rail sags <= 0.3 mm at mid span with the
# camera on it; the belt carries the move with a large margin to its working tension; 0.1 .. >= 150 mm/s; the whole
# slider (camera off) under 2.5 kg; it stands on two adjustable legs (levelled on a table or uneven floor).
# Choices:
#   rail    : one 2020 aluminium extrusion (680 mm) with an MGN12 linear rail screwed on top (T-nuts) and an MGN12H
#             carriage. Over two 8 mm rods: one extrusion is stiffer (I ~ 7000 mm^4 vs 2 x 201) and needs no rod
#             clamps; over V-wheels: the MGN carriage needs no eccentric adjustment and has no play under a 1.5 kg
#             camera hung off-centre (its moment rating ~ 9 N m against 0.3 N m here).
#   drive   : NEMA 17 (40 mm, 0.4 N m) under a printed shelf at the motor end, a GT2 20 T pulley (12.73 mm pitch d)
#             with its grub screw on the shaft's D-flat; a 6 mm GT2 belt runs beside the extrusion (+y) round a 20 T
#             idler on a slotted block at the far end (the tensioner: slide the block out, tighten its two M3 screws);
#             both belt ends are clamped in a tab hanging from the carriage plate.
#   carriage: a printed PETG plate (90 x 71 x 8) on the MGN12H carriage (4 x M3, heads counterbored flush), the
#             camera on a 1/4"-20 bolt from below, off the rail's line so the bolt head clears it.
#   ends    : two printed PETG end plates bolted to the extrusion's ends (M5 into its centre bore), each on two M8
#             levelling feet (the adjustable legs); slots let the belt through.
#   control : a printed box on the motor end plate: Arduino Nano + A4988 (or DRV8825) carrier, a panel barrel jack for a
#             9 V 2 A wall adapter (9 V: the Nano's VIN stays inside 7-12 V with the adapter's tolerance, the A4988
#             needs >= 8 V); two microswitch end stops on the extrusion's ends, triggered by the MGN carriage.
#   not modelled: the belt's teeth (it rides on the pulleys' OD), the T-nuts under the rail and switch screws (declared
#             in JOINS), the switch's lever travel.
# World: x along the slider, y left, z up, mm; ground z = 0; the extrusion from x = 0 (motor end) to x = 680.

import math
from build123d import *
from pcad import *
from boards import board, elec

CAR = 300.0                                  # mm: carriage travel from the motor-end stop, the MOTION input (0..600):
                                             # modelled mid-travel (at 0 and 600 it presses a stop's lever)
TRAVEL = 600.0
L, Z0 = 680.0, 60.0                          # extrusion length, its underside
ZT = Z0 + 20.0                               # 80: the extrusion's top
ZB = Z0 + 10.0                               # 70: the belt's centre line (mid extrusion)
RAIL_X0, RAIL_L = 12.0, 640.0
G = MGN["MGN12"]
# end stops: pcad.microswitch stood on its end beside the rail (-y), its lever facing the carriage; the carriage's end
# presses the lever's tip to the trip angle at each end of the travel
SW_X0, SW_Y, SW_Z0 = 6.0, -13.7, 71.0        # motor-end switch: body x 6 .., y -16.9 .. -10.5, z 71 .. 90.8
SW_TIP = 12.47                               # the pressed lever's reach past the body's mount face (pcad.microswitch)
CAR_X0 = SW_X0 + SW_TIP + 0.05 + G["car_l"] / 2   # carriage centre at CAR = 0: its end on the pressed lever
CX = CAR_X0 + CAR
SW_XI = L - (CAR_X0 + TRAVEL + G["car_l"] / 2 + 0.05 + SW_TIP)   # the idler-end switch's mount face from the plate
CAR_TOP = ZT + G["h"]                        # 93
PT = 8.0                                     # carriage plate thickness
PLATE_TOP = CAR_TOP + PT                     # 101
XM, XI, YP = -32.0, 700.0, 22.0              # motor pulley and idler axes (x), their y
R_BELT = 6.8                                 # belt centre radius on a 20 T GT2 pulley (OD 12.22 / 2 + 1.38 / 2)
Y_OUT, Y_IN = YP + R_BELT, YP - R_BELT       # 28.8 (the strand the carriage clamps), 15.2
BELT_T, BELT_W = 1.38, 6.0
PULLEY_PD = 20 * 2.0 / math.pi               # 12.73 mm
ZF = ZB - 17.5                               # 52.5: the motor's mounting face (pulley stack: hub 7, flange 1, teeth 7)
END_Z0 = 12.0                                # end plates stand on their feet 12 mm up
SHAFT_DEG = math.degrees(CAR / (PULLEY_PD / 2))   # the motor turns as the belt moves


def slab(x0, x1, y0, y1, z0, z1, r=2.0):
    b = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))
    return fillet_vertical_edges(b, r) if r else b


def zcyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def xcyl(r, x0, x1, y=0.0, z=0.0):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def ycyl(r, y0, y1, x=0.0, z=0.0):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=(Align.CENTER, Align.CENTER, Align.MIN))


parts = {}
# ---- rail ---------------------------------------------------------------------------------------------------------------
parts["extrusion"] = edge_break(along(extrusion_2020(L), "+X", (0, 0, ZB)), 0.5)   # (its rounded corners)
parts["rail"] = edge_break(Pos(RAIL_X0 + RAIL_L / 2, 0, ZT) * mgn_rail(RAIL_L, "MGN12", pitch=25.0), 0.4)   # (ground edges)

# ---- end plates (printed), each on two levelling feet -------------------------------------------------------------------
belt_slot = lambda x0, x1: slab(x0 - 1, x1 + 1, 12.0, 32.0, ZB - 7.0, ZB + 7.0, 0)
end_m = slab(-8, 0, -76, 46, END_Z0, ZT + 4)
end_m += slab(-8, 12, -76, -60, END_Z0, END_Z0 + 10, 3) + slab(-8, 12, 30, 46, END_Z0, END_Z0 + 10, 3)   # foot bosses
end_m += slab(-56, -8, -1, 45, ZF, ZF + 5, 3)                               # the motor shelf
end_m -= belt_slot(-8, 0)
end_m -= zcyl(11.5, ZF - 1, ZF + 6, XM, YP)                                 # the motor's pilot boss and shaft
end_i = slab(L, L + 8, -30, 46, END_Z0, ZT + 4)
end_i += slab(L - 12, L + 8, -30, -14, END_Z0, END_Z0 + 10, 3) + slab(L - 12, L + 8, 30, 46, END_Z0, END_Z0 + 10, 3)
end_i += slab(L + 8, L + 42, 4, 40, ZF + 4.5, ZF + 9.5, 3)                  # the idler shelf (57 .. 62)
end_i -= belt_slot(L, L + 8)
parts["end_motor"], parts["end_idler"] = end_m, end_i
FEET = [(4.0, -68.0), (4.0, 38.0), (L - 4.0, -22.0), (L - 4.0, 38.0)]      # in bosses inside the end plates
for k, (x, y) in enumerate(FEET):                                           # M8 levelling foot: rubber pad, threaded stud
    parts[f"foot_{k}"] = zcyl(12.5, 0.0, 4.0, x, y) + zcyl(4.0, 4.0, END_Z0 + 6.0, x, y)
    host = "end_motor" if k < 2 else "end_idler"                             # an M8 heat-set insert in the plate
    parts[host] = parts[host] - zcyl(4.8, END_Z0 - 0.1, END_Z0 + 8.0, x, y)
    parts[f"insert_foot_{k}"] = zcyl(4.8, END_Z0, END_Z0 + 8.0, x, y) - zcyl(4.0, END_Z0 - 1, END_Z0 + 9, x, y)

# ---- motor, pulley ------------------------------------------------------------------------------------------------------
parts["motor"] = Pos(XM, YP, ZF) * nema17(length=40.0, shaft=False)
parts["motor_shaft"] = Pos(XM, YP, ZF) * Rot(0, 0, SHAFT_DEG) * nema17_shaft(24.0)
parts["pulley"] = Pos(XM, YP, ZF + 6.0) * Rot(0, 0, SHAFT_DEG) * timing_pulley(20, "GT2", 6, bore=5, flange_d=16,
                                                                                  hub_d=16, hub_l=7, setscrew_d=3)

# ---- idler on its slotted block (the tensioner) -------------------------------------------------------------------------
IZ0 = ZF + 9.5                                                               # 62: the block's underside on the shelf
blk = slab(L + 10, L + 36, 7, 37, IZ0, IZ0 + 3, 2) + slab(L + 32, L + 36, 7, 37, IZ0, IZ0 + 16, 1) + \
    slab(L + 10, L + 36, 7, 37, IZ0 + 13, IZ0 + 16, 2)                       # base, back wall, top arm (a fork)
for y in (10.0, 34.0):                                                       # the slots the two M3 screws slide in
    blk -= slab(L + 11, L + 19, y - 1.7, y + 1.7, IZ0 - 1, IZ0 + 4, 1.7)
parts["idler_block"] = blk
parts["idler"] = Pos(XI, YP, IZ0 + 3.5) * timing_pulley(20, "GT2", 6, bore=3, flange_d=16)

# ---- carriage -----------------------------------------------------------------------------------------------------------
parts["carriage"] = Pos(CX, 0, ZT) * mgn_carriage("MGN12")
TAB_Y0, TAB_Y1 = 25.0, 33.0
plate = slab(CX - 45, CX + 45, -35, 36, CAR_TOP, PLATE_TOP, 6)
plate += slab(CX - 12, CX + 12, TAB_Y0, TAB_Y1, ZB - 4.5, CAR_TOP + 1, 1)  # the belt clamp tab
plate -= Pos(CX, Y_OUT, ZB) * Box(30, BELT_T + 0.3, BELT_W + 0.4)           # the belt's slot (its ends clamp in it)
for k, (dx, dy) in enumerate(((-G["c"] / 2, -G["b"] / 2), (-G["c"] / 2, G["b"] / 2), (G["c"] / 2, -G["b"] / 2),
                              (G["c"] / 2, G["b"] / 2))):
    plate -= zcyl(3.0, PLATE_TOP - 3.0, PLATE_TOP + 1, CX + dx, dy)         # counterbores: the heads sit flush
CAM = (CX, -22.0)                                                            # the camera's tripod bolt
plate -= zcyl(3.4, CAR_TOP - 1, PLATE_TOP + 1, *CAM)
parts["carriage_plate"] = plate
# an APS-C mirrorless body (126 x 82, 42 deep + its grip; a Fujifilm X-S / Sony a6x00 class) with an 18-55 class zoom,
# looking -y (square to the travel), the lens axis over the tripod socket; the grip on the photographer's right (-x)
YF, YB, ZL = CAM[1] - 16.0, CAM[1] + 26.0, PLATE_TOP + 40.0                  # body front / back face, lens axis
P0 = PLATE_TOP


def rbox(x0, x1, y0, y1, z0, z1, r):
    b = slab(x0, x1, y0, y1, z0, z1, 0)
    return safe_fillet(b, b.edges(), r)


cam = rbox(CX - 63, CX + 63, YF, YB, P0, P0 + 74, 4.0)                       # the body
cam += rbox(CX - 63, CX - 35, YF - 17, YF + 6, P0, P0 + 71, 8.0)              # the hand grip (forward, rounded)
hump = slab(CX - 22, CX + 22, YF + 4, YB + 3, P0 + 70, P0 + 89, 0)            # the viewfinder's hump, chamfered top
hump = safe_chamfer(hump, hump.edges().filter_by(Axis.Y).group_by(Axis.Z)[-1], 6.0)
cam += hump
cam += rbox(CX - 15, CX + 15, YB + 3, YB + 11, P0 + 74, P0 + 88, 3.0)         # the eyecup
cam += rbox(CX - 52, CX + 38, YB - 1, YB + 2, P0 + 8, P0 + 62, 2.0)           # the rear screen
cam += zcyl(10.0, P0 + 73, P0 + 81, CX - 40, YF + 24) + zcyl(9.0, P0 + 73, P0 + 80, CX + 44, YF + 24)   # dials
cam += zcyl(5.0, P0 + 70, P0 + 74, CX - 52, YF - 6)                          # the shutter button, on the grip
cam += zcyl(3.5, P0 + 73, P0 + 76, CX - 52, YF - 6)
cam += ycyl(9.0, YF - 0.5, YF + 0.5, CX + 50, P0 + 60)                       # the AF-assist lamp's window
cam -= ycyl(27.0, YF - 0.1, YF + 3.0, CX, ZL)                                 # the mount's throat
parts["camera"] = cam - zcyl(3.3, P0 - 0.1, P0 + 8.0, *CAM)                  # its 1/4-20 tripod socket
parts["lens_mount"] = ycyl(30.5, YF - 3.0, YF, CX, ZL) - ycyl(26.5, YF - 3.1, YF + 0.1, CX, ZL)   # bayonet ring (chrome)
LF = YF - 63.0                                                               # the lens's front
lens = ycyl(30.0, YF - 12.0, YF - 3.0, CX, ZL) + ycyl(31.5, YF - 36.0, YF - 12.0, CX, ZL)   # base, zoom ring
lens += ycyl(30.0, YF - 41.0, YF - 36.0, CX, ZL) + ycyl(31.0, LF + 2.0, YF - 41.0, CX, ZL)  # step, focus ring
lens += ycyl(29.0, LF, LF + 2.0, CX, ZL)                                     # the filter thread's rim
for k in range(9):                                                           # the zoom ring's grip ribs
    y = YF - 14.0 - 2.4 * k
    lens -= ycyl(32.0, y - 0.6, y, CX, ZL) - ycyl(30.9, y - 0.7, y + 0.1, CX, ZL)
lens -= ycyl(25.5, LF - 0.1, LF + 6.0, CX, ZL)                               # the front element's well
lens -= ycyl(26.5, YF - 3.1, YF - 1.0, CX, ZL)                               # the rear (mount side) recess
parts["lens"] = lens
parts["lens_glass"] = ycyl(25.5, LF + 4.5, LF + 6.0, CX, ZL)                 # the front element (coated glass)

# ---- belt: both ends clamped in the tab, round the idler and the motor pulley (rebuilt each pose) ----------------------
def belt_part(cx):
    p = lambda x, y: Vector(x, y, ZB)
    edges = [Edge.make_line(p(cx + 4, Y_OUT), p(XI, Y_OUT)),
             Edge.make_three_point_arc(p(XI, Y_OUT), p(XI + R_BELT, YP), p(XI, Y_IN)),
             Edge.make_line(p(XI, Y_IN), p(XM, Y_IN)),
             Edge.make_three_point_arc(p(XM, Y_IN), p(XM - R_BELT, YP), p(XM, Y_OUT)),
             Edge.make_line(p(XM, Y_OUT), p(cx - 4, Y_OUT))]
    prof = Plane(origin=p(cx + 4, Y_OUT), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * RectangleRounded(BELT_T, BELT_W, 0.4)
    return sweep(prof, path=Wire(edges), transition=Transition.RIGHT)


parts["belt"] = belt_part(CX)
BELT_LEN = 2 * (XI - XM) + 2 * math.pi * R_BELT - 8.0                       # (the 8 mm between the clamped ends)

# ---- end stops: the MGN carriage presses each switch's lever at its end of the travel ----------------------------------
SW_M_AT = Pos(SW_X0, SW_Y, SW_Z0) * Rot(180, 0, 0) * Rot(0, 90, 0)          # body local x -> up, its top -> +x
SW_I_AT = Pos(L - SW_XI, SW_Y, SW_Z0) * Rot(0, -90, 0)                        # its top -> -x
parts["endstop_motor"] = SW_M_AT * microswitch(pressed=CAR <= 0.0)
parts["endstop_idler"] = SW_I_AT * microswitch(pressed=CAR >= TRAVEL)
MS = MICROSWITCH
HOLES_Z = [SW_Z0 + MS["body"][0] / 2 + s_ * MS["hole_pitch"] / 2 for s_ in (-1, 1)]   # 76.2 (pin), 85.7 (screw)
for host, x0, x1, hx in (("end_motor", 0.0, SW_X0 + 11.0, SW_X0 + MS["hole_z"]),
                         ("end_idler", L - SW_XI - 11.0, L, L - SW_XI - MS["hole_z"])):
    br = slab(x0, x1, SW_Y - 5.8, SW_Y - 3.2, SW_Z0 - 1.0, SW_Z0 + 20.5, 0.8)   # a bracket behind the switch (-y)
    br += ycyl(1.1, SW_Y - 3.3, SW_Y + 3.0, hx, HOLES_Z[0])                    # a locating pin through its lower hole
    parts[host] = parts[host] + br

# ---- control box on the motor end plate -------------------------------------------------------------------------------
BX0, BX1, BY0, BY1, BZ0, BZ1, W = -64.0, -8.0, -74.0, -36.0, END_Z0, 48.0, 2.0
box = slab(BX0, BX1, BY0, BY1, BZ0, BZ1, 3) - slab(BX0 + W, BX1 - W, BY0 + W, BY1 - W, BZ0 + W, BZ1 + 1, 1.5)
for bx, by in ((-60.0, -40.0), (-12.0, -40.0)):                             # lid screw columns
    box += zcyl(3.0, BZ0 + W, BZ1, bx, by)
NANO_Z = BZ0 + W + 9.0                                                       # the Nano's PCB, its pins clear of the floor
nano_at = Pos(-12.0, -72.0, NANO_Z) * Rot(0, 0, 90)
for hx, hy in [(1.27, 1.27), (16.73, 1.27), (1.27, 41.93), (16.73, 41.93)]:
    q = (nano_at * Pos(hx, hy, 0)).position
    box += zcyl(1.6, BZ0 + W, NANO_Z, q.X, q.Y)
box -= slab(BX0 - 1, BX0 + W + 1, -71.0, -55.0, NANO_Z - 5.0, NANO_Z + 11.0, 1)   # the Nano's USB (programming)
JACK = (-24.0, 38.0)                                                         # panel barrel jack in the -y wall (x, z)
box -= ycyl(4.0, BY0 - 1, BY0 + W + 1, JACK[0], JACK[1])
box -= ycyl(3.0, BY1 - W - 1, BY1 + 1, -40.0, 40.0)                          # grommet: the motor lead
parts["control_box"] = box
lid = slab(BX0, BX1, BY0, BY1, BZ1, BZ1 + 2.0, 3)
lid -= zcyl(3.5, BZ1 - 1, BZ1 + 3, -34.0, -64.0)                             # grommet: the end-stop leads
parts["control_lid"] = lid
parts["mcu"] = nano_at * board("arduino_nano")
DRV_Z = BZ0 + W + 1.0                                                        # the A4988's PCB on 1 mm foam tape
drv_at = Pos(-17.68, -53.5, DRV_Z) * Rot(0, 0, 90)                            # its pin rows along x, motor pins by +y
parts["driver"] = drv_at * board("pololu_a4988")
parts["driver_tape"] = slab(-37.0, -18.7, -52.5, -39.3, BZ0 + W, DRV_Z, 0.5)
DRV_PIN_TOP = DRV_Z + 1.6 + 8.5
jack_at = Pos(JACK[0], BY0, JACK[1]) * Rot(90, 0, 0) * Pos(-5.15, -5.15, 0)   # its axis out of the -y wall (local +z)
parts["jack"] = jack_at * board("dc_jack_022b")
# the adapter's barrel plug, pushed home against the jack's flange: moulded grip and strain relief (its sleeve inside)
parts["psu_plug"] = ycyl(4.6, BY0 - 17.0, BY0 - 2.0, *JACK) + ycyl(2.6, BY0 - 25.0, BY0 - 16.5, *JACK)
parts["psu_plug"] = edge_break(parts["psu_plug"], 0.6)

# ---- fasteners (a screw touches both parts: head on one, thread in the other) ------------------------------------------
def fasten(name, at, orient, size, length, clear=(), tap=()):
    loc = Pos(*at) * orient
    parts[name] = loc * socket_head_screw(size, length, thread="pilot")
    for c in clear:
        parts[c] = parts[c] - loc * Pos(0, 0, -length) * Cylinder(clearance_hole_d(size) / 2, length + 0.2,
                                                                  align=(Align.CENTER, Align.CENTER, Align.MIN))
    for t in tap:
        parts[t] = parts[t] - loc * Pos(0, 0, -length) * Cylinder(tap_drill_d(size) / 2, length,
                                                                  align=(Align.CENTER, Align.CENTER, Align.MIN))


DOWN = Rot(0, 0, 0)
for n_, hx, host in (("screw_stop_m", SW_X0 + MS["hole_z"], "end_motor"), ("screw_stop_i", L - SW_XI - MS["hole_z"], "end_idler")):
    fasten(n_, (hx, SW_Y + MS["body"][2] / 2, HOLES_Z[1]), Rot(-90, 0, 0), "M2", 8, [], [host])   # through its upper hole
fasten("screw_end_m", (-8.0, 0.0, ZB), Rot(0, -90, 0), "M5", 16, ["end_motor"], ["extrusion"])   # shank along +x
fasten("screw_end_i", (L + 8.0, 0.0, ZB), Rot(0, 90, 0), "M5", 16, ["end_idler"], ["extrusion"])   # shank along -x
for k, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
    fasten(f"screw_motor_{k}", (XM + sx * 15.5, YP + sy * 15.5, ZF + 5.0), DOWN, "M3", 8, ["end_motor"], ["motor"])
    fasten(f"screw_car_{k}", (CX + sx * G["c"] / 2, sy * G["b"] / 2, PLATE_TOP - 3.0), DOWN, "M3", 8,
           ["carriage_plate"], ["carriage"])
for k, y in enumerate((10.0, 34.0)):
    fasten(f"screw_idler_blk_{k}", (L + 15.0, y, IZ0 + 3.0), DOWN, "M3", 8, ["idler_block"], ["end_idler"])
fasten("screw_idler_axle", (XI, YP, IZ0 + 16.0), DOWN, "M3", 16, ["idler_block"], ["idler_block"])
parts["idler_block"] = parts["idler_block"] - zcyl(1.25, IZ0 - 0.1, IZ0 + 3.1, XI, YP)   # (the axle's thread in the base)
parts["camera_bolt"] = Pos(CAM[0], CAM[1], CAR_TOP) * Rot(180, 0, 0) * socket_head_screw("M6", 13, thread="pilot")
for k, (y, z) in enumerate(((-50.0, 20.0), (-68.0, 42.0))):                  # the box onto the end plate's outer face
    fasten(f"screw_box_{k}", (BX1 - W, y, z), Rot(0, -90, 0), "M3", 8, ["control_box"], ["end_motor"])
for k, (bx, by) in enumerate(((-60.0, -40.0), (-12.0, -40.0))):
    fasten(f"screw_lid_{k}", (bx, by, BZ1 + 2.0), DOWN, "M3", 10, ["control_lid"], ["control_box"])

# ---- wiring: leads as smooth curves through the few points they must pass ----------------------------------------------
parts["end_motor"] = parts["end_motor"] - xcyl(4.5, -9, 1, -12.0, 64.0)      # grommet: the end-stop leads
parts["end_motor"] = parts["end_motor"] - xcyl(1.6, -9, 1, -6.8, 70.0)       # the far stop's lead, out of the T-slot
WIRE_ROUTES = {
    "cable_motor": [(XM, YP - 21.3, 22.0), (XM, -12.0, 22.0), (-40.0, -30.0, 40.0), (-40.0, -39.0, 40.0), (-38.0, -42.5, 38.5),
                    (-28.0, -40.2, DRV_PIN_TOP + 1.5)],
    # out of the switch's side, over the extrusion's edge, down its side, along it (the near one higher), through the
    # end plate's grommet and the lid's into the box, onto the Nano
    "cable_stop_m": [(SW_X0 - 4.6, SW_Y, SW_Z0 + 2.0), (1.4, -12.5, 68.0), (-4.0, -12.0, 66.0),
                     (-14.0, -14.0, 64.0), (-24.0, -38.0, 58.0), (-32.5, -64.0, BZ1 + 5.0), (-32.5, -64.0, BZ1 - 3.0), (-32.5, -58.0, 36.0),
                     (-32.5, -55.3, NANO_Z + 4.0)],
    # the far one: into the extrusion's -y T-slot and along it (hidden), out through its own hole in the end plate
    "cable_stop_i": [(L - SW_XI + 4.6, SW_Y, SW_Z0 + 2.0), (L - SW_XI + 4.6, -11.2, 69.5), (L - SW_XI - 8.0, -6.8, 70.0),
                     (2.0, -6.8, 70.0), (-10.0, -6.8, 70.0), (-16.0, -12.0, 66.5), (-27.0, -37.0, 61.0), (-35.5, -64.0, BZ1 + 7.0), (-35.5, -64.0, BZ1 - 3.0), (-35.5, -58.0, 36.0),
                     (-35.5, -55.3, NANO_Z + 4.0)],
    "cable_psu": [(JACK[0], BY0 - 25.0, JACK[1]), (JACK[0], BY0 - 45.0, JACK[1] - 4.0), (JACK[0], BY0 - 75.0, 4.0)],
}
WIRE_OD = {"cable_motor": 4.0, "cable_stop_m": 2.0, "cable_stop_i": 2.0, "cable_psu": 3.5}
for n, r in WIRE_ROUTES.items():
    parts[n] = cable(r, od=WIRE_OD[n], smooth=True)

# ---- finish ------------------------------------------------------------------------------------------------------------
for n, s_ in (("end_motor", 1.0), ("end_idler", 1.0), ("idler_block", 0.6), ("carriage_plate", 1.0),
              ("control_box", 0.8), ("control_lid", 0.8)):
    parts[n] = edge_break(parts[n], s_)

# ---- declarations ------------------------------------------------------------------------------------------------------
CAR_GROUP = ["carriage", "carriage_plate", "camera", "lens_mount", "lens", "lens_glass", "camera_bolt"] + [f"screw_car_{k}" for k in range(4)]
JOINTS = [{"part": "carriage", "type": "slide", "direction": [1, 0, 0], "range": [-CAR, TRAVEL - CAR],
           "carry": CAR_GROUP[1:], "rating": {"radial_N": 3900.0, "moment_Nm": 9.0}}]   # MGN12H (ASSUMED datasheet)
MOTION = [{"param": "CAR", "range": [0.0, TRAVEL], "steps": 3, "unit": "mm"}]
FLEX = ["belt", "endstop_motor", "endstop_idler"]                      # (a stop's lever is pressed at its end)
EXTERNAL_LOADS = []
MASSES = {"camera": 950.0, "lens": 500.0, "lens_mount": 20.0, "lens_glass": 30.0, "motor": 280.0, "endstop_motor": 2.0, "endstop_idler": 2.0,
          "rail": 420.0, "carriage": 50.0, "extrusion": 330.0}
MATERIALS = {**{n: "PETG" for n in ("end_motor", "end_idler", "idler_block", "carriage_plate", "control_box",
                                    "control_lid")}, "driver_tape": "acrylic foam tape", "psu_plug": "PVC (moulded plug)",
             "extrusion": "aluminium 6063 (2020 extrusion)", "rail": "steel (MGN12 rail)", "carriage": "steel (MGN12H)",
             "belt": "neoprene / fibreglass GT2", "pulley": "aluminium", "idler": "aluminium", "motor_shaft": "steel",
             **{f"foot_{k}": "steel stud, rubber pad" for k in range(4)}}
# the palette: light grey printed PETG, black hardware, one orange accent (the lid and the tensioner); bought parts as sold
_BODY, _ACC, _BLK, _AL, _STL = "#d6d3cc", "#e0662a", "#1c1d20", "#b7bbc0", "#9ea3a9"
COLORS = {**{n: _BODY for n in ("end_motor", "end_idler", "carriage_plate", "control_box")},
          "control_lid": _ACC, "idler_block": _ACC, "extrusion": "#2a2c30", "rail": _STL, "carriage": _STL,
          "motor": "#26282c", "motor_shaft": _STL, "pulley": _AL, "idler": _AL, "belt": "#151618",
          "camera": "#141518", "lens": "#18191c", "lens_mount": "#c9ccd1", "lens_glass": "#1d3247",
          "driver_tape": "#ece9e2", "psu_plug": "#141414", "camera_bolt": "#55595e",
          **{n: _BLK for n in parts if n.startswith(("screw_", "cable_"))},
          **{n: "#1b1b1b" for n in parts if n.startswith("foot_")}, **{n: "#c9a640" for n in parts if n.startswith("insert_")},
          "endstop_motor": "#202124", "endstop_idler": "#202124"}
PURCHASED = ["extrusion", "rail", "carriage", "motor", "motor_shaft", "pulley", "idler", "belt", "camera", "lens_mount", "lens", "lens_glass", "mcu",
             "driver", "driver_tape", "jack", "psu_plug", "endstop_motor", "endstop_idler", "camera_bolt"] + \
    [n for n in parts if n.startswith(("screw_", "foot_", "cable_", "insert_"))]
JOINS = [["extrusion", "rail", "screwed: M3 x 8 into slot T-nuts every 50 mm"],
         ["endstop_motor", "end_motor", "its lower hole on the bracket's locating pin"],
         ["endstop_idler", "end_idler", "its lower hole on the bracket's locating pin"],
         ["pulley", "motor_shaft", "screwed: M3 grub screw on the shaft's D-flat"],
         ["motor_shaft", "motor", "the motor's own shaft on its bearings"],
         ["belt", "carriage_plate", "clamped: belt ends pinched in the tab's slot by the plate's clamp screw"],
         ["belt", "pulley", "belt teeth in the pulley's grooves"], ["belt", "idler", "belt teeth on the idler"],
         ["idler", "screw_idler_axle", "runs on the axle on its two internal bearings"],
         ["lens_mount", "camera", "bayonet (the lens mount)"], ["lens", "lens_mount", "one part (the lens's own mount)"],
         ["lens_glass", "lens", "one part (the lens's front element)"],
         ["mcu", "control_box", "screwed: 4 x M1.6 into the bosses (no M1.6 in the library)"],
         ["driver", "driver_tape", "adhesive (foam tape)"], ["driver_tape", "control_box", "adhesive (foam tape)"],
         ["jack", "control_box", "panel nut: M8 x 0.75 nut and washer behind the wall"],
         ["psu_plug", "jack", "press fit (the barrel plug in the jack)"],
         *[[f"foot_{k}", f"insert_foot_{k}", "screw thread: M8 into the heat-set insert"] for k in range(4)],
         ["cable_motor", "motor", "press fit (the motor's JST-PH plug)"], ["cable_motor", "driver", "press fit (header)"],
         ["cable_stop_m", "endstop_motor", "weld (soldered)"], ["cable_stop_m", "mcu", "press fit (Dupont)"],
         ["cable_stop_i", "endstop_idler", "weld (soldered)"], ["cable_stop_i", "mcu", "press fit (Dupont)"],
         ["cable_psu", "psu_plug", "moulded (the adapter's cord into its plug)"]]
CHOICES = {
    "linear guide": {"needs": "no play under a 1.5 kg camera hung 22 mm off the rail, sag <= 0.3 mm over 680 mm",
                     "pick": "2020 extrusion + MGN12 rail and MGN12H carriage",
                     "over": "8 mm rods on bushings (flex 3x more, rod clamps) or V-wheels (eccentric adjustment, play)"},
    "drive": {"needs": "0.1 .. 150 mm/s, <= 50 um a step, quiet, the camera held at rest",
              "pick": "NEMA 17 40 mm stepper + GT2 6 mm belt on 20 T pulleys, 1/16 microstepping",
              "over": "a lead screw (slow at 150 mm/s over 600 mm, whips unsupported) or a DC gearmotor (needs an encoder)"},
    "driver": {"needs": "0.8 A a phase at 9 V, step / dir from a 5 V MCU, microstepping",
               "pick": "Pololu A4988 carrier with heatsink", "over": "a TMC2209 (quieter, but UART setup; a later upgrade)"},
    "power": {"needs": "mains on a table or a 9 V USB-C PD bank in the field, >= 8 V for the A4988, <= 12 V for the Nano",
              "pick": "9 V 2 A wall adapter into a 5.5 x 2.1 M8 panel jack", "over": "a 3S LiPo (charging, a pack on the slider)"},
    "controller": {"needs": "step pulses, two end-stop inputs, USB to set a move",
                   "pick": "Arduino Nano", "over": "an ESP32 (Wi-Fi phone control; more power, 3.3 V logic)"},
}
DRIVE = [{"name": "carriage", "path": ["motor_shaft", "pulley", "belt", "carriage_plate"], "torque_Nm": 0.4}]
BOARDS = {"mcu": {"use": ["mini-usb"]}, "jack": {"allow": {"plug": ["psu_plug", "cable_psu"]}},
          "driver": {"allow": {"leads": ["cable_motor"]}}}
ELECTRICAL = {
    "components": {
        "psu": {"kind": "supply", "v_out": 9.0, "max_A": 2.0},                  # the wall adapter (off the model)
        "jack": {"kind": "connector", "part": "jack", "cont_A": 3.0, "burst_A": 5.0},
        "driver": elec("pololu_a4988", part="driver"),
        "motor": {"kind": "motor", "part": "motor", "v_in": [8.0, 35.0], "avg_A": 0.8, "max_A": 1.5},
        "mcu": elec("arduino_nano", part="mcu"),
        "endstop_motor": {"kind": "load", "part": "endstop_motor", "v_in": [0.0, 30.0], "A": 0.001},
        "endstop_idler": {"kind": "load", "part": "endstop_idler", "v_in": [0.0, 30.0], "A": 0.001},
    },
    "wires": [
        {"from": "psu", "to": "jack", "gauge": "22AWG", "length_mm": 1500, "route": WIRE_ROUTES["cable_psu"],
         "cable": "cable_psu", "od_mm": 3.5, "through": ["psu_plug"]},                                   # the adapter's cord (its tail drawn)
        {"from": "jack", "to": "driver", "gauge": "22AWG", "length_mm": 30},
        {"from": "jack", "to": "mcu", "gauge": "24AWG", "length_mm": 35},
        {"from": "driver", "to": "motor", "gauge": "24AWG", "kind": "phase", "length_mm": cable_length(WIRE_ROUTES["cable_motor"]),
         "route": WIRE_ROUTES["cable_motor"], "cable": "cable_motor", "od_mm": 4.0, "through": ["control_box"]},
        {"from": "mcu", "to": "driver", "kind": "signal"},
        {"from": "mcu", "to": "endstop_motor", "gauge": "26AWG", "length_mm": cable_length(WIRE_ROUTES["cable_stop_m"]),
         "route": WIRE_ROUTES["cable_stop_m"], "cable": "cable_stop_m", "od_mm": 2.0,
         "through": ["end_motor", "control_lid"]},                              # the input pin's pull-up through the switch
        {"from": "mcu", "to": "endstop_idler", "gauge": "26AWG", "length_mm": cable_length(WIRE_ROUTES["cable_stop_i"]),
         "route": WIRE_ROUTES["cable_stop_i"], "cable": "cable_stop_i", "od_mm": 2.0,
         "through": ["end_motor", "control_lid"]},
    ],
}

# ---- what it does, as numbers ------------------------------------------------------------------------------------------
E_AL, I_2020 = 69000.0, 7000.0                                               # MPa, mm^4 (ASSUMED: a typical 2020)
SPAN = L                                                                     # between the end plates
F_MID = (1500.0 + 50.0 + 120.0) * 9.81e-3                                    # camera + carriage + plate, N
W_SELF = 0.49 * 9.81e-3                                                      # 2020: 0.49 kg/m -> N/mm
SAG = F_MID * SPAN ** 3 / (48 * E_AL * I_2020) + 5 * W_SELF * SPAN ** 4 / (384 * E_AL * I_2020)   # simply supported
A_MAX = 0.5                                                                  # m/s^2, a smooth start
F_BELT = (1.67 * A_MAX) + 2.0                                                # N: inertia + the MGN's drag (ASSUMED 2 N)
GT2_6MM_WORKING_N = 60.0                                                     # (ASSUMED: a 6 mm fibreglass GT2's working tension)
MOTOR_NM = 0.4
V_MAX = 600.0 / 60.0 * math.pi * PULLEY_PD                                   # mm/s at 600 rpm (where a 40 mm NEMA 17 still
V_MIN = 0.1                                                                  # holds ~0.2 N m at 9 V); 0.1 mm/s for timelapse
STEP_UM = math.pi * PULLEY_PD / (200 * 16) * 1000.0                          # 1/16 microstepping
OUTPUTS = {"travel_mm": TRAVEL, "sag_mm": round(SAG, 3), "belt_margin": round(GT2_6MM_WORKING_N / F_BELT, 1),
           "torque_margin": round(MOTOR_NM / (F_BELT * PULLEY_PD / 2 / 1000.0), 1), "v_max_mm_s": round(V_MAX, 1),
           "step_um": round(STEP_UM, 1)}
REQUIRE = [{"output": "travel_mm", "min": 600.0, "why": "600 mm of travel between the end stops"},
           {"output": "sag_mm", "max": 0.3, "why": "the camera's path stays straight (sag at mid span with it on)"},
           {"output": "belt_margin", "min": 10.0, "why": "the belt carries the move far below its working tension"},
           {"output": "torque_margin", "min": 5.0, "why": "the motor never skips a step, even with the camera"},
           {"output": "v_max_mm_s", "min": 150.0, "why": "fast enough to reposition in seconds"},
           {"output": "step_um", "max": 50.0, "why": "smooth enough for slow timelapse moves"},
           {"output": "mass_g", "max": 4000.0, "why": "the slider with the camera on stays portable"}]
STRUCTURE = [{"part": "extrusion", "material": {"E": 69000, "yield": 160}, "pitch": 2.5,
              "fixed": [{"box": [[-0.1, -11, Z0 - 1], [8.0, 11, ZT + 1]]}, {"box": [[L - 8.0, -11, Z0 - 1], [L + 0.1, 11, ZT + 1]]}],
              "loads": [{"at": [L / 2, 0, ZT], "r": 8, "force": [0, 0, -F_MID]}], "safety": 2, "max_deflection_mm": 0.3}]
BOLTS = [{"name": "end plates on the extrusion (M5 into its bore)", "at": [[-8.0, 0.0, ZB]], "axis": [1, 0, 0],
          "size": "M5", "grade": "8.8", "tapped_in": "6061-T6", "engagement_mm": 12.0,
          "force": [0, 0, -F_MID / 2 - 3.0], "safety": 2},
         {"name": "carriage plate on the MGN12H", "at": [[CX + sx * G["c"] / 2, sy * G["b"] / 2, CAR_TOP]
                                                        for sx in (-1, 1) for sy in (-1, 1)],
          "axis": [0, 0, 1], "size": "M3", "grade": "8.8", "tapped_in": "steel", "engagement_mm": 3.0,
          "force": [0, 0, -16.0], "moment": [-16.0 * 0.022, 0, 0], "safety": 2}]
FEATURE_PURPOSE = {"end_motor": [{"at": [-4.0, 22.0, ZB], "for": "the belt's slot"}],
                   "end_idler": [{"at": [L + 4.0, 22.0, ZB], "for": "the belt's slot"}],
                   "control_box": [{"at": [BX0 + 1.0, -63.0, NANO_Z + 4.5], "for": "the Nano's USB, for programming"},
                                   {"at": [JACK[0], BY0 + 1.0, JACK[1]], "for": "the panel jack"},
                                   {"at": [-40.0, BY1 - 1.0, 40.0], "for": "the motor lead's grommet"}],
                   "control_lid": [{"at": [-34.0, -64.0, BZ1 + 1.0], "for": "the end-stop leads' grommet"}],
                   "carriage_plate": [{"at": [CAM[0], CAM[1], CAR_TOP + 4.0], "for": "the camera's 1/4-20 bolt"}]}
BOM = {"extrusion": ("2020 aluminium extrusion, 680 mm", "~$8"), "rail": ("MGN12 rail 640 mm", "~$18"),
       "carriage": ("MGN12H carriage", "incl."), "motor": ("NEMA 17 40 mm, 0.4 N m", "~$12"),
       "motor_shaft": ("(the motor's shaft)", ""), "pulley": ("GT2 20 T pulley, 5 mm bore", "~$2"),
       "idler": ("GT2 20 T toothed idler, 3 mm bore", "~$2"), "belt": (f"GT2 6 mm belt, {BELT_LEN:.0f} mm", "~$3"),
       "camera": ("(your camera: APS-C mirrorless body)", ""), "lens*": ("(its 18-55 class zoom)", ""), "mcu": ("Arduino Nano", "~$5"), "driver": ("Pololu A4988 carrier #1182 + heatsink", "~$6"),
       "driver_tape": ("double-sided foam tape, 1 mm", "~$0.2"), "psu_plug": ("(the adapter's barrel plug)", "incl."),
       "jack": ("5.5 x 2.1 M8 panel barrel jack (DC-022B) + 9 V 2 A adapter", "~$8"),
       "endstop*": ("microswitch with lever (KW11)", "~$1 each"), "camera_bolt": ("1/4-20 x 1/2 in bolt", "~$1"),
       "foot*": ("M8 levelling foot", "~$2 each"), "insert*": ("M8 brass heat-set insert", "~$0.5 each"), "screw*": ("M3 / M5 socket head screws", "~$3"),
       "cable_motor": ("4-wire stepper lead", "incl."), "cable_stop*": ("2-wire lead", "~$1"),
       "cable_psu": ("(the adapter's own cord)", "incl.")}
# bought parts ~ $65 (rail $18, motor $12, adapter + jack $8, extrusion $8, Nano $5, belt / pulleys $7, feet $8, rest)
REFERENCES = {"rail": {"like": "hobby DIY sliders on a 2020 extrusion with an MGN12 rail and a GT2 belt"},
              "idler_block": {"like": "3D-printer belt tensioners: a slotted idler block slid out and screwed down"}}
ASSEMBLY = ["extrusion", "rail", "end_motor", "screw_end_m", "end_idler", "screw_end_i", "endstop_motor", "screw_stop_m",
            "endstop_idler", "screw_stop_i",
            "carriage", "carriage_plate", *[f"screw_car_{k}" for k in range(4)], "motor", "motor_shaft",
            *[f"screw_motor_{k}" for k in range(4)], "pulley", "idler_block", "idler", "screw_idler_axle",
            *[f"screw_idler_blk_{k}" for k in range(2)], "belt", "control_box", *[f"screw_box_{k}" for k in range(2)],
            "mcu", "driver_tape", "driver", "jack", "psu_plug", "cable_motor", "cable_stop_m", "cable_stop_i", "control_lid",
            *[f"screw_lid_{k}" for k in range(2)], *[f"foot_{k}" for k in range(4)], "camera_bolt", "camera", "lens_mount", "lens", "lens_glass"]
# meant to show: the leads outside the box (the motor's, the stops' over the end plate, the adapter's cord), the jack on
# its wall and the Nano's USB socket at its opening
HIDDEN_OK = ["cable_motor", "cable_stop_m", "cable_stop_i", "cable_psu", "jack", "mcu"]
INTENT = "mechanism"
result = Compound(children=list(parts.values()))
