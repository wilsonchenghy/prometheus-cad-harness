# DESIGN SPEC: MACROPAD - a 3 x 4 mechanical-key macropad with one rotary encoder, for a desk, built at home (overnight
# benchmark, Nov 20; the owner asleep: assumptions below, to be checked).
# Requirements first (REQUIRE below): 19.05 mm key pitch, 14.0 mm switch cutouts in a 1.5 mm plate (MX clips), a ~6 deg
# typing angle, the USB plug's room clear at the case edge, the encoder's knob clear of every keycap, <= 250 g, a
# bought-parts cost <= $30.
# ASSUMED: the builder has a 3D printer (PETG case, plate and knob) and orders the PCB (2-layer, assembled by hand:
# through-hole switches and headers, SOD-123 diodes); the controller is the catalogue Raspberry Pi Pico (RP2040) on two
# 20-pin male headers (its USB is micro-USB: the catalogue has no USB-C RP2040 board), soldered flush to the PCB.
# World: x right, y away from the typist, z up; the desk at z = 0. The pad is built flat ("pad frame") and tilted
# 6 deg about its front-bottom edge, standing on two front rubber feet and a printed rear riser with two more.
#   pcb     : 76 x 112 mm, 1.6 mm FR4: the 3 x 4 key matrix (COL2ROW: switch -> diode -> row), the encoder, the Pico
#             on two header rows along the top strip, USB at the left edge.
#   plate   : 1.5 mm PETG over the key area, 14.0 mm cutouts; the switches clip into it and solder to the PCB: plate,
#             switches and PCB are one sandwich, held to the shell by four M2 screws through the PCB.
#   shell   : PETG tray, 2.5 mm walls up to the plate's top over the keys, higher over the top strip, where a printed
#             cover (two M2 screws) carries the encoder's bushing; a notch in the left wall for the micro-USB plug.
#   keys    : 1u keycaps, 18 x 18 base, a simple sculpted (tapered, dished) profile; MX-style switches.
#   not modelled: the switch / encoder internals (outlines from the MX / EC11 datasheets), the USB cable past its plug.

import math
from build123d import *
from pcad import *
from boards import board
import pcb as PCB

# ---- the PCB (pad frame: PCB bottom-left corner at the origin) --------------------------------------------------------
W, H, PCB_T = 76.0, 112.0, 1.6
PITCH = 19.05                                  # MX key pitch
CUT = 14.0                                     # plate cutout (MX)
PLATE_T = 1.5
COLS, ROWS = 3, 4
X0 = (W - COLS * PITCH) / 2                    # key area's left edge
Y0 = 4.0                                       # key area's front edge
KEYS = [(c, r, X0 + PITCH / 2 + c * PITCH, Y0 + PITCH / 2 + r * PITCH) for r in range(ROWS) for c in range(COLS)]
STRIP_Y = Y0 + ROWS * PITCH + 4.0              # 84.2: the top strip (Pico, encoder) starts here
PICO_X0, PICO_Y0 = 0.5, 87.6                   # the Pico's footprint corner (along x, its USB end at the PCB's
                                               # left edge: the plug's room clears the board; pin 1 is 1.4 inside)
HDR_X0 = PICO_X0 + (51.0 - 48.26) / 2          # header pin 1 (the USB end)
ROW_LO, ROW_HI = PICO_Y0 + 1.61, PICO_Y0 + 19.39   # the Pico's two pin rows (17.78 apart)
ENC = (66.0, 98.0)                             # encoder shaft centre
HOLES = [(3.0, 3.0), (W - 3.0, 3.0), (3.0, 82.0), (W - 3.0, 82.0)]   # M2 sandwich screws

b = PCB.Board("macropad", [(0, 0), (W, 0), (W, H), (0, H)], thickness=PCB_T, clearance=0.2)
for x, y in HOLES:
    b.hole((x, y), d=2.4)
for c, r, x, y in KEYS:
    k = r * COLS + c + 1
    b.place(f"SW{k}", "Button_Switch_Keyboard:SW_Cherry_MX_1.00u_PCB", (x + 2.54, y + 5.08), value="MX switch")
    b.place(f"D{k}", "Diode_SMD:D_SOD-123", (x + 4.5, y - 6.0), rot=0, value="1N4148W", mpn="1N4148W",
            model="Diode_SMD.3dshapes/D_SOD-123.step", side="B")
# the MX footprint's unplated holes (the 4 mm centre post, the two 1.7 mm pegs) are not obstacles to the harness's
# router or check() (KiCad's DRC found 21 tracks through or beside them): keep copper 0.3 mm off each, as keep-outs
for c, r, x, y in KEYS:
    for hx, hr in ((-5.08, 0.85), (0.0, 2.0), (5.08, 0.85)):
        R_ = hr + 0.3
        b.keepout([(x + hx + R_ * math.cos(math.radians(a_)), y + R_ * math.sin(math.radians(a_))) for a_ in range(0, 360, 30)],
                  layers="FB", why="MX switch NPTH hole")
b.place("J1", "Connector_PinHeader_2.54mm:PinHeader_1x20_P2.54mm_Vertical", (HDR_X0, ROW_LO), rot=90, value="Pico pins 1-20")
b.place("J2", "Connector_PinHeader_2.54mm:PinHeader_1x20_P2.54mm_Vertical", (HDR_X0, ROW_HI), rot=90, value="Pico pins 40-21")
b.place("ENC1", "Rotary_Encoder:RotaryEncoder_Alps_EC11E-Switch_Vertical_H20mm", (ENC[0] - 7.5, ENC[1] + 2.5),
        value="EC11 encoder")
# the matrix on the Pico's left row (pin n = J1 pad n): rows GP0-GP3, columns GP4-GP6; encoder A/B GP7/GP8, push GP9
ROW_PIN, COL_PIN = ["1", "2", "4", "5"], ["6", "7", "9"]
for r in range(ROWS):
    b.net(f"ROW{r}", [("J1", ROW_PIN[r])] + [(f"D{r * COLS + c + 1}", "1") for c in range(COLS)])
for c in range(COLS):
    b.net(f"COL{c}", [("J1", COL_PIN[c])] + [(f"SW{r * COLS + c + 1}", "1") for r in range(ROWS)])
for k in range(1, COLS * ROWS + 1):
    b.net(f"K{k}", [(f"SW{k}", "2"), (f"D{k}", "2")])
b.net("ENC_A", [("J1", "10"), ("ENC1", "A")])
b.net("ENC_B", [("J1", "11"), ("ENC1", "B")])
b.net("ENC_SW", [("J1", "12"), ("ENC1", "S1")])
b.net("GND", [("J1", "13"), ("ENC1", "C"), ("ENC1", "S2")])
JOBS = [(f"K{k}", 0.25, None) for k in range(1, 13)] + [(n, 0.25, None) for n in
        ("ENC_A", "ENC_B", "ENC_SW", "GND", "COL0", "COL1", "COL2", "ROW0", "ROW1", "ROW2", "ROW3")]
ROUTE_PROBLEMS = PCB.cached_route(b, lambda bb: PCB.route_jobs(bb, JOBS, lambda net: {"grid": 0.25}), tag="macropad_v2")

# ---- heights (pad frame) -----------------------------------------------------------------------------------------------
FLOOR_T, WALL, GAP = 2.0, 2.5, 0.5
Z_PCB = FLOOR_T + 3.0                          # PCB bottom on 3 mm standoffs
Z_TOP = Z_PCB + PCB_T                          # 6.6
Z_PLATE = Z_TOP + 3.5                          # plate bottom (MX: plate top 5.0 above the PCB)
Z_PLATE1 = Z_PLATE + PLATE_T                   # 11.6
Z_PICO = Z_TOP + 2.5                           # the Pico on 2.5 mm header plastic
Z_COVER = 16.0                                 # strip cover underside (the USB hole stays inside the wall below it)
COVER_T = 2.5

parts = {}
pcb_parts = b.parts(Z_PCB)
parts.update(pcb_parts)

# ---- the Pico on its headers --------------------------------------------------------------------------------------------
parts["pico"] = Pos(PICO_X0 + 51.0, PICO_Y0, Z_PICO) * Rot(0, 0, 90) * board("pico")
for nm, y in (("hdr_lo", ROW_LO), ("hdr_hi", ROW_HI)):
    parts[nm] = Pos(HDR_X0, y, Z_TOP) * header_socket(20, height=2.5)

# ---- switches (MX outline) and keycaps -----------------------------------------------------------------------------------
STEM_TOP = Z_PLATE1 + 10.2


def mx_switch():
    """an MX-style switch about its centre on the PCB top (z = 0), to the Cherry MX datasheet: the lower housing through
    the plate cutout with its two clips, the flange on the plate, the tapered top housing with rounded corners and its
    LED window, the cross stem; the centre post and two pins into the PCB"""
    zp = Z_PLATE1 - Z_TOP
    s = Pos(0, 0, zp / 2) * fillet_vertical_edges(Box(CUT - 0.1, CUT - 0.1, zp), 0.6)
    for sy in (-1, 1):                                                          # the clips, just under the plate
        s += Pos(0, sy * (CUT / 2 - 0.05), zp - PLATE_T - 0.6) * Box(5.0, 0.5, 0.8)
    s += Pos(0, 0, zp + 0.5) * fillet_vertical_edges(Box(15.6, 15.6, 1.0), 1.0)
    top = Pos(0, 0, zp + 1.0) * extrude(RectangleRounded(14.6, 14.6, 1.5), 5.6, taper=6)
    top -= Pos(0, 4.7, zp + 6.6) * Box(5.0, 2.6, 1.2)                           # the LED window
    s += safe_fillet(top, top.faces().sort_by(Axis.Z)[-1].edges(), 0.6)
    stem = Box(4.0, 1.2, 3.6, align=(Align.CENTER, Align.CENTER, Align.MIN)) + Box(1.2, 4.0, 3.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    s += Pos(0, 0, zp + 6.6) * (stem + Cylinder(2.6, 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    s += Pos(0, 0, -3.0) * Cylinder(1.9, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))     # centre post
    for px, py in ((2.54, 5.08), (-3.81, 2.54)):                                                     # the two pins
        s += Pos(px, py, -3.0) * Cylinder(0.6, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return s


def keycap():
    """a 1u keycap, 18 x 18 at the base, 12.5 x 12.5 at the top, 8 tall, a shallow cylindrical dish, hollow with the
    stem socket: its skirt 0.4 above the switch's top housing"""
    outer = loft([Rectangle(18.0, 18.0), Pos(0, 0, 8.0) * Rectangle(12.5, 12.5)])
    outer -= Pos(0, 0, 8.0 + 20.0 - 0.8) * Rot(90, 0, 0) * Cylinder(20.0, 20)          # the dish, 0.8 deep
    inner = loft([Rectangle(15.6, 15.6), Pos(0, 0, 6.0) * Rectangle(11.0, 11.0)])
    cap = outer - inner
    cap += Pos(0, 0, 3.6) * Cylinder(2.75, 2.4 + 0.02, align=(Align.CENTER, Align.CENTER, Align.MIN))   # stem socket
    cap -= Pos(0, 0, 3.6) * (Box(4.1, 1.3, 2.0) + Box(1.3, 4.1, 2.0))                 # the stem's cross socket
    return edge_break(cap, 0.5)


SW, CAP = mx_switch(), keycap()
CAP_Z = STEM_TOP - 3.6                               # the socket's floor on the stem top: the skirt on the housing
for c, r, x, y in KEYS:
    k = r * COLS + c + 1
    parts[f"switch_{k}"] = Pos(x, y, Z_TOP) * SW
    parts[f"keycap_{k}"] = Pos(x, y, CAP_Z) * CAP

# ---- encoder (EC11 outline) and its knob ---------------------------------------------------------------------------------
ENC_BODY_H, BUSH_H, SHAFT_TOP = 6.5, 7.0, 20.0     # above the PCB top (EC11E vertical, H20)
enc = Pos(0, 0, 1.25) * fillet_vertical_edges(Box(12.4, 13.2, 2.5), 0.8)          # (the EC11E: its plastic base, the
can = Pos(0, 0, 2.5) * fillet_vertical_edges(Box(11.7, 12.4, ENC_BODY_H - 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN)), 0.6)
enc += safe_fillet(can, can.faces().sort_by(Axis.Z)[-1].edges(), 0.4)               #  steel can over it, its two
for sx in (-1, 1):                                                                  #  mounting tabs down the sides)
    enc += Pos(sx * 6.0, 0, 1.0) * Box(0.6, 2.4, ENC_BODY_H - 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
bush = Cylinder(3.5, BUSH_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
for k in range(1, 9):                                                               # (the M7 x 0.75 thread)
    bush -= Pos(0, 0, 0.75 * k) * (Cylinder(3.6, 0.25, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Cylinder(3.3, 0.25, align=(Align.CENTER, Align.CENTER, Align.MIN)))
enc += Pos(0, 0, ENC_BODY_H) * bush
enc += Pos(0, 0, ENC_BODY_H + BUSH_H) * (Cylinder(3.0, SHAFT_TOP - ENC_BODY_H - BUSH_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
                                         - Pos(2.5, 0, 3.5) * Box(1.0, 6.0, 7.0))   # D-flat on the shaft's top
parts["encoder"] = Pos(ENC[0], ENC[1], Z_TOP) * enc
KNOB_D, KNOB_H = 14.0, 12.0
KNOB_Z = Z_TOP + ENC_BODY_H + BUSH_H + 0.5        # 0.5 above the bushing: 6 mm of shaft in the knob
knob = Cylinder(KNOB_D / 2, KNOB_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
knob -= Cylinder(3.05, KNOB_H - 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
knob += Pos(2.0 + 0.6 + 0.02, 0, 0) * Box(1.2, 6.0, KNOB_H - 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))   # the flat
for k in range(24):                                                                    # knurl
    knob -= Rot(0, 0, 15 * k) * Pos(KNOB_D / 2, 0, 1.5) * Cylinder(0.5, KNOB_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["knob"] = Pos(ENC[0], ENC[1], KNOB_Z) * edge_break(knob, 0.6)

# ---- plate, shell, cover ----------------------------------------------------------------------------------------------------
plate = fillet_vertical_edges(Box(W, STRIP_Y, PLATE_T, align=(Align.CENTER, Align.CENTER, Align.MIN)), 2.0)   # (corners R2,
plate = Pos(W / 2, (Y0 - 4.0 + STRIP_Y) / 2, Z_PLATE) * safe_fillet(plate, plate.edges().filter_by(Axis.Z, reverse=True), 0.5)   #  edges R0.5)
for c, r, x, y in KEYS:
    plate -= Pos(x, y, Z_PLATE) * Box(CUT, CUT, 3 * PLATE_T)
for x, y in HOLES:                                       # driver access to the sandwich screws (the plate is soldered
    if y < STRIP_Y:                                      # to the PCB through the switches before it goes in the tray)
        plate -= Pos(x, y, Z_PLATE) * Cylinder(2.25, 3 * PLATE_T)
parts["plate"] = plate

IN = (-GAP, -GAP, W + GAP, H + GAP)            # the tray's inside
OUT = (IN[0] - WALL, IN[1] - WALL, IN[2] + WALL, IN[3] + WALL)
ox0, oy0, ox1, oy1 = OUT
shell = Pos((ox0 + ox1) / 2, (oy0 + oy1) / 2, 0) * Box(ox1 - ox0, oy1 - oy0, Z_COVER, align=(Align.CENTER, Align.CENTER, Align.MIN))
shell -= Pos(W / 2, H / 2, FLOOR_T) * fillet_vertical_edges(Box(IN[2] - IN[0], IN[3] - IN[1], 40, align=(Align.CENTER, Align.CENTER, Align.MIN)), 2.5)
shell -= Pos((ox0 + ox1) / 2, (oy0 + STRIP_Y - 0.5) / 2, Z_PLATE1) * Box(ox1 - ox0 + 2, STRIP_Y - 0.5 - oy0 + 0.1, 40,
                                                                          align=(Align.CENTER, Align.CENTER, Align.MIN))   # walls stop at the plate top over the keys
for x, y in HOLES:                                                                     # standoffs under the PCB holes
    shell += Pos(x, y, FLOOR_T - 0.01) * (Cylinder(2.6, Z_PCB - FLOOR_T + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    shell -= Pos(x, y, FLOOR_T) * Cylinder(0.8, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
USB_Y = PICO_Y0 + 10.5                                                                 # the Pico's micro-USB centre
USB_Z = Z_PICO + 2.4
NOTCH = Pos(ox0 + 1.0, USB_Y, USB_Z) * Rot(0, 90, 0) * Cylinder(6.3, 2 * WALL + 4)    # the plug's room (12 mm round): a round
                                                                                       #  hole in the wall, closed above
shell -= NOTCH                                                                         # through the left wall
parts["shell"] = shell

cover = Pos(W / 2, (STRIP_Y + oy1) / 2, Z_COVER) * Box(ox1 - ox0, oy1 - STRIP_Y + 0.0, COVER_T,
                                                         align=(Align.CENTER, Align.CENTER, Align.MIN))
cover = Pos(-W / 2 + (ox0 + ox1) / 2, 0, 0) * cover
cover -= Pos(ENC[0], ENC[1], Z_COVER - 1) * Cylinder(3.6, COVER_T + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
cover -= NOTCH
cover += Pos(W / 2, STRIP_Y + 1.0, Z_PLATE) * Box(IN[2] - IN[0] - 0.4, 2.0, Z_COVER - Z_PLATE + 0.01,   # (a lip down to the
                                                              align=(Align.CENTER, Align.CENTER, Align.MIN))   #  plate: no gap into the strip)
COVER_SCREWS = [(ox0 + WALL / 2 + GAP / 2, H - 4.0), (ox1 - WALL / 2 - GAP / 2, H - 4.0)]
parts["cover"] = edge_break(cover, 0.8)

# ---- fasteners ---------------------------------------------------------------------------------------------------------------
UP = Rot(180, 0, 0)
for k, (x, y) in enumerate(HOLES):                                                     # from the plate side down
    parts[f"screw_pcb_{k}"] = Pos(x, y, Z_TOP) * socket_head_screw("M2", 4, thread="pilot")
for k, (x, y) in enumerate(COVER_SCREWS):
    parts[f"screw_cover_{k}"] = Pos(x, y, Z_COVER + COVER_T) * socket_head_screw("M2", 6, thread="pilot")
    parts["cover"] = parts["cover"] - Pos(x, y, Z_COVER - 1) * Cylinder(1.2, COVER_T + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    parts["shell"] = parts["shell"] - Pos(x, y, Z_COVER - 6) * Cylinder(0.8, 7, align=(Align.CENTER, Align.CENTER, Align.MIN))

# ---- tilt to the typing angle, and the feet ------------------------------------------------------------------------------------
TILT = 6.0
FOOT_H = 2.0
TILT_AT = Pos(0, oy0, FOOT_H) * Rot(TILT, 0, 0) * Pos(0, -oy0, 0)          # about the shell's front-bottom edge
for n in list(parts):
    parts[n] = TILT_AT * parts[n]
for k, x in enumerate((ox0 + 8.0, ox1 - 8.0)):                             # front rubber feet
    parts[f"foot_f{k}"] = Pos(x, oy0 + 8.0, 0) * Cylinder(4.0, FOOT_H + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
REAR_Y = oy1 - 12.0
rise = (REAR_Y - oy0) * math.tan(math.radians(TILT))                         # the shell's underside height there
riser = Pos((ox0 + ox1) / 2, REAR_Y, FOOT_H) * Box(ox1 - ox0 - 6.0, 14.0, rise + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["shell"] = parts["shell"] + riser                                     # a printed rear riser, one piece with the tray
for k, x in enumerate((ox0 + 8.0, ox1 - 8.0)):
    parts[f"foot_r{k}"] = Pos(x, REAR_Y, 0) * Cylinder(4.0, FOOT_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["shell"] = edge_break(parts["shell"], 1.0)

# ---- outputs and requirements ------------------------------------------------------------------------------------------------
def plan_gap(a, b_):
    A, B = a.bounding_box(), b_.bounding_box()
    dx = max(B.min.X - A.max.X, A.min.X - B.max.X, 0.0)
    dy = max(B.min.Y - A.max.Y, A.min.Y - B.max.Y, 0.0)
    return math.hypot(dx, dy)


KNOB_CLEAR = min(plan_gap(parts["knob"], parts[f"keycap_{k}"]) for k in range(1, 13))
OUTPUTS = {"key_pitch_mm": PITCH, "cutout_mm": CUT, "plate_t_mm": PLATE_T, "typing_angle_deg": TILT,
           "knob_clear_mm": round(KNOB_CLEAR, 1), "route_problems": len(ROUTE_PROBLEMS)}
REQUIRE = [{"output": "key_pitch_mm", "min": 19.0, "max": 19.1, "why": "MX keycaps on the 19.05 mm grid"},
           {"output": "cutout_mm", "min": 13.95, "max": 14.05, "why": "MX switches clip into a 14.0 mm cutout"},
           {"output": "plate_t_mm", "min": 1.4, "max": 1.6, "why": "MX clips need a 1.5 mm plate"},
           {"output": "typing_angle_deg", "min": 4.0, "max": 8.0, "why": "a comfortable typing angle"},
           {"output": "knob_clear_mm", "min": 3.0, "why": "fingers on the knob do not press a key"},
           {"output": "route_problems", "max": 0, "why": "every net routed, no short"},
           {"output": "mass_g", "max": 250, "why": "a desk macropad, light enough to hold"}]

PCBS = {"macropad": b}
BOARD_PARTS = [n for n in pcb_parts]
PURCHASED = BOARD_PARTS + ["pico", "encoder", "hdr_lo", "hdr_hi"] + [f"switch_{k}" for k in range(1, 13)] + \
    [f"keycap_{k}" for k in range(1, 13)] + [n for n in parts if n.startswith(("screw_", "foot_"))]
PROCESS = {n: "pcb" for n in BOARD_PARTS}
MATERIALS = {"shell": "PETG", "plate": "PETG", "cover": "PETG", "knob": "PETG", **{n: "FR4" for n in BOARD_PARTS},
             **{f"keycap_{k}": "PBT" for k in range(1, 13)}, **{n: "steel" for n in parts if n.startswith("screw_")},
             **{n: "silicone rubber" for n in parts if n.startswith("foot_")}}
MASSES = {**{f"switch_{k}": 5.5 for k in range(1, 13)}, **{f"keycap_{k}": 2.5 for k in range(1, 13)}, "encoder": 4.0,
          "hdr_lo": 1.0, "hdr_hi": 1.0}
CHOICES = {"controller": {"needs": "12 keys in a matrix + an encoder, USB HID, hand-solderable, cheap",
                          "pick": "Raspberry Pi Pico (RP2040) on headers, QMK / KMK firmware",
                          "over": "a Pro Micro (fewer pins, fragile micro-USB) or a bare RP2040 (QFN, not hand-solderable)"},
           "power": {"needs": "~50 mA from the host", "pick": "USB bus power through the Pico's micro-USB",
                     "over": "a battery + BLE (charging, a bigger case)"},
           "switches": {"needs": "a tactile, common key with plate clips, hot-swappable caps",
                        "pick": "MX-style switches clipped into a 1.5 mm plate, soldered to the PCB, 1u MX caps",
                        "over": "low-profile Choc (fewer caps on the market) or hot-swap sockets (cost, height)"}}
HIDDEN_OK = ["pico"]                            # (its micro-USB socket, seen through the port it plugs into)
PLACEHOLDER = {}
JOINS = [*[[f"switch_{k}", "plate", "snap-fit (MX clips)"] for k in range(1, 13)],
         *[[f"switch_{k}", "macropad_pcb", "weld (soldered pins)"] for k in range(1, 13)],
         *[[f"keycap_{k}", f"switch_{k}", "press fit (on the stem)"] for k in range(1, 13)],
         ["encoder", "macropad_pcb", "weld (soldered pins)"], ["macropad_parts", "macropad_pcb", "weld (soldered)"], ["knob", "encoder", "press fit (D-shaft)"],
         ["hdr_lo", "macropad_pcb", "weld (soldered)"], ["hdr_hi", "macropad_pcb", "weld (soldered)"],
         ["pico", "hdr_lo", "weld (soldered pins)"], ["pico", "hdr_hi", "weld (soldered pins)"],
         *[[f"foot_{t}{k}", "shell", "glue (adhesive pad)"] for t in "fr" for k in range(2)]]
BOARDS = {"pico": {"use": ["micro-usb"]}}
ELECTRICAL = {"components": {"usb": {"kind": "supply", "v_out": 5.0, "max_A": 0.5},     # the host's USB port
                             "pico": {"kind": "load", "part": "pico", "v_in": [4.5, 5.5], "A": 0.05}},
              "wires": [{"from": "usb", "to": "pico", "gauge": "28AWG", "length_mm": 30}]}   # (the plug's stub)
FEATURE_PURPOSE = {"plate": [{"cuts": "all", "for": "the 14.0 mm switch cutouts"},
                             {"d": 4.5, "for": "driver access to the four M2 sandwich screws"}],
                   "shell": [{"at": [ox0, USB_Y, USB_Z], "for": "the micro-USB plug's notch"}],
                   "cover": [{"at": [ox0, USB_Y, Z_COVER + 1.0], "for": "the micro-USB plug's notch"}]}
COLORS = {"shell": "#37474f", "cover": "#37474f", "plate": "#90a4ae", "knob": "#ff8f00",
          **{f"keycap_{k}": ("#ff8f00" if k == 12 else "#eceff1") for k in range(1, 13)},
          **{f"switch_{k}": "#212121" for k in range(1, 13)}}
BOM = {"switch_*": ("MX-compatible switch (Gateron / Outemu, 5-pin or 3-pin), $0.35 each", ""),
       "keycap_*": ("1u PBT keycap, $0.50 each", ""), "pico": ("Raspberry Pi Pico (RP2040), $4", ""),
       "encoder": ("EC11E rotary encoder with push switch, 20 mm shaft, $1.50", ""),
       "hdr_*": ("2.54 mm 1x20 male header, $0.20", ""), "screw_*": ("M2 socket head screw, $0.05", ""),
       "foot_*": ("silicone bumper foot, $0.10", ""), "macropad_*": ("2-layer PCB, 76 x 112 mm (5 for $10: $2 each)", "")}
COST_USD = 12 * 0.35 + 12 * 0.5 + 4 + 1.5 + 2 * 0.2 + 6 * 0.05 + 4 * 0.1 + 2 + 12 * 0.02    # 19.0
OUTPUTS["cost_usd"] = round(COST_USD, 1)
REQUIRE.append({"output": "cost_usd", "max": 30, "why": "the brief's budget"})
REFERENCES = {"plate": {"like": "MX plate-mount macropads (a 1.5 mm plate, switches clipped in and soldered to the PCB)"},
              "pcb": {"like": "COL2ROW diode matrix on an RP2040 Pico, as QMK / KMK keypads"}}
result = Compound(children=list(parts.values()))
