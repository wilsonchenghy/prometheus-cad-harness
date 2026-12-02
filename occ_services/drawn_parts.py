"""
Catalogue parts with no free 3D model, drawn with build123d to the makers' mechanical drawings (each entry's "source"
names the drawing), for the eye: boards.detail() shows one of these where the entry says "drawn": True. Each is in its
catalogue entry's frame (PCB corner at the origin, z = 0 the PCB bottom; a "body" part: its own corner and seating
plane), one solid per visible piece in its own colour, at arm's-length detail (chip bodies, pins, connector shells; no
silkscreen, no passives smaller than ~1 mm). What a drawing does not give is marked ASSUMED where it is set.

    from drawn_parts import drawn
    cam = drawn("picam_v2")          # Compound, each child a solid with .color

Built once, then cached as BREP + colours beside the parts cache (vendor_parts.read_step reads it back: ~0.1 s); the
cache key is this file's hash, so an edit here rebuilds.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import build123d as bd
from build123d import Align, Box, Cylinder, Pos, Rot

_MIN = (Align.MIN, Align.MIN, Align.MIN)
_CC = (Align.CENTER, Align.CENTER, Align.MIN)

# colours
FR4_GREEN, FR4_BLUE, FR4_TEAL, FR4_DARK = "#2e7d32", "#1f4fa8", "#00838f", "#1b5e20"
BLACK, CHIP, GOLD, TIN, STEEL, NICKEL = "#16171a", "#202124", "#d6b25a", "#c9ccd1", "#9aa0a6", "#b8bcc2"
BEIGE, BROWN, WHITE = "#e8dcc0", "#5d4030", "#f2efe4"


def box(lo, hi, r: float = 0.0):
    """an axis box from corner lo to hi, its vertical edges rounded r"""
    s = Pos(*lo) * Box(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], align=_MIN)
    if r > 0:
        try:
            s = s.fillet(r, s.edges().filter_by(bd.Axis.Z))
        except Exception:
            pass
    return s


def cyl(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=_CC)


def chip(cx, cy, z0, L, W, H, r=0.3):
    """a moulded package (rounded corners), centred on (cx, cy), sitting on z0"""
    return box((cx - L / 2, cy - W / 2, z0), (cx + L / 2, cy + W / 2, z0 + H), r)


def plate(L, W, T, r, holes=(), hole_d=0.0, outline=None):
    """a PCB: L x W (or a polygon outline), corners rounded r, holes cut through"""
    if outline:
        s = bd.extrude(bd.Polygon(*outline, align=None), T)
    else:
        s = box((0, 0, 0), (L, W, T), r)
    for x, y in holes:
        s -= cyl(x, y, -0.1, hole_d / 2, T + 0.2)
    return s


def pin_row(x0, y0, n, dx, dy, z0, z1, w=0.64):
    return [box((x0 + k * dx - w / 2, y0 + k * dy - w / 2, z0), (x0 + k * dx + w / 2, y0 + k * dy + w / 2, z1))
            for k in range(n)]


def male_header(x0, y0, n, along_x, z0, z1, pin_lo, pin_hi, rows=1):
    """a 2.54 mm male header: the black spacer z0..z1, pins pin_lo..pin_hi; (x0, y0) the first pin"""
    out = []
    for r in range(rows):
        xr, yr = (x0, y0 + 2.54 * r) if along_x else (x0 + 2.54 * r, y0)
        out += [(p, GOLD) for p in pin_row(xr, yr, n, 2.54 if along_x else 0, 0 if along_x else 2.54, pin_lo, pin_hi)]
    lx = (n - 1) * 2.54 if along_x else (rows - 1) * 2.54
    ly = (rows - 1) * 2.54 if along_x else (n - 1) * 2.54
    out.append((box((x0 - 1.27, y0 - 1.27, z0), (x0 + lx + 1.27, y0 + ly + 1.27, z1)), BLACK))
    return out


def female_header(x0, y0, n, z0, z1):
    """a 2.54 mm female header along x: the black housing with a socket per pin"""
    h = box((x0 - 1.27, y0 - 1.27, z0), (x0 + (n - 1) * 2.54 + 1.27, y0 + 1.27, z1))
    for k in range(n):
        h -= box((x0 + k * 2.54 - 0.5, y0 - 0.5, z1 - 4.0), (x0 + k * 2.54 + 0.5, y0 + 0.5, z1 + 0.1))
    return [(h, BLACK)]


def qfp(cx, cy, z0, body, n_side, pitch, H=1.4, lead=1.0):
    """an LQFP: the body plus n_side gull leads per side (drawn straight)"""
    out = [(chip(cx, cy, z0 + 0.1, body, body, H, 0.2), CHIP)]
    span = (n_side - 1) * pitch
    for k in range(n_side):
        t = -span / 2 + k * pitch
        for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if sx:
                lo = (cx + sx * body / 2 if sx > 0 else cx - body / 2 - lead, cy + t - 0.11, z0)
                hi = (lo[0] + lead, cy + t + 0.11, z0 + 0.35)
            else:
                lo = (cx + t - 0.11, cy + sy * body / 2 if sy > 0 else cy - body / 2 - lead, z0)
                hi = (cx + t + 0.11, lo[1] + lead, z0 + 0.35)
            out.append((box(lo, hi), TIN))
    return out


def usb_shell(lo, hi, axis="-x", hole=None, metal=NICKEL, inner=BLACK):
    """a metal connector shell with its mouth cut into the face toward ``axis`` (hole: (w, h) of the mouth) and a
    dark tongue inside"""
    s = box(lo, hi, 0.3)
    w, h = hole or (0.7 * (hi[1] - lo[1]), 0.6 * (hi[2] - lo[2]))
    zc = (lo[2] + hi[2]) / 2
    out = []
    if axis in ("-x", "+x"):
        yc = (lo[1] + hi[1]) / 2
        x0 = lo[0] - 0.1 if axis == "-x" else hi[0] - 4.0
        s -= box((x0, yc - w / 2, zc - h / 2), (x0 + 4.1, yc + w / 2, zc + h / 2))
        out.append((box((x0 + (0.8 if axis == "-x" else 0.0), yc - w * 0.35, zc - h * 0.15),
                        (x0 + 4.1 - (0.0 if axis == "-x" else 0.8), yc + w * 0.35, zc + h * 0.15)), inner))
    else:
        xc = (lo[0] + hi[0]) / 2
        y0 = lo[1] - 0.1 if axis == "-y" else hi[1] - 4.0
        s -= box((xc - w / 2, y0, zc - h / 2), (xc + w / 2, y0 + 4.1, zc + h / 2))
        out.append((box((xc - w * 0.35, y0 + (0.8 if axis == "-y" else 0.0), zc - h * 0.15),
                        (xc + w * 0.35, y0 + 4.1 - (0.0 if axis == "-y" else 0.8), zc + h * 0.15)), inner))
    return [(s, metal)] + out


# ---- the parts -------------------------------------------------------------------------------------------------------

def picam_v2():
    """Raspberry Pi Camera Module 2 (RPI-CAM-V2_1 drawing, 2015): x along the 25 side, y across (23.862), the 15-way
    FPC connector on the back at the y = 23.862 edge; 4 x 2.2 holes 21 x 12.5, R2 corners; lens housing 8.5 x 8.5,
    5.5 from the connector edge, optical centre 9.462 from it; the sensor's flex connector 13.8 up (its 10 mm length,
    the housing / lens heights and the FPC connector's depth are ASSUMED: the drawing is a plan view only)."""
    T = 1.0
    out = [(plate(25.0, 23.862, T, 2.0, [(2, 2), (23, 2), (2, 14.5), (23, 14.5)], 2.2), FR4_GREEN)]
    out.append((box((8.25, 9.862, T), (16.75, 18.362, 3.8), 0.4), BLACK))                     # lens housing
    barrel = cyl(12.5, 14.4, 3.8, 3.0, 1.4) - cyl(12.5, 14.4, 4.9, 1.8, 0.4)
    out += [(barrel, BLACK), (cyl(12.5, 14.4, 4.7, 1.8, 0.25), "#1c2a44")]                     # lens glass
    out.append((box((8.8, 2.6, T), (18.8, 5.8, 2.0), 0.2), BEIGE))                            # sensor flex connector
    out.append((box((10.5, 2.9, 2.0), (14.5, 5.6, 2.12)), "#c08a2a"))                         # the flex, over it
    out.append((box((10.5, 5.6, T + 0.4), (14.5, 9.862, T + 0.52)), "#c08a2a"))               # and to the housing
    for cx, cy, L, W in ((4.0, 9.0, 2.0, 1.6), (4.0, 12.5, 2.9, 1.6), (6.4, 17.5, 1.6, 2.9), (20.4, 6.0, 1.6, 1.6)):
        out.append((chip(cx, cy, T, L, W, 0.9, 0.15), CHIP))                                  # regulators, oscillator
    out.append((box((2.1, 18.36, -2.0), (22.9, 23.862, 0.0), 0.2), BEIGE))                    # 15-way FPC connector
    out.append((box((2.6, 21.0, -2.5), (22.4, 23.862, -2.0)), BROWN))                         # its latch
    return out


def rpi_touch_display_2_7():
    """Raspberry Pi Touch Display 2, 7 inch (product brief RP-009106-MM, mechanical page): cover glass 189.32 x
    120.24 R8, window 155 x 88 centred; the back tray 168.55 x 99.71, 6.45 from the top edge and centred across; the Pi's
    four standoffs (dia 5, 49 x 58) 68 below the tray's top, centred across; four mounting brackets (140 x 70.71 apart);
    the DSI FPC connector 98.21 below the ribbon rails' top. Frame: x down the long edge from the top (as the drawing's
    back view), y = 120.24 - the back view's x, z = 0 the tray's back, the glass face 6.42 up (14.92 overall less the
    8.5 standoffs). The glass thickness (1.1), the bracket and connector depths and the ribbon rails' height are
    ASSUMED (the drawing's side view gives only the totals)."""
    D = 6.42
    out = []
    g = bd.extrude(bd.RectangleRounded(189.32, 120.24, 8.0, align=(Align.MIN, Align.MIN)), 1.09)
    out.append((Pos(0, 0, D - 0.01 - 1.09) * g, "#0b0c0e"))                                  # cover glass
    out.append((box((17.16, 16.12, D - 0.01), (172.16, 104.12, D)), "#141c26"))              # the active window
    out.append((box((6.45, 10.265, 0.0), (175.0, 109.975, D - 1.1), 1.0), NICKEL))           # LCD + back tray
    for y in (44.5, 76.9):                                                                   # ribbon rails
        out.append((box((13.79, y - 0.5, -1.0), (134.1, y + 0.5, 0.0)), STEEL))
    for x in (74.45, 132.45):                                                                # Pi standoffs, M2.5
        for y in (35.58, 84.58):
            out.append((cyl(x, y, -8.5, 2.5, 8.5) - cyl(x, y, -8.6, 1.1, 5.0), TIN))
    for x in (24.8, 164.8):                                                                  # mounting brackets
        for y in (25.355, 96.07):
            out.append((box((x - 3.6, y - 7.2, -3.0), (x + 3.6, y + 7.2, 0.0), 0.5) - cyl(x, y, -3.1, 1.35, 3.2), BLACK))
    out.append((box((107.0, 47.0, -1.0), (121.0, 74.0, 0.0)), FR4_DARK))                      # DSI board patch
    out.append((box((108.2, 47.1, -3.0), (114.5, 74.0, -1.0), 0.3), BLACK))                  # 22-way DSI connector
    out.append((box((107.6, 48.0, -3.0), (108.2, 73.1, -1.4)), BROWN))                       # its latch (opens to -x)
    out.append((box((90.0, 79.2, -1.0), (104.0, 88.2, 0.0)), FR4_DARK))                       # power board tab
    pw = box((93.5, 80.5, -5.5), (97.5, 84.5, -1.0), 0.2) - box((94.0, 82.0, -5.0), (97.0, 84.6, -1.5))
    out += [(pw, WHITE)] + [(box((x - 0.3, 82.5, -4.5), (x + 0.3, 84.0, -3.9)), GOLD) for x in (94.5, 96.5)]   # 5 V / GND
    # (a 2-pin wire-to-board socket under the Pi's edge, its mouth toward +y: the type is ASSUMED, the drawing shows
    #  only its place)
    return out


def blue_pill():
    """STM32F103C8T6 'Blue Pill' (no maker drawing: clones vary; stm32-base.org gives 53 x 23, others 53.34 x 22.86
    = 2.1 x 0.9 in; this is the catalogue's 53 x 22.8): the two 20-pin rows 0.6 in apart (as a 40-pin DIP) centred,
    headers down; LQFP-48 (7 x 7, 0.5 pitch); the 8 MHz HC-49/S SMD crystal and the 32.768 kHz can; micro-USB on the
    x = 0 end; the reset button; BOOT0 / BOOT1 (two 1 x 3 headers with jumpers); the 4-pin SWD header at the far end.
    Component positions follow photos of the common board (ASSUMED to +-1 mm)."""
    T = 1.6
    out = [(plate(53.0, 22.8, T, 0.5), FR4_BLUE)]
    y1, y2 = 11.4 - 7.62, 11.4 + 7.62
    for y in (y1, y2):                                                    # the rows, pins down
        out += male_header(2.37, y, 20, True, -2.5, 0.0, -8.5, T + 1.0)
    out += qfp(23.5, 11.5, T, 7.0, 12, 0.5)
    out += usb_shell((-1.0, 7.6, T), (5.0, 15.0, T + 2.6), "-x", (6.0, 1.8))
    out.append((chip(12.8, 11.4, T, 11.0, 4.6, 3.6, 1.5), NICKEL))      # 8 MHz crystal
    out.append((Pos(31.5, 7.8, T + 1.0) * Rot(0, 90, 0) * Cylinder(1.0, 6.0), NICKEL))   # 32.768 kHz can
    out.append((chip(33.0, 15.8, T, 6.0, 3.5, 1.6, 0.3), "#e8e8e8"))   # reset button: its body
    out.append((chip(33.0, 15.8, T + 1.6, 3.0, 1.6, 0.9, 0.3), BLACK))  # and plunger
    for k, x in enumerate((40.0, 43.5)):                                 # BOOT0 / BOOT1 headers + jumpers
        out += male_header(x, 9.0, 3, False, T, T + 2.5, T, T + 8.0)
        out.append((box((x - 1.25, 9.0 - 1.25 + 2.54 * k, T + 2.5), (x + 1.25, 9.0 + 2.54 * (k + 1) + 1.25, T + 8.5), 0.3),
                    "#2f2f33"))
    out += male_header(51.6, 7.59, 4, False, T, T + 2.5, -0.5, T + 8.5)  # SWD
    out.append((chip(29.0, 5.6, T, 3.0, 1.6, 1.1, 0.1), CHIP))           # 3.3 V regulator (SOT-23)
    for x in (8.5, 10.0):                                                # power / PC13 LEDs
        out.append((chip(x, 16.5, T, 1.6, 0.8, 0.6, 0.1), "#e64a19"))
    return out


def arduino_uno():
    """Arduino Uno Rev3 (the Uno's Eagle board and the shield drawing, 0.05 in grid): outline 68.58 x 53.34 with the
    angled right end; holes 3.2 at (13.97, 2.54), (15.24, 50.8), (66.04, 7.62), (66.04, 35.56); female headers at
    y 0.1 / 2.0 in, the 10 + 8 digital pins with the 0.16 in gap, 8 power + 6 analog; USB-B overhanging the x = 0 edge
    6.2, the barrel jack 1.8; ATmega328P DIP-28 in its socket; ICSP; the 16U2's crystal; reset; regulator, caps, LEDs.
    Part heights from the parts' datasheets; chip positions besides the headers / holes / plugs ASSUMED from photos."""
    T = 1.6
    ol = [(0, 0), (66.04, 0), (68.58, 2.54), (68.58, 38.1), (66.04, 40.64), (66.04, 51.05), (63.75, 53.34), (0, 53.34)]
    out = [(plate(0, 0, T, 0, [(13.97, 2.54), (15.24, 50.8), (66.04, 7.62), (66.04, 35.56)], 3.2, outline=ol), FR4_TEAL)]
    out += usb_shell((-6.2, 31.8, T), (10.0, 43.8, 12.5), "-x", (8.0, 7.2))
    jack = box((-1.8, 3.3, T), (12.4, 12.3, 12.6), 0.5) - (Pos(-1.9, 7.8, 7.6) * Rot(0, 90, 0) * Cylinder(3.15, 10.0, align=_CC))
    out += [(jack, BLACK), (Pos(-1.0, 7.8, 7.6) * Rot(0, 90, 0) * Cylinder(1.0, 9.0, align=_CC), TIN)]
    in_ = 25.4
    out += female_header(0.74 * in_, 2.0 * in_, 10, T, 10.1)
    out += female_header(1.8 * in_, 2.0 * in_, 8, T, 10.1)
    out += female_header(1.1 * in_, 0.1 * in_, 8, T, 10.1)
    out += female_header(1.9 * in_, 0.1 * in_, 6, T, 10.1)
    sock = box((30.5, 13.5, T), (66.0, 22.5, T + 3.0), 0.3) - box((33.0, 15.8, T - 0.1), (63.5, 20.2, T + 3.1))
    out.append((sock, BLACK))
    dip = box((30.75, 14.5, T + 3.2), (65.75, 21.5, T + 6.5), 0.4) - cyl(30.75, 18.0, T + 5.9, 1.0, 1.0)
    out.append((dip, CHIP))
    for k in range(14):                                                  # its legs into the socket
        x = 48.25 + (k - 6.5) * 2.54
        out += [(box((x - 0.25, 14.2, T + 2.9), (x + 0.25, 14.5, T + 5.0)), TIN),
                (box((x - 0.25, 21.5, T + 2.9), (x + 0.25, 21.8, T + 5.0)), TIN)]
    out += male_header(62.7, 24.46, 3, False, T, T + 2.5, T, T + 8.5, rows=2)            # ICSP
    out.append((chip(19.5, 36.5, T, 5.0, 5.0, 0.9, 0.1), CHIP))                         # ATmega16U2 (QFN-32)
    out.append((chip(24.0, 29.3, T, 11.0, 4.6, 3.5, 2.2), NICKEL))                      # 16 MHz crystal (HC-49/S)
    out += [(chip(6.5, 48.5, T, 6.0, 6.0, 3.5, 0.3), "#c9ccd1"), (cyl(6.5, 48.5, T + 3.5, 1.75, 1.5), BLACK)]   # reset
    out.append((chip(18.2, 7.8, T, 6.5, 3.5, 1.6, 0.2), CHIP))                          # regulator (SOT-223)
    for y in (16.0, 23.5):                                                              # 47 uF caps
        out += [(cyl(16.0, y, T, 3.15, 5.4), "#1d2a5a"), (cyl(16.0, y, T + 5.4, 2.6, 0.1), TIN)]
    for k in range(4):                                                                  # ON, L, TX, RX
        out.append((chip(28.5, 36.0 + 2.2 * k, T, 1.6, 0.8, 0.6, 0.1), "#f6d36b"))
    return out


def encoder_alps_ec11e_sw():
    """Alps EC11E with push switch, 20 mm flat shaft (EC11E15244G1: the EC11E catalogue's Drawing No. 2): 11.7 can,
    12 mm across the terminal rows' direction (x), mounting tabs 12.5 apart (y), terminals A C B 2.5 pitch 7.5 from the
    shaft on one side, switch D E 5 apart 7 on the other, 3.5 long; M7 x 0.75 bushing 7 long; dia 6 shaft, 4.5 across
    the flat, 20 above the seating plane. Origin the body corner, z = 0 the seating plane. The body's 6.5 height is the
    catalogue's (the drawing's side view is not dimensioned to it); the tabs sit 0.25 in from their slot centres to
    keep the 12.5 envelope."""
    cx, cy = 6.0, 6.25
    out = [(box((0.0, 0.15, 0.0), (12.0, 12.35, 2.5), 0.6), BLACK)]                     # the plastic base (switch)
    can = box((0.15, 0.4, 2.5), (11.85, 12.1, 6.5), 0.6)
    try:
        can = can.fillet(0.4, can.faces().sort_by(bd.Axis.Z)[-1].edges())
    except Exception:
        pass
    out.append((can, STEEL))
    for y in (0.0, 12.0):                                                              # mounting tabs, down the sides
        out.append((box((cx - 1.1, y, -3.5), (cx + 1.1, y + 0.5, 5.5)), STEEL))
    bush = cyl(cx, cy, 6.5, 3.5, 7.0)
    for k in range(1, 9):                                                              # the M7 x 0.75 thread
        bush -= cyl(cx, cy, 6.5 + 0.75 * k - 0.2, 3.6, 0.25) - cyl(cx, cy, 6.5 + 0.75 * k - 0.2, 3.3, 0.25)
    out.append((bush, NICKEL))
    shaft = cyl(cx, cy, 13.5, 3.0, 6.5) - box((cx - 3.5, cy + 1.5, 13.6), (cx + 3.5, cy + 3.5, 20.1))
    try:
        shaft = shaft.chamfer(0.5, None, shaft.faces().sort_by(bd.Axis.Z)[-1].edges().filter_by(bd.GeomType.CIRCLE))
    except Exception:
        pass
    out.append((shaft, NICKEL))
    for k in (-1, 0, 1):                                                               # A C B: out, then down
        y = cy + 2.5 * k
        out += [(box((-1.8, y - 0.4, -0.3), (0.0, y + 0.4, 0.0)), TIN), (box((-1.8, y - 0.4, -3.5), (-1.2, y + 0.4, -0.3)), TIN)]
    for k in (-1, 1):                                                                  # D E (the push switch)
        y = cy + 2.5 * k
        out += [(box((12.0, y - 0.4, -0.3), (13.3, y + 0.4, 0.0)), TIN), (box((12.7, y - 0.4, -3.5), (13.3, y + 0.4, -0.3)), TIN)]
    return out


def gy521_mpu6050():
    """GY-521 MPU-6050 breakout (no maker drawing: an unbranded board; the catalogue's 21.2 x 16.4 with the 8-pin
    header along y = 1.5 and the two 3 mm holes): MPU-6050 QFN-24 4 x 4 x 0.9 (InvenSense datasheet), the 662K LDO
    (SOT-23), the I2C pull-ups and caps, the power LED; the header pins down. Small-part places ASSUMED from photos."""
    T = 1.6
    out = [(plate(21.2, 16.4, T, 0.5, [(2.8, 13.6), (18.4, 13.6)], 3.0), FR4_BLUE)]
    out += male_header(1.71, 1.5, 8, True, -2.5, 0.0, -8.5, T + 0.8)
    out.append((chip(10.1, 8.7, T, 4.0, 4.0, 0.9, 0.15), CHIP))
    out.append((chip(15.0, 8.5, T, 2.9, 1.6, 1.1, 0.1), CHIP))
    for x, y in ((6.0, 6.5), (6.0, 9.0), (6.0, 11.5), (13.5, 12.0), (16.5, 12.0), (8.0, 12.8), (12.2, 5.6)):
        out.append((chip(x, y, T, 1.6, 0.8, 0.5, 0.05), "#b08a5a"))
    out.append((chip(4.5, 5.2, T, 1.6, 0.8, 0.6, 0.1), "#e64a19"))
    return out


def jetson_nano():
    """NVIDIA Jetson Nano developer kit B01 (P3449 carrier 100 x 80 with the P3448 module 69.6 x 45 and its heatsink;
    NVIDIA's carrier-board spec, holes 86 x 58): the rear edge's barrel jack, HDMI, DisplayPort, two stacked USB 3.0
    pairs and Gigabit Ethernet at the catalogue's places; the 40-pin header. The micro-USB, the camera connectors, the
    M.2 slot and the button header are not drawn; the module's height on its SO-DIMM (5 mm) and the fin count are
    ASSUMED (the dev kit's 29 mm overall is kept)."""
    T = 1.6
    out = [(plate(100.0, 80.0, T, 2.0, [(7, 5), (93, 5), (7, 63), (93, 63)], 3.0), FR4_DARK)]
    jack = box((2.0, -1.0, T), (11.0, 13.0, 12.6), 0.5) - (Pos(6.5, -1.1, 7.0) * Rot(-90, 0, 0) * Cylinder(3.15, 10.0, align=_CC))
    out += [(jack, BLACK), (Pos(6.5, -0.5, 7.0) * Rot(-90, 0, 0) * Cylinder(1.0, 9.0, align=_CC), TIN)]
    out += usb_shell((14.0, -1.0, T), (29.0, 11.0, 7.6), "-y", (14.0, 4.5))
    out += usb_shell((31.0, -1.0, T), (48.0, 11.0, 7.6), "-y", (15.5, 4.5))
    for x0 in (50.0, 67.0):                                             # USB 3.0 pairs: two mouths, blue tongues
        s = box((x0, -1.0, T), (x0 + 15.0, 17.0, 17.2), 0.3)
        for z in (4.2, 11.6):
            s -= box((x0 + 1.5, -1.1, z - 2.6), (x0 + 13.5, 4.0, z + 2.6))
            out.append((box((x0 + 2.0, -0.2, z - 1.0), (x0 + 13.0, 4.0, z + 0.2)), "#1e5bd6"))
        out.append((s, NICKEL))
    rj = box((84.0, -1.0, T), (100.0, 21.0, 15.3), 0.3) - box((86.5, -1.1, 4.0), (97.5, 6.0, 13.0))
    out += [(rj, NICKEL), (box((86.3, -1.05, 13.3), (88.3, 0.0, 14.6)), "#4caf50"), (box((95.7, -1.05, 13.3), (97.7, 0.0, 14.6)), "#ffb300")]
    out.append((box((16.0, 69.0, T), (84.0, 77.0, 6.6)), BLACK))                     # SO-DIMM socket
    out.append((box((15.2, 31.0, 6.6), (84.8, 76.0, 7.6), 1.0), FR4_DARK))          # the module
    out.append((box((20.0, 30.5, 7.6), (80.0, 76.5, 11.6), 0.5), "#2b2d30"))        # heatsink base
    for k in range(15):                                                             # fins
        x = 20.25 + k * (59.5 - 1.0) / 14
        out.append((box((x, 30.5, 11.6), (x + 1.0, 76.5, 30.0)), "#2b2d30"))
    out += male_header(3.27, 66.73, 20, True, T, T + 2.5, -1.5, 10.1, rows=2)        # 40-pin header
    return out


def fan_30():
    """30 x 30 x 10 mm axial fan (the common 3010 outline: holes 24 apart, M3; bore and hub as the usual 3010
    drawings, dia 28.5 / 13.5): the frame, the hub with its sticker side up (exhaust), 3 struts, 7 blades. The leads
    are not drawn."""
    H = 10.0
    frame = box((0, 0, 0), (30.0, 30.0, H), 1.5) - cyl(15, 15, -0.1, 14.25, H + 0.2)
    for x in (3.0, 27.0):
        for y in (3.0, 27.0):
            frame -= cyl(x, y, -0.1, 1.6, H + 0.2)
            frame -= box((x - 2.6, y - 2.6, 1.8), (x + 2.6, y + 2.6, H - 1.8)) - cyl(x, y, 0, 2.6, H)  # flange pockets
    out = [(frame, BLACK)]
    out.append((cyl(15, 15, 0.5, 6.75, H - 0.55), BLACK))                            # hub (motor)
    out.append((cyl(15, 15, H - 0.05, 5.5, 0.05), "#e0e0e0"))                       # its label
    for k in range(3):                                                              # struts (exhaust side)
        a = math.radians(30 + 120 * k)
        out.append((Pos(15 + 10.4 * math.cos(a), 15 + 10.4 * math.sin(a), H - 1.2) * Rot(0, 0, math.degrees(a)) *
                    Box(7.6, 1.2, 1.2, align=(Align.CENTER, Align.CENTER, Align.MIN)), BLACK))
    for k in range(7):                                                              # blades
        a = 360.0 * k / 7
        out.append((Pos(15, 15, 4.6) * Rot(0, 0, a) * Pos(10.1, 0, 0) * Rot(32, 0, 0) *
                    Box(6.8, 6.2, 0.7, align=(Align.CENTER, Align.CENTER, Align.CENTER)), "#2a2a2d"))
    return out


ALU = "#c3c7cc"                                         # natural anodised aluminium


def rpi5_active_cooler():
    """Raspberry Pi Active Cooler (mechanical drawing "Active Cooler for Raspberry Pi 5", RP-008187-DS-1): 63.5 x 42.5,
    13.7 from the spring caps to the pin tips, on the Raspberry Pi 5's frame (its two 3.1 mm cooler holes, (3.5, 9.5)
    and (61.5, 46.5) on the Pi 5's STEP, under the push pins). The aluminium base with the corner cut clear of the camera
    connectors, a 6 x 9 grid of cross-cut fins, the 30 x 30 blower (intake ring, hub, blades, 3 screws), the two
    spring-loaded push pins, the 4-wire lead down into the FAN connector (J17, top entry, (65.3..68.2, 49..55)). Read off the drawing at
    1:1 (+-0.3); ASSUMED: the base's seat 4.05 above the PCB bottom (on the SoC's 0.4 mm thermal pad), the pin tips through
    the PCB (the drawing's 13.7 ends 0.85 above its bottom), the lead's route."""
    zb, T = 4.05, 1.5                                   # base underside, base thickness
    zt, ztop = 13.4, 14.5                               # fin / fan top, spring-cap top (the catalogue's 14.5)
    outline = [(7.0, 49.25), (63.0, 49.25), (64.1, 48.15), (64.1, 18.6), (62.6, 17.1), (44.8, 17.1), (36.4, 9.0),
               (7.0, 9.0), (4.6, 6.75), (1.6, 6.75), (0.75, 7.6), (0.75, 12.3), (7.0, 18.4)]
    base = Pos(0, 0, zb) * bd.extrude(bd.Polygon(*outline, align=None), T)
    pins = [(3.5, 9.5), (61.5, 46.5)]
    for x, y in pins:
        base -= cyl(x, y, zb - 0.1, 1.3, T + 0.2)
    out = [(base, ALU)]
    for i in range(6):                                  # cross-cut fins: 6 columns along x, 9 rows along y
        x0 = 7.4 + i * 3.43
        for j in range(9):
            y0 = 9.06 + j * 4.67
            out.append((box((x0, y0, zb + T), (x0 + 1.95, min(y0 + 2.6, 49.25), zt)), ALU))
    fx0, fy0, fx1, fy1 = 27.5, 17.1, 57.5, 47.1        # the blower
    cx, cy, rin = 41.8, 33.8, 10.6
    hous = box((fx0, fy0, zb + T), (fx1, fy1, zt), 1.5) - cyl(cx, cy, zb + T + 0.8, rin, zt)
    for x, y in ((31.4, 45.6), (54.5, 45.6), (54.5, 20.6)):
        hous -= cyl(x, y, zt - 0.6, 1.6, 1.0)
        out.append((cyl(x, y, zt - 0.6, 1.2, 0.5), STEEL))
    out.append((hous, "#1c1d20"))
    out.append((cyl(cx, cy, zb + T + 0.8, 5.2, zt - 0.4 - (zb + T + 0.8)), "#1c1d20"))      # hub
    out.append((cyl(cx, cy, zt - 0.45, 4.0, 0.05), "#d0d2d6"))                              # its label
    for k in range(11):                                                                     # impeller blades
        a = 360.0 * k / 11
        out.append((Pos(cx, cy, zb + T + 0.8) * Rot(0, 0, a) * Pos(7.7, 0, 0) * Rot(0, 0, 25) *
                    Box(4.6, 0.6, zt - 0.7 - (zb + T + 0.8), align=(Align.CENTER, Align.CENTER, Align.MIN)), "#2a2b2f"))
    for x, y in pins:                                   # push pins: barbed shaft through the PCB, spring, hex cap
        out.append((cyl(x, y, -1.4, 1.1, zt - (-1.4)), BLACK))
        out.append((Pos(x, y, -1.4) * bd.Cone(0.9, 1.75, 1.2, align=_CC), BLACK))        # the barb under the PCB
        for k in range(7):                              # the spring's coils (flat rings: a torus meshes to 3500
            z = zb + T + 0.2 + k * 1.15                 #  triangles, a ring to ~100)
            out.append((cyl(x, y, z, 2.4, 0.55) - cyl(x, y, z - 0.1, 1.85, 0.75), STEEL))
        out.append((Pos(x, y, zt) * bd.extrude(bd.RegularPolygon(2.8, 6), ztop - zt), BLACK))
    lead = [(56.5, 47.0, 10.0), (59.0, 49.0, 10.5), (66.75, 51.9, 10.5), (66.75, 51.9, 7.8)]  # the fan lead (4 wires,
    for (x0, y0, z0), (x1, y1, z1) in zip(lead, lead[1:]):                                  #  one bundle)
        d = bd.Vector(x1 - x0, y1 - y0, z1 - z0)
        out.append((bd.Solid.make_cylinder(0.65, d.length, bd.Plane((x0, y0, z0), z_dir=d)), BLACK))
    for p in lead[1:-1]:
        out.append((Pos(*p) * bd.Sphere(0.65), BLACK))
    out.append((box((65.5, 49.7, 5.65), (68.0, 54.3, 7.8), 0.2), BEIGE))                      # JST-SH plug, from above
    return out


def rpi5_heatsink():
    """a stick-on aluminium heatsink on the Raspberry Pi 5's SoC (the catalogue's "heatsink" block, 17 x 17 x 8 on the
    SoC's shield: a generic part, no maker drawing): 2 mm base, 6 fins along x"""
    x0, y0, x1, y1, z0, z1 = 24.6, 14.2, 41.6, 31.2, 3.7, 11.7
    out = [(box((x0, y0, z0), (x1, y1, z0 + 2.0), 0.5), "#2b2d30")]
    for k in range(6):
        y = y0 + 0.4 + k * (y1 - y0 - 1.8) / 5
        out.append((box((x0, y, z0 + 2.0), (x1, y + 1.0, z1), 0.2), "#2b2d30"))
    return out


BUILDERS = {f.__name__: f for f in (picam_v2, rpi_touch_display_2_7, blue_pill, arduino_uno, encoder_alps_ec11e_sw,
                                    gy521_mpu6050, jetson_nano, fan_30, rpi5_active_cooler, rpi5_heatsink)}


def pololu_a4988():
    """Pololu A4988 carrier #1182 (its dimension diagram: 15.24 x 20.32, two 1 x 8 rows of 0.1 in pins 0.5 in apart)
    with the 9 x 9 x 5 stick-on heatsink over the A4988 (5 x 5 QFN-28) on grey thermal tape, the current-limit trimpot,
    the two sense resistors and the ceramic caps; headers soldered pins up, their stubs trimmed 0.6 below. The PCB's
    1.6 and the small parts' places ASSUMED from photos."""
    T = 1.6
    out = [(plate(15.24, 20.32, T, 0.0), FR4_GREEN)]
    for x in (1.27, 13.97):
        out += male_header(x, 1.27, 8, False, T, T + 2.5, -0.6, T + 8.5)
    out.append((chip(7.62, 10.16, T, 5.0, 5.0, 0.9, 0.15), CHIP))
    out.append((chip(7.62, 10.16, T + 0.9, 8.6, 8.6, 0.25, 0.3), "#8d9196"))           # thermal tape
    hs = box((3.12, 5.66, T + 1.15), (12.12, 14.66, T + 2.35), 0.4)                   # heatsink base + 4 x 4 pin fins
    for i in range(4):
        for j in range(4):
            x, y = 3.12 + 0.35 + i * 2.25, 5.66 + 0.35 + j * 2.25
            hs += box((x, y, T + 2.35), (x + 1.55, y + 1.55, T + 6.15))
    out.append((hs, "#2b2d30"))
    pot = chip(7.62, 2.6, T, 3.4, 3.4, 1.4, 0.2) - box((6.02, 2.35, T + 1.0), (9.22, 2.85, T + 1.5))
    out.append((pot, "#1e5bd6"))
    for x in (4.6, 10.64):                                                            # sense resistors (1206)
        out.append((chip(x, 17.6, T, 1.6, 3.2, 0.55, 0.05), CHIP))
    for x, y in ((4.4, 15.0), (10.84, 15.0), (4.4, 4.6), (10.84, 4.6)):
        out.append((chip(x, y, T, 1.6, 0.8, 0.6, 0.05), "#b08a5a"))
    return out


def dc_jack_022b():
    """5.5 x 2.1 mm panel barrel jack, M8 threaded (DC-022B class: 10.3 flange, 7.7 thread, 18 long; the M8 x 0.75
    panel jacks' 10 AF x 2 hex nut): black flange and bushing with the 5.5 bore and the 2.1 centre pin, washer and nut
    for a 2 mm panel, the rear insulator and three solder lugs. Axis +z at (5.15, 5.15), z = 0 the panel's outside
    face. The insulator and lugs ASSUMED from photos."""
    cx = cy = 5.15
    body = cyl(cx, cy, 0.0, 5.15, 2.0)
    try:
        body = body.fillet(0.5, body.faces().sort_by(bd.Axis.Z)[-1].edges())
    except Exception:
        pass
    bush = cyl(cx, cy, -9.0, 3.85, 9.0)
    for k in range(3, 12):                                                            # the M8 x 0.75 thread, behind the nut
        bush -= cyl(cx, cy, -0.75 * k - 0.2, 3.95, 0.25) - cyl(cx, cy, -0.75 * k - 0.2, 3.6, 0.25)
    shell = (body + bush) - cyl(cx, cy, -9.1, 2.75, 11.2)
    out = [(shell, BLACK), (cyl(cx, cy, -9.0, 1.05, 8.0), TIN)]                      # the centre pin
    out.append((cyl(cx, cy, -2.5, 5.5, 0.5) - cyl(cx, cy, -2.6, 4.05, 0.7), NICKEL))  # washer
    nut = Pos(cx, cy, -4.5) * bd.extrude(bd.RegularPolygon(5.0 / math.cos(math.pi / 6), 6), 2.0)
    nut -= cyl(cx, cy, -4.6, 3.9, 2.2)
    try:
        nut = nut.chamfer(0.3, None, nut.edges().filter_by(bd.GeomType.LINE).filter_by(bd.Axis.Z, reverse=True))
    except Exception:
        pass
    out.append((nut, NICKEL))
    out.append((cyl(cx, cy, -12.5, 3.5, 3.5), BLACK))                                 # rear insulator
    for dx in (-2.8, 0.0, 2.8):                                                       # solder lugs (sleeve, pin, switch)
        lug = box((cx + dx - 1.0, cy - 0.2, -17.0), (cx + dx + 1.0, cy + 0.2, -12.5))
        lug -= Pos(cx + dx, cy, -15.8) * Rot(90, 0, 0) * Cylinder(0.6, 1.0)
        out.append((lug, TIN))
    return out


BUILDERS.update({f.__name__: f for f in (pololu_a4988, dc_jack_022b)})


def build(model: str):
    """[(solid, '#rrggbb')] for a drawn part, each piece split to its solids"""
    out = []
    for shp, col in BUILDERS[model]():
        out += [(s, col) for s in shp.solids()]
    return out


def drawn(model: str):
    """the drawn part as a Compound of coloured solids (vendor_parts.read_step's form), cached as BREP + colours"""
    from vendor_parts import CACHE, read_step
    key = hashlib.sha1(Path(__file__).read_bytes()).hexdigest()[:10]
    stem = CACHE / "drawn" / f"{model}-{key}"
    brep, cj = stem.with_suffix(".brep"), stem.with_suffix(".colors.json")
    if not (brep.exists() and cj.exists()):
        got = build(model)
        brep.parent.mkdir(parents=True, exist_ok=True)
        tmp = brep.with_name(brep.name + ".part")
        bd.export_brep(bd.Compound([s for s, _ in got]), str(tmp))
        tmp.replace(brep)
        cj.write_text(json.dumps([list(tuple(bd.Color(c))[:3]) for _, c in got]))
    return read_step(stem.with_suffix(".step"), split_colours=True)
