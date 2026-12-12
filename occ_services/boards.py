"""
Bought electronics as real parts: boards, sensors, power and cooling, with the room each one needs around it.

    from boards import board
    parts["pi"] = Pos(20, 0, 30) * Rot(0, 0, 90) * board("rpi4", cooling="heatsink")

Place a board only by multiplying it by a Location (Pos / Rot / Location); .rotate() / .translate() lose the
placement the checks read. Every part made by board() is found by its label, so it needs no declaration: it is
counted as PURCHASED, given its catalogue mass, colour and material, and checked for

  - ports: each plug, card slot and button keeps room for the plug and the first bend of its cable, or a finger;
  - views: a camera's field of view, a range sensor's beam and a lidar's scan plane are clear (parts listed in
    "see_through" are windows);
  - RF: nothing conductive (metal, carbon fibre) inside an antenna's keep-out;
  - mounting: a board with holes is held at its holes (a standoff or boss touches the PCB around at least 3 of them);
    one without holes is held somewhere (it rests on something);
  - removal: a part declared with "remove" (a battery) can slide out that way, with only its "retainers" undone;
  - heat: see thermal.py (THERMAL).

Optional per-part settings, BOARDS = {"pi": {...}}:
    "use": ["hdmi0", "gpio"]     optional ports in use (also checked); needed ports are always checked
    "waive": {"microSD": "boots from USB"}   needed ports that are not, with the reason
    "allow": {"usb-c power": ["usb_cable"]}  parts modelled in a port's envelope on purpose (the cable itself)
    "see_through": ["window"]    transparent parts in a view/scan envelope
    "remove": [0, 0, 1], "retainers": ["strap"]    the way it comes out, what is undone first
    "heat_w": 4.0                the sustained heat for this design (the catalogue gives a heavy-load figure)

Geometry: the catalogue is in each board's own frame: x along its length, y across, z up, the PCB's (or body's)
bottom-left corner at the origin. Board outlines, holes and connector positions are from the makers' mechanical
drawings; "verified": True entries were checked against a vendor or FreeCAD-library STEP (CC-BY 3.0), the rest are
datasheet values from memory and say so in the report. Connector bodies are boxes: the checks need where they are and
how far they stick out, not their detail.
"""

from __future__ import annotations

import math
import re
from typing import Dict, List, Optional, Tuple

import build123d as bd

_P = Tuple[float, float, float]


def _plug(name, at, d_, d, length, needed=False, why=""):
    return {"name": name, "kind": "plug", "at": at, "dir": d_, "d": d, "length": length, "needed": needed, "why": why}


def _box(name, lo, hi, needed=False, kind="box", why="", max_blocked=None):
    e = {"name": name, "kind": kind, "min": lo, "max": hi, "needed": needed, "why": why}
    if max_blocked is not None:
        e["max_blocked"] = max_blocked
    return e


def _view(name, at, d_, half_deg, rng, aperture=1.0, needed=True):
    return {"name": name, "kind": "view", "at": at, "dir": d_, "half_deg": half_deg, "range": rng,
            "aperture": aperture, "needed": needed}


X_, NX, Y_, NY, Z_ = (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1)

# heat_w: sustained heavy-load dissipation (W). theta: hot-spot rise over the air around it, K per W, by cooling.
CATALOG: Dict[str, Dict] = {
    "rpi4": {
        "title": "Raspberry Pi 4 Model B", "verified": True,
        "source": "RPi 4B mechanical drawing; positions checked against the FreeCAD-library STEP",
        "pcb": (85.0, 56.0, 1.6), "corner_r": 3.0, "hole_d": 2.75, "screw": "M2.5", "mount": "holes",
        "holes": [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)],
        "blocks": [("usb-c", (6.7, -1.2, 1.6), (15.7, 6.7, 4.8)), ("hdmi0", (22.2, -1.5, 1.6), (29.8, 6.5, 5.0)),
                   ("hdmi1", (35.7, -1.5, 1.6), (43.3, 6.5, 5.0)), ("audio", (50.5, -2.5, 1.6), (57.5, 12.5, 7.6)),
                   ("usb2", (70.5, 1.3, 1.6), (88.4, 16.7, 17.2)), ("usb3", (70.5, 19.3, 1.6), (88.4, 34.7, 17.2)),
                   ("ethernet", (66.6, 37.7, 1.6), (88.2, 53.8, 15.3)), ("gpio", (7.1, 50.0, 1.6), (57.9, 55.0, 11.7)),
                   ("soc", (21.9, 25.3, 1.6), (36.5, 39.9, 3.9)), ("ram", (39.8, 25.2, 1.6), (49.9, 39.7, 2.4)),
                   ("csi", (45.0, 1.2, 1.6), (48.0, 21.8, 7.1)),
                   ("gpio pins", (7.1, 50.0, -2.0), (57.9, 55.0, 0.0)), ("io pins", (66.6, 1.3, -2.0), (86.0, 53.8, 0.0)),
                   ("microSD", (-2.5, 22.5, -1.2), (11.5, 33.5, -0.1))],
        "ports": [_plug("usb-c power", (11.2, -1.2, 3.2), NY, 12, 40, True, "power in"),
                  _plug("hdmi0", (26.0, -1.5, 3.3), NY, 12, 35), _plug("hdmi1", (39.5, -1.5, 3.3), NY, 12, 35),
                  _plug("audio", (54.0, -2.5, 4.6), NY, 8, 30),
                  _plug("usb2", (88.4, 9.0, 9.4), X_, 18, 40), _plug("usb3", (88.4, 27.0, 9.4), X_, 18, 40),
                  _plug("ethernet", (88.2, 45.75, 8.4), X_, 16, 45),
                  _box("gpio", (6.5, 49.0, 11.8), (58.5, 56.5, 27.0), why="Dupont housings and wires"),
                  _box("camera ribbon", (44.0, 1.0, 7.2), (49.0, 22.0, 15.0), why="CSI ribbon and its bend"),
                  {**_plug("microSD", (-2.5, 28.0, -0.65), NX, 12, 15, True, "swap the card"), "kind": "reach"}],
        "cooling": {"heatsink": [("heatsink", (22.4, 25.8, 3.9), (36.0, 39.4, 11.9))],
                    "fan": [("fan cooler", (14.0, 17.4, 3.9), (44.0, 47.4, 18.0))]},
        "heat_w": 5.5, "t_max_c": 80, "theta": {"bare": 9.0, "heatsink": 6.0, "fan": 3.0}, "mass_g": 46,
        "color": "#2e7d32", "elec": {"kind": "load", "v_in": [4.75, 5.25], "A": 1.3},
        "step": "Computing/SingleBoardComputers/Raspberry/Raspberry Pi 4B/Raspberry Pi 4B.step",
        "step_rot": (90.0, 0.0, 0.0), "step_offset": (0.0, 0.0, 1.7),   # (modelled PCB-up along its +y)
    },
    "rpi5": {
        "title": "Raspberry Pi 5", "verified": True,
        "source": "Raspberry Pi 5 mechanical drawing and official STEP (datasheets.raspberrypi.com, MIT licence)",
        "maker_step": True, "step_offset": (0.0, 0.0, 0.0),   # (the official STEP: its PCB in this entry's frame already)
        "pcb": (85.0, 56.0, 1.3), "corner_r": 3.0, "hole_d": 2.7, "screw": "M2.5", "mount": "holes",
        "holes": [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)],
        "blocks": [("usb-c", (7.0, -0.3, 1.3), (15.3, 6.2, 4.3)), ("hdmi0", (22.0, -1.0, 1.3), (29.6, 6.5, 4.5)),
                   ("hdmi1", (35.4, -1.0, 1.3), (43.0, 6.5, 4.5)),
                   ("ethernet", (66.6, 2.5, 1.3), (87.9, 18.0, 14.5)), ("usb3", (70.5, 21.8, 1.3), (88.0, 36.3, 17.5)),
                   ("usb2", (70.3, 39.7, 1.3), (87.8, 54.2, 17.4)), ("gpio", (7.1, 50.0, 1.3), (57.9, 55.0, 9.9)),
                   ("soc", (24.6, 14.2, 1.3), (41.6, 31.2, 3.7)), ("ram", (25.9, 34.2, 1.3), (40.4, 44.2, 2.3)),
                   ("rp1", (52.5, 29.1, 1.3), (64.5, 41.1, 2.5)),
                   ("mipi0", (47.9, 0.5, 1.3), (50.2, 16.5, 5.3)), ("mipi1", (54.1, 0.5, 1.3), (56.4, 16.5, 5.3)),
                   ("pcie fpc", (1.9, 23.5, 1.3), (4.2, 36.5, 5.3)),
                   ("io pins", (66.4, 2.3, -0.7), (88.1, 54.2, 0.0)), ("microSD", (-0.5, 22.1, -1.4), (13.7, 34.1, 0.0))],
        "ports": [_plug("usb-c power", (11.15, -0.3, 2.8), NY, 12, 40, True, "power in (5 V 5 A)"),
                  _plug("hdmi0", (25.8, -1.0, 2.9), NY, 12, 35), _plug("hdmi1", (39.2, -1.0, 2.9), NY, 12, 35),
                  _plug("ethernet", (87.9, 10.25, 8.0), X_, 16, 45), _plug("usb3", (88.0, 29.05, 9.4), X_, 18, 40),
                  _plug("usb2", (87.8, 46.95, 9.4), X_, 18, 40),
                  _box("gpio", (6.5, 49.0, 10.0), (58.5, 56.5, 26.0), why="Dupont housings and wires"),
                  _box("camera ribbon", (47.4, 0.5, 5.4), (50.7, 17.0, 14.0), why="MIPI ribbon and its bend"),
                  _box("pcie ribbon", (1.4, 23.0, 5.4), (4.7, 37.0, 14.0), why="PCIe FFC to an M.2 HAT"),
                  {**_plug("microSD", (-0.5, 28.1, -0.7), NX, 12, 15, True, "swap the card"), "kind": "reach"}],
        # status LED and power button (the official STEP, matching the mechanical drawing's 13.3 / 18.4 from the
        # y = 0 edge): (name, the lens / plunger face centre, the way it faces); both at the x = 0 edge, side-firing
        "leds": [("pwr/act", (0.16, 13.3, 1.84), NX)],      # one bi-colour LED (red power, green activity), 1.0 x 3.2
        "buttons": [("power", (-0.45, 18.4, 3.04), NX)],    # side-pushed tact switch, its plunger 0.45 past the edge
        "cooling": {"heatsink": [("heatsink", (24.6, 14.2, 3.7), (41.6, 31.2, 11.7))],
                    "fan": [("active cooler", (7.0, 17.1, 3.7), (64.1, 49.25, 14.5)),
                            ("active cooler", (7.0, 9.0, 3.7), (44.8, 17.1, 14.5)),
                            ("active cooler pin", (0.75, 6.75, 3.7), (7.0, 12.3, 14.5)),
                            ("active cooler lead", (55.8, 46.3, 5.6), (68.2, 54.4, 11.2))]},
        "drawn_cooling": {"fan": "rpi5_active_cooler", "heatsink": "rpi5_heatsink"},
        "cooling_note": "the Active Cooler is drawn to its mechanical drawing (RP-008187); it is kept clear of the "
                        "two camera FPC connectors, which take their ribbons with the cooler fitted",
        "heat_w": 9.0, "t_max_c": 85, "theta": {"bare": 7.5, "heatsink": 5.0, "fan": 2.5}, "mass_g": 47,
        "color": "#2e7d32", "elec": {"kind": "load", "v_in": [4.75, 5.25], "A": 2.0},
    },
    "jetson_nano": {
        "title": "NVIDIA Jetson Nano developer kit (B01)", "verified": False,
        "source": "the P3449 carrier drawing, from memory (100 x 80, holes 86 x 58; the P3448 module 69.6 x 45 per "
                  "NVIDIA's module datasheet); NVIDIA's STEP needs a developer login",
        "pcb": (100.0, 80.0, 1.6), "corner_r": 2.0, "hole_d": 3.0, "screw": "M2.5", "mount": "holes",
        "holes": [(7.0, 5.0), (93.0, 5.0), (7.0, 63.0), (93.0, 63.0)],
        "blocks": [("dc jack", (2.0, -1.0, 1.6), (11.0, 13.0, 12.6)), ("hdmi", (14.0, -1.0, 1.6), (29.0, 11.0, 7.6)),
                   ("dp", (31.0, -1.0, 1.6), (48.0, 11.0, 7.6)), ("usb3 a", (50.0, -1.0, 1.6), (65.0, 17.0, 17.2)),
                   ("usb3 b", (67.0, -1.0, 1.6), (82.0, 17.0, 17.2)), ("ethernet", (84.0, -1.0, 1.6), (100.0, 21.0, 15.3)),
                   ("module + heatsink", (20.0, 30.0, 1.6), (80.0, 77.0, 30.0)),
                   ("module", (15.2, 31.0, 6.6), (84.8, 76.0, 7.6)), ("so-dimm", (16.0, 69.0, 1.6), (84.0, 77.0, 6.6)),
                   ("gpio", (2.0, 65.4, 1.6), (53.0, 70.6, 10.1)), ("gpio pins", (2.0, 65.4, -1.5), (53.0, 70.6, 0.0)),
                   ("io pins", (11.0, 0.0, -2.0), (89.0, 18.0, 0.0))],
        "ports": [_plug("dc jack", (6.5, -1.0, 7.0), NY, 12, 40, True, "5 V 4 A barrel"),
                  _plug("hdmi", (21.5, -1.0, 4.6), NY, 14, 40), _plug("dp", (39.5, -1.0, 4.6), NY, 14, 40),
                  _plug("usb3 a", (57.5, -1.0, 9.4), NY, 18, 40), _plug("usb3 b", (74.5, -1.0, 9.4), NY, 18, 40),
                  _plug("ethernet", (92.0, -1.0, 8.4), NY, 16, 45),
                  _box("heatsink air", (20.0, 30.0, 30.0), (80.0, 77.0, 45.0), True, kind="air",
                       why="air over the fins", max_blocked=0.4),
                  _box("gpio", (1.5, 65.0, 10.2), (53.5, 72.5, 26.0), why="Dupont housings and wires")],
        "cooling": {"heatsink": [], "fan": [("40 mm fan", (30.0, 33.5, 30.0), (70.0, 73.5, 40.0))]},
        "default_cooling": "heatsink",
        "heat_w": 10.0, "t_max_c": 97, "theta": {"heatsink": 3.5, "fan": 1.8}, "mass_g": 250,
        "color": "#1b5e20", "elec": {"kind": "load", "v_in": [4.75, 5.25], "A": 2.0}, "drawn": True,
    },
    "arduino_uno": {
        "title": "Arduino Uno R3", "verified": True, "source": "Arduino Uno Rev3 board files and shield drawing (docs.arduino.cc: "
                  "hole grid in 0.05 in, headers at y 0.1 / 2.0 in, the 0.16 in gap); chip places from photos",
        "pcb": (68.6, 53.3, 1.6), "corner_r": 0.5, "hole_d": 3.2, "screw": "M3", "mount": "holes",
        "holes": [(13.97, 2.54), (15.24, 50.8), (66.04, 7.62), (66.04, 35.56)],
        "blocks": [("usb-b", (-6.2, 31.8, 1.6), (10.0, 43.8, 12.5)), ("dc jack", (-1.8, 3.3, 1.6), (12.4, 12.3, 12.6)),
                   ("header d", (17.5, 49.5, 1.6), (64.8, 52.1, 10.1)), ("header a", (26.6, 1.2, 1.6), (62.3, 3.9, 10.1)),
                   ("atmega", (30.5, 13.5, 1.6), (66.0, 22.5, 8.2)), ("icsp", (61.4, 23.2, 1.6), (66.5, 30.9, 10.1)),
                   ("pins d", (17.5, 48.3, -2.0), (65.5, 53.0, 0.0)), ("pins a", (27.9, 0.3, -2.0), (63.4, 5.0, 0.0))],
        "ports": [_plug("usb-b", (-6.2, 37.8, 7.0), NX, 14, 40, True, "programming and 5 V"),
                  _plug("dc jack", (-1.8, 7.8, 7.6), NX, 12, 35),
                  _box("headers", (17.0, 46.5, 10.2), (66.0, 54.5, 25.0), why="shield or jumper wires"),
                  _box("headers a", (27.5, 0.0, 10.2), (66.5, 6.0, 25.0), why="jumper wires")],
        "heat_w": 0.3, "t_max_c": 85, "theta": {"bare": 30.0}, "mass_g": 25,
        "color": "#00838f", "elec": {"kind": "load", "v_in": [7.0, 12.0], "A": 0.05}, "drawn": True,
    },
    "arduino_nano": {
        "title": "Arduino Nano (headers down)", "verified": True, "source": "Arduino Nano drawing; FreeCAD-library STEP",
        "pcb": (18.0, 43.2, 1.6), "corner_r": 0.5, "hole_d": 1.7, "screw": "M1.6", "mount": "holes",
        "holes": [(1.27, 1.27), (16.73, 1.27), (1.27, 41.93), (16.73, 41.93)],
        "blocks": [("mini-usb", (5.2, 38.0, 1.6), (12.8, 44.7, 5.6)), ("mcu", (4.0, 22.3, 1.6), (13.8, 32.2, 2.8)),
                   ("pins", (0.3, 4.0, -8.5), (2.3, 39.2, 0.0)), ("pins 2", (15.7, 4.0, -8.5), (17.7, 39.2, 0.0))],
        "ports": [_plug("mini-usb", (9.0, 44.7, 3.6), Y_, 12, 35, True, "programming and power")],
        "heat_w": 0.2, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 7,
        "color": "#1565c0", "elec": {"kind": "load", "v_in": [7.0, 12.0], "A": 0.03},
        "step": "Computing/SingleBoardComputers/Arduino/Arduino Nano Rev3/Nano-Rev3_0.step",
        # (one fused solid, no colours; its PCB is 44.6 x 18, the Arduino drawing's 43.18 x 17.78: centred on it)
        "step_rot": (0.0, 0.0, 90.0), "step_offset": (8.89, 21.6, 0.0), "step_tol": 0.75,
    },
    "pico": {
        "title": "Raspberry Pi Pico", "verified": True, "source": "Pico datasheet (holes 11.4 x 47 mm); FreeCAD STEP",
        "pcb": (21.0, 51.0, 1.0), "corner_r": 0.5, "hole_d": 2.1, "screw": "M2", "mount": "holes",
        "holes": [(4.8, 2.0), (16.2, 2.0), (4.8, 49.0), (16.2, 49.0)],
        "blocks": [("micro-usb", (6.5, 45.5, 1.0), (14.5, 52.3, 3.8)), ("rp2040", (7.0, 21.0, 1.0), (14.0, 28.0, 2.0)),
                   ("bootsel", (5.4, 36.9, 1.0), (8.6, 41.1, 3.5))],
        "ports": [_plug("micro-usb", (10.5, 52.3, 2.4), Y_, 12, 35, True, "programming and power"),
                  {**_plug("bootsel", (7.0, 39.0, 3.5), Z_, 10, 15, False, "button"), "kind": "reach"}],
        "heat_w": 0.15, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 3,
        "color": "#2e7d32", "elec": {"kind": "load", "v_in": [1.8, 5.5], "A": 0.03},
        "step": "Computing/SingleBoardComputers/Raspberry/Raspberry Pi Pico/Pico-R3.step",
        # shown as the KiCad model (its colours; CC-BY-SA 4.0 + the KiCad library exception), centred on its outline;
        # both models put BOOTSEL at x 7 (the entry had it at 10.75, from memory)
        "kicad_step": "Module.3dshapes/RaspberryPi_Pico.step", "step_offset": (10.5, 25.5, 0.0),
    },
    "blue_pill": {
        "title": "STM32F103 'Blue Pill'", "verified": False,
        "source": "no maker drawing (clones vary): stm32-base.org/boards/STM32F103C8T6-Blue-Pill (53 x 23, 2.54 headers "
                  "20 + 20, SWD 4); rows 0.6 in apart as a 40-pin DIP (deskthority.net/wiki/Blue_Pill); parts placed "
                  "from photos",
        "pcb": (53.0, 22.8, 1.6), "corner_r": 0.5, "mount": "headers", "holes": [],
        "blocks": [("micro-usb", (-1.0, 7.5, 1.6), (5.0, 15.1, 4.4)), ("stm32", (19.0, 7.0, 1.6), (28.0, 16.0, 3.2)),
                   ("crystal", (7.3, 9.1, 1.6), (18.3, 13.7, 5.2)), ("boot jumpers", (38.7, 7.7, 1.6), (44.8, 15.4, 10.1)),
                   ("swd", (50.3, 6.3, 1.6), (52.9, 16.5, 10.1)),
                   ("pins", (1.1, 2.51, -8.5), (51.9, 5.05, 0.0)), ("pins 2", (1.1, 17.75, -8.5), (51.9, 20.29, 0.0))],
        "ports": [_plug("micro-usb", (-1.0, 11.3, 3.0), NX, 12, 35, True, "power and DFU")],
        "heat_w": 0.15, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 5,
        "color": "#1565c0", "elec": {"kind": "load", "v_in": [4.5, 5.5], "A": 0.05}, "drawn": True,
    },
    "esp32_devkit": {
        "title": "ESP32 DevKit V1 (DOIT, 30 pin)", "verified": True, "source": "FreeCAD-library STEP",
        "pcb": (51.5, 28.3, 1.6), "corner_r": 0.5, "mount": "headers", "holes": [],
        "blocks": [("micro-usb", (-1.0, 10.4, 1.6), (5.0, 18.0, 4.4)), ("wroom", (25.0, 5.0, 1.6), (51.5, 23.0, 4.7)),
                   ("pins", (6.0, 0.5, -8.5), (45.0, 2.5, 0.0)), ("pins 2", (6.0, 25.8, -8.5), (45.0, 27.8, 0.0))],
        "ports": [_plug("micro-usb", (-1.0, 14.15, 3.0), NX, 12, 35, True, "programming and power"),
                  _box("antenna", (45.0, -10.0, -10.0), (66.5, 38.3, 15.0), True, kind="rf",
                       why="nothing conductive within 15 mm of the antenna")],
        "heat_w": 0.5, "t_max_c": 85, "theta": {"bare": 30.0}, "mass_g": 9,
        "color": "#263238", "elec": {"kind": "load", "v_in": [4.5, 12.0], "A": 0.25},
        "step": "Electronics Parts/Boards/ESP32/ESP32_DOIT_DevKit_v1/ESP32_DOIT_DevKit_V1.step",
        "step_offset": (0.0, 0.0, 0.0),                # the FreeCAD model is in this entry's frame already
        # renders: its STEP has no colours; its solids by volume rank -> (colour, finish), the rest (header pins) gold
        "render_solids": {0: ("#141518", "satin"), 1: ("#141518", "satin"), 2: ("#7d8288", "metal"),
                          3: ("#1b2433", "satin"), 4: ("#18181a", "plastic"), 5: ("#18181a", "plastic"),
                          6: ("#8d9298", "metal"), 7: ("#1c1c1e", "plastic"), 8: ("#8d9298", "metal"),
                          9: ("#8d9298", "metal"), 10: ("#1c1c1e", "plastic"), "rest": ("#d6b25a", "metal")},
    },
    "picam_v2": {
        "title": "Raspberry Pi Camera Module 2", "verified": True,
        "source": "Raspberry Pi Camera Module V2.1 mechanical drawing (RPI-CAM-V2_1, 2015; datasheets.raspberrypi.com/"
                  "camera/camera-module-2-mechanical-drawing.pdf): 25 x 23.862, R2 corners, 4 x 2.2 holes 21 x 12.5, "
                  "lens housing 8.5 x 8.5 5.5 from the FPC edge, optical centre 9.462 from it; the 15-way FPC connector "
                  "on the back at the y = 23.862 edge (it was at y = 0 here before); heights not in the drawing",
        "pcb": (25.0, 23.86, 1.0), "corner_r": 2.0, "hole_d": 2.2, "screw": "M2", "mount": "holes",
        "holes": [(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)],
        "blocks": [("lens", (8.25, 9.86, 1.0), (16.75, 18.36, 5.2)), ("fpc", (2.1, 18.36, -2.5), (22.9, 23.86, 0.0)),
                   ("sensor flex", (8.8, 2.6, 1.0), (18.8, 9.86, 2.2))],
        "ports": [_view("view", (12.5, 14.4, 5.2), Z_, 31.0, 60.0, 2.0),
                  _box("ribbon", (4.0, 23.86, -3.0), (21.0, 35.86, 3.0), True, why="ribbon and its bend")],
        "drawn": True,
        "heat_w": 0.25, "t_max_c": 70, "theta": {"bare": 40.0}, "mass_g": 3,
        "color": "#2e7d32", "elec": {"kind": "load", "v_in": [3.3, 3.6], "A": 0.25},
    },
    "ov9281_m12": {
        "title": "Arducam OV9281 1 MP global-shutter mono camera, M12 lens (Pi camera form factor)", "verified": False,
        "source": "Arducam OV9281 Pi-camera board (25 x 24 mm, holes 21 x 12.5 as the Camera Module 2), M12 holder and a "
                  "2.8 mm lens (~70 x 46 deg on the 1/4 in sensor); holder and lens sizes from memory",
        "pcb": (25.0, 24.0, 1.0), "corner_r": 1.0, "hole_d": 2.2, "screw": "M2", "mount": "holes",
        "holes": [(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)],
        "blocks": [("lens holder", (5.5, 7.5, 1.0), (19.5, 21.5, 10.0)), ("fpc", (4.5, 0.0, -2.5), (20.5, 5.5, 0.0))],
        "cyls": [("lens", (12.5, 14.5, 10.0), 7.0, 8.0)],
        # the view checked as a cone of the vertical half-angle (23 deg); the image's wider sides are not
        "ports": [_view("view", (12.5, 14.5, 18.0), Z_, 23.0, 60.0, 5.0),
                  _box("ribbon", (4.0, -12.0, -3.0), (21.0, 0.0, 3.0), True, why="ribbon and its bend")],
        "heat_w": 0.2, "t_max_c": 70, "theta": {"bare": 40.0}, "mass_g": 8,
        "color": "#1b5e20", "elec": {"kind": "load", "v_in": [3.2, 3.5], "A": 0.12},
    },
    "hc_sr04": {
        "title": "HC-SR04 ultrasonic range sensor", "verified": True, "source": "FreeCAD-library STEP",
        "pcb": (45.0, 20.0, 1.6), "corner_r": 0.5, "hole_d": 2.0, "screw": "M1.6", "mount": "holes",
        "holes": [(1.0, 1.5), (44.0, 1.5), (1.0, 18.5), (44.0, 18.5)],
        "cyls": [("transducer t", (9.5, 10.0, 1.6), 8.0, 12.0), ("transducer r", (35.5, 10.0, 1.6), 8.0, 12.0)],
        "blocks": [("pins", (17.0, -6.0, 0.0), (28.0, 1.0, 2.5))],
        "ports": [_view("beam", (22.5, 10.0, 13.6), Z_, 15.0, 120.0, 22.0),
                  _box("pins", (16.0, -18.0, -2.0), (29.0, -6.0, 4.5), True, why="Dupont plugs on the 4 pins")],
        "heat_w": 0.08, "t_max_c": 70, "theta": {"bare": 40.0}, "mass_g": 9,
        "color": "#1565c0", "elec": {"kind": "load", "v_in": [4.5, 5.5], "A": 0.015},
        "step": "Sensors/Ultrasonic Sensors/HC-SR04.step",
        # (its PCB is 45 x 21 x 2: centred on the transducers, which are where this entry has them)
        "step_offset": (22.5, 10.0, 0.0), "step_tol": 0.5,
    },
    "tf_luna": {
        "title": "Benewake TF-Luna lidar range sensor", "verified": False, "source": "TF-Luna datasheet (from memory)",
        "body": (35.0, 21.25, 13.5), "mount": "bracket", "holes": [],
        "ports": [_view("beam", (17.5, 10.6, 13.5), Z_, 1.0, 300.0, 8.0),
                  _plug("cable", (0.0, 10.6, 6.0), NX, 8, 25, True, "JST GH cable")],
        "heat_w": 0.35, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 5,       # rated -10..60 C ambient
        "color": "#212121", "elec": {"kind": "load", "v_in": [3.7, 5.2], "A": 0.07},
    },
    "rplidar_a1": {
        "title": "Slamtec RPLIDAR A1", "verified": False,
        "source": "slamtec.com A1 spec (96.8 x 70.3 x 55 mm, head 70 mm, 170 g); mounting holes and scan height approximate",
        "pcb": (96.8, 70.3, 3.0), "corner_r": 4.0, "hole_d": 2.7, "screw": "M2.5", "mount": "holes",
        "holes": [(9.9, 14.3), (60.4, 14.3), (9.9, 56.0), (60.4, 56.0)],
        "cyls": [("head", (35.15, 35.15, 3.0), 35.0, 52.0)],            # 55 mm overall (official spec)
        "blocks": [("motor", (72.0, 22.0, 3.0), (96.8, 48.0, 28.0))], "form": lambda c, k: _form_rplidar(c, k),
        "ports": [{"name": "scan plane", "kind": "scan", "at": (35.15, 35.15, 44.0), "r_in": 36.0, "range": 400.0,
                   "band": 6.0, "needed": True, "max_blocked_deg": 30.0},
                  _plug("cable", (96.8, 35.0, 8.0), X_, 10, 30, True, "USB adapter cable")],
        "heat_w": 2.5, "t_max_c": 40, "theta": {"bare": 0.0}, "mass_g": 170,      # rated 0-40 C ambient
        "color": "#212121", "elec": {"kind": "load", "v_in": [4.9, 5.5], "A": 0.5},
    },
    "lipo_2s_5000": {
        "title": "2S 5000 mAh hardcase LiPo (1/10 RC)", "verified": False, "source": "common 1/10 hardcase size",
        "body": (138.0, 47.0, 25.0), "mount": "strap", "holes": [], "form": lambda c, k: _form_hardcase(c, k),
        "ports": [_plug("leads", (0.0, 23.5, 12.5), NX, 16, 45, True, "main lead and balance lead")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 270,
        "color": "#37474f",
        "elec": {"kind": "battery", "cells": 2, "chem": "lipo", "capacity_mAh": 5000, "c_cont": 50, "c_burst": 100},
    },
    "lipo_2s_850": {
        "title": "2S 850 mAh 25C LiPo (soft pack, JST-XH balance + XT30 lead)", "verified": False,
        "source": "common 2S 850 size (56 x 30 x 15, ~52 g); check the pack you buy",
        "body": (56.0, 30.0, 15.0), "mount": "strap", "holes": [],
        "ports": [_plug("leads", (0.0, 15.0, 7.5), NX, 10, 15, True,
                        "main lead (XT30) and balance lead: soft silicone wires, bendable ~15 mm from the pack")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 52,
        "color": "#37474f",
        "elec": {"kind": "battery", "cells": 2, "chem": "lipo", "capacity_mAh": 850, "c_cont": 25, "c_burst": 50},
    },
    "npf550": {
        "title": "NP-F550 7.2 V 2600 mAh Li-ion camera pack (2S)", "verified": False,
        "source": "the common NP-F550 case: 70.6 x 38.2 x 20.5 mm, ~110 g; check the pack you buy",
        "body": (70.6, 38.2, 20.5), "mount": "slide", "holes": [],
        "ports": [_plug("terminals", (0.0, 19.1, 10.25), NX, 12, 10, False,
                        "the two contacts on the slide face: a NP-F dummy plate / sled takes them")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 110,
        "color": "#26292c",
        "elec": {"kind": "battery", "cells": 2, "chem": "li-ion", "capacity_mAh": 2600, "c_cont": 2, "c_burst": 3},
    },
    "reg_pololu_d24v22f5": {
        "title": "Pololu D24V22F5 5 V 2.5 A step-down regulator", "verified": False,
        "source": "Pololu #2858 product page values from memory: 17.8 x 17.8 x 8 mm, pads along one edge",
        "pcb": (17.8, 17.8, 1.0), "corner_r": 0.4, "mount": "tape", "holes": [],
        # drawn inside the old 17.8 x 17.8 x 8 envelope (its checks unchanged): the shielded inductor (the tall part),
        # the converter IC, two ceramic capacitors, the pad row along x = 0 (ASSUMED layout, from the product photo)
        "blocks": [("inductor", (7.4, 4.6, 1.0), (15.4, 12.6, 8.0)), ("ic", (2.6, 11.4, 1.0), (5.6, 14.4, 1.9)),
                   ("cap in", (2.4, 4.0, 1.0), (5.6, 5.6, 2.6)), ("cap out", (2.4, 7.0, 1.0), (5.6, 8.6, 2.6)),
                   ("pads", (0.4, 1.2, 1.0), (1.6, 16.6, 1.05))],
        "ports": [_box("wires", (-6.0, 0.0, 0.0), (0.0, 17.8, 4.0), True, why="VIN / GND / VOUT wires leave the pad edge")],
        "heat_w": 0.6, "t_max_c": 125, "theta": {"bare": 30.0}, "mass_g": 2,
        "color": "#1b5e20", "elec": {"kind": "regulator", "v_in": [6.0, 36.0], "v_out": 5.0, "max_A": 2.5, "eff": 0.9},
    },
    "neopixel_jewel_7": {
        "title": "Adafruit NeoPixel Jewel, 7 x 5050 RGBW LEDs (#2226)", "verified": False,
        "source": "Adafruit #2226 product page values from memory: 23 mm round board, LEDs on z+, pads on the back",
        "body": None, "size": (23.0, 23.0, 3.2), "cyls": [("pcb", (11.5, 11.5, 0.0), 11.5, 1.6)],
        "blocks": [("led c", (9.0, 9.0, 1.6), (14.0, 14.0, 3.2))] +
                  [(f"led {k}", (11.5 + 8.0 * math.cos(math.radians(60 * k)) - 2.5, 11.5 + 8.0 * math.sin(math.radians(60 * k)) - 2.5, 1.6),
                    (11.5 + 8.0 * math.cos(math.radians(60 * k)) + 2.5, 11.5 + 8.0 * math.sin(math.radians(60 * k)) + 2.5, 3.2))
                   for k in range(6)],
        "mount": "tape", "holes": [], "ports": [],
        "heat_w": 1.0, "t_max_c": 85, "theta": {"bare": 25.0}, "mass_g": 2,
        "color": "#f5f5f5", "elec": {"kind": "load", "v_in": [4.0, 5.5], "A": 0.42},
    },
    "ws2812b_strip_3": {
        "title": "WS2812B LED strip, 3 x 5050 LEDs cut from a 60 LED/m 10 mm strip (self-adhesive back)", "verified": False,
        "source": "common 60 LED/m 10 mm flexible strip: 16.7 mm pitch, 5 V, ~60 mA per LED at full white; cut "
                  "length 50 mm; pads at one end",
        "body": None, "size": (50.0, 10.0, 1.9), "blocks": [("flex pcb", (0.0, 0.0, 0.0), (50.0, 10.0, 0.3))] +
                  [(f"led {k}", (8.35 + 16.7 * k - 2.5, 2.5, 0.3), (8.35 + 16.7 * k + 2.5, 7.5, 1.9)) for k in range(3)],
        "mount": "tape", "holes": [], "ports": [],
        "heat_w": 0.3, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 1,
        "color": "#f2f2f2", "elec": {"kind": "load", "v_in": [4.0, 5.5], "A": 0.18},
    },
    "ws2812b_strip_2": {
        "title": "WS2812B LED strip, 2 x 5050 LEDs cut from a 60 LED/m 10 mm strip (self-adhesive back)", "verified": False,
        "source": "common 60 LED/m 10 mm flexible strip: 16.7 mm pitch, 5 V, ~60 mA per LED at full white; cut "
                  "length 33.4 mm; pads at one end",
        "body": None, "size": (33.4, 10.0, 1.9), "blocks": [("flex pcb", (0.0, 0.0, 0.0), (33.4, 10.0, 0.3))] +
                  [(f"led {k}", (8.35 + 16.7 * k - 2.5, 2.5, 0.3), (8.35 + 16.7 * k + 2.5, 7.5, 1.9)) for k in range(2)],
        "mount": "tape", "holes": [], "ports": [],
        "heat_w": 0.2, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 1,
        "color": "#f2f2f2", "elec": {"kind": "load", "v_in": [4.0, 5.5], "A": 0.12},
    },
    "lipo_2s_450": {
        "title": "2S 450 mAh 25C LiPo (soft pack, JST-PH / JST-XH leads)", "verified": False,
        "source": "common 2S 450 size (58 x 30 x 10, ~28 g); check the pack you buy",
        "body": (58.0, 30.0, 10.0), "mount": "strap", "holes": [],
        "ports": [_plug("leads", (0.0, 15.0, 5.0), NX, 8, 15, True,
                        "main and balance leads: soft silicone wires, bendable ~15 mm from the pack")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 28,
        "color": "#37474f",
        "elec": {"kind": "battery", "cells": 2, "chem": "lipo", "capacity_mAh": 450, "c_cont": 25, "c_burst": 50},
    },
    "lipo_3s_2200": {
        "title": "3S 2200 mAh 25C LiPo (soft pack, XT30 lead)", "verified": False,
        "source": "common 3S 2200 size (106 x 34 x 24, ~180 g); check the pack you buy",
        "body": (106.0, 34.0, 24.0), "mount": "strap", "holes": [],
        "ports": [_plug("leads", (0.0, 17.0, 12.0), NX, 12, 15, True,
                        "main lead (XT30) and balance lead: soft silicone wires, bendable ~15 mm from the pack")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 180,
        "color": "#37474f",
        "elec": {"kind": "battery", "cells": 3, "chem": "lipo", "capacity_mAh": 2200, "c_cont": 25, "c_burst": 50},
    },
    "lipo_4s_1500": {
        "title": "4S 1500 mAh 75C LiPo (soft pack, XT60 lead)", "verified": False,
        "source": "common 4S 1500 size (75 x 35 x 34, ~175 g; CNHL / Tattu 4S 1500-1550 class); check the pack you buy",
        "body": (75.0, 35.0, 34.0), "mount": "strap", "holes": [],
        "ports": [_plug("leads", (0.0, 17.5, 17.0), NX, 14, 15, True,
                        "main lead (XT60, 14 AWG) and balance lead: soft silicone wires, bendable ~15 mm from the pack")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 175,
        "color": "#37474f",
        "elec": {"kind": "battery", "cells": 4, "chem": "lipo", "capacity_mAh": 1500, "c_cont": 75, "c_burst": 150},
    },
    "lipo_6s_3000": {
        "title": "6S 3000 mAh 45C LiPo (hard-case-free soft pack, XT60 lead)", "verified": False,
        "source": "common 6S 3000 size (138 x 43 x 46, ~470 g); check the pack you buy",
        "body": (138.0, 43.0, 46.0), "mount": "strap", "holes": [],
        "ports": [_plug("leads", (0.0, 21.5, 23.0), NX, 14, 15, True,
                        "main lead (XT60, 12 AWG) and balance lead: soft silicone wires, bendable ~15 mm from the pack")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 470,
        "color": "#37474f",
        "elec": {"kind": "battery", "cells": 6, "chem": "lipo", "capacity_mAh": 3000, "c_cont": 45, "c_burst": 90},
    },
    "kobalt_24v_4ah": {
        "title": "Kobalt 24V MAX 4.0 Ah drill battery (6S Li-ion, 21.6 V nominal, 25.2 V full, built-in BMS)",
        "verified": False,
        "source": "ASSUMED envelope: 125 slide x 80 wide x 85 tall (63 cell block + 22 rail stem), ~680 g; Kobalt "
                  "24V MAX packs are the 20V class pack plus one cell (6S); measure the pack you buy",
        "body": (125.0, 80.0, 63.0), "mount": "rail",
        "blocks": [("rail stem", (6.0, 14.0, 63.0), (125.0, 66.0, 85.0)),
                   ("latch button", (0.0, 25.0, 63.0), (6.0, 55.0, 76.0))],
        "holes": [],
        "ports": [_plug("terminals", (125.0, 40.0, 76.0), X_, 30, 15, True, "slide-in contacts at the rail's front end")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 680,
        "color": "#26292d",
        "elec": {"kind": "battery", "cells": 6, "chem": "liion", "capacity_mAh": 4000, "c_cont": 10, "c_burst": 15},
    },
    "esc_1_10_bl": {
        "title": "1/10 sensorless brushless ESC with fan (60 A class)", "verified": False, "source": "generic",
        "body": (46.0, 36.0, 31.0), "mount": "tape", "holes": [], "form": lambda c, k: _form_esc_fan(c, k),
        "ports": [_plug("motor leads", (0.0, 18.0, 10.0), NX, 14, 35, True, "three phase leads"),
                  _plug("battery leads", (46.0, 18.0, 10.0), X_, 14, 35, True, "battery leads"),
                  _box("fan intake", (8.0, 3.0, 31.0), (38.0, 33.0, 39.0), True, kind="air",
                       why="the built-in fan draws air from above", max_blocked=0.4)],
        "default_cooling": "fan",
        "heat_w": 6.0, "t_max_c": 105, "theta": {"fan": 4.0, "bare": 9.0}, "mass_g": 60,
        "color": "#212121", "elec": {"kind": "esc", "v_in": [5.5, 13.0], "channels": 1, "cont_A": 60, "burst_A": 380},
    },
    "esc_brushed_60a": {
        "title": "1/10 brushed ESC with BEC (Hobbywing QuicRun 1060 class: 60 A, 2-3S, BEC 6 V / 2 A)",
        "verified": False, "source": "ASSUMED envelope 46 x 36 x 31 mm with its heatsink, ~50 g; measure the one you buy",
        "body": (46.0, 36.0, 31.0), "mount": "tape", "holes": [],
        "ports": [_plug("motor leads", (0.0, 18.0, 10.0), NX, 10, 30, True, "two motor leads"),
                  _plug("battery leads", (46.0, 18.0, 10.0), X_, 12, 35, True, "battery leads")],
        "heat_w": 4.0, "t_max_c": 100, "theta": {"bare": 9.0}, "mass_g": 50,
        "color": "#1b5e20", "elec": {"kind": "esc", "v_in": [5.5, 13.0], "channels": 1, "cont_A": 60, "burst_A": 360},
    },
    "ubec_5v5a": {
        "title": "5 V 5 A switching BEC", "verified": False, "source": "generic",
        "body": (45.0, 24.0, 12.0), "body_r": 1.5, "mount": "tape", "holes": [],    # in heat shrink
        "ports": [_plug("input", (0.0, 12.0, 6.0), NX, 8, 25, True), _plug("output", (45.0, 12.0, 6.0), X_, 8, 25, True)],
        "heat_w": 2.0, "t_max_c": 85, "theta": {"bare": 12.0}, "mass_g": 18,
        "color": "#263238", "elec": {"kind": "regulator", "v_in": [6.0, 26.0], "v_out": 5.0, "max_A": 5.0, "eff": 0.89},
    },
    "rx_2g4_4ch": {
        "title": "2.4 GHz 4-channel surface receiver (FlySky FS-R4B / Spektrum SR315 class)", "verified": False,
        "source": "ASSUMED envelope 40 x 22 x 13 mm, servo pins out of the +x end, 8 g; measure the one you buy",
        "body": (40.0, 22.0, 13.0), "body_r": 1.5, "mount": "tape", "holes": [],
        "ports": [_plug("servo header", (40.0, 11.0, 6.5), X_, 10, 30, True,
                        "CH1 steering, CH2 throttle, BAT: bus power")],
        "heat_w": 0.1, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 8,
        "color": "#212121", "elec": {"kind": "load", "v_in": [4.0, 8.4], "A": 0.05},
    },
    "pca9685": {
        "title": "Adafruit 16-channel PWM / servo driver (PCA9685, #815)", "verified": True,
        "source": "Adafruit_CAD_Parts STEP '815 Servo Driver 16 Channel' (MIT)",
        "maker_step": True, "step_offset": (1.91, 6.48, 0.0),
        "pcb": (62.23, 25.4, 1.57), "corner_r": 1.0, "hole_d": 2.5, "screw": "M2.5", "mount": "holes",
        "holes": [(4.43, 3.18), (60.31, 3.18), (4.43, 22.23), (60.31, 22.23)],
        "blocks": [("servo headers", (5.7, 0.1, 1.57), (56.6, 7.8, 9.98)), ("v+ terminal", (27.6, 17.9, 1.57), (34.6, 25.2, 10.09)),
                   ("header pins", (6.6, 1.0, -1.4), (55.6, 6.9, 0.0)), ("terminal pins", (27.6, 17.9, -2.01), (34.6, 25.2, 0.0))],
        "ports": [_box("servo plugs", (5.2, -1.0, 10.0), (57.1, 9.0, 30.0), True, why="16 servo / ESC plugs and their leads"),
                  _box("control in", (-12.0, 6.0, 0.0), (3.5, 19.7, 12.0), True, why="I2C and logic power from the controller"),
                  _box("v+ terminal", (27.0, 25.2, 1.6), (35.2, 37.0, 10.0), True, why="servo power leads into the screw terminal")],
        "heat_w": 0.1, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 9,
        "color": "#1565c0", "elec": {"kind": "load", "v_in": [3.0, 6.0], "A": 0.01},
    },
    # ---- small power / UI parts (dimensions measured from the KiCad 3D library STEP models, CC-BY-SA 4.0 with the
    # KiCad library exception, unless "verified" is False) ----
    "cell_18650": {
        "title": "18650 Li-ion cell, 3.5 Ah class (Samsung 35E / LG MJ1)", "verified": False,
        "source": "IEC 18650 size: 18.4 x 65.2 mm (body standing on z = 0, axis along z)",
        "body": None, "size": (18.4, 18.4, 65.2), "cyls": [("cell", (9.2, 9.2, 0.0), 9.2, 65.2)], "mount": "holder", "holes": [], "ports": [],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 48, "color": "#3a6fb0",
        "elec": {"kind": "battery", "cells": 1, "chem": "liion", "capacity_mAh": 3500, "c_cont": 2.5, "c_burst": 3.0},
    },
    "holder_18650_keystone1042": {
        "title": "Keystone 1042 1 x 18650 holder, PCB pins", "verified": True,
        "source": "KiCad BatteryHolder_Keystone_1042_1x18650.step: 86.4 x 20.66 x 16.2, cradle floor 0.3, "
                  "cell axis at (43.2, 10.33, 9.55)",
        "body": None, "size": (86.4, 20.66, 16.2), "blocks": [("floor", (0.0, 0.0, 0.0), (86.4, 20.66, 0.3)),
                                 ("contact end -x", (0.0, 0.0, 0.0), (10.5, 20.66, 16.2)),
                                 ("contact end +x", (75.9, 0.0, 0.0), (86.4, 20.66, 16.2)),
                                 ("side wall -y", (10.5, 0.0, 0.0), (75.9, 1.0, 6.0)),
                                 ("side wall +y", (10.5, 19.66, 0.0), (75.9, 20.66, 6.0)),
                                 ("pin 1", (13.76, 0.49, -3.53), (17.44, 4.17, 0.0)),
                                 ("pin 2", (68.96, 16.49, -3.53), (72.64, 20.17, 0.0))],
        "cell_axis": (43.2, 10.33, 9.55), "mount": "pins", "holes": [],
        "kicad_step": "Battery.3dshapes/BatteryHolder_Keystone_1042_1x18650.step", "step_offset": (43.2, 10.33, -0.1),
        "ports": [_box("cell out", (10.5, 1.0, 9.55), (75.9, 19.66, 40.0), False,
                       why="service: the cell lifts out upward past its contacts once the enclosure is open")],
        "heat_w": 0.0, "t_max_c": 85, "theta": {"bare": 0.0}, "mass_g": 11, "color": "#1b1b1b",
    },
    "usb_c_gct_usb4105": {
        "title": "GCT USB4105 USB-C receptacle, 16 pin, top mount", "verified": True,
        "source": "KiCad USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal.step: 8.94 x 7.79 x 3.31; "
                  "plug envelope from the USB-C spec (shell 8.34 x 2.56 x 6.65, overmould max 12.35 x 6.5)",
        "body": (8.94, 7.79, 3.31), "blocks": [("shield pegs", (0.3, 1.5, -0.95), (8.64, 3.0, 0.0))],
        "kicad_step": "Connector_USB.3dshapes/USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal.step",
        "step_offset": (4.47, 3.68, 0.0),
        "mount": "pins", "holes": [],
        "ports": [_box("plug shell", (0.3, -6.65, 0.37), (8.64, 0.0, 2.93), True,
                       why="the plug's metal shell goes 6.65 mm in: the opening in front must clear 8.34 x 2.56"),
                  _box("plug overmould", (-1.71, -30.0, -1.6), (10.65, -6.65, 4.9), True,
                       why="the plug body and cable bend stay outside: the outer face must be within 6.65 mm of the "
                           "receptacle's mouth")],
        "heat_w": 0.0, "t_max_c": 85, "theta": {"bare": 0.0}, "mass_g": 1, "color": "#b0b4b8",
        "elec": {"kind": "connector", "cont_A": 3.0, "burst_A": 5.0},
    },
    "jst_xh_2p_vertical": {
        "title": "JST B2B-XH-A 2 pin header, vertical, 2.5 mm pitch (with its XHP-2 plug)", "verified": True,
        "source": "KiCad JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical.step outline 7.4 x 5.75 x 7.0, pins 3.4; the "
                  "shroud wall and plug seat are approximate",
        "body": None, "size": (7.4, 5.75, 7.0), "blocks": [("floor", (0.0, 0.0, 0.0), (7.4, 5.75, 2.5)),
                                 ("wall -y", (0.0, 0.0, 2.5), (7.4, 0.7, 7.0)), ("wall +y", (0.0, 5.05, 2.5), (7.4, 5.75, 7.0)),
                                 ("wall -x", (0.0, 0.7, 2.5), (0.7, 5.05, 7.0)), ("wall +x", (6.7, 0.7, 2.5), (7.4, 5.05, 7.0)),
                                 ("plug", (0.75, 0.75, 2.5), (6.65, 5.0, 10.2)),
                                 ("pins", (2.0, 2.5, -3.4), (5.5, 3.2, 0.0))],
        "kicad_step": "Connector_JST.3dshapes/JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical.step", "step_offset": (2.45, 3.4, 0.0),
        "mount": "pins", "holes": [],
        "ports": [_box("cable exit", (0.75, 0.75, 10.2), (6.65, 5.0, 16.0), True, why="the wires leave the plug upward")],
        "heat_w": 0.0, "t_max_c": 105, "theta": {"bare": 0.0}, "mass_g": 1, "color": "#f2efe4",
        "elec": {"kind": "connector", "type": "JST-XH"},
    },
    "encoder_alps_ec11e_sw": {
        "title": "Alps EC11E rotary encoder with push switch, 20 mm D-shaft (EC11E15244G1 class)", "verified": False,
        "source": "Alps EC11E catalogue (tech.alpsalpine.com, product_catalog_ec_01_ec11e_en.pdf, Drawing No. 2): "
                  "12 across, tabs 12.5 apart, M7 x 0.75 bushing 7 long, dia 6 shaft (4.5 across the flat) to 20 above "
                  "the seating plane, terminals 7.5 / 7 out from the shaft, 0.5 mm push travel; the 6.5 body height "
                  "is not dimensioned there; origin = body corner, seating z 0",
        "body": (12.0, 12.5, 6.5), "cyls": [("bushing", (6.0, 6.25, 6.5), 3.5, 7.0), ("shaft", (6.0, 6.25, 13.5), 3.0, 6.5)],
        "blocks": [("pins", (-1.8, 0.0, -3.5), (13.3, 12.5, 0.0))],
        "cuts": [("shaft flat", (2.5, 7.75, 13.6), (9.5, 10.0, 20.1))], "drawn": True,
        "mount": "pins", "holes": [], "shaft_top": 20.0, "bushing": "M7x0.75", "shaft_flat": 4.5,
        "ports": [_plug("knob reach", (6.0, 6.25, 20.0), Z_, 34, 25, True,
                        "fingers round the knob: turn to dim, press for on / off")],
        "heat_w": 0.0, "t_max_c": 85, "theta": {"bare": 0.0}, "mass_g": 4, "color": "#9aa0a6",
    },
    "cxb1304": {
        "title": "Cree XLamp CXB1304 LED array (9 V class, 6 mm LES, 13.35 mm square ceramic)", "verified": True,
        "source": "Cree LED CLD-DS116 rev 10A (cree-led.com/media/documents/ds-CXB1304.pdf) Mechanical Dimensions: "
                  "13.35 x 13.35 substrate 1.15 thick, LES dia 6.0 inside a dia 7.5 phosphor area read as 0.55 proud "
                  "of the substrate, solder pads 2.6 x 2.6 at the + (top left) and - (bottom right) corners 1.22 in "
                  "from the edges, Tc point 2.86 right of the LES on the top edge; Vf 8.45 V typ (9.5 max) at 400 mA, "
                  "1 A max at a cool case, Tc max 105 C; origin = substrate corner, the LES on +z",
        "body": (13.35, 13.35, 1.15), "cyls": [("les", (6.675, 6.675, 1.15), 3.75, 0.55)],
        "blocks": [("pad +", (1.22, 9.53, 1.15), (3.82, 12.13, 1.2)), ("pad -", (9.53, 1.22, 1.15), (12.13, 3.82, 1.2))],
        "mount": "clamp", "holes": [], "ports": [],
        "heat_w": 2.3, "t_max_c": 105, "theta": {"bare": 45.0, "heatsink": 8.0}, "mass_g": 1, "color": "#f4f1e6",
        "elec": {"kind": "load", "v_in": [8.0, 9.5], "A": 0.4},
    },
    "simplefoc_mini_v23": {
        "title": "SimpleFOC Mini v2.3 BLDC driver (DRV8316, 5-35 V, 8 A peak)", "verified": False,
        "source": "github.com/simplefoc/SimpleFOCMini README + its dimensioned layout (images/schema.png, read at "
                  "15 px/mm, +-0.15 mm): 25.02 x 24.00, M2 holes 21.08 x 19.94 apart; header pitch 2.54",
        "pcb": (25.02, 24.0, 1.6), "corner_r": 1.0, "hole_d": 2.2, "screw": "M2", "mount": "headers",
        "holes": [(1.97, 2.03), (23.05, 2.03), (1.97, 21.97), (23.05, 21.97)],
        # pins (board frame, y up from the motor-pad edge): row 1 IN1 IN2 IN3 EN GND GND, row 2 VCCx0.1 CS1 CS2 CS3
        # 3V3, motor pads M1 M2 M3 under columns 3-5 (aligned with the headers since v1.1), supply holes - / +
        "pins": {"IN1": (7.67, 21.7), "IN2": (10.21, 21.7), "IN3": (12.75, 21.7), "EN": (15.29, 21.7),
                 "GND": (17.83, 21.7), "GND2": (20.37, 21.7),
                 "VSENSE": (7.67, 19.16), "CS1": (10.21, 19.16), "CS2": (12.75, 19.16), "CS3": (15.29, 19.16),
                 "3V3": (17.83, 19.16), "M1": (12.75, 1.38), "M2": (15.29, 1.38), "M3": (17.83, 1.38),
                 "VM-": (2.5, 14.2), "VM+": (2.5, 9.1)},
        "blocks": [("drv8316 + caps", (5.5, 4.0, 1.6), (22.0, 17.5, 3.2)), ("bulk cap", (5.0, 2.5, 1.6), (11.5, 7.5, 4.4)),
                   ("header spacer", (6.4, 18.0, -2.5), (21.6, 22.9, 0.0)), ("header spacer m", (11.5, 0.2, -2.5), (19.0, 2.6, 0.0))],
        "ports": [_box("motor pads", (11.0, -2.0, 1.6), (19.6, 3.0, 6.0), True, why="solder the motor phase pins")],
        "heat_w": 0.6, "t_max_c": 125, "theta": {"bare": 25.0}, "mass_g": 3,
        "color": "#1a1a1a", "elec": {"kind": "esc", "v_in": [5.0, 35.0], "cont_A": 4.0, "burst_A": 8.0},
    },
    "pololu_a4988": {
        "title": "Pololu A4988 stepper driver carrier (#1182) with its stick-on heatsink, headers up", "verified": True,
        "source": "pololu.com/product/1182 dimension diagram: 0.6 x 0.8 in (15.24 x 20.32), two 1 x 8 rows of 0.1 in pins "
                  "0.5 in apart along the long edges; A4988 5 x 5 QFN-28 (Allegro datasheet); the 9 x 9 x 5 aluminium "
                  "heatsink sold with it; PCB 1.6 thick and the trimpot's place ASSUMED from photos. Headers soldered "
                  "pins up (Dupont leads on top), the flat underside on foam tape",
        "pcb": (15.24, 20.32, 1.6), "corner_r": 0.0, "mount": "tape", "holes": [],
        "pins": {**{n: (1.27, 1.27 + 2.54 * k) for k, n in
                    enumerate(("EN", "MS1", "MS2", "MS3", "RST", "SLP", "STEP", "DIR"))},
                 **{n: (13.97, 1.27 + 2.54 * k) for k, n in
                    enumerate(("GND2", "VDD", "1B", "1A", "2A", "2B", "GND", "VMOT"))}},
        "blocks": [("heatsink", (3.12, 5.66, 1.6), (12.12, 14.66, 7.75)),
                   ("header spacer", (0.0, 0.0, 1.6), (2.54, 20.32, 4.1)),
                   ("header spacer 2", (12.7, 0.0, 1.6), (15.24, 20.32, 4.1)),
                   ("pins", (0.95, 0.95, 4.1), (14.29, 19.37, 10.1))],
        "ports": [_box("leads", (0.0, 0.0, 10.1), (15.24, 20.32, 22.0), True,
                       why="Dupont leads push onto the pins from above")],
        "drawn": True,
        "heat_w": 1.0, "t_max_c": 150, "theta": {"bare": 40.0}, "mass_g": 3,
        "color": "#2e7d32", "elec": {"kind": "esc", "v_in": [8.0, 35.0], "channels": 1, "cont_A": 1.0, "burst_A": 2.0},
    },
    "dc_jack_022b": {
        "title": "5.5 x 2.1 mm panel barrel jack, M8 threaded (DC-022B class) with washer and nut", "verified": True,
        "source": "DC-022B listings (thread 7.7 OD, 18 long, 10.3 flange) and the M8 x 0.75 panel jacks' drawings "
                  "(Lumberg 1614 / Kycon KLDPX: hex nut 10 across flats x 2): panel hole 8, panel up to ~5 thick; "
                  "the rear insulator and lug sizes ASSUMED from photos. Frame: the jack's axis along +z at (5.15, "
                  "5.15), z = 0 the panel's outside face (the flange in front, all else behind); washer and nut "
                  "placed for a 2 mm panel",
        "body": (10.3, 10.3, 2.0),
        "cyls": [("bushing", (5.15, 5.15, -9.0), 3.85, 9.0), ("nut", (5.15, 5.15, -4.5), 5.78, 2.0),
                 ("terminals", (5.15, 5.15, -17.0), 3.5, 8.0)],
        "mount": "panel", "holes": [], "panel_hole_d": 8.0, "thread": "M8x0.75",
        "ports": [_plug("plug", (5.15, 5.15, 2.0), Z_, 10, 25, True, "the adapter's barrel plug goes in from the front")],
        "heat_w": 0.0, "t_max_c": 70, "theta": {"bare": 0.0}, "mass_g": 4, "color": "#16171a",
        "elec": {"kind": "connector", "type": "5.5 x 2.1 barrel", "cont_A": 3.0, "burst_A": 5.0},
        "drawn": True,
    },
    "gy521_mpu6050": {
        "title": "GY-521 MPU-6050 IMU breakout", "verified": False,
        "source": "common GY-521 (21.2 x 16.4 mm, 8 pins at 2.54 along one long edge), from memory: fit it by its "
                  "header (no maker drawing: an unbranded board); MPU-6050 QFN 4 x 4 x 0.9 per the InvenSense datasheet",
        "pcb": (21.2, 16.4, 1.6), "corner_r": 0.5, "hole_d": 3.0, "screw": "M3", "mount": "headers",
        "holes": [(2.8, 13.6), (18.4, 13.6)],
        "pins": {"VCC": (1.71, 1.5), "GND": (4.25, 1.5), "SCL": (6.79, 1.5), "SDA": (9.33, 1.5), "XDA": (11.87, 1.5),
                 "XCL": (14.41, 1.5), "AD0": (16.95, 1.5), "INT": (19.49, 1.5)},
        "blocks": [("mpu6050", (8.1, 6.7, 1.6), (12.1, 10.7, 2.5)), ("ldo", (13.5, 7.0, 1.6), (16.5, 10.0, 2.7)),
                   ("header spacer", (0.4, 0.2, -2.5), (20.8, 2.8, 0.0)), ("pins", (1.3, 1.1, -8.5), (19.9, 1.9, -2.5))],
        "drawn": True,
        "heat_w": 0.02, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 2,
        "color": "#1f3f8f", "elec": {"kind": "load", "v_in": [3.0, 5.5], "A": 0.004},
    },
    "pololu_d24v10f5": {
        "title": "Pololu D24V10F5 5 V 1 A step-down regulator (#2831)", "verified": False,
        "source": "pololu.com/product/2831: 0.7 x 0.5 x 0.14 in (18 x 13 x 3.5 mm), 5.1-36 V in, five 0.1 in pins along "
                  "one edge: PG, SHDN, VIN, GND, VOUT (order as listed there: check the board's silkscreen)",
        "pcb": (17.78, 12.7, 1.0), "corner_r": 0.3, "mount": "headers", "holes": [],
        "pins": {"PG": (3.81, 1.27), "SHDN": (6.35, 1.27), "VIN": (8.89, 1.27), "GND": (11.43, 1.27), "VOUT": (13.97, 1.27)},
        "blocks": [("inductor", (5.0, 4.0, 1.0), (13.0, 11.5, 3.5)), ("header spacer", (2.6, 0.1, -2.5), (15.2, 2.5, 0.0))],
        "heat_w": 0.4, "t_max_c": 85, "theta": {"bare": 40.0}, "mass_g": 1,
        "color": "#1b5e20", "elec": {"kind": "regulator", "v_in": [5.1, 36.0], "v_out": 5.0, "max_A": 1.0, "eff": 0.85},
    },
    "lipo_3s_650": {
        "title": "3S 650 mAh 75C LiPo (soft pack, XT30 lead)", "verified": False,
        "source": "common 3S 650 size (Tattu / GNB class: 57 x 31 x 22, ~60 g); check the pack you buy",
        "body": (57.0, 31.0, 22.0), "mount": "strap", "holes": [],
        "ports": [_plug("leads", (0.0, 15.5, 11.0), NX, 10, 15, True,
                        "main lead (XT30, 18 AWG) and balance lead: soft silicone wires, bendable ~15 mm from the pack")],
        "heat_w": 0.0, "t_max_c": 60, "theta": {"bare": 0.0}, "mass_g": 60,
        "color": "#37474f",
        "elec": {"kind": "battery", "cells": 3, "chem": "lipo", "capacity_mAh": 650, "c_cont": 75, "c_burst": 150},
    },
    "fan_40": {
        "title": "40 x 40 x 10 mm fan, 5 V", "verified": True, "source": "standard 40 mm fan (32 mm hole spacing)",
        "pcb": (40.0, 40.0, 10.0), "corner_r": 2.0, "hole_d": 3.4, "screw": "M3", "mount": "holes",
        "holes": [(4.0, 4.0), (36.0, 4.0), (4.0, 36.0), (36.0, 36.0)],
        "ports": [_box("intake", (2.0, 2.0, -8.0), (38.0, 38.0, 0.0), True, kind="air", max_blocked=0.4),
                  _box("exhaust", (2.0, 2.0, 10.0), (38.0, 38.0, 18.0), True, kind="air", max_blocked=0.4)],
        "heat_w": 0.5, "t_max_c": 70, "theta": {"bare": 10.0}, "mass_g": 12, "cfm": 6.0,
        "color": "#212121", "elec": {"kind": "load", "v_in": [4.5, 5.5], "A": 0.15},
        "step": "Electrical Parts/fans/fan-40x40mm.step",
        "step_offset": (20.0, 20.0, 0.0),
    },
    "fan_30": {
        "title": "30 x 30 x 10 mm fan, 5 V", "verified": False,
        "source": "standard 3010 fan outline (30 x 30 x 10, holes 24 apart, M3; bore 28.5, hub 13.5 as the usual "
                  "3010 drawings, e.g. Sunon / Delta 30 x 10 series); airflow ~3.5 CFM ASSUMED (typical 5 V 30 mm)",
        "pcb": (30.0, 30.0, 10.0), "corner_r": 1.5, "hole_d": 3.2, "screw": "M3", "mount": "holes",
        "holes": [(3.0, 3.0), (27.0, 3.0), (3.0, 27.0), (27.0, 27.0)],
        "ports": [_box("intake", (1.5, 1.5, -6.0), (28.5, 28.5, 0.0), True, kind="air", max_blocked=0.4),
                  _box("exhaust", (1.5, 1.5, 10.0), (28.5, 28.5, 16.0), True, kind="air", max_blocked=0.4)],
        "heat_w": 0.4, "t_max_c": 70, "theta": {"bare": 12.0}, "mass_g": 7, "cfm": 3.5, "drawn": True,
        "color": "#212121", "elec": {"kind": "load", "v_in": [4.5, 5.5], "A": 0.1},
    },
    "rpi_touch_display_2_7": {
        "title": "Raspberry Pi Touch Display 2, 7 inch (720 x 1280 DSI, 5-point capacitive touch)", "verified": False,
        "source": "Raspberry Pi Touch Display 2 product brief (RP-009106-MM, the 7 inch mechanical page; pip-assets."
                  "raspberrypi.com): glass 189.32 x 120.24 R8, window 155 x 88, 14.92 deep over the 8.5 standoffs "
                  "(so the face is 6.42 above the tray's back), back tray 168.55 x 99.71, the Pi's dia 5 standoffs "
                  "49 x 58 (68 below the tray's top, centred across), brackets 140 x 70.71, the DSI connector 98.21 "
                  "below the ribbon rails' top; read off the drawing at +-0.3 mm; the connector / bracket depths ASSUMED",
        # frame: x down the long edge from the drawing's top, y across (= 120.24 - the back view's x), z = 0 the metal
        # back, z = 6.42 the cover glass (the face)
        "body": (189.32, 120.24, 6.42),
        "cyls": [(f"pi post {k}", (70.95 + hx, 88.08 - hy, -8.5), 2.5, 8.5)
                 for k, (hx, hy) in enumerate([(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)])],
        "blocks": [("dsi fpc", (106.5, 46.5, -3.0), (121.5, 74.5, 0.0)),
                   ("power header", (93.5, 80.5, -5.5), (97.5, 84.5, 0.0))] +
                  [(f"bracket {k}", (x - 3.6, y - 7.2, -3.0), (x + 3.6, y + 7.2, 0.0))
                   for k, (x, y) in enumerate([(24.8, 25.355), (24.8, 96.07), (164.8, 25.355), (164.8, 96.07)])],
        "cuts": [(f"pi post {k} thread", (70.95 + hx - 1.1, 88.08 - hy - 1.1, -8.6), (70.95 + hx + 1.1, 88.08 - hy + 1.1, -3.5))
                 for k, (hx, hy) in enumerate([(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)])],   # M2.5 tapped
        "mount": "bezel", "holes": [], "active": ((17.16, 16.12), (172.16, 104.12)),
        "ports": [_box("screen", (17.16, 16.12, 6.42), (172.16, 104.12, 40.0), True,
                       why="the face: the active area must be seen and touched (fingers reach it)"),
                  _box("dsi ribbon", (90.0, 47.0, -8.0), (106.5, 74.0, 0.0), True,
                       why="the 22-pin DSI ribbon to the Pi leaves the connector toward -x, between the rails, and bends back"),
                  _box("power", (93.5, 84.5, -5.5), (97.5, 96.0, -1.0), True,
                       why="the 5 V / GND plug goes in from +y; its leads run out from under the Pi")],
        "drawn": True,
        "heat_w": 1.5, "t_max_c": 70, "theta": {"bare": 6.0}, "mass_g": 280,
        "color": "#0d0f12", "elec": {"kind": "load", "v_in": [4.75, 5.25], "A": 0.55},
    },
    "pitft_plus_28_cap": {
        "title": "Adafruit PiTFT Plus 2.8 inch capacitive touch (320 x 240, ILI9341 + FT6206, #2423) on a tall 2x20 header",
        "verified": True,
        "source": "Adafruit-PiTFT-Plus-2.8-PCB (github, Eagle .brd): outline 56.007 x 84.963 R3.048, the Pi header pads "
                  "(RPI1) centred 52.705 along / 52.585 across, holes dia 3.0 at (3.28, 81.71) (52.27, 81.71) (3.25, 3.81) "
                  "(52.25, 3.81) (3.28, 23.72), the TFT (U$2) at (31.115, 45.212), tact switches at y 81.28; Multi-Inno "
                  "MI0283QT-11 datasheet: module 50.2 x 69.3 x 4.0, active area 43.2 x 57.6; the L cutout over the USB "
                  "stacks from the outline (layer 20). ASSUMED: PCB 1.6 thick, the female header the Adafruit #1992 tall "
                  "2x20 (16.5 mm body: the Pi's pins fill its lower 8.6 mm), tact switch bodies 6 x 3.5 x 3.5",
        # frame = the Raspberry Pi's own (x along its 85, y across its 56, z up from the PCB's underside), so stacked on
        # the Pi at Pos(0, 0, PI_PCB_TOP + 16.5) it sits on the Pi's header: Pi x = 85.2 - Eagle y, Pi y = Eagle x + 0.22
        "pcb": (85.0, 56.0, 1.6), "corner_r": 3.0, "hole_d": 3.0, "screw": "M2.5", "mount": "holes",
        "holes": [(3.5, 3.5), (3.5, 52.5), (81.4, 3.5), (81.4, 52.5), (61.5, 3.5)],
        "blocks": [("display module", (8.0, 6.2, 1.6), (77.4, 56.0, 5.6)),
                   ("gpio socket", (7.1, 50.0, -7.9), (57.9, 55.1, 0.0)),       # the part of the header above the Pi's pins
                   ("touch controller", (40.0, 41.0, 1.6), (48.0, 46.0, 2.6))] +
                  [(f"tact switch {k}", (2.2, y - 3.0, 1.6), (5.7, y + 3.0, 5.1)) for k, y in enumerate((11.0, 22.4, 33.2, 44.7))],
        "cuts": [("usb cutout a", (57.3, 16.5, -0.1), (65.1, 53.9, 1.7)), ("usb cutout b", (57.3, 36.9, -0.1), (77.1, 53.9, 1.7))],
        "buttons": [(f"tact {k}", (2.2, y, 3.35), NX) for k, y in enumerate((11.0, 22.4, 33.2, 44.7))],
        "active": ((10.8, 9.7), (68.4, 52.9)),
        "ports": [_box("screen", (10.8, 9.7, 5.6), (68.4, 52.9, 40.0), True,
                       why="the face: the active area must be seen and touched (fingers reach it)")],
        "heat_w": 0.5, "t_max_c": 70, "theta": {"bare": 6.0}, "mass_g": 47,
        "color": "#0d0f12", "elec": {"kind": "load", "v_in": [4.75, 5.25], "A": 0.1},
    },
    "reg_pololu_d36v28f5": {
        "title": "Pololu D36V28F5 5 V 3.2 A step-down regulator (#3782)", "verified": True,
        "source": "Pololu D36V28Fx dimension drawing (pololu.com/file/0J1659, July 2023): board 17.8 x 20.3, 2 x dia 2.18 "
                  "holes at (2.2, 2.2) and (15.7, 18.2) for M2, 6 x dia 1.02 pins on 2.54 along the bottom edge 1.27 in, "
                  "6.1 tall over the top (the inductor), 5.8 (the capacitors), 1.57 below (pads); 3.3 g. "
                  "ASSUMED: the component layout read from the drawing's picture, the PCB 1.1 thick",
        "pcb": (17.8, 20.3, 1.1), "corner_r": 0.5, "hole_d": 2.18, "screw": "M2", "mount": "holes",
        "holes": [(2.2, 2.2), (15.7, 18.2)],
        "blocks": [("inductor", (1.2, 11.6, 1.1), (8.4, 18.8, 7.2)), ("cap in", (1.6, 4.0, 1.1), (7.2, 9.6, 6.9)),
                   ("cap out", (8.2, 8.2, 1.1), (13.8, 13.8, 6.9)), ("ic", (10.5, 15.0, 1.1), (14.5, 18.6, 2.1)),
                   ("pads", (2.0, 0.3, 1.1), (16.5, 2.3, 1.15))],
        "ports": [_box("wires", (1.5, -7.0, -0.5), (16.3, 1.27, 4.0), True, why="VIN / GND / VOUT wires soldered to the pin row")],
        "heat_w": 1.2, "t_max_c": 125, "theta": {"bare": 30.0}, "mass_g": 3,
        "color": "#1b5e20", "elec": {"kind": "regulator", "v_in": [5.3, 50.0], "v_out": 5.0, "max_A": 3.2, "eff": 0.9},
    },
    "switch_kcd1_101": {
        "title": "KCD1-101 mini rocker switch, SPST on-off, 6 A 250 V (snap-in, 19.5 x 13.3 panel cutout)", "verified": True,
        "source": "NCR KCD1-101 drawing (ncr.hk, 2011-10-28): flange 21.3 x 15.2, body 19 x 12.8, cutout 19.5 x 13.3 in a "
                  "1.0-1.5 panel, rocker 3.5 proud of the flange, 22.6 flange top to terminal tips, 4.8 x 0.6 terminals 7 "
                  "apart. ASSUMED: flange 2.5 thick, the body 10.7 below the flange, terminals 7 long",
        # frame: z = 0 the flange's underside = the panel's OUTER face, +z INTO the enclosure (the body sits in the panel
        # cutout, the terminals inside); the flange and rocker lie at z < 0, outside. x along the rocker's throw.
        "body": (19.0, 12.8, 10.7), "body_r": 0.0,
        "blocks": [("flange", (-1.15, -1.2, -2.5), (20.15, 14.0, 0.0)), ("rocker", (1.0, 1.8, -6.0), (18.0, 11.0, -2.5)),
                   ("terminal 1", (5.1, 6.1, 10.7), (5.7, 10.9, 17.7)), ("terminal 2", (13.3, 6.1, 10.7), (13.9, 10.9, 17.7))],
        "cutout": (19.5, 13.3), "mount": "panel", "holes": [], "form": lambda c, k: _form_rocker(c, k),
        "ports": [_box("thumb", (-4.0, -4.0, -22.0), (23.0, 16.8, -6.0), True, why="a thumb flicks the rocker: nothing over it"),
                  _box("spade connectors", (2.0, 4.0, 17.7), (17.0, 13.0, 30.0), True,
                       why="4.8 mm female spades and their wires pushed onto the terminals from behind")],
        "heat_w": 0.0, "t_max_c": 85, "theta": {"bare": 0.0}, "mass_g": 4, "color": "#1b1b1b",
        "elec": {"kind": "connector", "cont_A": 6.0, "burst_A": 10.0},
    },
    "charger_2s_typec": {
        "title": "2S Li-ion USB-C charger module with cell protection (8.4 V 2 A, IP2326 class)", "verified": False,
        "source": "generic listing (robu.in '2S 8.4V 2A 18650 charger module Type C'): 25 x 18 x 6; the USB-C receptacle "
                  "drawn as the GCT USB4105 at the x = 0 end; ASSUMED outline and layout, measure the board you buy",
        "pcb": (25.0, 18.0, 1.2), "corner_r": 1.0, "mount": "tape", "holes": [],
        "blocks": [("usb-c receptacle", (-1.0, 4.6, 1.2), (6.8, 13.4, 4.5)), ("charger ic", (10.0, 6.0, 1.2), (15.0, 11.0, 2.2)),
                   ("inductor", (16.0, 3.0, 1.2), (22.0, 9.0, 5.2)), ("protection mosfet", (16.5, 11.0, 1.2), (22.0, 15.5, 2.4)),
                   ("pads", (23.0, 2.0, 1.2), (24.6, 16.0, 1.25))],
        "ports": [_box("plug shell", (-7.65, 4.83, 1.6), (-1.0, 13.17, 4.1), True,
                       why="the plug's metal shell goes 6.65 mm in: the opening in front must clear 8.34 x 2.56"),
                  _box("plug overmould", (-31.0, 2.8, -0.4), (-7.65, 15.2, 6.1), True,
                       why="the plug body and cable bend stay outside: the outer face must be within 6.65 mm of the mouth"),
                  _box("battery wires", (24.6, 2.0, 0.0), (32.0, 16.0, 5.0), True, why="B+ / B- / BM wires soldered to the pads")],
        "heat_w": 1.0, "t_max_c": 85, "theta": {"bare": 25.0}, "mass_g": 4,
        "color": "#1a237e", "elec": {"kind": "connector", "cont_A": 2.0, "burst_A": 3.0},
    },
    # ---- FPV quadcopter electronics: the 30.5 x 30.5 mm M3 stack boards and the 19 mm micro camera ---------------
    "fc_f405_30x30": {
        "title": "F405 flight controller, 30.5 x 30.5 mm M3 stack (SpeedyBee F405 V3 / Matek F405 class)",
        "verified": False,
        "source": "the FPV 30.5 x 30.5 mm standard (4 mm holes for M3 grommets); board 36 x 36 (SpeedyBee F405 V3 product "
                  "page: 36.5 x 36.5, 8.6 g, USB-C on one edge, 8-pin SH to the ESC); parts placed from photos, heights "
                  "from memory: check the board you buy",
        "pcb": (36.0, 36.0, 1.6), "corner_r": 3.0, "hole_d": 4.0, "screw": "M3", "mount": "holes",
        "holes": [(2.75, 2.75), (33.25, 2.75), (2.75, 33.25), (33.25, 33.25)],
        "blocks": [("mcu", (13.0, 13.0, 1.6), (23.0, 23.0, 2.9)), ("gyro", (15.5, 25.0, 1.6), (18.5, 28.0, 2.6)),
                   ("baro", (21.0, 28.0, 1.6), (24.0, 31.0, 2.6)), ("usb-c", (27.0, 13.5, 1.6), (36.5, 22.5, 4.9)),
                   ("esc plug", (0.0, 14.0, 1.6), (5.0, 22.0, 4.6)), ("cam / vtx pads", (9.0, 33.0, 1.6), (27.0, 36.0, 1.7)),
                   ("bec", (6.0, 7.0, 1.6), (12.0, 13.0, 4.6)), ("boot button", (26.0, 25.5, 1.6), (29.0, 28.5, 3.4))],
        "ports": [_plug("usb-c", (36.5, 18.0, 3.25), X_, 12, 30, True, "USB-C to configure it (Betaflight)"),
                  _box("esc harness", (-8.0, 14.0, 1.6), (0.0, 22.0, 6.0), True, why="the 8-pin ESC harness out of the -x edge"),
                  _box("cam / vtx leads", (9.0, 36.0, 1.6), (27.0, 42.0, 5.0), True, why="camera and VTX leads off the pads")],
        "heat_w": 1.2, "t_max_c": 85, "theta": {"bare": 25.0}, "mass_g": 9,
        "color": "#1a1a1a", "elec": {"kind": "load", "v_in": [7.0, 26.0], "A": 0.4},
    },
    "esc_4in1_30x30": {
        "title": "4-in-1 ESC 45 A (BLHeli_32 / AM32, 3-6S), 30.5 x 30.5 mm M3 stack", "verified": False,
        "source": "the FPV 30.5 x 30.5 mm standard (4 mm holes for M3 grommets); board 40 x 40 (T-Motor F45A / SpeedyBee "
                  "BLS 45A class: 40-45 mm square, 12-15 g), 12 FETs in four groups along the +-y edges between the holes, "
                  "the motor pads outboard of them (three per motor, 3.5 mm apart, centred 10 mm either side of the middle), battery pads on the -x edge, 8-pin SH to the FC on the +y edge; "
                  "heights from memory: check the board you buy",
        "pcb": (40.0, 40.0, 1.6), "corner_r": 4.0, "hole_d": 4.0, "screw": "M3", "mount": "holes",
        "holes": [(4.75, 4.75), (35.25, 4.75), (4.75, 35.25), (35.25, 35.25)],
        "blocks": [("fets 1", (8.0, 3.5, 1.6), (17.0, 8.5, 2.7)), ("fets 2", (23.0, 3.5, 1.6), (32.0, 8.5, 2.7)),
                   ("fets 3", (8.0, 31.5, 1.6), (17.0, 36.5, 2.7)), ("fets 4", (23.0, 31.5, 1.6), (32.0, 36.5, 2.7)),
                   ("mcu", (16.5, 16.5, 1.6), (23.5, 23.5, 2.6)), ("caps", (3.0, 15.0, 1.6), (7.0, 25.0, 4.1)),
                   ("fc plug", (16.0, 35.0, 1.6), (24.0, 40.0, 4.6))],
        "ports": [_plug("battery pads", (0.0, 20.0, 1.6), NX, 12, 20, True,
                        "12-14 AWG battery leads soldered to the pads at the -x edge, the low-ESR cap across them"),
                  _box("fc harness", (16.0, 40.0, 1.6), (24.0, 48.0, 6.0), True, why="the 8-pin FC harness out of the +y edge")]
                 + [_box(f"motor pads {k}", (x0, y0, 1.6), (x0 + 10.0, y1, 5.0), True,
                         why="three phase leads soldered to the pads along the edge")
                    for k, (x0, y0, y1) in enumerate(((5.5, -6.0, 0.5), (25.5, -6.0, 0.5), (5.5, 39.5, 46.0), (25.5, 39.5, 46.0)), 1)],
        "heat_w": 6.0, "t_max_c": 100, "theta": {"bare": 12.0}, "mass_g": 13,
        "color": "#1a1a1a", "elec": {"kind": "esc", "v_in": [11.1, 25.2], "channels": 4, "cont_A": 45, "burst_A": 55},
    },
    "fpv_cam_19": {
        "title": "19 mm micro FPV camera, M12 lens (Caddx Ratel 2 / Foxeer Razer Micro class)", "verified": False,
        "source": "the 19 mm micro camera standard: 19 x 19 case, one M2 side screw each side on the case's centre, "
                  "~15 deep plus an M12 lens barrel 14 dia 8 out, ~160 deg diagonal (the view checked as a cone of the "
                  "vertical half angle, 50 deg), 3-wire lead (5-40 V, GND, video) out of the back; from memory",
        # frame: x and y across the case, z along the optical axis (the lens points +z), the case's back on z = 0
        "body": (19.0, 19.0, 15.0), "body_r": 1.5, "mount": "bracket", "holes": [],
        "cyls": [("lens", (9.5, 9.5, 15.0), 7.0, 8.0)], "form": lambda c, k: _form_fpv_cam(c, k),
        "side_screw": ("M2", (9.5, 7.5)),            # (x along the case, z from the back) on both sides
        "ports": [_view("view", (9.5, 9.5, 23.0), Z_, 50.0, 150.0, 14.0),
                  _plug("cable", (9.5, 9.5, 0.0), (0, 0, -1), 8, 15, True, "3-wire camera lead out of the back")],
        "heat_w": 0.4, "t_max_c": 60, "theta": {"bare": 15.0}, "mass_g": 8,
        "color": "#212121", "elec": {"kind": "load", "v_in": [5.0, 40.0], "A": 0.15},
    },
}

CONDUCTIVE = re.compile(r"alumin|steel|metal|carbon|copper|brass|titan|\bcf\b|cfrp|zinc|iron", re.I)


def info(model: str) -> Dict:
    if model not in CATALOG:
        raise KeyError(f"unknown board '{model}': one of {', '.join(sorted(CATALOG))}")
    return CATALOG[model]


def elec(model: str, **over) -> Dict:
    """the catalogue's ELECTRICAL component for a board, e.g. ELECTRICAL["components"]["pi"] = elec("rpi4", part="pi")"""
    e = dict(info(model).get("elec") or {})
    e.update(over)
    return e


def _cooling(model: str, cooling: Optional[str]) -> str:
    c = info(model)
    return cooling or c.get("default_cooling") or "bare"


def _boxsolid(lo, hi):
    return bd.Pos((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2) * bd.Box(
        abs(hi[0] - lo[0]), abs(hi[1] - lo[1]), abs(hi[2] - lo[2]))


def _body_r(c: Dict) -> float:
    """The edge round of a catalogue body: "body_r" when given, else batteries and ESCs (packs in heat shrink or a
    hardcase) get ~12 % of their thinnest side (at most 2.5 mm); boards, modules and connectors stay sharp."""
    if c.get("body_r") is not None:
        return float(c["body_r"])
    if (c.get("elec") or {}).get("kind") in ("battery", "esc") and not c.get("pcb"):
        return round(min(2.5, 0.12 * min(c["body"])), 2)
    return 0.0


# ---- forms: a bought part drawn as itself inside its catalogue envelope (the checks keep the same box) ----------
def _rbox(lo, hi, r):
    b = _boxsolid(lo, hi)
    if r > 0:
        try:
            rb = b.fillet(r, b.edges())
            if rb.is_valid:
                return rb
        except Exception:
            pass
    return b


def _form_hardcase(c, cooling):
    """a hardcase pack: one rounded shell, a recessed label panel on top, the leads' strain-relief boss at x = 0"""
    L, W, H = c["body"]
    r = min(2.5, 0.12 * min(L, W, H))
    case = _rbox((1.5, 0, 0), (L, W, H), r)
    inset = max(4.0, 0.08 * min(L, W))
    panel = bd.Pos(1.5 + (L - 1.5) / 2, W / 2, H - 0.3) * bd.extrude(
        bd.RectangleRounded(L - 1.5 - 2 * inset, W - 2 * inset, min(3.0, 0.2 * W)), 1.0)
    case = case - panel                                            # the label sits 0.3 mm down in its recess
    boss = bd.Pos(0, W / 2, H / 2) * bd.Rot(0, 90, 0) * bd.Cylinder(min(0.3 * H, 0.2 * W), 2.0,
                                                                       align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return [case + boss]


def _form_rocker(c, cooling):
    """a snap-in mini rocker (KCD1 class), z = 0 the panel's outer face: the bezel (a rounded frame, its outer edge
    chamfered), the rocker tilted to one side in it (the "on" end proud), the body under the panel with its two
    snap tabs, the two spade blades"""
    (fx0, fy0, fz0), (fx1, fy1, _) = [b for n, *b in c["blocks"] if n == "flange"][0]
    (rx0, ry0, rz0), (rx1, ry1, _) = [b for n, *b in c["blocks"] if n == "rocker"][0]
    L, W, H = c["body"]
    bez = _rbox((fx0, fy0, fz0), (fx1, fy1, 0.0), 1.2)
    try:
        bez = bez.chamfer(0.8, None, bez.faces().sort_by(bd.Axis.Z)[0].edges())
    except Exception:
        pass
    bez = bez - _rbox((rx0 - 0.4, ry0 - 0.4, fz0 - 1.0), (rx1 + 0.4, ry1 + 0.4, 1.0), 0.8)
    # the rocker: its outer face two planes meeting at a ridge, the "on" end (low x) proud by the full height
    zt = rz0                                                       # the rocker's proud end, outside
    lx = rx1 - rx0
    prof = bd.Polygon((rx0, fz0 + 0.5), (rx0, zt), (rx0 + 0.45 * lx, zt + 1.6), (rx1, fz0 - 0.6), (rx1, fz0 + 0.5), align=None)
    rocker = bd.Pos(0, ry1, 0) * bd.Rot(90, 0, 0) * bd.extrude(prof, ry1 - ry0)
    try:
        rocker = rocker.fillet(0.5, rocker.edges().filter_by(bd.Axis.Y))
    except Exception:
        pass
    body = _rbox((0.0, 0.0, 0.0), (L, W, H), 0.8)
    tabs = [_boxsolid((L / 2 - 2.5, -0.6, 1.6), (L / 2 + 2.5, 0.0, 6.0)),     # (they spring out behind a panel up to
            _boxsolid((L / 2 - 2.5, W, 1.6), (L / 2 + 2.5, W + 0.6, 6.0))]    #  1.5 thick)
    blades = [_boxsolid(lo, hi) for n, lo, hi in c["blocks"] if n.startswith("terminal")]
    return [bez, rocker, body.fuse(*tabs).clean(), *blades]


def _form_esc_fan(c, cooling):
    """a 1/10 ESC: a rounded case, an aluminium heatsink with fins along x on top, the fan in its shroud over them"""
    L, W, H = c["body"]
    hc = 0.55 * H
    case = _rbox((0, 0, 0), (L, W, hc), min(2.0, 0.08 * W))
    sink = _boxsolid((2.0, 1.0, hc), (L - 2.0, W - 1.0, hc + 2.0))
    n = 7
    pitch = (W - 2.0) / n
    for i in range(n):
        y0 = 1.0 + i * pitch + 0.3 * pitch
        sink = sink + _boxsolid((2.0, y0, hc + 2.0), (L - 2.0, y0 + 0.4 * pitch, H - 0.5))
    fan_s = min(L - 6.0, W - 4.0)
    cx, cy = L / 2, W / 2
    shroud = bd.Pos(cx, cy, H - 3.0) * (bd.Box(fan_s, fan_s, 3.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
                                         - bd.Cylinder(0.46 * fan_s, 3.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    hub = bd.Pos(cx, cy, H - 3.0) * bd.Cylinder(0.16 * fan_s, 3.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    blades = None
    for k in range(7):
        bl = bd.Pos(cx, cy, H - 2.0) * bd.Rot(0, 0, k * 360 / 7) * bd.Pos(0.29 * fan_s, 0, 0) * bd.Rot(20, 0, 0) * \
            bd.Box(0.29 * fan_s, 0.12 * fan_s, 0.6, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.CENTER))
        blades = bl if blades is None else blades + bl
    top = (sink - bd.Pos(cx, cy, H - 3.0) * bd.Box(fan_s, fan_s, 3.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    return [case + top, shroud + hub + blades]


def _form_rplidar(c, cooling):
    """RPLIDAR A1 above its base board: the drum, the optical window band set back, a chamfered cap; the motor in a
    rounded housing"""
    (_, (x, y, z), R, h), = [cy for cy in c["cyls"] if cy[0] == "head"]
    C = (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    drum = bd.Pos(x, y, z) * bd.Cylinder(R, 0.45 * h, align=C)
    win = bd.Pos(x, y, z + 0.45 * h) * bd.Cylinder(R - 1.2, 0.25 * h, align=C)
    cap = bd.Pos(x, y, z + 0.70 * h) * bd.Cylinder(R, 0.30 * h, align=C)
    try:
        cap = cap.chamfer(1.5, None, cap.edges().group_by(bd.Axis.Z)[-1])
    except Exception:
        pass
    head = drum + win + cap
    try:
        head = head.fillet(0.8, head.edges().group_by(bd.Axis.Z)[0])
    except Exception:
        pass
    out = [head]
    for nm, lo, hi in c.get("blocks", []):
        out.append(_rbox(lo, hi, min(3.0, 0.15 * min(hi[i] - lo[i] for i in range(3)))) if nm == "motor" else _boxsolid(lo, hi))
    return out


def _form_fpv_cam(c, cooling):
    """a 19 mm micro FPV camera: the rounded aluminium case with its two side-screw bosses, the M12 lens barrel with
    its knurled focus ring and the recessed front glass"""
    L, W, H = c["body"]
    C = (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    case = _rbox((0, 0, 0), (L, W, H), float(c.get("body_r") or 1.5))
    (_, (x, y, z), R, h), = c["cyls"]
    barrel = bd.Pos(x, y, z - 0.5) * bd.Cylinder(R, h + 0.5, align=C)
    try:
        barrel = barrel.fillet(0.6, barrel.edges().group_by(bd.Axis.Z)[-1])
    except Exception:
        pass
    for k in range(24):                                              # the focus ring's knurl
        barrel -= bd.Pos(x, y, z + 1.5) * bd.Rot(0, 0, 15 * k) * bd.Pos(R, 0, 0) * bd.Box(0.6, 0.5, h - 3.5, align=C)
    barrel -= bd.Pos(x, y, z + h - 0.8) * bd.Cylinder(R - 2.2, 1.0, align=C)        # the front glass, set back
    barrel += bd.Pos(x, y, z + h - 0.8) * bd.Cylinder(R - 2.6, 0.3, align=C)
    cam = case + barrel
    sc = c.get("side_screw")
    if sc:                                                           # the M2 side screws' tapped bosses
        _, (sx_, sz_) = sc
        for yy in (0.0, W):
            cam -= bd.Pos(sx_, yy, sz_) * bd.Rot(90, 0, 0) * bd.Cylinder(0.8, 6.0)
    return [cam]


def _build(model: str, cooling: str):
    c = info(model)
    solids = []
    if c.get("pcb"):
        L, W, T = c["pcb"]
        with bd.BuildPart() as bp:
            with bd.BuildSketch():
                bd.Rectangle(L, W, align=(bd.Align.MIN, bd.Align.MIN))
            bd.extrude(amount=T)
            r = float(c.get("corner_r") or 0)
            if r > 0:
                bd.fillet(bp.edges().filter_by(bd.Axis.Z), r)
            if c.get("holes"):
                with bd.Locations(*[(x, y, T) for x, y in c["holes"]]):
                    bd.Hole(float(c["hole_d"]) / 2, T)
        solids.append(bp.part)
    if c.get("form"):                                   # the part drawn as itself (same envelope); falls back to boxes
        try:
            form = [x for x in c["form"](c, cooling) if x is not None]
            if form and all(f_.is_valid for f_ in form):
                solids += form
                for _, lo, hi in (c.get("cooling") or {}).get(cooling, []):
                    solids.append(_boxsolid(lo, hi))
                return solids
        except Exception:
            pass
    if c.get("body"):
        body = _boxsolid((0, 0, 0), c["body"])
        r = _body_r(c)
        if r > 0:                                          # a pack in heat shrink / a hardcase: rounded, not a block
            try:
                rb = body.fillet(r, body.edges())
                body = rb if rb.is_valid else body
            except Exception:
                pass
        solids.append(body)
    for _, lo, hi in c.get("blocks", []):
        solids.append(_boxsolid(lo, hi))
    for _, (x, y, z), r, h in c.get("cyls", []):
        solids.append(bd.Pos(x, y, z) * bd.Cylinder(r, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    for _, lo, hi in (c.get("cooling") or {}).get(cooling, []):
        solids.append(_boxsolid(lo, hi))
    for _, lo, hi in c.get("cuts", []):                 # flats and notches (a D-shaft's flat)
        cut = _boxsolid(lo, hi)
        solids = [(s_ - cut).solids()[0] if _overlap(s_, cut) > 0 else s_ for s_ in solids]
    return solids


_CACHE: Dict[Tuple[str, str], object] = {}


def board(model: str, cooling: Optional[str] = None):
    """the board as one bought part in its own frame (see the module doc), labelled so the checks find it.
    cooling: "bare", "heatsink" or "fan" (adds the heatsink / fan cooler body where the catalogue has one)."""
    cool = _cooling(model, cooling)
    if cool not in (info(model).get("theta") or {"bare": 0}):
        raise ValueError(f"{model}: cooling '{cool}' not in {sorted(info(model).get('theta') or {})}")
    key = (model, cool)
    if key not in _CACHE:
        _CACHE[key] = bd.Compound(children=_build(model, cool))
    out = bd.Compound(children=[s.moved(bd.Location()) for s in _CACHE[key].solids()], label=f"board:{model}:{cool}")
    return out


def detail(model: str, cooling: Optional[str] = None):
    """The real CAD model of a catalogue part in its catalogue frame, for renders ("step": FreeCAD library path,
    "kicad_step": KiCad library path, "maker_step": the maker's official download, moved by "step_offset"; "drawn": drawn
    to the maker's drawing in drawn_parts.py, in the entry's frame), or None when it has none or it cannot be fetched. The
    checks keep using board()'s envelope; a renderer swaps this in (pbr_render does)."""
    c = info(model)
    try:
        if c.get("kicad_step"):
            from vendor_parts import kicad
            shp = kicad(c["kicad_step"], split_colours=True)
        elif c.get("maker_step"):                    # (the maker's own model: vendor_parts.MAKER_MODELS)
            from vendor_parts import maker_step
            shp = maker_step(model, split_colours=True)
        elif c.get("drawn"):                         # (no free model: drawn to the maker's drawing)
            from drawn_parts import drawn
            shp = drawn(model)
        elif c.get("step") and c.get("step_offset") is not None:
            from vendor_parts import vendor_step
            shp = vendor_step(c["step"], split_colours=True)
        else:
            return None
    except Exception:
        return None
    from vendor_parts import placed
    out = placed(shp, bd.Pos(*c.get("step_offset", (0.0, 0.0, 0.0))) * bd.Rot(*c.get("step_rot", (0.0, 0.0, 0.0))))
    cool = (c.get("drawn_cooling") or {}).get(cooling or "")     # the cooler board(model, cooling) adds, drawn to its
    if cool:                                                       # drawing in the entry's frame (drawn_parts.py)
        try:
            from drawn_parts import drawn
            out = bd.Compound(children=list(out.children) + list(drawn(cool).children))
        except Exception:
            pass
    return out


_DETAIL: Dict[object, object] = {}


def display_shape(shape, min_dim: float = 0.0):
    """what to show for a part: a catalogue part (board(), label "board:<model>") with a real model (detail()) as that
    model at the part's placement, else the part itself. For the eye only: the checks keep the envelope."""
    lab = str(getattr(shape, "label", "") or "")
    if not lab.startswith("board:"):
        return shape
    model, cool = (lab.split(":") + [""])[1:3]
    if (model, cool) not in _DETAIL:
        _DETAIL[(model, cool)] = detail(model, cool)     # (fetched and read once per model, cooling and process)
    det = _DETAIL[(model, cool)]
    if det is None:
        return shape
    if min_dim > 0:                                  # (the viewer's copy: an 0402's 1 mm solids are invisible there and
        key = (model, cool, min_dim)                 #  make a real board's GLB 70 MB; the Pi 5: 2679 -> 327 solids)
        if key not in _DETAIL:
            items = list(det.children) or det.solids()
            keep = [q for q in items if max(tuple(q.bounding_box().size)) >= min_dim]
            _DETAIL[key] = bd.Compound(children=keep) if len(items) > 300 and keep else det
        det = _DETAIL[key]
    from vendor_parts import placed
    out = placed(det, shape.location)
    rs = info(model).get("render_solids")
    if not rs and min_dim > 0 and not any(getattr(c, "color", None) is not None
                                          for c in list(getattr(out, "children", ()))[:50] + out.solids()[:50]):
        sol = sorted(out.solids(), key=lambda q: -q.volume)   # (a maker's model with no colours, the Pi 5's: the board
        for i, so in enumerate(sol):                          #  in its colour, the tall metal connectors silver, the
            h = so.bounding_box().size                        #  flat chips black)
            so.color = bd.Color(info(model).get("color", "#2e7d32") if i == 0 else "#c9ccd1" if min(h.X, h.Y, h.Z) > 3.0 else "#202124")
        out = bd.Compound(children=sol) if sol else out
    if rs:                                           # (its own colours, as the renders give it: the viewer keeps them)
        sol = sorted(out.solids(), key=lambda q: -q.volume)
        for i, so in enumerate(sol):
            so.color = bd.Color(rs.get(i, rs.get("rest", ("#808080",)))[0])
        out = bd.Compound(children=sol)
    out.label = lab
    return out


def placeholders(ns: Dict, parts, found: Optional[Dict] = None) -> Dict[str, str]:
    """{part: why} for every part that stands in for the real one: declared in PLACEHOLDER ({name: why} or [names]; an
    abstract block placed to settle the layout first, a bought part drawn as its envelope), and every catalogue part whose
    entry is not verified (its size assumed). The checks still run on them; the viewer stripes them; a design with any
    left is not finished."""
    out: Dict[str, str] = {}
    found = find_boards(parts) if found is None else found
    for n, f in found.items():
        c = CATALOG.get(f.get("model"), {})
        if not c.get("verified", True):
            out[n] = f"catalogue size assumed, not measured ({c.get('source') or c.get('title') or f.get('model')})"[:200]
    decl = ns.get("PLACEHOLDER")
    names = [n for n, _ in parts] if not isinstance(parts, dict) else list(parts)
    if isinstance(decl, dict):
        out.update({str(k): str(v)[:200] for k, v in decl.items() if str(k) in names})
    elif isinstance(decl, (list, tuple, set)):
        out.update({str(k): "declared a placeholder" for k in decl if str(k) in names})
    return out


def references(ns: Dict, parts) -> Dict[str, Dict]:
    """{part: {"like", "url"}} from REFERENCES: the real product each choice follows (the rear pod as on a 1/12 pan car),
    with the source read. "design" (any key that is not a part) is the design as a whole."""
    decl = ns.get("REFERENCES")
    if not isinstance(decl, dict):
        return {}
    out = {}
    for k, v in decl.items():
        v = {"like": v} if isinstance(v, str) else v if isinstance(v, dict) else {}
        like, url = str(v.get("like") or "")[:200], str(v.get("url") or "")[:300]
        if like:
            out[str(k)] = {"like": like, **({"url": url} if url.startswith(("http://", "https://")) else {})}
    return out


def wire_parts(ns: Dict, parts) -> Dict[str, Dict]:
    """{part: its ELECTRICAL wire (or {})} for every modelled wire (pcad.cable): named in an ELECTRICAL wire's "cable",
    or a part called "cable*". Cut to length from a reel, never drawn, printed or cut from sheet."""
    names = [n for n, _ in parts] if not isinstance(parts, dict) else list(parts)
    elec = ns.get("ELECTRICAL") if isinstance(ns.get("ELECTRICAL"), dict) else {}
    by = {str(w["cable"]): w for w in elec.get("wires") or [] if isinstance(w, dict) and w.get("cable")}
    return {n: by.get(n, {}) for n in names if n in by or str(n).startswith("cable")}


def apply_catalogue(ns: Dict, parts) -> Dict[str, Dict]:
    """Give every board() part in ``parts`` its catalogue mass, colour and material and list it as PURCHASED, in the
    program namespace ``ns`` (the program's own values win). Shared by the runner and the MuJoCo export, so a
    simulated robot carries its battery's real mass. Returns find_boards(parts)."""
    found = find_boards(parts)
    if found:
        ns["PURCHASED"] = list(ns.get("PURCHASED") or []) + [n for n in found if n not in (ns.get("PURCHASED") or [])]
        for key, field in (("MASSES", "mass_g"), ("COLORS", "color"), ("MATERIALS", "title")):
            d = ns.get(key) if isinstance(ns.get(key), dict) else {}
            for n, f in found.items():
                d.setdefault(n, info(f["model"])[field])
            ns[key] = d
    return found


def find_boards(parts) -> Dict[str, Dict]:
    """{part name: {"model", "cooling", "loc", "placed_ok"}} for every part made by board()"""
    out = {}
    for name, sh in parts:
        lab = str(getattr(sh, "label", "") or "")
        if not lab.startswith("board:"):
            continue
        _, model, cool = (lab.split(":") + ["", ""])[:3]
        if model not in CATALOG:
            continue
        loc = sh.location
        ok = True
        try:                                           # the label survives .rotate(); the placement does not
            ref = board(model, cool).moved(loc).bounding_box()
            b = sh.bounding_box()
            ok = all(abs(a - c) < 0.5 for a, c in zip((ref.min.X, ref.min.Y, ref.min.Z, ref.max.X, ref.max.Y, ref.max.Z),
                                                      (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)))
        except Exception:
            ok = False
        out[name] = {"model": model, "cooling": cool or "bare", "loc": loc, "placed_ok": ok}
    return out


def _envelope(p: Dict):
    k = p["kind"]
    if k in ("box", "air", "rf"):
        return _boxsolid(p["min"], p["max"])
    at, dv = bd.Vector(*p["at"]), bd.Vector(*p["dir"]).normalized()
    pl = bd.Plane(origin=at + dv * 0.05, z_dir=dv)
    if k in ("plug", "reach"):
        return bd.Solid.make_cylinder(float(p["d"]) / 2, float(p["length"]), pl)
    if k == "view":
        a = float(p.get("aperture", 1.0))
        return bd.Solid.make_cone(a, a + float(p["range"]) * math.tan(math.radians(float(p["half_deg"]))),
                                  float(p["range"]), pl)
    raise ValueError(k)


def _flat(s):
    """a placed Compound (Pos(...) * board(...)) carries its placement as the compound's own location, which OCC's
    booleans drop for some compounds (the pack was intersected at the origin): rebuild it from its solids, which
    carry the placement"""
    from OCP.gp import gp_TrsfForm
    hit = _FLAT.get(id(s))
    if hit is not None and hit[0] is s:
        return hit[1]
    out = s
    if isinstance(s, bd.Compound) and s.wrapped is not None and \
            s.wrapped.Location().Transformation().Form() != gp_TrsfForm.gp_Identity:
        sol = s.solids()
        if sol:
            out = bd.Compound(children=list(sol))
    if len(_FLAT) > 512:
        _FLAT.clear()
    _FLAT[id(s)] = (s, out)                  # (keeps s alive, so its id is not reused while cached)
    return out


_FLAT: Dict[int, tuple] = {}


def _overlap(a, b) -> float:
    from pcad import cached_bbox
    ab, bb = cached_bbox(a), cached_bbox(b)
    if (ab.max.X < bb.min.X or ab.min.X > bb.max.X or ab.max.Y < bb.min.Y or ab.min.Y > bb.max.Y
            or ab.max.Z < bb.min.Z or ab.min.Z > bb.max.Z):
        return 0.0
    fa, fb = _flat(a), _flat(b)
    try:                                   # the cached meshes first: a shell or a long cable's box overlaps many
        from kinematics import _manifold   # envelopes it never touches, and each exact boolean on it costs memory
        ma, mb = _manifold(fa), _manifold(fb)
        if ma is not None and mb is not None and (ma ^ mb).volume() < 1e-3:
            return 0.0
    except Exception:
        pass
    try:
        return float((fa & fb).volume)
    except Exception:
        return 0.0


def _air_blocked(p: Dict, loc, others, n: int = 10):
    """an air path (a box): the share of its cross-section, seen along its thinnest side (the flow), that a part
    blocks, from an n x n grid of thin columns"""
    lo, hi = p["min"], p["max"]
    size = [hi[i] - lo[i] for i in range(3)]
    ax = min(range(3), key=lambda i: size[i])
    u, v = [i for i in range(3) if i != ax]
    near = [(nm, sh) for nm, sh in others if _overlap(sh, _boxsolid(lo, hi).moved(loc)) > 0.0]
    if not near:
        return 0.0, []
    blocked, who = 0, set()
    for i in range(n):
        for j in range(n):
            c0, c1 = list(lo), list(hi)
            cu = lo[u] + (i + 0.5) * size[u] / n
            cv = lo[v] + (j + 0.5) * size[v] / n
            c0[u], c1[u], c0[v], c1[v] = cu - 0.3, cu + 0.3, cv - 0.3, cv + 0.3
            col = _boxsolid(c0, c1).moved(loc)
            hit = [nm for nm, sh in near if _overlap(sh, col) > 0.01]
            if hit:
                blocked += 1
                who.update(hit)
    return round(blocked / (n * n), 3), sorted(who)


def _scan_blocked(p: Dict, loc, others) -> List[Dict]:
    """a lidar's scan plane: 72 rays at 5 deg; the parts each one hits"""
    at = bd.Vector(*p["at"])
    hits: Dict[str, int] = {}
    r0, r1, band = float(p["r_in"]), float(p["range"]), float(p.get("band", 6.0))
    for k in range(72):
        a = math.radians(5.0 * k)
        mid = (r0 + r1) / 2
        ray = (bd.Pos(at.X + mid * math.cos(a), at.Y + mid * math.sin(a), at.Z) * bd.Rot(0, 0, math.degrees(a))
               * bd.Box(r1 - r0, 1.0, band)).moved(loc)
        for n, sh in others:
            if _overlap(sh, ray) > 0.05:
                hits[n] = hits.get(n, 0) + 1
    return [{"part": n, "deg": 5.0 * c} for n, c in sorted(hits.items(), key=lambda kv: -kv[1])]


def board_report(parts, decl: Optional[Dict] = None, materials: Optional[Dict] = None,
                 electrical: Optional[Dict] = None) -> List[Dict]:
    """``electrical``: the program's ELECTRICAL; a wire's modelled cable ("cable") is what the plug ports of the
    boards at its two ends are for, so it does not block them (it still counts against air, view and RF ports)"""
    decl = decl if isinstance(decl, dict) else {}
    own: Dict[str, set] = {}
    if isinstance(electrical, dict):
        comps = electrical.get("components") or {}
        for w in electrical.get("wires") or []:
            if isinstance(w, dict) and w.get("cable"):
                for k in ("from", "to"):
                    pn_ = (comps.get(str(w.get(k)).split(".")[0]) or {}).get("part")
                    if pn_:
                        own.setdefault(pn_, set()).add(w["cable"])
    materials = materials if isinstance(materials, dict) else {}
    found = find_boards(parts)
    out = []
    for name, f in found.items():
        c, cfg = info(f["model"]), (decl.get(name) or {})
        row = {"part": name, "model": f["model"], "title": c["title"], "cooling": f["cooling"],
               "verified": bool(c.get("verified")), "ports": [], "problems": [], "notes": []}
        out.append(row)
        if f["cooling"] != "bare" and c.get("cooling_note"):
            row["notes"].append(f"'{name}': {c['cooling_note']}.")
        if not c.get("verified"):
            row["notes"].append(f"'{name}' ({c['title']}): catalogue geometry is from {c['source']}; check it against "
                                f"the maker's drawing before cutting openings.")
        if not f["placed_ok"]:
            row["problems"].append(f"'{name}' was moved with .rotate()/.translate() (or edited) after board(): place it "
                                   f"as Pos(...) * Rot(...) * board(...) so its ports and holes can be checked.")
            continue
        loc = f["loc"]
        others = [(n, sh) for n, sh in parts if n != name]
        use, waive = set(cfg.get("use") or []), dict(cfg.get("waive") or {})
        allow = {k: set(v) for k, v in (cfg.get("allow") or {}).items()}
        see = set(cfg.get("see_through") or [])
        for p in c.get("ports", []):
            pn = p["name"]
            if pn in waive:
                row["notes"].append(f"'{name}' {pn}: not checked ({waive[pn]}).")
                continue
            if not (p.get("needed") or pn in use):
                continue
            skip = allow.get(pn, set()) | (see if p["kind"] in ("view", "scan") else set()) | \
                (own.get(name, set()) if p["kind"] not in ("view", "scan", "air", "rf") else set())
            cand = [(n, sh) for n, sh in others if n not in skip]
            pr = {"name": pn, "kind": p["kind"]}
            if p["kind"] == "scan":
                hits = _scan_blocked(p, loc, cand)
                pr["blocked_by"] = hits
                tot = sum(h["deg"] for h in hits)
                pr["blocked_deg"] = tot
                if tot > float(p.get("max_blocked_deg", 30)):
                    row["problems"].append(
                        f"'{name}' {pn}: {tot:g} deg of the scan is blocked by "
                        + ", ".join(f"'{h['part']}' ({h['deg']:g} deg)" for h in hits)
                        + f" (allowed {p.get('max_blocked_deg', 30):g}): raise the sensor or move what is in the plane.")
                row["ports"].append(pr)
                continue
            if p["kind"] == "air":
                frac, hits = _air_blocked(p, loc, cand)
                pr["blocked_by"], pr["blocked_fraction"] = hits, frac
                row["ports"].append(pr)
                if frac > float(p.get("max_blocked", 0.4)):
                    row["problems"].append(
                        f"'{name}' {pn}: {frac * 100:.0f} % of the airflow path is blocked (seen along the flow) by "
                        + ", ".join(f"'{h}'" for h in hits) + ": open a grille there (at least 60 % open) or move it.")
                continue
            env = _envelope(p).moved(loc)
            ev = env.volume
            hits = []
            for n, sh in cand:
                if p["kind"] == "rf" and not CONDUCTIVE.search(str(materials.get(n, ""))):
                    continue
                v = _overlap(sh, env)
                if v > 0.5:
                    h_ = {"part": n, "volume": round(v, 1), "fraction": round(v / ev, 3)}
                    try:                                  # where (a Pi case's corner column in a plug's room was
                        c_ = (sh & env).bounding_box().center()   # reported with no place to look)
                        h_["at"] = [round(c_.X, 1), round(c_.Y, 1), round(c_.Z, 1)]
                    except Exception:
                        pass
                    hits.append(h_)
            pr["blocked_by"] = hits
            row["ports"].append(pr)
            if not hits:
                continue
            what = ", ".join(f"'{h['part']}'" + (f" around {tuple(h['at'])}" if h.get("at") else "") for h in hits)
            if p["kind"] == "rf":
                row["problems"].append(f"'{name}' {pn}: conductive {what} inside the antenna keep-out (detunes and "
                                       f"shields it): use plastic there or move the board.")
            elif p["kind"] == "view":
                row["problems"].append(f"'{name}' {pn}: the field of view ({p['half_deg']:g} deg half angle, checked to "
                                       f"{p['range']:g} mm) is blocked by {what}: open a window, move the sensor, or list "
                                       f"a transparent part in BOARDS['{name}']['see_through'].")
            else:
                verb = "a finger cannot reach it" if p["kind"] == "reach" else "the plug cannot go in or its cable has no way out"
                row["problems"].append(f"'{name}' {pn}{' (' + p['why'] + ')' if p.get('why') else ''}: blocked by {what}: "
                                       f"{verb}. Open the enclosure there or move the board"
                                       f"{'' if p.get('needed') else ', or drop it from use'}.")
        _mount(row, name, c, loc, others)
        if cfg.get("remove"):
            _removal(row, name, c, f, cfg, others)
    return out


def port_envelopes(parts, decl: Optional[Dict] = None) -> Dict[str, object]:
    """{"<part> <port>": world solid} for every checked port (needed or in use): the room an opening may serve"""
    decl = decl if isinstance(decl, dict) else {}
    out = {}
    for name, f in find_boards(parts).items():
        if not f["placed_ok"]:
            continue
        cfg = decl.get(name) or {}
        use, waive = set(cfg.get("use") or []), set((cfg.get("waive") or {}).keys())
        for p in info(f["model"]).get("ports", []):
            if p["kind"] == "scan" or p["name"] in waive or not (p.get("needed") or p["name"] in use):
                continue
            try:
                out[f"{name} {p['name']}"] = _envelope(p).moved(f["loc"])
            except Exception:
                pass
    return out


def _probe_ring(x, y, z0, z1, r_in=1.6, r_out=2.8):
    h = z1 - z0
    return (bd.Pos(x, y, z0) * (bd.Cylinder(r_out, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
                                - bd.Cylinder(r_in, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))))


def _mount(row, name, c, loc, others):
    T = (c.get("pcb") or c.get("body") or c.get("size"))[2]
    if c.get("mount") == "holes" and c.get("holes"):
        held = []
        for k, (x, y) in enumerate(c["holes"]):
            r_in = float(c["hole_d"]) / 2 + 0.15
            probes = [_probe_ring(x, y, -0.6, -0.05, r_in).moved(loc), _probe_ring(x, y, T + 0.05, T + 0.6, r_in).moved(loc)]
            if any(_overlap(sh, pr) > 0.05 for pr in probes for _, sh in others):
                held.append(k)
        need = min(3, len(c["holes"]))
        row["mount"] = {"holes": len(c["holes"]), "held": len(held)}
        if len(held) < need:
            row["problems"].append(
                f"'{name}' is held at {len(held)} of its {len(c['holes'])} mounting holes ({c.get('screw', '')} screws): "
                f"add standoffs or bosses under the holes (at least {need}); a board held by its connectors cracks.")
        elif len(held) < len(c["holes"]):
            row["notes"].append(f"'{name}': {len(held)} of {len(c['holes'])} holes held.")
        return
    if c.get("holes") and c.get("hole_d"):           # a header-mounted board screwed down by its holes instead (a
        held = 0                                     # GY-521 on two standoffs): held at every hole is held
        for x, y in c["holes"]:
            r_in = float(c["hole_d"]) / 2 + 0.15
            probes = [_probe_ring(x, y, -0.6, -0.05, r_in).moved(loc), _probe_ring(x, y, T + 0.05, T + 0.6, r_in).moved(loc)]
            held += any(_overlap(sh, pr) > 0.05 for pr in probes for _, sh in others)
        if held >= min(2, len(c["holes"])) and held == len(c["holes"]):
            row["mount"] = {"holes": len(c["holes"]), "held": held}
            return
    L, W = (c.get("pcb") or c.get("body") or c.get("size"))[:2]
    # a part soldered through a board seats on its body (the pins pass through); others sit on their lowest feature
    zs = 0.0 if c.get("mount") == "pins" else min([lo[2] for _, lo, _ in c.get("blocks", [])] + [0.0])
    slab = _boxsolid((0, 0, zs - 0.6), (L, W, zs - 0.05)).moved(loc)
    sides = [_boxsolid((-0.6, 0, 0), (-0.05, W, T)), _boxsolid((L + 0.05, 0, 0), (L + 0.6, W, T)),
             _boxsolid((0, -0.6, 0), (L, -0.05, T)), _boxsolid((0, W + 0.05, 0), (L, W + 0.6, T))]
    probes = [slab] + [s.moved(loc) for s in sides]
    if c.get("mount") == "headers" and zs < -0.3:    # its header pins' span: a socket round them, or the board they
        probes.append(_boxsolid((0, 0, zs + 0.5), (L, W, -0.3)).moved(loc))   # are soldered through, holds it
    touch = [n for n, sh in others if any(_overlap(sh, pr) > 0.05 for pr in probes)]
    row["mount"] = {"kind": c.get("mount"), "touching": touch}
    if not touch:
        row["problems"].append(f"'{name}' ({c.get('mount')} mounted) touches nothing: give it a socket, cradle, strap "
                               f"or bracket.")


def _removal(row, name, c, f, cfg, others):
    dv = bd.Vector(*cfg["remove"]).normalized()
    ref = board(f["model"], f["cooling"]).moved(f["loc"])
    bb = ref.bounding_box()
    ext = abs(dv.X) * bb.size.X + abs(dv.Y) * bb.size.Y + abs(dv.Z) * bb.size.Z + 5.0
    keep = set(cfg.get("retainers") or [])
    hits = []
    steps = 6
    for k in range(1, steps + 1):
        moved = ref.moved(bd.Location(dv * (ext * k / steps)))
        for n, sh in others:
            if n in keep or n in [h["part"] for h in hits]:
                continue
            v = _overlap(sh, moved)
            if v > 1.0:
                hits.append({"part": n, "at_mm": round(ext * k / steps, 1), "volume": round(v, 1)})
    row["removal"] = {"dir": [round(dv.X, 3), round(dv.Y, 3), round(dv.Z, 3)], "blocked_by": hits}
    if hits:
        row["problems"].append(f"'{name}' cannot come out along {tuple(row['removal']['dir'])}: it hits "
                               + ", ".join(f"'{h['part']}' after {h['at_mm']:g} mm" for h in hits)
                               + " (list straps and latches that are undone first in 'retainers').")
