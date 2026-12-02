"""
Prometheus Arena: 20 realistic prototype requests in 4 tiers (in the spirit of
CAD Arena), scored with executable property checks (in the spirit of CADTests).

    python -m cad_bench.arena run <run_name>        # build + check generations/<run>/A*.py
    python -m cad_bench.arena prompts               # print the prompts

Checks are written from the request text alone, before any generation, and
are deliberately origin-agnostic: they look at bbox size (optionally sorted),
counts of cylindrical features of a given diameter, radial lobe counts
(teeth), solid counts, volume bands, and material probes at positions
expressed as fractions of the bounding box.
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

BENCH = Path(__file__).resolve().parent
sys.path.insert(0, str(BENCH.parent))


@dataclass
class ArenaTask:
    id: str
    tier: int
    title: str
    prompt: str
    checks: List[Dict[str, Any]] = field(default_factory=list)


T = ArenaTask
TASKS: List[ArenaTask] = [
    # ---------------- Tier 1: basic parts ----------------
    T("A01", 1, "M8 flat washer",
      "ISO 7089 flat washer for M8: outer diameter 16 mm, inner diameter 8.4 mm, 1.6 mm thick.",
      [{"type": "size_sorted", "value": [1.6, 16, 16]}, {"type": "holes", "d": 8.4, "count": 1}, {"type": "solids", "value": 1},
       {"type": "volume", "value": math.pi / 4 * (16 ** 2 - 8.4 ** 2) * 1.6, "tol": 0.03}]),
    T("A02", 1, "Mounting plate",
      "Aluminium mounting plate 100 x 60 x 5 mm with four 5.5 mm through holes, each hole centre 8 mm from the two nearest edges, and 5 mm radius rounded corners.",
      [{"type": "size", "value": [100, 60, 5]}, {"type": "holes", "d": 5.5, "count": 4},
       {"type": "probe", "at": [0.08, 0.1333, 0.5], "material": False},
       {"type": "probe", "at": [0.004, 0.006, 0.5], "material": False},
       {"type": "probe", "at": [0.5, 0.5, 0.5], "material": True}]),
    T("A03", 1, "L bracket",
      "L bracket bent from 4 mm plate: horizontal leg 50 mm long, vertical leg 40 mm tall, 30 mm wide. Each leg has two 5.5 mm holes, 15 mm apart, centred across the width.",
      [{"type": "size_sorted", "value": [30, 40, 50]}, {"type": "holes", "d": 5.5, "count": 4}, {"type": "solids", "value": 1},
       {"type": "volume", "value": (50 * 30 * 4 + 36 * 30 * 4) - 4 * math.pi * 2.75 ** 2 * 4, "tol": 0.06}]),
    T("A04", 1, "Spacer sleeve",
      "Spacer sleeve: outer diameter 12 mm, bore 6.4 mm, 20 mm long, 0.5 mm chamfer on all four circular edges.",
      [{"type": "size_sorted", "value": [12, 12, 20]}, {"type": "holes", "d": 6.4, "count": 1},
       {"type": "volume", "value": math.pi / 4 * (12 ** 2 - 6.4 ** 2) * 20, "tol": 0.05}]),
    T("A05", 1, "Hex standoff",
      "Female-female hex standoff for M3: 5.5 mm across flats, 10 mm long, M3 tapped through hole (use 2.5 mm tap drill diameter).",
      [{"type": "size_sorted", "value": [5.5, 6.35, 10], "tol": 0.03}, {"type": "holes", "d": 2.5, "count": 1}, {"type": "solids", "value": 1}]),

    # ---------------- Tier 2: mechanical components ----------------
    T("A06", 2, "Spur gear",
      "Spur gear, module 2, 24 teeth, 20 degree pressure angle, 10 mm face width, 8 mm bore with a 3 mm wide keyway, and a 16 mm diameter hub extending 6 mm from one face.",
      [{"type": "size_sorted", "value": [16, 52, 52], "tol": 0.03}, {"type": "lobes", "z_frac": 0.2, "r_frac": 0.96, "count": 24},
       {"type": "probe", "at": [0.5, 0.5, 0.5], "material": False}, {"type": "solids", "value": 1}]),
    T("A07", 2, "Pipe flange",
      "Weld-neck style pipe flange: flange disc 115 mm diameter and 16 mm thick with four 14 mm bolt holes on an 85 mm pitch circle; a 45 mm diameter neck rising 30 mm above the disc; 33.7 mm through bore.",
      [{"type": "size_sorted", "value": [46, 115, 115], "tol": 0.02}, {"type": "holes", "d": 14, "count": 4}, {"type": "holes", "d": 33.7, "count": 1},
       {"type": "solids", "value": 1}]),
    T("A08", 2, "Pillow block",
      "Pillow block bearing housing for a 608 bearing (22 mm OD, 7 mm wide) with the shaft axis 20 mm above the base. Base 70 x 22 x 8 mm with two 6.5 mm slots (12 mm long) for M6 bolts, 55 mm apart. The bearing seat is a 22 mm bore, with a 12 mm through hole behind a 1 mm shoulder.",
      [{"type": "size", "value": [70, 22, 36], "tol": 0.12}, {"type": "holes", "d": 22, "count": 1, "min": True}, {"type": "solids", "value": 1}]),
    T("A09", 2, "Stepped shaft",
      "Stepped shaft: 10 mm diameter x 20 mm, then 12 mm diameter x 30 mm, then 10 mm diameter x 15 mm (65 mm overall). The 12 mm section has a 4 mm wide, 2.5 mm deep, 20 mm long keyway. 0.5 mm chamfers on both ends.",
      [{"type": "size_sorted", "value": [12, 12, 65]}, {"type": "solids", "value": 1},
       {"type": "volume", "value": math.pi / 4 * (100 * 35 + 144 * 30) - 4 * 2.5 * 20, "tol": 0.04}]),
    T("A10", 2, "V-belt pulley",
      "Single-groove V-belt pulley, 60 mm outer diameter, 16 mm wide, 38 degree groove 7 mm deep, 8 mm bore with an M4 set-screw hole through the hub side.",
      [{"type": "size_sorted", "value": [16, 60, 60], "tol": 0.03}, {"type": "holes", "d": 8, "count": 1, "min": True}, {"type": "solids", "value": 1},
       {"type": "probe", "at": [0.5, 0.97, 0.5], "material": False, "axis_note": "groove at mid-width near the rim (any orientation)", "any_axis": True}]),

    # ---------------- Tier 3: products / complex parts ----------------
    T("A11", 3, "Raspberry Pi 4 case base",
      "Raspberry Pi 4 case bottom: internal cavity 88 x 59 mm, 2 mm walls and floor, 20 mm tall overall, 3 mm outside corner radius. Four M2.5 standoffs (6 mm OD, 2.5 mm hole, 5 mm tall) on the Pi's 58 x 49 mm mounting pattern. Cut-outs in the walls for the USB-C and two micro-HDMI ports on one long side.",
      [{"type": "size", "value": [92, 63, 20], "tol": 0.03}, {"type": "holes", "d": 2.5, "count": 4, "min": True}, {"type": "solids", "value": 1},
       {"type": "probe", "at": [0.5, 0.5, 0.95], "material": False}, {"type": "probe", "at": [0.5, 0.5, 0.02], "material": True}]),
    T("A12", 3, "NEMA 17 motor mount",
      "NEMA 17 stepper motor mount: L-shaped bracket from 5 mm plate, 45 x 45 mm motor face with a 23 mm pilot hole and four 3.4 mm holes on the 31 mm square pattern; base leg 45 x 40 mm with two 5.5 mm slots for mounting; two triangular gussets.",
      [{"type": "holes", "d": 3.4, "count": 4}, {"type": "holes", "d": 23, "count": 1}, {"type": "solids", "value": 1},
       {"type": "size_sorted", "value": [40, 45, 45], "tol": 0.15}]),
    T("A13", 3, "Pin-fin heat sink",
      "Straight-fin heat sink: 40 x 40 mm base, 3 mm thick, with 9 parallel fins 1.2 mm thick and 15 mm tall running the full 40 mm length, evenly spaced across the width.",
      [{"type": "size", "value": [40, 40, 18], "size_any_xy": True}, {"type": "solids", "value": 1},
       {"type": "volume", "value": 40 * 40 * 3 + 9 * 1.2 * 15 * 40, "tol": 0.04},
       {"type": "fins", "count": 9, "z_frac": 0.7}]),
    T("A14", 3, "Butt hinge leaf pair",
      "Butt hinge, 50 mm long, each leaf 20 mm wide and 2 mm thick, 5-knuckle barrel of 6 mm outer diameter with a 2.5 mm pin hole, three countersunk screw holes per leaf. Model both leaves opened flat and the pin.",
      [{"type": "size_sorted", "value": [6, 46, 50], "tol": 0.1}, {"type": "min_solids", "value": 2}]),
    T("A15", 3, "Phone stand",
      "Desk phone stand, 70 mm wide: a sloped back rest at 65 degrees from horizontal, a front lip 12 mm tall to hold the phone, a 10 x 6 mm cable slot through the base under the phone, base footprint about 80 mm deep, 4 mm wall thickness.",
      [{"type": "solids", "value": 1}, {"type": "dim", "axis": "any", "value": 70, "tol": 0.02},
       {"type": "dim", "axis": "any", "value": 80, "tol": 0.2}]),

    # ---------------- Tier 4: assemblies ----------------
    T("A16", 4, "Gear pair on plate",
      "Gear pair assembly: 20-tooth and 40-tooth spur gears, module 1.5, 8 mm face width, meshing at the correct centre distance, each on its own 6 mm steel shaft 30 mm long, shafts pressed into a 100 x 60 x 6 mm base plate.",
      [{"type": "min_solids", "value": 3}, {"type": "center_distance", "value": 45.0, "tol": 0.02},
       {"type": "dim", "axis": "any", "value": 100, "tol": 0.05}]),
    T("A17", 4, "Bolted joint",
      "Bolted joint: two 40 x 40 x 8 mm plates stacked, clamped with an M8 x 30 hex bolt through 9 mm holes, a washer under the head and under the nut, and an M8 hex nut.",
      [{"type": "min_solids", "value": 5}, {"type": "holes", "d": 9, "count": 2, "min": True},
       {"type": "dim", "axis": "any", "value": 40, "tol": 0.02}]),
    T("A18", 4, "Planetary gear set",
      "Planetary gear stage, module 1: 12-tooth sun, three 18-tooth planets equally spaced, 48-tooth internal ring gear, 8 mm face width, planet carrier plate with three 3 mm pins.",
      [{"type": "min_solids", "value": 5}, {"type": "lobes", "z_frac": 0.5, "r_frac": 0.1, "count": 0, "skip": True}]),
    T("A19", 4, "Quadcopter frame",
      "250-class X quadcopter frame: 250 mm motor-to-motor diagonal, 3 mm carbon plate arms 20 mm wide, 30.5 x 30.5 mm flight-controller hole pattern (M3) in a central body plate, motor mounts with four M3 holes on a 16 x 19 mm pattern at each arm tip, 12 mm motor shaft clearance hole.",
      [{"type": "diag_motor", "value": 250, "tol": 0.03}, {"type": "holes", "d": 3.2, "count": 20, "min": True, "d_tol": 0.35}]),
    T("A20", 4, "Shaft in bearing housing",
      "Bearing housing assembly: a flanged housing (80 mm square flange, 10 mm thick, four 9 mm holes on a 60 mm square pattern) holding a 6204 bearing (20 x 47 x 14), and a 20 mm shaft 80 mm long through the bearing.",
      [{"type": "min_solids", "value": 3}, {"type": "holes", "d": 9, "count": 4}, {"type": "dim", "axis": "any", "value": 80, "tol": 0.02}]),

    # ---------------- Tier 5: stretch (lofts, sweeps, threads, special gearing) ----------------
    T("S01", 5, "Propeller",
      "Three-blade propeller, 120 mm diameter, 15 mm diameter x 10 mm hub with a 5 mm bore; blades twist from 35 degrees at the root to 12 degrees at the tip, chord 18 mm at the root tapering to 8 mm at the tip.",
      [{"type": "max_radius", "value": 60, "tol": 0.05}, {"type": "holes", "d": 5, "count": 1, "min": True},
       {"type": "solids", "value": 1}]),
    T("S02", 5, "Screw-top jar and lid",
      "Screw-top jar: 60 mm outer diameter, 70 mm tall, 2.5 mm walls, a real external thread (3 mm pitch, 2 turns) on the neck, and a matching lid with an internal thread; model both, lid screwed on.",
      [{"type": "min_solids", "value": 2}, {"type": "dim", "axis": "any", "value": 70, "tol": 0.2}]),
    T("S03", 5, "Bent pipe",
      "Tube, 20 mm outer diameter, 2 mm wall, running 80 mm along X, then a 90-degree bend (40 mm centreline radius) turning up into Z for 60 mm, then another 90-degree bend turning into Y for 50 mm.",
      [{"type": "solids", "value": 1}, {"type": "size_sorted", "value": [100, 130, 160], "tol": 0.1}]),
    T("S04", 5, "Herringbone gear",
      "Herringbone (double helical) gear, module 2, 30 teeth, 20 mm face width, 25 degree helix angle, 10 mm bore.",
      [{"type": "size_sorted", "value": [20, 67, 67], "tol": 0.06}, {"type": "lobes", "z_frac": 0.5, "r_frac": 0.97, "count": 30},
       {"type": "solids", "value": 1}]),
    T("S05", 5, "Bevel gear pair",
      "Pair of straight bevel gears at 90 degrees, module 2, 20 and 30 teeth, 12 mm face width, each with a bore, meshing.",
      [{"type": "min_solids", "value": 2}]),
    T("S06", 5, "Worm drive",
      "Worm and worm wheel: single-start worm, module 2, 20 mm pitch diameter, 40 mm long; 30-tooth worm wheel, 15 mm thick, at the correct centre distance.",
      [{"type": "min_solids", "value": 2}, {"type": "center_distance", "value": 40.0, "tol": 0.05, "skip": True}]),
    T("S07", 5, "Knurled knob",
      "Knurled thumb knob: 30 mm diameter, 12 mm tall, 30 straight knurl ridges around the rim, domed top, hex nut trap for an M6 nut in the underside and a 6.4 mm through hole.",
      [{"type": "size_sorted", "value": [12, 30, 30], "tol": 0.08}, {"type": "lobes", "z_frac": 0.3, "r_frac": 0.985, "count": 30},
       {"type": "solids", "value": 1}]),
    T("S08", 5, "Fan duct",
      "Fan duct adapter: 40 x 40 mm square flange (3 mm thick, 4 M3 holes on 32 mm spacing) transitioning over 35 mm to a 30 mm outer diameter round outlet, 1.6 mm walls, hollow through.",
      [{"type": "solids", "value": 1}, {"type": "holes", "d": 3.4, "count": 4}, {"type": "probe", "at": [0.5, 0.5, 0.5], "material": False}]),
    T("S09", 5, "Ergonomic handle",
      "Tool handle, 110 mm long, turned profile swelling from 22 mm at the ferrule end to 32 mm diameter at 70 mm then tapering to a 26 mm rounded butt, with a 6 mm x 60 mm deep bore for the tool shank.",
      [{"type": "size_sorted", "value": [32, 32, 110], "tol": 0.05}, {"type": "solids", "value": 1}, {"type": "holes", "d": 6, "count": 1, "min": True}]),
    T("S10", 5, "Living-hinge box",
      "Print-in-place pill box: 60 x 40 x 20 mm, 1.6 mm walls, lid and base joined by a 0.4 mm thick living hinge along one long edge, lid shown opened flat.",
      [{"type": "solids", "value": 1}, {"type": "dim", "axis": "any", "value": 60, "tol": 0.03}]),
    # ---------------- Tier 6: hard single parts ----------------
    T("H01", 6, "Gearbox housing",
      "Open-top gearbox housing: outside 120 x 80 x 60 mm (X x Y x Z), 5 mm walls and floor. Two 22 mm bearing bores (for 608 bearings) go through both long walls (the walls normal to Y), on horizontal axes parallel to Y, 30 mm above the floor bottom, 45 mm apart and centred in X. Six M4 tapped holes (3.3 mm drill, 10 mm deep) in the top rim: one at each corner and one at the middle of each long wall, all on the wall centre line. Four 6.5 mm mounting holes through 10 mm wide, 5 mm thick feet that stick out 12 mm from each short end at the bottom.",
      [{"type": "size", "value": [144, 80, 60], "tol": 0.02}, {"type": "solids", "value": 1},
       {"type": "holes", "d": 22, "count": 2}, {"type": "axis_distance", "d1": 22, "d2": 22, "value": 45.0, "tol": 0.01},
       {"type": "holes", "d": 3.3, "count": 6}, {"type": "holes", "d": 6.5, "count": 4},
       {"type": "probe", "at": [0.5, 0.5, 0.6], "material": False}, {"type": "probe", "at": [0.5, 0.5, 0.04], "material": True}]),
    T("H02", 6, "Centrifugal impeller",
      "Centrifugal fan impeller: 80 mm diameter, 3 mm thick back plate, 8 backward-curved blades 1.5 mm thick and 12 mm tall standing on the back plate from a 24 mm inner diameter out to the rim, a 16 mm diameter hub 18 mm tall overall with a 5 mm bore (D-flat 0.5 mm deep).",
      [{"type": "size_sorted", "value": [18, 80, 80], "tol": 0.03}, {"type": "solids", "value": 1},
       {"type": "lobes", "z_frac": 0.5, "r_frac": 0.75, "count": 8}, {"type": "max_radius", "value": 40, "tol": 0.02},
       {"type": "probe", "at": [0.5, 0.5, 0.5], "material": False}]),
    T("H03", 6, "Crankshaft",
      "Single-throw crankshaft along X: 20 mm diameter main journal 25 mm long, a 10 mm thick crank web, a 16 mm diameter crank pin 20 mm long whose axis is offset 20 mm from the main axis, a second 10 mm web, then a second 20 mm x 25 mm main journal (90 mm overall). Webs are 50 mm long in the offset direction, 30 mm wide, with 15 mm end radii, centred between the two axes' span. A 6 x 3.5 mm keyway 18 mm long on the first journal.",
      [{"type": "solids", "value": 1}, {"type": "dim", "axis": "any", "value": 90, "tol": 0.01},
       {"type": "holes", "d": 16, "count": 1, "min": True}, {"type": "holes", "d": 20, "count": 1, "min": True},
       {"type": "axis_distance", "d1": 16, "d2": 20, "value": 20.0, "tol": 0.02}]),
    T("H04", 6, "GT2 timing pulley",
      "GT2 timing pulley, 20 teeth (2 mm pitch, pitch diameter 12.73 mm, outer diameter 12.22 mm), 7 mm toothed width between two 16 mm diameter, 1 mm thick flanges, on a 16 mm diameter hub 7 mm long with a 5 mm bore and one M3 set-screw hole (2.5 mm) radially through the hub. 16 mm overall length.",
      [{"type": "size_sorted", "value": [16, 16, 16], "tol": 0.03}, {"type": "solids", "value": 1},
       {"type": "holes", "d": 5, "count": 1, "min": True}, {"type": "holes", "d": 2.5, "count": 1, "min": True},
       {"type": "lobes_axis", "count": 20, "r": 5.9, "at_frac": 0.3}]),
    T("H05", 6, "Splined shaft",
      "Splined shaft along Z: 80 mm long. The first 60 mm carries a straight-sided spline DIN ISO 14 6 x 21 x 25 (6 splines, minor diameter 21 mm, major diameter 25 mm, spline width 5 mm); the remaining 20 mm is a plain 20 mm diameter journal. 1 mm chamfer on both ends, 6 mm centre drill hole 10 mm deep at the spline end.",
      # post-hoc fix (t0): a 6-spline section is legitimately 23.7 mm across flats in one bbox axis
      [{"type": "max_radius", "value": 12.5, "tol": 0.02}, {"type": "dim", "axis": "any", "value": 80, "tol": 0.01},
       {"type": "solids", "value": 1},
       {"type": "lobes_axis", "count": 6, "r": 11.5, "at_frac": 0.4}, {"type": "holes", "d": 20, "count": 1, "min": True},
       {"type": "holes", "d": 6, "count": 1, "min": True}]),
    T("H06", 6, "Pipe tee with flanges",
      "Equal pipe tee: 60.3 mm outer diameter, 4 mm wall, run 200 mm long along X, branch rising 100 mm along Z from the run axis. Each of the three ends has a 150 mm diameter, 18 mm thick flange with eight 18 mm bolt holes on a 120 mm pitch circle. Hollow through, bores intersect.",
      [{"type": "size", "value": [200, 150, 175], "tol": 0.02}, {"type": "solids", "value": 1},
       {"type": "holes", "d": 18, "count": 16},   # post-hoc fix (t0): coaxial holes on the two run flanges share axis keys (8 + 8) {"type": "holes", "d": 52.3, "count": 2, "min": True},
       {"type": "probe", "at": [0.5, 0.5, 75 / 175], "material": False}]),

    # ---------------- Tier 7: multi-part assemblies (define `parts`) ----------------
    T("M01", 7, "Single-stage gearbox",
      "Single-stage spur gearbox assembly: the H01 housing (open-top box 120 x 80 x 60, 5 mm walls, two 22 mm bearing bores through both long walls 45 mm apart at 30 mm height, feet omitted) with a 20-tooth and a 40-tooth module 1.5 spur gear (10 mm face width) meshing inside, each fixed on an 8 mm shaft 90 mm long. Each shaft is supported by two 608 bearings (8 x 22 x 7) pressed into the bores flush with the outside wall faces. Parts must not overlap (press fits line-to-line), gears with backlash.",
      [{"type": "min_parts", "value": 9}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "center_distance", "value": 45.0, "tol": 0.01, "gears": True}, {"type": "axis_distance", "d1": 22, "d2": 22, "value": 45.0, "tol": 0.01}]),
    T("M02", 7, "Enclosure with PCB",
      "Electronics enclosure assembly: base box 70 x 50 x 25 mm (2 mm walls, 3 mm corner radius), a 2 mm lid on top, a 60 x 40 x 1.6 mm PCB sitting on four 5 mm tall standoffs (on a 52 x 32 mm pattern, M3) and held by four M3 x 6 screws, and four M3 x 10 lid screws in the corners going into bosses. Parts must not overlap; screws pass through clearance holes into bosses with pilot holes.",
      [{"type": "min_parts", "value": 11}, {"type": "no_interference", "tol": 0.02}, {"type": "connected"},
       {"type": "stack_axes", "min_solids": 3, "count": 4}, {"type": "dim", "axis": "any", "value": 70, "tol": 0.03}]),
    T("M03", 7, "Toy car chassis",
      "Toy car rolling chassis: a 120 x 50 x 4 mm chassis plate with two axle blocks under it (front and rear, 80 mm apart), each block 50 x 10 x 10 mm with a 3.2 mm cross bore; two 3 mm steel axles 70 mm long through the blocks; four 30 mm diameter, 8 mm wide wheels with 3 mm bores on the axle ends. Parts must not overlap (line-to-line where fitted).",
      [{"type": "min_parts", "value": 9}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "stack_axes", "min_solids": 4, "count": 2}, {"type": "dim", "axis": "any", "value": 120, "tol": 0.02}]),
    T("M04", 7, "Pan-tilt servo mount",
      "Pan-tilt camera mount for two SG90 micro servos (body 22.5 x 12.2 x 22.7 mm, mounting tabs 32.3 mm across, 2 mm thick, 15.7 mm above the body bottom, output shaft 4.8 mm dia offset 5.9 mm from one end of the 22.5 mm side). Base bracket holding the pan servo shaft-up; a U-shaped tilt bracket (2.5 mm plate) screwed to the pan servo horn carrying the tilt servo with its shaft horizontal; a camera plate 30 x 30 x 2 on the tilt shaft. Include both servos as simple bodies. Parts must not overlap.",
      [{"type": "min_parts", "value": 5}, {"type": "no_interference", "tol": 0.01}, {"type": "connected"}]),
    T("M05", 7, "Universal joint",
      "Single universal (Cardan) joint: two identical yokes, each a 20 mm diameter hub 25 mm long with a 10 mm bore and two ears 6 mm thick with 6 mm pin holes on a 30 mm spread; a cross spider with four 6 mm trunnions (arm tip to tip 36 mm, 10 mm square centre block); yokes coaxial along Z, straight, the spider centred between them. Parts must not overlap (trunnions line-to-line in the ear holes).",
      [{"type": "min_parts", "value": 3}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "holes", "d": 10, "count": 2, "min": True}, {"type": "stack_axes", "min_solids": 2, "count": 2}]),
    T("M06", 7, "Bench vise",
      "Small bench vise: 120 x 60 x 15 mm base with a fixed jaw block 60 x 20 x 35 mm at one end; a sliding jaw 60 x 25 x 35 mm running on the base, opened to a 30 mm gap; an M10 lead screw 150 mm long (modelled as a 10 mm rod) along the centre line through the fixed jaw into a tapped hole in the sliding jaw, axis 25 mm above the base; a 6 mm tommy bar 80 mm long through the screw's outer end. Parts must not overlap.",
      [{"type": "min_parts", "value": 5}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "gap_between", "value": 30, "tol": 0.03}, {"type": "stack_axes", "min_solids": 3, "count": 1}]),
    T("M07", 7, "Hinged box",
      "Hinged storage box: base 100 x 60 x 40 mm with 2 mm walls, lid 100 x 60 x 10 mm with 2 mm walls, closed on the base; two hinges on the back long edge, each three knuckles (outer ones on the base, middle one on the lid) 8 mm diameter around a 3 mm pin; include the two pins. Knuckles 0.3 mm apart axially; parts must not overlap.",
      [{"type": "min_parts", "value": 4}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "stack_axes", "min_solids": 3, "count": 1},
       # post-hoc fix (t0): the 8 mm hinge barrel legitimately protrudes behind the box, so only X and Z are pinned
       {"type": "dim", "axis": "any", "value": 100, "tol": 0.02}, {"type": "dim", "axis": "any", "value": 50, "tol": 0.05}]),
    T("M08", 7, "Linear bearing carriage",
      "Linear slide: two 8 mm rods 200 mm long, 40 mm apart, held by two end blocks 60 x 15 x 20 mm; a carriage plate 60 x 60 x 6 mm carried on four LM8UU linear bearings (15 mm OD, 24 mm long, 8 mm bore) in clamp blocks under the plate, carriage in the middle of travel. Parts must not overlap (line-to-line fits).",
      [{"type": "min_parts", "value": 9}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "stack_axes", "min_solids": 3, "count": 2}, {"type": "dim", "axis": "any", "value": 200, "tol": 0.1}]),
    # ---------------- Tier 8: products with moving parts (named parts, kinematic checks) ----------------
    T("P01", 8, "Two-link arm",
      "Two-link robot arm, planar, printable: a base block 60 x 60 x 30 mm; an upper arm link 100 mm between pin centres (20 mm wide, 8 mm thick bars as a clevis, i.e. two plates either side) pinned to a lug on top of the base; a forearm link 80 mm between pin centres (single 8 mm plate, 16 mm wide) pinned between the upper arm's clevis plates at the elbow; 6 mm steel pins at both joints with 0.2 mm diametral clearance in the links. Pose: upper arm vertical, forearm horizontal. Name the parts base, upper_arm, forearm, shoulder_pin, elbow_pin.",
      [{"type": "min_parts", "value": 5}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "rotate_free", "part": "forearm", "about": "elbow_pin", "angles": [-60, -30, 30, 60]},
       {"type": "rotate_free", "part": "upper_arm", "about": "shoulder_pin", "angles": [-30, 30], "carry": ["forearm", "elbow_pin"]},
       {"type": "stack_axes", "min_solids": 3, "count": 2}]),
    T("P02", 8, "Box with opening lid",
      "Printable hinged box: base 80 x 50 x 30 mm, 2 mm walls; lid 80 x 50 x 8 mm, 2 mm walls, closed on the base; a print-in-place style hinge along the back long edge: 5 knuckles 7 mm diameter on a 2.5 mm pin, 0.4 mm axial gaps, base and lid knuckles alternating, 0.3 mm radial clearance on the pin in the lid knuckles. The lid must be able to open to 110 degrees. Name the parts base, lid, pin.",
      [{"type": "min_parts", "value": 3}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "rotate_free", "part": "lid", "about": "pin", "angles": [30, 60, 90, 110], "either_sign": True},
       {"type": "dim", "axis": "any", "value": 80, "tol": 0.02}]),
    T("P03", 8, "Planetary gearbox",
      "Printable planetary gearbox, module 1.5, 10 mm face width: 12-tooth sun on a 5 mm input shaft, three 18-tooth planets on 4 mm pins in a carrier plate (with a 8 mm output shaft), a 48-tooth ring gear formed inside a cylindrical housing (outer diameter 90 mm), and a housing lid with a 608 bearing (8 x 22 x 7) for the output shaft. Give gears 0.1 mm backlash. Name the parts sun, planet_1, planet_2, planet_3, carrier, housing, lid, bearing and the shafts/pins as you like.",
      [{"type": "min_parts", "value": 8}, {"type": "no_interference", "tol": 0.004}, {"type": "connected"},
       {"type": "center_distance", "value": 22.5, "tol": 0.01, "gears": True},
       {"type": "rotate_free", "part": "carrier", "about": "housing", "angles": [5, 15], "carry": ["planet", "pin"], "gear_rotate": True, "skip": True},
       {"type": "dim", "axis": "any", "value": 90, "tol": 0.02}]),
    T("P04", 8, "Folding phone stand",
      "Folding phone stand: a base plate 90 x 70 x 5 mm; a back support plate 90 x 110 x 5 mm hinged to the base along one 90 mm edge by a knuckle hinge (6 mm knuckles, 3 mm pin, axis 5 mm above the base top); a kickstand arm 60 x 20 x 4 mm hinged at the back support's mid-height and resting on the base, holding the back support at 65 degrees from the base; a 10 mm tall front lip on the base. Name the parts base, back, kickstand, main_pin, kick_pin.",
      [{"type": "min_parts", "value": 5}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "rotate_free", "part": "back", "about": "main_pin", "angles": [10], "either_sign": True, "carry": ["kickstand", "kick_pin"]},
       {"type": "stack_axes", "min_solids": 3, "count": 1}]),
    T("P05", 8, "Scissor lift",
      "Mini scissor lift platform: two 120 x 80 x 6 mm plates (base and top) connected by one scissor stage: four 8 x 3 mm flat links 100 mm between end holes, two per side, crossing at their middles on a 4 mm centre pin, with 4 mm pins at the ends; one end of each link pinned to the plate brackets, the other end in a 4 mm slot on the plate brackets so the stage can collapse. Pose: links at 35 degrees. Name the four links link_1..link_4 and the pins pin_*.",
      # post-hoc fix (t0): through-rods across the width (1 centre + 4 end pins) are a valid reading -> 2 plates + 4 links + 5 pins
      [{"type": "min_parts", "value": 11}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "stack_axes", "min_solids": 3, "count": 1}]),
    # ---------------- Tier 9: standard-knowledge requests (dimensions NOT given; checks use published standards) ----------------
    T("K01", 9, "Arduino Uno base plate",
      "Base plate for an Arduino Uno: a 3 mm plate a bit larger than the board with four standoffs on the Uno's mounting holes, pilot holes for M3 screws (2.5 mm).",
      [{"type": "hole_pattern", "d": 2.5, "d_tol": 0.15,
        "points": [[14.0, 2.5], [15.3, 50.7], [66.1, 7.6], [66.1, 35.5]], "tol": 0.4},
       {"type": "solids", "value": 1}]),
    T("K02", 9, "Raspberry Pi 4 mounting plate",
      "Flat mounting plate for a Raspberry Pi 4 with M2.5 clearance holes (2.7 mm) on the Pi's mounting pattern, plus four 4.5 mm holes near the plate corners to screw it to a wall.",
      [{"type": "hole_pattern", "d": 2.7, "d_tol": 0.15, "points": [[0, 0], [58, 0], [0, 49], [58, 49]], "tol": 0.3},
       {"type": "holes", "d": 4.5, "count": 4}, {"type": "solids", "value": 1}]),
    T("K03", 9, "NEMA 23 motor plate",
      "5 mm aluminium adapter plate for a NEMA 23 stepper: square plate the size of the motor flange, centre bore for the motor's pilot boss, and the four motor mounting holes (5.2 mm).",
      [{"type": "hole_pattern", "d": 5.2, "d_tol": 0.3, "points": [[0, 0], [47.14, 0], [0, 47.14], [47.14, 47.14]], "tol": 0.3},
       {"type": "holes", "d": 38.1, "count": 1, "d_tol": 0.03}, {"type": "size_sorted", "value": [5, 57, 57], "tol": 0.04}]),
    T("K04", 9, "GoPro 3-prong mount",
      "Standard GoPro-compatible 3-prong mount on a 30 x 30 x 4 mm base plate, for the usual M5 thumbscrew.",
      [{"type": "holes", "d": 5.2, "count": 1, "min": True, "d_tol": 0.35}, {"type": "prongs", "count": 3}, {"type": "solids", "value": 1}]),
    T("K05", 9, "18650 battery holder 2S",
      "Printable holder for two 18650 lithium cells side by side, open-top cradle, with a little clearance for the cells.",
      [{"type": "holes", "d": 18.8, "count": 2, "min": True, "d_tol": 0.5}, {"type": "dim_min", "value": 65.5}, {"type": "solids", "value": 1}]),
    T("K06", 9, "2020 extrusion corner bracket",
      "L-shaped corner bracket for 2020 aluminium extrusion, two M5 holes in each leg, 4 mm thick.",
      # post-hoc fix (t0): dropped a 20 mm hole-pitch check; T-nuts slide anywhere in the slot, so no standard fixes it
      [{"type": "holes", "d": 5.3, "count": 4, "d_tol": 0.3},
       {"type": "solids", "value": 1}]),
    T("K07", 9, "GT2 20T pulley",
      "GT2 timing pulley, 20 teeth, for a 6 mm belt, 5 mm bore, with flanges and a set-screw hub.",
      [{"type": "lobes_axis", "count": 20, "r": 6.0, "at_frac": 0.5, "any_frac": True}, {"type": "holes", "d": 5.0, "count": 1, "min": True, "d_tol": 0.2},
       {"type": "solids", "value": 1}]),
    # ---------------- Tier 10: small products, 15-30 parts, with motion (named moving parts) ----------------
    T("X01", 10, "XY gantry",
      "Desktop XY gantry for a pen plotter: a 300 x 250 mm frame of four 2020 extrusions on corner brackets; two 8 mm Y rods on the "
      "left and right, each with an LM8UU-carrying Y block; an X beam (two 8 mm rods, 40 mm apart) spanning between the Y blocks; "
      "an X carriage on two LM8UU bearings riding the X rods; NEMA 17 motor mounts for X (on the left Y block) and Y (on the frame). "
      "Name the moving parts y_block_left, y_block_right, x_carriage (and put the X rods and beam ends in the gantry's moving group). "
      "The X carriage must travel at least 150 mm and the gantry at least 120 mm.",
      [{"type": "min_parts", "value": 15}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "slide_free", "part": "x_carriage", "range": [-75, 75]},
       {"type": "dim", "axis": "any", "value": 300, "tol": 0.1}]),
    T("X02", 10, "Camera slider",
      "Motorised camera slider: two 12 mm rails 400 mm long between two end plates; a carriage on four 12 mm linear bushings; "
      "an 8 mm lead screw (T8, modelled as a 8 mm rod) along the centre driven by a NEMA 17 at one end through a 5-to-8 mm "
      "coupler, supported by a 608 bearing in the far end plate, and an anti-backlash nut block fixed to the carriage; a "
      "1/4-20 camera mounting screw on top of the carriage. Name the carriage 'carriage' and the nut block 'nut_block'. "
      "The carriage must travel at least 250 mm.",
      [{"type": "min_parts", "value": 12}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "slide_free", "part": "carriage", "carry": ["nut_block"], "range": [-125, 125]},
       {"type": "stack_axes", "min_solids": 3, "count": 1}, {"type": "dim", "axis": "any", "value": 400, "tol": 0.15}]),
    T("X03", 10, "Filament extruder",
      "Printable direct-drive filament extruder (MK8 style) for 1.75 mm filament: a body bolted to the face of a NEMA 17 "
      "(42.3 mm square, 31 mm hole pattern, 22 mm pilot), a 5 mm motor shaft stub with an MK8 drive gear (11 mm OD, 11 mm long), "
      "a pivoting idler arm on an M3 pin carrying a 623 bearing (3 x 10 x 4) pressed against the drive gear, a compression "
      "spring pushing the idler arm, a 2 mm filament path through the body, and a push-fit hole for the PTFE tube. "
      "Name the idler arm 'idler_arm' and its pivot pin 'idler_pin'. The idler arm must open at least 20 degrees.",
      [{"type": "min_parts", "value": 7}, {"type": "no_interference", "tol": 0.005}, {"type": "connected"},
       {"type": "rotate_free", "part": "idler_arm", "about": "idler_pin", "angles": [10, 20], "either_sign": True,
        "carry": ["idler_bearing", "idler_axle", "bearing"]},
       {"type": "hole_pattern", "d": 3.4, "d_tol": 0.35, "points": [[0, 0], [31, 0], [0, 31], [31, 31]], "tol": 0.3}]),
    T("X04", 10, "Differential drive robot",
      "Small differential-drive robot chassis: a 150 x 120 x 4 mm base plate; two yellow TT gear motors (body 70 x 22.5 x 18.8 mm, "
      "output shaft 5.4 mm at 11 mm from the motor end) held in printed motor clamps under the plate, each driving a 65 mm "
      "diameter, 26 mm wide wheel on its shaft; a 12 mm ball caster at the back; a 2 x 18650 battery holder and a 60 x 40 mm "
      "controller PCB on four M3 x 10 standoffs on top. Name the wheels 'wheel_left' and 'wheel_right'. The robot must stand "
      "on its two wheels and the caster (all touching z = 0).",
      [{"type": "min_parts", "value": 12}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "rotate_free", "part": "wheel_left", "about": "wheel_left", "angles": [90, 180, 270]},
       {"type": "min_z_zero_parts", "names": ["wheel_left", "wheel_right"], "tol": 0.3}]),
    # ---------------- Tier 11: robot actuators and limbs (gear trains, servo kinematics) ----------------
    T("Y01", 11, "Planetary gearbox",
      "3D-printable 4:1 planetary gearbox on a NEMA 17: module 1.5 spur gears, 10 mm face width; a 12-tooth sun on the 5 mm "
      "motor shaft, three 12-tooth planets on 5 mm steel pins in a carrier, and a 36-tooth internal ring gear formed inside the "
      "housing, which bolts to the motor face (31 mm pattern, 22 mm pilot); the carrier has an 8 mm output shaft supported by a "
      "608 bearing (8 x 22 x 7) in a lid bolted onto the housing with 4 M3 screws. Name the gears 'sun', 'planet_1', 'planet_2', "
      "'planet_3', and the parts 'carrier', 'housing', 'lid'.",
      [{"type": "min_parts", "value": 12}, {"type": "no_interference", "tol": 0.005}, {"type": "connected"},
       {"type": "part_lobes", "part": "sun", "count": 12}, {"type": "part_lobes", "part": "planet_1", "count": 12},
       {"type": "part_axis_distance", "a": "sun", "b": "planet_1", "value": 18.0, "tol": 0.01},
       {"type": "part_axis_distance", "a": "sun", "b": "planet_3", "value": 18.0, "tol": 0.01}]),
    T("Y02", 11, "Cycloidal drive",
      "Single-disc cycloidal reducer, 10:1, for a robot joint: 11 ring pins (5 mm diameter) on a 70 mm pitch circle held in a "
      "printed housing; one cycloid disc with 10 lobes, 8 mm thick, running on an eccentric (1.5 mm eccentricity) on the "
      "input shaft through a 6802 bearing (15 x 24 x 5); 5 output pins (5 mm) on a 45 mm circle fixed to an output flange, "
      "passing through 8 mm holes in the disc; the output flange turns in a 6810 bearing (50 x 65 x 7) in the housing cover. "
      "Name the disc 'cycloid_disc', the flange 'output_flange' and the shaft 'input_shaft'.",
      [{"type": "min_parts", "value": 20}, {"type": "no_interference", "tol": 0.005}, {"type": "connected"},
       {"type": "part_lobes", "part": "cycloid_disc", "count": 10, "r_frac": 0.96}]),
    T("Y03", 11, "Quadruped leg",
      "One 3-DOF quadruped robot leg using three Feetech STS3215 servos: hip abduction (axis along the body, X), hip pitch "
      "(axis Y) and knee pitch (axis Y, servo at the knee); thigh 110 mm and shank 120 mm between joint axes; a 20 mm rubber "
      "foot ball at the end of the shank; mounted to a 100 x 80 x 4 mm body plate. Each servo's output axis is its joint axis. "
      "Name the moving links 'hip_bracket', 'thigh' and 'shank' and declare JOINTS for them.",
      [{"type": "min_parts", "value": 8}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "joint_free", "part": "shank", "span": 90, "axis": [0, 1, 0]},
       {"type": "joint_free", "part": "thigh", "span": 90, "axis": [0, 1, 0]},
       {"type": "joint_free", "part": "hip_bracket", "span": 40, "axis": [1, 0, 0]}]),
    T("Y04", 11, "Pan-tilt camera gimbal",
      "Pan-tilt head for a 38 x 38 mm camera board with two Feetech STS3215 servos: a base with the pan servo (vertical output "
      "axis), a U-shaped yoke on the pan horn that carries the tilt servo (horizontal axis), and a camera plate with 4 M2 holes "
      "on a 34 mm square on the tilt horn. Pan must turn at least 180 degrees and tilt at least 90 degrees without collisions. "
      "Name the moving parts 'yoke' and 'camera_plate' and declare JOINTS for them.",
      [{"type": "min_parts", "value": 5}, {"type": "no_interference", "tol": 0.003}, {"type": "connected"},
       {"type": "joint_free", "part": "yoke", "span": 180, "axis": [0, 0, 1]},
       {"type": "joint_free", "part": "camera_plate", "span": 90, "horizontal": True},
       {"type": "hole_pattern", "d": 2.2, "d_tol": 0.5, "points": [[0, 0], [34, 0], [0, 34], [34, 34]], "tol": 0.3}]),
]


# ---------------------------------------------------------------------------
# Check evaluation (runs inside the runner subprocess context via exec of the
# generated code, see evaluate())
# ---------------------------------------------------------------------------

def _cyl_features(shape):
    """Distinct cylindrical features: {(diameter, axis_line_key): True}."""
    from build123d import GeomType
    feats = {}
    for f in shape.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        try:
            r = f.radius
            if r is None:     # partial cylinders (e.g. an open-top cradle) have no build123d radius
                from OCP.BRepAdaptor import BRepAdaptor_Surface
                r = BRepAdaptor_Surface(f.wrapped).Cylinder().Radius()
            ax = f.axis_of_rotation
            d = ax.direction.normalized()
            if d.X < -1e-6 or (abs(d.X) < 1e-6 and (d.Y < -1e-6 or (abs(d.Y) < 1e-6 and d.Z < 0))):
                d = -d
            p = ax.position
            # project position onto plane perpendicular to direction for a canonical axis key
            t = p.dot(d)
            q = p - d * t
            key = (round(2 * r, 2), round(d.X, 3), round(d.Y, 3), round(d.Z, 3), round(q.X, 1), round(q.Y, 1), round(q.Z, 1))
            feats[key] = True
        except Exception:
            continue
    return list(feats)


def _count_holes(shape, d, d_tol):
    # per solid, so coaxial holes in stacked parts (e.g. two clamped plates) each count
    solids = shape.solids() or [shape]
    return sum(1 for s in solids for k in _cyl_features(s) if abs(k[0] - d) <= max(d_tol, 0.02 * d))


_MESH = {}


def _mesh(shape):
    """Tessellate once per shape; containment queries on the mesh are vectorised and fast."""
    key = id(shape)
    if key not in _MESH:
        import numpy as np
        import trimesh
        verts, tris = shape.tessellate(0.05, 0.2)
        m = trimesh.Trimesh(np.array([(v.X, v.Y, v.Z) for v in verts]), np.array(tris), process=True)
        m.merge_vertices()
        _MESH[key] = m
    return _MESH[key]


def _inside(shape, pts):
    import numpy as np
    m = _mesh(shape)
    try:
        return m.contains(np.asarray(pts, dtype=float))
    except Exception:
        from build123d import Vector
        return np.array([shape.is_inside(Vector(*p)) for p in pts])


def _probe(shape, frac, bb):
    p = (bb.min.X + frac[0] * bb.size.X, bb.min.Y + frac[1] * bb.size.Y, bb.min.Z + frac[2] * bb.size.Z)
    return bool(_inside(shape, [p])[0])


def _lobes(shape, z_frac, r_frac, bb):
    """Count material runs around a circle of radius r_frac*max_r at height z_frac along the shortest axis."""
    sizes = [bb.size.X, bb.size.Y, bb.size.Z]
    ax = sizes.index(min(sizes)) if max(sizes) - min(sizes) > 1e-6 else 2
    c = [(bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2]
    lo = [bb.min.X, bb.min.Y, bb.min.Z]
    other = [i for i in range(3) if i != ax]
    R = max(sizes[other[0]], sizes[other[1]]) / 2 * r_frac
    n = 720
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n
        p = list(c)
        p[ax] = lo[ax] + z_frac * sizes[ax]
        p[other[0]] += R * math.cos(a)
        p[other[1]] += R * math.sin(a)
        pts.append(p)
    states = list(_inside(shape, pts))
    return sum(1 for k in range(n) if states[k] and not states[k - 1])


def _fins(shape, z_frac, bb):
    """Count material runs along each horizontal axis through the centre at height z_frac."""
    best = 0
    for axis in (0, 1):
        n = 800
        pts = []
        for k in range(n):
            t = (k + 0.5) / n
            p = [(bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, bb.min.Z + z_frac * bb.size.Z]
            p[axis] = [bb.min.X, bb.min.Y][axis] + t * [bb.size.X, bb.size.Y][axis]
            pts.append(p)
        st = list(_inside(shape, pts))
        runs = sum(1 for k in range(n) if st[k] and (k == 0 or not st[k - 1]))
        best = max(best, runs)
    return best


def _axes(shape):
    """Cylinder axes as (diameter, unit direction, perpendicular foot point) numpy tuples."""
    import numpy as np
    out = []
    for k in _cyl_features(shape):
        out.append((k[0], np.array(k[1:4], dtype=float), np.array(k[4:7], dtype=float)))
    return out


def _axis_distance(shape, d1, d2, value, dtol=0.02):
    import numpy as np
    ax = _axes(shape)
    a1 = [a for a in ax if abs(a[0] - d1) <= dtol * d1]
    a2 = [a for a in ax if abs(a[0] - d2) <= dtol * d2]
    best = None
    for i, (_, u, q) in enumerate(a1):
        for (_, v, r) in a2:
            if abs(abs(float(u @ v)) - 1) > 1e-3:
                continue
            dist = float(np.linalg.norm(q - r))
            if dist < 1e-3:
                continue
            if best is None or abs(dist - value) < abs(best - value):
                best = dist
    return best


def _lobes_axis(shape, count, r, at_frac, bb):
    """Material runs on a circle of radius r around each bbox-centre axis (any axis may match)."""
    c = [(bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2]
    lo = [bb.min.X, bb.min.Y, bb.min.Z]
    sz = [bb.size.X, bb.size.Y, bb.size.Z]
    got = []
    for ax in range(3):
        other = [i for i in range(3) if i != ax]
        for frac in (at_frac, 1 - at_frac):
            pts = []
            n = 720
            for k in range(n):
                a = 2 * math.pi * k / n
                p = list(c)
                p[ax] = lo[ax] + frac * sz[ax]
                p[other[0]] += r * math.cos(a)
                p[other[1]] += r * math.sin(a)
                pts.append(p)
            st = list(_inside(shape, pts))
            got.append(sum(1 for k in range(n) if st[k] and not st[k - 1]))
    return got


def _norm_parts(shape, parts):
    """[(name, shape)] from the program's `parts` dict, else one entry per solid."""
    from build123d import Compound
    if isinstance(parts, dict) and parts:
        out = []
        for k, v in parts.items():
            if isinstance(v, (list, tuple)):
                v = Compound(children=list(v))
            out.append((str(k), v))
        return out
    return [(f"solid{i}", s) for i, s in enumerate(shape.solids())]


def _bbox_gap(a, b):
    return max(0.0, a.min.X - b.max.X, b.min.X - a.max.X, a.min.Y - b.max.Y, b.min.Y - a.max.Y,
               a.min.Z - b.max.Z, b.min.Z - a.max.Z)


def _contact_graph(plist, touch=0.35):  # post-hoc (t0): running clearances (axle 3 in 3.2 bore) count as supported; (t3) 0.3 -> 0.35: a servo in a 0.3 mm-clearance pocket measured 0.3000x
    boxes = [p[1].bounding_box() for p in plist]
    n = len(plist)
    adj = {i: set() for i in range(n)}
    dists = {}
    for i in range(n):
        for j in range(i + 1, n):
            if _bbox_gap(boxes[i], boxes[j]) > 50:
                continue
            try:
                d = float(plist[i][1].distance_to(plist[j][1]))
            except Exception:
                continue
            dists[(i, j)] = d
            if d <= touch:
                adj[i].add(j)
                adj[j].add(i)
    return adj, dists


def _stack_axes(plist, min_solids, tol=0.2):
    """Axis lines shared by cylinder features of >= min_solids different parts (bolt stacks, axles, pins)."""
    import numpy as np
    clusters = []   # [u, q, set(part idx)]
    for i, (_, shp) in enumerate(plist):
        for _, u, q in _axes(shp):
            for c in clusters:
                if abs(float(c[0] @ u)) > 0.999 and np.linalg.norm(c[1] - q) < tol:
                    c[2].add(i)
                    break
            else:
                clusters.append([u, q, {i}])
    return sum(1 for c in clusters if len(c[2]) >= min_solids)


def _find(plist, key):
    """Parts whose name contains key (case-insensitive); exact match wins."""
    k = key.lower()
    exact = [p for p in plist if p[0].lower() == k]
    return exact or [p for p in plist if k in p[0].lower()]


def _rotate_free(plist, c):
    """Rotate `part` (plus `carry` parts) about the axis it shares with `about`; must stay interference-free."""
    import numpy as np
    from build123d import Axis, Vector
    mov = _find(plist, c["part"])
    ref = _find(plist, c["about"])
    if not mov or not ref:
        return False, f"parts not found ({c['part']}, {c['about']})"
    mov_axes = [a for _, shp in mov for a in _axes(shp)]
    ref_axes = [a for _, shp in ref for a in _axes(shp)]
    axis = None
    for _, u, q in mov_axes:
        for _, v, r in ref_axes:
            if abs(abs(float(u @ v)) - 1) < 1e-3 and np.linalg.norm(q - r) < 0.2:
                axis = (u, q)
                break
        if axis:
            break
    if axis is None:
        return False, "no shared axis between moving part and pivot"
    ax = Axis(Vector(*axis[1]), Vector(*axis[0]))
    moving_names = {p[0] for p in mov}
    for key in c.get("carry", []):
        moving_names |= {p[0] for p in _find(plist, key)}
    pivot_names = {p[0] for p in ref}
    others = [p for p in plist if p[0] not in moving_names]
    sys.path.insert(0, str(BENCH.parent / "occ_services"))
    from occ_runner import _interference
    worst = (0.0, None)
    angles = list(c["angles"])
    signs = [1, -1] if c.get("either_sign") else [1]
    for sign in signs:
        bad = None
        for ang in angles:
            moved = [(n, shp.rotate(ax, sign * ang)) for n, shp in plist if n in moving_names]
            inter = _interference(moved + others, budget_s=120)
            inter = [r for r in inter if (r["a"] in moving_names) != (r["b"] in moving_names)]
            f = max((r["fraction"] for r in inter), default=0.0)
            if f > c.get("tol", 0.003):
                bad = (f, ang)
                break
        if bad is None:
            return True, f"free through {angles} deg" + (" (sign %+d)" % sign if len(signs) > 1 else "")
        worst = max(worst, (bad[0], sign * bad[1]), key=lambda t: t[0])
    return False, f"collides at {worst[1]} deg ({worst[0]:.2%})"


def _hole_centres(shape, d, d_tol, axis=None):
    """Axis foot points of cylinder features of diameter d, grouped per axis direction."""
    import numpy as np
    out = {}
    for dd, u, q in _axes(shape):
        if abs(dd - d) <= d_tol:
            key = tuple(np.round(np.abs(u), 3))
            out.setdefault(key, []).append(q)
    return out


def _pairwise(points):
    import numpy as np
    P = np.asarray(points, dtype=float)
    return sorted(float(np.linalg.norm(P[i] - P[j])) for i in range(len(P)) for j in range(i + 1, len(P)))


def _hole_pattern(shape, c):
    """The expected pattern (2D points) must appear among the holes of diameter d: compare sorted
    pairwise distances of every same-size subset (patterns are small, brute force is fine)."""
    from itertools import combinations
    exp = _pairwise(c["points"])
    n = len(c["points"])
    best = None
    for key, pts in _hole_centres(shape, c["d"], c.get("d_tol", 0.1)).items():
        if len(pts) < n or len(pts) > 14:
            continue
        for sub in combinations(pts, n):
            got = _pairwise(sub)
            err = max(abs(a - b) for a, b in zip(got, exp))
            if best is None or err < best:
                best = err
    return best


def _prongs(shape, bb):
    """Parallel plates (prongs) crossed by the hole axis: count material runs along the axis of the
    largest-radius hole feature near the top of the part."""
    import numpy as np
    axes = [a for a in _axes(shape) if 4.5 <= a[0] <= 6.0]
    if not axes:
        return 0
    best = 0
    span = max(bb.size.X, bb.size.Y, bb.size.Z)
    n = 800
    t = np.linspace(-span, span, n)
    for dd, u, q in axes:
        # lines parallel to the hole axis, just outside the hole (inside prong material), above and below it
        side = np.cross(u, [0, 0, 1.0])
        radial = [np.array([0, 0, 1.0]), -np.array([0, 0, 1.0])] if np.linalg.norm(side) > 1e-6 else [np.array([1.0, 0, 0]), np.array([0, 1.0, 0])]
        for r in radial:
            base = q + r * (dd / 2 + 1.5)
            pts = base[None, :] + t[:, None] * u[None, :]
            st = list(_inside(shape, pts))
            best = max(best, sum(1 for k in range(n) if st[k] and (k == 0 or not st[k - 1])))
    return best


def run_checks(shape, checks, parts=None, joints=None) -> List[Dict[str, Any]]:
    bb = shape.bounding_box()
    size = [bb.size.X, bb.size.Y, bb.size.Z]
    out = []
    plist = None
    graph = None
    for c in checks:
        t = c["type"]
        tol = c.get("tol", 0.02)
        ok, got = None, None
        try:
            if c.get("skip"):
                continue
            if t in ("size", "size_sorted"):
                exp = list(c["value"])
                g = list(size)
                if t == "size_sorted":
                    exp, g = sorted(exp), sorted(g)
                elif c.get("size_any_xy"):
                    exp[:2], g[:2] = sorted(exp[:2]), sorted(g[:2])
                ok = all(abs(a - b) <= tol * max(b, 1) for a, b in zip(g, exp))
                got = [round(x, 2) for x in g]
            elif t == "dim":
                got = [round(x, 2) for x in size]
                ok = any(abs(x - c["value"]) <= tol * c["value"] for x in size)
            elif t == "holes":
                n = _count_holes(shape, c["d"], c.get("d_tol", 0.05))
                got = n
                ok = n >= c["count"] if c.get("min") else n == c["count"]
            elif t == "solids":
                got = len(shape.solids())
                ok = got == c["value"]
            elif t == "min_solids":
                got = len(shape.solids())
                ok = got >= c["value"]
            elif t == "volume":
                got = round(sum(s.volume for s in shape.solids()), 2)
                ok = abs(got - c["value"]) <= tol * c["value"]
            elif t == "probe":
                if c.get("any_axis"):
                    # try the three axis permutations of the probe point
                    f = c["at"]
                    perms = [f, [f[1], f[0], f[2]], [f[0], f[2], f[1]], [f[2], f[1], f[0]], [f[1], f[2], f[0]], [f[2], f[0], f[1]]]
                    got = [_probe(shape, p, bb) for p in perms]
                    ok = any(g == c["material"] for g in got)
                else:
                    got = _probe(shape, c["at"], bb)
                    ok = got == c["material"]
            elif t == "lobes":
                got = _lobes(shape, c["z_frac"], c["r_frac"], bb)
                ok = got == c["count"]
            elif t == "fins":
                got = _fins(shape, c["z_frac"], bb)
                ok = got == c["count"]
            elif t == "center_distance":
                # distance between the axes of the two largest gear-like solids
                sols = sorted(shape.solids(), key=lambda s: s.volume, reverse=True)
                cands = []
                for s in sols:
                    b = s.bounding_box()
                    ext = sorted([b.size.X, b.size.Y, b.size.Z])
                    if ext[1] > 0 and abs(ext[1] - ext[2]) / ext[2] < 0.05 and ext[0] < 0.5 * ext[2]:
                        if c.get("gears") and _lobes(s, 0.5, 0.97, b) < 8:
                            continue      # bearings/discs are round too; only toothed solids count
                        cands.append(b.center())
                got = None
                if len(cands) >= 2:
                    dists = [(a - b).length for i, a in enumerate(cands) for b in cands[i + 1:]]
                    got = round(min(dists, key=lambda d: abs(d - c["value"])), 2)
                    ok = abs(got - c["value"]) <= tol * c["value"]
                else:
                    ok = False
            elif t == "axis_distance":
                got = _axis_distance(shape, c["d1"], c["d2"], c["value"])
                ok = got is not None and abs(got - c["value"]) <= tol * c["value"]
                got = None if got is None else round(got, 2)
            elif t == "lobes_axis":
                got = _lobes_axis(shape, c["count"], c["r"], c["at_frac"], bb)
                if c.get("any_frac"):
                    for f in (0.2, 0.35, 0.65, 0.8):
                        got = got + _lobes_axis(shape, c["count"], c["r"], f, bb)
                ok = c["count"] in got
            elif t == "hole_pattern":
                err = _hole_pattern(shape, c)
                got = None if err is None else round(err, 3)
                ok = err is not None and err <= c.get("tol", 0.3)
            elif t == "prongs":
                got = _prongs(shape, bb)
                ok = got == c["count"]
            elif t == "dim_min":
                got = [round(x, 2) for x in size]
                ok = max(size) >= c["value"]
            elif t == "hole_pitch":
                # same-size parallel holes (i.e. the holes within one leg) sit on multiples of the pitch
                import numpy as np
                bad = []
                for pts in _hole_centres(shape, c["d"], c.get("d_tol", 0.1)).values():
                    for i in range(len(pts)):
                        for j in range(i + 1, len(pts)):
                            dist = float(np.linalg.norm(pts[i] - pts[j]))
                            k = round(dist / c["multiple_of"])
                            if k < 1 or abs(dist - k * c["multiple_of"]) > c.get("tol", 0.3):
                                bad.append(round(dist, 2))
                got = bad or "ok"
                ok = not bad
            elif t in ("min_parts", "no_interference", "connected", "stack_axes", "gap_between", "rotate_free",
                       "slide_free", "min_z_zero_parts", "part_lobes", "part_axis_distance", "joint_free"):
                if plist is None:
                    plist = _norm_parts(shape, parts)
                if t == "min_parts":
                    got = len(plist)
                    ok = got >= c["value"]
                elif t == "rotate_free":
                    ok, got = _rotate_free(plist, c)
                elif t == "slide_free":
                    # uses the program's own declared slide joint (its moving group + direction), swept over OUR range
                    sys.path.insert(0, str(BENCH.parent / "occ_services"))
                    from kinematics import sweep_joints
                    names = {n for n, _ in plist}
                    cand = [j for j in (joints or []) if j.get("type") == "slide" and
                            c["part"] in ([j["part"]] if isinstance(j.get("part"), str) else list(j.get("part") or [])) + list(j.get("carry") or [])]
                    if not cand:
                        ok, got = False, f"no slide joint declared that moves {c['part']!r}"
                    else:
                        j = dict(cand[0]); j["range"] = c["range"]; j["steps"] = 10
                        j["carry"] = [x for x in list(j.get("carry") or []) + list(c.get("carry") or []) if x in names]
                        r = sweep_joints(plist, [j], budget_s=240)[0]
                        ok = bool(r.get("ok"))
                        got = "free over %s mm" % c["range"] if ok else (r.get("error") or f"{r.get('part')} hits {r.get('with')} at {r.get('angle')}")
                elif t == "part_lobes":
                    # teeth / lobes of one named part, counted around its outer rim at mid-thickness
                    f = _find(plist, c["part"])
                    if not f:
                        ok, got = False, f"no part named like {c['part']!r}"
                    else:
                        sol = max(f[0][1].solids(), key=lambda x: x.volume)
                        got = max(_lobes(sol, zf, c.get("r_frac", 0.97), sol.bounding_box()) for zf in (0.3, 0.5, 0.7))
                        ok = got == c["count"]
                elif t == "part_axis_distance":
                    # distance between the centres of two named round parts, measured perpendicular to `axis`
                    fa, fb = _find(plist, c["a"]), _find(plist, c["b"])
                    if not fa or not fb:
                        ok, got = False, "missing part(s)"
                    else:
                        import numpy as np
                        ca = np.array(tuple(fa[0][1].bounding_box().center()))
                        cb = np.array(tuple(fb[0][1].bounding_box().center()))
                        d = ca - cb
                        ax = np.array(c.get("axis") or [0, 0, 0], dtype=float)
                        if ax.any():
                            ax = ax / np.linalg.norm(ax)
                            d = d - ax * (d @ ax)
                        else:     # perpendicular to the thinnest direction of part a (its gear axis)
                            b = fa[0][1].bounding_box()
                            k = int(np.argmin([b.size.X, b.size.Y, b.size.Z]))
                            d[k] = 0.0
                        got = round(float(np.linalg.norm(d)), 2)
                        ok = abs(got - c["value"]) <= c.get("tol", 0.01) * c["value"]
                elif t == "joint_free":
                    # the program's own revolute joint that moves `part`: it must span >= `span` degrees, have its
                    # axis along `axis` (or horizontal) if given, and sweep clear over its declared range
                    sys.path.insert(0, str(BENCH.parent / "occ_services"))
                    from kinematics import sweep_joints
                    import numpy as np
                    names = {n for n, _ in plist}
                    key = _find(plist, c["part"])
                    key = key[0][0] if key else c["part"]
                    cand = [j for j in (joints or []) if j.get("type", "revolute") != "slide" and
                            key in ([j["part"]] if isinstance(j.get("part"), str) else list(j.get("part") or []))]
                    if not cand:
                        ok, got = False, f"no revolute joint declared for {key!r}"
                    else:
                        j = dict(cand[0])
                        j["carry"] = [x for x in (j.get("carry") or []) if x in names]
                        a0, a1 = [float(x) for x in j.get("range", [0, 0])]
                        r = sweep_joints(plist, [j], budget_s=240)[0]
                        axis_ok = True
                        if r.get("axis") and (c.get("axis") or c.get("horizontal")):
                            d = np.array(r["axis"][1], dtype=float); d /= np.linalg.norm(d)
                            if c.get("horizontal"):
                                axis_ok = abs(d[2]) < 0.05
                            else:
                                w = np.array(c["axis"], dtype=float); w /= np.linalg.norm(w)
                                axis_ok = abs(abs(d @ w) - 1) < 0.01
                        ok = bool(r.get("ok")) and (a1 - a0) >= c["span"] - 1e-6 and axis_ok
                        got = (f"range {a0:g}..{a1:g}, axis {'ok' if axis_ok else r.get('axis')}, "
                               + ("clear" if r.get("ok") else (r.get("error") or f"{r.get('part')} hits {r.get('with')} at {r.get('angle')}")))
                elif t == "min_z_zero_parts":
                    zmin = bb.min.Z
                    got = {}
                    for key in c["names"]:
                        f = _find(plist, key)
                        got[key] = round(f[0][1].bounding_box().min.Z - zmin, 2) if f else None
                    ok = all(v is not None and abs(v) <= c.get("tol", 0.3) for v in got.values())
                elif t == "no_interference":
                    sys.path.insert(0, str(BENCH.parent / "occ_services"))
                    from occ_runner import _interference
                    inter = _interference(plist, budget_s=240)
                    worst = max(inter, key=lambda r: r["fraction"]) if inter else None
                    got = None if worst is None else f"{worst['a']}/{worst['b']} {worst['fraction']:.3%}"
                    ok = worst is None or worst["fraction"] <= c.get("tol", 0.003)
                elif t in ("connected", "gap_between"):
                    if graph is None:
                        graph = _contact_graph(plist)
                    adj, dists = graph
                    if t == "connected":
                        seen, stack = {0}, [0]
                        while stack:
                            for j in adj[stack.pop()]:
                                if j not in seen:
                                    seen.add(j)
                                    stack.append(j)
                        loose = [plist[i][0] for i in range(len(plist)) if i not in seen]
                        got = loose or "all connected"
                        ok = not loose
                    else:
                        near = [d for d in dists.values() if abs(d - c["value"]) <= tol * c["value"]]
                        got = round(near[0], 2) if near else "no pair at that gap"
                        ok = bool(near)
                else:
                    got = _stack_axes(plist, c["min_solids"])
                    ok = got >= c["count"]
            elif t == "max_radius":
                # farthest tessellated point from the Z axis through the mesh centroid (on-axis for
                # rotationally symmetric parts like rotors, unlike the bbox centre)
                import numpy as np
                m = _mesh(shape)
                cx, cy = m.centroid[0], m.centroid[1]
                got = round(float(np.max(np.hypot(m.vertices[:, 0] - cx, m.vertices[:, 1] - cy))), 2)
                ok = abs(got - c["value"]) <= tol * c["value"]
            elif t == "diag_motor":
                got = round(math.hypot(size[0], size[1]), 1)
                # motor-to-motor diagonal ~ bbox diagonal minus motor mount pad size; accept 0.9-1.25x
                ok = c["value"] * 0.95 <= got <= c["value"] * 1.25
            else:
                ok, got = False, f"unknown check {t}"
        except Exception as e:
            ok, got = False, f"error: {e}"
        out.append({"check": c, "ok": bool(ok), "got": got})
    return out


# ---------------------------------------------------------------------------
# Runner
# ---------------------------------------------------------------------------

EVAL_SNIPPET = r'''
import json, sys
sys.path.insert(0, {bench_parent!r})
from cad_bench.arena import run_checks
_shape = result
_parts = globals().get("parts")
_joints = globals().get("JOINTS")
try:
    from build123d import Compound
    if isinstance(_shape, (list, tuple)):
        _shape = Compound(children=list(_shape))
except Exception:
    pass
print("__ARENA__" + json.dumps(run_checks(_shape, {checks!r}, _parts, _joints)))
'''


def evaluate(task: ArenaTask, code_path: Path, out_dir: Path) -> Dict[str, Any]:
    from cad_bench.run import build
    code = code_path.read_text()
    rec: Dict[str, Any] = {"id": task.id, "tier": task.tier, "title": task.title}
    with tempfile.TemporaryDirectory() as tmp:
        res = build(code, Path(tmp), timeout=180)
        rec.update({"build_ok": bool(res.get("ok")), "error": res.get("error"), "build_s": round(res.get("build_s", 0), 1),
                    "solids": res.get("model_solid_count"), "size": res.get("model_bbox"), "valid": res.get("model_is_valid")})
        if res.get("ok"):
            # checks run in a fresh interpreter on the same code
            import subprocess
            snippet = code + "\n" + EVAL_SNIPPET.format(bench_parent=str(BENCH.parent), checks=task.checks)
            p = subprocess.run([sys.executable, "-c", snippet], capture_output=True, timeout=300, cwd=str(BENCH.parent),
                               env={**__import__("os").environ, "PYTHONPATH": str(BENCH.parent / "occ_services")})
            outp = p.stdout.decode(errors="replace")
            i = outp.rfind("__ARENA__")
            if i >= 0:
                rec["checks"] = json.loads(outp[i + 9:])
            else:
                rec["checks"] = []
                rec["check_error"] = p.stderr.decode(errors="replace")[-1500:]
            stl = Path(tmp) / "model.stl"
            if stl.exists():
                (out_dir / "stl").mkdir(parents=True, exist_ok=True)
                (out_dir / "stl" / f"{task.id}.stl").write_bytes(stl.read_bytes())
                from occ_services.render_mesh import contact_sheet, load_mesh, render_drawing
                (out_dir / "img").mkdir(parents=True, exist_ok=True)
                m = load_mesh(str(stl))
                contact_sheet(m, views=("iso", "iso_back", "front", "top", "right", "iso_below"), size=300).save(out_dir / "img" / f"{task.id}.png")
                render_drawing(m, size=1000, title=f"{task.id} {task.title}").save(out_dir / "img" / f"{task.id}_drawing.png")
    n = len(rec.get("checks", []))
    rec["passed"] = sum(1 for c in rec.get("checks", []) if c["ok"])
    rec["n_checks"] = n
    rec["score"] = (rec["passed"] / n) if (rec["build_ok"] and n) else 0.0
    rec["all_pass"] = rec["build_ok"] and n > 0 and rec["passed"] == n
    return rec


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    if sys.argv[1] == "prompts":
        for t in TASKS:
            print(f"{t.id} [T{t.tier}] {t.title}: {t.prompt}")
        return
    run = sys.argv[2]
    ids = sys.argv[3:]
    gen = BENCH / "generations" / run
    out = BENCH / "results" / run
    out.mkdir(parents=True, exist_ok=True)
    resf = out / "results.json"
    recs = {r["id"]: r for r in json.loads(resf.read_text())} if resf.exists() else {}
    from concurrent.futures import ProcessPoolExecutor
    todo = [t for t in TASKS if (gen / f"{t.id}.py").exists() and (not ids or t.id in ids)]
    with ProcessPoolExecutor(max_workers=4) as ex:
        futs = {ex.submit(evaluate, t, gen / f"{t.id}.py", out): t for t in todo}
        for f, t in futs.items():
            try:
                r = f.result()
            except Exception as e:
                r = {"id": t.id, "tier": t.tier, "title": t.title, "build_ok": False, "error": str(e), "score": 0.0, "all_pass": False}
            recs[t.id] = r
            fails = [f"{c['check']['type']}:{c['got']}" for c in r.get("checks", []) if not c["ok"]]
            print(f"{t.id} T{t.tier} {'ok ' if r['build_ok'] else 'ERR'} {r.get('passed', 0)}/{r.get('n_checks', 0)} {t.title:28s} {r.get('error') or ''} {fails}")
    rs = sorted(recs.values(), key=lambda r: r["id"])
    resf.write_text(json.dumps(rs, indent=1, default=str))
    summ = {"n": len(rs), "build_rate": sum(r["build_ok"] for r in rs) / max(len(rs), 1),
            "mean_check_score": sum(r["score"] for r in rs) / max(len(rs), 1),
            "all_pass_rate": sum(r["all_pass"] for r in rs) / max(len(rs), 1)}
    for tier in (1, 2, 3, 4, 5, 6, 7, 8, 9, 10):
        tr = [r for r in rs if r["tier"] == tier]
        if tr:
            summ[f"tier{tier}_score"] = sum(r["score"] for r in tr) / len(tr)
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
