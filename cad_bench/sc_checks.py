"""
Every check on a SolidCraft design: small purpose-made designs, each written ONCE as a ``design(d)`` function and
built twice, as a SolidCraft design (``scdesign.Design``: features, parameters, bought parts by ``d.shape``) and as the
build123d twin (``B3DDesign``, the same calls on build123d / pcad), with the same declarations. Each design carries
deliberate faults, one per check it exercises, so the proof that a check runs on a ``.sc`` design is that it raises
the same items there as on the build123d twin.

    python -m cad_bench.sc_checks run out.json [--only arm,bracket] [--quick]   # build every design, both ways
    python -m cad_bench.sc_checks show out.json                                  # the matrix (docs/solidcraft.md)
    python -m cad_bench.sc_checks write NAME out_dir [--b3d]                      # the program files, to build by hand

The matrix: per check of ``occ_services/check_plan.REGISTRY`` (and per declaration of ``ai_prompts_v2``), which design
exercises it, whether its result key appeared on the ``.sc`` build, whether it raised items there, and whether those
items are the twin's. ``tests/test_solidcraft_checks.py`` holds each check to this.
"""

from __future__ import annotations

import inspect
import json
import math
import os
import re
import sys
import textwrap
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND))
sys.path.insert(0, str(BACKEND / "occ_services"))


# ---------------------------------------------------------------------------------------------------------------------
# the build123d twin of the scdesign.Design subset the designs use (inlined into every twin program)
# ---------------------------------------------------------------------------------------------------------------------
class B3DDesign:
    """scdesign.Design's calls on build123d / pcad: the same ``design(d)`` builds the twin. ``pose`` overrides the
    parameters the program poses (``d.param("A", "0 deg")`` takes the program's A)."""

    def __init__(self, pose=None):
        self.params, self.pose, self.bodies, self.notes, self._n = {}, dict(pose or {}), {}, [], 0

    @staticmethod
    def _num(v):
        if isinstance(v, (int, float)):
            return float(v)
        s = str(v).strip()
        for u in (" deg", " mm", "deg", "mm"):
            if s.endswith(u):
                s = s[: -len(u)].strip()
        return float(s)

    def _ev(self, v):
        if isinstance(v, (int, float)):
            return float(v)
        s = re.sub(r"(?<=[\d.\s)])\s*(deg|mm)\b", "", str(v))
        return float(eval(s, {"__builtins__": {}}, dict(self.params)))

    def _p(self, p):
        return tuple(self._ev(c) for c in p)

    def param(self, name, value, unit=None, comment=None):
        self.params[name] = float(self.pose.get(name, self._num(value)))

    def tmp(self, stem="t"):
        self._n += 1
        return f"_{stem}{self._n}"

    def box(self, name, size, center=(0, 0, 0), feature=None):
        from build123d import Box, Pos
        name = name or self.tmp("box")
        self.bodies[name] = Pos(*self._p(center)) * Box(*self._p(size))
        return name

    def box_corner(self, name, size, corner, feature=None):
        from build123d import Align, Box, Pos
        name = name or self.tmp("box")
        self.bodies[name] = Pos(*self._p(corner)) * Box(*self._p(size), align=(Align.MIN, Align.MIN, Align.MIN))
        return name

    def cylinder(self, name, r, h, base=(0, 0, 0), axis="Z", feature=None):
        from build123d import Align, Cylinder, Pos, Rot
        name = name or self.tmp("cyl")
        rot = {"Z": Rot(0, 0, 0), "X": Rot(0, 90, 0), "Y": Rot(-90, 0, 0)}[axis]
        self.bodies[name] = Pos(*self._p(base)) * rot * Cylinder(self._ev(r), self._ev(h), align=(Align.CENTER, Align.CENTER, Align.MIN))
        return name

    def sphere(self, name, r, center=(0, 0, 0)):
        from build123d import Pos, Sphere
        name = name or self.tmp("sph")
        self.bodies[name] = Pos(*self._p(center)) * Sphere(self._ev(r))
        return name

    def profile(self, name, points, radii=0.0, height=1.0, z0=0.0, plane=None, feature=None, direction="positive"):
        from build123d import Plane, Pos, Vector
        from pcad import rounded_profile
        name = name or self.tmp("prof")
        pts = [self._p(p) for p in points]
        rr = [self._ev(r) for r in radii] if isinstance(radii, (list, tuple)) else self._ev(radii)
        if plane is None:
            self.bodies[name] = Pos(0, 0, self._ev(z0)) * rounded_profile(pts, rr, self._ev(height))
        else:
            x, y = Vector(*plane["x_dir"]), Vector(*plane["y_dir"])
            pl = Plane(origin=tuple(plane["origin"]), x_dir=tuple(x), z_dir=tuple(x.cross(y)))
            self.bodies[name] = rounded_profile(pts, rr, self._ev(height), plane=pl)
        return name

    def loft(self, name, sections, ruled=False, feature=None):
        """the spline / polygon sections on their planes, as scdesign.loft takes them (silhouette_loft's)"""
        import build123d as bd
        name = name or self.tmp("loft")
        faces = []
        for fr, sec in sections:
            if isinstance(fr, dict):
                o, xd, yd = (bd.Vector(*fr[k]) for k in ("origin", "x_dir", "y_dir"))
            else:
                o, xd, yd = bd.Vector(0, 0, self._ev(fr)), bd.Vector(1, 0, 0), bd.Vector(0, 1, 0)
            if isinstance(sec, tuple) and sec and sec[0] == "spline":
                pts = [o + xd * u + yd * v for u, v in sec[1]]
                wire = bd.Wire([bd.Spline(*pts, periodic=True)])
            else:
                pts = [o + xd * u + yd * v for u, v in sec]
                wire = bd.Wire.make_polygon(pts, close=True)
            faces.append(bd.Face(wire))
        self.bodies[name] = bd.loft(faces, ruled=ruled)
        return name

    def fuse(self, target, *tools, feature=None):
        for t in tools:
            self.bodies[target] = self.bodies[target] + self.bodies.pop(t)
        return target

    def cut(self, target, *tools, keep_tools=False, feature=None):
        for t in tools:
            self.bodies[target] = self.bodies[target] - (self.bodies[t] if keep_tools else self.bodies.pop(t))
        return target

    def fillet(self, body, edges, r, tangent_chain=True, feature=None):
        from build123d import Vector
        s = self.bodies[body]
        want = [Vector(*m) for m in edges]
        es = [e for e in s.edges() if any((e.position_at(0.5) - m).length < 1e-3 for m in want)]
        self.bodies[body] = s.fillet(self._ev(r), es)

    def edge_break(self, body, size, keep=None, chamfer=False, max_len=0.0):
        from pcad import edge_break
        k = None
        if keep is not None:
            def k(e):
                p0, p1, pm = e.position_at(0), e.position_at(1), e.position_at(0.5)
                return keep({"edge": e, "length": e.length, "mid": (pm.X, pm.Y, pm.Z), "start": (p0.X, p0.Y, p0.Z), "end": (p1.X, p1.Y, p1.Z)})
        self.bodies[body] = edge_break(self.bodies[body], size, chamfer=chamfer, keep=k, max_len=max_len)
        return {"edges": 0, "applied": 0}

    def shape(self, name, shape, probe=True):
        self.bodies[name] = shape
        return name

    def move(self, bodies, translate=None, axis=None, angle=None, origin=None, copy=False, body_name=None, feature=None):
        from build123d import Location, Pos
        from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf
        names = [bodies] if isinstance(bodies, str) else list(bodies)
        L = Location()
        if axis is not None and angle is not None:
            o = self._p(origin or (0, 0, 0))
            T = gp_Trsf()
            T.SetRotation(gp_Ax1(gp_Pnt(*o), gp_Dir(*[float(a) for a in axis])), math.radians(self._ev(angle)))
            L = Location(T)
        if translate is not None:
            L = Pos(*self._p(translate)) * L
        for n in names:
            self.bodies[n] = L * self.bodies[n]

    def rename(self, body, name):
        self.bodies[name] = self.bodies.pop(body)
        return name

    def remove(self, *bodies):
        for b in bodies:
            self.bodies.pop(b, None)

    def parts(self):
        return {n: s for n, s in self.bodies.items() if not n.startswith("_")}


# ---------------------------------------------------------------------------------------------------------------------
# the designs: each a design(d) function, its module-level constants, the parameters that pose it, its declarations
# ---------------------------------------------------------------------------------------------------------------------

# ---- arm: a servo-driven two-link arm (motion, joints, loads, actuators, play, require, drive, fit, spec, choices) ----
def arm_design(d):
    """an SG90 lying along X in a channel on a base, output axis +Y at (0, 0, 30); link1 (A) on its horn, link2 (B)
    on a round pin at the elbow; a clamp block sunk into the base, a spacer floating above it"""
    d.param("A", "0 deg", comment="shoulder angle: + dips the arm")
    d.param("B", "0 deg", comment="elbow angle")
    base = d.profile("base", [(-30, -30), (50, -30), (50, 30), (-30, 30)], 4.0, 6.0)
    holder = d.box_corner(None, (26.8, 22.7, 32.1), (-18.8, -26.7, 6.0))          # the channel the case lies in
    d.cut(holder, d.box_corner(None, (22.8, 24.7, 12.2), (-16.8, -27.7, 23.9)))    # the case, open toward +Y
    d.cut(holder, d.box_corner(None, (34.0, 3.5, 12.2), (-22.0, -11.3, 23.9)))     # the tabs' slot
    stop = d.box_corner(None, (6.0, 3.4, 12.0), (27.0, 3.5, 6.0))                  # a stop under link1 alone: the
    d.fuse(base, holder, stop)                                                     # sweep's first hit is one pair
    S = joint_frame((0, 0, 30), (0, 1, 0), (-1, 0, 0))                             # output +Y, case toward -X
    d.shape("servo", S * sg90(horn=False))
    d.shape("horn", S * sg90_horn())
    pl = {"origin": [0.0, 3.2, 30.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, -1.0]}   # the arm's plane, +Y normal
    link1 = d.profile("link1", [(-6, -5), (L1, -5), (L1, 5), (-6, 5)], 4.0, 4.0, plane=pl)
    d.cut(link1, d.cylinder(None, 1.5, 6.0, (L1, 2.0, 30.0), "Y"))                 # the elbow pin's bore
    pl2 = dict(pl, origin=[0.0, 7.7, 30.0])
    link2 = d.profile("link2", [(L1 - 6, -4), (L1 + L2, -4), (L1 + L2, 4), (L1 - 6, 4)], 3.0, 4.0, plane=pl2)
    d.cut(link2, d.cylinder(None, 1.5, 6.0, (L1, 6.7, 30.0), "Y"))
    d.shape("pin_elbow", Pos(L1, 2.7, 30) * Rot(-90, 0, 0) * Cylinder(1.5, 9.0, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    d.box("clamp", (10, 10, 10), (-25, 20, 8))                                     # 3 mm into the base: interference
    d.box("spacer", (8, 8, 8), (-25, -20, 20))                                     # in the air: floating
    d.move("link2", axis=(0, 1, 0), angle="B", origin=(L1, 0, 30))                 # child first
    d.move(["horn", "link1", "pin_elbow", "link2"], axis=(0, 1, 0), angle="A", origin=(0, 0, 30))


ARM_CONSTS = {"A": 0.0, "B": 0.0, "L1": 60.0, "L2": 40.0}
ARM_DECL = r'''
tip = (Pos(0, 0, 30) * Rot(0, A, 0) * Pos(L1, 0, 0) * Rot(0, B, 0) * Pos(L2, 0, 0)).position   # link2's far end
ROUTE_TIP = [(-20.0, 12.45, 6.0), (-20.0, 12.45, 20.0), (round(tip.X, 3), 12.45, round(tip.Z, 3))]   # along link2's face
parts["cable_tip"] = cable(ROUTE_TIP, 1.5)
FLEX = ["cable_tip"]
OUTPUTS = {"arm_deg": A, "tip_z": round(tip.Z, 3)}
MOTION = [{"param": "A", "range": [-30.0, 30.0], "steps": 4}, {"param": "B", "range": [-40.0, 20.0], "steps": 3}]
JOINTS = [{"name": "shoulder", "part": "link1", "axis": [[0, 0, 30], [0, 1, 0]], "range": [-30, 30],
           "carry": ["horn", "link2", "pin_elbow"], "rating": {"radial_N": 0.001, "axial_N": 0.001, "moment_Nm": 0.00001}},
          {"name": "elbow", "part": "link2", "axis": [[L1, 0, 30], [0, 1, 0]], "range": [-40, 20]}]
TORQUE_LIMIT = {"shoulder": 0.0001}
ACTUATORS = {"A": {"output": "arm_deg", "model": "SG90", "stall_Nm": SG90["stall_Nm"], "speed_dps": SG90["speed_dps"],
                   "travel": [-90, 90], "load_Nm": 0.5, "rate_dps": 60, "safety": 2}}
PLAY = [{"param": "A", "limit": 0.5, "sources": [{"name": "servo backlash", "actuator": 1.0}]}]
REQUIRE = [{"output": "tip_z", "min": 10.0, "why": "the tip clears the desk in every pose"}]
spring_q = (Pos(0, 0, 30) * Rot(0, A, 0) * Pos(30, 0, 0)).position              # a return spring's end on link1
LOADS = {"external": [{"part": "link2", "at": [L1 + L2, 9.7, 30.0], "force": [0.0, 0.0, -1.0]}],
         "springs": [{"between": [(30.0, 8.0, 6.0), (round(spring_q.X, 3), 8.0, round(spring_q.Z, 3))], "k": 0.2, "L0": 20.0,
                      "type": "extension"}],
         "friction": {"A": 0.01}, "gravity": [0, 0, -1]}
SNAP_PAIRS = [("base", "clamp")]                 # (the clamp's overlap is read as a snap's deflection in the poses)
OUTPUT_UNITS = {"arm_deg": "deg"}
DRIVE = [{"name": "shoulder", "path": ["servo", "horn", "link1"], "torque_Nm": 0.15},
         {"name": "elbow", "path": ["link1", "pin_elbow", "link2"], "torque_Nm": 0.05}]
MASSES = {"servo": 9.0, "horn": 1.0}
DENSITY = {"pin_elbow": 7.8}
PURCHASED = ["servo", "horn", "pin_elbow"]
MATERIALS = {"link1": "PETG", "link2": "PETG", "base": "PETG", "pin_elbow": "steel"}
JOINS = [["servo", "base", "screwed (2 x M2 self-tappers through the tabs)"], ["horn", "servo", "press fit (spline) + horn screw"],
         ["link1", "horn", "screwed (2 x M2 self-tappers)"], ["cable_tip", "base", "glue (taped)"], ["cable_tip", "link2", "glue (taped)"]]
ROOT = "base"
IMPORTED = ["spacer"]
SPEC = {"size": [80.0, 60.0, 38.1]}                           # forgot the arm: X is wrong on purpose
COLORS = {"base": "#ececea", "link1": "#2b2e33", "link2": "#2b2e33", "clamp": "#e8742c", "spacer": "#e8742c"}
'''

# ---- bracket: bolted, machined and printed parts (bolts, screw access, feature audit, FEA, process, cnc, bed, order) --
def bracket_design(d):
    """an aluminium plate (cnc3) with a sharp-cornered pocket and a roof over one screw; a printed bracket screwed
    down with two M3 SHCS, one hole serving nothing and one declared; a steel shim with no PROCESS; a rail too long
    for the bed"""
    plate = d.profile("plate", [(0, 0), (80, 0), (80, 50), (0, 50)], 3.0, 8.0)
    d.cut(plate, d.box_corner(None, (30, 20, 5), (10, 15, 4)))                     # pocket: sharp inside corners
    d.cut(plate, d.cylinder(None, 1.7, 10.0, (75, 20, -1.0)))                      # a hole with air at both ends
    for x in (10.0, 30.0):
        d.cut(plate, d.cylinder(None, 1.25, 6.1, (x, 15, 2.0)))                     # M3 pilots
    post = d.box_corner(None, (4, 14, 20), (40, 8, 8))
    roof = d.box_corner(None, (16, 14, 3), (28, 8, 25))                            # 8 mm over screw_2's head
    d.fuse(plate, post, roof)
    br = d.profile("bracket", [(0, 0), (40, 0), (40, 30), (0, 30)], 3.0, 6.0, z0=8.0)
    for x in (10.0, 30.0):
        d.cut(br, d.cylinder(None, 1.7, 8.0, (x, 15, 7.0)))                         # M3 clearance
    d.cut(br, d.cylinder(None, 1.7, 8.0, (20, 8, 7.0)))                            # a hole that serves nothing
    d.cut(br, d.cylinder(None, 3.0, 8.0, (20, 24, 7.0)))                           # declared: cable exit
    for i, x in enumerate((10.0, 30.0), start=1):
        d.shape(f"screw_{i}", Pos(x, 15, 14) * socket_head_screw("M3", 10, thread="pilot"))
    d.box_corner("shim", (10, 10, 2), (60, 30, 8))
    d.box_corner("rail", (150, 8, 6), (-35, 40, 8))


BRACKET_CONSTS = {}
BRACKET_DECL = r'''
PROCESS = {"plate": "cnc3"}
MATERIALS = {"plate": "6061-T6", "bracket": "PLA", "shim": "steel", "rail": "PLA"}
DENSITY = {"plate": 2.7, "shim": 7.8}
PURCHASED = ["screw_1", "screw_2"]
PRINT_BED = [100.0, 100.0, 60.0]
BOLTS = [{"name": "bracket", "at": [[10, 15, 14], [30, 15, 14], [50, 15, 14]], "axis": [0, 0, 1], "size": "M3", "grade": "8.8",
          "tapped_in": "6061-T6", "engagement_mm": 4.0, "force": [0, 0, 500.0], "moment": [0.5, 0.0, 0.0], "safety": 2}]
STRUCTURE = [{"part": "bracket", "material": "PLA", "fixed": [{"at": [10, 15, 11], "r": 3}, {"at": [30, 15, 11], "r": 3}],
              "loads": [{"at": [38, 28, 14], "r": 2, "force": [0.0, 0.0, -800.0]}], "safety": 2, "max_deflection_mm": 0.05,
              "build_dir": [0, 0, 1]}]
FEATURE_PURPOSE = {"bracket": [{"d": 6.0, "for": "cable exit"}]}
ASSEMBLY = ["plate", "bracket", "screw_1", "screw_2", "shim", "rail"]
CNC_MIN_CORNER_R = 1.0
DRAWING_NOTES = {"plate": ["6061-T6, deburr all edges", "pocket floor Ra 3.2"]}
BOM = {"M3 x 10 SHCS": "screw_*"}
JOINS = [["shim", "plate", "glue"], ["rail", "plate", "glue"]]
COLORS = {"plate": "#b9bec5", "bracket": "#2b2e33", "rail": "#ececea"}
'''

# ---- enclosure: a board and a cell in an open box (electrical, boards, thermal, connectors, pcbs, see-through) -------
def enclosure_design(d):
    """an open box with 3 mm walls; an ESP32 DevKit resting on its pins with its USB port facing a wall; an 18650
    standing on the floor"""
    box = d.profile("box", [(0, 0), (90, 0), (90, 70), (0, 70)], 4.0, 72.0)
    d.cut(box, d.profile(None, [(3, 3), (87, 3), (87, 67), (3, 67)], 2.0, 80.0, z0=3.0))
    d.shape("esp32", Pos(10, 5, 11.5) * board("esp32_devkit"))
    d.shape("battery", Pos(60, 40, 3) * board("cell_18650"))


ENCLOSURE_CONSTS = {}
ENCLOSURE_DECL = r'''
from pcb import Board
_b = Board("sens", [(0, 0), (30, 0), (30, 20), (0, 20)], corner_r=1.0)
_b.place("U1", "Prometheus_Sensor:Bosch_BMP390_LGA-10_2x2mm_P0.5mm", (7.0, 10.0), 0, "BMP390", "Bosch BMP390")
_b.place("J1", "Prometheus_Connector:PinHeader_3x06_P2.54mm_Vertical", (21.0, 10.0), 0, "header", "2.54 mm 3x6")
_b.net("VDD", [("U1", "1"), ("J1", "1")], 0.1)
PCBS = {"sens": _b}
_pcb_parts = {k: v for k, v in _b.parts(3.0, models=False).items() if v.solids()}   # (no pours: the top copper is empty)
parts.update({k: Pos(10, 40, 0) * v for k, v in _pcb_parts.items()})
ROUTE_LEAD = [(80.0, 49.0, 60.0), (80.0, 20.0, 60.0), (80.0, 20.0, 20.0), (64.0, 20.0, 20.0)]
parts["cable_lead"] = cable(ROUTE_LEAD, 1.5)
PURCHASED = ["esp32", "battery", "cable_lead"] + list(_pcb_parts)
PROCESS = {n: "pcb" for n in _pcb_parts}
ELECTRICAL = {"components": {"battery": {**elec("cell_18650"), "part": "battery"},
                             "esp32": {**elec("esp32_devkit"), "part": "esp32"},
                             "heater": {"kind": "load", "part": "box", "v_in": [3.0, 5.0], "A": 6.0}},
              "wires": [{"from": "battery", "to": "esp32", "gauge": "30AWG", "length_mm": cable_length(ROUTE_LEAD),
                         "route": ROUTE_LEAD, "cable": "cable_lead", "od_mm": 1.5},
                        {"from": "battery", "to": "heater", "gauge": "30AWG", "length_mm": 30}]}
BOARDS = {"esp32": {"use": ["micro-usb"], "heat_w": 15.0}}               # (a catalogue board's heat is declared here)
HIDDEN_OK = ["sens_pcb"]                                                  # (the open box shows it: meant)
THERMAL = {"ambient_c": 35, "zones": [{"name": "box", "walls": ["box"], "vent_mm2": 0}]}
CONNECTORS = [{"part": "esp32", "at": [9.0, 19.15, 14.5], "dir": [-1, 0, 0], "d": 12, "length": 30, "name": "usb"}]
JOINS = [["esp32", "box", "glue (foam tape)"], ["battery", "box", "strap"], ["cable_lead", "battery", "weld (soldered)"]]
COLORS = {"box": "#ececea"}
'''

# ---- looks: the form checks (off-library, stand-ins, raw edges, stacked plates, pass-through, coaxial, radii, ledge) --
def looks_design(d):
    """a servo drawn as a box; two raw plates a millimetre apart with bores 0.4 mm off one axis; a bought shaft poking
    out of the lower plate; a knob with five unrelated radii; a block with a near-flush step; a part in two pieces;
    a 0.3 mm hood on the step and a screw standing on a post with nothing under its head"""
    d.box("servo_fake", (23, 12, 23), (-20, 30, 11.5))
    a = d.box_corner("plate_a", (60, 40, 4), (20, -20, 30))                      # the two plates on top: their gap
    d.cut(a, d.cylinder(None, 2.0, 6.0, (40, 0, 29)))                              # reaches the assembly's outside
    d.cut(a, d.cylinder(None, 3.0, 6.0, (70, 10, 29)))
    b = d.box_corner("plate_b", (40, 40, 2), (20, -20, 35.0))
    d.cut(b, d.cylinder(None, 2.0, 4.0, (40.4, 0, 34)))
    d.shape("encoder_shaft", Pos(70, 10, 6) * Cylinder(2.9, 30, align=(Align.CENTER, Align.CENTER, Align.MIN)))   # 2 mm proud of plate_a
    knob = d.profile("knob", [(-40, -40), (-10, -40), (-10, -10), (-40, -10)], [2.5, 4.0, 7.0, 12.0], 10.0)
    d.edge_break(knob, 0.5)
    step = d.box_corner("step", (30, 30, 10), (-80, -15, 0))
    d.fuse(step, d.box_corner(None, (29.4, 14, 4), (-79.7, -15, 10)))
    d.shape("two_piece", Pos(0, 60, 5) * (Box(10, 10, 10) + Pos(20, 0, 0) * Box(10, 10, 10)))
    d.box_corner("hood", (12, 12, 0.3), (-78, 1, 10))                             # a skin, not a part, on the step
    d.cylinder("post", 4.0, 8.0, (-58, 8, 10))                                      # a screw standing on a post: its
    d.shape("screw_post", Pos(-58, 8, 18) * (Pos(0, 0, 1.5) * Cylinder(2.75, 3)     #  head clamps nothing
                                             + Pos(0, 0, -3) * Cylinder(1.5, 6)))
    from scdesign import silhouette_loft                     # a styled lid with a pin from inside 1 mm through its
    lid = silhouette_loft(d, "lid", 100.0, 160.0, 20.0, 0.0, 25.0, stations=5)   # side wall (skin_breaks)
    d.cut(lid, silhouette_loft(d, None, 100.0, 160.0, 20.0, 0.0, 25.0, stations=5, inset=2.0, extend=1.0))
    d.fuse(lid, d.cylinder(None, 1.2, 21.0, (130.0, 0.0, 10.0), "Y"))


LOOKS_CONSTS = {}
LOOKS_DECL = r'''
PURCHASED = ["servo_fake", "encoder_shaft"]
INTENT = "mechanism"
CHECKS = {"edge_breaks": "block", "ledges": "block", "radius_families": "block", "near_coaxial": "block", "seams": "block",
          "skin_breaks": "block"}
JOINS = [["plate_a", "plate_b", "two M3 screws"]]   # (none modelled: join_claims)
FINISHES = {"plates": {"parts": ["plate_a", "plate_b"], "pick": 0,
                       "options": [{"name": "Matte black spray paint", "look": "matte", "color": "#222222", "how": "primer, 2 coats"}]}}
COLORS = {"plate_a": "#ececea", "plate_b": "#ececea", "knob": "#2b2e33"}
'''

# ---- walker: a two-legged body (stance, support, wheels, ball joints, gears, mirrored, placeholder, references) ------
def walker_design(d):
    """a body on two legs with feet; a tyreless wheel under it; a ball stud with a rod end off its centre; two gears
    on its top phased tooth on tooth, turned by G"""
    d.param("G", "0 deg", comment="gear_a's turn")
    body = d.box("body", (60, 40, 20), (0, 0, 70))
    d.cut(body, d.cylinder(None, tap_drill_d("M3") / 2, 4.1, (-20, -12, 76)))
    for s, n in ((1, "l"), (-1, "r")):
        d.box(f"leg_{n}", (8, 8, 56), (20, s * 16, 32))
        d.box(f"foot_{n}", (20, 12, 4), (20, s * 16, 2))
    d.shape("wheel_l", Pos(-20, -3, 48) * Rot(-90, 0, 0) * Cylinder(12, 6, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    d.shape("ball_stud", Pos(-20, -12, 80) * ball_stud(size="M3"))
    d.shape("rod_end", Pos(-20, -12, 80 + ball_stud_height(size="M3") + 1.0) * rod_end(size="M3"))
    d.shape("gear_a", Pos(10, 0, 80) * spur_gear(1.0, 20, 6, bore=3))
    d.shape("gear_b", Pos(30, 0, 80) * spur_gear(1.0, 20, 6, bore=3))
    d.move("gear_a", axis=(0, 0, 1), angle="G", origin=(10, 0, 80))
    d.move("gear_b", axis=(0, 0, 1), angle="-G", origin=(30, 0, 80))


WALKER_CONSTS = {"G": 0.0}
WALKER_DECL = r'''
MOTION = {"param": "G", "range": [0.0, 18.0], "steps": 2}
GEAR_PAIRS = [("gear_a", "gear_b")]
JOINTS = [{"name": "hip_l", "part": "leg_l", "axis": [[20, 16, 60], [0, 1, 0]], "range": [-20, 20], "carry": ["foot_l"]},
          {"name": "hip_r", "part": "leg_r", "axis": [[20, -16, 60], [0, 1, 0]], "range": [-20, 20], "carry": ["foot_r"]}]
TORQUE_LIMIT = {"hip_l": 0.001, "hip_r": 0.001}
STANCE = {"cases": {"both": ["foot_l", "foot_r"], "left": ["foot_l"]}, "factor": 1.5}
SUPPORT = {"feet": ["foot_l", "foot_r"], "margin": 30}
MIRRORED = {"plane": "XZ", "parts": ["leg_r", "foot_r"]}
TRACTION = {"surface": "carpet"}
ROLES = {"wheel_l": "wheel"}
MATERIALS = {"wheel_l": "PLA", "body": "PLA"}
PURCHASED = ["ball_stud", "rod_end", "gear_a", "gear_b"]
JOINS = [["rod_end", "ball_stud", "ball joint"], ["ball_stud", "body", "screwed (M3 into the body)"],
         ["wheel_l", "body", "press fit (axle, not modelled)"], ["gear_a", "body", "press fit (shaft)"], ["gear_b", "body", "press fit (shaft)"],
         ["leg_l", "body", "glue"], ["leg_r", "body", "glue"], ["foot_l", "leg_l", "glue"], ["foot_r", "leg_r", "glue"]]
PLACEHOLDER = {"body": "layout block: the torso shell comes later"}
REFERENCES = {"legs": {"like": "a two-legged table: straight legs under a slab"}}
IMPROVE = ["real knee joints", {"what": "a tyre on the wheel", "why": "a hard PLA wheel slips", "parts": ["wheel_l"]}]
CHOICES = {"gears": {"needs": "a 1:1 mesh turned by hand", "pick": "printed m1 z20 spur gears", "over": "bought steel gears: heavier"}}
COLORS = {"body": "#ececea", "leg_l": "#2b2e33", "leg_r": "#2b2e33"}
'''

# ---- finger: a tendon-driven finger (tendons: pairs in sheaths) -----------------------------------------------------
def finger_design(d):
    """a knuckle block and a finger link turning about Y at (20, 0, 10) by J; the tendons run in the program"""
    d.param("J", "0 deg", comment="finger flexion")
    d.box_corner("knuckle", (20, 16, 20), (0, -8, 0))
    d.shape("pin_knuckle", Pos(20, -8, 10) * Rot(-90, 0, 0) * Cylinder(2.0, 16.0, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    f = d.box_corner("finger", (40, 12, 8), (20, -6, 6))
    d.cut(f, d.cylinder(None, 2.0, 14.0, (20, -7, 10), "Y"))
    d.move("finger", axis=(0, 1, 0), angle="J", origin=(20, 0, 10))


FINGER_CONSTS = {"J": 0.0}
FINGER_DECL = r'''
def _tendon(side):
    r = 5.0 if side == "flexor" else 4.0                       # unequal pulleys: the loop changes length (a fault)
    zs = 10.0 - r if side == "flexor" else 10.0 + r
    a = math.radians(J)
    wrap = (20.0 + r * math.sin(a), 0.0, 10.0 - r * math.cos(a)) if side == "flexor" else (20.0 - r * math.sin(a), 0.0, 10.0 + r * math.cos(a))
    end = (Pos(20, 0, 10) * Rot(0, J, 0) * Pos(30, 0, zs - 10.0)).position
    return [(-60.0, 0.0, zs), (-10.0, 0.0, zs), (20.0, 0.0, zs), wrap, (round(end.X, 3), 0.0, round(end.Z, 3))]
TENDONS = {"line": {"name": "Dyneema 0.5", "d_mm": 0.5, "break_N": 200.0, "safety": 2, "D_over_d": 8},
           "params": ["J"],
           "sheaths": {"s_flex": {"route": [[-60.0, 0.0, 5.0], [-10.0, 0.0, 5.0]], "min_bend_r": 10.0},
                       "s_ext": {"route": [[-60.0, 0.0, 15.0], [-10.0, 0.0, 15.0]], "min_bend_r": 10.0}},
           "pairs": {"J": {"flexor": _tendon("flexor"), "extensor": _tendon("extensor"), "preload_N": 2.0,
                           "drive": {"model": "spool", "stroke_mm": [0.0, 10.0], "force_N": 30.0}}},
           "loads": [{"name": "pinch", "torque_Nm": {"J": 0.3}}]}
MOTION = {"param": "J", "range": [0.0, 60.0], "steps": 3}
PURCHASED = ["pin_knuckle"]
JOINS = [["pin_knuckle", "knuckle", "press fit"]]
COLORS = {"knuckle": "#ececea", "finger": "#2b2e33"}
'''

# ---- cube: a reaction-wheel balancer (balance) ----------------------------------------------------------------------
def cube_design(d):
    """a hollow cube with a GL30 on its +X face (axis X) and a flywheel on the rotor; balancing on the bottom edge along X"""
    d.box("cube", (60, 60, 60), (0, 0, 30))
    d.cut("cube", d.box(None, (56, 56, 56), (0, 0, 30)))
    S = joint_frame((30 + GL30["length"] + 4.0, 0, 30), (1, 0, 0), (0, 0, -1))      # base lugs on the +X face, axis X
    d.shape("stator", S * gl30("stator"))
    d.shape("rotor", S * gl30("rotor"))
    d.shape("flywheel", Pos(30 + GL30["length"] + 4.0, 0, 30) * Rot(0, 90, 0) * (Cylinder(28, 4, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Cylinder(3, 4, align=(Align.CENTER, Align.CENTER, Align.MIN))))


CUBE_CONSTS = {}
CUBE_DECL = r'''
MASSES = {"stator": 35.0, "rotor": 15.0}
DENSITY = {"flywheel": 7.8, "cube": 1.2}
MATERIALS = {"flywheel": "steel", "cube": "PETG"}
PROCESS = {"flywheel": "turned"}
PURCHASED = ["stator", "rotor"]
JOINTS = [{"name": "wheel", "part": "flywheel", "axis": [[62, 0, 30], [1, 0, 0]], "range": [0, 360], "carry": ["rotor"]}]
BALANCE = {"wheels": [{"name": "x", "part": ["flywheel", "rotor"], "axis": [[62, 0, 30], [1, 0, 0]], "motor": "gl30", "driver_A": 8.0}],
           "contacts": {"edge x": {"points": [[-30, -30, 0], [30, -30, 0]], "radius": 1.0}},
           "v_bus": 10.5, "loop_hz": 500, "delay_steps": 1, "angle_noise_deg": 0.05, "gyro_noise_dps": 0.1,
           "bias_deg": 0.5, "tilt0_deg": 2.0, "push_Ns": 0.02, "mu": 0.4}
JOINS = [["stator", "cube", "screwed (3 x M3)"], ["rotor", "stator", "bearing (the motor's own)"], ["flywheel", "rotor", "screwed (4 x M3)"]]
CHOICES = {"wheel motor": {"needs": "no backlash, 0.03 N m catch torque", "pick": "CubeMars GL30 gimbal BLDC", "over": "N20 gearmotor: backlash jitters"},
           "battery": {"needs": "3S for the GL30 at 12 V", "pick": "3S LiPo 650 mAh", "over": "2S: half the torque"}}
COLORS = {"cube": "#ececea", "flywheel": "#b9bec5"}
'''

# ---- rocket: a model rocket (rocket) ---------------------------------------------------------------------------------
def rocket_design(d):
    """a nose, a tube and three small fins on a 29 mm airframe"""
    d.cylinder("tube", 14.5, 300.0, (0, 0, 0))
    d.cut("tube", d.cylinder(None, 13.5, 302.0, (0, 0, -1)))
    d.sphere("nose", 14.5, (0, 0, 300.0))
    d.cut("nose", d.box(None, (40, 40, 40), (0, 0, 280.0)))                     # a dome sitting on the tube
    for k in range(3):
        a = math.radians(120.0 * k)
        fin = d.box_corner(None, (20, 2, 30), (14.0, -1.0, 10.0))
        d.move(fin, axis=(0, 0, 1), angle=120.0 * k, origin=(0, 0, 0))
        d.fuse("tube", fin)


ROCKET_CONSTS = {}
ROCKET_DECL = r'''
ROCKET = {"nose": {"shape": "ogive", "length": 14.5, "d": 29.0, "tip_z": 314.5}, "body": {"d": 29.0, "z_aft": 0.0, "z_fore": 300.0},
          "fins": [{"count": 3, "root": 30.0, "tip": 30.0, "span": 20.0, "sweep": 0.0, "root_le_z": 10.0, "thickness": 2.0, "roll_deg": 0.0}],
          "motors": [{"type": "F15", "part": "tube", "nozzle": [0, 0, 0], "axis": [0, 0, 1], "role": "ascent"}],
          "rail": {"length_m": 1.0}}
DENSITY = {"tube": 1.2, "nose": 1.2}
JOINS = [["nose", "tube", "press fit (shoulder)"]]
COLORS = {"tube": "#ececea", "nose": "#e8742c"}
'''

# ---- limits: more parts than the assembly checks take; a PRINT_BED the bed check cannot read (size_limit, harness) --
def limits_design(d):
    for i in range(4):
        d.box(f"block_{i}", (10, 10, 10), (12.0 * i, 0, 5))


LIMITS_CONSTS = {}
LIMITS_DECL = r'''
PRINT_BED = "big"
JOINS = [["block_1", "block_0", "glue"], ["block_2", "block_1", "glue"], ["block_3", "block_2", "glue"]]
'''

DESIGNS: Dict[str, Dict[str, Any]] = {
    "arm": {"fn": arm_design, "consts": ARM_CONSTS, "pose": {"A": "deg", "B": "deg"}, "decl": ARM_DECL,
            "checks": ["motion", "joints", "motion_load", "joint_torque", "actuators", "play", "require", "drive",
                       "floating", "interference", "fastening", "spec", "choices", "joint_loads", "solids", "mesh"],
            "decls": ["MOTION", "JOINTS", "TORQUE_LIMIT", "ACTUATORS", "PLAY", "REQUIRE", "OUTPUTS", "OUTPUT_UNITS", "LOADS",
                      "SNAP_PAIRS", "DRIVE", "MASSES", "DENSITY", "PURCHASED", "MATERIALS", "JOINS", "ROOT", "IMPORTED", "SPEC",
                      "COLORS", "FLEX"]},
    "bracket": {"fn": bracket_design, "consts": BRACKET_CONSTS, "pose": {}, "decl": BRACKET_DECL,
                "checks": ["bolts", "screw_access", "feature_audit", "structure", "process", "cnc", "bed_fit",
                           "assembly_seq", "assembly_stuck", "fastening", "rounding"],
                "decls": ["PROCESS", "PRINT_BED", "BOLTS", "STRUCTURE", "FEATURE_PURPOSE", "ASSEMBLY", "CNC_MIN_CORNER_R",
                          "DRAWING_NOTES", "BOM"]},
    "enclosure": {"fn": enclosure_design, "consts": ENCLOSURE_CONSTS, "pose": {}, "decl": ENCLOSURE_DECL,
                  "checks": ["electrical", "boards", "thermal", "connectors", "pcbs", "edge_breaks"],
                  "decls": ["ELECTRICAL", "BOARDS", "THERMAL", "CONNECTORS", "PCBS", "HIDDEN_OK"]},
    "looks": {"fn": looks_design, "consts": LOOKS_CONSTS, "pose": {}, "decl": LOOKS_DECL, "full": True,
              "checks": ["off_library", "stand_ins", "edge_breaks", "stacked_faces", "pass_through", "near_coaxial",
                         "radius_families", "ledges", "seams", "skin_breaks", "join_claims", "solids", "floating",
                         "loose_screws",
                         "thin_parts"],
              "decls": ["INTENT", "CHECKS", "FINISHES"]},
    "walker": {"fn": walker_design, "consts": WALKER_CONSTS, "pose": {"G": "deg"}, "decl": WALKER_DECL,
               "checks": ["stance", "support", "wheels", "ball_joints", "motion", "joint_torque"],
               "decls": ["GEAR_PAIRS", "STANCE", "SUPPORT", "MIRRORED", "PLACEHOLDER", "REFERENCES", "IMPROVE", "CHOICES",
                         "TRACTION", "ROLES"]},
    "finger": {"fn": finger_design, "consts": FINGER_CONSTS, "pose": {"J": "deg"}, "decl": FINGER_DECL,
               "checks": ["tendons"], "decls": ["TENDONS"]},
    "cube": {"fn": cube_design, "consts": CUBE_CONSTS, "pose": {}, "decl": CUBE_DECL,
             "checks": ["balance"], "decls": ["BALANCE"]},
    "rocket": {"fn": rocket_design, "consts": ROCKET_CONSTS, "pose": {}, "decl": ROCKET_DECL,
               "checks": ["rocket"], "decls": ["ROCKET"]},
    "limits": {"fn": limits_design, "consts": LIMITS_CONSTS, "pose": {}, "decl": LIMITS_DECL,
               "env": {"PROMETHEUS_MAX_CHECK_PARTS": "2", "STUDIO_WARM": "0"},
               "checks": ["size_limit", "harness"], "decls": []},
}


# every declaration occ_services/ai_prompts_v2.py documents: the design here that makes it (its checks are judged
# against the twin), or the gallery port that does; a declaration is read from the program, never from the geometry,
# so the SolidCraft path differs only through the parts it reaches
SC_ONLY = {"off_library"}               # a check that exists for SolidCraft designs alone: nothing to twin it with
GALLERY = {"quadruped_sts_sc": "cad_bench/projects/solidcraft/quadruped_sts_sc.py",
           "phone_stand_sc": "cad_bench/projects/solidcraft/phone_stand_sc.py",
           "glass_bottle_sc": "cad_bench/projects/solidcraft/glass_bottle_sc.py",
           "cycloidal_actuator_sc": "cad_bench/projects/solidcraft/cycloidal_actuator_sc.py",
           "hinged_box_inline": "cad_bench/projects/solidcraft/hinged_box_inline.py"}
DECLARATIONS: Dict[str, str] = {        # declaration -> what reads it (the check, or the tool)
    "SPEC": "spec", "MOTION": "motion (poses as SolidCraft parameters)", "JOINTS": "joints, joint_torque, joint_loads",
    "TORQUE_LIMIT": "joint_torque, stance", "ACTUATORS": "actuators (+ ACTUATOR_TORQUE, the older form)",
    "ACTUATOR_TORQUE": "motion_load (older form of ACTUATORS)", "PLAY": "play", "REQUIRE": "require",
    "OUTPUTS": "require, actuators", "OUTPUT_UNITS": "motion_load (a rotary output)",
    "LOADS": "motion_load, joint_torque, joint_loads (springs, friction, external, gravity)",
    "SNAP_PAIRS": "motion (a snap's deflection is not a collision)", "GEAR_PAIRS": "motion (gear meshes), drive",
    "DRIVE": "drive", "TRACTION": "wheels", "ROLES": "wheels", "STANCE": "stance, actuators (stance_joint)",
    "SUPPORT": "support (and every MOTION pose)", "BALANCE": "balance", "ROCKET": "rocket", "TENDONS": "tendons",
    "BOLTS": "bolts", "STRUCTURE": "structure", "ELECTRICAL": "electrical, choices", "PCBS": "pcbs",
    "BOARDS": "boards, thermal", "THERMAL": "thermal", "CONNECTORS": "connectors", "PASS_THROUGH": "pass_through",
    "HIDDEN_OK": "edge_breaks (see-through)", "FEATURE_PURPOSE": "feature_audit", "ASSEMBLY": "screw_access, assembly_seq, the animation",
    "JOINS": "fastening, motion (integrity), ball_joints, drive", "ROOT": "fastening", "PURCHASED": "every check's bought parts",
    "PLACEHOLDER": "the summary's placeholders, stand_ins", "IMPORTED": "imported_notes", "MIRRORED": "interference, motion (mirrored copies skipped)",
    "FLEX": "joints (left out of the rigid sweep), motion", "MASSES": "mass: stance, support, joint_torque, balance, rocket",
    "DENSITY": "mass", "MATERIALS": "wheels, process, drawings", "PROCESS": "cnc, bed_fit, process, looks",
    "PRINT_BED": "bed_fit", "CNC_MIN_CORNER_R": "cnc", "CHOICES": "choices", "INTENT": "the check plan", "CHECKS": "the check plan",
    "IMPROVE": "the summary's improve list", "REFERENCES": "the summary's references", "COLORS": "renders, the viewer, the painted .sc",
    "FINISHES": "the viewer's Adjust tab", "DRAWING_NOTES": "the drawing set", "BOM": "fab_pack", "EXPLODE": "the exploded view",
}
DECL_GALLERY: Dict[str, List[str]] = {   # declarations no design here makes: the gallery port that does, or the tool
    "ACTUATOR_TORQUE": ["cycloidal_actuator_sc"], "EXPLODE": [],
}


def declarations_matrix() -> str:
    """every documented declaration: the design here (or the gallery port) that makes it, and what reads it"""
    lines = ["| declaration | read by | made by |", "|---|---|---|"]
    by: Dict[str, List[str]] = {}
    for name, D in DESIGNS.items():
        for d in D["decls"]:
            by.setdefault(d, []).append(name)
    import re as _re
    for g, path in GALLERY.items():
        try:
            txt = (BACKEND / path).read_text()
        except OSError:
            continue
        for d in set(_re.findall(r"^([A-Z][A-Z_0-9]*)\s*=", txt, _re.M)):
            if d in DECLARATIONS and g not in by.get(d, []):
                by.setdefault(d, []).append(g)
    for d, reads in DECLARATIONS.items():
        made = by.get(d) or DECL_GALLERY.get(d) or []
        lines.append(f"| `{d}` | {reads} | {', '.join(made) if made else '(a viewer / tool input: the same code on both backends)'} |")
    return "\n".join(lines)


HEADER = '''# {title}: a purpose-made design for cad_bench.sc_checks ({kind}). Every check it exercises has a deliberate
# fault, so the check must speak: the SolidCraft build and the build123d twin must raise the same items.
import math
import re
from build123d import *
import pcad
from pcad import *
from boards import board, elec
'''


def program(name: str, kind: str = "sc") -> str:
    """the program text of design ``name`` built as a SolidCraft design (``kind="sc"``) or as its build123d twin"""
    D = DESIGNS[name]
    src = textwrap.dedent(inspect.getsource(D["fn"]))
    src = re.sub(r"^def \w+\(", "def design(", src, count=1, flags=re.M)
    consts = "".join(f"{k} = {v!r}\n" for k, v in D["consts"].items())
    out = [HEADER.format(title=name.upper(), kind="SolidCraft design" if kind == "sc" else "build123d twin")]
    if kind == "sc":
        out.append("import scdesign, scraft\n\n")
    else:
        out.append(textwrap.dedent(inspect.getsource(B3DDesign)) + "\n\n")
    out.append(consts + "\n\n" + src + "\n\n")
    if kind == "sc":
        pose = ", ".join(f'{p}=f"{{float({p})}} {u}"' if u else f"{p}={p}" for p, u in D["pose"].items())
        out.append("SC = scdesign.build_once(design)\n")
        out.append(f"parts = scraft.parts(SC{', ' + pose if pose else ''})\n")
    else:
        pose = ", ".join(f'"{p}": {p}' for p in D["pose"])
        out.append(f"_d = B3DDesign(pose={{{pose}}})\ndesign(_d)\nparts = _d.parts()\n")
    out.append(D["decl"].lstrip("\n"))
    out.append("result = Compound(children=list(parts.values()))\n")
    return "".join(out)


def write(name: str, out_dir, kind: str = "sc") -> Path:
    p = Path(out_dir) / f"{name}_{kind}.py"
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(program(name, kind))
    return p


# ---------------------------------------------------------------------------------------------------------------------
# building and judging
# ---------------------------------------------------------------------------------------------------------------------
def build(name: str, kind: str, out_dir, quick: bool = False) -> Dict[str, Any]:
    """build design ``name`` as ``kind`` through the harness (occ_services.studio.build, the runner the app and
    agent_build use): the runner's result plus the plan's split (feedback / advisory / by_check) and per-check items"""
    import asyncio
    import contextlib
    from occ_services import check_plan, studio
    D = DESIGNS[name]
    code = program(name, kind)
    out = Path(out_dir) / f"{name}_{kind}"
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{name}_{kind}.py").write_text(code)
    plan = check_plan.plan_for(code)
    saved = {k: os.environ.get(k) for k in (D.get("env") or {})}
    os.environ.update(D.get("env") or {})
    t = time.time()
    try:
        with contextlib.redirect_stdout(sys.stderr):
            res = asyncio.run(studio.build(code, out, quick=quick and not D.get("full"), flags=plan.job_flags()))
    finally:
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    row: Dict[str, Any] = {"ok": bool(res.get("ok")), "error": res.get("error"), "wall_s": round(time.time() - t, 1),
                           "traceback": (res.get("traceback") or "")[-1500:] if not res.get("ok") else None}
    if res.get("ok"):
        sp = check_plan.split(res, plan, studio.check_feedback)
        items = check_plan.attribute(res, lambda r: studio.check_feedback(r, looks=True))
        row.update(feedback=sp["feedback"], advisory=sp["advisory"], by_check=sp["by_check"],
                   items={c: [t_ for cc, t_ in items if cc == c] for c in {cc for cc, _ in items}},
                   keys=sorted(k for k in res if k not in ("parts",) and res[k] not in (None, [], {}, "")),
                   parts={p["name"]: p.get("bbox") for p in res.get("parts") or [] if isinstance(p, dict)},
                   timings=res.get("timings"), check_errors=res.get("check_errors"),
                   solidcraft=res.get("solidcraft"), imported_notes=res.get("imported_notes"))
    return row


def _heads(text: str) -> list:
    from cad_bench.check_matrix import _heads as h
    return h(text)


NUM = re.compile(r"-?\d+(?:\.\d+)?")


PAIR = re.compile(r"'([^']+)' (hits|passes [^']* from) '([^']+)'")


def _pair(t: str) -> str:
    """a collision names its two parts in the order the parts came (two kernels can list them differently): the
    same finding either way, so the pair is put in one order"""
    def one(m):
        x, y = sorted((m.group(1), m.group(3)))
        return f"'{x}' {m.group(2)} '{y}'"
    return PAIR.sub(one, t)


def _close(a: str, b: str, rel: float = 0.01, abs_: float = 0.05) -> bool:
    """the same item: the same words, every number within 1 % (or 0.05): the two kernels mesh and measure a part a
    hair apart (a gear overlap of 23.46 against 23.48 mm3, a stress of 221.7 against 221.8 MPa)"""
    a, b = _pair(a), _pair(b)
    if NUM.sub("#", a) != NUM.sub("#", b):
        return False
    for x, y in zip(NUM.findall(a), NUM.findall(b)):
        fx, fy = float(x), float(y)
        if abs(fx - fy) > max(abs_, rel * max(abs(fx), abs(fy))):
            return False
    return True


def same_items(a: List[str], b: List[str]) -> bool:
    """every item of a has its twin in b and the other way: one to one, by each item's head (its first sentence's
    first characters, as cad_bench.check_matrix compares items: the finding, not which of two equal edges it names
    as the longest), with numbers within _close's tolerance"""
    left = [h for t in b for h in _heads(t)]
    for t in a:
        for h in _heads(t):
            m = next((u for u in left if _close(h, u)), None)
            if m is None:
                return False
            left.remove(m)
    return not left


def judge(name: str, sc: Dict[str, Any], b3d: Dict[str, Any]) -> Dict[str, Any]:
    """per check this design exercises: did its result key appear on the .sc build, did it raise items, are they the
    twin's; and whether the parts' bounding boxes agree between the two builds"""
    from occ_services.check_plan import BY_ID
    out: Dict[str, Any] = {"checks": {}, "geometry": {}}
    for c in DESIGNS[name]["checks"]:
        keys = {k.partition(".")[0] for k in BY_ID[c].keys}
        row = {"key_sc": bool(sc.get("ok") and keys & set(sc.get("keys") or [])),
               "key_b3d": bool(b3d.get("ok") and keys & set(b3d.get("keys") or [])),
               "items_sc": (sc.get("items") or {}).get(c, []), "items_b3d": (b3d.get("items") or {}).get(c, [])}
        row["fires_sc"] = bool(row["items_sc"])
        row["same"] = same_items(row["items_sc"], row["items_b3d"])
        out["checks"][c] = row
    ps, pb = sc.get("parts") or {}, b3d.get("parts") or {}
    agree, differ = [], {}
    for n in sorted(set(ps) | set(pb)):
        a, b = ps.get(n), pb.get(n)
        fa = (a["min"] + a["max"]) if isinstance(a, dict) else [v for q in (a or []) for v in (q if isinstance(q, (list, tuple)) else [q])]
        fb = (b["min"] + b["max"]) if isinstance(b, dict) else [v for q in (b or []) for v in (q if isinstance(q, (list, tuple)) else [q])]
        if a and b and len(fa) == len(fb) and all(abs(float(x) - float(y)) <= 0.05 for x, y in zip(fa, fb)):
            agree.append(n)
        else:
            differ[n] = {"sc": a, "b3d": b}
    out["geometry"] = {"agree": agree, "differ": differ}
    return out


def run(out: str, only=None, quick: bool = False, kinds=("sc", "b3d")) -> Dict[str, Any]:
    res: Dict[str, Any] = {"tier": "quick" if quick else "full", "designs": {}}
    work = Path(out).with_suffix("") / "builds"
    for name in DESIGNS:
        if only and name not in only:
            continue
        row = {k: build(name, k, work, quick=quick) for k in kinds}
        if "sc" in row and "b3d" in row:
            row["judge"] = judge(name, row["sc"], row["b3d"])
        res["designs"][name] = row
        Path(out).write_text(json.dumps(res, indent=1, default=str))
        print(f"{name}: " + ", ".join(f"{k} {'ok' if row[k].get('ok') else 'FAILED'} {row[k].get('wall_s')} s" for k in kinds),
              file=sys.stderr)
    return res


def matrix(res: Dict[str, Any]) -> str:
    """the check x works-on-.sc table: every REGISTRY check, the design that exercises it, and the verdict"""
    from occ_services.check_plan import REGISTRY
    by: Dict[str, List[tuple]] = {}
    for name, row in res["designs"].items():
        for c, j in (row.get("judge") or {}).get("checks", {}).items():
            by.setdefault(c, []).append((name, j))
    lines = ["| check | what | design | on the .sc build | same items as the twin |", "|---|---|---|---|---|"]
    for c in REGISTRY:
        rows = by.get(c.id)
        if not rows:
            lines.append(f"| `{c.id}` | {c.what} | (gallery ports) | - | - |")
            continue
        for name, j in rows:
            ran = "ran" if j["key_sc"] else ("ran" if j["key_b3d"] is False and j["items_sc"] == [] else "NO KEY")
            fired = f", {len(j['items_sc'])} item(s)" if j["items_sc"] else ", clean"
            same = ("SolidCraft only: it fired on the .sc build, the twin has no design file" if c.id in SC_ONLY else
                    "yes" if j["same"] else "NO: " + "; ".join(j["items_sc"][:1] + j["items_b3d"][:1])[:120])
            lines.append(f"| `{c.id}` | {c.what} | {name} | {ran}{fired} | {same} |")
    return "\n".join(lines)


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    opt = lambda k, d=None: next((sys.argv[i + 1] for i, x in enumerate(sys.argv) if x == f"--{k}" and i + 1 < len(sys.argv)), d)
    a = [x for x in a if x != opt("only")]
    if a and a[0] == "run":
        r = run(a[1], only=(opt("only") or "").split(",") if opt("only") else None, quick="--quick" in sys.argv)
        print(matrix(r))
    elif a and a[0] == "show":
        res = json.loads(Path(a[1]).read_text())
        for name, row in res["designs"].items():               # judged afresh from the stored builds
            if "sc" in row and "b3d" in row and name in DESIGNS:
                row["judge"] = judge(name, row["sc"], row["b3d"])
        Path(a[1]).write_text(json.dumps(res, indent=1, default=str))
        print(matrix(res))
        print()
        print(declarations_matrix())
    elif a and a[0] == "write":
        print(write(a[1], a[2], "b3d" if "--b3d" in sys.argv else "sc"))
    else:
        print(__doc__)
        sys.exit(2)
