# DESIGN SPEC: PLANETARY_NEMA17 - a ~10:1 two-stage planetary gearbox that bolts onto a NEMA 17 stepper and stays
# inside the motor's own 42.3 mm square, as the compact bolt-on NEMA 17 gearboxes people buy do (the owner's review of
# an earlier 80 mm drum: a gearbox wider than its motor has lost its purpose). Overnight benchmark, Nov 20; the owner
# was asleep, so these are assumptions (agent_instructions step 00):
#   - builder: a 3D printer (PETG housings, PA12 nylon gears) and a cheap CNC service (the output carrier in 6061);
#   - motor: a 40 mm NEMA 17 (pcad.nema17: 42.3 mm square, 22 mm pilot boss, 5 mm D-shaft, M3 on a 31 mm square),
#     ~0.45 N m holding torque (ASSUMED, a common 1.7 A part);
#   - output rating: what printed gears carry inside 42 mm, not a number grown into: 1.8 N m at the output, from the
#     Lewis bending stress of the weakest tooth (the 12-tooth planets) with safety >= 1.5 on 25 MPa (printed nylon,
#     static, ASSUMED). The motor can push ~3.2 N m through 9.9:1 at ~85 % a stage, so limit the driver current
#     (~55 %) or accept that a stall can strip a tooth: said, not hidden.
# Requirements (REQUIRE below): housing inside the motor's 42.3 mm square; <= 45 mm from the motor face to the body's
#   top; ratio 9.5..10.5; gear bending safety >= 1.5 at the rated torque; output bearings <= 50 % of their static
#   rating under a 50 N side load at the shaft tip.
# Build:
#   - two equal stages, module 0.8, sun 21 / planet 12 / ring 45 (3 planets: (21 + 45) % 3 == 0), 1 + 45/21 = 3.143 a
#     stage, 9.88:1 overall; the ring teeth are cut into the square housings (no separate ring part);
#   - stage 1: the sun on the motor's D-shaft, the planets on 3 mm steel pins pressed into carrier 1, whose top is the
#     stage-2 sun (one printed part, floating: centred by its meshes, kept axially by the sun below and carrier 2);
#   - stage 2: planets on pins pressed into carrier 2 (6061, CNC), its 8 mm output shaft on two 688 bearings 8 mm
#     apart in the printed cap, a shaft collar on the top bearing's inner race holding it down;
#   - the housing stack (lower, upper, cap: the motor's outline, chamfered corners) clamped to the motor by four
#     M3 x 40 socket screws through the corners into the motor's own tapped holes.
# World: axis Z up the gearbox, the motor face at z = 0, the motor body below; mm.

import math
from build123d import *
from pcad import *

IN = 0.0                                   # deg: the input (motor shaft, sun 1) angle, the MOTION input

M, ZS, ZP, ZR, NP = 0.8, 21, 12, 45, 3     # module, sun / planet / ring teeth, planets
STAGE = 1.0 + ZR / ZS                      # 3.143
RATIO = STAGE ** 2                         # 9.88
ORBIT = M * (ZS + ZP) / 2                  # 13.2 mm
TIPC, BL = 0.35, 0.15                      # printed gears: deeper roots, backlash per gear
RIM = 1.8                                  # ring wall behind the tooth roots (the square's flats add to it)
W = 42.3                                   # the motor's square
RING_SHIFT = 180.0 / ZR                    # an even planet: the ring turned half a ring tooth (planet_angle)

B1, B2 = 7.0, 9.0                          # face widths: stage 1 carries a third of stage 2's torque
Z_FLOOR = 3.5                              # lower housing floor top
Z1 = 4.0                                   # stage-1 gears z 4 .. 11
C1_Z0, C1_Z1 = 11.5, 14.0                  # carrier 1 plate
Z2 = 14.5                                  # stage-2 gears z 14.5 .. 23.5
C2_Z0, C2_Z1 = 24.0, 27.0                  # carrier 2 plate
H_LO, H_UP = 14.0, 24.5                    # housing joints
BR1, BR2 = 28.0, 36.0                      # bearing bottoms (688: 8 x 16 x 5)
TOP = 42.0                                 # the body's top (cap)
SHAFT_TIP = 56.0
PLATE_R = ORBIT + 2.6                      # carrier plates: round the pin holes
CAV_R = 16.6                               # the cavity the carrier plates turn in (ring tip radius 17.2)
PIN_D = 3.0
BOLT_XY = [(sx * 15.5, sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]

c1 = IN / STAGE                            # carrier 1 (and sun 2) angle
c2 = c1 / STAGE                            # carrier 2: the output
along_z = lambda r, z0, z1: Pos(0, 0, z0) * Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def square(z0, z1):
    """the motor's outline (42.3 mm square, 4 mm corner chamfers), z0 .. z1"""
    b = Pos(0, 0, z0) * Box(W, W, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return chamfer(b.edges().filter_by(Axis.Z), 4.0)


def ring_air(z0, t):
    """the space inside a ring gear (its teeth's gaps and the tip circle), turned for the even planets"""
    full = Cylinder(ring_outer, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Pos(0, 0, z0) * Rot(0, 0, RING_SHIFT) * (full - ring_gear(M, ZR, t, rim_width=RIM, tip_clearance=TIPC,
                                                                       backlash=BL))


ring_outer = M * ZR / 2 + (1.0 + TIPC) * M + RIM             # 20.88: a 41.8 mm ring inside the 42.3 square
parts = {}

# ---- motor (bought): the body fixed, its shaft turns with IN -----------------------------------------------------------
parts["motor"] = nema17(length=40.0, shaft=False)
parts["motor_shaft"] = Rot(0, 0, IN) * nema17_shaft(shaft_len=11.0)

# ---- housings: printed PETG, the ring teeth cut into them ------------------------------------------------------------
lo = square(0.0, H_LO)
lo -= along_z(11.25, -0.1, 2.2)                                  # the motor's 22 mm pilot boss
lo -= along_z(3.2, 2.0, Z_FLOOR + 0.1)                           # the shaft
lo -= ring_air(Z_FLOOR, H_LO + 0.1 - Z_FLOOR)                    # ring 1 (z 3.5 .. 14): the teeth run out of the top,
lo -= along_z(CAV_R, C1_Z0 - 0.3, H_LO + 0.1)                    # so the carrier with its planets drops in; carrier 1
                                                                 # turns in the bore above the planets
up = square(H_LO, H_UP)
up -= ring_air(H_LO, C2_Z0 - 0.2 - H_LO)                         # ring 2 (z 14 .. 23.8)
up -= along_z(CAV_R, C2_Z0 - 0.2, H_UP + 0.1)
cap = square(H_UP, TOP)
cap -= along_z(CAV_R, H_UP - 0.1, C2_Z1 + 0.5)                   # carrier 2's plate
cap -= along_z(8.0, C2_Z1 + 0.5, BR1 + 5.0)                      # lower bearing seat (from below)
cap -= along_z(6.5, BR1 + 5.0, BR2)                              # the land between the bearings
cap -= along_z(8.0, BR2, TOP - 1.0)                              # upper bearing seat (from above)
cap -= along_z(6.5, TOP - 1.1, TOP + 0.1)                        # the lip over its outer race, the collar through it
for x, y in BOLT_XY:                                             # the four through-bolts, heads sunk in the cap
    lo -= Pos(x, y, 0) * along_z(1.7, -0.1, H_LO + 0.1)
    up -= Pos(x, y, 0) * along_z(1.7, H_LO - 0.1, H_UP + 0.1)
    cap -= Pos(x, y, 0) * along_z(1.7, H_UP - 0.1, TOP + 0.1)
    cap -= Pos(x, y, 0) * along_z(3.0, TOP - 3.0, TOP + 0.1)     # counterbore: M3 head 5.5 x 3
parts["housing_lower"], parts["housing_upper"], parts["cap"] = lo, up, cap

# ---- stage 1: sun on the motor shaft, planets on pins in carrier 1 ---------------------------------------------------
sun1 = Pos(0, 0, Z1 - 0.2) * spur_gear(M, ZS, B1 + 0.2, tip_clearance=TIPC, backlash=BL)
sun1 -= Pos(0, 0, Z1 - 1) * d_bore_cut(5.05, B1 + 3, flat_depth=0.5)      # the shaft's D-flat (on +X) drives it
parts["sun1"] = Rot(0, 0, IN) * sun1
planet = spur_gear(M, ZP, B1, bore=PIN_D + 0.2, tip_clearance=TIPC, backlash=BL)
planet2 = spur_gear(M, ZP, B2, bore=PIN_D + 0.2, tip_clearance=TIPC, backlash=BL)
car1 = along_z(PLATE_R, C1_Z0, C1_Z1)
car1 += (Pos(0, 0, C1_Z1) * spur_gear(M, ZS, Z2 + B2 + 0.1 - C1_Z1, tip_clearance=TIPC, backlash=BL))  # sun 2
for k in range(NP):
    psi = 360.0 * k / NP + c1
    at = Rot(0, 0, psi) * Pos(ORBIT, 0, 0)
    car1 -= Rot(0, 0, 360.0 * k / NP) * Pos(ORBIT, 0, 0) * along_z(PIN_D / 2, C1_Z0 - 0.1, C1_Z1 + 0.1)   # pin press fit
                                                                         # (in the carrier's own frame: it turns by c1)
    parts[f"pin1_{k}"] = at * along_z(PIN_D / 2, Z1, C1_Z1)
    parts[f"planet1_{k}"] = at * Pos(0, 0, Z1) * Rot(0, 0, planet_angle(ZS, ZP, psi, IN) - psi) * planet
parts["carrier1"] = Rot(0, 0, c1) * car1

# ---- stage 2: planets on pins in carrier 2 (6061), its shaft the output ------------------------------------------------
car2 = along_z(PLATE_R, C2_Z0, C2_Z1) + along_z(5.0, C2_Z1, BR1) + along_z(4.0, BR1, SHAFT_TIP)
car2 -= Pos(4.0 - 0.5 + 4.0, 0, (TOP + SHAFT_TIP) / 2) * Box(8.0, 10.0, SHAFT_TIP - TOP + 0.2)   # D-flat on the stub
for k in range(NP):
    psi = 360.0 * k / NP + c2
    at = Rot(0, 0, psi) * Pos(ORBIT, 0, 0)
    car2 -= Rot(0, 0, 360.0 * k / NP) * Pos(ORBIT, 0, 0) * along_z(PIN_D / 2, C2_Z0 - 0.1, C2_Z1 + 0.1)
    parts[f"pin2_{k}"] = at * along_z(PIN_D / 2, Z2, C2_Z1)
    parts[f"planet2_{k}"] = at * Pos(0, 0, Z2) * Rot(0, 0, planet_angle(ZS, ZP, psi, c1) - psi) * planet2
parts["carrier2"] = Rot(0, 0, c2) * edge_break(car2, 0.5, chamfer=True)

# ---- output bearings, collar, bolts ------------------------------------------------------------------------------------
BRG = ball_bearing("688", detailed=False)
parts["bearing_lo"] = Pos(0, 0, BR1) * BRG
parts["bearing_hi"] = Pos(0, 0, BR2) * BRG
parts["collar_hub"] = along_z(6.0, BR2 + 5.05, TOP + 5.0) - along_z(4.0, BR2, TOP + 6.0)   # set screw on the flat
for k, (x, y) in enumerate(BOLT_XY):
    parts[f"bolt_{k}"] = Pos(x, y, TOP - 3.0) * socket_head_screw("M3", 40, thread="pilot")

# ---- numbers ------------------------------------------------------------------------------------------------------------
T_RATED, ETA = 1.8, 0.85                                          # N m at the output; efficiency a stage (ASSUMED)
ALLOW = 25.0                                                      # MPa, printed PA12 static (ASSUMED)
t_sun2 = T_RATED / (STAGE * ETA)                                  # the stage-2 sun's torque
t_sun1 = t_sun2 / (STAGE * ETA)
stress = {"sun1": gear_bending_stress(M, ZS, B1, t_sun1, meshes=NP), "sun2": gear_bending_stress(M, ZS, B2, t_sun2, meshes=NP),
          # a planet's tooth force is the sun mesh's: its own torque is that force on its pitch radius
          "planet1": gear_bending_stress(M, ZP, B1, t_sun1 * ZP / ZS / NP), "planet2": gear_bending_stress(M, ZP, B2, t_sun2 * ZP / ZS / NP)}
GEAR_SAFETY = ALLOW / max(stress.values())
F_SIDE = 50.0                                                     # N at the shaft tip
C0_688 = 590.0                                                    # N static radial rating (ASSUMED, a typical 688)
r_hi = F_SIDE * (SHAFT_TIP - (BR2 + 2.5) + (BR2 - BR1)) / (BR2 - BR1)   # the upper bearing takes the lever
OUTPUTS = {"ratio": round(RATIO, 3), "carrier_deg": c2, "housing_max_mm": round(max(
               max(p.bounding_box().size.X, p.bounding_box().size.Y) for n, p in parts.items() if n in ("housing_lower", "housing_upper", "cap")), 2),
           "body_length_mm": TOP, "gear_safety": round(GEAR_SAFETY, 2), "rated_output_Nm": T_RATED,
           "bearing_load_ratio": round(r_hi / C0_688, 2)}
OUTPUT_UNITS = {"carrier_deg": "deg"}
REQUIRE = [{"output": "housing_max_mm", "max": 42.3, "why": "the gearbox stays inside the NEMA 17's own square"},
           {"output": "body_length_mm", "max": 45.0, "why": "compact: <= 45 mm from the motor face"},
           {"output": "ratio", "min": 9.5, "max": 10.5, "why": "about 10:1"},
           {"output": "gear_safety", "min": 1.5, "why": "the weakest printed tooth holds the rated 1.8 N m"},
           {"output": "bearing_load_ratio", "max": 0.5, "why": "a 50 N side load on the shaft tip"}]
MOTION = [{"param": "IN", "range": [0.0, 60.0], "steps": 3, "unit": "deg"}]
GEAR_PAIRS = [*[("sun1", f"planet1_{k}") for k in range(NP)], *[(f"planet1_{k}", "housing_lower") for k in range(NP)],
              *[("carrier1", f"planet2_{k}") for k in range(NP)], *[(f"planet2_{k}", "housing_upper") for k in range(NP)]]
DRIVE = [{"name": "input", "path": ["motor_shaft", "sun1"], "torque_Nm": round(t_sun1, 3)},
         {"name": "stage 1 out", "path": ["pin1_0", "carrier1"], "torque_Nm": round(t_sun2, 3)},
         {"name": "output", "path": ["pin2_0", "carrier2"], "torque_Nm": T_RATED}]
JOINS = [["motor_shaft", "motor", "the motor's own shaft on its bearings"], ["sun1", "motor_shaft", "press fit on the D-flat"],
         *[[f"planet1_{k}", f"pin1_{k}", "runs on a pin"] for k in range(NP)],
         *[[f"pin1_{k}", "carrier1", "press fit"] for k in range(NP)],
         *[[f"planet2_{k}", f"pin2_{k}", "runs on a pin"] for k in range(NP)],
         *[[f"pin2_{k}", "carrier2", "press fit"] for k in range(NP)],
         ["bearing_lo", "cap", "press fit"], ["bearing_hi", "cap", "press fit"],
         ["carrier2", "bearing_lo", "press fit (shaft in the inner race)"],
         ["collar_hub", "carrier2", "set screw on the shaft's flat"]]
BOLTS = [{"name": "gearbox to motor", "at": [[x, y, 0.0] for x, y in BOLT_XY], "axis": [0, 0, 1], "size": "M3",
          "grade": "8.8", "tapped_in": "6061-T6", "engagement_mm": 3.5, "force": [F_SIDE, 0, -5.0],
          "moment": [0.0, round(F_SIDE * SHAFT_TIP / 1000, 2), T_RATED], "safety": 2}]
STRUCTURE = [{"part": "carrier2", "material": "6061-T6", "fixed": [{"box": [[-5.1, -5.1, BR1], [5.1, 5.1, BR2 + 5]]}],
              "loads": [{"at": [ORBIT * math.cos(math.radians(120 * k)), ORBIT * math.sin(math.radians(120 * k)), C2_Z0 + 1.5],
                         "r": 2.0, "force": [round(-T_RATED / (NP * ORBIT / 1000) * math.sin(math.radians(120 * k)), 1),
                                             round(T_RATED / (NP * ORBIT / 1000) * math.cos(math.radians(120 * k)), 1), 0.0]}
                        for k in range(NP)], "safety": 2.0, "max_deflection_mm": 0.05}]
PURCHASED = ["motor", "motor_shaft", "bearing_lo", "bearing_hi", "collar_hub"] + [n for n in parts if n.startswith(("pin", "bolt_"))]
MATERIALS = {"housing_lower": "PETG", "housing_upper": "PETG", "cap": "PETG", "sun1": "PA12 nylon", "carrier1": "PA12 nylon",
             **{n: "PA12 nylon" for n in parts if n.startswith("planet")}, "carrier2": "aluminium 6061",
             **{n: "steel" for n in parts if n.startswith(("pin", "bolt_"))}, "collar_hub": "steel"}
PROCESS = {"carrier2": "cnc3"}
MASSES = {"motor": 280.0}                                         # a 40 mm NEMA 17 (ASSUMED)
CHOICES = {"motor": {"needs": "~0.4 N m in, held position without power drawn constantly, a common 31 mm flange",
                     "pick": "NEMA 17 stepper, 40 mm, 1.7 A, 5 mm D-shaft",
                     "over": "a BLDC with encoder (smoother, needs a FOC driver and costs 4x) or a 48 mm NEMA 17 (more torque, longer)"},
           "gearing": {"needs": "about 10:1, low backlash, printable",
                       "pick": "two equal planetary stages, module 0.8, sun 21 / planet 12 / ring 45 (9.88:1)",
                       "over": "one 10:1 stage (tiny sun, weak teeth) or a cycloid (lower backlash, harder to print)"},
           "power": {"needs": "12-24 V at 1.7 A per phase", "pick": "a 24 V supply through a TMC2209 driver",
                     "over": "12 V: torque falls off sooner at speed"}}
BOM = {"motor": ("NEMA 17 stepper, 40 mm, 1.7 A (any 42 x 42 x 40, 5 mm D-shaft)", "$12"),
       "motor_shaft": ("the stepper's own shaft (comes with the motor)", ""),
       "bearing_*": ("688-2RS ball bearing 8 x 16 x 5", "$1 each"), "collar_hub": ("8 mm shaft collar with set screw", "$1"),
       "pin*": ("3 x 10 mm steel dowel pin", "$0.10 each"), "bolt_*": ("M3 x 40 socket head cap screw", "$0.20 each")}
REFERENCES = {"housing_lower": {"like": "stock NEMA 17 planetary gearheads (42 mm square, bolted through the motor's corner holes)"},
              "carrier1": {"like": "printed two-stage planetary gearboxes with the stage-2 sun on the stage-1 carrier"}}
ASSEMBLY = ["motor", "motor_shaft", "housing_lower", "sun1", ["carrier1", *[f"pin1_{k}" for k in range(NP)],
            *[f"planet1_{k}" for k in range(NP)]], "housing_upper", ["carrier2", *[f"pin2_{k}" for k in range(NP)],
            *[f"planet2_{k}" for k in range(NP)]], ["cap", "bearing_lo", "bearing_hi"], "collar_hub",
            *[f"bolt_{k}" for k in range(4)]]
COLORS = {"housing_lower": "#2f3338", "housing_upper": "#2f3338", "cap": "#2f3338", "carrier2": "#b8bec6",
          "sun1": "#e8e3d8", "carrier1": "#e8e3d8", **{n: "#e8e3d8" for n in parts if n.startswith("planet")}}
for n in ("housing_lower", "housing_upper", "cap"):
    parts[n] = edge_break(parts[n], 0.6, chamfer=True)
result = Compound(children=list(parts.values()))
