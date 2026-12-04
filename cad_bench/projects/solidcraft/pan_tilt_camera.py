# DESIGN SPEC: PAN_TILT_CAMERA - a desk pan-tilt head for a Raspberry Pi Camera Module 2 on two SG90 micro servos,
# designed natively in SolidCraft (the geometry is the inline design below, built once into a .sc a person opens and
# edits; the harness checks it like any program).
# Must do:
#   - pan the camera +-90 deg and tilt it -45 .. +60 deg without anything hitting, at every combination;
#   - hold the camera steady: the tilt servo's stall torque at least 2 x what the camera and bracket need;
#   - stand on a desk without tipping when the head is tilted fully forward;
#   - take the Pi camera on its four M2 holes, its ribbon free to leave the back.
# Build: PETG base plate (4 mm, rounded, 4 x M3 holes to screw it down) with the pan servo's holder fused on;
#   a turntable on the pan horn carrying the tilt servo's holder; a U bracket on the tilt horn (idler pivot under the
#   holder) with the camera plate across its bight, the camera on 3 mm standoffs.
# World: Z up, the pan axis on Z, the tilt axis along Y; the camera looks along +Z at TILT 0, toward +X tilting.

from build123d import *
from pcad import *
from boards import board
import scdesign
import scraft

PAN = 0.0                                 # deg, the MOTION inputs (and the design's parameters of the same names)
TILT = 0.0
BASE_L, BASE_W, BASE_T, BASE_R = 70.0, 60.0, 4.0, 8.0
ZP = BASE_T - SG90_HOLDER_Z0              # pan servo's horn axis height: its holder's bottom plate on the base (33.5)
TT_Z0 = ZP + SG90["shaft_top"]            # turntable underside on the pan horn (36.7)
TT_T = 3.0
TT = (36.0, 46.0, 6.0)                    # turntable plate: x, y, corner radius (it carries the tilt holder)
TT_Y = -10.0                              # its centre y (the tilt holder sits toward -Y)
ZT = TT_Z0 + TT_T - SG90_HOLDER_FACE      # tilt axis height: the tilt holder's end wall on the turntable (63.5)
REACH = 20.0                              # tilt U bracket's reach: past the holder's 15.2 mm swept radius
PLATE = (30.0, 30.0, 2.5)                 # camera plate (servo-frame y, z, thickness)
STANDOFF = 3.0                            # camera standoffs: clear of its FPC connector on the back (2.5 deep)

P = joint_frame((0, 0, ZP), (0, 0, 1), (-1, 0, 0))            # pan servo: horn up, case toward -X
T0 = joint_frame((0, 0, ZT), (0, 1, 0), (0, 0, -1))           # tilt servo: axis along +Y, case down to the turntable
PX = REACH + SG90_ARM_T                                        # camera plate's back face (tilt servo frame x)
CAM_LOC = Location(Plane(origin=(PX + PLATE[2] + STANDOFF, -12.5, SG90_MID_Z - 23.86 / 2), x_dir=(0, 1, 0),
                         z_dir=(1, 0, 0)))                     # the board's lens along the servo frame's +X


def design(d):
    d.param("PAN", "0 deg", comment="pan angle (MOTION)")
    d.param("TILT", "0 deg", comment="tilt angle (MOTION)")
    # base + the pan servo's holder
    base = d.rounded_rect("base", BASE_L, BASE_W, BASE_R, BASE_T, center=(-8.0, 0.0))
    d.fuse(base, d.shape(None, P * sg90_holder(lead_side=1), probe=False))
    d.cut(base, *[d.cylinder(None, 1.7, BASE_T + 2, (x, y, -1.0)) for x in (-35.0, 19.0) for y in (-22.0, 22.0)])
    d.shape("servo_pan", P * sg90(horn=True))
    # turntable on the pan horn + the tilt servo's holder (all turn with PAN)
    tt = d.rounded_rect("turntable", TT[0], TT[1], TT[2], TT_T, center=(0.0, TT_Y), z0=TT_Z0)
    d.cut(tt, d.cylinder(None, 2.6, TT_T + 2, (0, 0, TT_Z0 - 1)))                       # over the pan horn screw
    d.cut(tt, *[d.cylinder(None, 0.8, TT_T + 2, (r, 0, TT_Z0 - 1)) for r in (8.0, 12.0)])  # 2 x M2 into the horn
    d.fuse(tt, d.shape(None, T0 * sg90_holder(lead_side=-1), probe=False))
    d.shape("servo_tilt", T0 * sg90(horn=True))
    # the tilt U bracket and the camera plate across its bight, built at TILT 0 in the tilt servo's frame
    br = d.shape("u_bracket", T0 * sg90_u_bracket(reach=REACH), probe=False)
    plate_b = T0 * Pos(PX + PLATE[2] / 2, 0, SG90_MID_Z) * Box(PLATE[2], PLATE[0], PLATE[1])
    plate = d.shape("tilt_bracket", plate_b, probe=False)        # (named once: the join below keeps the name)
    stand = [d.shape(None, T0 * CAM_LOC * Pos(hx, hy, -STANDOFF) * Cylinder(2.3, STANDOFF, align=(Align.CENTER, Align.CENTER, Align.MIN)), probe=False)
             for hx, hy in ((2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5))]
    d.fuse(plate, br, *stand)
    d.cut("tilt_bracket", *[d.shape(None, T0 * CAM_LOC * Pos(hx, hy, -STANDOFF - PLATE[2] - 1) * Cylinder(0.8, STANDOFF + PLATE[2] + 2, align=(Align.CENTER, Align.CENTER, Align.MIN)), probe=False)
                            for hx, hy in ((2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5))])   # M2 pilots
    d.shape("camera", T0 * CAM_LOC * board("picam_v2"))
    # pose: the tilt (about the tilt axis at the zero pose), then the pan (about Z), child first
    d.move(["tilt_bracket", "camera"], axis=(0, 1, 0), angle="TILT", origin=(0, 0, ZT))
    d.move(["turntable", "servo_tilt", "tilt_bracket", "camera"], axis=(0, 0, 1), angle="PAN", origin=(0, 0, 0))


SC = scdesign.build_once(design)
parts = scraft.parts(SC, PAN=f"{float(PAN)} deg", TILT=f"{float(TILT)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
CAM_G, BRACKET_G = 3.0, 6.0
_cam = (Rot(0, 0, PAN) * Pos(0, 0, ZT) * Rot(0, TILT, 0) * Pos(0, 0, PX + PLATE[2] + STANDOFF + 3.0)).position
TILT_LEVER_MM = (PX + PLATE[2] + STANDOFF + 3.0)                    # camera centre from the tilt axis (worst: level)
TILT_NEED_NM = round((CAM_G + BRACKET_G) * 9.81e-3 * TILT_LEVER_MM / 1000.0, 4)
OUTPUTS = {"pan_deg": PAN, "tilt_deg": TILT, "camera_z_mm": round(_cam.Z, 1), "tilt_need_Nm": TILT_NEED_NM}
REQUIRE = [{"output": "tilt_need_Nm", "max": SG90["stall_Nm"] / 2, "why": "the tilt servo holds the camera with 2 x margin"}]
MOTION = [{"param": "PAN", "range": [-90.0, 90.0], "steps": 4, "unit": "deg"},
          {"param": "TILT", "range": [-45.0, 60.0], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": "pan", "part": "turntable", "axis": [[0, 0, ZP], [0, 0, 1]], "range": [-90, 90],
           "carry": ["servo_tilt", "tilt_bracket", "camera"]},
          {"name": "tilt", "part": "tilt_bracket", "axis": [[0, 0, ZT], [0, 1, 0]], "range": [-45, 60], "carry": ["camera"]}]
ACTUATORS = {"TILT": {"output": "tilt_deg", "model": "SG90", "stall_Nm": SG90["stall_Nm"], "speed_dps": SG90["speed_dps"],
                      "travel": [-90, 90], "load_Nm": TILT_NEED_NM, "rate_dps": 120, "safety": 2.0},
             "PAN": {"output": "pan_deg", "model": "SG90", "stall_Nm": SG90["stall_Nm"], "speed_dps": SG90["speed_dps"],
                     "travel": [-90, 90], "load_Nm": 0.01, "rate_dps": 120, "safety": 2.0}}
CHOICES = {"pan and tilt actuators": {"needs": f"hold a 3 g camera + 6 g bracket at {TILT_LEVER_MM:.0f} mm "
                                               f"({TILT_NEED_NM} N m) with 2 x margin, 180 deg travel, 5 V",
                                      "pick": "two SG90 / MG90S micro servos (0.176 N m stall, 4.8 V)",
                                      "over": "steppers: heavier and need drivers; continuous servos: no position hold"},
           "power": {"needs": "5 V, ~0.7 A peak for two micro servos", "pick": "the Pi's 5 V rail through a 1000 uF cap",
                     "over": "a separate 5 V BEC: one more part for this load"}}
SUPPORT = {"feet": ["base"], "margin": 3}
MASSES = {"servo_pan": 9.0, "servo_tilt": 9.0}
PURCHASED = ["servo_pan", "servo_tilt", "camera"]
MATERIALS = {"base": "PETG", "turntable": "PETG", "tilt_bracket": "PETG"}
JOINS = [["servo_pan", "base", "snap-fit (holder) + 2 x M2"], ["turntable", "servo_pan", "screwed (2 x M2 into the horn)"],
         ["servo_tilt", "turntable", "snap-fit (holder) + 2 x M2"], ["tilt_bracket", "servo_tilt", "screwed (2 x M2 into the horn + M3 pivot)"],
         ["camera", "tilt_bracket", "screwed (4 x M2 on standoffs)"]]
ROOT = "base"
COLORS = {"base": "#263238", "turntable": "#ff7043", "tilt_bracket": "#ff7043"}
result = Compound(children=list(parts.values()))
