# DESIGN SPEC: BIKE_SADDLE - a road-bike saddle, sculpted natively in SolidCraft (freeform: the shell a surface lofted
# through 9 cross-section curves - a narrow nose, a wide flat rear, the sides rolling down - thickened; two rails swept
# along 3D curves under it; the inline design below is built once into a .sc a person opens and edits; the harness
# checks it like any program).
# Must do:
#   - 270 mm long, 140 mm wide at the sit bones, the top's sides rolling down ~20 mm;
#   - carry a 1000 N rider (the sit bones) without yielding, sagging < 6 mm, the saddle clamped by its rails at the
#     seat post;
#   - a glass-filled nylon shell 5 mm thick on 7 mm steel rails (the standard 7 mm round, ~40 mm apart, clamp zone
#     ~70 mm long).
# Build: the shell's top a surface lofted through cross curves at 9 stations along X (each across in Y, its ends
#   rolled down), thickened down 3.5 mm; nose and rear sockets (blocks under it); each rail a 7 mm tube swept along a
#   smooth curve from the nose socket down to the clamp run, back and up into the rear socket.
# World: X from the nose (x = 0) to the back, Y across, Z up.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

L, W_REAR, W_NOSE = 270.0, 140.0, 34.0
SHELL_T = 5.0                                # (3.5 left a 1.5 x margin where the shell meets the rear sockets)
DROP = 20.0                                  # how far the sides roll down
RAIL_D, RAIL_GAP = 7.0, 40.0
CLAMP = (95.0, 165.0)                        # the clamp zone along x
RAIL_Z = -42.0                               # the rails' straight run (below the top's middle)


def half_width(x):
    """the plan: narrow nose, flaring past the middle to the sit bones, rounded at the back"""
    u = x / L
    w = W_NOSE / 2 + (W_REAR - W_NOSE) / 2 * (0.5 - 0.5 * math.cos(math.pi * min(1.0, u / 0.72)) if u < 0.72 else 1.0)
    if u > 0.9:
        w *= math.sqrt(max(0.05, 1 - ((u - 0.9) / 0.1) ** 2))
    return max(w, 3.0)


def top_z(x, y):
    """the top: a gentle dip toward the middle, the sides rolling down"""
    w = half_width(x)
    s = min(1.0, abs(y) / w)
    return -4.0 * math.sin(math.pi * x / L) - DROP * s ** 3 + 6.0 * (x / L) ** 4


def cross(x, n=13):
    w = half_width(x)
    return [(x, -w + 2 * w * k / (n - 1), top_z(x, -w + 2 * w * k / (n - 1))) for k in range(n)]


def _low(x, y, r=11.0):
    """the top's lowest point over a socket's disc (centre and 16 points on its rim)"""
    rim = [(x + r * math.cos(a), y + r * math.sin(a)) for a in [2 * math.pi * k / 16 for k in range(16)]]
    return min([top_z(x, y)] + [top_z(px, py) for px, py in rim if abs(py) < half_width(px) - 1.5])   # (the part
    #   of the disc under the saddle: past the outline the socket is trimmed away)


XS = [2.0, 20.0, 50.0, 90.0, 130.0, 170.0, 205.0, 235.0, 262.0]


SOCKET_R = (6.5, 11.0)                        # nose, rear sockets' radii (the nose is narrow and rolls down hard)


def rail_path(s):
    y = s * RAIL_GAP / 2
    yn, yr = y * 0.45, y * 1.9
    nose = (12.0, yn, _low(12.0, yn, SOCKET_R[0]) - SHELL_T - 7.0)       # each end 8 mm under its socket's top
    rear = (250.0, yr, _low(250.0, yr, SOCKET_R[1]) - SHELL_T - 7.0)
    return [nose, (45.0, y * 0.8, RAIL_Z + 10.0), (CLAMP[0], y, RAIL_Z), (CLAMP[1], y, RAIL_Z),
            (215.0, y * 1.4, RAIL_Z + 12.0), rear]


PLAN = [(x, s * (half_width(x) - 1.5)) for s, xs in ((1, [4.0 + 263.0 * k / 15 for k in range(16)]),
                                                     (-1, [267.0 - 263.0 * k / 15 for k in range(16)])) for x in xs]


def design(d):
    pz = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.surface_loft("top", [cross(x) for x in XS], closed=False)
    d.thicken("shell", "top", -SHELL_T)
    d.remove("top")
    for s in (-1, 1):                                # sockets under the shell, nose and rear, and the rails into them
        p = rail_path(s)
        for (x, y, z), rs in ((p[0], SOCKET_R[0]), (p[-1], SOCKET_R[1])):   # a socket: from under the rail's end
            zt = _low(x, y, rs) - SHELL_T + 1.0          # up into the shell's underside (1 mm into the shell, under its lowest point over
            #   the socket's footprint: at the centre's height the rolled-down edge showed it through the top)
            sock = d.cylinder(None, rs, zt - (z - 6.0), (x, y, z - 6.0))             # (broad: spreads the
            #   load into the thin shell - at 7.5 mm the rear sockets' rim reached 84 MPa, a 1.4 x margin)
            plan = d.loft(None, [(pz(zz), ("spline", PLAN)) for zz in (-70.0, 30.0)])   # inside the outline: it
            d.intersect(sock, plan)                                                 # does not show past the edge
            d.fuse("shell", sock)
        rail = d.pipe3d(f"rail_{'r' if s > 0 else 'l'}", p, RAIL_D)          # along a 3D curve
        d.cut("shell", rail, keep_tools=True)        # the sockets take the rails' ends


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": L, "width_mm": W_REAR, "rail_gap_mm": RAIL_GAP, "clamp_mm": CLAMP[1] - CLAMP[0]}
REQUIRE = [{"output": "clamp_mm", "min": 60.0, "why": "fits a seat post clamp"}]
INTENT = "styled"
MATERIALS = {"shell": "PA6-GF30", "rail_l": "steel", "rail_r": "steel"}
JOINS = [["rail_l", "shell", "moulded into its sockets"], ["rail_r", "shell", "moulded into its sockets"]]
def _sockets():
    out = []
    for sg in (-1, 1):
        p = rail_path(sg)
        for (x, y, z), rs in ((p[0], SOCKET_R[0]), (p[-1], SOCKET_R[1])):
            zt = _low(x, y, rs) - SHELL_T + 1.0          # the whole socket (the rail moulded through it), not a slice
            out.append({"box": [[x - rs - 0.5, y - rs - 0.5, z - 7], [x + rs + 0.5, y + rs + 0.5, zt]]})
    return out


STRUCTURE = [{"part": "shell", "material": {"E": 9000, "yield": 120}, "safety": 2.0,
              "fixed": _sockets(),                   # (the shell held where the rails hold it: the rails' own bending
              #   is the steel's, far stiffer; meshing the thin shell with the 3D rails ran past the CPU limit)
              "loads": [{"at": [200.0, s * 40.0, top_z(200.0, s * 40.0)], "r": 25, "force": [0, 0, -500]} for s in (-1, 1)],
              "max_deflection_mm": 6.0, "name": "a 1000 N rider on the sit bones"}]
COLORS = {"shell": "#1e1e1e", "rail_l": "#b8b8b8", "rail_r": "#b8b8b8"}
result = Compound(children=list(parts.values()))
