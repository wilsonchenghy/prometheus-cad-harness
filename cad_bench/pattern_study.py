"""
Pocket-pattern study: load-path (topology-optimised) vs uniform isogrid vs rectangular windows in the side walls of
a closed forearm box, at equal wall mass, under the loads a rotating arm actually sees.

    python cad_bench/pattern_study.py [out.json]

Box (mm): AK60 end plate at x 0..5 (clamped on its back face), floor and top plates, two 3 mm side walls
(x 5..140, z -16..36, y +-30..33), a load block at the far end. Loads enter at the load block's centre as force +
moment of a gripper tip 180 mm further out: down (60 N), sideways (60 N, the arm rolled 90 deg), torsion (5 N m),
and a side knock (100 N at the fingertip, 30 mm above the axis). Each wall keeps the same solid fraction.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))

from build123d import Box, Face, Kind, Location, Plane, Polygon, Pos, extrude, offset  # noqa: E402

L, H, T = 135.0, 52.0, 3.0            # side wall (u along x from 5, v along z from -16)
X0, Z0 = 5.0, -16.0
BORDER, R = 4.0, 3.0                  # solid border round each wall, pocket corner radius (end mill)
TARGET = 0.65                         # wall solid fraction for every pattern


def _rounded(poly_pts, inset: float):
    """Pocket face: the polygon shrunk by `inset` with R corners (shrink by inset+R, grow by R)."""
    f = Face(Polygon(*poly_pts, align=None).wire())
    try:
        f = offset(f, -(inset + R), kind=Kind.INTERSECTION)
        f = offset(f, R, kind=Kind.ARC)
    except Exception:
        return None
    return f if f.area > 4.0 else None


def pockets_rect(w):
    nx, ny = 5, 2
    cw, ch = (L - 2 * BORDER - (nx - 1) * w) / nx, (H - 2 * BORDER - (ny - 1) * w) / ny
    out = []
    for i in range(nx):
        for j in range(ny):
            u0, v0 = BORDER + i * (cw + w), BORDER + j * (ch + w)
            f = _rounded([(u0, v0), (u0 + cw, v0), (u0 + cw, v0 + ch), (u0, v0 + ch)], 0.0)
            if f:
                out.append(f)
    return out


def pockets_isogrid(w):
    """Uniform triangle grid (alternating up/down, equal cells), ribs w wide. At this wall height (44 mm clear) two
    rows give 25 mm cells whose R3 end-mill corners leave the wall 74 % solid at a 2 mm rib, so one row: a uniform
    Warren truss."""
    rows = 1
    h = (H - 2 * BORDER) / rows
    a = 2 * h / math.sqrt(3)
    out = []
    for row in range(rows):
        v0 = BORDER + row * h
        k = 0
        u = BORDER - a / 2
        while u < L:
            up = (k + row) % 2 == 0
            tri = ([(u, v0), (u + a, v0), (u + a / 2, v0 + h)] if up else
                   [(u, v0 + h), (u + a, v0 + h), (u + a / 2, v0)])
            tri = [(min(max(p[0], BORDER), L - BORDER), p[1]) for p in tri]
            f = _rounded(tri, w / 2)
            if f:
                out.append(f)
            u += a / 2
            k += 1
    return out


def wall_from_pockets(pockets):
    w = Pos(L / 2, H / 2, T / 2) * Box(L, H, T)
    for f in pockets:
        w = w - extrude(f, T + 2).moved(Pos(0, 0, -1))
    return w


def wall_topopt():
    from pcad import topopt_plate
    part = topopt_plate(L, H, T, supports=[(1.5, v, 2.5) for v in (6, 18, 30, 42, 48)],
                        loads=[(L - 3, v, 0.0, -10.0, 3.0) for v in (8, 26, 44)],
                        volfrac=TARGET, nelx=135, iters=60, curve="spline", min_feature=4.0, edge_r=0)
    return part & (Pos(L / 2, H / 2, T / 2) * Box(L - 0.3, H - 0.6, T))


def tune(maker, lo=2.0, hi=14.0):
    """Rib width giving the target solid fraction."""
    full = L * H * T
    best = None
    for _ in range(14):
        mid = (lo + hi) / 2
        w = wall_from_pockets(maker(mid))
        frac = w.volume / full
        best = (mid, w, frac)
        if frac < TARGET:
            lo = mid
        else:
            hi = mid
    return best


def box_with(wall):
    end = Pos(2.5, 0, 12) * Box(5, 76, 64)
    floor = Pos(72.5, 0, -18) * Box(135, 66, 4)
    top = Pos(72.5, 0, 38) * Box(135, 66, 4)
    block = Pos(137.5, 0, 10) * Box(5, 66, 60)
    body = end + floor + top + block
    for sy in (1, -1):
        # plate XY -> world: u -> x, v -> z, thickness -> y
        o = (X0, 33.0 if sy > 0 else -30.0, Z0)
        placed = Location(Plane(origin=o, x_dir=(1, 0, 0), z_dir=(0, -1, 0))) * wall
        body = body + placed
    return body


CASES = {
    "down (60 N)": {"force": [0, 0, -60.0], "moment": [0, 60.0 * 0.18, 0]},
    "sideways (60 N)": {"force": [0, 60.0, 0], "moment": [0, 0, 60.0 * 0.18]},
    "torsion (5 N m)": {"force": [0, 0, 0], "moment": [5.0, 0, 0]},
    "side knock (100 N at tip)": {"force": [0, 100.0, 0], "moment": [-100.0 * 0.03, 0, 100.0 * 0.18]},
}


def main():
    from structure import solve_case
    out = {}
    walls = {}
    w_iso, wall_iso, f_iso = tune(pockets_isogrid)
    w_rect, wall_rect, f_rect = tune(pockets_rect)
    walls["uniform triangles (Warren)"] = (wall_iso, f"rib {w_iso:.1f} mm")
    walls["rectangular windows"] = (wall_rect, f"rib {w_rect:.1f} mm")
    walls["load-path (topology opt.)"] = (wall_topopt(), "SIMP, down load")
    for name, (wall, note) in walls.items():
        box = box_with(wall)
        g = box.volume * 2.70 / 1000
        row = {"note": note, "wall_fraction": round(wall.volume / (L * H * T), 3), "mass_g": round(g, 1), "cases": {}}
        for cname, ld in CASES.items():
            r = solve_case(box, {"material": "6061-T6", "fixed": [{"box": [[-0.01, -40, -30], [0.01, 40, 50]]}],
                                 "loads": [{"at": [137.5, 0, 10], "r": 20, **ld}], "safety": 2}, pitch=1.2)
            row["cases"][cname] = {"defl_mm": r["deflection_mm"], "peak_MPa": r["vm_peak_MPa"]}
            print(name, cname, r["deflection_mm"], r["vm_peak_MPa"], flush=True)
        out[name] = row
    Path(sys.argv[1] if len(sys.argv) > 1 else "pattern_study.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
