"""
First-order heat check for electronics packaged in a design (a lumped estimate, roughly +-30 %: no airflow simulation).

    THERMAL = {
      "ambient_c": 35,                       # the hottest air the thing works in (default 35)
      "zones": [{"name": "electronics bay",
                 "walls": ["body", "lid"],     # the parts that enclose the zone
                 "vent_mm2": 600,              # open vent area, split between low and high openings (natural draught)
                 "fan_cfm": 6}],               # forced air through the zone (default: the catalogue fans inside it)
      "heat_w": {"motor_driver": 3.0},       # heat from parts that are not catalogue boards
    }

Each board (boards.py) or listed part sits in the zone whose walls' bounding box holds its centre, or in open air.
Zone air rise: Q = UA * dT + rho * cp * V(dT) * dT, where
  - U = 2.2 W/m2K: still air inside and outside a thin plastic wall, through the walls' outer area;
  - V is the natural-draught flow through the vents, Cd 0.6, half the vent area low and half high, over the zone
    height (V = Cd * A_eff * sqrt(2 g H dT / T)), plus half a fan's free-air rating (an assumed system curve).
Each part then runs at T_air + heat_w * theta, with theta (K/W) for its cooling from the catalogue, against its
throttle or rating temperature (a part rated for the air around it, like most sensors, has theta 0). It fails when its
rise over ambient, taken 30 % worse, passes the limit.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional

U_WALL = 2.2           # W/m2K
CD = 0.6
FAN_DERATE = 0.5
UNCERTAINTY = 0.3      # the estimate is +-30 %: a part fails when its rise over ambient, 30 % worse, passes its limit
# heat deflection temperatures (C, 0.45 MPa, typical datasheet values) of wall materials
HDT = [("pla", 55), ("petg", 70), ("abs", 90), ("asa", 95), ("pa12", 95), ("nylon", 95), ("pa6", 95), ("pc", 130),
       ("tpu", 60), ("resin", 50), ("aluminium", 300), ("aluminum", 300), ("steel", 400), ("carbon", 120)]
RHO_CP = 1.16 * 1007.0  # J/m3K at ~35 C


def _air_rise(q: float, ua: float, vent_m2: float, height_m: float, fan_m3s: float, t_amb: float) -> float:
    if q <= 0:
        return 0.0
    a_eff = (vent_m2 / 2) / math.sqrt(2) if vent_m2 > 0 else 0.0

    def balance(dt):
        v = fan_m3s + (CD * a_eff * math.sqrt(2 * 9.81 * max(height_m, 0.01) * dt / (t_amb + 273.15)) if a_eff else 0)
        return ua * dt + RHO_CP * v * dt - q

    lo, hi = 0.0, 1.0
    while balance(hi) < 0 and hi < 1e4:
        hi *= 2
    for _ in range(60):
        mid = (lo + hi) / 2
        if balance(mid) < 0:
            lo = mid
        else:
            hi = mid
    return hi


def _bbox_union(shapes):
    bbs = [s.bounding_box() for s in shapes]
    return ([min(b.min.X for b in bbs), min(b.min.Y for b in bbs), min(b.min.Z for b in bbs)],
            [max(b.max.X for b in bbs), max(b.max.Y for b in bbs), max(b.max.Z for b in bbs)])


def _hdt(material: str) -> Optional[float]:
    m = str(material or "").lower()
    for k, t in HDT:
        if k in m:
            return float(t)
    return None


def thermal_report(parts, decl: Optional[Dict], boards_decl: Optional[Dict] = None,
                   materials: Optional[Dict] = None) -> Optional[Dict]:
    from boards import find_boards, info
    decl = decl if isinstance(decl, dict) else {}
    boards_decl = boards_decl if isinstance(boards_decl, dict) else {}
    shapes = dict(parts)
    found = find_boards(parts)
    t_amb = float(decl.get("ambient_c", 35.0))
    loads = {}                                    # name -> {"q", "theta", "t_max", "fan_m3s"}
    for n, f in found.items():
        c = info(f["model"])
        q = float((boards_decl.get(n) or {}).get("heat_w", c.get("heat_w", 0.0)))
        loads[n] = {"q": q, "theta": float((c.get("theta") or {}).get(f["cooling"], 0.0)),
                    "t_max": float(c.get("t_max_c", 85)), "model": f["model"], "cooling": f["cooling"],
                    "fan_m3s": float(c.get("cfm", 0.0)) * 0.000471947 * FAN_DERATE}
    for n, q in (decl.get("heat_w") or {}).items():
        if n in shapes and n not in loads:
            loads[n] = {"q": float(q), "theta": 0.0, "t_max": None, "model": None, "cooling": None, "fan_m3s": 0.0}
    if not loads:
        return None
    zones_out, problems, notes = [], [], []
    zone_of = {}
    for z in decl.get("zones") or []:
        walls = [shapes[w] for w in z.get("walls") or [] if w in shapes]
        if not walls:
            problems.append(f"THERMAL zone '{z.get('name')}': none of its walls {z.get('walls')} is a part.")
            continue
        lo, hi = _bbox_union(walls)
        inside = []
        for n in loads:
            b = shapes[n].bounding_box()
            cx, cy, cz = b.center().X, b.center().Y, b.center().Z
            if lo[0] <= cx <= hi[0] and lo[1] <= cy <= hi[1] and lo[2] <= cz <= hi[2] and n not in zone_of:
                inside.append(n)
                zone_of[n] = z.get("name")
        area_m2 = sum(float(w.area) for w in walls) / 2 / 1e6        # a thin wall's outer face is half its area
        q = sum(loads[n]["q"] for n in inside)
        fan = float(z["fan_cfm"]) * 0.000471947 * FAN_DERATE if "fan_cfm" in z else sum(loads[n]["fan_m3s"] for n in inside)
        vent = float(z.get("vent_mm2", 0.0)) / 1e6
        if vent > 0:                                   # the declared vents must exist: openings cut in the walls
            try:
                from feature_audit import _cut_features, _screw_holes
                cut = 0.0
                for k, w in enumerate(walls):
                    for c in _cut_features(w):
                        try:                           # an opening another wall closes (the box top under its lid)
                            if any(o.distance_to(c["plug"]) < 0.5 for i, o in enumerate(walls) if i != k):
                                continue
                        except Exception:
                            pass
                        a, b_ = sorted(c["size"])[-2:]
                        cut += a * b_
                    for _o, _d, dia, _t0, _t1 in _screw_holes(w, 8.0, 200.0):
                        cut += math.pi * dia * dia / 4
                if vent * 1e6 > 1.25 * cut:
                    problems.append(f"THERMAL zone '{z.get('name')}' declares {vent * 1e6:.0f} mm2 of vents but its walls "
                                    f"have about {cut:.0f} mm2 of openings: cut them or declare what is there.")
            except Exception as e:
                notes.append(f"vent check skipped: {e}")
        dt = _air_rise(q, U_WALL * area_m2, vent, (hi[2] - lo[2]) / 1000.0, fan, t_amb)
        zr = {"name": z.get("name"), "parts": inside, "heat_w": round(q, 2), "wall_area_cm2": round(area_m2 * 1e4),
              "vent_mm2": round(vent * 1e6), "fan_cfm_eff": round(fan / 0.000471947, 2), "air_c": round(t_amb + dt, 1),
              "sealed": vent == 0 and fan == 0}
        zones_out.append(zr)
        for w in z.get("walls") or []:
            h = _hdt((materials or {}).get(w, ""))
            if h is not None and t_amb + dt > h - 5:
                problems.append(f"Heat: the air in '{z.get('name')}' reaches ~{t_amb + dt:.0f} C, at or over what wall "
                                f"'{w}' ({(materials or {}).get(w)}) takes before it softens (~{h:g} C): ventilate the zone "
                                f"or use a hotter plastic (ASA, PA12, PC).")
        for n in inside:
            loads[n]["air"] = t_amb + dt
    rows = []
    for n, L in loads.items():
        air = L.get("air", t_amb)
        t = air + L["q"] * L["theta"]
        r = {"part": n, "zone": zone_of.get(n, "open air"), "heat_w": L["q"], "cooling": L["cooling"],
             "air_c": round(air, 1), "temp_c": round(t, 1), "limit_c": L["t_max"]}
        rows.append(r)
        t_hi = t + UNCERTAINTY * (t - t_amb)
        r["temp_hi_c"] = round(t_hi, 1)
        if L["t_max"] is not None and t_hi > L["t_max"]:
            fix = ("a heatsink or fan on it" if L["cooling"] in ("bare", None) else
                   "a bigger fan" if L["cooling"] == "fan" else "a fan on its heatsink")
            more = (" and vents or a fan through the zone" if r["zone"] != "open air" and air - t_amb > 5 else "")
            problems.append(f"Heat: '{n}' reaches ~{t:.0f} C ({L['q']:g} W, air around it {air:.0f} C in "
                            f"{r['zone']}, {t_amb:g} C ambient) against its {L['t_max']:g} C limit (needs "
                            f"the rise 30 % worse to pass too: ~{t_hi:.0f} C): add {fix}{more}.")
    for z in zones_out:
        if z["sealed"] and z["heat_w"] > 1.0:
            notes.append(f"Heat: zone '{z['name']}' is sealed: {z['heat_w']:g} W leaves only through its walls "
                         f"(air {z['air_c']:g} C).")
    return {"ambient_c": t_amb, "zones": zones_out, "parts": rows, "problems": problems, "notes": notes,
            "model": "first-order lumped estimate (+-30 %)"}
