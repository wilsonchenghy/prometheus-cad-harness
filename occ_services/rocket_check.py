"""ROCKET: the quick checks a rocket program gets with every build (the full 6-DOF flight is cad_bench/rocket/sim.py).

From the ROCKET declaration (see cad_bench/rocket/sim.py) and the build's own mass and CG:
- static margin (Barrowman, calibers) with the motors loaded and burnt out: an unguided rocket needs >= 1;
  a TVC rocket sits near neutral (it is flown by the gimbal; burnt out below -1 cal it flips in the coast), and
- gimbal authority: thrust x sin(range) x pivot-to-CG, against the aerodynamic upset at the climb's top speed and
  5 deg angle of attack (CN_alpha q A sin 5 x |CP - CG|); the gimbal should have 2x that, or a gust it cannot hold
  flips the rocket (the sim's Monte Carlo says how often);
- thrust-to-weight off the pad (average and peak) and the speed leaving the rail (a 1-D climb with drag);
- the motor's exhaust line: each motor's thrust axis at zero gimbal against the CG (an offset motor is a torque the
  gimbal has to hold all burn).
Positions are the CAD frame in mm (rocket axis +z, nose up).
"""

from __future__ import annotations

import math
import os
import sys
from typing import Dict, List

_HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.dirname(_HERE) not in sys.path:
    sys.path.insert(0, os.path.dirname(_HERE))

G = 9.81


def check(R: Dict, mass: Dict) -> Dict:
    from cad_bench.rocket.aero import Geometry, barrowman
    from cad_bench.rocket.motors import Motor
    import numpy as np
    out: Dict = {"problems": []}
    P: List[str] = out["problems"]
    m = float(mass.get("total_g", 0.0)) / 1000.0
    cg = np.asarray(mass.get("cg", [0, 0, 0]), float) / 1000.0
    if m <= 0:
        return out
    geo = Geometry.from_rocket(R)
    bw = barrowman(geo)
    cp = bw["cp_z"]
    motors = []
    for ms in R.get("motors", []):
        mo = Motor(ms.get("type", "F15"))
        noz = np.asarray(ms["nozzle"], float) / 1000.0
        ax = np.asarray(ms.get("axis", [0, 0, 1]), float)
        ax /= np.linalg.norm(ax)
        motors.append((mo, noz, ax, ms.get("role", "ascent")))
    asc = [x for x in motors if x[3] == "ascent"] or motors[:1]
    if not asc:
        P.append("ROCKET declares no motors")
        return out
    mo, noz, ax, _ = asc[0]
    burnt = sum(x[0].prop for x in motors if x[3] == "ascent") or mo.prop
    grain = noz + ax * mo.length / 2
    cg_b = (m * cg - burnt * grain) / (m - burnt)
    d = geo.d
    sm0 = (cg[2] - cp) / d
    sm1 = (cg_b[2] - cp) / d
    out.update(mass_kg=round(m, 3), cg_z_mm=round(cg[2] * 1000, 1), cp_z_mm=round(cp * 1000, 1),
               cna=round(bw["cna"], 2), margin_cal=round(sm0, 2), margin_burnout_cal=round(sm1, 2))
    gb = R.get("gimbal")
    # 1-D climb: rail exit, top speed
    rail = float((R.get("rail") or {}).get("length_m", 1.5))
    area = math.pi * d * d / 4
    cd = float(R.get("cd_thrust", 0.38))
    t, h, v, mm, vmax, v_rail = 0.0, 0.0, 0.0, m, 0.0, None
    dt = 0.002
    while t < mo.burn + 0.05:
        T = mo.thrust(t)
        a = (T - 0.5 * 1.225 * cd * area * v * v) / mm - G
        if h <= 0 and a < 0:
            a = 0.0
        v += a * dt
        h += v * dt
        mm -= mo.prop * T / mo.total * dt
        vmax = max(vmax, v)
        if v_rail is None and h >= rail:
            v_rail = v
        t += dt
    tw_avg = (mo.total / mo.burn) / (m * G)
    tw_peak = float(max(mo.f)) / (m * G)
    out.update(tw_avg=round(tw_avg, 2), tw_peak=round(tw_peak, 2), rail_exit_mps=round(v_rail or 0.0, 1),
               v_burnout_mps=round(vmax, 1))
    if tw_avg < 1.3:
        P.append(f"ROCKET: average thrust-to-weight off the pad is {tw_avg:.2f} ({mo.total / mo.burn:.1f} N for "
                 f"{m * 1000:.0f} g): it barely climbs; lighten it or fly a bigger motor (>= 1.5, 3+ for a fast rail exit)")
    if v_rail is not None and v_rail < 6.0 and not gb:
        P.append(f"ROCKET: it leaves the {rail:.1f} m rail at {v_rail:.1f} m/s: an unguided rocket needs ~10 m/s to "
                 f"weathercock safely; lengthen the rail or raise thrust-to-weight")
    if not gb:
        if sm0 < 1.0 or sm1 < 1.0:
            P.append(f"ROCKET: static margin {sm0:.2f} cal loaded / {sm1:.2f} burnt out: an unguided rocket needs >= 1 "
                     f"(CP {cp * 1000:.0f} mm, CG {cg[2] * 1000:.0f} mm): bigger or further-aft fins, or nose weight")
        return out
    # TVC: authority against the aero upset
    rng_ = math.radians(gb.get("range_deg", 5.0))
    piv = np.asarray(gb.get("pivot", [0, 0, 0]), float) / 1000.0
    lever = cg[2] - piv[2]
    auth = (mo.total / mo.burn) * math.sin(rng_) * lever
    q = 0.5 * 1.225 * vmax * vmax
    upset = bw["cna"] * q * area * math.sin(math.radians(5)) * abs(cp - cg[2])
    out.update(gimbal_authority_Nm=round(auth, 3), aero_upset_Nm=round(upset, 3),
               authority_ratio=round(auth / max(upset, 1e-9), 2))
    if lever <= 0.02:
        P.append(f"ROCKET: the gimbal pivot is {lever * 1000:.0f} mm below the CG: TVC needs the pivot well aft of the CG")
    if auth < 2.0 * upset:
        P.append(f"ROCKET: gimbal authority {auth:.2f} N m (average thrust x sin {math.degrees(rng_):.0f} deg x "
                 f"{lever * 1000:.0f} mm) is {auth / max(upset, 1e-9):.1f}x the aero upset at {vmax:.0f} m/s and 5 deg "
                 f"({upset:.2f} N m, CP {abs(cp - cg[2]) * 1000:.0f} mm {'ahead of' if cp > cg[2] else 'behind'} the CG); "
                 f"want >= 2x: move the CP toward the CG (fin size), widen the gimbal range or lengthen the lever")
    if sm1 < -1.0:
        P.append(f"ROCKET: burnt out, the static margin is {sm1:.1f} cal: once the thrust ends the gimbal has nothing "
                 f"to steer with and the rocket flips in the coast (the TVC rocket's 6-DOF sim, Dec 11: finless at "
                 f"-4.4 cal every flight tumbled at burnout, apogee ~80 m; fins to -0.03 cal held ~15 deg, 164 m): "
                 f"small aft fins to a near-neutral margin (-0.5 .. +1 cal)")
    if sm0 > 1.0:
        P.append(f"ROCKET: static margin {sm0:.1f} cal is passively stable for a TVC rocket: it weathercocks into the "
                 f"wind and the gimbal fights the fins. The gimbal flies it: drop the fins (finless, like BPS.space's "
                 f"TVC rockets) or shrink them to near-neutral (<= 1 cal)")
    for mo_, noz_, ax_, role in motors:                       # thrust lines against the CG
        r = cg - noz_
        miss = float(np.linalg.norm(np.cross(r, ax_)))
        if miss > 0.004:
            P.append(f"ROCKET: the {role} motor's thrust line misses the CG by {miss * 1000:.1f} mm: "
                     f"{mo_.total / mo_.burn * miss:.3f} N m the gimbal holds all burn; cant the motor through the CG")
    return out
