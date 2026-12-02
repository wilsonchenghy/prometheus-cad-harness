"""
Free play / precision budget: how far an output can wander with every drive held still.

    PLAY = [{"param": "PITCH", "limit": 0.3, "unit": "deg",
             "sources": [
               {"name": "servo gears + deadband", "actuator": 0.6},          # at the actuator output (its own units):
                                                                              # divided by the measured drive ratio
               {"name": "ball links, 2 ends", "linear_mm": 0.10, "arm_mm": 22.0},   # slop along a link, at the arm
                                                                                    # that turns the output
               {"name": "pivot pins in bushings", "clearance_mm": 0.05, "span_mm": 38.0},   # radial play over the
                                                                                            # pin-to-pin span
               {"name": "anything else", "deg": 0.05}]}]                      # already in output units

The drive ratio (actuator units per output unit) comes from the ACTUATORS check, which measures it over the rebuilt
MOTION poses; the smallest ratio is the worst case. Worst case = the sum, typical = root-sum-square; the worst case must
stay under "limit". Linear sources are turned into output angle (deg) as atan(play / arm).

Cross-coupling the ACTUATORS check measures (another axis moving this output while its actuator is held) is added
as its own line, however small; "compensated": ["YAW"] says the controller mixes it out (it is a repeatable function
of the other axis, so firmware can cancel it, unlike play), and then it is listed but not counted.
"""

from __future__ import annotations

import math
from typing import Dict, List


def play_report(play: List[Dict], actuators: List[Dict]) -> List[Dict]:
    ratio = {a.get("param"): (a.get("ratio") or [None])[0] for a in actuators or [] if isinstance(a, dict)}
    drift = {a.get("param"): a.get("coupling_drift") or {} for a in actuators or [] if isinstance(a, dict)}
    out = []
    for p in play or []:
        prm = p.get("param")
        rows, probs = [], []
        for s in p.get("sources") or []:
            name = s.get("name", "?")
            if "actuator" in s:
                r = ratio.get(prm)
                if not r:
                    probs.append(f"'{name}': no measured drive ratio for {prm} (declare its ACTUATORS entry)")
                    continue
                v = float(s["actuator"]) / abs(r)
            elif "linear_mm" in s:
                v = math.degrees(math.atan2(float(s["linear_mm"]), float(s["arm_mm"])))
            elif "clearance_mm" in s:
                v = math.degrees(math.atan2(float(s["clearance_mm"]), float(s["span_mm"])))
            else:
                v = float(s.get("deg", s.get("value", 0.0)))
            rows.append({"name": name, "value": round(v, 4)})
        comp = set(p.get("compensated") or [])            # axes whose coupling the controller mixes out (a known,
        for q, v in (drift.get(prm) or {}).items():       # repeatable function of q, unlike play)
            rows.append({"name": f"coupling: {q} moves {prm} with its actuator held"
                                 + (" (compensated in the controller: not counted)" if q in comp else ""),
                         "value": 0.0 if q in comp else round(abs(v), 4), "coupling": round(abs(v), 4)})
        worst = sum(r["value"] for r in rows)
        rss = math.sqrt(sum(r["value"] ** 2 for r in rows))
        row = {"param": prm, "unit": p.get("unit", "deg"), "worst": round(worst, 3), "typical": round(rss, 3),
               "limit": p.get("limit"), "sources": rows, "ratio": ratio.get(prm)}
        if p.get("limit") is not None and worst > float(p["limit"]):
            big = max(rows, key=lambda r: r["value"]) if rows else None
            probs.append(f"free play {worst:.3g} {row['unit']} worst case ({rss:.3g} typical) is over the {p['limit']} "
                         f"allowed; the largest share is {big['name']} ({big['value']:.3g})" if big else "over the limit")
        if probs:
            row["problems"] = probs
        out.append(row)
    return out
