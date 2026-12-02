"""
Functional requirements as checks: what the design must DO, stated as numbers on its OUTPUTS.

    REQUIRE = [
      {"output": "liner_squeeze_mm", "min": 0.1, "when": {"CAP_TURN": 0}, "why": "the cap seals when tight"},
      {"output": "thread_overlap_mm", "min": 0.5, "why": "the threads hold the cap on"},
      {"output": "aperture_mm", "max": 2.0, "any": True, "why": "the gripper closes on a 2 mm part"},
    ]

Each requirement reads an OUTPUTS value in the modelled pose and in every MOTION pose (the programs's own OUTPUTS,
evaluated on the rebuilt geometry). "when" picks the poses where a MOTION parameter has that value; without it the
bound must hold in every pose ("any": True asks for at least one pose instead: a reach, a stroke end).
"""

from __future__ import annotations

from typing import Dict, List, Optional


def check(require: List[Dict], motion: Optional[List[Dict]], base_outputs: Optional[Dict],
          base_params: Optional[Dict] = None) -> List[Dict]:
    """``base_params``: the program's own values of the MOTION parameters, so "when" matches the modelled pose too (a
    desk arm's modelled Q2 = -90 was not a sweep step: no pose matched)"""
    poses = []                                             # (label, {param: value}, outputs)
    if isinstance(base_outputs, dict):
        bp = {k: v for k, v in (base_params or {}).items() if isinstance(v, (int, float))}
        poses.append(("modelled pose", bp, base_outputs))
    for m in motion or []:
        if isinstance(m, dict) and isinstance(m.get("outputs"), dict) and m.get("param") not in (None, "?"):
            poses.append((f"{m['param']} = {m.get('value'):g}", {m["param"]: m.get("value")}, m["outputs"]))
    out = []
    for r in require or []:
        name, lo, hi = r.get("output"), r.get("min"), r.get("max")
        when = r.get("when") or {}
        sel = [(lab, o) for lab, prm, o in poses
               if all(k in prm and abs(float(prm[k]) - float(v)) < 1e-6 for k, v in when.items())
               or (not when)]
        if when and not sel and isinstance(base_outputs, dict):
            sel = [("modelled pose", base_outputs)]       # the modelled pose stands for the asked one when MOTION has none
        vals = [(lab, o[name]) for lab, o in sel if isinstance(o.get(name), (int, float))]
        row = {"output": name, "why": r.get("why", ""), "min": lo, "max": hi, "when": when or None,
               "values": [[lab, round(float(v), 4)] for lab, v in vals][:12]}
        if not vals:
            row["problems"] = [f"no pose reports OUTPUTS[{name!r}]" + (f" with {when}" if when else "")]
        else:
            bad = [(lab, v) for lab, v in vals if (lo is not None and v < lo) or (hi is not None and v > hi)]
            ok = (len(bad) < len(vals)) if r.get("any") else not bad
            if not ok:
                lab, v = bad[0]
                rng = (f">= {lo:g}" if lo is not None else "") + (" and " if lo is not None and hi is not None else "") + \
                      (f"<= {hi:g}" if hi is not None else "")
                row["problems"] = [f"{name} is {v:.4g} at {lab} but must be {rng}" + (f" ({r['why']})" if r.get("why") else "")
                                   + (" in at least one pose" if r.get("any") else "")]
        out.append(row)
    return out
