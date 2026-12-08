"""
Electrical check: the circuit a design declares, sized like its mechanics.

    ELECTRICAL = {
      "components": {
        "battery": {"kind": "battery", "part": "battery", "cells": 6, "chem": "lipo", "capacity_mAh": 1300,
                    "c_cont": 75, "c_burst": 120, "limit_A": 150},   # limit_A: firmware/ESC current limit (optional)
        # or the root is a wall adapter / bench supply: "psu": {"kind": "supply", "v_out": 12, "max_A": 5}
        "xt60":    {"kind": "connector", "type": "XT60"},              # or "cont_A" / "burst_A"
        "esc_1":   {"kind": "esc", "part": "esc_1", "v_in": [7, 26], "channels": 4, "cont_A": 45, "burst_A": 55},
        "motor_1": {"kind": "motor", "part": "motor_1", "v_in": [7, 26], "avg_A": 12, "max_A": 38},
        "bec_5v":  {"kind": "regulator", "v_in": [7, 26], "v_out": 5.0, "max_A": 2.0, "eff": 0.85},
        "camera":  {"kind": "load", "part": "camera", "v_in": [4.5, 26], "A": 0.15},
      },
      "wires": [                                         # power flows from -> to (the battery is the root)
        {"from": "battery", "to": "xt60", "gauge": "12AWG", "length_mm": 90,
         "route": [[x, y, z], ...]},                       # optional: checked against the CAD (no part in the way)
        {"from": "esc_1", "to": "motor_1", "gauge": "20AWG", "length_mm": 120, "kind": "phase"},
        {"from": "fc", "to": "receiver", "kind": "signal"},  # signal wires: drawn, not loaded
        {"from": "mcu", "to": "driver", "kind": "signal", "pcb": "main", "length_mm": 60},  # on a PCB: its copper
      ],
      "flight": {"avg_fraction": 0.35},                    # optional: how hard the average flight pushes the loads
    }

Every component's supply voltage must sit inside its "v_in"; every wire, connector, ESC channel, regulator and the
battery must carry the peak (max_A) within its burst rating and the average within its continuous rating; voltage
drop on a wire at peak current stays under 3 % of the battery voltage. The ratings tables are the short-burst values
RC silicone-wire vendors publish and approximate connector maker ratings (AWG, CONNECTORS): give a part's own
"cont_A" / "burst_A" from its datasheet whenever you have it. Motor phase leads: "kind": "phase". A charging input
(a dock's contacts, a charge port) is outside the battery's load tree: "kind": "charge" with "A", the charge current,
checked against the wire's and its end connectors' continuous ratings.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

# AWG: (burst A <= 10 s, outer diameter mm incl. silicone, ohm per km): the short-burst ratings RC silicone-wire
# vendors publish; continuous = CONT_FACTOR x burst. A motor phase wire ("kind": "phase") carries ~0.82 x the motor's
# DC current (two of three phases conduct, RMS), so its current is scaled by PHASE_FACTOR.
AWG = {8: (200, 6.0, 2.06), 10: (150, 5.0, 3.28), 12: (100, 4.0, 5.21), 14: (70, 3.3, 8.29), 16: (45, 2.8, 13.2),
       18: (30, 2.3, 21.0), 20: (20, 1.9, 33.3), 22: (12, 1.6, 53.0), 24: (8, 1.4, 84.2), 26: (5, 1.2, 134.0),
       28: (3, 1.0, 213.0), 30: (2, 0.8, 339.0)}
CONT_FACTOR = 0.5
PHASE_FACTOR = 0.82
CONNECTORS = {"XT30": (15, 30), "XT60": (30, 60), "XT90": (45, 90), "AS150": (75, 150), "EC5": (60, 120),
              "MR30": (15, 30), "MR60": (30, 60), "JST-PH": (2, 3), "JST-XH": (3, 4), "JST-SH": (1, 1.5),
              "DEANS": (35, 60), "BULLET-3.5": (45, 90), "BULLET-2": (20, 40)}       # (continuous A, burst A)
CELL_V = {"lipo": (3.5, 3.7, 4.2), "lihv": (3.5, 3.8, 4.35), "liion": (3.0, 3.6, 4.2), "lifepo4": (2.8, 3.2, 3.65)}
DROP_MAX = 0.03


def _gauge(g) -> Optional[int]:
    if g is None:
        return None
    s = str(g).upper().replace("AWG", "").strip()
    try:
        return int(s)
    except ValueError:
        return None


def battery_volts(c: Dict) -> Tuple[float, float, float]:
    if c.get("kind") == "supply":                    # a wall adapter / bench supply: its rated output, +-5 %
        v = float(c.get("v_out", 0) or 0)
        return 0.95 * v, v, 1.05 * v
    lo, nom, hi = CELL_V.get(str(c.get("chem", "lipo")).lower(), CELL_V["lipo"])
    n = int(c.get("cells", 1))
    return lo * n, nom * n, hi * n


def report(decl: Dict) -> Dict:
    """-> {"problems": [...], "battery": {...}, "wires": [...], "loads": {...}, "graph": {...}}"""
    comps: Dict[str, Dict] = dict(decl.get("components") or {})
    wires: List[Dict] = [w for w in decl.get("wires") or [] if isinstance(w, dict)]
    probs: List[str] = []
    # the root: a battery, or a "supply" (a wall adapter / bench supply: {"kind": "supply", "v_out": 12, "max_A": 5};
    # a desk arm's 12 V adapter had to be faked as a 3S LiPo)
    bats = [n for n, c in comps.items() if c.get("kind") == "battery"] + \
        [n for n, c in comps.items() if c.get("kind") == "supply"]
    if not bats:
        return {"problems": ["ELECTRICAL declares no battery or supply (kind 'battery', or 'supply' for a wall adapter): "
                             "nothing to check the circuit against"]}
    bat = bats[0]
    vlo, vnom, vhi = battery_volts(comps[bat])
    power = [w for w in wires if w.get("kind", "power") in ("power", "phase", "trace")]   # trace: board copper
    for w in wires:
        for end in (w.get("from"), w.get("to")):
            if str(end).split(".")[0] not in comps:
                probs.append(f"wire {w.get('from')} -> {w.get('to')}: '{end}' is not a declared component")
    children: Dict[str, List[Dict]] = {}
    for w in power:
        children.setdefault(str(w["from"]).split(".")[0], []).append(w)

    def targets(n) -> List[str]:
        """the components n feeds, each once: a connection's conductors (a + / - pair, a motor's three phase leads)
        are several wire entries between the same two components, each with its own gauge, route and modelled cable;
        the connection's current is counted once in the tree and every conductor is checked against it (a pair's two
        wires each carry the whole current; a phase lead PHASE_FACTOR of the motor's)"""
        return list(dict.fromkeys(str(w["to"]).split(".")[0] for w in children.get(n, [])))
    # supply voltage of every component (regulators set their own rail) and the current each draws, at peak and avg
    supply: Dict[str, Tuple[float, float]] = {bat: (vlo, vhi)}
    frac = float((decl.get("flight") or {}).get("avg_fraction", 0.0) or 0.0)
    seen, order = set(), []

    def walk(n, rng):
        if n in seen:
            probs.append(f"the power wiring loops back to '{n}': a circuit must be a tree from the battery")
            return
        seen.add(n)
        order.append(n)
        c = comps[n]
        out_rng = (float(c["v_out"]), float(c["v_out"])) if c.get("kind") == "regulator" and c.get("v_out") else rng
        for t in targets(n):
            if t in comps:
                supply[t] = out_rng
                walk(t, out_rng)

    walk(bat, (vlo, vhi))
    for n, c in comps.items():
        if n not in seen and c.get("kind") not in ("connector",) and c.get("kind") != "battery":
            probs.append(f"'{n}' is not powered: no power wire reaches it from the battery")
    # every actuator is commanded: an ESC, or a component marked "actuator": True (a servo), needs a signal wire in
    # from something that decides what it does (a flight controller, a receiver, a PWM driver)
    fed = {str(w["to"]).split(".")[0] for w in wires if w.get("kind") == "signal"}
    for n, c in comps.items():
        if (c.get("kind") == "esc" or c.get("actuator")) and n not in fed:
            probs.append(f"'{n}' is never commanded: no signal wire runs into it (powered is not controlled: wire it "
                         f"to the controller, a receiver or a PWM driver, \"kind\": \"signal\")")

    def own(n) -> Tuple[float, float]:
        """(peak A, average A) the component itself draws at its own supply"""
        c = comps[n]
        if c.get("kind") == "motor":
            mx = float(c.get("max_A", 0))
            return mx, float(c.get("avg_A", frac * mx if frac else mx))
        if c.get("kind") == "load":
            a = float(c.get("A", 0))
            return float(c.get("max_A", a)), a
        return 0.0, 0.0

    cur: Dict[str, Tuple[float, float]] = {}

    def total(n) -> Tuple[float, float]:
        """(peak, avg) current into n at n's supply voltage, everything downstream included"""
        if n in cur:
            return cur[n]
        pk, av = own(n)
        c = comps[n]
        if c.get("kind") == "regulator":                # downstream power at v_out -> input current at the input
            dpk = sum(total(t)[0] for t in targets(n) if t in comps)
            dav = sum(total(t)[1] for t in targets(n) if t in comps)
            if c.get("max_A") is not None and dpk > float(c["max_A"]) + 1e-9:
                probs.append(f"regulator '{n}' ({c.get('v_out')} V) must supply {dpk:.2f} A at peak but is rated "
                             f"{float(c['max_A']):g} A: a bigger regulator, or move a load to another rail")
            eff = float(c.get("eff", 0.85))
            vin = supply.get(n, (vlo, vhi))[0]
            vout = float(c.get("v_out", vin))
            pk += dpk * vout / (eff * vin)
            av += dav * vout / (eff * vin)
        else:
            for tn in targets(n):
                if tn not in comps:
                    continue
                t = total(tn)
                pk += t[0]
                av += t[1]
        cur[n] = (pk, av)
        return cur[n]

    bpk, bav = total(bat)
    c = comps[bat]
    lim = c.get("limit_A")                    # a firmware / ESC current limit caps the whole tree's peak
    if lim is not None and bpk > float(lim):
        f = float(lim) / bpk
        for n in list(cur):
            cur[n] = (cur[n][0] * f, cur[n][1])
        bpk = float(lim)
    cap = float(c.get("capacity_mAh", 0)) / 1000.0
    b_cont, b_burst = cap * float(c.get("c_cont", 0)), cap * float(c.get("c_burst", c.get("c_cont", 0)))
    if c.get("kind") == "supply":
        b_cont = float(c.get("max_A", 0) or 0)
        b_burst = float(c.get("burst_A", b_cont) or b_cont)
        if bpk > b_burst + 1e-9:
            probs.append(f"supply '{bat}' ({c.get('v_out')} V, {b_burst:g} A) must deliver {bpk:.1f} A at peak: a bigger "
                         f"adapter, or less current")
        if bav > b_cont + 1e-9:
            probs.append(f"supply '{bat}' is rated {b_cont:g} A, below the average draw {bav:.1f} A")
    elif bpk > b_burst + 1e-9:
        probs.append(f"battery '{bat}' ({c.get('cells')}S {c.get('capacity_mAh')} mAh, {c.get('c_burst', c.get('c_cont'))}C "
                     f"burst = {b_burst:.0f} A) must deliver {bpk:.0f} A at peak: a bigger or higher-C pack, or less "
                     f"current (lower-KV motors, smaller props)")
    if c.get("kind") != "supply" and bav > b_cont + 1e-9:
        probs.append(f"battery '{bat}' continuous rating {b_cont:.0f} A ({c.get('c_cont')}C) is below the average draw {bav:.0f} A")
    minutes = 60.0 * 0.8 * cap / bav if bav > 0 and cap > 0 else None
    # components: voltage windows, ESC channels, connectors
    for n, cc in comps.items():
        if n in supply and cc.get("v_in"):
            lo, hi = map(float, cc["v_in"])
            s = supply[n]
            if s[0] < lo - 1e-6 or s[1] > hi + 1e-6:
                probs.append(f"'{n}' accepts {lo:g}-{hi:g} V but its supply runs {s[0]:.1f}-{s[1]:.1f} V: "
                             f"{'a regulator in front of it' if s[1] > hi else 'a higher supply'}")
        if cc.get("kind") == "esc":
            outs = [t for t in targets(n) if comps.get(t, {}).get("kind") == "motor"]
            if cc.get("channels") is not None and len(outs) > int(cc["channels"]):
                probs.append(f"ESC '{n}' has {cc['channels']} channels but drives {len(outs)} motors")
            for m in outs:
                pk, av = total(m)
                if cc.get("burst_A") is not None and pk > float(cc["burst_A"]) + 1e-9:
                    probs.append(f"ESC '{n}' channel to '{m}': motor peak {pk:.0f} A over the ESC's {cc['burst_A']} A burst rating")
                if cc.get("cont_A") is not None and av > float(cc["cont_A"]) + 1e-9:
                    probs.append(f"ESC '{n}' channel to '{m}': motor average {av:.0f} A over the ESC's {cc['cont_A']} A continuous rating")
        if cc.get("kind") == "connector":
            cont, burst = CONNECTORS.get(str(cc.get("type", "")).upper(), (None, None))
            cont = float(cc.get("cont_A", cont)) if cc.get("cont_A", cont) is not None else None
            burst = float(cc.get("burst_A", burst)) if cc.get("burst_A", burst) is not None else None
            pk, av = total(n)
            if burst is None:
                probs.append(f"connector '{n}': unknown type {cc.get('type')!r}: give cont_A and burst_A")
            elif pk > burst + 1e-9:
                probs.append(f"connector '{n}' ({cc.get('type')}) carries {pk:.0f} A at peak, over its {burst:g} A burst "
                             f"rating: a bigger connector (XT90, AS150) or two in parallel")
            elif cont is not None and av > cont + 1e-9:
                probs.append(f"connector '{n}' ({cc.get('type')}) carries {av:.0f} A on average, over its {cont:g} A rating")
    # wires: ampacity and voltage drop
    wrows = []
    for w in power:
        t = str(w["to"]).split(".")[0]
        if t not in comps:
            continue
        pk, av = total(t)
        g = _gauge(w.get("gauge"))
        row = {"from": w["from"], "to": w["to"], "gauge": w.get("gauge"), "peak_A": round(pk, 2), "avg_A": round(av, 2)}
        if g is None or g not in AWG:
            probs.append(f"wire {w['from']} -> {w['to']}: no gauge (give e.g. \"gauge\": \"14AWG\")")
        else:
            burst, od, ohm = AWG[g]
            cont = burst * CONT_FACTOR
            row["od_mm"] = od
            if w.get("kind") == "phase":                 # motor phase lead: per-wire RMS of the motor's DC current
                pk, av = pk * PHASE_FACTOR, av * PHASE_FACTOR
                row["peak_A"], row["avg_A"] = round(pk, 2), round(av, 2)
            if pk > burst + 1e-9:
                probs.append(f"wire {w['from']} -> {w['to']} ({g} AWG) carries {pk:.1f} A at peak, over its "
                             f"{burst:.0f} A burst rating: {_suggest(pk)} AWG or heavier")
            elif av > cont + 1e-9:
                probs.append(f"wire {w['from']} -> {w['to']} ({g} AWG) carries {av:.1f} A on average, over its {cont:g} A rating")
            L = float(w.get("length_mm", 0)) / 1000.0
            v = supply.get(t, (vlo, vhi))[0]
            drop = 2 * L * ohm / 1000.0 * pk
            row["drop_V"] = round(drop, 3)
            if L and v and drop / v > DROP_MAX:
                probs.append(f"wire {w['from']} -> {w['to']} ({g} AWG, {L * 1000:.0f} mm) drops {drop:.2f} V at "
                             f"{pk:.0f} A ({100 * drop / v:.1f} % of {v:.1f} V): heavier gauge or a shorter run")
        wrows.append(row)
    for w in wires:                                       # charging inputs: their own current, continuous
        if w.get("kind") != "charge":
            continue
        a = float(w.get("A", 0.0) or 0.0)
        g = _gauge(w.get("gauge"))
        if g is None or g not in AWG:
            probs.append(f"wire {w['from']} -> {w['to']}: no gauge (give e.g. \"gauge\": \"18AWG\")")
        elif a > AWG[g][0] * CONT_FACTOR + 1e-9:
            probs.append(f"charge wire {w['from']} -> {w['to']} ({g} AWG) carries {a:g} A, over its "
                         f"{AWG[g][0] * CONT_FACTOR:g} A continuous rating: {_suggest(a / CONT_FACTOR)} AWG or heavier")
        for end in (w["from"], w["to"]):
            cc = comps.get(str(end).split(".")[0], {})
            if cc.get("kind") == "connector":
                cont = cc.get("cont_A", CONNECTORS.get(str(cc.get("type", "")).upper(), (None, None))[0])
                if cont is not None and a > float(cont) + 1e-9:
                    probs.append(f"connector '{end}' carries the {a:g} A charge current, over its {float(cont):g} A rating")
        wrows.append({"from": w["from"], "to": w["to"], "gauge": w.get("gauge"), "peak_A": a, "avg_A": a, "kind": "charge"})
    return {"problems": probs,
            "battery": {"name": bat, "v_min": round(vlo, 2), "v_nom": round(vnom, 2), "v_max": round(vhi, 2),
                        "peak_A": round(bpk, 1), "avg_A": round(bav, 1), "burst_A": round(b_burst, 1),
                        "cont_A": round(b_cont, 1), "peak_W": round(bpk * vnom), "est_minutes": round(minutes, 1) if minutes else None},
            "wires": wrows,
            "loads": {n: {"peak_A": round(v[0], 2), "avg_A": round(v[1], 2),
                          "supply_V": [round(x, 2) for x in supply.get(n, (0, 0))]} for n, v in cur.items()},
            "graph": {"components": {n: {k: cc.get(k) for k in ("kind", "type", "part", "v_out", "cells", "capacity_mAh")
                                         if cc.get(k) is not None} for n, cc in comps.items()},
                      "wires": [{k: w[k] for k in ("from", "to", "gauge", "kind") if w.get(k) is not None} for w in wires]}}


def _suggest(a: float) -> int:
    for g in sorted(AWG, reverse=True):
        if AWG[g][0] >= a:
            return g
    return 8


UNROUTED_MM = 40.0      # a wire this long or longer must say where it runs ("route"); shorter ones are board jumpers


def flex_slack(decl: Dict, joints, flex) -> List[str]:
    """A cable that crosses a joint (listed in FLEX) must be long enough for the joint's whole range: each JOINT whose
    moving side carries one end of the cable and not the other turns that end about its axis to the range's two ends
    (from the pose built); the cable is pulled taut where its ends then stand further apart than its length less two
    diameters (a lead leaves its socket straight). The rigid joint sweep leaves FLEX parts out, so without this a
    cable cut to the standing pose was never checked as the robot moved (Dec 8). Returns feedback lines."""
    import numpy as np
    comps = decl.get("components") or {}
    flex = set(flex or ())
    out = []
    for w in decl.get("wires") or []:
        if not isinstance(w, dict) or w.get("cable") not in flex or len(w.get("route") or []) < 2 \
                or getattr(w.get("route"), "deferred", False):
            continue
        pts = np.asarray(w["route"], float)
        length = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
        od = float(w.get("od_mm") or 2.0)
        ends = [comps.get(str(w.get(k)).split(".")[0], {}).get("part") or str(w.get(k)) for k in ("from", "to")]
        worst = None
        for j in joints or []:
            if not isinstance(j, dict) or not j.get("axis") or not j.get("range"):
                continue
            moving = {j.get("part")} | set(j.get("carry") or [])
            side = [e in moving for e in ends]
            if side[0] == side[1]:
                continue
            o, d = (np.asarray(v, float) for v in j["axis"])
            d = d / np.linalg.norm(d)
            m, f = (pts[0], pts[-1]) if side[0] else (pts[-1], pts[0])
            for a in j["range"]:
                t = np.radians(float(a))
                v = m - o                                 # Rodrigues: the moving end turned about the axis
                r = v * np.cos(t) + np.cross(d, v) * np.sin(t) + d * (d @ v) * (1 - np.cos(t))
                gap = float(np.linalg.norm(o + r - f))
                if gap > length - 2.0 * od and (worst is None or gap - length > worst[0] - length):
                    worst = (gap, j.get("name"), float(a))
        if worst:
            out.append(f"Cable {w['cable']!r} is pulled taut when {worst[1]!r} turns to {worst[2]:g} deg: its ends stand "
                       f"{worst[0]:.0f} mm apart and it is {length:.0f} mm long. Give it slack there (a service loop "
                       f"round the joint, or route it nearer the joint's axis).")
    return out


def route_report(parts, decl: Dict, budget_s: float = 20.0) -> List[Dict]:
    """Wires with a "route" (points in mm): a tube of the wire's outer diameter ("od_mm", default the gauge's) along
    the polyline must not run through any part but the two it connects, those in its "through" (a grommet, a slot it
    passes) and its own modelled cable ("cable": the part pcad.cable built along the same route). A wire of
    UNROUTED_MM or more without a route is reported as unrouted: wiring is designed, not assumed. Returns
    [{"wire", "length_mm", "declared_mm", "hits": [{"part", "volume"}]} | {"wire", "unrouted", "declared_mm"}
    | {"wire", "missing_cable"}]."""
    import time

    import build123d as bd
    from pcad import cached_bbox
    t0 = time.time()
    comps = decl.get("components") or {}
    shapes = dict(parts)
    out = []
    for w in decl.get("wires") or []:
        pts = w.get("route") if isinstance(w, dict) else None
        if getattr(pts, "deferred", False):              # (routed on the next full round)
            continue
        if isinstance(w, dict) and not pts:              # every real wire has a path through the CAD: say which do not
            ln = float(w.get("length_mm") or 0.0)
            if ln >= UNROUTED_MM and w.get("kind") != "trace" and not w.get("pcb"):   # board copper: on the PCB
                out.append({"wire": f"{w.get('from')} -> {w.get('to')}", "unrouted": True, "declared_mm": ln})
            continue
        if not pts or len(pts) < 2 or time.time() - t0 > budget_s:
            continue
        cab = w.get("cable")
        if cab and cab not in shapes:
            out.append({"wire": f"{w.get('from')} -> {w.get('to')}", "missing_cable": cab})
        g = _gauge(w.get("gauge"))
        r = (float(w["od_mm"]) if w.get("od_mm") else (AWG[g][1] if g in AWG else 1.5)) / 2
        ends = ({comps.get(str(w.get(k)).split(".")[0], {}).get("part") for k in ("from", "to")}
                | set(w.get("through") or []) | ({cab} if cab else set()))
        tube = None
        length = 0.0
        for a, b in zip(pts[:-1], pts[1:]):
            va, vb = bd.Vector(*a), bd.Vector(*b)
            d = (vb - va).length
            length += d
            if d < 1e-6:
                continue
            seg = bd.Solid.make_cylinder(r, d, bd.Plane(origin=va, z_dir=(vb - va).normalized()))
            tube = seg if tube is None else tube.fuse(seg)
            tube = tube.fuse(bd.Solid.make_sphere(r).moved(bd.Location(vb)))
        hits, unchecked = [], []
        tb = tube.bounding_box()
        try:                                             # meshed booleans (the collision checks' cached manifolds):
            from kinematics import _manifold             # the exact B-rep intersect of a many-legged tube with each
            mt = _manifold(shapes[cab]) if cab in shapes else None   # part near it ran minutes on one auto-routed
            if mt is None:                               # lead (Dec 7); the modelled cable meshes cleanly, the fused
                mt = _manifold(tube)                     # polyline tube often not
        except Exception:
            _manifold, mt = None, None
        for n, sh in shapes.items():
            if n in ends:
                continue
            if time.time() - t0 > budget_s:              # (the budget per part, not per wire)
                break
            bb = cached_bbox(sh)
            if (bb.max.X < tb.min.X or bb.min.X > tb.max.X or bb.max.Y < tb.min.Y or bb.min.Y > tb.max.Y
                    or bb.max.Z < tb.min.Z or bb.min.Z > tb.max.Z):
                continue
            try:
                mp = _manifold(sh) if mt is not None else None
                if mp is not None:
                    v = float((mt ^ mp).volume())
                else:                                    # (no closed mesh for the part or the wire - the mesh check
                    unchecked.append(n)                   #  names such parts -: never an exact boolean in this check,
                    continue                              #  one ran 20 min on a spline-swept lead)
            except Exception:
                v = 0.0
            if v > 0.5:
                hits.append({"part": n, "volume": round(v, 1)})
        row = {"wire": f"{w.get('from')} -> {w.get('to')}", "length_mm": round(length), "declared_mm": w.get("length_mm"),
               "hits": hits}
        if unchecked:
            row["unchecked"] = sorted(set(unchecked))
        out.append(row)
    return out


# ---------------------------------------------------------------------------------------------------------------------
# schematic (PIL): blocks in columns by distance from the battery, power wires red, regulated rails orange,
# signal wires blue, each labelled with gauge and peak current
# ---------------------------------------------------------------------------------------------------------------------
KIND_FILL = {"battery": (246, 214, 92), "connector": (205, 210, 216), "esc": (152, 196, 160), "motor": (226, 140, 120),
             "regulator": (250, 186, 120), "load": (170, 196, 230)}


def schematic(rep: Dict, title: str = "", width: int = 1800):
    from PIL import Image, ImageDraw, ImageFont
    g = rep.get("graph") or {}
    comps, wires = g.get("components") or {}, g.get("wires") or []
    if not comps:
        return None
    bat = (rep.get("battery") or {}).get("name") or next(iter(comps))
    col = {bat: 0}
    frontier = [bat]
    while frontier:
        nxt = []
        for n in frontier:
            for w in wires:
                if str(w["from"]).split(".")[0] == n and (w.get("kind") or "power") in ("power", "phase", "trace"):
                    t = str(w["to"]).split(".")[0]
                    if t not in col:
                        col[t] = col[n] + 1
                        nxt.append(t)
        frontier = nxt
    for n in comps:
        col.setdefault(n, max(col.values()) + 1)
    ncol = max(col.values()) + 1
    rows: Dict[int, List[str]] = {}
    for n in comps:
        rows.setdefault(col[n], []).append(n)
    bw, bh, gx = 210, 64, 0
    maxrows = max(len(v) for v in rows.values())
    H = max(560, 150 + maxrows * (bh + 26))
    gx = (width - 80 - bw) / max(1, ncol - 1)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 16)
        small = ImageFont.truetype("DejaVuSans.ttf", 13)
        big = ImageFont.truetype("DejaVuSans-Bold.ttf", 22)
    except Exception:
        font = small = big = ImageFont.load_default()
    im = Image.new("RGB", (width, H), "white")
    d = ImageDraw.Draw(im)
    pos = {}
    for c_, names in rows.items():
        names.sort()
        top = 110 + (H - 130 - len(names) * (bh + 26)) / 2
        for i, n in enumerate(names):
            pos[n] = (40 + c_ * gx, top + i * (bh + 26))
    loads = rep.get("loads") or {}
    peak = {(x["from"], x["to"]): x["peak_A"] for x in rep.get("wires") or []}
    labels = []

    def dashed(p, q, colr):
        n = max(1, int(math.dist(p, q) / 10))
        for i in range(0, n, 2):
            t0, t1 = i / n, min(1.0, (i + 1) / n)
            d.line([(p[0] + (q[0] - p[0]) * t0, p[1] + (q[1] - p[1]) * t0),
                    (p[0] + (q[0] - p[0]) * t1, p[1] + (q[1] - p[1]) * t1)], fill=colr, width=2)

    for w in wires:                                       # signals first, under everything: straight dashed lines
        a_, b_ = str(w["from"]).split(".")[0], str(w["to"]).split(".")[0]
        if w.get("kind") == "signal" and a_ in pos and b_ in pos:
            (x0, y0), (x1, y1) = pos[a_], pos[b_]
            dashed((x0 + bw / 2, y0 + bh / 2), (x1 + bw / 2, y1 + bh / 2), (60, 110, 210))
    for w in wires:
        a_, b_ = str(w["from"]).split(".")[0], str(w["to"]).split(".")[0]
        if w.get("kind") == "signal" or a_ not in pos or b_ not in pos:
            continue
        (x0, y0), (x1, y1) = pos[a_], pos[b_]
        colr = (230, 120, 20) if comps.get(a_, {}).get("kind") == "regulator" else (200, 40, 40)
        pa, pb = (x0 + bw, y0 + bh / 2), (x1, y1 + bh / 2)
        xm = pb[0] - 26
        pk = peak.get((w["from"], w["to"]), 0) or 0
        lw = max(2, min(8, int(1 + pk / 20)))
        d.line([pa, (xm, pa[1]), (xm, pb[1]), pb], fill=colr, width=lw)
        labels.append(((xm - 4, pb[1] - 20), f"{w.get('gauge') or '?'}  {pk:g} A", colr))
    for n, (x, y) in pos.items():
        c = comps[n]
        d.rounded_rectangle([x, y, x + bw, y + bh], 8, fill=KIND_FILL.get(c.get("kind"), (220, 220, 220)),
                            outline=(40, 40, 40), width=2)
        d.text((x + 10, y + 8), n, fill=(20, 20, 20), font=font)
        sub = c.get("type") or c.get("kind", "")
        if c.get("kind") == "battery":
            sub = f"{c.get('cells')}S {c.get('capacity_mAh')} mAh"
        if c.get("kind") == "regulator":
            sub = f"regulator {c.get('v_out')} V"
        lv = loads.get(n)
        if lv:
            sub += f"  {lv['peak_A']:g} A pk"
        d.text((x + 10, y + 34), sub, fill=(60, 60, 60), font=small)
    for (x, y), t, colr in labels:                        # wire labels last, right-aligned before the elbow
        tw = d.textlength(t, font=small)
        d.rectangle([x - tw - 2, y - 1, x + 2, y + 15], fill=(255, 255, 255))
        d.text((x - tw, y), t, fill=colr, font=small)
    b = rep.get("battery") or {}
    d.text((40, 24), title or "Wiring schematic", fill=(20, 20, 20), font=big)
    d.text((40, 60), f"battery {b.get('v_min')}-{b.get('v_max')} V   peak {b.get('peak_A')} A ({b.get('peak_W')} W) of "
                     f"{b.get('burst_A')} A burst   average {b.get('avg_A')} A   est. {b.get('est_minutes')} min"
                     f"   |   red: battery power (width ~ current)   orange: regulated rail   blue dashed: signal",
           fill=(60, 60, 60), font=small)
    return im
