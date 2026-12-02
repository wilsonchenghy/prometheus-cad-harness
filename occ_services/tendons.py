"""
Tendon (cable) drives as checks: fishing-line tendons in Bowden sheaths, pulleys at the joints, a motor pulling each
antagonistic pair. The program computes each tendon's route on the geometry of the current pose; the runner re-runs
it at every MOTION pose (like OUTPUTS) and this module reads the routes back:

    TENDONS = {
      "line": {"name": "PE braid 0.50 mm", "d_mm": 0.5, "break_N": 356, "D_over_d": 8, "safety": 2.5},
      "sheaths": {"F_MCP": {"route": [(x, y, z), ...], "id_mm": 1.0, "od_mm": 2.0, "mu": 0.1, "min_bend_r": 12}},
      "pairs": {"MCP": {"flexor": route, "extensor": route, "preload_N": 30,
                        "drive": {"model": "2804 + M4 leadscrew", "force_N": 70, "peak_N": 130,
                                  "stroke_mm": [-12, 12], "speed_mm_s": 20}}},
      "params": ["Q_MCP", ...],                       # the MOTION parameters the tendons drive (joint angles)
      "loads": [{"name": "5 N at the tip", "torque_Nm": {"Q_MCP": 0.47}, "peak": True}],
      "rates_dps": {"Q_MCP": 180},
    }

A route runs from the DRIVE end to the joint end. Each point is (x, y, z) or {"at": (x, y, z), "mu": friction where the
line slides over it, "r": radius of what it wraps there}, or {"sheath": name}, which inserts that sheath's centreline
(sliding at the sheath's mu, bending at its local radius). A pulley wrap is a run of points on its arc with its "r"
(mu 0 for a drum the line is anchored on, a small effective mu for an idler on a pin).

Checked, over the modelled pose and every MOTION pose:
- loop: flexor + extensor length stays constant (a closed loop on one drive goes slack or over-stretches otherwise);
- decoupling: parameters outside "params" (a wrist) do not change any tendon's length;
- sheaths keep their length (a Bowden cannot stretch) and their minimum bend radius; the line its D/d;
- the coupling matrix dL/dq (mm/rad) per tendon and joint, and how linear it is (a constant moment arm);
- statics: each load case's joint torques -> tension difference per pair -> tensions at the joint (preload +- half),
  slack side, motor-end tension through the route's friction (capstan e^(mu theta)), line rating, drive force;
- the drive's stroke over every corner of the joint ranges, and its speed for the asked joint rates.

Second form: N + 1 tendons on spools (each motor pulls one tendon, a tendon may cross several joints), given by a
route function instead of pairs. Does the set of tendons control the joints it crosses, with the force asked of it?
The program declares

    TENDONS = {
        "routes": tendon_routes,          # pose -> {tendon: [[x, y, z], ...]} via points in that pose (the same function
                                          # the program uses to build the tendon cables), pose = {PARAM: deg, ...}
        "dofs": {"MCP": {"range": [0, 90], "torque_Nmm": 400}, ...},   # driven joints (deg) and the torque (N mm)
                                          # each must reach in both directions; "torque_Nmm": [flex, extend] if unequal;
                                          # "when": {"MCP": [0, 30]} asks it only in those poses
        "passive": {"WRIST_FLEX": {"range": [-60, 60], "compensated": True}},   # joints the tendons cross that other
                                          # actuators drive: their length change is coupling (mm), flagged over
                                          # "max_coupling_mm" (default 1) unless the controller compensates it
        "tendons": {"T1": {"spool_r": 4.0, "ratio": 4.0, "eff": 0.85, "rated_Nm": 0.08, "peak_Nm": 0.28,
                           "speed_rpm": 1990, "break_N": 600, "travel_mm": 60, "actuator": "M1"}, ...},
        "min_N": 2.0,                     # pretension every tendon keeps (no slack)
        "samples": 3,                     # grid points per driven joint (corners and middle)
        "poses": [{"ABD": 0, "MCP": 90, "PIP": 45}, ...],   # optional: check these poses instead of the full grid
                                          # (a finger cannot spread when fully curled: leave those poses out)
    }

and the harness checks, from the routes alone (no CAD re-runs, milliseconds per pose):

- moment arms: R[i][j] = dL_i / dq_j (mm/rad, central difference), a tendon pulling with t_i gives the torque
  -R[i][j] * t_i about joint j;
- control: in every sampled pose the tendons must be able to hold any torque, i.e. some tension set with every tendon
  above min_N gives zero torque on every joint (force closure: n joints need at least n + 1 tendons, routed so that
  their moment arms leave such a set). A pose that fails cannot be held stiff: a direction of some joint has nothing
  pulling it;
- torque: per joint and direction, the largest torque the tendons give with the others held at zero torque, tensions
  between min_N and each tendon's continuous pull (rated_Nm x ratio x eff / spool_r) and peak pull, against the
  declared torque_Nmm;
- strength: the worst tension asked of a tendon (peak pull) against its "break_N" / 3;
- excursion: each tendon's length change over the driven ranges and passive ranges, against "travel_mm" (what its
  spool takes up), and the spool / motor turns it needs;
- speed: each joint's top speed from the motor speed through the spool and the moment arm;
- coupling: each passive joint's length change on every tendon over its range.

The tendons themselves are parts: model each with pcad.cable(route, od) along the same points, rebuilt each MOTION
pose and listed in FLEX, so the interference checks see a tendon cutting through a link or a guide.
"""

from __future__ import annotations

import itertools
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


def _pt(p) -> Tuple[np.ndarray, float, Optional[float]]:
    if isinstance(p, dict):
        return np.asarray(p["at"], float), float(p.get("mu", 0.0)), (float(p["r"]) if p.get("r") is not None else None)
    return np.asarray(p, float), 0.0, None


def _expand(route, sheaths: Dict) -> List[Tuple[np.ndarray, float, Optional[float]]]:
    out = []
    for p in route or []:
        if isinstance(p, dict) and "sheath" in p:
            sh = sheaths.get(p["sheath"]) or {}
            pts = [np.asarray(q, float) for q in sh.get("route") or []]
            if p.get("reverse"):
                pts = pts[::-1]
            rs = _local_radii(pts)
            out += [(q, float(sh.get("mu", 0.1)), r) for q, r in zip(pts, rs)]
        else:
            out.append(_pt(p))
    return out


def _local_radii(pts: Sequence[np.ndarray]) -> List[Optional[float]]:
    """Discrete bend radius at each interior vertex: mean neighbouring segment / turning angle."""
    rs: List[Optional[float]] = [None] * len(pts)
    for i in range(1, len(pts) - 1):
        a, b = pts[i] - pts[i - 1], pts[i + 1] - pts[i]
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        if la < 1e-9 or lb < 1e-9:
            continue
        th = math.acos(max(-1.0, min(1.0, float(a @ b) / (la * lb))))
        if th > 1e-4:
            rs[i] = 0.5 * (la + lb) / th
    return rs


def _length(pts) -> float:
    return float(sum(np.linalg.norm(pts[i + 1][0] - pts[i][0]) for i in range(len(pts) - 1)))


def _friction(pts) -> Tuple[float, float]:
    """(capstan factor e^(sum mu theta), total sliding wrap in deg) along a route."""
    s, wrap = 0.0, 0.0
    for i in range(1, len(pts) - 1):
        mu = pts[i][1]
        a, b = pts[i][0] - pts[i - 1][0], pts[i + 1][0] - pts[i][0]
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        if mu <= 0 or la < 1e-9 or lb < 1e-9:
            continue
        th = math.acos(max(-1.0, min(1.0, float(a @ b) / (la * lb))))
        s += mu * th
        wrap += th
    return math.exp(s), math.degrees(wrap)


def _min_r(pts) -> Optional[float]:
    rs = [p[2] for p in pts[1:-1] if p[2] is not None]
    return min(rs) if rs else None


def report(base: Optional[Dict], poses: List[Tuple[str, float, Dict]], motion_specs: List[Dict],
           base_values: Dict[str, float]) -> Dict:
    """base: TENDONS of the modelled pose; poses: (param, value, TENDONS) per MOTION pose; motion_specs: the MOTION
    dicts (ranges, units); base_values: each MOTION parameter's value in the modelled pose."""
    problems: List[str] = []
    notes: List[str] = []
    T0 = base or (poses[0][2] if poses else None)
    if not isinstance(T0, dict):
        return {"problems": ["TENDONS is not a dict"], "notes": []}
    line = dict(T0.get("line") or {})
    d = float(line.get("d_mm", 0.5))
    D_over_d = float(line.get("D_over_d", 8))
    brk = float(line.get("break_N", 0) or 0)
    lsf = float(line.get("safety", 2.0))
    params = [str(p) for p in T0.get("params") or []]
    units = {m.get("param"): str(m.get("unit", "deg")) for m in motion_specs if isinstance(m, dict)}
    ranges = {m.get("param"): [float(x) for x in m.get("range")] for m in motion_specs
              if isinstance(m, dict) and m.get("range")}
    scale = {k: (180.0 / math.pi if units.get(k, "deg") == "deg" else 1.0) for k in units}   # d(value)/d(rad)

    allposes = [("modelled pose", None, None, T0)] + [(f"{p} = {v:g}", p, v, t) for p, v, t in poses if isinstance(t, dict)]

    def lengths(T):
        sh = T.get("sheaths") or {}
        out = {}
        for pn, pr in (T.get("pairs") or {}).items():
            for side in ("flexor", "extensor"):
                if pr.get(side):
                    out[(pn, side)] = _length(_expand(pr[side], sh))
        return out

    def sheath_lengths(T):
        return {n: _length([(np.asarray(q, float), 0, None) for q in s.get("route") or []])
                for n, s in (T.get("sheaths") or {}).items()}

    L = [(lab, prm, val, lengths(T)) for lab, prm, val, T in allposes]
    S = [(lab, sheath_lengths(T)) for lab, _, _, T in allposes]
    pairs = dict(T0.get("pairs") or {})
    out_pairs: Dict[str, Dict] = {}

    # ---- sheaths: constant length, bend radius ----
    out_sheaths = {}
    for n, s in (T0.get("sheaths") or {}).items():
        ls = [(lab, x[n]) for lab, x in S if n in x]
        span = max(v for _, v in ls) - min(v for _, v in ls)
        tol = float(s.get("length_tol_mm", 0.5))
        rmin = None
        for _, _, _, T in allposes:
            pts = [np.asarray(q, float) for q in ((T.get("sheaths") or {}).get(n) or {}).get("route") or []]
            rr = [r for r in _local_radii(pts) if r is not None]
            if rr:
                rmin = min(rr) if rmin is None else min(rmin, min(rr))
        row = {"length_mm": round(ls[0][1], 1), "length_change_mm": round(span, 3),
               "min_bend_r_mm": None if rmin is None else round(rmin, 1)}
        out_sheaths[n] = row
        if span > tol:
            lo = min(ls, key=lambda x: x[1]); hi = max(ls, key=lambda x: x[1])
            problems.append(f"sheath {n} changes length by {span:.2f} mm ({lo[0]}: {lo[1]:.1f}, {hi[0]}: {hi[1]:.1f}): a "
                            f"Bowden housing cannot stretch or shrink, so the route must keep its length (add a "
                            f"service loop, move the end stops onto the same body, or route it on the joint axis)")
        mbr = s.get("min_bend_r")
        if mbr is not None and rmin is not None and rmin < float(mbr):
            problems.append(f"sheath {n} bends at R {rmin:.1f} mm, under its minimum R {float(mbr):g} mm (kinks, and the "
                            f"friction climbs): open the bend")

    # ---- per tendon: friction (worst pose), bend, loop, decoupling, Jacobian ----
    J: Dict[Tuple[str, str], Dict[str, float]] = {}
    for pn, pr in pairs.items():
        row: Dict = {}
        sh = T0.get("sheaths") or {}
        for side in ("flexor", "extensor"):
            if not pr.get(side):
                continue
            pts = _expand(pr[side], sh)
            F, wrap = _friction(pts)
            worst = "modelled pose"
            for lab, _, _, T in allposes[1:]:              # the sheaths bend more in some poses: size for the worst
                prp = (T.get("pairs") or {}).get(pn) or {}
                if prp.get(side):
                    F2, w2 = _friction(_expand(prp[side], T.get("sheaths") or {}))
                    if F2 > F:
                        F, wrap, worst = F2, w2, lab
            rmin = _min_r(pts)
            row[side] = {"length_mm": round(_length(pts), 1), "friction_factor": round(F, 3),
                         "sliding_wrap_deg": round(wrap, 0), "worst_pose": worst,
                         "min_r_mm": None if rmin is None else round(rmin, 2)}
            if rmin is not None and 2 * rmin < D_over_d * d - 1e-9:
                problems.append(f"tendon {pn} {side} wraps R {rmin:.2f} mm: D/d {2 * rmin / d:.1f} is under the line's "
                                f"{D_over_d:g} ({line.get('name', 'line')} {d:g} mm): the braid fatigues and loses "
                                f"strength there; use a larger pulley or a thinner line")
        # loop length and coupling from parameters the tendons do not drive
        loop = [(lab, x[(pn, "flexor")] + x[(pn, "extensor")]) for lab, _, _, x in L
                if (pn, "flexor") in x and (pn, "extensor") in x]
        if loop:
            span = max(v for _, v in loop) - min(v for _, v in loop)
            tol = float(pr.get("loop_tol_mm", 0.3))
            row["loop_change_mm"] = round(span, 3)
            if span > tol:
                lo = min(loop, key=lambda x: x[1]); hi = max(loop, key=lambda x: x[1])
                problems.append(f"tendon pair {pn}: flexor + extensor changes by {span:.2f} mm ({lo[0]}: {lo[1]:.2f}, "
                                f"{hi[0]}: {hi[1]:.2f}; tolerance {tol:g}): on one drive the loop goes slack or "
                                f"over-stretches; make the two sides' moment arms equal at every joint they cross "
                                f"(pulleys of one radius, both sides)")
        for side in ("flexor", "extensor"):
            key = (pn, side)
            J[key] = {}
            for k in sorted({prm for _, prm, _, _ in L if prm}):
                pts = [(base_values.get(k), x[key]) for lab, prm, val, x in L if prm is None and key in x
                       and base_values.get(k) is not None]
                pts += [(val, x[key]) for lab, prm, val, x in L if prm == k and key in x]
                pts = [(float(v), float(l)) for v, l in pts if v is not None]
                if len({v for v, _ in pts}) < 2:
                    continue
                v = np.array([p[0] for p in pts]); l = np.array([p[1] for p in pts])
                a, b = np.polyfit(v, l, 1)
                resid = float(np.max(np.abs(l - (a * v + b))))
                J[key][k] = a * scale.get(k, 1.0)          # mm per rad (or per mm)
                if k in params:
                    if resid > float(pr.get("linear_tol_mm", 0.3)):
                        notes.append(f"tendon {pn} {side}: length vs {k} is not linear (off by {resid:.2f} mm): its moment "
                                     f"arm changes over the range (the line leaves its pulley, or no pulley)")
                else:
                    ch = float(l.max() - l.min())
                    row.setdefault("coupling_mm", {})[f"{side} vs {k}"] = round(ch, 3)
                    if ch > float(pr.get("couple_tol_mm", 0.5)):
                        problems.append(f"tendon {pn} {side} changes length by {ch:.2f} mm over {k}, which it does not "
                                        f"drive: that joint moves this one (run the line through {k}'s axis, or inside a "
                                        f"sheath fixed on both sides of it)")
        out_pairs[pn] = row

    # ---- coupling matrix and statics ----
    pn_list = [pn for pn in pairs if (pn, "flexor") in J]
    A = np.array([[-J[(pn, "flexor")].get(k, 0.0) / 1000.0 for pn in pn_list] for k in params]) if params and pn_list \
        else np.zeros((0, 0))                               # tau_k = sum_p A[k][p] dT_p (m/rad x N)
    matrix = {pn: {k: round(-J[(pn, "flexor")].get(k, 0.0), 3) for k in params} for pn in pn_list}
    if A.size:
        rank = np.linalg.matrix_rank(A, tol=1e-6)
        if rank < len(params):
            problems.append(f"the tendons control only {rank} of the {len(params)} joints {params}: some joint has no "
                            f"tendon pair with a moment arm about it")
    loads_out = []
    worst_force = {pn: 0.0 for pn in pn_list}
    worst_peak = {pn: 0.0 for pn in pn_list}
    for ld in T0.get("loads") or []:
        tau = np.array([float((ld.get("torque_Nm") or {}).get(k, 0.0)) for k in params])
        if not A.size:
            break
        dT, *_ = np.linalg.lstsq(A, tau, rcond=None)
        res = float(np.max(np.abs(A @ dT - tau))) if len(tau) else 0.0
        row = {"name": ld.get("name", ""), "peak": bool(ld.get("peak")), "pairs": {}}
        if res > 1e-3:
            problems.append(f"load {ld.get('name')!r}: the tendons cannot produce those joint torques (off by {res:.3f} N m)")
        for pn, t in zip(pn_list, dT):
            pr = pairs[pn]
            T_pre = float(pr.get("preload_N", 0.0))
            Ff = out_pairs[pn].get("flexor", {}).get("friction_factor", 1.0)
            Fe = out_pairs[pn].get("extensor", {}).get("friction_factor", 1.0)
            Tf, Te = T_pre + t / 2, T_pre - t / 2
            slack = min(Tf, Te) < 0
            if slack:                                  # the return side goes slack: the pulling side carries it all
                Tf, Te = (t, 0.0) if t >= 0 else (0.0, -t)
            if t >= 0:
                tm_pull, tm_ret, force = Tf * Ff, max(Te, 0) / Fe, Tf * Ff - max(Te, 0) / Fe
            else:
                tm_pull, tm_ret, force = Te * Fe, max(Tf, 0) / Ff, Te * Fe - max(Tf, 0) / Ff
            peak_line = max(Tf, Te, tm_pull)
            row["pairs"][pn] = {"dT_N": round(float(t), 1), "flexor_N": round(float(Tf), 1), "extensor_N": round(float(Te), 1),
                                "motor_end_N": round(float(tm_pull), 1), "drive_force_N": round(float(force), 1),
                                "line_peak_N": round(float(peak_line), 1)}
            if slack:
                msg = (f"load {ld.get('name')!r}: pair {pn}'s {'extensor' if t >= 0 else 'flexor'} goes slack "
                       f"({abs(t):.0f} N difference on {T_pre:g} N preload)")
                if ld.get("peak"):                     # a peak (a squeeze) may unload the return line: noted
                    notes.append(msg + ": the pulling side carries the whole load until it eases")
                else:
                    problems.append(msg + f": preload each loop to at least {abs(t) / 2:.0f} N (half the difference) "
                                          f"so a held load keeps both sides taut (no lost motion)")
            if brk and peak_line * lsf > brk:
                problems.append(f"load {ld.get('name')!r}: pair {pn} pulls the line to {peak_line:.0f} N; x {lsf:g} safety "
                                f"is over its {brk:g} N break load ({line.get('name', 'line')}): a thicker line, larger "
                                f"joint pulleys, or a lower load")
            (worst_peak if ld.get("peak") else worst_force)[pn] = max(
                (worst_peak if ld.get("peak") else worst_force)[pn], abs(force))
        loads_out.append(row)
    drives = {}
    for pn in pn_list:
        dr = dict(pairs[pn].get("drive") or {})
        if not dr:
            continue
        rowd = {"model": dr.get("model")}
        # stroke over every corner of the driven joint ranges
        sl = {k: J[(pn, "flexor")].get(k, 0.0) for k in params}
        corners = []
        ks = [k for k in params if k in ranges and abs(sl[k]) > 1e-9]
        for c in itertools.product(*[[0, 1] for _ in ks]):
            x = 0.0
            for k, i in zip(ks, c):
                q = ranges[k][i]
                x += -sl[k] * (q - float(base_values.get(k, 0.0))) / scale.get(k, 1.0)
            corners.append(x)
        if corners:
            lo, hi = min(corners), max(corners)
            rowd["stroke_needed_mm"] = [round(lo, 2), round(hi, 2)]
            st = dr.get("stroke_mm")
            if st and (lo < float(st[0]) - 1e-6 or hi > float(st[1]) + 1e-6):
                problems.append(f"drive {pn} ({dr.get('model')}): the joints need {lo:.1f} .. {hi:.1f} mm of its travel, "
                                f"beyond its {float(st[0]):g} .. {float(st[1]):g} mm")
        rates = dict(T0.get("rates_dps") or {})
        if rates:
            v = sum(abs(sl[k]) * math.radians(float(rates.get(k, 0.0))) for k in params)
            rowd["speed_needed_mm_s"] = round(v, 1)
            if dr.get("speed_mm_s") and v > float(dr["speed_mm_s"]):
                problems.append(f"drive {pn} ({dr.get('model')}): the asked joint rates need {v:.1f} mm/s, over its "
                                f"{float(dr['speed_mm_s']):g} mm/s")
        for key, have, lab in (("force", worst_force[pn], "force_N"), ("peak", worst_peak[pn], "peak_N")):
            if have <= 0:
                continue
            rowd[f"{key}_needed_N"] = round(have, 1)
            cap = dr.get(lab) if dr.get(lab) is not None else dr.get("force_N")
            sf = float(dr.get("safety", 1.0))
            if cap is not None and have * sf > float(cap):
                problems.append(f"drive {pn} ({dr.get('model')}): needs {have:.0f} N{' peak' if key == 'peak' else ''}"
                                f"{f' x {sf:g}' if sf != 1 else ''} at the line but gives {float(cap):g} N: a stronger "
                                f"motor, a finer lead / higher ratio, larger joint pulleys or less friction")
        T_pre = float(pairs[pn].get("preload_N", 0.0))
        Ff = out_pairs[pn].get("flexor", {}).get("friction_factor", 1.0)
        Fe = out_pairs[pn].get("extensor", {}).get("friction_factor", 1.0)
        rowd["no_load_drag_N"] = round(T_pre * (Ff - 1 / Fe), 1)       # preload alone, moving, through friction
        drives[pn] = rowd
    return {"pairs": out_pairs, "sheaths": out_sheaths, "matrix_mm_per_rad": matrix, "params": params,
            "loads": loads_out, "drives": drives, "problems": problems, "notes": notes}


# ======================================== N + 1 tendons on spools (TENDONS with "routes") ================
def _poly_length(pts) -> float:
    p = np.asarray(pts, dtype=float)
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


def _lengths(routes_fn, pose: Dict[str, float], names: List[str]) -> np.ndarray:
    r = routes_fn(dict(pose))
    return np.array([_poly_length(r[n]) for n in names])


def moment_arms(routes_fn, pose: Dict[str, float], names: List[str], joints: List[str],
                step_deg: float = 0.5) -> np.ndarray:
    """R[i, j] = dL_i / dq_j in mm per radian at ``pose`` (central difference)"""
    R = np.zeros((len(names), len(joints)))
    for j, q in enumerate(joints):
        hi = dict(pose, **{q: pose[q] + step_deg})
        lo = dict(pose, **{q: pose[q] - step_deg})
        R[:, j] = (_lengths(routes_fn, hi, names) - _lengths(routes_fn, lo, names)) / math.radians(2 * step_deg)
    return R


def _lp(c, A_eq, b_eq, bounds):
    from scipy.optimize import linprog
    r = linprog(c, A_eq=A_eq, b_eq=b_eq, bounds=bounds, method="highs")
    return r if r.status == 0 else None


def force_closure(R: np.ndarray, t_min: float = 1.0):
    """a tension set (every tendon >= t_min) giving zero torque on every joint, or None"""
    m = R.shape[0]
    r = _lp(np.ones(m), R.T, np.zeros(R.shape[1]), [(t_min, None)] * m)
    return None if r is None else r.x


def max_torque(R: np.ndarray, j: int, sign: int, t_lo, t_hi):
    """the largest torque about joint j in direction sign with the other joints at zero torque, tensions in
    [t_lo, t_hi]: (torque N mm, tensions) or (0, None) when the box allows none"""
    m, n = R.shape
    T = -R.T                                      # torque = T @ t
    others = [k for k in range(n) if k != j]
    r = _lp(-sign * T[j], T[others] if others else None, np.zeros(len(others)) if others else None,
            list(zip(t_lo, t_hi)))
    if r is None:
        return 0.0, None
    return float(sign * T[j] @ r.x), r.x


def control_report(spec: dict, base: Dict[str, float]) -> dict:
    """the N + 1 tendon-drive check (TENDONS with a \"routes\" function): see the second half of the module doc"""
    routes_fn = spec["routes"]
    dofs = dict(spec.get("dofs") or {})
    passive = dict(spec.get("passive") or {})
    tend = dict(spec.get("tendons") or {})
    names = list(tend)
    joints = list(dofs)
    t_min = float(spec.get("min_N", 2.0))
    ns = int(spec.get("samples", 3))
    out = {"tendons": {}, "joints": {}, "poses": 0, "problems": [], "notes": []}
    probs = out["problems"]
    if not names or not joints:
        probs.append("TENDONS needs \"tendons\" and \"dofs\"")
        return out
    pose0 = {k: float(base.get(k, 0.0)) for k in list(dofs) + list(passive)}
    try:
        routes0 = routes_fn(dict(pose0))
    except Exception as e:
        probs.append(f"TENDONS routes failed in the modelled pose: {type(e).__name__}: {e}")
        return out
    missing = [n for n in names if n not in routes0]
    if missing:
        probs.append(f"TENDONS routes give no route for {missing}")
        return out

    def pull(n, key):
        t = tend[n]
        return float(t.get(key, 0.0)) * float(t.get("ratio", 1.0)) * float(t.get("eff", 0.9)) / (float(t["spool_r"]) / 1000.0)
    cont = np.array([pull(n, "rated_Nm") for n in names])
    peak = np.array([pull(n, "peak_Nm") or pull(n, "rated_Nm") for n in names])

    if spec.get("poses"):
        poses = [dict(pose0, **{k: float(v) for k, v in p.items()}) for p in spec["poses"]]
    else:
        grids = [np.linspace(float(dofs[q]["range"][0]), float(dofs[q]["range"][1]), ns) for q in joints]
        poses = [dict(pose0, **dict(zip(joints, vals))) for vals in itertools.product(*grids)]
    out["poses"] = len(poses)
    worst_cap = {(q, s): [math.inf, math.inf, None] for q in joints for s in (1, -1)}   # cont, peak, pose
    need_peak = np.zeros(len(names))
    unclosed = []
    arms = {}
    for p in poses:
        R = moment_arms(routes_fn, p, names, joints)
        key = tuple(round(float(p[q]), 1) for q in joints)
        arms[key] = R
        tc = force_closure(R, 1.0)
        if tc is None:
            unclosed.append(key)
        for j, q in enumerate(joints):
            req = dofs[q].get("torque_Nmm", 0.0)
            req = list(req) if isinstance(req, (list, tuple)) else [req, req]
            when = dofs[q].get("when") or {}             # the torque is asked only in these poses ({"MCP": [0, 30]})
            if any(not (float(lo_) - 1e-6 <= p.get(k_, 0.0) <= float(hi_) + 1e-6) for k_, (lo_, hi_) in when.items()):
                continue
            for s, rq in ((1, req[0]), (-1, req[1])):
                c, _ = max_torque(R, j, s, [t_min] * len(names), list(cont))
                pk, tp = max_torque(R, j, s, [t_min] * len(names), list(peak))
                w = worst_cap[(q, s)]
                if c < w[0]:
                    w[0], w[2] = c, key
                w[1] = min(w[1], pk)
                if rq and tp is not None and pk >= rq:   # the tensions that just give the required torque
                    r2 = _lp(np.ones(len(names)), np.vstack([-R.T]), np.array([s * rq if k == j else 0.0 for k in range(len(joints))]),
                             [(t_min, None)] * len(names))
                    if r2 is not None:
                        need_peak = np.maximum(need_peak, r2.x)
    out["joints"] = {}
    for j, q in enumerate(joints):
        req = dofs[q].get("torque_Nmm", 0.0)
        req = list(req) if isinstance(req, (list, tuple)) else [req, req]
        row = {"range": list(dofs[q]["range"])}
        for s, rq, lab in ((1, req[0], "+"), (-1, req[1], "-")):
            c, pk, at = worst_cap[(q, s)]
            row[lab] = {"need_Nmm": rq, "continuous_Nmm": round(c, 1), "peak_Nmm": round(pk, 1),
                        "worst_pose": dict(zip(joints, at)) if at else None}
            if rq and pk < rq:
                probs.append(f"tendons cannot give {q} {rq:g} N mm in the {lab} direction: {pk:.0f} N mm at the motors' "
                             f"peak in the pose {dict(zip(joints, at)) if at else '?'} ({c:.0f} continuous). Larger moment "
                             f"arms for the tendons pulling that way, a higher ratio or a smaller spool")
            elif rq and c < rq:
                out["notes"].append(f"{q} {lab}: {rq:g} N mm needs more than the continuous pull ({c:.0f} N mm) in "
                                    f"{dict(zip(joints, at))}: peak only")
        out["joints"][q] = row
    if unclosed:
        probs.append(f"the tendons do not control every joint in {len(unclosed)} of {len(poses)} poses (no tension set "
                     f"with every tendon taut holds zero torque), e.g. {dict(zip(joints, unclosed[0]))}: a direction of "
                     f"some joint has nothing pulling it. {len(joints)} joints need at least {len(joints) + 1} tendons, "
                     f"and their moment arms must oppose: check that every joint has tendons on both sides of its axis "
                     f"in every pose")
    R0 = moment_arms(routes_fn, pose0, names, joints)
    out["moment_arms_mm"] = {n: {q: round(float(R0[i, j]), 2) for j, q in enumerate(joints)} for i, n in enumerate(names)}
    tc0 = force_closure(R0, 1.0)
    if tc0 is not None:
        out["internal_tension_ratio"] = {n: round(float(v / tc0.min()), 2) for n, v in zip(names, tc0)}

    # excursion: driven grid, then each passive joint over its range
    L = np.array([_lengths(routes_fn, p, names) for p in poses])
    L0 = _lengths(routes_fn, pose0, names)
    for k, pq in enumerate(passive):
        rng = passive[pq].get("range") or [0, 0]
        cp = []
        for v in np.linspace(float(rng[0]), float(rng[1]), 9):
            cp.append(_lengths(routes_fn, dict(pose0, **{pq: v}), names) - L0)
        cp = np.array(cp)
        worst = np.abs(cp).max(axis=0)
        lim = float(passive[pq].get("max_coupling_mm", spec.get("max_coupling_mm", 1.0)))
        out.setdefault("coupling_mm", {})[pq] = {n: round(float(worst[i]), 2) for i, n in enumerate(names)}
        bad = [n for i, n in enumerate(names) if worst[i] > lim]
        if bad and not passive[pq].get("compensated"):
            probs.append(f"{pq} changes the length of {', '.join(f'{n} by {worst[names.index(n)]:.1f} mm' for n in bad)} "
                         f"over {rng} (limit {lim:g}): the fingers move when it moves. Route the tendons closer to "
                         f"its axis (through the axis line, guides close on both sides), or have the controller "
                         f"compensate it and declare \"compensated\": True")
        L = np.vstack([L, L0 + cp])
    exc = L.max(axis=0) - L.min(axis=0)
    for i, n in enumerate(names):
        t = tend[n]
        r = float(t["spool_r"])
        row = {"excursion_mm": round(float(exc[i]), 1), "spool_turns": round(float(exc[i]) / (2 * math.pi * r), 2),
               "motor_turns": round(float(exc[i]) / (2 * math.pi * r) * float(t.get("ratio", 1.0)), 2),
               "continuous_N": round(float(cont[i]), 1), "peak_N": round(float(peak[i]), 1),
               "worst_need_N": round(float(need_peak[i]), 1), "actuator": t.get("actuator")}
        out["tendons"][n] = row
        if t.get("travel_mm") is not None and exc[i] > float(t["travel_mm"]):
            probs.append(f"tendon {n} moves {exc[i]:.1f} mm over the joint ranges but its spool takes up "
                         f"{float(t['travel_mm']):g} mm: a longer drum or a bigger spool")
        if t.get("break_N") and peak[i] > float(t["break_N"]) / 3.0:
            probs.append(f"tendon {n}: the motor's peak pull {peak[i]:.0f} N is over a third of its breaking load "
                         f"{float(t['break_N']):g} N: a stronger line, or a firmware current limit (declare peak_Nm)")
    # speed: the fastest each joint can move with the slowest tendon that must reel in
    for j, q in enumerate(joints):
        sp = []
        for i, n in enumerate(names):
            if abs(R0[i, j]) > 0.2:
                t = tend[n]
                v = float(t.get("speed_rpm", 0)) / 60.0 / float(t.get("ratio", 1.0)) * 2 * math.pi * float(t["spool_r"])
                sp.append(math.degrees(v / abs(R0[i, j])))
        if sp:
            out["joints"][q]["speed_dps"] = round(min(sp), 0)
    return out
