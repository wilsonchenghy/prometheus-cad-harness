"""Any harness design as a SolidCraft design: every part an exact body, and its motion recovered as SolidCraft Move
features driven by the program's MOTION parameters, so the design opens, poses and edits in SolidCraft.

    python -m cad_bench.sc_import PROGRAM.py OUT.sc [--check 3] [--twin]

How the motion is recovered (no declarations needed): the program is built at its modelled pose and at two more
values of each MOTION parameter; each part's rigid move between them is read off its vertices, edge and face middles
(``scraft._rigid``). A move that is a turn about a fixed axis (plus, for a screw, a slide along it) growing linearly
with the parameter becomes one Move feature per parameter and group of parts, its angle an expression of the
parameter (``(ABAD - 0) * 1 deg``); a pure slide likewise. Parameters are applied distal first (fewest parts moved
first), each about its axis in the modelled pose, as a serial chain composes. A part that changes shape with a
parameter (a cable routed per pose, a spring) cannot be a Move: it is listed under ``flex`` and stays as modelled.

``--check N``: N random poses (every parameter at once) built by the program and by SolidCraft, every rigid part
compared (volume, bounding box, centre of mass); the report says how far apart.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "occ_services"))
sys.path.insert(0, str(HERE.parent))
import numpy as np                                               # noqa: E402
import scraft                                                    # noqa: E402


def _motions(ns) -> list:
    m = ns.get("MOTION")
    ms = m if isinstance(m, list) else ([m] if isinstance(m, dict) else [])
    return [x for x in ms if isinstance(x, dict) and x.get("param")]


def _axis_angle(R):
    """(unit axis, angle rad) of a rotation"""
    ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
    if ang < 1e-9:
        return None, 0.0
    if abs(ang - math.pi) < 1e-6:
        w, V = np.linalg.eigh((R + np.eye(3)) / 2.0)
        u = V[:, int(np.argmax(w))]
    else:
        u = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * math.sin(ang))
    return u / np.linalg.norm(u), ang


def _screw(R, t):
    """a rigid move as (axis unit u, a point on the axis p, angle rad, slide along u mm); a pure slide: (None, None,
    0, t vector)"""
    u, ang = _axis_angle(R)
    if u is None:
        return None, None, 0.0, t
    slide = float(t @ u)
    t_perp = t - slide * u
    p, *_ = np.linalg.lstsq(np.eye(3) - R, t_perp, rcond=None)        # the axis point nearest the origin
    p = p - (p @ u) * u
    return u, p, ang, slide


def _moves(base_pts, pose_pts):
    m = scraft._rigid(base_pts, pose_pts, tol=1e-6)
    return m


_ROUTES: dict = {}                                  # id(shape) -> (route points, od), for the run being read


def _run(prog: str, values: dict):
    """the program at ``values`` with pcad.cable recorded: {part name: (route Nx3, od)} for every part that is a cable"""
    from cad_bench.sc_compare import run_program
    import pcad
    orig = pcad.cable

    def rec(route, od=3.0, *a, **k):
        out = orig(route, od, *a, **k)
        opts = dict(zip(("bend_r", "smooth"), a)) | {q: k[q] for q in ("bend_r", "smooth") if q in k}
        _ROUTES[id(out)] = (np.array([[float(c) for c in q] for q in route]), float(od), opts)
        return out
    _ROUTES.clear()
    pcad.cable = rec
    try:
        ns = run_program(prog, values)
    finally:
        pcad.cable = orig
    routes = {n: _ROUTES[id(sh)] for n, sh in (ns.get("parts") or {}).items() if id(sh) in _ROUTES}
    _ROUTES.clear()
    return ns, routes


def _nest_order(prog, ns0, parts0, rec, params, log=print) -> list:
    """the parameters in the order their Moves apply, distal (carried) first. Two that move the same part are a
    gimbal or a chain: the program is run with both moved and the part's points compared with each nesting (one
    turned first about its modelled-pose axis, then the other) - the order that lands them is the one; the rest by
    how many parts each moves (fewer: more distal). Counting alone tied on the game controller's two-axis sticks and
    nested them the wrong way (0.12 mm off at combined poses, Nov 29)."""
    count = lambda q: sum(len(g["parts"]) for g in rec[q]["groups"])
    order = sorted(params, key=count)
    ms = {m["param"]: m for m in _motions(ns0)}
    pos = {q: i for i, q in enumerate(order)}
    for i, p in enumerate(params):
        for q in params[i + 1:]:
            gp = {n: g for g in rec[p]["groups"] if "axis" in g for n in g["parts"]}
            gq = {n: g for g in rec[q]["groups"] if "axis" in g for n in g["parts"]}
            both = [n for n in gp if n in gq and n in parts0]
            if not both:
                continue
            n = max(both, key=lambda k: len(scraft._vertices(parts0[k])))
            vals = {}
            for r in (p, q):
                lo, hi = (ms[r].get("range") or [rec[r]["base"] - 1, rec[r]["base"] + 1])[:2]
                vals[r] = rec[r]["base"] + 0.3 * (float(hi) - float(lo))
            nsv, _ = _run(prog, vals)
            B = scraft._vertices(nsv["parts"][n])
            A = scraft._vertices(parts0[n])
            if B.shape != A.shape:
                continue
            dp, dq = vals[p] - rec[p]["base"], vals[q] - rec[q]["base"]
            p_first = np.abs(np.array([_turn(_turn(x, gp[n], dp), gq[n], dq) for x in A]) - B).max()
            q_first = np.abs(np.array([_turn(_turn(x, gq[n], dq), gp[n], dp) for x in A]) - B).max()
            inner, outer = (p, q) if p_first < q_first else (q, p)
            if pos[inner] > pos[outer]:                      # swap them into the order the program nests them
                order.remove(inner)
                order.insert(order.index(outer), inner)
                pos = {r: k for k, r in enumerate(order)}
            log(f"  {inner} rides {outer} ({n}: {min(p_first, q_first):.1e} mm that way, "
                f"{max(p_first, q_first):.1e} mm the other)")
    return order


def _turn(x, g, dv):
    """point x turned by group g's move for a parameter change dv"""
    u, o = np.asarray(g["axis"]), np.asarray(g["origin"])
    a = math.radians(g["deg_per"] * dv)
    d = x - o
    c, sn = math.cos(a), math.sin(a)
    return o + c * d + sn * np.cross(u, d) + (1 - c) * (u @ d) * u + g["slide_per"] * dv * u


def recover(prog: str, ns0: dict, parts0: dict, log=print, routes0: dict = None) -> dict:
    """{param: {"base", "unit", "groups": [{"parts", "axis", "origin", "deg_per", "mm_per", "slide"}]}, "flex": [...]}"""
    from cad_bench.sc_compare import run_program
    pts0 = {n: scraft._vertices(s) for n, s in parts0.items() if hasattr(s, "wrapped")}
    out, flex = {}, set()
    for m in _motions(ns0):
        p = m["param"]
        base = float(ns0.get(p, 0.0))
        lo, hi = (m.get("range") or [base - 1.0, base + 1.0])[:2]
        span = float(hi) - float(lo)
        tries = [v for v in (base + 0.37 * span, base - 0.23 * span, base + 0.11 * span) if float(lo) <= v <= float(hi)]
        tries = tries[:2] if len(tries) >= 2 else [base + 0.37 * span, base + 0.11 * span]
        poses, pose_routes = [], []
        for v in tries:
            nsv, rts = _run(prog, {p: v})
            poses.append((v, {n: scraft._vertices(s) for n, s in nsv["parts"].items() if hasattr(s, "wrapped")}))
            pose_routes.append(rts)
        groups = {}
        for n, A in pts0.items():
            lin = []
            for v, P in poses:
                B = P.get(n)
                if B is None:
                    lin = None
                    break
                if B.shape == A.shape and np.abs(A - B).max() < 1e-7 * max(1.0, float(np.ptp(A, axis=0).max())):
                    lin.append((v, None))
                    continue
                r = _moves(A, B)
                if r is None:
                    lin = None
                    break
                lin.append((v, _screw(*r)))
            if lin is None:
                flex.add(n)
                continue
            if all(s is None for _, s in lin):
                continue                                     # this parameter does not move it
            (v1, s1), (v2, s2) = lin[0], lin[1]
            if s1 is None or s2 is None:
                flex.add(n)
                continue
            d1, d2 = v1 - base, v2 - base
            if s1[0] is None and s2[0] is None:              # a slide
                k1, k2 = np.asarray(s1[3]) / d1, np.asarray(s2[3]) / d2
                if np.abs(k1 - k2).max() > 1e-6 * max(1.0, np.abs(k1).max()):
                    flex.add(n)
                    continue
                key = ("slide", tuple(np.round(k1, 9)))
                groups.setdefault(key, {"parts": [], "mm_per": [float(x) for x in k1]})["parts"].append(n)
                continue
            if s1[0] is None or s2[0] is None:
                flex.add(n)
                continue
            u1, u2 = s1[0], s2[0] if s2[0] @ s1[0] > 0 else -s2[0]
            a2 = s2[2] if s2[0] @ s1[0] > 0 else -s2[2]
            sl2 = s2[3] if s2[0] @ s1[0] > 0 else -s2[3]
            k_ang1, k_ang2 = s1[2] / d1, a2 / d2
            k_sl1, k_sl2 = s1[3] / d1, sl2 / d2
            same_axis = np.abs(u1 - u2).max() < 1e-6 and np.linalg.norm(np.cross(s1[1] - s2[1], u1)) < 1e-4
            if not same_axis or abs(k_ang1 - k_ang2) > 1e-6 * max(1e-3, abs(k_ang1)) or abs(k_sl1 - k_sl2) > 1e-6:
                flex.add(n)                                   # not one fixed axis, or not linear in the parameter
                continue
            key = ("turn", tuple(np.round(u1, 7)), tuple(np.round(s1[1], 5)), round(k_ang1, 10), round(k_sl1, 9))
            g = groups.setdefault(key, {"parts": [], "axis": [float(x) for x in u1], "origin": [float(x) for x in s1[1]],
                                        "deg_per": math.degrees(k_ang1), "slide_per": float(k_sl1)})
            g["parts"].append(n)
        gl = list(groups.values())
        cables = {}                                          # a cable's route points: which group carries each
        for c, (R0, od, *_) in (routes0 or {}).items():
            att = []
            for j, x0 in enumerate(R0):
                pick = "none"
                for (v, _), rts in zip(poses, pose_routes):
                    R = rts.get(c, (None,))[0]
                    if R is None or R.shape != R0.shape:
                        pick = None
                        break
                    x = R[j]
                    if np.abs(x - x0).max() < 1e-6:
                        cand = "fixed"
                    else:
                        cand = next((gi for gi, g in enumerate(gl) if "axis" in g
                                     and np.abs(_turn(x0, g, v - base) - x).max() < 1e-5), None)
                    if cand is None or (pick not in ("none", cand)):
                        pick = None
                        break
                    pick = cand
                if pick is None:
                    att = None
                    break
                att.append(None if pick in ("fixed", "none") else pick)
            cables[c] = att
        out[p] = {"base": base, "unit": m.get("unit"), "groups": gl, "cables": cables}
        log(f"  {p}: {sum(len(g['parts']) for g in groups.values())} parts move, in {len(groups)} group(s)")
    posable = {}                                             # cables every route point of which rides a group
    for c, (R0, od, *opts) in (routes0 or {}).items():
        if c in flex and all(out[p]["cables"].get(c) is not None for p in out):
            posable[c] = {"route": R0.tolist(), "od": od, "attach": {p: out[p]["cables"][c] for p in out},
                          "opts": (opts or [{}])[0]}
    for p in out:                                            # a flex part is left as modelled by every parameter
        for g in out[p]["groups"]:
            g["parts"] = [n for n in g["parts"] if n not in flex]
    out["flex"] = sorted(n for n in flex if n not in posable)
    out["cables"] = posable
    return out


SKIP_DECL = {"PARTS", "RESULT"}
CARRIED: list = []                                  # the names the last _declarations carried


def _declarations(ns: dict, params, prog: str = None) -> tuple:
    """the program's declarations (top-level UPPERCASE names) that are plain data, as the text of
    ``<design>.harness.py`` (``studio_view design.sc`` / ``agent_build design.sc`` read it), and the names left out"""
    import pprint
    lines = [f"# Declarations carried over from the program by sc_import (plain data at its modelled pose). The MOTION",
             f"# parameters ({', '.join(params) or 'none'}) are the design's own: the program written for the .sc sets them."]
    skipped = []
    CARRIED.clear()
    own = None
    if prog:                                                # the program's own top-level names, not its imports'
        import ast
        own = set()
        for node in ast.parse(Path(prog).read_text()).body:
            for t in (node.targets if isinstance(node, ast.Assign) else [node.target] if isinstance(node, (ast.AnnAssign, ast.AugAssign)) else []):
                for e in ([t] if isinstance(t, ast.Name) else getattr(t, "elts", [])):
                    if isinstance(e, ast.Name):
                        own.add(e.id)
    for k, v in ns.items():
        if own is not None and k not in own:
            continue
        if not k.isupper() or k.startswith("_") or k in SKIP_DECL or k in params or callable(v) or type(v).__module__ == "module":
            continue
        try:
            json.dumps(v)
        except (TypeError, ValueError):
            if isinstance(v, (dict, list, tuple, int, float, str, bool)) or v is None:
                skipped.append(k)
            continue
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            continue                                        # a dimension constant, not a declaration
        if isinstance(v, str) and k not in ("INTENT", "PROCESS", "ROOT", "STYLE"):
            continue
        lines.append(f"{k} = {pprint.pformat(v, width=118, compact=True)}")
        CARRIED.append(k)
    return "\n".join(lines) + "\n", skipped


def pose_table(prog: str, ns0: dict, flex: list, out_sc: str, params: list, log=print, decl: list = ()) -> dict:
    """the program at every pose the harness's MOTION sweep checks (kinematics._pose_values: one parameter moved,
    the others at the modelled pose): its OUTPUTS there, and each flex part's shape there, kept as BREP beside the
    design (``<design>.poses/``). The program written for the .sc looks the current pose up, so per-pose outputs
    and the parts that change shape (a squeezed gasket, a cable no joint carries) are checked as the program has
    them; in SolidCraft those parts show the modelled pose."""
    from build123d import export_brep
    from kinematics import _pose_values
    root = Path(str(out_sc) + ".poses")
    table = {}
    for m in _motions(ns0):
        p = m["param"]
        if p not in params:
            continue
        for v in _pose_values(m):
            nsv, _ = _run(prog, {p: v})
            key = f"{p}={v!r}"
            ent = {"outputs": nsv.get("OUTPUTS") if isinstance(nsv.get("OUTPUTS"), dict) else None, "flex": {}}
            try:
                json.dumps(ent["outputs"])
            except (TypeError, ValueError):
                ent["outputs"] = None
            for k in decl:                               # a declaration the program computes per pose (its
                if k == "OUTPUTS" or k not in nsv:           # TENDONS' routes): its value there, where it differs
                    continue
                try:
                    if json.dumps(nsv[k], sort_keys=True) != json.dumps(ns0.get(k), sort_keys=True):
                        ent.setdefault("decl", {})[k] = nsv[k]
                except (TypeError, ValueError):
                    pass
            for n in flex:
                sh = (nsv.get("parts") or {}).get(n)
                if sh is None or not hasattr(sh, "wrapped"):
                    continue
                f = root / f"{p}_{len(table)}" / f"{n}.brep"
                f.parent.mkdir(parents=True, exist_ok=True)
                export_brep(sh, str(f))
                ent["flex"][n] = str(f.relative_to(root.parent))
            table[key] = {"param": p, "value": v, **ent}
    per = sorted({k for e in table.values() for k in e.get("decl", {})})
    log(f"  pose table: {len(table)} poses (outputs{', ' + str(len(flex)) + ' flex parts' if flex else ''}"
        f"{', per pose: ' + ', '.join(per) if per else ''})")
    return table


OBJ_CODE = '''
# ---- declarations that are objects (a pcad Board), kept as the program made them (sc_import) ----
import os as _os
import pickle as _pickle
globals().update(_pickle.loads(open(_os.path.join(_os.path.dirname(SC), _os.path.basename(SC) + ".decl.pkl"), "rb").read()))
'''


POSE_CODE = '''
# ---- the program's own values at the poses its MOTION sweep checks (sc_import.pose_table) ----
def _pose_lookup(_table, _bases):
    _moved = [(_p, globals().get(_p)) for _p, _b in _bases.items() if abs(float(globals().get(_p, _b)) - _b) > 1e-9]
    if len(_moved) != 1:
        return None
    _p, _v = _moved[0]
    return next((e for e in _table.values() if e["param"] == _p and abs(e["value"] - float(_v)) < 1e-6), None)


_pose = _pose_lookup(POSE_TABLE, POSE_BASES)
if _pose is not None:
    if _pose.get("outputs") is not None:
        OUTPUTS = _pose["outputs"]
    globals().update(_pose.get("decl") or {})
    from build123d import import_brep as _import_brep
    import os as _os
    for _n, _f in (_pose.get("flex") or {}).items():
        _sh = _import_brep(_os.path.join(_os.path.dirname(SC), _f))
        _sh.label = getattr(parts.get(_n), "label", "") or ""
        parts[_n] = _sh
    result = Compound(children=list(parts.values()))
'''


def _n(x) -> str:
    """a number as SolidCraft reads it: a plain float's repr (numpy 2's repr of a float64 is "np.float64(1.5)", which
    is no expression: the QDD quadruped's cable points were refused, Nov 29)"""
    return repr(float(x))


def _rot_params(d, p, gi, g, base) -> str:
    """group g's turn (and slide) as parameters of the design: _R_<p>_<gi>_<i><j>, the 9 entries of its rotation
    (Rodrigues, of the parameter p's move from base), and _S_<p>_<gi> its slide (mm) - a cable point carried by
    several joints then names them, instead of nesting each joint's whole formula in the next (three nested levels
    on the QDD quadruped's leg passed SolidCraft's 4096-character limit for an expression, Nov 29). Returns the stem."""
    stem = f"_R_{p}_{gi}"
    u = [float(x) for x in g["axis"]]
    a = f"((({p}) - ({_n(base)})) * ({_n(g['deg_per'])}) * 1 deg)"
    c, s, t = f"cos{a}", f"sin{a}", f"(1 - cos{a})"
    sk = [[None, -u[2], u[1]], [u[2], None, -u[0]], [-u[1], u[0], None]]
    for i in range(3):
        for j in range(3):
            parts = [f"{t} * ({_n(u[i] * u[j])})"]
            if i == j:
                parts.insert(0, c)
            else:
                parts.append(f"{s} * ({_n(sk[i][j])})")
            d.param(f"{stem}_{i}{j}", " + ".join(parts), unit="")
    d.param(f"_S_{p}_{gi}", f"(({p}) - ({_n(base)})) * ({_n(g['slide_per'])}) * 1 mm")
    return stem


def _turn_expr_p(e, g, p, gi):
    """the expressions e (x, y, z in mm) turned by group g's move, through its _R_ / _S_ parameters"""
    o, u = [float(x) for x in g["origin"]], [float(x) for x in g["axis"]]
    stem = f"_R_{p}_{gi}"
    dd = [f"(({e[j]}) - ({_n(o[j])} mm))" for j in range(3)]
    out = []
    for i in range(3):
        row = " + ".join(f"{stem}_{i}{j} * {dd[j]}" for j in range(3))
        sl = f" + _S_{p}_{gi} * ({_n(u[i])})" if abs(g["slide_per"]) > 1e-12 else ""
        out.append(f"({_n(o[i])} mm) + {row}{sl}")
    return out


def _turn_expr(e, g, p, base):
    """the expressions e (x, y, z, in mm) turned by group g's move as parameter p moves from base (Rodrigues)"""
    u, o = [float(x) for x in g["axis"]], [float(x) for x in g["origin"]]
    a = f"((({p}) - ({_n(base)})) * ({_n(g['deg_per'])}) * 1 deg)"
    c, sn = f"cos{a}", f"sin{a}"
    dd = [f"(({e[i]}) - ({o[i]!r} mm))" for i in range(3)]
    ud = " + ".join(f"({u[i]!r}) * {dd[i]}" for i in range(3))
    cr = [f"(({u[1]!r}) * {dd[2]} - ({u[2]!r}) * {dd[1]})", f"(({u[2]!r}) * {dd[0]} - ({u[0]!r}) * {dd[2]})",
          f"(({u[0]!r}) * {dd[1]} - ({u[1]!r}) * {dd[0]})"]
    sl = f" + (({p}) - ({_n(base)})) * ({_n(g['slide_per'])}) * ({u[0]!r}) * 1 mm" if abs(g["slide_per"]) > 1e-12 else ""
    out = []
    for i in range(3):
        sli = sl.replace(f"({u[0]!r}) * 1 mm", f"({u[i]!r}) * 1 mm") if sl else ""
        out.append(f"({o[i]!r} mm) + {c} * {dd[i]} + {sn} * {cr[i]} + (1 - {c}) * ({ud}) * ({u[i]!r}){sli}")
    return out


def build(prog: str, out_sc: str, log=print) -> dict:
    from cad_bench.sc_compare import run_program
    import scdesign
    t0 = time.time()
    ns0, routes0 = _run(prog, {})
    parts0 = {n: s for n, s in (ns0.get("parts") or {}).items() if hasattr(s, "wrapped")}
    log(f"{prog}: {len(parts0)} parts, {len(routes0)} cables ({time.time() - t0:.1f} s)")
    t = time.time()
    rec = recover(prog, ns0, parts0, log, routes0)
    cables = rec.pop("cables")
    log(f"  motion recovered in {time.time() - t:.1f} s; cables that follow the joints: {sorted(cables)}; "
        f"flex (left as modelled): {rec['flex']}")
    t = time.time()
    d = scdesign.Design()
    d.keep_exact = True
    params = [p for p in rec if p != "flex"]
    for p in params:
        d.param(p, float(rec[p]["base"]), unit="", comment=f"MOTION ({rec[p]['unit'] or 'unitless'})")
    for i, (n, s) in enumerate(parts0.items()):
        if n not in cables:
            ti = time.time()
            d.shape(n, s, probe=True)
            if time.time() - ti > 20:                        # (which part a long import spends its time on)
                log(f"  part {i + 1} / {len(parts0)} {n}: {time.time() - ti:.0f} s into SolidCraft")
    order = _nest_order(prog, ns0, parts0, rec, params, log)                                 # distal first
    for p in order:
        b = rec[p]["base"]
        for g in rec[p]["groups"]:
            if not g["parts"]:
                continue
            if "mm_per" in g:
                d.move(g["parts"], translate=[f"({p} - ({_n(b)})) * ({_n(k)}) * 1 mm" for k in g["mm_per"]])
                continue
            d.move(g["parts"], axis=g["axis"], angle=f"({p} - ({_n(b)})) * ({_n(g['deg_per'])}) * 1 deg",
                   origin=g["origin"])
            if abs(g["slide_per"]) > 1e-12:
                d.move(g["parts"], translate=[f"({p} - ({_n(b)})) * ({_n(g['slide_per'] * c)}) * 1 mm" for c in g["axis"]])
    rot_made = set()
    for c, info in cables.items():                           # a cable whose ends ride the joints: its route as
        def at(x0, j):                                       # expressions of the parameters (each point moved by
            e = [f"({float(x0[i])!r} mm)" for i in range(3)]  # the groups that carry it, in the Moves' order)
            for p in order:
                gi = info["attach"][p][j]
                if gi is not None:
                    if (p, gi) not in rot_made:
                        _rot_params(d, p, gi, rec[p]["groups"][gi], rec[p]["base"])
                        rot_made.add((p, gi))
                    e = _turn_expr_p(e, rec[p]["groups"][gi], p, gi)
            return e
        runs = _cable_runs(info)                             # straight runs and rounded corners (pcad's bends)
        sk = d.tmp("route")
        d.run("sketch.create3d", name=sk)
        curves, plain, seen = [], [], set()

        def hold(ref, x0, j):                                # a point naming no parameter is not held: fix it
            if all(info["attach"][p][j] is None for p in order):
                key = tuple(round(float(v), 9) for v in x0)
                if key not in seen:
                    seen.add(key)
                    plain.append(ref)
        for kind, P, J in runs:
            if kind == "line":
                made = d.run("sketch.line3d", points=[at(x, j) for x, j in zip(P, J)])
                ws = (made or {}).get("curves") or []        # (its wires: one per leg)
                for k, (x, j) in enumerate(zip(P, J)):
                    hold(f"{ws[0]}.start" if k == 0 else f"{ws[k - 1]}.end", x, j)
            else:
                made = d.run("sketch.arc3d", start=at(P[0], J[0]), through=at(P[1], J[1]), end=at(P[2], J[2]))
                ws = (made or {}).get("curves") or []
                for ref, x, j in zip(("start", "through", "end"), P, J):
                    hold(f"{ws[0]}.{ref}", x, j)
            curves += ws
        if plain:
            d.run("sketch.constraint.fix", entities=plain, fixed=True)
        dof = (d.s.execute("sketch.solve") or {}).get("dof")
        if dof not in (0, None):
            raise scraft.SolidCraftError(f"{c}: its route sketch is left with {dof} degrees of freedom")
        d.run("sketch.finish")
        d.run("solid.pipe", path_sketch=sk, path=curves, diameter=f"{info['od']!r} mm", body_name=c)
    d.save(out_sc)
    d.close()
    log(f"  {out_sc}: written in {time.time() - t:.1f} s")
    decl, skipped = _declarations(ns0, params, prog)
    objs = {}                                                # declarations that are objects, not plain data (a
    for k in list(skipped):                                  # pcad Board in PCBS: its nets, copper and checks):
        try:                                                 # kept as they are, pickled beside the design
            import pickle
            pickle.loads(pickle.dumps(ns0[k]))
            objs[k] = ns0[k]
        except Exception:                                    # noqa: BLE001  (a shape, a lambda: left out)
            continue
    if objs:
        import pickle
        Path(str(out_sc) + ".decl.pkl").write_bytes(pickle.dumps(objs))
        decl += OBJ_CODE
        skipped = [k for k in skipped if k not in objs]
        log(f"  declarations carried as objects ({Path(str(out_sc)).name}.decl.pkl): {sorted(objs)}")
    table = pose_table(prog, ns0, rec["flex"], out_sc, params, log, decl=list(CARRIED))
    if table:
        import pprint
        decl += ("\nPOSE_BASES = " + repr({p: rec[p]["base"] for p in params}) + "\nPOSE_TABLE = "
                 + pprint.pformat(table, width=118, compact=True) + "\n" + POSE_CODE)
    Path(str(out_sc)[:-3] + ".harness.py").write_text(decl)
    meta = {"program": str(Path(prog).resolve()), "params": {p: {k: v for k, v in rec[p].items()} for p in params},
            "flex": rec["flex"], "order": order, "declarations_skipped": skipped, "declarations_objects": sorted(objs), "cables": sorted(cables)}
    if skipped:
        log(f"  declarations not carried (not plain data, computed by the program): {skipped}")
    Path(str(out_sc) + ".import.json").write_text(json.dumps(meta, indent=1))
    return meta


def _cable_runs(info: dict) -> list:
    """a posable cable's centre line as pcad.cable builds it (near points merged, straight-through points dropped,
    every corner rounded to its bend radius, limited per route): [("line", points, route indices) |
    ("arc", (start, through, end), route indices)]. A corner is rounded only where it and both its neighbours ride
    the same groups for every parameter (the bend then turns with them, exactly); a corner across a joint stays a
    sharp corner (it would bend differently at each pose). Smooth (``smooth=True``) routes are drawn through their
    points as straight runs."""
    import pcad
    R = [tuple(map(float, q)) for q in info["route"]]
    idx = [0]                                                # pcad's merge of near-coincident points
    for i, q in enumerate(R[1:], 1):
        if math.dist(q, R[idx[-1]]) > 0.1:
            idx.append(i)
        elif i == len(R) - 1 and len(idx) > 1:
            idx[-1] = i
    opts = info.get("opts") or {}
    od = info["od"]
    if len(idx) > 2 and not opts.get("smooth"):
        keep = pcad._simplify([R[i] for i in idx], 0.02 * od)
        sub = [idx[k] for k, q in enumerate([R[i] for i in idx]) if any(q == tuple(map(float, x)) for x in keep)]
        idx = sub if len(sub) >= 2 else [idx[0], idx[-1]]
    P = [np.array(R[i]) for i in idx]
    r = float(opts.get("bend_r") if opts.get("bend_r") is not None else 2.0 * od)
    for a, b, c in zip(P, P[1:], P[2:]):
        u, v = a - b, c - b
        if np.linalg.norm(u) < 1e-6 or np.linalg.norm(v) < 1e-6:
            continue
        ang = math.degrees(math.acos(max(-1.0, min(1.0, u @ v / np.linalg.norm(u) / np.linalg.norm(v)))))
        if ang < 179.0:
            r = min(r, 0.45 * min(np.linalg.norm(u), np.linalg.norm(v)) * math.tan(math.radians(ang) / 2))
    r = max(r, 0.2)
    same = lambda i, j: all(info["attach"][p][i] == info["attach"][p][j] for p in info["attach"])
    runs, cur = [], ([P[0]], [idx[0]])
    for k in range(1, len(P) - 1):
        a, b, c = P[k - 1], P[k], P[k + 1]
        u, v = (a - b) / np.linalg.norm(a - b), (c - b) / np.linalg.norm(c - b)
        th = math.acos(max(-1.0, min(1.0, float(u @ v))))
        if opts.get("smooth") or th > math.radians(179.0) or not (same(idx[k - 1], idx[k]) and same(idx[k], idx[k + 1])):
            cur[0].append(b)
            cur[1].append(idx[k])
            continue
        dd = r / math.tan(th / 2)
        w = (u + v) / np.linalg.norm(u + v)
        t1, t2 = b + dd * u, b + dd * v
        m = b + w * (r / math.sin(th / 2) - r)
        cur[0].append(t1)
        cur[1].append(idx[k])
        runs.append(("line", cur[0], cur[1]))
        runs.append(("arc", (t1, m, t2), (idx[k],) * 3))
        cur = ([t2], [idx[k]])
    cur[0].append(P[-1])
    cur[1].append(idx[-1])
    runs.append(("line", cur[0], cur[1]))
    return runs


def _inertia_apart(a, b) -> float:
    """how far apart two placements of one solid are by their second moments about the world origin (mm): the
    largest difference of the inertia tensors, divided by the mass and the radius of gyration"""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    ms = []
    for s in (a, b):
        g = GProp_GProps()
        BRepGProp.VolumeProperties_s(s.wrapped, g)
        c = g.CentreOfMass()
        M = g.MatrixOfInertia()                          # about the centre: add the centre's own term
        m = g.Mass()
        r = [c.X(), c.Y(), c.Z()]
        T = [[M.Value(i + 1, j + 1) + m * ((sum(x * x for x in r) if i == j else 0.0) - r[i] * r[j])
              for j in range(3)] for i in range(3)]
        ms.append((m, T))
    (m, Ta), (_, Tb) = ms
    if m <= 0:
        return float("inf")
    rg = max(math.sqrt(abs(Ta[0][0] + Ta[1][1] + Ta[2][2]) / (2 * m)), 1e-9)
    return max(abs(Ta[i][j] - Tb[i][j]) for i in range(3) for j in range(3)) / (m * 2 * rg)


def _apart(a, b) -> float:
    """how far two placements of one part are apart (mm): their bounding boxes' corners and centres of mass (a STEP
    round trip keeps the shape but not the order of its vertices, so they are not compared one by one); a volume
    that differs reads as infinitely far"""
    from build123d import CenterOf
    try:
        if abs(a.volume - b.volume) > 1e-4 * max(1.0, abs(a.volume)):
            return float("inf")
        ba, bb = a.bounding_box(), b.bounding_box()
        d = max(abs(x - y) for x, y in zip([*ba.min, *ba.max], [*bb.min, *bb.max]))
        com = (a.center(CenterOf.MASS) - b.center(CenterOf.MASS)).length
        if d > 1e-3:                                     # OCC's box of a swept B-spline is not tight, and not the
            d = _inertia_apart(a, b)                     # same for the same surface written twice (the 5-inch quad's
        return max(d, com)                               # battery lead: 0.31 mm, its centre the same to 1e-11): the
        #   second moments instead, as a length (a part turned or moved by d changes them by about d)
    except Exception:
        return float("inf")


def check(prog: str, out_sc: str, meta: dict, n: int = 3, seed: int = 7, log=print) -> list:
    """n random poses: the program's parts against SolidCraft's, part by part (largest point distance, mm)"""
    from cad_bench.sc_compare import run_program
    ns0 = run_program(prog, {})
    ms = {m["param"]: m for m in _motions(ns0)}
    rng = random.Random(seed)
    rows = []
    for i in range(n):
        vals = {}
        for p in meta["params"]:
            lo, hi = (ms[p].get("range") or [meta["params"][p]["base"]] * 2)[:2]
            vals[p] = round(rng.uniform(float(lo), float(hi)), 4)
        a = run_program(prog, vals)["parts"]
        b = scraft.parts(out_sc, **{p: _n(v) for p, v in vals.items()})
        worst, where, cw, cwhere = 0.0, None, 0.0, None
        for name, s in a.items():
            if name in meta["flex"] or name not in b or not hasattr(s, "wrapped"):
                continue
            if name in meta.get("cables", []):              # a corner across a joint is sharp here, pcad bends it: the
                ba, bb = s.bounding_box(), b[name].bounding_box()      # box, which corner rounding moves a little
                dist = max(abs(x - y) for x, y in zip([*ba.min, *ba.max], [*bb.min, *bb.max]))
                if dist > cw:
                    cw, cwhere = dist, name
                continue
            dist = _apart(s, b[name])
            if dist > worst:
                worst, where = dist, name
        rows.append({"pose": vals, "worst_mm": worst, "part": where, "cable_box_mm": cw, "cable": cwhere})
        log(f"  pose {vals}: worst {worst:.2e} mm ({where})" + (f"; cables' boxes within {cw:.2f} mm ({cwhere})" if cwhere else ""))
    return rows


def twin(prog: str, out_sc: str, log=print) -> dict:
    """the harness on the program and on the imported design (its .sc, with the .harness.py beside it), judged as
    check_matrix twins judges a port: the same checks, as often, with the same items"""
    import subprocess
    import tempfile
    from cad_bench.check_matrix import _counts, _present
    rows = {}
    for tag, src in (("program", prog), ("solidcraft", out_sc)):
        out = tempfile.mkdtemp(prefix=f"sci_{tag}_")
        t = time.time()
        p = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", str(src), out, "--no-render", "--no-view"],
                           cwd=str(HERE.parent), capture_output=True, text=True,
                           env=dict(os.environ, PROMETHEUS_CHECK_JOBS=os.environ.get("PROMETHEUS_CHECK_JOBS", "2"),
                                    STUDIO_FULL_MEM_GB=os.environ.get("STUDIO_FULL_MEM_GB", "16"),
                                    STUDIO_QUICK_MEM_GB=os.environ.get("STUDIO_QUICK_MEM_GB", "16"),
                                    STUDIO_BUILD_TIMEOUT=os.environ.get("STUDIO_BUILD_TIMEOUT", "2700")))
        #   (and 45 min: the game controller's SolidCraft side - 47 parts read back from the .sc - ran past 900 s)
        #   (two check workers on both sides, and a 16 GB address-space cap: the SolidCraft side's MOTION poses
        #    of the drill and the monocopter went over the default 8 GB, "Standard_OutOfMemory", with the machine's
        #    memory to spare; its pose workers hold the SolidCraft session's exports beside the parts, Nov 28)
        try:
            s = json.loads(p.stdout)
        except Exception:
            s = {"ok": False, "error": (p.stderr or p.stdout)[-400:]}
        s["wall_s"] = round(time.time() - t, 1)
        if not s.get("ok") and (s.get("error") or s.get("traceback")):
            log(f"  {tag}: not ok: {str(s.get('error'))[:300]} {str(s.get('traceback') or '')[-600:]}")
        rows[tag] = s
    a, b = rows["program"], rows["solidcraft"]
    fa, fb = a.get("feedback") or [], b.get("feedback") or []
    only_a = [f for f in fa if not _present(f, fb)]
    only_b = [f for f in fb if not _present(f, fa)]
    res = {"ok": [bool(a.get("ok")), bool(b.get("ok"))], "blocking": [len(fa), len(fb)],
           "by_check": [_counts(a), _counts(b)], "only_program": only_a, "only_solidcraft": only_b,
           "wall_s": [a["wall_s"], b["wall_s"]],
           "error": [a.get("error"), b.get("error")], "same": not only_a and not only_b and _counts(a) == _counts(b)
           and bool(a.get("ok")) == bool(b.get("ok"))}
    if not (a.get("ok") and b.get("ok")):                # a run that did not finish proves nothing either way
        res["same"] = False                              # (the graphite head: both crashed and read "SAME", Nov 29)
        res["unchecked"] = [t for t, r in (("program", a), ("solidcraft", b)) if not r.get("ok")]
    log(f"  twin: {'UNCHECKED (' + ', '.join(res['unchecked']) + ' did not finish)' if res.get('unchecked') else 'SAME' if res['same'] else 'DIFFER'}: "
        f"blocking {len(fa)} / {len(fb)}, wall {a['wall_s']} / {b['wall_s']} s")
    for f in only_a[:5]:
        log(f"    only the program: {f[:200]}")
    for f in only_b[:5]:
        log(f"    only SolidCraft: {f[:200]}")
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--check", type=int, default=3)
    ap.add_argument("--twin", action="store_true", help="also run the harness on both and compare the findings")
    ap.add_argument("--reuse", action="store_true", help="an import already written for this program (OUT and its "
                    ".import.json): check it, do not build it again")
    o = ap.parse_args(argv)
    j = Path(o.out + ".import.json")
    if o.reuse and Path(o.out).exists() and j.exists() and \
            json.loads(j.read_text()).get("program") == str(Path(o.program).resolve()):
        meta = json.loads(j.read_text())
    else:
        meta = build(o.program, o.out)
        if (o.twin or o.check) and os.environ.get("SC_IMPORT_FRESH", "1") != "0":
            # check it in a fresh process: the build's own (the program's namespace, every recovered pose: 8 GB on
            # the 160-part quadruped) would stay held while the twin's two harness runs each need theirs (the
            # monocopter, 5-inch quad and game controller were killed for memory in the twin, Nov 28)
            sys.stdout.flush()
            sys.stderr.flush()
            os.execv(sys.executable, [sys.executable, "-m", "cad_bench.sc_import", o.program, o.out, "--reuse",
                                      "--check", str(o.check)] + (["--twin"] if o.twin else []))
    if o.twin:
        meta["twin"] = twin(o.program, o.out)
    if o.check:
        rows = check(o.program, o.out, meta, o.check)
        meta["check"] = rows
        Path(o.out + ".import.json").write_text(json.dumps(meta, indent=1))
        ok = all(r["worst_mm"] < 1e-3 for r in rows) and (not o.twin or meta["twin"]["same"])
        print("every rigid part where the program puts it" if ok else "SOME PARTS DIFFER")
        return 0 if ok else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
