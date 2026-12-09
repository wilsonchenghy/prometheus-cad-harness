"""
OpenCASCADE / build123d execution runner.

This module is executed as an isolated subprocess. It reads a JSON job from
stdin, ``exec()``s the (LLM-authored) build123d Python code in a restricted
namespace, then exports STEP (canonical B-Rep) and GLB (preview mesh) artifacts
for the whole model and for each named part.

The build contract the generated code must follow:
  - Import from ``build123d``.
  - Assign the final assembly to a global named ``result`` (or ``assembly``).
  - Optionally assign a dict ``parts = {"name": <build123d shape>, ...}`` where
    each value is already positioned in assembly coordinates. When present, each
    entry becomes an independently selectable component in the viewer.

Output (single JSON object on stdout):
  {
    "ok": bool,
    "error": str | null,
    "traceback": str | null,
    "model_step": "model.step" | null,
    "model_glb": "model.glb" | null,
    "parts": [
      {"name": str, "step": "<file>.step", "glb": "<file>.glb",
       "bbox": [dx, dy, dz], "face_count": int, "is_valid": bool}
    ]
  }

Run as:  python occ_services/occ_runner.py   (job JSON on stdin)
"""

RUNNER_NAMESPACE = "__prometheus_occ__"
_PROGRAM_FILE = None                     # the program's own path, when the job names it ("program_file"): its __file__


def _program_ns() -> dict:
    """a fresh namespace for the program, with ``__file__`` when the job named the program's file: a program then finds
    what lives beside it (a SolidCraft design: ``os.path.join(os.path.dirname(__file__), "NAME.sc")``), as it does
    under ``python prog.py`` and the look tier, instead of a NameError in the checked tiers (Dec 5)"""
    ns = {"__name__": RUNNER_NAMESPACE}
    if _PROGRAM_FILE:
        ns["__file__"] = _PROGRAM_FILE
    return ns
RUNNER_RESULT_MARKER = "__OCC_RESULT__"

import io
import os
import re
import sys
try:                                             # kill -USR1 <pid>: every thread's Python stack on stderr (a stuck
    import faulthandler as _fh, signal as _sig      # build shows where it is, no root needed)
    _fh.register(_sig.SIGUSR1, all_threads=True)
except Exception:
    pass
import json
import time
from typing import Optional
import traceback as _tb
import contextlib



PRINT_DENSITY = 0.62          # g/cm3: PLA / PETG printed with 4 walls and ~40 % infill (solid 1.24)
BOUGHT_DENSITY = 1.5          # g/cm3: rough guess for a purchased part with no mass given (flagged "guess")
# solid densities (g/cm3) by the words of a MATERIALS entry, first match wins: a part made by a non-print PROCESS, or a
# bought part with no mass given, weighs as its material (every designed part weighed as 40 % infill plastic, 0.62:
# an aluminium deck at a quarter of its mass, a steel screw at a fifth, and the springs and stance sized on that)
MATERIAL_DENSITY = (("stainless", 8.0), ("zamak", 6.6), ("zinc", 7.1), ("brass", 8.5), ("bronze", 8.8), ("copper", 8.9), ("titanium", 4.5),
                    ("magnesium", 1.8), ("alumin", 2.7), ("6061", 2.7), ("7075", 2.8), ("steel", 7.85), ("iron", 7.3),
                    ("carbon", 1.6), ("fr4", 1.85), ("fr-4", 1.85), ("g10", 1.85), ("glass", 2.5), ("polycarbonate", 1.2),
                    ("acrylic", 1.18), ("pmma", 1.18), ("pom", 1.41), ("acetal", 1.41), ("delrin", 1.41),
                    ("nylon", 1.14), ("pa6", 1.14), ("pa12", 1.01), ("hdpe", 0.95), ("abs", 1.05), ("petg", 1.27),
                    ("pla", 1.24), ("tpu", 1.21), ("rubber", 1.2), ("silicone", 1.1), ("eva", 0.1), ("foam", 0.05),
                    ("plywood", 0.68), ("birch", 0.68), ("mdf", 0.75), ("oak", 0.75), ("pine", 0.5), ("wood", 0.6))


def material_density(material) -> Optional[float]:
    m = str(material or "").lower()
    return next((rho for word, rho in MATERIAL_DENSITY if word in m), None) if m else None


def _paint_later(copy, cols, bought, stamp, key, extra=(), wait_for=None) -> None:
    """scraft.paint(copy, cols, bought) in a detached process, then the stamp written: the round does not wait for
    SolidCraft to open and recompute the copy. A paint of the same copy still running is left to finish."""
    import subprocess
    import tempfile
    lock = copy + ".painting"
    try:
        if os.path.exists(lock) and time.time() - os.path.getmtime(lock) < 300:
            return
        open(lock, "w").close()
    except OSError:
        return
    fd, args = tempfile.mkstemp(suffix=".json", prefix="paint_")
    with os.fdopen(fd, "w") as fh:
        json.dump({"copy": copy, "cols": {k: list(v) for k, v in cols.items()}, "bought": [str(b) for b in bought],
                   "stamp": stamp, "key": key, "lock": lock,
                   "extra": [list(e) for e in extra], "wait": wait_for, "t0": time.time()}, fh)
    code = ("import json, os, sys; sys.path.insert(0, %r); import scraft; a = json.load(open(%r)); os.unlink(%r)\n"
            "import time\n"   # the extras' STEP files are written after this launches: wait for the build's model.step
            "while a['extra'] and a['wait'] and time.time() - a['t0'] < 600 and not (os.path.exists(a['wait'])\n"
            "        and os.path.getmtime(a['wait']) >= a['t0']):\n    time.sleep(2)\n"
            "try:\n    scraft.paint(a['copy'], {k: tuple(v) for k, v in a['cols'].items()}, a['bought'], extra=a['extra'])\n"
            "    open(a['stamp'], 'w').write(a['key'])\n"
            "finally:\n    os.path.exists(a['lock']) and os.unlink(a['lock'])\n") % (os.path.dirname(__file__), args, args)
    with open(copy + ".paint.log", "w") as log:          # (what went wrong, beside the copy: it runs unseen)
        subprocess.Popen([sys.executable, "-c", code], start_new_session=True, stdin=subprocess.DEVNULL,
                         stdout=log, stderr=log)


def _mass_properties(parts, ns, keep: Optional[dict] = None) -> dict:
    """Mass, centre of gravity and inertia of the model. Masses: MASSES = {part: grams} for what the designer knows
    (motors, batteries, servos), DENSITY = {part: g/cm3} (or one number) for printed or stock parts, else printed
    parts at PRINT_DENSITY and purchased ones at a flagged guess. Inertia from each part's exact volume tensor.
    ``keep``: a dict that receives each part's (grams, CG mm, inertia g mm2 about its own CG), for the dynamics
    checks (BALANCE)."""
    import numpy as np
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    masses = dict(ns.get("MASSES") or {})
    dens = ns.get("DENSITY") or {}
    bought = set(str(x) for x in (ns.get("PURCHASED") or []))
    mats = {str(k): v for k, v in dict(ns.get("MATERIALS") or {}).items()} if isinstance(ns.get("MATERIALS"), dict) else {}
    proc = {str(k): str(v).lower() for k, v in dict(ns.get("PROCESS") or {}).items()} if isinstance(ns.get("PROCESS"), dict) else {}
    rows, tot, mom = {}, 0.0, np.zeros(3)
    tensors = []
    try:
        from kinematics import _manifold
    except Exception:
        _manifold = None
    for name, shape in parts:
        mesh_props = None
        try:                                                        # thousands of faces (a PCB's copper film with
            many = len(shape.faces()) > 4000                        # every via): the exact integral is ~10x cheaper
        except Exception:                                           # than meshing it, and no check needs its mesh
            many = False
        mf = _manifold(shape) if (_manifold is not None and not many) else None   # cached by the checks: ~100x cheaper than
        if mf is not None:                                          # the exact B-rep integrals, same to 0.1 %
            try:
                import trimesh
                mm = mf.to_mesh()
                tm = trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
                if tm.volume > 0:
                    mesh_props = (float(tm.volume), np.asarray(tm.center_mass, float), np.asarray(tm.moment_inertia, float))
            except Exception:
                mesh_props = None
        if mesh_props is None:
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(shape.wrapped, g)
            M = g.MatrixOfInertia()
            c = g.CentreOfMass()
            mesh_props = (g.Mass(), np.array([c.X(), c.Y(), c.Z()]),
                          np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]))
        vol, cg, I1 = mesh_props                              # mm3, mm, inertia about the CG for density 1
        if vol <= 0:
            continue
        if name in masses:
            m, src = float(masses[name]), "given"
        else:
            rho = dens.get(name) if isinstance(dens, dict) else dens
            solid = material_density(mats.get(name))
            if rho is not None:
                src = "density"
            elif solid is not None and (name in bought or not proc.get(name, "print").startswith("print")):
                rho, src = solid, "material"              # a bought part, or one machined / cut / cast: solid
            else:
                rho, src = (BOUGHT_DENSITY, "guess") if name in bought else (PRINT_DENSITY, "printed")
            m = vol / 1000.0 * float(rho)
        I = I1 * (m / vol)                                    # g mm2
        rows[name] = {"g": round(m, 2), "cg": [round(float(v), 2) for v in cg], "source": src}
        tot += m
        mom += m * cg
        tensors.append((m, cg, I))
        if keep is not None:
            keep[name] = (m, cg, I)
    if tot <= 0:
        return {}
    CG = mom / tot
    Itot = np.zeros((3, 3))
    for m, cg, I in tensors:                                 # parallel axis to the model CG
        d = cg - CG
        Itot += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return {"total_g": round(tot, 1), "cg": [round(float(v), 2) for v in CG],
            "inertia_kg_m2": [[round(float(v) * 1e-9, 7) for v in row] for row in Itot],
            "guessed": sorted(n for n, r in rows.items() if r["source"] == "guess"), "parts": rows}


def _joint_torques(joints, mass, ns, g: float = 9.81) -> list:
    """Worst static gravity torque (N m) about each revolute joint over its range, from the masses and CGs of the
    parts it carries and the EXTERNAL_LOADS on them (a payload; other joints at their modelled pose; gravity along -Z,
    or GRAVITY = [x, y, z] in the program).
    TORQUE_LIMIT = {joint: N m} in the program turns an excess into feedback (e.g. a servo's holding torque)."""
    import numpy as np
    gdir = np.asarray(ns.get("GRAVITY") or [0, 0, -1.0], dtype=float)
    gdir = gdir / np.linalg.norm(gdir)
    limits = dict(ns.get("TORQUE_LIMIT") or {})
    parts = mass.get("parts") or {}
    # the sweep labels a joint by its part; STANCE and ACTUATORS by the JOINTS entry's "name": report and look up the
    # limit by the name when there is one (one TORQUE_LIMIT table serves both; keyed by part it matched only this one)
    named = {str(d.get("part")): str(d["name"]) for d in (ns.get("JOINTS") or []) if isinstance(d, dict) and d.get("name")}
    out = []
    for j in joints:
        if j.get("type", "revolute") != "revolute" or not j.get("axis") or j.get("error"):
            continue
        p, d = np.asarray(j["axis"][0], float), np.asarray(j["axis"][1], float)
        d = d / np.linalg.norm(d)
        moving = [n for n in j.get("moving") or [] if n in parts]
        if not moving:
            continue
        # payloads on the parts it carries (EXTERNAL_LOADS: [{"part", "at" mm, "force" N}], the force fixed in the world,
        # its point turning with the joint): a desk arm's 150 g at the gripper was left out of every joint's torque
        ext = [(np.asarray(e["at"], float), np.asarray(e["force"], float)) for e in (ns.get("EXTERNAL_LOADS") or [])
               if isinstance(e, dict) and e.get("part") in moving and e.get("at") is not None and e.get("force") is not None]
        a0, a1 = [float(x) for x in j.get("range") or (0, 0)]
        best = (0.0, 0.0)
        for a in np.linspace(a0, a1, 25):
            t = np.radians(a)
            K = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
            R = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K
            tau = 0.0
            for n in moving:
                m = parts[n]["g"] / 1000.0
                r = R @ (np.asarray(parts[n]["cg"], float) - p) / 1000.0
                tau += float(np.dot(np.cross(r, m * g * gdir), d))
            for at, f in ext:
                tau += float(np.dot(np.cross(R @ (at - p) / 1000.0, f), d))
            if abs(tau) > abs(best[0]):
                best = (tau, a)
        label = named.get(str(j.get("joint")), j.get("joint"))
        row = {"joint": label, "max_Nm": round(abs(best[0]), 3), "at_deg": round(best[1], 1),
               "carried_g": round(sum(parts[n]["g"] for n in moving), 1)}
        if label != j.get("joint"):
            row["part"] = j.get("joint")
        lim = limits.get(label, limits.get(j.get("joint")))
        if lim is not None:
            row["limit_Nm"] = float(lim)
        out.append(row)
    return out


def _stance_torques(stance, joints, mass, g: float = 9.81, footprints=None) -> dict:
    """Joint torques of a standing robot (legs, not arms): STANCE = {"cases": {"one_leg": ["sole_R"], "both": ["sole_R",
    "sole_L"]}, "factor": 1.5}. For each revolute JOINT (moving set = its "part" + "carry", the side away from the
    body) and each case (the feet on the ground carry the whole weight): if every stance foot is in the moving set,
    the joint holds the weight of everything else (the body side); if none is, it holds its own moving set (a swing
    leg); otherwise the weight is split over the feet (vertical forces at each foot's CG, least-norm solution of force
    and moment balance) and the joint holds the moments of its feet's reactions and its moving set's weight. Modelled
    pose, gravity -Z, times "factor" (dynamic). Returns {"cases": {case: {joint: N m}}, "worst": {joint: [N m, case]}}."""
    import numpy as np
    rows = mass.get("parts") or {}
    cases = stance.get("cases") or {}
    if isinstance(cases, (list, tuple)):
        cases = {"+".join(c): list(c) for c in cases}
    fac = float(stance.get("factor", 1.0))
    gv = np.array([0.0, 0.0, -g])
    names = list(rows)
    W = sum(rows[n]["g"] for n in names) / 1000.0 * g
    CG = np.asarray(mass.get("cg") or [0, 0, 0], float)
    out = {"cases": {}, "worst": {}, "factor": fac}
    for case, feet in cases.items():
        feet = [f for f in feet if f in rows]
        if not feet:
            continue
        xy = np.array([rows[f]["cg"][:2] for f in feet], float)
        # the split balances the CG's part along the feet's spread (two feet side by side: the lateral part); the
        # rest is carried by each foot's centre of pressure moving within its sole by the same offset. Point forces
        # at the feet's CGs alone could not balance a CG forward of both feet, and least squares then pushed a false
        # side load onto the hip rolls (Dec 8, the Microduck: longer feet "raised" its hip roll torque 0.28 -> 0.32)
        m_ = xy.mean(axis=0)
        _, S_, Vt_ = np.linalg.svd(xy - m_)
        B_ = Vt_[: int((S_ > 1e-6).sum())]
        cgp = m_ + (B_.T @ (B_ @ (CG[:2] - m_)) if len(B_) else 0.0)
        cop = np.append(CG[:2] - cgp, 0.0)                 # every foot's centre of pressure offset, mm
        A = np.vstack([np.ones(len(feet)), xy[:, 0], xy[:, 1]])
        F = np.linalg.lstsq(A, W * np.array([1.0, cgp[0], cgp[1]]), rcond=None)[0]   # N up at each foot
        res = {}
        for j in joints or []:
            if j.get("type", "revolute") != "revolute" or not j.get("axis"):
                continue
            nm = j.get("part")
            nm = [nm] if isinstance(nm, str) else list(nm or [])
            mv = set(nm) | set(j.get("carry") or [])
            jn = str(j.get("name") or (nm[0] if nm else "?"))
            p, d = np.asarray(j["axis"][0], float), np.asarray(j["axis"][1], float)
            d = d / np.linalg.norm(d)
            on = [f in mv for f in feet]
            src = [n for n in names if n not in mv] if all(on) else [n for n in names if n in mv]
            tau = 0.0
            for n in src:
                r = (np.asarray(rows[n]["cg"], float) - p) / 1000.0
                tau += float(np.dot(np.cross(r, rows[n]["g"] / 1000.0 * gv), d))
            if any(on) and not all(on):
                for f, fi, o in zip(feet, F, on):
                    if o:
                        r = (np.asarray(rows[f]["cg"], float) + cop - p) / 1000.0
                        tau += float(np.dot(np.cross(r, np.array([0.0, 0.0, fi])), d))
            t = round(abs(tau) * fac, 4)
            res[jn] = t
            if t > out["worst"].get(jn, [0.0])[0]:
                out["worst"][jn] = [t, case]
        out["cases"][case] = res
        # statically standing needs the CG over the feet's contact area. The least-squares force split cannot tell
        # (with one foot it always "balances"), so test the CG against the feet's footprint hull instead
        tipped = bool((F < -1e-6).any())
        if footprints:
            try:
                from shapely.geometry import MultiPoint, Point
                pts = [c for f in feet if f in footprints for c in footprints[f]]
                if pts:
                    hull = MultiPoint(pts).convex_hull
                    inside = hull.buffer(1e-6).contains(Point(CG[0], CG[1]))
                    tipped = not inside
                    out.setdefault("cg_margin_mm", {})[case] = round(
                        (1 if inside else -1) * float(hull.exterior.distance(Point(CG[0], CG[1]))
                                                      if hull.geom_type == "Polygon" else hull.distance(Point(CG[0], CG[1]))), 1)
            except Exception as e:                       # no margin is not a margin: say the case went unchecked
                out.setdefault("unchecked", []).append(f"case {case!r}: CG margin not computed ({type(e).__name__}: {e})"[:200])
        if tipped:
            out.setdefault("unstable", []).append(case)
    return out


def _joint_reactions(joints, mass, ns, g: float = 9.81) -> list:
    """Loads on each rated JOINT's bearing (a bought actuator's output bearing, a bearing's rating): the weight of the
    moving set plus EXTERNAL_LOADS on its parts ([{"part": name, "at": [x, y, z], "force": [N]}]), reduced to the
    joint's axis point in the modelled pose: axial force, radial force and the tilting moment (the moment component
    across the axis; the component along it is the drive torque the actuator check covers). JOINT "rating":
    {"axial_N", "radial_N", "moment_Nm"} (datasheet), "load_factor" (default 1.5)."""
    import numpy as np
    rows = mass.get("parts") or {}
    ext = list(ns.get("EXTERNAL_LOADS") or [])
    out = []
    for j in joints or []:
        rt = j.get("rating")
        if not rt or not j.get("axis"):
            continue
        nm = j.get("part")
        nm = [nm] if isinstance(nm, str) else list(nm or [])
        mv = set(nm) | set(j.get("carry") or [])
        p, d = np.asarray(j["axis"][0], float), np.asarray(j["axis"][1], float)
        d = d / np.linalg.norm(d)
        F, M = np.zeros(3), np.zeros(3)
        for n in mv:
            if n in rows:
                f = np.array([0, 0, -rows[n]["g"] / 1000.0 * g])
                F += f
                M += np.cross((np.asarray(rows[n]["cg"], float) - p) / 1000.0, f)
        for L in ext:
            if L.get("part") in mv:
                f = np.asarray(L["force"], float)
                F += f
                M += np.cross((np.asarray(L["at"], float) - p) / 1000.0, f)
        k = float(j.get("load_factor", 1.5))
        ax, rad = abs(F @ d) * k, np.linalg.norm(F - (F @ d) * d) * k
        tilt = np.linalg.norm(M - (M @ d) * d) * k
        name = str(j.get("name") or (nm[0] if nm else "?"))
        row = {"joint": name, "axial_N": round(ax, 1), "radial_N": round(rad, 1), "moment_Nm": round(tilt, 3),
               "rating": {k2: float(v) for k2, v in rt.items()}, "load_factor": k}
        probs = [f"{lab} {val:.3g} {u} over its rating {float(rt[key]):g}" for lab, val, key, u in
                 (("axial", ax, "axial_N", "N"), ("radial", rad, "radial_N", "N"), ("tilting moment", tilt, "moment_Nm", "N m"))
                 if key in rt and val > float(rt[key])]
        if probs:
            row["problems"] = probs
        out.append(row)
    return out


def _potential_energy_fn(mass: dict, ns, g: float = 9.81):
    """parts -> gravitational potential energy (J) of a pose: each part's mass (from the model's mass properties, so
    MASSES / DENSITY apply) at its centroid in that pose. None when there are no masses."""
    import numpy as np
    rows = mass.get("parts") or {}
    if not rows:
        return None
    gdir = np.asarray(ns.get("GRAVITY") or [0, 0, -1.0], dtype=float)
    gdir = gdir / np.linalg.norm(gdir)
    from kinematics import _manifold, _mesh_centre   # a MOTION pose moves a few parts: the rest are cached meshes

    def pe(parts):
        u = 0.0
        for n, sh in parts:
            r = rows.get(n)
            if not r:
                continue
            mf = _manifold(sh)
            if mf is not None:
                c = _mesh_centre(mf)                 # (once per mesh, shared with the support check and warmed
                #                                      before MOTION forks its poses)
            else:                                    # no mesh: the exact centroid
                bc = sh.center()
                c = np.array([bc.X, bc.Y, bc.Z])
            u += r["g"] / 1000.0 * g * float(-(gdir @ c)) / 1000.0
        return u
    return pe


def _bed_fit(parts, ns) -> list:
    """Printed parts that do not fit the printer: PRINT_BED = [x, y, z] mm (default 256 cube). Each part's tight
    (oriented) box, smallest side up; a part too long for the bed may still fit across its diagonal."""
    import math
    import numpy as np
    X, Y, Z = (float(x) for x in (ns.get("PRINT_BED") or (256.0, 256.0, 256.0)))
    lo, hi = min(X, Y), max(X, Y)
    bought = set(str(x) for x in (ns.get("PURCHASED") or []))
    from kinematics import _is_fastener, _manifold
    out = []
    for name, shape in parts:
        if name in bought or _is_fastener(name):
            continue
        mf = _manifold(shape)
        try:
            if mf is not None:
                import trimesh
                mm = mf.to_mesh()
                tm = trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
                ext = sorted(float(x) for x in tm.bounding_box_oriented.primitive.extents)
            else:
                bb = shape.bounding_box()
                ext = sorted((bb.size.X, bb.size.Y, bb.size.Z))
        except Exception:
            continue
        fit = "no"
        for k in range(3):                               # each side of the tight box in turn stands vertical
            if ext[k] > Z + 1e-6:
                continue
            a, b = sorted(e for i, e in enumerate(ext) if i != k)
            if a <= lo + 1e-6 and b <= hi + 1e-6:
                fit = "yes"
                break
            if (a + b) / math.sqrt(2) <= lo + 1e-6:
                fit = "diagonal"
        if fit != "yes":
            out.append({"part": name, "size": [round(e, 1) for e in ext], "bed": [X, Y, Z], "fits": fit})
    return out


MAX_CHECK_PARTS = int(os.getenv("PROMETHEUS_MAX_CHECK_PARTS", "200"))   # assembly checks up to this many parts


def _mirror_subset(parts, ns, near_mm: float = 20.0):
    """the parts the interference and motion checks need: a program declaring MIRRORED = [names] (parts that are exact
    mirror copies of others, e.g. a suit's left leg) about MIRROR_PLANE ("XZ", "YZ" or "XY"; default "XZ") has the
    copies dropped unless they come within ``near_mm`` of the plane (where a copy can meet its twin). Their clashes
    with their own side mirror the kept side's: checking them again doubled a two-legged suit's checks (~20 min)."""
    mir = ns.get("MIRRORED")                     # (a list of parts, or {"plane": "YZ", "parts": [...]})
    mirrored = set((mir.get("parts") if isinstance(mir, dict) else mir) or [])
    if not mirrored:
        return parts
    plane = ns.get("MIRROR_PLANE") or (mir.get("plane") if isinstance(mir, dict) else None) or "XZ"
    axis = {"XZ": 1, "YZ": 0, "XY": 2}.get(str(plane).upper(), 1)
    keep = []
    for n, s_ in parts:
        if n in mirrored:
            try:
                bb = s_.bounding_box()
                lo, hi = (bb.min.X, bb.min.Y, bb.min.Z)[axis], (bb.max.X, bb.max.Y, bb.max.Z)[axis]
                if min(abs(lo), abs(hi)) > near_mm and lo * hi > 0:
                    continue
            except Exception:
                pass
        keep.append((n, s_))
    return keep


def _str_order(entries):
    """ASSEMBLY entries as strings, keeping nested sub-assembly lists."""
    return [_str_order(x) if isinstance(x, (list, tuple)) else str(x) for x in entries]

def _fast_moved() -> None:
    """build123d's Shape.moved deep-copies the shape (BRepBuilderAPI_Copy of its whole B-rep) and then replaces the
    copy's geometry with wrapped.Moved(loc), which shares the original's: the copy is thrown away. Here the copy is
    made the same way (every attribute deep-copied, the same memo) except that the wrapped shape is the moved one
    from the start. The result is the same object graph without the discarded B-rep copy (8 of the dog's 144 pose
    CPU-s, research profile; a Location * shape and every placed part goes through it)."""
    if os.environ.get("PROMETHEUS_NO_FAST_MOVED"):
        return
    try:
        import copy as _copy
        from build123d.geometry import Plane
        from build123d.topology import shape_core
        Shape = shape_core.Shape
        if getattr(Shape, "_prometheus_fast_moved", False):
            return
        downcast = shape_core.downcast

        def moved(self, loc):
            if isinstance(loc, Plane):
                loc = loc.location
            if self._wrapped is None:
                raise ValueError("Cannot move an empty shape")
            new_w = downcast(self.wrapped.Moved(loc.wrapped))
            cls = self.__class__
            result = cls.__new__(cls)
            memo = {id(self): result, id(self.wrapped): new_w}
            for key, value in self.__dict__.items():       # (as Shape.__deepcopy__)
                if key in ("topo_path", "_history"):
                    setattr(result, key, value)
                else:
                    setattr(result, key, _copy.deepcopy(value, memo))
                if key == "joints":
                    for joint in result.joints.values():
                        joint.parent = result
            result.wrapped = new_w
            return result
        Shape.moved = moved
        Shape._prometheus_fast_moved = True
    except Exception:
        pass


def _fix_compound_volume() -> None:
    """build123d 0.13's Compound.volume only counts solids that are direct children of a compound, so a part
    mirrored twice (a compound in a compound) reads volume 0 and in-program masses silently drop it. Count every
    solid (TopExp recurses) plus free shells."""
    try:
        import build123d as bd
        if getattr(bd.Compound, "_prom_volume_fixed", False):
            return

        def volume(self) -> float:
            solids = self.solids()
            shells = [sh for sh in self.get_type(bd.Shell)] if not solids else []
            return sum(x.volume for x in [*solids, *shells])
        bd.Compound.volume = property(volume)
        bd.Compound._prom_volume_fixed = True
    except Exception:
        pass


# the memo's switch and counts live in kinematics, one module for every copy of this one: the runner runs as
# __main__ and the check graph imports it again as occ_runner, and a switch of its own in each copy left the memo
# (installed by __main__) off in the graph's MOTION worker: every pose re-ran every boolean (Nov 16)
class _MemoState:                                        # (looked up when used: kinematics is importable by then)
    def _k(self):
        here = os.path.dirname(os.path.abspath(__file__))
        if here not in sys.path:
            sys.path.insert(0, here)
        import kinematics
        return kinematics

    def __getitem__(self, i):
        return self._k().MEMO_ON[i]

    def __setitem__(self, i, v):
        self._k().MEMO_ON[i] = v


class _MemoStats:
    def __getitem__(self, k):
        return _MemoState()._k().MEMO_STATS[k]

    def __setitem__(self, k, v):
        _MemoState()._k().MEMO_STATS[k] = v

    def __iter__(self):
        return iter(_MemoState()._k().MEMO_STATS)

    def keys(self):
        return _MemoState()._k().MEMO_STATS.keys()


_MEMO_ON, MEMO_STATS = _MemoState(), _MemoStats()            # the memo answers while a program runs (the modelled pose, a MOTION re-run), not the checks


@contextlib.contextmanager
def _memo_active():
    was = _MEMO_ON[0]
    _MEMO_ON[0] = True
    try:
        yield
    finally:
        _MEMO_ON[0] = was


_MEMO = {"strong": False, "disk": False, "hits": 0}   # the boolean memo's mode (strong: the main run with the
#                                                      incremental cache; disk: its disk tier behind the in-memory memo), its hits


class _MemoUnsafe(BaseException):
    """raised when the program asks a memo-returned shape how it was made (Select.LAST / NEW): the main run is redone
    without the memo. (A BaseException: a program's own ``except Exception`` must not swallow it.)"""


_SELECT_GUARD = {"armed": False, "tripped": False}
_POSE_R: list = [None, 0]                          # (the build's reactive executor, the pid that ran the main run)


def _memo_booleans(max_entries: int = 4000) -> None:
    """Cache build123d boolean results by the operands' geometry fingerprints (pcad.geom_key) for the rest of this
    process. MOTION re-runs the whole program with one parameter changed: every boolean on operands that did not
    change returns the earlier result (a fresh wrapper around the same immutable OCC shape) instead of recomputing.
    With the incremental cache on (incr_cache: PROMETHEUS_INCR, the default) the key is the operands' strong
    fingerprint and an earlier build's result on disk is the second tier; the program's main run uses it too."""
    if os.environ.get("PROMETHEUS_NO_BOOL_MEMO"):
        return
    try:
        from build123d.topology import shape_core
        from pcad import geom_key
    except Exception:
        return
    Shape = shape_core.Shape
    if getattr(Shape, "_prometheus_memo", False):
        return
    orig = Shape._bool_op
    cache: dict = {}
    _MEMO["cache"] = cache

    def memo(self, args, tools, operation):
        if not _MEMO_ON[0]:
            return orig(self, args, tools, operation)
        strong = _MEMO["strong"]                     # the main run: strong keys, disk tier; MOTION: as it always was
        args, tools = list(args), list(tools)
        dk = None
        try:
            if strong:                               # (a fuzzy common, the checks' exact overlap, is its own op)
                try:
                    fz = float(operation.FuzzyValue())
                except Exception:
                    fz = None
                dk = _disk_key("bool", type(operation).__name__, fz, bool(shape_core.SkipClean.clean), args, tools)
                if dk is None:
                    raise ValueError("no key")
                key = dk
            else:
                key = (type(operation).__name__, bool(shape_core.SkipClean.clean),
                       tuple(geom_key(a) for a in args), tuple(geom_key(t) for t in tools))
        except Exception:
            key = None
        if key is None:                              # (outside the handler: an error keeps its own traceback)
            return orig(self, args, tools, operation)
        if strong:                                   # the main run: the disk tier only. A hit is read afresh each
            hit = _disk_get(dk)                      # time: its own TShape, as a computed result has (one shared
            if hit is not None:                      # TShape shares its triangulation), bit for bit the result
                _MEMO["hits"] += 1
                base = args[0] if args else self
                try:
                    base.copy_attributes_to(hit, ["wrapped", "_NodeMixin__children"])
                except Exception:
                    pass
                return hit
            t_op = time.perf_counter()
            res = orig(self, args, tools, operation)
            _disk_put(dk, res, time.perf_counter() - t_op)
            return res
        hit = cache.get(key)
        MEMO_STATS["hits" if hit is not None else "misses"] += 1
        if hit is not None:
            _MEMO["hits"] += 1
            res = type(hit).cast(hit.wrapped) if hit.wrapped is not None else type(hit)()
            base = args[0] if args else self
            try:
                base.copy_attributes_to(res, ["wrapped", "_NodeMixin__children"])
            except Exception:
                pass
            return res
        if _MEMO.get("disk"):                        # MOTION: behind the in-memory memo, the disk tier - the
            try:                                     # first pose's unchanged booleans, and every pose an earlier
                fz = float(operation.FuzzyValue())   # build computed, come back from the cache
            except Exception:
                fz = None
            dk = _disk_key("bool", type(operation).__name__, fz, bool(shape_core.SkipClean.clean), args, tools)
            hit = _disk_get(dk)
            if hit is not None:
                _MEMO["hits"] += 1
                base = args[0] if args else self
                try:
                    base.copy_attributes_to(hit, ["wrapped", "_NodeMixin__children"])
                except Exception:
                    pass
                if len(cache) < max_entries:
                    cache[key] = hit
                return hit                           # (as a computed result: returned and kept alike)
            t_op = time.perf_counter()
            res = orig(self, args, tools, operation)
            _disk_put(dk, res, time.perf_counter() - t_op)
            if len(cache) < max_entries:
                cache[key] = res
            return res
        res = orig(self, args, tools, operation)
        if len(cache) < max_entries:
            cache[key] = res
        return res
    Shape._bool_op = memo
    Shape._prometheus_memo = True
    try:                                             # a memo result has no record of how it was made: a program that
        from build123d.build_enums import Select     # asks (Select.LAST / NEW) after a hit is run again without it
        orig_sel = Shape._select

        def guarded_select(self, shapes, select):
            if _SELECT_GUARD["armed"] and select != Select.ALL and _MEMO["hits"]:
                _SELECT_GUARD["tripped"] = True
                raise _MemoUnsafe()
            return orig_sel(self, shapes, select)
        Shape._select = guarded_select
    except Exception:
        pass
    # fillets and chamfers too: a MOTION re-run rounds the same unchanged parts again (the gearbox benchmark spent
    # ~8 s a pose re-filleting a housing that never moves)
    try:
        from build123d.topology.three_d import Mixin3D
    except Exception:
        return

    def _edge_key(e):
        c = e.center()
        return (round(c.X, 4), round(c.Y, 4), round(c.Z, 4), round(e.length, 4))

    def _wrap(name, orig_fn):
        def f(self, *a, **kw):
            if not _MEMO_ON[0]:
                return orig_fn(self, *a, **kw)
            strong = _MEMO["strong"]
            dk = None
            try:
                edges = kw.get("edge_list", a[-1] if a else None)
                rest = {k: v for k, v in kw.items() if k != "edge_list"}
                if any(hasattr(x, "wrapped") for x in list(a[:-1]) + list(rest.values())):
                    raise ValueError("a shape argument (chamfer face): not cached")
                if strong:
                    dk = _disk_key(name, tuple(a[:-1]), tuple(sorted(rest.items())),
                                   tuple(sorted(_edge_key(e) for e in edges)), [self], [])
                    if dk is None:
                        raise ValueError("no key")
                    key = dk
                else:
                    key = (name, geom_key(self), tuple(a[:-1]), tuple(sorted(rest.items())),
                           tuple(sorted(_edge_key(e) for e in edges)))
            except Exception:
                key = None
            if key is None:
                return orig_fn(self, *a, **kw)
            if strong:
                hit = _disk_get(dk)
                if hit is not None:
                    _MEMO["hits"] += 1
                    return hit
                t_op = time.perf_counter()
                res = orig_fn(self, *a, **kw)
                _disk_put(dk, res, time.perf_counter() - t_op)
                return res
            hit = cache.get(key)
            if hit is not None:
                _MEMO["hits"] += 1
                return type(hit).cast(hit.wrapped)
            if _MEMO.get("disk"):
                dk = _disk_key(name, tuple(a[:-1]), tuple(sorted(rest.items())),
                               tuple(sorted(_edge_key(e) for e in edges)), [self], [])
                hit = _disk_get(dk)
                if hit is not None:
                    _MEMO["hits"] += 1
                    if len(cache) < max_entries:
                        cache[key] = hit
                    return hit
                t_op = time.perf_counter()
                res = orig_fn(self, *a, **kw)
                _disk_put(dk, res, time.perf_counter() - t_op)
                if len(cache) < max_entries:
                    cache[key] = res
                return res
            res = orig_fn(self, *a, **kw)
            if len(cache) < max_entries:
                cache[key] = res
            return res
        return f
    for nm in ("fillet", "chamfer"):
        setattr(Mixin3D, nm, _wrap(nm, getattr(Mixin3D, nm)))


def _rewrap(cls, w):
    """a new wrapper of class ``cls`` (the class the operation returned) around the OCC shape ``w``. (cls.cast picks
    the class from the OCC type: a Part came back a Compound, and the program's next ``+`` took another code path)"""
    try:
        from build123d import Compound
        if issubclass(cls, Compound) and cls is not Compound:
            r = cls(w)
            if type(r) is cls:
                return r
    except Exception:
        pass
    return cls.cast(w)


def _memo_bboxes() -> None:
    """Shape.bounding_box() through incr_cache: the exact box of a shape (its fingerprint + placement) is computed
    once and kept on disk; the box is rebuilt from its six numbers, so callers see the same values. The shape's
    triangulation is still removed, as the original call does (build123d cleans it first). The dog's quick round
    spent 24 s in BRepBndLib.AddOptimal (5700 calls), mostly on boxes it had taken before (MOTION poses, the
    form and function checks)."""
    try:
        from build123d.topology import shape_core
        from build123d.geometry import BoundBox
        from OCP.Bnd import Bnd_Box
        from OCP.BRepTools import BRepTools
        import incr_cache as ic
    except Exception:
        return
    Shape = shape_core.Shape
    if getattr(Shape, "_prometheus_bbox", False):
        return
    orig = Shape.bounding_box
    mem: dict = {}

    from OCP.TopAbs import TopAbs_COMPOUND, TopAbs_COMPSOLID, TopAbs_SOLID
    whole = (TopAbs_COMPOUND, TopAbs_COMPSOLID, TopAbs_SOLID)

    def bounding_box(self, tolerance=None, optimal: bool = True):
        w = getattr(self, "_wrapped", None)
        if w is None or not ic.enabled() or w.ShapeType() not in whole:   # (parts and operands: the boxes of a
            return orig(self, tolerance, optimal)                          #  part's faces and edges are cheap)
        try:
            k = ic.digest("bbox", ic.strong_key(self), tolerance, bool(optimal))
        except Exception:
            return orig(self, tolerance, optimal)
        v = mem.get(k)
        if v is None:
            got = ic.get_json("bbox", k)
            v = tuple(got["v"]) if got else None
        if v is None:
            t = time.perf_counter()
            bb = orig(self, tolerance, optimal)
            v = (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)
            if time.perf_counter() - t >= 0.002:
                ic.put_json("bbox", k, {"v": list(v)})
        else:
            BRepTools.Clean_s(w)                       # (what the original call does to the shape first)
            ic.STATS["bbox_hits"] = ic.STATS.get("bbox_hits", 0) + 1
        if len(mem) > 20000:
            mem.clear()
        mem[k] = v
        b = Bnd_Box()
        if any(v):
            b.Update(*v)
        return BoundBox(b)
    Shape.bounding_box = bounding_box
    Shape._prometheus_bbox = True


def _release_before_checks() -> None:
    """free what the incremental cache held for the program run before the checks fork their workers (a forked worker
    inherits this process's address space and its memory cap counts it: the cycloidal drive's form check runs within
    ~30 MB of 4 GB)"""
    try:
        import incr_cache as ic
        ic._LOCAL.clear()
    except Exception:
        pass
    try:
        import ctypes
        import gc
        gc.collect()
        ctypes.CDLL("libc.so.6").malloc_trim(0)
    except Exception:
        pass


def _incr_on() -> bool:
    try:
        import incr_cache as ic
        return ic.enabled() and not os.environ.get("PROMETHEUS_NO_BOOL_MEMO")
    except Exception:
        return False


def _disk_key(*parts):
    """the incremental cache's key for an operation on these shapes (the last two parts: operand lists), or None"""
    try:
        import incr_cache as ic
        if not ic.enabled():
            return None
        *head, args, tools = parts
        return ic.digest(*head, tuple(ic.strong_key(x) for x in args), tuple(ic.strong_key(x) for x in tools))
    except Exception:
        return None


def _disk_get(dk):
    """an earlier build's result of the operation keyed dk (a build123d shape), or None"""
    if dk is None:
        return None
    try:
        import build123d
        import incr_cache as ic
        got = ic.get_shape("bool", dk, with_class=True)
        if got is None:
            return None
        w, cls = got
        cls = getattr(build123d, cls or "", None)
        if not (isinstance(cls, type) and issubclass(cls, build123d.Shape)):
            cls = build123d.Shape
        ic.STATS["bool_hits"] += 1
        return _rewrap(cls, w)
    except Exception:
        return None


def _disk_put(dk, res, seconds: float) -> None:
    if dk is None or res is None or getattr(res, "wrapped", None) is None:
        return
    try:
        import incr_cache as ic
        if seconds >= ic.MIN_S:
            ic.put_shape("bool", dk, res.wrapped, type(res).__name__)
            ic.STATS["bool_puts"] += 1
    except Exception:
        pass


def _part_key(shape, deflection, check_valid, bought, film):
    """incr_cache key of a part's exports and stats: its geometry, label and colour, and how it is exported"""
    try:
        import incr_cache as ic
        if not ic.enabled():
            return None
        col = getattr(shape, "color", None)
        lab = str(getattr(shape, "label", "") or "")
        shown = ""                                   # (a catalogue part's real model, which the GLB shows: a model
        if lab.startswith("board:"):                 #  added to the catalogue re-exports it, not the old envelope)
            from boards import info
            c = info(lab.split(":")[1])
            shown = repr([c.get(k) for k in ("maker_step", "kicad_step", "step", "step_offset", "step_rot", "render_solids",
                                             "drawn", "drawn_cooling")]) + "|1.2|0.25|merged|tint"
            if c.get("drawn") or c.get("drawn_cooling"):     # (a drawn model changes with its drawing's code)
                import hashlib
                from pathlib import Path as _P
                shown += hashlib.sha1(_P(__file__).with_name("drawn_parts.py").read_bytes()).hexdigest()[:10]
        try:                                         # (a drawn bought part's own colours, per solid: a colour
            from pcad import solid_colors            #  changed in pcad re-exports its GLB)
            shown += repr([c for _, c in solid_colors(shape) or []])
        except Exception:                            # noqa: BLE001
            pass
        return ic.digest("part", "v3", ic.strong_key(shape), lab, shown,   # (v3: stats from before scraft cast
        #   ShapeFix's result kept a mended body "invalid": its geometry, and so its key, is unchanged, Dec 8)
                         repr(tuple(col) if col is not None and hasattr(col, "__iter__") else col),
                         float(deflection), bool(check_valid), bool(bought), bool(film))
    except Exception:
        return None


def _part_jobs(n_items: int) -> int:
    """how many forked workers the per-part block uses for ``n_items`` parts the cache did not have (1: the serial
    loop). PROMETHEUS_PART_JOBS (default: the cores, ~1.5 GB a worker); fewer than 6 parts stay serial (a fork is not
    free)."""
    try:
        from machine import workers
        j = int(os.environ.get("PROMETHEUS_PART_JOBS", "0")) or workers(1.5)
    except ValueError:
        j = 1
    if j <= 1 or n_items < 6 or not hasattr(os, "fork"):
        return 1
    return min(j, n_items)


def _par_map(items, fn, jobs: int):
    """[fn(item) for item in items], the items dealt to ``jobs`` forked workers (each does its share in order, with
    OCC's parallel switches off: check_graph._single_threaded_kernel, and dies with this process); a worker that fails
    has its share done here, serially. Results come back pickled, in item order."""
    import pickle
    import selectors
    shares = [list(range(i, len(items), jobs)) for i in range(jobs)]
    kids = {}
    out = [None] * len(items)
    done = [False] * len(items)
    sys.stdout.flush()
    sys.stderr.flush()
    parent = os.getpid()
    for share in shares:
        if not share:
            continue
        r, w = os.pipe()
        pid = os.fork()
        if pid == 0:
            os.close(r)
            code = 0
            try:
                try:
                    from check_graph import _single_threaded_kernel, _die_with_parent
                    _die_with_parent(parent)
                    _single_threaded_kernel()
                except Exception:
                    pass
                data = pickle.dumps([(i, fn(items[i])) for i in share])
                with os.fdopen(w, "wb") as f:
                    f.write(data)
            except BaseException:
                code = 1
            os._exit(code)
        os.close(w)
        kids[pid] = (r, share, bytearray())
    sel = selectors.DefaultSelector()
    for pid, (r, share, buf) in kids.items():
        os.set_blocking(r, False)
        sel.register(r, selectors.EVENT_READ, pid)
    open_ = set(kids)
    try:                                                 # a worker stuck without using CPU (a lock another thread
        import memguard as _mg                           # held at the fork; seen once with the CPUs contended: the
        stall_s = float(os.environ.get("PROMETHEUS_PART_STALL_S", "60"))   # build waited for ever) is killed,
        stalls = {pid: _mg.Stall(pid, stall_s) for pid in kids}             # and its share done here
    except Exception:
        stalls = {}
    while open_:
        for k, _ in sel.select(timeout=1.0):
            pid = k.data
            try:
                chunk = os.read(k.fileobj, 1 << 20)
            except BlockingIOError:
                continue
            if chunk:
                kids[pid][2].extend(chunk)
            else:
                sel.unregister(k.fileobj)
                os.close(k.fileobj)
                open_.discard(pid)
        for pid in list(open_):
            if pid in stalls and stalls[pid].poll():
                print(f"[runner] a part-export worker made no progress for {stalls[pid].stall_s:.0f} s: "
                      "its parts are exported here", file=sys.stderr)
                try:
                    os.kill(pid, 9)
                except OSError:
                    pass
                r = kids[pid][0]
                sel.unregister(r)
                os.close(r)
                open_.discard(pid)
                kids[pid][2].clear()
    sel.close()
    for pid, (r, share, buf) in kids.items():
        _, status = os.waitpid(pid, 0)
        try:
            if os.WIFEXITED(status) and os.WEXITSTATUS(status) == 0:
                for i, v in pickle.loads(bytes(buf)):
                    out[i], done[i] = v, True
        except Exception:
            pass
    for i in range(len(items)):                          # a worker that failed: its parts here, as the serial loop
        if not done[i]:
            out[i] = fn(items[i])
    return out


def _part_get(pk, out_dir, step_file, glb_file):
    if pk is None:
        return None
    try:
        import shutil
        import incr_cache as ic
        rec = ic.get_json("part", pk)
        if not rec:
            return None
        for ext, fn, field in ((".step", step_file, "step"), (".glb", glb_file, "glb")):
            if rec.get(field):
                src = ic._path("part", pk, ext)
                if not src.exists():
                    return None
                shutil.copyfile(src, os.path.join(out_dir, fn))
                rec[field] = fn
        ic.STATS["part_hits"] = ic.STATS.get("part_hits", 0) + 1
        ic.STATS["saved_s"] += float(rec.pop("_s", 0.0))
        rec["_corners"] = tuple(rec["_corners"])
        return rec
    except Exception:
        return None


def _part_put(pk, rec, corners, out_dir, seconds) -> None:
    if pk is None:
        return
    try:
        import shutil
        import incr_cache as ic
        if seconds < ic.MIN_S:
            return
        for ext, field in ((".step", "step"), (".glb", "glb")):
            if rec.get(field):
                dst = ic._path("part", pk, ext)
                dst.parent.mkdir(parents=True, exist_ok=True)
                tmp = str(dst) + f".{os.getpid()}.tmp"
                shutil.copyfile(os.path.join(out_dir, rec[field]), tmp)
                os.replace(tmp, dst)
        ic.put_json("part", pk, {**{k: v for k, v in rec.items() if k != "name"}, "_corners": [list(c) for c in corners],
                                 "_s": seconds})
    except Exception:
        pass


def _jsonable(x):
    try:
        json.dumps(x)
        return x
    except Exception:
        return None


def _event_writer(path, result):
    """job["events_path"]: a JSON line is appended there at each stage (program run, geometry exported, each check
    step done: delta = the result keys that step added or changed). The watch mode (cad_bench.agent_build --watch)
    turns them into its event stream; nothing is written without the path."""
    if not path:
        return lambda *a, **k: None
    seen = {}
    t0 = time.time()

    def emit(event, delta=False, **kw):
        rec = {"event": event, "t": round(time.time() - t0, 3), **kw}
        if delta:
            d = {}
            for k, v in result.items():
                if k in ("timings", "check_seconds"):
                    continue
                try:
                    sv = json.dumps(v, default=str, sort_keys=True)
                except Exception:
                    continue
                if seen.get(k) != sv:
                    seen[k] = sv
                    d[k] = json.loads(sv)
            rec["result"] = d
        try:
            with open(path, "a") as f:
                f.write(json.dumps(rec, default=str) + "\n")
        except Exception:
            pass
    return emit


def _safe_name(name: str) -> str:
    slug = re.sub(r"[^a-zA-Z0-9_-]+", "_", str(name)).strip("_")
    return slug or "part"


def _apply_resource_limits(mem_bytes: int, cpu_seconds: int) -> None:
    """Best-effort sandbox: cap CPU time and address space. POSIX only."""
    try:
        import resource
        if cpu_seconds > 0:
            hard = int(cpu_seconds * _max_scale()) + 2      # (room to raise it for a big design: _scale_cpu_limit)
            resource.setrlimit(resource.RLIMIT_CPU, (cpu_seconds, hard))
        if mem_bytes > 0:
            # a warm worker (warm_runner) inherits the libraries its server imported beyond what this runner imports
            # before its first job: they are not the job's, so the cap does not count them (it counts a cold runner's
            # own imports, as before)
            mem_bytes += max(0, int(float(os.environ.get("STUDIO_WARM_INHERITED_MB", "0") or 0))) * 1024 ** 2
            try:
                resource.setrlimit(resource.RLIMIT_AS, (mem_bytes, mem_bytes))
            except (ValueError, OSError):
                pass
    except Exception:
        pass


def _max_scale() -> float:
    try:
        from memguard import MAX_SCALE
        return MAX_SCALE
    except Exception:
        return 1.0


def _n_poses(ns) -> int:
    """the poses a round rebuilds the design in: each MOTION parameter's steps + 1, each joint swept"""
    n = 0
    mo = ns.get("MOTION")
    for m in (mo if isinstance(mo, (list, tuple)) else [mo] if isinstance(mo, dict) else []):
        try:
            n += int(m.get("steps", 4)) + 1
        except Exception:
            n += 5
    js = ns.get("JOINTS")
    if isinstance(js, (list, tuple)):
        n += len(js)
    return n


def _scale_cpu_limit(cpu_seconds: int, scale: float) -> None:
    """the CPU limit raised for a design bigger than the one STUDIO_BUILD_TIMEOUT was set for (memguard.design_scale:
    its parts and poses), within the hard limit _apply_resource_limits left room for"""
    try:
        import resource
        soft, hard = resource.getrlimit(resource.RLIMIT_CPU)
        want = int(cpu_seconds * scale)
        if cpu_seconds > 0 and soft != resource.RLIM_INFINITY and want > soft:
            resource.setrlimit(resource.RLIMIT_CPU, (min(want, hard) if hard != resource.RLIM_INFINITY else want, hard))
    except Exception:
        pass


def _collect_shapes(ns):
    """Return (whole_shape, [(name, shape), ...]) from the executed namespace."""
    parts = []
    parts_dict = ns.get("parts")
    if isinstance(parts_dict, dict) and parts_dict:
        for name, shape in parts_dict.items():
            if shape is not None:
                parts.append((str(name), shape))

    whole = ns.get("result")
    if whole is None:
        whole = ns.get("assembly")
    if whole is None and parts:
        # Build a compound from the parts if no explicit whole was provided.
        whole = None

    return whole, parts


def _to_topods(shape):
    """Best-effort conversion of a build123d object to a TopoDS_Shape."""
    for attr in ("wrapped", "shape"):
        inner = getattr(shape, attr, None)
        if inner is not None and inner.__class__.__module__.startswith("OCP"):
            return inner
    if shape.__class__.__module__.startswith("OCP"):
        return shape
    return None


def _shape_stats(shape, corners: Optional[list] = None, check_valid: bool = True):
    """Return (bbox[dx,dy,dz], face_count, is_valid) using build123d/OCP; appends (min, max) to ``corners``.
    ``check_valid=False`` skips the B-rep validity analysis (a PCB copper film: checked when Board.parts built it, and
    80 s here for one with every via)."""
    bbox = [0.0, 0.0, 0.0]
    face_count = 0
    is_valid = True
    try:
        bb = shape.bounding_box()
        size = bb.size
        bbox = [float(size.X), float(size.Y), float(size.Z)]
        if corners is not None:
            corners.append(([bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]))
    except Exception:
        try:
            topo = _to_topods(shape)
            from OCP.Bnd import Bnd_Box
            from OCP.BRepBndLib import BRepBndLib
            box = Bnd_Box()
            BRepBndLib.Add_s(topo, box)
            xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
            bbox = [xmax - xmin, ymax - ymin, zmax - zmin]
        except Exception:
            pass
    try:
        topo = _to_topods(shape)
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_FACE
        exp = TopExp_Explorer(topo, TopAbs_FACE)
        while exp.More():
            face_count += 1
            exp.Next()
    except Exception:
        pass
    try:
        if check_valid:
            topo = _to_topods(shape)
            from OCP.BRepCheck import BRepCheck_Analyzer
            is_valid = bool(BRepCheck_Analyzer(topo).IsValid())
    except Exception:
        pass
    return bbox, face_count, is_valid


def _face_count(shape) -> int:
    try:
        from OCP.TopTools import TopTools_IndexedMapOfShape
        from OCP.TopExp import TopExp
        from OCP.TopAbs import TopAbs_FACE
        m = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape.wrapped, TopAbs_FACE, m)
        return m.Extent()
    except Exception:
        return 100


def _export_step(shape, path_out) -> bool:
    try:
        from build123d import export_step
        export_step(shape, path_out)
        return True
    except Exception:
        pass
    try:
        from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
        from OCP.IFSelect import IFSelect_RetDone
        topo = _to_topods(shape)
        writer = STEPControl_Writer()
        writer.Transfer(topo, STEPControl_AsIs)
        return writer.Write(path_out) == IFSelect_RetDone
    except Exception:
        return False


# A binary glTF with no geometry is ~240 bytes; anything real is much larger.
_EMPTY_GLB_BYTES = 400


def _largest_curve_radius(shape, max_faces: int = 4000) -> float:
    """the largest radius a facet of ``shape``'s mesh must follow: a cylinder's, cone's or sphere's radius, a torus's
    major radius, half the extent of a freeform face (B-spline, revolved, swept); 0 for a part of flat faces"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere, GeomAbs_Torus
    R = 0.0
    for f in shape.faces()[:max_faces]:
        a = BRepAdaptor_Surface(f.wrapped)
        t = a.GetType()
        if t == GeomAbs_Plane:
            continue
        if t == GeomAbs_Cylinder:
            r = a.Cylinder().Radius()
        elif t == GeomAbs_Sphere:
            r = a.Sphere().Radius()
        elif t == GeomAbs_Torus:
            r = a.Torus().MajorRadius()
        elif t == GeomAbs_Cone:
            b = f.bounding_box()
            r = max(b.size.X, b.size.Y, b.size.Z) / 2.0
        else:
            r = f.bounding_box().diagonal / 2.0
        R = max(R, r)
    return R


def _export_glb(shape, path_out, deflection: float) -> bool:
    """Export a GLB preview mesh.

    When the generated code assigns a part into an assembly ``Compound`` (the
    common ``result = Compound(children=[...])`` pattern), the standalone part
    reference no longer tessellates on its own and produces an empty glTF. Wrapping
    a shallow copy in a fresh ``Compound`` restores independent tessellation, so we
    try that first and fall back to a direct export.

    A catalogue part with a real model (boards.detail: a STEP from the FreeCAD or KiCad library) is shown as that
    model, where its envelope sits: the viewer saw every board as boxes. The checks never read a GLB: they keep the
    envelope.
    """
    try:
        from build123d import export_gltf
    except Exception:
        return False
    board_model = False
    try:
        from boards import display_shape
        shown = display_shape(shape, min_dim=1.2)
        board_model = shown is not shape
        if board_model:                          # (a catalogue board's real model: its pins and chips meshed at
            deflection = max(deflection, 0.25)          #  the design's fine tolerance made the Pi 5's GLB 35 MB)
        shape = shown
    except Exception:
        pass

    def raw_compound():
        # the part's own TopoDS in a fresh compound: detached from any assembly Compound like a copy, but without
        # copying the geometry (a shallow copy costs ~0.4 s per part on a 30-part assembly; this ~0.03 s)
        from build123d import Compound
        from OCP.BRep import BRep_Builder
        from OCP.TopoDS import TopoDS_Compound
        c = TopoDS_Compound()
        b = BRep_Builder()
        b.MakeCompound(c)
        b.Add(c, shape.wrapped)
        return Compound(c)

    def copied():
        import copy as _copy
        from build123d import Compound
        return Compound(children=[_copy.copy(shape)])

    # the angular step of the mesh, from the part's size: a chord sagitta under ~0.08 mm on its largest radius (a
    # R56 base drum: 0.1 rad, 63 facets round; a screw head: the 0.3 rad cap). build123d's linear deflection is
    # relative to the part, so on a big smooth body only this angle limits the facets: at a flat 0.3 rad a SolidCraft
    # drum rendered as a 21-sided prism while the build123d twin, with one B-spline fillet, drew smooth (Dec 5).
    #   The radius is the largest radius of the part's curved faces, not half its bounding box: the box made a
    #   swept cable, a long plate's M3 holes and a whole assembly's model.glb one big drum, every small circle in
    #   them meshed at 0.06 rad (~105 facets), and a 5 inch quad's full round went from 36 s to 137 s (Dec 5).
    ang = 0.3
    try:
        import math as _math
        R = max(1.0, _largest_curve_radius(shape))
        ang = min(0.3, max(0.06, 2.0 * _math.acos(max(-1.0, 1.0 - 0.08 / R))))
    except Exception:
        pass
    try:                                                 # freeform (lofted) faces: 0.12 rad at most, or a styled grip
        from build123d import GeomType                  # shows 17 deg facets the surface does not have (twice the
        if any(f.geom_type == GeomType.BSPLINE for f in shape.faces()[:400]):   # triangles, on those parts only)
            ang = min(ang, 0.12)
    except Exception:
        pass
    def coloured():
        # a part whose solids carry their own colours (pcad's drawn bought parts: a QDD actuator's black can, silver
        # flange, yellow XT30): its placed solids, each with its colour, in a fresh compound off any assembly (the
        # part itself, still in the result Compound, exported empty and the plain compound fell back to no colours)
        from build123d import Compound, Solid
        from pcad import solid_colors, _bd_color
        kids = []
        for so, c in solid_colors(shape):
            k = Solid(so.wrapped)
            if c is not None:
                k.color = _bd_color(c)
            kids.append(k)
        return Compound(children=kids)

    if board_model and _board_glb(shape, path_out, deflection, ang):
        return True
    makes = (raw_compound, copied, lambda: shape)
    try:
        from pcad import solid_colors
        own = solid_colors(shape) is not None
    except Exception:                                    # noqa: BLE001
        own = False
    if own:
        makes = (coloured, lambda: shape) + makes        # (children in their own colours: a fresh compound drops them)
    elif any(getattr(c, "color", None) is not None for c in getattr(shape, "children", ())[:1]):
        makes = (lambda: shape,) + makes
    for make in makes:
        try:
            cand = make()
            export_gltf(cand, path_out, binary=True,
                        linear_deflection=deflection, angular_deflection=ang)
        except Exception:
            continue
        if os.path.exists(path_out) and os.path.getsize(path_out) > _EMPTY_GLB_BYTES:
            if board_model:
                _merge_glb(path_out)
            return True

    return os.path.exists(path_out) and os.path.getsize(path_out) > 0


def _board_glb(shape, path_out: str, deflection: float, ang: float) -> bool:
    """a catalogue board's real model as a GLB, one mesh per colour, meshed solid by solid: export_gltf held the
    whole document's triangulation at once (the Pi 5's 425 solids: 2.7 GB peak and 7.5 s for a 7 MB file, which put
    the QDD quadruped's quick tier over its 4 GB limit); this is 1.5 s and ~0 GB extra. Metres, +Y up, as glTF."""
    try:
        import numpy as np
        import trimesh
        from pcad import tessellate_np
        groups: dict = {}

        def leaves(s, col):                       # (the colours sit on the model's children, not on its solids)
            c = getattr(s, "color", None) or col
            kids = list(getattr(s, "children", ()) or ())
            if kids:
                for k in kids:
                    yield from leaves(k, c)
            else:
                yield s, c
        for so, c in leaves(shape, None):
            v, f = tessellate_np(so, deflection, ang)
            if len(f) == 0:
                continue
            rgba = tuple(int(round(255 * x)) for x in tuple(c)[:3]) + (255,) if c is not None else (128, 128, 128, 255)
            groups.setdefault(rgba, []).append((np.asarray(v, float), np.asarray(f)))
        if not groups:
            return False
        meshes = []
        for rgba, parts_ in groups.items():
            off, vs, fs = 0, [], []
            for v, f in parts_:
                vs.append(v)
                fs.append(f + off)
                off += len(v)
            v = np.vstack(vs) / 1000.0
            m = trimesh.Trimesh(np.column_stack([v[:, 0], v[:, 2], -v[:, 1]]), np.vstack(fs), process=False)
            m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=list(rgba), metallicFactor=0.0, roughnessFactor=0.6))   # (a material per colour)
            meshes.append(m)
        trimesh.Scene(meshes).export(path_out)
        return os.path.getsize(path_out) > _EMPTY_GLB_BYTES
    except Exception:
        return False


def _merge_glb(path: str) -> None:
    """a GLB of many small meshes (export_gltf writes one per face: the Pi 5's 19k) as one mesh per colour, so the
    viewer loads it at once; the mesh is the same"""
    try:
        import trimesh
        sc = trimesh.load(path, force="scene")
        if len(sc.geometry) < 200:
            return
        groups: dict = {}
        for node in sc.graph.nodes_geometry:
            tf, gname = sc.graph[node]
            g = sc.geometry[gname]
            m = getattr(g.visual, "material", None)
            col = tuple(getattr(m, "baseColorFactor", None) if getattr(m, "baseColorFactor", None) is not None else (200, 200, 200, 255))
            groups.setdefault(tuple(int(c) for c in col), []).append(g.copy().apply_transform(tf))
        out = trimesh.Scene()
        for col, gs in groups.items():
            mesh = trimesh.util.concatenate(gs)
            mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(baseColorFactor=list(col)))
            out.add_geometry(mesh)
        tmp = path + ".merge.glb"
        out.export(tmp)
        os.replace(tmp, path)
    except Exception:
        pass


def _export_stl(shape, path_out, deflection: float) -> bool:
    try:
        from build123d import export_stl
        export_stl(shape, path_out, tolerance=deflection * 0.5, angular_tolerance=0.2)
        return os.path.exists(path_out) and os.path.getsize(path_out) > 84
    except Exception:
        return False


def _geometry_report(shape, bbox_corners: Optional[tuple] = None) -> dict:
    """Volume / area / solid count / bbox corners: cheap facts the LLM can check its work against."""
    rep = {}
    try:
        solids = shape.solids()
        rep["model_solid_count"] = len(solids)
        vols = [float(s.volume) for s in solids]
        rep["model_volume"] = float(sum(abs(v) for v in vols))
        rep["model_inverted_solids"] = sum(1 for v in vols if v < 0)
    except Exception:
        pass
    try:
        rep["model_area"] = float(shape.area)
    except Exception:
        pass
    try:
        if bbox_corners is not None:
            rep["model_bbox_min"], rep["model_bbox_max"] = [list(map(float, c)) for c in bbox_corners]
        else:
            bb = shape.bounding_box()
            rep["model_bbox_min"] = [float(bb.min.X), float(bb.min.Y), float(bb.min.Z)]
            rep["model_bbox_max"] = [float(bb.max.X), float(bb.max.Y), float(bb.max.Z)]
    except Exception:
        pass
    return rep


def _common_volume(a, b) -> float:
    """overlap volume of two shapes; a part that is a compound of several solids (a set of screws, say) is taken solid
    by solid: OCC's common of a solid with a many-solid compound can report volume that no single pair has"""
    sa, sb = a.solids(), b.solids()
    if len(sa) <= 1 and len(sb) <= 1:
        common = a & b
        return float(sum(s.volume for s in common.solids())) if common is not None else 0.0
    vol = 0.0
    bb = [(s, s.bounding_box()) for s in sb]
    for s1 in sa:
        b1 = s1.bounding_box()
        for s2, b2 in bb:
            if (b1.max.X < b2.min.X or b2.max.X < b1.min.X or b1.max.Y < b2.min.Y or b2.max.Y < b1.min.Y
                    or b1.max.Z < b2.min.Z or b2.max.Z < b1.min.Z):
                continue
            common = s1 & s2
            if common is not None:
                vol += float(sum(s.volume for s in common.solids()))
    return vol


def _common_volume_cached(a, b) -> float:
    """_common_volume through the incremental disk cache, keyed by both shapes' exact fingerprints and placements: a
    pair met before (any earlier build, either backend) is not intersected again. SolidCraft's coil threads are
    multi-span rational surfaces, slower in OCC's booleans than build123d's sweep (the glass bottle: 0.9 s a pair)."""
    try:
        import incr_cache as _ic
    except ImportError:
        from occ_services import incr_cache as _ic
    return float(_ic.memo_value("interference_vol", lambda: _common_volume(a, b), (a, b), min_s=0.02))


def _interference(parts, budget_s: float = 20.0):
    """Pairwise overlap volume between named parts of an assembly (bbox pre-filter, time-boxed)."""
    import time as _time
    t0 = _time.time()
    out = []
    boxes = []
    for name, shp in parts:
        try:
            boxes.append(shp.bounding_box())
        except Exception:
            boxes.append(None)
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            if _time.time() - t0 > budget_s:
                return out
            a, b = boxes[i], boxes[j]
            if a is None or b is None:
                continue
            if (a.max.X < b.min.X or b.max.X < a.min.X or a.max.Y < b.min.Y or b.max.Y < a.min.Y
                    or a.max.Z < b.min.Z or b.max.Z < a.min.Z):
                continue
            try:                                # (through the disk cache: the same two shapes where they were, the
                vol = _common_volume_cached(parts[i][1], parts[j][1])      # same answer; seconds for threads)
            except Exception:
                continue
            if vol > 1e-6:
                vmin = min(float(sum(s.volume for s in parts[i][1].solids())), float(sum(s.volume for s in parts[j][1].solids()))) or 1.0
                out.append({"a": parts[i][0], "b": parts[j][0], "volume": vol, "fraction": vol / vmin})
    return out


class _Ctx:
    """What the check steps share: the program namespace, the job, the result being filled, the parts."""

    def __init__(self, **kw):
        self.__dict__.update(kw)


def run_job(job: dict) -> dict:
    if os.environ.get("PROMETHEUS_STACKS"):          # a speed hunt: every N s, where the job is (its Python stack)
        import faulthandler
        import tempfile
        _stk = open(os.path.join(tempfile.gettempdir(), f"prometheus_stacks_{os.getpid()}.txt"), "w")
        faulthandler.dump_traceback_later(float(os.environ["PROMETHEUS_STACKS"]), repeat=True, file=_stk)
    global _PROGRAM_FILE
    code = job.get("code", "")
    out_dir = job.get("out_dir", ".")
    _PROGRAM_FILE = str(job["program_file"]) if job.get("program_file") else None
    deflection = float(job.get("deflection", 0.1))
    os.makedirs(out_dir, exist_ok=True)

    result = {
        "ok": False,
        "error": None,
        "traceback": None,
        "model_step": None,
        "model_glb": None,
        "parts": [],
    }
    _t0 = [time.time()]
    result["timings"] = {}
    _emit = _event_writer(job.get("events_path"), result)   # preview first: geometry, then each check as it ends
    _emit("start", pid=os.getpid())

    def _mark(phase: str) -> None:              # seconds per phase: what a speed pass should attack next
        now = time.time()
        result["timings"][phase] = round(result["timings"].get(phase, 0.0) + now - _t0[0], 2)
        _t0[0] = now

    def _check_error(check: str, e: Exception) -> None:
        # a check that crashes (a missing module, a kernel fault) must not read as a check that passed
        result.setdefault("check_errors", []).append({"check": check, "error": f"{type(e).__name__}: {e}"[:200]})

    # MOTION's poses run in forked processes, which needs OpenCascade's thread pool unstarted (kinematics.make_fork_safe)
    _motion_forks = False
    if job.get("motion_jobs", 2) != 1 and "MOTION" in code:
        try:
            _here0 = os.path.dirname(os.path.abspath(__file__))
            if _here0 not in sys.path:
                sys.path.insert(0, _here0)
            from kinematics import make_fork_safe
            _motion_forks = make_fork_safe()
        except Exception:
            pass
    # Import the kernel up front so a missing install produces a clean error.
    try:
        import build123d  # noqa: F401
    except Exception as e:
        result["error"] = (
            "build123d is not installed in this environment. "
            "Install it with: pip install -r occ_services/requirements-occ.txt "
            f"(import error: {e})"
        )
        return result

    _here = os.path.dirname(os.path.abspath(__file__))
    if _here not in sys.path:
        sys.path.insert(0, _here)  # exposes the `pcad` helper library to generated code

    _R = None                                    # a warm session (watch mode, the viewer): re-run only what changed
    try:
        import reactive as _reactive
        _R = _reactive.session()
        if _R is not None and not _motion_forks:
            from kinematics import make_fork_safe
            if not make_fork_safe():             # (the session's next holder is forked after the program)
                _R = None
    except Exception:
        _R = None
    _POSE_R[0] = None
    if _R is None and _motion_forks and _incr_on() and os.environ.get("PROMETHEUS_REACTIVE_MOTION", "1") != "0":
        try:                                     # MOTION's forked poses re-run only what the pose parameter reaches,
            import reactive as _reactive         # the rest from this build's main run (a reactive run of its own)
            if _reactive.enabled():
                _R = _reactive.Reactive()
        except Exception:
            _R = None
    ns = _R.namespace(_program_ns()) if _R is not None else _program_ns()
    stdout_buf = io.StringIO()
    _fix_compound_volume()
    _fast_moved()
    try:
        import pcad as _pcad
        _pcad.FILLET_LOG.clear()
    except Exception:
        _pcad = None
    try:                                         # (a Compound built from another's children no longer empties it)
        import incr_cache
        incr_cache.keep_compounds_whole()
    except Exception:
        pass
    memo_main = _incr_on()                       # the main run through the boolean memo + the incremental cache
    if memo_main and os.environ.get("PROMETHEUS_INCR_BBOX", "1") != "0":
        _memo_bboxes()
    if memo_main:
        try:
            import incr_cache
            incr_cache.keep_keys_on_copy()
        except Exception:
            pass
    _memo_base = _motion_forks or ("MOTION" in code and not os.environ.get("PROMETHEUS_NO_BOOL_MEMO"))
    if _memo_base:                       # the modelled pose fills the boolean memo MOTION's poses use, wherever they
        #                                  run (here, forked, in a check-graph worker; Nov 16: filled only when they
        #                                  forked, a graph worker's poses re-ran every boolean)
        _memo_booleans()                 # (installed after it, every child paid a cold first pose: the dog's MOTION
    os.environ["PROMETHEUS_DEFER_ROUTES"] = "1" if job.get("defer_routes") else ""   # (a draft round: cable
    #   routes wait for the full round - the parts round them still move; an env value, so the reactive memo keeps
    #   the two apart)
    try:                                 #  73 -> 37 s on 4 cores)
        compiled = compile(code, "<generated_model>", "exec")
        if memo_main:
            _memo_booleans()
            if _motion_forks:            # that in-memory memo, as the cold path has it here, with the disk tier behind
                _MEMO["disk"] = True     # it (identical results share one TShape, as they do cold: a fresh shape per
            else:                        # hit held the cycloidal drive's form check past its 4 GB in a forked worker)
                _MEMO["strong"] = True   # no memo cold here: the disk tier alone, a fresh shape per hit, as computed
            _SELECT_GUARD.update(armed=True, tripped=False)
        try:
            from kinematics import occ_threads           # (OCC's threads for the program: a fork-safe process has none)
            with contextlib.redirect_stdout(stdout_buf), occ_threads(), \
                    (_memo_active() if (_memo_base or memo_main) else contextlib.nullcontext()):
                if _R is not None:
                    _R.on_hit = lambda: _MEMO.__setitem__("hits", _MEMO["hits"] + 1)
                    _rs = _R.run(code, ns)
                    if _R is _reactive.session():    # (a session's stats in the result; a build's own executor,
                        result["reactive"] = _rs     #  for its MOTION poses, leaves the result as it was)
                else:
                    exec(compiled, ns, ns)
            if _SELECT_GUARD["tripped"]:
                raise _MemoUnsafe()
        except _MemoUnsafe:                      # it asked how a cached shape was made: run it again, no memo
            _SELECT_GUARD.update(armed=False)
            result["memo_redo"] = True
            if _R is not None:
                _R.reset()
                _R = None
                result.pop("reactive", None)
            ns = _program_ns()
            stdout_buf = io.StringIO()
            if _pcad is not None:
                _pcad.FILLET_LOG.clear()
            with contextlib.redirect_stdout(stdout_buf):
                exec(compiled, ns, ns)
        finally:
            _SELECT_GUARD.update(armed=False)
            _MEMO["strong"] = False              # MOTION's re-runs use the memo as they always have (in memory first)
        if _pcad is not None and _pcad.FILLET_LOG:
            result["fillet_report"] = list(_pcad.FILLET_LOG)[:200]
    except Exception:
        result["error"] = "Execution failed while building the model."
        result["traceback"] = _tb.format_exc()
        return result

    normalize_decls(ns)                          # (LOADS, MIRRORED {plane, parts}, ACTUATORS -> the names checks read)
    if _R is not None:                           # the session's next round starts from this one's program state
        _POSE_R[:] = [_R, os.getpid()]           # (and MOTION's forked poses from it: _step_motion)
        try:
            import warm_runner
            warm_runner.handoff()
        except Exception:
            pass
    whole, parts = _collect_shapes(ns)
    _dn = [str(n) for n, s_ in (ns.get("parts").items() if isinstance(ns.get("parts"), dict) else parts)
           if getattr(s_, "deferred", False)]       # (the program's own dict: the copies made since lose the mark)
    if _dn:                                           # (cables a draft round left unrouted: the full round routes them)
        result["deferred_parts"] = _dn
    _mark("program")
    try:                                         # the work ahead scales with the design: so do the CPU guards
        from memguard import design_scale
        _scale = design_scale(len(parts), _n_poses(ns))
    except Exception:
        _scale = 1.0
    if _scale > 1:
        _scale_cpu_limit(int(job.get("cpu_seconds", 0) or 0), _scale)
        result["cpu_scale"] = _scale
    _emit("program", seconds=result["timings"].get("program"), n_parts=len(parts), scale=_scale)
    _paints: list = []                               # (SolidCraft copies to paint once the parts are exported)
    _sc = sys.modules.get("scraft")                  # the SolidCraft designs the program read (scraft.parts / values):
    if _sc is not None and getattr(_sc, "LOADED", None):   # beside the build's files, so the person can open the very
        try:                                         # design these parts came from in SolidCraft and edit it there
            import shutil as _sh
            _dst = os.path.join(out_dir, "solidcraft")
            os.makedirs(_dst, exist_ok=True)
            _rows = []
            for _f in list(_sc.LOADED):
                if not os.path.exists(_f):
                    continue
                _copy = os.path.join(_dst, os.path.basename(_f))
                _side = _f + ".parts"
                if os.path.isdir(_side):
                    _sh.copytree(_side, os.path.join(_dst, os.path.basename(_side)), dirs_exist_ok=True)
                import hashlib as _hl                # in the viewer's colours (the program's COLORS), so it opens
                from render_mesh import parse_colors as _pc   # coloured in SolidCraft; painted once per design + scheme
                _cols = _pc(ns.get("COLORS") or {})
                _extra = ([(n, os.path.join(out_dir, f"{_safe_name(n)}.step")) for n, _s in parts]
                          if len(_sc.LOADED) == 1 else [])   # (one design: the parts not in it are the program's own)
                _key = _hl.sha1(open(_f, "rb").read() + json.dumps(sorted(_cols.items())).encode()
                                + json.dumps(sorted(n for n, _s in parts)).encode()).hexdigest()
                _stamp = _copy + ".painted"
                if not (os.path.exists(_copy) and os.path.exists(_stamp) and open(_stamp).read() == _key):
                    _sh.copyfile(_f, _copy)
                    if os.path.exists(_stamp):       # (an unpainted copy has no stamp: a paint cut short is redone)
                        os.remove(_stamp)
                    try:                             # painted in the background: opening the copy headless
                        _paints.append((_copy, _cols, ns.get("PURCHASED") or (), _stamp, _key, _extra))   # (after
                        #   the parts' STEP files are written: the program's own parts go into the copy) recomputes its whole
                    except Exception as _e:          # timeline (26 s of a 75 s round, Dec 7) and nothing in the
                        result.setdefault("check_errors", []).append({"check": "solidcraft_paint", "error": str(_e)[:300]})
                        #   round reads the colours; an uncoloured copy is still the design until it lands
                _lstamp = str(_sc.live_colors_file(_f).with_suffix(".key"))   # open in SolidCraft: rebuilt and
                try:                                 # painted in their own tab (from_script shows a rebuild there at
                    _bt = list(ns.get("PURCHASED") or ()) if isinstance(ns.get("PURCHASED"), (list, tuple, set)) else []
                    with open(_sc.live_colors_file(_f), "w") as _fh:   # once, in these colours)
                        json.dump({"colors": {k: list(v) for k, v in _cols.items()}, "bought": _bt}, _fh)
                    if not (os.path.exists(_lstamp) and open(_lstamp).read() == _sc.live_key(_f, _cols)):
                        if _sc.show_live(_f, _cols, _bt):
                            with open(_lstamp, "w") as _fh:   # (keyed on the painted file: the next round skips it)
                                _fh.write(_sc.live_key(_f, _cols))
                except Exception as _e:
                    result.setdefault("check_errors", []).append({"check": "solidcraft_live", "error": str(_e)[:300]})
                _row = {"design": os.path.basename(_f), "file": f"solidcraft/{os.path.basename(_f)}", "source": _f}
                _mesh = sorted({str(w.get("body")) for w in getattr(_sc, "WARNINGS", []) or []
                                if w.get("design") == _f and w.get("loaded") == "mesh"})
                if _mesh:                            # bodies read from SolidCraft's tessellation (planar faces only)
                    _row["mesh_loaded"] = _mesh
                _rows.append(_row)
                try:                                 # scdesign.edge_break's fallbacks (edges SolidCraft would not round
                    _fr = _sc.fillet_rows(_f)        #  at the asked size): the rounding check reads them as it reads
                except Exception:                    #  pcad.edge_break's (FILLET_LOG) for a build123d program
                    _fr = []
                if _fr:
                    result["fillet_report"] = (list(result.get("fillet_report") or []) + _fr)[:200]
                _off = _sc.off_library(_f)           # SolidCraft + Prometheus: the bought parts are the harness's
                if _off and isinstance(ns.get("PURCHASED"), (list, tuple, set)):   # the program says what is bought: a
                    _bt = {str(x) for x in ns["PURCHASED"]}                        # designed part named after what it
                    _off = {n: w for n, w in _off.items() if n.split("#")[0] in _bt}   # serves (battery_pad) is not
                if _off:
                    result.setdefault("off_library", {}).update(_off)
            if _rows:
                result["solidcraft"] = _rows
        except Exception as _e:
            result.setdefault("check_errors", []).append({"check": "solidcraft", "error": str(_e)[:300]})
    _boards_found = {}
    _att_cache = {}                              # the fastening graph, built once (motion integrity and the report)
    try:                                         # catalogue electronics (boards.board()): bought, with mass and colour
        from boards import apply_catalogue
        _boards_found = apply_catalogue(ns, parts)
    except Exception:
        _boards_found = {}
    try:                                         # stand-ins (PLACEHOLDER, unverified catalogue sizes): striped, listed
        from boards import placeholders
        _ph = placeholders(ns, parts, _boards_found)
        if _ph:
            result["placeholders"] = _ph
        from boards import references
        _refs = references(ns, parts)
        if _refs:
            result["references"] = _refs
    except Exception:
        pass
    imp = ns.get("IMPROVE")                      # the design's own list of what to improve next (shown in the viewer)
    if isinstance(imp, (list, tuple)):
        rows = [{"what": str(x)} if isinstance(x, str) else
                {"what": str(x.get("what", "")), **({"why": str(x["why"])} if x.get("why") else {}),
                 **({"parts": [str(n) for n in ([x["parts"]] if isinstance(x["parts"], str) else x["parts"])]}
                    if x.get("parts") else {})}
                for x in imp if isinstance(x, (str, dict))]
        if rows:
            result["improve"] = [r for r in rows if r["what"].strip()]

    if whole is None and not parts:
        result["error"] = (
            "The generated code did not define a global 'result' (or 'assembly'), "
            "nor a non-empty 'parts' dict. Assign the final build123d shape to 'result'."
        )
        return result

    def _count_seams(shape):                 # split faces of one surface: lines on the drawing with no edge
        try:
            from form_check import seam_lines
            return len(seam_lines(shape))
        except Exception:
            return None

    _bought_names = set(str(x) for x in (ns.get("PURCHASED") or []))

    def _scoops(name, shape):                # holes cut into a round: a visible scoop on a printed part
        if name in _bought_names:
            return None
        try:
            from form_check import hole_scoops
            return hole_scoops(shape) or None
        except Exception:
            return None

    def _count_solids(shape):
        try:
            return len(shape.solids())
        except Exception:
            return None

    def _pieces(shape):                      # where the separate solids of a part are (smallest first)
        try:
            sol = shape.solids()
            if len(sol) < 2:
                return None
            out = []
            for so in sorted(sol, key=lambda q: q.volume)[:4]:
                b = so.bounding_box(optimal=False)
                out.append({"volume": round(so.volume, 2), "center": [round(v, 1) for v in (b.center().X, b.center().Y, b.center().Z)],
                            "size": [round(v, 1) for v in (b.size.X, b.size.Y, b.size.Z)]})
            return out
        except Exception:
            return None

    # a designed PCB's copper and pad films (35 um sheets, ~20k faces each with every via and pour cut-out): no
    # mechanics in them, so the per-part stats and the geometric checks skip them; mass, exports and renders keep them
    _films = set()
    if isinstance(ns.get("PCBS"), dict):
        for _b in ns["PCBS"].values():
            _bn = getattr(_b, "name", "")
            _films |= {n for n, _ in parts if _bn and n.startswith((f"{_bn}_copper", f"{_bn}_pads"))}
    # Export each named part.
    exported_parts = []
    part_corners: list = []
    _part_hash: dict = {}                         # name -> content hash of its exports (the geometry event's "hash")
    pending = []                                  # parts whose STEP and stats follow the geometry event
    def _glb_one(item):
        shape, glb_path = item
        t_part = time.perf_counter()
        glb_ok = _export_glb(shape, glb_path, deflection)
        try:                                      # the mesh off again, as the stats' bounding box took it off
            from OCP.BRepTools import BRepTools   # right after the GLB before (the next part's GLB must mesh a
            BRepTools.Clean_s(shape.wrapped)      # shape shared with this one afresh, as it did)
        except Exception:
            pass
        return glb_ok, time.perf_counter() - t_part

    missed = []
    for name, shape in parts:
        safe = _safe_name(name)
        step_file = f"{safe}.step"
        glb_file = f"{safe}.glb"
        pk = _part_key(shape, deflection, name not in _films, name in _bought_names, name in _films)
        _part_hash[name] = pk[:16] if pk else None
        hit = _part_get(pk, out_dir, step_file, glb_file)   # the same part in an earlier build: its files + stats
        if hit is not None:
            part_corners.append(hit.pop("_corners"))
            exported_parts.append({"name": name, **hit})
            continue
        exported_parts.append({"name": name, "step": None, "glb": None})
        part_corners.append(None)
        missed.append((len(exported_parts) - 1, name, shape, pk, step_file, glb_file))
    _pj = _part_jobs(len(missed))                 # the parts the cache did not have: over forked workers when many
    glb_items = [(shape, os.path.join(out_dir, glb_file)) for _i, _n, shape, _pk, _sf, glb_file in missed]
    glb_res = _par_map(glb_items, _glb_one, _pj) if _pj > 1 else [_glb_one(it) for it in glb_items]
    for (i, name, shape, pk, step_file, glb_file), (glb_ok, t_glb) in zip(missed, glb_res):
        exported_parts[i]["glb"] = glb_file if glb_ok else None
        pending.append((i, name, shape, pk, step_file, t_glb))
    if _pj > 1:
        result["part_jobs"] = _pj
    # preview first: every part's GLB is written, the model can be shown; STEP files and part stats follow
    _emit("geometry", out_dir=out_dir, parts=[{**{k: p.get(k) for k in ("name", "glb", "step")},
                                               "hash": _part_hash.get(p["name"])} for p in exported_parts],
          colors=_jsonable(ns.get("COLORS") or ns.get("colors")), purchased=_jsonable(ns.get("PURCHASED")))
    def _facts(idx):                     # one pending part's STEP and stats: no state left behind but the bounding
        out = []                         # box's (build123d's bounding_box() wipes a mesh; the GLB loop wiped it already)
        for j in idx:
            _i, name, shape, pk, step_file, t_glb = pending[j]
            t_part = time.perf_counter()
            step_ok = _export_step(shape, os.path.join(out_dir, step_file))
            corners: list = []
            bbox, face_count, is_valid = _shape_stats(shape, corners, check_valid=name not in _films)
            out.append((j, step_ok, corners, {
                "step": step_file if step_ok else None,
                "bbox": bbox,
                "face_count": face_count,
                "is_valid": is_valid,
                "solids": _count_solids(shape),
                "pieces": _pieces(shape),
                "seams": None if (name in _bought_names or name in _films) else _count_seams(shape),   # (bought: not ours)
                "scoops": _scoops(name, shape),
            }, time.perf_counter() - t_part))
        return out
    # the pending parts' STEP files and stats in forked children, binned by face count (dog: 7 s on one core)
    _hs = []
    try:
        from kinematics import cores as _ncores, fork_call, fork_safe
        if _motion_forks and fork_safe() and len(pending) >= 8 and _ncores() >= 2 and job.get("fork_exports", True):
            _bins = [[] for _ in range(min(_ncores(), 8))]
            _load = [0] * len(_bins)
            for _j in sorted(range(len(pending)), key=lambda j: -_face_count(pending[j][2])):
                _k = _load.index(min(_load))
                _bins[_k].append(_j)
                _load[_k] += _face_count(pending[_j][2]) + 50
            _hs = [fork_call(lambda b=b: _facts(sorted(b))) for b in _bins if b]
    except Exception:
        _hs = []
    _got = {f[0]: f for h in _hs for f in h.result()} if _hs else {f[0]: f for f in _facts(range(len(pending)))}
    for j, (i, name, shape, pk, step_file, t_glb) in enumerate(pending):
        _, step_ok, corners, row, t_stats = _got[j]
        part_corners[i] = corners[0] if corners else None
        exported_parts[i].update(row)
        if part_corners[i] is not None:
            _part_put(pk, exported_parts[i], part_corners[i], out_dir, t_glb + t_stats)
    part_corners = [c for c in part_corners if c is not None]
    result["parts"] = exported_parts
    for _a in _paints:                                   # (the per-part STEP files the copy takes in exist now)
        try:
            _paint_later(*_a)
        except Exception as _e:
            result.setdefault("check_errors", []).append({"check": "solidcraft_paint", "error": str(_e)[:300]})
    if isinstance(ns.get("PURCHASED"), (list, tuple)):   # (now, not at the end: the early mesh verdict reads it,
        result["purchased"] = [str(x) for x in ns["PURCHASED"]]   # or calls a bought motor's solids a broken part)
    _tensors: dict = {}
    try:                                                 # mass properties (balance, CG, inertia) for the designer
        result["mass"] = _mass_properties(parts, ns, _tensors)
    except Exception as e:
        _check_error('mass', e)
    if isinstance(ns.get("ROCKET"), dict) and result.get("mass"):   # stability, thrust, gimbal authority
        try:
            from rocket_check import check as rocket_check
            result["rocket"] = rocket_check(ns["ROCKET"], result["mass"])
        except Exception as e:
            result["rocket"] = {"problems": [f"ROCKET check failed: {type(e).__name__}: {e}"]}
    _mark("mass")
    if isinstance(ns.get("BALANCE"), dict) and _tensors and job.get("balance", True):   # reaction-wheel / two-wheeled balancing
        try:
            from balance import report as _balance_report
            _bd = dict(ns["BALANCE"])
            _ro = _bd.get("rolling")
            if isinstance(_ro, dict) and not _ro.get("radius"):     # the wheel's radius from its parts
                _w0 = _ro["wheels"][0]
                _w0 = [_w0] if isinstance(_w0, str) else list(_w0)
                _pd = dict(parts)
                _bb = [_pd[n].bounding_box() for n in _w0 if n in _pd]
                _ax = [abs(float(v)) for v in _ro["axis"][1]]
                _ax = [v / (sum(a * a for a in _ax) ** 0.5) for v in _ax]
                _sz = [max(tuple(b.max)[i] for b in _bb) - min(tuple(b.min)[i] for b in _bb) for i in range(3)]
                _bd["rolling"] = {**_ro, "radius": max(_sz[i] / 2 for i in range(3) if _ax[i] < 0.5)}
            result["balance"] = _balance_report(_tensors, _bd, quick=not job.get("balance_full", True))
        except Exception as e:
            result["balance"] = {"problems": [f"BALANCE: check failed: {e}"], "notes": [], "modes": []}
        _mark("balance")
    # a designed PCB's copper and pad films (35 um sheets, ~20k faces each with every via and pour cut-out) carry no
    # mechanics: the geometric checks below skip them (they kept a 160-part cube's round at 18 min and ran its board
    # check out of memory); mass, the exports and the renders keep them
    _parts_all = parts
    if _films:
        parts = [(n, s_) for n, s_ in parts if n not in _films]
        result["pcb_films_unchecked"] = sorted(_films)
    # the checks, one function each (below run_job, in this order): each one's crash is reported as NOT CHECKED
    # (check_errors) instead of ending the build, and its seconds go to check_seconds
    c = _Ctx(ns=ns, job=job, code=code, result=result, parts=parts, parts_all=parts, parts_all_with_films=_parts_all,
             films=_films, boards_found=_boards_found, att_cache=_att_cache, tensors=_tensors, fn_outputs={},
             check_error=_check_error, mark=_mark, emit=_emit)
    _release_before_checks()
    def _model_export(whole, parts, _check_error):
        """the whole model's STEP / GLB / STL and its report (bbox, faces, validity, solids, SPEC): no check reads them,
        so the check graph runs this while its workers check (parts = every part, the copper films too)"""
        # Determine the whole-model shape for a combined export.
        from_parts = False
        try:                                  # result = Compound(children=list(parts.values())): the parts together
            kids = list(getattr(whole, "children", None) or []) if whole is not None else []
            from_parts = bool(parts) and len(kids) == len(parts) and {id(k) for k in kids} == {id(sh) for _, sh in parts} \
                and len(part_corners) == len(parts)
        except Exception:
            from_parts = False
        if whole is None and parts:
            try:
                from build123d import Compound
                whole = Compound(children=[s for _, s in parts])
                from_parts = len(part_corners) == len(parts)
            except Exception:
                whole = parts[0][1]

        files = job.get("model_files", True)  # (a quick round: no whole-model STEP / GLB - downloads no check
        if not files:                         #  reads, 14 s of a Microduck round; the full tier writes them. An older
            for f_ in ("model.step",) + (("model.glb",) if any(p.get("glb") for p in exported_parts)
                                                    else ()):     # round's are removed: never a stale download)
                try:
                    os.remove(os.path.join(out_dir, f_))
                except OSError:
                    pass
        if whole is not None:
            if files and _export_step(whole, os.path.join(out_dir, "model.step")):
                result["model_step"] = "model.step"
            if ((files or not any(p.get("glb") for p in exported_parts))   # (the only preview of a design
                    and not job.get("skip_model_glb")                         #  whose parts have no GLB of their own)
                    and _export_glb(whole, os.path.join(out_dir, "model.glb"), deflection)):
                result["model_glb"] = "model.glb"     # (the viewer's checks skip it: it shows each part's own GLB,
                #                                         and the whole model's was 10 of the robot dog's last 37 s)
            if from_parts:        # the model is its parts together: their stats already describe it (no second analysis)
                lo = [min(c[0][k] for c in part_corners) for k in range(3)]
                hi = [max(c[1][k] for c in part_corners) for k in range(3)]
                result["model_bbox"] = [float(hi[k] - lo[k]) for k in range(3)]
                result["model_face_count"] = sum(p["face_count"] or 0 for p in exported_parts)
                result["model_is_valid"] = all(p["is_valid"] for p in exported_parts)
                result.update(_geometry_report(whole, (lo, hi)))
            else:
                bbox, face_count, is_valid = _shape_stats(whole)
                result["model_bbox"] = bbox
                result["model_face_count"] = face_count
                result["model_is_valid"] = is_valid
                result.update(_geometry_report(whole))
            if parts and len(parts) > 1:     # count per part: a compound can merge two instances that share one shape
                try:
                    result["model_solid_count"] = sum(len(sh.solids()) for _, sh in parts)
                except Exception as e:
                    _check_error("solids", e)
            if job.get("export_stl", True) and _export_stl(whole, os.path.join(out_dir, "model.stl"),
                                                           deflection):   # (always: the renders are drawn from it)
                result["model_stl"] = "model.stl"
            spec = ns.get("SPEC")
            if isinstance(spec, dict):
                try:
                    from pcad import check_spec
                    result["spec_report"] = check_spec(whole, spec)
                except Exception as e:
                    result["spec_report"] = {"error": f"spec check failed: {e}"}

    import check_graph                                  # the checks as a dependency graph (check_graph.py): shared
    _cg_mode = check_graph.mode(job)                    # nodes, stored answers by content, worker processes, events
    if _cg_mode == "verify":                            # both engines, compared key by key
        _legacy = check_graph.legacy_copy(c)
        _run_steps_in_order(_legacy)                    # (the old loop exactly as it was: before the shared boxes)
    if os.environ.get("PROMETHEUS_BBOX_MEMO", "1") != "0":
        check_graph.install_bbox_memo()                 # each part's bounding box once, for every check that asks
    if os.environ.get("PROMETHEUS_VOLUME_MEMO", "1") != "0":
        check_graph.install_volume_memo()               # and each shape's exact volume
    _model_done, _late_errors = [], []

    def _model_idle():                    # (in a worker of its own: its keys and errors come back)
        errs = []

        def run():
            _model_export(whole, _parts_all, lambda check, e: errs.append(
                {"check": check, "error": f"{type(e).__name__}: {e}"[:200]}))
            return errs
        key = [whole, [(n, s_) for n, s_ in _parts_all], exported_parts, part_corners, ns.get("SPEC"),
               job.get("export_stl", True), deflection, job.get("model_files", True)]   # (replayed when all of it is the same)
        check_graph.run_stored(job, "model_export", key, out_dir, result, run)
        return errs

    def _model_finished(errs):
        _late_errors.extend(errs)
        _model_done.append(True)
    if _cg_mode in ("graph", "verify"):
        check_graph.run_checks(c, idle=[check_graph.IdleTask(_model_idle, _model_finished, "model_export")])
        _mark("checks_wall")
        if _cg_mode == "verify":
            result.setdefault("check_graph", {})["verify"] = check_graph.compare(_legacy.result, result)
    else:
        _run_steps_in_order(c)

    if not _model_done:                   # (the old loop: after the checks, as before)
        _model_export(whole, _parts_all, _check_error)
    elif _late_errors:                    # its errors after the checks' own, where the old loop put them
        result.setdefault("check_errors", []).extend(_late_errors)

    try:                                  # how often a pose reused a placed mesh (kinematics._placed)
        from kinematics import MESH_STATS
        if any(MESH_STATS.values()):
            result["mesh_cache"] = dict(MESH_STATS)
    except Exception:
        pass
    try:                                  # what came from earlier builds (incr_cache: booleans, meshes)
        from incr_cache import STATS as _incr
        if any(_incr.values()):
            result["incr_cache"] = {k: (round(v, 2) if isinstance(v, float) else v) for k, v in _incr.items()}
    except Exception:
        pass
    _mark("export_model_and_report")
    # A model is only "ok" if we produced at least one previewable artifact.
    produced_preview = bool(result["model_glb"]) or any(p.get("glb") for p in exported_parts)
    if not produced_preview:
        result["error"] = "Model built but no GLB/STEP artifacts could be exported."
        return result

    result["ok"] = True
    _emit("built", model_glb=result.get("model_glb"), model_step=result.get("model_step"))
    return result


def _run_steps_in_order(c):
    """the old engine: every step in _CHECK_STEPS order in this process (PROMETHEUS_CHECK_GRAPH=0)"""
    result = c.result
    emit = getattr(c, "emit", None)                     # the runner's event stream, when it has one
    step_log = os.environ.get("PROMETHEUS_STEP_LOG")   # PROMETHEUS_STEP_LOG=1: each step's seconds and the
    for _step in _CHECK_STEPS:                           # process's peak memory to stderr (which step blew up)
        _ts = time.time()
        try:
            _step(c)
        except Exception as e:                          # a step's own handlers missed it: never a silent pass
            c.check_error(_step.__name__[len("_step_"):], e)
        _cs = result.setdefault("check_seconds", {})
        _cs[_step.__name__[6:]] = round(_cs.get(_step.__name__[6:], 0.0) + time.time() - _ts, 2)
        if step_log:
            try:
                import resource as _res
                _peak = _res.getrusage(_res.RUSAGE_SELF).ru_maxrss / 1024.0
                _kids = _res.getrusage(_res.RUSAGE_CHILDREN).ru_maxrss / 1024.0
            except Exception:                           # noqa: BLE001
                _peak = _kids = 0.0
            print(f"[step] {time.strftime('%H:%M:%S')} {_step.__name__[6:]:18s} {time.time() - _ts:7.1f} s  peak {_peak:6.0f} MB  children {_kids:6.0f} MB",
                  file=sys.stderr, flush=True)
        if emit is not None:
            emit("check", step=_step.__name__[6:], seconds=_cs[_step.__name__[6:]], delta=True)


def _graph_attachment(c):
    """the fastening graph, built once for MOTION (its per-pose integrity) and the fastening check (check_graph)"""
    ns, parts = c.ns, c.parts
    if not ((ns.get("MOTION") and parts) or len(parts) > 1):
        return
    try:
        from function_check import attachment_report as _att_rep
        c.att_cache["att"] = _att_rep(parts, ns.get("JOINS"), list(c.boards_found), ns.get("ROOT"),
                                      ns.get("JOINTS") if isinstance(ns.get("JOINTS"), (list, tuple)) else None)
    except Exception:
        pass                                            # MOTION and the fastening check build it again and say why


def _step_mesh(c):
    """size_limit mesh"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if len(parts) > MAX_CHECK_PARTS:                    # never silent: say which checks a very large model skips
        result["skipped_checks"] = {"parts": len(parts), "limit": MAX_CHECK_PARTS,
                                    "checks": ["interference", "floating parts", "screw access", "feature audit",
                                               "mesh validity"]}
    if 1 < len(parts) <= MAX_CHECK_PARTS:               # parts the mesh-based checks cannot use (named, not '?')
        try:
            from kinematics import _manifold
            result["nonmanifold_parts"] = [n for n, sh in parts if _manifold(sh) is None]
            if result["nonmanifold_parts"]:
                from kinematics import mesh_defect
                result["nonmanifold_where"] = {n: mesh_defect(sh) for n, sh in parts if n in result["nonmanifold_parts"]}
        except Exception as e:
            _check_error('mesh', e)


METALS = ("alumin", "steel", "brass", "bronze", "copper", "titanium", "magnesium", "6061", "7075")
CHOICE_FIELDS = ("needs", "pick", "over")


def normalize_decls(ns: dict) -> dict:
    """The grouped declarations into the names the checks read (the old names still work and win):
    LOADS = {"external": [...], "springs": [...], "friction": {...}, "gravity": [x, y, z]} -> EXTERNAL_LOADS, SPRINGS,
    FRICTION, GRAVITY; ACTUATORS (one entry per
    MOTION parameter or JOINTS name, with stall_Nm and safety) -> ACTUATOR_TORQUE and TORQUE_LIMIT where those do not
    already say. What it wrote last time is taken back first (a warm namespace outlives the round that declared it)."""
    for k, v in (ns.pop("_NORMALIZED", None) or {}).items():
        if ns.get(k) is v:
            del ns[k]
    wrote = {}
    _set = ns.__setitem__
    def put(k, v):
        _set(k, v)
        wrote[k] = v
    loads = ns.get("LOADS")
    if isinstance(loads, dict):
        for k, old_name in (("external", "EXTERNAL_LOADS"), ("springs", "SPRINGS"), ("friction", "FRICTION"),
                            ("gravity", "GRAVITY")):
            if loads.get(k) is not None and ns.get(old_name) is None:
                put(old_name, loads[k])
    acts = ns.get("ACTUATORS")
    if isinstance(acts, dict):
        joints = {str(j.get("name") or j.get("part")) for j in (ns.get("JOINTS") or []) if isinstance(j, dict)}
        params = {str(m.get("param")) for m in ([ns["MOTION"]] if isinstance(ns.get("MOTION"), dict) else ns.get("MOTION") or [])
                  if isinstance(m, dict)}
        drive, limit = dict(ns.get("ACTUATOR_TORQUE") or {}), dict(ns.get("TORQUE_LIMIT") or {})
        for k, a in acts.items():
            if not isinstance(a, dict) or not a.get("stall_Nm"):
                continue
            if k in params and k not in drive and ns.get("ACTUATOR_TORQUE") is None:
                drive[k] = float(a["stall_Nm"])
            if k in joints and k not in limit and ns.get("TORQUE_LIMIT") is None:
                limit[k] = float(a["stall_Nm"]) / float(a.get("safety", 2.0))
        if drive and ns.get("ACTUATOR_TORQUE") is None:
            put("ACTUATOR_TORQUE", drive)
        if limit and ns.get("TORQUE_LIMIT") is None:
            put("TORQUE_LIMIT", limit)
    if wrote:
        ns["_NORMALIZED"] = wrote
    return ns


def choices_missing(ns) -> list:
    """What a moving or powered design has not justified in CHOICES = {topic: {"needs", "pick", "over"}}: the system
    requirement that sets the part, the part, and the usual alternative with why it loses. A design that only passes
    the checks can still use the wrong part (N20 gearmotors on a balance bot: the checks cannot see their backlash)."""
    elec = (ns.get("ELECTRICAL") or {}).get("components") or {} if isinstance(ns.get("ELECTRICAL"), dict) else {}
    kinds = {str((v or {}).get("kind", "")).lower() for v in elec.values() if isinstance(v, dict)}
    moves = any(ns.get(k) for k in ("BALANCE", "DRIVE", "ACTUATOR_TORQUE", "TORQUE_LIMIT", "ACTUATORS")) or \
        bool(kinds & {"motor", "servo", "esc"})                   # (driven; a hinge or a cap moved by hand is not)
    if not (moves or elec):
        return []
    ch = ns.get("CHOICES")
    if not isinstance(ch, dict) or not ch:
        need = ["the actuators (motor / servo type, gearing)"] if moves else []
        need += ["the power (battery chemistry and cells, or supply)"] if kinds & {"battery", "supply"} else []
        need += ["the controller / drivers"] if elec else []
        return [f"no CHOICES: write the system requirements and the part each sets, for {', '.join(need)}"]
    out = [f"CHOICES[{t!r}] lacks " + ", ".join(repr(f) for f in CHOICE_FIELDS if not str((v or {}).get(f, "")).strip())
           for t, v in ch.items() if not isinstance(v, dict) or not all(str(v.get(f, "")).strip() for f in CHOICE_FIELDS)]
    text = " ".join(str(t) + " " + " ".join(str(x) for x in (v or {}).values()) for t, v in ch.items()
                    if isinstance(v, dict)).lower()
    if moves and not any(w in text for w in ("motor", "servo", "actuator", "stepper", "drive", "bldc", "gear")):
        out.append("CHOICES says nothing about the actuators (which motor / servo, geared or direct, and why)")
    if kinds & {"battery", "supply"} and not any(w in text for w in ("battery", "lipo", "li-ion", "liion", "cell",
                                                                        "supply", "adapter", "lifepo")):
        out.append("CHOICES says nothing about the power (battery or supply, cells, and why)")
    return out


def _step_cnc_bed_fit(c):
    """cnc bed_fit"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    process = {str(k): str(v).lower() for k, v in dict(ns.get("PROCESS") or {}).items()}
    cnc = [n for n, v in process.items() if v.startswith("cnc")]
    # a designed metal part with no PROCESS would default to "print": the bed check, fab_pack and the viewer then call
    # an aluminium plate 3D printed
    bought = {str(x) for x in (ns.get("PURCHASED") or [])}
    mats = {str(k): str(v).lower() for k, v in dict(ns.get("MATERIALS") or {}).items()}
    missing = [(n, mats[n]) for n, _ in parts if n not in process and n not in bought and n in mats
               and any(m in mats[n] for m in METALS)]
    if missing:
        result["process_missing"] = [{"part": n, "material": m} for n, m in missing]
    try:
        cm = choices_missing(ns)
    except Exception as e:
        cm = [f"CHOICES could not be read: {e}"]
    if cm:
        result["choices_missing"] = cm
    if isinstance(ns.get("CHOICES"), dict):
        result["choices"] = {str(k): {f: str(v.get(f, "")) for f in CHOICE_FIELDS} for k, v in ns["CHOICES"].items()
                             if isinstance(v, dict)}
    if cnc:                                              # machined parts: 3-axis access, inside corners, setups
        try:
            from cnc_check import cnc_report
            r_min = float(ns.get("CNC_MIN_CORNER_R", 1.0))
            result["cnc"] = {n: cnc_report(dict(parts)[n], min_corner_r=r_min) for n in cnc if n in dict(parts)}
        except Exception as e:
            result["cnc"] = {"error": f"cnc check failed: {e}"}
    try:
        # only printed parts face the bed (machined, woodworked, sheet or cast parts declare their PROCESS)
        bf = _bed_fit([(n, s_) for n, s_ in parts if process.get(n, "print").startswith("print")], ns)
        if bf:
            result["bed_fit"] = bf
    except Exception as e:
        _check_error('bed_fit', e)
    _mark("export_parts")


def _step_mirror_subset(c):
    """bookkeeping"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    c.parts_all, c.parts = parts, _mirror_subset(parts, ns)       # (MIRRORED copies: checked on one side)


def _step_interference(c):
    """interference"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if job.get("interference", True) and 1 < len(parts) <= 12:
        result["interference"] = _interference(parts, budget_s=float(job.get("interference_budget_s", 20)))
    elif job.get("interference", True) and 12 < len(parts) <= MAX_CHECK_PARTS:
        try:   # large assemblies: tessellated manifold booleans are ~100x faster than exact B-Rep ones
            from kinematics import confirm_exact, mesh_interference
            _unch = []
            found = mesh_interference(parts, unchecked=_unch)
            for u in _unch:
                result.setdefault("check_errors", []).append({"check": "interference", "error": u})
            # each recheck of a big curved part (a shell round a deck) takes seconds: the budget grows with the count,
            # or the last ones keep their tessellation volume (a 0.6 mm gap read as 1 % overlap)
            joined = {frozenset((str(j_[0]), str(j_[1]))) for j_ in (ns.get("JOINS") or []) if len(j_) >= 2}
            result["interference"] = confirm_exact(found, dict(parts), budget_s=min(600.0, 15.0 + 10.0 * len(found)),
                                                   joined=joined, exact_for=set(str(x) for x in (ns.get("PURCHASED") or [])))
        except Exception:
            result["interference"] = _interference(parts, budget_s=float(job.get("interference_budget_s", 20)))
    if result.get("interference"):
        from kinematics import soldered_leads_ok
        result["interference"] = soldered_leads_ok(result["interference"], dict(parts), ns.get("JOINS") or [])




def _step_floating(c):
    """floating"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if 1 < len(parts_all) <= MAX_CHECK_PARTS:
        try:
            from kinematics import floating_parts
            fl = floating_parts(parts_all, budget_s=float(job.get("contact_budget_s", 25)))
            if fl is not None:
                result["floating_parts"] = fl
        except Exception as e:
            _check_error('floating', e)
        try:                                         # screws that clamp nothing, parts drawn as a paper-thin skin
            from kinematics import loose_and_thin
            _skip = [str(x) for x in ns.get("PURCHASED") or ()] if isinstance(ns.get("PURCHASED"), (list, tuple, set)) else []
            _lo, _th = loose_and_thin(parts_all, skip=_skip)
            if _lo:
                result["loose_screws"] = _lo
            if _th:
                result["thin_parts"] = _th
        except Exception as e:
            _check_error('loose_thin', e)
        try:                                         # a fastener JOINS names must be in the model
            from kinematics import join_claims
            _jc = join_claims(parts_all, ns.get("JOINS") if isinstance(ns.get("JOINS"), (list, tuple)) else [])
            if _jc:
                result["join_claims"] = _jc
        except Exception as e:
            _check_error('join_claims', e)
    _mark("interference_floating")


def _step_mirror_restore(c):
    """bookkeeping"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    c.parts = c.parts_all                                      # (everything after sees every part; MOTION re-subsets)


def _step_stance(c):
    """stance"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("STANCE"), dict) and (result.get("mass") or {}).get("parts") and ns.get("JOINTS"):
        try:
            fp = {}                              # each foot's footprint: its contact patch (lowest 1 mm), as xy points
            for c in (ns["STANCE"].get("cases") or {}).values() if isinstance(ns["STANCE"].get("cases"), dict) else (ns["STANCE"].get("cases") or []):
                for f in c:
                    if f in dict(parts) and f not in fp:
                        try:
                            from kinematics import _manifold
                            import numpy as _np
                            P = _np.asarray(_manifold(dict(parts)[f]).to_mesh().vert_properties)[:, :3]
                            fp[f] = [tuple(q) for q in P[P[:, 2] <= P[:, 2].min() + 1.0][:, :2]]
                        except Exception:
                            b = dict(parts)[f].bounding_box()
                            fp[f] = [(b.min.X, b.min.Y), (b.max.X, b.min.Y), (b.max.X, b.max.Y), (b.min.X, b.max.Y)]
            result["stance"] = _stance_torques(ns["STANCE"], ns["JOINTS"], result["mass"], footprints=fp)
            lim = dict(ns.get("TORQUE_LIMIT") or {})
            result["stance"]["limits"] = {k: float(v) for k, v in lim.items() if k in result["stance"]["worst"]}
        except Exception as e:
            result["stance"] = {"error": f"stance check failed: {e}"}


def _step_motion(c):
    """motion motion_load actuators play tendons"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    motion = ns.get("MOTION")
    if motion and parts:
        try:
            from kinematics import sweep_motion
            _memo_booleans()                         # the re-runs repeat most booleans on unchanged operands
            _MEMO["disk"] = _incr_on() and os.environ.get("PROMETHEUS_INCR_MOTION", "1") != "0"

            pose_springs = {}
            pose_tendons = []

            def _exec_parts(src):
                Rp = _POSE_R[0] if _POSE_R[0] is not None and os.getpid() != _POSE_R[1] else None
                _m0 = dict(MEMO_STATS)
                if Rp is not None:               # a forked pose: re-run what the pose parameter reaches, the rest
                    saved = dict(Rp.ns)          # the main run's objects (this process's copies: the build's own
                    try:                         # are in the parent); in the one namespace (cached functions'
                        ns2 = Rp.namespace(_program_ns())                        # globals), the main run's
                        with contextlib.redirect_stdout(io.StringIO()), _memo_active():   # values put back after
                            Rp.run(src, ns2, main=False)
                        ns2 = dict(ns2)
                    finally:
                        Rp.ns.clear()
                        Rp.ns.update(saved)
                else:
                    ns2 = _program_ns()
                    with contextlib.redirect_stdout(io.StringIO()), _memo_active():
                        exec(compile(src, "<generated_model>", "exec"), ns2, ns2)
                from kinematics import MESH_STATS as _MS          # (sent back from forked poses with the mesh counts)
                for _k in ("hits", "misses"):
                    _MS["memo_" + _k] = _MS.get("memo_" + _k, 0) + MEMO_STATS[_k] - _m0[_k]
                normalize_decls(ns2)
                got = _mirror_subset(_collect_shapes(ns2)[1], ns2)
                if _films:                       # a board's copper / pad films are left out of the modelled pose's
                    got = [(n_, s_) for n_, s_ in got if n_ not in _films]   # parts: out of each pose's too (each
                    #                              pose took them for moved parts, missing from the modelled pose, and
                    #                              found them 0 mm from their own board: the game controller, Nov 28)
                pose_springs[id(got)] = (ns2.get("SPRINGS"), ns2.get("OUTPUTS"))   # springs' ends, outputs, this pose
                if isinstance(ns2.get("TENDONS"), dict):                          # tendon routes on this pose's geometry
                    pose_tendons.append(({str(m.get("param")): ns2.get(m.get("param")) for m in ms if isinstance(m, dict)},
                                         ns2["TENDONS"]))
                return got
            ms = motion if isinstance(motion, list) else [motion]
            def _base(m):
                v = ns.get(m.get("param")) if isinstance(m, dict) else None
                return (float(v), _mirror_subset(parts, ns)) if isinstance(v, (int, float)) else None
            pe_g = _potential_energy_fn(result.get("mass") or {}, ns)
            pe_fn = None
            if pe_g is not None:
                from kinematics import spring_energy

                def pe_fn(ps):
                    sp, outs = (ns.get("SPRINGS"), ns.get("OUTPUTS")) if ps is parts else pose_springs.pop(id(ps), (None, None))
                    return pe_g(ps), spring_energy(sp), (outs if isinstance(outs, dict) else None)
            support = ns.get("SUPPORT") if isinstance(ns.get("SUPPORT"), dict) else None
            pose_fn = None
            if support and (result.get("mass") or {}).get("parts"):
                from kinematics import support_margin
                _mg = {n: r["g"] for n, r in result["mass"]["parts"].items()}

                def pose_fn(ps):
                    sm = support_margin(ps, _mg, support.get("feet") or [])
                    return {"support": sm} if sm else {}
            try:                                     # mechanism integrity: rigid links keep their shape, held parts stay held
                from function_check import attachment_report as _att_rep, integrity_fn
                _att0 = _att_cache["att"] if "att" in _att_cache else _att_rep(   # (built once: check_graph)
                    parts, ns.get("JOINS"), list(_boards_found), ns.get("ROOT"),
                    ns.get("JOINTS") if isinstance(ns.get("JOINTS"), (list, tuple)) else None)
                _att_cache["att"] = _att0
                # a "grip" join (an object held by a gripper's jaws) or a "removable" one (a ball-lock pin pulled to
                # fold) holds it, but lets go in some poses by design: not a linkage coming apart (a desk arm's test
                # object and a bike rack's lock pin read as one)
                _grip = {tuple(sorted(map(str, j[:2]))) for j in (ns.get("JOINS") or [])
                         if isinstance(j, (list, tuple)) and len(j) > 2
                         and any(w in str(j[2]).lower() for w in ("grip", "removable"))}
                _integ = integrity_fn(parts, [e for e in (_att0 or {}).get("edges") or []
                                              if tuple(sorted(map(str, e))) not in _grip], ns.get("FLEX") or ())
                _support_fn = pose_fn

                def pose_fn(ps, _s=_support_fn, _i=_integ):
                    out = dict(_s(ps) or {}) if _s else {}
                    out.update(_i(ps) or {})
                    return out
            except Exception as e:
                _check_error('fastening (per pose)', e)
            from kinematics import MOTION_SECONDS, motion_jobs, sweep_motions, warm_for_fork

            def _take():                             # what a pose left behind, sent back from its worker process
                got_ = list(pose_tendons)
                pose_tendons.clear()
                return got_
            _jobs = motion_jobs() if job.get("motion_jobs") is None else max(1, int(job["motion_jobs"]))
            from kinematics import MESH_STATS as _MS0
            _memo0 = {k: _MS0.get("memo_" + k, 0) for k in ("hits", "misses")}   # the poses' booleans: memo answers
            result["motion"] = sweep_motions(code, [m for m in ms], _exec_parts,
                                             budget_s=float(job.get("motion_budget_s", 90)),
                                             bases=[_base(m) for m in ms], pe_fn=pe_fn,
                                             gear_pairs=ns.get("GEAR_PAIRS") or None,
                                             snap_pairs=ns.get("SNAP_PAIRS") or None, joins=ns.get("JOINS") or None,
                                             pose_fn=pose_fn, jobs=_jobs, side=(_take, pose_tendons.extend),
                                             warm=lambda: warm_for_fork(parts, centres=bool(support) or pe_fn is not None))
            result["motion_seconds"] = {k: round(v, 2) for k, v in MOTION_SECONDS.items()}
            from kinematics import MESH_STATS as _MS
            result["motion_memo"] = {k: _MS.get("memo_" + k, 0) - _memo0.get(k, 0) for k in ("hits", "misses")}
            result["motion_jobs"] = _jobs
            if pe_fn is not None:
                if getattr(c, "motion_post_apart", False):     # (check_graph runs it as its own node: motion_post)
                    c.motion_post_due = True
                else:
                    _motion_post(c, ms)
            if isinstance(ns.get("TENDONS"), dict) and not callable(ns["TENDONS"].get("routes")):   # loops, sheaths
                try:
                    from tendons import report as tendon_report
                    _tp = []
                    _bv = {str(m.get("param")): float(ns[m["param"]]) for m in ms
                           if isinstance(m, dict) and isinstance(ns.get(m.get("param")), (int, float))}
                    for row in result["motion"]:
                        if not isinstance(row, dict) or row.get("error") or row.get("param") in (None, "?"):
                            continue
                        want = dict(_bv, **{row["param"]: float(row["value"])})
                        if all(abs(want[k] - _bv[k]) < 1e-9 for k in want):          # the modelled pose, not re-run
                            _tp.append((row["param"], float(row["value"]), ns["TENDONS"]))
                            continue
                        hit = [t for vals, t in pose_tendons
                               if all(isinstance(vals.get(k), (int, float)) and abs(float(vals[k]) - want[k]) < 1e-6
                                      for k in want)]
                        if hit:
                            _tp.append((row["param"], float(row["value"]), hit[-1]))
                    result["tendons"] = tendon_report(ns["TENDONS"], _tp, [m for m in ms if isinstance(m, dict)], _bv)
                except Exception as e:
                    result["tendons"] = {"problems": [f"tendon check failed: {type(e).__name__}: {e}"], "notes": []}
        except Exception as e:
            result["motion"] = [{"param": "?", "error": f"motion check failed: {e}"}]


def _motion_post(c, ms):
    """MOTION's load, actuator and free-play checks on the swept poses (the part of _step_motion after the sweep)"""
    ns, result = c.ns, c.result
    from kinematics import motion_load
    units = {m.get("param"): str(m.get("unit", "deg")) for m in ms if isinstance(m, dict)}
    drive = {str(k): float(v) for k, v in dict(ns.get("ACTUATOR_TORQUE") or {}).items()}
    ml = motion_load(result["motion"], units, drive,
                     {str(k): str(v) for k, v in dict(ns.get("OUTPUT_UNITS") or {}).items()})
    limits = dict(ns.get("TORQUE_LIMIT") or {})
    friction = dict(ns.get("FRICTION") or {})
    for row in ml:
        if row["param"] in limits:
            row["limit"] = float(limits[row["param"]])
        if row["param"] in friction:
            row["friction"] = float(friction[row["param"]])
    if ml:
        result["motion_load"] = ml
    acts = ns.get("ACTUATORS")
    if isinstance(acts, dict) and acts:
        from kinematics import actuator_check
        worst = (result.get("stance") or {}).get("worst") or {}
        acts = {k: (dict(a, load_Nm=max(float(a.get("load_Nm") or 0.0), worst[a["stance_joint"]][0]))
                    if isinstance(a, dict) and a.get("stance_joint") in worst else a) for k, a in acts.items()}
        result["actuators"] = actuator_check(result["motion"], acts)
        if isinstance(ns.get("PLAY"), (list, tuple)):        # free-play budget through the drive ratios
            from precision import play_report
            result["play"] = play_report(list(ns["PLAY"]), result["actuators"])


def _step_motion_post(c):
    """check_graph's node for _motion_post: run where the MOTION step would have run it (the sweep reached it), with
    the same error as the step's own handler. Its own node, so an edit of ACTUATORS / TORQUE_LIMIT / FRICTION / PLAY
    re-runs only it, not every pose."""
    if not getattr(c, "motion_post_due", False):
        return
    motion = c.ns.get("MOTION")
    ms = motion if isinstance(motion, list) else [motion]
    try:
        _motion_post(c, ms)
    except Exception as e:
        c.result["motion"] = [{"param": "?", "error": f"motion check failed: {e}"}]


def _step_gear_mesh(c):
    """motion"""
    c.mark("motion")                             # the MOTION sweep (and stance) end here
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if ns.get("GEAR_PAIRS") and parts and not result.get("motion"):
        try:
            from kinematics import gear_mesh
            result["motion"] = [{"param": "(modelled pose)", "value": 0, "ok": True, "gears": gear_mesh(parts, ns["GEAR_PAIRS"])}]
        except Exception as e:
            _check_error('motion (gear mesh)', e)


def _placeholders_of(ns, parts) -> dict:
    """PLACEHOLDER and the unverified catalogue parts, from the program itself (a check-graph node sees only the result
    keys it reads: the looks node never saw result["placeholders"], so a declared placeholder was flagged again)"""
    try:
        from boards import placeholders
        return placeholders(ns, parts)
    except Exception:
        return {}


def _step_form(c):
    """stacked_faces pass_through edge_breaks stand_ins ledges seams radius_families near_coaxial"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if 1 < len(parts) <= MAX_CHECK_PARTS and job.get("form", True):   # plates stacked a hairline apart: read as one doubled plate / overlap
        only = getattr(c, "form_only", None)     # (check_graph runs the two halves as two nodes)
        if only in (None, "stacked_faces"):
            try:
                from form_check import stacked_faces
                import incr_cache as _ic             # (unchanged parts: the same answer, from the cache)
                _sk = [str(x) for x in (ns.get("PURCHASED") or [])]
                sf = _ic.memo_value("stacked_faces", lambda: stacked_faces(parts, skip=_sk), [s_ for _, s_ in parts],
                                    [str(n) for n, _ in parts], _sk)
                if sf:
                    result["stacked_faces"] = sf
            except Exception as e:
                _check_error('stacked_faces', e)
        if only in (None, "pass_through"):
            try:                                     # bought parts poking out through an opening in a designed part
                from form_check import pass_through
                allowed = [tuple(x[:2]) for x in (ns.get("PASS_THROUGH") or []) if isinstance(x, (list, tuple)) and len(x) >= 2]
                # a wire's cable passing out of a part its ELECTRICAL entry says it runs "through" (a bus cable out of
                # a link's window, a lead through a grommet) is declared, not an exposed lump: a flat wall showed it
                # where a lofted one hid it (the desk arm, Dec 5)
                _el = ns.get("ELECTRICAL") if isinstance(ns.get("ELECTRICAL"), dict) else {}
                allowed += [(str(w["cable"]), str(t)) for w in (_el.get("wires") or []) if isinstance(w, dict)
                            and w.get("cable") for t in (w.get("through") or [])]
                import incr_cache as _ic
                _bt = [str(x) for x in (ns.get("PURCHASED") or [])]
                pt = _ic.memo_value("pass_through", lambda: pass_through(parts, bought=_bt, allowed=allowed),
                                    [s_ for _, s_ in parts], [str(n) for n, _ in parts], _bt, allowed)
                if pt:
                    result["pass_through"] = pt
            except Exception as e:
                _check_error('pass_through', e)
    if parts and len(parts) <= MAX_CHECK_PARTS and job.get("looks", True) and getattr(c, "form_only", None) in (None, "looks"):   # sharp edges, stand-ins, steps: full tier
        try:
            from form_check import looks_report
            proc = ns.get("PROCESS") if isinstance(ns.get("PROCESS"), dict) else {}
            own = tuple(f"{getattr(b, 'name', '')}_" for b in (ns["PCBS"].values() if isinstance(ns.get("PCBS"), dict) else ()) if getattr(b, "name", ""))
            inside = [n for n, s in parts if str(proc.get(n, "")) == "pcb" or str(n).startswith(("cable_", "wire_") + own)
                      or (n in (ns.get("BOARDS") or {}) or n in _boards_found
                          or str(getattr(s, "label", "") or "").startswith("board:"))
                      and max(tuple(s.bounding_box().size)) >= 15.0]   # what a product must not show (a catalogue
            #                                     connector / small module under 15 mm shows at its own opening: meant)
            from boards import CATALOG as _CAT       # a catalogue part with a real model renders as it (boards.detail),
            modelled = {n for n, f in _boards_found.items()   # so its board() envelope is not a stand-in
                        if (lambda c: c.get("kicad_step") or c.get("maker_step") or c.get("drawn")
                            or (c.get("step") and c.get("step_offset") is not None))(_CAT.get(f.get("model"), {}))}
            lr = looks_report(parts, bought=[str(x) for x in (ns.get("PURCHASED") or [])], process=ns.get("PROCESS"),
                               placeholders=set(_placeholders_of(ns, parts)) | modelled, inside=inside,
                               hidden_ok=[str(x) for x in (ns.get("HIDDEN_OK") or [])],
                               from_below=not (ns.get("SUPPORT") or any(str(n).startswith("foot") for n, _ in parts)))
            result["sharp_share"] = lr["share"]
            if lr["edge_breaks"] or lr["raw_boxes"] or lr["small_rounds"] or lr["see_through"]:
                result["edge_breaks"] = {"parts": lr["edge_breaks"], "raw_boxes": lr["raw_boxes"],
                                         "small_rounds": lr["small_rounds"], "see_through": lr["see_through"],
                                         "share": lr["share"]}
            if lr["stand_ins"]:
                result["stand_ins"] = lr["stand_ins"]
            if lr["ledges"]:
                result["ledges"] = lr["ledges"]
            if lr.get("seams"):
                result["seams"] = lr["seams"]
            if lr.get("radius_families"):
                result["radius_families"] = lr["radius_families"]
            if lr.get("near_coaxial"):
                result["near_coaxial"] = lr["near_coaxial"]
        except Exception as e:
            _check_error('edge_breaks', e)
        try:                                       # an inside feature breaking through a styled shell's skin
            from form_check import skin_breaks
            import incr_cache as _ic
            _sb = []
            _skip = set(str(x) for x in (ns.get("PURCHASED") or []))
            for n, s_ in parts:
                if n in _skip or str(n).startswith(("cable_", "wire_", "plug_", "lead_", "screw_")):
                    continue
                for b in _ic.memo_value("skin_breaks.v3", lambda s_=s_: skin_breaks(s_), [s_]) or []:
                    _sb.append({"part": n, **b})
            if _sb:
                result["skin_breaks"] = _sb
        except Exception as e:
            _check_error('skin_breaks', e)


def _step_connectors(c):
    """connectors"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("CONNECTORS"), (list, tuple)) and parts:   # plug + cable bend need a free path
        try:
            from form_check import connector_clearance
            result["connectors"] = connector_clearance(parts, list(ns["CONNECTORS"]))
        except Exception as e:
            result["connectors"] = [{"name": "?", "error": f"connector check failed: {e}"}]


def _step_boards(c):
    """boards"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if _boards_found:                                              # ports, views, mounting, removal, heat
        try:
            from boards import board_report
            result["boards"] = board_report(parts, ns.get("BOARDS"), ns.get("MATERIALS"), ns.get("ELECTRICAL"))
        except Exception as e:
            result["boards"] = [{"part": "?", "problems": [f"board check failed: {e}"], "notes": []}]


def _step_thermal(c):
    """thermal"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if _boards_found or isinstance(ns.get("THERMAL"), dict):
        try:
            from thermal import thermal_report
            th = thermal_report(parts, ns.get("THERMAL"), ns.get("BOARDS"), ns.get("MATERIALS"))
            if th:
                result["thermal"] = th
        except Exception as e:
            result["thermal"] = {"problems": [f"thermal check failed: {e}"], "notes": []}


def _step_structure(c):
    """structure"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("STRUCTURE"), (list, tuple)) and parts and job.get("structure", True):    # stress / deflection per declared load case (FEA)
        try:
            from structure import structure_report
            result["structure"] = structure_report(parts, list(ns["STRUCTURE"]),
                                                   budget_s=float(job.get("structure_budget_s", 240)))
        except Exception as e:
            result["structure"] = [{"part": "?", "error": f"structure check failed: {e}"}]


def _step_bolts(c):
    """bolts"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("BOLTS"), (list, tuple)):                 # bolted joints: tension / shear per bolt
        try:
            from structure import bolt_report
            result["bolts"] = bolt_report(list(ns["BOLTS"]))
            # the declared bolts must be the modelled ones (a stale 4-bolt pattern at the wrong angles passed with
            # margin 820 while the model had 3 screws elsewhere): when the model has screws, each "at" needs one
            try:                                 # (its own guard: it must never take the bolt check down)
                fx = [(lambda b_: ((b_.min.X, b_.min.Y, b_.min.Z), (b_.max.X, b_.max.Y, b_.max.Z)))(sh.bounding_box())
                      for n, sh in parts if any(w in n.lower() for w in ("screw", "bolt"))]
                for decl, row in (zip(ns["BOLTS"], result["bolts"]) if fx else ()):
                    if not isinstance(decl, dict) or not isinstance(row, dict):
                        continue
                    miss = [tuple(round(float(v), 1) for v in a_) for a_ in decl.get("at") or []
                            if not any(all(lo[k] - 1.5 <= float(a_[k]) <= hi[k] + 1.5 for k in range(3)) for lo, hi in fx)]
                    if miss:
                        row.setdefault("problems", []).append(
                            f"no modelled screw at {', '.join(map(str, miss[:4]))}{' ...' if len(miss) > 4 else ''}: "
                            f"the declared pattern is not the model's (take BOLTS' 'at' from the same points the "
                            f"screws are placed at)")
            except Exception:
                pass
        except Exception as e:
            result["bolts"] = [{"name": "?", "error": f"bolt check failed: {e}"}]


def _step_function(c):
    """drive wheels ball_joints fastening"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    _fn_outputs = c.fn_outputs = {}
    if parts and len(parts) > 1:                                      # does each part do its job: drives, wheels, grip
        try:
            from function_check import attachment_report, drive_report, wheel_report
            fn = {}
            if isinstance(ns.get("DRIVE"), (list, tuple)):
                fn["drives"] = drive_report(parts, list(ns["DRIVE"]), ns.get("GEAR_PAIRS"), ns.get("JOINS"))
            _roles_decl = dict(ns.get("ROLES") or {})
            if isinstance(ns.get("BALANCE"), dict):          # reaction wheels spin in air: no tyre, no ground
                for _w in ns["BALANCE"].get("wheels") or []:
                    for _n in ([_w.get("part")] if isinstance(_w.get("part"), str) else list(_w.get("part") or [])):
                        _roles_decl.setdefault(_n, "flywheel")
            wr = wheel_report(parts, _roles_decl, ns.get("MATERIALS"), ns.get("DRIVE"), ns.get("TRACTION"),
                              result.get("mass"))
            if wr:
                fn["wheels"] = wr
                if wr.get("traction"):
                    _fn_outputs["accel_max_mps2"] = wr["traction"]["accel_max_mps2"]
            att = _att_cache.get("att") if "att" in _att_cache else attachment_report(
                parts, ns.get("JOINS"), list(_boards_found), ns.get("ROOT"),
                ns.get("JOINTS") if isinstance(ns.get("JOINTS"), (list, tuple)) else None)
            if att and (att["loose"] or fn):
                fn["attachment"] = att
            from function_check import ball_joint_report
            bj = ball_joint_report(parts, ns.get("JOINS"))
            if bj:
                fn["ball_joints"] = bj
            if fn:
                result["function"] = fn
        except Exception as e:
            result["function"] = {"error": f"function check failed: {e}"}


def _step_require(c):
    """require"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("REQUIRE"), (list, tuple)):                  # functional requirements on OUTPUTS, every pose
        try:
            from requirements import check as req_check
            _base = dict(ns.get("OUTPUTS") if isinstance(ns.get("OUTPUTS"), dict) else {})
            _base.update(_fn_outputs)
            if (result.get("mass") or {}).get("total_g") is not None:   # the harness's own mass, for a REQUIRE on it
                _base.setdefault("mass_g", result["mass"]["total_g"])    # (a program's tally drifted 4 g from it)
            _mo = ns.get("MOTION")
            _mp = [m.get("param") for m in (_mo if isinstance(_mo, list) else [_mo]) if isinstance(m, dict)]
            result["require"] = req_check(list(ns["REQUIRE"]), result.get("motion"), _base or None,
                                          {k: ns.get(k) for k in _mp if k})
        except Exception as e:
            result["require"] = [{"output": "?", "problems": [f"requirement check failed: {e}"]}]


def _step_imported(c):
    """bookkeeping"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("IMPORTED"), (list, tuple)):                 # parts of an owner's assembly, as they came
        result["imported"] = [str(x) for x in ns["IMPORTED"]]


def _step_tendon_control(c):
    """tendons"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("TENDONS"), dict) and callable(ns["TENDONS"].get("routes")):   # N + 1 tendons on spools
        try:
            from tendons import control_report as tendon_report
            _pose = {k: float(v) for k, v in ns.items() if isinstance(k, str) and k.isupper()
                     and isinstance(v, (int, float)) and not isinstance(v, bool)}
            result["tendons"] = tendon_report(ns["TENDONS"], _pose)
        except Exception as e:
            result["tendons"] = {"problems": [f"tendon check failed: {type(e).__name__}: {e}"]}


def _step_electrical(c):
    """electrical"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("ELECTRICAL"), dict):                       # the circuit: ratings, budget, wire routes
        try:
            from electrical import report as elec_report, route_report
            result["electrical"] = elec_report(ns["ELECTRICAL"])
            if parts:
                result["electrical"]["routes"] = route_report(parts, ns["ELECTRICAL"])
            if ns.get("FLEX") and ns.get("JOINTS"):
                from electrical import flex_slack
                result["electrical"].setdefault("problems", []).extend(
                    flex_slack(ns["ELECTRICAL"], ns["JOINTS"], ns["FLEX"]))
        except Exception as e:
            result["electrical"] = {"problems": [f"electrical check failed: {type(e).__name__}: {e}"]}


def _step_pcbs(c):
    """pcbs"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("PCBS"), dict):                             # your own boards: nets, copper, checks
        result["pcbs"] = {}
        for _bn, _b in ns["PCBS"].items():
            try:
                result["pcbs"][_bn] = {"problems": list(_b.check()), "bom": _b.bom(), "nets": len(_b.nets),
                                       "parts": len(_b.comps)}
                if job.get("out_dir"):
                    _b.plot(os.path.join(job["out_dir"], f"pcb_{_bn}.png"))
            except Exception as e:
                result["pcbs"][_bn] = {"problems": [f"PCB check failed: {type(e).__name__}: {e}"]}


def _step_support(c):
    """support"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if isinstance(ns.get("SUPPORT"), dict) and parts and (result.get("mass") or {}).get("parts"):
        try:
            from kinematics import support_margin
            sp = ns["SUPPORT"]
            sm = support_margin(parts, {n: r["g"] for n, r in result["mass"]["parts"].items()}, sp.get("feet") or [])
            if sm:
                result["support"] = {**sm, "required_mm": float(sp.get("margin", 0.0))}
        except Exception as e:
            result["support"] = {"error": f"support check failed: {e}"}
    _mark("checks")                              # gears .. support (it was all "motion": a speaker with no MOTION showed
                                                 # 30 s of "motion" that was its boards check)


def _step_declared(c):
    """bookkeeping"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    purchased = ns.get("PURCHASED")
    if isinstance(purchased, (list, tuple)):
        result["purchased"] = [str(x) for x in purchased]
    if isinstance(ns.get("EXPLODE"), dict):         # {part: (dx, dy, dz)}: the exploded view's own moves
        try:
            result["explode"] = {str(k): [float(x) for x in v] for k, v in ns["EXPLODE"].items()}
        except (TypeError, ValueError):
            pass
    if isinstance(ns.get("COLORS"), dict):          # {part: "#hex" | (r, g, b)}: the product colour scheme for renders
        try:
            from render_mesh import parse_colors
            result["colors"] = parse_colors(ns["COLORS"])
        except Exception:
            pass
    materials = ns.get("MATERIALS")                  # {part: "TPU 95A", ...}: shown on that part's drawing
    if isinstance(materials, dict):
        result["materials"] = {str(k): str(v)[:60] for k, v in materials.items()}
    if isinstance(ns.get("PROCESS"), dict):         # {part: "laser", ...}: the viewer's "made by" (undeclared = print)
        result["process"] = {str(k): str(v)[:30] for k, v in ns["PROCESS"].items()}
    if isinstance(ns.get("ASSEMBLY"), (list, tuple)):  # build order (nested = bench sub-assemblies): the animation uses it
        result["assembly_order"] = _str_order(ns.get("ASSEMBLY"))


def _step_joints(c):
    """joints"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    joints = ns.get("JOINTS")
    if joints and parts:
        try:
            from kinematics import sweep_joints
            # parts that bend (FLEX: a cable across the joint) cannot follow a rigid sweep; MOTION rebuilds and
            # checks them in every pose, so the rigid sweep leaves them out (and out of every carry list)
            flex = set(ns.get("FLEX") or ())
            jparts = [(n, s_) for n, s_ in parts if n not in flex]
            jj = [dict(j, carry=[c for c in (j.get("carry") or []) if c not in flex]) if isinstance(j, dict) else j
                  for j in joints] if flex else joints
            result["joints"] = sweep_joints(jparts, jj, budget_s=float(job.get("joint_budget_s", 40)))
        except Exception as e:
            bad = result.get("nonmanifold_parts") or []
            import traceback as _trace                                # (run_job has its own _tb)
            _fr = _trace.extract_tb(e.__traceback__)[-1]                    # where: a bare message is not enough to fix it
            result["joints"] = [{"joint": "?", "error": f"joint check failed: {e} ({_fr.name}, line {_fr.lineno})" +
                                 (f" (parts that do not mesh: {', '.join(bad)})" if bad else "")}]
    _mark("joints")


def _step_joint_torque(c):
    """joint_torque"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if result.get("mass") and result.get("joints"):     # gravity torque each joint must hold over its range
        try:
            result["joint_torque"] = _joint_torques(result["joints"], result["mass"], ns)
        except Exception as e:
            _check_error('joint_torque', e)


def _step_joint_loads(c):
    """joint_loads"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if result.get("mass") and any(isinstance(j, dict) and j.get("rating") for j in (ns.get("JOINTS") or [])):
        try:
            result["joint_loads"] = _joint_reactions(ns["JOINTS"], result["mass"], ns)
        except Exception as e:
            result["joint_loads"] = [{"joint": "?", "error": f"joint load check failed: {e}"}]


def _step_screw_access(c):
    """screw_access"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    if 1 < len(parts) <= MAX_CHECK_PARTS and job.get("screw_access", True):
        try:
            from kinematics import screw_access
            bought = ns.get("PURCHASED")
            bought = [str(x) for x in bought] if isinstance(bought, (list, tuple)) else []
            result["screw_access"] = screw_access(parts, skip=bought, budget_s=float(job.get("access_budget_s", 25)),
                                                  joints=result.get("joints"),
                                                  order=_str_order(ns.get("ASSEMBLY") or []) or None)
        except Exception as e:
            _check_error('screw_access', e)
    _mark("screw_access")


def _step_feature_audit(c):
    """feature_audit"""
    ns, job, code, result = c.ns, c.job, c.code, c.result
    parts, parts_all, _parts_all, _films = c.parts, c.parts_all, c.parts_all_with_films, c.films
    _boards_found, _att_cache, _tensors, _fn_outputs = c.boards_found, c.att_cache, c.tensors, c.fn_outputs
    _check_error, _mark = c.check_error, c.mark
    joints = ns.get("JOINTS")
    if 1 < len(parts) <= MAX_CHECK_PARTS and job.get("feature_audit", True):
        try:                                             # does every hole in a printed part serve something?
            from feature_audit import audit
            bought = ns.get("PURCHASED")
            bought = [str(x) for x in bought] if isinstance(bought, (list, tuple)) else []
            fp = ns.get("FEATURE_PURPOSE")
            envs = {}
            if _boards_found:
                from boards import port_envelopes
                envs = port_envelopes(parts, ns.get("BOARDS"))
            th_decl = ns.get("THERMAL") if isinstance(ns.get("THERMAL"), dict) else {}
            vented = [w for z in th_decl.get("zones") or [] if float(z.get("vent_mm2", 0) or 0) > 0
                      for w in z.get("walls") or []]
            _fk = None
            try:                                     # (the same parts and declarations: the same answer - 92 s on
                import incr_cache as _ic              #  the Microduck each full round with nothing changed, Dec 8)
                import inspect as _insp
                import feature_audit as _fa
                import re as _re                      # (no object addresses in the key: they differ every run)
                _r = lambda v: _re.sub(r" at 0x[0-9a-fA-F]+", "", repr(v))
                _fk = _ic.digest("feature_audit", _insp.getsource(_fa),
                                 sorted((str(n), _ic.strong_key(s_)) for n, s_ in parts), _r(joints),
                                 _r(_str_order(ns.get("ASSEMBLY") or [])), _r(bought), _r(fp), _r(envs),
                                 _r(vented)) if _ic.enabled() else None
                _hit = _ic.get_json("feature_audit", _fk) if _fk else None
            except Exception:
                _hit = None
            if _hit is not None:
                result["feature_audit"] = _hit
            else:
                result["feature_audit"] = audit(parts, joints=joints or None,
                                                order=_str_order(ns.get("ASSEMBLY") or []) or None,
                                                bought=bought, purpose=fp if isinstance(fp, dict) else None,
                                                budget_s=float(job.get("audit_budget_s", 60)), envelopes=envs,
                                                vented=vented)
                if _fk:
                    try:
                        _ic.put_json("feature_audit", _fk, result["feature_audit"])
                    except Exception:
                        pass
        except Exception as e:
            result["feature_audit"] = [{"kind": "error", "why": f"feature audit failed: {e}"}]
    _mark("feature_audit")


FLEX_WORDS = {"cable", "cables", "wire", "wires", "belt", "strap", "straps", "tie", "ziptie", "zip", "webbing", "cord",
              "hose", "velcro", "lead", "leads", "harness", "bus"}
FLEX_MATERIALS = ("hook-and-loop", "hook and loop", "velcro", "webbing", "elastic", "silicone wire", "pvc wire")


def _flexible_name(name, ns) -> bool:
    """a part that goes on bent or threaded (a cable, a belt, a strap, a zip tie), by a word of its name
    (servo_cable_5, battery_strap, zip_tie_base) or its MATERIALS (nylon hook-and-loop): never a straight move,
    so the assembly check leaves it out"""
    words = set(str(name).lower().replace("-", "_").split("_"))
    if words & FLEX_WORDS:
        return True
    for key in ("ROUTES", "WIRE_ROUTES"):            # a routed lead (the dog's bus_fl_1: pcad.cable along a route)
        if isinstance(ns.get(key), dict) and name in ns[key]:
            return True
    if name in set(ns.get("FLEX") or []):            # declared flexible (rebuilt per pose)
        return True
    el = ns.get("ELECTRICAL") if isinstance(ns.get("ELECTRICAL"), dict) else {}
    if any(isinstance(w, dict) and w.get("cable") == name for w in el.get("wires") or []):
        return True
    mats = ns.get("MATERIALS") if isinstance(ns.get("MATERIALS"), dict) else {}
    m = str(mats.get(name, "")).lower()
    return any(w in m for w in FLEX_MATERIALS)


def _bench_groups(order) -> list:
    """every nested list in ASSEMBLY (a sub-assembly built on the bench), flattened, first part first"""
    out = []

    def flat(g):
        return [y for x in g for y in (flat(x) if isinstance(x, (list, tuple)) else [str(x)])]

    def walk(g):
        for x in g:
            if isinstance(x, (list, tuple)):
                out.append(flat(x))
                walk(x)
    if isinstance(order, (list, tuple)):
        walk(order)
    return out


def _step_assembly_seq(c):
    """assembly_seq"""
    job, result = c.job, c.result
    if 1 < len(c.parts) <= MAX_CHECK_PARTS and job.get("assembly_seq", True):
        try:                                             # can it be put together by straight moves? (the build order)
            from assembly_seq import sequence
            give = [j[:2] for j in (c.ns.get("JOINS") or []) if isinstance(j, (list, tuple)) and len(j) > 2
                    and any(w in str(j[2]).lower() for w in ("snap", "press", "clip", "nut"))]   # (they deform going in; a panel
            #  part's nut comes off first, as a screw does: a barrel jack's nut modelled with it trapped it in its wall)
            flex = {n for n, _ in c.parts if _flexible_name(n, c.ns)}   # belts, leads and straps go on bent, threaded
            #  round what they wrap: not straight moves (a FLEX switch lever still must go in straight)
            flex |= {n for n, s in c.parts if str(getattr(s, "label", "") or "").startswith("curve:")}   # (pcad.cable)
            result["assembly_seq"] = sequence({n: s for n, s in c.parts if n not in flex}, budget_s=float(job.get("assembly_budget_s", 20)), give=give,
                                               root=c.ns.get("ROOT") if isinstance(c.ns.get("ROOT"), str) else None,
                                               groups=_bench_groups(c.ns.get("ASSEMBLY")))
        except Exception as e:
            c.check_error('assembly_seq', e)


_CHECK_STEPS = (_step_mesh, _step_cnc_bed_fit, _step_mirror_subset, _step_interference, _step_floating, _step_mirror_restore, _step_stance, _step_motion, _step_gear_mesh, _step_form, _step_connectors, _step_boards, _step_thermal, _step_structure, _step_bolts, _step_function, _step_require, _step_imported, _step_tendon_control, _step_electrical, _step_pcbs, _step_support, _step_declared, _step_joints, _step_joint_torque, _step_joint_loads, _step_screw_access, _step_feature_audit, _step_assembly_seq)


def main():
    raw = sys.stdin.read()
    try:
        job = json.loads(raw)
    except Exception as e:
        print(json.dumps({"ok": False, "error": f"Invalid job JSON: {e}"}))
        return

    _apply_resource_limits(
        mem_bytes=int(job.get("mem_bytes", 2 * 1024 * 1024 * 1024)),
        cpu_seconds=int(job.get("cpu_seconds", 60)),
    )

    try:
        if job.get("mode") == "motion_anim":             # the program re-run per frame: only inside this sandbox
            sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            from cad_bench.motion_anim import render_motion
            out = {"ok": True, **render_motion(job["code"], job["out"], frames=int(job.get("frames", 30)),
                                               size=int(job.get("size", 560)))}
        else:
            out = run_job(job)
    except Exception:
        out = {"ok": False, "error": "Runner crashed.", "traceback": _tb.format_exc()}

    print("\n" + RUNNER_RESULT_MARKER + json.dumps(out))


if __name__ == "__main__":
    sys.modules.setdefault("occ_runner", sys.modules[__name__])   # one module: code that imports occ_runner gets this one
    main()
