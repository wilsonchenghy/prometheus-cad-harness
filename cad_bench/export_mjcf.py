"""
MuJoCo (MJCF) export of a program with JOINTS: the CAD becomes a simulation model for control / RL work.

    python -m cad_bench.export_mjcf program.py out_dir [--free] [--kp 20] [--check]

- Bodies: the JOINTS tree. A joint's moving set is its "part" plus "carry"; joint B is a child of the joint with the
  smallest moving set that strictly contains B's. Each body gets the parts in its moving set that no child moves;
  parts no joint moves form the root body (fixed to the world, or free with --free: a walking robot).
- Everything is placed at the modelled pose: body frames are the world frame (pos 0), each hinge sits at its declared
  axis point and direction, meshes are exported in world coordinates (mm -> m). The floor is just under the lowest
  point (a robot's feet).
- Inertia: each part's mass by the harness's rules (MASSES grams, DENSITY g/cm3, printed default 0.62, bought guess
  1.5), its inertia from its mesh at that mass; a body's inertial is the sum about its centre of mass.
- Actuators: a position servo per hinge, ctrlrange = the joint range, forcerange = the ACTUATORS stall torque for the
  joint when one is declared under the joint's name or lists it in "joints" (times its "ratio", a reduction after
  the motor such as a belt), else --force (default 1 N m).
- Wheels and other continuous joints (a JOINT whose range spans 360 deg or more, "continuous": True, or one that
  spins a BALANCE wheel): an unlimited hinge driven by a torque motor (ctrl = N m), its limit the BALANCE motor's
  current-limited torque or the ACTUATORS stall torque; small armature (the spinning set's inertia is in the body).
- Collisions: robot geoms touch the floor only (MuJoCo collides meshes as convex hulls, so parts that touch in the
  CAD would push each other apart); cables (FLEX, lead_*, ribbon_*) are visual only, their hulls being phantom blobs;
  --self-collide turns part-part contact on.
- --check loads the model in mujoco (if installed), steps it and reports total mass and body count.
Writes out_dir/<name>.xml, out_dir/meshes/*.stl and prints a JSON summary.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import sys
from pathlib import Path
from xml.sax.saxutils import quoteattr

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))


def _program(prog: str) -> dict:
    ns: dict = {"__name__": "program"}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(Path(prog).read_text(), prog, "exec"), ns)
    return ns


def _mesh(shape, tol: float = 0.05):
    import numpy as np
    import trimesh
    from kinematics import _manifold
    mf = _manifold(shape, tol=tol)
    if mf is not None:
        m = mf.to_mesh()
        return trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=False)
    try:
        v, t = shape.tessellate(tol, 0.3)
        return trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t), process=True)
    except AttributeError:                 # a face OCC will not triangulate: mesh solid by solid, drop the bad one
        ms = []
        for so in shape.solids():
            try:
                v, t = so.tessellate(tol, 0.3)
                ms.append(trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t), process=True))
            except AttributeError:
                print("export_mjcf: a solid that does not tessellate was left out")
        return trimesh.util.concatenate(ms) if ms else trimesh.Trimesh()


def joint_tree(joints, part_names):
    """[(joint, moving set)] and the parent index of each joint (-1 = root body)."""
    js = []
    for j in joints:
        if j.get("type", "revolute") != "revolute" or not j.get("axis"):
            continue
        names = j["part"] if isinstance(j["part"], list) else [j["part"]]
        mv = set(n for n in names + list(j.get("carry") or []) if n in part_names)
        if mv:
            js.append((j, mv))
    parent = []
    for i, (_, mv) in enumerate(js):
        best, size = -1, None
        for k, (_, mk) in enumerate(js):
            if k != i and mv < mk and (size is None or len(mk) < size):
                best, size = k, len(mk)
        parent.append(best)
    return js, parent


def _continuous(j, ns) -> bool:
    lo, hi = (j.get("range") or (-180, 180))
    if j.get("continuous") or float(hi) - float(lo) >= 359.9:
        return True
    names = set([j["part"]] if isinstance(j["part"], str) else j["part"]) | set(j.get("carry") or [])
    for w in ((ns.get("BALANCE") or {}).get("wheels") or []):
        ws = set([w["part"]] if isinstance(w["part"], str) else w["part"])
        if names & ws:
            return True
    return False


def _wheel_torque(j, ns, acts) -> float:
    """a continuous joint's torque limit: its BALANCE wheel's motor (kt x min(peak, driver) current), else ACTUATORS"""
    names = set([j["part"]] if isinstance(j["part"], str) else j["part"]) | set(j.get("carry") or [])
    for w in ((ns.get("BALANCE") or {}).get("wheels") or []):
        if names & set([w["part"]] if isinstance(w["part"], str) else w["part"]):
            try:
                from balance import motor_spec
                sp = motor_spec(w.get("motor", "gl30"))
                return sp["kt"] * min(sp["A_peak"], float(w.get("driver_A", 1e9)))
            except Exception:
                pass
    a = actuator_for(j, acts)
    return float(a.get("stall_Nm", 1.0)) * float(a.get("ratio", 1.0))


def actuator_for(j: dict, acts: dict) -> dict:
    """the ACTUATORS entry that drives a joint: under the joint's name or its part, one listing it in "joints" or
    naming it as its "stance_joint", or the MOTION parameter the joint's name starts with (ABAD drives abad_fl,
    abad_fr ... on a legged robot whose four legs share one parameter per joint)"""
    part = j["part"] if isinstance(j["part"], str) else j["part"][0]
    keys = [str(k) for k in (j.get("name"), part) if k]
    for k in keys:
        if isinstance(acts.get(k), dict):
            return acts[k]
    for k in keys:
        for v in acts.values():
            if isinstance(v, dict) and (k in (v.get("joints") or []) or v.get("stance_joint") == k):
                return v
    for k in keys:
        for name, v in acts.items():
            if isinstance(v, dict) and k.lower().startswith(str(name).lower() + "_"):
                return v
    return {}


def export(prog: str, out: Path, free: bool = False, kp: float = 20.0, force: float = 1.0,
           self_collide: bool = False) -> dict:
    import numpy as np
    from occ_runner import _mass_properties
    ns = _program(prog)
    parts = dict(ns.get("parts") or {})
    if not parts:
        raise ValueError("the program has no `parts`")
    name = Path(prog).stem.lower()
    out.mkdir(parents=True, exist_ok=True)
    (out / "meshes").mkdir(exist_ok=True)
    try:                                                       # catalogue electronics: real mass, colour (as the runner)
        from boards import apply_catalogue
        apply_catalogue(ns, list(parts.items()))
    except Exception:
        pass
    mass = _mass_properties(list(parts.items()), ns)
    rows = mass.get("parts") or {}
    js, parent = joint_tree(ns.get("JOINTS") or [], set(parts))
    # which body owns each part: the deepest joint that moves it
    owner = {n: -1 for n in parts}
    for i, (_, mv) in enumerate(js):
        for n in mv:
            o = owner[n]
            if o == -1 or len(mv) < len(js[o][1]):
                owner[n] = i
    meshes, inert = {}, {}
    empty = []
    for n, shp in parts.items():
        m = _mesh(shp)
        if len(m.faces) == 0:              # nothing would mesh (reported above): the part is left out
            empty.append(n)
            continue
        m.export(out / "meshes" / f"{n}.stl")
        meshes[n] = m
        g = rows.get(n, {}).get("g", 0.0) / 1000.0            # kg
        if g > 0 and m.volume > 0:
            c = np.asarray(m.center_mass) / 1000.0              # m
            I = np.asarray(m.moment_inertia) * (g / m.volume) * 1e-6   # kg m2 about the part's own centre of mass
            inert[n] = (g, c, I)

    def body_inertial(members):
        tot = sum(inert[n][0] for n in members if n in inert)
        if tot <= 0:
            return None
        com = sum(inert[n][0] * inert[n][1] for n in members if n in inert) / tot
        I = np.zeros((3, 3))
        for n in members:
            if n not in inert:
                continue
            g, c, In = inert[n]
            d = c - com
            I += In + g * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        I = (I + I.T) / 2
        w = np.linalg.eigvalsh(I)
        if w.min() <= 0:                                        # degenerate (a flat part alone): keep it valid
            I += np.eye(3) * max(1e-9, -w.min() + 1e-9)
        return tot, com, I

    parts = {n: v for n, v in parts.items() if n not in empty}
    acts = dict(ns.get("ACTUATORS") or {})
    zmin = min(float(m.bounds[0][2]) for m in meshes.values()) / 1000.0 - 0.0005   # floor under the lowest point
    L = ['<mujoco model=%s>' % quoteattr(name), '  <compiler angle="radian" meshdir="meshes"/>',
         '  <option timestep="0.002" gravity="0 0 -9.81"/>',
         '  <visual><global offwidth="1600" offheight="1200"/></visual>', '  <default>',
         '    <geom contype="1" conaffinity="1" friction="0.8 0.02 0.01" rgba="0.85 0.84 0.8 1"/>',
         '    <joint damping="0.05" armature="0.005"/>', '  </default>', '  <asset>']
    for n in parts:
        L.append(f'    <mesh name="{n}" file="{n}.stl" scale="0.001 0.001 0.001"/>')
    L += ['  </asset>', '  <worldbody>', '    <light pos="0 0 3" dir="0 0 -1"/>',
          f'    <geom name="floor" type="plane" pos="0 0 {zmin:.5f}" size="5 5 0.1" rgba="0.9 0.9 0.92 1"/>']
    colors = {}
    try:
        from render_mesh import parse_colors
        colors = parse_colors(ns.get("COLORS"))
    except Exception:
        pass
    bought = set(ns.get("PURCHASED") or [])
    flex = set(ns.get("FLEX") or [])

    def geoms(members, indent):
        out_ = []
        for n in sorted(members):
            c = colors.get(n, (40, 40, 44) if n in bought else (217, 214, 204))
            rgba = " ".join(f"{x / 255:.3f}" for x in c) + " 1"
            coll = "" if self_collide else ' contype="0" conaffinity="1"'   # robot vs floor only (hulls overlap)
            if n in flex or n.startswith(("lead_", "ribbon_", "cable_")):   # a cable's hull is a phantom blob: visual only
                coll = ' contype="0" conaffinity="0"'
            out_.append(f'{indent}<geom name="{n}" type="mesh" mesh="{n}" rgba="{rgba}" mass="0"{coll}/>')
        return out_

    def inertial_xml(members, indent):
        r = body_inertial(members)
        if r is None:
            return [f'{indent}<inertial pos="0 0 0" mass="0.001" diaginertia="1e-7 1e-7 1e-7"/>']
        tot, com, I = r
        return [f'{indent}<inertial pos="{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}" mass="{tot:.6f}" '
                f'fullinertia="{I[0, 0]:.4e} {I[1, 1]:.4e} {I[2, 2]:.4e} {I[0, 1]:.4e} {I[0, 2]:.4e} {I[1, 2]:.4e}"/>']

    children = {i: [k for k, p in enumerate(parent) if p == i] for i in range(-1, len(js))}

    def emit(i, depth):
        ind = "    " + "  " * depth
        j, mv = js[i]
        jn = j["part"] if isinstance(j["part"], str) else j["part"][0]
        own = [n for n in parts if owner[n] == i]
        (p, d) = j["axis"]
        dn = np.asarray(d, float) / np.linalg.norm(d)
        lo, hi = [math.radians(float(x)) for x in (j.get("range") or (-180, 180))]
        lim = (f'limited="false" damping="0.00002" armature="0.000001"' if _continuous(j, ns)
               else f'range="{lo:.5f} {hi:.5f}" limited="true"')
        out_ = [f'{ind}<body name="{jn}">',
                f'{ind}  <joint name="{jn}" type="hinge" pos="{p[0] / 1000:.6f} {p[1] / 1000:.6f} {p[2] / 1000:.6f}" '
                f'axis="{dn[0]:.6f} {dn[1]:.6f} {dn[2]:.6f}" {lim}/>']
        out_ += inertial_xml(own, ind + "  ") + geoms(own, ind + "  ")
        for k in children[i]:
            out_ += emit(k, depth + 1)
        out_.append(f"{ind}</body>")
        return out_

    root_parts = [n for n in parts if owner[n] == -1]
    L.append(f'    <body name="{name}_base">')
    if free:
        L.append('      <freejoint name="root"/>')
    L += inertial_xml(root_parts, "      ") + geoms(root_parts, "      ")
    for k in children[-1]:
        L += emit(k, 1)
    L += ['    </body>', '  </worldbody>', '  <actuator>']
    for j, _ in js:
        jn = j["part"] if isinstance(j["part"], str) else j["part"][0]
        lo, hi = [math.radians(float(x)) for x in (j.get("range") or (-180, 180))]
        a = actuator_for(j, acts)
        f = float(a.get("stall_Nm", force)) * float(a.get("ratio", 1.0))     # a reduction after the motor (a belt)
        if _continuous(j, ns):                                   # a wheel: torque control
            t = _wheel_torque(j, ns, acts)
            L.append(f'    <motor name="{jn}" joint="{jn}" gear="1" ctrllimited="true" ctrlrange="{-t:.4f} {t:.4f}"/>')
            continue
        L.append(f'    <position name="{jn}" joint="{jn}" kp="{kp}" ctrlrange="{lo:.5f} {hi:.5f}" '
                 f'forcerange="{-f:.4f} {f:.4f}"/>')
    L += ['  </actuator>', '</mujoco>']
    xml = out / f"{name}.xml"
    xml.write_text("\n".join(L) + "\n")
    tot = sum(v[0] for v in inert.values())
    return {"xml": str(xml), "bodies": 1 + len(js), "joints": len(js), "parts": len(parts),
            "mass_kg": round(tot, 4), "harness_mass_kg": round(mass.get("total_g", 0) / 1000.0, 4)}


def check(xml: str, seconds: float = 0.5) -> dict:
    """Load in mujoco, hold every actuator at its current joint angle and step: the model must load and stay finite."""
    import mujoco
    import numpy as np
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    return {"loaded": True, "nbody": int(m.nbody), "njnt": int(m.njnt), "nu": int(m.nu),
            "total_mass_kg": round(float(sum(m.body_mass)), 4), "finite": bool(np.all(np.isfinite(d.qpos)))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--free", action="store_true", help="free-floating base (a walking robot)")
    ap.add_argument("--kp", type=float, default=20.0)
    ap.add_argument("--force", type=float, default=1.0, help="actuator force limit (N m) when ACTUATORS has none")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--self-collide", action="store_true",
                    help="parts collide with each other too (MuJoCo uses convex hulls: touching parts then fight)")
    a = ap.parse_args(argv)
    rep = export(a.program, Path(a.out), free=a.free, kp=a.kp, force=a.force, self_collide=a.self_collide)
    if a.check:
        try:
            rep["mujoco"] = check(rep["xml"])
        except Exception as e:
            rep["mujoco"] = {"error": f"{type(e).__name__}: {e}"}
    print(json.dumps(rep, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
