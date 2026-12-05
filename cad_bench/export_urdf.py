"""
URDF export of a program with JOINTS: the CAD as a robot description for ROS, Isaac, PyBullet, Drake or MuJoCo
(which reads URDF directly), the companion of the MJCF export (cad_bench.export_mjcf).

    python -m cad_bench.export_urdf program.py out_dir [--check] [--force 1.0] [--velocity 3.0]

- Links: the JOINTS tree, as export_mjcf builds it (a joint's moving set is its "part" plus "carry"; joint B is a
  child of the joint with the smallest moving set that strictly contains B's). Each link holds the parts its joint
  moves that no child joint moves; parts no joint moves form the base link. Every link's frame sits at its joint's
  axis point, axes parallel to the world's, so a child joint's origin is the difference of the two axis points and
  every mesh (exported in world mm) is placed by the link's own offset: the model is exactly the modelled pose.
- Joints: revolute with the declared range (continuous for a wheel: a range of 360 deg or more, "continuous": True,
  or a BALANCE wheel). effort = the ACTUATORS stall torque (times its "ratio") for the joint's part, else --force;
  velocity = the ACTUATORS speed_dps in rad/s, else --velocity.
- Inertia: each part's mass by the harness's rules (MASSES grams, DENSITY g/cm3, printed default, bought guess), its
  inertia from its mesh; a link's inertial is the sum about its centre of mass, in the link frame.
- Meshes: out_dir/meshes/<part>.stl (mm; the URDF scales them 0.001), one visual and one collision per part, the
  visual coloured from COLORS (bought parts dark). Cables (FLEX, lead_*, ribbon_*, cable_*) are visual only.
- A <mujoco> extension (meshdir, balanceinertia) so MuJoCo loads the file as written; other readers ignore it.
- --check loads the URDF in mujoco (if installed), steps it and reports body / joint counts and the total mass.
Writes out_dir/<name>.urdf, out_dir/meshes/*.stl and prints a JSON summary.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from xml.sax.saxutils import quoteattr

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))

from cad_bench.export_mjcf import _continuous, _mesh, _program, _wheel_torque, actuator_for, joint_tree  # noqa: E402

CABLE_PREFIX = ("lead_", "ribbon_", "cable_")


def _joint_name(j: dict) -> str:
    return str(j.get("name") or (j["part"] if isinstance(j["part"], str) else j["part"][0]))


def _part_of(j: dict) -> str:
    return j["part"] if isinstance(j["part"], str) else j["part"][0]


def export(prog: str, out: Path, force: float = 1.0, velocity: float = 3.0) -> dict:
    import numpy as np
    from occ_runner import _mass_properties
    ns = _program(prog)
    parts = dict(ns.get("parts") or {})
    if not parts:
        raise ValueError("the program has no `parts`")
    name = Path(prog).stem.lower()
    if name.endswith("_sc"):                                   # (the SolidCraft version of a design: the same robot)
        name = name[:-3]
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
    owner = {n: -1 for n in parts}                             # the deepest joint that moves each part
    for i, (_, mv) in enumerate(js):
        for n in mv:
            o = owner[n]
            if o == -1 or len(mv) < len(js[o][1]):
                owner[n] = i
    meshes, inert, empty = {}, {}, []
    for n, shp in parts.items():
        m = _mesh(shp)
        if len(m.faces) == 0:
            empty.append(n)
            continue
        m.export(out / "meshes" / f"{n}.stl")
        meshes[n] = m
        g = rows.get(n, {}).get("g", 0.0) / 1000.0            # kg
        if g > 0 and m.volume > 0:
            c = np.asarray(m.center_mass) / 1000.0              # m, world
            I = np.asarray(m.moment_inertia) * (g / m.volume) * 1e-6   # kg m2 about the part's own centre of mass
            inert[n] = (g, c, I)
    parts = {n: v for n, v in parts.items() if n not in empty}

    def link_inertial(members):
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
        if w.min() <= 0:
            I += np.eye(3) * max(1e-9, -w.min() + 1e-9)
        return tot, com, I

    colors = {}
    try:
        from render_mesh import parse_colors
        colors = parse_colors(ns.get("COLORS"))
    except Exception:
        pass
    bought = set(ns.get("PURCHASED") or [])
    flex = set(ns.get("FLEX") or [])
    acts = dict(ns.get("ACTUATORS") or {})
    origin = {-1: np.zeros(3)}                                 # each link frame's world position (m)
    for i, (j, _) in enumerate(js):
        origin[i] = np.asarray(j["axis"][0], float) / 1000.0
    link_names = {-1: f"{name}_base", **{i: _part_of(j) for i, (j, _) in enumerate(js)}}
    if len(set(link_names.values())) < len(link_names):         # two joints on one part: the joint's name tells them apart
        link_names = {-1: f"{name}_base", **{i: _joint_name(j) for i, (j, _) in enumerate(js)}}
    xyz = lambda v: " ".join(f"{float(x) + 0.0:.6f}".replace("-0.000000", "0.000000") for x in v)

    def link_xml(i):
        members = [n for n in parts if owner[n] == i]
        P = origin[i]
        L = [f"  <link name={quoteattr(link_names[i])}>"]
        r = link_inertial(members)
        if r is None:                                           # (a link with nothing weighed: a tiny valid inertial)
            L.append('    <inertial><origin xyz="0 0 0"/><mass value="0.001"/>'
                     '<inertia ixx="1e-7" iyy="1e-7" izz="1e-7" ixy="0" ixz="0" iyz="0"/></inertial>')
        else:
            tot, com, I = r
            L.append(f'    <inertial><origin xyz="{xyz(com - P)}"/><mass value="{tot:.6f}"/>'
                     f'<inertia ixx="{I[0, 0]:.4e}" iyy="{I[1, 1]:.4e}" izz="{I[2, 2]:.4e}" '
                     f'ixy="{I[0, 1]:.4e}" ixz="{I[0, 2]:.4e}" iyz="{I[1, 2]:.4e}"/></inertial>')
        for n in sorted(members):
            c = colors.get(n, (40, 40, 44) if n in bought else (217, 214, 204))
            rgba = " ".join(f"{x / 255:.3f}" for x in c) + " 1"
            mesh = f'<geometry><mesh filename="meshes/{n}.stl" scale="0.001 0.001 0.001"/></geometry>'
            L.append(f'    <visual name={quoteattr(n)}><origin xyz="{xyz(-P)}"/>{mesh}'
                     f'<material name={quoteattr("c_" + n)}><color rgba="{rgba}"/></material></visual>')
            if not (n in flex or n.startswith(CABLE_PREFIX)):   # a cable's hull is a phantom blob: visual only
                L.append(f'    <collision name={quoteattr(n + "_collision")}><origin xyz="{xyz(-P)}"/>{mesh}</collision>')
        L.append("  </link>")
        return L

    L = ['<?xml version="1.0"?>', f"<robot name={quoteattr(name)}>",
         '  <mujoco><compiler meshdir="meshes" strippath="true" balanceinertia="true" discardvisual="false"/></mujoco>']
    L += link_xml(-1)
    for i in range(len(js)):
        L += link_xml(i)
    summary = []
    for i, (j, _) in enumerate(js):
        p = parent[i]
        d = np.asarray(j["axis"][1], float)
        d = d / np.linalg.norm(d)
        cont = _continuous(j, ns)
        a = actuator_for(j, acts)
        eff = _wheel_torque(j, ns, acts) if cont else float(a.get("stall_Nm", force)) * float(a.get("ratio", 1.0))
        vel = math.radians(float(a["speed_dps"])) if a.get("speed_dps") else float(velocity)
        lo, hi = [math.radians(float(x)) for x in (j.get("range") or (-180, 180))]
        jn = _joint_name(j)
        L.append(f'  <joint name={quoteattr(jn)} type="{"continuous" if cont else "revolute"}">')
        L.append(f'    <parent link={quoteattr(link_names[p])}/><child link={quoteattr(link_names[i])}/>')
        L.append(f'    <origin xyz="{xyz(origin[i] - origin[p])}" rpy="0 0 0"/><axis xyz="{xyz(d)}"/>')
        if cont:
            L.append(f'    <limit effort="{eff:.4f}" velocity="{vel:.4f}"/>')
        else:
            L.append(f'    <limit lower="{lo:.5f}" upper="{hi:.5f}" effort="{eff:.4f}" velocity="{vel:.4f}"/>')
        L.append('    <dynamics damping="0.05"/>')
        L.append("  </joint>")
        summary.append({"joint": jn, "parent": link_names[p], "child": link_names[i], "continuous": cont,
                        "effort_Nm": round(eff, 4)})
    L.append("</robot>")
    urdf = out / f"{name}.urdf"
    urdf.write_text("\n".join(L) + "\n")
    tot = sum(v[0] for v in inert.values())
    return {"urdf": str(urdf), "links": 1 + len(js), "joints": summary, "parts": len(parts), "left_out": empty,
            "mass_kg": round(tot, 4), "harness_mass_kg": round(mass.get("total_g", 0) / 1000.0, 4)}


def check(urdf: str, seconds: float = 0.5) -> dict:
    """Load the URDF in mujoco (its URDF reader), step it and report: it must load and stay finite."""
    import mujoco
    import numpy as np
    m = mujoco.MjModel.from_xml_path(urdf)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    return {"loaded": True, "nbody": int(m.nbody), "njnt": int(m.njnt), "ngeom": int(m.ngeom),
            "total_mass_kg": round(float(sum(m.body_mass)), 4), "finite": bool(np.all(np.isfinite(d.qpos)))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--force", type=float, default=1.0, help="joint effort limit (N m) when ACTUATORS has none")
    ap.add_argument("--velocity", type=float, default=3.0, help="joint velocity limit (rad/s) when ACTUATORS has none")
    ap.add_argument("--check", action="store_true", help="load the result in mujoco and step it")
    a = ap.parse_args(argv)
    rep = export(a.program, Path(a.out), force=a.force, velocity=a.velocity)
    if a.check:
        try:
            rep["mujoco"] = check(rep["urdf"])
        except Exception as e:
            rep["mujoco"] = {"error": f"{type(e).__name__}: {e}"}
    print(json.dumps(rep, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
