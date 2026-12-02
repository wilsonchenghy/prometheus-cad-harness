"""
A reaction-wheel balancer in MuJoCo, from its CAD: the program's MJCF (export_mjcf --free: the wheels as torque-driven
hinges), the BALANCE check's LQR (occ_services/balance.py, from the harness's own mass properties), the motors'
torque-speed line and current limits, IMU noise and a sample of delay; the contact is MuJoCo's (the bumpers' meshes
on a floor, with friction), not a pivot. It cross-checks the check's simplified model and makes a video.

    MUJOCO_GL=egl python -m cad_bench.balance_sim prog.py out/ [--mode corner] [--seconds 8] [--push 3.0:0.05]
                                                    [--tilt 2] [--video] [--seed 0]

--push t:J  a horizontal shove of J N s at the CG at time t (repeatable). Writes out/<mode>.json (the numbers),
out/<mode>.png (tilt, wheel speeds and torques against time) and with --video out/<mode>.mp4.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))


def _tensors(prog: str):
    from cad_bench.export_mjcf import _program
    from occ_runner import _mass_properties
    ns = _program(prog)
    parts = list((ns.get("parts") or {}).items())
    try:
        from boards import apply_catalogue
        apply_catalogue(ns, parts)
    except Exception:
        pass
    keep: dict = {}
    _mass_properties(parts, ns, keep)
    return ns, keep


def _quat_from_R(R):
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return np.array([w, x, y, z])


def _R_align(a, b):
    """a rotation taking unit vector a to b"""
    from scipy.spatial.transform import Rotation
    R, _ = Rotation.align_vectors([b], [a])
    return R.as_matrix()


def run(prog: str, out: str, mode: str = "corner", seconds: float = 8.0, pushes=((3.0, 0.05),), tilt_deg: float = 2.0,
        video: bool = False, seed: int = 0, fps: int = 30, mu: float = None) -> dict:
    import mujoco
    from balance import _perp_basis, _torque_limit, design
    from cad_bench.export_mjcf import export
    out_p = Path(out)
    out_p.mkdir(parents=True, exist_ok=True)
    ns, keep = _tensors(prog)
    decl = ns["BALANCE"]
    D = design(keep, decl)
    md = D[mode]
    P, act, L, cfg = md["plant"], md["active"], md["lqr"], dict(md["cfg"])
    if mu is not None:
        cfg["mu"] = mu
    with contextlib.redirect_stdout(io.StringIO()):
        rep = export(prog, out_p / "mjcf", free=True)
    # the contacts as what they are: a sphere of the bump's radius on each contact centre (a mesh's tessellated
    # round, collided as a hull, rolls from facet to facet in small impacts); the meshes do not touch the floor
    xml = Path(rep["xml"]).read_text()
    spheres = []
    for c in (decl.get("contacts") or {}).values():
        for q in c["points"]:
            key = tuple(round(float(v), 3) for v in q)
            if key not in [k_ for k_, _ in spheres]:
                spheres.append((key, float(c.get("radius", 0.0)) or 0.5))
    geo = "".join(f'      <geom name="contact_{i}" type="sphere" size="{r / 1000:.5f}" pos="{q[0] / 1000:.5f} '
                  f'{q[1] / 1000:.5f} {q[2] / 1000:.5f}" mass="0" rgba="0 0 0 0" contype="0" conaffinity="1" '
                  f'solref="0.004 1" friction="{float(cfg.get("mu", 0.4))} 0.005 0.0005"/>\n'
                  for i, (q, r) in enumerate(spheres))
    xml = xml.replace('<freejoint name="root"/>\n', '<freejoint name="root"/>\n' + geo, 1)
    import re
    # the floor at z = 0, in the XML: moving a world geom after compiling leaves MuJoCo's static broadphase where it
    # was (no contacts at all: the cube fell through, or flew off the old floor)
    xml = re.sub(r'(<geom name="floor" type="plane" pos="0 0 )[-0-9.]+(")', r'\g<1>0\g<2>', xml)
    xml = xml.replace("<asset>", '<asset>\n    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.97 0.97 0.98" '
                      'rgb2="0.78 0.80 0.84" width="256" height="256"/>', 1)
    xml = xml.replace('<visual>', '<visual><headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/>', 1)
    xml_p = Path(rep["xml"]).with_name("balance_sim.xml")
    xml_p.write_text(xml)
    m = mujoco.MjModel.from_xml_path(str(xml_p))
    m.opt.timestep = 0.001
    m.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC          # soft pyramidal contacts creep: the corner slid 100 mm in
    m.opt.noslip_iterations = 20                          # 6 s while balancing; a real bumper on a table does not
    d = mujoco.MjData(m)
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    m.geom_friction[floor][0] = float(cfg.get("mu", 0.4))
    # only the contact spheres touch the floor: MuJoCo collides meshes as their convex hulls, and a notched plate's
    # hull fills its notch, a phantom corner beside the bumper (it stood the cube on two points at 6 deg)
    for g in range(m.ngeom):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if g != floor and not nm.startswith("contact_"):
            m.geom_contype[g] = 0
            m.geom_conaffinity[g] = 0
    m.geom_solref[floor] = [0.004, 1.0]               # a hard floor (the default contact is soft)
    # which hinge spins which BALANCE wheel
    jids = []
    for w in [decl["wheels"][i] for i in act]:
        names = set([w["part"]] if isinstance(w["part"], str) else w["part"])
        jid = next(j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
                   and mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) in names)
        jids.append(jid)
    aids = [next(a for a in range(m.nu) if m.actuator_trnid[a][0] == j) for j in jids]
    qadr = [m.jnt_qposadr[j] for j in jids]
    vadr = [m.jnt_dofadr[j] for j in jids]
    root = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{Path(prog).stem.lower()}_base")
    # start: the CG straight over the contact, tilted by tilt_deg
    up = P["up"]
    R0 = _R_align(up, np.array([0, 0, 1.0]))
    E = _perp_basis(up) if P["kind"] == "point" else None
    tilt_axis = (E[:, 0] if P["kind"] == "point" else P["edge"])
    from scipy.spatial.transform import Rotation
    Rt = Rotation.from_rotvec(math.radians(tilt_deg) * (R0 @ tilt_axis)).as_matrix()
    R = Rt @ R0
    d.qpos[3:7] = _quat_from_R(R)
    d.qpos[0:3] = -R @ P["pivot"] + np.array([0, 0, 0.0002])
    mujoco.mj_forward(m, d)
    g0 = -up
    rng = np.random.default_rng(seed)
    an = math.radians(float(cfg["angle_noise_deg"]))
    gn = math.radians(float(cfg["gyro_noise_dps"]))
    dt_c = L["dt"]
    every = max(1, int(round(dt_c / m.opt.timestep)))
    K, dly = L["K"], L["delay"]
    n = len(act)
    queue = [np.zeros(n) for _ in range(dly)]
    ws = [P["wheels"][i] for i in act]
    v_bus = float(cfg["v_bus"])
    push_q = sorted((float(t), float(J)) for t, J in pushes)
    log = {"t": [], "tilt_deg": [], "rpm": [], "tau": [], "xy_mm": []}
    frames = []
    renderer = None
    if video:
        renderer = mujoco.Renderer(m, 720, 960)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0, 0, 0.12]
        cam.distance, cam.elevation, cam.azimuth = 0.52, -14, 120
    tau = np.zeros(n)
    steps = int(seconds / m.opt.timestep)
    fell = False
    push_force = None
    for k in range(steps):
        t = k * m.opt.timestep
        if k % every == 0:
            Rb = d.xmat[root].reshape(3, 3)
            gam = Rb.T @ np.array([0, 0, -1.0])
            dlt = -np.cross(g0, gam)
            wb = d.qvel[3:6].copy()                       # free joint: angular velocity in the body frame
            if P["kind"] == "point":
                s_ = E.T @ dlt + rng.normal(0, an, 2)
                x = np.concatenate([s_, wb + rng.normal(0, gn, 3)])
            else:
                e = P["edge"]
                x = np.array([float(dlt @ e) + rng.normal(0, an), float(wb @ e) + rng.normal(0, gn)])
            ps = np.array([d.qvel[v] for v in vadr])
            pa = np.array([d.qpos[q] for q in qadr])
            x = np.concatenate([x, ps] + ([pa] if L["wheel_angle"] else []))
            xa = np.concatenate([x] + queue[::-1]) if dly else x
            u = -K @ xa
            ua = queue[0] if dly else u
            if dly:
                queue = queue[1:] + [u]
            tau = np.array([_torque_limit(ws[i], ua[i], ps[i], v_bus)[0] for i in range(n)])
            for i, a in enumerate(aids):
                d.ctrl[a] = tau[i]
            tilt = math.degrees(math.acos(float(np.clip(gam @ g0, -1, 1))))
            log["t"].append(round(t, 4))
            log["tilt_deg"].append(round(tilt, 3))
            log["rpm"].append([round(float(v) * 60 / (2 * math.pi), 1) for v in ps])
            log["tau"].append([round(float(v), 4) for v in tau])
            pv = d.contact[0].pos if d.ncon else d.xpos[root]                   # where the contact is now
            log["xy_mm"].append([round(float(pv[0]) * 1000, 3), round(float(pv[1]) * 1000, 3)])
            log.setdefault("yaw_rate_dps", []).append(round(math.degrees(float(d.qvel[3:6] @ up)), 3))
            if tilt > 30:
                fell = True
        d.xfrc_applied[root][:] = 0
        while push_q and t >= push_q[0][0]:
            tp, J = push_q.pop(0)
            push_force = (t + 0.01, J / 0.01)               # spread over 10 ms
        if push_force and t < push_force[0]:
            h = R0 @ (E[:, 1] if P["kind"] == "point" else np.cross(P["edge"], up))
            hw = d.xmat[root].reshape(3, 3) @ (R0.T @ h)
            hw[2] = 0
            hw /= max(np.linalg.norm(hw), 1e-9)
            d.xfrc_applied[root][:3] = push_force[1] * hw
            # at the CG: MuJoCo applies xfrc at the body's CoM already
        mujoco.mj_step(m, d)
        if renderer is not None and k % int(1.0 / (fps * m.opt.timestep)) == 0:
            cam.azimuth += 0.25                            # a slow orbit
            renderer.update_scene(d, cam)
            frames.append(renderer.render().copy())
        if fell and t > (log["t"][-1] if log["t"] else 0) + 0.5:
            break
    tl = np.array(log["tilt_deg"])
    rpm = np.abs(np.array(log["rpm"]))
    res = {"mode": mode, "fell": fell, "seconds": round(log["t"][-1], 2), "max_tilt_deg": round(float(tl.max()), 2),
           "final_tilt_deg": round(float(tl[-1]), 3), "settled_tilt_deg_rms": round(float(np.sqrt(np.mean(tl[len(tl) // 2:] ** 2))), 3),
           "max_wheel_rpm": round(float(rpm.max())), "final_wheel_rpm": [round(float(v)) for v in rpm[-1]],
           "peak_torque_Nm": round(float(np.abs(np.array(log["tau"])).max()), 4),
           "pushes": [list(p) for p in pushes], "tilt0_deg": tilt_deg, "mass_kg": rep["mass_kg"]}
    (out_p / f"{mode}.json").write_text(json.dumps({**res, "log": log}))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
        tt = np.array(log["t"])
        ax[0].plot(tt, tl, color="#1f6feb")
        ax[0].set_ylabel("tilt (deg)")
        for i, w in enumerate(ws):
            ax[1].plot(tt, np.array(log["rpm"])[:, i], label=f"wheel {w['name']}")
            ax[2].plot(tt, np.array(log["tau"])[:, i], label=f"wheel {w['name']}")
        ax[1].set_ylabel("wheel (rpm)")
        ax[2].set_ylabel("torque (N m)")
        ax[2].set_xlabel("time (s)")
        ax[1].legend(loc="upper right", fontsize=8)
        for p_ in pushes:
            for a_ in ax:
                a_.axvline(p_[0], color="#999", lw=0.8, ls="--")
        ax[0].set_title(f"{Path(prog).stem}: {mode} balance in MuJoCo")
        fig.tight_layout()
        fig.savefig(out_p / f"{mode}.png", dpi=110)
        plt.close(fig)
    except Exception:
        pass
    if frames:
        import subprocess
        h, w_ = frames[0].shape[:2]
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                               "-s", f"{w_}x{h}", "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                               "-crf", "20", str(out_p / f"{mode.replace(' ', '_')}.mp4")], stdin=subprocess.PIPE)
        for fr in frames:
            ff.stdin.write(np.ascontiguousarray(fr).tobytes())
        ff.stdin.close()
        ff.wait()
        res["video"] = str(out_p / f"{mode.replace(' ', '_')}.mp4")
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--mode", default="corner")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--push", action="append", default=None, help="t:J (s : N s)")
    ap.add_argument("--tilt", type=float, default=2.0)
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--mu", type=float, default=None, help="contact friction (default BALANCE mu)")
    a = ap.parse_args(argv)
    pushes = [tuple(float(v) for v in p.split(":")) for p in a.push] if a.push else [(3.0, 0.05)]
    print(json.dumps(run(a.program, a.out, a.mode, a.seconds, pushes, a.tilt, a.video, a.seed, mu=a.mu), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
