"""
Balance (two kinds, both from the CAD's own mass properties). Reaction wheels: does a body balancing on a point (a corner) or a line (an edge) stay up, from the CAD's own
mass properties? (Cubli-style cubes, reaction-wheel pendulums and unicycles, a momentum-wheel stabiliser.)

    BALANCE = {
      "wheels": [{"name": "x", "part": ["rotor_x", "hub_x", "wheel_x", ...],   # everything that spins with the wheel
                  "axis": [[0, 0, 0], [1, 0, 0]],
                  "motor": "gl30" | {"kt": N m/A, "ohm": phase-phase, "noload_rpm": at "v_rated", "v_rated": V,
                                     "A_peak": A, "A_rated": A, "rated_Nm": N m},
                  "driver_A": 8.0},                              # the driver's current limit
                 ...],
      "contacts": {"corner": {"points": [[x, y, z]], "radius": 6.0},                    # one point: balance on it
                   "edge x": {"points": [[x, y, z], [x, y, z]], "radius": 6.0}},          # two: on the line between
      "v_bus": 10.5,          # the lowest battery voltage it must balance at (3S at its cut-off ~10.5)
      "loop_hz": 500, "delay_steps": 1,                  # control rate, samples of delay (sensor -> torque)
      "angle_noise_deg": 0.05, "gyro_noise_dps": 0.1,     # the attitude estimate's noise (per sample)
      "bias_deg": 0.5,        # error in the believed balance point (CG offset, IMU mounting): sets a steady wheel speed
      "tilt0_deg": 2.0,       # it must catch itself from this tilt (released at rest)
      "push_Ns": 0.02,        # and a horizontal shove of this impulse at its CG
      "mu": 0.4,              # friction at the contact (PETG / aluminium on a table ~0.3-0.5)
      "contact_parts": [...], # the parts that touch the floor (cad_bench.balance_sim collides only these)
      "q": {...}              # optional LQR weights (Bryson maxima): angle_deg, rate_dps, wheel_rpm, torque_frac
    }

What it does, per contact mode (each a few seconds):
- the plant: the whole body's inertia about the contact (wheels locked), each spinning set's own spin inertia and axis,
  the gravity lever from the contact's centre of curvature to the CG (a round bumper of radius r rocks like a pivot
  r above the floor: the destabilising lever is the CG's distance from the bump's centre); the linearised model
  (Cubli: Muehlebach & D'Andrea 2013), with the attitude perpendicular to gravity, the body rates and the wheel speeds;
- an LQR (discrete, at loop_hz, the delay folded in), the gains returned for the firmware;
- a nonlinear simulation (rigid body on a fixed pivot, gyroscopic terms, every wheel's spin) with each motor's
  torque-speed line at v_bus (back EMF), the driver's and the motor's current limits, IMU noise, the believed-balance
  bias and the loop's delay: (1) released at tilt0 in several directions, (2) the largest tilt it catches,
  (3) the largest shove it takes, (4) 5 s of noisy balancing: RMS torque against the motor's rated torque (heat),
  power from the battery, (5) the steady wheel speed the bias needs against the motor's no-load speed, and the
  friction and lift-off at the contact throughout.
Not modelled: the contact rolling on its round (taken as a pivot at the bump's centre), floor compliance, motor
current-loop dynamics (torque follows the command within a sample), structural flex, the estimator itself (noise and
bias stand in for it), the jump-up (it reports the wheel momentum a brake-driven jump onto the edge would need).
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence

import numpy as np

G = 9.81

DEFAULTS = {"v_bus": 10.5, "loop_hz": 500.0, "delay_steps": 1, "angle_noise_deg": 0.05, "gyro_noise_dps": 0.1,
            "bias_deg": 0.5, "tilt0_deg": 2.0, "push_Ns": 0.02, "mu": 0.4, "wheel_angle": True}
Q_DEFAULT = {"angle_deg": 1.0, "rate_dps": 30.0, "wheel_rpm": 3000.0, "wheel_turns": 20.0, "torque_frac": 0.5}


def motor_spec(m) -> Dict[str, float]:
    """kt (N m/A), ke (V s/rad), ohm, A_peak, A_rated, rated_Nm, w_max (rad/s at v_rated) from a name or a dict"""
    if isinstance(m, str):
        if m.lower() == "gl30":
            from pcad import GL30
            m = dict(GL30)
        elif m.lower() == "n20":
            from pcad import N20
            m = {**N20, "v_rated": 6.0}
        else:
            raise ValueError(f"unknown motor '{m}': give a dict (kt, ohm, noload_rpm, v_rated, A_peak, A_rated)")
    m = dict(m)
    if "kt" not in m and "stall_Nm" in m:                    # a gearmotor's catalogue line, at its output shaft
        v = float(m.get("v_rated", 6.0))
        m = {"kt": m["stall_Nm"] / m["stall_A"], "ohm": v / m["stall_A"], "noload_rpm": m["noload_rpm"], "v_rated": v,
             "A_peak": m["stall_A"], "A_rated": m.get("A_rated", 0.25 * m["stall_A"]),     # ASSUMED: ~1/4 stall continuous
             "rated_Nm": m.get("rated_Nm", 0.25 * m["stall_Nm"])}
    kt = float(m["kt"])
    v = float(m.get("v_rated", 12.0))
    w0 = float(m["noload_rpm"]) * 2 * math.pi / 60.0 if m.get("noload_rpm") else v / kt
    ke = v / w0
    return {"kt": kt, "ke": ke, "ohm": float(m["ohm"]), "A_peak": float(m.get("A_peak", 1e9)),
            "A_rated": float(m.get("A_rated", m.get("A_peak", 1e9))), "rated_Nm": float(m.get("rated_Nm", kt * float(m.get("A_rated", 1.0)))),
            "v_rated": v, "w_max": w0}


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _perp_basis(n):
    n = _unit(n)
    t = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = _unit(np.cross(n, t))
    return np.stack([e1, np.cross(n, e1)], axis=1)          # 3 x 2


def plant(tensors: Dict[str, tuple], wheels: Sequence[dict], contact: dict) -> dict:
    """the rigid-body numbers for one contact mode, SI units. tensors: part -> (g, cg mm, I g mm2 about its cg)"""
    m = sum(t[0] for t in tensors.values()) / 1000.0
    cg = sum(t[0] * np.asarray(t[1], float) for t in tensors.values()) / (m * 1000.0) / 1000.0     # m
    pts = [np.asarray(p, float) / 1000.0 for p in contact["points"]]
    rad = float(contact.get("radius", 0.0)) / 1000.0
    if len(pts) == 1:
        centre = pts[0]
        up = _unit(cg - centre)                              # the CG straight above the bump's centre
        pivot = centre - rad * up                            # the contact point on the floor
        kind, edge = "point", None
    else:
        a, b = pts[:2]
        edge = _unit(b - a)
        foot = a + np.dot(cg - a, edge) * edge
        up = _unit(cg - foot)
        pivot = foot - rad * up
        centre = foot
        kind = "line"
    lever = float(np.linalg.norm(cg - centre))              # gravity lever (destabilising)
    J = np.zeros((3, 3))
    for g_, c, I in tensors.values():
        mk = g_ / 1000.0
        d = np.asarray(c, float) / 1000.0 - pivot
        J += np.asarray(I, float) * 1e-9 + mk * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    ws = []
    for w in wheels:
        names = [w["part"]] if isinstance(w["part"], str) else list(w["part"])
        p0, d0 = w["axis"]
        ax = _unit(d0)
        Iw = 0.0
        for n in names:
            if n not in tensors:
                continue
            g_, c, I = tensors[n]
            mk = g_ / 1000.0
            r = np.asarray(c, float) / 1000.0 - np.asarray(p0, float) / 1000.0
            r_perp = r - np.dot(r, ax) * ax
            Iw += float(ax @ (np.asarray(I, float) * 1e-9) @ ax) + mk * float(np.dot(r_perp, r_perp))
        spec = motor_spec(w.get("motor", "gl30"))
        i_lim = min(spec["A_peak"], float(w.get("driver_A", 1e9)))
        ws.append({"name": w.get("name") or names[0], "axis": ax, "Iw": Iw, "spec": spec, "i_lim": i_lim})
    return {"m": m, "cg": cg, "pivot": pivot, "up": up, "lever": lever, "J": J, "kind": kind, "edge": edge,
            "wheels": ws, "contact_radius": rad}


def _lin(P, active, wheel_angle: bool = True):
    """continuous linear model. point: x = [s1, s2, w (3), psidot (n), psi (n)]; line: x = [theta, thetadot,
    psidot (n), psi (n)]. The wheel angles (psi, from the motors' encoders) are integral states: with them the loop
    absorbs an error in the believed balance point as a wheel *angle* offset instead of a steady wheel *speed*."""
    if P["kind"] == "rolling":
        return _lin_rolling(P)
    A, B, aux = _lin_core(P, active)
    if not wheel_angle:
        return A, B, aux
    n = len(active)
    N = A.shape[0]
    A2 = np.zeros((N + n, N + n))
    A2[:N, :N] = A
    A2[N:, N - n:N] = np.eye(n)
    B2 = np.zeros((N + n, B.shape[1]))
    B2[:N] = B
    return A2, B2, aux


def _lin_core(P, active):
    ws = [P["wheels"][i] for i in active]
    n = len(ws)
    m, l = P["m"], P["lever"]
    if P["kind"] == "point":
        A_ = np.stack([w["axis"] for w in ws], axis=1)       # 3 x n
        Iw = np.array([w["Iw"] for w in ws])
        Jb = P["J"] - (A_ * Iw) @ A_.T
        Jinv = np.linalg.inv(Jb)
        E = _perp_basis(P["up"])
        N = 2 + 3 + n
        A = np.zeros((N, N))
        B = np.zeros((N, n))
        A[0:2, 2:5] = E.T
        Kg = m * G * l * E                                   # gravity torque per unit (s1, s2)
        A[2:5, 0:2] = Jinv @ Kg
        B[2:5, :] = -Jinv @ A_
        A[5:, :] = -A_.T @ A[2:5, :]
        B[5:, :] = np.diag(1.0 / Iw) - A_.T @ B[2:5, :]
        return A, B, {"E": E, "Jb": Jb, "axes": A_, "Iw": Iw}
    e = P["edge"]
    c = np.array([float(np.dot(w["axis"], e)) for w in ws])
    Iw = np.array([w["Iw"] for w in ws])
    Je = float(e @ P["J"] @ e) - float(np.sum(Iw * c * c))
    N = 2 + n
    A = np.zeros((N, N))
    B = np.zeros((N, n))
    A[0, 1] = 1.0
    A[1, 0] = m * G * l / Je
    B[1, :] = -c / Je
    A[2:, :] = -np.outer(c, A[1, :])
    B[2:, :] = np.diag(1.0 / Iw) - np.outer(c, B[1, :])
    return A, B, {"c": c, "Je": Je, "Iw": Iw}


def lqr(P, active, cfg) -> dict:
    """discrete LQR at loop_hz with delay_steps of input delay; returns K for u = -K [x; u_prev...]"""
    from scipy.linalg import expm, solve_discrete_are
    A, B, aux = _lin(P, active, bool(cfg.get("wheel_angle", True)))
    dt = 1.0 / float(cfg["loop_hz"])
    n, mu = A.shape[0], B.shape[1]
    M = np.zeros((n + mu, n + mu))
    M[:n, :n], M[:n, n:] = A * dt, B * dt
    Md = expm(M)
    Ad, Bd = Md[:n, :n], Md[:n, n:]
    d = int(cfg["delay_steps"])
    q = {**Q_DEFAULT, **(cfg.get("q") or {})}
    ws = [P["wheels"][i] for i in active]
    tmax = np.array([w["spec"]["kt"] * w["i_lim"] * q["torque_frac"] for w in ws])
    wq = 1.0 / (q["wheel_rpm"] * 2 * math.pi / 60.0) ** 2
    pq = [1.0 / (q["wheel_turns"] * 2 * math.pi) ** 2] * len(ws) if cfg.get("wheel_angle", True) else []
    if P["kind"] == "rolling":
        q = {**Q_ROLL, **(cfg.get("q") or {})}
        # (no more than the tyres can put down: mu x the weight at the tyre's radius)
        grip = float(cfg.get("mu", 0.6)) * (P["m"] + P["mw"]) * G * P["r"]
        tmax = np.array([min(w["spec"]["kt"] * w["i_lim"], grip) * q["torque_frac"] for w in ws])
        qd = [1 / (q["pos_mm"] / 1000) ** 2, 1 / (q["speed_mms"] / 1000) ** 2, 1 / math.radians(q["angle_deg"]) ** 2,
              1 / math.radians(q["rate_dps"]) ** 2]
    elif P["kind"] == "point":
        qd = [1 / math.radians(q["angle_deg"]) ** 2] * 2 + [1 / math.radians(q["rate_dps"]) ** 2] * 3 + [wq] * len(ws) + pq
    else:
        qd = [1 / math.radians(q["angle_deg"]) ** 2, 1 / math.radians(q["rate_dps"]) ** 2] + [wq] * len(ws) + pq
    Q = np.diag(qd)
    R = np.diag(1.0 / tmax ** 2)
    # augment: x_{k+1} = Ad x + Bd u_{k-d}; carry the last d inputs as states
    na = n + d * mu
    Aa = np.zeros((na, na))
    Ba = np.zeros((na, mu))
    Aa[:n, :n] = Ad
    if d == 0:
        Ba[:n] = Bd
    else:
        Aa[:n, n:n + mu] = Bd                                 # the oldest queued input acts now
        for k in range(d - 1):
            Aa[n + k * mu:n + (k + 1) * mu, n + (k + 1) * mu:n + (k + 2) * mu] = np.eye(mu)
        Ba[n + (d - 1) * mu:, :] = np.eye(mu)
    Qa = np.zeros((na, na))
    Qa[:n, :n] = Q
    # On a point the angular momentum about the vertical is conserved (gravity and a point contact give no yaw
    # torque): an uncontrollable mode at exactly 1, which a plain DARE cannot take. Discounting (rho < 1) puts it
    # inside the circle; the gains stay those of the controllable part.
    rho = 0.9995
    Pr = solve_discrete_are(rho * Aa, rho * Ba, Qa, R)
    K = np.linalg.solve(R + rho * rho * Ba.T @ Pr @ Ba, rho * rho * Ba.T @ Pr @ Aa)
    eig = np.linalg.eigvals(Aa - Ba @ K)
    eig = eig[np.abs(eig - 1.0) > 1e-5]                       # the conserved momentum's mode (and its integral)
    ol = np.linalg.eigvals(A)
    return {"K": K, "dt": dt, "n": n, "nu": mu, "aux": aux, "closed_loop_max_abs_eig": float(np.max(np.abs(eig))),
            "open_loop_unstable_pole_hz": float(np.max(ol.real)) / (2 * math.pi), "delay": d,
            "wheel_angle": bool(cfg.get("wheel_angle", True)) and P["kind"] != "rolling"}


def _torque_limit(w, tau, wspeed, v_bus):
    """the torque the motor can give now: driver / motor current limit, and the voltage left after back EMF"""
    s = w["spec"]
    i_lim = w["i_lim"]
    if tau * wspeed > 0:                                     # motoring: back EMF eats the voltage
        i_v = max(0.0, (v_bus - s["ke"] * abs(wspeed)) / s["ohm"])
    else:                                                    # braking: back EMF helps
        i_v = (v_bus + s["ke"] * abs(wspeed)) / s["ohm"]
    lim = s["kt"] * min(i_lim, i_v)
    return float(np.clip(tau, -lim, lim)), abs(tau) / max(s["kt"], 1e-9)


def simulate(P, active, L, cfg, tilt=(0.0, 0.0), push=None, seconds=3.0, noise=True, bias=(0.0, 0.0), seed=0) -> dict:
    """nonlinear run. tilt: initial angle (rad) as the state's attitude coordinates; push: (impulse N s, direction in
    the attitude plane (unit 2-vector) or +-1 on an edge) applied at t = 0.2 s. Returns the trace's numbers."""
    rng = np.random.default_rng(seed)
    ws = [P["wheels"][i] for i in active]
    n = len(ws)
    m, l = P["m"], P["lever"]
    dt_c = L["dt"]
    sub = max(1, int(round(1000.0 * dt_c)))                # ~1 kHz RK4 (the fall time constant is ~100 ms)
    h = dt_c / sub
    K, d = L["K"], L["delay"]
    queue = [np.zeros(n) for _ in range(d)]
    an = math.radians(float(cfg["angle_noise_deg"])) if noise else 0.0
    gn = math.radians(float(cfg["gyro_noise_dps"])) if noise else 0.0
    v_bus = float(cfg["v_bus"])
    t_push = 0.2
    out = {"fell": False, "max_tilt_deg": 0.0, "max_wheel_rpm": 0.0, "max_torque_Nm": 0.0, "slip_ratio": 0.0,
           "lift": False, "sum_tau2": np.zeros(n), "energy_J": 0.0, "steps": 0}
    if P["kind"] == "point":
        A_, Iw = L["aux"]["axes"], L["aux"]["Iw"]
        Jp, Jb = P["J"], L["aux"]["Jb"]
        Jinv = np.linalg.inv(Jb)
        E = L["aux"]["E"]
        g0 = -P["up"]                                        # gravity direction in the body frame at balance
        rg = -l * g0                                         # bump centre -> CG
        rc = P["cg"] - P["pivot"]                            # contact -> CG (for the contact force)
        delta0 = E @ np.asarray(tilt, float)
        gam = g0 + np.cross(g0, delta0)                      # small rotation
        gam = _unit(gam)
        w = np.zeros(3)
        ps = np.zeros(n)
        pa = np.zeros(n)

        def deriv(gam, w, ps, tau):
            H = Jp @ w + A_ @ (Iw * ps)
            tg = np.cross(rg, m * G * gam)
            wd = Jinv @ (tg - np.cross(w, H) - A_ @ tau)
            psd = tau / Iw - A_.T @ wd
            return np.cross(gam, w), wd, psd

        steps = int(seconds / dt_c)
        for k in range(steps):
            # measurement -> state estimate
            # gam = g0 + g0 x delta -> g0 x gam = g0 x (g0 x delta) = -delta_perp  =>  delta_perp = -(g0 x gam)
            s_true = -E.T @ np.cross(g0, gam)
            s_meas = s_true + (rng.normal(0, an, 2) if an else 0.0) + np.asarray(bias, float)
            w_meas = w + (rng.normal(0, gn, 3) if gn else 0.0)
            x = np.concatenate([s_meas, w_meas, ps] + ([pa] if L["wheel_angle"] else []))
            xa = np.concatenate([x] + queue[::-1]) if d else x
            u = -K @ xa
            tau_applied = queue[0] if d else u
            if d:
                queue = queue[1:] + [u]
            tau = np.array([_torque_limit(ws[i], tau_applied[i], ps[i], v_bus)[0] for i in range(n)])
            for _ in range(sub):                             # RK4 with the torque held
                k1 = deriv(gam, w, ps, tau)
                k2 = deriv(gam + 0.5 * h * k1[0], w + 0.5 * h * k1[1], ps + 0.5 * h * k1[2], tau)
                k3 = deriv(gam + 0.5 * h * k2[0], w + 0.5 * h * k2[1], ps + 0.5 * h * k2[2], tau)
                k4 = deriv(gam + h * k3[0], w + h * k3[1], ps + h * k3[2], tau)
                gam = _unit(gam + h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]))
                w = w + h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
                ps_new = ps + h / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
                pa = pa + 0.5 * h * (ps + ps_new)
                ps = ps_new
            if push is not None and abs(k * dt_c - t_push) < dt_c / 2:
                J_imp, dirn = push                           # impulse at the CG, horizontal, along E @ dirn
                fdir = E @ _unit(dirn)
                dL = np.cross(rc, J_imp * fdir)              # angular impulse about the contact
                dw = Jb_inv_full(Jp, A_, Iw) @ dL
                w = w + dw
                ps = ps - A_.T @ dw                          # the free wheels keep their absolute spin
            _, wd, _ = deriv(gam, w, ps, tau)
            a_cg = np.cross(wd, rc) + np.cross(w, np.cross(w, rc))
            F = m * a_cg - m * G * gam                       # force the floor must give
            Nn = float(np.dot(F, -gam))
            Ft = float(np.linalg.norm(F - Nn * -gam))
            if Nn <= 0:
                out["lift"] = True
            else:
                out["slip_ratio"] = max(out["slip_ratio"], Ft / Nn)
            tilt_deg = math.degrees(math.acos(float(np.clip(np.dot(gam, g0), -1, 1))))
            out["max_tilt_deg"] = max(out["max_tilt_deg"], tilt_deg)
            out["max_wheel_rpm"] = max(out["max_wheel_rpm"], float(np.max(np.abs(ps))) * 60 / (2 * math.pi))
            out["max_torque_Nm"] = max(out["max_torque_Nm"], float(np.max(np.abs(tau))))
            out["sum_tau2"] += tau ** 2
            out["energy_J"] += dt_c * sum(_elec_power(ws[i], tau[i], ps[i]) for i in range(n))
            out["steps"] += 1
            if tilt_deg > 25.0:
                out["fell"] = True
                break
        out["final_tilt_deg"] = tilt_deg
        out["final_wheel_rpm"] = [float(x) * 60 / (2 * math.pi) for x in ps]
    else:
        c, Iw, Je_red = L["aux"]["c"], L["aux"]["Iw"], L["aux"]["Je"]
        e = P["edge"]
        Je = float(e @ P["J"] @ e)
        rc = P["cg"] - P["pivot"]
        dc = float(np.linalg.norm(rc - np.dot(rc, e) * e))
        th, thd = float(tilt[0]), 0.0
        ps = np.zeros(n)
        pa = np.zeros(n)

        def deriv(th, thd, ps, tau):
            thdd = (m * G * l * math.sin(th) - float(np.dot(c, tau))) / Je_red
            psd = tau / Iw - c * thdd
            return thd, thdd, psd

        steps = int(seconds / dt_c)
        for k in range(steps):
            s_meas = th + (rng.normal(0, an) if an else 0.0) + float(bias[0])
            w_meas = thd + (rng.normal(0, gn) if gn else 0.0)
            x = np.concatenate([[s_meas, w_meas], ps] + ([pa] if L["wheel_angle"] else []))
            xa = np.concatenate([x] + queue[::-1]) if d else x
            u = -K @ xa
            tau_applied = queue[0] if d else u
            if d:
                queue = queue[1:] + [u]
            tau = np.array([_torque_limit(ws[i], tau_applied[i], ps[i], v_bus)[0] for i in range(n)])
            for _ in range(sub):
                k1 = deriv(th, thd, ps, tau)
                k2 = deriv(th + 0.5 * h * k1[0], thd + 0.5 * h * k1[1], ps + 0.5 * h * k1[2], tau)
                k3 = deriv(th + 0.5 * h * k2[0], thd + 0.5 * h * k2[1], ps + 0.5 * h * k2[2], tau)
                k4 = deriv(th + h * k3[0], thd + h * k3[1], ps + h * k3[2], tau)
                th += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
                thd += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
                ps_new = ps + h / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
                pa = pa + 0.5 * h * (ps + ps_new)
                ps = ps_new
            if push is not None and abs(k * dt_c - t_push) < dt_c / 2:
                J_imp, sgn = push
                dth = float(np.sign(sgn) or 1.0) * J_imp * dc / Je_red
                thd += dth
                ps = ps - c * dth
            _, thdd, _ = deriv(th, thd, ps, tau)
            # floor force: CG on a circle of radius dc about the edge
            at, an_ = dc * thdd, dc * thd * thd
            Nn = m * G * math.cos(th) - m * an_
            Ft = abs(m * at - m * G * math.sin(th))
            if Nn <= 0:
                out["lift"] = True
            else:
                out["slip_ratio"] = max(out["slip_ratio"], Ft / Nn)
            tilt_deg = abs(math.degrees(th))
            out["max_tilt_deg"] = max(out["max_tilt_deg"], tilt_deg)
            out["max_wheel_rpm"] = max(out["max_wheel_rpm"], float(np.max(np.abs(ps))) * 60 / (2 * math.pi))
            out["max_torque_Nm"] = max(out["max_torque_Nm"], float(np.max(np.abs(tau))))
            out["sum_tau2"] += tau ** 2
            out["energy_J"] += dt_c * sum(_elec_power(ws[i], tau[i], ps[i]) for i in range(n))
            out["steps"] += 1
            if tilt_deg > 25.0:
                out["fell"] = True
                break
        out["final_tilt_deg"] = tilt_deg
        out["final_wheel_rpm"] = [float(x) * 60 / (2 * math.pi) for x in ps]
    T = max(out["steps"], 1) * dt_c
    out["rms_torque_Nm"] = [float(math.sqrt(v / max(out["steps"], 1))) for v in out["sum_tau2"]]
    out["avg_power_W"] = out["energy_J"] / T
    del out["sum_tau2"]
    return out


def Jb_inv_full(Jp, A_, Iw):
    """an impulse on the body with the wheels free: the body's inverse inertia with the wheels' spin taken out"""
    return np.linalg.inv(Jp - (A_ * Iw) @ A_.T)


def _elec_power(w, tau, wspeed):
    """battery power for one motor: copper loss + mechanical (regen counted as zero: most small drivers burn it)"""
    s = w["spec"]
    i = abs(tau) / s["kt"]
    return i * i * s["ohm"] * 0.75 + max(0.0, tau * wspeed)     # ~0.75: FOC phase current vs the phase-phase R


def _bisect(fn, lo, hi, iters=7):
    """largest x in [lo, hi] with fn(x) True (fn(lo) assumed True)"""
    if fn(hi):
        return hi
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if fn(mid):
            lo = mid
        else:
            hi = mid
    return lo


def _active(P):
    """the wheels that act on this mode: all for a point; on a line those not perpendicular to it"""
    if P["kind"] == "point":
        return list(range(len(P["wheels"])))
    return [i for i, w in enumerate(P["wheels"]) if abs(float(np.dot(w["axis"], P["edge"]))) > 0.2]


def design(tensors: Dict[str, tuple], decl: dict) -> Dict[str, dict]:
    """plant + LQR per contact mode (for the report and the firmware's gains)"""
    cfg = {**DEFAULTS, **{k: v for k, v in decl.items() if k not in ("wheels", "contacts", "contact_parts")}}
    out = {}
    for name, c in (decl.get("contacts") or {}).items():
        P = plant(tensors, decl["wheels"], c)
        act = _active(P)
        out[name] = {"plant": P, "active": act, "lqr": lqr(P, act, cfg) if act else None, "cfg": cfg}
    return out


def report(tensors: Dict[str, tuple], decl: dict, quick: bool = True) -> dict:
    """run every contact mode (or the rolling balancer); problems are the harness feedback"""
    if isinstance(decl.get("rolling"), dict):
        return rolling_report(tensors, decl, quick)
    problems, notes, rows = [], [], []
    try:
        modes = design(tensors, decl)
    except Exception as e:
        return {"problems": [f"BALANCE: could not build the model: {e}"], "notes": [], "modes": []}
    for name, md in modes.items():
        P, act, L, cfg = md["plant"], md["active"], md["lqr"], md["cfg"]
        ws = P["wheels"]
        row = {"mode": name, "kind": P["kind"], "mass_kg": round(P["m"], 3), "lever_mm": round(P["lever"] * 1000, 1),
               "wheels": [ws[i]["name"] for i in act],
               "wheel_inertia_gcm2": [round(ws[i]["Iw"] * 1e7, 1) for i in act]}
        if not act:
            problems.append(f"BALANCE {name}: no wheel acts about this contact (every wheel axis is perpendicular to "
                            f"the edge): add or turn a wheel.")
            rows.append(row)
            continue
        A, B, _ = _lin(P, act)
        row["fall_time_const_ms"] = round(1000.0 / max(1e-9, L["open_loop_unstable_pole_hz"] * 2 * math.pi), 1)
        row["closed_loop_max_abs_eig"] = round(L["closed_loop_max_abs_eig"], 4)
        if L["closed_loop_max_abs_eig"] >= 1.0:
            problems.append(f"BALANCE {name}: the LQR cannot stabilise it at {cfg['loop_hz']:g} Hz with "
                            f"{cfg['delay_steps']} sample(s) of delay: run the loop faster.")
        # static: the gravity torque at tilt0 vs what the motors give at rest
        tilt0 = math.radians(float(cfg["tilt0_deg"]))
        t_need = P["m"] * G * P["lever"] * math.sin(tilt0)
        if P["kind"] == "point":
            caps = [ws[i]["spec"]["kt"] * ws[i]["i_lim"] for i in act]
            E = _perp_basis(P["up"])
            ax = np.stack([ws[i]["axis"] for i in act], axis=1)
            # the weakest horizontal direction: min over directions of the best combined torque (sum |a_i . d| * cap)
            t_cap = min(sum(abs(float(np.dot(ax[:, j], E @ np.array([math.cos(t), math.sin(t)])))) * caps[j]
                            for j in range(len(act))) for t in np.linspace(0, math.pi, 37))
        else:
            t_cap = sum(abs(float(np.dot(ws[i]["axis"], P["edge"]))) * ws[i]["spec"]["kt"] * ws[i]["i_lim"] for i in act)
        row["torque_needed_at_tilt0_Nm"] = round(t_need, 4)
        row["torque_available_Nm"] = round(t_cap, 4)
        row["hold_angle_deg"] = round(math.degrees(math.asin(min(1.0, t_cap / (P["m"] * G * P["lever"])))), 1)
        dirs = ([(1.0, 0.0), (0.0, 1.0), (-0.7071, 0.7071), (-1.0, 0.0)] if P["kind"] == "point" else [(1.0,), (-1.0,)])

        def ok_tilt(deg, dirs_=dirs):
            for dv in dirs_:
                t = tuple(math.radians(deg) * np.asarray(dv + ((0.0,) if len(dv) == 1 else ()), float))
                r = simulate(P, act, L, cfg, tilt=t, seconds=2.5, noise=False)
                if r["fell"] or r["final_tilt_deg"] > 2.0:
                    return False
            return True

        r0s = []
        for dv in (dirs if not quick else dirs[:2]):
            t = tuple(tilt0 * np.asarray(dv + ((0.0,) if len(dv) == 1 else ()), float))
            r0s.append(simulate(P, act, L, cfg, tilt=t, seconds=3.0, noise=True))
        worst = max(r0s, key=lambda r: (r["fell"], r["max_tilt_deg"]))
        row["tilt0"] = {"deg": cfg["tilt0_deg"], "fell": any(r["fell"] for r in r0s),
                        "peak_tilt_deg": round(worst["max_tilt_deg"], 2),
                        "peak_torque_Nm": round(max(r["max_torque_Nm"] for r in r0s), 4),
                        "peak_wheel_rpm": round(max(r["max_wheel_rpm"] for r in r0s)),
                        "slip_ratio": round(max(r["slip_ratio"] for r in r0s), 3)}
        if row["tilt0"]["fell"]:
            problems.append(f"BALANCE {name}: released at {cfg['tilt0_deg']:g} deg it falls (peak torque "
                            f"{row['tilt0']['peak_torque_Nm']} N m against {t_cap:.3f} available): bigger wheels or "
                            f"motors, a lower CG lever ({row['lever_mm']} mm), or a faster loop.")
        if not quick:                                        # the margins: full tier only (a minute or so)
            row["max_recoverable_tilt_deg"] = round(_bisect(ok_tilt, 0.0, 20.0, 7), 2)
        # push at the CG
        J0 = float(cfg["push_Ns"])
        pdirs = [(1.0, 0.0), (0.0, 1.0)] if P["kind"] == "point" else [(1.0,), (-1.0,)]

        def ok_push(J, pdirs_=pdirs):
            for dv in pdirs_:
                r = simulate(P, act, L, cfg, push=(J, dv if len(dv) == 2 else dv[0]), seconds=2.5, noise=False)
                if r["fell"] or r["final_tilt_deg"] > 2.0:
                    return False
            return True

        if not quick:
            row["max_push_Ns"] = round(_bisect(ok_push, 0.0, 0.5, 7), 4)
            took = row["max_push_Ns"] >= J0
        else:
            took = J0 <= 0 or ok_push(J0)
            row["push_ok"] = took
        if J0 > 0 and not took:
            problems.append(f"BALANCE {name}: a {J0:g} N s shove at the CG knocks it over"
                            + (f" (it takes {row['max_push_Ns']:g})" if "max_push_Ns" in row else "")
                            + ": more wheel torque or inertia.")
        # noisy steady balancing: heat and power
        rs = simulate(P, act, L, cfg, seconds=3.0 if quick else 6.0, noise=True, seed=1)
        rated = [ws[i]["spec"]["rated_Nm"] for i in act]
        row["steady"] = {"rms_torque_Nm": [round(v, 4) for v in rs["rms_torque_Nm"]], "rated_Nm": rated,
                         "avg_power_W": round(float(rs["avg_power_W"]), 2), "tilt_jitter_deg": round(rs["max_tilt_deg"], 3)}
        for i, v in enumerate(rs["rms_torque_Nm"]):
            if v > rated[i]:
                problems.append(f"BALANCE {name}: wheel {ws[act[i]]['name']} needs {v:.3f} N m RMS just to hold "
                                f"balance with the declared sensor noise, over its rated {rated[i]:g} (it overheats): "
                                f"a quieter attitude estimate or more wheel inertia.")
        # the believed-balance bias: a steady wheel speed
        b = math.radians(float(cfg["bias_deg"]))
        bvec = (b, 0.0) if P["kind"] == "point" else (b,)
        rb = simulate(P, act, L, cfg, seconds=6.0, noise=False, bias=bvec if len(bvec) == 2 else (bvec[0], 0.0))
        wmax = min(ws[i]["spec"]["w_max"] * float(cfg["v_bus"]) / ws[i]["spec"]["v_rated"] for i in act) * 60 / (2 * math.pi)
        row["bias"] = {"deg": cfg["bias_deg"], "wheel_rpm": [round(abs(v)) for v in rb["final_wheel_rpm"]],
                       "no_load_rpm_at_v_bus": round(wmax), "fell": rb["fell"]}
        if rb["fell"] or max(abs(v) for v in rb["final_wheel_rpm"]) > 0.6 * wmax:
            problems.append(f"BALANCE {name}: a {cfg['bias_deg']:g} deg error in the believed balance point spins a "
                            f"wheel up to {max(abs(v) for v in rb['final_wheel_rpm']):.0f} rpm (no-load {wmax:.0f} at "
                            f"{cfg['v_bus']:g} V){' and it falls' if rb['fell'] else ''}: calibrate the balance point "
                            f"(or adapt it online from the wheel speed) and add wheel inertia.")
        slip = max(row["tilt0"]["slip_ratio"], 0.0)
        if slip > float(cfg["mu"]):
            problems.append(f"BALANCE {name}: catching a {cfg['tilt0_deg']:g} deg tilt needs friction {slip:.2f} at "
                            f"the contact (mu {cfg['mu']:g}): it slips; soften the gains or rubber the contact.")
        if any(r["lift"] for r in r0s):
            notes.append(f"BALANCE {name}: the contact unloads for a moment while catching the tilt.")
        # gains for the firmware (SI: rad, rad/s, N m)
        row["K"] = [[round(float(v), 6) for v in r] for r in L["K"]]
        row["state"] = (["s1", "s2", "wx", "wy", "wz"] if P["kind"] == "point" else ["theta", "thetadot"]) + \
            [f"psidot_{ws[i]['name']}" for i in act] + \
            ([f"psi_{ws[i]['name']}" for i in act] if L["wheel_angle"] else []) + \
            [f"u_prev_{ws[i]['name']}" for _ in range(L["delay"]) for i in act]
        # jump-up: the wheel momentum a brake-driven jump onto this contact would need (from lying on the next face)
        if P["kind"] == "line":
            Je = float(P["edge"] @ P["J"] @ P["edge"])
            rise = P["lever"] - P["lever"] * math.cos(math.radians(45.0))    # face -> edge for a cube: CG climbs
            wj = math.sqrt(2 * P["m"] * G * rise / Je)
            Iw_sum = sum(ws[i]["Iw"] * abs(float(np.dot(ws[i]["axis"], P["edge"]))) for i in act)
            row["jump_up"] = {"body_rate_rad_s": round(wj, 2), "momentum_Nms": round(Je * wj, 4),
                              "wheel_rpm_needed": round(Je * wj / max(Iw_sum, 1e-12) * 60 / (2 * math.pi))}
        rows.append(row)
    return {"problems": problems, "notes": notes, "modes": rows}


# ---------------------------------------------------------------------------------------------------- rolling balance
# A two-wheeled self-balancer (an inverted pendulum on its wheels, Segway-style): the body pitches about the axle and
# the motors, between body and wheels, roll the wheels under it.
#
#     BALANCE = {"rolling": {"wheels": [["rim_l", "tire_l", "hub_l"], ["rim_r", "tire_r", "hub_r"]],  # one list a wheel
#                            "axis": [[0, 0, 35], [0, 1, 0]],     # the axle: a point (mm) and its direction
#                            "radius": 35.0,                     # mm (default: from the first wheel's parts)
#                            "body": [...],                      # default: every other part
#                            "motor": "n20" | {"stall_Nm", "stall_A", "noload_rpm", "v_rated"} | {"kt", "ohm", ...},
#                            "driver_A": 1.2},                   # per motor, at the wheel (a gearmotor's output)
#                "v_bus": 7.0, "loop_hz": 200, "delay_steps": 1, "angle_noise_deg", "gyro_noise_dps", "bias_deg",
#                "tilt0_deg": 15, "push_Ns": 0.05, "mu": 0.6, "q": {"pos_mm", "speed_mms", "angle_deg", ...}}
#
# Planar model (x along the floor, theta the body's pitch from upright), wheels rolling without slip; each wheel's
# motor its torque-speed line at v_bus and the current limit; IMU noise, the believed-balance bias, the loop delay.
# Not modelled: turning (both wheels move together), the floor's give, the gearbox's backlash and friction.

ROLL_DEFAULTS = {**DEFAULTS, "v_bus": 7.0, "loop_hz": 200.0, "bias_deg": 1.0, "tilt0_deg": 5.0, "push_Ns": 0.05,
                 "mu": 0.6}
Q_ROLL = {"pos_mm": 200.0, "speed_mms": 500.0, "angle_deg": 2.0, "rate_dps": 30.0, "torque_frac": 0.5}
FALLEN_DEG = 60.0


def _names(x):
    return [x] if isinstance(x, str) else [n for y in x for n in _names(y)]


def plant_rolling(tensors: Dict[str, tuple], roll: dict) -> dict:
    """body mass / CG height above the axle / pitch inertia and the wheels' mass and spin inertia, SI units"""
    p0 = np.asarray(roll["axis"][0], float) / 1000.0
    e = _unit(roll["axis"][1])
    wheel_names = _names(roll["wheels"])
    missing = [n for n in wheel_names if n not in tensors]
    if missing:
        raise ValueError(f"rolling wheels name parts that are not in parts: {missing}")
    body = [n for n in (_names(roll["body"]) if roll.get("body") else tensors) if n not in wheel_names]
    M = sum(tensors[n][0] for n in body) / 1000.0
    cg = sum(tensors[n][0] * np.asarray(tensors[n][1], float) for n in body) / (M * 1000.0) / 1000.0
    d = cg - p0
    d -= np.dot(d, e) * e
    up = np.array([0.0, 0, 1.0])
    l = float(np.dot(d, up))                                  # CG height above the axle
    fwd = _unit(np.cross(e, up))
    lean = math.degrees(math.atan2(float(np.dot(d, fwd)), max(l, 1e-9)))   # the CG off the vertical over the axle
    Ib = 0.0
    for n in body:
        g_, c, I = tensors[n]
        r = np.asarray(c, float) / 1000.0 - cg
        r -= np.dot(r, e) * e
        Ib += float(e @ (np.asarray(I, float) * 1e-9) @ e) + g_ / 1000.0 * float(np.dot(r, r))
    mw, Iw = 0.0, 0.0
    for n in wheel_names:
        g_, c, I = tensors[n]
        r = np.asarray(c, float) / 1000.0 - p0
        r -= np.dot(r, e) * e
        mw += g_ / 1000.0
        Iw += float(e @ (np.asarray(I, float) * 1e-9) @ e) + g_ / 1000.0 * float(np.dot(r, r))
    nw = len(roll["wheels"]) if not isinstance(roll["wheels"][0], str) else 1
    spec = motor_spec(roll.get("motor", "n20"))
    i_lim = min(spec["A_peak"], float(roll.get("driver_A", 1e9)))
    drive = {"name": "drive", "spec": {**spec, "kt": spec["kt"] * nw}, "i_lim": i_lim, "n": nw, "one": spec}
    return {"kind": "rolling", "m": M, "cg": cg, "lever": l, "lean_deg": lean, "Ib": Ib, "mw": mw, "Iw": Iw,
            "r": float(roll["radius"]) / 1000.0, "wheels": [drive]}


def _roll_mass(P, th):
    a11 = P["m"] + P["mw"] + P["Iw"] / P["r"] ** 2
    a12 = P["m"] * P["lever"]
    return np.array([[a11, a12 * math.cos(th)], [a12 * math.cos(th), P["Ib"] + P["m"] * P["lever"] ** 2]])


def _lin_rolling(P):
    """x = [x, xdot, theta, thetadot], u = the motors' total torque on the wheels (the body takes it back)"""
    Mi = np.linalg.inv(_roll_mass(P, 0.0))
    A = np.zeros((4, 4))
    B = np.zeros((4, 1))
    A[0, 1] = A[2, 3] = 1.0
    A[[1, 3], 2] = Mi @ [0.0, P["m"] * G * P["lever"]]
    B[[1, 3], 0] = Mi @ [1.0 / P["r"], -1.0]
    return A, B, {}


def simulate_rolling(P, L, cfg, tilt=0.0, push=None, seconds=3.0, noise=True, bias=0.0, seed=0) -> dict:
    """nonlinear run: released at ``tilt`` (rad), a horizontal ``push`` (N s, signed) at the CG at t = 0.2 s"""
    rng = np.random.default_rng(seed)
    m, l, r, mw = P["m"], P["lever"], P["r"], P["mw"]
    drv = P["wheels"][0]
    dt_c = L["dt"]
    sub = max(1, int(round(1000.0 * dt_c)))
    h = dt_c / sub
    K, d = L["K"], L["delay"]
    queue = [np.zeros(1) for _ in range(d)]
    an = math.radians(float(cfg["angle_noise_deg"])) if noise else 0.0
    gn = math.radians(float(cfg["gyro_noise_dps"])) if noise else 0.0
    v_bus = float(cfg["v_bus"])
    grip = 0.9 * float(cfg["mu"]) * (m + mw) * G * r
    s = np.array([0.0, 0.0, float(tilt), 0.0])
    out = {"fell": False, "max_tilt_deg": 0.0, "max_torque_Nm": 0.0, "max_motor_rpm": 0.0, "max_travel_mm": 0.0,
           "slip_ratio": 0.0, "lift": False, "energy_J": 0.0, "steps": 0, "sum_tau2": 0.0}

    def deriv(s, tau):
        x, xd, th, thd = s
        f = np.array([tau / r + m * l * math.sin(th) * thd * thd, m * G * l * math.sin(th) - tau])
        xdd, thdd = np.linalg.solve(_roll_mass(P, th), f)
        return np.array([xd, xdd, thd, thdd])

    for k in range(int(seconds / dt_c)):
        meas = s + np.array([0.0, 0.0, (rng.normal(0, an) if an else 0.0) + bias, rng.normal(0, gn) if gn else 0.0])
        xa = np.concatenate([meas] + queue[::-1]) if d else meas
        u = -K @ xa
        cmd = float(queue[0][0] if d else u[0])
        if d:
            queue = queue[1:] + [u]
        cmd = float(np.clip(cmd, -grip, grip))                # the firmware's limit: what the tyres can put down
        w_rel = s[1] / r - s[3]                               # motor (output) speed: wheel relative to the body
        tau = _torque_limit(drv, cmd, w_rel, v_bus)[0]
        for _ in range(sub):
            k1 = deriv(s, tau)
            k2 = deriv(s + 0.5 * h * k1, tau)
            k3 = deriv(s + 0.5 * h * k2, tau)
            k4 = deriv(s + h * k3, tau)
            s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        if push is not None and abs(k * dt_c - 0.2) < dt_c / 2:
            s[[1, 3]] += np.linalg.solve(_roll_mass(P, s[2]), [push, push * l * math.cos(s[2])])
        _, xdd, _, thdd = deriv(s, tau)
        th, thd = s[2], s[3]
        F = (m + mw) * xdd + m * l * (thdd * math.cos(th) - thd * thd * math.sin(th))     # floor's push on the tyres
        N = (m + mw) * G - m * l * (thdd * math.sin(th) + thd * thd * math.cos(th))
        if N <= 0:
            out["lift"] = True
        else:
            out["slip_ratio"] = max(out["slip_ratio"], abs(F) / N)
        out["max_tilt_deg"] = max(out["max_tilt_deg"], abs(math.degrees(th)))
        out["max_torque_Nm"] = max(out["max_torque_Nm"], abs(tau) / drv["n"])
        out["max_motor_rpm"] = max(out["max_motor_rpm"], abs(w_rel) * 60 / (2 * math.pi))
        out["max_travel_mm"] = max(out["max_travel_mm"], abs(s[0]) * 1000)
        out["sum_tau2"] += (tau / drv["n"]) ** 2
        i = abs(tau) / drv["spec"]["kt"]                       # per motor
        out["energy_J"] += dt_c * (drv["n"] * i * i * drv["spec"]["ohm"] + max(0.0, tau * w_rel))
        out["steps"] += 1
        if abs(math.degrees(th)) > FALLEN_DEG:
            out["fell"] = True
            break
    n = max(out.pop("steps"), 1)
    out["final_tilt_deg"] = abs(math.degrees(s[2]))
    out["rms_torque_Nm"] = math.sqrt(out.pop("sum_tau2") / n)
    out["avg_power_W"] = out.pop("energy_J") / (n * dt_c)
    return out


def rolling_report(tensors: Dict[str, tuple], decl: dict, quick: bool = True) -> dict:
    problems, notes = [], []
    cfg = {**ROLL_DEFAULTS, **{k: v for k, v in decl.items() if k != "rolling"}}
    try:
        P = plant_rolling(tensors, decl["rolling"])
    except Exception as e:
        return {"problems": [f"BALANCE: could not build the rolling model: {e}"], "notes": [], "modes": []}
    if P["lever"] <= 0:
        return {"problems": [], "notes": ["BALANCE rolling: the body's CG is below the axle: it hangs, nothing to balance."],
                "modes": []}
    L = lqr(P, [0], cfg)
    drv = P["wheels"][0]
    one = drv["one"]
    row = {"mode": "rolling", "kind": "rolling", "mass_kg": round(P["m"] + P["mw"], 3), "body_kg": round(P["m"], 3),
           "cg_above_axle_mm": round(P["lever"] * 1000, 1), "cg_lean_deg": round(P["lean_deg"], 2),
           "body_pitch_inertia_gcm2": round(P["Ib"] * 1e7, 1), "wheel_radius_mm": round(P["r"] * 1000, 1),
           "motors": drv["n"], "fall_time_const_ms": round(1000.0 / max(1e-9, L["open_loop_unstable_pole_hz"] * 2 * math.pi), 1),
           "closed_loop_max_abs_eig": round(L["closed_loop_max_abs_eig"], 4)}
    if L["closed_loop_max_abs_eig"] >= 1.0:
        problems.append(f"BALANCE rolling: the LQR cannot stabilise it at {cfg['loop_hz']:g} Hz with "
                        f"{cfg['delay_steps']} sample(s) of delay: run the loop faster.")
    tilt0 = math.radians(float(cfg["tilt0_deg"]))
    t_cap = one["kt"] * drv["i_lim"]                          # per motor, at rest
    # per motor, to stop the body's fall at tilt0 (theta'' = 0) with the wheels free to accelerate under it: the
    # static holding torque less what the wheels' push at the axle does (1 + m l / (r a11))
    a11 = _roll_mass(P, 0.0)[0, 0]
    gain = 1.0 + P["m"] * P["lever"] * math.cos(tilt0) / (P["r"] * a11)
    t_need = P["m"] * G * P["lever"] * math.sin(tilt0) / gain / drv["n"]
    row["torque_needed_at_tilt0_Nm"] = round(float(t_need), 4)
    row["torque_available_Nm"] = round(t_cap, 4)
    row["stall_margin"] = round(float(t_cap / max(t_need, 1e-12)), 2)
    row["grip_torque_Nm"] = round(float(cfg["mu"]) * (P["m"] + P["mw"]) * G * P["r"] / drv["n"], 4)
    r0s = [simulate_rolling(P, L, cfg, tilt=sg * tilt0, noise=True, seed=i) for i, sg in enumerate((1, -1))]
    fell = any(x["fell"] or x["final_tilt_deg"] > 2.0 for x in r0s)
    row["tilt0"] = {"deg": cfg["tilt0_deg"], "fell": fell, "peak_torque_Nm": round(max(x["max_torque_Nm"] for x in r0s), 4),
                    "peak_motor_rpm": round(max(x["max_motor_rpm"] for x in r0s)),
                    "travel_mm": round(max(x["max_travel_mm"] for x in r0s)),
                    "slip_ratio": round(float(max(x["slip_ratio"] for x in r0s)), 3)}
    w0 = one["w_max"] * float(cfg["v_bus"]) / one["v_rated"] * 60 / (2 * math.pi)
    row["no_load_rpm_at_v_bus"] = round(w0)
    if fell:
        why = (f"the motors' {t_cap:.3f} N m each cannot hold it ({t_need:.3f} needed at {cfg['tilt0_deg']:g} deg)"
               if t_need > t_cap else
               f"the tyres grip only {row['grip_torque_Nm']:.3f} N m a wheel at mu {cfg['mu']:g}"
               if t_need > row["grip_torque_Nm"] else
               f"the wheels must run {row['tilt0']['peak_motor_rpm']} rpm to get under it (no-load {w0:.0f} at "
               f"{cfg['v_bus']:g} V)" if row["tilt0"]["peak_motor_rpm"] > 0.8 * w0 else
               f"peak torque {row['tilt0']['peak_torque_Nm']} of {t_cap:.3f} N m")
        problems.append(f"BALANCE rolling: released at {cfg['tilt0_deg']:g} deg it falls ({why}): a stronger or "
                        f"lower-geared motor, bigger wheels for speed, or a lower CG ({row['cg_above_axle_mm']} mm above "
                        f"the axle) with less mass up high.")

    elif row["tilt0"]["peak_motor_rpm"] > 0.8 * w0:
        notes.append(f"BALANCE rolling: catching {cfg['tilt0_deg']:g} deg runs the motors to "
                     f"{row['tilt0']['peak_motor_rpm']} rpm of {w0:.0f} no-load: little speed left to drive with.")

    def ok_tilt(deg):
        return all(not (x["fell"] or x["final_tilt_deg"] > 2.0) for x in
                   (simulate_rolling(P, L, cfg, tilt=sg * math.radians(deg), seconds=3.0, noise=False) for sg in (1, -1)))

    def ok_push(J):
        return all(not (x["fell"] or x["final_tilt_deg"] > 2.0) for x in
                   (simulate_rolling(P, L, cfg, push=sg * J, seconds=3.0, noise=False) for sg in (1, -1)))

    J0 = float(cfg["push_Ns"])
    if not quick:
        row["max_recoverable_tilt_deg"] = round(_bisect(ok_tilt, 0.0, 45.0, 7), 1)
        row["max_push_Ns"] = round(_bisect(ok_push, 0.0, 2.0, 7), 3)
        took = row["max_push_Ns"] >= J0
    else:
        took = J0 <= 0 or ok_push(J0)
        row["push_ok"] = took
    if J0 > 0 and not took:
        problems.append(f"BALANCE rolling: a {J0:g} N s shove at the CG knocks it over"
                        + (f" (it takes {row['max_push_Ns']:g})" if "max_push_Ns" in row else "")
                        + ": more motor torque or speed (gear ratio), or a lower CG.")
    rs = simulate_rolling(P, L, cfg, seconds=3.0 if quick else 6.0, noise=True, bias=math.radians(float(cfg["bias_deg"])), seed=2)
    row["steady"] = {"rms_torque_Nm": round(rs["rms_torque_Nm"], 4), "rated_Nm": round(one["rated_Nm"], 4),
                     "avg_power_W": round(float(rs["avg_power_W"]), 2), "travel_mm": round(rs["max_travel_mm"]),
                     "fell": rs["fell"]}
    if rs["fell"]:
        problems.append(f"BALANCE rolling: with a {cfg['bias_deg']:g} deg error in the believed balance point and "
                        f"the declared sensor noise it falls: calibrate the balance point.")
    elif rs["rms_torque_Nm"] > one["rated_Nm"]:
        problems.append(f"BALANCE rolling: each motor needs {rs['rms_torque_Nm']:.3f} N m RMS just to stand, over its "
                        f"rated {one['rated_Nm']:.3f} (it overheats): a quieter attitude estimate or a stronger motor.")
    if row["tilt0"]["slip_ratio"] > float(cfg["mu"]):
        problems.append(f"BALANCE rolling: catching a {cfg['tilt0_deg']:g} deg tilt needs tyre friction "
                        f"{row['tilt0']['slip_ratio']:.2f} (mu {cfg['mu']:g}): the wheels spin; rubber tyres or "
                        f"softer gains.")
    if any(x["lift"] for x in r0s):
        notes.append("BALANCE rolling: the wheels unload for a moment while catching the tilt.")
    if abs(P["lean_deg"]) > 1.0:
        notes.append(f"BALANCE rolling: the CG sits {P['lean_deg']:.1f} deg off the vertical over the axle: it stands "
                     f"leaning that much (set the balance point in the firmware).")
    row["K"] = [[round(float(v), 4) for v in L["K"][0]]]
    row["state"] = ["x_m", "xdot_mps", "theta_rad", "thetadot_rps"] + ["u_prev"] * L["delay"]
    return {"problems": problems, "notes": notes, "modes": [row]}
