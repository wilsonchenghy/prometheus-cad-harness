"""Tendon drive check (occ_services/tendons.py) on a planar two-joint finger: moment arms from the routes, force
closure (n joints need n + 1 tendons routed to oppose), torque per direction against the motors' pull, coupling."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))
pytest.importorskip("scipy")


def _rot(p, c, deg):
    a = math.radians(deg)
    x, y = p[0] - c[0], p[1] - c[1]
    return [c[0] + x * math.cos(a) - y * math.sin(a), c[1] + x * math.sin(a) + y * math.cos(a), p[2]]


def _finger(tendons):
    """joints A at (0, 0) and B at (0, -40), both about +Z (positive turns the finger toward +x); the finger hangs
    along -y. A tendon is (side, joints crossed, offset at A[, offset at B]): side +1 runs on the +x side, so pulling
    it turns the joints positive and its moment arm dL/dq is -offset."""
    def routes(pose):
        out = {}
        for name, t in tendons.items():
            side, n, ra = t[:3]
            rb = t[3] if len(t) > 3 else ra
            pts = [[side * ra, 60.0, 0.0], [side * ra, 10.0, 0.0]]
            pts.append(_rot([side * ra, -10.0, 0.0], (0, 0), pose["A"]))      # on link 1 just past joint A
            if n == 2:
                pts.append(_rot([side * rb, -30.0, 0.0], (0, 0), pose["A"]))  # link 1 before B
                p = _rot([side * rb, -50.0, 0.0], (0, -40), pose["B"])        # link 2 past B
                pts.append(_rot(p, (0, 0), pose["A"]))
            out[name] = pts
        return out
    return routes


TEND = {"spool_r": 4.0, "ratio": 4.0, "eff": 0.9, "rated_Nm": 0.08, "peak_Nm": 0.28, "speed_rpm": 2000}


def test_moment_arms_match_the_offsets():
    from tendons import moment_arms
    R = moment_arms(_finger({"f": (1, 2, 5.0), "e": (-1, 2, 8.0)}), {"A": 0.0, "B": 0.0}, ["f", "e"], ["A", "B"])
    assert R[0, 0] == pytest.approx(-5.0, abs=0.05) and R[0, 1] == pytest.approx(-5.0, abs=0.05)
    assert R[1, 0] == pytest.approx(8.0, abs=0.05) and R[1, 1] == pytest.approx(8.0, abs=0.05)


def test_n_plus_one_tendons_control_two_joints_and_two_do_not():
    from tendons import control_report as tendon_report
    dofs = {"A": {"range": [-10, 10]}, "B": {"range": [-10, 10]}}
    two = {"routes": _finger({"f": (1, 2, 5.0), "e": (-1, 2, 8.0)}), "dofs": dofs,
           "tendons": {"f": TEND, "e": TEND}}
    r = tendon_report(two, {})
    assert any("do not control every joint" in p for p in r["problems"])
    # equal arms at both joints leave the set short: f1 cannot be balanced (degenerate)
    flat = dict(two, routes=_finger({"f1": (1, 1, 5.0), "f2": (1, 2, 4.0), "e": (-1, 2, 8.0)}),
                tendons={"f1": TEND, "f2": TEND, "e": TEND})
    assert any("do not control" in p for p in tendon_report(flat, {})["problems"])
    # flexor on link 1 only, a flexor to link 2 and an extensor whose arm is much smaller at B: 3 tendons, 2 joints
    three = dict(two, routes=_finger({"f1": (1, 1, 5.0), "f2": (1, 2, 4.0), "e": (-1, 2, 8.0, 3.0)}),
                 tendons={"f1": TEND, "f2": TEND, "e": TEND})
    r = tendon_report(three, {})
    assert not any("do not control" in p for p in r["problems"]), r["problems"]
    assert all(v > 0 for v in r["internal_tension_ratio"].values())


def test_torque_capacity_against_the_requirement():
    from tendons import control_report as tendon_report
    pull_cont = 0.08 * 4 * 0.9 / 0.004                          # 72 N continuous per tendon
    spec = {"routes": _finger({"f": (1, 1, 5.0), "e": (-1, 1, 5.0)}), "dofs": {"A": {"range": [0, 0], "torque_Nmm": 300}},
            "tendons": {"f": TEND, "e": TEND}, "samples": 1, "min_N": 2.0}
    r = tendon_report(spec, {"A": 0.0, "B": 0.0})
    c = r["joints"]["A"]["+"]["continuous_Nmm"]
    assert c == pytest.approx((pull_cont - 2.0) * 5.0, rel=0.02)
    assert not r["problems"]
    spec["dofs"]["A"]["torque_Nmm"] = 2000                      # beyond even the peak pull x 5 mm
    r = tendon_report(spec, {"A": 0.0, "B": 0.0})
    assert any("cannot give A 2000" in p for p in r["problems"])


def test_passive_joint_coupling_is_measured():
    from tendons import control_report as tendon_report

    def routes(pose):                                           # a wrist W about z at (0, 30): tendon 3 mm off its axis
        base = _finger({"f": (1, 1, 5.0), "e": (-1, 1, 5.0)})(pose)
        out = {}
        for n, pts in base.items():
            pts = [pts[0]] + [_rot(p, (pts[0][0] * 0 + (3.0 if n == "f" else -3.0), 30.0), pose.get("W", 0.0))
                              for p in pts[1:]]
            out[n] = pts
        return out
    spec = {"routes": routes, "dofs": {"A": {"range": [0, 0]}}, "passive": {"W": {"range": [-30, 30]}},
            "tendons": {"f": TEND, "e": TEND}, "samples": 1}
    r = tendon_report(spec, {})
    assert r["coupling_mm"]["W"]["f"] > 1.0
    assert any("W changes the length" in p for p in r["problems"])
    spec["passive"]["W"]["compensated"] = True
    assert not any("W changes" in p for p in tendon_report(spec, {})["problems"])
