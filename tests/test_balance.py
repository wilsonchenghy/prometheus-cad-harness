"""Reaction-wheel balance (occ_services/balance.py, BALANCE) and the harness changes made with the Pioneer Cube:
a synthetic cube from point masses (no CAD) balances on its corner and edge with GL30-class wheels, fails with a
motor too weak to hold it, a balance-point error ends as a wheel angle (not a speed); flywheels are not road wheels;
on-PCB signal wires need no route; continuous joints export as torque motors; letter-only schematic references."""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))


def _box_tensor(g, c, size):
    """a solid box of g grams at c (mm), size (mm): (g, cg, inertia g mm2)"""
    a, b, h = size
    I = g / 12.0 * np.diag([b * b + h * h, a * a + h * h, a * a + b * b])
    return (g, np.asarray(c, float), I)


def _ring_tensor(g, c, axis, r_out, r_in, t):
    """a flat ring of g grams on ``axis`` (0, 1, 2) at c"""
    Ia = 0.5 * g * (r_out ** 2 + r_in ** 2)
    It = 0.25 * g * (r_out ** 2 + r_in ** 2) + g * t * t / 12.0
    d = [It, It, It]
    d[axis] = Ia
    return (g, np.asarray(c, float), np.diag(d))


def _cube(stall_scale=1.0):
    tensors = {"frame": _box_tensor(600.0, (0, 0, 0), (140, 140, 140))}
    wheels = []
    for k, ax in enumerate("xyz"):
        c = [0.0, 0.0, 0.0]
        c[k] = 59.0
        tensors[f"wheel_{ax}"] = _ring_tensor(170.0, c, k, 55.0, 30.0, 3.0)
        d = [0, 0, 0]
        d[k] = 1
        m = {"kt": 0.038 * stall_scale, "ohm": 1.53, "noload_rpm": 3060.0, "v_rated": 12.0, "A_peak": 7.4,
             "A_rated": 2.13, "rated_Nm": 0.08}
        wheels.append({"name": ax, "part": [f"wheel_{ax}"], "axis": [[0, 0, 0], d], "motor": m, "driver_A": 8.0})
    c = 69.0
    decl = {"wheels": wheels,
            "contacts": {"corner": {"points": [[-c, -c, -c]], "radius": 6.0},
                         "edge x": {"points": [[-c, -c, -c], [c, -c, -c]], "radius": 6.0}}}
    return tensors, decl


def test_cube_balances_on_corner_and_edge():
    from balance import report
    t, decl = _cube()
    r = report(t, decl)
    assert r["problems"] == [], r["problems"]
    modes = {m["mode"]: m for m in r["modes"]}
    assert modes["corner"]["wheels"] == ["x", "y", "z"] and modes["edge x"]["wheels"] == ["x"]
    assert not modes["corner"]["tilt0"]["fell"] and modes["corner"]["push_ok"]
    # the wheel-angle (integral) states: a 0.5 deg balance-point error ends as an angle, the wheels come to rest
    assert max(modes["corner"]["bias"]["wheel_rpm"]) < 100
    assert len(modes["corner"]["K"][0]) == 5 + 3 + 3 + 3          # s(2) w(3) wheel speeds, angles, the delayed inputs


def test_weak_motor_falls():
    from balance import report
    t, decl = _cube(stall_scale=0.04)                               # ~0.01 N m: cannot hold a 2 deg tilt
    r = report(t, decl)
    assert any("falls" in p for p in r["problems"]), r["problems"]


def test_flywheels_and_wheel_fasteners_are_not_road_wheels():
    from function_check import _roles
    roles = _roles([("wheel_x", None), ("screw_wheel_x_1", None), ("insert_wheel_x_1", None), ("flywheel_a", None),
                    ("wheel_rl", None)], {"wheel_x": "flywheel"})
    assert roles == {"wheel_x": "flywheel", "flywheel_a": "flywheel", "wheel_rl": "wheel"}


def test_on_pcb_signal_needs_no_route():
    from electrical import UNROUTED_MM
    assert UNROUTED_MM == 40.0
    import inspect
    import electrical
    assert 'not w.get("pcb")' in inspect.getsource(electrical)


def test_continuous_joint_is_a_torque_motor():
    from cad_bench.export_mjcf import _continuous, _wheel_torque
    ns = {"BALANCE": {"wheels": [{"part": ["rotor_x", "wheel_x"], "motor": "gl30", "driver_A": 8.0}]}}
    j = {"part": "rotor_x", "carry": ["wheel_x"], "range": [0, 360]}
    assert _continuous(j, ns) and _continuous({"part": "a", "range": [0, 360]}, {})
    assert not _continuous({"part": "a", "range": [-90, 90]}, {})
    assert abs(_wheel_torque(j, ns, {}) - 0.038 * 7.4) < 1e-6


def test_button_head_and_insert():
    from pcad import button_head_screw, heat_set_insert, INSERTS
    s = button_head_screw("M3", 6)
    bb = s.bounding_box()
    assert abs(bb.min.Z + 6.0) < 1e-6 and abs(bb.max.Z - 1.65) < 1e-6 and abs(bb.max.X - 2.85) < 1e-6
    i = heat_set_insert("M3", 4.0)
    assert abs(i.bounding_box().max.X - INSERTS["M3"][0] / 2) < 1e-6 and abs(i.bounding_box().min.Z + 4.0) < 1e-6


def _two_wheeler(motor="n20", z_cg=105.0):
    """a 180 g body on two 35 mm wheels (N20-class gearmotors), its CG z_cg mm up (70 above the axle by default)"""
    t = {"body": _box_tensor(180.0, (0, 0, z_cg), (60, 100, 160)),
         "wheel_l": _ring_tensor(15.0, (0, 60, 35), 1, 35.0, 25.0, 20.0),
         "wheel_r": _ring_tensor(15.0, (0, -60, 35), 1, 35.0, 25.0, 20.0)}
    return t, {"rolling": {"wheels": [["wheel_l"], ["wheel_r"]], "axis": [[0, 0, 35], [0, 1, 0]], "radius": 35.0,
                           "motor": motor}, "tilt0_deg": 15}


def test_two_wheeler_catches_15_deg():
    from balance import report
    r = report(*_two_wheeler())
    assert r["problems"] == [], r["problems"]
    m = r["modes"][0]
    assert m["kind"] == "rolling" and abs(m["cg_above_axle_mm"] - 70.0) < 0.1 and not m["tilt0"]["fell"]
    assert m["stall_margin"] > 3 and m["push_ok"] and m["tilt0"]["slip_ratio"] <= 0.6
    assert len(m["K"][0]) == 4 + 1                                      # x, x', pitch, pitch', the delayed torque


def test_two_wheeler_too_weak_falls():
    from balance import report
    weak = {"stall_Nm": 0.003, "stall_A": 0.5, "noload_rpm": 300, "v_rated": 6.0}
    r = report(*_two_wheeler(motor=weak))
    assert any("released at 15 deg it falls" in p and "cannot hold it" in p for p in r["problems"]), r["problems"]
