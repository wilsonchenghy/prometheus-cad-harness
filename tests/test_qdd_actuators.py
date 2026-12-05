"""The quasi-direct-drive actuators in pcad (QDD: CubeMars AK, Unitree GO, MyActuator RMD, Steadywin GIM): each
draws valid and fast, to its datasheet envelope, with its bolt circles where the drawing puts them and its colours
on the solids; its ratings size a joint through the ACTUATORS check; the SolidCraft catalogue lists each by code."""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "occ_services"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
bd = pytest.importorskip("build123d")
import pcad  # noqa: E402

DRAWN = [c for c in pcad.QDD if c != "AK60-6"]           # (the AK60-6 keeps its own, STEP-measured drawing)


def _inside(shape, x, y, z):
    return any(s.is_inside((x, y, z), tolerance=1e-3) for s in shape.solids())


@pytest.mark.parametrize("code", list(pcad.QDD))
def test_every_qdd_actuator_builds_valid_fast_in_its_colours(code):
    spec = pcad.QDD[code]
    for k in ("stall_Nm", "rated_Nm", "speed_dps", "mass_g", "v_rated", "A_rated", "A_peak", "ratio"):
        assert spec[k] > 0, (code, k)
    assert spec["stall_Nm"] > spec["rated_Nm"]
    t = time.time()
    a = pcad.qdd_actuator(spec)
    assert time.time() - t < 1.0, code
    assert a.is_valid and abs(a.bounding_box().max.Z) < 1e-6
    kids = list(getattr(a, "children", ()))
    if code in DRAWN:                                       # the datasheet envelope, flange face at z = 0, a solid
        assert kids and all(k.is_valid for k in kids) and all(getattr(k, "color", None) is not None for k in kids), code
        b = pcad.qdd_actuator(spec)                         # per colour; the cached copy: fresh wrappers, colours kept
        assert list(b.children)[0] is not kids[0] and list(b.children)[0].color is not None
        bb = a.bounding_box()
        assert abs(bb.max.X - bb.min.X - spec["od"]) < 0.05 and abs(bb.max.Z) < 1e-6, (code, bb)
        lead_h = spec["lead"][4] if spec.get("lead", ("",))[0] == "rear" else 0.0
        assert abs(bb.min.Z + spec["length"] + lead_h) < 0.05, (code, bb.min.Z)
        body = pcad.qdd_actuator(spec, lead=False)
        assert abs(body.bounding_box().min.Z + spec["length"]) < 1e-6


@pytest.mark.parametrize("code", DRAWN)
def test_qdd_holes_sit_on_the_drawing_bolt_circles(code):
    spec = pcad.QDD[code]
    a = pcad.qdd_actuator(spec, lead=False)
    housing, flange = list(a.children)[:2]
    out = pcad.qdd_holes(spec, "output")
    assert len(out) == spec["out_n"]
    for x, y in out:
        assert abs((x * x + y * y) ** 0.5 - spec["out_pcd"] / 2) < 1e-9
        assert not _inside(flange, x, y, -spec["out_depth"] / 2), (code, "output hole not cut", x, y)
    top = pcad.qdd_mount_face(spec, "front")                # the face a bracket sits on
    mount = pcad.qdd_holes(spec, "housing")
    assert len(mount) == spec["housing_n"]
    depths = spec["housing_depth"] if isinstance(spec["housing_depth"], (tuple, list)) else (spec["housing_depth"],) * 2
    import math
    for x, y in mount:
        assert abs((x * x + y * y) ** 0.5 - spec["housing_pcd"] / 2) < 1e-9
        assert not _inside(housing, x, y, top - depths[0] / 2), (code, "front mounting hole not cut", x, y)
        ang = 180.0 / spec["housing_n"]                     # between the holes the face is solid
        xm, ym = (x * math.cos(math.radians(ang)) - y * math.sin(math.radians(ang)),
                  x * math.sin(math.radians(ang)) + y * math.cos(math.radians(ang)))
        assert _inside(housing, xm, ym, top - depths[0] / 2), (code, "housing face missing between holes")
    rear = pcad.qdd_holes(spec, "rear")                     # the rear face's circle (its own where it differs)
    rpcd, rn = (spec["housing_rear"][:2] if spec.get("housing_rear") else (spec["housing_pcd"], spec["housing_n"]))
    rdepth = spec["housing_rear"][4] if spec.get("housing_rear") else depths[1]
    assert len(rear) == rn
    for x, y in rear:
        assert abs((x * x + y * y) ** 0.5 - rpcd / 2) < 1e-9
        z = pcad.qdd_mount_face(spec, "rear") + rdepth / 2
        assert not _inside(housing, x, y, z), (code, "rear hole not cut", x, y)
        assert _inside(housing, x, y, z + rdepth / 2 + 1.0), (code, "rear hole has no bottom")
    if spec.get("bore", (0,))[0]:
        d, depth = spec["bore"]
        assert not _inside(flange, 0.0, 0.0, -depth / 2) and not _inside(housing, 0.0, 0.0, -depth / 2)


def test_qdd_table_is_what_the_designer_reads():
    """every actuator the docs table lists is in QDD by the maker's code, with its builder, and the AK60 is the one
    drawn before (same numbers, same function)"""
    assert pcad.QDD["AK60-6"] is pcad.AK60_6 and abs(pcad.qdd_actuator(pcad.AK60_6).bounding_box().max.Z) < 1e-9
    for code, fn in (("AK70-10", pcad.ak70_10), ("AK80-9", pcad.ak80_9), ("AK10-9", pcad.ak10_9),
                     ("GO-M8010-6", pcad.go_m8010_6), ("RMD-X8", pcad.rmd_x8), ("RMD-X6", pcad.rmd_x6),
                     ("GIM8108-8", pcad.gim8108_8)):
        assert fn().label == f"qdd:{code}" and pcad.QDD[code]["code"] == code
    # a torque order a builder would expect: the AK10-9 out-pulls the AK80-9, the X6 is the small one
    assert pcad.AK10_9["stall_Nm"] > pcad.AK80_9["stall_Nm"] > pcad.AK60_6["stall_Nm"]
    assert pcad.RMD_X8["stall_Nm"] > pcad.RMD_X6["stall_Nm"]


def test_a_joint_sized_with_a_qdd_actuator_through_the_actuator_check():
    """a knee driven straight by an AK70-10 (ratio 1): 10 N m of load with safety 2 passes on its 24.8 N m peak, and
    the same knee on an AK60-6 (9 N m peak) is flagged; the speeds are the no-load figures"""
    from kinematics import actuator_check
    es = [{"param": "KNEE", "value": v, "outputs": {"knee_motor": v}} for v in (-60, 0, 60)]
    big = {"KNEE": {"output": "knee_motor", "model": "AK70-10", "stall_Nm": pcad.AK70_10["stall_Nm"],
                    "speed_dps": pcad.AK70_10["speed_dps"], "load_Nm": 10.0, "rate_dps": 600, "efficiency": 1.0}}
    r = actuator_check(es, big)[0]
    assert "problems" not in r and abs(r["margin"] - 2.48) < 0.01 and r["speed"] == 2880.0
    small = actuator_check(es, {"KNEE": {**big["KNEE"], "model": "AK60-6", "stall_Nm": pcad.AK60_6["stall_Nm"],
                                         "speed_dps": pcad.AK60_6["speed_dps"]}})[0]
    assert len(small["problems"]) == 1 and "margin" in small["problems"][0]


def test_qdd_actuators_are_in_the_solidcraft_catalogue_by_code():
    from cad_bench import sc_library
    cat = sc_library.catalogue()
    for code in pcad.QDD:
        key = code.lower().replace("-", "_")
        assert key in cat, code
        groups = sc_library._groups(cat[key][1](), cat[key][2])
        assert len(groups) >= (2 if code in DRAWN else 1) and all(c.startswith("#") for _, c in groups), code
