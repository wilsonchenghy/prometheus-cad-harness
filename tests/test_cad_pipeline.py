import math
"""
Tests for the build123d v2 pipeline: helper library, parameter editing, the
deterministic checks, and both generation loops driven by a scripted fake LLM
(no API key or network needed).

    cd Backend && python -m pytest tests -q
"""
import asyncio
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

BACKEND = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BACKEND))
sys.path.insert(0, str(BACKEND / "occ_services"))

pytest.importorskip("build123d")

from occ_services import studio  # noqa: E402


DISCONNECTED = '''```python
from build123d import *
L = 40.0
a = Box(L, 20, 5)
b = Pos(0, 0, 20) * Box(10, 10, 5)
result = a + b
SPEC = {"size": [40, 20, 25]}
```'''

FIXED = '''```python
from build123d import *
L = 40.0
a = Box(L, 20, 5, align=(Align.CENTER, Align.CENTER, Align.MIN))
post = Box(10, 10, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
result = a + post
SPEC = {"size": [L, 20, 20], "solids": 1}
```'''


class FakeMessages:
    def __init__(self, replies):
        self.replies = list(replies)
        self.calls = []

    async def create(self, **kw):
        self.calls.append(kw)
        text = self.replies.pop(0) if self.replies else '{"pass": true, "issues": []}'
        return SimpleNamespace(content=[SimpleNamespace(type="text", text=text)])


class FakeClient:
    def __init__(self, replies):
        self.messages = FakeMessages(replies)


# ---------------------------------------------------------------- params

def test_extract_and_apply_params():
    code = "from build123d import *\nL, W, H = 10, 20.5, 3  # plate\nHOLE_D = 5.5\nresult = Box(L, W, H)\n"
    ps = {p["name"]: p["value"] for p in studio.extract_params(code)}
    assert ps == {"L": 10.0, "W": 20.5, "H": 3.0, "HOLE_D": 5.5}
    new = studio.apply_params(code, {"W": 30, "HOLE_D": 6.6})
    assert "L, W, H = 10, 30.0, 3  # plate" in new
    assert "HOLE_D = 6.6" in new
    with pytest.raises(ValueError):
        studio.apply_params(code, {"L": float("nan")})


def test_assumptions_parsing():
    spec = "Features:\n- plate 10x10\n\nAssumptions:\n- thickness 3 mm (not stated)\n- holes are through\n"
    assert studio.extract_assumptions(spec) == ["thickness 3 mm (not stated)", "holes are through"]


# ---------------------------------------------------------------- checks

def test_check_feedback_flags_disconnected_and_interference():
    res = {"model_solid_count": 2, "parts": [], "spec_report": {"failures": []}}
    assert any("separate solids" in p for p in studio.check_feedback(res))
    res = {"model_solid_count": 2, "parts": [{}, {}],
           "interference": [{"a": "gear", "b": "pinion", "volume": 5.0, "fraction": 0.03}]}
    probs = studio.check_feedback(res)
    assert len(probs) == 1 and "intersect" in probs[0]


def test_build_reports_measurements(tmp_path):
    res = asyncio.run(studio.build(FIXED.split("```python\n")[1].split("```")[0], tmp_path))
    assert res["ok"] and res["model_solid_count"] == 1
    assert res["spec_report"]["passed"]
    assert abs(res["model_volume"] - (40 * 20 * 5 + 10 * 10 * 15)) < 1e-3
    assert (tmp_path / "model.stl").exists() and (tmp_path / "model.step").exists()


# ---------------------------------------------------------------- pipelines

def _events(chunks):
    return [json.loads(c[len("data: "):]) for c in chunks if c.startswith("data: ")]


def test_studio_stream_repairs_disconnected_model(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    fake = FakeClient([DISCONNECTED, FIXED])
    monkeypatch.setattr(studio, "_client", lambda: fake)

    async def run():
        return [c async for c in studio.generate_stream("a 40x20x5 plate with a 10x10 post 20 mm tall", critique=False)]

    evs = _events(asyncio.run(run()))
    kinds = [e["type"] for e in evs]
    assert "error" not in kinds, evs
    final = evs[-1]
    assert final["type"] == "result"
    assert final["measure"]["solids"] == 1
    assert [p["name"] for p in final["params"]] == ["L"]
    # second call carried the measured problem back to the model
    feedback = fake.messages.calls[1]["messages"][-1]["content"]
    assert "separate solids" in feedback or "solid count" in feedback or "SPEC mismatch" in feedback


# ---------------------------------------------------------------- helpers

@pytest.mark.parametrize("name", ["spur_gear", "hex_nut", "revolve_profile", "hollow_box", "ball_bearing"])
def test_pcad_helpers_build_valid_solids(name):
    import pcad
    make = {
        "spur_gear": lambda: pcad.spur_gear(2, 20, 8, bore=6),
        "hex_nut": lambda: pcad.hex_nut("M6"),
        "revolve_profile": lambda: pcad.revolve_profile([(0, 0), (10, 0), (10, 5), (4, 5), (4, 20), (0, 20)]),
        "hollow_box": lambda: pcad.hollow_box(50, 30, 20, 2, corner_radius=3),
        "ball_bearing": lambda: pcad.ball_bearing("608"),
    }[name]
    part = make()
    assert part.is_valid
    assert len(part.solids()) == 1


def test_spur_gear_dimensions():
    import pcad
    g = pcad.spur_gear(2, 24, 10)
    bb = g.bounding_box()
    assert abs(bb.size.X - 2 * (24 + 2)) < 0.1      # outside diameter m(z+2)
    assert abs(bb.size.Z - 10) < 1e-6


def test_variants_stream_builds_each_interpretation(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    reply = ("### Interpretation 1: post on top\nspec one\n" + FIXED +
             "\n### Interpretation 2: post beside the plate\nspec two\n```python\nfrom build123d import *\n"
             "result = Box(40, 20, 5) + Pos(25, 0, 0) * Box(10, 10, 5)\nSPEC = {\"size\": [50, 20, 5], \"solids\": 1}\n```\n")
    fake = FakeClient([reply])
    monkeypatch.setattr(studio, "_client", lambda: fake)

    async def run():
        return [c async for c in studio.variants_stream("a plate with a post", n=3)]

    evs = _events(asyncio.run(run()))
    final = evs[-1]
    assert final["type"] == "variants", evs
    titles = [v["title"] for v in final["variants"]]
    assert titles == ["post on top", "post beside the plate"]
    assert all(v["measure"]["solids"] == 1 for v in final["variants"])


def test_edit_stream_applies_change_and_keeps_job(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    base = FIXED.split("```python\n")[1].split("```")[0]
    asyncio.run(studio.rebuild("job-edit", base, prompt="plate with post"))
    edited = FIXED.replace("L = 40.0", "L = 50.0").replace('"size": [L, 20, 20]', '"size": [L, 20, 20]')
    fake = FakeClient(["Lengthened the plate to 50 mm.\n" + edited])
    monkeypatch.setattr(studio, "_client", lambda: fake)

    async def run():
        return [c async for c in studio.edit_stream("job-edit", "make the plate 50 mm long")]

    evs = _events(asyncio.run(run()))
    assert evs[-1]["type"] == "result", evs
    assert abs(evs[-1]["measure"]["size"][0] - 50) < 1e-6
    assert evs[-1]["edits"][0]["instruction"] == "make the plate 50 mm long"
    assert "make the plate 50 mm long" in fake.messages.calls[0]["messages"][0]["content"]


def test_drawing_hole_table_and_levels(tmp_path):
    from build123d import Box, Cylinder, Pos, Align, export_stl
    from occ_services.render_mesh import load_mesh, hole_table, z_levels, render_drawing
    A = (Align.CENTER, Align.CENTER, Align.MIN)
    part = Box(60, 40, 10, align=A) + Pos(0, 0, 10) * Box(20, 40, 5, align=A)
    for x in (-20, 20):
        part -= Pos(x, 0, 0) * Cylinder(2.75, 50)
    f = tmp_path / "p.stl"
    export_stl(part, str(f), tolerance=0.02)
    m = load_mesh(str(f))
    rows = hole_table(m)
    assert len(rows) == 2 and all(abs(r["d"] - 5.5) < 0.1 and r["axis"] == "Z" for r in rows)
    assert sorted(round(r["X"]) for r in rows) == [10, 50]      # from the part's min corner
    assert [round(z, 1) for z in z_levels(m)] == [10.0]
    render_drawing(m, size=600).save(tmp_path / "d.png")


def test_versions_and_revert(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    base = FIXED.split("```python\n")[1].split("```")[0]
    r1 = asyncio.run(studio.rebuild("job-v", base))
    r2 = asyncio.run(studio.rebuild("job-v", studio.apply_params(base, {"L": 60}), label="params: L=60"))
    assert [v["n"] for v in r2["versions"]] == [1, 2] and r2["versions"][1]["label"] == "params: L=60"
    old = studio.version_code("job-v", 1)
    r3 = asyncio.run(studio.rebuild("job-v", old, label="revert to v1"))
    assert abs(r3["measure"]["size"][0] - 40) < 1e-6 and len(r3["versions"]) == 3


def test_drawing_adds_section_only_for_internal_features():
    import trimesh
    from occ_services.render_mesh import render_drawing
    block = trimesh.creation.box(extents=(40, 30, 20))
    tube = trimesh.creation.annulus(r_min=8, r_max=12, height=30)
    assert render_drawing(block, size=400).size == (400, 400)
    assert render_drawing(tube, size=400).size == (600, 400)          # third column: hole table + SECTION A-A
    assert render_drawing(tube, size=400, section=False).size == (400, 400)


def test_pcad_orientation_and_mechanism_helpers():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Cylinder
    from pcad import along, timing_pulley, hinge_knuckles, curved_blades, hollow_box, measure, C_MIN
    s = along(Cylinder(10, 90, align=C_MIN), "+X")
    bb = s.bounding_box()
    assert abs(bb.min.X) < 1e-6 and abs(bb.max.X - 90) < 1e-6 and abs(bb.max.Z - 10) < 1e-6
    bb = along(Cylinder(1, 30, align=C_MIN), "-Y", (0, 15, 40)).bounding_box()
    assert abs(bb.max.Y - 15) < 1e-6 and abs(bb.min.Y + 15) < 1e-6
    p = timing_pulley(20, "GT2", 6, 5, flange_d=16, hub_d=16, hub_l=7, setscrew_d=2.5)
    assert [round(x, 3) for x in measure(p)["size"]] == [16, 16, 16] and measure(p)["solids"] == 1
    a, b, pin = hinge_knuckles(30, 3, 8, 3)
    assert len(a.solids()) == 2 and len(b.solids()) == 1 and not (a & b).solids()
    assert len(curved_blades(8, 12, 40, 40, 1.5, 12).solids()) == 8
    bb = hollow_box(100, 60, 10, 2, open_bottom=True).bounding_box()
    assert abs(bb.min.Z) < 1e-6 and abs(bb.max.Z - 10) < 1e-6


HINGE = '''
from build123d import *
from pcad import *
L, OD, PIN = 30, 8, 3
LIFT = {lift}
ka, kb, pin = hinge_knuckles(L, 3, OD, PIN, 0.4)
kb = along(tube(OD, PIN + 0.4, (L - 0.8) / 3), "+X", (-L / 2 + (L - 0.8) / 3 + 0.4, 0, 0))
base = ka + Pos(0, -OD / 2 - 20, -OD / 2) * Box(L, 40, 4, align=(Align.CENTER, Align.CENTER, Align.MIN))
lid = kb + Pos(0, OD / 2 + 20, -2 + LIFT) * Box(L, 40, 4)
parts = {{"base": base, "lid": lid, "pin": pin}}
result = Compound(children=list(parts.values()))
JOINTS = [{{"part": "lid", "about": "pin", "range": [0, {rng}]}}]
'''


def test_joint_sweep_reports_motion_collisions(tmp_path):
    from occ_services import studio
    ok = asyncio.run(studio.build(HINGE.format(lift=0, rng=150), tmp_path / "a"))
    assert ok["ok"] and ok["joints"][0]["ok"], ok.get("joints")
    assert ok["joints"][0]["moving"] == ["lid"] and abs(abs(ok["joints"][0]["axis"][1][0]) - 1) < 1e-6
    assert not [p for p in studio.check_feedback(ok) if "Motion" in p]
    bad = asyncio.run(studio.build(HINGE.format(lift=0, rng=-120), tmp_path / "b"))
    assert not bad["joints"][0]["ok"]
    assert any("Motion collision" in p and "'lid'" in p for p in studio.check_feedback(bad))


def test_ring_gear_meshes_with_tip_clearance_and_centred_backlash():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Pos
    from pcad import ring_gear, spur_gear
    ring = ring_gear(1.5, 48, 10, backlash=0.1)
    planet = Pos(22.5, 0, 0) * spur_gear(1.5, 18, 10, backlash=0.1)
    assert not (planet & ring).solids()
    assert 0.03 < planet.distance_to(ring) < 0.07        # ~ half the normal backlash each side


def test_assembly_print_check_is_per_part(tmp_path):
    from occ_services import studio
    res, _ = asyncio.run(studio.build_and_render("job-asm-print", HINGE.format(lift=0, rng=90)))
    pr = res["printability"]
    assert pr["assembly"] and {p["name"] for p in pr["parts"]} == {"base", "lid", "pin"}
    assert all(p.get("suggested_orientation") for p in pr["parts"])
    assert "per part" in pr["suggested_orientation"]


def test_rack_meshes_with_pinion():
    import sys
    sys.path.insert(0, "occ_services")
    import math
    from build123d import Pos, Rot
    from pcad import rack, spur_gear
    m, z = 1.0, 20
    pin = spur_gear(m, z, 6, backlash=0.1)          # 20 teeth at 18 deg steps: a tooth points down (-Y, 270 deg)
    # rack below the pinion, teeth up, pitch line tangent to the pitch circle; rack along X centred
    L = 10 * math.pi * m
    r = Pos(-L / 2, 0, 0) * rack(m, L, 6, 5, backlash=0.1)
    r = Rot(-90, 0, 0) * r                          # rack plane XZ -> XY: teeth now point +Y (a space at x = 0)
    r = Pos(0, -m * z / 2 - (5 - m), 3) * r
    assert not (pin & r).solids()
    assert pin.distance_to(r) < 0.1


def test_sts3215_envelope_frame():
    import sys
    sys.path.insert(0, "occ_services")
    from pcad import sts3215, STS3215
    bb = sts3215().bounding_box()
    assert abs(bb.min.X + 35.2) < 1e-6 and abs(bb.max.X - 10.2) < 1e-6      # axis 12.5 mm off the case centre
    assert abs(bb.max.Z - STS3215["hub_h"]) < 1e-6 and bb.min.Z < -38         # horn face at z=0, body below


def test_floating_parts_and_slide_and_coupled_joints():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos
    from kinematics import floating_parts, sweep_joints
    rail = Box(100, 10, 10)
    cart = Pos(0, 0, 10) * Box(20, 10, 10)
    wall = Pos(45, 0, 15) * Box(10, 10, 20)
    far = Pos(0, 200, 0) * Box(5, 5, 5)
    parts = [("rail", rail), ("cart", cart), ("wall", wall), ("far", far)]
    assert floating_parts(parts) == ["far"]
    ok = sweep_joints(parts, [{"part": "cart", "type": "slide", "direction": [1, 0, 0], "range": [-30, 20]}])[0]
    bad = sweep_joints(parts, [{"part": "cart", "type": "slide", "direction": [1, 0, 0], "range": [0, 40]}])[0]
    assert ok["ok"] and not bad["ok"] and bad["with"] == "wall"
    # a coupled part driven into the wall by the cart's motion is caught too
    follower = Pos(-20, 0, 25) * Box(10, 10, 10)
    parts2 = parts[:3] + [("follower", follower)]
    r = sweep_joints(parts2, [{"part": "cart", "type": "slide", "direction": [-1, 0, 0], "range": [0, 10],
                               "coupled": [{"part": "follower", "slide": [6, 0, 0]}]}])[0]   # +6 mm per mm: reaches the wall
    assert not r["ok"] and r["part"] == "follower"


def test_clarify_returns_at_most_two_questions(monkeypatch):
    from occ_services import studio
    from occ_services.ai_prompts_v2 import with_clarifications

    async def fake_ask(client, system, messages, max_tokens=16000):
        assert "AT MOST TWO" in system
        return 'Sure: {"questions": ["Outer diameter and height?", "Through hole?", "Colour?"]}'
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    qs = asyncio.run(studio.clarify("create a ring"))
    assert qs == ["Outer diameter and height?", "Through hole?"]
    p = with_clarifications("create a ring", [("Outer diameter and height?", "20 mm, 5 mm"), ("Through hole?", "")])
    assert p.endswith("Clarifications from the user:\n- Outer diameter and height? -> 20 mm, 5 mm")


def test_drawing_sheet_accepts_multiline_titles(tmp_path):
    import trimesh
    from occ_services.render_mesh import drawing_sheet, render_drawing, save_pdf
    m = trimesh.creation.box(extents=(40, 30, 20))
    t = "a phone stand\n\nClarifications from the user:\n- size? -> 70 x 80"
    save_pdf(drawing_sheet(m, title=t), str(tmp_path / "d.pdf"))
    render_drawing(m, size=400, title=t)
    assert (tmp_path / "d.pdf").stat().st_size > 1000


SCISSOR = '''
from build123d import *
from pcad import *
GAP = {gap}
LEN = 40.0
L = Pos(-LEN / 2, 0, 0) * Box(LEN, 4, 4, align=(Align.MIN, Align.CENTER, Align.MIN))
wall = Pos(LEN / 2 + GAP, 0, 0) * Box(4, 4, 30, align=(Align.MIN, Align.CENTER, Align.MIN))
floor = Pos(0, 0, -2) * Box(80, 10, 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts = {{"link": L, "wall": wall, "floor": floor}}
result = Compound(children=list(parts.values()))
MOTION = {{"param": "GAP", "range": [{lo}, 5], "steps": 4}}
'''


def test_motion_param_sweep_catches_collisions(tmp_path):
    from occ_services import studio
    ok = asyncio.run(studio.build(SCISSOR.format(gap=5, lo=1), tmp_path / "a"))
    assert ok["ok"] and all(m["ok"] for m in ok["motion"])
    bad = asyncio.run(studio.build(SCISSOR.format(gap=5, lo=-3), tmp_path / "b"))   # gap < 0: link runs into the wall
    assert any(not m["ok"] for m in bad["motion"])
    assert any("Motion collision at GAP" in p for p in studio.check_feedback(bad))


def test_exploded_view_for_assemblies(tmp_path):
    from occ_services import studio
    res, renders = asyncio.run(studio.build_and_render("job-exploded", HINGE.format(lift=0, rng=90)))
    assert renders.get("exploded") == "exploded.png"
    assert (studio.job_dir("job-exploded") / "exploded.png").stat().st_size > 5000


def test_sts3215_fork_swings_clear_of_its_servo_and_holder():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Axis
    from pcad import sts3215, sts3215_fork, sts3215_holder
    fork = sts3215_fork(reach=30, bridge_t=6)
    assert abs(fork.bounding_box().max.X - 33) < 1e-6                      # flat outer face at reach + bridge_t / 2
    fixed = sts3215() + sts3215_holder()
    for a in (-100, -45, 0, 45, 100):
        assert (fork.rotate(Axis.Z, a) & fixed).volume < 1e-3


def test_humanoid_arm_project_builds_clean(tmp_path):
    """7-DOF humanoid arm: every joint is a servo output axis, every printed link is one solid."""
    from occ_services import studio
    code = open("cad_bench/projects/humanoid_arm_7dof.py").read()
    res = asyncio.run(studio.build(code, tmp_path))
    assert res["ok"], res.get("error")
    from occ_services import check_plan
    assert check_plan.split(res, check_plan.plan_for(code), studio.check_feedback)["feedback"] == []   # nothing blocks
    assert len(res["joints"]) == 6 and all(j["ok"] for j in res["joints"])
    assert res["model_solid_count"] == 31                   # incl. the roll hubs and the 4 gripper pin screws; no end caps
    assert not res.get("screw_access")                      # every screw reachable in the declared build order
    assert all(m["ok"] for m in res.get("motion") or []) and len(res["motion"]) == 6    # gripper stroke
    # one body: the links' outer skins have no near-flush steps (beams and bands meet their holders flush)
    import build123d as bd
    from occ_services.form_check import ledges
    steps = {p["name"]: str(p["step"]).rsplit("/", 1)[-1] for p in res["parts"]}
    for n in ("upper_arm", "forearm", "elbow", "shoulder_roll", "hand", "rail_plate"):
        assert ledges(bd.import_step(str(tmp_path / steps[n]))) == [], n
    assert res["materials"]["finger_left"].startswith("TPU")


def test_nema17_body_frame():
    import sys
    sys.path.insert(0, "occ_services")
    from pcad import nema17
    bb = nema17(length=48).bounding_box()
    assert abs(bb.min.Z + 48) < 1e-6 and abs(bb.max.Z - 24) < 1e-6 and abs(bb.max.X - 21.15) < 1e-6


def test_split_printed_part_is_reported():
    from occ_services import studio
    res = {"ok": True, "purchased": ["servo"], "parts": [{"name": "hand", "solids": 2}, {"name": "servo", "solids": 3},
                                                          {"name": "arm", "solids": 1}]}
    msgs = studio.check_feedback(res)
    assert any("'hand' (2 separate solids)" in m for m in msgs) and not any("'servo'" in m for m in msgs)


def test_slide_joint_collision_is_reported_in_mm():
    from occ_services import studio
    res = {"ok": True, "joints": [{"joint": "carriage", "type": "slide", "range": [0, 40], "ok": False,
                                   "part": "carriage", "with": "end_stop", "angle": 35, "volume": 12.0}]}
    msg = [p for p in studio.check_feedback(res) if "Motion collision" in p][0]
    assert "sliding 'carriage' through 0..40 mm" in msg and "at 35 mm" in msg


def test_sweep_reports_clear_limit_and_moving_fit_overlap():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos
    from kinematics import sweep_joints
    from occ_services import studio
    rail = Box(100, 10, 10)
    cart = Pos(0, 0, 10) * Box(20, 10, 10)
    wall = Pos(45, 0, 15) * Box(10, 10, 20)
    r = sweep_joints([("rail", rail), ("cart", cart), ("wall", wall)],
                     [{"part": "cart", "type": "slide", "direction": [1, 0, 0], "range": [-20, 40]}])[0]
    assert not r["ok"] and 29 <= r["clear_to"] <= 30.01          # the cart face meets the wall at +30 mm
    res = {"ok": True, "joints": [dict(r, ok=True)],
           "interference": [{"a": "cart", "b": "rail", "volume": 2.4, "fraction": 0.0004}]}
    assert any("move relative to each other" in p for p in studio.check_feedback(res))


def test_sts3215_anchor_constants_match_the_helpers():
    import sys
    sys.path.insert(0, "occ_services")
    from pcad import STS3215, sts3215_fork, sts3215_holder
    h, f = sts3215_holder().bounding_box(), sts3215_fork().bounding_box()
    assert abs(h.min.X - STS3215["holder_back_x"]) < 1e-6 and abs(h.max.Y - STS3215["holder_half_y"]) < 1e-6
    assert abs(h.min.Z - STS3215["holder_z"][0]) < 1e-6 and abs(h.max.Z - STS3215["holder_lip_top"]) < 1e-6
    walls = sts3215_holder(lips=False).bounding_box()
    assert abs(walls.max.Z - STS3215["holder_z"][1]) < 1e-6
    assert abs(f.min.Z - STS3215["fork_z"][0]) < 1e-6 and abs(f.max.Z - STS3215["fork_z"][1]) < 1e-6


def test_fin_ray_finger_is_one_hollow_solid():
    import sys
    sys.path.insert(0, "occ_services")
    from pcad import fin_ray_finger
    f = fin_ray_finger(length=65, base_w=18, depth=15)
    bb = f.bounding_box()
    assert len(f.solids()) == 1 and f.is_valid
    assert abs(bb.min.Z + 65) < 1e-6 and abs(bb.max.X - 18) < 1e-6 and abs(bb.min.X) < 1e-6
    assert f.volume < 0.6 * (0.5 * (18 + 3) * 65 * 15)          # hollow: ribs + walls, not a solid wedge


def test_fin_ray_finger_side_bolt_and_ribs():
    """side_bolt: the 2 holes cross the base block along Y (a jaw clamps it between cheeks); more ribs, more volume"""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Pos, Rot, Cylinder
    from pcad import fin_ray_finger
    f = fin_ray_finger(length=55, base_w=18, depth=15, n_ribs=6, side_bolt=True)
    assert len(f.solids()) == 1 and f.is_valid
    for sx in (0.3, 0.7):                                   # a 3 mm rod along each hole touches nothing
        rod = Pos(18 * sx, 0, -3.5) * Rot(90, 0, 0) * Cylinder(1.5, 30)
        r = f & rod
        assert r is None or r.volume < 1e-6
    assert fin_ray_finger(n_ribs=8).volume > fin_ray_finger(n_ribs=4).volume


def test_draft_mode_asks_for_key_dimensions_and_skips_review(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    fake = FakeClient([FIXED])
    monkeypatch.setattr(studio, "_client", lambda: fake)

    async def run():
        return [c async for c in studio.generate_stream("a plate with a post", critique=True, draft=True)]

    evs = _events(asyncio.run(run()))
    final = evs[-1]
    assert final["type"] == "result" and final["draft"] is True
    assert "DRAFT STAGE" in fake.messages.calls[0]["messages"][0]["content"][0]["text"]
    assert len(fake.messages.calls) == 1          # no vision review on a draft: the user reviews the drawing
    assert "keep every one of them exactly" in studio.DETAIL_INSTRUCTION


def test_cycloid_disc_stays_in_mesh_as_the_eccentric_turns():
    import math
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Align, Axis, Cylinder, Pos
    from pcad import BEARINGS, cycloid_disc
    E, R, rp, N = 1.5, 35.0, 2.5, 11
    d = cycloid_disc(N, R, rp, E, 8, bore=24, holes=(5, 22.5, 8))
    pins = [Pos(R * math.cos(2 * math.pi * i / N) - E, R * math.sin(2 * math.pi * i / N), -1)
            * Cylinder(rp, 10, align=(Align.CENTER, Align.CENTER, Align.MIN)) for i in range(N)]
    for a in (0, 45, 120):
        r = math.radians(a)
        dd = Pos(E * math.cos(r) - E, E * math.sin(r), 0) * d.rotate(Axis.Z, -a / (N - 1))
        gap = min(dd.distance_to(p) for p in pins)
        assert 0.05 < gap < 0.15
    assert BEARINGS["6810"] == (50, 65, 7) and BEARINGS["6802"] == (15, 24, 5)


def test_small_overlap_with_a_purchased_part_is_reported():
    from occ_services import studio
    res = {"ok": True, "purchased": ["servo_7"], "parts": [{"name": "hand"}, {"name": "servo_7"}],
           "interference": [{"a": "hand", "b": "servo_7", "volume": 74.6, "fraction": 0.0019}]}
    assert any("purchased" in m for m in studio.check_feedback(res))


def test_screw_access_flags_holes_covered_on_both_ends():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Cylinder, Pos
    from kinematics import screw_access
    plate = Box(40, 40, 5) - Cylinder(1.6, 10)
    lid = Pos(0, 0, 5) * Box(40, 40, 3)
    under = Pos(0, 0, -5) * Box(40, 40, 5)
    assert screw_access([("plate", plate), ("lid", lid)]) == []
    assert len(screw_access([("plate", plate), ("lid", lid), ("under", under)])) == 1
    # a part that moves relative to the plate (a joint) can be moved out of the way: not a blocker
    j = [{"moving": ["lid"]}]
    assert screw_access([("plate", plate), ("lid", lid), ("under", under)], joints=[{"moving": ["under"]}]) == []
    # nor is a modelled screw sitting in its own hole
    screw = Cylinder(1.5, 8)
    assert screw_access([("plate", plate), ("lid", lid), ("screw_1", screw)]) == []
    # with a declared assembly order, the plate's screws go in before 'under' is fitted
    assert screw_access([("plate", plate), ("lid", lid), ("under", under)], order=["plate", "under"]) == []
    # 'under' and 'lid' both fitted before the plate cover both ends in a flat order ...
    parts3 = [("plate", plate), ("lid", lid), ("under", under)]
    assert len(screw_access(parts3, order=["under", "lid", "plate"])) == 1
    # ... but not when lid + plate are a bench sub-assembly: its screws go in before it meets 'under'
    assert screw_access(parts3, order=["under", ["lid", "plate"]]) == []
    # a sub-assembly fitted onto parts that already cover the far end: fine, the bench build had the end open
    assert screw_access(parts3, order=["lid", ["plate"], "under"]) == []
    # nested sub-assemblies: plate + lid built first, then fitted into a unit where 'under' already sits
    assert screw_access(parts3, order=[["under", ["lid", "plate"]]]) == []
    # ... whereas building the plate inside that unit after both covers are there is blocked
    assert len(screw_access(parts3, order=[["under", "lid", "plate"]])) == 1
    # M5 and 1/4-20 clearance holes need a driver too; a Ø6.2 driver bore (or dowel seat) is not itself a screw
    for r, n in ((2.75, 1), (3.3, 1), (3.1, 0)):
        big = Box(40, 40, 5) - Cylinder(r, 10)
        assert len(screw_access([("plate", big), ("lid", lid), ("under", under)])) == n, r
    # an M4 insert hole (Ø5.6) under the Ø4.5 clearance hole of the disc it fastens: the M4 driver fits through
    base = Box(40, 40, 5) - Cylinder(2.8, 10)
    disc = Pos(0, 0, 4) * (Box(40, 40, 3) - Cylinder(2.25, 10))
    assert screw_access([("base", base), ("disc", disc), ("under", under)]) == []


def test_ideas_returns_applicable_directions(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    d = studio.job_dir("j1")
    (d / "model.py").write_text("from build123d import *\nresult = Box(10, 10, 10)\n")
    (d / "result.json").write_text(json.dumps({"prompt": "a gripper"}))

    async def fake_ask(client, system, messages, max_tokens=16000):
        assert "research engineer" in system and "a gripper" in messages[0]["content"][0]["text"]
        return ('{"ideas": [{"title": "Linkage on a rail", "change": "Replace the racks with a crank and two links",'
                ' "tradeoffs": "one more bought part", "recommended": true}, {"title": "no change field"}]}')
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    out = asyncio.run(studio.ideas("j1"))
    assert len(out) == 1 and out[0]["recommended"] and "crank" in out[0]["change"]


def test_topopt_plate_is_one_solid_and_stiffer_than_pockets():
    """2.5D topology optimisation: the traced bracket is one valid solid, and on the same grid it is stiffer than a
    pocketed plate of the same mass."""
    import numpy as np
    from topopt import simp, topopt_plate
    part, info = topopt_plate(80, 30, 5, supports=[(8, 8, 2.5), (8, 22, 2.5)], loads=[(72, 15, 0, -50, 2.5)],
                              holes=[(8, 8, 1.7), (8, 22, 1.7), (72, 15, 1.7)], volfrac=0.4, nelx=60, iters=30)
    assert part.is_valid and len(part.solids()) == 1
    d = info["density"]
    nely, nelx = d.shape
    h = 80 / nelx
    cx, cy = np.meshgrid((np.arange(nelx) + 0.5) * h, nely * h - (np.arange(nely) + 0.5) * h)
    act = np.ones_like(d, bool)
    for (x, y) in ((8, 8), (8, 22), (72, 15)):
        act &= np.hypot(cx - x, cy - y) > 1.7
    binary = (d >= 0.5).astype(float)
    m = binary[act].mean()
    pockets = np.ones_like(d)
    pockets[3:-3, 12:-8] = 0.0
    pockets[3:-3, 12:-8][:, ::6] = 1.0
    args = (nelx, nely, h, 0, 0, [(8, 8, 2.5), (8, 22, 2.5)], [(72, 15, 0, -50, 2.5)], act, np.zeros_like(act), 0.4)
    c_opt = simp(*args, iters=1, move=0.0, x_init=binary)[1]
    c_pk = simp(*args, iters=1, move=0.0, x_init=pockets)[1] * pockets[act].mean() / m
    assert c_opt < c_pk


def test_blend_union_rounds_the_seam():
    from build123d import Align, Box, Cylinder, Pos
    from pcad import blend_union
    a = Box(40, 30, 6)
    b = Pos(0, 0, 3) * Cylinder(6, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
    plain = (a + b).clean()
    out = blend_union(a, b, 3.0)
    assert out.is_valid and out.volume > plain.volume + 20          # the fillet adds material at the root
    assert len(out.faces()) > len(plain.faces())


def test_failed_rounds_are_reported(tmp_path):
    """A fillet too big for its edge is reduced or skipped by safe_fillet; the build feedback says so."""
    from occ_services import studio
    code = ("from build123d import *\nfrom pcad import *\nb = Box(20, 20, 4)\n"
            "result = safe_fillet(b, b.edges().filter_by(Axis.Z), 30.0)\n")
    res = asyncio.run(studio.build(code, tmp_path))
    assert res["ok"] and res.get("fillet_report")
    assert any("rounding call" in p for p in studio.check_feedback(res))


def test_edge_break_shortfall_does_not_block():
    """pcad.edge_break is a looks step: edges it cannot round are measured by the looks check (advisory), never a
    blocking 'rounding call' (a desk arm's 52 of 65 edges, and gear teeth, blocked whole rounds)"""
    from occ_services import studio
    res = {"ok": True, "fillet_report": [{"asked": 0.3, "got": 0.1, "edges": 65, "applied": 52, "done_frac": 0.5,
                                          "note": "edge_break", "line": 128}]}
    assert not any("rounding call" in p for p in studio.check_feedback(res))
    res["fillet_report"].append({"asked": 3.0, "got": 0.0, "edges": 4, "applied": 0, "line": 9})   # a real fillet: still
    assert any("rounding call" in p for p in studio.check_feedback(res))                           # reported


def test_rounded_plate_is_valid_and_rounded():
    from pcad import rounded_plate
    p = rounded_plate([(0, 0), (140, 10), (140, 40), (90, 30), (60, 60), (0, 60)], 12, corner_r=8, edge_r=3)
    assert p.is_valid and len(p.solids()) == 1 and len(p.faces()) > 20


def test_clarify_asks_for_size_when_a_picture_has_no_dimensions(monkeypatch):
    from occ_services import studio

    async def fake_ask(*a, **k):
        return '{"questions": ["What material?", "How big is it overall?"]}'
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    img = [{"media_type": "image/png", "data": "iVBORw0KGgo="}]
    qs = asyncio.run(studio.clarify("make this bracket", img))
    assert qs[0] == studio.SIZE_QUESTION and qs[1] == "What material?"
    assert asyncio.run(studio.clarify("make this bracket, 80 mm long", img)) == ["What material?", "How big is it overall?"]
    assert asyncio.run(studio.clarify("make this bracket", None)) == ["What material?", "How big is it overall?"]


def test_pinned_drawing_comments_reach_the_model(monkeypatch, tmp_path):
    """Drawing-first review: comments pinned on the drawing are stamped on it and sent, image + numbered list,
    with the edit; the edit is applied and the pins are kept in the edit history."""
    import json as _json
    from occ_services import studio
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    job = "pinjob"
    d = studio.job_dir(job)
    code = "from build123d import *\nL = 60.0\nresult = Box(L, 30, 10)\n"
    (d / "model.py").write_text(code)
    res, renders = asyncio.run(studio.build_and_render(job, code, title="block"))
    (d / "result.json").write_text(_json.dumps(studio._result_payload(job, code, res, renders, prompt="a block")))
    seen = {}

    async def fake_ask(client, system, messages, max_tokens=16000):
        seen["content"] = messages[0]["content"]
        return "Longer block.\n```python\nfrom build123d import *\nL = 80.0\nresult = Box(L, 30, 10)\n```"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    monkeypatch.setattr(studio, "load_code", lambda j: code)
    pins = [{"x": 0.3, "y": 0.4, "text": "make it 80 long"}]

    async def run():
        return [e async for e in studio.edit_stream(job, "", pins=pins)]
    events = asyncio.run(run())
    assert isinstance(seen["content"], list) and seen["content"][1]["type"] == "image"
    assert "1. make it 80 long" in seen["content"][0]["text"]
    assert (d / "reviews" / "review_1.png").exists()
    final = [_json.loads(e.split("data: ", 1)[1]) for e in events if '"result"' in e][-1]
    assert abs(final["measure"]["size"][0] - 80) < 0.5 and final["edits"][-1]["pins"] == pins


def test_part_drawing_reads_exact_b_rep_dimensions(tmp_path):
    """Engineering drawing from the B-rep: exact hole diameters and positions from the datum, corner radii, envelope,
    a standard scale; a tilted part is turned face-on and the frame maps drawing numbers back to the model."""
    import build123d as bd
    from occ_services.part_drawing import part_drawing
    plate = bd.fillet(bd.Box(80, 40, 6).edges().filter_by(bd.Axis.Z), 5.0)
    for x, y in ((-30, -12), (30, -12), (-30, 12), (30, 12)):
        plate -= bd.Pos(x, y, 0) * bd.Cylinder(1.6, 10)
    plate -= bd.Cylinder(6.5, 10)
    info = part_drawing(plate, "plate", tmp_path / "plate")
    assert (tmp_path / "plate.png").exists() and (tmp_path / "plate.pdf").exists()
    holes = {h["d"]: h for h in info["holes"]}
    assert set(holes) == {3.2, 13.0} and holes[3.2]["n"] == 4 and info["hole_view"] == "top"
    assert sorted(map(tuple, holes[3.2]["at"])) == [(10.0, 8.0), (10.0, 32.0), (70.0, 8.0), (70.0, 32.0)]
    assert 5.0 in info["radii"] and info["size"] == [80.0, 40.0, 6.0] and info["scale"] == "1:1"
    assert all(h["kind"] == "hole" for h in info["holes"])
    bossed = bd.Box(60, 30, 5) + bd.Pos(20, 0, 5) * bd.Cylinder(4, 6) - bd.Pos(-20, 0, 0) * bd.Cylinder(2.5, 10)
    kinds = {h["d"]: h["kind"] for h in part_drawing(bossed, "bossed", tmp_path / "bossed")["holes"]}
    assert kinds == {8.0: "boss", 5.0: "hole"}
    cb = bd.Box(60, 30, 10) - bd.Pos(-15, 0, 0) * bd.Cylinder(1.7, 12) - bd.Pos(-15, 0, 3) * bd.Cylinder(3.1, 6) \
        - bd.Pos(15, 0, 3) * bd.Cylinder(3.1, 6)                              # counterbored M3 + blind recess
    kinds = {h["d"]: h["kind"] for h in part_drawing(cb, "cb", tmp_path / "cb")["holes"]}
    assert kinds == {6.2: "recess", 3.4: "hole"}
    shell = bd.Box(40, 30, 30) - bd.Pos(0, 0, 2) * bd.Box(34, 24, 30)           # open box: walls hidden inside
    sec = part_drawing(shell, "shell", tmp_path / "shell")["section"]
    assert sec["at"] == "X" and sec["value"] == 20.0 and sec["faces"] == 1
    tilted = bd.Pos(100, 0, 50) * bd.Rot(0, 0, 30) * bd.Box(60, 4, 20)       # 60 x 20 face turned 30 deg about Z
    t = part_drawing(tilted, "tilted", tmp_path / "tilted")
    assert sorted(round(v, 1) for v in t["size"]) == [4.0, 20.0, 60.0]
    fr = t["frame"]
    p = bd.Vector(*fr["datum"]) + bd.Vector(*fr["X"]) * t["size"][0] + bd.Vector(*fr["Y"]) * t["size"][1] \
        + bd.Vector(*fr["Z"]) * t["size"][2]                                   # far corner of the drawing box
    assert tilted.distance_to(bd.Vertex(p)) < 1e-3                           # ... is a corner of the real part


def test_part_scoped_pinned_edit_uses_the_part_drawing(monkeypatch, tmp_path):
    """Per-part review: a part's own dimensioned drawing is rendered on request; comments pinned on it go to the model
    with that drawing, the part name and its frame, and the history records the part."""
    import json as _json
    from occ_services import studio
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    job = "partjob"
    d = studio.job_dir(job)
    code = ("from build123d import *\nL = 60.0\nbase = Box(L, 30, 10) - Cylinder(3, 20)\n"
            "lid = Pos(0, 0, 8) * Box(40, 30, 6)\nparts = {'base': base, 'lid': lid}\n"
            "MATERIALS = {'lid': 'TPU 95A'}\nPURCHASED = ['lid']\n")
    (d / "model.py").write_text(code)
    res, renders = asyncio.run(studio.build_and_render(job, code, title="box"))
    payload_parts = {q["name"]: q for q in studio._result_payload(job, code, res, renders)["parts"]}
    assert payload_parts["lid"]["material"] == "TPU 95A" and payload_parts["lid"]["purchased"]
    assert payload_parts["base"]["material"] is None and not payload_parts["base"]["purchased"]
    (d / "result.json").write_text(_json.dumps(studio._result_payload(job, code, res, renders, prompt="a box")))
    dw = studio.part_drawing(job, "base")
    assert dw["drawing"].endswith("dwg_base.png") and (d / "dwg_base.png").exists() and dw["size"][0] == 60.0
    assert [h["d"] for h in dw["holes"]] == [6.0]
    seen = {}

    async def fake_ask(client, system, messages, max_tokens=16000):
        seen["content"] = messages[0]["content"]
        return ("Longer base.\n```python\nfrom build123d import *\nL = 70.0\nbase = Box(L, 30, 10) - Cylinder(3, 20)\n"
                "lid = Pos(0, 0, 8) * Box(40, 30, 6)\nparts = {'base': base, 'lid': lid}\n```")
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    monkeypatch.setattr(studio, "load_code", lambda j: code)
    pins = [{"x": 0.3, "y": 0.6, "text": "70 long"}]

    async def run():
        return [e async for e in studio.edit_stream(job, "", pins=pins, part="base")]
    events = asyncio.run(run())
    text = seen["content"][0]["text"]
    assert "ONE part, 'base'" in text and "datum (0,0,0) = model point (-30.0, -15.0, -5.0)" in text
    assert seen["content"][1]["type"] == "image"
    final = [_json.loads(e.split("data: ", 1)[1]) for e in events if '"result"' in e][-1]
    assert final["edits"][-1]["part"] == "base"

    async def run_bad():
        return [e async for e in studio.edit_stream(job, "x", part="nope")]
    bad = asyncio.run(run_bad())
    assert "No part named 'nope'" in bad[-1]


def test_form_check_finds_near_flush_steps_on_the_skin_only():
    """One-body form check: a 30 mm beam on a 31.2 mm holder leaves 0.6 mm ledges on the outside (flagged); the same
    beam at 31.2 is flush (clean); a 0.8 mm step inside a pocket is functional (not flagged)."""
    import build123d as bd
    from occ_services.form_check import form_report
    holder = bd.Box(40, 31.2, 20)
    glued = holder + bd.Pos(40, 0, 0) * bd.Box(40, 30, 20)
    rep = form_report(glued)
    assert sorted(l["gap"] for l in rep["ledges"]) == [0.6, 0.6] and rep["notes"]
    assert form_report(holder + bd.Pos(40, 0, 0) * bd.Box(40, 31.2, 20))["ledges"] == []
    pocket = bd.Box(60, 40, 20) - bd.Pos(0, 0, 4) * bd.Box(40, 20, 20) - bd.Pos(0, 0, 3.2) * bd.Box(30, 10, 20)
    assert form_report(pocket)["ledges"] == []


def test_drawing_set_package(tmp_path):
    """Drawing package: an assembly sheet with a parts list (identical parts grouped, bought parts marked), one sheet per
    unique printed part, and a single merged PDF."""
    from cad_bench.drawing_set import build_set
    prog = tmp_path / "prog.py"
    prog.write_text(
        "from build123d import *\n"
        "plate = Box(80, 40, 5) - Pos(-30, 0, 0) * Cylinder(1.6, 10)\n"
        "foot = Pos(0, 0, -6) * Box(10, 10, 7)\n"
        "parts = {'plate': plate, 'foot_1': Pos(-30, 0, 0) * foot, 'foot_2': Pos(30, 0, 0) * foot,\n"
        "         'screw_1': Pos(-30, 0, 6) * Cylinder(2.5, 2)}\n"
        "PURCHASED = ['screw_1']\nMATERIALS = {'foot_1': 'TPU 95A', 'foot_2': 'TPU 95A'}\n")
    idx = build_set(str(prog), tmp_path / "out", "test rig")
    kinds = [s_["kind"] for s_ in idx["sheets"]]
    assert kinds == ["assembly", "part", "part"]                   # plate + one shared sheet for the two feet
    feet = next(s_ for s_ in idx["sheets"] if s_["name"] == "foot_1")
    assert feet["qty"] == 2 and (tmp_path / "out" / "drawings.pdf").stat().st_size > 10000


def test_polish_sends_render_and_part_drawings(monkeypatch, tmp_path):
    """Form polish: each round sends the colour render plus a drawing per printed part with the design-review
    instruction, and the revised program is rebuilt and kept."""
    import json as _json
    from occ_services import studio
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    job = "polishjob"
    d = studio.job_dir(job)
    code = ("from build123d import *\nbase = Box(60, 30, 10) - Cylinder(3, 20)\n"
            "block = Pos(20, 0, 8) * Box(12, 12, 6)\nparts = {'base': base + block, 'lid': Pos(0, 0, 20) * Box(40, 30, 4)}\n")
    (d / "model.py").write_text(code)
    res, renders = asyncio.run(studio.build_and_render(job, code, title="box"))
    (d / "result.json").write_text(_json.dumps(studio._result_payload(job, code, res, renders, prompt="a box")))
    seen = {}
    new = ("from build123d import *\nfrom pcad import blend_union\nbase = Box(60, 30, 10) - Cylinder(3, 20)\n"
           "block = Pos(20, 0, 8) * Box(12, 12, 6)\nparts = {'base': blend_union(base, block, 2.0), "
           "'lid': Pos(0, 0, 20) * Box(40, 30, 4)}\n")

    async def fake_ask(client, system, messages, max_tokens=16000):
        seen["content"] = messages[0]["content"]
        return "Blended the block into the base.\n```python\n" + new + "```"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    monkeypatch.setattr(studio, "load_code", lambda j: code)

    async def run():
        return [e async for e in studio.polish_stream(job, rounds=1)]
    events = asyncio.run(run())
    content = seen["content"]
    assert "Design review from first principles" in content[0]["text"] and "functional" in content[0]["text"]
    assert sum(1 for c in content if c["type"] == "image") >= 3        # render + 2 part drawings
    final = [_json.loads(e.split("data: ", 1)[1]) for e in events if '"result"' in e][-1]
    assert "blend_union" in final["code"] and final["ok"]


def test_feature_audit_flags_holes_nothing_needs():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Cylinder, Pos
    from feature_audit import audit
    plate = Box(40, 40, 5) - Pos(-10, 0, 0) * Cylinder(5, 10) - Pos(10, 0, 0) * Cylinder(5, 10)
    pin = Pos(-10, 0, 0) * Cylinder(4, 20)                      # passes through the left hole only
    base = Pos(0, 0, -5) * Box(40, 40, 5)
    f = audit([("plate", plate), ("pin_1", pin), ("base", base)], bought=["pin_1"])
    assert [(x["kind"], x["at"][0]) for x in f] == [("unused hole", 10.0)]
    # a declared purpose (matched by diameter) acknowledges it
    assert audit([("plate", plate), ("pin_1", pin), ("base", base)], bought=["pin_1"],
                 purpose={"plate": [{"d": 10.0, "for": "cable"}]}) == []
    # a fastener hole with air at both ends fastens nothing; with a part under it, it does
    lone = Box(40, 40, 5) - Cylinder(1.6, 10)
    far = Pos(0, 0, 40) * Box(10, 10, 5)
    # facing open space with nothing on it: a mounting hole (declare it); boxed in with nothing at either end: orphan
    assert [x["kind"] for x in audit([("lone", lone), ("far", far)])] == ["mounting hole"]
    walls = [("far", far), ("below", Pos(0, 0, -40) * Box(10, 10, 5))]
    assert [x["kind"] for x in audit([("lone", lone)] + walls)] == ["orphan fastener hole"]
    assert audit([("lone", lone), ("base", base)]) == []


def test_geom_key_tells_rotated_symmetric_parts_apart():
    """The blend / mesh caches key on geom_key: a symmetric part turned about its axis (a crank in a MOTION pose)
    must not reuse the unturned part's mesh; the same geometry rebuilt must hit."""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Axis, Box, Cylinder, Pos
    from pcad import geom_key
    crank = Box(30, 6, 4) + Pos(12, 0, 0) * Cylinder(3, 4) + Pos(-12, 0, 0) * Cylinder(3, 4)
    assert geom_key(crank) != geom_key(crank.rotate(Axis.Z, 15))
    assert geom_key(crank) == geom_key(Box(30, 6, 4) + Pos(12, 0, 0) * Cylinder(3, 4) + Pos(-12, 0, 0) * Cylinder(3, 4))


def test_critic_reviews_each_printed_part_drawing(monkeypatch, tmp_path):
    """Mid-generation (no result.json yet) the critic still gets one dimensioned sheet per unique printed part,
    and its instructions ask it to justify every feature on them."""
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    code = ("from build123d import *\n"
            "parts = {'plate': Box(40, 20, 5) - Cylinder(3, 10), 'post': Pos(0, 0, 12) * Cylinder(4, 20)}\n")
    d = studio.job_dir("jc")
    res = asyncio.run(studio.build(code, d))
    assert res["ok"]
    seen = {}

    async def fake_ask(client, system, messages, max_tokens=16000):
        seen["system"] = system
        seen["texts"] = [c["text"] for c in messages[0]["content"] if c["type"] == "text"]
        seen["images"] = sum(1 for c in messages[0]["content"] if c["type"] == "image")
        return '{"pass": true, "issues": []}'
    monkeypatch.setattr(studio, "_ask", fake_ask)
    ok, issues = asyncio.run(studio._critique(object(), "a plate and a post", d, res=res))
    assert ok and "justify" in seen["system"]
    assert any("Part drawings" in t for t in seen["texts"]) and seen["images"] >= 2
    assert (d / "dwg_plate.png").exists() and (d / "dwg_post.png").exists()


def test_assembly_animation_follows_build_order(monkeypatch, tmp_path):
    """Studio's assembly animation: built from the exported STEP parts in ASSEMBLY order (a nested list is a bench
    unit fitted as one), and each part slides in along a path clear of what is already there (a lid into a cup
    comes from above, not through the cup's wall)."""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos
    from assembly_anim import plan
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    code = ("from build123d import *\n"
            "cup = Box(40, 40, 20) - Pos(0, 0, 3) * Box(34, 34, 20)\n"
            "parts = {'cup': cup, 'block': Pos(0, 0, 3) * Box(10, 10, 6), 'lid': Pos(0, 0, 10) * Box(34, 34, 2),\n"
            "         'knob': Pos(0, 0, 12) * Box(6, 6, 4)}\n"
            "ASSEMBLY = ['cup', 'block', ['lid', 'knob']]\n")
    d = studio.job_dir("ja")
    res = asyncio.run(studio.build(code, d))
    assert res["ok"] and res["assembly_order"] == ["cup", "block", ["lid", "knob"]]
    (d / "result.json").write_text(json.dumps(res))
    out = studio.assembly_animation("ja")
    assert out["gif"].endswith("assembly.gif") and out["ordered"] and (d / "assembly.gif").stat().st_size > 1000
    cup = Box(40, 40, 20) - Pos(0, 0, 3) * Box(34, 34, 20)
    steps = plan([("cup", cup), ("block", Pos(0, 0, 3) * Box(10, 10, 6))], ["cup", "block"])
    (start, end), = steps[1]["moves"].values()
    assert start[2] > end[2] + 5 and abs(start[0] - end[0]) < 1e-6        # the block drops in from above


def test_feature_audit_finds_unused_windows_and_ignores_bosses():
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos
    from feature_audit import _cut_features, audit
    plate = Box(60, 40, 5) - Pos(-15, 0, 0) * Box(12, 6, 10) + Pos(15, 0, 4) * Box(10, 10, 4)   # window + boss
    cuts = _cut_features(plate)
    assert [c["kind"] for c in cuts] in (["window"], ["slot"]) and abs(cuts[0]["at"][0] + 15) < 0.5
    base = Pos(0, 0, -5) * Box(60, 40, 5)
    f = audit([("plate", plate), ("base", base)])
    assert [x["kind"] for x in f] == ["unused cut"]
    tab = Pos(-15, 0, 0) * Box(11, 5, 5)                     # something that passes through the window
    assert audit([("plate", plate), ("base", base), ("tab", tab)]) == []
    assert audit([("plate", plate), ("base", base)], purpose={"plate": [{"cuts": "all", "for": "vent"}]}) == []


def test_seam_lines_found_and_unified():
    """A union that leaves coplanar faces split (here: build123d's clean skipped) shows lines on the drawing where
    the part has no edge. form_check reports them; pcad.unify merges them and keeps the part valid."""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos, SkipClean
    from form_check import form_report, seam_lines
    from pcad import unify
    with SkipClean():
        part = Box(20, 10, 5) + Pos(15, 0, 0) * Box(10, 10, 5)
    assert seam_lines(part) and "seam line" in " ".join(form_report(part)["notes"])
    merged = unify(part)
    assert merged.is_valid and not seam_lines(merged) and abs(merged.volume - part.volume) < 1e-3


def test_lighten_plate_beats_uniform_triangles():
    """Lightening skill: a bracket plate (two supports, one load) gets triangular rib pockets along its load paths;
    it stays one solid, keeps its holes, and keeps several times the stiffness per mass of a uniform triangle grid."""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Cylinder, Pos, Rot
    from lighten import lighten_plate
    plate = Box(100, 6, 80)
    for x in (-40, 40):
        plate -= Pos(x, 0, 30) * (Rot(90, 0, 0) * Cylinder(2.2, 20))
    plate -= Pos(0, 0, -30) * (Rot(90, 0, 0) * Cylinder(3.0, 20))
    kw = dict(supports=[(-40, 30), (40, 30)], loads=[((0, -30), (0, -50))])
    opt, ro = lighten_plate(plate, "Y", (-3, 3), volfrac=0.35, **kw)
    iso, ri = lighten_plate(plate, "Y", (-3, 3), pattern="isogrid", iso_width=3.0, grid=24, **kw)
    assert len(opt.solids()) == 1 and ro["pockets"] >= 2 and ro["plate_mass_saved"] > 0.3
    per_mass = lambda r: r["stiffness_kept"] / (1 - r["plate_mass_saved"])
    assert per_mass(ro) > 2.0 * per_mass(ri)
    assert len([f for f in opt.faces() if f.geom_type.name == "CYLINDER" and f.radius < 3.5]) >= 3   # holes kept


def test_geom_key_tells_lofts_with_same_vertices_apart_and_brep_fallback_moves():
    """Harness benchmark findings: a smooth and a ruled loft between the same end sections share every vertex, and
    the blend cache replayed one for the other; the B-rep fallback of the joint sweep crashed on any rotation."""
    import sys
    sys.path.insert(0, "occ_services")
    import numpy as np
    from build123d import Box, Pos, RectangleRounded, loft
    from kinematics import _apply_brep, _rot_matrix
    from pcad import geom_key
    bot = (Pos(0, 0, 0) * RectangleRounded(30, 20, 3)).faces()[0]
    top = (Pos(0, 0, 20) * RectangleRounded(20, 14, 3)).faces()[0]
    mid = (Pos(0, 0, 10) * RectangleRounded(28, 19, 3)).faces()[0]
    assert geom_key(loft([bot, top], ruled=True)) != geom_key(loft([bot, mid, top]))
    moved = _apply_brep(Box(10, 10, 10), _rot_matrix(np.zeros(3), np.array([0, 0, 1.0]), 30.0))
    assert abs(moved.volume - 1000) < 1e-6 and abs(moved.bounding_box().size.X - 13.66) < 0.01


def test_layout2d_sheet_sweeps_fits_and_extrudes(tmp_path):
    """2D layout sheet: a bar turning about the sheet normal sweeps a disc sector; a profile fitted in the free space
    clears it; rounded_profile turns the profile into a valid solid with true arcs."""
    import build123d as bd
    from layout2d import Sheet
    from pcad import rounded_profile
    bar = bd.Pos(20, 0, 0) * bd.Box(40, 10, 10)                      # x 0..40 at y 0, z +-5
    sh = Sheet("t", origin=(0, 0, 0), normal=(0, 1, 0), u=(1, 0, 0), depth=(-5, 5))
    sh.moving("bar", bar, axis=((0, 0, 0), (0, 1, 0)), rng=(-90, 90))
    ko = sh.keepout()
    assert ko.contains(sh.polygon([(30, -1), (31, -1), (31, 1), (30, 1)]))        # swept through +x
    assert not ko.intersects(sh.polygon([(-40, -2), (-30, -2), (-30, 2), (-40, 2)]))  # behind: free
    prof = sh.fit([(-50, -50), (50, -50), (50, 50), (-50, 50)], seed=(-40, 0), clearance=2.0, r=3.0)
    assert prof is not None and sh.check(prof, clearance=1.9)["ok"]
    solid = rounded_profile([(-45, -20), (-15, -20), (-15, 20), (-45, 20)], 4.0, 6.0, plane=bd.Plane.XZ)
    assert solid.is_valid and abs(solid.volume - (30 * 40 - (4 - 3.14159) * 16) * 6) < 5
    sh.render(tmp_path / "s.svg", {"p": prof})
    assert (tmp_path / "s.svg").read_text().startswith("<svg")


def test_screw_access_skips_a_bore_with_a_shaft_through_it():
    """a screw-sized bore an axle or shock shaft runs through is a shaft bore, not a screw hole (the RC basher's 5.2 mm
    axle bore was flagged): only a screw, bolt, insert or rivet in it keeps it a screw hole"""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Cylinder, Pos
    from kinematics import screw_access
    plate = Box(40, 40, 5) - Cylinder(2.6, 10)                      # 5.2 mm: an M5 clearance size
    lid, under = Pos(0, 0, 5) * Box(40, 40, 3), Pos(0, 0, -5) * Box(40, 40, 5)
    assert len(screw_access([("plate", plate), ("lid", lid), ("under", under)])) == 1            # empty: a screw hole
    axle = Cylinder(2.5, 4)                                                                       # inside the bore
    assert screw_access([("plate", plate), ("lid", lid), ("under", under), ("rear_axle", axle)]) == []
    assert len(screw_access([("plate", plate), ("lid", lid), ("under", under), ("insert_1", axle)])) == 1
    lip = Box(40, 40, 1) - Cylinder(2.6, 10)                       # a 1 mm lip a shaft runs through (was missed)
    under1 = Pos(0, 0, -3) * Box(40, 40, 5)
    shaft = Cylinder(2.5, 30)
    blocked = [("lip", lip), ("cap", Pos(0, 0, 3) * Box(40, 40, 5)), ("under", under1)]
    assert len(screw_access(blocked)) == 1 and screw_access(blocked + [("motor_shaft", shaft)]) == []


def test_screw_access_mate_that_turns_on_its_own_axis_still_blocks():
    """A fork arm screwed to a horn: the horn turns relative to the arm (a joint), but about its own axis, so it never
    uncovers the screw holes. Covering the arm's outer face then leaves no driver access. A joint that swings the
    covering part off the hole is still fine."""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Cylinder, Pos
    from kinematics import screw_access
    arm = Box(40, 40, 4) - Pos(5, 5, 0) * Cylinder(1.6, 10)
    horn = Pos(0, 0, -3.5) * Cylinder(12, 3)
    cover = Pos(0, 0, 4.5) * Box(40, 40, 5)
    parts = [("arm", arm + cover), ("horn", horn)]
    turn = [{"joint": "arm", "type": "revolute", "range": [-90, 90], "moving": ["arm"], "axis": [[0, 0, 0], [0, 0, 1]]}]
    assert len(screw_access(parts, joints=turn)) == 1
    swing = [{"joint": "arm", "type": "revolute", "range": [0, 90], "moving": ["arm"], "axis": [[30, 0, 0], [0, 1, 0]]}]
    assert screw_access(parts, joints=swing) == []


def test_include_runs_a_module_with_overridden_parameters(tmp_path):
    """pcad.include: a sub-assembly program reused by a parent, its top-level numeric parameters overridden (so a
    MOTION on the parent drives the module), with a clear error for a name that is not a parameter."""
    import sys
    sys.path.insert(0, "occ_services")
    from pcad import include
    mod = tmp_path / "mod.py"
    mod.write_text("from build123d import *\nANGLE = 0.0\nL = 10\nparts = {'bar': Rot(0, 0, ANGLE) * Box(L, 1, 1)}\n")
    ns = include(str(mod), ANGLE=30.0, L=20)
    assert ns["ANGLE"] == 30.0 and ns["L"] == 20.0 and abs(ns["parts"]["bar"].volume - 20.0) < 1e-6
    import pytest
    with pytest.raises(ValueError):
        include(str(mod), NOPE=1.0)


def test_mass_properties_use_given_masses_and_densities():
    """Build reports mass, CG and inertia: given grams for bought parts, densities for stock, printed default."""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos
    from occ_runner import PRINT_DENSITY, _mass_properties
    parts = [("block", Box(10, 10, 10)), ("weight", Pos(100, 0, 0) * Box(10, 10, 10))]
    r = _mass_properties(parts, {"MASSES": {"weight": 3 * PRINT_DENSITY}, "PURCHASED": ["weight"]})
    assert abs(r["total_g"] - 4 * PRINT_DENSITY) < 0.05
    assert abs(r["cg"][0] - 75.0) < 0.1                       # 3:1 toward the weight
    assert r["parts"]["weight"]["source"] == "given" and r["parts"]["block"]["source"] == "printed"


def test_joint_torque_worst_case_over_range():
    """Gravity torque about a joint: a 100 g mass 100 mm out on a horizontal arm is 0.098 N m at worst."""
    import sys
    sys.path.insert(0, "occ_services")
    from occ_runner import _joint_torques
    joints = [{"joint": "arm", "type": "revolute", "axis": [[0, 0, 0], [0, 1, 0]], "range": [-90, 90], "moving": ["m"]}]
    mass = {"parts": {"m": {"g": 100.0, "cg": [0.0, 0.0, -100.0]}}}
    r = _joint_torques(joints, mass, {"TORQUE_LIMIT": {"arm": 0.05}})[0]
    assert abs(r["max_Nm"] - 0.0981) < 1e-3 and abs(abs(r["at_deg"]) - 90) < 1e-6 and r["limit_Nm"] == 0.05


def test_sts3215_seat_holds_the_servo_in_any_outer_shape():
    """A rounded block seated for an STS3215: one valid solid, no overlap with the servo (plug included), and the
    holder's retaining features are back inside the pocket (more material than a bare pocket)."""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos
    from pcad import safe_fillet, sts3215, sts3215_seat
    body = Pos(-14, 0, -18) * Box(56, 36, 42)
    body = safe_fillet(body, body.edges(), 5.0)
    seated = sts3215_seat(body)
    bare = sts3215_seat(body, screw_plate=False, horn_tab=False, lips=False)
    assert seated.is_valid and len(seated.solids()) == 1
    ov = seated & sts3215(plug=True)
    assert ov is None or ov.volume < 1e-3
    assert seated.volume > bare.volume + 50


def test_motion_load_by_virtual_work():
    """A 1 kg mass on a 100 mm arm: holding torque 0.981 cos(theta) N m, positive while lifting it costs energy."""
    import math
    import sys
    sys.path.insert(0, "occ_services")
    from kinematics import motion_load
    es = [{"param": "A", "value": a, "pe_J": 1.0 * 9.81 * 0.1 * math.sin(math.radians(a))} for a in (0, 10, 80, 90)]
    ml = motion_load(es)[0]
    assert ml["unit"] == "N m" and ml["at"] == [0, 10]
    assert abs(ml["loads"][0]["load"] - 0.981 * math.cos(math.radians(5))) < 0.005
    assert abs(ml["loads"][2]["load"] - 0.981 * math.cos(math.radians(85))) < 0.005
    lift = motion_load([{"param": "Z", "value": 0, "pe_J": 0.0}, {"param": "Z", "value": 10, "pe_J": 0.0981}],
                       {"Z": "mm"})[0]
    assert lift["unit"] == "N" and abs(lift["max"] - 9.81) < 1e-6


def test_small_mesh_overlaps_confirmed_exactly():
    """A few mm3 of mesh overlap between parts with a real gap is tessellation: the exact B-rep drops it."""
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from kinematics import confirm_exact
    base = bd.Cylinder(75, 39) - bd.Pos(0, 0, -9.6) * bd.Cylinder(70.2, 20.2)
    disc = bd.Pos(0, 0, -9.5) * bd.Cylinder(70, 20)
    shapes = {"base": base, "disc": disc, "pin": bd.Pos(72, 0, 0) * bd.Cylinder(1, 10)}
    found = [{"a": "base", "b": "disc", "volume": 6.4, "fraction": 1e-4},
             {"a": "base", "b": "pin", "volume": 20.0, "fraction": 0.3}]
    got = confirm_exact(found, shapes)
    assert [(r["a"], r["b"]) for r in got] == [("base", "pin")] and abs(got[0]["volume"] - 3.14159 * 10) < 0.5


def test_joined_mesh_overlap_confirmed_exactly_whatever_its_size():
    """A glued leaf cut flush to a curved liner reads as a big overlap on the mesh (chords across its whole face):
    pairs declared in JOINS are rechecked on the exact B-rep however big; an undeclared one keeps the mesh volume."""
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from kinematics import confirm_exact
    liner = bd.Cylinder(60, 80) - bd.Cylinder(58, 80)
    leaf = bd.Cylinder(58, 30) - bd.Cylinder(54, 30)                   # (flush under the liner)
    shapes = {"liner": liner, "leaf": leaf}
    found = [{"a": "liner", "b": "leaf", "volume": 700.0, "fraction": 0.07}]
    assert confirm_exact(found, shapes, joined={frozenset(("leaf", "liner"))}) == []
    assert confirm_exact(found, shapes) == found


def test_sweep_reports_near_miss_and_end_stop():
    """An arm that passes 0.1 mm under a bridge mid-range is a near miss (it rubs once printed); touching a block at
    the end of its range is the joint's stop, not a near miss."""
    import math
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from kinematics import sweep_joints
    from occ_services.studio import check_feedback
    arm = bd.Pos(30, 0, 0) * bd.Box(60, 6, 6)                       # along +X from the Z axis, z -3..3
    base = bd.Pos(0, 0, -10) * bd.Box(20, 20, 4)
    c, s_ = math.cos(math.radians(45)), math.sin(math.radians(45))
    bridge = bd.Pos(40 * c, 40 * s_, 3.1 + 2) * bd.Box(8, 8, 4)      # 0.1 mm above the arm's path at 45 deg
    stop = bd.Pos(-3.0 - 2, 30, 0) * bd.Box(4, 40, 6)                 # the arm's face touches it at 90 deg
    j = [{"part": "arm", "axis": [[0, 0, 0], [0, 0, 1]], "range": [0, 90]}]
    r = sweep_joints([("arm", arm), ("base", base), ("bridge", bridge), ("stop", stop)], j)[0]
    mc = r["min_clearance"]
    assert r["ok"] and mc["with"] == "bridge" and mc["mm"] < 0.2 and 40 <= mc["at"] <= 50, r
    assert mc["stop"]["with"] == "stop" and mc["stop"]["at"] == 90.0
    assert any("Near miss" in f and "'bridge'" in f for f in check_feedback({"ok": True, "joints": [r]}))


def test_spring_energy_and_bed_fit():
    import math
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    import occ_runner
    from kinematics import motion_load, spring_energy
    # an extension spring stretched 10 mm past its free length with 3 N initial tension: 3*10 + 0.5*0.1*100 = 35 N mm
    sp = [{"between": [[0, 0, 0], [0, 0, 60]], "k": 0.1, "L0": 50.0, "F0": 3.0, "count": 1}]
    assert abs(spring_energy(sp) - 0.035) < 1e-12
    assert spring_energy([{**sp[0], "type": "compression", "between": [[0, 0, 0], [0, 0, 40]]}]) == 0.5 * 0.1 * 100 / 1000
    # a spring that exactly cancels gravity: net load 0
    es = [{"param": "A", "value": a, "pe_J": 0.1 * a, "spring_J": -0.1 * a} for a in (0, 10, 20)]
    ml = motion_load(es)[0]
    assert ml["max_net"] == 0 and abs(ml["max"] - 0.1 * 180 / math.pi) < 1e-3
    bf = occ_runner._bed_fit([("bar", bd.Box(316, 16, 9.6)), ("long", bd.Box(400, 16, 9.6)), ("ok", bd.Box(200, 200, 20)),
                              ("motor", bd.Box(500, 20, 20))], {"PURCHASED": ["motor"]})
    assert {b["part"]: b["fits"] for b in bf} == {"bar": "diagonal", "long": "no"}
    assert occ_runner._bed_fit([("ok", bd.Box(200, 200, 20))], {"PRINT_BED": [180, 180, 180]})[0]["fits"] == "no"


def test_motion_output_force_by_virtual_work():
    """A 10 mm crank driving a gap 2 mm per degree... here: gap = 20 * theta(rad) mm, so 1 N m gives 50 N."""
    import math
    import sys
    sys.path.insert(0, "occ_services")
    from kinematics import motion_load
    es = [{"param": "A", "value": a, "pe_J": 0.0, "outputs": {"gap": 20.0 * math.radians(a)}} for a in (0, 30, 60)]
    rows = motion_load(es, {"A": "deg"}, {"A": 1.0})[0]["loads"]
    assert all(abs(r["outputs"]["gap"]["rate"] - 20.0) < 1e-3 and abs(r["outputs"]["gap"]["force_N"] - 50.0) < 0.01
               for r in rows)
    # a sliding drive (mm) through a 2:1 lever: 10 N in gives 5 N out
    es = [{"param": "S", "value": v, "pe_J": 0.0, "outputs": {"tip": 2.0 * v}} for v in (0, 5)]
    assert motion_load(es, {"S": "mm"}, {"S": 10.0})[0]["loads"][0]["outputs"]["tip"]["force_N"] == 5.0


def test_hole_scoops_into_edge_round():
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from form_check import hole_scoops
    b = bd.fillet(bd.Box(40, 30, 10).edges().filter_by(bd.Axis.Y), 3)
    assert hole_scoops(b - bd.Cylinder(1.6, 20)) == []                          # clear of the rounds
    sc = hole_scoops(b - bd.Pos(16.0, 0, 0) * bd.Cylinder(2.0, 20))              # a Ø4 hole running into the R3 round
    assert len(sc) >= 1 and sc[0]["d"] == 4.0 and sc[0]["round_r"] == 3.0


def test_actuator_check_sizes_servo_from_poses():
    import sys
    sys.path.insert(0, "occ_services")
    from kinematics import actuator_check
    # horn turns 3 deg per gimbal deg: 0.06 N m of gimbal load needs 0.025 N m at the horn (eff 0.8)
    es = [{"param": "P", "value": v, "outputs": {"horn": -90 + 3 * v}} for v in (-8, 0, 8)]
    a = {"P": {"output": "horn", "model": "SG90", "stall_Nm": 0.176, "speed_dps": 600, "travel": [-180, 0],
               "load_Nm": 0.06, "rate_dps": 160}}
    r = actuator_check(es, a)[0]
    assert abs(r["need"] - 0.025) < 1e-6 and r["speed_need"] == 480 and "problems" not in r
    weak = actuator_check(es, {"P": {**a["P"], "stall_Nm": 0.04, "rate_dps": 250, "travel": [-100, 0]}})[0]
    assert len(weak["problems"]) == 3                      # torque margin, speed, travel
    assert "error" in actuator_check(es, {"Q": a["P"]})[0]


def test_gear_mesh_catches_jam_inside_backlash():
    """Two spur gears on the right centre distance: phased, they clear by the modelled backlash; turned a tenth of a
    tooth, their teeth overlap by a fraction of a mm3 (far under the general interference tolerance) and jam."""
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from kinematics import gear_mesh
    from pcad import gear_center_distance, spur_gear
    m, za, zb = 1.0, 15, 21
    a = spur_gear(m, za, 6.0)
    cd = gear_center_distance(m, za, zb)
    ok = None
    for phase in (180.0 / zb, 0.0):                                # one of the two half-pitch phasings meshes
        b = bd.Pos(cd, 0, 0) * bd.Rot(0, 0, phase) * spur_gear(m, zb, 6.0)
        g = gear_mesh([("a", a), ("b", b)], [("a", "b")])[0]
        if g["overlap"] == 0:
            ok = phase
            break
    assert ok is not None and g["gap"] > 0.0
    jam = bd.Pos(cd, 0, 0) * bd.Rot(0, 0, ok + 0.1 * 360.0 / zb) * spur_gear(m, zb, 6.0)
    assert gear_mesh([("a", a), ("b", jam)], [("a", "b")])[0]["overlap"] > 0.02


def test_planet_phasing_and_lewis_helpers():
    import math
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from kinematics import gear_mesh
    from pcad import gear_bending_stress, gear_center_distance, planet_angle, ring_gear, spur_gear
    m, zs, zp, zr = 1.0, 15, 21, 57                             # (15 + 57) / 3 = 24: three planets fit
    cd = gear_center_distance(m, zs, zp)
    for sun_angle in (0.0, 7.0):
        sun = bd.Rot(0, 0, sun_angle) * spur_gear(m, zs, 4, backlash=0.1)
        ring = bd.Rot(0, 0, sun_angle * 0) * ring_gear(m, zr, 4, backlash=0.1)
        for psi in (0.0, 120.0):
            pl = bd.Pos(cd * math.cos(math.radians(psi)), cd * math.sin(math.radians(psi)), 0) * bd.Rot(
                0, 0, planet_angle(zs, zp, psi, sun_angle)) * spur_gear(m, zp, 4, backlash=0.1)
            g = gear_mesh([("s", sun), ("p", pl)], [("s", "p")])[0]
            assert g["overlap"] == 0 and g["gap"] > 0.01, (sun_angle, psi, g)
            if sun_angle == 0.0:
                assert gear_mesh([("p", pl), ("r", ring)], [("p", "r")])[0]["overlap"] == 0
    # Lewis: the round-5 sun (m 0.6, z 15, b 10, 0.4 N m over 3 planets, Kv 1.05, Ks 1.2) ~ 21 MPa
    assert abs(gear_bending_stress(0.6, 15, 10, 0.4, 3, 1.05, 1.2) - 21.3) < 0.3


def test_fresh_copies_primitives_and_snap_helpers():
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from kinematics import sweep_motion
    from pcad import _fresh, cantilever_snap
    b = bd.Box(10, 10, 10)
    f = _fresh(b)
    assert f is not b and abs(f.volume - 1000) < 1e-6
    bd.Compound(children=[f])
    assert b.parent is None                                        # the cached original stays in its own assembly
    s = cantilever_snap(2.0, 6, 15, 1.0)                           # round-6 PETG hook: 1.33 %, 6.4 N, 6.8 / 11.9 N
    assert abs(s["strain"] - 0.01333) < 1e-4 and abs(s["insert_N"] - 6.79) < 0.02 and abs(s["remove_N"] - 11.89) < 0.02

    # a 20 mm3 lip through a large lid: under 0.3 % of the lid, but a collision; declared as a snap it is reported
    code = "import build123d as bd\nH = 0.0\nparts = {'lid': bd.Pos(0, 0, 20 + H) * bd.Box(100, 100, 10), " \
           "'base': bd.Box(100, 100, 10) + bd.Pos(0, 0, 11) * bd.Box(2, 5, 6)}\n"

    def run(src):
        ns = {}
        exec(src, ns)
        return list(ns["parts"].items())
    m = {"param": "H", "range": [-6, 0], "steps": 2}
    hit = sweep_motion(code, m, run)
    assert not hit[0]["ok"] and hit[-1]["ok"]                     # at H = -6 the lip is 5 mm into the lid (50 mm3, 0.05 %)
    snap = sweep_motion(code, m, run, snap_pairs=[("base", "lid")])
    assert snap[0]["ok"] and snap[0]["snap"][0]["volume"] > 10


def test_parse_colors_scheme():
    import sys
    sys.path.insert(0, "occ_services")
    from render_mesh import parse_colors
    assert parse_colors({"a": "#ECEAE4", "b": (62, 66, 72.4), "c": "bad"}) == {"a": (236, 234, 228), "b": (62, 66, 72)}


def test_export_mjcf_two_link_arm(tmp_path):
    """A base + two links on nested hinges: the MJCF tree nests the elbow inside the shoulder, masses follow MASSES,
    and MuJoCo's gravity torque at the shoulder equals m g r of everything it carries."""
    import sys
    sys.path.insert(0, "occ_services")
    from cad_bench.export_mjcf import export
    prog = tmp_path / "two_link.py"
    prog.write_text(
        "from build123d import *\n"
        "parts = {'base': Pos(0, 0, -5) * Box(40, 40, 10), 'upper': Pos(50, 0, 20) * Box(100, 10, 10),\n"
        "         'fore': Pos(150, 0, 20) * Box(100, 10, 10)}\n"
        "MASSES = {'base': 500.0, 'upper': 100.0, 'fore': 50.0}\n"
        "JOINTS = [{'part': 'upper', 'carry': ['fore'], 'axis': [[0, 0, 20], [0, 1, 0]], 'range': [-90, 90]},\n"
        "          {'part': 'fore', 'axis': [[100, 0, 20], [0, 1, 0]], 'range': [-120, 120]}]\n")
    rep = export(str(prog), tmp_path / "out")
    xml = (tmp_path / "out" / "two_link.xml").read_text()
    assert rep["joints"] == 2 and xml.index('<body name="fore">') > xml.index('<body name="upper">')
    assert xml.index('<body name="fore">') < xml.index("</body>")            # nested inside upper
    try:
        import mujoco
    except ImportError:
        return
    m = mujoco.MjModel.from_xml_path(rep["xml"])
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    tau = abs(float(d.qfrc_bias[m.jnt_dofadr[m.joint("upper").id]]))
    assert abs(tau - 9.81 * (0.1 * 0.05 + 0.05 * 0.15)) < 1e-3                # 0.1 kg at 50 mm + 0.05 kg at 150 mm


def test_cnc_check_access_and_corners():
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from cnc_check import cnc_report
    blk = bd.Box(60, 40, 20)
    sharp = cnc_report(blk - bd.Pos(0, 0, 5) * bd.Box(40, 20, 12))
    assert not sharp["unreachable"] and len(sharp["sharp_corners"]) == 4 and "+Z" in sharp["setups"]
    ok = cnc_report(blk - bd.Pos(0, 0, 5) * bd.fillet(bd.Box(40, 20, 12).edges().filter_by(bd.Axis.Z), 3))
    assert not ok["sharp_corners"] and not ok["notes"]
    tslot = cnc_report(blk - bd.Pos(0, 0, 8) * bd.Box(40, 6, 6) - bd.Pos(0, 0, 2) * bd.Box(40, 16, 5))
    assert tslot["unreachable"]                                         # a blind T-slot is an undercut


def test_support_margin_standing_robot():
    """Two 40 x 20 feet 60 mm apart (support polygon 40 x 80): a body centred over them is 20 mm inside the long
    edge; shifted 30 mm forward it hangs 10 mm outside."""
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from kinematics import support_margin
    feet = [("foot_l", bd.Pos(0, 30, 2) * bd.Box(40, 20, 4)), ("foot_r", bd.Pos(0, -30, 2) * bd.Box(40, 20, 4))]
    m = {"foot_l": 50.0, "foot_r": 50.0, "body": 400.0}
    ok = support_margin(feet + [("body", bd.Pos(0, 0, 100) * bd.Box(30, 30, 30))], m, ["foot_l", "foot_r"])
    assert abs(ok["margin_mm"] - 20.0) < 0.2 and abs(ok["support_area_mm2"] - 3200) < 1
    tip = support_margin(feet + [("body", bd.Pos(37.5, 0, 100) * bd.Box(30, 30, 30))], m, ["foot_l", "foot_r"])
    assert tip["margin_mm"] < 0                                              # CG at x = 30 > 20: outside


def test_double_mirror_keeps_volume_in_the_sandbox():
    # build123d 0.13 reads a twice-mirrored part (a compound in a compound) as volume 0; the runner patches it
    import occ_runner
    from build123d import Box, Location, Plane, mirror
    occ_runner._fix_compound_volume()
    p = Box(10, 10, 10).moved(Location((20, 5, 0)))
    assert abs(mirror(mirror(p, about=Plane.YZ), about=Plane.XZ).volume - 1000) < 1e-6


def test_stance_torque_one_leg_holds_the_body():
    # a 1 kg body 50 mm beside an ankle axis (Y) standing on one foot: the ankle holds 1 kg x 9.81 x 0.05 = 0.49 N m
    import occ_runner
    mass = {"cg": [50.0, 0, 100], "parts": {"body": {"g": 1000.0, "cg": [50.0, 0, 100]},
                                            "foot": {"g": 0.001, "cg": [0.0, 0, 5]}}}
    joints = [{"name": "ankle", "part": "foot", "axis": [[0, 0, 10], [0, 1, 0]]}]
    st = occ_runner._stance_torques({"cases": {"one": ["foot"]}}, joints, mass)
    assert abs(st["worst"]["ankle"][0] - 0.4905) < 1e-3


def test_actuator_cross_coupling_is_flagged():
    from kinematics import actuator_check
    ent = [{"param": "PITCH", "value": v, "outputs": {"hp": -90 + 2.7 * v, "hy": -90.0}} for v in (-8, 0, 8)]
    ent += [{"param": "YAW", "value": v, "outputs": {"hp": -90 + 0.9 * v, "hy": -90 + 2.7 * v}} for v in (-8, 0, 8)]
    acts = {p: {"output": o, "stall_Nm": 0.176, "load_Nm": 0.01} for p, o in (("PITCH", "hp"), ("YAW", "hy"))}
    rows = {r["param"]: r for r in actuator_check(ent, acts)}
    assert "YAW" in rows["PITCH"].get("coupling", {}) and not rows["YAW"].get("coupling")
    acts["PITCH"]["coupled"] = True
    assert not {r["param"]: r for r in actuator_check(ent, acts)}["PITCH"].get("coupling")


def test_structure_fea_matches_beam_theory():
    # 10 x 10 x 100 mm 6061 cantilever, 100 N at the tip: root stress 60 MPa, tip deflection 0.58 mm (beam theory)
    pytest.importorskip("skfem")
    from build123d import Box, Pos
    from structure import solve_case
    r = solve_case(Pos(50, 0, 0) * Box(100, 10, 10), {"material": "6061-T6", "fixed": [{"box": [[-0.01, -9, -9], [0.01, 9, 9]]}],
                   "loads": [{"at": [100, 0, 0], "r": 7.5, "force": [0, 0, -100]}], "safety": 5}, pitch=1.25)
    assert 50 < r["vm_peak_MPa"] < 66 and 0.48 < r["deflection_mm"] < 0.62
    assert r.get("problems")                      # 57 MPa x 5 > 276 yield


def test_structure_names_a_point_support_as_the_likely_cause():
    """a part held by a tiny sphere peaks at the sphere, far above the rest: the message says it is probably the
    support (a bike rack's pivot read 292 MPa where the part sees ~10), while a clamped face's root stress is not"""
    pytest.importorskip("skfem")
    from build123d import Box, Pos
    from structure import solve_case
    bar = Pos(50, 0, 0) * Box(100, 20, 6)
    r = solve_case(bar, {"material": "6061-T6", "fixed": [{"at": [2, 0, 0], "r": 1.0}, {"at": [2, 8, 0], "r": 1.0}],
                         "loads": [{"at": [100, 0, 0], "r": 6, "force": [0, 0, -40]}], "safety": 2}, pitch=1.5)
    if r.get("problems"):
        assert r.get("support_artefact") and "probably the support" in r["problems"][-1]
    assert r.get("support_artefact")


def test_structure_meshes_a_thin_shell_finely():
    # a thin strip, 400 x 100 x 4 mm: only occupied voxels are meshed, so a case's pitch gives it 3 cells through its
    # thickness (the whole-box grid capped the pitch at 1/60 of the smallest extent). As a cantilever with 20 N at
    # the tip: 4 F L^3 / (E b t^3) = 11.6 mm (6061). (This test once read 4.6 here and passed: the old voxels made the
    # 4 mm plate 5.2 mm thick)
    pytest.importorskip("skfem")
    from build123d import Box, Pos
    from structure import solve_case
    case = {"material": "6061-T6", "fixed": [{"box": [[-0.01, -60, -9], [0.01, 60, 9]]}],
            "loads": [{"at": [400, 0, 0], "r": 3.0, "force": [0, 0, -20]}], "pitch": 1.3, "max_cells": 200_000}
    r = solve_case(Pos(200, 0, 0) * Box(400, 100, 4), case)
    assert r["pitch_mm"] <= 1.35 and 9.8 < r["deflection_mm"] < 13.5


def test_structure_refines_a_wall_too_thin_to_bend():
    # 300 x 100 x 4 mm strip as a cantilever, 10 N at the tip (beam theory: 4 F L^3 / (E b t^3) = 2.45 mm). A small
    # cell budget gives the wall under 2 cells, which bend far too stiffly; the solver measures that and meshes again
    pytest.importorskip("skfem")
    from build123d import Box, Pos
    from structure import solve_case
    case = {"material": "6061-T6", "fixed": [{"box": [[-0.01, -60, -9], [0.01, 60, 9]]}],
            "loads": [{"at": [300, 0, 0], "r": 3.0, "force": [0, 0, -10]}], "max_cells": 8000}
    r = solve_case(Pos(150, 0, 0) * Box(300, 100, 4), case)
    assert r["refined_from"]["wall_cells"]["median"] < 3 <= r["wall_cells"]["median"]
    assert r["refined_from"]["deflection_mm"] < 0.95 * r["deflection_mm"] and 2.0 < r["deflection_mm"] < 3.0


def test_structure_keeps_a_wall_thickness_between_whole_cells():
    # the same strip at a pitch that does not divide its 4 mm (1.33: trimesh's own voxel grid made it 5.3 mm thick and
    # the deflection 0.96 mm, 60 % low): cells classified on the part's grid and weighted by how full they are
    pytest.importorskip("skfem")
    from build123d import Box, Pos
    from structure import solve_case
    case = {"material": "6061-T6", "fixed": [{"box": [[-0.01, -60, -9], [0.01, 60, 9]]}],
            "loads": [{"at": [300, 0, 0], "r": 3.0, "force": [0, 0, -10]}]}
    r = solve_case(Pos(150, 0, 0) * Box(300, 100, 4), case, pitch=1.33)
    assert 2.0 < r["deflection_mm"] < 2.7                    # beam theory 2.45


def test_bolt_pattern_tension_from_moment():
    # 6 x M3 on a 20 mm circle, 15.7 N m about Y: the bolts at z = +-8.66 carry M z / sum(z^2) = 15700 x 8.66 / 300 = 453 N
    import math
    from structure import bolt_report
    pts = [[0, 10 * math.cos(math.radians(60 * i)), 10 * math.sin(math.radians(60 * i))] for i in range(6)]
    r = bolt_report([{"name": "flange", "at": pts, "axis": [1, 0, 0], "size": "M3", "tapped_in": "6061-T6",
                      "engagement_mm": 4.5, "moment": [0, 15.7, 0]}])[0]
    assert abs(r["tension_max_N"] - 453.2) < 1 and not r.get("problems")


def test_joint_reaction_against_bearing_rating():
    # 1 kg at 100 mm from a horizontal axis along X (the arm points along Y): tilting moment about the axis point is 0
    # (the moment is along the axis: drive torque), radial = 9.81 N; a 2 kg payload 50 mm along the axis tilts it
    import occ_runner
    mass = {"parts": {"link": {"g": 1000.0, "cg": [0, 100.0, 0]}}}
    j = [{"name": "j", "part": "link", "axis": [[0, 0, 0], [1, 0, 0]], "rating": {"radial_N": 100, "moment_Nm": 1.0},
          "load_factor": 1.0}]
    r = occ_runner._joint_reactions(j, mass, {"EXTERNAL_LOADS": [{"part": "link", "at": [50, 0, 0], "force": [0, 0, -19.62]}]})[0]
    assert abs(r["radial_N"] - 29.43) < 0.05 and abs(r["moment_Nm"] - 0.981) < 0.005 and not r.get("problems")


def test_bolts_single_bolt_moment_and_imperial_wood():
    from structure import bolt_report
    one = bolt_report([{"name": "tripod", "at": [[0, 0, 0]], "axis": [0, 0, 1], "size": "3/8-16", "tapped_in": "6061-T6",
                        "force": [0, 0, -30], "moment": [2, 0, 0]}])[0]
    assert one["unresisted_moment_Nm"] == 2.0 and one.get("problems")
    wood = bolt_report([{"name": "stud", "at": [[0, 0, 0], [0, 40, 0]], "axis": [1, 0, 0], "size": "#10-24",
                         "tapped_in": "softwood", "engagement_mm": 35, "force": [0, 0, -300]}])[0]
    assert wood["pullout_N"] and wood["shear_max_N"] == 150.0 and "error" not in wood


def test_structure_flags_tension_across_print_layers():
    pytest.importorskip("skfem")
    from build123d import Box, Pos
    from structure import solve_case
    beam = Pos(50, 0, 0) * Box(100, 10, 10)
    case = {"material": "PLA", "fixed": [{"box": [[-0.01, -9, -9], [0.01, 9, 9]]}],
            "loads": [{"at": [100, 0, 0], "r": 7.5, "force": [0, 0, -50]}], "safety": 1.5}
    along = solve_case(beam, dict(case, build_dir=[0, 0, 1]), pitch=1.25)    # layers stacked in z: bending along them
    across = solve_case(beam, dict(case, build_dir=[1, 0, 0]), pitch=1.25)   # printed standing up: bending opens layers
    assert across["across_layers_MPa"] > 5 * along["across_layers_MPa"] and across.get("problems")


def test_stance_single_foot_cg_outside_is_flagged():
    import occ_runner
    mass = {"cg": [0.0, 0.0, 100.0], "parts": {"body": {"g": 1000.0, "cg": [0.0, 0.0, 100.0]},
                                               "foot": {"g": 10.0, "cg": [0.0, 40.0, 5.0]}}}
    joints = [{"name": "ankle", "part": "foot", "axis": [[0, 40, 10], [1, 0, 0]]}]
    fp = {"foot": [(-20, 30), (20, 30), (20, 50), (-20, 50)]}           # the foot patch is 30..50 mm off the CG
    st = occ_runner._stance_torques({"cases": {"one": ["foot"]}}, joints, mass, footprints=fp)
    assert st.get("unstable") == ["one"] and st["cg_margin_mm"]["one"] == -30.0


def test_stacked_plates_a_hairline_apart_are_flagged():
    from build123d import Box, Pos
    from form_check import stacked_faces
    base = Pos(0, 0, 2) * Box(60, 40, 4)
    near = Pos(5, 0, 4 + 1.0 + 2) * Box(50, 40, 4)        # 1 mm above: reads as one doubled plate
    far = Pos(5, 0, 4 + 4.0 + 2) * Box(50, 40, 4)         # 4 mm reveal: deliberate
    seated = Pos(5, 0, 4 + 2) * Box(50, 40, 4)            # touching: a mate
    assert stacked_faces([("a", base), ("b", near)])[0]["gap_mm"] == 1.0
    assert not stacked_faces([("a", base), ("b", far)]) and not stacked_faces([("a", base), ("b", seated)])
    for eps in (-1e-12, 1e-12):                           # exactly at the 0.5 mm bound: a fit, whatever the last digit
        fit = Pos(5, 0, 4 + 0.5 + eps + 2) * Box(50, 40, 4)
        assert not stacked_faces([("a", base), ("b", fit)])


def test_bought_part_poking_through_an_opening_is_flagged():
    from build123d import Box, Pos
    from form_check import connector_clearance, pass_through
    plate = Box(60, 40, 4) - Pos(0, 0, 0) * Box(12, 14, 6)                 # floor z -2..2 with a slot
    motor = Pos(0, 0, 32) * Box(40, 30, 60)                                # stands on the plate
    conn = Pos(0, 0, -1) * Box(10, 12, 6)                                  # connector block: 2 mm below the plate
    body = motor + conn
    r = pass_through([("frame", plate), ("motor", body)], bought=["motor"])
    assert len(r) == 1 and r[0]["depth_mm"] == 2.0 and r[0]["normal"] == [0.0, 0.0, -1.0]
    assert not pass_through([("frame", plate), ("motor", body)], bought=["motor"], allowed=[("motor", "frame")])
    horn = Pos(0, 0, -5) * Box(20, 20, 2)                                  # it drives something out there: fine
    assert not pass_through([("frame", plate), ("motor", body), ("horn", horn)], bought=["motor"])
    c = connector_clearance([("frame", plate), ("motor", body)],
                            [{"part": "motor", "at": [-5, 0, -1], "dir": [-1, 0, 0], "d": 3, "length": 10}])
    assert c[0]["blocked_by"] and c[0]["blocked_by"][0]["part"] == "frame"   # the plug runs into the floor


class _ScriptedStream:
    def __init__(self, msg):
        self.msg = msg

    async def __aenter__(self):
        return self

    async def __aexit__(self, *a):
        return False

    async def get_final_message(self):
        return self.msg


class _AgentBeta:
    """Scripted agent turns: each reply is a list of ("text", str) / ("tool", name, input)."""
    def __init__(self, turns):
        self.turns, self.calls = list(turns), []

    def stream(self, **kw):
        self.calls.append({**kw, "messages": list(kw["messages"])})      # the loop keeps appending to its list
        blocks = [SimpleNamespace(type="text", text=b[1]) if b[0] == "text" else
                  SimpleNamespace(type="tool_use", id=f"t{len(self.calls)}_{k}", name=b[1], input=b[2])
                  for k, b in enumerate(self.turns.pop(0))]
        stop = "tool_use" if any(b.type == "tool_use" for b in blocks) else "end_turn"
        return _ScriptedStream(SimpleNamespace(content=blocks, stop_reason=stop))


def test_electrical_budget_ratings_and_schematic():
    from electrical import report, schematic
    decl = {"components": {
        "bat": {"kind": "battery", "cells": 4, "capacity_mAh": 1000, "c_cont": 50, "c_burst": 100},
        "xt": {"kind": "connector", "type": "XT30"},
        "esc": {"kind": "esc", "v_in": [7, 18], "channels": 1, "cont_A": 30, "burst_A": 40},
        "m": {"kind": "motor", "max_A": 35, "avg_A": 10},
        "reg": {"kind": "regulator", "v_in": [7, 26], "v_out": 5.0, "max_A": 1.0},
        "cam": {"kind": "load", "v_in": [4.5, 5.5], "A": 1.5}},
        "wires": [{"from": "bat", "to": "xt", "gauge": "14AWG", "length_mm": 100},
                  {"from": "xt", "to": "esc", "gauge": "14AWG", "length_mm": 50},
                  {"from": "esc", "to": "m", "gauge": "22AWG", "length_mm": 80, "kind": "phase"},
                  {"from": "xt", "to": "reg", "gauge": "26AWG"}, {"from": "reg", "to": "cam", "gauge": "26AWG"}]}
    r = report(decl)
    txt = " | ".join(r["problems"])
    assert "XT30" in txt and "regulator 'reg'" in txt and "(22 AWG)" in txt and "accepts 7-18 V" not in txt
    assert r["battery"]["peak_A"] > 35 and r["battery"]["est_minutes"] > 0
    decl["components"]["bat"]["limit_A"] = 20                  # a firmware current limit caps the whole tree
    assert report(decl)["battery"]["peak_A"] == 20.0
    assert schematic(report(decl), "t") is not None


def test_play_budget_goes_through_the_drive_ratio():
    from precision import play_report
    acts = [{"param": "PITCH", "ratio": [4.0, 4.5]}]
    play = [{"param": "PITCH", "limit": 0.3, "sources": [
        {"name": "servo", "actuator": 0.4},                                   # 0.4 / 4 = 0.1 deg
        {"name": "links", "linear_mm": 0.1, "arm_mm": 34.0},                   # atan(0.1 / 34) = 0.168 deg
        {"name": "pins", "clearance_mm": 0.05, "span_mm": 46.0}]}]              # 0.062 deg
    r = play_report(play, acts)[0]
    assert abs(r["worst"] - 0.331) < 0.002 and "problems" in r and "links" in r["problems"][0]
    play[0]["limit"] = 0.4
    assert "problems" not in play_report(play, acts)[0]


def test_play_counts_cross_coupling_unless_compensated():
    from precision import play_report
    acts = [{"param": "PITCH", "ratio": [4.0, 4.5], "coupling_drift": {"YAW": 0.1}}]
    play = [{"param": "PITCH", "limit": 0.25, "sources": [{"name": "servo", "actuator": 0.8}]}]   # 0.8 / 4 = 0.2 deg
    r = play_report(play, acts)[0]
    assert abs(r["worst"] - 0.3) < 1e-6 and "problems" in r                 # the 0.1 deg coupling is counted
    play[0]["compensated"] = ["YAW"]
    r = play_report(play, acts)[0]
    assert abs(r["worst"] - 0.2) < 1e-6 and "problems" not in r             # listed, not counted
    assert any(x.get("coupling") == 0.1 for x in r["sources"])


def test_require_checks_outputs_per_pose():
    from requirements import check
    motion = [{"param": "T", "value": 0.0, "outputs": {"squeeze": 0.2}}, {"param": "T", "value": 90.0, "outputs": {"squeeze": -0.8}}]
    req = [{"output": "squeeze", "min": 0.1, "when": {"T": 0}}, {"output": "squeeze", "max": 0.0, "when": {"T": 90}}]
    assert all("problems" not in r for r in check(req, motion, {"squeeze": 0.2}))
    bad = check([{"output": "squeeze", "min": 0.1}], motion, None)[0]     # every pose: the open one fails
    assert "T = 90" in bad["problems"][0]
    assert "problems" not in check([{"output": "squeeze", "min": 0.1, "any": True}], motion, None)[0]
    assert "no pose" in check([{"output": "missing", "min": 0}], motion, None)[0]["problems"][0]


def test_boards_ports_mounting_removal_and_rf():
    from build123d import Align, Box, Cylinder, Part, Pos
    from boards import board, board_report
    pi = Pos(0, 0, 10) * board("rpi4")
    standoffs = Part()
    for x, y in [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]:
        standoffs += Pos(x, y, 0) * Cylinder(2.5, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
    wall = Pos(11.2, -20, 13) * Box(30, 4, 20)                  # in front of the USB-C power port
    rep = board_report([("pi", pi), ("standoffs", standoffs), ("wall", wall)])[0]
    assert rep["mount"]["held"] == 4
    assert any("usb-c power" in p and "'wall'" in p for p in rep["problems"])
    rep = board_report([("pi", pi), ("standoffs", standoffs)])[0]
    assert rep["problems"] == []
    rep = board_report([("pi", pi), ("two", Pos(3.5, 3.5, 0) * Cylinder(2.5, 10, align=(Align.CENTER, Align.CENTER, Align.MIN)))])[0]
    assert any("held at 1 of its 4" in p for p in rep["problems"])
    bat = board("lipo_2s_5000")                                  # removal along +z blocked by a lid, not by its strap
    lid = Pos(69, 23.5, 40) * Box(150, 60, 3)
    strap = Pos(69, 23.5, 26) * Box(20, 60, 2)
    rep = board_report([("bat", bat), ("lid", lid), ("strap", strap), ("floor", Pos(69, 23.5, -1) * Box(150, 60, 2))],
                       {"bat": {"remove": [0, 0, 1], "retainers": ["strap"]}})[0]
    assert rep["removal"]["blocked_by"][0]["part"] == "lid" and len(rep["removal"]["blocked_by"]) == 1
    esp = board("esp32_devkit")                                  # metal near the antenna fails, plastic does not
    plate = Pos(58, 14, 6) * Box(8, 30, 2)
    for mat, bad in (("aluminium 6061", True), ("PETG", False)):
        rep = board_report([("esp", esp), ("plate", plate)], None, {"plate": mat})[0]
        assert any("antenna" in p for p in rep["problems"]) == bad


def test_board_air_path_needs_an_open_grille():
    from build123d import Align, Box, Cylinder, Part, Pos
    from boards import board, board_report
    fan = board("fan_40")
    solid = Pos(20, 20, 11) * Box(44, 44, 2)
    grille = solid - Pos(20, 20, 11) * Cylinder(18.5, 4)
    base = Pos(20, 20, -9) * Box(44, 44, 2) - Pos(20, 20, -9) * Cylinder(18.5, 4)
    bosses = Part()
    for x, y in [(4, 4), (36, 4), (4, 36), (36, 36)]:
        bosses += Pos(x, y, -8) * Cylinder(3, 8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bad = board_report([("fan", fan), ("top", solid), ("base", base), ("bosses", bosses)])[0]
    assert any("exhaust" in p for p in bad["problems"])
    ok = board_report([("fan", fan), ("top", grille), ("base", base), ("bosses", bosses)])[0]
    assert ok["problems"] == []


def test_thermal_sealed_box_overheats_and_softens_petg():
    from build123d import Align, Box, Cylinder, Part, Pos
    from boards import board
    from thermal import thermal_report
    jet = Pos(0, 0, 5) * board("jetson_nano")
    box = Pos(50, 40, 0) * Box(110, 90, 60, align=(Align.CENTER, Align.CENTER, Align.MIN))
    box -= Pos(50, 40, 2) * Box(106, 86, 56, align=(Align.CENTER, Align.CENTER, Align.MIN))
    th = thermal_report([("jetson", jet), ("box", box)], {"zones": [{"name": "box", "walls": ["box"]}]}, None,
                        {"box": "PETG"})
    assert th["zones"][0]["sealed"] and th["zones"][0]["air_c"] > 70
    assert any("'jetson'" in p for p in th["problems"]) and any("softens" in p for p in th["problems"])
    lied = thermal_report([("jetson", jet), ("box", box)],      # declared vents that are not cut are caught
                          {"zones": [{"name": "box", "walls": ["box"], "fan_cfm": 10, "vent_mm2": 2000}]}, None,
                          {"box": "PETG"})
    assert any("declares 2000 mm2" in p for p in lied["problems"])
    for k in range(4):
        box -= Pos(20 + k * 20, -5, 30) * Box(12, 12, 40)        # four 12 x 40 slots in the front wall: 1920 mm2
    vented = thermal_report([("jetson", jet), ("box", box)],
                            {"zones": [{"name": "box", "walls": ["box"], "fan_cfm": 10, "vent_mm2": 1900}]}, None,
                            {"box": "PETG"})
    assert vented["problems"] == [], vented["problems"]


def test_drive_path_needs_a_positive_connection():
    from build123d import Align, Box, Cylinder, Pos
    from function_check import drive_report
    from pcad import d_bore_cut, d_shaft
    shaft = d_shaft(6, 40, 0.5, 15, 25)
    round_hub = Pos(0, 0, 15) * (Cylinder(10, 10) - Cylinder(3, 12))
    round_hub = Pos(0, 0, 5) * round_hub
    d_hub = Pos(0, 0, 15) * (Pos(0, 0, 5) * Cylinder(10, 10) - d_bore_cut(6, 10, 0.5))
    plain = Cylinder(3, 40, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bad = drive_report([("shaft", plain), ("hub", round_hub)], [{"path": ["shaft", "hub"]}])[0]
    assert bad["problems"] and "round on round" in bad["problems"][0]
    ok = drive_report([("shaft", shaft), ("hub", d_hub)], [{"path": ["shaft", "hub"]}])[0]
    assert ok["problems"] == [], ok
    apart = drive_report([("shaft", shaft), ("hub", Pos(30, 0, 0) * Box(5, 5, 5))], [{"path": ["shaft", "hub"]}])[0]
    assert "do not touch" in apart["problems"][0]


def test_wheels_need_tyre_tread_bearing_and_retention():
    from build123d import Align, Cylinder, Pos, Rot
    from function_check import wheel_report
    from pcad import ball_bearing, hex_nut, rc_wheel
    axle = Pos(0, -40, 32.5) * Rot(-90, 0, 0) * Cylinder(3, 80, align=(Align.CENTER, Align.CENTER, Align.MIN))
    plain = Pos(0, 10, 32.5) * Rot(-90, 0, 0) * Cylinder(32.5, 26, align=(Align.CENTER, Align.CENTER, Align.MIN))
    plain -= axle
    r = wheel_report([("axle", axle), ("wheel_a", plain)], materials={"wheel_a": "PLA"}, traction={"surface": "carpet"})
    txt = " ".join(r["problems"])
    assert "no tyre" in txt and "no bearing" in txt and "Nothing holds" in txt
    w = rc_wheel(drive="bearing", bearing="686")
    at = Pos(0, 10, 32.5) * Rot(-90, 0, 0)
    parts = [("axle", axle), ("wheel_a", at * w["rim"]), ("tire_a", at * w["tire"]),
             ("bearing_a", at * ball_bearing("686", detailed=False)),
             ("bearing_b", at * Pos(0, 0, 21) * ball_bearing("686", detailed=False)),
             ("nut_a", at * Pos(0, 0, 26) * hex_nut("M6"))]
    r = wheel_report(parts, materials={"tire_a": "rubber", "wheel_a": "nylon"}, traction={"surface": "carpet"})
    assert r["problems"] == [], r["problems"]
    slick = rc_wheel(drive="bearing", bearing="686", tread_n=0)
    parts[2] = ("tire_a", at * slick["tire"])
    r = wheel_report(parts, materials={"tire_a": "rubber"}, traction={"surface": "carpet"})
    assert any("smooth band" in p for p in r["problems"])
    assert wheel_report(parts, materials={"tire_a": "rubber"}, traction={"surface": "floor"})["problems"] == []


def test_attachment_needs_fasteners_not_contact():
    from build123d import Box, Pos
    from function_check import attachment_report
    from pcad import socket_head_screw
    base = Pos(0, 0, -2.5) * Box(60, 60, 5)
    block = Pos(0, 0, 5) * Box(20, 20, 10)
    other = Pos(25, 0, 2) * Box(4, 4, 4)
    r = attachment_report([("base", base), ("block", block), ("other", other)], root="base")
    assert set(r["loose"]) == {"block", "other"}
    from build123d import Cylinder
    screw = Pos(0, 0, 10) * socket_head_screw("M3", 15, thread="pilot")     # head on the block, shank 5 into the base
    block2 = block - Pos(0, 0, 5) * Cylinder(1.7, 12)                         # clearance hole
    base2 = base - Pos(0, 0, -2.5) * Cylinder(1.25, 6)                        # pilot hole the shank threads into
    r = attachment_report([("base", base2), ("block", block2), ("other", other), ("screw_1", screw)],
                          joins=[["other", "base", "glue"]], root="base")
    assert r["loose"] == [], r


def test_motion_integrity_rigid_links_and_joints():
    from build123d import Box, Pos
    from function_check import integrity_fn
    base = [("frame", Box(10, 10, 10)), ("link", Pos(15, 0, 0) * Box(20, 2, 2)), ("arm", Pos(26, 0, 0) * Box(2, 2, 2))]
    fn = integrity_fn(base, [["link", "arm"]])
    assert fn(base) == {}
    stretched = [base[0], ("link", Pos(16, 0, 0) * Box(22, 2, 2)), ("arm", Pos(28, 0, 0) * Box(2, 2, 2))]
    assert fn(stretched)["deformed"][0]["part"] == "link"                     # a link rebuilt longer in a pose
    apart = [base[0], ("link", Pos(15, 0, 3) * Box(20, 2, 2)), ("arm", Pos(26, 0, 0) * Box(2, 2, 2))]
    assert fn(apart)["separated"][0]["a"] == "link"                          # a joint that comes open
    assert "deformed" not in integrity_fn(base, [], flex=["link"])(stretched)


def test_ball_joint_needs_a_socket_past_the_equator():
    from build123d import Align, Cylinder, Pos, Rot, Sphere
    from function_check import ball_joint_report
    from pcad import ball_stud, ball_stud_height, rod_end
    stud = Pos(0, 0, -ball_stud_height()) * ball_stud()
    ok = ball_joint_report([("cup", rod_end()), ("stud", stud)], [["cup", "stud", "ball joint"]])[0]
    assert ok["ok"] and ok["socket_cover"] > 0.5
    stick = Pos(2.4, 0, 0) * Rot(0, 90, 0) * Cylinder(1.5, 30, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bad = ball_joint_report([("stick", stick), ("ball", Sphere(2.4))], [["stick", "ball", "ball link"]])[0]
    assert not bad["ok"] and "not a ball joint" in bad["problem"]


def test_electrical_actuators_must_be_commanded():
    from electrical import report
    comps = {"battery": {"kind": "battery", "cells": 2, "chem": "lipo", "capacity_mAh": 5000, "c_cont": 50, "c_burst": 100},
             "esc": {"kind": "esc", "v_in": [5, 13], "channels": 1, "cont_A": 60, "burst_A": 380},
             "motor": {"kind": "motor", "v_in": [5, 9], "avg_A": 10, "max_A": 30},
             "bec": {"kind": "regulator", "v_in": [6, 26], "v_out": 5.0, "max_A": 5, "eff": 0.9},
             "servo": {"kind": "load", "v_in": [4.8, 6], "A": 0.2, "max_A": 1.0, "actuator": True},
             "mcu": {"kind": "load", "v_in": [4.5, 5.5], "A": 0.1}}
    power = [{"from": "battery", "to": "esc", "gauge": "12AWG", "length_mm": 80},
             {"from": "esc", "to": "motor", "gauge": "14AWG", "length_mm": 80, "kind": "phase"},
             {"from": "battery", "to": "bec", "gauge": "18AWG", "length_mm": 80},
             {"from": "bec", "to": "servo", "gauge": "22AWG", "length_mm": 200},
             {"from": "bec", "to": "mcu", "gauge": "22AWG", "length_mm": 100}]
    probs = report({"components": comps, "wires": power})["problems"]
    assert any("'esc' is never commanded" in p for p in probs) and any("'servo' is never commanded" in p for p in probs)
    signals = [{"from": "mcu", "to": "esc", "kind": "signal"}, {"from": "mcu", "to": "servo", "kind": "signal"}]
    assert not any("commanded" in p for p in report({"components": comps, "wires": power + signals})["problems"])


def test_electrical_charge_input_is_outside_the_load_tree():
    from electrical import report
    comps = {"battery": {"kind": "battery", "cells": 6, "chem": "lipo", "capacity_mAh": 3000, "c_cont": 25, "c_burst": 50},
             "xt60": {"kind": "connector", "type": "XT60"},
             "motor": {"kind": "load", "v_in": [18, 30], "A": 10, "max_A": 55},
             "pads": {"kind": "connector", "type": "dock pads", "cont_A": 5, "burst_A": 8},
             "xt30": {"kind": "connector", "type": "XT30"}}
    power = [{"from": "battery", "to": "xt60", "gauge": "12AWG", "length_mm": 80},
             {"from": "xt60", "to": "motor", "gauge": "12AWG", "length_mm": 80}]
    charge = [{"from": "pads", "to": "xt30", "gauge": "18AWG", "length_mm": 300, "kind": "charge", "A": 4.0},
              {"from": "xt30", "to": "xt60", "gauge": "18AWG", "length_mm": 12, "kind": "charge", "A": 4.0}]
    r = report({"components": comps, "wires": power + charge})
    assert not r["problems"], r["problems"]                   # the 55 A motor peak does not land on the charge path
    assert any(w.get("kind") == "charge" and w["peak_A"] == 4.0 for w in r["wires"])
    hot = [dict(w, A=20.0) for w in charge]
    probs = report({"components": comps, "wires": power + hot})["problems"]
    assert any("charge wire pads -> xt30" in p for p in probs) and any("connector 'pads'" in p for p in probs)


def test_pca9685_catalogue_entry_and_build_cache():
    from boards import board, info
    import pcad
    pca = info("pca9685")
    assert pca["verified"] and pca["pcb"] == (62.23, 25.4, 1.57) and len(pca["holes"]) == 4
    bb = board("pca9685").bounding_box()
    assert abs(bb.size.X - 62.23) < 0.01 and bb.max.Z > 10.0
    a = pcad.socket_head_screw("M3", 10, thread="pilot")
    a.label = "mine"
    b = pcad.socket_head_screw("M3", 10, thread="pilot")
    assert b is not a and b.label != "mine" and abs(a.volume - b.volume) < 1e-6   # a fresh copy, same geometry


def test_cable_part_and_unrouted_wire_check():
    import math
    import build123d as bd
    import pcad
    from electrical import route_report
    route = [(0, 0, 0), (0, 0, 30), (0, 0, 50), (10, 3, 60), (40, 3, 60)]     # a straight-through point, then bends
    c = pcad.cable(route, 2.8)
    assert c.is_valid and c.volume > 0.9 * math.pi * 1.4 ** 2 * 90
    assert pcad.cable_length(route) % 5 == 0 and pcad.cable_length(route) >= 75
    block = bd.Pos(25, 3, 60) * bd.Box(4, 4, 4)
    decl = {"components": {"b": {"kind": "battery", "part": "bat"}, "l": {"kind": "load", "part": "lamp"}},
            "wires": [{"from": "b", "to": "l", "gauge": "24AWG", "length_mm": 120, "route": route, "cable": "cab",
                       "od_mm": 2.8},
                      {"from": "b", "to": "l", "gauge": "24AWG", "length_mm": 300},          # not routed
                      {"from": "b", "to": "l", "gauge": "24AWG", "length_mm": 20}]}          # a short jumper: fine
    rep = route_report([("cab", c), ("block", block)], decl)
    routed = [r for r in rep if "hits" in r]
    assert routed and [h["part"] for h in routed[0]["hits"]] == ["block"]            # its own cable is not a hit
    assert [r["declared_mm"] for r in rep if r.get("unrouted")] == [300.0]
    # PCB copper ("kind": "trace") is never routed, but it powers what it feeds and is sized by its gauge
    from electrical import report
    decl = {"components": {"bat": {"kind": "battery", "cells": 6, "capacity_mAh": 3000, "c_cont": 45, "c_burst": 90},
                           "m": {"kind": "load", "A": 1.0, "max_A": 30.0, "v_in": [18, 30]}},
            "wires": [{"from": "bat", "to": "m", "gauge": "24AWG", "length_mm": 120, "kind": "trace"}]}
    assert not route_report([], decl)
    probs = report(decl)["problems"]
    assert not any("not powered" in p for p in probs) and any("24AWG" in p or "24 AWG" in p for p in probs)


def test_ribbon_is_one_strip_folded_along_its_route():
    import build123d as bd
    import pcad
    # on a deck, a sideways turn, up over an edge and down into a connector (an FFC to a Pi 5's MIPI port)
    route = [(0, 0, 0.2), (60, 0, 0.2), (60, -50, 0.2), (80, -50, 0.2), (80, -50, 25), (40, -50, 25), (40, -50, 12)]
    r = pcad.ribbon(route, width=11.0, thickness=0.3)
    assert r.is_valid and len(r.solids()) == 1
    L = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
    assert 0.8 * 11.0 * 0.3 * L < r.volume < 1.02 * 11.0 * 0.3 * L          # the bends cut the corners a little
    bb = r.bounding_box()
    assert bb.min.Z > 0.0 and abs(bb.max.Z - 25.15) < 0.1                    # it lies on the deck, never through it
    assert abs(bb.max.Y - 5.5) < 0.1                                         # 11 mm wide, flat on the deck at the start
    with pytest.raises(ValueError):
        pcad.ribbon([(0, 0, 0), (0, 0, 0)])


def test_lamp_electronics_catalogue_parts():
    import math
    import build123d as bd
    from boards import board, info
    for m in ("cell_18650", "holder_18650_keystone1042", "usb_c_gct_usb4105", "jst_xh_2p_vertical",
              "encoder_alps_ec11e_sw"):
        assert board(m).volume > 0
    assert info("holder_18650_keystone1042")["verified"] and not info("encoder_alps_ec11e_sw")["verified"]
    enc = board("encoder_alps_ec11e_sw")
    shaft = enc & (bd.Pos(6.0, 6.25, 16.0) * bd.Box(8, 8, 2))                        # a 2 mm slice of the shaft
    seg = 9 * math.acos(0.5) - 1.5 * math.sqrt(9 - 1.5 ** 2)                          # 6 mm shaft, 4.5 across the flat
    assert abs(shaft.volume - 2 * (math.pi * 9 - seg)) < 0.2
    hb = board("holder_18650_keystone1042").bounding_box()
    assert abs(hb.size.X - 86.4) < 0.01 and abs(hb.min.Z + 3.53) < 0.01


def test_catalogue_masses_reach_the_mujoco_export(tmp_path):
    """the MuJoCo export gives catalogue electronics their catalogue mass, as the runner does"""
    from boards import info
    prog = tmp_path / "bat.py"
    prog.write_text(
        "from build123d import *\nfrom boards import board\n"
        "parts = {'base': Box(200, 60, 10), 'battery': Pos(-53, -17, 5) * board('lipo_3s_2200'),\n"
        "         'arm': Pos(120, 0, 0) * Box(40, 10, 10)}\n"
        "JOINTS = [{'name': 'j', 'part': 'arm', 'axis': [[100, 0, 0], [0, 1, 0]], 'range': [-10, 10]}]\n"
        "DENSITY = {'base': 1.0, 'arm': 1.0}\nresult = Compound(children=list(parts.values()))\n")
    import subprocess
    import sys as _sys
    import json as _json
    out = subprocess.run([_sys.executable, "-m", "cad_bench.export_mjcf", str(prog), str(tmp_path / "mj")],
                         capture_output=True, text=True).stdout
    js = _json.loads(out[out.index("{"):])
    expect = (200 * 60 * 10 + 40 * 10 * 10) / 1000.0 + info("lipo_3s_2200")["mass_g"]
    assert abs(js["mass_kg"] * 1000 - expect) < 1.0


def test_cable_merges_near_coincident_points():
    import pcad
    # a posed route can carry two points microns apart: the leg between them takes no fillet
    route = [(0, 0, 0), (0, 0, 20), (8, 0, 30), (8.01, 0.005, 30.01), (8, 0, 50), (20, 0, 60)]
    c = pcad.cable(route, 0.8, bend_r=1.0)
    assert c.is_valid and c.volume > 0


def test_cable_takes_a_finely_split_shallow_arc():
    import math
    import pcad
    # a wrap split into fixed steps at a 5 deg joint angle: 0.06 mm legs bending 0.6 deg each, no fillet fits them
    arc = [(0.0, 10.0 * math.sin(math.radians(a)), -10.0 * math.cos(math.radians(a))) for a in [k * 5.0 / 8 for k in range(9)]]
    route = [(0, -20, -5)] + arc + [(0, 30, -15)]
    c = pcad.cable(route, 0.8, bend_r=1.0)
    assert c.is_valid and c.volume > 0
    assert len(pcad._simplify(route, 0.016)) < len(route)


def test_cable_builds_a_route_folding_back_on_itself():
    import pcad
    # a posed tendon at a joint's limits can fold back in a hairpin the fillet / pipe cannot take
    route = [(0, 0, 0), (0, 0, 20), (1.2, 0.3, 20.2), (0.1, 0.2, 2.0), (6, 0, 1.5), (6.2, 0.4, 1.0), (20, 0, 0)]
    c = pcad.cable(route, 0.8, bend_r=1.0)
    assert c.is_valid and c.volume > 0


def test_zip_tie_holds_cables_to_an_anchor():
    import build123d as bd
    import pcad
    cab = lambda u: bd.Pos(u, 0, -10) * bd.Cylinder(3.0, 20, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    tab = bd.Pos(6, 1, 0) * bd.Box(3, 8, 20)                       # a tab standing proud of the cables, end-on
    tie = pcad.zip_tie(bd.Plane.XY, [("circle", (0, 0), 3.0), ("circle", (12, 0), 3.0), ("rect", (4.5, -3), (7.5, 5))])
    assert tie.is_valid and len(tie.solids()) == 1
    for c in (cab(0), cab(12)):                                    # snug on each cable, never cutting into it
        assert tie.distance_to(c) < 1e-3 and (tie & c).volume < 1e-3
    assert tie.distance_to(tab) < 1e-3 and (tie & tab).volume < 1e-3
    bb = tie.bounding_box()
    assert bb.min.X < -4.0 and abs(bb.max.Z - 2.0) < 1e-6          # the head (4 mm across) beside the first cable


def test_pcb_board_routes_and_checks():
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
        pcb.footprint("Connector_AMASS:AMASS_XT30UPB-F_1x02_P5.0mm_Vertical")
    except Exception as e:                                      # the footprints come from KiCad's library online
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("t", [(0, 0), (40, 0), (40, 30), (0, 30)], copper_oz=1.0, clearance=0.2)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (8, 8))
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (30, 22), rot=90)
    b.place("R3", "Resistor_SMD:R_0603_1608Metric", (20, 15))   # in the way, on another net
    b.place("J1", "Connector_AMASS:AMASS_XT30UPB-F_1x02_P5.0mm_Vertical", (8, 22))
    b.net("A", [("R1", "2"), ("R2", "1")], amps=0.1)
    b.net("B", [("R3", "1"), ("R3", "2")], amps=0.1)
    b.net("P", [("J1", "1"), ("R1", "1")], amps=8.0)
    assert not pcb.route(b, "A", width=0.25) and not pcb.route(b, "B", width=0.25)
    b.track("P", "F", [b.pad("J1", "1"), (8, 14), b.pad("R1", "1")], width=0.3)      # too thin for 8 A
    probs = b.check()
    assert not any("split" in p or "short" in p or "apart" in p for p in probs), probs
    assert any("too narrow for 8.0 A" in p for p in probs)
    assert pcb.ipc2221_width(8.0, 1.0) > 2.0
    b.track("A", "F", [b.pad("R3", "1"), b.pad("R1", "2")], width=0.25)              # a short through R3's pad
    assert any("short" in p for p in b.check())


def test_pcb_keepout_routes_round_and_is_checked():
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    from shapely.geometry import Polygon
    b = pcb.Board("k", [(0, 0), (40, 0), (40, 30), (0, 30)], copper_oz=1.0, clearance=0.2)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 15))
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (35, 15))
    b.net("A", [("R1", "2"), ("R2", "1")])
    b.net("GND", [("R1", "1"), ("R2", "2")])
    zone = [(15, 2), (25, 2), (25, 28), (15, 28)]                 # an antenna's keep-out across the middle
    b.keepout(zone, "FB", "antenna")
    b.pour("GND", "B", [(0, 0), (40, 0), (40, 30), (0, 30)])
    assert not pcb.route(b, "A", width=0.25)
    cu = b.copper()
    assert all(g.intersection(Polygon(zone)).area < 0.01 for g in cu.values())   # round it, pour carved
    assert not any("keep-out" in p for p in b.check())
    b.track("A", "F", [(10, 15), (30, 15)], width=0.25)
    assert any("keep-out (antenna)" in p for p in b.check())


def test_pcb_gerbers_round_trip(tmp_path):
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("g", [(0, 0), (20, 0), (20, 10), (0, 10)])
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 5))
    b.net("GND", [("R1", "1"), ("R1", "2")])
    b.pour("GND", "B", [(0, 0), (20, 0), (20, 10), (0, 10)])
    b.via("GND", (9, 5))
    b.hole((16, 5), 2.2)
    files = pcb.export_gerbers(b, str(tmp_path))
    names = sorted(p.split("/")[-1] for p in files)
    assert "g-F_Cu.gtl" in names and "g-B_Cu.gbl" in names and "g-PTH.drl" in names and "g-NPTH.drl" in names
    txt = open(tmp_path / "g-B_Cu.gbl").read()
    assert txt.startswith("%FSLAX46Y46*%") and "G36*" in txt and txt.rstrip().endswith("M02*")


def test_pcb_gerber_keeps_pads_inside_pour_clearances(tmp_path):
    """copper inside another net's pour clearance (a pad in its hole) survives in the Gerber: the file, read back
    independently (dark regions added, clear regions erased, in file order), gives exactly the board's copper"""
    import re
    import pytest
    pytest.importorskip("shapely")
    import pcb
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    b = pcb.Board("h", [(0, 0), (30, 0), (30, 20), (0, 20)], clearance=0.2)
    for i, x in enumerate((6, 12, 18, 24)):                          # pads of other nets inside the GND pour's holes
        b.place(f"R{i}", "Resistor_SMD:R_1206_3216Metric", (x, 10), side="B")
        b.net(f"N{i}", [(f"R{i}", "1")])
        b.net(f"M{i}", [(f"R{i}", "2")])
    b.place("R9", "Resistor_SMD:R_1206_3216Metric", (15, 3), side="B")
    b.net("GND", [("R9", "1"), ("R9", "2")])
    b.pour("GND", "B", [(0, 0), (30, 0), (30, 20), (0, 20)])
    import shapely.ops
    from shapely.geometry import MultiPolygon
    union = shapely.ops.unary_union

    def islands_first(geoms):                                       # (the order that lost copper on the arm PDB)
        g = union(geoms)
        return MultiPolygon(sorted(g.geoms, key=lambda q: q.area)) if hasattr(g, "geoms") else g
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(shapely.ops, "unary_union", islands_first)
        pcb.export_gerbers(b, str(tmp_path))
    txt = open(tmp_path / "h-B_Cu.gbl").read()
    got, pol = Polygon(), "D"
    for m in re.finditer(r"%LP([DC])\*%|G36\*(.*?)G37\*", txt, re.S):
        if m.group(1):
            pol = m.group(1)
            continue
        ring = Polygon([(int(x) / 1e6, int(y) / 1e6) for x, y in re.findall(r"X(-?\d+)Y(-?\d+)", m.group(2))])
        got = got.union(ring) if pol == "D" else got.difference(ring)
    want = unary_union([g for (n, l), g in b.copper().items() if l == "B"])
    assert want.area > 0 and got.symmetric_difference(want).area < 1e-4


def test_pcb_drills_keep_apart_and_stitch_avoids_pads():
    """a via drilled into a connector pin's hole is flagged; stitching never puts one there (or in any pad)"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        fp = "Connector_AMASS:AMASS_XT30PW-F_1x02_P2.50mm_Horizontal"
        pcb.footprint(fp)
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    from shapely.geometry import Point
    b = pcb.Board("d", [(0, 0), (30, 0), (30, 30), (0, 30)])
    b.place("J1", fp, (10, 10))
    b.net("GND", [("J1", "1")])
    b.net("P", [("J1", "2")])
    for L in "FB":
        b.pour("GND", L, [(1, 1), (29, 1), (29, 29), (1, 29)])
    assert b.stitch("GND", [(1, 1), (29, 1), (29, 29), (1, 29)], pitch=1.0) > 0
    pin = Point(b.pad("J1", "1"))
    assert all(Point(v["at"]).distance(pin) >= 1.9 / 2 + 0.3 / 2 + pcb.HOLE_GAP - 1e-6 for v in b.vias)
    assert not any("drills" in p for p in b.check())
    b.via("GND", (10.4, 10.0))                                      # into J1 pin 1's 1.9 mm hole
    assert any("drills" in p and "J1 pad 1" in p for p in b.check())


def test_pcb_labels_courtyard_circles_dead_copper():
    """silkscreen labels land clear of every pad; a radial cap's circular courtyard is read; a pour island touching
    nothing of its net is cut away"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
        cp = pcb.footprint("Capacitor_THT:CP_Radial_D12.5mm_P5.00mm")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    from shapely.geometry import box
    assert cp["courtyard"] and cp["courtyard"][2] - cp["courtyard"][0] > 12.5          # the circle, not None
    b = pcb.Board("l", [(0, 0), (30, 0), (30, 20), (0, 20)])
    for i in range(4):
        b.place(f"R{i + 1}", "Resistor_SMD:R_0603_1608Metric", (8 + 4 * i, 10))
    b.net("A", [("R1", "1"), ("R2", "1")])
    labels = pcb.place_refs(b)
    pads = [g for _, _, _, g, _ in b.pad_shapes()]
    for ref, v in labels.items():
        assert v, ref
        x, y, a, size = v
        w, h = len(ref) * size * 0.78 + 0.2, size + 0.25
        bb = box(x - w / 2, y - h / 2, x + w / 2, y + h / 2) if a == 0 else box(x - h / 2, y - w / 2, x + h / 2, y + w / 2)
        assert not any(bb.intersects(g) for g in pads), ref
    b.pour("A", "B", [(1, 1), (6, 1), (6, 19), (1, 19)])                  # on the bottom, touching no A copper
    assert ("A", "B") not in b.copper() or b.copper()[("A", "B")].area < 1e-6


def test_schematic_layout_check_and_junction_dots():
    """a sheet's layout is checked as a reader sees it: overlapping text, a wire through a label, anything in the
    title block or off the sheet is reported; junction dots land on every T and on no corner"""
    import pytest
    pytest.importorskip("shapely")
    pytest.importorskip("schemdraw")
    try:                                                    # a rasteriser: cairosvg, or Chromium (svg_raster)
        import cairosvg  # noqa: F401
    except Exception:
        pytest.importorskip("playwright")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    import schemdraw.elements as elm
    from schem import Sheet
    b = pcb.Board("s", [(0, 0), (20, 0), (20, 10), (0, 10)])
    for r, x in (("R1", 5), ("R2", 10), ("R3", 15)):
        b.place(r, "Resistor_SMD:R_0603_1608Metric", (x, 5))
    b.net("A", [("R1", "1"), ("R2", "1"), ("R3", "1")])
    b.net("GND", [("R1", "2"), ("R2", "2"), ("R3", "2")])

    def sheet(bad):
        s = Sheet(b, unit=2.0, fontsize=8)
        s.frame(0, 0, 40, 28, "TEST", "1 / 1", "board", date="today")
        s.port((4, 20), "A")
        for i, r in enumerate(("R1", "R2", "R3")):              # three resistors hung off one rail
            x = 4 + 3 * i
            if i:
                s.wire((x - 3, 20), (x, 20))
            e = s.add(r, elm.Resistor().at((x, 20)).down(), {"1": "start", "2": "end"})
            s.gnd(e.absanchors["end"])
        s.text((12, 23), "RAIL A", size=8, halign="left")
        if bad:
            s.text((12.2, 23), "RAIL A again", size=8, halign="left")   # on top of the first
            s.text((5.5, 20.1), "ACROSS", size=8, halign="center", valign="center")   # on the rail wire
            s.text((33, 2.5), "in the title block", size=8, halign="left")
        return s
    good, bad = sheet(False), sheet(True)
    assert good.layout_problems() == [] and good.dot_problems() == []
    probs = bad.layout_problems()
    assert any("overlaps" in p for p in probs)
    assert any("runs through text 'ACROSS'" in p for p in probs)
    assert any("title block" in p for p in probs)
    assert (7.0, 20.0) in good.dots and (4.0, 20.0) in good.dots and (10.0, 20.0) not in good.dots
    # (the middle resistor's top is a T, and so is the left end where the port, R1 and the rail meet; the right
    # end, where the rail only turns into R3, is a corner)


def test_schematic_every_part_named_beside_it():
    """each part needs its reference (and a passive its value) beside its own symbol: a caption across the sheet,
    or one listing parts of different values together, does not count; autoname() names what is missing"""
    import pytest
    pytest.importorskip("shapely")
    pytest.importorskip("schemdraw")
    try:                                                    # a rasteriser: cairosvg, or Chromium (svg_raster)
        import cairosvg  # noqa: F401
    except Exception:
        pytest.importorskip("playwright")
    try:
        import pcb
        pcb.footprint("Capacitor_SMD:C_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    import schemdraw.elements as elm
    from schem import Sheet
    b = pcb.Board("n", [(0, 0), (20, 0), (20, 10), (0, 10)])
    for r, x, v in (("C1", 5, "100n"), ("C2", 10, "10u")):
        b.place(r, "Capacitor_SMD:C_0603_1608Metric", (x, 5), value=v)
    b.net("A", [("C1", "1"), ("C2", "1")])
    b.net("GND", [("C1", "2"), ("C2", "2")])
    s = Sheet(b, unit=2.0, fontsize=8)
    s.frame(0, 0, 40, 28, "TEST", "1 / 1", "board", date="today")
    s.port((4, 20), "A")
    s.wire((4, 20), (8, 20))
    for r, x in (("C1", 4), ("C2", 8)):
        e = s.add(r, elm.Capacitor().at((x, 20)).down().length(1.4), {"1": "start", "2": "end"})
        s.gnd(e.absanchors["end"])
    s.text((5.0, 17.0), "C1 100n  C2 10u", size=6, halign="left")      # a shared caption of unlike parts
    assert sorted(s.label_problems()) == ["C1 has no label beside it", "C2 has no label beside it"]
    s.autoname()
    assert s.label_problems() == [] and s.layout_problems() == []


def test_schematic_sheet_is_checked_against_the_board():
    """a drawn sheet whose wires match the netlist passes; one wire to the wrong pin is caught"""
    import pytest
    pytest.importorskip("shapely")
    pytest.importorskip("schemdraw")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    import schemdraw.elements as elm
    from schem import Sheet
    b = pcb.Board("s", [(0, 0), (20, 0), (20, 10), (0, 10)])
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 5))
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (12, 5))
    b.net("VIN", [("R1", "1")])
    b.net("MID", [("R1", "2"), ("R2", "1")])
    b.net("GND", [("R2", "2")])

    def sheet(wrong):
        s = Sheet(b)
        s.port((0, 0), "VIN")
        r1 = s.add("R1", elm.Resistor().at((0, 0)).down(), {"1": "start", "2": "end"})
        r2 = s.add("R2", elm.Resistor().at((3, 0)).down(), {"1": "start", "2": "end"})
        s.wire(r1.absanchors["end"], r2.absanchors["end" if wrong else "start"])
        s.gnd(r2.absanchors["start" if wrong else "end"])
        return s.check()
    assert sheet(False) == []
    assert sheet(True)
    from schem import check_sheets                     # two pages joined by an off-sheet connector
    p1, p2 = Sheet(b), Sheet(b)
    p1.port((0, 0), "VIN")
    r1 = p1.add("R1", elm.Resistor().at((0, 0)).down(), {"1": "start", "2": "end"})
    p1.offpage(r1.absanchors["end"], "MID")
    r2 = p2.add("R2", elm.Resistor().at((0, 0)).down(), {"1": "start", "2": "end"})
    p2.offpage(r2.absanchors["start"], "MID", side="left")
    p2.gnd(r2.absanchors["end"])
    assert check_sheets(b, [p1, p2]) == []


def test_pcb_four_layers_planes_and_drop(tmp_path):
    """a 4-layer board: pads reach their inner planes through dropped vias, the planes clear the other nets' vias,
    check() is clean, and the Gerbers / KiCad file carry all four layers"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("q", [(0, 0), (30, 0), (30, 20), (0, 20)], layers=4, inner_oz=0.5)
    for i, x in enumerate((8, 15, 22)):
        b.place(f"R{i + 1}", "Resistor_SMD:R_0603_1608Metric", (x, 10))
    b.net("GND", [("R1", "1"), ("R2", "1"), ("R3", "1")], amps=0.5, volts=0)
    b.net("VCC", [("R1", "2"), ("R2", "2"), ("R3", "2")], amps=0.5, volts=3.3)
    full = [(0, 0), (30, 0), (30, 20), (0, 20)]
    b.pour("GND", "1", full)
    b.pour("VCC", "2", full)
    assert b.drop("GND") == [] and b.drop("VCC") == []
    assert b.check() == []
    cu = b.copper()
    vcc_vias = [v for v in b.vias if v["net"] == "VCC"]
    from shapely.geometry import Point
    assert all(not cu[("GND", "1")].contains(Point(v["at"])) for v in vcc_vias)       # antipads in the GND plane
    names = [p.split("/")[-1] for p in pcb.export_gerbers(b, str(tmp_path / "g"))]
    assert "q-In1_Cu.g2" in names and "q-In2_Cu.g3" in names
    txt = open(pcb.export_kicad(b, str(tmp_path / "k"))[0]).read()
    assert '"In1.Cu"' in txt and '"In2.Cu"' in txt


def test_pcb_pack_is_reproducible(tmp_path):
    """``pack`` zips a build folder beside itself and removes it; the same files give a byte-identical zip, so a
    rebuild with no change leaves git clean"""
    import zipfile
    import pcb
    zips = []
    for run in ("a", "b"):
        d = tmp_path / run / "kicad"
        (d / "3d").mkdir(parents=True)
        (d / "x.kicad_pcb").write_text("(kicad_pcb)")
        (d / "3d" / "m.step").write_text("ISO-10303-21;")
        z = pcb.pack(str(d))
        assert not d.exists() and z == str(d) + ".zip"
        zips.append(open(z, "rb").read())
    assert zips[0] == zips[1]
    assert sorted(zipfile.ZipFile(z).namelist()) == ["kicad/3d/m.step", "kicad/x.kicad_pcb"]


def test_pcb_cached_route_store_round_trip(tmp_path, monkeypatch):
    """``cached_route(store=)`` keeps the routing as gzipped JSON in a committed folder: a fresh machine (empty cache)
    loads the same tracks, vias and fan-outs from it instead of re-routing, and a new design replaces the old file"""
    import pcb
    import vendor_parts

    def board():
        b = pcb.Board("rt", [(0, 0), (20, 0), (20, 10), (0, 10)], clearance=0.2)
        b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 5))
        b.place("R2", "Resistor_SMD:R_0603_1608Metric", (15, 5))
        b.net("A", [("R1", "2"), ("R2", "1")], amps=0.1)
        return b

    calls = []

    def do_route(b):
        calls.append(1)
        b._fan = {("R1", "2")}
        return pcb.route(b, "A", width=0.25)

    store = tmp_path / "routes"
    b1 = board()                                                    # (footprints loaded before the cache moves)
    monkeypatch.setattr(vendor_parts, "CACHE", tmp_path / "cache")
    p1 = pcb.cached_route(b1, do_route, tag="t", store=str(store))
    assert calls == [1] and len(list(store.glob("rt_*.json.gz"))) == 1
    (tmp_path / "cache").rename(tmp_path / "gone")                  # a fresh clone: only the committed store
    b2 = board()
    p2 = pcb.cached_route(b2, do_route, tag="t", store=str(store))
    assert calls == [1] and p2 == p1
    assert b2.tracks == b1.tracks and b2.vias == b1.vias and b2._fan == b1._fan
    b3 = board()
    pcb.cached_route(b3, do_route, tag="t2", store=str(store))     # a changed design re-routes, replaces the file
    assert calls == [1, 1] and len(list(store.glob("rt_*.json.gz"))) == 1


def test_pcb_stitch_clears_tracks_on_every_layer():
    """a stitching via goes through all four layers: it keeps clear of another net's track on a layer it does not
    tie (here a track on In2 under ground fills on F, In1 and B)"""
    import pytest
    pytest.importorskip("shapely")
    import pcb
    from shapely.geometry import LineString, Point
    full = [(0, 0), (20, 0), (20, 10), (0, 10)]
    b = pcb.Board("s", full, layers=4, clearance=0.15)
    b.net("GND", [], volts=0)
    b.net("SIG", [])
    for L in ("F", "1", "B"):
        b.pour("GND", L, full)
    b.track("SIG", "2", [(1, 5), (19, 5)], 0.3)
    b.via("GND", (1.0, 1.0), 0.3, 0.6)                 # (a pour keeps only the islands touching its net's copper)
    assert b.stitch("GND", full, pitch=1.0, layers="F1B") > 10
    line = LineString([(1, 5), (19, 5)])
    assert all(Point(v["at"]).distance(line) >= 0.15 + 0.3 + 0.15 - 1e-6 for v in b.vias)


def test_pcb_stitch_pierces_a_fill_but_not_a_power_pour():
    """stitching vias for one net may pass through another net's background fill (the fill clears round them) but
    never perforate another net's power pour on an outer layer"""
    import pytest
    pytest.importorskip("shapely")
    import pcb
    from shapely.geometry import Point, Polygon
    full = [(0, 0), (20, 0), (20, 10), (0, 10)]
    left, right = [(0, 0), (10, 0), (10, 10), (0, 10)], [(10, 0), (20, 0), (20, 10), (10, 10)]
    b = pcb.Board("f", full, layers=4, clearance=0.15)
    b.net("VIN", [], amps=5.0, volts=12)
    b.net("GND", [], volts=0)
    b.net("VBAT", [], amps=5.0, volts=12)
    b.pour("VIN", "F", full)
    b.pour("VIN", "2", full)
    b.pour("GND", "B", left, fill=True)                # a ground fill: may be pierced
    b.pour("VBAT", "B", right)                         # a power pour: kept whole
    b.via("VIN", (0.8, 0.8), 0.3, 0.6)
    b.via("GND", (2.0, 9.0), 0.3, 0.6)
    b.via("VBAT", (19.0, 9.0), 0.3, 0.6)
    assert b.stitch("VIN", full, pitch=1.0, layers="F2") > 10
    vin = [Point(v["at"]) for v in b.vias if v["net"] == "VIN"]
    assert any(Polygon(left).contains(p) and p.x < 9 for p in vin)
    assert not any(Polygon(right).buffer(0.3).contains(p) for p in vin)


def test_pcb_route_changes_layer_in_a_plated_hole_without_a_via():
    """a route that changes layer at a through-hole pin of its own net uses the plated hole (no via drilled into
    the pin), and no via it places comes nearer a drill than HOLE_GAP"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("h", [(0, 0), (20, 0), (20, 12), (0, 12)], clearance=0.15)
    b.place("J1", "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical", (4, 8.54))
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (15, 6), side="B")
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (15, 9))
    b.net("A", [("J1", "2"), ("R1", "1"), ("R2", "1")])
    b.net("B", [("J1", "1"), ("J1", "3"), ("R1", "2"), ("R2", "2")])
    assert pcb.route(b, "A", width=0.2, grid=0.254) == []
    assert pcb.route(b, "B", width=0.2, grid=0.254) == []
    assert not [p for p in b.check() if "drill" in p or "split" in p or "short" in p]


def test_pcb_project_footprint_library():
    """footprints KiCad's library lacks come from occ_services/footprints (no download): the BMP390's ten pads on
    Bosch's land, the servo block's 18 plated holes, numbered column by column"""
    import pytest
    pytest.importorskip("shapely")
    import pcb
    bmp = pcb.footprint("Prometheus_Sensor:Bosch_BMP390_LGA-10_2x2mm_P0.5mm")
    assert sorted(bmp["pads"], key=int) == [str(i) for i in range(1, 11)]
    assert bmp["pads"]["1"][0]["at"] == (0.25, 0.7625) and bmp["pads"]["4"][0]["at"] == (-0.7625, 0.0)
    ms = pcb.footprint("Prometheus_Sensor:TE_MS5607-02BA03_QFN-8_5x3mm_P1.25mm")
    assert ms["pads"]["1"][0]["at"] == (-1.1, 1.875) and ms["pads"]["8"][0]["at"] == (1.1, 1.875)
    blk = pcb.footprint("Prometheus_Connector:PinHeader_3x06_P2.54mm_Vertical")
    assert len(blk["pads"]) == 18 and all(p[0]["drill"] for p in blk["pads"].values())
    assert blk["pads"]["4"][0]["at"] == (2.54, 0.0) and blk["pads"]["3"][0]["at"] == (0.0, -5.08)


def test_pcb_route_through_an_inner_layer():
    """with both outer layers walled off, route() crosses in an inner layer when it is offered one (two vias), and
    the board checks clean"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("w", [(0, 0), (30, 0), (30, 20), (0, 20)], layers=4, clearance=0.15)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 10))
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (25, 10))
    b.net("A", [("R1", "2"), ("R2", "1")], amps=0.1)
    b.net("G", [("R1", "1"), ("R2", "2")], amps=0.1, volts=0)
    for L in "FB":                                       # a wall across the board on both outer layers
        b.track("G", L, [(15, 1), (15, 19)], 3.0)
    assert pcb.route(b, "A", width=0.15, grid=0.254, layers="FB")       # outer layers only: no way across
    assert pcb.route(b, "A", width=0.15, grid=0.254, layers="F2B") == []
    assert "2" in {t["layer"] for t in b.tracks if t["net"] == "A"}
    assert sum(v["net"] == "A" for v in b.vias) >= 2
    assert not [p for p in b.check() if "net A" in p or " A " in p]


def test_pcb_route_seed_pins_joins_an_island_to_the_main_group():
    """a pad sitting in a piece of its net's pour that nothing joins to the rest passes for routed, unless route()
    is told which pads are the main group (seed_pins): then it is routed back to them"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("i", [(0, 0), (30, 0), (30, 20), (0, 20)], clearance=0.15)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 10))
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (25, 10))
    b.net("A", [("R1", "2"), ("R2", "1")], amps=0.1)
    b.net("G", [("R1", "1"), ("R2", "2")], amps=0.1, volts=0)
    b.pour("A", "F", [(20, 2), (29, 2), (29, 18), (20, 18)])        # an island of A's pour round R2 only
    assert pcb.route(b, "A", width=0.2, only=[("R2", "1")]) == []
    assert len(b.islands("A")) == 2                                # (taken as reached: nothing was routed)
    assert pcb.route(b, "A", width=0.2, only=[("R2", "1")], seed_pins=[("R1", "2")]) == []
    assert len(b.islands("A")) == 1


def test_pcb_check_finds_a_pour_neck_and_says_where():
    """a 5 A pour joining two pads through a 0.6 mm neck is flagged, at the neck; the same pour with a wide
    bridge is not"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")

    def board(neck):
        b = pcb.Board("n", [(0, 0), (30, 0), (30, 20), (0, 20)], clearance=0.15)
        b.place("R1", "Resistor_SMD:R_0603_1608Metric", (6, 10))
        b.place("R2", "Resistor_SMD:R_0603_1608Metric", (24, 10))
        b.net("P", [("R1", "2"), ("R2", "1")], amps=5.0, volts=12)
        b.net("G", [], volts=0)
        h = neck / 2
        b.pour("P", "F", [(2, 4), (12, 4), (12, 10 - h), (18, 10 - h), (18, 4), (28, 4), (28, 16), (18, 16),
                          (18, 10 + h), (12, 10 + h), (12, 16), (2, 16)])
        return [p for p in b.check() if "neck" in p]
    necks = board(0.6)
    assert len(necks) == 1 and "near (1" in necks[0]
    x = float(necks[0].split("near (")[1].split(",")[0])
    assert 11 <= x <= 19
    assert board(8.0) == []


def test_pcb_reuse_routes_keeps_what_a_move_does_not_disturb():
    """after one part moves, the earlier routing goes back for the nets it does not touch; the moved part's nets,
    and a net whose track the part now sits on, are left to route again"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")

    def board(r3_at):
        b = pcb.Board("u", [(0, 0), (40, 0), (40, 20), (0, 20)], clearance=0.15)
        for ref, at in (("R1", (5, 5)), ("R2", (35, 5)), ("R3", r3_at), ("R4", (5, 15)), ("R5", (35, 15))):
            b.place(ref, "Resistor_SMD:R_0603_1608Metric", at)
        b.net("A", [("R1", "2"), ("R2", "1")])
        b.net("B", [("R4", "2"), ("R5", "1")])
        b.net("C", [("R3", "1"), ("R3", "2")])
        return b
    b = board((20, 10))
    for n in "ABC":
        assert pcb.route(b, n, width=0.2, layers="F") == []
    old = {"placement": pcb.placement(b), "tracks": list(b.tracks), "vias": list(b.vias)}
    b2 = board((20, 10))                                   # nothing moved: all of it comes back
    assert pcb.reuse_routes(b2, old) == set() and len(b2.tracks) == len(old["tracks"])
    ya = b.pad("R1", "2")[1]
    b3 = board((20, ya))                                   # R3 moved onto net A's track
    redo = pcb.reuse_routes(b3, old)
    assert redo == {"A", "C"}
    assert {t["net"] for t in b3.tracks} == {"B"}
    b4 = board((20, 10))                                   # nothing moved, but B torn up round a failed pad
    assert pcb.reuse_routes(b4, old, rip=[(20, 15, 2.0)]) == {"B"}


def test_pcb_track_ending_on_a_pad_corner_is_a_loose_end():
    """a track that reaches a rounded pad only at its corner overlaps the copper but does not end inside the pad:
    KiCad reads it unconnected, and so do loose_ends() and check(); one ending inside the pad is joined"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("c", [(0, 0), (20, 0), (20, 10), (0, 10)], clearance=0.15)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (10, 5))
    b.net("A", [("R1", "1")])
    x0, y0, x1, y1 = pcb._pad_poly(b.comps["R1"]["pads"]["1"][0], (10, 5, 0)).bounds
    b.track("A", "F", [(x0 - 2, y1 + 1), (x0, y1)], 0.2)                    # onto the box corner (rounded off)
    assert [k for k, _ in b.loose_ends()] == [0, 0]                         # (its far end dangles too)
    assert any("ends at" in p for p in b.check())
    b.tracks = []
    b.track("A", "F", [(x0 - 2, (y0 + y1) / 2), ((x0 + x1) / 2, (y0 + y1) / 2)], 0.2)
    assert [e for _, e in b.loose_ends()] == [(x0 - 2, (y0 + y1) / 2)]


def test_pcb_anchor_groups_follow_kicads_rules():
    """KiCad joins a pad to the tracks it overlaps, a track to another only where an end lies in (or on the edge
    of) it, and counts a switch's two pads numbered 1 as two pads: wired to one of them the net is split, though
    islands() (which knows pins by number) calls it whole"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
        pcb.footprint("Button_Switch_SMD:SW_SPST_PTS645Sx43SMTR92")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("a", [(0, 0), (30, 0), (30, 20), (0, 20)], clearance=0.15)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 10))
    b.place("SW1", "Button_Switch_SMD:SW_SPST_PTS645Sx43SMTR92", (20, 10))
    b.net("A", [("R1", "2"), ("SW1", "1")])
    xa, ya = b.pad("R1", "2")
    sw = [pcb._pad_poly(p, (20, 10, 0)).centroid for p in b.comps["SW1"]["pads"]["1"]]
    left = min(sw, key=lambda q: q.x)
    b.track("A", "F", [(xa, ya), (xa, left.y)], 0.3)
    b.track("A", "F", [(xa - 0.15, left.y), (left.x, left.y)], 0.3)      # starts on the first track's edge
    assert len(b.islands("A")) == 1
    gs = b.anchor_groups("A")
    assert len(gs) == 2 and ("SW1", "1") in gs[0] and ("SW1", "1") in gs[1]
    right = max(sw, key=lambda q: q.x)
    b.track("A", "F", [(left.x, left.y), (right.x, right.y)], 0.3)       # the switch's pads wired together
    assert len(b.anchor_groups("A")) == 1


def test_pcb_custom_pad_circle_primitives():
    """a solder jumper's pads are a rectangle plus two half-circles: the pad is the whole 1.0 x 1.5 mm shape"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        fp = pcb.footprint("Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    x0, y0, x1, y1 = pcb._pad_poly(fp["pads"]["1"][0], (0, 0, 0)).bounds
    assert abs((x1 - x0) - 1.0) < 0.02 and abs((y1 - y0) - 1.5) < 0.02


def test_pcb_route_reaches_every_pad_of_one_number():
    """a switch with two pads numbered 1: route() takes copper to both (KiCad counts them as two pads), so the
    net comes out whole by KiCad's rule, not only by pin number"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
        pcb.footprint("Button_Switch_SMD:SW_SPST_PTS645Sx43SMTR92")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("t", [(0, 0), (30, 0), (30, 20), (0, 20)], clearance=0.15)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 10))
    b.place("SW1", "Button_Switch_SMD:SW_SPST_PTS645Sx43SMTR92", (20, 10))
    b.net("A", [("R1", "2"), ("SW1", "1")])
    b.net("G", [("R1", "1"), ("SW1", "2")], volts=0)
    assert pcb.route(b, "A", width=0.25) == []
    assert len(b.anchor_groups("A")) == 1


def test_pcb_route_jobs_reroutes_only_what_a_move_disturbs(tmp_path, monkeypatch, capsys):
    """route_jobs() routes a board's nets and saves them; after one part moves, the next call puts back the
    undisturbed nets and routes only the moved part's nets again, and the board stays whole"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    import vendor_parts
    monkeypatch.setattr(vendor_parts, "CACHE", tmp_path)

    def board(r3_at):
        b = pcb.Board("rj", [(0, 0), (40, 0), (40, 20), (0, 20)], clearance=0.15)
        for ref, at in (("R1", (5, 5)), ("R2", (35, 5)), ("R3", r3_at), ("R4", (5, 15)), ("R5", (35, 15))):
            b.place(ref, "Resistor_SMD:R_0603_1608Metric", at)
        b.net("A", [("R1", "2"), ("R2", "1")])
        b.net("B", [("R4", "2"), ("R5", "1")])
        b.net("C", [("R3", "2"), ("R5", "2")])
        return b
    jobs = [("A", 0.2, None), ("B", 0.2, None), ("C", 0.2, None)]
    kw = lambda net: {"layers": "F"}
    b = board((20, 10))
    b._route_key = "first"
    assert pcb.route_jobs(b, jobs, kw) == []
    b2 = board((22, 9))                                   # R3 moved: only net C is R3's
    b2._route_key = "second"
    assert pcb.route_jobs(b2, jobs, kw) == []
    assert "1 nets to route again" in capsys.readouterr().out
    assert all(len(b2.anchor_groups(n)) == 1 for n in "ABC")


def test_pcb_route_jobs_never_returns_a_short_as_success(tmp_path, monkeypatch):
    """a net whose routing shorts another net is torn up and routed once more, and a short still there is returned as
    a problem (at a 0.5 mm pitch TQFN route_jobs said nothing and check() found the shorts)"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    import vendor_parts
    monkeypatch.setattr(vendor_parts, "CACHE", tmp_path)
    b = pcb.Board("rs", [(0, 0), (40, 0), (40, 20), (0, 20)], clearance=0.15)
    for ref, at in (("R1", (5, 5)), ("R2", (35, 5)), ("R4", (20, 5))):
        b.place(ref, "Resistor_SMD:R_0603_1608Metric", at)
    b.net("A", [("R1", "2"), ("R2", "1")])
    b.net("B", [("R4", "1"), ("R4", "2")])
    real = pcb.route
    calls = []

    def straight_through(board, net, width=0.2, only=None, **kw):   # a router that runs A straight over R4's pads
        calls.append(net)
        if net == "A":
            board.tracks.append({"net": "A", "layer": "F", "pts": [b.pad("R1", "2"), b.pad("R2", "1")], "w": width,
                                 "amps": None})
            return []
        return real(board, net, width=width, only=only, **kw)
    monkeypatch.setattr(pcb, "route", straight_through)
    b._route_key = "short"
    got = pcb.route_jobs(b, [("A", 0.2, None)], lambda net: {"layers": "F"})
    assert calls.count("A") >= 2                                   # torn up and routed once more
    assert any(g.startswith("after routing:") and "A" in g for g in got), got


def test_pcb_kicad_board_file(tmp_path):
    """the .kicad_pcb reads back: parts on their footprints (a bottom one flipped), pads on nets, zones with holes"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("k", [(0, 0), (20, 0), (20, 10), (0, 10)])
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (5, 5), value="10k", mpn="RC0603")
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (12, 5), rot=90, side="B")
    b.net("A", [("R1", "1"), ("R2", "1")])
    b.track("A", "F", [b.pad("R1", "1"), (8, 3)], 0.25)
    b.pour("GND", "B", [(0, 0), (20, 0), (20, 10), (0, 10)], holes=[[(15, 2), (18, 2), (18, 8), (15, 8)]])
    b.net("GND", [("R1", "2"), ("R2", "2")])
    b.via("A", (8, 3))
    b.hole((17, 5), 2.2)
    pcb_path, pro_path = pcb.export_kicad(b, str(tmp_path))
    tree = pcb._sx_parse(open(pcb_path).read())
    assert tree[0] == "kicad_pcb"
    fps = {next(p[2] for p in f if isinstance(p, list) and p[:2] == ["property", "Reference"]): f
           for f in tree if isinstance(f, list) and f[0] == "footprint"}
    assert set(fps) == {"R1", "R2", "H1"}
    layer = lambda f: next(p[1] for p in f if isinstance(p, list) and p[0] == "layer")
    assert layer(fps["R1"]) == "F.Cu" and layer(fps["R2"]) == "B.Cu"
    pads = lambda f: [p for p in f if isinstance(p, list) and p[0] == "pad"]
    assert all("B.Cu" in next(q for q in p if isinstance(q, list) and q[0] == "layers") for p in pads(fps["R2"]))
    nets = {p[1]: next(q[2] for q in p if isinstance(q, list) and q[0] == "net") for p in pads(fps["R1"])}
    assert nets == {"1": "A", "2": "GND"}
    zone = next(f for f in tree if isinstance(f, list) and f[0] == "zone")
    assert len([p for p in zone if isinstance(p, list) and p[0] == "polygon"]) == 2      # outline + its hole
    assert any(isinstance(f, list) and f[0] == "via" for f in tree)
    assert any(isinstance(f, list) and f[0] == "segment" for f in tree)
    import json
    assert json.load(open(pro_path))["net_settings"]["classes"][0]["clearance"] == b.clear


def test_board_port_owns_its_wires_cable():
    """a wire's modelled cable ends in the board's plug port: that is what the port is for, not a blockage"""
    import pytest
    pytest.importorskip("build123d")
    import sys
    sys.path.insert(0, "occ_services")
    import build123d as bd
    from boards import board, board_report
    from pcad import cable
    parts = [("bec", bd.Pos(10, 0, 0) * board("ubec_5v5a")),
             ("lead", cable([(-15.0, 12.0, 6.0), (10.0, 12.0, 6.0)], od=2.3))]   # into the input end (-x)
    probs = lambda rows: [p for r in rows for p in r["problems"] if "input" in p]
    assert probs(board_report(parts))                                    # unknown cable: it blocks the plug
    elec = {"components": {"bec": {"kind": "regulator", "part": "bec"}, "src": {"kind": "battery"}},
            "wires": [{"from": "src", "to": "bec", "gauge": "18AWG", "cable": "lead"}]}
    assert not probs(board_report(parts, electrical=elec))               # its own wire's cable: fine


def test_showcase_cuts_frames_a_crossfade_and_a_still(tmp_path):
    import json
    import shutil
    import subprocess
    if not shutil.which("ffmpeg"):
        pytest.skip("no ffmpeg")
    from PIL import Image
    from cad_bench import showcase
    for d, col, ks in (("a", (200, 40, 40), range(0, 12)), ("b", (40, 40, 200), range(6, 18))):
        (tmp_path / d).mkdir()
        for k in ks:
            Image.new("RGB", (64, 36), col).save(tmp_path / d / f"f{k:03d}.png")
    Image.new("RGB", (128, 72), (20, 160, 60)).save(tmp_path / "still.png")
    segs = [{"frames": str(tmp_path / "a" / "f*.png"), "denoise": False},
            {"crossfade": [str(tmp_path / "a" / "f*.png"), str(tmp_path / "b" / "f*.png")], "denoise": False},
            {"still": str(tmp_path / "still.png"), "secs": 0.5}]
    (tmp_path / "s.json").write_text(json.dumps(segs))
    out = tmp_path / "out.mp4"
    assert showcase.main([str(tmp_path / "s.json"), str(out), "--size", "64x36"]) == 0
    dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0",
                                str(out)], capture_output=True, text=True).stdout)
    assert abs(dur - (12 + 18 + 12) / 24) < 0.15                  # 12 frames, 18 (0..17, 6 blended), 0.5 s
    mid = list(showcase.seg_crossfade({"crossfade": segs[1]["crossfade"]}))[8]    # frames 6..11 overlap
    r, g, b = mid.getpixel((32, 18))
    assert 60 < r < 180 and 60 < b < 180                          # halfway through the blend


def _tendon_pose(q_deg, wrist_deg=0.0, r=5.0, r_ext=5.0, preload=20.0):
    """One pin joint about X at the origin with a drum of radius r; the finger flexes toward -Z. The flexor wraps the
    palmar side (-Z) and is anchored at the drum's front, the extensor the dorsal side; both come from a drive 100 mm
    back through a sheath that bends with a wrist."""
    import math
    q = math.radians(q_deg)

    def arc(rr, a0, a1, n=12):                      # points on the drum, angle measured about +X from -Y
        return [(0.0, -rr * math.cos(a0 + (a1 - a0) * i / n), -rr * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    flex = [(0.0, -60.0, -r)] + [{"at": p, "r": r} for p in arc(r, math.pi / 2, math.pi - q)[1:]]
    ext = [(0.0, -60.0, r_ext)] + [{"at": p, "r": r_ext} for p in arc(r_ext, -math.pi / 2, -math.pi - q)[1:]]
    R = 30.0 + abs(wrist_deg) / 10                  # the wrist reshapes the sheath's bend; flagged if its length changes

    def sheath(z0):
        th = math.pi / 3 * 30.0 / R
        return [(0.0, -160.0 + R * math.sin(th * i / 10), z0 + R * (1 - math.cos(th * i / 10))) for i in range(11)]
    return {"line": {"name": "PE 0.5", "d_mm": 0.5, "break_N": 356, "D_over_d": 8, "safety": 2.5},
            "sheaths": {"S_F": {"route": sheath(-r), "mu": 0.1, "min_bend_r": 10}},
            "pairs": {"J": {"flexor": [{"sheath": "S_F"}] + flex, "extensor": ext, "preload_N": preload,
                            "drive": {"model": "test", "force_N": 60, "peak_N": 100, "stroke_mm": [-10, 10]}}},
            "params": ["Q"], "loads": [{"name": "0.3 N m", "torque_Nm": {"Q": 0.3}}], "rates_dps": {"Q": 90}}


def test_tendon_report_matrix_loop_and_tension():
    from tendons import report
    spec = [{"param": "Q", "range": [0, 90]}, {"param": "W", "range": [-30, 30]}]
    poses = [("Q", q, _tendon_pose(q)) for q in (0, 45, 90)]
    rep = report(_tendon_pose(0), poses, spec, {"Q": 0.0, "W": 0.0})
    assert abs(rep["matrix_mm_per_rad"]["J"]["Q"] - 5.0) < 0.05        # moment arm = drum radius
    assert rep["pairs"]["J"]["loop_change_mm"] < 0.05                   # equal radii: the loop keeps its length
    ld = rep["loads"][0]["pairs"]["J"]
    assert abs(ld["dT_N"] - 60.0) < 0.5                                 # 0.3 N m / 5 mm
    assert ld["extensor_N"] == 0.0 and any("goes slack (" in p for p in rep["problems"])   # 20 N preload < 30 N needed
    assert rep["drives"]["J"]["stroke_needed_mm"][1] > 7.5               # 90 deg x 5 mm = 7.85 mm of pull
    assert rep["pairs"]["J"]["flexor"]["friction_factor"] > 1.05        # the sheath's 60 deg bend at mu 0.1
    # the wrist moves the sheath's free end: the sheath keeps its length, but the flexor is coupled to W
    wr = report(_tendon_pose(0), poses + [("W", w, _tendon_pose(0, w)) for w in (-30, 30)], spec, {"Q": 0.0, "W": 0.0})
    assert wr["sheaths"]["S_F"]["length_change_mm"] < 0.05
    assert any("over W, which it does not drive" in p for p in wr["problems"])
    # unequal radii: the loop changes length and is flagged
    bad = report(_tendon_pose(0, r_ext=4.0, preload=40), [("Q", q, _tendon_pose(q, r_ext=4.0, preload=40)) for q in (0, 90)],
                 spec, {"Q": 0.0})
    assert any("flexor + extensor" in p for p in bad["problems"])
    assert not any("goes slack (" in p for p in bad["problems"])


def test_interference_takes_a_compound_solid_by_solid():
    """a set of screws as one part: its overlap is the sum over its solids (OCC's common of a solid with a many-solid
    compound can report volume no single pair has)"""
    pytest.importorskip("build123d")
    from build123d import Box, Compound, Pos
    from occ_runner import _common_volume
    block = Box(10, 10, 10)
    apart = Compound(children=[Pos(20 + 3 * i, 0, 0) * Box(1, 1, 1) for i in range(30)])
    assert _common_volume(block, apart) == pytest.approx(0.0, abs=1e-9)
    touching = Compound(children=[Pos(5, 0, 0) * Box(1, 1, 1), Pos(20, 0, 0) * Box(1, 1, 1)])
    assert _common_volume(block, touching) == pytest.approx(0.5, rel=1e-6)


def test_bundle_routes_stay_parallel_through_bends():
    """pcad.bundle_routes: n cables abreast from one centre line, exactly ``pitch`` apart on every straight, even
    after a 90 deg and a 45 deg turn (fanned routes converge; mitred offsets do not)"""
    import math
    import numpy as np
    from pcad import bundle_routes, offset_route
    centre = [(0, 0, 5), (40, 0, 5), (40, 30, 5), (70, 60, 5)]
    rs = bundle_routes(centre, 3, 2.5)
    assert len(rs) == 3 and all(len(r) == len(centre) for r in rs)
    for a, b in zip(rs, rs[1:]):
        for (p0, p1), (q0, q1) in zip(zip(a, a[1:]), zip(b, b[1:])):
            d = np.subtract(p1, p0)[:2]
            n = np.array([-d[1], d[0]]) / np.linalg.norm(d)
            assert abs(abs(np.subtract(q0, p0)[:2] @ n) - 2.5) < 1e-6         # same spacing on every leg
    assert offset_route(centre, 0.0) == [tuple(map(float, p)) for p in centre]
    assert all(p[2] == 5 for r in rs for p in r)


def test_denoise_cleans_a_noisy_frame_when_oidn_is_installed():
    """pbr_render.denoise (Intel Open Image Denoise): a flat grey frame with heavy per-pixel noise comes back flat;
    without pyoidn it hands the frame back unchanged"""
    import numpy as np
    from cad_bench.pbr_render import denoise, has_oidn
    rng = np.random.default_rng(1)
    H, W = 48, 64
    flat = np.full((H, W, 3), 0.4, np.float32)
    noisy = (flat * rng.exponential(1.0, (H, W, 1))).astype(np.float32)
    nrm = np.dstack([np.zeros((H, W)), np.zeros((H, W)), np.ones((H, W))]).astype(np.float32)
    out = denoise(noisy, flat, nrm)
    if has_oidn():
        assert out.std() < 0.1 * noisy.std() and abs(out.mean() - 0.4) < 0.05
    else:
        assert np.array_equal(out, noisy)


def test_edge_break_on_a_posed_part_reuses_its_own_frame():
    """a link moved by a MOTION pose is rounded in its own frame: every pose is the same geometry (one rounding, then
    cache hits; the desk arm's posed links went from 15 s to 467 s a round), and the result sits where the part does"""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Cylinder, Pos, Rot
    import pcad
    link = Box(60, 20, 10) - Pos(20, 0, 0) * Cylinder(3, 20)
    ref = pcad.edge_break(link, 1.0)
    for a in (10, 35):
        posed = Rot(0, 0, a) * Pos(50, 0, 0) * link
        out = pcad.edge_break(posed, 1.0)
        assert abs(out.volume - ref.volume) < 1e-6
        pc, oc = posed.bounding_box().center(), out.bounding_box().center()
        assert abs(pc.X - oc.X) < 0.6 and abs(pc.Y - oc.Y) < 0.6 and abs(pc.Z - oc.Z) < 0.6


def test_a_pcb_part_in_many_pieces_is_not_a_split_print():
    """a board's copper and pads (PROCESS "pcb") are many solids by nature: not 'Printed part(s) ... not one piece'
    (a speaker's own PCB was flagged 31-94 solids each); a printed part in two pieces still is"""
    from occ_services import studio
    res = {"ok": True, "parts": [{"name": "main_copper", "solids": 31}, {"name": "shell", "solids": 1}],
           "process": {"main_copper": "pcb"}}
    assert not any("not one" in p for p in studio.check_feedback(res))
    res["parts"].append({"name": "bracket", "solids": 2})
    assert any("'bracket'" in p and "not one" in p for p in studio.check_feedback(res))


def test_joint_torque_counts_the_payload():
    """EXTERNAL_LOADS on a carried part add to the joint's gravity torque (a desk arm's 150 g at the gripper was left
    out, so the limit had to be cut by hand)"""
    import sys
    sys.path.insert(0, "occ_services")
    from occ_runner import _joint_torques
    joints = [{"joint": "shoulder", "axis": [[0, 0, 0], [0, 1, 0]], "range": [0, 0], "moving": ["link"]}]
    mass = {"parts": {"link": {"g": 100.0, "cg": [100.0, 0, 0]}}}
    bare = _joint_torques(joints, mass, {})[0]["max_Nm"]
    assert abs(bare - 0.1 * 9.81 * 0.1) < 1e-3
    ns = {"EXTERNAL_LOADS": [{"part": "link", "at": [300.0, 0, 0], "force": [0, 0, -1.47]}]}
    loaded = _joint_torques(joints, mass, ns)[0]["max_Nm"]
    assert abs(loaded - (bare + 0.3 * 1.47)) < 1e-3
    ns["EXTERNAL_LOADS"][0]["part"] = "base"                       # a load on a part the joint does not carry
    assert abs(_joint_torques(joints, mass, ns)[0]["max_Nm"] - bare) < 1e-9


def test_electrical_takes_a_wall_adapter_as_the_supply():
    """a mains-powered design roots its circuit at a "supply" (v_out, max_A), not a faked battery"""
    import sys
    sys.path.insert(0, "occ_services")
    from electrical import report
    d = {"components": {"psu": {"kind": "supply", "v_out": 12, "max_A": 5},
                        "servo": {"kind": "load", "v_in": [6, 12.6], "A": 1.0, "max_A": 4.0}},
         "wires": [{"from": "psu", "to": "servo", "gauge": "20AWG", "length_mm": 300}]}
    r = report(d)
    assert r["problems"] == [] and r["battery"]["v_nom"] == 12.0 and r["battery"]["est_minutes"] is None
    d["components"]["servo"]["max_A"] = 7.0
    assert any("bigger adapter" in p for p in report(d)["problems"])
    d["components"]["servo"]["v_in"] = [4.8, 6.0]                 # a 6 V servo on the 12 V supply
    assert any("servo" in p for p in report(d)["problems"])


def test_mass_follows_the_material_for_cut_and_bought_parts():
    """a part made by a non-print PROCESS, or a bought one with no mass given, weighs as its MATERIALS entry (an
    aluminium deck and steel screws were weighed as 40 % infill plastic); printed parts keep the infill density"""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box
    from occ_runner import _mass_properties, PRINT_DENSITY
    cube = Box(10, 10, 10)                                         # 1 cm3
    parts = [("deck", cube), ("bracket", cube), ("screw_1", cube), ("mystery", cube), ("pinned", cube)]
    ns = {"MATERIALS": {"deck": "aluminium 6061", "bracket": "PETG", "screw_1": "steel", "pinned": "steel"},
          "PROCESS": {"deck": "waterjet"}, "PURCHASED": ["screw_1", "mystery"], "DENSITY": {"pinned": 1.0}}
    g = {n: r["g"] for n, r in _mass_properties(parts, ns)["parts"].items()}
    assert abs(g["deck"] - 2.7) < 0.01 and abs(g["screw_1"] - 7.85) < 0.01
    assert abs(g["bracket"] - PRINT_DENSITY) < 0.01                # printed: infill, not solid PETG
    assert abs(g["mystery"] - 1.5) < 0.01 and abs(g["pinned"] - 1.0) < 0.01   # a guess stays a guess; DENSITY wins


def test_require_when_matches_the_modelled_pose():
    """REQUIRE "when" also matches the program's own pose (a desk arm modelled at Q2 = -90, not a sweep step)"""
    import sys
    sys.path.insert(0, "occ_services")
    from requirements import check
    motion = [{"param": "Q2", "value": v, "outputs": {"reach": 300 + v}} for v in (-60.0, 0.0, 60.0)]
    req = [{"output": "reach", "min": 340, "when": {"Q2": -90}}]
    rows = check(req, motion, {"reach": 350}, {"Q2": -90.0})
    assert rows[0]["values"] == [["modelled pose", 350.0]] and not rows[0].get("problems")
    rows = check([{"output": "reach", "min": 340, "when": {"Q2": 0}}], motion, {"reach": 350}, {"Q2": -90.0})
    assert rows[0]["values"] == [["Q2 = 0", 300.0]] and rows[0].get("problems")    # a sweep step still answers its own


def test_a_gripped_object_may_come_away_when_the_jaw_opens(tmp_path):
    """JOINS type "grip": the object is held, but a jaw opening away from it is not the linkage coming apart (a desk
    arm's test object read as one); any other join still has to stay together through the motion"""
    from occ_services import studio
    prog = '''
from build123d import *
OPEN = 0.0
parts = {}
parts["base"] = Box(80, 40, 10)
parts["pin_j"] = Pos(30, 0, 5) * Cylinder(2, 30)
parts["jaw"] = Pos(30, 0, 5) * Rot(0, 0, OPEN) * Pos(-15, 0, 10) * Box(30, 6, 10)
parts["object"] = Pos(15, 8, 15) * Box(10, 10, 10)
JOINS = [["object", "jaw", "%s"], ["object", "base", "glue"]]
JOINTS = [{"part": "jaw", "axis": [[30, 0, 5], [0, 0, 1]], "range": [0, 40]}]
MOTION = [{"param": "OPEN", "range": [0, 40], "steps": 2, "unit": "deg"}]
result = Compound(children=list(parts.values()))
'''
    sep = lambda r: [d for m in r.get("motion") or [] for d in m.get("separated") or []]
    assert sep(asyncio.run(studio.build(prog % "glue", tmp_path / "a")))
    assert not sep(asyncio.run(studio.build(prog % "grip", tmp_path / "b")))


def test_fab_pack_gives_every_made_part_a_file(tmp_path):
    """router stock up to 40 mm is cut from a DXF (18 mm plywood was refused as thicker than a 12 mm sheet), a laser
    plate that thick is still flagged, and a machined part gets a STEP (cnc3 / wood parts were dropped silently)"""
    from cad_bench.fab_pack import pack
    prog = tmp_path / "p.py"
    prog.write_text("from build123d import *\n"
                    "parts = {'shelf': Box(300, 200, 18) - Cylinder(4, 40), 'plate': Pos(0, 0, 50) * Box(100, 80, 18),\n"
                    "         'block': Pos(0, 0, 100) * (Box(40, 30, 25) - Cylinder(5, 40))}\n"
                    "PROCESS = {'shelf': 'wood', 'plate': 'laser', 'block': 'cnc3'}\n"
                    "MATERIALS = {'shelf': 'birch plywood 18 mm', 'block': 'aluminium 6061'}\n"
                    "result = Compound(children=list(parts.values()))\n")   # (parented parts broke the STEP export)
    r = pack(str(prog), str(tmp_path / "out"))
    assert (tmp_path / "out" / "cut" / "shelf.dxf").exists() and (tmp_path / "out" / "make" / "block.step").exists()
    assert r["made"] == 1 and any("plate" in p and "not a flat part" in p for p in r["problems"])
    import csv
    rows = list(csv.DictReader(open(tmp_path / "out" / "bom.csv")))
    shelf = next(x for x in rows if x["item"] == "shelf")
    assert shelf["material"].count("18") == 1                     # not "birch plywood 18 mm 18 mm"



def test_fab_pack_lays_a_slim_part_on_its_stock_face(tmp_path):
    """a wedge cut from 18 mm ply (8 x 18 x 68) is laid on its 18 mm face, not its largest face (its cut edge): it
    came out as 8 mm stock with a 66 x 16 outline"""
    from cad_bench.fab_pack import pack
    prog = tmp_path / "w.py"
    prog.write_text("from build123d import *\nparts = {'wedge': Box(68, 8, 18), 'top': Pos(0, 0, 40) * Box(200, 150, 18)}\n"
                    "PROCESS = {'wedge': 'wood', 'top': 'wood'}\n"
                    "MATERIALS = {'wedge': 'birch plywood 18 mm', 'top': 'birch plywood 18 mm'}\n")
    pack(str(prog), str(tmp_path / "out"))
    import csv
    rows = {x["item"]: x for x in csv.DictReader(open(tmp_path / "out" / "bom.csv"))}
    assert rows["wedge"]["material"] == "birch plywood 18 mm" and "68 x 8" in rows["wedge"]["notes"]


def test_require_reads_the_harness_mass(tmp_path):
    """REQUIRE on "mass_g" reads the harness's total mass (an FPV frame's own tally drifted 4 g from it)"""
    from occ_services import studio
    prog = ("from build123d import *\nparts = {'a': Box(10, 10, 10), 'b': Pos(20, 0, 0) * Box(10, 10, 10)}\n"
            "MASSES = {'a': 100, 'b': 50}\nREQUIRE = [{'output': 'mass_g', 'max': 120, 'why': 'light'}]\n"
            "JOINS = [['a', 'b', 'glue']]\nresult = Compound(children=list(parts.values()))\n")
    res = asyncio.run(studio.build(prog, tmp_path))
    row = res["require"][0]
    assert row["values"][0][1] == 150.0 and row.get("problems")


def test_fpv_motor_and_propeller_are_real_closed_parts():
    """a drone's props and motors are library parts, not discs and cylinders: valid, one solid, closed meshes for the
    collision checks, the blade within the hub's height (it dipped into the bell), CW and CCW the same prop mirrored"""
    import sys
    sys.path.insert(0, "occ_services")
    import pcad
    from kinematics import _manifold
    for spin in (1, -1):
        p = pcad.propeller(3.0, 3.0, 3, spin=spin)
        b = p.bounding_box()
        assert p.is_valid and len(p.solids()) == 1 and p.volume > 0 and _manifold(p) is not None
        assert b.min.Z > -0.05 and b.max.Z < 5.05 and 66 < max(b.size.X, b.size.Y) < 76.3
    for size in pcad.FPV_MOTORS:
        m = pcad.fpv_motor(size)
        assert m.is_valid and _manifold(m) is not None
        assert abs(m.bounding_box().size.X - pcad.FPV_MOTORS[size]["bell_d"]) < 0.5


def test_pcad_exports_every_public_part():
    """every public function and CONSTANT pcad defines is in __all__ (from pcad import * missed n20_gearmotor, N20,
    worm, blend_fairing, helmet_shell ...: the docs named parts a program could not use), unless listed as internal"""
    import ast
    import sys
    sys.path.insert(0, "occ_services")
    import pcad
    tree = ast.parse(open("occ_services/pcad.py").read())
    public = [n.name for n in tree.body if isinstance(n, ast.FunctionDef) and not n.name.startswith("_")] + \
        [t.id for n in tree.body if isinstance(n, ast.Assign) for t in n.targets
         if isinstance(t, ast.Name) and t.id.isupper() and not t.id.startswith("_")]
    missing = [n for n in public if n not in pcad.__all__ and n not in pcad._INTERNAL]
    assert not missing, missing


def test_smooth_cable_lies_in_a_curve_inside_its_route():
    """cable(smooth=True): one easy curve through a boxy route (leads are never rectangular), inside the route's
    corners (no bulge into a neighbour), its ends exactly on the route's first and last points"""
    import sys
    sys.path.insert(0, "occ_services")
    import pcad
    from kinematics import _manifold
    route = [(0, 0, 0), (20, 0, 0), (20, 0, -20), (60, 0, -20), (60, 10, -20), (65, 10, -22)]
    c = pcad.cable(route, od=2.3, smooth=True)
    b = c.bounding_box()
    assert c.is_valid and c.volume > 0 and _manifold(c) is not None
    assert b.min.X > -1.2 and b.max.X < 66.2 and b.min.Z > -23.2 and b.max.Z < 1.2
    import math
    length = c.volume / (math.pi * 2.3 ** 2 / 4)
    assert length <= sum(math.dist(a, b) for a, b in zip(route, route[1:]))   # it cuts the corners, never wanders


def test_pcb_envelope_parts_are_light_for_reuse(tmp_path, monkeypatch):
    """board.parts(envelope=True): the outline with its mounting holes and one solid of component boxes, no copper:
    what another design needs of a board (the 4-layer flight computer in full ran a rocket's checks out of 7 GB)"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Resistor_SMD:R_0805_2012Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    import vendor_parts
    monkeypatch.setattr(vendor_parts, "CACHE", tmp_path)
    b = pcb.Board("env", [(0, 0), (40, 0), (40, 25), (0, 25)], clearance=0.15)
    b.holes = [(3, 3, 3.2), (37, 3, 3.2)]
    for ref, at in (("R1", (10, 10)), ("R2", (30, 10))):
        b.place(ref, "Resistor_SMD:R_0805_2012Metric", at)
    b.net("A", [("R1", "2"), ("R2", "1")])
    full, env = b.parts(0.0), b.parts(0.0, envelope=True)
    assert set(env) <= {"env_pcb", "env_parts"} and "env_copper_top" in full
    assert env["env_pcb"].is_valid and len(env["env_pcb"].faces()) < len(full["env_pcb"].faces()) + 1
    assert abs(env["env_pcb"].volume - (b.outline.area - 2 * 3.1416 * 1.6 ** 2) * b.t) < 1.0   # less its 2 holes


def test_microswitch_end_stop_is_a_real_part():
    """the hobby end stop is a library part (a slider drew its own): body with its two mounting holes, three tabs, a
    hinged lever that is lower when pressed"""
    import sys
    sys.path.insert(0, "occ_services")
    import pcad
    from kinematics import _manifold
    free, down = pcad.microswitch(), pcad.microswitch(pressed=True)
    assert free.is_valid and down.is_valid and _manifold(free) is not None
    assert down.bounding_box().max.Z < free.bounding_box().max.Z - 1.0
    L, H, T = pcad.MICROSWITCH["body"]
    assert abs(free.bounding_box().size.X - L) < 0.5


def test_viewer_shows_a_catalogue_parts_real_model():
    """a catalogue board with a real model (boards.detail) is shown as that model where its envelope sits (the viewer
    showed every board as boxes); a part with none, or not from the catalogue, is shown as it is"""
    import sys
    sys.path.insert(0, "occ_services")
    from build123d import Box, Pos, Rot
    from boards import board, detail, display_shape
    plain = Box(5, 5, 5)
    assert display_shape(plain) is plain
    if detail("esp32_devkit") is None:
        pytest.skip("the ESP32's STEP is not fetchable here")
    b = Pos(10, 20, 5) * Rot(0, 0, 30) * board("esp32_devkit")
    d = display_shape(b)
    assert d is not b and len(d.faces()) > len(b.faces())
    assert (d.bounding_box().center() - b.bounding_box().center()).length < 3.0


def test_bolts_must_be_where_the_screws_are(tmp_path):
    """a BOLTS pattern where the model has no screw is reported (a stale 4-bolt pattern passed with margin 820 while
    the model's 3 screws were elsewhere); declared at the modelled screws it is clean"""
    from occ_services import studio
    prog = '''
from build123d import *
from pcad import socket_head_screw
parts = {"plate": Box(60, 60, 5) - Pos(20, 0, 0) * Cylinder(1.7, 20), "base": Pos(0, 0, -5) * Box(60, 60, 5)}
parts["screw_1"] = Pos(20, 0, 2.5) * Rot(180, 0, 0) * socket_head_screw("M3", 8, thread="pilot")
BOLTS = [{"name": "plate", "at": [%s], "axis": [0, 0, 1], "size": "M3", "force": [0, 0, 50], "tapped_in": "PETG"}]
JOINS = [["plate", "base", "screw thread"]]
result = Compound(children=list(parts.values()))
'''
    bad = asyncio.run(studio.build(prog % "[-20, 0, 0]", tmp_path / "a"))
    good = asyncio.run(studio.build(prog % "[20, 0, 0]", tmp_path / "b"))
    msg = lambda r: [p for p in studio.check_feedback(r) if "no modelled screw" in p]
    assert msg(bad) and not msg(good)


def test_pcb_routes_round_unplated_holes_and_checks_them(tmp_path, monkeypatch):
    """a footprint's unplated holes (an MX switch's centre and pegs) are obstacles: a track through one is reported,
    and the router goes round it (the router and check ignored them; KiCad's DRC found 21 on a macropad)"""
    import pytest
    pytest.importorskip("shapely")
    try:
        import pcb
        pcb.footprint("Button_Switch_Keyboard:SW_Cherry_MX_1.00u_PCB")
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:
        pytest.skip(f"KiCad footprints unavailable: {e}")
    import vendor_parts
    monkeypatch.setattr(vendor_parts, "CACHE", tmp_path)
    b = pcb.Board("np", [(0, 0), (60, 0), (60, 40), (0, 40)], clearance=0.15)
    b.place("SW1", "Button_Switch_Keyboard:SW_Cherry_MX_1.00u_PCB", (30, 20))
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (8, 20))
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (52, 20))
    b.net("A", [("R1", "2"), ("R2", "1")])
    holes = b.npth_holes()
    assert holes, "the MX footprint has unplated holes"
    hx, hy = holes[0][0], holes[0][1]
    b.tracks.append({"net": "A", "layer": "F", "pts": [(8.8, 20.0), (hx, hy), (51.2, 20.0)], "w": 0.25, "amps": None})
    assert any("npth" in p and " A " in f" {p} " for p in b.check())
    b.tracks = []
    assert pcb.route(b, "A", width=0.25, layers="F") == []
    assert not any("npth" in p for p in b.check())


def test_choices_required_for_moving_or_powered():
    """a moving / powered design justifies its actuators and power (CHOICES); a static one need not"""
    from occ_runner import choices_missing
    assert choices_missing({}) == []                                        # a bracket: nothing to justify
    elec = {"components": {"bat": {"kind": "battery"}, "m": {"kind": "motor"}}}
    assert "no CHOICES" in choices_missing({"ELECTRICAL": elec})[0]
    ok = {"drive motors": {"needs": "no backlash", "pick": "GM2804 gimbal BLDC", "over": "N20: backlash"},
          "battery": {"needs": "12 V for the gimbals", "pick": "3S LiPo 850", "over": "2S: too slow"}}
    assert choices_missing({"ELECTRICAL": elec, "CHOICES": ok}) == []
    bad = choices_missing({"ELECTRICAL": elec, "CHOICES": {"drive motors": {"pick": "N20"}}})
    assert any("lacks 'needs', 'over'" in m for m in bad) and any("power" in m for m in bad)


def test_sg90_holder_and_u_bracket():
    """the micro-servo bracket pair: the servo drops into the holder, the U bracket grips horn and idler pivot on the
    output axis and swings clear of the holder; the holder face is centred between the arms; the horn clears the shaft"""
    from pcad import (sg90, sg90_horn, sg90_holder, sg90_u_bracket, SG90_MID_Z, SG90_HOLDER_FACE, SG90_IDLER_Z1,
                      SG90_HORN_Z, SG90_ARM_T)
    from build123d import Rot
    h, u = sg90_holder(lead_side=1), sg90_u_bracket(17.5, 16.0)
    assert h.is_valid and u.is_valid and len(h.solids()) == 1 and len(u.solids()) == 1
    assert (h & sg90(horn=False)).volume < 1e-6 and (sg90_horn() & sg90(horn=False)).volume < 1e-6
    for a in (-90, -45, 0, 45, 90):
        assert (Rot(0, 0, a) * u & h).volume < 1e-6 and (Rot(0, 0, a) * u & sg90(horn=False)).volume < 1e-6
    hb, ub = h.bounding_box(), u.bounding_box()
    assert abs(hb.min.X - SG90_HOLDER_FACE) < 1e-6 and abs((hb.min.Z + hb.max.Z) / 2 - SG90_MID_Z) < 0.6   # (boss below)
    assert abs((ub.min.Z + ub.max.Z) / 2 - SG90_MID_Z) < 1e-6 and abs(ub.max.X - (17.5 + SG90_ARM_T)) < 1e-6
    assert abs(ub.max.Z - (SG90_HORN_Z + SG90_ARM_T)) < 1e-6 and abs(ub.min.Z - (SG90_IDLER_Z1 - SG90_ARM_T)) < 1e-6


def test_agent_build_opens_the_viewer_by_default(monkeypatch):
    """a build shows the design in the browser unless asked not to (or under tests / CI)"""
    from cad_bench.agent_build import view_default
    for k in ("PROMETHEUS_NO_VIEW", "CI", "PYTEST_CURRENT_TEST"):
        monkeypatch.delenv(k, raising=False)
    assert view_default(["agent_build", "p.py", "out/"])
    assert not view_default(["agent_build", "p.py", "out/", "--no-view"])
    monkeypatch.setenv("CI", "1")
    assert not view_default(["agent_build", "p.py", "out/"]) and view_default(["agent_build", "--view"])


def test_improve_list_reaches_the_summary():
    """IMPROVE and the stand-ins left become the viewer's "What next" list"""
    from cad_bench.agent_build import summarize
    res = {"improve": [{"what": "parallel jaws on a rail", "why": "the swinging jaw grips at one point"}],
           "placeholders": {"rx": "drawn as an envelope"}}
    s = summarize(res, {"ok": True})
    assert [x["what"] for x in s["improve"]] == ["parallel jaws on a rail", "Replace the stand-in 'rx' with the real part"]
    assert s["improve"][1]["parts"] == ["rx"]


def test_ball_joint_join_text_is_not_a_ball_carriage():
    """"ball carriage" / "ball bearing" in a join's text is not a ball joint (the desk arm's rail carriages)"""
    from function_check import _BALL_JOINT
    assert _BALL_JOINT.search("ball and socket") and _BALL_JOINT.search("snap-in ball")
    assert not _BALL_JOINT.search("press fit (ball carriage captive on its rail)")
    assert not _BALL_JOINT.search("ball bearing press fit") and not _BALL_JOINT.search("ballast glued")


def test_grouped_declarations_normalize_to_the_checked_names():
    """LOADS and ACTUATORS fill the names the checks read; the old names win; a warm namespace forgets a dropped LOADS"""
    from occ_runner import normalize_decls
    ns = {"LOADS": {"springs": [{"k": 1}], "external": [{"part": "p"}]},
          "JOINTS": [{"name": "elbow"}], "MOTION": {"param": "G"},
          "ACTUATORS": {"elbow": {"stall_Nm": 3.0, "safety": 2}, "G": {"stall_Nm": 1.0}}}
    normalize_decls(ns)
    assert ns["SPRINGS"] == [{"k": 1}] and ns["EXTERNAL_LOADS"] == [{"part": "p"}]
    assert ns["TORQUE_LIMIT"] == {"elbow": 1.5} and ns["ACTUATOR_TORQUE"] == {"G": 1.0}
    del ns["LOADS"]                                      # (the next warm round no longer declares it)
    normalize_decls(ns)
    assert "SPRINGS" not in ns and "EXTERNAL_LOADS" not in ns and ns["TORQUE_LIMIT"] == {"elbow": 1.5}
    old = {"TORQUE_LIMIT": {"elbow": 0.4}, "JOINTS": [{"name": "elbow"}], "ACTUATORS": {"elbow": {"stall_Nm": 3.0}}}
    assert normalize_decls(old)["TORQUE_LIMIT"] == {"elbow": 0.4}


def test_agent_build_stops_when_the_viewer_asks(tmp_path):
    """Stop in the viewer writes out/stop.request; a --view round polling it exits 5 with a pointer to the feedback"""
    import subprocess, sys, time
    code = ("import time, json, os, sys\nsys.path.insert(0, '.')\nfrom cad_bench.agent_build import _watch_stop\n"
            f"_watch_stop({str(tmp_path)!r}, time.time())\ntime.sleep(0.2)\n"
            f"open(os.path.join({str(tmp_path)!r}, 'stop.request'), 'w').write(str(time.time()))\ntime.sleep(5)\n")
    t = time.time()
    p = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=str(BACKEND), timeout=20)
    assert p.returncode == 5 and '"stopped": true' in p.stdout and time.time() - t < 4


def test_agent_round_fills_its_preview_version(tmp_path):
    """agent_build --view: the round's results land in the version round_started previewed, if the code is the same"""
    import json
    from cad_bench.studio_view import Store, _preview_version, code_hash
    prog = tmp_path / "p.py"
    prog.write_text("x = 1\n")
    st = Store(str(tmp_path / "out"), str(prog))
    n = st.new_version(prog.read_text(), "agent_build", "agent_build round")
    st.update_meta(n, status="agent")
    rnd = tmp_path / "out" / "agent_round.json"
    rnd.write_text(json.dumps({"v": n, "hash": code_hash("x = 1\n")}))
    assert _preview_version(st, tmp_path / "out", "x = 1\n") == n and not rnd.exists()
    rnd.write_text(json.dumps({"v": n, "hash": code_hash("x = 1\n")}))
    assert _preview_version(st, tmp_path / "out", "x = 2\n") is None      # (edited since: a version of its own)


def test_copied_from_skips_a_viewer_version_of_a_design(tmp_path):
    """the viewer builds versions/vNNNN/program.py, a snapshot of a tracked design: not a copy of it"""
    import json
    from cad_bench.agent_build import copied_from
    src = Path(__file__).resolve().parent.parent / "cad_bench/projects/overnight/generalist_style_gripper.py"
    (tmp_path / "program.py").write_text(src.read_text())
    assert copied_from(str(tmp_path / "program.py"))                  # a bare copy is flagged
    (tmp_path / "meta.json").write_text(json.dumps({"program": str(src)}))
    assert copied_from(str(tmp_path / "program.py")) is None


def test_board_real_model_keeps_its_colours():
    """the viewer shows a catalogue board's real model in its render_solids colours, not one flat colour"""
    import pytest
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "occ_services"))
    from boards import board, display_shape
    shp = display_shape(board("esp32_devkit"))
    if not str(getattr(shp, "label", "")).startswith("board:") or not shp.children:
        pytest.skip("no ESP32 STEP model here")
    assert len({str(c.color) for c in shp.children if c.color is not None}) >= 3


def test_gallery_recent_lists_only_edited_designs(tmp_path, monkeypatch):
    import json
    from cad_bench import studio_view as sv
    home = tmp_path / "home"
    monkeypatch.setenv("STUDIO_VIEW_HOME", str(home))
    monkeypatch.setenv("STUDIO_VIEW_RECENT", str(tmp_path / "recent.json"))
    assert sv._scratch(Path("/x/.claude/worktrees/agent-1/a.py")) and not sv._scratch(Path.home() / "prometheus_studio" / "a")
    monkeypatch.setattr(sv, "_scratch", lambda p: False)       # (this test's sessions live in a temp folder)
    rows = []

    def session(o, prog, codes):
        (o / "view").mkdir(parents=True)
        (o / "view" / "state.json").write_text("{}")
        for i, c in enumerate(codes, 1):
            (o / "versions" / f"v{i:04d}").mkdir(parents=True)
            (o / "versions" / f"v{i:04d}" / "program.py").write_text(c)
        rows.append({"out": str(o), "program": str(prog), "t": 0})
    session(home / "opened", "opened.py", ["a"])                           # (opened, never edited)
    session(home / "toggled", "toggled.py", ["a", "a", "a"])               # (parts hidden and shown: rebuilds only)
    session(home / "edited", "edited.py", ["a", "b"])
    (home / "edited" / "versions" / "v0002" / "view.jpg").write_bytes(b"\xff\xd8")   # (the viewer's picture of it)
    session(tmp_path / "elsewhere", tmp_path / "edited.py", ["a"])              # (the same design, another session)
    session(tmp_path / "check_run", sv.PROJECTS / "phone_stand.py", ["a"])      # (a check run on a gallery design)
    session(tmp_path / "new", tmp_path / "new_design.py", ["a"])                # (made from scratch elsewhere)
    (tmp_path / "recent.json").write_text(json.dumps(rows))
    rec = sv.gallery_recent()
    assert sorted(r["name"] for r in rec) == ["edited", "new design"]
    assert next(r for r in rec if r["name"] == "edited")["thumb"].endswith("v0002/view.jpg")


def test_looks_flags_a_primitive_stand_in_and_tiny_rounds():
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))
    from build123d import Axis, Box, Cylinder, Pos, fillet
    import form_check as fc
    import pcad
    servo = Box(22.8, 12.2, 22.7) + Pos(0, 0, 4) * Box(32.2, 12.2, 2.5) + Pos(6, 0, 12) * Cylinder(5.9, 4)  # case, tabs, boss
    plate = pcad.edge_break(Box(80, 40, 4), 0.6)
    nice = pcad.edge_break(fillet(Box(80, 40, 4).edges().filter_by(Axis.Z), 3.0), 0.6)
    r = fc.looks_report([("servo", servo), ("screw", Cylinder(1.5, 20)), ("plate", plate), ("nice", nice)],
                        bought=["servo", "screw"])
    assert [x["part"] for x in r["stand_ins"]] == ["servo"]
    assert r["small_rounds"] == ["plate"]


def test_looks_see_through_flags_the_pcb_through_a_slot_not_a_closed_box():
    from build123d import Box, Pos
    import form_check as fc
    tray = Pos(0, 0, 10) * Box(80, 60, 20) - Pos(0, 0, 12) * Box(76, 56, 20)      # 2 mm walls, a 2 mm floor
    lid = Pos(0, 0, 21) * Box(80, 60, 2)
    slot = Pos(20, 0, 21) * Box(6, 30, 4)                                          # a 6 x 30 slot in the lid
    pcb = Pos(0, 0, 6) * Box(70, 50, 1.6)
    r = fc.looks_report([("tray", tray), ("lid", lid - slot), ("pcb", pcb)], process={"pcb": "pcb"}, inside=["pcb"])
    seen = r["see_through"]
    assert [x["part"] for x in seen] == ["pcb"] and seen[0]["mm2"] > 100
    assert abs(seen[0]["at"][0] - 20) < 4 and abs(seen[0]["at"][1]) < 16
    assert "the PCB shows through a gap" in " ".join(studio._looks_feedback({"edge_breaks": {"see_through": seen}}))
    assert fc.see_through([("tray", tray), ("lid", lid), ("pcb", pcb)], ["pcb"]) == []
    assert fc.see_through([("tray", tray), ("lid", lid - slot), ("pcb", pcb)], ["pcb"], hidden_ok=["pc*"]) == []


def test_assembly_sequence():
    from assembly_seq import sequence
    from build123d import Box, Cylinder, Pos, Rot
    # (a) two blocks on a dowel: they slide off it one at a time
    a = Pos(-20, 0, 0) * Box(40, 30, 30) - Pos(-10, 0, 0) * Rot(0, 90, 0) * Cylinder(4, 20)
    b = Pos(20, 0, 0) * Box(40, 30, 30) - Pos(10, 0, 0) * Rot(0, 90, 0) * Cylinder(4, 20)
    r = sequence({"a": a, "b": b, "dowel_1": Rot(0, 90, 0) * Cylinder(4, 40), "screw_1": Pos(0, 0, 30) * Cylinder(2, 10)})
    assert r["steps"] == 3 and not r["stuck"] and not r["glue_ups"] and "screw_1" not in str(r["order"])
    # (b) four posts, rails pegged into them at both ends (x rails along x, y rails along y): a rail alone is stuck,
    # a side (two posts + their rail) slides off the cross rails' pegs: one glue-up
    P, L, parts = 30, 200, {}
    for i, (x, y) in enumerate([(0, 0), (L, 0), (0, L), (L, L)]):
        parts[f"post_{i}"] = Pos(x, y, 100) * Box(P, P, 200)
    for n, ax, at in (("rail_x0", 0, 0), ("rail_x1", 0, L), ("rail_y0", 1, 0), ("rail_y1", 1, L)):
        if ax == 0:
            rail = Pos(L / 2, at, 150) * Box(L - P, 20, 40) + [Pos(x, at, 150) * Rot(0, 90, 0) * Cylinder(4, 30)
                                                                for x in (P / 2, L - P / 2)]
        else:
            rail = Pos(at, L / 2, 100) * Box(20, L - P, 40) + [Pos(at, y, 100) * Rot(90, 0, 0) * Cylinder(4, 30)
                                                                for y in (P / 2, L - P / 2)]
        parts[n] = rail
        for p in [k for k in parts if k.startswith("post")]:
            parts[p] = parts[p] - rail
    r = sequence(parts)
    assert not r["stuck"] and len(r["glue_ups"]) == 1 and len(r["glue_ups"][0]) == 3
    fb = studio.check_feedback({"assembly_seq": r, "parts": [{"name": n} for n in parts]})
    assert any("Build order" in f and "1 step(s)" in f for f in fb)
    # (c) the same frame built tilted 6 deg (a macropad at its typing angle): still one glue-up, nothing stuck
    tilt = {k: Rot(6, 0, 0) * v for k, v in parts.items()}
    r = sequence(tilt)
    assert not r["stuck"] and len(r["glue_ups"]) == 1


def test_streamed_part_has_its_final_colour(tmp_path):
    """A part shown while the program runs gets the colour the finished build gives it, though COLORS / PURCHASED come
    at the end and name constants defined there (the Lamborghini's GREY, the macropad's BOARD_PARTS)."""
    import io
    import occ_runner as R
    from cad_bench import studio_view_geom as G
    code = ("from build123d import *\nparts = {}\nparts['body'] = Box(10, 10, 10)\nparts['motor'] = Pos(20, 0, 0) * Box(5, 5, 5)\n"
            "parts['cap'] = Pos(40, 0, 0) * Box(5, 5, 5)\nBOUGHT = ['cap']\nPURCHASED = BOUGHT\nGREY = '#9EA3A8'\n"
            "COLORS = {n: GREY for n in parts}\nCOLORS.update({'motor': '#C8102E'})\nMATERIALS = {'cap': 'clear acrylic'}\n")

    class S(G._PartStream):
        def send(self, name, shape, **extra):
            self.sent[name] = id(shape); self.keep.append(shape); got[name] = extra
            return True
    got = {}
    G._exec_program(R, code, io.StringIO(), None, S(R, code, tmp_path, 0.05))
    assert got["body"]["color"] == "#9ea3a8" and got["motor"]["color"] == "#c8102e"
    assert got["cap"]["purchased"] and got["cap"]["material"] == "clear acrylic" and not got["body"]["purchased"]


def test_electrical_counts_a_connection_s_conductors_once():
    """a + / - pair and a motor's three phase leads are several wire entries between the same two components (each
    its own gauge, route and modelled cable): the connection's current is counted once in the tree, each conductor
    checked against it, and the tree is not a loop"""
    from electrical import report
    decl = {"components": {
        "battery": {"kind": "battery", "cells": 4, "chem": "lipo", "capacity_mAh": 1500, "c_cont": 75, "c_burst": 150},
        "xt60": {"kind": "connector", "type": "XT60"},
        "esc": {"kind": "esc", "v_in": [7, 26], "channels": 4, "cont_A": 45, "burst_A": 55},
        "fc": {"kind": "load", "v_in": [7, 26], "A": 0.4},
        **{f"motor_{k}": {"kind": "motor", "v_in": [7, 26], "avg_A": 4.0, "max_A": 12.0} for k in range(1, 5)}},
        "wires": [{"from": "battery", "to": "xt60", "gauge": "14AWG", "length_mm": 80, "cable": f"battery_lead_{n}"} for n in ("pos", "neg")]
        + [{"from": "xt60", "to": "esc", "gauge": "14AWG", "length_mm": 40, "cable": f"pigtail_{n}"} for n in ("pos", "neg")]
        + [{"from": "esc", "to": f"motor_{k}", "gauge": "20AWG", "kind": "phase", "length_mm": 100, "cable": f"lead_{k}_{c}"}
           for k in range(1, 5) for c in "abc"]
        + [{"from": "esc", "to": "fc", "gauge": "28AWG", "length_mm": 30}, {"from": "fc", "to": "esc", "kind": "signal"}]}
    rep = report(decl)
    assert rep["problems"] == [], rep["problems"]
    assert abs(rep["battery"]["peak_A"] - 48.4) < 1e-6 and abs(rep["battery"]["avg_A"] - 16.4) < 1e-6   # 4 motors + the FC, once
    pair = [w for w in rep["wires"] if w["from"] == "battery"]
    assert len(pair) == 2 and all(abs(w["peak_A"] - 48.4) < 1e-6 for w in pair)      # each conductor the whole current
    phase = [w for w in rep["wires"] if w["to"] == "motor_1"]
    assert len(phase) == 3 and all(abs(w["peak_A"] - 12.0 * 0.82) < 1e-6 for w in phase)
    assert not any("loops back" in p for p in rep["problems"])


def test_propeller_lofts_at_every_common_size():
    """pcad.propeller: a 5 x 3 on a 13 mm hub failed to loft through every station at once while each pair lofted;
    the blade is lofted piecewise then, and every common size builds one valid solid"""
    from pcad import propeller
    for d_in, p_in, hub_d, hub_h, bore in ((5, 3, 13, 7, 5), (5, 3, 13, 9, 5), (5, 4.3, 13, 7, 5), (3, 3, 7, 5, 1.6), (5, 5, 7, 5, 5)):
        for spin in (1, -1):
            p = propeller(d_in, p_in, 3, spin, hub_d=hub_d, hub_h=hub_h, bore=bore)
            assert p.is_valid and len(p.solids()) == 1 and p.volume > 100, (d_in, p_in, hub_d, hub_h, spin)


PROGRAM_FILE = '''
import os
from build123d import *
HERE = os.path.dirname(os.path.abspath(__file__))            # a program next to its SolidCraft design reads it from here
assert HERE == {here!r}, HERE
result = Box(10, 10, 10)
'''


def test_a_checked_program_knows_its_file(tmp_path):
    """the runner's program gets ``__file__`` (as the look tier's does): a SolidCraft program finds its .sc beside it"""
    from occ_services import studio
    res = asyncio.run(studio.build(PROGRAM_FILE.format(here=str(tmp_path)), tmp_path / "a",
                                   flags={"program_file": str(tmp_path / "prog.py")}))
    assert res["ok"], res.get("traceback") or res.get("error")
