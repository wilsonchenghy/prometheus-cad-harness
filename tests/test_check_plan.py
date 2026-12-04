"""The check plan (occ_services/check_plan.py): the registry owns every result key the feedback reads, INTENT / CHECKS
turn checks down only where allowed, every feedback item is attributed to its check, and a crashed check is reported."""
import inspect
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))

from occ_services import check_plan as cp  # noqa: E402
from occ_services import studio  # noqa: E402


def test_registry_owns_every_key_the_feedback_reads():
    src = inspect.getsource(studio.check_feedback) + inspect.getsource(studio._looks_feedback)
    read = set(re.findall(r'res(?:\.get\(|\[)"([a-z_]+)"', src))
    owned = {k.partition(".")[0] for c in cp.REGISTRY for k in c.keys} | set(cp.CONTEXT_KEYS)
    assert read - owned == set(), f"check_feedback reads keys no check_plan row owns: {sorted(read - owned)}"
    assert len({c.id for c in cp.REGISTRY}) == len(cp.REGISTRY)


def test_no_intent_blocks_everything():
    p = cp.plan_for("parts = {}\n")
    assert p.intent == ("mechanism",) and p.job_flags() == {} and not p.problems
    assert {c for c, v in p.levels.items() if v != "block"} == {c.id for c in cp.REGISTRY if c.default != "block"}
    assert set(p.levels.values()) == {"block", "advisory"}            # only the default-advisory looks measures


def test_default_advisory_can_be_made_to_block():
    p = cp.plan_for('CHECKS = {"edge_breaks": "block"}\n')
    assert p.levels["edge_breaks"] == "block" and "edge_breaks" not in p.reasons
    p = cp.plan_for('INTENT = "mvp"\n')
    assert p.levels["edge_breaks"] == "advisory" and p.levels["stand_ins"] == "advisory"


def test_intents_and_overrides():
    p = cp.plan_for('INTENT = "mvp"\n')
    assert p.levels["stacked_faces"] == "advisory" and p.levels["feature_audit"] == "advisory"
    assert p.levels["motion"] == "block" and p.levels["interference"] == "block" and p.levels["fastening"] == "block"
    p = cp.plan_for('INTENT = "styled"\n')
    assert p.levels["fastening"] == "advisory" and p.levels["stacked_faces"] == "block"
    # two intents: turned down only where both agree (a styled MVP is still fastened and still has clean form)
    p = cp.plan_for('INTENT = ("mvp", "styled")\n')
    assert p.levels["fastening"] == "block" and p.levels["stacked_faces"] == "block" and p.levels["feature_audit"] == "advisory"
    # a single check off, with a reason: the runner skips the work when every check behind the switch is off
    p = cp.plan_for('CHECKS = {"form": "off: a wireframe concept, plates are placeholders"}\n')
    assert p.levels["stacked_faces"] == p.levels["pass_through"] == "off" and p.job_flags() == {"form": False, "looks": False}
    assert not p.problems
    p = cp.plan_for('INTENT = "mvp"\nCHECKS = {"stacked_faces": "block"}\n')
    assert p.levels["stacked_faces"] == "block" and "stacked_faces" not in p.reasons


def test_bad_declarations_block():
    assert cp.plan_for('CHECKS = {"fastening": "off"}\n').problems                 # no reason
    assert cp.plan_for('CHECKS = {"interference": "off: trust me"}\n').problems   # locked group
    p = cp.plan_for('CHECKS = {"interference": "off: trust me"}\n')
    assert p.levels["interference"] == "block"
    assert cp.plan_for('INTENT = "pretty"\n').problems
    assert cp.plan_for('INTENT = "m" + "vp"\n').problems                           # not a literal
    assert cp.plan_for('CHECKS = {"nonsense": "advisory: x"}\n').problems


RES = {"parts": [{"name": n, "solids": 1} for n in ("a", "b", "c")], "purchased": [],
       "floating_parts": ["c"],
       "stacked_faces": [{"a": "a", "b": "b", "gap_mm": 2.0, "area_mm2": 400, "at": [0, 0, 0]}],
       "function": {"attachment": {"loose": ["c"], "problems": ["'c' is not fastened to anything"]}},
       "check_errors": [{"check": "pass_through", "error": "ModuleNotFoundError: No module named 'shapely'"}]}


def test_attribution_and_split():
    items = cp.attribute(RES, studio.check_feedback)
    assert sorted(c for c, _ in items) == ["fastening", "floating", "harness", "stacked_faces"]
    assert [t for _, t in items] == studio.check_feedback(dict(RES))                 # same items, same order
    s = cp.split(RES, cp.plan_for('INTENT = "mvp"\n'), studio.check_feedback)
    assert len(s["feedback"]) == 3 and len(s["advisory"]) == 1 and s["advisory"][0].startswith("Form:")
    assert s["by_check"]["stacked_faces"] == {"level": "advisory", "n": 1}
    s = cp.split(RES, cp.plan_for(""), studio.check_feedback)
    assert s["feedback"] == studio.check_feedback(dict(RES)) and not s["advisory"]  # no plan: as before


def test_crashed_check_is_not_a_clean_check():
    fb = studio.check_feedback({"parts": [], "check_errors": RES["check_errors"]})
    assert len(fb) == 1 and fb[0].startswith("NOT CHECKED: the pass_through check crashed")


def test_stacked_faces_needs_air_between():
    from build123d import Align, Box, Pos
    from form_check import stacked_faces
    A = (Align.CENTER, Align.CENTER, Align.MIN)
    # a 1 mm pad seated under a 1.5 mm roof: underside and top are 2.5 mm apart with solid between: not a gap
    assert stacked_faces([("pad", Pos(0, 0, 20) * Box(30, 30, 1, align=A)), ("roof", Pos(0, 0, 21) * Box(40, 40, 1.5, align=A))]) == []
    # two plates 2 mm apart in air: the doubled plate it is for
    got = stacked_faces([("p1", Box(40, 40, 3, align=A)), ("p2", Pos(0, 0, 5) * Box(40, 40, 3, align=A))])
    assert len(got) == 1 and got[0]["gap_mm"] == 2.0
    # a reveal of exactly 3 mm is deliberate
    assert stacked_faces([("p1", Box(40, 40, 3, align=A)), ("p2", Pos(0, 0, 6) * Box(40, 40, 3, align=A))]) == []


def test_not_declared_names_the_checks_that_did_not_run():
    p = cp.plan_for("")
    nd = p.not_declared('MOTION = [{"param": "A"}]\nJOINTS: list = []\nMASSES = {}\nX == 1\n')
    assert "motion" not in nd and "joints" not in nd and "motion_load" not in nd
    assert nd["structure"] == ["STRUCTURE"] and nd["joint_torque"] == ["TORQUE_LIMIT"]
    assert set(cp.NEEDS) <= set(cp.BY_ID)
    un = p.unchecked('MOTION = []\nJOINTS = []\n')
    assert set(un) == {"actuators", "joint_torque", "drive", "structure", "electrical"}
    assert cp.plan_for('INTENT = "styled"\n').unchecked("") == {}


def test_cnc_corner_is_judged_by_what_the_cutter_leaves():
    import math
    from build123d import Align, Box, Polyline, Pos, extrude, make_face
    from cnc_check import cnc_report
    C = (Align.CENTER, Align.CENTER, Align.MIN)
    plate = Box(80, 80, 10, align=C)
    square = plate - Pos(0, 0, 4) * Box(30, 30, 6.1, align=C)
    assert len(cnc_report(square)["sharp_corners"]) == 4                    # real 90 deg inside corners: still found
    pts = [(15 * math.cos(math.radians(a)), 15 * math.sin(math.radians(a))) for a in range(0, 360, 6)]
    faceted = plate - Pos(0, 0, 4) * extrude(make_face(Polyline(*pts, close=True)), 6.1)
    assert cnc_report(faceted)["sharp_corners"] == []                       # 6 deg a vertex: the cutter leaves 1.4 um
    pts = [(15 * math.cos(math.radians(a)), 15 * math.sin(math.radians(a))) for a in range(0, 360, 45)]
    octagon = plate - Pos(0, 0, 4) * extrude(make_face(Polyline(*pts, close=True)), 6.1)
    assert len(cnc_report(octagon)["sharp_corners"]) == 8                   # 45 deg a vertex leaves 0.08 mm: found


def test_every_check_that_could_not_run_says_so():
    fb = studio.check_feedback({"parts": [],
                                "feature_audit": [{"kind": "error", "why": "feature audit failed: boom"}],
                                "spec_report": {"error": "spec check failed: boom"},
                                "stance": {"unchecked": ["case 'stand': CG margin not computed (ValueError: x)"]},
                                "motion": [{"param": "A", "value": 10, "ok": True, "unchecked": ["gear mesh (KeyError: 'g')"]}]})
    assert len(fb) == 4 and all(f.startswith("NOT CHECKED") for f in fb), fb


def test_mesh_interference_reports_a_pair_it_could_not_check():
    from build123d import Box, Pos
    import kinematics
    class Bad:                                       # a shape whose measurements fail
        def bounding_box(self):
            raise RuntimeError("no box")
    un = []
    got = kinematics.mesh_interference([("a", Box(10, 10, 10)), ("b", Pos(5, 0, 0) * Box(10, 10, 10)), ("bad", Bad())],
                                       unchecked=un)
    assert any(r["a"] == "a" and r["b"] == "b" for r in got)            # the real overlap is still found
    assert len(un) == 1 and "'bad' could not be measured" in un[0]


def test_alike_items_are_one_line_and_the_matrix_still_sees_each():
    from cad_bench.check_matrix import _present
    one = ("Fastening: '{0}' is not fastened to anything: it only rests against ['{1}']. Screw, bolt, pin or strap it "
           "(model the fastener), or declare how it is held in JOINS = [['{0}', '{1}', 'glue']].")
    items = [("fastening", one.format(a, b)) for a, b in (("base", "s1"), ("arm", "s2"), ("cap", "s3"))]
    items.insert(1, ("floating", "Floating parts: 'x' do not touch the rest of the assembly."))
    g = cp.group(items)
    assert [n for _, _, n in g] == [3, 1] and g[0][1].startswith("[3 alike] Fastening: 'base'") and "'cap' is not" in g[0][1]
    assert cp.group(items[:3]) == [(c, t, 1) for c, t in items[:3]]          # two alike: left as they are
    lines = [t for _, t, _ in g]
    assert all(_present(t, lines) for _, t in items)                         # every item is still in the grouped text
    assert not _present(one.format("lid", "s9"), lines)
    s = cp.split({"parts": [], "function": {"attachment": {"problems": [t[len("Fastening: "):] for _, t in items if t.startswith("Fast")]}}},
                 cp.plan_for(""), studio.check_feedback)
    assert len(s["feedback"]) == 1 and s["by_check"]["fastening"]["n"] == 3


def test_twins_holds_a_port_to_the_checks_its_original_gets():
    """check_matrix twins: a SolidCraft port must be judged as its build123d original: the same checks, as often,
    with the same items. One extra item, or a check that stays quiet on the port only, is a difference."""
    from cad_bench.check_matrix import twins
    suite = {"designs": [{"name": "a"}, {"name": "a_sc", "twin": "a"}, {"name": "b_sc", "twin": "b"}]}
    item = "Fastening: 'cap' is not fastened to anything: it only rests against ['base']."
    row = lambda fb, n: {"ok": True, "feedback": fb, "advisory": [], "wall_s": 9,
                         "by_check": {"fastening": {"n": n, "level": "block"}} if n else {}}
    same, differ = twins({"designs": {"a": row([item], 1), "a_sc": row([item], 1)}}, suite)
    assert not differ and same[0].startswith("a_sc vs a: same (1 blocking")
    ls, differ = twins({"designs": {"a": row([item], 1), "a_sc": row([], 0)}}, suite)
    assert differ and "fastening 1 / 0" in ls[0] and ls[1].startswith("   only a: Fastening: 'cap'")
    ls, differ = twins({"designs": {"b_sc": row([], 0)}}, suite)                  # its twin not run: not a pass
    assert differ and "not in this run" in ls[0]
    ls, differ = twins({"designs": {"a": row([], 0), "a_sc": {"ok": False, "error": "boom"}}}, suite)
    assert differ and "builds True / False" in ls[0]


def test_joint_torque_limit_found_by_the_joint_name_as_stance_uses_it():
    """The sweep labels a joint by its part; STANCE / ACTUATORS by JOINTS' "name". One TORQUE_LIMIT keyed by name
    must reach the gravity-torque check too (on the robot dog it was keyed one way and matched only the other)."""
    from occ_runner import _joint_torques
    joints = [{"joint": "thigh", "type": "revolute", "axis": [[0, 0, 0], [0, 1, 0]], "range": [-90, 90], "moving": ["m"]}]
    mass = {"parts": {"m": {"g": 100.0, "cg": [0.0, 0.0, -100.0]}}}
    ns = {"JOINTS": [{"name": "hip_fl", "part": "thigh"}], "TORQUE_LIMIT": {"hip_fl": 0.05}}
    r = _joint_torques(joints, mass, ns)[0]
    assert r["joint"] == "hip_fl" and r["part"] == "thigh" and r["limit_Nm"] == 0.05
    r = _joint_torques(joints, mass, {"TORQUE_LIMIT": {"thigh": 0.07}})[0]          # unnamed joints: by part, as before
    assert r["joint"] == "thigh" and r["limit_Nm"] == 0.07 and "part" not in r


def test_spec_size_with_a_free_axis():
    from build123d import Box
    from pcad import check_spec
    b = Box(140, 96, 30)
    assert check_spec(b, {"size": [140, 96, None]})["passed"]
    r = check_spec(b, {"size": [150, 96, None]})
    assert not r["passed"] and "bbox size X" in r["failures"][0]


def test_drive_step_through_a_declared_screwed_join():
    from build123d import Box, Pos
    from function_check import drive_report
    servo, link = Box(20, 20, 20), Pos(0, 0, 12.2) * Box(20, 20, 4)       # 0.2 mm off the horn face (z 10)
    drives = [{"name": "hip", "path": ["servo", "link"]}]
    assert drive_report([("servo", servo), ("link", link)], drives)[0]["problems"]
    r = drive_report([("servo", servo), ("link", link)], drives, joins=[["link", "servo", "screwed (4 x M3 horn)"]])[0]
    assert not r["problems"] and r["steps"][0]["how"].startswith("declared in JOINS")
    r = drive_report([("servo", servo), ("link", link)], drives, joins=[["link", "servo", "press fit"]])[0]
    assert r["problems"]                                                       # a press fit is not a torque path
