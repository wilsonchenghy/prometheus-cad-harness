"""SolidCraft as a geometry backend (occ_services/scraft.py, scdesign.py): the bridge loads a design's bodies as harness
parts with its parameters set, the design helpers build what build123d builds, edits are read back, and the phone
stand port matches the build123d program. Skipped where solidcraft-cli is not installed (docs/handoff/solidcraft.md)."""
import os
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
sys.path.insert(0, BACKEND)
bd = pytest.importorskip("build123d")
scraft = pytest.importorskip("scraft")
try:
    scraft.cli()
except scraft.SolidCraftError:
    pytest.skip("solidcraft-cli not installed", allow_module_level=True)

from scdesign import Design                                  # noqa: E402

STAND = os.path.join(BACKEND, "cad_bench", "projects", "solidcraft", "phone_stand.sc")


@pytest.fixture(scope="module")
def plate(tmp_path_factory):
    """a parametric plate with a bore and a joined boss, rounded by the harness's edge rule"""
    path = str(tmp_path_factory.mktemp("sc") / "plate.sc")
    with Design() as d:
        d.param("T", 8)
        d.param("L", 60)
        p = d.profile("plate", [(0, 0), ("L", 0), ("L", 40), (0, 40)], 5.0, "T")
        d.fuse(p, d.cylinder(None, 6.0, 10.0, ("L / 2", 20.0, "T")))
        d.cut(p, d.cylinder(None, 2.5, 40.0, ("L / 2", 20.0, -5.0)))
        d.edge_break(p, 1.0, keep=lambda e: e["mid"][2] < 0.05)
        d.save(path)
    return path


def _b3d_plate(T=8.0, L=60.0):
    from pcad import rounded_profile, edge_break
    p = rounded_profile([(0, 0), (L, 0), (L, 40), (0, 40)], 5.0, T)
    p += bd.Pos(L / 2, 20, T + 5) * bd.Cylinder(6, 10)
    p -= bd.Pos(L / 2, 20, 15) * bd.Cylinder(2.5, 40)
    return edge_break(p, 1.0, keep=lambda e: e.center().Z < 0.05)


@pytest.mark.parametrize("T,L", [(8.0, 60.0), (12.0, 75.0)])
def test_design_matches_build123d_and_follows_parameters(plate, T, L):
    got = scraft.parts(plate, T=f"{T} mm", L=f"{L} mm")["plate"]
    ref = _b3d_plate(T, L)
    assert got.is_valid
    assert abs(got.volume - ref.volume) < 1e-6 * ref.volume
    assert abs(got.area - ref.area) < 1e-6 * ref.area
    assert (ref - got).volume < 1e-3 and (got - ref).volume < 1e-3


def test_parts_are_cached_by_content(plate):
    import time
    scraft.parts(plate, T="9 mm")
    t = time.time()
    scraft.parts(plate, T="9 mm")
    assert time.time() - t < 1.0


def test_values_and_diff(plate, tmp_path):
    v = scraft.values(plate, T="11 mm")
    assert v["T"] == pytest.approx(11.0) and v["L"] == pytest.approx(60.0)
    edited = str(tmp_path / "edited.sc")
    with scraft.Session(design=plate) as s:
        s.call("set_parameter", name="L", value="70 mm")
        s.save(edited)
    d = scraft.diff(plate, edited)
    assert d["params"]["changed"] == {"L": {"was": "60.0 mm", "now": "70 mm"}}
    assert "plate" in d["bodies"]
    assert "parameter L: 60.0 mm -> 70 mm" in scraft.describe_diff(d)


def test_watched_by_the_statement_cache(plate):
    import reactive
    scraft.parts(plate)
    assert os.path.abspath(plate) in reactive.WATCHED


def test_join_of_touching_tools_stays_one_body():
    """the phone stand's hinge knuckle: a cylinder that only touches the base along a line, joined with the web box
    that overlaps both. SolidCraft's union-all refuses the set (SMLib boolean: no radial edge use); the helper joins
    the tools first, keeps one body, and says so in its notes. The result matches build123d."""
    from pcad import rounded_profile
    with Design() as d:
        b = d.profile("base", [(-142, -48), (14, -48), (14, 48), (-142, 48)], 12.0, 12.0, z0=3.0)
        d.fuse(b, d.cylinder(None, 6.0, 12.0, (0, 22.0, 21.0), "Y"), d.box(None, (12, 12, 8), (0, 28, 17)))
        assert d.bodies() == ["base"]
        assert d.notes and d.notes[0]["fallback"] == "tools joined first"
        got = d.body_shape("base")
    ref = bd.Pos(0, 0, 3) * rounded_profile([(-142, -48), (14, -48), (14, 48), (-142, 48)], 12.0, 12)
    ref += bd.Pos(0, 28, 21) * bd.Rot(90, 0, 0) * bd.Cylinder(6, 12) + bd.Pos(0, 28, 17) * bd.Box(12, 12, 8)
    assert abs(got.volume - ref.volume) < 1e-6 * ref.volume


@pytest.mark.skipif(not os.path.exists(STAND), reason="no phone_stand.sc")
@pytest.mark.parametrize("values", [{"NOTCH": 0}, {"NOTCH": 3}, {"NOTCH": 1, "ORIENT": 90.0}, {"BASE_T": 15.0, "NOTCH": 2}])
def test_phone_stand_port_matches_the_program(values):
    from cad_bench.sc_compare import compare
    res = compare(os.path.join(BACKEND, "cad_bench", "projects", "phone_stand.py"), STAND, [values],
                  {"ORIENT": "deg", "BASE_T": "mm"})
    case = res["cases"][0]
    # the cradle's 1 mm edge break: OCCT falls back to 0.5 mm on some edges, SolidCraft rounds them all at 1 mm
    assert case["failed"] in ([], ["cradle"]), case["failed"]
    if case["failed"]:
        assert any(e.get("asked") == 1.0 and e.get("got") == 0.5 for e in case["occt_fillet_fallbacks"])
        assert case["parts"]["cradle"]["xor"][0] < 12.0


def test_bought_parts_come_back_exact_wherever_they_are_moved(tmp_path):
    """pcad's ball bearing (balls trimmed into the races) cannot be read back from STEP by OCCT (invalid, ~5 % too
    big, from OCCT's own STEP too). scdesign keeps it as BREP beside the design and a probe body rides with it;
    scraft places the exact shape by the probe, at every value of the parameter that moves it."""
    from pcad import ball_bearing
    ref = ball_bearing("623")
    path = str(tmp_path / "brg.sc")
    with Design() as d:
        d.param("A", "30 deg")
        d.shape("brg", bd.Pos(5, 0, 2) * ref)
        d.move("brg", axis=(0, 0, 1), angle="A", origin=(0, 0, 0), translate=(1, 2, 3))
        assert sorted(d.bodies()) == ["brg", "brg#probe"]
        d.save(path)
    assert os.path.exists(path + ".parts/brg.brep")
    for a in (30.0, 75.0):
        got = scraft.parts(path, A=f"{a} deg")
        assert list(got) == ["brg"]
        want = bd.Pos(1, 2, 3) * bd.Rot(0, 0, a) * bd.Pos(5, 0, 2) * ref
        assert got["brg"].is_valid and abs(got["brg"].volume - ref.volume) < 1e-6 * ref.volume
        assert (want - got["brg"]).volume < 1e-6 and (got["brg"] - want).volume < 1e-6


def test_probe_transform_recovers_a_rigid_move():
    import numpy as np
    p = scraft.probe_solid()
    M = scraft.probe_transform(bd.Pos(3, -4, 7) * bd.Rot(20, -35, 110) * p)
    moved = (bd.Pos(3, -4, 7) * bd.Rot(20, -35, 110)) * p
    assert M is not None
    V = np.array([tuple(v) for v in p.vertices()])
    W = np.array([tuple(v) for v in moved.vertices()])
    got = V @ M[:3, :3].T + M[:3, 3]
    assert all(np.min(np.linalg.norm(W - g, axis=1)) < 1e-6 for g in got)


BOTTLE = os.path.join(BACKEND, "cad_bench", "projects", "solidcraft", "glass_bottle.sc")


@pytest.mark.skipif(not os.path.exists(BOTTLE), reason="no glass_bottle.sc")
def test_glass_bottle_port_matches_the_program():
    from cad_bench.sc_compare import compare
    res = compare(os.path.join(BACKEND, "cad_bench", "projects", "glass_bottle.py"), BOTTLE,
                  [{"CAP_TURN": 0.0}, {"CAP_TURN": 270.0}], {"CAP_TURN": "deg"})
    assert res["ok"], [c["failed"] for c in res["cases"]]


def test_build_once_reuses_the_design_until_what_it_reads_changes(tmp_path):
    import scdesign
    ns = {"W": 40.0}
    exec("def design(d):\n    d.param('A', '0 deg')\n    d.box('b', (W, 20, 10))\n", ns)
    a = scdesign.build_once(ns["design"])
    t = os.path.getmtime(a)
    assert scdesign.build_once(ns["design"]) == a and os.path.getmtime(a) == t      # reused
    ns["W"] = 50.0
    b = scdesign.build_once(ns["design"])                                            # a value it reads changed
    assert b != a and abs(scraft.parts(b)["b"].volume - 50 * 20 * 10) < 1e-6


def test_compare_catches_a_feature_out_of_place(tmp_path):
    """the comparison must fail a part whose feature sits 0.5 mm off, even when the part has curved (B-spline)
    faces: the first robot dog comparison passed a chassis with four slots 10.5 mm too low"""
    from cad_bench.sc_compare import compare
    prog = tmp_path / "plate.py"
    prog.write_text("from build123d import *\nfrom pcad import *\nX = 10.0\n"
                    "p = Box(60, 40, 8) - Pos(X, 0, 0) * Cylinder(3, 20)\n"
                    "p = p.fillet(2.0, p.edges().filter_by(Axis.Z))\n"
                    "parts = {'plate': p}\nresult = Compound(children=list(parts.values()))\n")
    out = {}
    for tag, x in (("same", 10.0), ("off", 10.5)):
        path = str(tmp_path / f"{tag}.sc")
        with Design() as d:
            b = d.box("plate", (60, 40, 8), (0, 0, 0))
            d.cut(b, d.cylinder(None, 3.0, 20.0, (x, 0, -10.0)))
            ref = bd.Box(60, 40, 8)
            d.fillet(b, [tuple(e.position_at(0.5)) for e in ref.edges().filter_by(bd.Axis.Z)], 2.0)
            d.save(path)
        out[tag] = compare(str(prog), path, [{}], {})
    assert out["same"]["ok"], out["same"]["cases"][0]["parts"]
    assert not out["off"]["ok"]


def test_a_board_keeps_its_label_and_placement(tmp_path):
    """boards are found by their label and judged by their Location: both survive the trip through SolidCraft"""
    from boards import board, find_boards
    b = bd.Pos(-25.75, -37.15, 60.0) * bd.Rot(0, 0, 30) * board("esp32_devkit")
    path = str(tmp_path / "b.sc")
    with Design() as d:
        d.param("A", "0 deg")
        d.shape("esp32", b)
        d.move("esp32", axis=(0, 0, 1), angle="A", origin=(0, 0, 0))
        d.save(path)
    got = scraft.parts(path, A="20 deg")
    f = find_boards(list(got.items()))["esp32"]
    assert f["placed_ok"] and f["model"] == "esp32_devkit"
    want = bd.Rot(0, 0, 20) * b
    assert (want - got["esp32"]).volume < 1e-6 and (got["esp32"] - want).volume < 1e-6


def test_a_build_hands_back_the_solidcraft_design(tmp_path):
    """agent_build on a program whose geometry is an inline SolidCraft design: the checks run and the .sc the parts
    came from is copied beside the build, named in the summary (the app can offer it to open in SolidCraft)"""
    import json
    import subprocess
    prog = os.path.join(BACKEND, "cad_bench", "projects", "solidcraft", "hinged_box_inline.py")
    out = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", prog, str(tmp_path / "out"), "--no-view",
                          "--no-render"], cwd=BACKEND, capture_output=True, text=True, timeout=900).stdout
    d = json.JSONDecoder().raw_decode(out[out.index("{"):])[0]
    assert d["ok"] and not d.get("feedback"), d.get("feedback")
    sc = d.get("solidcraft") or []
    assert sc and (tmp_path / "out" / sc[0]["file"]).exists()


def test_the_solidcraft_instruction_by_default():
    import ai_prompts_v2 as a
    assert "SOLIDCRAFT" in a.user_message_v2("a hinged box, in SolidCraft please")
    assert "SOLIDCRAFT" in a.user_message_v2("a hinged box")          # (the default engine since Dec 10)
    assert "SOLIDCRAFT" not in a.user_message_v2("a hinged box, in build123d")


def test_loft_sweep_shell_pattern_build_what_build123d_builds(tmp_path):
    """scdesign's loft / sweep / shell / pattern_circular against build123d's loft, sweep (Transition.RIGHT),
    offset(openings=) and PolarLocations: the sweeps (along lines; along build123d's Spline) and the shell exact, the loft within 0.5 % (the two kernels
    pair a square's corners with a circle differently), six pegs."""
    from build123d import Axis, Box, Circle, Plane, Polyline, Pos, Rectangle, Transition, loft, offset, sweep
    import scdesign
    sq = [(-10, -10), (10, -10), (10, 10), (-10, 10)]

    def helpers(d):
        d.loft("loft", [(0.0, sq), (30.0, 8.0)])
        d.sweep("wire", 3.0, [(40, 0, 0), (40, 0, 20), (60, 0, 20)])
        d.sweep("s3", 1.5, [(0, 100, 0), (10, 105, 0), (20, 95, 0), (30, 100, 0)], smooth=True)
        d.box("cup", (20, 20, 15), center=(0, 40, 7.5))
        d.shell("cup", [(0, 40, 15)], 2.0)
        d.cylinder("peg", 2.0, 5.0, (10, 70, 0))
        d.pattern_circular("peg", 6, axis=((0, 70, 0), (0, 0, 1)))

    parts = scraft.parts(scdesign.build_once(helpers, out=str(tmp_path / "h.sc")))
    ref_loft = loft([Plane.XY * Rectangle(20, 20).faces()[0], Plane.XY.offset(30) * Circle(8).faces()[0]])
    assert abs(parts["loft"].volume / ref_loft.volume - 1) < 0.005
    wire = sweep(Plane(origin=(40, 0, 0), z_dir=(0, 0, 1)) * Circle(3.0), Polyline((40, 0, 0), (40, 0, 20), (60, 0, 20)),
                 transition=Transition.RIGHT)
    assert (parts["wire"] - wire).volume + (wire - parts["wire"]).volume < 1e-3
    from build123d import CenterOf, Spline
    sp = Spline((0, 100, 0), (10, 105, 0), (20, 95, 0), (30, 100, 0))     # build123d's Spline, as SolidCraft's B-spline
    s3 = sweep(Plane(origin=(0, 100, 0), z_dir=sp.tangent_at(0)) * Circle(1.5), sp)
    assert abs(parts["s3"].volume / s3.volume - 1) < 5e-4
    assert (parts["s3"].center(CenterOf.MASS) - s3.center(CenterOf.MASS)).length < 0.01
    b = Pos(0, 40, 7.5) * Box(20, 20, 15)
    cup = offset(b, amount=-2.0, openings=b.faces().sort_by(Axis.Z)[-1])
    assert abs(parts["cup"].volume - cup.volume) < 1e-3 and abs(cup.volume - 2672.0) < 1e-3
    pegs = [k for k in parts if k.startswith("peg")]
    assert len(pegs) == 6 and abs(sum(parts[k].volume for k in pegs) - 6 * 3.14159265 * 4 * 5) < 0.01


def test_a_bare_sc_opens_as_a_program_with_its_parameters_and_declarations(tmp_path):
    """studio_view / agent_build design.sc: scraft.program writes the harness program: the design's plain-number
    parameters as top-level constants passed back in (expressions left to the design), a <design>.harness.py
    inlined (its INTENT / CHECKS read from the text), and written again when either changes."""
    import shutil
    sc = tmp_path / "stand.sc"
    shutil.copy(STAND, sc)
    prog = scraft.program(sc, out=tmp_path / "p.py")
    text = open(prog).read()
    assert text.startswith(scraft.GENERATED) and "\nBASE_T = 12.0  # mm: base thickness\n" in text
    assert 'BASE_T=f"{float(BASE_T)} mm"' in text and "declarations:" not in text
    ns = {}
    exec(compile(text.replace("BASE_T = 12.0", "BASE_T = 14.0"), prog, "exec"), ns)
    assert ns["parts"]["base"].volume > scraft.parts(sc)["base"].volume + 1000      # the constant reached the design
    (tmp_path / "stand.harness.py").write_text('INTENT = "mvp"\nOUTPUTS = {"len": BASE_X1 - BASE_X0}\n')
    new = scraft.regenerate(prog)
    assert 'INTENT = "mvp"' in new and "declarations: stand.harness.py" in new
    ns = {}
    exec(compile(new, prog, "exec"), ns)
    assert ns["OUTPUTS"]["len"] == 156.0
    other = tmp_path / "other.py"
    other.write_text("x = 1\n")
    assert scraft.regenerate(other) is None


def test_a_pose_s_moved_body_is_the_reference_shape_placed_and_a_reshaped_one_is_not(tmp_path):
    """SolidCraft writes a moved body with moved coordinates: scraft.parts recognises the reference pose's body
    rigidly moved and returns the reference shape placed (its meshes and checks cached, as for Pos * Rot * part);
    a body whose shape changed (another size) is loaded as itself."""
    import json
    import shutil
    from pathlib import Path
    bottle = tmp_path / "b.sc"
    shutil.copy(os.path.join(BACKEND, "cad_bench", "projects", "solidcraft", "glass_bottle.sc"), bottle)
    a = scraft.parts(bottle, CAP_TURN="17.0 deg")
    r0 = scraft.STATS["rigid"]
    b = scraft.parts(bottle, CAP_TURN="133.0 deg")
    assert scraft.STATS["rigid"] > r0 and b["bottle"].wrapped.TShape() == a["bottle"].wrapped.TShape()
    assert b["bottle"] is not a["bottle"] and b["bottle"].parent is None      # a copy on no assembly
    cap = b["cap"]
    assert not cap.location.wrapped.IsIdentity() and cap.wrapped.TShape() == a["cap"].wrapped.TShape()
    d = scraft.CACHE / scraft._key(Path(bottle).resolve(), {"CAP_TURN": "133.0 deg"})
    raw = scraft._unify_shape(scraft._load_step(d / json.loads((d / "bodies.json").read_text())["cap"], unify=False))
    bb, rb = cap.bounding_box(), raw.bounding_box()
    assert max(abs(p - q) for p, q in zip([*bb.min, *bb.max], [*rb.min, *rb.max])) < 1e-9
    assert (cap.center() - raw.center()).length < 1e-5           # a mass integral: 1e-6 mm apart on SolidCraft 0.55
    liner = b["liner"]                     # a revolved disc: its vertices all on one seam line, its turn unseen by them
    raw_l = scraft._unify_shape(scraft._load_step(d / json.loads((d / "bodies.json").read_text())["liner"], unify=False))
    lb, rl = liner.bounding_box(), raw_l.bounding_box()
    assert max(abs(p - q) for p, q in zip([*lb.min, *lb.max], [*rl.min, *rl.max])) < 1e-6
    stand = tmp_path / "s.sc"
    shutil.copy(STAND, stand)
    s0 = scraft.parts(stand)
    s1 = scraft.parts(stand, LEDGE_D="20 mm")                     # the cradle's ledge deeper: a new shape
    assert abs(s1["cradle"].volume - s0["cradle"].volume) > 10 and s1["cradle"].location.wrapped.IsIdentity()


ARM2 = '''from build123d import *
from pcad import *
A = 0.0
B = 10.0
base = Box(40, 40, 10)
l1 = Pos(0, 0, 5) * Rot(0, A, 0) * Pos(30, 0, 0) * Box(60, 10, 6)
p1 = Pos(0, 0, 5) * Rot(0, A, 0) * Pos(60, 0, 0)
l2 = Pos(p1.position) * Rot(0, A, 0) * Rot(0, B, 0) * Pos(20, 0, 0) * Box(40, 8, 5)
tip = (Pos(p1.position) * Rot(0, A, 0) * Rot(0, B, 0) * Pos(40, 0, 4)).position     # a clip on link2
parts = {"base": base, "link1": l1, "link2": l2,
         "wire": cable([(0, 0, 10), (0, 0, 14), (tip.X, tip.Y, tip.Z)], 2.0)}
MOTION = [{"param": "A", "range": [-30.0, 30.0], "steps": 2}, {"param": "B", "range": [-20.0, 40.0], "steps": 2}]
FLEX = ["wire"]
OUTPUTS = {"tip_z": round(tip.Z, 3)}
result = Compound(children=list(parts.values()))
'''


def test_sc_import_recovers_a_chain_its_cable_and_its_per_pose_outputs(tmp_path):
    """sc_import on a two-joint chain: both turns recovered as Move features (link2 carried by A), every rigid part
    where the program puts it at random poses of both joints, the cable (its last point on link2, its first on the
    base) a 3D sketch + Pipe that follows them, and OUTPUTS looked up at the poses the MOTION sweep checks."""
    import json
    sys.path.insert(0, os.path.join(BACKEND, "cad_bench"))
    from cad_bench import sc_import
    prog = tmp_path / "arm2.py"
    prog.write_text(ARM2)
    out = str(tmp_path / "arm2.sc")
    meta = sc_import.build(str(prog), out, log=lambda *a: None)
    assert meta["cables"] == ["wire"] and meta["flex"] == []
    a_parts = {n for g in meta["params"]["A"]["groups"] for n in g["parts"]}
    b_parts = {n for g in meta["params"]["B"]["groups"] for n in g["parts"]}
    assert a_parts == {"link1", "link2"} and b_parts == {"link2"}
    rows = sc_import.check(str(prog), out, meta, n=2, log=lambda *a: None)
    assert all(r["worst_mm"] < 1e-4 for r in rows) and all(r["cable_box_mm"] < 1.0 for r in rows)
    w0 = scraft.parts(out)["wire"].bounding_box()
    w1 = scraft.parts(out, A="25.0")["wire"].bounding_box()
    assert abs(w1.min.Z - w0.min.Z) > 10                       # the cable's end rides the arm down
    h = (tmp_path / "arm2.harness.py").read_text()
    assert "POSE_TABLE" in h and "'tip_z'" in h
    ns = {}
    exec(compile(open(scraft.program(out, out=tmp_path / "p.py")).read().replace("A = 0.0", "A = 30.0"), "p", "exec"), ns)
    from cad_bench.sc_compare import run_program
    assert ns["OUTPUTS"]["tip_z"] == run_program(str(prog), {"A": 30.0})["OUTPUTS"]["tip_z"]


def test_a_cable_bend_on_one_link_is_pcad_s_exact_arc_and_one_across_a_joint_stays_a_corner():
    """sc_import draws a posable cable's corner as pcad.cable bends it (its radius, its tangent points) where the
    corner and both its neighbours ride the same groups, and keeps a sharp corner where they do not."""
    import numpy as np
    sys.path.insert(0, os.path.join(BACKEND, "cad_bench"))
    from cad_bench import sc_import
    route = [(0, 0, 0), (0, 0, 40), (40, 0, 40), (40, 30, 40)]
    info = {"route": route, "od": 3.0, "opts": {}, "attach": {"A": [None, 0, 0, 0]}}
    runs = sc_import._cable_runs(info)
    assert [k for k, *_ in runs] == ["line", "arc", "line"]          # (0,0,40): across the joint, a corner
    t1, m, t2 = (np.array(q) for q in runs[1][1])
    b, r = np.array(route[2], float), 6.0                            # pcad's default bend: 2 x od
    assert np.allclose(t1, b + (-r, 0, 0)) and np.allclose(t2, b + (0, r, 0))
    c = b + (-r, r, 0)                                               # the arc's centre: r from both legs
    assert abs(np.linalg.norm(m - c) - r) < 1e-9 and abs(np.linalg.norm(t1 - c) - r) < 1e-9
    assert np.allclose(runs[0][1][-1], t1) and np.allclose(runs[2][1][0], t2)
    assert any(np.allclose(q, route[1]) for q in runs[0][1])


ARM1 = '''from fractions import Fraction
from build123d import *
from pcad import *
A = 0.0
base = Box(40, 40, 10)
l1 = Pos(0, 0, 5) * Rot(0, A, 0) * Pos(30, 0, 0) * Box(60, 10, 6)
tip = (Pos(0, 0, 5) * Rot(0, A, 0) * Pos(60, 0, 0)).position
parts = {"base": base, "link1": l1}
MOTION = [{"param": "A", "range": [-30.0, 30.0], "steps": 2}]
REACH = {"tip": [round(tip.X, 4), round(tip.Y, 4), round(tip.Z, 4)]}       # computed per pose (as TENDONS' routes)
GEARING = {"ratio": Fraction(27, 1)}                                       # an object, not plain data
result = Compound(children=list(parts.values()))
'''


def test_sc_import_carries_a_per_pose_declaration_and_an_object_one(tmp_path):
    """a declaration the program computes per pose (TENDONS' routes) is looked up at each pose the MOTION sweep
    checks, as OUTPUTS are; one that is an object (a pcad Board in PCBS) is carried as it is, pickled beside the
    design"""
    from fractions import Fraction
    sys.path.insert(0, os.path.join(BACKEND, "cad_bench"))
    from cad_bench import sc_import
    from cad_bench.sc_compare import run_program
    prog = tmp_path / "arm1.py"
    prog.write_text(ARM1)
    out = str(tmp_path / "arm1.sc")
    meta = sc_import.build(str(prog), out, log=lambda *a: None)
    assert meta["declarations_objects"] == ["GEARING"] and "GEARING" not in meta["declarations_skipped"]
    text = open(scraft.program(out, out=tmp_path / "p.py")).read()
    for a in (0.0, -30.0, 30.0):
        ns = {}
        exec(compile(text.replace("A = 0.0", f"A = {a!r}"), "p", "exec"), ns)
        assert ns["REACH"] == run_program(str(prog), {"A": a})["REACH"], a
        assert ns["GEARING"]["ratio"] == Fraction(27, 1)


def test_a_placed_part_still_in_an_assembly_goes_in_without_copying_the_assembly():
    """scdesign.shape on a part placed by a Location that is still a child of the program's result Compound: its
    own-frame copy is made off a detached copy (located() on the child deep-copied the whole assembly: 14 s and
    0.7 GB a part on the 5-inch quad), and the assembly is left as it was"""
    import time
    from build123d import Box, Compound, Location, Pos
    import scdesign
    kids = [Pos(30 * i, 0, 0) * Box(10, 10, 10) for i in range(40)]
    asm = Compound(children=kids)
    part = kids[3]
    assert part.parent is asm
    with scdesign.Design() as d:
        t = time.time()
        d.shape("p", part, probe=True)
        assert time.time() - t < 5
        own = d.own["p"]
    assert own.parent is None and own.center().length < 1e-9               # in its own frame, on no assembly
    assert part.parent is asm and len(asm.children) == 40 and abs(part.center().X - 90) < 1e-9


def test_a_part_solidcraft_cannot_import_stands_in_as_a_box_and_comes_back_exact(tmp_path, monkeypatch):
    """a part SolidCraft's STEP reader refuses (one of the QDD quadruped's: "SMLib renumbered the solid's faces")
    goes in as its bounding box, the exact shape kept beside the design: scraft.parts gives the exact shape back,
    at a moved pose too"""
    from build123d import Cylinder, Pos
    import scdesign
    import scraft
    real = scdesign.Design.insert_step

    def refuse(self, path, name=None):
        if name == "odd":
            raise scraft.SolidCraftError("batch: STEP import: no bodies (not supported yet)")
        return real(self, path, name)
    monkeypatch.setattr(scdesign.Design, "insert_step", refuse)
    shape = Pos(20, 0, 5) * Cylinder(4, 10)
    path = tmp_path / "standin.sc"
    with scdesign.Design() as d:
        d.param("A", 0.0, "deg")
        d.shape("odd", shape, probe=True)
        d.move(["odd"], axis=(0, 0, 1), origin=(0, 0, 0), angle="A")
        assert d.notes and "a box stands in" in d.notes[0]
        d.save(path)
    for a in (0.0, 90.0):
        got = scraft.parts(path, A=f"{a} deg")["odd"]
        assert abs(got.volume - shape.volume) < 1e-6 * shape.volume              # the cylinder, not the box
        c = got.center()
        want = (20.0, 0.0) if a == 0 else (0.0, 20.0)
        assert abs(c.X - want[0]) < 1e-6 and abs(c.Y - want[1]) < 1e-6


def test_freeform_helpers_spline_loft_network_thicken(tmp_path):
    """the freeform helpers build valid solids: a loft through closed spline sections (domed), a surface through a
    3x3 curve network thickened, a surface loft through 3D curves; each comes back from scraft.parts closed"""
    import math
    import scdesign
    import scraft
    egg = lambda s: [(40 * s * math.cos(2 * math.pi * k / 10), 25 * s * math.sin(2 * math.pi * k / 10)) for k in range(10)]
    pl = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    z = lambda x, y: 0.002 * x * x - 0.003 * y * y
    cu = lambda x: [(x, -50 + 25 * k, z(x, -50 + 25 * k)) for k in range(5)]
    cv = lambda y: [(-60 + 30 * k, y, z(-60 + 30 * k, y)) for k in range(5)]
    path = tmp_path / "ff.sc"
    with scdesign.Design() as d:
        d.loft("egg", [(pl(0.0), ("spline", egg(1.0))), (pl(15.0), ("spline", egg(0.85))), (pl(25.0), ("spline", egg(0.45)))])
        d.run("solid.dome", face=[0.0, 0.0, 25.0], height=4.0, body="egg")
        d.network("net", [cu(-60), cu(0), cu(60)], [cv(-50), cv(0), cv(50)])
        d.thicken("plate", "net", 4.0)
        d.remove("net")
        d.surface_loft("skin", [[(x, y, 100 + z(x, y)) for y in (-40, -20, 0, 20, 40)] for x in (-50, 0, 50)], closed=False)
        d.thicken("skin_t", "skin", 3.0)
        d.remove("skin")
        d.save(path)
    p = scraft.parts(path)
    assert set(p) >= {"egg", "plate", "skin_t"}
    for n in ("egg", "plate", "skin_t"):
        assert p[n].is_valid and len(p[n].solids()) == 1 and p[n].volume > 0
    assert 120 * 100 * 4 * 0.95 < p["plate"].volume < 120 * 100 * 4 * 1.1


def test_hollow_loft_is_a_vessel_a_wall_thick():
    """hollow_loft: a spline-section loft hollowed by its sections offset a wall in (Shell cannot offset it): one
    solid, open at the top, its volume the outer less the cavity, the outline offset right for either winding"""
    import math
    import scdesign
    ring = lambda r, cw=False: [(r * math.cos(a), (-1 if cw else 1) * r * math.sin(a))
                               for a in [2 * math.pi * k / 16 for k in range(16)]]
    off = scdesign.offset_outline(ring(30.0), 2.0)
    assert all(abs(math.hypot(x, y) - 28.0) < 0.05 for x, y in off)
    off = scdesign.offset_outline(ring(30.0, cw=True), 2.0)
    assert all(abs(math.hypot(x, y) - 28.0) < 0.05 for x, y in off)
    with scdesign.Design() as d:
        d.hollow_loft("cup", [(0.0, ring(30.0)), (40.0, ring(34.0)), (80.0, ring(30.0))], 2.0, open_end="top")
        m = d.measure("cup")["cup"]
    solid = math.pi * 80 * (30 ** 2 + 34 ** 2 + 30 ** 2) / 3        # roughly: a wall 2 mm on ~16 000 mm2 of surface
    assert m["closed"] and 0.06 * solid < m["volume_mm3"] < 0.2 * solid


def test_naca_sections_x_vessels_and_unique_names():
    """naca4_dat is a closed NACA section (its thickness right); an airfoil section lofts; hollow_loft runs along X;
    temporary names cannot collide ("_sk3" + 6 against "_sk" + 36)"""
    import math
    import scdesign
    pts = [tuple(map(float, l.split())) for l in scdesign.naca4_dat("0012").splitlines()[1:]]
    assert pts[0] == pts[-1] and abs(max(y for _, y in pts) - 0.06) < 0.002          # 12 %: +-6 % of the chord
    with scdesign.Design() as d:
        names = {d.tmp("sk3") for _ in range(12)} | {d.tmp("sk") for _ in range(40)}
        assert len(names) == 52
        xz = lambda x, y, z: {"origin": [x, y, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
        d.loft("w", [(xz(0, 0, 0), ("airfoil", "2412", 100.0)), (xz(10, 200, 5), ("airfoil", "2412", 60.0))])
        ring = lambda r: [(r * math.cos(2 * math.pi * k / 12), 20 + r * math.sin(2 * math.pi * k / 12)) for k in range(12)]
        d.hollow_loft("pipe", [(0.0, ring(15.0)), (60.0, ring(18.0)), (120.0, ring(15.0))], 1.5, open_end=None, axis="x")
        mw, mp = d.measure("w")["w"], d.measure("pipe")["pipe"]
    assert mw["closed"] and 0.9e5 < mw["volume_mm3"] < 1.25e5      # ~0.68 t c^2 a section: 0.68 x 0.12 x 6533 x 200
    assert mp["closed"] and mp["bbox"]["min"][0] < 1e-6 and abs(mp["bbox"]["max"][0] - 120.0) < 1e-6


def test_a_cut_reaches_the_pieces_an_earlier_cut_split_off_and_booleans_verify_against_occt(monkeypatch):
    """A cut that splits the target keeps its pieces as "target#k" (one part); a later cut / intersect of the target
    reaches every piece (before, only the first: the freeform benchmark read the first piece alone as a wrong cut).
    SCDESIGN_VERIFY_BOOLEANS=1 replays each boolean in OCCT on the same bodies: the volumes agree."""
    import scdesign
    monkeypatch.setenv("SCDESIGN_VERIFY_BOOLEANS", "1")
    with scdesign.Design() as d:
        d.box("bar", (100.0, 20.0, 20.0))                               # x -50 .. 50
        d.cut("bar", d.box(None, (4.0, 40.0, 40.0)))                     # split in two at x = 0
        assert sorted(d.pieces("bar")) == ["bar", "bar#1"]
        d.cut("bar", d.box(None, (120.0, 40.0, 10.0), (0.0, 0.0, 10.0)))   # the top 5 mm off both pieces
        vols = sorted(round(d.measure(b)[b]["volume_mm3"]) for b in d.pieces("bar"))
        assert vols == [14400, 14400]                                   # 48 x 20 x 15 each
        d.intersect("bar", d.box(None, (200.0, 10.0, 40.0)))              # both pieces narrowed to 10 mm
        vols = sorted(round(d.measure(b)[b]["volume_mm3"]) for b in d.pieces("bar"))
        assert vols == [7200, 7200]                                     # 48 x 10 x 15
        assert d.verified and all(r["ok"] for r in d.verified), d.verified
        assert not [n for n in d.notes if "boolean_check" in n]            # (the notes say which booleans reached
        assert [n.get("pieces") for n in d.notes] == [["bar", "bar#1"]] * 2   #  several pieces, and nothing else)


def test_limb_tapers_along_a_3d_curve():
    """Design.limb: a loft of ellipses square to a smooth 3D curve, tapering r0 -> r1: one closed solid, its ends at
    the curve's ends, its volume between the end radii's tubes"""
    import math
    import scdesign
    pts = [(0.0, 0.0, 0.0), (40.0, 10.0, 30.0), (80.0, -10.0, 70.0), (100.0, 0.0, 120.0)]
    c = scdesign.catmull_rom(pts, 8)
    assert c[0] == pts[0] and c[-1] == pts[-1] and len(c) == 3 * 8 + 1
    with scdesign.Design() as d:
        d.limb("b", pts, 10.0, 4.0)
        m = d.measure("b")["b"]
    L = sum(math.dist(a, b) for a, b in zip(c, c[1:]))
    assert m["closed"] and math.pi * 4.0 ** 2 * L < m["volume_mm3"] < math.pi * 10.0 ** 2 * L
    import pytest
    import scraft
    with scdesign.Design() as d, pytest.raises(scraft.SolidCraftError, match="fold through itself"):
        d.limb("k", [(0.0, 0.0, 0.0), (20.0, 0.0, 10.0), (0.0, 0.0, 20.0)], 15.0, 15.0)   # a hairpin, 15 mm thick


def test_a_catalogue_part_packaged_for_solidcraft_inserts_by_its_code_in_its_colours(tmp_path):
    from cad_bench import sc_library
    pkg = sc_library.build("bearing_608", tmp_path, sc_library.catalogue())
    with scraft.Session() as s:
        got = s.call("call_command", id="generator.insert", params={"generator": str(pkg), "code": "BEARING-608"})
        assert got["bodies"]
        b = s.call("inspect_design")["bodies"][0]
        assert abs(b["bbox"]["max"][0] - b["bbox"]["min"][0] - 22.0) < 0.01         # a 608: 22 mm outside


def test_the_screw_library_is_packaged_for_solidcraft(tmp_path):
    from cad_bench import sc_library
    pkg = sc_library.build("shcs_m3x10", tmp_path, sc_library.catalogue())
    with scraft.Session() as s:
        s.call("call_command", id="generator.insert", params={"generator": str(pkg), "code": "SHCS-M3X10"})
        bb = s.call("inspect_design")["bodies"][0]["bbox"]
        assert abs(bb["max"][2] - bb["min"][2] - 13.0) < 0.01                       # 10 mm shank + 3 mm head


def test_paint_colours_every_body_but_the_probes(tmp_path):
    import shutil
    sc = tmp_path / "glass_bottle.sc"                 # (one design: the phone stand is linked parts since Dec 9,
    shutil.copy(os.path.join(os.path.dirname(STAND), "glass_bottle.sc"), sc)   #  its bodies in its part files)
    n = scraft.paint(sc, {"bottle": (55, 71, 79)})
    with scraft.Session(design=str(sc)) as s:
        bodies = [b["name"] for b in s.call("inspect_design")["bodies"]]
    assert n == len([b for b in bodies if not b.endswith("#probe")]) > 0


def test_solidcraft_mode_flags_bought_parts_not_from_the_library(tmp_path):
    import json
    doc = {"features": [{"type": "import", "file": "prometheus-sg90.sc", "body_names": ["servo"]},
                        {"type": "box", "body_names": ["servo_SG90"]},             # a box drawn as the servo
                        {"type": "cylinder", "body_names": ["screw_m3_1"]},
                        {"type": "cylinder", "body_names": ["bearing_retainer"]},   # made for a bearing: designed
                        {"type": "box", "body_names": ["frame"]}]}
    f = tmp_path / "d.json"
    f.write_text(json.dumps(doc))
    assert set(scraft.off_library(f)) == {"servo_SG90", "screw_m3_1"}
    from occ_services import studio
    assert any("Not from the parts library" in p for p in studio.check_feedback({"off_library": scraft.off_library(f)}))


def test_a_stale_cache_folder_without_its_index_is_rebuilt(tmp_path):
    import shutil
    sc = tmp_path / "phone_stand.sc"
    shutil.copy(STAND, sc)
    d = scraft.CACHE / scraft._key(sc, {})
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True)
    (d / "000.step.brep").write_text("left by an interrupted export")
    assert "base" in scraft.parts(sc)


def test_profile_mixing_numbers_and_expressions_is_held():
    """a corner given as (number, "PARAM") is driven by both coordinates, so the profile follows the parameter and
    nothing else moves (Dec 5: such corners were left loose and the sketch kept free degrees of freedom)"""
    d = Design()
    try:
        d.param("H", 30.0)
        d.profile("p", [(0.0, 0.0), (20.0, 0.0), (20.0, "H"), (5.0, "H"), (0.0, 10.0)], [0, 0, 2.0, 0, 0], 5.0)
        assert d.measure("p")["p"]["bbox"]["max"][1] == pytest.approx(30.0, abs=1e-6)
        d.set("H", "45 mm")
        bb = d.measure("p")["p"]["bbox"]
        assert bb["max"][1] == pytest.approx(45.0, abs=1e-6) and bb["max"][0] == pytest.approx(20.0, abs=1e-6)
    finally:
        d.close()


def test_a_repeated_bought_part_is_a_copy_in_solidcraft_and_comes_back_exact(tmp_path):
    """shape() of the same geometry again, anywhere (a screw at every hole, a prop turned on its motor): SolidCraft
    copies the first body instead of importing another STEP (a 5 inch prop's STEP took its reader 3 s), the copy
    is moved back through the first body's parametric moves to the insert pose and on by the rigid move between the
    two, so scraft reads every one exact, placed by its probe, and off_library counts the copies as library parts."""
    from pcad import button_head_screw, hex_nut
    import scdesign
    path = str(tmp_path / "twins.sc")
    scr = bd.Rot(180, 0, 0) * button_head_screw("M3", 8, thread="pilot")
    with Design() as d:
        d.param("DX", 20.0)
        d.shape("screw_1", scr)
        d.move("screw_1", translate=("DX", 0.0, 0.0))                   # (moved before the twin is asked for)
        d.shape("screw_2", bd.Pos(5, 7, 0) * bd.Rot(0, 0, 30) * scr)   # the same screw, turned and elsewhere
        d.move("screw_2", axis=(0, 0, 1), angle="90 deg", origin=(0, 0, 0), translate=(0.0, "DX", 1.0))
        d.shape("nut_1", hex_nut("M3"))
        d.shape("nut_2", bd.Pos(0, 0, 9) * hex_nut("M3"))
        d.save(path)
        imports = [st for st in d.steps if st["command"] == "file.insert_step"]
        copies = [st for st in d.steps if st["command"] == "solid.move" and st["params"].get("copy")]
    assert len(imports) == 2 + 2, "one import per geometry (and one per probe); the twins are copies"
    assert len(copies) >= 4
    assert scraft.off_library(path) == {}
    got = scraft.parts(path, DX=20.0)
    want = {"screw_1": bd.Pos(20, 0, 0) * scr,
            "screw_2": bd.Pos(0, 20, 1) * bd.Rot(0, 0, 90) * bd.Pos(5, 7, 0) * bd.Rot(0, 0, 30) * scr,
            "nut_1": hex_nut("M3"), "nut_2": bd.Pos(0, 0, 9) * hex_nut("M3")}
    for n, ref in want.items():
        assert abs(got[n].volume - ref.volume) < 1e-6 * ref.volume, n
        assert (got[n] - ref).volume < 1e-3 and (ref - got[n]).volume < 1e-3, n
    got2 = scraft.parts(path, DX=35.0)                                 # the copies follow the parameter too
    assert abs(got2["screw_2"].center(bd.CenterOf.BOUNDING_BOX).Y - got["screw_2"].center(bd.CenterOf.BOUNDING_BOX).Y - 15.0) < 1e-6


def test_safe_fillet_keeps_the_full_radius_where_the_faces_allow_it():
    """pcad.safe_fillet's rule on a SolidCraft body: a plate with a wide boss and a narrow one: R6 fits the wide
    boss's junction, not the narrow one's; the wide edges keep R6, the narrow ones get what they take, the notes say"""
    with Design() as d:
        p = d.box("plate", (120, 60, 6), (0, 0, 3))
        d.fuse(p, d.cylinder(None, 14.0, 10.0, (-30, 0, 6)), d.cylinder(None, 4.0, 4.0, (30, 0, 6)))
        shp = d.body_shape(p)
        v0 = shp.volume
        mids = [tuple(e.position_at(0.5)) for e in shp.edges().filter_by(bd.GeomType.CIRCLE)
                if abs(e.position_at(0.5).Z - 6.0) < 1e-6]          # the two junction circles
        assert len(mids) == 2
        rec = d.safe_fillet(p, mids, 6.0)
        assert rec["applied"] == 2 and rec["got"] <= 6.0    # (SolidCraft 0.55 takes R6 on the narrow junction too)
        if rec["got"] < 6.0:
            assert d.notes and d.notes[-1]["asked"] == 6.0
        assert d.body_shape(p).volume > v0           # both junctions rounded (material added at a concave edge)


def test_a_design_is_whole_without_its_sidecar(tmp_path):
    """the exact shapes of bought parts OCCT cannot read back from STEP (a ball bearing) and meta.json travel inside
    the .sc (scdesign.save: prometheus/parts/); the sidecar folder is a cache, refilled from the design on first use,
    and a placed board's own-frame shape is derived from its recorded placement: a fresh clone (the .sc alone) builds
    the same parts, the bearing valid and exact, the board still placed as Pos(...) * board(...) for its checks"""
    import shutil
    from build123d import Pos, Rot
    from pcad import ball_bearing
    from boards import board
    import scdesign
    import scraft
    brg = Pos(0, 0, 5) * ball_bearing("608")
    cam = Pos(30, 10, 2) * Rot(0, 0, 90) * board("picam_v2")
    path = tmp_path / "whole.sc"
    with scdesign.Design() as d:
        d.param("A", 0.0, "deg")
        d.shape("bearing_x", brg)
        d.shape("camera", cam)
        d.move(["bearing_x", "camera"], axis=(0, 0, 1), origin=(0, 0, 0), angle="A")
        d.save(path)
    side = scraft.sidecar(path)
    assert (side / "bearing_x.brep").exists() and (side / "camera.own.brep").exists() and (side / "meta.json").exists()
    shutil.rmtree(side)                                       # a fresh clone: the design alone
    for a in (0.0, 90.0):
        got = scraft.parts(path, A=f"{a} deg")
        b, c = got["bearing_x"], got["camera"]
        assert b.is_valid and abs(b.volume - brg.volume) < 1e-6 * brg.volume   # exact, not OCCT's STEP read-back
        assert str(getattr(c, "label", "")).startswith("board:picam_v2")
        want = (Rot(0, 0, a) * cam).location.position
        assert (c.location.position - want).length < 1e-6, (c.location.position, want)
        assert abs(c.volume - cam.volume) < 1e-6 * cam.volume
    assert (side / "bearing_x.brep").exists()   # the cache, refilled (a placed part needs no own-frame file: taken back in memory)


def test_build_script_rebuilds_only_when_the_script_changes(tmp_path):
    """the recipe's NAME_build.py run by the harness program itself (scdesign.build_script): built once, reused while the
    script is unchanged, rebuilt when it is edited, the design beside it named after it"""
    import scdesign
    script = tmp_path / "plate_build.py"
    src = ('import sys\nsys.path.insert(0, {occ!r})\nfrom scdesign import Design\n\n\ndef build(out_path):\n'
           '    with Design() as d:\n        d.param("T", {t})\n        d.box("plate", (40.0, 30.0, "T"), (0, 0, 0))\n'
           '        d.save(out_path)\n        return list(d.notes)\n')
    occ = os.path.join(BACKEND, "occ_services")
    script.write_text(src.format(occ=occ, t=6.0))
    sc = scdesign.build_script(script)
    assert sc == str(tmp_path / "plate.sc") and os.path.exists(sc)
    m0 = os.stat(sc).st_mtime_ns
    assert scdesign.build_script(script) == sc and os.stat(sc).st_mtime_ns == m0      # unchanged: not rebuilt
    assert abs(scraft.values(sc)["T"] - 6.0) < 1e-9
    script.write_text(src.format(occ=occ, t=9.0))
    scdesign.build_script(script)
    assert os.stat(sc).st_mtime_ns != m0 and abs(scraft.values(sc)["T"] - 9.0) < 1e-9
    assert abs(scraft.parts(sc)["plate"].volume - 40 * 30 * 9) < 1.0


def test_a_slow_open_leaves_a_warm_copy_every_later_open_takes(tmp_path, monkeypatch):
    """A .sc whose geometry cache another SolidCraft version wrote recomputes on every open (the robot dog: 24 s in
    every process that opens it). The first slow open saves the design again through this CLI under the cache;
    later opens (sessions, eval, exports) take that copy: the same document, the same bodies, 0.4 s."""
    monkeypatch.setattr(scraft, "WARM_AFTER_S", 0.0)       # (a small design opens fast: every open counts as slow)
    monkeypatch.setattr(scraft, "CACHE", tmp_path / "cache")
    monkeypatch.setattr(scraft, "BODIES", tmp_path / "cache" / "bodies")
    sc = tmp_path / "two.sc"
    with Design() as d:
        d.param("L", 40)
        d.box("plate", ("L", 20, 4))
        d.cylinder("post", 3.0, 12.0, (50.0, 10.0, 0.0))
        d.save(str(sc))
    before = sc.read_bytes()
    assert scraft.warm(sc) == sc.resolve()
    with scraft.Session(design=sc) as s:
        a = s.call("inspect_design", measure=True, sketches=False)
    assert scraft.STATS["warmed"] >= 1
    w = scraft.warm(sc)
    assert w != sc.resolve() and w.parent == tmp_path / "cache" / "warm" and sc.read_bytes() == before
    with scraft.Session(design=sc) as s:                   # (opens the warm copy)
        b = s.call("inspect_design", measure=True, sketches=False)
    assert {x["name"]: round(x["volume_mm3"], 6) for x in a["bodies"]} == {x["name"]: round(x["volume_mm3"], 6) for x in b["bodies"]}
    assert scraft.values(sc) == {"L": 40.0} and set(scraft.parts(sc)) == {"plate", "post"}
    sc.write_bytes(before + b"\0")                         # (other bytes: another design, no warm copy for it)
    assert scraft.warm(sc) == sc.resolve()


def test_a_save_reloads_only_the_bodies_it_changed(tmp_path, monkeypatch):
    """bodies are cached by the content of their STEP export, across saves of the design and across processes: an
    edit to one body leaves the others to come back from the cache, unread"""
    monkeypatch.setattr(scraft, "CACHE", tmp_path / "cache")
    monkeypatch.setattr(scraft, "BODIES", tmp_path / "cache" / "bodies")
    monkeypatch.setattr(scraft, "_BY_HASH", {})            # (this process has not seen these bodies)
    monkeypatch.setattr(scraft, "_REF", {})
    sc = tmp_path / "two.sc"
    with Design() as d:
        d.param("L", 40)
        d.box("plate", ("L", 20, 4))
        d.cylinder("post", 3.0, 12.0, (50.0, 10.0, 0.0))
        d.save(str(sc))
    p1 = scraft.parts(sc)
    n_loaded = scraft.STATS["loaded"]
    with scraft.Session(design=sc) as s:                   # the person's edit, saved over the file
        s.call("set_parameter", name="L", value="48 mm")
        s.save(str(sc))
    hits = scraft.STATS["same"] + scraft.STATS["hash"] + scraft.STATS["brep"]
    p2 = scraft.parts(sc)
    assert scraft.STATS["loaded"] == n_loaded + 1          # (the plate: read and checked again)
    assert scraft.STATS["same"] + scraft.STATS["hash"] + scraft.STATS["brep"] == hits + 1    # (the post: from the cache)
    assert abs(p2["plate"].volume - 48 * 20 * 4) < 1e-6 and abs(p2["post"].volume - p1["post"].volume) < 1e-9
    assert sorted(f.suffix for f in (tmp_path / "cache" / "bodies").iterdir()) == [".brep", ".brep", ".brep", ".npy", ".npy", ".npy"]


def test_a_placed_part_s_own_frame_shape_is_placed_once():
    """a placed part whose solid keeps its placement as a Location (not baked into its geometry) comes back from its
    own-frame shape where it was, not at twice its offset (the robot dog's battery read as "moved after board()")"""
    import numpy as np
    from build123d import Box, Compound, Location
    L0 = [[1.0, 0.0, 0.0, -45.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 210.5]]
    placed = Compound(children=[Box(10, 6, 4).moved(Location((-45, 20, 210.5)))])   # (its solid carries L0)
    own = scraft._unplaced(placed, L0)
    back = scraft._place_own(own, np.eye(4), L0)
    a, b = placed.bounding_box(), back.bounding_box()
    assert max(abs(x - y) for x, y in zip((a.min.X, a.min.Y, a.min.Z, a.max.X, a.max.Y, a.max.Z),
                                          (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z))) < 1e-9
    assert tuple(back.location.position) == pytest.approx((-45, 20, 210.5))
