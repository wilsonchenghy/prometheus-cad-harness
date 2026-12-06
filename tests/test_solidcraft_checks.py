"""Every check of occ_services/check_plan.REGISTRY on a SolidCraft (.sc) design, exactly as on a build123d program.

cad_bench/sc_checks.py holds small purpose-made designs, each written once and built twice (as a SolidCraft design
through scdesign, and as its build123d twin), with the same declarations and a deliberate fault per check. Here every
design is built both ways at the full tier, once per module, and each check is held to: its result key appears on the
.sc build (or it was clean on both), and the items it raised on the .sc build are the twin's. The drawings, the renders
and the viewer's build are run on a .sc design too. Skipped where solidcraft-cli is not installed."""
import json
import os
import subprocess
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
sys.path.insert(0, BACKEND)
pytest.importorskip("build123d")
scraft = pytest.importorskip("scraft")
try:
    scraft.cli()
except scraft.SolidCraftError:
    pytest.skip("solidcraft-cli not installed", allow_module_level=True)

from cad_bench import sc_checks  # noqa: E402
from occ_services.check_plan import REGISTRY  # noqa: E402

CHECK_IDS = [c.id for c in REGISTRY]
# checks whose fault the designs carry: they must speak on the .sc build (the others are proven clean on both)
MUST_FIRE = {"spec", "solids", "size_limit", "harness", "interference", "floating", "motion", "joints", "joint_torque",
             "actuators", "play", "require", "tendons", "drive", "wheels", "ball_joints", "stance", "support", "balance",
             "fastening", "bolts", "screw_access", "structure", "joint_loads", "electrical", "pcbs", "boards", "thermal",
             "connectors", "bed_fit", "cnc", "process", "choices", "feature_audit", "stacked_faces", "pass_through",
             "edge_breaks", "off_library", "stand_ins", "ledges", "radius_families", "near_coaxial", "loose_screws",
             "thin_parts"}
SC_ONLY = sc_checks.SC_ONLY                      # a check that only exists for SolidCraft designs


@pytest.fixture(scope="module")
def results(tmp_path_factory):
    out = tmp_path_factory.mktemp("sc_checks")
    return sc_checks.run(str(out / "sc_checks.json"), quick=False)


def test_every_check_has_a_design_that_exercises_it():
    covered = {c for D in sc_checks.DESIGNS.values() for c in D["checks"]}
    assert set(CHECK_IDS) <= covered, sorted(set(CHECK_IDS) - covered)


def test_every_design_builds_both_ways(results):
    bad = {n: {k: r[k].get("error") or r[k].get("traceback") for k in ("sc", "b3d") if not r[k].get("ok")}
           for n, r in results["designs"].items() if not (r["sc"].get("ok") and r["b3d"].get("ok"))}
    assert not bad, bad


@pytest.mark.parametrize("check", CHECK_IDS)
def test_check_runs_on_a_sc_design_as_on_its_twin(results, check):
    designs = [n for n, D in sc_checks.DESIGNS.items() if check in D["checks"]]
    assert designs
    rows = {n: results["designs"][n]["judge"]["checks"][check] for n in designs}
    if check in MUST_FIRE:                                   # its fault is carried by at least one design
        assert any(j["fires_sc"] for j in rows.values()), f"{check} raised nothing on any .sc design: {rows}"
    for n, j in rows.items():
        if check in SC_ONLY:
            assert j["fires_sc"] or not any(r["fires_sc"] for r in rows.values()), j
            assert not j["items_b3d"], j
            continue
        assert j["same"], f"{check} on {n}: .sc raised {j['items_sc']} but the twin {j['items_b3d']}"
        assert j["key_sc"] == j["key_b3d"], j                # (a clean design: ran or found nothing on both alike)


def test_the_twins_have_the_same_geometry(results):
    """the two kernels place every part within 0.05 mm (bounding boxes): the checks judged the same model"""
    for n, r in results["designs"].items():
        g = r["judge"]["geometry"]
        assert not g["differ"], f"{n}: {g['differ']}"


def test_solidcraft_edge_break_fallbacks_reach_the_rounding_check(tmp_path):
    """an edge_break SolidCraft could not finish is written beside the design (notes.json) and read by the build into
    fillet_report, as pcad.edge_break's fallbacks are for a build123d program (note "edge_break": measured by the looks
    check, never a blocking rounding failure)"""
    import asyncio
    from occ_services import studio
    from scdesign import Design
    path = str(tmp_path / "plate.sc")
    with Design() as d:
        d.box("plate", (40, 30, 6), (0, 0, 3))
        d.notes.append({"body": "plate", "asked": 1.0, "edges": 12, "applied": 9, "left_sharp": 3})   # as edge_break notes it
        d.save(path)
    rows = scraft.fillet_rows(path)
    assert rows == [{"asked": 1.0, "got": 1.0, "edges": 12, "applied": 9, "done_frac": 0.75,
                     "note": "edge_break (SolidCraft body 'plate': 3 edge(s) left sharp)", "part": "plate"}]
    code = (f"from build123d import *\nimport scraft\nparts = scraft.parts({path!r})\n"
            "result = Compound(children=list(parts.values()))\n")
    res = asyncio.run(studio.build(code, tmp_path / "out", quick=True))
    assert res["ok"] and res["fillet_report"] == rows
    assert not any("rounding" in f for f in studio.check_feedback(res))         # (what stayed sharp is a looks item)
    assert res["solidcraft"][0]["design"] == "plate.sc" and "mesh_loaded" not in res["solidcraft"][0]


INLINE = os.path.join(BACKEND, "cad_bench", "projects", "solidcraft", "hinged_box_inline.py")


def test_drawings_renders_and_the_look_tier_on_a_sc_design(tmp_path):
    """agent_build on a .sc program: the colour render and the review views, the drawing set (a sheet per part, the
    PDF) and the --look tier all come out as for a build123d program"""
    pytest.importorskip("trimesh")
    r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", INLINE, str(tmp_path / "out"), "--no-view",
                        "--drawings"], cwd=BACKEND, capture_output=True, text=True, timeout=900)
    s = json.loads(r.stdout[r.stdout.index("{"):])
    assert s["ok"] and not s.get("feedback"), s.get("feedback")
    assert os.path.exists(s["render"]) and any(v.endswith("views_color.png") for v in s["review_views"])
    assert s.get("drawings") and os.path.exists(s["drawings"]), s.get("drawings_error")
    assert s["solidcraft"] and (tmp_path / "out" / s["solidcraft"][0]["file"]).exists()
    r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", INLINE, str(tmp_path / "look"), "--look",
                        "--size=160", "--views=iso"], cwd=BACKEND, capture_output=True, text=True, timeout=600)
    assert r.returncode == 4, r.stderr[-1500:]
    s = json.loads(r.stdout[r.stdout.index("{"):])
    assert s["ok"] and s["tier"] == "look" and os.path.exists(tmp_path / "look" / "look.png")


def test_the_viewer_builds_a_sc_design_with_its_checks(tmp_path):
    """cad_bench.studio_view's builder (what the browser viewer runs on every save) on a .sc program: the version's
    summary is agent_build's verdict, and the design is handed back for SolidCraft"""
    import time
    from cad_bench import studio_view as sv
    code = open(INLINE).read()
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=True, renders=False)
    try:
        n = b.request(code, "test")
        t0 = time.time()
        done = None
        while time.time() - t0 < 600 and done is None:          # (the store's event log, as test_studio_view reads it)
            for ln in st.events.read_text().splitlines() if st.events.exists() else []:
                e = json.loads(ln)
                if e.get("kind") == "build_done" and e.get("v") == n:
                    done = e
            time.sleep(0.5)
        assert done and done["status"] == "done", done
        summ = json.loads((st.vdir(n) / "summary.json").read_text())
        assert summ["ok"] and not summ.get("feedback") and summ.get("solidcraft")
    finally:
        b.close()


def test_a_fresh_clone_without_the_sidecar_still_checks_bought_parts(tmp_path):
    """the sidecar (<design>.sc.parts/) is a cache a clone does not have. The exact bought parts travel inside the
    design (scdesign.save), and a placed board's own-frame shape is derived from the stored one, solid by solid, so
    its placement is kept (the dog's battery: a located solid sat at twice its position and read as moved after
    board()). A design saved before it carried its parts gets them with scraft.carry_exact; one with neither loads
    an unsound Import STEP through SolidCraft's export, checked, never handed over invalid."""
    from boards import board, find_boards
    from build123d import Pos, Rot
    from pcad import ball_bearing
    from scdesign import Design
    path = tmp_path / "fresh.sc"
    brg = ball_bearing("623")
    esp, bat = Pos(30, -10, 5) * Rot(0, 0, 30) * board("esp32_devkit"), Pos(-45, 20, 10) * board("lipo_3s_2200")
    with Design() as d:
        d.param("A", "0 deg")
        d.shape("brg", Pos(0, 0, 2) * brg)
        d.shape("esp32", esp)
        d.shape("battery", bat)
        d.move(["brg", "esp32", "battery"], axis=(0, 0, 1), angle="A", origin=(0, 0, 0))
        d.save(str(path))
    import shutil
    shutil.rmtree(scraft.sidecar(path))                # as a clone has it
    scraft._BLOBS.clear()
    scraft.WARNINGS.clear()
    got = scraft.parts(str(path), A="20 deg")
    assert got["brg"].is_valid and abs(got["brg"].volume - brg.volume) < 1e-6 * brg.volume     # exact, from the design
    assert not [w for w in scraft.WARNINGS if w.get("loaded") == "mesh"]
    f = find_boards(list(got.items()))
    for n, shp in (("esp32", esp), ("battery", bat)):
        assert f[n]["placed_ok"] and got[n].is_valid, n
        want = Rot(0, 0, 20) * shp
        assert (want - got[n]).volume < 1e-6 and (got[n] - want).volume < 1e-6, n
