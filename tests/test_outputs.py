"""Every output of a design (cad_bench.outputs): the URDF export beside the MJCF one, and the same outputs from a
SolidCraft-mode design as from a build123d one (the SolidCraft half skipped where solidcraft-cli is not installed)."""
import json
import os
import sys
from pathlib import Path

import pytest

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND / "occ_services"))
sys.path.insert(0, str(BACKEND))
pytest.importorskip("build123d")

TWO_LINK = (
    "from build123d import *\n"
    "parts = {'base': Pos(0, 0, -5) * Box(40, 40, 10), 'upper': Pos(50, 0, 20) * Box(100, 10, 10),\n"
    "         'fore': Pos(150, 0, 20) * Box(100, 10, 10), 'lead_a': Pos(50, 8, 20) * Box(60, 2, 2)}\n"
    "MASSES = {'base': 500.0, 'upper': 100.0, 'fore': 50.0, 'lead_a': 1.0}\n"
    "ACTUATORS = {'shoulder': {'stall_Nm': 2.5, 'speed_dps': 90}}\n"
    "JOINTS = [{'name': 'shoulder', 'part': 'upper', 'carry': ['fore', 'lead_a'], 'axis': [[0, 0, 20], [0, 1, 0]], 'range': [-90, 90]},\n"
    "          {'name': 'elbow', 'part': 'fore', 'axis': [[100, 0, 20], [0, 1, 0]], 'range': [-120, 120]}]\n"
    "COLORS = {'fore': '#ff7043'}\n")


def test_export_urdf_two_link_arm(tmp_path):
    """The URDF tree nests the elbow under the shoulder with each link frame at its joint, limits and effort follow
    JOINTS / ACTUATORS, a cable is visual only, and MuJoCo (reading the URDF) finds the same gravity torque as the
    MJCF export does: m g r of everything the shoulder carries."""
    from cad_bench.export_urdf import export
    prog = tmp_path / "two_link.py"
    prog.write_text(TWO_LINK)
    rep = export(str(prog), tmp_path / "out")
    assert rep["links"] == 3 and [j["joint"] for j in rep["joints"]] == ["shoulder", "elbow"]
    assert rep["joints"][0]["parent"] == "two_link_base" and rep["joints"][1]["parent"] == "upper"
    xml = (tmp_path / "out" / "two_link.urdf").read_text()
    assert '<joint name="shoulder" type="revolute">' in xml and 'effort="2.5000" velocity="1.5708"' in xml
    assert 'lower="-2.09440" upper="2.09440" effort="1.0000"' in xml            # the elbow: --force, --velocity
    assert '<origin xyz="0.100000 0.000000 0.000000" rpy="0 0 0"/>' in xml      # elbow axis relative to the shoulder
    assert xml.count("<collision") == 3 and 'name="lead_a_collision"' not in xml   # the cable: visual only
    assert '<color rgba="1.000 0.439 0.263 1"/>' in xml
    assert {p.name for p in (tmp_path / "out" / "meshes").glob("*.stl")} == {"base.stl", "upper.stl", "fore.stl", "lead_a.stl"}
    mujoco = pytest.importorskip("mujoco")
    from cad_bench.export_urdf import check
    assert check(rep["urdf"])["finite"]
    m = mujoco.MjModel.from_xml_path(rep["urdf"])
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    tau = abs(float(d.qfrc_bias[m.jnt_dofadr[m.joint("shoulder").id]]))
    assert abs(tau - 9.81 * (0.1 * 0.05 + 0.05 * 0.15 + 0.001 * 0.05)) < 1e-3


def test_outputs_table_and_skips():
    from cad_bench.outputs import table
    rep = {"round": {"ok": True, "files": ["a", "b"], "seconds": 3.0}, "mjcf": {"ok": None, "skipped": "no JOINTS"},
           "pbr": {"ok": False, "error": "no mitsuba", "seconds": 0.1}}
    t = table(rep)
    assert "| round | ok | 3.0 | 2 |" in t and "skipped: no JOINTS" in t and "FAILED: no mitsuba" in t


def test_outputs_exports_a_jointed_program(tmp_path):
    """the outputs tool on a tiny jointed program: the MJCF and URDF exports come out (the renders left out here)"""
    from cad_bench.outputs import run
    prog = tmp_path / "two_link.py"
    prog.write_text(TWO_LINK)
    rep = run(str(prog), tmp_path / "out", only=["mjcf", "urdf", "motion"])
    assert rep["mjcf"]["ok"] and rep["urdf"]["ok"]
    assert rep["motion"]["ok"] is None and rep["motion"]["skipped"] == "no MOTION"
    saved = json.loads((tmp_path / "out" / "outputs.json").read_text())["outputs"]
    assert set(saved) == {"mjcf", "urdf", "motion"}
    assert (tmp_path / "out" / "urdf" / "two_link.urdf").exists() and (tmp_path / "out" / "mjcf" / "two_link.xml").exists()


def test_actuator_found_by_the_motion_parameter_a_joint_name_starts_with():
    """a legged robot's ACTUATORS keyed by its MOTION parameters (ABAD drives abad_fl ... abad_rr) set every joint's
    effort in the URDF and the MJCF, not the 1 N m default"""
    from cad_bench.export_mjcf import actuator_for
    acts = {"ABAD": {"stall_Nm": 2.94}, "upper": {"stall_Nm": 1.5}, "X": {"stall_Nm": 0.4, "joints": ["wrist"]}}
    assert actuator_for({"name": "abad_fl", "part": "shoulder_fl"}, acts)["stall_Nm"] == 2.94
    assert actuator_for({"part": "upper"}, acts)["stall_Nm"] == 1.5
    assert actuator_for({"name": "wrist", "part": "hand"}, acts)["stall_Nm"] == 0.4
    assert actuator_for({"name": "knee_fl", "part": "shank_fl"}, acts) == {}


def test_hole_parity_without_numba_matches_the_compiled_kernel(monkeypatch):
    """the review drawing's hole test without numba is a numpy ray parity (trimesh's contains() took 8 GB on a robot
    dog): a plate with a bore, probes in the bore and in the material"""
    import numpy as np
    import trimesh
    from occ_services import render_mesh as rm
    plate = trimesh.creation.box((40, 40, 10))
    bore = trimesh.creation.cylinder(radius=5, height=20, sections=48)
    m = plate.difference(bore) if trimesh.boolean.engines_available else plate
    pts = np.array([[0.0, 0.0, 0.0], [12.0, 12.0, 0.0], [30.0, 0.0, 0.0]])
    monkeypatch.setitem(rm._KERNELS, "parity", None)
    got = rm._inside_along(m, pts, np.array([0.0, 0.0, 1.0]))
    assert got.tolist() == [m is plate, True, False]


# ---- SolidCraft + Prometheus mode: the same outputs as plain Prometheus --------------------------------------------
scraft = pytest.importorskip("scraft")
try:
    scraft.cli()
    HAVE_CLI = True
except scraft.SolidCraftError:
    HAVE_CLI = False
needs_cli = pytest.mark.skipif(not HAVE_CLI, reason="solidcraft-cli not installed")

HINGED = (
    "from build123d import *\n"
    "from pcad import *\n"
    "import scdesign, scraft\n"
    "ANGLE = 0.0\n"
    "W, D, H, T = 80.0, 50.0, 30.0, 2.5\n"
    "def design(d):\n"
    "    d.param('ANGLE', '0 deg')\n"
    "    d.param('W', W); d.param('D', D); d.param('H', H); d.param('T', T)\n"
    "    box = d.rounded_rect('box', 'W', 'D', 6.0, 'H')\n"
    "    d.cut(box, d.rounded_rect(None, 'W - 2 * T', 'D - 2 * T', 3.5, 'H', z0='T'))\n"
    "    lid = d.rounded_rect('lid', 'W', 'D', 6.0, 'T', z0='H + 0.5 mm')\n"
    "    d.move(lid, axis=(1, 0, 0), angle='ANGLE', origin=(0, '-D / 2', 'H + 0.5 mm'))\n"
    "SC = scdesign.build_once(design)\n"
    "parts = scraft.parts(SC, ANGLE=f'{ANGLE} deg')\n"
    "MOTION = {'param': 'ANGLE', 'range': [0, 100], 'steps': 3}\n"
    "JOINTS = [{'name': 'hinge', 'part': 'lid', 'axis': [[0, -D / 2, H + 0.5], [1, 0, 0]], 'range': [0, 100]}]\n"
    "ACTUATORS = {'hinge': {'stall_Nm': 0.5, 'speed_dps': 60}}\n"
    "MASSES = {'box': 60.0, 'lid': 12.0}\n"
    "ASSEMBLY = ['box', 'lid']\n"
    "COLORS = {'box': '#455a64', 'lid': '#ff7043'}\n"
    "result = Compound(children=list(parts.values()))\n")


@needs_cli
def test_a_board_comes_back_placed_without_its_own_frame_file(tmp_path):
    """a catalogue board inserted at a placement comes back with exactly that placement as its Location (the board
    checks rebuild it there), with no file beside the design (a fresh clone has the .sc alone): the robot dog's
    ESP32 and battery read as moved after board() and blocked its round"""
    import boards
    from build123d import Pos, Rot
    from scdesign import Design
    sc = tmp_path / "b.sc"
    with Design() as d:
        d.shape("esp32", Pos(10, -20, 30) * Rot(0, 0, 90) * boards.board("esp32_devkit"))
        d.save(str(sc))
    for f in scraft.sidecar(sc).glob("*.own.brep"):
        f.unlink()
    p = scraft.parts(sc)
    fb = boards.find_boards(list(p.items()))["esp32"]
    assert fb["placed_ok"] and tuple(round(v, 6) for v in fb["loc"].position) == (10.0, -20.0, 30.0)


@needs_cli
def test_solidcraft_design_gives_the_drawing_set_fab_pack_urdf_and_mjcf(tmp_path):
    """a SolidCraft-mode program (its parts from an .sc written inline) through the same exporters as a build123d
    program: a drawing set with part sheets and an assembly sheet with a parts list, a fab pack with the printed
    parts and a BOM, a URDF and an MJCF that load in MuJoCo"""
    prog = tmp_path / "hinged_box.py"
    prog.write_text(HINGED)
    from cad_bench.outputs import run
    rep = run(str(prog), tmp_path / "out", only=["drawings", "fab", "mjcf", "urdf"])
    bad = {k: v for k, v in rep.items() if not v.get("ok")}
    assert not bad, json.dumps(bad, indent=1)
    idx = json.loads((tmp_path / "out" / "drawings" / "index.json").read_text())
    assert {s["kind"] for s in idx["sheets"]} == {"assembly", "part"} and len(idx["parts_list"]) == 2
    assert sum(1 for s in idx["sheets"] if s["kind"] == "part") == 2
    import csv
    rows = list(csv.DictReader(open(tmp_path / "out" / "fab" / "bom.csv")))
    assert {r["item"] for r in rows} >= {"box", "lid"}
    assert sorted(p.name for p in (tmp_path / "out" / "fab" / "print").glob("*.stl")) == ["box.stl", "lid.stl"]
    urdf = (tmp_path / "out" / "urdf" / "hinged_box.urdf").read_text()
    assert '<joint name="hinge" type="revolute">' in urdf and 'effort="0.5000"' in urdf
    mj = json.loads((tmp_path / "out" / "mjcf" / "export.json").read_text())
    assert mj["mujoco"]["loaded"] and mj["joints"] == 1
