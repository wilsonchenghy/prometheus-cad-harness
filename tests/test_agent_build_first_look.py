"""A quick round writes look.png (the look tier's multi-view sheet of the parts as built) as soon as the runner has
exported the geometry, before the checks and the review sheets, and prints its path at once."""
import json
import os
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

pytest.importorskip("build123d")
pytest.importorskip("trimesh")
pytest.importorskip("mitsuba")
Image = pytest.importorskip("PIL.Image")

PROG = '''
from build123d import Box, Cylinder, Pos
parts = {"plate": Box(40, 30, 4), "boss": Pos(0, 0, 8) * Cylinder(6, 12)}
COLORS = {"plate": "#8e0e14", "boss": "#c9a04a"}
JOINS = [["boss", "plate", "fused"]]
'''


def test_quick_round_writes_look_first(tmp_path):
    prog = tmp_path / "prog.py"
    prog.write_text(PROG)
    out = tmp_path / "out"
    backend = os.path.join(os.path.dirname(__file__), "..")
    r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", str(prog), str(out), "--no-view"],
                       cwd=backend, capture_output=True, text=True, timeout=900,
                       env={**os.environ, "PROMETHEUS_NO_VIEW": "1"})
    lines = r.stdout.splitlines()
    assert lines and lines[0].startswith("look: ") and lines[0].split()[1] == str(out / "look.png"), r.stdout[:500]
    s = json.loads(r.stdout[r.stdout.index("{"):])          # (the verdict parses as before: the look line has no brace)
    assert s["ok"], r.stderr[-2000:]
    assert s["review_views"][0] == str(out / "look.png") and s["timings"]["look"] > 0
    im = Image.open(out / "look.png")
    assert im.size[0] == 5 * im.size[1]                      # the look tier's five views, one square tile each


def test_no_render_round_prints_only_the_verdict(tmp_path):
    prog = tmp_path / "prog.py"
    prog.write_text(PROG)
    out = tmp_path / "out"
    backend = os.path.join(os.path.dirname(__file__), "..")
    r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", str(prog), str(out), "--no-render", "--no-view"],
                       cwd=backend, capture_output=True, text=True, timeout=900)
    json.loads(r.stdout)                                     # (check_matrix and the tests parse the whole stdout)
    assert not (out / "look.png").exists()


def test_round_streams_each_checks_findings_before_the_verdict(tmp_path):
    """after the look line, each check's blocking items as it lands (no brace in them), then the verdict"""
    prog = tmp_path / "prog.py"
    prog.write_text(PROG + 'parts["loose"] = Pos(90, 0, 0) * Box(5, 5, 5)\n')
    out = tmp_path / "out"
    backend = os.path.join(os.path.dirname(__file__), "..")
    r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", str(prog), str(out), "--no-view"],
                       cwd=backend, capture_output=True, text=True, timeout=900,
                       env={**os.environ, "PROMETHEUS_NO_VIEW": "1"})
    head = r.stdout[:r.stdout.index("{")].splitlines()
    assert head[0].startswith("look: "), r.stdout[:800]
    lines = [ln for ln in head if ln.startswith("check floating")]
    assert lines and "BLOCK" in lines[0] and "'loose'" in lines[0], head
    assert any(ln.startswith("checks: all") for ln in head)
    s = json.loads(r.stdout[r.stdout.index("{"):])
    assert any("'loose'" in f for f in s["feedback"]) and s["timings"]["first_check"] >= s["timings"]["look"] - 1
