"""The agent_build --look tier: the program runs with STUDIO_LOOK=1, its parts are shaded, nothing is checked."""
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
import os
from build123d import Box, Cylinder, Pos
LOOK = os.environ.get("STUDIO_LOOK") == "1"
parts = {"plate": Box(40, 30, 4), "boss": Pos(0, 0, 10) * Cylinder(6, 12)}
if not LOOK:
    raise RuntimeError("the mechanism: never built in a look round")
COLORS = {"plate": "#8e0e14", "boss": "#c9a04a"}
'''


def test_look_tier_shades_parts_without_checks(tmp_path):
    prog = tmp_path / "prog.py"
    prog.write_text(PROG)
    ref = tmp_path / "ref.png"
    Image.new("RGB", (60, 120), (200, 30, 30)).save(ref)
    out = tmp_path / "out"
    backend = os.path.join(os.path.dirname(__file__), "..")
    r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", str(prog), str(out), "--look", f"--ref={ref}",
                        "--size=160", "--views=iso,front"], cwd=backend, capture_output=True, text=True, timeout=600)
    assert r.returncode == 4, r.stderr[-2000:]
    s = json.loads(r.stdout)
    assert s["ok"] and s["tier"] == "look" and s["checked"] is False and s["n_parts"] == 2
    im = Image.open(out / "look.png")
    assert im.size == (80 + 2 * 160, 160)                   # the reference at the same height, then one tile a view
    assert im.getpixel((10, 80)) == (200, 30, 30)
