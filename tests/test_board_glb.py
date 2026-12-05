import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))


def test_a_board_model_glb_keeps_its_colours_and_placement(tmp_path):
    import trimesh
    from build123d import Pos
    import boards
    import occ_runner
    pi = Pos(10, 20, 30) * boards.board("rpi5")
    out = tmp_path / "pi.glb"
    assert occ_runner._export_glb(pi, str(out), 0.1)
    sc = trimesh.load(str(out), force="scene")
    assert len(sc.geometry) > 5                                  # one mesh per colour, not one grey lump
    lo, hi = sc.bounds
    assert abs(lo[0] * 1000 - 10) < 5 and abs(-hi[2] * 1000 - 20) < 5   # metres, +Y up: (x, z, -y)
