"""The draft loop's iteration log and the reference widths (cad_bench/draft.py, cad_bench/silhouette.widths_at)."""
import sys

import numpy as np

sys.path.insert(0, "occ_services")


def test_widths_at_reads_runs_by_station():
    """a body (half-width 100) between two arms (150-200 out): "max" reads the arms, 0 the body's middle run"""
    from cad_bench.silhouette import widths_at
    M = np.zeros((100, 300), bool)                 # model: 2 mm a pixel, u from +300 down, z from 1000 down
    M[:, 100:200] = True                           # u 100 .. -98: the body
    M[:, 50:75] = True                             # an arm at u 200 .. 152
    grid = (300.0, 1000.0, 2.0, -1.0)
    T = (2.0, 300.0, 1000.0, -1.0)                 # (the reference registered 1:1 on the model)
    w = widths_at(M, M, grid, T, [("shoulders", 900, "max"), ("chest", 900, 0.0)])
    assert w["shoulders"][1] == 200 and abs(w["chest"][1] - 100) <= 2


def test_log_iteration_numbers_and_entries(tmp_path):
    """each logged round is the next number after ITER_FIRST - 1, its image saved and an entry appended"""
    from PIL import Image
    from cad_bench.draft import _log_iteration
    scene = tmp_path / "scene.py"
    scene.write_text("")
    ns = {"ITER_LOG": "LOG.md", "ITER_DIR": "it", "ITER_FIRST": 6}
    sheet = Image.new("RGB", (40, 20))
    a = _log_iteration(scene, ns, sheet, "first", {"chest": (280, 300)})
    b = _log_iteration(scene, ns, sheet, "second", {})
    assert (a["n"], b["n"]) == (6, 7)
    log = (tmp_path / "LOG.md").read_text()
    assert "## Iteration 6" in log and "first" in log and "chest 300 (ref 280)" in log and "## Iteration 7" in log
    assert (tmp_path / "it" / "iter_007.png").exists()


def test_perspective_camera_enlarges_what_is_near():
    """a close camera makes a box's near face read larger than parallel rays do (fit_camera's premise)"""
    import build123d as bd
    from cad_bench.silhouette import model_mask
    box = bd.Box(200, 200, 400)
    M0, _ = model_mask([box], "front", 4.0)
    M1, _ = model_mask([box], "front", 4.0, camera=(600.0, 0.0))
    assert M1.sum() > M0.sum() * 1.1


def test_recolor_repaints_but_keeps_the_wearer(tmp_path):
    """a scene's RECOLOR maps old hex -> new and "*" the rest; wearer parts keep their colour (draft._load)"""
    import json
    from cad_bench.draft import _load
    v, f = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], np.float32), np.array([[0, 1, 2]], np.int32)
    meta = [("plate", 0, "#8E0E14"), ("glow", 1, "#e8f6ff"), ("wearer_arm", 2, "#3a1517")]
    np.savez(tmp_path / "m.npz", meta=json.dumps(meta), v0=v, f0=f, v1=v, f1=f, v2=v, f2=f)
    out = {n: c for n, _, c in _load(tmp_path / "m.npz", "x_", False, {"#e8f6ff": "#e8f6ff", "*": "#ffffff"})}
    assert out["x_plate"] == (1.0, 1.0, 1.0)
    assert abs(out["x_glow"][0] - 0xe8 / 255) < 1e-9 and abs(out["x_wearer_arm"][0] - 0x3a / 255) < 1e-9


def test_animate_runs_each_pose_and_writes_a_gif(tmp_path):
    """draft --anim=VAR=a,b,c: one round at each value (the variable set while it runs, cleared after), anim.gif"""
    import os
    from PIL import Image
    from cad_bench.draft import animate
    seen = []

    def run(out, log):
        seen.append(os.environ.get("POSE_X"))
        os.makedirs(out, exist_ok=True)
        Image.new("RGB", (8, 8), (int(seen[-1]), 0, 0)).save(os.path.join(out, "draft.png"))
        return 4
    assert animate(run, str(tmp_path), "POSE_X=0,40,80") == 4
    assert seen == ["0", "40", "80"] and "POSE_X" not in os.environ
    assert Image.open(tmp_path / "anim.gif").n_frames == 4            # (there and back: 0 40 80 40)


def test_orbit_option_parses():
    """draft's CLI passes --orbit through to main (a turntable GIF from the round's meshes)"""
    import inspect
    from cad_bench import draft
    assert "orbit" in inspect.signature(draft.main).parameters
    assert '--orbit' in open(draft.__file__).read()
