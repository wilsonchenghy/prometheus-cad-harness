"""cad_bench.make_check: a wall read through a sheet, a part too big square but fitting turned, one that never fits"""
import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[1])]
import trimesh  # noqa: E402

from cad_bench import make_check as mc  # noqa: E402


def test_wall_and_bed():
    sheet = trimesh.creation.box([80, 60, 2.0])
    assert abs(mc.wall(sheet)[0] - 2.0) < 0.1
    bar = trimesh.creation.box([400, 20, 20])
    assert mc.fits_bed(bar, [340, 320, 340])            # (corner to corner on the plate)
    assert not mc.fits_bed(bar, [250, 210, 220])
