"""pcad.auto_route (a cable's way round the parts, remembered) and pcad.cable's refusal of a route that doubles back
(OpenCascade's sweep through it segfaulted and took the whole check run down)."""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "occ_services"))
bd = pytest.importorskip("build123d")
import pcad  # noqa: E402


def test_a_route_goes_round_a_wall_and_is_remembered(tmp_path, monkeypatch):
    monkeypatch.setenv("PROMETHEUS_CACHE", str(tmp_path))
    pcad._ROUTE_MEMO.clear()
    wall = bd.Box(10, 60, 60)
    r = pcad.auto_route((-30, 0, 0), (30, 0, 0), [wall], od=3.0, margin=40)
    c = pcad.cable(r, 3.0, smooth=True)
    assert c.is_valid and c.distance_to(wall) > 1.0          # round it, with room to spare
    t = time.time()
    assert pcad.auto_route((-30, 0, 0), (30, 0, 0), [wall], od=3.0, margin=40) == r
    assert time.time() - t < 0.2                             # (remembered)


def test_no_way_says_where_it_got_to():
    wall = bd.Box(10, 60, 60)
    with pytest.raises(ValueError, match="gets to"):
        pcad.auto_route((-30, 0, 0), (30, 0, 0), [wall], od=3.0, margin=10)


def test_a_route_that_doubles_back_is_refused_not_swept():
    with pytest.raises(ValueError, match="turns back on itself"):
        pcad.cable([(0, 0, 0), (0, 0, -7), (20, 0, 100), (20, 0, 93)], 2.2, smooth=True)
