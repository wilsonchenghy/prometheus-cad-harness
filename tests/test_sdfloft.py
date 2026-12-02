"""occ_services/sdfloft.py: bodies whose parts flow into each other, as one loft through smooth-union sections."""
import os
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, BACKEND)
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
bd = pytest.importorskip("build123d")
pytest.importorskip("skimage")


def test_a_tub_and_two_pods_are_one_body_with_no_crease():
    import numpy as np
    from sdfloft import Blob, smooth_body
    from cad_bench import surface_quality as q
    tub = Blob(yc=0.0, zc=100.0, a=lambda x: 120.0 - 0.1 * abs(x), b=80.0, n=2.6)
    pods = Blob(yc=170.0, zc=90.0, a=90.0, b=60.0, a_low=40.0, mirror=True, x_range=(-300, 300), fade=120.0)
    body, log = smooth_body([tub, pods], list(np.linspace(-500, 500, 15)), k=30.0, cell=2.0,
                            box=(-400.0, 400.0, -50.0, 300.0))
    assert body.is_valid and len(body.solids()) == 1, log
    bb = body.bounding_box()
    assert bb.size.Y > 2 * (170 + 90) - 20                # the pods are in it (they set the width)
    joins = q.joins(body)
    assert sum(j["length"] for j in joins if j["kind"] == "crease") < 1.0    # where pod meets tub: no crease
