"""keep_compounds_whole: a child taken from a big Compound is copied alone, not with its whole parent (the Pi 5's
real model, ~2700 solids, took minutes and gigabytes)."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "occ_services"))


def test_children_of_a_big_compound_are_copied_alone_and_the_parent_stays_whole():
    import incr_cache
    from build123d import Box, Compound, Pos
    incr_cache.keep_compounds_whole()
    kids = []
    for i in range(400):
        b = Pos(i * 3, 0, 0) * Box(2, 2, 2)
        b.label = f"k{i}"
        kids.append(b)
    big = Compound(children=kids)
    t0 = time.time()
    again = Compound(children=list(big.children))
    dt = time.time() - t0
    assert len(big.children) == 400 and len(big.solids()) == 400        # the parent lost nothing
    assert len(again.children) == 400 and len(again.solids()) == 400
    assert [c.label for c in again.children][:3] == ["k0", "k1", "k2"]
    assert abs(again.volume - big.volume) < 1e-6
    assert again.children[5].wrapped.IsPartner(big.children[5].wrapped)   # geometry shared
    assert dt < 5.0, dt                                                  # (copying the parent each time: minutes)
