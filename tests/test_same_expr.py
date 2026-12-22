import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))


def test_a_parameter_set_to_its_own_value_is_not_a_change():
    """"0.0 deg" against "0 deg" set the parameter again, moved the design's revision, and the next build recomputed
    from a checkpoint (5.5 s of a phone stand edit instead of 1 s)"""
    from scraft import _same_expr
    assert _same_expr("0 deg", "0.0 deg") and _same_expr("15", "15.0") and _same_expr("2.5 mm", "2.50 mm")
    assert not _same_expr("0 deg", "0 mm") and not _same_expr("1 deg", "2 deg") and not _same_expr("W / 2", "W/2")
