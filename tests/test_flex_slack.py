"""a cable across a joint is checked over the joint's range (electrical.flex_slack)"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
from electrical import flex_slack  # noqa: E402

DECL = {"components": {"a": {"part": "A"}, "b": {"part": "B"}},
        "wires": [{"from": "a", "to": "b", "cable": "c", "route": [(10, 0, 0), (20, 0, 0)], "od_mm": 2}]}
JOINT = [{"name": "j", "part": "B", "carry": [], "axis": [(0, 0, 0), (0, 0, 1)], "range": [-90, 90]}]


def test_a_cable_cut_to_the_pose_is_pulled_taut_as_the_joint_turns():
    assert "pulled taut when 'j'" in flex_slack(DECL, JOINT, ["c"])[0]


def test_a_cable_with_a_service_loop_is_not():
    w = dict(DECL["wires"][0], route=[(10, 0, 0), (10, 30, 0), (20, 0, 0)])
    assert flex_slack(dict(DECL, wires=[w]), JOINT, ["c"]) == []
