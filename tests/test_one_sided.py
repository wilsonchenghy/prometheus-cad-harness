import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import trimesh


def test_a_link_on_one_flange_is_one_sided_and_a_clevis_is_not():
    from kinematics import one_sided_joints
    box = lambda c, e: trimesh.creation.box(e, trimesh.transformations.translation_matrix(c))
    housing = box((0, 0, 0), (40, 40, 40))                  # (what the joint turns about: axis y through it)
    one = {"housing": housing, "arm": box((0, 25, 0), (30, 10, 30))}
    two = {"housing": housing, "arm": box((0, 25, 0), (30, 10, 30)), "far": box((0, -25, 0), (30, 10, 30))}
    j = [{"name": "j", "part": "arm", "carry": ["far"], "axis": [[0, 0, 0], [0, 1, 0]]}]
    assert [o["joint"] for o in one_sided_joints(one, j)] == ["j"]
    assert one_sided_joints(two, j) == []
