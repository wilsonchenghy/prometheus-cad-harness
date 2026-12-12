import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
from occ_runner import _stance_torques


def _robot(cg_x):
    # a body on two feet 60 mm apart; each leg a hip roll (axis along x) 10 mm inboard of its foot
    parts = {"body": {"g": 600.0, "cg": [cg_x, 0.0, 150.0]},
             "foot_l": {"g": 20.0, "cg": [-23.0, 30.0, 0.0]}, "foot_r": {"g": 20.0, "cg": [-23.0, -30.0, 0.0]}}
    tot = sum(v["g"] for v in parts.values())
    cg = [sum(v["g"] * v["cg"][i] for v in parts.values()) / tot for i in range(3)]
    joints = [{"name": "roll_l", "part": "foot_l", "axis": [[0.0, 20.0, 100.0], [1.0, 0.0, 0.0]]},
              {"name": "roll_r", "part": "foot_r", "axis": [[0.0, -20.0, 100.0], [1.0, 0.0, 0.0]]}]
    return _stance_torques({"cases": {"both": ["foot_l", "foot_r"]}}, joints, {"parts": parts, "cg": cg})


def test_cg_forward_of_the_feet_adds_no_roll_torque():
    centred, forward = _robot(-23.0)["cases"]["both"], _robot(6.0)["cases"]["both"]
    for j in ("roll_l", "roll_r"):
        assert abs(forward[j] - centred[j]) < 1e-3, (centred, forward)
