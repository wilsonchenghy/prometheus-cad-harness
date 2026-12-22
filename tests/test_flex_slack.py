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


def test_the_cache_prune_holds_one_budget_and_keeps_the_live_build_state(tmp_path, monkeypatch):
    monkeypatch.setenv("PROMETHEUS_INCR_DIR", str(tmp_path / "prometheus" / "incr"))
    import incr_cache as ic
    base = tmp_path / "prometheus"
    assert ic.root().parent == base                  # (never the real cache)
    for sub in ("checkgraph", "daemons", "parts"):
        (base / sub).mkdir(parents=True)
        for k in range(5):
            (base / sub / f"f{k}.bin").write_bytes(b"x" * 200000)
    ic.prune(max_gb=0.0005)
    left = sorted(str(p.relative_to(base)) for p in base.rglob("*.bin"))
    assert all(f"daemons/f{k}.bin" in left for k in range(5)) and len(left) < 15
