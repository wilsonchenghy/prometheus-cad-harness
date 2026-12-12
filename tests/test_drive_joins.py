import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))


def test_a_keyed_or_planet_carrier_join_passes_torque():
    """a round shaft in a round hub passes no torque unless a positive joint is declared (a key, a planet carrier)"""
    from build123d import Cylinder
    from function_check import drive_report
    parts = [("shaft", Cylinder(4, 30)), ("hub", Cylinder(12, 10) - Cylinder(4, 10))]
    for how, ok in (("keyed on the shaft", True), ("the planet carrier: its pins", True), ("rests on it", False)):
        r = drive_report(parts, [{"name": "d", "path": ["shaft", "hub"]}], joins=[["shaft", "hub", how]])
        assert all(st["ok"] for st in r[0]["steps"]) == ok, (how, r)
