"""cad_bench.finish_check on made-up bodies: a bare motor and a square edge are found, a rounded one and a covered motor
pass; "behind" or no reason is not an answer. fit_audit.mounts: a motor on the maker's holes passes, on made-up ones fails"""
import sys
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[1] / "occ_services")]
import trimesh  # noqa: E402

from cad_bench import finish_check as fc, fit_audit as fa  # noqa: E402

T = trimesh.transformations.translation_matrix


def test_look():
    box, ball = trimesh.creation.box([60, 60, 60]), trimesh.creation.icosphere(4, 40)
    motor = trimesh.creation.cylinder(20, 30, transform=T([120, 0, 0]))
    F = fc.look([("a", "block", box), ("L_motor_j1", "motor", motor), ("b", "ball", ball.apply_translation([0, 150, 0]))], 1.0)
    kinds = {(k, n) for k, n, *_ in F}
    assert ("EDGE", "a/block") in kinds and ("MECHANISM", "L_motor_j1") in kinds and not any("ball" in n for _, n in kinds)
    shell = trimesh.creation.icosphere(4, 40).apply_translation([120, 0, 0])
    assert not fc.look([("L_motor_j1", "motor", motor), ("c", "cover", shell)], 1.0)


def test_answers():
    A = [{"name": "elbow"}, {"name": "hand"}, {"name": "base"}]
    assert fc.answers("elbow: level - slim, one shape, no motor showing\nhand: behind - bare rails and screws\nbase: ahead", A) == {
        "elbow": "level", "hand": "behind", "base": ""}


def test_mounts():
    import vendor_parts as vp
    sz, r, n, ph, z, dep = vp.MOUNTS["damiao_j4310"]["output"]
    motor = trimesh.creation.cylinder(28.5, 46, transform=T([0, 0, -23]))
    motor.metadata["pose"] = np.eye(4)

    def ring(r_, z_, s):
        return [("x", f"screw_{q}", trimesh.creation.cylinder(1.5, 10, transform=T([r_ * np.cos(q), r_ * np.sin(q), z_ + 1.0 * s])))
                for q in np.radians(np.arange(n if s > 0 else 4) * (60 if s > 0 else 90) + (0 if s > 0 else 45))]
    good = [("L_motor_j5", "motor", motor)] + ring(r, 0, 1) + ring(19.0, -46.0, -1)
    assert not [x for x in fa.mounts(good) if "output" in x]
    assert [x for x in fa.mounts([good[0]] + ring(12.0, 0, 1)) if "output held by 0" in x]


def test_slides():
    post, finger = trimesh.creation.box([4, 4, 20]), trimesh.creation.box([4, 4, 20], T([0, 10, 0]))
    B = [("hand", "post", post), ("finger", "blade", finger)]
    rule = lambda dy: [{"move": "^finger", "by": [0, dy, 0], "against": "hand"}]
    assert fa.slides(B, rule(-8), 5.0, 0.12, []) and not fa.slides(B, rule(8), 5.0, 0.12, [])


def test_approved(tmp_path):
    from cad_bench import signoff
    (tmp_path / "d.approved.json").write_text('{"^finger": "fine, do not rework them"}')
    P = lambda t: signoff.approved_problems(tmp_path / "d.sc", ["finger_left", "base"], t)
    assert len(P("\n## finger_left\n- looks: slimmer blades")) == 1
    assert not P("\n## finger_left\n- owner asked: make the fingers longer")
