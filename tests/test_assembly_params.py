import os, sys, textwrap
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import pytest
import scraft

try:
    scraft.cli()
except scraft.SolidCraftError:
    pytest.skip("solidcraft-cli not installed", allow_module_level=True)


def test_an_assembly_parameter_reaches_its_linked_parts(tmp_path):
    """Dec 9: SolidCraft's link overrides take values, not the assembly's expressions; the harness pushes them"""
    import scdesign
    (tmp_path / "two_build.py").write_text(textwrap.dedent('''
        import scdesign
        from scdesign import Design

        def build_part(job):
            name, target, log = job
            d = Design(target=target)
            d.param("W", "10 mm")
            d.box(name, ("W", 10, 10), (0, 30 if name == "b" else 0, 0))
            d.save(target)
            d.close()

        def build(out_path, connect=False, log=False):
            return scdesign.assembly(out_path, build_part, ["a", "b"], {"W": "10 mm"})
    '''))
    sc = scdesign.from_script(str(tmp_path / "two_build.py"))
    for w in (10.0, 40.0):
        p = scraft.parts(sc, W=f"{w} mm")
        for n in ("a", "b"):
            bb = p[n].bounding_box()
            assert abs(bb.max.X - bb.min.X - w) < 1e-6, (n, w)
