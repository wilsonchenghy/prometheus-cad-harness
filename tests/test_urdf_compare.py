import os
import trimesh


def test_posed_mesh_turns_a_child_link_about_its_joint(tmp_path):
    from cad_bench.urdf_compare import posed_mesh
    trimesh.creation.box((0.01, 0.01, 0.1), transform=trimesh.transformations.translation_matrix((0, 0, 0.05))).export(
        tmp_path / "rod.stl")
    (tmp_path / "r.urdf").write_text("""<robot name="t"><link name="base"/>
      <link name="arm"><visual><geometry><mesh filename="package://t/meshes/rod.stl"/></geometry></visual></link>
      <joint name="j" type="revolute"><parent link="base"/><child link="arm"/><origin xyz="0 0 0.2" rpy="0 0 0"/>
      <axis xyz="0 1 0"/></joint></robot>""")
    up = posed_mesh(str(tmp_path / "r.urdf")).bounds
    assert abs(up[1][2] - 300) < 1e-3                       # (mm: the joint at 200, the rod 100 up)
    side = posed_mesh(str(tmp_path / "r.urdf"), {"j": 90}).bounds
    assert abs(side[1][0] - 100) < 1e-3 and abs(side[1][2] - 205) < 1e-3
