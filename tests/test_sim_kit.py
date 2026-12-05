"""The sim kit (cad_bench/sim): scene dressing on an exported model, CAD props' height fields, simulated sensors."""

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ctypes.util                                    # noqa: E402
if sys.platform != "darwin" and ctypes.util.find_library("OSMesa"):   # the camera test renders offscreen (Linux; macOS
    os.environ.setdefault("MUJOCO_GL", "osmesa")      # uses its own). Not where OSMesa is missing: mujoco's import then
                                                       # fails for every later test in the run (the MJCF export's)

# an exported robot's MJCF as the harness writes it, reduced: a floor, a light, one free body
EXPORT = """<mujoco><compiler angle="radian"/><option/><visual><global/></visual><asset/>
  <worldbody><light pos="0 0 3"/><geom name="floor" type="plane" size="5 5 0.1" rgba="0.5 0.5 0.5 1"/>
    <body name="robot" pos="0 0 0.3"><freejoint/><geom type="box" size="0.1 0.06 0.04" group="1"/></body>
  </worldbody></mujoco>"""


def _dressed(tmp_path, obstacles, cameras=()):
    from cad_bench.sim import scene
    root = ET.fromstring(EXPORT)
    scene.dress(root, floor="plaza", floor_z=0.0)
    scene.add_decals(root, [{"from": (0.5, -1.0), "to": (0.5, 1.0), "w": 0.08}], 0.0)
    scene.add_obstacles(root, obstacles, 0.0)
    scene.add_body_cameras(root.find("worldbody/body"), cameras)
    p = tmp_path / "scene.xml"
    ET.ElementTree(root).write(p)
    return p


def test_dressed_scene_loads_and_its_obstacles_collide_but_are_drawn_weathered(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("trimesh")
    m = mujoco.MjModel.from_xml_path(str(_dressed(tmp_path, [{"type": "box", "pos": (1.5, 0.0), "size": (0.1, 0.6, 0.2)},
                                                            {"type": "cylinder", "pos": (1.5, 1.2), "size": (0.15, 0.3)}])))
    names = [m.geom(i).name for i in range(m.ngeom)]
    assert {"obstacle_0", "obstacle_0_vis", "obstacle_1", "obstacle_1_vis", "decal_0"} <= set(names)
    box, vis = m.geom("obstacle_0"), m.geom("obstacle_0_vis")
    assert box.contype[0] == 1 and box.rgba[3] == 0 and box.group[0] == 3      # collides, not drawn
    assert vis.contype[0] == 0 and m.mat_texid[vis.matid[0]].max() >= 0       # drawn, textured (UV-mapped mesh twin)
    assert m.geom("floor").matid[0] == mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, "plaza")


def test_body_camera_sees_a_textured_obstacle(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    from cad_bench.sim.sensors import StereoRig, cam_pose
    cams = [{"name": "cam_l", "pos": (0.1, 0.05, 0.1), "fovy": 46.4}, {"name": "cam_r", "pos": (0.1, -0.05, 0.1), "fovy": 46.4}]
    m = mujoco.MjModel.from_xml_path(str(_dressed(tmp_path, [{"type": "box", "pos": (1.2, 0.0), "size": (0.05, 1.0, 0.6)}],
                                                  cams)))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    try:
        rig = StereoRig(m, "cam_l", "cam_r", size=(320, 200), fovy=46.4)
    except Exception as e:                               # no offscreen GL here
        pytest.skip(f"no renderer: {e}")
    L, R = rig.grab(d, noise=0.0)
    assert L.shape == (200, 320) and abs(rig.baseline - 0.1) < 1e-9
    wall = L[60:140, 100:220].astype(float)
    assert wall.std() > 4.0                              # weathered, not a flat colour: something to track
    T = cam_pose(m, d, "cam_l")
    assert np.allclose(T[:3, 2], [1, 0, 0], atol=1e-6) and np.allclose(T[:3, 3], [0.1, 0.05, 0.4], atol=1e-6)


def test_lidar_sees_a_box():
    mujoco = pytest.importorskip("mujoco")
    from cad_bench.sim.sensors import Lidar2D
    spec = mujoco.MjSpec.from_string(EXPORT)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[1.5, 0, 0.2], size=[0.1, 0.6, 0.2])
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    pts, _ = Lidar2D(m, mount_b=(0.0, 0.0), noise=0.0).scan(d, (0.0, 0.0), 0.0)
    ahead = pts[np.abs(pts[:, 1]) < 0.3]
    assert len(ahead) and np.allclose(ahead[:, 0], 1.4, atol=0.02)          # the box's near face


def test_heightfield_keeps_a_pocket_a_hull_would_fill(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    trimesh = pytest.importorskip("trimesh")
    from cad_bench.sim.props import _heightfield
    # a 0.2 x 0.2 x 0.012 m plate with a 0.05 m square pocket 5 mm deep in its middle
    parts = [trimesh.creation.box(e, trimesh.transformations.translation_matrix(c)) for e, c in (
        ((0.2, 0.075, 0.012), (0, 0.0625, 0.006)), ((0.2, 0.075, 0.012), (0, -0.0625, 0.006)),
        ((0.075, 0.05, 0.012), (0.0625, 0, 0.006)), ((0.075, 0.05, 0.012), (-0.0625, 0, 0.006)),
        ((0.05, 0.05, 0.007), (0, 0, 0.0035)))]
    mesh = trimesh.util.concatenate(parts)
    h = _heightfield(mesh, tmp_path / "hf.bin")
    assert abs(h["z0"] - 0.007) < 1e-6 and abs(h["size"][2] - 0.005) < 1e-6 and abs(h["size"][0] - 0.1) < 1e-6
    xml = f"""<mujoco><asset><hfield name="hf" file="{h['file']}" size="{' '.join(str(v) for v in h['size'])}"/></asset>
      <worldbody><geom type="hfield" hfield="hf" pos="{h['center'][0]} {h['center'][1]} {h['z0']}"/></worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    z = lambda x, y: 1.0 - mujoco.mj_rayHfield(m, d, 0, np.array([x, y, 1.0]), np.array([0, 0, -1.0]))
    assert abs(z(0.0, 0.0) - 0.007) < 0.0015 and abs(z(0.07, 0.07) - 0.012) < 0.0015   # the pocket floor, the top
