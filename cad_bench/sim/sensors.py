"""Simulated sensors for a robot exported from the harness (MuJoCo): body-mounted cameras rendered to images, and a
planar lidar by ray casts. Part of the sim kit (cad_bench/sim): add them to your own robot's sim.

Cameras. sim.scene.add_body_cameras(base_body, [{"name", "pos", "pitch", "fovy"}]) mounts them; then

    rig = StereoRig(model, "cam_l", "cam_r", size=(640, 400), fovy=46.4)
    left, right = rig.grab(data)          # 8-bit grey images with sensor noise (rig.rgb: the colour frames)
    T = cam_pose(model, data, "cam_l")    # the camera's world pose, OpenCV convention (x right, y down, z forward)

rig.K is the pinhole matrix; rig.baseline the distance between the two cameras. A MuJoCo camera looks down its -z
with y up, so R_cv = R_mj @ diag(1, -1, -1) (FLIP).

Lidar2D: a planar scanner of the RPLIDAR C1 / LDROBOT LD06 class: a scan plane `height` above the floor (or mounted
on the body with `mount3d`, tilting with it), `fov` degrees centred ahead, `n` beams, `max_range`, Gaussian range
noise. Rays see the scene's obstacles (geom group 0) and not the robot (its meshes in group 1, its contact shapes in
group 3). Hits are placed in the world by the pose the caller gives (an estimate: a pose error smears the map the
way it would on the robot).
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

FLIP = np.diag([1.0, -1.0, -1.0])


def cam_pose(model, data, name):
    """a MuJoCo camera's world pose as a 4 x 4 in OpenCV's camera convention"""
    i = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, name)
    T = np.eye(4)
    T[:3, :3] = data.cam_xmat[i].reshape(3, 3) @ FLIP
    T[:3, 3] = data.cam_xpos[i]
    return T


def intrinsics(size, fovy):
    """the pinhole matrix K of a (W, H) image with a vertical field of view of fovy degrees"""
    W, H = size
    f = (H / 2) / math.tan(math.radians(fovy) / 2)
    return np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])


class StereoRig:
    """two body-mounted MuJoCo cameras rendered as a rectified grey stereo pair (or one camera: right=None)"""

    def __init__(self, model, left="cam_l", right="cam_r", size=(640, 400), fovy=46.4):
        self.m, self.names, (self.W, self.H) = model, tuple(n for n in (left, right) if n), size
        self.r = mujoco.Renderer(model, self.H, self.W)
        self.K = intrinsics(size, fovy)
        cid = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, n)
        self.baseline = float(np.linalg.norm(model.cam_pos[cid(left)] - model.cam_pos[cid(right)])) if right else 0.0
        self.rgb = []

    def grab(self, data, noise=1.5, rng=None):
        """grey images (8 bit, one per camera) with a little sensor noise; the colour frames are kept in self.rgb"""
        out, self.rgb = [], []
        for n in self.names:
            self.r.update_scene(data, camera=n)
            rgb = self.r.render()
            self.rgb.append(rgb)
            g = rgb.astype(np.float32) @ np.array([0.299, 0.587, 0.114], np.float32)
            if noise:
                g += (rng or np.random.default_rng()).normal(0, noise, g.shape).astype(np.float32)
            out.append(np.clip(g, 0, 255).astype(np.uint8))
        return out


class Lidar2D:
    def __init__(self, model, mount_b=(0.23, 0.0), height=0.2, fov=270.0, n=135, max_range=4.0, noise=0.01,
                 rate_hz=10.0, seed=0, mount3d=None):
        """mount3d: the scan centre in the base body's frame (m), as the CAD places the lidar; then the scan plane
        is the body's own (it tilts with the body, as on the robot) instead of a fixed height under the nose"""
        self.m3 = None if mount3d is None else np.asarray(mount3d, float)
        self.last = None                         # (origin, true hit points) of the latest scan, for drawing
        self.m = model
        self.mount = np.array(mount_b, float)
        self.h, self.n, self.max_range, self.noise = height, n, max_range, noise
        self.period = 1.0 / rate_hz
        self.t_last = -1e9
        self.ang = np.radians(np.linspace(-fov / 2, fov / 2, n))
        self.rng = np.random.default_rng(seed)
        self.groups = np.array([1, 0, 0, 0, 0, 0], np.uint8)
        self.floor_z = float(model.geom_pos[model.geom("floor").id][2])
        self.base = model.body(1).id

    def due(self, t):
        return t >= self.t_last + self.period - 1e-9

    def scan(self, d, est_xy, est_yaw):
        """World points of this scan's hits (by the estimated pose) and the true ray origin (for drawing)."""
        self.t_last = d.time
        if self.m3 is not None:
            return self._scan3d(d, est_xy, est_yaw)
        R = d.xmat[self.base].reshape(3, 3)
        yaw = math.atan2(R[1, 0], R[0, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        o = d.xpos[self.base][:2] + np.array([[c, -s], [s, c]]) @ self.mount
        pnt = np.array([o[0], o[1], self.floor_z + self.h])
        a = yaw + self.ang
        vec = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], 1).reshape(-1)
        gid = np.zeros(self.n, np.int32)
        dist = np.zeros(self.n)
        mujoco.mj_multiRay(self.m, d, pnt, vec, self.groups, 1, self.base, gid, dist, None, self.n, self.max_range)
        ok = (gid >= 0) & (dist > 0) & (dist < self.max_range)
        r = dist[ok] + self.rng.normal(0, self.noise, int(ok.sum()))
        ce, se = math.cos(est_yaw), math.sin(est_yaw)
        oe = np.asarray(est_xy) + np.array([[ce, -se], [se, ce]]) @ self.mount
        ae = est_yaw + self.ang[ok]
        return np.stack([oe[0] + r * np.cos(ae), oe[1] + r * np.sin(ae)], 1), pnt

    def _scan3d(self, d, est_xy, est_yaw):
        R = d.xmat[self.base].reshape(3, 3)
        pnt = d.xpos[self.base] + R @ self.m3
        dirs_b = np.stack([np.cos(self.ang), np.sin(self.ang), np.zeros_like(self.ang)], 1)
        vec = (dirs_b @ R.T).reshape(-1)
        gid = np.zeros(self.n, np.int32)
        dist = np.zeros(self.n)
        mujoco.mj_multiRay(self.m, d, pnt, vec, self.groups, 1, self.base, gid, dist, None, self.n, self.max_range)
        ok = (gid >= 0) & (dist > 0) & (dist < self.max_range)
        true_hits = pnt + dirs_b[ok] @ R.T * dist[ok][:, None]
        self.last = (pnt.copy(), true_hits, (dirs_b @ R.T), np.where(ok, dist, self.max_range))
        r = dist[ok] + self.rng.normal(0, self.noise, int(ok.sum()))
        ce, se = math.cos(est_yaw), math.sin(est_yaw)
        Rz = np.array([[ce, -se], [se, ce]])
        oe = np.asarray(est_xy) + Rz @ self.m3[:2]
        ae = est_yaw + self.ang[ok]
        return np.stack([oe[0] + r * np.cos(ae), oe[1] + r * np.sin(ae)], 1), pnt
