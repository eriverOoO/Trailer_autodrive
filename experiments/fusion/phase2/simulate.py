"""Phase 2 survey simulation: render C920 frames and ray-cast G6 scans along a forward drive.

Sensors given to the arms (runs/phase2/<scenario>_<seed>/sensors):
  frames/NNNNN.png   C920 RGB (BGR on disk, 640x480), 2 Hz
  sensors.npz        scan stamps + ranges at 0.687 m (A-D) and 0.30 m (E) with IDENTICAL noise
                     draws, camera stamps, calibration used by the arms
Evaluation-only (runs/phase2/<scenario>_<seed>/truth.npz): poses, per-frame depth / instance
ids, obstacle boxes, bay. The arms never read truth.npz.

Geometry from vehicle_geometry.yaml: G6 at body x=-0.40 m, 0.687 m, nose-down pitch 1.397 deg,
1540 beams (as recorded), 12 Hz, range 0.15-12 m. The camera mount is the Phase-1 provisional
calibration (yaw 91.9, pitch 6.3 down, roll 0.7, left 0.275, FOV 56) with the best-estimate
height 0.15 m below the LiDAR;
in simulation it is exact by construction - a simulation advantage stated in the report.
"""
import os
os.environ.setdefault('PYOPENGL_PLATFORM', 'egl')
from pathlib import Path
import argparse
import json
import math
import time
import zlib

import cv2
import numpy as np
import pyrender
import trimesh
import yaml

from geometry import intrinsics, mount_extrinsics
from phase2.world import CAR_L, build

ROOT = Path(__file__).resolve().parents[3]
GEOM = yaml.safe_load((ROOT / 'mvsim_slam_real/src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml').read_text())
LIDAR_X = GEOM['lidar_mounting_offset'][0]          # -0.40 from body centre
LIDAR_Z = GEOM['lidar_mounting_offset'][2]          # 0.687
LIDAR_PITCH = GEOM['lidar_mounting_offset'][4]      # +0.0244 rad nose-down
E_HEIGHT = .30
BEAMS = 1540
ANGLES = -math.pi + 2 * math.pi * np.arange(BEAMS) / BEAMS
W, H = 640, 480
CAM = dict(fov=56., yaw=91.9, pitch=6.3, roll=.7, forward=0., left=.275, below=.15)
SPEED = GEOM['forward_velocity']                    # 0.14 m/s
SCAN_HZ, CAM_HZ = 12., 2.


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def laser_pose(body, height):
    """World pose (R, p) of the laser frame for body pose (x, y, yaw)."""
    R = rot_z(body[2]) @ rot_y(LIDAR_PITCH)
    p = np.array([body[0], body[1], 0.]) + rot_z(body[2]) @ np.array([LIDAR_X, 0., height])
    return R, p


def camera_pose(body):
    """World <- optical rotation and camera centre (camera mount is relative to the 0.687 m laser)."""
    R_so, t_so = mount_extrinsics(CAM['yaw'], CAM['pitch'], CAM['roll'], CAM['forward'], CAM['left'], CAM['below'])
    R_wl, p_wl = laser_pose(body, LIDAR_Z)
    R_wo = R_wl @ R_so.T
    c = p_wl + R_wl @ (-R_so.T @ t_so)
    return R_wo, c


# ------------------------------------------------------------------ rendering
def pyrender_scene(world, ambient):
    scene = pyrender.Scene(ambient_light=np.full(3, ambient), bg_color=(30, 32, 36, 255))
    seg = {}
    for i, part in enumerate(world.parts):
        if part.texture is not None:
            tex = pyrender.Texture(source=part.texture, source_channels='RGB')
            mat = pyrender.MetallicRoughnessMaterial(baseColorTexture=tex, metallicFactor=part.metallic,
                                                     roughnessFactor=part.roughness,
                                                     baseColorFactor=(1, 1, 1, part.alpha),
                                                     alphaMode='BLEND' if part.alpha < 1 else 'OPAQUE')
            mesh = pyrender.Mesh.from_trimesh(part.mesh, material=mat, smooth=False)
        elif isinstance(part.mesh.visual, trimesh.visual.ColorVisuals) and part.mesh.visual.kind == 'vertex':
            mesh = pyrender.Mesh.from_trimesh(part.mesh, smooth=False)
        else:
            c = np.asarray(part.color, float) / 255
            c[3] = part.alpha
            mat = pyrender.MetallicRoughnessMaterial(baseColorFactor=c, metallicFactor=part.metallic,
                                                     roughnessFactor=part.roughness,
                                                     alphaMode='BLEND' if part.alpha < 1 else 'OPAQUE')
            mesh = pyrender.Mesh.from_trimesh(part.mesh, material=mat, smooth=False)
        node = scene.add(mesh)
        seg[node] = i + 1
    return scene, seg


def add_lights(scene, rng, mode, k):
    nodes = []
    scale = 1.
    if mode == 'varying':
        # Dark -> normal -> bright cycle plus a warm spot that sweeps; stresses the camera only.
        scale = (.18, .45, 1., 1.7)[k % 4]
    sun = np.eye(4)
    sun[:3, :3] = rot_z(.7) @ rot_y(math.radians(-60))
    nodes.append(scene.add(pyrender.DirectionalLight(color=(1., .98, .95), intensity=3.2 * scale), pose=sun))
    for px in (-2, 4, 10):
        pose = np.eye(4)
        pose[:3, 3] = (px, 2.0, 3.0)
        nodes.append(scene.add(pyrender.PointLight(color=(1., 1., 1.), intensity=18 * scale), pose=pose))
    if mode == 'varying' and k % 3 == 0:
        pose = np.eye(4)
        pose[:3, 3] = (2 + (k % 9), -1, 1.5)
        pose[:3, :3] = rot_z(math.pi / 2) @ rot_y(math.radians(-80))
        nodes.append(scene.add(pyrender.SpotLight(color=(1., .75, .45), intensity=40, outerConeAngle=.6), pose=pose))
    return nodes


def render(renderer, scene, seg, cam_node, R_wo, c):
    pose = np.eye(4)
    pose[:3, :3] = R_wo @ np.diag([1., -1., -1.])      # optical -> OpenGL camera axes
    pose[:3, 3] = c
    scene.set_pose(cam_node, pose)
    color, depth = renderer.render(scene)
    ids = renderer.render(scene, flags=pyrender.RenderFlags.SEG, seg_node_map={n: (v, 0, 0) for n, v in seg.items()})[0][..., 0]
    return color, depth, ids


def camera_effects(rgb, rng, light_scale):
    img = rgb.astype(np.float32)
    img = cv2.GaussianBlur(img, (0, 0), .6)
    img = img * (1 + rng.normal(0, .02)) + rng.normal(0, 2.0 + 4.0 * (light_scale < .3), img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


# ------------------------------------------------------------------ LiDAR
class Lidar:
    def __init__(self, world):
        opaque = [p for p in world.parts if p.lidar != 'glass']
        glass = [p for p in world.parts if p.lidar == 'glass']
        self.opaque = trimesh.util.concatenate([p.mesh for p in opaque])
        self.spec = np.concatenate([np.full(len(p.mesh.faces), p.lidar == 'specular') for p in opaque])
        self.glass = trimesh.util.concatenate([p.mesh for p in glass]) if glass else None

    @staticmethod
    def _cast(mesh, o, d):
        idx_tri, idx_ray, loc = mesh.ray.intersects_id(o, d, multiple_hits=False, return_locations=True)
        r = np.full(len(o), np.inf)
        tri = np.full(len(o), -1)
        r[idx_ray] = np.linalg.norm(loc - o[idx_ray], axis=1)
        tri[idx_ray] = idx_tri
        return r, tri

    def scan(self, body, height, noise, drops):
        R, p = laser_pose(body, height)
        d = (R @ np.c_[np.cos(ANGLES), np.sin(ANGLES), np.zeros(BEAMS)].T).T
        o = np.repeat(p[None], BEAMS, 0)
        r, tri = self._cast(self.opaque, o, d)
        spec = (tri >= 0) & self.spec[np.clip(tri, 0, None)]
        r = np.where(spec & (drops[0] < .55), np.inf, r)          # specular: 55 % dropouts
        if self.glass is not None:
            rg, _ = self._cast(self.glass, o, d)
            hit_glass = np.isfinite(rg) & (rg < r) & (drops[1] < .15)  # glass: 15 % return, else pass
            r = np.where(hit_glass, rg, r)
        r = np.where(drops[2] < .03, np.inf, r)                     # base dropout
        r = r + noise
        r = np.where((r > .15) & (r < 12.), r, 0.)                  # G6 driver reports 0 = no return
        return r.astype(np.float32)


# ------------------------------------------------------------------ main
def simulate(scenario, seed, out, frames_only=False):
    out = Path(out)
    (out / 'sensors/frames').mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed * 1000 + zlib.crc32(scenario.encode()) % 997)
    world = build(scenario, seed)
    x_end = world.meta['x2'] + CAR_L + 1.4
    duration = (x_end + 1.0) / SPEED
    t_scan = np.arange(0, duration, 1 / SCAN_HZ)
    sway = .02 * np.sin(2 * math.pi * t_scan / 9.) + rng.normal(0, .003, len(t_scan)).cumsum() * .1
    body = np.c_[-1.0 + SPEED * t_scan, sway, np.gradient(sway, SPEED / SCAN_HZ)]
    body[:, 2] = np.arctan(body[:, 2])
    lidar = Lidar(world)
    scans = np.zeros((2, len(t_scan), BEAMS), np.float32)
    t0 = time.perf_counter()
    for k, q in enumerate(body):
        noise = rng.normal(0, .010, BEAMS)
        drops = rng.random((3, BEAMS))
        scans[0, k] = lidar.scan(q, LIDAR_Z, noise, drops)
        scans[1, k] = lidar.scan(q, E_HEIGHT, noise, drops)      # E: same draws, lower mount
    lidar_s = time.perf_counter() - t0

    # Camera at 2 Hz with a 0-40 ms stamp offset from the nearest scan (as measured in Phase 1).
    base = np.arange(.25, duration - .25, 1 / CAM_HZ)
    t_cam = base + rng.uniform(0, .04, len(base))
    cam_body = np.c_[np.interp(t_cam, t_scan, body[:, 0]), np.interp(t_cam, t_scan, body[:, 1]),
                     np.interp(t_cam, t_scan, body[:, 2])]
    renderer = pyrender.OffscreenRenderer(W, H)
    scene, seg = pyrender_scene(world, ambient=.25)
    K = intrinsics(CAM['fov'], W, H)
    cam_node = scene.add(pyrender.IntrinsicsCamera(K[0, 0], K[1, 1], K[0, 2], K[1, 2], znear=.05, zfar=60.))
    depths, ids = [], []
    for k, q in enumerate(cam_body):
        lights = add_lights(scene, rng, world.light, k)
        R_wo, c = camera_pose(q)
        color, depth, inst = render(renderer, scene, seg, cam_node, R_wo, c)
        scale = (.18, .45, 1., 1.7)[k % 4] if world.light == 'varying' else 1.
        rgb = camera_effects(color[..., :3], rng, scale)
        cv2.imwrite(str(out / f'sensors/frames/{k:05d}.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        depths.append(depth.astype(np.float16))
        ids.append(inst.astype(np.uint8))
        for n in lights:
            scene.remove_node(n)
    renderer.delete()
    cal = dict(fov_x_deg=CAM['fov'], mount=dict(yaw_deg=CAM['yaw'], pitch_deg=CAM['pitch'], roll_deg=CAM['roll'],
                                                forward_m=CAM['forward'], left_m=CAM['left'],
                                                height_below_lidar_m=CAM['below']),
               lidar_height_m=LIDAR_Z, e_lidar_height_m=E_HEIGHT, lidar_x_m=LIDAR_X, lidar_pitch_rad=LIDAR_PITCH)
    np.savez_compressed(out / 'sensors/sensors.npz', scan_t=t_scan, scans=scans[0], scans_e=scans[1],
                        angles=ANGLES, cam_t=t_cam, calibration=json.dumps(cal))
    names = [p.name for p in world.parts]
    np.savez_compressed(out / 'truth.npz', scan_pose=body, cam_pose=cam_body, depth=np.asarray(depths),
                        ids=np.asarray(ids), part_names=np.array(names), boxes=json.dumps(world.truth_boxes()),
                        bay=json.dumps(world.bay), meta=json.dumps(world.meta), light=world.light)
    info = dict(scenario=scenario, seed=seed, scans=len(t_scan), frames=len(t_cam), duration_s=duration,
                lidar_cast_s=lidar_s, valid_return_frac_687=float((scans[0] > 0).mean()),
                valid_return_frac_30=float((scans[1] > 0).mean()))
    (out / 'sim.json').write_text(json.dumps(info, indent=2))
    print(json.dumps(info))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('scenario')
    p.add_argument('seed', type=int)
    p.add_argument('out', type=Path)
    a = p.parse_args()
    simulate(a.scenario, a.seed, a.out)
