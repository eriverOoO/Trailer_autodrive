"""Targetless camera-LiDAR calibration for the left C920, without any learned model.

The repository has no measured intrinsics or extrinsics for the C920 (calibration_file was
empty in the 2026-12-01 runs; camera_lidar_mount_estimate.yaml marks height as unmeasured).
Every arm that projects LiDAR into the image (B, C, D) needs the same calibration, so it is
estimated once here, model-free:

  horizontal parameters (focal length, yaw, forward/left offset)
      G6 foreground range discontinuities are silhouette edges of physical objects (pillars,
      pedestals, ride-on bodies). Projected into the image they must land on strong vertical
      image edges (Levinson & Thrun, RSS 2013 style edge alignment). Grid search + Nelder-Mead
      on the calibration bag; score re-checked on a held-out bag.
  vertical parameters (height below LiDAR, pitch, roll)
      Not observable from a horizontal 2D scan plus vertical edges. They are reported as
      'provisional' and swept in the sensitivity analysis rather than silently fixed.

Output: calibration.json usable by camera_perception_pkg.parking_objects.ScanProjection.
"""
from pathlib import Path
import argparse
import json
import math

import cv2
import numpy as np
from scipy.optimize import minimize

W, H = 640, 480
BODY_TO_OPTICAL = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(roll), math.sin(roll), math.cos(pitch),
                                                math.sin(pitch), math.cos(yaw), math.sin(yaw)))
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def extrinsics(p):
    """p: dict with yaw_deg, pitch_deg, roll_deg, forward_m, left_m, height_below_lidar_m.

    Same convention as parking_objects.left_mount_transform (camera body x forward-looking,
    mounted with yaw about the LiDAR z axis); returns (R, t) mapping scan-frame -> optical.
    """
    centre = np.array([p['forward_m'], p['left_m'], -p['height_below_lidar_m']])
    body_to_scan = rot(*np.radians([p['roll_deg'], p['pitch_deg'], p['yaw_deg']]))
    r = BODY_TO_OPTICAL @ body_to_scan.T
    return r, -r @ centre


def camera_matrix(fov_x_deg, w=W, h=H):
    f = (w / 2) / math.tan(math.radians(fov_x_deg) / 2)
    return np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.]])


def foreground_edges(ranges, angles, jump=.30, rmin=.35, rmax=10.):
    """Scan points on the near side of a depth discontinuity (object silhouettes)."""
    r = np.where(np.isfinite(ranges) & (ranges > rmin) & (ranges < rmax), ranges, np.inf)
    keep = []
    n = len(r)
    for i in np.flatnonzero(np.isfinite(r)):
        for j in ((i - 1) % n, (i + 1) % n, (i - 2) % n, (i + 2) % n):
            if r[j] - r[i] > jump:  # neighbour farther or no return -> i is a silhouette point
                keep.append(i)
                break
    keep = np.asarray(keep, int)
    return np.c_[r[keep] * np.cos(angles[keep]), r[keep] * np.sin(angles[keep]), np.zeros(len(keep))]


def edge_field(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float32)
    gx = np.abs(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3))
    gx = cv2.GaussianBlur(gx, (0, 0), 2.0)
    # Column-wise vertical smoothing: vertical edges tolerate unknown height/pitch.
    gx = cv2.blur(gx, (1, 41))
    return gx / (np.quantile(gx, .99) + 1e-6)


def load(directory, step):
    d = np.load(Path(directory) / 'frames.npz')
    samples = []
    for k in range(0, len(d['scan']), step):
        img = cv2.imread(str(Path(directory) / 'frames' / f'{k:05d}.png'))
        pts = foreground_edges(d['scan'][k], d['scan_angles'])
        if len(pts):
            samples.append((pts, edge_field(img)))
    return samples


def score(samples, fov, params):
    k = camera_matrix(fov)
    r, t = extrinsics(params)
    total, count = 0., 0
    for pts, field in samples:
        c = pts @ r.T + t
        c = c[c[:, 2] > .3]
        if not len(c):
            continue
        uv = c @ k.T
        uv = uv[:, :2] / uv[:, 2:]
        inside = (uv[:, 0] >= 2) & (uv[:, 0] < W - 2) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
        uv = uv[inside]
        if not len(uv):
            continue
        total += float(field[uv[:, 1].astype(int), uv[:, 0].astype(int)].sum())
        count += len(uv)
    return total / max(count, 1), count


def nominal(height=.25):
    return dict(yaw_deg=90., pitch_deg=0., roll_deg=0., forward_m=0., left_m=.275, height_below_lidar_m=height)


def calibrate(train, test, out, step, height):
    tr, te = load(train, step), load(test, step)
    base = nominal(height)

    def unpack(x):
        p = dict(base)
        p.update(yaw_deg=x[1], forward_m=x[2])
        return x[0], p

    grid = []
    for fov in np.arange(38., 76., 1.):
        for yaw in np.arange(80., 100.1, .5):
            for fwd in (-.3, -.15, 0., .15, .3, .45):
                s, n = score(tr, fov, unpack((fov, yaw, fwd))[1])
                grid.append((s, fov, yaw, fwd, n))
    grid.sort(reverse=True)
    best = None
    for s0, fov, yaw, fwd, _ in grid[:5]:
        res = minimize(lambda x: -score(tr, *unpack(x))[0], [fov, yaw, fwd], method='Nelder-Mead',
                       options=dict(xatol=.02, fatol=1e-5, maxiter=400, initial_simplex=[
                           [fov, yaw, fwd], [fov + 2, yaw, fwd], [fov, yaw + 1, fwd], [fov, yaw, fwd + .1]]))
        if best is None or res.fun < best.fun:
            best = res
    fov, params = unpack(best.x)
    # Profile likelihood over FOV: how sharply does the data constrain focal length?
    profile = []
    for f in np.arange(38., 76., 1.):
        r = minimize(lambda x: -score(tr, f, unpack((f, x[0], x[1]))[1])[0], [params['yaw_deg'], params['forward_m']],
                     method='Nelder-Mead', options=dict(xatol=.02, fatol=1e-5, maxiter=200))
        profile.append(dict(fov_x_deg=float(f), train_score=float(-r.fun), yaw_deg=float(r.x[0]), forward_m=float(r.x[1])))
    report = dict(
        method='G6 silhouette points vs vertical image edges (model-free); vertical parameters NOT estimated',
        train=str(train), test=str(test), frame_step=step,
        fov_x_deg=float(fov), camera_matrix=camera_matrix(fov).tolist(), mount=params,
        provisional=['height_below_lidar_m', 'pitch_deg', 'roll_deg', 'left_m'],
        train_score=score(tr, fov, params)[0], test_score=score(te, fov, params)[0],
        test_points=score(te, fov, params)[1],
        reference_scores_on_test={
            'spec_c920_65.8deg_yaw90': score(te, 65.8, nominal(height))[0],
            'moge_estimated_46.5deg_yaw90': score(te, 46.5, nominal(height))[0],
            'calibrated_fov_yaw90_fwd0': score(te, fov, nominal(height))[0],
            'random_baseline_shifted_yaw': float(np.mean([score(te, fov, dict(params, yaw_deg=params['yaw_deg'] + d))[0]
                                                          for d in (-12, -8, 8, 12)])),
        },
        fov_profile=profile, top_grid=[dict(score=g[0], fov=g[1], yaw=g[2], forward=g[3]) for g in grid[:10]])
    r, t = extrinsics(params)
    report['scan_projection'] = dict(image_size=[W, H], camera_frame='c920_optical', scan_frame='laser_frame',
                                     camera_matrix=camera_matrix(fov).tolist(), distortion_coefficients=[0., 0., 0., 0.],
                                     lidar_to_camera_rotation=r.tolist(), lidar_to_camera_translation_m=t.tolist())
    Path(out).write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k not in ('fov_profile', 'top_grid', 'scan_projection')}, indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('train', type=Path)
    p.add_argument('test', type=Path)
    p.add_argument('out', type=Path)
    p.add_argument('--step', type=int, default=2)
    p.add_argument('--height', type=float, default=.25, help='provisional camera height below LiDAR (m)')
    a = p.parse_args()
    calibrate(a.train, a.test, a.out, a.step, a.height)
