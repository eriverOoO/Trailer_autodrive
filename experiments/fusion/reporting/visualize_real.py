"""Perception / point-map figure on REAL frames (Phase 1). No ground truth exists here.

Per frame: (1) C920 image + YOLO11n boxes (field threshold) + G6 returns projected with the
provisional calibration, coloured by range; (2) MoGe-2 ViT-L depth; (3) top view in the G6 frame:
MoGe points split by height (below / at / above the 0.687 m scan plane) and the measured scan.
MoGe points are shown with the per-frame LiDAR scale when the anchor fit passed, otherwise RAW
(labelled), so the figure never presents unanchored geometry as calibrated.
"""
from pathlib import Path
import argparse
import json

import cv2
import numpy as np

from geometry import Calibration, anchor_fit, intrinsics, mount_extrinsics, project, sample_map, scan_points

H_LIDAR = .687


def panel(bag, k, tag, cal):
    d = np.load(bag / 'frames.npz')
    img = cv2.imread(str(bag / f'frames/{k:05d}.png'))
    boxes = json.loads((bag / 'yolo.json').read_text())['detections'][k]
    pm = np.load(bag / f'moge_{tag}/points.npy', mmap_mode='r')[k].astype(np.float32)
    pts, _ = scan_points(d['scan'][k], d['scan_angles'])
    uv, inside, opt = project(cal, pts, 1.)
    a = img.copy()
    for b in boxes:
        x, y, w, h = b['box']
        cv2.rectangle(a, (x, y), (x + w, y + h), (0, 220, 0), 2)
        cv2.putText(a, f"ride-on {b['confidence']:.2f}", (x + 4, y + 22), 0, .6, (0, 220, 0), 2)
    for (u, v), z in zip(uv[inside], opt[inside, 2]):
        c = cv2.applyColorMap(np.uint8([[np.clip(z / 8 * 255, 0, 255)]]), cv2.COLORMAP_TURBO)[0, 0]
        cv2.circle(a, (int(u), int(v)), 3, tuple(int(x) for x in c), -1)
    cv2.putText(a, f'{bag.name} #{k}  G6 returns in view: {int(inside.sum())}', (6, 470), 0, .6, (255, 255, 255), 2)
    z = pm[..., 2]
    zv = np.where(np.isfinite(z), z, np.nan)
    dep = cv2.applyColorMap(np.uint8(np.clip(np.nan_to_num(zv, nan=8) / 8 * 255, 0, 255)), cv2.COLORMAP_TURBO)
    dep = cv2.resize(dep, (640, 480), interpolation=cv2.INTER_NEAREST)
    cv2.putText(dep, f'MoGe-2 {tag} depth (0-8 m)', (6, 24), 0, .7, (255, 255, 255), 2)
    pred = sample_map(pm, uv[inside] * (pm.shape[1] / 640)) if inside.any() else np.zeros((0, 3))
    fit = anchor_fit(pred, opt[inside], metric_prior=True, seed=k)
    P = pm.reshape(-1, 3)
    P = P[np.isfinite(P).all(1)]
    label = 'raw metric (anchor rejected)'
    if fit.ok:
        P = P * fit.scale + fit.shift
        label = f'LiDAR-anchored s={fit.scale:.2f}'
    L = cal.to_scan(P[::3])
    hgt = L[:, 2] + H_LIDAR
    top = np.full((480, 640, 3), 255, np.uint8)
    scale = 80.  # px per metre; G6 at (320, 440), +y (left) is up
    def to_px(x, y):
        return (320 - y * scale).astype(int), (440 - x * 0 - y * 0 - (x * 0)).astype(int)
    for band, col in (((0, H_LIDAR - .08), (220, 0, 220)), ((H_LIDAR - .08, H_LIDAR + .08), (0, 160, 0)), ((H_LIDAR + .08, 2.), (255, 140, 0))):
        m = (hgt > max(band[0], .05)) & (hgt < band[1]) & (np.hypot(L[:, 0], L[:, 1]) < 5.5)
        px = (320 - L[m, 0] * scale).astype(int)   # forward (+x) to the left of the panel
        py = (440 - L[m, 1] * scale).astype(int)   # left (+y) upward
        ok = (px >= 0) & (px < 640) & (py >= 0) & (py < 480)
        top[py[ok], px[ok]] = col
    S = pts[np.hypot(pts[:, 0], pts[:, 1]) < 5.5]
    for x, y in S[:, :2]:
        cv2.circle(top, (int(320 - x * scale), int(440 - y * scale)), 2, (0, 0, 0), -1)
    cv2.circle(top, (320, 440), 5, (0, 0, 255), -1)
    for i, t in enumerate(('top view, 0.8 m grid  black: G6 scan (0.687 m)', 'magenta: MoGe below scan plane',
                           'green: at scan plane  orange: above', f'MoGe points: {label}')):
        cv2.putText(top, t, (6, 22 + 20 * i), 0, .5, (40, 40, 40), 1)
    for g in range(-8, 9):
        cv2.line(top, (int(320 + g * .8 * scale), 0), (int(320 + g * .8 * scale), 480), (235, 235, 235), 1)
    return np.hstack([a, dep, top])


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('out', type=Path)
    p.add_argument('--bag', type=Path, default=Path('runs/phase1/data/184243'))
    p.add_argument('--frames', type=int, nargs='+', default=[120, 294])
    p.add_argument('--tag', default='vitl_fov56')
    p.add_argument('--below', type=float, default=.15)
    a = p.parse_args()
    R, t = mount_extrinsics(91.9, 6.3, .7, 0., .275, a.below)
    cal = Calibration(intrinsics(56, 640, 480), R, t, (640, 480), H_LIDAR)
    rows = [panel(a.bag, k, a.tag, cal) for k in a.frames]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(a.out), np.vstack(rows))
