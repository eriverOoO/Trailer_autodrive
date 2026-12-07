"""Phase 1: offline A/B/C/D comparison on real 2026-12-01 field recordings.

There is NO ground truth in these recordings. Everything is scored against the G6 LiDAR
(held-out returns) or against internal consistency, and every metric says which.

Arms
  A  G6 + Cartographer map only (reference map, /map from the bag)
  B  A + YOLO11n boxes associated to G6 returns with the repo's associate_candidates
  C  B + PointDiT (official; reported 'unverified' when its output is absent)
  D  B + MoGe-2 (ViT-S real-time variant; ViT-L reported as a quality reference)
"""
from pathlib import Path
import argparse
import csv
import json
import math

import cv2
import numpy as np
from scipy.ndimage import binary_dilation
from scipy.spatial import cKDTree

from camera_perception_pkg.parking_objects import Candidate, associate_candidates
from geometry import (AILayer, Calibration, anchor_fit, intrinsics, mount_extrinsics, point_sigma,
                      project, sample_map, scan_points, segment_box)

LIDAR_HEIGHT = .687


def load_model(directory, tag):
    d = Path(directory) / tag
    if not (d / 'points.npy').exists():
        meta = json.loads((d / 'meta.json').read_text()) if (d / 'meta.json').exists() else {}
        return None, meta
    return np.load(d / 'points.npy', mmap_mode='r'), json.loads((d / 'meta.json').read_text())


def to_map(pose, scan_xyz):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x = pose[0] + c * scan_xyz[:, 0] - s * scan_xyz[:, 1]
    y = pose[1] + s * scan_xyz[:, 0] + c * scan_xyz[:, 1]
    return np.c_[x, y, scan_xyz[:, 2] + LIDAR_HEIGHT]


def stats(a, prefix):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    if not len(a):
        return {f'{prefix}_n': 0}
    return {f'{prefix}_n': len(a), f'{prefix}_p50': float(np.median(a)), f'{prefix}_p80': float(np.quantile(a, .8)),
            f'{prefix}_mean': float(a.mean()), f'{prefix}_rmse': float(np.sqrt(np.mean(a ** 2)))}


def evaluate(directory, tag, metric, cal, out_dir, label):
    data = np.load(Path(directory) / 'frames.npz')
    yolo = json.loads((Path(directory) / 'yolo.json').read_text())['detections']
    cmap = np.load(Path(directory) / 'map.npz')
    grid = cmap['data'].astype(np.int16)
    origin, res = np.asarray(cmap['origin'][:2]), float(cmap['resolution'])
    points, meta = load_model(directory, tag)
    if points is None:
        return dict(label=label, model=tag, status=meta.get('status', 'unverified'),
                    reason=meta.get('reason', 'model output missing')), []
    scale_px = points.shape[2] / cal.size[0]
    layer = AILayer(origin, grid.shape, res)
    layer_low = AILayer(origin, grid.shape, res)    # contributions below the scan plane
    layer_high = AILayer(origin, grid.shape, res)   # contributions above the scan plane
    rows, raw_err, held_err, scales, chamfer = [], [], [], [], []
    car = dict(b_plausible=0, d_plausible=0, frames_with_box=0, b_associated=0, d_segmented=0, both=0, near_diff=[])
    prev_cloud = None
    for k in range(len(data['scan'])):
        if not data['pose_ok'][k]:
            continue
        pts, _ = scan_points(data['scan'][k], data['scan_angles'])
        uv, inside, opt = project(cal, pts, scale_px)
        pm = np.asarray(points[k], np.float32)
        pred = sample_map(pm, uv[inside]) if inside.any() else np.zeros((0, 3))
        fit = anchor_fit(pred, opt[inside], metric_prior=metric, seed=k)
        raw_err += list(fit.raw_heldout_err)
        row = dict(frame=k, anchors=fit.n_anchor, fit_ok=fit.ok, reason=fit.reason, scale=fit.scale,
                   heldout_p50=float(np.median(fit.heldout_err)) if len(fit.heldout_err) else np.nan,
                   raw_p50=float(np.median(fit.raw_heldout_err)) if len(fit.raw_heldout_err) else np.nan)
        cloud = None
        if fit.ok:
            held_err += list(fit.heldout_err)
            scales.append((k, fit.scale))
            p80 = float(np.quantile(fit.heldout_err, .8)) if len(fit.heldout_err) else .2
            anchored = pm[::2, ::2].reshape(-1, 3).astype(float)
            anchored = anchored[np.isfinite(anchored).all(1)] * fit.scale + fit.shift
            anchored = anchored[(anchored[:, 2] > .2) & (anchored[:, 2] < 6.)]
            sigma = point_sigma(anchored[:, 2], p80)
            world = to_map(data['pose'][k], cal.to_scan(anchored))
            layer.add(world, sigma)
            low, high = world[:, 2] < LIDAR_HEIGHT - .08, world[:, 2] > LIDAR_HEIGHT + .08
            layer_low.add(world[low], sigma[low])
            layer_high.add(world[high], sigma[high])
            band = world[(world[:, 2] > .1) & (world[:, 2] < 1.2) & (sigma < .15)]
            cloud = band[:: max(1, len(band) // 4000)]
            if prev_cloud is not None and len(cloud) > 50 and len(prev_cloud) > 50 and k - prev_k <= 2:
                d, _ = cKDTree(prev_cloud[:, :2]).query(cloud[:, :2])
                chamfer.append(float(np.median(d)))
        # ride-on boxes: B association vs D segmentation
        boxes = yolo[k]
        if boxes:
            car['frames_with_box'] += 1
            cands = [Candidate('ride_on_car', np.array([[b['box'][0], b['box'][1]], [b['box'][0] + b['box'][2], b['box'][1]],
                                                        [b['box'][0] + b['box'][2], b['box'][1] + b['box'][3]],
                                                        [b['box'][0], b['box'][1] + b['box'][3]]], np.int32).reshape(-1, 1, 2),
                               b['confidence']) for b in boxes]
            full_uv, full_in, _ = project(cal, pts, 1.0)
            ids = np.flatnonzero(full_in)
            assoc = associate_candidates(cands, np.rint(full_uv[full_in]).astype(int), pts[full_in, :2], beam_indices=ids)
            b_near = min((float(np.min(np.linalg.norm(np.array(a['scan_xy']), axis=1))) for a in assoc), default=None)
            d_near = None
            if fit.ok:
                anchored_full = np.where(np.isfinite(pm), pm * fit.scale + fit.shift, np.nan)
                seg = [segment_box(anchored_full, b['box'], scale_px) for b in boxes]
                seg = [s for s in seg if len(s) >= 30]
                if seg:
                    sc = cal.to_scan(np.vstack(seg))
                    d_near = float(np.quantile(np.linalg.norm(sc[:, :2], axis=1), .05))
            # Geometry-only upper bound: a 0.99 m ride-on spanning w px is at most f_max*1.0/w away
            # (f_max from the narrowest FOV hypothesis, 46.5 deg -> conservative).
            f_max = 320 / math.tan(math.radians(46.5 / 2))
            bound = max(f_max * 1.0 / max(b['box'][2], 1) for b in boxes) + .3
            row.update(box_distance_bound=bound)
            if b_near is not None:
                car['b_plausible'] += b_near <= bound
            if d_near is not None:
                car['d_plausible'] += d_near <= bound
            car['b_associated'] += b_near is not None
            car['d_segmented'] += d_near is not None
            if b_near is not None and d_near is not None:
                car['both'] += 1
                car['near_diff'].append(d_near - b_near)
            row.update(box=1, b_near=b_near, d_near=d_near)
        rows.append(row)
        if cloud is not None:
            prev_cloud, prev_k = cloud, k
    lidar_occ = grid >= 50
    near_lidar = binary_dilation(lidar_occ, iterations=2)  # within 0.10 m
    ai = layer.occupied()
    observed = grid >= 0
    summary = dict(label=label, model=tag, status='executed', frames=len(rows),
                   fit_ok_rate=float(np.mean([r['fit_ok'] for r in rows])) if rows else 0.,
                   median_anchors=float(np.median([r['anchors'] for r in rows])) if rows else 0.,
                   fail_reasons=json.dumps({r: sum(x['reason'].split(' (')[0] == r for x in rows) for r in {x['reason'].split(' (')[0] for x in rows}}),
                   **stats(raw_err, 'raw_metric_err_m'), **stats(held_err, 'anchored_heldout_err_m'),
                   scale_median=float(np.median([s for _, s in scales])) if scales else np.nan,
                   scale_step_abs_log_p50=float(np.median(np.abs(np.diff(np.log([s for _, s in scales]))))) if len(scales) > 2 else np.nan,
                   **stats(chamfer, 'consecutive_frame_chamfer_m'),
                   ai_cells=int(ai.sum()), ai_cells_near_lidar=int((ai & near_lidar).sum()),
                   ai_cells_lidar_free=int((ai & (grid == 0) & ~near_lidar).sum()),
                   ai_cells_lidar_unknown=int((ai & ~observed & ~near_lidar).sum()),
                   ai_low_cells=int(layer_low.occupied().sum()), ai_high_cells=int(layer_high.occupied().sum()),
                   ai_low_only_cells=int((layer_low.occupied() & ~near_lidar).sum()),
                   lidar_occupied_cells=int(lidar_occ.sum()),
                   car_frames_with_box=car['frames_with_box'], car_b_associated=car['b_associated'],
                   car_d_segmented=car['d_segmented'], car_both=car['both'],
                   car_b_plausible=car['b_plausible'], car_d_plausible=car['d_plausible'],
                   **stats(np.abs(car['near_diff']), 'car_near_face_abs_diff_d_vs_lidar_m'),
                   latency_p50_ms=meta.get('latency_ms', {}).get('p50'), latency_p95_ms=meta.get('latency_ms', {}).get('p95'),
                   gpu_peak_mib=meta.get('gpu_peak_allocated_mib'), rss_mib=meta.get('rss_mib'))
    out_dir.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_dir / f'{Path(directory).name}_{tag}_{label}_layers.npz', lidar=grid, ai=ai,
                        ai_low=layer_low.occupied(), ai_high=layer_high.occupied(), votes=layer.votes,
                        origin=origin, res=res)
    return summary, rows


def render(out_dir, name, grid, ai, low, high, origin, res, poses):
    img = np.full(grid.shape + (3,), 205, np.uint8)
    img[grid == 0] = (255, 255, 255)
    img[grid >= 50] = (0, 0, 0)
    img[ai & (grid < 50)] = (0, 140, 255)
    img[low & (grid < 50)] = (220, 0, 220)
    for x, y in poses[np.isfinite(poses).all(1), :2]:
        i, j = int((x - origin[0]) / res), int((y - origin[1]) / res)
        if 0 <= i < grid.shape[1] and 0 <= j < grid.shape[0]:
            cv2.circle(img, (i, j), 1, (0, 180, 0), -1)
    img = cv2.flip(img, 0)
    cv2.imwrite(str(out_dir / f'{name}.png'), cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out', type=Path)
    p.add_argument('--bags', nargs='+', type=Path, required=True)
    p.add_argument('--fov', type=float, default=56.)
    p.add_argument('--yaw', type=float, default=91.9)
    p.add_argument('--pitch', type=float, default=6.3, help='positive = looking down')
    p.add_argument('--roll', type=float, default=.7)
    p.add_argument('--height-below', type=float, default=.25)
    p.add_argument('--left', type=float, default=.275)
    p.add_argument('--models', nargs='+', default=['moge_vits_fov56', 'moge_vitl_fov56', 'pointdit_l'])
    p.add_argument('--label', default='primary')
    a = p.parse_args()
    R, t = mount_extrinsics(a.yaw, a.pitch, a.roll, 0., a.left, a.height_below)
    cal = Calibration(intrinsics(a.fov, 640, 480), R, t, (640, 480), LIDAR_HEIGHT)
    summaries = []
    a.out.mkdir(parents=True, exist_ok=True)
    for bag in a.bags:
        for tag in a.models:
            s, rows = evaluate(bag, tag, tag.startswith('moge'), cal, a.out / 'layers', a.label)
            s.update(bag=bag.name, fov=a.fov, height_below=a.height_below, pitch=a.pitch, yaw=a.yaw)
            summaries.append(s)
            if rows:
                with (a.out / f'frames_{bag.name}_{tag}_{a.label}.csv').open('w', newline='') as f:
                    w = csv.DictWriter(f, sorted({k for r in rows for k in r}))
                    w.writeheader()
                    w.writerows(rows)
                L = np.load(a.out / 'layers' / f'{bag.name}_{tag}_{a.label}_layers.npz')
                render(a.out, f'map_{bag.name}_{tag}_{a.label}', L['lidar'], L['ai'], L['ai_low'], L['ai_high'],
                       L['origin'], float(L['res']), np.load(bag / 'frames.npz')['pose'])
            print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in s.items()}))
    path = a.out / 'summary.csv'
    keys = sorted({k for s in summaries for k in s})
    old = list(csv.DictReader(path.open())) if path.exists() else []
    old = [r for r in old if r.get('label') != a.label]
    with path.open('w', newline='') as f:
        w = csv.DictWriter(f, sorted(set(keys) | {k for r in old for k in r}))
        w.writeheader()
        w.writerows(old + summaries)
