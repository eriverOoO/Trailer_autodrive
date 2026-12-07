"""Phase 2: build arms A-E from simulated sensors, run the EXISTING bay detector, score vs truth.

Per run directory (runs/phase2/<scenario>_<seed>):
  sensors/  (arms read only this + Cartographer output)    truth.npz (scoring only)

Arm pipelines (all use the project's observe_two_structure_gap + planning_grid unchanged):
  A  Cartographer /map from 0.687 m scans, require_camera=False
  B  A grid + camera evidence: YOLO boxes (field threshold) associated to the 0.687 m scan with
     camera_perception_pkg.parking_objects.associate_candidates; require_camera=True
  C  B + PointDiT: 'unverified' unless official PointDiT output exists
  D  B + MoGe-2: LiDAR-anchored (geometry.anchor_fit) point maps -> multi-frame AI vote layer
     fused at cost 70 only into LiDAR-free/unknown cells; segmentation of YOLO boxes adds evidence
  E  B, but every LiDAR input (Cartographer + association) from the 0.30 m scans
Output: arms/<arm>.npz (grid, origin, target, evidence) for Phase 3, metrics rows for the CSV.
"""
from pathlib import Path
import argparse
import csv
import json
import math
import time

import numpy as np
from scipy.ndimage import binary_dilation

from camera_perception_pkg.parking_objects import Candidate, associate_candidates
from geometry import AILayer, Calibration, anchor_fit, floor_heights, intrinsics, mount_extrinsics, point_sigma, project, sample_map, scan_points, segment_box
from phase2.world import CAR_L, footprint_grid
from real_parking.two_structure_gap import PairConfig, observe_two_structure_gap
from tractor_parking_perception import planning_grid

RIG_LENGTH, RIG_WIDTH = 2.19, .55     # Footprints envelope from the system analysis
CONFIG = PairConfig(slot_width=1.10, min_gap_length=max(2.6, RIG_LENGTH + .36))
GOAL_WIDTH = RIG_WIDTH + .36


def se2(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0, 0, 1.]])


def apply(T, xy):
    return xy @ T[:2, :2].T + T[:2, 2]


def interp_pose(t, ts, poses):
    ok = np.isfinite(poses).all(1)
    ts, poses = ts[ok], poses[ok]
    yaw = np.unwrap(poses[:, 2])
    return np.c_[np.interp(t, ts, poses[:, 0]), np.interp(t, ts, poses[:, 1]), np.interp(t, ts, yaw)]


def calibration(cal, laser_height):
    m = cal['mount']
    below = m['height_below_lidar_m'] + (laser_height - cal['lidar_height_m'])
    R, t = mount_extrinsics(m['yaw_deg'], m['pitch_deg'], m['roll_deg'], m['forward_m'], m['left_m'], below)
    return Calibration(intrinsics(cal['fov_x_deg'], 640, 480), R, t, (640, 480), laser_height)


def laser_to_map(pose, laser_xy, lidar_x):
    base = np.c_[laser_xy[:, 0] + lidar_x, laser_xy[:, 1]]
    return apply(se2(pose), base)


def box_candidate(b):
    x, y, w, h = b['box']
    c = np.array([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], np.int32).reshape(-1, 1, 2)
    return Candidate('ride_on_car', c, b['confidence'])


def build_arm(run, arm, thr, moge_tag='vits', camera_gate=True):
    s = np.load(run / 'sensors/sensors.npz')
    cal = json.loads(str(s['calibration']))
    which = '30' if arm == 'E' else '687'
    carto = np.load(run / f'carto_{which}.npz')
    if 'map' not in carto.files or not carto['pose_ok'].any():
        return dict(status='failed', reason='Cartographer produced no pose/map (no LiDAR returns)'), None
    grid = carto['map'].astype(np.int16)
    origin = np.r_[carto['map_origin'], 0.]
    res = float(carto['map_res'])
    scans = s['scans_e'] if arm == 'E' else s['scans']
    laser_h = cal['e_lidar_height_m'] if arm == 'E' else cal['lidar_height_m']
    calib = calibration(cal, laser_h)
    cam_pose = interp_pose(s['cam_t'], s['scan_t'], carto['pose'])
    yolo = json.loads((run / 'sensors/yolo.json').read_text())
    dets = [[b for b in f if b['confidence'] >= thr] for f in yolo['detections']]
    evidence, timings, fits = [], [], []
    layer = AILayer(origin[:2], grid.shape, res, min_votes=3, min_ratio=.3) if arm == 'D' else None
    points = np.load(run / f'sensors/moge_{moge_tag}/points.npy', mmap_mode='r') if arm == 'D' else None
    scale_px = points.shape[2] / 640 if arm == 'D' else 1.
    for k, t in enumerate(s['cam_t']):
        start = time.perf_counter()
        j = int(np.argmin(abs(s['scan_t'] - t)))
        pts, idx = scan_points(scans[j], s['angles'])
        if arm in 'BDE' and dets[k]:
            uv, inside, _ = project(calib, pts, 1.)
            assoc = associate_candidates([box_candidate(b) for b in dets[k]], np.rint(uv[inside]).astype(int),
                                         pts[inside, :2], beam_indices=idx[inside])
            for a in assoc:
                evidence.append(laser_to_map(cam_pose[k], np.asarray(a['scan_xy']), cal['lidar_x_m']))
        if arm == 'D':
            pm = np.asarray(points[k], np.float32)
            uv, inside, opt = project(calib, pts, scale_px)
            pred = sample_map(pm, uv[inside]) if inside.any() else np.zeros((0, 3))
            fit = anchor_fit(pred, opt[inside], metric_prior=True, seed=k)
            fits.append(fit)
            if fit.ok:
                p80 = float(np.quantile(fit.heldout_err, .8)) if len(fit.heldout_err) else .2
                anchored = np.where(np.isfinite(pm), pm * fit.scale + fit.shift, np.nan)
                sub = anchored[::2, ::2].reshape(-1, 3)
                sub = sub[np.isfinite(sub).all(1) & (sub[:, 2] > .2) & (sub[:, 2] < 4.)]
                laser = calib.to_scan(sub)
                height, _ = floor_heights(laser, laser_h, seed=k)
                xy = laser_to_map(cam_pose[k], laser[:, :2], cal['lidar_x_m'])
                layer.view(xy)
                layer.add(np.c_[xy, height], point_sigma(sub[:, 2], p80), h_lo=.10)
                for b in dets[k]:
                    seg = segment_box(anchored, b['box'], scale_px)
                    if len(seg) >= 30:
                        l2 = calib.to_scan(seg)
                        keep = (l2[:, 2] + laser_h > .06) & (l2[:, 2] + laser_h < 1.4)
                        e = laser_to_map(cam_pose[k], l2[keep, :2], cal['lidar_x_m'])
                        if len(e) >= 3:
                            evidence.append(e[:: max(1, len(e) // 200)])
        timings.append((time.perf_counter() - start) * 1000)
    fused = layer.fuse(grid) if arm == 'D' else grid
    road = carto['pose'][np.flatnonzero(carto['pose_ok'])[0]]
    t0 = time.perf_counter()
    det_grid = planning_grid(fused, res, origin, simulation_clearance=True)
    obs = observe_two_structure_gap(det_grid, road, CONFIG, camera_evidence=evidence,
                                    require_camera=camera_gate and arm != 'A', minimum_goal_width=GOAL_WIDTH)
    detect_ms = (time.perf_counter() - t0) * 1000
    final = carto['pose'][np.flatnonzero(carto['pose_ok'])[-1]]
    info = dict(status='executed', grid=fused, lidar_grid=grid, ai=layer.occupied() if layer else None,
                origin=origin, res=res, obs=obs, evidence=evidence, final_pose=final, carto=carto, cam_pose=cam_pose,
                fusion_ms=float(np.mean(timings)), detect_ms=detect_ms,
                anchor_ok_rate=float(np.mean([f.ok for f in fits])) if fits else None,
                anchor_heldout_p50=float(np.median(np.concatenate([f.heldout_err for f in fits if f.ok]))) if any(f.ok for f in fits) else None,
                yolo_frames=sum(bool(d) for d in dets), frames=len(dets))
    return info, obs


def ate_rpe(carto, truth):
    ok = carto['pose_ok']
    est, gt = carto['pose'][ok], truth['scan_pose'][ok]
    # Least-squares SE(2) alignment (standard ATE)
    a, b = est[:, :2] - est[:, :2].mean(0), gt[:, :2] - gt[:, :2].mean(0)
    th = math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    aligned = a @ R.T + gt[:, :2].mean(0)
    ate = float(np.sqrt(np.mean(np.sum((aligned - gt[:, :2]) ** 2, 1))))
    # RPE over 1 m of travelled distance
    dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(gt[:, :2], axis=0), axis=1))]
    errs, yerr = [], []
    for i in range(len(gt)):
        j = np.searchsorted(dist, dist[i] + 1.0)
        if j >= len(gt):
            break
        de = np.linalg.inv(se2(est[i])) @ se2(est[j])
        dg = np.linalg.inv(se2(gt[i])) @ se2(gt[j])
        e = np.linalg.inv(dg) @ de
        errs.append(np.linalg.norm(e[:2, 2]))
        yerr.append(abs(math.atan2(e[1, 0], e[0, 0])))
    return ate, float(np.sqrt(np.mean(np.square(errs)))) if errs else None, float(np.degrees(np.sqrt(np.mean(np.square(yerr))))) if yerr else None


def score(run, arm, info, obs):
    truth = np.load(run / 'truth.npz')
    boxes = json.loads(str(truth['boxes']))
    bay = json.loads(str(truth['bay']))
    meta = json.loads(str(truth['meta']))
    carto = info['carto']
    ok = np.flatnonzero(carto['pose_ok'])
    # map <- world from the END of the survey: the frame the rig will park in.
    T = se2(info['final_pose']) @ np.linalg.inv(se2(truth['scan_pose'][ok[-1]]))
    Tinv = np.linalg.inv(T)
    grid, res, origin = info['grid'], info['res'], info['origin']
    occ = grid >= 50
    yy, xx = np.indices(grid.shape)
    cells_w = apply(Tinv, np.c_[origin[0] + (xx.ravel() + .5) * res, origin[1] + (yy.ravel() + .5) * res]).reshape(*grid.shape, 2)
    X, Y = cells_w[..., 0], cells_w[..., 1]
    from phase2.world import World, Part, build
    world = build(meta_name(run), int(run.name.rsplit('_', 1)[1]))
    groups = {}
    for p in world.parts:
        if not p.obstacle:
            continue
        key = p.name.replace('_seat', '').replace('pedestal', 'rideon')
        groups.setdefault(key, []).append(p)
    roi = (X > meta['x1'] - 1.5) & (X < meta['x2'] + CAR_L + 1.5) & (Y > .3) & (Y < bay['y0'] + 1.45)
    gt_any = np.zeros(grid.shape, bool)
    per = {}
    for key, parts in groups.items():
        from shapely import contains_xy
        from shapely.geometry import MultiPoint
        mask = np.zeros(grid.shape, bool)
        for p in parts:
            v = p.mesh.vertices[p.mesh.vertices[:, 2] <= 1.2]
            if len(v) >= 3:
                hull = MultiPoint(v[:, :2]).convex_hull.buffer(res / 2)
                mask |= contains_xy(hull, X, Y)
        gt_any |= mask
        if key.startswith(('back_wall', 'right_wall', 'far_wall', 'end_wall', 'pillar0', 'pillar1', 'pillar2', 'pilaster', 'planter')):
            continue
        near = binary_dilation(mask, iterations=2)
        hit = occ & near
        per[key] = dict(found=int(hit.sum()) >= 3)
        if per[key]['found']:
            hx, hy = X[hit], Y[hit]
            gx, gy = X[mask], Y[mask]
            per[key]['err'] = [hx.min() - gx.min(), hx.max() - gx.max(), hy.min() - gy.min()]
    tol = binary_dilation(gt_any, iterations=3)
    fp = occ & roi & ~tol
    neg = roi & ~tol
    found = [v['found'] for v in per.values()]
    errs = np.array([v['err'] for v in per.values() if 'err' in v])
    gt_roi = gt_any & roi
    row = dict(objects=len(per), objects_found=int(sum(found)), detection_rate=float(np.mean(found)) if found else None,
               false_cells=int(fp.sum()), false_cell_rate=float(fp.sum() / max(neg.sum(), 1)),
               position_rmse_m=float(np.sqrt(np.mean(errs ** 2))) if len(errs) else None,
               map_precision=float((occ & roi & tol).sum() / max((occ & roi).sum(), 1)),
               map_recall=float((binary_dilation(occ, iterations=2) & gt_roi).sum() / max(gt_roi.sum(), 1)),
               gt_gap_m=bay['x1'] - bay['x0'])
    ate, rpe, rpe_yaw = ate_rpe(carto, truth)
    row.update(ate_m=ate, rpe_1m_m=rpe, rpe_1m_yaw_deg=rpe_yaw)
    target = obs.target
    row.update(bay_found=target is not None, reason=obs.reason, camera_confirmed=bool(obs.camera_confirmed))
    if target is not None:
        c = apply(Tinv, np.asarray(target.center)[None])[0]
        gx = (bay['x0'] + bay['x1']) / 2
        row.update(bay_length_err_m=float(target.length - (bay['x1'] - bay['x0'])),
                   bay_center_err_m=float(abs(c[0] - gx)),
                   bay_depth_err_m=float(obs.rear_depth_m - 1.60) if obs.rear_depth_m is not None and meta_name(run) != 'cones' else None,
                   bay_correct=bool(abs(target.length - (bay['x1'] - bay['x0'])) < .30 and abs(c[0] - gx) < .30))
    gx0, gx1, gy0, gy1 = bay['x0'], bay['x1'], bay['y0'], bay['y0'] + 1.10
    bay_poly = apply(T, np.array([[gx0, gy0], [gx1, gy0], [gx1, gy1], [gx0, gy1]]))
    return row, dict(gt_occ=gt_any, gt_bay=bay_poly, T_map_world=T)


def meta_name(run):
    return run.name.rsplit('_', 1)[0]


def main(runs, out, thr, arms, moge_tag, camera_gate=True):
    mode = 'field' if camera_gate else 'geometry'
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for run in runs:
        for arm in arms:
            key = dict(scenario=meta_name(run), seed=int(run.name.rsplit('_', 1)[1]), arm=arm, mode=mode, yolo_thr=thr,
                       moge=moge_tag if arm == 'D' else '')
            if arm == 'C':
                meta = run / 'sensors/pointdit_l/meta.json'
                m = json.loads(meta.read_text()) if meta.exists() else {}
                rows.append(dict(**key, status='unverified', reason=m.get(
                    'reason', 'official PointDiT not runnable: gated DINOv3 weights missing (phase1/pointdit_infer.py)')))
                continue
            info, obs = build_arm(run, arm, thr, moge_tag, camera_gate)
            if info['status'] != 'executed':
                rows.append(dict(**key, status=info['status'], reason=info['reason'], bay_found=False))
                continue
            metrics, gt = score(run, arm, info, obs)
            row = dict(**key, status='executed', **metrics,
                       fusion_ms=info['fusion_ms'], detect_ms=info['detect_ms'], anchor_ok_rate=info['anchor_ok_rate'],
                       anchor_heldout_p50=info['anchor_heldout_p50'], yolo_frames=info['yolo_frames'], frames=info['frames'],
                       evidence_sets=len(info['evidence']), ai_cells=int(info['ai'].sum()) if info['ai'] is not None else 0)
            rows.append(row)
            t = obs.target
            tag = f'{arm}_{moge_tag}' if arm == 'D' else arm
            np.savez_compressed(run / f'arm_{tag}_{mode}_thr{thr}.npz', grid=info['grid'], lidar_grid=info['lidar_grid'],
                                ai=info['ai'] if info['ai'] is not None else np.zeros(0), origin=info['origin'], res=info['res'],
                                final_pose=info['final_pose'],
                                target=np.r_[t.center, t.heading, t.length, t.width, float(t.depth_observed)] if t else np.zeros(0),
                                evidence=np.array(json.dumps([e.tolist() for e in info['evidence']])), **gt)
            print(run.name, tag, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()
                                  if k in ('bay_found', 'bay_correct', 'bay_length_err_m', 'detection_rate', 'false_cell_rate',
                                           'ate_m', 'reason', 'anchor_ok_rate')}, flush=True)
    path = out / f'phase2_{mode}_thr{thr}_{moge_tag}.csv'
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with path.open('w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out', type=Path)
    p.add_argument('--runs', nargs='+', type=Path, required=True)
    p.add_argument('--thr', type=float, default=.65, help='YOLO confidence (field GUI uses 0.65)')
    p.add_argument('--arms', default='ABCDE')
    p.add_argument('--moge', default='vits')
    p.add_argument('--no-camera-gate', action='store_true',
                   help='detector-decoupled ablation: require_camera=False for every arm (geometry only)')
    a = p.parse_args()
    main(a.runs, a.out, a.thr, a.arms, a.moge, not a.no_camera_gate)
