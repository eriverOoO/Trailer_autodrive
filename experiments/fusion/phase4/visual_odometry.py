"""Phase 4: can monocular geometry (MoGe-2 point maps) contribute to LOCALISATION directly?

Kept separate from the obstacle-map experiments (Phases 1-3). The question here is whether the
learned geometry carries usable ego-motion information, especially where 2D scan matching
degenerates (long uniform walls, open lobby, cones below the scan plane).

Method (no learning, no truth in the estimator):
  * Each camera frame's RAW metric MoGe point map (LiDAR anchoring is impossible exactly where it
    would matter - no returns) -> body frame via the camera calibration -> keep points 0.05-1.5 m
    above the floor and within 5 m -> 2D pseudo-scan.
  * Consecutive pseudo-scans registered with trimmed point-to-point 2D ICP (70 % trimming),
    identity initialisation.
  * Reference increments: truth (simulation) or Cartographer (real data).
Metrics: per-step translation/rotation error, RPE over 1 m of travel, and the same for
Cartographer increments sampled at the camera stamps.
"""
from pathlib import Path
import argparse
import csv
import json
import math

import numpy as np
from scipy.spatial import cKDTree

from geometry import intrinsics, mount_extrinsics


def se2(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0, 0, 1.]])


def rel(a, b):
    return np.linalg.inv(se2(a)) @ se2(b)


def icp(src, dst, iters=40, trim=.7):
    """Returns 3x3 T with dst ~= T * src, and the trimmed RMS residual."""
    T = np.eye(3)
    tree = cKDTree(dst)
    err = np.inf
    for _ in range(iters):
        p = src @ T[:2, :2].T + T[:2, 2]
        d, j = tree.query(p)
        keep = d <= np.quantile(d, trim)
        a, b = p[keep], dst[j[keep]]
        ma, mb = a.mean(0), b.mean(0)
        H = (a - ma).T @ (b - mb)
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[1] *= -1
            R = Vt.T @ U.T
        step = np.eye(3)
        step[:2, :2], step[:2, 2] = R, mb - R @ ma
        T = step @ T
        new = float(np.sqrt(np.mean(d[keep] ** 2)))
        if abs(err - new) < 1e-5:
            break
        err = new
    return T, err


def pseudo_scan(points, R, t, laser_h, lidar_x, step=3, rmax=5.):
    p = points[::step, ::step].reshape(-1, 3).astype(float)
    p = p[np.isfinite(p).all(1) & (p[:, 2] > .2)]
    laser = (p - t) @ R
    h = laser[:, 2] + laser_h
    keep = (h > .05) & (h < 1.5) & (np.hypot(laser[:, 0], laser[:, 1]) < rmax)
    xy = np.c_[laser[keep, 0] + lidar_x, laser[keep, 1]]
    if len(xy) > 4000:
        xy = xy[np.random.default_rng(0).choice(len(xy), 4000, replace=False)]
    return xy


def rpe(est_steps, ref_steps, dist, span=1.0):
    """Compose increments; compare relative motion over `span` metres of reference travel."""
    def chain(steps):
        T = [np.eye(3)]
        for s in steps:
            T.append(T[-1] @ s)
        return T
    E, G = chain(est_steps), chain(ref_steps)
    cum = np.r_[0, np.cumsum(dist)]
    te, re = [], []
    for i in range(len(G)):
        j = np.searchsorted(cum, cum[i] + span)
        if j >= len(G):
            break
        e = np.linalg.inv(np.linalg.inv(G[i]) @ G[j]) @ (np.linalg.inv(E[i]) @ E[j])
        te.append(np.linalg.norm(e[:2, 2]))
        re.append(abs(math.degrees(math.atan2(e[1, 0], e[0, 0]))))
    return (float(np.sqrt(np.mean(np.square(te)))) if te else None,
            float(np.sqrt(np.mean(np.square(re)))) if re else None, len(te))


def evaluate_sim(run, tag):
    s = np.load(run / 'sensors/sensors.npz')
    cal = json.loads(str(s['calibration']))
    m = cal['mount']
    R, t = mount_extrinsics(m['yaw_deg'], m['pitch_deg'], m['roll_deg'], m['forward_m'], m['left_m'], m['height_below_lidar_m'])
    pts = np.load(run / f'sensors/moge_{tag}/points.npy', mmap_mode='r')
    truth = np.load(run / 'truth.npz')
    gt = truth['cam_pose']
    scans = [pseudo_scan(np.asarray(pts[k], np.float32), R, t, cal['lidar_height_m'], cal['lidar_x_m']) for k in range(len(gt))]
    est, ref, dist, resid, fails = [], [], [], [], 0
    for k in range(len(gt) - 1):
        g = rel(gt[k], gt[k + 1])
        ref.append(g)
        dist.append(np.linalg.norm(g[:2, 2]))
        if len(scans[k]) < 50 or len(scans[k + 1]) < 50:
            est.append(np.eye(3))  # no geometry -> no motion information (dead-reckon zero)
            fails += 1
            continue
        # camera k+1 points mapped into frame k: X_k = T_k,k+1 X_{k+1}
        T, r = icp(scans[k + 1], scans[k])
        est.append(T)
        resid.append(r)
    out = dict(source=f'MoGe-{tag} ICP', steps=len(est), no_geometry_steps=fails)
    out['rpe_1m_m'], out['rpe_1m_deg'], out['rpe_n'] = rpe(est, ref, dist)
    step_err = [np.linalg.norm((np.linalg.inv(g) @ e)[:2, 2]) for e, g in zip(est, ref)]
    out['step_trans_err_p50_m'] = float(np.median(step_err))
    out['scale_ratio_p50'] = float(np.median([np.linalg.norm(e[:2, 2]) / max(np.linalg.norm(g[:2, 2]), 1e-6) for e, g in zip(est, ref)]))
    rows = [out]
    for which in ('687', '30'):
        c = np.load(run / f'carto_{which}.npz')
        if not c['pose_ok'].any():
            rows.append(dict(source=f'Cartographer {which}', steps=0, no_geometry_steps=len(gt) - 1, rpe_1m_m=None,
                             rpe_1m_deg=None, note='no LiDAR returns -> no pose'))
            continue
        ok = c['pose_ok']
        ts, P = s['scan_t'][ok], c['pose'][ok]
        yaw = np.unwrap(P[:, 2])
        cp = np.c_[np.interp(s['cam_t'], ts, P[:, 0]), np.interp(s['cam_t'], ts, P[:, 1]), np.interp(s['cam_t'], ts, yaw)]
        ce = [rel(cp[k], cp[k + 1]) for k in range(len(cp) - 1)]
        r = dict(source=f'Cartographer {which}', steps=len(ce), no_geometry_steps=0)
        r['rpe_1m_m'], r['rpe_1m_deg'], r['rpe_n'] = rpe(ce, ref, dist)
        r['step_trans_err_p50_m'] = float(np.median([np.linalg.norm((np.linalg.inv(g) @ e)[:2, 2]) for e, g in zip(ce, ref)]))
        r['scale_ratio_p50'] = float(np.median([np.linalg.norm(e[:2, 2]) / max(np.linalg.norm(g[:2, 2]), 1e-6) for e, g in zip(ce, ref)]))
        rows.append(r)
    return rows


def evaluate_real(bag, tag, fov, below):
    """Real data: Cartographer is the reference (no truth); report agreement only."""
    d = np.load(bag / 'frames.npz')
    R, t = mount_extrinsics(91.9, 6.3, .7, 0., .275, below)
    pts = np.load(bag / f'moge_{tag}/points.npy', mmap_mode='r')
    P = d['pose']
    ok = d['pose_ok']
    scans = [pseudo_scan(np.asarray(pts[k], np.float32), R, t, .687, -.4) for k in range(len(P))]
    est, ref, dist = [], [], []
    for k in range(len(P) - 1):
        if not (ok[k] and ok[k + 1]):
            continue
        # Cartographer poses are of the laser frame; express as body by the fixed -0.4 m offset
        g = rel(P[k], P[k + 1])
        ref.append(g)
        dist.append(np.linalg.norm(g[:2, 2]))
        if len(scans[k]) < 50 or len(scans[k + 1]) < 50:
            est.append(np.eye(3))
            continue
        est.append(icp(scans[k + 1], scans[k])[0])
    r = dict(source=f'MoGe-{tag} ICP vs Cartographer (real {bag.name})', steps=len(est))
    r['rpe_1m_m'], r['rpe_1m_deg'], r['rpe_n'] = rpe(est, ref, dist)
    r['scale_ratio_p50'] = float(np.median([np.linalg.norm(e[:2, 2]) / max(np.linalg.norm(g[:2, 2]), 1e-6)
                                            for e, g in zip(est, ref) if np.linalg.norm(g[:2, 2]) > .02]))
    return r


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out', type=Path)
    p.add_argument('--runs', nargs='*', type=Path, default=[])
    p.add_argument('--real', nargs='*', type=Path, default=[])
    a = p.parse_args()
    rows = []
    for run in a.runs:
        for tag in ('vits', 'vitl'):
            for r in evaluate_sim(run, tag):
                if r['source'].startswith('Cartographer') and tag == 'vitl':
                    continue
                rows.append(dict(scenario=run.name.rsplit('_', 1)[0], seed=run.name.rsplit('_', 1)[1], **r))
                print(rows[-1], flush=True)
    for bag in a.real:
        for tag in ('vits_fov56', 'vitl_fov56'):
            rows.append(dict(scenario='real', seed=bag.name, **evaluate_real(bag, tag, 56, .15)))
            print(rows[-1], flush=True)
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with a.out.open('w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
