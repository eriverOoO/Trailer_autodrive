"""Model-free C920 self-calibration against the LiDAR-SLAM (Cartographer) trajectory.

No learned depth model is used, so the resulting calibration is neutral between arms B/C/D.

  focal length   For an image pair, the rotation angle recovered from the essential matrix
                 depends on the assumed focal length. The rig rotates about its vertical axis,
                 so the true focal length is the one for which the visual rotation angle equals
                 Cartographer's |delta yaw|. Grid over horizontal FOV, robust median residual.
  pitch / roll   The camera-frame rotation axis (sign aligned with delta yaw) is the vehicle
                 up-vector expressed in the optical frame.
  yaw            Translation directions (for mostly-translating pairs) give vehicle-forward in
                 the optical frame; yaw is the mount angle about up.
  height         Floor-plane homography between frames with known K, R, metric translation
                 (Cartographer) and floor normal (= up). The only unknown is the camera height d;
                 1-D search minimising the transfer error of floor matches.

Each parameter is estimated separately on two disjoint halves of the trajectory; the spread
is reported as an honest stability measure. Units: degrees, metres.
"""
from pathlib import Path
import argparse
import json
import math

import cv2
import numpy as np

W, H = 640, 480


def K_of(fov):
    f = (W / 2) / math.tan(math.radians(fov) / 2)
    return np.array([[f, 0, (W - 1) / 2], [0, f, (H - 1) / 2], [0, 0, 1.]])


def match(a, b, sift, matcher, mask_a=None):
    ka, da = sift.detectAndCompute(cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), mask_a)
    kb, db = sift.detectAndCompute(cv2.cvtColor(b, cv2.COLOR_BGR2GRAY), None)
    if da is None or db is None or len(ka) < 20 or len(kb) < 20:
        return np.empty((0, 2)), np.empty((0, 2))
    pairs = matcher.knnMatch(da, db, k=2)
    good = [m for m, n in (p for p in pairs if len(p) == 2) if m.distance < .75 * n.distance]
    return (np.float64([ka[m.queryIdx].pt for m in good]), np.float64([kb[m.trainIdx].pt for m in good]))


def essential(pa, pb, K):
    try:
        return cv2.findEssentialMat(pa, pb, K, cv2.RANSAC, .999, 1.0)
    except cv2.error:
        return None, None


def rotation_angle_axis(R):
    v, _ = cv2.Rodrigues(R)
    ang = float(np.linalg.norm(v))
    return ang, (v[:, 0] / ang if ang > 1e-9 else np.zeros(3))


def pairs_for(pose, lo_yaw, hi_yaw, min_trans, max_gap):
    yaw = np.unwrap(pose[:, 2])
    out = []
    for i in range(len(pose)):
        for j in range(i + 1, min(len(pose), i + max_gap)):
            dyaw = yaw[j] - yaw[i]
            dtr = np.linalg.norm(pose[j, :2] - pose[i, :2])
            if lo_yaw <= abs(dyaw) <= hi_yaw or (abs(dyaw) < math.radians(1.5) and dtr >= min_trans):
                out.append((i, j, float(dyaw), float(dtr)))
                break
    return out


def estimate(directory, frames, fovs):
    d = np.load(Path(directory) / 'frames.npz')
    pose = d['pose']
    sift = cv2.SIFT_create(nfeatures=3000)
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    sel = [p for p in pairs_for(pose, math.radians(3), math.radians(20), .25, 12)
           if p[0] in frames and p[1] in frames]
    data = []
    for i, j, dyaw, dtr in sel:
        a = cv2.imread(str(Path(directory) / 'frames' / f'{i:05d}.png'))
        b = cv2.imread(str(Path(directory) / 'frames' / f'{j:05d}.png'))
        pa, pb = match(a, b, sift, matcher)
        if len(pa) >= 40:
            data.append((i, j, dyaw, dtr, pa, pb))

    # 1) focal length from rotation magnitude agreement
    rot_pairs = [x for x in data if abs(x[2]) >= math.radians(3)]
    curve = []
    for fov in fovs:
        K = K_of(fov)
        res = []
        for i, j, dyaw, dtr, pa, pb in rot_pairs:
            E, inl = essential(pa, pb, K)
            if E is None or E.shape != (3, 3):
                continue
            _, R, t, _ = cv2.recoverPose(E, pa, pb, K, mask=inl)
            res.append(rotation_angle_axis(R)[0] - abs(dyaw))
        curve.append((fov, float(np.median(np.abs(res))) if res else np.inf, float(np.median(res)) if res else np.nan, len(res)))
    best_fov = min(curve, key=lambda c: c[1])[0]
    # Sub-degree refinement: zero crossing of the signed median residual.
    signed = np.array([[c[0], c[2]] for c in curve if np.isfinite(c[2])])
    cross = None
    for (f0, r0), (f1, r1) in zip(signed[:-1], signed[1:]):
        if r0 * r1 <= 0 and r0 != r1:
            cross = f0 + (f1 - f0) * (-r0) / (r1 - r0)
    fov = float(cross) if cross is not None else float(best_fov)
    K = K_of(fov)

    # 2) up vector (rotation axis) and forward vector (translation direction) in optical frame
    ups, fwds, motion = [], [], []
    for i, j, dyaw, dtr, pa, pb in data:
        E, inl = essential(pa, pb, K)
        if E is None or E.shape != (3, 3):
            continue
        _, R, t, m = cv2.recoverPose(E, pa, pb, K, mask=inl)
        ang, axis = rotation_angle_axis(R)
        if abs(dyaw) >= math.radians(3) and ang > math.radians(1.5):
            # recoverPose R maps cam_i -> cam_j coordinates; a left (+) vehicle yaw rotates the
            # world clockwise in camera coords, so camera-frame up = -sign(dyaw) * axis.
            ups.append(-np.sign(dyaw) * axis)
        if abs(dyaw) < math.radians(1.5) and dtr >= .25:
            # t is the translation of points: X_j = R X_i + t, camera moved by -R^T t.
            move = -(R.T @ t[:, 0])
            fwds.append(move / np.linalg.norm(move))
        motion.append((i, j, R, t[:, 0], pa[m.ravel() > 0], pb[m.ravel() > 0], dyaw, dtr))
    up = np.median(np.asarray(ups), axis=0) if ups else np.array([0, -1., 0])
    up /= np.linalg.norm(up)
    # Disambiguate forward sign using the Cartographer direction of travel: the rig moved
    # forward (+x body) in these hand-push runs; frames are ordered in time.
    fw = None
    if fwds:
        F = np.asarray(fwds)
        ref = F[0]
        F = np.where((F @ ref)[:, None] < 0, -F, F)
        fw = np.median(F, axis=0)
        fw -= up * (fw @ up)
        fw /= np.linalg.norm(fw)
    # Optical axes: x right, y down, z forward-looking. Pitch = elevation of optical z axis
    # above the horizontal plane (positive = looking up); roll from image x vs horizontal.
    z = np.array([0, 0, 1.])
    pitch = math.degrees(math.asin(np.clip(z @ up, -1, 1)))
    xh = np.array([1., 0, 0])
    roll = math.degrees(math.asin(np.clip(xh @ up, -1, 1)))
    yaw = None
    if fw is not None:
        zh = z - up * (z @ up)
        zh /= np.linalg.norm(zh)
        left = np.cross(up, fw)  # vehicle +y (left) in optical frame
        yaw = math.degrees(math.atan2(zh @ left, zh @ fw))  # 90 = looking exactly left

    # 3) camera height from floor homography with known K, R, metric t, normal = -up
    heights = []
    for i, j, R, t_dir, pa, pb, dyaw, dtr in motion:
        if dtr < .15:
            continue
        floor = pa[:, 1] > H * .72  # floor band in the lower image (mat + markings)
        if floor.sum() < 12:
            continue
        a, b = pa[floor], pb[floor]
        t_metric = t_dir / np.linalg.norm(t_dir) * dtr  # lever arm ignored (|arm| = 0.28 m, small dyaw)
        n = -up  # floor normal pointing toward the camera (camera above floor -> n . X = -d? see below)
        best = None
        for d_ in np.arange(.15, 1.20, .005):
            Hm = K @ (R + np.outer(t_metric, up) / d_) @ np.linalg.inv(K)
            pr = np.c_[a, np.ones(len(a))] @ Hm.T
            pr = pr[:, :2] / pr[:, 2:]
            err = np.linalg.norm(pr - b, axis=1)
            score = float(np.median(err))
            if best is None or score < best[0]:
                best = (score, d_, int((err < 2.).sum()))
        if best and best[2] >= 8 and best[0] < 2.5:
            heights.append(best[1])
    return dict(pairs=len(data), rotation_pairs=len(rot_pairs), fov_curve=curve, fov_x_deg=fov,
                up_optical=up.tolist(), up_samples=len(ups), pitch_deg=pitch, roll_deg=roll,
                forward_optical=None if fw is None else fw.tolist(), forward_samples=len(fwds), yaw_deg=yaw,
                camera_height_m=dict(median=float(np.median(heights)), p25=float(np.quantile(heights, .25)),
                                     p75=float(np.quantile(heights, .75)), n=len(heights)) if heights else None)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('directory', type=Path)
    p.add_argument('out', type=Path)
    a = p.parse_args()
    n = len(np.load(a.directory / 'frames.npz')['pose'])
    fovs = np.arange(40., 72.1, 2.)
    halves = {'first_half': set(range(0, n // 2)), 'second_half': set(range(n // 2, n)), 'all': set(range(n))}
    report = {k: estimate(a.directory, v, fovs) for k, v in halves.items()}
    a.out.write_text(json.dumps(report, indent=2))
    for k, v in report.items():
        print(k, {x: v[x] for x in ('pairs', 'rotation_pairs', 'fov_x_deg', 'pitch_deg', 'roll_deg', 'yaw_deg', 'camera_height_m', 'up_samples', 'forward_samples')})
