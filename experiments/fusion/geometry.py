"""Shared camera-geometry fusion utilities for arms B/C/D (real data and simulation).

Design rules (from the experiment brief):
  * Learned point maps never get LiDAR-level trust. They are scaled/shifted against LiDAR
    returns of the same frame, rejected when held-out agreement is poor, given a depth-
    dependent uncertainty, voted over several frames, and written to a SEPARATE layer.
  * The AI layer can only add 'possible obstacle' cost. It never clears a LiDAR hit and never
    marks unknown space free.
Units: metres, radians. Frames: 'scan' = G6 laser frame (x fwd, y left, z up),
'optical' = camera (x right, y down, z forward).
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np


# --------------------------------------------------------------------------- projection
@dataclass
class Calibration:
    K: np.ndarray            # 3x3 intrinsics at the FULL image resolution
    R: np.ndarray            # scan -> optical rotation
    t: np.ndarray            # scan -> optical translation
    size: tuple              # (W, H) full resolution
    lidar_height: float      # LiDAR height above floor (m)

    @property
    def R_inv(self):
        return self.R.T

    def to_scan(self, optical_pts):
        return (optical_pts - self.t) @ self.R

    def to_optical(self, scan_pts):
        return scan_pts @ self.R.T + self.t


def mount_extrinsics(yaw_deg, pitch_deg, roll_deg, forward_m, left_m, height_below_lidar_m):
    """Same convention as camera_perception_pkg.parking_objects.left_mount_transform, with a
    sign-explicit pitch (positive = optical axis tilted DOWN)."""
    def rz(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])

    def ry(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    def rx(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

    body_to_scan = rz(math.radians(yaw_deg)) @ ry(math.radians(pitch_deg)) @ rx(math.radians(roll_deg))
    body_to_optical = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
    R = body_to_optical @ body_to_scan.T
    centre = np.array([forward_m, left_m, -height_below_lidar_m])
    return R, -R @ centre


def intrinsics(fov_x_deg, w, h):
    f = (w / 2) / math.tan(math.radians(fov_x_deg) / 2)
    return np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.]])


def scan_points(ranges, angles, rmin=.15, rmax=12.):
    ok = np.isfinite(ranges) & (ranges > rmin) & (ranges < rmax)
    idx = np.flatnonzero(ok)
    r, a = ranges[ok], angles[ok]
    return np.c_[r * np.cos(a), r * np.sin(a), np.zeros(len(r))], idx


def project(cal, scan_pts, scale=1.0):
    """Project scan-frame points; returns pixel coords at (full res * scale), mask, optical pts."""
    c = cal.to_optical(scan_pts)
    front = c[:, 2] > .2
    uv = np.full((len(c), 2), -1.)
    uv[front] = (c[front] @ cal.K.T)[:, :2] / c[front, 2:3]
    uv *= scale
    w, h = cal.size[0] * scale, cal.size[1] * scale
    inside = front & (uv[:, 0] >= 0) & (uv[:, 0] < w - .5) & (uv[:, 1] >= 0) & (uv[:, 1] < h - .5)
    return uv, inside, c


# ------------------------------------------------------------------- LiDAR anchoring
@dataclass
class AnchorFit:
    ok: bool
    reason: str
    scale: float = 1.0
    shift: np.ndarray = field(default_factory=lambda: np.zeros(3))
    n_anchor: int = 0
    n_inlier: int = 0
    heldout_err: np.ndarray = field(default_factory=lambda: np.zeros(0))
    raw_heldout_err: np.ndarray = field(default_factory=lambda: np.zeros(0))


def _similarity(x, y):
    xc, yc = x - x.mean(0), y - y.mean(0)
    den = float(np.square(xc).sum())
    if den < 1e-9:
        return None
    s = float((xc * yc).sum() / den)
    return s, y.mean(0) - s * x.mean(0)


def anchor_fit(pred, lidar, *, metric_prior=False, min_anchor=8, inlier_abs=.10, inlier_rel=.05,
               shift_span=1.5, min_inlier_frac=.4, heldout_abs=.25, heldout_rel=.06, seed=0):
    """Fit lidar ~= s * pred (+ t) on 3/4 of the returns; score the other 1/4.

    pred, lidar: (N,3) optical-frame points at the same pixels.
    Scale-only by default: a 2D scan gives anchors on one plane, usually within a narrow depth
    band, where a 3D shift is not observable. The shift is added only when the anchors span at
    least `shift_span` metres of depth. Inlier band and held-out acceptance are depth-relative.
    Rejects (ok=False) with an explicit reason. For metric models (MoGe) the raw (s=1, t=0)
    held-out error is reported too.
    """
    good = np.isfinite(pred).all(1) & np.isfinite(lidar).all(1) & (pred[:, 2] > 0)
    pred, lidar = pred[good].astype(float), lidar[good].astype(float)
    n = len(pred)
    fit = AnchorFit(False, '', n_anchor=n)
    hold = (np.arange(n) % 4) == 3
    if metric_prior and hold.any():
        fit.raw_heldout_err = np.linalg.norm(pred[hold] - lidar[hold], axis=1)
    if n < min_anchor:
        fit.reason = f'too few LiDAR anchors in view ({n}<{min_anchor})'
        return fit
    a, b = pred[~hold], lidar[~hold]
    band = np.maximum(inlier_abs, inlier_rel * b[:, 2])
    ratios = np.linalg.norm(b, axis=1) / np.linalg.norm(a, axis=1)
    best = None
    for s in ratios:  # exhaustive 1-point hypotheses for the scale
        inl = np.linalg.norm(a * s - b, axis=1) < band
        key = int(inl.sum())
        if best is None or key > best[0]:
            best = key, inl
    inl = best[1]
    if inl.sum() < max(5, min_inlier_frac * len(a)):
        fit.reason = f'no consistent scale (inliers {inl.sum()}/{len(a)})'
        return fit
    use_shift = np.ptp(b[inl, 2]) >= shift_span and inl.sum() >= 12
    if use_shift:
        m = _similarity(a[inl], b[inl])
        if m is None or m[0] <= 0:
            use_shift = False
    if not use_shift:
        x, y = a[inl], b[inl]
        m = float((x * y).sum() / (x * x).sum()), np.zeros(3)
    fit.scale, fit.shift, fit.n_inlier = m[0], m[1], int(inl.sum())
    fit.heldout_err = np.linalg.norm(pred[hold] * fit.scale + fit.shift - lidar[hold], axis=1)
    limit = max(heldout_abs, heldout_rel * float(np.median(lidar[:, 2])))
    if len(fit.heldout_err) and np.quantile(fit.heldout_err, .8) > limit:
        fit.reason = 'held-out agreement too poor'
        return fit
    fit.ok, fit.reason = True, 'ok' if not use_shift else 'ok (scale+shift)'
    return fit


def sample_map(points, uv):
    """Nearest-pixel sample of an (h,w,3) map at uv (already scaled to that map)."""
    u = np.clip(np.rint(uv[:, 0]).astype(int), 0, points.shape[1] - 1)
    v = np.clip(np.rint(uv[:, 1]).astype(int), 0, points.shape[0] - 1)
    return points[v, u].astype(float)


# ----------------------------------------------------------------- uncertainty + layer
def point_sigma(depth, heldout_p80, k_rel=.04):
    """Per-point 1-sigma (m): monocular error grows ~ with depth^2 / baseline-free prior.
    k_rel*depth^2 floor plus the frame's held-out anchor residual."""
    return np.sqrt((k_rel * depth ** 2) ** 2 + heldout_p80 ** 2)


def segment_box(points_opt, box, scale, depth_gap=.35):
    """Foreground of a YOLO box: points inside the box, nearest depth mode only.

    points_opt: (h,w,3) optical points (already anchored); box: (x,y,w,h) at full res.
    Returns (M,3) points of the nearest connected depth layer (the vehicle surface) or empty.
    """
    x, y, w, h = (np.array(box, float) * scale).astype(int)
    patch = points_opt[max(y, 0):y + h, max(x, 0):x + w].reshape(-1, 3).astype(float)
    patch = patch[np.isfinite(patch).all(1) & (patch[:, 2] > .1)]
    if len(patch) < 30:
        return np.zeros((0, 3))
    z = np.sort(patch[:, 2])
    gaps = np.flatnonzero(np.diff(z) > depth_gap)
    # nearest layer that holds at least 15% of the box pixels (ignores speckle in front)
    start = 0
    for g in list(gaps) + [len(z) - 1]:
        if (g + 1 - start) >= .15 * len(z):
            hi = z[g]
            lo = z[start]
            return patch[(patch[:, 2] >= lo) & (patch[:, 2] <= hi)]
        start = g + 1
    return np.zeros((0, 3))


class AILayer:
    """Multi-frame vote grid for learned geometry, kept separate from LiDAR occupancy."""

    def __init__(self, origin, shape, res, min_votes=2, max_sigma=.15, min_ratio=0.):
        self.origin, self.shape, self.res = np.asarray(origin, float), shape, res
        self.votes = np.zeros(shape, np.uint16)
        self.seen_frames = np.zeros(shape, np.uint16)
        self.min_votes, self.max_sigma, self.min_ratio = min_votes, max_sigma, min_ratio

    def view(self, xy):
        """Cells observed in this frame (any surface, incl. floor): denominator of the vote ratio."""
        ij = self.cells(xy)
        if len(ij):
            u = np.unique(ij, axis=0)
            self.seen_frames[u[:, 1], u[:, 0]] += 1

    def cells(self, xy):
        ij = np.floor((xy - self.origin) / self.res).astype(int)
        ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < self.shape[1]) & (ij[:, 1] < self.shape[0])
        return ij[ok]

    def add(self, world_xyz, sigma, h_lo=.06, h_hi=1.4):
        """world_xyz: points in the map frame with z = height above floor."""
        keep = (world_xyz[:, 2] > h_lo) & (world_xyz[:, 2] < h_hi) & (sigma < self.max_sigma)
        ij = self.cells(world_xyz[keep, :2])
        if len(ij):
            u = np.unique(ij, axis=0)
            self.votes[u[:, 1], u[:, 0]] += 1

    def occupied(self):
        ok = self.votes >= self.min_votes
        if self.min_ratio > 0:
            ok &= self.votes >= self.min_ratio * np.maximum(self.seen_frames, 1)
        return ok

    def fuse(self, lidar_grid, ai_value=70):
        """Return a copy of the LiDAR grid (-1/0/100) with AI cells set to ai_value only where
        the LiDAR grid is free or unknown. LiDAR-occupied cells are untouched."""
        out = lidar_grid.copy()
        add = self.occupied() & (lidar_grid < 50)
        out[add] = ai_value
        return out


def floor_heights(laser_pts, laser_h, seed=0, band=.25, tol=.03):
    """Height of each point above a floor plane fitted (RANSAC) to this frame's own low points.

    The LiDAR anchor fixes scale at the scan plane but not the floor height; a nominal floor
    at z = -laser_h leaves monocular floor points several cm 'above ground' -> false obstacles.
    Falls back to the nominal floor when too few low points exist. Returns (heights, ok_fit).
    """
    h = laser_pts[:, 2] + laser_h
    low = laser_pts[h < band]
    if len(low) < 200:
        return h, False
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(60):
        a, b, c = low[rng.choice(len(low), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if abs(n[2]) < .95:          # floor must be near-horizontal in the laser frame
            continue
        inl = np.abs((low - a) @ n) < tol
        if best is None or inl.sum() > best[0]:
            best = inl.sum(), n if n[2] > 0 else -n, a
    if best is None or best[0] < .3 * len(low):
        return h, False
    _, n, a = best
    return (laser_pts - a) @ n, True
