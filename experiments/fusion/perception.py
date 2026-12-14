"""Observation-only calibration and map fusion. No evaluation labels imported."""
from dataclasses import dataclass, field
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import maximum_filter

from scene import ANGLE, BEAMS, CAMERA, H, K, LASER_ROT, LIDAR, OPT_TO_BODY, ORIGIN, RES, SHAPE, W, rotation

WORKSPACE = Path(__file__).resolve().parents[2] / 'mvsim_slam_real'
for package in ('real_parking', 'camera_perception_pkg'):
    sys.path.insert(0, str(WORKSPACE/'src'/package))

from camera_perception_pkg.parking_objects import ScanProjection, associate_candidates
from real_parking.two_structure_gap import PairConfig, observe_two_structure_gap
from tractor_trailer_model import Grid


def affine_fit(pred, metric, seed=700):
    """Fit metric = s * predicted + t, with s > 0 and a three-vector t.

    Held-out returns span the beam order. Fail closed on low support, low
    range variation, or excessive independent residual. Units are metres.
    """
    pred, metric = np.asarray(pred, float), np.asarray(metric, float)
    finite = np.isfinite(pred).all(axis=1) & np.isfinite(metric).all(axis=1)
    pred, metric = pred[finite], metric[finite]
    if len(pred) < 20 or np.ptp(metric[:, 2]) < .45:
        raise ValueError('too few anchors or insufficient axial range span')
    hold = np.arange(len(pred)) % 4 == 0
    a, b = pred[~hold], metric[~hold]

    def estimate(x, y):
        xc, yc = x-x.mean(0), y-y.mean(0)
        spread = np.square(xc).sum()
        if spread <= 1e-10:
            return None
        s = float((xc*yc).sum()/spread)
        return s, y.mean(0)-s*x.mean(0)

    best = None
    rng = np.random.default_rng(seed)
    for _ in range(96):
        ix = rng.choice(len(a), 4, replace=False)
        fit = estimate(a[ix], b[ix])
        if fit is None or fit[0] <= 0:
            continue
        error = np.linalg.norm(a*fit[0]+fit[1]-b, axis=1)
        good = error <= .15
        score = (int(good.sum()), -float(np.median(error)))
        if best is None or score > best[0]:
            best = score, good
    if best is None or best[1].sum() < max(12, .65*len(a)):
        raise ValueError('no robust metric agreement')
    good = best[1]
    if np.ptp(b[good, 2]) < .40:
        raise ValueError('insufficient depth span among inliers')
    s, t = estimate(a[good], b[good])
    hold_error = np.linalg.norm(pred[hold]*s+t-metric[hold], axis=1)
    p80 = float(np.quantile(hold_error, .8))
    if s <= 0 or p80 > .22:
        raise ValueError('held-out metric comparison failed')
    return s, t, p80, int(good.sum())


def calibration(scan, point_map):
    pr = projection(LIDAR[2])
    pixels, _, ids = pr.projected_returns(scan_message(scan), return_indices=True)
    # Reject locally discontinuous LiDAR depth, then keep the nearest return per pixel.
    neighbors = np.roll(scan, 1), np.roll(scan, -1)
    valid = np.isfinite(neighbors[0][ids]) & np.isfinite(neighbors[1][ids])
    valid &= abs(neighbors[0][ids]-scan[ids]) < .18
    valid &= abs(neighbors[1][ids]-scan[ids]) < .18
    pixels, ids = pixels[valid], ids[valid]
    pick = np.argsort(scan[ids])
    _, unique = np.unique(pixels[pick], axis=0, return_index=True)
    keep = np.sort(pick[unique])
    pixels, ids = pixels[keep], ids[keep]
    real_cam = (BEAMS[ids]*scan[ids, None] + LIDAR-CAMERA) @ OPT_TO_BODY
    u, v = pixels.T
    return affine_fit(point_map[v, u], real_cam)


def point_shape(points):
    points = np.asarray(points)
    if points.ndim == 3 and points.shape[0] == 3 and points.shape[-1] != 3:
        points = points.transpose(1, 2, 0)
    if points.shape != (H, W, 3):
        raise ValueError(f'Expected full RGB-aligned {(H, W, 3)}, found {points.shape}')
    return points


def scan_message(scan):
    return SimpleNamespace(ranges=scan, range_min=.10, range_max=8.,
                           angle_min=ANGLE[0], angle_increment=ANGLE[1]-ANGLE[0])


def projection(height):
    straight = OPT_TO_BODY.T
    offset = np.r_[LIDAR[:2], height] - CAMERA
    return ScanProjection(dict(image_size=[W, H], camera_frame='optical', scan_frame='scan',
                               camera_matrix=K, distortion_coefficients=[0]*4,
                               lidar_to_camera_rotation=straight @ LASER_ROT,
                               lidar_to_camera_translation_m=straight @ offset))


def index(xy):
    return np.floor((xy-ORIGIN)/RES).astype(int)


def bounded(cells):
    return ((cells >= 0).all(axis=-1) & (cells[..., 0] < SHAPE[1])
            & (cells[..., 1] < SHAPE[0]))


def update_pose(state, distance, gyro, dt):
    """Wheel increments + both gyros, no simulator pose correction."""
    pose = state.copy()
    yaw_mid = pose[2] + gyro[0]*dt/2
    pose[:2] += distance*np.array([np.cos(yaw_mid), np.sin(yaw_mid)])
    pose[2:] = (pose[2:] + np.asarray(gyro)*dt + np.pi) % (2*np.pi) - np.pi
    return pose


@dataclass
class Layers:
    """LiDAR free/occupied and multi-frame AI votes remain distinct."""
    height: float
    use_camera: bool
    seen: np.ndarray = field(default_factory=lambda: np.zeros(SHAPE, bool))
    hits: np.ndarray = field(default_factory=lambda: np.zeros(SHAPE, bool))
    votes: np.ndarray = field(default_factory=lambda: np.zeros(SHAPE, np.uint16))
    evidence: list = field(default_factory=list)

    def __post_init__(self):
        self.projection = projection(self.height) if self.use_camera else None

    def integrate(self, pose, scan, candidates=(), inferred=None):
        rot = rotation(pose[2])
        laser = np.r_[LIDAR[:2], self.height]
        ranges = np.where(np.isfinite(scan), scan, 3.)
        offsets = np.maximum(0, ranges[:, None]-np.arange(0, 8., RES)[None, :])
        cells = index(((laser + BEAMS[:, None, :]*offsets[..., None]) @ rot.T)[..., :2] + pose[:2])
        free = cells[bounded(cells)]
        self.seen[free[:, 1], free[:, 0]] = True
        valid = np.isfinite(scan)
        endpoints = index(((laser + BEAMS[valid]*scan[valid, None]) @ rot.T)[:, :2] + pose[:2])
        endpoints = endpoints[bounded(endpoints)]
        self.hits[endpoints[:, 1], endpoints[:, 0]] = True
        if self.use_camera and candidates:
            pixels, xy, ids = self.projection.projected_returns(scan_message(scan), return_indices=True)
            for group in associate_candidates(candidates, pixels, xy, beam_indices=ids):
                selected = np.array(group['scan_xy'])
                body = laser + np.c_[selected, np.zeros(len(selected))] @ LASER_ROT.T
                self.evidence.append((body @ rot.T)[:, :2] + pose[:2])
        if inferred is not None:
            sampled = inferred[::2, ::2]
            valid = np.isfinite(sampled).all(axis=-1) & (sampled[..., 2] > .15) & (sampled[..., 2] < 6.)
            body = sampled[valid] @ OPT_TO_BODY.T + CAMERA
            body = body[(body[:, 2] > .12) & (body[:, 2] < .8) & (body[:, 1] > .45)]
            cells = index((body @ rot.T)[:, :2]+pose[:2])
            if len(cells):
                unique, counts = np.unique(cells[bounded(cells)], axis=0, return_counts=True)
                unique = unique[counts >= 3]
                self.votes[unique[:, 1], unique[:, 0]] += 1

    def arrays(self):
        data = np.where(self.hits, 100, np.where(self.seen, 0, -1)).astype(np.int16)
        # Neighborhood consensus permits sub-cell registration shift across views.
        # Never fill unknown/free from learned geometry; only add possible obstacle.
        ai = (self.votes >= 2) | ((self.votes > 0) & (maximum_filter(self.votes, size=3) >= 2))
        return data, ai

    def detect(self, road, require_camera=None):
        data, _ = self.arrays()
        grid = Grid(data, RES, (*ORIGIN, 0), unknown_occupied=True)
        # Learned points cannot become physical boundary evidence.
        return observe_two_structure_gap(
            grid, road, PairConfig(min_lateral_m=.65, max_lateral_m=2.5, max_speck_cells=4),
            camera_evidence=self.evidence,
            require_camera=self.use_camera if require_camera is None else require_camera,
            minimum_plan_length=2.60)
