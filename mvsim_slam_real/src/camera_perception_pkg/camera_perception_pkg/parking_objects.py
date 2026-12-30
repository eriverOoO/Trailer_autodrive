"""Classical image candidates and calibrated 2D LiDAR projection."""

from dataclasses import dataclass
from itertools import product

import cv2
import numpy as np


@dataclass
class Candidate:
    """An image region to compare with projected scan returns."""

    label: str
    contour: np.ndarray
    confidence: float | None = None


def detect_candidates(image, roi_top=0.25, cone_hue_min=3, cone_hue_max=28,
                      white_saturation_max=50, white_value_min=195):
    """Find orange tapered shapes and bright, low-saturation body candidates."""
    height, width = image.shape[:2]
    top = int(height * roi_top)
    hsv = cv2.cvtColor(image[top:], cv2.COLOR_BGR2HSV)
    orange = cv2.inRange(hsv, (cone_hue_min, 105, 75), (cone_hue_max, 255, 255))
    white = cv2.inRange(hsv, (0, 0, white_value_min), (179, white_saturation_max, 255))
    kernel = np.ones((3, 3), dtype=np.uint8)
    # Reconnect orange regions across thin horizontal reflective bands.
    band_height = max(3, 2 * (height // 80) + 1)
    cone_kernel = np.ones((band_height, 3), dtype=np.uint8)
    image_area = height * width
    candidates = []
    for label, mask, close_kernel in (('cone', orange, cone_kernel), ('white body', white, kernel)):
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            x, y, w, h = cv2.boundingRect(contour)
            area = cv2.contourArea(contour)
            if min(w, h) < 8 or area < max(30, image_area * 0.00008):
                continue
            if label == 'cone':
                if not 0.25 <= w / h <= 1.5:
                    continue
                shape = mask[y:y + h, x:x + w]
                upper = np.count_nonzero(shape[h // 5:2 * h // 5], axis=1).mean()
                lower = np.count_nonzero(shape[3 * h // 5:4 * h // 5], axis=1).mean()
                if lower <= 1.2 * upper:
                    continue
            elif not (0.75 <= w / h <= 4.5 and 0.35 * w * h <= area <= 0.22 * image_area):
                continue
            candidates.append(Candidate(label, contour + np.array([0, top], dtype=np.int32)))
    return candidates


def left_mount_transform(mount):
    """Convert a camera mount in LiDAR axes into scan-to-optical R and t."""
    center = np.array([mount.get('forward_m', 0.), mount.get('left_m', .275),
                       -float(mount['height_below_lidar_m'])], dtype=float)
    angles = np.deg2rad(np.array([mount.get('roll_deg', 0.), mount.get('pitch_deg', 0.),
                                 mount.get('yaw_deg', 90.)], dtype=float))
    if not (np.isfinite(center).all() and np.isfinite(angles).all()
            and center[1] > 0 and center[2] <= 0):
        raise ValueError('Invalid left camera mount estimate')
    roll, pitch, yaw = (cv2.Rodrigues(vector)[0] for vector in np.diag(angles))
    body_to_scan = yaw @ pitch @ roll
    body_to_optical = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
    rotation = body_to_optical @ body_to_scan.T
    return rotation, -rotation @ center


class ScanProjection:
    """Project scan-frame points into a camera optical frame."""

    def __init__(self, data):
        self.image_size = tuple(data['image_size'])
        self.camera_frame = data['camera_frame']
        self.scan_frame = data['scan_frame']
        self.matrix = np.asarray(data['camera_matrix'], dtype=np.float64)
        self.distortion = np.asarray(data['distortion_coefficients'], dtype=np.float64)
        self.measured = 'left_mount_estimate' not in data
        if self.measured:
            self.rotation = np.asarray(data['lidar_to_camera_rotation'], dtype=np.float64)
            self.translation = np.asarray(data['lidar_to_camera_translation_m'], dtype=np.float64)
        else:
            mount = data['left_mount_estimate']
            if (not isinstance(mount, dict) or mount.get('height_below_lidar_m') is None
                    or 'lidar_to_camera_rotation' in data or 'lidar_to_camera_translation_m' in data):
                raise ValueError('Use either measured extrinsics or a left_mount_estimate with height_below_lidar_m')
            self.rotation, self.translation = left_mount_transform(mount)
        if (len(self.image_size) != 2 or any(type(n) is not int or n <= 0 for n in self.image_size)
                or not all(isinstance(frame, str) and frame.strip()
                           for frame in (self.camera_frame, self.scan_frame))
                or self.camera_frame == self.scan_frame
                or self.matrix.shape != (3, 3) or self.rotation.shape != (3, 3)
                or self.translation.shape != (3,) or self.distortion.ndim != 1
                or self.distortion.size not in (4, 5, 8, 12, 14)
                or not all(np.isfinite(array).all() for array in
                           (self.matrix, self.distortion, self.rotation, self.translation))):
            raise ValueError('Invalid camera-LiDAR calibration dimensions, frames, or values')
        if (self.matrix[0, 0] <= 0 or self.matrix[1, 1] <= 0
                or not np.allclose(self.matrix[2], (0, 0, 1))
                or not np.allclose(self.rotation @ self.rotation.T, np.eye(3), atol=1e-4)
                or not np.isclose(np.linalg.det(self.rotation), 1.0, atol=1e-4)):
            raise ValueError('Invalid camera matrix or lidar-to-camera rotation')

        self.mount_samples = []
        if not self.measured and data.get('assist_pair_selection') is True:
            # Sample installation uncertainty, keeping the original beam IDs.
            for dh, dp, dy in product((-.025, .025), (-2., 2.), (-2., 2.)):
                trial = dict(mount, height_below_lidar_m=max(0., mount['height_below_lidar_m']+dh),
                             pitch_deg=mount.get('pitch_deg', 0.)+dp,
                             yaw_deg=mount.get('yaw_deg', 90.)+dy)
                self.mount_samples.append(ScanProjection(dict(
                    data, left_mount_estimate=trial, assist_pair_selection=False)))

    def assist_groups(self, candidates, pixels, xy, indices):
        """Keep only continuous beams selected for the same car across the sampled mounts."""
        if not self.mount_samples or not len(xy):
            return []
        samples = [(pixels, np.arange(len(xy)))]
        samples.extend(model.project_xy(xy) for model in self.mount_samples)
        groups = []
        for car in candidates:
            if car.label != 'ride_on_car' or car.confidence is None or car.confidence < .65:
                continue
            common = np.ones(len(xy), dtype=bool)
            for projected, rows in samples:
                _, chosen = associate_candidates([car], projected, xy[rows],
                                                  beam_indices=indices[rows], return_rows=True)
                if not chosen:
                    common[:] = False
                    break
                keep = np.zeros(len(xy), dtype=bool)
                keep[rows[chosen[0]]] = True
                common &= keep
                if common.sum() < 3:
                    break
            if common.sum() >= 3:
                groups.extend(associate_candidates([car], pixels[common], xy[common],
                                                   beam_indices=indices[common]))
        return groups

    def projected_returns(self, scan, return_indices=False):
        """Keep each image pixel paired with its measured scan-frame XY point."""
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        indices = np.flatnonzero(valid)
        angles = scan.angle_min + indices * scan.angle_increment
        ranges = ranges[valid]
        xy = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))
        pixels, selected = self.project_xy(xy)
        result = (pixels, xy[selected])
        return (*result, indices[selected]) if return_indices else result

    def project_xy(self, xy):
        """Return visible pixels and corresponding row indices in finite scan-frame XY."""
        points = np.column_stack((xy, np.zeros(len(xy))))
        points = points @ self.rotation.T + self.translation
        front = points[:, 2] > 0.0
        indices = np.flatnonzero(front)
        points = points[front]
        if not points.size:
            return np.empty((0, 2), dtype=np.int32), indices
        zero = np.zeros(3)
        pixels, _ = cv2.projectPoints(points, zero, zero, self.matrix, self.distortion)
        pixels = np.rint(pixels.reshape(-1, 2))
        width, height = self.image_size
        inside = np.isfinite(pixels).all(axis=1) & (pixels >= 0).all(axis=1)
        inside &= (pixels[:, 0] < width) & (pixels[:, 1] < height)
        return pixels[inside].astype(np.int32), indices[inside]

    def pixels(self, scan):
        """Return image pixels for the existing overlay interface."""
        return self.projected_returns(scan)[0]


def associate_candidates(candidates, pixels, scan_xy, min_returns=3, cluster_distance=.20,
                         beam_indices=None, *, return_rows=False):
    """Select a contiguous foreground return cluster inside each contour.

    This is a geometric association hypothesis, not semantic ground truth.
    Keeping metric returns allows downstream map geometry to recheck it.
    """
    associations, rows = [], []
    for candidate in candidates:
        keep = np.array([cv2.pointPolygonTest(candidate.contour, (float(u), float(v)), False)
                         >= 0 for u, v in pixels], dtype=bool)
        points = scan_xy[keep]
        if len(points) < min_returns:
            continue
        separated = np.linalg.norm(np.diff(points, axis=0), axis=1) > cluster_distance
        if beam_indices is not None:
            separated |= np.diff(np.asarray(beam_indices)[keep]) != 1
        splits = np.flatnonzero(separated) + 1
        clusters = [group for group in np.split(np.flatnonzero(keep), splits) if len(group) >= min_returns]
        if clusters:
            selected = min(clusters, key=lambda group: float(np.median(np.linalg.norm(scan_xy[group], axis=1))))
            rows.append(selected)
            foreground = scan_xy[selected]
            item = {'label': candidate.label, 'scan_xy': foreground.tolist()}
            if candidate.confidence is not None:
                item['confidence'] = float(candidate.confidence)
            associations.append(item)
    return (associations, rows) if return_rows else associations


def draw_diagnostic(image, candidates, pixels, status, selected_pixels=()):
    """Draw scan returns and count their overlap with each image contour."""
    if pixels is not None:
        for u, v in pixels:
            cv2.circle(image, (int(u), int(v)), 2, (255, 255, 0), -1)
    for candidate in candidates:
        x, y, w, h = cv2.boundingRect(candidate.contour)
        label = candidate.label
        if candidate.confidence is not None:
            label += f' {candidate.confidence:.0%}'
        if pixels is not None:
            in_box = pixels[(pixels[:, 0] >= x) & (pixels[:, 0] < x + w)
                            & (pixels[:, 1] >= y) & (pixels[:, 1] < y + h)]
            overlap = sum(cv2.pointPolygonTest(candidate.contour, (float(u), float(v)), False) >= 0
                          for u, v in in_box)
            label += f': {overlap} returns'
        color = (0, 140, 255) if candidate.label == 'cone' else (240, 240, 240)
        cv2.drawContours(image, [candidate.contour], 0, color, 2)
        cv2.putText(image, label, (x, max(35, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    for u, v in selected_pixels:
        cv2.circle(image, (int(u), int(v)), 3, (0, 255, 0), -1)
    cv2.putText(image, status, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (30, 230, 30), 1)
    return image
