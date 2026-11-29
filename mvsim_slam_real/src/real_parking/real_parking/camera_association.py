"""Timestamped calibrated camera–LiDAR evidence shared by the parking tests."""

import json
import time

import numpy as np
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import TransformException


def transform_points(points, transform):
    """Apply a real 3D sensor TF before discarding height in the 2D map."""
    points = np.asarray(points, dtype=float)
    if points.shape[1] == 2:
        points = np.c_[points, np.zeros(len(points))]
    q, t = transform.rotation, transform.translation
    quaternion = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(quaternion).all() or abs(float(quaternion@quaternion)-1) > .01:
        raise ValueError('Invalid association transform quaternion')
    transformed = Rotation.from_quat(quaternion).apply(points) + [t.x, t.y, t.z]
    if not np.isfinite(transformed).all():
        raise ValueError('Nonfinite association transform')
    return transformed


class CameraAssociationEvidence:
    """Keep distinct object point sets in odom across consecutive camera views."""

    def init_camera_evidence(self, buffer):
        self.association_buffer = buffer
        self.camera_wall = 0.0
        self.camera_valid = False
        self.camera_stamp_ns = 0
        self.camera_scan_stamp_ns = 0
        self.camera_reason = 'waiting for calibrated camera / LiDAR associations'
        self.camera_evidence = []
        self.last_association_key = None

    def camera_ready(self):
        return not self.get_parameter('require_camera').value or self.camera_stream_ready()

    def camera_stream_ready(self):
        timeout = self.get_parameter('camera_stream_timeout_s').value
        now_ns = self.get_clock().now().nanoseconds
        return (self.camera_valid and time.monotonic()-self.camera_wall <= timeout
                and -.03 <= (now_ns-self.camera_stamp_ns)/1e9 <= timeout
                and -.03 <= (now_ns-self.camera_scan_stamp_ns)/1e9 <= timeout)

    def on_associations(self, message):
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                raise ValueError('invalid camera association message')
            self.camera_reason = data.get('reason', 'invalid camera correspondence')
            if data.get('calibrated') is not True or data.get('valid') is not True:
                self.camera_valid = False
                return
            image_stamp, scan_stamp = data['image_stamp_ns'], data['scan_stamp_ns']
            now_ns = self.get_clock().now().nanoseconds
            timeout = self.get_parameter('camera_stream_timeout_s').value
            if not all(type(stamp) is int and stamp > 0
                       and -.03 <= (now_ns-stamp)/1e9 <= timeout for stamp in (image_stamp, scan_stamp)):
                raise ValueError('stale/future image or scan association')
            if abs(image_stamp-scan_stamp) > 100_000_000:
                raise ValueError('image and scan timestamps differ by more than 100 ms')
            if not isinstance(data['scan_frame'], str) or not data['scan_frame']:
                raise ValueError('association scan frame missing')
            key = (image_stamp, scan_stamp)
            if key == self.last_association_key:
                return
            # Store in odom so old landmarks follow the latest map->odom correction.
            groups = data['objects']
            if not isinstance(groups, list) or len(groups) > 64:
                raise ValueError('invalid association object list')
            labels = self.get_parameter('camera_object_labels').value
            minimum = self.get_parameter('camera_min_confidence').value
            selected = []
            for group in groups:
                if not isinstance(group, dict):
                    raise ValueError('invalid association object')
                if group.get('label') not in labels:
                    continue
                if minimum > 0:
                    confidence = group.get('confidence')
                    if (type(confidence) not in (float, int) or not np.isfinite(confidence)
                            or not minimum <= confidence <= 1):
                        continue
                selected.append(group)
            groups = selected
            if groups:
                tf = self.association_buffer.lookup_transform(
                    'odom', data['scan_frame'], Time(nanoseconds=scan_stamp)).transform
            received = time.monotonic()
            lifetime = self.get_parameter('camera_evidence_lifetime_s').value
            evidence = [entry for entry in self.camera_evidence if received-entry[0] <= lifetime]
            for group in groups:
                points = np.asarray(group['scan_xy'], dtype=float)
                if (points.ndim != 2 or points.shape[1] != 2 or not 3 <= len(points) <= 10000
                        or not np.isfinite(points).all()):
                    raise ValueError('invalid measured scan XY group')
                points = transform_points(points, tf)
                # Coalesce repeat frames instead of evicting the first structure
                # merely because the second one produces many image frames.
                center = np.mean(points, axis=0)
                evidence = [entry for entry in evidence
                            if np.linalg.norm(np.mean(entry[1], axis=0)-center) > .15]
                evidence.append((received, points))
            self.camera_evidence = evidence[-64:]
            self.last_association_key = key
            self.camera_wall = received
            self.camera_stamp_ns, self.camera_scan_stamp_ns = image_stamp, scan_stamp
            self.camera_valid = True
        except (KeyError, TypeError, ValueError, TransformException) as exc:
            self.camera_valid = False
            self.camera_reason = str(exc)

    def evidence_in_map(self, frame):
        now = time.monotonic()
        lifetime = self.get_parameter('camera_evidence_lifetime_s').value
        self.camera_evidence = [entry for entry in self.camera_evidence if now-entry[0] <= lifetime]
        if not self.camera_evidence:
            return []
        tf = self.association_buffer.lookup_transform(frame, 'odom', Time()).transform
        return [transform_points(points, tf)[:, :2] for _, points in self.camera_evidence]
