"""Timestamped calibrated camera–LiDAR evidence shared by the parking tests."""

import json
import math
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
        self.camera_sightings = []
        self.reset_projection_aid()
        self.last_association_key = None

    def reset_projection_aid(self):
        self.pending_projection = None
        self.projected_groups = []

    def accumulate_projection(self, key, received, groups):
        """Two distinct images and scans must overlap in odom within one second."""
        previous = self.pending_projection
        if previous is not None and any(a <= b for a, b in zip(key, previous[0])):
            return
        self.pending_projection = (key, received, groups)
        if previous is None or received-previous[1] > 1. or max(
                a-b for a, b in zip(key, previous[0])) > 1_000_000_000:
            return
        from scipy.spatial import cKDTree
        trees = [cKDTree(points) for points in previous[2]]
        for points in groups:
            if not any(np.mean(tree.query(points)[0] <= .12) >= .8 for tree in trees):
                continue
            center = points.mean(axis=0)
            self.projected_groups = [(t, p) for t, p in self.projected_groups
                                     if np.linalg.norm(p.mean(axis=0)-center) > .15][-63:]
            self.projected_groups.append((received, points))

    def projected_in_odom(self):
        now = time.monotonic()
        lifetime = self.get_parameter('camera_evidence_lifetime_s').value
        self.projected_groups = [(t, p) for t, p in self.projected_groups if now-t <= lifetime]
        return [p for _, p in self.projected_groups]

    def projected_in_map(self, frame):
        groups = self.projected_in_odom()
        if not groups:
            return []
        tf = self.association_buffer.lookup_transform(frame, 'odom', Time()).transform
        return [transform_points(points, tf)[:, :2] for points in groups]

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
            self.record_sighting(data)
            estimated = data.get('projection_source') == 'mount_estimate'
            if estimated:
                self.camera_valid = False
                if (data.get('detector_backend') != 'ride_on_onnx' or data.get('detector_ran') is not True
                        or not data.get('assist_groups') or data.get('scan_frame') != 'laser_frame'):
                    return
            elif data.get('calibrated') is not True or data.get('valid') is not True:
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
            groups = data['assist_groups' if estimated else 'objects']
            if not isinstance(groups, list) or len(groups) > 64:
                raise ValueError('invalid association object list')
            labels = self.get_parameter('camera_object_labels').value
            minimum = self.get_parameter('camera_min_confidence').value
            if estimated:
                minimum = max(.65, minimum)
            selected = []
            for group in groups:
                if not isinstance(group, dict):
                    raise ValueError('invalid association object')
                if group.get('label') not in labels or (estimated and group.get('label') != 'ride_on_car'):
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
            transformed = []
            for group in groups:
                points = np.asarray(group['scan_xy'], dtype=float)
                if (points.ndim != 2 or points.shape[1] != 2 or not 3 <= len(points) <= 10000
                        or not np.isfinite(points).all()):
                    raise ValueError('invalid measured scan XY group')
                points = transform_points(points, tf)
                if estimated:
                    transformed.append(points)
                    continue
                # Coalesce repeat frames instead of evicting the first structure
                # merely because the second one produces many image frames.
                center = np.mean(points, axis=0)
                evidence = [entry for entry in evidence
                            if np.linalg.norm(np.mean(entry[1], axis=0)-center) > .15]
                evidence.append((received, points))
            if estimated:
                self.accumulate_projection(key, received, transformed)
                return
            self.camera_evidence = evidence[-64:]
            self.last_association_key = key
            self.camera_wall = received
            self.camera_stamp_ns, self.camera_scan_stamp_ns = image_stamp, scan_stamp
            self.camera_valid = True
        except (KeyError, TypeError, ValueError, TransformException) as exc:
            self.camera_valid = False
            self.camera_reason = str(exc)

    def record_sighting(self, data, frame='laser_frame', minimum_width_px=200):
        """Approximate camera aid: keep (LiDAR pose in odom, car seen?) per image.

        Needs no calibration; a failure here only drops this sighting.
        """
        try:
            stamp = data['image_stamp_ns']
            candidates = data.get('image_candidates')
            if type(stamp) is not int or stamp <= 0 or not isinstance(candidates, list):
                return
            labels = self.get_parameter('camera_object_labels').value
            minimum = self.get_parameter('camera_min_confidence').value
            car = any(isinstance(c, dict) and c.get('label') in labels
                      and type(c.get('confidence')) in (float, int) and c['confidence'] >= minimum
                      and isinstance(c.get('box_xywh'), list) and len(c['box_xywh']) == 4
                      and c['box_xywh'][2] >= minimum_width_px for c in candidates)
            # Only a frame the detector actually ran on, without any detection, counts against
            # a structure; stale or failed frames carry no evidence.
            if not car and (candidates or data.get('detector_ran') is not True):
                return
            tf = self.association_buffer.lookup_transform('odom', frame, Time(nanoseconds=stamp)).transform
            q = tf.rotation
            heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            now = time.monotonic()
            lifetime = self.get_parameter('camera_evidence_lifetime_s').value
            self.camera_sightings = [entry for entry in self.camera_sightings if now-entry[0] <= lifetime][-2999:]
            self.camera_sightings.append((now, tf.translation.x, tf.translation.y, heading, car))
        except (KeyError, TypeError, ValueError, TransformException):
            return

    def sightings_in_map(self, frame):
        now = time.monotonic()
        lifetime = self.get_parameter('camera_evidence_lifetime_s').value
        self.camera_sightings = [entry for entry in self.camera_sightings if now-entry[0] <= lifetime]
        if not self.camera_sightings:
            return []
        tf = self.association_buffer.lookup_transform(frame, 'odom', Time()).transform
        q = tf.rotation
        rotation = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        entries = np.array([entry[1:4] for entry in self.camera_sightings], dtype=float)
        xy = transform_points(entries[:, :2], tf)[:, :2]
        return [(float(x), float(y), float(h+rotation), entry[4])
                for (x, y), h, entry in zip(xy, entries[:, 2], self.camera_sightings)]

    def evidence_in_map(self, frame):
        now = time.monotonic()
        lifetime = self.get_parameter('camera_evidence_lifetime_s').value
        self.camera_evidence = [entry for entry in self.camera_evidence if now-entry[0] <= lifetime]
        if not self.camera_evidence:
            return []
        tf = self.association_buffer.lookup_transform(frame, 'odom', Time()).transform
        return [transform_points(points, tf)[:, :2] for _, points in self.camera_evidence]
