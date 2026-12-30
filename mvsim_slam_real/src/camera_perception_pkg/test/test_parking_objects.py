"""Test image heuristics and scan projection without a ROS installation."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from camera_perception_pkg.parking_objects import (
    Candidate, ScanProjection, associate_candidates, detect_candidates, draw_diagnostic,
)

try:
    from cv_bridge import CvBridge
    import rclpy
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import LaserScan
except ImportError:
    rclpy = None
else:
    from camera_perception_pkg.parking_object_diagnostic_node import ParkingObjectDiagnostic


def left_mount_calibration():
    return {
        'image_size': [640, 480],
        'camera_frame': 'camera_optical',
        'scan_frame': 'laser',
        'camera_matrix': [[400, 0, 320], [0, 400, 240], [0, 0, 1]],
        'distortion_coefficients': [0, 0, 0, 0, 0],
        'left_mount_estimate': {'height_below_lidar_m': .05},
    }


class ParkingObjectsTest(unittest.TestCase):
    """Exercise detection, image coordinates and calibrated 2D returns."""

    def test_color_and_shape_candidates(self):
        """Retain a tapered cone and bright body while rejecting a flat orange region."""
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.rectangle(image, (10, 12), (120, 70), (240, 240, 240), -1)
        cv2.fillPoly(image, [np.array([(155, 170), (112, 310), (195, 310)])], (0, 140, 255))
        cv2.fillPoly(image, [np.array([(136, 232), (173, 232), (175, 239), (134, 239)])],
                     (240, 240, 240))
        cv2.rectangle(image, (220, 180), (310, 255), (0, 140, 255), -1)
        cv2.rectangle(image, (355, 250), (540, 330), (240, 240, 240), -1)
        candidates = detect_candidates(image)
        boxes = {item.label: cv2.boundingRect(item.contour) for item in candidates}
        self.assertEqual(len(candidates), 2)
        self.assertLess(abs(boxes['cone'][1] - 170), 10)
        self.assertEqual(boxes['white body'], (355, 250, 186, 81))
        overlay = draw_diagnostic(image.copy(), candidates, np.array([[155, 270]]), 'test')
        self.assertFalse(np.array_equal(overlay, image))

    def test_scan_frame_to_camera_projection(self):
        """Reject invalid and behind-camera returns and account for lateral offset."""
        projection = ScanProjection({
            'image_size': [640, 480],
            'camera_frame': 'camera_optical',
            'scan_frame': 'laser',
            'camera_matrix': [[400, 0, 320], [0, 400, 240], [0, 0, 1]],
            'distortion_coefficients': [0, 0, 0, 0, 0],
            'lidar_to_camera_rotation': [[0, -1, 0], [0, 0, -1], [1, 0, 0]],
            'lidar_to_camera_translation_m': [0.5, 0, 0],
        })
        scan = SimpleNamespace(ranges=[2., float('inf'), 0.02, 2., 2.],
                               angle_min=0., angle_increment=np.pi / 4,
                               range_min=0.1, range_max=15.)
        np.testing.assert_array_equal(projection.pixels(scan), [[420, 240]])
        pixels, points = projection.projected_returns(scan)
        np.testing.assert_array_equal(pixels, [[420, 240]])
        np.testing.assert_allclose(points, [[2., 0.]])
        scan.ranges = [float('inf')]
        self.assertEqual(projection.pixels(scan).shape, (0, 2))

    def test_left_mount_projects_left_beam_above_center(self):
        data = left_mount_calibration()
        projection = ScanProjection(data)
        self.assertFalse(projection.measured)
        np.testing.assert_allclose(projection.rotation, [[1, 0, 0], [0, 0, -1], [0, 1, 0]], atol=1e-12)
        np.testing.assert_allclose(projection.translation, [0, -.05, -.275], atol=1e-12)
        scan = SimpleNamespace(ranges=[2., 2., 2.], angle_min=-np.pi/2,
                               angle_increment=np.pi/2, range_min=.1, range_max=15.)
        np.testing.assert_array_equal(projection.pixels(scan), [[320, 228]])
        scan.ranges[-1] = 1.
        np.testing.assert_array_equal(projection.pixels(scan), [[320, 212]])
        data['left_mount_estimate']['height_below_lidar_m'] = None
        with self.assertRaisesRegex(ValueError, 'height_below_lidar_m'):
            ScanProjection(data)

    def test_association_selects_measured_foreground_not_background(self):
        contour = np.array([[[0, 0]], [[100, 0]], [[100, 100]], [[0, 100]]], dtype=np.int32)
        pixels = np.array([[20, 20], [21, 20], [22, 20], [30, 30], [31, 30], [32, 30]])
        points = np.array([[2., 0.], [2., .05], [2., .1], [5., .4], [5., .45], [5., .5]])
        result, rows = associate_candidates([Candidate('white body', contour)], pixels, points,
                                            return_rows=True)
        np.testing.assert_array_equal(rows[0], [0, 1, 2])
        self.assertEqual(len(result), 1)
        np.testing.assert_allclose(result[0]['scan_xy'], points[:3])
        self.assertEqual(associate_candidates([Candidate('white body', contour)], pixels[:2], points[:2]), [])


@unittest.skipIf(rclpy is None, 'Requires ROS 2 and cv_bridge')
class CameraMessageTest(unittest.TestCase):
    """Pass real legacy and standard image messages through the diagnostic callback."""

    def test_existing_publisher_image_encodings(self):
        """Preserve BGR pixels and headers for 8UC3, bgr8 and rgb8 messages."""
        rclpy.init(args=[])
        node = None
        try:
            node = ParkingObjectDiagnostic()
            node.overlay = Mock()
            node.associations = Mock()
            image = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.rectangle(image, (250, 200), (370, 300), (240, 240, 240), -1)
            image[450, 600] = (10, 20, 30)
            bridge = CvBridge()
            for encoding in ('8UC3', 'bgr8', 'rgb8'):
                with self.subTest(encoding=encoding):
                    source = cv2.cvtColor(image, cv2.COLOR_BGR2RGB) if encoding == 'rgb8' else image
                    message = bridge.cv2_to_imgmsg(source, encoding=encoding)
                    message.header.frame_id = 'existing_camera_frame'
                    message.header.stamp = node.get_clock().now().to_msg()
                    node.overlay.reset_mock()
                    node.on_image(message)
                    node.overlay.publish.assert_called_once()
                    association = __import__('json').loads(node.associations.publish.call_args.args[0].data)
                    self.assertFalse(association['calibrated'])
                    self.assertFalse(association['valid'])
                    self.assertEqual(association['objects'], [])
                    output = node.overlay.publish.call_args.args[0]
                    self.assertEqual(output.encoding, 'bgr8')
                    self.assertEqual(output.header, message.header)
                    actual = bridge.imgmsg_to_cv2(output, desired_encoding='bgr8')
                    np.testing.assert_array_equal(actual[450, 600], image[450, 600])
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


    def test_mount_estimate_shows_overlap_without_publishing_confirmed_objects(self):
        rclpy.init(args=[])
        node = None
        try:
            with TemporaryDirectory() as directory:
                file = Path(directory)/'left-camera.json'
                file.write_text(json.dumps(left_mount_calibration()))
                node = ParkingObjectDiagnostic(parameter_overrides=[
                    Parameter('calibration_file', value=str(file)),
                    Parameter('scan_wait_sec', value=0.),
                ])
            node.overlay = Mock()
            node.associations = Mock()
            image = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.rectangle(image, (260, 180), (380, 280), (240, 240, 240), -1)
            message = CvBridge().cv2_to_imgmsg(image, encoding='bgr8')
            message.header.frame_id = 'camera_optical'
            message.header.stamp = node.get_clock().now().to_msg()
            scan = LaserScan()
            scan.header.frame_id = 'laser'
            scan.header.stamp = message.header.stamp
            scan.range_min, scan.range_max = .1, 15.
            scan.angle_min, scan.angle_increment = np.pi/2-.04, .02
            scan.ranges = [2.]*5
            node.recent_scans.append(scan)
            node.on_image(message)
            packet = json.loads(node.associations.publish.call_args.args[0].data)
            self.assertEqual(packet['projection_source'], 'mount_estimate')
            self.assertEqual(packet['preview_match_count'], 1)
            self.assertEqual(packet['projected_points'], 5)
            self.assertEqual(packet['matched_points'], 5)
            overlay = CvBridge().imgmsg_to_cv2(node.overlay.publish.call_args.args[0])
            self.assertTrue(np.any(np.all(overlay == [0, 255, 0], axis=2)))
            self.assertFalse(packet['calibrated'])
            self.assertFalse(packet['valid'])
            self.assertEqual(packet['objects'], [])
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    unittest.main()
