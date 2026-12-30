"""Projection checks for the raised parking targets. No devices or ROS graph."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

W = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(W/'tools'), str(W/'src/camera_perception_pkg')]
from c920_mount import estimate
from camera_perception_pkg.parking_objects import ScanProjection
from two_structure_gui_core import camera_status


@pytest.mark.parametrize('height', [10., 12.5, 15.])
def test_raising_camera_changes_view_without_changing_intrinsics(height):
    scan = SimpleNamespace(ranges=[np.inf, 1., 1., 1., np.nan], angle_min=np.pi/2-.02,
                           angle_increment=.01, range_min=.1, range_max=15.)
    old = ScanProjection(estimate(height, 18.15))
    assert not len(old.pixels(scan))
    for pitch in (0., 5.):
        new = ScanProjection(estimate(height, pitch))
        assert not new.measured
        np.testing.assert_array_equal(new.matrix, old.matrix)
        np.testing.assert_array_equal(new.distortion, old.distortion)
        pixels, xy, indices = new.projected_returns(scan, return_indices=True)
        np.testing.assert_array_equal(indices, [1, 2, 3])
        assert len(pixels) == len(xy) == 3
        assert np.all(pixels[:, 1] < 240)


def test_empty_projection_is_distinct_from_missing_scan():
    packet = dict(projection_source='mount_estimate', scan_stamp_ns=100,
                  projected_points=0, matched_points=0)
    assert '시야' in camera_status(packet, .1, .1)['association']
    packet.update(scan_stamp_ns=None, projected_points=None, matched_points=None)
    assert '투영 대기' in camera_status(packet, .1, .1)['association']


@pytest.mark.parametrize('height,pitch', [(0, 5), (15, float('nan')), (-2, 0), (12, 90)])
def test_invalid_mount(height, pitch):
    with pytest.raises(ValueError):
        estimate(height, pitch)


def test_model_free_projection_disallows_motor_output():
    import two_structure_gui_core as core
    settings = dict(mode='lidar_field_auto', camera_path='/dev/dummy', calibration_file='preview.json',
                    detector_model=core.PREVIEW_DETECTOR, lidar_port='lidar',
                    tractor_imu_port='tractor', trailer_imu_port='trailer')
    args = dict(a.split(':=', 1) for a in core.launch_arguments(settings))
    assert args['detector_backend'] == 'heuristic' and 'detector_model' not in args
    assert args['calibration_file'] == 'preview.json' and args['enable_actuation'] == 'false'
    with pytest.raises(ValueError, match='실차 출력'):
        core.launch_arguments(dict(settings, enable_actuation=True))


def test_repeated_car_boxes_vote_for_real_pair_without_certifying_extrinsics():
    import json
    from unittest.mock import Mock
    pytest.importorskip('rclpy')
    from geometry_msgs.msg import Transform
    from camera_perception_pkg.parking_objects import Candidate
    from real_parking.camera_association import CameraAssociationEvidence
    from real_parking.two_structure_gap import observe_two_structure_gap
    from tractor_parking_perception import planning_grid

    # Same two parked vehicles and roadside clutter as the camera tie-break test.
    data = np.zeros((200, 400), dtype=np.int8)
    data[121:135, 96:120] = 100
    data[121:135, 196:220] = 100
    data[116:121, 183:189] = 100
    grid = planning_grid(data, .05, [-5., -5., 0.], simulation_clearance=True)
    projection = ScanProjection(estimate(12.5, 0.))
    scan = SimpleNamespace(ranges=[1.075]*9, angle_min=np.pi/2-.08,
                           angle_increment=.02, range_min=.1, range_max=15.)
    pixels, xy, indices = projection.projected_returns(scan, return_indices=True)
    def detect(top):
        box = np.array([[[125, top]], [[500, top]], [[500, 340]], [[125, 340]]], np.int32)
        return projection.assist_groups([Candidate('ride_on_car', box, .95)], pixels, xy, indices)

    groups = detect(40)
    assert len(groups) == 1 and not detect(135)  # edge overlap fails under mount perturbation
    tf = Transform()
    tf.rotation.w = 1.
    buffer = Mock()
    buffer.lookup_transform.return_value.transform = tf
    aid = CameraAssociationEvidence()
    aid.init_camera_evidence(buffer)
    params = dict(camera_object_labels=['ride_on_car'], camera_min_confidence=.65,
                  camera_stream_timeout_s=1., camera_evidence_lifetime_s=180.)
    aid.get_parameter = lambda k: SimpleNamespace(value=params[k])
    aid.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2_000_000_000))

    def feed(x, stamp):
        tf.translation.x = x
        packet = dict(projection_source='mount_estimate', calibrated=False, valid=False,
                      detector_backend='ride_on_onnx', detector_ran=True, image_stamp_ns=stamp,
                      scan_stamp_ns=stamp, scan_frame='laser_frame', objects=[], assist_groups=groups)
        aid.on_associations(SimpleNamespace(data=json.dumps(packet)))

    feed(.4, 1_100_000_000)
    feed(.4, 1_100_000_000)
    assert not aid.projected_in_odom()
    feed(.4, 1_200_000_000)
    feed(5.4, 1_700_000_000)
    assert len(aid.projected_in_odom()) == 1
    feed(5.4, 1_800_000_000)
    tf.translation.x = 0.
    projected = aid.projected_in_map('local_map')
    assert len(projected) == 2 and not aid.camera_valid and not aid.camera_evidence

    def choose(groups, allow=True, required=False):
        return observe_two_structure_gap(grid, np.zeros(3), require_camera=required,
                                         minimum_goal_width=1.10, minimum_plan_length=2.96,
                                         projected_groups=groups, camera_aid_tie_break=allow)

    plain, aided = choose([]), choose(projected)
    assert aided.projected_pair and not aided.camera_confirmed
    assert aided.target.length > plain.target.length
    assert choose(projected, allow=False).target.length == pytest.approx(plain.target.length)
    assert choose(projected, required=True).target is None
    aid.reset_projection_aid()
    assert not aid.projected_in_odom()
