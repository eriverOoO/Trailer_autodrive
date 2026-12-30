"""ROS node entry/command guards with synthetic state, never physical actuation."""

from pathlib import Path
from dataclasses import replace
import json
import math
import sys
import time
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip('rclpy')
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/real_parking'))
from real_parking.two_structure_test import TwoStructureParkingTest
from real_parking.two_structure_gap import PairObservation
from real_vehicle_bridge.geometry import VehicleGeometry
from tractor_trailer_model import Footprints, Geometry
from tractor_parking_perception import Target


@pytest.fixture
def node(tmp_path, monkeypatch):
    geometry = Path(__file__).resolve().parents[1]/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'
    monkeypatch.setattr(Geometry, 'from_world', classmethod(lambda cls, name: VehicleGeometry(name).model()))
    rclpy.init(args=['--ros-args', '-p', f'world_file:={geometry}',
                    '-p', f'blocked_debug_directory:={tmp_path}',
                    '-p', 'auto_execute:=true', '-p', 'slot_width:=1.10'])
    instance = TwoStructureParkingTest()
    try:
        yield instance
    finally:
        instance.planner_pool.shutdown(wait=True, cancel_futures=True)
        instance.destroy_node()
        rclpy.shutdown()


def test_bay_scan_match_needs_geometry_along_and_across_the_road():
    from real_parking.bay_scan_match import BayScanMatcher

    along = np.column_stack((np.arange(0., 1., .05), np.ones(20)))
    end = np.column_stack((np.ones(9), np.arange(1.05, 1.5, .05)))
    car = np.concatenate((along, end))
    pair = [car, car+[5., 0.]]
    matcher = BayScanMatcher(pair, .05)
    origin = np.array([3., 0.])
    translation, angle = np.array([.04, -.02]), math.radians(1.)
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])

    def observed(points):
        return (points-origin-translation) @ rotation+origin

    estimate = matcher.check(observed(np.concatenate(pair)), origin)
    assert estimate['status'] == 'matched'
    assert estimate['correction_xy_m'] == pytest.approx(translation, abs=.012)
    assert estimate['correction_yaw_rad'] == pytest.approx(angle, abs=.005)
    assert matcher.check(observed(car), origin)['status'] == 'pair_not_visible'

    x, y = np.meshgrid(np.linspace(0., 1., 21), np.linspace(1., 1.5, 11))
    filled = np.column_stack((x.ravel(), y.ravel()))
    filled_pair = BayScanMatcher([filled, filled+[5., 0.]], .05)
    assert filled_pair.check(observed(np.concatenate(pair)), origin)['status'] == 'matched'

    flat_pair = [along, along+[5., 0.]]
    flat = BayScanMatcher(flat_pair, .05).check(observed(np.concatenate(flat_pair)), origin)
    assert min(flat['returns']) >= 4
    assert flat['status'] == 'pose_underconstrained'
    assert 'correction_xy_m' not in flat


def test_field_observation_checks_live_scan_without_updating_the_pose(node):
    node.field_auto = node.test_motion_enabled = True
    stamp = node.get_clock().now().to_msg()
    node.current = np.array([0., 0., 0., 0.])
    node.detection_msg = OccupancyGrid()
    node.detection_msg.info.resolution = .05
    car = np.column_stack((np.arange(0., 1., .05), np.ones(20)))
    node.field_bay = PairObservation(components=(car, car+[5., 0.]))
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'local_map', 'laser_frame'
    transform.transform.rotation.w = 1.
    node.association_buffer.set_transform_static(transform, 'test')
    scan = LaserScan()
    scan.header.frame_id, scan.header.stamp = 'laser_frame', stamp
    scan.angle_increment, scan.range_min, scan.range_max = .01, .1, 12.
    scan.ranges = [3.]
    node.on_scan(scan)
    node.test_observation = Mock()
    node.publish_observation(node.field_bay, node.detection_msg.header)
    packet = json.loads(node.test_observation.publish.call_args.args[0].data)
    assert packet['bay_scan_check']['status'] == 'pair_not_visible'
    assert packet['bay_scan_check']['scan_stamp_ns'] == stamp.sec*10**9+stamp.nanosec
    np.testing.assert_array_equal(node.current, np.zeros(4))


def test_idle_cannot_publish_nonzero_and_auto_search_needs_camera(node):
    node.cmd = Mock()
    node.send(.14, .1)
    assert node.cmd.publish.call_args.args[0].linear.x == 0.0
    node.streams_ready = lambda: True
    node.stationary = lambda: True
    response = node.start_search(Trigger.Request(), Trigger.Response())
    assert not response.success and not node.test_motion_enabled
    node.camera_ready = lambda: True
    response = node.start_search(Trigger.Request(), Trigger.Response())
    assert response.success and node.operation == 'automatic_search'
    assert node.stage == 'WAIT_FOR_LOCALIZATION'
    node.send(.14, 0.)
    assert node.cmd.publish.call_args.args[0].linear.x == .14
    node.stop_test(Trigger.Request(), Trigger.Response())
    node.send(.14, .1)
    assert node.cmd.publish.call_args.args[0].linear.x == 0.0


def test_field_auto_drives_only_with_a_clear_sweep_and_stops_for_confirmed_bay(node, monkeypatch):
    import observed_stop
    import real_parking.two_structure_test as controller
    node.field_auto = True
    node.test_motion_enabled = True
    node.stage = 'SEARCH_FORWARD'
    node.current, node.road_pose = np.zeros(4), np.zeros(3)
    grid = Mock(map_sequence=1)
    node.search_grid = lambda: grid
    node.cmd = Mock()
    safe = Mock(return_value={'safe': True})
    monkeypatch.setattr(observed_stop, 'safe_stop_sweep', safe)
    node.send(.1, 0.)
    assert node.cmd.publish.call_args.args[0].linear.x == .1

    candidate = Target(np.array([3., 2.]), 0., 3.3, 1.10)
    pair = PairObservation(target=candidate, components=(np.ones((1, 2)), np.ones((1, 2))))
    node.field_bay = pair
    node.send(.1, 0.)
    assert node.stage == 'SEARCH_FORWARD' and node.field_hold_since is not None
    assert node.cmd.publish.call_args.args[0].linear.x == 0.

    # Bay still held but the stop pose ahead is not yet observed free: keep driving.
    node.last_gap_observation, node.observation_hits = pair, 3
    monkeypatch.setattr(controller, 'clear_pass_distance', lambda *args: None)
    node.send(.1, 0.)
    assert node.stage == 'SEARCH_FORWARD' and node.field_hold_since is None
    assert node.cmd.publish.call_args.args[0].linear.x == .1

    monkeypatch.setattr(controller, 'clear_pass_distance', lambda *args: 0.)
    node.send(.1, 0.)
    assert node.stage == 'STOP_AND_STABILIZE'
    assert node.cmd.publish.call_args.args[0].linear.x == 0.

    node.stage = 'SEARCH_FORWARD'
    grid.map_sequence = 2
    safe.return_value = {'safe': False}
    node.send(.1, 0.)
    assert node.stage == 'EMERGENCY_STOP'
    assert node.cmd.publish.call_args.args[0].linear.x == 0.


@pytest.mark.parametrize('step', [(.05, 0., 0.), (0., 0., np.radians(1.))])
def test_field_auto_stops_when_slam_moves_the_parking_frame(node, step):
    node.field_auto = True
    node.cmd = Mock()
    node.streams_ready = node.camera_ready = node.stationary = lambda: True
    node.current = np.zeros(4)
    node.est.map_from_odom = None
    response = node.start_search(Trigger.Request(), Trigger.Response())
    assert not response.success and 'map→odom' in response.message
    node.est.map_from_odom = np.array([1., 2., .3])
    assert node.start_search(Trigger.Request(), Trigger.Response()).success
    assert node.map_frame is None
    node.stage = 'EXECUTE'
    node.est.update = lambda calibrate=False: np.zeros(4)
    node.est.map_from_odom = np.array([1., 2., .3])
    assert not node.map_frame_moved()
    node.est.map_from_odom = np.array([1.02, 2., .3+np.radians(.3)])
    assert not node.map_frame_moved()
    node.field_bay = PairObservation(target=Target(np.array([3., 2.]), 0., 3.3, 1.10))
    node.est.map_from_odom = np.array([1., 2., .3])+np.array(step)
    # Plan-only runs keep global SLAM on (fixed_map_frame false): no stop there.
    from rclpy.parameter import Parameter
    node.set_parameters([Parameter('fixed_map_frame', value=False)])
    assert not node.map_frame_moved()
    node.set_parameters([Parameter('fixed_map_frame', value=True)])
    node.tick_checked()
    assert node.stage == 'EMERGENCY_STOP' and 'map→odom' in node.failure
    assert node.cmd.publish.call_args.args[0].linear.x == 0.
    assert node.field_bay is None


def test_field_auto_retakes_the_bay_inside_new_occupied_cells(node):
    """Dec 1 failure: occupied cells appeared in a confirmed bay. Mode 6 keeps the pair and
    re-takes a shorter bay clear of them, after two consecutive maps agree."""
    from rclpy.parameter import Parameter
    from tractor_parking_perception import planning_grid
    node.set_parameters([Parameter('require_camera', value=False)])
    data = np.zeros((260, 360), dtype=np.int8)
    data[120:150, 70:103] = 100     # first parked structure, ends at x = 0.15 m
    data[120:150, 177:210] = 100    # second parked structure, starts at x = 3.85 m
    data[128:132, 170:174] = 100    # new 0.2 m object near the far end (x = 3.53-3.68 m)
    grid = planning_grid(data, .05, [-5., -5., 0.], simulation_clearance=True)
    cluster = lambda x0, x1: np.array([[x, y] for x in np.arange(x0, x1, .05) for y in (1.05, 1.3, 1.45)])
    bay = Target(np.array([2., 1.5]), 0., 3.7, 1.1, 'bay')
    node.field_bay = PairObservation(target=bay, components=(cluster(-1.45, .1), cluster(3.9, 5.45)))
    lost = PairObservation(reason='occupied cells inside the bay')
    first = node.recover_field_bay(grid, lost, (10, 0), [], 2.6, .91)
    assert first.target is None and first.lidar_target is not None
    second = node.recover_field_bay(grid, lost, (11, 0), [], 2.6, .91)
    trimmed = second.target
    assert trimmed is not None and 2.6 <= trimmed.length < 3.7
    assert trimmed.center[0]+trimmed.length/2 < 3.525
    blocked = data.copy(); blocked[128:132, 130:134] = 100   # object mid-bay: nothing long enough
    node.field_inset = None
    grid = planning_grid(blocked, .05, [-5., -5., 0.], simulation_clearance=True)
    assert node.recover_field_bay(grid, lost, (12, 0), [], 2.6, .91).target is None


def test_uncalibrated_camera_records_aid_sightings_and_never_blocks(node):
    from rclpy.parameter import Parameter
    node.set_parameters([Parameter('require_camera', value=False),
                         Parameter('camera_min_confidence', value=.65)])
    now = node.get_clock().now().nanoseconds
    for parent, child, x in (('map', 'odom', 0.), ('odom', 'laser_frame', 1.5)):
        t = TransformStamped(); t.header.frame_id, t.child_frame_id = parent, child
        t.header.stamp.sec, t.header.stamp.nanosec = now//10**9, now % 10**9
        t.transform.translation.x = x; t.transform.rotation.w = 1.
        node.association_buffer.set_transform(t, 'test')
    def message(candidates, ran=True):
        return String(data=json.dumps({'calibrated': False, 'valid': False, 'image_stamp_ns': now,
                                       'detector_ran': ran,
                                       'scan_stamp_ns': None, 'image_candidates': candidates,
                                       'objects': [], 'reason': 'Camera only: no calibration file'}))
    car = {'label': 'ride_on_car', 'confidence': .9, 'box_xywh': [100, 50, 400, 300]}
    node.on_associations(message([car]))
    node.on_associations(message([]))
    node.on_associations(message([], ran=False))                         # stale/failed frame: neither
    node.on_associations(message([dict(car, confidence=.4)]))          # weak box: neither
    node.on_associations(message([dict(car, box_xywh=[0, 0, 80, 80])]))  # small box: neither
    assert [entry[4] for entry in node.camera_sightings] == [True, False]
    (x, y, heading, seen), _ = node.sightings_in_map('map')
    assert (x, y, heading, seen) == pytest.approx((1.5, 0., 0., True))
    assert not node.camera_valid and node.camera_ready()


@pytest.mark.parametrize('average_steering', [False, True])
def test_native_tracking_rollout_matches_midpoint_model(node, average_steering):
    from native import steering_rollout

    geometry = node.geometry
    initial = np.array([2., -1., 3.14, 2.99])
    distances = [.030, .015, -.040, -.010]
    changes = [.012, .006, .016, .004]
    controls = [0, 0, 1, 1]
    commands = np.array([[.15, -.09], [-.12, .13]])
    initial_steering = .09

    def derivative(state, curvature):
        tractor, trailer = state[2:]
        articulation = tractor-trailer
        return np.stack([np.cos(tractor), np.sin(tractor), curvature,
                         (np.sin(articulation)-geometry.hitch_offset*curvature*
                          np.cos(articulation))/geometry.trailer_length])

    state = np.tile(initial[:, None], (1, commands.shape[1]))
    steering = np.full(commands.shape[1], initial_steering)
    expected = []
    for distance, change, index in zip(distances, changes, controls):
        applied = np.clip(commands[index], steering-change, steering+change)
        angle = (steering+applied)/2 if average_steering else applied
        curvature = np.tan(angle)/geometry.wheelbase
        midpoint = state+distance/2*derivative(state, curvature)
        state = state+distance*derivative(midpoint, curvature)
        expected.append(state.T)
        steering = applied

    actual = steering_rollout(initial, distances, changes, controls, commands, geometry,
                              initial_steering, average_steering=average_steering)
    np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-13)


def test_field_tracking_refines_a_join_and_follows_quantized_steering(node):
    from real_parking.field_tracking import FieldController, refine_field_path
    from real_vehicle_bridge.adapter import AdapterConfig, Conversion
    from tractor_trailer_hybrid_astar import Path as RigPath
    from tractor_trailer_model import step, wrap

    limit = math.radians(12.2)
    rate = math.radians(20.)
    geometry = replace(node.geometry, max_steer=limit)
    state = np.zeros(4)
    commanded = np.deg2rad(np.repeat([-6., 8., -4.], [6, 20, 10]))
    states = [state.copy()]
    for steering in commanded:
        states.append(step(states[-1], -.10, steering, .5, geometry))
    # Model a join from the exact measured stop to a nearby departure path.
    states[1] += [0., .01, 0., -.02]
    route = RigPath(np.asarray(states), -np.ones(len(states), dtype=int), np.r_[commanded[0], commanded])
    refined = refine_field_path(route, geometry, .10, rate, 0.)
    assert np.allclose(refined.states[0], state)

    tracker = FieldController(refined, geometry, .10, rate)
    actuator = Conversion(AdapterConfig(geometry.wheelbase, limit, rate, .10, .10, drive_pwm=35,
                                        left_steering_full_scale=math.radians(14.2)))
    for _ in range(300):
        speed, delta, done = tracker.command(state)
        if done:
            break
        steer, pwm, _ = actuator.convert(speed, speed*math.tan(delta)/geometry.wheelbase, .1)
        steering = -steer/7*math.radians(14.2 if steer < 0 else 12.2)
        state = step(state, math.copysign(.10, pwm) if pwm else 0., steering, .1, geometry)
    assert done
    assert np.linalg.norm(state[:2]-route.states[-1, :2]) < .06
    assert np.max(np.abs(wrap(state[2:]-route.states[-1, 2:]))) < math.radians(5.)


def test_manual_handoff_requires_stop_and_enters_existing_settle_state(node):
    node.operation = 'manual'
    node.current = np.array([0., 0., 0., 0.])
    node.road_pose = node.current[:3]
    node.observation_hits = 3
    node.streams_ready = node.camera_ready = lambda: True
    node.stationary = lambda: False
    node.detect_gap = lambda *args: PairObservation(target=Target(np.array([3., 2.]), 0., 3.3, 1.10))
    assert not node.start_parking(Trigger.Request(), Trigger.Response()).success
    node.stationary = lambda: True
    assert node.start_parking(Trigger.Request(), Trigger.Response()).success
    assert node.stage == 'STOP_AND_STABILIZE'
    assert node.test_motion_enabled and node.observation_hits == 0


def test_manual_stop_advice_waits_for_three_maps_and_passing_far_car(node, monkeypatch):
    import observed_stop
    monkeypatch.setattr(observed_stop, 'safe_stop_sweep', lambda *args: {'safe': True})
    node.operation = 'manual'
    node.streams_ready = node.camera_ready = lambda: True
    node.stationary = lambda: False
    node.search_grid = lambda: None
    node.cmd = Mock()
    node.current, node.road_pose = np.array([6.5, 0., 0., 0.]), np.zeros(3)
    node.footprints = Mock()
    node.footprints.world.side_effect = lambda state: [np.array([[state[0]-1.39, 0.], [state[0]+.8, 0.]])]
    target = Target(np.array([3., 2.]), 0., 3.3, 1.10)
    node.last_gap_observation = PairObservation(target=target, components=[
        np.array([[0., 1.], [1., 1.]]), np.array([[5., 1.], [6., 1.]])])
    node.last_detect = time.monotonic()
    node.detection_msg = OccupancyGrid()
    for stamp in (1, 2):
        node.detection_msg.header.stamp.sec = stamp
        node.stable_observation(target)
        assert node.manual_guidance()['state'] == 'confirming'
    node.detection_msg.header.stamp.sec = 3
    node.stable_observation(target)
    advice = node.manual_guidance()
    assert advice['state'] == 'approaching' and advice['distance_remaining_m'] > 0
    assert not advice['stop_requested']
    node.current[0] = 8.
    assert node.manual_guidance()['stop_requested']
    # A briefly lost target cannot tell the operator to start pushing again.
    node.last_gap_observation = PairObservation()
    assert node.manual_guidance()['stop_requested']
    node.stationary = lambda: True
    assert node.manual_guidance()['stationary']
    assert not node.test_motion_enabled
    node.cmd.publish.assert_not_called()


def test_manual_guidance_initial_wait_and_sensor_loss_are_different(node):
    node.operation = 'manual'
    node.streams_ready = node.camera_ready = lambda: False
    assert node.manual_guidance()['state'] == 'waiting'
    assert not node.manual_guidance()['stop_requested']
    node.streams_ready = node.camera_ready = lambda: True
    node.road_pose = np.zeros(3)
    node.last_detect = time.monotonic()
    node.last_gap_observation = PairObservation()
    assert node.manual_guidance()['state'] == 'searching'
    node.streams_ready = lambda: False
    assert node.manual_guidance()['stop_requested']
    # Restoring a stream does not automatically clear a stop request.
    node.streams_ready = lambda: True
    assert node.manual_guidance()['stop_requested']


def test_manual_guidance_stops_on_frozen_detection_and_is_inactive_in_auto(node):
    node.operation = 'manual'
    node.streams_ready = node.camera_ready = lambda: True
    node.road_pose = np.zeros(3)
    node.last_detect = time.monotonic()
    node.last_gap_observation = PairObservation()
    assert node.manual_guidance()['state'] == 'searching'
    node.last_detect -= 2.
    assert node.manual_guidance()['stop_requested']
    node.operation = 'automatic_search'
    assert node.manual_guidance()['state'] == 'inactive'


def test_hand_push_stop_cue_uses_the_trailer_rear_and_publishes_immediately(node):
    geometry = Path(__file__).resolve().parents[1]/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'
    vehicle = VehicleGeometry(geometry)
    node.footprints = Footprints(*vehicle.polygons(), vehicle.model())
    node.road_pose = np.zeros(3)
    node.current = np.array([8., 0., 0., 0.])
    observation = PairObservation(target=Target(np.array([4.8, 1.5]), 0., 3.6, 1.10),
                                  components=(np.array([[2., 1.]]), np.array([[7.58, 1.]])))
    node.observation_hits = 2
    assert node.pair_stop_remaining(observation) is None
    node.observation_hits = 3
    remaining = node.pair_stop_remaining(observation)
    # Trailer rear sits 1.42 m behind the tractor rear axle (0.22 m overhang).
    assert remaining == pytest.approx(1.18)
    node.publish_status = Mock()
    node.publish_hand_push_status(remaining)
    node.publish_status.assert_called_with(force=True)
    node.publish_hand_push_status(remaining - .01)
    node.publish_status.assert_called_with(force=False)
    node.current[0] = 9.23
    remaining = node.pair_stop_remaining(observation)
    assert remaining == pytest.approx(-.05)
    node.publish_hand_push_status(remaining)
    node.publish_status.assert_called_with(force=True)
    node.publish_hand_push_status()
    assert node.hand_push_remaining_m is None
    node.publish_status.assert_called_with(force=True)


def test_stop_uses_fresh_stationary_poses_and_requires_new_detection_maps(node):
    node.streams_ready = lambda: True
    node.est.pose_stamp = 1.
    node.detection_msg = OccupancyGrid()
    node.detection_msg.header.stamp.sec = 7
    state = np.zeros(4)
    now = time.monotonic()
    node.begin_stabilizing(state, now-1., 'test stop')
    node.stop_and_stabilize(state, now-.95)
    assert node.stage == 'STOP_AND_STABILIZE' and not node.stationary_samples
    for index, offset in enumerate((.9, .67, .45, .23, 0.)):
        node.est.pose_stamp = 1.1 + index*.1
        node.stop_and_stabilize(state, now-offset)
    assert node.stage == 'DETECT_TARGET'
    assert np.array_equal(node.staging_reference, state)
    target = Target(np.array([3., 2.]), 0., 3.3, 1.10)
    assert not node.stable_observation(target) and node.observation_hits == 0
    for stamp in (8, 9, 10):
        node.detection_msg.header.stamp.sec = stamp
        assert node.stable_observation(target) == (stamp == 10)


@pytest.mark.parametrize('has_state', [True, False])
def test_stop_times_out_when_stationarity_cannot_be_confirmed(node, has_state):
    node.streams_ready = lambda: False
    state = np.zeros(4)
    now = time.monotonic()
    node.begin_stabilizing(state, now-11., 'test stop')
    node.camera_ready = lambda: True
    node.test_motion_enabled = True
    node.est.update = lambda **kwargs: state if has_state else None
    node.tick_checked()
    assert node.stage == 'FAILED' and node.v == 0.


def test_uncalibrated_camera_cannot_confirm_and_sequential_evidence_expires(node):
    node.on_associations(String(data=json.dumps({'calibrated': False, 'valid': False})))
    assert not node.camera_ready()
    for parent, child in [('odom', 'laser_frame'), ('local_map', 'odom')]:
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.transform.rotation.w = 1.0
        node.association_buffer.set_transform_static(tf, 'SYNTHETIC_ONLY')
    now = node.get_clock().now().nanoseconds
    for i, x in enumerate([1., 5.]):
        node.on_associations(String(data=json.dumps({
            'calibrated': True, 'valid': True, 'image_stamp_ns': now+i,
            'scan_stamp_ns': now+i, 'scan_frame': 'laser_frame',
            'objects': [{'label': 'white body', 'scan_xy': [[x, 1.], [x+.05, 1.], [x+.10, 1.]]}],
        })))
    assert node.camera_ready()
    assert len(node.evidence_in_map('local_map')) == 2
    points = node.camera_evidence[0][1]
    node.camera_evidence[0] = (time.monotonic()-181., points)
    assert len(node.evidence_in_map('local_map')) == 1


def test_lidar_only_bypass_cannot_start_automatic_motion(node):
    from rclpy.parameter import Parameter
    node.set_parameters([Parameter('require_camera', value=False)])
    node.streams_ready = node.stationary = lambda: True
    assert not node.start_search(Trigger.Request(), Trigger.Response()).success


@pytest.fixture
def lidar_only_node(tmp_path, monkeypatch):
    geometry = Path(__file__).resolve().parents[1]/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'
    monkeypatch.setattr(Geometry, 'from_world', classmethod(lambda cls, name: VehicleGeometry(name).model()))
    rclpy.init(args=['--ros-args', '-p', f'world_file:={geometry}',
                    '-p', f'blocked_debug_directory:={tmp_path}', '-p', 'slot_width:=1.10',
                    '-p', 'require_camera:=false', '-p', 'allow_lidar_only_motion:=true'])
    instance = TwoStructureParkingTest()
    try:
        yield instance
    finally:
        instance.planner_pool.shutdown(wait=True, cancel_futures=True)
        instance.destroy_node()
        rclpy.shutdown()


def test_lidar_only_test_stage_starts_without_camera_and_is_launch_only(lidar_only_node):
    from rclpy.parameter import Parameter
    node = lidar_only_node
    node.streams_ready = node.stationary = lambda: True
    assert not node.camera_valid and node.lidar_only_motion()
    response = node.start_search(Trigger.Request(), Trigger.Response())
    assert response.success and node.test_motion_enabled and 'LiDAR-only' in response.message
    assert not node.set_parameters([Parameter('allow_lidar_only_motion', value=False)])[0].successful


def test_lidar_only_manual_handoff_without_camera(lidar_only_node):
    node = lidar_only_node
    node.operation = 'manual'
    node.current = np.array([0., 0., 0., 0.])
    node.road_pose = node.current[:3]
    node.observation_hits = 3
    node.streams_ready = node.stationary = lambda: True
    node.detect_gap = lambda *args: PairObservation(target=Target(np.array([3., 2.]), 0., 3.3, 1.10))
    assert node.start_parking(Trigger.Request(), Trigger.Response()).success


def test_allow_flag_alone_keeps_camera_required(node):
    # Default require_camera:=true: the LiDAR-only flag cannot be switched on at runtime either.
    from rclpy.parameter import Parameter
    assert not node.lidar_only_motion()
    assert not node.set_parameters([Parameter('allow_lidar_only_motion', value=True)])[0].successful
    node.streams_ready = node.stationary = lambda: True
    assert not node.start_search(Trigger.Request(), Trigger.Response()).success


@pytest.mark.parametrize('stage', ['PLAN', 'REPLAN', 'READY', 'FAILED', 'EMERGENCY_STOP', 'PARKED'])
def test_recognition_continues_without_motion_or_replanning(node, stage):
    node.stage = stage
    node.failure = 'no bay-contained goal has a safe reverse entry'
    node.road_pose = np.zeros(3)
    target = Target(np.array([3., 2.]), 0., 3.3, 1.10)
    node.target = target
    node.cmd = Mock()
    node.detect_gap = Mock(return_value=PairObservation(target=target, lidar_target=target))
    node.select_goal = Mock(side_effect=AssertionError('recognition must not select parking goals'))
    node.launch_plan = Mock(side_effect=AssertionError('recognition must not replan'))
    node.grid = Mock(side_effect=AssertionError('recognition must not use the walled planning grid'))
    for _ in range(2):
        node.refresh_recognition()
    assert node.detect_gap.call_count == 2
    assert node.stage == stage and node.target is target
    assert node.failure == 'no bay-contained goal has a safe reverse entry'
    node.cmd.publish.assert_not_called()
    node.select_goal.assert_not_called()
    node.launch_plan.assert_not_called()


def test_recognition_refresh_does_not_duplicate_forward_search_or_manual_detection(node):
    node.road_pose = np.zeros(3)
    node.detect_gap = Mock()
    for stage in ('MANUAL_SURVEY', 'WAIT_FOR_START_COMMAND', 'SEARCH_FORWARD',
                  'FIRST_OBSTACLE_SEEN', 'GAP_SEEN', 'SECOND_OBSTACLE_SEEN', 'DETECT_TARGET'):
        node.stage = stage
        node.refresh_recognition()
    node.detect_gap.assert_not_called()


def test_recognition_error_does_not_clear_the_confirmed_target_or_failure(node):
    node.stage, node.failure = 'FAILED', 'parking path blocked by wall'
    node.road_pose = np.zeros(3)
    target = Target(np.array([3., 2.]), 0., 3.3, 1.10)
    node.target = target
    node.detect_gap = Mock(side_effect=RuntimeError('detection unavailable'))
    node.publish_observation = Mock()
    node.refresh_recognition()
    observation = node.publish_observation.call_args.args[0]
    assert observation.target is None and 'detection unavailable' in observation.reason
    assert node.target is target and node.stage == 'FAILED'
    assert node.failure == 'parking path blocked by wall'


@pytest.mark.planning
@pytest.mark.parametrize('gap,face', [(3.7, 1.), (4.2, 1.), (4.2, 1.25)])
def test_field_closed_loop_from_observed_stop(node, tmp_path, monkeypatch, gap, face):
    """Synthetic fixed map, ideal pose feedback, real scheduler and discrete control."""
    from types import SimpleNamespace
    from real_parking.bootstrap import install_b
    from real_parking.two_structure_gap import PairConfig, observe_two_structure_gap
    from real_parking.two_structure_test import block_behind_bay
    from real_parking import field_tracking
    from real_vehicle_bridge.adapter import AdapterConfig, Conversion
    from tractor_parking_articulation_safety import ArticulationSafety
    from tractor_parking_perception import planning_grid
    from tractor_trailer_model import step
    from observed_stop import clear_pass_distance
    import tractor_parallel_parking_auto as auto

    install_b()
    budget = tmp_path/'budget.json'
    budget.write_text(json.dumps({'deadline_monotonic': time.monotonic()+900}))
    monkeypatch.setenv('RESEARCH_BUDGET_FILE', str(budget))
    node.cmd = Mock()  # intercept every request, including stop
    node.publish_status = node.visualize = node.publish_paths = Mock()
    node.streams_ready = node.camera_ready = lambda: True
    node.field_auto = node.test_motion_enabled = node.auto = True
    node.pose_freshness_stop_enabled = True
    node.field_speed = .1
    node.field_scales = np.radians([14.2, 12.2])
    rate = node.field_steering_rate = math.radians(20)
    g = node.geometry = replace(node.geometry, max_steer=min(node.field_scales), steer_rate=rate)
    node.articulation_safety = ArticulationSafety(g)
    vehicle = VehicleGeometry(node.get_parameter('world_file').value)
    fp = node.footprints = Footprints(*vehicle.polygons(), g)
    y, x = (np.indices((200, 440))+.5)*.05-4.
    data = np.zeros(x.shape, dtype=np.int16)
    for a in (2., 2.99+gap):
        data[(x >= a) & (x < a+.99) & (y >= face) & (y < face+.55)] = 100
    origin = np.array([-4., -4., 0.])
    raw = planning_grid(data, .05, origin, simulation_clearance=True)
    node.road_pose = np.zeros(3)
    obs = observe_two_structure_gap(raw, node.road_pose, PairConfig(), require_camera=False)
    node.target = obs.target
    assert node.target is not None
    grid = planning_grid(block_behind_bay(data, .05, origin, node.target), .05, origin,
                         simulation_clearance=True)
    grid.map_stamp_ns = grid.map_sequence = 1
    node.grid = lambda fill=False: grid
    state = np.zeros(4)
    state[0] = math.ceil(100*clear_pass_distance(raw, state, 0., fp, obs.components))/100
    node.current = node.staging_reference = state.copy()
    node.est.update = lambda calibrate=False: state.copy()
    node.set_parameters([rclpy.parameter.Parameter(k, value=v) for k, v in
                         [('execute_parking', True), ('beam_gap_filling', False), ('planner_timeout', 90.)]])
    node.goal = node.select_goal()
    node.stage = 'PLAN'
    node.launch_plan()
    node.future.result(timeout=600)
    clock = SimpleNamespace(monotonic=lambda: now)
    monkeypatch.setattr(auto, 'time', clock)
    monkeypatch.setattr(field_tracking, 'time', clock)
    adapter = Conversion(AdapterConfig(g.wheelbase, g.max_steer, rate, .1, .1,
                         left_steering_full_scale=node.field_scales[0],
                         right_steering_full_scale=node.field_scales[1]))
    minimum = math.inf
    for tick in range(1800):
        now = 100.+tick*.1
        node.map_wall = node.scan_wall = node.local_status_wall = now
        node.est.pose_stamp = node.get_clock().now().nanoseconds*1e-9
        grid.map_sequence += 1
        grid.map_stamp_ns += 100000000
        node.tick_checked()
        if node.stage in ('FAILED', 'EMERGENCY_STOP', 'PARKED', 'REPLAN'):
            break
        for _ in range(2):
            level, _, _ = adapter.convert(node.v, node.v/g.wheelbase*math.tan(node.delta), .05)
            angle = -level*node.field_scales[int(level >= 0)]/7
            state = step(state, node.v, angle, .05, g)
            ok, margin = grid.validate_path([state], fp)
            assert ok
            minimum = min(minimum, float(margin.min()))
    assert node.stage == 'PARKED', node.failure
    assert node.v == 0. and node.path is node.plan_context['previewed_path']
    print(gap, face, node.stage, minimum, state, node.goal, node.path.gear_changes)
    ranking = json.loads((tmp_path/'steering_priority_candidates.jsonl').read_text().splitlines()[-1])
    best = min(ranking['available'], key=lambda item: item['rank'])
    assert ranking['chosen'] == best['index']
    assert minimum >= -best['rank'][0]-1e-8


def test_field_preview_rejects_obstruction_beyond_first_control_tick(node):
    from real_parking.field_tracking import preview_field_path
    from tractor_trailer_hybrid_astar import Path as RigPath

    path = RigPath(np.array([[0., 0., 0., 0.], [.3, 0., 0., 0.]]),
                   np.ones(2, dtype=int), np.zeros(2))
    grid = Mock()
    # First 1 cm of motion is clear, held-command sweep out to 4 cm is blocked.
    grid.validate_path.side_effect = lambda states, fp: (
        max(s[0] for s in states) < .03, np.array([.2]))
    with pytest.raises(RuntimeError, match='predicted clearance'):
        preview_field_path(path, node.geometry, .1, math.radians(20), 0.,
                           np.radians([14.2, 12.2]), grid, Mock(), path.states[-1],
                           Mock(), math.radians(6.25))
    grid.validate_path.assert_called_once()


@pytest.mark.parametrize('cells,elapsed,expected_hits', [(6, .5, 3), (6, 3., 1), (30, .5, 1)])
def test_field_bay_rechecks_small_obstacle_before_releasing_confirmation(
        node, monkeypatch, cells, elapsed, expected_hits):
    from types import SimpleNamespace
    import real_parking.two_structure_test as controller
    from tractor_parking_perception import planning_grid

    now = 10.
    monkeypatch.setattr(controller, 'time', SimpleNamespace(monotonic=lambda: now))
    node.field_auto = True
    node.detection_msg = OccupancyGrid()
    data = np.zeros((160, 240), dtype=np.int8)
    data[120:148, 70:103] = data[120:148, 177:210] = 100
    cluster = lambda x0, x1: np.array([[x, 1.15] for x in np.arange(x0, x1, .05)])
    bay = Target(np.array([2., 1.5]), 0., 3.7, 1.10)
    node.field_bay = PairObservation(target=bay, components=(cluster(-1.45, .1), cluster(3.9, 5.45)))
    node.observation_window = [bay]*3
    node.observation_hits = 3
    data[128:130, 139:139+cells//2] = 100
    grid = planning_grid(data, .05, [-5., -5., 0.], simulation_clearance=True)
    node.field_observation = PairObservation(interior_recheck=node.small_field_obstruction(grid))
    assert node.field_observation.interior_recheck == (cells == 6)
    assert not node.stable_observation(None)
    assert node.observation_hits == (3 if cells == 6 else 0)

    # A new clear observation can use the retained history only inside the hold window.
    now += elapsed
    node.detection_msg.header.stamp.sec = 11
    node.field_observation = PairObservation(target=bay)
    assert node.stable_observation(bay) == (expected_hits == 3)
    assert node.observation_hits == expected_hits
