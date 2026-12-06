"""Conditional survey consumes real SLAM; never fabricates an IMU/control state."""
from pathlib import Path
import json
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
from real_parking.hand_push_survey import HandPushSurvey
from real_parking.nodes import grid_from_message
from tractor_parking_perception import Target


@pytest.fixture
def node(request):
    filename = Path(__file__).resolve().parents[1]/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'
    arguments = ['--ros-args', '-p', f'geometry_file:={filename}']
    camera_parameter = getattr(request, 'param', None)
    if camera_parameter:
        arguments += ['-p', camera_parameter+':=true']
    rclpy.init(args=arguments)
    instance = HandPushSurvey()
    try:
        yield instance
    finally:
        instance.close(); instance.destroy_node(); rclpy.shutdown()


def measured_map():
    m = OccupancyGrid()
    m.header.frame_id = 'map'; m.header.stamp.sec = 1
    m.info.width = 360; m.info.height = 260; m.info.resolution = .05
    m.info.origin.position.x = m.info.origin.position.y = -5.
    m.info.origin.orientation.w = 1.
    data = np.zeros((260,360), dtype=np.int8)
    data[120:136,120:140] = 100
    data[120:136,206:226] = 100
    m.data = data.ravel().tolist()
    return m


def test_survey_has_no_motion_publisher_and_rejects_auto_search(node):
    topics = {topic for topic, _ in node.get_publisher_names_and_types_by_node(node.get_name(), '/')}
    assert not topics.intersection({'/parking/request_cmd_vel', '/topic_control_signal', '/parking/state', '/parking/planned_tractor_path'})
    assert not node.reject_motion(Trigger.Request(), Trigger.Response()).success
    assert not node.request_plan(Trigger.Request(), Trigger.Response()).success


def test_stationary_result_can_be_published_as_json(node):
    now = time.monotonic()
    for age in (1., .8, .6, .4, .2, 0.):
        node.samples.append((now-age,np.zeros(3)))
    stationary = node.stationary()
    assert type(stationary) is bool and stationary
    assert 'true' in json.dumps(dict(stationary=stationary))


def test_approach_hold_requires_stopped_vehicle_and_stable_guidance(node):
    assert node.guide_approach(None, 0.) is None and not node.approach_hold
    assert node.guide_approach(2., 1.) == 2.
    assert node.guide_approach(None, 2.) is None and node.approach_hold
    node.stationary = Mock(return_value=False)
    assert node.guide_approach(1.5, 3.) is None
    node.stationary.return_value = True
    assert node.guide_approach(1.5, 4.) is None
    assert node.guide_approach(None, 4.5) is None
    assert node.guide_approach(1.5, 5.) is None
    assert node.guide_approach(1.5, 6.) == 1.5 and not node.approach_hold


def test_startup_wait_is_quiet_and_sensor_stop_stays_latched(node):
    pose = (np.zeros(3), np.zeros(4))
    node.fresh_pose = Mock(side_effect=[ValueError('map 수신 대기/끊김'), pose,
                                      ValueError('SLAM 위치 급변'), pose])
    node.stationary = Mock(return_value=True)
    node.observe = Mock()
    node.emit = Mock()
    packets = []
    for _ in range(4):
        node.tick()
        packets.append(node.emit.call_args_list[-2].args[1])
    assert [packet['state'] for packet in packets] == ['waiting', 'searching', 'stop', 'stop']
    assert [packet['stop_requested'] for packet in packets] == [False, False, True, True]
    assert packets[-1]['reason'] == packets[-2]['reason']


def test_stop_threshold_needs_three_distinct_stable_maps(node):
    node.map = measured_map(); node.road = np.zeros(3)
    node.observe(); node.observe()
    assert len(node.targets) == 1
    assert node.stop_distance(np.array([10., 0., 0., 0.])) is None
    for second in (2,3):
        node.map.header.stamp.sec = second
        node.observe()
    assert len(node.targets) == 3
    distance = node.stop_distance(np.array([7., 0., 0., 0.]))
    assert 0.5 < distance < 1.0
    assert node.stop_distance(np.array([10., 0., 0., 0.])) == 0.
    grid = node.planning_snapshot()
    original_check = grid.check
    grid.check = lambda state, footprints: (
        not 7. < state[0] < 7.+distance+.1 and original_check(state, footprints))
    assert node.stop_distance(np.array([7., 0., 0., 0.])) == pytest.approx(distance+.25)
    # Lost/rejected target cannot retain previous confirmation counts.
    node.map.data = [0]*(360*260)
    node.observe()
    assert len(node.targets) == 0


@pytest.mark.parametrize('clears', [True, False])
def test_confirmed_bay_rechecks_small_occupied_group(node, clears):
    node.map = measured_map()
    node.road = np.zeros(3)
    for second in (1, 2, 3):
        node.map.header.stamp.sec = second
        node.observe()
    assert len(node.targets) == 3

    clear = np.asarray(node.map.data).reshape(260, 360)
    blocked = clear.copy()
    blocked[130:132, 165:171] = 100
    node.map.data = blocked.ravel().tolist()
    node.map.header.stamp.sec = 4
    node.observe()
    node.observe()
    assert len(node.interior_recheck_stamps) == 1 and len(node.targets) == 3
    assert node.stop_distance(np.array([10., 0., 0., 0.])) is None
    node.fresh_pose = lambda: (np.zeros(3), np.zeros(4))
    node.stationary = lambda: True
    node.pool.submit = Mock(return_value=Mock())
    result = node.request_plan(Trigger.Request(), Trigger.Response())
    assert not result.success and '재확인 중' in result.message
    node.pool.submit.assert_not_called()

    node.map.header.stamp.sec = 5
    node.observe()
    assert len(node.interior_recheck_stamps) == 2 and len(node.targets) == 3
    if clears:
        node.map.data = clear.ravel().tolist()
    node.map.header.stamp.sec = 6
    node.observe()
    assert not node.interior_recheck_stamps
    if clears:
        assert len(node.targets) == 3
        assert node.stop_distance(np.array([10., 0., 0., 0.])) == 0.
        assert node.request_plan(Trigger.Request(), Trigger.Response()).success
    else:
        assert not node.targets and node.stop_distance(np.zeros(4)) is None


def test_confirmed_bay_can_inset_road_edge_on_fresh_maps(node):
    node.map = measured_map()
    node.road = np.zeros(3)
    for second in (1, 2, 3):
        node.map.header.stamp.sec = second
        node.observe()
    original = node.observation.target
    original_distance = node.stop_distance(np.zeros(4))
    assert original_distance is not None
    data = np.array(node.map.data).reshape(260, 360)
    data[121, 165:171] = 100
    node.map.data = data.ravel().tolist()
    node.map.header.stamp.sec = 4
    node.observe()
    node.observe()
    assert node.observation.target is None and node.space_rechecking()
    assert len(node.inset_observations) == 1
    assert node.stop_distance(np.zeros(4)) is None

    node.map.header.stamp.sec = 5
    node.observe()
    inset = node.observation.target
    assert inset is not None and not node.space_rechecking()
    assert inset.length == pytest.approx(original.length)
    assert .91 <= inset.width < original.width
    left = np.array([-np.sin(original.heading), np.cos(original.heading)])
    assert inset.center @ left+inset.width/2 == pytest.approx(original.center @ left+original.width/2)
    assert node.stop_distance(np.zeros(4)) == pytest.approx(original_distance)

    node.fresh_pose = lambda: (np.zeros(3), np.zeros(4))
    node.stationary = lambda: True
    node.pool.submit = Mock(return_value=Mock())
    assert node.request_plan(Trigger.Request(), Trigger.Response()).success
    assert node.pool.submit.call_args.args[1].occupied[121, 165:171].all()

    data[120:136, 206:226] = 0
    node.map.data = data.ravel().tolist()
    node.map.header.stamp.sec = 6
    node.observe()
    assert node.observation.target is None and node.reference_pair is None
    assert node.stop_distance(np.zeros(4)) is None


def test_narrow_bay_behind_recessed_clusters_is_visible_without_plan(node):
    node.map = measured_map()
    data = np.array(node.map.data).reshape(260, 360)
    data[120:136, 206:226] = 0
    data[120:136, 186:206] = 100
    for col, row in [(142, 159), (149, 184), (156, 161), (163, 176), (170, 160)]:
        data[row:row+4, col:col+4] = 100
    node.map.data = data.ravel().tolist()
    node.road = np.zeros(3)
    node.pubs['observation'] = Mock()
    for second in (1, 2, 3):
        node.map.header.stamp.sec = second
        node.observe()

    observation = json.loads(node.pubs['observation'].publish.call_args.args[0].data)
    assert observation['narrow'] and observation['lidar_pair_seen'] and not observation['valid']
    assert observation['length'] == pytest.approx(2.3, abs=.03)
    assert observation['bay_polygon']
    assert not node.targets and node.stop_distance(np.array([10., 0., 0., 0.])) is None
    node.fresh_pose = lambda: (np.zeros(3), np.zeros(4))
    node.stationary = lambda: True
    result = node.request_plan(Trigger.Request(), Trigger.Response())
    assert not result.success and '2.60 m' in result.message
    assert node.future is None

    # The same roadside geometry can supply a planning candidate once it is wide enough.
    data[120:136, 186:206] = 0
    data[120:136, 206:226] = 100
    node.map.data = data.ravel().tolist()
    node.observe()
    assert node.observation.target is not None


@pytest.mark.parametrize('node', ['require_camera'], indirect=True)
def test_calibrated_camera_confirms_both_wide_pair_ends_even_with_recessed_clusters(node):
    node.map = measured_map()
    data = np.array(node.map.data).reshape(260, 360)
    for col, row in [(142, 159), (149, 184), (156, 161), (163, 176), (170, 160)]:
        data[row:row+4, col:col+4] = 100
    node.map.data = data.ravel().tolist()
    node.road = np.zeros(3)
    node.pubs['observation'] = Mock()
    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    node.association_buffer = Mock()
    node.association_buffer.lookup_transform.return_value = tf
    stamp = node.get_clock().now().nanoseconds

    def send(index, groups, calibrated=True):
        node.on_associations(String(data=json.dumps(dict(
            calibrated=calibrated, valid=calibrated, reason='test', scan_frame='laser_frame',
            image_stamp_ns=stamp+index, scan_stamp_ns=stamp+index,
            objects=[dict(label='ride_on_car', confidence=.95, scan_xy=group) for group in groups]))))

    first = [[1.025, 1.025], [1.225, 1.025], [1.425, 1.025]]
    second = [[5.325, 1.025], [5.525, 1.025], [5.725, 1.025]]
    send(0, [first, second], calibrated=False)
    node.observe()
    assert node.observation.target is None
    send(1, [first])
    node.observe()
    assert node.observation.target is None
    send(2, [second])
    for second_on_map in (2, 3, 4):
        node.map.header.stamp.sec = second_on_map
        node.observe()
    observation = json.loads(node.pubs['observation'].publish.call_args.args[0].data)
    assert observation['valid'] and observation['camera_confirmed'] and observation['camera_stream_ready']
    assert observation['length'] == pytest.approx(3.3, abs=.04)
    assert len(node.targets) == 3
    assert node.stop_distance(np.array([0., 0., 0., 0.])) > 0
    send(3, [], calibrated=False)
    assert node.stop_distance(np.array([0., 0., 0., 0.])) is None
    node.observe()
    assert node.observation.target is None and not node.targets


@pytest.mark.parametrize('node', ['use_camera'], indirect=True)
def test_optional_camera_and_small_noise_do_not_stop_lidar_confirmation(node):
    node.map = measured_map()
    node.road = np.zeros(3)
    data = np.array(node.map.data).reshape(260, 360)
    data[130:132, 165:167] = 100
    node.map.data = data.ravel().tolist()
    for second in (1, 2, 3):
        node.map.header.stamp.sec = second
        node.observe()
    assert node.use_camera and not node.camera_stream_ready()
    assert node.observation.target is not None and not node.observation.camera_confirmed
    assert len(node.targets) == 3
    node.fresh_pose = lambda: (np.zeros(3), np.zeros(4))
    node.stationary = lambda: True
    node.pool.submit = Mock(return_value=Mock())
    result = node.request_plan(Trigger.Request(), Trigger.Response())
    assert result.success
    planning_grid = node.pool.submit.call_args.args[1]
    assert planning_grid.occupied[130:132, 165:167].all()
    np.testing.assert_array_equal(node.map.data, data.ravel())


@pytest.mark.parametrize('scattered', [False, True])
def test_survey_rejects_large_group_or_dense_specks(node, scattered):
    node.map = measured_map()
    node.road = np.zeros(3)
    data = np.array(node.map.data).reshape(260, 360)
    if scattered:
        data[124:138:3, 145:200:3] = 100
    else:
        data[130, 165:170] = 100
    node.map.data = data.ravel().tolist()
    node.observe()
    assert node.observation.lidar_target is not None and node.observation.target is None
    assert ('maximum 2%' if scattered else 'occupied_group_cells=5/4') in node.observation.reason


def test_survey_requires_fresh_slam_matches_and_distinct_pose_samples(node):
    node.map = measured_map(); node.scan = LaserScan(); node.scan.header.frame_id = 'laser_frame'
    ns = node.get_clock().now().nanoseconds
    for key in ('scan','map','match'):
        node.receipts[key] = (time.monotonic(),ns)
    tf = TransformStamped(); tf.header.stamp = node.get_clock().now().to_msg()
    tf.transform.rotation.w = 1.
    node.tf = Mock(); node.tf.lookup_transform.return_value = tf
    _, assumed = node.fresh_pose()
    node.fresh_pose()
    assert len(node.samples) == 1 and not node.stationary()
    assert assumed[2] == assumed[3]  # Explicit conditional planning assumption.
    node.receipts['match'] = (time.monotonic(),ns-10**9)
    with pytest.raises(ValueError,match='match'):
        node.fresh_pose()


def test_sensor_loss_after_arming_requests_stop_without_starting_plan(node):
    node.armed = True
    node.fresh_pose = Mock(side_effect=ValueError('scan 끊김'))
    node.pubs = {key:Mock() for key in ('guidance','observation','status')}
    node.tick()
    advice = json.loads(node.pubs['guidance'].publish.call_args.args[0].data)
    assert advice['stop_requested'] and not advice['stationary'] and advice['survey_only']
    assert node.future is None and node.stop_reason is not None


def test_planning_requires_stopped_rig_and_moving_invalidates_preview(node):
    node.fresh_pose = lambda: (np.zeros(3),np.zeros(4))
    node.stationary = lambda: False
    assert not node.request_plan(Trigger.Request(), Trigger.Response()).success
    node.plan_start = np.zeros(4); node.path_pub = Mock()
    node.invalidate_plan()
    assert node.plan_invalid
    assert not node.path_pub.publish.call_args.args[0].poses


def test_reference_planner_returns_whole_rig_reverse_path_on_observed_free_map(node):
    from rclpy.parameter import Parameter
    node.set_parameters([Parameter('planner_timeout',value=3.)])
    m=measured_map(); m.data=[0]*(360*260)
    target=Target(np.array([0.,0.]),0.,3.6,1.10)
    start=node.footprints.goal(np.array([-.4,0.]),0.)
    start[0]+=1.
    result=node.plan(grid_from_message(m),target,start)
    assert result.states.shape[1]==4 and len(result.states)>1
    assert np.isfinite(result.states).all()
    assert -1 in result.gears
    np.testing.assert_allclose(result.states[0],start,atol=1e-6)
    assert target.contains(node.footprints.world(result.states[-1]))
