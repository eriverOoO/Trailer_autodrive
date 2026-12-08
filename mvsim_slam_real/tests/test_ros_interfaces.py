from pathlib import Path
from unittest.mock import patch,MagicMock
import math,json,time
import numpy as np
import pytest,yaml,rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist,TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Imu,LaserScan,PointCloud2
from std_msgs.msg import String,Bool
from interfaces_pkg.msg import MotionCommand
from ebimu_driver.node import EbimuNode
from ebimu_driver.protocol import AsciiParser
from real_vehicle_bridge.adapter import Conversion,AdapterConfig,ControlAdapter
from real_vehicle_bridge.estimator import StateEstimator
from real_vehicle_bridge.lidar import normalize_scan,LidarGateway
from serial_communication_pkg.lib.protocol_convert_func_lib import convert_serial_message
W=Path(__file__).resolve().parents[1];GEOMETRY=W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'

@pytest.fixture
def ros():
    rclpy.init();yield
    if rclpy.ok():rclpy.shutdown()

def params(**kwargs):return [Parameter(k,value=v) for k,v in kwargs.items()]
def jmsg(j):m=String();m.data=json.dumps(j);return m

def test_motion_message_protocol_and_adapter_units():
    assert MotionCommand.get_fields_and_field_types()=={'steering':'int32','left_speed':'int32','right_speed':'int32'}
    c=Conversion(AdapterConfig(.58,.45,.9,.14,.08775,1000.,-1.,1.,1.,255))
    s,l,r=c.convert(.5,.5*math.tan(.45)/.58,1.)
    assert (s,l,r)==(-7,50,50)
    s,l,r=c.convert(-.5,-.5*math.tan(.45)/.58,1.)
    assert (s,l,r)==(-7,-50,-50)
    assert c.convert(0.,0.,.1)==(-7,0,0)
    for v,w in [(0.,1.),(float('nan'),0.),(.1,float('inf'))]:
        with pytest.raises(ValueError):c.convert(v,w,.1)
    for s in [-7,0,7]:
        for speed in [-255,0,255]:assert len(convert_serial_message(s,speed,speed).rstrip('\n'))<=14
    assert convert_serial_message(-7,-255,-255)=='s-7l-255r-255\n'


def test_motor_sender_fails_if_arduino_port_does_not_open(ros):
    from serial import SerialException
    from serial_communication_pkg.serial_sender_node import SerialSenderNode

    with patch('serial.Serial', side_effect=SerialException('port unavailable')):
        with pytest.raises(RuntimeError, match='Could not open serial port'):
            SerialSenderNode()


@pytest.mark.parametrize('velocity', [-10.,-.08,-.001,.001,.08,10.])
def test_fixed_motion_pwm(velocity):
    c=Conversion(AdapterConfig(.58,math.radians(25),.9,.14,.08775))
    expected=50 if velocity>0 else -50
    assert c.convert(velocity,0.,.1)==(0,expected,expected)
    assert c.convert(0.,0.,.1)==(0,0,0)

def test_field_profile_uses_measured_duty_and_asymmetric_steering_steps():
    limit = math.radians(12.2)
    c = Conversion(AdapterConfig(.55, limit, math.radians(20.), .10, .10,
                                 drive_pwm=35, left_steering_full_scale=math.radians(14.2)))
    assert c.convert(.10, .10*math.tan(limit)/.55, 1.) == (-6, 35, 35)
    assert c.convert(0., 0., .1) == (-6, 0, 0)
    assert c.convert(-.10, .10*math.tan(limit)/.55, 2.) == (7, -35, -35)


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('velocity', [-.08, .08])
def test_25_degree_steering_steps(sign, velocity):
    g=yaml.safe_load(GEOMETRY.read_text())
    assert g['maximum_steering_angle']==pytest.approx(math.radians(25))
    for step in range(-7,8):
        c=Conversion(AdapterConfig(g['tractor_wheelbase'],g['maximum_steering_angle'],.9,.14,.08775,steering_sign=sign))
        angle=math.radians(25)*step/7
        steering,_,_=c.convert(velocity,velocity*math.tan(angle)/c.c.wheelbase,1.)
        assert steering==int(sign*step)
        assert c.convert(0.,0.,.1)==(steering,0,0)
    for degrees, expected in [(25,7),(30,7),(5,1),(6,2),(-30,-7)]:
        c=Conversion(AdapterConfig(g['tractor_wheelbase'],g['maximum_steering_angle'],.9,.14,.08775,steering_sign=sign))
        steering,_,_=c.convert(velocity,velocity*math.tan(math.radians(degrees))/c.c.wheelbase,1.)
        assert steering==int(sign*expected)

def test_two_imu_ports_offline_and_axis_units_covariance(ros):
    with patch('serial.Serial',side_effect=AssertionError('hardware access forbidden')):
        a=EbimuNode(parameter_overrides=params(port='/dev/NOT_OPEN_TRACTOR',frame_id='tractor_imu_link',output_topic='/tractor/imu/data',mounting_rpy=[0.,0.,math.pi/2]))
        b=EbimuNode(parameter_overrides=params(port='/dev/NOT_OPEN_TRAILER',frame_id='trailer_imu_link',output_topic='/trailer/imu/data',publish_orientation=False))
        try:
            s=AsciiParser().feed(b'*0,0,0,180,0,0\r\n')[0];ma=a.message(s,123);mb=b.message(s,124)
            assert ma.header.frame_id=='tractor_imu_link' and mb.header.frame_id=='trailer_imu_link'
            assert a.pub.topic_name=='/tractor/imu/data' and b.pub.topic_name=='/trailer/imu/data'
            assert abs(ma.angular_velocity.y-math.pi)<1e-8 and abs(ma.angular_velocity.x)<1e-8
            assert ma.linear_acceleration_covariance[0]==-1 and mb.orientation_covariance[0]==-1
            assert abs(sum(getattr(ma.orientation,k)**2 for k in ['x','y','z','w'])-1)<1e-8
        finally:a.destroy_node();b.destroy_node()

def test_optional_real_acceleration_schema(ros):
    p=AsciiParser(include_acceleration=True);s=p.feed(b'*0,0,0,0,0,90,0,0,1\r\n')[0]
    a=EbimuNode(parameter_overrides=params(include_acceleration=True))
    try:
        m=a.message(s,1);assert m.linear_acceleration.z==9.80665 and m.linear_acceleration_covariance[0]>0
        assert AsciiParser().feed(b'*0,0,0,0,0,90,0,0,1\r\n')==[]
    finally:a.destroy_node()

def test_quaternion_message_units_mount_and_host_timestamp(ros):
    p=AsciiParser(orientation_format='quaternion',include_acceleration=True,include_timestamp=True)
    s=p.feed(b'*0.5,-0.5,0.5,0.5,180,0,0,0,0,1,42982\r\n')[0]
    a=EbimuNode(parameter_overrides=params(orientation_format='quaternion',include_acceleration=True,include_timestamp=True,mounting_rpy=[0.,0.,math.pi/2]))
    try:
        m=a.message(s,1234567890)
        from scipy.spatial.transform import Rotation
        q=(Rotation.from_quat([.5,-.5,.5,.5])*Rotation.from_euler('z',-math.pi/2)).as_quat()
        # q and -q represent the same attitude.
        assert abs(np.dot([m.orientation.x,m.orientation.y,m.orientation.z,m.orientation.w],q))==pytest.approx(1.)
        assert np.allclose([m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z],[0,math.pi,0])
        assert m.linear_acceleration.z==9.80665 and m.linear_acceleration_covariance[0]>0
        assert (m.header.stamp.sec,m.header.stamp.nanosec)==(1,234567890)
    finally:a.destroy_node()

def test_scan_geometry_direction_timestamp_and_invalid_returns(ros):
    m=LaserScan();m.header.frame_id='raw';m.header.stamp=rclpy.clock.Clock().now().to_msg();m.angle_min=-1.;m.angle_max=1.;m.angle_increment=1.;m.range_min=.1;m.range_max=10.;m.ranges=[1.,2.,float('inf')]
    out=normalize_scan(m,'laser_frame',.2,True)
    assert list(out.ranges)==[float('inf'),2.,1.] and abs(out.angle_min+.8)<1e-6 and out.header.stamp==m.header.stamp
    m.time_increment=.01
    with pytest.raises(ValueError):normalize_scan(m,'laser_frame',reverse=True)
    m.time_increment=0.;gateway=LidarGateway();gateway.pub=MagicMock()
    try:
        gateway.receive(m);assert gateway.pub.publish.call_count==1
        gateway.receive(m);assert gateway.error=='scan timestamp stale/backward' and gateway.pub.publish.call_count==1
    finally:gateway.destroy_node()

def test_zero_range_is_no_return_opt_in(ros):
    m=LaserScan();m.header.frame_id='raw';m.angle_min=-1.;m.angle_max=1.;m.angle_increment=1.;m.range_min=.1;m.range_max=10.;m.ranges=[0.,2.,.05]
    out=normalize_scan(m,'laser_frame')
    assert math.isnan(out.ranges[0]) and out.ranges[1]==2. and math.isnan(out.ranges[2])
    out=normalize_scan(m,'laser_frame',zero_is_no_return=True)
    assert out.ranges[0]==float('inf') and out.ranges[1]==2. and math.isnan(out.ranges[2])
    gateway=LidarGateway()
    try:assert gateway.get_parameter('zero_range_is_no_return').value is False
    finally:gateway.destroy_node()

def test_adapter_preview_timeout_estop_and_hardware_disabled(ros):
    a=ControlAdapter(parameter_overrides=params(geometry_file=str(GEOMETRY)));a.pub=MagicMock();a.preview=MagicMock()
    try:
        now=a.get_clock().now().nanoseconds;a.state(jmsg({'valid':True,'state':[0.,0.,0.,0.],'stamp_ns':now}))
        imu=Imu();imu.header.stamp=a.get_clock().now().to_msg();imu.angular_velocity_covariance[0]=.001;a.imu(imu)
        cmd=Twist();cmd.linear.x=.1;a.receive(cmd);a.tick();m=a.preview.publish.call_args.args[0]
        assert m.left_speed==50 and m.right_speed==50 and a.pub.publish.call_count==0
        a.last_cmd-=1.;a.tick();assert a.preview.publish.call_args.args[0].left_speed==0
        a.receive(cmd);a.emergency(Bool(data=True));a.tick();assert a.estop and a.preview.publish.call_args.args[0].left_speed==0
        a.emergency(Bool(data=False));assert a.estop
        cmd.linear.x=float('nan');a.receive(cmd);assert a.command is None
    finally:a.destroy_node()

def test_slam_rear_axle_articulation_dynamic_state_and_loss(ros,tmp_path):
    g=yaml.safe_load(GEOMETRY.read_text());g['initial_alignment_confirmed']=True;g['trailer_bias_confirmed']=True;g['initial_articulation_rad']=.1;f=tmp_path/'geometry.yaml';f.write_text(yaml.safe_dump(g))
    node=StateEstimator(parameter_overrides=params(geometry_file=str(f)));node.pub=MagicMock()
    try:
        now=node.get_clock().now().nanoseconds
        def stamp(m,ns):m.header.stamp.sec=ns//10**9;m.header.stamp.nanosec=ns%10**9
        for i in range(13):
            m=Imu();m.header.frame_id='trailer_imu_link';stamp(m,now-120_000_000+i*10_000_000);m.angular_velocity_covariance[0]=.001;node.trailer_imu(m)
        for parent,child in [('map','odom'),('odom','base_footprint')]:
            t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child;stamp(t,now-20_000_000);t.transform.rotation.w=1.;node.buffer.set_transform(t,'offline fixture')
        m=LaserScan();m.header.frame_id='laser_frame';stamp(m,now);node.on_scan(m)
        p=PointCloud2();stamp(p,now);node.matched(p)
        grid=OccupancyGrid();grid.header.frame_id='map';stamp(grid,now);grid.info.width=10;grid.info.height=10;grid.info.resolution=.05;grid.info.origin.orientation.w=1.;grid.data=[100]+[0]*99;node.on_map(grid)
        with pytest.raises(ValueError,match='tractor IMU'):node.evaluate()
        front=Imu();front.header.frame_id='tractor_imu_link';stamp(front,now);front.angular_velocity_covariance[0]=.001;node.tractor_imu(front)
        state,ts=node.evaluate();assert np.allclose(state,[-.275,0.,0.,.1]) and ts==now-20_000_000
        node.tick();assert json.loads(node.pub.publish.call_args.args[0].data)['valid']
        node.imu_wall-=1.;node.tick();assert not json.loads(node.pub.publish.call_args.args[0].data)['valid']
    finally:node.destroy_node()

def test_map_correction_step_keeps_state_and_local_jump_does_not_latch(ros,tmp_path):
    g=yaml.safe_load(GEOMETRY.read_text());g['initial_alignment_confirmed']=True;g['trailer_bias_confirmed']=True;g['initial_articulation_rad']=.1;f=tmp_path/'geometry.yaml';f.write_text(yaml.safe_dump(g))
    node=StateEstimator(parameter_overrides=params(geometry_file=str(f)));node.pub=MagicMock()
    try:
        now=node.get_clock().now().nanoseconds
        def stamp(m,ns):m.header.stamp.sec=ns//10**9;m.header.stamp.nanosec=ns%10**9
        def edges(ns,mfo,local):
            for (parent,child),(x,y,a) in zip([('map','odom'),('odom','base_footprint')],[mfo,local]):
                t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child;stamp(t,ns);t.transform.translation.x=x;t.transform.translation.y=y;t.transform.rotation.z=math.sin(a/2);t.transform.rotation.w=math.cos(a/2);node.buffer.set_transform(t,'offline fixture')
        for i in range(13):
            m=Imu();m.header.frame_id='trailer_imu_link';stamp(m,now-120_000_000+i*10_000_000);m.angular_velocity_covariance[0]=.001;node.trailer_imu(m)
        front=Imu();front.header.frame_id='tractor_imu_link';stamp(front,now);front.angular_velocity_covariance[0]=.001;node.tractor_imu(front)
        m=LaserScan();m.header.frame_id='laser_frame';stamp(m,now);node.on_scan(m)
        p=PointCloud2();stamp(p,now);node.matched(p)
        grid=OccupancyGrid();grid.header.frame_id='map';stamp(grid,now);grid.info.width=10;grid.info.height=10;grid.info.resolution=.05;grid.info.origin.orientation.w=1.;grid.data=[100]+[0]*99;node.on_map(grid)
        # abs=1e-5: the configured trailer gyro bias (-0.0001 rad/s) adds microradians here.
        edges(now-80_000_000,(0.,0.,0.),(0.,0.,0.));state,_=node.evaluate()
        assert state[3]-state[2]==pytest.approx(.1,abs=1e-5) and np.allclose(node.map_from_odom,[0.,0.,0.])
        # Global SLAM correction: map->odom steps 0.5 m and 10 deg while the vehicle barely moves.
        step=(.5,-.2,math.radians(10.));edges(now-60_000_000,step,(.01,0.,0.));state,_=node.evaluate()
        assert state[2]==pytest.approx(step[2]) and state[3]-state[2]==pytest.approx(.1,abs=1e-5)
        assert np.allclose(node.map_from_odom,step)
        node.tick();j=json.loads(node.pub.publish.call_args.args[0].data);assert j['valid'] and np.allclose(j['map_from_odom'],step)
        # A local (odom) jump stays a fault for jump_hold_s (longer than the parking node's 1 s
        # state-loss hold, so motion becomes an emergency stop); afterwards it recovers.
        edges(now-40_000_000,step,(.40,0.,0.))
        with pytest.raises(ValueError,match='SLAM local pose jump'):node.evaluate()
        assert node.jump_until-time.monotonic()>1.
        edges(now-20_000_000,step,(.41,0.,0.))
        with pytest.raises(ValueError,match='SLAM local pose jump \\(holding\\)'):node.evaluate()
        node.jump_until=0.
        edges(now-10_000_000,step,(.42,0.,0.));state,_=node.evaluate();assert state[3]-state[2]==pytest.approx(.1,abs=1e-5)
    finally:node.destroy_node()

def test_no_return_beams_accumulate_into_detection_and_local_map(ros):
    with pytest.raises(ValueError,match='no_return_free_range'):StateEstimator(parameter_overrides=params(geometry_file=str(GEOMETRY),no_return_free_range=12.5))
    node=StateEstimator(parameter_overrides=params(geometry_file=str(GEOMETRY)));node.detection_map=MagicMock();node.local_map=MagicMock()
    try:
        now=node.get_clock().now().nanoseconds
        def stamp(m,ns):m.header.stamp.sec=ns//10**9;m.header.stamp.nanosec=ns%10**9
        # 40x40 unknown grid, origin (-2,-2); one wall cell at world x 1.0..1.1 on the beam.
        grid=OccupancyGrid();grid.header.frame_id='map';stamp(grid,now);grid.info.width=40;grid.info.height=40;grid.info.resolution=.1
        grid.info.origin.position.x=-2.;grid.info.origin.position.y=-2.;grid.info.origin.orientation.w=1.;data=[-1]*1600;data[20*40+30]=100;grid.data=data
        node.on_map(grid)
        t=TransformStamped();t.header.frame_id='map';t.child_frame_id='laser_frame';stamp(t,now);t.transform.translation.x=.02;t.transform.translation.y=.05;t.transform.rotation.w=1.;node.buffer.set_transform(t,'offline fixture')
        m=LaserScan();m.header.frame_id='laser_frame';stamp(m,now);m.angle_min=0.;m.angle_max=math.pi/2;m.angle_increment=math.pi/2;m.range_min=.1;m.range_max=12.;m.ranges=[float('inf'),float('nan')];node.on_scan(m)
        assert not node.pending_scans and len(node.free_layer)>0
        node.scan_wall-=10.;node.on_map(grid)
        for pub in (node.detection_map,node.local_map):
            row=np.array(pub.publish.call_args.args[0].data).reshape(40,40)[20]
            assert (row[21:30]==0).all() and row[30]==100 and (row[31:]==-1).all() and row[19]==-1
            assert (np.array(pub.publish.call_args.args[0].data).reshape(40,40)[21:]==-1).all()
    finally:node.destroy_node()

def test_tf_buffer_preserves_publication_rate_for_coherent_pairing(ros):
    from tf2_msgs.msg import TFMessage
    n=StateEstimator(parameter_overrides=params(geometry_file=str(GEOMETRY)))
    try:
        base=n.get_clock().now().nanoseconds
        for offset in [0,5_000_000,10_000_000]:
            a=TransformStamped();a.header.frame_id='map';a.child_frame_id='odom';a.header.stamp.sec=(base+offset)//10**9;a.header.stamp.nanosec=(base+offset)%10**9;a.transform.rotation.w=1.;a.transform.translation.x=1.
            b=TransformStamped();b.header=a.header;b.header.frame_id='odom';b.child_frame_id='base_footprint';b.transform.rotation.w=1.;b.transform.translation.x=2.
            # Avoid sharing/mutating the parent header object between TF edges.
            a.header.frame_id='map';b.header.frame_id='odom'
            import copy
            a.header=copy.deepcopy(a.header);a.header.frame_id='map'
            n.capture_tf(TFMessage(transforms=[a,b]))
        assert len(n.pose_history)==3
        assert all(np.allclose(e[1],[2.725,0.,0.]) and np.allclose(e[2],[1.725,0.,0.]) and np.allclose(e[3],[1.,0.,0.]) for e in n.pose_history)
        gyro_ns=base+7_000_000
        available=[e[0] for e in n.pose_history if e[0]<=gyro_ns and base+10_000_000-e[0]<=30_000_000]
        assert available[-1]==base+5_000_000
    finally:n.destroy_node()

def test_partial_imu_timeout_drops_old_fragment_without_device(ros):
    n=EbimuNode();n.serial=MagicMock();n.pub=MagicMock();n.serial.in_waiting=20
    try:
        n.serial.read.return_value=b'*1,2,';n.poll();assert n.parser.buffer
        n.last_byte-=1.;n.serial.read.return_value=b'3,4,5,6\r\n';n.poll();assert not n.parser.buffer and n.pub.publish.call_count==0
        n.serial.read.return_value=b'*1,2,3,4,5,6\r\n';n.poll();assert n.pub.publish.call_count==1
    finally:n.destroy_node()

def test_rplidar_missing_bins_remain_unknown(ros):
    from real_vehicle_bridge.rplidar_source import RplidarSource
    n=RplidarSource();n.pub=MagicMock()
    try:
        n.q.put((n.get_clock().now().to_msg(),.1,[(10,0.,1000.)]));n.tick();scan=n.pub.publish.call_args.args[0]
        assert sum(math.isfinite(x) for x in scan.ranges)==1
        assert sum(math.isnan(x) for x in scan.ranges)==719 and not any(math.isinf(x) for x in scan.ranges)
    finally:n.destroy_node()
