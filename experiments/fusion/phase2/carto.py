"""Run the project's REAL Cartographer configuration on simulated G6 scans.

Uses cartographer_node with mvsim_slam_real_bringup/config/reference_lidar_only.lua and
cartographer_occupancy_grid_node (-resolution 0.05 -publish_period_sec 1.0), exactly as
launch/slam.launch.py. Runs with sim time; scans are replayed faster than real time.
Each run uses its own ROS_DOMAIN_ID with ROS_LOCALHOST_ONLY=1 so parallel runs and any
vehicle graph never see each other.

Run with the ROS 2 Humble system interpreter:
  source /opt/ros/humble/setup.bash && python3 phase2/carto.py RUN_DIR --which 687 --domain 181
Writes RUN_DIR/carto_<which>.npz: per-scan pose (map->base_footprint), final OccupancyGrid.
"""
from pathlib import Path
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

CONFIG = Path(__file__).resolve().parents[3] / 'mvsim_slam_real/src/mvsim_slam_real_bringup/config'


def main(run, which, domain, rate):
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    import rclpy
    from rclpy.duration import Duration
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid
    import tf2_ros

    s = np.load(Path(run) / 'sensors/sensors.npz')
    cal = json.loads(str(s['calibration']))
    scans = s['scans'] if which == '687' else s['scans_e']
    height = cal['lidar_height_m'] if which == '687' else cal['e_lidar_height_m']
    t_scan = s['scan_t'] + 1000.0   # avoid t=0 (ROS treats zero stamps as 'latest')
    angles = s['angles']

    args = ['--ros-args', '-p', 'use_sim_time:=true']
    log = open(Path(run) / f'carto_{which}.log', 'w')
    procs = [subprocess.Popen(['ros2', 'run', 'cartographer_ros', 'cartographer_node', '-configuration_directory',
                               str(CONFIG), '-configuration_basename', 'reference_lidar_only.lua', *args],
                              stdout=log, stderr=subprocess.STDOUT, start_new_session=True),
             subprocess.Popen(['ros2', 'run', 'cartographer_ros', 'cartographer_occupancy_grid_node',
                               '-resolution', '0.05', '-publish_period_sec', '1.0', *args],
                              stdout=log, stderr=subprocess.STDOUT, start_new_session=True)]
    rclpy.init()
    node = rclpy.create_node('sim_feeder', parameter_overrides=[])
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    scan_pub = node.create_publisher(LaserScan, '/scan', 50)
    static = tf2_ros.StaticTransformBroadcaster(node)
    buffer = tf2_ros.Buffer(cache_time=Duration(seconds=600))
    tf2_ros.TransformListener(buffer, node)
    last_map = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, '/map', lambda m: last_map.update(msg=m), qos)

    def stamp(t):
        return Time(seconds=float(t)).to_msg()

    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'base_footprint', 'laser_frame'
    tf.header.stamp = stamp(t_scan[0] - .5)
    tf.transform.translation.x, tf.transform.translation.z = cal['lidar_x_m'], height
    p = cal['lidar_pitch_rad'] / 2
    tf.transform.rotation.y, tf.transform.rotation.w = math.sin(p), math.cos(p)
    static.sendTransform(tf)

    def spin(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    # Give the nodes time to start; publish the clock meanwhile.
    for _ in range(80):
        clock_pub.publish(Clock(clock=stamp(t_scan[0] - .5)))
        spin(.05)
    period = 1 / (12. * rate)
    for k, t in enumerate(t_scan):
        clock_pub.publish(Clock(clock=stamp(t)))
        m = LaserScan()
        m.header.frame_id, m.header.stamp = 'laser_frame', stamp(t)
        m.angle_min, m.angle_max = float(angles[0]), float(angles[-1])
        m.angle_increment = float(angles[1] - angles[0])
        m.scan_time, m.range_min, m.range_max = 1 / 12., .15, 12.
        m.ranges = scans[k].astype(float).tolist()
        scan_pub.publish(m)
        spin(period)
    for i in range(60):   # let the final submaps / grid publish
        clock_pub.publish(Clock(clock=stamp(t_scan[-1] + .05 * (i + 1))))
        spin(.05)
    poses = np.full((len(t_scan), 3), np.nan)
    for k, t in enumerate(t_scan):
        try:
            tr = buffer.lookup_transform('map', 'base_footprint', Time(seconds=float(t)))
            q = tr.transform.rotation
            poses[k] = (tr.transform.translation.x, tr.transform.translation.y,
                        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        except Exception:
            pass
    # Optimised trajectory (consistent with the final /map); live TF above is what the real-time
    # stack used at each instant. Both are kept.
    from cartographer_ros_msgs.srv import TrajectoryQuery
    client = node.create_client(TrajectoryQuery, '/trajectory_query')
    opt = np.full((len(t_scan), 3), np.nan)
    if client.wait_for_service(timeout_sec=5.):
        fut = client.call_async(TrajectoryQuery.Request(trajectory_id=0))
        end = time.time() + 20
        while not fut.done() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if fut.done() and fut.result() is not None and len(fut.result().trajectory):
            tr = fut.result().trajectory
            ot = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in tr])
            ov = np.array([(m.pose.position.x, m.pose.position.y,
                            math.atan2(2 * (m.pose.orientation.w * m.pose.orientation.z), 1 - 2 * m.pose.orientation.z ** 2))
                           for m in tr])
            order = np.argsort(ot)
            ot, ov = ot[order], ov[order]
            inside = (t_scan >= ot[0]) & (t_scan <= ot[-1])
            yaw = np.unwrap(ov[:, 2])
            opt[inside] = np.c_[np.interp(t_scan[inside], ot, ov[:, 0]), np.interp(t_scan[inside], ot, ov[:, 1]),
                                np.interp(t_scan[inside], ot, yaw)]
    msg = last_map.get('msg')
    out = dict(pose=opt, live_pose=poses, scan_t=s['scan_t'], pose_ok=np.isfinite(opt).all(1),
               live_ok=np.isfinite(poses).all(1))
    if msg is not None:
        out.update(map=np.asarray(msg.data, np.int8).reshape(msg.info.height, msg.info.width),
                   map_origin=np.array([msg.info.origin.position.x, msg.info.origin.position.y]),
                   map_res=msg.info.resolution)
    np.savez_compressed(Path(run) / f'carto_{which}.npz', **out)
    print(json.dumps(dict(run=str(run), which=which, poses_ok=int(out['pose_ok'].sum()), live_ok=int(out['live_ok'].sum()),
                          live_vs_opt_final_m=float(np.linalg.norm(poses[-1, :2] - opt[-1, :2])) if np.isfinite(opt[-1]).all() and np.isfinite(poses[-1]).all() else None,
                          scans=len(t_scan),
                          map=None if msg is None else [msg.info.width, msg.info.height])))
    node.destroy_node()
    rclpy.shutdown()
    for pr in procs:
        os.killpg(pr.pid, signal.SIGINT)
    for pr in procs:
        try:
            pr.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(pr.pid, signal.SIGKILL)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('run', type=Path)
    p.add_argument('--which', choices=['687', '30'], default='687')
    p.add_argument('--domain', type=int, required=True)
    p.add_argument('--rate', type=float, default=3.0, help='replay speed relative to real time')
    a = p.parse_args()
    if a.domain in (0, 174):
        sys.exit('refusing a domain used by the vehicle / field replay')
    main(a.run, a.which, a.domain, a.rate)
