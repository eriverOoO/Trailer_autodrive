#!/usr/bin/env bash
# Record a real parking run. Start this BEFORE real_parking.launch.py so the
# emergency-stop moment is captured. Output: log/bag_<timestamp>/
set -e
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/g6_env.bash"
mkdir -p "$here/../log"
cd "$here/../log"
exec ros2 bag record -o "bag_$(date +%Y%m%d_%H%M%S)" \
  --qos-profile-overrides-path "$here/parking_bag_qos.yaml" \
  /scan /lidar_raw /scan_matched_points2 /map /tractor/localization/local_map /tractor/localization/status \
  /parking/state /parking/status /parking_vision/associations /parking/detection_map /parking_test/observation \
  /tractor/chassis_polygon /trailer/chassis_polygon \
  /topic_control_signal /parking/request_cmd_vel /parking/field_test/request_cmd_vel \
  /parking/motion_preview /parking/adapter_status /parking/planned_tractor_path /parking/emergency_stop \
  /tractor/imu/data /trailer/imu/data \
  /tf /tf_static "$@"
