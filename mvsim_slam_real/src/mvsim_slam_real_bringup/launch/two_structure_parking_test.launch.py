"""Separate two-structure test; automatic search is started by a service command."""

import importlib.util
import math
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def base_launch():
    path = Path(get_package_share_directory('mvsim_slam_real_bringup'))/'launch/real_parking.launch.py'
    spec = importlib.util.spec_from_file_location('_two_structure_base_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def nodes(context):
    base = base_launch()
    value = lambda name: LaunchConfiguration(name).perform(context)
    survey = base.enabled(context, 'survey_only')
    field_auto = base.enabled(context, 'field_auto')
    actuation = base.enabled(context, 'enable_actuation')
    require_camera = (not survey if value('require_camera') == 'auto'
                      else base.enabled(context, 'require_camera'))
    if survey and actuation:
        raise RuntimeError('survey_only cannot enable actuation')
    if field_auto and (survey or base.enabled(context, 'manual_survey') or not base.enabled(context, 'start_stack')
                       or not all(base.enabled(context, name) for name in
                                  ('enable_tractor_imu', 'enable_trailer_imu', 'enable_lidar', 'enable_slam'))):
        raise RuntimeError('field_auto requires the full LiDAR/SLAM and dual-IMU automatic stack')
    # Mode 6 may drive on LiDAR alone (team decision 2026-12-08); without actuation it is the
    # motor-isolated validation below.
    if field_auto and actuation:
        if not value('arduino_port') or not Path(value('arduino_port')).exists():
            raise RuntimeError('field_auto requires a connected Arduino port')
    if base.enabled(context, 'enable_vision'):
        raise RuntimeError('Use this test camera_path/image_topic, not the legacy enable_vision launch')
    camera_aid = survey and base.enabled(context, 'survey_camera_aid')
    diagnostic = base.enabled(context, 'enable_camera_diagnostic')
    has_calibration = Path(value('calibration_file')).expanduser().is_file()
    vision_enabled = diagnostic and (not survey or require_camera or (camera_aid and has_calibration))
    if not survey and not vision_enabled and require_camera:
        raise RuntimeError('require_camera needs enable_camera_diagnostic')
    # Only a launch that requires the camera needs a measured calibration; the GUI's auto
    # parking mode uses the camera as an optional, calibration-free aid.
    if field_auto and actuation and require_camera and not has_calibration:
        raise RuntimeError('Automatic motor parking requires a measured camera–LiDAR calibration_file')
    if survey and diagnostic and require_camera and not has_calibration:
        raise RuntimeError('Camera–LiDAR hand-push requires a measured calibration_file')
    if vision_enabled and value('camera_path') and base.enabled(context, 'development_mode'):
        raise RuntimeError('Opening a camera device requires development_mode:=false; '
                           'recorded image_topic works in development mode')
    backend = value('detector_backend')
    if backend == 'auto':
        backend = 'ride_on_onnx' if value('camera_path') or require_camera or camera_aid else 'heuristic'
    if backend not in ('heuristic', 'ride_on_onnx'):
        raise RuntimeError('detector_backend must be auto, heuristic or ride_on_onnx')
    camera_parameters = {
        'require_camera': require_camera,
        'camera_object_labels': ['ride_on_car'] if backend == 'ride_on_onnx' else ['cone', 'white body'],
        'camera_min_confidence': (float(value('detector_confidence')) if backend == 'ride_on_onnx' else 0.),
    }
    if survey:
        actions = [Node(package='real_parking', executable='hand_push_survey',
                        parameters=[{**camera_parameters, 'use_camera': camera_aid,
                                     'geometry_file': value('geometry_file'),
                                     'test_params_file': value('test_params_file'),
                                     'slot_width': float(value('slot_width') or 0.)}], output='screen')]
        if vision_enabled:
            actions.append(camera_diagnostic(value, backend, optional=not require_camera))
        return actions
    parameters = [value('test_params_file'), {
        'manual_survey': ParameterValue(LaunchConfiguration('manual_survey'), value_type=bool),
        **camera_parameters,
        'allow_lidar_only_motion': ParameterValue(LaunchConfiguration('allow_lidar_only_motion'),
                                                  value_type=bool),
    }]
    if value('slot_width'):
        parameters.append({'slot_width': float(value('slot_width'))})
    if value('execute_parking'):
        parameters.append({'execute_parking': ParameterValue(LaunchConfiguration('execute_parking'), value_type=bool)})
    if value('search_steer_limit_deg'):
        parameters.append({'search_steer_limit_deg': float(value('search_steer_limit_deg'))})
    geometry_override = None
    controller_parameters = []
    command_remappings = []
    if field_auto:
        # Dec 4 field measurements: lowest measured duty (both directions). The steering
        # limit comes from controller.yaml (step 7 wheel angles) in launch_nodes.
        geometry = yaml.safe_load(Path(value('geometry_file')).read_text())
        geometry.update(forward_velocity=.10, reverse_velocity=.10,
                        steering_rate_limit=min(geometry['steering_rate_limit'], math.radians(20.)))
        path = Path(value('output_directory'))/'field_vehicle_geometry.yaml'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump(geometry))
        geometry_override = str(path)
        controller_parameters = [{'drive_pwm': 35}]
        if not actuation:
            command_remappings = [('/parking/request_cmd_vel', '/parking/field_test/request_cmd_vel'),
                                  ('/topic_control_signal', '/parking/field_test/blocked_motor_output')]
        parameters.append({'field_auto': True, 'execute_parking': True, 'detection_only': False,
                           'search_speed': .10, 'parking_speed_factor': 2., 'parking_stop_policy': 'legacy',
                           'search_stop_on_unknown': True, 'beam_gap_filling': False,
                           'pair_bay_unknown_as_free': False, 'search_steer_limit_deg': 0.})
    if base.enabled(context, 'start_stack'):
        actions = base.launch_nodes(context, parking_executable='two_structure_parking_test',
                                    parking_parameters=parameters, geometry_override=geometry_override,
                                    controller_parameters=controller_parameters,
                                    command_remappings=command_remappings,
                                    local_slam_only=field_auto)
    else:
        share = Path(get_package_share_directory('mvsim_slam_real_bringup'))
        actions = [Node(package='real_parking', executable='two_structure_parking_test',
                        parameters=[str(share/'config/parking.yaml'), *parameters,
                                    {'world_file': value('geometry_file'),
                                     'blocked_debug_directory': value('output_directory')}],
                        output='screen')]
    if base.enabled(context, 'start_g6_driver'):
        if base.enabled(context, 'development_mode'):
            raise RuntimeError('G6 hardware requires development_mode:=false')
        if not base.enabled(context, 'start_stack'):
            raise RuntimeError('start_stack:=false uses the already running /scan driver')
        if value('lidar_driver') != 'external':
            raise RuntimeError('start_g6_driver uses lidar_driver:=external and /lidar_raw gateway')
        port = value('lidar_port')
        if not port or port in [value(name) for name in ('tractor_imu_port', 'trailer_imu_port', 'arduino_port')]:
            raise RuntimeError('G6 needs an explicit port distinct from IMU and Arduino ports')
        share = Path(get_package_share_directory('mvsim_slam_real_bringup'))
        actions.append(GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share/'launch/g6_lidar.launch.py')),
            launch_arguments={'lidar_port': port, 'scan_topic': '/lidar_raw',
                              'enable_rviz': 'false'}.items())]))
    if vision_enabled:
        # Mode 6 drives on LiDAR alone: a missing model or runtime only skips the camera aid.
        actions.append(camera_diagnostic(value, backend, optional=not require_camera))
    return actions


def camera_diagnostic(value, backend, optional=False):
    share = Path(get_package_share_directory('mvsim_slam_real_bringup'))
    arguments = {name: value(name) for name in
                 ('camera_path', 'image_topic', 'calibration_file', 'detector_params',
                  'detector_model', 'detector_confidence', 'vision_python', 'image_reliability')}
    arguments['detector_backend'] = backend
    arguments['optional_camera'] = 'true' if optional else 'false'
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share/'launch/parking_vision_diagnostic.launch.py')),
        launch_arguments=arguments.items())])


def generate_launch_description():
    share = Path(get_package_share_directory('mvsim_slam_real_bringup'))
    # Reuse standard port/geometry/actuation arguments and all their hardware guards.
    arguments = [action for action in base_launch().generate_launch_description().entities
                 if isinstance(action, DeclareLaunchArgument)]
    arguments += [DeclareLaunchArgument(name, default_value=default) for name, default in {
        'test_params_file': str(share/'config/two_structure_test.yaml'),
        'survey_only': 'false',  # Existing live /map, /scan, camera; no IMU or control stack.
        'field_auto': 'false',
        'survey_camera_aid': 'false',
        'slot_width': '',  # Empty retains the YAML depth; optional launch override in metres.
        'execute_parking': '',  # Empty retains the controller YAML setting.
        'search_steer_limit_deg': '',  # Zero requests straight steering during the search.
        'manual_survey': 'false',
        'require_camera': 'auto',  # Required by default outside the sensor-only survey.
        'enable_camera_diagnostic': 'true',
        # Test stage only; effective together with require_camera:=false.
        'allow_lidar_only_motion': 'false',
        'start_stack': 'true',
        'start_g6_driver': 'false',
        'image_topic': '/parking_vision/image_raw',
        'calibration_file': '',
        'detector_params': '',
        'detector_backend': 'auto',  # Camera modes use the trained ride-on detector.
        'detector_model': '',  # Diagnostic launch resolves the prepared model/runtime.
        'detector_confidence': '0.65',
        'vision_python': '',
        'image_reliability': 'auto',
    }.items()]
    return LaunchDescription(arguments+[OpaqueFunction(function=nodes)])
