"""Check that camera parking selects the learned backend and its isolated Python."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml
from launch import LaunchContext

W=Path(__file__).resolve().parents[1]


def module(name):
    spec=importlib.util.spec_from_file_location(name,W/'src/mvsim_slam_real_bringup/launch'/f'{name}.launch.py')
    result=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def context(**kwargs):
    result=LaunchContext()
    result.launch_configurations.update(kwargs)
    return result


def test_vision_prefix_preserves_virtualenv_symlink_path(tmp_path,monkeypatch):
    mod=module('parking_vision_diagnostic')
    model=tmp_path/'ride_on.onnx';model.write_bytes(b'model checked by node')
    interpreter=tmp_path/'runtime_python';interpreter.symlink_to('/usr/bin/python3')
    mod.Node=Mock(side_effect=lambda **kwargs:kwargs)
    actions=mod.nodes(context(camera_path='',image_topic='/replay/image',scan_topic='/replay/scan',
        detector_params='',calibration_file='',detector_backend='ride_on_onnx',
        detector_model=str(model),vision_python=str(interpreter),detector_confidence='.65'))
    diagnostic=actions[0]
    assert diagnostic['prefix']==[str(interpreter)]
    assert diagnostic['parameters'][0]['detector_backend']=='ride_on_onnx'
    assert diagnostic['parameters'][0]['detector_model']==str(model)
    assert diagnostic['parameters'][0]['reliable_image'] is True


def test_missing_learned_model_does_not_start_a_heuristic_node(tmp_path):
    mod=module('parking_vision_diagnostic')
    with pytest.raises(RuntimeError,match='ONNX model missing'):
        mod.nodes(context(camera_path='',image_topic='/replay/image',scan_topic='/replay/scan',
            detector_params='',calibration_file='',detector_backend='ride_on_onnx',
            detector_model=str(tmp_path/'missing.onnx'),vision_python='/usr/bin/python3'))


def test_missing_optional_vision_model_leaves_lidar_running(tmp_path):
    mod=module('parking_vision_diagnostic')
    actions=mod.nodes(context(camera_path='', image_topic='/image', scan_topic='/scan',
        detector_params='', calibration_file='', detector_backend='ride_on_onnx',
        detector_model=str(tmp_path/'missing.onnx'), vision_python='/usr/bin/python3',
        optional_camera='true'))
    assert len(actions)==1 and isinstance(actions[0],mod.LogInfo)


@pytest.mark.parametrize('require,camera_path,backend,labels,execute,steering,vision', [
    ('true','','ride_on_onnx',['ride_on_car'],'false','0.0','true'),
    ('true','','ride_on_onnx',['ride_on_car'],'true','0.0','true'),
    ('false','/dev/NOT_OPENED','ride_on_onnx',['ride_on_car'],'','','true'),
    ('false','','heuristic',['cone','white body'],'false','0.0','false')])
def test_parking_launch_applies_detector_and_execution_settings(
        monkeypatch, require, camera_path, backend, labels, execute, steering, vision):
    mod=module('two_structure_parking_test')
    base=SimpleNamespace(enabled=lambda ctx,name:ctx.launch_configurations.get(name,'false')=='true',
                         launch_nodes=Mock(return_value=[]))
    monkeypatch.setattr(mod,'base_launch',lambda:base)
    ctx=context(enable_vision='false',development_mode='false',require_camera=require,
        camera_path=camera_path,detector_backend='auto',detector_confidence='.65',
        test_params_file='/not/read/in/unit/test.yaml',manual_survey='true',allow_lidar_only_motion='false',
        slot_width='',execute_parking=execute,search_steer_limit_deg=steering,enable_camera_diagnostic=vision,
        start_stack='true',start_g6_driver='false',image_topic='/replay/image',
        calibration_file='',detector_params='',detector_model='',vision_python='',image_reliability='auto')
    actions=mod.nodes(ctx)
    parameter_sources=base.launch_nodes.call_args.kwargs['parking_parameters']
    parameters=parameter_sources[1]
    assert parameters['camera_object_labels']==labels
    assert parameters['camera_min_confidence']==(.65 if backend=='ride_on_onnx' else 0.)
    overrides = {key: value for source in parameter_sources[2:] for key, value in source.items()}
    if execute:
        assert overrides['execute_parking'].evaluate(ctx) == (execute == 'true')
    else:
        assert 'execute_parking' not in overrides
    assert overrides.get('search_steer_limit_deg') == (0.0 if steering else None)
    assert bool(actions) == (vision == 'true')


def test_fused_survey_launch_starts_only_camera_diagnostic_and_observation(monkeypatch, tmp_path):
    mod=module('two_structure_parking_test')
    base=SimpleNamespace(enabled=lambda ctx,name:ctx.launch_configurations.get(name,'false')=='true',
                         launch_nodes=Mock())
    monkeypatch.setattr(mod,'base_launch',lambda:base)
    monkeypatch.setattr(mod,'Node',lambda **kwargs:kwargs)
    diagnostic=Mock(return_value='camera diagnostic')
    monkeypatch.setattr(mod,'camera_diagnostic',diagnostic)
    calibration=tmp_path/'measured.json'
    calibration.write_text('{}')
    ctx=context(survey_only='true',require_camera='true',enable_camera_diagnostic='true',
                camera_path='',calibration_file=str(calibration),detector_backend='auto',
                detector_confidence='.7',geometry_file='/geometry.yaml',
                test_params_file='/test.yaml',slot_width='')
    survey, camera=mod.nodes(ctx)
    assert survey['executable']=='hand_push_survey' and camera=='camera diagnostic'
    assert survey['parameters'][0]['require_camera'] is True
    assert survey['parameters'][0]['camera_min_confidence']==.7
    assert diagnostic.call_args.args[1]=='ride_on_onnx'
    base.launch_nodes.assert_not_called()
    ctx.launch_configurations['calibration_file']=''
    with pytest.raises(RuntimeError,match='calibration_file'):
        mod.nodes(ctx)
    ctx.launch_configurations['require_camera']='auto'
    survey,=mod.nodes(ctx)
    assert survey['parameters'][0]['require_camera'] is False


def test_survey_camera_aid_can_launch_without_a_camera_file(monkeypatch):
    mod=module('two_structure_parking_test')
    base=SimpleNamespace(enabled=lambda ctx,name:ctx.launch_configurations.get(name,'false')=='true')
    monkeypatch.setattr(mod,'base_launch',lambda:base)
    monkeypatch.setattr(mod,'Node',lambda **kwargs:kwargs)
    ctx=context(survey_only='true',require_camera='false',survey_camera_aid='true',enable_camera_diagnostic='true',
                camera_path='',calibration_file='',detector_backend='auto',detector_confidence='.65',
                geometry_file='/geometry.yaml',test_params_file='/test.yaml',slot_width='')
    survey,=mod.nodes(ctx)
    assert survey['parameters'][0]['use_camera'] is True
    assert survey['parameters'][0]['require_camera'] is False


def test_field_parking_routes_only_calibrated_motor_mode_to_arduino(monkeypatch, tmp_path):
    mod = module('two_structure_parking_test')
    base = SimpleNamespace(enabled=lambda ctx, name: ctx.launch_configurations.get(name) == 'true',
                           launch_nodes=Mock(side_effect=lambda *args, **kwargs: []))
    monkeypatch.setattr(mod, 'base_launch', lambda: base)
    monkeypatch.setattr(mod, 'camera_diagnostic', lambda *args, **kwargs: 'camera diagnostic')
    calibration = tmp_path/'measured.json'
    calibration.write_text('{}')
    arduino = tmp_path/'arduino'
    arduino.write_text('')
    geometry = W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'
    ctx = context(field_auto='true', enable_actuation='true', require_camera='true', arduino_port=str(arduino),
                  calibration_file=str(calibration), enable_camera_diagnostic='true',
                  start_stack='true', enable_lidar='true', enable_slam='true',
                  enable_tractor_imu='true', enable_trailer_imu='true',
                  geometry_file=str(geometry), output_directory=str(tmp_path),
                  camera_path='', detector_backend='auto', detector_confidence='.65',
                  test_params_file='/test.yaml', slot_width='', execute_parking='true',
                  search_steer_limit_deg='0.0', allow_lidar_only_motion='false',
                  manual_survey='false')
    assert mod.nodes(ctx) == ['camera diagnostic']
    kwargs = base.launch_nodes.call_args.kwargs
    assert kwargs['command_remappings'] == []
    assert kwargs['parking_parameters'][-1]['field_auto'] is True
    # The steering cap comes from controller.yaml in launch_nodes (see the planner limit test).
    assert kwargs['controller_parameters'] == [{'drive_pwm': 35}]
    limits = yaml.safe_load(Path(kwargs['geometry_override']).read_text())
    assert limits['steering_rate_limit'] == pytest.approx(math.radians(20.))
    assert limits['forward_velocity'] == limits['reverse_velocity'] == .10

    ctx.launch_configurations['calibration_file'] = ''
    with pytest.raises(RuntimeError, match='calibration_file'):
        mod.nodes(ctx)
    # LiDAR-only mode 6 may drive (2026-12-08 decision) but needs a connected Arduino.
    ctx.launch_configurations.update(require_camera='false', enable_camera_diagnostic='false',
                                     arduino_port='')
    with pytest.raises(RuntimeError, match='Arduino port'):
        mod.nodes(ctx)
    ctx.launch_configurations['arduino_port'] = str(arduino)
    assert mod.nodes(ctx) == []
    assert base.launch_nodes.call_args.kwargs['command_remappings'] == []
    ctx.launch_configurations['enable_actuation'] = 'false'
    assert mod.nodes(ctx) == []
    assert ('/topic_control_signal', '/parking/field_test/blocked_motor_output') in (
        base.launch_nodes.call_args.kwargs['command_remappings'])


def confirmed(data):
    # Unit fixture only: pretend the measured confirmations exist so the SLAM choice is reached.
    if isinstance(data,dict):
        for key in ('geometry_confirmed','initial_alignment_confirmed','trailer_bias_confirmed'):data[key]=True
        params=data.get('control_adapter',{}).get('ros__parameters')
        if params is not None:params['motor_scale_confirmed']=params['polarity_confirmed']=True
    return data


@pytest.mark.parametrize('local_only,actuation', [(False,False), (True,False), (False,True)])
@pytest.mark.parametrize('fusion', ['false', 'true'])
def test_field_auto_runs_cartographer_without_global_optimization(monkeypatch, tmp_path, local_only, actuation, fusion):
    mod=module('real_parking')
    monkeypatch.setattr(mod,'get_package_share_directory',lambda name:str(W/'src/mvsim_slam_real_bringup'))
    monkeypatch.setattr(mod,'Node',lambda **kwargs:kwargs)
    ctx=context(development_mode='false' if actuation else 'true',enable_actuation='true' if actuation else 'false',enable_lidar='false',lidar_driver='external',
        enable_tractor_imu='true',enable_trailer_imu='false',enable_slam='true',enable_vision='false',
        enable_imu_fusion=fusion,enable_rviz='false',lidar_port='',tractor_imu_port='/dev/NOT_OPENED_IMU',trailer_imu_port='',arduino_port='/dev/NOT_OPENED_ARDUINO',
        geometry_file=str(W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'),output_directory=str(tmp_path))
    if actuation:monkeypatch.setattr(mod.yaml,'safe_load',lambda text,real=mod.yaml.safe_load:confirmed(real(text)))
    nodes=mod.launch_nodes(ctx,local_slam_only=local_only)
    lua=next(n for n in nodes if isinstance(n,dict) and n.get('executable')=='cartographer_node')['arguments'][-1]
    variant='imu_optional' if fusion=='true' else 'lidar_only'
    local=local_only or actuation
    assert lua==('field_' if local else 'reference_')+variant+'.lua'
    text=(W/'src/mvsim_slam_real_bringup/config'/lua).read_text()
    assert ('POSE_GRAPH.optimize_every_n_nodes = 0' in text.splitlines()) == local
    if local:assert f'include "reference_{variant}.lua"' in text


def test_field_auto_launch_requests_local_slam_only(monkeypatch, tmp_path):
    mod=module('two_structure_parking_test')
    calls=[]
    def launch_nodes(context,**kwargs):calls.append(kwargs);return []
    base=SimpleNamespace(enabled=lambda ctx,name:ctx.launch_configurations.get(name,'false')=='true',launch_nodes=launch_nodes)
    monkeypatch.setattr(mod,'base_launch',lambda:base)
    common=dict(enable_vision='false',development_mode='false',require_camera='false',camera_path='',
        detector_backend='auto',detector_confidence='.65',test_params_file='/not/read/in/unit/test.yaml',
        manual_survey='false',allow_lidar_only_motion='false',slot_width='',execute_parking='',
        search_steer_limit_deg='',enable_camera_diagnostic='false',start_stack='true',start_g6_driver='false',
        image_topic='/replay/image',calibration_file='',detector_params='',detector_model='',vision_python='',
        image_reliability='auto',geometry_file=str(W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'),
        output_directory=str(tmp_path),enable_actuation='false',enable_tractor_imu='true',
        enable_trailer_imu='true',enable_lidar='true',enable_slam='true')
    mod.nodes(context(**common,field_auto='true'));mod.nodes(context(**common,field_auto='false'))
    assert [c['local_slam_only'] for c in calls]==[True,False]
    # A camera configured in mode 6 is only an aid: a missing model/runtime must not abort the launch.
    seen=[]
    monkeypatch.setattr(mod,'camera_diagnostic',lambda value,backend,optional=False:seen.append(optional) or [])
    mod.nodes(context(**{**common,'enable_camera_diagnostic':'true','camera_path':'/dev/video0'},field_auto='true'))
    assert seen==[True]


def test_map_frame_stop_is_armed_only_when_launch_fixes_map_to_odom(monkeypatch, tmp_path):
    mod=module('real_parking')
    monkeypatch.setattr(mod,'get_package_share_directory',lambda name:str(W/'src/mvsim_slam_real_bringup'))
    monkeypatch.setattr(mod,'Node',lambda **kwargs:kwargs)
    def fixed(**overrides):
        return context(**{**dict(development_mode='true',enable_actuation='false',enable_lidar='false',lidar_driver='external',
            enable_tractor_imu='false',enable_trailer_imu='false',enable_slam='true',enable_vision='false',
            enable_imu_fusion='false',enable_rviz='false',lidar_port='',tractor_imu_port='',trailer_imu_port='',arduino_port='',
            geometry_file=str(W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'),output_directory=str(tmp_path)),**overrides})
    def flag(ctx,local_slam_only=False):
        node=next(n for n in mod.launch_nodes(ctx,local_slam_only=local_slam_only)
                  if isinstance(n,dict) and n.get('executable')=='auto_parking')
        return next(p['fixed_map_frame'] for p in node['parameters'] if isinstance(p,dict) and 'fixed_map_frame' in p)
    assert flag(fixed())==False                         # plan-only run: reference lua, global SLAM on
    assert flag(fixed(),local_slam_only=True)==True     # field lua
    assert flag(fixed(enable_slam='false'))==True


def test_planner_steering_limit_matches_what_the_actuator_reaches(monkeypatch, tmp_path):
    import math, yaml
    mod=module('real_parking')
    monkeypatch.setattr(mod,'get_package_share_directory',lambda name:str(W/'src/mvsim_slam_real_bringup'))
    monkeypatch.setattr(mod,'Node',lambda **kwargs:kwargs)
    ctx=context(development_mode='true',enable_actuation='false',enable_lidar='false',lidar_driver='external',
        enable_tractor_imu='false',enable_trailer_imu='false',enable_slam='false',enable_vision='false',
        enable_imu_fusion='false',enable_rviz='false',lidar_port='',tractor_imu_port='',trailer_imu_port='',arduino_port='',
        geometry_file=str(W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'),output_directory=str(tmp_path))
    nodes=[n for n in mod.launch_nodes(ctx) if isinstance(n,dict)]
    files={n['executable']:next(p['geometry_file'] if 'geometry_file' in p else p['world_file']
           for p in n['parameters'] if isinstance(p,dict) and ({'geometry_file','world_file'}&p.keys())) for n in nodes
           if n['executable'] in ('control_adapter','auto_parking')}
    assert files['control_adapter']==files['auto_parking']
    limit=yaml.safe_load(open(files['auto_parking']))['maximum_steering_angle']
    assert limit==pytest.approx(math.radians(12.2))
    controller=yaml.safe_load((W/'src/mvsim_slam_real_bringup/config/controller.yaml').read_text())['control_adapter']['ros__parameters']
    from real_vehicle_bridge.adapter import AdapterConfig,Conversion
    c=Conversion(AdapterConfig(.55,limit,10.,.1,.1,steering_sign=-1.,
        left_steering_full_scale=math.radians(controller['left_steering_full_scale_deg']),
        right_steering_full_scale=math.radians(controller['right_steering_full_scale_deg'])))
    for sign,full in ((1.,14.2),(-1.,12.2)):
        step,_,_=c.convert(.1,.1*math.tan(sign*limit)/.55,1.)
        # The step sent reproduces the planned 12.2 deg to within one step (~2 deg).
        assert abs(abs(step)/7*full-12.2) <= full/14
