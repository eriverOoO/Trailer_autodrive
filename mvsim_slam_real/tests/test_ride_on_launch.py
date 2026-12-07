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
    geometry = W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'
    ctx = context(field_auto='true', enable_actuation='true', require_camera='true',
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
    assert kwargs['controller_parameters'] == [{'drive_pwm': 35, 'left_steering_full_scale_deg': 14.2}]
    limits = yaml.safe_load(Path(kwargs['geometry_override']).read_text())
    assert limits['maximum_steering_angle'] == pytest.approx(math.radians(12.2))
    assert limits['forward_velocity'] == limits['reverse_velocity'] == .10

    ctx.launch_configurations['calibration_file'] = ''
    with pytest.raises(RuntimeError, match='calibration_file'):
        mod.nodes(ctx)
    ctx.launch_configurations.update(require_camera='false', enable_camera_diagnostic='false')
    with pytest.raises(RuntimeError, match='cannot enable actuation'):
        mod.nodes(ctx)
    ctx.launch_configurations['enable_actuation'] = 'false'
    assert mod.nodes(ctx) == []
    assert ('/topic_control_signal', '/parking/field_test/blocked_motor_output') in (
        base.launch_nodes.call_args.kwargs['command_remappings'])
