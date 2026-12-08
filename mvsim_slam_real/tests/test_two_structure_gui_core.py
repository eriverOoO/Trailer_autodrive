"""Test-window logic without a display: launch arguments, explanations, map rendering."""

import importlib.util
from pathlib import Path
import py_compile
import sys

import numpy as np
import pytest

W = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('two_structure_gui_core', W/'tools/two_structure_gui_core.py')
core = importlib.util.module_from_spec(spec)
spec.loader.exec_module(core)
sys.path.insert(0, str(W/'src/real_parking'))

BASE = dict(core.DEFAULT_SETTINGS, lidar_port='/dev/lidar_g6', tractor_imu_port='/dev/imu_tractor',
            trailer_imu_port='/dev/imu_trailer')


def args(**kwargs):
    return dict(a.split(':=', 1) for a in core.launch_arguments(dict(BASE, **kwargs)))


def test_only_hand_push_and_auto_parking_modes_remain():
    assert set(core.MODES) == {'survey_manual', 'lidar_field_auto'}
    assert core.DEFAULT_SETTINGS['mode'] == 'lidar_field_auto'
    for mode, (label, _) in core.MODES.items():
        assert core.MODE_BY_LABEL[label] == mode
    assert core.primary_action('survey_manual') == ('start_parking', '정지 후 참고 경로 계획')
    assert core.primary_action('lidar_field_auto') == ('start_search', '자동 주차 시작')
    assert core.launch_arguments({k: v for k, v in BASE.items() if k != 'mode'})


@pytest.mark.parametrize('camera', [False, True])
def test_auto_parking_drives_on_lidar_and_imu_with_an_optional_camera_aid(camera):
    values = args(mode='lidar_field_auto', camera_path='/dev/video0' if camera else '', calibration_file='',
                  enable_actuation=True, arduino_port='/dev/ttyACM0')
    assert values['development_mode'] == 'false' and values['start_g6_driver'] == 'true'
    assert values['field_auto'] == values['execute_parking'] == values['enable_actuation'] == 'true'
    assert values['arduino_port'] == '/dev/ttyACM0' and values['search_steer_limit_deg'] == '0.0'
    assert values['require_camera'] == 'false' and values['allow_lidar_only_motion'] == 'true'
    assert 'manual_survey' not in values and 'calibration_file' not in values
    if camera:
        # No calibration file: the camera runs only as the calibration-free aid, and
        # detections below detector_confidence are dropped before they count as sightings.
        assert values['camera_path'] == '/dev/video0'
        assert values['detector_backend'] == 'ride_on_onnx' and values['detector_confidence'] == '0.65'
        assert values.get('enable_camera_diagnostic', 'true') == 'true'
    else:
        assert values['enable_camera_diagnostic'] == 'false'
        assert not {'camera_path', 'detector_backend'} & values.keys()


def test_preview_and_mismatched_start_cannot_send_commands():
    from types import SimpleNamespace
    sys.path.insert(0, str(W/'tools'))
    import two_structure_test_gui as gui
    calls, responses = [], []
    window = object.__new__(gui.TestWindow)
    window.preview = True
    window.ros = SimpleNamespace(call=lambda *args: calls.append(args))
    window.fields = {'response': SimpleNamespace(config=lambda **kw: responses.append(kw))}
    window.running_settings = {'mode': 'survey_manual'}
    window.service('stop')
    window.service('start_parking')
    assert calls == []
    window.preview = False
    window.service('start_search')
    assert calls == [] and '맞지 않는' in responses[-1]['text']
    # Dispatch uses the launched mode, even if displayed settings were changed externally.
    window.current_settings = lambda: {'mode': 'lidar_field_auto'}
    window.start_action()
    assert calls[-1][0] == 'start_parking'


def test_gui_service_client_does_not_count_as_running_stack():
    from types import SimpleNamespace
    sys.path.insert(0,str(W/'tools'))
    from two_structure_test_gui import RosLink
    link = object.__new__(RosLink)
    link.clients = {'start_search': SimpleNamespace(service_is_ready=lambda: False)}
    assert not link.stack_running()
    link.clients['start_search'].service_is_ready = lambda: True
    assert link.stack_running()


def test_hand_push_stop_alert_uses_fresh_status_and_rings_once():
    from types import SimpleNamespace
    from unittest.mock import Mock
    sys.path.insert(0, str(W/'tools'))
    import two_structure_test_gui as gui
    window = object.__new__(gui.TestWindow)
    window.hand_push_stop_alerted = False
    window.root = SimpleNamespace(bell=Mock())
    stage = Mock()
    window.fields = {'stage': stage}
    window.show_hand_push_stage(None)
    assert '공간 확인 중' in stage.config.call_args.kwargs['text']
    window.show_hand_push_stage({'hand_push_remaining_m': .32})
    assert '0.32 m' in stage.config.call_args.kwargs['text']
    window.root.bell.assert_not_called()
    for remaining in (0., -.05):
        window.show_hand_push_stage({'hand_push_remaining_m': remaining})
    assert '지금 멈추세요' in stage.config.call_args.kwargs['text']
    window.root.bell.assert_called_once()


def test_motors_off_by_default_and_need_arduino_when_enabled():
    assert args(mode='lidar_field_auto')['enable_actuation'] == 'false'
    with pytest.raises(ValueError, match='arduino_port'):
        args(mode='lidar_field_auto', enable_actuation=True)
    auto = args(mode='lidar_field_auto', enable_actuation=True, arduino_port='/dev/ttyACM0')
    assert auto['enable_actuation'] == 'true' and auto['arduino_port'] == '/dev/ttyACM0'


@pytest.mark.parametrize('settings', [{'lidar_port': ''}, {'mode': 'camera_auto'}, {'slot_width': 'abc'},
                                      {'slot_width': '9'}, {'mode': 'nope'}])
def test_invalid_settings_rejected(settings):
    with pytest.raises(ValueError):
        core.launch_arguments(dict(BASE, **settings))


def test_shell_command_quotes_arguments():
    command = core.launch_shell('/home/a b/ws', core.launch_arguments(dict(BASE, slot_width='1.2')))
    assert "cd '/home/a b/ws'" in command and 'two_structure_parking_test.launch.py' in command
    assert 'slot_width:=1.200' in command


def test_camera_model_override_and_bad_confidence():
    values=args(mode='lidar_field_auto',camera_path='/dev/video0',
                detector_model='/models/custom.onnx',detector_confidence='.7')
    assert values['detector_model']=='/models/custom.onnx' and values['detector_confidence']=='0.7'
    for confidence in ['nan','0','1','invalid']:
        with pytest.raises(ValueError):
            args(mode='lidar_field_auto',camera_path='/dev/video0',detector_confidence=confidence)


def test_camera_model_choices_use_separate_models_and_ignore_selection_without_camera(tmp_path):
    camera = dict(mode='lidar_field_auto', camera_path='/dev/video0',
                  workspace=str(tmp_path/'parking workspace'))
    assert 'detector_model' not in args(**camera, detector_model=core.ORIGINAL_DETECTOR)
    wheels = args(**camera, detector_model=core.WHEELS_DETECTOR)
    assert Path(wheels['detector_model']) == tmp_path/'artifacts/ride_on_detector/ride_on_yolo11n_wheels.onnx'
    assert args(mode='lidar_field_auto', detector_model=core.WHEELS_DETECTOR).get('detector_model') is None
    camera['camera_path'] = ''
    assert 'detector_model' not in args(**camera, detector_model=core.WHEELS_DETECTOR)


def test_explanations_cover_real_detection_reasons():
    from dataclasses import replace
    from real_parking.two_structure_gap import PairConfig, observe_two_structure_gap
    from tractor_parking_perception import planning_grid
    data = np.zeros((260, 360), dtype=np.int16)
    data[120:136, 120:140] = 100
    data[120:136, 206:226] = 100
    grid = planning_grid(data, .05, [-5., -5., 0.])
    road = np.zeros(3)
    reasons = [observe_two_structure_gap(grid, road, PairConfig(), require_camera=False).reason,
               observe_two_structure_gap(grid, road, PairConfig()).reason,
               observe_two_structure_gap(grid, road, replace(PairConfig(), min_gap_length=4.)).reason]
    grid.data[125:145, 160:190] = -1
    reasons.append(observe_two_structure_gap(grid, road, require_camera=False).reason)
    grid.data[:] = 0
    reasons.append(observe_two_structure_gap(grid, road).reason)
    for reason in reasons:
        summary, _ = core.explain(reason)
        assert summary != reason, reason  # every one has a Korean explanation
    assert '0' in core.explain(reasons[-1])[0]


def test_unknown_text_passes_through():
    assert core.explain('something new') == ('something new', '')


def test_render_view_keeps_thin_walls_and_y_up():
    data = np.full((100, 200), -1, dtype=np.int16)   # 10 x 5 m map, origin (-5, -5)
    data[0, :] = 100                                  # one-cell wall along the bottom edge (y = -5)
    data[99, 150] = 0                                 # one free cell at the top
    rgb, view = core.render_view(data, .05, [-5., -5., 0.], [0., -2.5], 20., 100)
    assert rgb.shape == (100, 100, 3) and view.mpp == pytest.approx(.2)
    (px, py), = view.pixel([[0., -4.99]])
    assert (rgb[int(py), int(px)] == core.COLORS[core.OCCUPIED]).all()   # wall survives 4x reduction
    assert (rgb[5, 50] == core.COLORS[core.OUTSIDE]).all()               # beyond the map
    assert (rgb[int(view.pixel([[0., -2.]])[0, 1]), 50] == core.COLORS[core.UNKNOWN]).all()
    assert core.ppm(rgb).startswith(b'P6 100 100 255 ')


def test_render_view_handles_origin_yaw():
    data = np.zeros((40, 40), dtype=np.int16)
    data[0:4, 30:34] = 100                            # grid +x end, rotated 90 deg -> world +y
    rgb, view = core.render_view(data, .05, [0., 0., np.pi/2], [0., 0.], 4., 200)
    (px, py), = view.pixel([[-.1, 1.6]])
    assert (rgb[int(py), int(px)] == core.COLORS[core.OCCUPIED]).all()


def test_map_view_pixel_is_centred_and_y_up():
    view = core.MapView([1., 2.], 10., 100)
    assert view.pixel([[1., 2.], [6., 7.]]).tolist() == [[50., 50.], [100., 0.]]


def test_gui_script_compiles():
    py_compile.compile(str(W/'tools/two_structure_test_gui.py'), doraise=True)


@pytest.mark.skipif(not sys.platform.startswith('linux'), reason='prctl is Linux only')
def test_launch_child_is_stopped_when_the_window_process_dies(tmp_path):
    import os
    import subprocess
    import time
    parent = tmp_path/'parent.py'
    parent.write_text(
        'import subprocess, sys\n'
        f'sys.path.insert(0, {str(W/"tools")!r})\n'
        'import two_structure_test_gui as gui\n'
        'child = subprocess.Popen(["sleep", "30"], preexec_fn=gui.child_setup)\n'
        'print(child.pid, flush=True)\n')
    pid = int(subprocess.run([sys.executable, str(parent)], capture_output=True, text=True, check=True).stdout)
    for _ in range(50):
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            break
        time.sleep(.05)
    else:
        os.kill(pid, 9)
        pytest.fail('launch child survived its parent')


def test_placement_guide_has_height_clearance_and_camera_aid():
    height = core.lidar_height(W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml')
    assert height == pytest.approx(.687)
    auto = core.placement_guide('lidar_field_auto', height)
    assert '0.69 m' in auto and '차체 여유 0.18 m' in auto
    assert '보정 파일은 필요 없습니다' in auto and '신뢰도가 낮은 인식은 자동으로 버리고' in auto
    assert 'LiDAR 스캔 높이보다' in core.placement_guide('lidar_field_auto', None)
    manual = core.placement_guide('survey_manual', height)
    assert '손밀기' in manual and '모터 구동은 꺼져 있습니다' in manual


def test_uncalibrated_hand_push_uses_existing_sensors_without_actuation():
    values = args(mode='survey_manual', camera_path='', calibration_file='',
                  tractor_imu_port='', trailer_imu_port='')
    assert values['survey_only'] == 'true'
    assert values['start_stack'] == values['start_g6_driver'] == values['enable_actuation'] == 'false'
    assert values['require_camera'] == 'false'
    with pytest.raises(ValueError, match='모터'):
        args(mode='survey_manual', enable_actuation=True)


def test_camera_aid_is_optional_and_reuses_live_slam():
    values = args(mode='survey_manual', calibration_file='/measured.json', camera_path='',
                  tractor_imu_port='', trailer_imu_port='')
    assert values['survey_only'] == values['survey_camera_aid'] == 'true'
    assert values['require_camera'] == 'false'
    assert values['detector_backend'] == 'ride_on_onnx'
    assert values['calibration_file'] == '/measured.json'
    assert values['start_stack'] == values['start_g6_driver'] == values['enable_actuation'] == 'false'
    # Without a measured calibration the hand-push camera stays off, even with a device path.
    plain = args(mode='survey_manual', calibration_file='', camera_path='/dev/video0')
    assert 'survey_camera_aid' not in plain and plain['enable_camera_diagnostic'] == 'false'
    assert not {'calibration_file', 'camera_path'} & plain.keys()


def test_fault_stop_is_never_shown_as_a_ready_or_planning_stop():
    fault = dict(state='stop', reason='scan 수신 대기/끊김 · 멈추고 확인하세요', stop_requested=True,
                 stationary=True, survey_only=True, pass_stop=False, preview_state='PREVIEW_READY',
                 stop_kind='fault')
    text, colour, alarm = core.manual_guidance_status(fault)
    assert '경로' not in text and alarm and colour == '#b03a2e'
    passed = dict(fault, reason='라이다 공간 확인 · 통과 위치 도달 (트레일러 직선 가정)', stop_kind='pass',
                  pass_stop=True)
    text, _, alarm = core.manual_guidance_status(passed)
    assert '참고 경로 생성 완료' in text and not alarm
    hold = dict(fault, reason='공간 재확인 중 · 약 1초 멈추면 안내를 다시 시작합니다', stop_kind='hold',
                preview_state=None, stationary=False)
    text, _, alarm = core.manual_guidance_status(hold)
    assert text.startswith('밀기 중지') and alarm


def test_field_stop_reasons_are_explained():
    from tractor_parallel_parking_auto import MAP_FRAME_REASON
    text, color = core.field_auto_status({'state': 'EMERGENCY_STOP', 'failure': MAP_FRAME_REASON}, True)
    assert 'SLAM 지도 보정' in text and color == '#b03a2e'
    assert 'SLAM 위치가 한 번에' in core.explain('SLAM local pose jump')[0]
