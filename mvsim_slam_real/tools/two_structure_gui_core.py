"""Pure logic for the two-structure test window (no tkinter, no rclpy).

Launch-argument building, Korean explanations of status/failure strings and a numpy
rendering of the detection map. Kept separate so it is testable without a display.
"""
import math
from pathlib import Path
import re
import shlex

import numpy as np

MODES = {
    'survey_camera': ('LiDAR + 카메라 보조 · IMU 없이 손밀기 → 참고 경로',
                      {'survey_only': 'true', 'manual_survey': 'true', 'require_camera': 'false',
                       'survey_camera_aid': 'true'}),
    'survey_manual': ('LiDAR · IMU 없이 손밀기 → 참고 경로',
                      {'survey_only': 'true', 'manual_survey': 'true', 'require_camera': 'false'}),
    # key: (label, launch arguments)
    'lidar_manual': ('1. LiDAR · 손으로 밀기 → 계획',
                     {'require_camera': 'false', 'manual_survey': 'true', 'execute_parking': 'false'}),
    'lidar_auto': ('2. LiDAR · 자동 직진·정지 → 계획',
                   {'require_camera': 'false', 'execute_parking': 'false'}),
    'camera_manual': ('3. LiDAR+카메라 · 손으로 밀기 → 계획',
                      {'require_camera': 'true', 'manual_survey': 'true', 'execute_parking': 'false'}),
    'camera_auto': ('4. LiDAR+카메라 · 자동 직진·정지 → 계획',
                    {'require_camera': 'true', 'execute_parking': 'false'}),
    'camera_full': ('5. LiDAR+카메라 · 자동 탐색 → 실제 주차',
                    {'require_camera': 'true', 'field_auto': 'true', 'execute_parking': 'true'}),
    # Motors run only with 실차 출력 허용 (enable_actuation); otherwise the commands go to
    # blocked topics and the mode validates search, stop, plan and tracking with motors off.
    'lidar_field_auto': ('6. LiDAR + IMU · 자동 전진 → 실제 주차 (출력 끄면 검증)',
                         {'require_camera': 'false', 'field_auto': 'true', 'execute_parking': 'true'}),
}
MODE_BY_LABEL = {label: mode for mode, (label, _) in MODES.items()}

# Rig and limits behind the placement guide (vehicle_geometry.yaml, two_structure_test.yaml,
# vendor search constants). Distances from the tractor rear axle: nose +0.80 m, trailer end -1.39 m.
RIG_LENGTH_M, RIG_WIDTH_M = 2.19, .55
CLEARANCE_M = .18


def lidar_height(geometry_file):
    """Measured LiDAR height (lidar_mounting_offset z) or None."""
    try:
        import yaml
        values = yaml.safe_load(Path(geometry_file).read_text())
        return float(values['lidar_mounting_offset'][2])
    except Exception:  # noqa: BLE001 - guide still shows without it
        return None


def placement_guide(mode, height=None):
    """Short placement rules shown in the window (Korean)."""
    manual = MODES.get(mode, ('', {}))[1].get('manual_survey') == 'true'
    if MODES.get(mode, ('', {}))[1].get('survey_only') == 'true':
        sensors = ('LiDAR로 공간을 찾고, 보정된 카메라로 비슷한 후보를 구분합니다.\n' if mode == 'survey_camera'
                   else '공간 후보는 LiDAR로 탐지합니다.\n')
        return ('[IMU 없이 손밀기]\n현재 실행 중인 LiDAR·SLAM을 사용합니다.\n'+sensors+
                '출발 위치에서 약 1초간 멈추면 탐색 기준을 잡습니다.\n'
                '빨간 밀기 중지 + 반복음이 나오면 멈추세요. 실제 제동은 하지 않습니다.\n'
                '트레일러를 일자로 맞추고 미세요. 트레일러 뒤쪽이 지나고 차체 공간이 확보되는 지점을 안내합니다.\n'
                '정지 확인 후 트레일러 직선 가정으로 참고 경로를 계획합니다.\n'
                '실제 트레일러가 꺾여 있으면 계획의 시작 자세와 다릅니다. 모터 구동은 꺼져 있습니다.\n'
                '낮은 차량이 LiDAR 스캔 높이에 잡히는지도 확인하세요.')
    if mode == 'lidar_field_auto':
        return ('[LiDAR + 두 IMU · 자동 주차]\n'
                '두 정지 차량은 진행 방향 왼쪽에 평행하게 놓으세요.\n'
                '견인차 바퀴와 트레일러를 일자로 두고 차에서 떨어지세요.\n'
                '테스트 실행 후 센서를 확인하고 [자동 주차 시작]을 누르세요.\n'
                '저속 전진 → 공간 확인 → 자동 정지 → 경로 계획 → 주차 실행\n'
                '실차 출력 허용을 끄면 모터 없이 ROS 상태와 모의 구동 명령만 확인합니다.\n'
                '비상정지 후에는 테스트를 종료하고 다시 실행하세요.')
    if height is None:
        tall = '· 높이: LiDAR 스캔 높이보다 높아야 함 (vehicle_geometry.yaml의 lidar_mounting_offset z)'
    else:
        tall = (f'· 높이: LiDAR 스캔 높이 {height:.2f} m보다 높아야 함 → 권장 {height+.08:.2f} m 이상\n'
                f'   (더 낮은 구조물을 쓰려면 LiDAR를 그보다 낮게 달고 높이를 다시 측정)')
    lines = [
        f'차 크기: 길이 {RIG_LENGTH_M} m (견인차+트레일러), 폭 {RIG_WIDTH_M} m',
        '[구조물] 차 진행방향 왼쪽에 두 개, 가로·세로 30 cm 이상, 벽에 붙어도 됨(벽보다 15 cm 이상 튀어나오면 됨)',
        tall,
        '· 두 구조물 사이 간격(x): 첫 시험은 3.60 m. 검출 기본 범위는 2.60~6.00 m.',
        '[차 위치] 출발할 때',
        '· 옆(y): 차 왼쪽 옆면 → 구조물 앞면 0.5~1.2 m',
        '· 앞(x): 차 앞코 → 첫 구조물 1~10 m',
        '· 두 번째 구조물 뒤로 도로 약 6 m 비우기 (공간을 지나 멈춘 뒤 후진)',
        '· 오른쪽: 차 오른쪽 옆면에서 0.3 m 이상 비우기 (후진할 때 앞부분이 오른쪽으로 돎)',
        '· 직진으로 출발 (옆으로 1 m 넘게 벗어나면 비상정지)',
    ]
    if manual:
        lines += [
            '[손으로 밀 때]',
            '· 출발 전 [정지 알림 시험]으로 소리 확인. 큰 빨강 [밀기 중지] + 반복음이 나오면 즉시 멈추기',
            '· 새 지도 3장으로 공간 확인 + 트레일러 후단이 두 번째 차를 지난 뒤 정지 알림. 센서가 끊겨도 정지 알림',
            f'· 미는 동안은 모터 0, 충돌 검사 안 함 → 미는 사람이 {CLEARANCE_M} m 안에 잡혀도 멈추지 않음',
            '· 트레일러 뒤 가운데에서 밀기. 공간 옆 도로에 서 있거나 오래 머물지 않기 (사람이 지도에 장애물로 남을 수 있음)',
            f'· 시작 버튼을 누르기 전에 차에서 1 m 이상 떨어지기 → 이후엔 어느 방향이든 차체 {CLEARANCE_M} m 안에 아무것도 없어야 함',
        ]
    else:
        lines.append(f'[자동 주행] 출발 전에 바퀴를 곧게 맞춥니다. 주차 경로는 차체 여유 {CLEARANCE_M} m를 검사합니다.')
    return '\n'.join(lines)


def guidance_link_lost(packet, receipt_age, stamp_age):
    return bool(packet and packet.get('state') != 'inactive'
                and (packet.get('armed', True) or packet.get('stop_requested'))
                and (not -.03 <= stamp_age <= 1. or receipt_age > 1.))


def field_auto_status(packet, actuation=False):
    stages = {'WAIT_FOR_LOCALIZATION': 'SLAM과 두 IMU 확인 중',
              'WAIT_FOR_START_COMMAND': '차량 정지 · 시작 대기',
              'CALIBRATE_TRAILER': '트레일러 위치 확인 중',
              'SEARCH_FORWARD': '저속 직진 · 주차 공간 탐색',
              'FIRST_OBSTACLE_SEEN': '저속 직진 · 첫 번째 차량 확인',
              'GAP_SEEN': '저속 직진 · 주차 칸 후보 확인',
              'SECOND_OBSTACLE_SEEN': '저속 직진 · 통과 정지 위치 확인',
              'STOP_AND_STABILIZE': '자동 정지 · 차가 멈췄는지 확인 중',
              'DETECT_TARGET': '정지 유지 · 주차 칸 재확인',
              'PLAN': '정지 유지 · 주차 궤적 계획 중',
              'REPLAN': '정지 유지 · 주차 궤적 재계획 중',
              'READY': '경로 확인 완료 · 최신 지도 검사 중',
              'EXECUTE': '자동 주차 경로 추종 중',
              'PARKED': '주차 완료 · 차량 정지',
              'EMERGENCY_STOP': '비상정지 · 테스트 재시작 필요',
              'FAILED': '시험 실패 · 차량 정지'}
    stage = (packet or {}).get('state')
    text = stages.get(stage, '자동 주차 노드 대기')
    if stage in ('FAILED', 'EMERGENCY_STOP'):
        reason = explain(packet.get('failure'))[0]
        return text+('\n'+reason if reason else ''), '#b03a2e'
    if packet and packet.get('field_hold'):
        text = '차량 정지 · 확정 칸 또는 정지 위치 재확인 중'
    if not actuation:
        text = '모터 출력 꺼짐 · '+text
    color = '#8c5900' if packet and packet.get('field_hold') else '#1e6b50' if stage == 'PARKED' else '#245579'
    return text, color


def manual_guidance_status(packet, receipt_age=0., stamp_age=0., link_fault=False):
    """Turn current operator advice into a banner; a lost active stream requests stop."""
    link_lost = guidance_link_lost(packet, receipt_age, stamp_age)
    if link_fault or link_lost:
        stopped = packet and packet.get('stationary') and not link_lost
        return '밀기 중지 · 탐색 안내 연결 끊김\n멈춘 뒤 센서 확인 · 테스트를 다시 시작하세요', '#b03a2e', not stopped
    if not packet or packet.get('state') == 'inactive':
        return '손밀기 안내 · 탐색 노드 대기', '#34495e', False
    reason = packet.get('reason', '')
    if packet.get('stop_requested'):
        if packet.get('stop_kind') == 'fault':
            # A sensor/localization fault is never shown as a ready or planning stop.
            return '밀기 중지 · 지금 멈추세요\n'+reason, '#b03a2e', True
        if packet.get('stationary'):
            if packet.get('survey_only'):
                if 'pass_stop' in packet:
                    stage = packet.get('preview_state')
                    if stage == 'PREVIEW_READY':
                        return '정지 확인 · 참고 경로 생성 완료', '#1e6b50', False
                    if stage == 'PREVIEW_FAILED':
                        return '정지 유지 · 참고 경로 계획 실패\n'+packet.get('preview_failure', ''), '#8c5900', False
                    if stage == 'PLAN_PREVIEW':
                        return '정지 확인 · 참고 경로 계획 중', '#245579', False
                    if packet['pass_stop']:
                        return '정지 확인 · 통과 위치와 주차공간 재확인 중', '#8c5900', False
                    return '정지 유지\n'+reason, '#b03a2e', False
                return '정지 확인 · 그대로 유지하세요\n트레일러 직선 가정으로 참고 경로 계획 · 모터 구동 꺼짐', '#1e6b50', False
            return '정지 확인 · 그대로 유지하세요\n주차하려면 손을 떼고 주변에서 떨어진 뒤 [주차 시작]', '#1e6b50', False
        return '밀기 중지 · 지금 멈추세요\n'+reason, '#b03a2e', True
    if packet.get('state') == 'waiting':
        return reason, '#8c5900', False
    distance = packet.get('distance_remaining_m')
    if distance is not None:
        reason += f' · 정지 기준까지 약 {distance:.2f} m'
    # Searching is advisory, not certification that the forward path is clear.
    return reason, '#245579', False

DEFAULT_SETTINGS = {
    'mode': 'lidar_manual',
    'workspace': '',
    'lidar_port': '/dev/lidar_g6',
    'tractor_imu_port': '/dev/imu_tractor',
    'trailer_imu_port': '/dev/imu_trailer',
    'arduino_port': '',
    'camera_path': '',
    'calibration_file': '',
    'detector_model': '',
    'detector_confidence': '0.65',
    'slot_width': '',
    'enable_actuation': False,
    'enable_rviz': False,
}

ORIGINAL_DETECTOR = '기존 모델'
WHEELS_DETECTOR = '바퀴 장착 보강 모델'


def primary_action(mode):
    """Only offer the start service appropriate for the selected survey mode."""
    if mode not in MODES:
        raise ValueError(f'unknown mode {mode!r}')
    if mode == 'lidar_field_auto':
        return 'start_search', '자동 주차 시작'
    if MODES[mode][1].get('survey_only') == 'true':
        return 'start_parking', '정지 후 참고 경로 계획'
    if MODES[mode][1].get('manual_survey') == 'true':
        return 'start_parking', '경로 계획 시작'
    return 'start_search', '자동 탐색 시작'


def launch_arguments(settings):
    """ros2 launch arguments ('name:=value') for two_structure_parking_test.launch.py."""
    mode = settings.get('mode', 'lidar_manual')
    if mode not in MODES:
        raise ValueError(f'unknown mode {mode!r}')
    survey = MODES[mode][1].get('survey_only') == 'true'
    camera_required = MODES[mode][1].get('require_camera') == 'true'
    # Mode 6 runs on LiDAR alone; a configured camera only adds an approximate aid.
    camera_aid = mode == 'lidar_field_auto' and bool(str(settings.get('camera_path', '')).strip())
    camera = camera_required or mode == 'survey_camera' or camera_aid
    args = {'development_mode': 'false', 'start_g6_driver': 'true', **MODES[mode][1]}
    manual = args.get('manual_survey') == 'true'
    if survey:
        if settings.get('enable_actuation'):
            raise ValueError('센서만 사용하는 손밀기 모드는 모터를 구동할 수 없습니다.')
        args.update(start_stack='false', start_g6_driver='false')
    else:
        for name in ('lidar_port', 'tractor_imu_port', 'trailer_imu_port'):
            value = str(settings.get(name, '')).strip()
            if not value:
                raise ValueError(f'{name} is required')
            args[name] = value
    if camera:
        for name, explanation in (
                ('camera_path', '카메라 장치 경로가 비어 있습니다. [연결 설정]의 [카메라]에 C920 장치 경로를 입력하세요.'),
                ('calibration_file', '실측 카메라–LiDAR 보정 파일이 없습니다. [연결 설정]의 [카메라 보정]을 지정하세요. '
                 '현재 영상·점군 보기는 가능하지만 결합 판정과 주차 탐색은 준비되지 않았습니다.')):
            value = str(settings.get(name, '')).strip()
            if not value and camera_required and not (survey and name == 'camera_path'):
                raise ValueError(explanation)
            if value:
                args[name] = value
        args['detector_backend'] = 'ride_on_onnx'
        confidence = float(settings.get('detector_confidence', '.65'))
        if not math.isfinite(confidence) or not 0 < confidence < 1:
            raise ValueError('detector_confidence must be between zero and one')
        args['detector_confidence'] = str(confidence)
        model = str(settings.get('detector_model', '')).strip()
        if model == WHEELS_DETECTOR:
            workspace = Path(settings.get('workspace') or Path(__file__).resolve().parents[1])
            model = str(workspace.expanduser().resolve().parent/'artifacts/ride_on_detector/ride_on_yolo11n_wheels.onnx')
        if model == ORIGINAL_DETECTOR:
            model = ''
        if model:
            args['detector_model'] = model
        if camera_aid:
            args['allow_lidar_only_motion'] = 'true'
    else:
        args['enable_camera_diagnostic'] = 'false'
        if not survey:
            args['allow_lidar_only_motion'] = 'true'
    slot = str(settings.get('slot_width', '')).strip()
    if slot:
        value = float(slot)
        if not math.isfinite(value) or not .5 <= value <= 3.:
            raise ValueError('slot_width must be 0.5..3.0 m')
        args['slot_width'] = f'{value:.3f}'
    if not manual:
        args['search_steer_limit_deg'] = '0.0'
    actuation = not manual and bool(settings.get('enable_actuation'))
    args['enable_actuation'] = 'true' if actuation else 'false'
    if actuation:
        port = str(settings.get('arduino_port', '')).strip()
        if not port:
            raise ValueError('arduino_port is required when motors are enabled')
        args['arduino_port'] = port
    args['enable_rviz'] = 'true' if not survey and settings.get('enable_rviz') else 'false'
    return [f'{k}:={v}' for k, v in args.items()]


def launch_shell(workspace, arguments):
    """bash -lc command line that sources ROS/workspace and execs the launch."""
    ws = shlex.quote(str(workspace))
    return ('source /opt/ros/humble/setup.bash && '
            f'cd {ws} && source install/setup.bash && '
            '{ [ -f tools/g6_env.bash ] && source tools/g6_env.bash || true; } && '
            'export PYTHONNOUSERSITE=1 && '
            'exec ros2 launch mvsim_slam_real_bringup two_structure_parking_test.launch.py '
            + ' '.join(shlex.quote(a) for a in arguments))


# (regex, 설명, 확인할 것) — first match wins. Patterns follow the exact strings in the code.
EXPLANATIONS = [
    (r'SLAM map correction moved the parking frame', 'SLAM 지도 보정으로 주차 기준 좌표가 움직여 정지했습니다',
     '테스트를 다시 시작하세요. 반복되면 /tf를 녹화해 map→odom 변화를 확인합니다.'),
    (r'SLAM local pose jump', 'SLAM 위치가 한 번에 크게 튀어 정지했습니다',
     '테스트를 다시 시작하세요. 반복되면 LiDAR 가림이나 빠른 회전을 확인합니다.'),
    (r'pair confirmed; depth unobserved', '두 구조물 간격 확인 · 안쪽 깊이 일부 미관측',
     '계획기가 관측된 공간에서 진입 경로를 확인합니다.'),
    (r'two structures and observed free interior confirmed', '두 구조물과 공간 내부 확인 완료 (카메라 확인 포함)', ''),
    (r'LiDAR roadside pair and observed free interior confirmed; camera aid saw cars at both structures',
     'LiDAR 공간 확인 완료 · 카메라도 양쪽 차량을 확인(보조)', ''),
    (r'LiDAR roadside pair and observed free interior confirmed',
     'LiDAR 공간 확인 완료 · 양 끝 구조물과 내부 확인', ''),
    (r'gap found; occupied cells comprise ([\d.]+)% of bay interior',
     '공간 내부 점유 비율 {0}%가 허용치 2%를 넘었습니다', ''),
    (r'LiDAR-only test: camera confirmation bypassed', 'LiDAR만으로 공간 확인 완료 (카메라 확인 생략)', ''),
    (r'waiting for two observed left-side structures \(found (\d+)\)',
     '왼쪽 구조물 후보가 2개 미만입니다 (찾은 개수: {0})',
     '구조물이 시작 위치 기준 왼쪽 0.55~6 m 안에 있는지, LiDAR 스캔 높이(현재 0.687 m)보다 높은지, '
     '벽에 붙어 있다면 벽보다 15 cm 이상 튀어나왔는지 확인하세요. 지도에서 파란 점이 구조물 후보입니다.'),
    (r'waiting for two observed left-side structures', '왼쪽 구조물 후보가 2개 미만입니다',
     '구조물 위치와 LiDAR 높이를 확인하세요.'),
    (r'gap ([0-9.]+) m below planning minimum ([0-9.]+) m',
     '좁은 주차공간 후보 · {0} m (참고 경로 최소 {1} m)', ''),
    (r'structures found but no usable pair: (.*)', '구조물은 찾았지만 쌍을 만들 수 없습니다: {0}',
     '간격이 허용 범위(기본 2.60~6.00 m, 전체 차체 길이 + 0.36 m 이상)인지, 두 구조물이 진행방향과 나란한지(10° 이내), '
     '두 구조물 사이 앞쪽에 다른 물체가 없는지 확인하세요.'),
    (r'gap found; interior blocked or unknown \(free=([\d.]+), unknown=([\d.]+)/([\d.]+), '
     r'occupied_group_cells=(\d+)/(\d+)\)',
     '공간 내부 확인 실패 (미관측 비율 {1}/{2}, 내부 점유 덩어리 {3}/{4}셀)',
     '미관측이 허용치를 넘으면: 열린 방향의 /scan이 inf인지, 차가 공간 정면을 지나며 관측했는지 확인하세요. '
     '점유 덩어리가 크면: 공간 안의 물체·바닥 반사·벽 일부가 들어왔는지 확인하세요.'),
    (r'gap found; interior blocked or unknown', '공간 내부가 비어 있지 않거나 관측되지 않았습니다', ''),
    (r'waiting for calibrated camera confirmation', 'LiDAR 공간은 확인됨, 카메라 확인 대기 중',
     '카메라 화면(/parking_vision/objects_overlay)에 두 구조물이 각각 따로 잡히는지 확인하세요. '
     'LiDAR만으로 시험하려면 LiDAR 모드를 고르세요.'),
    (r'camera unavailable: (.*)', '카메라 사용 불가: {0}', '카메라 연결, 보정 파일, 영상/스캔 시각 차이(0.1 s 이하)를 확인하세요.'),
    (r'waiting for measured local_map detection grid', '검출용 지도가 아직 없습니다', 'SLAM(Cartographer)과 state_estimator가 실행 중인지 확인하세요.'),
    (r'detection map timestamp stale', '검출용 지도가 오래됐습니다', 'Cartographer 지도 발행이 멈췄는지 확인하세요.'),
    (r'forward search left road corridor', '전진 탐색 중 차가 도로 경로를 벗어났습니다 (옆 1 m 또는 방향 한계)',
     '조향 부호(search_steer_sign), 바퀴 정렬, 바닥 경사를 확인하세요.'),
    (r'search footprint collides with observed map', '전진 탐색 중 차체가 지도상의 장애물과 겹쳤습니다',
     '진행 경로 옆 벽·물체가 너무 가깝거나, 자기 차체가 점으로 찍히는지(self filter) 확인하세요.'),
    (r'automatic gap search limit reached', '22 m / 220 s 안에 공간을 확정하지 못했습니다', '위의 공간 검출 사유를 확인하세요.'),
    (r'localization/map stream stale', '위치추정·지도·스캔 중 하나가 끊겼습니다', '/scan, /map, /parking/state 발행 주기를 확인하세요.'),
    (r'gap revalidation timed out', '정지 후 30초 안에 공간을 다시 확인하지 못했습니다',
     '정지 위치에서 공간이 가려지거나 카메라 시야를 벗어났는지 확인하세요.'),
    (r'forward stop sweep blocked or unobserved', '전진 정지 구간에 장애물이나 미관측 공간이 있습니다', ''),
    (r'confirmed bay lost; vehicle held for revalidation', '확정했던 주차 칸을 다시 확인하지 못했습니다', ''),
    (r'live (SLAM/map/scan/IMU stream|vehicle state) lost', 'LiDAR·SLAM 또는 IMU 위치 정보가 끊겨 정지했습니다', ''),
    (r'rig did not settle with fresh localization', '최신 위치 정보에서 정지를 확인하지 못했습니다',
     '차량이 움직이는지와 위치추정·지도·스캔 발행 주기를 확인하세요.'),
    (r'no bay-contained goal has a safe reverse entry|no bay-contained goal has an observed-safe staging pose|no observed-safe staging pose for any goal candidate',
     '충돌 여유가 있는 주차 자세와 진입 대기 위치를 찾지 못했습니다',
     '주차 자세와 정지 위치 주변 도로에 차체 전체와 0.18 m 여유가 있는지 확인하세요.'),
    (r'candidate search exhausted', '경로를 찾지 못했습니다',
     '간격이 좁거나(3.3 m 근처는 여러 번 전후진), 도로 폭·앞쪽 공간이 부족하거나, 미관측 영역이 넓은지 확인하세요.'),
    (r'latest RAW candidate precheck rejected', '경로가 최신 지도에서 0.18 m 여유를 지키지 못했습니다', ''),
    (r'final planned footprints outside measured target', '경로 끝 자세가 공간 밖입니다', ''),
    (r'streams stale before execution', '실행 직전에 센서가 끊겼습니다', ''),
    (r'current actual footprint overlaps latest RAW', '현재 차체가 지도상의 장애물/미관측과 겹칩니다',
     '자기 차체가 점으로 찍히는지, 가상 벽(공간 안쪽 끝) 쪽으로 너무 들어갔는지 확인하세요.'),
    (r'pose too old for closed-loop parking', '실행 중 위치 정보가 늦습니다', 'Cartographer TF 지연을 확인하세요.'),
    (r'replan budget exhausted', '재계획 한도(3회)를 넘었습니다', '경로 추종 오차, 지도 변화를 확인하세요.'),
    (r'articulation', '꺾임각 안전 한계를 넘었습니다', '트레일러 IMU 방향·오프셋을 확인하세요.'),
    (r'trailer IMU missing/stale|tractor IMU missing/stale', 'IMU 신호가 없습니다', 'IMU 포트와 연결을 확인하세요.'),
    (r'Cartographer actual scan matching missing', 'SLAM 스캔 매칭이 동작하지 않습니다', 'Cartographer 실행 상태를 확인하세요.'),
    (r'SLAM map unavailable', 'SLAM 지도가 없거나 점유 셀이 하나도 없습니다', ''),
    (r'scan missing/stale', 'LiDAR 스캔이 끊겼습니다', 'G6 드라이버와 포트를 확인하세요.'),
    (r'initial articulated alignment and trailer bias not confirmed', '차량 초기 정렬/바이어스 확인값이 false입니다',
     'vehicle_geometry.yaml의 initial_alignment_confirmed / trailer_bias_confirmed를 확인하세요.'),
    (r'explicit test stop command', '정지 버튼으로 멈췄습니다. 다시 하려면 종료 후 다시 실행하세요.', ''),
    (r'LiDAR-only diagnostics cannot start automatic motion', 'LiDAR만 진단 모드에서는 자동 주행을 시작할 수 없습니다',
     'LiDAR만 · 자동 탐색/주차 모드로 다시 실행하세요.'),
    (r'Need current SLAM/IMU/scan/camera and a stationary rig', '센서가 준비되지 않았거나 차가 1초간 정지해 있지 않습니다', ''),
]


def explain(text):
    """(설명, 확인할 것) for a status/reason string; unknown strings are returned as is."""
    text = str(text or '')
    for pattern, summary, hint in EXPLANATIONS:
        match = re.search(pattern, text)
        if match:
            return summary.format(*match.groups()), hint
    return text, ''


COLORS = np.array([[150, 150, 150], [245, 245, 245], [30, 30, 30], [110, 110, 110]], dtype=np.uint8)
UNKNOWN, FREE, OCCUPIED, OUTSIDE = range(4)


def render_view(data, resolution, origin, center, span, size):
    """RGB image (size x size) of the map around center (map frame), span metres wide.

    +x right, +y up (as RViz). When a pixel covers several cells they are reduced
    first: occupied if any cell is occupied, else free if any is free, else unknown,
    so thin walls survive zooming out. Returns (rgb, MapView).
    """
    data = np.asarray(data)
    view = MapView(center, span, size)
    step = max(1, int(view.mpp/resolution))
    if step > 1:
        h, w = data.shape
        H, W = -(-h//step), -(-w//step)
        padded = np.full((H*step, W*step), -1, dtype=np.int16)
        padded[:h, :w] = data
        blocks = padded.reshape(H, step, W, step)
        codes = np.where((blocks >= 50).any(axis=(1, 3)), OCCUPIED,
                         np.where(((blocks >= 0) & (blocks < 50)).any(axis=(1, 3)), FREE, UNKNOWN))
    else:
        codes = np.where(data >= 50, OCCUPIED, np.where(data >= 0, FREE, UNKNOWN))
    cell = resolution*step
    rows, cols = np.indices((size, size))
    x = view.center[0]+(cols+.5-size/2)*view.mpp
    y = view.center[1]-(rows+.5-size/2)*view.mpp
    c, s = math.cos(origin[2]), math.sin(origin[2])
    dx, dy = x-origin[0], y-origin[1]
    i = np.floor((c*dx+s*dy)/cell).astype(int)
    j = np.floor((-s*dx+c*dy)/cell).astype(int)
    inside = (i >= 0) & (j >= 0) & (i < codes.shape[1]) & (j < codes.shape[0])
    image = np.full((size, size), OUTSIDE, dtype=np.int8)
    image[inside] = codes[j[inside], i[inside]]
    return COLORS[image], view


def ppm(rgb):
    """Binary PPM bytes for tkinter.PhotoImage(data=..., format='PPM')."""
    rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
    return f'P6 {rgb.shape[1]} {rgb.shape[0]} 255 '.encode('ascii')+rgb.tobytes()


def camera_rgb(message, width=600, height=450):
    """Decode common ROS images, respecting row padding, and fit without stretching."""
    import cv2
    channels = {'rgb8': 3, 'bgr8': 3, '8UC3': 3, 'mono8': 1}.get(message.encoding)
    if channels is None:
        raise ValueError('지원하지 않는 영상 형식: '+str(message.encoding))
    if message.width <= 0 or message.height <= 0 or message.step < message.width*channels:
        raise ValueError('영상 크기 또는 행 간격이 잘못됐습니다')
    raw = np.frombuffer(message.data, dtype=np.uint8)
    if raw.size < message.height*message.step:
        raise ValueError('영상 데이터가 잘렸습니다')
    pixels = raw[:message.height*message.step].reshape(message.height, message.step)
    pixels = pixels[:, :message.width*channels].reshape(message.height, message.width, channels)
    if message.encoding in ('bgr8', '8UC3'):
        pixels = pixels[:, :, ::-1]
    elif channels == 1:
        pixels = np.repeat(pixels, 3, axis=2)
    scale = min(width/message.width, height/message.height)
    w, h = max(1, round(message.width*scale)), max(1, round(message.height*scale))
    result = np.full((height, width, 3), (23, 33, 43), dtype=np.uint8)
    x, y = (width-w)//2, (height-h)//2
    result[y:y+h, x:x+w] = cv2.resize(pixels, (w, h), interpolation=cv2.INTER_AREA if scale<1 else cv2.INTER_LINEAR)
    return result


def scan_points(scan, translation, quaternion):
    """Project finite measured returns into the selected map using an actual TF."""
    q = np.asarray(quaternion, dtype=float)
    t = np.asarray(translation, dtype=float)
    if (q.shape!=(4,) or t.shape!=(2,) or not np.isfinite(q).all() or not np.isfinite(t).all()
            or abs(float(q@q)-1.)>.01):
        raise ValueError('Invalid scan transform')
    ranges = np.asarray(scan.ranges, dtype=float)
    valid = np.isfinite(ranges) & (ranges>=scan.range_min) & (ranges<=scan.range_max)
    angles = scan.angle_min+np.flatnonzero(valid)*scan.angle_increment
    points = np.column_stack((ranges[valid]*np.cos(angles), ranges[valid]*np.sin(angles)))
    x,y,z,w = q
    rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z)]])
    return points@rotation.T+t


def camera_status(association=None, image_age=None, association_age=None, fps=0., image_stamp_ns=None):
    """Keep fresh video, detector output, and calibrated correspondence distinct."""
    result = {'stream': '영상 대기 · 카메라 연결/실행 상태를 확인하세요',
              'detection': '인식 결과 대기', 'association': '라이다 대응 대기',
              'color': '#b03a2e', 'live': False}
    if image_age is None:
        return result
    if not math.isfinite(image_age) or not -.03 <= image_age <= .75:
        result.update(stream='영상 끊김 · 마지막 화면은 현재 상태가 아닙니다',
                      detection='인식 상태 만료', association='라이다 대응 상태 만료')
        return result
    result.update(stream=f'LIVE · {fps:.1f} FPS · 영상 지연 {max(0., image_age)*1000:.0f} ms',
                  color='#1e8449', live=True)
    if (not isinstance(association, dict) or association_age is None
            or not math.isfinite(association_age) or not -.03 <= association_age <= .75):
        result.update(detection='인식 결과 대기/끊김 · 영상 수신과 별도입니다')
        return result
    stamp = association.get('image_stamp_ns')
    if (image_stamp_ns is not None and (type(stamp) is not int or stamp <= 0
                                       or abs(stamp-image_stamp_ns)>150_000_000)):
        result.update(detection='영상에 맞는 인식 결과 갱신 대기')
        return result
    candidates = association.get('image_candidates') or []
    if not isinstance(candidates, list):
        candidates = []
    cars = [item for item in candidates if isinstance(item, dict) and item.get('label')=='ride_on_car']
    scores = [item['confidence'] for item in cars
              if type(item.get('confidence')) in (int, float) and math.isfinite(item['confidence'])
              and 0<=item['confidence']<=1]
    if cars:
        result['detection'] = f'차체 후보 {len(cars)}개'+(f' · 최대 신뢰도 {max(scores):.0%}' if scores else '')
    else:
        result['detection'] = '차체 미검출' if association.get('detector_backend')=='ride_on_onnx' else '색상·윤곽 진단 · 전동차 모델 미사용'
    if association.get('projection_source') == 'mount_estimate':
        if type(association.get('scan_stamp_ns')) is int:
            count = association.get('preview_match_count', 0)
            result['association'] = f'좌측 장착 추정 · 대응 {count}개 · 투영 확인용'
        else:
            result['association'] = '좌측 장착 추정 · 투영 대기'
    elif association.get('calibrated') is not True:
        result['association'] = '보정 없음 · 라이다 대응 전'
    elif association.get('valid') is not True:
        result['association'] = '보정 적용 · 라이다 대응 대기: '+str(association.get('reason', '입력 확인 필요'))
    else:
        groups = association.get('objects') or []
        count = len(groups) if isinstance(groups, list) else 0
        result['association'] = f'라이다 대응 후보 {count}개' if count else '보정 적용 · 차체에 대응하는 점 없음'
        scan_stamp = association.get('scan_stamp_ns')
        if type(stamp) is int and type(scan_stamp) is int:
            result['association'] += f' · 시각차 {abs(stamp-scan_stamp)/1e6:.0f} ms'
    return result


class MapView:
    """Map-frame point -> pixel for a square view of span metres centred on center."""

    def __init__(self, center, span, size):
        self.center, self.size = np.asarray(center, dtype=float), int(size)
        self.mpp = float(span)/self.size

    def pixel(self, xy):
        xy = np.atleast_2d(np.asarray(xy, dtype=float))
        return np.c_[(xy[:, 0]-self.center[0])/self.mpp+self.size/2,
                     self.size/2-(xy[:, 1]-self.center[1])/self.mpp]
