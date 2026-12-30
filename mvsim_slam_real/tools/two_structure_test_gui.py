#!/usr/bin/env python3
"""Two-structure parking test window.

Choose the test mode (LiDAR only / camera+LiDAR, hand push / automatic), launch and stop
the stack, send start/stop commands, and watch the recognised bay on the detection map
with a plain-language reason when recognition or parking fails.
Run with tools/run_two_structure_gui.sh (sources ROS and the workspace).
"""
import json
import math
import os
from pathlib import Path
import queue
import signal
import shutil
import subprocess
import sys
import threading
import time
import tempfile
from collections import deque

sys.path.insert(0, str(Path(__file__).resolve().parent))
import two_structure_gui_core as core  # noqa: E402

CONFIG = Path.home()/'.config'/'two_structure_test_gui.json'
WORKSPACE = Path(__file__).resolve().parents[1]
LOG_KEYS = ('[Parking]', 'Waiting for map target', 'Target center', 'Plan found', '4D Hybrid A*',
            'ERROR', 'Error', 'error:', 'Traceback', 'FAILED', 'EMERGENCY', 'Exception', 'process has died')
MAP_SIZE = 500
LOG_LINES = 3000
PR_SET_PDEATHSIG = 1


def child_setup():
    """Runs in the launch child: new process group + SIGINT when this window's process dies."""
    os.setsid()
    try:
        import ctypes
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGINT)
    except OSError:
        pass


def quaternion_yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class RosLink:
    """Minimal rclpy client: latest topic values and Trigger service calls."""

    def __init__(self):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
        from nav_msgs.msg import OccupancyGrid, Path as RosPath
        from sensor_msgs.msg import Image, LaserScan
        from std_msgs.msg import Bool, String
        from std_srvs.srv import Trigger
        self.rclpy, self.Trigger = rclpy, Trigger
        rclpy.init()
        self.node = rclpy.create_node('two_structure_test_gui')
        self.Time = Time
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.latest, self.pending = {}, []
        self.frame_times = {'camera_overlay': deque(maxlen=60), 'camera_raw': deque(maxlen=60)}
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        for topic, kind, key in [('/parking/status', String, 'status'),
                                 ('/parking_test/observation', String, 'observation'),
                                 ('/parking_test/manual_guidance', String, 'manual_guidance'),
                                 ('/parking/state', String, 'state'),
                                 ('/parking/detection_map', OccupancyGrid, 'map'),
                                 ('/parking/planned_tractor_path', RosPath, 'path'),
                                 ('/parking_vision/objects_overlay', Image, 'camera_overlay'),
                                 ('/parking_vision/image_raw', Image, 'camera_raw'),
                                 ('/parking_vision/associations', String, 'camera_association')]:
            self.node.create_subscription(kind, topic, lambda m, k=key: self.store(k, m), reliable)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, '/map', lambda m: self.store('slam_map', m), latched)
        self.node.create_subscription(RosPath, '/parking/survey_planned_path', lambda m: self.store('survey_path', m), latched)
        self.node.create_subscription(LaserScan, '/scan', lambda m: self.store('scan', m), qos_profile_sensor_data)
        self.clients = {name: self.node.create_client(Trigger, '/parking_test/'+name)
                        for name in ('start_search', 'start_parking', 'stop')}
        self.emergency_pub = self.node.create_publisher(Bool, '/parking/emergency_stop', 1)
        self.stop_message = Bool(data=True)

    def store(self, key, message):
        if hasattr(message, 'data') and isinstance(message.data, str):
            try:
                message = json.loads(message.data)
            except ValueError:
                return
        now = time.monotonic()
        self.latest[key] = (now, message)
        if key in self.frame_times:
            self.frame_times[key].append(now)

    def stack_running(self):
        """True when a two-structure test node already offers its services on this domain."""
        # The graph also lists this GUI's own service clients. Check an actual server.
        return self.clients['start_search'].service_is_ready()

    def motion_source_running(self):
        return (self.stack_running()
                or bool(self.node.get_publishers_info_by_topic('/topic_control_signal'))
                or any(name in ('control_adapter', 'serial_sender_node', 'auto_parking', 'manual_motor_bridge')
                       for name, _ in self.node.get_node_names_and_namespaces()))

    def call(self, name, done):
        client = self.clients[name]
        if not client.service_is_ready():
            done(False, '서비스가 없습니다. 테스트가 실행 중인지 확인하세요.')
            return
        self.pending.append((client.call_async(self.Trigger.Request()), done))

    def spin(self):
        for _ in range(40):
            self.rclpy.spin_once(self.node, timeout_sec=0)
        for item in list(self.pending):
            future, done = item
            if future.done():
                self.pending.remove(item)
                try:
                    result = future.result()
                    done(result.success, result.message)
                except Exception as exc:  # noqa: BLE001 - report any service failure
                    done(False, str(exc))

    def scan_in_frame(self, frame, scan):
        if scan is None:
            return None
        from tf2_ros import TransformException
        try:
            tf = self.tf_buffer.lookup_transform(frame, scan.header.frame_id,
                                                 self.Time.from_msg(scan.header.stamp)).transform
        except TransformException:
            return None
        q, t = tf.rotation, tf.translation
        points = core.scan_points(scan, [t.x, t.y], [q.x, q.y, q.z, q.w])
        return points, [t.x, t.y, quaternion_yaw(q)]

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


class TestWindow:
    def __init__(self, root, preview=False):
        import tkinter as tk
        from tkinter import ttk
        self.tk, self.root = tk, root
        self.preview, self.running_settings = preview, None
        self.ui_running = False
        self.hand_push_stop_alerted = False
        self.guidance_link_fault = False
        self.process, self.lines = None, queue.Queue()
        self.process_kind, self.sequence_dialog, self.sequence_file = 'stack', None, None
        self.photo, self.last_render, self.map_key, self.map_data = None, 0., None, None
        self.camera_photo, self.camera_key = None, None
        self.alarm_process, self.last_alarm, self.alert_test_until = None, 0., 0.
        capture = os.environ.get('TRAILER_CAPTURE_DIR', '')
        self.capture_dir = Path(capture) if capture else None
        self.capture_log = None
        if self.capture_dir is not None:
            self.capture_dir.mkdir(parents=True, exist_ok=True)
            self.capture_log = (self.capture_dir/'gui.log').open('a', buffering=1)
        self.settings = dict(core.DEFAULT_SETTINGS, workspace=str(WORKSPACE))
        try:
            self.settings.update(json.loads(CONFIG.read_text()))
        except (OSError, ValueError):
            pass
        if self.settings['mode'] not in core.MODES:
            self.settings['mode'] = core.DEFAULT_SETTINGS['mode']
        # A desktop shortcut does not read ~/.bashrc: apply the saved ROS network settings
        # before rclpy starts, so this window and the launched stack use the same domain.
        for name in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY'):
            value = str(self.settings.get(name, '')).strip()
            if value:
                os.environ[name] = value
            self.settings[name] = os.environ.get(name, '')
        try:
            self.ros = None if preview else RosLink()
            ros_error = ''
        except Exception as exc:  # noqa: BLE001 - window still usable for launching
            self.ros, ros_error = None, f'ROS 연결 실패: {exc} (run_two_structure_gui.sh로 실행하세요)'
        root.title('두 구조물 주차 테스트')
        root.geometry('1850x900')
        root.minsize(1480, 780)
        root.protocol('WM_DELETE_WINDOW', self.close)

        from two_structure_gui_layout import build
        build(self, root, MAP_SIZE)
        self.mode_changed()
        if ros_error:
            self.append(ros_error)
            self.process_label.configure(text='ROS 연결 없음 · 로그 확인')
            self.fields['estimator'].configure(text=ros_error)
        if preview:
            self.process_label.configure(text='미리보기 · ROS/장치 연결 없음')
        self.root.after(33, self.tick)

    # --- settings / process -------------------------------------------------
    def c920_preview(self):
        from tkinter import messagebox, simpledialog
        from c920_mount import estimate
        height = simpledialog.askfloat('C920 · 640×480', 'LiDAR 스캔면에서 렌즈 중심까지 아래로 (cm)',
                                       initialvalue=12.5, parent=self.root)
        if height is None:
            return
        pitch = simpledialog.askfloat('C920 장착 방향', 'LiDAR 기준 하향각 (°) · 수평 0, 아래쪽 양수',
                                      initialvalue=0., parent=self.root)
        if pitch is None:
            return
        try:
            data = estimate(height, pitch)
            directory = CONFIG.parent/'trailer_parking'
            directory.mkdir(parents=True, exist_ok=True)
            path = directory/f'c920_assist_{height}cm_{pitch}deg.json'
            if not path.exists():
                with path.open('x', encoding='utf8') as f:
                    json.dump(data, f, indent=2)
            elif json.loads(path.read_text(encoding='utf8')) != data:
                raise ValueError(f'기존 파일 내용이 다릅니다. 확인하세요. {path}')
        except (OSError, ValueError) as exc:
            messagebox.showerror('장착값 오류', str(exc), parent=self.root)
            return
        self.vars['calibration_file'].set(str(path))
        self.vars['enable_actuation'].set(False)
        messagebox.showinfo('투영 미리보기', f'높이차 {height} cm · 하향각 {pitch}°\n'
                            '실차 출력을 껐습니다. 전동차 모델의 반복 대응은 후보 선택을 돕습니다.\n'
                            '테스트 실행 후 정지 상태에서 초록 점이 차체에 겹치는지 확인하세요.',
                            parent=self.root)

    def current_settings(self):
        values = {k: v.get() for k, v in self.vars.items() if k not in ('full_log', 'follow')}
        return dict(self.settings, **values)

    def running_mode(self):
        return (self.running_settings or self.current_settings())['mode']

    def selection_changed(self, event=None):
        self.vars['mode'].set(core.MODE_BY_LABEL[self.mode_choice.get()])
        self.vars['enable_actuation'].set(False)
        self.mode_changed()

    def start_action(self):
        self.service(core.primary_action(self.running_mode())[0])

    def set_running(self, running):
        if self.ui_running == running:
            return
        self.ui_running = running
        self.guidance_link_fault = False
        if self.ros is not None:
            self.ros.latest.pop('manual_guidance', None)
            if core.MODES[self.running_mode()][1].get('field_auto') == 'true':
                self.ros.latest.pop('status', None)
        for widget, idle_state in self.setting_widgets:
            widget.configure(state='disabled' if running else idle_state)
        self.run_button.configure(state='disabled' if running or self.preview else 'normal')
        self.sequence_button.configure(state='disabled' if running else 'normal')
        self.primary_button.configure(state='disabled' if self.preview or (running and self.process_kind == 'sequence') else 'normal')
        if self.sequence_dialog is not None:
            self.sequence_dialog.set_busy(running and self.process_kind == 'sequence')
        if not running:
            self.running_settings = None
            self.mode_changed()

    def mode_changed(self):
        geometry = Path(self.vars['workspace'].get())/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml'
        self.guide.configure(state='normal')
        self.guide.delete('1.0', 'end')
        self.guide.insert('1.0', core.placement_guide(self.vars['mode'].get(), core.lidar_height(geometry)))
        self.guide.configure(state='disabled')
        self.primary_button.configure(text=core.primary_action(self.vars['mode'].get())[1])
        field_auto = core.MODES[self.vars['mode'].get()][1].get('field_auto') == 'true'
        self.stop_button.configure(text='비상정지' if field_auto else '정지')
        survey = core.MODES[self.vars['mode'].get()][1].get('survey_only') == 'true'
        if survey or field_auto:
            self.vars['enable_actuation'].set(False)
        self.actuation.configure(state='disabled' if survey or self.ui_running else 'normal')
        self.sequence_button.configure(state='disabled' if survey or field_auto or self.ui_running else 'normal')


        service, label = core.primary_action(self.vars['mode'].get())
        self.primary_button.configure(text=label)
        if service == 'start_parking':
            self.vars['enable_actuation'].set(False)
            self.actuation.configure(state='disabled')
            self.mode_hint.configure(text=('IMU 없이 손밀기 · 트레일러 직선 가정 참고 계획' if survey else '손으로 밀기 · 모터 출력 없이 경로 계획까지'))
        elif field_auto:
            self.mode_hint.configure(text='저속 전진 · 자동 정지 · 경로 계획 · 주차 (실차 출력 허용을 끄면 검증)')
        else:
            self.mode_hint.configure(text='실차를 움직이려면 실차 출력 허용을 켜세요.')

    def actuation_changed(self):
        from tkinter import messagebox
        if self.vars['enable_actuation'].get() and not messagebox.askyesno(
                '모터 구동 확인', '실제로 모터를 구동합니다. 주변이 안전하고 정지 버튼을 바로 누를 수 있나요?'):
            self.vars['enable_actuation'].set(False)

    def launch(self):
        from tkinter import messagebox
        if self.process is not None and self.process.poll() is None:
            messagebox.showinfo('실행 중', '이미 실행 중입니다. 먼저 종료하세요.')
            return
        if self.preview:
            return
        settings = self.current_settings()
        try:
            arguments = core.launch_arguments(settings)
        except ValueError as exc:
            messagebox.showerror('설정 오류', str(exc))
            return
        workspace = Path(settings['workspace'])
        if not (workspace/'install/setup.bash').exists():
            messagebox.showerror('빌드 필요', f'{workspace}/install/setup.bash가 없습니다. colcon build를 먼저 하세요.')
            return
        if str(settings.get('ROS_DOMAIN_ID', '')) != os.environ.get('ROS_DOMAIN_ID', ''):
            messagebox.showerror('ROS_DOMAIN_ID 변경됨', '창을 닫고 다시 열어야 새 ROS_DOMAIN_ID가 적용됩니다.')
            self.save(settings)
            return
        launch_settings = dict(argument.split(':=', 1) for argument in arguments)
        if (launch_settings.get('field_auto') == 'true' and self.ros is not None
                and self.ros.motion_source_running()):
            messagebox.showerror('다른 테스트 실행 중', '같은 ROS 도메인의 기존 주차·모터 노드를 먼저 종료하세요.')
            return
        if self.ros is not None and self.ros.stack_running() and not messagebox.askyesno(
                '이미 실행 중', '같은 ROS 도메인에 테스트 노드가 이미 있습니다(다른 터미널/창).\n'
                '중복 실행하면 오동작합니다. 그래도 실행할까요?'):
            return
        devices = (launch_settings.get(key, '') for key in
                   ('lidar_port', 'tractor_imu_port', 'trailer_imu_port', 'arduino_port', 'camera_path'))
        missing = [port for port in devices if port.startswith('/dev/') and not os.path.exists(port)]
        if missing and not messagebox.askyesno('장치 없음', '없는 장치: '+', '.join(missing)+'\n그래도 실행할까요?'):
            return
        self.save(settings)
        command = core.launch_shell(workspace, arguments)
        self.process_kind = 'stack'
        self.append('$ ros2 launch ... '+' '.join(arguments))
        # Own process group (Ctrl+C to the whole launch) and SIGINT to the launch if this
        # window dies, so the stack never keeps running without its stop button.
        self.process = subprocess.Popen(['bash', '-lc', command], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        text=True, bufsize=1, errors='replace', preexec_fn=child_setup)
        threading.Thread(target=self.reader, args=(self.process,), daemon=True).start()
        self.running_settings = dict(settings)
        self.hand_push_stop_alerted = False
        self.set_running(True)
        self.process_label.config(text='실행 중 · '+core.MODES[settings['mode']][0])

    def open_sequence(self):
        if self.sequence_dialog is not None:
            self.sequence_dialog.window.lift()
            return
        from parking_sequence_dialog import SequenceDialog
        self.sequence_dialog = SequenceDialog(self)

    def launch_sequence(self, program, dialog):
        from tkinter import messagebox
        import parking_sequence_test as sequence
        if self.process is not None and self.process.poll() is None:
            messagebox.showerror('실행 중', '기존 테스트를 종료한 뒤 실행하세요.', parent=dialog.window)
            return
        try:
            summary = sequence.validate_sequence(program)
            if self.ros is not None and self.ros.motion_source_running():
                raise ValueError('다른 주차/모터 송신 노드를 먼저 종료하세요.')
            settings = self.current_settings()
            actual = bool(settings['enable_actuation']) and not self.preview
            port = settings.get('arduino_port', '').strip()
            if actual and (not port or not os.path.exists(port)):
                raise ValueError('연결 설정에 존재하는 Arduino 포트를 지정하세요.')
            if actual and not messagebox.askyesno(
                    '주차 동작만 실차 시험',
                    f"PWM ±50, {summary['frames']}구간, {summary['duration_s']:.2f}초를 실행합니다.\n"
                    '시간은 미측정 가정입니다. 인식·SLAM·장애물 감지·위치 보정 없이 움직입니다.\n'
                    '주변 공간과 즉시 전원을 끌 수 있는 상태를 확인했나요?', parent=dialog.window):
                return
            with tempfile.NamedTemporaryFile(mode='w', suffix='.json', prefix='parking-sequence-',
                                             encoding='utf-8', delete=False) as stream:
                json.dump(program, stream, ensure_ascii=False, allow_nan=False)
                self.sequence_file = Path(stream.name)
            command = [sys.executable, '-u', str(Path(__file__).with_name('parking_sequence_test.py')),
                       '--program', str(self.sequence_file)]
            command += ['--execute', '--ack-unmeasured-test', '--port', port] if actual else ['--dry-run']
            self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            text=True, bufsize=1, errors='replace', preexec_fn=child_setup)
        except (ValueError, KeyError, OSError, RuntimeError) as exc:
            if self.sequence_file is not None:
                self.sequence_file.unlink(missing_ok=True)
                self.sequence_file = None
            messagebox.showerror('시퀀스 실행 오류', str(exc), parent=dialog.window)
            return
        self.process_kind = 'sequence'
        self.running_settings = dict(settings)
        self.set_running(True)
        threading.Thread(target=self.reader, args=(self.process,), daemon=True).start()
        label = '실차 구동' if actual else '명령 미리보기 · 모터 OFF'
        self.process_label.configure(text='주차 동작만 · '+label)
        self.fields['stage'].configure(text='SEQUENCE_TEST · '+label)
        self.fields['recognition'].configure(text='미사용 · 인식/SLAM 없이 시간표 재생', foreground='')
        self.fields['failure'].configure(text='실차 주차 성공 여부는 자동 판정하지 않음')
        self.append(f'[주차 동작] {label} · {summary["duration_s"]:.2f}초 · {self.sequence_file}')

    def stop(self):
        if self.process_kind == 'sequence':
            self.terminate()
        else:
            if (self.ros is not None and self.ui_running
                    and core.MODES[self.running_mode()][1].get('field_auto') == 'true'):
                self.ros.emergency_pub.publish(self.ros.stop_message)
            self.service('stop')

    def save(self, settings):
        saved = {k: v for k, v in settings.items() if k != 'enable_actuation'}
        try:
            CONFIG.parent.mkdir(parents=True, exist_ok=True)
            CONFIG.write_text(json.dumps(saved, ensure_ascii=False, indent=1))
        except OSError:
            pass

    def reader(self, process):
        output = ((self.capture_dir/f'launch_{process.pid}.log').open('a', buffering=1)
                  if self.capture_dir is not None else None)
        try:
            for line in process.stdout:
                if output is not None:
                    output.write(line)
                self.lines.put(line.rstrip())
        finally:
            if output is not None:
                output.close()
        self.lines.put(f'[launch 종료, 코드 {process.wait()}]')

    def terminate(self):
        process = self.process
        if process is None or process.poll() is not None:
            return
        self.append('[종료 요청: Ctrl+C 전달]')
        os.killpg(process.pid, signal.SIGINT)

        def escalate(sig, delay):
            if process.poll() is None:
                self.append(f'[아직 종료 안 됨: {sig.name} 전달]')
                os.killpg(process.pid, sig)
                if sig != signal.SIGKILL:
                    self.root.after(delay, lambda: escalate(signal.SIGKILL, 0))
        self.root.after(8000, lambda: escalate(signal.SIGTERM, 4000))

    def service(self, name):
        if self.preview:
            return
        if getattr(self, 'process_kind', 'stack') == 'sequence':
            if name == 'stop':
                self.terminate()
            return
        if name in ('start_search', 'start_parking'):
            expected, _ = core.primary_action(self.running_mode())
            if name != expected:
                self.fields['response'].config(text='현재 탐색 방식과 맞지 않는 시작 명령입니다.')
                return
        if self.ros is None:
            self.fields['response'].config(text='ROS 연결이 없어 명령을 보낼 수 없습니다.')
            return

        def done(success, message):
            summary, hint = core.explain(message)
            text = ('성공: ' if success else '거부: ')+summary+(f'\n→ {hint}' if hint else '')
            self.fields['response'].config(text=text)
            self.append(f'[{name}] {"OK" if success else "거부"}: {message}')
        self.ros.call(name, done)

    def append(self, line):
        if self.capture_log is not None:
            self.capture_log.write(f'{time.time():.3f} {line}\n')
        self.log.insert('end', line+'\n')
        # Bounded log so long runs do not slow the window down.
        if int(self.log.index('end-1c').split('.')[0]) > LOG_LINES:
            self.log.delete('1.0', f'{LOG_LINES//5}.0')
        self.log.see('end')

    # --- periodic update ----------------------------------------------------
    def tick(self):
        try:
            if self.capture_dir is not None:
                try:
                    pid = int((self.capture_dir/'recorder.pid').read_text())
                    recording = 'bag' in Path(f'/proc/{pid}/cmdline').read_text()
                except (OSError, ValueError):
                    recording = False
                self.recording_label.config(text='● 전체 로그 기록 중' if recording else '● 기록 중단 · 확인 필요',
                                            foreground='#b03a2e')
            # The reader thread always drains the launch pipe; here at most a batch per tick.
            for _ in range(400):
                if self.lines.empty():
                    break
                line = self.lines.get()
                if line.startswith('[주차 동작]'):
                    self.fields['response'].configure(text=line)
                    if self.sequence_dialog is not None:
                        self.sequence_dialog.progress(line)
                if self.vars['full_log'].get() or line.startswith('[주차 동작]') or any(key in line for key in LOG_KEYS):
                    self.append(line)
            if self.process is not None and self.process.poll() is not None:
                self.process_label.config(text=f'종료됨 (코드 {self.process.returncode})')
                if self.sequence_file is not None:
                    self.sequence_file.unlink(missing_ok=True)
                    self.sequence_file = None
                self.set_running(False)
            if self.ros is not None:
                self.ros.spin()
            self.update_manual_guidance()
            if self.ros is not None:
                self.draw_camera()
                if self.process_kind != 'sequence':
                    self.update_status()
                if self.process_kind != 'sequence' and time.monotonic()-self.last_render > .5:
                    self.last_render = time.monotonic()
                    self.draw()
        except Exception as exc:  # noqa: BLE001 - a display error must never stop updates/buttons
            if str(exc) != getattr(self, 'last_tick_error', ''):
                self.last_tick_error = str(exc)
                self.append(f'[창 표시 오류, 계속 동작: {type(exc).__name__}: {exc}]')
        self.root.after(33, self.tick)

    def fresh(self, key, age=3.):
        item = self.ros.latest.get(key)
        return item[1] if item and time.monotonic()-item[0] <= age else None

    def play_stop_sound(self):
        if self.alarm_process is not None and self.alarm_process.poll() is None:
            return
        sound = Path('/usr/share/sounds/freedesktop/stereo/alarm-clock-elapsed.oga')
        player = shutil.which('paplay')
        if player and sound.is_file():
            try:
                self.alarm_process = subprocess.Popen([player, str(sound)],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
            except OSError as exc:
                self.append(f'[알림음 재생 실패: {exc}]')
        self.root.bell()

    def test_stop_alert(self):
        self.alert_test_until = time.monotonic()+2.
        self.play_stop_sound()
        self.last_alarm = time.monotonic()
        self.append('[정지 알림 시험 · 소리가 들리는지 확인하세요. 차량 명령은 보내지 않습니다.]')

    def update_manual_guidance(self):
        mode = self.running_mode()
        if self.process_kind != 'sequence' and core.MODES[mode][1].get('field_auto') == 'true':
            status = self.fresh('status', 3.5) if self.ui_running and self.ros is not None else None
            if status and not status.get('field_auto'):
                status = None
            text, color = core.field_auto_status(
                status, actuation=self.ui_running and bool((self.running_settings or {}).get('enable_actuation')))
            self.manual_alert.configure(text=text, bg=color)
            return
        now = time.monotonic()
        test_ended = self.process is not None and not self.ui_running
        item = self.ros.latest.get('manual_guidance') if self.ros and not test_ended else None
        packet = item[1] if item else None
        clock_ns = self.ros.node.get_clock().now().nanoseconds if self.ros else 0
        stamp_age = (clock_ns-packet.get('stamp_ns', 0))/1e9 if packet else 0.
        receipt_age = now-item[0] if item else 0.
        if packet and packet.get('survey_only'):
            self.guidance_link_fault |= core.guidance_link_lost(packet, receipt_age, stamp_age)
        text, color, alarm = core.manual_guidance_status(
            packet, receipt_age, stamp_age, link_fault=self.guidance_link_fault)
        if now < self.alert_test_until and not alarm:
            text, color, alarm = '알림 시험 · 밀기 중지\n소리가 들리는지 확인하세요 (차량 명령 없음)', '#b03a2e', False
        flash = alarm and int(now*2) % 2 == 0
        self.manual_alert.configure(text=text, bg='#e74c3c' if flash else color)
        if alarm and now-self.last_alarm >= 1.5:
            self.play_stop_sound()
            self.last_alarm = now

    def draw_camera(self):
        now, clock_ns = time.monotonic(), self.ros.node.get_clock().now().nanoseconds
        def age(item, stamp_ns):
            if item is None or stamp_ns <= 0:
                return None
            header_age = (clock_ns-stamp_ns)/1e9
            return max(now-item[0], header_age) if header_age>=-.03 else float('inf')
        def stamp(message):
            return message.header.stamp.sec*10**9+message.header.stamp.nanosec
        overlay, raw = self.ros.latest.get('camera_overlay'), self.ros.latest.get('camera_raw')
        overlay_age = age(overlay, stamp(overlay[1])) if overlay else None
        if overlay_age is not None and overlay_age <= .75:
            key, item = 'camera_overlay', overlay
        elif raw:
            key, item = 'camera_raw', raw
        else:
            key, item = 'camera_overlay', overlay
        image_stamp = stamp(item[1]) if item else None
        image_age = age(item, image_stamp) if item else None
        record = self.ros.latest.get('camera_association')
        association = record[1] if record else None
        association_stamp = association.get('image_stamp_ns', 0) if isinstance(association, dict) else 0
        association_age = age(record, association_stamp) if type(association_stamp) is int else None
        times = self.ros.frame_times[key]
        fps = (len(times)-1)/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else 0.
        state = core.camera_status(association, image_age, association_age, fps, image_stamp)
        source = ' · 인식 박스 영상' if key=='camera_overlay' else ' · 원본 영상 (인식 영상 대기)'
        width, height = max(1, self.camera_canvas.winfo_width()), max(1, self.camera_canvas.winfo_height())
        self.camera_stream_label.config(text=state['stream']+(source if item else ''), foreground=state['color'], wraplength=width)
        self.camera_detection_label.config(text=state['detection'], wraplength=width)
        self.camera_association_label.config(text=state['association'], wraplength=width)
        render_key = (key, image_stamp, state['live'], width, height)
        if render_key == self.camera_key:
            return
        self.camera_key = render_key
        canvas = self.camera_canvas
        canvas.delete('all')
        if item:
            try:
                rgb = core.camera_rgb(item[1], width, height)
                self.camera_photo = self.tk.PhotoImage(data=core.ppm(rgb), format='PPM')
                canvas.create_image(width/2, height/2, image=self.camera_photo)
            except ValueError as exc:
                self.camera_stream_label.config(text=str(exc), foreground='#b03a2e')
        if not state['live']:
            canvas.create_rectangle(width*.1, height/2-40, width*.9, height/2+40, fill='#17212b', outline='')
            canvas.create_text(width/2, height/2, text='영상 끊김' if item else '카메라 영상을 기다리는 중…',
                               fill='white', font=('', 13))

    def update_status(self):
        status = self.fresh('status', 30.)
        observation = self.fresh('observation')
        state = self.fresh('state', 1.)
        if status:
            stage = str(status.get('state', '-'))
            if stage == 'MANUAL_SURVEY':
                self.show_hand_push_stage(self.fresh('status'))
            else:
                if (stage == 'READY' and self.running_settings
                        and core.MODES[self.running_settings['mode']][1].get('execute_parking') == 'false'):
                    stage = '경로 계획 완료 (READY)'
                self.fields['stage'].config(text=stage, foreground='')
            failure = status.get('failure') or ''
            summary, hint = core.explain(failure)
            self.fields['failure'].config(text=(summary+(f'\n→ {hint}' if hint else '')) if failure else '-')
        if observation:
            summary, hint = core.explain(observation.get('reason'))
            recognized = observation.get('valid')
            narrow = observation.get('narrow')
            mark = '✔ ' if recognized else '△ ' if narrow else '✘ '
            color = '#1e8449' if recognized else '#8c5900' if narrow else '#b03a2e'
            self.fields['recognition'].config(text=mark+summary, foreground=color)
            rejected = observation.get('rejected_pairs') or []
            self.fields['hint'].config(text=(hint or '-')+(('\n버린 쌍: '+'; '.join(rejected)) if rejected else ''))
            if observation.get('length'):
                depth = observation.get('rear_depth_m')
                wall = f'뒤 벽까지 {depth:.2f} m (벽에 맞춤)' if depth is not None else '뒤 벽 없음 (설정 깊이)'
                self.fields['bay'].config(text=f'간격 {observation["length"]:.2f} m · 목표 영역 폭 {observation["width"]:.2f} m, '
                                               f'{wall}, 구조물 후보 {observation.get("structures_found", 0)}개, '
                                               f'내부 빈칸 비율 {observation.get("free_fraction", 0):.2f}')
            else:
                self.fields['bay'].config(text=f'구조물 후보 {observation.get("structures_found", 0)}개')
            camera = ('확인됨' if observation.get('camera_confirmed') else '미확인')
            camera += (' · 필수' if observation.get('require_camera') else
                       ' · 참고용 (LiDAR만 주행 허용)' if observation.get('lidar_only_motion') else ' · 참고용')
            if observation.get('projected_pair'):
                camera = '양쪽 차체 점군 대응 · 후보 선택 보조'
            camera += '' if observation.get('camera_stream_ready') else ' · 카메라 스트림 없음'
            self.fields['camera'].config(text=camera)
        elif not status:
            self.fields['recognition'].config(text='관측 메시지 없음 (테스트가 실행 중인지, 대기/탐색 단계인지 확인)',
                                              foreground='')
        if state is not None:
            self.fields['estimator'].config(text='정상' if state.get('valid') else core.explain(state.get('reason'))[0])
        elif self.ros.latest:
            self.fields['estimator'].config(text='/parking/state 수신 없음')
        if status and status.get('survey_only'):
            self.fields['estimator'].config(text=('LiDAR SLAM 위치 수신 중 · 트레일러 관절각 미측정'
                if status.get('localization_ready') else 'LiDAR SLAM 준비 대기 · 출발 전 정지 필요'))
            self.fields['hint'].config(text='경로는 트레일러 직선 가정 · 모터 구동 꺼짐')
            if status.get('use_camera'):
                if not observation:
                    self.fields['camera'].config(text='카메라–LiDAR 대응 대기')
                elif observation.get('projected_pair'):
                    self.fields['camera'].config(text='양쪽 차체 점군 대응 · 후보 선택 보조')
                elif not status.get('require_camera'):
                    self.fields['camera'].config(text=('카메라 보조 · 두 구조물 확인'
                        if observation.get('camera_confirmed') else 'LiDAR 우선 · 카메라 확인 대기'))
            else:
                self.fields['camera'].config(text='영상·BBox 참고용 · 공간 탐지는 LiDAR 사용')

    def show_hand_push_stage(self, status):
        remaining = (status or {}).get('hand_push_remaining_m')
        color = ''
        if remaining is None:
            label = '손밀기 탐색 · 공간 확인 중'
        elif remaining > 0:
            label = f'공간 확인 · 정지 지점까지 약 {remaining:.2f} m'
        else:
            label = '지금 멈추세요 · 정지 후 시작 버튼'
            color = '#b03a2e'
            if not self.hand_push_stop_alerted:
                self.hand_push_stop_alerted = True
                self.root.bell()
        self.fields['stage'].config(text=label, foreground=color)

    def draw(self):
        message = self.fresh('map', 10.)
        source = '주차 검출 지도 /parking/detection_map'
        if message is None:
            message = self.fresh('slam_map', 10.)
            source = 'SLAM 지도 /map · 주차 공간은 별도 판정'
        canvas = self.canvas
        if message is None:
            self.map_stream_label.config(text='지도 갱신 대기 · /map 또는 /parking/detection_map 발행을 확인하세요')
            return
        import numpy as np
        info = message.info
        if info.width<=0 or info.height<=0 or len(message.data)!=info.width*info.height:
            self.map_stream_label.config(text='지도 형식 오류')
            return
        self.map_stream_label.config(text=f'{source} · {info.resolution:.2f}m 격자 · 좌표 {message.header.frame_id}')
        key = (source, message.header.frame_id, message.header.stamp.sec, message.header.stamp.nanosec, info.width, info.height)
        if key != self.map_key:
            self.map_data = np.asarray(message.data, dtype=np.int16).reshape(info.height, info.width)
            self.map_key = key
        o = info.origin
        origin = [o.position.x, o.position.y, quaternion_yaw(o.orientation)]
        observation = self.fresh('observation') or {}
        if observation.get('frame_id') != message.header.frame_id:
            observation = {}
        state = self.fresh('state', 1.)
        scan_view = self.ros.scan_in_frame(message.header.frame_id, self.fresh('scan', .75))
        # Follow the bay (or the vehicle); fall back to the map centre.
        center = None
        if self.vars['follow'].get() == 'bay' and observation.get('bay_polygon'):
            center = np.mean(observation['bay_polygon'], axis=0)
        elif state and state.get('valid') and state.get('state'):
            center = np.asarray(state['state'][:2])
        if center is None and scan_view is not None:
            center = np.asarray(scan_view[1][:2])
        if center is None:
            c, s = math.cos(origin[2]), math.sin(origin[2])
            half = np.array([info.width, info.height])*info.resolution/2
            center = np.array(origin[:2])+[c*half[0]-s*half[1], s*half[0]+c*half[1]]
        rgb, self.view = core.render_view(self.map_data, info.resolution, origin, center,
                                          self.vars['span'].get(), MAP_SIZE)
        self.photo = self.tk.PhotoImage(data=core.ppm(rgb), format='PPM')
        canvas.delete('all')
        canvas.create_image(0, 0, image=self.photo, anchor='nw')
        for wall in observation.get('wall_points') or []:
            self.dots(wall, '#404040', 1)
        for structure in observation.get('structure_points') or []:
            self.dots(structure, '#1f4fd1', 2)
        if scan_view is not None:
            points, laser_pose = scan_view
            self.dots(points[::max(1, len(points)//800)], '#29b6f6', 1)
            x, y, yaw = laser_pose
            (px, py), (qx, qy) = self.view.pixel([[x, y], [x+.4*math.cos(yaw), y+.4*math.sin(yaw)]])
            canvas.create_line(px, py, qx, qy, fill='#d35400', width=3, arrow='last')
            canvas.create_text(px+8, py+8, text='LiDAR', fill='#d35400', anchor='nw')
        if observation.get('bay_polygon'):
            points = self.view.pixel(observation['bay_polygon'])
            canvas.create_polygon(*points.ravel().tolist(), outline='#1e8449' if observation.get('valid') else '#d4ac0d',
                                  fill='', width=3)
        path = self.fresh('survey_path' if observation.get('survey_only') else 'path', 600.)
        if path is not None and path.header.frame_id == message.header.frame_id and len(path.poses) > 1:
            points = self.view.pixel([[p.pose.position.x, p.pose.position.y] for p in path.poses])
            canvas.create_line(*points.ravel().tolist(), fill='#e67e22', width=2)
        if state and state.get('valid') and state.get('state'):
            x, y, yaw = state['state'][:3]
            (px, py), (qx, qy) = self.view.pixel([[x, y], [x+.5*math.cos(yaw), y+.5*math.sin(yaw)]])
            canvas.create_line(px, py, qx, qy, fill='#c0392b', width=3, arrow='last')
            canvas.create_oval(px-4, py-4, px+4, py+4, fill='#c0392b', outline='')

    def dots(self, points, color, radius):
        for px, py in self.view.pixel(points):
            self.canvas.create_rectangle(px-radius, py-radius, px+radius, py+radius, fill=color, outline='')

    def close(self):
        from tkinter import messagebox
        if self.process is not None and self.process.poll() is None:
            if not messagebox.askyesno('종료', '테스트가 실행 중입니다. 종료하고 창을 닫을까요?'):
                return
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
        if self.ros is not None:
            self.ros.close()
        if self.sequence_file is not None:
            self.sequence_file.unlink(missing_ok=True)
        if self.alarm_process is not None and self.alarm_process.poll() is None:
            self.alarm_process.terminate()
        self.root.destroy()


def main():
    import argparse
    import tkinter as tk
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview', action='store_true', help='Open layout only, without ROS or hardware control')
    args = parser.parse_args()
    root = tk.Tk()
    TestWindow(root, preview=args.preview)
    root.mainloop()


if __name__ == '__main__':
    main()
