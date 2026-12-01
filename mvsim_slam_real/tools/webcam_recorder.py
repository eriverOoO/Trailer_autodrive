#!/usr/bin/env python3
"""Record a Logitech webcam to MP4 from a standalone desktop window."""

from datetime import datetime
from pathlib import Path
import subprocess
import tempfile
import tkinter as tk
from tkinter import ttk


def logitech_cameras():
    cameras = []
    for device in sorted(Path('/dev/v4l/by-id').glob('*-video-index0')):
        if not device.exists():
            continue
        video_node = device.resolve().name
        sys_device = (Path('/sys/class/video4linux') / video_node / 'device').resolve()
        for parent in (sys_device, *sys_device.parents):
            try:
                vendor = (parent / 'idVendor').read_text().strip()
            except OSError:
                continue
            if vendor.lower() == '046d':
                cameras.append(device)
            break
    return cameras


class WebcamRecorder:
    def __init__(self, root):
        self.root = root
        self.output_dir = Path(__file__).resolve().parents[1] / 'log' / 'webcam'
        self.output_path = None
        self.process = None
        self.error_log = None
        self.closing = False
        self.stopping = False
        self.status = tk.StringVar(value='로지텍 웹캠을 연결한 뒤 녹화 시작을 누르세요.')

        root.title('웹캠 녹화')
        root.resizable(False, False)
        root.protocol('WM_DELETE_WINDOW', self.close)
        panel = ttk.Frame(root, padding=20)
        panel.pack(fill='both', expand=True)
        ttk.Label(panel, text=f'저장 폴더  {self.output_dir}').pack(anchor='w')
        ttk.Label(panel, textvariable=self.status, wraplength=420).pack(
            anchor='w', pady=(10, 16))
        buttons = ttk.Frame(panel)
        buttons.pack(anchor='w')
        self.start_button = ttk.Button(buttons, text='녹화 시작', command=self.start)
        self.start_button.pack(side='left')
        self.stop_button = ttk.Button(buttons, text='녹화 종료', command=self.stop,
                                      state='disabled')
        self.stop_button.pack(side='left', padx=(8, 0))

    def start(self):
        cameras = logitech_cameras()
        if not cameras:
            self.status.set('로지텍 웹캠을 찾을 수 없어요. USB 연결을 확인하세요.')
            return
        if len(cameras) > 1:
            self.status.set('녹화할 로지텍 웹캠 한 대만 연결해 주세요.')
            return

        self.output_path = self.output_dir / f'webcam_{datetime.now():%Y%m%d_%H%M%S_%f}.mp4'
        try:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            self.error_log = tempfile.TemporaryFile()
            self.process = subprocess.Popen(
                ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-n', '-stdin',
                 '-abort_on', 'empty_output', '-f', 'v4l2', '-input_format', 'mjpeg',
                 '-video_size', '640x480', '-framerate', '30', '-i', str(cameras[0]),
                 '-an', '-c:v', 'libx264', '-preset', 'ultrafast', '-pix_fmt', 'yuv420p',
                 str(self.output_path)],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=self.error_log,
                start_new_session=True,
            )
        except OSError as exc:
            if self.error_log is not None:
                self.error_log.close()
                self.error_log = None
            self.status.set(f'녹화를 시작할 수 없어요.\n{exc}')
            return

        self.start_button.configure(state='disabled')
        self.stop_button.configure(state='normal')
        self.status.set('카메라를 여는 중…')
        self.root.after(100, self.check_recording)

    def check_recording(self):
        exit_code = self.process.poll()
        if exit_code is None:
            if not self.stopping and self.output_path.exists():
                self.status.set(f'녹화 중 · {self.output_path.name}')
            self.root.after(100, self.check_recording)
            return

        self.process.stdin.close()
        log_size = self.error_log.seek(0, 2)
        self.error_log.seek(max(0, log_size - 1200))
        error = self.error_log.read().decode(errors='replace').strip()
        self.error_log.close()
        self.error_log = None
        self.process = None
        self.stopping = False
        self.stop_button.configure(state='disabled')
        self.start_button.configure(state='normal')
        if exit_code == 0 and self.output_path.is_file():
            self.status.set(f'저장 완료 · {self.output_path.name}')
            if self.closing:
                self.root.destroy()
        else:
            self.status.set(f'녹화 오류 · {error or f"FFmpeg 종료 코드 {exit_code}"}')
        self.closing = False

    def stop(self):
        if self.stopping:
            return
        self.stopping = True
        self.stop_button.configure(state='disabled')
        self.status.set('녹화를 종료하고 파일을 저장하는 중…')
        self.request_ffmpeg_stop()

    def request_ffmpeg_stop(self):
        if self.process.stdin.closed:
            return
        try:
            self.process.stdin.write(b'q')
            self.process.stdin.close()
        except BrokenPipeError:
            pass

    def close(self):
        if self.process is None:
            self.root.destroy()
        else:
            self.closing = True
            self.stop()


def main():
    root = tk.Tk()
    recorder = WebcamRecorder(root)
    try:
        root.mainloop()
    finally:
        if recorder.process is not None:
            recorder.request_ffmpeg_stop()
            recorder.process.wait()
            recorder.error_log.close()


if __name__ == '__main__':
    main()
