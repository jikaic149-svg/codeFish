"""Independent raw camera recorder with clickable recording controls."""
import argparse
from collections import deque
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import messagebox

import cv2

ROOT = Path(__file__).resolve().parents[1]
WINDOW = 'Raw Camera Preview'


def camera_index(value):
    index = int(value)
    if index < 0:
        raise argparse.ArgumentTypeError('摄像头索引必须为 0 或正整数，不是 COM 串口号')
    return index


def positive_number(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('数值必须大于 0 且有限')
    return number


class RawRecording:
    """Write each received BGR frame once; timestamps retain real capture timing."""
    def __init__(self, folder, camera, fps, frame_size, reported_fps):
        self.width, self.height = frame_size
        if min(frame_size) < 2 or self.width % 2 or self.height % 2:
            raise ValueError('MP4 需要偶数宽高；请通过 --width 和 --height 指定，不会自动裁剪原图')
        if not math.isfinite(fps) or fps <= 0:
            raise ValueError('无法确定实际采集帧率，请等待预览稳定后重试')
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        name = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.path = folder / f'raw-camera{camera}-{name}.mp4'
        if any(self.path.with_suffix(suffix).exists() for suffix in ('.mp4', '.csv', '.json')):
            raise FileExistsError(self.path)
        self.fps = fps
        self.frames = 0
        self.first_time = self.last_time = None
        self.metadata = dict(camera=camera, width=self.width, height=self.height,
                             encoder_fps=fps, reported_camera_fps=reported_fps if math.isfinite(reported_fps) else None,
                             created_utc=datetime.now(timezone.utc).isoformat(),
                             overlays=False, generated_duplicate_frames=0,
                             timestamp_basis='Software receipt time, not sensor exposure time',
                             format='Unannotated BGR frames compressed as MP4/mp4v; not sensor RAW')
        self.writer = cv2.VideoWriter(str(self.path), cv2.CAP_FFMPEG,
                                      cv2.VideoWriter_fourcc(*'mp4v'), fps, frame_size)
        if not self.writer.isOpened():
            self.writer.release()
            raise RuntimeError(f'MP4 编码器无法打开输出文件：{self.path}')
        try:
            self.csv_file = self.path.with_suffix('.csv').open('x', encoding='utf-8', newline='')
        except OSError:
            self.writer.release()
            raise
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(('frame', 'receipt_monotonic_s', 'elapsed_s'))
        print(f'开始原始录像：{self.path}，编码 {fps:.2f} FPS', flush=True)

    def write(self, frame, received_at):
        if frame.shape != (self.height, self.width, 3):
            raise RuntimeError('采集分辨率发生变化，已停止录像；请重新选择采集参数')
        if self.first_time is None:
            self.first_time = received_at
        self.writer.write(frame)
        self.csv_writer.writerow((self.frames, f'{received_at:.9f}', f'{received_at-self.first_time:.9f}'))
        self.last_time = received_at
        self.frames += 1

    def close(self, reason='stopped'):
        self.writer.release()
        self.csv_file.close()
        check = cv2.VideoCapture(str(self.path))
        try:
            encoded_frames = int(check.get(cv2.CAP_PROP_FRAME_COUNT))
            check.set(cv2.CAP_PROP_POS_FRAMES, max(0, self.frames-1))
            ok, image = check.read()
            verified = (self.frames > 0 and encoded_frames == self.frames and ok
                        and image.shape[:2] == (self.height, self.width))
        finally:
            check.release()
        elapsed = self.last_time-self.first_time if self.frames > 1 else 0.
        actual_fps = (self.frames-1)/elapsed if elapsed > 0 else None
        self.metadata.update(frames=self.frames, encoded_frames=encoded_frames,
                             actual_receipt_fps=actual_fps,
                             receipt_span_s=elapsed, playback_duration_s=self.frames/self.fps,
                             stop_reason=reason, video_verified=bool(verified))
        with self.path.with_suffix('.json').open('x', encoding='utf-8') as handle:
            json.dump(self.metadata, handle, ensure_ascii=False, indent=2)
        if not verified:
            raise RuntimeError(f'录像保存校验未通过，保留已有文件供检查：{self.path}')
        print(f'已保存并核对 {self.frames} 帧：{self.path}', flush=True)
        if actual_fps and abs(actual_fps/self.fps-1) > .05:
            print('提示：采集速度有变化，MP4 回放时间可能有偏差；分析时请使用配套 CSV 时间戳。', flush=True)


def preview_image(frame, camera, fps, recording):
    image = frame.copy()  # Preview text must never enter the saved camera frames.
    state = f'REC {recording.frames}' if recording is not None else 'PREVIEW'
    cv2.putText(image, f'CAM {camera} | {state} | measured {fps:.1f} fps',
                (12, 26), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255) if recording else (0, 255, 0), 2)
    cv2.putText(image, 'Use the recording control window to start / stop',
                (12, 52), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    return image


def main(argv=None):
    parser = argparse.ArgumentParser(description='独立摄像头原始录像，不加载 YOLO、不连接机器鱼。')
    parser.add_argument('--camera', type=camera_index, help='摄像头端口索引，例如 0、1、2；省略时交互输入')
    parser.add_argument('--fps', type=positive_number, default=30., help='向相机请求的帧率，默认 30；驱动可能忽略')
    parser.add_argument('--width', type=int, help='请求宽度；须与 --height 一起设置，默认保留相机尺寸')
    parser.add_argument('--height', type=int, help='请求高度')
    parser.add_argument('--output', type=Path, default=Path('build/records/raw-camera'),
                        help='输出目录；相对路径以工程根目录为基准')
    args = parser.parse_args(argv)
    if (args.width is None) != (args.height is None) or args.width is not None and min(args.width, args.height) <= 0:
        parser.error('--width 与 --height 必须同时指定为正整数')
    if args.camera is None:
        try:
            args.camera = camera_index(input('输入摄像头端口索引（0 / 1 / 2 ...，回车选择 0）：').strip() or '0')
        except (ValueError, argparse.ArgumentTypeError) as error:
            parser.error(str(error))
    output = (ROOT / args.output).resolve()
    capture = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW if os.name == 'nt' else cv2.CAP_ANY)
    recording = None
    controls = None
    pending = dict(toggle=False, exit=False)
    receipts = deque(maxlen=120)
    preview_started = None
    try:
        if not capture.isOpened():
            raise RuntimeError(f'打不开摄像头 {args.camera}；请检查索引、摄像头权限，并先关闭上位机视觉或其他占用程序')
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        if args.width is not None:
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        capture.set(cv2.CAP_PROP_FPS, args.fps)
        reported_fps = capture.get(cv2.CAP_PROP_FPS)
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        controls = tk.Tk()
        controls.title(f'摄像头 {args.camera} · 原始录像控制')
        status = tk.StringVar(master=controls, value='正在预览，尚未录制；请等待画面稳定至少 1 秒')
        status_label = tk.Label(controls, textvariable=status, fg='#b45309', font=('Microsoft YaHei UI', 12),
                                wraplength=560, justify='left')
        status_label.pack(padx=20, pady=14)
        record_button = tk.Button(controls, text='● 开始录制', width=24, height=2,
                                 font=('Microsoft YaHei UI', 12), bg='#15803d', fg='white',
                                 command=lambda: pending.update(toggle=True))
        record_button.pack(padx=20, pady=6)
        tk.Button(controls, text='保存并退出', command=lambda: pending.update(exit=True)).pack(pady=6)
        tk.Label(controls, text=f'保存目录：{output}\n预览文字不会写入视频', wraplength=560,
                 justify='left').pack(padx=20, pady=12)
        controls.protocol('WM_DELETE_WINDOW', lambda: pending.update(exit=True))
        print(f'摄像头 {args.camera}；输出目录：{output}\n点击“开始录制／停止并保存”按钮操作。', flush=True)
        while True:
            ok, frame = capture.read()
            received_at = time.monotonic()
            if not ok or frame is None or not frame.size:
                raise RuntimeError('摄像头画面读取失败，已停止；此前录像会尝试保存')
            if preview_started is None:
                preview_started = received_at
                print(f'实际采集尺寸：{frame.shape[1]}×{frame.shape[0]}；驱动报告帧率：{reported_fps:g} FPS', flush=True)
            receipts.append(received_at)
            span = receipts[-1]-receipts[0]
            measured_fps = (len(receipts)-1)/span if span > 0 else 0.
            if recording is not None:
                recording.write(frame, received_at)
                elapsed = received_at-recording.first_time
                status.set(f'● 录制中  |  {elapsed:.1f} 秒  |  已写入 {recording.frames} 帧\n{recording.path.name}')
                status_label.configure(fg='#dc2626')
            cv2.imshow(WINDOW, preview_image(frame, args.camera, measured_fps, recording))
            controls.update_idletasks()
            controls.update()
            key = cv2.waitKey(1) & 0xff
            if pending['exit'] or key in (ord('q'), ord('Q'), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if pending['toggle'] or key in (ord('r'), ord('R')):
                pending['toggle'] = False
                if recording is not None:
                    status.set('正在保存并校验录像，请稍候……')
                    status_label.configure(fg='#b45309')
                    record_button.configure(state='disabled')
                    controls.update_idletasks()
                    finished, recording = recording, None
                    finished.close()
                    status.set(f'✓ 保存成功：{finished.frames} 帧\n{finished.path}')
                    status_label.configure(fg='#15803d')
                    record_button.configure(text='● 开始新录像', bg='#15803d', state='normal')
                elif received_at-preview_started < 1.:
                    status.set('画面尚未稳定，请预览至少 1 秒后再次点击“开始录制”。')
                    status_label.configure(fg='#b45309')
                else:
                    height, width = frame.shape[:2]
                    recording = RawRecording(output, args.camera, measured_fps, (width, height), reported_fps)
                    status.set(f'● 已开始录制\n{recording.path}')
                    status_label.configure(fg='#dc2626')
                    record_button.configure(text='■ 停止并保存', bg='#dc2626')
    except (OSError, RuntimeError, ValueError, cv2.error) as error:
        if controls is not None:
            messagebox.showerror('录像出错', str(error), parent=controls)
        raise
    finally:
        capture.release()
        try:
            if recording is not None:
                recording.close('interrupted' if sys.exc_info()[0] else 'exit')
                if controls is not None:
                    messagebox.showinfo('录像已保存', f'已保存并校验 {recording.frames} 帧：\n{recording.path}', parent=controls)
        finally:
            cv2.destroyAllWindows()
            if controls is not None:
                controls.destroy()
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError, cv2.error) as error:
        print(f'录像未正常完成：{error}', file=sys.stderr)
        raise SystemExit(1)
