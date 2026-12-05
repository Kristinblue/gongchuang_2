#!/usr/bin/env python3
"""轻量级实车运行同步录制：同时记录串口收发、任务状态、目标偏差与预览 MJPEG 视频。"""

import argparse
from datetime import datetime
import pathlib
import signal
import threading
import time
import urllib.request

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_interfaces.msg import Command, Feedback, MatchState, Objects


CMD_NAMES = {
    Command.STRAIGHT: 'STRAIGHT(01)',
    Command.TURN: 'TURN(02)',
    Command.GRAB: 'GRAB(03)',
    Command.CAMERA: 'CAMERA(04)',
    Command.TURN_ANGLE: 'TURN_ANGLE(05)',
    Command.ANGLE_CALIB: 'ANGLE_CALIB(06)',
    Command.STRAIGHT_DIS: 'STRAIGHT_DIS(07)',
    Command.STOP: 'STOP(08)',
}


class RunRecorder(Node):
    """订阅控制命令、底层回包、状态切换和锁定目标，写同一时间轴 trace.txt。"""

    def __init__(self, log_file, x0=640.0, y0=630.0):
        super().__init__('run_recorder')
        self.t0 = time.monotonic()
        self.x0 = x0
        self.y0 = y0
        self._lock = threading.Lock()
        self._fp = open(log_file, 'w', encoding='utf-8', buffering=1)
        self._last_angle = None
        self._last_target_log = 0.0
        self._last_state = None
        self.cmd_count = 0
        self.fb_count = 0

        self.write_line(f'# START {datetime.now().isoformat(timespec="seconds")} x0={x0} y0={y0}')
        self.create_subscription(Command, 'robot/command', self.on_command, 20)
        self.create_subscription(Feedback, 'robot/feedback', self.on_feedback, 50)
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MatchState, 'match/state', self.on_state, state_qos)
        target_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Objects, 'task/target', self.on_target, target_qos)

    def write_line(self, text: str):
        dt = time.monotonic() - self.t0
        with self._lock:
            self._fp.write(f'[{dt:7.3f}s] {text}\n')

    def on_command(self, msg: Command):
        self.cmd_count += 1
        name = CMD_NAMES.get(msg.command, f'CMD({msg.command:02d})')
        self.write_line(f'TX  {name:<17s} value={msg.value}')

    def on_feedback(self, msg: Feedback):
        self.fb_count += 1
        if msg.command == Feedback.STRAIGHT_DONE:
            self.write_line(f'RX  STRAIGHT_DONE     value={msg.value}')
        elif msg.command == Feedback.ANGLE:
            if self._last_angle != msg.value:
                self._last_angle = msg.value
                self.write_line(f'RX  ANGLE             deg={msg.value}')
        else:
            self.write_line(f'RX  FB({msg.command:02d})          value={msg.value}')

    def on_state(self, msg: MatchState):
        cur = (msg.stage, msg.phase, msg.note)
        if cur != self._last_state:
            self._last_state = cur
            tgt = f'{msg.target_name}:{msg.target_id}' if msg.target_known else '-'
            self.write_line(f'ST  {msg.stage}/{msg.phase or "-"} tgt={tgt} | {msg.note}')

    def on_target(self, msg: Objects):
        now = time.monotonic()
        if not msg.items or now - self._last_target_log < 0.08:
            return
        self._last_target_log = now
        it = msg.items[0]
        cx = 0.5 * (it.x1 + it.x2)
        by = it.y2
        dx = cx - self.x0
        dy = by - self.y0
        self.write_line(f'TGT {it.name}:{it.id} x={cx:.1f} y={by:.1f} dx={dx:+.1f} dy={dy:+.1f}')

    def close(self):
        with self._lock:
            if not self._fp.closed:
                self._fp.close()


def record_mjpeg(video_path: pathlib.Path, urls, stop_evt: threading.Event, t0: float, log_fn):
    writer = None
    frames = 0
    for url in urls:
        if stop_evt.is_set():
            break
        try:
            with urllib.request.urlopen(url, timeout=3.0) as resp:
                log_fn(f'VID connected {url}')
                buf = bytearray()
                while not stop_evt.is_set():
                    chunk = resp.read(4096)
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while True:
                        soi = buf.find(b'\xff\xd8')
                        if soi < 0:
                            del buf[:-1]
                            break
                        if soi > 0:
                            del buf[:soi]
                        eoi = buf.find(b'\xff\xd9', 2)
                        if eoi < 0:
                            break
                        jpg = bytes(buf[: eoi + 2])
                        del buf[: eoi + 2]
                        img = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is None:
                            continue
                        dt = time.monotonic() - t0
                        cv2.putText(img, f'{dt:.2f}s', (img.shape[1] - 95, 24),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
                        if writer is None:
                            fourcc = cv2.VideoWriter_fourcc(*'MJPG')
                            writer = cv2.VideoWriter(str(video_path), fourcc, 10.0, (img.shape[1], img.shape[0]))
                        writer.write(img)
                        frames += 1
                break
        except Exception as exc:
            log_fn(f'VID skip {url}: {exc}')
    if writer is not None:
        writer.release()
    log_fn(f'VID stopped frames={frames}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', default='', help='输出目录（默认 tools/logs/rec_<时间戳>）')
    parser.add_argument('--duration', type=float, default=120.0, help='最长录制秒数，按 Ctrl+C 可提前结束')
    parser.add_argument('--video-url', default='', help='指定 MJPEG 流地址（默认依次探测 18080/8080）')
    args = parser.parse_args()

    ts = datetime.now().strftime('%Y%m%d_%H%M%S')
    out_dir = pathlib.Path(args.out) if args.out else (pathlib.Path(__file__).resolve().parent / 'logs' / f'rec_{ts}')
    out_dir.mkdir(parents=True, exist_ok=True)
    trace_path = out_dir / 'trace.txt'
    video_path = out_dir / 'video.avi'

    rclpy.init()
    node = RunRecorder(trace_path)
    stop_evt = threading.Event()
    urls = [args.video_url] if args.video_url else ['http://127.0.0.1:18080/video', 'http://127.0.0.1:8080/video']
    vid_thread = threading.Thread(target=record_mjpeg, args=(video_path, urls, stop_evt, node.t0, node.write_line), daemon=True)
    vid_thread.start()

    def handle_sig(*_):
        stop_evt.set()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    deadline = time.monotonic() + max(1.0, args.duration)
    try:
        while not stop_evt.is_set() and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        stop_evt.set()
        vid_thread.join(timeout=3.0)
        print(f'[RecordRun] saved dir={out_dir} cmds={node.cmd_count} fb={node.fb_count}', flush=True)
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
