"""通过终端控制抽帧保存 ROS 2 相机原图。"""

import os
import sys
from pathlib import Path
from threading import Lock, Thread

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

from ..utils.imgs_recorder import ImgsRecorder


DEFAULT_PATH = 'assets/data'
DEFAULT_FRAME_NAME = 'frame'


def read_path() -> str:
    """读取保存路径，交互终端可直接在默认路径末尾编辑。"""
    if not sys.stdin.isatty():
        return input(f'保存路径 [{DEFAULT_PATH}]> ')

    import readline

    readline.set_startup_hook(lambda: readline.insert_text(DEFAULT_PATH))
    try:
        return input('保存路径> ')
    finally:
        readline.set_startup_hook()


class DataCollector(Node):
    """将订阅到的原图交给 ImgsRecorder，终端控制每次采集。"""

    def __init__(self) -> None:
        super().__init__('DataCollector')
        self.interval = self.declare_parameter('interval', 10).value
        if self.interval <= 0:
            raise ValueError('[DataCollector] interval 必须大于 0')

        self.lock = Lock()
        self.recorder = None
        self.recording = False
        self.camera_subscription = self.create_subscription(Image, 'camera/image', self.on_frame, qos_profile_sensor_data)

    def run(self) -> None:
        """依次读取保存路径、文件名前缀和采集命令。"""
        print('[DataCollector] 输入 quit 或按 Ctrl+C 退出。')
        while True:
            entered_path = read_path().strip()
            if entered_path.lower() == 'quit':
                return
            if entered_path.startswith('\\') and not entered_path.startswith('\\\\'):
                entered_path = DEFAULT_PATH + entered_path
            try:
                path = Path(entered_path.replace('\\', os.sep) or DEFAULT_PATH).expanduser().resolve()
                if path.exists() and not path.is_dir():
                    print(f'[DataCollector] 保存路径不是目录: {path}')
                    continue
            except (OSError, RuntimeError, ValueError) as error:
                print(f'[DataCollector] 路径无效: {error}')
                continue

            frame_name = input(f'文件名前缀 [{DEFAULT_FRAME_NAME}]> ').strip() or DEFAULT_FRAME_NAME
            while any(char in '<>:"/\\|?*' or ord(char) < 32 for char in frame_name):
                print('[DataCollector] 文件名前缀不能包含路径分隔符或特殊字符。')
                frame_name = input(f'文件名前缀 [{DEFAULT_FRAME_NAME}]> ').strip() or DEFAULT_FRAME_NAME

            print(f'[DataCollector] 保存到 {path}，文件名为 {frame_name}_0000.jpg 格式。')
            print('[DataCollector] start 开始或继续，pause 暂停，stop 停止并重新选择路径，quit 退出。')
            while True:
                command = input('collect> ').strip().lower()
                if command == 'quit':
                    return
                if command == 'stop':
                    self.stop()
                    break
                if command == 'start':
                    self.start(path, frame_name)
                elif command == 'pause':
                    self.pause()
                elif command:
                    print('[DataCollector] 请输入 start、pause、stop 或 quit。')

    def start(self, path: Path, frame_name: str) -> None:
        """开始采集，或在暂停后用同一采集器继续。"""
        with self.lock:
            if self.recording:
                print('[DataCollector] 正在采集。')
                return

            if self.recorder is None:
                try:
                    self.recorder = ImgsRecorder(path, frame_name, self.interval)
                except OSError as error:
                    print(f'[DataCollector] 无法使用保存路径: {error}')
                    return
            self.recording = True
            print(f'[DataCollector] 正在采集，已保存 {self.recorder.saved_count} 张。')
            if not self.count_publishers(self.camera_subscription.topic_name):
                print(f'[DataCollector] 正在等待 {self.camera_subscription.topic_name} 的相机画面。')

    def pause(self) -> None:
        """暂停保存，保留当前编号和抽帧计数。"""
        with self.lock:
            if not self.recording:
                print('[DataCollector] 当前未在采集。')
                return
            self.recording = False
            print(f'[DataCollector] 已暂停，已保存 {self.recorder.saved_count} 张。')

    def stop(self) -> None:
        """结束本次采集并报告保存数量。"""
        with self.lock:
            self.recording = False
            if self.recorder is not None:
                print(f'[DataCollector] 已停止，本次保存 {self.recorder.saved_count} 张到 {self.recorder.session_dir}。')
                self.recorder = None

    def on_frame(self, image: Image) -> None:
        """处理采图节点发布的 BGR8 图像，兼容带行填充的帧。"""
        width, height, step = image.width, image.height, image.step
        if image.encoding != 'bgr8' or not width or not height or step < width * 3 or len(image.data) != height * step:
            return

        with self.lock:
            if not self.recording:
                return
            frame = np.frombuffer(image.data, dtype=np.uint8).reshape(height, step)
            frame = frame[:, :width * 3].reshape(height, width, 3)
            try:
                self.recorder.record_frames(frame)
            except OSError as error:
                self.recording = False
                self.get_logger().error(f'[DataCollector] 保存失败，已暂停。处理后输入 start 重试：{error}')


def main() -> int:
    """主线程读取终端，执行器线程接收图像。"""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = DataCollector()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        worker = Thread(target=executor.spin)
        worker.start()
        try:
            node.run()
        except (EOFError, KeyboardInterrupt):
            print()
        finally:
            executor.shutdown()
            worker.join()
            node.stop()
    except ValueError as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
