"""从原工程迁移的 OpenCV 图像采集模块。"""

import re
from contextlib import suppress
from pathlib import Path

import cv2
import numpy as np


class ImgsRecorder:
    """按间隔保存 OpenCV 图像的采集器，JPEG 编码和写入同步执行。"""

    def __init__(self, path: Path, frame_name: str = 'frame', interval: int = 10) -> None:
        """初始化图片采集器。

        Args:
            path: 图片直接保存到此目录。
            frame_name: 保存文件名前缀，默认为 frame。
            interval: 抽帧间隔，默认为 10。
        """
        if interval <= 0:
            raise ValueError('[ImgsRecorder] interval 必须大于 0')

        self.session_dir = path
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self.frame_name = frame_name
        self.interval = interval

        # 记录本次拍摄的状态
        self.frame_count = 0  # 记录经历了多少帧
        self.saved_count = 0  # 记录实际保存了多少张
        pattern = re.compile(rf'{re.escape(frame_name)}_([0-9]+)\.jpg')
        indexes = (int(match[1]) for entry in self.session_dir.iterdir() if (match := pattern.fullmatch(entry.name)))
        self.next_index = max(indexes, default=-1) + 1

    @staticmethod
    def _save_image(img, file_path: Path) -> None:
        """使用 OpenCV 保存一张原始 BGR 图像。

        Args:
            img: uint8 BGR NumPy 数组，不包含 UI 的录制提示标记。
            file_path: JPEG 文件完整路径。

        Raises:
            TypeError: 输入不是 uint8 NumPy 数组。
            ValueError: 图像不是三通道 BGR。
            OSError: JPEG 编码或写入失败。
        """
        if not isinstance(img, np.ndarray) or img.dtype != np.uint8:
            raise TypeError('[ImgsRecorder] img 必须是 uint8 NumPy 数组')
        if img.ndim != 3 or img.shape[2] != 3:
            raise ValueError('[ImgsRecorder] img 必须是三通道 BGR 图像')

        try:
            encoded, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        except cv2.error as error:
            raise OSError(f'[ImgsRecorder] JPEG 编码失败: {file_path}') from error
        if not encoded:
            raise OSError(f'[ImgsRecorder] JPEG 编码失败: {file_path}')

        output = file_path.open('xb')
        try:
            with output:
                output.write(jpeg)
        except OSError:
            with suppress(OSError):
                file_path.unlink()
            raise

    def record_frames(self, img) -> None:
        """执行抽帧保存（在主循环中持续调用）。"""
        self.frame_count += 1
        if self.frame_count < self.interval:
            return

        while True:
            # 拼装文件名。使用 {:04d} 补齐 4 位数字，如 frame_0012.jpg，方便电脑排序查看
            file_path = self.session_dir / f'{self.frame_name}_{self.next_index:04d}.jpg'
            try:
                # 调用 API 真正保存图片！
                self._save_image(img, file_path)
            except FileExistsError:
                self.next_index += 1
                continue
            break

        self.next_index += 1
        self.saved_count += 1
        self.frame_count = 0
