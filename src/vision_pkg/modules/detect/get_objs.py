"""
这个是对外暴露的得到比较纯净的物体列表，都是Objs类的实例
这里经过背景过滤
"""

import numpy as np

from ..my_filter.bg_filter import BackgroundFilter
from .objs import Objs, to_targets


class GetObjs:
    """完成地平线背景过滤和跨帧物体编号记忆。"""

    LABELS = ('orange', 'blue', 'green', 'black', 'bsafe', 'rsafe')
    BLOCK_NAMES = ('orange', 'blue', 'green', 'black')

    def __init__(self, config, width=1280, height=720):
        self.labels = list(self.LABELS)
        tracking = config.get('tracking', {})
        self.objects = Objs(width, height, tracking.get('max_dist_px', 150), tracking.get('lost_frames', 6))
        self.background_filter = BackgroundFilter(**config.get('background_filter', {}))
        self.detections = (np.empty((0, 4)), np.empty(0, dtype=int), np.empty(0))

    def process(self, frame, boxes, classes, scores, ready=True, camera_deg=None):
        """接收独立推理节点的检测结果，执行地平线过滤与跨帧跟踪。

        Args:
            frame: 当前帧 BGR 图像数组。
            boxes: 检测框列表或数组。
            classes: 类别索引列表或数组。
            scores: 置信度列表或数组。
            ready: 相机俯角是否已稳定；未稳定时清空旧视角记忆。
            camera_deg: 当前相机俯角（度）。

        Returns:
            包含当前观测与短暂记忆项的物块字典列表。
        """
        # ROS 版从 PerceptionNode 直接进 process()。boxes、classes、scores 已经由 YOLO 节点算好。
        if not ready:
            self.reset()
        self.detections = self.background_filter.filter(boxes, classes, scores, frame.shape, camera_deg if ready else None)
        # Objs 在帧之间保留物块 ID。ROS 感知节点另用同帧的 OpenCV 轮廓标出区内物块。
        targets = to_targets(*self.detections, self.labels)
        return self.objects.update([obj for obj in targets if obj['name'] in self.BLOCK_NAMES])

    def reset(self):
        """换相机位置或重新执行任务时清空物体记忆。"""
        self.objects.reset()
