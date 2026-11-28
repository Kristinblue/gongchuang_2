"""仿真投放：用可见的本方安全区规划停车点，停车后重新解算。"""

import math

import cv2
import numpy as np

from vision_pkg.my_filter.bg_filter import ground_points
from .utils.move_runner import MoveRunner
from .utils.my_timer import MyTimer, _ticks_ms


def zone_pose(polygon, width, height, degrees, camera):
    """返回朝向安全区的单位向量、前长边距离和前长边中心。"""
    pixels = np.asarray(polygon, dtype=float)
    if len(pixels) < 4 or not np.isfinite(pixels).all():
        return None
    if (pixels.min(axis=0) < 5).any() or (pixels.max(axis=0) > [width-6, height-6]).any():
        return None
    ground, down = ground_points(pixels, width, height, degrees, camera)
    if min(down) <= .02:
        return None
    rect = cv2.minAreaRect(ground.astype(np.float32))
    short, long = sorted(rect[1])
    # 前沿靠近地面，远侧围栏上沿会把投影的短边拉长。
    if not (.22 < short < .61 and .49 < long < .86 and long-short > .08):
        return None
    center = np.asarray(rect[0])
    contour = ground.astype(np.float32)
    corners = cv2.approxPolyDP(contour, .025, True).reshape(-1, 2)
    candidates = []
    for start, end in zip(corners, np.roll(corners, -1, axis=0)):
        edge = end-start
        length = np.linalg.norm(edge)
        if not (.48 < length < .87):
            continue
        middle = (start+end)/2
        direction = np.array([-edge[1], edge[0]]) / length
        if (center-middle) @ direction < 0:
            direction = -direction
        gap = float(middle @ direction)
        if gap > 0:
            candidates.append((direction, gap, middle))
    return min(candidates, key=lambda candidate: candidate[1], default=None)


class Delivery:
    """从合爪转入搬运，移动指令与原任务共用 MyCMD。"""

    def __init__(self, cmd, config, now_ms=_ticks_ms):
        self.cmd, self.config = cmd, config
        self.timer = MyTimer(now_ms)
        self.clock = MyTimer(now_ms)
        self.runner = MoveRunner(cmd, now_ms=now_ms, allow_heading_goal=True)
        self.default_camera_deg = int(config.get('camera_deg', 25))
        self.settle_ms = int(config.get('camera_settle_ms', 700))
        self.timeout_ms = int(config.get('timeout_ms', 90000))
        self.camera_deg = self.default_camera_deg
        self.reset()

    def reset(self):
        self.phase, self.note = 'seek', ''
        self.runner.reset()
        self.camera_deg = self.default_camera_deg
        self.held = True
        self.samples = []
        self.last_frame = None
        self.zone_heading = None
        self.aligned_at = 0
        self.timer.reset()
        self.clock.reset()

    @property
    def subphase(self) -> str:
        """当前动作序列的子步骤类型（turn / drive / open）。"""
        return self.runner.current_kind

    @property
    def moves(self):
        """兼容外部状态查看的待执行步骤列表。"""
        return self.runner.steps

    def start(self, team, kind):
        self.reset()
        self.team = team
        # 从场地内正对安全区时，物资在左，橙色伤员在右。
        self.slot = .15 if kind == 'orange' else -.15
        self.cmd.camera(self.camera_deg)
        self.timer.start()
        self.clock.start()
        self.note = '夹爪保持闭合，寻找本方安全区'

    def check_heading(self, heading):
        """开爪前检查车头，偏了就保持闭爪停车。"""
        angle = self.cmd.angle
        if angle is not None and heading is not None and abs((angle-heading+180)%360-180) <= 8:
            return True
        self.cmd.move_stop()
        self.note = '投放前车头偏离方向或角度未知，保持闭爪停车'
        return False

    def _before_step(self, name, kind, _value):
        if kind == 'open':
            if not self.check_heading(self.zone_heading):
                return False
            self.held = False
        elif name == 'leave_turn':
            # 退车退出斜坡后先合爪再掉头，防止开爪下压前导铲挂地或扫到散落块。
            self.cmd.grab(1)
        return True

    def run(self, detection, now_ns=0):
        """用当前感知帧更新一次搬运动作，返回任务阶段。"""
        # 开爪后最多再短推和退车，时间到也要留出退车动作。
        if self.held and self.clock.is_timeout(self.timeout_ms):
            self.note = '投放超时，停车'
            return 'delivery_timeout'
        if self.runner.active:
            current_name = self.runner.current_name
            current_kind = self.runner.current_kind
            status = self.runner.step(before_next=self._before_step)
            if status == 'timeout':
                if current_name == 'push':
                    self.runner.load([
                        ('retreat', 'drive', -38, 3000 + 38*150),
                        ('leave_turn', 'turn', 180, 3000 + 180*95),
                    ])
                    self.note = '投放短推触边，直接直线退车离开安全区'
                    return self.phase
                if current_name == 'leave_turn':
                    self.runner.reset()
                    self.cmd.move_stop()
                    self.note = '投放后掉头超时，已完成退车，继续搜寻'
                    return 'delivery_done'
                self.note = '投放转向超时，停车' if current_kind == 'turn' else '投放直行未收到到位回包，停车'
                return 'delivery_timeout'
            if status == 'aborted':
                return 'delivery_timeout'
            if status == 'done':
                self.timer.restart()
                if self.phase == 'align_zone':
                    self.aligned_at = now_ns
                    self.note = '对准动作结束，停车等新画面复核'
            return self.phase
        if self.phase == 'deliver':
            self.note = '投放和退车动作结束'
            return 'delivery_done'
        if not self.timer.is_timeout(self.settle_ms):
            return self.phase

        pose = self.read_pose(detection)
        if pose is None:
            self.samples.clear()
            if self.phase == 'seek':
                if self.timer.is_timeout(8000):
                    self.runner.load([('seek_back', 'drive', -25, 5000)])
                    self.note = '搜寻安全区超时未看全，后退拉开视野'
                else:
                    self.cmd.move_turn(650)
            elif self.timer.is_timeout(4500):
                self.phase = 'seek'
                self.timer.restart()
            return self.phase

        self.cmd.move_stop()
        stamp = detection.header.stamp
        capture = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.last_frame is not None and capture <= self.last_frame:
            return self.phase
        self.last_frame = capture
        direction, gap, middle = pose
        right = np.array([-direction[1], direction[0]])
        target = middle + right * self.slot
        heading = math.degrees(math.atan2(direction[1], direction[0]))
        lateral = float(target @ right)
        self.samples.append((heading, gap, lateral))
        if len(self.samples) < 3:
            return self.phase
        if (np.ptp(self.samples, axis=0) > [6, .08, .08]).any():
            self.samples.pop(0)
            return self.phase

        self.samples.clear()
        aligned = abs(heading) <= 4 and abs(lateral) <= .04 and .25 < gap < 1.15
        if self.phase == 'align_zone' and aligned:
            self.phase = 'deliver'
            angle = self.cmd.angle
            self.zone_heading = None if angle is None else (angle-heading)%360
            # 停在紫色斜坡外侧开爪，用前导铲把物块推过 1.17m 坡顶，铲尖停在坡面内侧不跨坡顶挂钩，前轮不进安全区。
            drive_cm = max(8, round((gap - .20) * 100))
            self.runner.load([
                ('drive', 'drive', drive_cm, 3000 + abs(drive_cm)*150),
                ('open', 'open', 550, 550),
                ('push', 'drive', 12, 4500),
                ('retreat', 'drive', -38, 3000 + 38*150),
                ('leave_turn', 'turn', 180, 3000 + 180*95),
            ])
            self.note = '新画面确认安全区已对准，按距离直行投放'
        else:
            self.phase = 'align_zone'
            self.note = '靠近安全区对准点，停车后用新画面复核'
            self.aligned_at = now_ns
            if not aligned:
                # 对准某一半格后，整个安全区仍须在 70° 视野内。
                waypoint = target - .85 * direction
                turn = round(math.degrees(math.atan2(waypoint[1], waypoint[0])))
                distance = float(np.linalg.norm(waypoint))
                if distance >= .05:
                    drive_cm = round(distance*100)
                    final_turn = round((heading-turn+180)%360-180)
                    steps = [
                        ('turn', 'turn', turn, 3000 + abs(turn)*95),
                        ('drive', 'drive', drive_cm, 3000 + abs(drive_cm)*150),
                        ('turn', 'turn', final_turn, 3000 + abs(final_turn)*95),
                    ]
                else:
                    turn_h = round(heading)
                    steps = [('turn', 'turn', turn_h, 3000 + abs(turn_h)*95)]
                self.runner.load(steps)
            else:
                self.cmd.move_stop()
        self.timer.restart()
        return self.phase

    def read_pose(self, detection):
        """只解算本方 OK 的安全区，并跳过对准前的图像。"""
        if detection is None or not detection.ok or detection.flag != self.team[0] + '_safety':
            return None
        stamp = detection.header.stamp
        capture = stamp.sec * 1_000_000_000 + stamp.nanosec
        if capture <= self.aligned_at:
            return None
        polygon = [(p.x, p.y) for p in detection.polygon]
        return zone_pose(polygon, self.config['width'], self.config['height'], self.camera_deg, (.122, .149))
