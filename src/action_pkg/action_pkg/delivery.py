"""仿真投放：用可见的本方安全区规划停车点，停车后重新解算。"""

import math

import cv2
import numpy as np

from vision_pkg.my_filter.bg_filter import CameraModel
from .utils.move_runner import MoveRunner
from .utils.my_timer import MyTimer, _ticks_ms


def fit_quad_pixels(pixels) -> np.ndarray | None:
    """在图像平面直接将安全区轮廓简化为 4 个原始角点（兼容 OpenCV 4.5+）。

    Args:
        pixels: N×2 像素顶点数组。

    Returns:
        4×2 四边形角点数组，无法构成凸四边形时返回 None。
    """
    pts = np.asarray(pixels, dtype=np.float32).reshape(-1, 1, 2)
    if len(pts) < 4:
        return None
    if len(pts) == 4:
        quad = pts.reshape(4, 2).astype(float)
        return quad if cv2.isContourConvex(pts) else None
    hull = cv2.convexHull(pts)
    if len(hull) < 4:
        return None
    if len(hull) == 4:
        return hull.reshape(4, 2).astype(float)
    perimeter = cv2.arcLength(hull, True)
    best = hull.reshape(-1, 2)
    for fraction in np.geomspace(0.002, 0.12, 36):
        approx = cv2.approxPolyDP(hull, float(fraction * perimeter), True).reshape(-1, 2)
        if len(approx) == 4:
            return approx.astype(float)
        if len(approx) > 4:
            best = approx
    # 若容差步进直接跨过 4 点，按共线面积最小依次剔除冗余中点，保留真实四角。
    cur = best.astype(float)
    while len(cur) > 4:
        v_prev = cur - np.roll(cur, 1, axis=0)
        v_next = np.roll(cur, -1, axis=0) - cur
        areas = np.abs(v_prev[:, 0] * v_next[:, 1] - v_prev[:, 1] * v_next[:, 0])
        cur = np.delete(cur, int(np.argmin(areas)), axis=0)
    return cur if len(cur) == 4 else None


def zone_pose(polygon, width, height, degrees, camera=(0.122, 0.149)):
    """返回朝向安全区的单位向量、前长边距离和前长边中心。"""
    pixels = np.asarray(polygon, dtype=float)
    if len(pixels) < 4 or not np.isfinite(pixels).all():
        return None
    if (pixels.min(axis=0) < 5).any() or (pixels.max(axis=0) > [width-6, height-6]).any():
        return None
    cam = CameraModel.from_config(camera)
    linear_pixels = cam.undistort_pixels(pixels, width, height)
    quad = fit_quad_pixels(linear_pixels)
    if quad is None:
        return None
    corners, down = cam.ground_points(quad, width, height, degrees, undistorted=True)
    if min(down) <= .02:
        return None
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    if np.any(lengths < .15):
        return None
    center = corners.mean(axis=0)
    candidates = []
    for i in range(4):
        length = float(lengths[i])
        adj_prev, adj_next = float(lengths[(i - 1) % 4]), float(lengths[(i + 1) % 4])
        adj_max, adj_min = max(adj_prev, adj_next), min(adj_prev, adj_next)
        opp_len = float(lengths[(i + 2) % 4])
        if not (.48 < length < .87 and length > adj_max + .02 and adj_min > .18 and adj_max < .72):
            continue
        if .5 * (length + opp_len) - .5 * (adj_prev + adj_next) <= .08:
            continue
        start, end = corners[i], corners[(i + 1) % 4]
        middle = (start + end) / 2
        direction = np.array([-edges[i, 1], edges[i, 0]]) / length
        if (center - middle) @ direction < 0:
            direction = -direction
        # 前沿靠近地面，远侧围栏上沿会把投影的短边拉长。
        depth = float(np.max((corners - middle) @ direction))
        gap = float(middle @ direction)
        if gap > 0 and .22 < depth < .65:
            candidates.append((direction, gap, middle))
    return min(candidates, key=lambda candidate: candidate[1], default=None)


class Delivery:
    """从合爪转入搬运，移动指令与原任务共用 MyCMD。"""

    def __init__(self, cmd, config, now_ms=_ticks_ms):
        self.cmd, self.config = cmd, config
        self.camera = CameraModel.from_config(config.get('calibration', (.122, .149)))
        self.timer = MyTimer(now_ms)
        self.clock = MyTimer(now_ms)
        self.runner = MoveRunner(cmd, now_ms=now_ms, allow_heading_goal=True)
        self.default_camera_deg = int(config.get('camera_deg', 25))
        self.settle_ms = int(config.get('camera_settle_ms', 700))
        self.timeout_ms = int(config.get('timeout_ms', 90000))
        self.clear_enabled = bool(config.get('clear_enabled', True))
        self.check_remain_cm = int(config.get('check_remain_cm', 15))
        self.check_camera_deg = int(config.get('check_camera_deg', 43))
        self.clear_min_forward_m = float(config.get('clear_min_forward_m', 0.21))
        self.clear_max_forward_m = float(config.get('clear_max_forward_m', 0.42))
        self.clear_half_width_m = float(config.get('clear_half_width_m', 0.12))
        self.clear_pre_turn_deg = int(config.get('clear_pre_turn_deg', 15))
        self.clear_sweep_deg = int(config.get('clear_sweep_deg', 80))
        self.clear_sweep_reach_m = float(config.get('clear_sweep_reach_m', 0.120))
        self.clear_max_attempts = int(config.get('clear_max_attempts', 2))
        self.clear_confirm_frames = int(config.get('clear_confirm_frames', 2))
        self.red_to_blue_deg = int(config.get('red_to_blue_deg', 0)) % 360
        self.angle_calib_enabled = bool(config.get('angle_calib_enabled', True))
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
        self.clear_stage = ''
        self.clear_attempts = 0
        self.clear_clean_hits = 0
        self.clear_obs_hits = 0
        self.remain_drive_cm = 0
        self.clear_advance_cm = 0
        self.last_sweep_net_deg = 0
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

    def home_heading(self) -> int:
        """返回正对本方安全区时的全局基准航向角（度）。按 Feedback.msg：红指向蓝为 0°。"""
        return (self.red_to_blue_deg + (180 if self.team == 'red' else 0)) % 360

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

    def _blocking_obstacle(self, objs):
        """找出爪前走廊内的最近干扰物，返回 (forward, right, obj) 或 None。"""
        cands = [obj for obj in (objs or ())
                 if obj.get('observed')
                 and obj.get('name') in ('green', 'black', 'orange', 'blue')]
        if not cands:
            return None
        pts = [((b[0] + b[2]) * 0.5, b[3]) for b in (obj['box'] for obj in cands)]
        ground, down = self.camera.ground_points(pts, self.config['width'], self.config['height'], self.camera_deg)
        # 紧贴紫色斜坡外侧的块在二维像素里易被误标成 in_safe_zone=True，改用已知斜坡距离上限直接筛选。
        max_fwd = min(self.clear_max_forward_m, self.remain_drive_cm / 100.0 + 0.19)
        hits = []
        for idx, obj in enumerate(cands):
            fwd, right = float(ground[idx][0]), float(ground[idx][1])
            if (down[idx] > 0.02 and self.clear_min_forward_m <= fwd <= max_fwd
                    and abs(right) <= self.clear_half_width_m):
                hits.append((fwd, right, obj))
        return min(hits, key=lambda item: item[0], default=None)

    def _start_final_deliver(self) -> None:
        """从当前位置执行剩余直行、开爪前推投放并退车掉头。"""
        self.phase = 'deliver'
        self.clear_stage = ''
        steps = []
        if self.remain_drive_cm > 0:
            steps.append(('drive', 'drive', self.remain_drive_cm, 3000 + abs(self.remain_drive_cm) * 150))
        steps.extend([
            ('open', 'open', 550, 550),
            ('push', 'drive', 12, 4500),
            ('retreat', 'drive', -38, 3000 + 38 * 150),
            ('leave_turn', 'turn', 180, 3000 + 180 * 95),
        ])
        self.runner.load(steps)
        self.note = '确认前方无干扰物，直行至斜坡前开爪投放'

    def run(self, detection, now_ns=0, objs=None, camera_ready=True):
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
                elif self.phase == 'seek' and current_name == 'clear_abort_back':
                    self.aligned_at = now_ns
                    self.note = '已退回安全区外，重新寻找并对准安全区'
                elif self.phase == 'clear_check':
                    if self.clear_stage == 'approach':
                        self.camera_deg = self.check_camera_deg
                        self.cmd.camera(self.camera_deg)
                        self.clear_stage = 'inspect'
                        self.clear_clean_hits = 0
                        self.clear_obs_hits = 0
                        self.note = f'已行至距开爪点 {self.remain_drive_cm} cm 检查位，压低相机检查干扰物'
                    elif self.clear_stage == 'sweep':
                        angle = self.cmd.angle
                        if angle is not None and self.zone_heading is not None:
                            delta = round((angle - self.zone_heading + 180) % 360 - 180)
                        else:
                            delta = -self.last_sweep_net_deg
                        ret_steps = []
                        if abs(delta) >= 2:
                            ret_steps.append(('clear_center', 'turn', delta, 3000 + abs(delta) * 95))
                        if self.clear_advance_cm >= 2:
                            ret_steps.append(('clear_back', 'drive', -self.clear_advance_cm,
                                              3000 + self.clear_advance_cm * 150))
                        if ret_steps:
                            self.clear_stage = 'center'
                            self.runner.load(ret_steps)
                            self.note = '侧拨完成，回正车头并退回检查位'
                        else:
                            self.clear_stage = 'inspect'
                            self.clear_clean_hits = 0
                            self.clear_obs_hits = 0
                            self.note = '侧拨后已正对安全区，复查前方干扰物'
                    elif self.clear_stage == 'center':
                        self.clear_advance_cm = 0
                        self.clear_stage = 'inspect'
                        self.clear_clean_hits = 0
                        self.clear_obs_hits = 0
                        self.note = '已回正至安全区方向，复查前方干扰物'
            return self.phase
        if self.phase == 'deliver':
            self.note = '投放和退车动作结束'
            return 'delivery_done'
        if self.phase == 'clear_check' and self.clear_stage == 'inspect':
            if not camera_ready or not self.timer.is_timeout(self.settle_ms):
                return self.phase
            obs = self._blocking_obstacle(objs)
            if obs is None:
                self.clear_obs_hits = 0
                self.clear_clean_hits += 1
                if self.clear_clean_hits >= self.clear_confirm_frames:
                    self._start_final_deliver()
            else:
                self.clear_clean_hits = 0
                self.clear_obs_hits += 1
                if self.clear_obs_hits >= 2:
                    if self.clear_attempts >= self.clear_max_attempts:
                        self.camera_deg = self.default_camera_deg
                        self.cmd.camera(self.camera_deg)
                        self.phase = 'seek'
                        self.clear_stage = ''
                        self.aligned_at = now_ns
                        self.runner.load([('clear_abort_back', 'drive', -45, 3000 + 45 * 150)])
                        self.note = '多次清障后前方仍有干扰物，退回安全区外重新对准'
                    else:
                        self.clear_attempts += 1
                        self.clear_obs_hits = 0
                        obs_fwd, obs_right, _ = obs
                        if obs_right < -0.02:
                            sweep_left = True
                        elif obs_right > 0.02:
                            sweep_left = False
                        else:
                            sweep_left = self.slot < 0
                        advance_cm = max(0, min(max(0, self.remain_drive_cm + 3),
                                                round((obs_fwd - self.clear_sweep_reach_m) * 100)))
                        pre = self.clear_pre_turn_deg if sweep_left else -self.clear_pre_turn_deg
                        sweep = -self.clear_sweep_deg if sweep_left else self.clear_sweep_deg
                        self.last_sweep_net_deg = pre + sweep
                        self.clear_stage = 'sweep'
                        steps = []
                        if abs(obs_right) < 0.04:
                            # 居中障碍先摆开爪头再斜向上步，防止直行先把它顶进安全区。
                            self.clear_advance_cm = round(advance_cm * math.cos(math.radians(self.clear_pre_turn_deg)))
                            steps.append(('clear_pre', 'turn', pre, 3000 + abs(pre) * 95))
                            if advance_cm >= 2:
                                steps.append(('clear_advance', 'drive', advance_cm, 3000 + advance_cm * 150))
                        else:
                            self.clear_advance_cm = advance_cm
                            if advance_cm >= 2:
                                steps.append(('clear_advance', 'drive', advance_cm, 3000 + advance_cm * 150))
                            steps.append(('clear_pre', 'turn', pre, 3000 + abs(pre) * 95))
                        steps.append(('clear_sweep', 'turn', sweep, 3000 + abs(sweep) * 95))
                        self.runner.load(steps)
                        self.note = (f'发现前方{"偏左" if sweep_left else "偏右"}干扰物（{obs_fwd:.2f} m），'
                                     f'第 {self.clear_attempts} 次上步 {advance_cm} cm 并闭爪向{"左" if sweep_left else "右"}侧拨开')
                    self.timer.restart()
            return self.phase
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
            if self.angle_calib_enabled and self.team in ('red', 'blue'):
                home = self.home_heading()
                calib_deg = round((home + heading) % 360) % 360
                self.cmd.angle_calib(calib_deg)
                self.zone_heading = home
            else:
                angle = self.cmd.angle
                self.zone_heading = None if angle is None else (angle - heading) % 360
            # 停在紫色斜坡外侧开爪，用前导铲把物块推过 1.17m 坡顶，铲尖停在坡面内侧不跨坡顶挂钩，前轮不进安全区。
            total_drive_cm = max(8, round((gap - .20) * 100))
            if self.clear_enabled:
                approach_cm = max(0, total_drive_cm - self.check_remain_cm)
                self.remain_drive_cm = total_drive_cm - approach_cm
                self.phase = 'clear_check'
                self.clear_attempts = 0
                self.clear_clean_hits = 0
                self.clear_obs_hits = 0
                self.last_sweep_net_deg = 0
                if approach_cm >= 3:
                    self.clear_stage = 'approach'
                    self.runner.load([('approach_clear', 'drive', approach_cm, 3000 + approach_cm * 150)])
                    self.note = f'新画面确认安全区已对准，先直行 {approach_cm} cm 至距开爪点 {self.remain_drive_cm} cm 处检查干扰物'
                else:
                    self.camera_deg = self.check_camera_deg
                    self.cmd.camera(self.camera_deg)
                    self.clear_stage = 'inspect'
                    self.note = '已接近开爪检查位，压低相机检查前方干扰物'
            else:
                self.remain_drive_cm = total_drive_cm
                self._start_final_deliver()
        else:
            self.phase = 'align_zone'
            self.note = '靠近安全区对准点，停车后用新画面复核'
            self.aligned_at = now_ns
            if not aligned:
                # 对准某一半格后，整个安全区仍须在 70° 视野内。
                waypoint = target - .85 * direction
                distance = float(np.linalg.norm(waypoint))
                if distance >= .05:
                    if waypoint[0] < 0:
                        turn = round(math.degrees(math.atan2(-waypoint[1], -waypoint[0])))
                        drive_cm = -round(distance * 100)
                    else:
                        turn = round(math.degrees(math.atan2(waypoint[1], waypoint[0])))
                        drive_cm = round(distance * 100)
                    final_turn = round((heading - turn + 180) % 360 - 180)
                    steps = []
                    if turn:
                        steps.append(('turn', 'turn', turn, 3000 + abs(turn) * 95))
                    steps.append(('drive', 'drive', drive_cm, 3000 + abs(drive_cm) * 150))
                    if final_turn:
                        steps.append(('turn', 'turn', final_turn, 3000 + abs(final_turn) * 95))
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
        return zone_pose(polygon, self.config['width'], self.config['height'], self.camera_deg, self.camera)
