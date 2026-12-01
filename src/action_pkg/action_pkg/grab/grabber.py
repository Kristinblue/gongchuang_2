"""
这个是最外层封装好的，直到抓取，对外只要用grab就行，然后才是转运

整个流程是 search--track--check--grab
check之后可能还会需要打散，scatter，直到check成功才会grab，否则二者重复，或者目标丢失。
scatter次数最多三次，否则一直前进打散会走的很偏
整个check失败就回退到search
"""

import math

from vision_pkg.detect.objs import bottom_center
from vision_pkg.my_filter.bg_filter import CameraModel, project_row
from ..utils.move_runner import MoveRunner
from ..utils.my_timer import MyTimer, _ticks_ms


class Grabber:
    """锁定追踪到的物块，用新画面判断何时合爪。"""

    def __init__(self, cmd, x0, config, now_ms=_ticks_ms):
        self.cmd, self.x0, self.config = cmd, x0, config
        self.camera = CameraModel.from_config(config.get('calibration')) if config else None
        self.timer = MyTimer(now_ms)
        self.phase_timer = MyTimer(now_ms)
        self.watch = MyTimer(now_ms)
        self.runner = MoveRunner(cmd, now_ms=now_ms)
        self.reset()

    def reset(self):
        self.target_key = None
        self.reacquire_key, self.reacquire_hits = None, 0
        self.anchor = None
        self.anchor_deg = None
        self.last_target = None
        self.verify_point = None
        self.verify_key = None
        self.camera_deg = self.config.get('camera_deg', 55)
        self.phase, self.note = 'camera', ''
        # 预览要显示的对准量，只在 approach / near 阶段有值。
        self.dx, self.dy = None, None
        self.dead_x, self.goal_y = None, None
        self.aimed = False
        self.hits, self.misses = 0, 0
        self.scatter_count = 0
        self.regripped = 0
        self.aborted_target = None
        self.stuck = False
        self._watch_phase, self._watch_point, self._watch_angle = None, None, None
        self._retreat_cm = 0
        self._sweep_deg = 28
        self.runner.reset()
        self.timer.reset()
        self.phase_timer.reset()
        self.watch.reset()

    def fill_aim_state(self, match):
        """把这一帧的对准量写进状态消息，供预览叠加 dx/dy 与死区。

        Args:
            match: 要填的 robot_interfaces/msg/MatchState 消息。
        """
        if self.dx is None:
            return
        match.dx, match.dy = self.dx, self.dy
        match.dead_x, match.goal_y = self.dead_x, self.goal_y
        match.aimed = self.aimed

    def _safety_ahead(self, safety_zones, min_y_ratio=.26):
        """判断车前正中区域是否紧邻或正对任一方安全区。"""
        if not safety_zones:
            return False
        width, height = self.config['width'], self.config['height']
        min_y = min_y_ratio * height
        left, right = self.x0 - .32 * width, self.x0 + .32 * width
        for poly in safety_zones:
            if len(poly) < 3:
                continue
            xs = [pt[0] for pt in poly]
            ys = [pt[1] for pt in poly]
            if max(ys) >= min_y and max(xs) >= left and min(xs) <= right:
                return True
        return False

    def start(self, target, camera_deg=None, near=False):
        self.reset()
        self.anchor = target
        self.anchor_deg = camera_deg
        if near:
            self.camera_deg = self.config['near_camera_deg']
            self.phase = 'near_camera'
        else:
            # 先只低头观察：停在抓取角画面上，看过效果再决定是否前进。
            self.phase = 'aim'
        self.cmd.camera(self.camera_deg)
        self.note = '追踪到位，压低相机并等待新画面'
        self.timer.start()
        self.phase_timer.start()

    def run(self, objs, camera_ready=True, safety_zones=None):
        """返回 grab（继续）、search（重新找）或 grab_closed（合爪后停车）。"""
        # 只有 aim / approach / near 在对准物块，其他阶段画面上的 dx/dy 清空。
        if self.phase not in ('aim', 'approach', 'near'):
            self.dx = self.dy = None
            self.aimed = False
        if self.phase == 'retreat_search':
            if not self.runner.active:
                if not self.phase_timer.is_timeout(350):
                    return 'grab'
                self.runner.load([('back', 'drive', -abs(self._retreat_cm), self.config['scatter_drive_timeout_ms'])])
                return 'grab'
            status = self.runner.step()
            if status in ('done', 'timeout'):
                self.cmd.move_stop()
                return 'search'
            return 'grab'
        if self.phase == 'aim':
            # track 后直接低头：画面稳定就开爪，写死前进一段再合爪。
            self.cmd.move_stop()
            self.hits = self.misses = 0
            if not self.phase_timer.is_timeout(self.config['camera_settle_ms']):
                return 'grab'
            self.show_aim(objs)
            self.cmd.grab(0)
            self.runner.reset()
            self.runner.load([('aim', 'drive', self.config.get('aim_forward_cm', 8),
                               self.config['scatter_drive_timeout_ms'])])
            self.phase = 'forward'
            self.note = f"低头后开爪，写死前进 {self.config.get('aim_forward_cm', 8)} cm"
            self.phase_timer.restart()
            return 'grab'
        if self.phase == 'forward':
            status = self.runner.step()
            if status == 'timeout':
                return self.retry('前进未收到到位回包，停车重新搜寻', release=True)
            if status != 'done':
                return 'grab'
            self.cmd.move_stop()
            self.cmd.grab(1)
            self.timer.restart()
            self.phase, self.note = 'close', '前进到位，合爪'
            self.hits = 0
            self.phase_timer.restart()
            return 'grab'
        if self.timer.is_timeout(self.config['timeout_ms']):
            return self.retry('抓取对准超时，重新搜寻', release=self.phase in ('near','close','retreat','verify','scatter'))
        if not camera_ready:
            self.cmd.move_stop()
            self.hits = 0
            return 'grab'
        if self.phase == 'close':
            if self.phase_timer.is_timeout(self.config['settle_ms']):
                self.cmd.move_straight_dis(-7)
                self.phase, self.note = 'retreat', '合爪后退开物块堆'
                self.phase_timer.restart()
            return 'grab'
        if self.phase == 'retreat':
            if self.phase_timer.is_timeout(900):
                # 后退末段仍挤在爪口的旁块，低头换角度后可能被绿块遮掉。
                carried = self.in_jaw(objs, .68)
                self.misses = self.misses+1 if self.wrong_load(carried) else 0
                if self.misses >= self.config['confirm_frames']:
                    return self.start_scatter('后退后爪口仍有旁块', safety_zones)
            if not self.cmd.straight_done and self.phase_timer.is_timeout(self.config['scatter_drive_timeout_ms']):
                return self.retry('合爪后退未收到到位回包，开爪重新搜寻', release=True)
            if self.cmd.straight_done:
                self.misses = 0
                self.cmd.move_stop()
                self.camera_deg = self.config['verify_deg']
                self.cmd.camera(self.camera_deg)
                self.phase, self.note = 'verify', '停车低头，只检查爪口范围'
                self.phase_timer.restart()
            return 'grab'
        if self.phase == 'verify':
            return self.verify(objs, safety_zones)
        if self.phase == 'scatter':
            return self.scatter()
        if self.phase == 'scatter_check':
            return self.after_scatter(objs)
        adjusting_camera = self.phase in ('camera', 'near_camera')
        if adjusting_camera and not self.phase_timer.is_timeout(self.config['camera_settle_ms']):
            return 'grab'

        target = self.find_target(objs)
        if target is None:
            self.cmd.move_stop()
            self.hits = 0
            self.misses += 1
            if self.misses >= self.config['lost_frames']:
                if self.phase == 'near' and self.jaw_blocked(objs):
                    return self.start_scatter('近处丢失目标，爪口仍有物块', safety_zones)
                if self.phase == 'near':
                    self.aborted_target = self.last_target or self.anchor
                    return self.retry('抓取近处丢失目标，直线后退重新搜寻', release=True, retreat_cm=18)
                return self.retry(f'抓取目标丢失（{self.phase}），重新搜寻')
            return 'grab'
        self.misses = 0
        self.last_target = target

        x1, y1, x2, y2 = target['box']
        width, height = self.config['width'], self.config['height']
        if x2 <= 16 or x1 >= width - 16 or x2 <= x1 or y2 <= y1:
            return self.retry('抓取目标超出画面，重新搜寻', release=self.phase == 'near', retreat_cm=18)
        x, y = bottom_center(target)
        y_min, y_max = self.config['y_min'], self.config['y_max']

        if adjusting_camera:
            self.hits += 1
            if self.hits >= self.config['confirm_frames']:
                if self.phase == 'camera':
                    self.cmd.grab(0)
                    self.phase = 'approach'
                    self.note = '已开爪，低速接近物块'
                else:
                    self.phase = 'near'
                    self.note = '近处画面已稳定，复核合爪位置'
                self.phase_timer.restart()
                self.hits = 0
            return 'grab'
        if not self.phase_timer.is_timeout(self.config['settle_ms']):
            return 'grab'

        dx = x - self.x0
        near = self.phase == 'near'
        align = 2*self.config['align_px']
        if near:
            # 走到爪尖附近时，目标能搭进来一部分就值得先试抓。
            align = max(align, min(.08*width, (x2-x1)/4))
        else:
            # approach 阶段只差几十像素就原地大角度转车，车容易卡在物块前；按块宽放宽，交给近处死区去收。
            align = max(align, min(.08*width, (x2-x1)/4))
        # 连续指令却没看到车动或航向变化，判定下位机没执行，停车自检。
        if self.stuck:
            return 'grab'
        if self._motion_stuck(x, y):
            self.cmd.move_stop()
            self.stuck = True
            self.note = '指令已发但下位机没有动作，已停车'
            return 'grab'
        if near:
            # 近处同类物块横挡在原目标前，直接把它作为下一次对准的目标。
            blockers = [obj for obj in self.visible_blocks(objs)
                        if obj['name'] == target['name'] and not obj['in_safe_zone']
                        and obj['box'][3] >= y+.06*height
                        and obj['box'][0] <= x <= obj['box'][2]]
            if blockers:
                front = max(blockers, key=lambda obj: obj['box'][3])
                self.cmd.move_stop()
                self.anchor = front
                self.target_key = front['name'], front['id']
                self.hits = 0
                self.note = '同类近块挡在原目标前，重新对准近块'
                return 'grab'
        # 旁块一直堵在爪口时也能打散，避免一直退回又靠近。
        if near and self.phase_timer.is_timeout(5500) and self.jaw_blocked(objs, target):
            return self.start_scatter('爪口一直被旁块挡住', safety_zones)
        if (y2 > height-2 or (near and y > y_max)) and (not near or abs(dx) > align):
            # 底边贴边或太近时稍微退回，等完整框回到合爪范围再确认。
            self.hits = 0
            self.cmd.move_turn(0)
            self.cmd.move_straight(-40)
            self.note = '物块太近，低速退回合爪范围'
            return 'grab'
        # 爪尖已经搭到目标前部就可尝试合爪，后退后的单块复查决定能否转运。
        goal = y_min - .05*height if near else self.config['near_y']
        if near and target['name'] == 'orange':
            goal = min(goal, .76 * height)
        # 记下这一帧的对准量，预览画面上画 dx/dy 和死区。
        self.dx, self.dy = int(dx), int(y - goal)
        self.dead_x, self.goal_y = int(align), int(goal)
        self.aimed = abs(dx) <= align and y >= goal and (near or y1 >= 2)
        if self.aimed:
            self.cmd.move_stop()
            self.hits += 1
            if self.hits >= self.config['confirm_frames']:
                if near:
                    self.cmd.grab(1)
                    self.timer.restart()  # 合爪后的后退、复核有自己的时间，避免吃完对准的剩余时间。
                    self.phase = 'close'
                    self.hits = 0
                    self.note = f'先合爪，准备后退。底边 ({x:.0f}, {y:.0f})'
                else:
                    self.anchor, self.target_key = target, None
                    self.reacquire_key, self.reacquire_hits = None, 0
                    self.last_target = None
                    self.anchor_deg = self.camera_deg
                    self.camera_deg = self.config['near_camera_deg']
                    self.cmd.camera(self.camera_deg)
                    self.phase = 'near_camera'
                    self.hits = 0
                    self.note = '已接近，进一步压低相机检查爪口'
                self.phase_timer.restart()
            return 'grab'

        self.hits = 0
        if abs(dx) > align:
            # 离爪口还有距离时允许小幅边走边转，贴近后只转正。
            can_advance = y < goal - 35 and (abs(dx) < 48 or (not near and x1 <= self.x0 <= x2))
            self.cmd.move_straight(45 if can_advance else 0)
            turn = max(30, min(75, abs(dx)))
            self.cmd.move_turn(int(turn if dx > 0 else -turn))
        else:
            self.cmd.move_turn(0)
            speed = min(self.config['forward_px'], 100) if near else self.config['forward_px']
            self.cmd.move_straight(min(speed, max(40, int((goal-y)*2))))
        return 'grab'

    @staticmethod
    def visible_blocks(objs):
        return [obj for obj in objs if obj['name'] in ('green','black','orange','blue')
                and obj['observed']]

    def jaw_blocked(self, objs, target=None):
        """只检查爪口前很近、横向与爪口重叠的旁块。"""
        half = .06*self.config['width']
        height = self.config['height']
        left, right = self.x0-half, self.x0+half
        # 只拦挡在中间并且和目标一样近的旁块。靠侧的块留到合爪后复查。
        near_y = .92*height
        if target is not None:
            near_y = max(.72*height, target['box'][3]-.05*height)
        return any(obj is not target and obj['box'][3] >= near_y
                   and obj['box'][0] <= right and obj['box'][2] >= left
                   for obj in self.visible_blocks(objs))

    def in_jaw(self, objs, min_y):
        """只数爪口内的框。低头后物块在画面里会上移。"""
        half = .26*self.config['width']
        return [obj for obj in self.visible_blocks(objs)
                if obj['box'][3] >= min_y*self.config['height']
                and obj['box'][2] >= self.x0-half and obj['box'][0] <= self.x0+half]

    def wrong_load(self, carried):
        return len(carried) > 1 or any(obj['name'] != self.anchor['name'] for obj in carried)

    def verify(self, objs, safety_zones=None):
        """换俯角后用当前帧重新数块，旧跟踪 ID 不参与计数。"""
        if not self.phase_timer.is_timeout(self.config['camera_settle_ms']):
            return 'grab'
        width, height = self.config['width'], self.config['height']
        carried = self.in_jaw(objs, .17)
        wrong = self.wrong_load(carried)
        self.misses = self.misses+1 if wrong else 0
        if self.misses >= self.config['confirm_frames']:
            return self.start_scatter('合爪复查发现多块或错块', safety_zones)
        if carried and not wrong:
            obj = carried[0]
            x1, y1, x2, y2 = obj['box']
            x, y = bottom_center(obj)
            # 72° 爪口深处物块底边可贴至画面最底行 y2=height；纵置橙块较长，顶边可贴至 y1=0。
            top_ok = y1 >= 1 or (obj['name'] == 'orange' and y >= .50*height)
            complete = (1 <= x1 < x2 <= width - 1 and top_ok and y2 <= height and
                        y >= .23*height and
                        (obj['name'] != 'green' or x2-x1 <= .55*width))
            key = obj['name'], obj['id']
            self.target_key = key
            ready = complete and abs(x-self.x0) <= .10*width
            stable = (self.verify_key == (key, ready) and self.verify_point is not None and
                      abs(x-self.verify_point[0]) <= 35 and abs(y-self.verify_point[1]) <= 35)
            self.hits = self.hits+1 if stable else 1
            self.verify_key = key, ready
            self.verify_point = (x,y)
            if self.hits >= self.config['confirm_frames']:
                if ready:
                    self.target_key = key
                    self.note = '已用新画面确认爪口只有一个目标'
                    return 'grab_closed'
                if self.regripped < 2 and y >= .23*height and abs(x-self.x0) <= .20*width:
                    # 后退后只看到原目标类别的一块，松开，直接从近处重新对准。
                    attempts = self.regripped+1
                    scatters = self.scatter_count
                    self.cmd.grab(0)
                    self.start(obj, self.camera_deg, near=True)
                    self.regripped = attempts
                    self.scatter_count = scatters
                    self.note = '只带到目标一部分，松爪后重新靠近'
                    return 'grab'
        else:
            self.hits = 0
            self.verify_point = None
            self.verify_key = None
        if self.phase_timer.is_timeout(self.config['camera_settle_ms'] + 1700):
            return self.retry('无法确认只抓到一个，开爪重新搜寻', release=True)
        return 'grab'

    def _sweep_direction(self, safety_zones):
        """有安全区在画面时优先向远离安全区一侧摆头，否则交替左右侧拨。"""
        if safety_zones:
            pts = [pt for poly in safety_zones if len(poly) >= 3 for pt in poly]
            if pts:
                cx = sum(pt[0] for pt in pts) / len(pts)
                return 1 if cx < self.x0 else -1
        return 1 if self.scatter_count % 2 else -1

    def start_scatter(self, note, safety_zones=None):
        self.runner.reset()
        self.cmd.move_stop()
        if self.scatter_count >= self.config['scatter_attempts']:
            self.aborted_target = self.last_target or self.anchor
            return self.retry('局部打散次数用完，直线后退重新搜寻', release=True, retreat_cm=22)
        self.scatter_count += 1
        # 全程保持闭爪：避免张爪露出 110mm 前导铲把物块一路推入安全区。
        self.cmd.grab(1)
        angle = int(self.config.get('scatter_sweep_deg', 28))
        self._sweep_deg = angle * self._sweep_direction(safety_zones)
        self.phase = 'scatter'
        self.note = f'{note}，闭爪向{"右" if self._sweep_deg > 0 else "左"}侧拨散'
        self.hits = 0
        self.misses = 0
        self.verify_point = None
        self.verify_key = None
        self.phase_timer.restart()
        self.timer.restart()
        return 'grab'

    def scatter(self):
        cfg = self.config
        # 闭爪稳定后用尖楔形爪头横向侧拨并回正后退，不直推物块进安全区。
        if not self.runner.active:
            if not self.phase_timer.is_timeout(cfg['settle_ms']):
                return 'grab'
            drive_timeout = cfg['scatter_drive_timeout_ms']
            turn_timeout = 3000 + abs(self._sweep_deg) * 95
            self.runner.load([
                ('sweep', 'turn', self._sweep_deg, turn_timeout),
                ('center', 'turn', -self._sweep_deg, turn_timeout),
                ('back', 'drive', -cfg['scatter_back_cm'], drive_timeout),
            ])
            return 'grab'
        status = self.runner.step()
        if status == 'timeout':
            return self.retry('打散侧拨未收到到位回包，停车重新搜寻', release=True)
        if status == 'done':
            self.camera_deg = cfg['camera_deg']
            self.cmd.camera(self.camera_deg)
            self.phase, self.note = 'scatter_check', '侧拨后停车退开，看看近处能不能再夹'
            self.phase_timer.restart()
        return 'grab'

    def after_scatter(self, objs):
        """在当前画面找回可抓的一块，避免刚拨开就转身搜寻。"""
        if not self.phase_timer.is_timeout(self.config['camera_settle_ms']):
            return 'grab'
        height = self.config['height']
        candidates = [obj for obj in self.visible_blocks(objs)
                      if obj['name'] == self.anchor['name'] and not obj['in_safe_zone']
                      and obj['box'][3] >= .30*height]
        # 打散后需要重新选一块。多块同色时按底边远近选，连续确认后再走。
        target = max(candidates, key=lambda obj: (obj['box'][3], -abs(bottom_center(obj)[0]-self.x0)), default=None)
        key = (target['name'],target['id']) if target else None
        self.hits = (self.hits+1 if key == self.verify_key else 1) if key else 0
        self.verify_key = key
        # 相机稳定后，连续看不到同类目标就交回搜寻，无需等满转向时间。
        self.misses = 0 if candidates else self.misses + 1
        if self.misses >= self.config['lost_frames']:
            return self.retry('打散后近处没有目标，重新搜寻')
        if self.phase_timer.is_timeout(self.config['settle_ms']+5000):
            return self.retry('打散后未能重新对准，重新搜寻')
        if self.hits >= self.config['confirm_frames']:
            self.cmd.move_stop()
            # 打散后车已经退远，先回到爪口再判断是否还堵，避免隔着一段距离空拨。
            self.anchor, self.anchor_deg = target, self.camera_deg
            self.target_key = key
            self.phase = 'approach'
            self.hits = self.misses = 0
            self.timer.restart()
            self.phase_timer.restart()
            self.note = '打散后重新看到目标，直接靠近再夹'
        else:
            self.cmd.move_stop()
        return 'grab'

    def find_target(self, objs):
        # 压低相机会让感知重建 ID。停车时先按同类和横向位置重新对应，
        # 连续看到同一新 ID 后再前进，靠近时始终用新 ID 锁定。
        candidates = [obj for obj in objs if obj['name'] == self.anchor['name']
                      and obj['observed'] and not obj['in_safe_zone']]
        adjusting_view = self.phase in ('camera', 'near_camera', 'aim')
        if self.target_key is not None:
            exact = next((obj for obj in candidates if (obj['name'], obj['id']) == self.target_key), None)
            if exact is not None or adjusting_view or self.last_target is None:
                return exact
            lx, ly = bottom_center(self.last_target)
            by_pos = sorted(
                (((bottom_center(obj)[0] - lx) ** 2 + (bottom_center(obj)[1] - ly) ** 2) ** .5, obj)
                for obj in candidates
            )
            by_pos = [pair for pair in by_pos if pair[0] <= 85]
            if len(by_pos) == 1 or (len(by_pos) > 1 and by_pos[1][0] - by_pos[0][0] >= 30):
                self.target_key = by_pos[0][1]['name'], by_pos[0][1]['id']
                return by_pos[0][1]
            return None
        x = bottom_center(self.anchor)[0]
        nearby = [(abs(bottom_center(obj)[0]-x), obj) for obj in candidates
                  if abs(bottom_center(obj)[0]-x) <= 180]
        width, height = self.config['width'], self.config['height']
        old_y = bottom_center(self.anchor)[1]
        expect_y = (project_row(old_y, height, width, self.camera_deg - self.anchor_deg, camera=self.camera, x=x)
                    if adjusting_view and self.anchor_deg is not None else None)
        if adjusting_view and old_y >= height-3:
            # 旧框贴底时只知道原目标很近。按新旧俯角投影确定近处下界，按到投影点的距离区分并排块与近前块。
            min_y = .55*height if expect_y is None else max(.30*height, min(.55*height, expect_y - 35))
            ref_y = .55*height if expect_y is None else expect_y
            close = sorted(
                ((math.hypot(bottom_center(obj)[0] - x, obj['box'][3] - ref_y), obj)
                 for _, obj in nearby if obj['box'][3] >= min_y),
                key=lambda pair: pair[0],
            )
            if not close or (len(close) > 1 and close[1][0] - close[0][0] < 25):
                self.reacquire_key, self.reacquire_hits = None, 0
                return None
            target = close[0][1]
            key = target['name'], target['id']
            self.reacquire_hits = self.reacquire_hits+1 if key == self.reacquire_key else 1
            self.reacquire_key = key
            if self.reacquire_hits < self.config['confirm_frames']:
                return None
            nearby = [(0, target)]
        elif expect_y is not None:
            # 俯角变大后，原目标通常上移。横向靠得太近时，用预测行区分前后的物块。
            nearby = [(dx+abs(bottom_center(obj)[1]-expect_y), obj) for dx,obj in nearby
                      if abs(bottom_center(obj)[1]-expect_y) <= 150]
        nearby.sort(key=lambda pair: pair[0])
        if not nearby or (len(nearby) > 1 and nearby[1][0]-nearby[0][0] < 25):
            return None
        target = nearby[0][1]
        self.hits = 0
        self.target_key = target['name'], target['id']
        return target

    def show_aim(self, objs):
        """算这一帧的对准量给预览画死区和 dx/dy，不驱动任何动作。

        Args:
            objs: 当前帧的物块列表。
        """
        target = self.find_target(objs)
        if target is None:
            self.dx = self.dy = None
            self.aimed = False
            return
        x1, y1, x2, y2 = target['box']
        width = self.config['width']
        x, y = bottom_center(target)
        align = max(2*self.config['align_px'], min(.08*width, (x2-x1)/4))
        goal = self.config['near_y']
        self.dx, self.dy = int(x - self.x0), int(y - goal)
        self.dead_x, self.goal_y = int(align), int(goal)
        self.aimed = abs(self.dx) <= self.dead_x and self.dy >= 0

    def _motion_stuck(self, x, y):
        """指令一直在发，但画面目标和 STM32 航向都不变时判定卡住。

        Args:
            x: 目标底边中心的横向像素坐标。
            y: 目标底边中心的纵向像素坐标。

        Returns:
            连续 stuck_ms 没有位移和转向变化时返回 True。
        """
        if self.phase != self._watch_phase:
            self._watch_phase, self._watch_point, self._watch_angle = self.phase, (x, y), self.cmd.angle
            self.watch.restart()
            return False
        px, py = self._watch_point
        turned = (self.cmd.angle is not None and self._watch_angle is not None
                  and abs((self.cmd.angle - self._watch_angle + 180) % 360 - 180) >= 2)
        if turned or abs(x - px) >= 4 or abs(y - py) >= 4:
            self._watch_point, self._watch_angle = (x, y), self.cmd.angle
            self.watch.restart()
            return False
        return self.watch.is_timeout(self.config.get('stuck_ms', 4000))

    def retry(self, note, release=False, retreat_cm=20):
        self.runner.reset()
        self.cmd.move_stop()
        if release:
            self.cmd.grab(0)
            self._retreat_cm = retreat_cm
            self.phase = 'retreat_search'
            self.note = note
            self.phase_timer.restart()
            self.timer.restart()
            return 'grab'
        self.note = note
        return 'search'
