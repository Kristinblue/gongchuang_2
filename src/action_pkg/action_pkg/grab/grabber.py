"""
这个是最外层封装好的，直到抓取，对外只要用grab就行，然后才是转运

整个流程是 search--track--check--grab
check之后可能还会需要打散，scatter，直到check成功才会grab，否则二者重复，或者目标丢失。
scatter次数最多三次，否则一直前进打散会走的很偏
整个check失败就回退到search
"""

from ..utils.move_runner import MoveRunner
from ..utils.my_timer import MyTimer, _ticks_ms


class Grabber:
    """追踪到位后直接开爪前进抓取，低头复查异常时打散回搜寻。"""

    def __init__(self, cmd, x0, config, now_ms=_ticks_ms):
        self.cmd, self.x0, self.config = cmd, x0, config
        self.timer = MyTimer(now_ms)
        self.phase_timer = MyTimer(now_ms)
        self.runner = MoveRunner(cmd, now_ms=now_ms)
        self.scatter_count = 0
        self.reset()

    def _reset_attempt(self):
        """清空单次抓取动作状态，保留跨重抓的 scatter_count。"""
        self.target_key = None
        self.anchor = None
        self.camera_deg = self.config.get('verify_deg', 72)
        self.phase, self.note = 'forward', ''
        self.hits, self.misses = 0, 0
        self._retreat_cm = 0
        self._sweep_deg = 0
        self._scatter_step = ''
        self.runner.reset()
        self.timer.reset()
        self.phase_timer.reset()

    def reset(self):
        self.scatter_count = 0
        self._reset_attempt()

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

    def start(self, target, camera_deg=None):
        """追踪到位后直接开爪前进，后续合爪、后退并低头复查。"""
        self._reset_attempt()
        self.anchor = target
        if camera_deg is not None:
            self.camera_deg = camera_deg
        self.cmd.grab(0)
        forward_cm = self.config['forward_cm']
        self.runner.load([('forward', 'drive', forward_cm, self.config['drive_timeout_ms'])])
        self.phase = 'forward'
        self.note = f'开爪直接前进 {forward_cm} cm'
        self.timer.start()
        self.phase_timer.start()

    def run(self, objs, camera_ready=True, safety_zones=None):
        """返回 grab（继续）、search（重新找）或 grab_closed（合爪后停车）。"""
        if self.phase == 'retreat_search':
            if not self.runner.active:
                open_wait = min(250, self.config.get('close_settle_ms', 350))
                if not self.phase_timer.is_timeout(open_wait):
                    return 'grab'
                self.runner.load([('back', 'drive', -abs(self._retreat_cm), self.config['drive_timeout_ms'])])
                return 'grab'
            status = self.runner.step()
            if status in ('done', 'timeout'):
                self.cmd.move_stop()
                return 'search'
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
            return self.retry('抓取超时，开爪重新搜寻', release=True)
        if self.phase == 'close':
            if self.phase_timer.is_timeout(self.config['close_settle_ms']):
                self.cmd.move_straight_dis(-abs(int(self.config['retreat_cm'])))
                self.phase, self.note = 'retreat', '合爪后退开物块堆'
                self.phase_timer.restart()
            return 'grab'
        if self.phase == 'retreat':
            if not self.cmd.straight_done and self.phase_timer.is_timeout(self.config['drive_timeout_ms']):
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
            if not camera_ready:
                self.cmd.move_stop()
                self.hits = self.misses = 0
                self.target_key = None
                return 'grab'
            return self.verify(objs, safety_zones)
        if self.phase == 'scatter':
            return self.scatter()
        return 'grab'

    @staticmethod
    def visible_blocks(objs):
        return [obj for obj in objs if obj['name'] in ('green', 'black', 'orange', 'blue')
                and obj['observed']]

    def in_jaw(self, objs, min_y=None, *, include_edges=False):
        """按框底边中点判断入爪，可额外纳入明显压过爪口边界的框。"""
        width = self.config['width']
        center = self.x0 + self.config.get('verify_x_offset', 0)
        if min_y is None:
            min_y = self.config['verify_min_y']
        half_top = self.config.get('verify_half_top_ratio', .11) * width
        half_bot = self.config.get('verify_half_bottom_ratio', .24) * width
        knee_height = (.13 / .42) * width
        out = []
        for obj in self.visible_blocks(objs):
            x1, _, x2, y2 = obj['box']
            if y2 < min_y:
                continue
            cx = .5 * (x1 + x2)
            fraction = min(1., (y2 - min_y) / knee_height)
            half = half_top + fraction * (half_bot - half_top)
            if abs(cx - center) <= half:
                out.append(obj)
            elif include_edges and x2 > x1:
                overlap = min(x2, center + half) - max(x1, center - half)
                if overlap >= .40 * (x2 - x1):
                    out.append(obj)
        return out

    def wrong_load(self, carried):
        return len(carried) > 1 or any(obj['name'] != self.anchor['name'] for obj in carried)

    def verify(self, objs, safety_zones=None):
        """低头后连续确认同一个单块目标，爪口边界有旁块时中断确认。"""
        settle_ms = self.config['verify_settle_ms']
        if not self.phase_timer.is_timeout(settle_ms):
            return 'grab'
        if self.phase_timer.is_timeout(settle_ms + self.config['verify_timeout_ms']):
            return self.start_scatter('复查未确认抓到目标，准备打散重抓', safety_zones)
        carried = self.in_jaw(objs, include_edges=True)
        if self.wrong_load(carried):
            self.hits = 0
            self.target_key = None
            self.misses += 1
            if self.misses >= self.config['confirm_frames']:
                return self.start_scatter('合爪复查发现爪口有多块或错块', safety_zones)
        else:
            self.misses = 0
            if self.in_jaw(carried):
                key = carried[0]['name'], carried[0]['id']
                self.hits = self.hits + 1 if key == self.target_key else 1
                self.target_key = key
                if self.hits >= self.config['confirm_frames']:
                    self.scatter_count = 0
                    self.note = f'连续 {self.hits} 帧确认爪口只有一个目标'
                    return 'grab_closed'
            else:
                self.hits = 0
                self.target_key = None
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
            self.scatter_count = 0
            return self.retry('局部打散次数用完，直线后退重新搜寻', release=True,
                              retreat_cm=self.config['retreat_search_cm'])
        self.scatter_count += 1
        self._sweep_deg = 0
        if safety_zones:
            # 安全区前全程保持闭爪：避免张爪露出 110mm 前导铲把物块一路推入安全区。
            self.cmd.grab(1)
            angle = int(self.config['scatter_sweep_deg'])
            self._sweep_deg = angle * self._sweep_direction(safety_zones)
            self.note = f'{note}，闭爪向{"右" if self._sweep_deg > 0 else "左"}侧拨散'
        else:
            # 正常打散：先开爪后退离开原物块，再闭爪前推散开。
            self.cmd.grab(0)
            self._scatter_step = 'open'
            self.note = f'{note}，开爪后退再闭爪推散'
        self.phase = 'scatter'
        self.hits = 0
        self.misses = 0
        self.phase_timer.restart()
        self.timer.restart()
        return 'grab'

    def scatter(self):
        cfg = self.config
        drive_timeout = cfg['drive_timeout_ms']
        if self._sweep_deg:
            if not self.runner.active:
                if not self.phase_timer.is_timeout(cfg['close_settle_ms']):
                    return 'grab'
                # 闭爪稳定后用尖楔形爪头横向侧拨并回正后退，不直推物块进安全区。
                turn_timeout = 3000 + abs(self._sweep_deg) * 95
                self.runner.load([
                    ('sweep', 'turn', self._sweep_deg, turn_timeout),
                    ('center', 'turn', -self._sweep_deg, turn_timeout),
                    ('back', 'drive', -cfg['scatter_back_cm'], drive_timeout),
                ])
                return 'grab'
        elif not self.runner.active:
            if self._scatter_step == 'open':
                if not self.phase_timer.is_timeout(cfg['close_settle_ms']):
                    return 'grab'
                pre_back = abs(int(cfg.get('scatter_pre_back_cm', 5)))
                if pre_back > 0:
                    self._scatter_step = 'pre_back'
                    self.runner.load([('pre_back', 'drive', -pre_back, drive_timeout)])
                    return 'grab'
                self.cmd.grab(1)
                self._scatter_step = 'close'
                self.phase_timer.restart()
                return 'grab'
            if self._scatter_step == 'close':
                if not self.phase_timer.is_timeout(cfg['close_settle_ms']):
                    return 'grab'
                self._scatter_step = 'push_back'
                self.runner.load([
                    ('push', 'drive', cfg['scatter_push_cm'], drive_timeout),
                    ('back', 'drive', -cfg['scatter_back_cm'], drive_timeout),
                ])
                return 'grab'
        status = self.runner.step()
        if status == 'timeout':
            return self.retry('打散未收到到位回包，停车重新搜寻', release=True)
        if status == 'done':
            if not self._sweep_deg and self._scatter_step == 'pre_back':
                self.cmd.move_stop()
                self.cmd.grab(1)
                self._scatter_step = 'close'
                self.phase_timer.restart()
                return 'grab'
            self.cmd.move_stop()
            self.note = '打散完成，回到搜寻重新选择目标'
            return 'search'
        return 'grab'

    def retry(self, note, release=False, retreat_cm=None):
        self.runner.reset()
        self.cmd.move_stop()
        if release:
            self.cmd.grab(0)
            self._retreat_cm = self.config['retreat_search_cm'] if retreat_cm is None else retreat_cm
            self.phase = 'retreat_search'
            self.note = note
            self.phase_timer.restart()
            self.timer.restart()
            return 'grab'
        self.note = note
        return 'search'
